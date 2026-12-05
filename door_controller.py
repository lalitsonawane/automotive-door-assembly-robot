"""Mink+DAQP differential IK, trajectory synthesis, and Pick-and-Fit controller."""

from __future__ import annotations

import dataclasses
from typing import Sequence

import mink
import mujoco
import numpy as np

import cell_spec


def _rot_from_x_and_z(x_dir: np.ndarray, z_dir: np.ndarray) -> np.ndarray:
  """Builds an orthonormal rotation matrix with columns [x, y, z]."""
  x = x_dir / np.linalg.norm(x_dir)
  z = z_dir - np.dot(z_dir, x) * x
  z = z / np.linalg.norm(z)
  y = np.cross(z, x)
  return np.column_stack([x, y, z])


def _rotation_error_rad(r_a: np.ndarray, r_b: np.ndarray) -> float:
  """Returns geodesic angle (radians) between two 3x3 rotation matrices."""
  trace = float(np.trace(r_a.T @ r_b))
  cos_theta = float(np.clip(0.5 * (trace - 1.0), -1.0, 1.0))
  return float(np.arccos(cos_theta))


class RobotIKSolver:
  """7-DOF (linear rail + 6-DOF arm) differential IK solver using Mink + DAQP."""

  def __init__(self) -> None:
    self.ik_model = cell_spec.build_robot_only_spec().compile()
    self.configuration = mink.Configuration(self.ik_model)
    self.ee_task = mink.FrameTask(
        frame_name='eoat_suction_site',
        frame_type='site',
        position_cost=12.0,
        orientation_cost=5.0,
        lm_damping=1e-4,
    )
    # Mild posture regularization keeps rail near target X and avoids singular elbows.
    posture_costs = np.array([0.35, 0.02, 0.06, 0.04, 0.05, 0.04, 0.05, 1.0, 1.0])
    self.posture_task = mink.PostureTask(self.ik_model, cost=posture_costs)
    clamp_dof_ids = [
        self.ik_model.joint('j_clamp_top').dofadr[0],
        self.ik_model.joint('j_clamp_bot').dofadr[0],
    ]
    self.freeze_clamps = mink.DofFreezingTask(
        self.ik_model, dof_indices=clamp_dof_ids
    )
    self.limits = [mink.ConfigurationLimit(self.ik_model, gain=0.95)]

  def fk(self, q_arm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Computes world (pos, rot3x3) of `eoat_suction_site` for 7-DOF `q_arm`."""
    q_full = np.zeros(self.ik_model.nq, dtype=float)
    q_full[:7] = q_arm
    self.configuration.update(q_full)
    tf = self.configuration.get_transform_frame_to_world(
        'eoat_suction_site', 'site'
    )
    return tf.translation().copy(), tf.rotation().as_matrix().copy()

  def solve_pose(
      self,
      target_pos: np.ndarray,
      target_rot: np.ndarray,
      q_seed: np.ndarray,
      rail_pref: float | None = None,
      max_iters: int = 80,
      pos_tol: float = 2e-4,
      rot_tol: float = 2e-3,
  ) -> tuple[np.ndarray, float, float]:
    """Solves 7-DOF IK for `eoat_suction_site` to `(target_pos, target_rot)`."""
    q_full = np.zeros(self.ik_model.nq, dtype=float)
    q_full[:7] = q_seed
    self.configuration.update(q_full)

    target_se3 = mink.SE3.from_rotation_and_translation(
        mink.SO3.from_matrix(target_rot), target_pos
    )
    self.ee_task.set_target(target_se3)

    q_pref = q_full.copy()
    if rail_pref is not None:
      q_pref[0] = float(np.clip(rail_pref, -0.52, 0.52))
    else:
      q_pref[0] = float(np.clip(target_pos[0], -0.52, 0.52))
    # Encourage natural industrial elbow-up posture.
    q_pref[2] = -0.35
    q_pref[3] = 0.65
    self.posture_task.set_target(q_pref)

    dt = 0.05
    tasks = [self.ee_task, self.posture_task, self.freeze_clamps]
    pos_err = 1e9
    rot_err = 1e9
    for _ in range(max_iters):
      vel = mink.solve_ik(
          self.configuration,
          tasks,
          dt=dt,
          solver='daqp',
          damping=2e-3,
          limits=self.limits,
      )
      self.configuration.integrate_inplace(vel, dt)
      err = self.ee_task.compute_error(self.configuration)
      pos_err = float(np.linalg.norm(err[:3]))
      rot_err = float(np.linalg.norm(err[3:]))
      if pos_err <= pos_tol and rot_err <= rot_tol:
        break

    return self.configuration.q[:7].copy(), pos_err, rot_err

  def plan_cartesian_line(
      self,
      q_start: np.ndarray,
      start_pos: np.ndarray,
      end_pos: np.ndarray,
      target_rot: np.ndarray,
      num_waypoints: int = 24,
      rail_pref: float | None = None,
  ) -> list[np.ndarray]:
    """Synthesizes a smooth straight-line Cartesian joint waypoint list."""
    q_curr = q_start.copy()
    waypoints: list[np.ndarray] = [q_curr.copy()]
    for i in range(1, num_waypoints + 1):
      alpha = i / float(num_waypoints)
      p = (1.0 - alpha) * start_pos + alpha * end_pos
      q_next, _, _ = self.solve_pose(
          p, target_rot, q_curr, rail_pref=rail_pref, max_iters=60
      )
      waypoints.append(q_next)
      q_curr = q_next
    return waypoints

  def plan_swing_arc(
      self,
      q_start: np.ndarray,
      start_pos: np.ndarray,
      end_pos: np.ndarray,
      start_yaw: float,
      end_yaw: float,
      num_waypoints: int = 36,
  ) -> list[np.ndarray]:
    """Rotates the carried door smoothly from stock side (-Y) to car side (+Y)."""
    q_curr = q_start.copy()
    waypoints: list[np.ndarray] = [q_curr.copy()]
    for i in range(1, num_waypoints + 1):
      s = i / float(num_waypoints)
      # Cosine-blended swing through central clear corridor (+X arc around pedestal).
      theta = (1.0 - s) * start_yaw + s * end_yaw
      # Radial clearance of ~0.34 m from carriage X; lift slightly mid-swing.
      r_arc = 0.34
      rail_x = float(np.clip((1.0 - s) * start_pos[0] + s * end_pos[0], -0.52, 0.52))
      px = (1.0 - s) * start_pos[0] + s * end_pos[0] + r_arc * np.cos(theta) * np.sin(np.pi * s)
      py = (1.0 - s) * start_pos[1] + s * end_pos[1]
      # Ensure radial distance from (rail_x, 0) stays comfortable at mid-swing.
      if abs(np.sin(np.pi * s)) > 0.2:
        py = r_arc * np.sin(theta) * np.sin(np.pi * s) + (1.0 - np.sin(np.pi * s)) * py
      pz = (1.0 - s) * start_pos[2] + s * end_pos[2] + 0.05 * np.sin(np.pi * s)

      x_dir = np.array([np.cos(theta), np.sin(theta), 0.0], dtype=float)
      z_dir = np.array([0.0, 0.0, 1.0], dtype=float)
      rot = _rot_from_x_and_z(x_dir, z_dir)
      # Seed j1 smoothly so waist rotates cleanly through 0 instead of wrapping.
      q_seed = q_curr.copy()
      q_seed[1] = theta
      q_next, _, _ = self.solve_pose(
          np.array([px, py, pz]), rot, q_seed, rail_pref=rail_x, max_iters=60
      )
      waypoints.append(q_next)
      q_curr = q_next
    return waypoints


def resample_waypoints_cosine(
    waypoints: Sequence[np.ndarray],
    duration_s: float,
    dt: float = 0.002,
) -> np.ndarray:
  """Resamples a joint-space path into a fixed-dt cosine-eased trajectory."""
  pts = np.asarray(waypoints, dtype=float)
  if len(pts) < 2:
    return pts
  # Parameterize by cumulative joint-space arc length for uniform motion.
  diffs = np.linalg.norm(np.diff(pts, axis=0), axis=1)
  cum = np.concatenate([[0.0], np.cumsum(diffs)])
  total = float(cum[-1])
  n_steps = max(2, int(round(duration_s / dt)))
  t_norm = np.linspace(0.0, 1.0, n_steps)
  s_eased = 0.5 * (1.0 - np.cos(np.pi * t_norm))
  if total < 1e-8:
    return np.repeat(pts[-1][None, :], n_steps, axis=0)
  s_target = s_eased * total
  traj = np.empty((n_steps, pts.shape[1]), dtype=float)
  for j in range(pts.shape[1]):
    traj[:, j] = np.interp(s_target, cum, pts[:, j])
  return traj


@dataclasses.dataclass
class ControllerStatus:
  """Snapshot of the Pick-and-Fit state machine for UI and verification."""

  phase: str = 'IDLE'
  detail: str = 'Ready to pick door from stock.'
  active_slot: int = 0
  vacuum_on: bool = False
  clamp_closed: bool = False
  hinge_engaged: bool = False
  latch_engaged: bool = False
  cycle_elapsed_s: float = 0.0
  completed_cycles: int = 0
  fit_verified: bool = False


class DoorAssemblyController:
  """Event-driven autonomous Pick-and-Fit controller for the factory cell."""

  def __init__(self) -> None:
    self.ik = RobotIKSolver()
    self.status = ControllerStatus()
    self.speed_scale: float = 1.0

    self._active_traj: np.ndarray | None = None
    self._traj_idx: int = 0
    self._hold_timer: float = 0.0
    self._cycle_start_time: float = 0.0
    self._clamp_target: float = 0.0
    self._q_int: np.ndarray = np.zeros(7, dtype=float)
    self._door_fitted: list[bool] = [False, False]
    self._unlatched: list[bool] = [False, False]

  def reset(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Resets controller state and disables dynamic weld/latch constraints."""
    self.status = ControllerStatus(
        completed_cycles=self.status.completed_cycles
    )
    self._active_traj = None
    self._traj_idx = 0
    self._hold_timer = 0.0
    self._clamp_target = 0.0
    self._q_int = np.zeros(7, dtype=float)
    self._door_fitted = [False, False]
    self._unlatched = [False, False]
    data.eq_active[:] = False
    self._set_arm_ctrl(model, data, cell_spec.HOME_Q, clamp_val=0.0, use_integral=False)

  def start_cycle(
      self, slot: int, model: mujoco.MjModel, data: mujoco.MjData
  ) -> None:
    """Starts an autonomous pick-and-fit cycle for stock bay `slot` (0 or 1)."""
    slot = int(np.clip(slot, 0, 1))
    if self._door_fitted[slot]:
      self.status.phase = 'IDLE'
      self.status.detail = f'Door {slot} is already fitted in car body. Reset cell first.'
      return
    self.status.active_slot = slot
    self.status.fit_verified = False
    self.status.hinge_engaged = False
    self.status.latch_engaged = False
    self.status.vacuum_on = False
    self.status.clamp_closed = False
    self._unlatched[slot] = False
    self._q_int = np.zeros(7, dtype=float)
    self._cycle_start_time = float(data.time)
    self._enter_pre_pick(model, data)

  def request_home(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Commands a smooth return to home pose without dropping a held door."""
    q_now = self._read_arm_q(data)
    self._active_traj = resample_waypoints_cosine(
        [q_now, cell_spec.HOME_Q],
        duration_s=1.2 / self.speed_scale,
        dt=model.opt.timestep,
    )
    self._traj_idx = 0
    self.status.phase = 'HOMING'
    self.status.detail = 'Returning robot arm to home posture.'

  def toggle_unlatch(self, slot: int, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Toggles the B-pillar latch on a fitted door so it can swing on its hinges."""
    slot = int(np.clip(slot, 0, 1))
    if not self._door_fitted[slot]:
      return
    latch_id = model.equality(f'car_latch_{slot}').id
    self._unlatched[slot] = not self._unlatched[slot]
    data.eq_active[latch_id] = not self._unlatched[slot]
    self.status.latch_engaged = bool(data.eq_active[latch_id])
    self.status.detail = (
        f'Door {slot} unlatched (free on A-pillar hinges).'
        if self._unlatched[slot]
        else f'Door {slot} latched shut.'
    )

  def _read_arm_q(self, data: mujoco.MjData) -> np.ndarray:
    return np.array(
        [float(data.joint(n).qpos[0]) for n in cell_spec.ARM_JOINT_NAMES],
        dtype=float,
    )

  def _set_arm_ctrl(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      q_arm: np.ndarray,
      clamp_val: float,
      use_integral: bool = True,
  ) -> None:
    if use_integral:
      q_meas = self._read_arm_q(data)
      self._q_int = np.clip(
          self._q_int + (q_arm - q_meas) * float(model.opt.timestep) * 4.5,
          -0.09,
          0.09,
      )
      q_cmd = q_arm + self._q_int
    else:
      q_cmd = q_arm
    for act_name, val in zip(cell_spec.ARM_ACTUATOR_NAMES, q_cmd):
      data.actuator(act_name).ctrl[0] = float(val)
    for act_name in cell_spec.CLAMP_ACTUATOR_NAMES:
      data.actuator(act_name).ctrl[0] = float(clamp_val)

  def _schedule_traj(
      self,
      waypoints: Sequence[np.ndarray],
      duration_s: float,
      dt: float,
      settle_s: float = 0.16,
  ) -> None:
    move_traj = resample_waypoints_cosine(
        waypoints, duration_s=max(0.2, duration_s / self.speed_scale), dt=dt
    )
    n_settle = max(0, int(round(settle_s / dt)))
    if n_settle > 0:
      dwell = np.repeat(move_traj[-1][None, :], n_settle, axis=0)
      self._active_traj = np.vstack([move_traj, dwell])
    else:
      self._active_traj = move_traj
    self._traj_idx = 0

  def _enter_pre_pick(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    slot = self.status.active_slot
    pickup_pos = data.site(f'door_{slot}_pickup_site').xpos.copy()
    pickup_rot = data.site(f'door_{slot}_pickup_site').xmat.reshape(3, 3).copy()
    inward_dir = pickup_rot[:, 0]
    pre_pos = pickup_pos - 0.18 * inward_dir

    q_now = self._read_arm_q(data)
    q_seed = q_now.copy()
    q_seed[0] = float(np.clip(pickup_pos[0], -0.52, 0.52))
    q_seed[1] = -0.5 * np.pi
    q_pre, _, _ = self.ik.solve_pose(
        pre_pos, pickup_rot, q_seed, rail_pref=pickup_pos[0]
    )
    self._clamp_target = 0.0
    self._schedule_traj([q_now, q_pre], duration_s=1.2, dt=model.opt.timestep)
    self.status.phase = 'PRE_PICK'
    self.status.detail = f'Moving to pre-pick standoff in front of stock door {slot}.'

  def _enter_approach_pick(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    slot = self.status.active_slot
    pickup_pos = data.site(f'door_{slot}_pickup_site').xpos.copy()
    pickup_rot = data.site(f'door_{slot}_pickup_site').xmat.reshape(3, 3).copy()
    inward_dir = pickup_rot[:, 0]
    q_now = self._read_arm_q(data)
    ee_pos, _ = self.ik.fk(q_now)
    # Approach flush (-2 mm standoff) so suction cups contact cleanly without shoving door.
    target_pos = pickup_pos - 0.002 * inward_dir
    wps = self.ik.plan_cartesian_line(
        q_now, ee_pos, target_pos, pickup_rot, num_waypoints=18, rail_pref=pickup_pos[0]
    )
    self._schedule_traj(wps, duration_s=0.75, dt=model.opt.timestep)
    self.status.phase = 'APPROACH_PICK'
    self.status.detail = f'Linear Cartesian approach to door {slot} pickup pad.'

  def _enter_grasp(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    slot = self.status.active_slot
    ee_pos = data.site('eoat_suction_site').xpos.copy()
    door_pos = data.site(f'door_{slot}_pickup_site').xpos.copy()
    dist = float(np.linalg.norm(ee_pos - door_pos))
    self._clamp_target = 0.026
    self.status.clamp_closed = True
    if dist < 0.035:
      weld_id = model.equality(f'vac_weld_{slot}').id
      data.eq_active[weld_id] = True
      self.status.vacuum_on = True
      self.status.detail = f'Vacuum ON + clamp locked on door {slot} (err={dist*1000:.1f} mm).'
    else:
      self.status.detail = f'Clamp closed, waiting for vacuum contact (dist={dist*1000:.1f} mm).'
    self._hold_timer = 0.35 / self.speed_scale
    self.status.phase = 'GRASP'

  def _enter_lift_from_stock(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    slot = self.status.active_slot
    q_now = self._read_arm_q(data)
    ee_pos, ee_rot = self.ik.fk(q_now)
    # Keep level vertical door orientation during lift.
    x_dir = np.array([ee_rot[0, 0], ee_rot[1, 0], 0.0])
    rot_level = _rot_from_x_and_z(x_dir, np.array([0.0, 0.0, 1.0]))
    lift_pos = ee_pos + np.array([0.0, 0.0, 0.075])
    wps = self.ik.plan_cartesian_line(
        q_now, ee_pos, lift_pos, rot_level, num_waypoints=14, rail_pref=ee_pos[0]
    )
    self._schedule_traj(wps, duration_s=0.65, dt=model.opt.timestep)
    self.status.phase = 'LIFT_FROM_STOCK'
    self.status.detail = f'Lifting door {slot} +7.5 cm clear of stock rack cradle.'

  def _enter_retract_from_stock(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    q_now = self._read_arm_q(data)
    ee_pos, ee_rot = self.ik.fk(q_now)
    x_dir = np.array([ee_rot[0, 0], ee_rot[1, 0], 0.0])
    rot_level = _rot_from_x_and_z(x_dir, np.array([0.0, 0.0, 1.0]))
    retract_pos = ee_pos + np.array([0.0, 0.25, 0.0])
    wps = self.ik.plan_cartesian_line(
        q_now, ee_pos, retract_pos, rot_level, num_waypoints=18, rail_pref=ee_pos[0]
    )
    self._schedule_traj(wps, duration_s=0.80, dt=model.opt.timestep)
    self.status.phase = 'RETRACT_FROM_STOCK'
    self.status.detail = 'Retracting carried door clear of stock rack uprights.'

  def _enter_swing_to_car(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    car_target = data.site('car_door_target_site').xpos.copy()
    # Pre-fit target for EOAT site: car_door_target is door center; outer pickup pad is at y - 0.030.
    pre_fit_ee = car_target + np.array([0.0, -0.030 - 0.16, 0.025])
    q_now = self._read_arm_q(data)
    ee_pos, _ = self.ik.fk(q_now)
    wps = self.ik.plan_swing_arc(
        q_now,
        start_pos=ee_pos,
        end_pos=pre_fit_ee,
        start_yaw=-0.5 * np.pi,
        end_yaw=+0.5 * np.pi,
        num_waypoints=40,
    )
    self._schedule_traj(wps, duration_s=1.80, dt=model.opt.timestep)
    self.status.phase = 'SWING_TO_CAR'
    self.status.detail = 'Rotating 180 deg across cell corridor toward car body opening.'

  def _enter_pre_fit_align(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    car_target = data.site('car_door_target_site').xpos.copy()
    pre_fit_ee = car_target + np.array([0.0, -0.030 - 0.14, 0.022])
    rot_car = _rot_from_x_and_z(
        np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    )
    q_now = self._read_arm_q(data)
    ee_pos, _ = self.ik.fk(q_now)
    wps = self.ik.plan_cartesian_line(
        q_now, ee_pos, pre_fit_ee, rot_car, num_waypoints=18, rail_pref=car_target[0]
    )
    self._schedule_traj(wps, duration_s=0.70, dt=model.opt.timestep, settle_s=0.20)
    self.status.phase = 'PRE_FIT_ALIGN'
    self.status.detail = 'Aligning door parallel to car body A/B pillars (+2.2 cm above sill).'

  def _enter_insert_door(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    car_target = data.site('car_door_target_site').xpos.copy()
    insert_ee = car_target + np.array([0.0, -0.030, 0.020])
    rot_car = _rot_from_x_and_z(
        np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    )
    q_now = self._read_arm_q(data)
    ee_pos, _ = self.ik.fk(q_now)
    wps = self.ik.plan_cartesian_line(
        q_now, ee_pos, insert_ee, rot_car, num_waypoints=22, rail_pref=car_target[0]
    )
    self._schedule_traj(wps, duration_s=0.90, dt=model.opt.timestep, settle_s=0.20)
    self.status.phase = 'INSERT_DOOR'
    self.status.detail = 'Inserting door horizontally into car aperture above hinge cradles.'

  def _enter_seat_and_latch(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    car_target = data.site('car_door_target_site').xpos.copy()
    seat_ee = car_target + np.array([0.0, -0.030, 0.0])
    rot_car = _rot_from_x_and_z(
        np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    )
    q_now = self._read_arm_q(data)
    ee_pos, _ = self.ik.fk(q_now)
    wps = self.ik.plan_cartesian_line(
        q_now, ee_pos, seat_ee, rot_car, num_waypoints=18, rail_pref=car_target[0]
    )
    self._schedule_traj(wps, duration_s=0.75, dt=model.opt.timestep, settle_s=0.20)
    self.status.phase = 'SEAT_AND_LATCH'
    self.status.detail = 'Lowering door -2.0 cm to seat hinge pins & engage B-pillar latch.'

  def _check_and_engage_car_mounts(
      self, model: mujoco.MjModel, data: mujoco.MjData
  ) -> None:
    slot = self.status.active_slot
    d_top = float(
        np.linalg.norm(
            data.site(f'door_{slot}_hinge_top').xpos
            - data.site('car_hinge_top').xpos
        )
    )
    d_bot = float(
        np.linalg.norm(
            data.site(f'door_{slot}_hinge_bot').xpos
            - data.site('car_hinge_bot').xpos
        )
    )
    d_latch = float(
        np.linalg.norm(
            data.site(f'door_{slot}_latch').xpos - data.site('car_latch').xpos
        )
    )
    if d_top < 0.025 and d_bot < 0.025:
      data.eq_active[model.equality(f'car_hinge_top_{slot}').id] = True
      data.eq_active[model.equality(f'car_hinge_bot_{slot}').id] = True
      self.status.hinge_engaged = True
    if d_latch < 0.025 and self.status.hinge_engaged:
      data.eq_active[model.equality(f'car_latch_{slot}').id] = True
      self.status.latch_engaged = True
      self._door_fitted[slot] = True

  def _enter_release_and_retract(
      self, model: mujoco.MjModel, data: mujoco.MjData
  ) -> None:
    slot = self.status.active_slot
    self._check_and_engage_car_mounts(model, data)
    # Release vacuum and open clamp fingers before retracting.
    data.eq_active[model.equality(f'vac_weld_{slot}').id] = False
    self.status.vacuum_on = False
    self._clamp_target = 0.0
    self.status.clamp_closed = False

    q_now = self._read_arm_q(data)
    ee_pos, _ = self.ik.fk(q_now)
    rot_car = _rot_from_x_and_z(
        np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    )
    retract_pos = ee_pos + np.array([0.0, -0.22, 0.0])
    # Prepend 0.20s dwell in joint space so jaws open cleanly before retracting.
    dwell_steps = max(1, int(round(0.20 / model.opt.timestep)))
    dwell_traj = np.repeat(q_now[None, :], dwell_steps, axis=0)
    wps = self.ik.plan_cartesian_line(
        q_now, ee_pos, retract_pos, rot_car, num_waypoints=16, rail_pref=ee_pos[0]
    )
    move_traj = resample_waypoints_cosine(
        wps, duration_s=0.75 / self.speed_scale, dt=model.opt.timestep
    )
    self._active_traj = np.vstack([dwell_traj, move_traj])
    self._traj_idx = 0
    self.status.phase = 'RELEASE_AND_RETRACT'
    self.status.detail = 'Vacuum OFF, clamps open — retracting EOAT clear of fitted door.'

  def _enter_return_home(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    q_now = self._read_arm_q(data)
    # Intermediate waist turn to 0 before folding home.
    q_mid = cell_spec.HOME_Q.copy()
    q_mid[0] = q_now[0]
    self._schedule_traj([q_now, q_mid, cell_spec.HOME_Q], duration_s=1.2, dt=model.opt.timestep)
    self.status.phase = 'RETURN_HOME'
    self.status.detail = 'Returning robot to home position for post-release verification.'

  def measure_fit_error(self, data: mujoco.MjData, slot: int) -> tuple[float, float]:
    """Returns (pos_err_mm, ang_err_deg) of door `slot` vs `car_door_target_site`."""
    door_pos = data.body(f'door_{slot}').xpos
    door_rot = data.body(f'door_{slot}').xmat.reshape(3, 3)
    target_pos = data.site('car_door_target_site').xpos
    target_rot = data.site('car_door_target_site').xmat.reshape(3, 3)
    pos_err_mm = float(np.linalg.norm(door_pos - target_pos) * 1000.0)
    ang_err_deg = float(np.degrees(_rotation_error_rad(door_rot, target_rot)))
    return pos_err_mm, ang_err_deg

  def step(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Advances the Pick-and-Fit FSM by one physics timestep (`PreStepEvent`)."""
    phase = self.status.phase
    if phase not in ('IDLE', 'DONE'):
      self.status.cycle_elapsed_s = float(data.time) - self._cycle_start_time

    # Continuously monitor hinge/latch engagement during seating.
    if phase == 'SEAT_AND_LATCH':
      self._check_and_engage_car_mounts(model, data)

    # Stream active trajectory if present.
    if self._active_traj is not None:
      idx = min(self._traj_idx, len(self._active_traj) - 1)
      self._set_arm_ctrl(model, data, self._active_traj[idx], self._clamp_target)
      self._traj_idx += 1
      if self._traj_idx < len(self._active_traj):
        return
      self._active_traj = None
      # Trajectory finished -> transition to next phase.
      if phase == 'HOMING':
        self.status.phase = 'IDLE'
        self.status.detail = 'Robot at home posture.'
      elif phase == 'PRE_PICK':
        self._enter_approach_pick(model, data)
      elif phase == 'APPROACH_PICK':
        self._enter_grasp(model, data)
      elif phase == 'LIFT_FROM_STOCK':
        self._enter_retract_from_stock(model, data)
      elif phase == 'RETRACT_FROM_STOCK':
        self._enter_swing_to_car(model, data)
      elif phase == 'SWING_TO_CAR':
        self._enter_pre_fit_align(model, data)
      elif phase == 'PRE_FIT_ALIGN':
        self._enter_insert_door(model, data)
      elif phase == 'INSERT_DOOR':
        self._enter_seat_and_latch(model, data)
      elif phase == 'SEAT_AND_LATCH':
        self._hold_timer = 0.25 / self.speed_scale
        self.status.phase = 'SEAT_SETTLE'
      elif phase == 'RELEASE_AND_RETRACT':
        self._enter_return_home(model, data)
      elif phase == 'RETURN_HOME':
        self._hold_timer = 0.50
        self.status.phase = 'VERIFY_SETTLED'
        self.status.detail = 'Robot parked; verifying settled door fit accuracy...'
      return

    # Timed hold / verification phases.
    if phase == 'GRASP':
      self._set_arm_ctrl(model, data, self._read_arm_q(data), self._clamp_target)
      self._hold_timer -= float(model.opt.timestep)
      if self._hold_timer <= 0.0:
        self._enter_lift_from_stock(model, data)
    elif phase == 'SEAT_SETTLE':
      self._check_and_engage_car_mounts(model, data)
      self._set_arm_ctrl(model, data, self._read_arm_q(data), self._clamp_target)
      self._hold_timer -= float(model.opt.timestep)
      if self._hold_timer <= 0.0:
        self._enter_release_and_retract(model, data)
    elif phase == 'VERIFY_SETTLED':
      self._set_arm_ctrl(model, data, cell_spec.HOME_Q, 0.0)
      self._hold_timer -= float(model.opt.timestep)
      if self._hold_timer <= 0.0:
        slot = self.status.active_slot
        pos_err_mm, ang_err_deg = self.measure_fit_error(data, slot)
        hinge_ok = bool(
            data.eq_active[model.equality(f'car_hinge_top_{slot}').id]
            and data.eq_active[model.equality(f'car_hinge_bot_{slot}').id]
        )
        latch_ok = bool(data.eq_active[model.equality(f'car_latch_{slot}').id])
        self.status.hinge_engaged = hinge_ok
        self.status.latch_engaged = latch_ok
        verified = (
            hinge_ok and latch_ok and pos_err_mm < 10.0 and ang_err_deg < 2.0
        )
        self.status.fit_verified = verified
        if verified:
          self.status.completed_cycles += 1
          self.status.phase = 'DONE'
          self.status.detail = (
              f'Door {slot} fitted & verified! Pos err={pos_err_mm:.2f} mm, '
              f'Ang err={ang_err_deg:.2f} deg.'
          )
        else:
          self.status.phase = 'DONE'
          self.status.detail = (
              f'Fit incomplete: hinge={hinge_ok}, latch={latch_ok}, '
              f'pos={pos_err_mm:.1f} mm, ang={ang_err_deg:.1f} deg.'
          )
    elif phase in ('IDLE', 'DONE'):
      self._set_arm_ctrl(model, data, cell_spec.HOME_Q, 0.0)
