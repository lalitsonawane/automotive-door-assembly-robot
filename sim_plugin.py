"""Simulation-side MuJoCo Studio plugin for the Automotive Door-Fitting Cell."""

from __future__ import annotations

import os
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import numpy as np

import cell_spec
import door_controller
import messages as user_messages

SCENE_XML = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), 'scene.xml'
)


class SimPlugin(plugin.SimPlugin):
  """Builds the factory cell in Python and runs the Pick-and-Fit controller."""

  car_x_offset: float = 0.0
  car_y_offset: float = 0.0
  stock_slot: int = 0
  cycle_speed: float = 1.0
  auto_loop: bool = True
  auto_dwell_timer: float = 0.0
  auto_next_slot: int = 0
  reset_requested: bool = False
  spec: mujoco.MjSpec | None = None
  controller: door_controller.DoorAssemblyController | None = None

  def _ensure_controller(self) -> door_controller.DoorAssemblyController:
    if self.controller is None:
      self.controller = door_controller.DoorAssemblyController()
    self.controller.speed_scale = self.cycle_speed
    return self.controller

  def build_spec(self) -> mujoco.MjSpec:
    """Returns the procedural MjSpec for the current factory cell layout."""
    return cell_spec.build_cell_spec(
        car_x_offset=self.car_x_offset,
        car_y_offset=self.car_y_offset,
    )

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    self.spec = self.build_spec()
    self.handle.set_model(
        self.spec,
        watch=[
            os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cell_spec.py'),
            os.path.join(os.path.dirname(os.path.abspath(__file__)), 'door_controller.py'),
        ],
    )
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    ctrl = self._ensure_controller()
    if self.reset_requested or float(event.data.time) < 1e-6:
      self.reset_requested = False
      mujoco.mj_resetDataKeyframe(
          event.model, event.data, event.model.key('home').id
      )
      mujoco.mj_forward(event.model, event.data)
      ctrl.reset(event.model, event.data)
      ctrl.status.active_slot = self.stock_slot
      self.auto_dwell_timer = 0.6

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      # Rebuild controller instance so hot-reloaded controller methods take effect.
      prev_cycles = (
          self.controller.status.completed_cycles
          if self.controller is not None
          else 0
      )
      self.controller = door_controller.DoorAssemblyController()
      self.controller.status.completed_cycles = prev_cycles
      self.controller.speed_scale = self.cycle_speed
      self.reset_requested = True
      self.handle.reload()

  @messages.handler
  def on_cell_config(self, snapshot: user_messages.CellConfig) -> None:
    layout_changed = (
        abs(snapshot.car_x_offset - self.car_x_offset) > 1e-6
        or abs(snapshot.car_y_offset - self.car_y_offset) > 1e-6
    )
    self.car_x_offset = float(np.clip(snapshot.car_x_offset, -0.12, 0.12))
    self.car_y_offset = float(np.clip(snapshot.car_y_offset, -0.08, 0.08))
    self.stock_slot = int(np.clip(snapshot.stock_slot, 0, 1))
    self.cycle_speed = float(np.clip(snapshot.cycle_speed, 0.4, 2.0))
    self.auto_loop = bool(snapshot.auto_loop)
    ctrl = self._ensure_controller()
    ctrl.speed_scale = self.cycle_speed
    if ctrl.status.phase == 'IDLE':
      ctrl.status.active_slot = self.stock_slot
    if layout_changed:
      self.reset_requested = True
      self.handle.reload()

  @messages.handler
  def on_command(self, event: user_messages.CommandEvent) -> None:
    model = self.handle.model
    data = self.handle.data
    if model is None or data is None:
      return
    ctrl = self._ensure_controller()

    if event.action == 'start_pick_and_fit':
      self.stock_slot = int(np.clip(event.slot, 0, 1))
      self.auto_dwell_timer = 0.0
      ctrl.start_cycle(self.stock_slot, model, data)
    elif event.action == 'reset_cell':
      mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
      mujoco.mj_forward(model, data)
      ctrl.reset(model, data)
      ctrl.status.active_slot = self.stock_slot
      self.auto_dwell_timer = 1.0 if self.auto_loop else 0.0
    elif event.action == 'home_robot':
      self.auto_loop = False
      ctrl.request_home(model, data)
    elif event.action == 'toggle_unlatch':
      self.auto_loop = False
      ctrl.toggle_unlatch(ctrl.status.active_slot, model, data)
    elif event.action == 'bake_xml':
      if self.spec is not None:
        with open(SCENE_XML, 'w', encoding='utf-8') as f:
          f.write(self.spec.to_xml())
        self.handle.dispatch(messages.LoadModelEvent(path=SCENE_XML))

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    ctrl = self._ensure_controller()
    if self.auto_loop and ctrl.status.phase in ('IDLE', 'DONE'):
      if self.auto_dwell_timer <= 0.0:
        if ctrl.status.phase == 'IDLE':
          ctrl.start_cycle(self.auto_next_slot, event.model, event.data)
          self.auto_next_slot = 1 - self.auto_next_slot
          self.auto_dwell_timer = 3.0
        else:
          # Reset cell after admiring fitted door, then start next stock bay.
          mujoco.mj_resetDataKeyframe(
              event.model, event.data, event.model.key('home').id
          )
          mujoco.mj_forward(event.model, event.data)
          ctrl.reset(event.model, event.data)
          ctrl.start_cycle(self.auto_next_slot, event.model, event.data)
          self.auto_next_slot = 1 - self.auto_next_slot
          self.auto_dwell_timer = 3.0
      else:
        self.auto_dwell_timer -= float(event.model.opt.timestep)
    ctrl.step(event.model, event.data)

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    ctrl = self._ensure_controller()
    model = event.model
    data = event.data
    slot = ctrl.status.active_slot
    pos_err_mm, ang_err_deg = ctrl.measure_fit_error(data, slot)
    ee_site = data.site('eoat_suction_site')
    ee_pos = tuple(float(v) for v in ee_site.xpos)
    joint_q = tuple(
        float(data.joint(name).qpos[0]) for name in cell_spec.ARM_JOINT_NAMES
    )
    joint_qd = np.array(
        [float(data.joint(name).qvel[0]) for name in cell_spec.ARM_JOINT_NAMES],
        dtype=float,
    )
    act_forces = tuple(
        float(data.actuator(name).force[0])
        for name in cell_spec.ARM_ACTUATOR_NAMES
    )
    total_power_w = float(
        np.sum(np.abs(np.asarray(act_forces, dtype=float) * joint_qd))
    )

    # Live Jacobian calculations: TCP linear speed and minimum singular value.
    jacp = np.zeros((3, model.nv), dtype=float)
    mujoco.mj_jacSite(model, data, jacp, None, model.site('eoat_suction_site').id)
    ee_vel = jacp @ data.qvel
    ee_speed_mps = float(np.linalg.norm(ee_vel))
    arm_dof_ids = [int(model.joint(n).dofadr[0]) for n in cell_spec.ARM_JOINT_NAMES]
    svals = np.linalg.svd(jacp[:, arm_dof_ids], compute_uv=False)
    sigma_min = float(svals[-1]) if len(svals) else 0.0

    rail_x = joint_q[0]
    radial_reach_m = float(np.hypot(ee_pos[0] - rail_x, ee_pos[1]))
    payload_kg = 6.50 if (ctrl.status.vacuum_on or ctrl.status.clamp_closed) else 0.0

    d_ht = float(
        np.linalg.norm(
            data.site(f'door_{slot}_hinge_top').xpos - data.site('car_hinge_top').xpos
        )
    )
    d_hb = float(
        np.linalg.norm(
            data.site(f'door_{slot}_hinge_bot').xpos - data.site('car_hinge_bot').xpos
        )
    )
    hinge_gap_mm = 0.5 * (d_ht + d_hb) * 1000.0
    latch_gap_mm = (
        float(
            np.linalg.norm(
                data.site(f'door_{slot}_latch').xpos - data.site('car_latch').xpos
            )
        )
        * 1000.0
    )

    self.handle.send_to_viewer(
        user_messages.CellTelemetry(
            sim_time=float(data.time),
            phase=ctrl.status.phase,
            phase_detail=ctrl.status.detail,
            active_slot=slot,
            vacuum_on=ctrl.status.vacuum_on,
            clamp_closed=ctrl.status.clamp_closed,
            hinge_engaged=ctrl.status.hinge_engaged,
            latch_engaged=ctrl.status.latch_engaged,
            door_fit_pos_err_mm=pos_err_mm,
            door_fit_ang_err_deg=ang_err_deg,
            ee_pos=ee_pos,
            ee_speed_mps=ee_speed_mps,
            radial_reach_m=radial_reach_m,
            sigma_min=sigma_min,
            payload_kg=payload_kg,
            total_power_w=total_power_w,
            hinge_gap_mm=hinge_gap_mm,
            latch_gap_mm=latch_gap_mm,
            actuator_forces=act_forces,
            joint_q=joint_q,
            cycle_elapsed_s=ctrl.status.cycle_elapsed_s,
            completed_cycles=ctrl.status.completed_cycles,
            fit_verified=ctrl.status.fit_verified,
        )
    )
