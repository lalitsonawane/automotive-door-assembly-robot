"""Procedural MuJoCo MjSpec builder for the Automotive Door-Fitting Cell.

Constructs a compact factory cell in SI units (+Z up, +X assembly-line forward):
  - Linear floor transfer rail (`rail_x`) + 6-DOF articulated factory arm
    (`j1_waist` .. `j6_flange_roll`) + dual-vacuum & parallel-clamp EOAT.
  - Line-side Door Stock Rack at y = -0.58 m holding two automotive doors
    (`door_0` primer blue, `door_1` metallic crimson).
  - Compact Car Body-in-White (`car_body`) on assembly skids at y = +0.86 m
    with open right-side door aperture, A-pillar hinge cradles, and B-pillar
    latch striker.
"""

from __future__ import annotations

import mujoco
import numpy as np

# Robot joint and actuator ordering (7 arm DOFs + 2 clamp finger DOFs).
ARM_JOINT_NAMES: tuple[str, ...] = (
    'rail_x',
    'j1_waist',
    'j2_shoulder',
    'j3_elbow',
    'j4_wrist_roll',
    'j5_wrist_pitch',
    'j6_flange_roll',
)

ARM_ACTUATOR_NAMES: tuple[str, ...] = (
    'act_rail_x',
    'act_j1_waist',
    'act_j2_shoulder',
    'act_j3_elbow',
    'act_j4_wrist_roll',
    'act_j5_wrist_pitch',
    'act_j6_flange_roll',
)

CLAMP_ACTUATOR_NAMES: tuple[str, ...] = (
    'act_clamp_top',
    'act_clamp_bot',
)

HOME_Q: np.ndarray = np.array(
    [0.0, 0.0, -0.35, 0.55, 0.0, -0.20, 0.0], dtype=float
)

STOCK_BAY_X: tuple[float, float] = (-0.34, 0.34)
STOCK_DOOR_Y: float = -0.58
STOCK_DOOR_Z: float = 0.48
CAR_BASE_Y: float = 0.86
CAR_DOOR_REL_Y: float = -0.34
CAR_DOOR_Z: float = 0.48


def _configure_defaults(spec: mujoco.MjSpec) -> dict[str, mujoco.MjsDefault]:
  """Configures solver options, visual settings, and default classes."""
  spec.compiler.degree = False
  spec.option.timestep = 0.002
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.solmix = mujoco.mjtSolMix.mjSOLMIX_SERIES
  spec.option.impratio = 10.0
  spec.option.fricmix = mujoco.mjtFricMix.mjFRICMIX_GEOMETRIC
  spec.option.iterations = 80
  spec.option.noslip_iterations = 4

  spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
  spec.visual.headlight.ambient = [0.32, 0.32, 0.34]
  spec.visual.headlight.specular = [0.15, 0.15, 0.15]
  spec.visual.rgba.haze = [0.12, 0.15, 0.19, 1.0]
  spec.visual.global_.azimuth = 135
  spec.visual.global_.elevation = -22
  spec.visual.map.znear = 0.02
  spec.stat.center = [-0.32, -0.15, 0.46]
  spec.stat.extent = 1.95

  main_def = spec.default
  main_def.geom.solref = [0.005, 1.0]
  main_def.geom.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]
  main_def.geom.condim = 4
  main_def.geom.friction = [0.85, 0.02, 0.005]
  main_def.joint.armature = 0.04
  main_def.joint.damping = [0.8, 0.0, 0.0]

  vis_def = spec.add_default('visual', main_def)
  vis_def.geom.group = 2
  vis_def.geom.contype = 0
  vis_def.geom.conaffinity = 0
  vis_def.geom.density = 0.0
  vis_def.geom.mass = 0.0

  col_def = spec.add_default('collision', main_def)
  col_def.geom.group = 3
  col_def.geom.contype = 1
  col_def.geom.conaffinity = 1
  col_def.geom.rgba = [0.20, 0.75, 0.35, 0.45]

  rubber_def = spec.add_default('rubber_pad', main_def)
  rubber_def.geom.condim = 4
  rubber_def.geom.friction = [1.5, 0.05, 0.01]
  rubber_def.geom.solref = [0.004, 1.0]

  return {
      'visual': vis_def,
      'collision': col_def,
      'rubber': rubber_def,
  }


def _add_materials_and_floor(spec: mujoco.MjSpec) -> None:
  """Adds industrial textures, materials, lighting, and factory floor."""
  spec.add_texture(
      type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
      builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
      rgb1=[0.22, 0.27, 0.34],
      rgb2=[0.07, 0.09, 0.12],
      width=512,
      height=3072,
  )
  spec.add_texture(
      name='factory_floor_tex',
      type=mujoco.mjtTexture.mjTEXTURE_2D,
      builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
      mark=mujoco.mjtMark.mjMARK_EDGE,
      rgb1=[0.24, 0.26, 0.29],
      rgb2=[0.20, 0.22, 0.25],
      markrgb=[0.35, 0.38, 0.42],
      width=256,
      height=256,
  )

  floor_mat = spec.add_material(
      name='factory_floor', texrepeat=[8, 8], texuniform=True, reflectance=0.08
  )
  floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'factory_floor_tex'

  spec.add_material(
      name='robot_orange', rgba=[0.92, 0.36, 0.07, 1.0], metallic=0.25, roughness=0.38
  )
  spec.add_material(
      name='dark_steel', rgba=[0.16, 0.18, 0.21, 1.0], metallic=0.65, roughness=0.42
  )
  spec.add_material(
      name='brushed_alu', rgba=[0.66, 0.70, 0.74, 1.0], metallic=0.75, roughness=0.32
  )
  spec.add_material(
      name='safety_yellow', rgba=[0.95, 0.76, 0.08, 1.0], metallic=0.1, roughness=0.45
  )
  spec.add_material(
      name='rubber_black', rgba=[0.09, 0.09, 0.10, 1.0], metallic=0.0, roughness=0.85
  )
  spec.add_material(
      name='suction_amber', rgba=[0.88, 0.62, 0.12, 1.0], metallic=0.05, roughness=0.75
  )
  spec.add_material(
      name='car_biw_white', rgba=[0.86, 0.88, 0.90, 1.0], metallic=0.45, roughness=0.30
  )
  spec.add_material(
      name='door_blue', rgba=[0.14, 0.42, 0.78, 1.0], metallic=0.55, roughness=0.26
  )
  spec.add_material(
      name='door_crimson', rgba=[0.74, 0.16, 0.18, 1.0], metallic=0.55, roughness=0.26
  )
  spec.add_material(
      name='tinted_glass', rgba=[0.10, 0.16, 0.21, 0.45], metallic=0.1, roughness=0.08
  )

  world = spec.worldbody
  world.add_light(
      name='key_light',
      pos=[1.2, -1.6, 3.0],
      dir=[-0.3, 0.4, -0.86],
      diffuse=[0.85, 0.85, 0.82],
      specular=[0.25, 0.25, 0.25],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
  )
  world.add_light(
      name='fill_light',
      pos=[-1.5, 1.5, 2.5],
      dir=[0.4, -0.4, -0.82],
      diffuse=[0.42, 0.45, 0.50],
      specular=[0.1, 0.1, 0.1],
      castshadow=False,
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
  )
  world.add_geom(
      name='floor',
      type=mujoco.mjtGeom.mjGEOM_PLANE,
      size=[0, 0, 0.05],
      material='factory_floor',
      condim=4,
      friction=[0.9, 0.02, 0.005],
  )

  # Visual safety floor perimeter tape around the cell.
  tape_segments = [
      ('tape_front', [0.0, -0.85, 0.002], [1.15, 0.018, 0.002]),
      ('tape_back', [0.0, 1.45, 0.002], [1.15, 0.018, 0.002]),
      ('tape_left', [-1.15, 0.30, 0.002], [0.018, 1.15, 0.002]),
      ('tape_right', [1.15, 0.30, 0.002], [0.018, 1.15, 0.002]),
  ]
  for name, pos, size in tape_segments:
    world.add_geom(
        name=name,
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=pos,
        size=size,
        material='safety_yellow',
        contype=0,
        conaffinity=0,
        group=2,
        mass=0.0,
    )


def _add_servo(
    spec: mujoco.MjSpec,
    name: str,
    target: str,
    kp: float,
    dampratio: float,
    force_limit: float,
    ctrl_range: tuple[float, float],
) -> None:
  """Adds a position servo actuator with explicit joint transmission."""
  act = spec.add_actuator(
      name=name,
      target=target,
      trntype=mujoco.mjtTrn.mjTRN_JOINT,
  )
  act.set_to_position(kp=kp, dampratio=dampratio)
  act.forcelimited = True
  act.forcerange = [-force_limit, force_limit]
  act.ctrllimited = True
  act.ctrlrange = list(ctrl_range)


def _add_factory_robot(
    spec: mujoco.MjSpec,
    defs: dict[str, mujoco.MjsDefault],
    include_environment_collisions: bool = True,
) -> None:
  """Adds the linear rail + 6-DOF industrial arm + dual-clamp/vacuum EOAT."""
  vis = defs['visual']
  col = defs['collision']
  rub = defs['rubber']
  world = spec.worldbody

  # Static linear rail bed along X at y = 0.
  rail_base = world.add_body(name='rail_base', pos=[0.0, 0.0, 0.0])
  rail_base.add_geom(
      vis,
      name='rail_bed_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, 0.035],
      size=[0.74, 0.14, 0.035],
      material='dark_steel',
  )
  for side, sy in (('left', 0.09), ('right', -0.09)):
    rail_base.add_geom(
        vis,
        name=f'rail_guide_{side}_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, sy, 0.080],
        size=[0.72, 0.018, 0.012],
        material='brushed_alu',
    )
  for end_name, sx in (('neg', -0.72), ('pos', 0.72)):
    rail_base.add_geom(
        vis,
        name=f'rail_bumper_{end_name}_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[sx, 0.0, 0.085],
        size=[0.02, 0.14, 0.020],
        material='safety_yellow',
    )
  if include_environment_collisions:
    rail_base.add_geom(
        col,
        name='rail_bed_col',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, 0.045],
        size=[0.74, 0.14, 0.045],
        mass=65.0,
    )

  # Linear carriage + riser pedestal.
  carriage = world.add_body(name='rail_carriage', pos=[0.0, 0.0, 0.092])
  carriage.add_joint(
      name='rail_x',
      type=mujoco.mjtJoint.mjJNT_SLIDE,
      axis=[1, 0, 0],
      range=[-0.55, 0.55],
      armature=0.4,
      damping=[2.0, 0.0, 0.0],
  )
  carriage.add_geom(
      vis,
      name='carriage_plate_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, 0.022],
      size=[0.16, 0.13, 0.022],
      material='dark_steel',
  )
  carriage.add_geom(
      vis,
      name='pedestal_col_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.0, 0.0, 0.140],
      size=[0.095, 0.100],
      material='dark_steel',
  )
  carriage.add_geom(
      col,
      name='carriage_col',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, 0.120],
      size=[0.14, 0.12, 0.115],
      mass=24.0,
  )

  # J1: Waist turret (z_world = 0.092 + 0.248 = 0.340 m).
  turret = carriage.add_body(name='waist_turret', pos=[0.0, 0.0, 0.248])
  turret.add_joint(
      name='j1_waist',
      type=mujoco.mjtJoint.mjJNT_HINGE,
      axis=[0, 0, 1],
      range=[-3.20, 3.20],
      armature=0.25,
      damping=[2.5, 0.0, 0.0],
  )
  turret.add_geom(
      vis,
      name='turret_cyl_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.0, 0.0, 0.055],
      size=[0.088, 0.055],
      material='robot_orange',
  )
  turret.add_geom(
      vis,
      name='turret_shoulder_yoke_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.03, 0.0, 0.115],
      size=[0.075, 0.070, 0.055],
      material='robot_orange',
  )
  turret.add_geom(
      col,
      name='turret_col',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.015, 0.0, 0.085],
      size=[0.085, 0.085],
      mass=12.0,
  )

  # J2: Shoulder pitch (z_world = 0.340 + 0.140 = 0.480 m, x_offset = +0.06 m).
  upper_arm = turret.add_body(name='upper_arm', pos=[0.06, 0.0, 0.140])
  upper_arm.add_joint(
      name='j2_shoulder',
      type=mujoco.mjtJoint.mjJNT_HINGE,
      axis=[0, 1, 0],
      range=[-1.80, 1.80],
      armature=0.22,
      damping=[2.0, 0.0, 0.0],
  )
  upper_arm.add_geom(
      vis,
      name='shoulder_hub_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.0, 0.0, 0.0],
      euler=[1.5708, 0.0, 0.0],
      size=[0.065, 0.078],
      material='dark_steel',
  )
  upper_arm.add_geom(
      vis,
      name='upper_arm_link_vis',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.0, 0.0, 0.0, 0.0, 0.0, 0.42],
      size=[0.052],
      material='robot_orange',
  )
  upper_arm.add_geom(
      col,
      name='upper_arm_col',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.0, 0.0, 0.04, 0.0, 0.0, 0.38],
      size=[0.052],
      mass=8.0,
  )

  # J3: Elbow pitch (0.42 m above shoulder). Forearm extends along +X.
  forearm = upper_arm.add_body(name='forearm', pos=[0.0, 0.0, 0.42])
  forearm.add_joint(
      name='j3_elbow',
      type=mujoco.mjtJoint.mjJNT_HINGE,
      axis=[0, 1, 0],
      range=[-2.35, 2.35],
      armature=0.16,
      damping=[1.6, 0.0, 0.0],
  )
  forearm.add_geom(
      vis,
      name='elbow_hub_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.0, 0.0, 0.0],
      euler=[1.5708, 0.0, 0.0],
      size=[0.056, 0.068],
      material='dark_steel',
  )
  forearm.add_geom(
      vis,
      name='forearm_rear_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[-0.045, 0.0, 0.02],
      size=[0.065, 0.052, 0.052],
      material='robot_orange',
  )
  forearm.add_geom(
      vis,
      name='forearm_tube_vis',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.0, 0.0, 0.0, 0.20, 0.0, 0.0],
      size=[0.042],
      material='robot_orange',
  )
  forearm.add_geom(
      col,
      name='forearm_col',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.02, 0.0, 0.0, 0.18, 0.0, 0.0],
      size=[0.042],
      mass=5.0,
  )

  # J4: Wrist roll around forearm +X.
  wrist_roll = forearm.add_body(name='wrist_roll', pos=[0.20, 0.0, 0.0])
  wrist_roll.add_joint(
      name='j4_wrist_roll',
      type=mujoco.mjtJoint.mjJNT_HINGE,
      axis=[1, 0, 0],
      range=[-3.14, 3.14],
      armature=0.06,
      damping=[0.7, 0.0, 0.0],
  )
  wrist_roll.add_geom(
      vis,
      name='wrist_roll_tube_vis',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.0, 0.0, 0.0, 0.18, 0.0, 0.0],
      size=[0.036],
      material='robot_orange',
  )
  wrist_roll.add_geom(
      col,
      name='wrist_roll_col',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.02, 0.0, 0.0, 0.16, 0.0, 0.0],
      size=[0.036],
      mass=2.6,
  )

  # J5: Wrist pitch around +Y.
  wrist_pitch = wrist_roll.add_body(name='wrist_pitch', pos=[0.18, 0.0, 0.0])
  wrist_pitch.add_joint(
      name='j5_wrist_pitch',
      type=mujoco.mjtJoint.mjJNT_HINGE,
      axis=[0, 1, 0],
      range=[-2.30, 2.30],
      armature=0.05,
      damping=[0.6, 0.0, 0.0],
  )
  wrist_pitch.add_geom(
      vis,
      name='wrist_pitch_hub_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.0, 0.0, 0.0],
      euler=[1.5708, 0.0, 0.0],
      size=[0.038, 0.046],
      material='dark_steel',
  )
  wrist_pitch.add_geom(
      vis,
      name='wrist_pitch_arm_vis',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.0, 0.0, 0.0, 0.08, 0.0, 0.0],
      size=[0.030],
      material='dark_steel',
  )
  wrist_pitch.add_geom(
      col,
      name='wrist_pitch_col',
      type=mujoco.mjtGeom.mjGEOM_CAPSULE,
      fromto=[0.01, 0.0, 0.0, 0.07, 0.0, 0.0],
      size=[0.030],
      mass=1.4,
  )

  # J6: Tool flange roll around +X.
  flange = wrist_pitch.add_body(name='tool_flange', pos=[0.08, 0.0, 0.0])
  flange.add_joint(
      name='j6_flange_roll',
      type=mujoco.mjtJoint.mjJNT_HINGE,
      axis=[1, 0, 0],
      range=[-3.14, 3.14],
      armature=0.03,
      damping=[0.4, 0.0, 0.0],
  )
  flange.add_geom(
      vis,
      name='flange_disk_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.012, 0.0, 0.0],
      euler=[0.0, 1.5708, 0.0],
      size=[0.038, 0.012],
      material='brushed_alu',
  )
  flange.add_geom(
      col,
      name='flange_col',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[0.012, 0.0, 0.0],
      euler=[0.0, 1.5708, 0.0],
      size=[0.036, 0.012],
      mass=0.8,
  )

  # EOAT: Dual-Pad Vacuum + Mechanical Clamp Door Tooling.
  # +X_ee is outward normal toward door; +Z_ee is up.
  eoat = flange.add_body(name='door_eoat', pos=[0.025, 0.0, 0.0])
  eoat.add_geom(
      vis,
      name='eoat_spine_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.015, 0.0, 0.0],
      size=[0.014, 0.022, 0.078],
      material='dark_steel',
  )
  eoat.add_geom(
      vis,
      name='eoat_crossbar_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.022, 0.0, 0.0],
      size=[0.012, 0.125, 0.016],
      material='brushed_alu',
  )
  eoat.add_geom(
      col,
      name='eoat_frame_col',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.018, 0.0, 0.0],
      size=[0.014, 0.120, 0.072],
      mass=1.2,
  )

  # Two high-friction suction cups extending along +X to x = 0.056 m.
  for side, sy in (('left', 0.095), ('right', -0.095)):
    eoat.add_geom(
        vis,
        name=f'vac_stem_{side}_vis',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.036, sy, 0.0],
        euler=[0.0, 1.5708, 0.0],
        size=[0.012, 0.012],
        material='brushed_alu',
    )
    eoat.add_geom(
        vis,
        name=f'vac_cup_{side}_vis',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.050, sy, 0.0],
        euler=[0.0, 1.5708, 0.0],
        size=[0.026, 0.006],
        material='suction_amber',
    )
    eoat.add_geom(
        rub,
        name=f'vac_cup_{side}_col',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.050, sy, 0.0],
        euler=[0.0, 1.5708, 0.0],
        size=[0.025, 0.006],
        group=3,
        mass=0.12,
        rgba=[0.90, 0.80, 0.15, 0.55],
    )

  # Upper & lower actuated parallel clamp jaws pinching the door pickup plate.
  for jaw_name, z_base, axis_dir, open_pos in (
      ('clamp_top', 0.068, -1, 0.0),
      ('clamp_bot', -0.068, 1, 0.0),
  ):
    jaw = eoat.add_body(name=jaw_name, pos=[0.022, 0.0, z_base])
    jaw.add_joint(
        name=f'j_{jaw_name}',
        type=mujoco.mjtJoint.mjJNT_SLIDE,
        axis=[0, 0, axis_dir],
        range=[0.0, 0.032],
        armature=0.01,
        damping=[2.0, 0.0, 0.0],
    )
    jaw.add_geom(
        vis,
        name=f'{jaw_name}_arm_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.026, 0.0, 0.0],
        size=[0.026, 0.036, 0.006],
        material='dark_steel',
    )
    jaw.add_geom(
        rub,
        name=f'{jaw_name}_pad_col',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.032, 0.0, 0.0],
        size=[0.020, 0.034, 0.006],
        group=3,
        mass=0.15,
        rgba=[0.90, 0.80, 0.15, 0.55],
    )
    _ = open_pos

  # Primary EOAT Tool Center Point (TCP) & Suction Site at pad face (x = 0.056).
  eoat.add_site(
      name='eoat_suction_site',
      pos=[0.056, 0.0, 0.0],
      type=mujoco.mjtGeom.mjGEOM_BOX,
      size=[0.006, 0.030, 0.018],
      group=4,
      rgba=[0.95, 0.25, 0.25, 0.40],
  )
  eoat.add_camera(
      name='eoat_cam',
      pos=[0.020, 0.0, 0.115],
      xyaxes=[0, -1, 0, 0, 0, 1],
      fovy=58,
  )

  # Self-collision exclusions for adjacent robot bodies.
  excludes = [
      ('rail_base', 'rail_carriage'),
      ('rail_carriage', 'waist_turret'),
      ('waist_turret', 'upper_arm'),
      ('upper_arm', 'forearm'),
      ('forearm', 'wrist_roll'),
      ('wrist_roll', 'wrist_pitch'),
      ('wrist_pitch', 'tool_flange'),
      ('tool_flange', 'door_eoat'),
      ('door_eoat', 'clamp_top'),
      ('door_eoat', 'clamp_bot'),
      ('clamp_top', 'clamp_bot'),
  ]
  for b1, b2 in excludes:
    spec.add_exclude(name=f'excl_{b1}_{b2}', bodyname1=b1, bodyname2=b2)

  # Position servo actuators (industrial-stiffness PD servos).
  _add_servo(spec, 'act_rail_x', 'rail_x', kp=8000.0, dampratio=0.85, force_limit=1200.0, ctrl_range=(-0.55, 0.55))
  _add_servo(spec, 'act_j1_waist', 'j1_waist', kp=3500.0, dampratio=0.85, force_limit=500.0, ctrl_range=(-3.20, 3.20))
  _add_servo(spec, 'act_j2_shoulder', 'j2_shoulder', kp=4500.0, dampratio=0.85, force_limit=600.0, ctrl_range=(-1.80, 1.80))
  _add_servo(spec, 'act_j3_elbow', 'j3_elbow', kp=3500.0, dampratio=0.85, force_limit=450.0, ctrl_range=(-2.35, 2.35))
  _add_servo(spec, 'act_j4_wrist_roll', 'j4_wrist_roll', kp=1600.0, dampratio=0.85, force_limit=180.0, ctrl_range=(-3.14, 3.14))
  _add_servo(spec, 'act_j5_wrist_pitch', 'j5_wrist_pitch', kp=2000.0, dampratio=0.85, force_limit=200.0, ctrl_range=(-2.30, 2.30))
  _add_servo(spec, 'act_j6_flange_roll', 'j6_flange_roll', kp=1200.0, dampratio=0.85, force_limit=140.0, ctrl_range=(-3.14, 3.14))
  _add_servo(spec, 'act_clamp_top', 'j_clamp_top', kp=450.0, dampratio=0.9, force_limit=110.0, ctrl_range=(0.0, 0.032))
  _add_servo(spec, 'act_clamp_bot', 'j_clamp_bot', kp=450.0, dampratio=0.9, force_limit=110.0, ctrl_range=(0.0, 0.032))


def _add_door_stock_rack(
    spec: mujoco.MjSpec, defs: dict[str, mujoco.MjsDefault]
) -> None:
  """Adds the line-side two-bay door dunnage rack at y = -0.58 m."""
  vis = defs['visual']
  col = defs['collision']
  rub = defs['rubber']
  rack = spec.worldbody.add_body(name='door_stock_rack', pos=[0.0, STOCK_DOOR_Y, 0.0])

  # Base frame rails.
  rack.add_geom(
      vis,
      name='rack_base_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, 0.025],
      size=[0.64, 0.14, 0.025],
      material='dark_steel',
  )
  rack.add_geom(
      col,
      name='rack_base_col',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, 0.135],
      size=[0.64, 0.14, 0.135],
      mass=40.0,
  )

  # Four support posts supporting the bay shelf at z = 0.27 m.
  for idx, px in enumerate((-0.58, -0.04, 0.04, 0.58)):
    rack.add_geom(
        vis,
        name=f'rack_post_{idx}_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[px, 0.0, 0.15],
        size=[0.025, 0.11, 0.12],
        material='dark_steel',
    )

  for bay_idx, bx in enumerate(STOCK_BAY_X):
    # Rubberized bottom cradle: top surface sits flush at z = 0.2995 m.
    rack.add_geom(
        vis,
        name=f'rack_bay{bay_idx}_cradle_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[bx, 0.0, 0.2845],
        size=[0.22, 0.045, 0.015],
        material='rubber_black',
    )
    rack.add_geom(
        rub,
        name=f'rack_bay{bay_idx}_cradle_col',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[bx, 0.0, 0.2845],
        size=[0.22, 0.045, 0.015],
        group=3,
        mass=2.0,
        rgba=[0.25, 0.55, 0.90, 0.45],
    )
    # Low front retainer lip (+Y side, top at z = 0.315 m; clears after +4 cm lift).
    rack.add_geom(
        vis,
        name=f'rack_bay{bay_idx}_front_lip_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[bx, 0.036, 0.300],
        size=[0.18, 0.008, 0.015],
        material='safety_yellow',
    )
    rack.add_geom(
        col,
        name=f'rack_bay{bay_idx}_front_lip_col',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[bx, 0.036, 0.300],
        size=[0.18, 0.008, 0.015],
        mass=0.5,
        rgba=[0.25, 0.55, 0.90, 0.45],
    )
    # Rear padded backrest posts (-Y side at y_local = -0.056, front face at -0.040 -> 18 mm clearance from door).
    for side, ox in (('l', -0.14), ('r', 0.14)):
      rack.add_geom(
          vis,
          name=f'rack_bay{bay_idx}_back_{side}_vis',
          type=mujoco.mjtGeom.mjGEOM_BOX,
          pos=[bx + ox, -0.056, 0.47],
          size=[0.018, 0.016, 0.19],
          material='dark_steel',
      )
      rack.add_geom(
          col,
          name=f'rack_bay{bay_idx}_back_{side}_col',
          type=mujoco.mjtGeom.mjGEOM_BOX,
          pos=[bx + ox, -0.056, 0.47],
          size=[0.018, 0.016, 0.19],
          mass=1.0,
          rgba=[0.25, 0.55, 0.90, 0.45],
      )
    # Side bay dividers.
    for side, ox in (('l', -0.265), ('r', 0.265)):
      rack.add_geom(
          vis,
          name=f'rack_bay{bay_idx}_side_{side}_vis',
          type=mujoco.mjtGeom.mjGEOM_BOX,
          pos=[bx + ox, 0.0, 0.305],
          size=[0.010, 0.045, 0.022],
          material='safety_yellow',
      )
      rack.add_geom(
          col,
          name=f'rack_bay{bay_idx}_side_{side}_col',
          type=mujoco.mjtGeom.mjGEOM_BOX,
          pos=[bx + ox, 0.0, 0.305],
          size=[0.010, 0.045, 0.022],
          mass=0.3,
          rgba=[0.25, 0.55, 0.90, 0.45],
      )


def _add_automotive_door(
    spec: mujoco.MjSpec,
    defs: dict[str, mujoco.MjsDefault],
    idx: int,
    spawn_pos: list[float],
    spawn_quat: list[float],
    paint_material: str,
) -> None:
  """Adds a movable automotive door with pickup boss, hinge pins, and latch."""
  vis = defs['visual']
  col = defs['collision']
  rub = defs['rubber']
  door = spec.worldbody.add_body(
      name=f'door_{idx}', pos=spawn_pos, quat=spawn_quat
  )
  door.add_freejoint(name=f'door_{idx}_free')

  # Lower stamped sheet-metal door body: z in [-0.18, +0.10], x in [-0.24, +0.24].
  door.add_geom(
      vis,
      name=f'door_{idx}_shell_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, -0.04],
      size=[0.24, 0.022, 0.14],
      material=paint_material,
  )
  door.add_geom(
      col,
      name=f'door_{idx}_shell_col',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, -0.04],
      size=[0.24, 0.022, 0.14],
      mass=4.2,
      rgba=[0.95, 0.55, 0.15, 0.50],
  )

  # Window frame (A-post, B-post, roof header) + tinted glass.
  frame_parts = [
      ('apost', [0.225, 0.0, 0.19], [0.015, 0.015, 0.10], 0.55),
      ('bpost', [-0.225, 0.0, 0.19], [0.015, 0.015, 0.10], 0.55),
      ('header', [0.0, 0.0, 0.28], [0.240, 0.015, 0.015], 0.70),
  ]
  for pname, ppos, psize, pmass in frame_parts:
    door.add_geom(
        vis,
        name=f'door_{idx}_{pname}_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=ppos,
        size=psize,
        material=paint_material,
    )
    door.add_geom(
        col,
        name=f'door_{idx}_{pname}_col',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=ppos,
        size=psize,
        mass=pmass,
        rgba=[0.95, 0.55, 0.15, 0.50],
    )

  door.add_geom(
      vis,
      name=f'door_{idx}_glass_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, 0.185],
      size=[0.205, 0.004, 0.085],
      material='tinted_glass',
  )

  # Exterior door handle & mirror stub on -Y_door skin.
  door.add_geom(
      vis,
      name=f'door_{idx}_handle_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[-0.155, -0.027, 0.015],
      size=[0.042, 0.008, 0.011],
      material='dark_steel',
  )
  door.add_geom(
      vis,
      name=f'door_{idx}_mirror_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.175, -0.040, 0.110],
      size=[0.026, 0.022, 0.018],
      material='dark_steel',
  )

  # Reinforced EOAT pickup/clamp boss on -Y_door outer face (z in [-0.036, +0.036]).
  door.add_geom(
      vis,
      name=f'door_{idx}_pickup_pad_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, -0.026, 0.0],
      size=[0.120, 0.004, 0.036],
      material='dark_steel',
  )
  door.add_geom(
      rub,
      name=f'door_{idx}_pickup_pad_col',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, -0.026, 0.0],
      size=[0.120, 0.004, 0.036],
      group=3,
      mass=0.25,
      rgba=[0.90, 0.80, 0.15, 0.55],
  )

  # Drop-in hinge pins on +X_door edge & latch pin on -X_door edge.
  for hname, hx, hz in (('hinge_top', 0.252, 0.04), ('hinge_bot', 0.252, -0.10)):
    door.add_geom(
        vis,
        name=f'door_{idx}_{hname}_pin_vis',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[hx, 0.0, hz - 0.010],
        size=[0.007, 0.016],
        material='brushed_alu',
    )
    door.add_geom(
        col,
        name=f'door_{idx}_{hname}_pin_col',
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        pos=[hx, 0.0, hz - 0.010],
        size=[0.006, 0.010],
        mass=0.10,
        rgba=[0.20, 0.75, 0.35, 0.50],
    )
    door.add_site(
        name=f'door_{idx}_{hname}',
        pos=[hx, 0.0, hz],
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[0.010],
        group=4,
        rgba=[0.15, 0.80, 0.85, 0.40],
    )

  door.add_geom(
      vis,
      name=f'door_{idx}_latch_pin_vis',
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[-0.248, 0.0, -0.03],
      euler=[0.0, 1.5708, 0.0],
      size=[0.006, 0.010],
      material='brushed_alu',
  )
  door.add_site(
      name=f'door_{idx}_latch',
      pos=[-0.250, 0.0, -0.03],
      type=mujoco.mjtGeom.mjGEOM_SPHERE,
      size=[0.010],
      group=4,
      rgba=[0.15, 0.80, 0.85, 0.40],
  )

  # EOAT pickup site: +X_site points into door (+Y_door), +Z_site points up (+Z_door).
  door.add_site(
      name=f'door_{idx}_pickup_site',
      pos=[0.0, -0.030, 0.0],
      xyaxes=[0, 1, 0, -1, 0, 0],
      type=mujoco.mjtGeom.mjGEOM_BOX,
      size=[0.006, 0.030, 0.018],
      group=4,
      rgba=[0.95, 0.25, 0.25, 0.38],
  )


def _add_car_body(
    spec: mujoco.MjSpec,
    defs: dict[str, mujoco.MjsDefault],
    car_x_offset: float,
    car_y_offset: float,
) -> None:
  """Adds the Car Body-in-White on factory skids with an open right-side door bay."""
  vis = defs['visual']
  col = defs['collision']
  car = spec.worldbody.add_body(
      name='car_body',
      pos=[car_x_offset, CAR_BASE_Y + car_y_offset, 0.0],
  )

  # 4 Assembly skid pedestals lifting chassis floorpan to z = 0.235 m.
  for idx, (sx, sy) in enumerate(
      ((-0.55, -0.26), (-0.55, 0.26), (0.55, -0.26), (0.55, 0.26))
  ):
    car.add_geom(
        vis,
        name=f'skid_{idx}_vis',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[sx, sy, 0.12],
        size=[0.040, 0.12],
        material='safety_yellow',
    )
    car.add_geom(
        col,
        name=f'skid_{idx}_col',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[sx, sy, 0.12],
        size=[0.040, 0.12],
        mass=8.0,
    )

  # Chassis floorpan + front/rear bulkheads + far (+Y) cabin wall + roof.
  structural_boxes = [
      ('floorpan', [0.0, 0.0, 0.245], [0.72, 0.34, 0.025], 45.0),
      ('front_bay', [0.51, 0.0, 0.42], [0.21, 0.34, 0.15], 35.0),
      ('rear_bay', [-0.51, 0.0, 0.45], [0.21, 0.34, 0.18], 35.0),
      ('left_wall_low', [0.0, 0.33, 0.43], [0.72, 0.025, 0.16], 20.0),
      ('left_wall_top', [0.0, 0.33, 0.815], [0.36, 0.025, 0.03], 8.0),
      ('roof_panel', [-0.02, 0.0, 0.838], [0.35, 0.34, 0.022], 18.0),
      # Open right-side (-Y) door aperture frame:
      ('rocker_sill', [0.0, CAR_DOOR_REL_Y, 0.265], [0.31, 0.034, 0.028], 10.0),
      ('a_pillar', [0.315, CAR_DOOR_REL_Y, 0.555], [0.032, 0.034, 0.275], 10.0),
      ('b_pillar', [-0.315, CAR_DOOR_REL_Y, 0.555], [0.032, 0.034, 0.275], 10.0),
      ('cant_rail', [0.0, CAR_DOOR_REL_Y, 0.838], [0.35, 0.034, 0.022], 8.0),
  ]
  for bname, bpos, bsize, bmass in structural_boxes:
    car.add_geom(
        vis,
        name=f'car_{bname}_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=bpos,
        size=bsize,
        material='car_biw_white',
    )
    car.add_geom(
        col,
        name=f'car_{bname}_col',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=bpos,
        size=bsize,
        mass=bmass,
    )

  # Windshield & rear glass pillars (visual structural realism).
  car.add_geom(
      vis,
      name='car_windshield_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.31, 0.0, 0.68],
      euler=[0.0, -0.62, 0.0],
      size=[0.008, 0.30, 0.16],
      material='tinted_glass',
  )
  car.add_geom(
      vis,
      name='car_rear_glass_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[-0.36, 0.0, 0.69],
      euler=[0.0, 0.72, 0.0],
      size=[0.008, 0.30, 0.14],
      material='tinted_glass',
  )

  # A-pillar hinge cradle shelves (clear of door_shell x<=0.240 and below pin tips).
  for hname, hz in (('hinge_top', 0.52), ('hinge_bot', 0.38)):
    car.add_geom(
        vis,
        name=f'car_{hname}_cradle_vis',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.264, CAR_DOOR_REL_Y, hz - 0.042],
        size=[0.012, 0.018, 0.006],
        material='dark_steel',
    )
    car.add_geom(
        col,
        name=f'car_{hname}_cradle_col',
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.264, CAR_DOOR_REL_Y, hz - 0.042],
        size=[0.012, 0.018, 0.006],
        mass=0.2,
    )
    car.add_site(
        name=f'car_{hname}',
        pos=[0.252, CAR_DOOR_REL_Y, hz],
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[0.011],
        group=4,
        rgba=[0.15, 0.80, 0.85, 0.35],
    )

  # B-pillar striker catch + site.
  car.add_geom(
      vis,
      name='car_latch_catch_vis',
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[-0.264, CAR_DOOR_REL_Y, 0.45],
      size=[0.010, 0.016, 0.016],
      material='dark_steel',
  )
  car.add_site(
      name='car_latch',
      pos=[-0.250, CAR_DOOR_REL_Y, 0.45],
      type=mujoco.mjtGeom.mjGEOM_SPHERE,
      size=[0.011],
      group=4,
      rgba=[0.15, 0.80, 0.85, 0.35],
  )
  car.add_site(
      name='car_door_target_site',
      pos=[0.0, CAR_DOOR_REL_Y, CAR_DOOR_Z],
      type=mujoco.mjtGeom.mjGEOM_BOX,
      size=[0.012, 0.012, 0.012],
      group=4,
      rgba=[0.20, 0.90, 0.40, 0.35],
  )


def build_robot_only_spec() -> mujoco.MjSpec:
  """Builds a clean robot-only MjSpec for Mink differential IK solving."""
  spec = mujoco.MjSpec()
  spec.modelname = 'factory_robot_ik'
  defs = _configure_defaults(spec)
  _add_materials_and_floor(spec)
  _add_factory_robot(spec, defs, include_environment_collisions=False)
  return spec


def build_cell_spec(
    car_x_offset: float = 0.0,
    car_y_offset: float = 0.0,
) -> mujoco.MjSpec:
  """Builds the complete automotive door-fitting factory cell MjSpec."""
  spec = mujoco.MjSpec()
  spec.modelname = 'automotive_door_cell'
  defs = _configure_defaults(spec)
  _add_materials_and_floor(spec)
  _add_factory_robot(spec, defs, include_environment_collisions=True)
  _add_door_stock_rack(spec, defs)

  # Spawn two doors in the stock rack, rotated 180 deg around Z so exterior (-Y_door) faces +Y toward robot.
  door_materials = ('door_blue', 'door_crimson')
  for idx, bx in enumerate(STOCK_BAY_X):
    _add_automotive_door(
        spec,
        defs,
        idx=idx,
        spawn_pos=[bx, STOCK_DOOR_Y, STOCK_DOOR_Z],
        spawn_quat=[0.0, 0.0, 0.0, 1.0],
        paint_material=door_materials[idx],
    )

  _add_car_body(spec, defs, car_x_offset=car_x_offset, car_y_offset=car_y_offset)

  # Dynamic equality constraints (disabled at t=0; activated by controller at physical contact):
  # 1) EOAT vacuum weld per door.
  for idx in range(len(STOCK_BAY_X)):
    eq = spec.add_equality(
        name=f'vac_weld_{idx}',
        type=mujoco.mjtEq.mjEQ_WELD,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        name1='eoat_suction_site',
        name2=f'door_{idx}_pickup_site',
        active=False,
    )
    eq.solref = [0.008, 1.0]
    eq.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]

  # 2) Car body A-pillar hinges (2x point connect = physical 1-DOF hinge) & B-pillar latch per door.
  for idx in range(len(STOCK_BAY_X)):
    for cname, s_car, s_door in (
        (f'car_hinge_top_{idx}', 'car_hinge_top', f'door_{idx}_hinge_top'),
        (f'car_hinge_bot_{idx}', 'car_hinge_bot', f'door_{idx}_hinge_bot'),
        (f'car_latch_{idx}', 'car_latch', f'door_{idx}_latch'),
    ):
      eq = spec.add_equality(
          name=cname,
          type=mujoco.mjtEq.mjEQ_CONNECT,
          objtype=mujoco.mjtObj.mjOBJ_SITE,
          name1=s_car,
          name2=s_door,
          active=False,
      )
      eq.solref = [0.008, 1.0]
      eq.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]

  # Set home keyframe so robot starts cleanly folded at HOME_Q.
  q0_init = np.zeros(spec.compile().nq, dtype=float)
  spec_tmp = spec.compile()
  data_tmp = mujoco.MjData(spec_tmp)
  for jname, val in zip(ARM_JOINT_NAMES, HOME_Q):
    data_tmp.joint(jname).qpos = val
  mujoco.mj_forward(spec_tmp, data_tmp)
  q0_init[:] = data_tmp.qpos
  key = spec.add_key(name='home')
  key.qpos = q0_init
  key.ctrl = np.concatenate([HOME_Q, np.zeros(len(CLAMP_ACTUATOR_NAMES))])

  return spec
