"""Shared message definitions between sim_plugin.py and viewer_plugin.py."""

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class CellConfig(messages.Snapshot):
  """UI -> sim: factory cell layout and cycle parameters."""

  car_x_offset: float = 0.0
  car_y_offset: float = 0.0
  stock_slot: int = 0
  cycle_speed: float = 1.0
  auto_loop: bool = True


@dataclasses.dataclass(frozen=True)
class CommandEvent(messages.Event):
  """UI -> sim: discrete operator commands."""

  action: str  # 'start_pick_and_fit', 'reset_cell', 'home_robot', 'toggle_unlatch', 'bake_xml'
  slot: int = 0


@dataclasses.dataclass(frozen=True)
class CellTelemetry(messages.Snapshot):
  """sim -> UI: live factory robot and door-fit telemetry."""

  sim_time: float = 0.0
  phase: str = 'IDLE'
  phase_detail: str = 'Ready to pick door from stock.'
  active_slot: int = 0
  vacuum_on: bool = False
  clamp_closed: bool = False
  hinge_engaged: bool = False
  latch_engaged: bool = False
  door_fit_pos_err_mm: float = 999.0
  door_fit_ang_err_deg: float = 180.0
  ee_pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
  ee_speed_mps: float = 0.0
  radial_reach_m: float = 0.0
  sigma_min: float = 0.0
  payload_kg: float = 0.0
  total_power_w: float = 0.0
  hinge_gap_mm: float = 0.0
  latch_gap_mm: float = 0.0
  actuator_forces: tuple[float, ...] = ()
  joint_q: tuple[float, ...] = ()
  cycle_elapsed_s: float = 0.0
  completed_cycles: int = 0
  fit_verified: bool = False
