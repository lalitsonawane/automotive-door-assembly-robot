"""Viewer-side Dear ImGui technical dashboard docked cleanly on the left."""

from __future__ import annotations

import os
import pathlib

from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

import cell_spec
import messages as user_messages

imgui = app_plugins.imgui

WORKSPACE_DIR = pathlib.Path(os.path.abspath(__file__)).parent
DOOR_LABELS = ('Bay 0: Blue Primer', 'Bay 1: Crimson Finish')
MAX_ARM_REACH_M = 1.016


class ViewerPlugin(plugin.ViewerPlugin):
  """Compact left-docked technical dashboard for the automotive door cell."""

  car_x_offset: float = 0.0
  car_y_offset: float = 0.0
  stock_slot: int = 0
  cycle_speed: float = 1.0
  auto_loop: bool = True
  telemetry: user_messages.CellTelemetry = user_messages.CellTelemetry()
  window_open: bool = True

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.CellTelemetry) -> None:
    self.telemetry = snapshot

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.telemetry = user_messages.CellTelemetry()

  def _send_config(self) -> None:
    self.viewer.send_to_sim(
        user_messages.CellConfig(
            car_x_offset=self.car_x_offset,
            car_y_offset=self.car_y_offset,
            stock_slot=self.stock_slot,
            cycle_speed=self.cycle_speed,
            auto_loop=self.auto_loop,
        )
    )

  def _send_command(self, action: str) -> None:
    self.viewer.send_to_sim(
        user_messages.CommandEvent(action=action, slot=self.stock_slot)
    )

  def _kv_table(
      self, table_id: str, rows: list[tuple[str, str]]
  ) -> None:
    flags = (
        int(imgui.TableFlags.BordersInnerH)
        | int(imgui.TableFlags.SizingStretchProp)
        | int(imgui.TableFlags.NoPadOuterX)
    )
    if imgui.BeginTable(table_id, 2, flags):
      imgui.TableSetupColumn('Param', int(imgui.TableColumnFlags.WidthFixed))
      imgui.TableSetupColumn('Value', int(imgui.TableColumnFlags.WidthStretch))
      for label, val in rows:
        imgui.TableNextRow()
        imgui.TableNextColumn()
        imgui.TextUnformatted(label)
        imgui.TableNextColumn()
        imgui.TextUnformatted(val)
      imgui.EndTable()

  def _build_controls_gui(self) -> None:
    loop_changed, new_loop = imgui.Checkbox(
        'Auto-Demo Loop###AutoDemoLoopChk', self.auto_loop
    )
    if loop_changed:
      self.auto_loop = new_loop
      self._send_config()

    if imgui.Button('Pick & Fit###StartPickAndFitBtn'):
      self.auto_loop = False
      self._send_config()
      self._send_command('start_pick_and_fit')
    imgui.SetItemTooltip(
        'Pick selected door from stock rack\nand fit onto car body hinges/latch.'
    )
    imgui.SameLine()
    if imgui.Button('Home###HomeRobotBtn'):
      self.auto_loop = False
      self._send_command('home_robot')
    imgui.SameLine()
    if imgui.Button('Latch###ToggleUnlatchBtn'):
      self.auto_loop = False
      self._send_command('toggle_unlatch')
    imgui.SetItemTooltip('Unlatch/latch fitted door on A-pillar hinges.')
    imgui.SameLine()
    if imgui.Button('Reset###ResetCellBtn'):
      self._send_command('reset_cell')

    flags = (
        int(imgui.TableFlags.SizingStretchProp)
        | int(imgui.TableFlags.NoPadOuterX)
    )
    if imgui.BeginTable('##cell_controls_table', 2, flags):
      imgui.TableSetupColumn('Label', int(imgui.TableColumnFlags.WidthFixed))
      imgui.TableSetupColumn('Control', int(imgui.TableColumnFlags.WidthStretch))

      imgui.TableNextRow()
      imgui.TableNextColumn()
      imgui.AlignTextToFramePadding()
      imgui.TextUnformatted('Stock')
      imgui.TableNextColumn()
      imgui.SetNextItemWidth(-1)
      slot_changed, new_slot = imgui.Combo(
          '##stock_slot', self.stock_slot, list(DOOR_LABELS)
      )
      if slot_changed:
        self.stock_slot = new_slot
        self._send_config()

      imgui.TableNextRow()
      imgui.TableNextColumn()
      imgui.AlignTextToFramePadding()
      imgui.TextUnformatted('Speed')
      imgui.TableNextColumn()
      imgui.SetNextItemWidth(-1)
      spd_changed, new_spd = imgui.SliderFloat(
          '##cycle_speed', self.cycle_speed, 0.4, 2.0, '%.2fx'
      )
      if spd_changed:
        self.cycle_speed = new_spd
        self._send_config()

      imgui.TableNextRow()
      imgui.TableNextColumn()
      imgui.AlignTextToFramePadding()
      imgui.TextUnformatted('Car X')
      imgui.TableNextColumn()
      imgui.SetNextItemWidth(-1)
      cx_changed, new_cx = imgui.SliderFloat(
          '##car_x_offset', self.car_x_offset, -0.12, 0.12, '%+.3f m'
      )

      imgui.TableNextRow()
      imgui.TableNextColumn()
      imgui.AlignTextToFramePadding()
      imgui.TextUnformatted('Car Y')
      imgui.TableNextColumn()
      imgui.SetNextItemWidth(-1)
      cy_changed, new_cy = imgui.SliderFloat(
          '##car_y_offset', self.car_y_offset, -0.08, 0.08, '%+.3f m'
      )
      if cx_changed or cy_changed:
        self.car_x_offset = new_cx
        self.car_y_offset = new_cy
        self._send_config()

      imgui.EndTable()

  def _build_live_telemetry_gui(self) -> None:
    t = self.telemetry
    imgui.TextUnformatted(f'Phase: {t.phase} (Door {t.active_slot})')
    imgui.TextWrapped(t.phase_detail)
    imgui.Spacing()

    self._kv_table(
        '##fit_status_tbl',
        [
            ('Vacuum / Clamps', f'{"ON" if t.vacuum_on else "OFF"} / {"CLOSED" if t.clamp_closed else "OPEN"}'),
            ('Hinges / Latch', f'{"SEATED" if t.hinge_engaged else "OPEN"} / {"LOCKED" if t.latch_engaged else "OPEN"}'),
            ('Fit Pos / Ang Err', f'{t.door_fit_pos_err_mm:.2f} mm / {t.door_fit_ang_err_deg:.2f} deg'),
            ('Hinge / Latch Gap', f'{t.hinge_gap_mm:.1f} mm / {t.latch_gap_mm:.1f} mm'),
            ('Cycle / Total', f'{t.cycle_elapsed_s:.2f} s / {t.completed_cycles} done'),
            ('Verification', 'PASS' if t.fit_verified else 'RUNNING / IDLE'),
        ],
    )

  def _build_kinematics_dynamics_gui(self) -> None:
    t = self.telemetry
    reach_pct = 100.0 * t.radial_reach_m / MAX_ARM_REACH_M
    self._kv_table(
        '##kin_dyn_tbl',
        [
            ('TCP (X, Y, Z)', f'{t.ee_pos[0]:+.3f}, {t.ee_pos[1]:+.3f}, {t.ee_pos[2]:+.3f} m'),
            ('TCP Linear Vel', f'{t.ee_speed_mps:.3f} m/s'),
            ('Radial Reach', f'{t.radial_reach_m:.3f} m ({reach_pct:.0f}% max)'),
            ('Jacobian sigma_min', f'{t.sigma_min:.3f}'),
            ('Carried Payload', f'{t.payload_kg:.2f} kg ({t.payload_kg * 9.81:.1f} N)'),
            ('Mech Power Sum', f'{t.total_power_w:.1f} W'),
        ],
    )

    if t.joint_q and t.actuator_forces:
      flags = (
          int(imgui.TableFlags.BordersInnerH)
          | int(imgui.TableFlags.SizingStretchProp)
          | int(imgui.TableFlags.NoPadOuterX)
      )
      if imgui.BeginTable('##joint_calc_tbl', 3, flags):
        imgui.TableSetupColumn('Axis', int(imgui.TableColumnFlags.WidthFixed))
        imgui.TableSetupColumn('Pos', int(imgui.TableColumnFlags.WidthStretch))
        imgui.TableSetupColumn('Effort', int(imgui.TableColumnFlags.WidthStretch))
        imgui.TableHeadersRow()
        for name, qv, fv in zip(
            cell_spec.ARM_JOINT_NAMES, t.joint_q, t.actuator_forces
        ):
          q_unit = 'm' if name == 'rail_x' else 'rad'
          f_unit = 'N' if name == 'rail_x' else 'Nm'
          short_name = name.replace('j', 'J').replace('_', ' ')
          imgui.TableNextRow()
          imgui.TableNextColumn()
          imgui.TextUnformatted(short_name)
          imgui.TableNextColumn()
          imgui.TextUnformatted(f'{qv:+.3f}{q_unit}')
          imgui.TableNextColumn()
          imgui.TextUnformatted(f'{fv:+.1f}{f_unit}')
        imgui.EndTable()

  def _build_dimensions_gui(self) -> None:
    self._kv_table(
        '##specs_tbl',
        [
            ('DOFs', '7 (1 Rail + 6 Arm) + 2 Clamps'),
            ('Rail Stroke', '+-0.550 m (1.100 m span)'),
            ('Link Lengths', 'L1=0.420 m, L2=0.380 m'),
            ('Turret / Shoulder Z', '0.340 m / 0.480 m'),
            ('Wrist + EOAT', '0.166 m (Max R=1.016 m)'),
            ('EOAT Grip', '2x D52mm vac + 32mm clamp'),
            ('Door Size (WxTxH)', '480 x 44 x 475 mm (6.50 kg)'),
            ('Hinge Pin Pitch', '140 mm (Z=0.38 / 0.52 m)'),
            ('Stock Rack', 'Y=-0.580 m, Bays X=+-0.340 m'),
            ('Car Door Bay', 'Y=+0.520 m (566 x 515 mm)'),
            ('Physics Step', 'dt=2 ms, IMPLICITFAST'),
            ('IK Solver', 'Mink DLS + DAQP QP'),
        ],
    )

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    io = imgui.GetIO()
    disp_w = float(io.DisplaySize.x) if io.DisplaySize.x > 0 else 1280.0
    disp_h = float(io.DisplaySize.y) if io.DisplaySize.y > 0 else 720.0
    panel_w = min(295.0, max(235.0, disp_w * 0.27))
    panel_h = max(240.0, disp_h - 56.0)
    imgui.SetNextWindowPos(imgui.Vec2(8.0, 28.0), int(imgui.Cond.Always))
    imgui.SetNextWindowSize(
        imgui.Vec2(panel_w, panel_h), int(imgui.Cond.Always)
    )
    win_flags = int(imgui.WindowFlags.NoMove) | int(imgui.WindowFlags.NoResize)
    expanded, self.window_open = imgui.Begin(
        'Robot Cell Dashboard###AutomotiveDoorCellWindow',
        self.window_open,
        win_flags,
    )
    try:
      if not expanded:
        return
      self._build_controls_gui()
      imgui.Separator()
      if imgui.CollapsingHeader(
          'Cycle & Fit Telemetry###FitTelemetryHdr',
          int(imgui.TreeNodeFlags.DefaultOpen)
          if hasattr(imgui, 'TreeNodeFlags')
          else 0,
      ):
        self._build_live_telemetry_gui()
      if imgui.CollapsingHeader(
          'Kinematics & Dynamics###KinDynHdr',
          int(imgui.TreeNodeFlags.DefaultOpen)
          if hasattr(imgui, 'TreeNodeFlags')
          else 0,
      ):
        self._build_kinematics_dynamics_gui()
      if imgui.CollapsingHeader(
          'Cell & Hardware Dimensions###DimensionsHdr',
          int(imgui.TreeNodeFlags.DefaultOpen)
          if hasattr(imgui, 'TreeNodeFlags')
          else 0,
      ):
        self._build_dimensions_gui()
    finally:
      imgui.End()
