"""Headless end-to-end physics verification for door pick-and-fit."""

from __future__ import annotations

import sys
import mujoco
import numpy as np

import cell_spec
import door_controller


def run_case(slot: int, car_x_offset: float = 0.0, car_y_offset: float = 0.0) -> bool:
  print(f'\n=== Verifying slot={slot}, car_offset=({car_x_offset:+.3f}, {car_y_offset:+.3f}) ===')
  model = cell_spec.build_cell_spec(
      car_x_offset=car_x_offset, car_y_offset=car_y_offset
  ).compile()
  data = mujoco.MjData(model)
  mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
  mujoco.mj_forward(model, data)

  ctrl = door_controller.DoorAssemblyController()
  ctrl.reset(model, data)
  # Settle stock doors briefly before starting cycle.
  for _ in range(100):
    mujoco.mj_step(model, data)

  ctrl.start_cycle(slot=slot, model=model, data=data)
  last_phase = None
  max_steps = 8000  # 16.0 s simulated time
  for _ in range(max_steps):
    ctrl.step(model, data)
    mujoco.mj_step(model, data)
    if ctrl.status.phase != last_phase:
      last_phase = ctrl.status.phase
      print(f'  t={data.time:5.2f}s | {last_phase:<20s} | {ctrl.status.detail}')
    if ctrl.status.phase == 'DONE':
      break

  pos_err_mm, ang_err_deg = ctrl.measure_fit_error(data, slot)
  print(
      f'Result: verified={ctrl.status.fit_verified}, '
      f'pos_err={pos_err_mm:.2f} mm, ang_err={ang_err_deg:.2f} deg, '
      f'hinge={ctrl.status.hinge_engaged}, latch={ctrl.status.latch_engaged}'
  )
  return ctrl.status.fit_verified


def main() -> int:
  ok0 = run_case(slot=0, car_x_offset=0.0, car_y_offset=0.0)
  ok1 = run_case(slot=1, car_x_offset=0.06, car_y_offset=-0.04)
  if ok0 and ok1:
    print('\nALL HEADLESS PICK-AND-FIT CHECKS PASSED!')
    return 0
  print('\nPICK-AND-FIT CHECK FAILED!')
  return 1


if __name__ == '__main__':
  sys.exit(main())
