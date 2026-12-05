# Automotive Door Pick-and-Fit Factory Robot (MuJoCo + MuJoCo Studio)

A compact factory robotics simulation built in **MuJoCo** and **MuJoCo Studio** demonstrating an autonomous 7-DOF robot cell that picks automotive doors from a two-bay line-side stock rack and fits them onto a car body-in-white.

## System Overview

- **7-DOF Factory Robot (`cell_spec.py`)**:
  - Linear floor transfer rail (`rail_x`, ±0.550 m stroke)
  - 6-DOF articulated industrial arm (`j1_waist`..`j6_flange_roll`, max radial reach 1.016 m)
  - Dual-pad vacuum & actuated parallel-clamp EOAT (`clamp_top`, `clamp_bot`, `eoat_suction_site`, `eoat_cam`)
- **Line-Side Stock Rack & Doors (`cell_spec.py`)**:
  - Two-bay padded dunnage rack at `y = -0.580 m` (`Bay 0` Blue Primer, `Bay 1` Crimson Finish)
  - Doors modeled at `480 × 44 × 475 mm` (`6.50 kg`) with window frame, tinted glass, handle/mirror, pickup boss, A-pillar drop-in hinge pins (`140 mm` pitch), and B-pillar latch striker
- **Car Body-in-White (`cell_spec.py`)**:
  - Mounted on assembly skids at `y = +0.860 m` (door plane at `y = +0.520 m`) with open door aperture, A-pillar hinge cradles, and B-pillar striker catch
- **Differential IK & Pick-and-Fit Controller (`door_controller.py`)**:
  - 7-DOF Mink DLS + DAQP QP differential IK solver (`RobotIKSolver`)
  - Autonomous FSM (`DoorAssemblyController`): `PRE_PICK` → `APPROACH_PICK` → `GRASP` → `LIFT_FROM_STOCK` → `RETRACT_FROM_STOCK` → `SWING_TO_CAR` → `PRE_FIT_ALIGN` → `INSERT_DOOR` → `SEAT_AND_LATCH` → `RELEASE_AND_RETRACT` → `RETURN_HOME` → `VERIFY_SETTLED`
  - Physical site-based vacuum weld (`vac_weld_{slot}`) during transport and physical A-pillar hinge (`mjEQ_CONNECT`) + B-pillar latch engagement upon seating
- **Live MuJoCo Studio Dashboard (`sim_plugin.py`, `viewer_plugin.py`, `messages.py`)**:
  - Left-docked non-overlapping Dear ImGui dashboard displaying live phase, vacuum/clamp/hinge/latch state, fit position/angle error, TCP kinematics, Jacobian `sigma_min`, joint efforts, mechanical power, and cell dimensions
  - Supports **Auto-Demo Loop**, manual **Pick & Fit**, **Home**, **Latch / Unlatch** (swinging the fitted door on its A-pillar hinges), **Reset**, and live car body X/Y offset tuning

## Quick Start

### Option A: Browser 3D Twin (Static / Vercel-Ready)
Open `index.html` via any local static server (or deploy directly to Vercel from GitHub):
```bash
python3 -m http.server 8000
```
Then open `http://localhost:8000/`. Uses Three.js WebGL + analytical 7-DOF Jacobian DLS IK and displays the left-side technical dashboard.

### Option B: Full MuJoCo Rigid-Body Physics + MuJoCo Studio

#### 1. Create Environment & Install Dependencies
```bash
uv venv ~/.venvs/mujoco-studio --python 3.11
uv pip install --python ~/.venvs/mujoco-studio/bin/python "mujoco>=4.0.1" numpy scipy mink daqp
```

#### 2. Run Headless Verification
```bash
~/.venvs/mujoco-studio/bin/python verify_pick_and_fit.py
```
Runs full pick-and-fit verification across both stock bays (including shifted car body pose) and verifies settled position/orientation error after robot release and retreat.

#### 3. Launch Live MuJoCo Studio Viewer
If using the MuJoCo Studio sidecar daemon (`studiod.py`) or `mujoco.studio.launch_web`:
```bash
~/.venvs/mujoco-studio/bin/python /path/to/studiod.py --workspace_dir="$(pwd)"
```
Then open `http://localhost:8080/` in your browser.
