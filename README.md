# Automotive Door Pick-and-Fit Factory Robot (MuJoCo + MuJoCo Studio)

A compact factory robotics cell that picks automotive doors from a two-bay line-side stock rack (or a conveyor feed in the browser twin) and fits them onto a car body-in-white.

Two ways to explore it:

| Path | What you get |
| --- | --- |
| **Browser 3D twin** (`index.html` + `web/`) | Instant Three.js demo with an operator dashboard (cycle guide, EOAT/bay status, keyboard controls). Analytical Jacobian DLS IK — no MuJoCo install. |
| **Full MuJoCo + Studio** (Python) | Rigid-body physics, Mink/DAQP IK, physical vacuum welds & hinge/latch constraints, Dear ImGui dashboard. |

## Quick start — browser twin

```bash
python3 -m http.server 8000
```

Open [http://localhost:8000/](http://localhost:8000/).

Or deploy the static site (this repo includes `vercel.json`).

### Operator dashboard (left panel)

Controls stay in the dashboard column so they never overlay the robot meshes.

- **Operator Guide** — *Now* / *Next* / *Blocked* text tied to the live FSM phase
- **Cycle progress** — step bar + compact sequence stepper (includes *Wait belt* when Conveyor feed is on)
- **EOAT strip** — Vacuum · Clamps · Payload (which door is carried)
- **Bay cards** — Bay 0 / Bay 1 / Car fit. Rack mode: *In rack* · Conveyor mode: *On belt* / *At window* · either mode: *On EOAT* / *Fitted · latched|unlatched*
- **Belt status** — conveyor chip: approaching / at pick window / held on EOAT (Conveyor mode only)
- **Telemetry** — phase detail, grip/mount state, fit errors, TCP kinematics (expand *Kinematics* / *Dimensions* as needed)

### Feed modes (browser twin)

| Mode | Behavior |
| --- | --- |
| **Rack** (default) | Doors sit in the two static stock cradles. Pick & Fit starts `PRE_PICK` immediately. |
| **Conveyor** | Doors **ride** a line-side belt at constant velocity to bay pick windows. The arm enters `WAIT_CONVEYOR` until the door is held at the window, then runs Pick & Fit. After a fit the line **does not reset**: fitted BIW **departs**, station **clears** (next door already on the belt), empty BIW **arrives**, then wait/pick again on a **new door instance**. |

MuJoCo physics does **not** include a conveyor or car-line drive yet — kinetics below are browser-twin (rigid kinematic). A MuJoCo MJCF belt + welds can follow if contact-level fidelity is required.

#### Conveyor kinetic model (browser twin)

| Quantity | Model |
| --- | --- |
| Belt velocity | Constant `v_belt = beltSpeed × speedScale` (m/s) along **+X** while the drive runs |
| Belt visuals | Smooth rubber deck with scrolling UV + end pulleys (continuous while Conveyor mode is on; no mid-belt cargo paddles) |
| Door on belt | `ẋ = v_belt` (no slip). Pose `(x, stock Y, pick Z)`. Each pool door has a `#N` badge + tint variant |
| Pick window | When `x ≥ pickX − tol`, clamp `x = pickX`, hold `v_rel = 0`, set `doorReady` |
| Grasp | Belt instance → EOAT; a **new pool door** spawns upstream immediately (not the same mesh) |
| Spawn / ETA | Upstream at `CONVEYOR_SPAWN_X[bay]`; arrival ≈ `(pickX − spawnX) / v_belt` |
| Belt while carrying / line feed | Drive **keeps running** (including during BIW transfer) so continuous line motion stays obvious |
| Door pool | 4 instances per bay; fitted door recycles only after it rides off with the departing BIW |
| Car line feed | After `DONE`: `DEPART_CAR` → `CLEAR_STATION` → `ARRIVE_BIW` (new `BIW-NN` placard) → `WAIT_CONVEYOR` → Pick & Fit on the **same bay** |

### Controls

| Control | Action |
| --- | --- |
| **Auto-Demo Loop** | Repeats the selected bay on successive car bodies (same-side line feed) |
| **Pick & Fit** | Start (or confirm-restart) a cycle for the selected stock bay |
| **Abort** | Stop auto-demo, restore doors (rack cradles or conveyor spawn), idle the arm (confirm) |
| **Home** | Return arm to home; warns if a door is still on the EOAT |
| **Latch / Unlatch** | After a fit is done — swing the door on A-pillar hinges |
| **Reset** | Restore feed + idle (confirms if a cycle is active) |
| **Door feed** | **Rack** / **Conveyor** toggle under the dashboard header (always visible) and again at the top of **Cell Controls**. Operator Guide → Belt → *Change Door feed…* jumps there. |
| **Stock / Speed / Belt / Car X·Y** | Bay selection, playback speed, belt speed (Conveyor), car body offset |

Mid-cycle, **Pick & Fit** becomes **Restart…** and asks for confirmation. **Latch** stays disabled until the cycle reaches Done/Idle with a fitted door. In Conveyor mode, starting Pick & Fit while the door is still approaching shows *Blocked: door not yet at pick window*.

### Keyboard shortcuts

Focus the page (not a text field), then:

| Key | Action |
| --- | --- |
| `P` | Pick & Fit / Restart… |
| `H` | Home |
| `L` | Latch / Unlatch |
| `R` | Reset |
| `A` | Toggle Auto-Demo |
| `Esc` | Cancel confirm dialog, or Abort |

3D view: drag to orbit · scroll to zoom · right-drag to pan.

### Pick-and-fit sequence

Conveyor mode lengthens the operator-visible FSM into continuous line operation (rack mode skips the belt/line steps):

`WAIT_CONVEYOR` → `PRE_PICK` → … → `DONE` → `DEPART_CAR` → `CLEAR_STATION` → `ARRIVE_BIW` → `WAIT_CONVEYOR` → …

| Step | What you should see |
| --- | --- |
| `WAIT_CONVEYOR` | Door `#N` rides / holds at the pick window; belt chevrons keep scrolling |
| `PRE_PICK` … `DONE` | Existing pick-and-fit motion; post-grasp a **new** door spawns upstream |
| `DEPART_CAR` | Fitted `BIW-NN` + door leave station along **+X** (not a snap reset) |
| `CLEAR_STATION` | Aperture empty; next distinct door is on the belt (spawned at grasp or here) |
| `ARRIVE_BIW` | New empty `BIW-(NN+1)` arrives from **−X** |

The browser twin mirrors this FSM with analytical IK; the Python controller drives the rack-fed stages under MuJoCo physics (no MJCF conveyor / car line yet).

## System overview

- **7-DOF factory robot** (`cell_spec.py`): floor rail `rail_x` (±0.550 m), 6-DOF arm (`j1_waist`…`j6_flange_roll`, max radial reach 1.016 m), dual-pad vacuum + parallel clamps
- **Stock rack & doors**: Y = −0.580 m; Bay 0 Blue Primer / Bay 1 Crimson Finish; door `480 × 44 × 475 mm`, 6.50 kg; A-pillar hinge pins at 140 mm pitch
- **Car body-in-white**: skids at Y = +0.860 m; door plane Y = +0.520 m; hinge cradles + B-pillar latch
- **Controller** (`door_controller.py`): Mink DLS + DAQP QP IK; vacuum weld during transport; A-pillar `mjEQ_CONNECT` + latch on seat
- **MuJoCo Studio UI** (`sim_plugin.py`, `viewer_plugin.py`, `messages.py`): left-docked Dear ImGui dashboard (phase, grip/mount, fit error, TCP, σ_min, efforts, power)

## Repo layout

```
index.html          Browser twin shell + operator dashboard markup
web/app.js          Three.js scene, analytical IK, FSM twin, UI bindings
web/styles.css      Dashboard layout (controls stay out of the viewport)
cell_spec.py        MuJoCo MJCF cell: robot, rack, doors, car BIW
door_controller.py  Differential IK + DoorAssemblyController FSM
sim_plugin.py       Studio sim plugin / messaging
viewer_plugin.py    Studio viewer / ImGui dashboard
messages.py         Shared UI message types
verify_pick_and_fit.py   Headless pick-and-fit verification
vercel.json         Static deploy config
```

## Full MuJoCo + MuJoCo Studio

### 1. Environment

```bash
uv venv ~/.venvs/mujoco-studio --python 3.11
uv pip install --python ~/.venvs/mujoco-studio/bin/python "mujoco>=4.0.1" numpy scipy mink daqp
```

### 2. Headless verification

```bash
~/.venvs/mujoco-studio/bin/python verify_pick_and_fit.py
```

Runs pick-and-fit across both stock bays (including shifted car pose) and checks settled pose after release.

### 3. Live Studio viewer

With the MuJoCo Studio sidecar (`studiod.py`) or `mujoco.studio.launch_web`:

```bash
~/.venvs/mujoco-studio/bin/python /path/to/studiod.py --workspace_dir="$(pwd)"
```

Then open [http://localhost:8080/](http://localhost:8080/).
