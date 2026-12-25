# Automotive Door Pick-and-Fit Factory Robot

A factory robotics cell that picks automotive doors and fits them onto a car body-in-white (BIW). The **browser twin** is the operator-facing path; the Python/MuJoCo stack remains for physics verification. A native **macOS operator app** lives alongside both.

| Path | What you get |
| --- | --- |
| **Browser 3D twin** (`index.html` + `web/`) | Instant Three.js dual-side cell + operator dashboard. Analytical Jacobian DLS IK — no MuJoCo install. |
| **macOS operator app** (`macos/DoorCellOperator`) | Native SwiftUI dashboard + SceneKit dual-side cell. Rack/Conveyor feed, Auto-Demo, Andon, EOAT, and Pick & Fit cycle. |
| **Full MuJoCo + Studio** (Python) | Rigid-body physics, Mink/DAQP IK, vacuum welds & hinge/latch constraints, Dear ImGui dashboard. Rack-fed today (no MJCF conveyor yet). |

**Baseline:** `dacf517` (Antigravity / hydrogen dual-station + car conveyor fixes on `main`). Prefer continuing from this SHA rather than redoing earlier conveyor UI-only passes.

## Run it

### Production

**Live demo:** [https://automotive-door-assembly-robot.vercel.app](https://automotive-door-assembly-robot.vercel.app)

Static deploy via `vercel.json` from the repo root.

### Local (browser twin)

```bash
# from the repo root
python3 -m http.server 8000
```

Open [http://localhost:8000/](http://localhost:8000/).

No build step — `index.html` loads Three.js from a CDN import map and `web/app.js` as an ES module.

### macOS operator app

Requires macOS 14+ and Xcode.

```bash
open macos/DoorCellOperator/DoorCellOperator.xcodeproj
```

Or from the project directory:

```bash
xcodebuild -project macos/DoorCellOperator/DoorCellOperator.xcodeproj -scheme DoorCellOperator -configuration Debug
```

The window is a native operator console: left dashboard (Door feed, Operator Guide, EOAT, bay cards, Andon, Cell Controls) and a SceneKit dual-side cell on the right. Keyboard shortcuts match the browser twin (`P` / `H` / `L` / `R` / `A` / `Esc`). The browser twin and Python/MuJoCo stack are unchanged.

## Operator dashboard

Controls stay in the left column so they never overlay the robot meshes.

![Door feed Rack under the dashboard header](docs/assets/door-feed-rack.png)

- **Door feed** — **Rack** / **Conveyor** toggle under the header (always visible) and again at the top of **Cell Controls**
- **Operator Guide** — *Now* / *Next* / *Blocked* tied to the live FSM phase
- **Cycle progress** — step bar + sequence stepper (includes *Wait belt* and line-feed steps in Conveyor mode)
- **EOAT strip** — Vacuum · Clamps · Payload
- **Bay / car cards** — Bay 0 / Bay 1 / Car fit status
- **Signal** — Andon R/A/G pill (Conveyor / dual-station line)
- **Belt status** — approaching / at pick window / held on EOAT / line-feed text
- **Telemetry** — phase detail, grip/mount, fit errors, TCP kinematics

## Door feed: Rack vs Conveyor

| Mode | Behavior |
| --- | --- |
| **Rack** (default) | Doors sit in the two static stock cradles. Pick & Fit starts `PRE_PICK` immediately. |
| **Conveyor** | Doors **ride** line-side belts at constant velocity to bay pick windows. The arm enters `WAIT_CONVEYOR` until the door is held at the window, then runs Pick & Fit. After a fit the line **does not reset**: fitted BIW **departs**, station **clears**, empty BIW **arrives**, then wait/pick again on a **new door instance**. |

![Conveyor door feed selected](docs/assets/door-feed-conveyor.png)

MuJoCo physics does **not** include a conveyor or car-line drive yet — continuous line kinetics below are browser-twin (rigid kinematic).

### Conveyor kinetic model (browser twin)

| Quantity | Model |
| --- | --- |
| Belt velocity | Constant `v_belt = beltSpeed × speedScale` (m/s) along **+X** while the drive runs |
| Belt visuals | Smooth rubber deck with scrolling UV + end pulleys (both sides); no mid-belt cargo paddles |
| Door on belt | `ẋ = v_belt` (no slip). Pose `(x, stock Y, pick Z)`. Pool doors have `#N` badges + tint variants |
| Pick window | When `x ≥ pickX − tol`, clamp `x = pickX`, hold `v_rel = 0`, set `doorReady` |
| Grasp | Belt instance → EOAT; a **new pool door** spawns upstream immediately |
| Spawn / gap | Upstream at `CONVEYOR_SPAWN_X[bay]`; Bay 1 spawns ahead of Bay 0; min gap prevents overlap |
| Belt while carrying / line feed | Drive **keeps running** (including during BIW transfer) |
| Car line feed | After both sides done (green Andon): `DEPART_CAR` → `CLEAR_STATION` → `ARRIVE_BIW` → `WAIT_CONVEYOR` |

## Continuous line behavior

![Door waiting at pick window](docs/assets/line-wait-belt.png)

Conveyor mode lengthens the operator-visible FSM into continuous line operation (rack mode skips belt/line steps):

`WAIT_CONVEYOR` → `PRE_PICK` → … → `DONE` → `DEPART_CAR` → `CLEAR_STATION` → `ARRIVE_BIW` → `WAIT_CONVEYOR` → …

| Step | What you should see |
| --- | --- |
| `WAIT_CONVEYOR` | Door `#N` rides / holds at the pick window; belt UV keeps scrolling |
| `PRE_PICK` … `DONE` | Pick-and-fit motion; post-grasp a **new** door spawns upstream |
| `DEPART_CAR` | Fitted `BIW-NN` + doors leave station along **+X** (not a snap reset) |
| `CLEAR_STATION` | Aperture empty; next distinct door is on the belt |
| `ARRIVE_BIW` | New empty `BIW-(NN+1)` arrives from the wait gate / **−X** |

![BIW departing after fit](docs/assets/line-depart-car.png)

![Next BIW arriving](docs/assets/line-arrive-biw.png)

**Andon signal (browser twin):**

| Color | Meaning |
| --- | --- |
| **Red** | Hold next BIW at the wait gate — fitting still required |
| **Amber** | Settle / arrive transition |
| **Green** | Both sides fitted (or depart/clear in progress) — next BIW may advance |

## Dual-side cell (browser twin)

As of `dacf517`, the twin is a **mirrored dual station** around the car conveyor:

![Dual-side layout diagram](docs/assets/dual-side-layout.svg)

| Side | Label | Role |
| --- | --- | --- |
| **0** | Right (−Y) | Bay 0 Blue Primer robot + door belt |
| **1** | Left (+Y) | Bay 1 Crimson Finish robot + door belt (mirrored) |

Each side has its own hardware group (`stationHW[0/1]`), door pool, EOAT, and FSM. Auto-Demo repeats the **selected stock bay** on successive car bodies (same-side line feed). The car skid conveyor queues the next BIW at `CAR_WAIT_X` until the station signal goes green.

![Grasp with conveyor payload](docs/assets/conveyor-grasp.png)

## Controls

| Control | Action |
| --- | --- |
| **Auto-Demo Loop** | Repeats the selected bay on successive car bodies (same-side line feed) |
| **Pick & Fit** | Start (or confirm-restart) a cycle for the selected stock bay |
| **Abort** | Stop auto-demo, restore doors (rack cradles or conveyor spawn), idle the arm (confirm) |
| **Home** | Return arm to home; warns if a door is still on the EOAT |
| **Latch / Unlatch** | After a fit is done — swing the door on A-pillar hinges |
| **Reset** | Restore feed + idle (confirms if a cycle is active) |
| **Door feed** | **Rack** / **Conveyor** under the header and in Cell Controls. Operator Guide → Belt → *Change Door feed…* jumps there. |
| **Stock / Speed / Belt / Car X·Y** | Bay selection, playback speed, belt speed (Conveyor), car body offset |

Mid-cycle, **Pick & Fit** becomes **Restart…** and asks for confirmation. **Latch** stays disabled until Done/Idle with a fitted door. In Conveyor mode, starting Pick & Fit while the door is still approaching shows *Blocked: door not yet at pick window*.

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

## Repo layout

```
index.html              Browser twin shell + operator dashboard markup
web/app.js              Three.js dual-side scene, analytical IK, FSM twin, UI
web/styles.css          Dashboard layout (controls stay out of the viewport)
macos/DoorCellOperator  Native macOS operator app (SwiftUI + SceneKit)
docs/assets/            Screenshots + diagrams linked from this README
docs/notes/             Notion session mirrors
docs/notion-sync.md     Repo ↔ Notion page index
cell_spec.py            MuJoCo MJCF cell: robot, rack, doors, car BIW
door_controller.py      Differential IK + DoorAssemblyController FSM
sim_plugin.py           Studio sim plugin / messaging
viewer_plugin.py        Studio viewer / ImGui dashboard
messages.py             Shared UI message types
verify_pick_and_fit.py  Headless pick-and-fit verification
vercel.json             Static deploy config
```

## System overview (MuJoCo / cell spec)

- **7-DOF factory robot** (`cell_spec.py`): floor rail `rail_x` (±0.550 m), 6-DOF arm (`j1_waist`…`j6_flange_roll`, max radial reach 1.016 m), dual-pad vacuum + parallel clamps
- **Stock rack & doors**: Bay 0 Blue Primer / Bay 1 Crimson Finish; door `480 × 44 × 475 mm`, 6.50 kg; A-pillar hinge pins at 140 mm pitch
- **Car body-in-white**: skids + hinge cradles + B-pillar latch
- **Controller** (`door_controller.py`): Mink DLS + DAQP QP IK; vacuum weld during transport; A-pillar `mjEQ_CONNECT` + latch on seat
- **MuJoCo Studio UI** (`sim_plugin.py`, `viewer_plugin.py`, `messages.py`): left-docked Dear ImGui dashboard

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

## Docs sync

Session / decision notes live under `docs/notes/` and in the Notion [Project Knowledge Library](https://app.notion.com/p/7cc641cb90c1408d9419894d90233c7b). See [`docs/notion-sync.md`](docs/notion-sync.md) for the mapping.
