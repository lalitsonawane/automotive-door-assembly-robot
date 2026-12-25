# 2026-12-26 — automotive-door-assembly-robot — macOS operator app

Repo mirror of the Project Knowledge Library session note.

## Outcome

Added a native macOS operator app at `macos/DoorCellOperator` for the automotive door pick-and-fit cell. The window is a usable console: left dashboard (Door feed Rack/Conveyor, Operator Guide, cycle stepper, EOAT, bay/car cards, Andon, Cell Controls, telemetry) and a SceneKit dual-side cell on the right. Browser twin (`index.html` + `web/`) and Python/MuJoCo files are unchanged.

Built and launched on a Limrun cloud Mac (`DoorCellOperator.app`, bundle `com.lalitsonawane.DoorCellOperator`). Auto-Demo starts a Pick & Fit cycle on launch.

## Key decisions

- Keep the existing browser twin and Python stack intact; the Mac app is a third operator path, not a rewrite.
- Native SwiftUI + SceneKit instead of wrapping the Three.js page, so the Mac app runs offline without a local HTTP server or CDN.
- Mirror the browser operator contract: Rack vs Conveyor, dual-side bays, Andon R/A/G, Pick & Fit / Abort / Home / Latch / Reset, and the same keyboard shortcuts.
- SceneKit schematic uses the same SI layout as `cell_spec.py` (rail, two stations, door feed, BIW on the car line).

## Artifacts / links

- Repo: `macos/DoorCellOperator/`, `README.md`, `docs/notes/2026-12-26-macos-operator-app.md`, `docs/notion-sync.md`
- Open: `macos/DoorCellOperator/DoorCellOperator.xcodeproj`
- Branch: `lalit_cursor/macos-door-cell-operator-5a76`
- PR: https://github.com/lalitsonawane/automotive-door-assembly-robot/pull/8

## Open follow-ups

- Optional: drive the Mac SceneKit view from the live browser twin or MuJoCo telemetry instead of the onboard kinematic cycle.
- Optional: MuJoCo MJCF conveyor + car-line drive still out of scope.

## Notion

- https://app.notion.com/p/44189f54d2c2811da39bc2a11c8fe4be
