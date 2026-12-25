# 2026-12-07 — automotive-door-assembly-robot — README baseline docs

Repo mirror of the Project Knowledge Library session note.

## Outcome

Rewrote `README.md` against baseline `dacf517` (Antigravity dual-station + car conveyor already on `main`) so operators and developers can:

- Run locally (`python3 -m http.server 8000`) and open the production Vercel URL
- Switch **Door feed** Rack vs Conveyor
- Follow continuous line FSM (`WAIT_CONVEYOR` → Pick & Fit → `DEPART_CAR` → `CLEAR_STATION` → `ARRIVE_BIW`)
- Use keyboard shortcuts (`P` / `H` / `L` / `R` / `A` / `Esc`)
- See dual-side layout + Andon signal meaning
- Find browser twin vs MuJoCo files in the repo layout
- Open the native macOS operator app at `macos/DoorCellOperator` (added 2026-12-26; browser twin and Python stack unchanged)

Committed screenshots/diagram under `docs/assets/` so GitHub renders them.

## Key decisions

- Soft-prefer `dacf517`; **no conveyor code changes** in this PR — docs/assets only.
- Document dual-side + Andon as current twin behavior (post PR #5/#6), not the older single-station ADVANCE_CAR narrative.
- Reuse project-store media for screenshots; add a simple SVG dual-side diagram for the layout that older screenshots do not show clearly.

## Artifacts / links

- Repo: `README.md`, `docs/assets/*`, `docs/notes/2026-12-07-readme-baseline-docs.md`, `docs/notion-sync.md`
- Production: https://automotive-door-assembly-robot.vercel.app
- Baseline SHA: `dacf517`

## Open follow-ups

- Optional: capture a fresh dual-station dashboard screenshot after Andon/left-side robots are in frame (current PNGs are mostly right-side / pre-#6 framing).
- Optional MuJoCo MJCF conveyor + car-line still out of scope.

## Notion

- https://app.notion.com/p/42e89f54d2c281b2b3cde1c7e2372d89
