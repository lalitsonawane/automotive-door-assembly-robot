# 2026-12-06 — automotive-door-assembly-robot — Conveyor line continuity

Repo mirror of the Project Knowledge Library session note.

## Outcome

Fixed Conveyor mode so continuous line operation is obvious: the belt **visibly scrolls** at all times in Conveyor mode; after a successful fit the cell **does not reset** to the same car + same door. Instead the FSM runs `DEPART_CAR` → `CLEAR_STATION` → `ARRIVE_BIW` → `WAIT_CONVEYOR` with a new `BIW-NN` placard and a distinct pool door (`#N` badge). Rack mode unchanged.

## Key decisions

- Replace single `ADVANCE_CAR` with three operator-visible phases so departure / clear+spawn / arrive cannot read as `resetCell`.
- Belt drive stays on during BIW transfer (smooth rubber UV scroll + end pulleys) — pause made the line look frozen/reset. Mid-belt stripe paddles were later removed (they read as cargo); see `docs/notes/2026-12-06-conveyor-visual-bugs.md`.
- Door pool keeps post-grasp upstream spawn; CLEAR only spawns if the mid-cycle door is missing. Fitted mesh recycles only after it rides off-camera with the departing BIW.
- Visual identity: per-door `#N` badges + tint variants; per-body `BIW-NN` placard increments on arrive.
- `WAIT_CONVEYOR` always entered after arrive (brief hold if door already at window) so the wait step stays on the stepper.

## Artifacts / links

- Repo: `web/app.js`, `index.html`, `README.md`, `docs/notes/2026-12-06-conveyor-line-continuity.md`, `docs/notion-sync.md`
- Proof media: `/cursor/stores/self/media/conveyor-line-*.png` (+ recording when captured)
- Branch / PR: `lalit_cursor/conveyor-line-continuity-f39c` · https://github.com/lalitsonawane/automotive-door-assembly-robot/pull/4

## Open follow-ups

- Optional MuJoCo MJCF conveyor + car-line drive mirroring the same multi-step contract.

## Notion

- https://app.notion.com/p/42e89f54d2c281eaaaa9d5a69eecfed7
