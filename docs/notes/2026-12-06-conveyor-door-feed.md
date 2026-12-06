# 2026-12-06 — automotive-door-assembly-robot — Conveyor door feed

Repo mirror of the Project Knowledge Library session note.

## Outcome

Added a **Conveyor** feed mode beside the existing stock rack in the browser 3D twin, with a rigid **kinematic belt model** (constant `v_belt`, door rides belt, hold at pick window, spawn/ETA) and **car-body advance** so Auto-Demo / next cycle fits the **same-side** door on the next BIW. Rack mode remains available and unchanged.

**Grasp fix (follow-up):** vacuum no longer claims success without a bound door; `enterGrasp` finds/binds a belt (or rack) instance, parents the mesh under `eoatGrp` via `attach`, and refuses to continue the fit cycle empty-handed. Payload UI requires `eoatDoorId`. Verified in Conveyor mode: door leaves the pick window on the EOAT while the next pool door rides the belt.

## Key decisions

- **Option 2 (mode toggle):** keep rack cradles; add Conveyor as an alternate feed — do not replace the rack.
- **Browser twin first:** kinematic belt + car line in Three.js. MuJoCo contacts/welds deferred; twin documents the kinetic contract to mirror later.
- **Same-side line feed:** after `DONE`, `ADVANCE_CAR` departs the fitted BIW and brings an empty body — no stacking both bay doors on one car.
- **EOAT hierarchy carry:** door mesh is `attach`ed to `eoatGrp` on grasp (not pose-copied only); `syncDoorMeshes` skips stomping while parented.
- Dashboard-only controls — no interactive overlays on robot meshes.
- Pick pose contract stays compatible with existing EOAT approach (`getStockPickup` shape).

## Artifacts / links

- Repo: `web/app.js`, `index.html`, `web/styles.css`, `README.md`, `docs/notes/2026-12-06-conveyor-door-feed.md`, `docs/notion-sync.md`
- Proof screenshots: `/cursor/stores/self/media/conveyor-pick-*.png`
- Branch / PR: `lalit_cursor/conveyor-door-feed-c4ed` · https://github.com/lalitsonawane/automotive-door-assembly-robot/pull/3

## Open follow-ups

- Optional MuJoCo MJCF conveyor + car-line drive mirroring the same pick-window / advance contract.
- **Superseded for line-continuity UX:** see `docs/notes/2026-12-06-conveyor-line-continuity.md` (`DEPART_CAR` / `CLEAR_STATION` / `ARRIVE_BIW` replace single `ADVANCE_CAR`).

## Notion

- https://app.notion.com/p/42e89f54d2c2817d9fd1e55bebbd5956 (Status: Superseded)
- Successor: https://app.notion.com/p/42e89f54d2c281eaaaa9d5a69eecfed7
