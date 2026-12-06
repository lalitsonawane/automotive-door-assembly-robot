# 2026-12-06 — automotive-door-assembly-robot — Conveyor door feed

Repo mirror of the Project Knowledge Library session note.

## Outcome

Added a **Conveyor** feed mode beside the existing stock rack in the browser 3D twin, with a rigid **kinematic belt model** (constant `v_belt`, door rides belt, hold at pick window, spawn/ETA) and **car-body advance** so Auto-Demo / next cycle fits the **same-side** door on the next BIW. Rack mode remains available and unchanged.

## Key decisions

- **Option 2 (mode toggle):** keep rack cradles; add Conveyor as an alternate feed — do not replace the rack.
- **Browser twin first:** kinematic belt + car line in Three.js. MuJoCo contacts/welds deferred; twin documents the kinetic contract to mirror later.
- **Same-side line feed:** after `DONE`, `ADVANCE_CAR` departs the fitted BIW and brings an empty body — no stacking both bay doors on one car.
- Dashboard-only controls — no interactive overlays on robot meshes.
- Pick pose contract stays compatible with existing EOAT approach (`getStockPickup` shape).

## Artifacts / links

- Repo: `web/app.js`, `index.html`, `web/styles.css`, `README.md`, `docs/notes/2026-12-06-conveyor-door-feed.md`, `docs/notion-sync.md`
- Branch / PR: `lalit_cursor/conveyor-door-feed-c4ed` · https://github.com/lalitsonawane/automotive-door-assembly-robot/pull/3

## Open follow-ups

- Optional MuJoCo MJCF conveyor + car-line drive mirroring the same pick-window / advance contract.

## Notion

- https://app.notion.com/p/42e89f54d2c2817d9fd1e55bebbd5956
