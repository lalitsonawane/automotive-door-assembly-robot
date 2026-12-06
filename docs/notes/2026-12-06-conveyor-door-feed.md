# 2026-12-06 — automotive-door-assembly-robot — Conveyor door feed

Repo mirror of the Project Knowledge Library session note.

## Outcome

Added a **Conveyor** feed mode beside the existing stock rack in the browser 3D twin. Doors travel along a line-side belt to bay pick windows; the arm waits in `WAIT_CONVEYOR` until `doorReady`, then runs the normal Pick & Fit FSM. Rack mode remains the default and unchanged.

## Key decisions

- **Option 2 (mode toggle):** keep rack cradles; add Conveyor as an alternate feed — do not replace the rack.
- **Browser twin only this PR:** `web/app.js`, `index.html`, `web/styles.css`, `README.md`. No MuJoCo/`cell_spec.py` conveyor bodies yet.
- Dashboard-only controls (Feed select, Belt speed, Belt status chip) — no interactive overlays on robot meshes.
- Pick pose contract stays compatible with existing EOAT approach (`getStockPickup` shape).

## Artifacts / links

- Repo: `web/app.js`, `index.html`, `web/styles.css`, `README.md`, `docs/notes/2026-12-06-conveyor-door-feed.md`, `docs/notion-sync.md`
- Branch: `lalit_cursor/conveyor-door-feed-c4ed`

## Open follow-ups

- Optional MuJoCo MJCF conveyor mirroring the same pick-window contract.

## Notion

- https://app.notion.com/p/42e89f54d2c2817d9fd1e55bebbd5956
