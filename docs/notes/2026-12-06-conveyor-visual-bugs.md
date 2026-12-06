# 2026-12-06 — automotive-door-assembly-robot — Conveyor visual bugs

Repo mirror of the Project Knowledge Library session note.

## Outcome

Fixed four Conveyor-mode preview bugs on PR #4:

1. **Belt movement** — removed fake cargo paddles / mid-belt roller forest; smooth rubber deck with UV scroll + end pulleys only.
2. **Unnecessary blocks on belt** — deleted `beltStripes` paddles and under-deck rollers that peeked through as bars.
3. **Doors on belt** — doors seat on the deck (`CONVEYOR_DOOR_Z = deck + sole clearance`) instead of clipping through at rack height.
4. **Robot grab** — pickup IK uses conveyor door height; EOAT parenting confirmed (door `#0` leaves belt, next pool door spawns upstream).

## Key decisions

- Prefer a continuous rubber deck + UV motion over animated stripe meshes (those read as cargo).
- Door origin sits `DOOR_ORIGIN_ABOVE_SOLE` above the deck so the panel sole clears the ride surface.
- Keep dual-lane pool feed; only remove non-door geometry from the deck.

## Artifacts / links

- Repo: `web/app.js`, `docs/notes/2026-12-06-conveyor-visual-bugs.md`, `docs/notion-sync.md`
- Proof media: `/cursor/stores/self/media/fix-0*.png`, `conveyor-bugs-fixed-cycle.mp4`
- Branch / PR: `lalit_cursor/conveyor-line-continuity-f39c` · https://github.com/lalitsonawane/automotive-door-assembly-robot/pull/4

## Open follow-ups

- Optional MuJoCo conveyor contacts matching the browser twin seating height.

## Notion

- https://app.notion.com/p/42e89f54d2c281f5a5b6f61576788e28
