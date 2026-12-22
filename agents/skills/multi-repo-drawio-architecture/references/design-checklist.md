# Design Checklist & Remediation Guide

## 1. Semantic Color Mapping (`EXEC_PALETTE`)

Assign colors by architectural role and keep them consistent across every page:

| Role | Palette Key | Typical Usage |
|---|---|---|
| Central hub / gateway / coordinator | `amber` | Core control plane, API/OTA modules, `App` coordinator |
| Execution engine / state machine | `violet` | Workers, task runners, behavior trees, main tick loops |
| SDK / proxy / client-facing service | `indigo` | RPC SDK, edge gateway, host proxy, entrypoint layers |
| Shared library / healthy / success | `teal` | Common bridge libraries, normal paths, connected/finished states |
| Decision / queue / runtime note | `gold` | Diamonds, retry timers, phase banners, file queues, key takeaways |
| Fault / stop / alert / rejection | `rose` | Error states, e-stop, irreversible stop, rejection branches |
| External system / underlying layer | `slate` | Dashed external peers, middleware/hardware subsystems, neutral info |

## 2. Nearest-Side, Zero-Crossing Routing

1. **Star-hub layout for Page 01**: Put the central hub in the middle column. Place northbound external systems directly above the hub modules they talk to, SDK/workers on the left, edge services on the right, shared bridge libraries directly underneath the repos that depend on them, and underlying middleware/hardware at the bottom.
2. **Single-segment straight connectors**: Prefer `straight=True` with exact boundary ratios:
   - Horizontal center match: `entryX = (sourceCenterX - target.x) / target.width`
   - Vertical center match: `entryY = (sourceCenterY - target.y) / target.height`
3. **Parallel lanes in state machines**: When two nodes in the right column return to two different spine nodes and cross in an `X` (e.g., upper guard → lower spine node, lower interrupt → upper spine node), **swap the vertical order of the two right-column nodes** so both edges run horizontally in parallel with zero crossings.
4. **Separate feedback from forward pipelines**: Route rejection/diagnostic side-cards directly beneath their triggering step instead of adding cross-row loops.

## 3. Sequence Diagram Polish Math (`seqlayout.py`)

When widening a `umlLifeline` header after `seqlayout.py` runs:
- Old header width is `100px`; activation bars are children with relative `x = 45px` (centered at `50px`).
- If you widen the lifeline by `header_expand` (default `52px` → `152px`):
  - Shift the lifeline's `x` by `-header_expand / 2` (`-26px`) and add `+header_expand` to `width`.
  - Shift **every child activation bar's** relative `x` by `+header_expand / 2` (`+26px`).
  - Leave arrow `exitX`/`exitY`/`entryX`/`entryY` pins untouched — they stay anchored to the exact center/bar edge.

## 4. `validate.py --score` Warning Remediation

| Warning Code | Typical Root Cause | Fix |
|---|---|---|
| `W-OVERLAP` | Title & subtitle boxes overlap vertically, or legend swatches/labels use `parent="1"` instead of `parent=legend_id` | Use `header_banner()` (no overlap) and nest all legend children inside the legend container with relative coordinates. |
| `W-EDGE-THROUGH-VERTEX` | Straight vertical/horizontal edge crosses a runtime banner, pill card, or middle column | Route via an outer corridor with `waypoints`, or move the obstructing side-card beneath its owning step. |
| `W-EDGE-CROSS` | Bidirectional or return edges form an `X` between adjacent columns | Swap node order in the same column, align peers on the same row, or route one edge along an outer corridor. |
| `W-DECISION-EXIT` | Rhombus decision node has only 1 outgoing edge | Add explicit failure/reject/else branch (e.g., downward `rose`/`slate` card). |

## 5. Offline Preview & Verification Gate

Always run in one chained check before handing off:
1. Generator exits `0`.
2. `validate.py <out.drawio> --score` reports `0 error(s), 0 warning(s)` and `score: 0 (0 through-vertex, 0 crossings, 0 overlaps)`.
3. Every `<diagram>/<mxGraphModel>` has `grid="0"`.
4. Open via VS Code remote CLI when available (`code <out.drawio>`), and explicitly disclose when GUI pixel rendering was not read back programmatically.
