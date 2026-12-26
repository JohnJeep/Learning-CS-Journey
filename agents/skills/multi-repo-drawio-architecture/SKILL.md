---
name: multi-repo-drawio-architecture
description: >-
  Use this skill when the user asks to analyze a multi-repository codebase and
  produce editable, publication-grade, gridless multi-page `.drawio` architecture,
  state-machine, workflow, and cross-repo sequence diagrams, validated to zero
  warnings and opened in VS Code Draw.io Integration for preview.
disable-model-invocation: true
---

# Multi-Repo Draw.io Architecture

Produce source-backed, editable, aesthetically cohesive multi-page `.drawio`
workbooks using `drawio-skill` utilities and the reusable helper library
[drawio_kit.py](./scripts/drawio_kit.py).

## Prerequisites

Run the environment check before authoring:

```bash
python3 <drawio-skill-dir>/scripts/diagramctl.py doctor
```

If `drawio` CLI or `graphviz` is missing, stay on the offline Python XML +
`seqlayout.py` + `validate.py --score` pipeline.

## Workflow

1. **Parallel read-only repo discovery**: Group repositories by domain and
   dispatch parallel `research` subagents to extract verified responsibilities,
   layering, startup/main flows, state machines, exact RPC/Topic/Service/port
   names, client IDs, and cross-repo dependencies. Never invent unverified links.
2. **Design the page plan**: Default to:
   - Page `01`: Overall architecture (star-hub or layered topology, nearest-side links)
   - Pages `02–03`: Cross-repo sequence diagrams (`seqlayout.py`)
   - Pages `04+`: One dedicated architecture + core workflow/state-machine page per repo
3. **Author with the unified executive design system**: Import
   [drawio_kit.py](./scripts/drawio_kit.py) into a generator script (keep
   one-off scripts in scratch). Use:
   - `EXEC_PALETTE` low-saturation colors assigned consistently by role across all pages
   - `header_banner()`, `exec_swimlane()`, `card()`, `exec_decision()`, `exec_pill()`, `exec_legend()`
   - `polish_sequence_diagram()` (via `generate_sequence_diagram()`) for every `seqlayout.py` page
   - `grid="0"` on every `<mxGraphModel>` via `assemble_workbook()`
4. **Apply nearest-side, zero-crossing routing**: Follow
   [design-checklist.md](./references/design-checklist.md): place hub modules
   centrally, align external/downstream peers vertically or horizontally, use
   `straight=True` single-segment connectors with computed `exit_xy`/`entry_xy`,
   and keep container legends nested (`parent=legend_id`).
5. **Enforce the quality gate**: Run validation and grid assertions in one step:

   ```bash
   python3 <generator.py> \
     && python3 <drawio-skill-dir>/scripts/validate.py <out.drawio> --score \
     && python3 -c "import xml.etree.ElementTree as ET; r=ET.parse('<out.drawio>').getroot(); ds=r.findall('diagram'); assert len(ds)>=1 and {d.find('mxGraphModel').get('grid') for d in ds}=={'0'}; print('OK:', len(ds), 'pages, grid=0')"
   ```

   Fix every reported `W-OVERLAP`, `W-EDGE-THROUGH-VERTEX`, `W-EDGE-CROSS`, and
   `W-DECISION-EXIT` until output is `0 error(s), 0 warning(s), score: 0`.
6. **Preview & deliver honestly**: Dynamically locate the VS Code remote CLI
   and open `<out.drawio>` if available:

   ```bash
   CODE_BIN=$(ls /home/*/.vscode-server/bin/*/bin/remote-cli/code /home/*/.antigravity*/bin/*/bin/remote-cli/code 2>/dev/null | head -n 1)
   if [ -n "$CODE_BIN" ]; then "$CODE_BIN" <out.drawio>; fi
   ```

   Pair the `.drawio` with a concise Markdown analysis report. Report explicitly
   what was statically verified vs. what requires manual visual check inside the
   Draw.io GUI tab.
