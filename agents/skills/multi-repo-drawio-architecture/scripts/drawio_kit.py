#!/usr/bin/env python3
"""Reusable, project-agnostic toolkit for building gridless, publication-grade
multi-page draw.io architecture, workflow, state-machine, and sequence diagrams.

Pairs with `drawio-skill`'s `seqlayout.py`, `edgeports.py`, and `validate.py`.
Zero repository-specific hardcoding — safe to import from any generator script.
"""
import json
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple
from xml.sax.saxutils import escape

# Low-saturation executive color palette:
# role -> (card_fill, card_stroke, lane_fill, lane_stroke)
EXEC_PALETTE = {
    "indigo": ("#EDF2FF", "#4C6EF5", "#F8FAFF", "#748FFC"),
    "amber":  ("#FFF4E6", "#D9480F", "#FFFBF5", "#FFA94D"),
    "violet": ("#F3F0FF", "#7048E8", "#FAF8FF", "#B197FC"),
    "teal":   ("#E6FCF5", "#099268", "#F4FDFB", "#38D9A9"),
    "gold":   ("#FFF9DB", "#E67700", "#FFFDF5", "#FCC419"),
    "rose":   ("#FFF5F5", "#E03131", "#FFF9F9", "#FF8787"),
    "slate":  ("#F1F3F5", "#64748B", "#F8FAFC", "#CBD5E1"),
}

EXEC_EDGE_COLOR = {
    "indigo": "#4C6EF5",
    "amber":  "#D9480F",
    "violet": "#7048E8",
    "teal":   "#099268",
    "gold":   "#D97706",
    "rose":   "#E03131",
    "slate":  "#475569",
}


def attr(value: str) -> str:
    """Escape XML attribute value and convert literal newlines to &#xa;."""
    return escape(str(value), {'"': "&quot;"}).replace("\n", "&#xa;")


def find_drawio_skill_script(script_name: str) -> str:
    """Locate a bundled script from `drawio-skill` without hardcoding a user path."""
    env_dir = os.environ.get("DRAWIO_SKILL_DIR")
    candidates: List[Path] = []
    if env_dir:
        candidates.append(Path(env_dir) / "scripts" / script_name)

    here = Path(__file__).resolve()
    # Expected layout: <root>/.agents/skills/multi-repo-drawio-architecture/scripts/drawio_kit.py
    candidates.append(here.parents[2] / "drawio-skill" / "scripts" / script_name)

    for ancestor in [Path.cwd(), *Path.cwd().parents]:
        candidates.append(ancestor / ".agents" / "skills" / "drawio-skill" / "scripts" / script_name)
        candidates.append(ancestor / ".agent" / "skills" / "drawio-skill" / "scripts" / script_name)

    for path in candidates:
        if path.is_file():
            return str(path)

    raise FileNotFoundError(
        f"Cannot locate drawio-skill script '{script_name}'. "
        f"Set DRAWIO_SKILL_DIR to the drawio-skill directory."
    )


class PageBuilder:
    """Builds one gridless draw.io `<diagram>` page with the EXEC_PALETTE system."""

    def __init__(self, page_id: str, name: str, width: int = 1640, height: int = 1000, grid: int = 0):
        self.page_id = page_id
        self.name = name
        self.width = width
        self.height = height
        self.grid = grid
        self.cells: List[str] = []
        self._seq = 2

    def next_id(self, prefix: str = "c") -> str:
        cid = f"{self.page_id}_{prefix}_{self._seq}"
        self._seq += 1
        return cid

    def header_banner(self, title: str, subtitle: str, accent: str = "indigo", width: Optional[int] = None):
        """Modern header: vertical accent bar + bold title + muted metadata line + divider."""
        w = width or self.width
        _, accent_stroke, _, _ = EXEC_PALETTE[accent]
        bar = self.next_id("hbar")
        self.cells.append(
            f'<mxCell id="{bar}" value="" style="rounded=1;arcSize=50;html=1;'
            f'fillColor={accent_stroke};strokeColor=none;" vertex="1" parent="1">'
            f'<mxGeometry x="40" y="18" width="6" height="52" as="geometry"/></mxCell>'
        )
        t_id = self.next_id("htitle")
        self.cells.append(
            f'<mxCell id="{t_id}" value="{attr(title)}" style="text;html=1;align=left;'
            f'verticalAlign=middle;strokeColor=none;fillColor=none;fontFamily=Helvetica;'
            f'fontSize=20;fontStyle=1;fontColor=#0F172A;" vertex="1" parent="1">'
            f'<mxGeometry x="58" y="16" width="{w - 100}" height="32" as="geometry"/></mxCell>'
        )
        s_id = self.next_id("hsub")
        self.cells.append(
            f'<mxCell id="{s_id}" value="{attr(subtitle)}" style="text;html=1;align=left;'
            f'verticalAlign=middle;strokeColor=none;fillColor=none;fontFamily=Helvetica;'
            f'fontSize=11;fontColor=#475569;" vertex="1" parent="1">'
            f'<mxGeometry x="58" y="49" width="{w - 100}" height="22" as="geometry"/></mxCell>'
        )
        line = self.next_id("hline")
        self.cells.append(
            f'<mxCell id="{line}" value="" style="shape=line;strokeColor=#E2E8F0;strokeWidth=1;" '
            f'vertex="1" parent="1">'
            f'<mxGeometry x="40" y="76" width="{w - 80}" height="4" as="geometry"/></mxCell>'
        )

    def exec_swimlane(
        self,
        label: str,
        x: int,
        y: int,
        w: int,
        h: int,
        color: str = "slate",
        parent: str = "1",
        dashed: bool = False,
        fill_override: Optional[str] = None,
        start_size: int = 32,
    ) -> str:
        """Container swimlane with tinted background and crisp rounded border."""
        _, _, lane_bg, lane_stroke = EXEC_PALETTE[color]
        fill = fill_override or lane_bg
        cid = self.next_id("elane")
        dash = "dashed=1;dashPattern=6 4;" if dashed else ""
        style = (
            f"swimlane;startSize={start_size};html=1;pointerEvents=0;collapsible=0;"
            f"rounded=1;arcSize=3;{dash}fillColor={fill};strokeColor={lane_stroke};"
            f"strokeWidth=1.5;fontFamily=Helvetica;fontStyle=1;fontSize=12;"
            f"fontColor=#1E293B;horizontal=1;align=left;spacingLeft=12;"
        )
        self.cells.append(
            f'<mxCell id="{cid}" value="{attr(label)}" style="{style}" '
            f'vertex="1" parent="{parent}">'
            f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>'
        )
        return cid

    def card(
        self,
        title: str,
        lines: Sequence[str],
        x: int,
        y: int,
        w: int,
        h: int,
        color: str = "indigo",
        parent: str = "1",
        dashed: bool = False,
        align: str = "left",
        title_size: float = 11,
        body_size: float = 10,
        shadow: bool = True,
        fill_override: Optional[str] = None,
        stroke_override: Optional[str] = None,
    ) -> str:
        """Polished card with HTML bold title and crisp slate body lines."""
        fill, stroke, _, _ = EXEC_PALETTE[color]
        fill = fill_override or fill
        stroke = stroke_override or stroke
        parts = [f'<b style="font-size:{title_size}px;color:#0F172A;">{escape(title)}</b>']
        for ln in lines:
            parts.append(f'<span style="font-size:{body_size}px;color:#334155;">{escape(ln)}</span>')
        html_val = "<br/>".join(parts)
        cid = self.next_id("card")
        dash = "dashed=1;dashPattern=5 3;" if dashed else ""
        sh = "shadow=1;" if shadow else "shadow=0;"
        style = (
            f"rounded=1;arcSize=8;whiteSpace=wrap;html=1;{dash}{sh}"
            f"fillColor={fill};strokeColor={stroke};strokeWidth=1.5;"
            f"fontFamily=Helvetica;fontColor=#1E293B;align={align};verticalAlign=middle;"
            f"spacingLeft=10;spacingRight=10;spacingTop=6;spacingBottom=6;"
        )
        self.cells.append(
            f'<mxCell id="{cid}" value="{escape(html_val, {chr(34): "&quot;"})}" style="{style}" '
            f'vertex="1" parent="{parent}">'
            f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>'
        )
        return cid

    def exec_decision(
        self,
        title: str,
        subtitle: str,
        x: int,
        y: int,
        w: int,
        h: int,
        color: str = "gold",
        parent: str = "1",
    ) -> str:
        """Decision diamond with bold title and optional concise subtitle."""
        fill, stroke, _, _ = EXEC_PALETTE[color]
        parts = [f'<b style="font-size:11px;color:#0F172A;">{escape(title)}</b>']
        if subtitle:
            parts.append(f'<span style="font-size:9.5px;color:#334155;">{escape(subtitle)}</span>')
        html_val = "<br/>".join(parts)
        cid = self.next_id("dec")
        style = (
            f"rhombus;whiteSpace=wrap;html=1;shadow=1;fillColor={fill};strokeColor={stroke};"
            f"strokeWidth=1.5;fontFamily=Helvetica;fontColor=#1E293B;align=center;verticalAlign=middle;"
        )
        self.cells.append(
            f'<mxCell id="{cid}" value="{escape(html_val, {chr(34): "&quot;"})}" style="{style}" '
            f'vertex="1" parent="{parent}">'
            f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>'
        )
        return cid

    def exec_pill(
        self,
        text: str,
        x: int,
        y: int,
        w: int,
        h: int,
        color: str = "slate",
        parent: str = "1",
        dashed: bool = True,
        align: str = "center",
        font_size: float = 10,
    ) -> str:
        """Compact annotation strip or runtime metadata banner."""
        fill, stroke, _, _ = EXEC_PALETTE[color]
        cid = self.next_id("pill")
        dash = "dashed=1;dashPattern=5 3;" if dashed else ""
        style = (
            f"rounded=1;arcSize=18;whiteSpace=wrap;html=1;{dash}"
            f"fillColor={fill};strokeColor={stroke};strokeWidth=1;"
            f"fontFamily=Helvetica;fontSize={font_size};fontColor=#334155;"
            f"align={align};verticalAlign=middle;spacingLeft=10;spacingRight=10;"
        )
        self.cells.append(
            f'<mxCell id="{cid}" value="{attr(text)}" style="{style}" '
            f'vertex="1" parent="{parent}">'
            f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>'
        )
        return cid

    def exec_edge(
        self,
        src: str,
        tgt: str,
        label: str = "",
        color: str = "slate",
        dashed: bool = False,
        parent: str = "1",
        exit_xy: Optional[Tuple[float, float]] = None,
        entry_xy: Optional[Tuple[float, float]] = None,
        waypoints: Optional[Sequence[Tuple[float, float]]] = None,
        label_offset: Optional[Tuple[float, float]] = None,
        bidirectional: bool = False,
        stroke_w: float = 1.5,
        straight: bool = False,
        font_size: int = 10,
    ) -> str:
        """Connector edge supporting nearest-side straight routing and exact port pins."""
        stroke = EXEC_EDGE_COLOR.get(color, color)
        cid = self.next_id("edge")
        dash = "dashed=1;dashPattern=6 4;" if dashed else ""
        start_arrow = "startArrow=block;startSize=7;startFill=1;" if bidirectional else ""
        routing = (
            "edgeStyle=none;"
            if straight
            else "edgeStyle=orthogonalEdgeStyle;rounded=1;orthogonalLoop=1;jettySize=auto;"
        )
        pin = ""
        if exit_xy is not None:
            pin += f"exitX={exit_xy[0]};exitY={exit_xy[1]};exitDx=0;exitDy=0;"
        if entry_xy is not None:
            pin += f"entryX={entry_xy[0]};entryY={entry_xy[1]};entryDx=0;entryDy=0;"
        style = (
            f"{routing}html=1;{dash}{start_arrow}endArrow=block;endSize=7;endFill=1;"
            f"strokeColor={stroke};strokeWidth={stroke_w};fontFamily=Helvetica;"
            f"fontSize={font_size};fontColor=#222222;labelBackgroundColor=#ffffff;{pin}"
        )
        inner: List[str] = []
        if waypoints:
            pts = "".join(f'<mxPoint x="{px}" y="{py}"/>' for px, py in waypoints)
            inner.append(f'<Array as="points">{pts}</Array>')
        if label_offset is not None:
            ox, oy = label_offset
            inner.append(f'<mxPoint x="{ox}" y="{oy}" as="offset"/>')
        geom = (
            f'<mxGeometry relative="1" as="geometry">{"".join(inner)}</mxGeometry>'
            if inner
            else '<mxGeometry relative="1" as="geometry"/>'
        )
        self.cells.append(
            f'<mxCell id="{cid}" value="{attr(label)}" style="{style}" '
            f'edge="1" parent="{parent}" source="{src}" target="{tgt}">{geom}</mxCell>'
        )
        return cid

    def exec_legend(self, items: Sequence[Tuple[str, str]], x: int, y: int, w: int = 720, cols: int = 3) -> str:
        """Nested container legend strip (children use parent=legend_id to avoid W-OVERLAP)."""
        rows = (len(items) + cols - 1) // cols
        h = 16 + rows * 22
        lid = self.next_id("elegend")
        style = (
            "rounded=1;arcSize=12;whiteSpace=wrap;html=1;pointerEvents=0;"
            "fillColor=#FFFFFF;strokeColor=#CBD5E1;strokeWidth=1;fontFamily=Helvetica;"
        )
        self.cells.append(
            f'<mxCell id="{lid}" value="" style="{style}" vertex="1" parent="1">'
            f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>'
        )
        col_w = (w - 24) // cols
        for i, (ckey, txt) in enumerate(items):
            fill, stroke, _, _ = EXEC_PALETTE[ckey]
            r, c = divmod(i, cols)
            rx = 12 + c * col_w
            ry = 11 + r * 22
            sw = self.next_id("esw")
            lb = self.next_id("eswt")
            self.cells.append(
                f'<mxCell id="{sw}" value="" style="rounded=1;arcSize=30;html=1;'
                f'fillColor={fill};strokeColor={stroke};strokeWidth=1.2;" vertex="1" parent="{lid}">'
                f'<mxGeometry x="{rx}" y="{ry}" width="20" height="12" as="geometry"/></mxCell>'
            )
            self.cells.append(
                f'<mxCell id="{lb}" value="{attr(txt)}" style="text;html=1;align=left;'
                f'verticalAlign=middle;fontFamily=Helvetica;fontSize=10;fontColor=#334155;" '
                f'vertex="1" parent="{lid}">'
                f'<mxGeometry x="{rx + 26}" y="{ry - 4}" width="{col_w - 30}" height="20" as="geometry"/></mxCell>'
            )
        return lid

    def to_diagram_xml(self) -> str:
        body = "\n        ".join(self.cells)
        return (
            f'  <diagram id="{self.page_id}" name="{attr(self.name)}">\n'
            f'    <mxGraphModel dx="1422" dy="794" grid="{self.grid}" gridSize="10" guides="1" '
            f'tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" '
            f'pageWidth="{self.width}" pageHeight="{self.height}" math="0" shadow="0">\n'
            f'      <root>\n'
            f'        <mxCell id="0"/>\n'
            f'        <mxCell id="1" parent="0"/>\n'
            f'        {body}\n'
            f'      </root>\n'
            f'    </mxGraphModel>\n'
            f'  </diagram>'
        )


def polish_sequence_diagram(
    diag: ET.Element,
    page_id: str,
    page_name: str,
    title: str,
    subtitle: str,
    accent: str,
    participant_colors: Sequence[str],
    header_expand: float = 52.0,
    dx: float = 30.0,
    dy: float = 92.0,
    grid: int = 0,
) -> None:
    """Restyle a `seqlayout.py` diagram with EXEC_PALETTE without breaking alignment.

    Key invariant: widening a lifeline header by `header_expand` shifts its x by
    `-header_expand / 2`, so every child activation bar must shift by
    `+header_expand / 2` to stay centered on the lifeline.
    """
    diag.set("id", page_id)
    diag.set("name", page_name)
    mgm = diag.find("mxGraphModel")
    root = mgm.find("root")

    lifelines = []
    lifeline_ids = set()
    for cell in root.findall("mxCell"):
        st = cell.get("style", "")
        if cell.get("vertex") == "1" and cell.get("parent") == "1" and "umlLifeline" in st:
            g = cell.find("mxGeometry")
            if g is not None:
                lifelines.append((float(g.get("x", "0")), cell))
                lifeline_ids.add(cell.get("id"))
    lifelines.sort(key=lambda item: item[0])
    color_by_id = {
        cell.get("id"): participant_colors[i % len(participant_colors)]
        for i, (_, cell) in enumerate(lifelines)
    }

    max_x, max_y = 0.0, 0.0

    for cell in root.findall("mxCell"):
        cid = cell.get("id", "")
        if cid in ("0", "1"):
            continue
        parent = cell.get("parent", "1")
        st = cell.get("style", "")
        g = cell.find("mxGeometry")

        if cell.get("vertex") == "1":
            if parent == "1" and g is not None:
                x = float(g.get("x", "0")) + dx
                y = float(g.get("y", "0")) + dy
                w = float(g.get("width", "0"))
                h = float(g.get("height", "0"))
                if cid in lifeline_ids:
                    ckey = color_by_id[cid]
                    fill, stroke, _, _ = EXEC_PALETTE[ckey]
                    x -= header_expand / 2.0
                    w += header_expand
                    cell.set(
                        "style",
                        f"shape=umlLifeline;perimeter=lifelinePerimeter;whiteSpace=wrap;html=1;"
                        f"container=1;collapsible=0;recursiveResize=0;outlineConnect=0;"
                        f"portConstraint=eastwest;rounded=1;arcSize=10;shadow=1;"
                        f"fillColor={fill};strokeColor={stroke};strokeWidth=1.5;"
                        f"fontFamily=Helvetica;fontStyle=1;fontSize=11;fontColor=#0F172A;size=44;",
                    )
                else:
                    cell.set(
                        "style",
                        "rounded=1;arcSize=14;whiteSpace=wrap;html=1;shadow=1;"
                        "fillColor=#FFF9DB;strokeColor=#E67700;strokeWidth=1.2;"
                        "fontFamily=Helvetica;fontStyle=1;fontSize=10.5;fontColor=#0F172A;"
                        "align=center;verticalAlign=middle;spacingLeft=8;spacingRight=8;",
                    )
                    w = max(w, 260.0)
                g.set("x", str(round(x, 1)))
                g.set("y", str(round(y, 1)))
                g.set("width", str(round(w, 1)))
                g.set("height", str(round(h, 1)))
                max_x = max(max_x, x + w)
                max_y = max(max_y, y + h)
            elif parent in lifeline_ids and g is not None:
                bx = float(g.get("x", "0")) + header_expand / 2.0
                g.set("x", str(round(bx, 1)))
                pckey = color_by_id.get(parent, "slate")
                pfill, pstroke, _, _ = EXEC_PALETTE[pckey]
                cell.set(
                    "style",
                    f"rounded=1;arcSize=20;whiteSpace=wrap;html=1;"
                    f"fillColor={pfill};strokeColor={pstroke};strokeWidth=1.2;",
                )

        elif cell.get("edge") == "1":
            if g is not None:
                for pt in g.findall(".//mxPoint"):
                    if pt.get("as") == "offset":
                        continue
                    if pt.get("x") is not None:
                        nx = float(pt.get("x")) + dx
                        pt.set("x", str(round(nx, 1)))
                        max_x = max(max_x, nx + 120)
                    if pt.get("y") is not None:
                        ny = float(pt.get("y")) + dy
                        pt.set("y", str(round(ny, 1)))
                        max_y = max(max_y, ny + 40)

            if "strokeColor=#999999" in st or ("dashed=1" in st and "endArrow=open" in st and "strokeColor=#" in st):
                msg_color, dash, arrow = "#64748B", "dashed=1;dashPattern=5 3;", "endArrow=open;endFill=0;endSize=8;"
            elif "dashed=1" in st or "endArrow=open" in st:
                msg_color, dash, arrow = "#4C6EF5", "dashed=1;dashPattern=6 3;", "endArrow=open;endFill=0;endSize=8;"
            else:
                msg_color, dash, arrow = "#334155", "", "endArrow=block;endFill=1;endSize=7;"

            pin_parts = [
                kv for kv in st.split(";")
                if kv.startswith(("exitX=", "exitY=", "entryX=", "entryY=", "exitDx=", "exitDy=", "entryDx=", "entryDy="))
            ]
            pin_str = ";".join(pin_parts) + (";" if pin_parts else "")
            cell.set(
                "style",
                f"html=1;verticalAlign=bottom;{dash}{arrow}"
                f"strokeColor={msg_color};strokeWidth=1.4;"
                f"fontFamily=Helvetica;fontSize=10;fontColor=#1E293B;"
                f"labelBackgroundColor=#FFFFFF;{pin_str}",
            )

    page_w = int(max(max_x + 120, 1480))
    page_h = int(max_y + 110)
    mgm.set("grid", str(grid))
    mgm.set("pageWidth", str(page_w))
    mgm.set("pageHeight", str(page_h))

    _, accent_stroke, _, _ = EXEC_PALETTE[accent]
    ly = int(max_y + 24)
    banner_cells = [
        ET.fromstring(
            f'<mxCell id="{page_id}_hbar" value="" style="rounded=1;arcSize=50;html=1;'
            f'fillColor={accent_stroke};strokeColor=none;" vertex="1" parent="1">'
            f'<mxGeometry x="40" y="18" width="6" height="52" as="geometry"/></mxCell>'
        ),
        ET.fromstring(
            f'<mxCell id="{page_id}_htitle" value="{attr(title)}" style="text;html=1;align=left;'
            f'verticalAlign=middle;strokeColor=none;fillColor=none;fontFamily=Helvetica;'
            f'fontSize=20;fontStyle=1;fontColor=#0F172A;" vertex="1" parent="1">'
            f'<mxGeometry x="58" y="16" width="{page_w - 100}" height="32" as="geometry"/></mxCell>'
        ),
        ET.fromstring(
            f'<mxCell id="{page_id}_hsub" value="{attr(subtitle)}" style="text;html=1;align=left;'
            f'verticalAlign=middle;strokeColor=none;fillColor=none;fontFamily=Helvetica;'
            f'fontSize=11;fontColor=#475569;" vertex="1" parent="1">'
            f'<mxGeometry x="58" y="49" width="{page_w - 100}" height="22" as="geometry"/></mxCell>'
        ),
        ET.fromstring(
            f'<mxCell id="{page_id}_hline" value="" style="shape=line;strokeColor=#E2E8F0;strokeWidth=1;" '
            f'vertex="1" parent="1">'
            f'<mxGeometry x="40" y="76" width="{page_w - 80}" height="4" as="geometry"/></mxCell>'
        ),
        ET.fromstring(
            f'<mxCell id="{page_id}_mleg" value="" style="rounded=1;arcSize=14;html=1;pointerEvents=0;'
            f'fillColor=#FFFFFF;strokeColor=#CBD5E1;strokeWidth=1;" vertex="1" parent="1">'
            f'<mxGeometry x="40" y="{ly}" width="660" height="36" as="geometry"/></mxCell>'
        ),
    ]
    leg_items = [
        ("#334155", "实线箭头: 同步 RPC 请求"),
        ("#4C6EF5", "蓝色虚线: 异步通知 / 进程拉起"),
        ("#64748B", "灰色虚线: 响应返回 / ACK"),
    ]
    for idx, (col, txt) in enumerate(leg_items):
        lx = 20 + idx * 212
        dash = "" if idx == 0 else "dashed=1;dashPattern=5 3;"
        banner_cells.append(
            ET.fromstring(
                f'<mxCell id="{page_id}_mleg_ln{idx}" value="" style="shape=line;{dash}'
                f'strokeColor={col};strokeWidth=2;" vertex="1" parent="{page_id}_mleg">'
                f'<mxGeometry x="{lx}" y="14" width="26" height="8" as="geometry"/></mxCell>'
            )
        )
        banner_cells.append(
            ET.fromstring(
                f'<mxCell id="{page_id}_mleg_tx{idx}" value="{attr(txt)}" style="text;html=1;'
                f'align=left;verticalAlign=middle;fontFamily=Helvetica;fontSize=10;fontColor=#334155;" '
                f'vertex="1" parent="{page_id}_mleg">'
                f'<mxGeometry x="{lx + 32}" y="8" width="174" height="20" as="geometry"/></mxCell>'
            )
        )
    for offset, elem in enumerate(banner_cells):
        root.insert(2 + offset, elem)


def generate_sequence_diagram(
    page_id: str,
    page_name: str,
    seq_spec: dict,
    title: str,
    subtitle: str,
    accent: str,
    participant_colors: Sequence[str],
    seqlayout_path: Optional[str] = None,
    grid: int = 0,
) -> str:
    """Invoke `seqlayout.py` and return a polished `<diagram>` XML block."""
    script = seqlayout_path or find_drawio_skill_script("seqlayout.py")
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8") as tf:
        json.dump(seq_spec, tf, ensure_ascii=False, indent=2)
        in_path = tf.name
    out_path = in_path + ".drawio"
    try:
        subprocess.run([sys.executable, script, in_path, "-o", out_path], check=True)
        root = ET.parse(out_path).getroot()
        diag = root.find("diagram")
        polish_sequence_diagram(
            diag, page_id, page_name, title, subtitle, accent, participant_colors, grid=grid
        )
        return "  " + ET.tostring(diag, encoding="unicode")
    finally:
        for fpath in (in_path, out_path):
            if os.path.exists(fpath):
                os.remove(fpath)


def run_edgeports(page_builder: PageBuilder, edgeports_path: Optional[str] = None) -> str:
    """Optionally run `edgeports.py` on one PageBuilder page (leaves pinned ends untouched)."""
    script = edgeports_path or find_drawio_skill_script("edgeports.py")
    with tempfile.NamedTemporaryFile("w", suffix=".drawio", delete=False, encoding="utf-8") as tf:
        tf.write('<?xml version="1.0" encoding="UTF-8"?>\n<mxfile host="drawio" version="26.0.0">\n')
        tf.write(page_builder.to_diagram_xml() + "\n")
        tf.write("</mxfile>\n")
        tmp_path = tf.name
    try:
        subprocess.run([sys.executable, script, tmp_path], check=True)
        diag = ET.parse(tmp_path).getroot().find("diagram")
        return "  " + ET.tostring(diag, encoding="unicode")
    finally:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)


def assemble_workbook(output_path: str, diagram_xml_blocks: Iterable[str], grid: int = 0) -> int:
    """Write a multi-page `.drawio` file and enforce `grid` on every `<mxGraphModel>`."""
    blocks = list(diagram_xml_blocks)
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    raw = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<mxfile host="drawio" version="26.0.0">\n'
        + "\n".join(blocks)
        + "\n</mxfile>\n"
    )
    root = ET.fromstring(raw)
    for diag in root.findall("diagram"):
        mgm = diag.find("mxGraphModel")
        if mgm is not None:
            mgm.set("grid", str(grid))
    ET.ElementTree(root).write(output_path, encoding="utf-8", xml_declaration=True)
    return len(blocks)
