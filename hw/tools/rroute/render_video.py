#!/usr/bin/env python3
"""Render recorded rroute live JSON frames into an H.264 MP4 video via Cairo + FFmpeg."""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import cairocffi as cairo
import numpy as np

BG = (0x0E / 255.0, 0x13 / 255.0, 0x1B / 255.0)
BAR_BG = (0x17 / 255.0, 0x1E / 255.0, 0x29 / 255.0)
BORDER = (0x2A / 255.0, 0x34 / 255.0, 0x44 / 255.0)
PILL_BG = (0x23 / 255.0, 0x2D / 255.0, 0x3D / 255.0)
TEXT_COL = (0xE2 / 255.0, 0xE8 / 255.0, 0xF0 / 255.0)
MUTED_COL = (0x94 / 255.0, 0xA3 / 255.0, 0xB8 / 255.0)
EDGE_COL = (0xCB / 255.0, 0xD5 / 255.0, 0xE0 / 255.0)

LAYER_ORDER = ("B", "In2", "In1", "F")
COLORS = {
    "F": (0xF5 / 255.0, 0x65 / 255.0, 0x65 / 255.0),
    "In1": (0xEC / 255.0, 0xC9 / 255.0, 0x4B / 255.0),
    "In2": (0x48 / 255.0, 0xBB / 255.0, 0x78 / 255.0),
    "B": (0x42 / 255.0, 0x99 / 255.0, 0xE1 / 255.0),
}
POLY_COLORS = {
    "+5V_VBUS": (245 / 255.0, 158 / 255.0, 11 / 255.0, 0.24),
    "+3V3_DIG": (74 / 255.0, 222 / 255.0, 128 / 255.0, 0.22),
    "+3V3_ANA": (56 / 255.0, 189 / 255.0, 248 / 255.0, 0.22),
    "+3V0_REF": (192 / 255.0, 132 / 255.0, 252 / 255.0, 0.24),
    "+1V1_CORE": (244 / 255.0, 114 / 255.0, 182 / 255.0, 0.24),
}
DRC_RE = re.compile(r"@\s*\(([-\d.]+),([-\d.]+)\)")


def _round_rect(ctx: cairo.Context, x: float, y: float, w: float, h: float, r: float) -> None:
    r = min(r, w * 0.5, h * 0.5)
    ctx.new_sub_path()
    ctx.arc(x + w - r, y + r, r, -math.pi * 0.5, 0.0)
    ctx.arc(x + w - r, y + h - r, r, 0.0, math.pi * 0.5)
    ctx.arc(x + r, y + h - r, r, math.pi * 0.5, math.pi)
    ctx.arc(x + r, y + r, r, math.pi, math.pi * 1.5)
    ctx.close_path()


def _draw_pill(
    ctx: cairo.Context,
    x: float,
    y: float,
    text: str,
    fill=PILL_BG,
    stroke=BORDER,
    fg=TEXT_COL,
    font_size: float = 14.0,
    font_family: str = "DejaVu Sans Mono",
    dot_col=None,
) -> float:
    ctx.save()
    ctx.select_font_face(font_family, cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD if dot_col else cairo.FONT_WEIGHT_NORMAL)
    ctx.set_font_size(font_size)
    ext = ctx.text_extents(text)
    pad_x = 12.0
    extra_dot = 14.0 if dot_col else 0.0
    pw = ext[4] + 2.0 * pad_x + extra_dot
    ph = 28.0
    _round_rect(ctx, x, y, pw, ph, ph * 0.5)
    ctx.set_source_rgba(*fill)
    ctx.fill_preserve()
    ctx.set_source_rgba(*stroke)
    ctx.set_line_width(1.0)
    ctx.stroke()
    tx = x + pad_x
    if dot_col is not None:
        ctx.arc(tx + 4.0, y + ph * 0.5, 4.5, 0.0, math.tau)
        ctx.set_source_rgb(*dot_col)
        ctx.fill()
        tx += extra_dot
    ctx.set_source_rgb(*fg)
    ctx.move_to(tx, y + ph * 0.5 + font_size * 0.35)
    ctx.show_text(text)
    ctx.restore()
    return pw


def _stroke_arc_3pt(ctx: cairo.Context, x1: float, y1: float, xm: float, ym: float, x2: float, y2: float) -> None:
    ax, ay = xm - x1, ym - y1
    bx, by = x2 - x1, y2 - y1
    d = 2.0 * (ax * by - ay * bx)
    if abs(d) < 1e-6:
        ctx.move_to(x1, y1)
        ctx.line_to(xm, ym)
        ctx.line_to(x2, y2)
        ctx.stroke()
        return
    a2 = ax * ax + ay * ay
    b2 = bx * bx + by * by
    cx = x1 + (by * a2 - ay * b2) / d
    cy = y1 + (ax * b2 - bx * a2) / d
    r = math.hypot(x1 - cx, y1 - cy)
    if not math.isfinite(r) or r > 500.0:
        ctx.move_to(x1, y1)
        ctx.line_to(xm, ym)
        ctx.line_to(x2, y2)
        ctx.stroke()
        return
    a1 = math.atan2(y1 - cy, x1 - cx)
    am = math.atan2(ym - cy, xm - cx)
    a3 = math.atan2(y2 - cy, x2 - cx)
    tau = math.tau
    ccw = ((am - a1) % tau) > ((a3 - a1) % tau)
    ctx.new_sub_path()
    if ccw:
        ctx.arc_negative(cx, cy, r, a1, a3)
    else:
        ctx.arc(cx, cy, r, a1, a3)
    ctx.stroke()


def render_board_panel(
    ctx: cairo.Context,
    vx: float,
    vy: float,
    vw: float,
    vh: float,
    data: dict,
    bounds: tuple[float, float, float, float],
    highlight_box: tuple[float, float, float, float] | None = None,
    panel_label: str | None = None,
) -> None:
    x0, y0, x1, y1 = bounds
    bw = max(1e-3, x1 - x0)
    bh = max(1e-3, y1 - y0)
    pad = 18.0
    zoom = min((vw - 2.0 * pad) / bw, (vh - 2.0 * pad) / bh)
    ox = vx + (vw - bw * zoom) * 0.5 - x0 * zoom
    oy = vy + (vh - bh * zoom) * 0.5 - y0 * zoom

    ctx.save()
    ctx.rectangle(vx, vy, vw, vh)
    ctx.clip()

    ctx.set_source_rgb(*BG)
    ctx.rectangle(vx, vy, vw, vh)
    ctx.fill()

    ctx.save()
    ctx.translate(ox, oy)
    ctx.scale(zoom, zoom)

    # Power plane polygons
    for item in data.get("power_polys") or ():
        net, _lay, poly = item[0], item[1], item[2]
        if not poly or len(poly) < 3:
            continue
        col = POLY_COLORS.get(net, (163 / 255.0, 230 / 255.0, 53 / 255.0, 0.20))
        ctx.set_source_rgba(*col)
        ctx.move_to(poly[0][0], poly[0][1])
        for px, py in poly[1:]:
            ctx.line_to(px, py)
        ctx.close_path()
        ctx.fill()

    # Board outline & holes
    ctx.set_source_rgb(*EDGE_COL)
    ctx.set_line_width(max(0.14, 1.2 / zoom))
    for poly in data.get("edge") or ():
        if not poly:
            continue
        ctx.move_to(poly[0][0], poly[0][1])
        for px, py in poly[1:]:
            ctx.line_to(px, py)
        ctx.close_path()
        ctx.stroke()

    # Pads (layer-ordered B -> In2 -> In1 -> F)
    pads_by_layer: dict[str, list[tuple[float, float, float, float]]] = {k: [] for k in LAYER_ORDER}
    other_pads = []
    for p in data.get("pads") or ():
        bb = p["bb"]
        lay = p["layer"]
        if lay in pads_by_layer:
            pads_by_layer[lay].append(bb)
        else:
            other_pads.append((lay, bb))
    for lay in LAYER_ORDER:
        r, g, b = COLORS[lay]
        ctx.set_source_rgba(r, g, b, 0x55 / 255.0)
        for bx0, by0, bx1, by1 in pads_by_layer[lay]:
            ctx.rectangle(bx0, by0, bx1 - bx0, by1 - by0)
        ctx.fill()
    for _lay, (bx0, by0, bx1, by1) in other_pads:
        ctx.set_source_rgba(0x94 / 255.0, 0xA3 / 255.0, 0xB8 / 255.0, 0x55 / 255.0)
        ctx.rectangle(bx0, by0, bx1 - bx0, by1 - by0)
        ctx.fill()

    # Segments & arcs (layer-ordered B -> In2 -> In1 -> F)
    segs_by_layer: dict[str, list] = {k: [] for k in LAYER_ORDER}
    for s in data.get("segments") or ():
        segs_by_layer.setdefault(s[1], []).append(s)
    arcs_by_layer: dict[str, list] = {k: [] for k in LAYER_ORDER}
    for a in data.get("arcs") or ():
        arcs_by_layer.setdefault(a[1], []).append(a)

    ctx.set_line_cap(cairo.LINE_CAP_ROUND)
    for lay in LAYER_ORDER:
        ctx.set_source_rgb(*COLORS[lay])
        for _net, _l, lw, sx1, sy1, sx2, sy2, *_ in segs_by_layer.get(lay, ()):
            ctx.set_line_width(lw)
            ctx.move_to(sx1, sy1)
            ctx.line_to(sx2, sy2)
            ctx.stroke()
        for _net, _l, lw, ax1, ay1, axm, aym, ax2, ay2 in arcs_by_layer.get(lay, ()):
            ctx.set_line_width(lw)
            _stroke_arc_3pt(ctx, ax1, ay1, axm, aym, ax2, ay2)

    # Vias
    for _net, vx_m, vy_m, sz, dr in data.get("vias") or ():
        ctx.set_source_rgb(*TEXT_COL)
        ctx.arc(vx_m, vy_m, sz * 0.5, 0.0, math.tau)
        ctx.fill()
        ctx.set_source_rgb(*BG)
        ctx.arc(vx_m, vy_m, dr * 0.5, 0.0, math.tau)
        ctx.fill()

    # DRC error rings
    ctx.set_source_rgb(0xFB / 255.0, 0x71 / 255.0, 0x85 / 255.0)
    ctx.set_line_width(max(0.25, 2.0 / zoom))
    for err in data.get("drc_errors") or ():
        m = DRC_RE.search(err)
        if m:
            ex, ey = float(m.group(1)), float(m.group(2))
            ctx.arc(ex, ey, 0.9, 0.0, math.tau)
            ctx.stroke()

    # Optional focus box indicator on full-board panel
    if highlight_box is not None:
        hx0, hy0, hx1, hy1 = highlight_box
        ctx.set_source_rgba(56 / 255.0, 189 / 255.0, 248 / 255.0, 0.85)
        ctx.set_line_width(max(0.25, 2.0 / zoom))
        ctx.set_dash([1.2, 0.8])
        ctx.rectangle(hx0, hy0, hx1 - hx0, hy1 - hy0)
        ctx.stroke()
        ctx.set_dash([])

    ctx.restore()

    if panel_label:
        ctx.save()
        ctx.select_font_face("DejaVu Sans Mono", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
        ctx.set_font_size(12.0)
        ctx.set_source_rgba(0x94 / 255.0, 0xA3 / 255.0, 0xB8 / 255.0, 0.85)
        ctx.move_to(vx + 14.0, vy + 20.0)
        ctx.show_text(panel_label)
        ctx.restore()

    ctx.restore()


def render_hud(
    ctx: cairo.Context,
    w: int,
    hud_h: int,
    title: str,
    data: dict,
    frame_idx: int,
    total_frames: int,
) -> None:
    ctx.save()
    ctx.set_source_rgb(*BAR_BG)
    ctx.rectangle(0, 0, w, hud_h)
    ctx.fill()

    m = data.get("meta") or {}
    done = bool(m.get("done"))

    x = 14.0
    y = 11.0
    pw = _draw_pill(ctx, x, y, title, fill=PILL_BG, stroke=BORDER, fg=TEXT_COL, font_size=14.0, font_family="DejaVu Sans")
    x += pw + 10.0

    if done:
        pw = _draw_pill(
            ctx, x, y, "DONE",
            fill=(56 / 255.0, 189 / 255.0, 248 / 255.0, 0.16),
            stroke=(56 / 255.0, 189 / 255.0, 248 / 255.0, 0.55),
            fg=(0x38 / 255.0, 0xBD / 255.0, 0xF8 / 255.0),
            font_size=13.0, font_family="DejaVu Sans",
            dot_col=(0x38 / 255.0, 0xBD / 255.0, 0xF8 / 255.0),
        )
    else:
        pw = _draw_pill(
            ctx, x, y, "LIVE",
            fill=(16 / 255.0, 185 / 255.0, 129 / 255.0, 0.16),
            stroke=(16 / 255.0, 185 / 255.0, 129 / 255.0, 0.55),
            fg=(0x34 / 255.0, 0xD3 / 255.0, 0x99 / 255.0),
            font_size=13.0, font_family="DejaVu Sans",
            dot_col=(0x10 / 255.0, 0xB9 / 255.0, 0x81 / 255.0),
        )
    x += pw + 10.0

    el = m.get("elapsed_ms", 0)
    t_str = f" | {el / 1000.0:.1f}s" if el else ""
    sh = m.get("shared_cells")
    sh_str = f" | shared {sh}" if (isinstance(sh, int) and not done) else ""
    stage_str = f"{m.get('stage', 'running')}{sh_str}{t_str}"
    pw = _draw_pill(ctx, x, y, stage_str, font_size=13.5)

    sig = m.get("sig_vias", "?")
    tot = len(data.get("vias") or ())
    segs = len(data.get("segments") or ())
    arcs = len(data.get("arcs") or ())
    inc = len(data.get("incomplete") or ())
    drc = len(data.get("drc_errors") or ())
    stats_str = f"vias {tot} (sig {sig}) | segs {segs} | arcs {arcs} | unconn {inc} | drc {drc}"
    ctx.select_font_face("DejaVu Sans Mono", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_NORMAL)
    ctx.set_font_size(13.5)
    sext = ctx.text_extents(stats_str)
    stats_w = sext[4] + 24.0
    _draw_pill(ctx, w - stats_w - 14.0, y, stats_str, font_size=13.5)

    # Bottom HUD divider + progress bar
    ctx.set_source_rgb(*BORDER)
    ctx.rectangle(0, hud_h - 2, w, 2)
    ctx.fill()
    prog = (frame_idx + 1) / max(1, total_frames)
    ctx.set_source_rgb(*(COLORS["In2"] if done else (0x38 / 255.0, 0xBD / 255.0, 0xF8 / 255.0)))
    ctx.rectangle(0, hud_h - 3, w * prog, 3)
    ctx.fill()
    ctx.restore()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("frames_dir")
    ap.add_argument("out_mp4")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--focus-crop", help="Optional x0,y0,x1,y1 zoom panel below full board")
    ap.add_argument("--title", default="ProbePen-AI rroute")
    ap.add_argument("--hold-secs", type=float, default=2.5)
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.frames_dir, "frame_*.json")))
    if not files:
        print(f"ERROR: no frame_*.json files found in {args.frames_dir}", file=sys.stderr)
        return 1

    focus_box = None
    if args.focus_crop:
        parts = [float(v) for v in args.focus_crop.split(",")]
        if len(parts) != 4:
            raise ValueError("--focus-crop expects x0,y0,x1,y1")
        focus_box = (parts[0], parts[1], parts[2], parts[3])

    W = 1920
    HUD_H = 52
    H = 760 if focus_box else 440

    os.makedirs(os.path.dirname(os.path.abspath(args.out_mp4)), exist_ok=True)
    cmd = [
        "ffmpeg",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgra",
        "-s",
        f"{W}x{H}",
        "-r",
        f"{args.fps}",
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-crf",
        "16",
        "-preset",
        "medium",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        args.out_mp4,
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    assert proc.stdin is not None

    surface = cairo.ImageSurface(cairo.FORMAT_ARGB32, W, H)
    ctx = cairo.Context(surface)
    last_frame_bytes: bytes | None = None
    total = len(files)

    for idx, fpath in enumerate(files):
        with open(fpath, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        bw = float(data.get("length", 125.0))
        bh = float(data.get("width", 17.6))
        full_bounds = (-1.0, -bh * 0.5 - 0.8, bw + 1.0, bh * 0.5 + 0.8)

        render_hud(ctx, W, HUD_H, args.title, data, idx, total)
        if focus_box is not None:
            top_h = 296
            render_board_panel(
                ctx, 0, HUD_H, W, top_h, data, full_bounds,
                highlight_box=focus_box,
                panel_label="FULL BOARD (125 x 17.6 mm) — ZOOMED REGION HIGHLIGHTED",
            )
            ctx.set_source_rgb(*BORDER)
            ctx.rectangle(0, HUD_H + top_h, W, 3)
            ctx.fill()
            render_board_panel(
                ctx, 0, HUD_H + top_h + 3, W, H - (HUD_H + top_h + 3), data, focus_box,
                panel_label=f"ZOOM: x=[{focus_box[0]:.1f}, {focus_box[2]:.1f}] y=[{focus_box[1]:.1f}, {focus_box[3]:.1f}] mm",
            )
        else:
            render_board_panel(ctx, 0, HUD_H, W, H - HUD_H, data, full_bounds)

        surface.flush()
        buf = np.frombuffer(surface.get_data(), dtype=np.uint8).tobytes()
        proc.stdin.write(buf)
        last_frame_bytes = buf

    hold_frames = max(0, int(round(args.fps * args.hold_secs)))
    if last_frame_bytes is not None:
        for _ in range(hold_frames):
            proc.stdin.write(last_frame_bytes)

    proc.stdin.close()
    stderr_out = proc.stderr.read().decode("utf-8", errors="replace") if proc.stderr else ""
    rc = proc.wait()
    if rc != 0:
        print(f"ERROR: ffmpeg exited {rc}:\n{stderr_out}", file=sys.stderr)
        return rc

    print(
        f"Rendered {args.out_mp4}: {total} captured frames + {hold_frames} hold frames @ {args.fps} fps ({W}x{H})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
