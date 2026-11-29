"""Native Rust + CUDA GPU router, tangent arcs, Voronoi power polygons, and DRC tests (zero KiCad calls)."""
from __future__ import annotations

import importlib.util
import json
import os
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
HW = ROOT / "hw"
RROUTE_DIR = HW / "tools" / "rroute"
RROUTE_BIN = RROUTE_DIR / "target" / "release" / "rroute"
PCB_FILE = HW / "probepen_ai.kicad_pcb"
ROUTES_FILE = HW / "routes.py"
DRU_FILE = HW / "probepen_ai.kicad_dru"
PLAN_FILE = HW / "routing_plan.json"


def _gpu_env() -> dict[str, str]:
    env = dict(os.environ)
    extra = [
        str(Path.home() / ".local" / "cuda" / "bin"),
        str(Path.home() / ".cargo" / "bin"),
        str(Path.home() / ".local" / "bin"),
    ]
    env["PATH"] = ":".join(extra + [env.get("PATH", "")])
    return env


@pytest.fixture(scope="module")
def rroute_bin() -> Path:
    if not RROUTE_BIN.is_file():
        r = subprocess.run(
            ["cargo", "build", "--release", "--offline", "--manifest-path", str(RROUTE_DIR / "Cargo.toml")],
            cwd=ROOT,
            env=_gpu_env(),
            capture_output=True,
            text=True,
        )
        assert r.returncode == 0, r.stderr[-2000:]
    assert RROUTE_BIN.is_file()
    assert PCB_FILE.is_file()
    assert ROUTES_FILE.is_file()
    return RROUTE_BIN


def _load_routes(path: Path):
    spec = importlib.util.spec_from_file_location("test_routes_mod", path)
    mod = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    spec.loader.exec_module(mod)
    return mod


def test_rroute_kicad_pcb_clean_slate_and_outputs():
    import math

    routes = _load_routes(ROUTES_FILE)
    assert len(routes.SEGMENTS) > 500
    assert len(routes.ARCS) >= 100
    assert len(routes.VIAS) > 100
    assert hasattr(routes, "POWER_POLYGONS")
    assert len(routes.POWER_POLYGONS) >= 4
    rail_nets = {p[0] for p in routes.POWER_POLYGONS}
    assert {"+5V_VBUS", "+3V3_DIG", "+3V3_ANA", "+3V0_REF"}.issubset(rail_nets)

    # Confirm rubber-band visibility tightening produces true non-octilinear off-angle Euclidean segments (> 2 deg from multiples of 45 deg)
    off_angle = 0
    for _net, _lay, _w, x0, y0, x1, y1 in routes.SEGMENTS:
        dx = x1 - x0
        dy = y1 - y0
        if dx * dx + dy * dy < 0.04:
            continue
        ang_deg = math.degrees(math.atan2(dy, dx)) % 45.0
        dist_to_octi = min(ang_deg, 45.0 - ang_deg)
        if dist_to_octi > 2.0:
            off_angle += 1
    assert off_angle >= 50, f"expected >= 50 off-angle tightened segments, got {off_angle}"


def test_rroute_drc_gpu_and_cpu_parity(rroute_bin: Path, tmp_path: Path):
    for extra, tag in (([], "gpu"), (["--no-gpu"], "cpu")):
        out_json = tmp_path / f"drc_{tag}.json"
        r = subprocess.run(
            [
                str(rroute_bin), "--drc-only", str(PCB_FILE), str(ROUTES_FILE),
                "--dru", str(DRU_FILE), "--drc-json", str(out_json), *extra,
            ],
            cwd=ROOT,
            env=_gpu_env(),
            capture_output=True,
            text=True,
        )
        assert r.returncode == 0, f"{tag} DRC failed:\n{r.stderr[-2000:]}"
        data = json.loads(out_json.read_text(encoding="utf8"))
        assert data["violations"] == [], data["violations"][:5]
        assert data["unconnected_items"] == [], data["unconnected_items"][:5]


def test_rroute_drc_pcb_roundtrip_gpu_and_cpu(rroute_bin: Path, tmp_path: Path):
    for extra, tag in (([], "gpu"), (["--no-gpu"], "cpu")):
        out_json = tmp_path / f"drc_pcb_{tag}.json"
        r = subprocess.run(
            [
                str(rroute_bin), "--drc-pcb", str(PCB_FILE),
                "--dru", str(DRU_FILE), "--drc-json", str(out_json), *extra,
            ],
            cwd=ROOT,
            env=_gpu_env(),
            capture_output=True,
            text=True,
        )
        assert r.returncode == 0, f"pcb {tag} DRC failed:\n{r.stderr[-2000:]}"
        data = json.loads(out_json.read_text(encoding="utf8"))
        assert data["violations"] == [], data["violations"][:5]
        assert data["unconnected_items"] == [], data["unconnected_items"][:5]


def test_rroute_drc_catches_crossing_and_short(rroute_bin: Path, tmp_path: Path):
    bad_routes = tmp_path / "bad_crossing.py"
    txt = ROUTES_FILE.read_text(encoding="utf8")
    inject = (
        "    ('BTN_UP_N', 'F', 0.15, 75.0, -5.0, 77.0, -3.0),\n"
        "    ('BTN_DOWN_N', 'F', 0.15, 75.0, -3.0, 77.0, -5.0),\n"
    )
    txt = txt.replace("SEGMENTS = [\n", f"SEGMENTS = [\n{inject}", 1)
    bad_routes.write_text(txt, encoding="utf8")

    out_json = tmp_path / "drc_cross.json"
    r = subprocess.run(
        [
            str(rroute_bin), "--drc-only", str(PCB_FILE), str(bad_routes),
            "--dru", str(DRU_FILE), "--drc-json", str(out_json), "--no-gpu",
        ],
        cwd=ROOT,
        env=_gpu_env(),
        capture_output=True,
        text=True,
    )
    assert r.returncode != 0
    data = json.loads(out_json.read_text(encoding="utf8"))
    assert data["summary"].get("tracks_crossing", 0) >= 1
    assert data["summary"].get("shorting_items", 0) >= 1


def test_rroute_drc_catches_dangling_and_unconnected(rroute_bin: Path, tmp_path: Path):
    txt = ROUTES_FILE.read_text(encoding="utf8")

    # 1. Dangling stub
    stub_py = tmp_path / "stub.py"
    stub_py.write_text(
        txt.replace("SEGMENTS = [\n", "SEGMENTS = [\n    ('BTN_UP_N', 'F', 0.15, 110.0, 2.0, 111.5, 2.0),\n", 1),
        encoding="utf8",
    )
    j_stub = tmp_path / "drc_stub.json"
    r1 = subprocess.run(
        [str(rroute_bin), "--drc-only", str(PCB_FILE), str(stub_py), "--dru", str(DRU_FILE), "--drc-json", str(j_stub), "--no-gpu"],
        cwd=ROOT,
        env=_gpu_env(),
        capture_output=True,
        text=True,
    )
    assert r1.returncode != 0
    assert json.loads(j_stub.read_text(encoding="utf8"))["summary"].get("track_dangling", 0) >= 1

    # 2. Unconnected net (remove ADC_ENCA)
    routes = _load_routes(ROUTES_FILE)
    segs = [s for s in routes.SEGMENTS if s[0] != "ADC_ENCA"]
    arcs = [a for a in routes.ARCS if a[0] != "ADC_ENCA"]
    unconn_py = tmp_path / "unconn.py"
    unconn_py.write_text(
        f"SEGMENTS = {segs!r}\nARCS = {arcs!r}\nVIAS = {routes.VIAS!r}\nPOWER_POLYGONS = {routes.POWER_POLYGONS!r}\n",
        encoding="utf8",
    )
    j_unconn = tmp_path / "drc_unconn.json"
    r2 = subprocess.run(
        [str(rroute_bin), "--drc-only", str(PCB_FILE), str(unconn_py), "--dru", str(DRU_FILE), "--drc-json", str(j_unconn), "--no-gpu"],
        cwd=ROOT,
        env=_gpu_env(),
        capture_output=True,
        text=True,
    )
    assert r2.returncode != 0
    assert len(json.loads(j_unconn.read_text(encoding="utf8"))["unconnected_items"]) >= 1


def test_rroute_gpu_pin_swap_sweep(rroute_bin: Path, tmp_path: Path):
    r = subprocess.run(
        [
            str(rroute_bin), str(PCB_FILE), str(tmp_path / "unused.py"),
            "--plan", str(PLAN_FILE), "--sweep-pins-only", "8",
        ],
        cwd=ROOT,
        env=_gpu_env(),
        capture_output=True,
        text=True,
    )
    assert r.returncode == 0, r.stderr[-2000:]
    assert "swept 8 pin-swap candidates" in r.stderr, r.stderr


def test_rroute_render_svg_valid(rroute_bin: Path, tmp_path: Path):
    import xml.etree.ElementTree as ET

    full_svg = tmp_path / "layers.svg"
    det_svg = tmp_path / "detail.svg"
    r = subprocess.run(
        [
            str(rroute_bin), "--render-pcb", str(PCB_FILE),
            "--render-svg", str(full_svg), "--detail-svg", str(det_svg), "--no-gpu",
        ],
        cwd=ROOT,
        env=_gpu_env(),
        capture_output=True,
        text=True,
    )
    assert r.returncode == 0, r.stderr[-2000:]
    for svg_path in (full_svg, det_svg):
        assert svg_path.is_file() and svg_path.stat().st_size > 100_000
        root = ET.parse(svg_path).getroot()
        assert root.tag.endswith("svg")
        ns = "{http://www.w3.org/2000/svg}"
        paths = root.findall(f".//{ns}path")
        assert len(paths) >= 10
        assert any("A" in p.attrib.get("d", "") for p in paths)
        assert any(p.attrib.get("fill-rule") == "evenodd" for p in paths)

    full_root = ET.parse(full_svg).getroot()
    ns = "{http://www.w3.org/2000/svg}"
    slot_lines = [
        ln for ln in full_root.findall(f".//{ns}line")
        if ln.attrib.get("stroke") == "#10141C" and ln.attrib.get("stroke-linecap") == "round"
    ]
    assert len(slot_lines) >= 20, f"expected >=20 USB-C slot lines across 5 panels, got {len(slot_lines)}"


def _arc_len(x0: float, y0: float, xm: float, ym: float, x1: float, y1: float) -> float:
    import math

    d = 2.0 * (x0 * (ym - y1) + xm * (y1 - y0) + x1 * (y0 - ym))
    if abs(d) < 1e-9:
        return math.hypot(x1 - x0, y1 - y0)
    a2 = x0 * x0 + y0 * y0
    b2 = xm * xm + ym * ym
    c2 = x1 * x1 + y1 * y1
    ux = (a2 * (ym - y1) + b2 * (y1 - y0) + c2 * (y0 - ym)) / d
    uy = (a2 * (x1 - xm) + b2 * (x0 - x1) + c2 * (xm - x0)) / d
    r = math.hypot(x0 - ux, y0 - uy)
    a0 = math.atan2(y0 - uy, x0 - ux)
    am = math.atan2(ym - uy, xm - ux)
    a1 = math.atan2(y1 - uy, x1 - ux)

    def _norm(ang: float, ref: float) -> float:
        while ang - ref <= -math.pi:
            ang += 2.0 * math.pi
        while ang - ref > math.pi:
            ang -= 2.0 * math.pi
        return ang

    am_u = _norm(am, a0)
    a1_u = _norm(a1, am_u)
    if (am_u - a0) * (a1_u - am_u) < 0.0:
        a1_u = a1_u + (2.0 * math.pi if a1_u < am_u else -2.0 * math.pi)
    return r * abs(a1_u - a0)


def test_rroute_usb_diff_pair_coupled_and_matched():
    import math

    routes = _load_routes(ROUTES_FILE)
    usb_nets = ("USB_DP", "USB_DM", "USB_CONN_DP", "USB_CONN_DM")
    vias = [v for v in routes.VIAS if v[0] in usb_nets]
    assert vias == [], f"USB diff pair nets must stay planar on F.Cu (0 vias), got {vias}"

    arcs_list = getattr(routes, "ARCS", [])
    lengths = {}
    arc_counts = {}
    for net in usb_nets:
        net_segs = [s for s in routes.SEGMENTS if s[0] == net]
        net_arcs = [a for a in arcs_list if a[0] == net]
        assert net_segs, f"Missing routed segments for {net}"
        for _, layer, w, *_ in net_segs:
            assert layer == "F", f"{net} routed on {layer}, expected F"
            assert abs(w - 0.22) < 1e-4, f"{net} width {w} != 0.22 mm (90 ohm spec)"
        for _, layer, w, *_ in net_arcs:
            assert layer == "F", f"{net} arc on {layer}, expected F"
            assert abs(w - 0.22) < 1e-4, f"{net} arc width {w} != 0.22 mm (90 ohm spec)"
        seg_l = sum(math.hypot(x1 - x0, y1 - y0) for _, _, _, x0, y0, x1, y1 in net_segs)
        arc_l = sum(_arc_len(*a[3:]) for a in net_arcs)
        lengths[net] = seg_l + arc_l
        arc_counts[net] = len(net_arcs)

    assert arc_counts["USB_DP"] + arc_counts["USB_DM"] >= 2
    assert arc_counts["USB_CONN_DP"] + arc_counts["USB_CONN_DM"] >= 4
    assert abs(lengths["USB_DP"] - lengths["USB_DM"]) < 1.5, f"USB_DP/DM skew: {lengths}"
    assert abs(lengths["USB_CONN_DP"] - lengths["USB_CONN_DM"]) < 2.5, f"USB_CONN_DP/DM skew: {lengths}"
