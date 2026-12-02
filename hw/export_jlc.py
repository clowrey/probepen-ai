"""JLCPCB fabrication & PCBA exports: hw/out/jlc/{gerbers.zip, bom.csv, cpl.csv, accessories.csv, cost.md} + hw/out/board.step.

Run with local KiCad Python:
    ~/.local/bin/kicad-python hw/export_jlc.py [--offline]
"""
from __future__ import annotations

import csv
import shutil
import subprocess
import sys
import tempfile
import zipfile
from collections import defaultdict
from datetime import date
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hw import design  # noqa: E402
from hw.gen_pcb import HW_Y, L, OX, OY, PCB_FILE, W  # noqa: E402
from hw.parts import PARTS  # noqa: E402

OUT_ROOT = HERE / "out"
OUT = OUT_ROOT / "jlc"
STEP_OUT = OUT_ROOT / "board.step"
KCLI = shutil.which("kicad-cli") or str(Path.home() / ".local" / "bin" / "kicad-cli")
QTYS = (10, 20, 30, 50, 100)

EXTENDED_FEE = 3.00
PCBA_SETUP = 8.24 + 0.99
STENCIL = 1.55
SMT_JOINT = 0.0017
THT_JOINT = 0.0173
PCB_FAB_4L = {10: 14.0, 20: 21.0, 30: 28.0, 50: 42.0, 100: 74.0}
SHIPPING = {10: 20.0, 20: 25.0, 30: 30.0, 50: 40.0, 100: 60.0}


def placed():
    return [c for c in design.COMPONENTS if c.part and PARTS[c.part].footprint and not c.dnp]


def gerbers_and_step() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        layers = "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts"
        subprocess.run(
            [
                str(KCLI), "pcb", "export", "gerbers",
                "--layers", layers, "--use-drill-file-origin", "--no-protel-ext",
                "-o", tmp + "/", str(PCB_FILE),
            ],
            check=True, capture_output=True, text=True,
        )
        subprocess.run(
            [
                str(KCLI), "pcb", "export", "drill",
                "--drill-origin", "plot", "--excellon-separate-th",
                "--generate-map", "--map-format", "gerberx2",
                "-o", tmp + "/", str(PCB_FILE),
            ],
            check=True, capture_output=True, text=True,
        )
        with zipfile.ZipFile(OUT / "gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
            for f in sorted(Path(tmp).iterdir()):
                z.write(f, f.name)

    cmd = [
        str(KCLI), "pcb", "export", "step",
        "--subst-models", "--drill-origin",
        "--output", str(STEP_OUT), str(PCB_FILE),
    ]
    res = subprocess.run(cmd, check=False, capture_output=True, text=True)
    if res.returncode != 0 or not STEP_OUT.is_file() or STEP_OUT.stat().st_size == 0:
        subprocess.run(
            [str(KCLI), "pcb", "export", "step", "--drill-origin", "--output", str(STEP_OUT), str(PCB_FILE)],
            check=True, capture_output=True, text=True,
        )


def bom():
    groups = defaultdict(list)
    for c in placed():
        groups[c.part].append(c.ref)
    with open(OUT / "bom.csv", "w", newline="", encoding="utf8") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "JLCPCB Part #"])
        for key, refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
            p = PARTS[key]
            fp_name = p.footprint.split(":", 1)[1] if ":" in p.footprint else p.footprint
            w.writerow([p.mpn or p.value, ",".join(refs), fp_name, p.lcsc])
    return groups


def cpl() -> None:
    board = pcbnew.LoadBoard(str(PCB_FILE.resolve()))
    fps = {fp.GetReference(): fp for fp in board.GetFootprints()}
    with open(OUT / "cpl.csv", "w", newline="", encoding="utf8") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Val", "Package", "Mid X", "Mid Y", "Rotation", "Layer"])
        for c in placed():
            fp = fps[c.ref]
            xs = [b for p in fp.Pads() for b in (p.GetBoundingBox().GetLeft(), p.GetBoundingBox().GetRight())]
            ys = [b for p in fp.Pads() for b in (p.GetBoundingBox().GetTop(), p.GetBoundingBox().GetBottom())]
            if xs and ys:
                x = (min(xs) + max(xs)) / 2e6 - OX
                y = (OY + HW_Y) - (min(ys) + max(ys)) / 2e6
            else:
                pos = fp.GetPosition()
                x = pcbnew.ToMM(pos.x) - OX
                y = (OY + HW_Y) - pcbnew.ToMM(pos.y)
            p_info = PARTS[c.part]
            offset_rot = getattr(p_info, "jlc_rot", getattr(p_info, "rotation", 0))
            rot = (fp.GetOrientationDegrees() + offset_rot) % 360
            layer = "Bottom" if fp.GetLayer() == pcbnew.B_Cu else "Top"
            fp_name = p_info.footprint.split(":", 1)[1] if ":" in p_info.footprint else p_info.footprint
            w.writerow([c.ref, c.value, fp_name, f"{x:.3f}mm", f"{y:.3f}mm", f"{rot:g}", layer])


def accessories() -> None:
    with open(OUT / "accessories.csv", "w", newline="", encoding="utf8") as f:
        w = csv.writer(f)
        w.writerow(["Item", "Spec", "Qty per board", "Notes"])
        w.writerow(["IPS Display", "Wisevision (Newvisio) N114-2413THBIG01-H13, 1.14in 135x240 ST7789V, 13P 0.7 mm "
                    "solder FPC (LCSC/JLC C2890618)", 1,
                    "Glass out, flex flat onto the B.Cu J4 pads: its pin table and pin-1 side match J4; checked "
                    "against the datasheet drawing and the LCSC photos (contacts exposed on the back of the flex)"])
        w.writerow(["Probe Holders", "R100-2S pogo-probe sleeve, gold-plated brass, 1.67 mm OD x 23.7 mm (P100 probes)", 3,
                    "DNP J5: soldered along the CH1 / GND / CH2 nose pads, mouth 8.7 mm in front of the board; "
                    "not stocked by LCSC/JLC"])
        w.writerow(["Probe Tips", "P100-series test probe, 1.36 mm (pointed, crown or other tip)", 2,
                    "Plug into the CH1 and CH2 holders"])
        w.writerow(["Ground Lead", "P100 probe on a flexible lead to a mini hook clip", 1,
                    "Plugs into the centre (GND) holder"])
        w.writerow(["Logic Pod Cable", "JST-SH 6P SHR-06V-S-B + micro-grabber harness", 1, "Plugs into J3 (HC-SH1.0-6PWT)"])
        w.writerow(["Dual 8-bit ADC", "AD9288BSTZ-80 / MXT2088 LQFP-48", 1, "DNP on F.Cu U2; hand-soldered by user"])
        w.writerow(["Front Worklight LEDs", "XINGLIGHT XL-3806UWC side-view white LED", 2, "DNP on B.Cu nose tip LED1/LED2; hand-soldered by user"])
        w.writerow(["Case Fasteners", "M2 x 8 mm self-tapping pan head screw", 2,
                    "Through the top shell and the PCB H1/H2 2.2 mm holes, self-tapping into 1.7 mm pilots in the bottom bosses"])


def joints() -> tuple[int, int]:
    smt = tht = 0
    board = pcbnew.LoadBoard(str(PCB_FILE.resolve()))
    refs = {c.ref for c in placed()}
    for fp in board.GetFootprints():
        if fp.GetReference() not in refs:
            continue
        for p in fp.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
                tht += 1
            elif p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
                smt += 1
    return smt, tht


def cost(groups: dict[str, list[str]], offline: bool = False) -> None:
    from hw.tools import jlc
    if offline and (OUT / "cost.md").exists() and "(offline)" not in (OUT / "cost.md").read_text(encoding="utf8"):
        print("offline: kept the cost.md with live prices")
        return
    info = {}
    for key in groups:
        p = PARTS[key]
        try:
            info[key] = None if offline else jlc.lookup(p.lcsc)
        except Exception as exc:
            info[key] = None
            print("price lookup skipped", key, exc)

    per_board = {k: len(v) for k, v in groups.items()}
    extended = sorted(
        k for k in groups
        if (info.get(k) and info[k]["lib"] != "base" and not info[k].get("preferred"))
        or (not info.get(k) and not PARTS[k].basic and not PARTS[k].extra.get("preferred"))
    )
    smt, tht = joints()

    lines = [
        f"# ProbePen-AI: cost estimate ({date.today().isoformat()})\n",
        "Parts prices are live from JLC when online; fees, 4-layer PCB fabrication, and shipping are estimates.\n",
        f"- Board: {L:.0f} x {W:.1f} mm, 4-layer JLC04161H-7628",
        f"- Unique placed parts: {len(groups)}; Extended parts: {len(extended)} (${EXTENDED_FEE:.2f} each per order)",
        f"- Joints per board: {smt} SMT, {tht} through-hole\n",
        "| Boards | Parts | Extended fees | Setup + stencil | Joints | PCB 4L (est.) | Shipping (est.) | Total | Per board |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for n in QTYS:
        parts_cost = 0.0
        for key, qty in per_board.items():
            if info.get(key) and info[key]["prices"]:
                parts_cost += jlc.price_at(info[key]["prices"], qty * n) * qty * n
        fees = EXTENDED_FEE * len(extended)
        setup = PCBA_SETUP + STENCIL
        jnt = (smt * SMT_JOINT + tht * THT_JOINT) * n
        total = parts_cost + fees + setup + jnt + PCB_FAB_4L[n] + SHIPPING[n]
        lines.append(
            f"| {n} | ${parts_cost:.2f} | ${fees:.2f} | ${setup:.2f} | ${jnt:.2f} "
            f"| ${PCB_FAB_4L[n]:.2f} | ${SHIPPING[n]:.2f} | ${total:.2f} | ${total / n:.2f} |"
        )

    lines.extend([
        "\n## Parts\n",
        "| Part | LCSC | Per board | Type | Stock | Unit @30 boards |",
        "|---|---|---|---|---|---|",
    ])
    for key, qty in sorted(per_board.items()):
        p = PARTS[key]
        i = info.get(key)
        if i and i["prices"]:
            lib = "Basic" if i["lib"] == "base" else "Extended"
            lines.append(
                f"| {p.mpn or p.value} | {p.lcsc} | {qty} | {lib} | {i['stock']} | ${jlc.price_at(i['prices'], qty * 30):.4f} |"
            )
        else:
            lib = "Basic" if p.basic else "Extended"
            lines.append(f"| {p.mpn or p.value} | {p.lcsc} | {qty} | {lib} | ? | (offline) |")
    (OUT / "cost.md").write_text("\n".join(lines) + "\n", encoding="utf8", newline="\n")


def main() -> None:
    offline = "--offline" in sys.argv
    OUT.mkdir(parents=True, exist_ok=True)
    gerbers_and_step()
    groups = bom()
    cpl()
    accessories()
    cost(groups, offline=offline)
    print("wrote", sorted(p.name for p in OUT.iterdir()), "and", STEP_OUT.name)


if __name__ == "__main__":
    main()
