"""Copy the KiCad library 3D models of this board's standard parts into the project's model library.

hw/lib/ppa.3dshapes holds every 3D model on the board, so the board needs nothing outside the repo (the same
arrangement as the CellKeeper board's lib/CellKeeper.3dshapes). For each footprint taken from a KiCad library
(hw/out/fp_geometry.json lists them), this copies KiCad's own model, `<lib>.3dshapes/<name>.step`, to the top of
hw/lib/ppa.3dshapes. hw/gen_pcb.py then uses it in preference to a hw/gen_3d.py model; parts that KiCad has no model
for keep theirs from gen/. hw/lib/ppa.3dshapes/README.md lists where every model comes from.

    python3 hw/tools/localize_models.py [KICAD_3DMODEL_DIR]
"""
from __future__ import annotations

import json
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LIB = ROOT / "hw" / "lib" / "ppa.3dshapes"
GEOM = ROOT / "hw" / "out" / "fp_geometry.json"

# Project footprints with the same body as a KiCad library part: they use that part's model.
ALIASES = {
    "RP2350_80QFN_minimal__C_0402_1005Metric_small_pads": "C_0402_1005Metric.step",
}


def kicad_model_dir() -> Path:
    candidates = [Path(sys.argv[1])] if len(sys.argv) > 1 else []
    candidates += [Path(os.environ[v]) for v in ("KICAD10_3DMODEL_DIR", "KICAD9_3DMODEL_DIR") if v in os.environ]
    candidates += [Path("/usr/share/kicad/3dmodels"), Path(r"C:\Program Files\KiCad\10.0\share\kicad\3dmodels")]
    for c in candidates:
        if c.is_dir():
            return c
    sys.exit("KiCad's 3D model library not found: pass its folder (the one holding *.3dshapes)")


def main() -> None:
    src = kicad_model_dir()
    fpids = json.loads(GEOM.read_text(encoding="utf8"))
    LIB.mkdir(parents=True, exist_ok=True)
    copied, missing = [], []
    for fpid in sorted(fpids):
        lib, name = fpid.split(":", 1)
        model = src / f"{lib}.3dshapes" / f"{name}.step"
        if model.is_file():
            shutil.copyfile(model, LIB / model.name)
            copied.append(f"{lib}/{model.name}")
        elif not lib.startswith(("ppa", "rpi", "MountingHole", "TestPoint")):
            missing.append(fpid)
    print(f"copied {len(copied)} KiCad models from {src} to {LIB}")
    for c in copied:
        print("  ", c)
    if missing:
        print("no KiCad model for:", ", ".join(missing))


if __name__ == "__main__":
    main()
