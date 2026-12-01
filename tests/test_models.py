"""Every part on the board has a 3D model that resolves (bare test pads and mounting holes excepted)."""
from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "hw" / "probepen_ai.kicad_pcb"
NO_BODY = ("MountingHole", "TestPoint", "NetTie")


def footprints():
    text = BOARD.read_text(encoding="utf8")
    for block in text.split("\n\t(footprint ")[1:]:
        name = block.split('"', 2)[1]
        ref = re.search(r'\(property "Reference" "([^"]+)"', block).group(1)
        models = re.findall(r'\(model "([^"]+)"', block)
        yield ref, name, models


def test_every_part_has_a_model_file():
    missing = []
    for ref, name, models in footprints():
        if any(k in name for k in NO_BODY):
            continue
        paths = [Path(m.replace("${KIPRJMOD}", str(BOARD.parent))) for m in models]
        if not paths or not all(p.is_file() for p in paths):
            missing.append(f"{ref} ({name}): {models}")
    assert not missing, "parts without a 3D model:\n" + "\n".join(missing)


def test_library_models_carry_colours():
    """Every model in the project's library (KiCad, vendor and build123d ones) is coloured, so renders aren't grey."""
    lib = ROOT / "hw" / "lib" / "ppa.3dshapes"
    models = sorted(lib.glob("*.step")) + sorted((lib / "gen").glob("*.step"))
    assert len(models) >= 20
    for p in models:
        assert "COLOUR_RGB" in p.read_text(encoding="utf8", errors="replace"), p.name


def test_library_holds_only_used_models():
    """hw/lib/ppa.3dshapes is this board's library: every model in it is used, and README.md lists each one."""
    lib = ROOT / "hw" / "lib" / "ppa.3dshapes"
    used = {m.split("/lib/ppa.3dshapes/", 1)[1] for _, _, models in footprints() for m in models}
    files = {p.relative_to(lib).as_posix() for p in lib.rglob("*.step")}
    assert files == used, ("unused", sorted(files - used), "missing", sorted(used - files))
    readme = (lib / "README.md").read_text(encoding="utf8")
    assert not [f for f in files if f.rsplit("/", 1)[-1] not in readme], "README.md misses some models"
