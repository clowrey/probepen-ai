#!/usr/bin/env bash
# Pure-Rust + RTX 5070 Ti CUDA GPU router pipeline (zero Python, zero KiCad calls).
# Starts from a clean blank unrouted board on every run (preserving only CellKeeper MCU regulator copper).
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
cd "$ROOT"

export TMPDIR=${TMPDIR:-/tmp/pp_rroute_work/tmp}
mkdir -p "$TMPDIR" hw/out docs/img
export PATH="$HOME/.local/cuda/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH"
export CARGO_BUILD_JOBS=${CARGO_BUILD_JOBS:-8}
export RAYON_NUM_THREADS=${RAYON_NUM_THREADS:-8}

t0=$(date +%s)
cargo build --release --offline --manifest-path hw/tools/rroute/Cargo.toml

hw/tools/rroute/target/release/rroute \
  hw/probepen_ai.kicad_pcb \
  hw/routes.py \
  --out-pcb hw/probepen_ai.kicad_pcb \
  --plan hw/routing_plan.json \
  --stuck-dir hw/out/stuck \
  --live-json hw/out/rroute_live.json \
  --render-png hw/out/rroute_layers.png \
  --detail-png docs/img/layer_detail.png \
  --render-svg docs/img/board_layers.svg \
  --detail-svg docs/img/layer_detail.svg \
  --trials 4 \
  --max-secs 220 \
  --dru hw/probepen_ai.kicad_dru

cp hw/out/rroute_layers.png docs/img/board_layers.png

hw/tools/rroute/target/release/rroute \
  --drc-only hw/probepen_ai.kicad_pcb hw/routes.py \
  --dru hw/probepen_ai.kicad_dru

hw/tools/rroute/target/release/rroute \
  --drc-pcb hw/probepen_ai.kicad_pcb \
  --dru hw/probepen_ai.kicad_dru

t1=$(date +%s)
echo "=== rroute pure-Rust + GPU pipeline finished in $((t1 - t0))s ==="
