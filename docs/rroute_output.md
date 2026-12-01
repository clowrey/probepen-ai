# Pure-Rust + CUDA GPU Router & Auto-Placer Output (`rroute` V5)

This summary documents the pure-Rust + RTX 5070 Ti CUDA auto-placement and routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted `125.0 × 17.6 mm` board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.1M** (`board_layers.svg`, vs **11M** PNG) and **1.2M** (`layer_detail.svg`, vs **15M** PNG).

### Full 4-Layer Vertical Stack & Composite

![Full 4-layer stack and composite](img/board_layers.svg)

### ADC-to-MCU Detail (`x = 56..110 mm`)

![Detail x=56..110 mm](img/layer_detail.svg)

## Trace Length, Via & Geometry Summary

| Metric | Baseline (`316` vias) | Pre-V5 (`13e5869`) | Current V5 (`75980b8`) |
| --- | ---: | ---: | ---: |
| **Total trace length** (`segments + arcs`) | — | `2,077.2 mm` | **`2,125.3 mm`** |
| **Signal trace length** | — | `1,730.3 mm` | **`1,796.5 mm`** |
| **Power / GND trace length** | — | `346.9 mm` | **`328.8 mm`** |
| **Length by layer (`F.Cu` / `B.Cu` / `In2.Cu`)** | — | `1,140.6 / 818.4 / 118.2 mm` | **`1,165.8 / 862.0 / 97.5 mm`** |
| **Segments / Tangent arcs** | `1,392 / 571` | `1,352 / 559` | **`1,320 / 558`** |
| **Total vias** | `316` | `294` | **`256`** (`-38` vs `13e5869`) |
| **Signal vias / Power & stitch vias** | — | `102 / 192` | **`68 / 188`** |
| **Voronoi power polygons (`In2.Cu`)** | `15` | `13` | **`12`** |
| **Via score / Short hops (`<= 3 / 2 / 1.5 mm`)** | — | — | **`460` / `2 / 2 / 1`** |

- **90 Ω USB Differential Pairs (`F.Cu`, `JLC04161H-7628`, `w=0.22 mm, s=0.13 mm, pitch=0.35 mm`)**:
  - `USB_DP` / `USB_DM`: **`5.91 mm` / `5.87 mm`** (`skew = 0.03 mm`, `4` segs, `8` arcs)
  - `USB_CONN_DP` / `USB_CONN_DM`: **`27.12 mm` / `25.76 mm`** (`skew = 1.36 mm`, `30` segs, `36` arcs; down from `29.03 / 27.52 mm`, `skew = 1.51 mm`)
- **ADC Parallel Data Buses (`F.Cu`, 8-lane packed at `+0.12 mm`)**:
  - `ADCA_D0..D7` (8/8 packed): `11.83 – 18.47 mm`
  - `ADCB_D0..D7` (8/8 packed): `11.45 – 20.73 mm`
- **Longest 5 Signal Nets**: `BTN_MODE_N` (`92.0 mm`), `REF_MID` (`84.0 mm`), `BTN_ASK_AI_N` (`62.8 mm`), `CH2_RNG_X3` (`60.6 mm`), `CH1_RNG_DIV` (`54.9 mm`).

## Output Files & Architecture

- **Routed PCB (`125.0 × 17.6 mm`)**: [`hw/probepen_ai.kicad_pcb`](../hw/probepen_ai.kicad_pcb)
- **Routes Data (`SEGMENTS`, `ARCS`, `VIAS`, `POWER_POLYGONS`)**: [`hw/routes.py`](../hw/routes.py)
- **GPU Auto-Placer & V5 Outputs**: [`hw/tools/rroute/src/placer.rs`](../hw/tools/rroute/src/placer.rs), [`hw/tools/rroute/place_config.json`](../hw/tools/rroute/place_config.json), [`hw/out/place_v5.json`](../hw/out/place_v5.json), and [`hw/out/placement_audit_v5.json`](../hw/out/placement_audit_v5.json)
- **Live Browser Viewer**: [`hw/tools/rroute/viewer.html`](../hw/tools/rroute/viewer.html) and [`hw/tools/rroute/serve_viewer.py`](../hw/tools/rroute/serve_viewer.py)
- **Vector SVGs**: [`docs/img/board_layers.svg`](img/board_layers.svg) and [`docs/img/layer_detail.svg`](img/layer_detail.svg)
- **4× SSAA Raster PNGs**: [`docs/img/board_layers.png`](img/board_layers.png) and [`docs/img/layer_detail.png`](img/layer_detail.png)
- **Differential Pair Router**: [`hw/tools/rroute/src/diffpair.rs`](../hw/tools/rroute/src/diffpair.rs)
- **Pipeline Script**: [`hw/tools/rroute/run.sh`](../hw/tools/rroute/run.sh)
- **Design & Routing Rules**: [`docs/ROUTING_GUIDE.md`](ROUTING_GUIDE.md) (§7b)

### Key Highlights
- **GPU Parallel-Tempering Auto-Placer (`rroute --place`, V5)**:
  - **GPU PT-SA**: `256` replicas × `180,000` steps across `4` PT islands (`480 epochs × 375 steps/ep`, `53–67 ms/ep` max) over `2` router-feedback hotspot rounds, optimizing weighted MST wirelength, planar + fixed-seg crossings, own-body self-blocking orientations, `0.5 mm` congestion, `max_dist_constraints`, anchor-aware mirror symmetry, axial IC-pin alignment, inline series-resistor detour minimization, soft IC/passive edge & mounting-hole comfort, and dynamic `USB_CONN_DP/DM` diff-pair corridor repulsion.
  - **Real-Time Preview (`--live-json`) & Fail-Fast CUDA Handling**: Streams Stage 2 best-replica placement snapshots (~500 ms cadence), Stage 3 candidate routing progress, and a final completion snapshot directly to `viewer.html`; CUDA kernel/driver errors abort immediately instead of silently falling back to CPU SA.
  - **V5 Placement Audit (`hw/out/placement_audit_v5.json`)**: Automatically moved `D1` off the top edge to `(113.40, -5.70)` (`1.40 mm` top edge margin, `1.75 mm` from `H2`) with unobstructed `D1.2` GND escape, symmetrically aligned `C52A`/`C52B` to `(69.25, ±7.40)` (`0.00 mm` axial offset to `U2.46`/`U2.15`), aligned `R36A`/`R36B` at `(69.55, ±5.80)` (`0.00 mm` symmetry error, `0.29 mm` axial offset), mirrored `R28/R28B` and `R29/R29B` (`0.00 mm` symmetry error), and kept `min_ic_edge = 1.20 mm` and `min_hole = 1.96 mm`.
- **4-Trial GPU Portfolio Solver + Via/Supply Optimization & Voronoi Pour**:
  - `GpuSolverSession` evaluates 4 guide-corridor parameterizations; winner Trial 0 converged at iteration `22`, with `viaopt` reducing vias `243 -> 219` (`-24`), `supplyopt` reducing supply vias `46 -> 35` (`-11`), and `buspack` packing `8/8` `ADCA`, `8/8` `ADCB`, and `3/3` pod/QSPI lanes (`208` pre-stitch / `256` final vias after pour-island stitching).
  - `505` rubberband chains fitted `589` raw tangent arcs (`737.2 ms`), followed by `12` GPU Voronoi power polygons (`1349.4 ms`) -> `1,320` segments, `558` tangent arcs, `256` vias, and `12` power zones (`3.612 s` post-processing).
- **Zero-Error Verification**: `0 violations, 0 unconnected` across Rust GPU DRC (`492.4 ms`), `--drc-only` (`508.2 ms`), `--drc-pcb` (`498.7 ms`), `--drc-only --no-gpu` CPU parity DRC (`582.9 ms`), `kicad-cli sch erc`, and `kicad-cli pcb drc --refill-zones`; `cargo test --offline` (`20/20` passed); `pytest` (`200/200` passed across `test_models.py`, `test_rroute_drc.py`, `test_case.py`, `test_design.py`, `test_parts.py`, `test_lib.py`, `test_sch.py`, `test_jlc.py`, `test_firmware.py`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 782 pads, 110 tasks, 5 corridors from blank board in 0.621s (parse 0.427s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=5.91mm L_DM=5.87mm skew=0.03mm (4 segs, 8 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=27.12mm L_DM=25.76mm skew=1.36mm (30 segs, 36 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] trial 0 guide corridors (via=650, in2=180, seed=2): 108 nets (108 tight bboxes) in 661.8 ms
[rroute] iter 0 done: shared_occ_hits=9853, incomplete=[]
[rroute] iter 1: shared_cells=4568, dirty_nets=52, pres=1.02
[rroute] iter 5: shared_cells=479, dirty_nets=13, pres=2.75
[rroute] iter 10: shared_cells=269, dirty_nets=7, pres=9.44
[rroute] iter 15: shared_cells=273, dirty_nets=28, pres=32.45
[rroute] iter 20: shared_cells=139, dirty_nets=25, pres=111.50
[rroute] iter 21: shared_cells=24, dirty_nets=21, pres=120.00
[rroute] converged cleanly at iteration 22
[rroute-portfolio] trial 0 converged at iter 22: raw sig_vias=98, hops(<=3mm)=12, total_vias=243
[rroute-viaopt] vias 243 -> 219 (-24), short_hops(<=3mm) 12 -> 3 (p1=17, p2=3, p2b=0, p3=0) in 62433.2 ms
[rroute-buspack] packed 8 parallel lanes on F (+0.12mm) (["ADCB_D0", "ADCB_D1", "ADCB_D2", "ADCB_D3", "ADCB_D4", "ADCB_D5", "ADCB_D6", "ADCB_D7"])
[rroute-buspack] packed 8 parallel lanes on F (+0.12mm) (["ADCA_D0", "ADCA_D1", "ADCA_D2", "ADCA_D3", "ADCA_D4", "ADCA_D5", "ADCA_D6", "ADCA_D7"])
[rroute-buspack] packed 3 parallel lanes on F (+0.12mm) (["POD_CH1", "POD_CH0", "QSPI_SS_N"])
[rroute-supplyopt] supply_vias 46 -> 35 (-11), followup_sig_acc=2 in 11718.7 ms
[rroute-portfolio] polished rank #1 trial=0: sig_vias=74, hops(<=3mm)=3, total_vias=208, rolled_back=0, pour_ok=true
[rroute-portfolio] winner trial=0 of 4 -> sig_vias=74, total_vias=208, short_hops(<=3mm)=3, rolled_back=0, pour_ok=true
[rroute] solver breakdown: gpu_sync=1.432s, cpu_par=81.856s (in_batch_coll=34), cpu_planar=1.570s, cpu_ground=3.760s, cpu_tail=42.540s, bundle_pack=0.016s, top_cpu=[CH2_RNG_X3:19294ms, CH2_RNG_DIV:11645ms, CH1_RNG_DIV:6989ms, CH1_GAIN_LO:6846ms, CH1_RNG_X3:5653ms]
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 213.858s; incomplete (0): []
[tidy] round 0: 119 runs straightened
[tidy] round 1: 3 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 505 chains (gpu=true): 1409 segs, 589 tangent arcs fitted in 737.2 ms
[rroute-stitch] stitched 29 pour island vias in 361.0 ms
[rroute-polygons] grew 12 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_ANA_1,rroute_rail_+3V0_REF_1, gpu=true) in 1349.4 ms
[rroute-stitch] stitched 1 pour island vias in 966.8 ms
[rroute] post-processed -> 1320 segs, 558 tangent arcs, 256 vias, 12 Voronoi power_polys in 3.612s
[rroute] Rust GPU KiCad-parity DRC (492.4 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 320.0 ms
[rroute-render] rendered SVGs in 95.1 ms
[rroute] total elapsed: 219.439s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1320 segs, 558 arcs, 256 vias, 12 power_polys in 508.2 ms (total 732.7 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1320 segs, 558 arcs, 256 vias, 12 power_polys in 498.7 ms (total 730.5 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 222s ===
```
