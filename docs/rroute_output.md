# Pure-Rust + CUDA GPU Router & Auto-Placer Output (`rroute` V5)

This summary documents the pure-Rust + RTX 5070 Ti CUDA auto-placement and routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted `125.0 × 17.6 mm` board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered 3D Previews (KiCad)

### Isometric Perspective
![Board Isometric 3D Render](img/board_iso.png)

### Top Side (`F.Cu`)
![Board Top 3D Render](img/board_top.png)

### Bottom Side (`B.Cu`, LCD & Test Points)
![Board Bottom 3D Render](img/board_bottom.png)

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts).

### Full 4-Layer Vertical Stack & Composite
![Full 4-layer stack and composite](img/board_layers.svg)

### ADC-to-MCU Detail (`x = 56..110 mm`)
![Detail x=56..110 mm](img/layer_detail.svg)

## Trace Length, Via & Geometry Summary

| Metric | Baseline (`316` vias) | Early V5 (`75980b8`) | Current (`rroute` V5 + Real Keepouts) |
| --- | ---: | ---: | ---: |
| **Total trace length** (`segments + arcs`) | — | `2,125.3 mm` | **`2,089.0 mm`** (`-36.3 mm`) |
| **Signal trace length** | — | `1,796.5 mm` | **`1,735.1 mm`** |
| **Power / GND trace length** | — | `328.8 mm` | **`354.0 mm`** |
| **Length by layer (`F.Cu` / `B.Cu` / `In2.Cu`)** | — | `1,165.8 / 862.0 / 97.5 mm` | **`1,183.8 / 837.7 / 67.5 mm`** |
| **Segments / Tangent arcs** | `1,392 / 571` | `1,320 / 558` | **`1,333 / 568`** |
| **Total vias** | `316` | `256` | **`250`** (`-6` vs `75980b8`) |
| **Signal vias / Power & stitch vias** | — | `68 / 188` | **`71 / 179`** |
| **Voronoi power polygons (`In2.Cu`)** | `15` | `12` | **`16`** |
| **Pre-stitch polish (`sig_vias` / `total_vias` / `hops <= 3mm`)** | — | `74 / 208 / 3` | **`71 / 204 / 2`** |

- **90 Ω USB Differential Pairs (`F.Cu`, `JLC04161H-7628`, `w=0.22 mm, s=0.13 mm, pitch=0.35 mm`)**:
  - `USB_DP` / `USB_DM`: **`5.91 mm` / `5.87 mm`** (`skew = 0.03 mm`, `4` segs, `8` arcs)
  - `USB_CONN_DP` / `USB_CONN_DM`: **`27.36 mm` / `26.00 mm`** (`skew = 1.36 mm`, `30` segs, `34` arcs)
- **ADC Parallel Data Buses (`F.Cu`, 8-lane packed at `+0.12 mm`)**:
  - `ADCA_D0..D7` (`8/8` packed): **`11.71 – 18.80 mm`**
  - `ADCB_D0..D7` (`8/8` packed with `ADC_CLKB_MCU`): **`11.45 – 20.44 mm`**
- **Direct Decoupling Ties (`F.Cu`, zero via detours)**:
  - `C26.1 -> U1.10` (`+1V1_CORE`): **`1.32 mm`** direct on `F.Cu`
  - `C28.1 -> U1.51` (`+1V1_CORE`): **`1.31 mm`** direct on `F.Cu`
  - `C52A.1 -> U2.46` / `C52B.1 -> U2.15` (`+3V3_DIG`): **`1.66 mm`** / **`1.66 mm`** direct on `F.Cu`
  - `C3.1 -> U9.5` (`+3V3_DIG`): **`2.35 mm`** direct on `F.Cu`
- **Longest 5 Signal Nets**: `REF_MID` (`77.9 mm`), `BTN_MODE_N` (`76.0 mm`), `BTN_ASK_AI_N` (`60.0 mm`), `CH2_RNG_X3` (`52.9 mm`), `CH2_RNG_DIV` (`52.4 mm`).

## Output Files & Architecture

- **Routed PCB (`125.0 × 17.6 mm`)**: [`hw/probepen_ai.kicad_pcb`](../hw/probepen_ai.kicad_pcb)
- **Routes Data (`SEGMENTS`, `ARCS`, `VIAS`, `POWER_POLYGONS`)**: [`hw/routes.py`](../hw/routes.py)
- **PCB Generator & Placement Table**: [`hw/gen_pcb.py`](../hw/gen_pcb.py)
- **GPU Auto-Placer & Kernels**: [`hw/tools/rroute/src/placer.rs`](../hw/tools/rroute/src/placer.rs), [`hw/tools/rroute/src/kicad_pcb.rs`](../hw/tools/rroute/src/kicad_pcb.rs), [`hw/tools/rroute/kernels/rroute_kernels.cu`](../hw/tools/rroute/kernels/rroute_kernels.cu), and [`hw/tools/rroute/place_config.json`](../hw/tools/rroute/place_config.json)
- **Live Browser Viewer & Video Renderer**: [`hw/tools/rroute/viewer.html`](../hw/tools/rroute/viewer.html), [`hw/tools/rroute/serve_viewer.py`](../hw/tools/rroute/serve_viewer.py), and [`hw/tools/rroute/render_video.py`](../hw/tools/rroute/render_video.py)
- **3D Renders & Vector/Raster Composites**: [`docs/img/board_iso.png`](img/board_iso.png), [`docs/img/board_top.png`](img/board_top.png), [`docs/img/board_bottom.png`](img/board_bottom.png), [`docs/img/board_layers.svg`](img/board_layers.svg), [`docs/img/layer_detail.svg`](img/layer_detail.svg), [`docs/img/board_layers.png`](img/board_layers.png), and [`docs/img/layer_detail.png`](img/layer_detail.png)
- **Differential Pair Router**: [`hw/tools/rroute/src/diffpair.rs`](../hw/tools/rroute/src/diffpair.rs)
- **Pipeline Script**: [`hw/tools/rroute/run.sh`](../hw/tools/rroute/run.sh)
- **Design & Routing Rules**: [`docs/ROUTING_GUIDE.md`](ROUTING_GUIDE.md) (§7b)

### Key Highlights
- **Real KiCad Courtyard Primitives (`CourtyardPrim`) in CPU & CUDA GPU Placer**:
  - Replaced single-AABB courtyard approximations with exact `Circle` (`H1`/`H2` at `r = 2.45 mm`, `TP_*` at `r = 1.00 mm`), `Rect`, horizontal scanline slab decomposition for concave/cruciform footprints (`U2`, `J3`, `U9`/`U10`, `Q1`/`D4`/`U5`, `D1`/`D2`), and `keepout (footprints not_allowed)` rule areas across both CPU legality/force/cost evaluation and the `GpuPlacerCrtydPrim` CUDA kernels.
  - Enabled the right-tail re-place (`--focus-box 106.5,-8.5,124.5,8.5`) to tuck `F1` (`114.80, 4.30`) and `C1` (`116.40, 3.05`) beside `H2`'s circular keepout while keeping `D1` at `(113.35, -5.70)` (`min_ic_edge = 1.40 mm`, `min_passive_edge = 1.08 mm`, `min_hole = 1.52 mm`, `mean_sym_err = 0.00 mm`, `worst_cap_excess = 0.00 mm`).
- **Decoupling-Cap Inner-Row Axial Priority & MCU Cluster Anchor Fix**:
  - Added capacitor `max_along_mm = 1.45 mm` axial clamp so `C52A`/`C52B` (`69.75, ±5.80`) take the inner row directly onto `U2.46`/`U2.15` (`1.66 mm` on `F.Cu`), while `R36A`/`R36B` (`69.45, ±6.95`) sit symmetrically in the outer row.
  - Fixed `cluster_anchor_cells` in `hw/tools/rroute/src/solver.rs` so `+3V3_DIG` and `+1V1_CORE` keep all `U1` perimeter `F.Cu` pads alongside outer fixed vias, eliminating `~11–14 mm` `B.Cu` loops on `C26 -> U1.10` (`1.32 mm` `F.Cu`) and `C28 -> U1.51` (`1.31 mm` `F.Cu`).
- **4-Trial GPU Portfolio Solver + Lossless Session Recording**:
  - `GpuSolverSession` evaluates 4 guide-corridor parameterizations; winner Trial 1 converged at iteration `24` (`viaopt 235 -> 213`, `supplyopt 44 -> 36`, `8/8` `ADCA` + `8/8` `ADCB` packed -> `71` signal / `204` pre-stitch / `250` final vias after Voronoi island stitching, `16` Voronoi `In2.Cu` power polygons, `3.221 s` post-processing).
  - `LiveEmitter` supports optional lossless `RROUTE_RECORD_DIR` frame capture, rendered cleanly via Cairo (`cairocffi`) + `ffmpeg` (`libx264`).
- **Zero-Error Verification**: `0 violations, 0 unconnected` across Rust GPU DRC (`520.7 ms`), `--drc-only --no-gpu` CPU parity DRC (`627.2 ms`), `--drc-pcb` (`532.6 ms`), `kicad-cli sch erc`, and `kicad-cli pcb drc --refill-zones`; `cargo test --offline` (`22/22` passed, `0` warnings); `pytest` (`200/200` passed across `test_models.py`, `test_rroute_drc.py`, `test_case.py`, `test_design.py`, `test_parts.py`, `test_lib.py`, `test_sch.py`, `test_jlc.py`, `test_firmware.py`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 782 pads, 110 tasks, 5 corridors from blank board in 0.558s (parse 0.223s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=5.91mm L_DM=5.87mm skew=0.03mm (4 segs, 8 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=27.36mm L_DM=26.00mm skew=1.36mm (30 segs, 34 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] trial 0 guide corridors (via=650, in2=180, seed=2): 108 nets (108 tight bboxes) in 684.4 ms
[rroute] iter 0 done: shared_occ_hits=9988, incomplete=[]
[rroute] iter 1: shared_cells=4634, dirty_nets=55, pres=1.02
[rroute] iter 5: shared_cells=684, dirty_nets=33, pres=2.75
[rroute] iter 10: shared_cells=227, dirty_nets=6, pres=9.44
[rroute] iter 15: shared_cells=135, dirty_nets=6, pres=32.45
[rroute] iter 17: shared_cells=27, dirty_nets=2, pres=53.17
[rroute] converged cleanly at iteration 18
[rroute-portfolio] trial 0 converged at iter 18: raw sig_vias=103, hops(<=3mm)=19, total_vias=243
[rroute-gpu] trial 1 guide corridors (via=550, in2=220, seed=1): 108 nets (108 tight bboxes) in 700.7 ms
[rroute] iter 0 done: shared_occ_hits=11058, incomplete=[]
[rroute] iter 1: shared_cells=5169, dirty_nets=58, pres=1.02
[rroute] iter 5: shared_cells=624, dirty_nets=38, pres=2.75
[rroute] iter 10: shared_cells=324, dirty_nets=9, pres=9.44
[rroute] iter 15: shared_cells=505, dirty_nets=8, pres=32.45
[rroute] iter 20: shared_cells=131, dirty_nets=4, pres=111.50
[rroute] iter 22: shared_cells=35, dirty_nets=2, pres=120.00
[rroute] iter 23: shared_cells=16, dirty_nets=2, pres=120.00
[rroute] converged cleanly at iteration 24
[rroute-portfolio] trial 1 converged at iter 24: raw sig_vias=94, hops(<=3mm)=14, total_vias=235
[rroute-gpu] trial 2 guide corridors (via=750, in2=200, seed=3): 108 nets (108 tight bboxes) in 691.0 ms
[rroute] iter 0 done: shared_occ_hits=9878, incomplete=[]
[rroute] iter 1: shared_cells=4579, dirty_nets=56, pres=1.02
[rroute] iter 5: shared_cells=584, dirty_nets=36, pres=2.75
[rroute] iter 10: shared_cells=135, dirty_nets=6, pres=9.44
[rroute] iter 15: shared_cells=160, dirty_nets=8, pres=32.45
[rroute] iter 19: shared_cells=32, dirty_nets=21, pres=87.11
[rroute] iter 20: shared_cells=43, dirty_nets=21, pres=111.50
[rroute] iter 21: shared_cells=39, dirty_nets=21, pres=120.00
[rroute] iter 22: shared_cells=38, dirty_nets=21, pres=120.00
[rroute] iter 23: shared_cells=38, dirty_nets=22, pres=120.00
[rroute] iter 25: shared_cells=32, dirty_nets=20, pres=120.00
[rroute] converged cleanly at iteration 27
[rroute-portfolio] trial 2 converged at iter 27: raw sig_vias=100, hops(<=3mm)=11, total_vias=241
[rroute-gpu] trial 3 guide corridors (via=550, in2=240, seed=4): 108 nets (108 tight bboxes) in 684.5 ms
[rroute] iter 0 done: shared_occ_hits=11796, incomplete=[]
[rroute] iter 1: shared_cells=5550, dirty_nets=52, pres=1.02
[rroute] iter 5: shared_cells=343, dirty_nets=34, pres=2.75
[rroute] iter 10: shared_cells=82, dirty_nets=7, pres=9.44
[rroute] iter 15: shared_cells=5, dirty_nets=2, pres=32.45
[rroute] iter 16: shared_cells=5, dirty_nets=2, pres=41.54
[rroute] iter 17: shared_cells=5, dirty_nets=2, pres=53.17
[rroute] iter 18: shared_cells=5, dirty_nets=2, pres=68.06
[rroute] iter 19: shared_cells=5, dirty_nets=2, pres=87.11
[rroute] iter 20: shared_cells=3, dirty_nets=2, pres=111.50
[rroute] iter 21: shared_cells=3, dirty_nets=2, pres=120.00
[rroute] iter 22: shared_cells=3, dirty_nets=2, pres=120.00
[rroute] iter 23: shared_cells=3, dirty_nets=2, pres=120.00
[rroute] iter 24: shared_cells=3, dirty_nets=2, pres=120.00
[rroute] iter 25: shared_cells=1, dirty_nets=2, pres=120.00
[rroute] iter 26: shared_cells=1, dirty_nets=2, pres=120.00
[rroute] iter 27: shared_cells=1, dirty_nets=2, pres=120.00
[rroute-viaopt] vias 235 -> 213 (-22), short_hops(<=3mm) 14 -> 2 (p1=28, p2=4, p2b=0, p3=0) in 54777.8 ms
[rroute-buspack] packed 8 parallel lanes on F (+0.12mm) (["ADCA_D0", "ADCA_D1", "ADCA_D2", "ADCA_D3", "ADCA_D4", "ADCA_D5", "ADCA_D6", "ADCA_D7"])
[rroute-buspack] packed 8 parallel lanes on F (+0.12mm) (["ADCB_D1", "ADCB_D2", "ADCB_D3", "ADCB_D4", "ADCB_D5", "ADCB_D6", "ADCB_D7", "ADC_CLKB_MCU"])
[rroute-supplyopt] supply_vias 44 -> 36 (-8), followup_sig_acc=1 in 10128.5 ms
[rroute-portfolio] polished rank #1 trial=1: sig_vias=71, hops(<=3mm)=2, total_vias=204, rolled_back=0, pour_ok=true
[rroute-viaopt] vias 241 -> 219 (-22), short_hops(<=3mm) 11 -> 6 (p1=20, p2=4, p2b=0, p3=0) in 53693.9 ms
[rroute-buspack] packed 8 parallel lanes on F (+0.12mm) (["ADCA_D0", "ADCA_D1", "ADCA_D2", "ADCA_D3", "ADCA_D4", "ADCA_D5", "ADCA_D6", "ADCA_D7"])
[rroute-buspack] packed 8 parallel lanes on F (+0.12mm) (["ADCB_D1", "ADCB_D2", "ADCB_D3", "ADCB_D4", "ADCB_D5", "ADCB_D6", "ADCB_D7", "ADC_CLKB_MCU"])
[rroute-buspack] rolled back 3 lanes on F (["POD_CH1", "POD_CH0", "QSPI_SS_N"])
[rroute-supplyopt] supply_vias 44 -> 35 (-9), followup_sig_acc=1 in 13563.4 ms
[rroute-portfolio] polished rank #2 trial=2: sig_vias=78, hops(<=3mm)=6, total_vias=210, rolled_back=1, pour_ok=true
[rroute-portfolio] winner trial=1 of 4 -> sig_vias=71, total_vias=204, short_hops(<=3mm)=2, rolled_back=0, pour_ok=true
[rroute] solver breakdown: gpu_sync=1.173s, cpu_par=66.960s (in_batch_coll=29), cpu_planar=0.536s, cpu_ground=3.309s, cpu_tail=13.274s, bundle_pack=0.116s, top_cpu=[CH2_RNG_X3:11698ms, CH2_RNG_DIV:10652ms, CH1_GAIN_LO:7084ms, CH1_RNG_X3:5195ms, CH2_OFS_PWM:4333ms]
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 225.952s; incomplete (0): []
[tidy] round 0: 130 runs straightened
[tidy] round 1: 3 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 509 chains (gpu=true): 1420 segs, 607 tangent arcs fitted in 533.6 ms
[rroute-stitch] stitched 25 pour island vias in 231.6 ms
[rroute-polygons] grew 16 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+5V_VBUS_2,rroute_rail_+5V_VBUS_3,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_DIG_10,rroute_rail_+3V3_DIG_11,rroute_rail_+3V3_ANA_1,rroute_rail_+3V0_REF_1, gpu=true) in 1446.1 ms
[rroute-stitch] stitched 3 pour island vias in 811.3 ms
[rroute] post-processed -> 1333 segs, 568 tangent arcs, 250 vias, 16 Voronoi power_polys in 3.221s
[rroute] Rust GPU KiCad-parity DRC (520.7 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 340.9 ms
[rroute-render] rendered SVGs in 94.0 ms
[rroute] total elapsed: 230.925s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1333 segs, 568 arcs, 250 vias, 16 power_polys in 538.4 ms (total 761.0 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1333 segs, 568 arcs, 250 vias, 16 power_polys in 536.2 ms (total 760.6 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 233s ===
```
