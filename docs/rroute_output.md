# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted `125.0 × 17.6 mm` board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.3M** (`board_layers.svg`, vs **11M** PNG) and **1.2M** (`layer_detail.svg`, vs **15M** PNG).

### Full 4-Layer Vertical Stack & Composite

![Full 4-layer stack and composite](img/board_layers.svg)

### ADC-to-MCU Detail (`x = 56..110 mm`)

![Detail x=56..110 mm](img/layer_detail.svg)

## Output Files & Architecture

- **Routed PCB (`125.0 × 17.6 mm`)**: [`hw/probepen_ai.kicad_pcb`](../hw/probepen_ai.kicad_pcb)
- **Routes Data (`SEGMENTS`, `ARCS`, `VIAS`, `POWER_POLYGONS`)**: [`hw/routes.py`](../hw/routes.py)
- **General Multi-Stage Auto-Placer**: [`hw/tools/rroute/src/placer.rs`](../hw/tools/rroute/src/placer.rs) and [`hw/place_tail.json`](../hw/place_tail.json)
- **Vector SVGs**: [`docs/img/board_layers.svg`](img/board_layers.svg) and [`docs/img/layer_detail.svg`](img/layer_detail.svg)
- **4× SSAA Raster PNGs**: [`docs/img/board_layers.png`](img/board_layers.png) and [`docs/img/layer_detail.png`](img/layer_detail.png)
- **Differential Pair Router**: [`hw/tools/rroute/src/diffpair.rs`](../hw/tools/rroute/src/diffpair.rs)
- **Pipeline Script**: [`hw/tools/rroute/run.sh`](../hw/tools/rroute/run.sh)
- **Design & Routing Rules**: [`docs/ROUTING_GUIDE.md`](ROUTING_GUIDE.md) (§7b)

### Key Highlights
- **General Multi-Stage Auto-Placer (`rroute --place`, `src/placer.rs`)**:
  - **Stage 1**: Pin-accurate force-directed seeding + greedy 4-way rotation under exact rotated `F.CrtYd`/`B.CrtYd` courtyard legality, outline edge clearance, keepouts, holes/slots, and pre-routed `F.Cu` diff-pair tracks.
  - **Stage 2**: 32 parallel Rayon simulated annealing chains (`45,000` steps each) optimizing weighted pin-to-pin Prim MST wirelength, exact planar + `F.Cu`-obstacle crossings, own-body self-blocking orientations (`orient`), `0.5 mm` channel congestion, and `max_dist_constraints`, followed by coordinate-descent polish.
  - **Stage 3**: Full router-in-the-loop GPU route + DRC ranking of the top diverse legal candidates (`hw/place_tail.json`).
  - **Right-Tail Optimization (`125.0 × 17.6 mm` unchanged)**: Reduced tail MST wirelength `351.61 mm -> 294.79 mm`, crossings `45 -> 21`, self-blocking orientations `3 -> 1`, total board vias `334 -> 316` (`-18`), and tail vias (`x >= 96.0 mm`) `75 -> 61` (with tail **signal vias `34 -> 23`, `-32%`**) while leaving `U1`, `regulator_ck`, `J1`, `J3`, `H2`, `D1`, `C17`, `R21`, `D6`, `R23`, `R12`, `R13`, and everything west of `U1` untouched.
- **CUDA Acceleration Across Solver Precompute, Pour Rasterization, Voronoi, Guide Corridors, DRC & Rendering**:
  - **Solver Precompute & A\* (`GpuSolverSession`)**: GPU computes `108` net guide corridors (`681.9 ms`) and device-resident occupancy/history tables to accelerate the Rayon A\* solver (`26.724s`, converging cleanly at iteration `23`, `pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true`).
  - **Fixed-Stub Tie, Roundrect Parity & Tangent-Arc Post-Processing**: Updated `build_pad_poly` (`kicad_pcb.rs`) to 8-step rounded corners and `ClearEnv::hard_clearance` (`tidy.rs`) to `0.104 mm` for sub-micron KiCad arc-to-pad parity; `567` chains fitted `611` tangent arcs (`576.6 ms`), consolidated `15` GPU Voronoi power zones (`1189.5 ms`) -> `1392` segments, `571` tangent arcs, `316` vias, and `15` Voronoi power polygons (`2.550s` total post-processing).
- **90 Ω USB Differential Pair (`F.Cu`-only)**: Calculated from the `JLCPCB JLC04161H-7628` 4-layer stackup (`w=0.22mm`, `s=0.13mm`, `pitch=0.35mm`, `er_eff=3.34`, `Z0=63.9ohm`, `Zdiff_bare=93.9ohm`, `Zdiff_sm=89.9ohm`). Both `USB_DP`/`USB_DM` (`L_DP=5.91mm`, `L_DM=5.87mm`, `skew=0.03mm`, `4 segs`, `8 arcs`) and `USB_CONN_DP`/`USB_CONN_DM` (`L_DP=29.03mm`, `L_DM=27.52mm`, `skew=1.51mm`, `32 segs`, `38 arcs`) stay planar on `F.Cu`.
- **Zero-Error Verification**: `0 violations, 0 unconnected` across Rust GPU DRC (`437.6 ms`), `--drc-only` (`438.9 ms`), `--drc-pcb` (`446.1 ms`), and `--drc-only --no-gpu` CPU parity DRC (`511.8 ms`); `kicad-cli pcb drc --refill-zones --severity-all` (`0` non-`lib_footprint_issues` violations out of `145` total, `0` unconnected); `cargo test --offline` (`7/7` passed); `pytest` (`183/183` passed across `test_rroute_drc.py`, `test_case.py`, `test_design.py`, `test_parts.py`, `test_lib.py`, `test_sch.py`, `test_jlc.py`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 782 pads, 110 tasks, 5 corridors from blank board in 0.512s (parse 0.212s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=5.91mm L_DM=5.87mm skew=0.03mm (4 segs, 8 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=29.03mm L_DM=27.52mm skew=1.51mm (32 segs, 38 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 681.9 ms
[rroute] iter 0 done: shared_occ_hits=13354, incomplete=[]
[rroute] iter 1: shared_cells=6252, dirty_nets=64, pres=1.02
[rroute] iter 5: shared_cells=371, dirty_nets=32, pres=2.75
[rroute] iter 10: shared_cells=160, dirty_nets=7, pres=9.44
[rroute] iter 15: shared_cells=80, dirty_nets=4, pres=32.45
[rroute] iter 20: shared_cells=161, dirty_nets=25, pres=111.50
[rroute] converged cleanly at iteration 23
[rroute-buspack] rolled back 8 lanes on F (["ADCA_D0", "ADCA_D1"])
[rroute-buspack] packed 8 parallel lanes on F (["ADCB_D0", "ADCB_D1", "ADCB_D2", "ADCB_D3", "ADCB_D4", "ADCB_D5", "ADCB_D6", "ADCB_D7"])
[rroute] solver breakdown: gpu_sync=0.770s, cpu_par=15.399s (in_batch_coll=2), cpu_planar=0.122s, cpu_ground=0.876s, cpu_tail=6.785s, bundle_pack=0.019s, top_cpu=[CH1_GAIN_LO:2579ms, CH1_RNG_X3:2493ms, CH2_RNG_DIV:1930ms, CH2_OFS_PWM:1462ms, CH2_RNG_X3:1432ms]
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 26.724s; incomplete (0): []
[tidy] round 0: 129 runs straightened
[tidy] round 1: 9 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 567 chains (gpu=true): 1501 segs, 611 tangent arcs fitted in 576.6 ms
[rroute-stitch] stitched 24 pour island vias in 163.6 ms
[rroute-polygons] grew 15 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+5V_VBUS_2,rroute_rail_+5V_VBUS_3,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_DIG_10,rroute_rail_+3V3_ANA_1,rroute_rail_+3V0_REF_1, gpu=true) in 1189.5 ms
[rroute-stitch] stitched 2 pour island vias in 417.9 ms
[rroute] post-processed -> 1392 segs, 571 tangent arcs, 316 vias, 15 Voronoi power_polys in 2.550s
[rroute] Rust GPU KiCad-parity DRC (437.6 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 308.1 ms
[rroute-render] rendered SVGs in 99.4 ms
[rroute] total elapsed: 30.855s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1392 segs, 571 arcs, 316 vias, 15 power_polys in 438.9 ms (total 666.5 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1392 segs, 571 arcs, 316 vias, 15 power_polys in 446.1 ms (total 654.8 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 53s ===
```
