# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted `125.0 × 17.6 mm` board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.0M** (`board_layers.svg`, vs **11M** PNG) and **1.1M** (`layer_detail.svg`, vs **15M** PNG).

### Full 4-Layer Vertical Stack & Composite

![Full 4-layer stack and composite](img/board_layers.svg)

### ADC-to-MCU Detail (`x = 56..110 mm`)

![Detail x=56..110 mm](img/layer_detail.svg)

## Output Files & Architecture

- **Routed PCB (`125.0 × 17.6 mm`)**: [`hw/probepen_ai.kicad_pcb`](../hw/probepen_ai.kicad_pcb)
- **Routes Data (`SEGMENTS`, `ARCS`, `VIAS`, `POWER_POLYGONS`)**: [`hw/routes.py`](../hw/routes.py)
- **Vector SVGs**: [`docs/img/board_layers.svg`](img/board_layers.svg) and [`docs/img/layer_detail.svg`](img/layer_detail.svg)
- **4× SSAA Raster PNGs**: [`docs/img/board_layers.png`](img/board_layers.png) and [`docs/img/layer_detail.png`](img/layer_detail.png)
- **Differential Pair Router**: [`hw/tools/rroute/src/diffpair.rs`](../hw/tools/rroute/src/diffpair.rs)
- **Pipeline Script**: [`hw/tools/rroute/run.sh`](../hw/tools/rroute/run.sh)
- **Design & Routing Rules**: [`docs/ROUTING_GUIDE.md`](ROUTING_GUIDE.md) (§7b)

### Key Highlights
- **Compacted `125.0 × 17.6 mm` Tail Placement**: Tightened the movable components and USB-C (`J1`) / 6-pin JST (`J3`) tail east of `U1` by `7.0 mm` (from `132.0 mm` to `125.0 mm`), restoring symmetric horizontal `R12`/`R13` placement (`(100.65, -0.25/1.35, 180)`) and updating `case/case.py` + `tests/test_case.py` (`183` tests passing across `test_rroute_drc.py`, `test_case.py`, `test_design.py`, `test_parts.py`, `test_lib.py`, `test_sch.py`, `test_jlc.py`).
- **CUDA Acceleration Across Solver Precompute, Pour Rasterization, Voronoi, Guide Corridors, DRC & Rendering**:
  - **Solver Precompute & A\* (`GpuSolverSession`)**: GPU computes `108` net guide corridors (`642.5 ms`) and device-resident occupancy/history tables to accelerate the Rayon A\* solver (`37.077s`, converging cleanly at iteration `30`, `pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true`).
  - **Fixed-Stub Tie & Tangent-Arc Post-Processing**: `596` chains fitted `667` tangent arcs (`574.2 ms`), consolidated `14` GPU Voronoi power zones (`1256.1 ms`) -> `1466` segments, `610` tangent arcs, `338` vias, and `14` Voronoi power polygons (`2.690s` total post-processing), with `tie_dangling_fixed_stubs` tying dangling `regulator_ck` ends cleanly to adjacent same-net routed copper/vias.
- **90 Ω USB Differential Pair (`F.Cu`-only)**: Calculated directly from the `JLCPCB JLC04161H-7628` 4-layer stackup (`w=0.22mm`, `s=0.13mm`, `pitch=0.35mm`, `er_eff=3.34`, `Z0=63.9ohm`, `Zdiff_bare=93.9ohm`, `Zdiff_sm=89.9ohm`). Both `USB_DP`/`USB_DM` (`L_DP=5.91mm`, `L_DM=5.87mm`, `skew=0.03mm`, `4 segs`, `8 arcs`) and `USB_CONN_DP`/`USB_CONN_DM` (`L_DP=29.29mm`, `L_DM=27.84mm`, `skew=1.44mm`, `32 segs`, `40 arcs`) stay planar on `F.Cu`.
- **Uniform ADC Buses & Unbroken North `+5V_VBUS`**: `[rroute-buspack]` packed all 8 parallel lanes on `F.Cu` for both `ADCA_D0..7` and `ADCB_D0..7`, while `+5V_VBUS` runs along the `In2.Cu` north corridor (`x=38.5..120.0`).
- **Zero-Error Verification**: `0 violations, 0 unconnected` across Rust GPU DRC, `--drc-only`, `--drc-pcb`, and `--drc-only --no-gpu` CPU parity DRC (`507.9 ms`), KiCad 10 CLI DRC (`0` non-`lib_footprint_issues` violations out of `145` total, `0` unconnected), `cargo test --offline` (`5/5` passed), and `pytest` (`183/183` passed).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 750 pads, 110 tasks, 5 corridors from blank board in 0.474s (parse 0.216s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=5.91mm L_DM=5.87mm skew=0.03mm (4 segs, 8 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=29.29mm L_DM=27.84mm skew=1.44mm (32 segs, 40 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 642.5 ms
[rroute] iter 0 done: shared_occ_hits=13300, incomplete=[]
[rroute] iter 1: shared_cells=6237, dirty_nets=63, pres=1.02
[rroute] iter 5: shared_cells=802, dirty_nets=19, pres=2.75
[rroute] iter 10: shared_cells=622, dirty_nets=37, pres=9.44
[rroute] iter 15: shared_cells=48, dirty_nets=20, pres=32.45
[rroute] iter 20: shared_cells=363, dirty_nets=24, pres=111.50
[rroute] iter 25: shared_cells=555, dirty_nets=29, pres=120.00
[rroute] iter 29: shared_cells=39, dirty_nets=2, pres=120.00
[rroute] converged cleanly at iteration 30
[rroute-buspack] packed 8 parallel lanes on F (["ADCA_D0", "ADCA_D1", "ADCA_D2", "ADCA_D3", "ADCA_D4", "ADCA_D5", "ADCA_D6", "ADCA_D7"])
[rroute-buspack] packed 8 parallel lanes on F (["ADCB_D0", "ADCB_D1", "ADCB_D2", "ADCB_D3", "ADCB_D4", "ADCB_D5", "ADCB_D6", "ADCB_D7"])
[rroute] solver breakdown: gpu_sync=1.217s, cpu_par=24.392s (in_batch_coll=10), cpu_planar=0.357s, cpu_ground=0.794s, cpu_tail=8.079s, bundle_pack=0.016s, top_cpu=[CH2_RNG_DIV:3884ms, CH2_RNG_X3:3639ms, CH1_GAIN_LO:2257ms, CH1_RNG_DIV:1823ms, BTN_MODE_N:1639ms]
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 37.077s; incomplete (0): []
[tidy] round 0: 167 runs straightened
[tidy] round 1: 9 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 596 chains (gpu=true): 1586 segs, 667 tangent arcs fitted in 574.2 ms
[rroute-stitch] stitched 26 pour island vias in 167.3 ms
[rroute-polygons] grew 14 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+5V_VBUS_2,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_DIG_10,rroute_rail_+3V3_ANA_1,rroute_rail_+3V0_REF_1, gpu=true) in 1256.1 ms
[rroute-stitch] stitched 1 pour island vias in 504.3 ms
[rroute] post-processed -> 1466 segs, 610 tangent arcs, 338 vias, 14 Voronoi power_polys in 2.690s
[rroute] Rust GPU KiCad-parity DRC (424.0 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 315.6 ms
[rroute-render] rendered SVGs in 93.2 ms
[rroute] total elapsed: 41.303s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1466 segs, 610 arcs, 338 vias, 14 power_polys in 438.9 ms (total 667.7 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1466 segs, 610 arcs, 338 vias, 14 power_polys in 440.2 ms (total 630.5 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 62s ===
```
