# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.1 MB** (`board_layers.svg`, vs 11 MB PNG) and **1.1 MB** (`layer_detail.svg`, vs 15 MB PNG).

### Full 4-Layer Vertical Stack & Composite

![Full 4-layer stack and composite](img/board_layers.svg)

### ADC-to-MCU Detail (`x = 56..110 mm`)

![Detail x=56..110 mm](img/layer_detail.svg)

## Output Files & Architecture

- **Routed PCB**: [`hw/probepen_ai.kicad_pcb`](../hw/probepen_ai.kicad_pcb)
- **Routes Data (`SEGMENTS`, `ARCS`, `VIAS`, `POWER_POLYGONS`)**: [`hw/routes.py`](../hw/routes.py)
- **Vector SVGs**: [`docs/img/board_layers.svg`](img/board_layers.svg) and [`docs/img/layer_detail.svg`](img/layer_detail.svg)
- **4× SSAA Raster PNGs**: [`docs/img/board_layers.png`](img/board_layers.png) and [`docs/img/layer_detail.png`](img/layer_detail.png)
- **Differential Pair Router**: [`hw/tools/rroute/src/diffpair.rs`](../hw/tools/rroute/src/diffpair.rs)
- **Pipeline Script**: [`hw/tools/rroute/run.sh`](../hw/tools/rroute/run.sh)
- **Design & Routing Rules**: [`docs/ROUTING_GUIDE.md`](ROUTING_GUIDE.md) (§7b)

### Key Highlights
- **CUDA Acceleration Across Solver Precompute, Pour Rasterization, Voronoi, Guide Corridors, DRC & Rendering**:
  - **Solver Precompute (`GpuSolverSession`)**: GPU computes 1-byte packed `StaticFastTables` (`track`, `rail`, `via`) for O(1) static clearance checks and maintains device-resident occupancy/history to compute compact `track_nz` bitmasks and exact 4-layer `via_cong` (`HostCongestion`) alongside `108` GPU guide corridors (`691.8 ms`), accelerating the cache-packed `NodeState` Rayon A* solver (`35.599s`, iteration 17 clean convergence).
  - **GPU Pour Rasterization (`pour.rs`)**: CUDA capsule/pad obstacle rasterization and high-clearance merge (`pour_merge_hi_edt`, `pour_raster_capsules`, `pour_raster_pads`) accelerate large copper pour fills while keeping exact CPU/GPU DRC parity (`B_+3V3_DIG_components=1`, `F_+1V1_CORE_components=1`, `ok=true`).
- **Expanded Tangent-Arc & Spline Coverage (`592` total arcs vs `510` baseline)**: Lowered bend fillet threshold (`>= 2.5 deg`, `min_leg >= 0.05 mm`), scaled shallow turns up to `5.5 mm`, wired fillet-only clearance checking (`ClearEnv::seg_clear_fillet`) and `In2SupplyRail` arcs on `In2.Cu` (`rubberband.rs`, `tidy.rs`), and pruned redundant enclosed rail arcs inside merged power zones (`polygons.rs`).
- **90 Ω USB Differential Pair (`F.Cu`-only)**: Calculated directly from the `JLCPCB JLC04161H-7628` 4-layer stackup (`w = 0.22 mm`, `s = 0.13 mm`, `pitch = 0.35 mm`, `Z0 = 63.9 Ω`, `Zdiff_sm = 89.9 Ω`). Both `USB_DP`/`USB_DM` (`L_DP=6.03mm`, `L_DM=6.01mm`, `skew=0.03mm`, `4 segs`, `8 arcs`) and `USB_CONN_DP`/`USB_CONN_DM` (`L_DP=34.47mm`, `L_DM=32.42mm`, `skew=2.04mm`, `26 segs`, `32 arcs`) stay planar on `F.Cu` (`0` vias).
- **Compact `In2 +3V3_DIG` + Unbroken North-Edge `+5V_VBUS` + Uniform ADC Buses**: `+5V_VBUS` routes unbroken along `In2.Cu`'s north edge with zero mid-run jumpers; `pack_parallel_bundles` (with stamp-before-conflict check) packs all 8 lanes of `ADCA_D0..7` and `ADCB_D0..7` on `F.Cu` with `0` vias and `0.250 mm` parallel spacing on `ADCA_D1..7` and `ADCB_D3..7`.
- **Consolidated GPU Voronoi Power Ribbons & Exact DRC**: `13` GPU Voronoi power zones (`1793.2 ms`), exact CPU/GPU segment+arc+zone DRC (`0 violations, 0 unconnected` across `--drc-only`, `--drc-pcb`, and `--no-gpu`), KiCad 10 CLI DRC (`0` non-`lib_footprint_issues` violations, `0` unconnected), `cargo test --offline` (`5/5` passed), and `pytest` (`179/179` passed).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 750 pads, 110 tasks, 5 corridors from blank board in 0.492s (parse 0.602s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=6.03mm L_DM=6.01mm skew=0.03mm (4 segs, 8 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=34.47mm L_DM=32.42mm skew=2.04mm (26 segs, 32 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 691.8 ms
[rroute] iter 0 done: shared_occ_hits=14169, incomplete=[]
[rroute] iter 1: shared_cells=6529, dirty_nets=61, pres=1.02
[rroute] iter 5: shared_cells=1545, dirty_nets=39, pres=2.75
[rroute] iter 10: shared_cells=40, dirty_nets=3, pres=9.44
[rroute] iter 15: shared_cells=123, dirty_nets=4, pres=32.45
[rroute] converged cleanly at iteration 17
[rroute-buspack] packed 8 parallel lanes on F (["ADCA_D0", "ADCA_D1", "ADCA_D2", "ADCA_D3", "ADCA_D4", "ADCA_D5", "ADCA_D6", "ADCA_D7"])
[rroute-buspack] packed 8 parallel lanes on F (["ADCB_D0", "ADCB_D1", "ADCB_D2", "ADCB_D3", "ADCB_D4", "ADCB_D5", "ADCB_D6", "ADCB_D7"])
[rroute] solver breakdown: gpu_sync=0.965s, cpu_par=27.793s (in_batch_coll=13), cpu_planar=0.124s, cpu_ground=1.072s, cpu_tail=2.083s, bundle_pack=0.015s, top_cpu=[CH2_RNG_X3:6740ms, CH2_RNG_DIV:3176ms, CH1_GAIN_LO:2684ms, CH1_RNG_X3:2224ms, CH1_RNG_DIV:1907ms]
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 35.599s; incomplete (0): []
[tidy] round 0: 154 runs straightened
[tidy] round 1: 11 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 599 chains (gpu=true): 1552 segs, 643 tangent arcs fitted in 665.3 ms
[rroute-stitch] stitched 31 pour island vias in 158.0 ms
[rroute-polygons] grew 13 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_DIG_10,rroute_rail_+3V3_ANA_1,rroute_rail_+3V0_REF_1, gpu=true) in 1793.2 ms
[rroute-stitch] stitched 1 pour island vias in 594.1 ms
[rroute] post-processed -> 1436 segs, 592 tangent arcs, 338 vias, 13 Voronoi power_polys in 3.374s
[rroute] Rust GPU KiCad-parity DRC (587.7 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 360.1 ms
[rroute-render] rendered SVGs in 98.3 ms
[rroute] total elapsed: 41.127s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1436 segs, 592 arcs, 338 vias, 13 power_polys in 606.1 ms (total 811.0 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1436 segs, 592 arcs, 338 vias, 13 power_polys in 602.3 ms (total 803.5 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 61s ===
```
