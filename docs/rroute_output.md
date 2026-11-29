# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.0 MB** (`board_layers.svg`, vs 11 MB PNG) and **974 KB** (`layer_detail.svg`, vs 15 MB PNG).

### Full 4-Layer Vertical Stack & Composite

![Full 4-layer stack and composite](img/board_layers.svg)

### ADC-to-MCU Detail (`x = 56..110 mm`)

![Detail x=56..110 mm](img/layer_detail.svg)

## Output Files & Architecture

- **Routed PCB**: [`hw/probepen_ai.kicad_pcb`](../hw/probepen_ai.kicad_pcb)
- **Routes Data (`SEGMENTS`, `ARCS`, `VIAS`, `POWER_POLYGONS`)**: [`hw/routes.py`](../hw/routes.py)
- **Vector SVGs**: [`docs/img/board_layers.svg`](img/board_layers.svg) and [`docs/img/layer_detail.svg`](img/layer_detail.svg)
- **4× SSAA Raster PNGs**: [`docs/img/board_layers.png`](img/board_layers.png) and [`docs/img/layer_detail.png`](img/layer_detail.png)
- **Pipeline Script**: [`hw/tools/rroute/run.sh`](../hw/tools/rroute/run.sh)
- **Design & Routing Rules**: [`docs/ROUTING_GUIDE.md`](ROUTING_GUIDE.md) (§7b)

### Key Highlights
- **GPU-guided parallel solver**: 4-layer `JFA²` Euclidean Distance Transform + wavefront guidance (`guide_corridors_gpu`), `80×80` tile-bitmask parallel Rayon coloring, thread-local `AstarScratch` pooling, `O(1)` via checks, incremental `GroundTapSub` plane taps, centerline-inset pad anchoring, targeted deadlock history decay, and ordered sequential `AdcBus` planar river routing (20 PathFinder iterations, ~40.0s solve).
- **TopoR visibility string-tightening & circular arcs**: Pad-center normalization along elongated pads, un-frozen near-pad/via chains, multi-scale (`stride` `16 → 1`) GPU relaxation + any-angle shortest-path visibility tightening (`visibility_tighten`) and binary-searched sweeping `PCB_ARC` fillets (`311` arcs, `261.1 ms`).
- **Consolidated GPU Voronoi power ribbons**: Smooth variable-width `In2.Cu` polygons for `+5V_VBUS`, `+3V3_DIG`, `+3V3_ANA`, and `+3V0_REF` flowing around vias and jumpers (`14` Voronoi zones, `1911.7 ms`).
- **Exact DRC & Vector SVG + 4× SSAA Renderer**: Exact segment/arc (`pt_arc_dist` / `seg_arc_dist`) DRC checks across both `--drc-only` (`hw/routes.py`) and `--drc-pcb` (`hw/probepen_ai.kicad_pcb`, GPU and `--no-gpu`), native vector SVG exporter (`--render-svg` / `--detail-svg` / `--render-pcb`, `95.2 ms`), and 2×2 SSAA analytic pad/arc PNG renders (`325.2 ms`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 744 pads, 110 tasks, 4 corridors from blank board in 0.454s (parse 0.239s)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 704.3 ms
[rroute] iter 0 done: shared_occ_hits=11146, incomplete=[]
[rroute] iter 1: shared_cells=5579, dirty_nets=65, pres=1.02
[rroute] iter 5: shared_cells=801, dirty_nets=39, pres=2.75
[rroute] iter 10: shared_cells=40, dirty_nets=2, pres=9.44
[rroute] iter 15: shared_cells=85, dirty_nets=2, pres=32.45
[rroute] iter 18: shared_cells=39, dirty_nets=2, pres=68.06
[rroute] iter 19: shared_cells=27, dirty_nets=2, pres=87.11
[rroute] converged cleanly at iteration 20
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 40.043s; incomplete (0): []
[tidy] round 0: 196 runs straightened
[tidy] round 1: 3 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 402 chains (gpu=true): 1564 segs, 311 TopoR arcs fitted in 261.1 ms
[rroute-stitch] stitched 31 pour island vias in 218.7 ms
[rroute-polygons] grew 14 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_DIG_10,rroute_rail_+3V3_ANA_1,rroute_rail_+3V3_ANA_2,rroute_rail_+3V0_REF_1, gpu=true) in 1911.7 ms
[rroute-stitch] stitched 1 pour island vias in 676.2 ms
[rroute] post-processed -> 1437 segs, 311 TopoR arcs, 331 vias, 14 Voronoi power_polys in 3.185s
[rroute] Rust GPU KiCad-parity DRC (577.8 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 325.2 ms
[rroute-render] rendered SVGs in 95.2 ms
[rroute] total elapsed: 44.932s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1437 segs, 311 arcs, 331 vias, 14 power_polys in 592.6 ms (total 816.1 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1437 segs, 311 arcs, 331 vias, 14 power_polys in 594.3 ms (total 797.2 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 62s ===
[rroute-drc-pcb] checked 1437 segs, 311 arcs, 331 vias, 14 power_polys in 675.9 ms (total 693.7 ms): violations=0, unconnected=0
```
