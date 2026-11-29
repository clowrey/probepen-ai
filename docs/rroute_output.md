# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.0 MB** (`board_layers.svg`, vs 11 MB PNG) and **932 KB** (`layer_detail.svg`, vs 15 MB PNG).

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
- **GPU-guided parallel solver**: 4-layer `JFA²` Euclidean Distance Transform + wavefront guidance (`guide_corridors_gpu`), `80×80` tile-bitmask parallel Rayon coloring, thread-local `AstarScratch` pooling, `O(1)` via checks, incremental `GroundTapSub` plane taps, and ordered sequential `AdcBus` planar river routing (12 PathFinder iterations, ~34.4s solve).
- **TopoR visibility string-tightening & circular arcs**: Multi-scale (`stride` `16 → 1`) GPU relaxation + any-angle shortest-path visibility tightening (`visibility_tighten`) and binary-searched sweeping `PCB_ARC` fillets (`220` arcs, `210.8 ms`).
- **Consolidated GPU Voronoi power ribbons**: Smooth variable-width `In2.Cu` polygons for `+5V_VBUS`, `+3V3_DIG`, `+3V3_ANA`, and `+3V0_REF` flowing around vias and jumpers (`13` Voronoi zones, `1708.7 ms`).
- **Exact DRC & Vector SVG + 4× SSAA Renderer**: Exact segment/arc (`pt_arc_dist` / `seg_arc_dist`) DRC checks across both `--drc-only` (`hw/routes.py`) and `--drc-pcb` (`hw/probepen_ai.kicad_pcb`, GPU and `--no-gpu`), native vector SVG exporter (`--render-svg` / `--detail-svg` / `--render-pcb`, ~93 ms), and 2×2 SSAA analytic pad/arc PNG renders (`317.6 ms`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 744 pads, 110 tasks, 4 corridors from blank board in 0.457s (parse 0.219s)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 681.1 ms
[rroute] iter 0 done: shared_occ_hits=11740, incomplete=[]
[rroute] iter 1: shared_cells=5876, dirty_nets=69, pres=1.02
[rroute] iter 5: shared_cells=317, dirty_nets=15, pres=2.75
[rroute] iter 10: shared_cells=299, dirty_nets=25, pres=9.44
[rroute] converged cleanly at iteration 12
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 34.419s; incomplete (0): []
[tidy] round 0: 99 runs straightened
[tidy] round 1: 12 runs straightened
[tidy] round 2: 1 runs straightened
[tidy] round 3: 2 runs straightened
[rroute-stitch] stitched 30 pour island vias in 287.0 ms
[rroute-rubberband] 403 chains (gpu=true): 1299 segs, 220 TopoR arcs fitted in 210.8 ms
[rroute-stitch] stitched 7 pour island vias in 203.1 ms
[rroute-polygons] grew 13 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_ANA_1,rroute_rail_+3V3_ANA_2,rroute_rail_+3V0_REF_1, gpu=true) in 1708.7 ms
[rroute] post-processed -> 1172 segs, 220 TopoR arcs, 339 vias, 13 Voronoi power_polys in 2.513s
[rroute] Rust GPU KiCad-parity DRC (509.5 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 317.6 ms
[rroute] total elapsed: 38.446s
[rroute-drc] checked 1172 segs, 220 arcs, 339 vias, 13 power_polys in 522.4 ms (total 751.6 ms): violations=0, unconnected=0
[rroute-drc-pcb] checked 1172 segs, 220 arcs, 339 vias, 13 power_polys in 526.8 ms (total 729.3 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 40s ===
[rroute-drc-pcb] checked 1172 segs, 220 arcs, 339 vias, 13 power_polys in 585.7 ms (total 602.2 ms): violations=0, unconnected=0
```
