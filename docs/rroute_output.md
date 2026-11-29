# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.0 MB** (`board_layers.svg`, vs 11 MB PNG) and **976 KB** (`layer_detail.svg`, vs 15 MB PNG).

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
- **90 Ω USB Differential Pair (`F.Cu`-only)**: Calculated directly from the `JLCPCB JLC04161H-7628` 4-layer stackup (`h = 0.2104 mm`, `ε_r = 4.6`, `t = 0.035 mm`) via Hammerstad-Jensen + IPC-2141 + solder-mask offset (`w = 0.22 mm`, `s = 0.13 mm`, `pitch = 0.35 mm`, `Z0 = 63.9 Ω`, `Zdiff = 89.9 Ω`). Both `USB_DP`/`USB_DM` (`U1 -> R12/R13`: `6.05 mm / 6.10 mm`, skew `0.06 mm`, `12` segs, `10` arcs) and `USB_CONN_DP`/`USB_CONN_DM` (`R12/R13 -> D1 -> J1`: `34.48 mm / 32.45 mm`, skew `2.03 mm`, `30` segs, `30` arcs) stay planar on `F.Cu` (`0` vias) with G¹ bi-arc pad entries/exits, concentric tangent `PCB_ARC` bends, and rounded West/East `J1` bridge loops.
- **GPU-guided parallel solver**: 4-layer `JFA²` Euclidean Distance Transform + wavefront guidance (`guide_corridors_gpu`), `80×80` tile-bitmask parallel Rayon coloring, thread-local `AstarScratch` pooling, `O(1)` via checks, incremental `GroundTapSub` plane taps (including `In1.Cu AGND` anti-pad clearance guard), centerline-inset pad anchoring, targeted deadlock history decay, and ordered sequential `AdcBus` planar river routing (`incomplete = 0`, `60.6s` solve).
- **TopoR visibility string-tightening & circular arcs**: Pad-center normalization along elongated pads, un-frozen near-pad/via chains, multi-scale (`stride` `16 → 1`) GPU relaxation + any-angle shortest-path visibility tightening (`visibility_tighten`) and binary-searched sweeping `PCB_ARC` fillets (`328` total arcs, `343.7 ms`).
- **Consolidated GPU Voronoi power ribbons**: Smooth variable-width `In2.Cu` polygons for `+5V_VBUS`, `+3V3_DIG`, `+3V3_ANA`, and `+3V0_REF` flowing around vias and jumpers (`13` Voronoi zones, `1974.8 ms`).
- **Exact DRC & Vector SVG + 4× SSAA Renderer**: Exact segment/arc (`pt_arc_dist` / `seg_arc_dist`) and capsule slot DRC checks across both `--drc-only` (`hw/routes.py`) and `--drc-pcb` (`hw/probepen_ai.kicad_pcb`, GPU and `--no-gpu`), native vector SVG exporter (`--render-svg` / `--detail-svg` / `--render-pcb`, `94.9 ms`), and 2×2 SSAA analytic pad/arc PNG renders (`330.6 ms`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 744 pads, 110 tasks, 4 corridors from blank board in 0.491s (parse 0.228s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=6.05mm L_DM=6.10mm skew=0.06mm (12 segs, 10 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=34.48mm L_DM=32.45mm skew=2.03mm (30 segs, 30 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 737.1 ms
[rroute] iter 0 done: shared_occ_hits=13236, incomplete=[]
[rroute] iter 1: shared_cells=6098, dirty_nets=63, pres=1.02
[rroute] iter 5: shared_cells=730, dirty_nets=37, pres=2.75
[rroute] iter 10: shared_cells=304, dirty_nets=26, pres=9.44
[rroute] fast-fail abort at iter 31 (stagnant_16_iters): incomplete=0, shared=12
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 60.588s; incomplete (0): []
[tidy] round 0: 190 runs straightened
[tidy] round 1: 3 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 396 chains (gpu=true): 1587 segs, 328 TopoR arcs fitted in 343.7 ms
[rroute-stitch] stitched 30 pour island vias in 237.1 ms
[rroute-polygons] grew 13 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_ANA_1,rroute_rail_+3V3_ANA_2,rroute_rail_+3V0_REF_1, gpu=true) in 1974.8 ms
[rroute-stitch] stitched 0 pour island vias in 802.8 ms
[rroute] post-processed -> 1459 segs, 328 TopoR arcs, 328 vias, 13 Voronoi power_polys in 3.486s
[rroute] Rust GPU KiCad-parity DRC (615.6 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 330.6 ms
[rroute-render] rendered SVGs in 94.9 ms
[rroute] total elapsed: 65.847s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1459 segs, 328 arcs, 328 vias, 13 power_polys in 631.1 ms (total 828.5 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1459 segs, 328 arcs, 328 vias, 13 power_polys in 644.0 ms (total 847.8 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 84s ===
[rroute-drc-pcb] checked 1459 segs, 328 arcs, 328 vias, 13 power_polys in 699.3 ms (total 720.8 ms): violations=0, unconnected=0
```
