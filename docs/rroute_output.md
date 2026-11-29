# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.0 MB** (`board_layers.svg`, vs 11 MB PNG) and **1003 KB** (`layer_detail.svg`, vs 15 MB PNG).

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
- **90 Ω USB Differential Pair (`F.Cu`-only)**: Calculated directly from the `JLCPCB JLC04161H-7628` 4-layer stackup (`h = 0.2104 mm`, `ε_r = 4.6`, `t = 0.035 mm`) via Hammerstad-Jensen + IPC-2141 + solder-mask offset (`w = 0.22 mm`, `s = 0.13 mm`, `pitch = 0.35 mm`, `Z0 = 63.9 Ω`, `Zdiff = 89.9 Ω`). Both `USB_DP`/`USB_DM` (`U1 -> R12/R13`: `6.03 mm / 6.01 mm`, skew `0.03 mm`, `4` segs, `8` arcs) and `USB_CONN_DP`/`USB_CONN_DM` (`R12/R13 -> D1 -> J1`: `34.47 mm / 32.42 mm`, skew `2.04 mm`, `26` segs, `32` arcs) stay planar on `F.Cu` (`0` vias) with asymmetric/symmetric concentric S-curves, G¹ bi-arc pad entries/exits, sweeping concentric `PCB_ARC` bends, and rounded West/East `J1` bridge loops.
- **Nose 4-Layer Center `AGND` Tongue + Dedicated LED Ground Return**: The `AFE high-Z keepout` (`In1.Cu`/`In2.Cu`) uses a C-shaped cutout keeping `CH1_TIP`/`CH2_TIP` and all `1 MΩ` dividers completely free of inner-layer copper while opening the center corridor (`y = -1.40..+1.40 mm`) so `J5.2`'s 12 PTH barrels tie solidly into `AGND` planes across all 4 layers (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`). Front worklight `LED1`/`LED2` cathodes take their own dedicated `AGND` return path around `J5.1` back to the main `AGND` island (`x >= 26.2 mm`) completely separate from `J5.2`.
- **GPU-guided parallel solver**: 4-layer `JFA²` Euclidean Distance Transform + wavefront guidance (`guide_corridors_gpu`), canonicalized pad ordering, `80×80` tile-bitmask parallel Rayon coloring, thread-local `AstarScratch` pooling, `O(1)` via checks, incremental `GroundTapSub` plane taps (including `In1.Cu AGND` anti-pad guard + pre-routed USB hole-clearance guard), centerline-inset pad anchoring, targeted deadlock history decay, and ordered sequential `AdcBus` planar river routing (`incomplete = 0`).
- **TopoR visibility string-tightening & circular arcs**: Mid-segment T-junction splitting (eliminating V-tail jogs), pass-through pad anchoring, `GroundPlane` + signal rubber-band relaxation (`stride` `16 → 1` on GPU), any-angle shortest-path visibility tightening (`visibility_tighten`), and binary-searched sweeping `PCB_ARC` fillets (`426` total arcs, `367.3 ms`).
- **Consolidated GPU Voronoi power ribbons**: Smooth variable-width `In2.Cu` polygons for `+5V_VBUS`, `+3V3_DIG`, `+3V3_ANA`, and `+3V0_REF` flowing around vias and jumpers (`17` Voronoi zones, `1329.2 ms`).
- **Exact DRC & Vector SVG + 4× SSAA Renderer**: Exact segment/arc (`pt_arc_dist` / `seg_arc_dist`) and capsule slot DRC checks across both `--drc-only` (`hw/routes.py`) and `--drc-pcb` (`hw/probepen_ai.kicad_pcb`, GPU and `--no-gpu`), native vector SVG exporter (`--render-svg` / `--detail-svg` / `--render-pcb`, `97.8 ms`), and 2×2 SSAA analytic pad/arc PNG renders (`325.0 ms`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 744 pads, 110 tasks, 4 corridors from blank board in 0.513s (parse 0.224s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=6.03mm L_DM=6.01mm skew=0.03mm (4 segs, 8 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=34.47mm L_DM=32.42mm skew=2.04mm (26 segs, 32 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 710.2 ms
[rroute] iter 0 done: shared_occ_hits=12940, incomplete=[]
[rroute] iter 1: shared_cells=5940, dirty_nets=66, pres=1.02
...
[rroute] solve finished in 80.077s; incomplete (0): []
[tidy] round 0: 153 runs straightened
[tidy] round 1: 5 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 538 chains (gpu=true): 1589 segs, 426 TopoR arcs fitted in 367.3 ms
[rroute-stitch] stitched 28 pour island vias in 209.8 ms
[rroute-polygons] grew 17 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+5V_VBUS_2,rroute_rail_+5V_VBUS_3,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_DIG_10,rroute_rail_+3V3_ANA_1,rroute_rail_+3V3_ANA_2,rroute_rail_+3V3_ANA_3,rroute_rail_+3V0_REF_1, gpu=true) in 1329.2 ms
[rroute-stitch] stitched 4 pour island vias in 487.5 ms
[rroute] post-processed -> 1457 segs, 426 TopoR arcs, 332 vias, 17 Voronoi power_polys in 2.540s
[rroute] Rust GPU KiCad-parity DRC (408.9 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 325.0 ms
[rroute-render] rendered SVGs in 97.8 ms
[rroute] total elapsed: 84.200s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1457 segs, 426 arcs, 332 vias, 17 power_polys in 417.1 ms (total 616.1 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1457 segs, 426 arcs, 332 vias, 17 power_polys in 429.7 ms (total 636.1 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 103s ===
[rroute-drc-pcb] checked 1457 segs, 426 arcs, 332 vias, 17 power_polys in 483.4 ms (total 502.3 ms): violations=0, unconnected=0
```
