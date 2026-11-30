# Pure-Rust + CUDA GPU Router Output (`rroute`)

This summary documents the pure-Rust + RTX 5070 Ti CUDA routing pipeline in [`hw/tools/rroute`](../hw/tools/rroute), starting from a blank unrouted board on every run (preserving only fixed `regulator_ck` copper) with zero Python or KiCad dependencies in the routing/DRC loop.

## Rendered Vector Layer Views (SVG)

Pure vector SVGs generated directly from board coordinates (`PCB_ARC`, visibility-tightened segments, polygonal pads, vias, holes/slots, and vectorized `In1.Cu`/`In2.Cu` pours/Voronoi polygons with `evenodd` clearance cutouts) — **2.0 MB** (`board_layers.svg`, vs 11 MB PNG) and **931 KB** (`layer_detail.svg`, vs 15 MB PNG).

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
- **THT Star-Ground Net Tie (`NT1`)**: Replaced the `0 Ω` 0402 resistor `R16` with schematic/PCB `NetTie_2` component **`NT1`** (`ppa:NetTie_2_THT_P1.27mm`: `1.27 mm` pitch, `0.50 mm` drill / `0.90 mm` exposed THT probe pads, `0.50 mm` `F.Cu`/`B.Cu` copper bridge) at `(65.35, -6.85)` straddling the `AGND`/`GND` plane seam north of `U2`, clear of the LCD glass and FPC landing, with pads and copper bridge highlighted in bright magenta (`#FF4FD8`) across SVG and PNG layer views.
- **Nose 4-Layer Center `AGND` Tongue + Dedicated LED & Trimmer Grounds**: The `AFE high-Z keepout` (`In1.Cu`/`In2.Cu`) uses a C-shaped cutout keeping `CH1_TIP`/`CH2_TIP` and all `1 MΩ` dividers completely free of inner-layer copper while opening the center corridor (`y = -1.40..+1.40 mm`) so `J5.2`'s 12 PTH barrels tie solidly into `AGND` planes across all 4 layers (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`). `CT1.2` and `CT2.2` drop symmetrically inward to dedicated center-tongue `AGND` vias (`(18.350, -0.850)` and `(19.300, 0.850)`), while `LED1`/`LED2` cathodes share only their own perimeter return (`y = 6.55..6.90 mm`) straight to the main `AGND` plane at `(26.500, 6.900)` completely separate from both `J5.2` and the trimmers.
- **Compact `In2 +3V3_DIG under MCU` + Unbroken North-Edge `+5V_VBUS`**: Moved the MCU `+3V3_DIG` local pour (`9.2 × 9.2 mm`) from full-height `B.Cu` onto `In2.Cu` directly under `U1` (`In2 +3V3_DIG under MCU`), freeing `B.Cu` under the RP2354B for `B GND pour` and signal routing while feeding all `IOVDD` vias cleanly. `+5V_VBUS` routes as a slim (`0.30 mm` backbone) unbroken rail along the full north edge of `In2.Cu` (`(40.65, -8.30)` to `(124.45, -8.30)`) with zero mid-run jumpers, leaving `In1.Cu` solid `GND`/`AGND`.
- **Geometry-Driven Parallel Bundle River Packer (`discover_parallel_bundles` + `pack_parallel_bundles`)**: Automatically discovers any contiguous pin-row bundle of 2-pin single-layer signals by geometry and direction (`>= 3` lanes, no hardcoded net names), orders lanes innermost-to-outermost, zeroes stale PathFinder history in the bundle corridor, and transactionally re-routes each outer lane using a Euclidean hugging ring (`parallel_hug_cells`) so buses pack at uniform pitch (`0.250 mm` across `ADCA_D1..7` and `ADCB_D2..7`) alongside [`hw/routing_plan.json`](../hw/routing_plan.json) foreign via repulsion (`adca_north_bus = 250.0`, `adcb_south_bus = 200.0`).
- **Rubber-band visibility string-tightening & tangent arcs**: Mid-segment T-junction splitting (eliminating V-tail jogs), mid-segment same-net via splitting (anchoring touching vias without suppressing curves on nearby bends), unconditional strict-collinear merging (`<= 1.5 µm`), pass-through pad anchoring, `GroundPlane` + signal rubber-band relaxation (`stride` `16 → 1` on GPU), any-angle shortest-path visibility tightening (`visibility_tighten`), and binary-searched sweeping `PCB_ARC` fillets (`404` total arcs, `468.6 ms`).
- **Consolidated GPU Voronoi power ribbons**: Smooth variable-width `In2.Cu` polygons for `+5V_VBUS` (north edge, `max_balloon=10`), `+3V3_DIG` (merging cleanly with `In2 +3V3_DIG under MCU`), `+3V3_ANA` (center), and `+3V0_REF` (south edge) (`15` Voronoi zones, `1442.6 ms`).
- **Exact DRC & Vector SVG + 4× SSAA Renderer**: Exact segment/arc (`pt_arc_dist` / `seg_arc_dist`) and capsule slot DRC checks across both `--drc-only` (`hw/routes.py`) and `--drc-pcb` (`hw/probepen_ai.kicad_pcb`, GPU and `--no-gpu`), native vector SVG exporter (`--render-svg` / `--detail-svg` / `--render-pcb`, `94.7 ms`), and 2×2 SSAA analytic pad/arc PNG renders (`336.4 ms`).

## Verified `hw/tools/rroute/run.sh` Output

```text
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute] loaded 141 nets, 750 pads, 110 tasks, 5 corridors from blank board in 0.501s (parse 0.205s)
[rroute-diff] USB_DP/DM (90 ohm F.Cu): L_DP=6.03mm L_DM=6.01mm skew=0.03mm (4 segs, 8 arcs)
[rroute-diff] USB_CONN_DP/DM (90 ohm F.Cu): L_DP=34.47mm L_DM=32.42mm skew=2.04mm (26 segs, 32 arcs)
[rroute-diff] stackup JLC04161H-7628: w=0.22mm s=0.13mm pitch=0.35mm er_eff=3.34 Z0=63.9ohm Zdiff_bare=93.9ohm Zdiff_sm=89.9ohm (4 nets pre-routed)
[rroute-gpu] computed 108 net guide corridors (108 tight bboxes) in 699.0 ms
[rroute] iter 0 done: shared_occ_hits=11607, incomplete=[]
[rroute] iter 1: shared_cells=5263, dirty_nets=65, pres=1.02
...
[rroute] converged cleanly at iteration 20
[rroute-buspack] packed 8 parallel lanes on F (["ADCA_D0", "ADCA_D1", "ADCA_D2", "ADCA_D3", "ADCA_D4", "ADCA_D5", "ADCA_D6", "ADCA_D7"])
[rroute-buspack] packed 8 parallel lanes on F (["ADCB_D0", "ADCB_D1", "ADCB_D2", "ADCB_D3", "ADCB_D4", "ADCB_D5", "ADCB_D6", "ADCB_D7"])
[rroute] pour check: B_+3V3_DIG_components=1, F_+1V1_CORE_components=1, ok=true
[rroute] solve finished in 41.277s; incomplete (0): []
[tidy] round 0: 146 runs straightened
[tidy] round 1: 8 runs straightened
[tidy] round 2: 0 runs straightened
[rroute-rubberband] 587 chains (gpu=true): 1604 segs, 404 tangent arcs fitted in 468.6 ms
[rroute-stitch] stitched 28 pour island vias in 170.3 ms
[rroute-polygons] grew 15 GPU Voronoi power zones (rroute_rail_+5V_VBUS_1,rroute_rail_+3V3_DIG_1,rroute_rail_+3V3_DIG_2,rroute_rail_+3V3_DIG_3,rroute_rail_+3V3_DIG_4,rroute_rail_+3V3_DIG_5,rroute_rail_+3V3_DIG_6,rroute_rail_+3V3_DIG_7,rroute_rail_+3V3_DIG_8,rroute_rail_+3V3_DIG_9,rroute_rail_+3V3_DIG_10,rroute_rail_+3V3_ANA_1,rroute_rail_+3V3_ANA_2,rroute_rail_+3V3_ANA_3,rroute_rail_+3V0_REF_1, gpu=true) in 1442.6 ms
[rroute-stitch] stitched 2 pour island vias in 466.6 ms
[rroute] post-processed -> 1492 segs, 404 tangent arcs, 315 vias, 15 Voronoi power_polys in 2.703s
[rroute] Rust GPU KiCad-parity DRC (449.9 ms): 0 violations, 0 unconnected
[rroute-render] rendered PNGs in 336.4 ms
[rroute-render] rendered SVGs in 94.7 ms
[rroute] total elapsed: 45.579s
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc] checked 1492 segs, 404 arcs, 315 vias, 15 power_polys in 460.3 ms (total 652.9 ms): violations=0, unconnected=0
[rroute-gpu] active on NVIDIA GeForce RTX 5070 Ti
[rroute-drc-pcb] checked 1492 segs, 404 arcs, 315 vias, 15 power_polys in 476.6 ms (total 683.5 ms): violations=0, unconnected=0
=== rroute pure-Rust + GPU pipeline finished in 65s ===
```
