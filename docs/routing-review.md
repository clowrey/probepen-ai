# Routing pipeline review: profiling, failure analysis, and solver options

2026-11-28. Inputs: `cProfile` and wall-clock measurements on `hw/tools/groute/run.sh`, the 84-step `/tmp/groute/*.log` outputs from the current `afe-ranges` layout run, Docker `kicad-cli` / `kicad-python` (`kicad/kicad:10.0`) micro-benchmarks, and source inspection of `$KRT/rust_router` (`v0.24.1`), `parisxmas/fastroute`, the KiCad 10 IPC API, and `KiCanvas`. Board under test: 4 layers, `132.0 × 17.6 mm`, `134` footprints, `597` pads, `93` design nets (`~112` netlist entries including power/unused).

## 1. Verdict

The routing flow is not slow because the pathfinding algorithm needs a Rust rewrite — **the pathfinder is already Rust**, and it takes a small fraction of the run time. The bottleneck is **pure-Python per-step verification, repeated `.kicad_pcb` parsing, and per-step Docker container launches** around it.

1. **Rust A\* is 11.9% of CPU time (1.9% on single-net steps).** Across all 84 `py_router/route.py` invocations in the latest `hw/tools/groute/run.sh` run (`3,906.1 s` = `65.1 CPU-min` total; `1,017.5 s` = `17.0 min` wall clock across 8 parallel group orders), the Rust `grid_router.so` search took **`465.4 s`**, while pure-Python overhead inside `py_router/route.py` took **`3,440.7 s` (`88.1%`)**.
2. **Every group step pays a cold-start and whole-board re-grade tax.** On an unloaded 1-net step (`/BTN_UP_N`), `py_router/route.py` took **`13.38 s`** (`48.3M` Python function calls) for **`0.26 s`** of Rust A\*. Disabling just two whole-board Python checks (`KICAD_IMPROVEMENT_GATE=0 KICAD_POUR_GUARD=0`) dropped the exact same run to **`3.9 s`** (**3.4× faster**).
3. **Keep KiCad at the boundary, never in the inner loop.** Extract pads, rules, and fixed copper once; run all routing, rip-up/reroute, and order trials in RAM against one persistent Rust obstacle map (or a native Rust solver); write `hw/routes.py` directly; and invoke KiCad once at the end for exact zone fills, teardrops, and schematic-parity DRC.
4. **Separate live solver monitoring from final `.kicad_pcb` review.** Do not regenerate a `2.2 MB` zone-filled `.kicad_pcb` just to refresh `KiCanvas` inside an optimization loop. Stream lightweight JSON geometry (`pads`, `rails`, `keepouts`, `segments`, `vias`, `open_ratlines`, `blocked_frontier`) to a local HTML5 Canvas viewer (`<5 ms` redraw), and use `KiCanvas` or `docs/make_images.py` on finished checkpoints.

---

## 2. Measured bottleneck breakdown

### 2.1 Full `hw/tools/groute/run.sh` run (`17.0 min` wall clock, 84 KRT invocations)

`hw/tools/groute/run.sh` tests 8 group orders in parallel (`order.sh`, 9 groups + 1 leftover pass each = 80 calls) plus `finish.sh` (`+3V3_DIG/+3V3_ANA/+1V1_CORE/+3V0_REF`, `GND`, `AGND`) and 3 leftover passes. Every step runs `py_router/route.py` as a fresh OS process followed by a `docker run --rm kicad/kicad:10.0 kicad-cli pcb drc`.

| Metric across 84 KRT logs | Measured | Share |
|---|---:|---:|
| Wall-clock span (`/tmp/groute/*.log`) | `1,017.5 s` (`17.0 min`) | — |
| Sum of `py_router/route.py` wall times | `3,906.1 s` (`65.1 CPU-min`) | `100.0%` |
| Sum of Rust A\* `Search time:` | `465.4 s` | **`11.9%`** |
| Non-search overhead inside `route.py` | `3,440.7 s` | **`88.1%`** |

Representative steps from the same run:

| Step | Nets | `route.py` wall | Rust search | Non-search overhead |
|---|---:|---:|---:|---:|
| `oPBKALGSDU3` | 1–2 | `19.2 s` | `0.39 s` | `18.8 s` (`98%`) |
| `oBKPALGSDU6` | 12 | `85.7 s` | `11.32 s` | `74.4 s` (`87%`) |
| `oKBPALGSDUL` | 27 | `123.1 s` | `17.63 s` | `105.5 s` (`86%`) |
| `final_s` (supplies) | 4 | `33.9 s` | — | — |
| `final_g` (`GND`) | 1 (83 pads) | `120.6 s` | `3.19 s` | `117.4 s` (`97%`) |
| `final_a` (`AGND`) | 1 (43 pads) | `77.6 s` | — | — |

### 2.2 Single-step `cProfile`: `/BTN_UP_N` (`13.38 s` total, `0.26 s` Rust search)

Running `python -m cProfile py_router/route.py` on `start.kicad_pcb` for a single net (`/BTN_UP_N`, unloaded host) logged `48,284,296` Python calls in `13.351 s` CPU (`13.64 s` process wall, `13.4 s` reported by `route.py`):

| Subsystem (`py_router/`) | Cumtime | Share | What it is doing |
|---|---:|---:|---|
| `check_connected.py:check_net_connectivity` | `6.13 s` | `45.8%` | `243` calls checking net graphs on CPU |
| └─ `improvement_gate.py:net_connectivity_map` | `4.32 s` | `32.3%` | Re-grades **all 112 nets** before and after routing 1 net |
| └─ `pour_guard.py:audit_pour_cuts` | `1.77 s` | `13.2%` | Checks if new copper splits external zone pours |
| `plane_fill_model.py:get_zone_model` (`42` models) | `3.62 s` | `27.0%` | Pure-Python zone rasterization (`103,479` `_stamp_capsule`, `157,076` `_carve`, `_bridge_round_pinches`) |
| `pad_contact.py:pad_contacts` (`2` calls) | `1.80 s` | `13.5%` | `1,992,612` pure-Python `_point_segment_distance` calls (`rip_pad_contacts` + `audit_shipped`) |
| `kicad_parser.py:parse_kicad_pcb` (`19` calls / `3` full parses) | `0.96 s` | `7.2%` | Re-parses the `2.2 MB` `.kicad_pcb` S-expression |
| `obstacle_map.py:build_base_obstacle_map` | `0.82 s` | `6.1%` | Rebuilds the Rust `GridObstacleMap` from scratch every step |
| Module imports (`_find_and_load`) | `0.60 s` | `4.5%` | Python startup / imports paid 84 times |
| **Rust A\* (`Search time:`)** | **`0.26 s`** | **`1.9%`** | Actual octilinear pathfinding in `grid_router.so` |

Note on `pour_guard`: because `kicad-python` is a Docker wrapper (`kicad/kicad:10.0`) rather than a local Python interpreter visible to `$KRT/.venv`, `route.py` logs `no python with pcbnew found` and falls back to slower conservative outline checks and pure-Python zone rasterization.

Measured A/B check on the exact same `/BTN_UP_N` step:

- Baseline (`route.py` defaults): **`13.64 s`** (`13.4 s` reported wall, `0.26 s` Rust search)
- With `KICAD_IMPROVEMENT_GATE=0 KICAD_POUR_GUARD=0`: **`4.19 s`** (`3.9 s` reported wall, `0.18 s` Rust search) — **3.4× faster** immediately.

### 2.3 Docker KiCad & local script overhead

Measured on the `2.18 MB` `hw/probepen_ai.kicad_pcb` (`134` footprints, `1,437` segments, `219` arcs, `217` vias, `354` zones):

| Command (`docker run --rm kicad/kicad:10.0 ...`) | Wall time |
|---|---:|
| `kicad-python -c "pass"` | `0.44 s` |
| `kicad-python -c "import pcbnew"` | `0.69 s` |
| `kicad-cli --version` | `0.51 s` |
| `kicad-cli pcb drc --severity-all` (no zone refill) | `2.01 s` |
| `kicad-cli pcb drc --refill-zones --schematic-parity` | `3.21 s` |

- `STEP_NO_DRC=1` in `hw/tools/groute/step.sh` avoids the `~2.0 s` per-step `kicad-cli` DRC by reading `JSON_SUMMARY_MIN:` from `route.py` instead, which is a useful saving, **but** leaves the `10–117 s` per-step Python overhead inside `route.py` untouched unless the gates and process spawns are also removed.
- `hw/tools/plan_routes.py` runs pure-Python `heapq` A\* and `scipy.ndimage` morphology over a `2641 × 353` (`0.05 mm`) grid for critical nets.
- `hw/tools/tidy_routes.py` runs pure-Python geometry checks, and `hw/tools/tidy.sh` falls back to binary-search bisection (`try_skip`) with two `docker run` KiCad calls (`gen_pcb.py` + `route.py`) plus a `kicad-cli` DRC per probe whenever a straightened run isolates a pour piece.

---

## 3. Two concrete failure modes in the `afe-ranges` run

The `17.0 min` run in `/tmp/groute/run.log` still finished with **6 open signal nets** (`CH1_OFS_PWM`, `CH1_RNG_DIV`, `CH1_RNG_X3`, `CH2_OFS_PWM`, `LCD_LEDA`, `POD_CH0`) plus 2 open `GND`/`AGND` pour connections. Two pipeline bugs explain why:

1. **Locked escape stubs block `--force-reroute` on the new AFE nets.**
   `hw/route.py --tracks-only` (lines 957–958) calls `tr.SetLocked(True)` on *every* track and via drawn from `regulator_ck`, `rails`, `escapes`, and `routes_critical`. When `hw/tools/groute/run.sh` (lines 38–46) tries `--force-reroute` on the leftover nets, `py_router/route.py` refuses to touch them:
   > `4 PROTECTED net(s) excluded from --force-reroute (locked: /CH1_OFS_PWM, /CH1_RNG_DIV, /CH1_RNG_X3, /CH2_OFS_PWM) -- KiCad-locked copper has no override; unlock it in the board`
   
   Four of the six open nets were never even eligible for rip-up/reroute.
   - **Fix:** In `hw/route.py --tracks-only`, lock only truly fixed/critical copper (`regulator_ck`, `rails`, `routes_critical`), leaving slow-signal fan-out escapes in `hw/escapes.py` unlocked (or unlock them before leftover passes).

2. **`improvement_gate` reverted all three leftover passes (`~153 s` wasted) due to pre-stitch pour cuts.**
   In `/tmp/groute/final2.log`, routing the leftovers (`CH1_OFS_PWM`..`POD_CH0`) connected one net (`CH1_OFS_PWM`) but caused an un-stitched `+3V3_DIG` pour piece to split (`0 -> 9 open pads`). Because `+3V3_DIG` was outside `--nets`, `improvement_gate` rejected and reverted `out.kicad_pcb` to the input board on all three leftover attempts (`52 s`, `56 s`, `45 s`), **before** line 47 (`hw/tools/stitch_islands.py`) ever got to stitch the split pour.
   - **Fix:** Run intermediate and leftover steps with `KICAD_IMPROVEMENT_GATE=0`, run `stitch_islands.py` afterwards, and grade the stitched/filled board once with `kicad-cli`.

---

## 4. Routing architecture options compared

| Option | Core engine | Iteration speed (this board) | Rule fidelity (`ROUTING_GUIDE.md`) | Rip-up / untangling quality | Build effort |
|---|---|---|---|---|---|
| **A. In-process `grid_router.so` driver** (persistent Python + Rust PyO3) | Existing `$KRT/rust_router` (`GridObstacleMap`, `GridRouter`) | **~3–15 s** full board | **100%** (native layer costs, keepout lanes, locked copper, 8 mm inner cap) | Sequential + frontier rip-up; still needs `tidy_routes.py` | **Low–Medium** (1–2 scripts) |
| **B. `fastroute` (`parisxmas/fastroute`)** (native Rust Freerouting port) | Shape-based push-and-shove + multi-threaded optimizer via DSN/SES | **~5–30 s** (no JVM) | **Partial** — DSN is lossy for soft In2 jumper caps, analog island & `.kicad_dru` area rules; must lock critical copper first | **Best** for dense multi-net untangling & native 45° shapes | **Low** (existing `hw/tools/freeroute_io.py`) |
| **C. Negotiated-congestion (PathFinder) + Rust tidy** | Custom/extended Rust solver + incremental geometric DRC | **< 2 s** full cycle | **100%** (custom rules in Rust) + enables automated pin-swap | **Best** global convergence (order-independent) | **High** (re-implementing DRC/pour semantics) |
| **D. Tune existing `groute/` scripts** (`STEP_NO_DRC=1`, gate flags, warm Docker) | Unchanged `py_router/route.py` subprocesses | **~2–3 min** | **100%** | Same as today | **Trivial** (~30 min) |

*(Note: GPU wavefront routers such as **OrthoRoute** target 1,000+ net Manhattan backplanes via CUDA/Metal and KiCad IPC. On a 93-net mixed-signal pen board, design-rule fidelity and rip-up quality matter far more than parallel wavefront throughput.)*

### Option A — In-process driver over `$KRT/rust_router/grid_router.so` (Best near-term architecture)

`$KRT/rust_router/src/lib.rs` (`v0.24.1`) already compiles and exports a complete PyO3 Rust routing kernel:
- `GridObstacleMap`: reference-counted incremental net stamping/unstamping, permanent board geometry bitmap, swept-capsule wide-track clearance, per-via-size legality, cross-layer & bus attraction.
- `GridRouter`: multi-source/multi-target octilinear A\* with turn cost, negative `layer_costs` for forbidden layers, and blocked-frontier reporting.
- `PoseRouter`: Dubins-heuristic pose router for differential pairs.
- `identify_blocking_obstacles`: Rust rip-up blocker attribution from blocked frontier cells.
- `lane_search`, `pair_search`, and `placement_kernels`.

Instead of launching 84 separate `py_router/route.py` processes that re-parse `.kicad_pcb` and rebuild `GridObstacleMap` each time:
1. Extract pads, board outline, keepouts, and `.kicad_dru` constraints **once** (extending `hw/tools/dump_pads.py`).
2. Keep **one** `GridObstacleMap` alive in RAM, stamp `regulator_ck`, `rails`, `escapes`, and critical nets (also replacing the pure-Python `heapq` A\* in `hw/tools/plan_routes.py`).
3. Route groups in multiple orders and run targeted rip-up/reroute directly in memory (~milliseconds per net), emitting `hw/routes.py`.
4. Run `tidy_routes.py` + one final KiCad pass (`gen_pcb.py` → `route.py` → `kicad-cli pcb drc --refill-zones --schematic-parity`).

### Option B — `fastroute` (`parisxmas/fastroute`) as a bounded sub-solver

`fastroute` is an open-source native Rust port of Freerouting (no JVM, lower memory, multi-threaded optimization, built-in `--live` browser view) using Specctra `.dsn`/`.ses` — which `hw/tools/freeroute_io.py` already supports.

- **Where it shines:** Shape-based push-and-shove and rip-up-and-reroute handle congested regions (`CH1/CH2` AFE switches, `POD_*`, `LCD_LEDA`) without brittle manual group ordering, and produce cleaner 45° geometry before `tidy_routes.py`.
- **Where it must be constrained:** Do **not** run it as a full-board one-button autorouter (earlier full-board runs routed ground across the high-voltage nose). Export only after `plan_routes.py critical` and `hw/route.py --tracks-only`, mark critical nets `(type protect)` in DSN, add explicit DSN keepouts for the nose and inner layers where needed, and let `fastroute` solve only the remaining unlocked signal nets.

### Option C — PathFinder + Rust straightening (Only if A/B hit a wall)

If sequential group ordering + `fastroute` still leave congestion traps, the algorithmic upgrade is **PathFinder (negotiated-congestion routing)**: allow nets to share grid cells during early iterations with an exponentially rising history penalty until overlaps reach zero, making convergence largely independent of net order. Pairing that with a Rust port of `tidy_routes.py` (which currently runs pure-Python segment/polygon checks and falls back to Docker DRC bisection) would enable `< 2 s` full-board iterations and automated MCU pin-swap co-optimization — at the cost of maintaining custom DRC/pour geometry logic in Rust.

### Option D — Immediate tuning of `hw/tools/groute/`

If you want the existing pipeline working today with minimal edits:
- Pass `STEP_NO_DRC=1` in `order.sh` (skipping ~72 intermediate `kicad-cli` calls).
- Set `KICAD_IMPROVEMENT_GATE=0 KICAD_POUR_GUARD=0` on intermediate and leftover steps (keeping final KiCad DRC `--refill-zones` as the authoritative check).
- Unlock slow-net escape stubs in `hw/route.py --tracks-only` so leftover `--force-reroute` passes can actually re-route them.
- Optional: keep one warm `kicad/kicad:10.0` container alive (`docker run -d ... sleep infinity`) and invoke `docker exec` instead of `docker run --rm` (`~0.03 s` vs `0.45–0.70 s` per call).

---

## 5. Fast iteration and visual monitoring (`KiCanvas` vs live canvas)

| Tool | Best role | Latency per update | Why |
|---|---|---|---|
| **Live HTML5 Canvas / SVG viewer** | **Inner-loop monitoring** during routing & rip-up | **`< 5 ms`** | Reads compact JSON (`pads`, `rails`, `keepouts`, `segments`, `vias`, `open_ratlines`, `blocked_frontier`) directly from the solver in RAM — zero `.kicad_pcb` write or zone fill. Natural browser upgrade to `hw/tools/plot_routes.py`. |
| **`fastroute --live`** | Monitoring `fastroute` push-and-shove | Real-time | Built into `fastroute` out of the box when benchmarking DSN/SES runs. |
| **`KiCanvas`** | **Checkpoint & final board inspection** | `3–5 s` if regenerating `.kicad_pcb` | Great client-side browser UI (zoom/pan, layer toggles, net highlighting without opening KiCad GUI), but poorly suited to live solver ticks when KiCad must refill zones and rewrite `2.2 MB` files first. |
| **KiCad 10 IPC API** (`kicad-python` / `kicad-ipc-rs`) | Live sync with an open desktop KiCad window | Low (Protobuf/NNG) | Useful if iterating interactively alongside desktop KiCad, unnecessary for headless batch/CLI solvers. |

---

## 6. Recommended path forward

1. **Unblock `afe-ranges` today (~20 min, Option D):** unlock non-critical escape stubs in `hw/route.py --tracks-only`, disable `KICAD_IMPROVEMENT_GATE=0 KICAD_POUR_GUARD=0` on intermediate/leftover passes, and set `STEP_NO_DRC=1` inside `order.sh`. Re-run `hw/tools/groute/run.sh` to verify those 6 open nets close and measure the new runtime (`~2–3 min` expected).
2. **Benchmark `fastroute` (`parisxmas/fastroute`, ~45 min, Option B):** build it locally, export `start.kicad_pcb` through `hw/tools/freeroute_io.py` with critical nets protected and keepouts intact, and compare completion, DRC cleanliness, and `--live` usability against `groute`.
3. **Move orchestration into a single-process `grid_router.so` driver + live HTML5 Canvas monitor (~half day, Option A):** eliminate the 84 subprocess cold starts and pure-Python verification loops (`88.1%` of current runtime), replace `plan_routes.py`'s Python `heapq` A\* with the same Rust `GridRouter`, and keep KiCad strictly at the start (`dump_pads.py`) and end (`route.py` + `kicad-cli` DRC).
