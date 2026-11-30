mod backend;
mod clusters;
mod diffpair;
mod drc;
mod geom;
mod gpu;
mod grid;
mod json;
mod kicad_pcb;
mod model;
mod placer;
mod plan;
mod polygons;
mod pour;
mod render;
mod rubberband;
mod solver;
mod stitch;
mod tidy;
mod triage;

use std::env;
use std::path::PathBuf;
use std::time::Instant;

fn run_drc_cli(args: &[String], from_pcb: bool) {
    let min_args = if from_pcb { 3 } else { 4 };
    if args.len() < min_args {
        if from_pcb {
            eprintln!(
                "Usage: rroute --drc-pcb <routed.kicad_pcb> [--dru <rules.kicad_dru>] [--drc-json <out.json>] [--no-gpu]"
            );
        } else {
            eprintln!(
                "Usage: rroute --drc-only <board.kicad_pcb|board.json> <routes.py> [--dru <rules.kicad_dru>] [--drc-json <out.json>] [--no-gpu]"
            );
        }
        std::process::exit(2);
    }
    let board_path = PathBuf::from(&args[2]);
    let routes_path = if from_pcb { None } else { Some(PathBuf::from(&args[3])) };
    let mut dru_path: Option<PathBuf> = None;
    let mut drc_json: Option<PathBuf> = None;
    let mut i = min_args;
    while i < args.len() {
        if args[i] == "--dru" && i + 1 < args.len() {
            dru_path = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--drc-json" && i + 1 < args.len() {
            drc_json = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--no-gpu" {
            gpu::set_enabled(false);
            i += 1;
        } else {
            eprintln!("Unknown arg: {}", args[i]);
            std::process::exit(2);
        }
    }

    let t0 = Instant::now();
    let _ = gpu::global();
    let board = model::BoardModel::load_auto(&board_path).expect("load board");
    let rules = dru_path
        .as_deref()
        .map(|p| drc::DruRules::from_file(p).expect("parse kicad_dru"));
    let (segs, arcs, vias, power_polys) = if from_pcb {
        kicad_pcb::load_routed_from_kicad_pcb(&board, &board_path).expect("load routed kicad_pcb")
    } else {
        drc::load_routes_py(&board, routes_path.as_ref().unwrap()).expect("load routes.py")
    };
    let rep = drc::run_full_drc(&board, &segs, &arcs, &vias, &power_polys, rules.as_ref());

    eprintln!(
        "[{}] checked {} segs, {} arcs, {} vias, {} power_polys in {:.1} ms (total {:.1} ms): violations={}, unconnected={}",
        if from_pcb { "rroute-drc-pcb" } else { "rroute-drc" },
        segs.len(),
        arcs.len(),
        vias.len(),
        power_polys.len(),
        rep.elapsed_ms,
        t0.elapsed().as_secs_f64() * 1000.0,
        rep.violations.len(),
        rep.unconnected.len()
    );
    if !rep.summary.is_empty() {
        eprintln!("[rroute-drc] summary: {:?}", rep.summary);
    }
    for v in rep.violations.iter().chain(rep.unconnected.iter()).take(30) {
        eprintln!("  {}", v.format_line());
    }
    if let Some(dj) = drc_json {
        drc::write_drc_json(&rep, &dj).expect("write drc json");
    }
    if rep.total_errors() > 0 {
        std::process::exit(1);
    }
}

fn run_render_pcb_cli(args: &[String]) {
    if args.len() < 3 {
        eprintln!(
            "Usage: rroute --render-pcb <routed.kicad_pcb> [--render-svg <layers.svg>] [--detail-svg <detail.svg>] [--render-png <layers.png>] [--detail-png <detail.png>] [--no-gpu]"
        );
        std::process::exit(2);
    }
    let pcb_path = PathBuf::from(&args[2]);
    let mut render_svg: Option<PathBuf> = None;
    let mut detail_svg: Option<PathBuf> = None;
    let mut render_png: Option<PathBuf> = None;
    let mut detail_png: Option<PathBuf> = None;
    let mut i = 3;
    while i < args.len() {
        if args[i] == "--render-svg" && i + 1 < args.len() {
            render_svg = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--detail-svg" && i + 1 < args.len() {
            detail_svg = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--render-png" && i + 1 < args.len() {
            render_png = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--detail-png" && i + 1 < args.len() {
            detail_png = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--no-gpu" {
            gpu::set_enabled(false);
            i += 1;
        } else {
            eprintln!("Unknown arg: {}", args[i]);
            std::process::exit(2);
        }
    }
    let _ = gpu::global();
    let board = model::BoardModel::load_auto(&pcb_path).expect("load board");
    let (segs, arcs, vias, power_polys) =
        kicad_pcb::load_routed_from_kicad_pcb(&board, &pcb_path).expect("load routed kicad_pcb");
    let filled = pour::FilledZones::compute(&board, &segs, &arcs, &vias, &power_polys);
    if render_svg.is_some() || detail_svg.is_some() {
        render::render_board_svgs(
            &board,
            &segs,
            &arcs,
            &vias,
            &filled,
            render_svg.as_deref(),
            detail_svg.as_deref(),
        )
        .expect("render SVGs");
    }
    if render_png.is_some() || detail_png.is_some() {
        render::render_board_images(
            &board,
            &segs,
            &arcs,
            &vias,
            &filled,
            render_png.as_deref(),
            detail_png.as_deref(),
        )
        .expect("render PNGs");
    }
    if render_svg.is_some() || detail_svg.is_some() {
        render::render_board_svgs(
            &board,
            &segs,
            &arcs,
            &vias,
            &filled,
            render_svg.as_deref(),
            detail_svg.as_deref(),
        )
        .expect("render SVGs");
    }
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.get(1).map(|s| s.as_str()) == Some("--drc-only") {
        run_drc_cli(&args, false);
        return;
    }
    if args.get(1).map(|s| s.as_str()) == Some("--drc-pcb") {
        run_drc_cli(&args, true);
        return;
    }
    if args.get(1).map(|s| s.as_str()) == Some("--render-pcb") {
        run_render_pcb_cli(&args);
        return;
    }
    if args.get(1).map(|s| s.as_str()) == Some("--place") {
        placer::run_place_cli(&args);
        return;
    }
    if args.len() < 3 {
        eprintln!(
            "Usage: rroute <board.kicad_pcb|board.json> <out_routes.py> [--out-pcb <out.kicad_pcb>] [--render-png <layers.png>] [--detail-png <detail.png>] [--render-svg <layers.svg>] [--detail-svg <detail.svg>] [--plan <routing_plan.json>] [--stuck-dir <dir>] [--max-stagnant <N>] [--max-secs <S>] [--trials <N>] [--fail-on-stall] [--sweep-pins-only <N>] [--no-gpu] [--live-json <live.json>] [--dru <rules.kicad_dru>]"
        );
        std::process::exit(2);
    }
    let board_path = PathBuf::from(&args[1]);
    let out_py = PathBuf::from(&args[2]);
    let mut out_pcb: Option<PathBuf> = None;
    let mut render_png: Option<PathBuf> = None;
    let mut detail_png: Option<PathBuf> = None;
    let mut render_svg: Option<PathBuf> = None;
    let mut detail_svg: Option<PathBuf> = None;
    let mut live_json: Option<PathBuf> = None;
    let mut dru_path: Option<PathBuf> = None;
    let mut plan_path: Option<PathBuf> = None;
    let mut sweep_pins_only: Option<usize> = None;
    let mut limits = triage::SolverLimits::default();
    let mut i = 3;
    while i < args.len() {
        if args[i] == "--out-pcb" && i + 1 < args.len() {
            out_pcb = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--render-png" && i + 1 < args.len() {
            render_png = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--detail-png" && i + 1 < args.len() {
            detail_png = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--render-svg" && i + 1 < args.len() {
            render_svg = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--detail-svg" && i + 1 < args.len() {
            detail_svg = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--live-json" && i + 1 < args.len() {
            live_json = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--dru" && i + 1 < args.len() {
            dru_path = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--plan" && i + 1 < args.len() {
            plan_path = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--stuck-dir" && i + 1 < args.len() {
            limits.stuck_dir = Some(PathBuf::from(&args[i + 1]));
            i += 2;
        } else if args[i] == "--max-stagnant" && i + 1 < args.len() {
            limits.max_stagnant = args[i + 1].parse().expect("parse --max-stagnant");
            i += 2;
        } else if args[i] == "--max-secs" && i + 1 < args.len() {
            limits.max_secs = args[i + 1].parse().expect("parse --max-secs");
            i += 2;
        } else if args[i] == "--trials" && i + 1 < args.len() {
            limits.pf_trials = args[i + 1].parse::<usize>().expect("parse --trials").max(1);
            i += 2;
        } else if args[i] == "--fail-on-stall" {
            limits.fail_on_stall = true;
            i += 1;
        } else if args[i] == "--sweep-pins-only" && i + 1 < args.len() {
            sweep_pins_only = Some(args[i + 1].parse().expect("parse --sweep-pins-only"));
            i += 2;
        } else if args[i] == "--no-gpu" {
            gpu::set_enabled(false);
            i += 1;
        } else {
            eprintln!("Unknown arg: {}", args[i]);
            std::process::exit(2);
        }
    }

    let t0 = Instant::now();
    let _ = gpu::global();
    let board = model::BoardModel::load_auto(&board_path).expect("load board");
    let t_load = t0.elapsed();

    let routing_plan = match &plan_path {
        Some(p) => plan::RoutingPlan::load_file(p, &board).expect("load routing_plan.json"),
        None => plan::RoutingPlan::empty(board.nets.len()),
    };

    let tasks = clusters::build_net_tasks(&board);
    let mut grid = grid::RoutingGrid::build(&board);
    let t_grid = t0.elapsed();
    eprintln!(
        "[rroute] loaded {} nets, {} pads, {} tasks, {} corridors from blank board in {:.3}s (parse {:.3}s)",
        board.nets.len(),
        board.pads.len(),
        tasks.len(),
        routing_plan.corridors.len(),
        (t_grid - t_load).as_secs_f64(),
        t_load.as_secs_f64()
    );

    if let Some(n_cand) = sweep_pins_only {
        let eng = gpu::global().expect("--sweep-pins-only requires CUDA GPU");
        let (evals, ms) = eng
            .sweep_pin_swaps_gpu(&board, &grid, &routing_plan, &tasks, n_cand, 12)
            .expect("sweep_pin_swaps_gpu");
        eprintln!(
            "[rroute-gpu] swept {} pin-swap candidates x 12 PathFinder iters on {} in {:.1} ms:",
            evals.len(),
            eng.device_name,
            ms
        );
        for (rank, ev) in evals.iter().take(8).enumerate() {
            eprintln!(
                "  #{:2} cand={:2} ({:28}): unrouted={}, overlap_cells={}, total_cost={}",
                rank + 1,
                ev.candidate_id,
                ev.label,
                ev.unrouted,
                ev.overlap_cells,
                ev.total_cost
            );
        }
        return;
    }

    let live_emitter = live_json
        .as_ref()
        .map(|lj| std::sync::Arc::new(drc::LiveEmitter::new(&board, lj.clone())));
    limits.live = live_emitter.clone();

    let (routes, stuck_report) = solver::solve_board(&board, &mut grid, &tasks, &routing_plan, &limits);
    if limits.fail_on_stall {
        if let Some(ref rep) = stuck_report {
            eprintln!(
                "[rroute] exiting with status 3 (stalled: {}, unrouted={:?})",
                rep.reason, rep.unrouted_nets
            );
            std::process::exit(3);
        }
    }
    let t_solve = t0.elapsed();
    let incomplete: Vec<&str> = routes
        .iter()
        .filter(|r| !r.complete)
        .map(|r| board.net_name(r.net_id))
        .collect();
    eprintln!(
        "[rroute] solve finished in {:.3}s; incomplete ({}): {:?}",
        (t_solve - t_grid).as_secs_f64(),
        incomplete.len(),
        incomplete
    );

    let (raw_segs, pre_arcs, mut vias, locked_nets) = tidy::routes_to_segments(&board, &routes);
    let segs = tidy::tidy_segments(&board, raw_segs, &pre_arcs, &vias, &locked_nets);
    let (mut segs, mut arcs) =
        rubberband::rubberband_and_fit_arcs(&board, &grid, segs, &pre_arcs, &vias, &locked_nets);
    stitch::stitch_pour_islands(&board, &grid, &segs, &arcs, &mut vias, &[]);
    let power_polys = polygons::grow_power_polygons(&board, &grid, &mut segs, &mut arcs, &vias);
    stitch::stitch_pour_islands(&board, &grid, &segs, &arcs, &mut vias, &power_polys);
    tidy::tie_dangling_fixed_stubs(&board, &mut segs, &arcs, &vias);

    let t_post = t0.elapsed();
    eprintln!(
        "[rroute] post-processed -> {} segs, {} tangent arcs, {} vias, {} Voronoi power_polys in {:.3}s",
        segs.len(),
        arcs.len(),
        vias.len(),
        power_polys.len(),
        (t_post - t_solve).as_secs_f64()
    );

    if let Some(ref em) = live_emitter {
        em.emit_geometry(
            &board,
            &segs,
            &arcs,
            &vias,
            &power_polys,
            &routes,
            &[],
            drc::LiveMeta {
                stage: "post-process & polygons".into(),
                total_trials: limits.pf_trials,
                total_vias: vias.len(),
                ..Default::default()
            },
            false,
        );
    }

    let rules = dru_path
        .as_deref()
        .and_then(|p| drc::DruRules::from_file(p).ok());
    let (rep, filled) =
        drc::run_full_drc_with_pour(&board, &segs, &arcs, &vias, &power_polys, rules.as_ref());
    let drc_errs: Vec<String> = rep
        .violations
        .iter()
        .chain(rep.unconnected.iter())
        .map(|v| v.format_line())
        .collect();
    eprintln!(
        "[rroute] Rust GPU KiCad-parity DRC ({:.1} ms): {} violations, {} unconnected",
        rep.elapsed_ms,
        rep.violations.len(),
        rep.unconnected.len()
    );
    for e in drc_errs.iter().take(25) {
        eprintln!("  DRC: {e}");
    }

    drc::write_routes_py(&board, &segs, &arcs, &vias, &power_polys, &out_py)
        .expect("write routes.py");
    if let Some(opcb) = &out_pcb {
        if board_path.extension().and_then(|s| s.to_str()) == Some("kicad_pcb") {
            kicad_pcb::write_routed_kicad_pcb(
                &board_path,
                opcb,
                &board,
                &segs,
                &arcs,
                &vias,
                &power_polys,
                Some(&filled),
            )
            .expect("write routed kicad_pcb");
        }
    }
    if render_png.is_some() || detail_png.is_some() {
        render::render_board_images(
            &board,
            &segs,
            &arcs,
            &vias,
            &filled,
            render_png.as_deref(),
            detail_png.as_deref(),
        )
        .expect("render PNGs");
    }
    if render_svg.is_some() || detail_svg.is_some() {
        render::render_board_svgs(
            &board,
            &segs,
            &arcs,
            &vias,
            &filled,
            render_svg.as_deref(),
            detail_svg.as_deref(),
        )
        .expect("render SVGs");
    }
    if let Some(ref em) = live_emitter {
        em.emit_geometry(
            &board,
            &segs,
            &arcs,
            &vias,
            &power_polys,
            &routes,
            &drc_errs,
            drc::LiveMeta {
                stage: if drc_errs.is_empty() {
                    "done (DRC clean)".into()
                } else {
                    format!("done ({} drc)", drc_errs.len())
                },
                trial: limits.pf_trials,
                total_trials: limits.pf_trials,
                total_vias: vias.len(),
                done: true,
                ..Default::default()
            },
            true,
        );
    }
    eprintln!("[rroute] total elapsed: {:.3}s", t0.elapsed().as_secs_f64());
}
