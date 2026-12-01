use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use rayon::prelude::*;

use crate::geom::{
    dist, in_poly, octi_dir, pt_arc_dist, pt_poly_dist, pt_poly_signed_dist, pt_seg_dist,
    seg_arc_dist, seg_cross, seg_poly_dist, seg_seg_dist, BBox, Pt, SpatialGrid,
};
use crate::json::escape_json_str;
use crate::model::{
    ArcSeg, BoardModel, NetRole, PolyZone, Seg, Via, LAYERS, LAYER_IN1, LAYER_IN2, REG_CK_TRACKS,
    REG_CK_VIAS,
};
use crate::pour::FilledZones;
use crate::solver::NetRoute;

#[derive(Debug, Clone)]
pub struct DruRules {
    pub clearance: f64,
    pub track_width: f64,
    pub via_diameter: f64,
    pub via_drill: f64,
    pub annular_width: f64,
    pub hole_clearance: f64,
    pub edge_clearance: f64,
    pub power_track_width: f64,
    pub usb_track_width: f64,
    pub hv_clearance: f64,
}

impl Default for DruRules {
    fn default() -> Self {
        Self {
            clearance: 0.092,
            track_width: 0.092,
            via_diameter: 0.45,
            via_drill: 0.25,
            annular_width: 0.10,
            hole_clearance: 0.25,
            edge_clearance: 0.30,
            power_track_width: 0.12,
            usb_track_width: 0.12,
            hv_clearance: 0.40,
        }
    }
}

impl DruRules {
    pub fn from_file(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let mut r = Self::default();
        let mut rule_name = String::new();
        let extract_mm = |line: &str, key: &str| -> Option<f64> {
            let pat = format!("(constraint {key} ");
            if !line.contains(&pat) {
                return None;
            }
            if let Some(mpos) = line.find("(min ") {
                let rest = &line[mpos + 5..];
                if let Some(ep) = rest.find("mm") {
                    return rest[..ep].trim().parse::<f64>().ok();
                }
            }
            None
        };
        for raw in text.lines() {
            let line = raw.trim();
            if line.starts_with("(rule ") {
                if let Some(q1) = line.find('"') {
                    if let Some(q2) = line[q1 + 1..].find('"') {
                        rule_name = line[q1 + 1..q1 + 1 + q2].to_string();
                    }
                }
            }
            if rule_name.contains("baseline") {
                if let Some(v) = extract_mm(line, "clearance") { r.clearance = v; }
                if let Some(v) = extract_mm(line, "track_width") { r.track_width = v; }
                if let Some(v) = extract_mm(line, "via_diameter") { r.via_diameter = v; }
                if let Some(v) = extract_mm(line, "via_drill") { r.via_drill = v; }
                if let Some(v) = extract_mm(line, "annular_width") { r.annular_width = v; }
                if let Some(v) = extract_mm(line, "hole_clearance") { r.hole_clearance = v; }
                if let Some(v) = extract_mm(line, "edge_clearance") { r.edge_clearance = v; }
            } else if rule_name.contains("POWER") {
                if let Some(v) = extract_mm(line, "track_width") { r.power_track_width = v; }
            } else if rule_name.contains("USB") {
                if let Some(v) = extract_mm(line, "track_width") { r.usb_track_width = v; }
            } else if rule_name.contains("HV") {
                if let Some(v) = extract_mm(line, "clearance") { r.hv_clearance = v; }
            }
        }
        Ok(r)
    }
}

#[derive(Debug, Clone)]
pub struct DrcViolation {
    pub vtype: String,
    pub severity: String,
    pub desc: String,
    pub x: f64,
    pub y: f64,
}

impl DrcViolation {
    fn new(vtype: &str, severity: &str, desc: String, pt: Pt) -> Self {
        Self {
            vtype: vtype.to_string(),
            severity: severity.to_string(),
            desc,
            x: pt.x,
            y: pt.y,
        }
    }

    pub fn format_line(&self) -> String {
        format!("[{}] {} @ ({:.3},{:.3})", self.vtype, self.desc, self.x, self.y)
    }
}

#[derive(Debug, Clone)]
pub struct DrcReport {
    pub violations: Vec<DrcViolation>,
    pub unconnected: Vec<DrcViolation>,
    pub summary: BTreeMap<String, usize>,
    pub elapsed_ms: f64,
}

impl DrcReport {
    pub fn total_errors(&self) -> usize {
        self.violations.len() + self.unconnected.len()
    }
}

fn layer_from_str(s: &str) -> Option<usize> {
    match s {
        "F" | "F.Cu" => Some(0),
        "In1" | "In1.Cu" => Some(1),
        "In2" | "In2.Cu" => Some(2),
        "B" | "B.Cu" => Some(3),
        _ => None,
    }
}

fn arc_to_chords(p1: Pt, pm: Pt, p2: Pt, steps: usize) -> Vec<Pt> {
    let d = 2.0 * (p1.x * (pm.y - p2.y) + pm.x * (p2.y - p1.y) + p2.x * (p1.y - pm.y));
    if d.abs() < 1e-9 {
        return vec![p1, p2];
    }
    let a2 = p1.x * p1.x + p1.y * p1.y;
    let b2 = pm.x * pm.x + pm.y * pm.y;
    let c2 = p2.x * p2.x + p2.y * p2.y;
    let ux = (a2 * (pm.y - p2.y) + b2 * (p2.y - p1.y) + c2 * (p1.y - pm.y)) / d;
    let uy = (a2 * (p2.x - pm.x) + b2 * (p1.x - p2.x) + c2 * (pm.x - p1.x)) / d;
    let r = (p1.x - ux).hypot(p1.y - uy);
    let a0 = (p1.y - uy).atan2(p1.x - ux);
    let am = (pm.y - uy).atan2(pm.x - ux);
    let a1 = (p2.y - uy).atan2(p2.x - ux);
    let norm = |mut t: f64| {
        let two_pi = 2.0 * std::f64::consts::PI;
        while t < a0 { t += two_pi; }
        while t >= a0 + two_pi { t -= two_pi; }
        t
    };
    let am_n = norm(am);
    let mut a1_n = norm(a1);
    if am_n > a1_n {
        a1_n -= 2.0 * std::f64::consts::PI;
    }
    (0..=steps)
        .map(|k| {
            let t = a0 + (a1_n - a0) * (k as f64) / (steps as f64);
            Pt::new(ux + r * t.cos(), uy + r * t.sin())
        })
        .collect()
}

#[derive(Debug, Clone)]
enum PyToken {
    Str(String),
    Num(f64),
}

fn parse_tuple_list(section: &str) -> Vec<Vec<PyToken>> {
    let bytes = section.as_bytes();
    let n = bytes.len();
    let mut rows = Vec::new();
    let mut i = 0usize;
    while i < n && bytes[i] != b'[' {
        i += 1;
    }
    if i >= n {
        return rows;
    }
    i += 1;
    let mut depth = 1i32;
    let mut cur_row: Option<Vec<PyToken>> = None;
    while i < n && depth > 0 {
        let b = bytes[i];
        if b == b'#' {
            while i < n && bytes[i] != b'\n' { i += 1; }
            continue;
        }
        if b == b'[' {
            depth += 1;
            i += 1;
        } else if b == b']' {
            depth -= 1;
            i += 1;
        } else if b == b'(' {
            cur_row = Some(Vec::new());
            i += 1;
        } else if b == b')' {
            if let Some(r) = cur_row.take() {
                rows.push(r);
            }
            i += 1;
        } else if b == b'\'' || b == b'"' {
            let quote = b;
            i += 1;
            let mut s = String::new();
            while i < n && bytes[i] != quote {
                if bytes[i] == b'\\' && i + 1 < n {
                    i += 1;
                }
                s.push(bytes[i] as char);
                i += 1;
            }
            i += 1;
            if let Some(ref mut r) = cur_row {
                r.push(PyToken::Str(s));
            }
        } else if b.is_ascii_digit() || b == b'-' || b == b'+' {
            let st = i;
            i += 1;
            while i < n && (bytes[i].is_ascii_digit() || bytes[i] == b'.' || bytes[i] == b'e' || bytes[i] == b'E' || bytes[i] == b'-' || bytes[i] == b'+') {
                i += 1;
            }
            if let Ok(v) = section[st..i].parse::<f64>() {
                if let Some(ref mut r) = cur_row {
                    r.push(PyToken::Num(v));
                }
            }
        } else {
            i += 1;
        }
    }
    rows
}

/// Pure-Rust loader for `hw/routes.py` (`SEGMENTS`, `ARCS`, `VIAS`, `POWER_POLYGONS`).
pub fn load_routes_py(
    board: &BoardModel,
    path: &Path,
) -> Result<(Vec<Seg>, Vec<ArcSeg>, Vec<Via>, Vec<PolyZone>), String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut segs = Vec::new();
    let mut arcs = Vec::new();
    let mut vias = Vec::new();
    let mut power_polys = Vec::new();

    if let Some(pos) = text.find("SEGMENTS =") {
        for row in parse_tuple_list(&text[pos..]) {
            if row.len() >= 7 {
                if let (PyToken::Str(net), PyToken::Str(lay), PyToken::Num(w), PyToken::Num(x1), PyToken::Num(y1), PyToken::Num(x2), PyToken::Num(y2)) =
                    (&row[0], &row[1], &row[2], &row[3], &row[4], &row[5], &row[6])
                {
                    if let (Some(&nid), Some(l)) = (board.net_by_name.get(net.as_str()), layer_from_str(lay)) {
                        segs.push(Seg {
                            net_id: nid,
                            layer: l,
                            width: *w,
                            a: Pt::new(*x1, *y1),
                            b: Pt::new(*x2, *y2),
                            fixed: false,
                        });
                    }
                }
            }
        }
    }
    if let Some(pos) = text.find("ARCS =") {
        for row in parse_tuple_list(&text[pos..]) {
            if row.len() >= 9 {
                if let (PyToken::Str(net), PyToken::Str(lay), PyToken::Num(w), PyToken::Num(x1), PyToken::Num(y1), PyToken::Num(xm), PyToken::Num(ym), PyToken::Num(x2), PyToken::Num(y2)) =
                    (&row[0], &row[1], &row[2], &row[3], &row[4], &row[5], &row[6], &row[7], &row[8])
                {
                    if let (Some(&nid), Some(l)) = (board.net_by_name.get(net.as_str()), layer_from_str(lay)) {
                        arcs.push(ArcSeg {
                            net_id: nid,
                            layer: l,
                            width: *w,
                            start: Pt::new(*x1, *y1),
                            mid: Pt::new(*xm, *ym),
                            end: Pt::new(*x2, *y2),
                            fixed: false,
                        });
                    }
                }
            }
        }
    }
    if let Some(pos) = text.find("VIAS =") {
        for row in parse_tuple_list(&text[pos..]) {
            if row.len() >= 5 {
                if let (PyToken::Str(net), PyToken::Num(x), PyToken::Num(y), PyToken::Num(sz), PyToken::Num(dr)) =
                    (&row[0], &row[1], &row[2], &row[3], &row[4])
                {
                    if let Some(&nid) = board.net_by_name.get(net.as_str()) {
                        vias.push(Via {
                            net_id: nid,
                            xy: Pt::new(*x, *y),
                            size: *sz,
                            drill: *dr,
                            fixed: false,
                        });
                    }
                }
            }
        }
    }
    if let Some(pos) = text.find("POWER_POLYGONS =") {
        power_polys = parse_power_polygons(board, &text[pos..]);
    }
    let _ = arc_to_chords;
    Ok((segs, arcs, vias, power_polys))
}

fn parse_power_polygons(board: &BoardModel, section: &str) -> Vec<PolyZone> {
    let mut out = Vec::new();
    let bytes = section.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;
    while i < n && bytes[i] != b'[' {
        i += 1;
    }
    if i >= n {
        return out;
    }
    i += 1;
    let mut idx = 0usize;
    while i < n {
        if bytes[i] == b']' {
            break;
        }
        if bytes[i] == b'(' {
            // Scan one outer tuple `(net, layer, prio, clr, min_thk, [(x,y), ...])`
            let mut depth = 1i32;
            let start = i;
            i += 1;
            let mut in_s = false;
            while i < n && depth > 0 {
                if bytes[i] == b'\'' || bytes[i] == b'"' {
                    in_s = !in_s;
                } else if !in_s {
                    if bytes[i] == b'(' { depth += 1; }
                    else if bytes[i] == b')' { depth -= 1; }
                }
                i += 1;
            }
            let tup = &section[start..i];
            if let Some(pts_start) = tup.find('[') {
                let head_slice = tup[..pts_start].trim().trim_end_matches(',');
                let head_rows = parse_tuple_list(&format!("[{}]", if head_slice.ends_with(')') { head_slice.to_string() } else { format!("{head_slice})") }));
                let pts_rows = parse_tuple_list(&tup[pts_start..]);
                if let Some(head) = head_rows.first() {
                    if head.len() >= 5 {
                        if let (
                            PyToken::Str(net),
                            PyToken::Str(lay),
                            PyToken::Num(prio),
                            PyToken::Num(clr),
                            PyToken::Num(mth),
                        ) = (&head[0], &head[1], &head[2], &head[3], &head[4])
                        {
                            if let (Some(&nid), Some(l)) = (board.net_by_name.get(net.as_str()), layer_from_str(lay)) {
                                let mut outline = Vec::with_capacity(pts_rows.len());
                                for pr in pts_rows {
                                    if pr.len() >= 2 {
                                        if let (PyToken::Num(x), PyToken::Num(y)) = (&pr[0], &pr[1]) {
                                            outline.push(Pt::new(*x, *y));
                                        }
                                    }
                                }
                                if outline.len() >= 3 {
                                    idx += 1;
                                    out.push(PolyZone {
                                        name: format!("rroute_rail_{}_{}", net, idx),
                                        net_id: nid,
                                        layer: l,
                                        priority: *prio as i32,
                                        clearance: *clr,
                                        min_thickness: *mth,
                                        outline,
                                        filled: Vec::new(),
                                    });
                                }
                            }
                        }
                    }
                }
            }
        } else {
            i += 1;
        }
    }
    out
}

struct Dsu(Vec<usize>);
impl Dsu {
    fn new(n: usize) -> Self { Self((0..n).collect()) }
    fn find(&mut self, mut x: usize) -> usize {
        while self.0[x] != x {
            self.0[x] = self.0[self.0[x]];
            x = self.0[x];
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb { self.0[rb] = ra; }
    }
}

pub fn run_full_drc(
    board: &BoardModel,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
    power_polys: &[PolyZone],
    rules: Option<&DruRules>,
) -> DrcReport {
    run_full_drc_with_pour(board, segs, arcs, vias, power_polys, rules).0
}

pub fn run_full_drc_with_pour(
    board: &BoardModel,
    segs_raw: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
    power_polys: &[PolyZone],
    rules: Option<&DruRules>,
) -> (DrcReport, FilledZones) {
    let t0 = Instant::now();
    let dru = rules.cloned().unwrap_or_default();
    let base_clr = dru.clearance.max(0.100);

    // Flatten Segs + ArcSeg chords into unified segment array for clearance, crossing, dangling & DSU checks
    let arc_geoms: Vec<Option<(Pt, f64, f64, f64)>> = arcs.iter().map(|a| a.circle_geom()).collect();
    let mut all_segs: Vec<Seg> = Vec::with_capacity(segs_raw.len() + arcs.len() * 12);
    let mut seg_parent: Vec<isize> = Vec::with_capacity(segs_raw.len() + arcs.len() * 12);
    let mut seg_sub_sweep: Vec<(f64, f64)> = Vec::with_capacity(segs_raw.len() + arcs.len() * 12);
    let mut check_a: Vec<bool> = Vec::with_capacity(segs_raw.len() + arcs.len() * 12);
    let mut check_b: Vec<bool> = Vec::with_capacity(segs_raw.len() + arcs.len() * 12);
    for s in segs_raw {
        all_segs.push(s.clone());
        seg_parent.push(-1);
        seg_sub_sweep.push((0.0, 0.0));
        check_a.push(true);
        check_b.push(true);
    }
    for (ai, a) in arcs.iter().enumerate() {
        let chords = a.to_chords(0.08);
        let nc = chords.len().saturating_sub(1);
        let g = arc_geoms[ai];
        for (ci, w) in chords.windows(2).enumerate() {
            all_segs.push(Seg {
                net_id: a.net_id,
                layer: a.layer,
                width: a.width,
                a: w[0],
                b: w[1],
                fixed: a.fixed,
            });
            seg_parent.push(ai as isize);
            if let Some((_, _, a0, a1)) = g {
                let f0 = (ci as f64) / (nc.max(1) as f64);
                let f1 = ((ci + 1) as f64) / (nc.max(1) as f64);
                seg_sub_sweep.push((a0 + (a1 - a0) * f0, a0 + (a1 - a0) * f1));
            } else {
                seg_sub_sweep.push((0.0, 0.0));
            }
            check_a.push(ci == 0);
            check_b.push(ci + 1 == nc);
        }
    }
    let segs: &[Seg] = &all_segs;

    let mut seg_grids = [
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
    ];
    for (i, s) in segs.iter().enumerate() {
        seg_grids[s.layer].insert(i, BBox::from_pts(&[s.a, s.b]).expanded(s.width * 0.5));
    }
    let mut via_grid = SpatialGrid::new(1.0);
    for (i, v) in vias.iter().enumerate() {
        via_grid.insert(i, BBox::from_pts(&[v.xy]).expanded(0.45));
    }

    let filled = FilledZones::compute(board, segs_raw, arcs, vias, power_polys);

    let mut violations: Vec<DrcViolation> = (0..segs.len())
        .into_par_iter()
        .flat_map_iter(|i| {
            let s = &segs[i];
            let my_parent = seg_parent[i];
            let mut local = Vec::new();
            let hw = s.width * 0.5;
            let net = &board.nets[s.net_id];

            if s.layer == LAYER_IN1 {
                local.push(DrcViolation::new(
                    "routing_guide",
                    "error",
                    format!("In1.Cu track on {}", net.name),
                    s.a,
                ));
            }
            if !s.fixed {
                let mut min_w = dru.track_width;
                if net.netclass == "POWER" { min_w = min_w.max(dru.power_track_width); }
                if net.netclass == "USB" { min_w = min_w.max(dru.usb_track_width); }
                if s.width + 1e-4 < min_w {
                    local.push(DrcViolation::new(
                        "track_width",
                        "error",
                        format!("Track {} width {:.3} < {:.3}", net.name, s.width, min_w),
                        s.a,
                    ));
                }
            }

            // Edge clearance along segment
            if !s.fixed {
                let len = dist(s.a, s.b);
                let steps = ((len / 0.1).ceil() as usize).max(2);
                for k in 0..=steps {
                    let t = (k as f64) / (steps as f64);
                    let q = Pt::new(s.a.x + (s.b.x - s.a.x) * t, s.a.y + (s.b.y - s.a.y) * t);
                    let mut ed = f64::NEG_INFINITY;
                    for ep in &board.edge {
                        ed = ed.max(pt_poly_signed_dist(q, ep));
                    }
                    if ed - hw < dru.edge_clearance - 2e-3 {
                        local.push(DrcViolation::new(
                            "copper_edge_clearance",
                            "error",
                            format!("Track {} edge clearance {:.3} < {:.3}", net.name, ed - hw, dru.edge_clearance),
                            q,
                        ));
                        break;
                    }
                }
            }

            // Keepout rule areas
            if !s.fixed {
                for area in &board.areas {
                    if area.no_tracks && area.layers[s.layer] {
                        for poly in &area.polys {
                            if seg_poly_dist(s.a, s.b, poly) < hw - 1e-3 {
                                local.push(DrcViolation::new(
                                    "items_not_allowed",
                                    "error",
                                    format!("Track {} in rule area '{}'", net.name, area.name),
                                    s.a,
                                ));
                                break;
                            }
                        }
                    }
                }
                if (s.a.x < 30.7 || s.b.x < 30.7) && !net.is_nose_ok {
                    local.push(DrcViolation::new(
                        "routing_guide",
                        "error",
                        format!("Non-nose net {} on nose", net.name),
                        s.a,
                    ));
                }
                if (s.layer == LAYER_IN1 || s.layer == LAYER_IN2)
                    && matches!(
                        net.role,
                        NetRole::HvInput | NetRole::Crystal | NetRole::UsbMcuPair | NetRole::UsbConnPair | NetRole::AdcBus
                    )
                {
                    local.push(DrcViolation::new(
                        "routing_guide",
                        "error",
                        format!("Fast net {} on {}", net.name, LAYERS[s.layer]),
                        s.a,
                    ));
                }
            }

            let bb = BBox::from_pts(&[s.a, s.b]).expanded(hw + 0.50);
            let mut cand = Vec::new();
            let mut seen_s = vec![0u32; segs.len()];
            let mut seen_p = vec![0u32; board.pads.len()];
            let mut seen_v = vec![0u32; vias.len()];

            // Track vs foreign tracks
            seg_grids[s.layer].query_bbox(bb, &mut cand, &mut seen_s, 1);
            for &j in &cand {
                if j <= i { continue; }
                if my_parent >= 0 && seg_parent[j] == my_parent { continue; }
                let o = &segs[j];
                if o.net_id == s.net_id { continue; }
                if seg_cross(s.a, s.b, o.a, o.b) {
                    local.push(DrcViolation::new(
                        "tracks_crossing",
                        "error",
                        format!("Tracks crossing {} vs {} on {}", net.name, board.net_name(o.net_id), LAYERS[s.layer]),
                        s.a,
                    ));
                }
                let clr = if net.is_hv || board.nets[o.net_id].is_hv {
                    dru.hv_clearance
                } else {
                    base_clr
                };
                let d = if my_parent >= 0 && seg_parent[j] < 0 {
                    if let Some((c, r, _, _)) = arc_geoms[my_parent as usize] {
                        let (sa0, sa1) = seg_sub_sweep[i];
                        seg_arc_dist(o.a, o.b, c, r, sa0, sa1, s.a, s.b)
                    } else {
                        seg_seg_dist(s.a, s.b, o.a, o.b)
                    }
                } else if seg_parent[j] >= 0 && my_parent < 0 {
                    if let Some((c, r, _, _)) = arc_geoms[seg_parent[j] as usize] {
                        let (sa0, sa1) = seg_sub_sweep[j];
                        seg_arc_dist(s.a, s.b, c, r, sa0, sa1, o.a, o.b)
                    } else {
                        seg_seg_dist(s.a, s.b, o.a, o.b)
                    }
                } else if my_parent >= 0 && seg_parent[j] >= 0 {
                    let mut md = seg_seg_dist(s.a, s.b, o.a, o.b);
                    if let Some((c, r, _, _)) = arc_geoms[seg_parent[j] as usize] {
                        let (sa0, sa1) = seg_sub_sweep[j];
                        md = md.min(seg_arc_dist(s.a, s.b, c, r, sa0, sa1, o.a, o.b));
                    }
                    md
                } else {
                    seg_seg_dist(s.a, s.b, o.a, o.b)
                };
                let gap = d - hw - o.width * 0.5;
                if gap < -1e-3 {
                    local.push(DrcViolation::new(
                        "shorting_items",
                        "error",
                        format!("Items shorting {} vs {} on {} ({:.3})", net.name, board.net_name(o.net_id), LAYERS[s.layer], gap),
                        s.a,
                    ));
                } else if gap < clr - 2e-3 {
                    local.push(DrcViolation::new(
                        "clearance",
                        "error",
                        format!("Clearance {} vs {} on {} ({:.3} < {:.3})", net.name, board.net_name(o.net_id), LAYERS[s.layer], gap, clr),
                        s.a,
                    ));
                }
            }

            // Track vs foreign pads
            if !s.fixed {
                board.pad_grid[s.layer].query_bbox(bb, &mut cand, &mut seen_p, 1);
                for &pid in &cand {
                    let p = &board.pads[pid];
                    if p.net_id == s.net_id || !bb.overlaps(&p.bbox) { continue; }
                    let d = if my_parent >= 0 {
                        if let Some((c, r, _, _)) = arc_geoms[my_parent as usize] {
                            let (sa0, sa1) = seg_sub_sweep[i];
                            if in_poly(s.a, &p.poly) || in_poly(s.b, &p.poly) {
                                0.0
                            } else {
                                let np = p.poly.len();
                                let mut md = pt_arc_dist(p.center, c, r, sa0, sa1, s.a, s.b);
                                for k in 0..np {
                                    md = md.min(seg_arc_dist(p.poly[k], p.poly[(k + 1) % np], c, r, sa0, sa1, s.a, s.b));
                                }
                                md
                            }
                        } else {
                            seg_poly_dist(s.a, s.b, &p.poly)
                        }
                    } else {
                        seg_poly_dist(s.a, s.b, &p.poly)
                    };
                    let clr = if net.is_hv || board.nets[p.net_id].is_hv {
                        dru.hv_clearance
                    } else {
                        base_clr.max(p.clr)
                    };
                    let gap = d - hw;
                    if gap < clr - 2e-3 {
                        local.push(DrcViolation::new(
                            "clearance",
                            "error",
                            format!("Clearance {} vs {}.{} ({:.3} < {:.3})", net.name, p.ref_name, p.pad_num, gap, clr),
                            s.a,
                        ));
                    }
                }
            }

            // Track vs foreign vias & holes
            via_grid.query_bbox(bb, &mut cand, &mut seen_v, 1);
            for &vid in &cand {
                let v = &vias[vid];
                if v.net_id == s.net_id { continue; }
                let d = if my_parent >= 0 {
                    if let Some((c, r, _, _)) = arc_geoms[my_parent as usize] {
                        let (sa0, sa1) = seg_sub_sweep[i];
                        pt_arc_dist(v.xy, c, r, sa0, sa1, s.a, s.b)
                    } else {
                        pt_seg_dist(v.xy, s.a, s.b)
                    }
                } else {
                    pt_seg_dist(v.xy, s.a, s.b)
                };
                let hole_gap = d - hw - v.drill * 0.5;
                let clr = if net.is_hv || board.nets[v.net_id].is_hv { dru.hv_clearance } else { base_clr };
                let pad_gap = d - hw - v.size * 0.5;
                if hole_gap < dru.hole_clearance - 2e-3 {
                    local.push(DrcViolation::new(
                        "hole_clearance",
                        "error",
                        format!("Hole clearance {} vs via {} ({:.3} < {:.3})", net.name, board.net_name(v.net_id), hole_gap, dru.hole_clearance),
                        v.xy,
                    ));
                } else if pad_gap < clr - 2e-3 {
                    local.push(DrcViolation::new(
                        "clearance",
                        "error",
                        format!("Clearance {} vs via {} ({:.3} < {:.3})", net.name, board.net_name(v.net_id), pad_gap, clr),
                        v.xy,
                    ));
                }
            }
            if !s.fixed {
                for h in &board.holes {
                    if !h.npth && h.net_id == Some(s.net_id) { continue; }
                    let hole_gap = if my_parent >= 0 {
                        if let Some((c, r, _, _)) = arc_geoms[my_parent as usize] {
                            let (sa0, sa1) = seg_sub_sweep[i];
                            h.dist_from_arc(c, r, sa0, sa1, s.a, s.b)
                        } else {
                            h.dist_from_seg(s.a, s.b)
                        }
                    } else {
                        h.dist_from_seg(s.a, s.b)
                    } - hw;
                    let req = if h.npth { dru.hole_clearance.max(0.25) } else { dru.hole_clearance };
                    if hole_gap < req - 2e-3 {
                        local.push(DrcViolation::new(
                            "hole_clearance",
                            "error",
                            format!("Hole clearance {} vs {} ({:.3} < {:.3})", net.name, h.ref_name, hole_gap, req),
                            h.xy,
                        ));
                    }
                }
            }

            // Track dangling endpoint checks
            if !s.fixed {
                for (ep_idx, &(ep, chk)) in [(s.a, check_a[i]), (s.b, check_b[i])].iter().enumerate() {
                    if !chk { continue; }
                    let est = 2u32 + ep_idx as u32;
                    let mut connected = false;
                    // Touching same-net segment (endpoint or body) on same layer
                    let ebb = BBox::from_pts(&[ep]).expanded(hw + 0.5);
                    seg_grids[s.layer].query_bbox(ebb, &mut cand, &mut seen_s, est);
                    for &j in &cand {
                        if j == i { continue; }
                        if my_parent >= 0 && seg_parent[j] == my_parent { continue; }
                        let o = &segs[j];
                        if o.net_id == s.net_id && pt_seg_dist(ep, o.a, o.b) <= (hw + o.width * 0.5) + 0.015 {
                            connected = true;
                            break;
                        }
                    }
                    if !connected {
                        board.pad_grid[s.layer].query_bbox(ebb, &mut cand, &mut seen_p, est);
                        for &pid in &cand {
                            let p = &board.pads[pid];
                            if p.net_id == s.net_id && pt_poly_dist(ep, &p.poly) <= hw + 0.02 {
                                connected = true;
                                break;
                            }
                        }
                    }
                    if !connected {
                        via_grid.query_bbox(ebb, &mut cand, &mut seen_v, est);
                        for &vid in &cand {
                            let v = &vias[vid];
                            if v.net_id == s.net_id && dist(ep, v.xy) <= v.size * 0.5 + hw + 0.02 {
                                connected = true;
                                break;
                            }
                        }
                    }
                    if !connected && filled.island_at(s.layer, ep) >= 0 {
                        let isl = filled.island_at(s.layer, ep) as usize;
                        if filled.island_nets[isl] == s.net_id {
                            connected = true;
                        }
                    }
                    if !connected {
                        local.push(DrcViolation::new(
                            "track_dangling",
                            "error",
                            format!("Track {} on {} has unconnected end", net.name, LAYERS[s.layer]),
                            ep,
                        ));
                        break;
                    }
                }
            }
            local
        })
        .collect();

    // Via checks (size, drill, annular ring, edge, keepouts, SMD pad, via-via, via-hole, via-pad, via_dangling)
    let smd_pads: Vec<&crate::model::Pad> = board.pads.iter().filter(|p| !p.pth && !p.is_thermal_ep).collect();
    for (i, v) in vias.iter().enumerate() {
        let vnet = board.net_name(v.net_id);
        let vr = v.size * 0.5;
        let dr = v.drill * 0.5;
        if !v.fixed {
            if v.size + 1e-4 < dru.via_diameter {
                violations.push(DrcViolation::new("via_diameter", "error", format!("Via {} size {:.3} < {:.3}", vnet, v.size, dru.via_diameter), v.xy));
            }
            if v.drill + 1e-4 < dru.via_drill {
                violations.push(DrcViolation::new("via_drill", "error", format!("Via {} drill {:.3} < {:.3}", vnet, v.drill, dru.via_drill), v.xy));
            }
            if vr - dr + 1e-4 < dru.annular_width {
                violations.push(DrcViolation::new("annular_width", "error", format!("Via {} annular {:.3} < {:.3}", vnet, vr - dr, dru.annular_width), v.xy));
            }
            for area in &board.areas {
                if area.no_vias {
                    for poly in &area.polys {
                        if pt_poly_dist(v.xy, poly) < vr - 1e-3 {
                            violations.push(DrcViolation::new(
                                "items_not_allowed",
                                "error",
                                format!("Via {} in rule area '{}'", vnet, area.name),
                                v.xy,
                            ));
                            break;
                        }
                    }
                }
            }
            for p in &smd_pads {
                if v.xy.x >= p.bbox.x0 && v.xy.x <= p.bbox.x1 && v.xy.y >= p.bbox.y0 && v.xy.y <= p.bbox.y1 && in_poly(v.xy, &p.poly) {
                    violations.push(DrcViolation::new(
                        "routing_guide",
                        "error",
                        format!("Via {} inside SMD pad {}.{}", vnet, p.ref_name, p.pad_num),
                        v.xy,
                    ));
                    break;
                }
            }
            let mut inside_edge = false;
            for ep in &board.edge {
                if pt_poly_signed_dist(v.xy, ep) >= dru.edge_clearance + vr - 2e-3 {
                    inside_edge = true;
                    break;
                }
            }
            if !inside_edge {
                violations.push(DrcViolation::new("copper_edge_clearance", "error", format!("Via {} edge clearance", vnet), v.xy));
            }
        }

        // Foreign pads on all 4 layers
        for layer in 0..4 {
            for p in &board.pads {
                if p.layer != layer || p.net_id == v.net_id { continue; }
                if (v.xy.x - p.center.x).abs() > 3.0 && !BBox::from_pts(&[v.xy]).expanded(vr + 0.5).overlaps(&p.bbox) {
                    continue;
                }
                let d = pt_poly_dist(v.xy, &p.poly);
                let clr = if board.nets[v.net_id].is_hv || board.nets[p.net_id].is_hv { dru.hv_clearance } else { base_clr.max(p.clr) };
                if d - dr < dru.hole_clearance - 2e-3 {
                    violations.push(DrcViolation::new("hole_clearance", "error", format!("Via {} hole clearance vs {}.{}", vnet, p.ref_name, p.pad_num), v.xy));
                } else if d - vr < clr - 2e-3 {
                    violations.push(DrcViolation::new("clearance", "error", format!("Via {} pad clearance vs {}.{} ({:.3} < {:.3})", vnet, p.ref_name, p.pad_num, d - vr, clr), v.xy));
                }
            }
        }

        for (j, o) in vias.iter().enumerate() {
            if j <= i { continue; }
            let d = dist(v.xy, o.xy);
            let hole_gap = d - dr - o.drill * 0.5;
            if hole_gap < dru.hole_clearance - 2e-3 {
                violations.push(DrcViolation::new("hole_to_hole", "error", format!("Hole-to-hole {} vs {} ({:.3} < {:.3})", vnet, board.net_name(o.net_id), hole_gap, dru.hole_clearance), v.xy));
            } else if v.net_id != o.net_id {
                let h_pad_gap = d - dr - o.size * 0.5;
                let clr = if board.nets[v.net_id].is_hv || board.nets[o.net_id].is_hv { dru.hv_clearance } else { base_clr };
                let p_pad_gap = d - vr - o.size * 0.5;
                if h_pad_gap < dru.hole_clearance - 2e-3 {
                    violations.push(DrcViolation::new("hole_clearance", "error", format!("Via {} hole clearance vs via {} ({:.3})", vnet, board.net_name(o.net_id), h_pad_gap), v.xy));
                } else if p_pad_gap < clr - 2e-3 {
                    violations.push(DrcViolation::new("clearance", "error", format!("Via {} clearance vs via {} ({:.3})", vnet, board.net_name(o.net_id), p_pad_gap), v.xy));
                }
            }
        }
        for h in &board.holes {
            let d_hole = h.dist_from_pt(v.xy);
            let hole_gap = d_hole - dr;
            if hole_gap < dru.hole_clearance - 2e-3 {
                violations.push(DrcViolation::new("hole_to_hole", "error", format!("Via {} hole-to-hole vs {}", vnet, h.ref_name), v.xy));
            }
            if (h.npth || h.net_id != Some(v.net_id)) && (d_hole - vr < dru.hole_clearance - 2e-3) {
                violations.push(DrcViolation::new("hole_clearance", "error", format!("Via {} pad hole clearance vs {}", vnet, h.ref_name), v.xy));
            }
        }

        // via_dangling: connected on >= 2 layers
        let mut conn_layers = 0usize;
        for layer in 0..4 {
            let mut hit = filled.island_at(layer, v.xy) >= 0
                && filled.island_nets[filled.island_at(layer, v.xy) as usize] == v.net_id;
            if !hit {
                hit = segs.iter().any(|s| s.layer == layer && s.net_id == v.net_id && pt_seg_dist(v.xy, s.a, s.b) <= vr + s.width * 0.5 + 0.02);
            }
            if !hit {
                hit = board.pads.iter().any(|p| p.layer == layer && p.net_id == v.net_id && pt_poly_dist(v.xy, &p.poly) <= vr + 0.02);
            }
            if hit {
                conn_layers += 1;
            }
        }
        if conn_layers < 2 {
            violations.push(DrcViolation::new("via_dangling", "error", format!("Via {} connected on only {} layer(s)", vnet, conn_layers), v.xy));
        }
    }

    // In2.Cu slow jumper <= 8.0 mm check
    let mut in2_by_net: HashMap<usize, Vec<usize>> = HashMap::new();
    for (idx, s) in segs.iter().enumerate() {
        if s.layer == LAYER_IN2 {
            let n = &board.nets[s.net_id];
            if !n.is_supply_plane && n.role != NetRole::UnusedNc {
                in2_by_net.entry(s.net_id).or_default().push(idx);
            }
        }
    }
    for (nid, idxs) in in2_by_net {
        let mut adj: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        let pkey = |p: Pt| ((p.x * 1000.0).round() as i64, (p.y * 1000.0).round() as i64);
        for &si in &idxs {
            adj.entry(pkey(segs[si].a)).or_default().push(si);
            adj.entry(pkey(segs[si].b)).or_default().push(si);
        }
        let mut seen = HashSet::new();
        for &si in &idxs {
            if !seen.insert(si) { continue; }
            let mut st = vec![si];
            let mut tot = 0.0;
            while let Some(cur) = st.pop() {
                tot += dist(segs[cur].a, segs[cur].b);
                for pt in [segs[cur].a, segs[cur].b] {
                    if let Some(nbrs) = adj.get(&pkey(pt)) {
                        for &nb in nbrs {
                            if seen.insert(nb) { st.push(nb); }
                        }
                    }
                }
            }
            if tot > 8.05 {
                violations.push(DrcViolation::new(
                    "routing_guide",
                    "error",
                    format!("In2.Cu jumper {} len {:.2} > 8.00 mm", board.net_name(nid), tot),
                    segs[si].a,
                ));
            }
        }
    }

    // Power polygon checks (nose rule + board edge clearance)
    for pz in power_polys {
        let nn = board.net_name(pz.net_id);
        if pz.outline.iter().any(|p| p.x < 30.7) && !board.nets[pz.net_id].is_nose_ok {
            violations.push(DrcViolation::new(
                "routing_guide",
                "error",
                format!("Power polygon {} on nose", pz.name),
                pz.outline[0],
            ));
        }
        for &p in &pz.outline {
            let mut ed = f64::NEG_INFINITY;
            for ep in &board.edge {
                ed = ed.max(pt_poly_signed_dist(p, ep));
            }
            if ed < dru.edge_clearance - 0.02 {
                violations.push(DrcViolation::new(
                    "copper_edge_clearance",
                    "error",
                    format!("Power polygon {} ({}) edge clearance {:.3}", pz.name, nn, ed),
                    p,
                ));
                break;
            }
        }
    }

    // CellKeeper regulator_ck fixed copper preservation check
    for &(rnet, rlay, rw, x1, y1, x2, y2) in REG_CK_TRACKS {
        let lay_i = match rlay { "F" => 0, "B" => 3, "In1" => 1, _ => 2 };
        let pa = Pt::new(board.ux + x1, board.uy + y1);
        let pb = Pt::new(board.ux + x2, board.uy + y2);
        let found = segs_raw.iter().any(|s| {
            board.net_name(s.net_id) == rnet
                && s.layer == lay_i
                && (s.width - rw).abs() < 0.005
                && ((dist(s.a, pa) < 0.003 && dist(s.b, pb) < 0.003)
                    || (dist(s.a, pb) < 0.003 && dist(s.b, pa) < 0.003))
        });
        if !found {
            violations.push(DrcViolation::new(
                "routing_guide",
                "error",
                format!("Missing regulator_ck track {} on {}", rnet, rlay),
                pa,
            ));
        }
    }
    for &(rnet, vx, vy) in REG_CK_VIAS {
        let vp = Pt::new(board.ux + vx, board.uy + vy);
        if !vias.iter().any(|v| board.net_name(v.net_id) == rnet && dist(v.xy, vp) < 0.003) {
            violations.push(DrcViolation::new(
                "routing_guide",
                "error",
                format!("Missing regulator_ck via {}", rnet),
                vp,
            ));
        }
    }

    // Unconnected items via 4-layer DSU + FilledZones
    let unconnected = check_unconnected(board, segs, vias, &filled, &seg_grids, &via_grid);

    let mut summary = BTreeMap::new();
    for v in &violations {
        *summary.entry(v.vtype.clone()).or_default() += 1;
    }
    if !unconnected.is_empty() {
        summary.insert("unconnected_items".to_string(), unconnected.len());
    }

    (
        DrcReport {
            violations,
            unconnected,
            summary,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        },
        filled,
    )
}

fn check_unconnected(
    board: &BoardModel,
    segs: &[Seg],
    vias: &[Via],
    filled: &FilledZones,
    seg_grids: &[SpatialGrid; 4],
    via_grid: &SpatialGrid,
) -> Vec<DrcViolation> {
    let mut out = Vec::new();
    let mut pads_by_net: Vec<Vec<usize>> = vec![Vec::new(); board.nets.len()];
    for (pi, p) in board.pads.iter().enumerate() {
        pads_by_net[p.net_id].push(pi);
    }
    let mut segs_by_net: Vec<Vec<usize>> = vec![Vec::new(); board.nets.len()];
    for (si, s) in segs.iter().enumerate() {
        segs_by_net[s.net_id].push(si);
    }
    let mut vias_by_net: Vec<Vec<usize>> = vec![Vec::new(); board.nets.len()];
    for (vi, v) in vias.iter().enumerate() {
        vias_by_net[v.net_id].push(vi);
    }
    let mut isls_by_net: Vec<Vec<usize>> = vec![Vec::new(); board.nets.len()];
    for (ii, &nid) in filled.island_nets.iter().enumerate() {
        isls_by_net[nid].push(ii);
    }

    // Map global island index -> local index inside net
    let mut isl_local = vec![0usize; filled.island_nets.len()];
    for list in &isls_by_net {
        for (li, &gi) in list.iter().enumerate() {
            isl_local[gi] = li;
        }
    }

    let _ = (seg_grids, via_grid);

    // Union physically touching same-net zone islands (e.g. priority-5 In2 +3V3_DIG under MCU
    // abutting priority-3 Voronoi rroute_rail_+3V3_DIG_* polygons).
    let mut adj_isl_by_net: Vec<HashSet<(usize, usize)>> = vec![HashSet::new(); board.nets.len()];
    let gw = crate::grid::GW;
    let gh = crate::grid::GH;
    let ncells = crate::grid::NCELLS;
    for l in 0..4 {
        let off = l * ncells;
        for iy in 0..gh {
            let row = off + iy * gw;
            for ix in 0..gw {
                let c = row + ix;
                let n1 = filled.owner_net[c];
                if n1 < 0 {
                    continue;
                }
                let i1 = filled.island_id[c];
                if i1 < 0 {
                    continue;
                }
                let nid = n1 as usize;
                let u1 = i1 as usize;
                if ix + 1 < gw {
                    let c2 = c + 1;
                    if filled.owner_net[c2] == n1 {
                        let i2 = filled.island_id[c2];
                        if i2 >= 0 && i2 != i1 {
                            let u2 = i2 as usize;
                            let pair = if u1 < u2 { (u1, u2) } else { (u2, u1) };
                            adj_isl_by_net[nid].insert(pair);
                        }
                    }
                }
                if iy + 1 < gh {
                    let c2 = c + gw;
                    if filled.owner_net[c2] == n1 {
                        let i2 = filled.island_id[c2];
                        if i2 >= 0 && i2 != i1 {
                            let u2 = i2 as usize;
                            let pair = if u1 < u2 { (u1, u2) } else { (u2, u1) };
                            adj_isl_by_net[nid].insert(pair);
                        }
                    }
                }
            }
        }
    }

    for nid in 0..board.nets.len() {
        let net = &board.nets[nid];
        if net.role == NetRole::UnusedNc { continue; }
        let np = pads_by_net[nid].len();
        if np <= 1 { continue; }
        let ns = segs_by_net[nid].len();
        let nv = vias_by_net[nid].len();
        let ni = isls_by_net[nid].len();
        let tot = np + ns + nv + ni;
        let mut dsu = Dsu::new(tot);

        // Map global seg index to local
        let mut s_loc: HashMap<usize, usize> = HashMap::new();
        for (li, &si) in segs_by_net[nid].iter().enumerate() {
            s_loc.insert(si, li);
        }

        // Pad <-> Pad
        for a in 0..np {
            let pa = &board.pads[pads_by_net[nid][a]];
            for b in (a + 1)..np {
                let pb = &board.pads[pads_by_net[nid][b]];
                if pa.pth && pb.pth && dist(pa.center, pb.center) < 0.05 {
                    dsu.union(a, b);
                } else if pa.layer == pb.layer && pa.bbox.overlaps(&pb.bbox) {
                    let touches = in_poly(pa.center, &pb.poly)
                        || in_poly(pb.center, &pa.poly)
                        || pa.poly.iter().any(|&q| pt_poly_dist(q, &pb.poly) < 0.01)
                        || pb.poly.iter().any(|&q| pt_poly_dist(q, &pa.poly) < 0.01)
                        || (0..pa.poly.len()).any(|k| {
                            seg_poly_dist(pa.poly[k], pa.poly[(k + 1) % pa.poly.len()], &pb.poly) < 0.01
                        });
                    if touches {
                        dsu.union(a, b);
                    }
                }
            }
            // Pad in filled zone island
            for pt in std::iter::once(pa.center).chain(pa.poly.iter().copied()) {
                let gi = filled.island_at(pa.layer, pt);
                if gi >= 0 && filled.island_nets[gi as usize] == nid {
                    dsu.union(a, np + ns + nv + isl_local[gi as usize]);
                }
            }
        }

        // Seg <-> Seg & Seg <-> Pad & Seg <-> Island
        for a in 0..ns {
            let sa = &segs[segs_by_net[nid][a]];
            for b in (a + 1)..ns {
                let sb = &segs[segs_by_net[nid][b]];
                if sa.layer == sb.layer && seg_seg_dist(sa.a, sa.b, sb.a, sb.b) <= (sa.width + sb.width) * 0.5 + 0.015 {
                    dsu.union(np + a, np + b);
                }
            }
            for pi in 0..np {
                let p = &board.pads[pads_by_net[nid][pi]];
                if p.layer == sa.layer && seg_poly_dist(sa.a, sa.b, &p.poly) <= sa.width * 0.5 + 0.02 {
                    dsu.union(np + a, pi);
                }
            }
            for pt in [sa.a, sa.b, Pt::new((sa.a.x + sa.b.x) * 0.5, (sa.a.y + sa.b.y) * 0.5)] {
                let gi = filled.island_at(sa.layer, pt);
                if gi >= 0 && filled.island_nets[gi as usize] == nid {
                    dsu.union(np + a, np + ns + nv + isl_local[gi as usize]);
                }
            }
        }

        // Via <-> Pad, Seg, Island, Via
        for vi in 0..nv {
            let v = &vias[vias_by_net[nid][vi]];
            let vr = v.size * 0.5;
            for pi in 0..np {
                let p = &board.pads[pads_by_net[nid][pi]];
                if pt_poly_dist(v.xy, &p.poly) <= vr + 0.02 {
                    dsu.union(np + ns + vi, pi);
                }
            }
            for si in 0..ns {
                let s = &segs[segs_by_net[nid][si]];
                if pt_seg_dist(v.xy, s.a, s.b) <= vr + s.width * 0.5 + 0.02 {
                    dsu.union(np + ns + vi, np + si);
                }
            }
            for l in 0..4 {
                let gi = filled.island_at(l, v.xy);
                if gi >= 0 && filled.island_nets[gi as usize] == nid {
                    dsu.union(np + ns + vi, np + ns + nv + isl_local[gi as usize]);
                }
            }
        }

        // Island <-> Island (abutting zones of the same net on a layer)
        for &(ga, gb) in &adj_isl_by_net[nid] {
            dsu.union(
                np + ns + nv + isl_local[ga],
                np + ns + nv + isl_local[gb],
            );
        }

        // Check components containing pads (or fixed segs)
        let mut comp_rep: HashMap<usize, (String, Pt)> = HashMap::new();
        for a in 0..np {
            let p = &board.pads[pads_by_net[nid][a]];
            let root = dsu.find(a);
            comp_rep.entry(root).or_insert_with(|| (format!("{}.{}", p.ref_name, p.pad_num), p.center));
        }
        if comp_rep.len() > 1 {
            let mut comps: Vec<_> = comp_rep.into_values().collect();
            comps.sort_by(|a, b| a.0.cmp(&b.0));
            for w in comps.windows(2) {
                out.push(DrcViolation::new(
                    "unconnected_items",
                    "error",
                    format!("Unconnected {}: {} <-> {}", net.name, w[0].0, w[1].0),
                    w[0].1,
                ));
            }
        }
    }
    out
}

#[allow(dead_code)]
pub fn check_drc(board: &BoardModel, segs: &[Seg], vias: &[Via]) -> Vec<String> {
    let dru_path = Path::new("hw/probepen_ai.kicad_dru");
    let rules = if dru_path.is_file() {
        DruRules::from_file(dru_path).ok()
    } else {
        None
    };
    let rep = run_full_drc(board, segs, &[], vias, &[], rules.as_ref());
    let mut strs: Vec<String> = rep.violations.iter().map(|v| v.format_line()).collect();
    strs.extend(rep.unconnected.iter().map(|v| v.format_line()));
    strs
}

pub fn write_drc_json(rep: &DrcReport, dst: &Path) -> Result<(), String> {
    let mut out = String::with_capacity(16384);
    out.push_str("{\n");
    out.push_str(&format!("  \"elapsed_ms\": {:.3},\n", rep.elapsed_ms));
    out.push_str("  \"summary\": {");
    for (i, (k, v)) in rep.summary.iter().enumerate() {
        if i > 0 { out.push(','); }
        out.push_str(&format!("{}:{}", escape_json_str(k), v));
    }
    out.push_str("},\n");
    let write_list = |out: &mut String, name: &str, items: &[DrcViolation], comma: bool| {
        out.push_str(&format!("  \"{}\": [\n", name));
        for (i, v) in items.iter().enumerate() {
            if i > 0 { out.push_str(",\n"); }
            out.push_str(&format!(
                "    {{\"type\":{},\"severity\":{},\"description\":{},\"pos\":{{\"x\":{:.4},\"y\":{:.4}}}}}",
                escape_json_str(&v.vtype),
                escape_json_str(&v.severity),
                escape_json_str(&v.desc),
                v.x, v.y
            ));
        }
        out.push_str(if comma { "\n  ],\n" } else { "\n  ]\n" });
    };
    write_list(&mut out, "violations", &rep.violations, true);
    write_list(&mut out, "unconnected_items", &rep.unconnected, false);
    out.push_str("}\n");
    if let Some(p) = dst.parent() {
        fs::create_dir_all(p).map_err(|e| e.to_string())?;
    }
    fs::write(dst, out).map_err(|e| e.to_string())
}

const FROZEN_HEADER: &str = r#""""Every track, arc, via, and GPU Voronoi power polygon of the routed ProbePen-AI board.

Coordinates are board-datum mm (origin nose-tip centre, +X toward the USB-C tail, KiCad Y-down).
SEGMENTS: (net, layer, width, x1, y1, x2, y2)      ARCS: (net, layer, width, x1, y1, xm, ym, x2, y2)
VIAS: (net, x, y, pad, drill)
POWER_POLYGONS: (net, layer, priority, clearance, min_thickness, [(x, y), ...])

Generated cleanly in pure Rust + CUDA GPU (hw/tools/rroute).
"""
"#;

pub fn write_routes_py(
    board: &BoardModel,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
    power_polys: &[PolyZone],
    dst: &Path,
) -> Result<(), String> {
    let mut seg_lines: Vec<String> = segs
        .iter()
        .map(|s| {
            format!(
                "    ({:?}, {:?}, {}, {}, {}, {}, {}),",
                board.net_name(s.net_id),
                LAYERS[s.layer],
                fmt_f(s.width),
                fmt_f(s.a.x),
                fmt_f(s.a.y),
                fmt_f(s.b.x),
                fmt_f(s.b.y),
            )
        })
        .collect();
    seg_lines.sort();
    seg_lines.dedup();

    let mut arc_lines: Vec<String> = arcs
        .iter()
        .map(|a| {
            format!(
                "    ({:?}, {:?}, {}, {}, {}, {}, {}, {}, {}),",
                board.net_name(a.net_id),
                LAYERS[a.layer],
                fmt_f(a.width),
                fmt_f(a.start.x),
                fmt_f(a.start.y),
                fmt_f(a.mid.x),
                fmt_f(a.mid.y),
                fmt_f(a.end.x),
                fmt_f(a.end.y),
            )
        })
        .collect();
    arc_lines.sort();
    arc_lines.dedup();

    let mut via_lines: Vec<String> = vias
        .iter()
        .map(|v| {
            format!(
                "    ({:?}, {}, {}, {}, {}),",
                board.net_name(v.net_id),
                fmt_f(v.xy.x),
                fmt_f(v.xy.y),
                fmt_f(v.size),
                fmt_f(v.drill),
            )
        })
        .collect();
    via_lines.sort();
    via_lines.dedup();

    let mut poly_lines: Vec<String> = power_polys
        .iter()
        .filter(|pz| pz.outline.len() >= 3)
        .map(|pz| {
            let pts_s: String = pz
                .outline
                .iter()
                .map(|p| format!("({}, {})", fmt_f(p.x), fmt_f(p.y)))
                .collect::<Vec<_>>()
                .join(", ");
            format!(
                "    ({:?}, {:?}, {}, {}, {}, [{}]),",
                board.net_name(pz.net_id),
                LAYERS[pz.layer],
                pz.priority,
                fmt_f(pz.clearance),
                fmt_f(pz.min_thickness),
                pts_s
            )
        })
        .collect();
    poly_lines.sort();

    let mut out = String::with_capacity(seg_lines.len() * 64 + arc_lines.len() * 80 + poly_lines.len() * 2048 + 2048);
    out.push_str(FROZEN_HEADER);
    out.push_str("SEGMENTS = [\n");
    for l in &seg_lines {
        out.push_str(l);
        out.push('\n');
    }
    out.push_str("]\n\nARCS = [\n");
    for l in &arc_lines {
        out.push_str(l);
        out.push('\n');
    }
    out.push_str("]\n\nVIAS = [\n");
    for l in &via_lines {
        out.push_str(l);
        out.push('\n');
    }
    out.push_str("]\n\nPOWER_POLYGONS = [\n");
    for l in &poly_lines {
        out.push_str(l);
        out.push('\n');
    }
    out.push_str("]\n");
    fs::write(dst, out).map_err(|e| e.to_string())
}

fn fmt_f(v: f64) -> String {
    let s = format!("{:.4}", v);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" || s.is_empty() {
        "0.0".to_string()
    } else if !s.contains('.') {
        format!("{s}.0")
    } else {
        s.to_string()
    }
}

#[derive(Debug, Clone)]
pub struct LiveMeta {
    pub stage: String,
    pub trial: usize,
    pub total_trials: usize,
    pub iter: usize,
    pub shared_cells: usize,
    pub pres: f64,
    pub sig_vias: usize,
    pub total_vias: usize,
    pub elapsed_ms: u64,
    pub done: bool,
}

impl Default for LiveMeta {
    fn default() -> Self {
        Self {
            stage: String::new(),
            trial: 0,
            total_trials: 1,
            iter: 0,
            shared_cells: 0,
            pres: 0.0,
            sig_vias: 0,
            total_vias: 0,
            elapsed_ms: 0,
            done: false,
        }
    }
}

struct LiveFrame {
    seq: u64,
    static_prefix_override: Option<String>,
    segs: Vec<Seg>,
    arcs: Vec<ArcSeg>,
    vias: Vec<Via>,
    power_polys: Vec<PolyZone>,
    incomplete: Vec<String>,
    drc_errs: Vec<String>,
    meta: LiveMeta,
}

#[derive(Default)]
struct LiveMailbox {
    queue: VecDeque<LiveFrame>,
    shutdown: bool,
    record_mode: bool,
}

fn build_live_static_prefix(board: &BoardModel) -> String {
    let mut out = String::with_capacity(32 * 1024);
    out.push_str(&format!(
        "  \"length\": {}, \"width\": {},\n",
        board.length, board.width
    ));
    out.push_str("  \"edge\": [");
    for (ei, ep) in board.edge.iter().enumerate() {
        if ei > 0 {
            out.push(',');
        }
        out.push('[');
        for (pi, p) in ep.iter().enumerate() {
            if pi > 0 {
                out.push(',');
            }
            out.push_str(&format!("[{:.3},{:.3}]", p.x, p.y));
        }
        out.push(']');
    }
    out.push_str("],\n");
    out.push_str("  \"pads\": [");
    for (i, p) in board.pads.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!(
            "{{\"net\":{},\"layer\":{},\"bb\":[{:.3},{:.3},{:.3},{:.3}]}}",
            escape_json_str(&p.net_name),
            escape_json_str(LAYERS[p.layer]),
            p.bbox.x0,
            p.bbox.y0,
            p.bbox.x1,
            p.bbox.y1
        ));
    }
    out.push_str("],\n");
    out
}

fn build_live_json_doc(static_prefix: &str, net_names: &[String], frame: &LiveFrame) -> String {
    let mut out = String::with_capacity(static_prefix.len() + 256 * 1024);
    let ts_ms = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0);
    out.push_str("{\n");
    out.push_str(&format!("  \"seq\": {}, \"ts_ms\": {},\n", frame.seq, ts_ms));
    out.push_str(&format!(
        "  \"meta\": {{\"stage\":{},\"trial\":{},\"total_trials\":{},\"iter\":{},\"shared_cells\":{},\"pres\":{:.2},\"sig_vias\":{},\"total_vias\":{},\"elapsed_ms\":{},\"done\":{}}},\n",
        escape_json_str(&frame.meta.stage),
        frame.meta.trial,
        frame.meta.total_trials,
        frame.meta.iter,
        frame.meta.shared_cells,
        frame.meta.pres,
        frame.meta.sig_vias,
        frame.meta.total_vias,
        frame.meta.elapsed_ms,
        if frame.meta.done { "true" } else { "false" }
    ));
    out.push_str(static_prefix);

    let net_of = |id: usize| -> &str { net_names.get(id).map(|s| s.as_str()).unwrap_or("") };

    out.push_str("  \"segments\": [");
    for (i, s) in frame.segs.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!(
            "[{},{},{:.3},{:.4},{:.4},{:.4},{:.4},{}]",
            escape_json_str(net_of(s.net_id)),
            escape_json_str(LAYERS[s.layer]),
            s.width,
            s.a.x,
            s.a.y,
            s.b.x,
            s.b.y,
            if s.fixed { "true" } else { "false" }
        ));
    }
    out.push_str("],\n");

    out.push_str("  \"arcs\": [");
    for (i, a) in frame.arcs.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!(
            "[{},{},{:.3},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}]",
            escape_json_str(net_of(a.net_id)),
            escape_json_str(LAYERS[a.layer]),
            a.width,
            a.start.x,
            a.start.y,
            a.mid.x,
            a.mid.y,
            a.end.x,
            a.end.y
        ));
    }
    out.push_str("],\n");

    out.push_str("  \"vias\": [");
    for (i, v) in frame.vias.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!(
            "[{},{:.4},{:.4},{:.2},{:.2}]",
            escape_json_str(net_of(v.net_id)),
            v.xy.x,
            v.xy.y,
            v.size,
            v.drill
        ));
    }
    out.push_str("],\n");

    out.push_str("  \"power_polys\": [");
    for (i, pz) in frame.power_polys.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!(
            "[{},{},[",
            escape_json_str(net_of(pz.net_id)),
            escape_json_str(LAYERS[pz.layer])
        ));
        for (pi, pt) in pz.outline.iter().enumerate() {
            if pi > 0 {
                out.push(',');
            }
            out.push_str(&format!("[{:.3},{:.3}]", pt.x, pt.y));
        }
        out.push_str("]]");
    }
    out.push_str("],\n");

    out.push_str("  \"incomplete\": [");
    for (i, n) in frame.incomplete.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&escape_json_str(n));
    }
    out.push_str("],\n");

    out.push_str("  \"drc_errors\": [");
    for (i, e) in frame.drc_errs.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&escape_json_str(e));
    }
    out.push_str("]\n}\n");
    out
}

fn write_live_atomic(dst: &Path, json: &str) -> Result<(), String> {
    if let Some(parent) = dst.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
    }
    let tmp_name = format!(
        ".{}.tmp",
        dst.file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("rroute_live.json")
    );
    let tmp_path = dst.with_file_name(tmp_name);
    fs::write(&tmp_path, json).map_err(|e| e.to_string())?;
    fs::rename(&tmp_path, dst).map_err(|e| e.to_string())
}

/// Non-blocking background writer for real-time viewer snapshots and optional frame recording.
pub struct LiveEmitter {
    start: Instant,
    stage_prefix: String,
    min_interval_ms: u64,
    gate: Mutex<(Instant, u64)>,
    mailbox: Arc<(Mutex<LiveMailbox>, Condvar)>,
    writer: Mutex<Option<JoinHandle<()>>>,
}

fn next_record_frame_index(dir: &Path) -> u64 {
    let mut max_idx = 0u64;
    if let Ok(entries) = fs::read_dir(dir) {
        for ent in entries.flatten() {
            if let Some(name) = ent.file_name().to_str() {
                if let Some(rest) = name.strip_prefix("frame_").and_then(|s| s.strip_suffix(".json")) {
                    if let Ok(n) = rest.parse::<u64>() {
                        if n > max_idx {
                            max_idx = n;
                        }
                    }
                }
            }
        }
    }
    max_idx + 1
}

impl LiveEmitter {
    pub fn new(board: &BoardModel, dst: PathBuf) -> Self {
        let mut cur_static_prefix = build_live_static_prefix(board);
        let net_names: Vec<String> = board.nets.iter().map(|n| n.name.clone()).collect();
        let rec_dir = std::env::var_os("RROUTE_RECORD_DIR")
            .filter(|v| !v.is_empty())
            .map(PathBuf::from);
        let record_mode = if let Some(ref d) = rec_dir {
            fs::create_dir_all(d).is_ok()
        } else {
            false
        };
        let mut rec_idx = rec_dir
            .as_ref()
            .filter(|_| record_mode)
            .map(|d| next_record_frame_index(d))
            .unwrap_or(1);
        let min_interval_ms = if record_mode { 100 } else { 200 };
        let mailbox = Arc::new((
            Mutex::new(LiveMailbox {
                queue: VecDeque::new(),
                shutdown: false,
                record_mode,
            }),
            Condvar::new(),
        ));
        let mb_bg = Arc::clone(&mailbox);
        let dst_bg = dst;
        let rec_dir_bg = if record_mode { rec_dir } else { None };
        let handle = thread::Builder::new()
            .name("rroute-live-writer".into())
            .spawn(move || {
                let (lock, cvar) = &*mb_bg;
                loop {
                    let frame_opt = {
                        let mut st = match lock.lock() {
                            Ok(g) => g,
                            Err(_) => break,
                        };
                        while st.queue.is_empty() && !st.shutdown {
                            st = match cvar.wait(st) {
                                Ok(g) => g,
                                Err(_) => return,
                            };
                        }
                        if st.queue.is_empty() && st.shutdown {
                            None
                        } else {
                            st.queue.pop_front()
                        }
                    };
                    let Some(mut frame) = frame_opt else {
                        break;
                    };
                    if let Some(new_prefix) = frame.static_prefix_override.take() {
                        cur_static_prefix = new_prefix;
                    }
                    let doc = build_live_json_doc(&cur_static_prefix, &net_names, &frame);
                    let _ = write_live_atomic(&dst_bg, &doc);
                    if let Some(ref rdir) = rec_dir_bg {
                        let fpath = rdir.join(format!("frame_{:06}.json", rec_idx));
                        let _ = fs::write(fpath, &doc);
                        rec_idx += 1;
                    }
                }
            })
            .expect("spawn rroute-live-writer");
        Self {
            start: Instant::now(),
            stage_prefix: String::new(),
            min_interval_ms,
            gate: Mutex::new((Instant::now() - Duration::from_secs(10), 0)),
            mailbox,
            writer: Mutex::new(Some(handle)),
        }
    }

    pub fn with_stage_prefix(mut self, prefix: impl Into<String>) -> Self {
        self.stage_prefix = prefix.into();
        self
    }

    pub fn elapsed_ms(&self) -> u64 {
        self.start.elapsed().as_millis() as u64
    }

    pub fn finish(&self) {
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut st) = lock.lock() {
            st.shutdown = true;
            cvar.notify_one();
        }
        if let Ok(mut w) = self.writer.lock() {
            if let Some(h) = w.take() {
                let _ = h.join();
            }
        }
    }

    fn push_frame(&self, mut frame: LiveFrame, force: bool, shutdown: bool) -> bool {
        let now = Instant::now();
        let seq = {
            let Ok(mut g) = self.gate.lock() else {
                return false;
            };
            if !force && now.duration_since(g.0) < Duration::from_millis(self.min_interval_ms) {
                return false;
            }
            g.0 = now;
            g.1 += 1;
            g.1
        };
        frame.seq = seq;
        if !self.stage_prefix.is_empty() {
            frame.meta.stage = format!("{} | {}", self.stage_prefix, frame.meta.stage);
        }
        if frame.meta.elapsed_ms == 0 {
            frame.meta.elapsed_ms = self.elapsed_ms();
        }
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut st) = lock.lock() {
            if st.record_mode {
                if st.queue.len() >= 128 {
                    st.queue.pop_front();
                }
                st.queue.push_back(frame);
            } else {
                st.queue.clear();
                st.queue.push_back(frame);
            }
            if shutdown {
                st.shutdown = true;
            }
            cvar.notify_one();
        }
        true
    }

    pub fn emit_board_snapshot(&self, board: &BoardModel, stage: String, done: bool) {
        let prefix = build_live_static_prefix(board);
        self.push_frame(
            LiveFrame {
                seq: 0,
                static_prefix_override: Some(prefix),
                segs: Vec::new(),
                arcs: Vec::new(),
                vias: Vec::new(),
                power_polys: Vec::new(),
                incomplete: Vec::new(),
                drc_errs: Vec::new(),
                meta: LiveMeta {
                    stage,
                    done,
                    ..Default::default()
                },
            },
            true,
            done,
        );
        if done {
            self.finish();
        }
    }

    pub fn emit_routes(
        &self,
        board: &BoardModel,
        routes: &[Option<NetRoute>],
        mut meta: LiveMeta,
        force: bool,
    ) {
        // Fast check before cloning route geometry
        if !force {
            if let Ok(g) = self.gate.lock() {
                if Instant::now().duration_since(g.0) < Duration::from_millis(self.min_interval_ms) {
                    return;
                }
            }
        }
        let done_routes: Vec<NetRoute> = routes.iter().flatten().cloned().collect();
        let (segs, arcs, vias, _) = crate::tidy::routes_to_segments(board, &done_routes);
        let incomplete: Vec<String> = routes
            .iter()
            .flatten()
            .filter(|r| !r.complete)
            .map(|r| board.net_name(r.net_id).to_string())
            .collect();
        if meta.total_vias == 0 {
            meta.total_vias = vias.len();
        }
        if meta.sig_vias == 0 {
            meta.sig_vias = vias
                .iter()
                .filter(|v| {
                    let net = &board.nets[v.net_id];
                    !net.is_supply_plane && net.role != NetRole::In2SupplyRail
                })
                .count();
        }
        let _ = octi_dir;
        self.push_frame(
            LiveFrame {
                seq: 0,
                static_prefix_override: None,
                segs,
                arcs,
                vias,
                power_polys: Vec::new(),
                incomplete,
                drc_errs: Vec::new(),
                meta,
            },
            force,
            false,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn emit_geometry(
        &self,
        board: &BoardModel,
        segs: &[Seg],
        arcs: &[ArcSeg],
        vias: &[Via],
        power_polys: &[PolyZone],
        routes: &[NetRoute],
        drc_errs: &[String],
        meta: LiveMeta,
        done: bool,
    ) {
        let incomplete: Vec<String> = routes
            .iter()
            .filter(|r| !r.complete)
            .map(|r| board.net_name(r.net_id).to_string())
            .collect();
        self.push_frame(
            LiveFrame {
                seq: 0,
                static_prefix_override: None,
                segs: segs.to_vec(),
                arcs: arcs.to_vec(),
                vias: vias.to_vec(),
                power_polys: power_polys.to_vec(),
                incomplete,
                drc_errs: drc_errs.to_vec(),
                meta,
            },
            true,
            done,
        );
        if done {
            self.finish();
        }
    }
}

impl Drop for LiveEmitter {
    fn drop(&mut self) {
        self.finish();
    }
}

#[allow(dead_code)]
pub fn write_live_json(
    board: &BoardModel,
    segs: &[Seg],
    vias: &[Via],
    routes: &[NetRoute],
    drc_errs: &[String],
    dst: &Path,
) -> Result<(), String> {
    let static_prefix = build_live_static_prefix(board);
    let net_names: Vec<String> = board.nets.iter().map(|n| n.name.clone()).collect();
    let incomplete: Vec<String> = routes
        .iter()
        .filter(|r| !r.complete)
        .map(|r| board.net_name(r.net_id).to_string())
        .collect();
    let frame = LiveFrame {
        seq: 1,
        static_prefix_override: None,
        segs: segs.to_vec(),
        arcs: Vec::new(),
        vias: vias.to_vec(),
        power_polys: Vec::new(),
        incomplete,
        drc_errs: drc_errs.to_vec(),
        meta: LiveMeta {
            stage: "done".to_string(),
            done: true,
            total_vias: vias.len(),
            ..Default::default()
        },
    };
    let doc = build_live_json_doc(&static_prefix, &net_names, &frame);
    write_live_atomic(dst, &doc)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{BoardModel, NetInfo, NetRole};

    #[test]
    fn test_live_emitter_atomic_write() {
        let mut net_by_name = HashMap::new();
        net_by_name.insert("SIG".to_string(), 0usize);
        let board = BoardModel {
            length: 40.0,
            width: 15.0,
            ux: 20.0,
            uy: 0.0,
            ad9288_xy: Pt::new(10.0, 0.0),
            afe_cutout_x: (0.0, 0.0),
            afe_cutout_y: (0.0, 0.0),
            edge: vec![vec![
                Pt::new(0.0, -7.5),
                Pt::new(40.0, -7.5),
                Pt::new(40.0, 7.5),
                Pt::new(0.0, 7.5),
            ]],
            pads: Vec::new(),
            holes: Vec::new(),
            areas: Vec::new(),
            zones: Vec::new(),
            fixed_segs: Vec::new(),
            fixed_vias: Vec::new(),
            nets: vec![NetInfo {
                id: 0,
                name: "SIG".into(),
                netclass: "Default".into(),
                role: NetRole::DigitalSlow,
                is_analog: false,
                is_hv: false,
                is_nose_ok: true,
                is_supply_plane: false,
                outer_width: 0.12,
                in2_width: 0.12,
                pad_ids: Vec::new(),
            }],
            net_by_name,
            pad_grid: std::array::from_fn(|_| SpatialGrid::new(2.0)),
            fixed_seg_grid: std::array::from_fn(|_| SpatialGrid::new(2.0)),
        };
        let tmp_dir = std::env::temp_dir().join("rroute_live_test");
        let dst = tmp_dir.join("live_test.json");
        let _ = fs::remove_file(&dst);
        let emitter = LiveEmitter::new(&board, dst.clone());
        let seg = Seg {
            net_id: 0,
            layer: 0,
            width: 0.12,
            a: Pt::new(1.0, 0.0),
            b: Pt::new(10.0, 0.0),
            fixed: false,
        };
        emitter.emit_geometry(
            &board,
            &[seg],
            &[],
            &[],
            &[],
            &[],
            &[],
            LiveMeta {
                stage: "done".into(),
                trial: 1,
                total_trials: 1,
                iter: 3,
                shared_cells: 0,
                pres: 1.5,
                sig_vias: 0,
                total_vias: 0,
                elapsed_ms: 42,
                done: true,
            },
            true,
        );
        let txt = fs::read_to_string(&dst).expect("read written live json");
        assert!(txt.contains("\"stage\":\"done\""));
        assert!(txt.contains("\"segments\": [[\"SIG\",\"F\",0.120,1.0000,0.0000,10.0000,0.0000,false]]"));
        assert!(!dst.with_file_name(".live_test.json.tmp").exists());
        let _ = fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_live_emitter_stage_prefix_and_board_snapshot() {
        let mut net_by_name = HashMap::new();
        net_by_name.insert("SIG".to_string(), 0usize);
        let mk_board = |pad_x: f64| BoardModel {
            length: 40.0,
            width: 15.0,
            ux: 20.0,
            uy: 0.0,
            ad9288_xy: Pt::new(10.0, 0.0),
            afe_cutout_x: (0.0, 0.0),
            afe_cutout_y: (0.0, 0.0),
            edge: vec![vec![
                Pt::new(0.0, -7.5),
                Pt::new(40.0, -7.5),
                Pt::new(40.0, 7.5),
                Pt::new(0.0, 7.5),
            ]],
            pads: vec![crate::model::Pad {
                id: 0,
                ref_name: "R1".into(),
                pad_num: "1".into(),
                net_id: 0,
                net_name: "SIG".into(),
                layer: 0,
                center: Pt::new(pad_x, 0.0),
                bbox: BBox {
                    x0: pad_x - 0.25,
                    y0: -0.25,
                    x1: pad_x + 0.25,
                    y1: 0.25,
                },
                poly: vec![
                    Pt::new(pad_x - 0.25, -0.25),
                    Pt::new(pad_x + 0.25, -0.25),
                    Pt::new(pad_x + 0.25, 0.25),
                    Pt::new(pad_x - 0.25, 0.25),
                ],
                clr: 0.125,
                pth: false,
                is_thermal_ep: false,
            }],
            holes: Vec::new(),
            areas: Vec::new(),
            zones: Vec::new(),
            fixed_segs: Vec::new(),
            fixed_vias: Vec::new(),
            nets: vec![NetInfo {
                id: 0,
                name: "SIG".into(),
                netclass: "Default".into(),
                role: NetRole::DigitalSlow,
                is_analog: false,
                is_hv: false,
                is_nose_ok: true,
                is_supply_plane: false,
                outer_width: 0.12,
                in2_width: 0.12,
                pad_ids: vec![0],
            }],
            net_by_name: net_by_name.clone(),
            pad_grid: std::array::from_fn(|_| SpatialGrid::new(2.0)),
            fixed_seg_grid: std::array::from_fn(|_| SpatialGrid::new(2.0)),
        };
        let b0 = mk_board(5.0);
        let b1 = mk_board(12.5);
        let tmp_dir = std::env::temp_dir().join("rroute_live_snap_test");
        let dst = tmp_dir.join("snap_test.json");
        let _ = fs::remove_file(&dst);

        let emitter = LiveEmitter::new(&b0, dst.clone()).with_stage_prefix("cand 2/12");
        emitter.emit_board_snapshot(&b1, "GPU PT-SA ep 10/20".to_string(), true);

        let txt = fs::read_to_string(&dst).expect("read snapshot json");
        assert!(txt.contains("\"stage\":\"cand 2/12 | GPU PT-SA ep 10/20\""));
        assert!(txt.contains("[12.250,-0.250,12.750,0.250]"), "updated pad bbox missing: {txt}");
        assert!(txt.contains("\"done\":true"));
        let _ = fs::remove_dir_all(&tmp_dir);
    }
}
