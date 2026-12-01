use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use crate::geom::{dist, BBox, Pt, SpatialGrid};
use crate::model::{
    classify_net, infer_netclass, is_nose_ok, layer_idx, ArcSeg, BoardModel, Hole, NetInfo, Pad,
    PolyZone, RuleArea, Seg, Via, ZoneDef, LAYERS, REG_CK_TRACKS, REG_CK_VIAS,
};
use crate::pour::FilledZones;

const OX: f64 = 20.0;
const OY: f64 = 50.0;

#[derive(Debug, Clone)]
enum Sexp {
    Atom(String),
    List(Vec<Sexp>),
}

impl Sexp {
    fn tag(&self) -> Option<&str> {
        match self {
            Sexp::List(v) => v.first().and_then(|x| x.as_str()),
            Sexp::Atom(_) => None,
        }
    }

    fn as_str(&self) -> Option<&str> {
        match self {
            Sexp::Atom(s) => Some(s.as_str()),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        self.as_str().and_then(|s| s.parse::<f64>().ok())
    }

    fn children(&self) -> &[Sexp] {
        match self {
            Sexp::List(v) => v.as_slice(),
            _ => &[],
        }
    }

    fn find(&self, tag: &str) -> Option<&Sexp> {
        self.children()
            .iter()
            .skip(1)
            .find(|c| c.tag() == Some(tag))
    }

    fn find_all<'a>(&'a self, tag: &'a str) -> impl Iterator<Item = &'a Sexp> + 'a {
        self.children()
            .iter()
            .skip(1)
            .filter(move |c| c.tag() == Some(tag))
    }
}

fn parse_sexp(src: &str) -> Result<Sexp, String> {
    let b = src.as_bytes();
    let n = b.len();
    let mut stack: Vec<Vec<Sexp>> = Vec::with_capacity(64);
    let mut i = 0usize;

    while i < n {
        let ch = b[i];
        if ch.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        if ch == b'(' {
            stack.push(Vec::new());
            i += 1;
        } else if ch == b')' {
            let done = stack.pop().ok_or("unexpected ')' in kicad_pcb")?;
            let node = Sexp::List(done);
            if let Some(parent) = stack.last_mut() {
                parent.push(node);
            } else {
                return Ok(node);
            }
            i += 1;
        } else if ch == b'"' {
            i += 1;
            let mut s = String::new();
            while i < n {
                let c = b[i];
                if c == b'\\' && i + 1 < n {
                    let nxt = b[i + 1];
                    match nxt {
                        b'n' => s.push('\n'),
                        b'r' => s.push('\r'),
                        b't' => s.push('\t'),
                        _ => s.push(nxt as char),
                    }
                    i += 2;
                } else if c == b'"' {
                    i += 1;
                    break;
                } else {
                    s.push(c as char);
                    i += 1;
                }
            }
            if let Some(parent) = stack.last_mut() {
                parent.push(Sexp::Atom(s));
            }
        } else {
            let st = i;
            while i < n && !b[i].is_ascii_whitespace() && b[i] != b'(' && b[i] != b')' {
                i += 1;
            }
            let tok = &src[st..i];
            if let Some(parent) = stack.last_mut() {
                parent.push(Sexp::Atom(tok.to_string()));
            }
        }
    }
    Err("unclosed '(' in kicad_pcb".to_string())
}

fn clean_net_name(raw: &str) -> String {
    raw.strip_prefix('/').unwrap_or(raw).to_string()
}

fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}

fn parse_xy_pair(node: &Sexp) -> Option<(f64, f64, f64)> {
    let ch = node.children();
    if ch.len() < 3 {
        return None;
    }
    let x = ch[1].as_f64()?;
    let y = ch[2].as_f64()?;
    let r = ch.get(3).and_then(|s| s.as_f64()).unwrap_or(0.0);
    Some((x, y, r))
}

fn build_pad_poly(cx: f64, cy: f64, w: f64, h: f64, rot_deg: f64, shape: &str, rratio: f64) -> Vec<Pt> {
    let hw = w * 0.5;
    let hh = h * 0.5;
    let local: Vec<(f64, f64)> = match shape {
        "circle" => {
            let r = hw.min(hh);
            (0..16)
                .map(|k| {
                    let a = 2.0 * PI * (k as f64) / 16.0;
                    (r * a.cos(), r * a.sin())
                })
                .collect()
        }
        "oval" => {
            let mut pts = Vec::with_capacity(20);
            if w >= h {
                let r = hh;
                let dx = (hw - r).max(0.0);
                for k in 0..=8 {
                    let a = -PI * 0.5 + PI * (k as f64) / 8.0;
                    pts.push((dx + r * a.cos(), r * a.sin()));
                }
                for k in 0..=8 {
                    let a = PI * 0.5 + PI * (k as f64) / 8.0;
                    pts.push((-dx + r * a.cos(), r * a.sin()));
                }
            } else {
                let r = hw;
                let dy = (hh - r).max(0.0);
                for k in 0..=8 {
                    let a = 0.0 + PI * (k as f64) / 8.0;
                    pts.push((r * a.cos(), dy + r * a.sin()));
                }
                for k in 0..=8 {
                    let a = PI + PI * (k as f64) / 8.0;
                    pts.push((r * a.cos(), -dy + r * a.sin()));
                }
            }
            pts
        }
        "roundrect" if rratio > 0.0 => {
            let r = (w.min(h) * rratio).min(hw).min(hh);
            let ix = (hw - r).max(0.0);
            let iy = (hh - r).max(0.0);
            let mut pts = Vec::with_capacity(36);
            let corners = [
                (ix, -iy, -PI * 0.5, 0.0),
                (ix, iy, 0.0, PI * 0.5),
                (-ix, iy, PI * 0.5, PI),
                (-ix, -iy, PI, 1.5 * PI),
            ];
            for &(ox, oy, a0, a1) in &corners {
                for k in 0..=8 {
                    let a = a0 + (a1 - a0) * (k as f64) / 8.0;
                    pts.push((ox + r * a.cos(), oy + r * a.sin()));
                }
            }
            pts
        }
        _ => vec![(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)],
    };

    let rad = rot_deg.to_radians();
    let cos_r = rad.cos();
    let sin_r = rad.sin();
    local
        .into_iter()
        .map(|(lx, ly)| {
            // KiCad Y-down CCW rotation by rot_deg
            let wx = cx + lx * cos_r + ly * sin_r;
            let wy = cy - lx * sin_r + ly * cos_r;
            Pt::new(round4(wx), round4(wy))
        })
        .collect()
}

fn drill_capsule_from_dims(center: Pt, dx: f64, dy: f64, rot_deg: f64) -> (Pt, Pt, f64) {
    let r = round4(dx.min(dy) * 0.5);
    let half_len = (dx - dy).abs() * 0.5;
    if half_len <= 1e-6 {
        return (center, center, r);
    }
    let (lx, ly) = if dx > dy { (half_len, 0.0) } else { (0.0, half_len) };
    let rad = rot_deg.to_radians();
    let cos_r = rad.cos();
    let sin_r = rad.sin();
    // Same KiCad Y-down CCW rotation as `build_pad_poly`
    let dx_w = lx * cos_r + ly * sin_r;
    let dy_w = -lx * sin_r + ly * cos_r;
    let a = Pt::new(round4(center.x - dx_w), round4(center.y - dy_w));
    let b = Pt::new(round4(center.x + dx_w), round4(center.y + dy_w));
    (a, b, r)
}

fn parse_drill_capsule(dr: &Sexp, center: Pt, rot_deg: f64) -> Option<(Pt, Pt, Pt, f64)> {
    let nums: Vec<f64> = dr
        .children()
        .iter()
        .skip(1)
        .filter_map(|x| x.as_f64())
        .collect();
    let dx = *nums.first()?;
    let dy = nums.get(1).copied().unwrap_or(dx);
    if dx <= 0.0 || dy <= 0.0 {
        return None;
    }
    let c = if let Some(off) = dr.find("offset") {
        let (ox, oy, _) = parse_xy_pair(off).unwrap_or((0.0, 0.0, 0.0));
        let rad = rot_deg.to_radians();
        let cos_r = rad.cos();
        let sin_r = rad.sin();
        Pt::new(
            round4(center.x + ox * cos_r + oy * sin_r),
            round4(center.y - ox * sin_r + oy * cos_r),
        )
    } else {
        center
    };
    let (a, b, r) = drill_capsule_from_dims(c, dx, dy, rot_deg);
    Some((c, a, b, r))
}

fn edge_arc_points(p1: Pt, pm: Pt, p2: Pt) -> Vec<Pt> {
    let a = ArcSeg {
        net_id: 0,
        layer: 0,
        width: 0.1,
        start: p1,
        mid: pm,
        end: p2,
        fixed: true,
    };
    a.to_chords(0.25)
}

fn chain_edge_segments(mut chains: Vec<Vec<Pt>>) -> Vec<Vec<Pt>> {
    if chains.is_empty() {
        return Vec::new();
    }
    let mut polys = Vec::new();
    let tol = 0.015;
    while !chains.is_empty() {
        let mut cur = chains.swap_remove(0);
        loop {
            let head = cur[0];
            let tail = *cur.last().unwrap();
            if cur.len() >= 3 && dist(head, tail) < tol {
                cur.pop();
                break;
            }
            let mut found = None;
            for (idx, ch) in chains.iter().enumerate() {
                if dist(tail, ch[0]) < tol {
                    found = Some((idx, false));
                    break;
                }
                if dist(tail, *ch.last().unwrap()) < tol {
                    found = Some((idx, true));
                    break;
                }
            }
            match found {
                Some((idx, rev)) => {
                    let mut next = chains.swap_remove(idx);
                    if rev {
                        next.reverse();
                    }
                    cur.extend_from_slice(&next[1..]);
                }
                None => break,
            }
        }
        if cur.len() >= 3 {
            polys.push(cur);
        }
    }
    polys
}

fn extract_layer_list(node: &Sexp) -> Vec<usize> {
    let mut out = Vec::new();
    if let Some(l_node) = node.find("layer") {
        if let Some(s) = l_node.children().get(1).and_then(|x| x.as_str()) {
            match s {
                "F" | "F.Cu" => out.push(0),
                "In1" | "In1.Cu" => out.push(1),
                "In2" | "In2.Cu" => out.push(2),
                "B" | "B.Cu" => out.push(3),
                _ => {}
            }
        }
    }
    if let Some(ls_node) = node.find("layers") {
        for tok in ls_node.children().iter().skip(1) {
            if let Some(s) = tok.as_str() {
                match s {
                    "*.Cu" => return vec![0, 1, 2, 3],
                    "F" | "F.Cu" if !out.contains(&0) => out.push(0),
                    "In1" | "In1.Cu" if !out.contains(&1) => out.push(1),
                    "In2" | "In2.Cu" if !out.contains(&2) => out.push(2),
                    "B" | "B.Cu" if !out.contains(&3) => out.push(3),
                    _ => {}
                }
            }
        }
    }
    out
}

fn ensure_net(
    name: &str,
    nets: &mut Vec<NetInfo>,
    net_by_name: &mut HashMap<String, usize>,
) -> usize {
    if let Some(&id) = net_by_name.get(name) {
        return id;
    }
    let id = nets.len();
    let nc = infer_netclass(name).to_string();
    let (role, outer_w, in2_w) = classify_net(name, &nc);
    let is_analog = nc == "ANALOG" && !name.contains("DC_SENSE");
    let is_hv = role == crate::model::NetRole::HvInput;
    let info = NetInfo {
        id,
        name: name.to_string(),
        netclass: nc,
        role,
        is_analog,
        is_hv,
        is_nose_ok: is_nose_ok(name),
        is_supply_plane: matches!(
            role,
            crate::model::NetRole::In2SupplyRail | crate::model::NetRole::GroundPlane
        ),
        outer_width: outer_w,
        in2_width: in2_w,
        pad_ids: Vec::new(),
    };
    nets.push(info);
    net_by_name.insert(name.to_string(), id);
    id
}

/// Pure-Rust blank-board loader directly from `hw/probepen_ai.kicad_pcb`.
/// Strips/ignores all routed `(segment ...)`, `(arc ...)`, `(via ...)`, teardrop zones, and `rroute_rail_*`
/// zones, retaining only footprints/pads, drills, Edge.Cuts, rule areas, base copper zones, and CellKeeper `regulator_ck` fixed copper.
pub fn parse_kicad_pcb(path: &Path) -> Result<BoardModel, String> {
    let src = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let root = parse_sexp(&src)?;
    if root.tag() != Some("kicad_pcb") {
        return Err(format!("{} is not a kicad_pcb file", path.display()));
    }

    let mut nets: Vec<NetInfo> = Vec::new();
    let mut net_by_name: HashMap<String, usize> = HashMap::new();
    let mut pads: Vec<Pad> = Vec::new();
    let mut holes: Vec<Hole> = Vec::new();
    let mut areas: Vec<RuleArea> = Vec::new();
    let mut zones: Vec<ZoneDef> = Vec::new();
    let mut edge_chains: Vec<Vec<Pt>> = Vec::new();

    let mut ux = 89.5f64;
    let mut uy = 0.0f64;
    let mut ad9288_xy = Pt::new(71.0, 0.0);
    let mut nc_idx = 0usize;

    for child in root.children().iter().skip(1) {
        match child.tag() {
            Some("gr_line") => {
                let lay = child
                    .find("layer")
                    .and_then(|l| l.children().get(1))
                    .and_then(|s| s.as_str());
                if lay == Some("Edge.Cuts") {
                    if let (Some(st), Some(en)) = (child.find("start"), child.find("end")) {
                        if let (Some((x1, y1, _)), Some((x2, y2, _))) =
                            (parse_xy_pair(st), parse_xy_pair(en))
                        {
                            edge_chains.push(vec![
                                Pt::new(x1 - OX, y1 - OY),
                                Pt::new(x2 - OX, y2 - OY),
                            ]);
                        }
                    }
                }
            }
            Some("gr_arc") => {
                let lay = child
                    .find("layer")
                    .and_then(|l| l.children().get(1))
                    .and_then(|s| s.as_str());
                if lay == Some("Edge.Cuts") {
                    if let (Some(st), Some(md), Some(en)) =
                        (child.find("start"), child.find("mid"), child.find("end"))
                    {
                        if let (Some((x1, y1, _)), Some((xm, ym, _)), Some((x2, y2, _))) =
                            (parse_xy_pair(st), parse_xy_pair(md), parse_xy_pair(en))
                        {
                            edge_chains.push(edge_arc_points(
                                Pt::new(x1 - OX, y1 - OY),
                                Pt::new(xm - OX, ym - OY),
                                Pt::new(x2 - OX, y2 - OY),
                            ));
                        }
                    }
                }
            }
            Some("footprint") => {
                let mut ref_name = String::new();
                for prop in child.find_all("property") {
                    let ch = prop.children();
                    if ch.get(1).and_then(|s| s.as_str()) == Some("Reference") {
                        if let Some(rv) = ch.get(2).and_then(|s| s.as_str()) {
                            ref_name = rv.to_string();
                            break;
                        }
                    }
                }
                let (fx, fy, frot) = child
                    .find("at")
                    .and_then(parse_xy_pair)
                    .unwrap_or((OX, OY, 0.0));
                if ref_name == "U1" {
                    ux = round4(fx - OX);
                    uy = round4(fy - OY);
                } else if ref_name == "U2" {
                    ad9288_xy = Pt::new(round4(fx - OX), round4(fy - OY));
                }

                let fp_clr = child
                    .find("clearance")
                    .and_then(|c| c.children().get(1))
                    .and_then(|s| s.as_f64())
                    .unwrap_or(0.0);

                let rad = frot.to_radians();
                let cos_f = rad.cos();
                let sin_f = rad.sin();
                let mut pad_seq = 0usize;

                for pnode in child.find_all("pad") {
                    pad_seq += 1;
                    let pch = pnode.children();
                    if pch.len() < 4 {
                        continue;
                    }
                    let pad_num = pch[1].as_str().unwrap_or("").to_string();
                    let pad_kind = pch[2].as_str().unwrap_or("");
                    let pad_shape = pch[3].as_str().unwrap_or("rect");
                    let is_npth = pad_kind == "np_thru_hole";
                    let is_pth = pad_kind == "thru_hole";

                    let (px, py, prot) = pnode
                        .find("at")
                        .and_then(parse_xy_pair)
                        .unwrap_or((0.0, 0.0, 0.0));
                    let wx = fx + px * cos_f + py * sin_f - OX;
                    let wy = fy - px * sin_f + py * cos_f - OY;
                    let center = Pt::new(round4(wx), round4(wy));

                    let raw_net = pnode
                        .find("net")
                        .and_then(|n| n.children().last())
                        .and_then(|s| s.as_str())
                        .map(clean_net_name)
                        .unwrap_or_default();

                    if is_npth {
                        if let Some(dr) = pnode.find("drill") {
                            if let Some((c, a, b, r)) = parse_drill_capsule(dr, center, prot) {
                                holes.push(Hole {
                                    net_id: None,
                                    net_name: String::new(),
                                    xy: c,
                                    a,
                                    b,
                                    r,
                                    npth: true,
                                    ref_name: ref_name.clone(),
                                });
                            }
                        } else if let Some(sz) = pnode.find("size") {
                            let (sw, sh, _) = parse_xy_pair(sz).unwrap_or((0.0, 0.0, 0.0));
                            let (dx, dy) = if pad_shape == "oval" {
                                (sw, sh)
                            } else {
                                let d1 = sw.max(sh);
                                (d1, d1)
                            };
                            if dx > 0.0 && dy > 0.0 {
                                let (a, b, r) = drill_capsule_from_dims(center, dx, dy, prot);
                                holes.push(Hole {
                                    net_id: None,
                                    net_name: String::new(),
                                    xy: center,
                                    a,
                                    b,
                                    r,
                                    npth: true,
                                    ref_name: ref_name.clone(),
                                });
                            }
                        }
                        continue;
                    }

                    let net_name = if raw_net.is_empty() || raw_net.starts_with("unconnected-") {
                        nc_idx += 1;
                        format!(
                            "__NC__{}_{}_{}",
                            ref_name,
                            if pad_num.is_empty() {
                                pad_seq.to_string()
                            } else {
                                pad_num.clone()
                            },
                            nc_idx
                        )
                    } else {
                        raw_net
                    };
                    let nid = ensure_net(&net_name, &mut nets, &mut net_by_name);

                    if let Some(dr) = pnode.find("drill") {
                        if let Some((c, a, b, r)) = parse_drill_capsule(dr, center, prot) {
                            holes.push(Hole {
                                net_id: Some(nid),
                                net_name: net_name.clone(),
                                xy: c,
                                a,
                                b,
                                r,
                                npth: false,
                                ref_name: ref_name.clone(),
                            });
                        }
                    }

                    let (sw, sh, _) = pnode
                        .find("size")
                        .and_then(parse_xy_pair)
                        .unwrap_or((0.0, 0.0, 0.0));
                    let rratio = pnode
                        .find("roundrect_rratio")
                        .and_then(|c| c.children().get(1))
                        .and_then(|s| s.as_f64())
                        .unwrap_or(0.25);
                    let p_clr = pnode
                        .find("clearance")
                        .and_then(|c| c.children().get(1))
                        .and_then(|s| s.as_f64())
                        .unwrap_or(0.0);
                    let clr = fp_clr.max(p_clr);
                    let poly = build_pad_poly(wx, wy, sw, sh, prot, pad_shape, rratio);
                    let bb = BBox::from_pts(&poly);
                    let lays = extract_layer_list(pnode);
                    for l in lays {
                        let pid = pads.len();
                        nets[nid].pad_ids.push(pid);
                        pads.push(Pad {
                            id: pid,
                            ref_name: ref_name.clone(),
                            pad_num: pad_num.clone(),
                            net_id: nid,
                            net_name: net_name.clone(),
                            layer: l,
                            center,
                            bbox: bb,
                            poly: poly.clone(),
                            clr,
                            pth: is_pth,
                            is_thermal_ep: ref_name == "U1" && pad_num == "81",
                        });
                    }
                }
            }
            Some("zone") => {
                // Skip teardrop zones and rroute-generated power polygons (clean slate every run!)
                let is_td = child
                    .find("attr")
                    .and_then(|a| a.find("teardrop"))
                    .is_some();
                if is_td {
                    continue;
                }
                let zname = child
                    .find("name")
                    .and_then(|n| n.children().get(1))
                    .and_then(|s| s.as_str())
                    .unwrap_or("")
                    .to_string();
                if zname.starts_with("rroute_rail_") {
                    continue;
                }

                let lays = extract_layer_list(child);
                let mut larr = [false; 4];
                for l in &lays {
                    larr[*l] = true;
                }
                if !larr.iter().any(|&v| v) {
                    continue;
                }

                let mut polys = Vec::new();
                for pnode in child.find_all("polygon") {
                    if let Some(pts_node) = pnode.find("pts") {
                        let mut poly = Vec::new();
                        for xy_node in pts_node.find_all("xy") {
                            if let Some((px, py, _)) = parse_xy_pair(xy_node) {
                                poly.push(Pt::new(round4(px - OX), round4(py - OY)));
                            }
                        }
                        if poly.len() >= 3 {
                            polys.push(poly);
                        }
                    }
                }
                if polys.is_empty() {
                    continue;
                }

                if let Some(ko) = child.find("keepout") {
                    let is_not_allowed = |k: &str| {
                        ko.find(k)
                            .and_then(|n| n.children().get(1))
                            .and_then(|s| s.as_str())
                            == Some("not_allowed")
                    };
                    areas.push(RuleArea {
                        name: zname,
                        layers: larr,
                        no_tracks: is_not_allowed("tracks"),
                        no_vias: is_not_allowed("vias"),
                        no_pour: is_not_allowed("copperpour"),
                        no_footprints: is_not_allowed("footprints"),
                        polys,
                    });
                } else {
                    let raw_net = child
                        .find("net")
                        .and_then(|n| n.children().last())
                        .and_then(|s| s.as_str())
                        .map(clean_net_name)
                        .unwrap_or_default();
                    if raw_net.is_empty() {
                        continue;
                    }
                    let nid = ensure_net(&raw_net, &mut nets, &mut net_by_name);
                    let prio = child
                        .find("priority")
                        .and_then(|p| p.children().get(1))
                        .and_then(|s| s.as_f64())
                        .unwrap_or(0.0) as i32;
                    let clr = child
                        .find("connect_pads")
                        .and_then(|c| c.find("clearance"))
                        .and_then(|cl| cl.children().get(1))
                        .and_then(|s| s.as_f64())
                        .unwrap_or(0.2);
                    zones.push(ZoneDef {
                        name: zname,
                        net_id: nid,
                        net_name: raw_net,
                        priority: prio,
                        clearance: clr,
                        layers: larr,
                        polys,
                    });
                }
            }
            // Deliberately ignore all (segment ...), (arc ...), and (via ...) in the input file:
            // every run starts from a clean unrouted board + CellKeeper fixed regulator copper!
            _ => {}
        }
    }

    let edge = chain_edge_segments(edge_chains);
    let mut length = 125.0f64;
    let mut width = 17.6f64;
    if let Some(ep0) = edge.first() {
        let ebb = BBox::from_pts(ep0);
        length = round4(ebb.x1 - ebb.x0);
        width = round4(ebb.y1 - ebb.y0);
    }
    let mut afe_cutout_x = (1.0, 26.2);
    let mut afe_cutout_y = (-6.0, 6.0);
    for a in &areas {
        if a.name == "AFE high-Z keepout" {
            if let Some(p) = a.polys.first() {
                let bb = BBox::from_pts(p);
                afe_cutout_x = (bb.x0, bb.x1);
                afe_cutout_y = (bb.y0, bb.y1);
            }
        }
    }

    let mut fixed_segs = Vec::with_capacity(REG_CK_TRACKS.len());
    for &(nname, lay, w, x1, y1, x2, y2) in REG_CK_TRACKS {
        let nid = ensure_net(nname, &mut nets, &mut net_by_name);
        fixed_segs.push(Seg {
            net_id: nid,
            layer: layer_idx(lay),
            width: round4(w),
            a: Pt::new(round4(ux + x1), round4(uy + y1)),
            b: Pt::new(round4(ux + x2), round4(uy + y2)),
            fixed: true,
        });
    }
    let mut fixed_vias = Vec::with_capacity(REG_CK_VIAS.len());
    for &(nname, vx, vy) in REG_CK_VIAS {
        let nid = ensure_net(nname, &mut nets, &mut net_by_name);
        fixed_vias.push(Via {
            net_id: nid,
            xy: Pt::new(round4(ux + vx), round4(uy + vy)),
            size: 0.45,
            drill: 0.25,
            fixed: true,
        });
    }

    // Canonicalize pad ordering so KiCad's random-UUID footprint dump order never shifts cluster anchors
    pads.sort_by(|a, b| {
        a.ref_name
            .cmp(&b.ref_name)
            .then_with(|| a.pad_num.cmp(&b.pad_num))
            .then_with(|| a.layer.cmp(&b.layer))
            .then_with(|| ((a.center.x * 1000.0).round() as i64).cmp(&((b.center.x * 1000.0).round() as i64)))
            .then_with(|| ((a.center.y * 1000.0).round() as i64).cmp(&((b.center.y * 1000.0).round() as i64)))
    });
    for n in &mut nets {
        n.pad_ids.clear();
    }
    for (pid, p) in pads.iter().enumerate() {
        nets[p.net_id].pad_ids.push(pid);
    }

    let mut pad_grid = [
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
    ];
    for (pid, p) in pads.iter().enumerate() {
        pad_grid[p.layer].insert(pid, p.bbox);
    }

    let mut fixed_seg_grid = [
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
    ];
    for (sid, s) in fixed_segs.iter().enumerate() {
        let bb = BBox::from_pts(&[s.a, s.b]).expanded(s.width * 0.5);
        fixed_seg_grid[s.layer].insert(sid, bb);
    }

    Ok(BoardModel {
        length,
        width,
        ux,
        uy,
        ad9288_xy,
        afe_cutout_x,
        afe_cutout_y,
        edge,
        pads,
        holes,
        areas,
        zones,
        fixed_segs,
        fixed_vias,
        nets,
        net_by_name,
        pad_grid,
        fixed_seg_grid,
    })
}

fn kicad_layer_str(l: usize) -> &'static str {
    match l {
        0 => "F.Cu",
        1 => "In1.Cu",
        2 => "In2.Cu",
        3 => "B.Cu",
        _ => "F.Cu",
    }
}

fn det_uuid(tag: u64, idx: usize) -> String {
    let mut x = (tag ^ 0x9E37_79B9_7F4A_7C15).wrapping_add((idx as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9));
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= x >> 31;
    let y = x.rotate_left(17) ^ 0x517C_C1B7_2722_0A95;
    format!(
        "{:08x}-{:04x}-4{:03x}-8{:03x}-{:012x}",
        (x >> 32) as u32,
        ((x >> 16) & 0xFFFF) as u16,
        (x & 0x0FFF) as u16,
        ((y >> 48) & 0x0FFF) as u16,
        y & 0xFFFF_FFFF_FFFF
    )
}

/// Load routed copper `(segment ...)`, `(arc ...)`, `(via ...)`, and `rroute_rail_*` `(zone ...)`
/// directly from a routed `.kicad_pcb` file in pure Rust (round-trip verification).
pub fn load_routed_from_kicad_pcb(
    board: &BoardModel,
    path: &Path,
) -> Result<(Vec<Seg>, Vec<ArcSeg>, Vec<Via>, Vec<PolyZone>), String> {
    let src = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let root = parse_sexp(&src)?;

    let mut net_num_to_id: HashMap<i64, usize> = HashMap::new();
    for child in root.children() {
        if child.tag() == Some("net") {
            let ch = child.children();
            if ch.len() >= 3 {
                if let (Some(num_f), Some(raw_name)) = (ch[1].as_f64(), ch[2].as_str()) {
                    let clean = raw_name.trim_start_matches('/');
                    if let Some(&nid) = board.net_by_name.get(clean) {
                        net_num_to_id.insert(num_f.round() as i64, nid);
                    }
                }
            }
        }
    }

    let resolve_net = |node: &Sexp| -> Option<usize> {
        let n_node = node.find("net")?;
        let tok = n_node.children().get(1)?;
        if let Some(num) = tok.as_f64() {
            return net_num_to_id.get(&(num.round() as i64)).copied();
        }
        if let Some(s) = tok.as_str() {
            let clean = s.trim_start_matches('/');
            return board.net_by_name.get(clean).copied();
        }
        None
    };

    let parse_layer = |s: &str| -> Option<usize> {
        match s {
            "F" | "F.Cu" => Some(0),
            "In1" | "In1.Cu" => Some(1),
            "In2" | "In2.Cu" => Some(2),
            "B" | "B.Cu" => Some(3),
            _ => None,
        }
    };

    let is_fixed_seg = |nid: usize, layer: usize, a: Pt, b: Pt| -> bool {
        board.fixed_segs.iter().any(|fs| {
            fs.net_id == nid
                && fs.layer == layer
                && ((dist(fs.a, a) < 0.003 && dist(fs.b, b) < 0.003)
                    || (dist(fs.a, b) < 0.003 && dist(fs.b, a) < 0.003))
        })
    };
    let is_fixed_via = |nid: usize, xy: Pt| -> bool {
        board
            .fixed_vias
            .iter()
            .any(|fv| fv.net_id == nid && dist(fv.xy, xy) < 0.003)
    };

    let mut segs: Vec<Seg> = Vec::new();
    let mut arcs: Vec<ArcSeg> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    let mut power_polys: Vec<PolyZone> = Vec::new();

    for child in root.children() {
        match child.tag() {
            Some("segment") => {
                let Some(nid) = resolve_net(child) else { continue; };
                let Some((sx, sy, _)) = child.find("start").and_then(parse_xy_pair) else { continue; };
                let Some((ex, ey, _)) = child.find("end").and_then(parse_xy_pair) else { continue; };
                let w = child.find("width").and_then(|x| x.children().get(1)).and_then(|s| s.as_f64()).unwrap_or(0.15);
                let Some(lstr) = child.find("layer").and_then(|x| x.children().get(1)).and_then(|s| s.as_str()) else { continue; };
                let Some(layer) = parse_layer(lstr) else { continue; };
                let a = Pt::new(round4(sx - OX), round4(sy - OY));
                let b = Pt::new(round4(ex - OX), round4(ey - OY));
                let fixed = is_fixed_seg(nid, layer, a, b);
                segs.push(Seg { net_id: nid, layer, width: w, a, b, fixed });
            }
            Some("arc") => {
                let Some(nid) = resolve_net(child) else { continue; };
                let Some((sx, sy, _)) = child.find("start").and_then(parse_xy_pair) else { continue; };
                let Some((mx, my, _)) = child.find("mid").and_then(parse_xy_pair) else { continue; };
                let Some((ex, ey, _)) = child.find("end").and_then(parse_xy_pair) else { continue; };
                let w = child.find("width").and_then(|x| x.children().get(1)).and_then(|s| s.as_f64()).unwrap_or(0.15);
                let Some(lstr) = child.find("layer").and_then(|x| x.children().get(1)).and_then(|s| s.as_str()) else { continue; };
                let Some(layer) = parse_layer(lstr) else { continue; };
                arcs.push(ArcSeg {
                    net_id: nid,
                    layer,
                    width: w,
                    start: Pt::new(round4(sx - OX), round4(sy - OY)),
                    mid: Pt::new(round4(mx - OX), round4(my - OY)),
                    end: Pt::new(round4(ex - OX), round4(ey - OY)),
                    fixed: false,
                });
            }
            Some("via") => {
                let Some(nid) = resolve_net(child) else { continue; };
                let Some((vx, vy, _)) = child.find("at").and_then(parse_xy_pair) else { continue; };
                let size = child.find("size").and_then(|x| x.children().get(1)).and_then(|s| s.as_f64()).unwrap_or(0.45);
                let drill = child.find("drill").and_then(|x| x.children().get(1)).and_then(|s| s.as_f64()).unwrap_or(0.20);
                let xy = Pt::new(round4(vx - OX), round4(vy - OY));
                let fixed = is_fixed_via(nid, xy);
                vias.push(Via { net_id: nid, xy, size, drill, fixed });
            }
            Some("zone") => {
                let zname = child
                    .find("name")
                    .and_then(|n| n.children().get(1))
                    .and_then(|s| s.as_str())
                    .unwrap_or("")
                    .to_string();
                if !zname.starts_with("rroute_rail_") {
                    continue;
                }
                let Some(nid) = resolve_net(child) else { continue; };
                let Some(lstr) = child.find("layer").and_then(|x| x.children().get(1)).and_then(|s| s.as_str()) else { continue; };
                let Some(layer) = parse_layer(lstr) else { continue; };
                let priority = child.find("priority").and_then(|x| x.children().get(1)).and_then(|s| s.as_f64()).unwrap_or(3.0).round() as i32;
                let clearance = child
                    .find("connect_pads")
                    .and_then(|cp| cp.find("clearance"))
                    .and_then(|x| x.children().get(1))
                    .and_then(|s| s.as_f64())
                    .unwrap_or(0.125);
                let min_thickness = child
                    .find("min_thickness")
                    .and_then(|x| x.children().get(1))
                    .and_then(|s| s.as_f64())
                    .unwrap_or(0.12);
                if let Some(pnode) = child.find("polygon") {
                    if let Some(pts_node) = pnode.find("pts") {
                        let mut outline = Vec::new();
                        for xy_node in pts_node.find_all("xy") {
                            if let Some((px, py, _)) = parse_xy_pair(xy_node) {
                                outline.push(Pt::new(round4(px - OX), round4(py - OY)));
                            }
                        }
                        if outline.len() >= 3 {
                            power_polys.push(PolyZone {
                                name: zname,
                                net_id: nid,
                                layer,
                                priority,
                                clearance,
                                min_thickness,
                                outline,
                                filled: Vec::new(),
                            });
                        }
                    }
                }
            }
            _ => {}
        }
    }

    for fs in &board.fixed_segs {
        if !segs.iter().any(|s| {
            s.net_id == fs.net_id
                && s.layer == fs.layer
                && ((dist(s.a, fs.a) < 0.003 && dist(s.b, fs.b) < 0.003)
                    || (dist(s.a, fs.b) < 0.003 && dist(s.b, fs.a) < 0.003))
        }) {
            segs.push(fs.clone());
        }
    }
    for fv in &board.fixed_vias {
        if !vias
            .iter()
            .any(|v| v.net_id == fv.net_id && dist(v.xy, fv.xy) < 0.003)
        {
            vias.push(fv.clone());
        }
    }

    Ok((segs, arcs, vias, power_polys))
}

/// Write a complete routed `.kicad_pcb` directly in pure Rust (zero Python/KiCad calls):
/// strips any previous routed `(segment ...)`, `(arc ...)`, `(via ...)`, teardrop zones, and `rroute_rail_*` zones
/// (and stale `(filled_polygon ...)` inside base zones), then writes segments, arcs, vias, and power polygon zones.
pub fn write_routed_kicad_pcb(
    src_path: &Path,
    dst_path: &Path,
    board: &BoardModel,
    segs: &[Seg],
    arcs: &[ArcSeg],
    vias: &[Via],
    power_polys: &[PolyZone],
    _filled: Option<&FilledZones>,
) -> std::io::Result<()> {
    let src = fs::read_to_string(src_path)?;
    let b = src.as_bytes();
    let n = b.len();

    // Scan top-level forms inside `(kicad_pcb ...)`
    let mut out = String::with_capacity(src.len() + segs.len() * 140 + arcs.len() * 170 + vias.len() * 140);
    let first_paren = src.find('(').unwrap_or(0);
    let mut i = first_paren + 1;
    // Copy `(kicad_pcb` prefix up to first child
    while i < n && b[i] != b'(' {
        i += 1;
    }
    out.push_str(&src[..i]);

    let mut in_str = false;
    while i < n {
        if b[i] == b'(' && !in_str {
            let start = i;
            let mut d = 1i32;
            i += 1;
            let mut s_str = false;
            while i < n && d > 0 {
                if b[i] == b'"' && b[i.saturating_sub(1)] != b'\\' {
                    s_str = !s_str;
                } else if !s_str {
                    if b[i] == b'(' {
                        d += 1;
                    } else if b[i] == b')' {
                        d -= 1;
                    }
                }
                i += 1;
            }
            let block = &src[start..i];
            let head = block.trim_start_matches('(').trim_start();
            let drop_block = head.starts_with("segment")
                || head.starts_with("arc")
                || head.starts_with("via")
                || (head.starts_with("zone")
                    && (block.contains("(teardrop") || block.contains("\"rroute_rail_")));
            if !drop_block {
                if head.starts_with("zone") && block.contains("(filled_polygon") {
                    out.push_str(&strip_subblocks(block, "(filled_polygon"));
                } else {
                    out.push_str(block);
                }
                out.push('\n');
                out.push('\t');
            }
        } else {
            if b[i] == b'"' && b[i.saturating_sub(1)] != b'\\' {
                in_str = !in_str;
            } else if !in_str && b[i] == b')' {
                break;
            }
            i += 1;
        }
    }

    // Write generated segments
    for (idx, s) in segs.iter().enumerate() {
        let net_name = board.net_name(s.net_id);
        let uid = det_uuid(1, idx);
        out.push_str(&format!(
            "(segment\n\t\t(start {:.4} {:.4})\n\t\t(end {:.4} {:.4})\n\t\t(width {:.3})\n\t\t(layer \"{}\")\n\t\t(net \"/{}\")\n\t\t(uuid \"{}\")\n\t)\n\t",
            OX + s.a.x,
            OY + s.a.y,
            OX + s.b.x,
            OY + s.b.y,
            s.width,
            kicad_layer_str(s.layer),
            net_name,
            uid
        ));
    }

    // Write tangent circular arcs
    for (idx, a) in arcs.iter().enumerate() {
        let net_name = board.net_name(a.net_id);
        let uid = det_uuid(2, idx);
        out.push_str(&format!(
            "(arc\n\t\t(start {:.4} {:.4})\n\t\t(mid {:.4} {:.4})\n\t\t(end {:.4} {:.4})\n\t\t(width {:.3})\n\t\t(layer \"{}\")\n\t\t(net \"/{}\")\n\t\t(uuid \"{}\")\n\t)\n\t",
            OX + a.start.x,
            OY + a.start.y,
            OX + a.mid.x,
            OY + a.mid.y,
            OX + a.end.x,
            OY + a.end.y,
            a.width,
            kicad_layer_str(a.layer),
            net_name,
            uid
        ));
    }

    // Write vias
    for (idx, v) in vias.iter().enumerate() {
        let net_name = board.net_name(v.net_id);
        let uid = det_uuid(3, idx);
        out.push_str(&format!(
            "(via\n\t\t(at {:.4} {:.4})\n\t\t(size {:.3})\n\t\t(drill {:.3})\n\t\t(layers \"F.Cu\" \"B.Cu\")\n\t\t(net \"/{}\")\n\t\t(uuid \"{}\")\n\t)\n\t",
            OX + v.xy.x,
            OY + v.xy.y,
            v.size,
            v.drill,
            net_name,
            uid
        ));
    }

    // Write GPU Voronoi variable-width power polygons as native KiCad zones
    for (idx, pz) in power_polys.iter().enumerate() {
        if pz.outline.len() < 3 {
            continue;
        }
        let net_name = board.net_name(pz.net_id);
        let uid = det_uuid(4, idx);
        let pts_s: String = pz
            .outline
            .iter()
            .map(|p| format!("(xy {:.4} {:.4})", OX + p.x, OY + p.y))
            .collect::<Vec<_>>()
            .join(" ");
        out.push_str(&format!(
            "(zone\n\t\t(net \"/{}\")\n\t\t(layer \"{}\")\n\t\t(uuid \"{}\")\n\t\t(name \"{}\")\n\t\t(hatch edge 0.5)\n\t\t(priority {})\n\t\t(connect_pads yes\n\t\t\t(clearance {:.3})\n\t\t)\n\t\t(min_thickness {:.3})\n\t\t(fill yes\n\t\t\t(thermal_gap 0.25)\n\t\t\t(thermal_bridge_width 0.35)\n\t\t\t(island_removal_mode 1)\n\t\t)\n\t\t(polygon\n\t\t\t(pts {})\n\t\t)\n\t)\n\t",
            net_name,
            kicad_layer_str(pz.layer),
            uid,
            pz.name,
            pz.priority,
            pz.clearance,
            pz.min_thickness,
            pts_s
        ));
    }

    out.push_str(")\n");
    if let Some(par) = dst_path.parent() {
        fs::create_dir_all(par)?;
    }
    fs::write(dst_path, out)
}

fn strip_subblocks(block: &str, needle: &str) -> String {
    let mut res = String::with_capacity(block.len());
    let b = block.as_bytes();
    let mut i = 0usize;
    while i < block.len() {
        if block[i..].starts_with(needle) {
            let mut d = 1i32;
            i += 1;
            let mut in_s = false;
            while i < b.len() && d > 0 {
                if b[i] == b'"' && b[i.saturating_sub(1)] != b'\\' {
                    in_s = !in_s;
                } else if !in_s {
                    if b[i] == b'(' {
                        d += 1;
                    } else if b[i] == b')' {
                        d -= 1;
                    }
                }
                i += 1;
            }
            while i < b.len() && b[i].is_ascii_whitespace() {
                i += 1;
            }
        } else {
            let ch = block[i..].chars().next().unwrap();
            res.push(ch);
            i += ch.len_utf8();
        }
    }
    let _ = (HashSet::<()>::new(), LAYERS);
    res
}

#[derive(Debug, Clone)]
pub struct LocalPad {
    pub pad_num: String,
    pub lx: f64,
    pub ly: f64,
    pub orig_center: Pt,
    pub w: f64,
    pub h: f64,
    pub pad_rot_local: f64,
    pub shape: String,
    pub rratio: f64,
    pub layers: Vec<usize>,
    #[allow(dead_code)]
    pub is_pth: bool,
    pub is_npth: bool,
    pub drill_dims: Option<(f64, f64)>,
    pub drill_offset: (f64, f64),
    pub net_name: String,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CourtyardPrim {
    Rect { x0: f64, y0: f64, x1: f64, y1: f64 },
    Circle { cx: f64, cy: f64, r: f64 },
}

impl CourtyardPrim {
    #[inline]
    pub fn from_bbox(b: BBox) -> Self {
        Self::Rect {
            x0: b.x0.min(b.x1),
            y0: b.y0.min(b.y1),
            x1: b.x0.max(b.x1),
            y1: b.y0.max(b.y1),
        }
    }
}

/// Decompose a closed orthogonal segment loop set into exact horizontal Rect slabs.
fn decompose_orthogonal_segments(segs: &[(Pt, Pt)]) -> Option<Vec<CourtyardPrim>> {
    if segs.is_empty() {
        return None;
    }
    let mut ys: Vec<f64> = Vec::with_capacity(segs.len() * 2);
    let mut v_edges: Vec<(f64, f64, f64)> = Vec::new();
    let mut pts_all: Vec<Pt> = Vec::with_capacity(segs.len() * 2);

    for &(a, b) in segs {
        let dx = (a.x - b.x).abs();
        let dy = (a.y - b.y).abs();
        if dx > 1e-3 && dy > 1e-3 {
            return None;
        }
        pts_all.push(a);
        pts_all.push(b);
        ys.push(a.y);
        ys.push(b.y);
        if dx <= 1e-3 && dy > 1e-4 {
            let x = 0.5 * (a.x + b.x);
            v_edges.push((x, a.y.min(b.y), a.y.max(b.y)));
        }
    }
    if v_edges.is_empty() {
        return None;
    }
    ys.sort_by(|a, b| a.total_cmp(b));
    let mut uniq_y: Vec<f64> = Vec::with_capacity(ys.len());
    for y in ys {
        if uniq_y.last().map_or(true, |&prev| (y - prev).abs() > 1e-4) {
            uniq_y.push(y);
        }
    }
    if uniq_y.len() < 2 {
        return None;
    }

    let mut slabs: Vec<(f64, f64, f64, f64)> = Vec::new();
    for w in uniq_y.windows(2) {
        let (y0, y1) = (w[0], w[1]);
        if y1 - y0 <= 1e-4 {
            continue;
        }
        let ym = 0.5 * (y0 + y1);
        let mut xs: Vec<f64> = v_edges
            .iter()
            .filter_map(|&(ex, ey0, ey1)| {
                if ey0 <= ym && ey1 >= ym {
                    Some(ex)
                } else {
                    None
                }
            })
            .collect();
        if xs.len() < 2 || xs.len() % 2 != 0 {
            return None;
        }
        xs.sort_by(|a, b| a.total_cmp(b));
        for pair in xs.chunks_exact(2) {
            if pair[1] - pair[0] > 1e-4 {
                slabs.push((pair[0], y0, pair[1], y1));
            }
        }
    }
    if slabs.is_empty() {
        return None;
    }

    // Merge vertically adjacent slabs with matching X bounds.
    let mut merged: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(slabs.len());
    for s in slabs {
        if let Some(prev) = merged.last_mut() {
            if (prev.0 - s.0).abs() <= 1e-4
                && (prev.2 - s.2).abs() <= 1e-4
                && (prev.3 - s.1).abs() <= 1e-4
            {
                prev.3 = s.3;
                continue;
            }
        }
        merged.push(s);
    }

    let raw_bb = BBox::from_pts(&pts_all);
    let mut sx0 = f64::INFINITY;
    let mut sy0 = f64::INFINITY;
    let mut sx1 = f64::NEG_INFINITY;
    let mut sy1 = f64::NEG_INFINITY;
    for &(x0, y0, x1, y1) in &merged {
        sx0 = sx0.min(x0);
        sy0 = sy0.min(y0);
        sx1 = sx1.max(x1);
        sy1 = sy1.max(y1);
    }
    if (sx0 - raw_bb.x0).abs() > 1e-2
        || (sy0 - raw_bb.y0).abs() > 1e-2
        || (sx1 - raw_bb.x1).abs() > 1e-2
        || (sy1 - raw_bb.y1).abs() > 1e-2
    {
        return None;
    }

    Some(
        merged
            .into_iter()
            .map(|(x0, y0, x1, y1)| CourtyardPrim::Rect { x0, y0, x1, y1 })
            .collect(),
    )
}

#[derive(Debug, Clone)]
pub struct FootprintInfo {
    pub ref_name: String,
    pub fp_id: String,
    pub pos: Pt,
    pub rot_deg: f64,
    pub side: usize,
    pub courtyard_local: BBox,
    pub courtyard_prims: Vec<CourtyardPrim>,
    pub pads: Vec<LocalPad>,
}

impl FootprintInfo {
    /// World-space center of pad `p` when this footprint is placed at `(pos, rot_deg)`.
    #[inline]
    pub fn transform_local_pt(&self, pos: Pt, rot_deg: f64, lx: f64, ly: f64) -> Pt {
        let rad = rot_deg.to_radians();
        let cos_r = rad.cos();
        let sin_r = rad.sin();
        Pt::new(
            round4(pos.x + lx * cos_r + ly * sin_r),
            round4(pos.y - lx * sin_r + ly * cos_r),
        )
    }

    /// Iterate local courtyard primitives without heap allocation (falling back to `courtyard_local`).
    #[inline]
    pub fn for_each_local_prim(&self, mut f: impl FnMut(CourtyardPrim)) {
        if self.courtyard_prims.is_empty() {
            f(CourtyardPrim::from_bbox(self.courtyard_local));
        } else {
            for &p in &self.courtyard_prims {
                f(p);
            }
        }
    }

    /// Iterate world courtyard primitives at `(pos, rot_deg)` without heap allocation.
    #[inline]
    pub fn for_each_world_prim(&self, pos: Pt, rot_deg: f64, mut f: impl FnMut(CourtyardPrim)) {
        let rad = rot_deg.to_radians();
        let cos_r = rad.cos();
        let sin_r = rad.sin();
        let single = [CourtyardPrim::from_bbox(self.courtyard_local)];
        let slice: &[CourtyardPrim] = if self.courtyard_prims.is_empty() {
            &single
        } else {
            &self.courtyard_prims
        };
        for &p in slice {
            let wp = match p {
                CourtyardPrim::Rect { x0, y0, x1, y1 } => {
                    let mut wx0 = f64::INFINITY;
                    let mut wy0 = f64::INFINITY;
                    let mut wx1 = f64::NEG_INFINITY;
                    let mut wy1 = f64::NEG_INFINITY;
                    for (lx, ly) in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)] {
                        let wx = pos.x + lx * cos_r + ly * sin_r;
                        let wy = pos.y - lx * sin_r + ly * cos_r;
                        wx0 = wx0.min(wx);
                        wy0 = wy0.min(wy);
                        wx1 = wx1.max(wx);
                        wy1 = wy1.max(wy);
                    }
                    CourtyardPrim::Rect { x0: wx0, y0: wy0, x1: wx1, y1: wy1 }
                }
                CourtyardPrim::Circle { cx, cy, r } => CourtyardPrim::Circle {
                    cx: pos.x + cx * cos_r + cy * sin_r,
                    cy: pos.y - cx * sin_r + cy * cos_r,
                    r,
                },
            };
            f(wp);
        }
    }

    /// Exact rotated courtyard axis-aligned bounding box in board coordinates.
    pub fn rotated_courtyard_bbox(&self, pos: Pt, rot_deg: f64) -> BBox {
        let c = self.courtyard_local;
        let corners = [
            self.transform_local_pt(pos, rot_deg, c.x0, c.y0),
            self.transform_local_pt(pos, rot_deg, c.x1, c.y0),
            self.transform_local_pt(pos, rot_deg, c.x1, c.y1),
            self.transform_local_pt(pos, rot_deg, c.x0, c.y1),
        ];
        BBox::from_pts(&corners)
    }
}

/// Extract all footprints, their local courtyards, and local pad/drill definitions from a `.kicad_pcb`.
pub fn parse_footprints_from_kicad_pcb(path: &Path) -> Result<Vec<FootprintInfo>, String> {
    let src = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let root = parse_sexp(&src)?;
    if root.tag() != Some("kicad_pcb") {
        return Err(format!("{} is not a kicad_pcb file", path.display()));
    }

    let mut fps = Vec::new();
    for child in root.children().iter().skip(1) {
        if child.tag() != Some("footprint") {
            continue;
        }
        let fp_id = child
            .children()
            .get(1)
            .and_then(|s| s.as_str())
            .unwrap_or("")
            .to_string();
        let side = match child
            .find("layer")
            .and_then(|l| l.children().get(1))
            .and_then(|s| s.as_str())
        {
            Some("B.Cu") | Some("B") => 3usize,
            _ => 0usize,
        };
        let mut ref_name = String::new();
        for prop in child.find_all("property") {
            let ch = prop.children();
            if ch.get(1).and_then(|s| s.as_str()) == Some("Reference") {
                if let Some(rv) = ch.get(2).and_then(|s| s.as_str()) {
                    ref_name = rv.to_string();
                    break;
                }
            }
        }
        let (fx, fy, frot) = child
            .find("at")
            .and_then(parse_xy_pair)
            .unwrap_or((OX, OY, 0.0));
        let pos = Pt::new(round4(fx - OX), round4(fy - OY));
        let rad = frot.to_radians();
        let cos_f = rad.cos();
        let sin_f = rad.sin();

        let crtyd_layer = if side == 3 { "B.CrtYd" } else { "F.CrtYd" };
        let mut cy_pts: Vec<Pt> = Vec::new();
        let mut cy_prims: Vec<CourtyardPrim> = Vec::new();
        let mut cy_line_segs: Vec<(Pt, Pt)> = Vec::new();
        for item in child.children().iter().skip(1) {
            let tag = item.tag();
            if !matches!(
                tag,
                Some("fp_line") | Some("fp_rect") | Some("fp_circle") | Some("fp_poly")
            ) {
                continue;
            }
            let lay = item
                .find("layer")
                .and_then(|l| l.children().get(1))
                .and_then(|s| s.as_str());
            if lay != Some(crtyd_layer) && lay != Some("F.CrtYd") && lay != Some("B.CrtYd") {
                continue;
            }
            if tag == Some("fp_circle") {
                if let (Some(cn), Some(en)) = (item.find("center"), item.find("end")) {
                    if let (Some((cx, cy, _)), Some((ex, ey, _))) =
                        (parse_xy_pair(cn), parse_xy_pair(en))
                    {
                        let r = (ex - cx).hypot(ey - cy);
                        cy_pts.push(Pt::new(cx - r, cy - r));
                        cy_pts.push(Pt::new(cx + r, cy + r));
                        if r > 1e-4 {
                            cy_prims.push(CourtyardPrim::Circle { cx, cy, r });
                        }
                    }
                }
            } else if tag == Some("fp_rect") {
                if let (Some(st), Some(en)) =
                    (item.find("start").and_then(parse_xy_pair), item.find("end").and_then(parse_xy_pair))
                {
                    let p0 = Pt::new(st.0, st.1);
                    let p1 = Pt::new(en.0, en.1);
                    cy_pts.push(p0);
                    cy_pts.push(p1);
                    cy_prims.push(CourtyardPrim::Rect {
                        x0: p0.x.min(p1.x),
                        y0: p0.y.min(p1.y),
                        x1: p0.x.max(p1.x),
                        y1: p0.y.max(p1.y),
                    });
                }
            } else if tag == Some("fp_poly") {
                if let Some(pts_n) = item.find("pts") {
                    let mut ppts: Vec<Pt> = Vec::new();
                    for pt_n in pts_n.find_all("xy") {
                        if let Some((qx, qy, _)) = parse_xy_pair(pt_n) {
                            let pt = Pt::new(qx, qy);
                            cy_pts.push(pt);
                            ppts.push(pt);
                        }
                    }
                    if ppts.len() >= 3 {
                        let mut poly_segs = Vec::with_capacity(ppts.len());
                        for k in 0..ppts.len() {
                            poly_segs.push((ppts[k], ppts[(k + 1) % ppts.len()]));
                        }
                        if let Some(mut slabs) = decompose_orthogonal_segments(&poly_segs) {
                            cy_prims.append(&mut slabs);
                        } else {
                            cy_prims.push(CourtyardPrim::from_bbox(BBox::from_pts(&ppts)));
                        }
                    }
                }
            } else {
                if let (Some(st), Some(en)) =
                    (item.find("start").and_then(parse_xy_pair), item.find("end").and_then(parse_xy_pair))
                {
                    let a = Pt::new(st.0, st.1);
                    let b = Pt::new(en.0, en.1);
                    cy_pts.push(a);
                    cy_pts.push(b);
                    cy_line_segs.push((a, b));
                }
            }
        }
        if !cy_line_segs.is_empty() {
            if let Some(mut slabs) = decompose_orthogonal_segments(&cy_line_segs) {
                cy_prims.append(&mut slabs);
            } else {
                let lpts: Vec<Pt> = cy_line_segs.iter().flat_map(|&(a, b)| [a, b]).collect();
                cy_prims.push(CourtyardPrim::from_bbox(BBox::from_pts(&lpts)));
            }
        }

        let mut pads = Vec::new();
        let mut pad_pts: Vec<Pt> = Vec::new();
        for pnode in child.find_all("pad") {
            let pch = pnode.children();
            if pch.len() < 4 {
                continue;
            }
            let pad_num = pch[1].as_str().unwrap_or("").to_string();
            let pad_kind = pch[2].as_str().unwrap_or("");
            let shape = pch[3].as_str().unwrap_or("rect").to_string();
            let is_npth = pad_kind == "np_thru_hole";
            let is_pth = pad_kind == "thru_hole";

            let (lx, ly, prot) = pnode
                .find("at")
                .and_then(parse_xy_pair)
                .unwrap_or((0.0, 0.0, 0.0));
            let orig_center = Pt::new(
                round4(pos.x + lx * cos_f + ly * sin_f),
                round4(pos.y - lx * sin_f + ly * cos_f),
            );
            let (w, h, _) = pnode
                .find("size")
                .and_then(parse_xy_pair)
                .unwrap_or((0.0, 0.0, 0.0));
            let rratio = pnode
                .find("roundrect_rratio")
                .and_then(|c| c.children().get(1))
                .and_then(|s| s.as_f64())
                .unwrap_or(0.25);
            let raw_net = pnode
                .find("net")
                .and_then(|n| n.children().last())
                .and_then(|s| s.as_str())
                .map(clean_net_name)
                .unwrap_or_default();
            let layers = if is_npth {
                Vec::new()
            } else {
                extract_layer_list(pnode)
            };

            let mut drill_dims = None;
            let mut drill_offset = (0.0, 0.0);
            if let Some(dr) = pnode.find("drill") {
                let nums: Vec<f64> = dr
                    .children()
                    .iter()
                    .skip(1)
                    .filter_map(|x| x.as_f64())
                    .collect();
                if let Some(&dx) = nums.first() {
                    let dy = nums.get(1).copied().unwrap_or(dx);
                    if dx > 0.0 && dy > 0.0 {
                        drill_dims = Some((dx, dy));
                    }
                }
                if let Some(off) = dr.find("offset") {
                    let (ox, oy, _) = parse_xy_pair(off).unwrap_or((0.0, 0.0, 0.0));
                    drill_offset = (ox, oy);
                }
            } else if is_npth && w > 0.0 && h > 0.0 {
                let (dx, dy) = if shape == "oval" { (w, h) } else { let d1 = w.max(h); (d1, d1) };
                drill_dims = Some((dx, dy));
            }

            let hw = w * 0.5;
            let hh = h * 0.5;
            pad_pts.push(Pt::new(lx - hw, ly - hh));
            pad_pts.push(Pt::new(lx + hw, ly + hh));

            pads.push(LocalPad {
                pad_num,
                lx,
                ly,
                orig_center,
                w,
                h,
                pad_rot_local: prot - frot,
                shape,
                rratio,
                layers,
                is_pth,
                is_npth,
                drill_dims,
                drill_offset,
                net_name: raw_net,
            });
        }

        let courtyard_local = if !cy_pts.is_empty() {
            BBox::from_pts(&cy_pts)
        } else if !pad_pts.is_empty() {
            BBox::from_pts(&pad_pts).expanded(0.25)
        } else {
            BBox { x0: -0.5, y0: -0.5, x1: 0.5, y1: 0.5 }
        };
        if cy_prims.is_empty() {
            cy_prims.push(CourtyardPrim::from_bbox(courtyard_local));
        }

        fps.push(FootprintInfo {
            ref_name,
            fp_id,
            pos,
            rot_deg: frot,
            side,
            courtyard_local,
            courtyard_prims: cy_prims,
            pads,
        });
    }
    fps.sort_by(|a, b| a.ref_name.cmp(&b.ref_name));
    Ok(fps)
}

/// Produce a modified `BoardModel` with updated footprint poses `(pos, rot_deg)` for every entry in `fps`.
#[allow(dead_code)]
pub fn apply_footprint_poses_to_board(
    base: &BoardModel,
    fps: &[FootprintInfo],
    poses: &[(Pt, f64)],
) -> BoardModel {
    apply_footprint_poses_and_swaps_to_board(base, fps, poses, &HashMap::new())
}

/// Produce a modified `BoardModel` with updated footprint poses `(pos, rot_deg)` and `(ref, pad_num) -> net_name` pin swaps.
pub fn apply_footprint_poses_and_swaps_to_board(
    base: &BoardModel,
    fps: &[FootprintInfo],
    poses: &[(Pt, f64)],
    pin_swaps: &HashMap<(String, String), String>,
) -> BoardModel {
    let mut out = base.clone();
    let mut used_pad = vec![false; out.pads.len()];
    let mut used_hole = vec![false; out.holes.len()];

    for (fi, fp) in fps.iter().enumerate() {
        let (new_pos, new_rot) = poses[fi];
        let pose_changed = dist(new_pos, fp.pos) >= 1e-6 || (new_rot - fp.rot_deg).abs() >= 1e-6;
        let rad = new_rot.to_radians();
        let cos_r = rad.cos();
        let sin_r = rad.sin();
        for lp in &fp.pads {
            let swap_net = pin_swaps.get(&(fp.ref_name.clone(), lp.pad_num.clone()));
            if !pose_changed && swap_net.is_none() {
                continue;
            }
            let (wx, wy, new_c, prot_new) = if pose_changed {
                let wx = round4(new_pos.x + lp.lx * cos_r + lp.ly * sin_r);
                let wy = round4(new_pos.y - lp.lx * sin_r + lp.ly * cos_r);
                (wx, wy, Pt::new(wx, wy), new_rot + lp.pad_rot_local)
            } else {
                (lp.orig_center.x, lp.orig_center.y, lp.orig_center, fp.rot_deg + lp.pad_rot_local)
            };

            if !lp.is_npth {
                let (poly_new, bb_new) = if pose_changed {
                    let poly = build_pad_poly(wx, wy, lp.w, lp.h, prot_new, &lp.shape, lp.rratio);
                    let bb = BBox::from_pts(&poly);
                    (Some(poly), Some(bb))
                } else {
                    (None, None)
                };
                for &lay in &lp.layers {
                    if let Some((pid, pad)) = out.pads.iter_mut().enumerate().find(|(pid, p)| {
                        !used_pad[*pid]
                            && p.layer == lay
                            && p.ref_name == fp.ref_name
                            && p.pad_num == lp.pad_num
                            && dist(p.center, lp.orig_center) < 0.015
                    }) {
                        used_pad[pid] = true;
                        if let (Some(poly), Some(bb)) = (&poly_new, &bb_new) {
                            pad.center = new_c;
                            pad.poly = poly.clone();
                            pad.bbox = *bb;
                        }
                        if let Some(new_net_raw) = swap_net {
                            let target_net = if new_net_raw == "NC" || new_net_raw.starts_with("unconnected-") {
                                format!("unconnected-({}-Pad{})", pad.ref_name, pad.pad_num)
                            } else {
                                clean_net_name(new_net_raw)
                            };
                            let nid = ensure_net(&target_net, &mut out.nets, &mut out.net_by_name);
                            pad.net_id = nid;
                            pad.net_name = target_net;
                        }
                    }
                }
            }

            if pose_changed {
                if let Some((dx, dy)) = lp.drill_dims {
                    let (ox, oy) = lp.drill_offset;
                    let hc_new = Pt::new(
                        round4(wx + ox * cos_r + oy * sin_r),
                        round4(wy - ox * sin_r + oy * cos_r),
                    );
                    let hc_orig = {
                        let orad = fp.rot_deg.to_radians();
                        let oc = orad.cos();
                        let os = orad.sin();
                        Pt::new(
                            round4(lp.orig_center.x + ox * oc + oy * os),
                            round4(lp.orig_center.y - ox * os + oy * oc),
                        )
                    };
                    if let Some((hid, hole)) = out.holes.iter_mut().enumerate().find(|(hid, h)| {
                        !used_hole[*hid]
                            && h.ref_name == fp.ref_name
                            && h.npth == lp.is_npth
                            && dist(h.xy, hc_orig) < 0.015
                    }) {
                        used_hole[hid] = true;
                        let (a, b, r) = drill_capsule_from_dims(hc_new, dx, dy, prot_new);
                        hole.xy = hc_new;
                        hole.a = a;
                        hole.b = b;
                        hole.r = r;
                    }
                }
            }
        }
    }

    if !pin_swaps.is_empty() {
        for n in &mut out.nets {
            n.pad_ids.clear();
        }
        for (pid, p) in out.pads.iter().enumerate() {
            if p.net_id < out.nets.len() {
                out.nets[p.net_id].pad_ids.push(pid);
            }
        }
    }

    let mut pad_grid = [
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
        SpatialGrid::new(1.0),
    ];
    for (pid, p) in out.pads.iter().enumerate() {
        pad_grid[p.layer].insert(pid, p.bbox);
    }
    out.pad_grid = pad_grid;
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn test_kicad_pcb_loader_clean_slate_and_parity() {
        let pcb = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../probepen_ai.kicad_pcb");
        if !pcb.is_file() {
            return;
        }
        let bm = parse_kicad_pcb(&pcb).expect("parse probepen_ai.kicad_pcb");
        assert_eq!(bm.pads.len(), 782);
        assert_eq!(bm.holes.len(), 63);
        assert_eq!(bm.areas.len(), 8);
        assert_eq!(bm.zones.len(), 14);
        assert_eq!(bm.fixed_segs.len(), 51);
        assert_eq!(bm.fixed_vias.len(), 18);
        assert!((bm.length - 125.0).abs() < 0.05);
        assert!((bm.width - 17.6).abs() < 0.05);

        let sw_slots: Vec<&Hole> = bm
            .holes
            .iter()
            .filter(|h| matches!(h.ref_name.as_str(), "SW1" | "SW2" | "SW3" | "SW4") && h.is_slot())
            .collect();
        assert_eq!(sw_slots.len(), 8);
        for h in sw_slots {
            assert!(!h.npth, "expected plated slot on {}", h.ref_name);
            assert!((h.r - 0.25).abs() < 1e-3, "sw slot radius {}", h.r);
            assert!((h.a.x - h.b.x).abs() < 1e-3, "expected vertical slot {:?}->{:?}", h.a, h.b);
            assert!((dist(h.a, h.b) - 0.50).abs() < 1e-3, "sw slot len {}", dist(h.a, h.b));
        }

        let j1_slots: Vec<&Hole> = bm
            .holes
            .iter()
            .filter(|h| h.ref_name == "J1" && h.is_slot())
            .collect();
        assert_eq!(j1_slots.len(), 4);
        let mut slot_lens: Vec<f64> = j1_slots
            .iter()
            .map(|h| {
                assert!((h.r - 0.30).abs() < 1e-3, "slot radius {}", h.r);
                assert!((h.a.y - h.b.y).abs() < 1e-3, "expected horizontal slot {:?}->{:?}", h.a, h.b);
                dist(h.a, h.b)
            })
            .collect();
        slot_lens.sort_by(|a, b| a.total_cmp(b));
        assert!((slot_lens[0] - 0.60).abs() < 1e-3);
        assert!((slot_lens[1] - 0.60).abs() < 1e-3);
        assert!((slot_lens[2] - 1.10).abs() < 1e-3);
        assert!((slot_lens[3] - 1.10).abs() < 1e-3);

        let l1_keepout = bm
            .areas
            .iter()
            .find(|a| a.name == "regulator inductor no-pour")
            .expect("regulator inductor no-pour area present");
        assert!(l1_keepout.no_pour && l1_keepout.layers[crate::model::LAYER_F]);
        assert!(!l1_keepout.polys.is_empty());
        let l1_poly = &l1_keepout.polys[0];
        assert!(crate::geom::in_poly(Pt::new(89.5 + 9.4, 3.0), l1_poly));
        assert!(crate::geom::in_poly(Pt::new(89.5 + 8.8, 3.0), l1_poly));
        assert!(!crate::geom::in_poly(Pt::new(89.5 + 7.2, 2.0), l1_poly));
    }
}
