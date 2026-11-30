use crate::geom::{dist, in_poly, pt_poly_dist, pt_seg_dist, seg_poly_dist, seg_seg_dist, Pt};
use crate::model::{BoardModel, NetRole, LAYER_B, LAYER_F, LAYER_IN1};

#[derive(Debug, Clone)]
pub struct Cluster {
    pub id: usize,
    pub pad_ids: Vec<usize>,
    /// Anchor points `(layer, pt)` representing pads, fixed tracks, or fixed vias in this cluster.
    pub anchors: Vec<(usize, Pt)>,
    pub has_inner_plane_tap: bool,
    pub on_nose: bool,
}

#[derive(Debug, Clone)]
pub struct NetTask {
    pub net_id: usize,
    pub clusters: Vec<Cluster>,
}

struct Dsu {
    parent: Vec<usize>,
}

impl Dsu {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }
    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

pub fn build_net_tasks(board: &BoardModel) -> Vec<NetTask> {
    let mut tasks = Vec::new();
    for net in &board.nets {
        if net.role == NetRole::UnusedNc || net.pad_ids.is_empty() {
            continue;
        }
        let pids = &net.pad_ids;
        let seg_ids: Vec<usize> = board
            .fixed_segs
            .iter()
            .enumerate()
            .filter(|(_, s)| s.net_id == net.id)
            .map(|(i, _)| i)
            .collect();
        let via_ids: Vec<usize> = board
            .fixed_vias
            .iter()
            .enumerate()
            .filter(|(_, v)| v.net_id == net.id)
            .map(|(i, _)| i)
            .collect();
        // Fixed zones (regulator_* on F.Cu, and B +3V3_DIG under MCU on B.Cu)
        let fzone_ids: Vec<usize> = board
            .zones
            .iter()
            .enumerate()
            .filter(|(_, z)| {
                z.net_id == net.id
                    && (z.name.starts_with("regulator ")
                        || z.name == "In2 +3V3_DIG under MCU"
                        || z.name == "B +3V3_DIG under MCU")
            })
            .map(|(i, _)| i)
            .collect();

        let np = pids.len();
        let ns = seg_ids.len();
        let nv = via_ids.len();
        let nz = fzone_ids.len();
        let total = np + ns + nv + nz;
        let mut dsu = Dsu::new(total);

        // 1. Pad-to-pad unions (overlapping on same layer, or PTH sharing same drill xy)
        for i in 0..np {
            let pa = &board.pads[pids[i]];
            for j in (i + 1)..np {
                let pb = &board.pads[pids[j]];
                if pa.pth && pb.pth && dist(pa.center, pb.center) < 0.05 {
                    dsu.union(i, j);
                    continue;
                }
                if pa.layer == pb.layer && pa.bbox.overlaps(&pb.bbox) {
                    let touches = pa.poly.iter().any(|&q| pt_poly_dist(q, &pb.poly) < 0.01)
                        || pb.poly.iter().any(|&q| pt_poly_dist(q, &pa.poly) < 0.01)
                        || in_poly(pa.center, &pb.poly)
                        || in_poly(pb.center, &pa.poly);
                    if touches {
                        dsu.union(i, j);
                    }
                }
            }
        }

        // 2. Fixed seg to fixed seg
        for i in 0..ns {
            let sa = &board.fixed_segs[seg_ids[i]];
            for j in (i + 1)..ns {
                let sb = &board.fixed_segs[seg_ids[j]];
                if sa.layer == sb.layer && seg_seg_dist(sa.a, sa.b, sb.a, sb.b) < (sa.width + sb.width) * 0.5 + 0.01 {
                    dsu.union(np + i, np + j);
                }
            }
        }

        // 3. Fixed seg to pad
        for i in 0..ns {
            let s = &board.fixed_segs[seg_ids[i]];
            for j in 0..np {
                let p = &board.pads[pids[j]];
                if s.layer == p.layer {
                    if let Some(poly) = Some(&p.poly) {
                        if seg_poly_dist(s.a, s.b, poly) < s.width * 0.5 + 0.02 {
                            dsu.union(np + i, j);
                        }
                    }
                }
            }
        }

        // 4. Fixed via to pad, seg
        for i in 0..nv {
            let v = &board.fixed_vias[via_ids[i]];
            let vr = v.size * 0.5;
            for j in 0..np {
                let p = &board.pads[pids[j]];
                if pt_poly_dist(v.xy, &p.poly) < vr + 0.01 {
                    dsu.union(np + ns + i, j);
                }
            }
            for j in 0..ns {
                let s = &board.fixed_segs[seg_ids[j]];
                if pt_seg_dist(v.xy, s.a, s.b) < vr + s.width * 0.5 + 0.01 {
                    dsu.union(np + ns + i, np + j);
                }
            }
        }

        // 5. Fixed zones (regulator_* on F.Cu, B +3V3_DIG under MCU on B.Cu)
        for i in 0..nz {
            let z = &board.zones[fzone_ids[i]];
            let znode = np + ns + nv + i;
            for poly in &z.polys {
                for j in 0..np {
                    let p = &board.pads[pids[j]];
                    if z.layers[p.layer] && p.poly.iter().any(|&q| pt_poly_dist(q, poly) < 0.02) {
                        dsu.union(znode, j);
                    }
                }
                for j in 0..ns {
                    let s = &board.fixed_segs[seg_ids[j]];
                    if z.layers[s.layer] && seg_poly_dist(s.a, s.b, poly) < s.width * 0.5 + 0.02 {
                        dsu.union(znode, np + j);
                    }
                }
                for j in 0..nv {
                    let v = &board.fixed_vias[via_ids[j]];
                    if pt_poly_dist(v.xy, poly) < v.size * 0.5 + 0.01 {
                        dsu.union(znode, np + ns + j);
                    }
                }
            }
        }

        // Group items by DSU root
        let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
        for idx in 0..total {
            let r = dsu.find(idx);
            groups.entry(r).or_default().push(idx);
        }

        let mut clusters = Vec::new();
        for (_root, items) in groups {
            let mut pad_ids = Vec::new();
            let mut anchors = Vec::new();
            let mut has_tap = false;
            let mut on_nose = false;
            let mut has_real_pad_or_copper = false;

            for idx in items {
                if idx < np {
                    has_real_pad_or_copper = true;
                    let pid = pids[idx];
                    pad_ids.push(pid);
                    let p = &board.pads[pid];
                    anchors.push((p.layer, p.center));
                    if p.center.x < board.afe_cutout_x.1 + 0.3 {
                        on_nose = true;
                    }
                    if p.pth && net.role == NetRole::GroundPlane {
                        let in_inner_plane = board.zones.iter().any(|z| {
                            z.net_id == net.id
                                && z.layers[LAYER_IN1]
                                && z.polys.iter().any(|poly| in_poly(p.center, poly))
                        });
                        let in_ko = board.areas.iter().any(|a| {
                            a.no_pour
                                && a.layers[LAYER_IN1]
                                && a.polys.iter().any(|poly| in_poly(p.center, poly))
                        });
                        if in_inner_plane && !in_ko {
                            has_tap = true;
                        }
                    }
                } else if idx < np + ns {
                    has_real_pad_or_copper = true;
                    let s = &board.fixed_segs[seg_ids[idx - np]];
                    anchors.push((s.layer, s.a));
                    anchors.push((s.layer, s.b));
                } else if idx < np + ns + nv {
                    has_real_pad_or_copper = true;
                    let v = &board.fixed_vias[via_ids[idx - np - ns]];
                    anchors.push((LAYER_F, v.xy));
                    anchors.push((crate::model::LAYER_IN2, v.xy));
                    anchors.push((LAYER_B, v.xy));
                    if net.role == NetRole::GroundPlane {
                        has_tap = true;
                    }
                } else {
                    // Fixed zone alone without any pad/via shouldn't become an orphan cluster
                }
            }

            if !has_real_pad_or_copper {
                continue;
            }
            let cid = clusters.len();
            clusters.push(Cluster {
                id: cid,
                pad_ids,
                anchors,
                has_inner_plane_tap: has_tap,
                on_nose,
            });
        }

        if clusters.len() <= 1 && net.role != NetRole::GroundPlane {
            continue;
        }
        // Check if GroundPlane has any cluster that needs routing
        if net.role == NetRole::GroundPlane && clusters.iter().all(|c| c.has_inner_plane_tap) {
            continue;
        }

        tasks.push(NetTask {
            net_id: net.id,
            clusters,
        });
    }
    tasks
}
