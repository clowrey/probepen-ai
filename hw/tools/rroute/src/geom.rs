use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pt {
    pub x: f64,
    pub y: f64,
}

impl Pt {
    #[inline]
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct BBox {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
}

impl BBox {
    pub fn from_pts(pts: &[Pt]) -> Self {
        let mut x0 = f64::INFINITY;
        let mut y0 = f64::INFINITY;
        let mut x1 = f64::NEG_INFINITY;
        let mut y1 = f64::NEG_INFINITY;
        for p in pts {
            if p.x < x0 { x0 = p.x; }
            if p.y < y0 { y0 = p.y; }
            if p.x > x1 { x1 = p.x; }
            if p.y > y1 { y1 = p.y; }
        }
        Self { x0, y0, x1, y1 }
    }

    pub fn expanded(self, pad: f64) -> Self {
        Self {
            x0: self.x0 - pad,
            y0: self.y0 - pad,
            x1: self.x1 + pad,
            y1: self.y1 + pad,
        }
    }

    #[inline]
    pub fn overlaps(&self, other: &Self) -> bool {
        self.x0 <= other.x1 && self.x1 >= other.x0 && self.y0 <= other.y1 && self.y1 >= other.y0
    }
}

#[inline]
pub fn dist(a: Pt, b: Pt) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

#[inline]
pub fn pt_seg_dist(p: Pt, a: Pt, b: Pt) -> f64 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 {
        return dist(p, a);
    }
    let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / l2).clamp(0.0, 1.0);
    let qx = a.x + t * dx;
    let qy = a.y + t * dy;
    (p.x - qx).hypot(p.y - qy)
}

#[inline]
fn cross(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    ax * by - ay * bx
}

#[inline]
pub fn seg_cross(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    let abx = b.x - a.x;
    let aby = b.y - a.y;
    let cdx = d.x - c.x;
    let cdy = d.y - c.y;
    let d1 = cross(abx, aby, c.x - a.x, c.y - a.y);
    let d2 = cross(abx, aby, d.x - a.x, d.y - a.y);
    let d3 = cross(cdx, cdy, a.x - c.x, a.y - c.y);
    let d4 = cross(cdx, cdy, b.x - c.x, b.y - c.y);
    (d1 * d2 < 0.0) && (d3 * d4 < 0.0)
}

#[inline]
pub fn seg_seg_dist(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
    if seg_cross(a, b, c, d) {
        return 0.0;
    }
    pt_seg_dist(a, c, d)
        .min(pt_seg_dist(b, c, d))
        .min(pt_seg_dist(c, a, b))
        .min(pt_seg_dist(d, a, b))
}

#[inline]
pub fn in_poly(p: Pt, poly: &[Pt]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let a = poly[i];
        let b = poly[j];
        if (a.y > p.y) != (b.y > p.y) {
            let xi = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if xi > p.x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Unsigned distance from point to polygon (0.0 if inside).
#[inline]
pub fn pt_poly_dist(p: Pt, poly: &[Pt]) -> f64 {
    if in_poly(p, poly) {
        return 0.0;
    }
    pt_poly_boundary_dist(p, poly)
}

#[inline]
pub fn pt_poly_boundary_dist(p: Pt, poly: &[Pt]) -> f64 {
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let d = pt_seg_dist(p, a, b);
        if d < best {
            best = d;
        }
    }
    best
}

/// Signed distance to polygon: positive inside, negative outside.
#[inline]
pub fn pt_poly_signed_dist(p: Pt, poly: &[Pt]) -> f64 {
    let d = pt_poly_boundary_dist(p, poly);
    if in_poly(p, poly) {
        d
    } else {
        -d
    }
}

#[inline]
pub fn seg_poly_dist(a: Pt, b: Pt, poly: &[Pt]) -> f64 {
    if in_poly(a, poly) || in_poly(b, poly) {
        return 0.0;
    }
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % n];
        let d = seg_seg_dist(a, b, p0, p1);
        if d == 0.0 {
            return 0.0;
        }
        if d < best {
            best = d;
        }
    }
    best
}

/// Octilinear direction index 0..7, or None if off-angle.
/// 0:(+1,0), 1:(+1,+1), 2:(0,+1), 3:(-1,+1), 4:(-1,0), 5:(-1,-1), 6:(0,-1), 7:(+1,-1)
pub fn octi_dir(dx: f64, dy: f64) -> Option<u8> {
    let l = dx.hypot(dy);
    if l < 1e-7 {
        return None;
    }
    if dy.abs() < 1e-3 {
        return Some(if dx > 0.0 { 0 } else { 4 });
    }
    if dx.abs() < 1e-3 {
        return Some(if dy > 0.0 { 2 } else { 6 });
    }
    if (dx.abs() - dy.abs()).abs() < 2e-3 {
        return Some(if dx > 0.0 {
            if dy > 0.0 { 1 } else { 7 }
        } else {
            if dy > 0.0 { 3 } else { 5 }
        });
    }
    None
}

#[inline]
pub fn octi_turn_steps(d0: u8, d1: u8) -> u8 {
    let diff = (d0 as i8 - d1 as i8).rem_euclid(8) as u8;
    diff.min(8 - diff)
}

/// Spatial hash grid over 1.0 mm cells for fast continuous geometry queries.
#[derive(Debug, Clone)]
pub struct SpatialGrid {
    cell_size: f64,
    buckets: HashMap<(i32, i32), Vec<usize>>,
}

impl SpatialGrid {
    pub fn new(cell_size: f64) -> Self {
        Self {
            cell_size,
            buckets: HashMap::new(),
        }
    }

    pub fn insert(&mut self, id: usize, bb: BBox) {
        let i0 = (bb.x0 / self.cell_size).floor() as i32;
        let i1 = (bb.x1 / self.cell_size).floor() as i32;
        let j0 = (bb.y0 / self.cell_size).floor() as i32;
        let j1 = (bb.y1 / self.cell_size).floor() as i32;
        for i in i0..=i1 {
            for j in j0..=j1 {
                self.buckets.entry((i, j)).or_default().push(id);
            }
        }
    }

    pub fn query_pt(&self, p: Pt, radius: f64, out: &mut Vec<usize>, seen: &mut Vec<u32>, stamp: u32) {
        out.clear();
        let i0 = ((p.x - radius) / self.cell_size).floor() as i32;
        let i1 = ((p.x + radius) / self.cell_size).floor() as i32;
        let j0 = ((p.y - radius) / self.cell_size).floor() as i32;
        let j1 = ((p.y + radius) / self.cell_size).floor() as i32;
        for i in i0..=i1 {
            for j in j0..=j1 {
                if let Some(list) = self.buckets.get(&(i, j)) {
                    for &id in list {
                        if seen[id] != stamp {
                            seen[id] = stamp;
                            out.push(id);
                        }
                    }
                }
            }
        }
    }

    pub fn query_bbox(&self, bb: BBox, out: &mut Vec<usize>, seen: &mut Vec<u32>, stamp: u32) {
        out.clear();
        let i0 = (bb.x0 / self.cell_size).floor() as i32;
        let i1 = (bb.x1 / self.cell_size).floor() as i32;
        let j0 = (bb.y0 / self.cell_size).floor() as i32;
        let j1 = (bb.y1 / self.cell_size).floor() as i32;
        for i in i0..=i1 {
            for j in j0..=j1 {
                if let Some(list) = self.buckets.get(&(i, j)) {
                    for &id in list {
                        if seen[id] != stamp {
                            seen[id] = stamp;
                            out.push(id);
                        }
                    }
                }
            }
        }
    }
}

#[inline]
pub fn angle_in_sweep(ang: f64, a0: f64, a1: f64) -> bool {
    let lo = a0.min(a1);
    let span = (a1 - a0).abs();
    let two_pi = 2.0 * std::f64::consts::PI;
    let d = (ang - lo).rem_euclid(two_pi);
    d <= span + 1e-9 || d >= two_pi - 1e-9
}

#[inline]
pub fn pt_arc_dist(p: Pt, c: Pt, r: f64, a0: f64, a1: f64, start: Pt, end: Pt) -> f64 {
    let ang = (p.y - c.y).atan2(p.x - c.x);
    if angle_in_sweep(ang, a0, a1) {
        ((p.x - c.x).hypot(p.y - c.y) - r).abs()
    } else {
        dist(p, start).min(dist(p, end))
    }
}

pub fn seg_arc_dist(sa: Pt, sb: Pt, c: Pt, r: f64, a0: f64, a1: f64, start: Pt, end: Pt) -> f64 {
    let mut best = pt_arc_dist(sa, c, r, a0, a1, start, end)
        .min(pt_arc_dist(sb, c, r, a0, a1, start, end))
        .min(pt_seg_dist(start, sa, sb))
        .min(pt_seg_dist(end, sa, sb));
    let dx = sb.x - sa.x;
    let dy = sb.y - sa.y;
    let l2 = dx * dx + dy * dy;
    if l2 > 1e-12 {
        let t_c = (((c.x - sa.x) * dx + (c.y - sa.y) * dy) / l2).clamp(0.0, 1.0);
        let qc = Pt::new(sa.x + t_c * dx, sa.y + t_c * dy);
        let ang_c = (qc.y - c.y).atan2(qc.x - c.x);
        if angle_in_sweep(ang_c, a0, a1) {
            best = best.min((dist(qc, c) - r).abs());
        }
        let fx = sa.x - c.x;
        let fy = sa.y - c.y;
        let b = 2.0 * (fx * dx + fy * dy);
        let qc_term = fx * fx + fy * fy - r * r;
        let disc = b * b - 4.0 * l2 * qc_term;
        if disc >= 0.0 {
            let sdisc = disc.sqrt();
            for &t in &[(-b - sdisc) / (2.0 * l2), (-b + sdisc) / (2.0 * l2)] {
                if (0.0..=1.0).contains(&t) {
                    let ix = sa.x + t * dx;
                    let iy = sa.y + t * dy;
                    let ang = (iy - c.y).atan2(ix - c.x);
                    if angle_in_sweep(ang, a0, a1) {
                        return 0.0;
                    }
                }
            }
        }
    }
    for k in 1..8 {
        let ang = a0 + (a1 - a0) * (k as f64) / 8.0;
        let ap = Pt::new(c.x + r * ang.cos(), c.y + r * ang.sin());
        best = best.min(pt_seg_dist(ap, sa, sb));
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn test_pt_and_seg_arc_dist() {
        // Quarter circle centered at (0, 0), r=2.0, from 0 to pi/2
        let c = Pt::new(0.0, 0.0);
        let r = 2.0;
        let start = Pt::new(2.0, 0.0);
        let end = Pt::new(0.0, 2.0);
        // Point inside quadrant outside arc along 45 deg
        let p_in = Pt::new(3.0_f64.sqrt() * 2.0, 3.0_f64.sqrt() * 2.0);
        let d_in = pt_arc_dist(p_in, c, r, 0.0, FRAC_PI_2, start, end);
        assert!((d_in - (2.0 * 6.0_f64.sqrt() - 2.0)).abs() < 1e-6);
        // Point outside quadrant (negative y) -> closest is start (2, 0)
        let d_out = pt_arc_dist(Pt::new(2.0, -1.0), c, r, 0.0, FRAC_PI_2, start, end);
        assert!((d_out - 1.0).abs() < 1e-6);
        // Horizontal segment tangent at top -> intersection at (sqrt(2), sqrt(2))
        let d_sec = seg_arc_dist(
            Pt::new(0.0, 1.0),
            Pt::new(3.0, 1.0),
            c,
            r,
            0.0,
            FRAC_PI_2,
            start,
            end,
        );
        assert!(d_sec < 1e-9);
        // Horizontal segment y=3.0 above arc top (0, 2) -> distance 1.0
        let d_top = seg_arc_dist(
            Pt::new(-1.0, 3.0),
            Pt::new(3.0, 3.0),
            c,
            r,
            0.0,
            FRAC_PI_2,
            start,
            end,
        );
        assert!((d_top - 1.0).abs() < 1e-6);
    }
}
