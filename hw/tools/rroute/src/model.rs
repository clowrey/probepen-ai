use std::collections::HashMap;
use crate::geom::{dist, pt_arc_dist, pt_seg_dist, seg_arc_dist, seg_seg_dist, BBox, Pt, SpatialGrid};
use crate::json::Json;

pub const LAYERS: [&str; 4] = ["F", "In1", "In2", "B"];
pub const LAYER_F: usize = 0;
pub const LAYER_IN1: usize = 1;
pub const LAYER_IN2: usize = 2;
pub const LAYER_B: usize = 3;

pub const VIA_DIAM: f64 = 0.45;
pub const VIA_DRILL: f64 = 0.25;
pub const VIA_PAD_R: f64 = 0.225;
pub const VIA_DRILL_R: f64 = 0.125;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NetRole {
    HvInput,
    Crystal,
    UsbMcuPair,
    UsbConnPair,
    AdcBus,
    AfeSumming,
    AfeSignal,
    PowerLocal,
    DigitalFast,
    DigitalSlow,
    In2SupplyRail,
    GroundPlane,
    UnusedNc,
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct Pad {
    pub id: usize,
    pub ref_name: String,
    pub pad_num: String,
    pub net_id: usize,
    pub net_name: String,
    pub layer: usize,
    pub center: Pt,
    pub bbox: BBox,
    pub poly: Vec<Pt>,
    pub clr: f64,
    pub pth: bool,
    pub is_thermal_ep: bool,
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct Hole {
    pub net_id: Option<usize>,
    pub net_name: String,
    pub xy: Pt,
    pub a: Pt,
    pub b: Pt,
    pub r: f64,
    pub npth: bool,
    pub ref_name: String,
}

#[allow(dead_code)]
impl Hole {
    pub fn is_slot(&self) -> bool {
        dist(self.a, self.b) > 1e-4
    }

    pub fn half_extent(&self) -> f64 {
        0.5 * dist(self.a, self.b) + self.r
    }

    pub fn dist_from_pt(&self, p: Pt) -> f64 {
        if self.is_slot() {
            pt_seg_dist(p, self.a, self.b) - self.r
        } else {
            dist(p, self.xy) - self.r
        }
    }

    pub fn dist_from_seg(&self, s0: Pt, s1: Pt) -> f64 {
        if self.is_slot() {
            seg_seg_dist(s0, s1, self.a, self.b) - self.r
        } else {
            pt_seg_dist(self.xy, s0, s1) - self.r
        }
    }

    pub fn dist_from_arc(&self, c: Pt, r: f64, a0: f64, a1: f64, start: Pt, end: Pt) -> f64 {
        if self.is_slot() {
            seg_arc_dist(self.a, self.b, c, r, a0, a1, start, end) - self.r
        } else {
            pt_arc_dist(self.xy, c, r, a0, a1, start, end) - self.r
        }
    }
}

#[derive(Debug, Clone)]
pub struct RuleArea {
    pub name: String,
    pub layers: [bool; 4],
    pub no_tracks: bool,
    pub no_vias: bool,
    pub no_pour: bool,
    pub no_footprints: bool,
    pub polys: Vec<Vec<Pt>>,
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct ZoneDef {
    pub name: String,
    pub net_id: usize,
    pub net_name: String,
    pub priority: i32,
    pub clearance: f64,
    pub layers: [bool; 4],
    pub polys: Vec<Vec<Pt>>,
}

#[derive(Debug, Clone)]
pub struct Seg {
    pub net_id: usize,
    pub layer: usize,
    pub width: f64,
    pub a: Pt,
    pub b: Pt,
    pub fixed: bool,
}

#[derive(Debug, Clone)]
pub struct ArcSeg {
    pub net_id: usize,
    pub layer: usize,
    pub width: f64,
    pub start: Pt,
    pub mid: Pt,
    pub end: Pt,
    pub fixed: bool,
}

impl ArcSeg {
    /// Returns `(center, radius, a0, a1_unwrapped)` where sweep goes from `a0` through `am` to `a1_unwrapped`.
    pub fn circle_geom(&self) -> Option<(Pt, f64, f64, f64)> {
        let (p1, pm, p2) = (self.start, self.mid, self.end);
        let d = 2.0 * (p1.x * (pm.y - p2.y) + pm.x * (p2.y - p1.y) + p2.x * (p1.y - pm.y));
        if d.abs() < 1e-9 {
            return None;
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
        let two_pi = 2.0 * std::f64::consts::PI;
        let norm = |mut t: f64| {
            while t < a0 {
                t += two_pi;
            }
            while t >= a0 + two_pi {
                t -= two_pi;
            }
            t
        };
        let am_n = norm(am);
        let mut a1_n = norm(a1);
        if am_n > a1_n {
            a1_n -= two_pi;
        }
        Some((Pt::new(ux, uy), r, a0, a1_n))
    }

    pub fn length_mm(&self) -> f64 {
        if let Some((_, r, a0, a1)) = self.circle_geom() {
            r * (a1 - a0).abs()
        } else {
            (self.end.x - self.start.x).hypot(self.end.y - self.start.y)
        }
    }

    pub fn to_chords(&self, max_step_mm: f64) -> Vec<Pt> {
        if let Some((c, r, a0, a1)) = self.circle_geom() {
            let arc_len = r * (a1 - a0).abs();
            let steps = ((arc_len / max_step_mm.max(0.02)).ceil() as usize).clamp(4, 32);
            (0..=steps)
                .map(|k| {
                    let t = a0 + (a1 - a0) * (k as f64) / (steps as f64);
                    Pt::new(c.x + r * t.cos(), c.y + r * t.sin())
                })
                .collect()
        } else {
            vec![self.start, self.end]
        }
    }
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct PolyZone {
    pub name: String,
    pub net_id: usize,
    pub layer: usize,
    pub priority: i32,
    pub clearance: f64,
    pub min_thickness: f64,
    pub outline: Vec<Pt>,
    pub filled: Vec<Vec<Pt>>,
}

#[derive(Debug, Clone)]
pub struct Via {
    pub net_id: usize,
    pub xy: Pt,
    pub size: f64,
    pub drill: f64,
    pub fixed: bool,
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct NetInfo {
    pub id: usize,
    pub name: String,
    pub netclass: String,
    pub role: NetRole,
    pub is_analog: bool,
    pub is_hv: bool,
    pub is_nose_ok: bool,
    pub is_supply_plane: bool,
    pub outer_width: f64,
    pub in2_width: f64,
    pub pad_ids: Vec<usize>,
}

#[allow(dead_code)]
#[derive(Clone)]
pub struct BoardModel {
    pub length: f64,
    pub width: f64,
    pub ux: f64,
    pub uy: f64,
    pub ad9288_xy: Pt,
    pub afe_cutout_x: (f64, f64),
    pub afe_cutout_y: (f64, f64),
    pub edge: Vec<Vec<Pt>>,
    pub pads: Vec<Pad>,
    pub holes: Vec<Hole>,
    pub areas: Vec<RuleArea>,
    pub zones: Vec<ZoneDef>,
    pub fixed_segs: Vec<Seg>,
    pub fixed_vias: Vec<Via>,
    pub nets: Vec<NetInfo>,
    pub net_by_name: HashMap<String, usize>,
    pub pad_grid: [SpatialGrid; 4],
    pub fixed_seg_grid: [SpatialGrid; 4],
}

pub fn layer_idx(name: &str) -> usize {
    match name {
        "F" | "F.Cu" => LAYER_F,
        "In1" | "In1.Cu" => LAYER_IN1,
        "In2" | "In2.Cu" => LAYER_IN2,
        "B" | "B.Cu" => LAYER_B,
        _ => panic!("unknown layer {name}"),
    }
}

pub fn infer_netclass(name: &str) -> &'static str {
    if matches!(
        name,
        "GND"
            | "AGND"
            | "VBUS_RAW"
            | "VREG_LX"
            | "VREG_AVDD"
            | "ADC_AVDD"
            | "+5V_VBUS"
            | "+5V_ANA_IN"
            | "+3V3_DIG"
            | "+3V3_ANA"
            | "+3V0_REF"
            | "+3V3_POD"
            | "+1V1_CORE"
    ) {
        return "POWER";
    }
    if matches!(name, "USB_DP" | "USB_DM" | "USB_CONN_DP" | "USB_CONN_DM") {
        return "USB";
    }
    if matches!(
        name,
        "LCD_MOSI"
            | "LCD_SCK"
            | "ADC_CLK_MCU"
            | "ADC_ENCA"
            | "ADC_CLKB_MCU"
            | "ADC_ENCB"
    ) || name.starts_with("ADCA_D")
        || name.starts_with("ADCB_D")
    {
        return "HIGHSPEED";
    }
    if matches!(
        name,
        "ADCA_INP" | "ADCB_INP" | "ADC_VREF" | "REFBUF_B" | "REF_SET" | "REF_MID" | "REF_MID_DRV" | "REF_T1" | "REF_T2"
    ) || name.starts_with("CH1_")
        || name.starts_with("CH2_")
    {
        return "ANALOG";
    }
    "LV"
}

pub fn classify_net(name: &str, netclass: &str) -> (NetRole, f64, f64) {
    if name.starts_with("__NC__") {
        return (NetRole::UnusedNc, 0.15, 0.15);
    }
    let usb_w = usb_diff_pair_spec().w_mm;
    match name {
        "CH1_TIP" | "CH2_TIP" => (NetRole::HvInput, 0.25, 0.25),
        "CH1_HV_MID" | "CH2_HV_MID" => (NetRole::HvInput, 0.22, 0.22),
        "XIN" | "XOUT_RAW" | "XOUT_XTAL" => (NetRole::Crystal, 0.15, 0.15),
        "USB_DM" | "USB_DP" => (NetRole::UsbMcuPair, usb_w, usb_w),
        "USB_CONN_DP" | "USB_CONN_DM" => (NetRole::UsbConnPair, usb_w, usb_w),
        "ADC_CLK_MCU" | "ADC_CLKB_MCU" => (NetRole::AdcBus, 0.13, 0.13),
        "ADC_ENCA" | "ADC_ENCB" => (NetRole::AdcBus, 0.15, 0.15),
        n if n.starts_with("ADCA_D") || n.starts_with("ADCB_D") => (NetRole::AdcBus, 0.13, 0.13),
        "CH1_FB" | "CH2_FB" | "CH1_INV" | "CH2_INV" | "CH1_SW_LO" | "CH2_SW_LO" | "ADCA_INP"
        | "ADCB_INP" | "ADC_VREF" => (NetRole::AfeSumming, 0.15, 0.15),
        "CH1_OUT" | "CH2_OUT" | "CH1_VBUF" | "CH2_VBUF" => (NetRole::AfeSignal, 0.18, 0.18),
        "VBUS_RAW" => (NetRole::PowerLocal, 0.35, 0.35),
        "+5V_ANA_IN" | "+3V3_POD" => (NetRole::PowerLocal, 0.30, 0.30),
        "LCD_LEDA" => (NetRole::PowerLocal, 0.25, 0.25),
        "+1V1_CORE" | "VREG_LX" => (NetRole::PowerLocal, 0.22, 0.22),
        "ADC_AVDD" | "LED1_A" | "LED2_A" => (NetRole::PowerLocal, 0.20, 0.20),
        "VREG_AVDD" => (NetRole::PowerLocal, 0.18, 0.18),
        "LCD_SCK" | "LCD_MOSI" => (NetRole::DigitalFast, 0.15, 0.15),
        "+5V_VBUS" => (NetRole::In2SupplyRail, 0.25, 0.30),
        "+3V3_DIG" => (NetRole::In2SupplyRail, 0.25, 0.50),
        "+3V3_ANA" => (NetRole::In2SupplyRail, 0.25, 0.45),
        "+3V0_REF" => (NetRole::In2SupplyRail, 0.20, 0.30),
        "GND" | "AGND" => (NetRole::GroundPlane, 0.20, 0.20),
        _ if netclass == "ANALOG" => (NetRole::AfeSignal, 0.15, 0.15),
        _ => (NetRole::DigitalSlow, 0.15, 0.15),
    }
}

pub fn is_nose_ok(name: &str) -> bool {
    matches!(
        name,
        "CH1_TIP"
            | "CH1_HV_MID"
            | "CH1_VDIV"
            | "CH2_TIP"
            | "CH2_HV_MID"
            | "CH2_VDIV"
            | "REF_MID"
            | "CH1_LEGA"
            | "CH2_LEGA"
            | "LED1_A"
            | "LED2_A"
            | "+3V0_REF"
            | "AGND"
            | "+3V3_ANA"
    )
}

/// CellKeeper RP2354B core buck regulator copper (offsets relative to U1 center).
pub const REG_CK_TRACKS: &[(&str, &str, f64, f64, f64, f64, f64)] = &[
    ("+1V1_CORE", "B", 0.4, 3.0333, 2.5913, 3.0333, 1.9),
    ("+1V1_CORE", "B", 0.4, 3.042, 2.5999, 3.0333, 2.5913),
    ("+1V1_CORE", "B", 0.4, 6.8765, 1.9, 3.0333, 1.9),
    ("+1V1_CORE", "B", 0.4, 7.17, 1.6065, 6.8765, 1.9),
    ("+1V1_CORE", "F", 0.15, 4.8965, 2.2, 5.3422, 2.2),
    ("+1V1_CORE", "F", 0.15, 5.3422, 2.2, 5.5657, 1.9765),
    ("+1V1_CORE", "F", 0.15, 5.5657, 1.9765, 6.27, 1.9765),
    ("+1V1_CORE", "F", 0.15, 6.27, 1.9765, 6.62, 2.3265),
    ("+1V1_CORE", "F", 0.15, 6.62, 2.3265, 6.62, 2.4915),
    ("+1V1_CORE", "F", 0.2, -4.8965, 0.6, -2.9667, 0.6),
    ("+1V1_CORE", "F", 0.2, 0.2, -4.8965, 0.2, -2.9333),
    ("+1V1_CORE", "F", 0.2, 0.2, 4.4704, 0.6156, 4.0548),
    ("+1V1_CORE", "F", 0.2, 0.2, 4.8965, 0.2, 4.4704),
    ("+1V1_CORE", "F", 0.2, 0.6156, 2.9823, 0.3293, 2.696),
    ("+1V1_CORE", "F", 0.2, 0.6156, 4.0548, 0.6156, 2.9823),
    ("+3V3_DIG", "F", 0.15, 5.8015, 2.6, 4.8965, 2.6),
    ("+3V3_DIG", "F", 0.15, 5.92, 2.4815, 5.8015, 2.6),
    ("+3V3_DIG", "F", 0.22, -4.8965, -2.6, -4.0435, -2.6),
    ("+3V3_DIG", "F", 0.22, -4.8965, -0.6, -4.1667, -0.6),
    ("+3V3_DIG", "F", 0.22, -4.0435, -2.6, -4.04, -2.6035),
    ("+3V3_DIG", "F", 0.22, -3.8, 3.8933, -3.7967, 3.89),
    ("+3V3_DIG", "F", 0.22, -3.8, 4.8965, -3.8, 3.8933),
    ("+3V3_DIG", "F", 0.22, -1.8, -4.8965, -1.8, -3.9033),
    ("+3V3_DIG", "F", 0.22, -1.8, -3.9033, -1.7967, -3.9),
    ("+3V3_DIG", "F", 0.22, -0.2, 4.0733, -0.1967, 4.07),
    ("+3V3_DIG", "F", 0.22, -0.2, 4.8965, -0.2, 4.0733),
    ("+3V3_DIG", "F", 0.22, 2.2, -4.8965, 2.2, -3.9133),
    ("+3V3_DIG", "F", 0.22, 2.2, -3.9133, 2.2033, -3.91),
    ("+3V3_DIG", "F", 0.22, 3.8, 4.0365, 3.66, 3.8965),
    ("+3V3_DIG", "F", 0.22, 3.8, 4.8965, 3.8, 4.0365),
    ("+3V3_DIG", "F", 0.22, 3.8, 4.8965, 4.34, 4.8965),
    ("+3V3_DIG", "F", 0.22, 4.2233, 1.0, 4.0533, 0.83),
    ("+3V3_DIG", "F", 0.22, 4.2833, 0.6, 4.0533, 0.83),
    ("+3V3_DIG", "F", 0.22, 4.8965, -2.2, 3.9233, -2.2),
    ("+3V3_DIG", "F", 0.22, 4.8965, 0.6, 4.2833, 0.6),
    ("+3V3_DIG", "F", 0.22, 4.8965, 1.0, 4.2233, 1.0),
    ("+3V3_DIG", "F", 0.22, 4.8965, 2.6, 3.9833, 2.6),
    ("+3V3_DIG", "F", 0.22, 8.45, 5.4765, 8.45, 6.1675),
    ("+3V3_DIG", "F", 0.22, 8.45, 6.1675, 8.479, 6.1965),
    ("GND", "F", 0.15, 6.1372, 4.1361, 6.0104, 4.1361),
    ("GND", "F", 0.15, 6.1783, 4.095, 6.1372, 4.1361),
    ("GND", "F", 0.3, 7.15, 6.3765, 6.46, 6.3765),
    ("GND", "F", 0.3, 7.22, 6.4465, 7.15, 6.3765),
    ("VREG_AVDD", "F", 0.15, 6.52, 5.4765, 6.46, 5.4165),
    ("VREG_AVDD", "F", 0.15, 7.43, 5.4765, 6.52, 5.4765),
    ("VREG_AVDD", "F", 0.2, 4.8965, 3.8, 6.46, 5.3635),
    ("VREG_AVDD", "F", 0.2, 6.46, 5.3635, 6.46, 5.4165),
    ("VREG_LX", "F", 0.22, 7.1185, 3.0, 4.8965, 3.0),
    ("VREG_LX", "F", 0.22, 7.8385, 3.72, 7.1185, 3.0),
    ("VREG_LX", "F", 0.22, 8.6783, 3.72, 8.8183, 3.72),
    ("VREG_LX", "F", 0.22, 8.8183, 3.72, 7.8385, 3.72),
];

pub const REG_CK_VIAS: &[(&str, f64, f64)] = &[
    ("+1V1_CORE", 3.0333, 1.9),
    ("+1V1_CORE", 3.042, 2.5999),
    ("+1V1_CORE", 6.6, 1.6065),
    ("+1V1_CORE", 7.17, 1.6065),
    ("+3V3_DIG", -4.1667, -0.6),
    ("+3V3_DIG", -4.04, -2.6035),
    ("+3V3_DIG", -3.7967, 3.89),
    ("+3V3_DIG", -1.7967, -3.9),
    ("+3V3_DIG", -0.1967, 4.07),
    ("+3V3_DIG", 2.2033, -3.91),
    ("+3V3_DIG", 3.66, 3.8965),
    ("+3V3_DIG", 3.9233, -2.2),
    ("+3V3_DIG", 3.9833, 2.6),
    ("+3V3_DIG", 4.0533, 0.83),
    ("+3V3_DIG", 8.479, 6.1965),
    ("GND", 6.0104, 4.1361),
    ("GND", 6.62, 4.1365),
    ("GND", 7.22, 6.4465),
];

impl BoardModel {
    pub fn from_json(root: &Json) -> Result<Self, String> {
        let b = root.get("board").ok_or("missing board")?;
        let length = b.get("length").and_then(|v| v.as_f64()).ok_or("missing length")?;
        let width = b.get("width").and_then(|v| v.as_f64()).ok_or("missing width")?;
        let ux = b.get("ux").and_then(|v| v.as_f64()).ok_or("missing ux")?;
        let uy = b.get("uy").and_then(|v| v.as_f64()).ok_or("missing uy")?;
        let ad9288_arr = b.get("ad9288_xy").and_then(|v| v.as_arr()).ok_or("missing ad9288_xy")?;
        let ad9288_xy = Pt::new(ad9288_arr[0].as_f64().unwrap(), ad9288_arr[1].as_f64().unwrap());
        let ax = b.get("afe_cutout_x").and_then(|v| v.as_arr()).ok_or("missing afe_cutout_x")?;
        let ay = b.get("afe_cutout_y").and_then(|v| v.as_arr()).ok_or("missing afe_cutout_y")?;
        let afe_cutout_x = (ax[0].as_f64().unwrap(), ax[1].as_f64().unwrap());
        let afe_cutout_y = (ay[0].as_f64().unwrap(), ay[1].as_f64().unwrap());

        let mut netclass_map: HashMap<String, String> = HashMap::new();
        if let Some(nc_obj) = root.get("netclass").and_then(|v| v.as_obj()) {
            for (k, v) in nc_obj {
                if let Some(s) = v.as_str() {
                    netclass_map.insert(k.clone(), s.to_string());
                }
            }
        }

        let mut nets: Vec<NetInfo> = Vec::new();
        let mut net_by_name: HashMap<String, usize> = HashMap::new();
        let ensure_net = |name: &str,
                          nets: &mut Vec<NetInfo>,
                          net_by_name: &mut HashMap<String, usize>,
                          netclass_map: &HashMap<String, String>|
         -> usize {
            if let Some(&id) = net_by_name.get(name) {
                return id;
            }
            let id = nets.len();
            let nc = netclass_map.get(name).cloned().unwrap_or_else(|| "LV".to_string());
            let (role, outer_w, in2_w) = classify_net(name, &nc);
            let is_analog = nc == "ANALOG" && !name.contains("DC_SENSE");
            let is_hv = role == NetRole::HvInput;
            let info = NetInfo {
                id,
                name: name.to_string(),
                netclass: nc,
                role,
                is_analog,
                is_hv,
                is_nose_ok: is_nose_ok(name),
                is_supply_plane: matches!(role, NetRole::In2SupplyRail | NetRole::GroundPlane),
                outer_width: outer_w,
                in2_width: in2_w,
                pad_ids: Vec::new(),
            };
            nets.push(info);
            net_by_name.insert(name.to_string(), id);
            id
        };

        // Ensure edge polygons
        let mut edge = Vec::new();
        for poly_j in root.get("edge").and_then(|v| v.as_arr()).ok_or("missing edge")? {
            let mut poly = Vec::new();
            for p_j in poly_j.as_arr().ok_or("bad edge poly")? {
                let a = p_j.as_arr().ok_or("bad pt")?;
                poly.push(Pt::new(a[0].as_f64().unwrap(), a[1].as_f64().unwrap()));
            }
            edge.push(poly);
        }

        // Pads
        let mut pads = Vec::new();
        for p_j in root.get("pads").and_then(|v| v.as_arr()).ok_or("missing pads")? {
            let nname = p_j.get("net").and_then(|v| v.as_str()).unwrap_or("");
            let nid = ensure_net(nname, &mut nets, &mut net_by_name, &netclass_map);
            let lay = layer_idx(p_j.get("layer").and_then(|v| v.as_str()).unwrap());
            let ca = p_j.get("center").and_then(|v| v.as_arr()).unwrap();
            let center = Pt::new(ca[0].as_f64().unwrap(), ca[1].as_f64().unwrap());
            let mut poly = Vec::new();
            for pt_j in p_j.get("poly").and_then(|v| v.as_arr()).unwrap() {
                let a = pt_j.as_arr().unwrap();
                poly.push(Pt::new(a[0].as_f64().unwrap(), a[1].as_f64().unwrap()));
            }
            let bb = BBox::from_pts(&poly);
            let pid = pads.len();
            nets[nid].pad_ids.push(pid);
            pads.push(Pad {
                id: pid,
                ref_name: p_j.get("ref").and_then(|v| v.as_str()).unwrap().to_string(),
                pad_num: p_j.get("pad").and_then(|v| v.as_str()).unwrap().to_string(),
                net_id: nid,
                net_name: nname.to_string(),
                layer: lay,
                center,
                bbox: bb,
                poly,
                clr: p_j.get("clr").and_then(|v| v.as_f64()).unwrap_or(0.0),
                pth: p_j.get("pth").and_then(|v| v.as_bool()).unwrap_or(false),
                is_thermal_ep: p_j.get("is_thermal_ep").and_then(|v| v.as_bool()).unwrap_or(false),
            });
        }

        // Holes
        let mut holes = Vec::new();
        for h_j in root.get("holes").and_then(|v| v.as_arr()).ok_or("missing holes")? {
            let npth = h_j.get("npth").and_then(|v| v.as_bool()).unwrap_or(false);
            let nname = h_j.get("net").and_then(|v| v.as_str()).unwrap_or("").to_string();
            let net_id = if !npth && !nname.is_empty() {
                Some(ensure_net(&nname, &mut nets, &mut net_by_name, &netclass_map))
            } else {
                None
            };
            let xya = h_j.get("xy").and_then(|v| v.as_arr()).unwrap();
            let xy = Pt::new(xya[0].as_f64().unwrap(), xya[1].as_f64().unwrap());
            holes.push(Hole {
                net_id,
                net_name: nname,
                xy,
                a: xy,
                b: xy,
                r: h_j.get("r").and_then(|v| v.as_f64()).unwrap(),
                npth,
                ref_name: h_j.get("ref").and_then(|v| v.as_str()).unwrap_or("").to_string(),
            });
        }

        // Rule areas
        let mut areas = Vec::new();
        for a_j in root.get("areas").and_then(|v| v.as_arr()).ok_or("missing areas")? {
            let mut layers = [false; 4];
            for l_j in a_j.get("layers").and_then(|v| v.as_arr()).unwrap() {
                layers[layer_idx(l_j.as_str().unwrap())] = true;
            }
            let mut polys = Vec::new();
            for poly_j in a_j.get("polys").and_then(|v| v.as_arr()).unwrap() {
                let mut poly = Vec::new();
                for pt_j in poly_j.as_arr().unwrap() {
                    let a = pt_j.as_arr().unwrap();
                    poly.push(Pt::new(a[0].as_f64().unwrap(), a[1].as_f64().unwrap()));
                }
                polys.push(poly);
            }
            areas.push(RuleArea {
                name: a_j.get("name").and_then(|v| v.as_str()).unwrap().to_string(),
                layers,
                no_tracks: a_j.get("no_tracks").and_then(|v| v.as_bool()).unwrap_or(false),
                no_vias: a_j.get("no_vias").and_then(|v| v.as_bool()).unwrap_or(false),
                no_pour: a_j.get("no_pour").and_then(|v| v.as_bool()).unwrap_or(false),
                no_footprints: a_j.get("no_footprints").and_then(|v| v.as_bool()).unwrap_or(false),
                polys,
            });
        }

        // Zones
        let mut zones = Vec::new();
        for z_j in root.get("zones").and_then(|v| v.as_arr()).ok_or("missing zones")? {
            let nname = z_j.get("net").and_then(|v| v.as_str()).unwrap();
            let nid = ensure_net(nname, &mut nets, &mut net_by_name, &netclass_map);
            let mut layers = [false; 4];
            for l_j in z_j.get("layers").and_then(|v| v.as_arr()).unwrap() {
                layers[layer_idx(l_j.as_str().unwrap())] = true;
            }
            let mut polys = Vec::new();
            for poly_j in z_j.get("polys").and_then(|v| v.as_arr()).unwrap() {
                let mut poly = Vec::new();
                for pt_j in poly_j.as_arr().unwrap() {
                    let a = pt_j.as_arr().unwrap();
                    poly.push(Pt::new(a[0].as_f64().unwrap(), a[1].as_f64().unwrap()));
                }
                polys.push(poly);
            }
            zones.push(ZoneDef {
                name: z_j.get("name").and_then(|v| v.as_str()).unwrap().to_string(),
                net_id: nid,
                net_name: nname.to_string(),
                priority: z_j.get("priority").and_then(|v| v.as_f64()).unwrap_or(0.0) as i32,
                clearance: z_j.get("clearance").and_then(|v| v.as_f64()).unwrap_or(0.2),
                layers,
                polys,
            });
        }

        // Fixed regulator_ck tracks and vias
        let mut fixed_segs = Vec::new();
        for s_j in root.get("fixed_segments").and_then(|v| v.as_arr()).ok_or("missing fixed_segments")? {
            let a = s_j.as_arr().unwrap();
            let nname = a[0].as_str().unwrap();
            let nid = ensure_net(nname, &mut nets, &mut net_by_name, &netclass_map);
            fixed_segs.push(Seg {
                net_id: nid,
                layer: layer_idx(a[1].as_str().unwrap()),
                width: a[2].as_f64().unwrap(),
                a: Pt::new(a[3].as_f64().unwrap(), a[4].as_f64().unwrap()),
                b: Pt::new(a[5].as_f64().unwrap(), a[6].as_f64().unwrap()),
                fixed: true,
            });
        }

        let mut fixed_vias = Vec::new();
        for v_j in root.get("fixed_vias").and_then(|v| v.as_arr()).ok_or("missing fixed_vias")? {
            let a = v_j.as_arr().unwrap();
            let nname = a[0].as_str().unwrap();
            let nid = ensure_net(nname, &mut nets, &mut net_by_name, &netclass_map);
            fixed_vias.push(Via {
                net_id: nid,
                xy: Pt::new(a[1].as_f64().unwrap(), a[2].as_f64().unwrap()),
                size: a[3].as_f64().unwrap(),
                drill: a[4].as_f64().unwrap(),
                fixed: true,
            });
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

        Ok(Self {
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

    #[inline]
    pub fn min_clearance(&self, net_a: usize, net_b: usize) -> f64 {
        if net_a == net_b {
            return 0.0;
        }
        let na = &self.nets[net_a];
        let nb = &self.nets[net_b];
        if na.is_hv || nb.is_hv {
            0.42
        } else if na.is_analog != nb.is_analog {
            0.145
        } else {
            0.108
        }
    }

    pub fn load_auto(path: &std::path::Path) -> Result<Self, String> {
        let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("");
        if ext.eq_ignore_ascii_case("kicad_pcb") {
            crate::kicad_pcb::parse_kicad_pcb(path)
        } else {
            let src = std::fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
            let root = crate::json::parse_json(&src)?;
            Self::from_json(&root)
        }
    }

    pub fn net_name(&self, id: usize) -> &str {
        &self.nets[id].name
    }
}

/// Edge-coupled differential pair geometry for microstrip over reference plane.
#[derive(Debug, Clone, Copy)]
pub struct DiffPairSpec {
    pub w_mm: f64,
    pub s_mm: f64,
    pub pitch_mm: f64,
    pub er_eff: f64,
    pub z0_ohm: f64,
    pub zdiff_bare_ohm: f64,
    pub zdiff_ohm: f64,
}

/// Evaluate Hammerstad-Jensen microstrip Z0 and IPC-2141 edge-coupled Zdiff
/// (with conformal solder mask / adjacent coplanar GND reduction of ~4.0 ohm).
fn eval_microstrip_diff(w_mm: f64, s_mm: f64, h_mm: f64, er: f64, t_mm: f64) -> DiffPairSpec {
    let u = w_mm / h_mm;
    let th = t_mm / h_mm;
    let coth = 1.0 / (6.517 * u).sqrt().tanh();
    let du1 = (th / std::f64::consts::PI)
        * (1.0 + 4.0 * std::f64::consts::E / (th * coth * coth)).ln();
    let du = 0.5 * du1 * (1.0 + 1.0 / (er - 1.0).sqrt().cosh());
    let ue = u + du;
    let a = 1.0
        + (1.0 / 49.0) * ((ue.powi(4) + (ue / 52.0).powi(2)) / (ue.powi(4) + 0.432)).ln()
        + (1.0 / 18.7) * (1.0 + (ue / 18.1).powi(3)).ln();
    let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
    let er_eff = (er + 1.0) * 0.5 + ((er - 1.0) * 0.5) * (1.0 + 10.0 / ue).powf(-a * b);
    let fu = 6.0 + (2.0 * std::f64::consts::PI - 6.0) * (-(30.666 / ue).powf(0.7528)).exp();
    let z0_air = 59.9585 * (fu / ue + (1.0 + (2.0 / ue).powi(2)).sqrt()).ln();
    let z0_ohm = z0_air / er_eff.sqrt();
    let zdiff_bare_ohm = 2.0 * z0_ohm * (1.0 - 0.48 * (-0.96 * s_mm / h_mm).exp());
    let zdiff_ohm = zdiff_bare_ohm - 4.0;
    DiffPairSpec {
        w_mm,
        s_mm,
        pitch_mm: ((w_mm + s_mm) * 1000.0).round() / 1000.0,
        er_eff,
        z0_ohm,
        zdiff_bare_ohm,
        zdiff_ohm,
    }
}

/// Select the closest 90 ohm differential pair (w, s) on 0.01 mm steps honoring min_clr_mm and w >= 0.12 mm.
/// Prefers grid-friendly center-to-center pitch (0.05 mm multiple) when within 0.3 ohm of optimal.
pub fn calc_diff_pair_90ohm(h_mm: f64, er: f64, t_mm: f64, min_clr_mm: f64) -> DiffPairSpec {
    let target = 90.0;
    let mut best: Option<(f64, DiffPairSpec)> = None;
    for wi in 15..=28 {
        let w = (wi as f64) * 0.01;
        for si in 10..=20 {
            let s = (si as f64) * 0.01;
            if s < min_clr_mm || w < 0.12 {
                continue;
            }
            let spec = eval_microstrip_diff(w, s, h_mm, er, t_mm);
            let pitch_ticks = ((w + s) / 0.05).round();
            let off_pitch = ((w + s) - pitch_ticks * 0.05).abs();
            // Mild preference for exact 0.05 mm pitch alignment (0.35 mm, 0.40 mm) & wider trace within 1 ohm
            let score = (spec.zdiff_ohm - target).abs() + if off_pitch < 1e-4 { 0.0 } else { 0.5 };
            if best.as_ref().map_or(true, |(bs, _)| score < *bs) {
                best = Some((score, spec));
            }
        }
    }
    best.map(|x| x.1)
        .unwrap_or_else(|| eval_microstrip_diff(0.22, 0.13, h_mm, er, t_mm))
}

/// JLCPCB JLC04161H-7628 stackup: F.Cu -> In1.Cu GND prepreg h = 0.2104 mm, er = 4.6, 1 oz Cu = 0.035 mm, clr >= 0.10 mm.
pub fn usb_diff_pair_spec() -> DiffPairSpec {
    calc_diff_pair_90ohm(0.2104, 4.6, 0.035, 0.10)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_calc_diff_pair_90ohm_jlc7628() {
        let spec = usb_diff_pair_spec();
        assert!((spec.w_mm - 0.22).abs() < 1e-6, "got w={}", spec.w_mm);
        assert!((spec.s_mm - 0.13).abs() < 1e-6, "got s={}", spec.s_mm);
        assert!((spec.pitch_mm - 0.35).abs() < 1e-6, "got pitch={}", spec.pitch_mm);
        assert!(
            (spec.zdiff_ohm - 90.0).abs() <= 1.0,
            "expected Zdiff near 90 ohm, got {:.2}",
            spec.zdiff_ohm
        );
    }
}
