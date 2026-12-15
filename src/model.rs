use crate::circuit::{CircuitEvalTelemetry, CircuitSchematic, PortInputMode};
use crate::math::Vec2;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
#[cfg(not(target_arch = "wasm32"))]
use std::path::Path;

pub const PRESET_FILE_EXT: &str = "rphys";
pub const PRESET_FORMAT_ID: &str = "rusted-physics-preset";
pub const PRESET_FORMAT_VERSION: u32 = 1;

fn default_true() -> bool {
    true
}

fn default_substeps() -> u32 {
    32
}

fn default_solver_iters() -> u32 {
    6
}

fn default_gravity() -> f64 {
    9.81
}

fn default_body_density() -> f64 {
    2.0
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaterialPreset {
    Ice,
    Wood,
    Steel,
    Rubber,
    Concrete,
}

impl MaterialPreset {
    pub const ALL: &'static [MaterialPreset] = &[
        MaterialPreset::Ice,
        MaterialPreset::Wood,
        MaterialPreset::Steel,
        MaterialPreset::Rubber,
        MaterialPreset::Concrete,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Ice => "Ice",
            Self::Wood => "Wood",
            Self::Steel => "Steel",
            Self::Rubber => "Rubber",
            Self::Concrete => "Concrete",
        }
    }

    /// Returns `(mu_s, mu_k, restitution, color)`.
    pub fn params(self) -> (f64, f64, f64, [u8; 3]) {
        match self {
            Self::Ice => (0.0, 0.0, 0.05, [125, 211, 252]),
            Self::Wood => (0.40, 0.32, 0.20, [180, 122, 70]),
            Self::Steel => (0.18, 0.14, 0.85, [100, 116, 139]),
            Self::Rubber => (0.85, 0.75, 0.82, [225, 77, 102]),
            Self::Concrete => (0.65, 0.55, 0.05, [108, 120, 134]),
        }
    }

    /// 2D area density in kg/m² scaled consistently with water (`2.5 kg/m²`).
    pub fn density(self) -> f64 {
        match self {
            Self::Ice => 2.30,
            Self::Wood => 1.25,
            Self::Steel => 7.80,
            Self::Rubber => 2.85,
            Self::Concrete => 6.00,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorldSettings {
    /// Downward gravitational acceleration g (m/s^2).
    #[serde(default = "default_gravity")]
    pub gravity: f64,
    /// Linear air drag coefficient (1/s).
    #[serde(default)]
    pub air_drag: f64,
    /// Substeps per 1/60s simulation frame.
    #[serde(default = "default_substeps")]
    pub substeps: u32,
    /// Constraint solver iterations per substep.
    #[serde(default = "default_solver_iters")]
    pub solver_iters: u32,
    /// Default area density (kg/m²) assigned to newly drawn dynamic bodies.
    #[serde(default = "default_body_density")]
    pub default_density: f64,
}

impl Default for WorldSettings {
    fn default() -> Self {
        Self {
            gravity: 9.81,
            air_drag: 0.0,
            substeps: 32,
            solver_iters: 6,
            default_density: default_body_density(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    Box { width: f64, height: f64 },
    Circle { radius: f64 },
    /// Right-triangle wedge centered at its centroid.
    /// `flip = false`: right angle at bottom-left, slope descends to the right.
    /// `flip = true`: right angle at bottom-right, slope ascends to the right.
    Ramp { base: f64, height: f64, flip: bool },
    /// Pulley wheel over which cables can be routed.
    Pulley { radius: f64 },
    /// Custom simple polygon in body-local coordinates (CCW around centroid `(0, 0)`).
    Polygon { vertices: Vec<Vec2> },
    /// Toothed cogwheel (spur gear) centered at `(0, 0)` with pitch radius `radius`.
    Cogwheel {
        radius: f64,
        teeth: u32,
        tooth_depth: f64,
    },
    /// Rolling wheel with selectable tire grip (traction coefficient `0.0..=2.5`).
    Wheel { radius: f64, grip: f64 },
}

/// Standard cogwheel tooth-count bounds and quick presets.
pub const MIN_COGWHEEL_TEETH: u32 = 4;
pub const MAX_COGWHEEL_TEETH: u32 = 64;
pub const COGWHEEL_TEETH_PRESETS: &[u32] = &[6, 8, 10, 12, 16, 20, 24, 32];

/// Named tire grip presets `(label, grip_value)` from slick/drift to off-road traction.
pub const WHEEL_GRIP_PRESETS: &[(&str, f64)] = &[
    ("Drift", 0.08),
    ("Wet", 0.45),
    ("Road", 1.00),
    ("Sport", 1.60),
    ("Off-Road", 2.40),
];

/// Converts a wheel's `grip` coefficient (`0.0..=2.5`) into `(mu_s, mu_k)`.
pub fn wheel_friction_from_grip(grip: f64) -> (f64, f64) {
    let g = grip.clamp(0.0, 2.5);
    (g, (g * 0.85).clamp(0.0, g))
}

/// Convex sub-polygon with per-edge outer-boundary flags for exact concave collision.
#[derive(Debug, Clone)]
pub struct ConvexPart {
    pub vertices: Vec<Vec2>,
    pub is_outer: Vec<bool>,
}

/// Signed shoelace area (positive for counter-clockwise winding).
pub fn polygon_signed_area(verts: &[Vec2]) -> f64 {
    if verts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..verts.len() {
        let a = verts[i];
        let b = verts[(i + 1) % verts.len()];
        sum += a.cross(b);
    }
    0.5 * sum
}

/// Returns `true` if `verts` has at least 3 vertices and strictly/weakly CCW convex turns.
pub fn polygon_is_convex(verts: &[Vec2]) -> bool {
    let n = verts.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let a = verts[i];
        let b = verts[(i + 1) % n];
        let c = verts[(i + 2) % n];
        let e1 = b - a;
        let e2 = c - b;
        let tol = 1e-7 * e1.length() * e2.length();
        if e1.cross(e2) < -tol {
            return false;
        }
    }
    true
}

/// Exact uniform-density polygon moment of inertia around `(0, 0)`.
pub fn polygon_inertia(verts: &[Vec2], mass: f64) -> f64 {
    if verts.len() < 3 {
        return 0.2 * mass;
    }
    let mut num = 0.0;
    let mut den = 0.0;
    for i in 0..verts.len() {
        let p = verts[i];
        let q = verts[(i + 1) % verts.len()];
        let cross = p.cross(q).abs();
        den += cross;
        num += cross * (p.length_sq() + p.dot(q) + q.length_sq());
    }
    if den > 1e-12 {
        (mass * num / (6.0 * den)).max(1e-4 * mass)
    } else {
        0.2 * mass
    }
}

/// Exact even-odd ray-cast point-in-polygon check (works for both convex and concave polygons).
pub fn polygon_contains_point(verts: &[Vec2], p: Vec2) -> bool {
    let n = verts.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let vi = verts[i];
        let vj = verts[j];
        let crosses_y = (vi.y > p.y) != (vj.y > p.y);
        if crosses_y {
            let dy = vj.y - vi.y;
            let x_int = vi.x + (p.y - vi.y) * (vj.x - vi.x) / dy;
            if p.x < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Cleans duplicate/collinear vertices, ensures CCW orientation, shifts centroid to `(0, 0)`.
/// Returns `(local_ccw_vertices, world_centroid, area)`.
pub fn normalize_polygon_ccw_and_centroid(raw: &[Vec2]) -> Option<(Vec<Vec2>, Vec2, f64)> {
    let mut pts: Vec<Vec2> = Vec::with_capacity(raw.len());
    for &p in raw {
        if pts.last().is_none_or(|&prev| prev.distance(p) > 1e-4) {
            pts.push(p);
        }
    }
    while pts.len() >= 2 && pts.first().unwrap().distance(*pts.last().unwrap()) <= 1e-4 {
        pts.pop();
    }
    if pts.len() < 3 {
        return None;
    }

    // Remove nearly collinear vertices iteratively.
    loop {
        if pts.len() < 3 {
            return None;
        }
        let n = pts.len();
        let mut removed = false;
        for i in 0..n {
            let a = pts[(i + n - 1) % n];
            let b = pts[i];
            let c = pts[(i + 1) % n];
            let ab = b - a;
            let bc = c - b;
            let la = ab.length();
            let lc = bc.length();
            if la < 1e-6 || lc < 1e-6 || (ab.cross(bc).abs() < 1e-5 * la * lc && ab.dot(bc) >= 0.0)
            {
                pts.remove(i);
                removed = true;
                break;
            }
        }
        if !removed {
            break;
        }
    }

    if pts.len() < 3 {
        return None;
    }

    let mut signed = polygon_signed_area(&pts);
    if signed.abs() < 1e-4 {
        return None;
    }
    if signed < 0.0 {
        pts.reverse();
        signed = -signed;
    }

    let mut cx = 0.0;
    let mut cy = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        let c = a.cross(b);
        cx += (a.x + b.x) * c;
        cy += (a.y + b.y) * c;
    }
    let centroid = Vec2::new(cx / (6.0 * signed), cy / (6.0 * signed));
    let local: Vec<Vec2> = pts.into_iter().map(|p| p - centroid).collect();
    Some((local, centroid, signed))
}

fn segments_properly_intersect(a1: Vec2, a2: Vec2, b1: Vec2, b2: Vec2) -> bool {
    let d1 = (b2 - b1).cross(a1 - b1);
    let d2 = (b2 - b1).cross(a2 - b1);
    let d3 = (a2 - a1).cross(b1 - a1);
    let d4 = (a2 - a1).cross(b2 - a1);
    let eps = 1e-8;
    ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps))
        && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))
}

/// Returns true if closing `pts` would introduce self-intersecting edges.
pub fn polygon_self_intersects(pts: &[Vec2]) -> bool {
    let n = pts.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a1 = pts[i];
        let a2 = pts[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            if segments_properly_intersect(a1, a2, pts[j], pts[(j + 1) % n]) {
                return true;
            }
        }
    }
    false
}

/// Andrew's monotone chain 2D convex hull (CCW), used as fallback if a drawn polygon is tangled.
fn convex_hull_ccw(pts: &[Vec2]) -> Vec<Vec2> {
    let mut sorted: Vec<Vec2> = pts.to_vec();
    sorted.sort_by(|a, b| {
        a.x.partial_cmp(&b.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.y.partial_cmp(&b.y).unwrap_or(std::cmp::Ordering::Equal))
    });
    let mut lower: Vec<Vec2> = Vec::new();
    for p in &sorted {
        while lower.len() >= 2 {
            let l = lower.len();
            if (lower[l - 1] - lower[l - 2]).cross(*p - lower[l - 1]) <= 1e-9 {
                lower.pop();
            } else {
                break;
            }
        }
        lower.push(*p);
    }
    let mut upper: Vec<Vec2> = Vec::new();
    for p in sorted.iter().rev() {
        while upper.len() >= 2 {
            let l = upper.len();
            if (upper[l - 1] - upper[l - 2]).cross(*p - upper[l - 1]) <= 1e-9 {
                upper.pop();
            } else {
                break;
            }
        }
        upper.push(*p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn point_in_triangle(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let c1 = (b - a).cross(p - a);
    let c2 = (c - b).cross(p - b);
    let c3 = (a - c).cross(p - c);
    c1 >= -1e-9 && c2 >= -1e-9 && c3 >= -1e-9
}

/// Decomposes any CCW simple polygon (convex or concave) into CCW convex sub-polygons
/// via ear-clipping triangulation + greedy Hertel-Mehlhorn convex diagonal merging.
pub fn decompose_convex_ccw(verts: &[Vec2]) -> Vec<ConvexPart> {
    let n = verts.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 || polygon_is_convex(verts) {
        return vec![ConvexPart {
            vertices: verts.to_vec(),
            is_outer: vec![true; n],
        }];
    }

    // If user drew a self-intersecting bow-tie, fall back cleanly to its convex hull.
    if polygon_self_intersects(verts) {
        let hull = convex_hull_ccw(verts);
        let hn = hull.len();
        return if hn >= 3 {
            vec![ConvexPart {
                vertices: hull,
                is_outer: vec![true; hn],
            }]
        } else {
            Vec::new()
        };
    }

    // Ear-clipping triangulation preserving original CCW indices 0..n.
    let mut rem: Vec<usize> = (0..n).collect();
    let mut rings: Vec<Vec<usize>> = Vec::with_capacity(n.saturating_sub(2));
    let mut guard = 0usize;
    let max_iters = n * n + 8;

    while rem.len() > 3 && guard < max_iters {
        guard += 1;
        let m = rem.len();
        let mut clipped = false;
        for i in 0..m {
            let i_prev = rem[(i + m - 1) % m];
            let i_curr = rem[i];
            let i_next = rem[(i + 1) % m];
            let a = verts[i_prev];
            let b = verts[i_curr];
            let c = verts[i_next];
            if (b - a).cross(c - b) <= 1e-10 {
                continue;
            }
            let any_inside = rem.iter().any(|&k| {
                k != i_prev
                    && k != i_curr
                    && k != i_next
                    && point_in_triangle(verts[k], a, b, c)
            });
            if !any_inside {
                rings.push(vec![i_prev, i_curr, i_next]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if rem.len() == 3 {
        rings.push(rem);
    } else if rem.len() > 3 {
        let hull = convex_hull_ccw(verts);
        let hn = hull.len();
        return if hn >= 3 {
            vec![ConvexPart {
                vertices: hull,
                is_outer: vec![true; hn],
            }]
        } else {
            Vec::new()
        };
    }

    // Greedy Hertel-Mehlhorn convex merge along shared diagonals `(u, v)` <-> `(v, u)`.
    loop {
        let mut merged = false;
        'outer: for i in 0..rings.len() {
            for j in (i + 1)..rings.len() {
                let li = rings[i].len();
                let lj = rings[j].len();
                for ei in 0..li {
                    let u = rings[i][ei];
                    let v = rings[i][(ei + 1) % li];
                    for ej in 0..lj {
                        if rings[j][ej] == v && rings[j][(ej + 1) % lj] == u {
                            // Candidate merged ring splicing out shared diagonal (u, v).
                            let mut cand = Vec::with_capacity(li + lj - 2);
                            for k in 1..li {
                                cand.push(rings[i][(ei + k) % li]);
                            }
                            for k in 1..lj {
                                cand.push(rings[j][(ej + k) % lj]);
                            }
                            let cand_pts: Vec<Vec2> = cand.iter().map(|&idx| verts[idx]).collect();
                            if polygon_is_convex(&cand_pts) {
                                rings[i] = cand;
                                rings.remove(j);
                                merged = true;
                                break 'outer;
                            }
                        }
                    }
                }
            }
        }
        if !merged {
            break;
        }
    }

    rings
        .into_iter()
        .map(|ring| {
            let rn = ring.len();
            let vertices = ring.iter().map(|&idx| verts[idx]).collect();
            let is_outer = (0..rn)
                .map(|m| ring[(m + 1) % rn] == (ring[m] + 1) % n)
                .collect();
            ConvexPart { vertices, is_outer }
        })
        .collect()
}

pub fn regular_polygon_vertices(sides: usize, radius: f64, angle_offset: f64) -> Vec<Vec2> {
    let s = sides.max(3);
    let r = radius.max(0.15);
    (0..s)
        .map(|i| {
            let a = angle_offset + (i as f64) * std::f64::consts::TAU / (s as f64);
            Vec2::from_angle(a) * r
        })
        .collect()
}

pub fn star_polygon_vertices(
    points: usize,
    outer_r: f64,
    inner_r: f64,
    angle_offset: f64,
) -> Vec<Vec2> {
    let p = points.max(4);
    let total = p * 2;
    (0..total)
        .map(|i| {
            let a = angle_offset + (i as f64) * std::f64::consts::TAU / (total as f64);
            let r = if i % 2 == 0 {
                outer_r.max(0.2)
            } else {
                inner_r.max(0.1)
            };
            Vec2::from_angle(a) * r
        })
        .collect()
}

pub fn l_shape_polygon_vertices(w: f64, h: f64, thickness: f64) -> Vec<Vec2> {
    let w = w.max(0.5);
    let h = h.max(0.5);
    let t = thickness.clamp(0.15, w.min(h) * 0.6);
    let raw = vec![
        Vec2::new(0.0, 0.0),
        Vec2::new(w, 0.0),
        Vec2::new(w, t),
        Vec2::new(t, t),
        Vec2::new(t, h),
        Vec2::new(0.0, h),
    ];
    normalize_polygon_ccw_and_centroid(&raw)
        .map(|(v, _, _)| v)
        .unwrap_or(raw)
}

/// Standard spur-gear total tooth height (~1.8 * module = 3.6 * radius / teeth),
/// clamped so the root hub always stays solid.
pub fn default_cogwheel_tooth_depth(radius: f64, teeth: u32) -> f64 {
    let n = teeth.clamp(MIN_COGWHEEL_TEETH, MAX_COGWHEEL_TEETH) as f64;
    let r = radius.max(0.15);
    (3.6 * r / n).clamp(0.06 * r, 0.42 * r)
}

/// Returns `(r_root, r_tip, n_teeth, half_base_angle, half_tip_angle)` for a cogwheel.
pub fn cogwheel_params(radius: f64, teeth: u32, tooth_depth: f64) -> (f64, f64, usize, f64, f64) {
    let n = teeth.clamp(MIN_COGWHEEL_TEETH, MAX_COGWHEEL_TEETH) as usize;
    let r_pitch = radius.max(0.15);
    let depth = tooth_depth.clamp(0.04 * r_pitch, 0.65 * r_pitch);
    let addendum = 0.44 * depth;
    let dedendum = 0.56 * depth;
    let r_tip = r_pitch + addendum;
    let r_root = (r_pitch - dedendum).max(r_pitch * 0.28);
    let dtheta = std::f64::consts::TAU / n as f64;
    let half_base = 0.30 * dtheta;
    // Guarantee opposing tooth tip always clears the root valley with margin.
    let half_tip = (0.135 * dtheta).min(0.168 * (r_root / r_tip) * dtheta);
    (r_root, r_tip, n, half_base, half_tip)
}

/// Counter-clockwise outer polygon outline (`4 * teeth` vertices) of a cogwheel in local frame.
pub fn cogwheel_outline_vertices(radius: f64, teeth: u32, tooth_depth: f64) -> Vec<Vec2> {
    let (r_root, r_tip, n, half_base, half_tip) = cogwheel_params(radius, teeth, tooth_depth);
    let dtheta = std::f64::consts::TAU / n as f64;
    let mut verts = Vec::with_capacity(n * 4);
    for k in 0..n {
        let theta = k as f64 * dtheta;
        verts.push(Vec2::from_angle(theta - half_base) * r_root);
        verts.push(Vec2::from_angle(theta - half_tip) * r_tip);
        verts.push(Vec2::from_angle(theta + half_tip) * r_tip);
        verts.push(Vec2::from_angle(theta + half_base) * r_root);
    }
    verts
}

/// Exact convex decomposition of a cogwheel into 1 convex root hub + `teeth` trapezoidal teeth,
/// with internal seam edges marked `is_outer = false` to eliminate ghost contacts.
pub fn cogwheel_convex_parts(radius: f64, teeth: u32, tooth_depth: f64) -> Vec<ConvexPart> {
    let (r_root, r_tip, n, half_base, half_tip) = cogwheel_params(radius, teeth, tooth_depth);
    let dtheta = std::f64::consts::TAU / n as f64;
    let mut parts = Vec::with_capacity(n + 1);
    let mut hub_verts = Vec::with_capacity(n * 2);
    let mut hub_outer = Vec::with_capacity(n * 2);

    for k in 0..n {
        let theta = k as f64 * dtheta;
        let p0 = Vec2::from_angle(theta - half_base) * r_root;
        let p1 = Vec2::from_angle(theta - half_tip) * r_tip;
        let p2 = Vec2::from_angle(theta + half_tip) * r_tip;
        let p3 = Vec2::from_angle(theta + half_base) * r_root;

        hub_verts.push(p0);
        hub_outer.push(false); // chord under tooth k
        hub_verts.push(p3);
        hub_outer.push(true); // exposed valley floor between tooth k and k+1

        parts.push(ConvexPart {
            vertices: vec![p0, p1, p2, p3],
            is_outer: vec![true, true, true, false],
        });
    }

    parts.push(ConvexPart {
        vertices: hub_verts,
        is_outer: hub_outer,
    });
    parts
}

/// Computes the angle for a cogwheel at `pos_b` so its valleys cleanly interlock with
/// cogwheel `a`'s teeth along the line of centers.
pub fn cogwheel_mesh_angle(
    pos_a: Vec2,
    angle_a: f64,
    teeth_a: u32,
    pos_b: Vec2,
    teeth_b: u32,
) -> f64 {
    let dir = (pos_b - pos_a).angle();
    let na = teeth_a.clamp(MIN_COGWHEEL_TEETH, MAX_COGWHEEL_TEETH) as f64;
    let nb = teeth_b.clamp(MIN_COGWHEEL_TEETH, MAX_COGWHEEL_TEETH) as f64;
    let phase_a = (dir - angle_a) * na / std::f64::consts::TAU;
    dir + std::f64::consts::PI - (0.5 - phase_a) * std::f64::consts::TAU / nb
}

impl Shape {
    /// Counter-clockwise local polygon vertices for Box, Ramp, Polygon, and Cogwheel; None for Circle/Pulley.
    pub fn local_polygon(&self) -> Option<Vec<Vec2>> {
        match self {
            Shape::Box { width, height } => {
                let hw = width * 0.5;
                let hh = height * 0.5;
                Some(vec![
                    Vec2::new(-hw, -hh),
                    Vec2::new(hw, -hh),
                    Vec2::new(hw, hh),
                    Vec2::new(-hw, hh),
                ])
            }
            Shape::Ramp { base, height, flip } => {
                let b3 = base / 3.0;
                let h3 = height / 3.0;
                if !flip {
                    Some(vec![
                        Vec2::new(-b3, -h3),
                        Vec2::new(2.0 * b3, -h3),
                        Vec2::new(-b3, 2.0 * h3),
                    ])
                } else {
                    Some(vec![
                        Vec2::new(-2.0 * b3, -h3),
                        Vec2::new(b3, -h3),
                        Vec2::new(b3, 2.0 * h3),
                    ])
                }
            }
            Shape::Polygon { vertices } => Some(vertices.clone()),
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => Some(cogwheel_outline_vertices(*radius, *teeth, *tooth_depth)),
            Shape::Circle { .. } | Shape::Pulley { .. } | Shape::Wheel { .. } => None,
        }
    }

    pub fn local_convex_parts(&self) -> Vec<ConvexPart> {
        match self {
            Shape::Polygon { vertices } => decompose_convex_ccw(vertices),
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => cogwheel_convex_parts(*radius, *teeth, *tooth_depth),
            _ => match self.local_polygon() {
                Some(verts) => {
                    let n = verts.len();
                    vec![ConvexPart {
                        vertices: verts,
                        is_outer: vec![true; n],
                    }]
                }
                None => Vec::new(),
            },
        }
    }

    pub fn area(&self) -> f64 {
        match self {
            Shape::Box { width, height } => width * height,
            Shape::Circle { radius } | Shape::Pulley { radius } | Shape::Wheel { radius, .. } => {
                std::f64::consts::PI * radius * radius
            }
            Shape::Ramp { base, height, .. } => 0.5 * base * height,
            Shape::Polygon { vertices } => polygon_signed_area(vertices).abs(),
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => polygon_signed_area(&cogwheel_outline_vertices(*radius, *teeth, *tooth_depth))
                .abs(),
        }
    }

    pub fn bounding_radius(&self) -> f64 {
        match self {
            Shape::Box { width, height } => 0.5 * (width * width + height * height).sqrt(),
            Shape::Circle { radius } | Shape::Pulley { radius } | Shape::Wheel { radius, .. } => {
                *radius
            }
            Shape::Ramp { base, height, .. } => {
                let b = (2.0 / 3.0) * base;
                let h = (2.0 / 3.0) * height;
                (b * b + h * h).sqrt()
            }
            Shape::Polygon { vertices } => vertices
                .iter()
                .map(|v| v.length())
                .fold(0.2_f64, f64::max),
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => cogwheel_params(*radius, *teeth, *tooth_depth).1,
        }
    }

    /// Exact moment of inertia around centroid for uniform mass `m`.
    pub fn inertia(&self, mass: f64) -> f64 {
        match self {
            Shape::Box { width, height } => mass * (width * width + height * height) / 12.0,
            Shape::Circle { radius } | Shape::Pulley { radius } | Shape::Wheel { radius, .. } => {
                0.5 * mass * radius * radius
            }
            Shape::Ramp { base, height, .. } => mass * (base * base + height * height) / 18.0,
            Shape::Polygon { vertices } => polygon_inertia(vertices, mass),
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => polygon_inertia(&cogwheel_outline_vertices(*radius, *teeth, *tooth_depth), mass),
        }
    }

    /// Distance from centroid down to bottom edge at angle = 0.
    pub fn bottom_offset(&self) -> f64 {
        match self {
            Shape::Box { height, .. } => height * 0.5,
            Shape::Circle { radius } | Shape::Pulley { radius } | Shape::Wheel { radius, .. } => {
                *radius
            }
            Shape::Ramp { height, .. } => height / 3.0,
            Shape::Polygon { vertices } => -vertices
                .iter()
                .map(|v| v.y)
                .fold(0.0_f64, f64::min)
                .min(0.0),
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => cogwheel_params(*radius, *teeth, *tooth_depth).1,
        }
    }

    pub fn ramp_angle_deg(&self) -> Option<f64> {
        if let Shape::Ramp { base, height, .. } = *self {
            Some(height.atan2(base).to_degrees())
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Body {
    pub id: u64,
    pub label: String,
    pub shape: Shape,
    pub pos: Vec2,
    #[serde(default)]
    pub angle: f64,
    #[serde(default)]
    pub vel: Vec2,
    #[serde(default)]
    pub omega: f64,
    pub mass: f64,
    #[serde(default)]
    pub is_static: bool,
    #[serde(default)]
    pub lock_rotation: bool,
    /// When enabled, editing body dimensions scales mass to preserve `density()`.
    #[serde(default)]
    pub lock_density: bool,
    #[serde(default)]
    pub mu_s: f64,
    #[serde(default)]
    pub mu_k: f64,
    #[serde(default)]
    pub restitution: f64,
    #[serde(default = "default_true")]
    pub collidable: bool,
    pub color: [u8; 3],
    #[serde(skip)]
    pub pulley_spin: f64,
}

impl Body {
    pub fn new(id: u64, label: impl Into<String>, shape: Shape, pos: Vec2) -> Self {
        let (is_static, collidable, color, restitution, mu_s, mu_k) = match &shape {
            Shape::Box { .. } => (false, true, [56, 152, 208], 0.10, 0.30, 0.25),
            Shape::Circle { .. } => (false, true, [234, 112, 52], 0.65, 0.30, 0.25),
            Shape::Ramp { .. } => (true, true, [100, 116, 139], 0.05, 0.30, 0.25),
            Shape::Pulley { .. } => (true, true, [82, 95, 112], 0.0, 0.30, 0.25),
            Shape::Polygon { .. } => (false, true, [168, 85, 247], 0.15, 0.30, 0.25),
            Shape::Cogwheel { .. } => (false, true, [217, 155, 56], 0.05, 0.10, 0.06),
            Shape::Wheel { grip, .. } => {
                let (ms, mk) = wheel_friction_from_grip(*grip);
                (false, true, [55, 65, 81], 0.12, ms, mk)
            }
        };
        let lock_rotation = matches!(&shape, Shape::Pulley { .. });
        Self {
            id,
            label: label.into(),
            shape,
            pos,
            angle: 0.0,
            vel: Vec2::ZERO,
            omega: 0.0,
            mass: 2.0,
            is_static,
            lock_rotation,
            lock_density: false,
            mu_s,
            mu_k,
            restitution,
            collidable,
            color,
            pulley_spin: 0.0,
        }
    }

    pub fn apply_material(&mut self, preset: MaterialPreset) {
        let (mu_s, mu_k, e, col) = preset.params();
        self.mu_s = mu_s;
        self.mu_k = mu_k;
        self.restitution = e;
        if let Shape::Wheel { grip, .. } = &mut self.shape {
            *grip = self.mu_s.clamp(0.0, 2.5);
        }
        if !self.is_static {
            self.color = col;
        }
    }

    /// Updates wheel tire grip (`0.0..=2.5`) and syncs `mu_s`/`mu_k`.
    pub fn set_wheel_grip(&mut self, new_grip: f64) {
        let g = new_grip.clamp(0.0, 2.5);
        let (ms, mk) = wheel_friction_from_grip(g);
        if let Shape::Wheel { grip, .. } = &mut self.shape {
            *grip = g;
        }
        self.mu_s = ms;
        self.mu_k = mk;
    }

    #[inline]
    pub fn area(&self) -> f64 {
        self.shape.area()
    }

    #[inline]
    pub fn density(&self) -> f64 {
        self.mass / self.area().max(1e-9)
    }

    pub fn set_density(&mut self, rho: f64) {
        let clamped = rho.clamp(0.01, 2000.0);
        self.mass = (clamped * self.area()).clamp(0.01, 10000.0);
    }

    #[inline]
    pub fn inv_mass(&self) -> f64 {
        if self.is_static || self.mass <= 1e-9 {
            0.0
        } else {
            1.0 / self.mass
        }
    }

    #[inline]
    pub fn inertia(&self) -> f64 {
        self.shape.inertia(self.mass.max(1e-9))
    }

    #[inline]
    pub fn inv_inertia(&self) -> f64 {
        if self.is_static || self.lock_rotation || self.mass <= 1e-9 {
            0.0
        } else {
            1.0 / self.inertia().max(1e-9)
        }
    }

    #[inline]
    pub fn local_to_world(&self, local: Vec2) -> Vec2 {
        self.pos + local.rotate(self.angle)
    }

    #[inline]
    pub fn world_to_local(&self, world: Vec2) -> Vec2 {
        (world - self.pos).rotate_inv(self.angle)
    }

    pub fn world_polygon(&self) -> Option<Vec<Vec2>> {
        self.shape
            .local_polygon()
            .map(|verts| verts.into_iter().map(|v| self.local_to_world(v)).collect())
    }

    pub fn world_convex_parts(&self) -> Vec<ConvexPart> {
        self.shape
            .local_convex_parts()
            .into_iter()
            .map(|mut cp| {
                for v in &mut cp.vertices {
                    *v = self.local_to_world(*v);
                }
                cp
            })
            .collect()
    }

    pub fn world_aabb(&self) -> (Vec2, Vec2) {
        if let Some(verts) = self.world_polygon() {
            let mut min_p = Vec2::new(f64::INFINITY, f64::INFINITY);
            let mut max_p = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
            for v in verts {
                min_p.x = min_p.x.min(v.x);
                min_p.y = min_p.y.min(v.y);
                max_p.x = max_p.x.max(v.x);
                max_p.y = max_p.y.max(v.y);
            }
            (min_p, max_p)
        } else {
            let r = self.shape.bounding_radius();
            (
                Vec2::new(self.pos.x - r, self.pos.y - r),
                Vec2::new(self.pos.x + r, self.pos.y + r),
            )
        }
    }

    pub fn contains_world_point(&self, p: Vec2) -> bool {
        let local = self.world_to_local(p);
        match &self.shape {
            Shape::Box { width, height } => {
                local.x.abs() <= width * 0.5 && local.y.abs() <= height * 0.5
            }
            Shape::Circle { radius } | Shape::Pulley { radius } | Shape::Wheel { radius, .. } => {
                local.length_sq() <= radius * radius
            }
            Shape::Ramp { .. } | Shape::Polygon { .. } => self
                .shape
                .local_polygon()
                .is_some_and(|verts| polygon_contains_point(&verts, local)),
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => {
                let (r_root, r_tip, ..) = cogwheel_params(*radius, *teeth, *tooth_depth);
                let d2 = local.length_sq();
                if d2 > r_tip * r_tip {
                    false
                } else if d2 <= r_root * r_root {
                    true
                } else {
                    self.shape
                        .local_polygon()
                        .is_some_and(|verts| polygon_contains_point(&verts, local))
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Anchor {
    World(Vec2),
    Body { body_id: u64, local: Vec2 },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Spring {
    pub id: u64,
    pub label: String,
    pub a: Anchor,
    pub b: Anchor,
    pub k: f64,
    pub rest_length: f64,
    #[serde(default)]
    pub damping: f64,
    #[serde(default)]
    pub tension_only: bool,
    pub color: [u8; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PulleyWaypoint {
    pub body_id: u64,
    /// +1.0 = CCW wrap around pulley, -1.0 = CW wrap around pulley.
    pub side: f64,
    #[serde(skip, default = "default_true")]
    pub wrapped: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Cable {
    pub id: u64,
    pub label: String,
    pub a: Anchor,
    pub b: Anchor,
    #[serde(default)]
    pub pulleys: Vec<PulleyWaypoint>,
    pub length: f64,
    pub color: [u8; 3],
}

fn default_belt_max_force() -> f64 {
    400.0
}

fn default_belt_grip() -> f64 {
    1.0
}

fn default_belt_color() -> [u8; 3] {
    [46, 52, 64]
}

/// Belt sheave/connector mounted on a cogwheel, pulley, wheel, body, or freestanding as an idler.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BeltConnector {
    pub id: u64,
    pub label: String,
    #[serde(default)]
    pub body_id: Option<u64>,
    #[serde(default)]
    pub local_offset: Vec2,
    #[serde(default)]
    pub pos: Vec2,
    pub radius: f64,
    /// Visual rotation angle (rad) for freestanding or static-mounted idlers.
    #[serde(default)]
    pub idler_spin: f64,
}

impl BeltConnector {
    pub fn default_radius_for_body(body: &Body) -> f64 {
        match &body.shape {
            Shape::Cogwheel { radius, .. } => (radius * 0.72).clamp(0.18, 2.5),
            Shape::Wheel { radius, .. } => (radius * 0.68).clamp(0.18, 2.5),
            Shape::Pulley { radius } => radius.clamp(0.18, 2.5),
            Shape::Circle { radius } => (radius * 0.85).clamp(0.18, 2.5),
            _ => (body.shape.bounding_radius() * 0.45).clamp(0.22, 1.2),
        }
    }

    pub fn new_on_body(
        id: u64,
        label: impl Into<String>,
        body: &Body,
        local_offset: Vec2,
    ) -> Self {
        Self {
            id,
            label: label.into(),
            body_id: Some(body.id),
            local_offset,
            pos: body.local_to_world(local_offset),
            radius: Self::default_radius_for_body(body),
            idler_spin: 0.0,
        }
    }

    pub fn new_free(id: u64, label: impl Into<String>, pos: Vec2, radius: f64) -> Self {
        Self {
            id,
            label: label.into(),
            body_id: None,
            local_offset: Vec2::ZERO,
            pos,
            radius: radius.clamp(0.14, 2.5),
            idler_spin: 0.0,
        }
    }

    pub fn world_pos(&self, scene: &Scene) -> Vec2 {
        if let Some(bid) = self.body_id {
            if let Some(b) = scene.body(bid) {
                return b.local_to_world(self.local_offset);
            }
        }
        self.pos
    }

    pub fn spin_angle(&self, scene: &Scene) -> f64 {
        if let Some(bid) = self.body_id {
            if let Some(b) = scene.body(bid) {
                if !b.is_static && !b.lock_rotation {
                    return b.angle;
                }
                if matches!(b.shape, Shape::Pulley { .. }) {
                    return b.pulley_spin;
                }
            }
        }
        self.idler_spin
    }
}

/// One connector waypoint inside a closed belt loop (`side`: +1.0 = CCW wrap, -1.0 = CW/crossed).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BeltNode {
    pub connector_id: u64,
    #[serde(default = "default_belt_side")]
    pub side: f64,
}

fn default_belt_side() -> f64 {
    1.0
}

/// Closed rotational drive belt connecting `X >= 2` [`BeltConnector`] sheaves into a circuit.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Belt {
    pub id: u64,
    pub label: String,
    pub nodes: Vec<BeltNode>,
    #[serde(default = "default_belt_max_force")]
    pub max_force: f64,
    #[serde(default = "default_belt_grip")]
    pub grip: f64,
    #[serde(default)]
    pub rest_length: f64,
    #[serde(default = "default_belt_color")]
    pub color: [u8; 3],
    /// Accumulated belt travel distance (m) for animated rib rendering.
    #[serde(skip)]
    pub visual_offset: f64,
}

impl Belt {
    pub fn new(id: u64, label: impl Into<String>, nodes: Vec<BeltNode>) -> Self {
        Self {
            id,
            label: label.into(),
            nodes,
            max_force: default_belt_max_force(),
            grip: default_belt_grip(),
            rest_length: 0.0,
            color: default_belt_color(),
            visual_offset: 0.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Rod {
    pub id: u64,
    pub label: String,
    pub a: Anchor,
    pub b: Anchor,
    pub length: f64,
    pub color: [u8; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PinJoint {
    pub id: u64,
    pub label: String,
    pub a: Anchor,
    pub b: Anchor,
    /// Optional angular motor driving relative angular velocity (rad/s).
    #[serde(default)]
    pub motor_enabled: bool,
    #[serde(default)]
    pub motor_speed: f64,
    #[serde(default)]
    pub max_motor_torque: f64,
}

impl PinJoint {
    pub fn new(id: u64, label: impl Into<String>, a: Anchor, b: Anchor) -> Self {
        Self {
            id,
            label: label.into(),
            a,
            b,
            motor_enabled: false,
            motor_speed: 3.0,
            max_motor_torque: 40.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AppliedForce {
    pub id: u64,
    pub label: String,
    pub body_id: u64,
    #[serde(default)]
    pub local_point: Vec2,
    pub magnitude: f64,
    pub angle_deg: f64,
    #[serde(default)]
    pub local_frame: bool,
    #[serde(default = "default_true")]
    pub enabled: bool,
    /// Optional harmonic driving frequency (Hz). 0.0 = constant force.
    #[serde(default)]
    pub frequency_hz: f64,
    #[serde(default)]
    pub phase_deg: f64,
    pub color: [u8; 3],
}

impl AppliedForce {
    pub fn world_vector_at(&self, body: &Body, sim_time: f64) -> Vec2 {
        if !self.enabled {
            return Vec2::ZERO;
        }
        let modulation = if self.frequency_hz > 1e-6 {
            (std::f64::consts::TAU * self.frequency_hz * sim_time + self.phase_deg.to_radians())
                .cos()
        } else {
            1.0
        };
        let rad = self.angle_deg.to_radians() + if self.local_frame { body.angle } else { 0.0 };
        Vec2::from_angle(rad) * (self.magnitude * modulation)
    }

    pub fn world_vector(&self, body: &Body) -> Vec2 {
        self.world_vector_at(body, 0.0)
    }
}

/// 2D liquid region applying Archimedes upward buoyancy (`F_A = density * V_sub * g`) and drag.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FluidZone {
    pub id: u64,
    pub label: String,
    /// Center of rectangular fluid volume.
    pub pos: Vec2,
    pub width: f64,
    pub height: f64,
    /// Effective 2D area density in kg/m^2 (e.g. 2.5 kg/m^2 for water so 1x1m 1.5kg wood floats).
    pub density: f64,
    /// Hydrodynamic linear drag coefficient inside fluid.
    pub drag: f64,
    pub color: [u8; 3],
}

impl FluidZone {
    pub fn new(id: u64, label: impl Into<String>, pos: Vec2, width: f64, height: f64) -> Self {
        Self {
            id,
            label: label.into(),
            pos,
            width,
            height,
            density: 2.5,
            drag: 1.8,
            color: [38, 152, 224],
        }
    }

    pub fn bounds(&self) -> (Vec2, Vec2) {
        let hw = self.width * 0.5;
        let hh = self.height * 0.5;
        (
            Vec2::new(self.pos.x - hw, self.pos.y - hh),
            Vec2::new(self.pos.x + hw, self.pos.y + hh),
        )
    }

    pub fn contains_point(&self, p: Vec2) -> bool {
        let (min_p, max_p) = self.bounds();
        p.x >= min_p.x && p.x <= max_p.x && p.y >= min_p.y && p.y <= max_p.y
    }

    /// Computes submerged 2D area and centroid of submerged volume for a body.
    pub fn submerged_area_and_center(&self, body: &Body) -> (f64, Vec2) {
        let (f_min, f_max) = self.bounds();
        let (b_min, b_max) = body.world_aabb();
        let ox0 = b_min.x.max(f_min.x);
        let ox1 = b_max.x.min(f_max.x);
        let oy0 = b_min.y.max(f_min.y);
        let oy1 = b_max.y.min(f_max.y);
        if ox1 <= ox0 || oy1 <= oy0 {
            return (0.0, body.pos);
        }

        match &body.shape {
            Shape::Circle { radius } | Shape::Pulley { radius } | Shape::Wheel { radius, .. } => {
                // Exact circular segment area for horizontal surface y = f_max.y when horizontally inside.
                let h_frac = ((ox1 - ox0) / (2.0 * radius).max(1e-9)).clamp(0.0, 1.0);
                let top_sub = (f_max.y - (body.pos.y - radius)).clamp(0.0, 2.0 * radius);
                let bot_cut = (f_min.y - (body.pos.y - radius)).clamp(0.0, 2.0 * radius);
                let seg_area = |h: f64| -> f64 {
                    if h <= 0.0 {
                        0.0
                    } else if h >= 2.0 * radius {
                        std::f64::consts::PI * radius * radius
                    } else {
                        let d = radius - h;
                        radius * radius * (d / radius).clamp(-1.0, 1.0).acos()
                            - d * (radius * radius - d * d).max(0.0).sqrt()
                    }
                };
                let area = (seg_area(top_sub) - seg_area(bot_cut)).max(0.0) * h_frac;
                let cy = 0.5 * (oy0 + oy1);
                (area, Vec2::new(0.5 * (ox0 + ox1), cy))
            }
            _ => {
                // Exact Sutherland-Hodgman rectangle clip across convex parts!
                let mut total_area = 0.0;
                let mut weighted_c = Vec2::ZERO;
                for part in body.world_convex_parts() {
                    let clipped = clip_poly_to_rect(&part.vertices, f_min, f_max);
                    if clipped.len() >= 3 {
                        let a = polygon_signed_area(&clipped).abs();
                        if a > 1e-9 {
                            let mut cx = 0.0;
                            let mut cy = 0.0;
                            let mut s2 = 0.0;
                            for i in 0..clipped.len() {
                                let p = clipped[i];
                                let q = clipped[(i + 1) % clipped.len()];
                                let cr = p.cross(q);
                                s2 += cr;
                                cx += (p.x + q.x) * cr;
                                cy += (p.y + q.y) * cr;
                            }
                            let c = if s2.abs() > 1e-12 {
                                Vec2::new(cx / (3.0 * s2), cy / (3.0 * s2))
                            } else {
                                part.vertices[0]
                            };
                            total_area += a;
                            weighted_c += c * a;
                        }
                    }
                }
                if total_area > 1e-9 {
                    (total_area, weighted_c / total_area)
                } else {
                    (0.0, body.pos)
                }
            }
        }
    }
}

fn clip_poly_to_rect(poly: &[Vec2], min_p: Vec2, max_p: Vec2) -> Vec<Vec2> {
    let mut cur = poly.to_vec();
    for edge in 0..4 {
        if cur.is_empty() {
            break;
        }
        let mut next = Vec::with_capacity(cur.len() + 1);
        let inside = |p: Vec2| -> bool {
            match edge {
                0 => p.x >= min_p.x,
                1 => p.x <= max_p.x,
                2 => p.y >= min_p.y,
                _ => p.y <= max_p.y,
            }
        };
        let intersect = |a: Vec2, b: Vec2| -> Vec2 {
            let d = b - a;
            let t = match edge {
                0 => (min_p.x - a.x) / d.x,
                1 => (max_p.x - a.x) / d.x,
                2 => (min_p.y - a.y) / d.y,
                _ => (max_p.y - a.y) / d.y,
            };
            a + d * t.clamp(0.0, 1.0)
        };
        for i in 0..cur.len() {
            let a = cur[i];
            let b = cur[(i + 1) % cur.len()];
            let ia = inside(a);
            let ib = inside(b);
            if ia && ib {
                next.push(b);
            } else if ia && !ib {
                next.push(intersect(a, b));
            } else if !ia && ib {
                next.push(intersect(a, b));
                next.push(b);
            }
        }
        cur = next;
    }
    cur
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CircuitInSource {
    Dynamo(u64),
    BodySpin(u64),
    PinSpin(u64),
    LightLevel,
    BodyContact(u64),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitInLink {
    pub port_comp_id: u64,
    pub source: Option<CircuitInSource>,
}

/// An imported circuit module rendered in the main physics workspace as a box
/// with left-side Inputs (`IN`) and right-side Outputs (`OUT`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitModule {
    pub id: u64,
    pub label: String,
    pub pos: Vec2,
    pub schematic: CircuitSchematic,
    #[serde(default)]
    pub in_links: Vec<CircuitInLink>,
    #[serde(default)]
    pub mounted_body: Option<(u64, Vec2)>,
}

impl CircuitModule {
    pub fn input_ports(&self) -> Vec<(u64, String, PortInputMode)> {
        self.schematic.workspace_input_ports()
    }

    pub fn output_ports(&self) -> Vec<(u64, String)> {
        self.schematic.workspace_output_ports()
    }

    /// World size `(width, height)` in meters scaled neatly to fit input/output terminals.
    pub fn box_size(&self) -> (f64, f64) {
        let rows = self
            .input_ports()
            .len()
            .max(self.output_ports().len())
            .max(1);
        let h = (1.15 + rows as f64 * 0.56).clamp(1.65, 5.2);
        (2.45, h)
    }

    pub fn world_center(&self, scene: &Scene) -> Vec2 {
        if let Some((bid, local)) = self.mounted_body {
            if let Some(b) = scene.body(bid) {
                return b.local_to_world(local);
            }
        }
        self.pos
    }

    pub fn pin_world_pos(&self, scene: &Scene, is_output: bool, idx: usize, count: usize) -> Vec2 {
        let center = self.world_center(scene);
        let (w, h) = self.box_size();
        let x = center.x + if is_output { w * 0.5 } else { -w * 0.5 };
        let usable_h = (h - 0.65).max(0.4);
        let frac = if count <= 1 {
            0.0
        } else {
            0.5 - (idx as f64) / ((count - 1) as f64)
        };
        Vec2::new(x, center.y - 0.10 + frac * usable_h)
    }

    pub fn contains_world_point(&self, scene: &Scene, p: Vec2) -> bool {
        let c = self.world_center(scene);
        let (w, h) = self.box_size();
        (p.x - c.x).abs() <= w * 0.5 + 0.14 && (p.y - c.y).abs() <= h * 0.5
    }

    pub fn link_for(&self, port_comp_id: u64) -> Option<CircuitInSource> {
        self.in_links
            .iter()
            .find(|l| l.port_comp_id == port_comp_id)
            .and_then(|l| l.source)
    }

    pub fn set_link(&mut self, port_comp_id: u64, source: Option<CircuitInSource>) {
        if let Some(link) = self
            .in_links
            .iter_mut()
            .find(|l| l.port_comp_id == port_comp_id)
        {
            link.source = source;
        } else {
            self.in_links.push(CircuitInLink {
                port_comp_id,
                source,
            });
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ElectricDeviceKind {
    Motor,
    Dynamo,
    Light,
    Pump,
    Electromagnet,
}

impl ElectricDeviceKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Motor => "Electric Motor",
            Self::Dynamo => "Dynamo (Generator)",
            Self::Light => "Electric Light",
            Self::Pump => "Fluid Pump",
            Self::Electromagnet => "Electromagnet",
        }
    }

    pub fn short(self) -> &'static str {
        match self {
            Self::Motor => "Mtr",
            Self::Dynamo => "Dyn",
            Self::Light => "Lamp",
            Self::Pump => "Pump",
            Self::Electromagnet => "Mag",
        }
    }
}

/// Physical electric device placed in the main workspace and powered by a `CircuitModule` output.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ElectricDevice {
    pub id: u64,
    pub label: String,
    pub kind: ElectricDeviceKind,
    pub pos: Vec2,
    #[serde(default)]
    pub angle: f64,
    #[serde(default)]
    pub mounted_body: Option<(u64, Vec2)>,
    #[serde(default)]
    pub target_pin_id: Option<u64>,
    #[serde(default)]
    pub source_circuit_id: Option<u64>,
    #[serde(default)]
    pub source_port_id: Option<u64>,
    #[serde(default = "default_device_r")]
    pub resistance: f64,
    #[serde(default = "default_motor_kv")]
    pub kv: f64,
    #[serde(default = "default_device_strength")]
    pub strength: f64,
    #[serde(default = "default_device_range")]
    pub range: f64,
}

fn default_device_r() -> f64 {
    6.0
}

fn default_motor_kv() -> f64 {
    0.8
}

fn default_device_strength() -> f64 {
    45.0
}

fn default_device_range() -> f64 {
    5.5
}

impl ElectricDevice {
    pub fn new(id: u64, label: impl Into<String>, kind: ElectricDeviceKind, pos: Vec2) -> Self {
        let (resistance, kv, strength, range) = match kind {
            ElectricDeviceKind::Motor => (4.0, 0.85, 65.0, 1.0),
            ElectricDeviceKind::Dynamo => (0.5, 2.2, 35.0, 1.0),
            ElectricDeviceKind::Light => (12.0, 0.0, 1.2, 8.0),
            ElectricDeviceKind::Pump => (6.0, 0.0, 4.2, 6.5),
            ElectricDeviceKind::Electromagnet => (5.0, 0.0, 55.0, 5.5),
        };
        Self {
            id,
            label: label.into(),
            kind,
            pos,
            angle: if kind == ElectricDeviceKind::Pump {
                std::f64::consts::FRAC_PI_2
            } else {
                0.0
            },
            mounted_body: None,
            target_pin_id: None,
            source_circuit_id: None,
            source_port_id: None,
            resistance,
            kv,
            strength,
            range,
        }
    }

    pub fn world_pos(&self, scene: &Scene) -> Vec2 {
        if let Some(pid) = self.target_pin_id {
            if let Some(pin) = scene.pins.iter().find(|p| p.id == pid) {
                if let Some(wp) = scene.anchor_world(pin.a).or_else(|| scene.anchor_world(pin.b)) {
                    return wp;
                }
            }
        }
        if let Some((bid, local)) = self.mounted_body {
            if let Some(b) = scene.body(bid) {
                return b.local_to_world(local);
            }
        }
        self.pos
    }

    pub fn world_angle(&self, scene: &Scene) -> f64 {
        if let Some((bid, _)) = self.mounted_body {
            if let Some(b) = scene.body(bid) {
                return self.angle + b.angle;
            }
        }
        self.angle
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Scene {
    pub name: String,
    #[serde(default)]
    pub settings: WorldSettings,
    pub next_id: u64,
    #[serde(default)]
    pub bodies: Vec<Body>,
    #[serde(default)]
    pub springs: Vec<Spring>,
    #[serde(default)]
    pub cables: Vec<Cable>,
    #[serde(default)]
    pub belt_connectors: Vec<BeltConnector>,
    #[serde(default)]
    pub belts: Vec<Belt>,
    #[serde(default)]
    pub rods: Vec<Rod>,
    #[serde(default)]
    pub pins: Vec<PinJoint>,
    #[serde(default)]
    pub forces: Vec<AppliedForce>,
    #[serde(default)]
    pub fluids: Vec<FluidZone>,
    #[serde(default)]
    pub circuits: Vec<CircuitModule>,
    #[serde(default)]
    pub electric_devices: Vec<ElectricDevice>,
}

/// Self-identifying container for saved `.rphys` preset/scene files.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PresetFile {
    pub format: String,
    pub version: u32,
    #[serde(default)]
    pub app_version: String,
    #[serde(default)]
    pub title: String,
    pub scene: Scene,
}

/// Sanitizes a scene/preset name into a cross-platform `<slug>.rphys` filename.
pub fn preset_filename(scene: &Scene) -> String {
    let mut slug = String::new();
    let mut prev_sep = true;
    for ch in scene.name.chars() {
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
            prev_sep = false;
        } else if !prev_sep {
            slug.push('_');
            prev_sep = true;
        }
    }
    while slug.ends_with('_') {
        slug.pop();
    }
    if slug.is_empty() {
        slug.push_str("preset");
    }
    format!("{slug}.{PRESET_FILE_EXT}")
}

/// Serializes `scene` into the custom `.rphys` preset format.
pub fn encode_preset_file(scene: &Scene) -> Result<String, String> {
    let doc = PresetFile {
        format: PRESET_FORMAT_ID.to_string(),
        version: PRESET_FORMAT_VERSION,
        app_version: env!("CARGO_PKG_VERSION").to_string(),
        title: scene.name.clone(),
        scene: scene.clone(),
    };
    serde_json::to_string_pretty(&doc).map_err(|e| format!("Serialize error: {e}"))
}

/// Encodes `scene` as raw `Scene` JSON when `path` ends in `.json`, otherwise `.rphys`.
#[cfg(not(target_arch = "wasm32"))]
pub fn encode_scene_for_path(scene: &Scene, path: &Path) -> Result<String, String> {
    let is_json = path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|ext| ext.eq_ignore_ascii_case("json"));
    if is_json {
        serde_json::to_string_pretty(scene).map_err(|e| format!("Serialize error: {e}"))
    } else {
        encode_preset_file(scene)
    }
}

/// Decodes either a custom `.rphys` preset file or a legacy `.json` scene file.
pub fn decode_preset_file(text: &str) -> Result<Scene, String> {
    let val: serde_json::Value =
        serde_json::from_str(text).map_err(|e| format!("Invalid preset file: {e}"))?;
    if let Some(fmt) = val.get("format").and_then(|v| v.as_str()) {
        if fmt != PRESET_FORMAT_ID {
            return Err(format!("Unknown preset file format '{fmt}'"));
        }
        let doc: PresetFile =
            serde_json::from_value(val).map_err(|e| format!("Invalid .rphys preset: {e}"))?;
        if doc.version > PRESET_FORMAT_VERSION {
            return Err(format!(
                "Unsupported .rphys version {} (max supported: {PRESET_FORMAT_VERSION})",
                doc.version
            ));
        }
        Ok(doc.scene)
    } else {
        serde_json::from_value::<Scene>(val).map_err(|e| format!("Invalid scene JSON: {e}"))
    }
}

impl Default for Scene {
    fn default() -> Self {
        Self {
            name: "Untitled Problem".to_string(),
            settings: WorldSettings::default(),
            next_id: 1,
            bodies: Vec::new(),
            springs: Vec::new(),
            cables: Vec::new(),
            belt_connectors: Vec::new(),
            belts: Vec::new(),
            rods: Vec::new(),
            pins: Vec::new(),
            forces: Vec::new(),
            fluids: Vec::new(),
            circuits: Vec::new(),
            electric_devices: Vec::new(),
        }
    }
}

impl Scene {
    pub fn alloc_id(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    pub fn body_index(&self, id: u64) -> Option<usize> {
        self.bodies.iter().position(|b| b.id == id)
    }

    pub fn body(&self, id: u64) -> Option<&Body> {
        self.bodies.iter().find(|b| b.id == id)
    }

    pub fn body_mut(&mut self, id: u64) -> Option<&mut Body> {
        self.bodies.iter_mut().find(|b| b.id == id)
    }

    pub fn belt_connector(&self, id: u64) -> Option<&BeltConnector> {
        self.belt_connectors.iter().find(|c| c.id == id)
    }

    pub fn belt_connector_mut(&mut self, id: u64) -> Option<&mut BeltConnector> {
        self.belt_connectors.iter_mut().find(|c| c.id == id)
    }

    pub fn belt(&self, id: u64) -> Option<&Belt> {
        self.belts.iter().find(|b| b.id == id)
    }

    pub fn belt_mut(&mut self, id: u64) -> Option<&mut Belt> {
        self.belts.iter_mut().find(|b| b.id == id)
    }

    /// Makes a `Shape::Pulley` rotatable around a center axle `PinJoint` so motors and belts can drive it.
    /// Reuses an existing center axle pin if present and returns its pin ID.
    pub fn ensure_pulley_rotatable(&mut self, pulley_id: u64) -> Option<u64> {
        let center = {
            let b = self.body_mut(pulley_id)?;
            if !matches!(b.shape, Shape::Pulley { .. }) {
                return None;
            }
            if b.is_static || b.lock_rotation {
                b.is_static = false;
                b.lock_rotation = false;
                if b.mass < 0.5 {
                    b.mass = 2.0;
                }
            }
            b.pos
        };
        if let Some(existing) = self.pins.iter().rev().find(|p| {
            matches!(
                (p.a, p.b),
                (Anchor::Body { body_id: id, local }, _)
                    | (_, Anchor::Body { body_id: id, local })
                    if id == pulley_id && local.length() < 0.25
            )
        }) {
            return Some(existing.id);
        }
        let pid = self.alloc_id();
        self.pins.push(PinJoint::new(
            pid,
            format!("Axle {}", self.pins.len() + 1),
            Anchor::Body {
                body_id: pulley_id,
                local: Vec2::ZERO,
            },
            Anchor::World(center),
        ));
        Some(pid)
    }

    pub fn anchor_world(&self, anchor: Anchor) -> Option<Vec2> {
        match anchor {
            Anchor::World(p) => Some(p),
            Anchor::Body { body_id, local } => {
                self.body(body_id).map(|b| b.local_to_world(local))
            }
        }
    }

    /// Duplicates a body with a small spatial offset and returns the new body ID.
    pub fn duplicate_body(&mut self, body_id: u64, offset: Vec2) -> Option<u64> {
        let mut clone = self.body(body_id)?.clone();
        let new_id = self.alloc_id();
        clone.id = new_id;
        clone.label = format!("{} copy", clone.label);
        clone.pos += offset;
        self.bodies.push(clone);
        Some(new_id)
    }

    /// Removes a body and any springs/cables/rods/pins/forces referencing it.
    pub fn remove_body(&mut self, body_id: u64) {
        self.bodies.retain(|b| b.id != body_id);
        let uses_body = |a: Anchor| matches!(a, Anchor::Body { body_id: id, .. } if id == body_id);
        self.springs
            .retain(|s| !uses_body(s.a) && !uses_body(s.b));
        self.cables.retain(|c| {
            !uses_body(c.a)
                && !uses_body(c.b)
                && !c.pulleys.iter().any(|p| p.body_id == body_id)
        });
        self.rods.retain(|r| !uses_body(r.a) && !uses_body(r.b));
        self.pins.retain(|p| !uses_body(p.a) && !uses_body(p.b));
        self.forces.retain(|f| f.body_id != body_id);
        let valid_pins: Vec<u64> = self.pins.iter().map(|p| p.id).collect();
        for cm in &mut self.circuits {
            if matches!(cm.mounted_body, Some((bid, _)) if bid == body_id) {
                cm.mounted_body = None;
            }
            for link in &mut cm.in_links {
                if matches!(
                    link.source,
                    Some(CircuitInSource::BodySpin(bid) | CircuitInSource::BodyContact(bid)) if bid == body_id
                ) || matches!(link.source, Some(CircuitInSource::PinSpin(pid)) if !valid_pins.contains(&pid))
                {
                    link.source = None;
                }
            }
        }
        for dev in &mut self.electric_devices {
            if matches!(dev.mounted_body, Some((bid, _)) if bid == body_id) {
                dev.mounted_body = None;
            }
            if matches!(dev.target_pin_id, Some(pid) if !valid_pins.contains(&pid)) {
                dev.target_pin_id = None;
            }
        }
        let removed_conns: Vec<u64> = self
            .belt_connectors
            .iter()
            .filter(|c| c.body_id == Some(body_id))
            .map(|c| c.id)
            .collect();
        if !removed_conns.is_empty() {
            self.belt_connectors
                .retain(|c| !removed_conns.contains(&c.id));
            self.prune_belts();
        }
    }

    pub fn remove_belt_connector(&mut self, conn_id: u64) {
        self.belt_connectors.retain(|c| c.id != conn_id);
        self.prune_belts();
    }

    pub fn remove_belt(&mut self, belt_id: u64) {
        self.belts.retain(|b| b.id != belt_id);
    }

    fn prune_belts(&mut self) {
        let valid: Vec<u64> = self.belt_connectors.iter().map(|c| c.id).collect();
        for belt in &mut self.belts {
            belt.nodes.retain(|n| valid.contains(&n.connector_id));
        }
        self.belts.retain(|b| b.nodes.len() >= 2);
    }

    pub fn remove_circuit(&mut self, circuit_id: u64) {
        self.circuits.retain(|c| c.id != circuit_id);
        for dev in &mut self.electric_devices {
            if dev.source_circuit_id == Some(circuit_id) {
                dev.source_circuit_id = None;
                dev.source_port_id = None;
            }
        }
    }

    pub fn remove_electric_device(&mut self, dev_id: u64) {
        self.electric_devices.retain(|d| d.id != dev_id);
        for cm in &mut self.circuits {
            for link in &mut cm.in_links {
                if link.source == Some(CircuitInSource::Dynamo(dev_id)) {
                    link.source = None;
                }
            }
        }
    }

    /// Constructs a physical seesaw (static triangular fulcrum + rotatable plank + pivot PinJoint)
    /// and returns `(fulcrum_id, plank_id, pin_id)`.
    pub fn add_seesaw(
        &mut self,
        pivot_x: f64,
        base_y: f64,
        length: f64,
        fulcrum_height: f64,
        pivot_ratio: f64,
    ) -> (u64, u64, u64) {
        let len = length.clamp(1.6, 18.0);
        let h_fulcrum = fulcrum_height.clamp(0.35, 4.0);
        let ratio = pivot_ratio.clamp(-0.35, 0.35);
        let thickness = (len * 0.036).clamp(0.14, 0.28);
        let half_base = (h_fulcrum * 0.65).clamp(0.28, 1.4);

        let apex_world = Vec2::new(pivot_x, base_y + h_fulcrum);
        let raw_tri = [
            Vec2::new(pivot_x - half_base, base_y),
            Vec2::new(pivot_x + half_base, base_y),
            apex_world,
        ];
        let (local_verts, centroid, _area) =
            normalize_polygon_ccw_and_centroid(&raw_tri).expect("valid seesaw fulcrum");
        let apex_local = apex_world - centroid;

        let fulcrum_id = self.alloc_id();
        let mut fulcrum = Body::new(
            fulcrum_id,
            format!("Fulcrum {}", self.bodies.len() + 1),
            Shape::Polygon {
                vertices: local_verts,
            },
            centroid,
        );
        fulcrum.is_static = true;
        fulcrum.lock_rotation = true;
        fulcrum.color = [100, 116, 139];
        fulcrum.mu_s = 0.50;
        fulcrum.mu_k = 0.40;
        fulcrum.restitution = 0.10;
        self.bodies.push(fulcrum);

        let pivot_offset_x = ratio * len;
        let plank_id = self.alloc_id();
        let mut plank = Body::new(
            plank_id,
            format!("Seesaw {}", self.bodies.len() + 1),
            Shape::Box {
                width: len,
                height: thickness,
            },
            Vec2::new(pivot_x - pivot_offset_x, apex_world.y),
        );
        plank.lock_rotation = false;
        plank.mass = (len * 0.8).clamp(2.0, 12.0);
        plank.mu_s = 0.65;
        plank.mu_k = 0.50;
        plank.restitution = 0.12;
        plank.color = [180, 122, 70];
        self.bodies.push(plank);

        let pin_id = self.alloc_id();
        self.pins.push(PinJoint::new(
            pin_id,
            format!("Pivot {}", self.pins.len() + 1),
            Anchor::Body {
                body_id: plank_id,
                local: Vec2::new(pivot_offset_x, 0.0),
            },
            Anchor::Body {
                body_id: fulcrum_id,
                local: apex_local,
            },
        ));

        (fulcrum_id, plank_id, pin_id)
    }
}

#[derive(Debug, Clone, Default)]
pub struct BodyTelemetry {
    pub gravity: Vec2,
    pub normal: Vec2,
    pub friction: Vec2,
    pub tension: Vec2,
    pub elastic: Vec2,
    pub applied: Vec2,
    pub buoyancy: Vec2,
    pub reaction: Vec2,
    pub net: Vec2,
    pub accel: Vec2,
    pub contact_normal_dir: Option<Vec2>,
    pub kinetic_energy: f64,
    pub potential_energy: f64,
}

#[derive(Debug, Clone, Default)]
pub struct SpringTelemetry {
    pub current_length: f64,
    pub extension: f64,
    pub force_mag: f64,
}

#[derive(Debug, Clone, Default)]
pub struct CableTelemetry {
    pub current_length: f64,
    pub tension: f64,
    pub is_taut: bool,
    pub path_points: Vec<Vec2>,
}

#[derive(Debug, Clone, Default)]
pub struct BeltTelemetry {
    pub current_length: f64,
    pub belt_speed: f64,
    pub tension: f64,
    pub path_points: Vec<Vec2>,
}

#[derive(Debug, Clone, Default)]
pub struct RodTelemetry {
    pub current_length: f64,
    pub axial_force: f64,
}

#[derive(Debug, Clone, Default)]
pub struct PinTelemetry {
    pub reaction: Vec2,
    pub motor_torque: f64,
}

#[derive(Debug, Clone, Default)]
pub struct ElectricDeviceTelemetry {
    pub voltage: f64,
    pub current: f64,
    pub power: f64,
    pub output_value: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct HistorySample {
    pub t: f64,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
    pub speed: f64,
    pub accel: f64,
    pub ek: f64,
    pub ep: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct DrivenPulleyArc {
    pub body_id: u64,
    pub theta_in: f64,
    pub theta_out: f64,
    pub phi_ref: f64,
}

#[derive(Debug, Clone, Default)]
pub struct DrivenCableState {
    pub spans: Vec<f64>,
    pub pulleys: Vec<DrivenPulleyArc>,
}

#[derive(Debug, Clone, Default)]
pub struct SimTelemetry {
    pub sim_time: f64,
    pub bodies: HashMap<u64, BodyTelemetry>,
    pub springs: HashMap<u64, SpringTelemetry>,
    pub cables: HashMap<u64, CableTelemetry>,
    pub belts: HashMap<u64, BeltTelemetry>,
    pub rods: HashMap<u64, RodTelemetry>,
    pub pins: HashMap<u64, PinTelemetry>,
    pub circuits: HashMap<u64, CircuitEvalTelemetry>,
    pub electric_devices: HashMap<u64, ElectricDeviceTelemetry>,
    pub total_ek: f64,
    pub total_ep_grav: f64,
    pub total_ep_elastic: f64,
    pub initial_total_energy: Option<f64>,
    pub trails: HashMap<u64, VecDeque<Vec2>>,
    pub body_history: HashMap<u64, VecDeque<HistorySample>>,
    pub cable_history: HashMap<u64, VecDeque<(f64, f64)>>,
    pub spring_history: HashMap<u64, VecDeque<(f64, f64)>>,
    /// Per-span rest lengths and continuous unwrapped pulley angles for driven cables.
    pub cable_driven_states: HashMap<u64, DrivenCableState>,
}

impl SimTelemetry {
    pub fn total_energy(&self) -> f64 {
        self.total_ek + self.total_ep_grav + self.total_ep_elastic
    }

    pub fn clear_histories(&mut self) {
        self.sim_time = 0.0;
        self.initial_total_energy = None;
        self.trails.clear();
        self.body_history.clear();
        self.cable_history.clear();
        self.spring_history.clear();
        self.cable_driven_states.clear();
    }

    pub fn record_history(&mut self, scene: &Scene) {
        const MAX_SAMPLES: usize = 900;
        const MAX_TRAIL: usize = 300;

        if self.initial_total_energy.is_none() {
            self.initial_total_energy = Some(self.total_energy());
        }

        for b in &scene.bodies {
            if b.is_static {
                continue;
            }
            let trail = self.trails.entry(b.id).or_default();
            let should_push = trail
                .back()
                .map(|&last| last.distance(b.pos) > 0.035)
                .unwrap_or(true);
            if should_push {
                if trail.len() >= MAX_TRAIL {
                    trail.pop_front();
                }
                trail.push_back(b.pos);
            }

            let bt = self.bodies.get(&b.id).cloned().unwrap_or_default();
            let hist = self.body_history.entry(b.id).or_default();
            if hist.len() >= MAX_SAMPLES {
                hist.pop_front();
            }
            hist.push_back(HistorySample {
                t: self.sim_time,
                x: b.pos.x,
                y: b.pos.y,
                vx: b.vel.x,
                vy: b.vel.y,
                speed: b.vel.length(),
                accel: bt.accel.length(),
                ek: bt.kinetic_energy,
                ep: bt.potential_energy,
            });
        }

        for c in &scene.cables {
            let ct = self.cables.get(&c.id).cloned().unwrap_or_default();
            let hist = self.cable_history.entry(c.id).or_default();
            if hist.len() >= MAX_SAMPLES {
                hist.pop_front();
            }
            hist.push_back((self.sim_time, ct.tension));
        }

        for s in &scene.springs {
            let st = self.springs.get(&s.id).cloned().unwrap_or_default();
            let hist = self.spring_history.entry(s.id).or_default();
            if hist.len() >= MAX_SAMPLES {
                hist.pop_front();
            }
            hist.push_back((self.sim_time, st.force_mag));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_normalization_inertia_and_concave_decomposition() {
        // Clockwise rectangle shifted to (5, 7) with redundant midpoint on bottom edge.
        let cw_rect = vec![
            Vec2::new(3.0, 6.0),
            Vec2::new(3.0, 8.0),
            Vec2::new(7.0, 8.0),
            Vec2::new(7.0, 6.0),
            Vec2::new(5.0, 6.0),
        ];
        let (local, centroid, area) = normalize_polygon_ccw_and_centroid(&cw_rect).unwrap();
        assert!((centroid.x - 5.0).abs() < 1e-9 && (centroid.y - 7.0).abs() < 1e-9);
        assert!((area - 8.0).abs() < 1e-9);
        assert_eq!(local.len(), 4);
        assert!(polygon_is_convex(&local));
        // Inertia of 4x2 rectangle of mass 6 kg: m*(w^2 + h^2)/12 = 6*(16+4)/12 = 10.0 kg*m^2.
        let inertia = polygon_inertia(&local, 6.0);
        assert!((inertia - 10.0).abs() < 1e-7, "inertia={inertia}");

        // Concave L-shape must decompose into exactly 2 convex pieces whose areas sum cleanly.
        let l_verts = l_shape_polygon_vertices(2.0, 2.0, 0.5);
        assert!(!polygon_is_convex(&l_verts));
        let parts = decompose_convex_ccw(&l_verts);
        assert!(parts.len() >= 2 && parts.len() <= 3, "parts={}", parts.len());
        let sum_area: f64 = parts
            .iter()
            .map(|p| polygon_signed_area(&p.vertices).abs())
            .sum();
        assert!(
            (sum_area - (2.0 * 2.0 - 1.5 * 1.5)).abs() < 1e-6,
            "sum_area={sum_area}"
        );
        assert!(polygon_contains_point(&l_verts, Vec2::new(-0.4, -0.4)));
        assert!(!polygon_contains_point(&l_verts, Vec2::new(0.4, 0.4)));
    }

    #[test]
    fn body_density_and_mass_stay_coupled_across_shapes() {
        let mut box_body = Body::new(
            1,
            "Block",
            Shape::Box {
                width: 2.0,
                height: 1.5,
            },
            Vec2::ZERO,
        );
        box_body.set_density(4.0);
        assert!((box_body.area() - 3.0).abs() < 1e-9);
        assert!((box_body.mass - 12.0).abs() < 1e-9);
        assert!((box_body.density() - 4.0).abs() < 1e-9);

        let poly_body = Body::new(
            2,
            "Hex",
            Shape::Polygon {
                vertices: regular_polygon_vertices(6, 1.0, 0.0),
            },
            Vec2::ZERO,
        );
        let mut pb = poly_body;
        pb.set_density(2.5);
        assert!((pb.mass - 2.5 * pb.area()).abs() < 1e-9);
        assert!((pb.density() - 2.5).abs() < 1e-9);
    }

    #[test]
    fn rphys_preset_file_roundtrip_and_version_validation() {
        let sc = Scene {
            name: "Inclined Plane + 30° Mass".to_string(),
            ..Scene::default()
        };
        assert_eq!(preset_filename(&sc), "inclined_plane_30_mass.rphys");

        let encoded = encode_preset_file(&sc).unwrap();
        assert!(encoded.contains(PRESET_FORMAT_ID));
        let decoded = decode_preset_file(&encoded).unwrap();
        assert_eq!(decoded.name, sc.name);

        // Legacy raw Scene JSON still loads cleanly.
        let legacy = serde_json::to_string(&sc).unwrap();
        assert_eq!(decode_preset_file(&legacy).unwrap().name, sc.name);

        // Future version and foreign format produce clear errors.
        let bad_ver = encoded.replace("\"version\": 1", "\"version\": 99");
        assert!(decode_preset_file(&bad_ver).unwrap_err().contains("Unsupported .rphys version"));
        let bad_fmt = encoded.replace(PRESET_FORMAT_ID, "other-app");
        assert!(decode_preset_file(&bad_fmt).unwrap_err().contains("Unknown preset file format"));
    }

    #[test]
    fn cogwheel_geometry_decomposition_and_mesh_alignment() {
        for &teeth in &[6u32, 10, 12, 20] {
            let r = 1.2;
            let depth = default_cogwheel_tooth_depth(r, teeth);
            let shape = Shape::Cogwheel {
                radius: r,
                teeth,
                tooth_depth: depth,
            };
            let outline = shape.local_polygon().expect("cogwheel outline");
            assert_eq!(outline.len(), teeth as usize * 4);
            assert!(polygon_signed_area(&outline) > 0.0);
            assert!(!polygon_self_intersects(&outline));

            let parts = shape.local_convex_parts();
            assert_eq!(parts.len(), teeth as usize + 1);
            let mut sum_area = 0.0;
            for part in &parts {
                assert!(polygon_is_convex(&part.vertices));
                let a = polygon_signed_area(&part.vertices);
                assert!(a > 0.0);
                sum_area += a;
            }
            assert!((sum_area - shape.area()).abs() < 1e-9);
            assert!(shape.inertia(3.0) > 0.0);
        }

        // Two equal-module gears placed at R1 + R2 with cogwheel_mesh_angle must not overlap.
        let r1 = 1.0;
        let r2 = 2.0;
        let depth = default_cogwheel_tooth_depth(r1, 10);
        let a = Body::new(
            1,
            "G1",
            Shape::Cogwheel {
                radius: r1,
                teeth: 10,
                tooth_depth: depth,
            },
            Vec2::ZERO,
        );
        let mut b = Body::new(
            2,
            "G2",
            Shape::Cogwheel {
                radius: r2,
                teeth: 20,
                tooth_depth: depth,
            },
            Vec2::new(r1 + r2, 0.0),
        );
        b.angle = cogwheel_mesh_angle(a.pos, a.angle, 10, b.pos, 20);
        let contacts = crate::collision::detect_contacts(&[a, b]);
        assert!(
            contacts.is_empty(),
            "meshed gears overlapped initially: {contacts:?}"
        );
    }
}
