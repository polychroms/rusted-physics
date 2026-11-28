use crate::math::Vec2;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};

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
}

impl Default for WorldSettings {
    fn default() -> Self {
        Self {
            gravity: 9.81,
            air_drag: 0.0,
            substeps: 32,
            solver_iters: 6,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    Box { width: f64, height: f64 },
    Circle { radius: f64 },
    /// Right-triangle wedge centered at its centroid.
    /// `flip = false`: right angle at bottom-left, slope descends to the right.
    /// `flip = true`: right angle at bottom-right, slope ascends to the right.
    Ramp { base: f64, height: f64, flip: bool },
    /// Pulley wheel over which cables can be routed.
    Pulley { radius: f64 },
}

impl Shape {
    /// Counter-clockwise local polygon vertices for Box and Ramp; None for Circle/Pulley.
    pub fn local_polygon(&self) -> Option<Vec<Vec2>> {
        match *self {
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
            Shape::Circle { .. } | Shape::Pulley { .. } => None,
        }
    }

    pub fn area(&self) -> f64 {
        match *self {
            Shape::Box { width, height } => width * height,
            Shape::Circle { radius } | Shape::Pulley { radius } => {
                std::f64::consts::PI * radius * radius
            }
            Shape::Ramp { base, height, .. } => 0.5 * base * height,
        }
    }

    pub fn bounding_radius(&self) -> f64 {
        match *self {
            Shape::Box { width, height } => 0.5 * (width * width + height * height).sqrt(),
            Shape::Circle { radius } | Shape::Pulley { radius } => radius,
            Shape::Ramp { base, height, .. } => {
                let b = (2.0 / 3.0) * base;
                let h = (2.0 / 3.0) * height;
                (b * b + h * h).sqrt()
            }
        }
    }

    /// Exact moment of inertia around centroid for uniform mass `m`.
    pub fn inertia(&self, mass: f64) -> f64 {
        match *self {
            Shape::Box { width, height } => mass * (width * width + height * height) / 12.0,
            Shape::Circle { radius } | Shape::Pulley { radius } => 0.5 * mass * radius * radius,
            Shape::Ramp { base, height, .. } => mass * (base * base + height * height) / 18.0,
        }
    }

    /// Distance from centroid down to bottom edge at angle = 0.
    pub fn bottom_offset(&self) -> f64 {
        match *self {
            Shape::Box { height, .. } => height * 0.5,
            Shape::Circle { radius } | Shape::Pulley { radius } => radius,
            Shape::Ramp { height, .. } => height / 3.0,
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
        let (is_static, collidable, color, restitution) = match shape {
            Shape::Box { .. } => (false, true, [56, 152, 208], 0.10),
            Shape::Circle { .. } => (false, true, [234, 112, 52], 0.65),
            Shape::Ramp { .. } => (true, true, [100, 116, 139], 0.05),
            Shape::Pulley { .. } => (true, true, [82, 95, 112], 0.0),
        };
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
            lock_rotation: matches!(shape, Shape::Pulley { .. }),
            mu_s: 0.30,
            mu_k: 0.25,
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
        if !self.is_static {
            self.color = col;
        }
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
        match self.shape {
            Shape::Box { width, height } => {
                local.x.abs() <= width * 0.5 && local.y.abs() <= height * 0.5
            }
            Shape::Circle { radius } | Shape::Pulley { radius } => {
                local.length_sq() <= radius * radius
            }
            Shape::Ramp { .. } => {
                if let Some(verts) = self.shape.local_polygon() {
                    let n = verts.len();
                    for i in 0..n {
                        let a = verts[i];
                        let b = verts[(i + 1) % n];
                        if (b - a).cross(local - a) < -1e-9 {
                            return false;
                        }
                    }
                    true
                } else {
                    false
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

        match body.shape {
            Shape::Circle { radius } | Shape::Pulley { radius } => {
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
                let aabb_area = ((b_max.x - b_min.x) * (b_max.y - b_min.y)).max(1e-9);
                let overlap_area = (ox1 - ox0) * (oy1 - oy0);
                let frac = (overlap_area / aabb_area).clamp(0.0, 1.0);
                let area = body.shape.area() * frac;
                (area, Vec2::new(0.5 * (ox0 + ox1), 0.5 * (oy0 + oy1)))
            }
        }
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
    pub rods: Vec<Rod>,
    #[serde(default)]
    pub pins: Vec<PinJoint>,
    #[serde(default)]
    pub forces: Vec<AppliedForce>,
    #[serde(default)]
    pub fluids: Vec<FluidZone>,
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
            rods: Vec::new(),
            pins: Vec::new(),
            forces: Vec::new(),
            fluids: Vec::new(),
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
pub struct RodTelemetry {
    pub current_length: f64,
    pub axial_force: f64,
}

#[derive(Debug, Clone, Default)]
pub struct PinTelemetry {
    pub reaction: Vec2,
    pub motor_torque: f64,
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

#[derive(Debug, Clone, Default)]
pub struct SimTelemetry {
    pub sim_time: f64,
    pub bodies: HashMap<u64, BodyTelemetry>,
    pub springs: HashMap<u64, SpringTelemetry>,
    pub cables: HashMap<u64, CableTelemetry>,
    pub rods: HashMap<u64, RodTelemetry>,
    pub pins: HashMap<u64, PinTelemetry>,
    pub total_ek: f64,
    pub total_ep_grav: f64,
    pub total_ep_elastic: f64,
    pub initial_total_energy: Option<f64>,
    pub trails: HashMap<u64, VecDeque<Vec2>>,
    pub body_history: HashMap<u64, VecDeque<HistorySample>>,
    pub cable_history: HashMap<u64, VecDeque<(f64, f64)>>,
    pub spring_history: HashMap<u64, VecDeque<(f64, f64)>>,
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
