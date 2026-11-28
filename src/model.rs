use crate::math::Vec2;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorldSettings {
    /// Downward gravitational acceleration g (m/s^2).
    pub gravity: f64,
    /// Linear air drag coefficient (1/s).
    pub air_drag: f64,
    /// Substeps per 1/60s simulation frame.
    pub substeps: u32,
    /// Constraint solver iterations per substep.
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
    pub angle: f64,
    pub vel: Vec2,
    pub omega: f64,
    pub mass: f64,
    pub is_static: bool,
    pub lock_rotation: bool,
    pub mu_s: f64,
    pub mu_k: f64,
    pub restitution: f64,
    pub collidable: bool,
    pub color: [u8; 3],
    #[serde(skip)]
    pub pulley_spin: f64,
}

impl Body {
    pub fn new(id: u64, label: impl Into<String>, shape: Shape, pos: Vec2) -> Self {
        let (is_static, collidable, color, restitution) = match shape {
            Shape::Box { .. } => (false, true, [45, 136, 178], 0.10),
            Shape::Circle { .. } => (false, true, [217, 107, 56], 0.65),
            Shape::Ramp { .. } => (true, true, [110, 122, 138], 0.05),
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
    pub damping: f64,
    pub tension_only: bool,
    pub color: [u8; 3],
}

fn default_true() -> bool {
    true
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
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AppliedForce {
    pub id: u64,
    pub label: String,
    pub body_id: u64,
    pub local_point: Vec2,
    pub magnitude: f64,
    pub angle_deg: f64,
    pub local_frame: bool,
    pub enabled: bool,
    pub color: [u8; 3],
}

impl AppliedForce {
    pub fn world_vector(&self, body: &Body) -> Vec2 {
        if !self.enabled {
            return Vec2::ZERO;
        }
        let rad = self.angle_deg.to_radians() + if self.local_frame { body.angle } else { 0.0 };
        Vec2::from_angle(rad) * self.magnitude
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Scene {
    pub name: String,
    pub settings: WorldSettings,
    pub next_id: u64,
    pub bodies: Vec<Body>,
    pub springs: Vec<Spring>,
    pub cables: Vec<Cable>,
    pub rods: Vec<Rod>,
    pub pins: Vec<PinJoint>,
    pub forces: Vec<AppliedForce>,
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
    pub reaction: Vec2,
    pub net: Vec2,
    pub accel: Vec2,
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
}

#[derive(Debug, Clone, Copy, Default)]
pub struct HistorySample {
    pub t: f64,
    pub x: f64,
    pub y: f64,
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
    pub trails: HashMap<u64, VecDeque<Vec2>>,
    pub body_history: HashMap<u64, VecDeque<HistorySample>>,
    pub cable_history: HashMap<u64, VecDeque<(f64, f64)>>,
    pub spring_history: HashMap<u64, VecDeque<(f64, f64)>>,
}

impl SimTelemetry {
    pub fn clear_histories(&mut self) {
        self.sim_time = 0.0;
        self.trails.clear();
        self.body_history.clear();
        self.cable_history.clear();
        self.spring_history.clear();
    }

    pub fn record_history(&mut self, scene: &Scene) {
        const MAX_SAMPLES: usize = 600;
        const MAX_TRAIL: usize = 240;

        for b in &scene.bodies {
            if b.is_static {
                continue;
            }
            let trail = self.trails.entry(b.id).or_default();
            let should_push = trail
                .back()
                .map(|&last| last.distance(b.pos) > 0.04)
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
