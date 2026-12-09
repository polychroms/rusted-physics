#![allow(clippy::too_many_arguments)]

use crate::math::{dist_to_segment, Vec2};
use crate::model::{
    cogwheel_params, Anchor, Belt, BeltConnector, Body, Cable, CircuitInSource, CircuitModule,
    ElectricDevice, ElectricDeviceKind, FluidZone, PinJoint, PulleyWaypoint, Rod, Scene, Shape,
    SimTelemetry, Spring,
};
use crate::physics::{
    body_weight_decomposition, compute_belt_geometry, compute_belt_geometry_from_sheaves,
    compute_cable_geometry, compute_projectile_preview, default_belt_wrap_side,
};
use crate::theme::StudioTheme;
use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Stroke, Vec2 as EguiVec2,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Selection {
    Body(u64),
    Spring(u64),
    Cable(u64),
    BeltConnector(u64),
    Belt(u64),
    Rod(u64),
    Pin(u64),
    Force(u64),
    Fluid(u64),
    Circuit(u64),
    ElectricDevice(u64),
}

#[derive(Debug, Clone, Copy)]
pub struct ViewOptions {
    pub theme: StudioTheme,
    pub show_grid: bool,
    pub snap_to_grid: bool,
    pub grid_step: f64,
    pub show_fbd: bool,
    pub show_fbd_labels: bool,
    pub decompose_gravity: bool,
    pub show_vel_acc: bool,
    pub show_projectiles: bool,
    pub show_trails: bool,
    pub force_scale: f64,
}

impl Default for ViewOptions {
    fn default() -> Self {
        Self {
            theme: StudioTheme::LiquidRust,
            show_grid: true,
            snap_to_grid: true,
            grid_step: 0.5,
            show_fbd: true,
            show_fbd_labels: true,
            decompose_gravity: false,
            show_vel_acc: false,
            show_projectiles: true,
            show_trails: true,
            force_scale: 3.2,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Camera {
    pub center: Vec2,
    pub ppm: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            center: Vec2::new(0.0, 3.2),
            ppm: 68.0,
        }
    }
}

impl Camera {
    pub fn world_to_screen(&self, p: Vec2, rect: Rect) -> Pos2 {
        let sx = rect.center().x + ((p.x - self.center.x) * self.ppm) as f32;
        let sy = rect.center().y - ((p.y - self.center.y) * self.ppm) as f32;
        Pos2::new(sx, sy)
    }

    pub fn screen_to_world(&self, pos: Pos2, rect: Rect) -> Vec2 {
        let wx = self.center.x + (pos.x - rect.center().x) as f64 / self.ppm;
        let wy = self.center.y - (pos.y - rect.center().y) as f64 / self.ppm;
        Vec2::new(wx, wy)
    }

    pub fn zoom_at(&mut self, screen_pos: Pos2, rect: Rect, factor: f64) {
        let before = self.screen_to_world(screen_pos, rect);
        self.ppm = (self.ppm * factor).clamp(14.0, 320.0);
        let after = self.screen_to_world(screen_pos, rect);
        self.center += before - after;
    }

    pub fn fit_scene(&mut self, scene: &Scene, rect: Rect) {
        if (scene.bodies.is_empty() && scene.fluids.is_empty())
            || rect.width() < 40.0
            || rect.height() < 40.0
        {
            *self = Self::default();
            return;
        }
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;

        let mut has_focus = false;
        for b in &scene.bodies {
            let is_wide_floor = b.is_static
                && matches!(b.shape, Shape::Box { width, height } if width > 14.0 && height < 2.0);
            if is_wide_floor {
                continue;
            }
            has_focus = true;
            let r = b.shape.bounding_radius();
            min_x = min_x.min(b.pos.x - r);
            max_x = max_x.max(b.pos.x + r);
            min_y = min_y.min(b.pos.y - r);
            max_y = max_y.max(b.pos.y + r);
        }
        for fz in &scene.fluids {
            has_focus = true;
            let (fmin, fmax) = fz.bounds();
            min_x = min_x.min(fmin.x);
            max_x = max_x.max(fmax.x);
            min_y = min_y.min(fmin.y);
            max_y = max_y.max(fmax.y);
        }
        for bc in &scene.belt_connectors {
            has_focus = true;
            let wp = bc.world_pos(scene);
            min_x = min_x.min(wp.x - bc.radius);
            max_x = max_x.max(wp.x + bc.radius);
            min_y = min_y.min(wp.y - bc.radius);
            max_y = max_y.max(wp.y + bc.radius);
        }
        if !has_focus {
            self.center = Vec2::new(0.0, 3.0);
            self.ppm = 68.0;
            return;
        }
        min_y = min_y.min(-0.6);
        let pad_x = ((max_x - min_x) * 0.25).max(1.8);
        let pad_y = ((max_y - min_y) * 0.25).max(1.6);
        let w = (max_x - min_x) + 2.0 * pad_x;
        let h = (max_y - min_y) + 2.0 * pad_y;
        self.center = Vec2::new(0.5 * (min_x + max_x), 0.5 * (min_y + max_y));
        let ppm_x = rect.width() as f64 / w.max(2.0);
        let ppm_y = rect.height() as f64 / h.max(2.0);
        self.ppm = ppm_x.min(ppm_y).clamp(24.0, 120.0);
    }
}

pub struct Palette {
    pub bg: Color32,
    pub grid_minor: Color32,
    pub grid_major: Color32,
    pub axis: Color32,
    pub ink: Color32,
    pub ink_muted: Color32,
    pub hatch: Color32,
    pub selection: Color32,
    pub label_bg: Color32,
}

pub fn palette(theme: StudioTheme) -> Palette {
    match theme {
        StudioTheme::LiquidRust => Palette {
            bg: Color32::from_rgb(11, 7, 10),
            grid_minor: Color32::from_rgb(30, 18, 23),
            grid_major: Color32::from_rgb(56, 32, 34),
            axis: Color32::from_rgb(138, 76, 52),
            ink: Color32::from_rgb(255, 247, 242),
            ink_muted: Color32::from_rgb(214, 182, 168),
            hatch: Color32::from_rgb(228, 164, 132),
            selection: Color32::from_rgb(255, 138, 76),
            label_bg: Color32::from_rgba_unmultiplied(21, 12, 16, 228),
        },
        StudioTheme::SlateDark => Palette {
            bg: Color32::from_rgb(13, 18, 26),
            grid_minor: Color32::from_rgb(22, 30, 42),
            grid_major: Color32::from_rgb(33, 46, 64),
            axis: Color32::from_rgb(72, 98, 130),
            ink: Color32::from_rgb(232, 239, 248),
            ink_muted: Color32::from_rgb(142, 160, 184),
            hatch: Color32::from_rgb(156, 174, 196),
            selection: Color32::from_rgb(251, 191, 36),
            label_bg: Color32::from_rgba_unmultiplied(15, 21, 31, 224),
        },
        StudioTheme::Blueprint => Palette {
            bg: Color32::from_rgb(9, 22, 42),
            grid_minor: Color32::from_rgb(16, 38, 68),
            grid_major: Color32::from_rgb(26, 58, 102),
            axis: Color32::from_rgb(64, 128, 196),
            ink: Color32::from_rgb(228, 242, 255),
            ink_muted: Color32::from_rgb(136, 178, 224),
            hatch: Color32::from_rgb(148, 194, 240),
            selection: Color32::from_rgb(56, 189, 248),
            label_bg: Color32::from_rgba_unmultiplied(10, 25, 48, 226),
        },
        StudioTheme::PaperLight => Palette {
            bg: Color32::from_rgb(248, 250, 252),
            grid_minor: Color32::from_rgb(233, 238, 245),
            grid_major: Color32::from_rgb(210, 220, 232),
            axis: Color32::from_rgb(138, 154, 176),
            ink: Color32::from_rgb(24, 33, 47),
            ink_muted: Color32::from_rgb(94, 108, 128),
            hatch: Color32::from_rgb(78, 92, 110),
            selection: Color32::from_rgb(234, 88, 12),
            label_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 232),
        },
    }
}

pub fn body_rotation_handle_world(body: &Body, cam: &Camera) -> Vec2 {
    let dist = body.shape.bounding_radius() + 26.0 / cam.ppm;
    body.local_to_world(Vec2::new(0.0, dist))
}

pub fn body_velocity_handle_world(body: &Body) -> Option<Vec2> {
    if body.is_static {
        return None;
    }
    let speed = body.vel.length();
    if speed <= 0.05 {
        return None;
    }
    let len_w = (speed * 0.35).clamp(0.4, 3.2);
    Some(body.pos + (body.vel / speed) * len_w)
}

/// Snaps a world point to body center/face midpoints or grid for clean problem construction.
pub fn resolve_anchor(
    scene: &Scene,
    world_pos: Vec2,
    cam: &Camera,
    opts: &ViewOptions,
    allow_pulley: bool,
) -> (Anchor, Vec2) {
    let snap_world = 14.0 / cam.ppm;
    for pass_static in [false, true] {
        for b in scene.bodies.iter().rev() {
            if b.is_static != pass_static {
                continue;
            }
            if !allow_pulley && matches!(b.shape, Shape::Pulley { .. }) {
                continue;
            }
            if !b.contains_world_point(world_pos) {
                continue;
            }
            if world_pos.distance(b.pos) <= snap_world.max(b.shape.bounding_radius() * 0.28) {
                return (
                    Anchor::Body {
                        body_id: b.id,
                        local: Vec2::ZERO,
                    },
                    b.pos,
                );
            }
            match &b.shape {
                Shape::Box { width, height } => {
                    let candidates = [
                        Vec2::new(0.0, height * 0.5),
                        Vec2::new(0.0, -height * 0.5),
                        Vec2::new(width * 0.5, 0.0),
                        Vec2::new(-width * 0.5, 0.0),
                    ];
                    for local in candidates {
                        let wp = b.local_to_world(local);
                        if world_pos.distance(wp) <= snap_world * 1.15 {
                            return (
                                Anchor::Body {
                                    body_id: b.id,
                                    local,
                                },
                                wp,
                            );
                        }
                    }
                }
                Shape::Polygon { vertices } => {
                    for i in 0..vertices.len() {
                        let v0 = vertices[i];
                        let v1 = vertices[(i + 1) % vertices.len()];
                        for local in [v0, (v0 + v1) * 0.5] {
                            let wp = b.local_to_world(local);
                            if world_pos.distance(wp) <= snap_world * 1.15 {
                                return (
                                    Anchor::Body {
                                        body_id: b.id,
                                        local,
                                    },
                                    wp,
                                );
                            }
                        }
                    }
                }
                _ => {}
            }
            let local = b.world_to_local(world_pos);
            return (
                Anchor::Body {
                    body_id: b.id,
                    local,
                },
                world_pos,
            );
        }
    }
    let snapped = if opts.snap_to_grid && opts.grid_step > 0.0 {
        Vec2::new(
            (world_pos.x / opts.grid_step).round() * opts.grid_step,
            (world_pos.y / opts.grid_step).round() * opts.grid_step,
        )
    } else {
        world_pos
    };
    (Anchor::World(snapped), snapped)
}

/// Hit-tests `IN` / `OUT` pins on every `CircuitModule` box:
/// returns `(circuit_id, is_output, port_comp_id, pin_world_pos)`.
pub fn hit_circuit_pin(
    scene: &Scene,
    world_pos: Vec2,
    cam: &Camera,
) -> Option<(u64, bool, u64, Vec2)> {
    // 18px tolerance works reliably for both mouse cursors and phone touchscreens.
    let tol = 18.0 / cam.ppm;
    for cm in scene.circuits.iter().rev() {
        let outs = cm.output_ports();
        let oc = outs.len();
        for (i, &(pid, _)) in outs.iter().enumerate() {
            let wp = cm.pin_world_pos(scene, true, i, oc);
            if wp.distance(world_pos) <= tol {
                return Some((cm.id, true, pid, wp));
            }
        }
        let ins = cm.input_ports();
        let ic = ins.len();
        for (i, &(pid, _, _)) in ins.iter().enumerate() {
            let wp = cm.pin_world_pos(scene, false, i, ic);
            if wp.distance(world_pos) <= tol {
                return Some((cm.id, false, pid, wp));
            }
        }
    }
    None
}

/// Generous disc hit-test for `BeltConnector`s while routing belts or placing connectors.
pub fn hit_belt_connector(scene: &Scene, world_pos: Vec2, cam: &Camera) -> Option<u64> {
    let min_r = 16.0 / cam.ppm;
    for bc in scene.belt_connectors.iter().rev() {
        let wp = bc.world_pos(scene);
        if wp.distance(world_pos) <= bc.radius.max(min_r) {
            return Some(bc.id);
        }
    }
    None
}

/// Hit-tests all scene elements at `world_pos`.
pub fn hit_test(
    scene: &Scene,
    telemetry: &SimTelemetry,
    world_pos: Vec2,
    cam: &Camera,
    opts: &ViewOptions,
) -> Option<Selection> {
    let tol = 10.0 / cam.ppm;

    for dev in scene.electric_devices.iter().rev() {
        if dev.world_pos(scene).distance(world_pos) <= tol * 1.65 {
            return Some(Selection::ElectricDevice(dev.id));
        }
    }

    for cm in scene.circuits.iter().rev() {
        if cm.contains_world_point(scene, world_pos) {
            return Some(Selection::Circuit(cm.id));
        }
    }

    for p in scene.pins.iter().rev() {
        if let Some(pos) = scene.anchor_world(p.a).or_else(|| scene.anchor_world(p.b)) {
            if pos.distance(world_pos) <= tol * 1.25 {
                return Some(Selection::Pin(p.id));
            }
        }
    }

    for bc in scene.belt_connectors.iter().rev() {
        let wp = bc.world_pos(scene);
        let d = wp.distance(world_pos);
        let hit = if bc.body_id.is_none() {
            d <= bc.radius.max(tol * 1.35)
        } else {
            (d - bc.radius).abs() <= tol * 0.95
        };
        if hit {
            return Some(Selection::BeltConnector(bc.id));
        }
    }

    for f in scene.forces.iter().rev() {
        if let Some(b) = scene.body(f.body_id) {
            let start = b.local_to_world(f.local_point);
            let fv = f.world_vector_at(b, telemetry.sim_time);
            let mag = fv.length().max(f.magnitude.min(1.0));
            let dir = if fv.length() > 1e-4 {
                fv.normalized_or_zero()
            } else {
                Vec2::from_angle(f.angle_deg.to_radians())
            };
            let len_w = arrow_world_len(mag, cam, opts);
            let end = start + dir * len_w;
            if dist_to_segment(world_pos, start, end) <= tol {
                return Some(Selection::Force(f.id));
            }
        }
    }

    for b in scene.bodies.iter().rev() {
        if (!b.is_static || matches!(b.shape, Shape::Pulley { .. }))
            && b.contains_world_point(world_pos)
        {
            return Some(Selection::Body(b.id));
        }
    }

    for s in scene.springs.iter().rev() {
        if let (Some(a), Some(b)) = (scene.anchor_world(s.a), scene.anchor_world(s.b)) {
            if dist_to_segment(world_pos, a, b) <= tol * 1.3 {
                return Some(Selection::Spring(s.id));
            }
        }
    }
    for c in scene.cables.iter().rev() {
        let pts = telemetry
            .cables
            .get(&c.id)
            .map(|ct| ct.path_points.clone())
            .or_else(|| compute_cable_geometry(scene, c).map(|g| g.path_points))
            .unwrap_or_default();
        for w in pts.windows(2) {
            if dist_to_segment(world_pos, w[0], w[1]) <= tol {
                return Some(Selection::Cable(c.id));
            }
        }
    }
    for belt in scene.belts.iter().rev() {
        let pts = telemetry
            .belts
            .get(&belt.id)
            .map(|bt| bt.path_points.clone())
            .or_else(|| compute_belt_geometry(scene, belt).map(|g| g.path_points))
            .unwrap_or_default();
        for w in pts.windows(2) {
            if dist_to_segment(world_pos, w[0], w[1]) <= tol * 1.25 {
                return Some(Selection::Belt(belt.id));
            }
        }
    }
    for r in scene.rods.iter().rev() {
        if let (Some(a), Some(b)) = (scene.anchor_world(r.a), scene.anchor_world(r.b)) {
            if dist_to_segment(world_pos, a, b) <= tol {
                return Some(Selection::Rod(r.id));
            }
        }
    }

    for fz in scene.fluids.iter().rev() {
        if fz.contains_point(world_pos) {
            return Some(Selection::Fluid(fz.id));
        }
    }

    for b in scene.bodies.iter().rev() {
        if b.is_static
            && !matches!(b.shape, Shape::Pulley { .. })
            && b.contains_world_point(world_pos)
        {
            return Some(Selection::Body(b.id));
        }
    }

    None
}

pub fn arrow_world_len(force_newtons: f64, cam: &Camera, opts: &ViewOptions) -> f64 {
    if force_newtons <= 1e-4 {
        return 0.0;
    }
    let px = (force_newtons * opts.force_scale).min(130.0 + (force_newtons * 0.5).sqrt() * 8.0);
    let px = px.clamp(22.0, 210.0);
    px / cam.ppm
}

/// Renders the entire physics studio canvas.
pub fn draw_scene(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    telemetry: &SimTelemetry,
    cam: &Camera,
    opts: &ViewOptions,
    selection: Option<Selection>,
) {
    let pal = palette(opts.theme);
    painter.rect_filled(rect, 0.0_f32, pal.bg);

    if opts.show_grid {
        draw_grid(painter, rect, cam, &pal);
    }

    // Fluid zones behind dynamic bodies (or slightly translucent around them).
    for fz in &scene.fluids {
        let sel = selection == Some(Selection::Fluid(fz.id));
        draw_fluid_zone(painter, rect, fz, telemetry.sim_time, cam, &pal, sel);
    }

    if opts.show_trails {
        draw_trails(painter, rect, scene, telemetry, cam);
    }

    if opts.show_projectiles && telemetry.sim_time == 0.0 {
        draw_projectile_previews(painter, rect, scene, cam, &pal);
    }

    for b in &scene.bodies {
        if b.is_static && !matches!(b.shape, Shape::Pulley { .. }) {
            let sel = selection == Some(Selection::Body(b.id));
            draw_body(painter, rect, b, cam, &pal, sel);
        }
    }

    for b in &scene.bodies {
        if !b.is_static && !matches!(b.shape, Shape::Pulley { .. }) {
            let sel = selection == Some(Selection::Body(b.id));
            draw_body(painter, rect, b, cam, &pal, sel);
        }
    }

    for b in &scene.bodies {
        if matches!(b.shape, Shape::Pulley { .. }) {
            let sel = selection == Some(Selection::Body(b.id));
            draw_body(painter, rect, b, cam, &pal, sel);
        }
    }

    for c in &scene.cables {
        let sel = selection == Some(Selection::Cable(c.id));
        draw_cable(painter, rect, scene, c, telemetry, cam, &pal, sel);
    }
    for bc in &scene.belt_connectors {
        let sel = selection == Some(Selection::BeltConnector(bc.id));
        draw_belt_connector(painter, rect, scene, bc, cam, &pal, sel);
    }
    for belt in &scene.belts {
        let sel = selection == Some(Selection::Belt(belt.id));
        draw_belt(painter, rect, scene, belt, telemetry, cam, &pal, sel);
    }
    for r in &scene.rods {
        let sel = selection == Some(Selection::Rod(r.id));
        draw_rod(painter, rect, scene, r, cam, &pal, sel);
    }
    for s in &scene.springs {
        let sel = selection == Some(Selection::Spring(s.id));
        draw_spring(painter, rect, scene, s, telemetry, cam, &pal, sel);
    }
    for p in &scene.pins {
        let sel = selection == Some(Selection::Pin(p.id));
        draw_pin(painter, rect, scene, p, cam, &pal, sel);
    }

    draw_electrical_layer(painter, rect, scene, telemetry, cam, &pal, opts.theme.is_dark(), selection);

    for f in &scene.forces {
        let sel = selection == Some(Selection::Force(f.id));
        if let Some(b) = scene.body(f.body_id) {
            let start = b.local_to_world(f.local_point);
            let fv = f.world_vector_at(b, telemetry.sim_time);
            let mag = fv.length();
            if mag > 1e-4 {
                let len_w = arrow_world_len(mag, cam, opts);
                let end = start + (fv / mag) * len_w;
                let col = if sel {
                    pal.selection
                } else {
                    Color32::from_rgb(f.color[0], f.color[1], f.color[2])
                };
                let label = if f.frequency_hz > 1e-6 {
                    format!("{} = {:+.1} N ({:.2}Hz)", f.label, mag, f.frequency_hz)
                } else {
                    format!("{} = {:.1} N", f.label, mag)
                };
                draw_arrow(
                    painter,
                    cam.world_to_screen(start, rect),
                    cam.world_to_screen(end, rect),
                    col,
                    if sel { 3.5_f32 } else { 2.6_f32 },
                    Some(&label),
                    &pal,
                );
            }
        }
    }

    if opts.show_fbd || opts.decompose_gravity {
        draw_fbd_vectors(painter, rect, scene, telemetry, cam, opts, &pal);
    }

    if opts.show_vel_acc {
        draw_kinematic_vectors(painter, rect, scene, telemetry, cam, &pal);
    }
}

pub fn draw_selection_handles(
    painter: &Painter,
    rect: Rect,
    body: &Body,
    cam: &Camera,
    theme: StudioTheme,
) {
    let pal = palette(theme);
    let center_s = cam.world_to_screen(body.pos, rect);

    if !matches!(body.shape, Shape::Pulley { .. }) {
        let rot_w = body_rotation_handle_world(body, cam);
        let rot_s = cam.world_to_screen(rot_w, rect);
        let top_rim = body.local_to_world(Vec2::new(0.0, body.shape.bounding_radius() * 0.7));
        let top_s = cam.world_to_screen(top_rim, rect);
        draw_dashed_line(painter, top_s, rot_s, 4.0_f32, 3.0_f32, Stroke::new(1.4_f32, pal.selection));
        painter.circle(
            rot_s,
            5.5_f32,
            pal.bg,
            Stroke::new(2.0_f32, pal.selection),
        );
    }

    if let Shape::Polygon { vertices } = &body.shape {
        for &lv in vertices {
            let sv = cam.world_to_screen(body.local_to_world(lv), rect);
            painter.circle(
                sv,
                4.2_f32,
                pal.bg,
                Stroke::new(1.8_f32, Color32::from_rgb(56, 189, 248)),
            );
        }
    }

    if let Some(vel_w) = body_velocity_handle_world(body) {
        let vel_s = cam.world_to_screen(vel_w, rect);
        let vcol = Color32::from_rgb(14, 165, 233);
        let lbl = format!("v0 = {:.2} m/s", body.vel.length());
        draw_arrow(painter, center_s, vel_s, vcol, 2.2_f32, Some(&lbl), &pal);
        painter.circle(vel_s, 5.0_f32, pal.bg, Stroke::new(2.0_f32, vcol));
    }
}

pub fn draw_measurement_overlay(
    painter: &Painter,
    rect: Rect,
    a_world: Vec2,
    b_world: Vec2,
    cam: &Camera,
    theme: StudioTheme,
) {
    let pal = palette(theme);
    let sa = cam.world_to_screen(a_world, rect);
    let sb = cam.world_to_screen(b_world, rect);
    let corner = cam.world_to_screen(Vec2::new(b_world.x, a_world.y), rect);
    let col = Color32::from_rgb(56, 189, 248);
    let muted = Color32::from_rgba_unmultiplied(56, 189, 248, 125);

    draw_dashed_line(painter, sa, corner, 5.0_f32, 4.0_f32, Stroke::new(1.2_f32, muted));
    draw_dashed_line(painter, corner, sb, 5.0_f32, 4.0_f32, Stroke::new(1.2_f32, muted));
    painter.line_segment([sa, sb], Stroke::new(2.2_f32, col));
    painter.circle_filled(sa, 4.0_f32, col);
    painter.circle_filled(sb, 4.0_f32, col);

    let d = a_world.distance(b_world);
    let dx = b_world.x - a_world.x;
    let dy = b_world.y - a_world.y;
    let deg = dy.atan2(dx).to_degrees();
    let mid = Pos2::new((sa.x + sb.x) * 0.5, (sa.y + sb.y) * 0.5);
    let txt = format!("d = {d:.3} m  |  Δx = {dx:+.2} m, Δy = {dy:+.2} m  |  ∠ {deg:+.1}°");
    draw_badge(painter, mid + EguiVec2::new(0.0, -16.0), &txt, col, &pal);
}

pub fn draw_scale_bar(
    painter: &Painter,
    rect: Rect,
    cam: &Camera,
    cursor_world: Option<Vec2>,
    theme: StudioTheme,
) {
    let pal = palette(theme);
    let target_m = 80.0 / cam.ppm;
    let mag = 10.0_f64.powf(target_m.log10().floor());
    let bar_m = if target_m / mag < 1.5 {
        mag
    } else if target_m / mag < 3.5 {
        2.0 * mag
    } else if target_m / mag < 7.5 {
        5.0 * mag
    } else {
        10.0 * mag
    };
    let bar_px = (bar_m * cam.ppm) as f32;

    let right = rect.right() - 14.0;
    let bottom = rect.bottom() - 22.0;
    let left = right - bar_px;
    let bg = Rect::from_min_max(
        Pos2::new(left - 10.0, bottom - 22.0),
        Pos2::new(right + 8.0, bottom + 14.0),
    );
    painter.rect_filled(bg, 6.0_f32, pal.label_bg);
    painter.line_segment(
        [Pos2::new(left, bottom), Pos2::new(right, bottom)],
        Stroke::new(2.0_f32, pal.ink),
    );
    painter.line_segment(
        [Pos2::new(left, bottom - 4.0), Pos2::new(left, bottom + 4.0)],
        Stroke::new(1.8_f32, pal.ink),
    );
    painter.line_segment(
        [Pos2::new(right, bottom - 4.0), Pos2::new(right, bottom + 4.0)],
        Stroke::new(1.8_f32, pal.ink),
    );

    let unit_lbl = if bar_m >= 1.0 {
        format!("{bar_m:.0} m")
    } else {
        format!("{bar_m:.2} m")
    };
    let info = if let Some(cw) = cursor_world {
        format!("{unit_lbl}  ·  ({:+.2}, {:+.2}) m", cw.x, cw.y)
    } else {
        unit_lbl
    };
    painter.text(
        Pos2::new((left + right) * 0.5, bottom - 6.0),
        Align2::CENTER_BOTTOM,
        info,
        FontId::monospace(10.0),
        pal.ink_muted,
    );
}

fn draw_fluid_zone(
    painter: &Painter,
    rect: Rect,
    fz: &FluidZone,
    sim_time: f64,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let (fmin, fmax) = fz.bounds();
    let tl = cam.world_to_screen(Vec2::new(fmin.x, fmax.y), rect);
    let br = cam.world_to_screen(Vec2::new(fmax.x, fmin.y), rect);
    let r = Rect::from_min_max(tl, br);
    let fill = Color32::from_rgba_unmultiplied(fz.color[0], fz.color[1], fz.color[2], 58);
    let border_col = if selected {
        pal.selection
    } else {
        Color32::from_rgba_unmultiplied(fz.color[0], fz.color[1], fz.color[2], 185)
    };
    painter.rect(
        r,
        3.0_f32,
        fill,
        Stroke::new(if selected { 2.6_f32 } else { 1.5_f32 }, border_col),
        egui::StrokeKind::Inside,
    );

    // Subtle animated surface wave along top edge.
    let steps = ((r.width() / 10.0) as usize).clamp(8, 64);
    let mut wave = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let x = r.left() + r.width() * t;
        let phase = (t as f64 * 12.0 + sim_time * 3.2).sin() as f32;
        wave.push(Pos2::new(x, r.top() + phase * 2.0));
    }
    painter.add(egui::Shape::line(
        wave,
        Stroke::new(
            2.0_f32,
            Color32::from_rgb(
                fz.color[0].saturating_add(30),
                fz.color[1].saturating_add(30),
                fz.color[2].saturating_add(20),
            ),
        ),
    ));

    let lbl = format!("{} (ρ={:.1})", fz.label, fz.density);
    draw_badge(
        painter,
        Pos2::new(r.left() + 58.0, r.top() + 14.0),
        &lbl,
        Color32::from_rgb(fz.color[0], fz.color[1], fz.color[2]),
        pal,
    );
}

fn draw_projectile_previews(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    cam: &Camera,
    pal: &Palette,
) {
    let g = scene.settings.gravity;
    if g <= 1e-4 {
        return;
    }
    // Estimate floor top y from static wide boxes (default 0.0).
    let mut floor_y = 0.0_f64;
    for b in &scene.bodies {
        if b.is_static {
            if let Shape::Box { width, height } = b.shape {
                if width >= 10.0 && height <= 2.0 {
                    floor_y = floor_y.max(b.pos.y + height * 0.5);
                }
            }
        }
    }

    for b in &scene.bodies {
        if b.is_static || b.vel.length() < 0.35 {
            continue;
        }
        let r_bot = b.shape.bottom_offset();
        let (pts, apex, impact) = compute_projectile_preview(
            b.pos,
            b.vel,
            g,
            scene.settings.air_drag,
            floor_y + r_bot,
        );
        if pts.len() < 3 {
            continue;
        }
        let col = Color32::from_rgba_unmultiplied(b.color[0], b.color[1], b.color[2], 195);
        for pair in pts.windows(2).step_by(2) {
            painter.line_segment(
                [
                    cam.world_to_screen(pair[0], rect),
                    cam.world_to_screen(pair[1], rect),
                ],
                Stroke::new(1.8_f32, col),
            );
        }
        if apex.y > b.pos.y + 0.15 {
            let sa = cam.world_to_screen(apex, rect);
            painter.circle_filled(sa, 3.2_f32, col);
            draw_badge(
                painter,
                sa + EguiVec2::new(0.0, -12.0),
                &format!("h={:.2}m", apex.y - floor_y),
                col,
                pal,
            );
        }
        if let Some(hit) = impact {
            let sh = cam.world_to_screen(hit, rect);
            painter.circle_stroke(sh, 4.5_f32, Stroke::new(1.6_f32, col));
            let range = (hit.x - b.pos.x).abs();
            if range > 0.3 {
                draw_badge(
                    painter,
                    sh + EguiVec2::new(0.0, 14.0),
                    &format!("R={range:.2}m"),
                    col,
                    pal,
                );
            }
        }
    }
}

fn draw_grid(painter: &Painter, rect: Rect, cam: &Camera, pal: &Palette) {
    let tl = cam.screen_to_world(rect.left_top(), rect);
    let br = cam.screen_to_world(rect.right_bottom(), rect);
    let min_x = tl.x.min(br.x);
    let max_x = tl.x.max(br.x);
    let min_y = tl.y.min(br.y);
    let max_y = tl.y.max(br.y);

    let target_m = 70.0 / cam.ppm;
    let mag = 10.0_f64.powf(target_m.log10().floor());
    let major = if target_m / mag < 1.5 {
        mag
    } else if target_m / mag < 3.5 {
        2.0 * mag
    } else if target_m / mag < 7.5 {
        5.0 * mag
    } else {
        10.0 * mag
    };
    let minor = major * 0.5;

    let mut x = (min_x / minor).floor() * minor;
    while x <= max_x {
        let sx = cam.world_to_screen(Vec2::new(x, 0.0), rect).x;
        let is_major = ((x / major).round() * major - x).abs() < minor * 0.1;
        let col = if is_major { pal.grid_major } else { pal.grid_minor };
        painter.line_segment(
            [Pos2::new(sx, rect.top()), Pos2::new(sx, rect.bottom())],
            Stroke::new(1.0_f32, col),
        );
        x += minor;
    }

    let mut y = (min_y / minor).floor() * minor;
    while y <= max_y {
        let sy = cam.world_to_screen(Vec2::new(0.0, y), rect).y;
        let is_major = ((y / major).round() * major - y).abs() < minor * 0.1;
        let col = if is_major { pal.grid_major } else { pal.grid_minor };
        painter.line_segment(
            [Pos2::new(rect.left(), sy), Pos2::new(rect.right(), sy)],
            Stroke::new(1.0_f32, col),
        );
        y += minor;
    }

    let origin = cam.world_to_screen(Vec2::ZERO, rect);
    if origin.y >= rect.top() && origin.y <= rect.bottom() {
        painter.line_segment(
            [Pos2::new(rect.left(), origin.y), Pos2::new(rect.right(), origin.y)],
            Stroke::new(1.5_f32, pal.axis),
        );
    }
    if origin.x >= rect.left() && origin.x <= rect.right() {
        painter.line_segment(
            [Pos2::new(origin.x, rect.top()), Pos2::new(origin.x, rect.bottom())],
            Stroke::new(1.5_f32, pal.axis),
        );
    }

    let font = FontId::monospace(10.0);
    let mut tx = (min_x / major).ceil() * major;
    while tx <= max_x {
        let sx = cam.world_to_screen(Vec2::new(tx, 0.0), rect).x;
        if sx > rect.left() + 28.0 && sx < rect.right() - 180.0 {
            let txt = if major >= 1.0 {
                format!("{tx:.0}m")
            } else {
                format!("{tx:.1}m")
            };
            painter.text(
                Pos2::new(sx, rect.bottom() - 4.0),
                Align2::CENTER_BOTTOM,
                txt,
                font.clone(),
                pal.ink_muted,
            );
        }
        tx += major;
    }

    let mut ty = (min_y / major).ceil() * major;
    while ty <= max_y {
        let sy = cam.world_to_screen(Vec2::new(0.0, ty), rect).y;
        if sy > rect.top() + 42.0 && sy < rect.bottom() - 20.0 {
            let txt = if major >= 1.0 {
                format!("{ty:.0}m")
            } else {
                format!("{ty:.1}m")
            };
            painter.text(
                Pos2::new(rect.left() + 6.0, sy),
                Align2::LEFT_CENTER,
                txt,
                font.clone(),
                pal.ink_muted,
            );
        }
        ty += major;
    }
}

fn draw_trails(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    telemetry: &SimTelemetry,
    cam: &Camera,
) {
    for b in &scene.bodies {
        if let Some(trail) = telemetry.trails.get(&b.id) {
            if trail.len() < 2 {
                continue;
            }
            let n = trail.len();
            for i in 1..n {
                let alpha = ((i as f32 / n as f32) * 165.0) as u8;
                let col = Color32::from_rgba_unmultiplied(b.color[0], b.color[1], b.color[2], alpha);
                painter.line_segment(
                    [
                        cam.world_to_screen(trail[i - 1], rect),
                        cam.world_to_screen(trail[i], rect),
                    ],
                    Stroke::new(2.0_f32, col),
                );
            }
        }
    }
}

fn draw_body(
    painter: &Painter,
    rect: Rect,
    body: &Body,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let base_col = Color32::from_rgb(body.color[0], body.color[1], body.color[2]);
    let fill = if body.is_static {
        Color32::from_rgba_unmultiplied(body.color[0], body.color[1], body.color[2], 70)
    } else {
        Color32::from_rgba_unmultiplied(body.color[0], body.color[1], body.color[2], 205)
    };
    let border = Stroke::new(
        if selected { 3.0_f32 } else { 1.8_f32 },
        if selected { pal.selection } else { pal.ink },
    );

    match &body.shape {
        Shape::Box { width, height } => {
            if let Some(wverts) = body.world_polygon() {
                let sverts: Vec<Pos2> = wverts.iter().map(|&v| cam.world_to_screen(v, rect)).collect();
                painter.add(egui::Shape::convex_polygon(sverts, fill, border));

                if body.is_static {
                    draw_box_hatching(painter, rect, body, *width, *height, cam, pal.hatch);
                } else {
                    let center = cam.world_to_screen(body.pos, rect);
                    let px_w = (width * cam.ppm) as f32;
                    let px_h = (height * cam.ppm) as f32;
                    if px_w > 26.0 && px_h > 20.0 {
                        let txt = if px_h > 36.0 {
                            format!("{}\n{:.1} kg", body.label, body.mass)
                        } else {
                            body.label.clone()
                        };
                        painter.text(
                            center,
                            Align2::CENTER_CENTER,
                            txt,
                            FontId::proportional(11.5),
                            Color32::WHITE,
                        );
                    }
                }
            }
        }
        Shape::Ramp { base, height, flip } => {
            let (base, height, flip) = (*base, *height, *flip);
            if let Some(wverts) = body.world_polygon() {
                let sverts: Vec<Pos2> = wverts.iter().map(|&v| cam.world_to_screen(v, rect)).collect();
                painter.add(egui::Shape::convex_polygon(sverts, fill, border));

                if body.is_static {
                    draw_poly_hatching(painter, rect, body, base.min(height), cam, pal.hatch);
                }

                let alpha = height.atan2(base);
                let corner_local = if !flip {
                    Vec2::new(2.0 * base / 3.0, -height / 3.0)
                } else {
                    Vec2::new(-2.0 * base / 3.0, -height / 3.0)
                };
                let arc_r = (base.min(height) * 0.28).clamp(0.35, 1.1);
                let steps = 14;
                let mut arc_pts = Vec::with_capacity(steps + 1);
                for i in 0..=steps {
                    let frac = i as f64 / steps as f64;
                    let local_ang = if !flip {
                        std::f64::consts::PI - alpha * frac
                    } else {
                        alpha * frac
                    };
                    let wp = body.local_to_world(corner_local + Vec2::from_angle(local_ang) * arc_r);
                    arc_pts.push(cam.world_to_screen(wp, rect));
                }
                painter.add(egui::Shape::line(arc_pts, Stroke::new(1.5_f32, pal.ink)));

                let label_ang = if !flip {
                    std::f64::consts::PI - alpha * 0.5
                } else {
                    alpha * 0.5
                };
                let label_w =
                    body.local_to_world(corner_local + Vec2::from_angle(label_ang) * (arc_r + 0.48));
                painter.text(
                    cam.world_to_screen(label_w, rect),
                    Align2::CENTER_CENTER,
                    format!("{:.0}°", alpha.to_degrees()),
                    FontId::proportional(11.5),
                    pal.ink,
                );
            }
        }
        Shape::Polygon { vertices } => {
            for part in body.world_convex_parts() {
                let pverts: Vec<Pos2> = part
                    .vertices
                    .iter()
                    .map(|&v| cam.world_to_screen(v, rect))
                    .collect();
                painter.add(egui::Shape::convex_polygon(pverts, fill, Stroke::NONE));
            }
            if let Some(wverts) = body.world_polygon() {
                let sverts: Vec<Pos2> = wverts.iter().map(|&v| cam.world_to_screen(v, rect)).collect();
                painter.add(egui::Shape::closed_line(sverts, border));
            }
            if body.is_static {
                draw_poly_hatching(
                    painter,
                    rect,
                    body,
                    body.shape.bounding_radius(),
                    cam,
                    pal.hatch,
                );
            } else {
                let r_px = (body.shape.bounding_radius() * cam.ppm) as f32;
                if r_px > 24.0 && !vertices.is_empty() {
                    let txt = if r_px > 42.0 {
                        format!("{}\n{:.1} kg", body.label, body.mass)
                    } else {
                        body.label.clone()
                    };
                    let center = cam.world_to_screen(body.pos, rect);
                    if body.contains_world_point(body.pos) {
                        painter.text(
                            center,
                            Align2::CENTER_CENTER,
                            txt,
                            FontId::proportional(11.0),
                            Color32::WHITE,
                        );
                    } else {
                        draw_badge(painter, center, &txt, pal.ink, pal);
                    }
                }
            }
        }
        Shape::Circle { radius } => {
            let radius = *radius;
            let center = cam.world_to_screen(body.pos, rect);
            let r_px = (radius * cam.ppm) as f32;
            painter.circle(center, r_px, fill, border);
            let rim = cam.world_to_screen(
                body.local_to_world(Vec2::new(radius * 0.85, 0.0)),
                rect,
            );
            painter.line_segment(
                [center, rim],
                Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 185)),
            );
            if r_px > 16.0 {
                painter.text(
                    center,
                    Align2::CENTER_CENTER,
                    &body.label,
                    FontId::proportional(11.0),
                    Color32::WHITE,
                );
            }
        }
        Shape::Pulley { radius } => {
            let radius = *radius;
            let center = cam.world_to_screen(body.pos, rect);
            let r_px = (radius * cam.ppm) as f32;
            let is_driven = !body.is_static && !body.lock_rotation;
            let rim_fill = if body.is_static {
                Color32::from_rgba_unmultiplied(base_col.r(), base_col.g(), base_col.b(), 155)
            } else if is_driven {
                Color32::from_rgba_unmultiplied(56, 130, 175, 185)
            } else {
                Color32::from_rgba_unmultiplied(212, 148, 48, 195)
            };
            let spin = if is_driven {
                body.angle
            } else {
                body.pulley_spin
            };
            painter.circle(center, r_px, rim_fill, border);
            painter.circle_stroke(
                center,
                (r_px * 0.78).max(2.0),
                Stroke::new(1.1_f32, pal.ink_muted),
            );
            for k in 0..4 {
                let a = spin + (k as f64) * std::f64::consts::FRAC_PI_2;
                let p = cam.world_to_screen(body.pos + Vec2::from_angle(a) * (radius * 0.75), rect);
                painter.line_segment([center, p], Stroke::new(1.4_f32, pal.ink));
            }
            painter.circle(
                center,
                (r_px * 0.22).clamp(3.0, 7.0),
                pal.bg,
                Stroke::new(1.8_f32, pal.ink),
            );
            if body.is_static || is_driven {
                painter.circle_filled(center, 2.2_f32, pal.ink);
            }
        }
        Shape::Cogwheel {
            radius,
            teeth,
            tooth_depth,
        } => {
            let (r_root, ..) = cogwheel_params(*radius, *teeth, *tooth_depth);
            for part in body.world_convex_parts() {
                let pverts: Vec<Pos2> = part
                    .vertices
                    .iter()
                    .map(|&v| cam.world_to_screen(v, rect))
                    .collect();
                painter.add(egui::Shape::convex_polygon(pverts, fill, Stroke::NONE));
            }
            if let Some(wverts) = body.world_polygon() {
                let sverts: Vec<Pos2> =
                    wverts.iter().map(|&v| cam.world_to_screen(v, rect)).collect();
                painter.add(egui::Shape::closed_line(sverts, border));
            }
            if body.is_static {
                draw_poly_hatching(
                    painter,
                    rect,
                    body,
                    body.shape.bounding_radius(),
                    cam,
                    pal.hatch,
                );
            }
            let center = cam.world_to_screen(body.pos, rect);
            let r_root_px = (r_root * cam.ppm) as f32;
            let rim_stroke = Stroke::new(
                1.3_f32,
                Color32::from_rgba_unmultiplied(255, 255, 255, 130),
            );
            if r_root_px > 12.0 {
                let web_r = r_root * 0.72;
                painter.circle_stroke(center, (web_r * cam.ppm) as f32, rim_stroke);
                let hub_r = (r_root * 0.26).max(0.08);
                for k in 0..4 {
                    let a = (k as f64) * std::f64::consts::FRAC_PI_2;
                    let p0 = cam.world_to_screen(
                        body.local_to_world(Vec2::from_angle(a) * hub_r),
                        rect,
                    );
                    let p1 = cam.world_to_screen(
                        body.local_to_world(Vec2::from_angle(a) * web_r),
                        rect,
                    );
                    let spoke_col = if k == 0 {
                        Color32::from_rgba_unmultiplied(255, 255, 255, 225)
                    } else {
                        Color32::from_rgba_unmultiplied(255, 255, 255, 115)
                    };
                    painter.line_segment(
                        [p0, p1],
                        Stroke::new(if k == 0 { 2.2_f32 } else { 1.4_f32 }, spoke_col),
                    );
                }
            }
            // Center axle bore.
            let bore_px = (r_root_px * 0.22).clamp(3.0, 10.0);
            painter.circle(center, bore_px, pal.bg, Stroke::new(1.7_f32, border.color));
            if selected {
                // Show pitch circle where meshing gears meet.
                painter.circle_stroke(
                    center,
                    (*radius * cam.ppm) as f32,
                    Stroke::new(
                        1.1_f32,
                        Color32::from_rgba_unmultiplied(
                            pal.selection.r(),
                            pal.selection.g(),
                            pal.selection.b(),
                            150,
                        ),
                    ),
                );
            }
            if !body.is_static && r_root_px > 34.0 {
                let lbl_pos = Pos2::new(center.x, center.y + bore_px + 10.0);
                painter.text(
                    lbl_pos,
                    Align2::CENTER_CENTER,
                    format!("{} ({}T)", body.label, teeth),
                    FontId::proportional(10.5),
                    Color32::WHITE,
                );
            }
        }
        Shape::Wheel { radius, grip } => {
            let radius = *radius;
            let grip = *grip;
            let center = cam.world_to_screen(body.pos, rect);
            let r_px = (radius * cam.ppm) as f32;

            // Tire wall tint + accent ring reflect traction/grip at a glance.
            let (tire_col, grip_accent) = if grip < 0.25 {
                (Color32::from_rgb(71, 95, 122), Color32::from_rgb(56, 189, 248))
            } else if grip < 0.75 {
                (Color32::from_rgb(52, 63, 78), Color32::from_rgb(96, 165, 250))
            } else if grip < 1.35 {
                (Color32::from_rgb(38, 44, 54), Color32::from_rgb(245, 158, 11))
            } else {
                (Color32::from_rgb(28, 33, 41), Color32::from_rgb(34, 197, 94))
            };
            let tire_fill = if selected {
                Color32::from_rgba_unmultiplied(tire_col.r(), tire_col.g(), tire_col.b(), 245)
            } else {
                Color32::from_rgba_unmultiplied(tire_col.r(), tire_col.g(), tire_col.b(), 230)
            };

            // Outer rubber tire + optional tread lugs for medium/high grip.
            painter.circle(center, r_px, tire_fill, border);
            if r_px > 10.0 && grip >= 0.30 {
                let lug_count = if grip >= 1.35 { 16 } else { 12 };
                let lug_len = if grip >= 1.35 { 0.16 } else { 0.09 };
                let lug_w = if grip >= 1.35 { 2.4_f32 } else { 1.4_f32 };
                let lug_col = Color32::from_rgba_unmultiplied(
                    grip_accent.r(),
                    grip_accent.g(),
                    grip_accent.b(),
                    if grip >= 1.35 { 215 } else { 130 },
                );
                for k in 0..lug_count {
                    let a = (k as f64) * std::f64::consts::TAU / (lug_count as f64);
                    let p0 = cam.world_to_screen(
                        body.local_to_world(Vec2::from_angle(a) * (radius * (1.0 - lug_len))),
                        rect,
                    );
                    let p1 = cam.world_to_screen(
                        body.local_to_world(Vec2::from_angle(a) * radius),
                        rect,
                    );
                    painter.line_segment([p0, p1], Stroke::new(lug_w, lug_col));
                }
            }

            // Inner metallic alloy rim + grip-colored sidewall stripe.
            let rim_r = (r_px * 0.62).max(2.0);
            let rim_fill = Color32::from_rgb(203, 213, 225);
            painter.circle(center, rim_r, rim_fill, Stroke::new(2.0_f32, grip_accent));

            // 5 rotating spokes (spoke 0 highlighted so rolling vs wheel-spin slip is obvious).
            if rim_r > 7.0 {
                let spoke_r = radius * 0.58;
                for k in 0..5 {
                    let a = (k as f64) * std::f64::consts::TAU / 5.0;
                    let p = cam.world_to_screen(
                        body.local_to_world(Vec2::from_angle(a) * spoke_r),
                        rect,
                    );
                    let (sw, sc) = if k == 0 {
                        (2.2_f32, grip_accent)
                    } else {
                        (1.4_f32, Color32::from_rgb(51, 65, 85))
                    };
                    painter.line_segment([center, p], Stroke::new(sw, sc));
                }
            }
            // Center axle hub cap.
            painter.circle(
                center,
                (r_px * 0.19).clamp(2.5, 8.0),
                Color32::from_rgb(30, 41, 59),
                Stroke::new(1.5_f32, grip_accent),
            );
        }
    }
}

fn draw_box_hatching(
    painter: &Painter,
    rect: Rect,
    body: &Body,
    width: f64,
    height: f64,
    cam: &Camera,
    col: Color32,
) {
    let hw = width * 0.5;
    let hh = height * 0.5;
    let step = (14.0 / cam.ppm).clamp(0.18, 0.8);
    let stroke = Stroke::new(
        1.0_f32,
        Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 110),
    );
    let mut c = -hw - hh + step;
    while c < hw + hh {
        let x0 = (-hw).max(-hh + c);
        let x1 = hw.min(hh + c);
        if x1 > x0 + 1e-4 {
            let p0 = body.local_to_world(Vec2::new(x0, x0 - c));
            let p1 = body.local_to_world(Vec2::new(x1, x1 - c));
            painter.line_segment(
                [cam.world_to_screen(p0, rect), cam.world_to_screen(p1, rect)],
                stroke,
            );
        }
        c += step;
    }
}

fn draw_poly_hatching(
    painter: &Painter,
    rect: Rect,
    body: &Body,
    min_dim: f64,
    cam: &Camera,
    col: Color32,
) {
    let Some(lverts) = body.shape.local_polygon() else {
        return;
    };
    let n = lverts.len();
    if n < 3 {
        return;
    }
    let step = (16.0 / cam.ppm).clamp(0.22, 0.9);
    let stroke = Stroke::new(
        1.0_f32,
        Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 95),
    );
    let min_c = lverts.iter().map(|v| v.x - v.y).fold(f64::INFINITY, f64::min);
    let max_c = lverts.iter().map(|v| v.x - v.y).fold(f64::NEG_INFINITY, f64::max);
    let mut c = min_c + step;
    while c < max_c {
        let mut hits = Vec::with_capacity(6);
        for i in 0..n {
            let a = lverts[i];
            let b = lverts[(i + 1) % n];
            let da = a.x - a.y - c;
            let db = b.x - b.y - c;
            // Half-open rule avoids double-counting exact vertices!
            if (da <= 0.0 && db > 0.0) || (db <= 0.0 && da > 0.0) {
                let denom = da - db;
                if denom.abs() > 1e-12 {
                    let t = (da / denom).clamp(0.0, 1.0);
                    hits.push(a + (b - a) * t);
                }
            }
        }
        hits.sort_by(|p, q| {
            (p.x + p.y)
                .partial_cmp(&(q.x + q.y))
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        for pair in hits.as_chunks::<2>().0 {
            if pair[0].distance(pair[1]) > 0.02 * min_dim.min(1.0) {
                painter.line_segment(
                    [
                        cam.world_to_screen(body.local_to_world(pair[0]), rect),
                        cam.world_to_screen(body.local_to_world(pair[1]), rect),
                    ],
                    stroke,
                );
            }
        }
        c += step;
    }
}

pub fn draw_spring_coil(
    painter: &Painter,
    a: Pos2,
    b: Pos2,
    col: Color32,
    width: f32,
    coils: usize,
    amplitude_px: f32,
) {
    let diff = b - a;
    let len = diff.length();
    if len < 4.0 {
        painter.line_segment([a, b], Stroke::new(width, col));
        return;
    }
    let dir = diff / len;
    let perp = EguiVec2::new(-dir.y, dir.x);
    let lead = (len * 0.14).clamp(6.0, 22.0);
    let coil_len = (len - 2.0 * lead).max(4.0);

    let mut pts = Vec::with_capacity(coils * 2 + 4);
    pts.push(a);
    let p_start = a + dir * lead;
    pts.push(p_start);
    let segments = coils * 2;
    for i in 1..segments {
        let t = i as f32 / segments as f32;
        let side = if i % 2 == 1 { 1.0 } else { -1.0 };
        pts.push(p_start + dir * (coil_len * t) + perp * (side * amplitude_px));
    }
    pts.push(b - dir * lead);
    pts.push(b);

    painter.add(egui::Shape::line(pts, Stroke::new(width, col)));
    painter.circle_filled(a, 3.2_f32, col);
    painter.circle_filled(b, 3.2_f32, col);
}

fn draw_spring(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    s: &Spring,
    telemetry: &SimTelemetry,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let (Some(pa), Some(pb)) = (scene.anchor_world(s.a), scene.anchor_world(s.b)) else {
        return;
    };
    let sa = cam.world_to_screen(pa, rect);
    let sb = cam.world_to_screen(pb, rect);
    let col = if selected {
        pal.selection
    } else {
        Color32::from_rgb(s.color[0], s.color[1], s.color[2])
    };
    let amp = if s.tension_only { 5.5_f32 } else { 8.5_f32 };
    draw_spring_coil(
        painter,
        sa,
        sb,
        col,
        if selected { 2.8_f32 } else { 2.0_f32 },
        8,
        amp,
    );

    if let Some(st) = telemetry.springs.get(&s.id) {
        let mid = Pos2::new((sa.x + sb.x) * 0.5, (sa.y + sb.y) * 0.5);
        let dir = sb - sa;
        let perp = if dir.length() > 1.0 {
            EguiVec2::new(-dir.y, dir.x) / dir.length()
        } else {
            EguiVec2::new(0.0, -1.0)
        };
        let txt = format!("{} ({:.1} N)", s.label, st.force_mag);
        draw_badge(painter, mid + perp * 16.0, &txt, col, pal);
    }
}

fn draw_cable(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    c: &Cable,
    telemetry: &SimTelemetry,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let (pts, is_taut, tension) = if let Some(ct) = telemetry.cables.get(&c.id) {
        (ct.path_points.clone(), ct.is_taut, ct.tension)
    } else if let Some(geom) = compute_cable_geometry(scene, c) {
        (geom.path_points, geom.length >= c.length - 1e-4, 0.0)
    } else {
        return;
    };
    if pts.len() < 2 {
        return;
    }

    let col = if selected {
        pal.selection
    } else if pal.bg.r() < 40 {
        Color32::from_rgb(180, 196, 216)
    } else {
        Color32::from_rgb(c.color[0], c.color[1], c.color[2])
    };
    let width = if selected {
        3.0_f32
    } else if is_taut {
        2.2_f32
    } else {
        1.6_f32
    };

    if !is_taut && pts.len() == 2 {
        let p0 = pts[0];
        let p1 = pts[1];
        let d = p0.distance(p1);
        let sag = ((c.length - d).max(0.0) * 0.6).min(1.5);
        let mid = (p0 + p1) * 0.5 - Vec2::new(0.0, sag);
        let mut spts = Vec::with_capacity(13);
        for i in 0..=12 {
            let t = i as f64 / 12.0;
            let omt = 1.0 - t;
            let p = p0 * (omt * omt) + mid * (2.0 * omt * t) + p1 * (t * t);
            spts.push(cam.world_to_screen(p, rect));
        }
        painter.add(egui::Shape::line(spts, Stroke::new(width, col)));
    } else {
        let spts: Vec<Pos2> = pts.iter().map(|&p| cam.world_to_screen(p, rect)).collect();
        painter.add(egui::Shape::line(spts, Stroke::new(width, col)));
    }

    painter.circle_filled(cam.world_to_screen(pts[0], rect), 3.0_f32, col);
    painter.circle_filled(cam.world_to_screen(*pts.last().unwrap(), rect), 3.0_f32, col);

    if tension > 0.05 {
        let a = cam.world_to_screen(pts[0], rect);
        let b = cam.world_to_screen(pts[1], rect);
        let mid = Pos2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
        let txt = format!("{} = {:.1} N", c.label, tension);
        draw_badge(
            painter,
            mid + EguiVec2::new(14.0, -10.0),
            &txt,
            Color32::from_rgb(168, 85, 247),
            pal,
        );
    }
}

fn draw_rod(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    r: &Rod,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let (Some(pa), Some(pb)) = (scene.anchor_world(r.a), scene.anchor_world(r.b)) else {
        return;
    };
    let sa = cam.world_to_screen(pa, rect);
    let sb = cam.world_to_screen(pb, rect);
    let col = if selected {
        pal.selection
    } else {
        Color32::from_rgb(r.color[0], r.color[1], r.color[2])
    };
    painter.line_segment(
        [sa, sb],
        Stroke::new(if selected { 5.0_f32 } else { 4.0_f32 }, pal.ink),
    );
    painter.line_segment(
        [sa, sb],
        Stroke::new(if selected { 2.6_f32 } else { 2.0_f32 }, col),
    );
    painter.circle(sa, 4.0_f32, pal.bg, Stroke::new(1.6_f32, pal.ink));
    painter.circle(sb, 4.0_f32, pal.bg, Stroke::new(1.6_f32, pal.ink));
}

fn draw_pin(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    p: &PinJoint,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let Some(pos) = scene.anchor_world(p.a).or_else(|| scene.anchor_world(p.b)) else {
        return;
    };
    let s = cam.world_to_screen(pos, rect);
    let col = if selected {
        pal.selection
    } else if p.motor_enabled {
        Color32::from_rgb(245, 158, 11)
    } else {
        Color32::from_rgb(20, 184, 166)
    };
    painter.circle(s, 6.0_f32, pal.bg, Stroke::new(2.2_f32, col));
    painter.circle_filled(s, 2.5_f32, col);
    if p.motor_enabled {
        painter.circle_stroke(s, 10.5_f32, Stroke::new(1.5_f32, col));
    }
}

fn draw_fbd_vectors(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    telemetry: &SimTelemetry,
    cam: &Camera,
    opts: &ViewOptions,
    pal: &Palette,
) {
    for b in &scene.bodies {
        if b.is_static {
            continue;
        }
        let Some(bt) = telemetry.bodies.get(&b.id) else {
            continue;
        };
        let origin = b.pos;
        if opts.show_fbd {
            let vectors: [(&str, Vec2, Color32); 7] = [
                ("G", bt.gravity, Color32::from_rgb(239, 68, 68)),
                ("N", bt.normal, Color32::from_rgb(34, 197, 94)),
                ("Ff", bt.friction, Color32::from_rgb(245, 158, 11)),
                ("T", bt.tension, Color32::from_rgb(168, 85, 247)),
                ("Fe", bt.elastic, Color32::from_rgb(217, 70, 239)),
                ("FA", bt.buoyancy, Color32::from_rgb(56, 189, 248)),
                ("R", bt.reaction, Color32::from_rgb(20, 184, 166)),
            ];

            for (sym, vec, col) in vectors {
                let mag = vec.length();
                if mag < 0.08 {
                    continue;
                }
                let len_w = arrow_world_len(mag, cam, opts);
                let end = origin + (vec / mag) * len_w;
                let lbl = opts.show_fbd_labels.then(|| format!("{sym}={mag:.1}N"));
                draw_arrow(
                    painter,
                    cam.world_to_screen(origin, rect),
                    cam.world_to_screen(end, rect),
                    col,
                    2.2_f32,
                    lbl.as_deref(),
                    pal,
                );
            }
        }

        // Exact proportional weight decomposition G = Gn + Gt on slopes, pendulums, or tilted bodies.
        if opts.decompose_gravity {
            if let Some(wd) = body_weight_decomposition(scene, b, telemetry) {
                let g_mag = wd.total.length();
                let g_len = arrow_world_len(g_mag, cam, opts);
                let s0 = cam.world_to_screen(origin, rect);
                let s_g = cam.world_to_screen(origin + (wd.total / g_mag) * g_len, rect);
                let s_gn = cam.world_to_screen(origin + (wd.normal / g_mag) * g_len, rect);
                let s_gt = cam.world_to_screen(origin + (wd.tangential / g_mag) * g_len, rect);

                if !opts.show_fbd {
                    let lbl = opts.show_fbd_labels.then(|| format!("G={g_mag:.1}N"));
                    draw_arrow(
                        painter,
                        s0,
                        s_g,
                        Color32::from_rgb(239, 68, 68),
                        2.2_f32,
                        lbl.as_deref(),
                        pal,
                    );
                }

                let (col_gn, col_gt) = if opts.theme.is_dark() {
                    (Color32::from_rgb(244, 114, 182), Color32::from_rgb(251, 146, 60))
                } else {
                    (Color32::from_rgb(219, 39, 119), Color32::from_rgb(234, 88, 12))
                };

                draw_dashed_line(
                    painter,
                    s_gn,
                    s_g,
                    4.0_f32,
                    3.0_f32,
                    Stroke::new(1.3_f32, col_gn.gamma_multiply(0.75)),
                );
                draw_dashed_line(
                    painter,
                    s_gt,
                    s_g,
                    4.0_f32,
                    3.0_f32,
                    Stroke::new(1.3_f32, col_gt.gamma_multiply(0.75)),
                );

                // Angle arc α between G and Gn.
                let arc_r = (g_len * cam.ppm * 0.42).clamp(11.0, 22.0) as f32;
                let a0 = wd.total.angle();
                let da = (wd.normal.angle() - a0 + std::f64::consts::PI)
                    .rem_euclid(std::f64::consts::TAU)
                    - std::f64::consts::PI;
                if da.abs() > 0.04 {
                    let mut arc_pts = Vec::with_capacity(9);
                    for i in 0..=8 {
                        let a = a0 + da * (i as f64 / 8.0);
                        arc_pts.push(Pos2::new(
                            s0.x + arc_r * a.cos() as f32,
                            s0.y - arc_r * a.sin() as f32,
                        ));
                    }
                    painter.add(egui::Shape::line(
                        arc_pts,
                        Stroke::new(1.3_f32, col_gn.gamma_multiply(0.9)),
                    ));
                    if opts.show_fbd_labels {
                        let amid = a0 + 0.5 * da;
                        let lbl_r = arc_r + 11.0;
                        let apos = Pos2::new(
                            s0.x + lbl_r * amid.cos() as f32,
                            s0.y - lbl_r * amid.sin() as f32,
                        );
                        painter.text(
                            apos,
                            Align2::CENTER_CENTER,
                            format!("{:.0}°", wd.alpha_rad.to_degrees()),
                            FontId::monospace(10.0),
                            col_gn,
                        );
                    }
                }

                for (sym, comp, s_tip, col) in [
                    ("Gn", wd.normal, s_gn, col_gn),
                    ("Gt", wd.tangential, s_gt, col_gt),
                ] {
                    let cmag = comp.length();
                    if cmag > 0.08 && s0.distance(s_tip) > 4.0 {
                        let lbl = opts.show_fbd_labels.then(|| format!("{sym}={cmag:.1}N"));
                        draw_arrow(painter, s0, s_tip, col, 2.0_f32, lbl.as_deref(), pal);
                    }
                }
            }
        }
    }
}

fn draw_kinematic_vectors(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    telemetry: &SimTelemetry,
    cam: &Camera,
    pal: &Palette,
) {
    for b in &scene.bodies {
        if b.is_static {
            continue;
        }
        let origin = b.pos;
        let speed = b.vel.length();
        if speed > 0.05 {
            let len_w = (speed * 0.35).clamp(0.35, 3.0);
            let end = origin + (b.vel / speed) * len_w;
            let lbl = format!("v={speed:.2}m/s");
            draw_arrow(
                painter,
                cam.world_to_screen(origin, rect),
                cam.world_to_screen(end, rect),
                Color32::from_rgb(14, 165, 233),
                2.0_f32,
                Some(&lbl),
                pal,
            );
        }
        if let Some(bt) = telemetry.bodies.get(&b.id) {
            let amag = bt.accel.length();
            if amag > 0.08 {
                let len_w = (amag * 0.22).clamp(0.35, 2.8);
                let end = origin + (bt.accel / amag) * len_w;
                let lbl = format!("a={amag:.2}m/s²");
                draw_arrow(
                    painter,
                    cam.world_to_screen(origin, rect),
                    cam.world_to_screen(end, rect),
                    Color32::from_rgb(236, 72, 153),
                    2.0_f32,
                    Some(&lbl),
                    pal,
                );
            }
        }
    }
}

pub fn draw_dashed_line(
    painter: &Painter,
    a: Pos2,
    b: Pos2,
    dash_px: f32,
    gap_px: f32,
    stroke: Stroke,
) {
    let diff = b - a;
    let len = diff.length();
    if len < 1.0 {
        return;
    }
    let dir = diff / len;
    let step = (dash_px + gap_px).max(2.0);
    let mut t = 0.0_f32;
    while t < len {
        let t1 = (t + dash_px).min(len);
        painter.line_segment([a + dir * t, a + dir * t1], stroke);
        t += step;
    }
}

pub fn draw_arrow(
    painter: &Painter,
    start: Pos2,
    end: Pos2,
    col: Color32,
    thickness: f32,
    label: Option<&str>,
    pal: &Palette,
) {
    let diff = end - start;
    let len = diff.length();
    if len < 3.0 {
        return;
    }
    let dir = diff / len;
    let perp = EguiVec2::new(-dir.y, dir.x);
    let head_len = (thickness * 4.2).clamp(8.0, 14.0).min(len * 0.5);
    let head_w = head_len * 0.45;
    let base = end - dir * head_len;

    painter.line_segment([start, base], Stroke::new(thickness, col));
    let tri = vec![end, base + perp * head_w, base - perp * head_w];
    painter.add(egui::Shape::convex_polygon(tri, col, Stroke::NONE));

    if let Some(txt) = label {
        let pos = end + dir * 10.0 + perp * 6.0;
        draw_badge(painter, pos, txt, col, pal);
    }
}

pub fn draw_badge(painter: &Painter, pos: Pos2, text: &str, col: Color32, pal: &Palette) {
    let font = FontId::proportional(10.5);
    let galley = painter.layout_no_wrap(text.to_string(), font, col);
    let size = galley.size();
    let bg_rect = Rect::from_center_size(pos, size + EguiVec2::new(7.0, 3.5));
    painter.rect_filled(bg_rect, 4.0_f32, pal.label_bg);
    painter.galley(bg_rect.min + EguiVec2::new(3.5, 1.75), galley, col);
}

/// Preview helper for an in-progress cable being routed over pulleys.
pub fn draw_cable_preview(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    start: Anchor,
    pulleys: &[PulleyWaypoint],
    cursor_world: Vec2,
    cam: &Camera,
    pal: &Palette,
) {
    let temp_cable = Cable {
        id: 0,
        label: String::new(),
        a: start,
        b: Anchor::World(cursor_world),
        pulleys: pulleys.to_vec(),
        length: 0.0,
        color: [0, 0, 0],
    };
    if let Some(geom) = compute_cable_geometry(scene, &temp_cable) {
        let spts: Vec<Pos2> = geom
            .path_points
            .iter()
            .map(|&p| cam.world_to_screen(p, rect))
            .collect();
        painter.add(egui::Shape::line(spts, Stroke::new(2.2_f32, pal.selection)));
        let label = format!("L = {:.2} m ({} pulleys)", geom.length, pulleys.len());
        draw_badge(
            painter,
            cam.world_to_screen(cursor_world, rect) + EguiVec2::new(14.0, -16.0),
            &label,
            pal.selection,
            pal,
        );
    }
}

fn draw_belt_connector(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    bc: &BeltConnector,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let wp = bc.world_pos(scene);
    let c = cam.world_to_screen(wp, rect);
    let r_px = (bc.radius * cam.ppm) as f32;
    let spin = bc.spin_angle(scene);
    let is_dark = pal.bg.r() < 40;

    // Translucent metallic sheave flange so cogwheel teeth underneath stay legible.
    let fill = if bc.body_id.is_none() {
        if is_dark {
            Color32::from_rgba_unmultiplied(100, 116, 139, 170)
        } else {
            Color32::from_rgba_unmultiplied(148, 163, 184, 185)
        }
    } else if is_dark {
        Color32::from_rgba_unmultiplied(51, 65, 85, 115)
    } else {
        Color32::from_rgba_unmultiplied(148, 163, 184, 110)
    };
    let flange_col = if selected {
        pal.selection
    } else if is_dark {
        Color32::from_rgb(186, 204, 224)
    } else {
        Color32::from_rgb(51, 65, 85)
    };
    let groove_col = if is_dark {
        Color32::from_rgb(30, 41, 59)
    } else {
        Color32::from_rgb(100, 116, 139)
    };

    painter.circle_filled(c, r_px.max(5.0), fill);
    if r_px > 6.0 {
        painter.circle_stroke(c, (r_px - 2.0).max(3.0), Stroke::new(2.0_f32, groove_col));
    }
    painter.circle_stroke(
        c,
        r_px.max(5.0),
        Stroke::new(if selected { 2.8_f32 } else { 1.7_f32 }, flange_col),
    );

    // Three spinning groove ticks showing angular speed clearly on cogwheels, wheels, pulleys & idlers.
    let spoke_in = (r_px * 0.32).max(2.5);
    let spoke_out = (r_px * 0.86).max(4.0);
    for k in 0..3 {
        let ang = spin + (k as f64) * std::f64::consts::TAU / 3.0;
        let dir = Vec2::from_angle(ang);
        let p0 = Pos2::new(c.x + dir.x as f32 * spoke_in, c.y - dir.y as f32 * spoke_in);
        let p1 = Pos2::new(c.x + dir.x as f32 * spoke_out, c.y - dir.y as f32 * spoke_out);
        painter.line_segment([p0, p1], Stroke::new(1.5_f32, flange_col));
    }
    painter.circle_filled(c, (r_px * 0.22).clamp(2.8, 5.5), flange_col);
    painter.circle_filled(c, (r_px * 0.10).clamp(1.3, 2.6), pal.bg);

    if selected {
        draw_badge(
            painter,
            c + EguiVec2::new(0.0, -(r_px + 14.0)),
            &format!("{} (R={:.2}m)", bc.label, bc.radius),
            pal.selection,
            pal,
        );
    }
}

fn draw_belt(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    belt: &Belt,
    telemetry: &SimTelemetry,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let (pts, belt_speed, tension) = if let Some(bt) = telemetry.belts.get(&belt.id) {
        (bt.path_points.clone(), bt.belt_speed, bt.tension)
    } else if let Some(geom) = compute_belt_geometry(scene, belt) {
        (geom.path_points, 0.0, 0.0)
    } else {
        return;
    };
    if pts.len() < 2 {
        return;
    }

    let spts: Vec<Pos2> = pts.iter().map(|&p| cam.world_to_screen(p, rect)).collect();
    let is_dark = pal.bg.r() < 40;
    let body_col = if selected {
        pal.selection
    } else if is_dark {
        Color32::from_rgb(
            belt.color[0].saturating_add(44),
            belt.color[1].saturating_add(50),
            belt.color[2].saturating_add(62),
        )
    } else {
        Color32::from_rgb(belt.color[0], belt.color[1], belt.color[2])
    };
    let outline_col = if selected {
        Color32::from_rgba_unmultiplied(251, 191, 36, 90)
    } else if is_dark {
        Color32::from_rgb(15, 23, 42)
    } else {
        Color32::from_rgb(148, 163, 184)
    };
    let rib_col = if selected {
        Color32::from_rgb(255, 251, 235)
    } else if is_dark {
        Color32::from_rgb(245, 158, 11)
    } else {
        Color32::from_rgb(217, 119, 6)
    };

    painter.add(egui::Shape::line(
        spts.clone(),
        Stroke::new(if selected { 7.5_f32 } else { 6.0_f32 }, outline_col),
    ));
    painter.add(egui::Shape::line(
        spts,
        Stroke::new(if selected { 4.4_f32 } else { 3.6_f32 }, body_col),
    ));

    // Animated belt tread ribs spaced along perimeter by `belt.visual_offset`.
    let spacing_m = (20.0 / cam.ppm).clamp(0.16, 0.55);
    let mut dist_accum = 0.0;
    let mut next_mark = belt.visual_offset.rem_euclid(spacing_m);
    for w in pts.windows(2) {
        let seg = w[1] - w[0];
        let seg_len = seg.length();
        if seg_len <= 1e-6 {
            continue;
        }
        let dir = seg / seg_len;
        let perp = dir.perp();
        let seg_end = dist_accum + seg_len;
        while next_mark <= seg_end {
            let local_t = ((next_mark - dist_accum) / seg_len).clamp(0.0, 1.0);
            let wp = w[0] + seg * local_t;
            let sp = cam.world_to_screen(wp, rect);
            let half = EguiVec2::new(perp.x as f32 * 3.0, -perp.y as f32 * 3.0);
            painter.line_segment([sp - half, sp + half], Stroke::new(1.7_f32, rib_col));
            next_mark += spacing_m;
        }
        dist_accum = seg_end;
    }

    if selected || tension > 0.25 {
        let mid_idx = pts.len() / 2;
        let sp = cam.world_to_screen(pts[mid_idx], rect);
        let txt = if tension > 0.25 || belt_speed.abs() > 0.05 {
            format!("{} · {:.1} m/s · {:.1} N", belt.label, belt_speed.abs(), tension)
        } else {
            format!("{} ({} conn)", belt.label, belt.nodes.len())
        };
        draw_badge(
            painter,
            sp + EguiVec2::new(0.0, -14.0),
            &txt,
            if selected {
                pal.selection
            } else {
                Color32::from_rgb(245, 158, 11)
            },
            pal,
        );
    }
}

/// Live preview while drafting a closed belt circuit across `X >= 2` connectors.
pub fn draw_belt_preview(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    node_ids: &[u64],
    hover_world: Vec2,
    hover_conn_id: Option<u64>,
    cam: &Camera,
    pal: &Palette,
) {
    let mut centers: Vec<Vec2> = Vec::with_capacity(node_ids.len() + 1);
    let mut radii: Vec<f64> = Vec::with_capacity(node_ids.len() + 1);

    for (idx, &cid) in node_ids.iter().enumerate() {
        let Some(bc) = scene.belt_connector(cid) else {
            continue;
        };
        let wp = bc.world_pos(scene);
        centers.push(wp);
        radii.push(bc.radius);
        let sp = cam.world_to_screen(wp, rect);
        let r_px = (bc.radius * cam.ppm) as f32;
        let ring_col = if idx == 0 && node_ids.len() >= 2 {
            Color32::from_rgb(34, 197, 94)
        } else {
            pal.selection
        };
        painter.circle_stroke(sp, r_px.max(8.0) + 3.0, Stroke::new(2.4_f32, ring_col));
        draw_badge(
            painter,
            sp + EguiVec2::new(0.0, -(r_px.max(8.0) + 12.0)),
            &format!("#{}", idx + 1),
            ring_col,
            pal,
        );
    }

    let closing_first = node_ids.len() >= 2 && hover_conn_id == node_ids.first().copied();
    if !closing_first {
        if let Some(hcid) = hover_conn_id {
            if !node_ids.contains(&hcid) {
                if let Some(bc) = scene.belt_connector(hcid) {
                    centers.push(bc.world_pos(scene));
                    radii.push(bc.radius);
                }
            }
        } else {
            centers.push(hover_world);
            radii.push(0.28);
        }
    }

    let side = default_belt_wrap_side(&centers);
    let sheaves: Vec<(Vec2, f64, f64)> = centers
        .iter()
        .zip(radii.iter())
        .map(|(&c, &r)| (c, r, side))
        .collect();

    if let Some(geom) = compute_belt_geometry_from_sheaves(&sheaves) {
        let spts: Vec<Pos2> = geom
            .path_points
            .iter()
            .map(|&p| cam.world_to_screen(p, rect))
            .collect();
        let stroke_col = if closing_first {
            Color32::from_rgb(34, 197, 94)
        } else {
            pal.selection
        };
        painter.add(egui::Shape::line(spts, Stroke::new(3.2_f32, stroke_col)));
        let label = if closing_first {
            format!("Close belt ({} connectors · {:.2} m)", node_ids.len(), geom.length)
        } else if node_ids.len() >= 2 {
            format!(
                "Belt: {} connectors · {:.2} m (click #1 or Enter to close)",
                node_ids.len(),
                geom.length
            )
        } else {
            format!("Belt: {} connector · click next wheel/pulley/connector", node_ids.len())
        };
        draw_badge(
            painter,
            cam.world_to_screen(hover_world, rect) + EguiVec2::new(14.0, -16.0),
            &label,
            stroke_col,
            pal,
        );
    }
}

pub fn draw_electric_wire_curve(
    painter: &Painter,
    a: Pos2,
    b: Pos2,
    col: Color32,
    active_power: f64,
    sim_time: f64,
) {
    let span = ((b.x - a.x).abs() * 0.45).clamp(24.0, 90.0);
    let c1 = Pos2::new(a.x + if b.x >= a.x { span } else { -span }, a.y);
    let c2 = Pos2::new(b.x - if b.x >= a.x { span } else { -span }, b.y);
    let steps = 16usize;
    let mut pts = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let t = k as f32 / steps as f32;
        let u = 1.0 - t;
        let p = Pos2::new(
            u * u * u * a.x + 3.0 * u * u * t * c1.x + 3.0 * u * t * t * c2.x + t * t * t * b.x,
            u * u * u * a.y + 3.0 * u * u * t * c1.y + 3.0 * u * t * t * c2.y + t * t * t * b.y,
        );
        pts.push(p);
    }
    painter.add(egui::Shape::line(pts.clone(), Stroke::new(2.6_f32, col)));
    if active_power > 0.05 {
        let phase = (sim_time * (active_power.sqrt() * 0.4).clamp(0.6, 3.5)) as f32;
        for m in 0..3 {
            let t = ((m as f32 / 3.0) + phase).rem_euclid(1.0);
            let idx = ((t * steps as f32) as usize).min(steps);
            painter.circle_filled(pts[idx], 3.3, Color32::from_rgb(250, 204, 21));
        }
    }
}

fn draw_electrical_layer(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    telemetry: &SimTelemetry,
    cam: &Camera,
    pal: &Palette,
    is_dark: bool,
    selection: Option<Selection>,
) {
    // 1. Draw wires connecting IN sources -> CircuitModule IN pins, and CircuitModule OUT pins -> ElectricDevices.
    for cm in &scene.circuits {
        let ins = cm.input_ports();
        let ic = ins.len();
        let c_tel = telemetry.circuits.get(&cm.id);
        for (i, (pid, _, _)) in ins.iter().enumerate() {
            let Some(src) = cm.link_for(*pid) else {
                continue;
            };
            let src_w = match src {
                CircuitInSource::Dynamo(did) => scene
                    .electric_devices
                    .iter()
                    .find(|d| d.id == did)
                    .map(|d| d.world_pos(scene)),
                CircuitInSource::BodySpin(bid) | CircuitInSource::BodyContact(bid) => {
                    scene.body(bid).map(|b| b.pos)
                }
                CircuitInSource::PinSpin(pin_id) => scene
                    .pins
                    .iter()
                    .find(|p| p.id == pin_id)
                    .and_then(|p| scene.anchor_world(p.a).or_else(|| scene.anchor_world(p.b))),
                CircuitInSource::LightLevel => None,
            };
            let Some(src_w) = src_w else {
                continue;
            };
            let p_in = cm.pin_world_pos(scene, false, i, ic);
            let pwr = c_tel
                .and_then(|t| t.comp_readings.get(pid).map(|x| x.2))
                .unwrap_or(0.0);
            let wire_col = if pwr > 0.05 {
                Color32::from_rgb(56, 189, 248)
            } else {
                Color32::from_rgb(71, 130, 175)
            };
            draw_electric_wire_curve(
                painter,
                cam.world_to_screen(src_w, rect),
                cam.world_to_screen(p_in, rect),
                wire_col,
                pwr,
                telemetry.sim_time,
            );
        }
    }

    for dev in &scene.electric_devices {
        let (Some(cid), Some(pid)) = (dev.source_circuit_id, dev.source_port_id) else {
            continue;
        };
        let Some(cm) = scene.circuits.iter().find(|c| c.id == cid) else {
            continue;
        };
        let outs = cm.output_ports();
        let Some(idx) = outs.iter().position(|(id, _)| *id == pid) else {
            continue;
        };
        let p_out = cm.pin_world_pos(scene, true, idx, outs.len());
        let p_dev = dev.world_pos(scene);
        let pwr = telemetry
            .electric_devices
            .get(&dev.id)
            .map(|t| t.power)
            .unwrap_or(0.0);
        let col = if pwr > 0.05 {
            Color32::from_rgb(245, 158, 11)
        } else {
            Color32::from_rgb(120, 113, 108)
        };
        draw_electric_wire_curve(
            painter,
            cam.world_to_screen(p_out, rect),
            cam.world_to_screen(p_dev, rect),
            col,
            pwr,
            telemetry.sim_time,
        );
    }

    // 2. Draw CircuitModule boxes with IN pins (left) and OUT pins (right).
    for cm in &scene.circuits {
        let sel = selection == Some(Selection::Circuit(cm.id));
        draw_circuit_module_box(painter, rect, scene, cm, telemetry, cam, pal, is_dark, sel);
    }

    // 3. Draw ElectricDevices (Motors, Lights, Pumps, Electromagnets).
    for dev in &scene.electric_devices {
        let sel = selection == Some(Selection::ElectricDevice(dev.id));
        draw_electric_device(painter, rect, scene, dev, telemetry, cam, pal, sel);
    }
}

fn draw_circuit_module_box(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    cm: &CircuitModule,
    telemetry: &SimTelemetry,
    cam: &Camera,
    pal: &Palette,
    is_dark: bool,
    selected: bool,
) {
    let center = cm.world_center(scene);
    let (w, h) = cm.box_size();
    let tl = cam.world_to_screen(Vec2::new(center.x - w * 0.5, center.y + h * 0.5), rect);
    let br = cam.world_to_screen(Vec2::new(center.x + w * 0.5, center.y - h * 0.5), rect);
    let box_rect = Rect::from_min_max(tl, br);
    let fill = if is_dark {
        Color32::from_rgba_unmultiplied(17, 30, 48, 232)
    } else {
        Color32::from_rgba_unmultiplied(238, 245, 255, 238)
    };
    let border = if selected {
        Stroke::new(2.6_f32, pal.selection)
    } else {
        Stroke::new(1.8_f32, Color32::from_rgb(56, 189, 248))
    };
    painter.rect(box_rect, CornerRadius::same(7), fill, border, egui::StrokeKind::Inside);

    let header_h = (box_rect.height() * 0.24).clamp(16.0, 24.0);
    let hdr_rect = Rect::from_min_max(box_rect.min, Pos2::new(box_rect.right(), box_rect.top() + header_h));
    painter.rect_filled(hdr_rect, CornerRadius::same(6), Color32::from_rgb(14, 116, 144));
    let total_w = telemetry
        .circuits
        .get(&cm.id)
        .map(|t| t.total_power_w)
        .unwrap_or(0.0);
    painter.text(
        hdr_rect.center(),
        Align2::CENTER_CENTER,
        format!("⚡ {} ({total_w:.1}W)", cm.label),
        FontId::proportional(11.0),
        Color32::WHITE,
    );

    let c_tel = telemetry.circuits.get(&cm.id);
    let ins = cm.input_ports();
    let ic = ins.len();
    for (i, (pid, name, _mode)) in ins.iter().enumerate() {
        let wp = cm.pin_world_pos(scene, false, i, ic);
        let sp = cam.world_to_screen(wp, rect);
        let active = cm.link_for(*pid).is_some();
        let col = if active {
            Color32::from_rgb(56, 189, 248)
        } else {
            Color32::from_rgb(100, 116, 139)
        };
        painter.circle(sp, 5.5, col, Stroke::new(1.5_f32, pal.ink));
        if box_rect.width() > 64.0 {
            painter.text(
                sp + EguiVec2::new(8.0, 0.0),
                Align2::LEFT_CENTER,
                format!("IN:{name}"),
                FontId::proportional(9.5),
                pal.ink,
            );
        }
    }

    let outs = cm.output_ports();
    let oc = outs.len();
    for (i, (pid, name)) in outs.iter().enumerate() {
        let wp = cm.pin_world_pos(scene, true, i, oc);
        let sp = cam.world_to_screen(wp, rect);
        let v = c_tel
            .and_then(|t| t.outputs.iter().find(|o| o.comp_id == *pid))
            .map(|o| o.voltage)
            .unwrap_or(0.0);
        let energized = v.abs() > 0.3;
        let col = if energized {
            Color32::from_rgb(34, 197, 94)
        } else {
            Color32::from_rgb(100, 116, 139)
        };
        painter.circle(sp, 5.5, col, Stroke::new(1.5_f32, pal.ink));
        if box_rect.width() > 64.0 {
            painter.text(
                sp - EguiVec2::new(8.0, 0.0),
                Align2::RIGHT_CENTER,
                format!("{name}:{v:.1}V"),
                FontId::proportional(9.5),
                if energized {
                    Color32::from_rgb(34, 197, 94)
                } else {
                    pal.ink_muted
                },
            );
        }
    }
}

fn draw_electric_device(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    dev: &ElectricDevice,
    telemetry: &SimTelemetry,
    cam: &Camera,
    pal: &Palette,
    selected: bool,
) {
    let wpos = dev.world_pos(scene);
    let center = cam.world_to_screen(wpos, rect);
    let dtel = telemetry.electric_devices.get(&dev.id).cloned().unwrap_or_default();
    let active = dtel.power > 0.05;
    let border = if selected {
        Stroke::new(2.6_f32, pal.selection)
    } else {
        Stroke::new(1.8_f32, pal.ink)
    };

    match dev.kind {
        ElectricDeviceKind::Motor => {
            let r_px = (0.34 * cam.ppm) as f32;
            painter.circle(
                center,
                r_px.clamp(10.0, 24.0),
                if active {
                    Color32::from_rgba_unmultiplied(245, 158, 11, 200)
                } else {
                    Color32::from_rgba_unmultiplied(71, 85, 105, 190)
                },
                border,
            );
            painter.text(
                center,
                Align2::CENTER_CENTER,
                "M",
                FontId::proportional(11.5),
                Color32::WHITE,
            );
            if active || selected {
                draw_badge(
                    painter,
                    center - EguiVec2::new(0.0, r_px.clamp(10.0, 24.0) + 12.0),
                    &format!("{} {:.1}W", dev.label, dtel.power),
                    Color32::from_rgb(245, 158, 11),
                    pal,
                );
            }
        }
        ElectricDeviceKind::Dynamo => {
            let r_px = (0.36 * cam.ppm).clamp(11.0, 25.0) as f32;
            let spinning = dtel.output_value.abs() > 0.05 || dtel.voltage.abs() > 0.2;
            let fill = if active {
                Color32::from_rgba_unmultiplied(16, 185, 129, 215)
            } else if spinning {
                Color32::from_rgba_unmultiplied(20, 148, 136, 195)
            } else {
                Color32::from_rgba_unmultiplied(51, 80, 92, 195)
            };
            painter.circle(center, r_px, fill, border);
            let rotor_ang = (telemetry.sim_time * dtel.output_value.max(0.0)) as f32;
            let spoke = EguiVec2::new(rotor_ang.cos(), rotor_ang.sin()) * (r_px * 0.72);
            painter.line_segment(
                [center - spoke, center + spoke],
                Stroke::new(2.0_f32, Color32::from_rgba_unmultiplied(253, 224, 71, 200)),
            );
            painter.text(
                center,
                Align2::CENTER_CENTER,
                "G",
                FontId::proportional(11.5),
                Color32::WHITE,
            );
            if active || spinning || selected {
                draw_badge(
                    painter,
                    center - EguiVec2::new(0.0, r_px + 12.0),
                    &format!("{} {:.1}V {:.1}W", dev.label, dtel.voltage, dtel.power),
                    Color32::from_rgb(16, 185, 129),
                    pal,
                );
            }
        }
        ElectricDeviceKind::Light => {
            let glow = (dtel.output_value as f32).clamp(0.0, 2.0);
            if glow > 0.03 {
                let halo_px = (dev.range * 0.48 * cam.ppm) as f32 * glow.min(1.4);
                painter.circle_filled(
                    center,
                    halo_px.max(18.0),
                    Color32::from_rgba_unmultiplied(253, 224, 71, (glow * 42.0).min(75.0) as u8),
                );
                painter.circle_filled(
                    center,
                    halo_px.max(12.0) * 0.45,
                    Color32::from_rgba_unmultiplied(250, 204, 21, (glow * 95.0).min(130.0) as u8),
                );
            }
            painter.circle(
                center,
                12.0,
                if active {
                    Color32::from_rgb(250, 204, 21)
                } else {
                    Color32::from_rgb(100, 116, 139)
                },
                border,
            );
            painter.text(
                center,
                Align2::CENTER_CENTER,
                "💡",
                FontId::proportional(11.5),
                pal.ink,
            );
            if selected || active {
                draw_badge(
                    painter,
                    center + EguiVec2::new(0.0, 22.0),
                    &format!("{} {:.1}W", dev.label, dtel.power),
                    Color32::from_rgb(250, 204, 21),
                    pal,
                );
            }
        }
        ElectricDeviceKind::Pump => {
            let ang = dev.world_angle(scene);
            let dir = Vec2::from_angle(ang);
            let tip_w = wpos + dir * 0.55;
            let tip_s = cam.world_to_screen(tip_w, rect);
            painter.circle(
                center,
                13.0,
                if active {
                    Color32::from_rgb(14, 116, 144)
                } else {
                    Color32::from_rgb(71, 85, 105)
                },
                border,
            );
            painter.line_segment([center, tip_s], Stroke::new(6.0_f32, Color32::from_rgb(56, 189, 248)));
            if active {
                let perp = dir.perp();
                let stream_len = dev.range.min(6.0);
                for lane in [-0.28_f64, 0.0, 0.28] {
                    let phase = ((telemetry.sim_time * 3.5) + lane.abs() * 2.0).rem_euclid(1.0);
                    let start = wpos + dir * (0.6 + phase * (stream_len * 0.72)) + perp * lane;
                    let end = start + dir * 0.55;
                    painter.line_segment(
                        [cam.world_to_screen(start, rect), cam.world_to_screen(end, rect)],
                        Stroke::new(2.2_f32, Color32::from_rgba_unmultiplied(56, 189, 248, 200)),
                    );
                }
            }
            if selected || active {
                draw_badge(
                    painter,
                    center + EguiVec2::new(0.0, 23.0),
                    &format!("{} {:.1}W", dev.label, dtel.power),
                    Color32::from_rgb(56, 189, 248),
                    pal,
                );
            }
        }
        ElectricDeviceKind::Electromagnet => {
            if active {
                let r_field = (dev.range * cam.ppm) as f32;
                let pulse = (telemetry.sim_time * 2.0).rem_euclid(1.0) as f32;
                for ring in [0.35_f32, 0.70] {
                    let rr = r_field * ((ring + pulse) % 1.0).max(0.15);
                    painter.circle_stroke(
                        center,
                        rr,
                        Stroke::new(1.3_f32, Color32::from_rgba_unmultiplied(168, 85, 247, 110)),
                    );
                }
            }
            let r = Rect::from_center_size(center, EguiVec2::new(24.0, 20.0));
            painter.rect(
                r,
                CornerRadius::same(4),
                if active {
                    Color32::from_rgb(147, 51, 234)
                } else {
                    Color32::from_rgb(71, 85, 105)
                },
                border,
                egui::StrokeKind::Inside,
            );
            painter.text(
                center,
                Align2::CENTER_CENTER,
                "MAG",
                FontId::proportional(9.5),
                Color32::WHITE,
            );
            if selected || active {
                draw_badge(
                    painter,
                    center + EguiVec2::new(0.0, 21.0),
                    &format!("{} {:.2}A", dev.label, dtel.current.abs()),
                    Color32::from_rgb(192, 132, 252),
                    pal,
                );
            }
        }
    }
}
