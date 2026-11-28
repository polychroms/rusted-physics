use crate::math::{dist_to_segment, Vec2};
use crate::model::{Anchor, Body, Cable, PinJoint, PulleyWaypoint, Rod, Scene, Shape, SimTelemetry, Spring};
use crate::physics::compute_cable_geometry;
use eframe::egui::{self, Align2, Color32, FontId, Painter, Pos2, Rect, Stroke, Vec2 as EguiVec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Selection {
    Body(u64),
    Spring(u64),
    Cable(u64),
    Rod(u64),
    Pin(u64),
    Force(u64),
}

#[derive(Debug, Clone, Copy)]
pub struct ViewOptions {
    pub dark_theme: bool,
    pub show_grid: bool,
    pub snap_to_grid: bool,
    pub grid_step: f64,
    pub show_fbd: bool,
    pub show_fbd_labels: bool,
    pub show_vel_acc: bool,
    pub show_trails: bool,
    pub force_scale: f64, // pixels per Newton (base scale)
}

impl Default for ViewOptions {
    fn default() -> Self {
        Self {
            dark_theme: false,
            show_grid: true,
            snap_to_grid: true,
            grid_step: 0.5,
            show_fbd: true,
            show_fbd_labels: true,
            show_vel_acc: false,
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
        if scene.bodies.is_empty() || rect.width() < 40.0 || rect.height() < 40.0 {
            *self = Self::default();
            return;
        }
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;

        // Focus primarily on non-wide-ground elements if present so a 24m floor doesn't zoom out excessively.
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

pub fn palette(dark: bool) -> Palette {
    if dark {
        Palette {
            bg: Color32::from_rgb(20, 27, 36),
            grid_minor: Color32::from_rgb(29, 39, 52),
            grid_major: Color32::from_rgb(41, 56, 74),
            axis: Color32::from_rgb(82, 108, 138),
            ink: Color32::from_rgb(232, 238, 245),
            ink_muted: Color32::from_rgb(154, 170, 190),
            hatch: Color32::from_rgb(165, 180, 198),
            selection: Color32::from_rgb(255, 196, 48),
            label_bg: Color32::from_rgba_unmultiplied(16, 22, 30, 215),
        }
    } else {
        Palette {
            bg: Color32::from_rgb(248, 249, 251),
            grid_minor: Color32::from_rgb(233, 238, 245),
            grid_major: Color32::from_rgb(210, 220, 232),
            axis: Color32::from_rgb(142, 158, 178),
            ink: Color32::from_rgb(28, 36, 48),
            ink_muted: Color32::from_rgb(95, 108, 126),
            hatch: Color32::from_rgb(80, 92, 108),
            selection: Color32::from_rgb(232, 122, 18),
            label_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 225),
        }
    }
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
    // Prefer dynamic/non-static bodies first when overlapping.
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
            // Snap to center of mass if close.
            if world_pos.distance(b.pos) <= snap_world.max(b.shape.bounding_radius() * 0.28) {
                return (
                    Anchor::Body {
                        body_id: b.id,
                        local: Vec2::ZERO,
                    },
                    b.pos,
                );
            }
            // Snap to face midpoints for boxes.
            if let Shape::Box { width, height } = b.shape {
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

/// Hit-tests all scene elements at `world_pos`.
pub fn hit_test(
    scene: &Scene,
    telemetry: &SimTelemetry,
    world_pos: Vec2,
    cam: &Camera,
    opts: &ViewOptions,
) -> Option<Selection> {
    let tol = 10.0 / cam.ppm;

    // 1. Pins (small targets, check first).
    for p in scene.pins.iter().rev() {
        if let Some(pos) = scene.anchor_world(p.a).or_else(|| scene.anchor_world(p.b)) {
            if pos.distance(world_pos) <= tol * 1.2 {
                return Some(Selection::Pin(p.id));
            }
        }
    }

    // 2. Applied force arrows.
    for f in scene.forces.iter().rev() {
        if let Some(b) = scene.body(f.body_id) {
            let start = b.local_to_world(f.local_point);
            let fv = f.world_vector(b);
            let len_w = arrow_world_len(fv.length(), cam, opts);
            let end = start + fv.normalized_or_zero() * len_w;
            if dist_to_segment(world_pos, start, end) <= tol {
                return Some(Selection::Force(f.id));
            }
        }
    }

    // 3. Dynamic bodies & pulleys first.
    for b in scene.bodies.iter().rev() {
        if !b.is_static || matches!(b.shape, Shape::Pulley { .. }) {
            if b.contains_world_point(world_pos) {
                return Some(Selection::Body(b.id));
            }
        }
    }

    // 4. Springs, Cables, Rods.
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
    for r in scene.rods.iter().rev() {
        if let (Some(a), Some(b)) = (scene.anchor_world(r.a), scene.anchor_world(r.b)) {
            if dist_to_segment(world_pos, a, b) <= tol {
                return Some(Selection::Rod(r.id));
            }
        }
    }

    // 5. Static bodies (ground, walls, ramps) last.
    for b in scene.bodies.iter().rev() {
        if b.is_static && !matches!(b.shape, Shape::Pulley { .. }) && b.contains_world_point(world_pos)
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
    // Linear up to 40N then gently compressed so huge impulses stay readable on screen.
    let px = (force_newtons * opts.force_scale).min(130.0 + (force_newtons * 0.5).sqrt() * 8.0);
    let px = px.clamp(22.0, 210.0);
    px / cam.ppm
}

/// Renders the entire physics notebook canvas.
pub fn draw_scene(
    painter: &Painter,
    rect: Rect,
    scene: &Scene,
    telemetry: &SimTelemetry,
    cam: &Camera,
    opts: &ViewOptions,
    selection: Option<Selection>,
) {
    let pal = palette(opts.dark_theme);
    painter.rect_filled(rect, 0.0, pal.bg);

    if opts.show_grid {
        draw_grid(painter, rect, cam, &pal);
    }

    // Trajectory trails (behind bodies).
    if opts.show_trails {
        draw_trails(painter, rect, scene, telemetry, cam);
    }

    // Static bodies first (floors, walls, ramps).
    for b in &scene.bodies {
        if b.is_static && !matches!(b.shape, Shape::Pulley { .. }) {
            let sel = selection == Some(Selection::Body(b.id));
            draw_body(painter, rect, b, cam, &pal, sel);
        }
    }

    // Dynamic non-pulley bodies.
    for b in &scene.bodies {
        if !b.is_static && !matches!(b.shape, Shape::Pulley { .. }) {
            let sel = selection == Some(Selection::Body(b.id));
            draw_body(painter, rect, b, cam, &pal, sel);
        }
    }

    // Pulleys.
    for b in &scene.bodies {
        if matches!(b.shape, Shape::Pulley { .. }) {
            let sel = selection == Some(Selection::Body(b.id));
            draw_body(painter, rect, b, cam, &pal, sel);
        }
    }

    // Cables, Rods, Springs, Pins.
    for c in &scene.cables {
        let sel = selection == Some(Selection::Cable(c.id));
        draw_cable(painter, rect, scene, c, telemetry, cam, &pal, sel);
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

    // Applied external force arrows.
    for f in &scene.forces {
        let sel = selection == Some(Selection::Force(f.id));
        if let Some(b) = scene.body(f.body_id) {
            let start = b.local_to_world(f.local_point);
            let fv = f.world_vector(b);
            if fv.length() > 1e-4 {
                let len_w = arrow_world_len(fv.length(), cam, opts);
                let end = start + fv.normalized_or_zero() * len_w;
                let col = if sel {
                    pal.selection
                } else {
                    Color32::from_rgb(f.color[0], f.color[1], f.color[2])
                };
                let label = format!("{} = {:.1} N", f.label, f.magnitude);
                draw_arrow(
                    painter,
                    cam.world_to_screen(start, rect),
                    cam.world_to_screen(end, rect),
                    col,
                    if sel { 3.5 } else { 2.6 },
                    Some(&label),
                    &pal,
                );
            }
        }
    }

    // Free-Body Diagram (FBD) force vectors on dynamic bodies.
    if opts.show_fbd {
        draw_fbd_vectors(painter, rect, scene, telemetry, cam, opts, &pal);
    }

    // Velocity & acceleration vectors.
    if opts.show_vel_acc {
        draw_kinematic_vectors(painter, rect, scene, telemetry, cam, &pal);
    }
}

fn draw_grid(painter: &Painter, rect: Rect, cam: &Camera, pal: &Palette) {
    let tl = cam.screen_to_world(rect.left_top(), rect);
    let br = cam.screen_to_world(rect.right_bottom(), rect);
    let min_x = tl.x.min(br.x);
    let max_x = tl.x.max(br.x);
    let min_y = tl.y.min(br.y);
    let max_y = tl.y.max(br.y);

    // Choose clean 1-2-5 meter spacing so major grid lines are ~50-110 px apart.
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

    // Origin axes.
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

    // Coordinate tick labels along bottom & left edges.
    let font = FontId::monospace(10.0);
    let mut tx = (min_x / major).ceil() * major;
    while tx <= max_x {
        let sx = cam.world_to_screen(Vec2::new(tx, 0.0), rect).x;
        if sx > rect.left() + 28.0 && sx < rect.right() - 18.0 {
            let txt = if major >= 1.0 {
                format!("{:.0}m", tx)
            } else {
                format!("{:.1}m", tx)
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
        if sy > rect.top() + 14.0 && sy < rect.bottom() - 20.0 {
            let txt = if major >= 1.0 {
                format!("{:.0}m", ty)
            } else {
                format!("{:.1}m", ty)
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
                let alpha = ((i as f32 / n as f32) * 160.0) as u8;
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
        Color32::from_rgba_unmultiplied(body.color[0], body.color[1], body.color[2], 65)
    } else {
        Color32::from_rgba_unmultiplied(body.color[0], body.color[1], body.color[2], 195)
    };
    let border = Stroke::new(if selected { 3.0_f32 } else { 1.8_f32 }, if selected { pal.selection } else { pal.ink });

    match body.shape {
        Shape::Box { width, height } => {
            if let Some(wverts) = body.world_polygon() {
                let sverts: Vec<Pos2> = wverts.iter().map(|&v| cam.world_to_screen(v, rect)).collect();
                painter.add(egui::Shape::convex_polygon(sverts.clone(), fill, border));

                if body.is_static {
                    draw_box_hatching(painter, rect, body, width, height, cam, pal.hatch);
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
            if let Some(wverts) = body.world_polygon() {
                let sverts: Vec<Pos2> = wverts.iter().map(|&v| cam.world_to_screen(v, rect)).collect();
                painter.add(egui::Shape::convex_polygon(sverts, fill, border));

                if body.is_static {
                    draw_ramp_hatching(painter, rect, body, base, height, flip, cam, pal.hatch);
                }

                // Draw textbook angle arc at the acute base corner!
                let alpha = height.atan2(base);
                let corner_local = if !flip {
                    Vec2::new(2.0 * base / 3.0, -height / 3.0)
                } else {
                    Vec2::new(-2.0 * base / 3.0, -height / 3.0)
                };
                let corner_w = body.local_to_world(corner_local);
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
                let label_w = body.local_to_world(corner_local + Vec2::from_angle(label_ang) * (arc_r + 0.48));
                let _ = corner_w;
                painter.text(
                    cam.world_to_screen(label_w, rect),
                    Align2::CENTER_CENTER,
                    format!("{:.0}°", alpha.to_degrees()),
                    FontId::proportional(11.5),
                    pal.ink,
                );
            }
        }
        Shape::Circle { radius } => {
            let center = cam.world_to_screen(body.pos, rect);
            let r_px = (radius * cam.ppm) as f32;
            painter.circle(center, r_px, fill, border);
            // Rotation spoke line so rolling is clearly visible.
            let rim = cam.world_to_screen(
                body.local_to_world(Vec2::new(radius * 0.85, 0.0)),
                rect,
            );
            painter.line_segment([center, rim], Stroke::new(1.5_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 180)));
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
            let center = cam.world_to_screen(body.pos, rect);
            let r_px = (radius * cam.ppm) as f32;
            let rim_fill = if body.is_static {
                Color32::from_rgba_unmultiplied(base_col.r(), base_col.g(), base_col.b(), 150)
            } else {
                Color32::from_rgba_unmultiplied(212, 148, 48, 190)
            };
            painter.circle(center, r_px, rim_fill, border);
            painter.circle_stroke(center, (r_px * 0.78).max(2.0), Stroke::new(1.1_f32, pal.ink_muted));
            // 4 spinning spokes.
            for k in 0..4 {
                let a = body.pulley_spin + (k as f64) * std::f64::consts::FRAC_PI_2;
                let p = cam.world_to_screen(body.pos + Vec2::from_angle(a) * (radius * 0.75), rect);
                painter.line_segment([center, p], Stroke::new(1.4_f32, pal.ink));
            }
            // Center axle pin.
            painter.circle(center, (r_px * 0.22).clamp(3.0, 7.0), pal.bg, Stroke::new(1.8_f32, pal.ink));
            if body.is_static {
                // Small mount dot to distinguish fixed vs movable pulley.
                painter.circle_filled(center, 2.2, pal.ink);
            }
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
    let stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 110));
    // Draw diagonal lines x - y = c clipped to [-hw, hw] x [-hh, hh].
    let mut c = -hw - hh + step;
    while c < hw + hh {
        // y = x - c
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

fn draw_ramp_hatching(
    painter: &Painter,
    rect: Rect,
    body: &Body,
    base: f64,
    height: f64,
    flip: bool,
    cam: &Camera,
    col: Color32,
) {
    let Some(lverts) = body.shape.local_polygon() else {
        return;
    };
    let step = (16.0 / cam.ppm).clamp(0.22, 0.9);
    let stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 95));
    let _ = flip;
    let min_c = lverts.iter().map(|v| v.x - v.y).fold(f64::INFINITY, f64::min);
    let max_c = lverts.iter().map(|v| v.x - v.y).fold(f64::NEG_INFINITY, f64::max);
    let mut c = min_c + step;
    while c < max_c {
        // Intersect line x - y = c with the 3 triangle edges.
        let mut hits = Vec::with_capacity(2);
        for i in 0..3 {
            let a = lverts[i];
            let b = lverts[(i + 1) % 3];
            let da = a.x - a.y - c;
            let db = b.x - b.y - c;
            if (da <= 0.0 && db >= 0.0) || (da >= 0.0 && db <= 0.0) {
                let denom = da - db;
                if denom.abs() > 1e-9 {
                    let t = da / denom;
                    if (0.0..=1.0).contains(&t) {
                        hits.push(a + (b - a) * t);
                    }
                }
            }
        }
        if hits.len() >= 2 && hits[0].distance(hits[1]) > 0.02 * base.min(height).min(1.0) {
            painter.line_segment(
                [
                    cam.world_to_screen(body.local_to_world(hits[0]), rect),
                    cam.world_to_screen(body.local_to_world(hits[1]), rect),
                ],
                stroke,
            );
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
    painter.circle_filled(a, 3.2, col);
    painter.circle_filled(b, 3.2, col);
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
    let amp = if s.tension_only { 5.5 } else { 8.5 };
    draw_spring_coil(painter, sa, sb, col, if selected { 2.8 } else { 2.0 }, 8, amp);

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
    } else {
        Color32::from_rgb(c.color[0], c.color[1], c.color[2])
    };
    let width = if selected { 3.0_f32 } else if is_taut { 2.2_f32 } else { 1.6_f32 };

    if !is_taut && pts.len() == 2 {
        // Draw gentle slack sag curve for direct slack rope.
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

    painter.circle_filled(cam.world_to_screen(pts[0], rect), 3.0, col);
    painter.circle_filled(cam.world_to_screen(*pts.last().unwrap(), rect), 3.0, col);

    if tension > 0.05 {
        let a = cam.world_to_screen(pts[0], rect);
        let b = cam.world_to_screen(pts[1], rect);
        let mid = Pos2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
        let txt = format!("{} = {:.1} N", c.label, tension);
        draw_badge(painter, mid + EguiVec2::new(14.0, -10.0), &txt, Color32::from_rgb(124, 58, 237), pal);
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
    painter.line_segment([sa, sb], Stroke::new(if selected { 5.0_f32 } else { 4.0_f32 }, pal.ink));
    painter.line_segment([sa, sb], Stroke::new(if selected { 2.6_f32 } else { 2.0_f32 }, col));
    painter.circle(sa, 4.0, pal.bg, Stroke::new(1.6_f32, pal.ink));
    painter.circle(sb, 4.0, pal.bg, Stroke::new(1.6_f32, pal.ink));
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
    let col = if selected { pal.selection } else { Color32::from_rgb(13, 148, 136) };
    painter.circle(s, 6.0, pal.bg, Stroke::new(2.2_f32, col));
    painter.circle_filled(s, 2.5, col);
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
        let vectors: [(&str, Vec2, Color32); 6] = [
            ("G", bt.gravity, Color32::from_rgb(214, 52, 52)),
            ("N", bt.normal, Color32::from_rgb(24, 154, 88)),
            ("Ff", bt.friction, Color32::from_rgb(217, 119, 6)),
            ("T", bt.tension, Color32::from_rgb(124, 58, 237)),
            ("Fe", bt.elastic, Color32::from_rgb(192, 38, 211)),
            ("R", bt.reaction, Color32::from_rgb(13, 148, 136)),
        ];

        for (sym, vec, col) in vectors {
            let mag = vec.length();
            if mag < 0.08 {
                continue;
            }
            let len_w = arrow_world_len(mag, cam, opts);
            let end = origin + (vec / mag) * len_w;
            let lbl = if opts.show_fbd_labels {
                Some(format!("{}={:.1}N", sym, mag))
            } else {
                None
            };
            draw_arrow(
                painter,
                cam.world_to_screen(origin, rect),
                cam.world_to_screen(end, rect),
                col,
                2.2,
                lbl.as_deref(),
                pal,
            );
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
            let lbl = format!("v={:.2}m/s", speed);
            draw_arrow(
                painter,
                cam.world_to_screen(origin, rect),
                cam.world_to_screen(end, rect),
                Color32::from_rgb(14, 165, 233),
                2.0,
                Some(&lbl),
                pal,
            );
        }
        if let Some(bt) = telemetry.bodies.get(&b.id) {
            let amag = bt.accel.length();
            if amag > 0.08 {
                let len_w = (amag * 0.22).clamp(0.35, 2.8);
                let end = origin + (bt.accel / amag) * len_w;
                let lbl = format!("a={:.2}m/s²", amag);
                draw_arrow(
                    painter,
                    cam.world_to_screen(origin, rect),
                    cam.world_to_screen(end, rect),
                    Color32::from_rgb(236, 72, 153),
                    2.0,
                    Some(&lbl),
                    pal,
                );
            }
        }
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
    let bg_rect = Rect::from_center_size(pos, size + EguiVec2::new(6.0, 3.0));
    painter.rect_filled(bg_rect, 3.0, pal.label_bg);
    painter.galley(bg_rect.min + EguiVec2::new(3.0, 1.5), galley, col);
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
