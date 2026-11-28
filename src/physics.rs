use crate::collision::{detect_contacts, Contact};
use crate::math::{cross_scalar_vec, Vec2};
use crate::model::{
    Anchor, Body, BodyTelemetry, Cable, CableTelemetry, PinTelemetry, RodTelemetry, Scene, Shape,
    SimTelemetry, SpringTelemetry,
};
use std::collections::HashMap;

#[derive(Debug, Clone)]
pub struct PulleyContactGrad {
    pub body_idx: usize,
    pub grad_center: Vec2,
    pub side: f64,
    pub radius: f64,
}

#[derive(Debug, Clone)]
pub struct CableGeometry {
    pub length: f64,
    pub grad_a: Vec2,
    pub grad_b: Vec2,
    pub pulley_grads: Vec<PulleyContactGrad>,
    pub path_points: Vec<Vec2>,
}

/// Computes exact tangent-arc-tangent length, path polyline, and analytical XPBD gradients
/// for a cable from `a` through `pulleys` to `b`.
pub fn compute_cable_geometry(scene: &Scene, cable: &Cable) -> Option<CableGeometry> {
    let p_a = scene.anchor_world(cable.a)?;
    let p_b = scene.anchor_world(cable.b)?;

    if cable.pulleys.is_empty() {
        let diff = p_a - p_b;
        let len = diff.length();
        let dir = if len > 1e-12 { diff / len } else { Vec2::X };
        return Some(CableGeometry {
            length: len,
            grad_a: dir,
            grad_b: -dir,
            pulley_grads: Vec::new(),
            path_points: vec![p_a, p_b],
        });
    }

    struct PulleyInfo {
        body_idx: usize,
        center: Vec2,
        radius: f64,
        side: f64,
    }

    let mut plist = Vec::with_capacity(cable.pulleys.len());
    for pw in &cable.pulleys {
        let idx = scene.body_index(pw.body_id)?;
        let b = &scene.bodies[idx];
        let radius = match b.shape {
            Shape::Pulley { radius } | Shape::Circle { radius } => radius,
            _ => b.shape.bounding_radius() * 0.5,
        };
        plist.push(PulleyInfo {
            body_idx: idx,
            center: b.pos,
            radius: radius.max(0.05),
            side: if pw.side >= 0.0 { 1.0 } else { -1.0 },
        });
    }

    let m = plist.len();
    let mut r_in = vec![Vec2::Y; m];
    let mut r_out = vec![Vec2::Y; m];

    // Entry tangent from p_a to pulley 0.
    let mut a_inside_scale = 1.0_f64;
    {
        let p0 = &plist[0];
        let u = p_a - p0.center;
        let d = u.length();
        if d <= p0.radius + 1e-4 {
            a_inside_scale = (d / p0.radius).clamp(0.0, 1.0);
            r_in[0] = u.normalized_or_zero();
            if r_in[0].length_sq() < 0.5 {
                r_in[0] = Vec2::X;
            }
        } else {
            let u_hat = u / d;
            let cos_phi = (p0.radius / d).clamp(-1.0, 1.0);
            let sin_phi = (1.0 - cos_phi * cos_phi).max(0.0).sqrt();
            r_in[0] = u_hat * cos_phi + u_hat.perp() * (p0.side * sin_phi);
        }
    }

    // Exit tangent from pulley m-1 to p_b.
    let mut b_inside_scale = 1.0_f64;
    {
        let pm = &plist[m - 1];
        let v = p_b - pm.center;
        let d = v.length();
        if d <= pm.radius + 1e-4 {
            b_inside_scale = (d / pm.radius).clamp(0.0, 1.0);
            r_out[m - 1] = v.normalized_or_zero();
            if r_out[m - 1].length_sq() < 0.5 {
                r_out[m - 1] = Vec2::X;
            }
        } else {
            let v_hat = v / d;
            let cos_phi = (pm.radius / d).clamp(-1.0, 1.0);
            let sin_phi = (1.0 - cos_phi * cos_phi).max(0.0).sqrt();
            r_out[m - 1] = v_hat * cos_phi - v_hat.perp() * (pm.side * sin_phi);
        }
    }

    // Circle-to-circle tangents between consecutive pulleys k -> k+1.
    for k in 0..(m - 1) {
        let p1 = &plist[k];
        let p2 = &plist[k + 1];
        let diff = p2.center - p1.center;
        let d = diff.length();
        if d < 1e-6 {
            r_out[k] = Vec2::Y;
            r_in[k + 1] = Vec2::Y;
            continue;
        }
        let e_hat = diff / d;
        if p1.side * p2.side > 0.0 {
            // Same wrap orientation -> external tangent.
            let cos_a = ((p1.radius - p2.radius) / d).clamp(-1.0, 1.0);
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let rad_dir = e_hat * cos_a - e_hat.perp() * (p1.side * sin_a);
            r_out[k] = rad_dir;
            r_in[k + 1] = rad_dir;
        } else {
            // Opposite wrap orientation -> internal crossed tangent.
            let cos_a = ((p1.radius + p2.radius) / d).clamp(-1.0, 1.0);
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let rad_dir = e_hat * cos_a - e_hat.perp() * (p1.side * sin_a);
            r_out[k] = rad_dir;
            r_in[k + 1] = -rad_dir;
        }
    }

    let mut total_length = 0.0;
    let mut path_points = Vec::with_capacity(2 + m * 14);
    path_points.push(p_a);

    // Segment directions pointing along the rope from start toward end.
    // Use smooth tangent fallback when anchor touches/enters the pulley to avoid radial flip explosions.
    let t0_in = plist[0].center + r_in[0] * plist[0].radius;
    let seg_first = p_a - t0_in;
    let len_first = if a_inside_scale < 1.0 { 0.0 } else { seg_first.length() };
    total_length += len_first;
    let grad_a = if a_inside_scale >= 1.0 && len_first > 1e-5 {
        seg_first / len_first
    } else {
        -(r_in[0].perp() * plist[0].side) * a_inside_scale
    };

    // Outward rope directions on each pulley (in_dir points toward incoming rope, out_dir toward outgoing).
    let mut pulley_in_dir = vec![Vec2::ZERO; m];
    let mut pulley_out_dir = vec![Vec2::ZERO; m];
    pulley_in_dir[0] = grad_a;

    for k in 0..m {
        let pk = &plist[k];
        let theta_in = r_in[k].angle();
        let theta_out = r_out[k].angle();
        let tau = std::f64::consts::TAU;
        let raw_arc = if pk.side > 0.0 {
            (theta_out - theta_in).rem_euclid(tau)
        } else {
            (theta_in - theta_out).rem_euclid(tau)
        };
        // Continuous on S^1: exact for all physical wraps [0, 288 deg], smoothly tapers to 0 at 360 deg
        // so crossing the 0/2*PI tangent branch cut never causes a discontinuous length explosion.
        let cut = 1.6 * std::f64::consts::PI;
        let mut arc_angle = if raw_arc <= cut {
            raw_arc
        } else {
            cut * ((tau - raw_arc) / (tau - cut)).clamp(0.0, 1.0)
        };
        if k == 0 && a_inside_scale < 1.0 {
            arc_angle *= a_inside_scale;
        }
        if k + 1 == m && b_inside_scale < 1.0 {
            arc_angle *= b_inside_scale;
        }
        total_length += pk.radius * arc_angle;

        if arc_angle > 1e-4 {
            let arc_steps = ((arc_angle / 0.25).ceil() as usize).clamp(2, 24);
            for s in 0..=arc_steps {
                let frac = s as f64 / arc_steps as f64;
                let ang = theta_in + pk.side * arc_angle * frac;
                path_points.push(pk.center + Vec2::from_angle(ang) * pk.radius);
            }
        } else {
            path_points.push(pk.center + r_in[k] * pk.radius);
        }

        if k + 1 < m {
            let p_next = &plist[k + 1];
            let t_out = pk.center + r_out[k] * pk.radius;
            let t_in_next = p_next.center + r_in[k + 1] * p_next.radius;
            let seg = t_in_next - t_out;
            let seg_len = seg.length();
            total_length += seg_len;
            let seg_dir = if seg_len > 1e-12 {
                seg / seg_len
            } else {
                (p_next.center - pk.center).normalized_or_zero()
            };
            pulley_out_dir[k] = seg_dir;
            pulley_in_dir[k + 1] = -seg_dir;
        }
    }

    let tm_out = plist[m - 1].center + r_out[m - 1] * plist[m - 1].radius;
    let seg_last = p_b - tm_out;
    let len_last = if b_inside_scale < 1.0 { 0.0 } else { seg_last.length() };
    total_length += len_last;
    let grad_b = if b_inside_scale >= 1.0 && len_last > 1e-5 {
        seg_last / len_last
    } else {
        (r_out[m - 1].perp() * plist[m - 1].side) * b_inside_scale
    };
    pulley_out_dir[m - 1] = grad_b;
    path_points.push(p_b);

    let pulley_grads = (0..m)
        .map(|k| PulleyContactGrad {
            body_idx: plist[k].body_idx,
            grad_center: -(pulley_in_dir[k] + pulley_out_dir[k]),
            side: plist[k].side,
            radius: plist[k].radius,
        })
        .collect();

    Some(CableGeometry {
        length: total_length,
        grad_a,
        grad_b,
        pulley_grads,
        path_points,
    })
}

/// Computes static preview telemetry (gravity, spring force, applied force, cable paths, energy)
/// when the simulation is paused or after editing.
pub fn compute_static_telemetry(scene: &Scene, telemetry: &mut SimTelemetry) {
    let g = scene.settings.gravity;
    telemetry.bodies.clear();
    telemetry.springs.clear();
    telemetry.cables.clear();
    telemetry.rods.clear();
    telemetry.pins.clear();

    let mut total_ek = 0.0;
    let mut total_ep_grav = 0.0;
    let mut total_ep_elastic = 0.0;

    for b in &scene.bodies {
        let grav = if b.is_static {
            Vec2::ZERO
        } else {
            Vec2::new(0.0, -b.mass * g)
        };
        let ek = if b.is_static {
            0.0
        } else {
            0.5 * b.mass * b.vel.length_sq() + 0.5 * b.inertia() * b.omega * b.omega
        };
        let ep = if b.is_static { 0.0 } else { b.mass * g * b.pos.y };
        total_ek += ek;
        total_ep_grav += ep;
        telemetry.bodies.insert(
            b.id,
            BodyTelemetry {
                gravity: grav,
                kinetic_energy: ek,
                potential_energy: ep,
                ..Default::default()
            },
        );
    }

    for f in &scene.forces {
        if let Some(b) = scene.body(f.body_id) {
            let fv = f.world_vector(b);
            if let Some(bt) = telemetry.bodies.get_mut(&f.body_id) {
                bt.applied += fv;
            }
        }
    }

    for s in &scene.springs {
        if let (Some(pa), Some(pb)) = (scene.anchor_world(s.a), scene.anchor_world(s.b)) {
            let d = pb - pa;
            let len = d.length();
            let ext = len - s.rest_length;
            let active = !s.tension_only || ext > 0.0;
            let f_mag = if active { s.k * ext } else { 0.0 };
            if active {
                total_ep_elastic += 0.5 * s.k * ext * ext;
            }
            let dir = d.normalized_or_zero();
            let fa = dir * f_mag;
            if let Anchor::Body { body_id, .. } = s.a {
                if let Some(bt) = telemetry.bodies.get_mut(&body_id) {
                    bt.elastic += fa;
                }
            }
            if let Anchor::Body { body_id, .. } = s.b {
                if let Some(bt) = telemetry.bodies.get_mut(&body_id) {
                    bt.elastic -= fa;
                }
            }
            telemetry.springs.insert(
                s.id,
                SpringTelemetry {
                    current_length: len,
                    extension: ext,
                    force_mag: f_mag.abs(),
                },
            );
        }
    }

    for c in &scene.cables {
        if let Some(geom) = compute_cable_geometry(scene, c) {
            telemetry.cables.insert(
                c.id,
                CableTelemetry {
                    current_length: geom.length,
                    tension: 0.0,
                    is_taut: geom.length >= c.length - 1e-4,
                    path_points: geom.path_points,
                },
            );
        }
    }

    for r in &scene.rods {
        if let (Some(pa), Some(pb)) = (scene.anchor_world(r.a), scene.anchor_world(r.b)) {
            telemetry.rods.insert(
                r.id,
                RodTelemetry {
                    current_length: pa.distance(pb),
                    axial_force: 0.0,
                },
            );
        }
    }

    for p in &scene.pins {
        telemetry.pins.insert(p.id, PinTelemetry::default());
    }

    for b in &scene.bodies {
        if let Some(bt) = telemetry.bodies.get_mut(&b.id) {
            bt.net = bt.gravity + bt.normal + bt.friction + bt.tension + bt.elastic + bt.applied + bt.reaction;
            bt.accel = if b.is_static {
                Vec2::ZERO
            } else {
                bt.net * b.inv_mass()
            };
        }
    }

    telemetry.total_ek = total_ek;
    telemetry.total_ep_grav = total_ep_grav;
    telemetry.total_ep_elastic = total_ep_elastic;
}

#[inline]
fn generalized_inv_mass(body: &Body, world_point: Vec2, dir: Vec2) -> f64 {
    if body.is_static {
        return 0.0;
    }
    let r = world_point - body.pos;
    let rxn = r.cross(dir);
    body.inv_mass() + body.inv_inertia() * rxn * rxn
}

#[inline]
fn apply_pos_impulse(body: &mut Body, world_point: Vec2, impulse: Vec2) {
    if body.is_static {
        return;
    }
    let r = world_point - body.pos;
    body.pos += impulse * body.inv_mass();
    body.angle += r.cross(impulse) * body.inv_inertia();
}

#[inline]
fn apply_vel_impulse(body: &mut Body, world_point: Vec2, impulse: Vec2) {
    if body.is_static {
        return;
    }
    let r = world_point - body.pos;
    body.vel += impulse * body.inv_mass();
    body.omega += r.cross(impulse) * body.inv_inertia();
}

#[inline]
fn anchor_world_and_idx(bodies: &[Body], id_map: &HashMap<u64, usize>, anchor: Anchor) -> Option<(Option<usize>, Vec2)> {
    match anchor {
        Anchor::World(p) => Some((None, p)),
        Anchor::Body { body_id, local } => {
            let idx = *id_map.get(&body_id)?;
            Some((Some(idx), bodies[idx].local_to_world(local)))
        }
    }
}

#[inline]
fn anchor_vel(bodies: &[Body], idx: Option<usize>, world_p: Vec2) -> Vec2 {
    match idx {
        Some(i) => {
            let b = &bodies[i];
            b.vel + cross_scalar_vec(b.omega, world_p - b.pos)
        }
        None => Vec2::ZERO,
    }
}

/// Advances the physics scene by `frame_dt` seconds using sub-stepped XPBD.
pub fn step_scene(scene: &mut Scene, telemetry: &mut SimTelemetry, frame_dt: f64) {
    let substeps = scene.settings.substeps.clamp(4, 128);
    let solver_iters = scene.settings.solver_iters.clamp(1, 20);
    let h = frame_dt / substeps as f64;
    let inv_h = 1.0 / h;
    let inv_h2 = inv_h * inv_h;
    let g = scene.settings.gravity;
    let drag = scene.settings.air_drag.max(0.0);

    let n_bodies = scene.bodies.len();
    let id_map: HashMap<u64, usize> = scene
        .bodies
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id, i))
        .collect();

    // Frame-averaged force accumulators per body index.
    let mut sum_grav = vec![Vec2::ZERO; n_bodies];
    let mut sum_normal = vec![Vec2::ZERO; n_bodies];
    let mut sum_friction = vec![Vec2::ZERO; n_bodies];
    let mut sum_tension = vec![Vec2::ZERO; n_bodies];
    let mut sum_elastic = vec![Vec2::ZERO; n_bodies];
    let mut sum_applied = vec![Vec2::ZERO; n_bodies];
    let mut sum_reaction = vec![Vec2::ZERO; n_bodies];

    let mut sum_cable_tension = vec![0.0f64; scene.cables.len()];
    let mut sum_rod_force = vec![0.0f64; scene.rods.len()];
    let mut sum_pin_reaction = vec![Vec2::ZERO; scene.pins.len()];
    let mut sum_spring_force = vec![0.0f64; scene.springs.len()];

    let mut prev_pos = vec![Vec2::ZERO; n_bodies];
    let mut prev_angle = vec![0.0f64; n_bodies];
    let mut prev_vel = vec![Vec2::ZERO; n_bodies];
    let mut prev_omega = vec![0.0f64; n_bodies];
    let mut forces = vec![Vec2::ZERO; n_bodies];
    let mut torques = vec![0.0f64; n_bodies];

    let start_vels: Vec<Vec2> = scene.bodies.iter().map(|b| b.vel).collect();

    for _sub in 0..substeps {
        forces.fill(Vec2::ZERO);
        torques.fill(0.0);

        // 1. Explicit forces: gravity, air drag, user applied forces, springs.
        for (i, b) in scene.bodies.iter().enumerate() {
            if b.is_static {
                continue;
            }
            let fg = Vec2::new(0.0, -b.mass * g);
            forces[i] += fg;
            sum_grav[i] += fg;

            if drag > 0.0 {
                let fd = -b.vel * (drag * b.mass);
                forces[i] += fd;
            }
        }

        for af in &scene.forces {
            if !af.enabled {
                continue;
            }
            if let Some(&idx) = id_map.get(&af.body_id) {
                let b = &scene.bodies[idx];
                if b.is_static {
                    continue;
                }
                let fv = af.world_vector(b);
                let wp = b.local_to_world(af.local_point);
                forces[idx] += fv;
                torques[idx] += (wp - b.pos).cross(fv);
                sum_applied[idx] += fv;
            }
        }

        for (si, s) in scene.springs.iter().enumerate() {
            let Some((idx_a, pa)) = anchor_world_and_idx(&scene.bodies, &id_map, s.a) else {
                continue;
            };
            let Some((idx_b, pb)) = anchor_world_and_idx(&scene.bodies, &id_map, s.b) else {
                continue;
            };
            let diff = pb - pa;
            let len = diff.length();
            let ext = len - s.rest_length;
            if s.tension_only && ext <= 0.0 {
                continue;
            }
            let dir = if len > 1e-12 { diff / len } else { Vec2::Y };
            let va = anchor_vel(&scene.bodies, idx_a, pa);
            let vb = anchor_vel(&scene.bodies, idx_b, pb);
            let v_rel = (vb - va).dot(dir);
            let scalar = s.k * ext + s.damping * v_rel;
            let fa = dir * scalar;
            sum_spring_force[si] += scalar.abs();

            if let Some(ia) = idx_a {
                if !scene.bodies[ia].is_static {
                    forces[ia] += fa;
                    torques[ia] += (pa - scene.bodies[ia].pos).cross(fa);
                    sum_elastic[ia] += fa;
                }
            }
            if let Some(ib) = idx_b {
                if !scene.bodies[ib].is_static {
                    forces[ib] -= fa;
                    torques[ib] += (pb - scene.bodies[ib].pos).cross(-fa);
                    sum_elastic[ib] -= fa;
                }
            }
        }

        // 2. Symplectic predict positions & orientations.
        for (i, b) in scene.bodies.iter_mut().enumerate() {
            prev_pos[i] = b.pos;
            prev_angle[i] = b.angle;
            if !b.is_static {
                b.vel += forces[i] * (b.inv_mass() * h);
                b.omega += torques[i] * (b.inv_inertia() * h);
                prev_vel[i] = b.vel;
                prev_omega[i] = b.omega;
                b.pos += b.vel * h;
                b.angle += b.omega * h;
            } else {
                prev_vel[i] = Vec2::ZERO;
                prev_omega[i] = 0.0;
            }
        }

        // 3. Collision detection at predicted poses.
        let mut contacts: Vec<Contact> = detect_contacts(&scene.bodies);

        // Per-substep constraint accumulators for telemetry.
        let mut sub_cable_lambda = vec![0.0f64; scene.cables.len()];
        let mut sub_rod_lambda = vec![0.0f64; scene.rods.len()];
        let mut sub_pin_imp = vec![Vec2::ZERO; scene.pins.len()];

        // 4. XPBD Positional Constraint Solve.
        for _iter in 0..solver_iters {
            // 4a. Pin joints (point coincidence).
            for (pi, pin) in scene.pins.iter().enumerate() {
                let Some((idx_a, pa)) = anchor_world_and_idx(&scene.bodies, &id_map, pin.a) else {
                    continue;
                };
                let Some((idx_b, pb)) = anchor_world_and_idx(&scene.bodies, &id_map, pin.b) else {
                    continue;
                };
                let delta = pb - pa;
                let dist = delta.length();
                if dist < 1e-12 {
                    continue;
                }
                let n = delta / dist;
                let wa = idx_a
                    .map(|i| generalized_inv_mass(&scene.bodies[i], pa, n))
                    .unwrap_or(0.0);
                let wb = idx_b
                    .map(|i| generalized_inv_mass(&scene.bodies[i], pb, n))
                    .unwrap_or(0.0);
                let w_sum = wa + wb;
                if w_sum < 1e-12 {
                    continue;
                }
                let dlambda = dist / w_sum;
                let imp = n * dlambda;
                if let Some(ia) = idx_a {
                    apply_pos_impulse(&mut scene.bodies[ia], pa, imp);
                    sum_reaction[ia] += imp * inv_h2;
                }
                if let Some(ib) = idx_b {
                    apply_pos_impulse(&mut scene.bodies[ib], pb, -imp);
                    sum_reaction[ib] -= imp * inv_h2;
                }
                sub_pin_imp[pi] += imp;
            }

            // 4b. Rigid rods (bilateral distance constraint).
            for (ri, rod) in scene.rods.iter().enumerate() {
                let Some((idx_a, pa)) = anchor_world_and_idx(&scene.bodies, &id_map, rod.a) else {
                    continue;
                };
                let Some((idx_b, pb)) = anchor_world_and_idx(&scene.bodies, &id_map, rod.b) else {
                    continue;
                };
                let delta = pb - pa;
                let dist = delta.length();
                if dist < 1e-12 {
                    continue;
                }
                let err = dist - rod.length;
                if err.abs() < 1e-12 {
                    continue;
                }
                let n = delta / dist;
                let wa = idx_a
                    .map(|i| generalized_inv_mass(&scene.bodies[i], pa, n))
                    .unwrap_or(0.0);
                let wb = idx_b
                    .map(|i| generalized_inv_mass(&scene.bodies[i], pb, n))
                    .unwrap_or(0.0);
                let w_sum = wa + wb;
                if w_sum < 1e-12 {
                    continue;
                }
                let dlambda = err / w_sum;
                let imp = n * dlambda;
                if let Some(ia) = idx_a {
                    apply_pos_impulse(&mut scene.bodies[ia], pa, imp);
                    sum_reaction[ia] += imp * inv_h2;
                }
                if let Some(ib) = idx_b {
                    apply_pos_impulse(&mut scene.bodies[ib], pb, -imp);
                    sum_reaction[ib] -= imp * inv_h2;
                }
                sub_rod_lambda[ri] += dlambda;
            }

            // 4c. Cables (unilateral inextensible distance, optionally routed over pulleys).
            for ci in 0..scene.cables.len() {
                let cable_length = scene.cables[ci].length;
                let anchor_a = scene.cables[ci].a;
                let anchor_b = scene.cables[ci].b;
                let Some(geom) = compute_cable_geometry(scene, &scene.cables[ci]) else {
                    continue;
                };
                let c_val = geom.length - cable_length;
                if c_val <= 1e-12 {
                    continue;
                }
                let Some((idx_a, pa)) = anchor_world_and_idx(&scene.bodies, &id_map, anchor_a)
                else {
                    continue;
                };
                let Some((idx_b, pb)) = anchor_world_and_idx(&scene.bodies, &id_map, anchor_b)
                else {
                    continue;
                };

                let wa = idx_a
                    .map(|i| generalized_inv_mass(&scene.bodies[i], pa, geom.grad_a))
                    .unwrap_or(0.0);
                let wb = idx_b
                    .map(|i| generalized_inv_mass(&scene.bodies[i], pb, geom.grad_b))
                    .unwrap_or(0.0);
                let mut w_sum = wa + wb;
                for pg in &geom.pulley_grads {
                    let pb_body = &scene.bodies[pg.body_idx];
                    if !pb_body.is_static {
                        w_sum += pb_body.inv_mass() * pg.grad_center.length_sq();
                    }
                }
                if w_sum < 1e-12 {
                    continue;
                }

                let dlambda = c_val / w_sum;
                // Position update moves opposite to gradient: dx = -dlambda * inv_m * grad.
                if let Some(ia) = idx_a {
                    let imp = -geom.grad_a * dlambda;
                    apply_pos_impulse(&mut scene.bodies[ia], pa, imp);
                    sum_tension[ia] += imp * inv_h2;
                }
                if let Some(ib) = idx_b {
                    let imp = -geom.grad_b * dlambda;
                    apply_pos_impulse(&mut scene.bodies[ib], pb, imp);
                    sum_tension[ib] += imp * inv_h2;
                }
                for pg in &geom.pulley_grads {
                    let imp = -pg.grad_center * dlambda;
                    if !scene.bodies[pg.body_idx].is_static {
                        let cpos = scene.bodies[pg.body_idx].pos;
                        apply_pos_impulse(&mut scene.bodies[pg.body_idx], cpos, imp);
                        sum_tension[pg.body_idx] += imp * inv_h2;
                    }
                }
                sub_cable_lambda[ci] += dlambda;
            }

            // 4d. Rigid-body contacts: normal non-penetration + Coulomb static friction.
            for c in &mut contacts {
                let ia = c.body_a;
                let ib = c.body_b;
                let pa = scene.bodies[ia].local_to_world(c.local_a);
                let pb = scene.bodies[ib].local_to_world(c.local_b);
                let pen = (pa - pb).dot(c.normal);
                if pen > 0.0 {
                    let wa = generalized_inv_mass(&scene.bodies[ia], pa, c.normal);
                    let wb = generalized_inv_mass(&scene.bodies[ib], pb, c.normal);
                    let w_sum = wa + wb;
                    if w_sum > 1e-12 {
                        let dlambda = pen / w_sum;
                        let new_lambda = (c.lambda_n + dlambda).max(0.0);
                        let delta = new_lambda - c.lambda_n;
                        c.lambda_n = new_lambda;
                        let imp = c.normal * delta;
                        apply_pos_impulse(&mut scene.bodies[ia], pa, -imp);
                        apply_pos_impulse(&mut scene.bodies[ib], pb, imp);
                        sum_normal[ia] -= imp * inv_h2;
                        sum_normal[ib] += imp * inv_h2;
                    }
                }

                // Static friction check (Müller et al. 2020 XPBD rigid bodies).
                if c.lambda_n > 0.0 {
                    let pa = scene.bodies[ia].local_to_world(c.local_a);
                    let pb = scene.bodies[ib].local_to_world(c.local_b);
                    let pa_prev = prev_pos[ia] + c.local_a.rotate(prev_angle[ia]);
                    let pb_prev = prev_pos[ib] + c.local_b.rotate(prev_angle[ib]);
                    let dp = (pa - pa_prev) - (pb - pb_prev);
                    let dp_t = dp - c.normal * dp.dot(c.normal);
                    let slip = dp_t.length();
                    if slip > 1e-12 {
                        let t_dir = dp_t / slip;
                        let wa = generalized_inv_mass(&scene.bodies[ia], pa, t_dir);
                        let wb = generalized_inv_mass(&scene.bodies[ib], pb, t_dir);
                        let w_sum = wa + wb;
                        if w_sum > 1e-12 {
                            let dlambda_t = slip / w_sum;
                            let mu_s = (scene.bodies[ia].mu_s * scene.bodies[ib].mu_s)
                                .max(0.0)
                                .sqrt();
                            if c.lambda_t + dlambda_t <= mu_s * c.lambda_n {
                                c.lambda_t += dlambda_t;
                                c.static_locked = true;
                                let imp = t_dir * dlambda_t;
                                apply_pos_impulse(&mut scene.bodies[ia], pa, -imp);
                                apply_pos_impulse(&mut scene.bodies[ib], pb, imp);
                                sum_friction[ia] -= imp * inv_h2;
                                sum_friction[ib] += imp * inv_h2;
                            } else {
                                c.static_locked = false;
                            }
                        }
                    } else {
                        c.static_locked = true;
                    }
                }
            }
        }

        // 5. Derive velocities from solved positions.
        for (i, b) in scene.bodies.iter_mut().enumerate() {
            if !b.is_static {
                b.vel = (b.pos - prev_pos[i]) * inv_h;
                b.omega = (b.angle - prev_angle[i]) * inv_h;
            }
        }

        // 6. XPBD Velocity Pass: restitution + Coulomb kinetic friction on active contacts.
        for c in &contacts {
            if c.lambda_n <= 0.0 {
                continue;
            }
            let ia = c.body_a;
            let ib = c.body_b;
            let pa = scene.bodies[ia].local_to_world(c.local_a);
            let pb = scene.bodies[ib].local_to_world(c.local_b);
            let ra = pa - scene.bodies[ia].pos;
            let rb = pb - scene.bodies[ib].pos;

            let va = scene.bodies[ia].vel + cross_scalar_vec(scene.bodies[ia].omega, ra);
            let vb = scene.bodies[ib].vel + cross_scalar_vec(scene.bodies[ib].omega, rb);
            let v_rel = va - vb;

            // Restitution (only above low-velocity threshold to avoid resting micro-bounce).
            let pre_va = prev_vel[ia] + cross_scalar_vec(prev_omega[ia], ra);
            let pre_vb = prev_vel[ib] + cross_scalar_vec(prev_omega[ib], rb);
            let pre_vn = (pre_va - pre_vb).dot(c.normal);
            let e = scene.bodies[ia].restitution.max(scene.bodies[ib].restitution);
            if e > 0.0 && pre_vn > (2.0 * g * h).max(0.25) {
                let vn = v_rel.dot(c.normal);
                let target_vn = -e * pre_vn;
                let dvn = target_vn - vn;
                if dvn < 0.0 {
                    let wa = generalized_inv_mass(&scene.bodies[ia], pa, c.normal);
                    let wb = generalized_inv_mass(&scene.bodies[ib], pb, c.normal);
                    let w_sum = wa + wb;
                    if w_sum > 1e-12 {
                        let jn = dvn / w_sum;
                        let imp = c.normal * jn;
                        apply_vel_impulse(&mut scene.bodies[ia], pa, imp);
                        apply_vel_impulse(&mut scene.bodies[ib], pb, -imp);
                    }
                }
            }

            // Kinetic friction (applied when sliding, i.e., not statically locked).
            if !c.static_locked {
                let va = scene.bodies[ia].vel + cross_scalar_vec(scene.bodies[ia].omega, ra);
                let vb = scene.bodies[ib].vel + cross_scalar_vec(scene.bodies[ib].omega, rb);
                let v_rel = va - vb;
                let vt = v_rel - c.normal * v_rel.dot(c.normal);
                let speed_t = vt.length();
                if speed_t > 1e-12 {
                    let t_dir = vt / speed_t;
                    let wa = generalized_inv_mass(&scene.bodies[ia], pa, t_dir);
                    let wb = generalized_inv_mass(&scene.bodies[ib], pb, t_dir);
                    let w_sum = wa + wb;
                    if w_sum > 1e-12 {
                        let mu_k = (scene.bodies[ia].mu_k * scene.bodies[ib].mu_k)
                            .max(0.0)
                            .sqrt();
                        let j_max = mu_k * (c.lambda_n * inv_h);
                        let j_stop = speed_t / w_sum;
                        let jt = j_max.min(j_stop);
                        let imp = t_dir * jt;
                        apply_vel_impulse(&mut scene.bodies[ia], pa, -imp);
                        apply_vel_impulse(&mut scene.bodies[ib], pb, imp);
                        sum_friction[ia] -= imp * inv_h;
                        sum_friction[ib] += imp * inv_h;
                    }
                }
            }
        }

        // Spin pulley wheels visually based on rope motion.
        for ci in 0..scene.cables.len() {
            if scene.cables[ci].pulleys.is_empty() {
                continue;
            }
            if let Some(geom) = compute_cable_geometry(scene, &scene.cables[ci]) {
                if let Some((idx_a, pa)) = anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].a) {
                    let va = anchor_vel(&scene.bodies, idx_a, pa);
                    // Rope entering pulley 0 has velocity projected onto -grad_a (toward pulley).
                    let first_pulley_vel = scene.bodies[geom.pulley_grads[0].body_idx].vel;
                    let rope_speed = (va - first_pulley_vel).dot(-geom.grad_a);
                    for pg in &geom.pulley_grads {
                        scene.bodies[pg.body_idx].pulley_spin +=
                            pg.side * rope_speed * h / pg.radius.max(0.05);
                    }
                }
            }
        }

        for ci in 0..scene.cables.len() {
            sum_cable_tension[ci] += sub_cable_lambda[ci] * inv_h2;
        }
        for ri in 0..scene.rods.len() {
            sum_rod_force[ri] += sub_rod_lambda[ri] * inv_h2;
        }
        for pi in 0..scene.pins.len() {
            sum_pin_reaction[pi] += sub_pin_imp[pi] * inv_h2;
        }
    }

    // Populate frame-averaged telemetry.
    let inv_sub = 1.0 / substeps as f64;
    telemetry.sim_time += frame_dt;
    telemetry.bodies.clear();
    telemetry.springs.clear();
    telemetry.cables.clear();
    telemetry.rods.clear();
    telemetry.pins.clear();

    let mut total_ek = 0.0;
    let mut total_ep_grav = 0.0;
    let mut total_ep_elastic = 0.0;

    for (i, b) in scene.bodies.iter().enumerate() {
        let grav = sum_grav[i] * inv_sub;
        let normal = sum_normal[i] * inv_sub;
        let friction = sum_friction[i] * inv_sub;
        let tension = sum_tension[i] * inv_sub;
        let elastic = sum_elastic[i] * inv_sub;
        let applied = sum_applied[i] * inv_sub;
        let reaction = sum_reaction[i] * inv_sub;
        let net = grav + normal + friction + tension + elastic + applied + reaction;
        let accel = if b.is_static {
            Vec2::ZERO
        } else {
            (b.vel - start_vels[i]) / frame_dt
        };
        let ek = if b.is_static {
            0.0
        } else {
            0.5 * b.mass * b.vel.length_sq() + 0.5 * b.inertia() * b.omega * b.omega
        };
        let ep = if b.is_static { 0.0 } else { b.mass * g * b.pos.y };
        total_ek += ek;
        total_ep_grav += ep;
        telemetry.bodies.insert(
            b.id,
            BodyTelemetry {
                gravity: grav,
                normal,
                friction,
                tension,
                elastic,
                applied,
                reaction,
                net,
                accel,
                kinetic_energy: ek,
                potential_energy: ep,
            },
        );
    }

    for (si, s) in scene.springs.iter().enumerate() {
        if let (Some(pa), Some(pb)) = (scene.anchor_world(s.a), scene.anchor_world(s.b)) {
            let len = pa.distance(pb);
            let ext = len - s.rest_length;
            if !s.tension_only || ext > 0.0 {
                total_ep_elastic += 0.5 * s.k * ext * ext;
            }
            telemetry.springs.insert(
                s.id,
                SpringTelemetry {
                    current_length: len,
                    extension: ext,
                    force_mag: sum_spring_force[si] * inv_sub,
                },
            );
        }
    }

    for (ci, c) in scene.cables.iter().enumerate() {
        if let Some(geom) = compute_cable_geometry(scene, c) {
            let tension = sum_cable_tension[ci] * inv_sub;
            telemetry.cables.insert(
                c.id,
                CableTelemetry {
                    current_length: geom.length,
                    tension,
                    is_taut: tension > 1e-3 || geom.length >= c.length - 1e-4,
                    path_points: geom.path_points,
                },
            );
        }
    }

    for (ri, r) in scene.rods.iter().enumerate() {
        if let (Some(pa), Some(pb)) = (scene.anchor_world(r.a), scene.anchor_world(r.b)) {
            telemetry.rods.insert(
                r.id,
                RodTelemetry {
                    current_length: pa.distance(pb),
                    axial_force: sum_rod_force[ri] * inv_sub,
                },
            );
        }
    }

    for (pi, p) in scene.pins.iter().enumerate() {
        telemetry.pins.insert(
            p.id,
            PinTelemetry {
                reaction: sum_pin_reaction[pi] * inv_sub,
            },
        );
    }

    telemetry.total_ek = total_ek;
    telemetry.total_ep_grav = total_ep_grav;
    telemetry.total_ep_elastic = total_ep_elastic;
    telemetry.record_history(scene);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Cable, PulleyWaypoint, Rod, Spring};

    fn run_for(scene: &mut Scene, seconds: f64) -> SimTelemetry {
        let mut tel = SimTelemetry::default();
        let dt = 1.0 / 60.0;
        let frames = (seconds / dt).round() as usize;
        for _ in 0..frames {
            step_scene(scene, &mut tel, dt);
        }
        tel
    }

    #[test]
    fn free_fall_matches_kinematics() {
        let mut scene = Scene::default();
        scene.settings.gravity = 10.0;
        let id = scene.alloc_id();
        let mut b = Body::new(id, "m", Shape::Box { width: 1.0, height: 1.0 }, Vec2::new(0.0, 20.0));
        b.mass = 3.0;
        scene.bodies.push(b);

        run_for(&mut scene, 1.0);
        let b = scene.body(id).unwrap();
        // y(1) = 20 - 0.5 * 10 * 1^2 = 15.0, vy(1) = -10.0
        assert!((b.vel.y - (-10.0)).abs() < 0.05, "vy={}", b.vel.y);
        assert!((b.pos.y - 15.0).abs() < 0.05, "y={}", b.pos.y);
    }

    #[test]
    fn spring_shm_conserves_energy_and_period() {
        let mut scene = Scene::default();
        scene.settings.gravity = 0.0;
        let id = scene.alloc_id();
        let mut b = Body::new(id, "m", Shape::Box { width: 0.6, height: 0.6 }, Vec2::new(3.0, 0.0));
        b.mass = 1.0;
        scene.bodies.push(b);

        let sid = scene.alloc_id();
        let k = 4.0 * std::f64::consts::PI * std::f64::consts::PI; // T = 2*pi*sqrt(1/k) = 1.0 s!
        scene.springs.push(Spring {
            id: sid,
            label: "k".into(),
            a: Anchor::World(Vec2::ZERO),
            b: Anchor::Body { body_id: id, local: Vec2::ZERO },
            k,
            rest_length: 2.0, // initial stretch dx = +1.0 m
            damping: 0.0,
            tension_only: false,
            color: [220, 120, 30],
        });

        let initial_e = 0.5 * k * 1.0 * 1.0;
        let tel = run_for(&mut scene, 1.0); // one full period -> back to x = 3.0!
        let b = scene.body(id).unwrap();
        assert!((b.pos.x - 3.0).abs() < 0.03, "after 1 period x={}", b.pos.x);
        let final_e = tel.total_ek + tel.total_ep_elastic;
        assert!(
            ((final_e - initial_e) / initial_e).abs() < 0.01,
            "energy drift: init={initial_e}, final={final_e}"
        );
    }

    #[test]
    fn inclined_plane_frictionless_and_with_friction() {
        // 30-degree ramp: sin(30)=0.5, cos(30)=0.866025, tan(30)=0.57735
        let angle = 30.0_f64.to_radians();
        let base = 10.0;
        let height = base * angle.tan();

        // Case A: static friction holds block dead still (mu_s = 0.70 > tan(30)=0.577)
        let mut s_static = Scene::default();
        s_static.settings.gravity = 10.0;
        let rid = s_static.alloc_id();
        let mut ramp = Body::new(rid, "Ramp", Shape::Ramp { base, height, flip: false }, Vec2::new(0.0, height / 3.0));
        ramp.mu_s = 0.70;
        ramp.mu_k = 0.60;
        s_static.bodies.push(ramp);

        // Place block flush on the hypotenuse (from (-b/3, 2h/3) to (2b/3, -h/3), midpoint (b/6, h/6) in local).
        let ramp_ref = &s_static.bodies[0];
        let slope_mid = ramp_ref.local_to_world(Vec2::new(base / 6.0, height / 6.0));
        let slope_normal = Vec2::new(angle.sin(), angle.cos());
        let bid = s_static.alloc_id();
        let mut blk = Body::new(
            bid,
            "m",
            Shape::Box { width: 1.0, height: 0.6 },
            slope_mid + slope_normal * 0.30,
        );
        blk.angle = -angle;
        blk.mass = 2.0;
        blk.mu_s = 0.70;
        blk.mu_k = 0.60;
        s_static.bodies.push(blk);

        let start_pos = s_static.body(bid).unwrap().pos;
        run_for(&mut s_static, 0.8);
        let end_b = s_static.body(bid).unwrap();
        assert!(
            end_b.pos.distance(start_pos) < 0.01,
            "static block crept: dist={}",
            end_b.pos.distance(start_pos)
        );

        // Case B: sliding with kinetic friction mu_k = 0.20 -> a = g*(sin30 - 0.2*cos30) = 3.26795 m/s^2
        let mut s_slide = s_static.clone();
        for b in &mut s_slide.bodies {
            b.mu_s = 0.25;
            b.mu_k = 0.20;
        }
        let tel = run_for(&mut s_slide, 0.6);
        let expected_a = 10.0 * (angle.sin() - 0.20 * angle.cos());
        let expected_n = 2.0 * 10.0 * angle.cos();
        let bt = tel.bodies.get(&bid).unwrap();
        let b = s_slide.body(bid).unwrap();
        let speed = b.vel.length();
        let expected_v = expected_a * 0.6;
        assert!(
            (speed - expected_v).abs() < 0.08,
            "speed={speed}, expected={expected_v}"
        );
        assert!(
            (bt.normal.length() - expected_n).abs() < 0.3,
            "N={}, expected={expected_n}",
            bt.normal.length()
        );
    }

    #[test]
    fn atwood_machine_matches_analytical_acceleration_and_tension() {
        let mut scene = Scene::default();
        scene.settings.gravity = 10.0;

        let pid = scene.alloc_id();
        let pulley = Body::new(pid, "P", Shape::Pulley { radius: 0.5 }, Vec2::new(0.0, 6.0));
        scene.bodies.push(pulley);

        let m1_id = scene.alloc_id();
        let mut m1 = Body::new(m1_id, "m1", Shape::Box { width: 0.8, height: 0.8 }, Vec2::new(-0.5, 3.0));
        m1.mass = 2.0;
        m1.lock_rotation = true;
        scene.bodies.push(m1);

        let m2_id = scene.alloc_id();
        let mut m2 = Body::new(m2_id, "m2", Shape::Box { width: 0.8, height: 0.8 }, Vec2::new(0.5, 3.0));
        m2.mass = 3.0;
        m2.lock_rotation = true;
        scene.bodies.push(m2);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "T".into(),
            a: Anchor::Body { body_id: m1_id, local: Vec2::new(0.0, 0.4) },
            b: Anchor::Body { body_id: m2_id, local: Vec2::new(0.0, 0.4) },
            pulleys: vec![PulleyWaypoint { body_id: pid, side: -1.0 }],
            length: 0.0,
            color: [70, 70, 75],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let tel = run_for(&mut scene, 0.5);
        // Analytical: a = g*(m2-m1)/(m1+m2) = 10*(1/5) = 2.0 m/s^2
        // T = 2*m1*m2*g/(m1+m2) = 24.0 N
        let v1 = scene.body(m1_id).unwrap().vel.y;
        let v2 = scene.body(m2_id).unwrap().vel.y;
        let tension = tel.cables.get(&cid).unwrap().tension;
        assert!((v1 - 1.0).abs() < 0.04, "v1={v1}, expected=+1.0");
        assert!((v2 - (-1.0)).abs() < 0.04, "v2={v2}, expected=-1.0");
        assert!((tension - 24.0).abs() < 0.3, "T={tension}, expected=24.0");
    }

    #[test]
    fn movable_pulley_mechanical_advantage_two_to_one() {
        let mut scene = Scene::default();
        scene.settings.gravity = 10.0;

        // Movable pulley (mass 4 kg) at (0, 2), fixed pulley at (1, 6), counterweight (mass 1 kg) at (1.5, 3).
        let mp_id = scene.alloc_id();
        let mut mp = Body::new(mp_id, "Pm", Shape::Pulley { radius: 0.5 }, Vec2::new(0.0, 2.0));
        mp.is_static = false;
        mp.mass = 4.0;
        mp.lock_rotation = true;
        scene.bodies.push(mp);

        let fp_id = scene.alloc_id();
        let fp = Body::new(fp_id, "Pf", Shape::Pulley { radius: 0.5 }, Vec2::new(1.0, 6.0));
        scene.bodies.push(fp);

        let cw_id = scene.alloc_id();
        let mut cw = Body::new(cw_id, "m", Shape::Box { width: 0.6, height: 0.6 }, Vec2::new(1.5, 3.0));
        cw.mass = 1.0;
        cw.lock_rotation = true;
        scene.bodies.push(cw);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "T".into(),
            a: Anchor::World(Vec2::new(-0.5, 6.0)),
            b: Anchor::Body { body_id: cw_id, local: Vec2::new(0.0, 0.3) },
            pulleys: vec![
                PulleyWaypoint { body_id: mp_id, side: 1.0 },
                PulleyWaypoint { body_id: fp_id, side: -1.0 },
            ],
            length: 0.0,
            color: [70, 70, 75],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let tel = run_for(&mut scene, 0.4);
        // Analytical: a_p = g*(mp - 2*m)/(mp + 4*m) = 10*(4-2)/(4+4) = 2.5 m/s^2 down
        // a_cw = 2*a_p = 5.0 m/s^2 up; T = m*(g + a_cw) = 15.0 N
        let vp = scene.body(mp_id).unwrap().vel.y;
        let vcw = scene.body(cw_id).unwrap().vel.y;
        let tension = tel.cables.get(&cid).unwrap().tension;
        assert!((vp - (-1.0)).abs() < 0.06, "vp={vp}, expected=-1.0");
        assert!((vcw - 2.0).abs() < 0.08, "vcw={vcw}, expected=+2.0");
        assert!((tension - 15.0).abs() < 0.4, "T={tension}, expected=15.0");
    }

    #[test]
    fn elastic_head_on_collision_transfers_momentum() {
        let mut scene = Scene::default();
        scene.settings.gravity = 0.0;

        let a_id = scene.alloc_id();
        let mut a = Body::new(a_id, "A", Shape::Circle { radius: 0.5 }, Vec2::new(-2.0, 0.0));
        a.mass = 1.0;
        a.vel = Vec2::new(4.0, 0.0);
        a.restitution = 1.0;
        a.mu_s = 0.0;
        a.mu_k = 0.0;
        scene.bodies.push(a);

        let b_id = scene.alloc_id();
        let mut b = Body::new(b_id, "B", Shape::Circle { radius: 0.5 }, Vec2::new(0.0, 0.0));
        b.mass = 1.0;
        b.restitution = 1.0;
        b.mu_s = 0.0;
        b.mu_k = 0.0;
        scene.bodies.push(b);

        run_for(&mut scene, 0.5);
        let va = scene.body(a_id).unwrap().vel.x;
        let vb = scene.body(b_id).unwrap().vel.x;
        assert!(va.abs() < 0.1, "va={va}, expected ~0");
        assert!((vb - 4.0).abs() < 0.1, "vb={vb}, expected ~4");
    }

    #[test]
    fn simple_pendulum_rod_period() {
        let mut scene = Scene::default();
        scene.settings.gravity = 9.81;
        let length = 2.0;
        let theta0 = 10.0_f64.to_radians();
        let bid = scene.alloc_id();
        let mut bob = Body::new(
            bid,
            "bob",
            Shape::Circle { radius: 0.25 },
            Vec2::new(length * theta0.sin(), -length * theta0.cos()),
        );
        bob.mass = 1.0;
        scene.bodies.push(bob);

        let rid = scene.alloc_id();
        scene.rods.push(Rod {
            id: rid,
            label: "L".into(),
            a: Anchor::World(Vec2::ZERO),
            b: Anchor::Body { body_id: bid, local: Vec2::ZERO },
            length,
            color: [60, 60, 70],
        });

        // Half-period T/2 = pi * sqrt(L/g) = 1.4188 s -> bob reaches -x side.
        let half_t = std::f64::consts::PI * (length / 9.81_f64).sqrt();
        run_for(&mut scene, half_t);
        let pos = scene.body(bid).unwrap().pos;
        let expected_x = -length * theta0.sin();
        assert!(
            (pos.x - expected_x).abs() < 0.04,
            "x={}, expected={expected_x}",
            pos.x
        );
    }

    #[test]
    fn cable_over_pulley_does_not_explode_when_block_touches_pulley() {
        let mut scene = crate::presets::build_preset(crate::presets::PresetId::InclinedPlanePulley);
        let mut tel = SimTelemetry::default();
        // Run 6 full seconds so m1 slides all the way up and impacts the pulley wheel.
        for _ in 0..360 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        for b in &scene.bodies {
            assert!(b.pos.is_finite() && b.vel.is_finite(), "non-finite body {}", b.label);
            assert!(
                b.pos.length() < 30.0 && b.vel.length() < 15.0,
                "body {} exploded on pulley contact: pos={:?} vel={:?}",
                b.label,
                b.pos,
                b.vel
            );
        }

        // Also test geometry continuity when an anchor crosses inside the pulley radius directly.
        let mut gscene = Scene::default();
        let pid = gscene.alloc_id();
        let pulley = Body::new(pid, "P", Shape::Pulley { radius: 0.5 }, Vec2::new(0.0, 5.0));
        gscene.bodies.push(pulley);
        let mut prev_len: Option<f64> = None;
        for step in 0..40 {
            let x = -2.0 + step as f64 * 0.06;
            let cable = Cable {
                id: 99,
                label: "T".into(),
                a: Anchor::World(Vec2::new(x, 4.9)),
                b: Anchor::World(Vec2::new(0.5, 2.0)),
                pulleys: vec![PulleyWaypoint { body_id: pid, side: -1.0 }],
                length: 6.0,
                color: [0, 0, 0],
            };
            let geom = compute_cable_geometry(&gscene, &cable).unwrap();
            assert!(geom.length.is_finite() && geom.grad_a.is_finite() && geom.grad_b.is_finite());
            if let Some(pl) = prev_len {
                assert!(
                    (geom.length - pl).abs() < 0.8,
                    "discontinuous cable length jump at x={x}: {pl} -> {}",
                    geom.length
                );
            }
            prev_len = Some(geom.length);
        }
    }
}
