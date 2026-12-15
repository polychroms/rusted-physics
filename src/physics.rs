use crate::circuit::{
    solve_schematic, CircuitEvalTelemetry, ExternalPortInput, ExternalPortLoad,
};
use crate::collision::{detect_contacts, Contact};
use crate::math::{cross_scalar_vec, Vec2};
use crate::model::{
    polygon_signed_area, Anchor, Belt, BeltTelemetry, Body, BodyTelemetry, Cable, CableTelemetry,
    CircuitInSource, DrivenCableState, DrivenPulleyArc, ElectricDeviceKind,
    ElectricDeviceTelemetry, PinTelemetry, RodTelemetry, Scene, Shape, SimTelemetry,
    SpringTelemetry,
};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone)]
pub struct PulleyContactGrad {
    pub body_idx: usize,
    pub grad_center: Vec2,
    pub in_dir: Vec2,
    pub out_dir: Vec2,
    pub side: f64,
    pub radius: f64,
    pub arc_length: f64,
    pub theta_in: f64,
    pub theta_out: f64,
}

#[derive(Debug, Clone)]
pub struct CableGeometry {
    pub length: f64,
    pub grad_a: Vec2,
    pub grad_b: Vec2,
    pub pulley_grads: Vec<PulleyContactGrad>,
    pub seg_lengths: Vec<f64>,
    pub path_points: Vec<Vec2>,
}

#[derive(Debug, Clone)]
pub struct BeltGeometry {
    pub length: f64,
    pub path_points: Vec<Vec2>,
}

/// Default wrap side (`+1.0` CCW or `-1.0` CW) so newly drafted closed belt loops hug the exterior.
pub fn default_belt_wrap_side(centers: &[Vec2]) -> f64 {
    if centers.len() < 3 || polygon_signed_area(centers) >= 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// Computes exact closed-loop tangent-arc geometry for `X >= 2` sheaves `(center, radius, side)`.
pub fn compute_belt_geometry_from_sheaves(sheaves: &[(Vec2, f64, f64)]) -> Option<BeltGeometry> {
    let m = sheaves.len();
    if m < 2 {
        return None;
    }

    let mut r_in = vec![Vec2::Y; m];
    let mut r_out = vec![Vec2::Y; m];

    for k in 0..m {
        let next = (k + 1) % m;
        let (c1, r1_raw, s1_raw) = sheaves[k];
        let (c2, r2_raw, s2_raw) = sheaves[next];
        let r1 = r1_raw.max(0.05);
        let r2 = r2_raw.max(0.05);
        let s1 = if s1_raw >= 0.0 { 1.0 } else { -1.0 };
        let s2 = if s2_raw >= 0.0 { 1.0 } else { -1.0 };

        let diff = c2 - c1;
        let d = diff.length();
        if d < 1e-6 {
            r_out[k] = Vec2::Y;
            r_in[next] = Vec2::Y;
            continue;
        }
        let e_hat = diff / d;
        if s1 * s2 > 0.0 {
            let cos_a = ((r1 - r2) / d).clamp(-1.0, 1.0);
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let rad_dir = e_hat * cos_a - e_hat.perp() * (s1 * sin_a);
            r_out[k] = rad_dir;
            r_in[next] = rad_dir;
        } else {
            let cos_a = ((r1 + r2) / d).clamp(-1.0, 1.0);
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let rad_dir = e_hat * cos_a - e_hat.perp() * (s1 * sin_a);
            r_out[k] = rad_dir;
            r_in[next] = -rad_dir;
        }
    }

    let tau = std::f64::consts::TAU;
    let mut total_length = 0.0;
    let mut path_points = Vec::with_capacity(m * 16 + 1);

    for k in 0..m {
        let (ck, rk_raw, sk_raw) = sheaves[k];
        let rk = rk_raw.max(0.05);
        let sk = if sk_raw >= 0.0 { 1.0 } else { -1.0 };
        let theta_in = r_in[k].angle();
        let theta_out = r_out[k].angle();
        let raw_arc = if sk > 0.0 {
            (theta_out - theta_in).rem_euclid(tau)
        } else {
            (theta_in - theta_out).rem_euclid(tau)
        };
        let arc_angle = if raw_arc > tau - 1e-4 { 0.0 } else { raw_arc };
        total_length += rk * arc_angle;

        if arc_angle > 1e-4 {
            let arc_steps = ((arc_angle / 0.22).ceil() as usize).clamp(2, 32);
            for s in 0..=arc_steps {
                let frac = s as f64 / arc_steps as f64;
                let ang = theta_in + sk * arc_angle * frac;
                path_points.push(ck + Vec2::from_angle(ang) * rk);
            }
        } else {
            path_points.push(ck + r_in[k] * rk);
        }

        let next = (k + 1) % m;
        let (cn, rn_raw, _) = sheaves[next];
        let rn = rn_raw.max(0.05);
        let t_out = ck + r_out[k] * rk;
        let t_in_next = cn + r_in[next] * rn;
        total_length += t_out.distance(t_in_next);
    }

    if let Some(&first) = path_points.first() {
        path_points.push(first);
    }

    Some(BeltGeometry {
        length: total_length,
        path_points,
    })
}

/// Computes exact closed-loop geometry for a `Belt` over its `BeltConnector`s.
pub fn compute_belt_geometry(scene: &Scene, belt: &Belt) -> Option<BeltGeometry> {
    if belt.nodes.len() < 2 {
        return None;
    }
    let mut sheaves = Vec::with_capacity(belt.nodes.len());
    for node in &belt.nodes {
        let conn = scene.belt_connector(node.connector_id)?;
        sheaves.push((conn.world_pos(scene), conn.radius, node.side));
    }
    compute_belt_geometry_from_sheaves(&sheaves)
}

/// Computes analytical projectile preview points `(points, apex, range_impact)` for a body
/// at `t = 0` under gravity `g` and linear air drag `drag`.
pub fn compute_projectile_preview(
    pos0: Vec2,
    vel0: Vec2,
    g: f64,
    drag: f64,
    ground_y: f64,
) -> (Vec<Vec2>, Vec2, Option<Vec2>) {
    let mut pts = Vec::with_capacity(96);
    pts.push(pos0);
    if vel0.length_sq() < 1e-4 || g <= 1e-6 {
        return (pts, pos0, None);
    }
    let dt = 0.025;
    let mut p = pos0;
    let mut v = vel0;
    let mut apex = pos0;
    let mut impact = None;
    let d_coeff = drag.max(0.0);
    for _ in 0..320 {
        let prev_p = p;
        let prev_v = v;
        let a0 = Vec2::new(0.0, -g) - prev_v * d_coeff;
        let v_mid = prev_v + a0 * (0.5 * dt);
        let a_mid = Vec2::new(0.0, -g) - v_mid * d_coeff;
        v = prev_v + a_mid * dt;
        p = prev_p + (prev_v + v) * (0.5 * dt);

        if prev_v.y > 0.0 && v.y <= 0.0 {
            let sub = (prev_v.y / (prev_v.y - v.y).max(1e-9)).clamp(0.0, 1.0) * dt;
            let p_apex = prev_p + prev_v * sub + a0 * (0.5 * sub * sub);
            if p_apex.y > apex.y {
                apex = p_apex;
            }
        }
        if p.y > apex.y {
            apex = p;
        }
        if p.y <= ground_y && prev_p.y > ground_y {
            let frac = ((prev_p.y - ground_y) / (prev_p.y - p.y).max(1e-9)).clamp(0.0, 1.0);
            let hit = prev_p + (p - prev_p) * frac;
            pts.push(hit);
            impact = Some(hit);
            break;
        }
        pts.push(p);
    }
    (pts, apex, impact)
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
            seg_lengths: vec![len],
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
        if !pw.wrapped {
            continue;
        }
        let idx = scene.body_index(pw.body_id)?;
        let b = &scene.bodies[idx];
        let radius = match &b.shape {
            Shape::Pulley { radius } | Shape::Circle { radius } => *radius,
            _ => b.shape.bounding_radius() * 0.5,
        };
        plist.push(PulleyInfo {
            body_idx: idx,
            center: b.pos,
            radius: radius.max(0.05),
            side: if pw.side >= 0.0 { 1.0 } else { -1.0 },
        });
    }

    if plist.is_empty() {
        let diff = p_a - p_b;
        let len = diff.length();
        let dir = if len > 1e-12 { diff / len } else { Vec2::X };
        return Some(CableGeometry {
            length: len,
            grad_a: dir,
            grad_b: -dir,
            pulley_grads: Vec::new(),
            seg_lengths: vec![len],
            path_points: vec![p_a, p_b],
        });
    }

    let m = plist.len();
    let mut r_in = vec![Vec2::Y; m];
    let mut r_out = vec![Vec2::Y; m];

    // Entry tangent from p_a to pulley 0.
    let mut a_inside = false;
    {
        let p0 = &plist[0];
        let u = p_a - p0.center;
        let d = u.length();
        if d <= p0.radius + 1e-4 {
            a_inside = true;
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
    let mut b_inside = false;
    {
        let pm = &plist[m - 1];
        let v = p_b - pm.center;
        let d = v.length();
        if d <= pm.radius + 1e-4 {
            b_inside = true;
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
            let cos_a = ((p1.radius - p2.radius) / d).clamp(-1.0, 1.0);
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let rad_dir = e_hat * cos_a - e_hat.perp() * (p1.side * sin_a);
            r_out[k] = rad_dir;
            r_in[k + 1] = rad_dir;
        } else {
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

    let da_center = (p_a - plist[0].center).length();
    let db_center = (p_b - plist[m - 1].center).length();
    let t0_in = plist[0].center + r_in[0] * plist[0].radius;
    let seg_first = p_a - t0_in;
    let len_first = if a_inside { 0.0 } else { seg_first.length() };
    total_length += len_first;
    let grad_a = if !a_inside && len_first > 1e-5 {
        seg_first / len_first
    } else {
        -(r_in[0].perp() * plist[0].side)
    };

    let mut pulley_in_dir = vec![Vec2::ZERO; m];
    let mut pulley_out_dir = vec![Vec2::ZERO; m];
    let mut pulley_arc_lens = vec![0.0; m];
    let mut seg_lengths = vec![0.0; m + 1];
    seg_lengths[0] = len_first;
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
        let arc_angle = if (k == 0 && a_inside) || (k + 1 == m && b_inside) {
            let inside_t = if k == 0 && a_inside {
                (da_center / pk.radius).clamp(0.0, 1.0)
            } else {
                (db_center / pk.radius).clamp(0.0, 1.0)
            };
            inside_t * raw_arc.min(tau - raw_arc)
        } else if raw_arc > 1.7 * std::f64::consts::PI {
            0.0
        } else {
            raw_arc
        };
        let arc_len = pk.radius * arc_angle;
        pulley_arc_lens[k] = arc_len;
        total_length += arc_len;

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
            seg_lengths[k + 1] = seg_len;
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
    let len_last = if b_inside { 0.0 } else { seg_last.length() };
    seg_lengths[m] = len_last;
    total_length += len_last;
    let grad_b = if !b_inside && len_last > 1e-5 {
        seg_last / len_last
    } else {
        r_out[m - 1].perp() * plist[m - 1].side
    };
    pulley_out_dir[m - 1] = grad_b;
    path_points.push(p_b);

    let pulley_grads = (0..m)
        .map(|k| PulleyContactGrad {
            body_idx: plist[k].body_idx,
            grad_center: -(pulley_in_dir[k] + pulley_out_dir[k]),
            in_dir: pulley_in_dir[k],
            out_dir: pulley_out_dir[k],
            side: plist[k].side,
            radius: plist[k].radius,
            arc_length: pulley_arc_lens[k],
            theta_in: r_in[k].angle(),
            theta_out: r_out[k].angle(),
        })
        .collect();

    Some(CableGeometry {
        length: total_length,
        grad_a,
        grad_b,
        pulley_grads,
        seg_lengths,
        path_points,
    })
}

fn pin_motor_omega(scene: &Scene, id_map: &HashMap<u64, usize>, pin_id: u64) -> f64 {
    let Some(pin) = scene.pins.iter().find(|p| p.id == pin_id) else {
        return 0.0;
    };
    let idx_a = match pin.a {
        Anchor::Body { body_id, .. } => id_map.get(&body_id).copied(),
        Anchor::World(_) => None,
    };
    let idx_b = match pin.b {
        Anchor::Body { body_id, .. } => id_map.get(&body_id).copied(),
        Anchor::World(_) => None,
    };
    let inv_ia = idx_a.map(|i| scene.bodies[i].inv_inertia()).unwrap_or(0.0);
    let inv_ib = idx_b.map(|i| scene.bodies[i].inv_inertia()).unwrap_or(0.0);
    let wa = idx_a.map(|i| scene.bodies[i].omega).unwrap_or(0.0);
    let wb = idx_b.map(|i| scene.bodies[i].omega).unwrap_or(0.0);
    if idx_a.is_none() || inv_ia == 0.0 {
        wb
    } else if idx_b.is_none() || inv_ib == 0.0 {
        wa
    } else {
        wb - wa
    }
}

fn pin_relative_omega(scene: &Scene, id_map: &HashMap<u64, usize>, pin_id: u64) -> f64 {
    let Some(pin) = scene.pins.iter().find(|p| p.id == pin_id) else {
        return 0.0;
    };
    let wa = match pin.a {
        Anchor::Body { body_id, .. } => id_map.get(&body_id).map(|&i| scene.bodies[i].omega).unwrap_or(0.0),
        Anchor::World(_) => 0.0,
    };
    let wb = match pin.b {
        Anchor::Body { body_id, .. } => id_map.get(&body_id).map(|&i| scene.bodies[i].omega).unwrap_or(0.0),
        Anchor::World(_) => 0.0,
    };
    wb - wa
}

fn light_intensity_at(
    scene: &Scene,
    dev_tel: &HashMap<u64, ElectricDeviceTelemetry>,
    pos: Vec2,
) -> f64 {
    let mut illum = 0.0;
    for dev in &scene.electric_devices {
        if dev.kind != ElectricDeviceKind::Light {
            continue;
        }
        let dpos = dev.world_pos(scene);
        let dist = dpos.distance(pos);
        if dist <= dev.range.max(0.5) {
            let p = dev_tel.get(&dev.id).map(|t| t.power).unwrap_or(0.0);
            illum += (p * dev.strength) / (12.0 * (1.0 + 0.12 * dist * dist));
        }
    }
    illum
}

struct ElectricalStepResult {
    circuit_tels: HashMap<u64, CircuitEvalTelemetry>,
    dev_tels: HashMap<u64, ElectricDeviceTelemetry>,
    motor_drives: Vec<(u64, f64, f64)>,
    gen_brakes: Vec<(u64, f64)>,
}

fn evaluate_electrical_step(
    scene: &mut Scene,
    id_map: &HashMap<u64, usize>,
    contacted_bodies: &HashSet<u64>,
    prev_dev_tel: &HashMap<u64, ElectricDeviceTelemetry>,
    dt: f64,
    mutate_state: bool,
) -> ElectricalStepResult {
    let mut circuit_tels = HashMap::with_capacity(scene.circuits.len());
    let mut port_outputs: HashMap<(u64, u64), (f64, f64)> = HashMap::new();
    let mut gen_brakes: Vec<(u64, f64)> = Vec::new();

    if scene.circuits.is_empty() && scene.electric_devices.is_empty() {
        return ElectricalStepResult {
            circuit_tels,
            dev_tels: HashMap::new(),
            motor_drives: Vec::new(),
            gen_brakes,
        };
    }

    // Precompute motor back-EMFs, external dynamo EMFs, and combine parallel load conductances per output port.
    let mut dev_back_emfs: HashMap<u64, f64> = HashMap::with_capacity(scene.electric_devices.len());
    let mut loads_by_port: HashMap<(u64, u64), (f64, f64)> = HashMap::new(); // (sum_g, sum_g_eb)
    // Dynamo id -> (v_oc, r_int, body_id, omega, max_tau)
    let mut dynamo_info: HashMap<u64, (f64, f64, Option<u64>, f64, f64)> = HashMap::new();
    for dev in &scene.electric_devices {
        if dev.kind == ElectricDeviceKind::Dynamo {
            let (omega, body_id) = if let Some(pid) = dev.target_pin_id {
                let w = pin_relative_omega(scene, id_map, pid);
                let bid = scene.pins.iter().find(|p| p.id == pid).and_then(|pin| {
                    match (pin.a, pin.b) {
                        (Anchor::Body { body_id: b, .. }, _)
                        | (_, Anchor::Body { body_id: b, .. }) => Some(b),
                        _ => None,
                    }
                });
                (w, bid)
            } else if let Some((bid, _)) = dev.mounted_body {
                let w = id_map.get(&bid).map(|&i| scene.bodies[i].omega).unwrap_or(0.0);
                (w, Some(bid))
            } else {
                (0.0, None)
            };
            let v_oc = dev.kv.abs() * omega.abs();
            let r_int = dev.resistance.max(0.1);
            let max_tau = dev.strength.max(0.1);
            dynamo_info.insert(dev.id, (v_oc, r_int, body_id, omega, max_tau));
            continue;
        }
        let eb = if dev.kind == ElectricDeviceKind::Motor {
            if let Some(pid) = dev.target_pin_id {
                if dev.kv.abs() > 1e-6 {
                    pin_motor_omega(scene, id_map, pid) / dev.kv
                } else {
                    0.0
                }
            } else {
                0.0
            }
        } else {
            0.0
        };
        dev_back_emfs.insert(dev.id, eb);
        if let (Some(cid), Some(pid)) = (dev.source_circuit_id, dev.source_port_id) {
            let g = 1.0 / dev.resistance.max(0.2);
            let entry = loads_by_port.entry((cid, pid)).or_insert((0.0, 0.0));
            entry.0 += g;
            entry.1 += g * eb;
        }
    }

    // Read external sensor inputs & snapshot schematic when `mutate_state == false`.
    struct DynamoBinding {
        port_id: u64,
        dynamo_id: Option<u64>,
        body_id: Option<u64>,
        max_tau: f64,
    }
    let n_circ = scene.circuits.len();
    let mut resolved_inputs: Vec<HashMap<u64, ExternalPortInput>> = Vec::with_capacity(n_circ);
    let mut dyn_bindings: Vec<Vec<DynamoBinding>> = Vec::with_capacity(n_circ);
    for cm in &scene.circuits {
        let cm_pos = cm.world_center(scene);
        let light = light_intensity_at(scene, prev_dev_tel, cm_pos);
        let mut ext_in = HashMap::new();
        let mut d_list = Vec::new();
        for (port_id, _name, _mode) in cm.input_ports() {
            let mut input = ExternalPortInput {
                linked: false,
                omega: 0.0,
                light,
                trigger: false,
                ext_voltage: None,
                ext_resistance: None,
            };
            if let Some(src) = cm.link_for(port_id) {
                input.linked = true;
                match src {
                    CircuitInSource::Dynamo(did) => {
                        if let Some(&(v_oc, r_int, bid, omega, max_tau)) = dynamo_info.get(&did) {
                            input.omega = omega;
                            input.ext_voltage = Some(v_oc);
                            input.ext_resistance = Some(r_int);
                            d_list.push(DynamoBinding {
                                port_id,
                                dynamo_id: Some(did),
                                body_id: bid,
                                max_tau,
                            });
                        }
                    }
                    CircuitInSource::BodySpin(bid) => {
                        if let Some(&idx) = id_map.get(&bid) {
                            input.omega = scene.bodies[idx].omega;
                            d_list.push(DynamoBinding {
                                port_id,
                                dynamo_id: None,
                                body_id: Some(bid),
                                max_tau: 35.0,
                            });
                        }
                    }
                    CircuitInSource::PinSpin(pid) => {
                        input.omega = pin_relative_omega(scene, id_map, pid);
                        if let Some(pin) = scene.pins.iter().find(|p| p.id == pid) {
                            let target_bid = match (pin.a, pin.b) {
                                (_, Anchor::Body { body_id: b, .. })
                                | (Anchor::Body { body_id: b, .. }, _) => Some(b),
                                _ => None,
                            };
                            if let Some(bid) = target_bid {
                                d_list.push(DynamoBinding {
                                    port_id,
                                    dynamo_id: None,
                                    body_id: Some(bid),
                                    max_tau: 35.0,
                                });
                            }
                        }
                    }
                    CircuitInSource::LightLevel => {
                        input.light = light;
                    }
                    CircuitInSource::BodyContact(bid) => {
                        input.trigger = contacted_bodies.contains(&bid);
                    }
                }
            }
            ext_in.insert(port_id, input);
        }
        resolved_inputs.push(ext_in);
        dyn_bindings.push(d_list);
    }

    let mut dynamo_loads: HashMap<u64, (f64, f64, f64)> = HashMap::new(); // (v_term, i_sum, p_sum)
    for (idx, cm) in scene.circuits.iter_mut().enumerate() {
        let mut ext_loads = HashMap::new();
        for (&(cid, pid), &(sum_g, sum_g_eb)) in &loads_by_port {
            if cid == cm.id && sum_g > 1e-9 {
                ext_loads.insert(
                    pid,
                    ExternalPortLoad {
                        resistance: 1.0 / sum_g,
                        back_emf: sum_g_eb / sum_g,
                    },
                );
            }
        }
        let tel = if mutate_state {
            solve_schematic(&mut cm.schematic, &resolved_inputs[idx], &ext_loads, dt)
        } else {
            let mut copy = cm.schematic.clone();
            solve_schematic(&mut copy, &resolved_inputs[idx], &ext_loads, dt)
        };
        for out in &tel.outputs {
            port_outputs.insert((cm.id, out.comp_id), (out.voltage, out.current));
        }
        for db in &dyn_bindings[idx] {
            if let Some(&(v_term, i_gen, p_gen)) = tel.comp_readings.get(&db.port_id) {
                if let Some(did) = db.dynamo_id {
                    let e = dynamo_loads.entry(did).or_insert((v_term, 0.0, 0.0));
                    e.0 = v_term;
                    e.1 += i_gen;
                    e.2 += p_gen;
                }
                if let Some(bid) = db.body_id {
                    if let Some(&b_idx) = id_map.get(&bid) {
                        let bw = scene.bodies[b_idx].omega;
                        if bw.abs() > 1e-2 && i_gen > 0.0 && p_gen > 1e-4 {
                            let tau = -bw.signum() * (p_gen / bw.abs()).min(db.max_tau);
                            gen_brakes.push((bid, tau));
                        }
                    }
                }
            }
        }
        circuit_tels.insert(cm.id, tel);
    }

    let mut dev_tels = HashMap::with_capacity(scene.electric_devices.len());
    let mut motor_drives: Vec<(u64, f64, f64)> = Vec::new();
    for dev in &scene.electric_devices {
        if dev.kind == ElectricDeviceKind::Dynamo {
            let (v_oc, _, _, omega, _) = dynamo_info
                .get(&dev.id)
                .copied()
                .unwrap_or((0.0, 0.5, None, 0.0, 35.0));
            let (v, i, power) = dynamo_loads
                .get(&dev.id)
                .copied()
                .unwrap_or((v_oc, 0.0, 0.0));
            dev_tels.insert(
                dev.id,
                ElectricDeviceTelemetry {
                    voltage: v,
                    current: i,
                    power,
                    output_value: omega.abs(),
                },
            );
            continue;
        }
        let v = match (dev.source_circuit_id, dev.source_port_id) {
            (Some(cid), Some(pid)) => port_outputs.get(&(cid, pid)).map(|&(v, _)| v).unwrap_or(0.0),
            _ => 0.0,
        };
        let eb = dev_back_emfs.get(&dev.id).copied().unwrap_or(0.0);
        let r = dev.resistance.max(0.2);
        let i = (v - eb) / r;
        let power = (v * i).abs();
        let output_value = match dev.kind {
            ElectricDeviceKind::Motor => {
                let target_w = dev.kv * v;
                let max_tau = (i.abs() * dev.strength).min(2000.0);
                if let Some(pid) = dev.target_pin_id {
                    if v.abs() > 0.05 && max_tau > 1e-4 {
                        motor_drives.push((pid, target_w, max_tau));
                    }
                }
                target_w
            }
            ElectricDeviceKind::Dynamo => 0.0,
            ElectricDeviceKind::Light => (power * dev.strength * 0.04).clamp(0.0, 2.0),
            ElectricDeviceKind::Pump => power * dev.strength,
            ElectricDeviceKind::Electromagnet => i.abs() * dev.strength,
        };
        dev_tels.insert(
            dev.id,
            ElectricDeviceTelemetry {
                voltage: v,
                current: i,
                power,
                output_value,
            },
        );
    }

    ElectricalStepResult {
        circuit_tels,
        dev_tels,
        motor_drives,
        gen_brakes,
    }
}

fn apply_electric_motor_impulse(
    bodies: &mut [Body],
    id_map: &HashMap<u64, usize>,
    pin: &crate::model::PinJoint,
    target_speed: f64,
    max_torque: f64,
    h: f64,
) -> f64 {
    if max_torque <= 0.0 {
        return 0.0;
    }
    let idx_a = match pin.a {
        Anchor::Body { body_id, .. } => id_map.get(&body_id).copied(),
        Anchor::World(_) => None,
    };
    let idx_b = match pin.b {
        Anchor::Body { body_id, .. } => id_map.get(&body_id).copied(),
        Anchor::World(_) => None,
    };
    let inv_ia = idx_a.map(|i| bodies[i].inv_inertia()).unwrap_or(0.0);
    let inv_ib = idx_b.map(|i| bodies[i].inv_inertia()).unwrap_or(0.0);
    let inv_i_sum = inv_ia + inv_ib;
    if inv_i_sum < 1e-12 {
        return 0.0;
    }
    let wa = idx_a.map(|i| bodies[i].omega).unwrap_or(0.0);
    let wb = idx_b.map(|i| bodies[i].omega).unwrap_or(0.0);
    let rel_err = if idx_a.is_none() || inv_ia == 0.0 {
        target_speed - wb
    } else if idx_b.is_none() || inv_ib == 0.0 {
        target_speed - wa
    } else {
        target_speed - (wb - wa)
    };
    let max_ang_imp = max_torque * h;
    let ang_imp = (rel_err / inv_i_sum).clamp(-max_ang_imp, max_ang_imp);
    if idx_a.is_none() || inv_ia == 0.0 {
        if let Some(ib) = idx_b {
            bodies[ib].omega += ang_imp * inv_ib;
        }
    } else if idx_b.is_none() || inv_ib == 0.0 {
        if let Some(ia) = idx_a {
            bodies[ia].omega += ang_imp * inv_ia;
        }
    } else {
        if let Some(ia) = idx_a {
            bodies[ia].omega -= ang_imp * inv_ia;
        }
        if let Some(ib) = idx_b {
            bodies[ib].omega += ang_imp * inv_ib;
        }
    }
    ang_imp / h
}

#[derive(Debug, Clone, Copy)]
pub struct WeightDecomposition {
    pub total: Vec2,
    pub normal: Vec2,
    pub tangential: Vec2,
    pub alpha_rad: f64,
}

#[inline]
fn update_slope_contact_normal(slot: &mut Option<Vec2>, n_up: Vec2) {
    if n_up.y <= 0.05 {
        return;
    }
    match *slot {
        None => *slot = Some(n_up),
        Some(cur) if n_up.y < 0.996 && (cur.y >= 0.996 || n_up.y < cur.y) => *slot = Some(n_up),
        _ => {}
    }
}

/// Resolves orthogonal weight decomposition `G = Gn + Gt` along a sloped support normal,
/// pendulum tether (`Rod` / `Cable`), or tilted body axis.
pub fn body_weight_decomposition(
    scene: &Scene,
    body: &Body,
    telemetry: &SimTelemetry,
) -> Option<WeightDecomposition> {
    if body.is_static || scene.settings.gravity.abs() <= 1e-6 {
        return None;
    }
    let g_vec = telemetry
        .bodies
        .get(&body.id)
        .map(|bt| bt.gravity)
        .filter(|v| v.length() > 0.1)
        .unwrap_or_else(|| Vec2::new(0.0, -body.mass * scene.settings.gravity));
    let g_mag = g_vec.length();
    if g_mag <= 0.1 {
        return None;
    }

    let c_dir = telemetry
        .bodies
        .get(&body.id)
        .and_then(|bt| bt.contact_normal_dir)
        .filter(|n| n.length_sq() > 0.25);

    let mut n_hat = if let Some(cn) = c_dir {
        if cn.y > 0.05 && cn.y.abs() < 0.996 {
            cn.normalized_or_zero()
        } else {
            return None;
        }
    } else if let Some(rod_up) = scene
        .rods
        .iter()
        .filter_map(|r| match (r.a, r.b) {
            (Anchor::Body { body_id, .. }, _) if body_id == body.id => {
                Some((scene.anchor_world(r.a)?, scene.anchor_world(r.b)?))
            }
            (_, Anchor::Body { body_id, .. }) if body_id == body.id => {
                Some((scene.anchor_world(r.b)?, scene.anchor_world(r.a)?))
            }
            _ => None,
        })
        .map(|(a, b)| (b - a).normalized_or_zero())
        .find(|d| d.y > 0.05 && d.y.abs() < 0.996)
    {
        rod_up
    } else if !matches!(
        body.shape,
        Shape::Circle { .. }
            | Shape::Wheel { .. }
            | Shape::Cogwheel { .. }
            | Shape::Pulley { .. }
    ) && body.angle.sin().abs() > 0.03
    {
        // Check body tilt before cables so a block resting on a ramp with a winch cable uses its surface frame.
        Vec2::new(-body.angle.sin(), body.angle.cos())
    } else {
        scene
            .cables
            .iter()
            .filter_map(|c| {
                let is_taut = telemetry.cables.get(&c.id).is_none_or(|ct| ct.is_taut);
                if !is_taut {
                    return None;
                }
                let a_is_body = matches!(c.a, Anchor::Body { body_id, .. } if body_id == body.id);
                let b_is_body = matches!(c.b, Anchor::Body { body_id, .. } if body_id == body.id);
                if !a_is_body && !b_is_body {
                    return None;
                }
                let geom = compute_cable_geometry(scene, c)?;
                Some(if a_is_body { -geom.grad_a } else { -geom.grad_b })
            })
            .find(|d| d.y > 0.05 && d.y.abs() < 0.996)?
    };

    if n_hat.length_sq() < 0.5 {
        return None;
    }
    if n_hat.dot(g_vec) > 0.0 {
        n_hat = -n_hat;
    }
    let gn = n_hat * g_vec.dot(n_hat);
    let gt = g_vec - gn;
    let alpha_rad = (gn.length() / g_mag).clamp(-1.0, 1.0).acos();
    if alpha_rad < 0.02 || gt.length() <= 0.05 {
        return None;
    }
    Some(WeightDecomposition {
        total: g_vec,
        normal: gn,
        tangential: gt,
        alpha_rad,
    })
}

/// Computes static preview telemetry when paused or after editing.
pub fn compute_static_telemetry(scene: &Scene, telemetry: &mut SimTelemetry) {
    let g = scene.settings.gravity;
    let sim_t = telemetry.sim_time;
    telemetry.bodies.clear();
    telemetry.springs.clear();
    telemetry.cables.clear();
    telemetry.cable_driven_states.clear();
    telemetry.belts.clear();
    telemetry.rods.clear();
    telemetry.pins.clear();
    telemetry.circuits.clear();
    telemetry.electric_devices.clear();

    let mut total_ek = 0.0;
    let mut total_ep_grav = 0.0;
    let mut total_ep_elastic = 0.0;

    let mut contacts = detect_contacts(&scene.bodies);
    let pinned_pairs: Vec<(u64, u64)> = scene
        .pins
        .iter()
        .filter_map(|p| match (p.a, p.b) {
            (Anchor::Body { body_id: a, .. }, Anchor::Body { body_id: b, .. }) => Some((a, b)),
            _ => None,
        })
        .collect();
    if !pinned_pairs.is_empty() {
        contacts.retain(|c| {
            let ida = scene.bodies[c.body_a].id;
            let idb = scene.bodies[c.body_b].id;
            !pinned_pairs
                .iter()
                .any(|&(x, y)| (x == ida && y == idb) || (x == idb && y == ida))
        });
    }
    let mut contact_dirs: HashMap<u64, Option<Vec2>> = HashMap::new();
    for c in &contacts {
        let id_a = scene.bodies[c.body_a].id;
        let id_b = scene.bodies[c.body_b].id;
        if !scene.bodies[c.body_a].is_static {
            update_slope_contact_normal(contact_dirs.entry(id_a).or_insert(None), -c.normal);
        }
        if !scene.bodies[c.body_b].is_static {
            update_slope_contact_normal(contact_dirs.entry(id_b).or_insert(None), c.normal);
        }
    }

    for b in &scene.bodies {
        let grav = if b.is_static {
            Vec2::ZERO
        } else {
            Vec2::new(0.0, -b.mass * g)
        };
        let mut buoy = Vec2::ZERO;
        if !b.is_static {
            for fz in &scene.fluids {
                let (sub_area, _) = fz.submerged_area_and_center(b);
                if sub_area > 1e-6 {
                    buoy.y += fz.density * sub_area * g;
                }
            }
        }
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
                buoyancy: buoy,
                contact_normal_dir: contact_dirs.get(&b.id).copied().flatten(),
                kinetic_energy: ek,
                potential_energy: ep,
                ..Default::default()
            },
        );
    }

    for f in &scene.forces {
        if let Some(b) = scene.body(f.body_id) {
            let fv = f.world_vector_at(b, sim_t);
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

    for belt in &scene.belts {
        if let Some(geom) = compute_belt_geometry(scene, belt) {
            telemetry.belts.insert(
                belt.id,
                BeltTelemetry {
                    current_length: geom.length,
                    belt_speed: 0.0,
                    tension: 0.0,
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
            bt.net = bt.gravity
                + bt.normal
                + bt.friction
                + bt.tension
                + bt.elastic
                + bt.applied
                + bt.buoyancy
                + bt.reaction;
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
    let preview_id_map: HashMap<u64, usize> = scene
        .bodies
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id, i))
        .collect();
    let preview_contacted: HashSet<u64> = contact_dirs.keys().copied().collect();
    let pass1 = evaluate_electrical_step(
        &mut scene.clone(),
        &preview_id_map,
        &preview_contacted,
        &HashMap::new(),
        1.0 / 60.0,
        false,
    );
    let pass2 = evaluate_electrical_step(
        &mut scene.clone(),
        &preview_id_map,
        &preview_contacted,
        &pass1.dev_tels,
        1.0 / 60.0,
        false,
    );
    telemetry.circuits = pass2.circuit_tels;
    telemetry.electric_devices = pass2.dev_tels;
    if telemetry.sim_time == 0.0 {
        telemetry.initial_total_energy = Some(telemetry.total_energy());
    }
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
fn anchor_world_and_idx(
    bodies: &[Body],
    id_map: &HashMap<u64, usize>,
    anchor: Anchor,
) -> Option<(Option<usize>, Vec2)> {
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

#[inline]
fn apply_cable_pos_correction(
    bodies: &mut [Body],
    id_map: &HashMap<u64, usize>,
    cable: &Cable,
    geom: &CableGeometry,
    c_val: f64,
) -> f64 {
    if c_val <= 1e-12 {
        return 0.0;
    }
    let Some((idx_a, pa)) = anchor_world_and_idx(bodies, id_map, cable.a) else {
        return 0.0;
    };
    let Some((idx_b, pb)) = anchor_world_and_idx(bodies, id_map, cable.b) else {
        return 0.0;
    };
    let wa = idx_a
        .map(|i| generalized_inv_mass(&bodies[i], pa, geom.grad_a))
        .unwrap_or(0.0);
    let wb = idx_b
        .map(|i| generalized_inv_mass(&bodies[i], pb, geom.grad_b))
        .unwrap_or(0.0);
    let mut w_sum = wa + wb;
    for pg in &geom.pulley_grads {
        let pb_body = &bodies[pg.body_idx];
        if !pb_body.is_static {
            w_sum += pb_body.inv_mass() * pg.grad_center.length_sq();
        }
    }
    if w_sum < 1e-12 {
        return 0.0;
    }
    let dlambda = c_val / w_sum;
    if let Some(ia) = idx_a {
        apply_pos_impulse(&mut bodies[ia], pa, -geom.grad_a * dlambda);
    }
    if let Some(ib) = idx_b {
        apply_pos_impulse(&mut bodies[ib], pb, -geom.grad_b * dlambda);
    }
    for pg in &geom.pulley_grads {
        if !bodies[pg.body_idx].is_static {
            let cpos = bodies[pg.body_idx].pos;
            apply_pos_impulse(&mut bodies[pg.body_idx], cpos, -pg.grad_center * dlambda);
        }
    }
    dlambda
}

/// Returns `(body_idx, pulley_radius)` if `anchor` attaches directly to a rotatable `Shape::Pulley` winch drum.
#[inline]
fn cable_winch_end(
    bodies: &[Body],
    id_map: &HashMap<u64, usize>,
    anchor: Anchor,
) -> Option<(usize, f64)> {
    let Anchor::Body { body_id, .. } = anchor else {
        return None;
    };
    let &idx = id_map.get(&body_id)?;
    let b = &bodies[idx];
    if b.inv_inertia() <= 1e-12 {
        return None;
    }
    match b.shape {
        Shape::Pulley { radius } => Some((idx, radius.max(0.05))),
        _ => None,
    }
}

#[inline]
fn cable_is_driven(bodies: &[Body], id_map: &HashMap<u64, usize>, cable: &Cable) -> bool {
    if cable_winch_end(bodies, id_map, cable.a).is_some()
        || cable_winch_end(bodies, id_map, cable.b).is_some()
    {
        return true;
    }
    cable.pulleys.iter().any(|pw| {
        pw.wrapped
            && id_map
                .get(&pw.body_id)
                .is_some_and(|&idx| bodies[idx].inv_inertia() > 1e-12)
    })
}

#[inline]
fn wrap_pi(a: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    (a + std::f64::consts::PI).rem_euclid(tau) - std::f64::consts::PI
}

fn advance_driven_pulley_arcs(
    arcs: &mut [DrivenPulleyArc],
    geom: &CableGeometry,
    driven: &[usize],
) {
    for (arc, &dk) in arcs.iter_mut().zip(driven.iter()) {
        let pg = &geom.pulley_grads[dk];
        arc.theta_in += wrap_pi(pg.theta_in - arc.theta_in);
        arc.theta_out += wrap_pi(pg.theta_out - arc.theta_out);
    }
}

struct DrivenSpanGeom {
    len: f64,
    dir_start: Vec2,
    dir_end: Vec2,
    non_seg: f64,
}

/// Evaluates exact conservative involute span lengths & gradients relative to each driven pulley's
/// fixed `phi_ref`. If an endpoint unwraps past `phi_ref` (`arc < 0`), it transitions `C^1`-smoothly
/// to the straight tether `|p - p_ref|` so spans can never go negative or manufacture phantom rope.
fn eval_driven_spans(
    bodies: &[Body],
    pa: Vec2,
    pb: Vec2,
    geom: &CableGeometry,
    driven: &[usize],
    arcs: &[DrivenPulleyArc],
) -> Vec<DrivenSpanGeom> {
    if driven.is_empty() {
        return vec![DrivenSpanGeom {
            len: geom.length,
            dir_start: geom.grad_a,
            dir_end: geom.grad_b,
            non_seg: 0.0,
        }];
    }
    let m = geom.pulley_grads.len();
    let mut out = Vec::with_capacity(driven.len() + 1);

    let raw_arc_in = |j: usize| -> f64 {
        let pg = &geom.pulley_grads[driven[j]];
        let a = arcs[j];
        let cur_in = a.theta_in + wrap_pi(pg.theta_in - a.theta_in);
        pg.radius * pg.side * (a.phi_ref - cur_in)
    };
    let raw_arc_out = |j: usize| -> f64 {
        let pg = &geom.pulley_grads[driven[j]];
        let a = arcs[j];
        let cur_out = a.theta_out + wrap_pi(pg.theta_out - a.theta_out);
        pg.radius * pg.side * (cur_out - a.phi_ref)
    };

    // Span 0: anchor_a -> phi_ref of driven[0].
    let d0 = driven[0];
    let pg0 = &geom.pulley_grads[d0];
    let a_in0 = raw_arc_in(0);
    if d0 == 0 && a_in0 < 0.0 {
        let p_m = bodies[pg0.body_idx].pos + Vec2::from_angle(arcs[0].phi_ref) * pg0.radius;
        let diff = pa - p_m;
        let dist = diff.length();
        let dir = if dist > 1e-6 { diff / dist } else { geom.grad_a };
        out.push(DrivenSpanGeom {
            len: dist,
            dir_start: dir,
            dir_end: dir,
            non_seg: 0.0,
        });
    } else {
        let mut extra = a_in0.max(0.0);
        for i in 0..d0 {
            extra += geom.pulley_grads[i].arc_length + geom.seg_lengths[i + 1];
        }
        out.push(DrivenSpanGeom {
            len: geom.seg_lengths[0] + extra,
            dir_start: geom.grad_a,
            dir_end: pg0.in_dir,
            non_seg: extra,
        });
    }

    // Interior spans: phi_ref of driven[j-1] -> phi_ref of driven[j].
    for j in 1..driven.len() {
        let prev_d = driven[j - 1];
        let next_d = driven[j];
        let mut extra = raw_arc_out(j - 1).max(0.0) + raw_arc_in(j).max(0.0);
        for i in (prev_d + 1)..next_d {
            extra += geom.pulley_grads[i].arc_length + geom.seg_lengths[i + 1];
        }
        out.push(DrivenSpanGeom {
            len: geom.seg_lengths[prev_d + 1] + extra,
            dir_start: geom.pulley_grads[prev_d].out_dir,
            dir_end: geom.pulley_grads[next_d].in_dir,
            non_seg: extra,
        });
    }

    // Final span: phi_ref of driven[last] -> anchor_b.
    let last_j = driven.len() - 1;
    let d_last = driven[last_j];
    let pg_last = &geom.pulley_grads[d_last];
    let a_out_last = raw_arc_out(last_j);
    if d_last + 1 == m && a_out_last < 0.0 {
        let p_m =
            bodies[pg_last.body_idx].pos + Vec2::from_angle(arcs[last_j].phi_ref) * pg_last.radius;
        let diff = pb - p_m;
        let dist = diff.length();
        let dir = if dist > 1e-6 { diff / dist } else { geom.grad_b };
        out.push(DrivenSpanGeom {
            len: dist,
            dir_start: dir,
            dir_end: dir,
            non_seg: 0.0,
        });
    } else {
        let mut extra = a_out_last.max(0.0);
        for i in (d_last + 1)..m {
            extra += geom.pulley_grads[i].arc_length + geom.seg_lengths[i + 1];
        }
        out.push(DrivenSpanGeom {
            len: geom.seg_lengths[m] + extra,
            dir_start: pg_last.out_dir,
            dir_end: geom.grad_b,
            non_seg: extra,
        });
    }
    out
}

fn sync_cable_span_lengths(spans: &mut Vec<f64>, geom_spans: &[DrivenSpanGeom], total_length: f64) {
    let sum_stored: f64 = spans.iter().sum();
    if spans.len() != geom_spans.len() || (sum_stored - total_length).abs() > 1e-3 {
        let geom_sum: f64 = geom_spans.iter().map(|s| s.len).sum();
        if geom_sum > 1e-6 {
            if total_length >= geom_sum {
                let extra = (total_length - geom_sum) / geom_spans.len() as f64;
                *spans = geom_spans.iter().map(|s| s.len + extra).collect();
            } else {
                let scale = total_length / geom_sum;
                *spans = geom_spans.iter().map(|s| s.len * scale).collect();
            }
        } else {
            let each = total_length / geom_spans.len().max(1) as f64;
            *spans = vec![each; geom_spans.len()];
        }
    }
}

fn sync_driven_cable_state(
    state: &mut DrivenCableState,
    bodies: &[Body],
    pa: Vec2,
    pb: Vec2,
    geom: &CableGeometry,
    driven: &[usize],
    total_length: f64,
) -> Vec<DrivenSpanGeom> {
    let arcs_match = state.pulleys.len() == driven.len()
        && state
            .pulleys
            .iter()
            .zip(driven.iter())
            .all(|(a, &dk)| a.body_id == bodies[geom.pulley_grads[dk].body_idx].id);
    if !arcs_match {
        let tau = std::f64::consts::TAU;
        state.pulleys = driven
            .iter()
            .map(|&dk| {
                let pg = &geom.pulley_grads[dk];
                let theta_in = pg.theta_in;
                let raw_arc = if pg.side > 0.0 {
                    (pg.theta_out - theta_in).rem_euclid(tau)
                } else {
                    (theta_in - pg.theta_out).rem_euclid(tau)
                };
                let init_arc = if raw_arc > 1.7 * std::f64::consts::PI {
                    0.0
                } else {
                    raw_arc
                };
                DrivenPulleyArc {
                    body_id: bodies[pg.body_idx].id,
                    theta_in,
                    theta_out: theta_in + pg.side * init_arc,
                    phi_ref: theta_in + 0.5 * pg.side * init_arc,
                }
            })
            .collect();
        state.spans.clear();
    } else {
        advance_driven_pulley_arcs(&mut state.pulleys, geom, driven);
    }
    let geom_spans = eval_driven_spans(bodies, pa, pb, geom, driven, &state.pulleys);
    sync_cable_span_lengths(&mut state.spans, &geom_spans, total_length);
    geom_spans
}

fn anchor_body_clearance(bodies: &[Body], id_map: &HashMap<u64, usize>, anchor: Anchor) -> f64 {
    let Anchor::Body { body_id, local } = anchor else {
        return 0.0;
    };
    let Some(&idx) = id_map.get(&body_id) else {
        return 0.0;
    };
    let b = &bodies[idx];
    if matches!(b.shape, Shape::Pulley { .. }) {
        return 0.0;
    }
    (b.shape.bounding_radius() - local.length()).max(0.0)
}

#[allow(clippy::too_many_arguments)]
fn cable_min_spans(
    bodies: &[Body],
    id_map: &HashMap<u64, usize>,
    cable: &Cable,
    geom: &CableGeometry,
    driven: &[usize],
    geom_spans: &[DrivenSpanGeom],
    winch_a: Option<(usize, f64)>,
    winch_b: Option<(usize, f64)>,
) -> Vec<f64> {
    if driven.is_empty() {
        let r_w = winch_a
            .map(|(_, r)| r)
            .unwrap_or(0.0)
            .max(winch_b.map(|(_, r)| r).unwrap_or(0.0));
        let clr = anchor_body_clearance(bodies, id_map, cable.a)
            .max(anchor_body_clearance(bodies, id_map, cable.b));
        return vec![(r_w + clr + 0.18).max(0.35)];
    }
    let mut mins = Vec::with_capacity(driven.len() + 1);
    let pg0 = &geom.pulley_grads[driven[0]];
    let clr_a = anchor_body_clearance(bodies, id_map, cable.a);
    let min_seg_a = (pg0.radius * 0.5 + clr_a + 0.25).max(0.45);
    mins.push(geom_spans[0].non_seg + min_seg_a);
    for gs in &geom_spans[1..driven.len()] {
        mins.push(gs.non_seg + 0.15);
    }
    let pg_last = &geom.pulley_grads[*driven.last().unwrap()];
    let clr_b = anchor_body_clearance(bodies, id_map, cable.b);
    let min_seg_b = (pg_last.radius * 0.5 + clr_b + 0.25).max(0.45);
    mins.push(geom_spans[driven.len()].non_seg + min_seg_b);
    mins
}

/// Split-impulse pre-stretch relief for a driven cable before `prev_pos` is captured so stretched
/// cables settle smoothly without injecting slingshot velocity or spinning the driven pulley.
#[allow(clippy::too_many_arguments)]
fn apply_driven_cable_prestretch_relief(
    bodies: &mut [Body],
    id_map: &HashMap<u64, usize>,
    world_pinned: &[bool],
    cable: &Cable,
    geom: &CableGeometry,
    winch_a: Option<(usize, f64)>,
    winch_b: Option<(usize, f64)>,
    driven: &[usize],
    geom_spans: &[DrivenSpanGeom],
    span_rest_lengths: &[f64],
) -> bool {
    let Some((idx_a, pa)) = anchor_world_and_idx(bodies, id_map, cable.a) else {
        return false;
    };
    let Some((idx_b, pb)) = anchor_world_and_idx(bodies, id_map, cable.b) else {
        return false;
    };
    let can_move = |idx: usize, bodies: &[Body]| !bodies[idx].is_static && !world_pinned[idx];
    let mut relieved = false;
    for j in 0..span_rest_lengths.len() {
        let sp = &geom_spans[j];
        let excess = sp.len - span_rest_lengths[j] - 0.004;
        if excess <= 0.0 {
            continue;
        }
        let mut w_sum = 0.0;
        if j == 0 {
            if let Some(ia) = idx_a {
                if can_move(ia, bodies) {
                    w_sum += if winch_a.is_some() {
                        bodies[ia].inv_mass() * sp.dir_start.length_sq()
                    } else {
                        generalized_inv_mass(&bodies[ia], pa, sp.dir_start)
                    };
                }
            }
        } else {
            let pg = &geom.pulley_grads[driven[j - 1]];
            if can_move(pg.body_idx, bodies) {
                w_sum += bodies[pg.body_idx].inv_mass() * sp.dir_start.length_sq();
            }
        }
        if j == driven.len() {
            if let Some(ib) = idx_b {
                if can_move(ib, bodies) {
                    w_sum += if winch_b.is_some() {
                        bodies[ib].inv_mass() * sp.dir_end.length_sq()
                    } else {
                        generalized_inv_mass(&bodies[ib], pb, sp.dir_end)
                    };
                }
            }
        } else {
            let pg = &geom.pulley_grads[driven[j]];
            if can_move(pg.body_idx, bodies) {
                w_sum += bodies[pg.body_idx].inv_mass() * sp.dir_end.length_sq();
            }
        }
        let free_start = if j == 0 { 0 } else { driven[j - 1] + 1 };
        let free_end = if j < driven.len() {
            driven[j]
        } else {
            geom.pulley_grads.len()
        };
        for k in free_start..free_end {
            let pg = &geom.pulley_grads[k];
            if can_move(pg.body_idx, bodies) {
                w_sum += bodies[pg.body_idx].inv_mass() * pg.grad_center.length_sq();
            }
        }
        if w_sum < 1e-12 {
            continue;
        }
        let dlambda = (excess * 0.35) / w_sum;
        if j == 0 {
            if let Some(ia) = idx_a {
                if can_move(ia, bodies) {
                    let imp = -sp.dir_start * dlambda;
                    let pt = if winch_a.is_some() {
                        bodies[ia].pos
                    } else {
                        pa
                    };
                    apply_pos_impulse(&mut bodies[ia], pt, imp);
                }
            }
        } else {
            let pg = &geom.pulley_grads[driven[j - 1]];
            if can_move(pg.body_idx, bodies) {
                let cpos = bodies[pg.body_idx].pos;
                apply_pos_impulse(&mut bodies[pg.body_idx], cpos, sp.dir_start * dlambda);
            }
        }
        if j == driven.len() {
            if let Some(ib) = idx_b {
                if can_move(ib, bodies) {
                    let imp = -sp.dir_end * dlambda;
                    let pt = if winch_b.is_some() {
                        bodies[ib].pos
                    } else {
                        pb
                    };
                    apply_pos_impulse(&mut bodies[ib], pt, imp);
                }
            }
        } else {
            let pg = &geom.pulley_grads[driven[j]];
            if can_move(pg.body_idx, bodies) {
                let cpos = bodies[pg.body_idx].pos;
                apply_pos_impulse(&mut bodies[pg.body_idx], cpos, sp.dir_end * dlambda);
            }
        }
        for k in free_start..free_end {
            let pg = &geom.pulley_grads[k];
            if can_move(pg.body_idx, bodies) {
                let cpos = bodies[pg.body_idx].pos;
                apply_pos_impulse(&mut bodies[pg.body_idx], cpos, -pg.grad_center * dlambda);
            }
        }
        relieved = true;
    }
    relieved
}

#[allow(clippy::too_many_arguments)]
fn solve_driven_cable_spans(
    bodies: &mut [Body],
    id_map: &HashMap<u64, usize>,
    prev_angle: &[f64],
    cable: &Cable,
    geom: &CableGeometry,
    winch_a: Option<(usize, f64)>,
    winch_b: Option<(usize, f64)>,
    driven: &[usize],
    arcs: &[DrivenPulleyArc],
    span_rest_lengths: &[f64],
    span_slop: &[f64],
    min_spans: &[f64],
    sub_span_lambda: &mut [f64],
    sum_tension: &mut [Vec2],
    inv_h2: f64,
) {
    let Some((idx_a, pa)) = anchor_world_and_idx(bodies, id_map, cable.a) else {
        return;
    };
    let Some((idx_b, pb)) = anchor_world_and_idx(bodies, id_map, cable.b) else {
        return;
    };
    let geom_spans = eval_driven_spans(bodies, pa, pb, geom, driven, arcs);
    let n_spans = driven.len() + 1;
    if span_rest_lengths.len() != n_spans
        || span_slop.len() != n_spans
        || min_spans.len() != n_spans
        || sub_span_lambda.len() != n_spans
    {
        return;
    }

    // Clutch end-stop gating: if a driven pulley tries to feed past an adjacent span's stop clearance
    // (or while pre-stretch slop is active), slip that pulley cleanly while holding spans taut.
    let mut traction_active = vec![true; driven.len()];
    for (j, &dk) in driven.iter().enumerate() {
        let pg = &geom.pulley_grads[dk];
        let feed = pg.side * pg.radius * (bodies[pg.body_idx].angle - prev_angle[pg.body_idx]);
        let blocked_pos =
            feed > 0.0 && (span_rest_lengths[j] <= min_spans[j] + 1e-4 || span_slop[j] > 1e-3);
        let blocked_neg = feed < 0.0
            && (span_rest_lengths[j + 1] <= min_spans[j + 1] + 1e-4 || span_slop[j + 1] > 1e-3);
        if blocked_pos || blocked_neg {
            traction_active[j] = false;
        }
    }
    let winch_a_active = winch_a.is_some_and(|(wi, wr)| {
        let reel = wr * (bodies[wi].angle - prev_angle[wi]);
        !(reel > 0.0 && (span_rest_lengths[0] <= min_spans[0] + 1e-4 || span_slop[0] > 1e-3))
    });
    let winch_b_active = winch_b.is_some_and(|(wi, wr)| {
        let reel = wr * (bodies[wi].angle - prev_angle[wi]);
        !(reel > 0.0
            && (span_rest_lengths[n_spans - 1] <= min_spans[n_spans - 1] + 1e-4
                || span_slop[n_spans - 1] > 1e-3))
    });
    let max_dlambda = 1500.0 / inv_h2;

    for j in 0..n_spans {
        let sp = &geom_spans[j];
        let mut rot = [(0usize, 0.0f64); 2];
        let mut rot_len = 0usize;
        if j == 0 {
            if winch_a_active {
                if let Some((wi, wr)) = winch_a {
                    rot[rot_len] = (wi, wr);
                    rot_len += 1;
                }
            }
        } else if traction_active[j - 1] {
            let pg = &geom.pulley_grads[driven[j - 1]];
            rot[rot_len] = (pg.body_idx, -pg.side * pg.radius);
            rot_len += 1;
        }
        if j < driven.len() {
            if traction_active[j] {
                let pg = &geom.pulley_grads[driven[j]];
                rot[rot_len] = (pg.body_idx, pg.side * pg.radius);
                rot_len += 1;
            }
        } else if winch_b_active {
            if let Some((wi, wr)) = winch_b {
                rot[rot_len] = (wi, wr);
                rot_len += 1;
            }
        }

        let mut c_val = sp.len - (span_rest_lengths[j] + span_slop[j]);
        for &(b_idx, coeff) in &rot[..rot_len] {
            c_val += coeff * (bodies[b_idx].angle - prev_angle[b_idx]);
        }
        if c_val <= 1e-12 {
            continue;
        }

        let mut w_sum = 0.0;
        if j == 0 {
            if let Some(ia) = idx_a {
                w_sum += if winch_a.is_some() {
                    bodies[ia].inv_mass() * sp.dir_start.length_sq()
                } else {
                    generalized_inv_mass(&bodies[ia], pa, sp.dir_start)
                };
            }
        } else {
            let pg = &geom.pulley_grads[driven[j - 1]];
            if !bodies[pg.body_idx].is_static {
                w_sum += bodies[pg.body_idx].inv_mass() * sp.dir_start.length_sq();
            }
        }

        if j == driven.len() {
            if let Some(ib) = idx_b {
                w_sum += if winch_b.is_some() {
                    bodies[ib].inv_mass() * sp.dir_end.length_sq()
                } else {
                    generalized_inv_mass(&bodies[ib], pb, sp.dir_end)
                };
            }
        } else {
            let pg = &geom.pulley_grads[driven[j]];
            if !bodies[pg.body_idx].is_static {
                w_sum += bodies[pg.body_idx].inv_mass() * sp.dir_end.length_sq();
            }
        }

        let free_start = if j == 0 { 0 } else { driven[j - 1] + 1 };
        let free_end = if j < driven.len() {
            driven[j]
        } else {
            geom.pulley_grads.len()
        };
        for k in free_start..free_end {
            let pg = &geom.pulley_grads[k];
            if !bodies[pg.body_idx].is_static {
                w_sum += bodies[pg.body_idx].inv_mass() * pg.grad_center.length_sq();
            }
        }

        for &(b_idx, coeff) in &rot[..rot_len] {
            w_sum += bodies[b_idx].inv_inertia() * coeff * coeff;
        }
        if w_sum < 1e-12 {
            continue;
        }

        let dlambda = (c_val / w_sum).min(max_dlambda);
        if j == 0 {
            if let Some(ia) = idx_a {
                let imp = -sp.dir_start * dlambda;
                if winch_a.is_some() {
                    let cpos = bodies[ia].pos;
                    apply_pos_impulse(&mut bodies[ia], cpos, imp);
                } else {
                    apply_pos_impulse(&mut bodies[ia], pa, imp);
                }
                sum_tension[ia] += imp * inv_h2;
            }
        } else {
            let pg = &geom.pulley_grads[driven[j - 1]];
            if !bodies[pg.body_idx].is_static {
                let imp = sp.dir_start * dlambda;
                let cpos = bodies[pg.body_idx].pos;
                apply_pos_impulse(&mut bodies[pg.body_idx], cpos, imp);
                sum_tension[pg.body_idx] += imp * inv_h2;
            }
        }

        if j == driven.len() {
            if let Some(ib) = idx_b {
                let imp = -sp.dir_end * dlambda;
                if winch_b.is_some() {
                    let cpos = bodies[ib].pos;
                    apply_pos_impulse(&mut bodies[ib], cpos, imp);
                } else {
                    apply_pos_impulse(&mut bodies[ib], pb, imp);
                }
                sum_tension[ib] += imp * inv_h2;
            }
        } else {
            let pg = &geom.pulley_grads[driven[j]];
            if !bodies[pg.body_idx].is_static {
                let imp = sp.dir_end * dlambda;
                let cpos = bodies[pg.body_idx].pos;
                apply_pos_impulse(&mut bodies[pg.body_idx], cpos, imp);
                sum_tension[pg.body_idx] += imp * inv_h2;
            }
        }

        for k in free_start..free_end {
            let pg = &geom.pulley_grads[k];
            if !bodies[pg.body_idx].is_static {
                let imp = -pg.grad_center * dlambda;
                let cpos = bodies[pg.body_idx].pos;
                apply_pos_impulse(&mut bodies[pg.body_idx], cpos, imp);
                sum_tension[pg.body_idx] += imp * inv_h2;
            }
        }

        for &(b_idx, coeff) in &rot[..rot_len] {
            bodies[b_idx].angle -= coeff * dlambda * bodies[b_idx].inv_inertia();
        }
        sub_span_lambda[j] += dlambda;
    }
}

/// Advances the physics scene by `frame_dt` seconds using sub-stepped XPBD.
pub fn step_scene(scene: &mut Scene, telemetry: &mut SimTelemetry, frame_dt: f64) {
    if telemetry.initial_total_energy.is_none() {
        compute_static_telemetry(scene, telemetry);
    }

    let substeps = scene.settings.substeps.clamp(4, 128);
    let solver_iters = scene.settings.solver_iters.clamp(1, 20);
    let h = frame_dt / substeps as f64;
    let inv_h = 1.0 / h;
    let inv_h2 = inv_h * inv_h;
    let g = scene.settings.gravity;
    let drag = scene.settings.air_drag.max(0.0);
    let base_time = telemetry.sim_time;

    let n_bodies = scene.bodies.len();
    let id_map: HashMap<u64, usize> = scene
        .bodies
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id, i))
        .collect();
    let conn_id_map: HashMap<u64, usize> = scene
        .belt_connectors
        .iter()
        .enumerate()
        .map(|(i, c)| (c.id, i))
        .collect();

    let mut sum_grav = vec![Vec2::ZERO; n_bodies];
    let mut sum_normal = vec![Vec2::ZERO; n_bodies];
    let mut sum_friction = vec![Vec2::ZERO; n_bodies];
    let mut sum_tension = vec![Vec2::ZERO; n_bodies];
    let mut sum_elastic = vec![Vec2::ZERO; n_bodies];
    let mut sum_applied = vec![Vec2::ZERO; n_bodies];
    let mut sum_buoyancy = vec![Vec2::ZERO; n_bodies];
    let mut sum_reaction = vec![Vec2::ZERO; n_bodies];
    let mut last_contact_normal: Vec<Option<Vec2>> = vec![None; n_bodies];

    let mut sum_cable_tension = vec![0.0f64; scene.cables.len()];
    let mut sum_belt_tension = vec![0.0f64; scene.belts.len()];
    let mut sum_belt_speed = vec![0.0f64; scene.belts.len()];
    let mut sum_rod_force = vec![0.0f64; scene.rods.len()];
    let mut sum_pin_reaction = vec![Vec2::ZERO; scene.pins.len()];
    let mut sum_pin_motor_torque = vec![0.0f64; scene.pins.len()];
    let mut sum_spring_force = vec![0.0f64; scene.springs.len()];

    let mut prev_pos = vec![Vec2::ZERO; n_bodies];
    let mut prev_angle = vec![0.0f64; n_bodies];
    let mut prev_vel = vec![Vec2::ZERO; n_bodies];
    let mut prev_omega = vec![0.0f64; n_bodies];
    let mut forces = vec![Vec2::ZERO; n_bodies];
    let mut torques = vec![0.0f64; n_bodies];

    let start_vels: Vec<Vec2> = scene.bodies.iter().map(|b| b.vel).collect();
    let mut prev_contacted: HashSet<u64> = HashSet::new();
    let mut prev_dev_tel = telemetry.electric_devices.clone();
    let mut last_circuit_tels: HashMap<u64, CircuitEvalTelemetry> = HashMap::new();
    let pinned_pairs: Vec<(u64, u64)> = scene
        .pins
        .iter()
        .filter_map(|p| match (p.a, p.b) {
            (Anchor::Body { body_id: a, .. }, Anchor::Body { body_id: b, .. }) => Some((a, b)),
            _ => None,
        })
        .collect();
    let mut world_pinned = vec![false; n_bodies];
    for p in &scene.pins {
        match (p.a, p.b) {
            (Anchor::Body { body_id, .. }, Anchor::World(_))
            | (Anchor::World(_), Anchor::Body { body_id, .. }) => {
                if let Some(&idx) = id_map.get(&body_id) {
                    world_pinned[idx] = true;
                }
            }
            _ => {}
        }
    }

    for sub in 0..substeps {
        let sub_time = base_time + (sub as f64) * h;

        // Split-impulse pre-stretch relief for undriven and driven cables before `prev_pos` capture.
        let mut cable_slop = vec![0.0f64; scene.cables.len()];
        let mut sub_driven_spans: Vec<Vec<f64>> = vec![Vec::new(); scene.cables.len()];
        let mut sub_driven_arcs: Vec<Vec<DrivenPulleyArc>> = vec![Vec::new(); scene.cables.len()];
        let mut sub_span_slop: Vec<Vec<f64>> = vec![Vec::new(); scene.cables.len()];
        let mut sub_min_spans: Vec<Vec<f64>> = vec![Vec::new(); scene.cables.len()];
        let mut sub_span_lambdas: Vec<Vec<f64>> = vec![Vec::new(); scene.cables.len()];
        for (ci, slop_out) in cable_slop.iter_mut().enumerate() {
            if cable_is_driven(&scene.bodies, &id_map, &scene.cables[ci]) {
                let Some(geom) = compute_cable_geometry(scene, &scene.cables[ci]) else {
                    continue;
                };
                let (Some((_, pa)), Some((_, pb))) = (
                    anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].a),
                    anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].b),
                ) else {
                    continue;
                };
                let winch_a = cable_winch_end(&scene.bodies, &id_map, scene.cables[ci].a);
                let winch_b = cable_winch_end(&scene.bodies, &id_map, scene.cables[ci].b);
                let driven: Vec<usize> = geom
                    .pulley_grads
                    .iter()
                    .enumerate()
                    .filter(|(_, pg)| scene.bodies[pg.body_idx].inv_inertia() > 1e-12)
                    .map(|(k, _)| k)
                    .collect();
                let state = telemetry
                    .cable_driven_states
                    .entry(scene.cables[ci].id)
                    .or_default();
                let mut geom_spans = sync_driven_cable_state(
                    state,
                    &scene.bodies,
                    pa,
                    pb,
                    &geom,
                    &driven,
                    scene.cables[ci].length,
                );
                let cable_snap = scene.cables[ci].clone();
                let relieved = apply_driven_cable_prestretch_relief(
                    &mut scene.bodies,
                    &id_map,
                    &world_pinned,
                    &cable_snap,
                    &geom,
                    winch_a,
                    winch_b,
                    &driven,
                    &geom_spans,
                    &state.spans,
                );
                let final_geom = if relieved {
                    if let (Some(after), Some((_, pa2)), Some((_, pb2))) = (
                        compute_cable_geometry(scene, &scene.cables[ci]),
                        anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].a),
                        anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].b),
                    ) {
                        advance_driven_pulley_arcs(&mut state.pulleys, &after, &driven);
                        geom_spans = eval_driven_spans(
                            &scene.bodies,
                            pa2,
                            pb2,
                            &after,
                            &driven,
                            &state.pulleys,
                        );
                        after
                    } else {
                        geom
                    }
                } else {
                    geom
                };
                sub_span_slop[ci] = geom_spans
                    .iter()
                    .zip(state.spans.iter())
                    .map(|(g, &r)| (g.len - r - 0.004).max(0.0))
                    .collect();
                sub_min_spans[ci] = cable_min_spans(
                    &scene.bodies,
                    &id_map,
                    &scene.cables[ci],
                    &final_geom,
                    &driven,
                    &geom_spans,
                    winch_a,
                    winch_b,
                );
                sub_driven_spans[ci] = state.spans.clone();
                sub_driven_arcs[ci] = state.pulleys.clone();
                sub_span_lambdas[ci] = vec![0.0; state.spans.len()];
                continue;
            }
            if let Some(geom) = compute_cable_geometry(scene, &scene.cables[ci]) {
                let excess = geom.length - scene.cables[ci].length - 0.004;
                if excess > 0.0 {
                    let cable_snap = scene.cables[ci].clone();
                    apply_cable_pos_correction(
                        &mut scene.bodies,
                        &id_map,
                        &cable_snap,
                        &geom,
                        excess * 0.35,
                    );
                    if let Some(after) = compute_cable_geometry(scene, &scene.cables[ci]) {
                        *slop_out = (after.length - scene.cables[ci].length - 0.004).max(0.0);
                    }
                }
            }
        }

        forces.fill(Vec2::ZERO);
        torques.fill(0.0);

        let elec_res = evaluate_electrical_step(
            scene,
            &id_map,
            &prev_contacted,
            &prev_dev_tel,
            h,
            true,
        );
        last_circuit_tels = elec_res.circuit_tels;
        prev_dev_tel = elec_res.dev_tels;
        let motor_drives = elec_res.motor_drives;

        for (bid, tau) in elec_res.gen_brakes {
            if let Some(&idx) = id_map.get(&bid) {
                torques[idx] += tau;
            }
        }

        // Apply active electric fluid pumps and electromagnets to dynamic bodies.
        for dev in &scene.electric_devices {
            let Some(dtel) = prev_dev_tel.get(&dev.id) else {
                continue;
            };
            let dev_pos = dev.world_pos(scene);
            let dev_angle = dev.world_angle(scene);
            match dev.kind {
                ElectricDeviceKind::Pump => {
                    if dtel.power <= 0.05 {
                        continue;
                    }
                    let jet_dir = Vec2::from_angle(dev_angle);
                    let perp_dir = jet_dir.perp();
                    let range = dev.range.max(0.8);
                    let base_force = dtel.power * dev.strength;
                    for (i, b) in scene.bodies.iter().enumerate() {
                        if b.is_static || !b.collidable {
                            continue;
                        }
                        if dev.mounted_body.is_some_and(|(mid, _)| mid == b.id) {
                            continue;
                        }
                        let rel = b.pos - dev_pos;
                        let along = rel.dot(jet_dir);
                        let lat = rel.dot(perp_dir).abs();
                        let half_w = 0.75 + 0.16 * along.max(0.0);
                        if along >= -0.35 && along <= range && lat <= half_w {
                            let falloff = (1.0 - (along.max(0.0) / range) * 0.55).max(0.25);
                            let lat_falloff = (1.0 - (lat / half_w) * 0.5).max(0.3);
                            let fluid_boost = if scene
                                .fluids
                                .iter()
                                .any(|fz| fz.contains_point(dev_pos) || fz.contains_point(b.pos))
                            {
                                1.45
                            } else {
                                1.0
                            };
                            let f = jet_dir * (base_force * falloff * lat_falloff * fluid_boost);
                            forces[i] += f;
                            sum_applied[i] += f;
                        }
                    }
                    if let Some((mid, local)) = dev.mounted_body {
                        if let Some(&mi) = id_map.get(&mid) {
                            if !scene.bodies[mi].is_static {
                                let rf = -jet_dir * (base_force * 0.35);
                                let wp = scene.bodies[mi].local_to_world(local);
                                forces[mi] += rf;
                                torques[mi] += (wp - scene.bodies[mi].pos).cross(rf);
                                sum_applied[mi] += rf;
                            }
                        }
                    }
                }
                ElectricDeviceKind::Electromagnet => {
                    if dtel.current.abs() <= 0.02 {
                        continue;
                    }
                    let range = dev.range.max(0.5);
                    let mag_gain = dtel.current.abs() * dev.strength;
                    for (i, b) in scene.bodies.iter().enumerate() {
                        if b.is_static || !b.collidable {
                            continue;
                        }
                        if dev.mounted_body.is_some_and(|(mid, _)| mid == b.id) {
                            continue;
                        }
                        let diff = dev_pos - b.pos;
                        let dist = diff.length();
                        if dist > 1e-3 && dist <= range {
                            let f_mag = (mag_gain / (dist * dist + 0.35)).min(b.mass * 85.0);
                            let f = (diff / dist) * f_mag;
                            forces[i] += f;
                            sum_applied[i] += f;
                        }
                    }
                }
                ElectricDeviceKind::Motor | ElectricDeviceKind::Dynamo | ElectricDeviceKind::Light => {}
            }
        }

        // 1. Explicit forces: gravity, air drag, fluid buoyancy & drag, applied forces, springs.
        for (i, b) in scene.bodies.iter().enumerate() {
            if b.is_static {
                continue;
            }
            let fg = Vec2::new(0.0, -b.mass * g);
            forces[i] += fg;
            sum_grav[i] += fg;

            if drag > 0.0 {
                forces[i] += -b.vel * (drag * b.mass);
            }

            // Archimedes buoyancy + hydrodynamic drag from overlapping fluid zones.
            for fz in &scene.fluids {
                let (sub_area, buoy_center) = fz.submerged_area_and_center(b);
                if sub_area > 1e-6 {
                    let fa = Vec2::new(0.0, fz.density * sub_area * g);
                    forces[i] += fa;
                    torques[i] += (buoy_center - b.pos).cross(fa);
                    sum_buoyancy[i] += fa;

                    let frac = (sub_area / b.shape.area().max(1e-6)).clamp(0.0, 1.0);
                    if fz.drag > 0.0 {
                        let f_drag = -b.vel * (fz.drag * fz.density * sub_area);
                        forces[i] += f_drag;
                        torques[i] += -b.omega * (fz.drag * frac * b.inertia());
                    }
                }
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
                let fv = af.world_vector_at(b, sub_time);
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

        // 3. Collision detection at predicted poses (ignore direct pin-joint pairs like wheel + chassis).
        let mut contacts: Vec<Contact> = detect_contacts(&scene.bodies);
        if !pinned_pairs.is_empty() {
            contacts.retain(|c| {
                let ida = scene.bodies[c.body_a].id;
                let idb = scene.bodies[c.body_b].id;
                !pinned_pairs
                    .iter()
                    .any(|&(x, y)| (x == ida && y == idb) || (x == idb && y == ida))
            });
        }

        // Split-impulse pre-overlap separation (> 2 mm before substep).
        for c in &mut contacts {
            let ia = c.body_a;
            let ib = c.body_b;
            let pa_prev = prev_pos[ia] + c.local_a.rotate(prev_angle[ia]);
            let pb_prev = prev_pos[ib] + c.local_b.rotate(prev_angle[ib]);
            let pre_pen = ((pa_prev - pb_prev).dot(c.normal) - 0.002).max(0.0);
            if pre_pen > 0.0 {
                let pa = scene.bodies[ia].local_to_world(c.local_a);
                let pb = scene.bodies[ib].local_to_world(c.local_b);
                let cur_pen = (pa - pb).dot(c.normal).min(pre_pen) * 0.35;
                if cur_pen > 0.0 {
                    let wa = generalized_inv_mass(&scene.bodies[ia], pa, c.normal);
                    let wb = generalized_inv_mass(&scene.bodies[ib], pb, c.normal);
                    let w_sum = wa + wb;
                    if w_sum > 1e-12 {
                        let dlambda = cur_pen / w_sum;
                        let imp = c.normal * dlambda;
                        if !scene.bodies[ia].is_static {
                            let b = &mut scene.bodies[ia];
                            let dpos = -imp * b.inv_mass();
                            let dang = (pa - b.pos).cross(-imp) * b.inv_inertia();
                            b.pos += dpos;
                            b.angle += dang;
                            prev_pos[ia] += dpos;
                            prev_angle[ia] += dang;
                        }
                        if !scene.bodies[ib].is_static {
                            let b = &mut scene.bodies[ib];
                            let dpos = imp * b.inv_mass();
                            let dang = (pb - b.pos).cross(imp) * b.inv_inertia();
                            b.pos += dpos;
                            b.angle += dang;
                            prev_pos[ib] += dpos;
                            prev_angle[ib] += dang;
                        }
                    }
                }
                let pa_after = prev_pos[ia] + c.local_a.rotate(prev_angle[ia]);
                let pb_after = prev_pos[ib] + c.local_b.rotate(prev_angle[ib]);
                c.slop = ((pa_after - pb_after).dot(c.normal) - 0.002).max(0.0);
            }
        }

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

            // 4c. Cables (unilateral inextensible distance, optionally routed over pulleys or driven winches/sheaves).
            for ci in 0..scene.cables.len() {
                if !sub_driven_spans[ci].is_empty() {
                    let Some(geom) = compute_cable_geometry(scene, &scene.cables[ci]) else {
                        continue;
                    };
                    let winch_a = cable_winch_end(&scene.bodies, &id_map, scene.cables[ci].a);
                    let winch_b = cable_winch_end(&scene.bodies, &id_map, scene.cables[ci].b);
                    let driven: Vec<usize> = geom
                        .pulley_grads
                        .iter()
                        .enumerate()
                        .filter(|(_, pg)| scene.bodies[pg.body_idx].inv_inertia() > 1e-12)
                        .map(|(k, _)| k)
                        .collect();
                    if driven.len() + 1 == sub_driven_spans[ci].len()
                        && driven.len() == sub_driven_arcs[ci].len()
                    {
                        let cable_snap = scene.cables[ci].clone();
                        solve_driven_cable_spans(
                            &mut scene.bodies,
                            &id_map,
                            &prev_angle,
                            &cable_snap,
                            &geom,
                            winch_a,
                            winch_b,
                            &driven,
                            &sub_driven_arcs[ci],
                            &sub_driven_spans[ci],
                            &sub_span_slop[ci],
                            &sub_min_spans[ci],
                            &mut sub_span_lambdas[ci],
                            &mut sum_tension,
                            inv_h2,
                        );
                    }
                    continue;
                }

                let cable_length = scene.cables[ci].length;
                let anchor_a = scene.cables[ci].a;
                let anchor_b = scene.cables[ci].b;

                // Smooth C^1 liftoff / re-engagement state update for single-pulley cables.
                if scene.cables[ci].pulleys.len() == 1 {
                    if let (Some((_, pa)), Some((_, pb)), Some(&p_idx)) = (
                        anchor_world_and_idx(&scene.bodies, &id_map, anchor_a),
                        anchor_world_and_idx(&scene.bodies, &id_map, anchor_b),
                        id_map.get(&scene.cables[ci].pulleys[0].body_id),
                    ) {
                        let p_body = &scene.bodies[p_idx];
                        let p_rad = match &p_body.shape {
                            Shape::Pulley { radius } | Shape::Circle { radius } => *radius,
                            _ => p_body.shape.bounding_radius() * 0.5,
                        }
                        .max(0.05);
                        let p_center = p_body.pos;
                        let u = pa - p_center;
                        let v = pb - p_center;
                        let da = u.length();
                        let db = v.length();
                        let d_ab = pb - pa;
                        let len_ab = d_ab.length();
                        if da > p_rad + 1e-4 && db > p_rad + 1e-4 && len_ab > 1e-6 {
                            let d_hat = d_ab / len_ab;
                            let pw = &mut scene.cables[ci].pulleys[0];
                            if pw.wrapped {
                                let u_hat = u / da;
                                let cos_in = (p_rad / da).clamp(-1.0, 1.0);
                                let sin_in = (1.0 - cos_in * cos_in).max(0.0).sqrt();
                                let rin = u_hat * cos_in + u_hat.perp() * (pw.side * sin_in);

                                let v_hat = v / db;
                                let cos_out = (p_rad / db).clamp(-1.0, 1.0);
                                let sin_out = (1.0 - cos_out * cos_out).max(0.0).sqrt();
                                let rout = v_hat * cos_out - v_hat.perp() * (pw.side * sin_out);

                                let tau = std::f64::consts::TAU;
                                let raw_arc = if pw.side > 0.0 {
                                    (rout.angle() - rin.angle()).rem_euclid(tau)
                                } else {
                                    (rin.angle() - rout.angle()).rem_euclid(tau)
                                };
                                let w = -pw.side * d_hat.cross(p_center - pa);
                                let dist_seg = crate::math::dist_to_segment(p_center, pa, pb);
                                if raw_arc > 1.5 * std::f64::consts::PI
                                    && w <= -p_rad + 1e-4
                                    && dist_seg >= p_rad - 1e-4
                                {
                                    pw.wrapped = false;
                                }
                            } else if crate::math::dist_to_segment(p_center, pa, pb) < p_rad - 1e-4
                            {
                                pw.side = if d_hat.cross(p_center - pa) >= 0.0 {
                                    -1.0
                                } else {
                                    1.0
                                };
                                pw.wrapped = true;
                            }
                        }
                    }
                }

                let Some(geom) = compute_cable_geometry(scene, &scene.cables[ci]) else {
                    continue;
                };
                let c_val = geom.length - (cable_length + cable_slop[ci]);
                if c_val <= 1e-12 {
                    continue;
                }
                let cable_snap = scene.cables[ci].clone();
                let dlambda = apply_cable_pos_correction(
                    &mut scene.bodies,
                    &id_map,
                    &cable_snap,
                    &geom,
                    c_val,
                );
                if dlambda > 0.0 {
                    if let Anchor::Body { body_id, .. } = anchor_a {
                        if let Some(&ia) = id_map.get(&body_id) {
                            sum_tension[ia] += -geom.grad_a * (dlambda * inv_h2);
                        }
                    }
                    if let Anchor::Body { body_id, .. } = anchor_b {
                        if let Some(&ib) = id_map.get(&body_id) {
                            sum_tension[ib] += -geom.grad_b * (dlambda * inv_h2);
                        }
                    }
                    for pg in &geom.pulley_grads {
                        if !scene.bodies[pg.body_idx].is_static {
                            sum_tension[pg.body_idx] += -pg.grad_center * (dlambda * inv_h2);
                        }
                    }
                    sub_cable_lambda[ci] += dlambda;
                }
            }

            // 4d. Rigid-body contacts: normal non-penetration + Coulomb static friction.
            for c in &mut contacts {
                let ia = c.body_a;
                let ib = c.body_b;
                let pa = scene.bodies[ia].local_to_world(c.local_a);
                let pb = scene.bodies[ib].local_to_world(c.local_b);
                let pen = (pa - pb).dot(c.normal) - c.slop;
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
                if c.lambda_n > 0.0 {
                    update_slope_contact_normal(&mut last_contact_normal[ia], -c.normal);
                    update_slope_contact_normal(&mut last_contact_normal[ib], c.normal);
                }

                // Static friction check.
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
                            let pulley_contact =
                                matches!(scene.bodies[ia].shape, Shape::Pulley { .. })
                                    || matches!(scene.bodies[ib].shape, Shape::Pulley { .. });
                            let mu_s = if pulley_contact {
                                0.02
                            } else {
                                (scene.bodies[ia].mu_s * scene.bodies[ib].mu_s)
                                    .max(0.0)
                                    .sqrt()
                            };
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

        // Advance driven traction/winch cable rest lengths from actual solved pulley rotation.
        for ci in 0..scene.cables.len() {
            if sub_driven_spans[ci].is_empty() {
                continue;
            }
            sub_cable_lambda[ci] = sub_span_lambdas[ci]
                .iter()
                .copied()
                .fold(0.0_f64, f64::max);
            let Some(geom) = compute_cable_geometry(scene, &scene.cables[ci]) else {
                continue;
            };
            let winch_a = cable_winch_end(&scene.bodies, &id_map, scene.cables[ci].a);
            let winch_b = cable_winch_end(&scene.bodies, &id_map, scene.cables[ci].b);
            let driven: Vec<usize> = geom
                .pulley_grads
                .iter()
                .enumerate()
                .filter(|(_, pg)| scene.bodies[pg.body_idx].inv_inertia() > 1e-12)
                .map(|(k, _)| k)
                .collect();
            let state = telemetry
                .cable_driven_states
                .entry(scene.cables[ci].id)
                .or_default();
            if state.spans.len() != driven.len() + 1
                || state.pulleys.len() != driven.len()
                || sub_min_spans[ci].len() != state.spans.len()
            {
                continue;
            }
            let (Some((_, pa)), Some((_, pb))) = (
                anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].a),
                anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].b),
            ) else {
                continue;
            };
            advance_driven_pulley_arcs(&mut state.pulleys, &geom, &driven);
            let geom_spans_after =
                eval_driven_spans(&scene.bodies, pa, pb, &geom, &driven, &state.pulleys);
            let spans = &mut state.spans;
            for (j, &dk) in driven.iter().enumerate() {
                let pg = &geom.pulley_grads[dk];
                let dtheta = scene.bodies[pg.body_idx].angle - prev_angle[pg.body_idx];
                let mut feed = pg.side * pg.radius * dtheta;
                // Do not reel a span shorter if rigid contact (ceiling/pulley stop) blocked the body.
                if (feed > 0.0 && geom_spans_after[j].len > spans[j] + 0.002)
                    || (feed < 0.0 && geom_spans_after[j + 1].len > spans[j + 1] + 0.002)
                {
                    feed = 0.0;
                }
                let max_pos = (spans[j] - sub_min_spans[ci][j]).max(0.0);
                let max_neg = (spans[j + 1] - sub_min_spans[ci][j + 1]).max(0.0);
                let clamped = feed.clamp(-max_neg, max_pos);
                spans[j] -= clamped;
                spans[j + 1] += clamped;
            }
            if let Some((wi, wr)) = winch_a {
                let dtheta = scene.bodies[wi].angle - prev_angle[wi];
                let mut reel = wr * dtheta;
                if reel > 0.0 && geom_spans_after[0].len > spans[0] + 0.002 {
                    reel = 0.0;
                }
                let min_len = sub_min_spans[ci][0];
                let old_len = scene.cables[ci].length;
                let new_len = if reel > 0.0 {
                    (old_len - reel).max(min_len.min(old_len))
                } else {
                    (old_len - reel).min(60.0)
                };
                let delta = new_len - old_len;
                scene.cables[ci].length = new_len;
                spans[0] = (spans[0] + delta).max(0.15);
            }
            if let Some((wi, wr)) = winch_b {
                let dtheta = scene.bodies[wi].angle - prev_angle[wi];
                let last_idx = spans.len() - 1;
                let mut reel = wr * dtheta;
                if reel > 0.0 && geom_spans_after[last_idx].len > spans[last_idx] + 0.002 {
                    reel = 0.0;
                }
                let min_len = sub_min_spans[ci][last_idx];
                let old_len = scene.cables[ci].length;
                let new_len = if reel > 0.0 {
                    (old_len - reel).max(min_len.min(old_len))
                } else {
                    (old_len - reel).min(60.0)
                };
                let delta = new_len - old_len;
                scene.cables[ci].length = new_len;
                spans[last_idx] = (spans[last_idx] + delta).max(0.15);
            }
        }

        // 5. Derive velocities from solved positions.
        for (i, b) in scene.bodies.iter_mut().enumerate() {
            if !b.is_static {
                b.vel = (b.pos - prev_pos[i]) * inv_h;
                b.omega = (b.angle - prev_angle[i]) * inv_h;
            }
        }

        // 6. XPBD Velocity Pass: pin angular motors, circuit-powered motors, restitution, and kinetic friction.
        for (pi, pin) in scene.pins.iter().enumerate() {
            if !pin.motor_enabled || pin.max_motor_torque <= 0.0 {
                continue;
            }
            let tau = apply_electric_motor_impulse(
                &mut scene.bodies,
                &id_map,
                pin,
                pin.motor_speed,
                pin.max_motor_torque,
                h,
            );
            sum_pin_motor_torque[pi] += tau;
        }
        for (pid, target_w, max_tau) in &motor_drives {
            if let Some(pi) = scene.pins.iter().position(|p| p.id == *pid) {
                let tau = apply_electric_motor_impulse(
                    &mut scene.bodies,
                    &id_map,
                    &scene.pins[pi],
                    *target_w,
                    *max_tau,
                    h,
                );
                sum_pin_motor_torque[pi] += tau;
            }
        }
        prev_contacted.clear();
        for c in &contacts {
            prev_contacted.insert(scene.bodies[c.body_a].id);
            prev_contacted.insert(scene.bodies[c.body_b].id);
        }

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
                        let pulley_contact =
                            matches!(scene.bodies[ia].shape, Shape::Pulley { .. })
                                || matches!(scene.bodies[ib].shape, Shape::Pulley { .. });
                        let mu_k = if pulley_contact {
                            0.02
                        } else {
                            (scene.bodies[ia].mu_k * scene.bodies[ib].mu_k)
                                .max(0.0)
                                .sqrt()
                        };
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
                if geom.pulley_grads.is_empty() {
                    continue;
                }
                if let Some((idx_a, pa)) =
                    anchor_world_and_idx(&scene.bodies, &id_map, scene.cables[ci].a)
                {
                    let va = anchor_vel(&scene.bodies, idx_a, pa);
                    let first_pulley_vel = scene.bodies[geom.pulley_grads[0].body_idx].vel;
                    let rope_speed = (va - first_pulley_vel).dot(-geom.grad_a);
                    for pg in &geom.pulley_grads {
                        if scene.bodies[pg.body_idx].inv_inertia() <= 1e-12 {
                            scene.bodies[pg.body_idx].pulley_spin +=
                                pg.side * rope_speed * h / pg.radius.max(0.05);
                        }
                    }
                }
            }
        }

        // Solve closed-loop rotational drive belts connecting X >= 2 belt connectors.
        if !scene.belts.is_empty() {
            let belt_passes = if scene.belts.len() > 1 { 2 } else { 1 };
            for pass in 0..belt_passes {
                let advance_visual = pass + 1 == belt_passes;
                for bi in 0..scene.belts.len() {
                    let (v_belt, tension) =
                        solve_belt_substep(scene, bi, &id_map, &conn_id_map, h, advance_visual);
                    sum_belt_tension[bi] += tension;
                    if advance_visual {
                        sum_belt_speed[bi] += v_belt;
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

    let inv_sub = 1.0 / substeps as f64;
    telemetry.sim_time += frame_dt;
    telemetry.bodies.clear();
    telemetry.springs.clear();
    telemetry.cables.clear();
    telemetry.belts.clear();
    telemetry.rods.clear();
    telemetry.pins.clear();
    telemetry.circuits.clear();
    telemetry.electric_devices.clear();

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
        let buoyancy = sum_buoyancy[i] * inv_sub;
        let reaction = sum_reaction[i] * inv_sub;
        let net = grav + normal + friction + tension + elastic + applied + buoyancy + reaction;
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
                buoyancy,
                reaction,
                net,
                accel,
                contact_normal_dir: last_contact_normal[i],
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

    for (bi, belt) in scene.belts.iter().enumerate() {
        if let Some(geom) = compute_belt_geometry(scene, belt) {
            telemetry.belts.insert(
                belt.id,
                BeltTelemetry {
                    current_length: geom.length,
                    belt_speed: sum_belt_speed[bi] * inv_sub,
                    tension: sum_belt_tension[bi] * inv_sub,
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
                motor_torque: sum_pin_motor_torque[pi] * inv_sub,
            },
        );
    }

    telemetry.total_ek = total_ek;
    telemetry.total_ep_grav = total_ep_grav;
    telemetry.total_ep_elastic = total_ep_elastic;
    telemetry.circuits = last_circuit_tels;
    telemetry.electric_devices = prev_dev_tel;
    telemetry.record_history(scene);
}

/// Solves rotational impulse exchange across all `BeltConnector`s in `scene.belts[bi]`
/// conserving net belt impulse (`sum J_i = 0`) with per-sheave slip clamping (`|J_i| <= max_force * h`).
/// Returns `(belt_speed_m_s, transmitted_tension_N)`.
fn solve_belt_substep(
    scene: &mut Scene,
    bi: usize,
    id_map: &HashMap<u64, usize>,
    conn_id_map: &HashMap<u64, usize>,
    h: f64,
    advance_visual: bool,
) -> (f64, f64) {
    struct DynNode {
        body_idx: usize,
        side: f64,
        radius: f64,
        inv_i: f64,
        eff_mass: f64,
        rim_vel: f64,
    }

    let (nodes, grip, max_force) = {
        let belt = &scene.belts[bi];
        if belt.nodes.len() < 2 {
            return (0.0, 0.0);
        }
        (
            belt.nodes.clone(),
            belt.grip.clamp(0.0, 1.0),
            belt.max_force.max(0.0),
        )
    };

    let mut dyn_nodes: Vec<DynNode> = Vec::with_capacity(nodes.len());
    let mut idlers: Vec<(usize, Option<usize>, f64, f64)> = Vec::new();

    for node in &nodes {
        let Some(&conn_idx) = conn_id_map.get(&node.connector_id) else {
            continue;
        };
        let conn = &scene.belt_connectors[conn_idx];
        let r = conn.radius.max(0.05);
        let s = if node.side >= 0.0 { 1.0 } else { -1.0 };
        let b_idx_opt = conn.body_id.and_then(|bid| id_map.get(&bid).copied());

        if let Some(b_idx) = b_idx_opt {
            let inv_i = scene.bodies[b_idx].inv_inertia();
            if inv_i > 1e-12 {
                if !dyn_nodes.iter().any(|d| d.body_idx == b_idx) {
                    let eff_mass = 1.0 / (inv_i * r * r);
                    let rim_vel = s * r * scene.bodies[b_idx].omega;
                    dyn_nodes.push(DynNode {
                        body_idx: b_idx,
                        side: s,
                        radius: r,
                        inv_i,
                        eff_mass,
                        rim_vel,
                    });
                }
                continue;
            }
        }
        idlers.push((conn_idx, b_idx_opt, s, r));
    }

    let (v_belt, tension) = if dyn_nodes.is_empty() {
        (0.0, 0.0)
    } else if dyn_nodes.len() == 1 {
        (dyn_nodes[0].rim_vel, 0.0)
    } else {
        let n = dyn_nodes.len();
        let j_lim = max_force * h;
        let total_m: f64 = dyn_nodes.iter().map(|d| d.eff_mass).sum();
        if grip <= 1e-6 || j_lim <= 1e-12 || total_m <= 1e-12 {
            let v_avg = dyn_nodes.iter().map(|d| d.eff_mass * d.rim_vel).sum::<f64>()
                / total_m.max(1e-12);
            (v_avg, 0.0)
        } else {
            let mut clamped: Vec<Option<f64>> = vec![None; n];
            let mut v_cand = 0.0;
            for _ in 0..=n {
                let mut sum_m = 0.0;
                let mut sum_mu = 0.0;
                let mut sum_jc = 0.0;
                for (k, d) in dyn_nodes.iter().enumerate() {
                    if let Some(jc) = clamped[k] {
                        sum_jc += jc;
                    } else {
                        sum_m += d.eff_mass;
                        sum_mu += d.eff_mass * d.rim_vel;
                    }
                }
                if sum_m <= 1e-12 {
                    break;
                }
                v_cand = (sum_mu - sum_jc / grip) / sum_m;
                let mut worst_idx = None;
                let mut worst_excess = 1e-12;
                let mut worst_j = 0.0;
                for (k, d) in dyn_nodes.iter().enumerate() {
                    if clamped[k].is_none() {
                        let jk = grip * d.eff_mass * (v_cand - d.rim_vel);
                        let excess = jk.abs() - j_lim;
                        if excess > worst_excess {
                            worst_excess = excess;
                            worst_idx = Some(k);
                            worst_j = jk.clamp(-j_lim, j_lim);
                        }
                    }
                }
                if let Some(wi) = worst_idx {
                    clamped[wi] = Some(worst_j);
                } else {
                    break;
                }
            }

            let mut abs_j_sum = 0.0;
            for (k, d) in dyn_nodes.iter().enumerate() {
                let jk = clamped[k].unwrap_or_else(|| {
                    (grip * d.eff_mass * (v_cand - d.rim_vel)).clamp(-j_lim, j_lim)
                });
                scene.bodies[d.body_idx].omega += d.side * d.radius * jk * d.inv_i;
                abs_j_sum += jk.abs();
            }
            let v_post = dyn_nodes
                .iter()
                .map(|d| d.eff_mass * (d.side * d.radius * scene.bodies[d.body_idx].omega))
                .sum::<f64>()
                / total_m;
            (v_post, 0.5 * abs_j_sum / h.max(1e-9))
        }
    };

    if advance_visual {
        scene.belts[bi].visual_offset += v_belt * h;
        for (conn_idx, b_idx_opt, s, r) in idlers {
            let dtheta = s * v_belt * h / r;
            scene.belt_connectors[conn_idx].idler_spin += dtheta;
            if let Some(b_idx) = b_idx_opt {
                if matches!(scene.bodies[b_idx].shape, Shape::Pulley { .. }) {
                    scene.bodies[b_idx].pulley_spin += dtheta;
                }
            }
        }
    }

    (v_belt, tension)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{AppliedForce, Cable, FluidZone, PinJoint, PulleyWaypoint, Rod, Spring};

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
        let mut b = Body::new(
            id,
            "m",
            Shape::Box {
                width: 1.0,
                height: 1.0,
            },
            Vec2::new(0.0, 20.0),
        );
        b.mass = 3.0;
        scene.bodies.push(b);

        run_for(&mut scene, 1.0);
        let b = scene.body(id).unwrap();
        assert!((b.vel.y - (-10.0)).abs() < 0.05, "vy={}", b.vel.y);
        assert!((b.pos.y - 15.0).abs() < 0.05, "y={}", b.pos.y);
    }

    #[test]
    fn spring_shm_conserves_energy_and_period() {
        let mut scene = Scene::default();
        scene.settings.gravity = 0.0;
        let id = scene.alloc_id();
        let mut b = Body::new(
            id,
            "m",
            Shape::Box {
                width: 0.6,
                height: 0.6,
            },
            Vec2::new(3.0, 0.0),
        );
        b.mass = 1.0;
        scene.bodies.push(b);

        let sid = scene.alloc_id();
        let k = 4.0 * std::f64::consts::PI * std::f64::consts::PI;
        scene.springs.push(Spring {
            id: sid,
            label: "k".into(),
            a: Anchor::World(Vec2::ZERO),
            b: Anchor::Body {
                body_id: id,
                local: Vec2::ZERO,
            },
            k,
            rest_length: 2.0,
            damping: 0.0,
            tension_only: false,
            color: [220, 120, 30],
        });

        let initial_e = 0.5 * k * 1.0 * 1.0;
        let tel = run_for(&mut scene, 1.0);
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
        let angle = 30.0_f64.to_radians();
        let base = 10.0;
        let height = base * angle.tan();

        let mut s_static = Scene::default();
        s_static.settings.gravity = 10.0;
        let rid = s_static.alloc_id();
        let mut ramp = Body::new(
            rid,
            "Ramp",
            Shape::Ramp {
                base,
                height,
                flip: false,
            },
            Vec2::new(0.0, height / 3.0),
        );
        ramp.mu_s = 0.70;
        ramp.mu_k = 0.60;
        s_static.bodies.push(ramp);

        let ramp_ref = &s_static.bodies[0];
        let slope_mid = ramp_ref.local_to_world(Vec2::new(base / 6.0, height / 6.0));
        let slope_normal = Vec2::new(angle.sin(), angle.cos());
        let bid = s_static.alloc_id();
        let mut blk = Body::new(
            bid,
            "m",
            Shape::Box {
                width: 1.0,
                height: 0.6,
            },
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
        let mut m1 = Body::new(
            m1_id,
            "m1",
            Shape::Box {
                width: 0.8,
                height: 0.8,
            },
            Vec2::new(-0.5, 3.0),
        );
        m1.mass = 2.0;
        m1.lock_rotation = true;
        scene.bodies.push(m1);

        let m2_id = scene.alloc_id();
        let mut m2 = Body::new(
            m2_id,
            "m2",
            Shape::Box {
                width: 0.8,
                height: 0.8,
            },
            Vec2::new(0.5, 3.0),
        );
        m2.mass = 3.0;
        m2.lock_rotation = true;
        scene.bodies.push(m2);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "T".into(),
            a: Anchor::Body {
                body_id: m1_id,
                local: Vec2::new(0.0, 0.4),
            },
            b: Anchor::Body {
                body_id: m2_id,
                local: Vec2::new(0.0, 0.4),
            },
            pulleys: vec![PulleyWaypoint {
                body_id: pid,
                side: -1.0,
                wrapped: true,
            }],
            length: 0.0,
            color: [70, 70, 75],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let tel = run_for(&mut scene, 0.5);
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

        let mp_id = scene.alloc_id();
        let mut mp = Body::new(
            mp_id,
            "Pm",
            Shape::Pulley { radius: 0.5 },
            Vec2::new(0.0, 2.0),
        );
        mp.is_static = false;
        mp.mass = 4.0;
        mp.lock_rotation = true;
        scene.bodies.push(mp);

        let fp_id = scene.alloc_id();
        let fp = Body::new(
            fp_id,
            "Pf",
            Shape::Pulley { radius: 0.5 },
            Vec2::new(1.0, 6.0),
        );
        scene.bodies.push(fp);

        let cw_id = scene.alloc_id();
        let mut cw = Body::new(
            cw_id,
            "m",
            Shape::Box {
                width: 0.6,
                height: 0.6,
            },
            Vec2::new(1.5, 3.0),
        );
        cw.mass = 1.0;
        cw.lock_rotation = true;
        scene.bodies.push(cw);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "T".into(),
            a: Anchor::World(Vec2::new(-0.5, 6.0)),
            b: Anchor::Body {
                body_id: cw_id,
                local: Vec2::new(0.0, 0.3),
            },
            pulleys: vec![
                PulleyWaypoint {
                    body_id: mp_id,
                    side: 1.0,
                    wrapped: true,
                },
                PulleyWaypoint {
                    body_id: fp_id,
                    side: -1.0,
                    wrapped: true,
                },
            ],
            length: 0.0,
            color: [70, 70, 75],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let tel = run_for(&mut scene, 0.4);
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
        let mut a = Body::new(
            a_id,
            "A",
            Shape::Circle { radius: 0.5 },
            Vec2::new(-2.0, 0.0),
        );
        a.mass = 1.0;
        a.vel = Vec2::new(4.0, 0.0);
        a.restitution = 1.0;
        a.mu_s = 0.0;
        a.mu_k = 0.0;
        scene.bodies.push(a);

        let b_id = scene.alloc_id();
        let mut b = Body::new(
            b_id,
            "B",
            Shape::Circle { radius: 0.5 },
            Vec2::new(0.0, 0.0),
        );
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
            b: Anchor::Body {
                body_id: bid,
                local: Vec2::ZERO,
            },
            length,
            color: [60, 60, 70],
        });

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
    fn archimedes_buoyancy_equilibrium_and_apparent_weight() {
        let mut scene = Scene::default();
        scene.settings.gravity = 10.0;

        // Water zone: surface at y = 4.0 (center y=2.0, height=4.0), density = 2.0 kg/m^2.
        let fid = scene.alloc_id();
        let mut water = FluidZone::new(fid, "Water", Vec2::new(0.0, 2.0), 10.0, 4.0);
        water.density = 2.0;
        water.drag = 4.0;
        scene.fluids.push(water);

        // 1x1m block of mass 1.0 kg -> floats at 50% submerged (center at y = 4.0)!
        let bid = scene.alloc_id();
        let mut blk = Body::new(
            bid,
            "Wood",
            Shape::Box {
                width: 1.0,
                height: 1.0,
            },
            Vec2::new(0.0, 3.7),
        );
        blk.mass = 1.0;
        blk.lock_rotation = true;
        scene.bodies.push(blk);

        let tel = run_for(&mut scene, 4.0);
        let b = scene.body(bid).unwrap();
        let bt = tel.bodies.get(&bid).unwrap();
        assert!(
            (b.pos.y - 4.0).abs() < 0.05,
            "floating equilibrium y={}, expected=4.0",
            b.pos.y
        );
        assert!(
            (bt.buoyancy.y - 10.0).abs() < 0.3,
            "buoyancy={}, expected=10.0 N",
            bt.buoyancy.y
        );
    }

    #[test]
    fn motorized_pin_joint_reaches_target_angular_speed() {
        let mut scene = Scene::default();
        scene.settings.gravity = 0.0;
        let wid = scene.alloc_id();
        let mut wheel = Body::new(wid, "Wheel", Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        wheel.mass = 2.0;
        scene.bodies.push(wheel);

        let pid = scene.alloc_id();
        let mut pin = PinJoint::new(
            pid,
            "Motor",
            Anchor::World(Vec2::ZERO),
            Anchor::Body {
                body_id: wid,
                local: Vec2::ZERO,
            },
        );
        pin.motor_enabled = true;
        pin.motor_speed = 6.0;
        pin.max_motor_torque = 25.0;
        scene.pins.push(pin);

        run_for(&mut scene, 0.5);
        let omega = scene.body(wid).unwrap().omega;
        assert!((omega - 6.0).abs() < 0.05, "omega={omega}, expected=6.0");
    }

    #[test]
    fn harmonic_force_drives_resonance_amplitude_growth() {
        let mut scene = Scene::default();
        scene.settings.gravity = 0.0;
        let bid = scene.alloc_id();
        let mut b = Body::new(
            bid,
            "m",
            Shape::Box {
                width: 0.5,
                height: 0.5,
            },
            Vec2::new(2.0, 0.0),
        );
        b.mass = 1.0;
        scene.bodies.push(b);

        // Natural frequency f0 = 1.0 Hz -> k = (2*pi)^2.
        let k = 4.0 * std::f64::consts::PI * std::f64::consts::PI;
        let sid = scene.alloc_id();
        scene.springs.push(Spring {
            id: sid,
            label: "k".into(),
            a: Anchor::World(Vec2::ZERO),
            b: Anchor::Body {
                body_id: bid,
                local: Vec2::ZERO,
            },
            k,
            rest_length: 2.0,
            damping: 0.05,
            tension_only: false,
            color: [220, 120, 30],
        });

        let fid = scene.alloc_id();
        scene.forces.push(AppliedForce {
            id: fid,
            label: "F(t)".into(),
            body_id: bid,
            local_point: Vec2::ZERO,
            magnitude: 4.0,
            angle_deg: 0.0,
            local_frame: false,
            enabled: true,
            frequency_hz: 1.0,
            phase_deg: 0.0,
            color: [220, 50, 50],
        });

        let tel = run_for(&mut scene, 3.0);
        let max_disp = tel
            .body_history
            .get(&bid)
            .unwrap()
            .iter()
            .map(|s| (s.x - 2.0).abs())
            .fold(0.0_f64, f64::max);
        assert!(max_disp > 0.6, "resonant amplitude grew to {max_disp}");
    }

    #[test]
    fn projectile_preview_matches_analytical_range() {
        // v0 = 10 m/s at 45 deg, g = 10 -> R = v0^2 * sin(90)/g = 10.0 m, h_max = 2.5 m!
        let v0 = Vec2::from_angle(45.0_f64.to_radians()) * 10.0;
        let (_, apex, impact) = compute_projectile_preview(Vec2::ZERO, v0, 10.0, 0.0, 0.0);
        let hit = impact.expect("should hit ground y=0");
        assert!((apex.y - 2.5).abs() < 0.08, "apex y={}", apex.y);
        assert!((hit.x - 10.0).abs() < 0.15, "range x={}", hit.x);
    }

    #[test]
    fn concave_static_polygon_bowl_catches_dynamic_ball_and_star() {
        let mut scene = crate::presets::build_preset(crate::presets::PresetId::CustomPolygons);
        run_for(&mut scene, 3.0);
        // Dynamic star & hexagon must rest inside the concave static bowl floor (y between 0.5 and 3.0).
        for label in ["Hexagon", "Pentagon", "Star"] {
            let b = scene.bodies.iter().find(|x| x.label == label).unwrap();
            assert!(
                b.pos.y > 0.5 && b.pos.y < 3.5 && b.pos.x.abs() < 4.5,
                "{label} escaped bowl: pos={:?}",
                b.pos
            );
            assert!(
                b.vel.length() < 1.5,
                "{label} still unstable: vel={:?}",
                b.vel
            );
        }
    }

    #[test]
    fn cable_over_pulley_does_not_explode_when_block_touches_pulley() {
        for (case_name, m2_mass, m1_shift) in [
            ("default_20s", 2.5, 0.0),
            ("m1_slams_into_pulley", 15.0, 2.5),
            ("m1_starts_touching_pulley", 2.5, 3.85),
            ("m1_overlaps_pulley", 2.5, 4.40),
            ("m2_slams_into_pulley", 0.1, 0.0),
        ] {
            let mut scene =
                crate::presets::build_preset(crate::presets::PresetId::InclinedPlanePulley);
            let ground_idx = scene.bodies.iter().position(|b| b.label == "Ground").unwrap();
            let m1_idx = scene.bodies.iter().position(|b| b.label == "m1").unwrap();
            let m2_idx = scene.bodies.iter().position(|b| b.label == "m2").unwrap();
            if m1_shift > 0.0 {
                let ang = 30.0_f64.to_radians();
                let dir = Vec2::new(ang.cos(), ang.sin());
                scene.bodies[m1_idx].pos += dir * m1_shift;
                if m2_mass > 5.0 {
                    scene.bodies[m2_idx].pos.y -= m1_shift;
                    scene.bodies[ground_idx].pos.y = -20.0;
                    scene.cables[0].length =
                        compute_cable_geometry(&scene, &scene.cables[0]).unwrap().length;
                }
            }
            scene.bodies[m2_idx].mass = m2_mass;
            let mut tel = SimTelemetry::default();
            for frame in 0..1200 {
                step_scene(&mut scene, &mut tel, 1.0 / 60.0);
                for b in &scene.bodies {
                    assert!(
                        b.pos.is_finite() && b.vel.is_finite(),
                        "{case_name} frame {frame}: non-finite body {}",
                        b.label
                    );
                    assert!(
                        b.pos.length() < 120.0 && b.vel.length() < 55.0,
                        "{case_name} frame {frame}: body {} exploded: pos={:?} vel={:?}",
                        b.label,
                        b.pos,
                        b.vel
                    );
                }
            }
        }

        {
            let mut scene =
                crate::presets::build_preset(crate::presets::PresetId::InclinedPlanePulley);
            let pulley_pos = scene.bodies.iter().find(|b| b.label == "Pulley").unwrap().pos;
            let m2_idx = scene.bodies.iter().position(|b| b.label == "m2").unwrap();
            scene.bodies[m2_idx].pos = pulley_pos + Vec2::new(0.25, -0.35);
            scene.bodies[m2_idx].mass = 0.2;
            let mut tel = SimTelemetry::default();
            for _frame in 0..900 {
                step_scene(&mut scene, &mut tel, 1.0 / 60.0);
                for b in &scene.bodies {
                    assert!(b.pos.is_finite() && b.vel.is_finite());
                    assert!(b.pos.length() < 40.0 && b.vel.length() < 25.0);
                }
            }
        }
        {
            let mut scene =
                crate::presets::build_preset(crate::presets::PresetId::InclinedPlanePulley);
            let m2_idx = scene.bodies.iter().position(|b| b.label == "m2").unwrap();
            scene.bodies[m2_idx].pos.y -= 1.0;
            let mut tel = SimTelemetry::default();
            for _frame in 0..900 {
                step_scene(&mut scene, &mut tel, 1.0 / 60.0);
                for b in &scene.bodies {
                    assert!(b.pos.is_finite() && b.vel.is_finite());
                    assert!(b.pos.length() < 40.0 && b.vel.length() < 25.0);
                }
            }
        }

        for preset in [
            crate::presets::PresetId::AtwoodMachine,
            crate::presets::PresetId::MovablePulley,
            crate::presets::PresetId::TableSpringPulley,
        ] {
            let mut scene = crate::presets::build_preset(preset);
            let mut tel = SimTelemetry::default();
            for frame in 0..900 {
                step_scene(&mut scene, &mut tel, 1.0 / 60.0);
                for b in &scene.bodies {
                    assert!(
                        b.pos.is_finite() && b.vel.is_finite(),
                        "{:?} frame {frame}: non-finite body {}",
                        preset,
                        b.label
                    );
                    assert!(
                        b.pos.length() < 40.0 && b.vel.length() < 25.0,
                        "{:?} frame {frame}: body {} exploded: pos={:?} vel={:?}",
                        preset,
                        b.label,
                        b.pos,
                        b.vel
                    );
                }
            }
        }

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
                pulleys: vec![PulleyWaypoint {
                    body_id: pid,
                    side: -1.0,
                    wrapped: true,
                }],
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

    #[test]
    fn interlocking_cogwheels_transmit_rotation_at_gear_ratio() {
        let mut scene = crate::presets::build_preset(crate::presets::PresetId::CogwheelGearTrain);
        let mut tel = SimTelemetry::default();
        let a1_0 = scene.bodies.iter().find(|b| b.label == "G1").unwrap().angle;
        let a2_0 = scene.bodies.iter().find(|b| b.label == "G2").unwrap().angle;
        let a3_0 = scene.bodies.iter().find(|b| b.label == "G3").unwrap().angle;

        // Simulate 3 seconds (180 frames) of 10T -> 20T -> 10T gear train driven at +2.6 rad/s.
        for _ in 0..180 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }

        let g1 = scene.bodies.iter().find(|b| b.label == "G1").unwrap();
        let g2 = scene.bodies.iter().find(|b| b.label == "G2").unwrap();
        let g3 = scene.bodies.iter().find(|b| b.label == "G3").unwrap();
        let d1 = g1.angle - a1_0;
        let d2 = g2.angle - a2_0;
        let d3 = g3.angle - a3_0;

        // Verify opposing spin directions and exact integrated angular transmission ratios (-0.5 and +1.0).
        assert!(d1 > 6.5 && g1.omega > 0.0, "driver G1 should rotate CCW: d1={d1:.3} w1={:.3}", g1.omega);
        assert!(g2.omega < 0.0, "reducer G2 should rotate CW: w2={:.3}", g2.omega);
        assert!(g3.omega > 0.0, "output G3 should rotate CCW: w3={:.3}", g3.omega);
        let ratio_12 = d2 / d1;
        let ratio_13 = d3 / d1;
        assert!(
            (ratio_12 - (-0.5)).abs() < 0.02,
            "expected integrated G2/G1 angle ratio ~ -0.5, got {ratio_12:.4} (d1={d1:.3}, d2={d2:.3})"
        );
        assert!(
            (ratio_13 - 1.0).abs() < 0.03,
            "expected integrated G3/G1 angle ratio ~ 1.0, got {ratio_13:.4} (d1={d1:.3}, d3={d3:.3})"
        );
    }

    #[test]
    fn wheel_grip_controls_hill_climbing_traction() {
        let run_cart_with_grip = |grip: f64| -> (f64, f64) {
            let mut scene = crate::presets::build_preset(crate::presets::PresetId::MotorizedCart);
            for b in &mut scene.bodies {
                if matches!(b.shape, Shape::Wheel { .. }) {
                    b.set_wheel_grip(grip);
                }
            }
            let mut tel = SimTelemetry::default();
            for _ in 0..240 {
                step_scene(&mut scene, &mut tel, 1.0 / 60.0);
            }
            let chassis = scene.bodies.iter().find(|b| b.label == "Chassis").unwrap();
            (chassis.pos.x, chassis.pos.y)
        };

        let (x_low, y_low) = run_cart_with_grip(0.05);
        let (x_high, y_high) = run_cart_with_grip(1.60);
        assert!(
            x_high > x_low + 2.0 && y_high > y_low + 0.5,
            "high-grip wheels should climb much farther than slick wheels: low=({x_low:.2}, {y_low:.2}) high=({x_high:.2}, {y_high:.2})"
        );
    }

    #[test]
    fn circuit_module_powers_motor_light_and_pump() {
        let mut scene = crate::presets::build_preset(crate::presets::PresetId::ElectricCircuitLab);
        let mut tel = SimTelemetry::default();
        for _ in 0..120 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }

        let fan_wheel = scene.bodies.iter().find(|b| b.label == "Fan Wheel").unwrap();
        assert!(
            fan_wheel.omega.abs() > 2.0,
            "motor powered by circuit box should spin wheel: omega={}",
            fan_wheel.omega
        );
        let float_ball = scene.bodies.iter().find(|b| b.label == "Float").unwrap();
        assert!(
            float_ball.pos.y > 2.0,
            "pump powered by circuit box should lift float upward: y={}",
            float_ball.pos.y
        );
        let lamp = scene
            .electric_devices
            .iter()
            .find(|d| d.kind == ElectricDeviceKind::Light)
            .unwrap();
        let lamp_tel = &tel.electric_devices[&lamp.id];
        assert!(lamp_tel.power > 2.0, "lamp should consume real power: {:?}", lamp_tel);
    }

    #[test]
    fn external_dynamo_on_cogwheel_pushes_power_into_circuit_input() {
        let mut scene = Scene::default();
        let cog_id = scene.alloc_id();
        let depth = crate::model::default_cogwheel_tooth_depth(1.0, 12);
        let mut cog = Body::new(
            cog_id,
            "Drive Cog",
            Shape::Cogwheel {
                radius: 1.0,
                teeth: 12,
                tooth_depth: depth,
            },
            Vec2::ZERO,
        );
        cog.mass = 4.0;
        cog.omega = 8.0;
        scene.bodies.push(cog);

        let pin_id = scene.alloc_id();
        scene.pins.push(crate::model::PinJoint::new(
            pin_id,
            "Cog Axle",
            Anchor::Body {
                body_id: cog_id,
                local: Vec2::ZERO,
            },
            Anchor::World(Vec2::ZERO),
        ));

        let dyn_id = scene.alloc_id();
        let mut dyn_dev =
            crate::model::ElectricDevice::new(dyn_id, "Cog Dynamo", ElectricDeviceKind::Dynamo, Vec2::ZERO);
        dyn_dev.target_pin_id = Some(pin_id);
        scene.electric_devices.push(dyn_dev);

        // DynamoLab template has an IN:Dynamo port feeding diode + cap + lamp + OUT port (no battery!).
        let schematic =
            crate::circuit::CircuitSchematic::from_template(crate::circuit::CircuitTemplate::DynamoLab);
        let in_port_id = schematic.workspace_input_ports()[0].0;
        let out_port_id = schematic.workspace_output_ports()[0].0;
        let cm_id = scene.alloc_id();
        let mut cm = crate::model::CircuitModule {
            id: cm_id,
            label: "Dynamo Box".to_string(),
            pos: Vec2::new(3.5, 0.0),
            schematic,
            in_links: Vec::new(),
            mounted_body: None,
        };
        cm.set_link(in_port_id, Some(CircuitInSource::Dynamo(dyn_id)));
        scene.circuits.push(cm);

        let lamp_id = scene.alloc_id();
        let mut lamp = crate::model::ElectricDevice::new(
            lamp_id,
            "Ext Lamp",
            ElectricDeviceKind::Light,
            Vec2::new(6.5, 0.0),
        );
        lamp.source_circuit_id = Some(cm_id);
        lamp.source_port_id = Some(out_port_id);
        scene.electric_devices.push(lamp);

        let mut tel = SimTelemetry::default();
        for _ in 0..30 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }

        let dyn_tel = &tel.electric_devices[&dyn_id];
        let lamp_tel = &tel.electric_devices[&lamp_id];
        assert!(
            dyn_tel.voltage > 8.0 && dyn_tel.power > 5.0,
            "external dynamo should push real power from spinning cogwheel: {dyn_tel:?}"
        );
        assert!(
            lamp_tel.power > 5.0,
            "circuit box should deliver dynamo input power to output lamp: {lamp_tel:?}"
        );
        assert!(
            scene.body(cog_id).unwrap().omega < 7.95,
            "electrical load should apply real braking torque to cogwheel: omega={}",
            scene.body(cog_id).unwrap().omega
        );
    }

    #[test]
    fn belt_geometry_matches_analytical_perimeter_and_crossed_tangents() {
        let open = compute_belt_geometry_from_sheaves(&[
            (Vec2::new(0.0, 0.0), 1.0, 1.0),
            (Vec2::new(4.0, 0.0), 1.0, 1.0),
        ])
        .unwrap();
        let expected_open = 8.0 + std::f64::consts::TAU;
        assert!(
            (open.length - expected_open).abs() < 1e-6,
            "open belt length {} != {expected_open}",
            open.length
        );

        let crossed = compute_belt_geometry_from_sheaves(&[
            (Vec2::new(0.0, 0.0), 1.0, 1.0),
            (Vec2::new(4.0, 0.0), 1.0, -1.0),
        ])
        .unwrap();
        let expected_crossed = 4.0 * 3.0_f64.sqrt() + 8.0 * std::f64::consts::FRAC_PI_3;
        assert!(
            (crossed.length - expected_crossed).abs() < 1e-6,
            "crossed belt length {} != {expected_crossed}",
            crossed.length
        );

        let tri_centers = [
            Vec2::new(0.0, 0.0),
            Vec2::new(4.0, 0.0),
            Vec2::new(2.0, 2.0 * 3.0_f64.sqrt()),
        ];
        let side = default_belt_wrap_side(&tri_centers);
        assert!(side > 0.0);
        let tri = compute_belt_geometry_from_sheaves(&[
            (tri_centers[0], 0.5, side),
            (tri_centers[1], 0.5, side),
            (tri_centers[2], 0.5, side),
        ])
        .unwrap();
        let expected_tri = 12.0 + std::f64::consts::PI;
        assert!(
            (tri.length - expected_tri).abs() < 1e-6,
            "3-connector belt length {} != {expected_tri}",
            tri.length
        );
    }

    #[test]
    fn multi_connector_belt_circuit_drives_cogwheel_pulley_wheel_and_dynamo() {
        use crate::model::{Belt, BeltConnector, BeltNode};

        let mut scene = Scene::default();
        scene.settings.gravity = 0.0;

        // 1. Motorized driver cogwheel.
        let driver_id = scene.alloc_id();
        let mut driver = Body::new(
            driver_id,
            "Driver Cog",
            Shape::Cogwheel {
                radius: 0.85,
                teeth: 12,
                tooth_depth: 0.14,
            },
            Vec2::new(0.0, 2.0),
        );
        driver.mass = 3.0;
        scene.bodies.push(driver);
        let p_drv = scene.alloc_id();
        let mut drv_pin = PinJoint::new(
            p_drv,
            "Drive Pin",
            Anchor::Body {
                body_id: driver_id,
                local: Vec2::ZERO,
            },
            Anchor::World(Vec2::new(0.0, 2.0)),
        );
        drv_pin.motor_enabled = true;
        drv_pin.motor_speed = 6.0;
        drv_pin.max_motor_torque = 120.0;
        scene.pins.push(drv_pin);

        // 2. Static idler pulley wheel.
        let pulley_id = scene.alloc_id();
        let pulley = Body::new(
            pulley_id,
            "Idler Pulley",
            Shape::Pulley { radius: 0.4 },
            Vec2::new(3.0, 4.0),
        );
        scene.bodies.push(pulley);

        // 3. Driven wheel (half connector radius, crossed wrap -> 2:1 step-up & reversed spin).
        let wheel_id = scene.alloc_id();
        let mut wheel = Body::new(
            wheel_id,
            "Driven Wheel",
            Shape::Wheel {
                radius: 0.55,
                grip: 1.0,
            },
            Vec2::new(6.0, 2.0),
        );
        wheel.mass = 1.5;
        scene.bodies.push(wheel);
        let p_whl = scene.alloc_id();
        scene.pins.push(PinJoint::new(
            p_whl,
            "Wheel Pin",
            Anchor::Body {
                body_id: wheel_id,
                local: Vec2::ZERO,
            },
            Anchor::World(Vec2::new(6.0, 2.0)),
        ));

        // 4. Output cogwheel with external Dynamo feeding a DynamoLab circuit + Lamp.
        let out_cog_id = scene.alloc_id();
        let mut out_cog = Body::new(
            out_cog_id,
            "Dynamo Cog",
            Shape::Cogwheel {
                radius: 0.85,
                teeth: 12,
                tooth_depth: 0.14,
            },
            Vec2::new(3.0, 0.0),
        );
        out_cog.mass = 2.0;
        scene.bodies.push(out_cog);
        let p_out = scene.alloc_id();
        scene.pins.push(PinJoint::new(
            p_out,
            "Dynamo Pin",
            Anchor::Body {
                body_id: out_cog_id,
                local: Vec2::ZERO,
            },
            Anchor::World(Vec2::new(3.0, 0.0)),
        ));

        // Mount 4 belt connectors and close a 4-connector belt circuit.
        let c1 = scene.alloc_id();
        let mut bc1 = BeltConnector::new_on_body(c1, "BC1", scene.body(driver_id).unwrap(), Vec2::ZERO);
        bc1.radius = 0.6;
        let c2 = scene.alloc_id();
        let bc2 = BeltConnector::new_on_body(c2, "BC2", scene.body(pulley_id).unwrap(), Vec2::ZERO);
        let c3 = scene.alloc_id();
        let mut bc3 = BeltConnector::new_on_body(c3, "BC3", scene.body(wheel_id).unwrap(), Vec2::ZERO);
        bc3.radius = 0.3;
        let c4 = scene.alloc_id();
        let mut bc4 = BeltConnector::new_on_body(c4, "BC4", scene.body(out_cog_id).unwrap(), Vec2::ZERO);
        bc4.radius = 0.6;
        scene.belt_connectors.extend([bc1, bc2, bc3, bc4]);

        let belt_id = scene.alloc_id();
        let belt = Belt::new(
            belt_id,
            "Main Belt",
            vec![
                BeltNode { connector_id: c1, side: 1.0 },
                BeltNode { connector_id: c4, side: 1.0 },
                BeltNode { connector_id: c3, side: -1.0 },
                BeltNode { connector_id: c2, side: 1.0 },
            ],
        );
        scene.belts.push(belt);

        // External dynamo on out_cog -> DynamoLab circuit -> Lamp.
        let dyn_id = scene.alloc_id();
        let mut dyn_dev = crate::model::ElectricDevice::new(
            dyn_id,
            "Belt Dynamo",
            ElectricDeviceKind::Dynamo,
            Vec2::ZERO,
        );
        dyn_dev.target_pin_id = Some(p_out);
        scene.electric_devices.push(dyn_dev);

        let schematic = crate::circuit::CircuitSchematic::from_template(
            crate::circuit::CircuitTemplate::DynamoLab,
        );
        let in_port_id = schematic.workspace_input_ports()[0].0;
        let out_port_id = schematic.workspace_output_ports()[0].0;
        let cm_id = scene.alloc_id();
        let mut cm = crate::model::CircuitModule {
            id: cm_id,
            label: "Circuit Box".to_string(),
            pos: Vec2::new(6.5, 0.0),
            schematic,
            in_links: Vec::new(),
            mounted_body: None,
        };
        cm.set_link(in_port_id, Some(CircuitInSource::Dynamo(dyn_id)));
        scene.circuits.push(cm);

        let lamp_id = scene.alloc_id();
        let mut lamp = crate::model::ElectricDevice::new(
            lamp_id,
            "Belt Lamp",
            ElectricDeviceKind::Light,
            Vec2::new(9.0, 0.0),
        );
        lamp.source_circuit_id = Some(cm_id);
        lamp.source_port_id = Some(out_port_id);
        scene.electric_devices.push(lamp);

        let mut tel = SimTelemetry::default();
        for _ in 0..90 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }

        let w_drv = scene.body(driver_id).unwrap().omega;
        let w_whl = scene.body(wheel_id).unwrap().omega;
        let w_out = scene.body(out_cog_id).unwrap().omega;
        let p_spin = scene.body(pulley_id).unwrap().pulley_spin;
        let b_tel = &tel.belts[&belt_id];
        let lamp_tel = &tel.electric_devices[&lamp_id];

        assert!((w_drv - 6.0).abs() < 0.3, "driver omega={w_drv}");
        assert!(
            (w_whl - (-12.0)).abs() < 0.7,
            "crossed 0.6:0.3 wheel should spin at ~ -12 rad/s, got {w_whl}"
        );
        assert!(
            (w_out - 6.0).abs() < 0.4,
            "1:1 output dynamo cog should spin at ~ 6 rad/s, got {w_out}"
        );
        assert!(
            p_spin > 5.0,
            "static idler pulley should spin visually with belt, got {p_spin}"
        );
        assert!(
            (b_tel.belt_speed - 3.6).abs() < 0.3 && b_tel.tension > 0.5,
            "belt telemetry mismatch: {b_tel:?}"
        );
        assert!(
            lamp_tel.power > 3.0,
            "belt-driven dynamo should power circuit lamp: {lamp_tel:?}"
        );
    }

    #[test]
    fn motorized_traction_pulley_lifts_heavy_elevator_and_holds_brake() {
        let mut scene = Scene::default();
        let p_pos = Vec2::new(0.0, 8.0);
        let p_rad = 0.5;
        let pid = scene.alloc_id();
        scene
            .bodies
            .push(Body::new(pid, "Hoist Pulley", Shape::Pulley { radius: p_rad }, p_pos));
        let axle_id = scene.ensure_pulley_rotatable(pid).unwrap();
        let axle = scene.pins.iter_mut().find(|p| p.id == axle_id).unwrap();
        axle.motor_enabled = true;
        // Elevator car hangs on left (side = -1.0 CW over top), so CW omega = -4 rad/s lifts car UP at ~2 m/s.
        axle.motor_speed = -4.0;
        axle.max_motor_torque = 120.0;

        let car_id = scene.alloc_id();
        let mut car = Body::new(
            car_id,
            "Elevator Car",
            Shape::Box {
                width: 0.9,
                height: 0.9,
            },
            Vec2::new(-p_rad, 2.0),
        );
        car.mass = 4.0;
        scene.bodies.push(car);

        let cw_id = scene.alloc_id();
        let mut cw = Body::new(
            cw_id,
            "Counterweight",
            Shape::Box {
                width: 0.6,
                height: 0.7,
            },
            Vec2::new(p_rad, 5.5),
        );
        cw.mass = 2.0;
        scene.bodies.push(cw);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "Lift Cable".into(),
            a: Anchor::Body {
                body_id: car_id,
                local: Vec2::new(0.0, 0.45),
            },
            b: Anchor::Body {
                body_id: cw_id,
                local: Vec2::new(0.0, 0.35),
            },
            pulleys: vec![PulleyWaypoint {
                body_id: pid,
                side: -1.0,
                wrapped: true,
            }],
            length: 0.0,
            color: [90, 102, 120],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let mut tel = SimTelemetry::default();
        // Phase 1: Lift heavy 4 kg elevator car UP for 1.5 s (should climb ~3.0 m while 2 kg counterweight lowers ~3.0 m).
        for _ in 0..90 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let y_lifted = scene.body(car_id).unwrap().pos.y;
        let cw_lowered = scene.body(cw_id).unwrap().pos.y;
        let t_car = tel.bodies[&car_id].tension.y;
        let t_cw = tel.bodies[&cw_id].tension.y;
        assert!(
            y_lifted > 4.6 && y_lifted < 5.3,
            "expected elevator car near y~5.0 m, got {y_lifted}"
        );
        assert!(
            cw_lowered < 2.9 && cw_lowered > 2.1,
            "expected counterweight near y~2.5 m, got {cw_lowered}"
        );
        assert!(
            t_car > t_cw + 12.0,
            "driven traction pulley must sustain unequal tensions: T_car={t_car}, T_cw={t_cw}"
        );

        // Phase 2: Motor brake (motor_speed = 0.0) for 1.0 s -> elevator holds position with minimal drift.
        scene.pins.iter_mut().find(|p| p.id == axle_id).unwrap().motor_speed = 0.0;
        for _ in 0..60 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let y_braked = scene.body(car_id).unwrap().pos.y;
        assert!(
            (y_braked - y_lifted).abs() < 0.08,
            "motor brake should hold heavy elevator steady: lifted={y_lifted}, braked={y_braked}"
        );

        // Phase 3: Reverse motor (+3.0 rad/s CCW) for 1.0 s -> elevator lowers smoothly (~1.5 m).
        scene.pins.iter_mut().find(|p| p.id == axle_id).unwrap().motor_speed = 3.0;
        for _ in 0..60 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let y_desc = scene.body(car_id).unwrap().pos.y;
        assert!(
            y_desc < y_braked - 1.1,
            "reversing pulley motor should lower elevator: braked={y_braked}, desc={y_desc}"
        );
    }

    #[test]
    fn belt_driven_winch_pulley_lifts_single_rope_elevator() {
        use crate::model::{Belt, BeltConnector, BeltNode};

        let mut scene = Scene::default();
        // Motorized driver cogwheel on left.
        let cog_pos = Vec2::new(-3.0, 7.0);
        let cog_id = scene.alloc_id();
        let mut cog = Body::new(
            cog_id,
            "Drive Cog",
            Shape::Cogwheel {
                radius: 0.75,
                teeth: 12,
                tooth_depth: 0.12,
            },
            cog_pos,
        );
        cog.mass = 3.0;
        scene.bodies.push(cog);
        let cog_pin_id = scene.alloc_id();
        let mut cog_pin = PinJoint::new(
            cog_pin_id,
            "Cog Motor",
            Anchor::Body {
                body_id: cog_id,
                local: Vec2::ZERO,
            },
            Anchor::World(cog_pos),
        );
        cog_pin.motor_enabled = true;
        cog_pin.motor_speed = 5.0;
        cog_pin.max_motor_torque = 140.0;
        scene.pins.push(cog_pin);

        // Rotatable winch pulley on right (NO motor of its own — driven strictly by Belt!).
        let pul_pos = Vec2::new(1.5, 7.0);
        let pul_id = scene.alloc_id();
        scene
            .bodies
            .push(Body::new(pul_id, "Winch Pulley", Shape::Pulley { radius: 0.45 }, pul_pos));
        scene.ensure_pulley_rotatable(pul_id).unwrap();

        // Connect cogwheel and winch pulley with a Belt.
        let bc1_id = scene.alloc_id();
        let mut bc1 = BeltConnector::new_on_body(bc1_id, "BC1", scene.body(cog_id).unwrap(), Vec2::ZERO);
        bc1.radius = 0.45;
        let bc2_id = scene.alloc_id();
        let mut bc2 = BeltConnector::new_on_body(bc2_id, "BC2", scene.body(pul_id).unwrap(), Vec2::ZERO);
        bc2.radius = 0.45;
        scene.belt_connectors.extend([bc1, bc2]);

        let belt_id = scene.alloc_id();
        scene.belts.push(Belt::new(
            belt_id,
            "Hoist Belt",
            vec![
                BeltNode { connector_id: bc1_id, side: 1.0 },
                BeltNode { connector_id: bc2_id, side: 1.0 },
            ],
        ));

        // Single-rope cargo lift anchored directly to the winch pulley (no counterweight!).
        let car_id = scene.alloc_id();
        let mut car = Body::new(
            car_id,
            "Cargo Lift",
            Shape::Box {
                width: 1.0,
                height: 0.8,
            },
            Vec2::new(1.5, 2.0),
        );
        car.mass = 3.0;
        scene.bodies.push(car);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "Winch Rope".into(),
            a: Anchor::Body {
                body_id: pul_id,
                local: Vec2::ZERO,
            },
            b: Anchor::Body {
                body_id: car_id,
                local: Vec2::new(0.0, 0.4),
            },
            pulleys: Vec::new(),
            length: 0.0,
            color: [90, 102, 120],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let mut tel = SimTelemetry::default();
        for _ in 0..90 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }

        let car_y = scene.body(car_id).unwrap().pos.y;
        let pul_w = scene.body(pul_id).unwrap().omega;
        // Expected lift: omega ~5 rad/s * R 0.45 m * 1.5 s ~ 3.375 m -> y ~ 5.3 m.
        assert!(
            car_y > 4.7 && car_y < 5.7,
            "belt-driven winch pulley should lift cargo car to ~5.3 m, got y={car_y}, pul_w={pul_w}"
        );
        assert!(
            scene.cables[0].length < 2.2,
            "winch cable length should shorten as it spools in: L={}",
            scene.cables[0].length
        );
    }

    #[test]
    fn electric_circuit_motor_on_pulley_drives_elevator() {
        let mut scene = Scene::default();
        let pul_pos = Vec2::new(0.0, 7.5);
        let pul_id = scene.alloc_id();
        scene
            .bodies
            .push(Body::new(pul_id, "Electric Winch", Shape::Pulley { radius: 0.45 }, pul_pos));
        let axle_id = scene.ensure_pulley_rotatable(pul_id).unwrap();

        let schematic = crate::circuit::CircuitSchematic::from_template(
            crate::circuit::CircuitTemplate::MotorDrive,
        );
        let out_port = schematic.workspace_output_ports()[0].0;
        let cm_id = scene.alloc_id();
        scene.circuits.push(crate::model::CircuitModule {
            id: cm_id,
            label: "Lift Power".into(),
            pos: Vec2::new(-3.5, 7.5),
            schematic,
            in_links: Vec::new(),
            mounted_body: None,
        });

        let mot_id = scene.alloc_id();
        let mut mot = crate::model::ElectricDevice::new(
            mot_id,
            "Pulley Motor",
            ElectricDeviceKind::Motor,
            pul_pos,
        );
        mot.target_pin_id = Some(axle_id);
        mot.source_circuit_id = Some(cm_id);
        mot.source_port_id = Some(out_port);
        scene.electric_devices.push(mot);

        let car_id = scene.alloc_id();
        let mut car = Body::new(
            car_id,
            "Electric Lift",
            Shape::Box {
                width: 0.9,
                height: 0.8,
            },
            Vec2::new(0.0, 2.0),
        );
        car.mass = 2.5;
        scene.bodies.push(car);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "Hoist".into(),
            a: Anchor::Body {
                body_id: pul_id,
                local: Vec2::ZERO,
            },
            b: Anchor::Body {
                body_id: car_id,
                local: Vec2::new(0.0, 0.4),
            },
            pulleys: Vec::new(),
            length: 0.0,
            color: [90, 102, 120],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let mut tel = SimTelemetry::default();
        for _ in 0..60 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let car_y = scene.body(car_id).unwrap().pos.y;
        assert!(
            car_y > 3.5,
            "electric motor on pulley should hoist elevator car upward, got y={car_y}"
        );
    }

    #[test]
    fn electric_motor_on_inclined_plane_pulley_stops_cleanly_without_exploding() {
        for kv_sign in [1.0, -1.0] {
            let mut scene =
                crate::presets::build_preset(crate::presets::PresetId::InclinedPlanePulley);
            let pul_id = scene.bodies.iter().find(|b| b.label == "Pulley").unwrap().id;
            let pul_pos = scene.body(pul_id).unwrap().pos;
            let axle_id = scene.ensure_pulley_rotatable(pul_id).unwrap();

            let schematic = crate::circuit::CircuitSchematic::from_template(
                crate::circuit::CircuitTemplate::MotorDrive,
            );
            let out_port = schematic.workspace_output_ports()[0].0;
            let cm_id = scene.alloc_id();
            scene.circuits.push(crate::model::CircuitModule {
                id: cm_id,
                label: "Supply".into(),
                pos: Vec2::new(-5.0, 5.0),
                schematic,
                in_links: Vec::new(),
                mounted_body: None,
            });

            let mot_id = scene.alloc_id();
            let mut mot = crate::model::ElectricDevice::new(
                mot_id,
                "Motor 1",
                ElectricDeviceKind::Motor,
                pul_pos,
            );
            mot.kv *= kv_sign;
            mot.target_pin_id = Some(axle_id);
            mot.source_circuit_id = Some(cm_id);
            mot.source_port_id = Some(out_port);
            scene.electric_devices.push(mot);

            let mut tel = SimTelemetry::default();
            for frame in 0..480 {
                step_scene(&mut scene, &mut tel, 1.0 / 60.0);
                for b in &scene.bodies {
                    assert!(
                        b.pos.is_finite() && b.vel.is_finite(),
                        "kv_sign={kv_sign} frame {frame}: non-finite {}",
                        b.label
                    );
                    assert!(
                        b.vel.length() < 8.5,
                        "kv_sign={kv_sign} frame {frame}: {} whipped/exploded vel={:?} pos={:?}",
                        b.label,
                        b.vel,
                        b.pos
                    );
                }
            }
            // After reaching the end-stop, both masses must stay calm (not jittering/orbiting).
            let m1_v = scene.bodies.iter().find(|b| b.label == "m1").unwrap().vel.length();
            let m2_v = scene.bodies.iter().find(|b| b.label == "m2").unwrap().vel.length();
            assert!(
                m1_v < 1.5 && m2_v < 1.5,
                "kv_sign={kv_sign}: masses should settle calmly at end-stop: m1_v={m1_v}, m2_v={m2_v}"
            );
        }
    }

    #[test]
    fn winch_elevator_hitting_ceiling_wall_does_not_explode() {
        let mut scene = Scene::default();
        let pul_pos = Vec2::new(0.0, 7.5);
        let pul_id = scene.alloc_id();
        scene
            .bodies
            .push(Body::new(pul_id, "Winch", Shape::Pulley { radius: 0.45 }, pul_pos));
        let axle_id = scene.ensure_pulley_rotatable(pul_id).unwrap();
        let axle = scene.pins.iter_mut().find(|p| p.id == axle_id).unwrap();
        axle.motor_enabled = true;
        axle.motor_speed = 6.0;
        axle.max_motor_torque = 120.0;

        // Rigid ceiling wall at y = 5.0 blocking the elevator before reaching the pulley!
        let ceil_id = scene.alloc_id();
        let mut ceil = Body::new(
            ceil_id,
            "Ceiling",
            Shape::Box {
                width: 4.0,
                height: 0.4,
            },
            Vec2::new(0.0, 5.2),
        );
        ceil.is_static = true;
        scene.bodies.push(ceil);

        let car_id = scene.alloc_id();
        let mut car = Body::new(
            car_id,
            "Car",
            Shape::Box {
                width: 1.0,
                height: 0.8,
            },
            Vec2::new(0.0, 2.0),
        );
        car.mass = 3.0;
        scene.bodies.push(car);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "Winch Rope".into(),
            a: Anchor::Body {
                body_id: pul_id,
                local: Vec2::ZERO,
            },
            b: Anchor::Body {
                body_id: car_id,
                local: Vec2::new(0.0, 0.4),
            },
            pulleys: Vec::new(),
            length: 0.0,
            color: [90, 102, 120],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let mut tel = SimTelemetry::default();
        for frame in 0..240 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
            let c = scene.body(car_id).unwrap();
            assert!(
                c.pos.is_finite() && c.vel.length() < 6.0,
                "frame {frame}: car exploded against ceiling: pos={:?} vel={:?}",
                c.pos,
                c.vel
            );
        }
        let y_blocked = scene.body(car_id).unwrap().pos.y;
        assert!(
            (y_blocked - 4.6).abs() < 0.15,
            "car should rest calmly below ceiling y=5.0 (center~4.6), got {y_blocked}"
        );

        // Reverse motor -> car immediately lowers cleanly!
        scene.pins.iter_mut().find(|p| p.id == axle_id).unwrap().motor_speed = -4.0;
        for _ in 0..60 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let y_desc = scene.body(car_id).unwrap().pos.y;
        assert!(
            y_desc < y_blocked - 1.0,
            "reversing winch after ceiling stop should immediately lower car: blocked={y_blocked}, desc={y_desc}"
        );
    }

    #[test]
    fn driven_pulley_pendulum_conserves_energy_and_massive_atwood_is_exact() {
        // 1. Pendulum energy conservation on a braked (omega=0) rotatable traction pulley.
        let mut scene = Scene::default();
        scene.settings.air_drag = 0.0;
        let pul_pos = Vec2::new(0.0, 6.0);
        let pul_id = scene.alloc_id();
        scene
            .bodies
            .push(Body::new(pul_id, "Pulley", Shape::Pulley { radius: 0.4 }, pul_pos));
        let axle_id = scene.ensure_pulley_rotatable(pul_id).unwrap();
        let axle = scene.pins.iter_mut().find(|p| p.id == axle_id).unwrap();
        axle.motor_enabled = true;
        axle.motor_speed = 0.0;
        axle.max_motor_torque = 1000.0;

        let m1_id = scene.alloc_id();
        let mut m1 = Body::new(m1_id, "m1", Shape::Circle { radius: 0.25 }, Vec2::new(-2.2, 4.4));
        m1.mass = 2.0;
        m1.collidable = false;
        scene.bodies.push(m1);

        let m2_id = scene.alloc_id();
        let mut m2 = Body::new(m2_id, "m2", Shape::Circle { radius: 0.25 }, Vec2::new(1.8, 3.8));
        m2.mass = 2.5;
        m2.collidable = false;
        scene.bodies.push(m2);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "T".into(),
            a: Anchor::Body {
                body_id: m1_id,
                local: Vec2::ZERO,
            },
            b: Anchor::Body {
                body_id: m2_id,
                local: Vec2::ZERO,
            },
            pulleys: vec![crate::model::PulleyWaypoint {
                body_id: pul_id,
                side: -1.0,
                wrapped: true,
            }],
            length: 0.0,
            color: [100, 110, 125],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        scene.cables.push(cable);

        let mut tel = SimTelemetry::default();
        compute_static_telemetry(&scene, &mut tel);
        let e0 = tel.total_energy();
        for _ in 0..600 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
            assert!(
                tel.total_energy() <= e0 + 0.25,
                "driven pulley pumped energy into pendulums: e={} > e0={e0}",
                tel.total_energy()
            );
            assert!(scene.body(m1_id).unwrap().pos.y < 4.5);
            assert!(scene.body(m2_id).unwrap().pos.y < 3.9);
        }

        // 2. Free-spinning rotatable pulley Atwood matches analytical massive-pulley acceleration.
        let mut atwood = crate::presets::build_preset(crate::presets::PresetId::AtwoodMachine);
        atwood.settings.air_drag = 0.0;
        let apid = atwood.bodies.iter().find(|b| b.label == "Pulley").unwrap().id;
        atwood.ensure_pulley_rotatable(apid).unwrap();
        let pul = atwood.body(apid).unwrap();
        let i_pul = pul.inertia();
        let r_pul = match pul.shape {
            Shape::Pulley { radius } => radius,
            _ => unreachable!(),
        };
        let am1_id = atwood.bodies.iter().find(|b| b.label == "m1").unwrap().id;
        let am2_id = atwood.bodies.iter().find(|b| b.label == "m2").unwrap().id;
        let am1 = atwood.body(am1_id).unwrap().mass;
        let am2 = atwood.body(am2_id).unwrap().mass;
        let a_exact = (am2 - am1) * atwood.settings.gravity / (am1 + am2 + i_pul / (r_pul * r_pul));

        let mut atel = SimTelemetry::default();
        for _ in 0..30 {
            step_scene(&mut atwood, &mut atel, 1.0 / 60.0);
        }
        let a_sim = atwood.body(am1_id).unwrap().vel.y / 0.5;
        assert!(
            (a_sim - a_exact).abs() < 0.05,
            "massive pulley Atwood mismatch: exact={a_exact:.4} sim={a_sim:.4}"
        );
    }

    #[test]
    fn raised_and_swinging_motorized_pulley_does_not_orbit_or_explode() {
        // 1. InclinedPlanePulley with pulley raised 2.5m (both recomputed and pre-stretched cable)
        // under a 4.2V electric motor must never launch into circular orbits.
        for recompute_len in [true, false] {
            let mut scene =
                crate::presets::build_preset(crate::presets::PresetId::InclinedPlanePulley);
            let pul_id = scene.bodies.iter().find(|b| b.label == "Pulley").unwrap().id;
            scene.body_mut(pul_id).unwrap().pos.y += 2.5;
            let pul_pos = scene.body(pul_id).unwrap().pos;
            if recompute_len {
                let len = compute_cable_geometry(&scene, &scene.cables[0])
                    .unwrap()
                    .length;
                scene.cables[0].length = len;
            }
            let axle_id = scene.ensure_pulley_rotatable(pul_id).unwrap();

            let mut schematic = crate::circuit::CircuitSchematic::from_template(
                crate::circuit::CircuitTemplate::MotorDrive,
            );
            for c in &mut schematic.components {
                if let crate::circuit::CircuitCompKind::Battery { voltage, .. } = &mut c.kind {
                    *voltage = 4.2;
                }
            }
            let out_port = schematic.workspace_output_ports()[0].0;
            let cm_id = scene.alloc_id();
            scene.circuits.push(crate::model::CircuitModule {
                id: cm_id,
                label: "Motor Control Box".into(),
                pos: Vec2::new(-2.5, 3.0),
                schematic,
                in_links: Vec::new(),
                mounted_body: None,
            });
            let mot_id = scene.alloc_id();
            let mut mot = crate::model::ElectricDevice::new(
                mot_id,
                "Motor 1",
                ElectricDeviceKind::Motor,
                pul_pos,
            );
            mot.kv = -mot.kv;
            mot.target_pin_id = Some(axle_id);
            mot.source_circuit_id = Some(cm_id);
            mot.source_port_id = Some(out_port);
            scene.electric_devices.push(mot);

            let m1_id = scene.bodies.iter().find(|b| b.label == "m1").unwrap().id;
            let m2_id = scene.bodies.iter().find(|b| b.label == "m2").unwrap().id;
            let cid = scene.cables[0].id;
            let total_len = scene.cables[0].length;
            let mut tel = SimTelemetry::default();
            for frame in 0..600 {
                step_scene(&mut scene, &mut tel, 1.0 / 60.0);
                for id in [m1_id, m2_id] {
                    let b = scene.body(id).unwrap();
                    assert!(
                        b.pos.is_finite() && b.vel.length() < 10.5,
                        "recompute_len={recompute_len} frame {frame}: {} exploded pos={:?} vel={:?}",
                        b.label,
                        b.pos,
                        b.vel
                    );
                }
                if let Some(st) = tel.cable_driven_states.get(&cid) {
                    assert!(
                        st.spans.iter().all(|&s| s > 0.2),
                        "recompute_len={recompute_len} frame {frame}: negative/collapsed span {:?}",
                        st.spans
                    );
                    let sum: f64 = st.spans.iter().sum();
                    assert!(
                        (sum - total_len).abs() < 1e-3,
                        "span sum drifted: {sum} vs {total_len}"
                    );
                }
            }
            let m1_v = scene.body(m1_id).unwrap().vel.length();
            let m2_v = scene.body(m2_id).unwrap().vel.length();
            assert!(
                m1_v < 1.0 && m2_v < 1.0,
                "recompute_len={recompute_len}: masses should settle calmly, got v1={m1_v} v2={m2_v}"
            );
        }

        // 2. Violently swinging hanging loads under a running 4.2V motor must never expand
        // into runaway negative-span spirals.
        let mut scene = Scene::default();
        let pul_pos = Vec2::new(0.0, 7.0);
        let pul_id = scene.alloc_id();
        scene
            .bodies
            .push(Body::new(pul_id, "Pulley", Shape::Pulley { radius: 0.38 }, pul_pos));
        let axle_id = scene.ensure_pulley_rotatable(pul_id).unwrap();
        let axle = scene.pins.iter_mut().find(|p| p.id == axle_id).unwrap();
        axle.motor_enabled = true;
        axle.motor_speed = -3.5;
        axle.max_motor_torque = 60.0;

        let m1_id = scene.alloc_id();
        let mut m1 = Body::new(
            m1_id,
            "m1",
            Shape::Box {
                width: 1.0,
                height: 0.8,
            },
            Vec2::new(-2.4, 5.0),
        );
        m1.mass = 2.0;
        scene.bodies.push(m1);

        let m2_id = scene.alloc_id();
        let mut m2 = Body::new(
            m2_id,
            "m2",
            Shape::Box {
                width: 0.9,
                height: 0.9,
            },
            Vec2::new(2.0, 4.5),
        );
        m2.mass = 2.5;
        scene.bodies.push(m2);

        let cid = scene.alloc_id();
        let mut cable = Cable {
            id: cid,
            label: "T".into(),
            a: Anchor::Body {
                body_id: m1_id,
                local: Vec2::new(0.0, 0.4),
            },
            b: Anchor::Body {
                body_id: m2_id,
                local: Vec2::new(0.0, 0.45),
            },
            pulleys: vec![crate::model::PulleyWaypoint {
                body_id: pul_id,
                side: -1.0,
                wrapped: true,
            }],
            length: 0.0,
            color: [100, 110, 125],
        };
        cable.length = compute_cable_geometry(&scene, &cable).unwrap().length;
        let total_len = cable.length;
        scene.cables.push(cable);

        let mut tel = SimTelemetry::default();
        for frame in 0..600 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
            for id in [m1_id, m2_id] {
                let b = scene.body(id).unwrap();
                assert!(
                    b.vel.length() < 9.0 && b.pos.distance(pul_pos) < total_len + 0.5,
                    "frame {frame}: {} spiraled out pos={:?} vel={:?}",
                    b.label,
                    b.pos,
                    b.vel
                );
            }
            if let Some(st) = tel.cable_driven_states.get(&cid) {
                assert!(
                    st.spans.iter().all(|&s| s > 0.2),
                    "frame {frame}: negative/collapsed span {:?}",
                    st.spans
                );
            }
        }
        assert!(
            scene.body(m1_id).unwrap().vel.length() < 0.8,
            "hoisted m1 should settle calmly at end-stop, got {:?}",
            scene.body(m1_id).unwrap().vel
        );
    }

    #[test]
    fn weight_decomposition_matches_slope_pendulum_and_flat_ground() {
        let mut incline =
            crate::presets::build_preset(crate::presets::PresetId::InclinedPlanePulley);
        let mut tel = SimTelemetry::default();
        compute_static_telemetry(&incline, &mut tel);
        let m1_id = incline.bodies.iter().find(|b| b.label == "m1").unwrap().id;
        let m2_id = incline.bodies.iter().find(|b| b.label == "m2").unwrap().id;
        let m1 = incline.body(m1_id).unwrap();
        let m2 = incline.body(m2_id).unwrap();
        let wd = body_weight_decomposition(&incline, m1, &tel)
            .expect("30 deg incline block should have weight decomposition");
        let a = 30.0_f64.to_radians();
        let g_mag = m1.mass * incline.settings.gravity;
        assert!((wd.alpha_rad - a).abs() < 1e-2);
        assert!((wd.tangential.length() - g_mag * a.sin()).abs() < 0.05);
        assert!((wd.normal.length() - g_mag * a.cos()).abs() < 0.05);
        assert!(((wd.normal + wd.tangential) - wd.total).length() < 1e-6);
        assert!(
            body_weight_decomposition(&incline, m2, &tel).is_none(),
            "vertically hanging m2 should not decompose"
        );
        for _ in 0..10 {
            step_scene(&mut incline, &mut tel, 1.0 / 60.0);
        }
        let wd_live = body_weight_decomposition(&incline, incline.body(m1_id).unwrap(), &tel)
            .expect("live incline block should decompose along slope contact");
        assert!((wd_live.alpha_rad - a).abs() < 0.05);

        let pend = crate::presets::build_preset(crate::presets::PresetId::Pendulums);
        let mut ptel = SimTelemetry::default();
        compute_static_telemetry(&pend, &mut ptel);
        let bob = pend
            .bodies
            .iter()
            .find(|b| !b.is_static && b.label == "m1")
            .unwrap();
        let pwd = body_weight_decomposition(&pend, bob, &ptel)
            .expect("angled pendulum bob should decompose along rod");
        assert!(pwd.alpha_rad > 0.1 && ((pwd.normal + pwd.tangential) - pwd.total).length() < 1e-6);
    }

    #[test]
    fn seesaw_symmetric_equal_masses_stays_level() {
        let mut scene = Scene::default();
        let g_id = scene.alloc_id();
        let mut ground = Body::new(
            g_id,
            "Ground",
            Shape::Box {
                width: 20.0,
                height: 0.8,
            },
            Vec2::new(0.0, -0.4),
        );
        ground.is_static = true;
        scene.bodies.push(ground);

        let (_fulc_id, plank_id, _pin_id) = scene.add_seesaw(0.0, 0.0, 6.0, 1.2, 0.0);
        let thickness = (6.0_f64 * 0.036).clamp(0.14, 0.28);
        let top_y = 1.2 + thickness * 0.5;

        for (lbl, x) in [("L", -2.0), ("R", 2.0)] {
            let id = scene.alloc_id();
            let mut b = Body::new(
                id,
                lbl,
                Shape::Box {
                    width: 0.8,
                    height: 0.8,
                },
                Vec2::new(x, top_y + 0.4),
            );
            b.mass = 2.0;
            b.mu_s = 0.65;
            b.mu_k = 0.50;
            scene.bodies.push(b);
        }

        let mut tel = SimTelemetry::default();
        for _ in 0..180 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let plank = scene.body(plank_id).unwrap();
        assert!(
            plank.angle.abs() < 0.03,
            "symmetric seesaw should remain level, got angle={} rad",
            plank.angle
        );
    }

    #[test]
    fn seesaw_asymmetric_2_to_1_torque_equilibrium() {
        let mut scene = Scene::default();
        let g_id = scene.alloc_id();
        let mut ground = Body::new(
            g_id,
            "Ground",
            Shape::Box {
                width: 20.0,
                height: 0.8,
            },
            Vec2::new(0.0, -0.4),
        );
        ground.is_static = true;
        scene.bodies.push(ground);

        let (_fulc_id, plank_id, _pin_id) = scene.add_seesaw(0.0, 0.0, 6.0, 1.2, -1.0 / 6.0);
        if let Some(plank) = scene.body_mut(plank_id) {
            // Light beam so torque balance m1*d1 == m2*d2 holds directly.
            plank.mass = 0.02;
        }
        let thickness = (6.0_f64 * 0.036).clamp(0.14, 0.28);
        let top_y = 1.2 + thickness * 0.5;

        let id1 = scene.alloc_id();
        let mut b1 = Body::new(
            id1,
            "4kg",
            Shape::Box {
                width: 0.7,
                height: 0.7,
            },
            Vec2::new(-1.0, top_y + 0.35),
        );
        b1.mass = 4.0;
        b1.mu_s = 0.65;
        b1.mu_k = 0.50;
        scene.bodies.push(b1);

        let id2 = scene.alloc_id();
        let mut b2 = Body::new(
            id2,
            "2kg",
            Shape::Box {
                width: 0.6,
                height: 0.6,
            },
            Vec2::new(2.0, top_y + 0.30),
        );
        b2.mass = 2.0;
        b2.mu_s = 0.65;
        b2.mu_k = 0.50;
        scene.bodies.push(b2);

        let mut tel = SimTelemetry::default();
        for _ in 0..120 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let plank = scene.body(plank_id).unwrap();
        assert!(
            plank.angle.abs() < 0.05,
            "2:1 lever with m1*d1 == m2*d2 should stay balanced, got angle={} rad",
            plank.angle
        );
    }

    #[test]
    fn seesaw_unbalanced_tips_and_rests_stably_on_ground() {
        let mut scene = Scene::default();
        let g_id = scene.alloc_id();
        let mut ground = Body::new(
            g_id,
            "Ground",
            Shape::Box {
                width: 20.0,
                height: 0.8,
            },
            Vec2::new(0.0, -0.4),
        );
        ground.is_static = true;
        scene.bodies.push(ground);

        let (_fulc_id, plank_id, _pin_id) = scene.add_seesaw(0.0, 0.0, 6.0, 1.0, 0.0);
        let thickness = (6.0_f64 * 0.036).clamp(0.14, 0.28);
        let top_y = 1.0 + thickness * 0.5;

        let id = scene.alloc_id();
        let mut heavy = Body::new(
            id,
            "Heavy",
            Shape::Box {
                width: 0.8,
                height: 0.8,
            },
            Vec2::new(2.0, top_y + 0.4),
        );
        heavy.mass = 5.0;
        heavy.mu_s = 0.65;
        heavy.mu_k = 0.50;
        scene.bodies.push(heavy);

        let mut tel = SimTelemetry::default();
        for _ in 0..180 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let plank = scene.body(plank_id).unwrap();
        assert!(
            plank.angle < -0.15 && plank.angle.is_finite(),
            "unbalanced right mass should tip plank clockwise, got angle={}",
            plank.angle
        );
        assert!(
            plank.omega.abs() < 2.0 && plank.pos.y > 0.5,
            "tipped plank should rest stably on ground, got omega={} pos={:?}",
            plank.omega,
            plank.pos
        );
    }
}
