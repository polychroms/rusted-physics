use crate::math::Vec2;
use crate::model::{cogwheel_params, ElectricDeviceKind, Scene, Shape, SimTelemetry};
use crate::physics::{body_weight_decomposition, compute_belt_geometry, compute_cable_geometry};
use std::fmt::Write;

/// Exports telemetry history recorded in GUI/CLI into a clean CSV table.
pub fn export_telemetry_csv(scene: &Scene, telemetry: &SimTelemetry) -> String {
    let mut out = String::with_capacity(8192);
    let _ = writeln!(
        out,
        "t_s,body_id,label,x_m,y_m,vx_ms,vy_ms,speed_ms,accel_ms2,Ek_J,Ep_J"
    );
    for b in &scene.bodies {
        if b.is_static {
            continue;
        }
        if let Some(hist) = telemetry.body_history.get(&b.id) {
            let safe_lbl = b.label.replace(',', ";");
            for s in hist {
                let _ = writeln!(
                    out,
                    "{:.4},{},{},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5}",
                    s.t, b.id, safe_lbl, s.x, s.y, s.vx, s.vy, s.speed, s.accel, s.ek, s.ep
                );
            }
        }
    }
    out
}

/// Formats a human-readable scientific report of the current scene & telemetry for CLI output.
pub fn format_cli_report(scene: &Scene, telemetry: &SimTelemetry) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "=== Rusted Physics Report: {} (t = {:.3} s) ===",
        scene.name, telemetry.sim_time
    );
    let _ = writeln!(
        out,
        "World: g = {:.3} m/s², air_drag = {:.3} 1/s, substeps = {}",
        scene.settings.gravity, scene.settings.air_drag, scene.settings.substeps
    );
    let e_tot = telemetry.total_energy();
    let e_drift = telemetry
        .initial_total_energy
        .map(|e0| e_tot - e0)
        .unwrap_or(0.0);
    let _ = writeln!(
        out,
        "Energy: Ek = {:.3} J | Ep_grav = {:.3} J | Ep_spring = {:.3} J | E_tot = {:.3} J (ΔE = {:+.3} J)",
        telemetry.total_ek, telemetry.total_ep_grav, telemetry.total_ep_elastic, e_tot, e_drift
    );
    let _ = writeln!(out, "\nDynamic Bodies:");
    let _ = writeln!(
        out,
        "  {:<18} {:>8} {:>9} {:>18} {:>18} {:>10} {:>10} {:>10}",
        "Label", "Mass(kg)", "ρ(kg/m²)", "Pos (x,y) m", "Vel (vx,vy) m/s", "|a| m/s²", "|N| N", "|T| N"
    );
    for b in &scene.bodies {
        if b.is_static {
            continue;
        }
        let bt = telemetry.bodies.get(&b.id).cloned().unwrap_or_default();
        let _ = writeln!(
            out,
            "  {:<18} {:>8.2} {:>9.2} ({:>7.3}, {:>7.3}) ({:>7.3}, {:>7.3}) {:>10.3} {:>10.2} {:>10.2}",
            b.label,
            b.mass,
            b.density(),
            b.pos.x,
            b.pos.y,
            b.vel.x,
            b.vel.y,
            bt.accel.length(),
            bt.normal.length(),
            bt.tension.length()
        );
    }

    if !scene.cables.is_empty() {
        let _ = writeln!(out, "\nCables:");
        for c in &scene.cables {
            if let Some(ct) = telemetry.cables.get(&c.id) {
                let _ = writeln!(
                    out,
                    "  {:<12} L = {:.3} / {:.3} m | {} | Tension T = {:.3} N",
                    c.label,
                    ct.current_length,
                    c.length,
                    if ct.is_taut { "TAUT" } else { "SLACK" },
                    ct.tension
                );
            }
        }
    }

    if !scene.springs.is_empty() {
        let _ = writeln!(out, "\nSprings (Resorts):");
        for s in &scene.springs {
            if let Some(st) = telemetry.springs.get(&s.id) {
                let _ = writeln!(
                    out,
                    "  {:<12} k = {:.1} N/m | Δx = {:+.3} m | |Fe| = {:.3} N",
                    s.label, s.k, st.extension, st.force_mag
                );
            }
        }
    }
    out
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Exports a publication-grade standalone textbook SVG diagram of the scene & Free-Body Diagram.
pub fn export_scene_svg(scene: &Scene, telemetry: &SimTelemetry, show_fbd: bool) -> String {
    export_scene_svg_with_options(scene, telemetry, show_fbd, false)
}

/// Exports a publication-grade SVG diagram with optional weight decomposition (`Gn`, `Gt`).
pub fn export_scene_svg_with_options(
    scene: &Scene,
    telemetry: &SimTelemetry,
    show_fbd: bool,
    decompose_gravity: bool,
) -> String {
    let width_px = 1100.0_f64;
    let height_px = 700.0_f64;

    // Auto-frame scene bounds.
    let mut min_x = -6.0_f64;
    let mut max_x = 6.0_f64;
    let mut min_y = -0.8_f64;
    let mut max_y = 6.5_f64;
    let mut has_focus = false;
    for b in &scene.bodies {
        let wide_floor = b.is_static
            && matches!(b.shape, Shape::Box { width, height } if width > 14.0 && height < 2.0);
        if wide_floor {
            continue;
        }
        if !has_focus {
            min_x = f64::INFINITY;
            max_x = f64::NEG_INFINITY;
            min_y = -0.6;
            max_y = f64::NEG_INFINITY;
            has_focus = true;
        }
        let r = b.shape.bounding_radius();
        min_x = min_x.min(b.pos.x - r);
        max_x = max_x.max(b.pos.x + r);
        min_y = min_y.min(b.pos.y - r);
        max_y = max_y.max(b.pos.y + r);
    }
    for fz in &scene.fluids {
        let (fmin, fmax) = fz.bounds();
        min_x = min_x.min(fmin.x);
        max_x = max_x.max(fmax.x);
        min_y = min_y.min(fmin.y);
        max_y = max_y.max(fmax.y);
    }

    let pad_x = ((max_x - min_x) * 0.22).max(1.8);
    let pad_y = ((max_y - min_y) * 0.24).max(1.6);
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    let ppm = (width_px / ((max_x - min_x) + 2.0 * pad_x).max(2.0))
        .min(height_px / ((max_y - min_y) + 2.0 * pad_y).max(2.0))
        .clamp(28.0, 110.0);

    let to_sx = |wx: f64| -> f64 { width_px * 0.5 + (wx - cx) * ppm };
    let to_sy = |wy: f64| -> f64 { height_px * 0.5 - (wy - cy) * ppm };

    let mut svg = String::with_capacity(16384);
    let _ = writeln!(
        svg,
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w:.0} {h:.0}" width="{w:.0}" height="{h:.0}" font-family="Inter, system-ui, sans-serif">"#,
        w = width_px,
        h = height_px
    );
    let _ = writeln!(
        svg,
        r##"  <defs>
    <pattern id="hatch" width="10" height="10" patternTransform="rotate(45 0 0)" patternUnits="userSpaceOnUse">
      <line x1="0" y1="0" x2="0" y2="10" stroke="#64748B" stroke-width="1.2" stroke-opacity="0.45"/>
    </pattern>
  </defs>"##
    );
    let _ = writeln!(
        svg,
        r##"  <rect width="100%" height="100%" fill="#F8FAFC"/>"##
    );

    // Grid lines (1 m major).
    let wx_min = (cx - width_px * 0.5 / ppm).floor() as i32;
    let wx_max = (cx + width_px * 0.5 / ppm).ceil() as i32;
    let wy_min = (cy - height_px * 0.5 / ppm).floor() as i32;
    let wy_max = (cy + height_px * 0.5 / ppm).ceil() as i32;
    let _ = writeln!(svg, r##"  <g stroke="#E2E8F0" stroke-width="1">"##);
    for gx in wx_min..=wx_max {
        let sx = to_sx(gx as f64);
        let _ = writeln!(svg, r#"    <line x1="{sx:.1}" y1="0" x2="{sx:.1}" y2="{height_px:.0}"/>"#);
    }
    for gy in wy_min..=wy_max {
        let sy = to_sy(gy as f64);
        let _ = writeln!(svg, r#"    <line x1="0" y1="{sy:.1}" x2="{width_px:.0}" y2="{sy:.1}"/>"#);
    }
    let _ = writeln!(svg, "  </g>");

    // Fluid zones.
    for fz in &scene.fluids {
        let (fmin, fmax) = fz.bounds();
        let x = to_sx(fmin.x);
        let y = to_sy(fmax.y);
        let w = fz.width * ppm;
        let h = fz.height * ppm;
        let _ = writeln!(
            svg,
            r#"  <rect x="{x:.1}" y="{y:.1}" width="{w:.1}" height="{h:.1}" fill="rgb({},{},{})" fill-opacity="0.22" stroke="rgb({},{},{})" stroke-width="1.8"/>"#,
            fz.color[0], fz.color[1], fz.color[2], fz.color[0], fz.color[1], fz.color[2]
        );
    }

    // Bodies.
    for b in &scene.bodies {
        let rgb = format!("rgb({},{},{})", b.color[0], b.color[1], b.color[2]);
        match &b.shape {
            Shape::Box { .. } | Shape::Ramp { .. } | Shape::Polygon { .. } => {
                if let Some(verts) = b.world_polygon() {
                    let pts: String = verts
                        .iter()
                        .map(|v| format!("{:.1},{:.1}", to_sx(v.x), to_sy(v.y)))
                        .collect::<Vec<_>>()
                        .join(" ");
                    if b.is_static {
                        let _ = writeln!(
                            svg,
                            r##"  <polygon points="{pts}" fill="{rgb}" fill-opacity="0.18"/>"##
                        );
                        let _ = writeln!(
                            svg,
                            r##"  <polygon points="{pts}" fill="url(#hatch)" stroke="#1E293B" stroke-width="2"/>"##
                        );
                    } else {
                        let _ = writeln!(
                            svg,
                            r##"  <polygon points="{pts}" fill="{rgb}" fill-opacity="0.88" stroke="#0F172A" stroke-width="2"/>"##
                        );
                        let _ = writeln!(
                            svg,
                            r##"  <text x="{:.1}" y="{:.1}" text-anchor="middle" dominant-baseline="central" fill="#FFFFFF" font-size="12" font-weight="600">{}</text>"##,
                            to_sx(b.pos.x),
                            to_sy(b.pos.y),
                            xml_escape(&b.label)
                        );
                    }
                    if let Shape::Ramp { base, height, flip } = b.shape {
                        let alpha = height.atan2(base);
                        let corner_local = if !flip {
                            Vec2::new(2.0 * base / 3.0, -height / 3.0)
                        } else {
                            Vec2::new(-2.0 * base / 3.0, -height / 3.0)
                        };
                        let arc_r = (base.min(height) * 0.28).clamp(0.35, 1.1);
                        let lbl_ang = if !flip {
                            std::f64::consts::PI - alpha * 0.5
                        } else {
                            alpha * 0.5
                        };
                        let lw = b.local_to_world(corner_local + Vec2::from_angle(lbl_ang) * (arc_r + 0.45));
                        let _ = writeln!(
                            svg,
                            r##"  <text x="{:.1}" y="{:.1}" text-anchor="middle" dominant-baseline="central" fill="#1E293B" font-size="12" font-weight="600">{:.0}°</text>"##,
                            to_sx(lw.x),
                            to_sy(lw.y),
                            alpha.to_degrees()
                        );
                    }
                }
            }
            Shape::Circle { radius } => {
                let cx_s = to_sx(b.pos.x);
                let cy_s = to_sy(b.pos.y);
                let r_s = radius * ppm;
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{r_s:.1}" fill="{rgb}" fill-opacity="0.88" stroke="#0F172A" stroke-width="2"/>"##
                );
                let _ = writeln!(
                    svg,
                    r##"  <text x="{cx_s:.1}" y="{cy_s:.1}" text-anchor="middle" dominant-baseline="central" fill="#FFFFFF" font-size="11" font-weight="600">{}</text>"##,
                    xml_escape(&b.label)
                );
            }
            Shape::Pulley { radius } => {
                let cx_s = to_sx(b.pos.x);
                let cy_s = to_sy(b.pos.y);
                let r_s = radius * ppm;
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{r_s:.1}" fill="#CBD5E1" stroke="#1E293B" stroke-width="2"/>"##
                );
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="4" fill="#0F172A"/>"##
                );
            }
            Shape::Cogwheel {
                radius,
                teeth,
                tooth_depth,
            } => {
                if let Some(verts) = b.world_polygon() {
                    let pts: String = verts
                        .iter()
                        .map(|v| format!("{:.1},{:.1}", to_sx(v.x), to_sy(v.y)))
                        .collect::<Vec<_>>()
                        .join(" ");
                    let _ = writeln!(
                        svg,
                        r##"  <polygon points="{pts}" fill="{rgb}" fill-opacity="0.88" stroke="#0F172A" stroke-width="1.8"/>"##
                    );
                }
                let (r_root, ..) = cogwheel_params(*radius, *teeth, *tooth_depth);
                let cx_s = to_sx(b.pos.x);
                let cy_s = to_sy(b.pos.y);
                let web_r = r_root * 0.72 * ppm;
                let bore_r = (r_root * 0.22 * ppm).clamp(3.5, 11.0);
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{web_r:.1}" fill="none" stroke="#FFFFFF" stroke-opacity="0.55" stroke-width="1.3"/>"##
                );
                let spoke_end = b.local_to_world(Vec2::new(r_root * 0.72, 0.0));
                let _ = writeln!(
                    svg,
                    r##"  <line x1="{cx_s:.1}" y1="{cy_s:.1}" x2="{:.1}" y2="{:.1}" stroke="#FFFFFF" stroke-opacity="0.85" stroke-width="2"/>"##,
                    to_sx(spoke_end.x),
                    to_sy(spoke_end.y)
                );
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{bore_r:.1}" fill="#FFFFFF" stroke="#0F172A" stroke-width="1.8"/>"##
                );
            }
            Shape::Wheel { radius, grip } => {
                let cx_s = to_sx(b.pos.x);
                let cy_s = to_sy(b.pos.y);
                let r_s = radius * ppm;
                let rim_s = r_s * 0.62;
                let accent = if *grip < 0.25 {
                    "#38BDF8"
                } else if *grip < 0.75 {
                    "#60A5FA"
                } else if *grip < 1.35 {
                    "#F59E0B"
                } else {
                    "#22C55E"
                };
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{r_s:.1}" fill="#262C36" stroke="#0F172A" stroke-width="2"/>"##
                );
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{rim_s:.1}" fill="#CBD5E1" stroke="{accent}" stroke-width="2"/>"##
                );
                for k in 0..5 {
                    let a = (k as f64) * std::f64::consts::TAU / 5.0;
                    let sp = b.local_to_world(Vec2::from_angle(a) * (radius * 0.58));
                    let stroke = if k == 0 { accent } else { "#334155" };
                    let _ = writeln!(
                        svg,
                        r##"  <line x1="{cx_s:.1}" y1="{cy_s:.1}" x2="{:.1}" y2="{:.1}" stroke="{stroke}" stroke-width="1.8"/>"##,
                        to_sx(sp.x),
                        to_sy(sp.y)
                    );
                }
                let hub_s = (r_s * 0.19).clamp(3.0, 8.0);
                let _ = writeln!(
                    svg,
                    r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{hub_s:.1}" fill="#1E293B" stroke="{accent}" stroke-width="1.5"/>"##
                );
            }
        }
    }

    // Circuit modules, wires, and electric devices.
    for dev in &scene.electric_devices {
        if let (Some(cid), Some(pid)) = (dev.source_circuit_id, dev.source_port_id) {
            if let Some(cm) = scene.circuits.iter().find(|c| c.id == cid) {
                let outs = cm.output_ports();
                if let Some(idx) = outs.iter().position(|(id, _)| *id == pid) {
                    let a = cm.pin_world_pos(scene, true, idx, outs.len());
                    let b = dev.world_pos(scene);
                    let _ = writeln!(
                        svg,
                        r##"  <line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#F59E0B" stroke-width="2" stroke-dasharray="5,3"/>"##,
                        to_sx(a.x),
                        to_sy(a.y),
                        to_sx(b.x),
                        to_sy(b.y)
                    );
                }
            }
        }
    }
    for cm in &scene.circuits {
        let center = cm.world_center(scene);
        let (w, h) = cm.box_size();
        let x = to_sx(center.x - w * 0.5);
        let y = to_sy(center.y + h * 0.5);
        let _ = writeln!(
            svg,
            r##"  <rect x="{x:.1}" y="{y:.1}" width="{:.1}" height="{:.1}" rx="6" fill="#1E293B" fill-opacity="0.9" stroke="#38BDF8" stroke-width="2"/>"##,
            w * ppm,
            h * ppm
        );
        let _ = writeln!(
            svg,
            r##"  <text x="{:.1}" y="{:.1}" text-anchor="middle" dominant-baseline="central" fill="#FFFFFF" font-size="11" font-weight="600">{}</text>"##,
            to_sx(center.x),
            to_sy(center.y),
            xml_escape(&cm.label)
        );
    }
    for dev in &scene.electric_devices {
        let p = dev.world_pos(scene);
        let col = match dev.kind {
            ElectricDeviceKind::Motor => "#F59E0B",
            ElectricDeviceKind::Dynamo => "#10B981",
            ElectricDeviceKind::Light => "#FACC15",
            ElectricDeviceKind::Pump => "#0EA5E9",
            ElectricDeviceKind::Electromagnet => "#A855F7",
        };
        let _ = writeln!(
            svg,
            r##"  <circle cx="{:.1}" cy="{:.1}" r="11" fill="{col}" stroke="#0F172A" stroke-width="1.8"/>"##,
            to_sx(p.x),
            to_sy(p.y)
        );
    }

    // Cables.
    for c in &scene.cables {
        let pts = telemetry
            .cables
            .get(&c.id)
            .map(|ct| ct.path_points.clone())
            .or_else(|| compute_cable_geometry(scene, c).map(|g| g.path_points))
            .unwrap_or_default();
        if pts.len() >= 2 {
            let poly: String = pts
                .iter()
                .map(|p| format!("{:.1},{:.1}", to_sx(p.x), to_sy(p.y)))
                .collect::<Vec<_>>()
                .join(" ");
            let _ = writeln!(
                svg,
                r##"  <polyline points="{poly}" fill="none" stroke="#334155" stroke-width="2.3" stroke-linecap="round"/>"##
            );
        }
    }

    // Belt connectors and closed drive belts.
    for bc in &scene.belt_connectors {
        let wp = bc.world_pos(scene);
        let cx_s = to_sx(wp.x);
        let cy_s = to_sy(wp.y);
        let r_s = (bc.radius * ppm).max(4.0);
        let _ = writeln!(
            svg,
            r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="{r_s:.1}" fill="#94A3B8" fill-opacity="0.38" stroke="#334155" stroke-width="2"/>"##
        );
        let _ = writeln!(
            svg,
            r##"  <circle cx="{cx_s:.1}" cy="{cy_s:.1}" r="3.5" fill="#1E293B"/>"##
        );
    }
    for belt in &scene.belts {
        let pts = telemetry
            .belts
            .get(&belt.id)
            .map(|bt| bt.path_points.clone())
            .or_else(|| compute_belt_geometry(scene, belt).map(|g| g.path_points))
            .unwrap_or_default();
        if pts.len() >= 2 {
            let poly: String = pts
                .iter()
                .map(|p| format!("{:.1},{:.1}", to_sx(p.x), to_sy(p.y)))
                .collect::<Vec<_>>()
                .join(" ");
            let _ = writeln!(
                svg,
                r##"  <polyline points="{poly}" fill="none" stroke="#1E293B" stroke-width="4.2" stroke-linecap="round" stroke-linejoin="round"/>"##
            );
            let _ = writeln!(
                svg,
                r##"  <polyline points="{poly}" fill="none" stroke="#F59E0B" stroke-width="1.4" stroke-dasharray="4,7"/>"##
            );
        }
    }

    // Rods.
    for r in &scene.rods {
        if let (Some(pa), Some(pb)) = (scene.anchor_world(r.a), scene.anchor_world(r.b)) {
            let _ = writeln!(
                svg,
                r##"  <line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#1E293B" stroke-width="4" stroke-linecap="round"/>"##,
                to_sx(pa.x),
                to_sy(pa.y),
                to_sx(pb.x),
                to_sy(pb.y)
            );
        }
    }

    // Helical springs.
    for s in &scene.springs {
        if let (Some(pa), Some(pb)) = (scene.anchor_world(s.a), scene.anchor_world(s.b)) {
            let ax = to_sx(pa.x);
            let ay = to_sy(pa.y);
            let bx = to_sx(pb.x);
            let by = to_sy(pb.y);
            let dx = bx - ax;
            let dy = by - ay;
            let len = (dx * dx + dy * dy).sqrt();
            if len > 4.0 {
                let ux = dx / len;
                let uy = dy / len;
                let px = -uy;
                let py = ux;
                let lead = (len * 0.14).clamp(6.0, 22.0);
                let coil_len = (len - 2.0 * lead).max(4.0);
                let mut pts = Vec::new();
                pts.push(format!("{ax:.1},{ay:.1}"));
                let sx0 = ax + ux * lead;
                let sy0 = ay + uy * lead;
                pts.push(format!("{sx0:.1},{sy0:.1}"));
                for i in 1..16 {
                    let t = i as f64 / 16.0;
                    let side = if i % 2 == 1 { 8.0 } else { -8.0 };
                    pts.push(format!(
                        "{:.1},{:.1}",
                        sx0 + ux * coil_len * t + px * side,
                        sy0 + uy * coil_len * t + py * side
                    ));
                }
                pts.push(format!("{:.1},{:.1}", bx - ux * lead, by - uy * lead));
                pts.push(format!("{bx:.1},{by:.1}"));
                let _ = writeln!(
                    svg,
                    r#"  <polyline points="{}" fill="none" stroke="rgb({},{},{})" stroke-width="2.2" stroke-linejoin="round"/>"#,
                    pts.join(" "),
                    s.color[0],
                    s.color[1],
                    s.color[2]
                );
            }
        }
    }

    // SVG arrow helper.
    let write_arrow = |svg: &mut String, x0: f64, y0: f64, x1: f64, y1: f64, color: &str, label: &str| {
        let dx = x1 - x0;
        let dy = y1 - y0;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 4.0 {
            return;
        }
        let ux = dx / len;
        let uy = dy / len;
        let px = -uy;
        let py = ux;
        let hl = 11.0_f64.min(len * 0.45);
        let hw = hl * 0.45;
        let bx = x1 - ux * hl;
        let by = y1 - uy * hl;
        let _ = writeln!(
            svg,
            r#"  <line x1="{x0:.1}" y1="{y0:.1}" x2="{bx:.1}" y2="{by:.1}" stroke="{color}" stroke-width="2.5"/>"#
        );
        let _ = writeln!(
            svg,
            r#"  <polygon points="{x1:.1},{y1:.1} {:.1},{:.1} {:.1},{:.1}" fill="{color}"/>"#,
            bx + px * hw,
            by + py * hw,
            bx - px * hw,
            by - py * hw
        );
        if !label.is_empty() {
            let _ = writeln!(
                svg,
                r#"  <text x="{:.1}" y="{:.1}" fill="{color}" font-size="11" font-weight="700">{}</text>"#,
                x1 + ux * 8.0 + px * 6.0,
                y1 + uy * 8.0 + py * 6.0,
                xml_escape(label)
            );
        }
    };

    // Applied forces.
    for f in &scene.forces {
        if let Some(b) = scene.body(f.body_id) {
            let fv = f.world_vector_at(b, telemetry.sim_time);
            let mag = fv.length();
            if mag > 0.05 {
                let start = b.local_to_world(f.local_point);
                let px_len = (mag * 3.2).clamp(24.0, 150.0);
                let end = start + (fv / mag) * (px_len / ppm);
                write_arrow(&mut svg,
                    to_sx(start.x),
                    to_sy(start.y),
                    to_sx(end.x),
                    to_sy(end.y),
                    "#DC2626",
                    &format!("{}={:.1}N", f.label, mag),
                );
            }
        }
    }

    // Free-Body Diagram & weight decomposition vectors.
    if show_fbd || decompose_gravity {
        for b in &scene.bodies {
            if b.is_static {
                continue;
            }
            if let Some(bt) = telemetry.bodies.get(&b.id) {
                if show_fbd {
                    let vectors = [
                        ("G", bt.gravity, "#DC2626"),
                        ("N", bt.normal, "#16A34A"),
                        ("Ff", bt.friction, "#D97706"),
                        ("T", bt.tension, "#7C3AED"),
                        ("Fe", bt.elastic, "#C026D3"),
                        ("FA", bt.buoyancy, "#0284C7"),
                        ("R", bt.reaction, "#0D9488"),
                    ];
                    for (sym, v, col) in vectors {
                        let mag = v.length();
                        if mag < 0.08 {
                            continue;
                        }
                        let px_len = (mag * 3.2).clamp(24.0, 160.0);
                        let end = b.pos + (v / mag) * (px_len / ppm);
                        write_arrow(&mut svg,
                            to_sx(b.pos.x),
                            to_sy(b.pos.y),
                            to_sx(end.x),
                            to_sy(end.y),
                            col,
                            &format!("{sym}={mag:.1}N"),
                        );
                    }
                }
                if decompose_gravity {
                    if let Some(wd) = body_weight_decomposition(scene, b, telemetry) {
                        let g_mag = wd.total.length();
                        let g_px = (g_mag * 3.2).clamp(24.0, 160.0);
                        let scale = (g_px / ppm) / g_mag;
                        let g_end = b.pos + wd.total * scale;
                        let gn_end = b.pos + wd.normal * scale;
                        let gt_end = b.pos + wd.tangential * scale;
                        if !show_fbd {
                            write_arrow(&mut svg,
                                to_sx(b.pos.x),
                                to_sy(b.pos.y),
                                to_sx(g_end.x),
                                to_sy(g_end.y),
                                "#DC2626",
                                &format!("G={g_mag:.1}N"),
                            );
                        }
                        let _ = writeln!(
                            svg,
                            r##"  <line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#64748B" stroke-width="1.2" stroke-dasharray="4,4"/>"##,
                            to_sx(gn_end.x),
                            to_sy(gn_end.y),
                            to_sx(g_end.x),
                            to_sy(g_end.y),
                        );
                        let _ = writeln!(
                            svg,
                            r##"  <line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#64748B" stroke-width="1.2" stroke-dasharray="4,4"/>"##,
                            to_sx(gt_end.x),
                            to_sy(gt_end.y),
                            to_sx(g_end.x),
                            to_sy(g_end.y),
                        );
                        write_arrow(&mut svg,
                            to_sx(b.pos.x),
                            to_sy(b.pos.y),
                            to_sx(gn_end.x),
                            to_sy(gn_end.y),
                            "#E11D48",
                            &format!("Gn={:.1}N", wd.normal.length()),
                        );
                        write_arrow(&mut svg,
                            to_sx(b.pos.x),
                            to_sy(b.pos.y),
                            to_sx(gt_end.x),
                            to_sy(gt_end.y),
                            "#EA580C",
                            &format!("Gt={:.1}N", wd.tangential.length()),
                        );
                        let _ = writeln!(
                            svg,
                            r##"  <text x="{:.1}" y="{:.1}" fill="#E11D48" font-size="10" font-weight="700">α={:.1}°</text>"##,
                            to_sx(0.5 * (b.pos.x + gn_end.x)) + 6.0,
                            to_sy(0.5 * (b.pos.y + gn_end.y)),
                            wd.alpha_rad.to_degrees(),
                        );
                    }
                }
            }
        }
    }

    // Title block in top-left corner.
    let _ = writeln!(
        svg,
        r##"  <rect x="16" y="16" width="320" height="48" rx="8" fill="#FFFFFF" fill-opacity="0.92" stroke="#CBD5E1"/>"##
    );
    let _ = writeln!(
        svg,
        r##"  <text x="28" y="36" fill="#0F172A" font-size="14" font-weight="700">{}</text>"##,
        xml_escape(&scene.name)
    );
    let _ = writeln!(
        svg,
        r##"  <text x="28" y="54" fill="#64748B" font-size="11">Rusted Physics · t = {:.2} s · g = {:.2} m/s²</text>"##,
        telemetry.sim_time, scene.settings.gravity
    );

    let _ = writeln!(svg, "</svg>");
    svg
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::step_scene;
    use crate::presets::{build_preset, PresetId};

    #[test]
    fn svg_and_csv_exports_produce_valid_content() {
        let mut scene = build_preset(PresetId::ArchimedesBuoyancy);
        let mut tel = SimTelemetry::default();
        for _ in 0..30 {
            step_scene(&mut scene, &mut tel, 1.0 / 60.0);
        }
        let svg = export_scene_svg(&scene, &tel, true);
        assert!(svg.starts_with("<svg ") && svg.trim_end().ends_with("</svg>"));
        assert!(svg.contains("Archimedes Buoyancy"));

        let csv = export_telemetry_csv(&scene, &tel);
        assert!(csv.lines().count() > 20);
        assert!(csv.starts_with("t_s,body_id,label,"));

        let rep = format_cli_report(&scene, &tel);
        assert!(rep.contains("Rusted Physics Report"));

        let mut incline = build_preset(PresetId::InclinedPlanePulley);
        let mut itel = SimTelemetry::default();
        for _ in 0..30 {
            step_scene(&mut incline, &mut itel, 1.0 / 60.0);
        }
        let svg_wd = export_scene_svg_with_options(&incline, &itel, true, true);
        assert!(svg_wd.contains("Gn="));
        assert!(svg_wd.contains("Gt="));
    }
}
