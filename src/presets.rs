use crate::math::Vec2;
use crate::model::{
    Anchor, AppliedForce, Body, Cable, PinJoint, PulleyWaypoint, Rod, Scene, Shape, Spring,
};
use crate::physics::compute_cable_geometry;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PresetId {
    InclinedPlanePulley,
    InclinedPlaneFriction,
    AtwoodMachine,
    MovablePulley,
    SpringOscillators,
    TableSpringPulley,
    Pendulums,
    NewtonsCradle,
    SeesawLever,
    BlankCanvas,
}

impl PresetId {
    pub const ALL: &'static [PresetId] = &[
        PresetId::InclinedPlanePulley,
        PresetId::InclinedPlaneFriction,
        PresetId::AtwoodMachine,
        PresetId::MovablePulley,
        PresetId::SpringOscillators,
        PresetId::TableSpringPulley,
        PresetId::Pendulums,
        PresetId::NewtonsCradle,
        PresetId::SeesawLever,
        PresetId::BlankCanvas,
    ];

    pub fn title(self) -> &'static str {
        match self {
            Self::InclinedPlanePulley => "Inclined Plane + Pulley + Mass",
            Self::InclinedPlaneFriction => "Inclined Plane (Friction & Push)",
            Self::AtwoodMachine => "Atwood Machine",
            Self::MovablePulley => "Movable Pulley (2:1 Advantage)",
            Self::SpringOscillators => "Spring Oscillators (Resorts)",
            Self::TableSpringPulley => "Table Block + Spring + Pulley",
            Self::Pendulums => "Simple & Double Pendulum",
            Self::NewtonsCradle => "Newton's Cradle (Elastic)",
            Self::SeesawLever => "Seesaw / Lever Equilibrium",
            Self::BlankCanvas => "Blank Canvas (Ground Only)",
        }
    }
}

fn add_ground(scene: &mut Scene, y_top: f64, width: f64) -> u64 {
    let id = scene.alloc_id();
    let h = 0.8;
    let mut b = Body::new(
        id,
        "Ground",
        Shape::Box { width, height: h },
        Vec2::new(0.0, y_top - h * 0.5),
    );
    b.is_static = true;
    b.mu_s = 0.35;
    b.mu_k = 0.30;
    b.restitution = 0.0;
    b.color = [108, 120, 134];
    scene.bodies.push(b);
    id
}

pub fn build_preset(preset: PresetId) -> Scene {
    match preset {
        PresetId::InclinedPlanePulley => inclined_plane_pulley(),
        PresetId::InclinedPlaneFriction => inclined_plane_friction(),
        PresetId::AtwoodMachine => atwood_machine(),
        PresetId::MovablePulley => movable_pulley(),
        PresetId::SpringOscillators => spring_oscillators(),
        PresetId::TableSpringPulley => table_spring_pulley(),
        PresetId::Pendulums => pendulums(),
        PresetId::NewtonsCradle => newtons_cradle(),
        PresetId::SeesawLever => seesaw_lever(),
        PresetId::BlankCanvas => blank_canvas(),
    }
}

fn inclined_plane_pulley() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::InclinedPlanePulley.title().into();
    add_ground(&mut s, 0.0, 22.0);

    // 30-degree ramp rising to the right (flip = true) so pulley sits at top-right apex!
    let angle = 30.0_f64.to_radians();
    let base = 7.5;
    let height = base * angle.tan(); // ~4.33 m
    let ramp_id = s.alloc_id();
    let mut ramp = Body::new(
        ramp_id,
        "Ramp 30°",
        Shape::Ramp {
            base,
            height,
            flip: true,
        },
        Vec2::new(-1.5, height / 3.0),
    );
    ramp.mu_s = 0.15;
    ramp.mu_k = 0.12;
    s.bodies.push(ramp);

    // Apex of flip=true ramp is at local (+base/3, +2*height/3).
    let ramp_ref = s.body(ramp_id).unwrap().clone();
    let apex = ramp_ref.local_to_world(Vec2::new(base / 3.0, 2.0 * height / 3.0));
    let slope_dir = Vec2::new(angle.cos(), angle.sin());
    let slope_normal = Vec2::new(-angle.sin(), angle.cos());

    // Pulley mounted at the apex so the top rim aligns with m1's center (0.40m above slope),
    // keeping the cable parallel to the inclined plane just like a textbook diagram.
    let p_rad = 0.38;
    let pulley_pos = apex + slope_dir * 0.50 + slope_normal * 0.02;
    let pid = s.alloc_id();
    let pulley = Body::new(pid, "Pulley", Shape::Pulley { radius: p_rad }, pulley_pos);
    s.bodies.push(pulley);

    // Block m1 sitting flush on the inclined plane.
    // Slope goes from bottom-left (-2b/3, -h/3) to top-right (b/3, 2h/3).
    let slope_mid = ramp_ref.local_to_world(Vec2::new(-base / 6.0, height / 6.0));
    let m1_h = 0.8;
    let m1_w = 1.2;
    let m1_id = s.alloc_id();
    let mut m1 = Body::new(
        m1_id,
        "m1",
        Shape::Box {
            width: m1_w,
            height: m1_h,
        },
        slope_mid - slope_dir * 0.4 + slope_normal * (m1_h * 0.5),
    );
    m1.angle = angle;
    m1.mass = 2.0;
    m1.mu_s = 0.15;
    m1.mu_k = 0.12;
    m1.color = [45, 136, 178];
    s.bodies.push(m1);

    // Hanging mass m2 directly under right tangent of pulley.
    let m2_id = s.alloc_id();
    let mut m2 = Body::new(
        m2_id,
        "m2",
        Shape::Box {
            width: 0.9,
            height: 0.9,
        },
        Vec2::new(pulley_pos.x + p_rad, pulley_pos.y - 2.3),
    );
    m2.mass = 2.5;
    m2.lock_rotation = true;
    m2.color = [214, 96, 54];
    s.bodies.push(m2);

    // Cable from m1 right face over pulley to m2 top face.
    let cid = s.alloc_id();
    let mut cable = Cable {
        id: cid,
        label: "T".into(),
        a: Anchor::Body {
            body_id: m1_id,
            local: Vec2::new(m1_w * 0.5, 0.0),
        },
        b: Anchor::Body {
            body_id: m2_id,
            local: Vec2::new(0.0, 0.45),
        },
        pulleys: vec![PulleyWaypoint {
            body_id: pid,
            side: -1.0,
            wrapped: true,
        }],
        length: 0.0,
        color: [60, 68, 82],
    };
    cable.length = compute_cable_geometry(&s, &cable).unwrap().length;
    s.cables.push(cable);

    s
}

fn inclined_plane_friction() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::InclinedPlaneFriction.title().into();
    add_ground(&mut s, 0.0, 22.0);

    let angle = 30.0_f64.to_radians();
    let base = 8.0;
    let height = base * angle.tan();
    let rid = s.alloc_id();
    let mut ramp = Body::new(
        rid,
        "Ramp 30°",
        Shape::Ramp {
            base,
            height,
            flip: false,
        },
        Vec2::new(0.0, height / 3.0),
    );
    ramp.mu_s = 0.25;
    ramp.mu_k = 0.20;
    s.bodies.push(ramp);

    let ramp_ref = s.body(rid).unwrap().clone();
    let slope_normal = Vec2::new(angle.sin(), angle.cos());
    let top_pt = ramp_ref.local_to_world(Vec2::new(-base / 3.0, 2.0 * height / 3.0));
    let slope_down = Vec2::new(angle.cos(), -angle.sin());

    let bid = s.alloc_id();
    let mut blk = Body::new(
        bid,
        "m = 3 kg",
        Shape::Box {
            width: 1.2,
            height: 0.8,
        },
        top_pt + slope_down * 2.2 + slope_normal * 0.4,
    );
    blk.angle = -angle;
    blk.mass = 3.0;
    blk.mu_s = 0.25;
    blk.mu_k = 0.20;
    blk.color = [45, 136, 178];
    s.bodies.push(blk);

    // Optional uphill force vector (toggled on to show FBD balance, editable in Inspector!).
    let fid = s.alloc_id();
    s.forces.push(AppliedForce {
        id: fid,
        label: "F".into(),
        body_id: bid,
        local_point: Vec2::ZERO,
        magnitude: 8.0,
        angle_deg: 180.0 - 30.0,
        local_frame: false,
        enabled: true,
        color: [220, 56, 56],
    });

    s
}

fn atwood_machine() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::AtwoodMachine.title().into();
    add_ground(&mut s, 0.0, 18.0);

    // Ceiling beam.
    let ceil_id = s.alloc_id();
    let mut ceil = Body::new(
        ceil_id,
        "Ceiling",
        Shape::Box {
            width: 8.0,
            height: 0.5,
        },
        Vec2::new(0.0, 7.25),
    );
    ceil.is_static = true;
    ceil.color = [108, 120, 134];
    s.bodies.push(ceil);

    let p_rad = 0.65;
    let pid = s.alloc_id();
    let pulley = Body::new(pid, "Pulley", Shape::Pulley { radius: p_rad }, Vec2::new(0.0, 6.0));
    s.bodies.push(pulley);

    let m1_id = s.alloc_id();
    let mut m1 = Body::new(
        m1_id,
        "m1",
        Shape::Box {
            width: 0.9,
            height: 0.9,
        },
        Vec2::new(-p_rad, 3.0),
    );
    m1.mass = 2.0;
    m1.lock_rotation = true;
    m1.color = [45, 136, 178];
    s.bodies.push(m1);

    let m2_id = s.alloc_id();
    let mut m2 = Body::new(
        m2_id,
        "m2",
        Shape::Box {
            width: 1.0,
            height: 1.0,
        },
        Vec2::new(p_rad, 4.0),
    );
    m2.mass = 3.0;
    m2.lock_rotation = true;
    m2.color = [214, 96, 54];
    s.bodies.push(m2);

    let cid = s.alloc_id();
    let mut cable = Cable {
        id: cid,
        label: "T".into(),
        a: Anchor::Body {
            body_id: m1_id,
            local: Vec2::new(0.0, 0.45),
        },
        b: Anchor::Body {
            body_id: m2_id,
            local: Vec2::new(0.0, 0.5),
        },
        pulleys: vec![PulleyWaypoint {
            body_id: pid,
            side: -1.0,
            wrapped: true,
        }],
        length: 0.0,
        color: [60, 68, 82],
    };
    cable.length = compute_cable_geometry(&s, &cable).unwrap().length;
    s.cables.push(cable);

    s
}

fn movable_pulley() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::MovablePulley.title().into();
    add_ground(&mut s, 0.0, 18.0);

    let ceil_id = s.alloc_id();
    let mut ceil = Body::new(
        ceil_id,
        "Support",
        Shape::Box {
            width: 8.0,
            height: 0.45,
        },
        Vec2::new(0.5, 7.2),
    );
    ceil.is_static = true;
    ceil.color = [108, 120, 134];
    s.bodies.push(ceil);

    let r = 0.55;
    // Movable pulley carrying a 4 kg hanging block.
    let mp_id = s.alloc_id();
    let mut mp = Body::new(mp_id, "Movable", Shape::Pulley { radius: r }, Vec2::new(-0.6, 3.6));
    mp.is_static = false;
    mp.mass = 0.4;
    mp.lock_rotation = true;
    mp.color = [180, 120, 45];
    s.bodies.push(mp);

    let load_id = s.alloc_id();
    let mut load = Body::new(
        load_id,
        "M = 4 kg",
        Shape::Box {
            width: 1.1,
            height: 1.1,
        },
        Vec2::new(-0.6, 1.9),
    );
    load.mass = 4.0;
    load.lock_rotation = true;
    load.color = [45, 136, 178];
    s.bodies.push(load);

    // Rigid rod connecting movable pulley axle to hanging load.
    let rid = s.alloc_id();
    s.rods.push(Rod {
        id: rid,
        label: "Hook".into(),
        a: Anchor::Body {
            body_id: mp_id,
            local: Vec2::ZERO,
        },
        b: Anchor::Body {
            body_id: load_id,
            local: Vec2::new(0.0, 0.55),
        },
        length: 3.6 - (1.9 + 0.55),
        color: [90, 95, 105],
    });

    // Fixed redirect pulley on the right.
    let fp_id = s.alloc_id();
    let fp = Body::new(
        fp_id,
        "Fixed",
        Shape::Pulley { radius: r },
        Vec2::new(-0.6 + 2.0 * r, 6.2),
    );
    s.bodies.push(fp);

    // Counterweight m = 2.6 kg (slightly heavier than half of 4.4 kg so it lifts the load!).
    let cw_id = s.alloc_id();
    let mut cw = Body::new(
        cw_id,
        "m = 2.6 kg",
        Shape::Box {
            width: 0.9,
            height: 0.9,
        },
        Vec2::new(-0.6 + 3.0 * r, 4.0),
    );
    cw.mass = 2.6;
    cw.lock_rotation = true;
    cw.color = [214, 96, 54];
    s.bodies.push(cw);

    // Single continuous cable: ceiling -> under movable pulley -> over fixed pulley -> counterweight.
    let cid = s.alloc_id();
    let mut cable = Cable {
        id: cid,
        label: "T".into(),
        a: Anchor::World(Vec2::new(-0.6 - r, 6.97)),
        b: Anchor::Body {
            body_id: cw_id,
            local: Vec2::new(0.0, 0.45),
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
        color: [60, 68, 82],
    };
    cable.length = compute_cable_geometry(&s, &cable).unwrap().length;
    s.cables.push(cable);

    s
}

fn spring_oscillators() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::SpringOscillators.title().into();
    add_ground(&mut s, 0.0, 18.0);

    // Ceiling bar for vertical harmonic oscillators.
    let ceil_id = s.alloc_id();
    let mut ceil = Body::new(
        ceil_id,
        "Ceiling",
        Shape::Box {
            width: 10.0,
            height: 0.45,
        },
        Vec2::new(0.0, 6.8),
    );
    ceil.is_static = true;
    ceil.color = [108, 120, 134];
    s.bodies.push(ceil);

    // Left: undamped vertical spring-mass oscillator.
    let m1_id = s.alloc_id();
    let mut m1 = Body::new(
        m1_id,
        "m1 (k=40)",
        Shape::Box {
            width: 1.0,
            height: 0.8,
        },
        Vec2::new(-3.0, 3.0),
    );
    m1.mass = 2.0;
    m1.lock_rotation = true;
    m1.color = [45, 136, 178];
    s.bodies.push(m1);

    let s1_id = s.alloc_id();
    s.springs.push(Spring {
        id: s1_id,
        label: "k1".into(),
        a: Anchor::World(Vec2::new(-3.0, 6.57)),
        b: Anchor::Body {
            body_id: m1_id,
            local: Vec2::new(0.0, 0.4),
        },
        k: 40.0,
        rest_length: 2.2,
        damping: 0.0,
        tension_only: false,
        color: [212, 118, 28],
    });

    // Center: coupled double vertical spring-mass oscillator!
    let m2_id = s.alloc_id();
    let mut m2 = Body::new(
        m2_id,
        "m2",
        Shape::Box {
            width: 0.9,
            height: 0.7,
        },
        Vec2::new(0.5, 4.4),
    );
    m2.mass = 1.5;
    m2.lock_rotation = true;
    m2.color = [56, 158, 114];
    s.bodies.push(m2);

    let m3_id = s.alloc_id();
    let mut m3 = Body::new(
        m3_id,
        "m3",
        Shape::Box {
            width: 0.9,
            height: 0.7,
        },
        Vec2::new(0.5, 2.0),
    );
    m3.mass = 1.5;
    m3.lock_rotation = true;
    m3.color = [214, 96, 54];
    s.bodies.push(m3);

    let s2_id = s.alloc_id();
    s.springs.push(Spring {
        id: s2_id,
        label: "k2".into(),
        a: Anchor::World(Vec2::new(0.5, 6.57)),
        b: Anchor::Body {
            body_id: m2_id,
            local: Vec2::new(0.0, 0.35),
        },
        k: 45.0,
        rest_length: 1.6,
        damping: 0.1,
        tension_only: false,
        color: [212, 118, 28],
    });

    let s3_id = s.alloc_id();
    s.springs.push(Spring {
        id: s3_id,
        label: "k3".into(),
        a: Anchor::Body {
            body_id: m2_id,
            local: Vec2::new(0.0, -0.35),
        },
        b: Anchor::Body {
            body_id: m3_id,
            local: Vec2::new(0.0, 0.35),
        },
        k: 30.0,
        rest_length: 1.5,
        damping: 0.1,
        tension_only: false,
        color: [195, 80, 145],
    });

    // Right: horizontal spring on frictionless floor.
    let wall_id = s.alloc_id();
    let mut wall = Body::new(
        wall_id,
        "Wall",
        Shape::Box {
            width: 0.4,
            height: 2.0,
        },
        Vec2::new(3.0, 1.0),
    );
    wall.is_static = true;
    wall.color = [108, 120, 134];
    s.bodies.push(wall);

    let m4_id = s.alloc_id();
    let mut m4 = Body::new(
        m4_id,
        "m4",
        Shape::Box {
            width: 1.0,
            height: 0.8,
        },
        Vec2::new(6.8, 0.4),
    );
    m4.mass = 2.0;
    m4.mu_s = 0.0;
    m4.mu_k = 0.0;
    m4.color = [132, 94, 194];
    s.bodies.push(m4);

    let s4_id = s.alloc_id();
    s.springs.push(Spring {
        id: s4_id,
        label: "k4".into(),
        a: Anchor::World(Vec2::new(3.2, 0.4)),
        b: Anchor::Body {
            body_id: m4_id,
            local: Vec2::new(-0.5, 0.0),
        },
        k: 25.0,
        rest_length: 2.0,
        damping: 0.0,
        tension_only: false,
        color: [212, 118, 28],
    });

    s
}

fn table_spring_pulley() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::TableSpringPulley.title().into();
    add_ground(&mut s, 0.0, 20.0);

    // Elevated table + left stop wall.
    let table_id = s.alloc_id();
    let mut table = Body::new(
        table_id,
        "Table",
        Shape::Box {
            width: 9.0,
            height: 0.6,
        },
        Vec2::new(-2.0, 3.7),
    );
    table.is_static = true;
    table.mu_s = 0.15;
    table.mu_k = 0.12;
    table.color = [108, 120, 134];
    s.bodies.push(table);

    let wall_id = s.alloc_id();
    let mut wall = Body::new(
        wall_id,
        "Wall",
        Shape::Box {
            width: 0.4,
            height: 2.2,
        },
        Vec2::new(-6.3, 5.1),
    );
    wall.is_static = true;
    wall.color = [108, 120, 134];
    s.bodies.push(wall);

    // Block m1 connected to left wall by a spring, and to hanging m2 via cable over pulley!
    let m1_id = s.alloc_id();
    let mut m1 = Body::new(
        m1_id,
        "m1",
        Shape::Box {
            width: 1.2,
            height: 0.9,
        },
        Vec2::new(-2.2, 4.45),
    );
    m1.mass = 3.0;
    m1.mu_s = 0.15;
    m1.mu_k = 0.12;
    m1.color = [45, 136, 178];
    s.bodies.push(m1);

    let sid = s.alloc_id();
    s.springs.push(Spring {
        id: sid,
        label: "k = 20".into(),
        a: Anchor::World(Vec2::new(-6.1, 4.45)),
        b: Anchor::Body {
            body_id: m1_id,
            local: Vec2::new(-0.6, 0.0),
        },
        k: 20.0,
        rest_length: 3.3,
        damping: 0.3,
        tension_only: false,
        color: [212, 118, 28],
    });

    // Pulley at table edge (2.5, 4.0).
    let p_rad = 0.45;
    let pid = s.alloc_id();
    let pulley = Body::new(
        pid,
        "Pulley",
        Shape::Pulley { radius: p_rad },
        Vec2::new(2.75, 4.0),
    );
    s.bodies.push(pulley);

    let m2_id = s.alloc_id();
    let mut m2 = Body::new(
        m2_id,
        "m2",
        Shape::Box {
            width: 0.9,
            height: 0.9,
        },
        Vec2::new(2.75 + p_rad, 2.2),
    );
    m2.mass = 2.5;
    m2.lock_rotation = true;
    m2.color = [214, 96, 54];
    s.bodies.push(m2);

    let cid = s.alloc_id();
    let mut cable = Cable {
        id: cid,
        label: "T".into(),
        a: Anchor::Body {
            body_id: m1_id,
            local: Vec2::new(0.6, 0.0),
        },
        b: Anchor::Body {
            body_id: m2_id,
            local: Vec2::new(0.0, 0.45),
        },
        pulleys: vec![PulleyWaypoint {
            body_id: pid,
            side: -1.0,
            wrapped: true,
        }],
        length: 0.0,
        color: [60, 68, 82],
    };
    cable.length = compute_cable_geometry(&s, &cable).unwrap().length;
    s.cables.push(cable);

    s
}

fn pendulums() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::Pendulums.title().into();
    add_ground(&mut s, 0.0, 18.0);

    // Simple pendulum on the left.
    let p1_pivot = Vec2::new(-3.2, 6.2);
    let l1 = 3.2;
    let ang1 = -40.0_f64.to_radians();
    let b1_id = s.alloc_id();
    let mut b1 = Body::new(
        b1_id,
        "m1",
        Shape::Circle { radius: 0.42 },
        p1_pivot + Vec2::new(l1 * ang1.sin(), -l1 * ang1.cos()),
    );
    b1.mass = 2.0;
    b1.color = [45, 136, 178];
    s.bodies.push(b1);

    let r1_id = s.alloc_id();
    s.rods.push(Rod {
        id: r1_id,
        label: "L1".into(),
        a: Anchor::World(p1_pivot),
        b: Anchor::Body {
            body_id: b1_id,
            local: Vec2::ZERO,
        },
        length: l1,
        color: [70, 78, 92],
    });

    // Double pendulum on the right!
    let p2_pivot = Vec2::new(2.2, 6.2);
    let l2 = 2.1;
    let l3 = 2.0;
    let b2_pos = p2_pivot + Vec2::new(l2 * 0.9, -l2 * 0.4359);
    let b3_pos = b2_pos + Vec2::new(l3 * 0.7, -l3 * 0.7141);

    let b2_id = s.alloc_id();
    let mut b2 = Body::new(b2_id, "m2", Shape::Circle { radius: 0.36 }, b2_pos);
    b2.mass = 1.5;
    b2.color = [56, 158, 114];
    s.bodies.push(b2);

    let b3_id = s.alloc_id();
    let mut b3 = Body::new(b3_id, "m3", Shape::Circle { radius: 0.36 }, b3_pos);
    b3.mass = 1.5;
    b3.color = [214, 96, 54];
    s.bodies.push(b3);

    let r2_id = s.alloc_id();
    s.rods.push(Rod {
        id: r2_id,
        label: "L2".into(),
        a: Anchor::World(p2_pivot),
        b: Anchor::Body {
            body_id: b2_id,
            local: Vec2::ZERO,
        },
        length: p2_pivot.distance(b2_pos),
        color: [70, 78, 92],
    });

    let r3_id = s.alloc_id();
    s.rods.push(Rod {
        id: r3_id,
        label: "L3".into(),
        a: Anchor::Body {
            body_id: b2_id,
            local: Vec2::ZERO,
        },
        b: Anchor::Body {
            body_id: b3_id,
            local: Vec2::ZERO,
        },
        length: b2_pos.distance(b3_pos),
        color: [70, 78, 92],
    });

    s
}

fn newtons_cradle() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::NewtonsCradle.title().into();
    add_ground(&mut s, 0.0, 18.0);

    let bar_id = s.alloc_id();
    let mut bar = Body::new(
        bar_id,
        "Frame",
        Shape::Box {
            width: 8.0,
            height: 0.4,
        },
        Vec2::new(0.0, 6.2),
    );
    bar.is_static = true;
    bar.color = [108, 120, 134];
    s.bodies.push(bar);

    let r = 0.42;
    let l = 3.5;
    let count = 5;
    let start_x = -((count - 1) as f64) * r;
    for i in 0..count {
        let px = start_x + (i as f64) * (2.0 * r + 0.002);
        let pivot = Vec2::new(px, 6.0);
        let pos = if i == 0 {
            let ang = -50.0_f64.to_radians();
            pivot + Vec2::new(l * ang.sin(), -l * ang.cos())
        } else {
            Vec2::new(px, 6.0 - l)
        };
        let bid = s.alloc_id();
        let mut ball = Body::new(
            bid,
            format!("B{}", i + 1),
            Shape::Circle { radius: r },
            pos,
        );
        ball.mass = 1.0;
        ball.restitution = 0.99;
        ball.mu_s = 0.0;
        ball.mu_k = 0.0;
        ball.color = if i == 0 {
            [214, 96, 54]
        } else {
            [72, 118, 168]
        };
        s.bodies.push(ball);

        let cid = s.alloc_id();
        s.cables.push(Cable {
            id: cid,
            label: format!("T{}", i + 1),
            a: Anchor::World(pivot),
            b: Anchor::Body {
                body_id: bid,
                local: Vec2::ZERO,
            },
            pulleys: Vec::new(),
            length: l,
            color: [85, 92, 105],
        });
    }

    s
}

fn seesaw_lever() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::SeesawLever.title().into();
    add_ground(&mut s, 0.0, 18.0);

    // Fulcrum triangle.
    let fulc_id = s.alloc_id();
    let mut fulc = Body::new(
        fulc_id,
        "Fulcrum",
        Shape::Box {
            width: 0.6,
            height: 1.5,
        },
        Vec2::new(0.0, 0.75),
    );
    fulc.is_static = true;
    fulc.collidable = false;
    fulc.color = [108, 120, 134];
    s.bodies.push(fulc);

    // Plank pinned at its center (0, 1.8).
    let plank_id = s.alloc_id();
    let mut plank = Body::new(
        plank_id,
        "Lever",
        Shape::Box {
            width: 8.0,
            height: 0.3,
        },
        Vec2::new(0.0, 1.8),
    );
    plank.mass = 2.0;
    plank.mu_s = 0.6;
    plank.mu_k = 0.5;
    plank.color = [168, 124, 72];
    s.bodies.push(plank);

    let pin_id = s.alloc_id();
    s.pins.push(PinJoint {
        id: pin_id,
        label: "Pivot".into(),
        a: Anchor::World(Vec2::new(0.0, 1.8)),
        b: Anchor::Body {
            body_id: plank_id,
            local: Vec2::ZERO,
        },
    });

    // Left mass: 4 kg at d = 1.5 m -> torque = 6 kg·m.
    let m1_id = s.alloc_id();
    let mut m1 = Body::new(
        m1_id,
        "4 kg",
        Shape::Box {
            width: 1.0,
            height: 1.0,
        },
        Vec2::new(-1.5, 2.45),
    );
    m1.mass = 4.0;
    m1.mu_s = 0.6;
    m1.mu_k = 0.5;
    m1.color = [45, 136, 178];
    s.bodies.push(m1);

    // Right mass: 2.5 kg at d = 3.0 m -> torque = 7.5 kg·m (tips gently right!).
    let m2_id = s.alloc_id();
    let mut m2 = Body::new(
        m2_id,
        "2.5 kg",
        Shape::Box {
            width: 0.85,
            height: 0.85,
        },
        Vec2::new(3.0, 2.38),
    );
    m2.mass = 2.5;
    m2.mu_s = 0.6;
    m2.mu_k = 0.5;
    m2.color = [214, 96, 54];
    s.bodies.push(m2);

    s
}

fn blank_canvas() -> Scene {
    let mut s = Scene::default();
    s.name = "Blank Canvas".into();
    add_ground(&mut s, 0.0, 24.0);
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::SimTelemetry;
    use crate::physics::step_scene;

    #[test]
    fn all_presets_simulate_stably_and_roundtrip_json() {
        for &preset in PresetId::ALL {
            let scene = build_preset(preset);
            let json = serde_json::to_string(&scene).expect("serialize preset");
            let mut decoded: Scene = serde_json::from_str(&json).expect("deserialize preset");
            let mut tel = SimTelemetry::default();
            for _ in 0..360 {
                step_scene(&mut decoded, &mut tel, 1.0 / 60.0);
            }
            for b in &decoded.bodies {
                assert!(
                    b.pos.is_finite() && b.vel.is_finite() && b.angle.is_finite(),
                    "preset {:?} body {} non-finite: pos={:?} vel={:?}",
                    preset,
                    b.label,
                    b.pos,
                    b.vel
                );
                assert!(
                    b.pos.length() < 60.0 && b.vel.length() < 40.0,
                    "preset {:?} body {} exploded: pos={:?} vel={:?}",
                    preset,
                    b.label,
                    b.pos,
                    b.vel
                );
            }
        }
    }
}
