#![allow(clippy::field_reassign_with_default)]

use crate::circuit::{CircuitSchematic, CircuitTemplate};
use crate::math::Vec2;
use crate::model::{
    cogwheel_mesh_angle, default_cogwheel_tooth_depth, l_shape_polygon_vertices,
    normalize_polygon_ccw_and_centroid, regular_polygon_vertices, star_polygon_vertices, Anchor,
    AppliedForce, Belt, BeltConnector, BeltNode, Body, Cable, CircuitInLink, CircuitInSource,
    CircuitModule, ElectricDevice, ElectricDeviceKind, FluidZone, MaterialPreset, PinJoint,
    PulleyWaypoint, Rod, Scene, Shape, Spring,
};
use crate::physics::{compute_belt_geometry, compute_cable_geometry};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PresetId {
    InclinedPlanePulley,
    InclinedPlaneFriction,
    AtwoodMachine,
    MovablePulley,
    SpringOscillators,
    DrivenResonance,
    TableSpringPulley,
    Pendulums,
    NewtonsCradle,
    SeesawLever,
    ProjectileAngles,
    ArchimedesBuoyancy,
    MotorizedCart,
    BilliardCollision,
    CustomPolygons,
    CogwheelGearTrain,
    BeltDriveCircuit,
    MotorizedElevator,
    ElectricCircuitLab,
    BlankCanvas,
}

impl PresetId {
    pub const ALL: &'static [PresetId] = &[
        PresetId::InclinedPlanePulley,
        PresetId::InclinedPlaneFriction,
        PresetId::AtwoodMachine,
        PresetId::MovablePulley,
        PresetId::SpringOscillators,
        PresetId::DrivenResonance,
        PresetId::TableSpringPulley,
        PresetId::Pendulums,
        PresetId::NewtonsCradle,
        PresetId::SeesawLever,
        PresetId::ProjectileAngles,
        PresetId::ArchimedesBuoyancy,
        PresetId::MotorizedCart,
        PresetId::BilliardCollision,
        PresetId::CustomPolygons,
        PresetId::CogwheelGearTrain,
        PresetId::BeltDriveCircuit,
        PresetId::MotorizedElevator,
        PresetId::ElectricCircuitLab,
        PresetId::BlankCanvas,
    ];

    pub fn slug(self) -> &'static str {
        match self {
            Self::InclinedPlanePulley => "inclined-pulley",
            Self::InclinedPlaneFriction => "inclined-friction",
            Self::AtwoodMachine => "atwood",
            Self::MovablePulley => "movable-pulley",
            Self::SpringOscillators => "springs",
            Self::DrivenResonance => "resonance",
            Self::TableSpringPulley => "table-pulley",
            Self::Pendulums => "pendulums",
            Self::NewtonsCradle => "cradle",
            Self::SeesawLever => "seesaw",
            Self::ProjectileAngles => "projectiles",
            Self::ArchimedesBuoyancy => "archimedes",
            Self::MotorizedCart => "motor-cart",
            Self::BilliardCollision => "billiards",
            Self::CustomPolygons => "polygons",
            Self::CogwheelGearTrain => "gears",
            Self::BeltDriveCircuit => "belts",
            Self::MotorizedElevator => "elevator",
            Self::ElectricCircuitLab => "circuit-lab",
            Self::BlankCanvas => "blank",
        }
    }

    pub fn from_slug(input: &str) -> Option<Self> {
        let s = input.trim().to_ascii_lowercase();
        Self::ALL
            .iter()
            .copied()
            .find(|p| p.slug() == s || p.title().to_ascii_lowercase() == s)
            .or(match s.as_str() {
                "incline" | "ramp" => Some(Self::InclinedPlanePulley),
                "friction" => Some(Self::InclinedPlaneFriction),
                "pulley" => Some(Self::AtwoodMachine),
                "spring" | "resort" | "resorts" | "shm" => Some(Self::SpringOscillators),
                "pendulum" => Some(Self::Pendulums),
                "projectile" | "cannon" => Some(Self::ProjectileAngles),
                "buoyancy" | "water" | "fluid" => Some(Self::ArchimedesBuoyancy),
                "car" | "cart" | "motor" => Some(Self::MotorizedCart),
                "polygon" | "poly" | "shapes" => Some(Self::CustomPolygons),
                "gear" | "cog" | "cogs" | "cogwheel" | "cogwheels" | "geartrain" => {
                    Some(Self::CogwheelGearTrain)
                }
                "belt" | "belt-drive" | "beltdrive" => Some(Self::BeltDriveCircuit),
                "elevators" | "lift" | "hoist" | "winch" => Some(Self::MotorizedElevator),
                "circuit" | "circuits" | "electric" | "solar" | "pump" => {
                    Some(Self::ElectricCircuitLab)
                }
                "empty" => Some(Self::BlankCanvas),
                _ => None,
            })
    }

    pub fn title(self) -> &'static str {
        match self {
            Self::InclinedPlanePulley => "Inclined Plane + Pulley + Mass",
            Self::InclinedPlaneFriction => "Inclined Plane (Friction & Push)",
            Self::AtwoodMachine => "Atwood Machine",
            Self::MovablePulley => "Movable Pulley (2:1 Advantage)",
            Self::SpringOscillators => "Spring Oscillators (Resorts)",
            Self::DrivenResonance => "Driven Harmonic Resonance",
            Self::TableSpringPulley => "Table Block + Spring + Pulley",
            Self::Pendulums => "Simple & Double Pendulum",
            Self::NewtonsCradle => "Newton's Cradle (Elastic)",
            Self::SeesawLever => "Seesaw / Lever Equilibrium",
            Self::ProjectileAngles => "Projectile Angles (30°, 45°, 60°)",
            Self::ArchimedesBuoyancy => "Archimedes Buoyancy & Dynamometer",
            Self::MotorizedCart => "Motorized Cart Climbing Ramp",
            Self::BilliardCollision => "2D Elastic Billiard Collision",
            Self::CustomPolygons => "Custom Polygons (Bowl & Tumblers)",
            Self::CogwheelGearTrain => "Cogwheel Gear Train (10T : 20T : 10T)",
            Self::BeltDriveCircuit => "Belt Drive Circuit (4-Connector Loop)",
            Self::MotorizedElevator => "Elevator (Motor & Belt Pulley Hoist)",
            Self::ElectricCircuitLab => "Electric Circuit (Motor, Lamp, Pump)",
            Self::BlankCanvas => "Blank Canvas (Ground Only)",
        }
    }

    pub fn summary(self) -> &'static str {
        match self {
            Self::InclinedPlanePulley => "2 kg block on 30° ramp coupled over apex pulley to 2.5 kg hanging mass",
            Self::InclinedPlaneFriction => "3 kg block on 30° frictional ramp with uphill external force vector",
            Self::AtwoodMachine => "2 kg and 3 kg masses over fixed ideal pulley (a = g/5, T = 2.4g)",
            Self::MovablePulley => "4 kg load on movable pulley lifted by 2.6 kg counterweight (2:1 mechanical advantage)",
            Self::SpringOscillators => "Undamped vertical, coupled two-body, and frictionless horizontal spring oscillators",
            Self::DrivenResonance => "Sinusoidal driving force F(t) = F0 cos(2πft) exciting natural spring-mass frequency",
            Self::TableSpringPulley => "3 kg table mass anchored by spring and pulled over corner pulley",
            Self::Pendulums => "Side-by-side simple harmonic pendulum and chaotic double pendulum",
            Self::NewtonsCradle => "Five elastic spheres suspended on inextensible cables transferring momentum",
            Self::SeesawLever => "Pinned 8 m lever beam balancing unequal torques on left and right arms",
            Self::ProjectileAngles => "Three balls launched at 30°, 45°, and 60° at v0 = 11 m/s comparing range & apex",
            Self::ArchimedesBuoyancy => "Floating wood block and spring-suspended iron block in water tank (FA = ρVg)",
            Self::MotorizedCart => "Rear- and front-driven wheeled vehicle climbing a 20° inclined plane",
            Self::BilliardCollision => "Zero-gravity oblique elastic collision demonstrating 90° equal-mass scattering",
            Self::CustomPolygons => "Concave fixed catch-bowl and custom dynamic convex & concave polygons",
            Self::CogwheelGearTrain => "Motorized 10-tooth driver meshing with 20-tooth reducer and 10-tooth output cogwheel",
            Self::BeltDriveCircuit => "4-connector drive belt linking a motorized cogwheel, idler pulley, reversed wheel, and dynamo cogwheel",
            Self::MotorizedElevator => "Side-by-side motorized counterweight traction elevator and belt-driven winch pulley hoist",
            Self::ElectricCircuitLab => "Solar + Battery circuit box powering a motorized cogwheel, lamp, and fluid pump",
            Self::BlankCanvas => "Clean horizontal ground floor ready for custom problem drawing",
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
    b.color = [100, 116, 139];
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
        PresetId::DrivenResonance => driven_resonance(),
        PresetId::TableSpringPulley => table_spring_pulley(),
        PresetId::Pendulums => pendulums(),
        PresetId::NewtonsCradle => newtons_cradle(),
        PresetId::SeesawLever => seesaw_lever(),
        PresetId::ProjectileAngles => projectile_angles(),
        PresetId::ArchimedesBuoyancy => archimedes_buoyancy(),
        PresetId::MotorizedCart => motorized_cart(),
        PresetId::BilliardCollision => billiard_collision(),
        PresetId::CustomPolygons => custom_polygons(),
        PresetId::CogwheelGearTrain => cogwheel_gear_train(),
        PresetId::BeltDriveCircuit => belt_drive_circuit(),
        PresetId::MotorizedElevator => motorized_elevator(),
        PresetId::ElectricCircuitLab => electric_circuit_lab(),
        PresetId::BlankCanvas => blank_canvas(),
    }
}

fn inclined_plane_pulley() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::InclinedPlanePulley.title().into();
    add_ground(&mut s, 0.0, 22.0);

    let angle = 30.0_f64.to_radians();
    let base = 7.5;
    let height = base * angle.tan();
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

    let ramp_ref = s.body(ramp_id).unwrap().clone();
    let apex = ramp_ref.local_to_world(Vec2::new(base / 3.0, 2.0 * height / 3.0));
    let slope_dir = Vec2::new(angle.cos(), angle.sin());
    let slope_normal = Vec2::new(-angle.sin(), angle.cos());

    let p_rad = 0.38;
    let pulley_pos = apex + slope_dir * 0.50 + slope_normal * 0.02;
    let pid = s.alloc_id();
    let pulley = Body::new(pid, "Pulley", Shape::Pulley { radius: p_rad }, pulley_pos);
    s.bodies.push(pulley);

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
    m1.color = [56, 152, 208];
    s.bodies.push(m1);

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
    m2.color = [234, 112, 52];
    s.bodies.push(m2);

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
        color: [90, 102, 120],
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
    blk.color = [56, 152, 208];
    s.bodies.push(blk);

    let fid = s.alloc_id();
    s.forces.push(AppliedForce {
        id: fid,
        label: "F".into(),
        body_id: bid,
        local_point: Vec2::ZERO,
        magnitude: 8.0,
        angle_deg: 150.0,
        local_frame: false,
        enabled: true,
        frequency_hz: 0.0,
        phase_deg: 0.0,
        color: [239, 68, 68],
    });

    s
}

fn atwood_machine() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::AtwoodMachine.title().into();
    add_ground(&mut s, 0.0, 18.0);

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
    ceil.color = [100, 116, 139];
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
    m1.color = [56, 152, 208];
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
    m2.color = [234, 112, 52];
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
        color: [90, 102, 120],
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
    ceil.color = [100, 116, 139];
    s.bodies.push(ceil);

    let r = 0.55;
    let mp_id = s.alloc_id();
    let mut mp = Body::new(mp_id, "Movable", Shape::Pulley { radius: r }, Vec2::new(-0.6, 3.6));
    mp.is_static = false;
    mp.mass = 0.4;
    mp.lock_rotation = true;
    mp.color = [217, 138, 48];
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
    load.color = [56, 152, 208];
    s.bodies.push(load);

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

    let fp_id = s.alloc_id();
    let fp = Body::new(
        fp_id,
        "Fixed",
        Shape::Pulley { radius: r },
        Vec2::new(-0.6 + 2.0 * r, 6.2),
    );
    s.bodies.push(fp);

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
    cw.color = [234, 112, 52];
    s.bodies.push(cw);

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
        color: [90, 102, 120],
    };
    cable.length = compute_cable_geometry(&s, &cable).unwrap().length;
    s.cables.push(cable);

    s
}

fn spring_oscillators() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::SpringOscillators.title().into();
    add_ground(&mut s, 0.0, 18.0);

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
    ceil.color = [100, 116, 139];
    s.bodies.push(ceil);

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
    m1.color = [56, 152, 208];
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
        color: [245, 158, 11],
    });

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
    m2.color = [34, 197, 94];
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
    m3.color = [234, 112, 52];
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
        color: [245, 158, 11],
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
        color: [217, 70, 239],
    });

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
    wall.color = [100, 116, 139];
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
    m4.color = [139, 92, 246];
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
        color: [245, 158, 11],
    });

    s
}

fn driven_resonance() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::DrivenResonance.title().into();
    add_ground(&mut s, 0.0, 18.0);

    // Two identical frictionless oscillators: top driven AT natural frequency f0 = 0.5 Hz,
    // bottom driven OFF resonance at f = 1.15 Hz!
    let k = 4.0 * std::f64::consts::PI * std::f64::consts::PI * 0.25 * 2.0; // m=2, f0 = 0.5 Hz -> k = 2*pi^2 = 19.739

    let plat_id = s.alloc_id();
    let mut plat = Body::new(
        plat_id,
        "Shelf",
        Shape::Box {
            width: 14.0,
            height: 0.35,
        },
        Vec2::new(0.0, 3.2),
    );
    plat.is_static = true;
    plat.mu_s = 0.0;
    plat.mu_k = 0.0;
    s.bodies.push(plat);

    for (row, freq, label, col, y_floor) in [
        (0, 0.50, "Resonant (f=0.50Hz)", [234, 112, 52], 3.375),
        (1, 1.15, "Off-Res (f=1.15Hz)", [56, 152, 208], 0.0),
    ] {
        let _ = row;
        let bid = s.alloc_id();
        let mut blk = Body::new(
            bid,
            label,
            Shape::Box {
                width: 1.1,
                height: 0.8,
            },
            Vec2::new(0.0, y_floor + 0.4),
        );
        blk.mass = 2.0;
        blk.mu_s = 0.0;
        blk.mu_k = 0.0;
        blk.lock_rotation = true;
        blk.color = col;
        s.bodies.push(blk);

        let sid = s.alloc_id();
        s.springs.push(Spring {
            id: sid,
            label: "k".into(),
            a: Anchor::World(Vec2::new(-5.5, y_floor + 0.4)),
            b: Anchor::Body {
                body_id: bid,
                local: Vec2::new(-0.55, 0.0),
            },
            k,
            rest_length: 4.95,
            damping: 0.35,
            tension_only: false,
            color: [245, 158, 11],
        });

        let fid = s.alloc_id();
        s.forces.push(AppliedForce {
            id: fid,
            label: format!("F({freq:.2}Hz)"),
            body_id: bid,
            local_point: Vec2::ZERO,
            magnitude: 6.0,
            angle_deg: 0.0,
            local_frame: false,
            enabled: true,
            frequency_hz: freq,
            phase_deg: 0.0,
            color: [239, 68, 68],
        });
    }

    s
}

fn table_spring_pulley() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::TableSpringPulley.title().into();
    add_ground(&mut s, 0.0, 20.0);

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
    table.color = [100, 116, 139];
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
    wall.color = [100, 116, 139];
    s.bodies.push(wall);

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
    m1.color = [56, 152, 208];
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
        color: [245, 158, 11],
    });

    let p_rad = 0.45;
    let pid = s.alloc_id();
    let pulley = Body::new(
        pid,
        "Pulley",
        Shape::Pulley { radius: p_rad },
        Vec2::new(2.95, 4.0),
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
        Vec2::new(2.95 + p_rad, 2.2),
    );
    m2.mass = 2.5;
    m2.lock_rotation = true;
    m2.color = [234, 112, 52];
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
        color: [90, 102, 120],
    };
    cable.length = compute_cable_geometry(&s, &cable).unwrap().length;
    s.cables.push(cable);

    s
}

fn pendulums() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::Pendulums.title().into();
    add_ground(&mut s, 0.0, 18.0);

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
    b1.color = [56, 152, 208];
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
        color: [90, 102, 120],
    });

    let p2_pivot = Vec2::new(2.2, 6.2);
    let l2 = 2.1;
    let l3 = 2.0;
    let b2_pos = p2_pivot + Vec2::new(l2 * 0.9, -l2 * 0.4359);
    let b3_pos = b2_pos + Vec2::new(l3 * 0.7, -l3 * 0.7141);

    let b2_id = s.alloc_id();
    let mut b2 = Body::new(b2_id, "m2", Shape::Circle { radius: 0.36 }, b2_pos);
    b2.mass = 1.5;
    b2.color = [34, 197, 94];
    s.bodies.push(b2);

    let b3_id = s.alloc_id();
    let mut b3 = Body::new(b3_id, "m3", Shape::Circle { radius: 0.36 }, b3_pos);
    b3.mass = 1.5;
    b3.color = [234, 112, 52];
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
        color: [90, 102, 120],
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
        color: [90, 102, 120],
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
    bar.color = [100, 116, 139];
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
        let mut ball = Body::new(bid, format!("B{}", i + 1), Shape::Circle { radius: r }, pos);
        ball.mass = 1.0;
        ball.restitution = 0.99;
        ball.mu_s = 0.0;
        ball.mu_k = 0.0;
        ball.color = if i == 0 {
            [234, 112, 52]
        } else {
            [56, 152, 208]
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
            color: [100, 112, 130],
        });
    }

    s
}

fn seesaw_lever() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::SeesawLever.title().into();
    add_ground(&mut s, 0.0, 18.0);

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
    fulc.color = [100, 116, 139];
    s.bodies.push(fulc);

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
    plank.color = [180, 122, 70];
    s.bodies.push(plank);

    let pin_id = s.alloc_id();
    s.pins.push(PinJoint::new(
        pin_id,
        "Pivot",
        Anchor::World(Vec2::new(0.0, 1.8)),
        Anchor::Body {
            body_id: plank_id,
            local: Vec2::ZERO,
        },
    ));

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
    m1.color = [56, 152, 208];
    s.bodies.push(m1);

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
    m2.color = [234, 112, 52];
    s.bodies.push(m2);

    s
}

fn projectile_angles() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::ProjectileAngles.title().into();
    s.settings.gravity = 10.0;
    add_ground(&mut s, 0.0, 28.0);

    // Three balls launched from (-6.5, 0.35) with speed v0 = 11 m/s at 30°, 45°, 60°.
    // Notice 30° and 60° share identical horizontal range, while 45° achieves max range!
    let v0 = 11.0;
    for (deg, col) in [
        (30.0_f64, [56, 152, 208]),
        (45.0_f64, [245, 158, 11]),
        (60.0_f64, [236, 72, 153]),
    ] {
        let id = s.alloc_id();
        let mut ball = Body::new(
            id,
            format!("{:.0}°", deg),
            Shape::Circle { radius: 0.28 },
            Vec2::new(-6.5, 0.30),
        );
        ball.mass = 1.0;
        ball.vel = Vec2::from_angle(deg.to_radians()) * v0;
        ball.restitution = 0.35;
        ball.mu_s = 0.25;
        ball.mu_k = 0.20;
        // Disable inter-ball collision at the launch origin by staggering Z via collidable=true
        // with tiny x-offset? No: collidable=true with 0.65m y/x separation? Wait: if they launch
        // from identical x with different y they'd have different range! Instead launch from same y=0.30
        // and disable ball-ball overlap only? Even simpler: keep them collidable=false and put a visual
        // target floor, OR stagger launch x? No: if collidable=true and they overlap at t=0, they push
        // apart! Setting `collidable = true` with `y = 0.30` and spacing? Wait: if we launch from 3
        // thin horizontal ledges at the same height? No, if `collidable = false` they pass right through
        // the ground! Instead, launch at t=0 separated by 0m in y? No: place 3 identical side-by-side
        // markers or give them `radius = 0.22` and launch from `x = -6.5`? Wait: if they start at the
        // exact same `(x, y)` with `collidable = true`, they collide with EACH OTHER at t=0!
        // Cleanest textbook setup: launch from 3 stacked thin launch pads? No — then heights differ!
        // Launch from `x = -7.0, -4.0, -1.0`? No, comparing landing spot from the SAME `x = -6.5` is the
        // whole point! Wait: after 1 frame (`1/60s`), `v0 = 11 m/s` moves only `0.18 m < 2*r`!
        // Solution: tiny radius `0.16` and pre-advance along trajectory by `t = 0.08 s`? At `t = 0.08 s`,
        // separation between 30° and 45° is `11 * 0.08 * 0.26 = 0.23 m < 0.32 m`! At `r = 0.12`, `2*r = 0.24 m`,
        // at `t = 0.12 s` separation is `0.34 m > 0.24 m`, AND they trace the EXACT analytical trajectories
        // from `(-6.5, 0.25)`! Let's check when 30° and 60° land: 30° lands at `t = 1.1 s`, 60° lands at
        // `t = 1.9 s` (0.8 s later, if 30° rolled away!). Even cleaner: small radius `0.18` starting at `t=0.14s`
        // along exact analytical curve from `(-6.5, 0.20)`!
        let t_off = 0.15;
        let rad = deg.to_radians();
        let vx = v0 * rad.cos();
        let vy0 = v0 * rad.sin();
        ball.shape = Shape::Circle { radius: 0.18 };
        ball.pos = Vec2::new(
            -6.5 + vx * t_off,
            0.20 + vy0 * t_off - 0.5 * 10.0 * t_off * t_off,
        );
        ball.vel = Vec2::new(vx, vy0 - 10.0 * t_off);
        ball.color = col;
        s.bodies.push(ball);
    }

    s
}

fn archimedes_buoyancy() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::ArchimedesBuoyancy.title().into();
    s.settings.gravity = 10.0;
    add_ground(&mut s, 0.0, 20.0);

    // Tank walls.
    for x in [-4.7, 4.7] {
        let wid = s.alloc_id();
        let mut w = Body::new(
            wid,
            "Tank Wall",
            Shape::Box {
                width: 0.4,
                height: 4.4,
            },
            Vec2::new(x, 2.2),
        );
        w.is_static = true;
        w.color = [100, 116, 139];
        s.bodies.push(w);
    }

    // Water region: width 9.0, height 3.8 (surface at y = 3.8), density = 2.5 kg/m^2.
    let fid = s.alloc_id();
    let mut water = FluidZone::new(fid, "Water (ρ=2.5)", Vec2::new(0.0, 1.9), 9.0, 3.8);
    water.density = 2.5;
    water.drag = 2.2;
    s.fluids.push(water);

    // Left: wooden block (1.2x1.0 m, area=1.2 m^2, mass=1.5 kg < 2.5*1.2=3.0 kg -> floats 50% submerged!).
    let wood_id = s.alloc_id();
    let mut wood = Body::new(
        wood_id,
        "Wood (1.5 kg)",
        Shape::Box {
            width: 1.2,
            height: 1.0,
        },
        Vec2::new(-2.0, 4.4),
    );
    wood.apply_material(MaterialPreset::Wood);
    wood.mass = 1.5;
    s.bodies.push(wood);

    // Overhead support for spring scale (dynamometer).
    let bar_id = s.alloc_id();
    let mut bar = Body::new(
        bar_id,
        "Scale Mount",
        Shape::Box {
            width: 3.0,
            height: 0.35,
        },
        Vec2::new(2.0, 6.8),
    );
    bar.is_static = true;
    s.bodies.push(bar);

    // Right: heavy steel block (1.0x1.0 m, mass=4.5 kg -> G=45 N, submerged FA=25 N -> spring reads 20 N!).
    let iron_id = s.alloc_id();
    let mut iron = Body::new(
        iron_id,
        "Steel (4.5 kg)",
        Shape::Box {
            width: 1.0,
            height: 1.0,
        },
        Vec2::new(2.0, 3.2),
    );
    iron.apply_material(MaterialPreset::Steel);
    iron.mass = 4.5;
    iron.lock_rotation = true;
    s.bodies.push(iron);

    let sid = s.alloc_id();
    s.springs.push(Spring {
        id: sid,
        label: "Dynamometer".into(),
        a: Anchor::World(Vec2::new(2.0, 6.62)),
        b: Anchor::Body {
            body_id: iron_id,
            local: Vec2::new(0.0, 0.5),
        },
        k: 35.0,
        rest_length: 2.35,
        damping: 1.5,
        tension_only: false,
        color: [245, 158, 11],
    });

    s
}

fn motorized_cart() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::MotorizedCart.title().into();
    add_ground(&mut s, 0.0, 26.0);

    // 18-degree ramp rising to the right.
    let angle = 18.0_f64.to_radians();
    let base = 10.0;
    let height = base * angle.tan();
    let rid = s.alloc_id();
    let mut ramp = Body::new(
        rid,
        "Hill 18°",
        Shape::Ramp {
            base,
            height,
            flip: true,
        },
        Vec2::new(3.5, height / 3.0),
    );
    ramp.mu_s = 0.90;
    ramp.mu_k = 0.80;
    s.bodies.push(ramp);

    // Cart chassis + two motorized rubber wheels starting on flat ground to the left of the ramp!
    let chassis_pos = Vec2::new(-5.0, 0.95);
    let cid = s.alloc_id();
    let mut chassis = Body::new(
        cid,
        "Chassis",
        Shape::Box {
            width: 2.2,
            height: 0.55,
        },
        chassis_pos,
    );
    chassis.mass = 3.0;
    chassis.collidable = false;
    chassis.color = [56, 152, 208];
    s.bodies.push(chassis);

    for (lbl, dx) in [("Rear Wheel", -0.75), ("Front Wheel", 0.75)] {
        let wid = s.alloc_id();
        let wpos = Vec2::new(chassis_pos.x + dx, 0.45);
        let mut wheel = Body::new(
            wid,
            lbl,
            Shape::Wheel {
                radius: 0.45,
                grip: 1.40,
            },
            wpos,
        );
        wheel.restitution = 0.1;
        wheel.mass = 0.8;
        s.bodies.push(wheel);

        let pid = s.alloc_id();
        let mut pin = PinJoint::new(
            pid,
            lbl,
            Anchor::Body {
                body_id: cid,
                local: Vec2::new(dx, -0.50),
            },
            Anchor::Body {
                body_id: wid,
                local: Vec2::ZERO,
            },
        );
        pin.motor_enabled = true;
        // Negative omega = clockwise wheel spin -> drives +X right!
        pin.motor_speed = -9.0;
        pin.max_motor_torque = 35.0;
        s.pins.push(pin);
    }

    s
}

fn billiard_collision() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::BilliardCollision.title().into();
    s.settings.gravity = 0.0;

    // Boundary cushion frame.
    for (lbl, pos, w, h) in [
        ("Top Cushion", Vec2::new(0.0, 4.2), 13.0, 0.4),
        ("Bottom Cushion", Vec2::new(0.0, -1.2), 13.0, 0.4),
        ("Left Cushion", Vec2::new(-6.3, 1.5), 0.4, 5.8),
        ("Right Cushion", Vec2::new(6.3, 1.5), 0.4, 5.8),
    ] {
        let id = s.alloc_id();
        let mut wall = Body::new(id, lbl, Shape::Box { width: w, height: h }, pos);
        wall.is_static = true;
        wall.restitution = 0.95;
        wall.mu_s = 0.0;
        wall.mu_k = 0.0;
        s.bodies.push(wall);
    }

    // Cue ball moving right, hitting target ball off-center (classic 90-degree scattering!).
    let cue_id = s.alloc_id();
    let mut cue = Body::new(
        cue_id,
        "Cue",
        Shape::Circle { radius: 0.42 },
        Vec2::new(-3.8, 1.25),
    );
    cue.mass = 1.0;
    cue.vel = Vec2::new(6.5, 0.0);
    cue.restitution = 1.0;
    cue.mu_s = 0.0;
    cue.mu_k = 0.0;
    cue.color = [241, 245, 249];
    s.bodies.push(cue);

    for (i, (pos, col)) in [
        (Vec2::new(0.0, 1.65), [234, 112, 52]),
        (Vec2::new(0.85, 2.12), [56, 152, 208]),
        (Vec2::new(0.85, 1.18), [34, 197, 94]),
    ]
    .into_iter()
    .enumerate()
    {
        let bid = s.alloc_id();
        let mut ball = Body::new(bid, format!("B{}", i + 1), Shape::Circle { radius: 0.42 }, pos);
        ball.mass = 1.0;
        ball.restitution = 1.0;
        ball.mu_s = 0.0;
        ball.mu_k = 0.0;
        ball.color = col;
        s.bodies.push(ball);
    }

    s
}

fn custom_polygons() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::CustomPolygons.title().into();
    add_ground(&mut s, 0.0, 22.0);

    // Concave fixed (static) parabolic/trapezoidal U-bowl resting on the floor!
    let bowl_raw = vec![
        Vec2::new(-5.0, 2.8),
        Vec2::new(-4.3, 2.8),
        Vec2::new(-2.8, 0.55),
        Vec2::new(2.8, 0.55),
        Vec2::new(4.3, 2.8),
        Vec2::new(5.0, 2.8),
        Vec2::new(3.2, 0.0),
        Vec2::new(-3.2, 0.0),
    ];
    if let Some((verts, centroid, _)) = normalize_polygon_ccw_and_centroid(&bowl_raw) {
        let bid = s.alloc_id();
        let mut bowl = Body::new(bid, "Static Bowl", Shape::Polygon { vertices: verts }, centroid);
        bowl.is_static = true;
        bowl.mu_s = 0.25;
        bowl.mu_k = 0.20;
        bowl.color = [100, 116, 139];
        s.bodies.push(bowl);
    }

    // Dynamic convex hexagon.
    let hex_id = s.alloc_id();
    let mut hex = Body::new(
        hex_id,
        "Hexagon",
        Shape::Polygon {
            vertices: regular_polygon_vertices(6, 0.72, 0.2),
        },
        Vec2::new(-2.4, 4.2),
    );
    hex.mass = 2.0;
    hex.color = [56, 152, 208];
    s.bodies.push(hex);

    // Dynamic convex pentagon.
    let pent_id = s.alloc_id();
    let mut pent = Body::new(
        pent_id,
        "Pentagon",
        Shape::Polygon {
            vertices: regular_polygon_vertices(5, 0.65, -0.3),
        },
        Vec2::new(0.0, 4.8),
    );
    pent.mass = 1.8;
    pent.color = [34, 197, 94];
    s.bodies.push(pent);

    // Dynamic concave 5-pointed star.
    let star_id = s.alloc_id();
    let mut star = Body::new(
        star_id,
        "Star",
        Shape::Polygon {
            vertices: star_polygon_vertices(5, 0.85, 0.38, 0.1),
        },
        Vec2::new(2.3, 4.3),
    );
    star.mass = 1.6;
    star.color = [245, 158, 11];
    s.bodies.push(star);

    // Dynamic concave L-bracket.
    let l_id = s.alloc_id();
    let mut l_bar = Body::new(
        l_id,
        "L-Bracket",
        Shape::Polygon {
            vertices: l_shape_polygon_vertices(1.5, 1.4, 0.45),
        },
        Vec2::new(-0.2, 6.4),
    );
    l_bar.mass = 2.2;
    l_bar.color = [168, 85, 247];
    s.bodies.push(l_bar);

    s
}

fn cogwheel_gear_train() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::CogwheelGearTrain.title().into();
    add_ground(&mut s, 0.0, 22.0);

    // Same module (2*R/N = 0.20 m) across all three cogwheels for clean meshing.
    let depth = default_cogwheel_tooth_depth(1.0, 10);
    let y = 3.8;

    let g1_pos = Vec2::new(-3.0, y);
    let g1_id = s.alloc_id();
    let mut g1 = Body::new(
        g1_id,
        "G1",
        Shape::Cogwheel {
            radius: 1.0,
            teeth: 10,
            tooth_depth: depth,
        },
        g1_pos,
    );
    g1.mass = 2.0;
    g1.color = [217, 155, 56];
    let g1_angle = g1.angle;
    s.bodies.push(g1);

    let m1_id = s.alloc_id();
    let mut m1 = PinJoint::new(
        m1_id,
        "Motor G1",
        Anchor::Body {
            body_id: g1_id,
            local: Vec2::ZERO,
        },
        Anchor::World(g1_pos),
    );
    m1.motor_enabled = true;
    m1.motor_speed = 2.6;
    m1.max_motor_torque = 120.0;
    s.pins.push(m1);

    let g2_pos = Vec2::new(0.0, y);
    let g2_id = s.alloc_id();
    let mut g2 = Body::new(
        g2_id,
        "G2",
        Shape::Cogwheel {
            radius: 2.0,
            teeth: 20,
            tooth_depth: depth,
        },
        g2_pos,
    );
    g2.angle = cogwheel_mesh_angle(g1_pos, g1_angle, 10, g2_pos, 20);
    g2.mass = 6.0;
    g2.color = [56, 152, 208];
    let g2_angle = g2.angle;
    s.bodies.push(g2);

    let h2_id = s.alloc_id();
    s.pins.push(PinJoint::new(
        h2_id,
        "Axle G2",
        Anchor::Body {
            body_id: g2_id,
            local: Vec2::ZERO,
        },
        Anchor::World(g2_pos),
    ));

    let g3_pos = Vec2::new(3.0, y);
    let g3_id = s.alloc_id();
    let mut g3 = Body::new(
        g3_id,
        "G3",
        Shape::Cogwheel {
            radius: 1.0,
            teeth: 10,
            tooth_depth: depth,
        },
        g3_pos,
    );
    g3.angle = cogwheel_mesh_angle(g2_pos, g2_angle, 20, g3_pos, 10);
    g3.mass = 2.0;
    g3.color = [52, 211, 153];
    s.bodies.push(g3);

    let h3_id = s.alloc_id();
    s.pins.push(PinJoint::new(
        h3_id,
        "Axle G3",
        Anchor::Body {
            body_id: g3_id,
            local: Vec2::ZERO,
        },
        Anchor::World(g3_pos),
    ));

    s
}

fn electric_circuit_lab() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::ElectricCircuitLab.title().into();
    add_ground(&mut s, 0.0, 26.0);

    let schematic = CircuitSchematic::from_template(CircuitTemplate::DualPowerBox);
    let in_id = schematic
        .workspace_input_ports()
        .first()
        .map(|p| p.0)
        .unwrap_or(0);
    let outs = schematic.workspace_output_ports();
    let out_mtr = outs[0].0;
    let out_aux = outs[1].0;

    // Spinning flywheel gear feeding Dynamo input + Motor-driven wheel.
    let gen_pos = Vec2::new(-5.8, 3.6);
    let gen_id = s.alloc_id();
    let depth = default_cogwheel_tooth_depth(0.95, 10);
    let mut gen_gear = Body::new(
        gen_id,
        "Flywheel",
        Shape::Cogwheel {
            radius: 0.95,
            teeth: 10,
            tooth_depth: depth,
        },
        gen_pos,
    );
    gen_gear.mass = 4.0;
    gen_gear.omega = 6.0;
    s.bodies.push(gen_gear);

    let gpin_id = s.alloc_id();
    s.pins.push(PinJoint::new(
        gpin_id,
        "Dynamo Axle",
        Anchor::Body {
            body_id: gen_id,
            local: Vec2::ZERO,
        },
        Anchor::World(gen_pos),
    ));

    // External Dynamo mounted on the spinning flywheel cogwheel, pushing power into Circuit Box IN.
    let dyn_id = s.alloc_id();
    let mut dynamo = ElectricDevice::new(dyn_id, "Flywheel Dynamo", ElectricDeviceKind::Dynamo, gen_pos);
    dynamo.target_pin_id = Some(gpin_id);
    s.electric_devices.push(dynamo);

    // Imported Circuit Module box in the center-left with IN & OUT ports.
    let cm_id = s.alloc_id();
    let mut cm = CircuitModule {
        id: cm_id,
        label: "Solar + Gen Box".to_string(),
        pos: Vec2::new(-1.8, 3.6),
        schematic,
        in_links: Vec::new(),
        mounted_body: None,
    };
    if in_id > 0 {
        cm.in_links.push(CircuitInLink {
            port_comp_id: in_id,
            source: Some(CircuitInSource::Dynamo(dyn_id)),
        });
    }
    s.circuits.push(cm);

    // Motorized wheel driven by OUT1 ("Mtr").
    let w_pos = Vec2::new(2.3, 4.4);
    let wid = s.alloc_id();
    let mut wheel = Body::new(
        wid,
        "Fan Wheel",
        Shape::Wheel {
            radius: 0.95,
            grip: 1.0,
        },
        w_pos,
    );
    wheel.mass = 2.0;
    s.bodies.push(wheel);
    let wpin_id = s.alloc_id();
    s.pins.push(PinJoint::new(
        wpin_id,
        "Drive Axle",
        Anchor::Body {
            body_id: wid,
            local: Vec2::ZERO,
        },
        Anchor::World(w_pos),
    ));

    let mtr_id = s.alloc_id();
    let mut motor = ElectricDevice::new(mtr_id, "Drive Motor", ElectricDeviceKind::Motor, w_pos);
    motor.target_pin_id = Some(wpin_id);
    motor.source_circuit_id = Some(cm_id);
    motor.source_port_id = Some(out_mtr);
    motor.kv = 0.65;
    s.electric_devices.push(motor);

    // Electric Light + Pump powered in parallel from OUT2 ("Aux") lifting a buoyant ball!
    let lamp_id = s.alloc_id();
    let mut lamp = ElectricDevice::new(
        lamp_id,
        "Work Lamp",
        ElectricDeviceKind::Light,
        Vec2::new(2.3, 2.1),
    );
    lamp.source_circuit_id = Some(cm_id);
    lamp.source_port_id = Some(out_aux);
    s.electric_devices.push(lamp);

    let tank_id = s.alloc_id();
    s.fluids.push(FluidZone::new(
        tank_id,
        "Tank",
        Vec2::new(5.6, 1.8),
        3.0,
        3.6,
    ));

    let pump_id = s.alloc_id();
    let mut pump = ElectricDevice::new(
        pump_id,
        "Water Pump",
        ElectricDeviceKind::Pump,
        Vec2::new(5.6, 0.5),
    );
    pump.angle = std::f64::consts::FRAC_PI_2;
    pump.source_circuit_id = Some(cm_id);
    pump.source_port_id = Some(out_aux);
    s.electric_devices.push(pump);

    let ball_id = s.alloc_id();
    let mut ball = Body::new(
        ball_id,
        "Float",
        Shape::Circle { radius: 0.45 },
        Vec2::new(5.6, 1.5),
    );
    ball.mass = 1.1;
    ball.color = [234, 112, 52];
    s.bodies.push(ball);

    s
}

fn belt_drive_circuit() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::BeltDriveCircuit.title().into();
    add_ground(&mut s, 0.0, 22.0);

    // 1. Motorized 12-tooth driver cogwheel on the left.
    let drv_pos = Vec2::new(-3.0, 2.5);
    let drv_id = s.alloc_id();
    let mut drv = Body::new(
        drv_id,
        "Driver Cog",
        Shape::Cogwheel {
            radius: 0.78,
            teeth: 12,
            tooth_depth: default_cogwheel_tooth_depth(0.78, 12),
        },
        drv_pos,
    );
    drv.mass = 2.6;
    drv.color = [56, 152, 208];
    s.bodies.push(drv);
    let drv_pin_id = s.alloc_id();
    let mut drv_pin = PinJoint::new(
        drv_pin_id,
        "Drive Motor",
        Anchor::Body {
            body_id: drv_id,
            local: Vec2::ZERO,
        },
        Anchor::World(drv_pos),
    );
    drv_pin.motor_enabled = true;
    drv_pin.motor_speed = 5.5;
    drv_pin.max_motor_torque = 95.0;
    s.pins.push(drv_pin);

    // 2. Top static idler pulley wheel.
    let pul_pos = Vec2::new(0.0, 4.4);
    let pul_id = s.alloc_id();
    s.bodies.push(Body::new(
        pul_id,
        "Idler Pulley",
        Shape::Pulley { radius: 0.42 },
        pul_pos,
    ));

    // 3. High-speed crossed driven wheel on the right (smaller belt connector -> step-up + reverse).
    let whl_pos = Vec2::new(3.0, 2.5);
    let whl_id = s.alloc_id();
    let mut whl = Body::new(
        whl_id,
        "Fast Wheel",
        Shape::Wheel {
            radius: 0.56,
            grip: 1.0,
        },
        whl_pos,
    );
    whl.mass = 1.4;
    s.bodies.push(whl);
    let whl_pin_id = s.alloc_id();
    s.pins.push(PinJoint::new(
        whl_pin_id,
        "Wheel Axle",
        Anchor::Body {
            body_id: whl_id,
            local: Vec2::ZERO,
        },
        Anchor::World(whl_pos),
    ));

    // 4. Bottom output cogwheel driving an external Dynamo -> Circuit Box -> Lamp.
    let gen_pos = Vec2::new(0.0, 1.3);
    let gen_id = s.alloc_id();
    let mut gen_cog = Body::new(
        gen_id,
        "Dynamo Cog",
        Shape::Cogwheel {
            radius: 0.72,
            teeth: 12,
            tooth_depth: default_cogwheel_tooth_depth(0.72, 12),
        },
        gen_pos,
    );
    gen_cog.mass = 2.0;
    gen_cog.color = [16, 185, 129];
    s.bodies.push(gen_cog);
    let gen_pin_id = s.alloc_id();
    s.pins.push(PinJoint::new(
        gen_pin_id,
        "Dynamo Axle",
        Anchor::Body {
            body_id: gen_id,
            local: Vec2::ZERO,
        },
        Anchor::World(gen_pos),
    ));

    // Mount 4 belt connectors and close a 4-connector belt circuit.
    let c1 = s.alloc_id();
    let mut bc1 = BeltConnector::new_on_body(c1, "BC1", s.body(drv_id).unwrap(), Vec2::ZERO);
    bc1.radius = 0.58;
    let c2 = s.alloc_id();
    let bc2 = BeltConnector::new_on_body(c2, "BC2", s.body(pul_id).unwrap(), Vec2::ZERO);
    let c3 = s.alloc_id();
    let mut bc3 = BeltConnector::new_on_body(c3, "BC3", s.body(whl_id).unwrap(), Vec2::ZERO);
    bc3.radius = 0.30;
    let c4 = s.alloc_id();
    let mut bc4 = BeltConnector::new_on_body(c4, "BC4", s.body(gen_id).unwrap(), Vec2::ZERO);
    bc4.radius = 0.52;
    s.belt_connectors.extend([bc1, bc2, bc3, bc4]);

    let belt_id = s.alloc_id();
    let mut belt = Belt::new(
        belt_id,
        "Drive Belt",
        vec![
            BeltNode { connector_id: c1, side: 1.0 },
            BeltNode { connector_id: c4, side: 1.0 },
            BeltNode { connector_id: c3, side: -1.0 },
            BeltNode { connector_id: c2, side: 1.0 },
        ],
    );
    belt.rest_length = compute_belt_geometry(&s, &belt)
        .map(|g| g.length)
        .unwrap_or(0.0);
    s.belts.push(belt);

    // Wire external Dynamo on Dynamo Cog -> DynamoLab Circuit Box -> Lamp.
    let dyn_id = s.alloc_id();
    let mut dynamo = ElectricDevice::new(dyn_id, "Belt Dynamo", ElectricDeviceKind::Dynamo, gen_pos);
    dynamo.target_pin_id = Some(gen_pin_id);
    s.electric_devices.push(dynamo);

    let schematic = CircuitSchematic::from_template(CircuitTemplate::DynamoLab);
    let in_port = schematic.workspace_input_ports()[0].0;
    let out_port = schematic.workspace_output_ports()[0].0;
    let cm_id = s.alloc_id();
    let mut cm = CircuitModule {
        id: cm_id,
        label: "Dynamo Circuit".into(),
        pos: Vec2::new(5.4, 3.8),
        schematic,
        in_links: Vec::new(),
        mounted_body: None,
    };
    cm.set_link(in_port, Some(CircuitInSource::Dynamo(dyn_id)));
    s.circuits.push(cm);

    let lamp_id = s.alloc_id();
    let mut lamp = ElectricDevice::new(
        lamp_id,
        "Belt Lamp",
        ElectricDeviceKind::Light,
        Vec2::new(7.6, 3.8),
    );
    lamp.source_circuit_id = Some(cm_id);
    lamp.source_port_id = Some(out_port);
    s.electric_devices.push(lamp);

    s
}

fn motorized_elevator() -> Scene {
    let mut s = Scene::default();
    s.name = PresetId::MotorizedElevator.title().into();
    add_ground(&mut s, 0.0, 22.0);

    // Left: Motorized traction sheave elevator with counterweight.
    let p1_pos = Vec2::new(-3.5, 7.2);
    let p1_rad = 0.65;
    let p1_id = s.alloc_id();
    s.bodies
        .push(Body::new(p1_id, "Traction Pulley", Shape::Pulley { radius: p1_rad }, p1_pos));
    let p1_pin_id = s.ensure_pulley_rotatable(p1_id).unwrap();
    if let Some(pin) = s.pins.iter_mut().find(|p| p.id == p1_pin_id) {
        pin.label = "Lift Motor".into();
        pin.motor_enabled = true;
        pin.motor_speed = -1.3;
        pin.max_motor_torque = 120.0;
    }

    let car_id = s.alloc_id();
    let mut car = Body::new(
        car_id,
        "Elevator Car",
        Shape::Box {
            width: 1.0,
            height: 1.0,
        },
        Vec2::new(p1_pos.x - p1_rad, 1.1),
    );
    car.mass = 4.0;
    car.color = [56, 152, 208];
    s.bodies.push(car);

    let cw_id = s.alloc_id();
    let mut cw = Body::new(
        cw_id,
        "Counterweight",
        Shape::Box {
            width: 0.5,
            height: 0.9,
        },
        Vec2::new(p1_pos.x + p1_rad, 5.7),
    );
    cw.mass = 2.5;
    cw.color = [100, 116, 139];
    s.bodies.push(cw);

    let c1_id = s.alloc_id();
    let mut c1 = Cable {
        id: c1_id,
        label: "Traction Cable".into(),
        a: Anchor::Body {
            body_id: car_id,
            local: Vec2::new(0.0, 0.5),
        },
        b: Anchor::Body {
            body_id: cw_id,
            local: Vec2::new(0.0, 0.45),
        },
        pulleys: vec![PulleyWaypoint {
            body_id: p1_id,
            side: -1.0,
            wrapped: true,
        }],
        length: 0.0,
        color: [71, 85, 105],
    };
    c1.length = compute_cable_geometry(&s, &c1).unwrap().length;
    s.cables.push(c1);

    // Right: Belt-driven winch pulley hoisting a single-rope cargo lift.
    let cog_pos = Vec2::new(1.5, 7.2);
    let cog_id = s.alloc_id();
    let mut cog = Body::new(
        cog_id,
        "Drive Cog",
        Shape::Cogwheel {
            radius: 0.65,
            teeth: 12,
            tooth_depth: default_cogwheel_tooth_depth(0.65, 12),
        },
        cog_pos,
    );
    cog.mass = 3.0;
    cog.color = [217, 155, 56];
    s.bodies.push(cog);
    let cog_pin_id = s.alloc_id();
    let mut cog_pin = PinJoint::new(
        cog_pin_id,
        "Belt Motor",
        Anchor::Body {
            body_id: cog_id,
            local: Vec2::ZERO,
        },
        Anchor::World(cog_pos),
    );
    cog_pin.motor_enabled = true;
    cog_pin.motor_speed = 1.8;
    cog_pin.max_motor_torque = 120.0;
    s.pins.push(cog_pin);

    let p2_pos = Vec2::new(4.5, 7.2);
    let p2_rad = 0.45;
    let p2_id = s.alloc_id();
    s.bodies
        .push(Body::new(p2_id, "Winch Pulley", Shape::Pulley { radius: p2_rad }, p2_pos));
    s.ensure_pulley_rotatable(p2_id).unwrap();

    let bc1_id = s.alloc_id();
    let mut bc1 = BeltConnector::new_on_body(bc1_id, "BC1", s.body(cog_id).unwrap(), Vec2::ZERO);
    bc1.radius = p2_rad;
    let bc2_id = s.alloc_id();
    let mut bc2 = BeltConnector::new_on_body(bc2_id, "BC2", s.body(p2_id).unwrap(), Vec2::ZERO);
    bc2.radius = p2_rad;
    s.belt_connectors.extend([bc1, bc2]);

    let belt_id = s.alloc_id();
    let mut belt = Belt::new(
        belt_id,
        "Hoist Belt",
        vec![
            BeltNode { connector_id: bc1_id, side: 1.0 },
            BeltNode { connector_id: bc2_id, side: 1.0 },
        ],
    );
    belt.rest_length = compute_belt_geometry(&s, &belt)
        .map(|g| g.length)
        .unwrap_or(0.0);
    s.belts.push(belt);

    let cargo_id = s.alloc_id();
    let mut cargo = Body::new(
        cargo_id,
        "Cargo Lift",
        Shape::Box {
            width: 1.1,
            height: 0.9,
        },
        Vec2::new(p2_pos.x, 1.1),
    );
    cargo.mass = 3.0;
    cargo.color = [16, 185, 129];
    s.bodies.push(cargo);

    let c2_id = s.alloc_id();
    let mut c2 = Cable {
        id: c2_id,
        label: "Winch Rope".into(),
        a: Anchor::Body {
            body_id: p2_id,
            local: Vec2::ZERO,
        },
        b: Anchor::Body {
            body_id: cargo_id,
            local: Vec2::new(0.0, 0.45),
        },
        pulleys: Vec::new(),
        length: 0.0,
        color: [71, 85, 105],
    };
    c2.length = compute_cable_geometry(&s, &c2).unwrap().length;
    s.cables.push(c2);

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
            assert_eq!(PresetId::from_slug(preset.slug()), Some(preset));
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
                    b.pos.length() < 80.0 && b.vel.length() < 45.0,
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
