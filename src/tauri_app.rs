use crate::app::AppLaunchOptions;
use crate::canvas::{hit_test, Camera, Selection, ViewOptions};
use crate::circuit::{
    solve_schematic, CircuitCompKind, CircuitEvalTelemetry, CircuitSchematic, CircuitTemplate,
};
use crate::export::{export_scene_svg_with_options, export_telemetry_csv};
use crate::math::Vec2;
use crate::model::{
    cogwheel_mesh_angle, default_cogwheel_tooth_depth, l_shape_polygon_vertices,
    normalize_polygon_ccw_and_centroid, preset_filename, regular_polygon_vertices,
    star_polygon_vertices, wheel_friction_from_grip, Anchor, AppliedForce, Belt, BeltConnector,
    BeltNode, Body, Cable, CircuitInSource, CircuitModule, ElectricDevice, ElectricDeviceKind,
    FluidZone, PinJoint, PulleyWaypoint, Rod, Scene, Shape, SimTelemetry, Spring,
};
use crate::physics::{
    body_weight_decomposition, compute_belt_geometry, compute_cable_geometry,
    compute_projectile_preview, compute_static_telemetry, default_belt_wrap_side, step_scene,
};
use crate::presets::{build_preset, PresetId};
use crate::theme::StudioTheme;
use crate::updater::{spawn_check, spawn_install, UpdateEvent, CURRENT_VERSION};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::{mpsc, Arc, Mutex};
use tauri::{AppHandle, Manager};

const MAX_UNDO: usize = 64;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SelectionDto {
    pub kind: String,
    pub id: u64,
}

impl From<Selection> for SelectionDto {
    fn from(s: Selection) -> Self {
        let (kind, id) = match s {
            Selection::Body(id) => ("Body", id),
            Selection::Spring(id) => ("Spring", id),
            Selection::Cable(id) => ("Cable", id),
            Selection::BeltConnector(id) => ("BeltConnector", id),
            Selection::Belt(id) => ("Belt", id),
            Selection::Rod(id) => ("Rod", id),
            Selection::Pin(id) => ("Pin", id),
            Selection::Force(id) => ("Force", id),
            Selection::Fluid(id) => ("Fluid", id),
            Selection::Circuit(id) => ("Circuit", id),
            Selection::ElectricDevice(id) => ("ElectricDevice", id),
        };
        Self {
            kind: kind.to_string(),
            id,
        }
    }
}

impl TryFrom<&SelectionDto> for Selection {
    type Error = ();
    fn try_from(d: &SelectionDto) -> Result<Self, ()> {
        Ok(match d.kind.as_str() {
            "Body" => Selection::Body(d.id),
            "Spring" => Selection::Spring(d.id),
            "Cable" => Selection::Cable(d.id),
            "BeltConnector" => Selection::BeltConnector(d.id),
            "Belt" => Selection::Belt(d.id),
            "Rod" => Selection::Rod(d.id),
            "Pin" => Selection::Pin(d.id),
            "Force" => Selection::Force(d.id),
            "Fluid" => Selection::Fluid(d.id),
            "Circuit" => Selection::Circuit(d.id),
            "ElectricDevice" => Selection::ElectricDevice(d.id),
            _ => return Err(()),
        })
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct PresetDto {
    pub slug: &'static str,
    pub title: &'static str,
    pub summary: &'static str,
}

#[derive(Debug, Clone, Serialize)]
pub struct WeightDecompDto {
    pub total: [f64; 2],
    pub normal: [f64; 2],
    pub tangential: [f64; 2],
    pub alpha_deg: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct BodyTelemDto {
    pub gravity: [f64; 2],
    pub normal: [f64; 2],
    pub friction: [f64; 2],
    pub tension: [f64; 2],
    pub elastic: [f64; 2],
    pub applied: [f64; 2],
    pub buoyancy: [f64; 2],
    pub reaction: [f64; 2],
    pub net: [f64; 2],
    pub accel: [f64; 2],
    pub ek: f64,
    pub ep: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct BodyDto {
    pub id: u64,
    pub label: String,
    pub shape_kind: &'static str,
    pub shape_params: serde_json::Value,
    pub pos: [f64; 2],
    pub angle: f64,
    pub vel: [f64; 2],
    pub omega: f64,
    pub mass: f64,
    pub area: f64,
    pub density: f64,
    pub inertia: f64,
    pub is_static: bool,
    pub lock_rotation: bool,
    pub mu_s: f64,
    pub mu_k: f64,
    pub restitution: f64,
    pub color: [u8; 3],
    pub pulley_spin: f64,
    pub local_poly: Option<Vec<[f64; 2]>>,
    pub polygon_world: Option<Vec<[f64; 2]>>,
    pub telem: BodyTelemDto,
    pub weight_decomp: Option<WeightDecompDto>,
    pub projectile_arc: Vec<[f64; 2]>,
    pub trail: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Serialize)]
pub struct BodyDeltaDto {
    pub id: u64,
    pub pos: [f64; 2],
    pub angle: f64,
    pub pulley_spin: f64,
    pub vel: [f64; 2],
    pub telem: BodyTelemDto,
    pub weight_decomp: Option<WeightDecompDto>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FrameDeltaDto {
    pub sim_time: f64,
    pub energy: EnergyDto,
    pub bodies: Vec<BodyDeltaDto>,
    pub springs: Vec<(u64, [f64; 2], [f64; 2])>,
    pub cables: Vec<(u64, Vec<[f64; 2]>, bool)>,
    pub belts: Vec<(u64, Vec<[f64; 2]>)>,
    pub rods: Vec<(u64, [f64; 2], [f64; 2])>,
    pub belt_connectors: Vec<(u64, [f64; 2])>,
    pub pins: Vec<(u64, [f64; 2])>,
    pub forces: Vec<(u64, [f64; 2], [f64; 2])>,
    pub circuits: Vec<CircuitModuleDto>,
    pub electric_devices: Vec<(u64, [f64; 2], f64)>,
    pub graph_body_id: Option<u64>,
    pub graph_sample: Option<BodySampleDto>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FluidDto {
    pub id: u64,
    pub label: String,
    pub pos: [f64; 2],
    pub width: f64,
    pub height: f64,
    pub density: f64,
    pub drag: f64,
    pub color: [u8; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct SpringDto {
    pub id: u64,
    pub label: String,
    pub a_world: [f64; 2],
    pub b_world: [f64; 2],
    pub k: f64,
    pub rest_length: f64,
    pub damping: f64,
    pub color: [u8; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct CableDto {
    pub id: u64,
    pub label: String,
    pub path_points: Vec<[f64; 2]>,
    pub length: f64,
    pub tension: f64,
    pub is_taut: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct BeltConnectorDto {
    pub id: u64,
    pub label: String,
    pub pos: [f64; 2],
    pub radius: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct BeltDto {
    pub id: u64,
    pub label: String,
    pub path_points: Vec<[f64; 2]>,
    pub current_length: f64,
    pub color: [u8; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct RodDto {
    pub id: u64,
    pub label: String,
    pub a_world: [f64; 2],
    pub b_world: [f64; 2],
    pub length: f64,
    pub color: [u8; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct PinDto {
    pub id: u64,
    pub label: String,
    pub world_pos: [f64; 2],
    pub motor_enabled: bool,
    pub motor_speed: f64,
    pub max_motor_torque: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct ForceDto {
    pub id: u64,
    pub label: String,
    pub body_id: u64,
    pub start_world: [f64; 2],
    pub vec_world: [f64; 2],
    pub magnitude: f64,
    pub angle_deg: f64,
    pub frequency_hz: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct CircuitPortDto {
    pub id: u64,
    pub name: String,
    pub pos: [f64; 2],
    pub linked_src: bool,
    pub voltage: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct CircuitLinkDto {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub active: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct CircuitModuleDto {
    pub id: u64,
    pub label: String,
    pub center: [f64; 2],
    pub size: [f64; 2],
    pub total_power_w: f64,
    pub input_ports: Vec<CircuitPortDto>,
    pub output_ports: Vec<CircuitPortDto>,
    pub links: Vec<CircuitLinkDto>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ElectricDeviceDto {
    pub id: u64,
    pub label: String,
    pub kind: &'static str,
    pub world_pos: [f64; 2],
    pub power: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct EnergyDto {
    pub ek: f64,
    pub ep_grav: f64,
    pub ep_elastic: f64,
    pub total: f64,
    pub w_nc: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct SettingsDto {
    pub gravity: f64,
    pub air_drag: f64,
    pub substeps: u32,
    pub default_density: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct StudioSnapshotDto {
    pub version: &'static str,
    pub scene_name: String,
    pub preset_slug: Option<String>,
    pub sim_time: f64,
    pub playing: bool,
    pub sim_speed: f64,
    pub theme: &'static str,
    pub can_undo: bool,
    pub can_redo: bool,
    pub settings: SettingsDto,
    pub energy: EnergyDto,
    pub selection: Option<SelectionDto>,
    pub bodies: Vec<BodyDto>,
    pub fluids: Vec<FluidDto>,
    pub springs: Vec<SpringDto>,
    pub cables: Vec<CableDto>,
    pub belt_connectors: Vec<BeltConnectorDto>,
    pub belts: Vec<BeltDto>,
    pub rods: Vec<RodDto>,
    pub pins: Vec<PinDto>,
    pub forces: Vec<ForceDto>,
    pub circuits: Vec<CircuitModuleDto>,
    pub electric_devices: Vec<ElectricDeviceDto>,
}

#[derive(Debug, Clone, Serialize)]
pub struct InitDto {
    pub snap: StudioSnapshotDto,
    pub presets: Vec<PresetDto>,
    pub theme: &'static str,
    pub version: &'static str,
}

#[derive(Debug, Clone, Serialize)]
pub struct EnergySampleDto {
    pub t: f64,
    pub ek: f64,
    pub ep: f64,
    pub ee: f64,
    pub etot: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct BodySampleDto {
    pub t: f64,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub speed: f64,
    pub accel: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct TelemetryHistoryDto {
    pub energies: Vec<EnergySampleDto>,
    pub bodies: HashMap<String, Vec<BodySampleDto>>,
}

#[derive(Debug, Clone, Serialize)]
pub struct CircuitCompDto {
    pub id: u64,
    pub label: String,
    pub kind_tag: &'static str,
    pub gx: i32,
    pub gy: i32,
    pub rot: u8,
    pub pins: Vec<[i32; 2]>,
    pub switch_closed: bool,
    pub voltage: f64,
    pub current: f64,
    pub power: f64,
    pub editable_label: Option<&'static str>,
    pub editable_value: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct CircuitWireDto {
    pub id: u64,
    pub ax: i32,
    pub ay: i32,
    pub bx: i32,
    pub by: i32,
    pub current: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct CircuitLabSnapshotDto {
    pub name: String,
    pub live_running: bool,
    pub total_power_w: f64,
    pub templates: Vec<(&'static str, &'static str)>,
    pub components: Vec<CircuitCompDto>,
    pub wires: Vec<CircuitWireDto>,
}

struct StudioSession {
    scene: Scene,
    initial_scene: Scene,
    preset_slug: Option<String>,
    telemetry: SimTelemetry,
    undo_stack: Vec<Scene>,
    redo_stack: Vec<Scene>,
    playing: bool,
    sim_speed: f64,
    theme: StudioTheme,
    selection: Option<Selection>,
    energy_history: VecDeque<EnergySampleDto>,
    schematic: CircuitSchematic,
    linked_module_id: Option<u64>,
    clab_live: bool,
    clab_telemetry: CircuitEvalTelemetry,
}

impl StudioSession {
    fn new(opts: AppLaunchOptions) -> Self {
        let preset = PresetId::InclinedPlanePulley;
        let has_custom = opts.initial_scene.is_some();
        let scene = opts.initial_scene.unwrap_or_else(|| build_preset(preset));
        let initial_scene = scene.clone();
        let mut telemetry = SimTelemetry::default();
        compute_static_telemetry(&scene, &mut telemetry);

        let mut schematic = CircuitSchematic::from_template(CircuitTemplate::MotorDrive);
        let clab_telemetry =
            solve_schematic(&mut schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);

        let mut s = Self {
            scene,
            initial_scene,
            preset_slug: (!has_custom).then(|| preset.slug().to_string()),
            telemetry,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            playing: opts.auto_play,
            sim_speed: 1.0,
            theme: opts.theme,
            selection: None,
            energy_history: VecDeque::with_capacity(600),
            schematic,
            linked_module_id: None,
            clab_live: true,
            clab_telemetry,
        };
        s.telemetry.record_history(&s.scene);
        s.record_energy();
        s
    }

    fn push_undo(&mut self) {
        if self.undo_stack.len() >= MAX_UNDO {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(self.scene.clone());
        self.redo_stack.clear();
    }

    fn commit_edit(&mut self) {
        self.initial_scene = self.scene.clone();
        compute_static_telemetry(&self.scene, &mut self.telemetry);
    }

    fn record_energy(&mut self) {
        if self.energy_history.len() >= 600 {
            self.energy_history.pop_front();
        }
        self.energy_history.push_back(EnergySampleDto {
            t: self.telemetry.sim_time,
            ek: self.telemetry.total_ek,
            ep: self.telemetry.total_ep_grav,
            ee: self.telemetry.total_ep_elastic,
            etot: self.telemetry.total_energy(),
        });
    }

    fn snapshot(&self) -> StudioSnapshotDto {
        let g = self.scene.settings.gravity;
        let drag = self.scene.settings.air_drag;
        let ground_y = self
            .scene
            .bodies
            .iter()
            .filter(|b| b.is_static && b.label.eq_ignore_ascii_case("Ground"))
            .map(|b| b.world_aabb().1.y)
            .fold(f64::NEG_INFINITY, f64::max);
        let gy = if ground_y.is_finite() { ground_y } else { -2.0 };

        let bodies = self
            .scene
            .bodies
            .iter()
            .map(|b| {
                let (shape_kind, shape_params) = match &b.shape {
                    Shape::Box { width, height } => (
                        "Box",
                        serde_json::json!({ "width": width, "height": height }),
                    ),
                    Shape::Circle { radius } => ("Circle", serde_json::json!({ "radius": radius })),
                    Shape::Ramp { base, height, flip } => (
                        "Ramp",
                        serde_json::json!({ "base": base, "height": height, "flip": flip }),
                    ),
                    Shape::Pulley { radius } => ("Pulley", serde_json::json!({ "radius": radius })),
                    Shape::Polygon { .. } => ("Polygon", serde_json::json!({})),
                    Shape::Cogwheel { radius, teeth, .. } => (
                        "Cogwheel",
                        serde_json::json!({ "radius": radius, "teeth": teeth }),
                    ),
                    Shape::Wheel { radius, grip } => (
                        "Wheel",
                        serde_json::json!({ "radius": radius, "grip": grip }),
                    ),
                };
                let local_poly = b
                    .shape
                    .local_polygon()
                    .map(|vs| vs.into_iter().map(|v| [v.x, v.y]).collect());
                let polygon_world = b
                    .world_polygon()
                    .map(|vs| vs.into_iter().map(|v| [v.x, v.y]).collect());
                let (telem, weight_decomp) = body_telem_and_wd(&self.scene, b, &self.telemetry);
                let projectile_arc = if !b.is_static && b.vel.length() > 0.25 {
                    let (pts, _, _) = compute_projectile_preview(b.pos, b.vel, g, drag, gy);
                    pts.into_iter().map(|p| [p.x, p.y]).collect()
                } else {
                    Vec::new()
                };
                let trail = self
                    .telemetry
                    .trails
                    .get(&b.id)
                    .map(|dq| dq.iter().map(|p| [p.x, p.y]).collect())
                    .unwrap_or_default();

                BodyDto {
                    id: b.id,
                    label: b.label.clone(),
                    shape_kind,
                    shape_params,
                    pos: [b.pos.x, b.pos.y],
                    angle: b.angle,
                    vel: [b.vel.x, b.vel.y],
                    omega: b.omega,
                    mass: b.mass,
                    area: b.area(),
                    density: b.density(),
                    inertia: b.inertia(),
                    is_static: b.is_static,
                    lock_rotation: b.lock_rotation,
                    mu_s: b.mu_s,
                    mu_k: b.mu_k,
                    restitution: b.restitution,
                    color: b.color,
                    pulley_spin: b.pulley_spin,
                    local_poly,
                    polygon_world,
                    telem,
                    weight_decomp,
                    projectile_arc,
                    trail,
                }
            })
            .collect();

        let fluids = self
            .scene
            .fluids
            .iter()
            .map(|f| FluidDto {
                id: f.id,
                label: f.label.clone(),
                pos: [f.pos.x, f.pos.y],
                width: f.width,
                height: f.height,
                density: f.density,
                drag: f.drag,
                color: f.color,
            })
            .collect();

        let springs = self
            .scene
            .springs
            .iter()
            .filter_map(|s| {
                let pa = self.scene.anchor_world(s.a)?;
                let pb = self.scene.anchor_world(s.b)?;
                Some(SpringDto {
                    id: s.id,
                    label: s.label.clone(),
                    a_world: [pa.x, pa.y],
                    b_world: [pb.x, pb.y],
                    k: s.k,
                    rest_length: s.rest_length,
                    damping: s.damping,
                    color: s.color,
                })
            })
            .collect();

        let cables = self
            .scene
            .cables
            .iter()
            .filter_map(|c| {
                let ct = self.telemetry.cables.get(&c.id);
                let pts: Vec<[f64; 2]> = if let Some(t) = ct {
                    t.path_points.iter().map(|p| [p.x, p.y]).collect()
                } else {
                    compute_cable_geometry(&self.scene, c)?
                        .path_points
                        .into_iter()
                        .map(|p| [p.x, p.y])
                        .collect()
                };
                Some(CableDto {
                    id: c.id,
                    label: c.label.clone(),
                    path_points: pts,
                    length: c.length,
                    tension: ct.map(|t| t.tension).unwrap_or(0.0),
                    is_taut: ct.map(|t| t.is_taut).unwrap_or(true),
                })
            })
            .collect();

        let belt_connectors = self
            .scene
            .belt_connectors
            .iter()
            .map(|bc| {
                let wp = bc.world_pos(&self.scene);
                BeltConnectorDto {
                    id: bc.id,
                    label: bc.label.clone(),
                    pos: [wp.x, wp.y],
                    radius: bc.radius,
                }
            })
            .collect();

        let belts = self
            .scene
            .belts
            .iter()
            .filter_map(|b| {
                let geom = compute_belt_geometry(&self.scene, b)?;
                Some(BeltDto {
                    id: b.id,
                    label: b.label.clone(),
                    path_points: geom.path_points.into_iter().map(|p| [p.x, p.y]).collect(),
                    current_length: geom.length,
                    color: b.color,
                })
            })
            .collect();

        let rods = self
            .scene
            .rods
            .iter()
            .filter_map(|r| {
                let pa = self.scene.anchor_world(r.a)?;
                let pb = self.scene.anchor_world(r.b)?;
                Some(RodDto {
                    id: r.id,
                    label: r.label.clone(),
                    a_world: [pa.x, pa.y],
                    b_world: [pb.x, pb.y],
                    length: r.length,
                    color: r.color,
                })
            })
            .collect();

        let pins = self
            .scene
            .pins
            .iter()
            .filter_map(|p| {
                let wp = self
                    .scene
                    .anchor_world(p.a)
                    .or_else(|| self.scene.anchor_world(p.b))?;
                Some(PinDto {
                    id: p.id,
                    label: p.label.clone(),
                    world_pos: [wp.x, wp.y],
                    motor_enabled: p.motor_enabled,
                    motor_speed: p.motor_speed,
                    max_motor_torque: p.max_motor_torque,
                })
            })
            .collect();

        let forces = self
            .scene
            .forces
            .iter()
            .filter_map(|f| {
                let b = self.scene.body(f.body_id)?;
                let st = b.local_to_world(f.local_point);
                let fv = f.world_vector_at(b, self.telemetry.sim_time);
                Some(ForceDto {
                    id: f.id,
                    label: f.label.clone(),
                    body_id: f.body_id,
                    start_world: [st.x, st.y],
                    vec_world: [fv.x, fv.y],
                    magnitude: f.magnitude,
                    angle_deg: f.angle_deg,
                    frequency_hz: f.frequency_hz,
                })
            })
            .collect();

        let circuits = build_circuit_modules(&self.scene, &self.telemetry);

        let electric_devices = self
            .scene
            .electric_devices
            .iter()
            .map(|d| {
                let wp = d.world_pos(&self.scene);
                let kind = match d.kind {
                    ElectricDeviceKind::Motor => "Motor",
                    ElectricDeviceKind::Light => "Light",
                    ElectricDeviceKind::Pump => "Pump",
                    ElectricDeviceKind::Electromagnet => "Electromagnet",
                    ElectricDeviceKind::Dynamo => "Dynamo",
                };
                ElectricDeviceDto {
                    id: d.id,
                    label: d.label.clone(),
                    kind,
                    world_pos: [wp.x, wp.y],
                    power: self
                        .telemetry
                        .electric_devices
                        .get(&d.id)
                        .map(|t| t.power)
                        .unwrap_or(0.0),
                }
            })
            .collect();

        let e_tot = self.telemetry.total_energy();
        let e0 = self.telemetry.initial_total_energy.unwrap_or(e_tot);
        StudioSnapshotDto {
            version: CURRENT_VERSION,
            scene_name: self.scene.name.clone(),
            preset_slug: self.preset_slug.clone(),
            sim_time: self.telemetry.sim_time,
            playing: self.playing,
            sim_speed: self.sim_speed,
            theme: self.theme.slug(),
            can_undo: !self.undo_stack.is_empty(),
            can_redo: !self.redo_stack.is_empty(),
            settings: SettingsDto {
                gravity: self.scene.settings.gravity,
                air_drag: self.scene.settings.air_drag,
                substeps: self.scene.settings.substeps,
                default_density: self.scene.settings.default_density,
            },
            energy: EnergyDto {
                ek: self.telemetry.total_ek,
                ep_grav: self.telemetry.total_ep_grav,
                ep_elastic: self.telemetry.total_ep_elastic,
                total: e_tot,
                w_nc: e_tot - e0,
            },
            selection: self.selection.map(SelectionDto::from),
            bodies,
            fluids,
            springs,
            cables,
            belt_connectors,
            belts,
            rods,
            pins,
            forces,
            circuits,
            electric_devices,
        }
    }

    fn frame_delta(&self) -> FrameDeltaDto {
        let e_tot = self.telemetry.total_energy();
        let e0 = self.telemetry.initial_total_energy.unwrap_or(e_tot);
        let bodies = self
            .scene
            .bodies
            .iter()
            .filter(|b| !b.is_static || matches!(b.shape, Shape::Pulley { .. }))
            .map(|b| {
                let (telem, weight_decomp) = body_telem_and_wd(&self.scene, b, &self.telemetry);
                BodyDeltaDto {
                    id: b.id,
                    pos: [b.pos.x, b.pos.y],
                    angle: b.angle,
                    pulley_spin: b.pulley_spin,
                    vel: [b.vel.x, b.vel.y],
                    telem,
                    weight_decomp,
                }
            })
            .collect();

        let springs = self
            .scene
            .springs
            .iter()
            .filter_map(|s| {
                let pa = self.scene.anchor_world(s.a)?;
                let pb = self.scene.anchor_world(s.b)?;
                Some((s.id, [pa.x, pa.y], [pb.x, pb.y]))
            })
            .collect();

        let cables = self
            .scene
            .cables
            .iter()
            .filter_map(|c| {
                let ct = self.telemetry.cables.get(&c.id);
                let pts: Vec<[f64; 2]> = if let Some(t) = ct {
                    t.path_points.iter().map(|p| [p.x, p.y]).collect()
                } else {
                    compute_cable_geometry(&self.scene, c)?
                        .path_points
                        .into_iter()
                        .map(|p| [p.x, p.y])
                        .collect()
                };
                Some((c.id, pts, ct.map(|t| t.is_taut).unwrap_or(true)))
            })
            .collect();

        let belts = self
            .scene
            .belts
            .iter()
            .filter_map(|b| {
                let geom = compute_belt_geometry(&self.scene, b)?;
                Some((b.id, geom.path_points.into_iter().map(|p| [p.x, p.y]).collect()))
            })
            .collect();

        let rods = self
            .scene
            .rods
            .iter()
            .filter_map(|r| {
                let pa = self.scene.anchor_world(r.a)?;
                let pb = self.scene.anchor_world(r.b)?;
                Some((r.id, [pa.x, pa.y], [pb.x, pb.y]))
            })
            .collect();

        let belt_connectors = self
            .scene
            .belt_connectors
            .iter()
            .map(|bc| {
                let wp = bc.world_pos(&self.scene);
                (bc.id, [wp.x, wp.y])
            })
            .collect();

        let pins = self
            .scene
            .pins
            .iter()
            .filter_map(|p| {
                let wp = self
                    .scene
                    .anchor_world(p.a)
                    .or_else(|| self.scene.anchor_world(p.b))?;
                Some((p.id, [wp.x, wp.y]))
            })
            .collect();

        let forces = self
            .scene
            .forces
            .iter()
            .filter_map(|f| {
                let b = self.scene.body(f.body_id)?;
                let st = b.local_to_world(f.local_point);
                let fv = f.world_vector_at(b, self.telemetry.sim_time);
                Some((f.id, [st.x, st.y], [fv.x, fv.y]))
            })
            .collect();

        let electric_devices = self
            .scene
            .electric_devices
            .iter()
            .map(|d| {
                let wp = d.world_pos(&self.scene);
                let pw = self
                    .telemetry
                    .electric_devices
                    .get(&d.id)
                    .map(|t| t.power)
                    .unwrap_or(0.0);
                (d.id, [wp.x, wp.y], pw)
            })
            .collect();

        let graph_body_id = match self.selection {
            Some(Selection::Body(id)) => Some(id),
            _ => self.scene.bodies.iter().find(|b| !b.is_static).map(|b| b.id),
        };
        let graph_sample = graph_body_id.and_then(|bid| {
            self.telemetry
                .body_history
                .get(&bid)
                .and_then(|h| h.back())
                .map(|hs| BodySampleDto {
                    t: hs.t,
                    x: hs.x,
                    y: hs.y,
                    vx: hs.vx,
                    speed: hs.speed,
                    accel: hs.accel,
                })
        });

        FrameDeltaDto {
            sim_time: self.telemetry.sim_time,
            energy: EnergyDto {
                ek: self.telemetry.total_ek,
                ep_grav: self.telemetry.total_ep_grav,
                ep_elastic: self.telemetry.total_ep_elastic,
                total: e_tot,
                w_nc: e_tot - e0,
            },
            bodies,
            springs,
            cables,
            belts,
            rods,
            belt_connectors,
            pins,
            forces,
            circuits: build_circuit_modules(&self.scene, &self.telemetry),
            electric_devices,
            graph_body_id,
            graph_sample,
        }
    }

    fn circuit_snapshot(&self) -> CircuitLabSnapshotDto {
        let components = self
            .schematic
            .components
            .iter()
            .map(|c| {
                let (v, i, p) = self
                    .clab_telemetry
                    .comp_readings
                    .get(&c.id)
                    .copied()
                    .unwrap_or((0.0, 0.0, 0.0));
                let (kind_tag, editable_label, editable_value, switch_closed) = match &c.kind {
                    CircuitCompKind::Battery { voltage, .. } => ("Battery", Some("Voltage (V)"), *voltage, false),
                    CircuitCompKind::SolarPanel { irradiance, .. } => ("Solar", Some("Sun Level"), *irradiance, false),
                    CircuitCompKind::Dynamo { manual_omega, .. } => ("Dynamo", Some("Speed (rad/s)"), *manual_omega, false),
                    CircuitCompKind::Resistor { resistance } => ("Resistor", Some("Resistance (Ω)"), *resistance, false),
                    CircuitCompKind::Potentiometer { position, .. } => ("Pot", Some("Wiper (0..1)"), *position, false),
                    CircuitCompKind::Capacitor { capacitance, .. } => ("Capacitor", Some("Capacitance (F)"), *capacitance, false),
                    CircuitCompKind::Diode { v_forward } => ("Diode", Some("Vf (V)"), *v_forward, false),
                    CircuitCompKind::Switch { closed } => ("Switch", None, if *closed { 1.0 } else { 0.0 }, *closed),
                    CircuitCompKind::Lamp { resistance } => ("Lamp", Some("R_lamp (Ω)"), *resistance, false),
                    CircuitCompKind::PortInput { k_scale, .. } => ("PortIn", Some("Gain"), *k_scale, false),
                    CircuitCompKind::PortOutput { test_load_ohms, .. } => ("PortOut", Some("Load (Ω)"), *test_load_ohms, false),
                    CircuitCompKind::Ground => ("Ground", None, 0.0, false),
                };
                CircuitCompDto {
                    id: c.id,
                    label: c.label.clone(),
                    kind_tag,
                    gx: c.gx,
                    gy: c.gy,
                    rot: c.rot,
                    pins: c.pins(),
                    switch_closed,
                    voltage: v,
                    current: i,
                    power: p,
                    editable_label,
                    editable_value,
                }
            })
            .collect();

        let wires = self
            .schematic
            .wires
            .iter()
            .map(|w| CircuitWireDto {
                id: w.id,
                ax: w.ax,
                ay: w.ay,
                bx: w.bx,
                by: w.by,
                current: self
                    .clab_telemetry
                    .wire_currents
                    .get(&w.id)
                    .copied()
                    .unwrap_or(0.0),
            })
            .collect();

        let templates = CircuitTemplate::ALL
            .iter()
            .map(|(t, name)| (template_slug(*t), *name))
            .collect();

        CircuitLabSnapshotDto {
            name: self.schematic.name.clone(),
            live_running: self.clab_live,
            total_power_w: self.clab_telemetry.total_power_w,
            templates,
            components,
            wires,
        }
    }
}

fn template_slug(t: CircuitTemplate) -> &'static str {
    match t {
        CircuitTemplate::MotorDrive => "motor-drive",
        CircuitTemplate::SolarCharger => "solar-charger",
        CircuitTemplate::DynamoLab => "dynamo-lab",
        CircuitTemplate::DualPowerBox => "dual-power",
        CircuitTemplate::Blank => "blank",
    }
}

fn template_from_slug(s: &str) -> CircuitTemplate {
    match s {
        "solar-charger" => CircuitTemplate::SolarCharger,
        "dynamo-lab" => CircuitTemplate::DynamoLab,
        "dual-power" => CircuitTemplate::DualPowerBox,
        "blank" => CircuitTemplate::Blank,
        _ => CircuitTemplate::MotorDrive,
    }
}

fn anchor_at(scene: &Scene, p: Vec2) -> Anchor {
    if let Some(b) = scene.bodies.iter().rev().find(|b| b.contains_world_point(p)) {
        Anchor::Body {
            body_id: b.id,
            local: b.world_to_local(p),
        }
    } else {
        Anchor::World(p)
    }
}

struct ManagedState(Arc<Mutex<StudioSession>>);

fn with_session<R>(
    state: &tauri::State<'_, ManagedState>,
    f: impl FnOnce(&mut StudioSession) -> R,
) -> Result<R, String> {
    let mut guard = state.0.lock().map_err(|e| format!("State lock error: {e}"))?;
    Ok(f(&mut guard))
}

#[tauri::command]
fn init_studio_cmd(state: tauri::State<'_, ManagedState>) -> Result<InitDto, String> {
    with_session(&state, |s| InitDto {
        snap: s.snapshot(),
        presets: PresetId::ALL
            .iter()
            .map(|p| PresetDto {
                slug: p.slug(),
                title: p.title(),
                summary: p.summary(),
            })
            .collect(),
        theme: s.theme.slug(),
        version: CURRENT_VERSION,
    })
}

#[tauri::command]
fn step_simulation_cmd(steps: u32, state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        let dt = (1.0 / 60.0) * s.sim_speed.clamp(0.1, 3.0);
        for _ in 0..steps.clamp(1, 10) {
            step_scene(&mut s.scene, &mut s.telemetry, dt);
        }
        s.record_energy();
        s.snapshot()
    })
}

#[tauri::command]
fn step_frame_cmd(steps: u32, state: tauri::State<'_, ManagedState>) -> Result<FrameDeltaDto, String> {
    with_session(&state, |s| {
        let dt = (1.0 / 60.0) * s.sim_speed.clamp(0.1, 3.0);
        for _ in 0..steps.clamp(1, 10) {
            step_scene(&mut s.scene, &mut s.telemetry, dt);
        }
        s.record_energy();
        s.frame_delta()
    })
}

#[tauri::command]
fn load_preset_cmd(slug: String, state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    let pid = PresetId::from_slug(&slug).ok_or_else(|| format!("Unknown preset '{slug}'"))?;
    with_session(&state, |s| {
        s.scene = build_preset(pid);
        s.initial_scene = s.scene.clone();
        s.preset_slug = Some(pid.slug().to_string());
        s.telemetry.clear_histories();
        s.energy_history.clear();
        compute_static_telemetry(&s.scene, &mut s.telemetry);
        s.telemetry.record_history(&s.scene);
        s.record_energy();
        s.selection = None;
        s.undo_stack.clear();
        s.redo_stack.clear();
        s.snapshot()
    })
}

#[tauri::command]
fn set_playing_cmd(playing: bool, state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.playing = playing;
        s.snapshot()
    })
}

#[tauri::command]
fn reset_scene_cmd(state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.playing = false;
        s.scene = s.initial_scene.clone();
        s.telemetry.clear_histories();
        s.energy_history.clear();
        compute_static_telemetry(&s.scene, &mut s.telemetry);
        s.telemetry.record_history(&s.scene);
        s.record_energy();
        s.snapshot()
    })
}

#[tauri::command]
fn clear_scene_cmd(state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.push_undo();
        s.playing = false;
        s.scene = build_preset(PresetId::BlankCanvas);
        s.preset_slug = Some(PresetId::BlankCanvas.slug().to_string());
        s.telemetry.clear_histories();
        s.energy_history.clear();
        s.commit_edit();
        s.selection = None;
        s.snapshot()
    })
}

#[tauri::command]
fn undo_cmd(state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(prev) = s.undo_stack.pop() {
            s.redo_stack.push(s.scene.clone());
            s.scene = prev;
            s.commit_edit();
        }
        s.snapshot()
    })
}

#[tauri::command]
fn redo_cmd(state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(next) = s.redo_stack.pop() {
            s.undo_stack.push(s.scene.clone());
            s.scene = next;
            s.commit_edit();
        }
        s.snapshot()
    })
}

#[tauri::command]
fn set_theme_cmd(theme: String, state: tauri::State<'_, ManagedState>) -> Result<(), String> {
    if let Some(t) = StudioTheme::from_slug(&theme) {
        with_session(&state, |s| {
            s.theme = t;
        })?;
    }
    Ok(())
}

#[tauri::command]
fn set_sim_settings_cmd(
    gravity: Option<f64>,
    air_drag: Option<f64>,
    substeps: Option<u32>,
    default_density: Option<f64>,
    sim_speed: Option<f64>,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(g) = gravity {
            if g.is_finite() {
                s.scene.settings.gravity = g.clamp(0.0, 100.0);
            }
        }
        if let Some(d) = air_drag {
            if d.is_finite() {
                s.scene.settings.air_drag = d.clamp(0.0, 20.0);
            }
        }
        if let Some(sub) = substeps {
            s.scene.settings.substeps = sub.clamp(1, 256);
        }
        if let Some(rho) = default_density {
            if rho.is_finite() && rho > 0.01 {
                s.scene.settings.default_density = rho.clamp(0.05, 500.0);
            }
        }
        if let Some(sp) = sim_speed {
            if sp.is_finite() {
                s.sim_speed = sp.clamp(0.1, 3.0);
            }
        }
        compute_static_telemetry(&s.scene, &mut s.telemetry);
        s.snapshot()
    })
}

#[tauri::command]
fn hit_test_cmd(
    wx: f64,
    wy: f64,
    ppm: f64,
    decompose_gravity: bool,
    state: tauri::State<'_, ManagedState>,
) -> Result<Option<SelectionDto>, String> {
    with_session(&state, |s| {
        let cam = Camera {
            center: Vec2::new(wx, wy),
            ppm: ppm.clamp(8.0, 300.0),
        };
        let opts = ViewOptions {
            theme: s.theme,
            decompose_gravity,
            ..ViewOptions::default()
        };
        hit_test(&s.scene, &s.telemetry, Vec2::new(wx, wy), &cam, &opts).map(SelectionDto::from)
    })
}

#[tauri::command]
fn select_item_cmd(
    selection: Option<SelectionDto>,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.selection = selection.as_ref().and_then(|d| Selection::try_from(d).ok());
        s.snapshot()
    })
}

#[tauri::command]
fn move_body_cmd(
    id: u64,
    x: f64,
    y: f64,
    commit_undo: bool,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        if commit_undo {
            s.push_undo();
        }
        if let Some(b) = s.scene.body_mut(id) {
            b.pos = Vec2::new(x, y);
            b.vel = Vec2::ZERO;
        }
        s.commit_edit();
        s.snapshot()
    })
}

#[tauri::command]
fn move_fluid_cmd(
    id: u64,
    x: f64,
    y: f64,
    commit_undo: bool,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        if commit_undo {
            s.push_undo();
        }
        if let Some(f) = s.scene.fluids.iter_mut().find(|f| f.id == id) {
            f.pos = Vec2::new(x, y);
        }
        s.commit_edit();
        s.snapshot()
    })
}

fn build_circuit_modules(scene: &Scene, telemetry: &SimTelemetry) -> Vec<CircuitModuleDto> {
    scene
        .circuits
        .iter()
        .map(|cm| {
            let center = cm.world_center(scene);
            let (w, h) = cm.box_size();
            let c_tel = telemetry.circuits.get(&cm.id);
            let ins = cm.input_ports();
            let ic = ins.len();
            let mut links = Vec::new();
            let input_ports = ins
                .iter()
                .enumerate()
                .map(|(i, (pid, name, _))| {
                    let wp = cm.pin_world_pos(scene, false, i, ic);
                    let src = cm.link_for(*pid);
                    if let Some(s) = src {
                        let from = match s {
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
                                .and_then(|p| scene.anchor_world(p.a)),
                            CircuitInSource::LightLevel => None,
                        };
                        if let Some(fp) = from {
                            links.push(CircuitLinkDto {
                                from: [fp.x, fp.y],
                                to: [wp.x, wp.y],
                                active: true,
                            });
                        }
                    }
                    CircuitPortDto {
                        id: *pid,
                        name: name.clone(),
                        pos: [wp.x, wp.y],
                        linked_src: src.is_some(),
                        voltage: 0.0,
                    }
                })
                .collect();

            let outs = cm.output_ports();
            let oc = outs.len();
            let output_ports: Vec<CircuitPortDto> = outs
                .iter()
                .enumerate()
                .map(|(i, (pid, name))| {
                    let wp = cm.pin_world_pos(scene, true, i, oc);
                    let v = c_tel
                        .and_then(|t| t.outputs.iter().find(|o| o.comp_id == *pid))
                        .map(|o| o.voltage)
                        .unwrap_or(0.0);
                    for d in scene
                        .electric_devices
                        .iter()
                        .filter(|d| d.source_circuit_id == Some(cm.id) && d.source_port_id == Some(*pid))
                    {
                        let dp = d.world_pos(scene);
                        links.push(CircuitLinkDto {
                            from: [wp.x, wp.y],
                            to: [dp.x, dp.y],
                            active: v.abs() > 0.3,
                        });
                    }
                    CircuitPortDto {
                        id: *pid,
                        name: name.clone(),
                        pos: [wp.x, wp.y],
                        linked_src: true,
                        voltage: v,
                    }
                })
                .collect();

            CircuitModuleDto {
                id: cm.id,
                label: cm.label.clone(),
                center: [center.x, center.y],
                size: [w, h],
                total_power_w: c_tel.map(|t| t.total_power_w).unwrap_or(0.0),
                input_ports,
                output_ports,
                links,
            }
        })
        .collect()
}

fn body_telem_and_wd(
    scene: &Scene,
    body: &Body,
    telemetry: &SimTelemetry,
) -> (BodyTelemDto, Option<WeightDecompDto>) {
    let bt = telemetry.bodies.get(&body.id).cloned().unwrap_or_default();
    let wd = body_weight_decomposition(scene, body, telemetry).map(|w| WeightDecompDto {
        total: [w.total.x, w.total.y],
        normal: [w.normal.x, w.normal.y],
        tangential: [w.tangential.x, w.tangential.y],
        alpha_deg: w.alpha_rad.to_degrees(),
    });
    let dto = BodyTelemDto {
        gravity: [bt.gravity.x, bt.gravity.y],
        normal: [bt.normal.x, bt.normal.y],
        friction: [bt.friction.x, bt.friction.y],
        tension: [bt.tension.x, bt.tension.y],
        elastic: [bt.elastic.x, bt.elastic.y],
        applied: [bt.applied.x, bt.applied.y],
        buoyancy: [bt.buoyancy.x, bt.buoyancy.y],
        reaction: [bt.reaction.x, bt.reaction.y],
        net: [bt.net.x, bt.net.y],
        accel: [bt.accel.x, bt.accel.y],
        ek: bt.kinetic_energy,
        ep: bt.potential_energy,
    };
    (dto, wd)
}

#[allow(clippy::too_many_arguments)]
#[tauri::command]
fn create_shape_cmd(
    kind: String,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    pts: Vec<[f64; 2]>,
    options: serde_json::Value,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.push_undo();
        let rho = s.scene.settings.default_density;
        let cx = 0.5 * (x0 + x1);
        let cy = 0.5 * (y0 + y1);
        let w = (x1 - x0).abs().max(0.35);
        let h = (y1 - y0).abs().max(0.35);
        let rad = options["radius"].as_f64().unwrap_or(0.5).clamp(0.15, 5.0);

        match kind.as_str() {
            "fluid" => {
                let id = s.scene.alloc_id();
                let mut fz = FluidZone::new(id, format!("Liquid {}", s.scene.fluids.len() + 1), Vec2::new(cx, cy), w.max(1.0), h.max(0.8));
                fz.density = 2.5;
                s.scene.fluids.push(fz);
                s.selection = Some(Selection::Fluid(id));
            }
            "pulley" => {
                let id = s.scene.alloc_id();
                let b = Body::new(id, format!("Pulley {}", s.scene.bodies.len() + 1), Shape::Pulley { radius: 0.38 }, Vec2::new(x0, y0));
                s.scene.bodies.push(b);
                s.selection = Some(Selection::Body(id));
            }
            "circle" => {
                let id = s.scene.alloc_id();
                let mut b = Body::new(id, format!("m{}", s.scene.bodies.len() + 1), Shape::Circle { radius: rad }, Vec2::new(x0, y0));
                b.set_density(rho);
                s.scene.bodies.push(b);
                s.selection = Some(Selection::Body(id));
            }
            "wheel" => {
                let grip = options["grip"].as_f64().unwrap_or(1.0).clamp(0.0, 2.5);
                let id = s.scene.alloc_id();
                let mut b = Body::new(id, format!("Wheel {}", s.scene.bodies.len() + 1), Shape::Wheel { radius: rad, grip }, Vec2::new(x0, y0));
                let (ms, mk) = wheel_friction_from_grip(grip);
                b.mu_s = ms;
                b.mu_k = mk;
                b.set_density(rho);
                let center = b.pos;
                s.scene.bodies.push(b);
                // Auto-pin onto overlapping dynamic body if present.
                if let Some(target_id) = s.scene.bodies.iter().rev().skip(1).find(|t| t.contains_world_point(center)).map(|t| t.id) {
                    let pid = s.scene.alloc_id();
                    let local_t = s.scene.body(target_id).unwrap().world_to_local(center);
                    s.scene.pins.push(PinJoint::new(pid, format!("Axle {}", s.scene.pins.len() + 1), Anchor::Body { body_id: id, local: Vec2::ZERO }, Anchor::Body { body_id: target_id, local: local_t }));
                }
                s.selection = Some(Selection::Body(id));
            }
            "cogwheel" => {
                let teeth = options["teeth"].as_u64().unwrap_or(12).clamp(4, 64) as u32;
                let depth = default_cogwheel_tooth_depth(rad, teeth);
                let id = s.scene.alloc_id();
                let mut b = Body::new(id, format!("Cog {}T", teeth), Shape::Cogwheel { radius: rad, teeth, tooth_depth: depth }, Vec2::new(x0, y0));
                if let Some(mate) = s.scene.bodies.iter().find(|o| matches!(o.shape, Shape::Cogwheel { .. }) && (o.pos - b.pos).length() < rad * 3.0) {
                    if let Shape::Cogwheel { radius: mr, teeth: mt, .. } = mate.shape {
                        let dir = (b.pos - mate.pos).normalized_or_zero();
                        b.pos = mate.pos + dir * (rad.max(0.15) + mr.max(0.15));
                        b.angle = cogwheel_mesh_angle(mate.pos, mate.angle, mt, b.pos, teeth);
                    }
                }
                b.set_density(rho);
                s.scene.bodies.push(b);
                s.selection = Some(Selection::Body(id));
            }
            "ramp" => {
                let flip = x1 >= x0;
                let id = s.scene.alloc_id();
                let b = Body::new(id, format!("Ramp {}", s.scene.bodies.len() + 1), Shape::Ramp { base: w.max(0.8), height: h.max(0.5), flip }, Vec2::new(cx, cy));
                s.scene.bodies.push(b);
                s.selection = Some(Selection::Body(id));
            }
            "wall" => {
                let id = s.scene.alloc_id();
                let mut b = Body::new(id, format!("Wall {}", s.scene.bodies.len() + 1), Shape::Box { width: w, height: h }, Vec2::new(cx, cy));
                b.is_static = true;
                b.color = [100, 116, 139];
                s.scene.bodies.push(b);
                s.selection = Some(Selection::Body(id));
            }
            "polygon" => {
                let raw: Vec<Vec2> = if pts.len() >= 3 {
                    pts.into_iter().map(|p| Vec2::new(p[0], p[1])).collect()
                } else {
                    let r = 0.5 * w.hypot(h).max(0.6);
                    let mode = options["poly_mode"].as_str().unwrap_or("5");
                    let local = match mode {
                        "6" => regular_polygon_vertices(6, r, 0.0),
                        "star" => star_polygon_vertices(5, r, r * 0.44, 0.0),
                        "lbracket" => l_shape_polygon_vertices(r * 1.8, r * 1.6, r * 0.5),
                        _ => regular_polygon_vertices(5, r, 0.0),
                    };
                    local.into_iter().map(|v| Vec2::new(cx, cy) + v).collect()
                };
                if let Some((verts, centroid, _area)) = normalize_polygon_ccw_and_centroid(&raw) {
                    let id = s.scene.alloc_id();
                    let mut b = Body::new(id, format!("Poly {}", s.scene.bodies.len() + 1), Shape::Polygon { vertices: verts }, centroid);
                    b.is_static = options["is_static"].as_bool().unwrap_or(false);
                    b.set_density(rho);
                    s.scene.bodies.push(b);
                    s.selection = Some(Selection::Body(id));
                }
            }
            _ => {
                let id = s.scene.alloc_id();
                let mut b = Body::new(id, format!("m{}", s.scene.bodies.len() + 1), Shape::Box { width: w, height: h }, Vec2::new(cx, cy));
                b.set_density(rho);
                s.scene.bodies.push(b);
                s.selection = Some(Selection::Body(id));
            }
        }
        s.commit_edit();
        s.snapshot()
    })
}

#[tauri::command]
fn create_link_cmd(
    kind: String,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    pts: Vec<[f64; 2]>,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.push_undo();
        let p0 = Vec2::new(x0, y0);
        let p1 = Vec2::new(x1, y1);
        match kind.as_str() {
            "Spring" => {
                let a = anchor_at(&s.scene, p0);
                let b = anchor_at(&s.scene, p1);
                let len = (p1 - p0).length().max(0.2);
                let id = s.scene.alloc_id();
                s.scene.springs.push(Spring {
                    id,
                    label: format!("Spring {}", s.scene.springs.len() + 1),
                    a,
                    b,
                    k: 35.0,
                    rest_length: len,
                    damping: 0.25,
                    tension_only: false,
                    color: [217, 70, 239],
                });
                s.selection = Some(Selection::Spring(id));
            }
            "Rod" => {
                let a = anchor_at(&s.scene, p0);
                let b = anchor_at(&s.scene, p1);
                let len = (p1 - p0).length().max(0.15);
                let id = s.scene.alloc_id();
                s.scene.rods.push(Rod {
                    id,
                    label: format!("Rod {}", s.scene.rods.len() + 1),
                    a,
                    b,
                    length: len,
                    color: [148, 163, 184],
                });
                s.selection = Some(Selection::Rod(id));
            }
            "Cable" => {
                if pts.len() >= 2 {
                    let a = anchor_at(&s.scene, Vec2::new(pts[0][0], pts[0][1]));
                    let b = anchor_at(&s.scene, Vec2::new(pts[pts.len() - 1][0], pts[pts.len() - 1][1]));
                    let mut pulleys = Vec::new();
                    for mid in &pts[1..pts.len() - 1] {
                        let mp = Vec2::new(mid[0], mid[1]);
                        if let Some(pb) = s.scene.bodies.iter().find(|body| matches!(body.shape, Shape::Pulley { .. }) && body.contains_world_point(mp)) {
                            pulleys.push(PulleyWaypoint { body_id: pb.id, side: 1.0, wrapped: false });
                        }
                    }
                    let id = s.scene.alloc_id();
                    let mut cab = Cable {
                        id,
                        label: format!("T{}", s.scene.cables.len() + 1),
                        a,
                        b,
                        pulleys,
                        length: 0.0,
                        color: [168, 85, 247],
                    };
                    cab.length = compute_cable_geometry(&s.scene, &cab).map(|g| g.length).unwrap_or((p1 - p0).length().max(0.2));
                    s.scene.cables.push(cab);
                    s.selection = Some(Selection::Cable(id));
                }
            }
            "Belt" => {
                if pts.len() >= 2 {
                    let mut conn_ids = Vec::new();
                    let mut centers = Vec::new();
                    for pt in &pts {
                        let wp = Vec2::new(pt[0], pt[1]);
                        let cid = if let Some(ex) = s.scene.belt_connectors.iter().find(|c| c.world_pos(&s.scene).distance(wp) <= c.radius + 0.25) {
                            ex.id
                        } else if let Some(bid) = s.scene.bodies.iter().rev().find(|b| b.contains_world_point(wp)).map(|b| b.id) {
                            let new_id = s.scene.alloc_id();
                            let b_ref = s.scene.body(bid).unwrap().clone();
                            let bc = BeltConnector::new_on_body(new_id, format!("B{}", s.scene.belt_connectors.len() + 1), &b_ref, Vec2::ZERO);
                            s.scene.belt_connectors.push(bc);
                            new_id
                        } else {
                            let new_id = s.scene.alloc_id();
                            s.scene.belt_connectors.push(BeltConnector::new_free(new_id, format!("B{}", s.scene.belt_connectors.len() + 1), wp, 0.32));
                            new_id
                        };
                        if !conn_ids.contains(&cid) {
                            conn_ids.push(cid);
                            centers.push(wp);
                        }
                    }
                    if conn_ids.len() >= 2 {
                        let side = default_belt_wrap_side(&centers);
                        let nodes = conn_ids.into_iter().map(|cid| BeltNode { connector_id: cid, side }).collect();
                        let id = s.scene.alloc_id();
                        let mut belt = Belt::new(id, format!("Belt {}", s.scene.belts.len() + 1), nodes);
                        belt.rest_length = compute_belt_geometry(&s.scene, &belt).map(|g| g.length).unwrap_or(0.0);
                        s.scene.belts.push(belt);
                        s.selection = Some(Selection::Belt(id));
                    }
                }
            }
            "Pin" => {
                let hits: Vec<&Body> = s.scene.bodies.iter().rev().filter(|b| b.contains_world_point(p0)).take(2).collect();
                if let Some(first) = hits.first() {
                    let a = Anchor::Body { body_id: first.id, local: first.world_to_local(p0) };
                    let b = if let Some(sec) = hits.get(1) {
                        Anchor::Body { body_id: sec.id, local: sec.world_to_local(p0) }
                    } else {
                        Anchor::World(p0)
                    };
                    let id = s.scene.alloc_id();
                    s.scene.pins.push(PinJoint::new(id, format!("Pin {}", s.scene.pins.len() + 1), a, b));
                    s.selection = Some(Selection::Pin(id));
                }
            }
            "Force" => {
                if let Some((bid, lp)) = s
                    .scene
                    .bodies
                    .iter()
                    .rev()
                    .find(|b| !b.is_static && b.contains_world_point(p0))
                    .map(|body| (body.id, body.world_to_local(p0)))
                {
                    let d = p1 - p0;
                    let mag = (d.length() * 10.0).clamp(1.0, 200.0);
                    let ang = d.y.atan2(d.x).to_degrees();
                    let id = s.scene.alloc_id();
                    s.scene.forces.push(AppliedForce {
                        id,
                        label: format!("F{}", s.scene.forces.len() + 1),
                        body_id: bid,
                        local_point: lp,
                        magnitude: mag,
                        angle_deg: ang,
                        local_frame: false,
                        enabled: true,
                        frequency_hz: 0.0,
                        phase_deg: 0.0,
                        color: [239, 68, 68],
                    });
                    s.selection = Some(Selection::Force(id));
                }
            }
            "Velocity" => {
                if let Some(body) = s.scene.bodies.iter_mut().rev().find(|b| !b.is_static && b.contains_world_point(p0)) {
                    let d = (p1 - body.pos) * 3.5;
                    body.vel = Vec2::new(d.x, d.y);
                    s.selection = Some(Selection::Body(body.id));
                }
            }
            _ => {}
        }
        s.commit_edit();
        s.snapshot()
    })
}

#[tauri::command]
fn create_electric_cmd(
    mode: String,
    wx: f64,
    wy: f64,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.push_undo();
        let kind = match mode.as_str() {
            "Light" => ElectricDeviceKind::Light,
            "Pump" => ElectricDeviceKind::Pump,
            "Electromagnet" => ElectricDeviceKind::Electromagnet,
            "Dynamo" => ElectricDeviceKind::Dynamo,
            _ => ElectricDeviceKind::Motor,
        };
        let p = Vec2::new(wx, wy);
        let id = s.scene.alloc_id();
        let mut dev = ElectricDevice::new(id, format!("{mode} {}", s.scene.electric_devices.len() + 1), kind, p);
        if let Some((cid, pid)) = s.scene.circuits.iter().find_map(|cm| cm.output_ports().first().map(|(o, _)| (cm.id, *o))) {
            dev.source_circuit_id = Some(cid);
            dev.source_port_id = Some(pid);
        }
        if kind == ElectricDeviceKind::Motor {
            if let Some(body_id) = s.scene.bodies.iter().rev().find(|b| b.contains_world_point(p)).map(|b| b.id) {
                if let Some(pin_id) = s.scene.ensure_pulley_rotatable(body_id).or_else(|| {
                    s.scene.pins.iter().find(|pin| matches!(pin.a, Anchor::Body { body_id: bid, .. } if bid == body_id)).map(|pin| pin.id)
                }) {
                    dev.target_pin_id = Some(pin_id);
                }
            }
        }
        s.scene.electric_devices.push(dev);
        s.selection = Some(Selection::ElectricDevice(id));
        s.commit_edit();
        s.snapshot()
    })
}

#[tauri::command]
fn update_selected_cmd(
    patch: serde_json::Value,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        let Some(sel) = s.selection else {
            return s.snapshot();
        };
        s.push_undo();
        match sel {
            Selection::Body(id) => {
                if let Some(b) = s.scene.body_mut(id) {
                    if let Some(lbl) = patch["label"].as_str() {
                        b.label = lbl.to_string();
                    }
                    if let Some(st) = patch["is_static"].as_bool() {
                        b.is_static = st;
                    }
                    if let Some(lr) = patch["lock_rotation"].as_bool() {
                        b.lock_rotation = lr;
                    }
                    if let Some(m) = patch["mass"].as_f64() {
                        if m.is_finite() && m > 0.01 {
                            b.mass = m.clamp(0.05, 5000.0);
                        }
                    }
                    if let Some(rho) = patch["density"].as_f64() {
                        if rho.is_finite() && rho > 0.01 {
                            b.set_density(rho);
                        }
                    }
                    if let Some(ang_deg) = patch["angle_deg"].as_f64() {
                        if ang_deg.is_finite() {
                            b.angle = ang_deg.to_radians();
                        }
                    }
                    if let Some(ms) = patch["mu_s"].as_f64() {
                        b.mu_s = ms.clamp(0.0, 4.0);
                    }
                    if let Some(mk) = patch["mu_k"].as_f64() {
                        b.mu_k = mk.clamp(0.0, 4.0);
                    }
                    if let Some(e) = patch["restitution"].as_f64() {
                        b.restitution = e.clamp(0.0, 1.0);
                    }
                    if let Some(teeth) = patch["teeth"].as_u64() {
                        if let Shape::Cogwheel { radius, teeth: t, tooth_depth } = &mut b.shape {
                            *t = teeth.clamp(4, 64) as u32;
                            *tooth_depth = default_cogwheel_tooth_depth(*radius, *t);
                        }
                    }
                    if let Some(grip) = patch["grip"].as_f64() {
                        if let Shape::Wheel { grip: gr, .. } = &mut b.shape {
                            *gr = grip.clamp(0.0, 2.5);
                            let (ms, mk) = wheel_friction_from_grip(*gr);
                            b.mu_s = ms;
                            b.mu_k = mk;
                        }
                    }
                }
            }
            Selection::Pin(id) => {
                if let Some(p) = s.scene.pins.iter_mut().find(|p| p.id == id) {
                    if let Some(en) = patch["motor_enabled"].as_bool() {
                        p.motor_enabled = en;
                    }
                    if let Some(sp) = patch["motor_speed"].as_f64() {
                        p.motor_speed = sp.clamp(-50.0, 50.0);
                    }
                    if let Some(trq) = patch["max_motor_torque"].as_f64() {
                        p.max_motor_torque = trq.clamp(0.0, 5000.0);
                    }
                }
            }
            Selection::Spring(id) => {
                if let Some(sp) = s.scene.springs.iter_mut().find(|sp| sp.id == id) {
                    if let Some(k) = patch["k"].as_f64() {
                        sp.k = k.clamp(0.1, 10000.0);
                    }
                    if let Some(l0) = patch["rest_length"].as_f64() {
                        sp.rest_length = l0.clamp(0.05, 50.0);
                    }
                    if let Some(d) = patch["damping"].as_f64() {
                        sp.damping = d.clamp(0.0, 100.0);
                    }
                }
            }
            Selection::Force(id) => {
                if let Some(f) = s.scene.forces.iter_mut().find(|f| f.id == id) {
                    if let Some(mag) = patch["magnitude"].as_f64() {
                        f.magnitude = mag.clamp(0.0, 5000.0);
                    }
                    if let Some(ang) = patch["angle_deg"].as_f64() {
                        f.angle_deg = ang;
                    }
                    if let Some(hz) = patch["frequency_hz"].as_f64() {
                        f.frequency_hz = hz.clamp(0.0, 50.0);
                    }
                }
            }
            Selection::Fluid(id) => {
                if let Some(f) = s.scene.fluids.iter_mut().find(|f| f.id == id) {
                    if let Some(rho) = patch["density"].as_f64() {
                        f.density = rho.clamp(0.05, 500.0);
                    }
                    if let Some(drg) = patch["drag"].as_f64() {
                        f.drag = drg.clamp(0.0, 50.0);
                    }
                }
            }
            _ => {}
        }
        s.commit_edit();
        s.snapshot()
    })
}

#[tauri::command]
fn delete_selected_cmd(state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(sel) = s.selection.take() {
            s.push_undo();
            match sel {
                Selection::Body(id) => s.scene.remove_body(id),
                Selection::Spring(id) => s.scene.springs.retain(|x| x.id != id),
                Selection::Cable(id) => s.scene.cables.retain(|x| x.id != id),
                Selection::BeltConnector(id) => s.scene.remove_belt_connector(id),
                Selection::Belt(id) => s.scene.remove_belt(id),
                Selection::Rod(id) => s.scene.rods.retain(|x| x.id != id),
                Selection::Pin(id) => s.scene.pins.retain(|x| x.id != id),
                Selection::Force(id) => s.scene.forces.retain(|x| x.id != id),
                Selection::Fluid(id) => s.scene.fluids.retain(|x| x.id != id),
                Selection::Circuit(id) => s.scene.remove_circuit(id),
                Selection::ElectricDevice(id) => s.scene.remove_electric_device(id),
            }
            s.commit_edit();
        }
        s.snapshot()
    })
}

#[tauri::command]
fn duplicate_selected_cmd(state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(Selection::Body(id)) = s.selection {
            s.push_undo();
            if let Some(nid) = s.scene.duplicate_body(id, Vec2::new(0.6, 0.4)) {
                s.selection = Some(Selection::Body(nid));
                s.commit_edit();
            }
        }
        s.snapshot()
    })
}

#[tauri::command]
fn pulley_quick_drive_cmd(
    id: u64,
    mode: String,
    state: tauri::State<'_, ManagedState>,
) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.push_undo();
        if let Some(pid) = s.scene.ensure_pulley_rotatable(id) {
            if mode == "motor" {
                if let Some(pin) = s.scene.pins.iter_mut().find(|p| p.id == pid) {
                    pin.motor_enabled = true;
                    if pin.motor_speed.abs() < 1e-3 {
                        pin.motor_speed = 3.0;
                    }
                    if pin.max_motor_torque < 10.0 {
                        pin.max_motor_torque = 80.0;
                    }
                }
                s.selection = Some(Selection::Pin(pid));
            } else if let Some(b) = s.scene.body(id).cloned() {
                let cid = s.scene.alloc_id();
                let bc = BeltConnector::new_on_body(cid, format!("B{}", s.scene.belt_connectors.len() + 1), &b, Vec2::ZERO);
                s.scene.belt_connectors.push(bc);
                s.selection = Some(Selection::BeltConnector(cid));
            }
            s.commit_edit();
        }
        s.snapshot()
    })
}

#[tauri::command]
fn get_telemetry_history_cmd(state: tauri::State<'_, ManagedState>) -> Result<TelemetryHistoryDto, String> {
    with_session(&state, |s| {
        let mut bodies = HashMap::new();
        for (bid, samples) in &s.telemetry.body_history {
            bodies.insert(
                bid.to_string(),
                samples
                    .iter()
                    .map(|hs| BodySampleDto {
                        t: hs.t,
                        x: hs.x,
                        y: hs.y,
                        vx: hs.vx,
                        speed: hs.speed,
                        accel: hs.accel,
                    })
                    .collect(),
            );
        }
        TelemetryHistoryDto {
            energies: s.energy_history.iter().cloned().collect(),
            bodies,
        }
    })
}

async fn run_main_dialog<T: Send + 'static>(
    app: &AppHandle,
    f: impl FnOnce() -> T + Send + 'static,
) -> Result<T, String> {
    let (tx, rx) = mpsc::channel();
    let app_handle = app.clone();
    app_handle
        .run_on_main_thread(move || {
            let _ = tx.send(f());
        })
        .map_err(|e| format!("Main thread dispatch failed: {e}"))?;
    tauri::async_runtime::spawn_blocking(move || {
        rx.recv().map_err(|e| format!("Dialog channel closed: {e}"))
    })
    .await
    .map_err(|e| format!("Dialog task failed: {e}"))?
}

#[tauri::command]
async fn open_scene_dialog_cmd(
    app: AppHandle,
    state: tauri::State<'_, ManagedState>,
) -> Result<Option<StudioSnapshotDto>, String> {
    let path: Option<PathBuf> = run_main_dialog(&app, || {
        rfd::FileDialog::new()
            .set_title("Open Rusted Physics Preset")
            .add_filter("Rusted Physics Preset", &["rphys", "json"])
            .pick_file()
    })
    .await?;
    let Some(path) = path else {
        return Ok(None);
    };
    let text = std::fs::read_to_string(&path).map_err(|e| format!("Read error: {e}"))?;
    let scene = crate::model::decode_preset_file(&text)?;
    with_session(&state, |s| {
        s.playing = false;
        s.scene = scene;
        s.preset_slug = None;
        s.telemetry.clear_histories();
        s.energy_history.clear();
        s.commit_edit();
        s.telemetry.record_history(&s.scene);
        s.record_energy();
        s.selection = None;
        s.undo_stack.clear();
        s.redo_stack.clear();
        Some(s.snapshot())
    })
}

#[tauri::command]
async fn save_scene_dialog_cmd(
    app: AppHandle,
    state: tauri::State<'_, ManagedState>,
) -> Result<Option<String>, String> {
    let default_name = with_session(&state, |s| preset_filename(&s.scene))?;
    let path: Option<PathBuf> = run_main_dialog(&app, move || {
        rfd::FileDialog::new()
            .set_title("Save Rusted Physics Preset")
            .add_filter("Rusted Physics Preset", &["rphys", "json"])
            .set_file_name(&default_name)
            .save_file()
    })
    .await?;
    let Some(path) = path else {
        return Ok(None);
    };
    let data = with_session(&state, |s| crate::model::encode_scene_for_path(&s.scene, &path))??;
    std::fs::write(&path, data).map_err(|e| format!("Write error: {e}"))?;
    Ok(Some(format!("Saved {}", path.display())))
}

#[tauri::command]
async fn export_svg_dialog_cmd(
    app: AppHandle,
    show_fbd: bool,
    decompose_gravity: bool,
    state: tauri::State<'_, ManagedState>,
) -> Result<Option<String>, String> {
    let path: Option<PathBuf> = run_main_dialog(&app, || {
        rfd::FileDialog::new()
            .set_title("Export Textbook Diagram SVG")
            .add_filter("SVG", &["svg"])
            .set_file_name("diagram.svg")
            .save_file()
    })
    .await?;
    let Some(path) = path else {
        return Ok(None);
    };
    let svg = with_session(&state, |s| {
        export_scene_svg_with_options(&s.scene, &s.telemetry, show_fbd, decompose_gravity)
    })?;
    std::fs::write(&path, svg).map_err(|e| format!("SVG error: {e}"))?;
    Ok(Some(format!("Exported {}", path.display())))
}

#[tauri::command]
async fn export_csv_dialog_cmd(
    app: AppHandle,
    state: tauri::State<'_, ManagedState>,
) -> Result<Option<String>, String> {
    let path: Option<PathBuf> = run_main_dialog(&app, || {
        rfd::FileDialog::new()
            .set_title("Export Telemetry CSV")
            .add_filter("CSV", &["csv"])
            .set_file_name("telemetry.csv")
            .save_file()
    })
    .await?;
    let Some(path) = path else {
        return Ok(None);
    };
    let csv = with_session(&state, |s| export_telemetry_csv(&s.scene, &s.telemetry))?;
    std::fs::write(&path, csv).map_err(|e| format!("CSV error: {e}"))?;
    Ok(Some(format!("Exported {}", path.display())))
}

#[tauri::command]
async fn check_updates_cmd() -> Result<serde_json::Value, String> {
    let rx = spawn_check();
    tauri::async_runtime::spawn_blocking(move || match rx.recv() {
        Ok(UpdateEvent::CheckDone(Ok(Some(rel)))) => Ok(serde_json::json!({
            "available": {
                "version": rel.version,
                "tag_name": rel.tag_name,
                "asset_name": rel.asset_name,
                "download_url": rel.download_url,
            }
        })),
        Ok(UpdateEvent::CheckDone(Ok(None))) => Ok(serde_json::json!({ "available": null })),
        Ok(UpdateEvent::CheckDone(Err(e))) => Err(e),
        _ => Ok(serde_json::json!({ "available": null })),
    })
    .await
    .map_err(|e| format!("Update check error: {e}"))?
}

#[tauri::command]
async fn install_update_cmd(app: AppHandle) -> Result<String, String> {
    let rx_chk = spawn_check();
    let rel = tauri::async_runtime::spawn_blocking(move || match rx_chk.recv() {
        Ok(UpdateEvent::CheckDone(Ok(r))) => Ok(r),
        Ok(UpdateEvent::CheckDone(Err(e))) => Err(e),
        _ => Ok(None),
    })
    .await
    .map_err(|e| format!("Update check error: {e}"))??;
    let Some(rel) = rel else {
        return Ok("Already up to date".into());
    };
    let rx_dl = spawn_install(rel);
    let path = tauri::async_runtime::spawn_blocking(move || {
        while let Ok(ev) = rx_dl.recv() {
            if let UpdateEvent::InstallDone(res) = ev {
                return res;
            }
        }
        Err("Update download aborted".into())
    })
    .await
    .map_err(|e| format!("Update task error: {e}"))??;
    let _ = crate::updater::relaunch(&path.1);
    app.exit(0);
    Ok(format!("Updated to {}", path.0))
}

#[tauri::command]
fn circuit_get_state_cmd(state: tauri::State<'_, ManagedState>) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| s.circuit_snapshot())
}

#[tauri::command]
fn circuit_step_cmd(state: tauri::State<'_, ManagedState>) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_toggle_live_cmd(state: tauri::State<'_, ManagedState>) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        s.clab_live = !s.clab_live;
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_load_template_cmd(
    template: String,
    state: tauri::State<'_, ManagedState>,
) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        s.schematic = CircuitSchematic::from_template(template_from_slug(&template));
        s.linked_module_id = None;
        s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_edit_module_cmd(
    module_id: u64,
    state: tauri::State<'_, ManagedState>,
) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(cm) = s.scene.circuits.iter().find(|c| c.id == module_id) {
            s.schematic = cm.schematic.clone();
            s.linked_module_id = Some(module_id);
            s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        }
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_place_component_cmd(
    kind_idx: usize,
    gx: i32,
    gy: i32,
    rot: u8,
    state: tauri::State<'_, ManagedState>,
) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        let (_, kind) = CircuitCompKind::default_for_palette(kind_idx);
        s.schematic.add_component(kind, gx, gy, rot);
        s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_move_component_cmd(
    id: u64,
    gx: i32,
    gy: i32,
    state: tauri::State<'_, ManagedState>,
) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(c) = s.schematic.components.iter_mut().find(|c| c.id == id) {
            c.gx = gx;
            c.gy = gy;
        }
        s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_rotate_component_cmd(id: u64, state: tauri::State<'_, ManagedState>) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(c) = s.schematic.components.iter_mut().find(|c| c.id == id) {
            c.rot = (c.rot + 1) % 4;
        }
        s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_toggle_switch_cmd(id: u64, state: tauri::State<'_, ManagedState>) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(c) = s.schematic.components.iter_mut().find(|c| c.id == id) {
            if let CircuitCompKind::Switch { closed } = &mut c.kind {
                *closed = !*closed;
            }
        }
        s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_set_value_cmd(
    id: u64,
    value: f64,
    state: tauri::State<'_, ManagedState>,
) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        if value.is_finite() {
            if let Some(c) = s.schematic.components.iter_mut().find(|c| c.id == id) {
                match &mut c.kind {
                    CircuitCompKind::Battery { voltage, .. } => *voltage = value.clamp(0.1, 240.0),
                    CircuitCompKind::SolarPanel { irradiance, .. } => *irradiance = value.clamp(0.0, 2.0),
                    CircuitCompKind::Dynamo { manual_omega, .. } => *manual_omega = value.clamp(-100.0, 100.0),
                    CircuitCompKind::Resistor { resistance } | CircuitCompKind::Lamp { resistance } => {
                        *resistance = value.clamp(0.1, 1e6);
                    }
                    CircuitCompKind::Potentiometer { position, .. } => *position = value.clamp(0.0, 1.0),
                    CircuitCompKind::Capacitor { capacitance, .. } => *capacitance = value.clamp(1e-6, 10.0),
                    CircuitCompKind::Diode { v_forward } => *v_forward = value.clamp(0.0, 5.0),
                    CircuitCompKind::PortInput { k_scale, .. } => *k_scale = value.clamp(0.01, 50.0),
                    CircuitCompKind::PortOutput { test_load_ohms, .. } => *test_load_ohms = value.clamp(0.0, 1e5),
                    _ => {}
                }
            }
            s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        }
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_add_wire_cmd(
    ax: i32,
    ay: i32,
    bx: i32,
    by: i32,
    state: tauri::State<'_, ManagedState>,
) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        if (ax, ay) != (bx, by) {
            s.schematic.add_manhattan_wire(ax, ay, bx, by);
            s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        }
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_erase_at_cmd(gx: i32, gy: i32, state: tauri::State<'_, ManagedState>) -> Result<CircuitLabSnapshotDto, String> {
    with_session(&state, |s| {
        if let Some(idx) = s
            .schematic
            .components
            .iter()
            .rposition(|c| (c.gx - gx).abs() <= 1 && (c.gy - gy).abs() <= 1)
        {
            s.schematic.components.remove(idx);
        }
        s.clab_telemetry = solve_schematic(&mut s.schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        s.circuit_snapshot()
    })
}

#[tauri::command]
fn circuit_import_to_scene_cmd(state: tauri::State<'_, ManagedState>) -> Result<StudioSnapshotDto, String> {
    with_session(&state, |s| {
        s.push_undo();
        let sch = s.schematic.clone();
        if let Some(mid) = s.linked_module_id {
            if let Some(cm) = s.scene.circuits.iter_mut().find(|c| c.id == mid) {
                cm.label = sch.name.clone();
                cm.schematic = sch.clone();
                s.selection = Some(Selection::Circuit(mid));
                s.commit_edit();
                return s.snapshot();
            }
        }
        let id = s.scene.alloc_id();
        let offset = (s.scene.circuits.len() as f64) * 0.6;
        let label = if sch.name.trim().is_empty() {
            format!("Circuit {}", s.scene.circuits.len() + 1)
        } else {
            sch.name.clone()
        };
        s.scene.circuits.push(CircuitModule {
            id,
            label,
            pos: Vec2::new(-3.0 + offset, 3.0),
            schematic: sch,
            in_links: Vec::new(),
            mounted_body: None,
        });
        s.linked_module_id = Some(id);
        s.selection = Some(Selection::Circuit(id));
        s.commit_edit();
        s.snapshot()
    })
}

/// Launches the native Tauri 2 LiquidRust GUI window.
pub fn run_tauri_gui(opts: AppLaunchOptions) -> Result<(), String> {
    let session = StudioSession::new(opts);
    tauri::Builder::default()
        .manage(ManagedState(Arc::new(Mutex::new(session))))
        .setup(|app| {
            if let Some(win) = app.get_webview_window("main") {
                if let Ok(icon) = tauri::image::Image::from_bytes(include_bytes!("../assets/rusted-physics.png")) {
                    let _ = win.set_icon(icon);
                }
            }
            Ok(())
        })
        .invoke_handler(tauri::generate_handler![
            init_studio_cmd,
            step_simulation_cmd,
            step_frame_cmd,
            load_preset_cmd,
            set_playing_cmd,
            reset_scene_cmd,
            clear_scene_cmd,
            undo_cmd,
            redo_cmd,
            set_theme_cmd,
            set_sim_settings_cmd,
            hit_test_cmd,
            select_item_cmd,
            move_body_cmd,
            move_fluid_cmd,
            create_shape_cmd,
            create_link_cmd,
            create_electric_cmd,
            update_selected_cmd,
            delete_selected_cmd,
            duplicate_selected_cmd,
            pulley_quick_drive_cmd,
            get_telemetry_history_cmd,
            open_scene_dialog_cmd,
            save_scene_dialog_cmd,
            export_svg_dialog_cmd,
            export_csv_dialog_cmd,
            check_updates_cmd,
            install_update_cmd,
            circuit_get_state_cmd,
            circuit_step_cmd,
            circuit_toggle_live_cmd,
            circuit_load_template_cmd,
            circuit_edit_module_cmd,
            circuit_place_component_cmd,
            circuit_move_component_cmd,
            circuit_rotate_component_cmd,
            circuit_toggle_switch_cmd,
            circuit_set_value_cmd,
            circuit_add_wire_cmd,
            circuit_erase_at_cmd,
            circuit_import_to_scene_cmd,
        ])
        .run(tauri::generate_context!())
        .map_err(|e| format!("Tauri runtime error: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn studio_session_defaults_to_liquid_rust_and_serializes_weight_decomposition() {
        let opts = AppLaunchOptions::default();
        assert_eq!(opts.theme, StudioTheme::LiquidRust);
        let mut session = StudioSession::new(opts);
        let snap = session.snapshot();
        assert_eq!(snap.theme, "liquid-rust");
        let m1 = snap
            .bodies
            .iter()
            .find(|b| b.label == "m1")
            .expect("InclinedPlanePulley preset should contain m1");
        assert!(m1.weight_decomp.is_some());
        assert!(m1.local_poly.is_some());

        step_scene(&mut session.scene, &mut session.telemetry, 1.0 / 60.0);
        session.record_energy();
        let delta = session.frame_delta();
        assert!(delta.sim_time > 0.0);
        assert!(delta.bodies.iter().any(|b| b.id == m1.id && b.weight_decomp.is_some()));

        let clab = session.circuit_snapshot();
        assert!(!clab.components.is_empty());
    }

    #[test]
    fn ui_stylesheet_has_balanced_delimiters_and_rules() {
        let css = include_str!("../ui/style.css");
        let bytes = css.as_bytes();
        let mut stack = Vec::new();
        let mut i = 0;
        let mut in_comment = false;
        let mut in_quote: Option<u8> = None;
        while i < bytes.len() {
            if in_comment {
                if bytes[i] == b'*' && bytes.get(i + 1) == Some(&b'/') {
                    in_comment = false;
                    i += 2;
                } else {
                    i += 1;
                }
                continue;
            }
            if let Some(q) = in_quote {
                if bytes[i] == b'\\' {
                    i += 2;
                    continue;
                }
                if bytes[i] == q {
                    in_quote = None;
                }
                i += 1;
                continue;
            }
            if bytes[i] == b'/' && bytes.get(i + 1) == Some(&b'*') {
                in_comment = true;
                i += 2;
                continue;
            }
            match bytes[i] {
                b'"' | b'\'' => in_quote = Some(bytes[i]),
                b'(' | b'{' | b'[' => stack.push(bytes[i]),
                b')' => assert_eq!(stack.pop(), Some(b'('), "unmatched ) in ui/style.css at byte {i}"),
                b'}' => assert_eq!(stack.pop(), Some(b'{'), "unmatched }} in ui/style.css at byte {i}"),
                b']' => assert_eq!(stack.pop(), Some(b'['), "unmatched ] in ui/style.css at byte {i}"),
                _ => {}
            }
            i += 1;
        }
        assert!(stack.is_empty(), "unclosed delimiter(s) in ui/style.css: {stack:?}");
        assert!(css.contains(":root[data-theme=\"slate-dark\"]"));
        assert!(css.contains(".hidden {\n  display: none !important;\n}"));
    }
}
