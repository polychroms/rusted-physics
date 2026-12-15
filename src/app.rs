use crate::canvas::{
    body_rotation_handle_world, body_velocity_handle_world, draw_arrow, draw_badge,
    draw_belt_preview, draw_cable_preview, draw_electric_wire_curve, draw_measurement_overlay,
    draw_scale_bar, draw_scene, draw_selection_handles, draw_spring_coil, hit_belt_connector,
    hit_circuit_pin, hit_test, palette, resolve_anchor, Camera, Selection, ViewOptions,
};
use crate::circuit::CircuitCompKind;
use crate::circuit_ui::{CircuitLabAction, CircuitLabState};
use crate::export::{export_scene_svg_with_options, export_telemetry_csv};
use crate::math::Vec2;
#[cfg(not(target_arch = "wasm32"))]
use crate::model::encode_scene_for_path;
#[cfg(target_arch = "wasm32")]
use crate::model::encode_preset_file;
use crate::model::{
    cogwheel_mesh_angle, cogwheel_outline_vertices, decode_preset_file,
    default_cogwheel_tooth_depth, l_shape_polygon_vertices, normalize_polygon_ccw_and_centroid,
    polygon_is_convex, polygon_self_intersects, polygon_signed_area, preset_filename,
    regular_polygon_vertices, star_polygon_vertices, wheel_friction_from_grip, Anchor,
    AppliedForce, Belt, BeltConnector, BeltNode, Body, Cable, CircuitInSource, CircuitModule,
    ElectricDevice, ElectricDeviceKind, FluidZone, MaterialPreset, PinJoint, PulleyWaypoint, Rod,
    Scene, Shape, SimTelemetry, Spring, COGWHEEL_TEETH_PRESETS, MAX_COGWHEEL_TEETH,
    MIN_COGWHEEL_TEETH, WHEEL_GRIP_PRESETS,
};
#[cfg(not(target_arch = "wasm32"))]
use crate::model::PRESET_FILE_EXT;
use crate::physics::{
    body_weight_decomposition, compute_belt_geometry, compute_cable_geometry,
    compute_static_telemetry, default_belt_wrap_side, step_scene,
};
use crate::presets::{build_preset, PresetId};
use crate::theme::{
    apply_studio_theme, chip_button, color_tag_badge, mono_badge, paint_tool_icon, section_card,
    section_card_with_header, segmented_group, theme_tokens, toolbar_divider, StudioTheme,
    ToolIconKind,
};
#[cfg(not(target_arch = "wasm32"))]
use crate::updater::{
    relaunch, spawn_check, spawn_install, UpdateEvent, UpdateStatus, CURRENT_VERSION, GITHUB_REPO,
};
use eframe::egui::{
    self, Color32, CornerRadius, FontId, Key, Margin, Pos2, Rect, RichText, Sense, Stroke,
    TextureHandle, Vec2 as EguiVec2,
};
#[cfg(not(target_arch = "wasm32"))]
use std::sync::mpsc::Receiver;

#[cfg(target_arch = "wasm32")]
const CURRENT_VERSION: &str = env!("CARGO_PKG_VERSION");
#[cfg(target_arch = "wasm32")]
const GITHUB_REPO: &str = "polychroms/rusted-physics";

#[derive(Debug, Clone)]
pub struct AppLaunchOptions {
    pub initial_scene: Option<Scene>,
    pub auto_play: bool,
    pub theme: StudioTheme,
}

impl Default for AppLaunchOptions {
    fn default() -> Self {
        Self {
            initial_scene: None,
            auto_play: false,
            theme: StudioTheme::SlateDark,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PolyDrawMode {
    FreeDraw,
    Regular(usize),
    Star,
    LBracket,
}

impl PolyDrawMode {
    fn vertices_around(self, center: Vec2, edge_pt: Vec2) -> Vec<Vec2> {
        let diff = edge_pt - center;
        let rad = diff.length().max(0.35);
        let ang = if diff.length() > 1e-4 {
            diff.angle()
        } else {
            0.0
        };
        let local = match self {
            PolyDrawMode::Regular(n) => regular_polygon_vertices(n, rad, ang),
            PolyDrawMode::Star => star_polygon_vertices(5, rad, rad * 0.44, ang),
            PolyDrawMode::LBracket => l_shape_polygon_vertices(rad * 1.8, rad * 1.6, rad * 0.52)
                .into_iter()
                .map(|v| v.rotate(ang))
                .collect(),
            PolyDrawMode::FreeDraw => regular_polygon_vertices(5, rad, ang),
        };
        local.into_iter().map(|v| center + v).collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tool {
    Select,
    Measure,
    Box,
    Circle,
    Ramp,
    Seesaw,
    Wall,
    Polygon,
    Cogwheel,
    Wheel,
    Pulley,
    Fluid,
    Electric,
    Spring,
    Cable,
    Belt,
    Rod,
    Pin,
    Force,
    Velocity,
}

impl Tool {
    const ALL: &'static [(Tool, &'static str, &'static str, ToolIconKind)] = &[
        (Tool::Select, "Select", "V", ToolIconKind::Select),
        (Tool::Measure, "Ruler", "M", ToolIconKind::Measure),
        (Tool::Box, "Block", "B", ToolIconKind::Box),
        (Tool::Circle, "Ball", "C", ToolIconKind::Circle),
        (Tool::Ramp, "Ramp", "R", ToolIconKind::Ramp),
        (Tool::Seesaw, "Seesaw", "J", ToolIconKind::Seesaw),
        (Tool::Wall, "Wall", "W", ToolIconKind::Wall),
        (Tool::Polygon, "Polygon", "O", ToolIconKind::Polygon),
        (Tool::Cogwheel, "Cog", "K", ToolIconKind::Cogwheel),
        (Tool::Wheel, "Wheel", "T", ToolIconKind::Wheel),
        (Tool::Pulley, "Pulley", "P", ToolIconKind::Pulley),
        (Tool::Fluid, "Water", "U", ToolIconKind::Fluid),
        (Tool::Electric, "Electric", "E", ToolIconKind::Electric),
        (Tool::Spring, "Spring", "S", ToolIconKind::Spring),
        (Tool::Cable, "Cable", "L", ToolIconKind::Cable),
        (Tool::Belt, "Belt", "N", ToolIconKind::Belt),
        (Tool::Rod, "Rod", "D", ToolIconKind::Rod),
        (Tool::Pin, "Pin/Mot", "H", ToolIconKind::PinMotor),
        (Tool::Force, "Force", "F", ToolIconKind::Force),
        (Tool::Velocity, "Launch", "I", ToolIconKind::Velocity),
    ];

    fn hint(self) -> &'static str {
        match self {
            Tool::Select => "Click to select · Drag bodies, circuit boxes, pins, or handles · Drag from IN/OUT dots to wire!",
            Tool::Measure => "Click and drag between two points to measure distance d, Δx, Δy, and angle θ (Esc clears)",
            Tool::Box => "Click and drag to draw a dynamic rectangular block",
            Tool::Circle => "Click center and drag outward to draw a dynamic sphere/cylinder",
            Tool::Ramp => "Click and drag to draw an inclined plane (drag left or right to flip slope)",
            Tool::Seesaw => "Click to place a seesaw, or drag horizontally to size span & lever arm",
            Tool::Wall => "Click and drag to draw a fixed static wall, shelf, or platform",
            Tool::Polygon => "Click vertices then click start / double-click / Enter to close (or pick N-gon/Star/L-Bar + Dynamic/Static in HUD)",
            Tool::Cogwheel => "Click center and drag outward to draw a cogwheel (snaps & meshes automatically near another gear)",
            Tool::Wheel => "Click center and drag outward to draw a wheel with selectable tire grip (auto-pins onto dynamic body)",
            Tool::Pulley => "Click to place a pulley wheel (attach Pin/Motor, Electric Motor, or Belt to drive elevators)",
            Tool::Fluid => "Click and drag to create a liquid buoyancy tank (Archimedes FA = ρVg)",
            Tool::Electric => "Place Dynamo (on cogwheel/pulley), Motor (on pulley/wheel/cog), Lamp, Pump, Magnet, or wire Circuit Box",
            Tool::Spring => "Click anchor A and drag to anchor B to attach a Hookean spring (resort)",
            Tool::Cable => "Click start anchor (or pulley winch), optionally click pulleys to route over, then click end anchor",
            Tool::Belt => "Click belt connectors, cogwheels, pulleys, or wheels to form an X-connector belt circuit (click #1 or Enter to close)",
            Tool::Rod => "Click anchor A and drag to anchor B to attach a rigid massless rod",
            Tool::Pin => "Click a body (or overlap of two bodies) to place a hinge pin or angular motor",
            Tool::Force => "Click a dynamic body and drag outward to attach an external force vector (constant or harmonic)",
            Tool::Velocity => "Click a dynamic body and drag outward to set launch velocity v0 with live trajectory arc",
        }
    }
}

#[derive(Debug, Clone)]
enum DragState {
    None,
    Pan {
        start_screen: Pos2,
        last_screen: Pos2,
        right_btn: bool,
        primary_btn: bool,
    },
    MoveBody {
        body_id: u64,
        grab_offset: Vec2,
        pushed_undo: bool,
    },
    MoveFluid {
        fluid_id: u64,
        grab_offset: Vec2,
        pushed_undo: bool,
    },
    RotateBody {
        body_id: u64,
        pushed_undo: bool,
    },
    EditVelocity {
        body_id: u64,
        pushed_undo: bool,
    },
    CreateBox {
        start: Vec2,
        is_wall: bool,
    },
    CreateFluid {
        start: Vec2,
    },
    CreateCircle {
        center: Vec2,
    },
    CreateCogwheel {
        center: Vec2,
    },
    CreateWheel {
        center: Vec2,
    },
    CreateRamp {
        start: Vec2,
    },
    CreateSeesaw {
        start: Vec2,
    },
    CreateLink {
        start_anchor: Anchor,
        start_world: Vec2,
        is_spring: bool,
    },
    CreateCable {
        start_anchor: Anchor,
        start_world: Vec2,
        pulleys: Vec<PulleyWaypoint>,
        dragged: bool,
    },
    CreateBelt {
        nodes: Vec<u64>,
    },
    MoveBeltConnector {
        conn_id: u64,
        grab_offset: Vec2,
        pushed_undo: bool,
    },
    CreateForce {
        body_id: u64,
        local_point: Vec2,
        start_world: Vec2,
    },
    MovePolygonVertex {
        body_id: u64,
        vertex_idx: usize,
        pushed_undo: bool,
    },
    DrawPolygon {
        vertices: Vec<Vec2>,
    },
    CreatePolyShape {
        center: Vec2,
        mode: PolyDrawMode,
    },
    CreateMeasure {
        start_world: Vec2,
    },
    MoveCircuit {
        circuit_id: u64,
        grab_offset: Vec2,
        pushed_undo: bool,
    },
    MoveElectricDevice {
        dev_id: u64,
        grab_offset: Vec2,
        pushed_undo: bool,
    },
    WireCircuitPin {
        circuit_id: u64,
        is_output: bool,
        port_comp_id: u64,
        start_world: Vec2,
    },
    WireFromDynamo {
        dynamo_id: u64,
        start_world: Vec2,
    },
    CreatePump {
        start: Vec2,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WorkspaceTab {
    Physics,
    CircuitLab,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ElectricPlaceMode {
    Wire,
    Dynamo,
    Motor,
    Light,
    Pump,
    Electromagnet,
}

impl ElectricPlaceMode {
    fn label(self) -> &'static str {
        match self {
            Self::Wire => "Wire Pin",
            Self::Dynamo => "Dynamo",
            Self::Motor => "Motor",
            Self::Light => "Light",
            Self::Pump => "Pump",
            Self::Electromagnet => "Magnet",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BeltPlaceMode {
    BeltLoop,
    Connector,
}

impl BeltPlaceMode {
    fn label(self) -> &'static str {
        match self {
            Self::BeltLoop => "Belt Circuit",
            Self::Connector => "Connector",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RightTab {
    Inspector,
    Outliner,
    Formulas,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GraphChannel {
    Position,
    Velocity,
    Acceleration,
    Energy,
    Forces,
    PhaseSpace,
}

pub struct RustedPhysicsApp {
    scene: Scene,
    initial_snapshot: Scene,
    undo_stack: Vec<Scene>,
    redo_stack: Vec<Scene>,
    telemetry: SimTelemetry,

    running: bool,
    time_scale: f64,
    accumulator: f64,

    tool: Tool,
    poly_mode: PolyDrawMode,
    poly_static: bool,
    cog_teeth: u32,
    cog_pin_axle: bool,
    cog_auto_mesh_teeth: bool,
    wheel_grip: f64,
    seesaw_pivot_ratio: f64,
    seesaw_fulcrum_height: f64,
    workspace_tab: WorkspaceTab,
    circuit_lab: CircuitLabState,
    electric_mode: ElectricPlaceMode,
    belt_mode: BeltPlaceMode,
    drag: DragState,
    last_drag_screen: Option<Pos2>,
    multi_touch_lock: bool,
    selection: Option<Selection>,
    measurement: Option<(Vec2, Vec2)>,
    context_menu: Option<(Pos2, u64)>,

    camera: Camera,
    need_fit: bool,
    view: ViewOptions,
    applied_theme: Option<StudioTheme>,

    right_tab: RightTab,
    phone_panel_open: bool,
    phone_view_open: bool,
    phone_menu_open: bool,
    show_graphs: bool,
    graph_channel: GraphChannel,
    show_shortcuts: bool,
    status_msg: Option<(String, f64)>,

    logo_tex: Option<TextureHandle>,
    show_about: bool,
    #[cfg(not(target_arch = "wasm32"))]
    update_status: UpdateStatus,
    #[cfg(not(target_arch = "wasm32"))]
    update_rx: Option<Receiver<UpdateEvent>>,
    #[cfg(target_arch = "wasm32")]
    android_phone_override: Option<bool>,
    #[cfg(target_arch = "wasm32")]
    has_android_updater: bool,
    #[cfg(target_arch = "wasm32")]
    android_update: Option<crate::web::AndroidUpdateSnapshot>,
    #[cfg(target_arch = "wasm32")]
    android_update_notified_tag: Option<String>,
}

/// Shared `- [N] +` stepper for cogwheel tooth counts across desktop HUD, phone bar, and inspector.
fn ui_cogwheel_teeth_stepper(ui: &mut egui::Ui, teeth: &mut u32) -> bool {
    let mut changed = false;
    if ui.small_button("−").clicked() && *teeth > MIN_COGWHEEL_TEETH {
        *teeth -= 1;
        changed = true;
    }
    changed |= ui
        .add(
            egui::DragValue::new(teeth)
                .speed(0.25)
                .range(MIN_COGWHEEL_TEETH..=MAX_COGWHEEL_TEETH),
        )
        .changed();
    if ui.small_button("+").clicked() && *teeth < MAX_COGWHEEL_TEETH {
        *teeth += 1;
        changed = true;
    }
    *teeth = (*teeth).clamp(MIN_COGWHEEL_TEETH, MAX_COGWHEEL_TEETH);
    changed
}

/// Shared preset tooth chips (`6T`, `8T`, `12T`, ...) for fast selection on desktop and touch.
fn ui_cogwheel_teeth_presets(ui: &mut egui::Ui, teeth: &mut u32, presets: &[u32]) -> bool {
    let mut changed = false;
    for &n in presets {
        if ui.selectable_label(*teeth == n, format!("{n}T")).clicked() {
            *teeth = n;
            changed = true;
        }
    }
    changed
}

impl RustedPhysicsApp {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: AppLaunchOptions) -> Self {
        let scene = opts
            .initial_scene
            .unwrap_or_else(|| build_preset(PresetId::InclinedPlanePulley));
        let initial_snapshot = scene.clone();
        let mut telemetry = SimTelemetry::default();
        compute_static_telemetry(&scene, &mut telemetry);

        let view = ViewOptions {
            theme: opts.theme,
            ..ViewOptions::default()
        };
        apply_studio_theme(&cc.egui_ctx, view.theme);

        #[cfg(not(target_arch = "wasm32"))]
        let logo_tex =
            eframe::icon_data::from_png_bytes(include_bytes!("../assets/rusted-physics.png"))
                .ok()
                .map(|icon| {
                    let img = egui::ColorImage::from_rgba_unmultiplied(
                        [icon.width as usize, icon.height as usize],
                        &icon.rgba,
                    );
                    cc.egui_ctx.load_texture(
                        "rusted_physics_logo",
                        img,
                        egui::TextureOptions::LINEAR,
                    )
                });
        #[cfg(target_arch = "wasm32")]
        let logo_tex = None;

        #[cfg(not(target_arch = "wasm32"))]
        let update_rx = Some(spawn_check());

        #[cfg(target_arch = "wasm32")]
        let android_phone_override = crate::web::android_is_phone();
        #[cfg(target_arch = "wasm32")]
        let has_android_updater = crate::web::has_android_updater();
        #[cfg(target_arch = "wasm32")]
        let android_update = if has_android_updater {
            crate::web::android_update_state()
        } else {
            None
        };

        Self {
            scene,
            initial_snapshot,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            telemetry,
            running: opts.auto_play,
            time_scale: 1.0,
            accumulator: 0.0,
            tool: Tool::Select,
            poly_mode: PolyDrawMode::FreeDraw,
            poly_static: false,
            cog_teeth: 12,
            cog_pin_axle: true,
            cog_auto_mesh_teeth: false,
            wheel_grip: 1.0,
            seesaw_pivot_ratio: 0.0,
            seesaw_fulcrum_height: 1.1,
            workspace_tab: WorkspaceTab::Physics,
            circuit_lab: CircuitLabState::default(),
            electric_mode: ElectricPlaceMode::Wire,
            belt_mode: BeltPlaceMode::BeltLoop,
            drag: DragState::None,
            last_drag_screen: None,
            multi_touch_lock: false,
            selection: None,
            measurement: None,
            context_menu: None,
            camera: Camera::default(),
            need_fit: true,
            view,
            applied_theme: Some(view.theme),
            right_tab: RightTab::Inspector,
            phone_panel_open: false,
            phone_view_open: false,
            phone_menu_open: false,
            show_graphs: false,
            graph_channel: GraphChannel::Velocity,
            show_shortcuts: false,
            status_msg: None,
            logo_tex,
            show_about: false,
            #[cfg(not(target_arch = "wasm32"))]
            update_status: UpdateStatus::Checking,
            #[cfg(not(target_arch = "wasm32"))]
            update_rx,
            #[cfg(target_arch = "wasm32")]
            android_phone_override,
            #[cfg(target_arch = "wasm32")]
            has_android_updater,
            #[cfg(target_arch = "wasm32")]
            android_update,
            #[cfg(target_arch = "wasm32")]
            android_update_notified_tag: None,
        }
    }

    fn is_phone_ui(&self, ctx: &egui::Context) -> bool {
        #[cfg(target_arch = "wasm32")]
        {
            if let Some(is_phone) = self.android_phone_override {
                return is_phone;
            }
            let r = ctx.screen_rect();
            r.width() > 0.0 && r.height() > 0.0 && r.width().min(r.height()) < 600.0
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let _ = ctx;
            false
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn poll_updater(&mut self, ctx: &egui::Context) {
        let mut events = Vec::new();
        if let Some(rx) = &self.update_rx {
            while let Ok(ev) = rx.try_recv() {
                events.push(ev);
            }
        }
        let mut finished = false;
        for ev in events {
            match ev {
                UpdateEvent::CheckDone(Ok(Some(rel))) => {
                    self.set_status(format!("Update v{} available on GitHub", rel.version));
                    self.update_status = UpdateStatus::Available(rel);
                    finished = true;
                }
                UpdateEvent::CheckDone(Ok(None)) => {
                    self.update_status = UpdateStatus::UpToDate {
                        latest: CURRENT_VERSION.to_string(),
                    };
                    finished = true;
                }
                UpdateEvent::CheckDone(Err(err)) => {
                    self.update_status = UpdateStatus::Error(err);
                    finished = true;
                }
                UpdateEvent::DownloadProgress { downloaded, total } => {
                    self.update_status = UpdateStatus::Downloading { downloaded, total };
                }
                UpdateEvent::InstallDone(Ok((version, path))) => {
                    self.set_status(format!("Updated to v{version} — ready to restart"));
                    self.update_status = UpdateStatus::ReadyToRestart { version, path };
                    finished = true;
                }
                UpdateEvent::InstallDone(Err(err)) => {
                    self.update_status = UpdateStatus::Error(err);
                    finished = true;
                }
            }
            ctx.request_repaint();
        }
        if finished {
            self.update_rx = None;
        } else if self.update_rx.is_some() {
            ctx.request_repaint_after(std::time::Duration::from_millis(120));
        }
    }

    #[cfg(target_arch = "wasm32")]
    fn poll_updater(&mut self, ctx: &egui::Context) {
        if let Some(res) = crate::web::take_pending_upload() {
            match res {
                Ok((name, text)) => match decode_preset_file(&text) {
                    Ok(scene) => {
                        self.load_scene(scene);
                        self.set_status(format!("Loaded {name}"));
                    }
                    Err(e) => self.set_status(format!("Invalid preset file: {e}")),
                },
                Err(e) => self.set_status(format!("Open error: {e}")),
            }
        }
        if self.has_android_updater {
            if let Some(snap) = crate::web::android_update_state() {
                let active = matches!(snap.state.as_str(), "checking" | "downloading");
                if snap.state == "available"
                    && !snap.tag_name.is_empty()
                    && self.android_update_notified_tag.as_deref() != Some(snap.tag_name.as_str())
                {
                    self.android_update_notified_tag = Some(snap.tag_name.clone());
                    self.set_status(format!("Update {} available on GitHub", snap.tag_name));
                }
                self.android_update = Some(snap);
                if active {
                    ctx.request_repaint_after(std::time::Duration::from_millis(180));
                }
            }
        }
    }

    fn set_status(&mut self, msg: impl Into<String>) {
        self.status_msg = Some((msg.into(), 4.2));
    }

    fn push_undo(&mut self) {
        self.undo_stack.push(self.scene.clone());
        if self.undo_stack.len() > 60 {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    fn commit_edit(&mut self) {
        if !self.running && self.telemetry.sim_time == 0.0 {
            self.initial_snapshot = self.scene.clone();
        }
        compute_static_telemetry(&self.scene, &mut self.telemetry);
    }

    fn load_scene(&mut self, scene: Scene) {
        self.running = false;
        self.accumulator = 0.0;
        self.drag = DragState::None;
        self.selection = None;
        self.context_menu = None;
        self.measurement = None;
        self.circuit_lab.linked_module_id = None;
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.scene = scene;
        self.initial_snapshot = self.scene.clone();
        self.telemetry.clear_histories();
        compute_static_telemetry(&self.scene, &mut self.telemetry);
        self.need_fit = true;
    }

    fn reset_sim(&mut self) {
        self.running = false;
        self.accumulator = 0.0;
        self.scene = self.initial_snapshot.clone();
        self.telemetry.clear_histories();
        compute_static_telemetry(&self.scene, &mut self.telemetry);
    }

    fn undo(&mut self) {
        if let Some(prev) = self.undo_stack.pop() {
            self.redo_stack.push(self.scene.clone());
            self.scene = prev;
            self.selection = None;
            self.commit_edit();
        }
    }

    fn redo(&mut self) {
        if let Some(next) = self.redo_stack.pop() {
            self.undo_stack.push(self.scene.clone());
            self.scene = next;
            self.selection = None;
            self.commit_edit();
        }
    }

    fn duplicate_selected_body(&mut self) {
        if let Some(Selection::Body(id)) = self.selection {
            self.push_undo();
            if let Some(new_id) = self.scene.duplicate_body(id, Vec2::new(0.6, 0.4)) {
                self.selection = Some(Selection::Body(new_id));
                self.commit_edit();
                self.set_status("Duplicated body");
            }
        }
    }

    fn delete_selected(&mut self) {
        let Some(sel) = self.selection.take() else {
            return;
        };
        self.push_undo();
        match sel {
            Selection::Body(id) => self.scene.remove_body(id),
            Selection::Spring(id) => self.scene.springs.retain(|s| s.id != id),
            Selection::Cable(id) => self.scene.cables.retain(|c| c.id != id),
            Selection::BeltConnector(id) => self.scene.remove_belt_connector(id),
            Selection::Belt(id) => self.scene.remove_belt(id),
            Selection::Rod(id) => self.scene.rods.retain(|r| r.id != id),
            Selection::Pin(id) => self.scene.pins.retain(|p| p.id != id),
            Selection::Force(id) => self.scene.forces.retain(|f| f.id != id),
            Selection::Fluid(id) => self.scene.fluids.retain(|fz| fz.id != id),
            Selection::Circuit(id) => self.scene.remove_circuit(id),
            Selection::ElectricDevice(id) => self.scene.remove_electric_device(id),
        }
        self.commit_edit();
    }

    fn snap_point(&self, p: Vec2) -> Vec2 {
        if self.view.snap_to_grid && self.view.grid_step > 0.0 {
            let s = self.view.grid_step;
            Vec2::new((p.x / s).round() * s, (p.y / s).round() * s)
        } else {
            p
        }
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.wants_keyboard_input() {
            return;
        }
        let mut open_save = false;
        let mut open_load = false;
        ctx.input(|i| {
            if i.key_pressed(Key::F1)
                || i.events
                    .iter()
                    .any(|ev| matches!(ev, egui::Event::Text(t) if t == "?"))
            {
                self.show_shortcuts = !self.show_shortcuts;
            }
            if i.key_pressed(Key::Space) {
                if !self.running && self.telemetry.sim_time == 0.0 {
                    self.initial_snapshot = self.scene.clone();
                }
                self.running = !self.running;
            }
            if i.key_pressed(Key::Period) {
                if self.telemetry.sim_time == 0.0 {
                    self.initial_snapshot = self.scene.clone();
                }
                self.running = false;
                step_scene(&mut self.scene, &mut self.telemetry, 1.0 / 60.0);
            }
            if i.key_pressed(Key::Escape) {
                self.drag = DragState::None;
                self.context_menu = None;
                if matches!(self.tool, Tool::Measure) {
                    self.measurement = None;
                }
                self.tool = Tool::Select;
            }
            if matches!(self.drag, DragState::DrawPolygon { .. }) {
                if i.key_pressed(Key::Enter) {
                    let finish_pts = match &self.drag {
                        DragState::DrawPolygon { vertices } if vertices.len() >= 3 => {
                            Some(vertices.clone())
                        }
                        _ => None,
                    };
                    if let Some(pts) = finish_pts {
                        self.drag = DragState::None;
                        self.commit_custom_polygon(&pts, self.poly_static);
                    }
                    return;
                }
                if i.key_pressed(Key::Backspace) || (!i.modifiers.ctrl && i.key_pressed(Key::Z)) {
                    if let DragState::DrawPolygon { ref mut vertices } = self.drag {
                        vertices.pop();
                        if vertices.is_empty() {
                            self.drag = DragState::None;
                        }
                    }
                    return;
                }
            }
            if matches!(self.drag, DragState::CreateBelt { .. }) {
                if i.key_pressed(Key::Enter) {
                    let finish_nodes = match &self.drag {
                        DragState::CreateBelt { nodes } if nodes.len() >= 2 => Some(nodes.clone()),
                        _ => None,
                    };
                    if let Some(nodes) = finish_nodes {
                        self.drag = DragState::None;
                        self.commit_belt_loop(&nodes);
                    }
                    return;
                }
                if i.key_pressed(Key::Backspace) || (!i.modifiers.ctrl && i.key_pressed(Key::Z)) {
                    if let DragState::CreateBelt { ref mut nodes } = self.drag {
                        nodes.pop();
                        if nodes.is_empty() {
                            self.drag = DragState::None;
                        }
                    }
                    return;
                }
            }
            if i.key_pressed(Key::Delete) || i.key_pressed(Key::Backspace) {
                self.delete_selected();
            }
            if i.key_pressed(Key::Home) || i.key_pressed(Key::Num0) {
                self.need_fit = true;
            }

            if i.modifiers.ctrl {
                if i.key_pressed(Key::Z) {
                    if i.modifiers.shift {
                        self.redo();
                    } else {
                        self.undo();
                    }
                }
                if i.key_pressed(Key::Y) {
                    self.redo();
                }
                if i.key_pressed(Key::D) {
                    self.duplicate_selected_body();
                }
                if i.key_pressed(Key::R) {
                    self.reset_sim();
                }
                if i.key_pressed(Key::S) {
                    open_save = true;
                }
                if i.key_pressed(Key::O) {
                    open_load = true;
                }
            } else if !i.modifiers.alt {
                if i.key_pressed(Key::G) {
                    self.show_graphs = !self.show_graphs;
                }
                let set_tool = |t: Tool, cur: &mut Tool, drag: &mut DragState| {
                    *cur = t;
                    *drag = DragState::None;
                };
                if i.key_pressed(Key::V) {
                    set_tool(Tool::Select, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::M) {
                    set_tool(Tool::Measure, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::B) {
                    set_tool(Tool::Box, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::C) {
                    set_tool(Tool::Circle, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::R) {
                    set_tool(Tool::Ramp, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::J) {
                    set_tool(Tool::Seesaw, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::W) {
                    set_tool(Tool::Wall, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::O) {
                    set_tool(Tool::Polygon, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::K) {
                    set_tool(Tool::Cogwheel, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::T) {
                    set_tool(Tool::Wheel, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::P) {
                    set_tool(Tool::Pulley, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::U) {
                    set_tool(Tool::Fluid, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::E) {
                    set_tool(Tool::Electric, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::S) {
                    set_tool(Tool::Spring, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::L) {
                    set_tool(Tool::Cable, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::N) {
                    set_tool(Tool::Belt, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::D) {
                    set_tool(Tool::Rod, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::H) {
                    set_tool(Tool::Pin, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::F) {
                    set_tool(Tool::Force, &mut self.tool, &mut self.drag);
                }
                if i.key_pressed(Key::I) {
                    set_tool(Tool::Velocity, &mut self.tool, &mut self.drag);
                }
            }
        });
        if open_save {
            self.save_dialog();
        }
        if open_load {
            self.load_dialog();
        }
    }

    fn import_circuit_lab_into_scene(&mut self) {
        self.push_undo();
        let sch = self.circuit_lab.schematic.clone();
        let target_id = if let Some(mid) = self.circuit_lab.linked_module_id {
            if let Some(cm) = self.scene.circuits.iter_mut().find(|c| c.id == mid) {
                cm.label = sch.name.clone();
                cm.schematic = sch.clone();
                Some(mid)
            } else {
                None
            }
        } else {
            None
        };
        let selected_id = if let Some(mid) = target_id {
            self.set_status("Updated Circuit Box schematic in Physics workspace");
            mid
        } else {
            let id = self.scene.alloc_id();
            let offset = (self.scene.circuits.len() as f64) * 0.6;
            let pos = Vec2::new(self.camera.center.x + offset, self.camera.center.y);
            self.scene.circuits.push(CircuitModule {
                id,
                label: if sch.name.trim().is_empty() {
                    format!("Circuit {}", self.scene.circuits.len() + 1)
                } else {
                    sch.name.clone()
                },
                pos,
                schematic: sch,
                in_links: Vec::new(),
                mounted_body: None,
            });
            self.circuit_lab.linked_module_id = Some(id);
            self.set_status("Imported Circuit Box into Physics workspace — wire IN/OUT pins!");
            id
        };
        self.selection = Some(Selection::Circuit(selected_id));
        self.workspace_tab = WorkspaceTab::Physics;
        self.commit_edit();
    }

    fn attach_rotary_device_to_body_or_pin(
        &mut self,
        world_pos: Vec2,
        kind: ElectricDeviceKind,
        source: Option<(u64, u64)>,
    ) -> Option<u64> {
        let tol = 18.0 / self.camera.ppm;
        let existing_pin = self
            .scene
            .pins
            .iter()
            .rev()
            .find(|p| {
                self.scene
                    .anchor_world(p.a)
                    .or_else(|| self.scene.anchor_world(p.b))
                    .is_some_and(|wp| wp.distance(world_pos) <= tol)
            })
            .map(|p| (p.id, self.scene.anchor_world(p.a).unwrap_or(world_pos)));

        let (pin_id, pin_pos) = if let Some(found) = existing_pin {
            found
        } else {
            let (bid, center, is_pulley) = self
                .scene
                .bodies
                .iter()
                .rev()
                .find(|b| {
                    (!b.is_static || matches!(b.shape, Shape::Pulley { .. }))
                        && b.contains_world_point(world_pos)
                })
                .map(|b| (b.id, b.pos, matches!(b.shape, Shape::Pulley { .. })))?;
            if is_pulley {
                let pid = self.scene.ensure_pulley_rotatable(bid)?;
                (pid, center)
            } else if let Some(axle) = self.scene.pins.iter().rev().find(|p| {
                matches!(
                    (p.a, p.b),
                    (Anchor::Body { body_id: id, local }, _)
                        | (_, Anchor::Body { body_id: id, local })
                        if id == bid && local.length() < 0.25
                )
            }) {
                let pos = self.scene.anchor_world(axle.a).unwrap_or(center);
                (axle.id, pos)
            } else {
                let pid = self.scene.alloc_id();
                self.scene.pins.push(PinJoint::new(
                    pid,
                    format!("Axle {}", self.scene.pins.len() + 1),
                    Anchor::Body {
                        body_id: bid,
                        local: Vec2::ZERO,
                    },
                    Anchor::World(center),
                ));
                (pid, center)
            }
        };

        let id = self.scene.alloc_id();
        let prefix = if kind == ElectricDeviceKind::Dynamo {
            "Dynamo"
        } else {
            "Motor"
        };
        let mut dev = ElectricDevice::new(
            id,
            format!("{prefix} {}", self.scene.electric_devices.len() + 1),
            kind,
            pin_pos,
        );
        dev.target_pin_id = Some(pin_id);
        if kind == ElectricDeviceKind::Motor {
            if let Some((cid, pid)) = source {
                dev.source_circuit_id = Some(cid);
                dev.source_port_id = Some(pid);
            }
        }
        self.scene.electric_devices.push(dev);
        Some(id)
    }

    fn resolve_cogwheel_draft(&self, center: Vec2, raw_r: f64) -> (f64, u32, f64, f64, bool) {
        let teeth = self.cog_teeth.clamp(MIN_COGWHEEL_TEETH, MAX_COGWHEEL_TEETH);
        let mut r = raw_r.max(0.35);
        let mut out_teeth = teeth;
        let mut depth = default_cogwheel_tooth_depth(r, out_teeth);
        let mut angle = 0.0;
        let mut meshed = false;

        let mut best_err = f64::INFINITY;
        for b in &self.scene.bodies {
            if let Shape::Cogwheel {
                radius: rb,
                teeth: tb,
                tooth_depth: db,
            } = b.shape
            {
                let dist = center.distance(b.pos);
                let target_r = dist - rb;
                if target_r < 0.30 {
                    continue;
                }
                let err = (target_r - r).abs();
                let tol = (0.35 * rb).clamp(0.18, 0.55);
                if err < tol && err < best_err {
                    let cand_teeth = if self.cog_auto_mesh_teeth {
                        ((target_r / rb) * tb as f64)
                            .round()
                            .clamp(MIN_COGWHEEL_TEETH as f64, MAX_COGWHEEL_TEETH as f64) as u32
                    } else {
                        teeth
                    };
                    let r_exact = rb * (cand_teeth as f64 / tb.max(1) as f64);
                    if (r_exact - target_r).abs() <= 0.45 * db {
                        best_err = err;
                        r = r_exact.max(0.35);
                        out_teeth = cand_teeth;
                        depth = db.clamp(0.04 * r, 0.65 * r);
                        angle = cogwheel_mesh_angle(b.pos, b.angle, tb, center, out_teeth);
                        meshed = true;
                    }
                }
            }
        }
        (r, out_teeth, depth, angle, meshed)
    }

    fn belt_host_body_at(&self, world_pos: Vec2) -> Option<&Body> {
        for pass_static in [false, true] {
            for b in self.scene.bodies.iter().rev() {
                let is_rot_or_pulley =
                    !b.is_static || matches!(b.shape, Shape::Pulley { .. });
                if (is_rot_or_pulley == !pass_static) && b.contains_world_point(world_pos) {
                    return Some(b);
                }
            }
        }
        None
    }

    fn place_belt_connector_at(&mut self, world_pos: Vec2) -> u64 {
        self.push_undo();
        let id = self.scene.alloc_id();
        let label = format!("BC{}", self.scene.belt_connectors.len() + 1);
        let snap_center = (16.0 / self.camera.ppm).max(0.18);
        let (conn, msg) = if let Some(b) = self.belt_host_body_at(world_pos).cloned() {
            if matches!(b.shape, Shape::Pulley { .. }) {
                self.scene.ensure_pulley_rotatable(b.id);
            }
            let local = if world_pos.distance(b.pos)
                <= snap_center.max(b.shape.bounding_radius() * 0.45)
            {
                Vec2::ZERO
            } else {
                b.world_to_local(self.snap_point(world_pos))
            };
            let c = BeltConnector::new_on_body(id, label, &b, local);
            (c, format!("Mounted belt connector on {}", b.label))
        } else {
            let p = self.snap_point(world_pos);
            let c = BeltConnector::new_free(id, label, p, 0.35);
            (c, "Placed freestanding idler belt connector".to_string())
        };
        self.scene.belt_connectors.push(conn);
        self.selection = Some(Selection::BeltConnector(id));
        self.commit_edit();
        self.set_status(msg);
        id
    }

    fn resolve_or_create_belt_connector(&mut self, world_pos: Vec2) -> Option<u64> {
        if let Some(cid) = hit_belt_connector(&self.scene, world_pos, &self.camera) {
            if let Some(bid) = self.scene.belt_connector(cid).and_then(|c| c.body_id) {
                if self
                    .scene
                    .body(bid)
                    .is_some_and(|b| matches!(b.shape, Shape::Pulley { .. }) && (b.is_static || b.lock_rotation))
                {
                    self.push_undo();
                    self.scene.ensure_pulley_rotatable(bid);
                    self.commit_edit();
                }
            }
            return Some(cid);
        }
        if let Some(b) = self.belt_host_body_at(world_pos).cloned() {
            if let Some(existing) = self
                .scene
                .belt_connectors
                .iter()
                .find(|bc| bc.body_id == Some(b.id) && bc.local_offset.length() < 0.15)
            {
                let existing_id = existing.id;
                if matches!(b.shape, Shape::Pulley { .. }) && (b.is_static || b.lock_rotation) {
                    self.push_undo();
                    self.scene.ensure_pulley_rotatable(b.id);
                    self.commit_edit();
                }
                return Some(existing_id);
            }
            self.push_undo();
            if matches!(b.shape, Shape::Pulley { .. }) {
                self.scene.ensure_pulley_rotatable(b.id);
            }
            let id = self.scene.alloc_id();
            let label = format!("BC{}", self.scene.belt_connectors.len() + 1);
            let conn = BeltConnector::new_on_body(id, label, &b, Vec2::ZERO);
            self.scene.belt_connectors.push(conn);
            self.commit_edit();
            return Some(id);
        }
        Some(self.place_belt_connector_at(world_pos))
    }

    fn commit_belt_loop(&mut self, node_ids: &[u64]) {
        let valid_ids: Vec<u64> = node_ids
            .iter()
            .copied()
            .filter(|&cid| self.scene.belt_connector(cid).is_some())
            .collect();
        if valid_ids.len() < 2 {
            self.set_status("Belt circuit needs at least 2 belt connectors");
            return;
        }
        let centers: Vec<Vec2> = valid_ids
            .iter()
            .filter_map(|&cid| {
                self.scene
                    .belt_connector(cid)
                    .map(|bc| bc.world_pos(&self.scene))
            })
            .collect();
        let side = default_belt_wrap_side(&centers);
        let nodes: Vec<BeltNode> = valid_ids
            .iter()
            .map(|&cid| BeltNode {
                connector_id: cid,
                side,
            })
            .collect();

        self.push_undo();
        let bid = self.scene.alloc_id();
        let mut belt = Belt::new(bid, format!("B{}", self.scene.belts.len() + 1), nodes);
        belt.rest_length = compute_belt_geometry(&self.scene, &belt)
            .map(|g| g.length)
            .unwrap_or(0.0);
        let n_conn = belt.nodes.len();
        self.scene.belts.push(belt);
        self.selection = Some(Selection::Belt(bid));
        self.commit_edit();
        self.set_status(format!("Closed belt circuit across {n_conn} connectors"));
    }

    fn commit_custom_polygon(&mut self, world_verts: &[Vec2], is_static: bool) {
        let Some((local_ccw, centroid, _area)) = normalize_polygon_ccw_and_centroid(world_verts)
        else {
            self.set_status("Polygon needs ≥ 3 non-collinear points with non-zero area");
            return;
        };
        let self_x = polygon_self_intersects(&local_ccw);
        self.push_undo();
        let id = self.scene.alloc_id();
        let label = if is_static {
            format!("PolyStatic {}", self.scene.bodies.len() + 1)
        } else {
            format!("Poly {}", self.scene.bodies.len() + 1)
        };
        let mut body = Body::new(
            id,
            label,
            Shape::Polygon {
                vertices: local_ccw,
            },
            centroid,
        );
        body.is_static = is_static;
        if is_static {
            body.restitution = 0.05;
            body.color = [100, 116, 139];
        } else {
            body.set_density(self.scene.settings.default_density);
            body.color = [168, 85, 247];
        }
        self.scene.bodies.push(body);
        self.selection = Some(Selection::Body(id));
        self.commit_edit();
        if self_x {
            self.set_status("Self-intersecting polygon will collide as its convex hull");
        }
    }

    fn save_dialog(&mut self) {
        let default_name = preset_filename(&self.scene);
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(picked) = rfd::FileDialog::new()
            .set_title("Save Physics Preset")
            .add_filter("Rusted Physics Preset (*.rphys)", &[PRESET_FILE_EXT])
            .add_filter("Legacy Scene JSON (*.json)", &["json"])
            .set_file_name(&default_name)
            .save_file()
        {
            let path = if picked.extension().is_none() {
                picked.with_extension(PRESET_FILE_EXT)
            } else {
                picked
            };
            match encode_scene_for_path(&self.scene, &path) {
                Ok(data) => match std::fs::write(&path, data) {
                    Ok(()) => self.set_status(format!("Saved {}", path.display())),
                    Err(e) => self.set_status(format!("Save error: {e}")),
                },
                Err(e) => self.set_status(e),
            }
        }
        #[cfg(target_arch = "wasm32")]
        match encode_preset_file(&self.scene) {
            Ok(data) => {
                match crate::web::save_text_file(&default_name, "application/octet-stream", &data) {
                    Ok(msg) => self.set_status(msg),
                    Err(e) => self.set_status(format!("Save error: {e}")),
                }
            }
            Err(e) => self.set_status(e),
        }
    }

    fn load_dialog(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Open Physics Preset")
            .add_filter("Rusted Physics Presets (*.rphys, *.json)", &[PRESET_FILE_EXT, "json"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => match decode_preset_file(&text) {
                    Ok(scene) => {
                        self.load_scene(scene);
                        self.set_status(format!("Loaded {}", path.display()));
                    }
                    Err(e) => self.set_status(format!("Invalid preset file: {e}")),
                },
                Err(e) => self.set_status(format!("Read error: {e}")),
            }
        }
        #[cfg(target_arch = "wasm32")]
        if let Err(e) = crate::web::trigger_preset_upload() {
            self.set_status(format!("Open error: {e}"));
        }
    }

    fn export_svg_dialog(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Export Textbook Diagram SVG")
            .add_filter("Scalable Vector Graphics", &["svg"])
            .set_file_name("diagram.svg")
            .save_file()
        {
            let svg = export_scene_svg_with_options(
                &self.scene,
                &self.telemetry,
                self.view.show_fbd,
                self.view.decompose_gravity,
            );
            match std::fs::write(&path, svg) {
                Ok(()) => self.set_status(format!("Exported SVG -> {}", path.display())),
                Err(e) => self.set_status(format!("SVG export error: {e}")),
            }
        }
        #[cfg(target_arch = "wasm32")]
        {
            let svg = export_scene_svg_with_options(
                &self.scene,
                &self.telemetry,
                self.view.show_fbd,
                self.view.decompose_gravity,
            );
            match crate::web::save_text_file("diagram.svg", "image/svg+xml", &svg) {
                Ok(msg) => self.set_status(msg),
                Err(e) => self.set_status(format!("SVG export error: {e}")),
            }
        }
    }

    fn export_csv_dialog(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Export Telemetry History CSV")
            .add_filter("CSV Spreadsheet", &["csv"])
            .set_file_name("telemetry.csv")
            .save_file()
        {
            let csv = export_telemetry_csv(&self.scene, &self.telemetry);
            match std::fs::write(&path, csv) {
                Ok(()) => self.set_status(format!("Exported CSV -> {}", path.display())),
                Err(e) => self.set_status(format!("CSV export error: {e}")),
            }
        }
        #[cfg(target_arch = "wasm32")]
        {
            let csv = export_telemetry_csv(&self.scene, &self.telemetry);
            match crate::web::save_text_file("telemetry.csv", "text/csv", &csv) {
                Ok(msg) => self.set_status(msg),
                Err(e) => self.set_status(format!("CSV export error: {e}")),
            }
        }
    }

    fn ui_top_bar(&mut self, ctx: &egui::Context) {
        let t = theme_tokens(self.view.theme);
        egui::TopBottomPanel::top("studio_header")
            .exact_height(42.0)
            .frame(
                egui::Frame::NONE
                    .fill(t.bg_panel)
                    .inner_margin(Margin::symmetric(10, 6)),
            )
            .show(ctx, |ui| {
                // Crisp bottom hairline across the full top command bar.
                let bar_rect = ui.max_rect().expand2(EguiVec2::new(10.0, 6.0));
                ui.painter().line_segment(
                    [
                        Pos2::new(bar_rect.left(), bar_rect.bottom() - 0.5),
                        Pos2::new(bar_rect.right(), bar_rect.bottom() - 0.5),
                    ],
                    Stroke::new(1.0_f32, t.border_subtle),
                );

                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;

                    // Brand mark & version.
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;
                        if let Some(tex) = &self.logo_tex {
                            if ui
                                .add(
                                    egui::Image::new((tex.id(), EguiVec2::new(22.0, 22.0)))
                                        .corner_radius(5.0)
                                        .sense(Sense::click()),
                                )
                                .clicked()
                            {
                                self.show_about = true;
                            }
                        }
                        if ui
                            .add(
                                egui::Button::new(
                                    RichText::new("Rusted Physics")
                                        .strong()
                                        .size(13.5)
                                        .color(t.text_primary),
                                )
                                .frame(false),
                            )
                            .on_hover_text(format!(
                                "Rusted Physics v{CURRENT_VERSION} — About & GitHub Updater"
                            ))
                            .clicked()
                        {
                            self.show_about = true;
                        }
                        mono_badge(ui, self.view.theme, &format!("v{CURRENT_VERSION}"));
                    });

                    toolbar_divider(ui, self.view.theme);

                    // Segmented workspace switcher (Physics | Circuit Lab).
                    segmented_group(ui, self.view.theme, |ui| {
                        if chip_button(
                            ui,
                            self.view.theme,
                            self.workspace_tab == WorkspaceTab::Physics,
                            "Physics",
                        )
                        .clicked()
                        {
                            self.workspace_tab = WorkspaceTab::Physics;
                        }
                        if chip_button(
                            ui,
                            self.view.theme,
                            self.workspace_tab == WorkspaceTab::CircuitLab,
                            "Circuit Lab",
                        )
                        .clicked()
                        {
                            self.workspace_tab = WorkspaceTab::CircuitLab;
                        }
                    });

                    toolbar_divider(ui, self.view.theme);

                    // Preset selector.
                    egui::ComboBox::from_id_salt("preset_combo")
                        .width(196.0)
                        .selected_text(&self.scene.name)
                        .show_ui(ui, |ui| {
                            for &preset in PresetId::ALL {
                                let resp = ui
                                    .selectable_label(
                                        self.scene.name == preset.title(),
                                        preset.title(),
                                    )
                                    .on_hover_text(format!(
                                        "{}\nCLI: --preset {}",
                                        preset.summary(),
                                        preset.slug()
                                    ));
                                if resp.clicked() {
                                    self.load_scene(build_preset(preset));
                                }
                            }
                        });

                    toolbar_divider(ui, self.view.theme);

                    // Transport controls.
                    let play_fill = if self.running { t.warning } else { t.success };
                    let play_txt = if self.running { "⏸ Pause" } else { "▶ Play" };
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new(play_txt).color(Color32::WHITE).strong().size(11.8),
                            )
                            .fill(play_fill)
                            .stroke(Stroke::NONE)
                            .min_size(EguiVec2::new(66.0, 24.0)),
                        )
                        .on_hover_text("Start / Pause simulation (Space)")
                        .clicked()
                    {
                        if !self.running && self.telemetry.sim_time == 0.0 {
                            self.initial_snapshot = self.scene.clone();
                        }
                        self.running = !self.running;
                    }
                    if ui
                        .button("Step")
                        .on_hover_text("Advance 1/60 s (.)")
                        .clicked()
                    {
                        if self.telemetry.sim_time == 0.0 {
                            self.initial_snapshot = self.scene.clone();
                        }
                        self.running = false;
                        step_scene(&mut self.scene, &mut self.telemetry, 1.0 / 60.0);
                    }
                    if ui
                        .button("Reset")
                        .on_hover_text("Restore initial drawn state (Ctrl+R)")
                        .clicked()
                    {
                        self.reset_sim();
                    }

                    egui::ComboBox::from_id_salt("speed_combo")
                        .width(50.0)
                        .selected_text(format!("{}x", self.time_scale))
                        .show_ui(ui, |ui| {
                            for &spd in &[0.1, 0.25, 0.5, 1.0, 2.0, 4.0] {
                                ui.selectable_value(&mut self.time_scale, spd, format!("{spd}x"));
                            }
                        });
                    mono_badge(ui, self.view.theme, &format!("t = {:.2} s", self.telemetry.sim_time));

                    // Right-aligned utilities (single row, flush right).
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;

                        // Auto-updater indicator (desktop).
                        #[cfg(not(target_arch = "wasm32"))]
                        match &self.update_status {
                            UpdateStatus::Available(rel) => {
                                let btn = egui::Button::new(
                                    RichText::new(format!("Update {}", rel.tag_name))
                                        .color(Color32::WHITE)
                                        .strong()
                                        .size(11.0),
                                )
                                .fill(t.warning)
                                .stroke(Stroke::NONE);
                                if ui.add(btn).clicked() {
                                    self.show_about = true;
                                }
                            }
                            UpdateStatus::Downloading { .. } => {
                                if ui.button("Updating…").clicked() {
                                    self.show_about = true;
                                }
                            }
                            UpdateStatus::ReadyToRestart { version, .. } => {
                                let btn = egui::Button::new(
                                    RichText::new(format!("Restart v{version}"))
                                        .color(Color32::WHITE)
                                        .strong()
                                        .size(11.0),
                                )
                                .fill(t.success)
                                .stroke(Stroke::NONE);
                                if ui.add(btn).clicked() {
                                    self.show_about = true;
                                }
                            }
                            _ => {
                                if ui
                                    .button("↻")
                                    .on_hover_text("Check GitHub for Rusted Physics updates")
                                    .clicked()
                                {
                                    self.show_about = true;
                                    if !matches!(self.update_status, UpdateStatus::Checking) {
                                        self.update_status = UpdateStatus::Checking;
                                        self.update_rx = Some(spawn_check());
                                    }
                                }
                            }
                        }

                        // Auto-updater pill (Android APK on tablets).
                        #[cfg(target_arch = "wasm32")]
                        if self.has_android_updater {
                            let st = self
                                .android_update
                                .as_ref()
                                .map(|u| u.state.as_str())
                                .unwrap_or("idle");
                            match st {
                                "available" => {
                                    let tag = self
                                        .android_update
                                        .as_ref()
                                        .map(|u| u.tag_name.as_str())
                                        .unwrap_or("new");
                                    let btn = egui::Button::new(
                                        RichText::new(format!("Update {tag}"))
                                            .color(Color32::WHITE)
                                            .strong()
                                            .size(11.0),
                                    )
                                    .fill(t.warning)
                                    .stroke(Stroke::NONE);
                                    if ui.add(btn).clicked() {
                                        self.show_about = true;
                                    }
                                }
                                "downloading" => {
                                    if ui.button("Updating…").clicked() {
                                        self.show_about = true;
                                    }
                                }
                                "ready" | "need_permission" => {
                                    let btn = egui::Button::new(
                                        RichText::new("Install Update")
                                            .color(Color32::WHITE)
                                            .strong()
                                            .size(11.0),
                                    )
                                    .fill(t.success)
                                    .stroke(Stroke::NONE);
                                    if ui.add(btn).clicked() {
                                        self.show_about = true;
                                    }
                                }
                                _ => {
                                    if ui
                                        .button("↻")
                                        .on_hover_text("Check GitHub for Rusted Physics APK updates")
                                        .clicked()
                                    {
                                        self.show_about = true;
                                        crate::web::android_check_updates();
                                    }
                                }
                            }
                        }

                        if ui
                            .button("?")
                            .on_hover_text("Keyboard shortcuts & mouse reference (F1)")
                            .clicked()
                        {
                            self.show_shortcuts = !self.show_shortcuts;
                        }

                        // Direct theme menu selector.
                        ui.menu_button(format!("{} ▾", self.view.theme.label()), |ui| {
                            ui.set_min_width(132.0);
                            for &th in StudioTheme::ALL {
                                if ui
                                    .selectable_label(self.view.theme == th, th.label())
                                    .clicked()
                                {
                                    self.view.theme = th;
                                    ui.close_menu();
                                }
                            }
                        });

                        toolbar_divider(ui, self.view.theme);

                        if ui
                            .add_enabled(!self.redo_stack.is_empty(), egui::Button::new("↷"))
                            .on_hover_text("Redo (Ctrl+Y)")
                            .clicked()
                        {
                            self.redo();
                        }
                        if ui
                            .add_enabled(!self.undo_stack.is_empty(), egui::Button::new("↶"))
                            .on_hover_text("Undo (Ctrl+Z)")
                            .clicked()
                        {
                            self.undo();
                        }

                        // Compact File & Export dropdown keeps top bar uncluttered.
                        ui.menu_button("File ▾", |ui| {
                            ui.set_min_width(178.0);
                            if ui.button("New Blank Scene").clicked() {
                                self.load_scene(build_preset(PresetId::BlankCanvas));
                                ui.close_menu();
                            }
                            if ui.button("Open Preset…   Ctrl+O").clicked() {
                                self.load_dialog();
                                ui.close_menu();
                            }
                            if ui.button("Save Scene…    Ctrl+S").clicked() {
                                self.save_dialog();
                                ui.close_menu();
                            }
                            ui.separator();
                            if ui.button("Export Textbook SVG…").clicked() {
                                self.export_svg_dialog();
                                ui.close_menu();
                            }
                            if ui.button("Export Telemetry CSV…").clicked() {
                                self.export_csv_dialog();
                                ui.close_menu();
                            }
                        });
                    });
                });
            });
    }

    fn ui_tool_dock(&mut self, ctx: &egui::Context) {
        let t = theme_tokens(self.view.theme);
        egui::SidePanel::left("tool_dock")
            .resizable(false)
            .exact_width(64.0)
            .frame(
                egui::Frame::NONE
                    .fill(t.bg_panel)
                    .inner_margin(Margin::symmetric(5, 6)),
            )
            .show(ctx, |ui| {
                // Crisp right edge hairline.
                let panel_rect = ui.max_rect().expand2(EguiVec2::new(5.0, 6.0));
                ui.painter().line_segment(
                    [
                        Pos2::new(panel_rect.right() - 0.5, panel_rect.top()),
                        Pos2::new(panel_rect.right() - 0.5, panel_rect.bottom()),
                    ],
                    Stroke::new(1.0_f32, t.border_subtle),
                );

                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.vertical_centered(|ui| {
                            ui.spacing_mut().item_spacing.y = 2.0;

                            for &(tool, label, key, icon) in Tool::ALL {
                                if matches!(tool, Tool::Box | Tool::Spring) {
                                    ui.add_space(2.0);
                                    let sep = ui.allocate_space(EguiVec2::new(38.0, 1.0)).1;
                                    ui.painter().line_segment(
                                        [sep.left_center(), sep.right_center()],
                                        Stroke::new(1.0_f32, t.border_subtle),
                                    );
                                    ui.add_space(2.0);
                                }
                                let active = self.tool == tool;
                                let size = EguiVec2::new(52.0, 33.0);
                                let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
                                let hovered = resp.hovered();

                                let bg = if active {
                                    t.accent_soft
                                } else if hovered {
                                    t.bg_ctrl_hover
                                } else {
                                    Color32::TRANSPARENT
                                };
                                let stroke = if active {
                                    Stroke::new(1.0_f32, t.accent_stroke)
                                } else if hovered {
                                    Stroke::new(1.0_f32, t.border_subtle)
                                } else {
                                    Stroke::NONE
                                };
                                ui.painter().rect(
                                    rect,
                                    CornerRadius::same(5),
                                    bg,
                                    stroke,
                                    egui::StrokeKind::Inside,
                                );

                                // Left 3px workstation indicator bar on active tool.
                                if active {
                                    let indicator = Rect::from_min_max(
                                        Pos2::new(rect.left() + 1.5, rect.top() + 5.0),
                                        Pos2::new(rect.left() + 4.0, rect.bottom() - 5.0),
                                    );
                                    ui.painter().rect_filled(indicator, 1.5, t.accent);
                                }

                                let icon_col = if active {
                                    t.accent_text
                                } else if hovered {
                                    t.text_primary
                                } else {
                                    t.text_secondary
                                };
                                let icon_rect = Rect::from_center_size(
                                    Pos2::new(rect.center().x + if active { 1.0 } else { 0.0 }, rect.top() + 12.5),
                                    EguiVec2::new(19.0, 19.0),
                                );
                                paint_tool_icon(ui.painter(), icon_rect, icon, icon_col);

                                ui.painter().text(
                                    Pos2::new(rect.center().x + if active { 1.0 } else { 0.0 }, rect.bottom() - 6.0),
                                    egui::Align2::CENTER_CENTER,
                                    label,
                                    FontId::proportional(9.2),
                                    icon_col,
                                );

                                if resp
                                    .on_hover_text(format!("{label} ({key})\n{}", tool.hint()))
                                    .clicked()
                                {
                                    self.tool = tool;
                                    self.drag = DragState::None;
                                }
                            }
                        });
                    });
            });
    }

    fn ui_status_bar(&mut self, ctx: &egui::Context) {
        let t = theme_tokens(self.view.theme);
        egui::TopBottomPanel::bottom("status_bar")
            .exact_height(26.0)
            .frame(
                egui::Frame::NONE
                    .fill(t.bg_panel)
                    .inner_margin(Margin::symmetric(10, 4)),
            )
            .show(ctx, |ui| {
                // Crisp top hairline across status bar.
                let bar_rect = ui.max_rect().expand2(EguiVec2::new(10.0, 4.0));
                ui.painter().line_segment(
                    [
                        Pos2::new(bar_rect.left(), bar_rect.top() + 0.5),
                        Pos2::new(bar_rect.right(), bar_rect.top() + 0.5),
                    ],
                    Stroke::new(1.0_f32, t.border_subtle),
                );

                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 7.0;
                    if let Some((msg, _)) = &self.status_msg {
                        ui.label(
                            RichText::new(msg)
                                .size(11.0)
                                .strong()
                                .color(t.warning),
                        );
                        toolbar_divider(ui, self.view.theme);
                    }
                    let tool_name = Tool::ALL
                        .iter()
                        .find(|x| x.0 == self.tool)
                        .map(|x| x.1)
                        .unwrap_or("Tool");
                    egui::Frame::NONE
                        .fill(t.accent_soft)
                        .stroke(Stroke::new(1.0_f32, t.accent_stroke))
                        .corner_radius(CornerRadius::same(3))
                        .inner_margin(Margin::symmetric(5, 1))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(tool_name)
                                    .size(10.0)
                                    .strong()
                                    .color(t.accent_text),
                            );
                        });
                    ui.label(RichText::new(self.tool.hint()).size(11.0).color(t.text_muted));

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;
                        let e_tot = self.telemetry.total_energy();
                        let drift = self
                            .telemetry
                            .initial_total_energy
                            .map(|e0| e_tot - e0)
                            .unwrap_or(0.0);
                        ui.label(
                            RichText::new(format!("ΔE {:+.2}J", drift))
                                .monospace()
                                .size(10.8)
                                .color(if drift.abs() > 1.0 { t.warning } else { t.text_muted }),
                        );
                        ui.label(
                            RichText::new(format!("Etot {:.1}J", e_tot))
                                .monospace()
                                .size(10.8)
                                .strong()
                                .color(t.text_primary),
                        );
                        ui.label(
                            RichText::new(format!("Eel {:.1}J", self.telemetry.total_ep_elastic))
                                .monospace()
                                .size(10.8)
                                .color(t.text_secondary),
                        );
                        ui.label(
                            RichText::new(format!("Ep {:.1}J", self.telemetry.total_ep_grav))
                                .monospace()
                                .size(10.8)
                                .color(t.text_secondary),
                        );
                        ui.label(
                            RichText::new(format!("Ek {:.1}J", self.telemetry.total_ek))
                                .monospace()
                                .size(10.8)
                                .color(t.text_secondary),
                        );
                    });
                });
            });
    }

    fn ui_right_panel(&mut self, ctx: &egui::Context) {
        let t = theme_tokens(self.view.theme);
        egui::SidePanel::right("studio_right")
            .resizable(true)
            .default_width(316.0)
            .min_width(270.0)
            .max_width(440.0)
            .frame(
                egui::Frame::NONE
                    .fill(t.bg_panel)
                    .inner_margin(Margin::symmetric(10, 8)),
            )
            .show(ctx, |ui| {
                // Crisp left edge hairline.
                let panel_rect = ui.max_rect().expand2(EguiVec2::new(10.0, 8.0));
                ui.painter().line_segment(
                    [
                        Pos2::new(panel_rect.left() + 0.5, panel_rect.top()),
                        Pos2::new(panel_rect.left() + 0.5, panel_rect.bottom()),
                    ],
                    Stroke::new(1.0_f32, t.border_subtle),
                );

                let obj_count = self.scene.bodies.len()
                    + self.scene.springs.len()
                    + self.scene.cables.len()
                    + self.scene.belts.len()
                    + self.scene.belt_connectors.len()
                    + self.scene.rods.len()
                    + self.scene.pins.len()
                    + self.scene.forces.len()
                    + self.scene.fluids.len()
                    + self.scene.circuits.len()
                    + self.scene.electric_devices.len();

                // Full-width recessed segmented tab bar.
                let avail_w = ui.available_width();
                let seg_w = ((avail_w - 10.0) / 3.0).max(74.0);
                segmented_group(ui, self.view.theme, |ui| {
                    for (tab, label) in [
                        (RightTab::Inspector, "Inspector".to_string()),
                        (RightTab::Outliner, format!("Outliner ({obj_count})")),
                        (RightTab::Formulas, "Formulas".to_string()),
                    ] {
                        let active = self.right_tab == tab;
                        let fill = if active { t.accent_soft } else { Color32::TRANSPARENT };
                        let stroke = if active {
                            Stroke::new(1.0_f32, t.accent_stroke)
                        } else {
                            Stroke::NONE
                        };
                        let col = if active { t.accent_text } else { t.text_secondary };
                        if ui
                            .add_sized(
                                [seg_w, 24.0],
                                egui::Button::new(RichText::new(label).size(11.3).color(col))
                                    .fill(fill)
                                    .stroke(stroke)
                                    .corner_radius(CornerRadius::same(4)),
                            )
                            .clicked()
                        {
                            self.right_tab = tab;
                        }
                    }
                });
                ui.add_space(8.0);

                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| match self.right_tab {
                        RightTab::Inspector => self.ui_inspector_tab(ui),
                        RightTab::Outliner => self.ui_outliner_tab(ui),
                        RightTab::Formulas => self.ui_formulas_tab(ui),
                    });
            });
    }

    // -------------------------------------------------------------------------
    // Clean, Uncluttered Phone UI (only activated when smallest screen side < 600dp)
    // -------------------------------------------------------------------------

    fn ui_phone_top_bar(&mut self, ctx: &egui::Context) {
        let screen_w = ctx.screen_rect().width();
        #[cfg(target_arch = "wasm32")]
        let has_update_badge = self.has_android_updater
            && self.android_update.as_ref().is_some_and(|u| {
                matches!(
                    u.state.as_str(),
                    "available" | "downloading" | "ready" | "need_permission"
                )
            });
        #[cfg(not(target_arch = "wasm32"))]
        let has_update_badge = false;

        let in_circuit_lab = self.workspace_tab == WorkspaceTab::CircuitLab;
        let base_reserved = if in_circuit_lab { 236.0 } else { 298.0 };
        let reserved_w = if has_update_badge {
            base_reserved + 34.0
        } else {
            base_reserved
        };
        let preset_w = (screen_w - reserved_w).clamp(56.0, 200.0);

        egui::TopBottomPanel::top("phone_header")
            .frame(
                egui::Frame::side_top_panel(&ctx.style())
                    .inner_margin(Margin::symmetric(8, 6)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 5.0;

                    let play_fill = if self.running {
                        Color32::from_rgb(217, 119, 6)
                    } else {
                        Color32::from_rgb(22, 163, 74)
                    };
                    let play_txt = if self.running { "⏸" } else { "▶" };
                    if ui
                        .add_sized(
                            [34.0, 28.0],
                            egui::Button::new(
                                RichText::new(play_txt).color(Color32::WHITE).strong(),
                            )
                            .fill(play_fill),
                        )
                        .clicked()
                    {
                        if !self.running && self.telemetry.sim_time == 0.0 {
                            self.initial_snapshot = self.scene.clone();
                        }
                        self.running = !self.running;
                    }

                    if ui.add_sized([30.0, 28.0], egui::Button::new("⏮")).clicked() {
                        self.reset_sim();
                    }

                    egui::ComboBox::from_id_salt("phone_preset_combo")
                        .width(preset_w)
                        .truncate()
                        .selected_text(&self.scene.name)
                        .show_ui(ui, |ui| {
                            for &preset in PresetId::ALL {
                                if ui
                                    .selectable_label(
                                        self.scene.name == preset.title(),
                                        preset.title(),
                                    )
                                    .clicked()
                                {
                                    self.load_scene(build_preset(preset));
                                }
                            }
                        });

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;

                        let tab_lbl = if in_circuit_lab { "⚙ Sim" } else { "⚡ Lab" };
                        if ui
                            .add_sized(
                                [if in_circuit_lab { 54.0 } else { 46.0 }, 28.0],
                                egui::Button::new(RichText::new(tab_lbl).size(12.0)),
                            )
                            .clicked()
                        {
                            self.workspace_tab = if self.workspace_tab == WorkspaceTab::Physics {
                                WorkspaceTab::CircuitLab
                            } else {
                                WorkspaceTab::Physics
                            };
                        }

                        let menu_btn = egui::Button::new(RichText::new("Menu").size(12.0))
                            .selected(self.phone_menu_open);
                        if ui.add_sized([44.0, 28.0], menu_btn).clicked() {
                            self.phone_menu_open = !self.phone_menu_open;
                            if self.phone_menu_open {
                                self.phone_view_open = false;
                            }
                        }

                        if !in_circuit_lab {
                            let panel_btn = egui::Button::new(RichText::new("Edit").size(12.0))
                                .selected(self.phone_panel_open);
                            if ui.add_sized([38.0, 28.0], panel_btn).clicked() {
                                self.phone_panel_open = !self.phone_panel_open;
                            }

                            let view_btn = egui::Button::new(RichText::new("View").size(12.0))
                                .selected(self.phone_view_open);
                            if ui.add_sized([40.0, 28.0], view_btn).clicked() {
                                self.phone_view_open = !self.phone_view_open;
                                if self.phone_view_open {
                                    self.phone_menu_open = false;
                                }
                            }
                        }

                        if has_update_badge {
                            let upd_btn = egui::Button::new(
                                RichText::new("⬇").color(Color32::WHITE).strong(),
                            )
                            .fill(Color32::from_rgb(234, 88, 12));
                            if ui.add_sized([28.0, 28.0], upd_btn).clicked() {
                                self.show_about = true;
                            }
                        }
                    });
                });
            });
    }

    fn ui_phone_tool_bar(&mut self, ctx: &egui::Context) {
        let is_dark = self.view.theme.is_dark();

        // Bottom thumb-scrollable horizontal tool bar.
        egui::TopBottomPanel::bottom("phone_tool_bar")
            .frame(
                egui::Frame::side_top_panel(&ctx.style())
                    .inner_margin(Margin::symmetric(6, 5)),
            )
            .show(ctx, |ui| {
                egui::ScrollArea::horizontal()
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 5.0;
                            for &(tool, label, _key, icon) in Tool::ALL {
                                if matches!(tool, Tool::Box | Tool::Spring) {
                                    ui.separator();
                                }
                                let active = self.tool == tool;
                                let size = EguiVec2::new(48.0, 44.0);
                                let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
                                let bg = if active {
                                    Color32::from_rgb(37, 99, 235)
                                } else {
                                    Color32::TRANSPARENT
                                };
                                let stroke = if active {
                                    Stroke::new(1.4_f32, Color32::from_rgb(147, 197, 253))
                                } else {
                                    Stroke::NONE
                                };
                                ui.painter().rect(
                                    rect,
                                    CornerRadius::same(8),
                                    bg,
                                    stroke,
                                    egui::StrokeKind::Inside,
                                );
                                let icon_col = if active {
                                    Color32::WHITE
                                } else if is_dark {
                                    Color32::from_rgb(214, 226, 242)
                                } else {
                                    Color32::from_rgb(36, 48, 66)
                                };
                                let icon_rect = Rect::from_center_size(
                                    Pos2::new(rect.center().x, rect.top() + 15.0),
                                    EguiVec2::new(22.0, 22.0),
                                );
                                paint_tool_icon(ui.painter(), icon_rect, icon, icon_col);
                                ui.painter().text(
                                    Pos2::new(rect.center().x, rect.bottom() - 7.0),
                                    egui::Align2::CENTER_CENTER,
                                    label,
                                    FontId::proportional(9.5),
                                    icon_col,
                                );
                                if resp.clicked() {
                                    self.tool = tool;
                                    self.drag = DragState::None;
                                    self.phone_view_open = false;
                                    self.phone_menu_open = false;
                                }
                            }
                        });
                    });
            });

        // Contextual single-row sub-strip ONLY when Polygon, Cogwheel, Wheel, Electric, Block, or Ball tool is active.
        let show_density =
            matches!(self.tool, Tool::Box | Tool::Circle | Tool::Cogwheel | Tool::Wheel)
                || (matches!(self.tool, Tool::Polygon) && !self.poly_static);
        if matches!(
            self.tool,
            Tool::Seesaw | Tool::Polygon | Tool::Cogwheel | Tool::Wheel | Tool::Electric | Tool::Belt
        ) || show_density
        {
            egui::TopBottomPanel::bottom("phone_tool_opts")
                .frame(
                    egui::Frame::side_top_panel(&ctx.style())
                        .inner_margin(Margin::symmetric(8, 4)),
                )
                .show(ctx, |ui| {
                    egui::ScrollArea::horizontal()
                        .auto_shrink([false, true])
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 5.0;
                                if matches!(self.tool, Tool::Seesaw) {
                                    ui.label(RichText::new("Pivot:").weak().size(11.5));
                                    for (lbl, ratio) in [
                                        ("Center 1:1", 0.0_f64),
                                        ("Lever 2:1", 1.0 / 6.0),
                                        ("Lever 3:1", 0.25),
                                    ] {
                                        let active = (self.seesaw_pivot_ratio - ratio).abs() < 0.01;
                                        if ui.selectable_label(active, lbl).clicked() {
                                            self.seesaw_pivot_ratio = ratio;
                                        }
                                    }
                                    ui.separator();
                                    ui.label(RichText::new("H:").weak().size(11.5));
                                    ui.add(
                                        egui::DragValue::new(&mut self.seesaw_fulcrum_height)
                                            .speed(0.05)
                                            .range(0.35..=4.0)
                                            .suffix(" m"),
                                    );
                                }
                                if matches!(self.tool, Tool::Belt) {
                                    for mode in [BeltPlaceMode::BeltLoop, BeltPlaceMode::Connector] {
                                        if ui
                                            .selectable_label(self.belt_mode == mode, mode.label())
                                            .clicked()
                                        {
                                            self.belt_mode = mode;
                                            self.drag = DragState::None;
                                        }
                                    }
                                    let node_count = match &self.drag {
                                        DragState::CreateBelt { nodes } => nodes.len(),
                                        _ => 0,
                                    };
                                    if node_count > 0 {
                                        ui.separator();
                                        ui.monospace(format!("{node_count} conn"));
                                        if node_count >= 2 && ui.small_button("✓ Close").clicked() {
                                            if let DragState::CreateBelt { nodes } =
                                                std::mem::replace(&mut self.drag, DragState::None)
                                            {
                                                self.commit_belt_loop(&nodes);
                                            }
                                        }
                                        if ui.small_button("Undo").clicked() {
                                            if let DragState::CreateBelt { ref mut nodes } = self.drag {
                                                nodes.pop();
                                                if nodes.is_empty() {
                                                    self.drag = DragState::None;
                                                }
                                            }
                                        }
                                        if ui.small_button("✕").clicked() {
                                            self.drag = DragState::None;
                                        }
                                    }
                                }
                                if matches!(self.tool, Tool::Electric) {
                                    for mode in [
                                        ElectricPlaceMode::Wire,
                                        ElectricPlaceMode::Dynamo,
                                        ElectricPlaceMode::Motor,
                                        ElectricPlaceMode::Light,
                                        ElectricPlaceMode::Pump,
                                        ElectricPlaceMode::Electromagnet,
                                    ] {
                                        if ui
                                            .selectable_label(self.electric_mode == mode, mode.label())
                                            .clicked()
                                        {
                                            self.electric_mode = mode;
                                            self.drag = DragState::None;
                                        }
                                    }
                                    ui.separator();
                                    if ui.small_button("⚡ Circuit Lab").clicked() {
                                        self.workspace_tab = WorkspaceTab::CircuitLab;
                                    }
                                }
                                if matches!(self.tool, Tool::Cogwheel) {
                                    ui.label(RichText::new("Teeth:").weak().size(11.5));
                                    ui_cogwheel_teeth_stepper(ui, &mut self.cog_teeth);
                                    ui_cogwheel_teeth_presets(
                                        ui,
                                        &mut self.cog_teeth,
                                        &[6, 8, 10, 12, 16, 20, 24],
                                    );
                                    ui.checkbox(&mut self.cog_auto_mesh_teeth, "Auto T");
                                    ui.checkbox(&mut self.cog_pin_axle, "Pin axle");
                                    ui.separator();
                                }
                                if matches!(self.tool, Tool::Wheel) {
                                    ui.label(RichText::new("Grip:").weak().size(11.5));
                                    ui.add(
                                        egui::DragValue::new(&mut self.wheel_grip)
                                            .speed(0.05)
                                            .range(0.0..=2.5),
                                    );
                                    for &(lbl, g) in WHEEL_GRIP_PRESETS {
                                        if ui
                                            .selectable_label((self.wheel_grip - g).abs() < 0.05, lbl)
                                            .clicked()
                                        {
                                            self.wheel_grip = g;
                                        }
                                    }
                                    ui.separator();
                                }
                                if matches!(self.tool, Tool::Polygon) {
                                    ui.selectable_value(&mut self.poly_static, false, "Dynamic");
                                    ui.selectable_value(&mut self.poly_static, true, "Static");
                                    ui.separator();
                                    for (mode, lbl) in [
                                        (PolyDrawMode::FreeDraw, "Free"),
                                        (PolyDrawMode::Regular(3), "3"),
                                        (PolyDrawMode::Regular(5), "5"),
                                        (PolyDrawMode::Regular(6), "6"),
                                        (PolyDrawMode::Regular(8), "8"),
                                        (PolyDrawMode::Star, "Star"),
                                        (PolyDrawMode::LBracket, "L"),
                                    ] {
                                        if ui
                                            .selectable_label(self.poly_mode == mode, lbl)
                                            .clicked()
                                        {
                                            self.poly_mode = mode;
                                            self.drag = DragState::None;
                                        }
                                    }
                                    let pt_count = match &self.drag {
                                        DragState::DrawPolygon { vertices } => vertices.len(),
                                        _ => 0,
                                    };
                                    if pt_count > 0 {
                                        ui.separator();
                                        if pt_count >= 3 && ui.small_button("✓ Done").clicked() {
                                            if let DragState::DrawPolygon { vertices } =
                                                std::mem::replace(&mut self.drag, DragState::None)
                                            {
                                                self.commit_custom_polygon(
                                                    &vertices,
                                                    self.poly_static,
                                                );
                                            }
                                        }
                                        if ui.small_button("Undo").clicked() {
                                            if let DragState::DrawPolygon { ref mut vertices } =
                                                self.drag
                                            {
                                                vertices.pop();
                                                if vertices.is_empty() {
                                                    self.drag = DragState::None;
                                                }
                                            }
                                        }
                                        if ui.small_button("✕").clicked() {
                                            self.drag = DragState::None;
                                        }
                                    }
                                    if !self.poly_static {
                                        ui.separator();
                                    }
                                }
                                if show_density {
                                    ui.label(RichText::new("ρ:").weak().size(11.5));
                                    ui.add(
                                        egui::DragValue::new(
                                            &mut self.scene.settings.default_density,
                                        )
                                        .speed(0.05)
                                        .range(0.02..=2000.0)
                                        .suffix(" kg/m²"),
                                    );
                                    for (lbl, rho) in
                                        [("Wood", 1.25), ("Ice", 2.3), ("Water", 2.5), ("Steel", 7.8)]
                                    {
                                        if ui.small_button(lbl).clicked() {
                                            self.scene.settings.default_density = rho;
                                        }
                                    }
                                }
                            });
                        });
                });
        }
    }

    fn ui_phone_inspector_sheet(&mut self, ctx: &egui::Context) {
        if !self.phone_panel_open {
            return;
        }
        let h = ctx.screen_rect().height();
        let default_h = (h * 0.44).clamp(200.0, 380.0);
        egui::TopBottomPanel::bottom("phone_inspector_sheet")
            .resizable(true)
            .default_height(default_h)
            .min_height(160.0)
            .max_height((h * 0.72).max(240.0))
            .frame(
                egui::Frame::side_top_panel(&ctx.style())
                    .inner_margin(Margin::symmetric(10, 6)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.right_tab, RightTab::Inspector, "Inspector");
                    ui.selectable_value(
                        &mut self.right_tab,
                        RightTab::Outliner,
                        format!(
                            "Outliner ({})",
                            self.scene.bodies.len()
                                + self.scene.springs.len()
                                + self.scene.cables.len()
                                + self.scene.belts.len()
                                + self.scene.belt_connectors.len()
                                + self.scene.rods.len()
                                + self.scene.pins.len()
                                + self.scene.forces.len()
                                + self.scene.fluids.len()
                                + self.scene.circuits.len()
                                + self.scene.electric_devices.len()
                        ),
                    );
                    ui.selectable_value(&mut self.right_tab, RightTab::Formulas, "Formulas");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("✕ Done").clicked() {
                            self.phone_panel_open = false;
                        }
                    });
                });
                ui.separator();
                egui::ScrollArea::vertical().show(ui, |ui| match self.right_tab {
                    RightTab::Inspector => self.ui_inspector_tab(ui),
                    RightTab::Outliner => self.ui_outliner_tab(ui),
                    RightTab::Formulas => self.ui_formulas_tab(ui),
                });
            });
    }

    fn ui_phone_canvas_overlay(&mut self, ctx: &egui::Context, canvas_rect: Rect) {
        let bg = if self.view.theme.is_dark() {
            Color32::from_rgba_unmultiplied(15, 22, 33, 210)
        } else {
            Color32::from_rgba_unmultiplied(255, 255, 255, 226)
        };
        let stroke_col = ctx.style().visuals.widgets.noninteractive.bg_stroke.color;

        // Top-left minimal pill: time + active toast (if any).
        egui::Area::new(egui::Id::new("phone_time_pill"))
            .fixed_pos(canvas_rect.min + EguiVec2::new(8.0, 8.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(bg)
                    .corner_radius(CornerRadius::same(8))
                    .stroke(Stroke::new(1.0_f32, stroke_col))
                    .inner_margin(Margin::symmetric(8, 4))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            ui.monospace(format!("t={:.2}s", self.telemetry.sim_time));
                            if let Some((msg, _)) = &self.status_msg {
                                ui.separator();
                                ui.colored_label(Color32::from_rgb(245, 158, 11), msg);
                            }
                        });
                    });
            });

        // Top-right minimal pill: Fit (+ Undo / Clear Ruler when relevant).
        let right_x = (canvas_rect.max.x - 8.0).max(canvas_rect.min.x + 80.0);
        egui::Area::new(egui::Id::new("phone_quick_pill"))
            .anchor(
                egui::Align2::RIGHT_TOP,
                EguiVec2::new(
                    right_x - ctx.screen_rect().max.x,
                    canvas_rect.min.y + 8.0 - ctx.screen_rect().min.y,
                ),
            )
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(bg)
                    .corner_radius(CornerRadius::same(8))
                    .stroke(Stroke::new(1.0_f32, stroke_col))
                    .inner_margin(Margin::symmetric(6, 3))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            if let Some(Selection::Circuit(cid)) = self.selection {
                                if ui.small_button("✎ Edit Lab").clicked() {
                                    if let Some(cm) = self.scene.circuits.iter().find(|c| c.id == cid) {
                                        self.circuit_lab.load_module_for_edit(cm.id, cm.schematic.clone());
                                        self.workspace_tab = WorkspaceTab::CircuitLab;
                                    }
                                }
                            }
                            if self.selection.is_some()
                                && !self.phone_panel_open
                                && ui.small_button("Edit").clicked()
                            {
                                self.phone_panel_open = true;
                            }
                            if !self.undo_stack.is_empty() && ui.small_button("Undo").clicked() {
                                self.undo();
                            }
                            if self.measurement.is_some() && ui.small_button("✕ Ruler").clicked() {
                                self.measurement = None;
                            }
                            if ui.small_button("Fit").clicked() {
                                self.need_fit = true;
                            }
                        });
                    });
            });
    }

    fn ui_phone_popovers(&mut self, ctx: &egui::Context) {
        if self.phone_view_open {
            let mut close = false;
            let resp = egui::Area::new(egui::Id::new("phone_view_popover"))
                .anchor(egui::Align2::RIGHT_TOP, EguiVec2::new(-8.0, 46.0))
                .order(egui::Order::Foreground)
                .show(ctx, |ui| {
                    egui::Frame::popup(ui.style())
                        .inner_margin(Margin::same(10))
                        .show(ui, |ui| {
                            ui.set_min_width(210.0);
                            ui.horizontal(|ui| {
                                ui.strong("Display & Overlays");
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui.small_button("✕").clicked() {
                                            close = true;
                                        }
                                    },
                                );
                            });
                            ui.separator();
                            egui::Grid::new("phone_view_grid")
                                .num_columns(2)
                                .spacing([8.0, 6.0])
                                .show(ui, |ui| {
                                    ui.checkbox(&mut self.view.show_fbd, "Forces (FBD)");
                                    ui.checkbox(&mut self.view.decompose_gravity, "Weight (Gt / Gn)");
                                    ui.end_row();
                                    ui.checkbox(&mut self.view.show_vel_acc, "v / a vectors");
                                    ui.checkbox(&mut self.view.show_projectiles, "Arcs");
                                    ui.end_row();
                                    ui.checkbox(&mut self.view.show_trails, "Trails");
                                    ui.checkbox(&mut self.view.show_grid, "Grid");
                                    ui.end_row();
                                    ui.checkbox(&mut self.view.snap_to_grid, "Snap");
                                    ui.checkbox(&mut self.show_graphs, "Graphs");
                                    ui.end_row();
                                });
                            ui.add_space(4.0);
                            if ui.button("Fit Scene to Screen").clicked() {
                                self.need_fit = true;
                                close = true;
                            }
                        });
                });
            if close
                || (ctx.input(|i| i.pointer.any_pressed())
                    && !resp.response.contains_pointer()
                    && ctx.input(|i| {
                        i.pointer
                            .interact_pos()
                            .is_some_and(|p| p.y > 46.0)
                    }))
            {
                self.phone_view_open = false;
            }
        }

        if self.phone_menu_open {
            let mut close = false;
            let resp = egui::Area::new(egui::Id::new("phone_menu_popover"))
                .anchor(egui::Align2::RIGHT_TOP, EguiVec2::new(-8.0, 46.0))
                .order(egui::Order::Foreground)
                .show(ctx, |ui| {
                    egui::Frame::popup(ui.style())
                        .inner_margin(Margin::same(10))
                        .show(ui, |ui| {
                            ui.set_min_width(215.0);
                            ui.horizontal(|ui| {
                                ui.strong(format!("Rusted Physics v{CURRENT_VERSION}"));
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui.small_button("✕").clicked() {
                                            close = true;
                                        }
                                    },
                                );
                            });
                            ui.separator();

                            ui.horizontal(|ui| {
                                if ui.button("⏭ Step").clicked() {
                                    if self.telemetry.sim_time == 0.0 {
                                        self.initial_snapshot = self.scene.clone();
                                    }
                                    self.running = false;
                                    step_scene(&mut self.scene, &mut self.telemetry, 1.0 / 60.0);
                                }
                                ui.label("Speed:");
                                egui::ComboBox::from_id_salt("phone_speed_combo")
                                    .width(58.0)
                                    .selected_text(format!("{}x", self.time_scale))
                                    .show_ui(ui, |ui| {
                                        for &spd in &[0.1, 0.25, 0.5, 1.0, 2.0, 4.0] {
                                            ui.selectable_value(
                                                &mut self.time_scale,
                                                spd,
                                                format!("{spd}x"),
                                            );
                                        }
                                    });
                            });

                            ui.horizontal(|ui| {
                                if ui
                                    .add_enabled(
                                        !self.undo_stack.is_empty(),
                                        egui::Button::new("Undo"),
                                    )
                                    .clicked()
                                {
                                    self.undo();
                                }
                                if ui
                                    .add_enabled(
                                        !self.redo_stack.is_empty(),
                                        egui::Button::new("Redo"),
                                    )
                                    .clicked()
                                {
                                    self.redo();
                                }
                            });

                            ui.separator();
                            ui.horizontal_wrapped(|ui| {
                                if ui.button("New").clicked() {
                                    self.load_scene(build_preset(PresetId::BlankCanvas));
                                    close = true;
                                }
                                if ui.button("Open").clicked() {
                                    self.load_dialog();
                                    close = true;
                                }
                                if ui.button("Save").clicked() {
                                    self.save_dialog();
                                    close = true;
                                }
                                if ui.button("SVG").clicked() {
                                    self.export_svg_dialog();
                                    close = true;
                                }
                                if ui.button("CSV").clicked() {
                                    self.export_csv_dialog();
                                    close = true;
                                }
                            });

                            ui.separator();
                            let e_tot = self.telemetry.total_energy();
                            ui.monospace(format!(
                                "Ek={:.1}J  Ep={:.1}J  Etot={:.1}J",
                                self.telemetry.total_ek, self.telemetry.total_ep_grav, e_tot
                            ));

                            ui.separator();
                            ui.horizontal(|ui| {
                                if ui
                                    .button(format!("Theme: {}", self.view.theme.label()))
                                    .clicked()
                                {
                                    self.view.theme = self.view.theme.next();
                                }
                            });
                            ui.horizontal(|ui| {
                                if ui.button("About & Updates").clicked() {
                                    self.show_about = true;
                                    close = true;
                                }
                                if ui.button("Help").clicked() {
                                    self.show_shortcuts = true;
                                    close = true;
                                }
                            });
                        });
                });
            if close
                || (ctx.input(|i| i.pointer.any_pressed())
                    && !resp.response.contains_pointer()
                    && ctx.input(|i| {
                        i.pointer
                            .interact_pos()
                            .is_some_and(|p| p.y > 46.0)
                    }))
            {
                self.phone_menu_open = false;
            }
        }
    }

    fn ui_inspector_tab(&mut self, ui: &mut egui::Ui) {
        let Some(sel) = self.selection else {
            self.ui_world_inspector(ui);
            return;
        };

        let theme = self.view.theme;
        let t = theme_tokens(theme);
        let mut edited = false;
        let mut want_delete = false;
        let mut want_duplicate = false;

        match sel {
            Selection::Body(id) => {
                let mut pulley_add_motor = false;
                let mut pulley_connect_belt = false;
                let weight_decomp = self
                    .scene
                    .body(id)
                    .and_then(|b| body_weight_decomposition(&self.scene, b, &self.telemetry));
                if let Some(b) = self.scene.body_mut(id) {
                    let prev_rho = b.density();
                    let mut shape_resized = false;

                    section_card_with_header(
                        ui,
                        theme,
                        "BODY IDENTITY",
                        |ui| {
                            if ui
                                .small_button("Duplicate")
                                .on_hover_text("Duplicate body (Ctrl+D)")
                                .clicked()
                            {
                                want_duplicate = true;
                            }
                        },
                        |ui| {
                            edited |= ui
                                .add(
                                    egui::TextEdit::singleline(&mut b.label)
                                        .desired_width(ui.available_width()),
                                )
                                .changed();
                            ui.add_space(4.0);
                            ui.horizontal_wrapped(|ui| {
                                edited |= ui.checkbox(&mut b.is_static, "Fixed").changed();
                                if !b.is_static {
                                    edited |= ui.checkbox(&mut b.lock_rotation, "Lock Rot").changed();
                                    edited |= ui
                                        .checkbox(&mut b.lock_density, "Keep ρ")
                                        .on_hover_text(
                                            "Automatically scale mass to keep density constant when resizing shape",
                                        )
                                        .changed();
                                }
                                edited |= ui.checkbox(&mut b.collidable, "Collide").changed();
                            });

                            ui.add_space(4.0);
                            // 1-Click Material Presets (surface friction, restitution & tint).
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing = EguiVec2::new(4.0, 4.0);
                                ui.label(RichText::new("Material").size(10.8).color(t.text_muted));
                                for &mat in MaterialPreset::ALL {
                                    let (ms, mk, e, _) = mat.params();
                                    let active = (b.mu_s - ms).abs() < 0.02
                                        && (b.mu_k - mk).abs() < 0.02
                                        && (b.restitution - e).abs() < 0.02;
                                    if chip_button(ui, theme, active, mat.name())
                                        .on_hover_text(format!(
                                            "Surface: μs={ms:.2}, μk={mk:.2}, e={e:.2}"
                                        ))
                                        .clicked()
                                    {
                                        b.apply_material(mat);
                                        edited = true;
                                    }
                                }
                            });

                            if !b.is_static {
                                ui.add_space(2.0);
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing = EguiVec2::new(4.0, 4.0);
                                    ui.label(RichText::new("Density").size(10.8).color(t.text_muted));
                                    let cur_rho = b.density();
                                    for (name, rho) in [
                                        ("Cork", 0.6),
                                        ("Wood", 1.25),
                                        ("Ice", 2.30),
                                        ("Water", 2.50),
                                        ("Brick", 4.50),
                                        ("Steel", 7.80),
                                    ] {
                                        let active = (cur_rho - rho).abs() < 0.05;
                                        if chip_button(ui, theme, active, name)
                                            .on_hover_text(format!(
                                                "Set ρ = {rho:.2} kg/m² (mass = ρ × area)"
                                            ))
                                            .clicked()
                                        {
                                            b.set_density(rho);
                                            edited = true;
                                        }
                                    }
                                });
                            }
                        },
                    );
                    ui.add_space(8.0);

                    egui::Grid::new("body_props")
                        .num_columns(2)
                        .spacing([10.0, 5.0])
                        .min_col_width(114.0)
                        .show(ui, |ui| {
                            if !b.is_static {
                                ui.label("Mass m (kg)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut b.mass)
                                            .speed(0.1)
                                            .range(0.01..=10000.0),
                                    )
                                    .changed();
                                ui.end_row();

                                let mut rho = b.density();
                                ui.label("Density ρ (kg/m²)");
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut rho)
                                            .speed(0.05)
                                            .range(0.01..=2000.0),
                                    )
                                    .on_hover_text("2D area density m / A (water tank default = 2.5 kg/m²)")
                                    .changed()
                                {
                                    b.set_density(rho);
                                    edited = true;
                                }
                                ui.end_row();
                            }
                            ui.label("Area A (m²)");
                            ui.monospace(format!("{:.3}", b.area()));
                            ui.end_row();
                            ui.label("Position X (m)");
                            edited |= ui.add(egui::DragValue::new(&mut b.pos.x).speed(0.05)).changed();
                            ui.end_row();

                            ui.label("Position Y (m)");
                            edited |= ui.add(egui::DragValue::new(&mut b.pos.y).speed(0.05)).changed();
                            ui.end_row();

                            let mut deg = b.angle.to_degrees();
                            ui.label("Angle θ (°)");
                            if ui.add(egui::DragValue::new(&mut deg).speed(1.0)).changed() {
                                b.angle = deg.to_radians();
                                edited = true;
                            }
                            ui.end_row();

                            if !b.is_static {
                                ui.label("Velocity vx (m/s)");
                                edited |= ui.add(egui::DragValue::new(&mut b.vel.x).speed(0.1)).changed();
                                ui.end_row();
                                ui.label("Velocity vy (m/s)");
                                edited |= ui.add(egui::DragValue::new(&mut b.vel.y).speed(0.1)).changed();
                                ui.end_row();
                                ui.label("Spin ω (rad/s)");
                                edited |= ui.add(egui::DragValue::new(&mut b.omega).speed(0.1)).changed();
                                ui.end_row();
                            }

                            ui.label("Static μs");
                            if ui
                                .add(
                                    egui::DragValue::new(&mut b.mu_s)
                                        .speed(0.01)
                                        .range(0.0..=2.5),
                                )
                                .changed()
                            {
                                if let Shape::Wheel { grip, .. } = &mut b.shape {
                                    *grip = b.mu_s.clamp(0.0, 2.5);
                                }
                                edited = true;
                            }
                            ui.end_row();
                            ui.label("Kinetic μk");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut b.mu_k)
                                        .speed(0.01)
                                        .range(0.0..=2.5),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Restitution e");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut b.restitution)
                                        .speed(0.01)
                                        .range(0.0..=1.0),
                                )
                                .changed();
                            ui.end_row();

                            match &mut b.shape {
                                Shape::Box { width, height } => {
                                    ui.label("Width (m)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(width)
                                                .speed(0.05)
                                                .range(0.15..=40.0),
                                        )
                                        .changed()
                                    {
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                    ui.label("Height (m)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(height)
                                                .speed(0.05)
                                                .range(0.15..=40.0),
                                        )
                                        .changed()
                                    {
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                }
                                Shape::Circle { radius } | Shape::Pulley { radius } => {
                                    ui.label("Radius (m)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(radius)
                                                .speed(0.03)
                                                .range(0.1..=10.0),
                                        )
                                        .changed()
                                    {
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                }
                                Shape::Ramp { base, height, flip } => {
                                    ui.label("Base (m)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(base)
                                                .speed(0.1)
                                                .range(0.4..=30.0),
                                        )
                                        .changed()
                                    {
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                    ui.label("Height (m)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(height)
                                                .speed(0.1)
                                                .range(0.2..=20.0),
                                        )
                                        .changed()
                                    {
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                    let mut alpha = height.atan2(*base).to_degrees();
                                    ui.label("Slope α (°)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut alpha)
                                                .speed(0.5)
                                                .range(5.0..=80.0),
                                        )
                                        .changed()
                                    {
                                        *height = *base * alpha.to_radians().tan();
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                    ui.label("Flip Slope");
                                    edited |= ui.checkbox(flip, "").changed();
                                    ui.end_row();
                                }
                                Shape::Polygon { .. } => {}
                                Shape::Cogwheel {
                                    radius,
                                    teeth,
                                    tooth_depth,
                                } => {
                                    ui.label("Pitch R (m)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(radius)
                                                .speed(0.03)
                                                .range(0.15..=10.0),
                                        )
                                        .changed()
                                    {
                                        *tooth_depth = tooth_depth.clamp(0.04 * *radius, 0.65 * *radius);
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                    ui.label("Teeth");
                                    ui.horizontal(|ui| {
                                        if ui_cogwheel_teeth_stepper(ui, teeth) {
                                            *tooth_depth =
                                                default_cogwheel_tooth_depth(*radius, *teeth);
                                            edited = true;
                                            shape_resized = true;
                                        }
                                    });
                                    ui.end_row();
                                    ui.label("Teeth Slider");
                                    if ui
                                        .add(egui::Slider::new(
                                            teeth,
                                            MIN_COGWHEEL_TEETH..=MAX_COGWHEEL_TEETH,
                                        ))
                                        .changed()
                                    {
                                        *tooth_depth = default_cogwheel_tooth_depth(*radius, *teeth);
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                    ui.label("Tooth Depth");
                                    ui.horizontal(|ui| {
                                        if ui
                                            .add(
                                                egui::DragValue::new(tooth_depth)
                                                    .speed(0.01)
                                                    .range((0.04 * *radius)..=(0.65 * *radius))
                                                    .suffix(" m"),
                                            )
                                            .changed()
                                        {
                                            edited = true;
                                            shape_resized = true;
                                        }
                                        if ui
                                            .small_button("Auto")
                                            .on_hover_text("Reset tooth height to standard spur-gear module")
                                            .clicked()
                                        {
                                            *tooth_depth =
                                                default_cogwheel_tooth_depth(*radius, *teeth);
                                            edited = true;
                                            shape_resized = true;
                                        }
                                    });
                                    ui.end_row();
                                }
                                Shape::Wheel { radius, grip } => {
                                    ui.label("Radius (m)");
                                    if ui
                                        .add(
                                            egui::DragValue::new(radius)
                                                .speed(0.03)
                                                .range(0.1..=10.0),
                                        )
                                        .changed()
                                    {
                                        edited = true;
                                        shape_resized = true;
                                    }
                                    ui.end_row();
                                    ui.label("Tire Grip");
                                    if ui
                                        .add(
                                            egui::Slider::new(grip, 0.0..=2.5)
                                                .step_by(0.05)
                                                .fixed_decimals(2),
                                        )
                                        .changed()
                                    {
                                        let (ms, mk) = wheel_friction_from_grip(*grip);
                                        b.mu_s = ms;
                                        b.mu_k = mk;
                                        edited = true;
                                    }
                                    ui.end_row();
                                }
                            }
                        });

                    if let Shape::Wheel { grip, .. } = b.shape {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Grip:").weak().size(11.0));
                            for &(lbl, g) in WHEEL_GRIP_PRESETS {
                                if ui
                                    .selectable_label((grip - g).abs() < 0.05, lbl)
                                    .clicked()
                                {
                                    b.set_wheel_grip(g);
                                    edited = true;
                                }
                            }
                        });
                    }
                    if let Shape::Cogwheel {
                        radius,
                        teeth,
                        tooth_depth,
                    } = &mut b.shape
                    {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Teeth:").weak().size(11.0));
                            if ui_cogwheel_teeth_presets(ui, teeth, COGWHEEL_TEETH_PRESETS) {
                                *tooth_depth = default_cogwheel_tooth_depth(*radius, *teeth);
                                edited = true;
                                shape_resized = true;
                            }
                        });
                    }

                    if matches!(b.shape, Shape::Box { .. } | Shape::Ramp { .. })
                        && ui
                            .small_button("✎ Convert to Custom Polygon")
                            .on_hover_text("Turn this shape into an editable custom polygon")
                            .clicked()
                    {
                        if let Some(local) = b.shape.local_polygon() {
                            b.shape = Shape::Polygon { vertices: local };
                            edited = true;
                        }
                    }

                    if let Shape::Polygon { vertices } = &mut b.shape {
                        ui.separator();
                        let parts = crate::model::decompose_convex_ccw(vertices);
                        let is_conv = polygon_is_convex(vertices);
                        ui.horizontal(|ui| {
                            ui.strong(format!("Polygon ({} pts)", vertices.len()));
                            ui.label(
                                RichText::new(if is_conv {
                                    "Convex".to_string()
                                } else {
                                    format!("Concave · {} parts", parts.len())
                                })
                                .weak()
                                .size(11.0),
                            );
                        });
                        ui.horizontal_wrapped(|ui| {
                            if ui.small_button("Scale -10%").clicked() {
                                for v in vertices.iter_mut() {
                                    *v = *v * 0.9;
                                }
                                edited = true;
                                shape_resized = true;
                            }
                            if ui.small_button("Scale +10%").clicked() {
                                for v in vertices.iter_mut() {
                                    *v = *v * 1.1;
                                }
                                edited = true;
                                shape_resized = true;
                            }
                            if ui
                                .small_button("+ Split Edge")
                                .on_hover_text("Insert midpoint vertex along longest edge")
                                .clicked()
                                && vertices.len() < 48
                            {
                                let n = vertices.len();
                                let mut best_i = 0;
                                let mut best_d = -1.0;
                                for i in 0..n {
                                    let d = vertices[i].distance(vertices[(i + 1) % n]);
                                    if d > best_d {
                                        best_d = d;
                                        best_i = i;
                                    }
                                }
                                let mid = (vertices[best_i] + vertices[(best_i + 1) % n]) * 0.5;
                                vertices.insert(best_i + 1, mid);
                                edited = true;
                            }
                            if ui
                                .small_button("Re-center CoM")
                                .on_hover_text("Normalize CCW winding and align origin with Center of Mass")
                                .clicked()
                            {
                                let world_v: Vec<Vec2> = vertices
                                    .iter()
                                    .map(|&v| b.pos + v.rotate(b.angle))
                                    .collect();
                                if let Some((local_ccw, centroid, _)) =
                                    normalize_polygon_ccw_and_centroid(&world_v)
                                {
                                    b.pos = centroid;
                                    *vertices = local_ccw
                                        .into_iter()
                                        .map(|v| v.rotate_inv(b.angle))
                                        .collect();
                                    edited = true;
                                }
                            }
                        });
                        let mut del_idx = None;
                        egui::ScrollArea::vertical()
                            .id_salt("poly_verts_scroll")
                            .max_height(135.0)
                            .show(ui, |ui| {
                                egui::Grid::new("poly_verts_grid")
                                    .num_columns(4)
                                    .striped(true)
                                    .show(ui, |ui| {
                                        let can_del = vertices.len() > 3;
                                        for (vi, v) in vertices.iter_mut().enumerate() {
                                            ui.monospace(format!("v{vi}"));
                                            if ui
                                                .add(egui::DragValue::new(&mut v.x).speed(0.05))
                                                .changed()
                                            {
                                                edited = true;
                                                shape_resized = true;
                                            }
                                            if ui
                                                .add(egui::DragValue::new(&mut v.y).speed(0.05))
                                                .changed()
                                            {
                                                edited = true;
                                                shape_resized = true;
                                            }
                                            if can_del && ui.small_button("✕").clicked() {
                                                del_idx = Some(vi);
                                            } else {
                                                ui.label("");
                                            }
                                            ui.end_row();
                                        }
                                    });
                            });
                        if let Some(di) = del_idx {
                            vertices.remove(di);
                            edited = true;
                            shape_resized = true;
                        }
                    }

                    if shape_resized && !b.is_static && b.lock_density {
                        b.set_density(prev_rho);
                    }

                    ui.horizontal(|ui| {
                        ui.label("Color");
                        let mut rgb = [
                            b.color[0] as f32 / 255.0,
                            b.color[1] as f32 / 255.0,
                            b.color[2] as f32 / 255.0,
                        ];
                        if ui.color_edit_button_rgb(&mut rgb).changed() {
                            b.color = [
                                (rgb[0] * 255.0) as u8,
                                (rgb[1] * 255.0) as u8,
                                (rgb[2] * 255.0) as u8,
                            ];
                        }
                        if !b.is_static && ui.small_button("Zero v/ω").clicked() {
                            b.vel = Vec2::ZERO;
                            b.omega = 0.0;
                            edited = true;
                        }
                    });

                    if let Some(bt) = self.telemetry.bodies.get(&id) {
                        ui.add_space(8.0);
                        let speed = b.vel.length();
                        section_card(ui, theme, "LIVE FORCES & KINEMATICS", |ui| {
                            egui::Grid::new("body_tel")
                                .num_columns(2)
                                .spacing([10.0, 4.0])
                                .min_col_width(114.0)
                                .show(ui, |ui| {
                                    ui.label(RichText::new("|v|").color(t.text_secondary));
                                    ui.monospace(format!("{speed:.3} m/s"));
                                    ui.end_row();
                                    ui.label(RichText::new("|a|").color(t.text_secondary));
                                    ui.monospace(format!("{:.3} m/s²", bt.accel.length()));
                                    ui.end_row();
                                    ui.label(RichText::new("G (Weight)").color(t.text_secondary));
                                    ui.monospace(format!("{:.2} N", bt.gravity.length()));
                                    ui.end_row();
                                    if let Some(wd) = weight_decomp {
                                        let alpha_deg = wd.alpha_rad.to_degrees();
                                        ui.label(
                                            RichText::new(format!("Gt (sin {alpha_deg:.1}°)"))
                                                .color(t.text_secondary),
                                        );
                                        ui.monospace(format!("{:.2} N", wd.tangential.length()));
                                        ui.end_row();
                                        ui.label(
                                            RichText::new(format!("Gn (cos {alpha_deg:.1}°)"))
                                                .color(t.text_secondary),
                                        );
                                        ui.monospace(format!("{:.2} N", wd.normal.length()));
                                        ui.end_row();
                                    } else if !b.is_static && bt.gravity.length() > 1e-4 {
                                        ui.label(
                                            RichText::new("Gt / Gn (α = 0°)")
                                                .color(t.text_secondary),
                                        );
                                        ui.monospace(format!(
                                            "0.00 / {:.2} N",
                                            bt.gravity.length()
                                        ));
                                        ui.end_row();
                                    }
                                    ui.label(RichText::new("N (Normal)").color(t.text_secondary));
                                    ui.monospace(format!("{:.2} N", bt.normal.length()));
                                    ui.end_row();
                                    ui.label(RichText::new("Ff (Friction)").color(t.text_secondary));
                                    ui.monospace(format!("{:.2} N", bt.friction.length()));
                                    ui.end_row();
                                    ui.label(RichText::new("T (Tension)").color(t.text_secondary));
                                    ui.monospace(format!("{:.2} N", bt.tension.length()));
                                    ui.end_row();
                                    ui.label(RichText::new("Fe (Spring)").color(t.text_secondary));
                                    ui.monospace(format!("{:.2} N", bt.elastic.length()));
                                    ui.end_row();
                                    if bt.buoyancy.length() > 1e-3 {
                                        ui.label(
                                            RichText::new("FA (Buoyancy)")
                                                .color(t.text_secondary),
                                        );
                                        ui.monospace(format!("{:.2} N", bt.buoyancy.length()));
                                        ui.end_row();
                                    }
                                    ui.label(RichText::new("F (Applied)").color(t.text_secondary));
                                    ui.monospace(format!("{:.2} N", bt.applied.length()));
                                    ui.end_row();
                                    ui.label(RichText::new("F_net").strong());
                                    ui.label(
                                        RichText::new(format!("{:.2} N", bt.net.length()))
                                            .monospace()
                                            .strong(),
                                    );
                                    ui.end_row();
                                    ui.label(RichText::new("Ek / Ep").color(t.text_secondary));
                                    ui.monospace(format!(
                                        "{:.2} / {:.2} J",
                                        bt.kinetic_energy, bt.potential_energy
                                    ));
                                    ui.end_row();
                                });
                            if !b.is_static {
                                ui.add_space(4.0);
                                ui.checkbox(
                                    &mut self.view.decompose_gravity,
                                    "Show Weight Decomposition (Gt / Gn)",
                                );
                            }
                        });
                    }

                    if matches!(b.shape, Shape::Pulley { .. }) {
                        ui.add_space(8.0);
                        section_card(ui, theme, "ELEVATOR / PULLEY DRIVE", |ui| {
                            ui.horizontal_wrapped(|ui| {
                                if ui
                                    .button("Add / Edit Motor")
                                    .on_hover_text(
                                        "Unlock pulley rotation, attach center axle motor, and select it",
                                    )
                                    .clicked()
                                {
                                    pulley_add_motor = true;
                                }
                                if ui
                                    .button("Connect Belt")
                                    .on_hover_text(
                                        "Unlock pulley rotation, mount Belt Connector, and start a Belt circuit",
                                    )
                                    .clicked()
                                {
                                    pulley_connect_belt = true;
                                }
                            });
                        });
                    }

                    ui.add_space(8.0);
                    if ui
                        .add(
                            egui::Button::new(RichText::new("Delete Body").color(t.danger))
                                .fill(t.danger_soft)
                                .stroke(Stroke::new(1.0_f32, t.danger_stroke))
                                .min_size(EguiVec2::new(ui.available_width(), 26.0)),
                        )
                        .clicked()
                    {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
                if pulley_add_motor {
                    self.push_undo();
                    if let Some(pid) = self.scene.ensure_pulley_rotatable(id) {
                        if let Some(pin) = self.scene.pins.iter_mut().find(|p| p.id == pid) {
                            if !pin.motor_enabled {
                                pin.motor_enabled = true;
                                pin.motor_speed = 3.0;
                                pin.max_motor_torque = 80.0;
                            }
                        }
                        self.selection = Some(Selection::Pin(pid));
                        self.commit_edit();
                        self.set_status("Pulley motor ready — adjust speed & torque for elevator lift");
                    }
                } else if pulley_connect_belt {
                    self.push_undo();
                    self.scene.ensure_pulley_rotatable(id);
                    let existing_bc = self
                        .scene
                        .belt_connectors
                        .iter()
                        .find(|bc| bc.body_id == Some(id) && bc.local_offset.length() < 0.15)
                        .map(|bc| bc.id);
                    let cid = if let Some(eid) = existing_bc {
                        eid
                    } else if let Some(b_snap) = self.scene.body(id).cloned() {
                        let new_id = self.scene.alloc_id();
                        let label = format!("BC{}", self.scene.belt_connectors.len() + 1);
                        self.scene
                            .belt_connectors
                            .push(BeltConnector::new_on_body(new_id, label, &b_snap, Vec2::ZERO));
                        new_id
                    } else {
                        0
                    };
                    if cid != 0 {
                        self.commit_edit();
                        self.tool = Tool::Belt;
                        self.belt_mode = BeltPlaceMode::BeltLoop;
                        self.drag = DragState::CreateBelt { nodes: vec![cid] };
                        self.set_status("Click another cogwheel, wheel, or pulley to complete elevator belt");
                    }
                }
            }
            Selection::Spring(id) => {
                if let Some(s) = self.scene.springs.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("Spring (Resort): {}", s.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut s.label).changed();
                    egui::Grid::new("spring_props")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            ui.label("Stiffness k (N/m)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut s.k)
                                        .speed(0.5)
                                        .range(0.1..=5000.0),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Rest length L0 (m)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut s.rest_length)
                                        .speed(0.05)
                                        .range(0.05..=30.0),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Damping c (N·s/m)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut s.damping)
                                        .speed(0.05)
                                        .range(0.0..=200.0),
                                )
                                .changed();
                            ui.end_row();
                        });
                    edited |= ui
                        .checkbox(&mut s.tension_only, "Tension-only (Elastic cord)")
                        .changed();
                    if let Some(st) = self.telemetry.springs.get(&id) {
                        if ui.button("Set L0 = Current Length").clicked() {
                            s.rest_length = st.current_length;
                            edited = true;
                        }
                        ui.separator();
                        ui.monospace(format!("L  = {:.3} m", st.current_length));
                        ui.monospace(format!("Δx = {:+.3} m", st.extension));
                        ui.monospace(format!("Fe = {:.2} N", st.force_mag));
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Spring").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
            }
            Selection::Cable(id) => {
                let cur_len = self.telemetry.cables.get(&id).map(|c| c.current_length);
                let tension = self
                    .telemetry
                    .cables
                    .get(&id)
                    .map(|c| (c.tension, c.is_taut));
                if let Some(c) = self.scene.cables.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("Cable: {}", c.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut c.label).changed();
                    egui::Grid::new("cable_props")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            ui.label("Max Length L (m)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut c.length)
                                        .speed(0.05)
                                        .range(0.1..=60.0),
                                )
                                .changed();
                            ui.end_row();
                        });
                    if let Some(cl) = cur_len {
                        if ui.button("Tighten L = Current Length").clicked() {
                            c.length = cl;
                            edited = true;
                        }
                    }
                    if !c.pulleys.is_empty() {
                        ui.separator();
                        ui.strong("Routed Pulleys");
                        for (idx, pw) in c.pulleys.iter_mut().enumerate() {
                            ui.horizontal(|ui| {
                                ui.label(format!(
                                    "#{} ({})",
                                    idx + 1,
                                    if pw.side > 0.0 { "CCW" } else { "CW" }
                                ));
                                if ui.button("Flip Wrap").clicked() {
                                    pw.side = -pw.side;
                                    pw.wrapped = true;
                                    edited = true;
                                }
                            });
                        }
                    }
                    if let Some((t, taut)) = tension {
                        ui.separator();
                        ui.monospace(format!("State: {}", if taut { "TAUT" } else { "SLACK" }));
                        ui.monospace(format!("Tension T = {t:.2} N"));
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Cable").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
            }
            Selection::BeltConnector(id) => {
                let host_info: Option<(String, f64)> = self
                    .scene
                    .belt_connector(id)
                    .and_then(|bc| bc.body_id)
                    .and_then(|bid| self.scene.body(bid))
                    .map(|b| (b.label.clone(), BeltConnector::default_radius_for_body(b)));
                let mut start_belt = false;
                if let Some(bc) = self.scene.belt_connector_mut(id) {
                    ui.heading(format!("Belt Connector: {}", bc.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut bc.label).changed();
                    if let Some((ref host_lbl, def_r)) = host_info {
                        ui.label(RichText::new(format!("Mounted on: {host_lbl}")).weak());
                        egui::Grid::new("belt_conn_props")
                            .num_columns(2)
                            .striped(true)
                            .show(ui, |ui| {
                                ui.label("Sheave Radius R (m)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut bc.radius)
                                            .speed(0.02)
                                            .range(0.12..=2.5),
                                    )
                                    .changed();
                                ui.end_row();
                            });
                        if ui.button("Match Host Body Radius").clicked() {
                            bc.radius = def_r;
                            edited = true;
                        }
                    } else {
                        ui.label(RichText::new("Freestanding Idler Sheave").weak());
                        egui::Grid::new("belt_conn_props")
                            .num_columns(2)
                            .striped(true)
                            .show(ui, |ui| {
                                ui.label("Sheave Radius R (m)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut bc.radius)
                                            .speed(0.02)
                                            .range(0.12..=2.5),
                                    )
                                    .changed();
                                ui.end_row();
                                ui.label("X (m)");
                                edited |= ui.add(egui::DragValue::new(&mut bc.pos.x).speed(0.05)).changed();
                                ui.end_row();
                                ui.label("Y (m)");
                                edited |= ui.add(egui::DragValue::new(&mut bc.pos.y).speed(0.05)).changed();
                                ui.end_row();
                            });
                    }
                    ui.separator();
                    if ui.button("➕ Start Belt Circuit Here").clicked() {
                        start_belt = true;
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Connector").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
                if start_belt {
                    self.tool = Tool::Belt;
                    self.belt_mode = BeltPlaceMode::BeltLoop;
                    self.drag = DragState::CreateBelt { nodes: vec![id] };
                    self.set_status("Click more connectors, cogwheels, pulleys, or wheels to form belt circuit");
                }
            }
            Selection::Belt(id) => {
                let btel = self.telemetry.belts.get(&id).cloned();
                let node_labels: Vec<String> = self
                    .scene
                    .belt(id)
                    .map(|belt| {
                        belt.nodes
                            .iter()
                            .map(|n| {
                                self.scene
                                    .belt_connector(n.connector_id)
                                    .map(|bc| {
                                        if let Some(host) =
                                            bc.body_id.and_then(|bid| self.scene.body(bid))
                                        {
                                            format!("{} ({})", bc.label, host.label)
                                        } else {
                                            format!("{} (Idler)", bc.label)
                                        }
                                    })
                                    .unwrap_or_else(|| format!("#{}", n.connector_id))
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                if let Some(belt) = self.scene.belt_mut(id) {
                    ui.heading(format!("Belt: {}", belt.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut belt.label).changed();
                    egui::Grid::new("belt_props")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            ui.label("Belt Grip");
                            edited |= ui
                                .add(
                                    egui::Slider::new(&mut belt.grip, 0.05..=1.0)
                                        .fixed_decimals(2),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Max Force (N)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut belt.max_force)
                                        .speed(5.0)
                                        .range(5.0..=5000.0),
                                )
                                .changed();
                            ui.end_row();
                        });
                    ui.separator();
                    ui.strong(format!("Circuit Connectors ({})", belt.nodes.len()));
                    let can_remove = belt.nodes.len() > 2;
                    let mut remove_idx = None;
                    for (idx, node) in belt.nodes.iter_mut().enumerate() {
                        let lbl = node_labels.get(idx).map(String::as_str).unwrap_or("?");
                        ui.horizontal(|ui| {
                            ui.label(format!(
                                "{}. {} ({})",
                                idx + 1,
                                lbl,
                                if node.side >= 0.0 { "CCW" } else { "CW" }
                            ));
                            if ui
                                .small_button("↻ Flip")
                                .on_hover_text("Flip wrap direction (cross belt / backside tensioner)")
                                .clicked()
                            {
                                node.side = -node.side;
                                edited = true;
                            }
                            if can_remove && ui.small_button("✕").clicked() {
                                remove_idx = Some(idx);
                            }
                        });
                    }
                    if let Some(ri) = remove_idx {
                        belt.nodes.remove(ri);
                        edited = true;
                    }
                    if let Some(bt) = btel {
                        ui.separator();
                        ui.monospace(format!("Length L = {:.2} m", bt.current_length));
                        ui.monospace(format!("Belt Speed v = {:+.2} m/s", bt.belt_speed));
                        ui.monospace(format!("Transmitted F = {:.1} N", bt.tension));
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Belt").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
            }
            Selection::Rod(id) => {
                if let Some(r) = self.scene.rods.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("Rigid Rod: {}", r.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut r.label).changed();
                    ui.horizontal(|ui| {
                        ui.label("Length L (m)");
                        edited |= ui
                            .add(
                                egui::DragValue::new(&mut r.length)
                                    .speed(0.05)
                                    .range(0.1..=30.0),
                            )
                            .changed();
                    });
                    if let Some(rt) = self.telemetry.rods.get(&id) {
                        ui.monospace(format!("Axial Force = {:+.2} N", rt.axial_force));
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Rod").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
            }
            Selection::Pin(id) => {
                if let Some(p) = self.scene.pins.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("Pin / Motor: {}", p.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut p.label).changed();
                    ui.separator();
                    ui.strong("Angular Motor");
                    edited |= ui
                        .checkbox(&mut p.motor_enabled, "Enable Angular Motor")
                        .changed();
                    if p.motor_enabled {
                        egui::Grid::new("motor_props")
                            .num_columns(2)
                            .striped(true)
                            .show(ui, |ui| {
                                ui.label("Target ω (rad/s)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut p.motor_speed)
                                            .speed(0.2)
                                            .range(-60.0..=60.0),
                                    )
                                    .changed();
                                ui.end_row();
                                ui.label("Max Torque τ (N·m)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut p.max_motor_torque)
                                            .speed(1.0)
                                            .range(0.0..=2000.0),
                                    )
                                    .changed();
                                ui.end_row();
                            });
                    }
                    if let Some(pt) = self.telemetry.pins.get(&id) {
                        ui.separator();
                        ui.monospace(format!("Reaction |R| = {:.2} N", pt.reaction.length()));
                        if p.motor_enabled {
                            ui.monospace(format!("Motor τ = {:+.2} N·m", pt.motor_torque));
                        }
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Pin").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
            }
            Selection::Force(id) => {
                if let Some(f) = self.scene.forces.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("Applied Force: {}", f.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut f.label).changed();
                    edited |= ui.checkbox(&mut f.enabled, "Enabled").changed();
                    edited |= ui.checkbox(&mut f.local_frame, "Rotate with body").changed();
                    egui::Grid::new("force_props")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            ui.label("Amplitude F0 (N)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut f.magnitude)
                                        .speed(0.5)
                                        .range(0.0..=2000.0),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Angle θ (°)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut f.angle_deg)
                                        .speed(1.0)
                                        .range(-360.0..=360.0),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Frequency f (Hz)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut f.frequency_hz)
                                        .speed(0.05)
                                        .range(0.0..=20.0),
                                )
                                .on_hover_text("0 Hz = constant force; >0 Hz = harmonic F0 cos(2πft + φ)")
                                .changed();
                            ui.end_row();
                            if f.frequency_hz > 1e-6 {
                                ui.label("Phase φ (°)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut f.phase_deg)
                                            .speed(5.0)
                                            .range(-360.0..=360.0),
                                    )
                                    .changed();
                                ui.end_row();
                            }
                        });
                    let rad = f.angle_deg.to_radians();
                    ui.monospace(format!(
                        "Fx = {:.2} N, Fy = {:.2} N",
                        f.magnitude * rad.cos(),
                        f.magnitude * rad.sin()
                    ));
                    ui.separator();
                    if ui.button("🗑 Delete Force").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
            }
            Selection::Fluid(id) => {
                if let Some(fz) = self.scene.fluids.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("Fluid Tank: {}", fz.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut fz.label).changed();
                    ui.horizontal_wrapped(|ui| {
                        ui.label(RichText::new("Liquid:").weak());
                        for (name, rho, drg, col) in [
                            ("Oil", 1.8, 2.8, [234, 179, 8]),
                            ("Water", 2.5, 1.8, [38, 152, 224]),
                            ("Brine", 3.2, 2.1, [14, 165, 233]),
                            ("Mercury", 8.5, 3.5, [148, 163, 184]),
                        ] {
                            if ui.small_button(name).clicked() {
                                fz.label = name.to_string();
                                fz.density = rho;
                                fz.drag = drg;
                                fz.color = col;
                                edited = true;
                            }
                        }
                    });
                    egui::Grid::new("fluid_props")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            ui.label("Density ρ (kg/m²)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut fz.density)
                                        .speed(0.1)
                                        .range(0.1..=30.0),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Fluid Drag");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut fz.drag)
                                        .speed(0.1)
                                        .range(0.0..=20.0),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Center X (m)");
                            edited |= ui
                                .add(egui::DragValue::new(&mut fz.pos.x).speed(0.05))
                                .changed();
                            ui.end_row();
                            ui.label("Center Y (m)");
                            edited |= ui
                                .add(egui::DragValue::new(&mut fz.pos.y).speed(0.05))
                                .changed();
                            ui.end_row();
                            ui.label("Width (m)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut fz.width)
                                        .speed(0.1)
                                        .range(0.5..=40.0),
                                )
                                .changed();
                            ui.end_row();
                            ui.label("Height (m)");
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut fz.height)
                                        .speed(0.1)
                                        .range(0.4..=30.0),
                                )
                                .changed();
                            ui.end_row();
                        });
                    ui.separator();
                    if ui.button("🗑 Delete Fluid Tank").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
            }
            Selection::Circuit(id) => {
                let mut edit_in_lab = false;
                let mut bind_requests: Vec<(u64, Option<CircuitInSource>)> = Vec::new();
                let mut spawn_out_dev: Option<(u64, ElectricDeviceKind)> = None;
                let body_opts: Vec<(u64, String)> = self
                    .scene
                    .bodies
                    .iter()
                    .map(|b| (b.id, b.label.clone()))
                    .collect();
                let dynamo_opts: Vec<(u64, String)> = self
                    .scene
                    .electric_devices
                    .iter()
                    .filter(|d| d.kind == ElectricDeviceKind::Dynamo)
                    .map(|d| (d.id, d.label.clone()))
                    .collect();
                let c_tel = self.telemetry.circuits.get(&id).cloned();

                if let Some(cm) = self.scene.circuits.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("Circuit Box: {}", cm.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut cm.label).changed();
                    if ui.button("⚡ Edit Schematic in Circuit Lab").clicked() {
                        edit_in_lab = true;
                    }
                    ui.separator();

                    // Live switches & sources inside schematic.
                    ui.strong("Schematic Controls");
                    for comp in &mut cm.schematic.components {
                        match &mut comp.kind {
                            CircuitCompKind::Switch { closed } => {
                                let txt = format!(
                                    "Switch {} ({})",
                                    comp.label,
                                    if *closed { "ON" } else { "OFF" }
                                );
                                edited |= ui.checkbox(closed, txt).changed();
                            }
                            CircuitCompKind::SolarPanel { irradiance, .. } => {
                                edited |= ui
                                    .add(
                                        egui::Slider::new(irradiance, 0.0..=1.5)
                                            .text(format!("{} Sun", comp.label)),
                                    )
                                    .changed();
                            }
                            CircuitCompKind::Battery { voltage, soc, .. } => {
                                ui.monospace(format!(
                                    "{}: {:.1}V · SOC {:.0}%",
                                    comp.label,
                                    voltage,
                                    *soc * 100.0
                                ));
                            }
                            _ => {}
                        }
                    }

                    let ins = cm.input_ports();
                    if !ins.is_empty() {
                        ui.separator();
                        ui.strong("Inputs (IN Pins)");
                        for (pid, pname, pmode) in ins {
                            let cur = cm.link_for(pid);
                            let cur_lbl = match cur {
                                None => "Unlinked".to_string(),
                                Some(CircuitInSource::Dynamo(did)) => dynamo_opts
                                    .iter()
                                    .find(|x| x.0 == did)
                                    .map(|x| format!("⚡ Dynamo: {}", x.1))
                                    .unwrap_or_else(|| format!("Dynamo #{did}")),
                                Some(CircuitInSource::BodySpin(bid)) => body_opts
                                    .iter()
                                    .find(|x| x.0 == bid)
                                    .map(|x| format!("Spin: {}", x.1))
                                    .unwrap_or_else(|| format!("Body #{bid}")),
                                Some(CircuitInSource::PinSpin(pid2)) => format!("Pin #{pid2}"),
                                Some(CircuitInSource::LightLevel) => "Workspace Light".to_string(),
                                Some(CircuitInSource::BodyContact(bid)) => body_opts
                                    .iter()
                                    .find(|x| x.0 == bid)
                                    .map(|x| format!("Touch: {}", x.1))
                                    .unwrap_or_else(|| format!("Body #{bid}")),
                            };
                            ui.horizontal(|ui| {
                                ui.label(format!("{pname} ({}):", pmode.label()));
                                egui::ComboBox::from_id_salt(("in_link", id, pid))
                                    .selected_text(cur_lbl)
                                    .show_ui(ui, |ui| {
                                        if ui.selectable_label(cur.is_none(), "Unlinked").clicked() {
                                            bind_requests.push((pid, None));
                                        }
                                        for (did, dlbl) in &dynamo_opts {
                                            let src = CircuitInSource::Dynamo(*did);
                                            if ui
                                                .selectable_label(cur == Some(src), format!("⚡ Dynamo: {dlbl}"))
                                                .clicked()
                                            {
                                                bind_requests.push((pid, Some(src)));
                                            }
                                        }
                                        if ui
                                            .selectable_label(
                                                matches!(cur, Some(CircuitInSource::LightLevel)),
                                                "Workspace Light",
                                            )
                                            .clicked()
                                        {
                                            bind_requests.push((pid, Some(CircuitInSource::LightLevel)));
                                        }
                                        for (bid, blbl) in &body_opts {
                                            let src = if matches!(pmode, crate::circuit::PortInputMode::SwitchGate) {
                                                CircuitInSource::BodyContact(*bid)
                                            } else {
                                                CircuitInSource::BodySpin(*bid)
                                            };
                                            if ui
                                                .selectable_label(cur == Some(src), format!("Body: {blbl}"))
                                                .clicked()
                                            {
                                                bind_requests.push((pid, Some(src)));
                                            }
                                        }
                                    });
                            });
                        }
                    }

                    let outs = cm.output_ports();
                    if !outs.is_empty() {
                        ui.separator();
                        ui.strong("Outputs (OUT Pins)");
                        for (pid, pname) in outs {
                            let reading = c_tel
                                .as_ref()
                                .and_then(|t| t.outputs.iter().find(|o| o.comp_id == pid));
                            let (v, i, p) = reading.map(|o| (o.voltage, o.current, o.power)).unwrap_or((0.0, 0.0, 0.0));
                            ui.monospace(format!("OUT:{pname}  {v:.2}V  {i:.2}A  {p:.1}W"));
                            ui.horizontal_wrapped(|ui| {
                                for (kind, lbl) in [
                                    (ElectricDeviceKind::Light, "+ Lamp"),
                                    (ElectricDeviceKind::Pump, "+ Pump"),
                                    (ElectricDeviceKind::Electromagnet, "+ Magnet"),
                                ] {
                                    if ui.small_button(lbl).clicked() {
                                        spawn_out_dev = Some((pid, kind));
                                    }
                                }
                            });
                        }
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Circuit Box").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }

                if !bind_requests.is_empty() {
                    if let Some(cm) = self.scene.circuits.iter_mut().find(|x| x.id == id) {
                        for (pid, src) in bind_requests {
                            cm.set_link(pid, src);
                        }
                    }
                    edited = true;
                }
                if let Some((out_pid, kind)) = spawn_out_dev {
                    self.push_undo();
                    let box_pos = self
                        .scene
                        .circuits
                        .iter()
                        .find(|x| x.id == id)
                        .map(|c| c.world_center(&self.scene))
                        .unwrap_or(Vec2::ZERO);
                    let dev_id = self.scene.alloc_id();
                    let mut dev = ElectricDevice::new(
                        dev_id,
                        format!("{} {}", kind.short(), self.scene.electric_devices.len() + 1),
                        kind,
                        box_pos + Vec2::new(3.2, 0.0),
                    );
                    dev.source_circuit_id = Some(id);
                    dev.source_port_id = Some(out_pid);
                    self.scene.electric_devices.push(dev);
                    self.selection = Some(Selection::ElectricDevice(dev_id));
                    self.commit_edit();
                }
                if edit_in_lab {
                    if let Some(cm) = self.scene.circuits.iter().find(|x| x.id == id) {
                        self.circuit_lab.load_module_for_edit(cm.id, cm.schematic.clone());
                        self.workspace_tab = WorkspaceTab::CircuitLab;
                    }
                }
            }
            Selection::ElectricDevice(id) => {
                let circuit_ports: Vec<(u64, String, u64, String)> = self
                    .scene
                    .circuits
                    .iter()
                    .flat_map(|cm| {
                        let clbl = cm.label.clone();
                        let cid = cm.id;
                        cm.output_ports()
                            .into_iter()
                            .map(move |(pid, plbl)| (cid, clbl.clone(), pid, plbl))
                    })
                    .collect();
                let circuit_in_ports: Vec<(u64, String, u64, String)> = self
                    .scene
                    .circuits
                    .iter()
                    .flat_map(|cm| {
                        let clbl = cm.label.clone();
                        let cid = cm.id;
                        cm.input_ports()
                            .into_iter()
                            .map(move |(pid, plbl, _)| (cid, clbl.clone(), pid, plbl))
                    })
                    .collect();
                let current_dyn_target: Option<(u64, u64)> = self
                    .scene
                    .circuits
                    .iter()
                    .find_map(|cm| {
                        cm.in_links
                            .iter()
                            .find(|l| l.source == Some(CircuitInSource::Dynamo(id)))
                            .map(|l| (cm.id, l.port_comp_id))
                    });
                let mut set_dyn_target: Option<Option<(u64, u64)>> = None;
                let dtel = self.telemetry.electric_devices.get(&id).cloned();

                if let Some(dev) = self.scene.electric_devices.iter_mut().find(|x| x.id == id) {
                    ui.heading(format!("{}: {}", dev.kind.label(), dev.label));
                    ui.separator();
                    edited |= ui.text_edit_singleline(&mut dev.label).changed();

                    if dev.kind == ElectricDeviceKind::Dynamo {
                        let cur_dst = match current_dyn_target {
                            Some((cid, pid)) => circuit_in_ports
                                .iter()
                                .find(|x| x.0 == cid && x.2 == pid)
                                .map(|x| format!("{} → IN:{}", x.1, x.3))
                                .unwrap_or_else(|| "Unwired".to_string()),
                            None => "Unwired".to_string(),
                        };
                        egui::ComboBox::from_label("Feeds Circuit IN")
                            .selected_text(cur_dst)
                            .show_ui(ui, |ui| {
                                if ui
                                    .selectable_label(current_dyn_target.is_none(), "Unwired")
                                    .clicked()
                                {
                                    set_dyn_target = Some(None);
                                }
                                for (cid, clbl, pid, plbl) in &circuit_in_ports {
                                    let sel_this = current_dyn_target == Some((*cid, *pid));
                                    if ui
                                        .selectable_label(sel_this, format!("{clbl} → IN:{plbl}"))
                                        .clicked()
                                    {
                                        set_dyn_target = Some(Some((*cid, *pid)));
                                    }
                                }
                            });
                    } else {
                        let cur_src = match (dev.source_circuit_id, dev.source_port_id) {
                            (Some(cid), Some(pid)) => circuit_ports
                                .iter()
                                .find(|x| x.0 == cid && x.2 == pid)
                                .map(|x| format!("{} → {}", x.1, x.3))
                                .unwrap_or_else(|| "Unwired".to_string()),
                            _ => "Unwired".to_string(),
                        };
                        egui::ComboBox::from_label("Power Source")
                            .selected_text(cur_src)
                            .show_ui(ui, |ui| {
                                if ui
                                    .selectable_label(dev.source_circuit_id.is_none(), "Unwired")
                                    .clicked()
                                {
                                    dev.source_circuit_id = None;
                                    dev.source_port_id = None;
                                    edited = true;
                                }
                                for (cid, clbl, pid, plbl) in &circuit_ports {
                                    let sel_this =
                                        dev.source_circuit_id == Some(*cid) && dev.source_port_id == Some(*pid);
                                    if ui
                                        .selectable_label(sel_this, format!("{clbl} → OUT:{plbl}"))
                                        .clicked()
                                    {
                                        dev.source_circuit_id = Some(*cid);
                                        dev.source_port_id = Some(*pid);
                                        edited = true;
                                    }
                                }
                            });
                    }

                    egui::Grid::new("elec_dev_props")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            ui.label(if dev.kind == ElectricDeviceKind::Dynamo {
                                "Internal R (Ω)"
                            } else {
                                "Resistance (Ω)"
                            });
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut dev.resistance)
                                        .speed(0.1)
                                        .range(0.1..=200.0),
                                )
                                .changed();
                            ui.end_row();
                            if dev.kind == ElectricDeviceKind::Motor {
                                ui.label("Motor kV (rad/s·V)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut dev.kv)
                                            .speed(0.05)
                                            .range(-6.0..=6.0),
                                    )
                                    .changed();
                                ui.end_row();
                            } else if dev.kind == ElectricDeviceKind::Dynamo {
                                ui.label("Dynamo k_emf (V·s/rad)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut dev.kv)
                                            .speed(0.1)
                                            .range(0.2..=12.0),
                                    )
                                    .changed();
                                ui.end_row();
                            }
                            ui.label(if dev.kind == ElectricDeviceKind::Dynamo {
                                "Max Brake Torque (N·m)"
                            } else {
                                "Strength / Gain"
                            });
                            edited |= ui
                                .add(
                                    egui::DragValue::new(&mut dev.strength)
                                        .speed(0.5)
                                        .range(0.1..=500.0),
                                )
                                .changed();
                            ui.end_row();
                            if matches!(
                                dev.kind,
                                ElectricDeviceKind::Light
                                    | ElectricDeviceKind::Pump
                                    | ElectricDeviceKind::Electromagnet
                            ) {
                                ui.label("Range (m)");
                                edited |= ui
                                    .add(
                                        egui::DragValue::new(&mut dev.range)
                                            .speed(0.1)
                                            .range(0.5..=25.0),
                                    )
                                    .changed();
                                ui.end_row();
                            }
                            if dev.kind == ElectricDeviceKind::Pump {
                                let mut deg = dev.angle.to_degrees();
                                ui.label("Jet Angle (°)");
                                if ui
                                    .add(egui::DragValue::new(&mut deg).speed(2.0).range(-180.0..=180.0))
                                    .changed()
                                {
                                    dev.angle = deg.to_radians();
                                    edited = true;
                                }
                                ui.end_row();
                            }
                        });

                    if let Some(dt) = dtel {
                        ui.separator();
                        ui.monospace(format!("V = {:+.2} V", dt.voltage));
                        ui.monospace(format!("I = {:+.3} A", dt.current));
                        ui.monospace(format!("P = {:.2} W", dt.power));
                    }
                    ui.separator();
                    if ui.button("🗑 Delete Device").clicked() {
                        want_delete = true;
                    }
                } else {
                    self.selection = None;
                }
                if let Some(new_target) = set_dyn_target {
                    for cm in &mut self.scene.circuits {
                        for link in &mut cm.in_links {
                            if link.source == Some(CircuitInSource::Dynamo(id)) {
                                link.source = None;
                            }
                        }
                    }
                    if let Some((cid, pid)) = new_target {
                        if let Some(cm) = self.scene.circuits.iter_mut().find(|c| c.id == cid) {
                            cm.set_link(pid, Some(CircuitInSource::Dynamo(id)));
                        }
                    }
                    edited = true;
                }
            }
        }

        if want_duplicate {
            self.duplicate_selected_body();
        } else if want_delete {
            self.delete_selected();
        } else if edited {
            self.commit_edit();
        }
    }

    fn ui_world_inspector(&mut self, ui: &mut egui::Ui) {
        let theme = self.view.theme;
        let t = theme_tokens(theme);
        let mut edited = false;

        section_card(ui, theme, "SCENE & SOLVER", |ui| {
            egui::Grid::new("world_props")
                .num_columns(2)
                .spacing([10.0, 6.0])
                .min_col_width(116.0)
                .show(ui, |ui| {
                    ui.label(RichText::new("Title").color(t.text_secondary));
                    ui.add(
                        egui::TextEdit::singleline(&mut self.scene.name)
                            .desired_width(ui.available_width()),
                    );
                    ui.end_row();

                    ui.label(RichText::new("Gravity g (m/s²)").color(t.text_secondary));
                    edited |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.settings.gravity)
                                .speed(0.05)
                                .range(0.0..=30.0),
                        )
                        .changed();
                    ui.end_row();

                    ui.label(RichText::new("Air drag (1/s)").color(t.text_secondary));
                    edited |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.settings.air_drag)
                                .speed(0.01)
                                .range(0.0..=5.0),
                        )
                        .changed();
                    ui.end_row();

                    ui.label(RichText::new("Default ρ0 (kg/m²)").color(t.text_secondary));
                    edited |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.settings.default_density)
                                .speed(0.05)
                                .range(0.02..=2000.0),
                        )
                        .on_hover_text(
                            "Area density assigned to newly drawn dynamic shapes (mass = ρ0 × area)",
                        )
                        .changed();
                    ui.end_row();

                    ui.label(RichText::new("Substeps / frame").color(t.text_secondary));
                    edited |= ui
                        .add(egui::DragValue::new(&mut self.scene.settings.substeps).range(8..=128))
                        .changed();
                    ui.end_row();

                    ui.label(RichText::new("Solver iters").color(t.text_secondary));
                    edited |= ui
                        .add(egui::DragValue::new(&mut self.scene.settings.solver_iters).range(2..=20))
                        .changed();
                    ui.end_row();

                    ui.label(RichText::new("Grid snap (m)").color(t.text_secondary));
                    ui.add(
                        egui::DragValue::new(&mut self.view.grid_step)
                            .speed(0.05)
                            .range(0.1..=2.0),
                    );
                    ui.end_row();

                    ui.label(RichText::new("Vector scale").color(t.text_secondary));
                    ui.add(egui::Slider::new(&mut self.view.force_scale, 0.8..=10.0));
                    ui.end_row();
                });

            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = EguiVec2::new(4.0, 4.0);
                ui.label(RichText::new("Gravity").size(10.8).color(t.text_muted));
                for (lbl, g) in [
                    ("Earth", 9.81),
                    ("10", 10.0),
                    ("Mars", 3.71),
                    ("Moon", 1.62),
                    ("0g", 0.0),
                ] {
                    let active = (self.scene.settings.gravity - g).abs() < 0.02;
                    if chip_button(ui, theme, active, lbl)
                        .on_hover_text(format!("Set g = {g:.2} m/s²"))
                        .clicked()
                    {
                        self.scene.settings.gravity = g;
                        edited = true;
                    }
                }
            });

            ui.add_space(2.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = EguiVec2::new(4.0, 4.0);
                ui.label(RichText::new("New ρ0").size(10.8).color(t.text_muted));
                for (lbl, rho) in [
                    ("Wood", 1.25),
                    ("Std 2.0", 2.0),
                    ("Water", 2.5),
                    ("Steel", 7.8),
                ] {
                    let active = (self.scene.settings.default_density - rho).abs() < 0.05;
                    if chip_button(ui, theme, active, lbl)
                        .on_hover_text(format!("Set default density ρ0 = {rho:.2} kg/m²"))
                        .clicked()
                    {
                        self.scene.settings.default_density = rho;
                    }
                }
            });
        });

        ui.add_space(8.0);

        section_card(ui, theme, "DISPLAY & OVERLAYS", |ui| {
            ui.checkbox(&mut self.view.show_fbd_labels, "Numeric Force Labels (N)");
            ui.checkbox(
                &mut self.view.decompose_gravity,
                "Weight Decomposition (Gt, Gn)",
            );
            ui.checkbox(
                &mut self.view.show_projectiles,
                "Projectile Preview Arcs (t = 0)",
            );
        });

        ui.add_space(8.0);

        section_card(ui, theme, "FORCE VECTOR LEGEND", |ui| {
            let legend = [
                ("G", "Weight (mg)", Color32::from_rgb(239, 68, 68)),
                ("Gn", "Weight normal (mg cos α)", Color32::from_rgb(244, 114, 182)),
                ("Gt", "Weight tangential (mg sin α)", Color32::from_rgb(251, 146, 60)),
                ("N", "Normal contact", Color32::from_rgb(34, 197, 94)),
                ("Ff", "Coulomb friction", Color32::from_rgb(245, 158, 11)),
                ("T", "Cable tension", Color32::from_rgb(168, 85, 247)),
                ("Fe", "Hooke spring", Color32::from_rgb(217, 70, 239)),
                ("FA", "Archimedes buoyancy", Color32::from_rgb(56, 189, 248)),
                ("R", "Pin / Rod reaction", Color32::from_rgb(20, 184, 166)),
            ];
            egui::Grid::new("fbd_legend_grid")
                .num_columns(2)
                .spacing([8.0, 4.0])
                .show(ui, |ui| {
                    for (sym, desc, col) in legend {
                        color_tag_badge(ui, sym, col);
                        ui.label(RichText::new(desc).size(11.3).color(t.text_secondary));
                        ui.end_row();
                    }
                });
        });

        if edited {
            self.commit_edit();
        }
    }

    fn ui_outliner_tab(&mut self, ui: &mut egui::Ui) {
        let mut to_select = self.selection;
        let mut del_sel: Option<Selection> = None;
        let mut dup_body: Option<u64> = None;

        if !self.scene.bodies.is_empty() {
            ui.strong("Bodies");
            for b in &self.scene.bodies {
                let s = Selection::Body(b.id);
                ui.horizontal(|ui| {
                    let tag = if b.is_static { "⚓" } else { "●" };
                    if ui
                        .selectable_label(to_select == Some(s), format!("{tag} {}", b.label))
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                        if ui.small_button("⧉").on_hover_text("Duplicate").clicked() {
                            dup_body = Some(b.id);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.fluids.is_empty() {
            ui.strong("Fluids");
            for fz in &self.scene.fluids {
                let s = Selection::Fluid(fz.id);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(to_select == Some(s), format!("≈ {}", fz.label))
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.springs.is_empty() {
            ui.strong("Springs (Resorts)");
            for sp in &self.scene.springs {
                let s = Selection::Spring(sp.id);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(
                            to_select == Some(s),
                            format!("∿ {} (k={:.0})", sp.label, sp.k),
                        )
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.cables.is_empty() {
            ui.strong("Cables");
            for c in &self.scene.cables {
                let s = Selection::Cable(c.id);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(
                            to_select == Some(s),
                            format!("— {} ({:.2}m)", c.label, c.length),
                        )
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.belts.is_empty() {
            ui.strong("Belts");
            for belt in &self.scene.belts {
                let s = Selection::Belt(belt.id);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(
                            to_select == Some(s),
                            format!("➰ {} ({} conn)", belt.label, belt.nodes.len()),
                        )
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.belt_connectors.is_empty() {
            ui.strong("Belt Connectors");
            for bc in &self.scene.belt_connectors {
                let s = Selection::BeltConnector(bc.id);
                let host = bc
                    .body_id
                    .and_then(|bid| self.scene.body(bid))
                    .map(|b| b.label.as_str())
                    .unwrap_or("Idler");
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(
                            to_select == Some(s),
                            format!("◎ {} ({host}, R={:.2}m)", bc.label, bc.radius),
                        )
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.rods.is_empty() {
            ui.strong("Rods");
            for r in &self.scene.rods {
                let s = Selection::Rod(r.id);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(to_select == Some(s), format!("━ {}", r.label))
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.pins.is_empty() {
            ui.strong("Pins & Motors");
            for p in &self.scene.pins {
                let s = Selection::Pin(p.id);
                ui.horizontal(|ui| {
                    let tag = if p.motor_enabled { "⚙" } else { "⊙" };
                    if ui
                        .selectable_label(to_select == Some(s), format!("{tag} {}", p.label))
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.circuits.is_empty() {
            ui.strong("Circuit Boxes");
            for cm in &self.scene.circuits {
                let s = Selection::Circuit(cm.id);
                let w = self
                    .telemetry
                    .circuits
                    .get(&cm.id)
                    .map(|t| t.total_power_w)
                    .unwrap_or(0.0);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(to_select == Some(s), format!("⚡ {} ({w:.1}W)", cm.label))
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.electric_devices.is_empty() {
            ui.strong("Electric Devices");
            for d in &self.scene.electric_devices {
                let s = Selection::ElectricDevice(d.id);
                let w = self
                    .telemetry
                    .electric_devices
                    .get(&d.id)
                    .map(|t| t.power)
                    .unwrap_or(0.0);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(
                            to_select == Some(s),
                            format!("🔌 {} ({w:.1}W)", d.label),
                        )
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
            ui.separator();
        }

        if !self.scene.forces.is_empty() {
            ui.strong("Applied Forces");
            for f in &self.scene.forces {
                let s = Selection::Force(f.id);
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(
                            to_select == Some(s),
                            format!("↗ {} ({:.1}N)", f.label, f.magnitude),
                        )
                        .clicked()
                    {
                        to_select = Some(s);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            del_sel = Some(s);
                        }
                    });
                });
            }
        }

        self.selection = to_select;
        if let Some(bid) = dup_body {
            self.selection = Some(Selection::Body(bid));
            self.duplicate_selected_body();
        } else if let Some(ds) = del_sel {
            self.selection = Some(ds);
            self.delete_selected();
        }
    }

    fn ui_formulas_tab(&mut self, ui: &mut egui::Ui) {
        let theme = self.view.theme;
        let t = theme_tokens(theme);
        let e_tot = self.telemetry.total_energy();
        let e0 = self.telemetry.initial_total_energy.unwrap_or(e_tot);
        let work_nc = e_tot - e0;

        section_card(ui, theme, "SYSTEM MECHANICAL ENERGY", |ui| {
            egui::Grid::new("sys_energy_grid")
                .num_columns(2)
                .spacing([10.0, 5.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("Kinetic Ek = Σ(½mv² + ½Iω²)").color(t.text_secondary));
                    ui.monospace(format!("{:.3} J", self.telemetry.total_ek));
                    ui.end_row();
                    ui.label(RichText::new("Grav. Potential Ep = Σmgh").color(t.text_secondary));
                    ui.monospace(format!("{:.3} J", self.telemetry.total_ep_grav));
                    ui.end_row();
                    ui.label(RichText::new("Spring Elastic Eel = Σ½kΔx²").color(t.text_secondary));
                    ui.monospace(format!("{:.3} J", self.telemetry.total_ep_elastic));
                    ui.end_row();
                    ui.label(RichText::new("Total E = Ek + Ep + Eel").strong());
                    ui.label(RichText::new(format!("{e_tot:.3} J")).monospace().strong());
                    ui.end_row();
                    ui.label(RichText::new("Non-cons. Work W_nc").color(t.text_secondary));
                    ui.monospace(format!("{work_nc:+.3} J"));
                    ui.end_row();
                });
        });

        ui.add_space(8.0);
        match self.selection {
            Some(Selection::Body(id)) => {
                if let Some(b) = self.scene.body(id) {
                    let g = self.scene.settings.gravity;
                    let inertia = b.inertia();
                    let p_lin = b.mass * b.vel.length();
                    let l_ang = inertia * b.omega;
                    section_card(ui, theme, &format!("SELECTED BODY · {}", b.label), |ui| {
                        ui.monospace(format!("Weight      G = mg = {:.3} N", b.mass * g));
                        ui.monospace(format!("Area (2D)   A = {:.3} m²", b.area()));
                        ui.monospace(format!("Density     ρ = m/A = {:.3} kg/m²", b.density()));
                        ui.monospace(format!("Inertia     I = {:.4} kg·m²", inertia));
                        ui.monospace(format!("Momentum   |p| = mv = {:.3} kg·m/s", p_lin));
                        ui.monospace(format!("Ang. Mom.   L = Iω = {:+.3} kg·m²/s", l_ang));
                        if !b.is_static {
                            if let Some(fz) = self.scene.fluids.first() {
                                let ratio = b.density() / fz.density.max(1e-9);
                                if ratio < 1.0 {
                                    ui.monospace(format!(
                                        "Buoyancy    Floats (~{:.0}% sub in {})",
                                        ratio * 100.0,
                                        fz.label
                                    ));
                                } else {
                                    ui.monospace(format!(
                                        "Buoyancy    Sinks in {} (ρ_f={:.2})",
                                        fz.label, fz.density
                                    ));
                                }
                            }
                        }
                    });
                    if !b.is_static {
                        if let Some(wd) = body_weight_decomposition(&self.scene, b, &self.telemetry)
                        {
                            let a = wd.alpha_rad;
                            let gt = wd.tangential.length();
                            let gn = wd.normal.length();
                            ui.add_space(8.0);
                            section_card(
                                ui,
                                theme,
                                &format!("WEIGHT DECOMPOSITION (α = {:.1}°)", a.to_degrees()),
                                |ui| {
                                    ui.monospace("G = Gn + Gt  (G² = Gn² + Gt²)");
                                    ui.monospace(format!("Gt = mg sin α = {gt:.2} N"));
                                    ui.monospace(format!("Gn = mg cos α = {gn:.2} N"));
                                    ui.monospace(format!("Ff,max = μs Gn = {:.2} N", b.mu_s * gn));
                                },
                            );
                        } else if b.mass * g > 1e-4 {
                            ui.add_space(8.0);
                            section_card(ui, theme, "WEIGHT DECOMPOSITION (α = 0.0°)", |ui| {
                                ui.monospace("Gt = mg sin 0° = 0.00 N");
                                ui.monospace(format!("Gn = mg cos 0° = {:.2} N", b.mass * g));
                            });
                        }
                    }
                }
            }
            Some(Selection::Spring(id)) => {
                if let Some(s) = self.scene.springs.iter().find(|x| x.id == id) {
                    section_card(ui, theme, &format!("SPRING · {}", s.label), |ui| {
                        ui.monospace("Hooke's Law: Fe = -k(L - L0) - c·v_rel");
                        let attached_m = match (s.a, s.b) {
                            (Anchor::World(_), Anchor::Body { body_id, .. })
                            | (Anchor::Body { body_id, .. }, Anchor::World(_)) => {
                                self.scene.body(body_id).filter(|b| !b.is_static).map(|b| b.mass)
                            }
                            _ => None,
                        };
                        if let Some(m) = attached_m {
                            let omega0 = (s.k / m.max(1e-9)).sqrt();
                            let t0 = std::f64::consts::TAU / omega0.max(1e-9);
                            let f0 = 1.0 / t0;
                            ui.monospace(format!("Attached m  = {m:.2} kg"));
                            ui.monospace(format!("ω0 = √(k/m) = {omega0:.3} rad/s"));
                            ui.monospace(format!("f0 = ω0/2π  = {f0:.3} Hz"));
                            ui.monospace(format!("Period T0   = {t0:.3} s"));
                        }
                    });
                }
            }
            _ => {
                section_card(ui, theme, "REFERENCE EQUATIONS", |ui| {
                    ui.monospace("Newton II   ΣF = m·a,  Στ = I·α");
                    ui.monospace("Friction    |Ff| ≤ μs·N  (slip: μk·N)");
                    ui.monospace("Atwood      a = |m2−m1|/(m1+m2) · g");
                    ui.monospace("Spring SHM  T = 2π √(m / k)");
                    ui.monospace("Pendulum    T ≈ 2π √(L / g)");
                    ui.monospace("Seesaw      Στ = m1·g·d1 − m2·g·d2 = 0");
                    ui.monospace("Archimedes  FA = ρ_fluid · V_sub · g");
                    ui.monospace("Projectile  R = v0² sin(2θ) / g");
                });
            }
        }
    }

    fn ui_graph_drawer(&mut self, ctx: &egui::Context) {
        if !self.show_graphs {
            return;
        }
        let theme = self.view.theme;
        let t = theme_tokens(theme);
        egui::TopBottomPanel::bottom("graphs_panel")
            .resizable(true)
            .default_height(200.0)
            .min_height(136.0)
            .frame(
                egui::Frame::NONE
                    .fill(t.bg_panel)
                    .inner_margin(Margin::symmetric(10, 7)),
            )
            .show(ctx, |ui| {
                let panel_rect = ui.max_rect().expand2(EguiVec2::new(10.0, 7.0));
                ui.painter().line_segment(
                    [
                        Pos2::new(panel_rect.left(), panel_rect.top() + 0.5),
                        Pos2::new(panel_rect.right(), panel_rect.top() + 0.5),
                    ],
                    Stroke::new(1.0_f32, t.border_subtle),
                );

                let body_id = match self.selection {
                    Some(Selection::Body(id)) => Some(id),
                    _ => self.scene.bodies.iter().find(|b| !b.is_static).map(|b| b.id),
                };

                let mut trigger_csv = false;
                let mut trigger_clear = false;
                ui.horizontal(|ui| {
                    ui.label(RichText::new("TELEMETRY").size(10.5).strong().color(t.text_muted));
                    if let Some(id) = body_id {
                        if let Some(b) = self.scene.body(id) {
                            mono_badge(ui, theme, &b.label);
                        }
                    }
                    segmented_group(ui, theme, |ui| {
                        for (ch, lbl) in [
                            (GraphChannel::Position, "Pos (x,y)"),
                            (GraphChannel::Velocity, "Speed |v|"),
                            (GraphChannel::Acceleration, "Accel |a|"),
                            (GraphChannel::Energy, "Energy"),
                            (GraphChannel::Forces, "Tension / Spring"),
                            (GraphChannel::PhaseSpace, "Phase (vx–x)"),
                        ] {
                            if chip_button(ui, theme, self.graph_channel == ch, lbl).clicked() {
                                self.graph_channel = ch;
                            }
                        }
                    });

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("✕").clicked() {
                            self.show_graphs = false;
                        }
                        if ui.small_button("Export CSV").clicked() {
                            trigger_csv = true;
                        }
                        if ui.small_button("Clear").clicked() {
                            trigger_clear = true;
                        }
                    });
                });
                ui.add_space(4.0);

                if trigger_clear {
                    self.telemetry.clear_histories();
                }
                if trigger_csv {
                    self.export_csv_dialog();
                }

                let avail = ui.available_size();
                let (rect, resp) = ui.allocate_exact_size(avail, Sense::hover());
                let painter = ui.painter_at(rect);
                let pal = palette(self.view.theme);
                painter.rect_filled(rect, 4.0_f32, pal.bg);
                painter.rect_stroke(
                    rect,
                    4.0_f32,
                    Stroke::new(1.0_f32, pal.grid_major),
                    egui::StrokeKind::Inside,
                );

                // Phase-space portrait mode (vx vs x & vy vs y).
                if matches!(self.graph_channel, GraphChannel::PhaseSpace) {
                    let Some(id) = body_id else {
                        return;
                    };
                    let Some(hist) = self.telemetry.body_history.get(&id) else {
                        return;
                    };
                    if hist.len() < 2 {
                        painter.text(
                            rect.center(),
                            egui::Align2::CENTER_CENTER,
                            "Press Play to trace phase-space trajectory (vx vs x)",
                            FontId::proportional(12.0),
                            pal.ink_muted,
                        );
                        return;
                    }
                    let pts: Vec<(f64, f64)> = hist.iter().map(|s| (s.x, s.vx)).collect();
                    let (mut xmin, mut xmax) = (f64::INFINITY, f64::NEG_INFINITY);
                    let (mut ymin, mut ymax) = (f64::INFINITY, f64::NEG_INFINITY);
                    for &(x, vx) in &pts {
                        xmin = xmin.min(x);
                        xmax = xmax.max(x);
                        ymin = ymin.min(vx);
                        ymax = ymax.max(vx);
                    }
                    let xpad = ((xmax - xmin) * 0.12).max(0.25);
                    let ypad = ((ymax - ymin) * 0.12).max(0.25);
                    xmin -= xpad;
                    xmax += xpad;
                    ymin -= ypad;
                    ymax += ypad;

                    let plot = rect.shrink2(EguiVec2::new(56.0, 16.0));
                    painter.rect_stroke(
                        plot,
                        0.0_f32,
                        Stroke::new(1.0_f32, pal.axis),
                        egui::StrokeKind::Inside,
                    );
                    let spts: Vec<Pos2> = pts
                        .iter()
                        .map(|&(x, vx)| {
                            let u = ((x - xmin) / (xmax - xmin)) as f32;
                            let w = ((vx - ymin) / (ymax - ymin)) as f32;
                            Pos2::new(
                                plot.left() + u * plot.width(),
                                plot.bottom() - w * plot.height(),
                            )
                        })
                        .collect();
                    let col = Color32::from_rgb(56, 189, 248);
                    painter.add(egui::Shape::line(spts.clone(), Stroke::new(2.0_f32, col)));
                    if let Some(&last_s) = spts.last() {
                        painter.circle_filled(last_s, 4.0_f32, Color32::from_rgb(251, 191, 36));
                    }
                    painter.text(
                        Pos2::new(plot.right() - 6.0, plot.top() + 4.0),
                        egui::Align2::RIGHT_TOP,
                        format!(
                            "x ∈ [{xmin:.2}, {xmax:.2}] m   vx ∈ [{ymin:.2}, {ymax:.2}] m/s"
                        ),
                        FontId::monospace(10.5),
                        col,
                    );
                    return;
                }

                type PlotSeries<'a> = (&'a str, Color32, Vec<(f64, f64)>);
                let series: Vec<PlotSeries<'_>> = match self.graph_channel {
                    GraphChannel::Forces => {
                        let mut out = Vec::new();
                        if let Some(c) = self.scene.cables.first() {
                            if let Some(ch) = self.telemetry.cable_history.get(&c.id) {
                                out.push((
                                    "Cable T (N)",
                                    Color32::from_rgb(168, 85, 247),
                                    ch.iter().copied().collect(),
                                ));
                            }
                        }
                        if let Some(s) = self.scene.springs.first() {
                            if let Some(sh) = self.telemetry.spring_history.get(&s.id) {
                                out.push((
                                    "Spring Fe (N)",
                                    Color32::from_rgb(245, 158, 11),
                                    sh.iter().copied().collect(),
                                ));
                            }
                        }
                        out
                    }
                    _ => {
                        let Some(id) = body_id else {
                            return;
                        };
                        let Some(hist) = self.telemetry.body_history.get(&id) else {
                            painter.text(
                                rect.center(),
                                egui::Align2::CENTER_CENTER,
                                "Press Play to record live telemetry",
                                FontId::proportional(12.0),
                                pal.ink_muted,
                            );
                            return;
                        };
                        match self.graph_channel {
                            GraphChannel::Position => vec![
                                (
                                    "x(t) m",
                                    Color32::from_rgb(59, 130, 246),
                                    hist.iter().map(|s| (s.t, s.x)).collect(),
                                ),
                                (
                                    "y(t) m",
                                    Color32::from_rgb(34, 197, 94),
                                    hist.iter().map(|s| (s.t, s.y)).collect(),
                                ),
                            ],
                            GraphChannel::Velocity => vec![(
                                "|v|(t) m/s",
                                Color32::from_rgb(14, 165, 233),
                                hist.iter().map(|s| (s.t, s.speed)).collect(),
                            )],
                            GraphChannel::Acceleration => vec![(
                                "|a|(t) m/s²",
                                Color32::from_rgb(236, 72, 153),
                                hist.iter().map(|s| (s.t, s.accel)).collect(),
                            )],
                            GraphChannel::Energy => vec![
                                (
                                    "Ek (J)",
                                    Color32::from_rgb(249, 115, 22),
                                    hist.iter().map(|s| (s.t, s.ek)).collect(),
                                ),
                                (
                                    "Ep (J)",
                                    Color32::from_rgb(168, 85, 247),
                                    hist.iter().map(|s| (s.t, s.ep)).collect(),
                                ),
                            ],
                            _ => Vec::new(),
                        }
                    }
                };

                if series.iter().all(|(_, _, pts)| pts.len() < 2) {
                    painter.text(
                        rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "Press Play to record live telemetry",
                        FontId::proportional(12.0),
                        pal.ink_muted,
                    );
                    return;
                }

                let mut t_min = f64::INFINITY;
                let mut t_max = f64::NEG_INFINITY;
                let mut v_min = f64::INFINITY;
                let mut v_max = f64::NEG_INFINITY;
                for (_, _, pts) in &series {
                    for &(t, v) in pts {
                        t_min = t_min.min(t);
                        t_max = t_max.max(t);
                        v_min = v_min.min(v);
                        v_max = v_max.max(v);
                    }
                }
                t_max = t_max.max(t_min + 0.1);
                if (v_max - v_min).abs() < 0.2 {
                    v_min -= 0.5;
                    v_max += 0.5;
                } else {
                    let pad = (v_max - v_min) * 0.1;
                    v_min -= pad;
                    v_max += pad;
                }

                let plot = rect.shrink2(EguiVec2::new(54.0, 14.0));
                painter.line_segment(
                    [
                        Pos2::new(plot.left(), plot.bottom()),
                        Pos2::new(plot.right(), plot.bottom()),
                    ],
                    Stroke::new(1.0_f32, pal.axis),
                );
                painter.line_segment(
                    [
                        Pos2::new(plot.left(), plot.top()),
                        Pos2::new(plot.left(), plot.bottom()),
                    ],
                    Stroke::new(1.0_f32, pal.axis),
                );
                painter.text(
                    Pos2::new(plot.left() - 4.0, plot.top()),
                    egui::Align2::RIGHT_TOP,
                    format!("{v_max:.2}"),
                    FontId::monospace(10.0),
                    pal.ink_muted,
                );
                painter.text(
                    Pos2::new(plot.left() - 4.0, plot.bottom()),
                    egui::Align2::RIGHT_BOTTOM,
                    format!("{v_min:.2}"),
                    FontId::monospace(10.0),
                    pal.ink_muted,
                );

                for (idx, (lbl, col, pts)) in series.iter().enumerate() {
                    if pts.len() < 2 {
                        continue;
                    }
                    let screen_pts: Vec<Pos2> = pts
                        .iter()
                        .map(|&(t, v)| {
                            let u = ((t - t_min) / (t_max - t_min)) as f32;
                            let w = ((v - v_min) / (v_max - v_min)) as f32;
                            Pos2::new(
                                plot.left() + u * plot.width(),
                                plot.bottom() - w * plot.height(),
                            )
                        })
                        .collect();
                    painter.add(egui::Shape::line(screen_pts, Stroke::new(2.0_f32, *col)));
                    let latest = pts.last().map(|p| p.1).unwrap_or(0.0);
                    painter.text(
                        Pos2::new(plot.right() - 6.0, plot.top() + (idx as f32) * 14.0),
                        egui::Align2::RIGHT_TOP,
                        format!("{lbl}: {latest:.3}"),
                        FontId::monospace(10.5),
                        *col,
                    );
                }

                // Hover crosshair readout!
                if resp.hovered() {
                    if let Some(hp) = ui.input(|i| i.pointer.hover_pos()) {
                        if plot.contains(hp) {
                            let u = (hp.x - plot.left()) / plot.width();
                            let t_cur = t_min + (u as f64) * (t_max - t_min);
                            painter.line_segment(
                                [Pos2::new(hp.x, plot.top()), Pos2::new(hp.x, plot.bottom())],
                                Stroke::new(1.0_f32, pal.selection),
                            );
                            if let Some((_, _, pts)) = series.first() {
                                if let Some(&(st, sv)) = pts.iter().min_by(|a, b| {
                                    (a.0 - t_cur)
                                        .abs()
                                        .partial_cmp(&(b.0 - t_cur).abs())
                                        .unwrap_or(std::cmp::Ordering::Equal)
                                }) {
                                    draw_badge(
                                        &painter,
                                        Pos2::new(hp.x, plot.top() + 12.0),
                                        &format!("t={st:.2}s : {sv:.3}"),
                                        pal.selection,
                                        &pal,
                                    );
                                }
                            }
                        }
                    }
                }
            });
    }

    fn ui_canvas(&mut self, ctx: &egui::Context, phone_mode: bool) {
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.max_rect();
                if self.need_fit {
                    self.camera.fit_scene(&self.scene, rect);
                    self.need_fit = false;
                }

                let response = ui.allocate_rect(rect, Sense::click_and_drag());
                let painter = ui.painter_at(rect);

                let multi_touch = ui.input(|i| i.multi_touch()).filter(|mt| mt.num_touches >= 2);
                if let Some(mt) = multi_touch {
                    self.drag = DragState::None;
                    self.last_drag_screen = None;
                    self.multi_touch_lock = true;
                    let overlay_open = self.phone_view_open
                        || self.phone_menu_open
                        || self.show_about
                        || self.show_shortcuts
                        || self.context_menu.is_some();
                    if !overlay_open && rect.contains(mt.center_pos) {
                        self.apply_canvas_multi_touch(rect, mt);
                    }
                } else if self.multi_touch_lock {
                    self.drag = DragState::None;
                    self.last_drag_screen = None;
                    if !ui.input(|i| i.any_touches() || i.pointer.any_down()) {
                        self.multi_touch_lock = false;
                    }
                } else {
                    if response.hovered() {
                        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                        if scroll.abs() > 0.1 {
                            if let Some(pos) = ui.input(|i| i.pointer.hover_pos()) {
                                let factor = (1.0 + scroll as f64 * 0.0022).clamp(0.7, 1.4);
                                self.camera.zoom_at(pos, rect, factor);
                            }
                        }
                    }

                    self.handle_canvas_input(ui, rect, &response);
                }

                draw_scene(
                    &painter,
                    rect,
                    &self.scene,
                    &self.telemetry,
                    &self.camera,
                    &self.view,
                    self.selection,
                );

                // Selected body manipulation handles (rotation & v0) when paused.
                if !self.running && matches!(self.tool, Tool::Select) {
                    if let Some(Selection::Body(id)) = self.selection {
                        if let Some(b) = self.scene.body(id) {
                            draw_selection_handles(&painter, rect, b, &self.camera, self.view.theme);
                        }
                    }
                }

                // Persistent measurement overlay.
                if let Some((ma, mb)) = self.measurement {
                    draw_measurement_overlay(&painter, rect, ma, mb, &self.camera, self.view.theme);
                }

                let hover_screen = ui
                    .input(|i| i.pointer.hover_pos())
                    .or_else(|| {
                        (!matches!(self.drag, DragState::None))
                            .then_some(self.last_drag_screen)
                            .flatten()
                    })
                    .filter(|&p| rect.contains(p));
                if let Some(hs) = hover_screen {
                    self.draw_tool_preview(&painter, rect, hs);
                }

                let cursor_world = hover_screen.map(|hs| self.camera.screen_to_world(hs, rect));
                draw_scale_bar(&painter, rect, &self.camera, cursor_world, self.view.theme);

                if phone_mode {
                    self.ui_phone_canvas_overlay(ctx, rect);
                } else {
                    self.ui_canvas_hud(ctx, rect);
                }
            });
    }

    fn ui_canvas_hud(&mut self, ctx: &egui::Context, canvas_rect: Rect) {
        let theme = self.view.theme;
        let t = theme_tokens(theme);
        let hud_pos = canvas_rect.min + EguiVec2::new(10.0, 10.0);
        let inner_max_w = (canvas_rect.width() - 36.0).max(140.0);
        egui::Area::new(egui::Id::new("canvas_hud_pills"))
            .fixed_pos(hud_pos)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                let hud_frame = || {
                    egui::Frame::NONE
                        .fill(t.bg_panel)
                        .corner_radius(CornerRadius::same(6))
                        .stroke(Stroke::new(1.0_f32, t.border_strong))
                        .shadow(egui::Shadow {
                            offset: [0, 3],
                            blur: 10,
                            spread: 0,
                            color: Color32::from_black_alpha(if theme.is_dark() { 80 } else { 22 }),
                        })
                        .inner_margin(Margin::symmetric(6, 4))
                };

                hud_frame().show(ui, |ui| {
                    ui.set_max_width(inner_max_w);
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        if chip_button(ui, theme, self.view.show_fbd, "FBD")
                            .on_hover_text("Show Free-Body Diagram force vectors")
                            .clicked()
                        {
                            self.view.show_fbd = !self.view.show_fbd;
                        }
                        if chip_button(ui, theme, self.view.decompose_gravity, "Weight Gt/Gn")
                            .on_hover_text(
                                "Decompose weight G into Gn = mg cos α and Gt = mg sin α",
                            )
                            .clicked()
                        {
                            self.view.decompose_gravity = !self.view.decompose_gravity;
                        }
                        if chip_button(ui, theme, self.view.show_vel_acc, "v / a")
                            .on_hover_text("Show velocity and acceleration vectors")
                            .clicked()
                        {
                            self.view.show_vel_acc = !self.view.show_vel_acc;
                        }
                        if chip_button(ui, theme, self.view.show_projectiles, "Arcs")
                            .on_hover_text("Show analytical projectile trajectory preview at t = 0")
                            .clicked()
                        {
                            self.view.show_projectiles = !self.view.show_projectiles;
                        }
                        if chip_button(ui, theme, self.view.show_trails, "Trails")
                            .on_hover_text("Show center-of-mass motion trails")
                            .clicked()
                        {
                            self.view.show_trails = !self.view.show_trails;
                        }
                        if chip_button(ui, theme, self.view.show_grid, "Grid").clicked() {
                            self.view.show_grid = !self.view.show_grid;
                        }
                        if chip_button(ui, theme, self.view.snap_to_grid, "Snap").clicked() {
                            self.view.snap_to_grid = !self.view.snap_to_grid;
                        }
                        toolbar_divider(ui, theme);
                        if chip_button(ui, theme, self.show_graphs, "Graphs")
                            .on_hover_text("Toggle live telemetry & phase-space drawer (G)")
                            .clicked()
                        {
                            self.show_graphs = !self.show_graphs;
                        }
                        if ui
                            .add(
                                egui::Button::new(
                                    RichText::new("Fit").size(11.3).color(t.text_primary),
                                )
                                .fill(t.bg_ctrl)
                                .stroke(Stroke::new(1.0_f32, t.border_subtle))
                                .corner_radius(CornerRadius::same(4)),
                            )
                            .on_hover_text("Auto-frame entire scene (0 / Home)")
                            .clicked()
                        {
                            self.need_fit = true;
                        }
                        if self.measurement.is_some()
                            && ui
                                .small_button("✕ Ruler")
                                .on_hover_text("Clear ruler measurement")
                                .clicked()
                        {
                            self.measurement = None;
                        }
                    });
                });

                // Contextual sub-bar for Polygon, Cogwheel, Wheel, Electric, Belt, and New Density ρ0.
                let show_density_hud =
                    matches!(self.tool, Tool::Box | Tool::Circle | Tool::Cogwheel | Tool::Wheel)
                        || (matches!(self.tool, Tool::Polygon) && !self.poly_static);
                if matches!(
                    self.tool,
                    Tool::Seesaw | Tool::Polygon | Tool::Cogwheel | Tool::Wheel | Tool::Electric | Tool::Belt
                ) || show_density_hud
                {
                    ui.add_space(6.0);
                    hud_frame().show(ui, |ui| {
                        ui.set_max_width(inner_max_w);
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            if matches!(self.tool, Tool::Seesaw) {
                                ui.label(RichText::new("Lever Pivot").size(10.8).color(t.text_muted));
                                for (lbl, ratio) in [
                                    ("Center 1:1", 0.0_f64),
                                    ("Lever 2:1", 1.0 / 6.0),
                                    ("Lever 3:1", 0.25),
                                ] {
                                    let active = (self.seesaw_pivot_ratio - ratio).abs() < 0.01;
                                    if chip_button(ui, theme, active, lbl).clicked() {
                                        self.seesaw_pivot_ratio = ratio;
                                    }
                                }
                                toolbar_divider(ui, theme);
                                ui.label(RichText::new("Fulcrum H").size(10.8).color(t.text_muted));
                                ui.add(
                                    egui::DragValue::new(&mut self.seesaw_fulcrum_height)
                                        .speed(0.05)
                                        .range(0.35..=4.0)
                                        .suffix(" m"),
                                );
                            }
                            if matches!(self.tool, Tool::Belt) {
                                ui.label(RichText::new("Mode").size(10.8).color(t.text_muted));
                                for mode in [BeltPlaceMode::BeltLoop, BeltPlaceMode::Connector] {
                                    if chip_button(ui, theme, self.belt_mode == mode, mode.label())
                                        .clicked()
                                    {
                                        self.belt_mode = mode;
                                        self.drag = DragState::None;
                                    }
                                }
                                let node_count = match &self.drag {
                                    DragState::CreateBelt { nodes } => nodes.len(),
                                    _ => 0,
                                };
                                if node_count > 0 {
                                    toolbar_divider(ui, theme);
                                    mono_badge(ui, theme, &format!("{node_count} conn"));
                                    if node_count >= 2 && ui.small_button("Close Belt").clicked() {
                                        if let DragState::CreateBelt { nodes } =
                                            std::mem::replace(&mut self.drag, DragState::None)
                                        {
                                            self.commit_belt_loop(&nodes);
                                        }
                                    }
                                    if ui.small_button("Undo").clicked() {
                                        if let DragState::CreateBelt { ref mut nodes } = self.drag {
                                            nodes.pop();
                                            if nodes.is_empty() {
                                                self.drag = DragState::None;
                                            }
                                        }
                                    }
                                    if ui.small_button("✕").clicked() {
                                        self.drag = DragState::None;
                                    }
                                }
                            }
                            if matches!(self.tool, Tool::Electric) {
                                ui.label(RichText::new("Mode").size(10.8).color(t.text_muted));
                                for mode in [
                                    ElectricPlaceMode::Wire,
                                    ElectricPlaceMode::Dynamo,
                                    ElectricPlaceMode::Motor,
                                    ElectricPlaceMode::Light,
                                    ElectricPlaceMode::Pump,
                                    ElectricPlaceMode::Electromagnet,
                                ] {
                                    if chip_button(
                                        ui,
                                        theme,
                                        self.electric_mode == mode,
                                        mode.label(),
                                    )
                                    .clicked()
                                    {
                                        self.electric_mode = mode;
                                        self.drag = DragState::None;
                                    }
                                }
                                toolbar_divider(ui, theme);
                                if ui.small_button("Open Circuit Lab").clicked() {
                                    self.workspace_tab = WorkspaceTab::CircuitLab;
                                }
                            }
                            if matches!(self.tool, Tool::Cogwheel) {
                                ui.label(RichText::new("Teeth").size(10.8).color(t.text_muted));
                                ui_cogwheel_teeth_stepper(ui, &mut self.cog_teeth);
                                ui_cogwheel_teeth_presets(
                                    ui,
                                    &mut self.cog_teeth,
                                    COGWHEEL_TEETH_PRESETS,
                                );
                                toolbar_divider(ui, theme);
                                ui.checkbox(&mut self.cog_auto_mesh_teeth, "Auto-fit T")
                                    .on_hover_text(
                                        "Automatically change tooth count to match neighbor gear spacing",
                                    );
                                ui.checkbox(&mut self.cog_pin_axle, "Pin axle")
                                    .on_hover_text("Automatically attach a fixed center axle pin joint");
                                toolbar_divider(ui, theme);
                            }
                            if matches!(self.tool, Tool::Wheel) {
                                ui.label(RichText::new("Grip").size(10.8).color(t.text_muted));
                                ui.add(
                                    egui::DragValue::new(&mut self.wheel_grip)
                                        .speed(0.05)
                                        .range(0.0..=2.5),
                                )
                                .on_hover_text(
                                    "Tire grip traction coefficient (0 = slick, 1 = road, 2.4 = off-road)",
                                );
                                for &(lbl, g) in WHEEL_GRIP_PRESETS {
                                    if chip_button(
                                        ui,
                                        theme,
                                        (self.wheel_grip - g).abs() < 0.05,
                                        lbl,
                                    )
                                    .clicked()
                                    {
                                        self.wheel_grip = g;
                                    }
                                }
                                toolbar_divider(ui, theme);
                            }
                            if matches!(self.tool, Tool::Polygon) {
                                ui.label(RichText::new("Body").size(10.8).color(t.text_muted));
                                if chip_button(ui, theme, !self.poly_static, "Dynamic")
                                    .on_hover_text("Create moving/falling/rotating custom polygon body")
                                    .clicked()
                                {
                                    self.poly_static = false;
                                }
                                if chip_button(ui, theme, self.poly_static, "Static")
                                    .on_hover_text("Create fixed static rigid obstacle, ramp, or bowl")
                                    .clicked()
                                {
                                    self.poly_static = true;
                                }
                                toolbar_divider(ui, theme);
                                ui.label(RichText::new("Shape").size(10.8).color(t.text_muted));
                                for (mode, lbl) in [
                                    (PolyDrawMode::FreeDraw, "Free Draw"),
                                    (PolyDrawMode::Regular(3), "3-gon"),
                                    (PolyDrawMode::Regular(5), "5-gon"),
                                    (PolyDrawMode::Regular(6), "6-gon"),
                                    (PolyDrawMode::Regular(8), "8-gon"),
                                    (PolyDrawMode::Star, "Star"),
                                    (PolyDrawMode::LBracket, "L-Bar"),
                                ] {
                                    if chip_button(ui, theme, self.poly_mode == mode, lbl).clicked()
                                    {
                                        self.poly_mode = mode;
                                        self.drag = DragState::None;
                                    }
                                }

                                let pt_count = match &self.drag {
                                    DragState::DrawPolygon { vertices } => vertices.len(),
                                    _ => 0,
                                };
                                if pt_count > 0 {
                                    toolbar_divider(ui, theme);
                                    mono_badge(ui, theme, &format!("{pt_count} pts"));
                                    if pt_count >= 3 && ui.small_button("Finish").clicked() {
                                        if let DragState::DrawPolygon { vertices } =
                                            std::mem::replace(&mut self.drag, DragState::None)
                                        {
                                            self.commit_custom_polygon(&vertices, self.poly_static);
                                        }
                                    }
                                    if ui.small_button("Undo").clicked() {
                                        if let DragState::DrawPolygon { ref mut vertices } =
                                            self.drag
                                        {
                                            vertices.pop();
                                            if vertices.is_empty() {
                                                self.drag = DragState::None;
                                            }
                                        }
                                    }
                                    if ui.small_button("✕").clicked() {
                                        self.drag = DragState::None;
                                    }
                                }
                                if !self.poly_static {
                                    toolbar_divider(ui, theme);
                                }
                            }

                            if show_density_hud {
                                ui.label(RichText::new("New ρ").size(10.8).color(t.text_muted));
                                ui.add(
                                    egui::DragValue::new(&mut self.scene.settings.default_density)
                                        .speed(0.05)
                                        .range(0.02..=2000.0)
                                        .suffix(" kg/m²"),
                                )
                                .on_hover_text("Density for newly created dynamic shapes");
                                for (lbl, rho) in
                                    [("Wood", 1.25), ("Ice", 2.3), ("Water", 2.5), ("Steel", 7.8)]
                                {
                                    let active =
                                        (self.scene.settings.default_density - rho).abs() < 0.05;
                                    if chip_button(ui, theme, active, lbl).clicked() {
                                        self.scene.settings.default_density = rho;
                                    }
                                }
                            }
                        });
                    });
                }
            });
    }

    fn ui_context_menu(&mut self, ctx: &egui::Context) {
        let Some((pos, body_id)) = self.context_menu else {
            return;
        };
        if self.scene.body(body_id).is_none() {
            self.context_menu = None;
            return;
        }
        let mut close_menu = false;
        let area_resp = egui::Area::new(egui::Id::new("body_context_menu"))
            .fixed_pos(pos)
            .order(egui::Order::Tooltip)
            .show(ctx, |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.set_min_width(165.0);
                    let lbl = self
                        .scene
                        .body(body_id)
                        .map(|b| b.label.clone())
                        .unwrap_or_default();
                    ui.strong(format!("Body: {lbl}"));
                    ui.separator();

                    if ui.button("⧉ Duplicate (Ctrl+D)").clicked() {
                        self.selection = Some(Selection::Body(body_id));
                        self.duplicate_selected_body();
                        close_menu = true;
                    }
                    let mut edited_body = false;
                    if let Some(b) = self.scene.body_mut(body_id) {
                        let toggle_lbl = if b.is_static {
                            "● Make Dynamic"
                        } else {
                            "⚓ Make Fixed (Static)"
                        };
                        if ui.button(toggle_lbl).clicked() {
                            b.is_static = !b.is_static;
                            edited_body = true;
                            close_menu = true;
                        }
                        if !b.is_static && ui.button("⏹ Zero Velocity").clicked() {
                            b.vel = Vec2::ZERO;
                            b.omega = 0.0;
                            edited_body = true;
                            close_menu = true;
                        }
                    }
                    if edited_body {
                        self.commit_edit();
                    }
                    ui.separator();
                    ui.label(RichText::new("Apply Material").weak().size(11.0));
                    for &mat in MaterialPreset::ALL {
                        if ui.button(mat.name()).clicked() {
                            self.push_undo();
                            if let Some(b) = self.scene.body_mut(body_id) {
                                b.apply_material(mat);
                            }
                            self.commit_edit();
                            close_menu = true;
                        }
                    }
                    if !self
                        .scene
                        .body(body_id)
                        .is_none_or(|b| b.is_static)
                    {
                        ui.separator();
                        ui.label(RichText::new("Set Density ρ (kg/m²)").weak().size(11.0));
                        for (lbl, rho) in [
                            ("Cork (0.6)", 0.6),
                            ("Wood (1.25)", 1.25),
                            ("Ice (2.3)", 2.30),
                            ("Steel (7.8)", 7.80),
                        ] {
                            if ui.button(lbl).clicked() {
                                self.push_undo();
                                if let Some(b) = self.scene.body_mut(body_id) {
                                    b.set_density(rho);
                                }
                                self.commit_edit();
                                close_menu = true;
                            }
                        }
                    }
                    if let Some(Shape::Cogwheel { teeth, .. }) =
                        self.scene.body(body_id).map(|b| b.shape.clone())
                    {
                        let mut new_teeth = teeth;
                        let mut teeth_edited = false;
                        ui.separator();
                        ui.label(RichText::new("Set Teeth").weak().size(11.0));
                        ui.horizontal(|ui| {
                            teeth_edited |= ui_cogwheel_teeth_stepper(ui, &mut new_teeth);
                        });
                        ui.horizontal_wrapped(|ui| {
                            teeth_edited |=
                                ui_cogwheel_teeth_presets(ui, &mut new_teeth, &[8, 12, 16, 20, 24]);
                        });
                        if teeth_edited {
                            self.push_undo();
                            if let Some(b) = self.scene.body_mut(body_id) {
                                let rho = b.density();
                                if let Shape::Cogwheel {
                                    radius,
                                    ref mut teeth,
                                    ref mut tooth_depth,
                                } = b.shape
                                {
                                    *teeth = new_teeth.clamp(MIN_COGWHEEL_TEETH, MAX_COGWHEEL_TEETH);
                                    *tooth_depth = default_cogwheel_tooth_depth(radius, *teeth);
                                }
                                if !b.is_static && b.lock_density {
                                    b.set_density(rho);
                                }
                            }
                            self.commit_edit();
                        }
                    }
                    ui.separator();
                    if ui
                        .button(RichText::new("🗑 Delete").color(Color32::from_rgb(239, 68, 68)))
                        .clicked()
                    {
                        self.selection = Some(Selection::Body(body_id));
                        self.delete_selected();
                        close_menu = true;
                    }
                });
            });

        if close_menu
            || (ctx.input(|i| i.pointer.primary_pressed()) && !area_resp.response.hovered())
        {
            self.context_menu = None;
        }
    }

    fn ui_shortcuts_modal(&mut self, ctx: &egui::Context) {
        if !self.show_shortcuts {
            return;
        }
        let mut open = self.show_shortcuts;
        egui::Window::new("Keyboard Shortcuts & Controls")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_width(430.0)
            .show(ctx, |ui| {
                egui::Grid::new("shortcuts_grid")
                    .num_columns(2)
                    .striped(true)
                    .spacing([18.0, 4.0])
                    .show(ui, |ui| {
                        let rows = [
                            ("Space", "Play / Pause simulation"),
                            (". (Period)", "Step forward 1/60 s"),
                            ("Ctrl + R", "Reset to initial drawn state"),
                            ("Ctrl + D", "Duplicate selected body"),
                            ("Delete / Backspace", "Delete selected element"),
                            ("Ctrl + Z / Ctrl + Y", "Undo / Redo"),
                            ("Ctrl + S / Ctrl + O", "Save / Open JSON scene"),
                            ("G", "Toggle telemetry & phase-space drawer"),
                            ("0 / Home", "Auto-fit camera to scene"),
                            ("V / M", "Select & Handles / Ruler & Protractor"),
                            ("B / C / R / J / W / O / K / T / P / U / E", "Block / Ball / Ramp / Seesaw / Wall / Poly / Cog / Wheel / Pulley / Water / Electric"),
                            ("S / L / N / D / H / F / I", "Spring / Cable / Belt / Rod / Pin / Force / Launch v0"),
                            ("Enter / Backspace (Poly)", "Finish / Undo point while drawing custom polygon"),
                            ("Right-Click Body", "Quick material & body context menu"),
                            ("Middle / Right-Drag", "Pan camera · Scroll wheel to zoom"),
                        ];
                        for (k, desc) in rows {
                            ui.monospace(k);
                            ui.label(desc);
                            ui.end_row();
                        }
                    });
            });
        self.show_shortcuts = open;
    }

    fn ui_about_and_updater(&mut self, ctx: &egui::Context) {
        if !self.show_about {
            return;
        }
        let mut open = self.show_about;
        let mut close_clicked = false;
        let dlg_w = (ctx.screen_rect().width() - 32.0).clamp(260.0, 390.0);
        egui::Window::new("Rusted Physics — About & Updates")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_width(dlg_w)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if let Some(tex) = &self.logo_tex {
                        ui.add(
                            egui::Image::new((tex.id(), EguiVec2::new(64.0, 64.0)))
                                .corner_radius(10.0),
                        );
                    }
                    ui.vertical(|ui| {
                        ui.heading("Rusted Physics");
                        ui.label(format!("Version v{CURRENT_VERSION}"));
                        ui.hyperlink_to(
                            format!("github.com/{GITHUB_REPO}"),
                            format!("https://github.com/{GITHUB_REPO}"),
                        );
                    });
                });

                ui.separator();
                #[cfg(not(target_arch = "wasm32"))]
                {
                    ui.strong("GitHub Auto-Updater");

                    let status = self.update_status.clone();
                    match status {
                        UpdateStatus::Idle => {
                            ui.label("Click below to check GitHub for updates.");
                        }
                        UpdateStatus::Checking => {
                            ui.horizontal(|ui| {
                                ui.spinner();
                                ui.label("Checking GitHub releases...");
                            });
                        }
                        UpdateStatus::UpToDate { latest } => {
                            ui.colored_label(
                                Color32::from_rgb(34, 197, 94),
                                format!("You are up to date (v{latest})."),
                            );
                        }
                        UpdateStatus::Available(rel) => {
                            ui.colored_label(
                                Color32::from_rgb(249, 115, 22),
                                format!("New release available: {} ({})", rel.title, rel.tag_name),
                            );
                            if !rel.notes.is_empty() {
                                egui::ScrollArea::vertical()
                                    .max_height(110.0)
                                    .show(ui, |ui| {
                                        ui.label(&rel.notes);
                                    });
                            }
                            ui.horizontal(|ui| {
                                if ui
                                    .button(format!("⬇ Download & Install {}", rel.tag_name))
                                    .clicked()
                                {
                                    self.update_status = UpdateStatus::Downloading {
                                        downloaded: 0,
                                        total: rel.asset_size,
                                    };
                                    self.update_rx = Some(spawn_install(rel.clone()));
                                }
                                ui.hyperlink_to("Release notes", &rel.html_url);
                            });
                        }
                        UpdateStatus::Downloading { downloaded, total } => {
                            let frac = if total > 0 {
                                (downloaded as f32 / total as f32).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            let mb_done = downloaded as f64 / (1024.0 * 1024.0);
                            let text = if total > 0 {
                                let mb_tot = total as f64 / (1024.0 * 1024.0);
                                format!("Downloading update: {mb_done:.2} / {mb_tot:.2} MB")
                            } else {
                                format!("Downloading update: {mb_done:.2} MB")
                            };
                            ui.add(egui::ProgressBar::new(frac).text(text).animate(true));
                        }
                        UpdateStatus::ReadyToRestart { version, path } => {
                            ui.colored_label(
                                Color32::from_rgb(34, 197, 94),
                                format!("Installed Rusted Physics v{version}."),
                            );
                            if ui.button("↻ Restart Now").clicked() {
                                match relaunch(&path) {
                                    Ok(()) => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
                                    Err(e) => self.update_status = UpdateStatus::Error(e),
                                }
                            }
                        }
                        UpdateStatus::Error(err) => {
                            ui.colored_label(Color32::from_rgb(239, 68, 68), err);
                        }
                    }

                    ui.add_space(6.0);
                    let busy = matches!(
                        self.update_status,
                        UpdateStatus::Checking | UpdateStatus::Downloading { .. }
                    );
                    ui.horizontal(|ui| {
                        if ui
                            .add_enabled(!busy, egui::Button::new("Check for Updates"))
                            .clicked()
                        {
                            self.update_status = UpdateStatus::Checking;
                            self.update_rx = Some(spawn_check());
                        }
                        if ui.button("Close").clicked() {
                            close_clicked = true;
                        }
                    });
                }
                #[cfg(target_arch = "wasm32")]
                {
                    if self.has_android_updater {
                        ui.strong("Android APK GitHub Auto-Updater");
                        let snap = self.android_update.clone().unwrap_or_default();
                        match snap.state.as_str() {
                            "checking" => {
                                ui.horizontal(|ui| {
                                    ui.spinner();
                                    ui.label("Checking GitHub releases...");
                                });
                            }
                            "up_to_date" => {
                                let ver = if snap.latest.is_empty() {
                                    CURRENT_VERSION
                                } else {
                                    snap.latest.as_str()
                                };
                                ui.colored_label(
                                    Color32::from_rgb(34, 197, 94),
                                    format!("You are up to date (v{ver})."),
                                );
                            }
                            "available" => {
                                ui.colored_label(
                                    Color32::from_rgb(249, 115, 22),
                                    format!(
                                        "New APK available: {} ({})",
                                        snap.title, snap.tag_name
                                    ),
                                );
                                if !snap.notes.is_empty() {
                                    egui::ScrollArea::vertical()
                                        .max_height(110.0)
                                        .show(ui, |ui| {
                                            ui.label(&snap.notes);
                                        });
                                }
                                ui.horizontal_wrapped(|ui| {
                                    if ui
                                        .button(format!(
                                            "⬇ Download & Install {}",
                                            snap.tag_name
                                        ))
                                        .clicked()
                                    {
                                        crate::web::android_install_update();
                                    }
                                    if !snap.html_url.is_empty() {
                                        ui.hyperlink_to("Release notes", &snap.html_url);
                                    }
                                });
                            }
                            "downloading" => {
                                let frac = if snap.asset_size > 0 {
                                    (snap.downloaded as f32 / snap.asset_size as f32)
                                        .clamp(0.0, 1.0)
                                } else {
                                    0.0
                                };
                                let mb_done = snap.downloaded as f64 / (1024.0 * 1024.0);
                                let text = if snap.asset_size > 0 {
                                    let mb_tot = snap.asset_size as f64 / (1024.0 * 1024.0);
                                    format!("Downloading APK: {mb_done:.2} / {mb_tot:.2} MB")
                                } else {
                                    format!("Downloading APK: {mb_done:.2} MB")
                                };
                                ui.add(egui::ProgressBar::new(frac).text(text).animate(true));
                            }
                            "need_permission" => {
                                ui.colored_label(
                                    Color32::from_rgb(245, 158, 11),
                                    "Allow 'Install unknown apps' for Rusted Physics in Android Settings, then tap Install APK.",
                                );
                                if ui.button("⬇ Install APK").clicked() {
                                    crate::web::android_install_update();
                                }
                            }
                            "ready" => {
                                ui.colored_label(
                                    Color32::from_rgb(34, 197, 94),
                                    format!("APK {} downloaded and ready.", snap.tag_name),
                                );
                                if ui.button("⬇ Install APK Now").clicked() {
                                    crate::web::android_install_update();
                                }
                            }
                            "error" => {
                                ui.colored_label(Color32::from_rgb(239, 68, 68), &snap.error);
                            }
                            _ => {
                                ui.label("Check GitHub Releases for newer Rusted Physics APKs.");
                            }
                        }

                        ui.add_space(6.0);
                        let busy = matches!(snap.state.as_str(), "checking" | "downloading");
                        ui.horizontal(|ui| {
                            if ui
                                .add_enabled(!busy, egui::Button::new("Check for Updates"))
                                .clicked()
                            {
                                crate::web::android_check_updates();
                            }
                            if ui.button("Close").clicked() {
                                close_clicked = true;
                            }
                        });
                    } else {
                        ui.label("Web Studio (WebAssembly + WebGL2).");
                        ui.label(
                            "Pinch to zoom · Two-finger drag or drag empty space to pan.",
                        );
                        ui.add_space(6.0);
                        if ui.button("Close").clicked() {
                            close_clicked = true;
                        }
                    }
                }
            });
        self.show_about = open && !close_clicked;
    }

    fn handle_canvas_input(&mut self, ui: &egui::Ui, rect: Rect, response: &egui::Response) {
        if matches!(self.drag, DragState::None) {
            self.last_drag_screen = None;
        }
        let primary_released = ui.input(|i| i.pointer.primary_released());
        let pointer_pos = ui
            .input(|i| i.pointer.interact_pos().or(i.pointer.hover_pos()))
            .or_else(|| primary_released.then_some(self.last_drag_screen).flatten());
        self.handle_canvas_input_inner(ui, rect, response, pointer_pos, primary_released);
        self.last_drag_screen = if matches!(self.drag, DragState::None) {
            None
        } else {
            pointer_pos.or(self.last_drag_screen)
        };
    }

    fn handle_canvas_input_inner(
        &mut self,
        ui: &egui::Ui,
        rect: Rect,
        response: &egui::Response,
        pointer_pos: Option<Pos2>,
        primary_released: bool,
    ) {
        let primary_down = ui.input(|i| i.pointer.primary_pressed());
        let mid_pressed = ui.input(|i| i.pointer.button_pressed(egui::PointerButton::Middle));
        let sec_pressed = ui.input(|i| i.pointer.secondary_pressed());
        let pan_down = ui.input(|i| {
            i.pointer.button_down(egui::PointerButton::Middle) || i.pointer.secondary_down()
        });
        let canvas_hit = response.hovered() || response.is_pointer_button_down_on();

        if (mid_pressed || sec_pressed) && canvas_hit {
            if let Some(pos) = pointer_pos {
                self.drag = DragState::Pan {
                    start_screen: pos,
                    last_screen: pos,
                    right_btn: sec_pressed,
                    primary_btn: false,
                };
                return;
            }
        }
        if let DragState::Pan {
            start_screen,
            last_screen,
            right_btn,
            primary_btn,
        } = self.drag
        {
            // Only treat as an emerging second-finger pinch if the pointer actually jumped;
            // duplicate pointerdown + touchstart presses for one finger land at the same spot.
            if primary_btn
                && primary_down
                && pointer_pos.is_none_or(|p| p.distance(last_screen) > 18.0)
            {
                self.drag = DragState::None;
                return;
            }
            let still_down = if primary_btn {
                ui.input(|i| i.pointer.primary_down())
            } else {
                pan_down
            };
            if still_down {
                if let Some(pos) = pointer_pos {
                    let delta = pos - last_screen;
                    self.camera.center.x -= delta.x as f64 / self.camera.ppm;
                    self.camera.center.y += delta.y as f64 / self.camera.ppm;
                    self.drag = DragState::Pan {
                        start_screen,
                        last_screen: pos,
                        right_btn,
                        primary_btn,
                    };
                }
            } else {
                // Quick right-click opens body context menu, or on empty space clears selection & returns to Select tool.
                if right_btn {
                    if let Some(pos) = pointer_pos {
                        if pos.distance(start_screen) < 5.5 {
                            let wp = self.camera.screen_to_world(pos, rect);
                            match hit_test(
                                &self.scene,
                                &self.telemetry,
                                wp,
                                &self.camera,
                                &self.view,
                            ) {
                                Some(Selection::Body(bid)) => {
                                    self.selection = Some(Selection::Body(bid));
                                    self.context_menu = Some((pos, bid));
                                }
                                None => {
                                    self.selection = None;
                                    self.context_menu = None;
                                    self.tool = Tool::Select;
                                }
                                _ => {}
                            }
                        }
                    }
                }
                self.drag = DragState::None;
            }
            return;
        }

        if !matches!(
            self.drag,
            DragState::None
                | DragState::CreateCable { .. }
                | DragState::CreateBelt { .. }
                | DragState::DrawPolygon { .. }
        ) && primary_down
        {
            let same_finger_dup = pointer_pos
                .zip(self.last_drag_screen)
                .is_some_and(|(cur, prev)| cur.distance(prev) <= 18.0);
            if !same_finger_dup {
                self.drag = DragState::None;
                return;
            }
        }

        let Some(screen_pos) = pointer_pos else {
            return;
        };
        let world_pos = self.camera.screen_to_world(screen_pos, rect);

        // Multi-step cable routing.
        if let DragState::CreateCable {
            start_anchor,
            start_world,
            mut pulleys,
            mut dragged,
        } = self.drag.clone()
        {
            if ui.input(|i| i.pointer.primary_down())
                && world_pos.distance(start_world) > 16.0 / self.camera.ppm
            {
                dragged = true;
            }
            let should_finish_drag = primary_released && dragged && pulleys.is_empty();
            let clicked_next = primary_down && canvas_hit;

            if clicked_next || should_finish_drag {
                let start_pulley_id = match start_anchor {
                    Anchor::Body { body_id, .. }
                        if self
                            .scene
                            .body(body_id)
                            .is_some_and(|b| matches!(b.shape, Shape::Pulley { .. })) =>
                    {
                        Some(body_id)
                    }
                    _ => None,
                };
                if clicked_next {
                    if let Some(pulley_body) = self
                        .scene
                        .bodies
                        .iter()
                        .rev()
                        .find(|b| {
                            matches!(b.shape, Shape::Pulley { .. })
                                && Some(b.id) != start_pulley_id
                                && b.contains_world_point(world_pos)
                        })
                    {
                        if !pulleys.iter().any(|pw| pw.body_id == pulley_body.id) {
                            pulleys.push(PulleyWaypoint {
                                body_id: pulley_body.id,
                                side: -1.0,
                                wrapped: true,
                            });
                            self.drag = DragState::CreateCable {
                                start_anchor,
                                start_world,
                                pulleys,
                                dragged: false,
                            };
                            return;
                        }
                    }
                }

                // Direct drag from a body onto a pulley anchors a single-rope winch onto the pulley center.
                let (end_anchor, end_world) = if should_finish_drag {
                    if let Some(p_body) = self.scene.bodies.iter().rev().find(|b| {
                        matches!(b.shape, Shape::Pulley { .. })
                            && Some(b.id) != start_pulley_id
                            && b.contains_world_point(world_pos)
                    }) {
                        (
                            Anchor::Body {
                                body_id: p_body.id,
                                local: Vec2::ZERO,
                            },
                            p_body.pos,
                        )
                    } else {
                        resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, false)
                    }
                } else {
                    resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, false)
                };
                if end_world.distance(start_world) > 0.1 || !pulleys.is_empty() {
                    let mut waypoints = pulleys;
                    for i in 0..waypoints.len() {
                        let prev_pt = if i == 0 {
                            start_world
                        } else {
                            self.scene
                                .body(waypoints[i - 1].body_id)
                                .map(|b| b.pos)
                                .unwrap_or(start_world)
                        };
                        let next_pt = if i + 1 < waypoints.len() {
                            self.scene
                                .body(waypoints[i + 1].body_id)
                                .map(|b| b.pos)
                                .unwrap_or(end_world)
                        } else {
                            end_world
                        };
                        if let Some(p_body) = self.scene.body(waypoints[i].body_id) {
                            let cross = (p_body.pos - prev_pt).cross(next_pt - prev_pt);
                            waypoints[i].side = if cross >= 0.0 { 1.0 } else { -1.0 };
                        }
                    }

                    self.push_undo();
                    let cid = self.scene.alloc_id();
                    let mut cable = Cable {
                        id: cid,
                        label: format!("T{}", self.scene.cables.len() + 1),
                        a: start_anchor,
                        b: end_anchor,
                        pulleys: waypoints,
                        length: 0.0,
                        color: [90, 102, 120],
                    };
                    cable.length = compute_cable_geometry(&self.scene, &cable)
                        .map(|g| g.length)
                        .unwrap_or_else(|| start_world.distance(end_world));
                    self.scene.cables.push(cable);
                    self.selection = Some(Selection::Cable(cid));
                    self.commit_edit();
                }
                self.drag = DragState::None;
                return;
            }
            self.drag = DragState::CreateCable {
                start_anchor,
                start_world,
                pulleys,
                dragged,
            };
            return;
        }

        // Multi-step custom polygon drawing.
        if let DragState::DrawPolygon { mut vertices } = self.drag.clone() {
            if primary_down && canvas_hit {
                let double_clicked =
                    ui.input(|i| i.pointer.button_double_clicked(egui::PointerButton::Primary));
                let pt = self.snap_point(world_pos);
                let close_tol = 18.0 / self.camera.ppm;
                let clicked_start = vertices.len() >= 3
                    && world_pos.distance(vertices[0]) <= close_tol;

                if clicked_start || (double_clicked && vertices.len() >= 3) {
                    self.drag = DragState::None;
                    self.commit_custom_polygon(&vertices, self.poly_static);
                    return;
                }
                if vertices.last().is_none_or(|&prev| prev.distance(pt) > 0.05) {
                    vertices.push(pt);
                }
                self.drag = DragState::DrawPolygon { vertices };
                return;
            }
            self.drag = DragState::DrawPolygon { vertices };
            return;
        }

        // Multi-step X-connector closed belt circuit routing.
        if let DragState::CreateBelt { mut nodes } = self.drag.clone() {
            if primary_down && canvas_hit {
                let double_clicked =
                    ui.input(|i| i.pointer.button_double_clicked(egui::PointerButton::Primary));
                let hit_conn = hit_belt_connector(&self.scene, world_pos, &self.camera);
                let clicked_first = nodes.len() >= 2 && hit_conn == nodes.first().copied();
                if clicked_first || (double_clicked && nodes.len() >= 2) {
                    self.drag = DragState::None;
                    self.commit_belt_loop(&nodes);
                    return;
                }
                if let Some(cid) = self.resolve_or_create_belt_connector(world_pos) {
                    if nodes.len() >= 2 && Some(cid) == nodes.first().copied() {
                        self.drag = DragState::None;
                        self.commit_belt_loop(&nodes);
                        return;
                    }
                    if !nodes.contains(&cid) {
                        nodes.push(cid);
                    }
                }
                self.drag = DragState::CreateBelt { nodes };
                return;
            }
            self.drag = DragState::CreateBelt { nodes };
            return;
        }

        if primary_down
            && matches!(self.drag, DragState::None)
            && canvas_hit
            && self.context_menu.is_none()
        {
            match self.tool {
                Tool::Select => {
                    if let Some((cid, is_out, port_id, pin_w)) =
                        hit_circuit_pin(&self.scene, world_pos, &self.camera)
                    {
                        self.selection = Some(Selection::Circuit(cid));
                        self.drag = DragState::WireCircuitPin {
                            circuit_id: cid,
                            is_output: is_out,
                            port_comp_id: port_id,
                            start_world: pin_w,
                        };
                        return;
                    }
                    // Check manipulation handles of currently selected body first!
                    if !self.running {
                        if let Some(Selection::Body(sel_id)) = self.selection {
                            if let Some(b) = self.scene.body(sel_id) {
                                let handle_tol = 16.0 / self.camera.ppm;
                                if let Shape::Polygon { vertices } = &b.shape {
                                    for (vi, &lv) in vertices.iter().enumerate() {
                                        if world_pos.distance(b.local_to_world(lv)) <= handle_tol {
                                            self.drag = DragState::MovePolygonVertex {
                                                body_id: sel_id,
                                                vertex_idx: vi,
                                                pushed_undo: false,
                                            };
                                            return;
                                        }
                                    }
                                }
                                if !matches!(b.shape, Shape::Pulley { .. })
                                    && world_pos.distance(body_rotation_handle_world(b, &self.camera))
                                        <= handle_tol
                                {
                                    self.drag = DragState::RotateBody {
                                        body_id: sel_id,
                                        pushed_undo: false,
                                    };
                                    return;
                                }
                                if let Some(vh) = body_velocity_handle_world(b) {
                                    if world_pos.distance(vh) <= handle_tol {
                                        self.drag = DragState::EditVelocity {
                                            body_id: sel_id,
                                            pushed_undo: false,
                                        };
                                        return;
                                    }
                                }
                            }
                        }
                    }

                    let double_clicked =
                        ui.input(|i| i.pointer.button_double_clicked(egui::PointerButton::Primary));
                    let hit =
                        hit_test(&self.scene, &self.telemetry, world_pos, &self.camera, &self.view);
                    self.selection = hit;
                    match hit {
                        Some(Selection::Body(id)) => {
                            if let Some(pos) = self.scene.body(id).map(|b| b.pos) {
                                self.drag = DragState::MoveBody {
                                    body_id: id,
                                    grab_offset: pos - world_pos,
                                    pushed_undo: false,
                                };
                            }
                        }
                        Some(Selection::Fluid(id)) => {
                            if let Some(pos) =
                                self.scene.fluids.iter().find(|f| f.id == id).map(|f| f.pos)
                            {
                                self.drag = DragState::MoveFluid {
                                    fluid_id: id,
                                    grab_offset: pos - world_pos,
                                    pushed_undo: false,
                                };
                            }
                        }
                        Some(Selection::Circuit(id)) => {
                            if double_clicked {
                                if let Some(cm) = self.scene.circuits.iter().find(|c| c.id == id) {
                                    self.circuit_lab.load_module_for_edit(cm.id, cm.schematic.clone());
                                    self.workspace_tab = WorkspaceTab::CircuitLab;
                                    return;
                                }
                            }
                            if let Some(pos) =
                                self.scene.circuits.iter().find(|c| c.id == id).map(|c| c.pos)
                            {
                                self.drag = DragState::MoveCircuit {
                                    circuit_id: id,
                                    grab_offset: pos - world_pos,
                                    pushed_undo: false,
                                };
                            }
                        }
                        Some(Selection::ElectricDevice(id)) => {
                            if let Some(pos) = self
                                .scene
                                .electric_devices
                                .iter()
                                .find(|d| d.id == id)
                                .map(|d| d.pos)
                            {
                                self.drag = DragState::MoveElectricDevice {
                                    dev_id: id,
                                    grab_offset: pos - world_pos,
                                    pushed_undo: false,
                                };
                            }
                        }
                        Some(Selection::BeltConnector(id)) => {
                            if let Some(wp) = self
                                .scene
                                .belt_connector(id)
                                .map(|bc| bc.world_pos(&self.scene))
                            {
                                self.drag = DragState::MoveBeltConnector {
                                    conn_id: id,
                                    grab_offset: wp - world_pos,
                                    pushed_undo: false,
                                };
                            }
                        }
                        None => {
                            // Dragging empty canvas in Select tool smoothly pans (ideal for phones/tablets/trackpads).
                            self.drag = DragState::Pan {
                                start_screen: screen_pos,
                                last_screen: screen_pos,
                                right_btn: false,
                                primary_btn: true,
                            };
                        }
                        _ => {}
                    }
                }
                Tool::Measure => {
                    let (_, wp) =
                        resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                    self.measurement = Some((wp, wp));
                    self.drag = DragState::CreateMeasure { start_world: wp };
                }
                Tool::Box => {
                    self.drag = DragState::CreateBox {
                        start: self.snap_point(world_pos),
                        is_wall: false,
                    };
                }
                Tool::Wall => {
                    self.drag = DragState::CreateBox {
                        start: self.snap_point(world_pos),
                        is_wall: true,
                    };
                }
                Tool::Fluid => {
                    self.drag = DragState::CreateFluid {
                        start: self.snap_point(world_pos),
                    };
                }
                Tool::Electric => {
                    if let Some((cid, is_out, port_id, pin_w)) =
                        hit_circuit_pin(&self.scene, world_pos, &self.camera)
                    {
                        self.selection = Some(Selection::Circuit(cid));
                        self.drag = DragState::WireCircuitPin {
                            circuit_id: cid,
                            is_output: is_out,
                            port_comp_id: port_id,
                            start_world: pin_w,
                        };
                        return;
                    }
                    let first_out: Option<(u64, u64)> = self.scene.circuits.iter().find_map(|cm| {
                        cm.output_ports().first().map(|(pid, _)| (cm.id, *pid))
                    });
                    match self.electric_mode {
                        ElectricPlaceMode::Wire => {
                            if let Some(Selection::ElectricDevice(did)) = hit_test(
                                &self.scene,
                                &self.telemetry,
                                world_pos,
                                &self.camera,
                                &self.view,
                            ) {
                                if let Some(dev) = self
                                    .scene
                                    .electric_devices
                                    .iter()
                                    .find(|d| d.id == did && d.kind == ElectricDeviceKind::Dynamo)
                                {
                                    self.selection = Some(Selection::ElectricDevice(did));
                                    self.drag = DragState::WireFromDynamo {
                                        dynamo_id: did,
                                        start_world: dev.world_pos(&self.scene),
                                    };
                                    return;
                                }
                            }
                            self.set_status("Drag from a Dynamo or Circuit Box IN/OUT pin to wire!");
                        }
                        ElectricPlaceMode::Dynamo => {
                            self.push_undo();
                            if let Some(did) = self.attach_rotary_device_to_body_or_pin(
                                world_pos,
                                ElectricDeviceKind::Dynamo,
                                None,
                            ) {
                                // Auto-wire new Dynamo to the first unlinked Generator IN port if present.
                                let first_open_in = self.scene.circuits.iter().find_map(|cm| {
                                    cm.input_ports().into_iter().find_map(|(pid, _, mode)| {
                                        (mode == crate::circuit::PortInputMode::Generator
                                            && cm.link_for(pid).is_none())
                                        .then_some((cm.id, pid))
                                    })
                                });
                                if let Some((cid, pid)) = first_open_in {
                                    if let Some(cm) =
                                        self.scene.circuits.iter_mut().find(|c| c.id == cid)
                                    {
                                        cm.set_link(pid, Some(CircuitInSource::Dynamo(did)));
                                    }
                                    self.set_status("Attached Dynamo & wired to Circuit IN!");
                                } else {
                                    self.set_status("Attached Dynamo — wire to a Circuit Box IN pin!");
                                }
                                self.selection = Some(Selection::ElectricDevice(did));
                                self.commit_edit();
                            } else {
                                self.undo_stack.pop();
                                self.set_status("Click a Cogwheel, Wheel, Body, or PinJoint to attach a Dynamo");
                            }
                        }
                        ElectricPlaceMode::Motor => {
                            self.push_undo();
                            if let Some(did) = self.attach_rotary_device_to_body_or_pin(
                                world_pos,
                                ElectricDeviceKind::Motor,
                                first_out,
                            ) {
                                self.selection = Some(Selection::ElectricDevice(did));
                                self.commit_edit();
                            } else {
                                self.undo_stack.pop();
                                self.set_status("Click a PinJoint, Wheel, Cogwheel, or Body to attach a Motor");
                            }
                        }
                        ElectricPlaceMode::Light | ElectricPlaceMode::Electromagnet => {
                            let kind = if self.electric_mode == ElectricPlaceMode::Light {
                                ElectricDeviceKind::Light
                            } else {
                                ElectricDeviceKind::Electromagnet
                            };
                            self.push_undo();
                            let id = self.scene.alloc_id();
                            let p = self.snap_point(world_pos);
                            let mut dev = ElectricDevice::new(
                                id,
                                format!("{} {}", kind.short(), self.scene.electric_devices.len() + 1),
                                kind,
                                p,
                            );
                            if let Some((cid, pid)) = first_out {
                                dev.source_circuit_id = Some(cid);
                                dev.source_port_id = Some(pid);
                            }
                            self.scene.electric_devices.push(dev);
                            self.selection = Some(Selection::ElectricDevice(id));
                            self.commit_edit();
                        }
                        ElectricPlaceMode::Pump => {
                            self.drag = DragState::CreatePump {
                                start: self.snap_point(world_pos),
                            };
                        }
                    }
                }
                Tool::Circle => {
                    self.drag = DragState::CreateCircle {
                        center: self.snap_point(world_pos),
                    };
                }
                Tool::Cogwheel => {
                    self.drag = DragState::CreateCogwheel {
                        center: self.snap_point(world_pos),
                    };
                }
                Tool::Wheel => {
                    self.drag = DragState::CreateWheel {
                        center: self.snap_point(world_pos),
                    };
                }
                Tool::Ramp => {
                    self.drag = DragState::CreateRamp {
                        start: self.snap_point(world_pos),
                    };
                }
                Tool::Seesaw => {
                    self.drag = DragState::CreateSeesaw {
                        start: self.snap_point(world_pos),
                    };
                }
                Tool::Polygon => match self.poly_mode {
                    PolyDrawMode::FreeDraw => {
                        self.drag = DragState::DrawPolygon {
                            vertices: vec![self.snap_point(world_pos)],
                        };
                    }
                    mode => {
                        self.drag = DragState::CreatePolyShape {
                            center: self.snap_point(world_pos),
                            mode,
                        };
                    }
                },
                Tool::Pulley => {
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let p = self.snap_point(world_pos);
                    let pulley = Body::new(
                        id,
                        format!("P{}", self.scene.bodies.len() + 1),
                        Shape::Pulley { radius: 0.45 },
                        p,
                    );
                    self.scene.bodies.push(pulley);
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
                }
                Tool::Spring => {
                    let (a, wp) =
                        resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                    self.drag = DragState::CreateLink {
                        start_anchor: a,
                        start_world: wp,
                        is_spring: true,
                    };
                }
                Tool::Rod => {
                    let (a, wp) =
                        resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                    self.drag = DragState::CreateLink {
                        start_anchor: a,
                        start_world: wp,
                        is_spring: false,
                    };
                }
                Tool::Cable => {
                    let (a, wp) = if let Some(p_body) = self.scene.bodies.iter().rev().find(|b| {
                        matches!(b.shape, Shape::Pulley { .. }) && b.contains_world_point(world_pos)
                    }) {
                        (
                            Anchor::Body {
                                body_id: p_body.id,
                                local: Vec2::ZERO,
                            },
                            p_body.pos,
                        )
                    } else {
                        resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, false)
                    };
                    self.drag = DragState::CreateCable {
                        start_anchor: a,
                        start_world: wp,
                        pulleys: Vec::new(),
                        dragged: false,
                    };
                }
                Tool::Belt => match self.belt_mode {
                    BeltPlaceMode::Connector => {
                        self.place_belt_connector_at(world_pos);
                    }
                    BeltPlaceMode::BeltLoop => {
                        if let Some(cid) = self.resolve_or_create_belt_connector(world_pos) {
                            self.drag = DragState::CreateBelt { nodes: vec![cid] };
                        }
                    }
                },
                Tool::Pin => {
                    let hits: Vec<u64> = self
                        .scene
                        .bodies
                        .iter()
                        .rev()
                        .filter(|b| b.contains_world_point(world_pos))
                        .map(|b| b.id)
                        .collect();
                    if let Some(&id_a) = hits.first() {
                        self.push_undo();
                        let is_pulley = self
                            .scene
                            .body(id_a)
                            .is_some_and(|b| matches!(b.shape, Shape::Pulley { .. }));
                        if is_pulley && hits.len() == 1 {
                            if let Some(pid) = self.scene.ensure_pulley_rotatable(id_a) {
                                if let Some(pin) = self.scene.pins.iter_mut().find(|p| p.id == pid) {
                                    if !pin.motor_enabled {
                                        pin.motor_enabled = true;
                                        pin.motor_speed = 3.0;
                                        pin.max_motor_torque = 80.0;
                                    }
                                }
                                self.selection = Some(Selection::Pin(pid));
                                self.commit_edit();
                                self.set_status("Attached motor to pulley wheel (adjust speed & torque in Inspector)");
                            }
                        } else {
                            let b_a = self.scene.body(id_a).unwrap();
                            let snap_pos = if world_pos.distance(b_a.pos) < 12.0 / self.camera.ppm {
                                b_a.pos
                            } else {
                                self.snap_point(world_pos)
                            };
                            let anchor_a = Anchor::Body {
                                body_id: id_a,
                                local: b_a.world_to_local(snap_pos),
                            };
                            let anchor_b = if let Some(&id_b) = hits.get(1) {
                                let b_b = self.scene.body(id_b).unwrap();
                                Anchor::Body {
                                    body_id: id_b,
                                    local: b_b.world_to_local(snap_pos),
                                }
                            } else {
                                Anchor::World(snap_pos)
                            };
                            let pid = self.scene.alloc_id();
                            self.scene.pins.push(PinJoint::new(
                                pid,
                                format!("H{}", self.scene.pins.len() + 1),
                                anchor_a,
                                anchor_b,
                            ));
                            self.selection = Some(Selection::Pin(pid));
                            self.commit_edit();
                        }
                    } else {
                        self.set_status("Click on a body or pulley to attach a pin / motor");
                    }
                }
                Tool::Force => {
                    if let Some(b) = self
                        .scene
                        .bodies
                        .iter()
                        .rev()
                        .find(|b| !b.is_static && b.contains_world_point(world_pos))
                    {
                        let local = if world_pos.distance(b.pos) < 16.0 / self.camera.ppm {
                            Vec2::ZERO
                        } else {
                            b.world_to_local(world_pos)
                        };
                        let start_world = b.local_to_world(local);
                        self.drag = DragState::CreateForce {
                            body_id: b.id,
                            local_point: local,
                            start_world,
                        };
                    } else {
                        self.set_status("Click a dynamic body and drag to apply a force vector");
                    }
                }
                Tool::Velocity => {
                    if let Some(b) = self
                        .scene
                        .bodies
                        .iter()
                        .rev()
                        .find(|b| !b.is_static && b.contains_world_point(world_pos))
                    {
                        let bid = b.id;
                        self.selection = Some(Selection::Body(bid));
                        self.drag = DragState::EditVelocity {
                            body_id: bid,
                            pushed_undo: false,
                        };
                    } else {
                        self.set_status("Click a dynamic body and drag to set launch velocity v0");
                    }
                }
            }
        }

        // Ongoing interactive drags.
        match self.drag {
            DragState::MoveBody {
                body_id,
                grab_offset,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    let target = self.snap_point(world_pos + grab_offset);
                    let cur_pos = self.scene.body(body_id).map(|b| b.pos);
                    if cur_pos.map(|p| p.distance(target) > 1e-4).unwrap_or(false) {
                        if !pushed_undo {
                            self.push_undo();
                            self.drag = DragState::MoveBody {
                                body_id,
                                grab_offset,
                                pushed_undo: true,
                            };
                        }
                        let mut moved_pulley_prev = None;
                        if let Some(b) = self.scene.body_mut(body_id) {
                            if !self.running && matches!(b.shape, Shape::Pulley { .. }) {
                                moved_pulley_prev = Some(b.pos);
                            }
                            b.pos = target;
                            b.vel = Vec2::ZERO;
                            b.omega = 0.0;
                        }
                        if let Some(prev_p) = moved_pulley_prev {
                            for pin in &mut self.scene.pins {
                                match (&mut pin.a, &mut pin.b) {
                                    (
                                        Anchor::Body {
                                            body_id: bid,
                                            local,
                                        },
                                        Anchor::World(wp),
                                    )
                                    | (
                                        Anchor::World(wp),
                                        Anchor::Body {
                                            body_id: bid,
                                            local,
                                        },
                                    ) if *bid == body_id
                                        && local.length() < 0.2
                                        && wp.distance(prev_p) < 0.2 =>
                                    {
                                        *wp = target;
                                    }
                                    _ => {}
                                }
                            }
                        }
                        for ci in 0..self.scene.cables.len() {
                            for pw in &mut self.scene.cables[ci].pulleys {
                                pw.wrapped = true;
                            }
                            if !self.running {
                                let touches = matches!(self.scene.cables[ci].a, Anchor::Body { body_id: id, .. } if id == body_id)
                                    || matches!(self.scene.cables[ci].b, Anchor::Body { body_id: id, .. } if id == body_id)
                                    || self.scene.cables[ci].pulleys.iter().any(|pw| pw.body_id == body_id);
                                if touches {
                                    if let Some(geom) =
                                        compute_cable_geometry(&self.scene, &self.scene.cables[ci])
                                    {
                                        if geom.length > self.scene.cables[ci].length {
                                            self.scene.cables[ci].length = geom.length;
                                        }
                                    }
                                }
                            }
                        }
                        self.commit_edit();
                    }
                } else {
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::MoveFluid {
                fluid_id,
                grab_offset,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    let target = self.snap_point(world_pos + grab_offset);
                    if !pushed_undo {
                        self.push_undo();
                        self.drag = DragState::MoveFluid {
                            fluid_id,
                            grab_offset,
                            pushed_undo: true,
                        };
                    }
                    if let Some(fz) = self.scene.fluids.iter_mut().find(|f| f.id == fluid_id) {
                        fz.pos = target;
                    }
                    self.commit_edit();
                } else {
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::MoveCircuit {
                circuit_id,
                grab_offset,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    let target = self.snap_point(world_pos + grab_offset);
                    if !pushed_undo {
                        self.push_undo();
                        self.drag = DragState::MoveCircuit {
                            circuit_id,
                            grab_offset,
                            pushed_undo: true,
                        };
                    }
                    if let Some(cm) = self.scene.circuits.iter_mut().find(|c| c.id == circuit_id) {
                        cm.pos = target;
                    }
                    self.commit_edit();
                } else {
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::MoveElectricDevice {
                dev_id,
                grab_offset,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    let target = self.snap_point(world_pos + grab_offset);
                    if !pushed_undo {
                        self.push_undo();
                        self.drag = DragState::MoveElectricDevice {
                            dev_id,
                            grab_offset,
                            pushed_undo: true,
                        };
                    }
                    if let Some(d) = self.scene.electric_devices.iter_mut().find(|d| d.id == dev_id) {
                        d.pos = target;
                    }
                    self.commit_edit();
                } else {
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::MoveBeltConnector {
                conn_id,
                grab_offset,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    let target = self.snap_point(world_pos + grab_offset);
                    if !pushed_undo {
                        self.push_undo();
                        self.drag = DragState::MoveBeltConnector {
                            conn_id,
                            grab_offset,
                            pushed_undo: true,
                        };
                    }
                    let host_bid = self.scene.belt_connector(conn_id).and_then(|c| c.body_id);
                    if let Some(bid) = host_bid {
                        let new_local = self.scene.body(bid).map(|b| {
                            if target.distance(b.pos) <= (14.0 / self.camera.ppm).max(0.12) {
                                Vec2::ZERO
                            } else {
                                b.world_to_local(target)
                            }
                        });
                        if let (Some(local), Some(bc)) =
                            (new_local, self.scene.belt_connector_mut(conn_id))
                        {
                            bc.local_offset = local;
                        }
                    } else if let Some(bc) = self.scene.belt_connector_mut(conn_id) {
                        bc.pos = target;
                    }
                    self.commit_edit();
                } else {
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::RotateBody {
                body_id,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    if let Some(center) = self.scene.body(body_id).map(|b| b.pos) {
                        let d = world_pos - center;
                        if d.length() > 0.05 {
                            if !pushed_undo {
                                self.push_undo();
                                self.drag = DragState::RotateBody {
                                    body_id,
                                    pushed_undo: true,
                                };
                            }
                            let mut ang = d.angle() - std::f64::consts::FRAC_PI_2;
                            if ui.input(|i| i.modifiers.shift) {
                                let step = 15.0_f64.to_radians();
                                ang = (ang / step).round() * step;
                            }
                            if let Some(b) = self.scene.body_mut(body_id) {
                                b.angle = ang;
                            }
                            self.commit_edit();
                        }
                    }
                } else {
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::EditVelocity {
                body_id,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    if let Some(center) = self.scene.body(body_id).map(|b| b.pos) {
                        if !pushed_undo {
                            self.push_undo();
                            self.drag = DragState::EditVelocity {
                                body_id,
                                pushed_undo: true,
                            };
                        }
                        let diff = world_pos - center;
                        let mut vel = diff / 0.35;
                        if ui.input(|i| i.modifiers.shift) && vel.length() > 0.1 {
                            let step = 15.0_f64.to_radians();
                            let snapped_ang = (vel.angle() / step).round() * step;
                            let snapped_mag = (vel.length() * 2.0).round() * 0.5;
                            vel = Vec2::from_angle(snapped_ang) * snapped_mag;
                        }
                        if let Some(b) = self.scene.body_mut(body_id) {
                            b.vel = vel;
                        }
                        self.commit_edit();
                    }
                } else {
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::MovePolygonVertex {
                body_id,
                vertex_idx,
                pushed_undo,
            } => {
                if ui.input(|i| i.pointer.primary_down()) {
                    let target = self.snap_point(world_pos);
                    if let Some(b) = self.scene.body(body_id) {
                        if let Shape::Polygon { vertices } = &b.shape {
                            if vertex_idx < vertices.len() {
                                let cur_w = b.local_to_world(vertices[vertex_idx]);
                                if cur_w.distance(target) > 1e-4 {
                                    let mut world_v: Vec<Vec2> =
                                        vertices.iter().map(|&v| b.local_to_world(v)).collect();
                                    world_v[vertex_idx] = target;
                                    let area2 = polygon_signed_area(&world_v) * 2.0;
                                    if area2.abs() > 1e-3 {
                                        if !pushed_undo {
                                            self.push_undo();
                                            self.drag = DragState::MovePolygonVertex {
                                                body_id,
                                                vertex_idx,
                                                pushed_undo: true,
                                            };
                                        }
                                        let mut cx = 0.0;
                                        let mut cy = 0.0;
                                        for i in 0..world_v.len() {
                                            let p = world_v[i];
                                            let q = world_v[(i + 1) % world_v.len()];
                                            let cr = p.cross(q);
                                            cx += (p.x + q.x) * cr;
                                            cy += (p.y + q.y) * cr;
                                        }
                                        let new_pos = Vec2::new(cx / (3.0 * area2), cy / (3.0 * area2));
                                        if let Some(bm) = self.scene.body_mut(body_id) {
                                            let prev_rho = bm.density();
                                            bm.pos = new_pos;
                                            bm.vel = Vec2::ZERO;
                                            bm.omega = 0.0;
                                            if let Shape::Polygon { vertices: ref mut lv } = bm.shape {
                                                *lv = world_v
                                                    .into_iter()
                                                    .map(|w| (w - new_pos).rotate_inv(bm.angle))
                                                    .collect();
                                            }
                                            if !bm.is_static && bm.lock_density {
                                                bm.set_density(prev_rho);
                                            }
                                        }
                                        self.commit_edit();
                                    }
                                }
                            }
                        }
                    }
                } else {
                    if let Some(bm) = self.scene.body_mut(body_id) {
                        if let Shape::Polygon { vertices: ref mut lv } = bm.shape {
                            if polygon_signed_area(lv) < 0.0 {
                                lv.reverse();
                            }
                        }
                    }
                    self.commit_edit();
                    self.drag = DragState::None;
                }
                return;
            }
            DragState::CreateMeasure { start_world } => {
                let (_, end_w) =
                    resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                self.measurement = Some((start_world, end_w));
                if !ui.input(|i| i.pointer.primary_down()) {
                    self.drag = DragState::None;
                }
                return;
            }
            _ => {}
        }

        // Complete creation drags on primary release.
        if primary_released {
            let drag = std::mem::replace(&mut self.drag, DragState::None);
            match drag {
                DragState::CreateBox { start, is_wall } => {
                    let end = self.snap_point(world_pos);
                    let w = (end.x - start.x).abs();
                    let h = (end.y - start.y).abs();
                    let (w, h, center) = if w < 0.2 && h < 0.2 {
                        if is_wall {
                            (4.0, 0.5, start)
                        } else {
                            (1.0, 1.0, start)
                        }
                    } else {
                        (w.max(0.25), h.max(0.25), (start + end) * 0.5)
                    };
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let label = if is_wall {
                        format!("Wall {}", self.scene.bodies.len() + 1)
                    } else {
                        format!("m{}", self.scene.bodies.len() + 1)
                    };
                    let mut body = Body::new(id, label, Shape::Box { width: w, height: h }, center);
                    if is_wall {
                        body.is_static = true;
                        body.restitution = 0.0;
                        body.color = [108, 120, 134];
                    } else {
                        body.set_density(self.scene.settings.default_density);
                    }
                    self.scene.bodies.push(body);
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
                }
                DragState::CreateFluid { start } => {
                    let end = self.snap_point(world_pos);
                    let w = (end.x - start.x).abs();
                    let h = (end.y - start.y).abs();
                    let (w, h, center) = if w < 0.3 && h < 0.3 {
                        (4.5, 2.5, start)
                    } else {
                        (w.max(0.6), h.max(0.5), (start + end) * 0.5)
                    };
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let fz = FluidZone::new(
                        id,
                        format!("Water {}", self.scene.fluids.len() + 1),
                        center,
                        w,
                        h,
                    );
                    self.scene.fluids.push(fz);
                    self.selection = Some(Selection::Fluid(id));
                    self.commit_edit();
                }
                DragState::CreateCircle { center } => {
                    let end = self.snap_point(world_pos);
                    let r = center.distance(end).max(0.35);
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let mut body = Body::new(
                        id,
                        format!("B{}", self.scene.bodies.len() + 1),
                        Shape::Circle { radius: r },
                        center,
                    );
                    body.set_density(self.scene.settings.default_density);
                    self.scene.bodies.push(body);
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
                }
                DragState::CreateCogwheel { center } => {
                    let end = self.snap_point(world_pos);
                    let raw_r = center.distance(end).max(0.45);
                    let (r, teeth, depth, angle, meshed) = self.resolve_cogwheel_draft(center, raw_r);
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let mut body = Body::new(
                        id,
                        format!("G{}", self.scene.bodies.len() + 1),
                        Shape::Cogwheel {
                            radius: r,
                            teeth,
                            tooth_depth: depth,
                        },
                        center,
                    );
                    body.angle = angle;
                    body.set_density(self.scene.settings.default_density);
                    self.scene.bodies.push(body);
                    if self.cog_pin_axle {
                        let pid = self.scene.alloc_id();
                        self.scene.pins.push(PinJoint::new(
                            pid,
                            format!("Axle {}", self.scene.pins.len() + 1),
                            Anchor::Body {
                                body_id: id,
                                local: Vec2::ZERO,
                            },
                            Anchor::World(center),
                        ));
                    }
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
                    if meshed {
                        self.set_status(format!("Meshed {teeth}T cogwheel (r = {r:.2} m)"));
                    }
                }
                DragState::CreateWheel { center } => {
                    let end = self.snap_point(world_pos);
                    let r = center.distance(end).max(0.35);
                    let grip = self.wheel_grip.clamp(0.0, 2.5);
                    // If drawn over a dynamic body (e.g. cart chassis), auto-attach wheel via center axle pin.
                    let host_body = self
                        .scene
                        .bodies
                        .iter()
                        .rev()
                        .find(|b| {
                            !b.is_static
                                && !matches!(b.shape, Shape::Wheel { .. })
                                && b.contains_world_point(center)
                        })
                        .map(|b| (b.id, b.world_to_local(center), b.label.clone()));

                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let mut body = Body::new(
                        id,
                        format!("W{}", self.scene.bodies.len() + 1),
                        Shape::Wheel { radius: r, grip },
                        center,
                    );
                    body.set_density(self.scene.settings.default_density);
                    self.scene.bodies.push(body);
                    if let Some((host_id, host_local, host_lbl)) = host_body {
                        let pid = self.scene.alloc_id();
                        self.scene.pins.push(PinJoint::new(
                            pid,
                            format!("Wheel Axle {}", self.scene.pins.len() + 1),
                            Anchor::Body {
                                body_id: host_id,
                                local: host_local,
                            },
                            Anchor::Body {
                                body_id: id,
                                local: Vec2::ZERO,
                            },
                        ));
                        self.set_status(format!(
                            "Attached wheel (grip {grip:.2}) to {host_lbl}"
                        ));
                    }
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
                }
                DragState::CreateRamp { start } => {
                    let end = self.snap_point(world_pos);
                    let dx = end.x - start.x;
                    let dy = end.y - start.y;
                    let flip = dx < 0.0;
                    let base = dx.abs().max(2.0);
                    let height = dy.abs().max(1.2);
                    let min_x = start.x.min(end.x);
                    let min_y = start.y.min(end.y);
                    let cx = if !flip {
                        min_x + base / 3.0
                    } else {
                        min_x + 2.0 * base / 3.0
                    };
                    let cy = min_y + height / 3.0;
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let angle_deg = height.atan2(base).to_degrees();
                    let ramp = Body::new(
                        id,
                        format!("Ramp {angle_deg:.0}°"),
                        Shape::Ramp { base, height, flip },
                        Vec2::new(cx, cy),
                    );
                    self.scene.bodies.push(ramp);
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
                }
                DragState::CreateSeesaw { start } => {
                    let end = self.snap_point(world_pos);
                    let dx = end.x - start.x;
                    let ratio = self.seesaw_pivot_ratio.clamp(-0.35, 0.35);
                    let (pivot_x, base_y, len) = if dx.abs() < 0.35 {
                        (start.x, start.y, 5.0)
                    } else {
                        let min_x = start.x.min(end.x);
                        let max_x = start.x.max(end.x);
                        let span = (max_x - min_x).clamp(1.6, 18.0);
                        let cx = 0.5 * (min_x + max_x);
                        (cx + ratio * span, start.y.min(end.y), span)
                    };
                    self.push_undo();
                    let (_fulc_id, plank_id, _pin_id) = self.scene.add_seesaw(
                        pivot_x,
                        base_y,
                        len,
                        self.seesaw_fulcrum_height,
                        ratio,
                    );
                    self.selection = Some(Selection::Body(plank_id));
                    self.commit_edit();
                }
                DragState::CreatePolyShape { center, mode } => {
                    let end = self.snap_point(world_pos);
                    let wverts = mode.vertices_around(center, end);
                    self.commit_custom_polygon(&wverts, self.poly_static);
                }
                DragState::CreateLink {
                    start_anchor,
                    start_world,
                    is_spring,
                } => {
                    let (end_anchor, end_world) =
                        resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                    let len = start_world.distance(end_world);
                    if len > 0.12 {
                        self.push_undo();
                        let id = self.scene.alloc_id();
                        if is_spring {
                            self.scene.springs.push(Spring {
                                id,
                                label: format!("k{}", self.scene.springs.len() + 1),
                                a: start_anchor,
                                b: end_anchor,
                                k: 30.0,
                                rest_length: len,
                                damping: 0.2,
                                tension_only: false,
                                color: [245, 158, 11],
                            });
                            self.selection = Some(Selection::Spring(id));
                        } else {
                            self.scene.rods.push(Rod {
                                id,
                                label: format!("L{}", self.scene.rods.len() + 1),
                                a: start_anchor,
                                b: end_anchor,
                                length: len,
                                color: [100, 116, 139],
                            });
                            self.selection = Some(Selection::Rod(id));
                        }
                        self.commit_edit();
                    }
                }
                DragState::CreateForce {
                    body_id,
                    local_point,
                    start_world,
                } => {
                    let diff = world_pos - start_world;
                    if diff.length() > 0.12 {
                        let px = diff.length() * self.camera.ppm;
                        let mag = (px / self.view.force_scale.max(0.5)).round().max(1.0);
                        let deg = diff.angle().to_degrees().round();
                        self.push_undo();
                        let id = self.scene.alloc_id();
                        self.scene.forces.push(AppliedForce {
                            id,
                            label: format!("F{}", self.scene.forces.len() + 1),
                            body_id,
                            local_point,
                            magnitude: mag,
                            angle_deg: deg,
                            local_frame: false,
                            enabled: true,
                            frequency_hz: 0.0,
                            phase_deg: 0.0,
                            color: [239, 68, 68],
                        });
                        self.selection = Some(Selection::Force(id));
                        self.commit_edit();
                    }
                }
                DragState::CreatePump { start } => {
                    let diff = world_pos - start;
                    let ang = if diff.length() > 0.15 {
                        diff.angle()
                    } else {
                        std::f64::consts::FRAC_PI_2
                    };
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let mut dev = ElectricDevice::new(
                        id,
                        format!("Pump {}", self.scene.electric_devices.len() + 1),
                        ElectricDeviceKind::Pump,
                        start,
                    );
                    dev.angle = ang;
                    if let Some((cid, pid)) = self.scene.circuits.iter().find_map(|cm| {
                        cm.output_ports().first().map(|(pid, _)| (cm.id, *pid))
                    }) {
                        dev.source_circuit_id = Some(cid);
                        dev.source_port_id = Some(pid);
                    }
                    self.scene.electric_devices.push(dev);
                    self.selection = Some(Selection::ElectricDevice(id));
                    self.commit_edit();
                }
                DragState::WireCircuitPin {
                    circuit_id,
                    is_output,
                    port_comp_id,
                    start_world,
                } if start_world.distance(world_pos) > 0.25 => {
                    if is_output {
                        let hit = hit_test(
                            &self.scene,
                            &self.telemetry,
                            world_pos,
                            &self.camera,
                            &self.view,
                        );
                        if let Some(Selection::ElectricDevice(did)) = hit {
                            let is_dynamo = self
                                .scene
                                .electric_devices
                                .iter()
                                .find(|d| d.id == did)
                                .is_some_and(|d| d.kind == ElectricDeviceKind::Dynamo);
                            if !is_dynamo {
                                self.push_undo();
                                if let Some(d) =
                                    self.scene.electric_devices.iter_mut().find(|d| d.id == did)
                                {
                                    d.source_circuit_id = Some(circuit_id);
                                    d.source_port_id = Some(port_comp_id);
                                }
                                self.selection = Some(Selection::ElectricDevice(did));
                                self.commit_edit();
                            } else {
                                self.set_status("Wire a Dynamo to a Circuit IN pin (not OUT)");
                            }
                        } else if let Some(did) = self.attach_rotary_device_to_body_or_pin(
                            world_pos,
                            ElectricDeviceKind::Motor,
                            Some((circuit_id, port_comp_id)),
                        ) {
                            self.selection = Some(Selection::ElectricDevice(did));
                            self.commit_edit();
                        } else {
                            let kind = match self.electric_mode {
                                ElectricPlaceMode::Pump => ElectricDeviceKind::Pump,
                                ElectricPlaceMode::Electromagnet => {
                                    ElectricDeviceKind::Electromagnet
                                }
                                _ => ElectricDeviceKind::Light,
                            };
                            self.push_undo();
                            let id = self.scene.alloc_id();
                            let mut dev = ElectricDevice::new(
                                id,
                                format!("{} {}", kind.short(), self.scene.electric_devices.len() + 1),
                                kind,
                                self.snap_point(world_pos),
                            );
                            dev.source_circuit_id = Some(circuit_id);
                            dev.source_port_id = Some(port_comp_id);
                            self.scene.electric_devices.push(dev);
                            self.selection = Some(Selection::ElectricDevice(id));
                            self.commit_edit();
                        }
                    } else {
                        let hit = hit_test(
                            &self.scene,
                            &self.telemetry,
                            world_pos,
                            &self.camera,
                            &self.view,
                        );
                        let port_mode = self
                            .scene
                            .circuits
                            .iter()
                            .find(|c| c.id == circuit_id)
                            .and_then(|cm| {
                                cm.input_ports()
                                    .into_iter()
                                    .find(|(pid, _, _)| *pid == port_comp_id)
                                    .map(|(_, _, m)| m)
                            });
                        let src = match hit {
                            Some(Selection::ElectricDevice(did)) => {
                                let dev_kind = self
                                    .scene
                                    .electric_devices
                                    .iter()
                                    .find(|d| d.id == did)
                                    .map(|d| d.kind);
                                match dev_kind {
                                    Some(ElectricDeviceKind::Dynamo) => {
                                        Some(CircuitInSource::Dynamo(did))
                                    }
                                    Some(ElectricDeviceKind::Light) => {
                                        Some(CircuitInSource::LightLevel)
                                    }
                                    _ => None,
                                }
                            }
                            Some(Selection::Body(bid))
                                if matches!(port_mode, Some(crate::circuit::PortInputMode::SwitchGate)) =>
                            {
                                Some(CircuitInSource::BodyContact(bid))
                            }
                            Some(Selection::Body(_)) | Some(Selection::Pin(_)) => {
                                self.push_undo();
                                if let Some(did) = self.attach_rotary_device_to_body_or_pin(
                                    world_pos,
                                    ElectricDeviceKind::Dynamo,
                                    None,
                                ) {
                                    if let Some(cm) = self
                                        .scene
                                        .circuits
                                        .iter_mut()
                                        .find(|c| c.id == circuit_id)
                                    {
                                        cm.set_link(port_comp_id, Some(CircuitInSource::Dynamo(did)));
                                    }
                                    self.selection = Some(Selection::ElectricDevice(did));
                                    self.commit_edit();
                                    return;
                                }
                                self.undo_stack.pop();
                                None
                            }
                            _ => None,
                        };
                        if let Some(src) = src {
                            self.push_undo();
                            if let Some(cm) =
                                self.scene.circuits.iter_mut().find(|c| c.id == circuit_id)
                            {
                                cm.set_link(port_comp_id, Some(src));
                            }
                            self.commit_edit();
                        }
                    }
                }
                DragState::WireFromDynamo {
                    dynamo_id,
                    start_world,
                } if start_world.distance(world_pos) > 0.25 => {
                    let target_port = if let Some((cid, false, pid, _)) =
                        hit_circuit_pin(&self.scene, world_pos, &self.camera)
                    {
                        Some((cid, pid))
                    } else if let Some(Selection::Circuit(cid)) = hit_test(
                        &self.scene,
                        &self.telemetry,
                        world_pos,
                        &self.camera,
                        &self.view,
                    ) {
                        self.scene
                            .circuits
                            .iter()
                            .find(|c| c.id == cid)
                            .and_then(|cm| {
                                cm.input_ports()
                                    .into_iter()
                                    .find(|(_, _, m)| *m == crate::circuit::PortInputMode::Generator)
                                    .or_else(|| cm.input_ports().into_iter().next())
                                    .map(|(pid, _, _)| (cid, pid))
                            })
                    } else {
                        None
                    };
                    if let Some((cid, pid)) = target_port {
                        self.push_undo();
                        if let Some(cm) = self.scene.circuits.iter_mut().find(|c| c.id == cid) {
                            cm.set_link(pid, Some(CircuitInSource::Dynamo(dynamo_id)));
                        }
                        self.commit_edit();
                        self.set_status("Wired Dynamo into Circuit Box IN!");
                    }
                }
                _ => {}
            }
        }
    }

    fn draw_tool_preview(&self, painter: &egui::Painter, rect: Rect, hover_screen: Pos2) {
        let pal = palette(self.view.theme);
        let world_pos = self.camera.screen_to_world(hover_screen, rect);

        if matches!(
            self.tool,
            Tool::Spring | Tool::Cable | Tool::Rod | Tool::Pin | Tool::Measure
        ) {
            let mut highlighted_pulley = false;
            if matches!(self.tool, Tool::Cable) {
                if let Some(pb) = self
                    .scene
                    .bodies
                    .iter()
                    .rev()
                    .find(|b| {
                        matches!(b.shape, Shape::Pulley { .. })
                            && b.contains_world_point(world_pos)
                    })
                {
                    if let Shape::Pulley { radius } = pb.shape {
                        let sp = self.camera.world_to_screen(pb.pos, rect);
                        painter.circle_stroke(
                            sp,
                            (radius * self.camera.ppm) as f32 + 3.0,
                            Stroke::new(2.2_f32, pal.selection),
                        );
                        highlighted_pulley = true;
                    }
                }
            }
            if !highlighted_pulley {
                let allow_p = !matches!(self.tool, Tool::Cable);
                let (_, wp) =
                    resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, allow_p);
                let sp = self.camera.world_to_screen(wp, rect);
                painter.circle_stroke(sp, 6.0_f32, Stroke::new(1.8_f32, pal.selection));
            }
        }
        if matches!(self.tool, Tool::Belt) && matches!(self.drag, DragState::None) {
            if let Some(cid) = hit_belt_connector(&self.scene, world_pos, &self.camera) {
                if let Some(bc) = self.scene.belt_connector(cid) {
                    let sp = self.camera.world_to_screen(bc.world_pos(&self.scene), rect);
                    let r_px = (bc.radius * self.camera.ppm) as f32;
                    painter.circle_stroke(sp, r_px.max(8.0) + 3.0, Stroke::new(2.2_f32, pal.selection));
                }
            } else if let Some(b) = self.belt_host_body_at(world_pos) {
                let r = BeltConnector::default_radius_for_body(b);
                let sp = self.camera.world_to_screen(b.pos, rect);
                painter.circle_stroke(
                    sp,
                    (r * self.camera.ppm) as f32,
                    Stroke::new(2.0_f32, pal.selection),
                );
                draw_badge(
                    painter,
                    sp + EguiVec2::new(14.0, -14.0),
                    &format!("Mount Connector on {} (R={:.2}m)", b.label, r),
                    pal.selection,
                    &pal,
                );
            } else {
                let p = self.snap_point(world_pos);
                let sp = self.camera.world_to_screen(p, rect);
                let r_px = (0.35 * self.camera.ppm) as f32;
                painter.circle_stroke(sp, r_px, Stroke::new(1.8_f32, pal.selection));
            }
        }
        if matches!(self.tool, Tool::Seesaw) && matches!(self.drag, DragState::None) {
            let p = self.snap_point(world_pos);
            let len = 5.0;
            let ratio = self.seesaw_pivot_ratio.clamp(-0.35, 0.35);
            let h_fulc = self.seesaw_fulcrum_height.clamp(0.35, 4.0);
            let half_base = (h_fulc * 0.65).clamp(0.28, 1.4);
            let apex = Vec2::new(p.x, p.y + h_fulc);
            let tri = [
                self.camera.world_to_screen(Vec2::new(p.x - half_base, p.y), rect),
                self.camera.world_to_screen(Vec2::new(p.x + half_base, p.y), rect),
                self.camera.world_to_screen(apex, rect),
            ];
            painter.add(egui::Shape::convex_polygon(
                tri.to_vec(),
                Color32::from_rgba_unmultiplied(100, 116, 139, 55),
                Stroke::new(1.2_f32, pal.selection),
            ));
            let cx = p.x - ratio * len;
            let thickness = (len * 0.036).clamp(0.14, 0.28);
            let tl = self.camera.world_to_screen(
                Vec2::new(cx - len * 0.5, apex.y + thickness * 0.5),
                rect,
            );
            let br = self.camera.world_to_screen(
                Vec2::new(cx + len * 0.5, apex.y - thickness * 0.5),
                rect,
            );
            painter.rect(
                Rect::from_two_pos(tl, br),
                2.0,
                Color32::from_rgba_unmultiplied(180, 122, 70, 65),
                Stroke::new(1.4_f32, pal.selection),
                egui::StrokeKind::Outside,
            );
            painter.circle_filled(self.camera.world_to_screen(apex, rect), 3.0, pal.selection);
        }

        match &self.drag {
            DragState::CreateBox { start, is_wall } => {
                let end = self.snap_point(world_pos);
                let a = self.camera.world_to_screen(*start, rect);
                let b = self.camera.world_to_screen(end, rect);
                let r = Rect::from_two_pos(a, b);
                let fill = if *is_wall {
                    Color32::from_rgba_unmultiplied(108, 120, 134, 80)
                } else {
                    Color32::from_rgba_unmultiplied(56, 152, 208, 100)
                };
                painter.rect(
                    r,
                    0.0_f32,
                    fill,
                    Stroke::new(2.0_f32, pal.selection),
                    egui::StrokeKind::Outside,
                );
                let txt = format!("{:.2} × {:.2} m", (end.x - start.x).abs(), (end.y - start.y).abs());
                draw_badge(painter, b + EguiVec2::new(14.0, -14.0), &txt, pal.selection, &pal);
            }
            DragState::CreateFluid { start } => {
                let end = self.snap_point(world_pos);
                let a = self.camera.world_to_screen(*start, rect);
                let b = self.camera.world_to_screen(end, rect);
                let r = Rect::from_two_pos(a, b);
                painter.rect(
                    r,
                    3.0_f32,
                    Color32::from_rgba_unmultiplied(38, 152, 224, 70),
                    Stroke::new(2.0_f32, Color32::from_rgb(56, 189, 248)),
                    egui::StrokeKind::Outside,
                );
                let txt = format!(
                    "Water {:.2} × {:.2} m",
                    (end.x - start.x).abs(),
                    (end.y - start.y).abs()
                );
                draw_badge(painter, b + EguiVec2::new(14.0, -14.0), &txt, pal.selection, &pal);
            }
            DragState::CreateCircle { center } => {
                let end = self.snap_point(world_pos);
                let rad = center.distance(end).max(0.2);
                let sc = self.camera.world_to_screen(*center, rect);
                painter.circle(
                    sc,
                    (rad * self.camera.ppm) as f32,
                    Color32::from_rgba_unmultiplied(234, 112, 52, 95),
                    Stroke::new(2.0_f32, pal.selection),
                );
                let txt = format!("r = {rad:.2} m");
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -14.0),
                    &txt,
                    pal.selection,
                    &pal,
                );
            }
            DragState::CreateCogwheel { center } => {
                let end = self.snap_point(world_pos);
                let raw_r = center.distance(end).max(0.45);
                let (rad, teeth, depth, angle, meshed) = self.resolve_cogwheel_draft(*center, raw_r);
                let outline = cogwheel_outline_vertices(rad, teeth, depth);
                let sverts: Vec<Pos2> = outline
                    .iter()
                    .map(|&v| self.camera.world_to_screen(*center + v.rotate(angle), rect))
                    .collect();
                let sc = self.camera.world_to_screen(*center, rect);
                painter.circle_stroke(
                    sc,
                    (rad * self.camera.ppm) as f32,
                    Stroke::new(
                        1.1_f32,
                        Color32::from_rgba_unmultiplied(217, 155, 56, 140),
                    ),
                );
                let outline_col = if meshed {
                    Color32::from_rgb(34, 197, 94)
                } else {
                    pal.selection
                };
                painter.add(egui::Shape::closed_line(
                    sverts,
                    Stroke::new(2.0_f32, outline_col),
                ));
                let txt = if meshed {
                    format!("r = {rad:.2} m · {teeth}T · Mesh")
                } else {
                    format!("r = {rad:.2} m · {teeth}T")
                };
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -14.0),
                    &txt,
                    outline_col,
                    &pal,
                );
            }
            DragState::CreateWheel { center } => {
                let end = self.snap_point(world_pos);
                let rad = center.distance(end).max(0.35);
                let grip = self.wheel_grip.clamp(0.0, 2.5);
                let sc = self.camera.world_to_screen(*center, rect);
                let r_px = (rad * self.camera.ppm) as f32;
                let will_pin = self.scene.bodies.iter().any(|b| {
                    !b.is_static
                        && !matches!(b.shape, Shape::Wheel { .. })
                        && b.contains_world_point(*center)
                });
                let accent = if grip < 0.25 {
                    Color32::from_rgb(56, 189, 248)
                } else if grip < 0.75 {
                    Color32::from_rgb(96, 165, 250)
                } else if grip < 1.35 {
                    Color32::from_rgb(245, 158, 11)
                } else {
                    Color32::from_rgb(34, 197, 94)
                };
                painter.circle(
                    sc,
                    r_px,
                    Color32::from_rgba_unmultiplied(38, 44, 54, 130),
                    Stroke::new(2.0_f32, accent),
                );
                painter.circle_stroke(sc, (r_px * 0.62).max(2.0), Stroke::new(1.6_f32, accent));
                let txt = if will_pin {
                    format!("r = {rad:.2} m · Grip {grip:.2} · + Axle")
                } else {
                    format!("r = {rad:.2} m · Grip {grip:.2}")
                };
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -14.0),
                    &txt,
                    accent,
                    &pal,
                );
            }
            DragState::CreateRamp { start } => {
                let end = self.snap_point(world_pos);
                let dx = end.x - start.x;
                let dy = end.y - start.y;
                let flip = dx < 0.0;
                let base = dx.abs().max(0.4);
                let height = dy.abs().max(0.3);
                let min_x = start.x.min(end.x);
                let min_y = start.y.min(end.y);
                let verts = if !flip {
                    vec![
                        Vec2::new(min_x, min_y),
                        Vec2::new(min_x + base, min_y),
                        Vec2::new(min_x, min_y + height),
                    ]
                } else {
                    vec![
                        Vec2::new(min_x, min_y),
                        Vec2::new(min_x + base, min_y),
                        Vec2::new(min_x + base, min_y + height),
                    ]
                };
                let sverts: Vec<Pos2> = verts
                    .iter()
                    .map(|&v| self.camera.world_to_screen(v, rect))
                    .collect();
                painter.add(egui::Shape::convex_polygon(
                    sverts,
                    Color32::from_rgba_unmultiplied(110, 122, 138, 85),
                    Stroke::new(2.0_f32, pal.selection),
                ));
                let ang = height.atan2(base).to_degrees();
                let txt = format!("α = {ang:.1}° ({base:.2}×{height:.2} m)");
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -16.0),
                    &txt,
                    pal.selection,
                    &pal,
                );
            }
            DragState::CreateSeesaw { start } => {
                let end = self.snap_point(world_pos);
                let dx = end.x - start.x;
                let ratio = self.seesaw_pivot_ratio.clamp(-0.35, 0.35);
                let (pivot_x, base_y, len) = if dx.abs() < 0.35 {
                    (start.x, start.y, 5.0)
                } else {
                    let min_x = start.x.min(end.x);
                    let max_x = start.x.max(end.x);
                    let span = (max_x - min_x).clamp(1.6, 18.0);
                    let cx = 0.5 * (min_x + max_x);
                    (cx + ratio * span, start.y.min(end.y), span)
                };
                let h_fulc = self.seesaw_fulcrum_height.clamp(0.35, 4.0);
                let half_base = (h_fulc * 0.65).clamp(0.28, 1.4);
                let apex = Vec2::new(pivot_x, base_y + h_fulc);
                let tri = [
                    self.camera.world_to_screen(Vec2::new(pivot_x - half_base, base_y), rect),
                    self.camera.world_to_screen(Vec2::new(pivot_x + half_base, base_y), rect),
                    self.camera.world_to_screen(apex, rect),
                ];
                painter.add(egui::Shape::convex_polygon(
                    tri.to_vec(),
                    Color32::from_rgba_unmultiplied(100, 116, 139, 95),
                    Stroke::new(1.8_f32, pal.selection),
                ));
                let cx = pivot_x - ratio * len;
                let thickness = (len * 0.036).clamp(0.14, 0.28);
                let tl = self.camera.world_to_screen(
                    Vec2::new(cx - len * 0.5, apex.y + thickness * 0.5),
                    rect,
                );
                let br = self.camera.world_to_screen(
                    Vec2::new(cx + len * 0.5, apex.y - thickness * 0.5),
                    rect,
                );
                painter.rect(
                    Rect::from_two_pos(tl, br),
                    2.0,
                    Color32::from_rgba_unmultiplied(180, 122, 70, 120),
                    Stroke::new(2.0_f32, pal.selection),
                    egui::StrokeKind::Outside,
                );
                let sapex = self.camera.world_to_screen(apex, rect);
                painter.circle_filled(sapex, 4.0, pal.selection);
                let txt = format!("Seesaw {len:.2} m · H={h_fulc:.2} m");
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -16.0),
                    &txt,
                    pal.selection,
                    &pal,
                );
            }
            DragState::DrawPolygon { vertices } => {
                if !vertices.is_empty() {
                    let next_w = self.snap_point(world_pos);
                    let close_tol = 14.0 / self.camera.ppm;
                    let can_close = vertices.len() >= 3;
                    let near_start = can_close && world_pos.distance(vertices[0]) <= close_tol;
                    let target_w = if near_start { vertices[0] } else { next_w };

                    let mut poly_w = vertices.clone();
                    if !near_start {
                        poly_w.push(target_w);
                    }
                    let screen_pts: Vec<Pos2> = poly_w
                        .iter()
                        .map(|&v| self.camera.world_to_screen(v, rect))
                        .collect();

                    // Preview convex/decomposed fill if >= 3 points.
                    if poly_w.len() >= 3 {
                        if let Some((local_ccw, centroid, _)) =
                            normalize_polygon_ccw_and_centroid(&poly_w)
                        {
                            let preview_col = if self.poly_static {
                                Color32::from_rgba_unmultiplied(100, 116, 139, 70)
                            } else {
                                Color32::from_rgba_unmultiplied(168, 85, 247, 85)
                            };
                            for part in crate::model::decompose_convex_ccw(&local_ccw) {
                                let pverts: Vec<Pos2> = part
                                    .vertices
                                    .iter()
                                    .map(|&v| self.camera.world_to_screen(centroid + v, rect))
                                    .collect();
                                painter.add(egui::Shape::convex_polygon(
                                    pverts,
                                    preview_col,
                                    Stroke::NONE,
                                ));
                            }
                        }
                    }

                    painter.add(egui::Shape::line(
                        screen_pts.clone(),
                        Stroke::new(2.2_f32, pal.selection),
                    ));
                    if can_close && !near_start {
                        painter.line_segment(
                            [*screen_pts.last().unwrap(), screen_pts[0]],
                            Stroke::new(
                                1.4_f32,
                                Color32::from_rgba_unmultiplied(
                                    pal.selection.r(),
                                    pal.selection.g(),
                                    pal.selection.b(),
                                    110,
                                ),
                            ),
                        );
                    }
                    for (idx, &sp) in screen_pts.iter().enumerate() {
                        if idx == 0 && can_close {
                            let c_col = if near_start {
                                Color32::from_rgb(34, 197, 94)
                            } else {
                                pal.selection
                            };
                            painter.circle(
                                sp,
                                if near_start { 8.0_f32 } else { 5.5_f32 },
                                pal.bg,
                                Stroke::new(2.2_f32, c_col),
                            );
                        } else {
                            painter.circle_filled(sp, 4.0_f32, pal.selection);
                        }
                    }
                    let last_w = *vertices.last().unwrap();
                    let seg_len = last_w.distance(target_w);
                    let msg = if near_start {
                        format!("Click to Close ({} pts)", vertices.len())
                    } else if can_close {
                        format!(
                            "L = {seg_len:.2} m · {} pts (Double-click / Enter)",
                            vertices.len() + 1
                        )
                    } else {
                        format!("L = {seg_len:.2} m · {} pts", vertices.len() + 1)
                    };
                    draw_badge(
                        painter,
                        hover_screen + EguiVec2::new(16.0, -18.0),
                        &msg,
                        pal.selection,
                        &pal,
                    );
                }
            }
            DragState::CreatePolyShape { center, mode } => {
                let end = self.snap_point(world_pos);
                let wverts = mode.vertices_around(*center, end);
                let sverts: Vec<Pos2> = wverts
                    .iter()
                    .map(|&v| self.camera.world_to_screen(v, rect))
                    .collect();
                let preview_col = if self.poly_static {
                    Color32::from_rgba_unmultiplied(100, 116, 139, 75)
                } else {
                    Color32::from_rgba_unmultiplied(168, 85, 247, 95)
                };
                if let Some((local_ccw, centroid, _)) = normalize_polygon_ccw_and_centroid(&wverts) {
                    for part in crate::model::decompose_convex_ccw(&local_ccw) {
                        let pverts: Vec<Pos2> = part
                            .vertices
                            .iter()
                            .map(|&v| self.camera.world_to_screen(centroid + v, rect))
                            .collect();
                        painter.add(egui::Shape::convex_polygon(
                            pverts,
                            preview_col,
                            Stroke::NONE,
                        ));
                    }
                }
                painter.add(egui::Shape::closed_line(
                    sverts,
                    Stroke::new(2.0_f32, pal.selection),
                ));
                let rad = center.distance(end).max(0.35);
                let txt = format!("r = {rad:.2} m");
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -14.0),
                    &txt,
                    pal.selection,
                    &pal,
                );
            }
            DragState::CreateLink {
                start_world,
                is_spring,
                ..
            } => {
                let (_, end_world) =
                    resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                let sa = self.camera.world_to_screen(*start_world, rect);
                let sb = self.camera.world_to_screen(end_world, rect);
                if *is_spring {
                    draw_spring_coil(painter, sa, sb, pal.selection, 2.2_f32, 8, 8.5_f32);
                } else {
                    painter.line_segment([sa, sb], Stroke::new(3.0_f32, pal.selection));
                }
                let txt = format!("L = {:.2} m", start_world.distance(end_world));
                draw_badge(painter, sb + EguiVec2::new(14.0, -14.0), &txt, pal.selection, &pal);
            }
            DragState::CreateCable {
                start_anchor,
                start_world,
                pulleys,
                ..
            } => {
                let (_, end_world) =
                    resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, false);
                let mut oriented = pulleys.clone();
                for i in 0..oriented.len() {
                    let prev_pt = if i == 0 {
                        *start_world
                    } else {
                        self.scene
                            .body(oriented[i - 1].body_id)
                            .map(|b| b.pos)
                            .unwrap_or(*start_world)
                    };
                    let next_pt = if i + 1 < oriented.len() {
                        self.scene
                            .body(oriented[i + 1].body_id)
                            .map(|b| b.pos)
                            .unwrap_or(end_world)
                    } else {
                        end_world
                    };
                    if let Some(pb) = self.scene.body(oriented[i].body_id) {
                        let cross = (pb.pos - prev_pt).cross(next_pt - prev_pt);
                        oriented[i].side = if cross >= 0.0 { 1.0 } else { -1.0 };
                    }
                }
                draw_cable_preview(
                    painter,
                    rect,
                    &self.scene,
                    *start_anchor,
                    &oriented,
                    end_world,
                    &self.camera,
                    &pal,
                );
            }
            DragState::CreateBelt { nodes } => {
                let hover_conn = hit_belt_connector(&self.scene, world_pos, &self.camera);
                draw_belt_preview(
                    painter,
                    rect,
                    &self.scene,
                    nodes,
                    self.snap_point(world_pos),
                    hover_conn,
                    &self.camera,
                    &pal,
                );
            }
            DragState::CreateForce { start_world, .. } => {
                let diff = world_pos - *start_world;
                let px = diff.length() * self.camera.ppm;
                let mag = (px / self.view.force_scale.max(0.5)).round().max(1.0);
                let deg = diff.angle().to_degrees().round();
                let txt = format!("F = {mag:.0} N ({deg:.0}°)");
                draw_arrow(
                    painter,
                    self.camera.world_to_screen(*start_world, rect),
                    hover_screen,
                    Color32::from_rgb(239, 68, 68),
                    2.6_f32,
                    Some(&txt),
                    &pal,
                );
            }
            DragState::EditVelocity { body_id, .. } => {
                if let Some(b) = self.scene.body(*body_id) {
                    let txt = format!(
                        "v0 = {:.2} m/s ({:+.1}°)",
                        b.vel.length(),
                        b.vel.angle().to_degrees()
                    );
                    draw_arrow(
                        painter,
                        self.camera.world_to_screen(b.pos, rect),
                        hover_screen,
                        Color32::from_rgb(14, 165, 233),
                        2.5_f32,
                        Some(&txt),
                        &pal,
                    );
                }
            }
            DragState::WireCircuitPin {
                start_world,
                is_output,
                ..
            } => {
                let sa = self.camera.world_to_screen(*start_world, rect);
                let col = if *is_output {
                    Color32::from_rgb(245, 158, 11)
                } else {
                    Color32::from_rgb(56, 189, 248)
                };
                draw_electric_wire_curve(painter, sa, hover_screen, col, 5.0, self.telemetry.sim_time);
                let hint = if *is_output {
                    "Drop on Lamp/Pump/Magnet/Wheel or empty canvas"
                } else {
                    "Drop on Dynamo, Cogwheel/Wheel, or Light"
                };
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -14.0),
                    hint,
                    col,
                    &pal,
                );
            }
            DragState::WireFromDynamo { start_world, .. } => {
                let sa = self.camera.world_to_screen(*start_world, rect);
                let col = Color32::from_rgb(16, 185, 129);
                draw_electric_wire_curve(painter, sa, hover_screen, col, 5.0, self.telemetry.sim_time);
                draw_badge(
                    painter,
                    hover_screen + EguiVec2::new(14.0, -14.0),
                    "Drop on Circuit Box IN pin",
                    col,
                    &pal,
                );
            }
            DragState::CreatePump { start } => {
                draw_arrow(
                    painter,
                    self.camera.world_to_screen(*start, rect),
                    hover_screen,
                    Color32::from_rgb(56, 189, 248),
                    2.6_f32,
                    Some("Pump Jet Dir"),
                    &pal,
                );
            }
            _ => {}
        }
    }
}

impl RustedPhysicsApp {
    fn apply_canvas_multi_touch(&mut self, rect: Rect, mt: egui::MultiTouchInfo) {
        self.camera.center.x -= mt.translation_delta.x as f64 / self.camera.ppm;
        self.camera.center.y += mt.translation_delta.y as f64 / self.camera.ppm;
        if (mt.zoom_delta - 1.0).abs() > 1e-4 {
            self.camera
                .zoom_at(mt.center_pos, rect, (mt.zoom_delta as f64).clamp(0.7, 1.4));
        }
    }
}

impl eframe::App for RustedPhysicsApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if self.applied_theme != Some(self.view.theme)
            || ctx.style().visuals.dark_mode != self.view.theme.is_dark()
        {
            apply_studio_theme(ctx, self.view.theme);
            self.applied_theme = Some(self.view.theme);
        }

        self.poll_updater(ctx);
        self.handle_shortcuts(ctx);

        let real_dt = ctx.input(|i| i.stable_dt as f64).min(0.05);
        if let Some((_, ref mut ttl)) = self.status_msg {
            *ttl -= real_dt;
            if *ttl <= 0.0 {
                self.status_msg = None;
            }
        }

        if self.running {
            let fixed_dt = 1.0 / 60.0;
            self.accumulator += real_dt * self.time_scale;
            let mut steps = 0;
            while self.accumulator >= fixed_dt && steps < 6 {
                step_scene(&mut self.scene, &mut self.telemetry, fixed_dt);
                self.accumulator -= fixed_dt;
                steps += 1;
            }
            if steps == 6 {
                self.accumulator = 0.0;
            }
            ctx.request_repaint();
        }

        let phone_mode = self.is_phone_ui(ctx);
        if phone_mode {
            self.ui_phone_top_bar(ctx);
        } else {
            self.ui_top_bar(ctx);
        }
        if self.workspace_tab == WorkspaceTab::CircuitLab {
            if !phone_mode {
                self.ui_status_bar(ctx);
            }
            match self.circuit_lab.show(ctx, self.view.theme, phone_mode, real_dt) {
                CircuitLabAction::ImportToWorkspace => self.import_circuit_lab_into_scene(),
                CircuitLabAction::BackToPhysics => {
                    self.workspace_tab = WorkspaceTab::Physics;
                }
                CircuitLabAction::None => {}
            }
        } else if phone_mode {
            self.ui_phone_tool_bar(ctx);
            self.ui_phone_inspector_sheet(ctx);
            self.ui_graph_drawer(ctx);
            self.ui_canvas(ctx, true);
        } else {
            self.ui_status_bar(ctx);
            self.ui_tool_dock(ctx);
            self.ui_right_panel(ctx);
            self.ui_graph_drawer(ctx);
            self.ui_canvas(ctx, false);
        }
        if phone_mode {
            self.ui_phone_popovers(ctx);
        }
        self.ui_context_menu(ctx);
        self.ui_shortcuts_modal(ctx);
        self.ui_about_and_updater(ctx);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn new_test_app() -> RustedPhysicsApp {
        let scene = build_preset(PresetId::InclinedPlanePulley);
        let initial_snapshot = scene.clone();
        let mut telemetry = SimTelemetry::default();
        compute_static_telemetry(&scene, &mut telemetry);
        RustedPhysicsApp {
            scene,
            initial_snapshot,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            telemetry,
            running: false,
            time_scale: 1.0,
            accumulator: 0.0,
            tool: Tool::Select,
            poly_mode: PolyDrawMode::FreeDraw,
            poly_static: false,
            cog_teeth: 12,
            cog_pin_axle: true,
            cog_auto_mesh_teeth: false,
            wheel_grip: 1.0,
            seesaw_pivot_ratio: 0.0,
            seesaw_fulcrum_height: 1.1,
            workspace_tab: WorkspaceTab::Physics,
            circuit_lab: CircuitLabState::default(),
            electric_mode: ElectricPlaceMode::Wire,
            belt_mode: BeltPlaceMode::BeltLoop,
            drag: DragState::None,
            last_drag_screen: None,
            multi_touch_lock: false,
            selection: None,
            measurement: None,
            context_menu: None,
            camera: Camera::default(),
            need_fit: true,
            view: ViewOptions::default(),
            applied_theme: Some(StudioTheme::SlateDark),
            right_tab: RightTab::Inspector,
            phone_panel_open: false,
            phone_view_open: false,
            phone_menu_open: false,
            show_graphs: false,
            graph_channel: GraphChannel::Velocity,
            show_shortcuts: false,
            status_msg: None,
            logo_tex: None,
            show_about: false,
            #[cfg(not(target_arch = "wasm32"))]
            update_status: UpdateStatus::Idle,
            #[cfg(not(target_arch = "wasm32"))]
            update_rx: None,
        }
    }

    fn touch_raw(events: Vec<egui::Event>) -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(Rect::from_min_max(Pos2::ZERO, Pos2::new(390.0, 844.0))),
            events,
            ..Default::default()
        }
    }

    #[test]
    fn multi_touch_pinch_zoom_keeps_anchor_stationary_without_centering() {
        let ctx = egui::Context::default();
        let mut app = new_test_app();
        // Initial frame to fit camera to canvas rect.
        let _ = ctx.run(touch_raw(vec![]), |c| app.ui_canvas(c, true));
        assert!(!app.need_fit);

        let rect = ctx.screen_rect();
        let dev = egui::TouchDeviceId(0);
        let t1 = egui::TouchId(1);
        let t2 = egui::TouchId(2);
        let anchor_screen = Pos2::new(310.0, 600.0);
        let pinned_world = app.camera.screen_to_world(anchor_screen, rect);
        let start_center = app.camera.center;
        let start_ppm = app.camera.ppm;

        // Finger 1 touches empty space, then Finger 2 fires a staggered PointerButton + Touch::Start.
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::PointerMoved(Pos2::new(270.0, 600.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(270.0, 600.0),
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::Start,
                    pos: Pos2::new(270.0, 600.0),
                    force: Some(1.0),
                },
            ]),
            |c| app.ui_canvas(c, true),
        );
        assert!(
            app.camera.center.distance(start_center) < 1e-6,
            "single touch down without drag must not move camera"
        );

        // Reproduce Chromium/eframe firing PointerButton(F2) before Touch::Start(F2).
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::PointerMoved(Pos2::new(350.0, 600.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(350.0, 600.0),
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ]),
            |c| app.ui_canvas(c, true),
        );
        assert!(
            app.camera.center.distance(start_center) < 1e-6,
            "second finger press must NOT snap camera across P2 - P1 (got {:?} vs {:?})",
            app.camera.center,
            start_center
        );

        // Register Touch::Start for Finger 2, then spread fingers around `anchor_screen`.
        let _ = ctx.run(
            touch_raw(vec![egui::Event::Touch {
                device_id: dev,
                id: t2,
                phase: egui::TouchPhase::Start,
                pos: Pos2::new(350.0, 600.0),
                force: Some(1.0),
            }]),
            |c| app.ui_canvas(c, true),
        );
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::Move,
                    pos: Pos2::new(230.0, 600.0),
                    force: Some(1.0),
                },
                egui::Event::Touch {
                    device_id: dev,
                    id: t2,
                    phase: egui::TouchPhase::Move,
                    pos: Pos2::new(390.0, 600.0),
                    force: Some(1.0),
                },
            ]),
            |c| app.ui_canvas(c, true),
        );

        assert!(app.multi_touch_lock);
        assert!(
            app.camera.ppm > start_ppm * 1.2,
            "expected zoom in, got ppm={} (start={})",
            app.camera.ppm,
            start_ppm
        );
        let after_screen = app.camera.world_to_screen(pinned_world, rect);
        assert!(
            after_screen.distance(anchor_screen) < 1e-3,
            "pinned point drifted from {anchor_screen:?} to {after_screen:?}"
        );
        assert!(app.camera.center.distance(pinned_world) > 0.5);

        // Lift Finger 2 while Finger 1 remains briefly touching: multi_touch_lock must prevent leftover drag/pan.
        let center_after_zoom = app.camera.center;
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::Touch {
                    device_id: dev,
                    id: t2,
                    phase: egui::TouchPhase::End,
                    pos: Pos2::new(390.0, 600.0),
                    force: Some(0.0),
                },
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::Move,
                    pos: Pos2::new(100.0, 300.0),
                    force: Some(1.0),
                },
                egui::Event::PointerMoved(Pos2::new(100.0, 300.0)),
            ]),
            |c| app.ui_canvas(c, true),
        );
        assert!(app.multi_touch_lock);
        assert!(
            app.camera.center.distance(center_after_zoom) < 1e-6,
            "lifting one pinch finger must not trigger leftover pan"
        );

        // Lift final finger: lock clears cleanly.
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::End,
                    pos: Pos2::new(100.0, 300.0),
                    force: Some(0.0),
                },
                egui::Event::PointerButton {
                    pos: Pos2::new(100.0, 300.0),
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerGone,
            ]),
            |c| app.ui_canvas(c, true),
        );
        assert!(!app.multi_touch_lock);
    }

    #[test]
    fn circuit_lab_import_creates_box_with_io_ports_and_powers_lamp() {
        let mut app = new_test_app();
        app.circuit_lab
            .load_template(crate::circuit::CircuitTemplate::DualPowerBox);
        let initial_circuits = app.scene.circuits.len();
        app.import_circuit_lab_into_scene();

        assert_eq!(app.workspace_tab, WorkspaceTab::Physics);
        assert_eq!(app.scene.circuits.len(), initial_circuits + 1);
        let cm = app.scene.circuits.last().unwrap();
        assert!(!cm.input_ports().is_empty(), "expected IN ports on box");
        assert!(!cm.output_ports().is_empty(), "expected OUT ports on box");
        let cid = cm.id;
        let out_pid = cm.output_ports()[0].0;

        // Wire a Lamp to the imported Circuit Box output and verify live power delivery.
        let lid = app.scene.alloc_id();
        let mut lamp = ElectricDevice::new(lid, "Test Lamp", ElectricDeviceKind::Light, Vec2::ZERO);
        lamp.source_circuit_id = Some(cid);
        lamp.source_port_id = Some(out_pid);
        app.scene.electric_devices.push(lamp);
        app.commit_edit();
        assert!(app.telemetry.electric_devices[&lid].power > 1.0);
    }

    #[test]
    fn cogwheel_draft_honors_selected_teeth_count_and_supports_64_teeth() {
        let mut app = new_test_app();
        app.scene = build_preset(PresetId::BlankCanvas);
        let rb = 1.0;
        let tb = 10;
        let g1 = Body::new(
            1,
            "G1",
            Shape::Cogwheel {
                radius: rb,
                teeth: tb,
                tooth_depth: default_cogwheel_tooth_depth(rb, tb),
            },
            Vec2::ZERO,
        );
        app.scene.bodies.push(g1);

        // With auto-fit off, setting cog_teeth = 16 must keep 16 teeth near an existing 10T gear.
        app.cog_auto_mesh_teeth = false;
        app.cog_teeth = 16;
        let (_, out_teeth, _, _, _) = app.resolve_cogwheel_draft(Vec2::new(2.58, 0.0), 1.58);
        assert_eq!(out_teeth, 16);

        // Verify upper tooth bound (64T) builds a valid closed outline and convex decomposition.
        app.cog_teeth = MAX_COGWHEEL_TEETH;
        let (r64, t64, d64, _, _) = app.resolve_cogwheel_draft(Vec2::new(10.0, 0.0), 2.0);
        assert_eq!(t64, 64);
        assert_eq!(cogwheel_outline_vertices(r64, t64, d64).len(), 64 * 4);
    }

    #[test]
    fn right_click_on_empty_space_deselects_and_returns_to_select_tool() {
        let mut app = new_test_app();
        app.scene = build_preset(PresetId::BlankCanvas);
        app.need_fit = false;
        app.camera.center = Vec2::new(0.0, 4.0);
        app.camera.ppm = 40.0;
        let first_body_id = app.scene.bodies[0].id;
        app.selection = Some(Selection::Body(first_body_id));
        app.tool = Tool::Cogwheel;

        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, EguiVec2::new(800.0, 600.0));
        // Empty sky far below HUD pills (y ~ 0..130) and above ground (y ~ 460).
        let empty_pos = Pos2::new(400.0, 260.0);

        // Frame 1: initialize CentralPanel area rect; Frame 2: prime hover over empty sky.
        let _ = ctx.run(
            egui::RawInput {
                screen_rect: Some(screen),
                ..Default::default()
            },
            |c| app.ui_canvas(c, false),
        );
        let mut raw = egui::RawInput {
            screen_rect: Some(screen),
            events: vec![egui::Event::PointerMoved(empty_pos)],
            ..Default::default()
        };
        let _ = ctx.run(raw, |c| app.ui_canvas(c, false));

        // Right-click press on empty space.
        raw = egui::RawInput {
            screen_rect: Some(screen),
            events: vec![egui::Event::PointerButton {
                pos: empty_pos,
                button: egui::PointerButton::Secondary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            }],
            ..Default::default()
        };
        let _ = ctx.run(raw, |c| app.ui_canvas(c, false));

        // Release at same spot -> quick right-click clears selection & returns to Tool::Select.
        raw = egui::RawInput {
            screen_rect: Some(screen),
            events: vec![egui::Event::PointerButton {
                pos: empty_pos,
                button: egui::PointerButton::Secondary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
            ..Default::default()
        };
        let _ = ctx.run(raw, |c| app.ui_canvas(c, false));

        assert!(app.selection.is_none(), "selection must clear on empty right-click");
        assert_eq!(app.tool, Tool::Select, "tool must reset to Tool::Select on empty right-click");
        assert!(app.context_menu.is_none());
    }

    #[test]
    fn belt_tool_creates_closed_circuit_across_multiple_connectors() {
        let mut app = new_test_app();
        app.scene = build_preset(PresetId::BlankCanvas);
        let cog_id = app.scene.alloc_id();
        app.scene.bodies.push(Body::new(
            cog_id,
            "Cog",
            Shape::Cogwheel {
                radius: 0.75,
                teeth: 12,
                tooth_depth: 0.12,
            },
            Vec2::new(-2.0, 2.5),
        ));
        let pul_id = app.scene.alloc_id();
        app.scene.bodies.push(Body::new(
            pul_id,
            "Pulley",
            Shape::Pulley { radius: 0.4 },
            Vec2::new(0.0, 4.0),
        ));
        let whl_id = app.scene.alloc_id();
        app.scene.bodies.push(Body::new(
            whl_id,
            "Wheel",
            Shape::Wheel {
                radius: 0.65,
                grip: 1.0,
            },
            Vec2::new(2.0, 2.5),
        ));

        let c1 = app.resolve_or_create_belt_connector(Vec2::new(-2.0, 2.5)).unwrap();
        let c2 = app.resolve_or_create_belt_connector(Vec2::new(0.0, 4.0)).unwrap();
        let c3 = app.resolve_or_create_belt_connector(Vec2::new(2.0, 2.5)).unwrap();
        app.commit_belt_loop(&[c1, c2, c3]);

        assert_eq!(app.scene.belt_connectors.len(), 3);
        assert_eq!(app.scene.belts.len(), 1);
        assert_eq!(app.scene.belts[0].nodes.len(), 3);
        assert!(app.scene.belts[0].rest_length > 6.0);
        // Deleting a hosted body must remove its connector and keep the remaining 2-connector belt intact.
        app.scene.remove_body(pul_id);
        assert_eq!(app.scene.belt_connectors.len(), 2);
        assert_eq!(app.scene.belts.len(), 1);
        assert_eq!(app.scene.belts[0].nodes.len(), 2);
    }

    #[test]
    fn pulley_becomes_rotatable_when_attaching_electric_motor_or_belt() {
        let mut app = new_test_app();
        app.scene = build_preset(PresetId::BlankCanvas);

        let p1_id = app.scene.alloc_id();
        app.scene.bodies.push(Body::new(
            p1_id,
            "Motor Pulley",
            Shape::Pulley { radius: 0.45 },
            Vec2::new(-2.0, 4.0),
        ));
        assert!(app.scene.body(p1_id).unwrap().is_static);
        let dev_id = app
            .attach_rotary_device_to_body_or_pin(
                Vec2::new(-2.0, 4.0),
                ElectricDeviceKind::Motor,
                None,
            )
            .expect("electric motor should attach directly to static pulley");
        let p1 = app.scene.body(p1_id).unwrap();
        assert!(!p1.is_static && !p1.lock_rotation && p1.inv_inertia() > 0.0);
        assert!(app
            .scene
            .electric_devices
            .iter()
            .any(|d| d.id == dev_id && d.target_pin_id.is_some()));

        let p2_id = app.scene.alloc_id();
        app.scene.bodies.push(Body::new(
            p2_id,
            "Belt Pulley",
            Shape::Pulley { radius: 0.45 },
            Vec2::new(2.0, 4.0),
        ));
        assert!(app.scene.body(p2_id).unwrap().is_static);
        let bc_id = app
            .resolve_or_create_belt_connector(Vec2::new(2.0, 4.0))
            .expect("belt connector should mount on static pulley");
        let p2 = app.scene.body(p2_id).unwrap();
        assert!(!p2.is_static && !p2.lock_rotation && p2.inv_inertia() > 0.0);
        assert!(app.scene.belt_connector(bc_id).is_some());
    }

    #[test]
    fn touch_drag_and_tap_create_objects_even_with_duplicate_pointerdown_touchstart() {
        let ctx = egui::Context::default();
        let mut app = new_test_app();
        app.scene = build_preset(PresetId::BlankCanvas);
        app.need_fit = false;
        app.camera.center = Vec2::new(0.0, 4.0);
        app.camera.ppm = 40.0;

        // Initial layout frame so CentralPanel rect is registered.
        let _ = ctx.run(touch_raw(vec![]), |c| app.ui_canvas(c, true));

        let dev = egui::TouchDeviceId(0);
        let t1 = egui::TouchId(1);
        let start = Pos2::new(140.0, 420.0);
        let dup_start = Pos2::new(146.0, 424.0);
        let end = Pos2::new(260.0, 300.0);

        // 1. Touch-drag Box with duplicate pointerdown -> touchstart press (reproducing eframe web behavior).
        app.tool = Tool::Box;
        let expected_start = app.snap_point(app.camera.screen_to_world(start, ctx.screen_rect()));
        let expected_end = app.snap_point(app.camera.screen_to_world(end, ctx.screen_rect()));
        let initial_bodies = app.scene.bodies.len();
        let _ = ctx.run(
            touch_raw(vec![egui::Event::PointerButton {
                pos: start,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            }]),
            |c| app.ui_canvas(c, true),
        );
        assert!(matches!(app.drag, DragState::CreateBox { .. }));

        // Duplicate press from touchstart at virtually the same spot must NOT cancel or reset start!
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::PointerMoved(dup_start),
                egui::Event::PointerButton {
                    pos: dup_start,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::Start,
                    pos: dup_start,
                    force: Some(1.0),
                },
            ]),
            |c| app.ui_canvas(c, true),
        );
        assert!(
            matches!(app.drag, DragState::CreateBox { start: s, .. } if s.distance(expected_start) < 1e-6),
            "duplicate touchstart press at same point must not cancel or reset CreateBox start"
        );

        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::PointerMoved(end),
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::Move,
                    pos: end,
                    force: Some(1.0),
                },
            ]),
            |c| app.ui_canvas(c, true),
        );
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::PointerButton {
                    pos: end,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerGone,
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::End,
                    pos: end,
                    force: Some(0.0),
                },
            ]),
            |c| app.ui_canvas(c, true),
        );
        assert_eq!(
            app.scene.bodies.len(),
            initial_bodies + 1,
            "touch drag should create dragged box"
        );
        let created = app.scene.bodies.last().unwrap();
        assert!(created.pos.distance((expected_start + expected_end) * 0.5) < 1e-6);
        match created.shape {
            Shape::Box { width, height } => {
                assert!(width > 2.0 && height > 2.0, "expected dragged size, got {width}x{height}");
            }
            ref other => panic!("expected Box, got {other:?}"),
        }

        // 2. Single-frame quick touch tap (no prior PointerMoved) creates a default-size Circle.
        app.tool = Tool::Circle;
        let tap = Pos2::new(200.0, 360.0);
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::Start,
                    pos: tap,
                    force: Some(1.0),
                },
                egui::Event::PointerButton {
                    pos: tap,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerButton {
                    pos: tap,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerGone,
                egui::Event::Touch {
                    device_id: dev,
                    id: t1,
                    phase: egui::TouchPhase::End,
                    pos: tap,
                    force: Some(0.0),
                },
            ]),
            |c| app.ui_canvas(c, true),
        );
        assert_eq!(app.scene.bodies.len(), initial_bodies + 2);
        assert!(matches!(
            app.scene.bodies.last().unwrap().shape,
            Shape::Circle { .. }
        ));
    }

    #[test]
    fn seesaw_tool_drag_and_tap_creates_fulcrum_plank_and_pin() {
        let mut app = new_test_app();
        app.view.snap_to_grid = false;
        app.need_fit = false;
        app.camera.center = Vec2::new(0.0, 4.0);
        app.camera.ppm = 40.0;
        let initial_bodies = app.scene.bodies.len();
        let initial_pins = app.scene.pins.len();

        let ctx = egui::Context::default();
        let rect = Rect::from_min_max(Pos2::ZERO, Pos2::new(900.0, 600.0));
        let touch_raw = |events: Vec<egui::Event>| egui::RawInput {
            screen_rect: Some(rect),
            events,
            ..Default::default()
        };

        // Initial layout frame so CentralPanel rect is registered.
        let _ = ctx.run(touch_raw(vec![]), |c| app.ui_canvas(c, false));

        // 1. Tap with Seesaw tool creates a default ~5m seesaw (2 bodies + 1 pin).
        app.tool = Tool::Seesaw;
        let tap = Pos2::new(400.0, 350.0);
        let _ = ctx.run(
            touch_raw(vec![egui::Event::PointerMoved(tap)]),
            |c| app.ui_canvas(c, false),
        );
        let _ = ctx.run(
            touch_raw(vec![egui::Event::PointerButton {
                pos: tap,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            }]),
            |c| app.ui_canvas(c, false),
        );
        assert!(
            matches!(app.drag, DragState::CreateSeesaw { .. }),
            "expected CreateSeesaw after press, got {:?}",
            app.drag
        );
        let _ = ctx.run(
            touch_raw(vec![egui::Event::PointerButton {
                pos: tap,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }]),
            |c| app.ui_canvas(c, false),
        );
        assert_eq!(app.scene.bodies.len(), initial_bodies + 2);
        assert_eq!(app.scene.pins.len(), initial_pins + 1);

        // 2. Horizontal drag with Seesaw tool creates a custom-span seesaw.
        let start = Pos2::new(200.0, 350.0);
        let end = Pos2::new(560.0, 350.0);
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::PointerMoved(start),
                egui::Event::PointerButton {
                    pos: start,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ]),
            |c| app.ui_canvas(c, false),
        );
        let _ = ctx.run(
            touch_raw(vec![
                egui::Event::PointerMoved(end),
                egui::Event::PointerButton {
                    pos: end,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
            ]),
            |c| app.ui_canvas(c, false),
        );
        assert_eq!(app.scene.bodies.len(), initial_bodies + 4);
        assert_eq!(app.scene.pins.len(), initial_pins + 2);
        let plank = app.scene.bodies.last().unwrap();
        assert!(matches!(plank.shape, Shape::Box { width, .. } if width > 5.5));
    }
}
