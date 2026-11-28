use crate::canvas::{
    draw_arrow, draw_badge, draw_cable_preview, draw_scene, draw_spring_coil, hit_test, palette,
    resolve_anchor, Camera, Selection, ViewOptions,
};
use crate::math::Vec2;
use crate::model::{
    Anchor, AppliedForce, Body, Cable, PinJoint, PulleyWaypoint, Rod, Scene, Shape, SimTelemetry,
    Spring,
};
use crate::physics::{compute_cable_geometry, compute_static_telemetry, step_scene};
use crate::presets::{build_preset, PresetId};
use crate::updater::{
    relaunch, spawn_check, spawn_install, UpdateEvent, UpdateStatus, CURRENT_VERSION, GITHUB_REPO,
};
use eframe::egui::{self, Color32, Key, Pos2, Rect, Sense, Stroke, TextureHandle, Vec2 as EguiVec2};
use std::sync::mpsc::Receiver;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tool {
    Select,
    Box,
    Circle,
    Ramp,
    Wall,
    Pulley,
    Spring,
    Cable,
    Rod,
    Pin,
    Force,
}

impl Tool {
    const ALL: &'static [(Tool, &'static str, &'static str)] = &[
        (Tool::Select, "Select", "V"),
        (Tool::Box, "Box", "B"),
        (Tool::Circle, "Ball", "C"),
        (Tool::Ramp, "Ramp", "R"),
        (Tool::Wall, "Wall", "W"),
        (Tool::Pulley, "Pulley", "P"),
        (Tool::Spring, "Spring", "S"),
        (Tool::Cable, "Cable", "L"),
        (Tool::Rod, "Rod", "D"),
        (Tool::Pin, "Pin", "H"),
        (Tool::Force, "Force", "F"),
    ];

    fn hint(self) -> &'static str {
        match self {
            Tool::Select => "Click to select, drag bodies to move, Delete to remove, Middle/Right-drag to pan, Scroll to zoom",
            Tool::Box => "Click and drag to draw a dynamic block",
            Tool::Circle => "Click center and drag outward to draw a ball",
            Tool::Ramp => "Click and drag to draw an inclined plane (drag left-to-right or right-to-left to flip)",
            Tool::Wall => "Click and drag to draw a fixed wall, floor, or platform",
            Tool::Pulley => "Click to place a pulley wheel (toggle Fixed/Movable in Inspector)",
            Tool::Spring => "Click anchor A and drag to anchor B to attach a spring (resort)",
            Tool::Cable => "Click start anchor, optionally click pulleys to wrap around, then click end anchor (Esc cancels)",
            Tool::Rod => "Click anchor A and drag to anchor B to attach a rigid rod",
            Tool::Pin => "Click on a body (or two overlapping bodies) to place a hinge pin",
            Tool::Force => "Click a body and drag outward to apply a constant force vector",
        }
    }
}

#[derive(Debug, Clone)]
enum DragState {
    None,
    Pan {
        last_screen: Pos2,
    },
    MoveBody {
        body_id: u64,
        grab_offset: Vec2,
        pushed_undo: bool,
    },
    CreateBox {
        start: Vec2,
        is_wall: bool,
    },
    CreateCircle {
        center: Vec2,
    },
    CreateRamp {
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
    CreateForce {
        body_id: u64,
        local_point: Vec2,
        start_world: Vec2,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GraphChannel {
    Position,
    Velocity,
    Acceleration,
    Energy,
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
    drag: DragState,
    selection: Option<Selection>,
    camera: Camera,
    need_fit: bool,
    view: ViewOptions,

    show_graphs: bool,
    graph_channel: GraphChannel,
    status_msg: Option<(String, f64)>,

    logo_tex: Option<TextureHandle>,
    show_about: bool,
    update_status: UpdateStatus,
    update_rx: Option<Receiver<UpdateEvent>>,
}

impl RustedPhysicsApp {
    pub fn new(cc: &eframe::CreationContext<'_>, initial_scene: Option<Scene>) -> Self {
        let scene = initial_scene.unwrap_or_else(|| build_preset(PresetId::InclinedPlanePulley));
        let initial_snapshot = scene.clone();
        let mut telemetry = SimTelemetry::default();
        compute_static_telemetry(&scene, &mut telemetry);

        let logo_tex = eframe::icon_data::from_png_bytes(include_bytes!(
            "../assets/rusted-physics.png"
        ))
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

        // Kick off a non-blocking GitHub update check on startup.
        let update_rx = Some(spawn_check());

        Self {
            scene,
            initial_snapshot,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            telemetry,
            running: false,
            time_scale: 1.0,
            accumulator: 0.0,
            tool: Tool::Select,
            drag: DragState::None,
            selection: None,
            camera: Camera::default(),
            need_fit: true,
            view: ViewOptions::default(),
            show_graphs: false,
            graph_channel: GraphChannel::Velocity,
            status_msg: None,
            logo_tex,
            show_about: false,
            update_status: UpdateStatus::Checking,
            update_rx,
        }
    }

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

    fn ui_about_and_updater(&mut self, ctx: &egui::Context) {
        if !self.show_about {
            return;
        }
        let mut open = self.show_about;
        let mut close_clicked = false;
        egui::Window::new("Rusted Physics — About & Updates")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_width(380.0)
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
                            Color32::from_rgb(24, 154, 88),
                            format!("You are up to date (v{latest})."),
                        );
                    }
                    UpdateStatus::Available(rel) => {
                        ui.colored_label(
                            Color32::from_rgb(234, 88, 12),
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
                            if ui.button(format!("⬇ Download & Install {}", rel.tag_name)).clicked()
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
                            Color32::from_rgb(24, 154, 88),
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
                        ui.colored_label(Color32::from_rgb(214, 52, 52), err);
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
            });
        self.show_about = open && !close_clicked;
    }

    fn set_status(&mut self, msg: impl Into<String>) {
        self.status_msg = Some((msg.into(), 4.0));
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

    fn delete_selected(&mut self) {
        let Some(sel) = self.selection.take() else {
            return;
        };
        self.push_undo();
        match sel {
            Selection::Body(id) => self.scene.remove_body(id),
            Selection::Spring(id) => self.scene.springs.retain(|s| s.id != id),
            Selection::Cable(id) => self.scene.cables.retain(|c| c.id != id),
            Selection::Rod(id) => self.scene.rods.retain(|r| r.id != id),
            Selection::Pin(id) => self.scene.pins.retain(|p| p.id != id),
            Selection::Force(id) => self.scene.forces.retain(|f| f.id != id),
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
        ctx.input(|i| {
            if i.key_pressed(Key::Space) {
                if !self.running && self.telemetry.sim_time == 0.0 {
                    self.initial_snapshot = self.scene.clone();
                }
                self.running = !self.running;
            }
            if i.key_pressed(Key::Escape) {
                self.drag = DragState::None;
                self.tool = Tool::Select;
            }
            if i.key_pressed(Key::Delete) || i.key_pressed(Key::Backspace) {
                self.delete_selected();
            }
            if i.modifiers.ctrl && i.key_pressed(Key::Z) {
                if i.modifiers.shift {
                    self.redo();
                } else {
                    self.undo();
                }
            }
            if i.modifiers.ctrl && i.key_pressed(Key::Y) {
                self.redo();
            }
            if !i.modifiers.ctrl && !i.modifiers.alt {
                if i.key_pressed(Key::V) { self.tool = Tool::Select; self.drag = DragState::None; }
                if i.key_pressed(Key::B) { self.tool = Tool::Box; self.drag = DragState::None; }
                if i.key_pressed(Key::C) { self.tool = Tool::Circle; self.drag = DragState::None; }
                if i.key_pressed(Key::R) { self.tool = Tool::Ramp; self.drag = DragState::None; }
                if i.key_pressed(Key::W) { self.tool = Tool::Wall; self.drag = DragState::None; }
                if i.key_pressed(Key::P) { self.tool = Tool::Pulley; self.drag = DragState::None; }
                if i.key_pressed(Key::S) { self.tool = Tool::Spring; self.drag = DragState::None; }
                if i.key_pressed(Key::L) { self.tool = Tool::Cable; self.drag = DragState::None; }
                if i.key_pressed(Key::D) { self.tool = Tool::Rod; self.drag = DragState::None; }
                if i.key_pressed(Key::H) { self.tool = Tool::Pin; self.drag = DragState::None; }
                if i.key_pressed(Key::F) { self.tool = Tool::Force; self.drag = DragState::None; }
            }
        });
    }

    fn save_dialog(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Save Physics Problem")
            .add_filter("Rusted Physics Scene JSON", &["json"])
            .set_file_name("problem.json")
            .save_file()
        {
            match serde_json::to_string_pretty(&self.scene) {
                Ok(json) => match std::fs::write(&path, json) {
                    Ok(()) => self.set_status(format!("Saved {}", path.display())),
                    Err(e) => self.set_status(format!("Save error: {e}")),
                },
                Err(e) => self.set_status(format!("Serialize error: {e}")),
            }
        }
    }

    fn load_dialog(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Open Physics Problem")
            .add_filter("Rusted Physics Scene JSON", &["json"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => match serde_json::from_str::<Scene>(&text) {
                    Ok(scene) => {
                        self.load_scene(scene);
                        self.set_status(format!("Loaded {}", path.display()));
                    }
                    Err(e) => self.set_status(format!("Invalid scene file: {e}")),
                },
                Err(e) => self.set_status(format!("Read error: {e}")),
            }
        }
    }

    fn ui_top_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("top_bar").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                // App SVG logo + brand badge (opens About & GitHub Auto-Updater).
                let brand_resp = ui
                    .horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;
                        if let Some(tex) = &self.logo_tex {
                            let img_resp = ui.add(
                                egui::Image::new((tex.id(), EguiVec2::new(24.0, 24.0)))
                                    .corner_radius(5.0)
                                    .sense(Sense::click()),
                            );
                            if img_resp.clicked() {
                                self.show_about = true;
                            }
                        }
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new("Rusted Physics").strong(),
                                )
                                .frame(false),
                            )
                            .on_hover_text(format!(
                                "Rusted Physics v{CURRENT_VERSION} — Click for About & Updates"
                            ))
                            .clicked()
                        {
                            self.show_about = true;
                        }
                    })
                    .response;
                let _ = brand_resp;

                ui.separator();

                // Playback controls.
                let play_lbl = if self.running { "⏸ Pause" } else { "▶ Play" };
                if ui.button(play_lbl).on_hover_text("Play / Pause (Space)").clicked() {
                    if !self.running && self.telemetry.sim_time == 0.0 {
                        self.initial_snapshot = self.scene.clone();
                    }
                    self.running = !self.running;
                }
                if ui.button("⏭ Step").on_hover_text("Advance 1/60s").clicked() {
                    if self.telemetry.sim_time == 0.0 {
                        self.initial_snapshot = self.scene.clone();
                    }
                    self.running = false;
                    step_scene(&mut self.scene, &mut self.telemetry, 1.0 / 60.0);
                }
                if ui.button("⏮ Reset").on_hover_text("Restore initial drawn state").clicked() {
                    self.reset_sim();
                }

                ui.separator();
                egui::ComboBox::from_id_salt("speed_combo")
                    .width(58.0)
                    .selected_text(format!("{}x", self.time_scale))
                    .show_ui(ui, |ui| {
                        for &spd in &[0.1, 0.25, 0.5, 1.0, 2.0] {
                            ui.selectable_value(&mut self.time_scale, spd, format!("{spd}x"));
                        }
                    });
                ui.monospace(format!("t = {:.2} s", self.telemetry.sim_time));

                ui.separator();

                // Presets dropdown.
                egui::ComboBox::from_id_salt("preset_combo")
                    .width(210.0)
                    .selected_text(&self.scene.name)
                    .show_ui(ui, |ui| {
                        for &preset in PresetId::ALL {
                            if ui.selectable_label(false, preset.title()).clicked() {
                                self.load_scene(build_preset(preset));
                            }
                        }
                    });

                ui.separator();
                if ui.button("Save").clicked() {
                    self.save_dialog();
                }
                if ui.button("Open").clicked() {
                    self.load_dialog();
                }
                if ui
                    .add_enabled(!self.undo_stack.is_empty(), egui::Button::new("Undo"))
                    .clicked()
                {
                    self.undo();
                }
                if ui
                    .add_enabled(!self.redo_stack.is_empty(), egui::Button::new("Redo"))
                    .clicked()
                {
                    self.redo();
                }
                if ui.button("Fit").on_hover_text("Frame entire problem").clicked() {
                    self.need_fit = true;
                }

                ui.separator();
                ui.toggle_value(&mut self.view.show_fbd, "FBD Forces");
                ui.toggle_value(&mut self.view.show_vel_acc, "v / a");
                ui.toggle_value(&mut self.view.show_trails, "Trails");
                ui.toggle_value(&mut self.view.snap_to_grid, "Snap");
                ui.toggle_value(&mut self.show_graphs, "Graphs");
                let theme_lbl = if self.view.dark_theme { "☀ Light" } else { "🌙 Dark" };
                if ui.button(theme_lbl).clicked() {
                    self.view.dark_theme = !self.view.dark_theme;
                }

                // Auto-updater status button.
                match &self.update_status {
                    UpdateStatus::Available(rel) => {
                        let btn = egui::Button::new(
                            egui::RichText::new(format!("⬇ Update {}", rel.tag_name))
                                .color(Color32::WHITE)
                                .strong(),
                        )
                        .fill(Color32::from_rgb(234, 88, 12));
                        if ui.add(btn).clicked() {
                            self.show_about = true;
                        }
                    }
                    UpdateStatus::Downloading { .. } => {
                        if ui.button("⬇ Updating...").clicked() {
                            self.show_about = true;
                        }
                    }
                    UpdateStatus::ReadyToRestart { version, .. } => {
                        let btn = egui::Button::new(
                            egui::RichText::new(format!("↻ Restart v{version}"))
                                .color(Color32::WHITE)
                                .strong(),
                        )
                        .fill(Color32::from_rgb(24, 154, 88));
                        if ui.add(btn).clicked() {
                            self.show_about = true;
                        }
                    }
                    _ => {
                        if ui
                            .button("↻ Updates")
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
            });

            ui.separator();

            // Drawing tools row.
            ui.horizontal_wrapped(|ui| {
                ui.label("Draw:");
                for &(tool, name, key) in Tool::ALL {
                    let active = self.tool == tool;
                    let resp = ui
                        .selectable_label(active, format!("{name} ({key})"))
                        .on_hover_text(tool.hint());
                    if resp.clicked() {
                        self.tool = tool;
                        self.drag = DragState::None;
                    }
                }
            });
        });
    }

    fn ui_status_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::bottom("status_bar").show(ctx, |ui| {
            ui.horizontal(|ui| {
                if let Some((msg, _)) = &self.status_msg {
                    ui.colored_label(Color32::from_rgb(217, 119, 6), msg);
                    ui.separator();
                }
                ui.label(self.tool.hint());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let e_tot = self.telemetry.total_ek
                        + self.telemetry.total_ep_grav
                        + self.telemetry.total_ep_elastic;
                    ui.monospace(format!(
                        "Ek={:.1}J  Ep={:.1}J  Eel={:.1}J  Etot={:.1}J",
                        self.telemetry.total_ek,
                        self.telemetry.total_ep_grav,
                        self.telemetry.total_ep_elastic,
                        e_tot
                    ));
                });
            });
        });
    }

    fn ui_inspector(&mut self, ctx: &egui::Context) {
        egui::SidePanel::right("inspector")
            .resizable(true)
            .default_width(275.0)
            .min_width(230.0)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    let Some(sel) = self.selection else {
                        self.ui_world_inspector(ui);
                        return;
                    };

                    let mut edited = false;
                    let mut want_delete = false;

                    match sel {
                        Selection::Body(id) => {
                            if let Some(b) = self.scene.body_mut(id) {
                                ui.heading(format!("Body: {}", b.label));
                                ui.separator();
                                edited |= ui.text_edit_singleline(&mut b.label).changed();
                                edited |= ui.checkbox(&mut b.is_static, "Fixed (Static)").changed();
                                if !b.is_static {
                                    edited |= ui.checkbox(&mut b.lock_rotation, "Lock Rotation").changed();
                                }
                                edited |= ui.checkbox(&mut b.collidable, "Collidable").changed();

                                egui::Grid::new("body_props").num_columns(2).striped(true).show(ui, |ui| {
                                    if !b.is_static {
                                        ui.label("Mass m (kg)");
                                        edited |= ui.add(egui::DragValue::new(&mut b.mass).speed(0.1).range(0.05..=500.0)).changed();
                                        ui.end_row();
                                    }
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
                                    }

                                    ui.label("Static μs");
                                    edited |= ui.add(egui::DragValue::new(&mut b.mu_s).speed(0.01).range(0.0..=2.0)).changed();
                                    ui.end_row();
                                    ui.label("Kinetic μk");
                                    edited |= ui.add(egui::DragValue::new(&mut b.mu_k).speed(0.01).range(0.0..=2.0)).changed();
                                    ui.end_row();
                                    ui.label("Restitution e");
                                    edited |= ui.add(egui::DragValue::new(&mut b.restitution).speed(0.01).range(0.0..=1.0)).changed();
                                    ui.end_row();

                                    // Shape-specific dimensions.
                                    match &mut b.shape {
                                        Shape::Box { width, height } => {
                                            ui.label("Width (m)");
                                            edited |= ui.add(egui::DragValue::new(width).speed(0.05).range(0.15..=40.0)).changed();
                                            ui.end_row();
                                            ui.label("Height (m)");
                                            edited |= ui.add(egui::DragValue::new(height).speed(0.05).range(0.15..=40.0)).changed();
                                            ui.end_row();
                                        }
                                        Shape::Circle { radius } | Shape::Pulley { radius } => {
                                            ui.label("Radius (m)");
                                            edited |= ui.add(egui::DragValue::new(radius).speed(0.03).range(0.1..=10.0)).changed();
                                            ui.end_row();
                                        }
                                        Shape::Ramp { base, height, flip } => {
                                            ui.label("Base (m)");
                                            edited |= ui.add(egui::DragValue::new(base).speed(0.1).range(0.4..=30.0)).changed();
                                            ui.end_row();
                                            ui.label("Height (m)");
                                            edited |= ui.add(egui::DragValue::new(height).speed(0.1).range(0.2..=20.0)).changed();
                                            ui.end_row();
                                            let mut alpha = height.atan2(*base).to_degrees();
                                            ui.label("Slope α (°)");
                                            if ui.add(egui::DragValue::new(&mut alpha).speed(0.5).range(5.0..=80.0)).changed() {
                                                *height = *base * alpha.to_radians().tan();
                                                edited = true;
                                            }
                                            ui.end_row();
                                            ui.label("Flip Slope");
                                            edited |= ui.checkbox(flip, "").changed();
                                            ui.end_row();
                                        }
                                    }
                                });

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
                                });

                                // Live physics telemetry readout!
                                if let Some(bt) = self.telemetry.bodies.get(&id) {
                                    ui.separator();
                                    ui.strong("Live Forces & Kinematics");
                                    let speed = b.vel.length();
                                    egui::Grid::new("body_tel").num_columns(2).striped(true).show(ui, |ui| {
                                        ui.label("|v|"); ui.monospace(format!("{:.3} m/s", speed)); ui.end_row();
                                        ui.label("|a|"); ui.monospace(format!("{:.3} m/s²", bt.accel.length())); ui.end_row();
                                        ui.label("G (Weight)"); ui.monospace(format!("{:.2} N", bt.gravity.length())); ui.end_row();
                                        ui.label("N (Normal)"); ui.monospace(format!("{:.2} N", bt.normal.length())); ui.end_row();
                                        ui.label("Ff (Friction)"); ui.monospace(format!("{:.2} N", bt.friction.length())); ui.end_row();
                                        ui.label("T (Tension)"); ui.monospace(format!("{:.2} N", bt.tension.length())); ui.end_row();
                                        ui.label("Fe (Spring)"); ui.monospace(format!("{:.2} N", bt.elastic.length())); ui.end_row();
                                        ui.label("F (Applied)"); ui.monospace(format!("{:.2} N", bt.applied.length())); ui.end_row();
                                        ui.label("F_net"); ui.monospace(format!("{:.2} N", bt.net.length())); ui.end_row();
                                        ui.label("Ek / Ep"); ui.monospace(format!("{:.1} / {:.1} J", bt.kinetic_energy, bt.potential_energy)); ui.end_row();
                                    });
                                }

                                ui.separator();
                                if ui.button("🗑 Delete Body").clicked() {
                                    want_delete = true;
                                }
                            } else {
                                self.selection = None;
                            }
                        }
                        Selection::Spring(id) => {
                            if let Some(s) = self.scene.springs.iter_mut().find(|x| x.id == id) {
                                ui.heading(format!("Spring (Resort): {}", s.label));
                                ui.separator();
                                edited |= ui.text_edit_singleline(&mut s.label).changed();
                                egui::Grid::new("spring_props").num_columns(2).striped(true).show(ui, |ui| {
                                    ui.label("Stiffness k (N/m)");
                                    edited |= ui.add(egui::DragValue::new(&mut s.k).speed(0.5).range(0.1..=5000.0)).changed();
                                    ui.end_row();
                                    ui.label("Rest length L0 (m)");
                                    edited |= ui.add(egui::DragValue::new(&mut s.rest_length).speed(0.05).range(0.05..=30.0)).changed();
                                    ui.end_row();
                                    ui.label("Damping c (N·s/m)");
                                    edited |= ui.add(egui::DragValue::new(&mut s.damping).speed(0.05).range(0.0..=200.0)).changed();
                                    ui.end_row();
                                });
                                edited |= ui.checkbox(&mut s.tension_only, "Tension-only (Elastic cord)").changed();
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
                            let tension = self.telemetry.cables.get(&id).map(|c| (c.tension, c.is_taut));
                            if let Some(c) = self.scene.cables.iter_mut().find(|x| x.id == id) {
                                ui.heading(format!("Cable: {}", c.label));
                                ui.separator();
                                edited |= ui.text_edit_singleline(&mut c.label).changed();
                                egui::Grid::new("cable_props").num_columns(2).striped(true).show(ui, |ui| {
                                    ui.label("Max Length L (m)");
                                    edited |= ui.add(egui::DragValue::new(&mut c.length).speed(0.05).range(0.1..=50.0)).changed();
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
                                    ui.monospace(format!("Tension T = {:.2} N", t));
                                }
                                ui.separator();
                                if ui.button("🗑 Delete Cable").clicked() {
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
                                    edited |= ui.add(egui::DragValue::new(&mut r.length).speed(0.05).range(0.1..=30.0)).changed();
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
                                ui.heading(format!("Pin / Hinge: {}", p.label));
                                ui.separator();
                                edited |= ui.text_edit_singleline(&mut p.label).changed();
                                if let Some(pt) = self.telemetry.pins.get(&id) {
                                    ui.monospace(format!("Reaction |R| = {:.2} N", pt.reaction.length()));
                                    ui.monospace(format!("Rx={:.2} N, Ry={:.2} N", pt.reaction.x, pt.reaction.y));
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
                                egui::Grid::new("force_props").num_columns(2).striped(true).show(ui, |ui| {
                                    ui.label("Magnitude F (N)");
                                    edited |= ui.add(egui::DragValue::new(&mut f.magnitude).speed(0.5).range(0.0..=2000.0)).changed();
                                    ui.end_row();
                                    ui.label("Angle θ (°)");
                                    edited |= ui.add(egui::DragValue::new(&mut f.angle_deg).speed(1.0).range(-360.0..=360.0)).changed();
                                    ui.end_row();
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
                    }

                    if want_delete {
                        self.delete_selected();
                    } else if edited {
                        self.commit_edit();
                    }
                });
            });
    }

    fn ui_world_inspector(&mut self, ui: &mut egui::Ui) {
        ui.heading("World & Solver");
        ui.separator();

        let mut edited = false;
        egui::Grid::new("world_props").num_columns(2).striped(true).show(ui, |ui| {
            ui.label("Gravity g (m/s²)");
            edited |= ui
                .add(egui::DragValue::new(&mut self.scene.settings.gravity).speed(0.05).range(0.0..=30.0))
                .changed();
            ui.end_row();

            ui.label("Air drag (1/s)");
            edited |= ui
                .add(egui::DragValue::new(&mut self.scene.settings.air_drag).speed(0.01).range(0.0..=5.0))
                .changed();
            ui.end_row();

            ui.label("Substeps / frame");
            edited |= ui
                .add(egui::DragValue::new(&mut self.scene.settings.substeps).range(8..=96))
                .changed();
            ui.end_row();

            ui.label("Grid snap (m)");
            ui.add(egui::DragValue::new(&mut self.view.grid_step).speed(0.05).range(0.1..=2.0));
            ui.end_row();

            ui.label("Vector scale");
            ui.add(egui::Slider::new(&mut self.view.force_scale, 0.8..=10.0));
            ui.end_row();
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("g presets:");
            if ui.small_button("9.81").clicked() {
                self.scene.settings.gravity = 9.81;
                edited = true;
            }
            if ui.small_button("10.0").clicked() {
                self.scene.settings.gravity = 10.0;
                edited = true;
            }
            if ui.small_button("Moon").clicked() {
                self.scene.settings.gravity = 1.62;
                edited = true;
            }
            if ui.small_button("0 (Space)").clicked() {
                self.scene.settings.gravity = 0.0;
                edited = true;
            }
        });

        ui.checkbox(&mut self.view.show_grid, "Show Grid");
        ui.checkbox(&mut self.view.show_fbd_labels, "Force Labels (N)");

        ui.separator();
        ui.strong("Scene Objects");
        ui.label(format!(
            "{} bodies · {} springs · {} cables · {} rods · {} pins · {} forces",
            self.scene.bodies.len(),
            self.scene.springs.len(),
            self.scene.cables.len(),
            self.scene.rods.len(),
            self.scene.pins.len(),
            self.scene.forces.len()
        ));

        ui.separator();
        ui.strong("Force Legend");
        let legend = [
            ("G  Weight (mg)", Color32::from_rgb(214, 52, 52)),
            ("N  Normal reaction", Color32::from_rgb(24, 154, 88)),
            ("Ff Friction", Color32::from_rgb(217, 119, 6)),
            ("T  Cable tension", Color32::from_rgb(124, 58, 237)),
            ("Fe Spring force", Color32::from_rgb(192, 38, 211)),
            ("R  Pin / Rod reaction", Color32::from_rgb(13, 148, 136)),
        ];
        for (txt, col) in legend {
            ui.colored_label(col, txt);
        }

        if edited {
            self.commit_edit();
        }
    }

    fn ui_graph_drawer(&mut self, ctx: &egui::Context) {
        if !self.show_graphs {
            return;
        }
        egui::TopBottomPanel::bottom("graphs_panel")
            .resizable(true)
            .default_height(175.0)
            .min_height(120.0)
            .show(ctx, |ui| {
                // Pick selected body or first dynamic body.
                let body_id = match self.selection {
                    Some(Selection::Body(id)) => Some(id),
                    _ => self.scene.bodies.iter().find(|b| !b.is_static).map(|b| b.id),
                };

                ui.horizontal(|ui| {
                    ui.strong("Live Graph:");
                    if let Some(id) = body_id {
                        if let Some(b) = self.scene.body(id) {
                            ui.label(format!("[{}]", b.label));
                        }
                    }
                    ui.selectable_value(&mut self.graph_channel, GraphChannel::Position, "Position (x, y)");
                    ui.selectable_value(&mut self.graph_channel, GraphChannel::Velocity, "Speed |v|");
                    ui.selectable_value(&mut self.graph_channel, GraphChannel::Acceleration, "Accel |a|");
                    ui.selectable_value(&mut self.graph_channel, GraphChannel::Energy, "Energy (Ek, Ep)");
                });

                let avail = ui.available_size();
                let (rect, _) = ui.allocate_exact_size(avail, Sense::hover());
                let painter = ui.painter_at(rect);
                let pal = palette(self.view.dark_theme);
                painter.rect_filled(rect, 4.0, pal.bg);
                painter.rect_stroke(rect, 4.0, Stroke::new(1.0_f32, pal.grid_major), egui::StrokeKind::Inside);

                let Some(id) = body_id else {
                    painter.text(
                        rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "Add or select a dynamic body to plot graphs",
                        egui::FontId::proportional(12.0),
                        pal.ink_muted,
                    );
                    return;
                };
                let Some(hist) = self.telemetry.body_history.get(&id) else {
                    painter.text(
                        rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "Press Play to record live telemetry",
                        egui::FontId::proportional(12.0),
                        pal.ink_muted,
                    );
                    return;
                };
                if hist.len() < 2 {
                    return;
                }

                let t_min = hist.front().unwrap().t;
                let t_max = hist.back().unwrap().t.max(t_min + 0.1);
                let series: Vec<(&str, Color32, Vec<(f64, f64)>)> = match self.graph_channel {
                    GraphChannel::Position => vec![
                        ("x(t) m", Color32::from_rgb(37, 99, 235), hist.iter().map(|s| (s.t, s.x)).collect()),
                        ("y(t) m", Color32::from_rgb(22, 163, 74), hist.iter().map(|s| (s.t, s.y)).collect()),
                    ],
                    GraphChannel::Velocity => vec![
                        ("|v|(t) m/s", Color32::from_rgb(14, 165, 233), hist.iter().map(|s| (s.t, s.speed)).collect()),
                    ],
                    GraphChannel::Acceleration => vec![
                        ("|a|(t) m/s²", Color32::from_rgb(236, 72, 153), hist.iter().map(|s| (s.t, s.accel)).collect()),
                    ],
                    GraphChannel::Energy => vec![
                        ("Ek (J)", Color32::from_rgb(234, 88, 12), hist.iter().map(|s| (s.t, s.ek)).collect()),
                        ("Ep (J)", Color32::from_rgb(124, 58, 237), hist.iter().map(|s| (s.t, s.ep)).collect()),
                    ],
                };

                let mut v_min = f64::INFINITY;
                let mut v_max = f64::NEG_INFINITY;
                for (_, _, pts) in &series {
                    for &(_, v) in pts {
                        v_min = v_min.min(v);
                        v_max = v_max.max(v);
                    }
                }
                if (v_max - v_min).abs() < 0.2 {
                    v_min -= 0.5;
                    v_max += 0.5;
                } else {
                    let pad = (v_max - v_min) * 0.1;
                    v_min -= pad;
                    v_max += pad;
                }

                let plot = rect.shrink2(EguiVec2::new(52.0, 14.0));
                painter.line_segment(
                    [Pos2::new(plot.left(), plot.bottom()), Pos2::new(plot.right(), plot.bottom())],
                    Stroke::new(1.0_f32, pal.axis),
                );
                painter.line_segment(
                    [Pos2::new(plot.left(), plot.top()), Pos2::new(plot.left(), plot.bottom())],
                    Stroke::new(1.0_f32, pal.axis),
                );
                painter.text(
                    Pos2::new(plot.left() - 4.0, plot.top()),
                    egui::Align2::RIGHT_TOP,
                    format!("{:.2}", v_max),
                    egui::FontId::monospace(10.0),
                    pal.ink_muted,
                );
                painter.text(
                    Pos2::new(plot.left() - 4.0, plot.bottom()),
                    egui::Align2::RIGHT_BOTTOM,
                    format!("{:.2}", v_min),
                    egui::FontId::monospace(10.0),
                    pal.ink_muted,
                );

                for (idx, (lbl, col, pts)) in series.iter().enumerate() {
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
                        format!("{lbl}: {latest:.2}"),
                        egui::FontId::monospace(10.5),
                        *col,
                    );
                }
            });
    }

    fn ui_canvas(&mut self, ctx: &egui::Context) {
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

                // Zoom with mouse wheel toward pointer.
                if response.hovered() {
                    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                    if scroll.abs() > 0.1 {
                        if let Some(pos) = ui.input(|i| i.pointer.hover_pos()) {
                            let factor = (1.0 + scroll as f64 * 0.0022).clamp(0.7, 1.4);
                            self.camera.zoom_at(pos, rect, factor);
                        }
                    }
                }

                // Handle pointer interactions (pan, select/move, draw tools).
                self.handle_canvas_input(ui, rect, &response);

                // Render scene.
                draw_scene(
                    &painter,
                    rect,
                    &self.scene,
                    &self.telemetry,
                    &self.camera,
                    &self.view,
                    self.selection,
                );

                // Render active tool preview & anchor snap marker.
                if let Some(hover_screen) = ui.input(|i| i.pointer.hover_pos()) {
                    if rect.contains(hover_screen) {
                        self.draw_tool_preview(&painter, rect, hover_screen);
                    }
                }
            });
    }

    fn handle_canvas_input(&mut self, ui: &egui::Ui, rect: Rect, response: &egui::Response) {
        let pointer_pos = ui.input(|i| i.pointer.interact_pos().or(i.pointer.hover_pos()));
        let primary_down = ui.input(|i| i.pointer.primary_pressed());
        let primary_released = ui.input(|i| i.pointer.primary_released());
        let pan_pressed = ui.input(|i| {
            i.pointer.button_pressed(egui::PointerButton::Middle) || i.pointer.secondary_pressed()
        });
        let pan_down = ui.input(|i| {
            i.pointer.button_down(egui::PointerButton::Middle) || i.pointer.secondary_down()
        });

        if pan_pressed && response.hovered() {
            if let Some(pos) = pointer_pos {
                self.drag = DragState::Pan { last_screen: pos };
                return;
            }
        }
        if let DragState::Pan { last_screen } = self.drag {
            if pan_down {
                if let Some(pos) = pointer_pos {
                    let delta = pos - last_screen;
                    self.camera.center.x -= delta.x as f64 / self.camera.ppm;
                    self.camera.center.y += delta.y as f64 / self.camera.ppm;
                    self.drag = DragState::Pan { last_screen: pos };
                }
            } else {
                self.drag = DragState::None;
            }
            return;
        }

        let Some(screen_pos) = pointer_pos else {
            return;
        };
        let world_pos = self.camera.screen_to_world(screen_pos, rect);

        // Ongoing cable routing handles clicks distinctly from drag tools.
        if let DragState::CreateCable {
            start_anchor,
            start_world,
            mut pulleys,
            mut dragged,
        } = self.drag.clone()
        {
            if ui.input(|i| i.pointer.primary_down()) && world_pos.distance(start_world) > 16.0 / self.camera.ppm {
                dragged = true;
            }
            // If user dragged and released directly onto a destination, complete direct cable.
            let should_finish_drag = primary_released && dragged && pulleys.is_empty();
            let clicked_next = primary_down && response.hovered();

            if clicked_next || should_finish_drag {
                // Check if user clicked a pulley to route over (only on discrete click).
                if clicked_next {
                    if let Some(pulley_body) = self
                        .scene
                        .bodies
                        .iter()
                        .rev()
                        .find(|b| matches!(b.shape, Shape::Pulley { .. }) && b.contains_world_point(world_pos))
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

                let (end_anchor, end_world) =
                    resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, false);
                if end_world.distance(start_world) > 0.1 || !pulleys.is_empty() {
                    // Auto-orient each pulley's wrap side naturally from geometry!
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
                        color: [60, 68, 82],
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

        if primary_down && response.hovered() {
            match self.tool {
                Tool::Select => {
                    let hit = hit_test(&self.scene, &self.telemetry, world_pos, &self.camera, &self.view);
                    self.selection = hit;
                    if let Some(Selection::Body(id)) = hit {
                        if let Some(pos) = self.scene.body(id).map(|b| b.pos) {
                            self.drag = DragState::MoveBody {
                                body_id: id,
                                grab_offset: pos - world_pos,
                                pushed_undo: false,
                            };
                        }
                    }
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
                Tool::Circle => {
                    self.drag = DragState::CreateCircle {
                        center: self.snap_point(world_pos),
                    };
                }
                Tool::Ramp => {
                    self.drag = DragState::CreateRamp {
                        start: self.snap_point(world_pos),
                    };
                }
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
                    let (a, wp) = resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                    self.drag = DragState::CreateLink {
                        start_anchor: a,
                        start_world: wp,
                        is_spring: true,
                    };
                }
                Tool::Rod => {
                    let (a, wp) = resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, true);
                    self.drag = DragState::CreateLink {
                        start_anchor: a,
                        start_world: wp,
                        is_spring: false,
                    };
                }
                Tool::Cable => {
                    let (a, wp) = resolve_anchor(&self.scene, world_pos, &self.camera, &self.view, false);
                    self.drag = DragState::CreateCable {
                        start_anchor: a,
                        start_world: wp,
                        pulleys: Vec::new(),
                        dragged: false,
                    };
                }
                Tool::Pin => {
                    // Find up to two bodies containing world_pos.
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
                        self.scene.pins.push(PinJoint {
                            id: pid,
                            label: format!("H{}", self.scene.pins.len() + 1),
                            a: anchor_a,
                            b: anchor_b,
                        });
                        self.selection = Some(Selection::Pin(pid));
                        self.commit_edit();
                    } else {
                        self.set_status("Click on a body to attach a pin / hinge");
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
            }
        }

        // Ongoing MoveBody drag.
        if let DragState::MoveBody {
            body_id,
            grab_offset,
            pushed_undo,
        } = self.drag
        {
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
                    if let Some(b) = self.scene.body_mut(body_id) {
                        b.pos = target;
                        b.vel = Vec2::ZERO;
                        b.omega = 0.0;
                    }
                    for c in &mut self.scene.cables {
                        for pw in &mut c.pulleys {
                            pw.wrapped = true;
                        }
                    }
                    self.commit_edit();
                }
            } else {
                self.drag = DragState::None;
            }
            return;
        }

        // Finish drag-creation tools on primary release.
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
                    }
                    self.scene.bodies.push(body);
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
                }
                DragState::CreateCircle { center } => {
                    let end = self.snap_point(world_pos);
                    let r = center.distance(end).max(0.35);
                    self.push_undo();
                    let id = self.scene.alloc_id();
                    let body = Body::new(
                        id,
                        format!("B{}", self.scene.bodies.len() + 1),
                        Shape::Circle { radius: r },
                        center,
                    );
                    self.scene.bodies.push(body);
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
                    // Centroid offset from bounding-box bottom-left:
                    // flip=false: right angle at left -> centroid x = min_x + base/3
                    // flip=true:  right angle at right -> centroid x = min_x + 2*base/3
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
                        format!("Ramp {:.0}°", angle_deg),
                        Shape::Ramp { base, height, flip },
                        Vec2::new(cx, cy),
                    );
                    self.scene.bodies.push(ramp);
                    self.selection = Some(Selection::Body(id));
                    self.commit_edit();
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
                                color: [212, 118, 28],
                            });
                            self.selection = Some(Selection::Spring(id));
                        } else {
                            self.scene.rods.push(Rod {
                                id,
                                label: format!("L{}", self.scene.rods.len() + 1),
                                a: start_anchor,
                                b: end_anchor,
                                length: len,
                                color: [70, 78, 92],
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
                            color: [220, 56, 56],
                        });
                        self.selection = Some(Selection::Force(id));
                        self.commit_edit();
                    }
                }
                _ => {}
            }
        }
    }

    fn draw_tool_preview(&self, painter: &egui::Painter, rect: Rect, hover_screen: Pos2) {
        let pal = palette(self.view.dark_theme);
        let world_pos = self.camera.screen_to_world(hover_screen, rect);

        // Snap highlight ring for link/pin tools (and pulley hover ring in Cable tool).
        if matches!(
            self.tool,
            Tool::Spring | Tool::Cable | Tool::Rod | Tool::Pin
        ) {
            let mut highlighted_pulley = false;
            if matches!(self.tool, Tool::Cable) {
                if let Some(pb) = self
                    .scene
                    .bodies
                    .iter()
                    .rev()
                    .find(|b| matches!(b.shape, Shape::Pulley { .. }) && b.contains_world_point(world_pos))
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
                painter.circle_stroke(sp, 6.0, Stroke::new(1.8_f32, pal.selection));
            }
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
                    Color32::from_rgba_unmultiplied(45, 136, 178, 100)
                };
                painter.rect(r, 0.0, fill, Stroke::new(2.0_f32, pal.selection), egui::StrokeKind::Outside);
                let txt = format!("{:.2} × {:.2} m", (end.x - start.x).abs(), (end.y - start.y).abs());
                draw_badge(painter, b + EguiVec2::new(14.0, -14.0), &txt, pal.selection, &pal);
            }
            DragState::CreateCircle { center } => {
                let end = self.snap_point(world_pos);
                let rad = center.distance(end).max(0.2);
                let sc = self.camera.world_to_screen(*center, rect);
                painter.circle(
                    sc,
                    (rad * self.camera.ppm) as f32,
                    Color32::from_rgba_unmultiplied(217, 107, 56, 90),
                    Stroke::new(2.0_f32, pal.selection),
                );
                let txt = format!("r = {:.2} m", rad);
                draw_badge(painter, hover_screen + EguiVec2::new(14.0, -14.0), &txt, pal.selection, &pal);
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
                let txt = format!("α = {:.1}° ({:.2}×{:.2} m)", ang, base, height);
                draw_badge(painter, hover_screen + EguiVec2::new(14.0, -16.0), &txt, pal.selection, &pal);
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
                    draw_spring_coil(painter, sa, sb, pal.selection, 2.2, 8, 8.5);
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
            DragState::CreateForce { start_world, .. } => {
                let diff = world_pos - *start_world;
                let px = diff.length() * self.camera.ppm;
                let mag = (px / self.view.force_scale.max(0.5)).round().max(1.0);
                let deg = diff.angle().to_degrees().round();
                let txt = format!("F = {:.0} N ({:.0}°)", mag, deg);
                draw_arrow(
                    painter,
                    self.camera.world_to_screen(*start_world, rect),
                    hover_screen,
                    Color32::from_rgb(220, 56, 56),
                    2.6,
                    Some(&txt),
                    &pal,
                );
            }
            _ => {}
        }
    }
}

impl eframe::App for RustedPhysicsApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if self.view.dark_theme {
            ctx.set_visuals(egui::Visuals::dark());
        } else {
            ctx.set_visuals(egui::Visuals::light());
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
            // Cap catch-up steps per frame so UI stays responsive on slow machines.
            let mut steps = 0;
            while self.accumulator >= fixed_dt && steps < 4 {
                step_scene(&mut self.scene, &mut self.telemetry, fixed_dt);
                self.accumulator -= fixed_dt;
                steps += 1;
            }
            if steps == 4 {
                self.accumulator = 0.0;
            }
            ctx.request_repaint();
        }

        self.ui_top_bar(ctx);
        self.ui_status_bar(ctx);
        self.ui_graph_drawer(ctx);
        self.ui_inspector(ctx);
        self.ui_canvas(ctx);
        self.ui_about_and_updater(ctx);
    }
}
