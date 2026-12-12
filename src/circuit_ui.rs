use crate::circuit::{
    solve_schematic, CircuitCompKind, CircuitComponent, CircuitEvalTelemetry, CircuitSchematic,
    CircuitTemplate, PortInputMode,
};
use crate::theme::{
    chip_button, mono_badge, section_card, theme_tokens, toolbar_divider, StudioTheme,
};
use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Key, Margin, Pos2, Rect, RichText, Sense, Stroke,
    Vec2 as EguiVec2,
};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LabTool {
    Select,
    Wire,
    Erase,
    Place(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircuitLabAction {
    None,
    ImportToWorkspace,
    BackToPhysics,
}

const PALETTE_ITEMS: &[(usize, &str, &str)] = &[
    (0, "Battery", "DC cell"),
    (1, "Solar", "Photovoltaic cell"),
    (3, "Switch", "Toggle switch"),
    (4, "Resistor", "Fixed resistor"),
    (5, "Pot", "Variable resistor"),
    (6, "Diode", "One-way diode"),
    (7, "Capacitor", "Filter capacitor"),
    (8, "Lamp", "Indicator bulb"),
    (9, "IN Port", "External Dynamo / sensor input pin"),
    (10, "OUT Port", "Box output pin"),
    (11, "Ground", "0V reference"),
];

pub struct CircuitLabState {
    pub schematic: CircuitSchematic,
    pub linked_module_id: Option<u64>,
    pub tool: LabTool,
    pub place_rot: u8,
    pub selected_comp: Option<u64>,
    pub selected_wire: Option<u64>,
    pub pan_grid: EguiVec2,
    pub cell_px: f32,
    pub need_fit: bool,
    pub wire_start: Option<[i32; 2]>,
    pub dragging_comp: Option<u64>,
    pub dragging_pan: bool,
    pub multi_touch_lock: bool,
    pub phone_overview_open: bool,
    pub live_running: bool,
    pub sim_time: f64,
    pub telemetry: CircuitEvalTelemetry,
}

impl Default for CircuitLabState {
    fn default() -> Self {
        let mut schematic = CircuitSchematic::from_template(CircuitTemplate::MotorDrive);
        let telemetry = solve_schematic(&mut schematic, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        Self {
            schematic,
            linked_module_id: None,
            tool: LabTool::Select,
            place_rot: 0,
            selected_comp: None,
            selected_wire: None,
            pan_grid: EguiVec2::ZERO,
            cell_px: 34.0,
            need_fit: true,
            wire_start: None,
            dragging_comp: None,
            dragging_pan: false,
            multi_touch_lock: false,
            phone_overview_open: false,
            live_running: true,
            sim_time: 0.0,
            telemetry,
        }
    }
}

impl CircuitLabState {
    pub fn load_template(&mut self, tpl: CircuitTemplate) {
        self.schematic = CircuitSchematic::from_template(tpl);
        self.linked_module_id = None;
        self.selected_comp = None;
        self.selected_wire = None;
        self.wire_start = None;
        self.dragging_comp = None;
        self.dragging_pan = false;
        self.need_fit = true;
        self.recompute(1.0 / 60.0);
    }

    pub fn load_module_for_edit(&mut self, mod_id: u64, schematic: CircuitSchematic) {
        self.schematic = schematic;
        self.linked_module_id = Some(mod_id);
        self.selected_comp = None;
        self.selected_wire = None;
        self.wire_start = None;
        self.dragging_comp = None;
        self.dragging_pan = false;
        self.need_fit = true;
        self.recompute(1.0 / 60.0);
    }

    /// Centers and scales the schematic viewport to fit all components and wires cleanly.
    pub fn fit_view(&mut self, view_size: EguiVec2) {
        let mut min_x = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for c in &self.schematic.components {
            min_x = min_x.min(c.gx as f32);
            max_x = max_x.max(c.gx as f32);
            min_y = min_y.min(c.gy as f32);
            max_y = max_y.max(c.gy as f32);
            for p in c.pins() {
                min_x = min_x.min(p[0] as f32);
                max_x = max_x.max(p[0] as f32);
                min_y = min_y.min(p[1] as f32);
                max_y = max_y.max(p[1] as f32);
            }
        }
        for w in &self.schematic.wires {
            min_x = min_x.min(w.ax as f32).min(w.bx as f32);
            max_x = max_x.max(w.ax as f32).max(w.bx as f32);
            min_y = min_y.min(w.ay as f32).min(w.by as f32);
            max_y = max_y.max(w.ay as f32).max(w.by as f32);
        }
        if !min_x.is_finite() {
            self.pan_grid = EguiVec2::ZERO;
            self.cell_px = 34.0;
            return;
        }
        self.pan_grid = EguiVec2::new((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
        let span_x = (max_x - min_x + 4.5).max(6.0);
        let span_y = (max_y - min_y + 4.5).max(5.0);
        let px = (view_size.x / span_x).min(view_size.y / span_y);
        if px.is_finite() && px > 0.0 {
            self.cell_px = px.clamp(20.0, 44.0);
        }
    }

    pub fn recompute(&mut self, dt: f64) {
        self.sim_time += dt;
        self.telemetry = solve_schematic(&mut self.schematic, &HashMap::new(), &HashMap::new(), dt);
    }

    pub fn show(
        &mut self,
        ctx: &egui::Context,
        theme: StudioTheme,
        phone_mode: bool,
        real_dt: f64,
    ) -> CircuitLabAction {
        if self.live_running {
            self.recompute(real_dt.clamp(1.0 / 120.0, 1.0 / 20.0));
            ctx.request_repaint();
        }

        let mut action = CircuitLabAction::None;

        ctx.input(|i| {
            if i.key_pressed(Key::R) {
                if let Some(cid) = self.selected_comp {
                    if let Some(c) = self.schematic.components.iter_mut().find(|c| c.id == cid) {
                        c.rot = (c.rot + 1) % 4;
                    }
                } else {
                    self.place_rot = (self.place_rot + 1) % 4;
                }
            }
            if i.key_pressed(Key::Escape) {
                self.wire_start = None;
                self.dragging_comp = None;
                self.tool = LabTool::Select;
            }
            if (i.key_pressed(Key::Delete) || i.key_pressed(Key::Backspace)) && !ctx.wants_keyboard_input() {
                if let Some(cid) = self.selected_comp.take() {
                    self.schematic.components.retain(|c| c.id != cid);
                } else if let Some(wid) = self.selected_wire.take() {
                    self.schematic.wires.retain(|w| w.id != wid);
                }
            }
        });

        let t = theme_tokens(theme);
        // Header action strip for Circuit Lab.
        egui::TopBottomPanel::top("circuit_lab_bar")
            .frame(
                egui::Frame::NONE
                    .fill(t.bg_panel)
                    .stroke(Stroke::new(1.0_f32, t.border_subtle))
                    .inner_margin(Margin::symmetric(10, 6)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if !phone_mode {
                        ui.label(RichText::new("Schematic").size(11.5).color(t.text_muted));
                    }
                    ui.add(
                        egui::TextEdit::singleline(&mut self.schematic.name)
                            .desired_width(if phone_mode { 104.0 } else { 176.0 }),
                    );

                    egui::ComboBox::from_id_salt("circuit_tpl_combo")
                        .width(if phone_mode { 108.0 } else { 168.0 })
                        .selected_text("Templates")
                        .show_ui(ui, |ui| {
                            for &(tpl, label) in CircuitTemplate::ALL {
                                if ui.selectable_label(false, label).clicked() {
                                    self.load_template(tpl);
                                }
                            }
                        });

                    if !phone_mode {
                        toolbar_divider(ui, theme);
                    }

                    let live_lbl = if self.live_running { "● Live" } else { "Paused" };
                    if chip_button(ui, theme, self.live_running, live_lbl).clicked() {
                        self.live_running = !self.live_running;
                    }

                    let rot_lbl = if phone_mode { "Rot" } else { "Rotate (R)" };
                    if ui.button(rot_lbl).clicked() {
                        if let Some(cid) = self.selected_comp {
                            if let Some(c) = self.schematic.components.iter_mut().find(|c| c.id == cid) {
                                c.rot = (c.rot + 1) % 4;
                            }
                        } else {
                            self.place_rot = (self.place_rot + 1) % 4;
                        }
                    }

                    if phone_mode {
                        let ov_active = self.phone_overview_open && self.selected_comp.is_none();
                        if chip_button(ui, theme, ov_active, "Box I/O").clicked() {
                            self.phone_overview_open = !self.phone_overview_open;
                            if self.phone_overview_open {
                                self.selected_comp = None;
                            }
                        }
                    }

                    mono_badge(
                        ui,
                        theme,
                        &format!(
                            "IN:{}  OUT:{}  {:.1}W",
                            self.schematic.workspace_input_ports().len(),
                            self.schematic.workspace_output_ports().len(),
                            self.telemetry.total_power_w
                        ),
                    );

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let btn_lbl = match (phone_mode, self.linked_module_id.is_some()) {
                            (true, true) => "Update Box",
                            (true, false) => "Import Box",
                            (false, true) => "Update Box in Physics",
                            (false, false) => "Import Box to Physics",
                        };
                        if ui
                            .add(
                                egui::Button::new(
                                    RichText::new(btn_lbl).color(Color32::WHITE).strong(),
                                )
                                .fill(t.success)
                                .stroke(Stroke::NONE),
                            )
                            .clicked()
                        {
                            action = CircuitLabAction::ImportToWorkspace;
                        }
                        if ui
                            .button(if phone_mode { "← Sim" } else { "← Physics Studio" })
                            .clicked()
                        {
                            action = CircuitLabAction::BackToPhysics;
                        }
                    });
                });
            });

        // Component palette (left on desktop/tablet, bottom bar on phone).
        if phone_mode {
            egui::TopBottomPanel::bottom("circuit_palette_phone")
                .frame(
                    egui::Frame::NONE
                        .fill(t.bg_panel)
                        .stroke(Stroke::new(1.0_f32, t.border_subtle))
                        .inner_margin(Margin::symmetric(6, 5)),
                )
                .show(ctx, |ui| {
                    egui::ScrollArea::horizontal().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            self.palette_buttons(ui, theme, true);
                        });
                    });
                });
        } else {
            egui::SidePanel::left("circuit_palette_left")
                .resizable(false)
                .default_width(148.0)
                .frame(
                    egui::Frame::NONE
                        .fill(t.bg_panel)
                        .stroke(Stroke::new(1.0_f32, t.border_subtle))
                        .inner_margin(Margin::symmetric(8, 8)),
                )
                .show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        self.palette_buttons(ui, theme, false);
                    });
                });
        }

        // Right inspector panel for selected component or summary (bottom sheet on phone when selected or Box I/O toggled).
        if !phone_mode || self.selected_comp.is_some() || self.phone_overview_open {
            if phone_mode {
                egui::TopBottomPanel::bottom("circuit_inspector_phone")
                    .max_height(215.0)
                    .frame(
                        egui::Frame::NONE
                            .fill(t.bg_panel)
                            .stroke(Stroke::new(1.0_f32, t.border_subtle))
                            .inner_margin(Margin::symmetric(10, 8)),
                    )
                    .show(ctx, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(if self.selected_comp.is_some() {
                                    "COMPONENT PROPERTIES"
                                } else {
                                    "BOX TERMINALS & OVERVIEW"
                                })
                                .size(10.5)
                                .strong()
                                .color(t.text_muted),
                            );
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("Done").clicked() {
                                    self.selected_comp = None;
                                    self.phone_overview_open = false;
                                }
                            });
                        });
                        ui.add_space(4.0);
                        egui::ScrollArea::vertical().show(ui, |ui| self.ui_inspector(ui, theme));
                    });
            } else {
                egui::SidePanel::right("circuit_inspector_right")
                    .resizable(true)
                    .default_width(292.0)
                    .min_width(250.0)
                    .frame(
                        egui::Frame::NONE
                            .fill(t.bg_panel)
                            .stroke(Stroke::new(1.0_f32, t.border_subtle))
                            .inner_margin(Margin::symmetric(10, 10)),
                    )
                    .show(ctx, |ui| {
                        egui::ScrollArea::vertical().show(ui, |ui| self.ui_inspector(ui, theme));
                    });
            }
        }

        // Central interactive schematic grid canvas.
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                self.ui_schematic_canvas(ui, theme, phone_mode);
            });

        action
    }

    fn palette_buttons(&mut self, ui: &mut egui::Ui, theme: StudioTheme, compact: bool) {
        let t = theme_tokens(theme);
        if !compact {
            ui.label(RichText::new("TOOLS").size(10.0).strong().color(t.text_muted));
            ui.add_space(3.0);
        }
        for (tool, label, tip) in [
            (LabTool::Select, "Select", "Drag components & click switches"),
            (LabTool::Wire, "Wire", "Click or drag orthogonal copper traces"),
            (LabTool::Erase, "Erase", "Click component or wire to remove"),
        ] {
            let active = self.tool == tool;
            let fill = if active { t.accent_soft } else { t.bg_card };
            let stroke = Stroke::new(1.0_f32, if active { t.accent_stroke } else { t.border_subtle });
            let txt = if active { t.accent_text } else { t.text_primary };
            let resp = ui
                .add_sized(
                    [if compact { 68.0 } else { 130.0 }, 26.0],
                    egui::Button::new(RichText::new(label).size(11.5).color(txt))
                        .fill(fill)
                        .stroke(stroke),
                )
                .on_hover_text(tip);
            if active && !compact {
                let bar = Rect::from_min_max(
                    Pos2::new(resp.rect.left() + 1.0, resp.rect.top() + 4.0),
                    Pos2::new(resp.rect.left() + 3.5, resp.rect.bottom() - 4.0),
                );
                ui.painter().rect_filled(bar, 1.5, t.accent);
            }
            if resp.clicked() {
                self.tool = tool;
                self.wire_start = None;
            }
        }
        if compact {
            toolbar_divider(ui, theme);
        } else {
            ui.add_space(8.0);
            ui.label(RichText::new("COMPONENTS").size(10.0).strong().color(t.text_muted));
            ui.add_space(3.0);
        }
        for &(idx, name, tip) in PALETTE_ITEMS {
            let active = self.tool == LabTool::Place(idx);
            let fill = if active { t.accent_soft } else { t.bg_card };
            let stroke = Stroke::new(1.0_f32, if active { t.accent_stroke } else { t.border_subtle });
            let txt = if active { t.accent_text } else { t.text_primary };
            let resp = ui
                .add_sized(
                    [if compact { 72.0 } else { 130.0 }, 25.0],
                    egui::Button::new(RichText::new(name).size(11.3).color(txt))
                        .fill(fill)
                        .stroke(stroke),
                )
                .on_hover_text(tip);
            if active && !compact {
                let bar = Rect::from_min_max(
                    Pos2::new(resp.rect.left() + 1.0, resp.rect.top() + 4.0),
                    Pos2::new(resp.rect.left() + 3.5, resp.rect.bottom() - 4.0),
                );
                ui.painter().rect_filled(bar, 1.5, t.accent);
            }
            if resp.clicked() {
                self.tool = LabTool::Place(idx);
                self.wire_start = None;
            }
        }
    }

    fn ui_inspector(&mut self, ui: &mut egui::Ui, theme: StudioTheme) {
        let t = theme_tokens(theme);
        if let Some(cid) = self.selected_comp {
            let reading = self.telemetry.comp_readings.get(&cid).copied();
            let mut want_delete = false;
            if let Some(c) = self.schematic.components.iter_mut().find(|c| c.id == cid) {
                section_card(ui, theme, "COMPONENT", |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("Label").color(t.text_secondary));
                        ui.text_edit_singleline(&mut c.label);
                    });
                    ui.add_space(2.0);
                    ui.horizontal(|ui| {
                        if ui.button("Rotate 90°").clicked() {
                            c.rot = (c.rot + 1) % 4;
                        }
                        if ui
                            .add(
                                egui::Button::new(RichText::new("Delete").color(t.danger))
                                    .fill(t.danger_soft)
                                    .stroke(Stroke::new(1.0_f32, t.danger_stroke)),
                            )
                            .clicked()
                        {
                            want_delete = true;
                        }
                    });
                });
                ui.add_space(8.0);
                section_card(ui, theme, "PARAMETERS", |ui| {
                    match &mut c.kind {
                        CircuitCompKind::Battery {
                            voltage,
                            r_internal,
                            capacity_wh,
                            soc,
                        } => {
                            ui.add(egui::Slider::new(voltage, 1.5..=48.0).text("V_nom (V)"));
                            ui.add(egui::Slider::new(r_internal, 0.05..=5.0).text("R_int (Ω)"));
                            ui.add(egui::Slider::new(capacity_wh, 1.0..=200.0).text("Cap (Wh)"));
                            ui.add(egui::Slider::new(soc, 0.0..=1.0).text("Charge SOC"));
                        }
                        CircuitCompKind::SolarPanel {
                            v_oc,
                            i_sc,
                            irradiance,
                        } => {
                            ui.add(egui::Slider::new(v_oc, 3.0..=36.0).text("V_oc (V)"));
                            ui.add(egui::Slider::new(i_sc, 0.2..=15.0).text("I_sc (A)"));
                            ui.add(egui::Slider::new(irradiance, 0.0..=1.5).text("Sun Level"));
                        }
                        CircuitCompKind::Dynamo {
                            k_emf,
                            r_internal,
                            manual_omega,
                        } => {
                            ui.add(egui::Slider::new(k_emf, 0.2..=10.0).text("k_emf (V·s/rad)"));
                            ui.add(egui::Slider::new(r_internal, 0.1..=5.0).text("R_int (Ω)"));
                            ui.add(egui::Slider::new(manual_omega, 0.0..=25.0).text("Lab Test ω"));
                            ui.label(
                                RichText::new("Becomes a Shaft Input pin when imported.")
                                    .size(10.5)
                                    .color(t.text_muted),
                            );
                        }
                        CircuitCompKind::Resistor { resistance } => {
                            ui.horizontal(|ui| {
                                ui.label("Resistance");
                                ui.add(
                                    egui::DragValue::new(resistance)
                                        .speed(0.5)
                                        .range(0.1..=10000.0)
                                        .suffix(" Ω"),
                                );
                            });
                        }
                        CircuitCompKind::Potentiometer { r_total, position } => {
                            ui.add(egui::Slider::new(position, 0.0..=1.0).text("Wiper %"));
                            ui.horizontal(|ui| {
                                ui.label("Total R");
                                ui.add(
                                    egui::DragValue::new(r_total)
                                        .speed(1.0)
                                        .range(1.0..=1000.0)
                                        .suffix(" Ω"),
                                );
                            });
                        }
                        CircuitCompKind::Capacitor {
                            capacitance,
                            voltage,
                        } => {
                            ui.add(
                                egui::Slider::new(capacitance, 0.001..=1.0)
                                    .logarithmic(true)
                                    .text("C (F)"),
                            );
                            ui.monospace(format!("Stored V = {voltage:.2} V"));
                        }
                        CircuitCompKind::Diode { v_forward } => {
                            ui.add(egui::Slider::new(v_forward, 0.2..=3.3).text("V_f (V)"));
                        }
                        CircuitCompKind::Switch { closed } => {
                            ui.checkbox(closed, if *closed { "Closed (ON)" } else { "Open (OFF)" });
                        }
                        CircuitCompKind::Lamp { resistance } => {
                            ui.add(egui::Slider::new(resistance, 1.0..=100.0).text("R_lamp (Ω)"));
                        }
                        CircuitCompKind::PortInput {
                            port_name,
                            mode,
                            k_scale,
                        } => {
                            ui.horizontal(|ui| {
                                ui.label("Port Name");
                                ui.text_edit_singleline(port_name);
                            });
                            egui::ComboBox::from_label("Input Signal")
                                .selected_text(mode.label())
                                .show_ui(ui, |ui| {
                                    for m in [
                                        PortInputMode::Generator,
                                        PortInputMode::LightSensor,
                                        PortInputMode::SwitchGate,
                                    ] {
                                        ui.selectable_value(mode, m, m.label());
                                    }
                                });
                            ui.add(egui::Slider::new(k_scale, 0.2..=12.0).text("Gain"));
                        }
                        CircuitCompKind::PortOutput {
                            port_name,
                            test_load_ohms,
                        } => {
                            ui.horizontal(|ui| {
                                ui.label("Port Name");
                                ui.text_edit_singleline(port_name);
                            });
                            ui.add(
                                egui::Slider::new(test_load_ohms, 0.0..=100.0)
                                    .text("Lab Test Load (Ω)"),
                            );
                            ui.label(
                                RichText::new("0 Ω = open voltmeter in lab; uses real device R in Physics.")
                                    .size(10.5)
                                    .color(t.text_muted),
                            );
                        }
                        CircuitCompKind::Ground => {
                            ui.label(RichText::new("Reference 0.00 V net.").color(t.text_secondary));
                        }
                    }
                });

                if let Some((v, i, p)) = reading {
                    ui.add_space(8.0);
                    section_card(ui, theme, "LIVE READINGS", |ui| {
                        ui.monospace(format!("ΔV  =  {v:+.2} V"));
                        ui.monospace(format!("I   =  {i:+.3} A"));
                        ui.monospace(format!("P   =  {p:.2} W"));
                    });
                }
            }
            if want_delete {
                self.schematic.components.retain(|c| c.id != cid);
                self.selected_comp = None;
            }
            return;
        }

        section_card(ui, theme, "SCHEMATIC OVERVIEW", |ui| {
            ui.label(
                RichText::new("Select any component to edit, or choose a tool/part from the left dock.")
                    .color(t.text_secondary),
            );
            ui.add_space(3.0);
            ui.label(
                RichText::new("Click a Switch on the grid to toggle ON/OFF. Drag or click two points with Wire to route traces.")
                    .size(11.0)
                    .color(t.text_muted),
            );
        });
        ui.add_space(8.0);
        section_card(ui, theme, "WORKSPACE BOX TERMINALS", |ui| {
            let inputs = self.schematic.workspace_input_ports();
            if inputs.is_empty() && self.telemetry.outputs.is_empty() {
                ui.label(RichText::new("No external I/O ports defined.").color(t.text_muted));
            }
            for (_id, name, mode) in inputs {
                ui.monospace(format!("IN   {name} ({})", mode.label()));
            }
            for o in &self.telemetry.outputs {
                ui.monospace(format!(
                    "OUT  {} : {:.2}V  {:.2}A  {:.1}W",
                    o.port_name, o.voltage, o.current, o.power
                ));
            }
        });
        ui.add_space(8.0);
        if ui
            .add(
                egui::Button::new(RichText::new("Clear Schematic").color(t.danger))
                    .fill(t.danger_soft)
                    .stroke(Stroke::new(1.0_f32, t.danger_stroke)),
            )
            .clicked()
        {
            self.load_template(CircuitTemplate::Blank);
        }
    }

    fn grid_to_screen(&self, rect: Rect, gx: f32, gy: f32) -> Pos2 {
        let c = rect.center();
        Pos2::new(
            c.x + (gx - self.pan_grid.x) * self.cell_px,
            c.y + (gy - self.pan_grid.y) * self.cell_px,
        )
    }

    fn screen_to_grid(&self, rect: Rect, p: Pos2) -> [i32; 2] {
        let c = rect.center();
        let gx = ((p.x - c.x) / self.cell_px + self.pan_grid.x).round() as i32;
        let gy = ((p.y - c.y) / self.cell_px + self.pan_grid.y).round() as i32;
        [gx, gy]
    }

    fn ui_schematic_canvas(&mut self, ui: &mut egui::Ui, theme: StudioTheme, phone_mode: bool) {
        let avail = ui.available_rect_before_wrap();
        if self.need_fit {
            self.fit_view(avail.size());
            self.need_fit = false;
        }
        let resp = ui.allocate_rect(avail, Sense::click_and_drag());
        let painter = ui.painter_at(avail);

        let t = theme_tokens(theme);
        let (bg, grid_col, axis_col, txt_col) = match theme {
            StudioTheme::PaperLight => (
                t.bg_canvas,
                Color32::from_rgba_unmultiplied(148, 163, 184, 70),
                Color32::from_rgba_unmultiplied(100, 116, 139, 120),
                t.text_primary,
            ),
            StudioTheme::SlateDark | StudioTheme::Blueprint => (
                t.bg_canvas,
                Color32::from_rgba_unmultiplied(71, 85, 105, 65),
                Color32::from_rgba_unmultiplied(100, 116, 139, 105),
                t.text_primary,
            ),
        };
        painter.rect_filled(avail, 0.0, bg);

        // Floating matte zoom/fit pill (rendered first in Foreground so touches on it don't place parts).
        let zoom_pill = egui::Area::new(egui::Id::new("circuit_zoom_pill"))
            .fixed_pos(Pos2::new((avail.max.x - 106.0).max(avail.min.x + 8.0), avail.min.y + 8.0))
            .order(egui::Order::Foreground)
            .show(ui.ctx(), |ui| {
                egui::Frame::NONE
                    .fill(t.bg_panel)
                    .corner_radius(CornerRadius::same(6))
                    .stroke(Stroke::new(1.0_f32, t.border_strong))
                    .inner_margin(Margin::symmetric(6, 3))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            if ui.small_button("−").clicked() {
                                self.cell_px = (self.cell_px * 0.85).clamp(18.0, 62.0);
                            }
                            if ui.small_button("Fit").clicked() {
                                self.fit_view(avail.size());
                            }
                            if ui.small_button("+").clicked() {
                                self.cell_px = (self.cell_px * 1.18).clamp(18.0, 62.0);
                            }
                        });
                    });
            });
        let zoom_rect = zoom_pill.response.rect;

        // Touch pinch-to-zoom + two-finger pan; desktop wheel + middle/right pan; single-finger Select bg pan.
        let multi_touch = ui.input(|i| i.multi_touch()).filter(|mt| mt.num_touches >= 2);
        if let Some(mt) = multi_touch {
            self.dragging_comp = None;
            self.dragging_pan = false;
            self.wire_start = None;
            self.multi_touch_lock = true;
            if avail.contains(mt.center_pos) {
                let old_cell = self.cell_px;
                let new_cell = (old_cell * mt.zoom_delta).clamp(18.0, 62.0);
                let c = avail.center();
                let world_x = (mt.center_pos.x - c.x) / old_cell + self.pan_grid.x;
                let world_y = (mt.center_pos.y - c.y) / old_cell + self.pan_grid.y;
                self.cell_px = new_cell;
                self.pan_grid.x =
                    world_x - (mt.center_pos.x + mt.translation_delta.x - c.x) / new_cell;
                self.pan_grid.y =
                    world_y - (mt.center_pos.y + mt.translation_delta.y - c.y) / new_cell;
            }
        } else if self.multi_touch_lock {
            self.dragging_comp = None;
            self.dragging_pan = false;
            if !ui.input(|i| i.any_touches() || i.pointer.any_down()) {
                self.multi_touch_lock = false;
            }
        } else {
            if resp.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                if scroll.abs() > 0.1 {
                    self.cell_px = (self.cell_px * (1.0 + scroll * 0.0018)).clamp(18.0, 62.0);
                }
            }
            if resp.dragged_by(egui::PointerButton::Secondary)
                || resp.dragged_by(egui::PointerButton::Middle)
            {
                let d = resp.drag_delta();
                self.pan_grid.x -= d.x / self.cell_px;
                self.pan_grid.y -= d.y / self.cell_px;
            }
        }

        // Grid dots/lines.
        let half_w = (avail.width() * 0.5 / self.cell_px).ceil() as i32 + 1;
        let half_h = (avail.height() * 0.5 / self.cell_px).ceil() as i32 + 1;
        let cx = self.pan_grid.x.round() as i32;
        let cy = self.pan_grid.y.round() as i32;
        for gx in (cx - half_w)..=(cx + half_w) {
            let x = self.grid_to_screen(avail, gx as f32, 0.0).x;
            painter.line_segment(
                [Pos2::new(x, avail.top()), Pos2::new(x, avail.bottom())],
                Stroke::new(1.0_f32, if gx == 0 { axis_col } else { grid_col }),
            );
        }
        for gy in (cy - half_h)..=(cy + half_h) {
            let y = self.grid_to_screen(avail, 0.0, gy as f32).y;
            painter.line_segment(
                [Pos2::new(avail.left(), y), Pos2::new(avail.right(), y)],
                Stroke::new(1.0_f32, if gy == 0 { axis_col } else { grid_col }),
            );
        }

        let hover_grid = (resp.hovered() || resp.is_pointer_button_down_on() || resp.dragged())
            .then(|| resp.hover_pos().or_else(|| resp.interact_pointer_pos()))
            .flatten()
            .filter(|p| !zoom_rect.contains(*p))
            .map(|p| self.screen_to_grid(avail, p));

        let wire_tol = if phone_mode { 16.0 } else { 9.0 };

        // Handle clicks / drags on schematic when not pinching.
        if !self.multi_touch_lock {
            if let Some(pointer_pos) = resp.interact_pointer_pos().filter(|p| !zoom_rect.contains(*p)) {
                let g = self.screen_to_grid(avail, pointer_pos);
                if resp.clicked_by(egui::PointerButton::Secondary) {
                    if self.hit_component(g).is_none()
                        && self.hit_wire(avail, pointer_pos, wire_tol).is_none()
                    {
                        self.selected_comp = None;
                        self.selected_wire = None;
                        self.wire_start = None;
                        self.tool = LabTool::Select;
                    }
                } else if resp.clicked_by(egui::PointerButton::Primary) {
                    match self.tool {
                        LabTool::Place(idx) => {
                            let (_, kind) = CircuitCompKind::default_for_palette(idx);
                            let id = self.schematic.add_component(kind, g[0], g[1], self.place_rot);
                            self.selected_comp = Some(id);
                            self.selected_wire = None;
                        }
                        LabTool::Wire => {
                            if let Some(start) = self.wire_start.take() {
                                if start != g {
                                    self.schematic.add_manhattan_wire(start[0], start[1], g[0], g[1]);
                                }
                            } else {
                                self.wire_start = Some(g);
                            }
                        }
                        LabTool::Erase => {
                            if let Some(cid) = self.hit_component(g) {
                                self.schematic.components.retain(|c| c.id != cid);
                                if self.selected_comp == Some(cid) {
                                    self.selected_comp = None;
                                }
                            } else if let Some(wid) = self.hit_wire(avail, pointer_pos, wire_tol) {
                                self.schematic.wires.retain(|w| w.id != wid);
                            }
                        }
                        LabTool::Select => {
                            if let Some(cid) = self.hit_component(g) {
                                self.selected_comp = Some(cid);
                                self.selected_wire = None;
                                if let Some(c) = self.schematic.components.iter_mut().find(|c| c.id == cid) {
                                    if let CircuitCompKind::Switch { closed } = &mut c.kind {
                                        *closed = !*closed;
                                    }
                                }
                            } else if let Some(wid) = self.hit_wire(avail, pointer_pos, wire_tol) {
                                self.selected_wire = Some(wid);
                                self.selected_comp = None;
                            } else {
                                self.selected_comp = None;
                                self.selected_wire = None;
                            }
                        }
                    }
                } else if resp.drag_started_by(egui::PointerButton::Primary) {
                    match self.tool {
                        LabTool::Select => {
                            if let Some(cid) = self.hit_component(g) {
                                self.selected_comp = Some(cid);
                                self.dragging_comp = Some(cid);
                                self.dragging_pan = false;
                            } else {
                                // Dragging empty grid pans cleanly on touchscreens & trackpads.
                                self.dragging_comp = None;
                                self.dragging_pan = true;
                            }
                        }
                        LabTool::Wire => {
                            self.wire_start = Some(g);
                        }
                        _ => {}
                    }
                } else if resp.dragged_by(egui::PointerButton::Primary) && self.tool == LabTool::Select {
                    if let Some(cid) = self.dragging_comp {
                        if let Some(c) = self.schematic.components.iter_mut().find(|c| c.id == cid) {
                            c.gx = g[0];
                            c.gy = g[1];
                        }
                    } else if self.dragging_pan {
                        let d = resp.drag_delta();
                        self.pan_grid.x -= d.x / self.cell_px;
                        self.pan_grid.y -= d.y / self.cell_px;
                    }
                } else if resp.drag_stopped_by(egui::PointerButton::Primary) {
                    if self.tool == LabTool::Wire {
                        if let Some(start) = self.wire_start.take() {
                            if start != g {
                                self.schematic.add_manhattan_wire(start[0], start[1], g[0], g[1]);
                            }
                        }
                    }
                    self.dragging_comp = None;
                    self.dragging_pan = false;
                }
            }
        }

        // Draw wires + live animated current flow dots.
        for w in &self.schematic.wires {
            let pa = self.grid_to_screen(avail, w.ax as f32, w.ay as f32);
            let pb = self.grid_to_screen(avail, w.bx as f32, w.by as f32);
            let cur = self.telemetry.wire_currents.get(&w.id).copied().unwrap_or(0.0);
            let sel = self.selected_wire == Some(w.id);
            let col = if sel {
                Color32::from_rgb(56, 189, 248)
            } else if cur.abs() > 0.05 {
                Color32::from_rgb(34, 197, 94)
            } else {
                Color32::from_rgb(148, 163, 184)
            };
            painter.line_segment([pa, pb], Stroke::new(if sel { 3.4_f32 } else { 2.4_f32 }, col));

            if cur.abs() > 0.02 {
                let speed = (cur * 0.65).clamp(-4.5, 4.5);
                let len = pa.distance(pb).max(1.0);
                let count = ((len / self.cell_px).round() as usize).clamp(1, 10);
                let phase = (self.sim_time * speed) as f32;
                for k in 0..count {
                    let t = ((k as f32 / count as f32) + phase).rem_euclid(1.0);
                    let dp = pa + (pb - pa) * t;
                    painter.circle_filled(dp, 3.0, Color32::from_rgb(250, 204, 21));
                }
            }
        }

        // Wire preview.
        if self.tool == LabTool::Wire {
            if let (Some(start), Some(hg)) = (self.wire_start, hover_grid) {
                let p0 = self.grid_to_screen(avail, start[0] as f32, start[1] as f32);
                let pc = self.grid_to_screen(avail, hg[0] as f32, start[1] as f32);
                let p1 = self.grid_to_screen(avail, hg[0] as f32, hg[1] as f32);
                let st = Stroke::new(2.2_f32, Color32::from_rgb(250, 204, 21));
                painter.line_segment([p0, pc], st);
                painter.line_segment([pc, p1], st);
            }
        }

        // Draw components.
        for c in &self.schematic.components {
            let selected = self.selected_comp == Some(c.id);
            let reading = self.telemetry.comp_readings.get(&c.id).copied();
            self.draw_component(&painter, avail, c, selected, reading, txt_col);
        }

        // Hover snap indicator.
        if let Some(hg) = hover_grid {
            let sp = self.grid_to_screen(avail, hg[0] as f32, hg[1] as f32);
            painter.circle_stroke(sp, 5.0, Stroke::new(1.5_f32, Color32::from_rgb(56, 189, 248)));
            if let Some(nv) = self.telemetry.node_voltages.get(&(hg[0], hg[1])) {
                painter.text(
                    sp + EguiVec2::new(10.0, -10.0),
                    Align2::LEFT_BOTTOM,
                    format!("{nv:+.2}V"),
                    FontId::monospace(11.0),
                    Color32::from_rgb(250, 204, 21),
                );
            }
        }

        // Ghost component when placing.
        if let (LabTool::Place(idx), Some(hg)) = (self.tool, hover_grid) {
            let (_, kind) = CircuitCompKind::default_for_palette(idx);
            let ghost = CircuitComponent {
                id: 0,
                label: kind.default_prefix().to_string(),
                kind,
                gx: hg[0],
                gy: hg[1],
                rot: self.place_rot,
            };
            self.draw_component(
                &painter,
                avail,
                &ghost,
                true,
                None,
                Color32::from_rgba_unmultiplied(txt_col.r(), txt_col.g(), txt_col.b(), 160),
            );
        }
    }

    fn hit_component(&self, g: [i32; 2]) -> Option<u64> {
        self.schematic.components.iter().rev().find_map(|c| {
            let near_center = (c.gx - g[0]).abs() <= 1 && (c.gy - g[1]).abs() <= 1;
            let on_pin = c.pins().contains(&g);
            (near_center || on_pin).then_some(c.id)
        })
    }

    fn hit_wire(&self, rect: Rect, pointer: Pos2, tol: f32) -> Option<u64> {
        for w in &self.schematic.wires {
            let a = self.grid_to_screen(rect, w.ax as f32, w.ay as f32);
            let b = self.grid_to_screen(rect, w.bx as f32, w.by as f32);
            let ab = b - a;
            let len_sq = ab.length_sq().max(1.0);
            let t = ((pointer - a).dot(ab) / len_sq).clamp(0.0, 1.0);
            let closest = a + ab * t;
            if closest.distance(pointer) <= tol {
                return Some(w.id);
            }
        }
        None
    }

    fn draw_component(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        c: &CircuitComponent,
        selected: bool,
        reading: Option<(f64, f64, f64)>,
        txt_col: Color32,
    ) {
        let center = self.grid_to_screen(rect, c.gx as f32, c.gy as f32);
        let pins = c.pins();
        let sc = self.cell_px;
        let base_stroke = Stroke::new(
            if selected { 2.6_f32 } else { 2.0_f32 },
            if selected {
                Color32::from_rgb(56, 189, 248)
            } else {
                txt_col
            },
        );

        // Leads from pins toward body.
        if pins.len() == 2 {
            let p0 = self.grid_to_screen(rect, pins[0][0] as f32, pins[0][1] as f32);
            let p1 = self.grid_to_screen(rect, pins[1][0] as f32, pins[1][1] as f32);
            let dir = (p1 - p0).normalized();
            let b0 = center - dir * (sc * 0.42);
            let b1 = center + dir * (sc * 0.42);
            painter.line_segment([p0, b0], base_stroke);
            painter.line_segment([b1, p1], base_stroke);
            // Polarity/terminal dots.
            painter.circle_filled(p0, 3.6, Color32::from_rgb(239, 68, 68));
            painter.circle_filled(p1, 3.6, Color32::from_rgb(148, 163, 184));

            let perp = EguiVec2::new(-dir.y, dir.x);
            match &c.kind {
                CircuitCompKind::Battery { voltage, soc, .. } => {
                    let q0 = center - dir * (sc * 0.16);
                    let q1 = center + dir * (sc * 0.16);
                    painter.line_segment([q0 - perp * (sc * 0.44), q0 + perp * (sc * 0.44)], Stroke::new(2.6_f32, Color32::from_rgb(239, 68, 68)));
                    painter.line_segment([q1 - perp * (sc * 0.24), q1 + perp * (sc * 0.24)], Stroke::new(4.0_f32, Color32::from_rgb(56, 189, 248)));
                    painter.text(
                        center + perp * (sc * 0.62),
                        Align2::CENTER_CENTER,
                        format!("{} {:.1}V ({:.0}%)", c.label, voltage, soc * 100.0),
                        FontId::proportional(10.5),
                        txt_col,
                    );
                }
                CircuitCompKind::SolarPanel { irradiance, .. } => {
                    let box_r = Rect::from_center_size(center, EguiVec2::splat(sc * 0.90));
                    painter.rect(
                        box_r,
                        CornerRadius::same(4),
                        Color32::from_rgba_unmultiplied(37, 99, 235, 160),
                        base_stroke,
                        egui::StrokeKind::Inside,
                    );
                    painter.line_segment([Pos2::new(box_r.left(), center.y), Pos2::new(box_r.right(), center.y)], Stroke::new(1.0_f32, Color32::LIGHT_BLUE));
                    painter.line_segment([Pos2::new(center.x, box_r.top()), Pos2::new(center.x, box_r.bottom())], Stroke::new(1.0_f32, Color32::LIGHT_BLUE));
                    painter.text(
                        center + perp * (sc * 0.68),
                        Align2::CENTER_CENTER,
                        format!("{} ☀{:.0}%", c.label, irradiance * 100.0),
                        FontId::proportional(10.5),
                        Color32::from_rgb(250, 204, 21),
                    );
                }
                CircuitCompKind::Dynamo { manual_omega, .. } => {
                    painter.circle(
                        center,
                        sc * 0.42,
                        Color32::from_rgba_unmultiplied(217, 119, 6, 95),
                        base_stroke,
                    );
                    let ang = (self.sim_time * manual_omega.abs().max(1.5)) as f32;
                    let arm = EguiVec2::new(ang.cos(), ang.sin()) * (sc * 0.30);
                    painter.line_segment([center - arm, center + arm], Stroke::new(2.0_f32, Color32::from_rgb(250, 204, 21)));
                    painter.text(
                        center,
                        Align2::CENTER_CENTER,
                        "G",
                        FontId::proportional(12.0),
                        Color32::WHITE,
                    );
                    painter.text(
                        center + perp * (sc * 0.66),
                        Align2::CENTER_CENTER,
                        &c.label,
                        FontId::proportional(10.5),
                        txt_col,
                    );
                }
                CircuitCompKind::Resistor { resistance } => {
                    let mut zpts = Vec::with_capacity(7);
                    zpts.push(b0);
                    for k in 0..5 {
                        let t = -0.30 + k as f32 * 0.15;
                        let side = if k % 2 == 0 { 0.22 } else { -0.22 };
                        zpts.push(center + dir * (t * sc) + perp * (side * sc));
                    }
                    zpts.push(b1);
                    painter.add(egui::Shape::line(zpts, base_stroke));
                    painter.text(
                        center + perp * (sc * 0.52),
                        Align2::CENTER_CENTER,
                        format!("{} {:.1}Ω", c.label, resistance),
                        FontId::proportional(10.5),
                        txt_col,
                    );
                }
                CircuitCompKind::Potentiometer { r_total, position } => {
                    let eff_r = (*r_total * position.clamp(0.0, 1.0)).max(0.1);
                    let rect_b = Rect::from_center_size(center, EguiVec2::new(sc * 0.84, sc * 0.44));
                    painter.rect_stroke(rect_b, 2.0, base_stroke, egui::StrokeKind::Inside);
                    painter.line_segment([center - perp * (sc * 0.45), center - perp * (sc * 0.18)], Stroke::new(2.0_f32, Color32::from_rgb(250, 204, 21)));
                    painter.text(
                        center + perp * (sc * 0.56),
                        Align2::CENTER_CENTER,
                        format!("{} {:.1}Ω", c.label, eff_r),
                        FontId::proportional(10.5),
                        txt_col,
                    );
                }
                CircuitCompKind::Capacitor { capacitance, .. } => {
                    let q0 = center - dir * (sc * 0.12);
                    let q1 = center + dir * (sc * 0.12);
                    let st = Stroke::new(2.6_f32, Color32::from_rgb(56, 189, 248));
                    painter.line_segment([q0 - perp * (sc * 0.40), q0 + perp * (sc * 0.40)], st);
                    painter.line_segment([q1 - perp * (sc * 0.40), q1 + perp * (sc * 0.40)], st);
                    painter.text(
                        center + perp * (sc * 0.62),
                        Align2::CENTER_CENTER,
                        format!("{} {:.0}mF", c.label, capacitance * 1000.0),
                        FontId::proportional(10.5),
                        txt_col,
                    );
                }
                CircuitCompKind::Diode { .. } => {
                    let tip = center + dir * (sc * 0.22);
                    let back = center - dir * (sc * 0.22);
                    painter.add(egui::Shape::convex_polygon(
                        vec![back - perp * (sc * 0.26), back + perp * (sc * 0.26), tip],
                        Color32::from_rgb(245, 158, 11),
                        base_stroke,
                    ));
                    painter.line_segment([tip - perp * (sc * 0.28), tip + perp * (sc * 0.28)], Stroke::new(2.8_f32, txt_col));
                    painter.text(
                        center + perp * (sc * 0.55),
                        Align2::CENTER_CENTER,
                        &c.label,
                        FontId::proportional(10.0),
                        txt_col,
                    );
                }
                CircuitCompKind::Switch { closed } => {
                    painter.circle_filled(b0, 3.5, txt_col);
                    painter.circle_filled(b1, 3.5, txt_col);
                    let end = if *closed {
                        b1
                    } else {
                        b0 + dir * (sc * 0.72) + perp * (sc * 0.36)
                    };
                    let sw_col = if *closed {
                        Color32::from_rgb(34, 197, 94)
                    } else {
                        Color32::from_rgb(239, 68, 68)
                    };
                    painter.line_segment([b0, end], Stroke::new(3.0_f32, sw_col));
                    painter.text(
                        center + perp * (sc * 0.58),
                        Align2::CENTER_CENTER,
                        format!("{} ({})", c.label, if *closed { "ON" } else { "OFF" }),
                        FontId::proportional(10.5),
                        sw_col,
                    );
                }
                CircuitCompKind::Lamp { .. } => {
                    let pwr = reading.map(|(_, _, p)| p).unwrap_or(0.0);
                    let glow = ((pwr / 15.0) as f32).clamp(0.0, 1.0);
                    if glow > 0.02 {
                        painter.circle_filled(
                            center,
                            sc * (0.45 + 0.45 * glow),
                            Color32::from_rgba_unmultiplied(250, 204, 21, (glow * 130.0) as u8),
                        );
                    }
                    painter.circle(
                        center,
                        sc * 0.40,
                        Color32::from_rgba_unmultiplied(250, 204, 21, (40.0 + 180.0 * glow) as u8),
                        base_stroke,
                    );
                    let d = EguiVec2::splat(sc * 0.24);
                    painter.line_segment([center - d, center + d], Stroke::new(1.6_f32, txt_col));
                    painter.line_segment([Pos2::new(center.x - d.x, center.y + d.y), Pos2::new(center.x + d.x, center.y - d.y)], Stroke::new(1.6_f32, txt_col));
                    painter.text(
                        center + perp * (sc * 0.62),
                        Align2::CENTER_CENTER,
                        format!("{} {:.1}W", c.label, pwr),
                        FontId::proportional(10.5),
                        txt_col,
                    );
                }
                CircuitCompKind::PortInput { port_name, mode, .. } => {
                    let r = Rect::from_center_size(center, EguiVec2::new(sc * 0.92, sc * 0.64));
                    painter.rect(
                        r,
                        CornerRadius::same(5),
                        Color32::from_rgba_unmultiplied(14, 116, 144, 165),
                        base_stroke,
                        egui::StrokeKind::Inside,
                    );
                    painter.text(
                        center,
                        Align2::CENTER_CENTER,
                        format!("IN:{port_name}"),
                        FontId::proportional(10.5),
                        Color32::WHITE,
                    );
                    painter.text(
                        center + perp * (sc * 0.62),
                        Align2::CENTER_CENTER,
                        mode.label(),
                        FontId::proportional(9.5),
                        Color32::from_rgb(56, 189, 248),
                    );
                }
                CircuitCompKind::PortOutput { port_name, .. } => {
                    let (v, i, _) = reading.unwrap_or((0.0, 0.0, 0.0));
                    let r = Rect::from_center_size(center, EguiVec2::new(sc * 0.96, sc * 0.64));
                    let fill = if v.abs() > 0.5 {
                        Color32::from_rgba_unmultiplied(22, 163, 74, 175)
                    } else {
                        Color32::from_rgba_unmultiplied(71, 85, 105, 165)
                    };
                    painter.rect(r, CornerRadius::same(5), fill, base_stroke, egui::StrokeKind::Inside);
                    painter.text(
                        center,
                        Align2::CENTER_CENTER,
                        format!("OUT:{port_name}"),
                        FontId::proportional(10.5),
                        Color32::WHITE,
                    );
                    painter.text(
                        center + perp * (sc * 0.62),
                        Align2::CENTER_CENTER,
                        format!("{v:.1}V {i:.2}A"),
                        FontId::proportional(10.0),
                        Color32::from_rgb(74, 222, 128),
                    );
                }
                CircuitCompKind::Ground => {}
            }
        } else if let CircuitCompKind::Ground = c.kind {
            let p = self.grid_to_screen(rect, pins[0][0] as f32, pins[0][1] as f32);
            painter.circle_filled(p, 3.6, Color32::from_rgb(148, 163, 184));
            let top = p + EguiVec2::new(0.0, sc * 0.25);
            painter.line_segment([p, top], base_stroke);
            for (k, w) in [(0, 0.42), (1, 0.27), (2, 0.12)] {
                let y = top.y + k as f32 * 4.5;
                painter.line_segment(
                    [Pos2::new(p.x - sc * w, y), Pos2::new(p.x + sc * w, y)],
                    base_stroke,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fit_view_frames_schematic_on_narrow_phone() {
        let mut lab = CircuitLabState::default();
        lab.load_template(CircuitTemplate::DualPowerBox);
        lab.fit_view(EguiVec2::new(340.0, 420.0));
        assert!(lab.cell_px >= 20.0 && lab.cell_px <= 44.0);
        // Wide phone/desktop viewport should zoom in further than narrow phone viewport.
        let phone_px = lab.cell_px;
        lab.fit_view(EguiVec2::new(1100.0, 800.0));
        assert!(lab.cell_px >= phone_px);
    }
}
