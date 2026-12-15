use eframe::egui::{
    self, Color32, CornerRadius, FontFamily, FontId, Margin, Painter, Pos2, Rect, RichText, Shadow,
    Stroke, TextStyle, Vec2 as EguiVec2,
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StudioTheme {
    #[default]
    SlateDark,
    Blueprint,
    PaperLight,
}

impl StudioTheme {
    pub const ALL: &'static [StudioTheme] = &[
        StudioTheme::SlateDark,
        StudioTheme::Blueprint,
        StudioTheme::PaperLight,
    ];

    pub fn slug(self) -> &'static str {
        match self {
            Self::SlateDark => "dark",
            Self::Blueprint => "blueprint",
            Self::PaperLight => "light",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::SlateDark => "Studio Dark",
            Self::Blueprint => "Blueprint",
            Self::PaperLight => "Paper Light",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::SlateDark => Self::Blueprint,
            Self::Blueprint => Self::PaperLight,
            Self::PaperLight => Self::SlateDark,
        }
    }

    pub fn is_dark(self) -> bool {
        !matches!(self, Self::PaperLight)
    }

    pub fn from_slug(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "dark" | "obsidian" | "slate" | "slate-dark" | "studio-dark" | "graphite" => {
                Some(Self::SlateDark)
            }
            "light" | "paper" | "paper-light" => Some(Self::PaperLight),
            "blueprint" | "navy" => Some(Self::Blueprint),
            _ => None,
        }
    }
}

/// Matte engineering workstation color tokens (zero translucency / glass blur).
#[derive(Debug, Clone, Copy)]
pub struct ThemeTokens {
    pub bg_canvas: Color32,
    pub bg_panel: Color32,
    pub bg_card: Color32,
    pub bg_well: Color32,
    pub bg_ctrl: Color32,
    pub bg_ctrl_hover: Color32,
    pub border_subtle: Color32,
    pub border_strong: Color32,
    pub accent: Color32,
    pub accent_soft: Color32,
    pub accent_stroke: Color32,
    pub accent_text: Color32,
    pub text_primary: Color32,
    pub text_secondary: Color32,
    pub text_muted: Color32,
    pub success: Color32,
    pub warning: Color32,
    pub danger: Color32,
    pub danger_soft: Color32,
    pub danger_stroke: Color32,
}

pub fn theme_tokens(theme: StudioTheme) -> ThemeTokens {
    match theme {
        StudioTheme::SlateDark => ThemeTokens {
            bg_canvas: Color32::from_rgb(12, 16, 23),
            bg_panel: Color32::from_rgb(19, 24, 32),
            bg_card: Color32::from_rgb(24, 31, 42),
            bg_well: Color32::from_rgb(14, 18, 25),
            bg_ctrl: Color32::from_rgb(30, 38, 52),
            bg_ctrl_hover: Color32::from_rgb(39, 50, 68),
            border_subtle: Color32::from_rgb(37, 47, 63),
            border_strong: Color32::from_rgb(54, 69, 92),
            accent: Color32::from_rgb(59, 130, 246),
            accent_soft: Color32::from_rgb(26, 46, 76),
            accent_stroke: Color32::from_rgb(78, 142, 247),
            accent_text: Color32::from_rgb(147, 197, 253),
            text_primary: Color32::from_rgb(232, 238, 246),
            text_secondary: Color32::from_rgb(159, 172, 191),
            text_muted: Color32::from_rgb(108, 121, 142),
            success: Color32::from_rgb(22, 163, 74),
            warning: Color32::from_rgb(217, 119, 6),
            danger: Color32::from_rgb(220, 38, 38),
            danger_soft: Color32::from_rgb(63, 24, 29),
            danger_stroke: Color32::from_rgb(185, 62, 68),
        },
        StudioTheme::Blueprint => ThemeTokens {
            bg_canvas: Color32::from_rgb(8, 19, 38),
            bg_panel: Color32::from_rgb(11, 25, 48),
            bg_card: Color32::from_rgb(15, 34, 64),
            bg_well: Color32::from_rgb(7, 16, 33),
            bg_ctrl: Color32::from_rgb(20, 44, 80),
            bg_ctrl_hover: Color32::from_rgb(28, 58, 102),
            border_subtle: Color32::from_rgb(28, 56, 98),
            border_strong: Color32::from_rgb(45, 84, 138),
            accent: Color32::from_rgb(14, 165, 233),
            accent_soft: Color32::from_rgb(14, 52, 88),
            accent_stroke: Color32::from_rgb(56, 189, 248),
            accent_text: Color32::from_rgb(125, 211, 252),
            text_primary: Color32::from_rgb(228, 241, 255),
            text_secondary: Color32::from_rgb(147, 184, 224),
            text_muted: Color32::from_rgb(98, 138, 184),
            success: Color32::from_rgb(16, 185, 129),
            warning: Color32::from_rgb(245, 158, 11),
            danger: Color32::from_rgb(239, 68, 68),
            danger_soft: Color32::from_rgb(66, 26, 38),
            danger_stroke: Color32::from_rgb(200, 72, 82),
        },
        StudioTheme::PaperLight => ThemeTokens {
            bg_canvas: Color32::from_rgb(247, 249, 252),
            bg_panel: Color32::from_rgb(239, 243, 248),
            bg_card: Color32::from_rgb(255, 255, 255),
            bg_well: Color32::from_rgb(228, 234, 242),
            bg_ctrl: Color32::from_rgb(255, 255, 255),
            bg_ctrl_hover: Color32::from_rgb(241, 246, 252),
            border_subtle: Color32::from_rgb(212, 220, 232),
            border_strong: Color32::from_rgb(184, 196, 212),
            accent: Color32::from_rgb(37, 99, 235),
            accent_soft: Color32::from_rgb(219, 234, 254),
            accent_stroke: Color32::from_rgb(59, 130, 246),
            accent_text: Color32::from_rgb(29, 78, 216),
            text_primary: Color32::from_rgb(15, 23, 42),
            text_secondary: Color32::from_rgb(71, 85, 105),
            text_muted: Color32::from_rgb(100, 116, 139),
            success: Color32::from_rgb(22, 163, 74),
            warning: Color32::from_rgb(217, 119, 6),
            danger: Color32::from_rgb(220, 38, 38),
            danger_soft: Color32::from_rgb(254, 226, 226),
            danger_stroke: Color32::from_rgb(239, 68, 68),
        },
    }
}

pub fn apply_studio_theme(ctx: &egui::Context, theme: StudioTheme) {
    let t = theme_tokens(theme);
    let mut style = (*ctx.style()).clone();

    style.text_styles = [
        (TextStyle::Heading, FontId::new(14.5, FontFamily::Proportional)),
        (TextStyle::Body, FontId::new(12.2, FontFamily::Proportional)),
        (TextStyle::Monospace, FontId::new(11.3, FontFamily::Monospace)),
        (TextStyle::Button, FontId::new(11.8, FontFamily::Proportional)),
        (TextStyle::Small, FontId::new(10.3, FontFamily::Proportional)),
    ]
    .into();

    style.spacing.item_spacing = EguiVec2::new(6.0, 5.0);
    style.spacing.button_padding = EguiVec2::new(8.5, 4.5);
    style.spacing.interact_size = EguiVec2::new(32.0, 23.0);
    style.spacing.slider_width = 112.0;
    style.spacing.combo_width = 180.0;
    style.spacing.window_margin = Margin::same(12);
    style.spacing.menu_margin = Margin::same(6);
    style.spacing.indent = 14.0;

    let cr = CornerRadius::same(5);
    let mut visuals = if theme.is_dark() {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };

    visuals.override_text_color = Some(t.text_primary);
    visuals.panel_fill = t.bg_panel;
    visuals.window_fill = t.bg_card;
    visuals.extreme_bg_color = t.bg_well;
    visuals.faint_bg_color = t.bg_well;
    visuals.code_bg_color = t.bg_well;
    visuals.hyperlink_color = t.accent_text;
    visuals.warn_fg_color = t.warning;
    visuals.error_fg_color = t.danger;

    visuals.window_corner_radius = CornerRadius::same(8);
    visuals.menu_corner_radius = CornerRadius::same(7);
    visuals.window_stroke = Stroke::new(1.0_f32, t.border_strong);
    visuals.window_shadow = Shadow {
        offset: [0, 6],
        blur: 18,
        spread: 0,
        color: Color32::from_black_alpha(if theme.is_dark() { 110 } else { 32 }),
    };
    visuals.popup_shadow = Shadow {
        offset: [0, 4],
        blur: 12,
        spread: 0,
        color: Color32::from_black_alpha(if theme.is_dark() { 95 } else { 28 }),
    };

    visuals.widgets.noninteractive.corner_radius = cr;
    visuals.widgets.noninteractive.bg_fill = t.bg_card;
    visuals.widgets.noninteractive.weak_bg_fill = t.bg_well;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, t.border_subtle);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, t.text_secondary);

    visuals.widgets.inactive.corner_radius = cr;
    visuals.widgets.inactive.bg_fill = t.bg_ctrl;
    visuals.widgets.inactive.weak_bg_fill = t.bg_ctrl;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, t.border_subtle);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, t.text_primary);

    visuals.widgets.hovered.corner_radius = cr;
    visuals.widgets.hovered.bg_fill = t.bg_ctrl_hover;
    visuals.widgets.hovered.weak_bg_fill = t.bg_ctrl_hover;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, t.border_strong);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0_f32, t.text_primary);
    visuals.widgets.hovered.expansion = 0.0;

    visuals.widgets.active.corner_radius = cr;
    visuals.widgets.active.bg_fill = t.accent_soft;
    visuals.widgets.active.weak_bg_fill = t.accent_soft;
    visuals.widgets.active.bg_stroke = Stroke::new(1.0_f32, t.accent_stroke);
    visuals.widgets.active.fg_stroke = Stroke::new(1.2_f32, t.text_primary);
    visuals.widgets.active.expansion = 0.0;

    visuals.widgets.open.corner_radius = cr;
    visuals.widgets.open.bg_fill = t.bg_ctrl_hover;
    visuals.widgets.open.weak_bg_fill = t.bg_ctrl_hover;
    visuals.widgets.open.bg_stroke = Stroke::new(1.0_f32, t.accent_stroke);
    visuals.widgets.open.fg_stroke = Stroke::new(1.0_f32, t.text_primary);

    visuals.selection.bg_fill = t.accent_soft;
    visuals.selection.stroke = Stroke::new(1.0_f32, t.accent_stroke);
    visuals.striped = false;

    style.visuals = visuals;
    let egui_theme = if theme.is_dark() {
        egui::Theme::Dark
    } else {
        egui::Theme::Light
    };
    ctx.set_theme(egui_theme);
    ctx.set_style_of(egui_theme, style);
}

/// Renders an elevated matte inspector section card with an uppercase tracked title.
pub fn section_card(
    ui: &mut egui::Ui,
    theme: StudioTheme,
    title: &str,
    add_contents: impl FnOnce(&mut egui::Ui),
) {
    section_card_with_header(ui, theme, title, |_| {}, add_contents);
}

pub fn section_card_with_header(
    ui: &mut egui::Ui,
    theme: StudioTheme,
    title: &str,
    header_right: impl FnOnce(&mut egui::Ui),
    add_contents: impl FnOnce(&mut egui::Ui),
) {
    let t = theme_tokens(theme);
    egui::Frame::NONE
        .fill(t.bg_card)
        .stroke(Stroke::new(1.0_f32, t.border_subtle))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::symmetric(10, 8))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(title)
                        .size(10.0)
                        .strong()
                        .color(t.text_muted),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), header_right);
            });
            ui.add_space(3.0);
            let sep_rect = ui.allocate_space(EguiVec2::new(ui.available_width(), 1.0)).1;
            ui.painter().line_segment(
                [sep_rect.left_center(), sep_rect.right_center()],
                Stroke::new(1.0_f32, t.border_subtle),
            );
            ui.add_space(6.0);
            add_contents(ui);
        });
}

/// Recessed matte pill container for grouped controls (tabs, transport, workspace switcher).
pub fn segmented_group<R>(
    ui: &mut egui::Ui,
    theme: StudioTheme,
    add_contents: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    let t = theme_tokens(theme);
    egui::Frame::NONE
        .fill(t.bg_well)
        .stroke(Stroke::new(1.0_f32, t.border_subtle))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::same(2))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 2.0;
                add_contents(ui)
            })
            .inner
        })
        .inner
}

/// Renders a crisp 1px vertical hairline divider inside horizontal toolbars.
pub fn toolbar_divider(ui: &mut egui::Ui, theme: StudioTheme) {
    let t = theme_tokens(theme);
    let (rect, _) = ui.allocate_exact_size(EguiVec2::new(5.0, 18.0), egui::Sense::hover());
    ui.painter().line_segment(
        [
            Pos2::new(rect.center().x, rect.top() + 1.0),
            Pos2::new(rect.center().x, rect.bottom() - 1.0),
        ],
        Stroke::new(1.0_f32, t.border_subtle),
    );
}

/// Crisp compact toggle chip used in toolbars, segmented controls, and preset rows.
pub fn chip_button(
    ui: &mut egui::Ui,
    theme: StudioTheme,
    active: bool,
    label: &str,
) -> egui::Response {
    let t = theme_tokens(theme);
    let text_col = if active { t.accent_text } else { t.text_secondary };
    let fill = if active { t.accent_soft } else { Color32::TRANSPARENT };
    let stroke = if active {
        Stroke::new(1.0_f32, t.accent_stroke)
    } else {
        Stroke::NONE
    };
    ui.add(
        egui::Button::new(RichText::new(label).size(11.3).color(text_col))
            .fill(fill)
            .stroke(stroke)
            .corner_radius(CornerRadius::same(4)),
    )
}

/// Compact recessed monospace pill for clock, version, and metric badges.
pub fn mono_badge(ui: &mut egui::Ui, theme: StudioTheme, text: &str) {
    let t = theme_tokens(theme);
    egui::Frame::NONE
        .fill(t.bg_well)
        .stroke(Stroke::new(1.0_f32, t.border_subtle))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(Margin::symmetric(6, 2))
        .show(ui, |ui| {
            ui.label(RichText::new(text).monospace().size(11.0).color(t.text_primary));
        });
}

/// Fixed-width tinted symbol pill for the Force Vector Legend and item headers.
pub fn color_tag_badge(ui: &mut egui::Ui, symbol: &str, color: Color32) {
    let bg = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 30);
    let border = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 125);
    egui::Frame::NONE
        .fill(bg)
        .stroke(Stroke::new(1.0_f32, border))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(Margin::symmetric(5, 1))
        .show(ui, |ui| {
            ui.set_min_width(20.0);
            ui.centered_and_justified(|ui| {
                ui.label(RichText::new(symbol).monospace().size(10.5).strong().color(color));
            });
        });
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToolIconKind {
    Select,
    Box,
    Circle,
    Ramp,
    Seesaw,
    Wall,
    Polygon,
    Cogwheel,
    Wheel,
    Electric,
    Pulley,
    Spring,
    Cable,
    Belt,
    Rod,
    PinMotor,
    Force,
    Velocity,
    Fluid,
    Measure,
}

/// Paints a crisp font-independent vector icon inside `rect`.
pub fn paint_tool_icon(painter: &Painter, rect: Rect, kind: ToolIconKind, color: Color32) {
    let r = rect.shrink(3.5);
    let c = r.center();
    let s = Stroke::new(1.7_f32, color);

    match kind {
        ToolIconKind::Select => {
            let p0 = Pos2::new(r.left() + 2.0, r.top() + 1.0);
            let p1 = Pos2::new(r.left() + 2.0, r.bottom() - 2.0);
            let p2 = Pos2::new(r.left() + 6.0, r.bottom() - 5.5);
            let p3 = Pos2::new(r.right() - 2.0, r.bottom() - 6.0);
            painter.add(egui::Shape::convex_polygon(vec![p0, p1, p2, p3], color, Stroke::NONE));
        }
        ToolIconKind::Box => {
            painter.rect_stroke(r.shrink(1.0), 2.0, s, egui::StrokeKind::Inside);
        }
        ToolIconKind::Circle => {
            painter.circle_stroke(c, r.width().min(r.height()) * 0.45, s);
        }
        ToolIconKind::Ramp => {
            let pts = vec![
                Pos2::new(r.left(), r.bottom() - 1.0),
                Pos2::new(r.right(), r.bottom() - 1.0),
                Pos2::new(r.right(), r.top() + 2.0),
                Pos2::new(r.left(), r.bottom() - 1.0),
            ];
            painter.add(egui::Shape::line(pts, s));
        }
        ToolIconKind::Seesaw => {
            // Triangular fulcrum at bottom-center + tilted beam + pivot dot.
            let apex = Pos2::new(c.x, c.y + 1.5);
            let tri = vec![
                Pos2::new(c.x - 4.0, r.bottom() - 1.0),
                Pos2::new(c.x + 4.0, r.bottom() - 1.0),
                apex,
                Pos2::new(c.x - 4.0, r.bottom() - 1.0),
            ];
            painter.add(egui::Shape::line(tri, Stroke::new(1.5_f32, color)));
            let beam_l = Pos2::new(r.left() + 0.5, c.y - 2.0);
            let beam_r = Pos2::new(r.right() - 0.5, c.y + 4.5);
            painter.line_segment([beam_l, beam_r], Stroke::new(2.2_f32, color));
            painter.circle_filled(apex, 1.8, color);
        }
        ToolIconKind::Polygon => {
            let rad = r.width().min(r.height()) * 0.48;
            let pts: Vec<Pos2> = (0..5)
                .map(|k| {
                    let a = -std::f32::consts::FRAC_PI_2
                        + (k as f32) * std::f32::consts::TAU / 5.0;
                    Pos2::new(c.x + rad * a.cos(), c.y + rad * a.sin())
                })
                .collect();
            painter.add(egui::Shape::closed_line(pts, s));
        }
        ToolIconKind::Cogwheel => {
            let r_outer = r.width().min(r.height()) * 0.50;
            let r_inner = r_outer * 0.68;
            let n = 6;
            let dt = std::f32::consts::TAU / n as f32;
            let mut pts = Vec::with_capacity(n * 4);
            for k in 0..n {
                let a = k as f32 * dt;
                for (ang, rad) in [
                    (a - 0.28 * dt, r_inner),
                    (a - 0.14 * dt, r_outer),
                    (a + 0.14 * dt, r_outer),
                    (a + 0.28 * dt, r_inner),
                ] {
                    pts.push(Pos2::new(c.x + rad * ang.cos(), c.y + rad * ang.sin()));
                }
            }
            painter.add(egui::Shape::closed_line(pts, Stroke::new(1.5_f32, color)));
            painter.circle_stroke(c, r_inner * 0.45, Stroke::new(1.4_f32, color));
        }
        ToolIconKind::Wheel => {
            let r_outer = r.width().min(r.height()) * 0.48;
            let r_rim = r_outer * 0.56;
            painter.circle_stroke(c, r_outer, Stroke::new(2.4_f32, color));
            painter.circle_stroke(c, r_rim, Stroke::new(1.2_f32, color));
            for k in 0..4 {
                let a = (k as f32) * std::f32::consts::FRAC_PI_2 + 0.35;
                let p = Pos2::new(c.x + r_rim * a.cos(), c.y + r_rim * a.sin());
                painter.line_segment([c, p], Stroke::new(1.2_f32, color));
            }
            painter.circle_filled(c, 1.8_f32, color);
        }
        ToolIconKind::Electric => {
            let bolt = [
                Pos2::new(c.x + 1.5, r.top()),
                Pos2::new(c.x - 4.0, c.y + 1.0),
                Pos2::new(c.x + 0.5, c.y + 1.0),
                Pos2::new(c.x - 1.5, r.bottom()),
                Pos2::new(c.x + 4.5, c.y - 1.0),
                Pos2::new(c.x, c.y - 1.0),
            ];
            painter.add(egui::Shape::convex_polygon(bolt.to_vec(), color, Stroke::NONE));
        }
        ToolIconKind::Wall => {
            let wr = Rect::from_center_size(c, EguiVec2::new(r.width(), r.height() * 0.42));
            painter.rect_stroke(wr, 1.5, s, egui::StrokeKind::Inside);
            painter.line_segment(
                [Pos2::new(wr.left() + 3.0, wr.bottom()), Pos2::new(wr.center().x, wr.top())],
                Stroke::new(1.2_f32, color),
            );
            painter.line_segment(
                [Pos2::new(wr.center().x, wr.bottom()), Pos2::new(wr.right() - 3.0, wr.top())],
                Stroke::new(1.2_f32, color),
            );
        }
        ToolIconKind::Pulley => {
            let rad = r.width().min(r.height()) * 0.40;
            painter.circle_stroke(c, rad, s);
            painter.circle_filled(c, 2.0, color);
            painter.line_segment(
                [Pos2::new(c.x - rad, c.y), Pos2::new(c.x - rad, r.bottom())],
                Stroke::new(1.3_f32, color),
            );
            painter.line_segment(
                [Pos2::new(c.x + rad, c.y), Pos2::new(c.x + rad, r.bottom())],
                Stroke::new(1.3_f32, color),
            );
        }
        ToolIconKind::Spring => {
            let mut pts = Vec::with_capacity(8);
            pts.push(Pos2::new(r.left(), c.y));
            let n = 5;
            for i in 0..n {
                let t = (i as f32 + 0.5) / n as f32;
                let x = r.left() + r.width() * t;
                let y = c.y + if i % 2 == 0 { -4.2 } else { 4.2 };
                pts.push(Pos2::new(x, y));
            }
            pts.push(Pos2::new(r.right(), c.y));
            painter.add(egui::Shape::line(pts, s));
        }
        ToolIconKind::Cable => {
            let pts = vec![
                Pos2::new(r.left() + 1.0, r.top() + 2.0),
                Pos2::new(c.x - 1.0, r.bottom() - 2.0),
                Pos2::new(r.right() - 1.0, r.top() + 2.0),
            ];
            painter.add(egui::Shape::line(pts, s));
            painter.circle_filled(Pos2::new(r.left() + 1.0, r.top() + 2.0), 2.0, color);
            painter.circle_filled(Pos2::new(r.right() - 1.0, r.top() + 2.0), 2.0, color);
        }
        ToolIconKind::Belt => {
            let c1 = Pos2::new(r.left() + r.width() * 0.28, c.y + 1.5);
            let c2 = Pos2::new(r.right() - r.width() * 0.24, c.y - 1.5);
            let r1 = (r.width().min(r.height()) * 0.28).max(3.0);
            let r2 = (r1 * 0.72).max(2.2);
            painter.circle_stroke(c1, r1, Stroke::new(1.5_f32, color));
            painter.circle_filled(c1, 1.5, color);
            painter.circle_stroke(c2, r2, Stroke::new(1.5_f32, color));
            painter.circle_filled(c2, 1.3, color);
            painter.line_segment(
                [Pos2::new(c1.x, c1.y - r1), Pos2::new(c2.x, c2.y - r2)],
                Stroke::new(1.6_f32, color),
            );
            painter.line_segment(
                [Pos2::new(c1.x, c1.y + r1), Pos2::new(c2.x, c2.y + r2)],
                Stroke::new(1.6_f32, color),
            );
        }
        ToolIconKind::Rod => {
            let a = Pos2::new(r.left() + 2.0, r.bottom() - 2.0);
            let b = Pos2::new(r.right() - 2.0, r.top() + 2.0);
            painter.line_segment([a, b], Stroke::new(2.3_f32, color));
            painter.circle_filled(a, 2.5, color);
            painter.circle_filled(b, 2.5, color);
        }
        ToolIconKind::PinMotor => {
            painter.circle_stroke(c, r.width() * 0.36, s);
            painter.circle_filled(c, 2.3, color);
        }
        ToolIconKind::Force => {
            let a = Pos2::new(r.left() + 1.0, r.bottom() - 1.0);
            let b = Pos2::new(r.right() - 1.0, r.top() + 1.0);
            painter.line_segment([a, b], Stroke::new(2.0_f32, color));
            painter.line_segment(
                [b, Pos2::new(b.x - 5.5, b.y + 0.5)],
                Stroke::new(1.8_f32, color),
            );
            painter.line_segment(
                [b, Pos2::new(b.x - 0.5, b.y + 5.5)],
                Stroke::new(1.8_f32, color),
            );
        }
        ToolIconKind::Velocity => {
            // Dashed parabolic arc + launch arrow.
            let a = Pos2::new(r.left() + 1.0, r.bottom() - 2.0);
            let mid = Pos2::new(c.x, r.top() + 1.0);
            let b = Pos2::new(r.right() - 1.0, r.bottom() - 2.0);
            painter.line_segment([a, mid], Stroke::new(1.6_f32, color));
            painter.line_segment([mid, b], Stroke::new(1.3_f32, color));
            painter.circle_filled(a, 2.2, color);
        }
        ToolIconKind::Fluid => {
            let mut pts = Vec::new();
            for i in 0..=8 {
                let t = i as f32 / 8.0;
                let x = r.left() + r.width() * t;
                let y = c.y - 1.5 + (t * std::f32::consts::TAU).sin() * 2.2;
                pts.push(Pos2::new(x, y));
            }
            painter.add(egui::Shape::line(pts, s));
            let wr = Rect::from_min_max(Pos2::new(r.left(), c.y + 1.5), r.right_bottom());
            painter.rect_filled(
                wr,
                2.0,
                Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 95),
            );
        }
        ToolIconKind::Measure => {
            painter.line_segment(
                [Pos2::new(r.left(), r.bottom() - 3.0), Pos2::new(r.right(), r.top() + 3.0)],
                s,
            );
            painter.line_segment(
                [Pos2::new(r.left(), r.bottom() - 6.0), Pos2::new(r.left() + 3.0, r.bottom() - 1.0)],
                Stroke::new(1.4_f32, color),
            );
            painter.line_segment(
                [Pos2::new(r.right() - 3.0, r.top() + 1.0), Pos2::new(r.right(), r.top() + 6.0)],
                Stroke::new(1.4_f32, color),
            );
        }
    }
}
