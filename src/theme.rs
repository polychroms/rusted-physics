use eframe::egui::{self, Color32, CornerRadius, Painter, Pos2, Rect, Stroke, Vec2 as EguiVec2};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StudioTheme {
    #[default]
    LiquidRust,
    SlateDark,
    PaperLight,
    Blueprint,
}

impl StudioTheme {
    pub const ALL: &'static [StudioTheme] = &[
        StudioTheme::LiquidRust,
        StudioTheme::SlateDark,
        StudioTheme::Blueprint,
        StudioTheme::PaperLight,
    ];

    pub fn slug(self) -> &'static str {
        match self {
            Self::LiquidRust => "liquid-rust",
            Self::SlateDark => "slate-dark",
            Self::Blueprint => "blueprint",
            Self::PaperLight => "paper-light",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::LiquidRust => "Liquid Rust",
            Self::SlateDark => "Slate Dark",
            Self::PaperLight => "Paper Light",
            Self::Blueprint => "Blueprint",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::LiquidRust => Self::SlateDark,
            Self::SlateDark => Self::Blueprint,
            Self::Blueprint => Self::PaperLight,
            Self::PaperLight => Self::LiquidRust,
        }
    }

    pub fn is_dark(self) -> bool {
        !matches!(self, Self::PaperLight)
    }

    pub fn from_slug(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "rust" | "liquid" | "liquid-rust" | "liquidrust" => Some(Self::LiquidRust),
            "dark" | "obsidian" | "slate" | "slate-dark" => Some(Self::SlateDark),
            "light" | "paper" | "paper-light" => Some(Self::PaperLight),
            "blueprint" | "navy" => Some(Self::Blueprint),
            _ => None,
        }
    }
}

pub fn apply_studio_theme(ctx: &egui::Context, theme: StudioTheme) {
    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = EguiVec2::new(6.0, 5.0);
    style.spacing.button_padding = EguiVec2::new(9.0, 5.0);
    style.spacing.window_margin = egui::Margin::same(12);

    let cr = CornerRadius::same(6);
    let mut visuals = if theme.is_dark() {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };

    visuals.widgets.noninteractive.corner_radius = cr;
    visuals.widgets.inactive.corner_radius = cr;
    visuals.widgets.hovered.corner_radius = cr;
    visuals.widgets.active.corner_radius = cr;
    visuals.widgets.open.corner_radius = cr;
    visuals.window_corner_radius = CornerRadius::same(10);

    match theme {
        StudioTheme::LiquidRust => {
            visuals.panel_fill = Color32::from_rgb(20, 12, 16);
            visuals.window_fill = Color32::from_rgb(24, 14, 19);
            visuals.extreme_bg_color = Color32::from_rgb(11, 7, 10);
            visuals.faint_bg_color = Color32::from_rgb(30, 18, 22);
            visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(34, 20, 25);
            visuals.widgets.noninteractive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(92, 52, 42));
            visuals.widgets.inactive.bg_fill = Color32::from_rgb(42, 24, 29);
            visuals.widgets.inactive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(112, 64, 48));
            visuals.widgets.hovered.bg_fill = Color32::from_rgb(66, 36, 38);
            visuals.widgets.hovered.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(255, 166, 118));
            visuals.widgets.active.bg_fill = Color32::from_rgb(255, 138, 76);
            visuals.selection.bg_fill = Color32::from_rgb(194, 78, 30);
            visuals.selection.stroke = Stroke::new(1.0_f32, Color32::from_rgb(255, 232, 216));
        }
        StudioTheme::SlateDark => {
            visuals.panel_fill = Color32::from_rgb(15, 20, 28);
            visuals.window_fill = Color32::from_rgb(19, 25, 35);
            visuals.extreme_bg_color = Color32::from_rgb(10, 14, 20);
            visuals.faint_bg_color = Color32::from_rgb(20, 27, 38);
            visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(22, 30, 42);
            visuals.widgets.noninteractive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(36, 48, 66));
            visuals.widgets.inactive.bg_fill = Color32::from_rgb(26, 35, 49);
            visuals.widgets.inactive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(42, 56, 76));
            visuals.widgets.hovered.bg_fill = Color32::from_rgb(38, 51, 70);
            visuals.widgets.hovered.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(76, 108, 148));
            visuals.widgets.active.bg_fill = Color32::from_rgb(234, 88, 12);
            visuals.selection.bg_fill = Color32::from_rgb(34, 98, 168);
            visuals.selection.stroke = Stroke::new(1.0_f32, Color32::from_rgb(224, 242, 254));
        }
        StudioTheme::Blueprint => {
            visuals.panel_fill = Color32::from_rgb(11, 24, 44);
            visuals.window_fill = Color32::from_rgb(14, 30, 54);
            visuals.extreme_bg_color = Color32::from_rgb(8, 18, 34);
            visuals.faint_bg_color = Color32::from_rgb(16, 34, 60);
            visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(18, 38, 68);
            visuals.widgets.noninteractive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(36, 68, 112));
            visuals.widgets.inactive.bg_fill = Color32::from_rgb(22, 45, 78);
            visuals.widgets.inactive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(44, 82, 132));
            visuals.widgets.hovered.bg_fill = Color32::from_rgb(30, 62, 104);
            visuals.widgets.active.bg_fill = Color32::from_rgb(14, 165, 233);
            visuals.selection.bg_fill = Color32::from_rgb(2, 132, 199);
            visuals.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);
        }
        StudioTheme::PaperLight => {
            visuals.panel_fill = Color32::from_rgb(245, 247, 250);
            visuals.window_fill = Color32::from_rgb(255, 255, 255);
            visuals.extreme_bg_color = Color32::from_rgb(255, 255, 255);
            visuals.faint_bg_color = Color32::from_rgb(238, 242, 247);
            visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(255, 255, 255);
            visuals.widgets.noninteractive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(216, 224, 234));
            visuals.widgets.inactive.bg_fill = Color32::from_rgb(255, 255, 255);
            visuals.widgets.inactive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(203, 213, 225));
            visuals.widgets.hovered.bg_fill = Color32::from_rgb(236, 243, 252);
            visuals.widgets.hovered.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(100, 145, 210));
            visuals.widgets.active.bg_fill = Color32::from_rgb(37, 99, 235);
            visuals.selection.bg_fill = Color32::from_rgb(37, 99, 235);
            visuals.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);
        }
    }

    style.visuals = visuals;
    let egui_theme = if theme.is_dark() {
        egui::Theme::Dark
    } else {
        egui::Theme::Light
    };
    ctx.set_theme(egui_theme);
    ctx.set_style_of(egui_theme, style);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToolIconKind {
    Select,
    Box,
    Circle,
    Ramp,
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
