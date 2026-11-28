#![cfg_attr(all(not(debug_assertions), not(test)), windows_subsystem = "windows")]

use eframe::egui;
use rusted_physics::app::RustedPhysicsApp;
use rusted_physics::model::Scene;

fn print_help() {
    println!(
        "rusted-physics {}
Rusted Physics — Interactive 2D school physics problem drawing and simulation studio

USAGE:
    rusted-physics [SCENE.json]    Launch graphical physics simulator (optionally loading a saved scene)
    rusted-physics --version       Print version
    rusted-physics --help          Show this help message",
        env!("CARGO_PKG_VERSION")
    );
}

fn main() -> eframe::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        print_help();
        return Ok(());
    }
    if args.iter().any(|a| a == "--version" || a == "-V") {
        println!("rusted-physics {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }

    let initial_scene = args
        .iter()
        .find(|a| !a.starts_with('-'))
        .and_then(|path| std::fs::read_to_string(path).ok())
        .and_then(|text| serde_json::from_str::<Scene>(&text).ok());

    let mut viewport = egui::ViewportBuilder::default()
        .with_app_id("rusted-physics")
        .with_title("Rusted Physics — 2D School Physics Simulator")
        .with_inner_size([1240.0, 780.0])
        .with_min_inner_size([840.0, 540.0]);

    if let Ok(icon) =
        eframe::icon_data::from_png_bytes(include_bytes!("../assets/rusted-physics.png"))
    {
        viewport = viewport.with_icon(icon);
    }

    let native_options = eframe::NativeOptions {
        viewport,
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };

    eframe::run_native(
        "Rusted Physics",
        native_options,
        Box::new(|cc| Ok(Box::new(RustedPhysicsApp::new(cc, initial_scene)))),
    )
}
