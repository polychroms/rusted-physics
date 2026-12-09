use crate::app::{AppLaunchOptions, RustedPhysicsApp};
use crate::export::{export_scene_svg, export_telemetry_csv, format_cli_report};
use crate::model::{decode_preset_file, encode_scene_for_path, Scene, SimTelemetry};
use crate::physics::{compute_static_telemetry, step_scene};
use crate::presets::{build_preset, PresetId};
use crate::theme::StudioTheme;
use crate::updater::{spawn_check, spawn_install, UpdateEvent, CURRENT_VERSION};
use clap::{Parser, Subcommand};
use eframe::egui;
use std::path::{Path, PathBuf};
use std::time::Instant;

const CLI_EXAMPLES: &str = "\
EXAMPLES:
  rusted-physics                                    Launch modern studio GUI
  rusted-physics preset.rphys                       Open saved preset (.rphys or .json) in GUI
  rusted-physics -p projectiles --play              Launch GUI and auto-play preset
  rusted-physics presets                            List all 16 built-in school presets
  rusted-physics run -p atwood -t 2.0 --csv out.csv Run headless simulation & export CSV
  rusted-physics export-svg -p archimedes -o fbd.svg Export publication-grade textbook SVG
  rusted-physics bench                              Benchmark XPBD solver speed & accuracy
  rusted-physics mcp                                Run MCP stdio server for AI agents
  rusted-physics update --check                     Check GitHub for newer releases";

#[derive(Debug, Parser)]
#[command(
    name = "rusted-physics",
    version,
    about = "Rusted Physics — Modern 2D school physics simulation studio & headless CLI",
    after_help = CLI_EXAMPLES
)]
pub struct Cli {
    #[command(subcommand)]
    pub command: Option<Commands>,

    /// Optional `.rphys` or `.json` preset file to load
    #[arg(value_name = "PRESET.rphys")]
    pub scene: Option<PathBuf>,

    /// Load a built-in school physics preset by slug (see `rusted-physics presets`)
    #[arg(short, long, value_name = "SLUG")]
    pub preset: Option<String>,

    /// Start simulation playing immediately when launching GUI
    #[arg(long)]
    pub play: bool,

    /// Studio color theme: `liquid-rust` (default), `dark`, `light`, or `blueprint`
    #[arg(long, value_name = "THEME")]
    pub theme: Option<String>,

    /// Launch classic eframe/egui GUI instead of the Tauri LiquidRust desktop studio
    #[arg(long, alias = "eframe")]
    pub classic_gui: bool,

    /// Override downward gravitational acceleration g (m/s²)
    #[arg(short, long, value_name = "G")]
    pub gravity: Option<f64>,

    /// Set body area density in kg/m² (`RHO` for all dynamic bodies, or `LABEL=RHO`)
    #[arg(long = "density", value_name = "[LABEL=]RHO")]
    pub density: Vec<String>,

    /// Override density (kg/m²) of all liquid/fluid buoyancy tanks
    #[arg(long = "fluid-density", value_name = "RHO")]
    pub fluid_density: Option<f64>,

    /// Override physics substeps per 1/60 s frame
    #[arg(long, value_name = "N")]
    pub substeps: Option<u32>,

    /// List all built-in school physics presets and exit
    #[arg(long)]
    pub list_presets: bool,

    /// Run headless in terminal without opening a GUI window
    #[arg(long)]
    pub headless: bool,

    /// Simulation duration in seconds for headless mode (default: 2.0 s)
    #[arg(short = 't', long, value_name = "SECONDS")]
    pub time: Option<f64>,

    /// Frame rate (Hz) used to step headless simulation
    #[arg(long, default_value_t = 60, value_name = "HZ")]
    pub fps: u32,

    /// Export recorded telemetry history to a CSV file (implies headless)
    #[arg(long, value_name = "FILE.csv")]
    pub export_csv: Option<PathBuf>,

    /// Export textbook Free-Body Diagram SVG to a file (implies headless)
    #[arg(long, value_name = "FILE.svg")]
    pub export_svg: Option<PathBuf>,

    /// Save final simulated preset to a `.rphys` (or `.json`) file (implies headless)
    #[arg(long, value_name = "FILE.rphys")]
    pub save_scene: Option<PathBuf>,

    /// Run physics throughput and energy-conservation benchmark
    #[arg(long)]
    pub benchmark: bool,

    /// Check GitHub releases for updates and exit
    #[arg(long)]
    pub check_update: bool,

    /// Download and install the latest GitHub release if newer
    #[arg(long)]
    pub update: bool,
}

#[derive(Debug, Subcommand)]
pub enum Commands {
    /// List all 16 built-in school physics presets and their CLI slugs
    Presets,

    /// Run a scene or preset headlessly and print/export scientific telemetry
    Run {
        /// Optional `.rphys` or `.json` preset file to load
        #[arg(value_name = "PRESET.rphys")]
        scene: Option<PathBuf>,

        /// Built-in preset slug (e.g. `atwood`, `inclined-pulley`, `archimedes`)
        #[arg(short, long, value_name = "SLUG")]
        preset: Option<String>,

        /// Duration to simulate in seconds
        #[arg(short, long, default_value_t = 2.0, value_name = "SECONDS")]
        time: f64,

        /// Simulation frame rate in Hz
        #[arg(long, default_value_t = 60, value_name = "HZ")]
        fps: u32,

        /// Override gravitational acceleration g (m/s²)
        #[arg(short, long, value_name = "G")]
        gravity: Option<f64>,

        /// Set body area density (`RHO` or `LABEL=RHO` in kg/m²)
        #[arg(long = "density", value_name = "[LABEL=]RHO")]
        density: Vec<String>,

        /// Override density (kg/m²) of fluid buoyancy tanks
        #[arg(long = "fluid-density", value_name = "RHO")]
        fluid_density: Option<f64>,

        /// Override physics substeps per frame
        #[arg(long, value_name = "N")]
        substeps: Option<u32>,

        /// Export time-series telemetry CSV
        #[arg(long = "csv", alias = "export-csv", value_name = "FILE.csv")]
        csv: Option<PathBuf>,

        /// Export textbook SVG diagram at end of run
        #[arg(long = "svg", alias = "export-svg", value_name = "FILE.svg")]
        svg: Option<PathBuf>,

        /// Save final preset state as `.rphys` (or `.json`)
        #[arg(long, value_name = "FILE.rphys")]
        save_scene: Option<PathBuf>,

        /// Suppress human-readable report table on stdout
        #[arg(short, long)]
        quiet: bool,
    },

    /// Render a scene or preset directly to a standalone textbook SVG diagram
    ExportSvg {
        /// Optional `.rphys` or `.json` preset file to render
        #[arg(value_name = "PRESET.rphys")]
        scene: Option<PathBuf>,

        /// Built-in preset slug
        #[arg(short, long, value_name = "SLUG")]
        preset: Option<String>,

        /// Output `.svg` path
        #[arg(short, long, value_name = "FILE.svg")]
        output: PathBuf,

        /// Optional warm-up simulation time in seconds before rendering
        #[arg(short, long, default_value_t = 0.0, value_name = "SECONDS")]
        time: f64,

        /// Hide Free-Body Diagram force vectors in exported SVG
        #[arg(long)]
        no_fbd: bool,

        /// Set body area density (`RHO` or `LABEL=RHO` in kg/m²)
        #[arg(long = "density", value_name = "[LABEL=]RHO")]
        density: Vec<String>,

        /// Override density (kg/m²) of fluid buoyancy tanks
        #[arg(long = "fluid-density", value_name = "RHO")]
        fluid_density: Option<f64>,
    },

    /// Run solver performance and SHM energy-conservation benchmark
    Bench {
        /// Simulated duration in seconds
        #[arg(short, long, default_value_t = 10.0)]
        time: f64,
    },

    /// Check GitHub for updates or self-update binary/AppImage
    Update {
        /// Only check whether an update is available without installing
        #[arg(long)]
        check: bool,
    },

    /// Start Model Context Protocol (MCP) JSON-RPC stdio server for AI agents
    Mcp {
        /// Optional initial `.rphys` or `.json` preset file to load
        #[arg(value_name = "PRESET.rphys")]
        scene: Option<PathBuf>,

        /// Optional initial built-in preset slug (default: inclined-pulley)
        #[arg(short, long, value_name = "SLUG")]
        preset: Option<String>,
    },
}

#[derive(Debug, Clone)]
pub struct HeadlessParams {
    pub scene_path: Option<PathBuf>,
    pub preset: Option<String>,
    pub duration_s: f64,
    pub fps: u32,
    pub gravity: Option<f64>,
    pub substeps: Option<u32>,
    pub density: Vec<String>,
    pub fluid_density: Option<f64>,
    pub csv_out: Option<PathBuf>,
    pub svg_out: Option<PathBuf>,
    pub scene_out: Option<PathBuf>,
    pub show_fbd_in_svg: bool,
    pub quiet: bool,
}

pub fn apply_density_overrides(
    scene: &mut Scene,
    density_specs: &[String],
    fluid_density: Option<f64>,
) -> Result<(), String> {
    if let Some(rho) = fluid_density {
        if !rho.is_finite() || rho <= 0.0 {
            return Err(format!("Fluid density must be > 0, got {rho}"));
        }
        for fz in &mut scene.fluids {
            fz.density = rho.clamp(0.05, 500.0);
        }
    }
    for spec in density_specs {
        if let Some((target_lbl, val_str)) = spec.split_once('=') {
            let rho: f64 = val_str
                .trim()
                .parse()
                .map_err(|_| format!("Invalid density value in '{spec}'"))?;
            if !rho.is_finite() || rho <= 0.0 {
                return Err(format!("Density must be > 0 in '{spec}'"));
            }
            let needle = target_lbl.trim().to_ascii_lowercase();
            let mut matched = false;
            for b in &mut scene.bodies {
                if !b.is_static && b.label.to_ascii_lowercase().contains(&needle) {
                    b.set_density(rho);
                    matched = true;
                }
            }
            if !matched {
                return Err(format!("No dynamic body label matches '{target_lbl}'"));
            }
        } else {
            let rho: f64 = spec
                .trim()
                .parse()
                .map_err(|_| format!("Invalid density value '{spec}'"))?;
            if !rho.is_finite() || rho <= 0.0 {
                return Err(format!("Density must be > 0, got {rho}"));
            }
            scene.settings.default_density = rho.clamp(0.01, 2000.0);
            for b in &mut scene.bodies {
                if !b.is_static {
                    b.set_density(rho);
                }
            }
        }
    }
    Ok(())
}

pub fn load_scene_from_args(
    scene_path: Option<&Path>,
    preset_slug: Option<&str>,
) -> Result<Option<Scene>, String> {
    if let Some(path) = scene_path {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("Failed reading preset '{}': {e}", path.display()))?;
        let scene = decode_preset_file(&text)
            .map_err(|e| format!("Invalid preset '{}': {e}", path.display()))?;
        return Ok(Some(scene));
    }
    if let Some(slug) = preset_slug {
        let pid = PresetId::from_slug(slug).ok_or_else(|| {
            let valid: Vec<&str> = PresetId::ALL.iter().map(|p| p.slug()).collect();
            format!(
                "Unknown preset '{slug}'. Available slugs: {}",
                valid.join(", ")
            )
        })?;
        return Ok(Some(build_preset(pid)));
    }
    Ok(None)
}

pub fn format_presets_table() -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "{:<20} {:<36} {}\n",
        "SLUG", "TITLE", "SUMMARY"
    ));
    out.push_str(&"-".repeat(104));
    out.push('\n');
    for &p in PresetId::ALL {
        out.push_str(&format!(
            "{:<20} {:<36} {}\n",
            p.slug(),
            p.title(),
            p.summary()
        ));
    }
    out
}

pub fn execute_headless(params: &HeadlessParams) -> Result<(Scene, SimTelemetry), String> {
    let mut scene = load_scene_from_args(params.scene_path.as_deref(), params.preset.as_deref())?
        .unwrap_or_else(|| build_preset(PresetId::InclinedPlanePulley));

    if let Some(g) = params.gravity {
        scene.settings.gravity = g.max(0.0);
    }
    if let Some(sub) = params.substeps {
        scene.settings.substeps = sub.clamp(1, 256);
    }
    apply_density_overrides(&mut scene, &params.density, params.fluid_density)?;

    let fps = params.fps.clamp(10, 1000);
    let dt = 1.0 / (fps as f64);
    let total_steps = ((params.duration_s.max(0.0)) * (fps as f64)).round() as usize;

    let mut telemetry = SimTelemetry::default();
    compute_static_telemetry(&scene, &mut telemetry);
    if total_steps == 0 {
        telemetry.record_history(&scene);
    } else {
        for _ in 0..total_steps {
            step_scene(&mut scene, &mut telemetry, dt);
        }
    }

    if !params.quiet {
        print!("{}", format_cli_report(&scene, &telemetry));
    }

    if let Some(csv_path) = &params.csv_out {
        let csv = export_telemetry_csv(&scene, &telemetry);
        std::fs::write(csv_path, csv)
            .map_err(|e| format!("Failed writing CSV '{}': {e}", csv_path.display()))?;
        if !params.quiet {
            println!("Exported CSV telemetry -> {}", csv_path.display());
        }
    }

    if let Some(svg_path) = &params.svg_out {
        let svg = export_scene_svg(&scene, &telemetry, params.show_fbd_in_svg);
        std::fs::write(svg_path, svg)
            .map_err(|e| format!("Failed writing SVG '{}': {e}", svg_path.display()))?;
        if !params.quiet {
            println!("Exported SVG diagram   -> {}", svg_path.display());
        }
    }

    if let Some(preset_path) = &params.scene_out {
        let data = encode_scene_for_path(&scene, preset_path)?;
        std::fs::write(preset_path, data)
            .map_err(|e| format!("Failed writing preset '{}': {e}", preset_path.display()))?;
        if !params.quiet {
            println!("Saved preset           -> {}", preset_path.display());
        }
    }

    Ok((scene, telemetry))
}

pub fn run_benchmark(duration_s: f64) {
    let mut scene = build_preset(PresetId::SpringOscillators);
    // Remove damping on all springs so total mechanical energy should be conserved.
    for s in &mut scene.springs {
        s.damping = 0.0;
    }
    let mut tel = SimTelemetry::default();
    compute_static_telemetry(&scene, &mut tel);
    let e0 = tel.total_energy();

    let fps = 60_usize;
    let frames = (duration_s.max(0.5) * fps as f64).round() as usize;
    let substeps = scene.settings.substeps.max(1) as usize;

    let t0 = Instant::now();
    for _ in 0..frames {
        step_scene(&mut scene, &mut tel, 1.0 / fps as f64);
    }
    let elapsed = t0.elapsed().as_secs_f64().max(1e-9);
    let e1 = tel.total_energy();
    let rel_drift_pct = ((e1 - e0).abs() / e0.abs().max(1e-9)) * 100.0;

    println!("=== Rusted Physics v{CURRENT_VERSION} Benchmark ===");
    println!(
        "Simulated {:>5.1} s ({frames} frames × {substeps} substeps = {} XPBD substeps)",
        frames as f64 / fps as f64,
        frames * substeps
    );
    println!(
        "Wall time : {:.2} ms  ({:.0} frames/s | {:.0} substeps/s)",
        elapsed * 1000.0,
        frames as f64 / elapsed,
        (frames * substeps) as f64 / elapsed
    );
    println!(
        "Energy    : E0 = {:.4} J -> E1 = {:.4} J (drift = {:.4}%)",
        e0, e1, rel_drift_pct
    );
}

fn run_cli_updater(install: bool) -> Result<(), String> {
    println!("Checking GitHub releases for Rusted Physics (current v{CURRENT_VERSION})...");
    let rx = spawn_check();
    match rx.recv().map_err(|e| e.to_string())? {
        UpdateEvent::CheckDone(Ok(None)) => {
            println!("Up to date (v{CURRENT_VERSION}).");
            Ok(())
        }
        UpdateEvent::CheckDone(Ok(Some(rel))) => {
            println!(
                "Update available: {} ({}) -> {}",
                rel.title, rel.tag_name, rel.html_url
            );
            if !install {
                println!("Run `rusted-physics update` to download and install automatically.");
                return Ok(());
            }
            println!("Downloading {}...", rel.asset_name);
            let irx = spawn_install(rel);
            while let Ok(ev) = irx.recv() {
                match ev {
                    UpdateEvent::DownloadProgress { .. } => {}
                    UpdateEvent::InstallDone(Ok((ver, path))) => {
                        println!("Successfully updated to v{ver} at {}", path.display());
                        return Ok(());
                    }
                    UpdateEvent::InstallDone(Err(e)) => return Err(e),
                    _ => {}
                }
            }
            Ok(())
        }
        UpdateEvent::CheckDone(Err(e)) => Err(e),
        _ => Ok(()),
    }
}

pub fn run_entry() -> Result<(), String> {
    let cli = Cli::parse();

    if cli.list_presets || matches!(cli.command, Some(Commands::Presets)) {
        print!("{}", format_presets_table());
        return Ok(());
    }

    if cli.benchmark {
        run_benchmark(cli.time.unwrap_or(10.0));
        return Ok(());
    }
    if let Some(Commands::Bench { time }) = cli.command {
        run_benchmark(time);
        return Ok(());
    }

    if cli.check_update || cli.update {
        return run_cli_updater(cli.update);
    }
    if let Some(Commands::Update { check }) = cli.command {
        return run_cli_updater(!check);
    }

    if let Some(Commands::Mcp { scene, preset }) = cli.command {
        let initial = load_scene_from_args(
            scene.as_deref().or(cli.scene.as_deref()),
            preset.as_deref().or(cli.preset.as_deref()),
        )?
        .unwrap_or_else(|| build_preset(PresetId::InclinedPlanePulley));
        let mut server = crate::mcp::McpServer::new(initial);
        return server.run_stdio();
    }

    if let Some(Commands::ExportSvg {
        scene,
        preset,
        output,
        time,
        no_fbd,
        density,
        fluid_density,
    }) = cli.command
    {
        let mut combined_density = cli.density;
        combined_density.extend(density);
        let params = HeadlessParams {
            scene_path: scene,
            preset,
            duration_s: time,
            fps: 60,
            gravity: cli.gravity,
            substeps: cli.substeps,
            density: combined_density,
            fluid_density: fluid_density.or(cli.fluid_density),
            csv_out: None,
            svg_out: Some(output),
            scene_out: None,
            show_fbd_in_svg: !no_fbd,
            quiet: true,
        };
        let (_, _) = execute_headless(&params)?;
        println!(
            "Exported SVG diagram -> {}",
            params.svg_out.as_ref().unwrap().display()
        );
        return Ok(());
    }

    if let Some(Commands::Run {
        scene,
        preset,
        time,
        fps,
        gravity,
        substeps,
        density,
        fluid_density,
        csv,
        svg,
        save_scene,
        quiet,
    }) = cli.command
    {
        let mut combined_density = cli.density;
        combined_density.extend(density);
        let params = HeadlessParams {
            scene_path: scene,
            preset,
            duration_s: time,
            fps,
            gravity: gravity.or(cli.gravity),
            substeps: substeps.or(cli.substeps),
            density: combined_density,
            fluid_density: fluid_density.or(cli.fluid_density),
            csv_out: csv,
            svg_out: svg,
            scene_out: save_scene,
            show_fbd_in_svg: true,
            quiet,
        };
        execute_headless(&params)?;
        return Ok(());
    }

    let wants_headless = cli.headless
        || cli.time.is_some()
        || cli.export_csv.is_some()
        || cli.export_svg.is_some()
        || cli.save_scene.is_some();

    if wants_headless {
        let default_time = if cli.export_svg.is_some()
            && cli.export_csv.is_none()
            && !cli.headless
            && cli.time.is_none()
        {
            0.0
        } else {
            2.0
        };
        let params = HeadlessParams {
            scene_path: cli.scene,
            preset: cli.preset,
            duration_s: cli.time.unwrap_or(default_time),
            fps: cli.fps,
            gravity: cli.gravity,
            substeps: cli.substeps,
            density: cli.density,
            fluid_density: cli.fluid_density,
            csv_out: cli.export_csv,
            svg_out: cli.export_svg,
            scene_out: cli.save_scene,
            show_fbd_in_svg: true,
            quiet: false,
        };
        execute_headless(&params)?;
        return Ok(());
    }

    // Launch graphical studio.
    let mut initial_scene = load_scene_from_args(cli.scene.as_deref(), cli.preset.as_deref())?;
    if cli.gravity.is_some()
        || cli.substeps.is_some()
        || !cli.density.is_empty()
        || cli.fluid_density.is_some()
    {
        let sc = initial_scene.get_or_insert_with(|| build_preset(PresetId::InclinedPlanePulley));
        if let Some(g) = cli.gravity {
            sc.settings.gravity = g.max(0.0);
        }
        if let Some(sub) = cli.substeps {
            sc.settings.substeps = sub.clamp(1, 256);
        }
        apply_density_overrides(sc, &cli.density, cli.fluid_density)?;
    }

    let theme = match cli.theme.as_deref() {
        Some(t) => StudioTheme::from_slug(t).ok_or_else(|| {
            format!("Unknown theme '{t}'. Expected: liquid-rust, dark, light, or blueprint")
        })?,
        None => StudioTheme::LiquidRust,
    };

    let launch_opts = AppLaunchOptions {
        initial_scene,
        auto_play: cli.play,
        theme,
    };

    if !cli.classic_gui {
        return crate::tauri_app::run_tauri_gui(launch_opts);
    }

    let mut viewport = egui::ViewportBuilder::default()
        .with_app_id("rusted-physics")
        .with_title("Rusted Physics — 2D Physics Simulation Studio")
        .with_inner_size([1320.0, 820.0])
        .with_min_inner_size([880.0, 560.0]);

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
        Box::new(move |cc| Ok(Box::new(RustedPhysicsApp::new(cc, launch_opts)))),
    )
    .map_err(|e| format!("GUI error: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_parses_run_subcommand_and_executes_headless() {
        let cli = Cli::try_parse_from([
            "rusted-physics",
            "run",
            "--preset",
            "atwood",
            "--time",
            "0.5",
            "--quiet",
        ])
        .unwrap();
        assert!(matches!(cli.command, Some(Commands::Run { .. })));

        let params = HeadlessParams {
            scene_path: None,
            preset: Some("atwood".into()),
            duration_s: 0.5,
            fps: 60,
            gravity: None,
            substeps: None,
            density: Vec::new(),
            fluid_density: None,
            csv_out: None,
            svg_out: None,
            scene_out: None,
            show_fbd_in_svg: true,
            quiet: true,
        };
        let (scene, tel) = execute_headless(&params).unwrap();
        assert!((tel.sim_time - 0.5).abs() < 1e-6);
        assert_eq!(scene.name, "Atwood Machine");
    }

    #[test]
    fn cli_applies_body_and_fluid_density_overrides() {
        let params = HeadlessParams {
            scene_path: None,
            preset: Some("archimedes".into()),
            duration_s: 0.2,
            fps: 60,
            gravity: None,
            substeps: None,
            density: vec!["Wood=1.8".into()],
            fluid_density: Some(3.6),
            csv_out: None,
            svg_out: None,
            scene_out: None,
            show_fbd_in_svg: true,
            quiet: true,
        };
        let (scene, _) = execute_headless(&params).unwrap();
        let wood = scene
            .bodies
            .iter()
            .find(|b| b.label.contains("Wood"))
            .unwrap();
        assert!((wood.density() - 1.8).abs() < 1e-6);
        assert!((scene.fluids[0].density - 3.6).abs() < 1e-6);
    }

    #[test]
    fn presets_table_lists_all_presets() {
        let table = format_presets_table();
        for p in PresetId::ALL {
            assert!(table.contains(p.slug()));
        }
    }

    #[test]
    fn cli_saves_and_reloads_rphys_preset_file() {
        let path = std::env::temp_dir().join(format!("rusted_physics_test_{}.rphys", std::process::id()));
        let save_params = HeadlessParams {
            scene_path: None,
            preset: Some("atwood".into()),
            duration_s: 0.1,
            fps: 60,
            gravity: Some(10.0),
            substeps: None,
            density: Vec::new(),
            fluid_density: None,
            csv_out: None,
            svg_out: None,
            scene_out: Some(path.clone()),
            show_fbd_in_svg: true,
            quiet: true,
        };
        execute_headless(&save_params).unwrap();

        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains(crate::model::PRESET_FORMAT_ID));

        let loaded = load_scene_from_args(Some(&path), None).unwrap().unwrap();
        assert_eq!(loaded.name, "Atwood Machine");
        assert!((loaded.settings.gravity - 10.0).abs() < 1e-9);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn cli_supports_classic_gui_flag_and_liquid_rust_theme() {
        let cli = Cli::try_parse_from([
            "rusted-physics",
            "--classic-gui",
            "--theme",
            "liquid-rust",
        ])
        .unwrap();
        assert!(cli.classic_gui);
        assert_eq!(
            StudioTheme::from_slug(cli.theme.as_deref().unwrap()),
            Some(StudioTheme::LiquidRust)
        );
    }
}
