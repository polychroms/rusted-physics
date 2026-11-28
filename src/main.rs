#![cfg_attr(all(not(debug_assertions), not(test)), windows_subsystem = "windows")]

fn main() {
    if let Err(err) = rusted_physics::cli::run_entry() {
        eprintln!("error: {err}");
        std::process::exit(1);
    }
}
