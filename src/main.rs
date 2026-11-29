#![cfg_attr(all(not(debug_assertions), not(test)), windows_subsystem = "windows")]

#[cfg(not(target_arch = "wasm32"))]
fn main() {
    if let Err(err) = rusted_physics::cli::run_entry() {
        eprintln!("error: {err}");
        std::process::exit(1);
    }
}

#[cfg(target_arch = "wasm32")]
fn main() {}
