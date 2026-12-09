fn main() {
    if std::env::var("CARGO_CFG_TARGET_ARCH").as_deref() != Ok("wasm32") {
        println!("cargo:rerun-if-changed=ui");
        println!("cargo:rerun-if-changed=capabilities");
        println!("cargo:rerun-if-changed=assets/tauri-icons");
        tauri_build::build();
    }
}
