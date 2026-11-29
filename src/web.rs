use crate::app::{AppLaunchOptions, RustedPhysicsApp};
use serde::Deserialize;
use std::cell::RefCell;
use wasm_bindgen::closure::Closure;
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;

thread_local! {
    static PENDING_UPLOAD: RefCell<Option<Result<(String, String), String>>> = const { RefCell::new(None) };
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct AndroidUpdateSnapshot {
    #[serde(default)]
    pub state: String,
    #[serde(default)]
    pub current_version: String,
    #[serde(default)]
    pub latest: String,
    #[serde(default)]
    pub tag_name: String,
    #[serde(default)]
    pub title: String,
    #[serde(default)]
    pub notes: String,
    #[serde(default)]
    pub html_url: String,
    #[serde(default)]
    pub asset_name: String,
    #[serde(default)]
    pub asset_size: u64,
    #[serde(default)]
    pub downloaded: u64,
    #[serde(default)]
    pub error: String,
}

fn android_bridge() -> Option<JsValue> {
    let win = web_sys::window()?;
    let bridge = js_sys::Reflect::get(&win, &JsValue::from_str("AndroidBridge")).ok()?;
    if bridge.is_undefined() || bridge.is_null() {
        None
    } else {
        Some(bridge)
    }
}

fn call_bridge_no_args(method: &str) -> Option<JsValue> {
    let bridge = android_bridge()?;
    let func = js_sys::Reflect::get(&bridge, &JsValue::from_str(method)).ok()?;
    let f = func.dyn_ref::<js_sys::Function>()?;
    f.call0(&bridge).ok()
}

/// Returns `Some(true)` on Android phones (`smallestScreenWidthDp < 600`),
/// `Some(false)` on Android tablets (`>= 600`), or `None` outside the Android APK.
pub fn android_is_phone() -> Option<bool> {
    call_bridge_no_args("isPhone").and_then(|v| v.as_bool())
}

pub fn has_android_updater() -> bool {
    call_bridge_no_args("hasUpdater")
        .and_then(|v| v.as_bool())
        .unwrap_or(false)
}

pub fn android_check_updates() {
    let _ = call_bridge_no_args("checkForUpdates");
}

pub fn android_install_update() {
    let _ = call_bridge_no_args("installUpdate");
}

pub fn android_update_state() -> Option<AndroidUpdateSnapshot> {
    let json = call_bridge_no_args("getUpdateStateJson")?.as_string()?;
    serde_json::from_str(&json).ok()
}

pub fn take_pending_upload() -> Option<Result<(String, String), String>> {
    PENDING_UPLOAD.with(|slot| slot.borrow_mut().take())
}

/// Saves a text file via Android's native bridge when inside the APK, or via Blob download in a browser.
pub fn save_text_file(filename: &str, mime: &str, content: &str) -> Result<String, String> {
    let win = web_sys::window().ok_or_else(|| "No browser window".to_string())?;

    if let Some(bridge) = android_bridge() {
        if let Ok(func) = js_sys::Reflect::get(&bridge, &JsValue::from_str("saveFile")) {
            if let Some(f) = func.dyn_ref::<js_sys::Function>() {
                f.call3(
                    &bridge,
                    &JsValue::from_str(filename),
                    &JsValue::from_str(mime),
                    &JsValue::from_str(content),
                )
                .map_err(|e| format!("Android save failed: {e:?}"))?;
                return Ok(format!("Saving {filename}..."));
            }
        }
    }

    let doc = win
        .document()
        .ok_or_else(|| "No document available".to_string())?;
    let parts = js_sys::Array::of1(&JsValue::from_str(content));
    let opts = web_sys::BlobPropertyBag::new();
    opts.set_type(mime);
    let blob = web_sys::Blob::new_with_str_sequence_and_options(&parts, &opts)
        .map_err(|e| format!("Blob error: {e:?}"))?;
    let url = web_sys::Url::create_object_url_with_blob(&blob)
        .map_err(|e| format!("URL error: {e:?}"))?;

    let el = doc
        .create_element("a")
        .map_err(|e| format!("Anchor error: {e:?}"))?;
    let a: web_sys::HtmlAnchorElement = el
        .dyn_into()
        .map_err(|_| "Failed to create anchor element".to_string())?;
    a.set_href(&url);
    a.set_download(filename);
    a.click();
    let _ = web_sys::Url::revoke_object_url(&url);
    Ok(format!("Downloaded {filename}"))
}

/// Opens a file picker for loading a saved `.rphys` preset or legacy `.json` scene.
pub fn trigger_preset_upload() -> Result<(), String> {
    let win = web_sys::window().ok_or_else(|| "No browser window".to_string())?;
    let doc = win
        .document()
        .ok_or_else(|| "No document available".to_string())?;
    let el = doc
        .create_element("input")
        .map_err(|e| format!("Input create error: {e:?}"))?;
    let input: web_sys::HtmlInputElement = el
        .dyn_into()
        .map_err(|_| "Failed to create file input".to_string())?;
    input.set_type("file");
    input.set_accept(".rphys,.json,application/json");

    let input_clone = input.clone();
    let on_change = Closure::once(move |_ev: web_sys::Event| {
        let Some(files) = input_clone.files() else {
            return;
        };
        let Some(file) = files.get(0) else {
            return;
        };
        let name = file.name();
        let Ok(reader) = web_sys::FileReader::new() else {
            PENDING_UPLOAD.with(|slot| {
                *slot.borrow_mut() = Some(Err("Failed to create FileReader".to_string()));
            });
            return;
        };
        let reader_clone = reader.clone();
        let on_load = Closure::once(move |_ev: web_sys::Event| {
            let res = reader_clone
                .result()
                .ok()
                .and_then(|v| v.as_string())
                .map(|text| (name, text))
                .ok_or_else(|| "Failed to decode file text".to_string());
            PENDING_UPLOAD.with(|slot| {
                *slot.borrow_mut() = Some(res);
            });
        });
        reader.set_onload(Some(on_load.as_ref().unchecked_ref()));
        on_load.forget();
        let _ = reader.read_as_text(&file);
    });
    input.set_onchange(Some(on_change.as_ref().unchecked_ref()));
    on_change.forget();
    input.click();
    Ok(())
}

#[wasm_bindgen]
pub fn start_studio(canvas_id: String) -> Result<(), JsValue> {
    let win = web_sys::window().ok_or_else(|| JsValue::from_str("Missing window"))?;
    let doc = win
        .document()
        .ok_or_else(|| JsValue::from_str("Missing document"))?;
    let canvas = doc
        .get_element_by_id(&canvas_id)
        .ok_or_else(|| JsValue::from_str("Missing canvas element"))?
        .dyn_into::<web_sys::HtmlCanvasElement>()
        .map_err(|_| JsValue::from_str("Element is not a canvas"))?;

    let web_options = eframe::WebOptions::default();
    wasm_bindgen_futures::spawn_local(async move {
        let res = eframe::WebRunner::new()
            .start(
                canvas,
                web_options,
                Box::new(|cc| Ok(Box::new(RustedPhysicsApp::new(cc, AppLaunchOptions::default())))),
            )
            .await;
        if let Err(err) = res {
            if let Some(el) = web_sys::window()
                .and_then(|w| w.document())
                .and_then(|d| d.get_element_by_id("loading_status"))
            {
                el.set_text_content(Some(&format!("Failed to start WebGL studio: {err:?}")));
            }
        } else if let Some(el) = web_sys::window()
            .and_then(|w| w.document())
            .and_then(|d| d.get_element_by_id("loading_overlay"))
        {
            let _ = el.set_attribute("style", "display:none");
        }
    });
    Ok(())
}
