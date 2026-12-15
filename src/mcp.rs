use crate::export::{export_scene_svg, export_telemetry_csv};
use crate::math::Vec2;
use crate::model::{
    decode_preset_file, default_cogwheel_tooth_depth, encode_preset_file, encode_scene_for_path,
    l_shape_polygon_vertices, normalize_polygon_ccw_and_centroid, preset_filename,
    regular_polygon_vertices, star_polygon_vertices, Anchor, AppliedForce, Body, Cable, FluidZone,
    MaterialPreset, PinJoint, PulleyWaypoint, Rod, Scene, Shape, SimTelemetry, Spring,
    PRESET_FILE_EXT,
};
use crate::physics::{compute_cable_geometry, compute_static_telemetry, step_scene};
use crate::presets::{build_preset, PresetId};
use serde_json::{json, Value};
use std::io::{self, BufRead, Write};
use std::path::Path;

const SERVER_NAME: &str = "rusted-physics";
const SERVER_VERSION: &str = env!("CARGO_PKG_VERSION");
const DEFAULT_PROTOCOL_VERSION: &str = "2025-03-26";

pub struct McpServer {
    scene: Scene,
    initial_snapshot: Scene,
    telemetry: SimTelemetry,
}

impl Default for McpServer {
    fn default() -> Self {
        Self::new(build_preset(PresetId::InclinedPlanePulley))
    }
}

impl McpServer {
    pub fn new(scene: Scene) -> Self {
        let initial_snapshot = scene.clone();
        let mut telemetry = SimTelemetry::default();
        compute_static_telemetry(&scene, &mut telemetry);
        Self {
            scene,
            initial_snapshot,
            telemetry,
        }
    }

    /// Runs the JSON-RPC 2.0 MCP server over stdin/stdout (one JSON object per line).
    pub fn run_stdio(&mut self) -> Result<(), String> {
        let stdin = io::stdin();
        let stdout = io::stdout();
        let mut out = io::BufWriter::new(stdout.lock());

        for line_res in stdin.lock().lines() {
            let line = line_res.map_err(|e| format!("stdin read error: {e}"))?;
            let trimmed = line.trim();
            if trimmed.is_empty() {
                continue;
            }
            if let Some(reply) = self.handle_line(trimmed) {
                serde_json::to_writer(&mut out, &reply)
                    .map_err(|e| format!("stdout serialize error: {e}"))?;
                out.write_all(b"\n")
                    .and_then(|()| out.flush())
                    .map_err(|e| format!("stdout write error: {e}"))?;
            }
        }
        Ok(())
    }

    pub fn handle_line(&mut self, line: &str) -> Option<Value> {
        let req: Value = match serde_json::from_str(line) {
            Ok(v) => v,
            Err(err) => {
                return Some(json_rpc_error(
                    Value::Null,
                    -32700,
                    format!("Parse error: {err}"),
                ));
            }
        };

        let method = match req.get("method").and_then(Value::as_str) {
            Some(m) => m,
            None => {
                // Ignore client responses or malformed notifications without id.
                if let Some(id) = req.get("id") {
                    return Some(json_rpc_error(
                        id.clone(),
                        -32600,
                        "Invalid Request: missing method".to_string(),
                    ));
                }
                return None;
            }
        };

        let id = req.get("id").cloned();
        let params = req.get("params").cloned().unwrap_or_else(|| json!({}));

        // JSON-RPC notifications (no `id`) must not emit a response.
        let id = match id {
            Some(id) if !id.is_null() => id,
            _ => return None,
        };

        let result = match method {
            "initialize" => Ok(self.handle_initialize(&params)),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({ "tools": tool_definitions() })),
            "tools/call" => Ok(self.handle_tool_call(&params)),
            "resources/list" => Ok(json!({ "resources": resource_definitions() })),
            "resources/read" => self.handle_resource_read(&params),
            _ => Err((-32601, format!("Method not found: {method}"))),
        };

        Some(match result {
            Ok(val) => json!({
                "jsonrpc": "2.0",
                "id": id,
                "result": val
            }),
            Err((code, msg)) => json_rpc_error(id, code, msg),
        })
    }

    fn handle_initialize(&self, params: &Value) -> Value {
        let req_ver = params
            .get("protocolVersion")
            .and_then(Value::as_str)
            .unwrap_or(DEFAULT_PROTOCOL_VERSION);
        let protocol = match req_ver {
            "2024-11-05" | "2025-03-26" => req_ver,
            _ => DEFAULT_PROTOCOL_VERSION,
        };
        json!({
            "protocolVersion": protocol,
            "capabilities": {
                "tools": {},
                "resources": {}
            },
            "serverInfo": {
                "name": SERVER_NAME,
                "version": SERVER_VERSION
            },
            "instructions": "Rusted Physics 2D school mechanics studio (XPBD). Coordinates: +x right, +y up, meters, kg, seconds, N, J. 2D water area density is 2.5 kg/m^2 (wood ~1.25 floats, steel ~7.8 sinks). Use load_preset or new_scene, build/edit with add_body/add_constraint/add_force/add_fluid, run step_simulation, inspect forces via inspect_scene, and export SVG or CSV via export_diagram."
        })
    }

    fn handle_tool_call(&mut self, params: &Value) -> Value {
        let Some(name) = params.get("name").and_then(Value::as_str) else {
            return tool_error("Missing tool `name`".to_string());
        };
        let args = params
            .get("arguments")
            .cloned()
            .unwrap_or_else(|| json!({}));

        match self.dispatch_tool(name, &args) {
            Ok(payload) => tool_ok(payload),
            Err(err) => tool_error(err),
        }
    }

    fn handle_resource_read(&self, params: &Value) -> Result<Value, (i32, String)> {
        let uri = params
            .get("uri")
            .and_then(Value::as_str)
            .ok_or_else(|| (-32602, "Missing resource `uri`".to_string()))?;

        match uri {
            "rusted-physics://scene/current" => {
                let text = serde_json::to_string_pretty(&self.scene)
                    .map_err(|e| (-32603, format!("Serialize error: {e}")))?;
                Ok(json!({
                    "contents": [{
                        "uri": uri,
                        "mimeType": "application/json",
                        "text": text
                    }]
                }))
            }
            "rusted-physics://preset/current.rphys" => {
                let text = encode_preset_file(&self.scene).map_err(|e| (-32603, e))?;
                Ok(json!({
                    "contents": [{
                        "uri": uri,
                        "mimeType": "application/x-rusted-physics",
                        "text": text
                    }]
                }))
            }
            "rusted-physics://telemetry/current" => {
                let text = serde_json::to_string_pretty(&self.telemetry_json())
                    .map_err(|e| (-32603, format!("Serialize error: {e}")))?;
                Ok(json!({
                    "contents": [{
                        "uri": uri,
                        "mimeType": "application/json",
                        "text": text
                    }]
                }))
            }
            "rusted-physics://presets" => {
                let text = serde_json::to_string_pretty(&presets_json())
                    .map_err(|e| (-32603, format!("Serialize error: {e}")))?;
                Ok(json!({
                    "contents": [{
                        "uri": uri,
                        "mimeType": "application/json",
                        "text": text
                    }]
                }))
            }
            "rusted-physics://diagram/current.svg" => {
                let svg = export_scene_svg(&self.scene, &self.telemetry, true);
                Ok(json!({
                    "contents": [{
                        "uri": uri,
                        "mimeType": "image/svg+xml",
                        "text": svg
                    }]
                }))
            }
            _ => Err((-32002, format!("Unknown resource URI: {uri}"))),
        }
    }

    fn load_scene(&mut self, scene: Scene) {
        self.scene = scene;
        self.initial_snapshot = self.scene.clone();
        self.telemetry = SimTelemetry::default();
        compute_static_telemetry(&self.scene, &mut self.telemetry);
    }

    fn recompute_after_edit(&mut self) {
        if self.telemetry.sim_time == 0.0 {
            self.initial_snapshot = self.scene.clone();
        }
        compute_static_telemetry(&self.scene, &mut self.telemetry);
    }

    fn dispatch_tool(&mut self, name: &str, args: &Value) -> Result<Value, String> {
        match name {
            "list_presets" => Ok(json!({ "presets": presets_json() })),
            "load_preset" => {
                let slug = req_str(args, "slug")?;
                let preset = PresetId::from_slug(slug)
                    .ok_or_else(|| format!("Unknown preset '{slug}'. Call list_presets for valid slugs."))?;
                self.load_scene(build_preset(preset));
                Ok(json!({
                    "loaded_preset": preset.slug(),
                    "title": preset.title(),
                    "scene": self.scene_summary_json()
                }))
            }
            "new_scene" => {
                let with_ground = args.get("ground").and_then(Value::as_bool).unwrap_or(true);
                let mut scene = if with_ground {
                    build_preset(PresetId::BlankCanvas)
                } else {
                    Scene::default()
                };
                if let Some(n) = args.get("name").and_then(Value::as_str) {
                    if !n.trim().is_empty() {
                        scene.name = n.trim().to_string();
                    }
                }
                if let Some(g) = opt_f64(args, "gravity")? {
                    scene.settings.gravity = g.clamp(0.0, 50.0);
                }
                if let Some(d) = opt_f64(args, "air_drag")? {
                    scene.settings.air_drag = d.clamp(0.0, 20.0);
                }
                if let Some(rho) = opt_f64(args, "default_density")? {
                    scene.settings.default_density = rho.clamp(0.01, 2000.0);
                }
                self.load_scene(scene);
                Ok(json!({ "scene": self.scene_summary_json() }))
            }
            "inspect_scene" => Ok(self.scene_summary_json()),
            "set_world_settings" => {
                if let Some(n) = args.get("name").and_then(Value::as_str) {
                    self.scene.name = n.to_string();
                }
                if let Some(g) = opt_f64(args, "gravity")? {
                    self.scene.settings.gravity = g.clamp(0.0, 50.0);
                }
                if let Some(d) = opt_f64(args, "air_drag")? {
                    self.scene.settings.air_drag = d.clamp(0.0, 20.0);
                }
                if let Some(s) = args.get("substeps").and_then(Value::as_u64) {
                    self.scene.settings.substeps = (s as u32).clamp(1, 128);
                }
                if let Some(it) = args.get("solver_iters").and_then(Value::as_u64) {
                    self.scene.settings.solver_iters = (it as u32).clamp(1, 32);
                }
                if let Some(rho) = opt_f64(args, "default_density")? {
                    self.scene.settings.default_density = rho.clamp(0.01, 2000.0);
                }
                self.recompute_after_edit();
                Ok(json!({ "settings": self.scene.settings }))
            }
            "add_body" => self.tool_add_body(args),
            "update_body" => self.tool_update_body(args),
            "remove_object" => self.tool_remove_object(args),
            "add_constraint" => self.tool_add_constraint(args),
            "add_force" => self.tool_add_force(args),
            "add_fluid" => self.tool_add_fluid(args),
            "step_simulation" => self.tool_step_simulation(args),
            "reset_simulation" => {
                if args
                    .get("save_snapshot")
                    .and_then(Value::as_bool)
                    .unwrap_or(false)
                {
                    self.initial_snapshot = self.scene.clone();
                    self.telemetry = SimTelemetry::default();
                    compute_static_telemetry(&self.scene, &mut self.telemetry);
                } else {
                    self.scene = self.initial_snapshot.clone();
                    self.telemetry = SimTelemetry::default();
                    compute_static_telemetry(&self.scene, &mut self.telemetry);
                }
                Ok(json!({
                    "sim_time": self.telemetry.sim_time,
                    "scene": self.scene_summary_json()
                }))
            }
            "export_diagram" => self.tool_export_diagram(args),
            "scene_file" => self.tool_scene_file(args),
            _ => Err(format!("Unknown tool '{name}'")),
        }
    }

    fn tool_add_body(&mut self, args: &Value) -> Result<Value, String> {
        let kind = req_str(args, "kind")?.to_ascii_lowercase();
        if kind == "seesaw" {
            let pivot_x = opt_f64(args, "x")?.unwrap_or(0.0);
            let base_y = opt_f64(args, "y")?.unwrap_or(0.0);
            let length = opt_f64(args, "length")?
                .or(opt_f64(args, "width")?)
                .unwrap_or(5.0);
            let fulcrum_height = opt_f64(args, "fulcrum_height")?
                .or(opt_f64(args, "height")?)
                .unwrap_or(1.1);
            let pivot_ratio = opt_f64(args, "pivot_ratio")?.unwrap_or(0.0);
            let (fulcrum_id, plank_id, pin_id) =
                self.scene
                    .add_seesaw(pivot_x, base_y, length, fulcrum_height, pivot_ratio);
            if let Some(label) = args
                .get("label")
                .and_then(Value::as_str)
                .filter(|s| !s.trim().is_empty())
            {
                if let Some(plank) = self.scene.body_mut(plank_id) {
                    plank.label = label.trim().to_string();
                }
            }
            if let Some(m) = opt_f64(args, "mass")? {
                if m <= 0.0 {
                    return Err("`mass` must be > 0".to_string());
                }
                if let Some(plank) = self.scene.body_mut(plank_id) {
                    plank.mass = m.clamp(0.01, 10000.0);
                }
            }
            self.recompute_after_edit();
            let plank_summary = body_json(
                self.scene.body(plank_id).expect("plank exists"),
                None,
            );
            let fulcrum_summary = body_json(
                self.scene.body(fulcrum_id).expect("fulcrum exists"),
                None,
            );
            return Ok(json!({
                "body": plank_summary,
                "fulcrum": fulcrum_summary,
                "pin_id": pin_id
            }));
        }
        let x = opt_f64(args, "x")?.unwrap_or(0.0);
        let y = opt_f64(args, "y")?.unwrap_or(2.0);
        let mut pos = Vec2::new(x, y);

        let (shape, default_static, default_prefix) = match kind.as_str() {
            "box" | "block" => {
                let w = opt_f64(args, "width")?.unwrap_or(1.0).clamp(0.05, 100.0);
                let h = opt_f64(args, "height")?.unwrap_or(1.0).clamp(0.05, 100.0);
                (Shape::Box { width: w, height: h }, false, "m")
            }
            "wall" | "platform" | "ground" => {
                let w = opt_f64(args, "width")?.unwrap_or(4.0).clamp(0.05, 100.0);
                let h = opt_f64(args, "height")?.unwrap_or(0.5).clamp(0.05, 100.0);
                (Shape::Box { width: w, height: h }, true, "Wall")
            }
            "circle" | "ball" => {
                let r = opt_f64(args, "radius")?.unwrap_or(0.45).clamp(0.05, 50.0);
                (Shape::Circle { radius: r }, false, "Ball")
            }
            "ramp" | "incline" => {
                let base = opt_f64(args, "base")?.unwrap_or(6.0).clamp(0.2, 80.0);
                let height = opt_f64(args, "height")?.unwrap_or(3.5).clamp(0.2, 80.0);
                let flip = args.get("flip").and_then(Value::as_bool).unwrap_or(false);
                (Shape::Ramp { base, height, flip }, true, "Ramp")
            }
            "wheel" | "tire" => {
                let r = opt_f64(args, "radius")?.unwrap_or(0.45).clamp(0.1, 10.0);
                let grip = opt_f64(args, "grip")?.unwrap_or(1.0).clamp(0.0, 2.5);
                (Shape::Wheel { radius: r, grip }, false, "W")
            }
            "pulley" => {
                let r = opt_f64(args, "radius")?.unwrap_or(0.45).clamp(0.1, 10.0);
                (Shape::Pulley { radius: r }, true, "P")
            }
            "cogwheel" | "gear" => {
                let r = opt_f64(args, "radius")?.unwrap_or(1.0).clamp(0.15, 10.0);
                let teeth = args
                    .get("teeth")
                    .and_then(Value::as_u64)
                    .unwrap_or(12)
                    .clamp(
                        crate::model::MIN_COGWHEEL_TEETH as u64,
                        crate::model::MAX_COGWHEEL_TEETH as u64,
                    ) as u32;
                let depth = opt_f64(args, "tooth_depth")?
                    .unwrap_or_else(|| default_cogwheel_tooth_depth(r, teeth))
                    .clamp(0.04 * r, 0.65 * r);
                (
                    Shape::Cogwheel {
                        radius: r,
                        teeth,
                        tooth_depth: depth,
                    },
                    false,
                    "G",
                )
            }
            "polygon" => {
                let raw: Vec<Vec2> = if let Some(arr) = args.get("vertices").and_then(Value::as_array) {
                    let mut pts = Vec::with_capacity(arr.len());
                    for pt in arr {
                        let p = parse_vec2(pt)?;
                        pts.push(p);
                    }
                    pts
                } else if let Some(preset) = args.get("polygon_preset").and_then(Value::as_str) {
                    let r = opt_f64(args, "radius")?.unwrap_or(0.8).clamp(0.1, 20.0);
                    match preset.to_ascii_lowercase().as_str() {
                        "regular" => {
                            let n = args.get("sides").and_then(Value::as_u64).unwrap_or(5) as usize;
                            regular_polygon_vertices(n.clamp(3, 24), r, 0.0)
                        }
                        "star" => {
                            let n = args.get("sides").and_then(Value::as_u64).unwrap_or(5) as usize;
                            star_polygon_vertices(n.clamp(3, 12), r, r * 0.44, 0.0)
                        }
                        "l_bar" | "l" => l_shape_polygon_vertices(r * 1.8, r * 1.6, r * 0.52),
                        other => return Err(format!("Unknown polygon_preset '{other}'")),
                    }
                } else {
                    return Err("Polygon requires `vertices: [[x, y], ...]` or `polygon_preset`".to_string());
                };

                let (local_verts, centroid, _area) = normalize_polygon_ccw_and_centroid(&raw)
                    .ok_or_else(|| "Polygon must have >= 3 non-collinear vertices with non-zero area".to_string())?;
                if args.get("vertices").is_some()
                    && args.get("x").is_none()
                    && args.get("y").is_none()
                {
                    pos = centroid;
                }
                (Shape::Polygon { vertices: local_verts }, false, "Poly")
            }
            _ => {
                return Err(format!(
                    "Unknown body kind '{kind}'. Expected box, wall, circle, ramp, pulley, cogwheel, wheel, or polygon."
                ));
            }
        };

        let id = self.scene.alloc_id();
        let label = args
            .get("label")
            .and_then(Value::as_str)
            .filter(|s| !s.trim().is_empty())
            .map(|s| s.trim().to_string())
            .unwrap_or_else(|| format!("{default_prefix}{}", self.scene.bodies.len() + 1));

        let mut body = Body::new(id, label, shape, pos);
        body.is_static = args
            .get("is_static")
            .and_then(Value::as_bool)
            .unwrap_or(default_static);

        if let Some(mat_name) = args.get("material").and_then(Value::as_str) {
            let mat = parse_material(mat_name)?;
            body.apply_material(mat);
            if !body.is_static {
                body.set_density(mat.density());
            }
        } else if !body.is_static {
            body.set_density(self.scene.settings.default_density);
        }

        if let Some(rho) = opt_f64(args, "density")? {
            if rho <= 0.0 {
                return Err("`density` must be > 0".to_string());
            }
            body.set_density(rho);
        }
        if let Some(m) = opt_f64(args, "mass")? {
            if m <= 0.0 {
                return Err("`mass` must be > 0".to_string());
            }
            body.mass = m.clamp(0.01, 10000.0);
        }
        if let Some(deg) = opt_f64(args, "angle_deg")? {
            body.angle = deg.to_radians();
        }
        if let Some(vx) = opt_f64(args, "vx")? {
            body.vel.x = vx;
        }
        if let Some(vy) = opt_f64(args, "vy")? {
            body.vel.y = vy;
        }
        if let Some(w) = opt_f64(args, "omega")? {
            body.omega = w;
        }
        if let Some(lr) = args.get("lock_rotation").and_then(Value::as_bool) {
            body.lock_rotation = lr;
        }
        if let Some(ld) = args.get("lock_density").and_then(Value::as_bool) {
            body.lock_density = ld;
        }
        if let Some(mu_s) = opt_f64(args, "mu_s")? {
            body.mu_s = mu_s.clamp(0.0, 2.5);
        }
        if let Some(mu_k) = opt_f64(args, "mu_k")? {
            body.mu_k = mu_k.clamp(0.0, body.mu_s.max(mu_k).min(2.5));
        }
        if let Some(e) = opt_f64(args, "restitution")? {
            body.restitution = e.clamp(0.0, 1.0);
        }

        let summary = body_json(&body, None);
        self.scene.bodies.push(body);
        self.recompute_after_edit();
        Ok(json!({ "body": summary }))
    }

    fn tool_update_body(&mut self, args: &Value) -> Result<Value, String> {
        let id = self.resolve_body_id(args, "id", "label")?;
        let body = self
            .scene
            .body_mut(id)
            .ok_or_else(|| format!("Body {id} not found"))?;

        if let Some(new_label) = args.get("new_label").and_then(Value::as_str) {
            body.label = new_label.to_string();
        }
        if let Some(mat_name) = args.get("material").and_then(Value::as_str) {
            let mat = parse_material(mat_name)?;
            body.apply_material(mat);
            if !body.is_static {
                body.set_density(mat.density());
            }
        }
        if let Some(x) = opt_f64(args, "x")? {
            body.pos.x = x;
        }
        if let Some(y) = opt_f64(args, "y")? {
            body.pos.y = y;
        }
        if let Some(vx) = opt_f64(args, "vx")? {
            body.vel.x = vx;
        }
        if let Some(vy) = opt_f64(args, "vy")? {
            body.vel.y = vy;
        }
        if let Some(deg) = opt_f64(args, "angle_deg")? {
            body.angle = deg.to_radians();
        }
        if let Some(w) = opt_f64(args, "omega")? {
            body.omega = w;
        }
        if let Some(rho) = opt_f64(args, "density")? {
            if rho <= 0.0 {
                return Err("`density` must be > 0".to_string());
            }
            body.set_density(rho);
        }
        if let Some(m) = opt_f64(args, "mass")? {
            if m <= 0.0 {
                return Err("`mass` must be > 0".to_string());
            }
            body.mass = m.clamp(0.01, 10000.0);
        }
        if let Some(st) = args.get("is_static").and_then(Value::as_bool) {
            body.is_static = st;
        }
        if let Some(lr) = args.get("lock_rotation").and_then(Value::as_bool) {
            body.lock_rotation = lr;
        }
        if let Some(ld) = args.get("lock_density").and_then(Value::as_bool) {
            body.lock_density = ld;
        }
        if let Some(grip) = opt_f64(args, "grip")? {
            body.set_wheel_grip(grip);
        }
        if let Some(mu_s) = opt_f64(args, "mu_s")? {
            body.mu_s = mu_s.clamp(0.0, 2.5);
        }
        if let Some(mu_k) = opt_f64(args, "mu_k")? {
            body.mu_k = mu_k.clamp(0.0, 2.5);
        }
        if let Some(e) = opt_f64(args, "restitution")? {
            body.restitution = e.clamp(0.0, 1.0);
        }

        self.recompute_after_edit();
        let b = self.scene.body(id).unwrap();
        Ok(json!({ "body": body_json(b, self.telemetry.bodies.get(&id)) }))
    }

    fn tool_remove_object(&mut self, args: &Value) -> Result<Value, String> {
        let kind = req_str(args, "kind")?.to_ascii_lowercase();
        let removed_id = match kind.as_str() {
            "body" => {
                let id = self.resolve_body_id(args, "id", "label")?;
                self.scene.remove_body(id);
                id
            }
            "spring" => {
                let id = req_u64(args, "id")?;
                let before = self.scene.springs.len();
                self.scene.springs.retain(|s| s.id != id);
                if self.scene.springs.len() == before {
                    return Err(format!("Spring {id} not found"));
                }
                id
            }
            "cable" => {
                let id = req_u64(args, "id")?;
                let before = self.scene.cables.len();
                self.scene.cables.retain(|c| c.id != id);
                if self.scene.cables.len() == before {
                    return Err(format!("Cable {id} not found"));
                }
                id
            }
            "rod" => {
                let id = req_u64(args, "id")?;
                let before = self.scene.rods.len();
                self.scene.rods.retain(|r| r.id != id);
                if self.scene.rods.len() == before {
                    return Err(format!("Rod {id} not found"));
                }
                id
            }
            "pin" => {
                let id = req_u64(args, "id")?;
                let before = self.scene.pins.len();
                self.scene.pins.retain(|p| p.id != id);
                if self.scene.pins.len() == before {
                    return Err(format!("Pin {id} not found"));
                }
                id
            }
            "force" => {
                let id = req_u64(args, "id")?;
                let before = self.scene.forces.len();
                self.scene.forces.retain(|f| f.id != id);
                if self.scene.forces.len() == before {
                    return Err(format!("Force {id} not found"));
                }
                id
            }
            "fluid" => {
                let id = req_u64(args, "id")?;
                let before = self.scene.fluids.len();
                self.scene.fluids.retain(|f| f.id != id);
                if self.scene.fluids.len() == before {
                    return Err(format!("Fluid {id} not found"));
                }
                id
            }
            _ => {
                return Err(format!(
                    "Unknown kind '{kind}'. Expected body, spring, cable, rod, pin, force, or fluid."
                ));
            }
        };
        self.recompute_after_edit();
        Ok(json!({ "removed": { "kind": kind, "id": removed_id } }))
    }

    fn tool_add_constraint(&mut self, args: &Value) -> Result<Value, String> {
        let kind = req_str(args, "kind")?.to_ascii_lowercase();
        let a = self.parse_anchor(args.get("a").ok_or("Missing anchor `a`")?)?;
        let b = self.parse_anchor(args.get("b").ok_or("Missing anchor `b`")?)?;
        let wa = self
            .scene
            .anchor_world(a)
            .ok_or("Anchor `a` references unknown body_id")?;
        let wb = self
            .scene
            .anchor_world(b)
            .ok_or("Anchor `b` references unknown body_id")?;
        let dist = wa.distance(wb).max(0.05);

        let id = self.scene.alloc_id();
        let out = match kind.as_str() {
            "spring" => {
                let label = args
                    .get("label")
                    .and_then(Value::as_str)
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("S{}", self.scene.springs.len() + 1));
                let spring = Spring {
                    id,
                    label,
                    a,
                    b,
                    k: opt_f64(args, "k")?.unwrap_or(50.0).clamp(0.1, 10000.0),
                    rest_length: opt_f64(args, "rest_length")?.unwrap_or(dist).max(0.05),
                    damping: opt_f64(args, "damping")?.unwrap_or(0.0).clamp(0.0, 500.0),
                    tension_only: args
                        .get("tension_only")
                        .and_then(Value::as_bool)
                        .unwrap_or(false),
                    color: [16, 185, 129],
                };
                let val = serde_json::to_value(&spring).unwrap();
                self.scene.springs.push(spring);
                json!({ "spring": val })
            }
            "cable" => {
                let label = args
                    .get("label")
                    .and_then(Value::as_str)
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("T{}", self.scene.cables.len() + 1));
                let mut pulleys = Vec::new();
                if let Some(arr) = args.get("pulleys").and_then(Value::as_array) {
                    for p in arr {
                        let pid = req_u64(p, "body_id")?;
                        if self.scene.body(pid).is_none() {
                            return Err(format!("Pulley body_id {pid} not found"));
                        }
                        let side = opt_f64(p, "side")?.unwrap_or(-1.0);
                        pulleys.push(PulleyWaypoint {
                            body_id: pid,
                            side: if side >= 0.0 { 1.0 } else { -1.0 },
                            wrapped: true,
                        });
                    }
                }
                let mut cable = Cable {
                    id,
                    label,
                    a,
                    b,
                    pulleys,
                    length: opt_f64(args, "length")?.unwrap_or(0.0),
                    color: [148, 163, 184],
                };
                if cable.length <= 0.0 {
                    cable.length = compute_cable_geometry(&self.scene, &cable)
                        .map(|g| g.length)
                        .unwrap_or(dist);
                }
                let val = serde_json::to_value(&cable).unwrap();
                self.scene.cables.push(cable);
                json!({ "cable": val })
            }
            "rod" => {
                let label = args
                    .get("label")
                    .and_then(Value::as_str)
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("R{}", self.scene.rods.len() + 1));
                let rod = Rod {
                    id,
                    label,
                    a,
                    b,
                    length: opt_f64(args, "length")?.unwrap_or(dist).max(0.05),
                    color: [100, 116, 139],
                };
                let val = serde_json::to_value(&rod).unwrap();
                self.scene.rods.push(rod);
                json!({ "rod": val })
            }
            "pin" | "hinge" | "motor" => {
                let label = args
                    .get("label")
                    .and_then(Value::as_str)
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("H{}", self.scene.pins.len() + 1));
                let mut pin = PinJoint::new(id, label, a, b);
                pin.motor_enabled = args
                    .get("motor_enabled")
                    .and_then(Value::as_bool)
                    .unwrap_or(kind == "motor");
                if let Some(spd) = opt_f64(args, "motor_speed")? {
                    pin.motor_speed = spd.clamp(-50.0, 50.0);
                }
                if let Some(tq) = opt_f64(args, "max_motor_torque")? {
                    pin.max_motor_torque = tq.clamp(0.0, 5000.0);
                }
                let val = serde_json::to_value(&pin).unwrap();
                self.scene.pins.push(pin);
                json!({ "pin": val })
            }
            _ => {
                return Err(format!(
                    "Unknown constraint kind '{kind}'. Expected spring, cable, rod, or pin."
                ));
            }
        };

        self.recompute_after_edit();
        Ok(out)
    }

    fn tool_add_force(&mut self, args: &Value) -> Result<Value, String> {
        let body_id = self.resolve_body_id(args, "body_id", "body_label")?;
        let magnitude = opt_f64(args, "magnitude")?.ok_or("Missing `magnitude` (Newtons)")?;
        let angle_deg = opt_f64(args, "angle_deg")?.unwrap_or(0.0);
        let id = self.scene.alloc_id();
        let label = args
            .get("label")
            .and_then(Value::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| format!("F{}", self.scene.forces.len() + 1));

        let force = AppliedForce {
            id,
            label,
            body_id,
            local_point: Vec2::new(
                opt_f64(args, "local_x")?.unwrap_or(0.0),
                opt_f64(args, "local_y")?.unwrap_or(0.0),
            ),
            magnitude,
            angle_deg,
            local_frame: args
                .get("local_frame")
                .and_then(Value::as_bool)
                .unwrap_or(false),
            enabled: args.get("enabled").and_then(Value::as_bool).unwrap_or(true),
            frequency_hz: opt_f64(args, "frequency_hz")?.unwrap_or(0.0).max(0.0),
            phase_deg: opt_f64(args, "phase_deg")?.unwrap_or(0.0),
            color: [236, 72, 153],
        };
        let val = serde_json::to_value(&force).unwrap();
        self.scene.forces.push(force);
        self.recompute_after_edit();
        Ok(json!({ "force": val }))
    }

    fn tool_add_fluid(&mut self, args: &Value) -> Result<Value, String> {
        let x = opt_f64(args, "x")?.unwrap_or(0.0);
        let y = opt_f64(args, "y")?.unwrap_or(2.0);
        let width = opt_f64(args, "width")?.unwrap_or(6.0).clamp(0.2, 100.0);
        let height = opt_f64(args, "height")?.unwrap_or(4.0).clamp(0.2, 100.0);
        let id = self.scene.alloc_id();
        let label = args
            .get("label")
            .and_then(Value::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| format!("Water {}", self.scene.fluids.len() + 1));
        let mut fluid = FluidZone::new(id, label, Vec2::new(x, y), width, height);
        if let Some(rho) = opt_f64(args, "density")? {
            fluid.density = rho.clamp(0.05, 500.0);
        }
        if let Some(drag) = opt_f64(args, "drag")? {
            fluid.drag = drag.clamp(0.0, 50.0);
        }
        let val = serde_json::to_value(&fluid).unwrap();
        self.scene.fluids.push(fluid);
        self.recompute_after_edit();
        Ok(json!({ "fluid": val }))
    }

    fn tool_step_simulation(&mut self, args: &Value) -> Result<Value, String> {
        let duration = opt_f64(args, "duration")?.unwrap_or(1.0);
        if duration <= 0.0 || duration > 120.0 {
            return Err("`duration` must be in (0, 120] seconds".to_string());
        }
        let fps = args
            .get("fps")
            .and_then(Value::as_u64)
            .unwrap_or(60)
            .clamp(10, 240) as u32;
        if self.telemetry.sim_time == 0.0 {
            self.initial_snapshot = self.scene.clone();
        }
        let dt = 1.0 / fps as f64;
        let steps = (duration * fps as f64).round().max(1.0) as usize;
        for _ in 0..steps {
            step_scene(&mut self.scene, &mut self.telemetry, dt);
        }
        Ok(self.telemetry_json())
    }

    fn tool_export_diagram(&self, args: &Value) -> Result<Value, String> {
        let fmt = args
            .get("format")
            .and_then(Value::as_str)
            .unwrap_or("svg")
            .to_ascii_lowercase();
        let content = match fmt.as_str() {
            "svg" => {
                let show_fbd = args.get("show_fbd").and_then(Value::as_bool).unwrap_or(true);
                export_scene_svg(&self.scene, &self.telemetry, show_fbd)
            }
            "csv" => export_telemetry_csv(&self.scene, &self.telemetry),
            _ => return Err(format!("Unknown export format '{fmt}'. Expected svg or csv.")),
        };
        if let Some(path) = args.get("output_path").and_then(Value::as_str) {
            std::fs::write(Path::new(path), &content)
                .map_err(|e| format!("Failed to write '{path}': {e}"))?;
            return Ok(json!({
                "format": fmt,
                "output_path": path,
                "bytes": content.len()
            }));
        }
        Ok(json!({
            "format": fmt,
            "bytes": content.len(),
            "content": content
        }))
    }

    fn tool_scene_file(&mut self, args: &Value) -> Result<Value, String> {
        let action = req_str(args, "action")?.to_ascii_lowercase();
        match action.as_str() {
            "save" => {
                let raw_path = req_str(args, "path")?;
                let path_buf = {
                    let p = Path::new(raw_path);
                    if p.extension().is_none() {
                        p.with_extension(PRESET_FILE_EXT)
                    } else {
                        p.to_path_buf()
                    }
                };
                let data = encode_scene_for_path(&self.scene, &path_buf)?;
                std::fs::write(&path_buf, &data)
                    .map_err(|e| format!("Failed to write '{}': {e}", path_buf.display()))?;
                let fmt = if path_buf
                    .extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("json"))
                {
                    "json"
                } else {
                    PRESET_FILE_EXT
                };
                Ok(json!({
                    "saved": path_buf.to_string_lossy(),
                    "format": fmt,
                    "bytes": data.len()
                }))
            }
            "load" => {
                let path = req_str(args, "path")?;
                let text = std::fs::read_to_string(Path::new(path))
                    .map_err(|e| format!("Failed to read '{path}': {e}"))?;
                let scene = decode_preset_file(&text)?;
                self.load_scene(scene);
                Ok(json!({ "loaded": path, "scene": self.scene_summary_json() }))
            }
            "export_preset" => {
                let text = encode_preset_file(&self.scene)?;
                Ok(json!({
                    "extension": PRESET_FILE_EXT,
                    "filename": preset_filename(&self.scene),
                    "content": text
                }))
            }
            "export_json" => {
                let text = serde_json::to_string_pretty(&self.scene)
                    .map_err(|e| format!("Serialize error: {e}"))?;
                Ok(json!({ "json": text }))
            }
            "import_preset" | "import_json" => {
                let text = args
                    .get("content")
                    .and_then(Value::as_str)
                    .or_else(|| args.get("json").and_then(Value::as_str))
                    .ok_or("Missing required `content` (or `json`) string")?;
                let scene = decode_preset_file(text)?;
                self.load_scene(scene);
                Ok(json!({ "scene": self.scene_summary_json() }))
            }
            _ => Err(format!(
                "Unknown action '{action}'. Expected save, load, export_preset, import_preset, export_json, or import_json."
            )),
        }
    }

    fn resolve_body_id(
        &self,
        args: &Value,
        id_key: &str,
        label_key: &str,
    ) -> Result<u64, String> {
        if let Some(id) = args.get(id_key).and_then(Value::as_u64) {
            if self.scene.body(id).is_some() {
                return Ok(id);
            }
            return Err(format!("No body with id {id}"));
        }
        if let Some(lbl) = args.get(label_key).and_then(Value::as_str) {
            let needle = lbl.trim().to_ascii_lowercase();
            if let Some(b) = self
                .scene
                .bodies
                .iter()
                .find(|b| b.label.to_ascii_lowercase() == needle)
                .or_else(|| {
                    self.scene
                        .bodies
                        .iter()
                        .find(|b| b.label.to_ascii_lowercase().contains(&needle))
                })
            {
                return Ok(b.id);
            }
            return Err(format!("No body matching label '{lbl}'"));
        }
        Err(format!("Provide `{id_key}` or `{label_key}`"))
    }

    fn parse_anchor(&self, v: &Value) -> Result<Anchor, String> {
        if let Some(bid) = v.get("body_id").and_then(Value::as_u64) {
            if self.scene.body(bid).is_none() {
                return Err(format!("Anchor body_id {bid} not found"));
            }
            let lx = opt_f64(v, "local_x")?.unwrap_or(0.0);
            let ly = opt_f64(v, "local_y")?.unwrap_or(0.0);
            return Ok(Anchor::Body {
                body_id: bid,
                local: Vec2::new(lx, ly),
            });
        }
        if let Some(lbl) = v.get("body_label").and_then(Value::as_str) {
            let bid = self.resolve_body_id(v, "body_id", "body_label")?;
            let lx = opt_f64(v, "local_x")?.unwrap_or(0.0);
            let ly = opt_f64(v, "local_y")?.unwrap_or(0.0);
            let _ = lbl;
            return Ok(Anchor::Body {
                body_id: bid,
                local: Vec2::new(lx, ly),
            });
        }
        let x = opt_f64(v, "x")?.ok_or("Anchor needs `body_id`/`body_label` or world `x` & `y`")?;
        let y = opt_f64(v, "y")?.ok_or("Anchor needs `body_id`/`body_label` or world `x` & `y`")?;
        Ok(Anchor::World(Vec2::new(x, y)))
    }

    fn scene_summary_json(&self) -> Value {
        let bodies: Vec<Value> = self
            .scene
            .bodies
            .iter()
            .map(|b| body_json(b, self.telemetry.bodies.get(&b.id)))
            .collect();
        json!({
            "name": self.scene.name,
            "sim_time": round4(self.telemetry.sim_time),
            "settings": self.scene.settings,
            "bodies": bodies,
            "springs": self.scene.springs,
            "cables": self.scene.cables,
            "belt_connectors": self.scene.belt_connectors,
            "belts": self.scene.belts,
            "rods": self.scene.rods,
            "pins": self.scene.pins,
            "forces": self.scene.forces,
            "fluids": self.scene.fluids,
            "circuits": self.scene.circuits.len(),
            "electric_devices": self.scene.electric_devices,
            "energy": self.energy_json()
        })
    }

    fn energy_json(&self) -> Value {
        let total = self.telemetry.total_energy();
        let drift = self
            .telemetry
            .initial_total_energy
            .map(|e0| total - e0)
            .unwrap_or(0.0);
        json!({
            "kinetic_j": round4(self.telemetry.total_ek),
            "potential_grav_j": round4(self.telemetry.total_ep_grav),
            "potential_elastic_j": round4(self.telemetry.total_ep_elastic),
            "total_j": round4(total),
            "drift_j": round4(drift)
        })
    }

    fn telemetry_json(&self) -> Value {
        let dynamic_bodies: Vec<Value> = self
            .scene
            .bodies
            .iter()
            .filter(|b| !b.is_static)
            .map(|b| body_json(b, self.telemetry.bodies.get(&b.id)))
            .collect();
        let cables: Vec<Value> = self
            .scene
            .cables
            .iter()
            .map(|c| {
                let ct = self.telemetry.cables.get(&c.id);
                json!({
                    "id": c.id,
                    "label": c.label,
                    "tension_n": round4(ct.map(|x| x.tension).unwrap_or(0.0)),
                    "current_length_m": round4(ct.map(|x| x.current_length).unwrap_or(c.length)),
                    "is_taut": ct.is_some_and(|x| x.is_taut)
                })
            })
            .collect();
        let springs: Vec<Value> = self
            .scene
            .springs
            .iter()
            .map(|s| {
                let st = self.telemetry.springs.get(&s.id);
                json!({
                    "id": s.id,
                    "label": s.label,
                    "force_n": round4(st.map(|x| x.force_mag).unwrap_or(0.0)),
                    "extension_m": round4(st.map(|x| x.extension).unwrap_or(0.0))
                })
            })
            .collect();
        let belts: Vec<Value> = self
            .scene
            .belts
            .iter()
            .map(|b| {
                let bt = self.telemetry.belts.get(&b.id);
                json!({
                    "id": b.id,
                    "label": b.label,
                    "connectors": b.nodes.len(),
                    "belt_speed_ms": round4(bt.map(|x| x.belt_speed).unwrap_or(0.0)),
                    "tension_n": round4(bt.map(|x| x.tension).unwrap_or(0.0)),
                    "current_length_m": round4(bt.map(|x| x.current_length).unwrap_or(b.rest_length))
                })
            })
            .collect();
        json!({
            "scene": self.scene.name,
            "sim_time": round4(self.telemetry.sim_time),
            "energy": self.energy_json(),
            "dynamic_bodies": dynamic_bodies,
            "cables": cables,
            "belts": belts,
            "springs": springs
        })
    }
}

fn body_json(b: &Body, tel: Option<&crate::model::BodyTelemetry>) -> Value {
    let mut obj = json!({
        "id": b.id,
        "label": b.label,
        "shape": b.shape,
        "pos": [round4(b.pos.x), round4(b.pos.y)],
        "vel": [round4(b.vel.x), round4(b.vel.y)],
        "speed": round4(b.vel.length()),
        "angle_deg": round4(b.angle.to_degrees()),
        "omega": round4(b.omega),
        "mass": round4(b.mass),
        "area": round4(b.area()),
        "density": round4(b.density()),
        "is_static": b.is_static,
        "mu_s": round4(b.mu_s),
        "mu_k": round4(b.mu_k),
        "restitution": round4(b.restitution)
    });
    if let Some(t) = tel {
        if let Some(map) = obj.as_object_mut() {
            map.insert(
                "forces_n".to_string(),
                json!({
                    "gravity": [round4(t.gravity.x), round4(t.gravity.y)],
                    "normal": [round4(t.normal.x), round4(t.normal.y)],
                    "friction": [round4(t.friction.x), round4(t.friction.y)],
                    "tension": [round4(t.tension.x), round4(t.tension.y)],
                    "elastic": [round4(t.elastic.x), round4(t.elastic.y)],
                    "applied": [round4(t.applied.x), round4(t.applied.y)],
                    "buoyancy": [round4(t.buoyancy.x), round4(t.buoyancy.y)],
                    "reaction": [round4(t.reaction.x), round4(t.reaction.y)],
                    "net": [round4(t.net.x), round4(t.net.y)]
                }),
            );
            map.insert(
                "accel".to_string(),
                json!([round4(t.accel.x), round4(t.accel.y)]),
            );
        }
    }
    obj
}

fn presets_json() -> Vec<Value> {
    PresetId::ALL
        .iter()
        .map(|&p| {
            json!({
                "slug": p.slug(),
                "title": p.title(),
                "summary": p.summary()
            })
        })
        .collect()
}

fn round4(x: f64) -> f64 {
    if x.is_finite() {
        (x * 10000.0).round() / 10000.0
    } else {
        0.0
    }
}

fn req_str<'a>(v: &'a Value, key: &str) -> Result<&'a str, String> {
    v.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| format!("Missing required string `{key}`"))
}

fn req_u64(v: &Value, key: &str) -> Result<u64, String> {
    v.get(key)
        .and_then(Value::as_u64)
        .ok_or_else(|| format!("Missing required integer `{key}`"))
}

fn opt_f64(v: &Value, key: &str) -> Result<Option<f64>, String> {
    match v.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(n) => {
            let f = n
                .as_f64()
                .ok_or_else(|| format!("`{key}` must be a finite number"))?;
            if !f.is_finite() {
                return Err(format!("`{key}` must be finite"));
            }
            Ok(Some(f))
        }
    }
}

fn parse_vec2(v: &Value) -> Result<Vec2, String> {
    if let Some(arr) = v.as_array() {
        if arr.len() == 2 {
            let x = arr[0].as_f64().ok_or("Vertex x must be a number")?;
            let y = arr[1].as_f64().ok_or("Vertex y must be a number")?;
            if x.is_finite() && y.is_finite() {
                return Ok(Vec2::new(x, y));
            }
        }
    }
    if let (Some(x), Some(y)) = (
        v.get("x").and_then(Value::as_f64),
        v.get("y").and_then(Value::as_f64),
    ) {
        if x.is_finite() && y.is_finite() {
            return Ok(Vec2::new(x, y));
        }
    }
    Err("Vertex must be `[x, y]` or `{x, y}`".to_string())
}

fn parse_material(s: &str) -> Result<MaterialPreset, String> {
    match s.trim().to_ascii_lowercase().as_str() {
        "ice" => Ok(MaterialPreset::Ice),
        "wood" => Ok(MaterialPreset::Wood),
        "steel" => Ok(MaterialPreset::Steel),
        "rubber" => Ok(MaterialPreset::Rubber),
        "concrete" => Ok(MaterialPreset::Concrete),
        other => Err(format!(
            "Unknown material '{other}'. Expected ice, wood, steel, rubber, or concrete."
        )),
    }
}

fn json_rpc_error(id: Value, code: i32, message: String) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": code,
            "message": message
        }
    })
}

fn tool_ok(payload: Value) -> Value {
    let text = serde_json::to_string_pretty(&payload).unwrap_or_else(|_| payload.to_string());
    json!({
        "content": [{ "type": "text", "text": text }],
        "isError": false
    })
}

fn tool_error(msg: String) -> Value {
    json!({
        "content": [{ "type": "text", "text": msg }],
        "isError": true
    })
}

fn resource_definitions() -> Value {
    json!([
        {
            "uri": "rusted-physics://scene/current",
            "name": "Current Physics Scene (JSON)",
            "description": "Full serialized Rusted Physics scene currently loaded in this MCP session.",
            "mimeType": "application/json"
        },
        {
            "uri": "rusted-physics://preset/current.rphys",
            "name": "Current Physics Preset (.rphys)",
            "description": "Custom self-identifying .rphys preset file for the active scene.",
            "mimeType": "application/x-rusted-physics"
        },
        {
            "uri": "rusted-physics://telemetry/current",
            "name": "Live Physics Telemetry (JSON)",
            "description": "Current simulation time, energies, dynamic body kinematics, and FBD force vectors.",
            "mimeType": "application/json"
        },
        {
            "uri": "rusted-physics://presets",
            "name": "Built-in Physics Presets",
            "description": "Catalog of all 16 built-in school mechanics presets.",
            "mimeType": "application/json"
        },
        {
            "uri": "rusted-physics://diagram/current.svg",
            "name": "Current Free-Body Diagram (SVG)",
            "description": "Publication-grade textbook SVG diagram of the active scene with force vectors.",
            "mimeType": "image/svg+xml"
        }
    ])
}

fn tool_definitions() -> Value {
    let anchor_schema = json!({
        "type": "object",
        "description": "Anchor attached either to a body (`body_id` or `body_label`, optional `local_x`/`local_y`) or to a fixed world point (`x`, `y`).",
        "properties": {
            "body_id": { "type": "integer" },
            "body_label": { "type": "string" },
            "local_x": { "type": "number" },
            "local_y": { "type": "number" },
            "x": { "type": "number" },
            "y": { "type": "number" }
        }
    });

    Value::Array(vec![
        json!({
            "name": "list_presets",
            "description": "List all 16 built-in school physics presets (inclined planes, Atwood machine, springs, pendulums, buoyancy, custom polygons, etc.).",
            "inputSchema": { "type": "object", "properties": {} }
        }),
        json!({
            "name": "load_preset",
            "description": "Load a built-in preset by slug (e.g. 'atwood', 'inclined-pulley', 'archimedes', 'polygons', 'blank') and reset simulation time to t = 0.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "slug": { "type": "string", "description": "Preset slug from list_presets" }
                },
                "required": ["slug"]
            }
        }),
        json!({
            "name": "new_scene",
            "description": "Create a fresh blank physics scene with optional ground floor and world settings.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string" },
                    "ground": { "type": "boolean", "description": "Include static ground floor at y = 0 (default true)" },
                    "gravity": { "type": "number", "description": "Downward g in m/s^2 (default 9.81)" },
                    "air_drag": { "type": "number" },
                    "default_density": { "type": "number", "description": "Default area density in kg/m^2 (water is 2.5)" }
                }
            }
        }),
        json!({
            "name": "inspect_scene",
            "description": "Inspect the active scene: world settings, all bodies (with mass, area, density, kinematics, FBD forces), constraints, forces, fluids, and total energy.",
            "inputSchema": { "type": "object", "properties": {} }
        }),
        json!({
            "name": "set_world_settings",
            "description": "Update global world physics settings (gravity, air drag, substeps, solver iterations, default body density, scene name).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string" },
                    "gravity": { "type": "number" },
                    "air_drag": { "type": "number" },
                    "substeps": { "type": "integer" },
                    "solver_iters": { "type": "integer" },
                    "default_density": { "type": "number" }
                }
            }
        }),
        json!({
            "name": "add_body",
            "description": "Add a rigid body (or compound seesaw) to the scene: box, wall, circle, ramp, seesaw, pulley, cogwheel, wheel, or custom convex/concave polygon.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "kind": { "type": "string", "enum": ["box", "wall", "circle", "ramp", "seesaw", "pulley", "cogwheel", "wheel", "polygon"] },
                    "label": { "type": "string" },
                    "x": { "type": "number" },
                    "y": { "type": "number" },
                    "width": { "type": "number" },
                    "height": { "type": "number" },
                    "length": { "type": "number", "description": "Plank span in meters for seesaw (1.6..=18.0, default 5.0)" },
                    "fulcrum_height": { "type": "number", "description": "Fulcrum triangle height in meters for seesaw (0.35..=4.0, default 1.1)" },
                    "pivot_ratio": { "type": "number", "description": "Lever pivot offset ratio for seesaw (-0.35..=0.35, 0 = centered 1:1)" },
                    "radius": { "type": "number" },
                    "grip": { "type": "number", "description": "Tire grip coefficient for wheel (0.0..=2.5, default 1.0)" },
                    "teeth": { "type": "integer", "description": "Tooth count for cogwheel (4..=48, default 12)" },
                    "tooth_depth": { "type": "number", "description": "Optional tooth height in meters for cogwheel" },
                    "base": { "type": "number" },
                    "flip": { "type": "boolean" },
                    "vertices": {
                        "type": "array",
                        "description": "Polygon vertices as [[x, y], ...] (supports concave shapes)",
                        "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 }
                    },
                    "polygon_preset": { "type": "string", "enum": ["regular", "star", "l_bar"] },
                    "sides": { "type": "integer" },
                    "angle_deg": { "type": "number" },
                    "vx": { "type": "number" },
                    "vy": { "type": "number" },
                    "omega": { "type": "number" },
                    "mass": { "type": "number" },
                    "density": { "type": "number", "description": "Area density in kg/m^2 (water = 2.5)" },
                    "material": { "type": "string", "enum": ["ice", "wood", "steel", "rubber", "concrete"] },
                    "is_static": { "type": "boolean" },
                    "lock_rotation": { "type": "boolean" },
                    "lock_density": { "type": "boolean" },
                    "mu_s": { "type": "number" },
                    "mu_k": { "type": "number" },
                    "restitution": { "type": "number" }
                },
                "required": ["kind"]
            }
        }),
        json!({
            "name": "update_body",
            "description": "Modify an existing body's position, velocity, angle, mass, density, material, friction, restitution, or static flags by id or label.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "id": { "type": "integer" },
                    "label": { "type": "string" },
                    "new_label": { "type": "string" },
                    "x": { "type": "number" },
                    "y": { "type": "number" },
                    "vx": { "type": "number" },
                    "vy": { "type": "number" },
                    "angle_deg": { "type": "number" },
                    "omega": { "type": "number" },
                    "mass": { "type": "number" },
                    "density": { "type": "number" },
                    "material": { "type": "string", "enum": ["ice", "wood", "steel", "rubber", "concrete"] },
                    "is_static": { "type": "boolean" },
                    "lock_rotation": { "type": "boolean" },
                    "lock_density": { "type": "boolean" },
                    "grip": { "type": "number", "description": "Update wheel tire grip (0.0..=2.5)" },
                    "mu_s": { "type": "number" },
                    "mu_k": { "type": "number" },
                    "restitution": { "type": "number" }
                }
            }
        }),
        json!({
            "name": "remove_object",
            "description": "Remove a body (and any attached constraints/forces), spring, cable, rod, pin, force, or fluid tank from the scene.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "kind": { "type": "string", "enum": ["body", "spring", "cable", "rod", "pin", "force", "fluid"] },
                    "id": { "type": "integer" },
                    "label": { "type": "string", "description": "Body label (when kind is 'body')" }
                },
                "required": ["kind"]
            }
        }),
        json!({
            "name": "add_constraint",
            "description": "Connect two anchors with a Hookean spring, inextensible cable (optionally routed over pulleys), rigid rod, or hinge pin / angular motor.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "kind": { "type": "string", "enum": ["spring", "cable", "rod", "pin", "motor"] },
                    "label": { "type": "string" },
                    "a": anchor_schema,
                    "b": anchor_schema,
                    "k": { "type": "number", "description": "Spring stiffness N/m" },
                    "rest_length": { "type": "number" },
                    "damping": { "type": "number" },
                    "tension_only": { "type": "boolean" },
                    "length": { "type": "number", "description": "Cable or rod length (defaults to initial geometric distance)" },
                    "pulleys": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "properties": {
                                "body_id": { "type": "integer" },
                                "side": { "type": "number", "description": "+1 CCW or -1 CW wrap" }
                            },
                            "required": ["body_id"]
                        }
                    },
                    "motor_enabled": { "type": "boolean" },
                    "motor_speed": { "type": "number", "description": "Target angular velocity in rad/s" },
                    "max_motor_torque": { "type": "number", "description": "Max motor torque in N*m" }
                },
                "required": ["kind", "a", "b"]
            }
        }),
        json!({
            "name": "add_force",
            "description": "Attach a constant or harmonic external force vector to a body.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "body_id": { "type": "integer" },
                    "body_label": { "type": "string" },
                    "label": { "type": "string" },
                    "magnitude": { "type": "number", "description": "Force magnitude in Newtons" },
                    "angle_deg": { "type": "number", "description": "Direction in degrees (0 = +x right, 90 = +y up)" },
                    "local_x": { "type": "number" },
                    "local_y": { "type": "number" },
                    "local_frame": { "type": "boolean" },
                    "frequency_hz": { "type": "number", "description": "Harmonic frequency in Hz (0 = constant force)" },
                    "phase_deg": { "type": "number" }
                },
                "required": ["magnitude"]
            }
        }),
        json!({
            "name": "add_fluid",
            "description": "Add a rectangular liquid buoyancy tank applying Archimedes force F_A = rho * V_sub * g and hydrodynamic drag.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "label": { "type": "string" },
                    "x": { "type": "number" },
                    "y": { "type": "number" },
                    "width": { "type": "number" },
                    "height": { "type": "number" },
                    "density": { "type": "number", "description": "Liquid area density in kg/m^2 (water default 2.5)" },
                    "drag": { "type": "number" }
                }
            }
        }),
        json!({
            "name": "step_simulation",
            "description": "Advance the XPBD physics simulation forward in time and return updated energies, kinematics, and FBD force telemetry.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "duration": { "type": "number", "description": "Duration in seconds (default 1.0, max 120)" },
                    "fps": { "type": "integer", "description": "Frame rate in Hz (default 60)" }
                }
            }
        }),
        json!({
            "name": "reset_simulation",
            "description": "Reset the scene back to its initial t = 0 state (or set save_snapshot=true to checkpoint current state as the new t = 0).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "save_snapshot": { "type": "boolean" }
                }
            }
        }),
        json!({
            "name": "export_diagram",
            "description": "Export the current scene as a textbook SVG Free-Body Diagram or recorded telemetry CSV (inline text or written to output_path).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "format": { "type": "string", "enum": ["svg", "csv"] },
                    "show_fbd": { "type": "boolean", "description": "Draw force vectors in SVG (default true)" },
                    "output_path": { "type": "string", "description": "Optional filesystem path to write output directly" }
                }
            }
        }),
        json!({
            "name": "scene_file",
            "description": "Save/load a custom .rphys preset (or .json scene) on disk, or import/export preset strings.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": { "type": "string", "enum": ["save", "load", "export_preset", "import_preset", "export_json", "import_json"] },
                    "path": { "type": "string", "description": "File path (.rphys default, or .json for legacy raw scene JSON)" },
                    "content": { "type": "string", "description": ".rphys or scene JSON payload for import_preset" },
                    "json": { "type": "string", "description": "Alias for content" }
                },
                "required": ["action"]
            }
        }),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call_tool(srv: &mut McpServer, id: u64, name: &str, args: Value) -> Value {
        let req = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": { "name": name, "arguments": args }
        });
        let resp = srv.handle_line(&req.to_string()).expect("response expected");
        assert!(resp.get("error").is_none(), "unexpected RPC error: {resp}");
        let res = resp.get("result").unwrap();
        assert_eq!(res["isError"], json!(false), "tool failed: {res}");
        let text = res["content"][0]["text"].as_str().unwrap();
        serde_json::from_str(text).expect("tool JSON output")
    }

    #[test]
    fn mcp_handshake_lists_tools_and_resources() {
        let mut srv = McpServer::default();
        let init = srv
            .handle_line(
                &json!({
                    "jsonrpc": "2.0",
                    "id": 1,
                    "method": "initialize",
                    "params": { "protocolVersion": "2025-03-26" }
                })
                .to_string(),
            )
            .unwrap();
        assert_eq!(init["result"]["protocolVersion"], "2025-03-26");
        assert_eq!(init["result"]["serverInfo"]["name"], "rusted-physics");

        // Notification must not produce a reply.
        assert!(srv
            .handle_line(
                &json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }).to_string()
            )
            .is_none());

        let tools = srv
            .handle_line(&json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/list" }).to_string())
            .unwrap();
        assert_eq!(tools["result"]["tools"].as_array().unwrap().len(), 15);

        let resources = srv
            .handle_line(
                &json!({ "jsonrpc": "2.0", "id": 3, "method": "resources/list" }).to_string(),
            )
            .unwrap();
        assert_eq!(resources["result"]["resources"].as_array().unwrap().len(), 5);

        let rphys_res = srv
            .handle_line(
                &json!({
                    "jsonrpc": "2.0",
                    "id": 5,
                    "method": "resources/read",
                    "params": { "uri": "rusted-physics://preset/current.rphys" }
                })
                .to_string(),
            )
            .unwrap();
        assert!(rphys_res["result"]["contents"][0]["text"]
            .as_str()
            .unwrap()
            .contains(crate::model::PRESET_FORMAT_ID));

        let svg_res = srv
            .handle_line(
                &json!({
                    "jsonrpc": "2.0",
                    "id": 4,
                    "method": "resources/read",
                    "params": { "uri": "rusted-physics://diagram/current.svg" }
                })
                .to_string(),
            )
            .unwrap();
        assert!(svg_res["result"]["contents"][0]["text"]
            .as_str()
            .unwrap()
            .contains("<svg"));
    }

    #[test]
    fn mcp_builds_simulates_and_exports_custom_scene() {
        let mut srv = McpServer::default();

        call_tool(&mut srv, 1, "new_scene", json!({ "name": "Buoyancy Test", "gravity": 10.0 }));

        let added = call_tool(
            &mut srv,
            2,
            "add_body",
            json!({
                "kind": "polygon",
                "polygon_preset": "star",
                "label": "StarWood",
                "x": 0.0,
                "y": 3.0,
                "radius": 0.7,
                "density": 1.25
            }),
        );
        let body_id = added["body"]["id"].as_u64().unwrap();
        assert!((added["body"]["density"].as_f64().unwrap() - 1.25).abs() < 0.01);

        call_tool(
            &mut srv,
            3,
            "add_fluid",
            json!({ "x": 0.0, "y": 2.0, "width": 6.0, "height": 4.0, "density": 2.5 }),
        );
        call_tool(
            &mut srv,
            4,
            "add_constraint",
            json!({
                "kind": "spring",
                "a": { "x": 0.0, "y": 5.5 },
                "b": { "body_id": body_id },
                "k": 30.0
            }),
        );
        call_tool(
            &mut srv,
            5,
            "add_force",
            json!({ "body_id": body_id, "magnitude": 4.0, "angle_deg": 0.0 }),
        );

        let stepped = call_tool(&mut srv, 6, "step_simulation", json!({ "duration": 0.5 }));
        assert!((stepped["sim_time"].as_f64().unwrap() - 0.5).abs() < 1e-3);
        assert_eq!(stepped["dynamic_bodies"].as_array().unwrap().len(), 1);
        assert!(
            stepped["dynamic_bodies"][0]["forces_n"]["buoyancy"][1]
                .as_f64()
                .unwrap()
                > 0.0,
            "wood star submerged in water should receive upward buoyancy"
        );

        let svg = call_tool(&mut srv, 7, "export_diagram", json!({ "format": "svg" }));
        assert!(svg["content"].as_str().unwrap().contains("<svg"));

        let csv = call_tool(&mut srv, 8, "export_diagram", json!({ "format": "csv" }));
        assert!(csv["content"].as_str().unwrap().contains("StarWood"));

        let reset = call_tool(&mut srv, 9, "reset_simulation", json!({}));
        assert_eq!(reset["sim_time"].as_f64().unwrap(), 0.0);

        call_tool(
            &mut srv,
            10,
            "remove_object",
            json!({ "kind": "body", "id": body_id }),
        );
        let exported = call_tool(&mut srv, 12, "scene_file", json!({ "action": "export_preset" }));
        assert_eq!(exported["extension"], "rphys");
        assert_eq!(exported["filename"], "buoyancy_test.rphys");
        let content = exported["content"].as_str().unwrap();
        assert!(content.contains(crate::model::PRESET_FORMAT_ID));

        call_tool(&mut srv, 13, "new_scene", json!({ "name": "Cleared" }));
        let cog = call_tool(
            &mut srv,
            15,
            "add_body",
            json!({ "kind": "cogwheel", "label": "GearA", "x": 0.0, "y": 2.0, "radius": 1.0, "teeth": 12 }),
        );
        assert_eq!(cog["body"]["shape"]["Cogwheel"]["teeth"], 12);

        let wheel = call_tool(
            &mut srv,
            16,
            "add_body",
            json!({ "kind": "wheel", "label": "TireA", "x": 3.0, "y": 1.0, "radius": 0.5, "grip": 1.6 }),
        );
        let wid = wheel["body"]["id"].as_u64().unwrap();
        assert!((wheel["body"]["shape"]["Wheel"]["grip"].as_f64().unwrap() - 1.6).abs() < 1e-6);
        let upd = call_tool(
            &mut srv,
            17,
            "update_body",
            json!({ "id": wid, "grip": 0.12 }),
        );
        assert!((upd["body"]["shape"]["Wheel"]["grip"].as_f64().unwrap() - 0.12).abs() < 1e-6);
        assert!((upd["body"]["mu_s"].as_f64().unwrap() - 0.12).abs() < 1e-6);

        let reimported = call_tool(
            &mut srv,
            14,
            "scene_file",
            json!({ "action": "import_preset", "content": content }),
        );
        assert_eq!(reimported["scene"]["name"], "Buoyancy Test");
    }
}
