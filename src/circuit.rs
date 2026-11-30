use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PortInputMode {
    Generator,
    LightSensor,
    SwitchGate,
}

impl PortInputMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Generator => "Power IN (Dynamo)",
            Self::LightSensor => "Light Sensor",
            Self::SwitchGate => "Trigger Switch",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum CircuitCompKind {
    Battery {
        voltage: f64,
        r_internal: f64,
        capacity_wh: f64,
        soc: f64,
    },
    SolarPanel {
        v_oc: f64,
        i_sc: f64,
        irradiance: f64,
    },
    Dynamo {
        k_emf: f64,
        r_internal: f64,
        manual_omega: f64,
    },
    Resistor {
        resistance: f64,
    },
    Potentiometer {
        r_total: f64,
        position: f64,
    },
    Capacitor {
        capacitance: f64,
        voltage: f64,
    },
    Diode {
        v_forward: f64,
    },
    Switch {
        closed: bool,
    },
    Lamp {
        resistance: f64,
    },
    PortInput {
        port_name: String,
        mode: PortInputMode,
        k_scale: f64,
    },
    PortOutput {
        port_name: String,
        #[serde(default)]
        test_load_ohms: f64,
    },
    Ground,
}

impl CircuitCompKind {
    pub fn pin_count(&self) -> usize {
        match self {
            Self::Ground => 1,
            _ => 2,
        }
    }

    pub fn default_prefix(&self) -> &'static str {
        match self {
            Self::Battery { .. } => "BAT",
            Self::SolarPanel { .. } => "PV",
            Self::Dynamo { .. } => "GEN",
            Self::Resistor { .. } => "R",
            Self::Potentiometer { .. } => "POT",
            Self::Capacitor { .. } => "C",
            Self::Diode { .. } => "D",
            Self::Switch { .. } => "SW",
            Self::Lamp { .. } => "LED",
            Self::PortInput { .. } => "IN",
            Self::PortOutput { .. } => "OUT",
            Self::Ground => "GND",
        }
    }

    pub fn default_for_palette(idx: usize) -> (&'static str, Self) {
        match idx {
            0 => (
                "Battery",
                Self::Battery {
                    voltage: 12.0,
                    r_internal: 0.25,
                    capacity_wh: 20.0,
                    soc: 0.90,
                },
            ),
            1 => (
                "Solar",
                Self::SolarPanel {
                    v_oc: 14.0,
                    i_sc: 3.5,
                    irradiance: 1.0,
                },
            ),
            2 => (
                "Dynamo",
                Self::Dynamo {
                    k_emf: 2.2,
                    r_internal: 0.35,
                    manual_omega: 6.0,
                },
            ),
            3 => ("Switch", Self::Switch { closed: true }),
            4 => ("Resistor", Self::Resistor { resistance: 10.0 }),
            5 => (
                "Pot",
                Self::Potentiometer {
                    r_total: 40.0,
                    position: 0.25,
                },
            ),
            6 => ("Diode", Self::Diode { v_forward: 0.7 }),
            7 => (
                "Capacitor",
                Self::Capacitor {
                    capacitance: 0.05,
                    voltage: 0.0,
                },
            ),
            8 => ("Lamp", Self::Lamp { resistance: 12.0 }),
            9 => (
                "IN Port",
                Self::PortInput {
                    port_name: "IN".to_string(),
                    mode: PortInputMode::Generator,
                    k_scale: 2.2,
                },
            ),
            10 => (
                "OUT Port",
                Self::PortOutput {
                    port_name: "OUT".to_string(),
                    test_load_ohms: 0.0,
                },
            ),
            _ => ("Ground", Self::Ground),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitComponent {
    pub id: u64,
    pub label: String,
    pub kind: CircuitCompKind,
    pub gx: i32,
    pub gy: i32,
    #[serde(default)]
    pub rot: u8,
}

impl CircuitComponent {
    pub fn pins(&self) -> Vec<[i32; 2]> {
        if self.kind.pin_count() == 1 {
            return vec![[self.gx, self.gy]];
        }
        let rot = self.rot % 4;
        let rotate = |dx: i32, dy: i32| -> [i32; 2] {
            match rot {
                0 => [self.gx + dx, self.gy + dy],
                1 => [self.gx - dy, self.gy + dx],
                2 => [self.gx - dx, self.gy - dy],
                _ => [self.gx + dy, self.gy - dx],
            }
        };
        // Pin 0 is positive/input side, Pin 1 is negative/return side.
        vec![rotate(-1, 0), rotate(1, 0)]
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitWire {
    pub id: u64,
    pub ax: i32,
    pub ay: i32,
    pub bx: i32,
    pub by: i32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitSchematic {
    pub name: String,
    pub next_id: u64,
    #[serde(default)]
    pub components: Vec<CircuitComponent>,
    #[serde(default)]
    pub wires: Vec<CircuitWire>,
}

impl Default for CircuitSchematic {
    fn default() -> Self {
        Self::from_template(CircuitTemplate::MotorDrive)
    }
}

impl CircuitSchematic {
    pub fn empty(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            next_id: 1,
            components: Vec::new(),
            wires: Vec::new(),
        }
    }

    pub fn alloc_id(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    pub fn add_component(&mut self, kind: CircuitCompKind, gx: i32, gy: i32, rot: u8) -> u64 {
        let id = self.alloc_id();
        let count = self.components.len() + 1;
        let label = format!("{}{count}", kind.default_prefix());
        self.components.push(CircuitComponent {
            id,
            label,
            kind,
            gx,
            gy,
            rot: rot % 4,
        });
        id
    }

    pub fn add_wire(&mut self, ax: i32, ay: i32, bx: i32, by: i32) {
        if ax == bx && ay == by {
            return;
        }
        let dup = self.wires.iter().any(|w| {
            (w.ax == ax && w.ay == ay && w.bx == bx && w.by == by)
                || (w.ax == bx && w.ay == by && w.bx == ax && w.by == ay)
        });
        if !dup {
            let id = self.alloc_id();
            self.wires.push(CircuitWire { id, ax, ay, bx, by });
        }
    }

    pub fn add_manhattan_wire(&mut self, ax: i32, ay: i32, bx: i32, by: i32) {
        if ax == bx || ay == by {
            self.add_wire(ax, ay, bx, by);
        } else {
            self.add_wire(ax, ay, bx, ay);
            self.add_wire(bx, ay, bx, by);
        }
    }

    /// Components that act as workspace Inputs (`PortInput` and `Dynamo`) in stable ID order.
    pub fn workspace_input_ports(&self) -> Vec<(u64, String, PortInputMode)> {
        self.components
            .iter()
            .filter_map(|c| match &c.kind {
                CircuitCompKind::PortInput {
                    port_name, mode, ..
                } => Some((c.id, port_name.clone(), *mode)),
                CircuitCompKind::Dynamo { .. } => {
                    Some((c.id, c.label.clone(), PortInputMode::Generator))
                }
                _ => None,
            })
            .collect()
    }

    /// Components that act as workspace Outputs (`PortOutput`) in stable ID order.
    pub fn workspace_output_ports(&self) -> Vec<(u64, String)> {
        self.components
            .iter()
            .filter_map(|c| match &c.kind {
                CircuitCompKind::PortOutput { port_name, .. } => Some((c.id, port_name.clone())),
                _ => None,
            })
            .collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircuitTemplate {
    MotorDrive,
    SolarCharger,
    DynamoLab,
    DualPowerBox,
    Blank,
}

impl CircuitTemplate {
    pub const ALL: &'static [(Self, &'static str)] = &[
        (Self::MotorDrive, "12V Motor Controller"),
        (Self::SolarCharger, "Solar + Diode + Battery"),
        (Self::DynamoLab, "Dynamo Generator -> Lamp & OUT"),
        (Self::DualPowerBox, "Dual Switched Supply Box"),
        (Self::Blank, "Blank Schematic"),
    ];
}

impl CircuitSchematic {
    pub fn from_template(tpl: CircuitTemplate) -> Self {
        match tpl {
            CircuitTemplate::Blank => Self::empty("Custom Circuit"),
            CircuitTemplate::MotorDrive => {
                let mut s = Self::empty("Motor Control Box");
                // Loop on grid: Top rail y = -2, Bottom return rail y = 2.
                s.add_component(
                    CircuitCompKind::Battery {
                        voltage: 12.0,
                        r_internal: 0.25,
                        capacity_wh: 20.0,
                        soc: 0.90,
                    },
                    -4,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Switch { closed: true }, -2, -2, 0);
                s.add_component(
                    CircuitCompKind::Potentiometer {
                        r_total: 24.0,
                        position: 0.05,
                    },
                    1,
                    -2,
                    0,
                );
                s.add_component(
                    CircuitCompKind::PortOutput {
                        port_name: "Drive".to_string(),
                        test_load_ohms: 8.0,
                    },
                    4,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Ground, -4, 2, 0);
                s.add_manhattan_wire(-4, -2, -4, -1);
                s.add_manhattan_wire(-4, -2, -3, -2);
                s.add_manhattan_wire(-1, -2, 0, -2);
                s.add_manhattan_wire(2, -2, 4, -2);
                s.add_manhattan_wire(4, -2, 4, -1);
                s.add_manhattan_wire(4, 1, 4, 2);
                s.add_manhattan_wire(4, 2, -4, 2);
                s.add_manhattan_wire(-4, 1, -4, 2);
                s
            }
            CircuitTemplate::SolarCharger => {
                let mut s = Self::empty("Solar Battery Charger");
                s.add_component(
                    CircuitCompKind::SolarPanel {
                        v_oc: 14.5,
                        i_sc: 4.0,
                        irradiance: 1.0,
                    },
                    -5,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Diode { v_forward: 0.7 }, -2, -2, 0);
                s.add_component(
                    CircuitCompKind::Battery {
                        voltage: 12.0,
                        r_internal: 0.25,
                        capacity_wh: 20.0,
                        soc: 0.65,
                    },
                    0,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Lamp { resistance: 18.0 }, 2, 0, 1);
                s.add_component(CircuitCompKind::Switch { closed: true }, 4, -2, 0);
                s.add_component(
                    CircuitCompKind::PortOutput {
                        port_name: "Load".to_string(),
                        test_load_ohms: 8.0,
                    },
                    6,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Ground, -5, 2, 0);

                s.add_wire(-5, -2, -5, -1);
                s.add_wire(-5, -2, -3, -2);
                s.add_wire(-1, -2, 0, -2);
                s.add_wire(0, -2, 0, -1);
                s.add_wire(0, -2, 2, -2);
                s.add_wire(2, -2, 2, -1);
                s.add_wire(2, -2, 3, -2);
                s.add_wire(5, -2, 6, -2);
                s.add_wire(6, -2, 6, -1);

                s.add_wire(-5, 1, -5, 2);
                s.add_wire(-5, 2, 0, 2);
                s.add_wire(0, 1, 0, 2);
                s.add_wire(0, 2, 2, 2);
                s.add_wire(2, 1, 2, 2);
                s.add_wire(2, 2, 6, 2);
                s.add_wire(6, 1, 6, 2);
                s
            }
            CircuitTemplate::DynamoLab => {
                let mut s = Self::empty("Dynamo Power Unit");
                s.add_component(
                    CircuitCompKind::PortInput {
                        port_name: "Dynamo".to_string(),
                        mode: PortInputMode::Generator,
                        k_scale: 2.2,
                    },
                    -4,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Diode { v_forward: 0.6 }, -2, -2, 0);
                s.add_component(
                    CircuitCompKind::Capacitor {
                        capacitance: 0.08,
                        voltage: 0.0,
                    },
                    0,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Lamp { resistance: 14.0 }, 2, 0, 1);
                s.add_component(
                    CircuitCompKind::PortOutput {
                        port_name: "Out".to_string(),
                        test_load_ohms: 8.0,
                    },
                    4,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Ground, -4, 2, 0);

                s.add_wire(-4, -2, -4, -1);
                s.add_wire(-4, -2, -3, -2);
                s.add_wire(-1, -2, 0, -2);
                s.add_wire(0, -2, 0, -1);
                s.add_wire(0, -2, 2, -2);
                s.add_wire(2, -2, 2, -1);
                s.add_wire(2, -2, 4, -2);
                s.add_wire(4, -2, 4, -1);

                s.add_wire(-4, 1, -4, 2);
                s.add_wire(-4, 2, 0, 2);
                s.add_wire(0, 1, 0, 2);
                s.add_wire(0, 2, 2, 2);
                s.add_wire(2, 1, 2, 2);
                s.add_wire(2, 2, 4, 2);
                s.add_wire(4, 1, 4, 2);
                s
            }
            CircuitTemplate::DualPowerBox => {
                let mut s = Self::empty("Dual Controller");
                s.add_component(
                    CircuitCompKind::PortInput {
                        port_name: "Gen".to_string(),
                        mode: PortInputMode::Generator,
                        k_scale: 2.2,
                    },
                    -6,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Diode { v_forward: 0.7 }, -4, -2, 0);
                s.add_component(
                    CircuitCompKind::SolarPanel {
                        v_oc: 14.0,
                        i_sc: 2.5,
                        irradiance: 0.9,
                    },
                    -2,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Diode { v_forward: 0.7 }, 0, -2, 0);
                s.add_component(
                    CircuitCompKind::Battery {
                        voltage: 12.0,
                        r_internal: 0.25,
                        capacity_wh: 25.0,
                        soc: 0.85,
                    },
                    2,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Switch { closed: true }, 4, -2, 0);
                s.add_component(
                    CircuitCompKind::PortOutput {
                        port_name: "Mtr".to_string(),
                        test_load_ohms: 6.0,
                    },
                    6,
                    0,
                    1,
                );
                s.add_component(
                    CircuitCompKind::PortOutput {
                        port_name: "Aux".to_string(),
                        test_load_ohms: 10.0,
                    },
                    8,
                    0,
                    1,
                );
                s.add_component(CircuitCompKind::Ground, 2, 2, 0);

                s.add_wire(-6, -2, -6, -1);
                s.add_wire(-6, -2, -5, -2);
                s.add_wire(-3, -2, 2, -2);
                s.add_wire(-2, -2, -2, -1);
                s.add_wire(-2, -2, -1, -2);
                s.add_wire(1, -2, 2, -2);
                s.add_wire(2, -2, 2, -1);
                s.add_wire(2, -2, 3, -2);
                s.add_wire(5, -2, 6, -2);
                s.add_wire(6, -2, 6, -1);
                s.add_wire(6, -2, 8, -2);
                s.add_wire(8, -2, 8, -1);

                s.add_wire(-6, 1, -6, 2);
                s.add_wire(-6, 2, -2, 2);
                s.add_wire(-2, 1, -2, 2);
                s.add_wire(-2, 2, 2, 2);
                s.add_wire(2, 1, 2, 2);
                s.add_wire(2, 2, 6, 2);
                s.add_wire(6, 1, 6, 2);
                s.add_wire(6, 2, 8, 2);
                s.add_wire(8, 1, 8, 2);
                s
            }
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ExternalPortInput {
    pub linked: bool,
    pub omega: f64,
    pub light: f64,
    pub trigger: bool,
    pub ext_voltage: Option<f64>,
    pub ext_resistance: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
pub struct ExternalPortLoad {
    pub resistance: f64,
    pub back_emf: f64,
}

impl Default for ExternalPortLoad {
    fn default() -> Self {
        Self {
            resistance: 1e7,
            back_emf: 0.0,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct CircuitPortReading {
    pub comp_id: u64,
    pub port_name: String,
    pub voltage: f64,
    pub current: f64,
    pub power: f64,
}

#[derive(Debug, Clone, Default)]
pub struct CircuitEvalTelemetry {
    pub node_voltages: HashMap<(i32, i32), f64>,
    pub wire_currents: HashMap<u64, f64>,
    /// Per component `(voltage_v, current_a, power_w)`.
    pub comp_readings: HashMap<u64, (f64, f64, f64)>,
    pub inputs: Vec<CircuitPortReading>,
    pub outputs: Vec<CircuitPortReading>,
    pub total_power_w: f64,
}

fn point_on_orth_segment(px: i32, py: i32, ax: i32, ay: i32, bx: i32, by: i32) -> bool {
    if ax == bx && px == ax {
        let lo = ay.min(by);
        let hi = ay.max(by);
        py >= lo && py <= hi
    } else if ay == by && py == ay {
        let lo = ax.min(bx);
        let hi = ax.max(bx);
        px >= lo && px <= hi
    } else {
        false
    }
}

/// Solves `G * v = i` in-place via Gaussian elimination with partial pivoting.
fn solve_dense_linear(n: usize, a: &mut [f64], b: &mut [f64]) -> Vec<f64> {
    if n == 0 {
        return Vec::new();
    }
    for k in 0..n {
        let mut best_r = k;
        let mut best_v = a[k * n + k].abs();
        for r in (k + 1)..n {
            let v = a[r * n + k].abs();
            if v > best_v {
                best_v = v;
                best_r = r;
            }
        }
        if best_v < 1e-15 {
            continue;
        }
        if best_r != k {
            for c in k..n {
                a.swap(k * n + c, best_r * n + c);
            }
            b.swap(k, best_r);
        }
        let diag = a[k * n + k];
        for r in (k + 1)..n {
            let f = a[r * n + k] / diag;
            if f.abs() < 1e-18 {
                continue;
            }
            a[r * n + k] = 0.0;
            for c in (k + 1)..n {
                a[r * n + c] -= f * a[k * n + c];
            }
            b[r] -= f * b[k];
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let diag = a[r * n + r];
        if diag.abs() < 1e-14 {
            x[r] = 0.0;
            continue;
        }
        let mut sum = b[r];
        for c in (r + 1)..n {
            sum -= a[r * n + c] * x[c];
        }
        x[r] = sum / diag;
    }
    x
}

fn stamp_resistor(g: &mut [f64], n: usize, u: usize, v: usize, cond: f64, gnd: usize) {
    if u != gnd {
        g[u * n + u] += cond;
        if v != gnd {
            g[u * n + v] -= cond;
        }
    }
    if v != gnd {
        g[v * n + v] += cond;
        if u != gnd {
            g[v * n + u] -= cond;
        }
    }
}

fn stamp_current(rhs: &mut [f64], from: usize, to: usize, current: f64, gnd: usize) {
    if from != gnd {
        rhs[from] -= current;
    }
    if to != gnd {
        rhs[to] += current;
    }
}

/// Evaluates the schematic for timestep `dt` (updating stateful capacitors & batteries),
/// returning node voltages, wire currents, and port power telemetry.
pub fn solve_schematic(
    schematic: &mut CircuitSchematic,
    external_inputs: &HashMap<u64, ExternalPortInput>,
    external_loads: &HashMap<u64, ExternalPortLoad>,
    dt: f64,
) -> CircuitEvalTelemetry {
    let dt = dt.clamp(1e-4, 0.25);

    // 1. Collect all grid vertices touched by pins and wires, splitting wires cleanly at T-junctions.
    let mut points: Vec<(i32, i32)> = Vec::new();
    let mut point_idx: HashMap<(i32, i32), usize> = HashMap::new();
    {
        let mut reg_pt = |x: i32, y: i32| {
            if let std::collections::hash_map::Entry::Vacant(e) = point_idx.entry((x, y)) {
                e.insert(points.len());
                points.push((x, y));
            }
        };
        for c in &schematic.components {
            for p in c.pins() {
                reg_pt(p[0], p[1]);
            }
        }
        for w in &schematic.wires {
            reg_pt(w.ax, w.ay);
            reg_pt(w.bx, w.by);
        }
    }

    if points.is_empty() {
        return CircuitEvalTelemetry::default();
    }

    // Break orthogonal wires across intermediate T-junction vertices so KCL wire currents work cleanly.
    let mut segments: Vec<(u64, usize, usize)> = Vec::with_capacity(schematic.wires.len());
    for w in &schematic.wires {
        let ia = point_idx[&(w.ax, w.ay)];
        let ib = point_idx[&(w.bx, w.by)];
        if w.ax == w.bx || w.ay == w.by {
            let mut on_seg: Vec<(i32, usize)> = points
                .iter()
                .enumerate()
                .filter_map(|(idx, &(px, py))| {
                    if point_on_orth_segment(px, py, w.ax, w.ay, w.bx, w.by) {
                        let t = if w.ax == w.bx {
                            (py - w.ay).abs()
                        } else {
                            (px - w.ax).abs()
                        };
                        Some((t, idx))
                    } else {
                        None
                    }
                })
                .collect();
            on_seg.sort_by_key(|x| x.0);
            on_seg.dedup_by_key(|x| x.1);
            for pair in on_seg.windows(2) {
                if pair[0].1 != pair[1].1 {
                    segments.push((w.id, pair[0].1, pair[1].1));
                }
            }
        } else if ia != ib {
            segments.push((w.id, ia, ib));
        }
    }

    let n = points.len();
    // Pick reference 0V ground node.
    let mut gnd = 0usize;
    if let Some(gc) = schematic
        .components
        .iter()
        .find(|c| matches!(c.kind, CircuitCompKind::Ground))
    {
        let p = gc.pins()[0];
        gnd = *point_idx.get(&(p[0], p[1])).unwrap_or(&0);
    } else if let Some(src) = schematic.components.iter().find(|c| {
        matches!(
            c.kind,
            CircuitCompKind::Battery { .. }
                | CircuitCompKind::SolarPanel { .. }
                | CircuitCompKind::Dynamo { .. }
                | CircuitCompKind::PortInput { .. }
        )
    }) {
        let p = src.pins()[1];
        gnd = *point_idx.get(&(p[0], p[1])).unwrap_or(&0);
    }

    // Map ambient/workspace sunlight to SolarPanels via any LightSensor input if linked.
    let workspace_light: f64 = external_inputs
        .values()
        .map(|ext| ext.light)
        .fold(0.0_f64, f64::max);

    #[derive(Clone, Copy)]
    struct NonlinearDiode {
        u: usize,
        v: usize,
        v_fwd: f64,
        g_on: f64,
        /// Equivalent solar photo-current source attached across same terminals (`0` for plain Diode).
        i_photo: f64,
    }

    let mut base_g = vec![0.0_f64; n * n];
    let mut base_rhs = vec![0.0_f64; n];
    let mut diodes: Vec<NonlinearDiode> = Vec::new();

    for i in 0..n {
        if i != gnd {
            base_g[i * n + i] += 1e-8;
        }
    }

    const G_WIRE: f64 = 500.0; // 2 mOhm wire resistance preserves exact KCL wire currents cleanly.
    for &(_, u, v) in &segments {
        stamp_resistor(&mut base_g, n, u, v, G_WIRE, gnd);
    }

    // Pre-stamp linear elements (Norton form).
    struct SolvedCompMeta {
        comp_idx: usize,
        u: usize,
        v: usize,
        v_oc: f64,
        r_int: f64,
        cond: f64,
        i_source: f64,
        diode_idx: Option<usize>,
    }
    let mut metas: Vec<SolvedCompMeta> = Vec::with_capacity(schematic.components.len());

    for (comp_idx, comp) in schematic.components.iter().enumerate() {
        let pins = comp.pins();
        if pins.len() < 2 {
            continue;
        }
        let u = point_idx[&(pins[0][0], pins[0][1])];
        let v = point_idx[&(pins[1][0], pins[1][1])];

        match &comp.kind {
            CircuitCompKind::Battery {
                voltage,
                r_internal,
                soc,
                ..
            } => {
                let r = r_internal.max(0.05);
                let g = 1.0 / r;
                let e = if *soc <= 1e-4 {
                    0.0
                } else {
                    voltage * (0.85 + 0.15 * soc.clamp(0.0, 1.0))
                };
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                // Current enters `u` (+), leaves `v` (-).
                stamp_current(&mut base_rhs, v, u, e * g, gnd);
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: e,
                    r_int: r,
                    cond: g,
                    i_source: e * g,
                    diode_idx: None,
                });
            }
            CircuitCompKind::SolarPanel {
                v_oc,
                i_sc,
                irradiance,
            } => {
                let eff_light = (*irradiance + workspace_light).clamp(0.0, 2.0);
                let iph = (i_sc * eff_light).max(0.0);
                let r_shunt = 400.0;
                stamp_resistor(&mut base_g, n, u, v, 1.0 / r_shunt, gnd);
                stamp_current(&mut base_rhs, v, u, iph, gnd);
                let diode_idx = diodes.len();
                diodes.push(NonlinearDiode {
                    u,
                    v,
                    v_fwd: v_oc.max(0.5),
                    g_on: 40.0,
                    i_photo: iph,
                });
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: *v_oc,
                    r_int: r_shunt,
                    cond: 1.0 / r_shunt,
                    i_source: iph,
                    diode_idx: Some(diode_idx),
                });
            }
            CircuitCompKind::Dynamo {
                k_emf,
                r_internal,
                manual_omega,
            } => {
                let ext = external_inputs.get(&comp.id).copied().unwrap_or_default();
                let omega = if ext.linked { ext.omega } else { *manual_omega };
                let e = ext.ext_voltage.unwrap_or_else(|| *k_emf * omega.abs());
                let r = ext.ext_resistance.unwrap_or(*r_internal).max(0.08);
                let g = 1.0 / r;
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                stamp_current(&mut base_rhs, v, u, e * g, gnd);
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: e,
                    r_int: r,
                    cond: g,
                    i_source: e * g,
                    diode_idx: None,
                });
            }
            CircuitCompKind::PortInput { mode, k_scale, .. } => {
                let ext = external_inputs.get(&comp.id).copied().unwrap_or_default();
                match mode {
                    PortInputMode::Generator => {
                        let e = ext.ext_voltage.unwrap_or_else(|| *k_scale * ext.omega.abs());
                        let r = ext.ext_resistance.unwrap_or(0.35).max(0.08);
                        let g = 1.0 / r;
                        stamp_resistor(&mut base_g, n, u, v, g, gnd);
                        stamp_current(&mut base_rhs, v, u, e * g, gnd);
                        metas.push(SolvedCompMeta {
                            comp_idx,
                            u,
                            v,
                            v_oc: e,
                            r_int: r,
                            cond: g,
                            i_source: e * g,
                            diode_idx: None,
                        });
                    }
                    PortInputMode::LightSensor => {
                        let e = *k_scale * ext.light.clamp(0.0, 3.0);
                        let r = 0.4;
                        let g = 1.0 / r;
                        stamp_resistor(&mut base_g, n, u, v, g, gnd);
                        stamp_current(&mut base_rhs, v, u, e * g, gnd);
                        metas.push(SolvedCompMeta {
                            comp_idx,
                            u,
                            v,
                            v_oc: e,
                            r_int: r,
                            cond: g,
                            i_source: e * g,
                            diode_idx: None,
                        });
                    }
                    PortInputMode::SwitchGate => {
                        let g = if ext.trigger { 50.0 } else { 1e-7 };
                        stamp_resistor(&mut base_g, n, u, v, g, gnd);
                        metas.push(SolvedCompMeta {
                            comp_idx,
                            u,
                            v,
                            v_oc: 0.0,
                            r_int: 1.0 / g,
                            cond: g,
                            i_source: 0.0,
                            diode_idx: None,
                        });
                    }
                }
            }
            CircuitCompKind::Resistor { resistance } => {
                let r = resistance.max(0.05);
                let g = 1.0 / r;
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: 0.0,
                    r_int: r,
                    cond: g,
                    i_source: 0.0,
                    diode_idx: None,
                });
            }
            CircuitCompKind::Potentiometer { r_total, position } => {
                let r = (r_total * position.clamp(0.0, 1.0)).max(0.1);
                let g = 1.0 / r;
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: 0.0,
                    r_int: r,
                    cond: g,
                    i_source: 0.0,
                    diode_idx: None,
                });
            }
            CircuitCompKind::Capacitor {
                capacitance,
                voltage,
            } => {
                let c = capacitance.max(1e-6);
                let g = (c / dt).clamp(1e-6, 1e4);
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                let i_hist = g * *voltage;
                stamp_current(&mut base_rhs, v, u, i_hist, gnd);
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: *voltage,
                    r_int: 1.0 / g,
                    cond: g,
                    i_source: i_hist,
                    diode_idx: None,
                });
            }
            CircuitCompKind::Diode { v_forward } => {
                let diode_idx = diodes.len();
                diodes.push(NonlinearDiode {
                    u,
                    v,
                    v_fwd: v_forward.max(0.05),
                    g_on: 40.0,
                    i_photo: 0.0,
                });
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: *v_forward,
                    r_int: 1.0 / 40.0,
                    cond: 1e-7,
                    i_source: 0.0,
                    diode_idx: Some(diode_idx),
                });
            }
            CircuitCompKind::Switch { closed } => {
                let g = if *closed { 50.0 } else { 1e-7 };
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: 0.0,
                    r_int: 1.0 / g,
                    cond: g,
                    i_source: 0.0,
                    diode_idx: None,
                });
            }
            CircuitCompKind::Lamp { resistance } => {
                let r = resistance.max(0.2);
                let g = 1.0 / r;
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: 0.0,
                    r_int: r,
                    cond: g,
                    i_source: 0.0,
                    diode_idx: None,
                });
            }
            CircuitCompKind::PortOutput { test_load_ohms, .. } => {
                let (r, e_back) = if let Some(ext) = external_loads.get(&comp.id) {
                    (ext.resistance.max(0.05), ext.back_emf)
                } else if *test_load_ohms > 0.0 {
                    (test_load_ohms.max(0.05), 0.0)
                } else {
                    (1e6, 0.0)
                };
                let g = 1.0 / r;
                stamp_resistor(&mut base_g, n, u, v, g, gnd);
                if e_back.abs() > 1e-9 {
                    // Back-EMF opposes forward voltage (u -> v).
                    stamp_current(&mut base_rhs, v, u, e_back * g, gnd);
                }
                metas.push(SolvedCompMeta {
                    comp_idx,
                    u,
                    v,
                    v_oc: e_back,
                    r_int: r,
                    cond: g,
                    i_source: e_back * g,
                    diode_idx: None,
                });
            }
            CircuitCompKind::Ground => {}
        }
    }

    // 2. Solve linear + damped nonlinear diode iterations (Newton / state switching).
    let max_iters = if diodes.is_empty() { 1 } else { 10 };
    let mut node_v = vec![0.0_f64; n];
    let mut diode_on = vec![false; diodes.len()];

    for _iter in 0..max_iters {
        let mut g_mat = base_g.clone();
        let mut rhs = base_rhs.clone();
        // Reference equation v[gnd] = 0.
        g_mat[gnd * n + gnd] = 1.0;
        rhs[gnd] = 0.0;

        for (di, d) in diodes.iter().enumerate() {
            if diode_on[di] {
                stamp_resistor(&mut g_mat, n, d.u, d.v, d.g_on, gnd);
                // When diode clamp conducts, holds V_u - V_v ~= v_fwd.
                stamp_current(&mut rhs, d.v, d.u, d.v_fwd * d.g_on, gnd);
            } else {
                stamp_resistor(&mut g_mat, n, d.u, d.v, 1e-7, gnd);
            }
        }

        let next_v = solve_dense_linear(n, &mut g_mat, &mut rhs);
        let mut changed = false;
        for (di, d) in diodes.iter().enumerate() {
            let vd = next_v[d.u] - next_v[d.v];
            let should_conduct = if diode_on[di] {
                // Keep conducting only while net forward current flows (`vd > v_fwd - 0.02`).
                vd > d.v_fwd - 0.02
            } else {
                vd > d.v_fwd + 0.01
            };
            if should_conduct != diode_on[di] {
                diode_on[di] = should_conduct;
                changed = true;
            }
        }
        node_v = next_v;
        if !changed {
            break;
        }
    }

    // 3. Extract telemetry and advance stateful components (Capacitor, Battery SOC).
    let mut tel = CircuitEvalTelemetry::default();
    for (idx, &(px, py)) in points.iter().enumerate() {
        tel.node_voltages.insert((px, py), node_v[idx]);
    }
    for &(wid, u, v) in &segments {
        let i_seg = (node_v[u] - node_v[v]) * G_WIRE;
        // Record strongest/signed segment current per wire id cleanly.
        tel.wire_currents
            .entry(wid)
            .and_modify(|prev| {
                if i_seg.abs() > prev.abs() {
                    *prev = i_seg;
                }
            })
            .or_insert(i_seg);
    }

    let mut total_out_power = 0.0;
    for meta in metas {
        let comp = &mut schematic.components[meta.comp_idx];
        let v_drop = node_v[meta.u] - node_v[meta.v];
        let current = match &comp.kind {
            CircuitCompKind::Battery { .. }
            | CircuitCompKind::Dynamo { .. }
            | CircuitCompKind::PortInput {
                mode: PortInputMode::Generator | PortInputMode::LightSensor,
                ..
            } => {
                // Delivered current out of positive terminal `u`.
                (meta.v_oc - v_drop) / meta.r_int.max(1e-4)
            }
            CircuitCompKind::SolarPanel { .. } => {
                let di = meta.diode_idx.unwrap();
                let d_clamp = if diode_on[di] {
                    ((v_drop - diodes[di].v_fwd) * diodes[di].g_on).max(0.0)
                } else {
                    0.0
                };
                diodes[di].i_photo - v_drop / meta.r_int - d_clamp
            }
            CircuitCompKind::Diode { .. } => {
                let di = meta.diode_idx.unwrap();
                if diode_on[di] {
                    (v_drop - diodes[di].v_fwd) * diodes[di].g_on
                } else {
                    v_drop * 1e-7
                }
            }
            CircuitCompKind::PortOutput { .. } => (v_drop - meta.v_oc) * meta.cond,
            _ => v_drop * meta.cond - meta.i_source,
        };
        let power = (v_drop * current).abs();
        tel.comp_readings
            .insert(comp.id, (v_drop, current, power));

        match &mut comp.kind {
            CircuitCompKind::Capacitor { voltage, .. } => {
                *voltage = v_drop;
            }
            CircuitCompKind::Battery {
                capacity_wh, soc, ..
            } => {
                let cap_j = capacity_wh.max(0.1) * 3600.0;
                // Positive `current` discharges battery; negative `current` charges battery!
                let d_soc = -(v_drop * current * dt) / cap_j;
                *soc = (*soc + d_soc).clamp(0.0, 1.0);
            }
            CircuitCompKind::Dynamo { .. } => {
                tel.inputs.push(CircuitPortReading {
                    comp_id: comp.id,
                    port_name: comp.label.clone(),
                    voltage: v_drop,
                    current,
                    power,
                });
            }
            CircuitCompKind::PortInput { port_name, .. } => {
                tel.inputs.push(CircuitPortReading {
                    comp_id: comp.id,
                    port_name: port_name.clone(),
                    voltage: v_drop,
                    current,
                    power,
                });
            }
            CircuitCompKind::PortOutput { port_name, .. } => {
                total_out_power += power;
                tel.outputs.push(CircuitPortReading {
                    comp_id: comp.id,
                    port_name: port_name.clone(),
                    voltage: v_drop,
                    current,
                    power,
                });
            }
            CircuitCompKind::Lamp { .. } => {
                total_out_power += power;
            }
            _ => {}
        }
    }
    tel.total_power_w = total_out_power;
    tel
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn voltage_divider_matches_ohms_law_accurately() {
        let mut s = CircuitSchematic::empty("Divider");
        let bat = s.add_component(
            CircuitCompKind::Battery {
                voltage: 12.0,
                r_internal: 0.2,
                capacity_wh: 100.0,
                soc: 1.0,
            },
            -2,
            0,
            1,
        );
        let r1 = s.add_component(CircuitCompKind::Resistor { resistance: 4.0 }, 0, -1, 0);
        let r2 = s.add_component(CircuitCompKind::Resistor { resistance: 7.8 }, 2, 0, 1);
        s.add_component(CircuitCompKind::Ground, -2, 1, 0);
        s.add_wire(-2, -1, -1, -1);
        s.add_wire(1, -1, 2, -1);
        s.add_wire(2, 1, -2, 1);

        let tel = solve_schematic(&mut s, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        // R_total = 0.2 + 4.0 + 7.8 = 12.0 Ω (plus ~0.006 Ω wires) -> I ~= 1.00 A, V_r2 ~= 7.80 V.
        let (_, i_bat, _) = tel.comp_readings[&bat];
        let (v_r1, _, _) = tel.comp_readings[&r1];
        let (v_r2, _, _) = tel.comp_readings[&r2];
        assert!((i_bat - 1.0).abs() < 0.02, "expected 1.0 A, got {i_bat:.4}");
        assert!((v_r1 - 4.0).abs() < 0.05, "expected 4.0 V, got {v_r1:.4}");
        assert!((v_r2 - 7.8).abs() < 0.05, "expected 7.8 V, got {v_r2:.4}");
    }

    #[test]
    fn solar_diode_charger_charges_when_lit_and_blocks_reverse_when_dark() {
        let mut s = CircuitSchematic::from_template(CircuitTemplate::SolarCharger);
        let bat_id = s
            .components
            .iter()
            .find(|c| matches!(c.kind, CircuitCompKind::Battery { .. }))
            .unwrap()
            .id;

        // Turn off output load and lamp effect? Leave lamp on — solar (14.5V) still exceeds battery + 0.7V!
        if let Some(sw) = s
            .components
            .iter_mut()
            .find(|c| matches!(c.kind, CircuitCompKind::Switch { .. }))
        {
            sw.kind = CircuitCompKind::Switch { closed: false };
        }
        // Check initial SOC increases in bright sunlight.
        let soc0 = match s.components.iter().find(|c| c.id == bat_id).unwrap().kind {
            CircuitCompKind::Battery { soc, .. } => soc,
            _ => unreachable!(),
        };
        for _ in 0..30 {
            solve_schematic(&mut s, &HashMap::new(), &HashMap::new(), 0.1);
        }
        let soc_lit = match s.components.iter().find(|c| c.id == bat_id).unwrap().kind {
            CircuitCompKind::Battery { soc, .. } => soc,
            _ => unreachable!(),
        };
        assert!(soc_lit > soc0, "lit solar panel must charge battery: {soc0} -> {soc_lit}");

        // Now turn sunlight off -> Diode must block reverse discharge into solar panel.
        for c in &mut s.components {
            if let CircuitCompKind::SolarPanel { irradiance, .. } = &mut c.kind {
                *irradiance = 0.0;
            }
        }
        let diode_id = s
            .components
            .iter()
            .find(|c| matches!(c.kind, CircuitCompKind::Diode { .. }))
            .unwrap()
            .id;
        let tel = solve_schematic(&mut s, &HashMap::new(), &HashMap::new(), 0.1);
        let (_, i_diode, _) = tel.comp_readings[&diode_id];
        assert!(
            i_diode.abs() < 1e-4,
            "reverse-biased diode should block dark solar leakage: i={i_diode:.6}"
        );
    }

    #[test]
    fn capacitor_charges_toward_battery_voltage_over_time() {
        let mut s = CircuitSchematic::empty("RC");
        s.add_component(
            CircuitCompKind::Battery {
                voltage: 10.0,
                r_internal: 0.2,
                capacity_wh: 50.0,
                soc: 1.0,
            },
            -2,
            0,
            1,
        );
        s.add_component(CircuitCompKind::Resistor { resistance: 9.8 }, 0, -1, 0);
        let cap = s.add_component(
            CircuitCompKind::Capacitor {
                capacitance: 0.05,
                voltage: 0.0,
            },
            2,
            0,
            1,
        );
        s.add_component(CircuitCompKind::Ground, -2, 1, 0);
        s.add_wire(-2, -1, -1, -1);
        s.add_wire(1, -1, 2, -1);
        s.add_wire(2, 1, -2, 1);

        // tau = R * C = 10 * 0.05 = 0.5s. After 1.5s (~3*tau), V_c should exceed 9.2V!
        for _ in 0..90 {
            solve_schematic(&mut s, &HashMap::new(), &HashMap::new(), 1.0 / 60.0);
        }
        let v_cap = match s.components.iter().find(|c| c.id == cap).unwrap().kind {
            CircuitCompKind::Capacitor { voltage, .. } => voltage,
            _ => unreachable!(),
        };
        assert!(v_cap > 9.2 && v_cap < 10.0, "expected RC charge ~9.5V, got {v_cap:.3}");
    }
}
