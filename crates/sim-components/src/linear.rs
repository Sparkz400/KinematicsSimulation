//! The machine's mechanics as a linear model around a pose at rest: x' = A x + B u, y = C x + D u, for MATLAB, Python and
//! whoever designs a controller with them (`sim-cli linearise`).
//!
//! u are the motors' torques (N m, or N of a linear motor) on top of those that hold the machine there, x the machine's own
//! states less those at rest, y each motor's angle and speed and each tool axis' place and rate, less those at rest. A, B
//! and C are central differences of the equations the simulation solves (`shapes::linearised`); the torque acts on no
//! output at once, so D is zero. States joined to no other are left out.
//!
//! Friction has two faces at rest. `Friction::Stuck`: the contacts hold, each a stiff spring (its bristles) and damper:
//! right for motions of micrometres. `Friction::None`: the config's friction switches are off, and with them what a motor's
//! poles and a gear's teeth do from place to place (`PASSING`): right for a machine that moves, where friction is a load
//! and no spring. Either way a drive train's play is closed (`CLOSED`).
//!
//! Only the mechanics: the drives are sampled and delayed, so that a continuous model of the closed loop would promise too
//! much. Their gains and cycles come along as numbers (`Drive`).

use crate::shapes::{C as Complex, abs, div, linearised, mul, sub};
use sim_core::{Config, ConfigError, Machine, MachineEntry, Translations};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Friction {
    Stuck,
    None,
}

impl Friction {
    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "stuck" => Some(Self::Stuck),
            "none" => Some(Self::None),
            _ => None,
        }
    }

    /// The key of the sentence on it.
    pub fn key(self) -> &'static str {
        match self {
            Self::Stuck => "linear-friction-stuck",
            Self::None => "linear-friction-none",
        }
    }
}

/// Play in the drive train: at rest without load the motor stands in the middle of it, joined to nothing. The model is of
/// the flanks in contact.
const CLOSED: [&str; 3] = ["gearbox_backlash", "gearbox_lost_motion", "amplifier_backlash"];
/// What changes with the motor's angle or resists its start, beside the friction: at rest a spring, in motion a ripple.
const PASSING: [&str; 8] = [
    "torque_ripple",
    "detent_torque",
    "tooth_meshing",
    "gearbox_drag",
    "motor_stiction",
    "slide_presliding",
    "film_friction",
    "gearbox_efficiency",
];

/// The controller of one motor in the numbers a model of the closed loop needs.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    pub motor: &'static str,
    /// Position gain (1/s), speed gain (N m s/rad), integral gain (N m/rad).
    pub kv: f64,
    pub kp: f64,
    pub ki: f64,
    /// How often the speed loop and the position loop run, s.
    pub velocity_cycle: f64,
    pub position_cycle: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Linear {
    pub pose: Vec<f64>,
    pub friction: Friction,
    /// Row after row: states x states, states x motors, outputs x states, outputs x motors.
    pub a: Vec<f64>,
    pub b: Vec<f64>,
    pub c: Vec<f64>,
    pub d: Vec<f64>,
    pub states: Vec<String>,
    pub inputs: Vec<String>,
    pub outputs: Vec<String>,
    pub drives: Vec<Drive>,
}

/// What the outputs are at the state `s`: per motor its angle, then its speed, then the tool's places, then its rates.
fn read(machine: &dyn Machine, s: &[f64]) -> Vec<f64> {
    let (motors, axes) = (machine.motors().len(), machine.axes().len());
    let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
    machine.motor_state(s, &mut angle, &mut speed);
    let (mut place, mut rate) = (vec![0.0; axes], vec![0.0; axes]);
    machine.tool_state(s, &mut place, &mut rate);
    [angle, speed, place, rate].concat()
}

fn switch_off(cfg: &mut Config, friction: Friction) -> Result<(), ConfigError> {
    let switches = switches(cfg)?;
    let off = |name: &str| {
        CLOSED.contains(&name) || friction == Friction::None && (name.ends_with("friction") || PASSING.contains(&name))
    };
    for name in switches.iter().filter(|n| off(n)) {
        cfg.set(&format!("effects.{name}"), false.into())?;
    }
    Ok(())
}

/// The switches of `cfg`'s effects.
pub(crate) fn switches(cfg: &Config) -> Result<Vec<String>, ConfigError> {
    Ok(cfg.get("effects")?.as_table().into_iter().flat_map(|t| t.keys().cloned()).collect())
}

/// `cfg` for a measurement of a machine in motion at rest: no friction to hold it, no play to stand in.
pub(crate) fn in_motion(cfg: &Config) -> Result<Config, ConfigError> {
    let mut cfg = cfg.clone();
    switch_off(&mut cfg, Friction::None)?;
    Ok(cfg)
}

/// The linear model of `cfg`'s machine at `pose` (`None`: its start pose).
pub fn linearise(
    entry: &MachineEntry,
    cfg: &Config,
    pose: Option<&[f64]>,
    friction: Friction,
) -> Result<Linear, ConfigError> {
    crate::analysis::heavy("linearise");
    let mut cfg = crate::catalog::resolve(entry, cfg)?;
    switch_off(&mut cfg, friction)?;
    let machine = (entry.build)(&cfg)?;
    let machine = machine.as_ref();
    let pose = match pose {
        Some(p) => p.to_vec(),
        None => cfg.f64s("start.pose")?,
    };
    let refused = pose.len() != machine.axes().len()
        || pose.iter().zip(machine.axes()).any(|(p, a)| !(a.min..=a.max).contains(p))
        || machine.unreachable(&pose, 0.0).is_some();
    if refused {
        return Err(ConfigError::Invalid("pose".into()));
    }
    let (rest, mut a) = linearised(machine, &pose);
    let (mut n, m) = (rest.len(), machine.motors().len());
    // The torques that hold it, and the derivatives with one of them a little up and a little down.
    let (mut state, mut torque) = (Vec::new(), vec![0.0; m]);
    machine.equilibrium(&pose, &mut state, &mut torque);
    let mut b = vec![0.0; n * m];
    let (mut up, mut down) = (vec![0.0; n], vec![0.0; n]);
    for j in 0..m {
        let (at, h) = (torque[j], 1e-4 * torque[j].abs().max(1.0));
        torque[j] = at + h;
        machine.derivatives(&rest, &torque, &mut up);
        torque[j] = at - h;
        machine.derivatives(&rest, &torque, &mut down);
        torque[j] = at;
        (0..n).for_each(|i| b[i * m + j] = (up[i] - down[i]) / (2.0 * h));
    }
    let count = read(machine, &rest).len();
    let mut c = vec![0.0; count * n];
    let mut names = Vec::new();
    let named = |of: &str, id: &str, what: &str| format!("{of}.{id}.{what}");
    let motors = |what: &'static str| machine.motors().iter().map(move |i| named("motor", i.id, what));
    let axes = |what: &'static str| machine.axes().iter().map(move |i| named("tool", i.id, what));
    let outputs: Vec<String> =
        motors("angle").chain(motors("speed")).chain(axes("place")).chain(axes("rate")).collect();
    for j in 0..n {
        let h = 1e-6 * rest[j].abs().max(1.0);
        state.clone_from(&rest);
        state[j] = rest[j] + h;
        let up = read(machine, &state);
        state[j] = rest[j] - h;
        let down = read(machine, &state);
        (0..count).for_each(|i| c[i * n + j] = (up[i] - down[i]) / (2.0 * h));
        // A state is called by the first output it moves; one inside the machine by its place in the state.
        let moves = (0..count).find(|&i| c[i * n + j].abs() > 1e-9);
        let name = moves.map_or(format!("inner.{}", j + 1), |i| outputs[i].clone());
        let twice = names.iter().filter(|o: &&String| **o == name || o.starts_with(&format!("{name}_"))).count();
        names.push(if twice == 0 { name } else { format!("{name}_{}", twice + 1) });
    }
    if let Some(small) = crate::coupling::Small::new(&cfg, machine, &pose, friction)? {
        (a, b, c) = joined(&small, [&a, &b, &c], [n, m, count]);
        n += small.names.len();
        names.extend(small.names);
    }
    let used: Vec<usize> = (0..n)
        .filter(|&j| {
            let row = (0..n).any(|k| k != j && a[j * n + k] != 0.0) || (0..m).any(|k| b[j * m + k] != 0.0);
            let column = (0..n).any(|k| k != j && a[k * n + j] != 0.0) || (0..count).any(|k| c[k * n + j] != 0.0);
            row || column
        })
        .collect();
    let motor_params = machine.motors().iter().map(|i| {
        let own = crate::catalog::motor_config(&cfg, i.id)?;
        let p = crate::drive::DriveParams::from_config(&own, 1.0, 1.0)?;
        Ok(Drive {
            motor: i.id,
            kv: p.kv,
            kp: p.kp,
            ki: p.ki,
            velocity_cycle: own.positive("drive.velocity_cycle_s")?,
            position_cycle: own.positive("drive.position_cycle_s")?,
        })
    });
    Ok(Linear {
        drives: motor_params.collect::<Result<_, ConfigError>>()?,
        a: used.iter().flat_map(|&i| used.iter().map(move |&j| (i, j))).map(|(i, j)| a[i * n + j]).collect(),
        b: used.iter().flat_map(|&i| b[i * m..(i + 1) * m].to_vec()).collect(),
        c: (0..count).flat_map(|i| used.iter().map(move |&j| (i, j))).map(|(i, j)| c[i * n + j]).collect(),
        d: vec![0.0; count * m],
        states: used.iter().map(|&j| names[j].clone()).collect(),
        inputs: machine.motors().iter().map(|i| named("motor", i.id, "torque")).collect(),
        outputs,
        pose,
        friction,
    })
}

/// The machine's A, B and C (`n` states, `m` motors, `count` outputs) with its attachments' states behind its own: they
/// see the motors' angles and speeds, the first 2 `m` rows of C, and put a torque on the motors, which goes in as B's.
fn joined(
    small: &crate::coupling::Small,
    [a, b, c]: [&[f64]; 3],
    [n, m, count]: [usize; 3],
) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let k = small.names.len();
    let whole = n + k;
    // A row over the attachments' states and the shafts, as one over all states.
    let spread = |row: &[f64]| -> Vec<f64> {
        let shafts = |j: usize| (0..2 * m).map(|s| row[k + s] * c[s * n + j]).sum::<f64>();
        (0..n).map(shafts).chain(row[..k].iter().copied()).collect()
    };
    let torque: Vec<Vec<f64>> = small.torque.iter().map(|row| spread(row)).collect();
    let mut joint = Vec::with_capacity(whole * whole);
    for i in 0..n {
        joint.extend((0..whole).map(|j| {
            let own = if j < n { a[i * n + j] } else { 0.0 };
            own + (0..m).map(|s| b[i * m + s] * torque[s][j]).sum::<f64>()
        }));
    }
    small.rates.iter().for_each(|row| joint.extend(spread(row)));
    let inputs = [b, &vec![0.0; k * m]].concat();
    let outputs = (0..count).flat_map(|i| (0..whole).map(move |j| if j < n { c[i * n + j] } else { 0.0 })).collect();
    (joint, inputs, outputs)
}

/// The x of A x = B, B's columns behind A's in `rows`, by Gauss with pivots; `None` for a singular A.
pub(crate) fn solve(mut rows: Vec<Vec<Complex>>) -> Option<Vec<Vec<Complex>>> {
    let (n, width) = (rows.len(), rows.first()?.len());
    for k in 0..n {
        let p = (k..n).max_by(|&i, &j| abs(rows[i][k]).total_cmp(&abs(rows[j][k])))?;
        rows.swap(k, p);
        if abs(rows[k][k]) == 0.0 {
            return None;
        }
        for i in (0..n).filter(|&i| i != k) {
            let f = div(rows[i][k], rows[k][k]);
            for j in k..width {
                rows[i][j] = sub(rows[i][j], mul(f, rows[k][j]));
            }
        }
    }
    Some((0..n).map(|k| rows[k][n..].iter().map(|b| div(*b, rows[k][k])).collect()).collect())
}

/// An id as it may stand in a script: a machine file's ids are its writer's text, and a line break or a quote in one would
/// end the comment or the string it stands in.
fn plain(id: &str) -> String {
    id.chars().map(|c| if c.is_alphanumeric() || "_-.".contains(c) { c } else { '-' }).collect()
}

impl Linear {
    /// The response of output `output` to input `input` at `hz`: C (jw I - A)^-1 B + D as [re, im]. `None` where the
    /// model has a pole there.
    pub fn response(&self, output: usize, input: usize, hz: f64) -> Option<Complex> {
        let (n, m) = (self.states.len(), self.inputs.len());
        let w = std::f64::consts::TAU * hz;
        let rows: Vec<Vec<Complex>> = (0..n)
            .map(|i| {
                let own = |j: usize| [-self.a[i * n + j], if i == j { w } else { 0.0 }];
                (0..n).map(own).chain([[self.b[i * m + input], 0.0]]).collect()
            })
            .collect();
        let x = solve(rows)?;
        Some((0..n).fold([self.d[output * m + input], 0.0], |sum, k| {
            let part = mul([self.c[output * n + k], 0.0], x[k][0]);
            [sum[0] + part[0], sum[1] + part[1]]
        }))
    }

    /// What the file's head says, a line each.
    fn head(&self, machine: &str, tr: &Translations) -> Vec<String> {
        let pose = self.pose.iter().map(f64::to_string).collect::<Vec<_>>().join(", ");
        vec![
            format!("{}, [{pose}]", plain(machine)),
            tr.tr(self.friction.key()).to_string(),
            tr.tr("linear-what").to_string(),
            tr.tr("linear-drives").to_string(),
            format!("sim-cli {}", env!("CARGO_PKG_VERSION")),
        ]
    }

    /// The matrices by name with their widths.
    fn matrices(&self) -> [(&'static str, &[f64], usize); 4] {
        let (n, m) = (self.states.len(), self.inputs.len());
        [("A", &self.a, n), ("B", &self.b, m), ("C", &self.c, n), ("D", &self.d, m)]
    }

    /// The file for `path` by its ending: .m for MATLAB, .py for Python; `None` for any other.
    pub fn file(&self, path: &str, machine: &str, tr: &Translations) -> Option<String> {
        match std::path::Path::new(path).extension()?.to_str()? {
            "m" => Some(self.matlab(machine, tr)),
            "py" => Some(self.python(machine, tr)),
            _ => None,
        }
    }

    /// A MATLAB (or Octave) script that makes the matrices, the names, the drives' numbers, and `sys` where there is the
    /// Control System Toolbox.
    pub fn matlab(&self, machine: &str, tr: &Translations) -> String {
        let mut out: String = self.head(machine, tr).iter().map(|l| format!("% {l}\n")).collect();
        for (name, values, width) in self.matrices() {
            let rows = values.chunks(width).map(|r| r.iter().map(|x| format!("{x:e}")).collect::<Vec<_>>().join(" "));
            out += &format!("{name} = [\n  {}\n];\n", rows.collect::<Vec<_>>().join("\n  "));
        }
        for (name, names) in [("states", &self.states), ("inputs", &self.inputs), ("outputs", &self.outputs)] {
            out += &format!("{name} = {{'{}'}};\n", names.iter().map(|n| plain(n)).collect::<Vec<_>>().join("', '"));
        }
        for (i, d) in self.drives.iter().enumerate() {
            out += &format!(
                "drives({}) = struct('motor', '{}', 'kv', {:e}, 'kp', {:e}, 'ki', {:e}, 'velocity_cycle', {:e}, 'position_cycle', {:e});\n",
                i + 1,
                plain(d.motor),
                d.kv,
                d.kp,
                d.ki,
                d.velocity_cycle,
                d.position_cycle
            );
        }
        out + "if exist('ss')\n  sys = ss(A, B, C, D, 'StateName', states, 'InputName', inputs, 'OutputName', outputs);\nend\n"
    }

    /// The same as a Python module with NumPy arrays.
    pub fn python(&self, machine: &str, tr: &Translations) -> String {
        let mut out: String = self.head(machine, tr).iter().map(|l| format!("# {l}\n")).collect();
        out += "import numpy as np\n\n";
        for (name, values, width) in self.matrices() {
            let rows = values.chunks(width).map(|r| r.iter().map(|x| format!("{x:e}")).collect::<Vec<_>>().join(", "));
            out += &format!("{name} = np.array([\n    [{}],\n])\n", rows.collect::<Vec<_>>().join("],\n    ["));
        }
        for (name, names) in [("states", &self.states), ("inputs", &self.inputs), ("outputs", &self.outputs)] {
            out += &format!("{name} = {:?}\n", names.iter().map(|n| plain(n)).collect::<Vec<_>>());
        }
        out += "drives = [\n";
        for d in &self.drives {
            out += &format!(
                "    dict(motor={:?}, kv={:e}, kp={:e}, ki={:e}, velocity_cycle={:e}, position_cycle={:e}),\n",
                plain(d.motor),
                d.kv,
                d.kp,
                d.ki,
                d.velocity_cycle,
                d.position_cycle
            );
        }
        out + "]\n"
    }
}
