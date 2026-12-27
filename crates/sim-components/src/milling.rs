//! Milling: the cutting force, the spindle's torque and power, and the depth of cut from which the cut chatters.
//!
//! x is the feed's direction, y across it, both in the plane of the cut; the angle of a tooth counts from y, so that its
//! chip is c sin(phi) thick at the feed c per tooth. Up milling enters at 0, down milling leaves at pi.
//!
//! - **Force** per tooth on a chip of the width b and thickness h: tangential kt b h + kte b, radial kr b h + kre b (Altintas),
//!   or Kienzle's kc1.1 b h^(1 - m) for each. The means and peaks are taken over a turn, the flutes' helix included.
//! - **Chatter**, two ways that share nothing but the equations of motion. `Cut::limit` solves the characteristic
//!   equation with the cutting coefficients averaged over a turn (Altintas and Budak, CIRP Annals 44 (1995) 357): quick,
//!   and good for any measured response, but blind to the period-doubling chatter of a narrow cut, whose teeth are out of
//!   it most of the time. `Cut::limit_in_time` integrates the vibration with the chip that the last tooth left, tooth by
//!   tooth with their entry and exit, and finds the depth at which it neither grows nor fades: right for narrow cuts too,
//!   with modes alone.
//!
//! Outside the model: the flutes' helix in the stability, what the flank rubs on the wave (process damping, which raises the
//! limit at low speed), and the change of the spindle's modes with its speed. No material's value is filled in.

use crate::shapes::{C, abs, div, mul, sub};
use sim_core::{Config, ConfigError, MachineEntry};
use std::f64::consts::{PI, TAU};

type Checked<T> = Result<T, String>;

/// What a chip's thickness h and width b take, in one direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Law {
    /// `cutting` b h + `edge` b: N/m², N/m.
    Linear { cutting: f64, edge: f64 },
    /// `k11` b h (h / 1 mm)^-`m`: Kienzle's specific force at a chip of 1 mm x 1 mm, N/m².
    Kienzle { k11: f64, m: f64 },
}

impl Law {
    /// The force per width, N/m, on a chip `h` (m) thick.
    fn per_width(self, h: f64) -> f64 {
        match self {
            _ if h <= 0.0 => 0.0,
            Self::Linear { cutting, edge } => cutting * h + edge,
            Self::Kienzle { k11, m } => k11 * h * (h / 1e-3).powf(-m),
        }
    }

    /// How much it rises with the thickness there, N/m²: what a vibration meets.
    fn slope(self, h: f64) -> f64 {
        match self {
            Self::Linear { cutting, .. } => cutting,
            Self::Kienzle { k11, m } => (1.0 - m) * k11 * (h / 1e-3).powf(-m),
        }
    }
}

/// A mode of the tool's tip in one direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mode {
    pub hz: f64,
    pub damping: f64,
    pub stiffness: f64,
}

/// How the tip gives way in one direction: its modes, and what was measured or worked out over the frequency
/// (hz, m/N), rising. The two add.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Tip {
    pub modes: Vec<Mode>,
    pub table: Vec<(f64, C)>,
}

impl Tip {
    fn at(&self, hz: f64) -> C {
        let mut sum = [0.0; 2];
        for m in &self.modes {
            let r = hz / m.hz;
            let g = div([1.0 / m.stiffness, 0.0], [1.0 - r * r, 2.0 * m.damping * r]);
            sum = [sum[0] + g[0], sum[1] + g[1]];
        }
        if let (Some(first), Some(last)) = (self.table.first(), self.table.last()) {
            let i = self.table.partition_point(|(f, _)| *f < hz);
            let g = if i == 0 {
                first.1
            } else if i == self.table.len() {
                last.1
            } else {
                let ((f0, a), (f1, b)) = (self.table[i - 1], self.table[i]);
                let w = (hz - f0) / (f1 - f0);
                [a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1])]
            };
            sum = [sum[0] + g[0], sum[1] + g[1]];
        }
        sum
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Cut {
    pub teeth: usize,
    /// The tool's diameter, m, and its flutes' helix, rad.
    pub diameter: f64,
    pub helix: f64,
    /// Where a tooth enters and leaves, rad.
    pub entry: f64,
    pub exit: f64,
    /// m, m per tooth, 1/min.
    pub depth: f64,
    pub feed: f64,
    pub rpm: f64,
    pub tangential: Law,
    pub radial: Law,
    /// The tip along the feed and across it.
    pub tip: [Tip; 2],
}

/// What the cut takes with a tool that does not vibrate: N, N m, W, m³/s. The forces are those on the tool.
#[derive(Debug, Clone, PartialEq)]
pub struct Load {
    pub mean_force: [f64; 2],
    pub peak_force: f64,
    pub mean_torque: f64,
    pub peak_torque: f64,
    pub power: f64,
    pub removal: f64,
}

/// The least depth that chatters at a speed, m, and how fast it vibrates there, Hz.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limit {
    pub depth: f64,
    pub hz: f64,
}

fn angles(from: f64, to: f64, n: usize) -> impl Iterator<Item = f64> {
    (0..n).map(move |i| from + (to - from) * (i as f64 + 0.5) / n as f64)
}

impl Cut {
    /// The mean thickness of the chip over its arc, m.
    pub fn mean_chip(&self) -> f64 {
        self.feed * (self.entry.cos() - self.exit.cos()) / (self.exit - self.entry)
    }

    pub fn load(&self) -> Load {
        // A turn in steps of a quarter of a degree, the flutes in slices no wider than such a step.
        const TURN: usize = 1440;
        let lag = 2.0 * self.helix.tan() * self.depth / self.diameter;
        let slices = (lag / (TAU / TURN as f64)).ceil().max(1.0) as usize;
        let (mut mean, mut peak, mut torque, mut top) = ([0.0; 2], 0.0f64, 0.0, 0.0f64);
        for turn in angles(0.0, TAU, TURN) {
            let (mut f, mut t) = ([0.0; 2], 0.0);
            for tooth in 0..self.teeth {
                for behind in angles(0.0, lag, slices) {
                    let phi = (turn + TAU * tooth as f64 / self.teeth as f64 - behind).rem_euclid(TAU);
                    if phi < self.entry || phi > self.exit {
                        continue;
                    }
                    let (h, b) = (self.feed * phi.sin(), self.depth / slices as f64);
                    let (ft, fr) = (self.tangential.per_width(h) * b, self.radial.per_width(h) * b);
                    f[0] -= ft * phi.cos() + fr * phi.sin();
                    f[1] += ft * phi.sin() - fr * phi.cos();
                    t += ft * self.diameter / 2.0;
                }
            }
            mean = [mean[0] + f[0] / TURN as f64, mean[1] + f[1] / TURN as f64];
            torque += t / TURN as f64;
            peak = peak.max(f[0].hypot(f[1]));
            top = top.max(t);
        }
        // The engagement's width, from where the teeth enter and leave.
        let width = self.diameter / 2.0 * (self.entry.cos() - self.exit.cos());
        Load {
            mean_force: mean,
            peak_force: peak,
            mean_torque: torque,
            peak_torque: top,
            power: torque * self.rpm / 60.0 * TAU,
            removal: width * self.depth * self.feed * self.teeth as f64 * self.rpm / 60.0,
        }
    }

    /// The frequencies that can chatter: over the range of the tables, or from half the lowest mode to three times the
    /// highest; each table's own and each mode's width in twenty steps.
    fn frequencies(&self) -> Vec<f64> {
        let modes = || self.tip.iter().flat_map(|t| &t.modes);
        let tables: Vec<_> = self.tip.iter().filter(|t| !t.table.is_empty()).map(|t| &t.table).collect();
        let (mut low, mut high) = (0.0f64, f64::INFINITY);
        if tables.is_empty() {
            low = 0.5 * modes().map(|m| m.hz).fold(f64::INFINITY, f64::min);
            high = 3.0 * modes().map(|m| m.hz).fold(0.0, f64::max);
        }
        for t in &tables {
            (low, high) = (low.max(t[0].0), high.min(t[t.len() - 1].0));
        }
        let step = modes().map(|m| m.damping * m.hz / 10.0).fold(high - low, f64::min);
        let n = ((high - low) / step).ceil().max(1.0) as usize;
        let mut all: Vec<f64> = (0..=n).map(|i| low + (high - low) * i as f64 / n as f64).collect();
        all.extend(tables.iter().flat_map(|t| t.iter().map(|(f, _)| *f)).filter(|f| (low..=high).contains(f)));
        all.retain(|f| *f > 0.0);
        all.sort_by(f64::total_cmp);
        all.dedup();
        all
    }

    /// Per frequency and root of the characteristic equation the depth it chatters at (m; not above 0: never) and the
    /// phase between the waves of two teeth, as a share of a wave. No speed is in it.
    fn borders(&self) -> [Vec<(f64, f64, f64)>; 2] {
        let h = self.mean_chip();
        let (kt, kr) = (self.tangential.slope(h), self.radial.slope(h) / self.tangential.slope(h));
        let over = |f: &dyn Fn(f64) -> f64| 0.5 * (f(self.exit) - f(self.entry));
        let xx = over(&|p| (2.0 * p).cos() - 2.0 * kr * p + kr * (2.0 * p).sin());
        let xy = over(&|p| -(2.0 * p).sin() - 2.0 * p + kr * (2.0 * p).cos());
        let yx = over(&|p| -(2.0 * p).sin() + 2.0 * p + kr * (2.0 * p).cos());
        let yy = over(&|p| -(2.0 * p).cos() - 2.0 * kr * p - kr * (2.0 * p).sin());
        let mut out = [Vec::new(), Vec::new()];
        let mut before: Option<[C; 2]> = None;
        for hz in self.frequencies() {
            let (gx, gy) = (self.tip[0].at(hz), self.tip[1].at(hz));
            // 1 / L solves z² + a1 z + a0 = 0, which holds with one direction rigid (a0 = 0) as well.
            let both = mul(gx, gy);
            let a0 = [both[0] * (xx * yy - xy * yx), both[1] * (xx * yy - xy * yx)];
            let a1 = [xx * gx[0] + yy * gy[0], xx * gx[1] + yy * gy[1]];
            let root = root(sub(mul(a1, a1), [4.0 * a0[0], 4.0 * a0[1]]));
            let mut z = [
                [0.5 * (-a1[0] + root[0]), 0.5 * (-a1[1] + root[1])],
                [0.5 * (-a1[0] - root[0]), 0.5 * (-a1[1] - root[1])],
            ];
            // Each root goes on from its own value at the last frequency.
            if let Some(b) = before {
                let kept = abs(sub(z[0], b[0])) + abs(sub(z[1], b[1]));
                let crossed = abs(sub(z[0], b[1])) + abs(sub(z[1], b[0]));
                if crossed < kept {
                    z.swap(0, 1);
                }
            }
            before = Some(z);
            for (out, z) in out.iter_mut().zip(z) {
                // L = -(N / 4 pi) a kt (1 - e^(-i w T)): its real part gives the depth, its angle the phase w T.
                let l = if abs(z) > 0.0 { div([1.0, 0.0], z) } else { [f64::INFINITY, 0.0] };
                let k = l[1] / l[0];
                let depth = -TAU * l[0] / (self.teeth as f64 * kt) * (1.0 + k * k);
                out.push((hz, if depth.is_finite() { depth } else { 0.0 }, 0.5 - k.atan() / PI));
            }
        }
        out
    }

    /// The least depth that chatters at each of `speeds` (1/min) by the averaged coefficients. `None`: no depth does.
    pub fn limits(&self, speeds: &[f64]) -> Vec<Option<Limit>> {
        let borders = self.borders();
        let at = |rpm: &f64| {
            let tooth = 60.0 / (rpm * self.teeth as f64);
            let mut least: Option<Limit> = None;
            for pair in borders.iter().flat_map(|b| b.windows(2)) {
                let ((f0, a0, e0), (f1, a1, e1)) = (pair[0], pair[1]);
                if !(a0 > 0.0 && a1 > 0.0) {
                    continue;
                }
                // Whole waves between two teeth and the phase: a border at this speed where the rest passes a whole number.
                let (g0, step) = (f0 * tooth - e0, (f1 - f0) * tooth - (e1 - e0));
                let g1 = g0 + step - step.round();
                let whole = g0.max(g1).floor();
                if whole >= g0.min(g1) && g0 != g1 {
                    let w = (whole - g0) / (g1 - g0);
                    let found = Limit { depth: a0 + w * (a1 - a0), hz: f0 + w * (f1 - f0) };
                    if least.is_none_or(|l| found.depth < l.depth) {
                        least = Some(found);
                    }
                }
            }
            least
        };
        speeds.iter().map(at).collect()
    }

    /// The least depth that chatters at the cut's own speed by the averaged coefficients.
    pub fn limit(&self) -> Option<Limit> {
        self.limits(&[self.rpm])[0]
    }

    /// By what factor a small vibration grows from tooth to tooth at `depth` (below 1: it fades), integrated in time. `None`
    /// with a tip that is not all modes.
    pub fn growth(&self, depth: f64) -> Option<f64> {
        if self.tip.iter().any(|t| !t.table.is_empty()) || self.tip.iter().all(|t| t.modes.is_empty()) {
            return None;
        }
        let tooth = 60.0 / (self.rpm * self.teeth as f64);
        let highest = self.tip.iter().flat_map(|t| &t.modes).map(|m| m.hz).fold(0.0, f64::max);
        // Forty steps to the fastest vibration, a hundred to a tooth.
        let n = (40.0 * highest * tooth).ceil().max(100.0) as usize;
        let dt = tooth / n as f64;
        let h = self.mean_chip();
        let (kt, kr) = (self.tangential.slope(h) * depth, self.radial.slope(h) * depth);
        // The force on the tool per change of the chip along x and y, all teeth in the cut together, at every step.
        let pitch = TAU / self.teeth as f64;
        let cut: Vec<[f64; 4]> = angles(0.0, pitch, n)
            .map(|at| {
                let mut a = [0.0; 4];
                for phi in (0..self.teeth).map(|k| at + pitch * k as f64) {
                    if phi >= self.entry && phi <= self.exit {
                        let (s, c) = phi.sin_cos();
                        let (x, y) = (-kt * c - kr * s, kt * s - kr * c);
                        a = [a[0] + x * s, a[1] + x * c, a[2] + y * s, a[3] + y * c];
                    }
                }
                a
            })
            .collect();
        // Each mode over one step with the force held: its exact solution.
        struct Swing {
            axis: usize,
            step: [f64; 6],
            state: [f64; 2],
        }
        let mut swings = Vec::new();
        for (axis, m) in self.tip.iter().enumerate().flat_map(|(i, t)| t.modes.iter().map(move |m| (i, m))) {
            let w = TAU * m.hz;
            let (fade, wd) = (m.damping * w, w * (1.0 - m.damping * m.damping).sqrt());
            let ((s, c), e) = ((wd * dt).sin_cos(), (-fade * dt).exp());
            let (a, b) = (e * (c + fade / wd * s), e * s / wd);
            let (p, q) = (-e * w * w / wd * s, e * (c - fade / wd * s));
            swings.push(Swing {
                axis,
                step: [a, b, p, q, (1.0 - a) / m.stiffness, -p / m.stiffness],
                state: [1.0 / m.stiffness, 0.0],
            });
        }
        let mut last = vec![[0.0; 2]; n];
        // The first teeth sort out which vibration lasts; the growth is that over the ones after them.
        const SETTLE: usize = 150;
        const COUNT: usize = 100;
        let mut grown = 0.0;
        for period in 0..SETTLE + COUNT {
            let mut size = 0.0f64;
            for i in 0..n {
                let mut tip = [0.0; 2];
                // In the step's middle: a force from its start would lag, and lag feeds the vibration.
                swings.iter().for_each(|s| tip[s.axis] += s.state[0] + 0.5 * dt * s.state[1]);
                let d = [tip[0] - last[i][0], tip[1] - last[i][1]];
                let a = cut[i];
                let f = [a[0] * d[0] + a[1] * d[1], a[2] * d[0] + a[3] * d[1]];
                for s in &mut swings {
                    let ([x, v], [a, b, p, q, g, r]) = (s.state, s.step);
                    s.state = [a * x + b * v + g * f[s.axis], p * x + q * v + r * f[s.axis]];
                }
                last[i] = tip;
                size += tip[0] * tip[0] + tip[1] * tip[1];
            }
            // Scaled back to 1 after every tooth, so that nothing overflows or dies away.
            let size = size.sqrt();
            if size == 0.0 || !size.is_finite() {
                return Some(if size == 0.0 { 0.0 } else { f64::INFINITY });
            }
            last.iter_mut().for_each(|p| *p = [p[0] / size, p[1] / size]);
            swings.iter_mut().for_each(|s| s.state = [s.state[0] / size, s.state[1] / size]);
            if period >= SETTLE {
                grown += size.ln();
            }
        }
        Some((grown / COUNT as f64).exp())
    }

    /// The least depth, m, that chatters at the cut's speed by the integration in time, looked for up to `most`. `None`:
    /// none up to there, or a tip that is not all modes (`growth`).
    pub fn limit_in_time(&self, most: f64) -> Option<f64> {
        // Up in steps first: a narrow cut has stable depths above a band that chatters.
        const STEPS: usize = 40;
        let deep = |i: usize| most * i as f64 / STEPS as f64;
        let first = (1..=STEPS).find(|&i| self.growth(deep(i)).is_some_and(|g| g > 1.0))?;
        let (mut low, mut high) = (deep(first - 1), deep(first));
        for _ in 0..12 {
            let mid = 0.5 * (low + high);
            if self.growth(mid)? > 1.0 { high = mid } else { low = mid }
        }
        Some(high)
    }
}

/// The square root with a real part not below 0.
fn root(z: C) -> C {
    let r = abs(z);
    let re = (0.5 * (r + z[0])).max(0.0).sqrt();
    [re, (0.5 * (r - z[0])).max(0.0).sqrt().copysign(z[1])]
}

/// How a machine gives way at its tool along its axis `axis` under a force along it, at each of `hz`, m/N: at rest at its start pose, without friction, its drives' speed and position loops closed (continuous: no cycle's dead time).
pub fn machine_tip(entry: &MachineEntry, cfg: &Config, axis: &str, hz: &[f64]) -> Result<Vec<(f64, C)>, ConfigError> {
    let unknown = || ConfigError::Invalid(format!("{}: {axis}", entry.id));
    let linear = crate::linear::linearise(entry, cfg, None, crate::linear::Friction::None)?;
    let cfg = crate::linear::in_motion(&crate::catalog::resolve(entry, cfg)?)?;
    let mut machine = (entry.build)(&cfg)?;
    let k = machine.axes().iter().position(|a| a.id == axis).ok_or_else(unknown)?;
    let (rest, a) = crate::shapes::linearised(machine.as_ref(), &linear.pose);
    let (n, m, contacts) = (rest.len(), machine.motors().len(), machine.contact_axes());
    let (mut held, mut torque) = (Vec::new(), vec![0.0; m]);
    machine.equilibrium(&linear.pose, &mut held, &mut torque);
    let (mut up, mut down) = (vec![0.0; n], vec![0.0; n]);
    let mut by_torque = vec![0.0; n * m];
    for j in 0..m {
        let (at, h) = (torque[j], 1e-4 * torque[j].abs().max(1.0));
        torque[j] = at + h;
        machine.derivatives(&rest, &torque, &mut up);
        torque[j] = at - h;
        machine.derivatives(&rest, &torque, &mut down);
        torque[j] = at;
        (0..n).for_each(|i| by_torque[i * m + j] = (up[i] - down[i]) / (2.0 * h));
    }
    // By each state: the motors' angles and speeds, the tool's place and rate along the axis, the contacts' rates.
    let read = |s: &[f64]| {
        let (mut angle, mut speed) = (vec![0.0; m], vec![0.0; m]);
        machine.motor_state(s, &mut angle, &mut speed);
        let (mut place, mut rate) = (vec![0.0; machine.axes().len()], vec![0.0; machine.axes().len()]);
        machine.tool_state(s, &mut place, &mut rate);
        let (mut contact, mut contact_rate) = (vec![0.0; contacts], vec![0.0; contacts]);
        machine.contact_state(s, &mut contact, &mut contact_rate);
        (angle, speed, [place[k], rate[k]], contact_rate)
    };
    let (mut angles, mut speeds, mut places) = (vec![0.0; n * m], vec![0.0; n * m], vec![0.0; n]);
    let (mut rates, mut contact_rates) = (vec![0.0; n], vec![vec![0.0; contacts]; n]);
    let mut state = rest.clone();
    for j in 0..n {
        let h = 1e-6 * rest[j].abs().max(1.0);
        state[j] = rest[j] + h;
        let up = read(&state);
        state[j] = rest[j] - h;
        let down = read(&state);
        state[j] = rest[j];
        for i in 0..m {
            angles[i * n + j] = (up.0[i] - down.0[i]) / (2.0 * h);
            speeds[i * n + j] = (up.1[i] - down.1[i]) / (2.0 * h);
        }
        (places[j], rates[j]) = ((up.2[0] - down.2[0]) / (2.0 * h), (up.2[1] - down.2[1]) / (2.0 * h));
        (0..contacts).for_each(|c| contact_rates[j][c] = (up.3[c] - down.3[c]) / (2.0 * h));
    }
    // The machine takes forces on its contact coordinates (a parallel machine's are its legs): those that give the power of 1 N
    // along the axis whatever moves, by least squares over the states' rates.
    let size: f64 = contact_rates.iter().flatten().map(|r| r * r).sum();
    let normal = (0..contacts).map(|a| {
        let product = |b: usize| contact_rates.iter().map(|r| r[a] * r[b]).sum::<f64>();
        let row = (0..contacts).map(|b| [product(b) + if a == b { 1e-12 * size } else { 0.0 }, 0.0]);
        row.chain([[contact_rates.iter().zip(&rates).map(|(r, x)| r[a] * x).sum(), 0.0]]).collect()
    });
    let force: Vec<f64> = crate::linear::solve(normal.collect()).ok_or_else(unknown)?.iter().map(|f| f[0][0]).collect();
    let top = rates.iter().fold(0.0f64, |t, r| t.max(r.abs()));
    let left = |(r, x): (&Vec<f64>, &f64)| (r.iter().zip(&force).map(|(r, f)| r * f).sum::<f64>() - x).abs();
    if top == 0.0 || contact_rates.iter().zip(&rates).any(|pair| left(pair) > 1e-4 * top) {
        return Err(unknown());
    }
    let mut under = |sign: f64, out: &mut [f64]| {
        let taken = machine.set_tool_force(&force.iter().map(|f| sign * f).collect::<Vec<_>>());
        machine.derivatives(&rest, &torque, out);
        taken
    };
    if !under(1.0, &mut up) || !under(-1.0, &mut down) {
        return Err(unknown());
    }
    let by_force: Vec<f64> = (0..n).map(|i| (up[i] - down[i]) / 2.0).collect();
    // States that nothing moves and that move nothing would make the equations singular.
    let used: Vec<usize> = (0..n)
        .filter(|&j| {
            by_force[j] != 0.0
                || places[j] != 0.0
                || (0..n).any(|i| i != j && (a[j * n + i] != 0.0 || a[i * n + j] != 0.0))
                || (0..m).any(|i| by_torque[j * m + i] != 0.0 || angles[i * n + j] != 0.0 || speeds[i * n + j] != 0.0)
        })
        .collect();
    let mut out = Vec::with_capacity(hz.len());
    for &hz in hz {
        let w = TAU * hz;
        let rows = used.iter().map(|&i| {
            let own = |&j: &usize| {
                let mut z = [-a[i * n + j], if i == j { w } else { 0.0 }];
                for (q, d) in linear.drives.iter().enumerate() {
                    // The torque against a motor's motion: (kp + ki / s) (speed + kv angle).
                    let gain = by_torque[i * m + q] * (speeds[q * n + j] + d.kv * angles[q * n + j]);
                    z = [z[0] + gain * d.kp, z[1] - gain * d.ki / w];
                }
                z
            };
            used.iter().map(own).chain([[by_force[i], 0.0]]).collect()
        });
        let x = crate::linear::solve(rows.collect()).ok_or_else(unknown)?;
        let sum =
            used.iter().zip(&x).fold([0.0; 2], |s, (&j, x)| [s[0] + places[j] * x[0][0], s[1] + places[j] * x[0][1]]);
        out.push((hz, sum));
    }
    Ok(out)
}

/// A cut as its file gives it, and what the file asks beside it.
#[derive(Debug, Clone, PartialEq)]
pub struct Study {
    pub cut: Cut,
    /// The speeds of the stability chart, 1/min.
    pub speeds: Vec<f64>,
    /// The spindle's own limits, where given: N m, W.
    pub torque: Option<f64>,
    pub power: Option<f64>,
}

/// The study in `text` (TOML, `examples/milling/slot-7075.toml`); `file` reads a response's table by the name the text gives.
pub fn study(text: &str, file: impl Fn(&str) -> Checked<String>) -> Checked<Study> {
    let table: toml::Table = text.parse().map_err(|e: toml::de::Error| e.to_string())?;
    let known = [
        ("source", &[][..]),
        ("tool", &["diameter_mm", "teeth", "helix_deg"]),
        ("cut", &["direction", "width_mm", "depth_mm", "feed_per_tooth_mm", "speed_rpm"]),
        (
            "material",
            &["ktc_n_mm2", "krc_n_mm2", "kte_n_mm", "kre_n_mm", "kc1_1_n_mm2", "mc", "kr1_1_n_mm2", "mr", "source"],
        ),
        ("tip", &["x", "y", "source"]),
        ("chart", &["from_rpm", "to_rpm", "step_rpm"]),
        ("spindle", &["torque_nm", "power_w"]),
    ];
    for (key, value) in &table {
        let (_, keys) = known.iter().find(|(k, _)| k == key).ok_or_else(|| key.clone())?;
        for inner in value.as_table().into_iter().flat_map(|t| t.keys()) {
            if !keys.contains(&inner.as_str()) {
                return Err(format!("{key}.{inner}"));
            }
        }
    }
    let get = |path: &str| {
        let (group, key) = path.split_once('.').expect("group.key");
        table.get(group).and_then(|t| t.get(key))
    };
    let number = |path: &str| -> Checked<f64> {
        let v = get(path).ok_or_else(|| path.to_string())?;
        let v = v.as_float().or(v.as_integer().map(|i| i as f64)).filter(|v| v.is_finite());
        v.ok_or_else(|| path.to_string())
    };
    let within = |path: &str, low: f64, high: f64| {
        number(path).and_then(|v| if v >= low && v <= high { Ok(v) } else { Err(path.to_string()) })
    };
    let above = |path: &str| within(path, f64::MIN_POSITIVE, 1e12);
    for path in ["material.source", "tip.source"] {
        if !get(path).and_then(|v| v.as_str()).is_some_and(|s| !s.trim().is_empty()) {
            return Err(path.into());
        }
    }

    let diameter = above("tool.diameter_mm")? * 1e-3;
    let teeth = within("tool.teeth", 1.0, 100.0)?;
    if teeth.fract() != 0.0 {
        return Err("tool.teeth".into());
    }
    let helix = if get("tool.helix_deg").is_some() { within("tool.helix_deg", 0.0, 80.0)? } else { 0.0 };
    let width = within("cut.width_mm", f64::MIN_POSITIVE, diameter * 1e3 * (1.0 + 1e-9))? * 1e-3;
    // A tooth's arc from the side it cuts into nothing at.
    let arc = (1.0 - 2.0 * width / diameter).max(-1.0).acos();
    let (entry, exit) = match get("cut.direction").and_then(|v| v.as_str()) {
        Some("up") => (0.0, arc),
        Some("down") => (PI - arc, PI),
        _ => return Err("cut.direction".into()),
    };
    let law = |cutting: &str, edge: &str, k11: &str, m: &str| -> Checked<Law> {
        let path = |k: &str| format!("material.{k}");
        if get(&path(k11)).is_some() {
            if get(&path(cutting)).is_some() || get(&path(edge)).is_some() {
                return Err(path(cutting));
            }
            return Ok(Law::Kienzle { k11: above(&path(k11))? * 1e6, m: within(&path(m), 0.0, 0.99)? });
        }
        Ok(Law::Linear {
            cutting: above(&path(cutting))? * 1e6,
            edge: if get(&path(edge)).is_some() { within(&path(edge), 0.0, 1e6)? * 1e3 } else { 0.0 },
        })
    };
    let tip = |axis: &str| -> Checked<Tip> {
        let path = format!("tip.{axis}");
        let Some(v) = get(&path) else { return Ok(Tip::default()) };
        if let Some(name) = v.as_str() {
            return Ok(Tip { modes: Vec::new(), table: response(&file(name)?).ok_or(path)? });
        }
        let mode = |v: &toml::Value| {
            let t = v.as_table().filter(|t| t.len() == 3)?;
            let read = |k: &str| {
                let v = t.get(k)?;
                v.as_float().or(v.as_integer().map(|i| i as f64)).filter(|v| *v > 0.0 && v.is_finite())
            };
            let damping = read("damping_ratio").filter(|d| *d < 1.0)?;
            Some(Mode { hz: read("frequency_hz")?, damping, stiffness: read("stiffness_n_m")? })
        };
        let modes: Option<Vec<Mode>> = v.as_array().and_then(|a| a.iter().map(mode).collect());
        Ok(Tip { modes: modes.ok_or(path)?, table: Vec::new() })
    };
    let speeds = if table.contains_key("chart") {
        let (from, to, step) = (above("chart.from_rpm")?, above("chart.to_rpm")?, above("chart.step_rpm")?);
        let n = ((to - from) / step + 1e-9).floor();
        if !(0.0..=1e5).contains(&n) {
            return Err("chart.to_rpm".into());
        }
        (0..=n as usize).map(|i| from + step * i as f64).collect()
    } else {
        Vec::new()
    };
    let optional = |path: &str| get(path).map(|_| above(path)).transpose();
    Ok(Study {
        cut: Cut {
            teeth: teeth as usize,
            diameter,
            helix: helix.to_radians(),
            entry,
            exit,
            depth: above("cut.depth_mm")? * 1e-3,
            feed: above("cut.feed_per_tooth_mm")? * 1e-3,
            rpm: above("cut.speed_rpm")?,
            tangential: law("ktc_n_mm2", "kte_n_mm", "kc1_1_n_mm2", "mc")?,
            radial: law("krc_n_mm2", "kre_n_mm", "kr1_1_n_mm2", "mr")?,
            tip: [tip("x")?, tip("y")?],
        },
        speeds,
        torque: optional("spindle.torque_nm")?,
        power: optional("spindle.power_w")?,
    })
}

/// `frequency_hz,real_m_n,imaginary_m_n` rows, rising, below a head and `#` lines.
fn response(text: &str) -> Option<Vec<(f64, C)>> {
    let mut rows = text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#'));
    (rows.next()? == "frequency_hz,real_m_n,imaginary_m_n").then_some(())?;
    let mut out: Vec<(f64, C)> = Vec::new();
    for row in rows {
        let v: Vec<f64> =
            row.split(',').map(|v| v.trim().parse().ok().filter(|v: &f64| v.is_finite())).collect::<Option<_>>()?;
        let [hz, re, im] = v[..] else { return None };
        if hz <= out.last().map_or(0.0, |l| l.0) {
            return None;
        }
        out.push((hz, [re, im]));
    }
    (out.len() > 1).then_some(out)
}

#[cfg(test)]
mod tests;
