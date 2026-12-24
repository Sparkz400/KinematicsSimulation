//! Servo pneumatics: a proportional directional valve in place of an on/off one, and a position loop on it that makes a
//! cylinder a tool axis; and what a cylinder does to the axis or frame that carries it (`Ride`).
//!
//! **The valve** (`valve = "proportional"`), a 5/3 spool with four metering edges. Its place y (-1 to 1 of its travel) follows
//! the command u as a second order, y'' = w^2 (u - y) - 2 zeta w y', its -3 dB corner at the data sheet's limit frequency
//! (`valve_bandwidth_hz`), so w = 2 pi f / sqrt(1 - 2 zeta^2 + sqrt(1 + (1 - 2 zeta^2)^2)). The command passes a play as wide as
//! the printed hysteresis. An edge opens by o(y) = (y - l) / (1 - l), held to 0 to 1, l the overlap as a share of the travel
//! (`valve_overlap`; below 0 an underlap, all four edges open by |l| / (1 + |l|) at the centre): supply to cap side and rod side
//! to exhaust by o(y), the two others by o(-y). The edge's conductance is o times the valve's C, in series with the tube
//! (and the throttle or the cushion's bleed on the way out), b as printed at every opening.
//!
//! **The loop** samples the piston's place (rounded to `encoder_step_m`) and both chambers' pressures every
//! `control_cycle_s`; what it works out acts a cycle later. With V the volumes, p the pressures and m the moved mass the
//! piston's jerk under a conductance c of both paths is, friction apart,
//!
//!   m j = K(p, x) c - m w0^2 v,   w0^2 = kappa (p1 A1^2 / V1 + p2 A2^2 / V2) / m,
//!   K = kappa R T rho0 sqrt(T0 / T) (A1 ps psi(p1 / ps) / V1 + A2 p2 psi(pa / p2) / V2)   (extending; retracting mirrored),
//!
//! w0 the piston's frequency on its air springs. It asks for the jerk
//!
//!   j = j_set + k2 (a_set - a) + k1 (v_set - v) + k0 e,   k0 = wc w0^2, k1 = w0^2 + 2 zc w0 wc, k2 = 2 zc w0 + wc
//!
//! which leaves the piston its frequency w0, gives it the damping zc (`loop_damping`) that its air lacks, and closes the
//! position at the pole -wc (`loop_frequency_hz`): (s + wc) (s^2 + 2 zc w0 s + w0^2). It opens the
//! valve by c = m (j + w0^2 v) / K at the pressures and the place measured: position, speed and pressure-difference feedback
//! with gains that follow the stroke. v is the place's difference behind a first-order filter (`velocity_filter_s`); a is
//! the pressure force over the mass, less its mean over `WASHOUT` / wc, as a steady friction force is no acceleration.
//! Within `standstill_window_m` of a setpoint at rest the valve stays at its centre until the piston is twice that away.
//!
//! **Its margins**, worst over the stroke at the chambers' levels at rest: the open loop, cut at the valve's command,
//!
//!   L = (k0 + (k1 - w0^2) s F + k2 (s^2 + b s / m) W) / (s (s^2 + b s / m + w0^2)) G e^(-1.5 T s)
//!
//! F the speed's filter with its half cycle, W the washout, G the spool, 1.5 T the cycle's delay and hold. Reported are gain
//! and phase margin and the largest |1 / (1 + L)|, which `cylinder-stability` judges: at most 2 leaves a gain margin of at least 2
//! (6 dB) and a phase margin of at least 29 degrees (Skogestad and Postlethwaite, Multivariable Feedback Control, eq. 2.40).
//!
//! **The ride.** The moved mass m is in the masses of the body that carries the cylinder. Where the cylinder pushes along an axis
//! that carries it, or stands on a compliant base, the piston feels the carrier's acceleration A along its stroke, -m A, and the
//! carrier the change of the piston's momentum against it, -m dv/dt, both as the last base step had them: over a run the two
//! impulses are m times the change of either speed exactly, one step (62.5 us) late.

use super::*;
use std::f64::consts::{PI, TAU};

/// The time over which the loop's acceleration forgets a steady pressure force, over 1 / wc.
const WASHOUT: f64 = 5.0;
/// Of the opening: over this the overlap's jump is spread, so that the command does not chatter across it.
const JUMP: f64 = 0.005;

/// The keys a proportional valve has beside the valve's own.
pub const VALVE_TABLE: &str = r#"
valve_bandwidth_hz = 100.0
valve_damping_ratio = 0.7
valve_hysteresis = 0.004
valve_overlap = 0.0
"#;
/// The keys of the position loop.
pub const LOOP_TABLE: &str = r#"
control_cycle_s = 0.001
encoder_step_m = 1.0e-5
loop_frequency_hz = 5.0
loop_damping = 0.4
velocity_filter_s = 0.003
standstill_window_m = 1.0e-4
settle_time_s = 0.2
position_tolerance_m = 5.0e-4
following_tolerance_m = 0.01
valve_use_limit = 0.9
sensitivity_limit = 2.0
"#;

/// The signals of a cylinder that is a tool axis, behind `SIGNALS`.
pub const SERVO_SIGNALS: [(&str, &str); 9] = [
    ("setpoint", "m"),
    ("following_error", "m"),
    ("rest_error", "m"),
    ("valve_command", ""),
    ("valve_use", ""),
    ("natural_frequency", "Hz"),
    ("gain_margin", "dB"),
    ("phase_margin", "deg"),
    ("sensitivity", ""),
];

/// A proportional valve's spool and its flow (see the module).
#[derive(Debug, Clone, Copy)]
pub struct Spool {
    omega: f64,
    damping: f64,
    pub hysteresis: f64,
    pub overlap: f64,
    valve: Flow,
    /// What lies behind the edges: into a chamber the tube; out of each the tube and its throttle, or its cushion's bleed too.
    inward: Flow,
    outward: [Flow; 2],
    bleed: [Flow; 2],
}

impl Spool {
    pub(super) fn from_config(
        cfg: &Config,
        path: &str,
        [valve, tube, bleed]: [Flow; 3],
        throttles: [Flow; 2],
    ) -> Result<Self, ConfigError> {
        let at = |k: &str| format!("{path}.{k}");
        let corner = cfg.positive(&at("valve_bandwidth_hz"))? * TAU;
        let damping = cfg.positive(&at("valve_damping_ratio"))?;
        let hysteresis = cfg.non_negative(&at("valve_hysteresis"))?;
        let overlap = cfg.f64(&at("valve_overlap"))?;
        for (value, key) in [(hysteresis, "valve_hysteresis"), (overlap.abs(), "valve_overlap")] {
            if value >= 0.5 {
                return Err(ConfigError::Invalid(at(key)));
            }
        }
        let flat = 1.0 - 2.0 * damping * damping;
        Ok(Self {
            omega: corner / (flat + (1.0 + flat * flat).sqrt()).sqrt(),
            damping,
            hysteresis,
            overlap,
            valve,
            inward: tube,
            outward: throttles.map(|t| Flow::series(&[tube, t])),
            bleed: throttles.map(|t| Flow::series(&[tube, bleed, t])),
        })
    }

    pub fn omega(&self) -> f64 {
        self.omega
    }

    /// How far an edge that opens with y is open there, 0 to 1.
    pub fn opening(&self, y: f64) -> f64 {
        ((y - self.overlap) / (1.0 - self.overlap)).clamp(0.0, 1.0)
    }

    /// The spool's place for a net opening `o` (-1 to 1) of its edges.
    pub fn place(&self, o: f64) -> f64 {
        let (l, by) = (self.overlap, o.abs().min(1.0));
        let y = if l < 0.0 && by < -2.0 * l / (1.0 - l) {
            by * (1.0 - l) / 2.0
        } else {
            l * if l > 0.0 { (by / JUMP).min(1.0) } else { 1.0 } + (1.0 - l) * by
        };
        y * o.signum()
    }

    fn edge(&self, open: f64, behind: Flow) -> Option<Flow> {
        (open > 0.0).then(|| Flow::series(&[Flow { c: open * self.valve.c, b: self.valve.b }, behind]))
    }

    /// Into a chamber through an edge open by `open`.
    pub(super) fn inflow(&self, open: f64) -> Option<Flow> {
        self.edge(open, self.inward)
    }
    /// Out of chamber `i`, through the main bore and through its cushion.
    pub(super) fn outflow(&self, open: f64, i: usize) -> Option<[Flow; 2]> {
        Some([self.edge(open, self.outward[i])?, self.edge(open, self.bleed[i])?])
    }

    /// The opening whose path into a chamber has the conductance `c` (of either sign): 1 and beyond where the tube lets no more through.
    fn opening_for(&self, c: f64) -> f64 {
        let (by, most) = (c.abs(), 0.999 * self.inward.c);
        if by == 0.0 {
            return 0.0;
        }
        let edge = (by.min(most).powi(-3) - self.inward.c.powi(-3)).powf(-1.0 / 3.0) * (by / most).max(1.0);
        edge / self.valve.c * c.signum()
    }

    /// y' and y'' at the place `y`, its speed and the command.
    pub(super) fn rates(&self, y: f64, speed: f64, command: f64) -> [f64; 2] {
        [speed, self.omega * (self.omega * (command - y) - 2.0 * self.damping * speed)]
    }

    /// y / u at the angular frequency `w`, as [re, im].
    fn response(&self, w: f64) -> [f64; 2] {
        let r = w / self.omega;
        div([1.0, 0.0], [1.0 - r * r, 2.0 * self.damping * r])
    }
}

/// What the loop keeps between steps, numbers only (the machine's memory as it is).
pub const KEPT: usize = 17;
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct Kept {
    /// The setpoint: place, speed, acceleration; whether the controller is on.
    set: [f64; 3],
    on: f64,
    /// Time to the next sample, s; the acceleration setpoint, place, speed and mean pressure acceleration of the last.
    left: f64,
    last_acc: f64,
    place: f64,
    speed: f64,
    mean: f64,
    /// The spool command in force, the one of the last sample, the play's place, and the opening asked.
    pub command: f64,
    next: f64,
    play: f64,
    asked: f64,
    holding: f64,
    /// How long the setpoint has rested, and the error then and at the last step, m.
    rested: f64,
    rest_error: f64,
    error: f64,
}

impl Kept {
    pub fn place(&self) -> f64 {
        self.place
    }
    pub fn error(&self) -> f64 {
        self.error
    }
    pub fn to_vec(self) -> [f64; KEPT] {
        let k = self;
        [
            k.set[0],
            k.set[1],
            k.set[2],
            k.on,
            k.left,
            k.last_acc,
            k.place,
            k.speed,
            k.mean,
            k.command,
            k.next,
            k.play,
            k.asked,
            k.holding,
            k.rested,
            k.rest_error,
            k.error,
        ]
    }
    pub fn from_slice(m: &[f64]) -> Self {
        Self {
            set: [m[0], m[1], m[2]],
            on: m[3],
            left: m[4],
            last_acc: m[5],
            place: m[6],
            speed: m[7],
            mean: m[8],
            command: m[9],
            next: m[10],
            play: m[11],
            asked: m[12],
            holding: m[13],
            rested: m[14],
            rest_error: m[15],
            error: m[16],
        }
    }
}

/// The position loop of a cylinder that is a tool axis.
#[derive(Debug, Clone)]
pub(super) struct Servo {
    cycle: f64,
    encoder: f64,
    wc: f64,
    zc: f64,
    filter: f64,
    window: f64,
    settle: f64,
    /// Without and with the payload: gain margin (dB), phase margin (degrees), the largest sensitivity.
    margins: [[f64; 3]; 2],
    /// Of `Cylinder::SERVO_CHECKS`.
    pub limits: [f64; 4],
    pub kept: Kept,
}

impl Servo {
    pub fn from_config(cfg: &Config, path: &str) -> Result<Self, ConfigError> {
        let pos = |k: &str| cfg.positive(&format!("{path}.{k}"));
        let nonneg = |k: &str| cfg.non_negative(&format!("{path}.{k}"));
        Ok(Self {
            cycle: pos("control_cycle_s")?,
            encoder: pos("encoder_step_m")?,
            wc: TAU * pos("loop_frequency_hz")?,
            zc: pos("loop_damping")?,
            filter: nonneg("velocity_filter_s")?,
            window: nonneg("standstill_window_m")?,
            settle: nonneg("settle_time_s")?,
            margins: [[0.0; 3]; 2],
            limits: [
                pos("following_tolerance_m")?,
                pos("position_tolerance_m")?,
                pos("valve_use_limit")?,
                pos("sensitivity_limit")?,
            ],
            kept: Kept::default(),
        })
    }

    /// k0, k1, k2 where the piston's w0^2 is `spring`.
    fn gains(&self, spring: f64) -> [f64; 3] {
        let damped = 2.0 * self.zc * spring.sqrt();
        [self.wc * spring, spring + damped * self.wc, damped + self.wc]
    }
}

fn mul(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]
}
fn div(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    let n = b[0] * b[0] + b[1] * b[1];
    [(a[0] * b[0] + a[1] * b[1]) / n, (a[1] * b[0] - a[0] * b[1]) / n]
}

impl Cylinder {
    /// The chambers' levels at rest behind a closed centre: the level at which an edge ajar lets as much in as out,
    /// ps psi(p / ps) = p psi(pa / p), parted so that the piston's forces balance.
    pub fn level(&self) -> [f64; 2] {
        let b = self.spool.map_or(self.inflow.b, |s| s.valve.b);
        let (mut low, mut high) = (self.ambient, self.supply);
        // (The root law's drops in and out are equal half way.)
        for _ in 0..if self.oil.is_some() { 0 } else { 60 } {
            let p = 0.5 * (low + high);
            let more = self.supply * psi(p / self.supply, b) > p * psi(self.ambient / p, b);
            (low, high) = if more { (p, high) } else { (low, p) };
        }
        if self.oil.is_some() {
            low = 0.5 * (low + high);
        }
        let force = self.ambient * (self.a1 - self.a2) + self.load + self.moved() * self.gravity;
        let cap = (2.0 * low * self.a2 + force) / (self.a1 + self.a2);
        [cap, 2.0 * low - cap].map(|p| p.clamp(self.ambient, self.supply))
    }

    /// w0^2 (1/s^2) at the place `x` and the pressures `p`.
    pub(super) fn spring(&self, x: f64, p: [f64; 2]) -> f64 {
        if let Some(oil) = &self.oil {
            return self.oil_spring(oil, x, p);
        }
        let v = self.volumes(x);
        KAPPA * (p[0] * self.a1 * self.a1 / v[0] + p[1] * self.a2 * self.a2 / v[1]) / self.moved()
    }

    /// K / m, m/s^3 per m^3/(s Pa) of both paths (oil: per share of the valve's opening), extending or retracting.
    fn drive(&self, x: f64, p: [f64; 2], extending: bool) -> f64 {
        if let Some(oil) = &self.oil {
            return self.oil_drive(oil, x, p, extending);
        }
        let b = self.spool.map_or(self.inflow.b, |s| s.valve.b);
        let v = self.volumes(x);
        let fill = |i: usize| self.supply * psi((p[i] / self.supply).min(1.0), b);
        let empty = |i: usize| p[i] * psi((self.ambient / p[i]).min(1.0), b);
        let (one, two) = if extending { (fill(0), empty(1)) } else { (empty(0), fill(1)) };
        let gas = KAPPA * R * self.temperature * RHO0 * (T0 / self.temperature).sqrt();
        gas * (self.a1 * one / v[0] + self.a2 * two / v[1]) / self.moved()
    }

    fn viscous(&self) -> f64 {
        self.seal.map_or(0.0, |s| s.viscous) / self.moved()
    }

    /// The open loop at the angular frequency `w` with the air spring `w0^2` (see the module).
    fn open_loop(&self, servo: &Servo, spool: &Spool, spring: f64, w: f64) -> [f64; 2] {
        let ([k0, k1, k2], b, t) = (servo.gains(spring), self.viscous(), servo.cycle);
        let lag = |time: f64| div([1.0, 0.0], [1.0, w * time]);
        let late = |time: f64| [(w * time).cos(), -(w * time).sin()];
        let hold = WASHOUT / servo.wc;
        let speed = mul([0.0, (k1 - spring) * w], mul(lag(servo.filter), late(0.5 * t)));
        let washed = mul([-w * w * k2, k2 * b * w], mul([0.0, w * hold], lag(hold)));
        let above = [k0 + speed[0] + washed[0], speed[1] + washed[1]];
        let below = mul([0.0, w], [spring - w * w, b * w]);
        mul(div(above, below), mul(spool.response(w), late(1.5 * t)))
    }

    /// Gain margin (dB), phase margin (degrees) and largest sensitivity, the worst at five places of the stroke.
    fn loop_margins(&self, servo: &Servo) -> [f64; 3] {
        let Some(spool) = &self.spool else { return [0.0; 3] };
        const POINTS: usize = 4000;
        let (low, high) = (0.05 * servo.wc, PI / servo.cycle);
        let mut worst = [f64::INFINITY, f64::INFINITY, 0.0];
        for place in 0..5 {
            let spring = self.spring(self.stroke * place as f64 / 4.0, self.level());
            let mut last: Option<[f64; 2]> = None;
            let mut turned = 0.0;
            for k in 0..=POINTS {
                let w = low * (high / low).powf(k as f64 / POINTS as f64);
                let l = self.open_loop(servo, spool, spring, w);
                worst[2] = worst[2].max(1.0 / (1.0 + l[0]).hypot(l[1]));
                if let Some(before) = last {
                    let step = div([1.0 + l[0], l[1]], [1.0 + before[0], before[1]]);
                    turned += step[1].atan2(step[0]);
                    // Across the negative real axis: the gain there; across the unit circle: the phase left to it.
                    if before[1] * l[1] < 0.0 && l[0] < 0.0 {
                        worst[0] = worst[0].min(-20.0 * l[0].hypot(l[1]).log10());
                    }
                    if (before[0].hypot(before[1]) - 1.0) * (l[0].hypot(l[1]) - 1.0) < 0.0 {
                        worst[1] = worst[1].min(180.0 - l[1].atan2(l[0]).to_degrees().abs());
                    }
                }
                last = Some(l);
            }
            // Nyquist: with one pole at the origin and none to the right, 1 + L turns by a quarter forwards from the lowest
            // frequency to the highest. A loop that turns otherwise does not settle, whatever its distance from -1.
            if (turned - PI / 2.0).abs() > PI / 2.0 {
                return [-worst[0].abs(), -worst[1].abs(), crate::gripper::LIFTED];
            }
        }
        worst
    }

    /// With the cylinder built: its margins, and the loop at rest at the place `x`.
    pub(super) fn servo_ready(&mut self) {
        let Some(mut servo) = self.servo.take() else { return };
        let share = self.payload_share;
        servo.margins = [0.0, 1.0].map(|s| {
            self.payload_share = s;
            self.loop_margins(&servo)
        });
        self.payload_share = share;
        self.servo = Some(servo);
    }

    pub(super) fn servo_at(&mut self, x: f64) {
        if let Some(s) = &mut self.servo {
            s.kept = Kept { set: [x, 0.0, 0.0], on: 1.0, place: x, holding: 1.0, ..Kept::default() };
        }
    }

    pub(super) fn servo_set(&mut self, set: Option<[f64; 3]>) {
        let Some(s) = &mut self.servo else { return };
        s.kept.on = set.is_some() as u8 as f64;
        s.kept.set = set.unwrap_or([s.kept.place, 0.0, 0.0]);
    }

    /// The base step of `dt` done at state `s`: the loop's sample where one is due, and what it is judged by.
    pub(super) fn servo_stepped(&mut self, s: &[f64], dt: f64) {
        let (Some(mut servo), Some(spool)) = (self.servo.take(), self.spool) else { return };
        let p = self.gas(s)[0];
        let spring = self.spring(s[X], p);
        let [k0, k1, k2] = servo.gains(spring);
        let k = &mut servo.kept;
        k.left -= dt;
        k.error = k.set[0] - s[X];
        let still = k.set[1] == 0.0 && k.set[2] == 0.0 && k.on > 0.0;
        k.rested = if still { k.rested + dt } else { 0.0 };
        k.rest_error = if still && k.rested >= servo.settle { k.error.abs() } else { 0.0 };
        if k.left <= 1e-12 {
            k.left += servo.cycle;
            let place = (s[X] / servo.encoder).round() * servo.encoder;
            let toward = 1.0 - (-servo.cycle / servo.filter.max(1e-9)).exp();
            k.speed += toward * ((place - k.place) / servo.cycle - k.speed);
            k.place = place;
            let felt = self.pressure_force(p) / self.moved();
            k.mean += (1.0 - (-servo.cycle * servo.wc / WASHOUT).exp()) * (felt - k.mean);
            let error = k.set[0] - place;
            let within = servo.window * if k.holding > 0.0 { 2.0 } else { 1.0 };
            k.holding =
                (still && error.abs() <= within && (k.holding > 0.0 || k.speed.abs() * servo.settle <= servo.window))
                    as u8 as f64;
            let jerk = (k.set[2] - k.last_acc) / servo.cycle;
            k.last_acc = k.set[2];
            let ask =
                jerk + k2 * (k.set[2] - (felt - k.mean)) + k1 * (k.set[1] - k.speed) + k0 * error + spring * k.speed;
            k.asked = if k.on > 0.0 && k.holding == 0.0 {
                let through = ask / self.drive(place, p, ask > 0.0);
                if self.oil.is_some() { through } else { spool.opening_for(through) }
            } else {
                0.0
            };
            k.command = k.next;
            k.play = k
                .play
                .clamp(spool.place(k.asked) - 0.5 * spool.hysteresis, spool.place(k.asked) + 0.5 * spool.hysteresis);
            k.next = k.play;
        }
        self.servo = Some(servo);
    }

    pub(super) fn servo_signals(&self, s: &[f64], out: &mut Vec<f64>) {
        let Some(servo) = &self.servo else { return };
        let k = &servo.kept;
        let margins = servo.margins[(self.payload_share > 0.0) as usize];
        let hz = self.spring(s[X], self.gas(s)[0]).max(0.0).sqrt() / TAU;
        out.extend([k.set[0], k.error, k.rest_error, k.command, k.asked.abs(), hz]);
        out.extend(margins);
    }

    /// The checks of a cylinder that is a tool axis: name, signal, the key of its limit.
    pub(super) const SERVO_CHECKS: [(&'static str, &'static str, &'static str); 4] = [
        ("cylinder-following", "following_error", "following_tolerance_m"),
        ("cylinder-accuracy", "rest_error", "position_tolerance_m"),
        ("cylinder-valve", "valve_use", "valve_use_limit"),
        ("cylinder-stability", "sensitivity", "sensitivity_limit"),
    ];
}

/// A cylinder's hold on what carries it (see the module): its stroke's direction along each of the machine's tool axes, and between
/// the steps the carrier's speed and acceleration along it, the piston's speed, the force on the carrier, its power and the carrier's place.
#[derive(Debug, Clone, Default)]
pub(super) struct Ride {
    pub along: Vec<f64>,
    pub kept: [f64; RIDDEN],
}
pub(super) const RIDDEN: usize = 6;

impl Ride {
    /// The acceleration of the carrier along the stroke, m/s^2.
    pub fn felt(&self) -> f64 {
        self.kept[1]
    }
    /// The force on the carrier along the stroke, N, and its power over the last step, W.
    pub fn force(&self) -> f64 {
        self.kept[3]
    }
    pub fn power(&self) -> f64 {
        self.kept[4]
    }

    /// The step of `dt` done: the piston of mass `m` at the speed `piston`, the carrier along its stroke at the speed `carrier`
    /// and at `place`.
    pub fn stepped(&mut self, m: f64, piston: f64, carrier: f64, place: f64, dt: f64) {
        let force = self.kept[3];
        self.kept = [
            carrier,
            (carrier - self.kept[0]) / dt,
            piston,
            -m * (piston - self.kept[2]) / dt,
            force * (place - self.kept[5]) / dt,
            place,
        ];
    }
}
