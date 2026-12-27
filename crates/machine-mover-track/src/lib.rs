//! A linear transport system with independent movers on a closed track, as Beckhoff XTS or B&R ACOPOStrak: motor
//! segments (modules) of linear-motor coils in a loop of two straights and two 180 degree curves, and on them movers,
//! each a mass on rollers carrying the magnet plate, each driven by the coils under it with a position loop of its own.
//!
//! Each mover is a joint of `sim_components::chain::JointMachine`: its coordinate is s, the distance along the track's
//! centre line (m), unwrapped (one loop adds the track's length L); its "motor" the coils under it, read in N for N m
//! and m for rad as on the linear motor axis (force constant in N/A, the magnet plate's mass as the rotor's inertia, the
//! cogging once per pole pitch). The rollers' rolling resistance is the joint's friction, with the attraction between
//! magnet plate and coils pressing on them as the linear motor axis has it. The track lies level: its movers' weight
//! does no work, M = m (body plus payload) per mover, no bias.
//!
//! The track (`Track`): straight, curve, straight, curve, the movers running anticlockwise seen from above, on the
//! outside of the loop with the magnet plate facing the coils. A curve turns by pi either at a constant radius R or with
//! a clothoid at each end (curvature rising linearly over `track.clothoid_m`, an arc of R between). A mover's rollers
//! span its wheelbase w, so the curvature its body follows is the mean over it, k(s) = (theta(s + w/2) - theta(s -
//! w/2)) / w with theta the heading: the lateral acceleration v^2 k rises over the wheelbase where a constant-radius
//! curve begins, over the clothoid where one has it, and its rate, the lateral jerk 2 v a k + v^3 dk/ds, is what the
//! clothoid takes down.
//!
//! The rollers carry the attraction F_a less the centrifugal force m v^2 k across the track (the mover sits outside the
//! curve, so the centrifugal force pulls it off the coils) and the weight m g along the rollers' other axis: guide load
//! sqrt((F_a - m v^2 k)^2 + (m g)^2). Above m v^2 k = F_a the mover lifts off its rollers (`mover.<k>.liftoff_ratio`).
//! The mass centre sits `mass.centre_offset_m` = e outside the centre line (0 ships, the drawn mover is 35 mm out):
//! it runs on R + e at v (1 + e k), the lateral acceleration is v^2 k (1 + e k) and the mass m (1 + e k)^2.
//!
//! The coils (`MoverTrack`): a mover's current is that of its force, I = F / k_t less what saturation takes towards the
//! maximum current (`DriveParams::current_for`), and it flows in the
//! coils under its magnet plate, shared among the segments by the plate's length on each. A segment's current is the sum
//! of |I| of the movers on it in those shares; its copper loss R I^2 per mover in those shares (R the coil set under one
//! mover, `motor.resistance_ohm`). Each segment warms with its loss through one thermal resistance and time constant
//! (`segment.temperature_rise`); the verdict judges the rise it settles at, the loss averaged over about one pass of the
//! cycle times the thermal resistance: several movers stopping on one segment heat it.
//!
//! The cycle is an electronic cam (`[cam]`, `track.cycle`): "index" moves every mover on by one station pitch L / n
//! (`track.index_law`) and stands it at its station for the rest of the period, at `track.index_rate_hz`; "flying" runs
//! each mover once round the loop per n products of a conveyor (the master, m), synchronous with it over
//! `track.process_length_m` and back to the start of the process along the rest of the loop, the movers a product apart.
//! With `cam.run = false` (default.toml, as the crank and cam machines ship) the config's `[[cycle.segment]]` move the
//! movers instead, as on every machine; `flying.toml` runs its cam, and `--set cam.run=true` the index cam.

use sim_components::cam::{Cam, Law, Segment};
use sim_components::chain::{JointMachine, JointSpec, MOTOR_IDS, Mechanism, OnBase};
use sim_components::drive::DriveParams;
use sim_components::joint::RotaryJoint;
use sim_components::mech::ThermalFeedback;
use sim_components::rigid::{Carried, V3, add, cross, dot};
use sim_components::transmission::LinearMotor;
use sim_core::{
    AxisInfo, BeltSection, CamMaster, Config, ConfigError, FrameMomentum, FrictionContact, Label, Machine,
    MachineEntry, Mode, MotorInfo, Part, RatingCheck, Scene, Shape, SignalInfo, ThermalPart,
};
use std::f64::consts::{PI, TAU};
use std::sync::Mutex;
use std::sync::atomic::{AtomicU64, Ordering};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "mover-track",
    key: "machine-mover-track",
    default_config: include_str!("../default.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: "",
    build,
    suite_configs,
};

/// The flying-process cycle: the default config with `track.cycle = "flying"` and its start poses (a test keeps the two
/// files the same but for those). Load it as a whole config with `--config`.
pub const FLYING_CONFIG: &str = include_str!("../flying.toml");

const G: f64 = 9.80665;
/// The ratings of the movers' own checks.
const GUIDE: &str = "ratings.mover_guide_max_load_n";
const LIFTOFF: &str = "ratings.mover_max_liftoff_ratio";
const GAP: &str = "ratings.min_gap_m";
const STATION: &str = "ratings.station_tolerance_m";
/// Steps of the curve's table of points.
const CURVE_POINTS: usize = 2000;
/// Strips a curve segment is drawn with.
const CURVE_STRIPS: usize = 12;
/// How far outside the centre line the middle of a mover is drawn, m, its inner half over the coils, and its rail there.
const MOVER_OUT: f64 = 0.035;
const RAIL_OUT: f64 = MOVER_OUT + 0.012;
/// Bins of the moving average of the segment's loss over one pass.
const BINS: usize = 256;

pub const MAX_MOVERS: usize = 7;
/// How far a mover's axis range reaches behind and ahead of its cycle's targets, m: as far as one mover alone at an end
/// of its range keeps from its neighbours at their starts (the shipped 0.503 m pitch less a body and, ahead, the 0.3 m of
/// jog: 0.433 m and 0.133 m), a little less. The 0.8 m range gives one mover alone a stroke of some 0.25 s at its top
/// speed; at the middles of the box's faces the shipped movers keep 0.103 m.
const BEHIND: f64 = 0.37;
const AHEAD: f64 = 0.13;
const AXIS_IDS: [&str; MAX_MOVERS] = ["s1", "s2", "s3", "s4", "s5", "s6", "s7"];
const AXIS_KEYS: [&str; MAX_MOVERS] =
    ["axis-mover-1", "axis-mover-2", "axis-mover-3", "axis-mover-4", "axis-mover-5", "axis-mover-6", "axis-mover-7"];
const MOVER_KEYS: [&str; MAX_MOVERS] = ["mover-1", "mover-2", "mover-3", "mover-4", "mover-5", "mover-6", "mover-7"];
const MOTOR_KEYS: [&str; MAX_MOVERS] = [
    "motor-mover-1",
    "motor-mover-2",
    "motor-mover-3",
    "motor-mover-4",
    "motor-mover-5",
    "motor-mover-6",
    "motor-mover-7",
];

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 7] = [
    "joint_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "holding_brake",
];

/// The movers have no links to bend: `effects.link_bending` (and its reaction) on is refused.
fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::refuse_unmodelled(cfg, &["link_bending", "link_bending_reaction"])?;
    sim_components::base::mount(cfg, Box::new(MoverTrack::new(cfg)?))
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = ENTRY.config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    cfg
}

/// Loss-free rigid and elastic models (the magnet plate on its mount), with and without the payload.
fn suite_configs() -> Vec<Config> {
    [(false, true), (false, false), (true, true), (true, false)]
        .into_iter()
        .map(|(elastic, payload)| {
            let mut cfg = lossless_config();
            cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
            cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
            cfg
        })
        .collect()
}

/// The closed track's centre line: straight 1 from the origin along +x, curve 1, straight 2 back along -x at the
/// track's width, curve 2; and its motor segments (each straight cut into modules, each curve one).
#[derive(Debug, Clone)]
pub struct Track {
    pub straight: f64,
    pub radius: f64,
    pub clothoid: f64,
    /// One curve's length, pi R + clothoid.
    pub curve: f64,
    /// The loop, 2 straight + 2 curve.
    pub length: f64,
    /// The distance between the straights (the curve's "diameter" in Beckhoff's catalogue).
    pub width: f64,
    /// Where each segment starts along the loop, rising from 0; the last ends at `length`.
    pub segments: Vec<f64>,
    /// The curve's points in its own frame (x along straight 1, y towards straight 2) every curve / CURVE_POINTS.
    points: Vec<[f64; 2]>,
}

impl Track {
    pub fn new(straight: f64, module: f64, radius: f64, clothoid: f64) -> Result<Self, ConfigError> {
        if clothoid < 0.0 || clothoid >= PI * radius {
            return Err(ConfigError::Invalid("track.clothoid_m".into()));
        }
        let modules = (straight / module).round();
        if modules < 1.0 || (modules * module - straight).abs() > 1e-9 {
            return Err(ConfigError::Invalid("track.straight_m".into()));
        }
        let curve = PI * radius + clothoid;
        let mut t = Self {
            straight,
            radius,
            clothoid,
            curve,
            length: 2.0 * (straight + curve),
            width: 0.0,
            segments: Vec::new(),
            points: Vec::with_capacity(CURVE_POINTS + 1),
        };
        // The curve's points by Simpson's rule along its heading.
        let h = curve / CURVE_POINTS as f64;
        let mut p = [0.0, 0.0];
        t.points.push(p);
        for i in 0..CURVE_POINTS {
            for (at, weight) in [(0.0, 1.0), (0.5, 4.0), (1.0, 1.0)] {
                let (sin, cos) = t.curve_heading((i as f64 + at) * h).sin_cos();
                p = [p[0] + weight / 6.0 * h * cos, p[1] + weight / 6.0 * h * sin];
            }
            t.points.push(p);
        }
        t.width = p[1];
        let n = modules as usize;
        for start in [0.0, straight + curve] {
            t.segments.extend((0..n).map(|k| start + k as f64 * module));
            t.segments.push(start + straight);
        }
        Ok(t)
    }

    /// The heading within a curve at `u` from its start: 0 to pi.
    fn curve_heading(&self, u: f64) -> f64 {
        let (r, lc, c) = (self.radius, self.clothoid, self.curve);
        let u = u.clamp(0.0, c);
        if lc == 0.0 {
            u / r
        } else if u < lc {
            u * u / (2.0 * r * lc)
        } else if u <= c - lc {
            lc / (2.0 * r) + (u - lc) / r
        } else {
            PI - (c - u).powi(2) / (2.0 * r * lc)
        }
    }
    fn curve_curvature(&self, u: f64) -> f64 {
        let (r, lc, c) = (self.radius, self.clothoid, self.curve);
        if !(0.0..c).contains(&u) {
            0.0
        } else if lc == 0.0 || (lc..=c - lc).contains(&u) {
            1.0 / r
        } else if u < lc {
            u / (r * lc)
        } else {
            (c - u) / (r * lc)
        }
    }

    /// `s` on the loop (0 to L) and whole loops before it.
    fn wrap(&self, s: f64) -> (f64, f64) {
        let turns = (s / self.length).floor();
        ((s - turns * self.length).clamp(0.0, self.length), turns)
    }

    /// The heading at `s`, unwrapped (2 pi more per loop).
    pub fn heading(&self, s: f64) -> f64 {
        let (r, turns) = self.wrap(s);
        let (a, c) = (self.straight, self.curve);
        TAU * turns
            + if r < a {
                0.0
            } else if r < a + c {
                self.curve_heading(r - a)
            } else if r < 2.0 * a + c {
                PI
            } else {
                PI + self.curve_heading(r - 2.0 * a - c)
            }
    }

    /// The curvature at `s`, 1/m, positive turning left.
    pub fn curvature(&self, s: f64) -> f64 {
        let (r, _) = self.wrap(s);
        let (a, c) = (self.straight, self.curve);
        if r < a + c { self.curve_curvature(r - a) } else { self.curve_curvature(r - 2.0 * a - c) }
    }

    /// The curvature a body on rollers `w` apart follows at `s`, its mean over [s - w/2, s + w/2], and its rate along s.
    pub fn mean_curvature(&self, s: f64, w: f64) -> (f64, f64) {
        if w <= 0.0 {
            return (self.curvature(s), 0.0);
        }
        let (a, b) = (s - 0.5 * w, s + 0.5 * w);
        ((self.heading(b) - self.heading(a)) / w, (self.curvature(b) - self.curvature(a)) / w)
    }

    /// The heading of a body on rollers `w` apart at `s`, its mean over [s - w/2, s + w/2]: its rate along s is
    /// `mean_curvature`'s, the curvature the body follows.
    pub fn mean_heading(&self, s: f64, w: f64) -> f64 {
        if w <= 0.0 {
            return self.heading(s);
        }
        // The integral of the heading from 0 to s, unwrapped (each loop adds 2 pi to the heading).
        let integral = |s: f64| {
            let (r, turns) = self.wrap(s);
            let loop_ = self.heading_integral(self.length);
            turns * loop_ + TAU * self.length * turns * (turns - 1.0) / 2.0 + TAU * turns * r + self.heading_integral(r)
        };
        (integral(s + 0.5 * w) - integral(s - 0.5 * w)) / w
    }

    /// The integral of the heading over the loop from 0 to `r` (0 to L), closed form piece by piece.
    fn heading_integral(&self, r: f64) -> f64 {
        let (a, c, rad, lc) = (self.straight, self.curve, self.radius, self.clothoid);
        // Within a curve, from its start to u.
        let curve = |u: f64| {
            let u = u.clamp(0.0, c);
            if lc == 0.0 {
                return u * u / (2.0 * rad);
            }
            let entry = |u: f64| u.powi(3) / (6.0 * rad * lc);
            let arc = |u: f64| entry(lc) + lc / (2.0 * rad) * (u - lc) + (u - lc).powi(2) / (2.0 * rad);
            if u < lc {
                entry(u)
            } else if u <= c - lc {
                arc(u)
            } else {
                arc(c - lc) + PI * (u - c + lc) - (lc.powi(3) - (c - u).powi(3)) / (6.0 * rad * lc)
            }
        };
        if r < a {
            0.0
        } else if r < a + c {
            curve(r - a)
        } else if r < 2.0 * a + c {
            curve(c) + PI * (r - a - c)
        } else {
            curve(c) + PI * a + PI * (r - 2.0 * a - c) + curve(r - 2.0 * a - c)
        }
    }

    /// The centre line's point at `s` (m, in the track's plane): in a curve the cubic between two of its table's points that
    /// leaves each along the heading there, so that it runs along `tangent` and turns without corners.
    pub fn point(&self, s: f64) -> [f64; 2] {
        let (r, _) = self.wrap(s);
        let (a, c, d) = (self.straight, self.curve, self.width);
        let local = |u: f64| {
            let h = c / CURVE_POINTS as f64;
            let x = (u / h).clamp(0.0, CURVE_POINTS as f64);
            let i = (x.floor() as usize).min(CURVE_POINTS - 1);
            let (p, q, f) = (self.points[i], self.points[i + 1], x - i as f64);
            let [from, to] = [i, i + 1].map(|i| <[f64; 2]>::from(self.curve_heading(i as f64 * h).sin_cos()));
            std::array::from_fn(|k| {
                let (from, to) = (h * from[1 - k], h * to[1 - k]);
                p[k] + f * f * (3.0 - 2.0 * f) * (q[k] - p[k]) + f * (1.0 - f) * ((1.0 - f) * from - f * to)
            })
        };
        if r < a {
            [r, 0.0]
        } else if r < a + c {
            let p: [f64; 2] = local(r - a);
            [a + p[0], p[1]]
        } else if r < 2.0 * a + c {
            [a - (r - a - c), d]
        } else {
            let p = local(r - 2.0 * a - c);
            [-p[0], d - p[1]]
        }
    }

    /// The centre line's direction at `s`, d `point` / ds: a unit vector.
    pub fn tangent(&self, s: f64) -> [f64; 2] {
        let (sin, cos) = self.heading(s).sin_cos();
        [cos, sin]
    }

    /// Segment `j`'s start and end along the loop.
    pub fn segment(&self, j: usize) -> (f64, f64) {
        (self.segments[j], self.segments.get(j + 1).copied().unwrap_or(self.length))
    }
    /// Whether segment `j` is a curve (one segment each), else a straight module.
    pub fn is_curve(&self, j: usize) -> bool {
        let (start, end) = self.segment(j);
        (end - start - self.curve).abs() < 1e-12
            && (start == self.straight || start == 2.0 * self.straight + self.curve)
    }

    /// The share of a plate of length `plate` centred at `s` that lies over segment `j`.
    pub fn share(&self, s: f64, plate: f64, j: usize) -> f64 {
        let (r, _) = self.wrap(s);
        let (a, b) = (r - 0.5 * plate, r + 0.5 * plate);
        let (start, end) = self.segment(j);
        let on: f64 = [-self.length, 0.0, self.length]
            .iter()
            .map(|shift| (b.min(end + shift) - a.max(start + shift)).max(0.0))
            .sum();
        on / plate
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    Index,
    Flying,
}

/// The cycle's cam: every mover's (`Movers::cam_at`), its master and which cycle it is; `pitch` the master's travel
/// between neighbouring movers ("flying"), 0 where all run the same cam ("index").
#[derive(Debug, Clone)]
pub struct Cycle {
    pub kind: Kind,
    pub cam: Cam,
    pub master: CamMaster,
    pub pitch: f64,
}

impl Cycle {
    fn from_config(cfg: &Config, track: &Track, n: usize) -> Result<Self, ConfigError> {
        let law = |key: &str| {
            cfg.get(key)?
                .as_str()
                .and_then(Law::from_name)
                .filter(|l| !matches!(l, Law::Dwell | Law::Linear))
                .ok_or_else(|| ConfigError::Invalid(key.into()))
        };
        let ramp_s = cfg.positive("cam.ramp_s")?;
        let kind = match cfg.get("track.cycle")?.as_str() {
            Some("index") => Kind::Index,
            Some("flying") => Kind::Flying,
            _ => return Err(ConfigError::Invalid("track.cycle".into())),
        };
        // Both cycles' keys are read whichever runs, so that a config is checked whole.
        let (rate, share) = (cfg.positive("track.index_rate_hz")?, cfg.positive("track.index_share")?);
        let index_law = law("track.index_law")?;
        let (speed, pitch) = (cfg.positive("track.conveyor_speed_m_s")?, cfg.positive("track.product_pitch_m")?);
        let process = cfg.positive("track.process_length_m")?;
        let return_law = law("track.return_law")?;
        let period = n as f64 * pitch;
        Ok(match kind {
            Kind::Index => {
                if share >= 1.0 {
                    return Err(ConfigError::Invalid("track.index_share".into()));
                }
                let segments = [
                    Segment { master: 1.0 - share, slave: 0.0, law: Law::Dwell },
                    Segment { master: share, slave: track.length / n as f64, law: index_law },
                ];
                let cam =
                    Cam::from_segments(&segments).map_err(|_| ConfigError::Invalid("track.index_share".into()))?;
                Self { kind, cam, master: CamMaster { speed: rate, period: 1.0, ramp_s }, pitch: 0.0 }
            }
            Kind::Flying => {
                if process >= period || process >= track.length {
                    return Err(ConfigError::Invalid("track.process_length_m".into()));
                }
                let segments = [
                    Segment { master: process, slave: process, law: Law::Linear },
                    Segment { master: period - process, slave: track.length - process, law: return_law },
                ];
                let cam =
                    Cam::from_segments(&segments).map_err(|_| ConfigError::Invalid("track.process_length_m".into()))?;
                // One pass is every mover once round: each takes its neighbour's place after a pitch, but the drives' heat and
                // the verdicts per mover need the whole loop.
                Self { kind, cam, master: CamMaster { speed, period, ramp_s }, pitch }
            }
        })
    }

    /// Mover `k` from `start` at the master `m`: [s, s', s'', s'''] over the master.
    pub fn at(&self, k: usize, start: f64, m: f64) -> [f64; 4] {
        let phase = k as f64 * self.pitch;
        let mut c = self.cam.at(m + phase);
        c[0] += start - self.cam.at(phase)[0];
        c
    }
}

/// The ratings the movers' own checks judge (infinite where the config has none).
#[derive(Debug, Clone, Copy)]
struct Limits {
    guide: f64,
    liftoff: f64,
    gap: f64,
    station: f64,
}

/// The load the `JointMachine` drives: the movers on the track.
pub struct Movers {
    pub track: Track,
    /// A mover's body without its magnet plate (whose mass is the joint's rotor inertia), its payload, the plate.
    pub body: f64,
    pub payload: f64,
    /// The mass centre's distance outside the centre line, m.
    pub centre_offset: f64,
    pub plate_mass: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    pub attraction: f64,
    pub g: f64,
    pub wheelbase: f64,
    /// The body's length along the track (for the gaps) and the magnet plate's (for the segments' shares).
    pub length: f64,
    pub plate: f64,
    pub start: Vec<f64>,
    pub cycle: Option<Cycle>,
    /// The cam's master as the controller last asked for it (`cam_at`), f64 bits: where the setpoints stand.
    master: AtomicU64,
    limits: Limits,
}

impl Movers {
    fn n(&self) -> usize {
        self.start.len()
    }
    /// What a mover's body moves along the track: body and payload (the plate is the joint's rotor).
    pub fn moving(&self) -> f64 {
        self.body + self.payload_share * self.payload
    }
    /// What the rollers hold across the track: the whole mover.
    pub fn total(&self) -> f64 {
        self.moving() + self.plate_mass
    }

    /// Mover `k`'s figures at s, v, a: [lateral acceleration, lateral jerk, guide load, lift-off ratio].
    pub fn curve_loads(&self, s: f64, v: f64, a: f64) -> [f64; 4] {
        let (k, dk) = self.track.mean_curvature(s, self.wheelbase);
        // The mass centre runs on R + e at the speed v (1 + e k): v^2 k (1 + e k) across the track.
        let (e, m) = (self.centre_offset, self.total());
        let lateral = v * v * k * (1.0 + e * k);
        let radial = self.attraction - m * lateral;
        let jerk = 2.0 * v * a * (k + e * k * k) + v * v * v * dk * (1.0 + 2.0 * e * k);
        [lateral, jerk, radial.hypot(m * self.g), m * lateral / self.attraction]
    }

    /// The gap from mover `k` to the one ahead of it, m: along the centre line, less a body's length.
    pub fn gap(&self, q: &[f64], k: usize) -> f64 {
        let ahead = if k + 1 < self.n() { q[k + 1] } else { q[0] + self.track.length };
        ahead - q[k] - self.length
    }

    /// While the index cam stands mover `k` at a station: how far it is off the nearest station (its start plus whole
    /// station pitches, so that a pass the controller starts from a station further on counts the same); 0 while it
    /// moves.
    fn station_error(&self, q: &[f64], k: usize) -> f64 {
        match &self.cycle {
            Some(c) if c.kind == Kind::Index => {
                let set = c.at(k, self.start[k], f64::from_bits(self.master.load(Ordering::Relaxed)));
                let (pitch, off) = (c.cam.advance, q[k] - self.start[k]);
                if set[1] == 0.0 { (off - pitch * (off / pitch).round()).abs() } else { 0.0 }
            }
            _ => 0.0,
        }
    }

    /// Mover `k`'s point in the scene and the track's heading there.
    fn place(&self, s: f64) -> ([f64; 3], f64) {
        let (p, theta) = (self.track.point(s), self.track.mean_heading(s, self.wheelbase));
        // Outside the loop: to the right of the direction of travel.
        let out = MOVER_OUT;
        ([p[0] + out * theta.sin(), p[1] - out * theta.cos(), 0.03], theta)
    }

    fn all_checks(&self) -> Vec<RatingCheck> {
        let check = |check, signal: String, motor, limit, key: &str| RatingCheck {
            check,
            signal,
            motor,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(&[key]),
        };
        let mut out = Vec::new();
        let index = self.cycle.as_ref().is_some_and(|c| c.kind == Kind::Index);
        for k in 0..self.n() {
            let id = k + 1;
            let guide = self.limits.guide;
            out.push(check("mover-guide-load", format!("mover.{id}.guide_load"), Some(k), guide, GUIDE));
            let liftoff = self.limits.liftoff;
            out.push(check("curve-holding", format!("mover.{id}.liftoff_ratio"), Some(k), liftoff, LIFTOFF));
            if index {
                let station = self.limits.station;
                out.push(check("station-settling", format!("mover.{id}.station_error"), Some(k), station, STATION));
            }
        }
        // The gap's ratio is the least gap over the rating: a share of 1 of it.
        let gap = if self.limits.gap.is_finite() { 1.0 } else { f64::INFINITY };
        out.push(check("mover-gap", "track.gap_ratio".into(), None, gap, GAP));
        out
    }
}

impl Mechanism for Movers {
    fn linear_motor(&self, _: usize) -> bool {
        true
    }
    /// The mass centre runs at v (1 + e k(s)) with the centre line's speed v: T = m (1 + e k)^2 v^2 / 2, so the mass is
    /// m (1 + e k)^2 and the bias (the energy kept, the clothoid's tangential force) m (1 + e k) e k' v^2. The plate's
    /// inertia stays on the centre line: the plate faces the coils, which lie on it (the drawn mover sits outside it, its
    /// body and payload with it), so only they move out with e.
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let n = self.n();
        mass.fill(0.0);
        bias.fill(0.0);
        for k in 0..n {
            let (c, dc) = self.track.mean_curvature(q[k], self.wheelbase);
            let f = 1.0 + self.centre_offset * c;
            mass[k * n + k] = self.moving() * f * f;
            bias[k] = self.moving() * f * self.centre_offset * dc * qd[k] * qd[k];
        }
    }
    fn potential(&self, _q: &[f64]) -> f64 {
        0.0
    }
    /// For effects.base_compliance, in the track's frame (x, y in its plane, z up): each mover's body and payload at
    /// its mass centre, e outside the centre line square to the body's heading, the mean over its rollers
    /// (`Track::mean_heading`), which turns at the curvature the dynamics have (`mean_curvature`): it runs at
    /// v t + e k v along that heading, v (1 + e k) where the two headings agree (a constant radius, a straight). The
    /// magnet plate on the centre line at the rotor's speed (`rotor_spin`, its mass times that speed), as a linear
    /// motor's forcer. The track lies level: the weight does no work and the first moment stays at its height.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<FrameMomentum> {
        let mut f = FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let (track, e, w) = (&self.track, self.centre_offset, self.wheelbase);
        for k in 0..self.n() {
            let (v, [px, py], [tx, ty]) = (qd[k], track.point(q[k]), track.tangent(q[k]));
            let ((sin, cos), turn) = (track.mean_heading(q[k], w).sin_cos(), track.mean_curvature(q[k], w).0);
            let at = [px + e * sin, py - e * cos, 0.0];
            let speed = [v * (tx + e * turn * cos), v * (ty + e * turn * sin), 0.0];
            sim_components::base::add_point(&mut f, self.moving(), at, speed);
            let plate = [rotor_spin[k] * tx, rotor_spin[k] * ty];
            f.linear[0] += plate[0];
            f.linear[1] += plate[1];
            f.angular[2] += px * plate[1] - py * plate[0];
            // (Its own speed is the rotor's, above.)
            sim_components::base::add_point(&mut f, self.plate_mass, [px, py, 0.0], [0.0; 3]);
        }
        Some(f)
    }
    /// Each mover's own body along its path, and its magnet plate at the rotor's speed: on a base that turns at W and moves
    /// at V a body at p goes at V + W x p, which its path's direction and the plate's turn with (d tangent / ds = curvature x
    /// normal).
    fn on_base(
        &self,
        q: &[f64],
        qd: &[f64],
        rotor_spin: &[f64],
        nu: Option<&[f64; 6]>,
        joints: &mut [OnBase],
        rotors: &mut [OnBase],
    ) -> bool {
        let (track, e, w) = (&self.track, self.centre_offset, self.wheelbase);
        let body =
            |mass: f64, com: V3| Carried { mass, inertia: [[0.0; 3]; 3], com, velocity: [0.0; 3], spin: [0.0; 3] };
        for k in 0..self.n() {
            let ([px, py], [tx, ty]) = (track.point(q[k]), track.tangent(q[k]));
            let ((sin, cos), turn) = (track.mean_heading(q[k], w).sin_cos(), track.mean_curvature(q[k], w).0);
            let way = [tx + e * turn * cos, ty + e * turn * sin, 0.0];
            let mover = body(self.moving(), [px + e * sin, py - e * cos, 0.0]);
            let (plate, along) = (body(1.0, [px, py, 0.0]), [tx, ty, 0.0]);
            joints[k].momentum = mover.momentum((way, [0.0; 3]));
            rotors[k].momentum = plate.momentum((along, [0.0; 3]));
            if let Some(nu) = nu {
                let carried = add([nu[0], nu[1], nu[2]], cross([nu[3], nu[4], nu[5]], plate.com));
                let bend = track.curvature(q[k]) * (tx * carried[1] - ty * carried[0]);
                rotors[k].force = qd[k] * bend;
                joints[k].force = dot(way, mover.turning(nu).0) + self.plate_mass * dot(along, plate.turning(nu).0)
                    - rotor_spin[k] * bend;
            }
        }
        true
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }

    fn cam(&self) -> Option<CamMaster> {
        self.cycle.as_ref().map(|c| c.master)
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        let Some(cycle) = &self.cycle else { return };
        self.master.store(master.to_bits(), Ordering::Relaxed);
        for (k, o) in out.iter_mut().enumerate().take(self.n()) {
            *o = cycle.at(k, self.start[k], master);
        }
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        let (cycle, start) = (self.cycle.clone()?, self.start.clone());
        Some(std::sync::Arc::new(move |master, out: &mut [[f64; 4]]| {
            for (k, o) in out.iter_mut().enumerate().take(start.len()) {
                *o = cycle.at(k, start[k], master);
            }
        }))
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for k in 0..self.n() {
            let (id, key) = (k + 1, MOVER_KEYS[k]);
            for (what, quantity, unit) in [
                ("track_position", "quantity-track-position", "m"),
                ("lateral_acceleration", "quantity-lateral-acceleration", "m/s²"),
                ("lateral_jerk", "quantity-lateral-jerk", "m/s³"),
                ("guide_load", "quantity-guide-load", "N"),
                ("liftoff_ratio", "quantity-liftoff-ratio", ""),
                ("gap_ahead", "quantity-gap-ahead", "m"),
                ("station_error", "quantity-station-error", "m"),
            ] {
                out.push(SignalInfo::new(format!("mover.{id}.{what}"), key, quantity, unit));
            }
        }
        out.push(SignalInfo::new("track.min_gap", "group-track", "quantity-min-gap", "m"));
        out.push(SignalInfo::new("track.gap_ratio", "group-track", "quantity-gap-ratio", ""));
        out
    }
    fn signals(&self, q: &[f64], qd: &[f64], qdd: &[f64], _force: &[f64], out: &mut Vec<f64>) {
        let mut least = f64::INFINITY;
        for k in 0..self.n() {
            let [lateral, jerk, guide, lift] = self.curve_loads(q[k], qd[k], qdd[k]);
            let gap = self.gap(q, k);
            least = least.min(gap);
            out.extend([self.track.wrap(q[k]).0, lateral, jerk, guide, lift, gap, self.station_error(q, k)]);
        }
        let limit = if self.limits.gap.is_finite() { self.limits.gap } else { 0.0 };
        out.push(least);
        out.push(if least > 0.0 { (limit / least).min(1e9) } else { 1e9 });
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        self.all_checks().into_iter().filter(|c| c.limit.is_finite()).collect()
    }

    /// A pose that puts a mover on the one ahead of it (closer than a body's length along the loop) cannot be stood in.
    fn unreachable(&self, tool: &[f64], _slack: f64) -> Option<&'static str> {
        let n = self.n().min(tool.len());
        let behind = (0..n).any(|k| self.gap(tool, k) < 0.0);
        behind.then_some("error-target-out-of-range")
    }

    fn collision_parts(&self) -> &'static [&'static str] {
        &[sim_core::scene::MOTOR_PART, "payload"]
    }

    /// From above: the motor segments along the centre line (`MoverTrack::scene` shades them by their warmth) and the rail
    /// outside them on the machine's bed; the movers on the rail as the motor parts (their coils' warmth shows on them), each on
    /// its rollers, its magnets along the segments, with its payload. A mover stands as its rollers do.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        use sim_core::draw;
        let t = &self.track;
        let at = |s: f64| {
            let p = t.point(s);
            [p[0], p[1], 0.0]
        };
        let beside = |s: f64, away: f64, z: f64| {
            let (p, theta) = (t.point(s), t.heading(s));
            [p[0] + away * theta.sin(), p[1] - away * theta.cos(), z]
        };
        let (steel, grey) = ([0.7, 0.7, 0.74], [0.62, 0.64, 0.68]);
        // From one curve's outermost point to the other's, half a curve's length from its start.
        let ends = [t.straight + 0.5 * t.curve, 2.0 * t.straight + 1.5 * t.curve].map(|s| t.point(s)[0]);
        let size = [(ends[0] - ends[1]).abs() + 0.2, t.width + 0.2, 0.03];
        let middle = [0.5 * (ends[0] + ends[1]), 0.5 * t.width, -0.027];
        out.parts.push(Part::new("bed", Shape::Box { size }, middle, grey));
        for j in 0..t.segments.len() {
            let (start, end) = t.segment(j);
            let strips = if t.is_curve(j) { CURVE_STRIPS } else { 1 };
            let colour = if j % 2 == 0 { [0.3, 0.32, 0.36] } else { [0.4, 0.42, 0.46] };
            for i in 0..strips {
                let (a, b) = (
                    start + (end - start) * i as f64 / strips as f64,
                    start + (end - start) * (i + 1) as f64 / strips as f64,
                );
                out.parts.push(Part::new("segment", Shape::Segment { to: at(b), width: 0.04 }, at(a), colour));
                let foot = Shape::Segment { to: beside(b, 0.0, -0.006), width: 0.02 };
                out.parts.push(Part::new("segment-foot", foot, beside(a, 0.0, -0.006), grey).seen());
                let rail = Shape::Segment { to: beside(b, RAIL_OUT, -0.005), width: 0.012 };
                out.parts.push(Part::new("rail", rail, beside(a, RAIL_OUT, -0.005), steel));
            }
            let middle = 0.5 * (start + end);
            // Its cable goes down through the bed.
            let way = [
                beside(middle, -0.018, 0.0),
                beside(middle, -0.045, 0.002),
                beside(middle, -0.056, -0.004),
                beside(middle, -0.056, -0.0165),
            ];
            draw::motor_cable(&mut out.parts, &way);
        }
        self.solids(q, rotors, rotor_speeds, out);
    }
    /// The movers alone: the live check of the obstacles looks at them every step.
    fn solids(&self, q: &[f64], _: &[f64], _: &[f64], out: &mut Scene) {
        use sim_core::draw::{FLAT, about, add, apply};
        let steel = [0.7, 0.7, 0.74];
        let colours = [[0.85, 0.45, 0.1], [0.2, 0.5, 0.85], [0.25, 0.7, 0.3], [0.8, 0.25, 0.3], [0.6, 0.35, 0.75]];
        for (k, &s) in q.iter().enumerate().take(self.n()) {
            let (p, theta) = self.place(s);
            let rot = about([0.0, 0.0, 1.0], theta);
            // Along the mover, out of the loop and up from its middle.
            let on = |along: f64, away: f64, up: f64| add(p, apply(&rot, [along, -away, up]));
            let body = Shape::Box { size: [self.length, 0.06, 0.05] };
            let part = Part::new(sim_core::scene::MOTOR_PART, body, p, colours[k % colours.len()]);
            out.parts.push(part.facing(rot));
            let plate = Shape::Box { size: [self.plate, 0.03, 0.003] };
            out.parts.push(Part::new("magnets", plate, on(0.0, -0.015, -0.0265), steel).facing(rot).seen());
            for along in [-0.5 * self.wheelbase, 0.5 * self.wheelbase] {
                for side in [-1.0, 1.0] {
                    // A roller rolls along the rail's flank, the outer ones clockwise seen from above.
                    let roller = Shape::Cylinder { radius: 0.007, length: 0.01 };
                    let at = on(along, RAIL_OUT - MOVER_OUT + side * 0.013, -0.034);
                    let part = Part::new("roller", roller, at, [0.15; 3]).facing(FLAT);
                    out.parts.push(part.turned(side * s / 0.007).seen());
                }
            }
            if self.payload_share > 0.0 && self.payload > 0.0 {
                let load = Shape::Box { size: [0.04, 0.04, 0.04] };
                out.parts.push(Part::new("payload", load, on(0.0, 0.0, 0.045), [0.2, 0.7, 0.3]).facing(rot));
            }
        }
    }
    /// On each mover its coils' push along the track, and its rail: what keeps it on the curve and carries its weight, less the
    /// friction along it.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let sim_components::chain::Moving { q, qd, qdd, force, .. } = moving;
        let e = self.centre_offset;
        for k in 0..self.n() {
            let ((p, theta), v) = (self.place(q[k]), qd[k]);
            let (turn, change) = self.track.mean_curvature(q[k], self.wheelbase);
            let (sin, cos) = theta.sin_cos();
            let along = qdd[k] * (1.0 + e * turn) + e * change * v * v;
            let inward = v * v * turn * (1.0 + e * turn);
            let m = self.moving();
            let push = [force[k] * cos, force[k] * sin, 0.0];
            let needed = [m * (along * cos - inward * sin), m * (along * sin + inward * cos), m * self.g];
            let rail = std::array::from_fn(|i| needed[i] - push[i]);
            out.push(sim_core::Arrow { pos: p, force: push, owner_key: "force-drive" });
            out.push(sim_core::Arrow { pos: [p[0], p[1], 0.0], force: rail, owner_key: "force-guide" });
        }
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some(self.place(tool[0]).0)
    }
}

/// The machine: the movers' `JointMachine`, with the coils' currents and the segments' warmth around it.
pub struct MoverTrack {
    pub inner: JointMachine<Movers>,
    inner_base: usize,
    inner_memory: usize,
    /// The drive as the controller reads it: `current_for` gives the current of a force with the torque constant
    /// falling towards the maximum current (`effects.torque_saturation`).
    drive: DriveParams,
    resistance: f64,
    thermal_resistance: f64,
    time_constant: f64,
    /// The averaging time of the settled rise: one pass of the cycle (1 s without a cam).
    window: f64,
    current_limit: f64,
    rise_limit: f64,
    /// Per segment: its temperature rise, and the rise its loss of about the last pass settles at, K.
    pub rises: Vec<f64>,
    pub settled: Vec<f64>,
    /// Per segment the loss energy of the last window in `BINS` bins (ring, `cursor` the newest, `fill` s of it written).
    energy: Vec<f64>,
    cursor: usize,
    fill: f64,
    /// The motor forces of the last `derivatives`: those of the step (`after_step` warms the segments with them).
    last_force: Mutex<Vec<f64>>,
    /// Per segment the share of the force constant its coils have lost (`segment.<n>`/`force_loss`), 0 whole and 1 dead.
    segment_loss: Vec<f64>,
}

impl MoverTrack {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let track = Track::new(
            cfg.positive("track.straight_m")?,
            cfg.positive("track.module_m")?,
            cfg.positive("track.curve_radius_m")?,
            cfg.non_negative("track.clothoid_m")?,
        )?;
        let start = cfg.f64s("start.pose")?;
        let n = start.len();
        let length = cfg.positive("mover.length_m")?;
        if n == 0
            || n > MAX_MOVERS
            || start.windows(2).any(|w| w[1] - w[0] < length)
            || start[n - 1] - start[0] > track.length - length
        {
            return Err(ConfigError::Invalid("start.pose".into()));
        }
        let mut joint = RotaryJoint::linear_from_config(cfg)?;
        let motor = LinearMotor::from_config(cfg)?;
        joint.ripple.cogging_order = motor.cogging_order();
        if cfg.bool("effects.joint_friction")? {
            let pressed = cfg.non_negative("linear_motor.guide_friction_coefficient")? * motor.attraction;
            joint.friction.coulomb += pressed;
            if joint.friction.presliding > 0.0 {
                joint.friction.stiction += pressed;
            }
        }
        // A closed track has no ends: no stops (slide.stroke_m is read, not used).
        joint.range = (-1e12, 1e12);
        let cycle = Cycle::from_config(cfg, &track, n)?;
        let rating = |key: &str| cfg.f64(key).unwrap_or(f64::INFINITY);
        let movers = Movers {
            body: cfg.positive("mass.mover_kg")?,
            payload: if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 },
            centre_offset: cfg.f64("mass.centre_offset_m")?,
            plate_mass: joint.rotor_inertia,
            payload_share: 1.0,
            attraction: motor.attraction.max(1e-9),
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            wheelbase: cfg.non_negative("mover.wheelbase_m")?,
            length,
            plate: cfg.positive("mover.magnet_length_m")?,
            start,
            cycle: if cfg.bool("cam.run")? { Some(cycle) } else { None },
            master: AtomicU64::new(0f64.to_bits()),
            limits: Limits {
                guide: rating(GUIDE),
                liftoff: rating(LIFTOFF),
                gap: rating(GAP),
                station: rating(STATION),
            },
            track,
        };
        // Each mover's axis its own limits, `axis.s<k>.max_*`, as every machine's axes have theirs. Its range spans its
        // cycle's targets, BEHIND m behind and AHEAD m ahead of them (a cam runs on beyond it anyway): each mover's range
        // its own stretch of the loop, so that the middles of the ranges keep the movers in order and apart, and the
        // middles of the box's faces too (the shipped movers 0.103 m apart there); two poses in it are never a whole loop
        // apart, the same place on the track. Poses that put movers on each other are `unreachable`. The start pose
        // widens a range only as far as it lies outside it (a cam's start, a cycle cut short), without the reach: a start
        // pose on a range's end moves no range, as on every machine.
        let mut stretch: Vec<Vec<f64>> = cfg
            .array("cycle.segment")
            .map(|segments| {
                let targets = segments.iter().filter_map(|s| s.get("target")?.as_array());
                targets
                    .map(|t| t.iter().filter_map(|v| v.as_float()).collect())
                    .filter(|t: &Vec<f64>| t.len() == n)
                    .collect()
            })
            .unwrap_or_default();
        if stretch.is_empty() {
            stretch.push(movers.start.clone());
        }
        let reach = |k: usize, pick: fn(f64, f64) -> f64, by: f64| {
            pick(stretch.iter().map(|t| t[k]).reduce(pick).unwrap_or(0.0) + by, movers.start[k])
        };
        let get = |k: usize, what: &str, rate: &str| cfg.positive(&format!("axis.{}.max_{what}_m_{rate}", AXIS_IDS[k]));
        let axes = (0..n)
            .map(|k| -> Result<AxisInfo, ConfigError> {
                Ok(AxisInfo {
                    id: AXIS_IDS[k],
                    key: AXIS_KEYS[k],
                    unit: "m",
                    min: reach(k, f64::min, -BEHIND),
                    max: reach(k, f64::max, AHEAD),
                    max_vel: get(k, "velocity", "s")?,
                    max_acc: get(k, "acceleration", "s2")?,
                    max_jerk: get(k, "jerk", "s3")?,
                })
            })
            .collect::<Result<_, _>>()?;
        let specs = (0..n)
            .map(|k| JointSpec {
                drive: joint.clone(),
                id: MOTOR_IDS[k],
                key: MOVER_KEYS[k],
                gear_lever: None,
                unit: "m",
            })
            .collect();
        let motors = (0..n).map(|k| MotorInfo { id: MOTOR_IDS[k], key: MOTOR_KEYS[k] }).collect();
        let window = movers.cycle.as_ref().map_or(1.0, |c| c.master.period / c.master.speed);
        let inner = JointMachine::new(
            movers,
            specs,
            cfg.bool("effects.joint_elasticity")?,
            ThermalFeedback::from_config(cfg)?,
            axes,
            motors,
        );
        let segments = inner.mechanism.track.segments.len();
        let mut m = Self {
            inner_base: 0,
            inner_memory: inner.memory().len(),
            inner,
            // The base step and velocity cycle only set the filters, which `current_for` does not use.
            drive: DriveParams::from_config(cfg, 1.0, 1.0)?,
            resistance: cfg.non_negative("motor.resistance_ohm")?,
            thermal_resistance: cfg.positive("segment.thermal_resistance_k_w")?,
            time_constant: cfg.positive("segment.thermal_time_constant_s")?,
            window,
            current_limit: rating("ratings.segment_max_current_a"),
            rise_limit: rating("ratings.segment_max_rise_k"),
            rises: vec![0.0; segments],
            segment_loss: vec![0.0; segments],
            settled: vec![0.0; segments],
            energy: vec![0.0; segments * BINS],
            cursor: 0,
            fill: 0.0,
            last_force: Mutex::new(vec![0.0; n]),
        };
        let (mut state, mut torque) = (Vec::new(), vec![0.0; n]);
        m.inner.equilibrium(&m.inner.mechanism.start.clone(), &mut state, &mut torque);
        let mut signals = Vec::new();
        m.inner.base_signals(&state, &torque, &mut signals);
        m.inner_base = signals.len();
        Ok(m)
    }

    pub fn movers(&self) -> &Movers {
        &self.inner.mechanism
    }

    /// Per segment its current (A, the movers' currents for their forces, `DriveParams::current_for`, in their plates' shares on it) and its copper loss (W), at the
    /// movers' positions `q` and motor forces `force`.
    pub fn segment_load(&self, q: &[f64], force: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let t = &self.movers().track;
        let (mut current, mut loss) = (vec![0.0; t.segments.len()], vec![0.0; t.segments.len()]);
        for (k, f) in force.iter().enumerate() {
            let i = self.drive.current_for(*f);
            for j in 0..t.segments.len() {
                let share = t.share(q[k], self.movers().plate, j);
                current[j] += share * i.abs();
                loss[j] += share * self.resistance * i * i;
            }
        }
        (current, loss)
    }

    fn positions(&self, s: &[f64]) -> Vec<f64> {
        let n = self.movers().n();
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        self.inner.tool_state(s, &mut pos, &mut vel);
        pos
    }

    /// The segments judged by the highest of them (`track.max_segment_current`, `track.max_settled_rise`): one verdict
    /// each, as a check without a motor is one row of the verdicts.
    fn own_checks(&self) -> Vec<RatingCheck> {
        let check = |check, signal: &str, limit, key: &str| RatingCheck {
            check,
            signal: signal.into(),
            motor: None,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(&[key]),
        };
        [
            check("segment-current", "track.max_segment_current", self.current_limit, "ratings.segment_max_current_a"),
            check("segment-temperature", "track.max_settled_rise", self.rise_limit, "ratings.segment_max_rise_k"),
        ]
        .into_iter()
        .filter(|c| c.limit.is_finite())
        .collect()
    }
}

impl Machine for MoverTrack {
    fn own_legs(&self) -> bool {
        self.inner.own_legs()
    }
    fn behind_gearbox_efficiency(&self, motor: usize) -> f64 {
        self.inner.behind_gearbox_efficiency(motor)
    }
    fn leg_lines(&self, tool_pose: &[f64]) -> Vec<sim_core::Leg> {
        self.inner.leg_lines(tool_pose)
    }
    fn frame_momentum(&self, state: &[f64]) -> Option<FrameMomentum> {
        self.inner.frame_momentum(state)
    }
    fn speed_mass(&self, state: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        self.inner.speed_mass(state, speeds, out)
    }
    fn speed_momenta(
        &self,
        s: &[f64],
        speeds: &[usize],
        nu: Option<&[f64; 6]>,
        out: &mut [[f64; 6]],
        turning: &mut [f64],
    ) -> bool {
        self.inner.speed_momenta(s, speeds, nu, out, turning)
    }
    fn base_shift(&self, tool_pose: &[f64], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) {
        self.inner.base_shift(tool_pose, pivot, shift, out)
    }
    fn tool_place(&self, tool_pose: &[f64]) -> [f64; 3] {
        self.inner.tool_place(tool_pose)
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let mut out = self.inner.rating_checks();
        out.extend(self.own_checks());
        out
    }
    fn axes(&self) -> &[AxisInfo] {
        self.inner.axes()
    }
    fn motors(&self) -> &[MotorInfo] {
        self.inner.motors()
    }
    fn motor_linear(&self, motor: usize) -> bool {
        self.inner.motor_linear(motor)
    }
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        self.inner.rigid_model()
    }
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        self.inner.inverse(tool, motors)
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        self.inner.forward(motors, tool)
    }
    fn state_len(&self) -> usize {
        self.inner.state_len()
    }
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        self.inner.equilibrium(tool, state, torque)
    }
    fn derivatives(&self, state: &[f64], torque: &[f64], out: &mut [f64]) {
        if let Ok(mut last) = self.last_force.lock() {
            last.copy_from_slice(torque);
        }
        self.inner.derivatives(state, torque, out)
    }
    fn tool_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.tool_state(state, pos, vel)
    }
    fn set_tool_velocity(&self, state: &mut [f64], vel: &[f64]) {
        self.inner.set_tool_velocity(state, vel)
    }
    fn motor_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.motor_state(state, pos, vel)
    }
    fn feedforward_torque(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut [f64]) {
        self.inner.feedforward_torque(tool_pos, tool_acc, out)
    }
    fn feedforward_torque_moving(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut [f64]) {
        self.inner.feedforward_torque_moving(tool_pos, tool_vel, tool_acc, out)
    }
    fn rigid_motor_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.rigid_motor_torque(angle, speed, acc, out)
    }
    fn process_motor_torque(&self, angle: &[f64], speed: &[f64], out: &mut [f64]) {
        self.inner.process_motor_torque(angle, speed, out)
    }
    fn twist(&self, torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.twist(torque, acc, out)
    }
    fn rigid_split_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], rotor_acc: &[f64], out: &mut [f64]) {
        self.inner.rigid_split_torque(angle, speed, acc, rotor_acc, out)
    }
    fn rigid_tensions(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        self.inner.rigid_tensions(tool_pos, tool_acc, out)
    }
    fn rigid_tensions_moving(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        self.inner.rigid_tensions_moving(tool_pos, tool_vel, tool_acc, out)
    }
    fn rigid_guide_loads(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut Vec<[f64; 2]>) {
        self.inner.rigid_guide_loads(tool_pos, tool_acc, out)
    }
    fn steady_friction(&self, tool_pos: &[f64], tool_vel: &[f64], out: &mut [f64]) {
        self.inner.steady_friction(tool_pos, tool_vel, out)
    }
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        acc: &[f64],
        dt: f64,
        bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        self.inner.planned_friction(pos, vel, acc, dt, bristles, out)
    }
    fn rigid_friction(&self, tool_pos: &[f64], tool_dir: &[f64], out: &mut Vec<[f64; 2]>) {
        self.inner.rigid_friction(tool_pos, tool_dir, out)
    }
    fn rigid_friction_rise(&self, tool_pos: &[f64], tool_dir: &[f64], out: &mut Vec<Vec<[f64; 2]>>) {
        self.inner.rigid_friction_rise(tool_pos, tool_dir, out)
    }
    /// The inner machine's, but NaN for the station error (a mover's error while its cam stands, which no planned pose
    /// has), then NaN for each own check (the rigid model tells no segment's warmth).
    fn rigid_checks(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        let start = out.len();
        self.inner.rigid_checks(tool_pos, tool_vel, tool_acc, out);
        for (check, value) in self.inner.rating_checks().iter().zip(&mut out[start..]) {
            if check.check == "station-settling" {
                *value = f64::NAN;
            }
        }
        out.extend(self.own_checks().iter().map(|_| f64::NAN));
    }
    fn energy(&self, state: &[f64]) -> f64 {
        self.inner.energy(state)
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.inner.set_payload_attached(attached)
    }
    fn set_payload_share(&mut self, share: f64) {
        self.inner.set_payload_share(share)
    }
    fn links(&self) -> Vec<String> {
        self.inner.links()
    }
    fn set_link_change(&mut self, link: usize, factor: f64, moment: [f64; 3]) {
        self.inner.set_link_change(link, factor, moment)
    }
    fn set_dwelling(&mut self, dwelling: bool) {
        self.inner.set_dwelling(dwelling)
    }
    fn set_feed_force(&mut self, force: Option<&[f64]>) {
        self.inner.set_feed_force(force)
    }
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.inner.set_tool_force(force)
    }
    fn set_axis_force(&mut self, force: &[f64]) -> bool {
        self.inner.set_axis_force(force)
    }
    fn axis_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.axis_state(state, pos, vel)
    }
    fn axis_drive(&self, tool_pose: &[f64]) -> Option<sim_core::AxisDrive> {
        self.inner.axis_drive(tool_pose)
    }
    fn scale_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.scale_state(state, pos, vel)
    }
    fn twist_at(&self, angle: &[f64], torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.twist_at(angle, torque, acc, out)
    }
    fn tension_band(&self) -> Option<[f64; 2]> {
        self.inner.tension_band()
    }
    fn contact_axes(&self) -> usize {
        self.inner.contact_axes()
    }
    fn contact_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.contact_state(state, pos, vel)
    }
    fn contact_placed(&self, state: &[f64], at: &[f64], out: &mut Vec<f64>) {
        self.inner.contact_placed(state, at, out)
    }
    fn contact_tool(&self, state: &[f64], at: &[f64], tool: &mut [f64]) {
        self.inner.contact_tool(state, at, tool)
    }
    fn push_substeps(&self) -> u32 {
        self.inner.push_substeps()
    }
    fn loose_states(&self) -> Option<usize> {
        self.inner.loose_states()
    }
    fn breakage(&self) -> Vec<f64> {
        self.inner.breakage()
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.inner.set_breakage(breakage)
    }
    fn take_fault_energy(&mut self) -> f64 {
        self.inner.take_fault_energy()
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        self.inner.loose()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        self.inner.loose_mut()
    }
    fn fault_event(&mut self, state: &mut [f64], part: &str, kind: &str, severity: f64) {
        self.inner.fault_event(state, part, kind, severity)
    }
    fn shake_floor(&mut self, state: &[f64], place: f64, speed: f64) -> Option<f64> {
        self.inner.shake_floor(state, place, speed)
    }
    fn thermal_values(&self, id: &str) -> Option<(f64, f64)> {
        self.inner.thermal_values(id)
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.inner.set_brake_engaged(engaged)
    }
    fn set_tool_setpoint(&mut self, setpoint: Option<[&[f64]; 3]>) {
        self.inner.set_tool_setpoint(setpoint)
    }
    fn own_errors(&self, out: &mut [f64]) {
        self.inner.own_errors(out)
    }
    fn base_ride(&self, state: &[f64], along: &[f64], dir: [f64; 3]) -> Option<(Vec<f64>, [f64; 3])> {
        self.inner.base_ride(state, along, dir)
    }
    fn substeps_wanted(&self, state: &[f64], torque: &[f64], dt: f64, substeps: u32) -> u32 {
        self.inner.substeps_wanted(state, torque, dt, substeps)
    }
    fn valves(&self) -> Vec<(String, f64)> {
        self.inner.valves()
    }
    fn set_valve(&mut self, valve: usize, command: f64) {
        self.inner.set_valve(valve, command)
    }
    fn end_sensors(&self, valve: usize) -> [bool; 2] {
        self.inner.end_sensors(valve)
    }
    /// The inner machine's, then each segment's warmth: the rise moves towards R_th P over the thermal time constant
    /// (first order, the loss of the step's forces held over it, exact for a held input, as `sim` warms the parts); the
    /// settled rise is R_th times the loss averaged over the last pass (a moving average of the energy in `BINS` bins).
    fn fall(&mut self, state: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        self.inner.fall(state, dt, around);
    }
    fn after_step(&mut self, state: &mut [f64], dt: f64) {
        self.inner.after_step(state, dt);
        let force = self.last_force.lock().map(|f| f.clone()).unwrap_or_default();
        if force.len() != self.movers().n() {
            return;
        }
        let (_, loss) = self.segment_load(&self.positions(state), &force);
        let slow = 1.0 - (-dt / self.time_constant).exp();
        // BINS - 1 whole bins make the window; the newest is being filled, so the oldest counts by what is left of it.
        let bin = self.window / (BINS - 1) as f64;
        for (j, p) in loss.iter().enumerate() {
            self.rises[j] += slow * (self.thermal_resistance * p - self.rises[j]);
            let ring = &mut self.energy[j * BINS..(j + 1) * BINS];
            if dt >= self.window {
                // A step longer than the window replaces the whole history.
                ring.fill(p * bin);
                ring[self.cursor] = 0.0;
            }
        }
        // The window as BINS bins of energy; the newest is partly filled, the average runs over what the ring covers.
        let mut left = if dt >= self.window { 0.0 } else { dt };
        if dt >= self.window {
            self.fill = 0.0;
        }
        while left > 1e-15 {
            let take = left.min(bin - self.fill);
            for (j, p) in loss.iter().enumerate() {
                self.energy[j * BINS + self.cursor] += p * take;
            }
            (self.fill, left) = (self.fill + take, left - take);
            if self.fill >= bin * (1.0 - 1e-12) {
                self.cursor = (self.cursor + 1) % BINS;
                self.fill = 0.0;
                for j in 0..self.rises.len() {
                    self.energy[j * BINS + self.cursor] = 0.0;
                }
            }
        }
        let (oldest, gone) = ((self.cursor + 1) % BINS, self.fill / bin);
        for j in 0..self.rises.len() {
            let ring = &self.energy[j * BINS..(j + 1) * BINS];
            let sum: f64 = ring.iter().sum::<f64>() - gone * ring[oldest];
            self.settled[j] = self.thermal_resistance * sum / self.window;
        }
    }
    fn memory(&self) -> Vec<f64> {
        [
            self.inner.memory(),
            self.rises.clone(),
            self.settled.clone(),
            self.energy.clone(),
            vec![self.cursor as f64, self.fill],
        ]
        .concat()
    }
    fn set_memory(&mut self, memory: &[f64]) {
        let (inner, own) = memory.split_at(self.inner_memory.min(memory.len()));
        self.inner.set_memory(inner);
        let n = self.rises.len();
        if own.len() == 2 * n + n * BINS + 2 {
            self.rises.copy_from_slice(&own[..n]);
            self.settled.copy_from_slice(&own[n..2 * n]);
            self.energy.copy_from_slice(&own[2 * n..2 * n + n * BINS]);
            (self.cursor, self.fill) = (own[2 * n + n * BINS] as usize % BINS, own[2 * n + n * BINS + 1]);
        }
    }
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        self.inner.set_part_temperatures(rises)
    }
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let mut parts = self.inner.fault_parts();
        parts.extend((1..=self.segment_loss.len()).map(|n| sim_core::FaultPart {
            id: format!("segment.{n}"),
            kinds: vec!["force_loss"],
            needs: None,
        }));
        parts
    }
    /// A segment's `force_loss` is the share of the force constant its coils have lost, the severity itself (1 is a dead
    /// segment): a mover over it gets `1 - loss` of the force for its current, by the share of its plate over the segment.
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        let segment = part.strip_prefix("segment.").and_then(|n| n.parse::<usize>().ok());
        match segment.filter(|n| (1..=self.segment_loss.len()).contains(n)) {
            Some(n) if kind == "force_loss" => {
                self.segment_loss[n - 1] = severity;
                true
            }
            Some(_) => false,
            None => self.inner.set_fault(part, kind, severity),
        }
    }
    fn motor_flux_loss(&self, s: &[f64]) -> Vec<f64> {
        if self.segment_loss.iter().all(|l| *l == 0.0) {
            return Vec::new();
        }
        let (track, plate) = (&self.movers().track, self.movers().plate);
        self.positions(s)
            .iter()
            .map(|q| self.segment_loss.iter().enumerate().map(|(j, l)| l * track.share(*q, plate, j)).sum())
            .collect()
    }
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.modes(tool_pose).first().map(|m| m.hz)
    }
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        self.inner.mode_shape(tool_pose)
    }
    /// With the motors held, as `Machine::modes` has them and the planner's `trains`: each mover's body and payload on
    /// its coupling to the held plate, sqrt(k / m (1 + e k)^2) (694.28 Hz on the shipped mover, its damping c w / 2k).
    /// `JointMachine` lists two movers and more so (`held_modes`), one alone as a single joint's two-mass mode with the
    /// plate free (1736.39 Hz), which the shaper then followed while the plan's train was the held one.
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        if self.movers().n() > 1 {
            return self.inner.modes(tool_pose);
        }
        // Rigid couplings: none, as for six.
        if !self.inner.elastic {
            return Vec::new();
        }
        let (mut mass, mut bias) = ([0.0], [0.0]);
        self.movers().dynamics(tool_pose, &[0.0], &mut mass, &mut bias);
        let gear = self.inner.joints[0].drive.gearbox.at(tool_pose[0]);
        let w = (gear.stiffness / mass[0]).sqrt();
        vec![Mode { hz: w / TAU, damping: gear.damping_at(w) * w / (2.0 * gear.stiffness) }]
    }
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        if self.movers().n() > 1 {
            return self.inner.mode_shapes(tool_pose);
        }
        let body: Vec<f64> = (0..self.state_len()).map(|i| f64::from(i == 0)).collect();
        self.modes(tool_pose).into_iter().map(|mode| (mode, body.clone())).collect()
    }
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        self.inner.trains(tool_pose)
    }
    fn belt_wraps(&self, tool_pose: &[f64]) -> Vec<f64> {
        self.inner.belt_wraps(tool_pose)
    }
    fn unreachable(&self, tool_pose: &[f64], slack: f64) -> Option<&'static str> {
        self.inner.unreachable(tool_pose, slack)
    }
    fn refuses_pick(&self, tool_pose: &[f64]) -> Option<&'static str> {
        self.inner.refuses_pick(tool_pose)
    }
    fn condition(&self, tool_pose: &[f64]) -> Option<f64> {
        self.inner.condition(tool_pose)
    }
    fn setpoint_slack(&self) -> f64 {
        self.inner.setpoint_slack()
    }
    fn set_balance(&mut self, items: Vec<sim_core::balance::Balancer>) -> Result<(), String> {
        self.inner.set_balance(items)
    }
    fn cam(&self) -> Option<CamMaster> {
        self.inner.cam()
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        self.inner.cam_at(master, out)
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        self.inner.cam_curve()
    }
    fn gantry_motors(&self) -> Option<[usize; 2]> {
        self.inner.gantry_motors()
    }
    /// The inner machine's base signals, then per segment its current, copper loss, temperature rise and settled rise,
    /// the highest current and settled rise of them, then the inner machine's effect signals.
    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut infos = self.inner.signal_infos();
        let own = (1..=self.rises.len()).flat_map(|id| {
            [
                ("current", "quantity-segment-current", "A"),
                ("copper_loss", "quantity-copper-loss", "W"),
                ("temperature_rise", "quantity-segment-rise", "K"),
                ("settled_rise", "quantity-segment-settled-rise", "K"),
            ]
            .map(|(what, quantity, unit)| {
                SignalInfo::new(format!("segment.{id}.{what}"), &format!("segment-{id}"), quantity, unit)
            })
        });
        let highest = [
            SignalInfo::new("track.max_segment_current", "group-track", "quantity-segment-current", "A"),
            SignalInfo::new("track.max_settled_rise", "group-track", "quantity-segment-settled-rise", "K"),
        ];
        infos.splice(self.inner_base..self.inner_base, own.chain(highest));
        infos
    }
    fn base_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.base_signals(state, torque, out);
        let (current, loss) = self.segment_load(&self.positions(state), torque);
        for j in 0..self.rises.len() {
            out.extend([current[j], loss[j], self.rises[j], self.settled[j]]);
        }
        out.push(current.iter().fold(0.0, |a: f64, b| a.max(*b)));
        out.push(self.settled.iter().fold(0.0, |a: f64, b| a.max(*b)));
    }
    fn gear_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.gear_signals(state, torque, out)
    }
    fn effect_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.effect_signals(state, torque, out)
    }
    fn loss_powers(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.loss_powers(state, torque, out)
    }
    /// The movers' scene, each segment shaded by its temperature rise over its rating, and each mover's speed.
    fn scene(&self, state: &[f64], out: &mut Scene) {
        self.inner.scene(state, out);
        let t = &self.movers().track;
        let limit = if self.rise_limit.is_finite() { self.rise_limit } else { 60.0 };
        let shades: Vec<f32> = (0..t.segments.len())
            .flat_map(|j| {
                let shade = (self.rises[j] / limit).clamp(-1.0, 1.0) as f32;
                std::iter::repeat_n(shade, if t.is_curve(j) { CURVE_STRIPS } else { 1 })
            })
            .collect();
        out.parts.iter_mut().filter(|p| p.id == "segment").zip(shades).for_each(|(p, shade)| p.highlight = shade);
        let n = self.movers().n();
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        self.inner.tool_state(state, &mut pos, &mut vel);
        for k in 0..n {
            let (p, _) = self.movers().place(pos[k]);
            out.labels.push(Label {
                pos: [p[0], p[1], p[2] + 0.1],
                owner_key: MOVER_KEYS[k],
                value: vel[k],
                unit_key: "unit-m-s",
                decimals: 2,
            });
        }
    }
    fn forces(&self, state: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        self.inner.forces(state, torque, out);
    }
    fn stresses(&self, state: &[f64], torque: &[f64], parts: &mut [sim_core::Part]) {
        self.inner.stresses(state, torque, parts);
    }
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        self.inner.scene_point(tool_pose)
    }
    fn collision_bodies(&self, state: &[f64]) -> Vec<sim_core::Aabb> {
        self.inner.collision_bodies(state)
    }
    fn collision_turns(&self, state: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        self.inner.collision_turns(state)
    }
    fn collision_capsules(&self, state: &[f64]) -> Vec<sim_core::Capsule> {
        self.inner.collision_capsules(state)
    }
    fn self_collision_capsules(&self, state: &[f64]) -> Vec<sim_core::Capsule> {
        self.inner.self_collision_capsules(state)
    }
    fn connected_bodies(&self, state: &[f64], boxes: usize, capsules: usize) -> Option<Vec<(usize, usize)>> {
        self.inner.connected_bodies(state, boxes, capsules)
    }
    fn own_parts(&self, state: &[f64]) -> sim_core::OwnParts {
        self.inner.own_parts(state)
    }
    fn own_parts_apart(&self) -> Option<&'static str> {
        self.inner.own_parts_apart()
    }
    fn friction_contacts(&self) -> Vec<FrictionContact> {
        self.inner.friction_contacts()
    }
    fn friction_curve(&self, i: usize, speed: f64, load_scale: f64) -> [f64; 3] {
        self.inner.friction_curve(i, speed, load_scale)
    }
    fn friction_rotary(&self, i: usize) -> bool {
        self.inner.friction_rotary(i)
    }
    fn friction_speed_limit(&self, i: usize, motor_speed: &[f64]) -> Option<f64> {
        self.inner.friction_speed_limit(i, motor_speed)
    }
    fn belt_sections(&self) -> Vec<BeltSection> {
        self.inner.belt_sections()
    }
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        self.inner.thermal_parts()
    }
}

#[cfg(test)]
mod tests;
