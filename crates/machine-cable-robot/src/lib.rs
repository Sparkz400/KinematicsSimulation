//! Cable-driven parallel robots: a platform hung in cables, each cable wound on a winch driven by a servo motor through
//! a gearbox. Two machines of the one model here:
//!
//! - `cable-planar`: a point-mass carriage in a vertical plane on 4 cables from the frame's corners; tool x, z (m).
//! - `cable-spatial`: a platform with 6 degrees of freedom on 8 cables from the corners of a box frame; tool x, y, z (m)
//!   and the orientation as a rotation vector rx, ry, rz (rad, in the base frame).
//!
//! Kinematics. Each cable leaves its winch along the axis `e_z` of a swivelling pulley of radius r at the point A
//! (`frame.exits_m`, `frame.winch_directions`), wraps it by the angle beta and runs straight from its exit point B to
//! the platform's anchor P = p + R a (`platform.anchors_m`). The pulley swivels about `e_z` into the plane of P:
//!
//! ```text
//! d = P - A, gamma = atan2(d . e_y, d . e_x), e_u = cos gamma e_x + sin gamma e_y   (e_x towards the frame's centre)
//! in the pulley's plane (u along e_u, w along e_z): centre M = (r, 0), P = (d . e_u, d . e_z)
//! m = |P - M|, l_f = sqrt(m^2 - r^2), theta_B = atan2(P_w, P_u - r) - acos(r / m), beta = (theta_B - pi) mod 2 pi
//! L = r beta + l_f, u = (B - P) / l_f (the unit vector from the anchor to the exit point); dL/dP = -u
//! ```
//!
//! Statics. A cable pulls the platform with t u at its anchor: the structure matrix A (n x m) has the columns
//! (u, b x u) restricted to the platform's degrees of freedom, b = R a, and the cables hold a wrench w when A t = w with
//! every tension between `cable.min_tension_n` and the rating `cable.breaking_load_n` / `cable.safety_factor`. Cables
//! can only pull, so the tensions are distributed by a small QP (`distribute`): those nearest `cable.reference_tension_n`
//! that hold the wrench within the band, which is the closed form t = t_ref + A^+ (w - A t_ref) wherever no cable sits
//! at a bound, and changes continuously with the pose where one does. A pose whose platform weight (with payload) no
//! tensions in the band hold is outside the wrench-feasible workspace and refused.
//! The workspace of the poses is the static one (the weight at rest); the wrench of a cycle's accelerations is held to
//! the band by the time-optimal plan: `Machine::rigid_tensions_moving` gives each cable's tension at a pose, speed and
//! acceleration (the distribution for the wrench M xi' + c + g), and `Machine::tension_band` gives the plan the band
//! itself (`cable.min_tension_n` to the rating above, the one source; `ratings.belt_*_tension_n` are not read here), which
//! it keeps them within with the share `profile.tension_reserve` of the room.
//!
//! Dynamics. The platform (mass, inertia R I R^T about its centre, payload a point mass there) moves by its twist
//! xi = (v, w): M xi' + c + g = A t, c = (0, w x I_w w), g = (0, 0, m g, 0, 0, 0). Each winch is a `joint::RotaryJoint`
//! in metres of cable: motor, gearbox with the drum's radius as a lever (ratio i / r rad per m), the drum's inertia as
//! a mass J / r^2 at the cable, friction in its bearings and stops at its capacity. Elastic (effects.cable_stretch),
//! the cable of free length l is a spring of potential V = EA (L - l)^2 / (2 l) while taut (none while slack): it pulls
//! the platform with t = EA (L - l) / l, of stiffness EA / l, so that the stiffness changes over the workspace, and the
//! drum with t (1 + (L - l) / (2 l)); with effects.cable_damping a damper of c / l (`cable.specific_damping_n_s`).
//! Drum and rotor are bodies of their own behind the gearbox's spring, as on every joint. Rigid, the cables do not
//! stretch: l = L(pose), the rotors turn with the drums, and the winches' inertia joins the platform's through
//! G = dL/dxi = -A^T: (M + G^T diag(J_k) G) xi' = G^T (drive + friction) - c - g - G^T diag(J_k) (G' xi).
//!
//! The cables' own mass (`cable.mass_per_m_kg` rho, 0 where the key is left out) acts in two ways. Its weight: the
//! cable between the pulley's swivel point E and the anchor P (length L) hangs from both ends, so its potential is
//! V = rho g L (z_P - z_E) / 2 (the mass of the free span at the height of its middle, the cable paid out counted from
//! the pulley's height: the run from the drum to the pulley keeps its length, and lifting cable from the drum's height
//! to the pulley's is the winch's, rho g h l with h the drum's drop (with effects.cable_inertia, from `frame.run_lengths_m`): a force rho g h at the
//! cable, 0.05 N for 0.5 m at 10 g/m), and the platform's equation has the wrench dV/dxi: at the anchor the force
//! rho g / 2 (L e_z - (z_P - z_E) u), half the weight of the span along gravity and the share of its along-cable pull
//! (dL/dP = -u), with the moment b x f; V joins the potential energy, so the budget closes. And the sag (parabolic,
//! shallow): a cable of weight w = rho g per metre hanging over its straight part l_f, whose horizontal part is l_h, at
//! the chord tension T sags by d = w l_h l_f / (8 T) and is longer than its chord by (w l_h)^2 l_f / (24 T^2). The cable
//! of free length l, stretched to l (1 + T / EA), spans that, so with t0 = EA (L - l) / l (the straight cable's tension)
//! t0 = T - c / (2 T^2), c = (w l_h)^2 EA l_f / (12 L): the cable pulls with the one positive root T of
//! T^3 - t0 T^2 - c / 2 = 0 (`sagged`), taut at any t0 (a slack cable hangs: T = sqrt(c / (2 |t0|)) far below zero),
//! and its stiffness dT/dt0 = 1 / (1 + c / T^3) is Ernst's equivalent modulus E / (1 + (w l_h)^2 E A / (12 T^3)) (times
//! l_f / L). Its energy, the stretch's and the sag's weight together, is (l / EA) W with W = T^2 / 2 - c / T, the integral
//! of T over t0 (`pull_work`), so that the platform takes T along the chord and the drum T L / l - W / EA, and W's
//! change with c over the pose too (the sag's weight moving with l_h, about (w l_h)^2 l / (12 T l_h), 5e-5 N at 10 g/m
//! and 20 N: `sag_pull`). With effects.cable_inertia the cable runs along itself at the drum's speed, the whole of the
//! drum's capacity a mass rho capacity at the cable beside J / r^2. And each straight span swings across
//! itself with its anchor, rho l_f / 3 (1 - u u^T) at the anchor with its velocity terms (`swing_bias`; 42 g on the
//! spatial platform's 8 kg with the payload, 0.5 %). Rigid cables do not stretch and have no sag.
//!
//! The motor angles of a pose (`inverse`) are those of the free lengths that hold the platform at rest there with the
//! tensions of the distribution, l = L / (1 + t / EA) (rigid: l = L), so that position setpoints and the torque
//! feedforward ask the same pretension of the cables. `forward` finds the pose by Gauss-Newton on the cable lengths
//! (rigid), or where the platform hangs at rest on cables of the motors' free lengths (elastic).

use sim_components::chain::{solve, solve_in_place};
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction, ThermalFeedback};
use sim_components::rigid::{M3, V3, about, add, cross, dot, matmul, mul};
use sim_components::transmission::Converter;
use sim_core::{
    AxisInfo, Config, ConfigError, ENERGY_PARTS, FRICTION_SIGNALS, FrictionContact, LOSS_PREFIX, Label, Machine,
    MachineEntry, Mode, MotorInfo, Part, RatingCheck, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};
use std::f64::consts::{PI, TAU};

const I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

pub static PLANAR: MachineEntry = MachineEntry {
    id: "cable-planar",
    key: "machine-cable-planar",
    default_config: concat!(include_str!("../config/common.toml"), "\n", include_str!("../config/planar.toml")),
    i18n: I18N,
    build,
    suite_configs: || suite_configs(&PLANAR),
};

pub static SPATIAL: MachineEntry = MachineEntry {
    id: "cable-spatial",
    key: "machine-cable-spatial",
    default_config: concat!(include_str!("../config/common.toml"), "\n", include_str!("../config/spatial.toml")),
    i18n: I18N,
    build,
    suite_configs: || suite_configs(&SPATIAL),
};

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 8] = [
    "winch_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "holding_brake",
    "cable_damping",
];

/// The default config with every loss switched off.
pub fn lossless_config(entry: &MachineEntry) -> Config {
    let mut cfg = entry.config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    cfg.set_text("winch.stop_damping_n_s_m = 0.0").unwrap();
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload. Held by constant tensions the platform is stable
/// (pulled cables stiffen it), so gravity stays on.
fn suite_configs(entry: &MachineEntry) -> Vec<Config> {
    [(false, true), (false, false), (true, true), (true, false)]
        .into_iter()
        .map(|(elastic, payload)| {
            let mut cfg = lossless_config(entry);
            cfg.set_text(&format!("effects.cable_stretch = {elastic}")).unwrap();
            cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
            cfg
        })
        .collect()
}

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(CableRobot::new(cfg)?))
}

const MOTOR_IDS: [&str; 8] = ["1", "2", "3", "4", "5", "6", "7", "8"];
const MOTOR_KEYS: [&str; 8] = [
    "motor-winch-1",
    "motor-winch-2",
    "motor-winch-3",
    "motor-winch-4",
    "motor-winch-5",
    "motor-winch-6",
    "motor-winch-7",
    "motor-winch-8",
];
const WINCH_KEYS: [&str; 8] = ["winch-1", "winch-2", "winch-3", "winch-4", "winch-5", "winch-6", "winch-7", "winch-8"];
const WINCH_CONTACTS: [&str; 8] =
    ["winch.1", "winch.2", "winch.3", "winch.4", "winch.5", "winch.6", "winch.7", "winch.8"];
const CABLE_KEYS: [&str; 8] = ["cable-1", "cable-2", "cable-3", "cable-4", "cable-5", "cable-6", "cable-7", "cable-8"];
const GEARBOX_IDS: [&str; 8] =
    ["gearbox_1", "gearbox_2", "gearbox_3", "gearbox_4", "gearbox_5", "gearbox_6", "gearbox_7", "gearbox_8"];
const AXIS_IDS: [&str; 6] = ["x", "y", "z", "rx", "ry", "rz"];
const AXIS_KEYS: [&str; 6] = ["axis-x", "axis-y", "axis-z", "axis-rx", "axis-ry", "axis-rz"];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: V3, s: f64) -> V3 {
    a.map(|v| v * s)
}

fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// The chord tension T of a cable with sag constant `c` at the straight cable's tension `t0 = EA strain`: the positive
/// root of T^3 - t0 T^2 - c / 2 = 0 (t0 = T - c / (2 T^2)), by Newton from max(t0, 0) + (c / 2)^(1/3), which is above
/// the root, where the cubic is convex and rising, so that the steps come down monotonically. Without sag max(t0, 0).
fn sagged(t0: f64, c: f64) -> f64 {
    if c == 0.0 {
        return t0.max(0.0);
    }
    let mut t = t0.max(0.0) + (0.5 * c).cbrt();
    for _ in 0..100 {
        let step = (t * t * (t - t0) - 0.5 * c) / (t * (3.0 * t - 2.0 * t0));
        t -= step;
        if step <= 1e-15 * t {
            break;
        }
    }
    t
}

/// `sagged`'s inverse: the straight cable's tension t0 = T - c / (2 T^2) for the chord tension T.
fn unsagged(t: f64, c: f64) -> f64 {
    if t <= 0.0 || c == 0.0 { t } else { t - 0.5 * c / (t * t) }
}

/// W(t0), the integral of `sagged` over t0, so that (l / EA) W is the cable's energy: without sag max(t0, 0)^2 / 2;
/// with it, by dt0 = (1 + c / T^3) dT, T^2 / 2 - c / T (the stretch's energy and the sag's weight), which goes to the
/// former as c goes to 0.
fn pull_work(t0: f64, c: f64) -> f64 {
    if c == 0.0 {
        return 0.5 * t0.max(0.0).powi(2);
    }
    let t = sagged(t0, c);
    0.5 * t * t - c / t
}

fn transpose(m: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

/// The rotation of a rotation vector.
fn exp(r: V3) -> M3 {
    let angle = norm(r);
    if angle == 0.0 { about([0.0, 0.0, 1.0], 0.0) } else { about(scale(r, 1.0 / angle), angle) }
}

/// The rotation vector (axis times angle, angle up to pi) of a rotation matrix.
fn log(r: &M3) -> V3 {
    let vee = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    let cos = ((r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0);
    let sin = 0.5 * norm(vee);
    let angle = sin.atan2(cos);
    if angle < 1e-6 {
        return vee.map(|v| 0.5 * v * (1.0 + angle * angle / 6.0));
    }
    if angle < PI - 1e-6 {
        return vee.map(|v| v * angle / (2.0 * sin));
    }
    let i = (0..3).max_by(|&a, &b| r[a][a].total_cmp(&r[b][b])).unwrap_or(0);
    let col: V3 = std::array::from_fn(|k| r[k][i] + if k == i { 1.0 } else { 0.0 });
    let n = norm(col);
    let sign = if dot(col, vee) < 0.0 { -1.0 } else { 1.0 };
    col.map(|v| sign * v / n * angle)
}

/// The skew matrix [r]x and its square, and the angle.
fn skew(r: V3) -> (M3, M3, f64) {
    let k = [[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]];
    (k, matmul(&k, &k), norm(r))
}

/// The left Jacobian of the rotation vector: w = J_l(r) r'. J_l = 1 + (1 - cos a) / a^2 [r]x + (a - sin a) / a^3 [r]x^2.
fn left_jacobian(r: V3) -> M3 {
    let (k, k2, a) = skew(r);
    let (c1, c2) = if a < 1e-4 {
        (0.5 - a * a / 24.0, 1.0 / 6.0 - a * a / 120.0)
    } else {
        ((1.0 - a.cos()) / (a * a), (a - a.sin()) / (a * a * a))
    };
    std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 } + c1 * k[i][j] + c2 * k2[i][j]))
}

/// Its inverse: r' = J_l^-1 w, J_l^-1 = 1 - [r]x / 2 + (1 / a^2 - (1 + cos a) / (2 a sin a)) [r]x^2.
fn left_jacobian_inverse(r: V3) -> M3 {
    let (k, k2, a) = skew(r);
    let c2 = if a < 1e-4 { 1.0 / 12.0 + a * a / 720.0 } else { 1.0 / (a * a) - (1.0 + a.cos()) / (2.0 * a * a.sin()) };
    std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 } - 0.5 * k[i][j] + c2 * k2[i][j]))
}

/// The eigenvalues of the symmetric n x n matrix `a` (row by row), by Jacobi rotations.
fn eigenvalues(mut a: Vec<f64>, n: usize) -> Vec<f64> {
    for _ in 0..100 {
        let off: f64 = (0..n * n).filter(|k| k / n != k % n).map(|k| a[k].powi(2)).sum();
        let diag: f64 = (0..n).map(|k| a[k * n + k].powi(2)).sum();
        if !(off > 1e-30 * diag) {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                if a[p * n + q] == 0.0 {
                    continue;
                }
                let theta = 0.5 * (a[q * n + q] - a[p * n + p]) / a[p * n + q];
                let t = if theta == 0.0 { 1.0 } else { theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt()) };
                let (c, s) = (1.0 / (t * t + 1.0).sqrt(), t / (t * t + 1.0).sqrt());
                for k in 0..n {
                    let (akp, akq) = (a[k * n + p], a[k * n + q]);
                    a[k * n + p] = c * akp - s * akq;
                    a[k * n + q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p * n + k], a[q * n + k]);
                    a[p * n + k] = c * apk - s * aqk;
                    a[q * n + k] = s * apk + c * aqk;
                }
            }
        }
    }
    let mut eig: Vec<f64> = (0..n).map(|k| a[k * n + k]).collect();
    eig.sort_by(f64::total_cmp);
    eig
}

/// min 1/2 t^T H t - c^T t over l <= t <= u (H symmetric positive definite, m x m, row by row): the primal
/// active-set method from t = clamp(start), finite for a strictly convex problem. Each round solves the free
/// coordinates' Newton step with the fixed ones held; a step that would cross a bound stops there and fixes it; with no
/// step left, a fixed coordinate whose gradient pulls it back inside is freed; none: done.
fn box_qp(h: &[f64], c: &[f64], l: f64, u: f64, start: &[f64]) -> Option<Vec<f64>> {
    let m = c.len();
    let mut t: Vec<f64> = start.iter().map(|v| v.clamp(l, u)).collect();
    let mut fixed: Vec<bool> = t.iter().map(|v| *v == l || *v == u).collect();
    let scale = c.iter().fold(1.0f64, |s, v| s.max(v.abs()));
    for _ in 0..20 * m + 20 {
        let grad = |t: &[f64]| -> Vec<f64> {
            (0..m).map(|i| (0..m).map(|j| h[i * m + j] * t[j]).sum::<f64>() - c[i]).collect()
        };
        let g = grad(&t);
        let free: Vec<usize> = (0..m).filter(|k| !fixed[*k]).collect();
        let f = free.len();
        let mut stationary = f == 0;
        if !stationary {
            // The free coordinates' exact minimum with the fixed ones held (a quadratic: one Newton step), as far as
            // the first bound it meets.
            let hff: Vec<f64> = (0..f * f).map(|rc| h[free[rc / f] * m + free[rc % f]]).collect();
            let step = solve(&hff, &free.iter().map(|k| -g[*k]).collect::<Vec<_>>())?;
            let (mut alpha, mut block) = (1.0f64, None);
            for (i, k) in free.iter().enumerate() {
                let limit = match step[i] {
                    s if s < 0.0 => (l - t[*k]) / s,
                    s if s > 0.0 => (u - t[*k]) / s,
                    _ => f64::INFINITY,
                };
                if limit < alpha {
                    (alpha, block) = (limit.max(0.0), Some((*k, step[i] < 0.0)));
                }
            }
            for (i, k) in free.iter().enumerate() {
                t[*k] += alpha * step[i];
            }
            match block {
                Some((k, low)) => {
                    t[k] = if low { l } else { u };
                    fixed[k] = true;
                }
                None => stationary = true,
            }
        }
        if stationary {
            // A fixed coordinate whose gradient points inside: at l it wants to grow (gradient < 0), at u to shrink.
            let g = grad(&t);
            let wrong = (0..m)
                .filter(|k| fixed[*k])
                .map(|k| (k, if t[k] == l { -g[k] } else { g[k] }))
                .filter(|(_, pull)| *pull > 1e-12 * scale)
                .max_by(|a, b| a.1.total_cmp(&b.1));
            match wrong {
                Some((k, _)) => fixed[k] = false,
                None => return Some(t),
            }
        }
    }
    None
}

/// The penalised distribution: min |t - t_ref|^2 / 2 + RHO |A t - w|^2 / 2 within [t_min, t_max], defined for every
/// wrench and continuous in it (a strictly convex problem over a box). Inside the wrench-feasible workspace it misses
/// the wrench by about |t - t_ref| / RHO, 1e-4 N; what the motors' setpoints are taken from, so that `forward` finds
/// a pose from any motor angles.
fn penalised(a: &[f64], w: &[f64], t_min: f64, t_max: f64, t_ref: f64) -> Option<Vec<f64>> {
    const RHO: f64 = 1e6;
    let n = w.len();
    let m = a.len() / n;
    let h: Vec<f64> = (0..m * m)
        .map(|rc| if rc / m == rc % m { 1.0 } else { 0.0 } + RHO * (0..n).map(|r| a[r * m + rc / m] * a[r * m + rc % m]).sum::<f64>())
        .collect();
    let c: Vec<f64> = (0..m).map(|k| t_ref + RHO * (0..n).map(|r| a[r * m + k] * w[r]).sum::<f64>()).collect();
    box_qp(&h, &c, t_min, t_max, &vec![t_ref; m])
}

/// The tension distribution: the tensions t (m) nearest t_ref that hold the wrench, A t = w for the structure matrix
/// `a` (n x m, row by row), each within [t_min, t_max]; `None` where there are none (outside the wrench-feasible
/// workspace). A small QP, min |t - t_ref|^2 subject to A t = w and the band: the penalised problem (`penalised`) finds
/// which cables sit at a bound, and the free ones are then solved exactly, t_F = t_ref + A_F^T (A_F A_F^T)^-1 (w - A_B
/// t_B - A_F t_ref). Where no cable is at a bound that is the closed form t_ref + A^+ (w - A t_ref); unlike the improved
/// closed-form method, which fixes one cable at a time and never frees it, the QP's tensions change continuously with
/// the pose wherever they exist.
pub fn distribute(a: &[f64], w: &[f64], t_min: f64, t_max: f64, t_ref: f64) -> Option<Vec<f64>> {
    let n = w.len();
    let m = a.len() / n;
    let mut t = penalised(a, w, t_min, t_max, t_ref)?;
    let band = 1e-9 * t_max.abs().clamp(1.0, 1e12);
    let mut free: Vec<usize> = (0..m).filter(|k| t[*k] > t_min && t[*k] < t_max).collect();
    // A cable the penalised problem leaves just inside the band (20.04 N against 20 N) can land just outside it in the
    // exact solve (19.97 N): it goes to its bound and the others are solved again, until none crosses.
    while free.len() >= n {
        let f = free.len();
        let rest: Vec<f64> = (0..n)
            .map(|r| w[r] - (0..m).filter(|k| !free.contains(k)).map(|k| a[r * m + k] * t[k]).sum::<f64>())
            .collect();
        let af = |r: usize, k: usize| a[r * m + free[k]];
        let aat: Vec<f64> = (0..n * n).map(|rc| (0..f).map(|k| af(rc / n, k) * af(rc % n, k)).sum()).collect();
        let miss: Vec<f64> = (0..n).map(|r| rest[r] - (0..f).map(|k| af(r, k) * t_ref).sum::<f64>()).collect();
        let y = solve(&aat, &miss)?;
        for k in 0..f {
            t[free[k]] = t_ref + (0..n).map(|r| af(r, k) * y[r]).sum::<f64>();
        }
        let crossed = |v: f64| v < t_min - band || v > t_max + band;
        if !free.iter().any(|k| crossed(t[*k])) {
            break;
        }
        free.retain(|k| !crossed(t[*k]));
        for v in &mut t {
            *v = v.clamp(t_min, t_max);
        }
    }
    let off = (0..n).map(|r| ((0..m).map(|k| a[r * m + k] * t[k]).sum::<f64>() - w[r]).abs()).fold(0.0, f64::max);
    let scale = w.iter().fold(t_max.abs().clamp(1.0, 1e12), |s, v| s.max(v.abs()));
    let inside = t.iter().all(|v| *v >= t_min - band && *v <= t_max + band);
    (inside && off <= 1e-9 * scale && t.iter().all(|v| v.is_finite())).then_some(t)
}

/// One cable's pulley and anchor.
#[derive(Debug, Clone)]
struct Cable {
    /// Where the cable leaves the winch's line onto the pulley, the pulley's swivel axis (towards the winch), and the
    /// pulley's direction at rest (towards the frame's centre, square to the axis).
    exit: V3,
    axis: V3,
    ref_x: V3,
    /// axis x ref_x, the pulley's third direction.
    ref_y: V3,
    /// On the platform, in its frame.
    anchor: V3,
}

/// A list of at most `N` entries on the stack (the per-cable and per-degree-of-freedom vectors of one derivative, which
/// would each cost a heap allocation; the cable count is at most 8 and the degrees of freedom 6, checked in `new`),
/// read as a slice.
#[derive(Debug, Clone, Copy)]
pub struct Short<T, const N: usize> {
    items: [T; N],
    len: usize,
}

impl<T: Copy + Default, const N: usize> Short<T, N> {
    fn filled(len: usize, value: T) -> Self {
        assert!(len <= N, "a list of {len} entries on the stack of {N}");
        Self { items: [value; N], len }
    }
}

impl<const N: usize> Short<f64, N> {
    fn zeros(len: usize) -> Self {
        Self::filled(len, 0.0)
    }
}

impl<T: Copy + Default, const N: usize> Default for Short<T, N> {
    fn default() -> Self {
        Self::filled(0, T::default())
    }
}

impl<T: Copy + Default, const N: usize> FromIterator<T> for Short<T, N> {
    fn from_iter<I: IntoIterator<Item = T>>(iter: I) -> Self {
        let mut out = Self::default();
        for v in iter {
            assert!(out.len < N, "a list of more than {N} entries on the stack");
            out.items[out.len] = v;
            out.len += 1;
        }
        out
    }
}

impl<T, const N: usize> IntoIterator for Short<T, N> {
    type Item = T;
    type IntoIter = std::iter::Take<std::array::IntoIter<T, N>>;
    fn into_iter(self) -> Self::IntoIter {
        self.items.into_iter().take(self.len)
    }
}

impl<'a, T, const N: usize> IntoIterator for &'a Short<T, N> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

impl<T, const N: usize> std::ops::Deref for Short<T, N> {
    type Target = [T];
    fn deref(&self) -> &[T] {
        &self.items[..self.len]
    }
}

impl<T, const N: usize> std::ops::DerefMut for Short<T, N> {
    fn deref_mut(&mut self) -> &mut [T] {
        &mut self.items[..self.len]
    }
}

/// One value per cable (at most 8), per degree of freedom (at most 6), the structure matrix (n x m) and the mass matrix
/// (n x n).
type PerCable = Short<f64, 8>;
type PerDof = Short<f64, 6>;
type Structure = Short<f64, 48>;
type MassMatrix = Short<f64, 36>;

/// One cable at a pose: its length from the pulley's swivel point to the anchor (arc and straight part), the straight
/// part, the unit vector from the anchor to the exit point, the exit point, and the anchor's offset b = R a.
#[derive(Debug, Clone, Copy, Default)]
pub struct Span {
    pub length: f64,
    pub straight: f64,
    pub u: V3,
    pub exit: V3,
    pub b: V3,
    /// The anchor's height over the pulley's swivel point, z_P - z_E.
    pub dz: f64,
}

/// The pulley's plane for an anchor at `p` (world): its direction e_u, the anchor in it (P_u, P_w), and its distance m
/// from the pulley's centre; `None` where the cable cannot be drawn (the anchor at its pulley).
fn pulley_plane(c: &Cable, r: f64, p: V3) -> Option<(V3, f64, f64, f64)> {
    let d = sub(p, c.exit);
    let ey = c.ref_y;
    let gamma = dot(d, ey).atan2(dot(d, c.ref_x));
    let eu = add(scale(c.ref_x, gamma.cos()), scale(ey, gamma.sin()));
    let (pu, pw) = (dot(d, eu), dot(d, c.axis));
    let m = (pu - r).hypot(pw);
    (m > r * (1.0 + 1e-9) && m > 1e-9).then_some((eu, pu, pw, m))
}

/// The pulley's geometry for an anchor at `p` (world).
fn span(c: &Cable, r: f64, p: V3) -> Option<(f64, f64, V3, V3)> {
    let (eu, pu, pw, m) = pulley_plane(c, r, p)?;
    let straight = (m * m - r * r).sqrt();
    let theta = pw.atan2(pu - r) - (r / m).acos();
    let beta = (theta - PI).rem_euclid(TAU);
    let exit = add(c.exit, add(scale(eu, r + r * theta.cos()), scale(c.axis, r * theta.sin())));
    Some((r * beta + straight, straight, scale(sub(exit, p), 1.0 / straight), exit))
}

#[derive(Clone)]
pub struct CableRobot {
    spatial: bool,
    /// The platform's degrees of freedom among (x, y, z, wx, wy, wz).
    dofs: Vec<usize>,
    cables: Vec<Cable>,
    pulley: f64,
    ea: f64,
    /// The cable's mass per metre, kg/m (0: its weight and sag are left out).
    rope: f64,
    /// effects.cable_inertia: the cable's mass that runs along itself at the drum's speed l', rho times
    /// `winch.capacity_m` (in `drum_mass`), kg; 0 without it.
    cable_moving: f64,
    /// effects.cable_inertia: each cable's run from its drum D to its pulley's swivel point E along the winch's direction,
    /// D = E + r axis (`frame.run_lengths_m`), m; 0 without it. Its mass rho r runs at the drum's speed (in `drum_mass`),
    /// and the cable paid out is lifted from the drum's height to the pulley's, h = z_E - z_D (`drop`).
    runs: Vec<f64>,
    /// Each winch's spin axis (unit), about which the drum and the rotor turn.
    spin: Vec<V3>,
    damping: f64,
    t_min: f64,
    t_max: f64,
    t_ref: f64,
    mass: f64,
    payload: f64,
    attached: bool,
    inertia: M3,
    /// The anchors' largest distance from the centre: the length that weighs turns against travels.
    size: f64,
    g: f64,
    elastic: bool,
    winches: Vec<RotaryJoint>,
    /// Per cable: snapped (`cable.<n>`/`snap`, from severity 0.5), so that it pulls and weighs nothing and holds no energy; the winch
    /// goes on spooling it.
    cut: Vec<bool>,
    /// Per winch the mass at its cable: the drum's J / r^2, with effects.cable_inertia and the cable's mass the cable
    /// running at the drum's speed too, rho (capacity + run).
    drum_mass: Vec<f64>,
    drum_radius: f64,
    thermal: Option<ThermalFeedback>,
    brake_engaged: bool,
    /// An obstacle's push on the platform, per axis (`Machine::set_tool_force`), held until changed; empty for none.
    push: Vec<f64>,
    axes: Vec<AxisInfo>,
    motors: Vec<MotorInfo>,
    /// The pose Gauss-Newton starts from: the centre of the tool's box.
    home: Vec<f64>,
    frame: Vec<V3>,
    /// `rest_sag`, once asked for.
    rest_slack: std::sync::OnceLock<f64>,
    /// The elastic `forward` at the last grid point of free lengths (`ANCHOR_STEP`) and its Jacobian there: Newton
    /// starts there.
    last_forward: LastForward,
    /// The motor torques of the last `base_signals`, for the scene's tension labels (`scene` has no torque argument).
    last_torque: LastTorque,
}

/// The grid of free lengths the elastic `forward`'s Newton starts from, m: from the nearest point, so the pose is a
/// function of the motor angles alone, whatever was called before (a run, its replay and a perturbed run give the same
/// numbers). The controller asks for the setpoint's and the actual pose every position cycle, micrometres apart.
const ANCHOR_STEP: f64 = 1e-3;

/// The elastic `forward` at a grid point: its index (free lengths over `ANCHOR_STEP`), the pose it found, and the
/// Jacobian of its residual it took the last step with (n x n); behind a lock (`Machine` is `Send`, `forward` takes
/// `&self`).
#[derive(Debug, Clone)]
struct Forwarded {
    key: Short<i64, 8>,
    pose: PerDof,
    jacobian: MassMatrix,
}

#[derive(Debug, Default)]
struct LastForward(std::sync::Mutex<Option<Forwarded>>);

impl LastForward {
    fn get(&self) -> Option<Forwarded> {
        self.0.lock().ok().and_then(|f| f.clone())
    }
    fn set(&self, last: Option<Forwarded>) {
        if let Ok(mut f) = self.0.lock() {
            *f = last;
        }
    }
}

impl Clone for LastForward {
    fn clone(&self) -> Self {
        Self(std::sync::Mutex::new(self.get()))
    }
}

/// The torques the signals were last computed with, behind a lock like `LastForward`.
#[derive(Debug, Default)]
struct LastTorque(std::sync::Mutex<Vec<f64>>);

impl Clone for LastTorque {
    fn clone(&self) -> Self {
        Self(std::sync::Mutex::new(self.0.lock().map(|t| t.clone()).unwrap_or_default()))
    }
}

/// Per cable of one moment: tension on the platform, on the drum, and the damper's share of it.
struct Tensions {
    platform: PerCable,
    drum: PerCable,
    damper: PerCable,
}

impl CableRobot {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let spatial = cfg.bool("platform.spatial")?;
        let dofs: Vec<usize> = if spatial { (0..6).collect() } else { vec![0, 2] };
        let n = dofs.len();
        let rows = |key: &str| -> Result<Vec<V3>, ConfigError> {
            let invalid = || ConfigError::Invalid(key.into());
            cfg.array(key)?
                .iter()
                .map(|v| {
                    let row: Vec<f64> = v.as_array().ok_or_else(invalid)?.iter().filter_map(|x| x.as_float()).collect();
                    (row.len() == 3).then(|| [row[0], row[1], row[2]]).ok_or_else(invalid)
                })
                .collect()
        };
        let exits = rows("frame.exits_m")?;
        let directions = rows("frame.winch_directions")?;
        let m = exits.len();
        if !(n + 1..=8).contains(&m) || directions.len() != m {
            return Err(ConfigError::Invalid("frame.exits_m".into()));
        }
        let anchors = if spatial { rows("platform.anchors_m")? } else { vec![[0.0; 3]; m] };
        if anchors.len() != m {
            return Err(ConfigError::Invalid("platform.anchors_m".into()));
        }
        let centre = scale(exits.iter().fold([0.0; 3], |s, e| add(s, *e)), 1.0 / m as f64);
        let mut cables = Vec::new();
        for k in 0..m {
            let axis = scale(directions[k], 1.0 / norm(directions[k]));
            let inward = sub(centre, exits[k]);
            let flat = sub(inward, scale(axis, dot(inward, axis)));
            if !(norm(flat) > 1e-9) || !axis.iter().all(|v| v.is_finite()) {
                return Err(ConfigError::Invalid("frame.winch_directions".into()));
            }
            let ref_x = scale(flat, 1.0 / norm(flat));
            cables.push(Cable { exit: exits[k], axis, ref_x, ref_y: cross(axis, ref_x), anchor: anchors[k] });
        }
        let t_min = cfg.non_negative("cable.min_tension_n")?;
        let t_max = cfg.positive("cable.breaking_load_n")? / cfg.positive("cable.safety_factor")?;
        let t_ref = cfg.positive("cable.reference_tension_n")?;
        if !(t_min < t_ref && t_ref < t_max) {
            return Err(ConfigError::Invalid("cable.reference_tension_n".into()));
        }
        let diag = if spatial { cfg.f64s("platform.inertia_kgm2")? } else { vec![1.0; 3] };
        if diag.len() != 3 || diag.iter().any(|v| !(*v > 0.0)) {
            return Err(ConfigError::Invalid("platform.inertia_kgm2".into()));
        }
        let inertia = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { diag[i] } else { 0.0 }));
        // Each winch: the drum's radius as the lever behind the gearbox, no give of its own (the cable's is apart).
        let drum_radius = cfg.positive("winch.drum_radius_m")?;
        let on = cfg.bool("effects.winch_friction")?;
        let friction = ShaftFriction {
            coulomb: if on { cfg.non_negative("winch.friction_coulomb_n")? } else { 0.0 },
            viscous: if on { cfg.non_negative("winch.friction_viscous_n_s_m")? } else { 0.0 },
            smoothing: cfg.positive("winch.friction_smoothing_m_s")?,
            ..ShaftFriction::NONE
        };
        let stops = if cfg.bool("effects.hard_stops")? {
            HardStop {
                stiffness: cfg.positive("winch.stop_stiffness_n_m")?,
                damping: cfg.non_negative("winch.stop_damping_n_s_m")?,
            }
        } else {
            HardStop { stiffness: 0.0, damping: 0.0 }
        };
        let mut winch = RotaryJoint::with(cfg, friction, stops, (0.0, cfg.positive("winch.capacity_m")?))?;
        let drum_mass = cfg.positive("winch.drum_inertia_kgm2")? / (drum_radius * drum_radius);
        // The cap on the gear's mesh-friction bristle takes the lighter of the rotor (seen at the cable) and the drum.
        Converter {
            lever: drum_radius,
            stiffness: f64::INFINITY,
            backlash: 0.0,
            efficiency: 1.0,
            inertia: 0.0,
            damping_ratio: 0.0,
        }
        .apply_to(cfg, &mut winch, drum_mass)?;
        let (min, max) = (cfg.f64s("workspace.tool_min")?, cfg.f64s("workspace.tool_max")?);
        if min.len() != n || max.len() != n || (0..n).any(|k| !(min[k] < max[k])) {
            return Err(ConfigError::Invalid("workspace.tool_max".into()));
        }
        let axes = (0..n)
            .map(|k| {
                let id = AXIS_IDS[dofs[k]];
                let unit = if dofs[k] < 3 { "m" } else { "rad" };
                let get = |what: &str, rate: &str| cfg.positive(&format!("axis.{id}.max_{what}_{unit}_{rate}"));
                Ok(AxisInfo {
                    id,
                    key: AXIS_KEYS[dofs[k]],
                    unit,
                    min: min[k],
                    max: max[k],
                    max_vel: get("velocity", "s")?,
                    max_acc: get("acceleration", "s2")?,
                    max_jerk: get("jerk", "s3")?,
                })
            })
            .collect::<Result<Vec<_>, ConfigError>>()?;
        let mass = cfg.positive("platform.mass_kg")?;
        let payload = if cfg.bool("effects.payload")? { cfg.non_negative("platform.payload_kg")? } else { 0.0 };
        let rope = if cfg.get("cable.mass_per_m_kg").is_ok() { cfg.non_negative("cable.mass_per_m_kg")? } else { 0.0 };
        // effects.cable_inertia: the cable runs along itself at the drum's speed l', the turns on the drum with it at its
        // radius and the paid-out cable along its run and span: all of it, the drum's `winch.capacity_m` (from its end
        // on the drum to the anchor; the fixed run from the drum to the pulley left out), is a constant mass at the
        // cable as the drum's J / r^2 is. A config without the switch reads it as off.
        let cable_moving = if cfg.get("effects.cable_inertia").is_ok() && cfg.bool("effects.cable_inertia")? {
            rope * cfg.positive("winch.capacity_m")?
        } else {
            0.0
        };
        // effects.cable_inertia: the runs from the drums to the pulleys ([estimate] lengths, one per cable).
        let runs = if cable_moving > 0.0 {
            let runs = cfg.f64s("frame.run_lengths_m")?;
            if runs.len() != m || runs.iter().any(|r| !(*r >= 0.0)) {
                return Err(ConfigError::Invalid("frame.run_lengths_m".into()));
            }
            runs
        } else {
            vec![0.0; m]
        };
        // The winches' spin axes: `frame.winch_spin_axes` (one row per cable), or where it is empty or left out the
        // horizontal axis square to the cable's direction at the winch, axis x e_z (for a vertical cable the pulley's
        // own square direction, which is the plane's normal on the planar robot).
        let given = if cfg.get("frame.winch_spin_axes").is_ok() { rows("frame.winch_spin_axes")? } else { Vec::new() };
        if !given.is_empty() && (given.len() != m || given.iter().any(|a| !(norm(*a) > 1e-9))) {
            return Err(ConfigError::Invalid("frame.winch_spin_axes".into()));
        }
        let spin: Vec<V3> = if given.is_empty() {
            cables
                .iter()
                .map(|c| {
                    let h = cross(c.axis, [0.0, 0.0, 1.0]);
                    let h = if norm(h) > 1e-9 { h } else { c.ref_y };
                    scale(h, 1.0 / norm(h))
                })
                .collect()
        } else {
            given.iter().map(|a| scale(*a, 1.0 / norm(*a))).collect()
        };
        let robot = Self {
            rope,
            cable_moving,
            runs: runs.clone(),
            spin,
            spatial,
            size: anchors.iter().map(|a| norm(*a)).fold(0.0, f64::max).max(0.1),
            dofs,
            cables,
            pulley: cfg.positive("pulley.radius_m")?,
            ea: cfg.positive("cable.ea_n")?,
            damping: if cfg.bool("effects.cable_damping")? {
                cfg.non_negative("cable.specific_damping_n_s")?
            } else {
                0.0
            },
            t_min,
            t_max,
            t_ref,
            mass,
            payload,
            attached: true,
            inertia,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            elastic: cfg.bool("effects.cable_stretch")?,
            winches: vec![winch; m],
            cut: vec![false; m],
            drum_mass: runs.iter().map(|r| drum_mass + cable_moving + rope * r).collect(),
            drum_radius,
            thermal: ThermalFeedback::from_config(cfg)?,
            brake_engaged: false,
            push: Vec::new(),
            axes,
            motors: (0..m).map(|k| MotorInfo { id: MOTOR_IDS[k], key: MOTOR_KEYS[k] }).collect(),
            home: (0..n).map(|k| 0.5 * (min[k] + max[k])).collect(),
            frame: exits,
            rest_slack: std::sync::OnceLock::new(),
            last_forward: LastForward::default(),
            last_torque: LastTorque::default(),
        };
        let mut torque = vec![0.0; m];
        robot.equilibrium(&robot.home, &mut Vec::new(), &mut torque);
        if !torque.iter().all(|t| t.is_finite()) {
            return Err(ConfigError::Invalid("workspace.tool_min".into()));
        }
        Ok(robot)
    }

    /// How far the tool can be from where the motors' angles put it at rest anywhere in the tool's box, payload on or
    /// off: the gearboxes twisted (with half their backlash) under the cables' tensions, as `equilibrium` sets them up,
    /// through the forward kinematics; over the box's corners, edges, faces and centre (each axis at its two ends and
    /// its middle). The cables hold the platform's turns weakly near the box's edges, and the twist of a few um of
    /// cable turns it there by up to 0.42 mrad (at the end of x, turned 0.05 rad about z; 0.46 mrad on a grid of five
    /// a side). Plus a tenth for what the grid steps over; at least the default 0.1 mm.
    fn rest_sag(&mut self) -> f64 {
        let (n, m) = (self.n(), self.m());
        let mut most = 0f64;
        for attached in [true, false] {
            self.attached = attached;
            for k in 0..3usize.pow(n as u32) {
                let pose: Vec<f64> = (0..n)
                    .map(|i| {
                        let a = &self.axes[i];
                        a.min + (a.max - a.min) * ((k / 3usize.pow(i as u32)) % 3) as f64 / 2.0
                    })
                    .collect();
                if self.unreachable(&pose, 0.0).is_some() {
                    continue;
                }
                let (mut state, mut torque) = (Vec::new(), vec![0.0; m]);
                let (mut motors, mut speed, mut tool) = (vec![0.0; m], vec![0.0; m], vec![0.0; n]);
                self.equilibrium(&pose, &mut state, &mut torque);
                self.motor_state(&state, &mut motors, &mut speed);
                self.forward(&motors, &mut tool);
                most = (0..n).map(|i| (tool[i] - pose[i]).abs()).fold(most, f64::max);
            }
        }
        self.attached = true;
        (1.1 * most).max(1e-4)
    }

    fn n(&self) -> usize {
        self.dofs.len()
    }
    fn m(&self) -> usize {
        self.cables.len()
    }
    fn moving(&self) -> f64 {
        self.mass + if self.attached { self.payload } else { 0.0 }
    }

    /// Position and rotation of a pose.
    fn place(&self, pose: &[f64]) -> (V3, M3) {
        let mut full = [0.0; 6];
        for (k, d) in self.dofs.iter().enumerate() {
            full[*d] = pose[k];
        }
        ([full[0], full[1], full[2]], exp([full[3], full[4], full[5]]))
    }

    /// The pose moved by a twist step `step` (in the degrees of freedom): p + v, exp(w) R.
    fn moved(&self, pose: &[f64], step: &[f64]) -> PerDof {
        if !self.spatial {
            return pose.iter().zip(step).map(|(a, b)| a + b).collect();
        }
        let r = log(&matmul(&exp([step[3], step[4], step[5]]), &exp([pose[3], pose[4], pose[5]])));
        PerDof::from_iter([pose[0] + step[0], pose[1] + step[1], pose[2] + step[2], r[0], r[1], r[2]])
    }

    /// The full twist (v, w) of one in the degrees of freedom.
    fn full(&self, xi: &[f64]) -> (V3, V3) {
        let mut f = [0.0; 6];
        for (k, d) in self.dofs.iter().enumerate() {
            f[*d] = xi[k];
        }
        ([f[0], f[1], f[2]], [f[3], f[4], f[5]])
    }

    /// The cables at a pose; `None` where one cannot be drawn (the anchor at its pulley).
    pub fn spans(&self, pose: &[f64]) -> Option<Short<Span, 8>> {
        let (p, r) = self.place(pose);
        self.spans_at(p, &r)
    }

    /// `spans` with the pose placed (`place`).
    fn spans_at(&self, p: V3, r: &M3) -> Option<Short<Span, 8>> {
        let mut out = Short::<Span, 8>::filled(self.m(), Span::default());
        for (c, o) in self.cables.iter().zip(out.iter_mut()) {
            let b = mul(r, c.anchor);
            let anchor = add(p, b);
            let (length, straight, u, exit) = span(c, self.pulley, anchor)?;
            *o = Span { length, straight, u, exit, b, dz: anchor[2] - c.exit[2] };
        }
        Some(out)
    }

    /// The structure matrix A (n x m, row by row): column k is cable k's wrench per newton, (u, b x u) in the degrees
    /// of freedom.
    pub fn structure(&self, spans: &[Span]) -> Short<f64, 48> {
        let (n, m) = (self.n(), self.m());
        let mut a = Structure::zeros(n * m);
        for (k, s) in spans.iter().enumerate() {
            let moment = cross(s.b, s.u);
            let full = [s.u[0], s.u[1], s.u[2], moment[0], moment[1], moment[2]];
            for (r, d) in self.dofs.iter().enumerate() {
                a[r * m + k] = full[*d];
            }
        }
        a
    }

    /// The platform's mass matrix over its twist, in the degrees of freedom (n x n), with the cables' swing
    /// (`swing_mass`).
    fn platform_mass(&self, pose: &[f64]) -> MassMatrix {
        let (p, r) = self.place(pose);
        let spans = if self.cable_moving > 0.0 { self.spans_at(p, &r).unwrap_or_default() } else { Default::default() };
        self.platform_mass_at(&r, &spans)
    }

    /// `platform_mass` at the pose's rotation `r` and the cables' `spans` there (not read without effects.cable_inertia).
    fn platform_mass_at(&self, r: &M3, spans: &[Span]) -> MassMatrix {
        let iw = matmul(&matmul(r, &self.inertia), &transpose(r));
        let n = self.n();
        let mut out = MassMatrix::zeros(n * n);
        for (i, di) in self.dofs.iter().enumerate() {
            for (j, dj) in self.dofs.iter().enumerate() {
                out[i * n + j] = match (*di < 3, *dj < 3) {
                    (true, true) if di == dj => self.moving(),
                    (false, false) => iw[di - 3][dj - 3],
                    _ => 0.0,
                };
            }
        }
        if self.cable_moving > 0.0 {
            for s in spans {
                let mu = self.rope * s.straight / 3.0;
                // The anchor's velocity per twist component: e_i for v, e_i x b for w.
                let column = |d: usize| -> V3 {
                    let mut e = [0.0; 3];
                    e[d % 3] = 1.0;
                    if d < 3 { e } else { cross(e, s.b) }
                };
                for (i, di) in self.dofs.iter().enumerate() {
                    let ci = column(*di);
                    for (j, dj) in self.dofs.iter().enumerate() {
                        let cj = column(*dj);
                        out[i * n + j] += mu * (dot(ci, cj) - dot(ci, s.u) * dot(cj, s.u));
                    }
                }
            }
        }
        out
    }

    /// With effects.cable_inertia, the cables' swing across themselves: each straight span pivots at its exit point, its
    /// sections at s / l_f of the anchor's speed across the cable, v_P - u (u . v_P), so it carries
    /// T = mu |v_perp|^2 / 2 with mu = rho l_f / 3: a mass M = mu (1 - u u^T) at the anchor that changes with its place
    /// (`swing_mass` in `platform_mass_at`). Its velocity terms by Lagrange on the anchor P as a particle,
    /// F = M a + M' v - grad_P (v^T M v) / 2 with a = J xi' + w x (w x b): M' v = mu' v_perp - mu (u' (u . v) + u (u' . v)),
    /// mu' = rho / 3 grad l_f . v, u' = grad u v, and grad_P (v^T M v) / 2 = rho / 6 grad l_f |v_perp|^2 - mu (u . v)
    /// grad u^T v (`span_gradients`); the wrench (F, b x F) without M J xi' in the degrees of freedom.
    fn swing_bias(&self, spans: &[Span], xi: &[f64]) -> PerDof {
        let mut full = [0.0; 6];
        let (v, w) = self.full(xi);
        for (k, s) in spans.iter().enumerate() {
            let Some((grad_lf, grad_u)) = self.span_gradients(k, s) else { continue };
            let vp = add(v, cross(w, s.b));
            let mu = self.rope * s.straight / 3.0;
            let along = dot(s.u, vp);
            let across = sub(vp, scale(s.u, along));
            let turn: V3 = std::array::from_fn(|i| dot(grad_u[i], vp));
            let back: V3 = std::array::from_fn(|j| (0..3).map(|i| grad_u[i][j] * vp[i]).sum());
            let mu_rate = self.rope / 3.0 * dot(grad_lf, vp);
            let centripetal = cross(w, cross(w, s.b));
            let at_rest = sub(centripetal, scale(s.u, dot(s.u, centripetal)));
            let f: V3 = std::array::from_fn(|i| {
                mu * at_rest[i] + mu_rate * across[i]
                    - mu * (turn[i] * along + s.u[i] * dot(turn, vp))
                    - self.rope / 6.0 * grad_lf[i] * dot(across, across)
                    + mu * along * back[i]
            });
            let moment = cross(s.b, f);
            (0..3).for_each(|i| (full[i], full[3 + i]) = (full[i] + f[i], full[3 + i] + moment[i]));
        }
        self.dofs.iter().map(|d| full[*d]).collect()
    }

    /// What the cables have to give the platform besides its acceleration: c + g = (0, 0, m g, w x I_w w), and the
    /// cables' weight of the rigid model (`cable_weight`).
    fn platform_bias(&self, pose: &[f64], xi: &[f64]) -> PerDof {
        let (p, r) = self.place(pose);
        // The cables' weight needs the spans; without it (rope 0) they are not looked at.
        match if self.rope > 0.0 { self.spans_at(p, &r) } else { Some(Default::default()) } {
            Some(spans) => self.platform_bias_at(&r, &spans, None, xi),
            None => PerDof::filled(self.n(), f64::NAN),
        }
    }

    /// `platform_bias` at the pose's rotation `r`, with the cables `spans` there (not read where the cables have no
    /// mass) and, elastic, their free lengths `free` (`cable_weight`).
    fn platform_bias_at(&self, r: &M3, spans: &[Span], free: Option<&[f64]>, xi: &[f64]) -> PerDof {
        let (_, w) = self.full(xi);
        let iw = matmul(&matmul(r, &self.inertia), &transpose(r));
        let gyro = cross(w, mul(&iw, w));
        let full = [0.0, 0.0, self.moving() * self.g, gyro[0], gyro[1], gyro[2]];
        let mut bias: PerDof = self.dofs.iter().map(|d| full[*d]).collect();
        bias.iter_mut().zip(self.cable_weight(spans, free).0).for_each(|(b, c)| *b += c);
        if self.cable_moving > 0.0 {
            bias.iter_mut().zip(self.swing_bias(spans, xi)).for_each(|(b, c)| *b += c);
        }
        bias
    }

    /// How far cable `k`'s drum sits below its pulley's swivel point, z_E - z_D (`runs`; negative for a drum above it).
    fn drop(&self, k: usize) -> f64 {
        -self.runs[k] * self.cables[k].axis[2]
    }

    /// The cables' own weight (`rope` > 0): the wrench in the degrees of freedom that the platform's equation takes, and
    /// the potential V. A span's mass hangs at the height of its middle, V = rho g l (z_P - z_E) / 2 with l the cable in
    /// it: elastic, its free length, a state of its own, so the anchor takes the force rho g l / 2 e_z (half the span's
    /// weight; the exact elastic catenary agrees to 7e-5 N, see the tests) and the drum -dV/dl = -rho g (z_P - z_E) / 2
    /// (`tensions`); rigid, l = L(pose) and the tension t is the one at the drum, so dL/dP = -u brings that share to the
    /// anchor: the force rho g / 2 (L e_z - (z_P - z_E) u). Each with its moment b x f.
    fn cable_weight(&self, spans: &[Span], free: Option<&[f64]>) -> (PerDof, f64) {
        let mut full = [0.0; 6];
        let mut potential = 0.0;
        if self.rope > 0.0 {
            let half = 0.5 * self.rope * self.g;
            for (k, s) in spans.iter().enumerate().filter(|(k, _)| !self.cut[*k]) {
                // The cable paid out has come up from the drum to the pulley, `drop` higher: rho g h l.
                let (dz, lift) = (s.dz, self.rope * self.g * self.drop(k));
                let f = match free {
                    Some(l) => {
                        potential += (half * dz + lift) * l[k];
                        [0.0, 0.0, half * l[k]]
                    }
                    None => {
                        potential += (half * dz + lift) * s.length;
                        let along = half * dz + lift;
                        [-along * s.u[0], -along * s.u[1], half * s.length - along * s.u[2]]
                    }
                };
                let moment = cross(s.b, f);
                (0..3).for_each(|i| {
                    full[i] += f[i];
                    full[3 + i] += moment[i];
                });
            }
        }
        (self.dofs.iter().map(|d| full[*d]).collect(), potential)
    }

    /// The sag constant c = (w l_h)^2 EA l_f / (12 L) of a cable (`sagged`): w its weight per metre, l_f its straight
    /// span, l_h that span's horizontal part, L its whole length.
    fn sag(&self, s: &Span) -> f64 {
        let w = self.rope * self.g;
        (w * s.straight * s.u[0].hypot(s.u[1])).powi(2) * self.ea * s.straight / (12.0 * s.length)
    }

    /// The sagging cables' pull beyond their chords, as the wrench in the degrees of freedom the platform's equation
    /// takes (elastic, `rope` > 0; zero otherwise): the cable's energy (l / EA) W(t0, c) changes with the sag constant c
    /// over the anchor's place too (the span's horizontal part and its length), and dW/dc = -1 / (2 T) at a fixed t0
    /// (T^3 - t0 T^2 - c / 2 = 0 gives dT/dc = T / (2 (T^3 + c))), so the anchor takes F = l / (2 EA T) grad_P c, with
    /// its moment b x F (`sag_gradient`). About (w l_h)^2 l / (12 T l_h): 5e-5 N at 10 g/m and 20 N, where the at-rest
    /// tensions settle to 1e-11 N.
    fn sag_pull(&self, spans: &[Span], free: &[f64], tension: &[f64]) -> PerDof {
        let mut full = [0.0; 6];
        if !(self.elastic && self.rope > 0.0) {
            return PerDof::zeros(self.n());
        }
        for (k, s) in spans.iter().enumerate() {
            if !(tension[k] > 0.0) {
                continue;
            }
            let Some(gradient) = self.sag_gradient(k, s) else { continue };
            let f = scale(gradient, free[k] / (2.0 * self.ea * tension[k]));
            let moment = cross(s.b, f);
            (0..3).for_each(|i| (full[i], full[3 + i]) = (full[i] + f[i], full[3 + i] + moment[i]));
        }
        self.dofs.iter().map(|d| full[*d]).collect()
    }

    /// The gradient over the anchor's place of cable `k`'s sag constant c = (w l_h)^2 EA l_f / (12 L) at its span `s`,
    /// c (2 grad l_h / l_h + grad l_f / l_f - grad L / L); `None` where c is 0. grad L = -u. The straight part
    /// l_f = sqrt(m^2 - r^2), m the anchor's distance q from the pulley's centre M; the pulley swivels so that its plane
    /// holds the anchor and M moves across that plane only, so grad m = q / m and grad l_f = q / l_f. The cable's
    /// direction u turns by -n (dP . n) / l_f for a step dP along the plane's normal n to it (the tangent point slides
    /// along u), and with the swivel, d gamma = dP . e_v / P_u (e_v = e_z x e_u, P_u the anchor's distance from the
    /// swivel's axis), about the axis: grad u = -n n^T / l_f + (e_z x u) e_v^T / P_u. l_h = l_f |u_h| (u_h u's
    /// horizontal part) has grad l_h = |u_h| grad l_f + l_f (u_x grad u_x + u_y grad u_y) / |u_h|.
    fn sag_gradient(&self, k: usize, s: &Span) -> Option<V3> {
        let (c, horizontal) = (self.sag(s), s.u[0].hypot(s.u[1]));
        if !(c > 0.0 && horizontal > 0.0) {
            return None;
        }
        let (straight, [dx, dy, _]) = self.span_gradients(k, s)?;
        let level: V3 = std::array::from_fn(|j| {
            horizontal * straight[j] + s.straight * (s.u[0] * dx[j] + s.u[1] * dy[j]) / horizontal
        });
        let level_h = s.straight * horizontal;
        Some(std::array::from_fn(|j| c * (2.0 * level[j] / level_h + straight[j] / s.straight + s.u[j] / s.length)))
    }

    /// The gradients over the anchor's place of cable `k`'s straight part l_f and of its direction u (the rows d u_i / dP)
    /// at its span `s` (`sag_gradient`): grad l_f = q / l_f, grad u = -n n^T / l_f + (e_z x u) e_v^T / P_u.
    fn span_gradients(&self, k: usize, s: &Span) -> Option<(V3, [V3; 3])> {
        let cable = &self.cables[k];
        let anchor = sub(s.exit, scale(s.u, s.straight));
        let (eu, pu, ..) = pulley_plane(cable, self.pulley, anchor)?;
        let straight = scale(sub(anchor, add(cable.exit, scale(eu, self.pulley))), 1.0 / s.straight);
        let ev = cross(cable.axis, eu);
        let (n, turn) = (cross(ev, s.u), cross(cable.axis, s.u));
        let du = |i: usize| -> V3 { std::array::from_fn(|j| -n[i] * n[j] / s.straight + turn[i] * ev[j] / pu) };
        Some((straight, [du(0), du(1), du(2)]))
    }

    /// The free length of a cable that holds the tension `t` at the length L of `s`: l = L / (1 + t0 / EA), t0 the straight
    /// cable's tension of the same strain (`unsagged`).
    fn free_for(&self, s: &Span, t: f64) -> f64 {
        s.length / (1.0 + unsagged(t, self.sag(s)) / self.ea)
    }

    /// What the spring of tension `spring` (straight-cable tension `t0`, sag constant `c`, stretch `e` = L - l of the
    /// free length `l`) pulls the drum with: minus the derivative of its energy over l, t L / l - W / EA; where there is
    /// no sag t (1 + e / (2 l)).
    fn drum_share(&self, spring: f64, t0: f64, c: f64, e: f64, l: f64) -> f64 {
        if c == 0.0 { spring * (1.0 + e / (2.0 * l)) } else { spring * (1.0 + e / l) - pull_work(t0, c) / self.ea }
    }

    /// The energy in a cable's spring at the free length `l`: EA e^2 / (2 l) for e = L - l > 0, none slack; with sag
    /// (l / EA) W(t0), slack too.
    fn spring_energy(&self, s: &Span, l: f64) -> f64 {
        let c = self.sag(s);
        if c == 0.0 {
            let e = (s.length - l).max(0.0);
            0.5 * self.ea * e * e / l
        } else {
            l / self.ea * pull_work(self.ea * (s.length - l) / l, c)
        }
    }

    /// The static wrench at a pose with the payload on, for the workspace: (0, 0, (m + payload) g), and the cables' own
    /// weight at that pose (the rigid model's).
    fn weight(&self, spans: &[Span]) -> Vec<f64> {
        let full = [0.0, 0.0, (self.mass + self.payload) * self.g, 0.0, 0.0, 0.0];
        let mut w: Vec<f64> = self.dofs.iter().map(|d| full[*d]).collect();
        w.iter_mut().zip(self.cable_weight(spans, None).0).for_each(|(b, c)| *b += c);
        w
    }

    /// The tensions `solve` gives for the wrench of the platform at rest at a pose. Elastic with heavy cables that wrench
    /// holds the cables' free lengths, which the tensions set (`free_for`): from those of the reference tension, two
    /// rounds more take it to about 1e-11 N (each one by a factor of rho g L / (2 EA), 2e-7).
    fn at_rest(&self, spans: &[Span], pose: &[f64], solve: impl Fn(&[f64]) -> Option<Vec<f64>>) -> Option<Vec<f64>> {
        if !(self.elastic && self.rope > 0.0) {
            return solve(&self.platform_bias(pose, &vec![0.0; self.n()]));
        }
        let rot = self.place(pose).1;
        let mut t = vec![self.t_ref; self.m()];
        for _ in 0..3 {
            let free: Vec<f64> = spans.iter().zip(&t).map(|(s, t)| self.free_for(s, *t)).collect();
            let mut w = self.platform_bias_at(&rot, spans, Some(&free), &vec![0.0; self.n()]);
            w.iter_mut().zip(self.sag_pull(spans, &free, &t)).for_each(|(w, f)| *w -= f);
            t = solve(&w)?;
        }
        Some(t)
    }

    /// The tensions that hold the platform at rest at a pose, by the distribution; `None` outside the wrench-feasible
    /// workspace.
    pub fn static_tensions(&self, pose: &[f64]) -> Option<Vec<f64>> {
        let spans = self.spans(pose)?;
        let a = self.structure(&spans);
        self.at_rest(&spans, pose, |w| distribute(&a, w, self.t_min, self.t_max, self.t_ref))
    }

    /// The tensions the motors' angles count on at rest at a pose: the distribution's (`static_tensions`), which the
    /// feedforward and `equilibrium` ask too, so that the platform hangs at the pose on cables stretched by them
    /// (`forward`); the closed form t_ref + A^+ (w - A t_ref) without the band beyond the wrench-feasible workspace.
    /// The closed form alone, smoother in the pose, asked -8.7 N of cable 5 at (0.3, -0.2, 1.3) m turned (0.05, -0.03,
    /// 0.08): a slack cable, and the platform 1.5 mrad off. Where a cable reaches a bound the distribution has a kink
    /// in the pose, and the cables' speed setpoints one of L / EA times the jump in the tension's slope.
    fn rest_tensions(&self, spans: &[Span], pose: &[f64]) -> Option<Vec<f64>> {
        let a = self.structure(spans);
        let (n, m) = (self.n(), self.m());
        self.at_rest(spans, pose, |w| {
            if let Some(t) = distribute(&a, w, self.t_min, self.t_max, self.t_ref) {
                return Some(t);
            }
            let aat: Vec<f64> =
                (0..n * n).map(|rc| (0..m).map(|k| a[rc / n * m + k] * a[rc % n * m + k]).sum()).collect();
            let miss: Vec<f64> =
                (0..n).map(|r| w[r] - (0..m).map(|k| a[r * m + k] * self.t_ref).sum::<f64>()).collect();
            let y = solve(&aat, &miss)?;
            Some((0..m).map(|k| self.t_ref + (0..n).map(|r| a[r * m + k] * y[r]).sum::<f64>()).collect())
        })
    }

    /// The cables' free lengths that the motors' angles stand for at a pose, l = L / (1 + t / EA) at `rest_tensions`
    /// where the cables stretch, l = L where they do not.
    fn rest_lengths(&self, pose: &[f64]) -> Option<Vec<f64>> {
        let spans = self.spans(pose)?;
        if !self.elastic {
            return Some(spans.iter().map(|s| s.length).collect());
        }
        let t = self.rest_tensions(&spans, pose)?;
        Some(spans.iter().zip(&t).map(|(s, t)| self.free_for(s, *t)).collect())
    }

    /// `rest_lengths` inside the wrench-feasible workspace, `None` outside it.
    fn free_lengths(&self, pose: &[f64]) -> Option<Vec<f64>> {
        self.static_tensions(pose)?;
        self.rest_lengths(pose)
    }

    /// `forward` from `warm`'s pose with its Jacobian (from the pose of the lengths without it): the Jacobian of the
    /// last step, `None` where it does not settle (the tool NaN).
    fn settle(&self, motors: &[f64], tool: &mut [f64], warm: Option<Forwarded>) -> Option<MassMatrix> {
        let (n, m) = (self.n(), self.m());
        let free: PerCable = (0..m).map(|k| motors[k] / self.winches[k].ratio()).collect();
        let stretch = if self.elastic { 1.0 + self.t_ref / self.ea } else { 1.0 };
        let stretched: PerCable = free.iter().map(|l| l * stretch).collect();
        let (start, mut chord) = match warm {
            Some(last) => (Some(last.pose), Some(last.jacobian)),
            None => (self.pose_of_lengths(&stretched, &self.home), None),
        };
        let Some(mut pose) = start else {
            tool[..n].fill(f64::NAN);
            return None;
        };
        if !self.elastic {
            tool[..n].copy_from_slice(&pose);
            return Some(MassMatrix::default());
        }
        let at_rest = PerCable::zeros(m);
        let residual = |pose: &[f64]| -> Option<PerDof> {
            let (p, rot) = self.place(pose);
            let spans = self.spans_at(p, &rot)?;
            let t = self.tensions(&spans, &at_rest, &free, &at_rest).platform;
            let (a, w) = (self.structure(&spans), self.platform_bias_at(&rot, &spans, Some(&free), &at_rest[..n]));
            let pull = self.sag_pull(&spans, &free, &t);
            Some((0..n).map(|r| (0..m).map(|k| a[r * m + k] * t[k]).sum::<f64>() + pull[r] - w[r]).collect())
        };
        // The potential the equilibrium is the least of: the platform's and the cables' weight and the taut cables'
        // springs.
        let energy = |pose: &[f64]| -> Option<f64> {
            let (p, rot) = self.place(pose);
            let spans = self.spans_at(p, &rot)?;
            let springs = spans
                .iter()
                .zip(&free)
                .enumerate()
                .filter(|(k, _)| !self.cut[*k])
                .map(|(_, (s, l))| self.spring_energy(s, *l));
            Some(springs.sum::<f64>() + self.moving() * self.g * p[2] + self.cable_weight(&spans, Some(&free)).1)
        };
        let size = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        for _ in 0..50 {
            let Some(miss) = residual(&pose) else { break };
            let (jacobian, cached) = match chord.take() {
                Some(jacobian) => (jacobian, true),
                None => {
                    let mut jacobian = MassMatrix::zeros(n * n);
                    for c in 0..n {
                        let mut step = PerDof::zeros(n);
                        step[c] = 1e-7;
                        let up = residual(&self.moved(&pose, &step));
                        step[c] = -1e-7;
                        let down = residual(&self.moved(&pose, &step));
                        let (Some(up), Some(down)) = (up, down) else { break };
                        (0..n).for_each(|r| jacobian[r * n + c] = (up[r] - down[r]) / 2e-7);
                    }
                    (jacobian, false)
                }
            };
            // The residual is the potential's slope taken back, so a step downhill has a positive product with it. Where
            // Newton's is not (every cable slack, the Jacobian zero), the longest step along the residual, halved below.
            let downhill = |step: &PerDof| (0..n).map(|r| step[r] * miss[r]).sum::<f64>() > 0.0;
            // `solve` on copies, which are the stack's here.
            let newton = {
                let (mut a, mut x) = (jacobian, miss.iter().map(|v| -v).collect::<PerDof>());
                solve_in_place(&mut a, &mut x).then_some(x)
            }
            .filter(downhill);
            // The last call's Jacobian whose step is not downhill: this pose's own, in the next round.
            if cached && newton.is_none() {
                continue;
            }
            let mut step = newton.unwrap_or_else(|| {
                let most = miss.iter().fold(0.0f64, |s, v| s.max(v.abs()));
                miss.iter().map(|v| v * 0.05 / most).collect()
            });
            let longest = step.iter().fold(0.0f64, |s, v| s.max(v.abs()));
            if longest > 0.05 {
                step.iter_mut().for_each(|v| *v *= 0.05 / longest);
            }
            if longest < 1e-12 {
                tool[..n].copy_from_slice(&self.moved(&pose, &step));
                return Some(jacobian);
            }
            // A step is taken where it lowers the potential, or, near the equilibrium where the potential changes by
            // less than its rounding, where it shrinks the residual and does not raise the potential beyond that.
            let Some(here) = energy(&pose) else { break };
            let mut next = None;
            for _ in 0..30 {
                let trial = self.moved(&pose, &step);
                let (lower, smaller) = (
                    energy(&trial).map(|e| (e < here, e <= here + 1e-12 * (1.0 + here.abs()))),
                    residual(&trial).is_some_and(|r| size(&r) < size(&miss)),
                );
                if lower.is_some_and(|(lower, level)| lower || level && smaller) {
                    next = Some(trial);
                    break;
                }
                step.iter_mut().for_each(|v| *v *= 0.5);
            }
            match next {
                Some(next) => {
                    pose = next;
                    chord = cached.then_some(jacobian);
                }
                // The last call's Jacobian whose step helps nothing: this pose's own, in the next round.
                None if cached => {}
                // The residual at its rounding floor: no step helps any more.
                None => {
                    tool[..n].copy_from_slice(&pose);
                    return Some(jacobian);
                }
            }
        }
        tool[..n].fill(f64::NAN);
        None
    }

    /// The pose whose cables are `lengths` long (pulley to anchor): Gauss-Newton through G = -A^T from `start`, no step
    /// longer than 50 mm or 50 mrad, until a step is below 1e-14, or the steps still to come add up to less than 1e-14;
    /// `None` where it does not settle within 100 steps. Lengths that no pose fits exactly give the pose that fits them
    /// best: there the misfit r = L - l leaves a residual, and Gauss-Newton, which leaves out the misfit's curvature
    /// sum r_k d2L_k, slows down (by 0.97 a step at 12 mm off, the motors of a weak drive's run 2.5 rad behind); once a
    /// step shrinks by less than half, Newton steps on the misfit's gradient -A r take over, its Hessian by central
    /// differences of the gradient (0.1 um, 0.1 urad), as long as they go downhill.
    fn pose_of_lengths(&self, lengths: &[f64], start: &[f64]) -> Option<PerDof> {
        let (n, m) = (self.n(), self.m());
        // A A^T and A r at a pose: Gauss-Newton solves (A A^T) step = A r, Newton H step = A r with H = -d(A r)/d xi.
        // A A^T only where asked for: the Newton steps' differences need A r alone.
        let at = |pose: &[f64], gauss: bool| -> Option<(Vec<f64>, Vec<f64>)> {
            let spans = self.spans(pose)?;
            let a = self.structure(&spans);
            let aat = if gauss {
                (0..n * n).map(|rc| (0..m).map(|k| a[rc / n * m + k] * a[rc % n * m + k]).sum()).collect()
            } else {
                Vec::new()
            };
            let rhs = (0..n).map(|r| (0..m).map(|k| a[r * m + k] * (spans[k].length - lengths[k])).sum()).collect();
            Some((aat, rhs))
        };
        let (mut pose, mut last, mut slow) = (start.iter().copied().collect::<PerDof>(), f64::INFINITY, false);
        for _ in 0..100 {
            let (aat, rhs) = at(&pose, true)?;
            let newton = || -> Option<Vec<f64>> {
                let mut h = vec![0.0; n * n];
                for c in 0..n {
                    let mut e = vec![0.0; n];
                    e[c] = 1e-7;
                    let up = at(&self.moved(&pose, &e), false)?.1;
                    e[c] = -1e-7;
                    let down = at(&self.moved(&pose, &e), false)?.1;
                    (0..n).for_each(|r| h[r * n + c] = -(up[r] - down[r]) / 2e-7);
                }
                let sym: Vec<f64> = (0..n * n).map(|rc| 0.5 * (h[rc] + h[rc % n * n + rc / n])).collect();
                solve(&sym, &rhs).filter(|step| (0..n).map(|r| step[r] * rhs[r]).sum::<f64>() > 0.0)
            };
            let mut step = match slow.then(newton).flatten() {
                Some(step) => step,
                None => solve(&aat, &rhs)?,
            };
            let longest = step.iter().fold(0.0f64, |s, v| s.max(v.abs()));
            if longest > 0.05 {
                step.iter_mut().for_each(|v| *v *= 0.05 / longest);
            }
            pose = self.moved(&pose, &step);
            // At a ratio r the steps still to come add up to longest r / (1 - r).
            let r = longest / last;
            if longest < 1e-14 || last.is_finite() && r < 0.95 && longest * r / (1.0 - r) < 1e-14 {
                return Some(pose);
            }
            slow |= last.is_finite() && r > 0.5;
            last = longest;
        }
        None
    }

    /// G' xi: the cables' length acceleration at the twist `xi` with no platform acceleration, per cable:
    /// -u . (w x (w x b)) + w_P^T H w_P, w_P = v + w x b the anchor's speed and H = -du/dP the Hessian of the length
    /// over the anchor's place (by central differences of u, 1 um).
    fn length_curvature(&self, spans: &[Span], pose: &[f64], xi: &[f64]) -> Vec<f64> {
        let (p, _) = self.place(pose);
        let (v, w) = self.full(xi);
        spans
            .iter()
            .zip(&self.cables)
            .map(|(s, c)| {
                let wp = add(v, cross(w, s.b));
                let anchor = add(p, s.b);
                let h = 1e-6;
                let mut hw = [0.0; 3];
                for i in 0..3 {
                    let mut e = [0.0; 3];
                    e[i] = h;
                    let up = span(c, self.pulley, add(anchor, e)).map_or([f64::NAN; 3], |s| s.2);
                    let down = span(c, self.pulley, sub(anchor, e)).map_or([f64::NAN; 3], |s| s.2);
                    for (j, out) in hw.iter_mut().enumerate() {
                        *out -= (up[j] - down[j]) / (2.0 * h) * wp[i];
                    }
                }
                -dot(s.u, cross(w, cross(w, s.b))) + dot(wp, hw)
            })
            .collect()
    }

    /// The push at the tool on the platform, taken off its bias (M xi' = A t - bias): the wrench of its virtual power per
    /// unit of each component of the twist (`sim_core::tool_force_on_rates`, through `pose_rate`).
    fn pushed(&self, s: &[f64], bias: &mut [f64]) {
        let n = self.n();
        if let Some(push) = sim_core::tool_force_on_rates(self, s, &self.push, n..2 * n) {
            bias.iter_mut().zip(push).for_each(|(b, p)| *b -= p);
        }
    }

    /// Pose and twist of a state.
    fn platform<'a>(&self, s: &'a [f64]) -> (&'a [f64], &'a [f64]) {
        let n = self.n();
        (&s[..n], &s[n..2 * n])
    }

    /// Free lengths and their rates, rotor angles and speeds of a state.
    fn winch_state(&self, s: &[f64], spans: &[Span]) -> (Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>) {
        let (n, m) = (self.n(), self.m());
        if self.elastic {
            let at = |k: usize| s[2 * n + k * m..2 * n + (k + 1) * m].to_vec();
            return (at(0), at(1), at(2), at(3));
        }
        let (_, xi) = self.platform(s);
        let rates = self.length_rates(spans, xi);
        let lengths: Vec<f64> = spans.iter().map(|s| s.length).collect();
        let ratio = |k: usize| self.winches[k].ratio();
        let rotor = (0..m).map(|k| ratio(k) * lengths[k]).collect();
        let speed = (0..m).map(|k| ratio(k) * rates[k]).collect();
        (lengths, rates.to_vec(), rotor, speed)
    }

    fn brakes<'a>(&self, s: &'a [f64]) -> &'a [f64] {
        let (n, m) = (self.n(), self.m());
        let at = if self.elastic { 2 * n + 4 * m } else { 2 * n };
        &s[at..at + m]
    }

    /// L' = G xi = -A^T xi.
    fn length_rates(&self, spans: &[Span], xi: &[f64]) -> PerCable {
        self.length_rates_with(&self.structure(spans), xi)
    }

    /// `length_rates` with the structure matrix `a` known.
    fn length_rates_with(&self, a: &[f64], xi: &[f64]) -> PerCable {
        let (n, m) = (self.n(), self.m());
        (0..m).map(|k| -(0..n).map(|r| a[r * m + k] * xi[r]).sum::<f64>()).collect()
    }

    /// The elastic cables' tensions at lengths L (rates L') and free lengths l (rates l').
    fn tensions(&self, spans: &[Span], rates: &[f64], free: &[f64], free_rates: &[f64]) -> Tensions {
        let m = self.m();
        let mut out = Tensions { platform: PerCable::zeros(m), drum: PerCable::zeros(m), damper: PerCable::zeros(m) };
        for k in (0..m).filter(|k| !self.cut[*k]) {
            let e = spans[k].length - free[k];
            let (t0, c) = (self.ea * e / free[k], self.sag(&spans[k]));
            // A sagging cable pulls slack too; the damping is the stretch's, taut.
            let spring = sagged(t0, c);
            if spring > 0.0 {
                let damping = if e > 0.0 { self.damping / free[k] * (rates[k] - free_rates[k]) } else { 0.0 };
                let total = (spring + damping).max(0.0);
                out.damper[k] = total - spring;
                out.platform[k] = total;
                out.drum[k] = self.drum_share(spring, t0, c, e, free[k]) + out.damper[k];
            }
            // The span's weight on its free length and the lift from the drum to the pulley (`cable_weight`): -dV/dl.
            out.drum[k] -= self.rope * self.g * (0.5 * spans[k].dz + self.drop(k));
        }
        out
    }

    /// Rigid model: the platform's acceleration (twist rate), the cables' length accelerations, and per winch the
    /// force into its gearbox (after the rotor's acceleration) and out of it, at the cable (N).
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> (Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>) {
        let (n, m) = (self.n(), self.m());
        let (pose, xi) = self.platform(s);
        let nan = || (vec![f64::NAN; n], vec![f64::NAN; m], vec![f64::NAN; m], vec![f64::NAN; m]);
        let Some(spans) = self.spans(pose) else { return nan() };
        let (lengths, rates, rotor, speed) = self.winch_state(s, &spans);
        let brakes = self.brakes(s);
        let a = self.structure(&spans);
        let curve = self.length_curvature(&spans, pose, xi);
        let mass = self.platform_mass(pose);
        let mut bias = self.platform_bias(pose, xi);
        self.pushed(s, &mut bias);
        let drive: Vec<f64> = (0..m)
            .map(|k| self.winches[k].rigid_drive(torque[k], rotor[k], speed[k], brakes[k], self.brake_engaged).0)
            .collect();
        let out: Vec<f64> = (0..m).map(|k| self.winches[k].output_torque(lengths[k], rates[k])).collect();
        // G = -A^T: G^T x = -A x.
        let solve_with = |loss: &[f64]| -> Vec<f64> {
            let inertia: Vec<f64> =
                (0..m).map(|k| loss[k] * self.winches[k].reflected_inertia() + self.drum_mass[k]).collect();
            let mut mm = mass;
            for i in 0..n {
                for j in 0..n {
                    mm[i * n + j] += (0..m).map(|k| a[i * m + k] * inertia[k] * a[j * m + k]).sum::<f64>();
                }
            }
            let rhs: Vec<f64> = (0..n)
                .map(|i| {
                    -(0..m).map(|k| a[i * m + k] * (loss[k] * drive[k] + out[k] - inertia[k] * curve[k])).sum::<f64>()
                        - bias[i]
                })
                .collect();
            solve(&mm, &rhs).unwrap_or_else(|| vec![f64::NAN; n])
        };
        let length_acc = |acc: &[f64]| -> Vec<f64> {
            (0..m).map(|k| curve[k] - (0..n).map(|r| a[r * m + k] * acc[r]).sum::<f64>()).collect()
        };
        // The loss factors of the torques going in, at their fixed point (`mech::settled_loss`).
        let loss = sim_components::mech::settled_loss(vec![1.0; m], |loss| {
            let lacc = length_acc(&solve_with(loss));
            (0..m)
                .map(|k| {
                    let w = &self.winches[k];
                    w.gearbox.loss_factor(drive[k] - w.reflected_inertia() * lacc[k], rates[k])
                })
                .collect()
        });
        let acc = solve_with(&loss);
        let lacc = length_acc(&acc);
        let into: Vec<f64> = (0..m).map(|k| drive[k] - self.winches[k].reflected_inertia() * lacc[k]).collect();
        let outs = (0..m).map(|k| loss[k] * into[k]).collect();
        (acc, lacc, into, outs)
    }

    /// The tensions of either model at a state: the springs' where the cables stretch; where they do not, what the drums
    /// hold against the gearboxes and friction.
    fn state_tensions(&self, s: &[f64], torque: &[f64]) -> Vec<f64> {
        let (pose, xi) = self.platform(s);
        let Some(spans) = self.spans(pose) else { return vec![f64::NAN; self.m()] };
        if self.elastic {
            let (free, free_rates, ..) = self.winch_state(s, &spans);
            return self.tensions(&spans, &self.length_rates(&spans, xi), &free, &free_rates).platform.to_vec();
        }
        let (lengths, rates, ..) = self.winch_state(s, &spans);
        let (_, lacc, _, out) = self.rigid_solve(s, torque);
        (0..self.m())
            .map(|k| self.drum_mass[k] * lacc[k] - out[k] - self.winches[k].output_torque(lengths[k], rates[k]))
            .collect()
    }

    /// The platform's twist rate, in either model.
    fn twist_acceleration(&self, s: &[f64], torque: &[f64]) -> Vec<f64> {
        let n = self.n();
        if self.elastic {
            let mut d = vec![0.0; self.state_len()];
            self.derivatives(s, torque, &mut d);
            d[n..2 * n].to_vec()
        } else {
            self.rigid_solve(s, torque).0
        }
    }

    /// Pose rate from twist: p' = v, r' = J_l(r)^-1 w.
    fn pose_rate(&self, pose: &[f64], xi: &[f64]) -> PerDof {
        if !self.spatial {
            return xi.iter().copied().collect();
        }
        let r = mul(&left_jacobian_inverse([pose[3], pose[4], pose[5]]), [xi[3], xi[4], xi[5]]);
        PerDof::from_iter([xi[0], xi[1], xi[2], r[0], r[1], r[2]])
    }

    /// Twist from pose rate: w = J_l(r) r'.
    fn twist(&self, pose: &[f64], rate: &[f64]) -> Vec<f64> {
        if !self.spatial {
            return rate.to_vec();
        }
        let w = mul(&left_jacobian([pose[3], pose[4], pose[5]]), [rate[3], rate[4], rate[5]]);
        vec![rate[0], rate[1], rate[2], w[0], w[1], w[2]]
    }

    /// The cables' stiffness EA / l alone, summed over the cables as K = sum EA / l_k a_k a_k^T (n x n, in the degrees
    /// of freedom), at the free lengths of the platform held at rest at `pose`.
    pub fn cable_stiffness(&self, pose: &[f64]) -> Option<Vec<f64>> {
        let spans = self.spans(pose)?;
        let t = self.static_tensions(pose)?;
        let (n, m) = (self.n(), self.m());
        let a = self.structure(&spans);
        // EA / l = (EA + t0) / L of the straight cable, times the sag's slope dT / dt0 = T^3 / (T^3 + c) (Ernst's).
        let k: Vec<f64> = (0..m)
            .map(|k| {
                let (c, t0) = (self.sag(&spans[k]), unsagged(t[k], self.sag(&spans[k])));
                let slope = t[k].powi(3) / (t[k].powi(3) + c);
                slope * (self.ea + t0) / spans[k].length
            })
            .collect();
        Some((0..n * n).map(|rc| (0..m).map(|c| a[rc / n * m + c] * k[c] * a[rc % n * m + c]).sum()).collect())
    }

    /// The cables' dampers on the platform held at rest at `pose`, the drums held: a taut cable's c / l on its stretch's
    /// rate L' = -a^T xi (`tensions`), summed as C = sum c / l_k a_k a_k^T (n x n, in the degrees of freedom), l_k the
    /// free length of rest. Zero without effects.cable_damping.
    pub fn cable_damping(&self, pose: &[f64]) -> Option<Vec<f64>> {
        let spans = self.spans(pose)?;
        let t = self.static_tensions(pose)?;
        let (n, m) = (self.n(), self.m());
        let a = self.structure(&spans);
        let c: Vec<f64> = (0..m)
            .map(|k| {
                let free = self.free_for(&spans[k], t[k]);
                if spans[k].length > free { self.damping / free } else { 0.0 }
            })
            .collect();
        Some((0..n * n).map(|rc| (0..m).map(|k| a[rc / n * m + k] * c[k] * a[rc % n * m + k]).sum()).collect())
    }

    /// The whole stiffness of the platform with the drums held at the free lengths of rest at `pose`: minus the
    /// derivative of the cables' wrench on it over a small twist (central differences of 1 um and 1 urad), so with
    /// the stiffness of the tensions turning with the cables (the geometric part) and the pulleys.
    pub fn stiffness(&self, pose: &[f64]) -> Option<Vec<f64>> {
        let (n, m) = (self.n(), self.m());
        let spans = self.spans(pose)?;
        let t = self.static_tensions(pose)?;
        let free: Vec<f64> = (0..m).map(|k| self.free_for(&spans[k], t[k])).collect();
        let wrench = |p: &[f64]| -> Option<Vec<f64>> {
            let spans = self.spans(p)?;
            let a = self.structure(&spans);
            let tension = self.tensions(&spans, &vec![0.0; m], &free, &vec![0.0; m]).platform;
            Some((0..n).map(|r| (0..m).map(|k| a[r * m + k] * tension[k]).sum()).collect())
        };
        let mut k = vec![0.0; n * n];
        for c in 0..n {
            let mut step = vec![0.0; n];
            step[c] = 1e-6;
            let up = wrench(&self.moved(pose, &step))?;
            step[c] = -1e-6;
            let down = wrench(&self.moved(pose, &step))?;
            for r in 0..n {
                k[r * n + c] = -(up[r] - down[r]) / 2e-6;
            }
        }
        // Symmetric up to the differences' error and the non-conservative part of a turning moment.
        Some((0..n * n).map(|rc| 0.5 * (k[rc] + k[rc % n * n + rc / n])).collect())
    }

    /// The platform's natural frequencies on its cables at a pose, Hz, lowest first: the eigenvalues of
    /// L^-1 K L^-T with M = L L^T (Cholesky), the drums held.
    pub fn natural_frequencies(&self, pose: &[f64]) -> Option<Vec<f64>> {
        let n = self.n();
        let k = self.stiffness(pose)?;
        let mm = self.platform_mass(pose);
        let mut l = vec![0.0; n * n];
        for i in 0..n {
            for j in 0..=i {
                let s: f64 = mm[i * n + j] - (0..j).map(|c| l[i * n + c] * l[j * n + c]).sum::<f64>();
                l[i * n + j] = if i == j { s.sqrt() } else { s / l[j * n + j] };
            }
        }
        // C = L^-1 K L^-T, column by column through forward substitution.
        let lower = |b: &[f64]| -> Vec<f64> {
            let mut x = vec![0.0; n];
            for i in 0..n {
                x[i] = (b[i] - (0..i).map(|c| l[i * n + c] * x[c]).sum::<f64>()) / l[i * n + i];
            }
            x
        };
        let mut y = vec![0.0; n * n];
        for c in 0..n {
            let col = lower(&(0..n).map(|r| k[r * n + c]).collect::<Vec<_>>());
            for r in 0..n {
                y[r * n + c] = col[r];
            }
        }
        let mut cmat = vec![0.0; n * n];
        for r in 0..n {
            let row = lower(&y[r * n..r * n + n]);
            for c in 0..n {
                cmat[c * n + r] = row[c];
            }
        }
        let eig = eigenvalues(cmat, n);
        Some(eig.iter().map(|e| e.max(0.0).sqrt() / TAU).collect())
    }

    /// The twist and its rate from the pose's speed and acceleration (w' = J_l r'' + (d/dt J_l) r', the latter by
    /// central differences along r').
    fn twist_and_rate(&self, pos: &[f64], vel: &[f64], acc: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let n = self.n();
        let xi = self.twist(pos, &vel[..n]);
        let mut rate = self.twist(pos, &acc[..n]);
        if self.spatial {
            let rv = [vel[3], vel[4], vel[5]];
            let speed = norm(rv);
            if speed > 0.0 {
                let h = 1e-4 / speed;
                let at = |s: f64| left_jacobian([pos[3] + s * rv[0], pos[4] + s * rv[1], pos[5] + s * rv[2]]);
                let (up, down) = (mul(&at(h), rv), mul(&at(-h), rv));
                // (d/dt J_l) r' = (J_l(r + h r') - J_l(r - h r')) r' / (2 h).
                for i in 0..3 {
                    rate[3 + i] += (up[i] - down[i]) / (2.0 * h);
                }
            }
        }
        (xi, rate)
    }

    /// The motor torques of the rigid, loss-free model for a pose, twist and twist rate: the tensions of the
    /// distribution for the platform's wrench, and the winches' own inertia on the cables' length accelerations.
    fn torques_for(&self, pose: &[f64], xi: &[f64], xi_rate: &[f64], out: &mut [f64]) {
        let (n, m) = (self.n(), self.m());
        let Some(spans) = self.spans(pose) else {
            out.fill(f64::NAN);
            return;
        };
        let a = self.structure(&spans);
        let mass = self.platform_mass(pose);
        let bias = self.platform_bias(pose, xi);
        let w: Vec<f64> = (0..n).map(|r| (0..n).map(|c| mass[r * n + c] * xi_rate[c]).sum::<f64>() + bias[r]).collect();
        // Beyond the cables' band the feedforward still asks for the distribution's nearest: unbounded tensions.
        let t = distribute(&a, &w, self.t_min, self.t_max, self.t_ref)
            .or_else(|| distribute(&a, &w, -1e12, 1e12, self.t_ref))
            .unwrap_or_else(|| vec![f64::NAN; m]);
        let curve = self.length_curvature(&spans, pose, xi);
        for k in 0..m {
            let j = &self.winches[k];
            let lacc = curve[k] - (0..n).map(|r| a[r * m + k] * xi_rate[r]).sum::<f64>();
            out[k] = (self.drum_mass[k] * lacc - t[k]) / j.ratio() + j.rotor_inertia * j.ratio() * lacc;
        }
    }

    /// The losses of one moment: per winch its bearings' friction, its motor's friction with the brake, its gearbox;
    /// per cable its damper; then the stops and what the ripple gives off. And per winch the gearbox's loss as a torque
    /// at the rotor.
    fn losses(&self, s: &[f64], torque: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let m = self.m();
        let (pose, xi) = self.platform(s);
        let mut powers = vec![0.0; 4 * m + 2];
        let mut at_rotor = vec![0.0; m];
        let Some(spans) = self.spans(pose) else { return (vec![f64::NAN; 4 * m + 2], at_rotor) };
        let (free, free_rates, rotor, speed) = self.winch_state(s, &spans);
        let brakes = self.brakes(s);
        let rigid = (!self.elastic).then(|| self.rigid_solve(s, torque));
        let damper = self.elastic.then(|| {
            let rates = self.length_rates(&spans, xi);
            let t = self.tensions(&spans, &rates, &free, &free_rates);
            (0..m).map(|k| t.damper[k] * (rates[k] - free_rates[k])).collect::<Vec<_>>()
        });
        for k in 0..m {
            let j = &self.winches[k];
            let [friction, stop, shaft, drag] =
                j.losses(free[k], free_rates[k], speed[k], brakes[k], self.brake_engaged);
            let gear = match &rigid {
                Some((_, _, into, out)) => {
                    at_rotor[k] = (into[k] - out[k]) / j.ratio();
                    (into[k] - out[k]) * free_rates[k]
                }
                None => {
                    let g = j.gearbox.torque(rotor[k], speed[k], free[k], free_rates[k]);
                    at_rotor[k] = g.rotor - g.output / j.ratio();
                    j.gearbox.loss_power(rotor[k], speed[k], free[k], free_rates[k])
                }
            };
            powers[3 * k..3 * k + 3].copy_from_slice(&[friction, shaft, gear + drag]);
            powers[3 * m + k] = damper.as_ref().map_or(0.0, |d| d[k]);
            powers[4 * m] += stop;
            powers[4 * m + 1] += (torque[k] - j.ripple.apply(torque[k], rotor[k])) * speed[k];
        }
        (powers, at_rotor)
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let (n, m) = (self.n(), self.m());
        let (pose, xi) = self.platform(s);
        let Some(spans) = self.spans(pose) else { return [f64::NAN; 3] };
        let mass = self.platform_mass(pose);
        let mut kinetic = 0.5 * (0..n * n).map(|rc| xi[rc / n] * mass[rc] * xi[rc % n]).sum::<f64>();
        let (p, _) = self.place(pose);
        let (free, free_rates, rotor, speed) = self.winch_state(s, &spans);
        let potential = self.moving() * self.g * p[2] + self.cable_weight(&spans, self.elastic.then_some(&free[..])).1;
        let mut elastic = 0.0;
        for k in 0..m {
            let j = &self.winches[k];
            elastic += j.stop_energy(free[k]);
            if self.elastic {
                kinetic += 0.5 * self.drum_mass[k] * free_rates[k].powi(2) + 0.5 * j.rotor_inertia * speed[k].powi(2);
                elastic += j.gearbox.energy(rotor[k], free[k]);
                if !self.cut[k] {
                    elastic += self.spring_energy(&spans[k], free[k]);
                }
            } else {
                kinetic += 0.5 * (self.drum_mass[k] + j.reflected_inertia()) * free_rates[k].powi(2);
            }
        }
        [kinetic, potential, elastic]
    }

    /// The least-norm share of the platform's wrench `w` per cable, A^+ w: what the parts of the torque breakdown count
    /// for inertia and gravity (the pretension the motors also hold shows in the rest).
    fn least_norm(a: &[f64], w: &[f64]) -> Vec<f64> {
        let n = w.len();
        let m = a.len() / n;
        let aat: Vec<f64> = (0..n * n).map(|rc| (0..m).map(|k| a[rc / n * m + k] * a[rc % n * m + k]).sum()).collect();
        let y = solve(&aat, w).unwrap_or_else(|| vec![f64::NAN; n]);
        (0..m).map(|k| (0..n).map(|r| a[r * m + k] * y[r]).sum()).collect()
    }
}

impl CableRobot {
    /// Cable `k`'s mass in the frame's (effects.cable_inertia), all rho (capacity + run) of it: the cable wound on the
    /// drum, rho (capacity - l), at the drum's centre D = E + run axis; the run, rho run, from D to the pulley's swivel
    /// point E, moving along it at the drum's speed l'; the free length l between E and the anchor P (the pulley's wrap
    /// taken as the straight E to P), a point at the share f of the way moving at (1 - f) a + f P', a = l' (P - E) / l,
    /// the cable entering at E (l' u rigid; stretched, faster by L / l) and leaving with the anchor (as the kinetic
    /// energy has it: rho l l'^2 / 2 along, rho l / 6 |P'_perp|^2 across). So the first moment rho ((capacity - l) D +
    /// run (D + E) / 2 + l (E + P) / 2), the momentum rho (l' (E - D) + l (a + P') / 2), its rate; the angular momentum
    /// rho (l' D x E + l (E x (a + P') / 2 + (P - E) x (a / 6 + P' / 3))).
    fn cable_momentum(&self, f: &mut sim_core::FrameMomentum, k: usize, anchor: V3, speed: V3, l: f64, rate: f64) {
        let (rho, run, e) = (self.rope, self.runs[k], self.cables[k].exit);
        let capacity = self.cable_moving / rho;
        let drum = add(e, scale(self.cables[k].axis, run));
        let d = sub(anchor, e);
        let a = scale(d, rate / l);
        f.mass += rho * (capacity + run);
        for i in 0..3 {
            f.first_moment[i] +=
                rho * ((capacity - l) * drum[i] + run * 0.5 * (drum[i] + e[i]) + l * 0.5 * (e[i] + anchor[i]));
            f.linear[i] += rho * (rate * (e[i] - drum[i]) + 0.5 * l * (a[i] + speed[i]));
        }
        let along = cross(drum, e);
        let (mid, tip) = (cross(e, add(a, speed)), cross(d, add(scale(a, 1.0 / 6.0), scale(speed, 1.0 / 3.0))));
        for i in 0..3 {
            f.angular[i] += rho * (rate * along[i] + l * (0.5 * mid[i] + tip[i]));
        }
    }
}

impl Machine for CableRobot {
    /// The cables, which can snap (`cable.<winch id>`): a snapped one is gone from the platform's forces, the drum's and the energy, so
    /// it needs the elastic cables.
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        (0..self.m())
            .map(|k| sim_core::FaultPart {
                id: format!("cable.{}", MOTOR_IDS[k]),
                kinds: vec!["snap"],
                needs: Some("cable_stretch"),
            })
            .collect()
    }
    /// A cable snaps from severity 0.5 up and is whole below it: a snap has no half.
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        let Some(k) = part.strip_prefix("cable.").and_then(|id| MOTOR_IDS[..self.m()].iter().position(|m| *m == id))
        else {
            return false;
        };
        if kind != "snap" {
            return false;
        }
        self.cut[k] = severity >= 0.5;
        true
    }
    /// The platform (payload at its centre p) at its twist (v, w): m v, p x m v + R I R^T w. And each winch's spin on
    /// the frame, about its axis `h` (`frame.winch_spin_axes`; by default horizontal and square to the cable's direction
    /// at the winch): the drum, which pays the cable out at the speed l' with the radius r, turns at l' / r about h
    /// (J_drum l' / r = m_drum r l'), and the rotor at the motor's speed; h (m_drum r l' + J_rotor w_rotor). With
    /// effects.cable_inertia the cable on the drum, rho (capacity - l), turns with it, and the cable is in the frame's mass,
    /// first moment and momentum (`cable_momentum`); without it the cable's mass is not (its weight, the potential's, is).
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        let (pose, xi) = self.platform(s);
        let (p, r) = self.place(pose);
        let (v, w) = self.full(xi);
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        sim_components::base::add_point(&mut f, self.moving(), p, v);
        let turning = mul(&matmul(&matmul(&r, &self.inertia), &transpose(&r)), w);
        (0..3).for_each(|k| f.angular[k] += turning[k]);
        if let Some(spans) = self.spans(pose) {
            let (free, rates, _, speed) = self.winch_state(s, &spans);
            for k in 0..self.m() {
                // With effects.cable_inertia the cable still on the drum, rho (capacity - l), turns with it. The l paid out runs
                // along its span: like its weight (the potential's), its mass is not in the frame's, nor its momentum.
                let paid = if self.cable_moving > 0.0 { self.rope * (free[k] + self.runs[k]) } else { 0.0 };
                let turning = self.drum_mass[k] - paid;
                let spin = turning * self.drum_radius * rates[k] + self.winches[k].rotor_inertia * speed[k];
                (0..3).for_each(|i| f.angular[i] += self.spin[k][i] * spin);
                if self.cable_moving > 0.0 {
                    let anchor = add(p, mul(&r, self.cables[k].anchor));
                    let speed = add(v, cross(w, mul(&r, self.cables[k].anchor)));
                    self.cable_momentum(&mut f, k, anchor, speed, free[k], rates[k]);
                }
            }
        }
        Some(f)
    }
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }

    /// Per cable its highest tension against the rating (breaking load over the safety factor) and how far it fell
    /// below the least tension that keeps it taut (0 allowed).
    fn rating_checks(&self) -> Vec<RatingCheck> {
        (0..self.m())
            .flat_map(|k| {
                [
                    RatingCheck {
                        check: "cable-max-tension",
                        signal: format!("cable.{}.tension", MOTOR_IDS[k]),
                        motor: Some(k),
                        limit: self.t_max,
                        life: false,
                    },
                    RatingCheck {
                        check: "cable-min-tension",
                        signal: format!("cable.{}.shortfall", MOTOR_IDS[k]),
                        motor: Some(k),
                        limit: 0.0,
                        life: false,
                    },
                ]
            })
            .collect()
    }

    /// NaN where the pose cannot be held (see `unreachable`).
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        match self.free_lengths(tool) {
            Some(l) => (0..self.m()).for_each(|k| motors[k] = self.winches[k].ratio() * l[k]),
            None => motors.fill(f64::NAN),
        }
    }

    /// The motors' cable to the pose. Rigid: the pose of those lengths (`pose_of_lengths`). Elastic: where the platform
    /// hangs at rest on cables of those free lengths l, its static equilibrium A t = w with t = EA (L - l) / l on each
    /// taut cable (none on a slack one): eight cables fix six degrees of freedom and their pretension, so any free
    /// lengths have one pose, whatever tensions they were set up for (the closed form's of `inverse`, the
    /// distribution's of `equilibrium`, or neither, as the motors of a run with a following error stand). Newton on
    /// the residual A t - w from the pose of the lengths stretched at the reference tension, its Jacobian by central
    /// differences (0.1 um, 0.1 urad), each step halved until it lowers the potential (weight and cable springs) whose
    /// least the equilibrium is; where Newton's step is not downhill (every cable slack), one along the residual. No
    /// step longer than 50 mm or 50 mrad. Settled at a step below 1e-12 m (rad), or where no step helps any more (at
    /// the rounding floor). NaN where it does not settle within 50 steps. Newton starts from the pose at the nearest point
    /// of the `ANCHOR_STEP` grid of free lengths instead (found as above, and kept until the lengths leave its cell),
    /// with the Jacobian it took its last step with, as long as that one's steps go downhill (a chord method: the
    /// Jacobian of a pose at most half a millimetre of cable away; recomputed at the pose where a step fails); as above
    /// where that does not settle. That saves the pose of the lengths, which took about 16 Gauss-Newton steps from the
    /// box's centre, and the 2 n residuals of each Jacobian; the pose then differs by Newton's tolerance, not more, and
    /// depends on the motor angles alone. The controller asks for it every position cycle, for the tool's following
    /// error.
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        if !self.elastic {
            self.settle(motors, tool, None);
            return;
        }
        let m = self.m();
        let key: Short<i64, 8> =
            (0..m).map(|k| (motors[k] / self.winches[k].ratio() / ANCHOR_STEP).round() as i64).collect();
        let anchor = self.last_forward.get().filter(|a| a.key[..] == key[..]).or_else(|| {
            let grid: PerCable = (0..m).map(|k| key[k] as f64 * ANCHOR_STEP * self.winches[k].ratio()).collect();
            let mut pose = PerDof::zeros(self.n());
            let jacobian = self.settle(&grid, &mut pose, None)?;
            let anchor = Forwarded { key, pose, jacobian };
            self.last_forward.set(Some(anchor.clone()));
            Some(anchor)
        });
        if anchor.and_then(|a| self.settle(motors, tool, Some(a))).is_none() {
            self.settle(motors, tool, None);
        }
    }

    fn state_len(&self) -> usize {
        2 * self.n() + self.m() * if self.elastic { 5 } else { 1 }
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let (n, m) = (self.n(), self.m());
        state.clear();
        state.extend_from_slice(&tool[..n]);
        state.extend(vec![0.0; n]);
        let (Some(spans), Some(t)) = (self.spans(tool), self.static_tensions(tool)) else {
            state.iter_mut().for_each(|v| *v = f64::NAN);
            state.resize(self.state_len(), f64::NAN);
            torque.fill(f64::NAN);
            return;
        };
        let (mut free, mut rotors) = (vec![0.0; m], vec![0.0; m]);
        for k in 0..m {
            let j = &self.winches[k];
            let (l, drum) = if self.elastic {
                let l = self.free_for(&spans[k], t[k]);
                let (e, c) = (spans[k].length - l, self.sag(&spans[k]));
                let weight = 0.5 * self.rope * self.g * spans[k].dz;
                (l, self.drum_share(t[k], self.ea * e / l, c, e, l) - weight)
            } else {
                (spans[k].length, t[k])
            };
            // At rest the gearbox holds the drum against its cable and the stops.
            let out = -drum - j.output_torque(l, 0.0);
            let rotor = j.ratio() * (l + if self.elastic { j.gearbox.static_twist(out) } else { 0.0 });
            free[k] = l;
            rotors[k] = rotor;
            torque[k] = j.ripple.invert(out / j.ratio(), rotor);
        }
        if self.elastic {
            state.extend(&free);
            state.extend(vec![0.0; m]);
            state.extend(&rotors);
            state.extend(vec![0.0; m]);
        }
        state.resize(self.state_len(), 0.0);
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let (n, m) = (self.n(), self.m());
        let (pose, xi) = self.platform(s);
        out[..n].copy_from_slice(&self.pose_rate(pose, xi));
        if !self.elastic {
            let (acc, ..) = self.rigid_solve(s, torque);
            out[n..2 * n].copy_from_slice(&acc);
            let Some(spans) = self.spans(pose) else {
                out.fill(f64::NAN);
                return;
            };
            let (_, _, _, speed) = self.winch_state(s, &spans);
            let brakes = self.brakes(s);
            for k in 0..m {
                out[2 * n + k] = self.winches[k].brake.torque(self.brake_engaged, speed[k], brakes[k]).1;
            }
            return;
        }
        // The pose placed and the structure matrix once, for the spans, the rates and the platform.
        let (p, rot) = self.place(pose);
        let Some(spans) = self.spans_at(p, &rot) else {
            out.fill(f64::NAN);
            return;
        };
        let state = |k: usize| &s[2 * n + k * m..2 * n + (k + 1) * m];
        let (free, free_rates, rotor, speed) = (state(0), state(1), state(2), state(3));
        let brakes = self.brakes(s);
        let a = self.structure(&spans);
        let rates = self.length_rates_with(&a, xi);
        let t = self.tensions(&spans, &rates, free, free_rates);
        let mut bias = self.platform_bias_at(&rot, &spans, Some(free), xi);
        let springs: PerCable = (0..m).map(|k| t.platform[k] - t.damper[k]).collect();
        bias.iter_mut().zip(self.sag_pull(&spans, free, &springs)).for_each(|(b, f)| *b -= f);
        self.pushed(s, &mut bias);
        let mut acc: PerDof =
            (0..n).map(|r| (0..m).map(|k| a[r * m + k] * t.platform[k]).sum::<f64>() - bias[r]).collect();
        if !solve_in_place(&mut self.platform_mass_at(&rot, &spans), &mut acc) {
            acc.fill(f64::NAN);
        }
        out[n..2 * n].copy_from_slice(&acc);
        for k in 0..m {
            let j = &self.winches[k];
            let (gear, rotor_acc, brake_rate) =
                j.rotor(torque[k], rotor[k], speed[k], free[k], free_rates[k], brakes[k], self.brake_engaged);
            out[2 * n + k] = free_rates[k];
            out[2 * n + m + k] =
                (gear.output + j.output_torque(free[k], free_rates[k]) + t.drum[k]) / self.drum_mass[k];
            out[2 * n + 2 * m + k] = speed[k];
            out[2 * n + 3 * m + k] = rotor_acc;
            out[2 * n + 4 * m + k] = brake_rate;
        }
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let n = self.n();
        let (pose, xi) = self.platform(s);
        pos[..n].copy_from_slice(pose);
        vel[..n].copy_from_slice(&self.pose_rate(pose, xi));
    }

    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let (n, m) = (self.n(), self.m());
        let pose = s[..n].to_vec();
        let xi = self.twist(&pose, &vel[..n]);
        s[n..2 * n].copy_from_slice(&xi);
        if self.elastic {
            let Some(spans) = self.spans(&pose) else { return };
            let rates = self.length_rates(&spans, &xi);
            for k in 0..m {
                s[2 * n + m + k] = rates[k];
                s[2 * n + 3 * m + k] = self.winches[k].ratio() * rates[k];
            }
        }
    }

    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (n, m) = (self.n(), self.m());
        let (pose, _) = self.platform(s);
        if self.elastic {
            // The rotors are states of their own: the spans only tell whether the pose can be drawn.
            let (p, r) = self.place(pose);
            if self.cables.iter().all(|c| pulley_plane(c, self.pulley, add(p, mul(&r, c.anchor))).is_some()) {
                pos[..m].copy_from_slice(&s[2 * n + 2 * m..2 * n + 3 * m]);
                vel[..m].copy_from_slice(&s[2 * n + 3 * m..2 * n + 4 * m]);
            } else {
                pos[..m].fill(f64::NAN);
                vel[..m].fill(f64::NAN);
            }
            return;
        }
        let Some(spans) = self.spans(pose) else {
            pos[..m].fill(f64::NAN);
            vel[..m].fill(f64::NAN);
            return;
        };
        let (_, _, rotor, speed) = self.winch_state(s, &spans);
        pos[..m].copy_from_slice(&rotor);
        vel[..m].copy_from_slice(&speed);
    }

    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        let n = self.n();
        self.feedforward_torque_moving(pos, &vec![0.0; n], acc, out);
    }

    /// The rigid model at a steady twist: per winch, at the cable's speed L' = -A^T xi, the motor shaft's friction (with
    /// the gearbox's drag) at i L' and the drum's bearings f(L') through the gearbox as `rigid_solve` takes it,
    /// f / (i loss). The loss factor at the power of the whole load on the gearbox (the cable's steady tension of
    /// `torques_for` and f), as there: a cable paying out drives its gearbox back, which then takes eta off f, not on.
    /// With effects.gearbox_mesh_friction also the mesh's friction on the tension at rest there, (1 - eta) of its torque
    /// at the rotor, along the motion.
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let n = self.n();
        let xi = self.twist(pos, &vel[..n]);
        let Some(spans) = self.spans(&pos[..n]) else { return out.fill(0.0) };
        let rates = self.length_rates(&spans, &xi);
        let mut held = vec![0.0; self.m()];
        self.torques_for(pos, &xi, &vec![0.0; n], &mut held);
        // The tension at rest there, which the mesh friction is in proportion to (no speed terms).
        let mut resting = vec![0.0; self.m()];
        self.torques_for(pos, &vec![0.0; n], &vec![0.0; n], &mut resting);
        for (k, w) in self.winches.iter().enumerate() {
            let (i, v) = (w.ratio(), rates[k]);
            let friction = w.friction.torque(v);
            out[k] = w.shaft.torque(i * v) + friction / (i * w.gearbox.loss_factor(i * held[k] + friction, v));
            // The mesh friction on the torque the gear holds, the cable's tension (`Gearbox::mesh_friction`), against the
            // motion: (1 - eta) of it, which the integrator carried and took past the target when the motion stopped.
            if w.gearbox.mesh_stiffness > 0.0 && v != 0.0 {
                out[k] += (1.0 - w.gearbox.efficiency) * resting[k].abs() * v.signum();
            }
        }
    }

    /// The twist and its rate from the pose's speed and acceleration (w' = J_l r'' + (d/dt J_l) r', the latter by
    /// central differences along r'), then `torques_for`.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let (xi, rate) = self.twist_and_rate(pos, vel, acc);
        self.torques_for(pos, &xi, &rate, out);
    }

    /// Each cable's tension in the rigid loss-free model at a pose, speed and acceleration of the tool (the distribution
    /// for the wrench M xi' + c + g, the unbounded one where the band holds none, as the feedforward's): what the
    /// time-optimal plan keeps within the cables' band (`tension_band`).
    /// Linear in the acceleration wherever no cable sits at a bound, as the plan fits it.
    /// The cables' band: `cable.min_tension_n` to the breaking load over the safety factor, as the rating checks.
    fn tension_band(&self) -> Option<[f64; 2]> {
        Some([self.t_min, self.t_max])
    }
    fn rigid_tensions(&self, pos: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        self.rigid_tensions_moving(pos, &vec![0.0; self.n()], acc, out);
    }
    fn rigid_tensions_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let (n, m) = (self.n(), self.m());
        let (xi, rate) = self.twist_and_rate(pos, vel, acc);
        let Some(spans) = self.spans(&pos[..n]) else { return out.extend(vec![f64::NAN; m]) };
        let a = self.structure(&spans);
        let mass = self.platform_mass(pos);
        let bias = self.platform_bias(pos, &xi);
        let w: Vec<f64> = (0..n).map(|r| (0..n).map(|c| mass[r * n + c] * rate[c]).sum::<f64>() + bias[r]).collect();
        let t = distribute(&a, &w, self.t_min, self.t_max, self.t_ref)
            .or_else(|| distribute(&a, &w, -1e12, 1e12, self.t_ref))
            .unwrap_or_else(|| vec![f64::NAN; m]);
        out.extend(t);
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.attached = attached;
    }
    /// Elastic: the winches' gearboxes commit where the step ended (their mesh friction's and hysteresis's anchors).
    fn after_step(&mut self, s: &mut [f64], _dt: f64) {
        let (n, m) = (self.n(), self.m());
        if self.elastic {
            for k in 0..m {
                self.winches[k].gearbox.commit(s[2 * n + 2 * m + k], s[2 * n + k]);
            }
        }
    }
    fn memory(&self) -> Vec<f64> {
        sim_components::mech::Gearbox::anchors(self.winches.iter().map(|j| &j.gearbox))
    }
    fn set_memory(&mut self, memory: &[f64]) {
        sim_components::mech::Gearbox::set_anchors(self.winches.iter_mut().map(|j| &mut j.gearbox), memory)
    }

    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        let Some(spans) = self.spans(self.platform(s).0) else { return 1 };
        let (lengths, rates, ..) = self.winch_state(s, &spans);
        (0..self.m()).map(|k| self.winches[k].stop_substeps(lengths[k], rates[k], dt)).max().unwrap_or(1)
    }
    /// The push acts on the platform, beyond the cables, in either model (`pushed`); its power is the budget's crash
    /// row.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push.clear();
        self.push.extend_from_slice(force);
        true
    }

    /// The gearboxes, in the order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some(law) = &self.thermal else { return };
        for (winch, rise) in self.winches.iter_mut().filter(|w| !w.coupled).zip(rises) {
            winch.gearbox.efficiency = law.gearbox_efficiency(*rise) * winch.extra_efficiency;
            winch.shaft.set_oil(law.viscosity_factor(*rise));
        }
    }

    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.natural_frequencies(tool_pose)?.first().copied()
    }
    /// `natural_frequencies` with each mode's damping ratio from the cables' dampers (`cable_damping`).
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        let (Some(k), Some(c)) = (self.stiffness(tool_pose), self.cable_damping(tool_pose)) else { return Vec::new() };
        let mut modes = sim_components::chain::matrix_modes(&self.platform_mass(tool_pose), &k, &c, self.n());
        modes.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        modes
    }

    /// Out of the cables' reach (an anchor at its pulley), outside the wrench-feasible workspace (no tensions within
    /// the band hold the platform with its payload at rest), or a winch beyond its capacity.
    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        let Some(spans) = self.spans(tool) else { return Some("error-target-out-of-range") };
        let a = self.structure(&spans);
        if distribute(&a, &self.weight(&spans), self.t_min, self.t_max, self.t_ref).is_none() {
            return Some("error-cable-wrench-infeasible");
        }
        let (min, max) = self.winches[0].range;
        let free = self.free_lengths(tool)?;
        free.iter().any(|l| *l < min - slack || *l > max + slack).then_some("error-joint-beyond-stop")
    }

    /// The structure matrix's condition number, the turns weighed by the platform's size.
    /// What the gearboxes twist at rest anywhere in the tool's box (`rest_sag`).
    fn setpoint_slack(&self) -> f64 {
        // On a copy: `rest_sag` switches the payload, and nothing else it reads changes after `new`.
        *self.rest_slack.get_or_init(|| self.clone().rest_sag())
    }

    fn condition(&self, tool: &[f64]) -> Option<f64> {
        let Some(spans) = self.spans(tool) else { return Some(f64::INFINITY) };
        let (n, m) = (self.n(), self.m());
        let mut a = self.structure(&spans);
        for (r, d) in self.dofs.iter().enumerate() {
            if *d >= 3 {
                (0..m).for_each(|k| a[r * m + k] /= self.size);
            }
        }
        let aat: Vec<f64> = (0..n * n).map(|rc| (0..m).map(|k| a[rc / n * m + k] * a[rc % n * m + k]).sum()).collect();
        let eig = eigenvalues(aat, n);
        let (least, most) = (eig[0], eig[n - 1]);
        Some(if least > 1e-24 * most { (most / least).sqrt() } else { f64::INFINITY })
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let m = self.m();
        let mut out = Vec::new();
        for k in 0..m {
            out.push(SignalInfo::new(
                format!("cable.{}.tension", MOTOR_IDS[k]),
                CABLE_KEYS[k],
                "quantity-cable-tension",
                "N",
            ));
            out.push(SignalInfo::new(
                format!("cable.{}.shortfall", MOTOR_IDS[k]),
                CABLE_KEYS[k],
                "quantity-cable-shortfall",
                "N",
            ));
            out.push(SignalInfo::new(
                format!("cable.{}.length", MOTOR_IDS[k]),
                CABLE_KEYS[k],
                "quantity-cable-length",
                "m",
            ));
        }
        out.push(SignalInfo::new("platform.condition", "group-platform", "quantity-condition-number", ""));
        for motor in &self.motors {
            out.extend(TORQUE_PARTS.map(|part| {
                SignalInfo::new(
                    format!("motor.{}.torque_{part}", motor.id),
                    motor.key,
                    &format!("quantity-torque-{part}"),
                    "N m",
                )
            }));
        }
        for k in 0..m {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}winch_{}", MOTOR_IDS[k]),
                WINCH_KEYS[k],
                "quantity-friction-power",
                "W",
            ));
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}shaft_{}", MOTOR_IDS[k]),
                MOTOR_KEYS[k],
                "quantity-shaft-friction-power",
                "W",
            ));
            // A winch on a coupling (ratio 1) has no gearbox: its loss is the coupling's, as no gearbox warms.
            let quantity =
                if self.winches[k].coupled { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" };
            out.push(SignalInfo::new(format!("{LOSS_PREFIX}gearbox_{}", MOTOR_IDS[k]), MOTOR_KEYS[k], quantity, "W"));
        }
        for k in 0..m {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}cable_{}", MOTOR_IDS[k]),
                CABLE_KEYS[k],
                "quantity-damping-power",
                "W",
            ));
        }
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}hard_stops"), "group-winch", "quantity-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}other"), "loss-other", "quantity-power-given-off", "W"));
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        for contact in self.friction_contacts() {
            for part in FRICTION_SIGNALS {
                let unit = match part {
                    "speed" => "m/s",
                    "load_scale" => "",
                    _ => "N",
                };
                out.push(SignalInfo::new(
                    format!("{}.friction_{part}", contact.id),
                    contact.owner_key,
                    &format!("quantity-friction-{}", part.replace('_', "-")),
                    unit,
                ));
            }
        }
        out
    }

    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (pose, _) = self.platform(s);
        if let Ok(mut last) = self.last_torque.0.lock() {
            *last = torque.to_vec();
        }
        let tension = self.state_tensions(s, torque);
        let lengths: Vec<f64> =
            self.spans(pose).map_or(vec![f64::NAN; self.m()], |sp| sp.iter().map(|s| s.length).collect());
        for k in 0..self.m() {
            out.extend([tension[k], (self.t_min - tension[k]).max(0.0), lengths[k]]);
        }
        out.push(self.condition(pose).unwrap_or(f64::INFINITY));
    }

    /// Torque breakdown (inertia and gravity as the least-norm shares of the platform's wrench, plus the winches' own
    /// inertia; friction; the rest with the pretension), loss powers, energies, winch friction.
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (n, m) = (self.n(), self.m());
        let (pose, xi) = self.platform(s);
        let Some(spans) = self.spans(pose) else {
            out.extend(vec![f64::NAN; 4 * m + 4 * m + 2 + 3 + 5 * m]);
            return;
        };
        let a = self.structure(&spans);
        let acc = self.twist_acceleration(s, torque);
        let mass = self.platform_mass(pose);
        let bias = self.platform_bias(pose, xi);
        let gravity_w = self.platform_bias(pose, &vec![0.0; n]);
        let inertia_w: Vec<f64> =
            (0..n).map(|r| (0..n).map(|c| mass[r * n + c] * acc[c]).sum::<f64>() + bias[r] - gravity_w[r]).collect();
        let (inertia_t, gravity_t) = (Self::least_norm(&a, &inertia_w), Self::least_norm(&a, &gravity_w));
        let curve = self.length_curvature(&spans, pose, xi);
        let (_, free_rates, _, speed) = self.winch_state(s, &spans);
        let brakes = self.brakes(s);
        let (powers, at_rotor) = self.losses(s, torque);
        for k in 0..m {
            let j = &self.winches[k];
            let lacc = curve[k] - (0..n).map(|r| a[r * m + k] * acc[r]).sum::<f64>();
            let held = j.brake.torque(self.brake_engaged, speed[k], brakes[k]).0;
            let parts = [
                (self.drum_mass[k] * lacc - inertia_t[k]) / j.ratio() + j.rotor_inertia * j.ratio() * lacc,
                -gravity_t[k] / j.ratio(),
                j.shaft.torque(speed[k]) + held + at_rotor[k] + j.friction.torque(free_rates[k]) / j.ratio(),
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(&powers);
        out.extend(self.energy_parts(s));
        for k in 0..m {
            let f = &self.winches[k].friction;
            out.extend([
                free_rates[k],
                f.coulomb * (free_rates[k] / f.smoothing).tanh(),
                f.viscous * free_rates[k],
                0.0,
                1.0,
            ]);
        }
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque).0);
    }

    fn friction_contacts(&self) -> Vec<FrictionContact> {
        (0..self.m()).map(|k| FrictionContact { id: WINCH_CONTACTS[k], owner_key: WINCH_KEYS[k] }).collect()
    }
    /// The winch's bearings and pulley at the cable (`winch.friction_coulomb_n`, `friction_viscous_n_s_m`): N against the
    /// cable's speed in m/s, as the winch is a joint in metres of cable, so the contact is a sliding one (`friction_rotary`
    /// false, the default).
    fn friction_curve(&self, i: usize, speed: f64, _load_scale: f64) -> [f64; 3] {
        let Some(w) = self.winches.get(i) else { return [0.0; 3] };
        [w.friction.coulomb * (speed / w.friction.smoothing).tanh(), w.friction.viscous * speed, 0.0]
    }
    /// The cable runs at most at its motor's highest speed through the gearbox and the drum (`ratio`: rad per m).
    fn friction_speed_limit(&self, i: usize, motor_speed: &[f64]) -> Option<f64> {
        Some(motor_speed.get(i)? / self.winches.get(i)?.ratio())
    }

    fn thermal_parts(&self) -> Vec<ThermalPart> {
        (0..self.m())
            .filter(|k| !self.winches[*k].coupled)
            .enumerate()
            .map(|(i, k)| ThermalPart {
                id: GEARBOX_IDS[k],
                kind: "gearbox",
                owner_key: MOTOR_KEYS[k],
                scene_part: "gearbox",
                scene_index: i,
            })
            .collect()
    }

    /// The frame's posts, each winch (motor and gearbox) behind its pulley, the cables coloured by their tension against
    /// the reference, the platform.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        out.parts.clear();
        out.labels.clear();
        let (pose, _) = self.platform(s);
        let Some(spans) = self.spans(pose) else { return };
        let (p, _) = self.place(pose);
        // The torques of the last signals (zero before any): the rigid model's tensions depend on them.
        let mut torque = self.last_torque.0.lock().map(|t| t.clone()).unwrap_or_default();
        torque.resize(self.m(), 0.0);
        let tension = self.state_tensions(s, &torque);
        let (_, _, rotor, speed) = self.winch_state(s, &spans);
        let grey = [0.55, 0.57, 0.6];
        let floor = self.frame.iter().map(|e| e[2]).fold(f64::INFINITY, f64::min) - 0.1;
        for (k, c) in self.cables.iter().enumerate() {
            let post = [c.exit[0], c.exit[1], floor];
            if !self.frame[..k].iter().any(|e| (e[0] - c.exit[0]).abs() < 1e-6 && (e[1] - c.exit[1]).abs() < 1e-6) {
                let top =
                    self.frame.iter().filter(|e| (e[0] - c.exit[0]).abs() < 1e-6 && (e[1] - c.exit[1]).abs() < 1e-6);
                let height = top.map(|e| e[2]).fold(f64::NEG_INFINITY, f64::max) + 0.1;
                out.parts.push(Part::new(
                    "frame",
                    Shape::Segment { to: [c.exit[0], c.exit[1], height], width: 0.05 },
                    post,
                    grey,
                ));
            }
            let back = add(c.exit, scale(c.axis, 0.12));
            out.parts.push(Part::new(
                "pulley",
                Shape::Cylinder { radius: self.pulley, length: 0.02 },
                c.exit,
                [0.3, 0.3, 0.32],
            ));
            out.parts.push(Part::new(
                sim_core::scene::MOTOR_PART,
                Shape::Box { size: [0.08, 0.08, 0.08] },
                add(back, scale(c.ref_x, -0.1)),
                [0.9, 0.45, 0.1],
            ));
            // The shaft's bar behind the motor turns with the rotor, as on every machine.
            out.parts.push(
                Part::new(
                    "rotor-bar",
                    Shape::Box { size: [0.07, 0.004, 0.012] },
                    add(back, scale(c.ref_x, -0.15)),
                    [0.1; 3],
                )
                .turned(rotor[k]),
            );
            out.parts.push(Part::new(
                "gearbox",
                Shape::Box { size: [0.06, 0.06, 0.06] },
                add(back, scale(c.ref_x, -0.03)),
                [0.25, 0.25, 0.28],
            ));
            out.parts.push(Part::new(
                "drum",
                Shape::Cylinder { radius: self.drum_radius, length: 0.05 },
                add(back, scale(c.ref_x, 0.04)),
                [0.75, 0.75, 0.78],
            ));
            let level = ((tension[k] - self.t_ref) / self.t_ref).clamp(-1.0, 1.0) as f32;
            out.parts.push(
                Part::new(
                    "cable",
                    Shape::Segment { to: add(p, spans[k].b), width: 0.006 },
                    spans[k].exit,
                    sim_core::scene::BELT_COLOR,
                )
                .highlighted(level),
            );
            if self.spatial {
                out.parts.push(Part::new(
                    "platform",
                    Shape::Segment { to: add(p, spans[k].b), width: 0.02 },
                    p,
                    [0.3, 0.45, 0.7],
                ));
            }
            out.labels.push(Label {
                pos: add(back, [0.0, 0.0, 0.1]),
                owner_key: MOTOR_KEYS[k],
                value: speed[k] * 60.0 / TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
            out.labels.push(Label {
                pos: scale(add(spans[k].exit, add(p, spans[k].b)), 0.5),
                owner_key: CABLE_KEYS[k],
                value: tension[k],
                unit_key: "unit-n",
                decimals: 0,
            });
        }
        let size = if self.spatial { 0.08 } else { 0.1 };
        out.parts.push(Part::new("tool", Shape::Box { size: [size, size, size] }, p, [0.2, 0.22, 0.26]));
        if self.attached && self.payload > 0.0 {
            out.parts.push(Part::new(
                "payload",
                Shape::Box { size: [0.08, 0.08, 0.06] },
                add(p, [0.0, 0.0, -0.08]),
                [0.2, 0.7, 0.3],
            ));
        }
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some(self.place(tool).0)
    }
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        let mut scene = Scene::default();
        self.scene(s, &mut scene);
        sim_core::scene::scene_boxes(&scene.parts, &["tool", "payload"])
    }
}

#[cfg(test)]
mod tests;
