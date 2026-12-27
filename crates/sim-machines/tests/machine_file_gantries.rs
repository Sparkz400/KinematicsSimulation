//! Machine files with a yawing gantry bridge and with tools on rotary axes (crates/sim-netlist, `machine.gantry` and
//! `machine.tcp`, docs/machine-files.md): the dual-drive gantry's load share and yaw frequency, the H-bot's racking
//! against the CoreXY's, the tool centre point of the C portal and the five-axis head, each against a hand calculation;
//! the new files through the standard suite, and broken files refused.

use sim_core::{Config, ConfigError, Machine, MachineEntry, Shape};
use sim_machines::{MACHINES, load_file};
use sim_netlist::{ConfigMachine, Netlist};
use std::f64::consts::TAU;
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn file(name: &str) -> &'static MachineEntry {
    load_file(&root().join("machines").join(name)).unwrap_or_else(|e| panic!("{e}"))
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * (1.0 + a.abs().max(b.abs()))
}

/// A shipped file's config with changes.
fn config(name: &str, changes: &[&str]) -> Config {
    let mut cfg = file(name).config();
    for change in changes {
        cfg.set_text(change).unwrap();
    }
    cfg
}

fn machine(cfg: &Config) -> ConfigMachine {
    ConfigMachine::new(cfg, &Netlist::parse(cfg).unwrap()).unwrap()
}

/// What the belt motors turn per metre of X and Y: ratio 5 on 25 teeth of 5 mm, 5 / 19.8944 mm = 251.327 rad/m.
const BELT: f64 = 5.0 / 0.0198944;

/// The pinion of the racks (module 2, 27 teeth, 19.5283 degrees helix): pitch radius 28.6479 mm.
fn pinion_radius() -> f64 {
    0.002 * 27.0 / (2.0 * 19.5283f64.to_radians().cos())
}

/// The model keeps its per-step values in lists of fixed size: at most 12 axes, 16 motors and 16 belt sections. One more
/// is refused with the table and the limit, not a panic in the first step.
#[test]
fn more_axes_motors_or_sections_than_the_model_has_room_for_are_refused_by_name() {
    let cfg = config("dual-gantry.toml", &[]);
    let net = || Netlist::parse(&cfg).unwrap();
    let refused = |net: Netlist| ConfigMachine::new(&cfg, &net).err().unwrap();
    let mut many = net();
    while many.axes.len() <= 12 {
        many.axes.append(&mut net().axes);
    }
    assert_eq!(refused(many), ConfigError::Invalid("machine.axis (at most 12)".into()));
    let mut many = net();
    while many.motors.len() <= 16 {
        many.motors.append(&mut net().motors);
    }
    assert_eq!(refused(many), ConfigError::Invalid("machine.motor (at most 16)".into()));
}

/// The dual-drive gantry's load share by hand. Its bridge is driven at both ends, 0.6 m either side of its centre
/// (B = 1.2 m), each rack behind ratio 10: a motor turns i / r = 10 / 0.0286479 = 349.065 rad per metre of its end.
/// Accelerating along X at a = 2 m/s2 with the bridge kept square, the two ends' forces F1 + F2 carry everything that
/// moves along X, and their moment (B / 2) (F2 - F1) turns the Y carriage (4 kg and the 1 kg payload) round the bridge's
/// centre at its lever e = y - 0.4 m (Y's 0.8 m stroke in the middle of the bridge): F2 - F1 = 2 m e a / B, the lever
/// rule (the nearer end takes more). At y = 0, 0.4 and 0.8 m, e = -0.4, 0 and 0.4 m: the torques differ by
/// 2 * 5 * e * 2 / (1.2 * 349.065) = -0.0190986, 0 and 0.0190986 N m, and their sum stays (the rotors and pinions turn
/// alike at every y). With effects.gantry_yaw off the bridge is held square by its guides and the two motors share
/// equally.
#[test]
fn the_dual_gantry_shares_the_bridge_by_the_lever_rule() {
    let ratio = 10.0 / pinion_radius();
    assert!(close(ratio, 349.065, 1e-5));
    for model in ["effects.belt_stretch = true", "effects.belt_stretch = false"] {
        let gantry = machine(&config("dual-gantry.toml", &[model]));
        let mut sums = Vec::new();
        for (y, e) in [(0.0, -0.4), (0.4, 0.0), (0.8, 0.4)] {
            let mut torque = [0.0; 3];
            gantry.feedforward_torque(&[1.5, y], &[2.0, 0.0], &mut torque);
            let hand = 2.0 * 5.0 * e * 2.0 / (1.2 * ratio);
            assert!(close(torque[1] - torque[0], hand, 1e-9), "{model} at y = {y}: {torque:?} against {hand}");
            assert!(torque[0] > 0.0 && torque[1] > 0.0, "{torque:?}");
            sums.push(torque[0] + torque[1]);
            // Two drives set the yaw: nothing is left for the bridge's joints to hold.
            assert!(gantry.racking_moment(&[1.5, y], &[2.0, 0.0]).unwrap().abs() < 1e-9);
        }
        assert!(close(sums[0], sums[1], 1e-12) && close(sums[1], sums[2], 1e-12), "{sums:?}");
    }
    let square = machine(&config("dual-gantry.toml", &["effects.gantry_yaw = false"]));
    for y in [0.0, 0.8] {
        let mut torque = [0.0; 3];
        square.feedforward_torque(&[1.5, y], &[2.0, 0.0], &mut torque);
        assert!(torque[0] > 0.0 && close(torque[0], torque[1], 1e-12), "{torque:?}");
        assert!(square.racking_moment(&[1.5, y], &[2.0, 0.0]).is_none());
    }
}

/// The dual-drive gantry's yaw frequency by hand. Each end's rack holds its end with the gearbox ([gearbox.mx1]:
/// 26814.4 N m/rad at the pinion, r^2 / k = 0.0286479^2 / 26814.4 = 3.06067e-8 m/N) and the rack (1e8 N/m) in series:
/// k_end = 1 / (3.06067e-8 + 1e-8) = 2.46265e7 N/m. Yawing by psi moves the ends by -/+ 0.6 psi, so the drives hold
/// the yaw with 2 k_end 0.6^2 = 1.77310e7 N m/rad, the bridge's joints with 2e5 more. With the carriage in the middle
/// (no lever, so the yaw does not move along X) and the bridge's inertia raised to 20 kg m2 (and the Y belt stiffened)
/// so that the yaw is the lowest mode: f = sqrt(1.79310e7 / 20) / 2 pi = 150.70 Hz.
#[test]
fn the_dual_gantry_yaws_at_the_frequency_of_its_inertia_and_its_ends() {
    let r = pinion_radius();
    let end = 1.0 / (r * r / 26814.4 + 1.0 / 1e8);
    assert!(close(end, 2.46265e7, 1e-5), "{end}");
    let stiffness = 2.0 * end * 0.36 + 2.0e5;
    let hand = (stiffness / 20.0).sqrt() / TAU;
    assert!(close(hand, 150.70, 1e-4), "{hand}");
    let cfg = config("dual-gantry.toml", &["gantry.inertia_kgm2 = 20.0", "belt.stiffness_ea_n = 5.0e8"]);
    let hz = machine(&cfg).resonance_hz(&[1.5, 0.4]).unwrap();
    assert!(close(hz, hand, 1e-9), "{hz} Hz against {hand} by hand");
    // Off, the bridge has no yaw and its lowest mode is another (higher) one.
    let mut square = cfg.clone();
    square.set_text("effects.gantry_yaw = false").unwrap();
    assert!(machine(&square).resonance_hz(&[1.5, 0.4]).unwrap() > hand * 1.2);
}

/// The dual-drive gantry's modes as shipped (J = 2.657 kg m2), every one with the pinions and the Y pulley held, by hand.
/// x carries the bridge (14 kg), the Y carriage and payload (5 kg) and the Y belt's runs (its loop's 2.0 m, 0.16 kg, none
/// of it on the pulley's lump along x): 19.16 kg on 2 k_end; the yaw J + 5 e^2 on 2 k_end 0.6^2 + 2e5 N m/rad; the Y
/// carriage 5 kg on its belt's two sections, EA (1 + 250 / 451250) (1 / (0.1 + y) + 1 / (1.9 - y)) (its runs' 0.16 kg all on
/// the pulley's lump). The carriage at e = y - 0.4 from the bridge's centre couples x and the yaw by 5 e. In the middle
/// (e = 0): the Y belt 78.10 Hz, x 255.17 Hz and the yaw sqrt(1.79310e7 / 2.657) / 2 pi = 413.45 Hz; at the end y = 0.8
/// (e = 0.4) the belt 67.98 Hz and the pair of x and the yaw from det(K - w^2 M) = 0 with M = [[19.16, 2], [2, 3.457]],
/// 248.60 and 383.83 Hz. The Y belt's damping ratio is its two sections' 100 N s/m each over 2 m w; the yaw's and x's
/// take the racks' and the joints' dampers, more than none. Before the file machine told its modes (`Machine::modes`),
/// it gave its lowest alone, undamped.
#[test]
fn the_dual_gantry_reports_its_yaw_among_its_modes_by_hand() {
    let r = pinion_radius();
    let end = 1.0 / (r * r / 26814.4 + 1.0 / 1e8);
    let (k_x, k_yaw, j) = (2.0 * end, 2.0 * end * 0.36 + 2.0e5, 2.657);
    let m = machine(&config("dual-gantry.toml", &[]));
    let belt = |y: f64| 451250.0 * (1.0 + 250.0 / 451250.0) * (1.0 / (0.1 + y) + 1.0 / (1.9 - y));
    for y in [0.4, 0.8] {
        let e = y - 0.4;
        // The x and yaw pair: a l^2 - b l + c = 0 for l = w^2.
        let (m11, m12, m22) = (19.16, 5.0 * e, j + 5.0 * e * e);
        let (a, b, c) = (m11 * m22 - m12 * m12, k_x * m22 + k_yaw * m11, k_x * k_yaw);
        let root = (b * b - 4.0 * a * c).sqrt();
        let w_belt = (belt(y) / 5.0).sqrt();
        let mut hand = vec![w_belt, ((b - root) / (2.0 * a)).sqrt(), ((b + root) / (2.0 * a)).sqrt()];
        hand.sort_by(f64::total_cmp);
        let modes = m.modes(&[1.5, y]);
        let hz: Vec<f64> = modes.iter().map(|mode| mode.hz).collect();
        assert_eq!(hz.len(), 3, "at y = {y}: {modes:?}");
        for (got, w) in hz.iter().zip(&hand) {
            assert!(
                close(*got, w / TAU, 1e-9),
                "at y = {y}: {hz:?} against {:?} by hand",
                hand.iter().map(|w| w / TAU).collect::<Vec<_>>()
            );
        }
        assert_eq!(m.resonance_hz(&[1.5, y]), Some(hz[0]));
        let at = hand.iter().position(|w| *w == w_belt).unwrap();
        assert!(close(modes[at].damping, 200.0 / (2.0 * 5.0 * w_belt), 1e-9), "{modes:?}");
        assert!(modes.iter().all(|mode| mode.damping > 0.0), "{modes:?}");
    }
    let middle: Vec<f64> = m.modes(&[1.5, 0.4]).iter().map(|mode| mode.hz).collect();
    assert!((middle[0] - 78.10).abs() < 0.01 && (middle[1] - 255.17).abs() < 0.01, "{middle:?}");
    assert!((middle[2] - 413.45).abs() < 0.01 && close(middle[2], (k_yaw / j).sqrt() / TAU, 1e-9), "{middle:?}");
}

/// The H-bot's racking by hand (machines/h-bot.toml with effects.gantry_yaw on). Its belt pulls the bridge's ends along
/// x: per rad of yaw section 1 gets longer by -0.3 m, section 2 by 0.6 m and section 3 by -0.3 m, so the belt's moment
/// on the bridge is -sum(c T) = 0.3 (T1 - 2 T2 + T3), and the head's pull along y is -(T1 - 2 T2 + T3). Accelerating
/// the head (5 kg and the 2 kg payload) along y at 2 m/s2 takes 14 N from the belt: the bridge racks with
/// -0.3 * 14 = -4.2 N m, wherever the head is. Accelerating along x at 2 m/s2 with the head off the bridge's centre
/// (y = 0.4 m: e = 0.4 - 0.25 = 0.15 m, the stroke of 0.5 m in the middle) the belt pulls both ends alike, and the
/// head's inertia turns the bridge: -7 * 0.15 * 2 = -2.1 N m, +2.1 at y = 0.1 m; none in the middle. Rigid and
/// elastic alike: the rigid belt lets the bridge rack, as the head can move along y with the motors held.
#[test]
fn the_h_bot_racks_with_the_head_s_pull_and_off_centre() {
    for model in ["effects.belt_stretch = true", "effects.belt_stretch = false"] {
        let hbot = machine(&config("h-bot.toml", &["effects.gantry_yaw = true", model]));
        for y in [0.1, 0.25, 0.4] {
            let along = hbot.racking_moment(&[0.5, y], &[0.0, 2.0]).unwrap();
            assert!(close(along, -4.2, 1e-9), "{model}: along y at y = {y}: {along}");
        }
        for (y, hand) in [(0.4, -2.1), (0.25, 0.0), (0.1, 2.1)] {
            let across = hbot.racking_moment(&[0.5, y], &[2.0, 0.0]).unwrap();
            assert!(close(across, hand, 1e-9), "{model}: along x at y = {y}: {across} against {hand}");
        }
    }
    assert!(machine(&config("h-bot.toml", &[])).racking_moment(&[0.5, 0.25], &[0.0, 2.0]).is_none());
}

/// The belt points of a file's 3D view at a pose.
fn belt_points(name: &str, pose: &[f64]) -> Vec<[f64; 3]> {
    let entry = file(name);
    let m = (entry.build)(&entry.config()).unwrap();
    let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
    m.equilibrium(pose, &mut state, &mut torque);
    let mut scene = sim_core::Scene::default();
    m.scene(&state, &mut scene);
    let belt = scene.parts.iter().filter(|p| p.id == "belt");
    belt.flat_map(|p| match p.shape {
        Shape::Segment { to, .. } => [p.pos, to],
        _ => panic!("{:?}", p.shape),
    })
    .collect()
}

/// The H-bot's belt lies flat, its sections changing with x and with y: the 3D view draws it in its x-y plane at the
/// height of the bodies (z = 0.06 m), from the motors at y = -0.05 m round the far idler on the head, 0.6 m back from the
/// clamp. At y = 0.3 the head stands at -0.03 + 0.3 = 0.27 m, the far idler at -0.33 m with its radius of 0.012 m: the
/// belt reaches down to -0.342 m round it. The T-gantry's belt runs up and down its Z axis: still in the x-z plane.
#[test]
fn the_h_bot_s_belt_is_drawn_flat() {
    let points = belt_points("h-bot.toml", &[0.5, 0.3]);
    assert!(points.len() > 20 && points.iter().all(|p| (p[2] - 0.06).abs() < 1e-12), "{points:?}");
    let low = points.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    assert!((-0.342 - 1e-12..-0.341).contains(&low), "{low}");
    let gantry = belt_points("t-gantry.toml", &[0.5, 0.3]);
    let spread = |k: usize| {
        let (lo, hi) = gantry.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p[k]), b.max(p[k])));
        hi - lo
    };
    assert!(spread(1) < 0.05 && spread(2) > 0.3, "T-gantry depth spread {}, height spread {}", spread(1), spread(2));
    // Its wheels lie flat with it: the pulleys where the file puts them, (-0.15, -0.05, 0.06) and (1.15, -0.05, 0.06), the
    // far idler at (0.5, -0.33, 0.06), every part of a drive unit and an idler laid flat (`Part::flat`), the motors 0.15 m
    // below the belt, at z = -0.09. The T-gantry's wheels stand upright.
    let wheels = |name: &str| {
        let entry = file(name);
        let m = (entry.build)(&entry.config()).unwrap();
        let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
        m.equilibrium(&[0.5, 0.3], &mut state, &mut torque);
        let mut scene = sim_core::Scene::default();
        m.scene(&state, &mut scene);
        let ids = ["motor", "gearbox", "pulley", "pulley-spoke", "rotor-hub", "rotor-bar", "idler", "idler-bar"];
        scene.parts.into_iter().filter(|p| ids.contains(&p.id)).collect::<Vec<_>>()
    };
    let flat = wheels("h-bot.toml");
    assert!(flat.len() == 2 * 7 + 5 * 2 && flat.iter().all(|p| p.is_flat()), "{flat:?}");
    let at = |id: &str| flat.iter().filter(|p| p.id == id).map(|p| p.pos).collect::<Vec<_>>();
    let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-12);
    let pulleys = at("pulley");
    assert!(near(pulleys[0], [-0.15, -0.05, 0.06]) && near(pulleys[1], [1.15, -0.05, 0.06]), "{pulleys:?}");
    assert!(at("idler").iter().all(|p| (p[2] - 0.06).abs() < 1e-12), "{:?}", at("idler"));
    assert!(at("idler").iter().any(|&p| near(p, [0.5, -0.33, 0.06])), "{:?}", at("idler"));
    assert!(at("motor").iter().all(|p| (p[2] + 0.09).abs() < 1e-12), "{:?}", at("motor"));
    assert!(wheels("t-gantry.toml").iter().all(|p| !p.is_flat()));
}

/// The CoreXY's cancellation by hand (machines/corexy.toml with effects.gantry_yaw on). Each belt pulls both ends of
/// the gantry: the moment is 0.3 m (T_a1 + T_a2 - T_b1 - T_b2), each belt's tension sum against the other's. The head
/// (3 kg and the 1 kg payload) accelerated along x at 2 m/s2 in the middle (x = y = 0.25 m) takes 8 N: each belt's two
/// sections differ by 4 N, and each closed belt keeps its length, so belt B (1.0 and 1.0 m) moves -2 and +2 N and
/// belt A (0.8 and 1.1 m) -4 * 1.1 / 1.9 and +4 * 0.8 / 1.9 N, a sum of -4 * 0.3 / 1.9 = -0.631579 N: the moment is
/// 0.3 * -0.631579 = -0.189474 N m, against -0.3 * 8 = -2.4 N m for the H-bot's way of routing (a twelfth). The rigid
/// belts hold the yaw: the rigid model has none.
#[test]
fn the_corexy_cancels_what_racks_the_h_bot() {
    let corexy = machine(&config("corexy.toml", &["effects.gantry_yaw = true"]));
    let moment = corexy.racking_moment(&[0.25, 0.25], &[2.0, 0.0]).unwrap();
    let hand = 0.3 * (-4.0 * 0.3 / 1.9);
    assert!(close(moment, hand, 1e-9) && close(hand, -0.189474, 1e-5), "{moment} against {hand}");
    assert!(moment.abs() < 0.1 * 0.3 * 8.0);
    let rigid = machine(&config("corexy.toml", &["effects.gantry_yaw = true", "effects.belt_stretch = false"]));
    assert!(rigid.racking_moment(&[0.25, 0.25], &[2.0, 0.0]).is_none());
}

/// The C portal's tool centre point by hand. The gripper's tip is tool_m = [0.1, 0, -0.15] from the C axis on the Z
/// slide, turned by C about the vertical: the slide stands at x = tip_x - 0.1 cos C, y = tip_y - 0.1 sin C,
/// z = tip_z + 0.15. Along the cycle's carry, the tip from (0.3, 0.2, 0.05) to (0.7, 0.3, 0.05) while C turns from 0.5
/// to 2.0708 rad, X and Y make up for C: the motors stand at 251.327 rad per metre of X and Y (belt, i 5, r 19.8944 mm),
/// 2 pi / 0.01 = 628.319 per metre of Z (screw, lead 10 mm, coupling) and 50 per rad of C (ratio 50). The 3D view's
/// tool point is the tip, on the straight line, and its tool part ends there.
#[test]
fn the_c_portal_keeps_the_tip_on_its_line_while_c_turns() {
    let entry = file("portal-c.toml");
    let portal = (entry.build)(&entry.config()).unwrap();
    for s in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let (x, y, z, c) = (0.3 + 0.4 * s, 0.2 + 0.1 * s, 0.05, 0.5 + (2.0708 - 0.5) * s);
        let mut motors = [0.0; 4];
        portal.inverse(&[x, y, z, c], &mut motors);
        let hand = [BELT * (x - 0.1 * c.cos()), BELT * (y - 0.1 * c.sin()), (z + 0.15) * TAU / 0.01, 50.0 * c];
        for k in 0..4 {
            assert!(close(motors[k], hand[k], 1e-12), "s = {s}: {motors:?} against {hand:?}");
        }
        let mut back = [0.0; 4];
        portal.forward(&motors, &mut back);
        assert!(back.iter().zip([x, y, z, c]).all(|(a, b)| close(*a, b, 1e-12)), "{back:?}");
        let point = portal.scene_point(&[x, y, z, c]).unwrap();
        assert!(close(point[0], x, 1e-12) && close(point[1], y - 0.03, 1e-12) && close(point[2], z + 0.06, 1e-12));
        // The 3D view at rest there: the tool part from the slide to the tip.
        let (mut state, mut torque) = (Vec::new(), [0.0; 4]);
        portal.equilibrium(&[x, y, z, c], &mut state, &mut torque);
        let mut scene = sim_core::Scene::default();
        portal.scene(&state, &mut scene);
        let tool = scene.parts.iter().find(|p| p.id == "tool").expect("a tool part");
        let Shape::Segment { to, .. } = tool.shape else { panic!("{:?}", tool.shape) };
        assert!(to.iter().zip(point).all(|(a, b)| close(*a, b, 1e-12)), "{to:?} against {point:?}");
        // Beyond X's stroke the slide cannot follow: the tip at x = 0 with C at 0.5 asks for x = -0.088.
        assert_eq!(portal.unreachable(&[0.0, y, z, 0.5], 1e-4), Some("error-tcp-joint-range"));
    }
}

/// The five-axis head by hand. The tool's tip is 0.2 m below where A (about x) and C (about the vertical) meet:
/// turned, it is (-0.2 sin A sin C, 0.2 sin A cos C, -0.2 cos A) from there, so for the tip held at (0.5, 0.25, -0.05)
/// the axes stand at x = 0.5 + 0.2 sin A sin C, y = 0.25 - 0.2 sin A cos C, z = -0.05 + 0.2 cos A.
///
/// The torque of that compensating motion: with A at 0.6 rad and C turning at 2 rad/s round the still tip, the axes run
/// on a circle of radius 0.2 sin A, at C = 0 accelerating along y by 0.2 sin A * 4 m/s2. The spindle (4 kg and the 1 kg
/// payload) rides on C 0.12 m from the pivot, on the circle's far side: it accelerates by only (0.2 - 0.12) sin A * 4,
/// while the bridge, the carriages and the head go round with the axes. So the Y motor needs 5 * 0.12 sin A * 4 /
/// 251.327 = 0.0053919 N m less than for the same acceleration of Y with the head standing still, and X and Z the same.
#[test]
fn the_five_axis_head_holds_its_tip_while_a_and_c_turn() {
    let entry = file("five-axis.toml");
    let head = (entry.build)(&entry.config()).unwrap();
    for (a, c) in [(0.1, 0.5), (0.6, 0.5), (0.6, 2.0), (0.9, 4.0)] {
        let mut motors = [0.0; 5];
        head.inverse(&[0.5, 0.25, -0.05, a, c], &mut motors);
        let (x, y, z) = (0.5 + 0.2 * a.sin() * c.sin(), 0.25 - 0.2 * a.sin() * c.cos(), -0.05 + 0.2 * a.cos());
        let hand = [BELT * x, BELT * y, z * TAU / 0.01, 50.0 * a, 50.0 * c];
        for k in 0..5 {
            assert!(close(motors[k], hand[k], 1e-12), "A {a}, C {c}: {motors:?} against {hand:?}");
        }
    }
    let (a, omega) = (0.6f64, 2.0);
    let (mut turning, mut sliding) = ([0.0; 5], [0.0; 5]);
    let tip = [0.5, 0.25, -0.05, a, 0.0];
    head.feedforward_torque_moving(&tip, &[0.0, 0.0, 0.0, 0.0, omega], &[0.0; 5], &mut turning);
    head.feedforward_torque_moving(&tip, &[0.0; 5], &[0.0, 0.2 * a.sin() * omega * omega, 0.0, 0.0, 0.0], &mut sliding);
    let hand = -5.0 * 0.12 * a.sin() * omega * omega / BELT;
    assert!(close(hand, -0.0053919, 1e-4), "{hand}");
    assert!(close(turning[1] - sliding[1], hand, 1e-6), "{turning:?} against {sliding:?}: {hand}");
    assert!(close(turning[0], sliding[0], 1e-6) && close(turning[2], sliding[2], 1e-6), "{turning:?} {sliding:?}");
    // Tilting A lifts the spindle: held at A = 0.6 rad, A's motor carries 5 kg * g * 0.12 m * sin A / 50 (rigid,
    // without the ripple and the teeth).
    let mut cfg = entry.config();
    for change in ["effects.belt_stretch = false", "effects.torque_ripple = false", "effects.tooth_meshing = false"] {
        cfg.set_text(change).unwrap();
    }
    let rigid = (entry.build)(&cfg).unwrap();
    let (mut state, mut held) = (Vec::new(), [0.0; 5]);
    rigid.equilibrium(&tip, &mut state, &mut held);
    let weight = 5.0 * 9.80665 * 0.12 * a.sin() / 50.0;
    assert!(close(held[3], weight, 1e-6), "{held:?} against {weight}");
}

/// The files of gantries and rotary tools pass the standard suite of every machine (round trip, static hold,
/// determinism, energy conservation without losses, the loss budget with them), elastic and rigid: the new ones as
/// shipped, and the H-bot, CoreXY and rack gantry with their yaw on. X and Y lie flat: backlash off (machine_files.rs
/// says why); the yaw's and the motors' own gearboxes' damping off with the rest, and the screws' and racks' own.
#[test]
fn the_gantry_and_rotary_files_pass_the_standard_suite() {
    use std::sync::Mutex;
    static LOSSLESS: Mutex<Vec<Config>> = Mutex::new(Vec::new());
    fn lossless() -> Vec<Config> {
        LOSSLESS.lock().unwrap().clone()
    }
    for (name, own) in [
        ("dual-gantry.toml", &["mx1", "mx2"][..]),
        ("portal-c.toml", &["mz", "mc"][..]),
        ("five-axis.toml", &["mz", "mc", "ma"][..]),
        ("five-axis-table.toml", &["mz", "mc", "ma"][..]),
        ("h-bot.toml", &[][..]),
        ("corexy.toml", &[][..]),
        ("rack-gantry.toml", &["mx"][..]),
    ] {
        let shipped = file(name);
        let mut configs = Vec::new();
        for elastic in [true, false] {
            // The gearboxes' drag and lost motion and the shafts' stiction lose energy as well.
            let mut cfg = sim_core::testkit::by_hand(shipped.config());
            for effect in [
                "belt_damping",
                "guide_friction",
                "load_dependent_friction",
                "motor_friction",
                "gearbox_efficiency",
                "torque_ripple",
                "tooth_meshing",
                "temperature",
                "holding_brake",
                "gearbox_backlash",
            ] {
                cfg.set_text(&format!("effects.{effect} = false")).unwrap();
            }
            for damping in ["gearbox.damping_nm_s_rad = 0.0", "hard_stop.damping_n_s_m = 0.0"] {
                cfg.set_text(damping).unwrap();
            }
            for motor in own {
                cfg.set_text(&format!("gearbox.{motor}.damping_nm_s_rad = 0.0")).unwrap();
            }
            // The screws' and racks' own dampers across their springs (`Converter::apply_back`).
            for damping in ["screw_z.axial_damping_ratio", "rack_x.damping_ratio"] {
                if cfg.get(damping).is_ok() {
                    cfg.set_text(&format!("{damping} = 0.0")).unwrap();
                }
            }
            if cfg.get("gantry").is_ok() {
                cfg.set_text("effects.gantry_yaw = true").unwrap();
                cfg.set_text("gantry.damping_nm_s_rad = 0.0").unwrap();
            }
            cfg.set_text(&format!("effects.belt_stretch = {elastic}")).unwrap();
            configs.push(cfg);
        }
        *LOSSLESS.lock().unwrap() = configs;
        let entry = MachineEntry { suite_configs: lossless, ..*shipped };
        sim_core::testkit::run_standard_suite(&entry);
    }
}

/// Broken gantries and tools are refused by key: a second rack on X that no gantry names, a tool centre point whose axes
/// are not x, y and z in that order, and a gantry drive that drives another axis. A body's offset off the rotary axes is
/// taken since 21 November (a constant offset of its centre of mass): the bridge 0.1 m higher moves the frame momentum's
/// first moment by 14 kg * 0.1 m and leaves the dynamics as they were.
#[test]
fn a_broken_gantry_or_tool_is_refused() {
    let known: Vec<Config> = MACHINES.iter().map(|m| m.config()).collect();
    let read = |name: &str| std::fs::read_to_string(root().join("machines").join(name)).unwrap().replace("\r\n", "\n");
    let refused = |text: &str, from: &str, to: &str| {
        let broken = text.replacen(from, to, 1);
        assert_ne!(broken, text, "the change applies");
        match sim_netlist::from_text(&broken, true, "broken", &known, sim_machines::build_arm)
            .expect_err("a broken file loaded")
            .0
        {
            ConfigError::Invalid(detail) => detail,
            other => panic!("{other:?}"),
        }
    };
    let gantry = read("dual-gantry.toml");
    assert!(
        refused(&gantry, "drives = { mx1 = \"gantry.drive_lever_1_m\", mx2 = \"gantry.drive_lever_2_m\" }\n", "")
            .starts_with("machine.rack[rack_x2].axis")
    );
    let raised = gantry.replacen("axes = [\"x\"]\npos = [750, 0]", "axes = [\"x\"]\noffset_m = [0.0, 0.0, 0.1]", 1);
    assert_ne!(raised, gantry, "the change applies");
    let build = |text: &str| {
        let entry = sim_netlist::from_text(text, true, "offset", &known, sim_machines::build_arm)
            .unwrap_or_else(|e| panic!("{e:?}"));
        (entry.build)(&entry.config()).unwrap()
    };
    let (plain, high) = (build(&gantry), build(&raised));
    let (mut state, mut held) = (Vec::new(), [0.0; 3]);
    plain.equilibrium(&[1.5, 0.3], &mut state, &mut held);
    plain.set_tool_velocity(&mut state, &[0.4, -0.2]);
    let (a, b) = (plain.frame_momentum(&state).unwrap(), high.frame_momentum(&state).unwrap());
    assert!(close(b.first_moment[2] - a.first_moment[2], 14.0 * 0.1, 1e-12), "{a:?}\n{b:?}");
    let (mut da, mut db) = (vec![0.0; state.len()], vec![0.0; state.len()]);
    plain.derivatives(&state, &held, &mut da);
    high.derivatives(&state, &held, &mut db);
    assert_eq!(da, db);
    let other = refused(&gantry, "\"gantry.drive_lever_2_m\" }", "\"gantry.drive_lever_2_m\", my = 0.0 }");
    assert!(other.starts_with("machine.gantry[bridge_yaw].drives.my"), "{other}");
    let portal = read("portal-c.toml");
    let axes = refused(&portal, "axes = [\"x\", \"y\", \"z\"]\nrotaries", "axes = [\"y\", \"x\", \"z\"]\nrotaries");
    assert!(axes.starts_with("machine.tcp[gripper_tip].axes"), "{axes}");
}

/// The dual-drive gantry cruising along X at 0.1 m/s with the carriage in the middle, the speed feedforward off (so that
/// each drive's following error at a steady speed is v / Kv): the means over 1 s of the cruise of the sync error signal
/// (width times yaw), the master's (mx1) following error in metres of its end, and the yaw.
fn gantry_cruise(changes: &[&str]) -> (f64, f64, f64) {
    use sim_components::{Command, sim::Sim};
    let mut edits = vec![
        "start.pose = [0.2, 0.4]",
        "axis.x.max_velocity_m_s = 0.1",
        "effects.velocity_feedforward = false",
        "effects.gantry_yaw = true",
    ];
    // A change that is a table of its own ("[drive.mx2] ...") is added to the text.
    edits.extend(changes.iter().filter(|c| !c.starts_with('[')));
    let entry = file("dual-gantry.toml");
    let mut cfg = config("dual-gantry.toml", &edits);
    for table in changes.iter().filter(|c| c.starts_with('[')) {
        cfg = Config::parse(&format!("{}\n{table}\n", cfg.to_text().unwrap())).unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::MoveTo(vec![0.9, 0.4])).unwrap();
    let (sync, yaw) =
        (sim.signal_index("gantry.bridge_yaw.sync_error").unwrap(), sim.signal_index("gantry.bridge_yaw.yaw").unwrap());
    let ratio = 10.0 / pinion_radius();
    // Up to speed in 0.1 s; 1.5 s in the loops have settled into the cruise, which lasts to 7 s.
    sim.run(1.5, |_| {});
    let (mut sum, mut sample, mut n) = ([0.0; 3], Vec::new(), 0.0);
    sim.run(1.0, |s| {
        s.sample(&mut sample);
        sum[0] += sample[sync];
        sum[1] += s.control.drives[0].following_error / ratio;
        sum[2] += sample[yaw];
        n += 1.0;
    });
    assert!((sim.control.set_vel[0] - 0.1).abs() < 1e-9, "still cruising");
    (sum[0] / n, sum[1] / n, sum[2] / n)
}

/// Master/slave by hand: at a steady speed v the master lags its setpoint by v / Kv = 0.1 / 50 = 2 mm (in metres of its
/// end; the speed loop's integrator takes up the load, so the lag is the position loop's alone). The slave's loop is the
/// same and follows the master's actual position, which runs at v too, so it lags that by another 2 mm: the ends run
/// 2 mm apart, the master's following error. In the plain scheme both lag their setpoints alike and the ends run
/// together (to within what the unequal loads and the noise leave, 1 % of it).
#[test]
fn the_master_slave_sync_error_is_the_master_s_following_error() {
    let (sync, master, _) = gantry_cruise(&["gantry.sync = \"master_slave\""]);
    assert!(close(master, 0.1 / 50.0, 0.01), "{master} m against 2 mm");
    assert!(close(sync.abs(), master, 0.02), "sync error {sync} m against the master's following error {master} m");
    let (plain, ..) = gantry_cruise(&[]);
    assert!(plain.abs() < 0.01 * master, "plain: {plain} m");
}

/// Cross-coupling by hand: the slave's loop at half the master's gain (Kv1 = 50, Kv2 = 25 1/s). Plain, at the steady
/// speed v the ends run apart by e0 = v (1 / Kv2 - 1 / Kv1) = 0.1 * 0.02 = 2 mm, a yaw of 2 mm / 1.2 m = 1.667 mrad.
/// Cross-coupled, the slave's speed command loses k e and the master's gains k e: Kv1 e1 + k e = v, Kv2 e2 - k e = v
/// with e = e1 - e2 give e = e0 / (1 + k (1 / Kv1 + 1 / Kv2)). The gain k = Kv1 Kv2 / (Kv1 + Kv2) = 16.667 1/s
/// halves it: 1 mm, 0.833 mrad.
#[test]
fn the_cross_coupled_gain_halves_the_yaw_of_unequal_loops() {
    let slow = "[drive.mx2]\nkv_1_s = 25.0";
    let (_, _, plain) = gantry_cruise(&[slow]);
    assert!(close(plain.abs(), 0.002 / 1.2, 0.02), "plain yaw {plain} rad against 1.667 mrad");
    let gain = 50.0 * 25.0 / 75.0;
    let coupled = format!("gantry.sync_gain_1_s = {gain}");
    let (_, _, cross) = gantry_cruise(&[slow, "gantry.sync = \"cross_coupled\"", &coupled]);
    assert!(close(cross / plain, 0.5, 0.02), "cross-coupled yaw {cross} rad against half of {plain} rad");
}

/// A vector turned about x by `a`, and about z by `c`, by hand.
fn rx(a: f64, [x, y, z]: [f64; 3]) -> [f64; 3] {
    [x, y * a.cos() - z * a.sin(), y * a.sin() + z * a.cos()]
}

fn rz(c: f64, [x, y, z]: [f64; 3]) -> [f64; 3] {
    [x * c.cos() - y * c.sin(), x * c.sin() + y * c.cos(), z]
}

/// The tilting rotary table by hand (machines/five-axis-table.toml). The tool hangs straight 0.2 m below the Z slide;
/// the trunnion A (about x) and the table C on it (about its own axis, the vertical at A = 0) meet at
/// p = (0.5, 0.25, -0.2). A point w of the workpiece lies at p + Rx(A) Rz(C) (w - p) in the room, so for the tip to be
/// there the axes stand at q = p + Rx(A) Rz(C) (w - p) + (0, 0, 0.2). With A held at 0.3 rad the table turns C from 0.5
/// to 2.5 rad while the tip runs straight on the workpiece from (0.6, 0.3, -0.1) to (0.45, 0.2, -0.12): at s = 0.5, w =
/// (0.525, 0.25, -0.11), C = 1.5, w - p = (0.025, 0, 0.09), turned by C (0.025 cos 1.5, 0.025 sin 1.5, 0.09) =
/// (0.0017684, 0.0249374, 0.09) and by A (0.0017684, 0.0249374 cos 0.3 - 0.09 sin 0.3, 0.0249374 sin 0.3 + 0.09 cos 0.3)
/// = (0.0017684, -0.0027732, 0.0933498): q = (0.5017684, 0.2472268, 0.0933498). The motors stand at 251.327 rad per metre of X
/// and Y, 628.319 per metre of Z and 50 per rad of A and C. Back from the motors the tip is on the line again.
#[test]
fn a_table_table_tcp_keeps_the_tool_on_a_line_while_the_table_turns() {
    let entry = file("five-axis-table.toml");
    let table = (entry.build)(&entry.config()).unwrap();
    let p = [0.5, 0.25, -0.2];
    let (a, from, to) = (0.3, [0.6, 0.3, -0.1], [0.45, 0.2, -0.12]);
    for s in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let w: [f64; 3] = std::array::from_fn(|k| from[k] + s * (to[k] - from[k]));
        let c = 0.5 + 2.0 * s;
        let turned = rx(a, rz(c, std::array::from_fn(|k| w[k] - p[k])));
        let q: [f64; 3] = std::array::from_fn(|k| p[k] + turned[k] + if k == 2 { 0.2 } else { 0.0 });
        if s == 0.5 {
            assert!(
                close(q[0], 0.5017684, 1e-6) && close(q[1], 0.2472268, 1e-6) && close(q[2], 0.0933498, 1e-6),
                "{q:?}"
            );
        }
        let mut motors = [0.0; 5];
        table.inverse(&[w[0], w[1], w[2], a, c], &mut motors);
        let hand = [BELT * q[0], BELT * q[1], q[2] * TAU / 0.01, 50.0 * a, 50.0 * c];
        for k in 0..5 {
            assert!(close(motors[k], hand[k], 1e-12), "s = {s}: {motors:?} against {hand:?}");
        }
        let mut back = [0.0; 5];
        table.forward(&motors, &mut back);
        assert!(back.iter().zip([w[0], w[1], w[2], a, c]).all(|(x, y)| close(*x, y, 1e-12)), "{back:?}");
    }
    // Beyond Z's stroke the slide cannot follow: the tip 0.25 m below the pivot, at A = C = 0, asks for z = -0.45 + 0.2.
    assert_eq!(table.unreachable(&[0.5, 0.25, -0.45, 0.0, 0.0], 1e-4), Some("error-tcp-joint-range"));
}

/// Head/table by hand: the five-axis file with A in the head (tilting the tool about x where it meets the Z slide) and C
/// in the table (about the vertical through p = (0.5, 0.25, -0.2)). The tip is at q + Rx(A) (0, 0, -0.2) in the room and
/// a workpiece point w at p + Rz(C) (w - p): q = p + Rz(C) (w - p) - Rx(A) (0, 0, -0.2), so
/// q = p + Rz(C) (w - p) + (0, -0.2 sin A, 0.2 cos A). At w = (0.6, 0.3, -0.1), A = 0.4, C = 1: Rz(1) (0.1, 0.05, 0.1)
/// = (0.1 cos 1 - 0.05 sin 1, 0.1 sin 1 + 0.05 cos 1, 0.1) = (0.0119566, 0.1111622, 0.1), and
/// (0, -0.0778837, 0.1842122): q = (0.5119566, 0.2832785, 0.0842122).
#[test]
fn a_head_table_tcp_turns_the_tool_in_the_head_and_the_workpiece_on_the_table() {
    let text = std::fs::read_to_string(root().join("machines/five-axis-table.toml")).unwrap().replace("\r\n", "\n");
    // The head's tilt narrows the table's box (the tip's offset 0.2 sin A, A in [0, 1], takes 0.168 m of Y's reach): the
    // box in X is then 0.5 +- 0.082 m, so the start pose and the cycle's targets move in from x = 0.6 (Z under the C table
    // alone keeps its own reach, which the tilted tool shifts up to -0.2 cos 1 = -0.108 m).
    let changed = text
        .replacen("table = [\"a\", \"c\"]\n", "rotaries = [\"a\"]\ntable = [\"c\"]\n", 1)
        .replace("[0.6, 0.3, -0.1,", "[0.55, 0.3, -0.1,")
        .replace("[0.45, 0.2, -0.12,", "[0.45, 0.2, -0.1,");
    assert_eq!(changed.matches("0.3, -0.1,").count() + changed.matches("0.2, -0.1,").count(), 5);
    let known: Vec<Config> = MACHINES.iter().map(|m| m.config()).collect();
    let entry = sim_netlist::from_text(&changed, true, "head-table", &known, sim_machines::build_arm)
        .unwrap_or_else(|e| panic!("{:?}", e.0));
    let machine = (entry.build)(&entry.config()).unwrap();
    let z = &machine.axes()[2];
    assert!((z.min + 0.2 * 1f64.cos()).abs() < 1e-12, "Z under the C table from {}", z.min);
    let (w, a, c) = ([0.6, 0.3, -0.1], 0.4, 1.0);
    let q = [0.5119566, 0.2832785, 0.0842122];
    let mut motors = [0.0; 5];
    machine.inverse(&[w[0], w[1], w[2], a, c], &mut motors);
    let hand = [BELT * q[0], BELT * q[1], q[2] * TAU / 0.01, 50.0 * a, 50.0 * c];
    for k in 0..5 {
        assert!(close(motors[k], hand[k], 1e-6), "{motors:?} against {hand:?}");
    }
    let mut back = [0.0; 5];
    machine.forward(&motors, &mut back);
    assert!(back.iter().zip([w[0], w[1], w[2], a, c]).all(|(x, y)| close(*x, y, 1e-12)), "{back:?}");
}
