//! Control and profiles on every registered machine, through the same controller:
//! following error, feedforward, the pick-and-place cycle, limits, determinism, convergence.

mod hand;

use sim_components::{Command, Sim};
use sim_core::{Config, MachineEntry};
use sim_machines::MACHINES;

/// The switch between a machine's elastic model and its rigid reference model: belt stretch on a belt machine, the
/// gearboxes' elasticity on one of arms, the web's stretch on a machine that winds a web, the rope's on the crane (whose
/// drives' elasticity is a switch of its own, off as shipped).
fn model_switch(cfg: &Config) -> &'static str {
    [
        "effects.belt_stretch",
        "effects.rope_stretch",
        "effects.joint_elasticity",
        "effects.cable_stretch",
        "effects.web_stretch",
    ]
    .into_iter()
    .find(|key| cfg.bool(key).is_ok())
    .expect("a machine with an elastic and a rigid model")
}

/// `check` on every machine, each on a thread of its own named after the machine (a failure says "thread 'scara'
/// panicked"): the tests that went through the machines one after the other took up to a minute alone.
fn on_every_machine(check: impl Fn(&'static MachineEntry) + Sync) {
    let check = &check;
    std::thread::scope(|scope| {
        for entry in MACHINES.iter().copied() {
            std::thread::Builder::new().name(entry.id.into()).spawn_scoped(scope, move || check(entry)).unwrap();
        }
    });
}

/// The config with no motor named per motor (`parts.<k>.motor` and `.drive`): each motor takes the tables' values.
fn unnamed(cfg: &Config) -> Config {
    let named: Vec<String> =
        cfg.get("parts").ok().and_then(|t| t.as_table()).map_or(Vec::new(), |t| {
            t.iter().filter(|(_, v)| v.get("motor").is_some()).map(|(id, _)| id.clone()).collect()
        });
    let mut cfg = cfg.clone();
    for id in named {
        for part in ["motor", "drive"] {
            if cfg.get(&format!("parts.{id}.{part}")).is_ok() {
                cfg.set_text(&format!("parts.{id}.{part} = \"\"")).unwrap();
            }
        }
    }
    cfg
}

fn config(entry: &MachineEntry, edit: &[&str]) -> Config {
    let mut cfg = hand::config(entry);
    for e in edit {
        cfg.set_text(e).unwrap();
    }
    cfg
}

/// `cfg` with a cycle of more than ten moves cut to its first four, as in the tests of effects: three passes of a stacker
/// crane's double cycle take 105 s.
fn with_few_moves(mut cfg: Config) -> Config {
    let segments = cfg.array("cycle.segment").unwrap().clone();
    if segments.len() > 10 {
        cfg.set("cycle.segment", toml::Value::Array(segments[..4].to_vec())).unwrap();
    }
    cfg
}

/// The machine's default config with one more cycle segment: a pass through the middle of the
/// workspace without stopping. It gives every machine's cycle a corner that blending can round. Where a segment already
/// ends in the middle (the cable robots'), or a machine of one axis would turn back there (the knife roll's, whose range
/// goes to 400 degrees), the pass is halfway from the last segment's target to the first's instead: a stop that blending
/// can leave out.
fn with_via_point(entry: &MachineEntry) -> Config {
    let mut cfg = with_few_moves(entry.config());
    let mut segments = cfg.array("cycle.segment").unwrap().clone();
    let machine = (entry.build)(&cfg).unwrap();
    let target = |k: usize| -> Vec<f64> {
        segments[k]["target"].as_array().unwrap().iter().map(|v| v.as_float().unwrap()).collect()
    };
    let (first, last) = (target(0), target(segments.len() - 1));
    let mut middle: Vec<f64> = machine.axes().iter().map(|a| 0.5 * (a.min + a.max)).collect();
    let at = |target: &[f64]| {
        middle.iter().zip(target).zip(machine.axes()).all(|((m, t), a)| (m - t).abs() < 1e-9 * (a.max - a.min))
    };
    // On one axis the middle has to lie between the last target and the first, or the pass turns back there. So on
    // every axis where the cycle has no corner of its own to round (every segment dwells), or blending would have
    // none: a crane's short cycle in a corner of its runway, below the sheave, far from the middle of its workspace.
    let own_corner = segments.iter().any(|s| s.get("dwell_s").and_then(|d| d.as_float()) == Some(0.0));
    let turns = (0..middle.len()).any(|i| (middle[i] - last[i]) * (first[i] - middle[i]) < 0.0);
    let between =
        (machine.axes().len() > 1 || (middle[0] - last[0]) * (first[0] - middle[0]) > 0.0) && (own_corner || !turns);
    if (0..segments.len()).any(|k| at(&target(k))) || !between {
        middle = first.iter().zip(&last).map(|(f, l)| 0.5 * (f + l)).collect();
    }
    let mut pass = segments.last().unwrap().as_table().unwrap().clone();
    pass.retain(|key, _| key == "payload");
    pass.insert("target".into(), toml::Value::Array(middle.into_iter().map(toml::Value::Float).collect()));
    pass.insert("dwell_s".into(), toml::Value::Float(0.0));
    segments.push(toml::Value::Table(pass));
    cfg.set("cycle.segment", toml::Value::Array(segments)).unwrap();
    cfg
}

/// A long move of the first axis, the others staying where they start: to 90 % of its range, or where the arm reaches no
/// further there (the first of two SCARA arms) to the farthest tenth it does.
fn long_move(sim: &Sim) -> Vec<f64> {
    let axis = &sim.machine.axes()[0];
    let mut target = sim.control.set_pos.clone();
    for tenths in (1..=9).rev() {
        target[0] = axis.min + 0.1 * f64::from(tenths) * (axis.max - axis.min);
        if sim.machine.unreachable(&target, 0.0).is_none() {
            break;
        }
    }
    target
}

/// Moves the first axis to near the low end of its range (5 % of it in), the others staying, and waits there: so that
/// the long move that follows has a long cruise also where the start pose is in the middle of the range (the delta's).
/// The gantries start near that end already: they move 50 mm, from 0.1 m to 0.05 m.
fn to_low_end(sim: &mut Sim) {
    let axis = sim.machine.axes()[0].clone();
    let mut low = sim.control.set_pos.clone();
    low[0] = low[0].min(axis.min + 0.05 * (axis.max - axis.min));
    sim.command(Command::MoveTo(low)).unwrap();
    while sim.control.busy() {
        sim.step();
    }
}

/// The config with the first axis's speed limit lowered, where its stroke is too short, to one at which the long move
/// from the low end (85 % of the range) cruises for `cruise` seconds. At 3 m/s, 50 m/s2 and 2500 m/s3 a cruise of 0.25 s
/// takes a move of 0.99 m, 85 % of 1.16 m: the D3's range of 1.2 m has it, the D2's 0.8 m (0.147 s of cruise) and the
/// linear delta's 0.95 m (0.19 s) have not, and a test on a cruise needs it at a lower speed there. The S-curve's cruise
/// d / v - a / j - v / a solved for v, with ramps that reach the acceleration limit; where they do not, they are shorter
/// and the cruise longer.
fn cruising(entry: &MachineEntry, mut cfg: Config, cruise: f64) -> Config {
    let axis = (entry.build)(&cfg).unwrap().axes()[0].clone();
    let (d, a, lead) = (0.85 * (axis.max - axis.min), axis.max_acc, cruise + axis.max_acc / axis.max_jerk);
    let v = 0.5 * a * ((lead * lead + 4.0 * d / a).sqrt() - lead);
    if v < axis.max_vel {
        cfg.set_text(&format!("axis.{}.max_velocity_{}_s = {v:?}", axis.id, axis.unit)).unwrap();
    }
    cfg
}

/// Mean following error of the first axis while it cruises at its speed limit, and what each motor's position loop makes
/// of it at the tool: forward(motor setpoints) - forward(motor setpoints through a first-order lag of 1 / Kv, as a
/// position loop on an ideal velocity loop follows them), which is v / Kv where the kinematics are linear (the gantries)
/// and a little more or less where they are not: the delta's lag of 60 mm at 3 m/s spans a curved part of its
/// kinematics, and its motors accelerate while the tool cruises. That lag's first term alone, forward(motor setpoints -
/// motor speeds / Kv), was 2.2 % short of the D2's following error at Kv = 50, whose motors accelerate more in its cruise
/// across 0.68 m; the whole lag is within 0.13 % of it.
fn cruise_following_error(entry: &MachineEntry, edit: &[&str]) -> (f64, f64) {
    // 0.15 s to settle and 1600 base steps to measure on.
    let mut cfg = cruising(entry, config(entry, edit), 0.25);
    // A free cruise: the screw press reaches its forming within it (11 kN, the lag 1.5 % off v / Kv for as long as the
    // torque rises; 0.09 % without, 24 December 2026).
    if cfg.get("effects.process_force").is_ok() {
        cfg.set_text("effects.process_force = false").unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let v_max = sim.machine.axes()[0].max_vel;
    let kv = cfg.f64("drive.kv_1_s").unwrap();
    to_low_end(&mut sim);
    sim.command(Command::MoveTo(long_move(&sim))).unwrap();
    let (mut sum, mut n, mut cruise_since, mut lag) = (0.0, 0u32, None, 0.0);
    let (mut set, mut behind) = (vec![0.0; sim.machine.axes().len()], vec![0.0; sim.machine.axes().len()]);
    let mut lagging: Vec<f64> = sim.control.drives.iter().map(|d| d.pos_set - d.following_error).collect();
    while sim.control.busy() || sim.step == 0 {
        sim.step();
        // Each drive at its own Kv (`[drive.<id>]`: the arms' base turns have theirs).
        for (k, (m, d)) in lagging.iter_mut().zip(&sim.control.drives).enumerate() {
            *m += sim.dt * sim.control.drive_params_of(k).kv * (d.pos_set - *m);
        }
        if sim.control.set_vel[0] < v_max * (1.0 - 1e-9) {
            cruise_since = None;
            continue;
        }
        // Let the loops settle into the cruise before measuring.
        let since = *cruise_since.get_or_insert(sim.time());
        if sim.time() - since > 0.15 {
            sum += sim.control.tool_error[0];
            n += 1;
            let motors: Vec<f64> = sim.control.drives.iter().map(|d| d.pos_set).collect();
            sim.machine.forward(&motors, &mut set);
            sim.machine.forward(&lagging, &mut behind);
            lag += set[0] - behind[0];
        }
    }
    assert!(n > 1000, "{}: the move has no long cruise to measure on", entry.id);
    println!("{}: lag at the tool {} m, v / Kv {} m", entry.id, lag / n as f64, v_max / kv);
    (sum / n as f64, lag / n as f64)
}

/// Following error at constant speed, no feedforward: equals v / Kv.
#[test]
fn following_error_at_constant_speed_is_v_over_kv() {
    for entry in MACHINES {
        let off = ["effects.velocity_feedforward = false", "effects.torque_feedforward = false"];
        // Within 1 %, and what the gears sag beyond the default slack of 0.1 mm (the delta's with 9 arcmin backlash: up
        // to 2.2 mm more; 0.52 mm seen at Kv = 100), which the tool's error carries along.
        let sag = ((entry.build)(&entry.config()).unwrap().setpoint_slack() - 1e-4).max(0.0);
        let (measured, expected) = cruise_following_error(entry, &off);
        assert!((measured - expected).abs() < 0.01 * expected + sag, "{}: {measured} m, v/Kv = {expected} m", entry.id);
        // It scales with 1 / Kv.
        let (doubled, expected) = cruise_following_error(entry, &[off[0], off[1], "drive.kv_1_s = 100.0"]);
        assert!((doubled - expected).abs() < 0.01 * expected + sag, "{}: {doubled} m, v/Kv = {expected} m", entry.id);
    }
}

#[test]
fn velocity_feedforward_removes_the_following_error() {
    for entry in MACHINES {
        let (measured, v_over_kv) = cruise_following_error(entry, &[]);
        assert!(measured.abs() < 0.02 * v_over_kv, "{}: {measured} m left of {v_over_kv} m", entry.id);
        // The weighting factor takes away its share.
        let (half, _) = cruise_following_error(entry, &["drive.velocity_feedforward_factor = 0.5"]);
        assert!((half - 0.5 * v_over_kv).abs() < 0.02 * v_over_kv, "{}: {half} m", entry.id);
    }
}

#[test]
fn torque_feedforward_cuts_the_following_error_while_accelerating() {
    for entry in MACHINES {
        let trace = |edit: &[&str]| {
            let mut sim = Sim::new(entry, &config(entry, edit)).unwrap();
            sim.command(Command::MoveTo(long_move(&sim))).unwrap_or_else(|e| panic!("{}: {}", entry.id, e.key));
            let mut trace = Vec::new();
            sim.run(0.15, |s| trace.push(s.control.tool_error[0].abs()));
            trace
        };
        // The process force (the knife's cut, the press's force) is not in the feedforward model either, and comes on the
        // move: off, as it is a load the loop takes, not an inertia (on the knife 7.8 mrad with, 9.4 without; off 0.31
        // and 1.68 mrad).
        let process: &[&str] =
            if entry.config().bool("effects.process_force").is_ok() { &["effects.process_force = false"] } else { &[] };
        let (with, without) = (trace(process), trace(&[process, &["effects.torque_feedforward = false"]].concat()));
        // Friction and ripple are not in the feedforward model, so part of the error stays.
        let top = |trace: &[f64]| trace.iter().fold(0f64, |m, v| m.max(*v));
        let (peak_with, peak_without) = (top(&with), top(&without));
        if !LEAD_AT_CONSTANT_ACCELERATION.contains(&entry.id) {
            assert!(peak_with < 0.75 * peak_without, "{}: {peak_with} m with, {peak_without} m without", entry.id);
        }
        // And where the lag peaks without it, on every machine.
        let at = (0..without.len()).max_by(|&a, &b| without[a].total_cmp(&without[b])).unwrap();
        assert!(with[at] < 0.75 * without[at], "{}: {} m with, {} m without", entry.id, with[at], without[at]);
    }
}

/// Machines whose peak following error in the test's 0.15 s is a lead the speed measurement gives at constant
/// acceleration, the same with the torque feedforward and without (measured 16 November 2026). The indexing tables'
/// driver accelerates at 60 rad/s2 through the whole window, in its dwell (2.4e-4 kg m2 at the motor, which the
/// feedforward has right: the lag at 0.03 s falls from 0.135 to 0.055 mrad), and its speed, from the encoder's
/// difference per velocity cycle through the 0.1 ms filter, lags the motor's: the loop runs the motor ahead until
/// Kv times the error balances it, 0.135 mrad with and 0.133 mrad without by 0.15 s (gone with the filters and the
/// encoder's quantisation off: under 0.011 mrad throughout). No torque feedforward removes that, so the peaks come out 0.91 and 0.88.
const LEAD_AT_CONSTANT_ACCELERATION: &[&str] = &["geneva-drive", "cam-indexer"];

/// Machines whose load hangs free and swings after an unshaped move, pulling the axis that carries it: the overhead
/// crane's load on its rope. Their drives are judged with the input shaper on (`effects.input_shaping`), the machine's
/// own means against the swing, as the process machines' without their process force: the swing is a load outside the
/// feedforward, and its pull on the axis is the drive's give, not its settling or its tracking. The crane's bridge after
/// its long move unshaped, its load swinging by 0.23 m on 2 m of rope at 0.35 Hz: 300 N of pull over the bridge drive's
/// stiffness of 1.0 MN/m at that frequency, ratio^2 Kp |1 + 1 / (j w Tn)| |Kv + j w| = 375^2 x 0.15 x 4.63 x 10.24, is
/// 0.30 mm either way (0.65 mm measured, span); with the stiff drives it had (Kp 2.0, Tn 0.03 s, Kv 30) 5 um. In the
/// cycle the 0.32 m swing at a dwell put 0.55 mm on the bridge's following error. Nothing but the drive damps the swing,
/// and its speed loop's integral part pumps it a little: 5.5 % more in 40 s at rest (0.06 % with the stiff drives).
const SWINGING_LOAD: &[&str] = &["overhead-crane"];

/// The config the drive tests judge a machine in: its own, with the input shaper on where its load swings free.
fn unswung(entry: &MachineEntry) -> Config {
    let mut cfg = entry.config();
    if SWINGING_LOAD.contains(&entry.id) {
        cfg.set_text("effects.input_shaping = true").unwrap();
    }
    cfg
}

#[test]
fn a_move_arrives_and_comes_to_rest() {
    for entry in MACHINES {
        let mut sim = Sim::new(entry, &unswung(entry)).unwrap();
        let target = long_move(&sim);
        sim.command(Command::MoveTo(target.clone())).unwrap_or_else(|e| panic!("{}: {}", entry.id, e.key));
        // Shaped, the setpoint arrives one period of the shaper after the plan (the crane's 2.8 s).
        let shaped = |s: &Sim| s.control.set_pos.iter().zip(s.control.planned_pos()).any(|(a, b)| (a - b).abs() > 1e-9);
        while sim.control.busy() || sim.step == 0 || shaped(&sim) {
            sim.step();
        }
        // Nine time constants 1 / Kv of the position loop, 0.3 s at least: the crane's soft loop (Kv 10 1/s) crept 21 um
        // in the window after 0.3 s, three of them, once across its mean and gone 1 s later.
        let kv = unswung(entry).f64("drive.kv_1_s").unwrap();
        sim.run((9.0 / kv).max(0.3), |_| {});
        let axis = sim.machine.axes()[0].clone();
        let position = sim.signal_index(&format!("axis.{}.position", axis.id)).unwrap();
        // The axis's position over `seconds`, one sample a base step.
        let record = |sim: &mut Sim, seconds: f64| {
            let (mut trace, mut sample) = (Vec::new(), Vec::new());
            sim.run(seconds, |s| {
                s.sample(&mut sample);
                trace.push(sample[position]);
            });
            trace
        };
        let span =
            |trace: &[f64]| trace.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
        let window = record(&mut sim, 0.2);
        let (low, high) = span(&window);
        // The drive controls the motor; belt stretch, gear twist, backlash and friction leave a standstill error, up to
        // the machine's setpoint slack (the delta's 9 arcmin: 0.21 mm here).
        assert!(
            (0.5 * (low + high) - target[0]).abs() < sim.machine.setpoint_slack().max(1e-4),
            "{}: rests at {low}..{high}, target {}",
            entry.id,
            target[0]
        );
        // Coming to rest: under 20 um of motion in the window. What this is to catch is a machine that does not come to
        // rest: hunting in backlash or friction, a limit cycle, a loop on the edge (the parallel SCARA's 21.7 um). A
        // lightly damped structural mode that rings down after a long move is real for a machine of a long reach (the
        // palletiser's turret against its gear at 1.79 m: 5.3 Hz, 94 um of x in the window), and is told apart by two
        // things: it stays inside the machine's own settling tolerance (the one its `settling` verdict judges with), and
        // it decays. A mode of frequency f and damping zeta loses exp(-2 pi f zeta dt) of its amplitude in dt; the later
        // window, dt = 1 s on, must have lost more than a mode of 0.5 % damping at the machine's reported frequency
        // (`resonance_hz`) or, where it reports none, the one measured from the motion's zero crossings over both
        // windows. And it rings: at least two periods (four crossings of its mean) over the 1.2 s; a creep through a
        // gear's play crosses once (the parallel SCARA's at a friction smoothing of 0.01 rad/s: 21.7 um in the window,
        // gone 1 s later, one crossing). The palletiser: 94.5 um, 28.1 um 1 s later (x 0.30), 12 crossings, 5.0 Hz
        // from them (5.3 Hz from 2 s of its ring-down), exp(-2 pi 5 0.005 1) = 0.855, within its 4 mm. A machine that
        // hunts keeps its amplitude and fails.
        let moved = high - low;
        if moved >= 2e-5 {
            let key =
                if axis.unit == "rad" { "ratings.settling_tolerance_rad" } else { "ratings.settling_tolerance_m" };
            let tolerance = entry.config().f64(key).unwrap_or(0.0);
            let gap = record(&mut sim, 0.8);
            let later = record(&mut sim, 0.2);
            let (later_low, later_high) = span(&later);
            let all: Vec<f64> = window.iter().chain(&gap).chain(&later).copied().collect();
            let mean = all.iter().sum::<f64>() / all.len() as f64;
            let crossings = all.windows(2).filter(|w| (w[0] - mean) * (w[1] - mean) < 0.0).count();
            let measured = crossings as f64 / (2.0 * all.len() as f64 * sim.dt);
            let frequency = sim.machine.resonance_hz(&target).unwrap_or(measured);
            let factor = (-std::f64::consts::TAU * frequency * 0.005 * 1.0).exp();
            assert!(
                moved < tolerance && crossings >= 4 && later_high - later_low < factor * moved,
                "{}: still moving by {moved} m at rest (settling tolerance {tolerance}), {crossings} crossings of its mean in 1.2 s, {} m 1 s later (a mode of {frequency} Hz and 0.5 % damping: below {} m)",
                entry.id,
                later_high - later_low,
                factor * moved
            );
        }
    }
}

/// The machines that work on a process (a press, a cross cutter, a flying saw, a disc cam's stroke) and carry their load
/// through the whole cycle: their cycles keep the payload, and no gripper acts.
const NO_GRIPPER: &[&str] = &[
    "slider-crank",
    "rotary-knife",
    "flying-saw",
    "disc-cam",
    "toggle-press",
    "toggle-press-screw",
    "geneva-drive",
    "cam-indexer",
];

#[test]
fn the_cycle_visits_every_segment_and_switches_the_payload() {
    on_every_machine(|entry| {
        let mut cfg = unswung(entry);
        // The process machines' cut and press forces are loads their loops take, outside the feedforward: their
        // tracking error under them is the process's, not the cycle's (the knife's 7.8 mrad, 0.31 without).
        if NO_GRIPPER.contains(&entry.id) {
            cfg.set_text("effects.process_force = false").unwrap();
        }
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let segments = cfg.array("cycle.segment").unwrap().len();
        sim.command(Command::StartCycle).unwrap();
        let payload = sim.signal_index("payload").unwrap();
        let axes = sim.machine.axes().to_vec();
        let (mut visited, mut payload_seen, mut worst_error) =
            (vec![0u32; segments], [false; 2], vec![0f64; axes.len()]);
        let (mut last, mut sample) = (None, Vec::new());
        // The crane's pass takes 13 s shaped (7 s unshaped).
        let seconds = if SWINGING_LOAD.contains(&entry.id) { 14.0 } else { 8.0 };
        let mut watch = |s: &Sim| {
            let now = s.control.cycle_segment();
            if now != last {
                if let Some(i) = now {
                    visited[i] += 1;
                }
                last = now;
            }
            s.sample(&mut sample);
            payload_seen[sample[payload] as usize] = true;
            worst_error.iter_mut().zip(&s.control.tool_error).for_each(|(w, e)| *w = w.max(e.abs()));
        };
        sim.run(seconds, &mut watch);
        // Or until the cycle starts over, where it takes longer (a belt conveyor's 5 m each way, a stacker crane's 35 s).
        while sim.control.cycle_passes() < 2 && sim.time() < 60.0 {
            sim.run(0.1, &mut watch);
        }
        let seconds = sim.time();
        // Every segment ran, and the cycle started over.
        assert!(
            visited.iter().all(|n| *n >= 1) && visited[0] >= 2,
            "{}: segments run {visited:?} times in {seconds} s",
            entry.id
        );
        let carried = if NO_GRIPPER.contains(&entry.id) { [false, true] } else { [true, true] };
        assert!(payload_seen == carried, "{}: the payload seen {payload_seen:?}", entry.id);
        // 0.5 mm, and on a fast machine 0.03 mm per m/s2 of its fastest linear axis: the delta (50 m/s2, 1.5 mm) has up to
        // 1.23 mm at the motors in its Adept cycle, from the gearboxes' springs that the rigid feedforward leaves out.
        // A turning axis in rad, as the same limit 100 mm from its axis (a gripper's reach): it had been held to the
        // limit in m, and its rad/s2 counted among the m/s2 (palletiser rz 0.53 mrad, cable-spatial 0.81 mrad, 14 Nov).
        let fastest = axes.iter().filter(|a| a.unit == "m").map(|a| a.max_acc).fold(0.0, f64::max);
        let limit = f64::max(5e-4, 3e-5 * fastest);
        for (axis, worst) in axes.iter().zip(&worst_error) {
            let (limit, unit) = if axis.unit == "rad" { (limit / 0.1, "rad") } else { (limit, "m") };
            assert!(
                *worst < limit,
                "{}: following error up to {worst} {unit} on {} in the cycle, limit {limit} {unit}",
                entry.id,
                axis.id
            );
        }
        // Stop ends the cycle after the segment under way.
        sim.command(Command::Stop).unwrap();
        let (mut left, segment) = (sim.control.cycle_segment(), sim.control.cycle_segment());
        while sim.control.busy() && left == segment && sim.time() < seconds + 60.0 {
            sim.step();
            left = sim.control.cycle_segment().or(segment);
        }
        assert!(!sim.control.busy(), "{}: the cycle did not stop", entry.id);
    });
}

#[test]
fn bad_commands_are_refused() {
    for entry in MACHINES {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        let mut outside = long_move(&sim);
        outside[0] = sim.machine.axes()[0].max + 0.01;
        assert_eq!(sim.command(Command::MoveTo(outside)).unwrap_err().key, "error-target-out-of-range");
        assert_eq!(sim.command(Command::MoveTo(vec![])).unwrap_err().key, "error-target-out-of-range");
        sim.command(Command::MoveTo(long_move(&sim))).unwrap_or_else(|e| panic!("{}: {}", entry.id, e.key));
        assert_eq!(sim.command(Command::MoveTo(long_move(&sim))).unwrap_err().key, "error-busy");
        assert_eq!(sim.command(Command::StartCycle).unwrap_err().key, "error-busy");
    }
}

/// External setpoints are interpolated over the setpoint interval, so they never arrive as a step (without the shaper,
/// with which the stacker crane ships: it spreads them over half a period of the mast's sway).
#[test]
fn external_setpoints_are_interpolated() {
    for entry in MACHINES {
        let mut sim = Sim::new(entry, &config(entry, &["effects.input_shaping = false"])).unwrap();
        let start = sim.control.set_pos.clone();
        let mut target = start.clone();
        target[0] += 0.002;
        sim.command(Command::Setpoint(target.clone())).unwrap_or_else(|e| panic!("{}: {}", entry.id, e.key));
        let (mut biggest_jump, mut last) = (0f64, start[0]);
        sim.run(0.02, |s| {
            biggest_jump = biggest_jump.max((s.control.set_pos[0] - last).abs());
            last = s.control.set_pos[0];
        });
        // 2 mm over 10 ms at a 1 ms profile cycle: ten steps of 0.2 mm.
        assert!((biggest_jump - 0.0002).abs() < 1e-9, "{}: setpoint jumped by {biggest_jump} m", entry.id);
        let left = (sim.control.set_pos[0] - target[0]).abs();
        assert!(left < 1e-12 && !sim.control.busy(), "{}: {left} m left", entry.id);
    }
}

/// A diagonal move loads one motor with both axes: the check catches limits the drive cannot meet. Each motor is
/// judged by its own drive and motor (`[drive.<id>]`), against its maximum speed and its torque-speed curve.
#[test]
fn axis_limits_are_checked_against_motor_limits() {
    for entry in MACHINES {
        // Without motors named per motor (`[parts.<k>]`, the palletiser's), whose catalogue values the edits would not
        // reach.
        let violations = |edit: &[&str]| Sim::new(entry, &unnamed(&config(entry, edit))).unwrap().limit_violations;
        assert!(violations(&[]).is_empty(), "{}: the default config violates its own limits", entry.id);
        // A drive with 10 % headroom on the fastest move stops being enough when every axis runs 50 % faster and the
        // motor may turn no faster than a quarter of its rated speed (the four-arm delta's arms turn at 225 rad/s at 1.5
        // times its 3 m/s, the disc cam's motor at 150 rad/s, below the rated 314 rad/s).
        let sim = Sim::new(entry, &entry.config()).unwrap();
        let rated = 0.25 * sim.control.drive_params().rated_speed;
        let mut faster: Vec<String> = vec![format!("drive.max_speed_rad_s = {rated:?}")];
        for axis in sim.machine.axes() {
            faster.push(format!("axis.{}.max_velocity_{}_s = {:?}", axis.id, axis.unit, axis.max_vel * 1.5));
        }
        let faster: Vec<&str> = faster.iter().map(String::as_str).collect();
        assert!(violations(&faster).iter().any(|v| v.key == "limit-motor-speed" && v.allowed == rated), "{}", entry.id);
        assert!(
            violations(&["drive.peak_torque_nm = 0.2"]).iter().any(|v| v.key == "limit-motor-torque"),
            "{}",
            entry.id
        );
        // One motor's own drive table: only that motor is short of torque. (Before, the check read the shared
        // `[drive]` for every motor and found nothing.)
        let first = sim.machine.motors()[0].id;
        if sim.machine.motors().len() > 1 {
            // `Config::set_text` changes only keys that are there: the key goes into the motor's table through TOML (the
            // table made where there is none), and no motor is named, as above.
            let mut table: toml::Table = entry.config().to_text().unwrap().parse().unwrap();
            let drive = table.get_mut("drive").and_then(toml::Value::as_table_mut).unwrap();
            let own = drive.entry(first).or_insert_with(|| toml::Value::Table(toml::Table::new()));
            own.as_table_mut().unwrap().insert("peak_torque_nm".into(), toml::Value::Float(0.2));
            let own = unnamed(&Config::parse(&toml::to_string(&table).unwrap()).unwrap());
            let found = Sim::new(entry, &own).unwrap().limit_violations;
            assert!(!found.is_empty() && found.iter().all(|v| v.motor == 0), "{}: {found:?}", entry.id);
        }
    }
}

/// Determinism: the same config and the same commands give bit-identical traces, also with sensor noise,
/// which is pseudo-random from the seed in the config.
#[test]
fn the_same_run_twice_is_bit_identical() {
    for entry in MACHINES {
        let trace = |edit: &[&str]| {
            let mut sim = Sim::new(entry, &config(entry, edit)).unwrap();
            sim.command(Command::StartCycle).unwrap();
            let (mut bits, mut sample) = (Vec::new(), Vec::new());
            sim.run(0.5, |s| {
                s.sample(&mut sample);
                bits.extend(sample.iter().map(|v| v.to_bits()));
            });
            bits
        };
        assert!(trace(&[]) == trace(&[]), "{}: two identical runs differ", entry.id);
        let noisy = trace(&["effects.sensor_noise = true"]);
        assert!(noisy == trace(&["effects.sensor_noise = true"]), "{}: two identical runs with noise differ", entry.id);
        assert!(
            noisy != trace(&["effects.sensor_noise = true", "drive.noise_seed = 2"]),
            "{}: the seed changes nothing",
            entry.id
        );
    }
}

/// Step-size convergence with control and every effect on: halving the integration step changes
/// the results by less than 1 %.
#[test]
fn halving_the_integration_step_changes_a_controlled_move_by_less_than_one_percent() {
    for entry in MACHINES {
        let run = |substeps: u32| {
            let step = [&*format!("sim.substeps = {substeps}"), "sim.step_tolerance = 0.0"];
            let cfg = config(entry, &[&step[..], &["effects.velocity_feedforward = false"]].concat());
            let mut sim = Sim::new(entry, &cfg).unwrap();
            let start = sim.control.set_pos[0];
            sim.command(Command::MoveTo(long_move(&sim))).unwrap_or_else(|e| panic!("{}: {}", entry.id, e.key));
            let torque = sim.signal_index(&format!("motor.{}.torque", sim.machine.motors()[0].id)).unwrap();
            let (mut peak_torque, mut sum_sq, mut peak_error, mut n, mut sample) = (0f64, 0.0, 0f64, 0u32, Vec::new());
            sim.run(1.0, |s| {
                s.sample(&mut sample);
                peak_torque = peak_torque.max(sample[torque].abs());
                sum_sq += sample[torque] * sample[torque];
                peak_error = peak_error.max(s.control.tool_error[0].abs());
                n += 1;
            });
            let mut pos = vec![0.0; sim.machine.axes().len()];
            sim.machine.tool_state(&sim.state, &mut pos, &mut vec![0.0; sim.machine.axes().len()]);
            [pos[0] - start, peak_torque, (sum_sq / n as f64).sqrt(), peak_error]
        };
        let (coarse, fine) = (run(4), run(8));
        for (c, f) in coarse.iter().zip(&fine) {
            assert!((c - f).abs() < 0.01 * f.abs(), "{}: {coarse:?} at 4 sub-steps, {fine:?} at 8", entry.id);
        }
    }
}

#[test]
fn loop_cycles_must_be_whole_multiples_of_the_base_step() {
    for entry in MACHINES {
        let cfg = config(entry, &["drive.velocity_cycle_s = 100.0e-6"]);
        assert!(Sim::new(entry, &cfg).is_err(), "{}", entry.id);
    }
}

/// One switch per effect, and each one does something: flipping it changes the traces of the cycle.
#[test]
fn every_effect_switch_changes_the_traces() {
    on_every_machine(|entry| {
        // Low pretension, so that accelerating takes a belt section to zero tension and the slack
        // switch matters; a weak drive and a low bus voltage (100 V at the winding), so that the torque and
        // voltage limits matter; a via point, so that corner blending matters.
        let mut base = with_via_point(entry);
        // The pretension where there is a toothed belt (a conveyor's flat belt would slip on its drum for good).
        // The weak drive keeps half as much again as holding the start pose takes (0.3 N m on the gantries; the
        // delta's arms need 0.52 N m held up, and with less they lie on their stops, where no motor turns fast enough
        // to meet the voltage limit), and at least 0.3 / 3.8 of its peak torque (0.3 N m on the gantries' 3.8): enough
        // to move an axis against its friction (a screw's preload drags with 0.34 N m).
        let hold = {
            let machine = (entry.build)(&base).unwrap();
            let mut torque = vec![0.0; machine.motors().len()];
            machine.equilibrium(&base.f64s("start.pose").unwrap(), &mut Vec::new(), &mut torque);
            // Of the motors that take the common peak (a planar motor's lift has a peak of its own).
            let common = |k: &usize| base.get(&format!("drive.{}.peak_torque_nm", k + 1)).is_err();
            (0..torque.len()).filter(common).fold(0.0f64, |m, k| m.max(torque[k].abs()))
        };
        let peak = format!(
            "drive.peak_torque_nm = {:?}",
            f64::max(0.3, 1.5 * hold).max(0.3 / 3.8 * base.f64("drive.peak_torque_nm").unwrap())
        );
        // The low bus at 81.65 V for a rotary motor; a linear motor's force constant (N/A) is tens of times a rotary
        // motor's torque constant, and its bus is lowered with it (65 N/A: 37.7 V, 0.71 m/s at no load). A linear motor
        // of a smaller force constant keeps that no-load speed, 0.58 V per N/A (a track's 10 N/A movers: 5.8 V), and the
        // bus is never raised above the machine's own.
        let kt = base.f64("motor.torque_constant_nm_a").unwrap();
        let low = 81.65 * f64::min(1.0, 30.0 / kt);
        let low = if sim_components::catalog::is_linear_motor(&base) { low.min(0.58 * kt) } else { low };
        let bus = format!("drive.bus_voltage_v = {:?}", low.min(base.f64("drive.bus_voltage_v").unwrap()));
        for e in [peak.as_str(), bus.as_str()] {
            base.set_text(e).unwrap();
        }
        if base.get("belt.pretension_n").is_ok() && !(entry.build)(&base).unwrap().belt_sections().is_empty() {
            base.set_text("belt.pretension_n = 20.0").unwrap();
        }
        let traces = |cfg: &Config| {
            let mut sim = Sim::new(entry, cfg).unwrap();
            sim.command(Command::StartCycle).unwrap();
            // 4 s, and where the cycle has not passed its via point's corner by then (the end of its last segment: a
            // track's long travels), on until it has.
            let via = cfg.array("cycle.segment").map_or(0, |s| s.len().saturating_sub(1));
            let (mut all, mut sample) = (Vec::new(), Vec::new());
            let (reached, passed) = (std::cell::Cell::new(false), std::cell::Cell::new(false));
            let mut record = |s: &Sim| {
                reached.set(reached.get() || s.control.cycle_segment() == Some(via));
                passed.set(passed.get() || reached.get() && s.control.cycle_segment() == Some(0));
                if s.step.is_multiple_of(16) {
                    s.sample(&mut sample);
                    all.extend(sample.iter().map(|v| v.to_bits()));
                }
            };
            sim.run(4.0, &mut record);
            while !passed.get() && sim.control.cycle_segment().is_some() && sim.time() < 30.0 {
                sim.run(0.1, &mut record);
            }
            all
        };
        let reference = traces(&base);
        // Whether the traces with `cfg` differ from the reference, as `traces(cfg) != reference` says, but it stops at
        // the first sample that differs: most effects show within milliseconds, and only a switch that changes nothing
        // runs the whole 4 s.
        let differs = |cfg: &Config, reference: &[u64]| {
            let mut sim = Sim::new(entry, cfg).unwrap();
            sim.command(Command::StartCycle).unwrap();
            let (mut at, mut sample) = (0, Vec::new());
            for _ in 0..(4.0 / sim.dt).round() as u64 {
                sim.step();
                if sim.step.is_multiple_of(16) {
                    sim.sample(&mut sample);
                    let rest = &reference[at.min(reference.len())..];
                    if sample.len() > rest.len() || sample.iter().zip(rest).any(|(v, r)| v.to_bits() != *r) {
                        return true;
                    }
                    at += sample.len();
                }
            }
            at != reference.len()
        };
        let effects: Vec<String> =
            base.leaves().into_iter().map(|(p, _)| p).filter(|p| p.starts_with("effects.")).collect();
        // Hard stops act only beyond the stroke and holding brakes (and their delays) only while the drives are disabled.
        // A cycle meets neither. The shaper follows the pose only where input shaping is on, which it is not here.
        // A crash needs an obstacle, and the configs have none; drive monitoring acts only on a trip, which a cycle never
        // has. The thermal warm start acts on the cycle analysis, not on a run. A swinging payload is the arms' alone (the
        // joint kit's other machines read the switch but have no payload to hang, the SCARA's sits at its flange with no
        // length to swing on), and it brings joints and signals of its own. Their own tests show them working.
        let skipped = [
            "effects.hard_stops",
            "effects.holding_brake",
            "effects.brake_delay",
            "effects.shaper_follows_pose",
            "effects.crash",
            "effects.drive_monitoring",
            "effects.thermal_warm_start",
            "effects.payload_swing",
        ];
        // A machine with one drive has nothing to share a DC link with.
        let alone = Sim::new(entry, &base).unwrap().machine.motors().len() < 2;
        // An effect whose values are all zero (or all one) in this config has nothing to do (a backlash-free coupling and nut, a
        // linear motor's forcer without bearings), nor gravity where it loads no motor (a table turning about the
        // vertical).
        let zero = |keys: &[&str]| keys.iter().all(|k| base.f64(k).map_or(true, |v| v == 0.0));
        let hold = |cfg: &Config| {
            let m = (entry.build)(cfg).unwrap();
            let (mut state, mut hold) = (Vec::new(), vec![0.0; m.motors().len()]);
            m.equilibrium(&cfg.f64s("start.pose").unwrap(), &mut state, &mut hold);
            hold
        };
        let unloaded = hold(&base) == hold(&config_of(&base, &["effects.gravity = false"]));
        // A machine with no part that warms but its motors (a screw on a coupling, a linear motor).
        let cold = (entry.build)(&base).unwrap().thermal_parts().is_empty();
        let idle = |e: &str| match e {
            "effects.gearbox_backlash" => zero(&["gearbox.backlash_rad", "rack.backlash_m"]),
            "effects.motor_friction" => zero(&["motor.friction_coulomb_nm", "motor.friction_viscous_nm_s_rad"]),
            // Every efficiency 1 (a linear motor's forcer on its mounting), or a gearbox drag that takes all of the loss
            // at the rated torque (`GearDrag::tooth_efficiency`: 1 / 0.94 - 20 * 0.93 N m / 259 N m = 0.992, below 1, on
            // the deltas' gearbox), which leaves the teeth loss-free.
            "effects.gearbox_efficiency" => {
                ["gearbox.efficiency", "screw.efficiency", "rack.efficiency"]
                    .iter()
                    .all(|k| base.f64(k).map_or(true, |v| v == 1.0))
                    || base.bool("effects.gearbox_drag").unwrap_or(false)
                        && 1.0 / base.f64("gearbox.efficiency").unwrap()
                            - base.f64("gearbox.ratio").unwrap() * base.f64("gearbox.no_load_torque_nm").unwrap()
                                / base.f64("gearbox.efficiency_torque_nm").unwrap()
                            <= 1.0
            }
            // A coupling has no no-load torque; a breakaway at the Coulomb level breaks away at nothing more; a gearbox
            // without a lost-motion band or hysteresis has none to lose; a planetary gearbox's "curve" is one straight line.
            // The mesh friction is the gearbox's efficiency loss (the teeth's): nothing where that is 1 or off.
            "effects.gearbox_mesh_friction" => {
                !base.bool("effects.gearbox_efficiency").unwrap_or(false)
                    || base.f64("gearbox.efficiency").map_or(true, |v| v == 1.0)
            }
            "effects.gearbox_drag" => zero(&["gearbox.no_load_torque_nm"]) || base.f64("gearbox.ratio").unwrap() == 1.0,
            "effects.motor_stiction" => {
                base.f64("motor.friction_breakaway_nm").unwrap() <= base.f64("motor.friction_coulomb_nm").unwrap()
            }
            "effects.gearbox_lost_motion" => zero(&["gearbox.lost_motion_band_rad", "gearbox.hysteresis_rad"]),
            // The joint kit's common switch, read by its slides: the table and the arms have no slide.
            "effects.slide_presliding" => zero(&["slide.presliding_stiffness_n_m"]),
            "effects.film_friction" => zero(&["slide.friction_film_speed_m_s"]),
            "effects.transmission_error" => base.f64s("gearbox.transmission_error_orders").map_or(true, |n| n.is_empty()),
            // A machine without a screw, or whose efficiencies are off.
            "effects.screw_lead_efficiency" => {
                base.get("screw.friction_coefficient").is_err() || !base.bool("effects.gearbox_efficiency").unwrap()
            }
            // A machine without a screw whose stiffness can follow its nut, or whose joints are rigid.
            "effects.screw_stiffness_with_position" => {
                base.get("screw.fixed_bearing_at_m").is_err() || !base.bool("effects.joint_elasticity").unwrap_or(false)
            }
            "effects.gearbox_stiffness_curve" => ["gearbox.stiffness_k2_nm_rad", "gearbox.stiffness_k3_nm_rad"]
                .iter()
                .all(|k| base.f64(k).unwrap() == base.f64("gearbox.stiffness_nm_rad").unwrap()),
            // Coils without iron: the torque constant at the highest current is the one at the rated current.
            "effects.torque_saturation" => (0..=hold(&base).len()).all(|k| {
                let of = |key: &str| base.f64(&if k == 0 { format!("motor.{key}") } else { format!("motor.{k}.{key}") });
                match (of("torque_constant_nm_a"), of("torque_constant_at_max_current_nm_a")) {
                    (Ok(rated), Ok(peak)) => rated == peak,
                    _ => k > 0,
                }
            }),
            "effects.gravity" => unloaded,
            "effects.part_heating" | "effects.thermal_feedback" => cold,
            // The links' bending on a machine without links (the joint kit's slides and table).
            "effects.link_bending" | "effects.link_bending_reaction" => base.get("link_bending.youngs_modulus_pa").is_err(),
            // The joint kit's common switches on a machine without a parallelogram rod (`arm::bar_springs`).
            "effects.bar_elasticity" | "effects.bar_rocking" => {
                base.f64s("arm.bars_axial_stiffness_n_m").map_or(true, |k| k.iter().all(|k| *k == 0.0))
            }
            // The braking resistor's temperature where there is no DC link and so no resistor.
            "effects.braking_resistor_heating" => !base.bool("effects.dc_link").unwrap(),
            // A machine that cannot tell the momentum of what moves on its base cannot stand on a compliant one
            // (`base::mount` refuses it); its build does not mount one.
            "effects.base_compliance" => (entry.build)(&base)
                .map(|m| {
                    let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
                    m.equilibrium(&base.f64s("start.pose").unwrap(), &mut state, &mut torque);
                    m.frame_momentum(&state).is_none()
                })
                .unwrap(),
            // Two-way only on a compliant base.
            "effects.base_reaction" => !base.bool("effects.base_compliance").unwrap(),
            _ => false,
        } || UNREAD.contains(&(entry.id, e))
            || CANNOT_ACT.contains(&(entry.id, e));
        let effects: Vec<String> = effects
            .into_iter()
            .filter(|e| !skipped.contains(&e.as_str()) && !(alone && e == "effects.shared_dc_link") && !idle(e))
            .collect();
        assert!(effects.len() >= 20, "{}: only {} effect switches", entry.id, effects.len());
        // A switch that acts only in a setting the base has not is flipped from that setting, in both runs: the belt's
        // wrap sets how many teeth hold against a tooth jump, and the drive's current limit acts where it gives less
        // torque than the motor (the gantries' drives give 10.9 A, 4.9 N m, far above the weak drive's 0.3 N m).
        // The drive's overload acts where the current stays above its rating for the image's time (10 s; the weak
        // drive's 0.3 N m take 0.3 A of the gantries' rated 3 A): a drive with the weak drive's peak current I_p as its
        // maximum, rated a quarter of it, I_p for 10 ms from the rated load in an image of 50 ms trips at
        // 16 - 15 exp(-0.2) = 3.719, which I_p (16) reaches from cold in -0.05 ln(1 - 3.719 / 16) = 13 ms at the peak;
        // then it gives 0.85 of its rated current.
        let current = |share: f64| {
            share * base.f64("drive.peak_torque_nm").unwrap() / base.f64("motor.torque_constant_nm_a").unwrap()
        };
        let limit = [format!("ratings.drive_max_current_a = {:?}", current(0.8))];
        let peak = current(1.0);
        let overload = [
            format!("ratings.drive_max_current_a = {peak:?}"),
            format!("ratings.drive_rated_current_a = {:?}", 0.25 * peak),
            format!("ratings.drive_base_load_current_a = {:?}", 0.85 * 0.25 * peak),
            "ratings.drive_overload_time_constant_s = 0.05".into(),
            "ratings.drive_max_current_time_s = 0.01".into(),
        ];
        // The braking resistor warms only where it burns, so its chopper switches in just above the (low) bus. Fine
        // interpolation acts between profile cycles, which here are as long as the position loop's (1 ms), so it is
        // flipped at a profile cycle of 2 ms. The arm tube's inertia goes into the bending of the arms (with
        // effects.link_elasticity), the links' bending acts back only where they bend. The iron loss is what the stall
        // current's copper loss has more than the rated current's: none where a motor's two are equal (the single axis's
        // 2.822 A), and where the catalogue prints them apart the stall current can lie on either side (the
        // 1FK2105-4AF's 4.65 A against 4.35 A rated; 2.822 A against 4.35 on the hexapod), so both runs set it a fifth
        // above the rated one. The shipped friction feedforward has no torque in its characteristic (it is off), so it gets 0.05 N m.
        let resistor =
            [format!("ratings.braking_threshold_v = {:?}", 1.05 * base.f64("drive.bus_voltage_v").unwrap_or(0.0))];
        let stall = [format!("motor.stall_current_a = {:?}", 1.2 * base.f64("motor.rated_current_a").unwrap())];
        let characteristic = [format!(
            "drive.friction_feedforward_torque_nm = {:?}",
            vec![0.05; base.f64s("drive.friction_feedforward_speed_rad_s").map_or(0, |v| v.len())]
        )];
        let through: [(&str, &[String]); 10] = [
            ("effects.belt_wrap", &["effects.belt_tooth_jump = true".into()]),
            ("effects.drive_current_limit", &limit),
            ("effects.drive_overload", &overload),
            ("effects.braking_resistor_heating", &resistor),
            ("effects.fine_interpolation", &["profile.cycle_s = 2.0e-3".into()]),
            ("effects.arm_tube_inertia", &["effects.link_elasticity = true".into()]),
            ("effects.iron_loss", &stall),
            ("effects.friction_feedforward", &characteristic),
            ("effects.link_bending_reaction", &["effects.link_bending = true".into()]),
            ("effects.belt_pulley_conduction", &["effects.part_heating = true".into()]),
        ];
        // Every switch without an effect, not the first alone.
        let mut unchanged = Vec::new();
        for effect in effects {
            let (from, own);
            let reference = match through.iter().find(|(e, _)| *e == effect) {
                Some((_, setting)) => {
                    from = config_of(&base, setting);
                    own = traces(&from);
                    &own
                }
                None => {
                    from = base.clone();
                    &reference
                }
            };
            let mut flipped = from.clone();
            flipped.set_text(&format!("{effect} = {}", !from.bool(&effect).unwrap())).unwrap();
            if !differs(&flipped, reference) {
                unchanged.push(effect);
            }
        }
        assert!(unchanged.is_empty(), "{}: flipping {unchanged:?} changed nothing", entry.id);
    });
}

/// Effect switches a machine's config has but the machine does not read: the keys came with the reference configs'
/// (14 November 2026) into machines that do not build the effect yet, so flipping them can change nothing.
const UNREAD: &[(&str, &str)] = &[
    ("delta-h4", "effects.arm_tube_inertia"),
    // The crank-cam crate's common switch: the disc cam works on no process.
    ("disc-cam", "effects.process_force"),
    // The crank-cam crate's common switch: only the toggle presses have a press frame to stretch.
    ("slider-crank", "effects.frame_stretch"),
    ("rotary-knife", "effects.frame_stretch"),
    ("flying-saw", "effects.frame_stretch"),
    ("disc-cam", "effects.frame_stretch"),
    // The indexing tables: a horizontal table, no process, no press frame.
    ("geneva-drive", "effects.gravity"),
    ("geneva-drive", "effects.process_force"),
    ("geneva-drive", "effects.frame_stretch"),
    ("cam-indexer", "effects.gravity"),
    ("cam-indexer", "effects.process_force"),
    ("cam-indexer", "effects.frame_stretch"),
    // The crank-cam crate's common switches: only the disc cam has a follower to lift off, only the two indexers a
    // table to twist.
    ("slider-crank", "effects.follower_lift_off"),
    ("rotary-knife", "effects.follower_lift_off"),
    ("flying-saw", "effects.follower_lift_off"),
    ("toggle-press", "effects.follower_lift_off"),
    ("toggle-press-screw", "effects.follower_lift_off"),
    ("geneva-drive", "effects.follower_lift_off"),
    ("cam-indexer", "effects.follower_lift_off"),
    ("disc-cam", "effects.table_twist"),
    ("slider-crank", "effects.table_twist"),
    ("rotary-knife", "effects.table_twist"),
    ("flying-saw", "effects.table_twist"),
    ("toggle-press", "effects.table_twist"),
    ("toggle-press-screw", "effects.table_twist"),
    // Read by machine files' gantries only, as its config says.
    ("t-gantry", "effects.gantry_yaw"),
];

/// Effect switches that cannot act in the test's weak-drive cycle on a machine, with why (measured 14 November 2026).
/// The palletiser's four motors and drives are named per motor (`[parts.<k>]`), and the catalogue's peak torque (33 N m),
/// 540 V bus and drive currents replace the weak drive and the low bus: it uses 14 % of its torque and reaches 180 V of
/// 661 V. The flying saw's 65 kg on the weak drive's 1.18 N m never get fast enough for the voltage limit: 72 V at most
/// of 100 V. The disc cam's cycle takes 69 % of the weak drive's torque.
/// A belt conveyor's friction stops it before its drive has to brake, and a planar motor's coils take more to hold the
/// mover up than its axes brake with, on one link: no braking resistor ever burns. Nor does the planar motor's 48 V link
/// limit it: its coils of 1.8 ohm take 6.6 V to hold the mover up and some 5 V to push it along x with the weak drive.
const CANNOT_ACT: &[(&str, &str)] = &[
    // One reversing axis, and its pass takes 6 s: the segment with a via point comes after the test's 4 s.
    ("winder", "effects.corner_blending"),
    ("palletiser", "effects.torque_limit"),
    ("palletiser", "effects.voltage_limit"),
    ("palletiser", "effects.field_weakening"),
    ("palletiser", "effects.drive_current_limit"),
    ("flying-saw", "effects.voltage_limit"),
    ("flying-saw", "effects.field_weakening"),
    ("disc-cam", "effects.torque_limit"),
    ("belt-conveyor", "effects.braking_resistor_heating"),
    ("planar-motor", "effects.braking_resistor_heating"),
    ("planar-motor", "effects.voltage_limit"),
    ("planar-motor", "effects.field_weakening"),
];

/// What one pass of the cycle looks like on the setpoint side.
struct CyclePass {
    duration: f64,
    /// How often every axis setpoint came to rest.
    stops: u32,
    /// Highest setpoint speed and acceleration per axis, relative to the axis limit.
    peak_vel: f64,
    peak_acc: f64,
    /// For every segment that dwells: how close the setpoint came to its target.
    dwell_miss: f64,
}

fn cycle_pass(entry: &MachineEntry, cfg: &Config) -> CyclePass {
    let mut sim = Sim::new(entry, cfg).unwrap();
    let axes = sim.machine.axes().to_vec();
    let segments: Vec<(Vec<f64>, f64)> = cfg
        .array("cycle.segment")
        .unwrap()
        .iter()
        .map(|s| {
            (
                s["target"].as_array().unwrap().iter().map(|v| v.as_float().unwrap()).collect(),
                s["dwell_s"].as_float().unwrap(),
            )
        })
        .collect();
    let mut closest = vec![f64::INFINITY; segments.len()];
    sim.command(Command::StartCycle).unwrap();
    let (mut starts, mut last, mut pass) =
        (Vec::new(), None, CyclePass { duration: 0.0, stops: 0, peak_vel: 0.0, peak_acc: 0.0, dwell_miss: 0.0 });
    let mut moving = false;
    while starts.len() < 3 {
        sim.step();
        assert!(sim.time() < 60.0, "{}: the cycle does not repeat", entry.id);
        let now = sim.control.cycle_segment();
        if now != last && now == Some(0) {
            starts.push(sim.time());
        }
        last = now;
        if starts.len() != 2 {
            continue;
        }
        let c = &sim.control;
        let now_moving = c.set_vel.iter().any(|v| *v != 0.0);
        if moving && !now_moving {
            pass.stops += 1;
        }
        moving = now_moving;
        for (i, axis) in axes.iter().enumerate() {
            pass.peak_vel = pass.peak_vel.max(c.set_vel[i].abs() / axis.max_vel);
            pass.peak_acc = pass.peak_acc.max(c.set_acc[i].abs() / axis.max_acc);
        }
        for (k, (target, _)) in segments.iter().enumerate() {
            let miss = target.iter().zip(&c.set_pos).map(|(t, p)| (t - p).abs()).fold(0.0, f64::max);
            closest[k] = closest[k].min(miss);
        }
    }
    pass.duration = starts[2] - starts[1];
    pass.dwell_miss =
        segments.iter().zip(&closest).filter(|((_, dwell), _)| *dwell > 0.0).map(|(_, c)| *c).fold(0.0, f64::max);
    pass
}

/// Corner blending rounds the corners where the machine need not stop: the cycle gets shorter,
/// the axes stop less often, and the places where it dwells are still reached exactly.
#[test]
fn corner_blending_shortens_the_cycle_and_still_reaches_every_dwell() {
    on_every_machine(|entry| {
        let stopping = with_via_point(entry);
        let mut blending = stopping.clone();
        blending.set_text("effects.corner_blending = true").unwrap();
        let (off, on) = (cycle_pass(entry, &stopping), cycle_pass(entry, &blending));
        assert!(
            on.duration < off.duration - 0.05,
            "{}: {} s with blending, {} s without",
            entry.id,
            on.duration,
            off.duration
        );
        assert!(on.stops < off.stops, "{}: {} stops with blending, {} without", entry.id, on.stops, off.stops);
        assert!(
            off.dwell_miss < 1e-12 && on.dwell_miss < 1e-12,
            "{}: a dwell position was missed by {} m",
            entry.id,
            on.dwell_miss
        );
        // A longer lead time than the ramps allow changes nothing more: blending stays on the ramps.
        let mut greedy = blending.clone();
        greedy.set_text("profile.blend_time_s = 10.0").unwrap();
        let greedy = cycle_pass(entry, &greedy);
        assert!(greedy.dwell_miss < 1e-12 && greedy.duration <= on.duration + 1e-9, "{}", entry.id);
    });
}

/// On the machines' own cycles the blended setpoints stay within every axis limit.
#[test]
fn blended_default_cycles_stay_within_the_axis_limits() {
    for entry in MACHINES {
        let mut cfg = with_few_moves(entry.config());
        cfg.set_text("effects.corner_blending = true").unwrap();
        cfg.set_text("profile.blend_time_s = 10.0").unwrap();
        let pass = cycle_pass(entry, &cfg);
        assert!(
            pass.peak_vel <= 1.0 + 1e-9 && pass.peak_acc <= 1.0 + 1e-9,
            "{}: {} of v max, {} of a max",
            entry.id,
            pass.peak_vel,
            pass.peak_acc
        );
        assert!(pass.dwell_miss < 1e-12, "{}", entry.id);
    }
}

/// `profile.cycle_s` changed while the cycle runs. The controller counts its own profile cycles and
/// converts what it has stored in them, so the setpoint goes on from where it is: it stays within what an
/// axis travels in three of the longer cycles of the setpoint of an untouched run (the two generators no
/// longer tick together), and no single step is larger than one cycle's travel. With the cycle counted from
/// the step counter, the default T-gantry cycle reconfigured at 2.4 s to 2 ms jumped 0.44 m in X, and a
/// debug build stopped on a subtraction below zero. With input shaping on, the shaper's stored past is
/// converted too.
#[test]
fn changing_the_profile_cycle_on_the_way_does_not_move_the_setpoint() {
    on_every_machine(|entry| {
        for (shaping, cycle) in [(false, 2.0e-3), (false, 0.5e-3), (true, 2.0e-3), (true, 0.5e-3)] {
            let cfg = config(entry, &[&format!("effects.input_shaping = {shaping}")]);
            let (mut sim, mut plain) = (Sim::new(entry, &cfg).unwrap(), Sim::new(entry, &cfg).unwrap());
            for s in [&mut sim, &mut plain] {
                s.command(Command::StartCycle).unwrap();
                s.run(2.4, |_| {});
            }
            // Further on to where an axis moves at more than half its speed limit.
            let fast = |s: &Sim| s.control.set_vel.iter().zip(s.machine.axes()).any(|(v, a)| v.abs() > 0.5 * a.max_vel);
            while !fast(&sim) {
                sim.step();
                plain.step();
            }
            let mut changed = cfg.clone();
            changed.set_text(&format!("profile.cycle_s = {cycle:?}")).unwrap();
            sim.reconfigure(entry, &changed).unwrap();
            let (mut apart, mut step) = (0f64, 0f64);
            for _ in 0..(0.2 / sim.dt) as usize {
                let before = sim.control.set_pos.clone();
                sim.step();
                plain.step();
                for (i, axis) in sim.machine.axes().iter().enumerate() {
                    let per_cycle = axis.max_vel * f64::max(cycle, 1e-3);
                    apart = apart.max((sim.control.set_pos[i] - plain.control.set_pos[i]).abs() / per_cycle);
                    step = step.max((sim.control.set_pos[i] - before[i]).abs() / per_cycle);
                }
            }
            assert!(
                apart < 3.0 && step < 1.01,
                "{}, shaping {shaping}, to {cycle} s: {apart} cycles of travel from the untouched run, {step} in one step",
                entry.id
            );
            // The cycle goes on to its end with the new profile cycle.
            let segment = sim.control.cycle_segment();
            sim.run(3.0, |_| {});
            let on = |s: &Sim| s.control.cycle_segment() != segment || s.control.cycle_passes() > 1;
            // A long move takes longer than that (a belt conveyor's 5 m at 1 m/s).
            while !on(&sim) && sim.time() < 60.0 {
                sim.step();
            }
            assert!(sim.control.cycle_segment().is_some() && on(&sim), "{}", entry.id);
        }
    });
}

/// With input shaping the setpoint arrives one period of the shaper after the plan. The dwell (and with it
/// the process force) and the gripper wait for the setpoint: while the cycle dwells and whenever the payload
/// switches, the setpoint is on the target. They used to start with the plan, 40 ms early at 25 Hz, with
/// the setpoint still half a millimetre away. Where the shaper follows the pose, the gripper closing lowers the
/// resonance (the delta's from 41.5 to 27.2 Hz); the period stays as it was while the plan stands still, else
/// the longer one reached back into the lift and took the setpoint 0.1 mm off the target.
#[test]
fn with_input_shaping_a_dwell_starts_when_the_setpoint_has_arrived() {
    on_every_machine(|entry| {
        for follows in [false, true] {
            let cfg =
                config(entry, &["effects.input_shaping = true", &format!("effects.shaper_follows_pose = {follows}")]);
            let mut sim = Sim::new(entry, &cfg).unwrap();
            sim.command(Command::StartCycle).unwrap();
            let on_target = |s: &Sim| {
                s.control.set_pos.iter().zip(s.control.planned_pos()).all(|(set, plan)| (set - plan).abs() < 1e-6)
            };
            let (mut dwells, mut switches, mut attached, mut dwelling) = (0, 0, sim.control.payload_attached, false);
            while sim.control.cycle_passes() < 3 {
                sim.step();
                let now = sim.control.dwell_progress().is_some();
                if now || sim.control.payload_attached != attached {
                    assert!(
                        on_target(&sim),
                        "{} at {} s: setpoint {:?}, plan {:?}",
                        entry.id,
                        sim.time(),
                        sim.control.set_pos,
                        sim.control.planned_pos()
                    );
                }
                dwells += (now && !dwelling) as usize;
                switches += (sim.control.payload_attached != attached) as usize;
                (attached, dwelling) = (sim.control.payload_attached, now);
                // Against a hang: two passes of a stacker crane's double cycle take 70 s.
                assert!(sim.time() < 120.0, "{}: the cycle does not go on", entry.id);
            }
            let actions = if NO_GRIPPER.contains(&entry.id) { switches == 0 } else { switches >= 3 };
            assert!(dwells >= 4 && actions, "{}: {dwells} dwells, {switches} gripper actions", entry.id);
        }
    });
}

/// A cycle of a single segment is analysed like any other: go there once, then dwell there every pass, so
/// one pass lasts the dwell. The segment index never changes in such a cycle, and the analysis that
/// waited for it to change ran into its 600 s timeout.
#[test]
fn a_cycle_of_one_segment_is_analysed() {
    for entry in MACHINES {
        let text = entry.default_config;
        // At the start of a line: a comment may name the table.
        let first = text
            .find(
                "
[[cycle.segment]]",
            )
            .unwrap();
        let second = first
            + 1
            + text[first + 1..]
                .find(
                    "
[[cycle.segment]]",
                )
                .unwrap();
        let mut cfg = Config::parse(&text[..second]).unwrap();
        // A pass of one segment is its dwell: 0.1 s where the machine only passes through its first place.
        let mut segments = cfg.array("cycle.segment").unwrap().clone();
        let dwell = segments[0]["dwell_s"].as_float().unwrap();
        let dwell = if dwell > 0.0 { dwell } else { 0.1 };
        segments[0]["dwell_s"] = dwell.into();
        cfg.set("cycle.segment", segments.into()).unwrap();
        // The stacker crane's shaper would run out behind the setpoint first.
        cfg.set_text("effects.input_shaping = false").unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let load = sim_components::analysis::analyse_cycle(&mut sim).unwrap();
        assert!(
            dwell > 0.0 && (load.duration - dwell).abs() < 2.1e-3 && sim.time() < 10.0,
            "{}: a pass of {} s, analysed after {} s",
            entry.id,
            load.duration,
            sim.time()
        );
    }
}

/// Switching between the rigid and the elastic model while an axis moves carries the motion over: the tool
/// has the speed it had, the drives go on without running into their torque limit, and the tool stays with
/// its setpoint. The new model used to start at rest under a setpoint that went on moving.
#[test]
fn switching_the_model_at_speed_carries_the_motion_over() {
    // The model `elastic` at its cruise: the sim, its config and the switch's key.
    let cruise = |entry: &'static MachineEntry, elastic: bool| {
        let switch = model_switch(&entry.config());
        // 50 ms before the switch and 200 ms after it, all in the cruise (with 50 ms to spare): on the D2 at its
        // 3 m/s the braking at the end of its short cruise fell into them, 8.6 N m with no switch at all.
        // Without the process force (the press's), a load on the move that comes and goes beside the switch.
        let process = if entry.config().bool("effects.process_force").is_ok() { "false" } else { "" };
        let mut edits = vec![format!("{switch} = {elastic}")];
        edits.extend((!process.is_empty()).then(|| format!("effects.process_force = {process}")));
        let edits: Vec<&str> = edits.iter().map(String::as_str).collect();
        let cfg = cruising(entry, config(entry, &edits), 0.3);
        let mut sim = Sim::new(entry, &cfg).unwrap();
        to_low_end(&mut sim);
        sim.command(Command::MoveTo(long_move(&sim))).unwrap();
        let max_vel = sim.machine.axes()[0].max_vel;
        while sim.control.set_vel[0] < max_vel - 1e-9 {
            sim.step();
        }
        (sim, cfg, switch)
    };
    let lag = |s: &Sim| {
        let n = s.machine.axes().len();
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        s.machine.tool_state(&s.state, &mut pos, &mut vel);
        (pos[0] - s.control.set_pos[0]).abs()
    };
    for entry in MACHINES {
        for elastic in [true, false] {
            let (mut sim, cfg, switch) = cruise(entry, elastic);
            let axes = sim.machine.axes().to_vec();
            let tool = |s: &Sim| {
                let (mut pos, mut vel) = (vec![0.0; axes.len()], vec![0.0; axes.len()]);
                s.machine.tool_state(&s.state, &mut pos, &mut vel);
                (pos, vel)
            };
            // At this speed the tool is behind its setpoint by up to what it travels in a profile cycle.
            let mut behind = 0f64;
            sim.run(0.05, |s| behind = behind.max((tool(s).0[0] - s.control.set_pos[0]).abs()));
            // Each drive's own peak torque: the crane's hoist (24 N m) holds its 265 kg with 5.2 N m, half the travels'
            // 10 N m of the shared table.
            let peak: Vec<f64> = sim
                .machine
                .motors()
                .iter()
                .map(|m| {
                    let own = sim_components::catalog::motor_config(&cfg, m.id).unwrap();
                    own.f64("drive.peak_torque_nm").unwrap()
                })
                .collect();
            let before = tool(&sim);
            let quiet = sim.control.drives.iter().map(|d| d.torque_command.abs()).fold(0.0, f64::max);
            let mut other = cfg.clone();
            other.set_text(&format!("{switch} = {}", !elastic)).unwrap();
            let motors = |s: &Sim| {
                let n = s.machine.motors().len();
                let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
                s.machine.motor_state(&s.state, &mut pos, &mut vel);
                pos
            };
            let rotors = motors(&sim);
            sim.reconfigure(entry, &other).unwrap();
            // The motors of the elastic model stand ahead of the rigid one's by their gears' twist under the load (the
            // palletiser's lift: 2.5 N m x 160 x 0.8 / 2e5 N m/rad = 1.6 mrad at the arm, 0.26 rad at the motor), and the
            // profile's next setpoint, the same for both models, puts that step into the following error. The drive's
            // answer is the velocity loop's gain times Kv times the step, here 0.35 x 50 x 0.26 = 4.5 N m on the 2.5 it
            // held: a kick of the model change, not of the motion carried over.
            let kick: Vec<f64> = motors(&sim)
                .iter()
                .zip(&rotors)
                .zip(sim.machine.motors())
                .map(|((after, before), m)| {
                    let own = sim_components::catalog::motor_config(&other, m.id).unwrap();
                    let gain = own.f64("drive.velocity_kp_nm_s_rad").unwrap() * own.f64("drive.kv_1_s").unwrap();
                    gain * (after - before).abs()
                })
                .collect();
            let after = tool(&sim);
            // To the last digits: the hexapod's forward kinematics is a Newton iteration to 1e-13 m of leg length, and its
            // speeds pass through J^-1 at the new state, up to 1.7e-11 m/s (or rad/s) apart at 0.2 m/s. The rotary hexapod's
            // Newton leaves the most, as a share of the speed 5.0e-10 on Windows and 1.3e-9 on Linux (22 December 2026),
            // the poses within 4e-16.
            let fastest = before.1.iter().fold(0f64, |m, v| m.max(v.abs()));
            for i in 0..axes.len() {
                assert!(
                    (after.0[i] - before.0[i]).abs() < 1e-12
                        && (after.1[i] - before.1[i]).abs() < 1e-12 + 5e-9 * fastest,
                    "{}: {before:?} to {after:?}",
                    entry.id
                );
            }
            assert!(before.1[0] > 0.95 * axes[0].max_vel);
            let (mut torque, mut off) = (0f64, 0f64);
            sim.run(0.2, |s| {
                // Beyond the kick, as a share of the drive's own peak.
                let over = s.control.drives.iter().zip(&kick).zip(&peak);
                torque = over.map(|((d, kick), peak)| (d.torque_command.abs() - kick) / peak).fold(torque, f64::max);
                off = off.max((tool(s).0[0] - s.control.set_pos[0]).abs());
            });
            // The lag the new model has of its own, where it grows in those 200 ms: the slider-crank's elastic crank,
            // twisted by the speed term of J(theta), lags by 8.126 mrad there with no switch at all (7.846 rigid).
            if off >= behind + 2e-4 {
                let mut own = cruise(entry, !elastic).0;
                own.run(0.05, |_| {});
                own.run(0.2, |s| behind = behind.max(lag(s)));
            }
            assert!(
                torque < 0.5 && off < behind + 2e-4,
                "{}, from elastic {elastic}: {torque} of a drive's peak beyond the kick {kick:?} N m (before {quiet} N m, peaks {peak:?} N m), {off} m off the setpoint (before {behind} m)",
                entry.id
            );
        }
    }
}

/// A shared DC link on a whole machine: over a cycle every drive reports the same DC link voltage and the
/// same resistor power at every moment, and the highest voltage is no higher than the highest of the
/// separate links, because one motor's braking feeds another's driving. Machines with one drive are left out.
#[test]
fn a_shared_dc_link_is_one_voltage_for_all_drives_of_a_machine() {
    for entry in MACHINES {
        let peaks = |shared: bool| {
            let mut cfg = entry.config();
            cfg.set_text(&format!("effects.shared_dc_link = {shared}")).unwrap();
            let mut sim = Sim::new(entry, &cfg).unwrap();
            sim.command(Command::StartCycle).unwrap();
            let (mut peak, mut apart) = (0f64, 0f64);
            sim.run(4.0, |s| {
                let drives = &s.control.drives;
                peak = drives.iter().map(|d| d.dc_voltage).fold(peak, f64::max);
                apart = drives
                    .iter()
                    .map(|d| {
                        (d.dc_voltage - drives[0].dc_voltage)
                            .abs()
                            .max((d.resistor_power - drives[0].resistor_power).abs())
                    })
                    .fold(apart, f64::max);
            });
            (peak, apart, sim.control.drives.len())
        };
        let ((separate, apart, drives), (shared, together, _)) = (peaks(false), peaks(true));
        if drives < 2 {
            continue;
        }
        let bus = entry.config().f64("drive.bus_voltage_v").unwrap();
        // 1 V on the 540 V of a mains drive, as much of a lower one (48 V: 0.09 V; a planar motor's links part by 0.23 V).
        assert!(
            apart > bus / 540.0 && together == 0.0,
            "{}: links {apart} V apart when separate, {together} when shared",
            entry.id
        );
        assert!(
            shared > bus && shared <= separate,
            "{}: {shared} V shared, {separate} V separate, bus {bus} V",
            entry.id
        );
        println!("{}: highest DC link voltage {separate} V separate, {shared} V shared", entry.id);
    }
}

/// The configs whose velocity loops are checked: every registered machine's default config, and the others named here.
fn shipped_configs() -> Vec<(String, Config, &'static MachineEntry)> {
    let mut configs: Vec<(String, Config, &'static MachineEntry)> =
        MACHINES.iter().map(|e| (e.id.to_string(), e.config(), *e)).collect();
    let exct = &machine_t_gantry::ENTRY;
    configs.push((
        "EXCT-30".into(),
        sim_components::load_config(exct, machine_t_gantry::EXCT_30_CONFIG).unwrap(),
        exct,
    ));
    // The T-gantry's conveyor example: the default's mechanics from another start pose.
    let conveyor = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../machine-t-gantry/conveyor.toml"));
    configs.push(("t-gantry-conveyor".into(), sim_components::load_config(exct, &conveyor.unwrap()).unwrap(), exct));
    // The arms of five and seven joints: the URDF arm's drives on other joints and poses, and two real arms' own.
    let arm = &machine_joint_kit::URDF_ARM;
    for (name, text) in [
        ("arm5-tool", machine_joint_kit::ARM5_TOOL_CONFIG),
        ("arm7-tool", machine_joint_kit::ARM7_TOOL_CONFIG),
        ("franka-fr3", machine_joint_kit::FR3_CONFIG),
        ("kuka-iiwa14", machine_joint_kit::IIWA14_CONFIG),
    ] {
        configs.push((name.into(), sim_components::load_config(arm, text).unwrap(), arm));
    }
    configs
}

/// The shipped configs named keep their velocity loops' stability margins, with friction as configured and with motor
/// and guide friction off (in a cruise friction adds no damping to the loop): as configured, and with `across` also over
/// the whole range of their `[bounds]` (each value at its low and at its high bound). All were tuned for at least 35
/// degrees and 6 dB (measured at least 37.8 degrees and 7.3 dB on the default configs, 38.6 degrees and 8.3 dB on the
/// EXCT-30 at 0.45 N m s/rad). Every measurement has to be valid and the loop stable (`LoopMargins::stable`). `across`
/// sweeps the bounds in the pass with friction as configured (`Some(true)`) or the one without (`Some(false)`).
fn loops_keep_their_margins(names: &[&str], across: Option<bool>) {
    use sim_components::analysis::{bounds, judged_loop_margins};
    let configs: Vec<_> = shipped_configs().into_iter().filter(|(name, ..)| names.contains(&name.as_str())).collect();
    assert_eq!(configs.len(), names.len(), "{names:?}");
    let (phase, gain) = (35.0, 6.0);
    let passes = configs.iter().flat_map(|(name, cfg, entry)| {
        // As configured, friction on, a registered machine's loops are judged to the same 35 degrees and 6 dB by sim-cli's
        // `step_bode_and_tuning_write_csv_for_every_machine` (its `margins`): not again here, but across the bounds.
        let frictions = match across {
            Some(friction) => vec![friction],
            None if name.as_str() != entry.id => vec![true, false],
            None => vec![false],
        };
        frictions.into_iter().map(move |friction| {
            // Motor friction, and the guides', the joints', the winches' or the dancer's (whichever the machine has).
            let other = [
                "effects.guide_friction",
                "effects.joint_friction",
                "effects.winch_friction",
                "effects.dancer_friction",
            ]
            .into_iter()
            .find(|key| cfg.bool(key).is_ok())
            .unwrap();
            let cfg =
                config_of(cfg, &[&format!("effects.motor_friction = {friction}"), &format!("{other} = {friction}")]);
            // With friction off, the friction values act on nothing: their runs gave the margins of the config as it is
            // to the bit (13 November 2026, on all four configs), so they are left out there. Not with the cable chain on:
            // its drag takes the guide's Stribeck speed (`friction_x.stribeck_m_s`) whether guide friction is on or not.
            let skip = !friction && !cfg.bool("effects.cable_chain").unwrap_or(false);
            let mut bounded = if across.is_some() { bounds(&cfg).unwrap() } else { Vec::new() };
            bounded.retain(|(path, ..)| {
                !skip
                    || !["friction_", "motor.friction_", "joint.friction_", "winch.friction_"]
                        .iter()
                        .any(|start| path.starts_with(start))
            });
            (name, friction, cfg, *entry, bounded)
        })
    });
    // All passes at once: each spreads its runs over every core, and one waiting for its last run leaves the cores to
    // the others instead of idle (the 24 passes, one after the other, ended 24 times on one run).
    std::thread::scope(|scope| {
        let workers: Vec<_> = passes
            .map(|(name, friction, cfg, entry, bounded)| {
                scope.spawn(move || (name, friction, judged_loop_margins(entry, &cfg, &bounded).unwrap()))
            })
            .collect();
        // Every violation, not the first alone: a sweep takes minutes.
        let mut broken = Vec::new();
        for (name, friction, runs) in workers.into_iter().map(|w| w.join().unwrap()) {
            for (run, margins) in runs {
                for (k, m) in margins.iter().enumerate() {
                    if !(m.stable() && m.phase_margin_deg >= phase && m.gain_margin_db >= gain) {
                        broken.push(format!(
                            "{name}, friction {friction}, run '{run}', motor {k}: {:.2} deg, {:.2} dB: {m:?}",
                            m.phase_margin_deg, m.gain_margin_db
                        ));
                    }
                }
            }
        }
        assert!(broken.is_empty(), "{} below {phase} deg or {gain} dB:\n{}", broken.len(), broken.join("\n"));
    });
}

/// `velocity_loop_margins` measures the few points its estimate of the response says a margin is read between; the margins
/// are those of the whole response (`velocity_loop_responses`). Where both read a margin between the same two points it is
/// the same to the bit; within 1 degree and 0.1 dB where one of them split those further. `cfg` as configured and with
/// each of `bounds`.
fn a_few_points_give_the_margins_of_all(entry: &MachineEntry, cfg: Config, bounds: &[(String, f64, f64)]) {
    use sim_components::analysis::{Progress, judged_loop_margins, loop_margins, velocity_loop_responses};
    let runs = judged_loop_margins(entry, &cfg, bounds).unwrap();
    // Compare the same physical cases. Equal endpoints denote one run. Counting two took
    // the preceding cycle pose instead, sometimes with the payload released.
    let mut configs = vec![cfg.clone()];
    let mut found = vec![&runs[0]];
    assert!(runs[0].0.is_empty());
    for (path, low, high) in bounds {
        for value in std::iter::once(low).chain((high != low).then_some(high)) {
            let name = format!("{path}={value:?}");
            let mut matching = runs.iter().filter(|(run, _)| run == &name);
            found.push(matching.next().unwrap_or_else(|| panic!("missing margin case {name}")));
            assert!(matching.next().is_none(), "duplicate margin case {name}");
            configs.push(config_of(&cfg, &[format!("{path} = {value:?}")]));
        }
    }
    let whole = velocity_loop_responses(entry, &configs, &Progress::default()).unwrap();
    assert_eq!(found.len(), whole.len());
    for ((run, found), whole) in found.into_iter().zip(&whole) {
        assert_eq!(found.len(), whole.len());
        for (motor, (m, points)) in found.iter().zip(whole).enumerate() {
            let w = loop_margins(points);
            assert!(
                m.valid
                    && (m.phase_margin_deg - w.phase_margin_deg).abs() < 1.0
                    && (m.gain_margin_db - w.gain_margin_db).abs() < 0.1
                    && (m.crossover_hz / w.crossover_hz - 1.0).abs() < 0.01,
                "{}, '{run}', motor {motor}: {m:?} against {w:?}",
                entry.id
            );
        }
    }
}

const FRICTIONLESS: [&str; 2] = ["effects.motor_friction = false", "effects.guide_friction = false"];

/// With friction, which makes the estimate a poor one.
#[test]
fn a_few_points_give_the_margins_of_the_belt_axis() {
    let axis = sim_machines::find("single-axis").unwrap();
    a_few_points_give_the_margins_of_all(axis, axis.config(), &[("belt.damping_n_s_m".into(), 50.0, 400.0)]);
}

/// At a gain so low that the loop crosses over at some 4 Hz, below the band: at the bounds the search goes on down by what
/// it found in the config as it is.
#[test]
fn a_few_points_give_the_margins_of_a_loop_that_crosses_over_below_the_band() {
    let axis = sim_machines::find("single-axis").unwrap();
    let slow = ["drive.velocity_kp_nm_s_rad = 0.003", "drive.velocity_tn_s = 0.2", "drive.kv_1_s = 3.0"];
    let cfg = config_of(&config_of(&machine_single_axis::hand_config(), &FRICTIONLESS), &slow);
    a_few_points_give_the_margins_of_all(axis, cfg, &[("belt.damping_n_s_m".into(), 50.0, 400.0)]);
}

/// The D3's motors 2 and 3 cross over at 16.9 Hz (56.1 degrees) and at 288 Hz (49.8), where the estimate is 12 degrees off.
#[test]
fn a_few_points_give_the_margins_of_the_delta_that_crosses_over_twice() {
    let delta = sim_machines::find("delta-d3").unwrap();
    let cfg = config_of(&delta.config(), &["effects.motor_friction = false", "effects.joint_friction = false"]);
    a_few_points_give_the_margins_of_all(delta, cfg, &[]);
}

/// With the tool's flexure at its softest the gantry's loop crosses over once more in a narrow peak, at 201.6 Hz (46.2
/// degrees, 49.3 at the crossover before it), which only the points at the modes of the config as it is find.
#[test]
fn a_few_points_give_the_margins_of_the_gantry_with_a_soft_tool() {
    let gantry = sim_machines::find("t-gantry").unwrap();
    let cfg = config_of(&gantry.config(), &["effects.motor_friction = false", "effects.guide_friction = false"]);
    a_few_points_give_the_margins_of_all(gantry, cfg, &[("tool_flex.lateral_stiffness_n_m".into(), 1.0e7, 1.0e7)]);
}

/// With its gear at its softest and a gain of 0.25 the press's loop crosses over twice, at 89.8 Hz (55.0 degrees) and at
/// 228.5 Hz (45.1), where the config as it is does once: an estimate corrected by that one's error missed the second.
#[test]
fn a_few_points_give_the_margins_of_the_press_with_its_gear_at_its_softest() {
    let press = sim_machines::find("toggle-press").unwrap();
    let edits =
        ["effects.motor_friction = false", "effects.joint_friction = false", "drive.velocity_kp_nm_s_rad = 0.25"];
    let cfg = config_of(&press.config(), &edits);
    a_few_points_give_the_margins_of_all(press, cfg, &[("gearbox.stiffness_nm_rad".into(), 25000.0, 25000.0)]);
}

/// Without friction the loop is all but linear, with a resonance beside each crossing.
#[test]
fn a_few_points_give_the_margins_of_the_gantry_at_a_pose_of_its_cycle() {
    let gantry = sim_machines::find("t-gantry").unwrap();
    let pose = sim_components::analysis::margin_poses(&gantry.config()).unwrap().swap_remove(1);
    let cfg = config_of(&config_of(&gantry.config(), &FRICTIONLESS), &[format!("start.pose = {pose:?}")]);
    a_few_points_give_the_margins_of_all(gantry, cfg, &[]);
}

/// Each motor's loop is measured with a tenth of its own rated torque (`loop_amplitude`): the palletiser's motor 1 (a
/// 1FK2106-4AF, 8.6 N m) with 0.86 N m and the arm on a track's motor 5 (a 1FK2104-5AF, 2.4 N m) with 0.24 N m, not a
/// tenth of the shared drive's 4.6 N m. And the crane's hoist is measured with the gearbox efficiency's fade taken out
/// (at standstill it damped the small signal so that no gain crossover showed: "NaN, inf, 34.84 dB"). With the old
/// amplitude, a tenth of the shared drive.rated_torque_nm 3.2 N m, it gives what the audit measured with the efficiency
/// off: 48.5 Hz, 83.1 degrees, 21.31 dB (run: 48.504 Hz, 83.07 degrees, 21.305 dB). With its own, a tenth of the hoist's
/// 6.6 N m, the larger test torque breaks the motor's friction more and so damps the loop less: 50.43 Hz, 73.73 degrees,
/// 20.98 dB (run, 16 November 2026), what `velocity_loop_margins` reports. Since 17 November the crane's Kv is 10 1/s for
/// 30 (its position loop inside the travels' velocity loops of some 5 Hz, tuned for the elastic drives), which lags the
/// hoist's loop less at its crossover: 48.44 Hz, 87.48 degrees, 21.273 dB, and with its own amplitude 50.5 Hz, 77.6
/// degrees, 20.95 dB. Since 24 December 2026, with the hoist motor's own winding (1FK2105-6AF) and the current loop on it:
/// 48.72 Hz, 88.16 degrees, 21.164 dB, and 50.97 Hz, 78.23 degrees, 20.824 dB.
#[test]
fn each_loop_is_measured_at_its_own_amplitude_and_the_hoist_without_the_efficiency_fade() {
    use sim_components::analysis::{
        loop_amplitude, loop_frequencies, loop_margins, velocity_loop_margins, velocity_loop_response,
    };
    for (id, motor, amplitude) in
        [("palletiser", "1", 0.86), ("arm-on-track", "5", 0.24), ("overhead-crane", "hoist", 0.66)]
    {
        let entry = sim_machines::find(id).unwrap();
        let found = loop_amplitude(entry, &sim_core::testkit::by_hand(hand::config(entry)), motor).unwrap();
        assert!((found - amplitude).abs() < 1e-9, "{id} motor {motor}: {found} N m");
    }
    let entry = sim_machines::find("overhead-crane").unwrap();
    let cfg = sim_core::testkit::by_hand(hand::config(entry));
    let near = |m: &sim_components::analysis::LoopMargins, hz: f64, deg: f64, db: f64| {
        assert!(
            m.stable()
                && (m.crossover_hz - hz).abs() < 0.05
                && (m.phase_margin_deg - deg).abs() < 0.1
                && (m.gain_margin_db - db).abs() < 0.02,
            "{m:?}"
        );
    };
    let old = loop_margins(&velocity_loop_response(entry, &cfg, 2, &loop_frequencies(&cfg).unwrap(), 0.32).unwrap());
    near(&old, 48.72, 88.16, 21.164);
    let margins = &velocity_loop_margins(entry, &cfg, &[]).unwrap()[0].1;
    near(margins.last().unwrap(), 50.97, 78.23, 20.824);
}

/// The loop is measured without the encoder's rounding (`Controller::unrounded_encoders`): the linear motor axis's 30 N
/// test force swings its 13 kg less than one 1 um count above some 240 Hz, and with the rounding its gain margin (read
/// near 1.4 kHz) was 24.03 dB, 35.07 dB with the force ripple off, as the carriage stood in its count. Without it both
/// lie within 0.2 dB of the loop with counts 1e5 times finer, the speed still their difference per cycle (run, 25
/// November 2026: 22.10 dB all three). An ideal encoder, the true speed without the difference's half-cycle lag, would
/// read all three alike too, but 15.2 dB: hence the figure. Those at the velocity gain of 8000 N s/m; at the shipped
/// 6500 since 26 November the margin was 20 log10(8000 / 6500) = 1.80 dB more, 23.90 dB (run: 23.8998). Since 24
/// December 2026 the motor is one maker's, its current loop 0.25 ms fast for 0.625 (Kp = L / T): 15.83 dB.
#[test]
fn the_loop_margins_do_not_read_the_encoder_counts() {
    use sim_components::analysis::velocity_loop_margins;
    let entry = sim_machines::find("linear-motor-axis").unwrap();
    let margin =
        |edit: &[&str]| velocity_loop_margins(entry, &config(entry, edit), &[]).unwrap()[0].1[0].gain_margin_db;
    let fine = margin(&["drive.encoder_counts_per_rev = 6.2831853e11"]);
    assert!((fine - 15.83).abs() < 0.02, "{fine} dB");
    for edit in [&[][..], &["effects.torque_ripple = false"]] {
        let found = margin(edit);
        assert!((found - fine).abs() < 0.2, "{edit:?}: {found} dB against {fine} dB with the finer counts");
    }
}

/// The shipped velocity loops keep their margins across the bounds (`loops_keep_their_margins`), a module per config
/// with a test per pass, friction as configured and friction off. Since 22 December 2026 only the points that decide a
/// margin are measured (`sim_components::loop_search`): the SCARA's bounds without friction, 4900 s of processor time
/// before, take a small fraction of it. The default filter of `.config/nextest.toml` leaves them out; CI runs them one at
/// a time after the other tests.
mod across_the_bounds {
    macro_rules! swept {
        ($($test:ident: $name:literal),* $(,)?) => {
            /// The configs swept here, in the order of `shipped_configs`.
            pub const SWEPT: &[&str] = &[$($name),*];
            $(
                mod $test {
                    // Not over the bounds, so the default filter keeps it.
                    #[test]
                    fn as_configured() {
                        super::super::loops_keep_their_margins(&[$name], None);
                    }
                    #[test]
                    fn with_friction() {
                        super::super::loops_keep_their_margins(&[$name], Some(true));
                    }
                    #[test]
                    fn without_friction() {
                        super::super::loops_keep_their_margins(&[$name], Some(false));
                    }
                }
            )*
        };
    }
    swept!(
        t_gantry: "t-gantry",
        single_axis: "single-axis",
        delta_d3: "delta-d3",
        delta_d2: "delta-d2",
        parallel_scara: "parallel-scara",
        delta_linear: "delta-linear",
        delta_d4: "delta-d4",
        delta_h4: "delta-h4",
        screw_axis: "screw-axis",
        rack_axis: "rack-axis",
        linear_motor_axis: "linear-motor-axis",
        rotary_table: "rotary-table",
        urdf_arm: "urdf-arm",
        scara: "scara",
        slider_crank: "slider-crank",
        rotary_knife: "rotary-knife",
        flying_saw: "flying-saw",
        palletiser: "palletiser",
        hexapod: "hexapod",
        cable_planar: "cable-planar",
        cable_spatial: "cable-spatial" ,
        disc_cam: "disc-cam",
        tripod: "tripod",
        wafer_handler: "wafer-handler",
        toggle_press: "toggle-press",
        arm_on_track: "arm-on-track",
        winder: "winder",
        hexapod_rotary: "hexapod-rotary",
        geneva_drive: "geneva-drive",
        cam_indexer: "cam-indexer",
        mover_track: "mover-track",
        overhead_crane: "overhead-crane",
        toggle_press_screw: "toggle-press-screw",
        dual_scara: "dual-scara",
        stacker_crane: "stacker-crane",
        belt_conveyor: "belt-conveyor",
        planar_motor: "planar-motor",
        exct_30: "EXCT-30",
        t_gantry_conveyor: "t-gantry-conveyor",
        arm5_tool: "arm5-tool",
        arm7_tool: "arm7-tool",
        franka_fr3: "franka-fr3",
        kuka_iiwa14: "kuka-iiwa14",
    );
}

/// A machine registered later gets its sweep across the bounds too: `across_the_bounds` names every shipped config.
#[test]
fn every_shipped_config_is_swept_across_its_bounds() {
    assert_eq!(shipped_configs().iter().map(|(name, ..)| name.as_str()).collect::<Vec<_>>(), across_the_bounds::SWEPT);
}

fn config_of(cfg: &Config, edit: &[impl AsRef<str>]) -> Config {
    let mut cfg = cfg.clone();
    for e in edit {
        cfg.set_text(e.as_ref()).unwrap();
    }
    cfg
}

/// The time-optimal plan and its deviation refuse the same paths: with a torque reserve of 0.1 % of the curve, where a
/// motor holds the load against gravity it has no torque left for the path, and the plan was refused with
/// `error-path-torque` while the deviation was reported for it all the same.
#[test]
fn the_time_optimal_deviation_refuses_what_the_plan_refuses() {
    let mut refused = 0;
    for entry in MACHINES {
        let sim =
            Sim::new(entry, &config(entry, &["profile.torque_reserve = 0.001", "profile.path_tolerance_m = 1e-4"]))
                .unwrap();
        let middle: Vec<f64> = sim.machine.axes().iter().map(|a| 0.5 * (a.min + a.max)).collect();
        let pieces = [sim_components::path::Piece::Line(middle)];
        let (plan, deviation) =
            (sim.plan_path(&pieces, true).err().map(|e| e.key), sim.path_deviation(&pieces, true).err().map(|e| e.key));
        assert_eq!(plan, deviation, "{}", entry.id);
        refused += (plan == Some("error-path-torque")) as usize;
    }
    assert!(refused > 0, "no machine refused the path");
}

/// The single axis's motor inertia by hand: the 4 kg carriage, the pulley's 1e-4 kg m^2 and the rotor's 3e-5 kg m^2 (with
/// no gearbox inertia) through the 20 mm pulley and the ratio 5: 4 * 0.02^2 / 25 + 1e-4 / 25 + 3e-5 = 9.8e-5 kg m^2,
/// 6.125 kg at the carriage; the belt, 0.1 kg/m * (4 * 0.15 m + 2 * 1 m) = 0.26 kg, adds 0.26 * 0.02^2 / 25 = 4.16e-6
/// kg m^2, and the 2 kg payload 2 * 0.02^2 / 25 = 3.2e-5. With the constant-inertia model the
/// torque feedforward is that times the motor's acceleration setpoint, 250 rad per metre of the carriage's.
#[test]
fn the_constant_inertia_feedforward_is_j_times_the_motor_acceleration() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = config(
        entry,
        &[&machine_single_axis::HAND_VALUES[..], &["drive.torque_feedforward_model = \"inertia\""]].concat(),
    );
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let j = sim_components::control::rigid_inertias(sim.machine.as_ref(), &cfg.f64s("start.pose").unwrap())[0];
    let carried = if sim.control.payload_attached { 3.2e-5 } else { 0.0 };
    assert!((j - (9.8e-5 + 4.16e-6 + carried)).abs() < 1e-9, "J = {j} kg m^2");
    sim.command(Command::MoveTo(long_move(&sim))).unwrap();
    let mut seen = 0f64;
    sim.run(0.3, |s| {
        let d = &s.control.drives[0];
        assert!((d.torque_ff - j * 250.0 * s.control.set_acc[0]).abs() < 1e-6 * j * 250.0 * 50.0, "{}", d.torque_ff);
        seen = seen.max(d.torque_ff.abs());
    });
    assert!(seen > j * 250.0, "the move accelerates: {seen} N m");
}

/// A load-side scale of 0.1 mm on the single axis: the position loop measures the carriage in whole steps of it, at the
/// motor 250 rad/m * round(x / 0.1 mm) * 0.1 mm, not the motor encoder. Checked at every position cycle of a move against
/// the carriage's position at the start of the step in which the loop ran; the belt stretches between the two.
#[test]
fn a_load_side_encoder_measures_the_following_error_at_the_load() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = config(
        entry,
        &[&machine_single_axis::HAND_VALUES[..], &["effects.load_encoder = true", "drive.load_encoder_step = 1.0e-4"]]
            .concat(),
    );
    let n_position = (cfg.f64("drive.position_cycle_s").unwrap() / cfg.f64("sim.dt_s").unwrap()).round() as u64;
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::MoveTo(long_move(&sim))).unwrap();
    let (mut checked, mut stretch) = (0, 0f64);
    let (mut x, mut v, mut angle, mut speed) = (vec![0.0], vec![0.0], vec![0.0], vec![0.0]);
    while sim.time() < 0.3 {
        let due = sim.step.is_multiple_of(n_position);
        sim.machine.tool_state(&sim.state, &mut x, &mut v);
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        sim.step();
        if due {
            let d = &sim.control.drives[0];
            let at_load = 250.0 * (x[0] / 1e-4).round() * 1e-4;
            assert!((d.following_error - (d.position_setpoint - at_load)).abs() < 1e-9, "{} rad", d.following_error);
            stretch = stretch.max((angle[0] - 250.0 * x[0]).abs());
            checked += 1;
        }
    }
    assert!(checked > 250 && stretch > 1e-3, "{checked} cycles, {stretch} rad between motor and load");
}

/// With encoder noise, the position loop and the velocity loop of one base step use one sample: the position the
/// position loop measured, setpoint less following error, is the encoder's reading the velocity loop took.
#[test]
fn both_loops_read_one_encoder_sample_per_step() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = config(entry, &["effects.sensor_noise = true"]);
    let n_position = (cfg.f64("drive.position_cycle_s").unwrap() / cfg.f64("sim.dt_s").unwrap()).round() as u64;
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::MoveTo(long_move(&sim))).unwrap();
    let mut checked = 0;
    while sim.time() < 0.1 {
        let due = sim.step.is_multiple_of(n_position);
        sim.step();
        let d = &sim.control.drives[0];
        if due {
            assert_eq!(d.position_setpoint - d.following_error, d.encoder());
            checked += 1;
        }
    }
    assert!(checked >= 100);
}

/// The single axis's cycle with a profile cycle (IPO) of 4 ms instead of 1 ms. With the setpoint held for the cycle its
/// steps of v T (1 m/s: 4 mm) reach the torque through Kv: twice the peak torque (2.06x measured on 14 November 2026).
/// With fine interpolation the peak stays within 5 % of the 1 ms one (2.2 % measured), and the path error of the
/// analysis, measured against the plan of the moment, within 1.5x (1.13x measured), not the setpoint's way of a cycle.
#[test]
fn a_long_profile_cycle_with_fine_interpolation_keeps_the_peak_torque() {
    use sim_components::analysis::analyse_cycle_with;
    let entry = sim_machines::find("single-axis").unwrap();
    let run = |edit: &[&str]| {
        let mut all = vec!["effects.thermal_warm_start = false"];
        all.extend_from_slice(edit);
        analyse_cycle_with(&mut Sim::new(entry, &config(entry, &all)).unwrap(), false).unwrap()
    };
    let slow = ["profile.cycle_s = 4.0e-3", "profile.setpoint_interval_s = 12.0e-3"];
    let (base, fine, held) = (run(&[]), run(&slow), run(&[slow[0], slow[1], "effects.fine_interpolation = false"]));
    let peak = |c: &sim_components::analysis::CycleLoad| c.motors[0].peak_torque;
    assert!((peak(&fine) / peak(&base) - 1.0).abs() < 0.05, "{} N m against {} N m", peak(&fine), peak(&base));
    assert!(peak(&held) > 1.5 * peak(&base), "held: {} N m", peak(&held));
    assert!(
        fine.path_error_peak < 1.5 * base.path_error_peak,
        "{} m against {} m",
        fine.path_error_peak,
        base.path_error_peak
    );
}

/// On the D3 the motors accelerate while the tool cruises on a line: their acceleration setpoint is the second
/// derivative of the inverse kinematics along the plan, J^-1 a + d(J^-1)/dt v, of which only the second term is left at a
/// constant tool speed. It matches the change of the motors' speed setpoints from one profile cycle to the next (central
/// difference over two cycles); J^-1 a alone would be 0 there.
#[test]
fn the_motor_acceleration_setpoint_has_the_speed_term_of_the_kinematics() {
    let entry = sim_machines::find("delta-d3").unwrap();
    let cfg = entry.config();
    let n_profile = (cfg.f64("profile.cycle_s").unwrap() / cfg.f64("sim.dt_s").unwrap()).round() as u64;
    let period = cfg.f64("profile.cycle_s").unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    to_low_end(&mut sim);
    sim.command(Command::MoveTo(long_move(&sim))).unwrap();
    // Per profile cycle: whether the tool cruised, and motor 0's speed and acceleration setpoints.
    let mut ticks: Vec<(bool, f64, f64)> = Vec::new();
    while sim.control.busy() {
        let due = sim.step.is_multiple_of(n_profile);
        sim.step();
        if due {
            let cruise = sim.control.set_acc.iter().all(|a| a.abs() < 1e-9) && sim.control.set_vel[0].abs() > 0.1;
            ticks.push((cruise, sim.control.drives[0].vel_set, sim.control.drives[0].acc_set));
        }
    }
    let mut checked = 0;
    for w in ticks.windows(3).filter(|w| w.iter().all(|t| t.0)) {
        let by_difference = (w[2].1 - w[0].1) / (2.0 * period);
        assert!(
            (w[1].2 - by_difference).abs() < 0.01 * by_difference.abs() + 1e-3,
            "{} against {by_difference}",
            w[1].2
        );
        checked += usize::from(by_difference.abs() > 0.1);
    }
    assert!(checked > 50, "{checked} cycles of the cruise with the motors accelerating");
}

/// With the shaper following the pose, its period changes along a move, and the shaped position runs at the plan's
/// speed times (1 - the delays' rate) for each copy: the speed and acceleration setpoints are the shaped position's own
/// rates. Checked by differencing the shaped position over two passes (central differences over the profile cycles):
/// the speed within 5e-4 of the top speed (measured at most 1.3e-4; the delayed plan's rates were up to 7e-2 off on
/// the cam indexer, 1.2e-2 on the slider crank), the acceleration within twice what the differencing shows with the
/// period fixed (the plan's own steps in acceleration; measured at most 1.8 times, on the spatial cable robot).
#[test]
fn a_shaper_following_the_pose_gives_the_shaped_positions_own_rates() {
    on_every_machine(|entry| {
        // The largest difference of speed and acceleration from the differenced position, and the top speed.
        let run = |follows: bool| {
            let cfg =
                config(entry, &["effects.input_shaping = true", &format!("effects.shaper_follows_pose = {follows}")]);
            let mut sim = Sim::new(entry, &cfg).unwrap();
            let (dt, cycle) = (cfg.f64("sim.dt_s").unwrap(), cfg.f64("profile.cycle_s").unwrap());
            let n = (cycle / dt).round() as usize;
            sim.command(Command::StartCycle).unwrap();
            let (mut rows, mut step): (Vec<[Vec<f64>; 3]>, usize) = (Vec::new(), 0);
            while sim.control.cycle_passes() < 2 && sim.time() < 30.0 {
                sim.step();
                step += 1;
                if step % n == 0 {
                    rows.push([sim.control.set_pos.clone(), sim.control.set_vel.clone(), sim.control.set_acc.clone()]);
                }
            }
            let mut out = [0.0f64; 3];
            for w in rows.windows(3) {
                for a in 0..w[1][0].len() {
                    let v = (w[2][0][a] - w[0][0][a]) / (2.0 * cycle);
                    let acc = (w[2][0][a] - 2.0 * w[1][0][a] + w[0][0][a]) / (cycle * cycle);
                    out = [
                        out[0].max((v - w[1][1][a]).abs()),
                        out[1].max((acc - w[1][2][a]).abs()),
                        out[2].max(w[1][1][a].abs()),
                    ];
                }
            }
            out
        };
        let ([speed, acc, top], [_, fixed, _]) = (run(true), run(false));
        assert!(speed < 5e-4 * top, "{}: speed {speed} off, top speed {top}", entry.id);
        assert!(acc <= 2.0 * fixed + 1e-9, "{}: acceleration {acc} off, {fixed} with the period fixed", entry.id);
    });
}

/// A cam changed by a reconfigure while it runs: the shaper's copies of the cycles before the change are the plan as it
/// ran then, on the old cam, and those after on the new one. The rotary knife's transition law turned from 3-4-5 into a
/// cycloid 0.3 s into the master's run-up, between two cuts, with a ZVD shaper of half a period 1.5 profile cycles, so
/// that two of its three copies fall between two cycles. The plan as it ran is that of a second simulation at half the
/// profile cycle without the shaper, changed at the same moment: the shaped setpoint at each cycle is 1/4, 1/2 and 1/4
/// of it 0, 1.5 and 3 cycles ago, to rounding, across the change too. A third, on the cycloid from the start, shows that
/// the copies just before the change would be off by more than that on the new cam (which they used to read).
#[test]
fn a_cam_changed_under_way_leaves_the_shaper_the_plan_as_it_ran() {
    let entry = MACHINES.iter().copied().find(|e| e.id == "rotary-knife").unwrap();
    let base = [
        "cam.run = true",
        "drive.position_cycle_s = 0.5e-3",
        "profile.shaper_type = \"zvd\"",
        "profile.shaper_damping = 0.0",
        "profile.shaper_frequency_hz = 333.3333333333333",
        "effects.shaper_follows_pose = false",
    ];
    let cycloid = "knife.transition_law = \"cycloid\"";
    // 0.3 s and 0.35 s in base steps of 62.5 us.
    let (change, end) = (4800, 5600);
    // Per profile cycle the shaped and the planned setpoint of the knife, the law changed after `change` base steps.
    let run = |edit: &[&str], change: Option<u64>| {
        let cfg = config(entry, &[&base[..], edit].concat());
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let n = (cfg.f64("profile.cycle_s").unwrap() / cfg.f64("sim.dt_s").unwrap()).round() as u64;
        sim.command(Command::StartCycle).unwrap();
        let mut rows = Vec::new();
        while sim.step < end {
            if Some(sim.step) == change {
                let mut changed = cfg.clone();
                changed.set_text(cycloid).unwrap();
                sim.reconfigure(entry, &changed).unwrap();
            }
            let due = sim.step.is_multiple_of(n);
            sim.step();
            if due {
                rows.push((sim.control.set_pos[0], sim.control.planned_pos()[0]));
            }
        }
        rows
    };
    let plan_of = |rows: Vec<(f64, f64)>| -> Vec<f64> { rows.iter().map(|row| row.1).collect() };
    let fine = ["profile.cycle_s = 0.5e-3", "effects.input_shaping = false"];
    let shaped = run(&["profile.cycle_s = 1.0e-3", "effects.input_shaping = true"], Some(change));
    let plan = plan_of(run(&fine, Some(change)));
    let new_cam = plan_of(run(&[&fine[..], &[cycloid]].concat(), None));
    let axis = (entry.build)(&entry.config()).unwrap().axes()[0].clone();
    let tolerance = 1e-12 * (axis.max - axis.min);
    // The first cycle on the new cam is the 300th: from there on the plan is the cycloid's, and the copy 1.5 cycles
    // before it differs between the two cams.
    let at = 300;
    assert!((plan[2 * at] - new_cam[2 * at]).abs() <= tolerance);
    let apart = (plan[2 * at - 3] - new_cam[2 * at - 3]).abs();
    assert!(apart > 1e3 * tolerance, "the two cams {apart} rad apart 1.5 cycles before the change");
    let mut worst = 0f64;
    for (k, (set, planned)) in shaped.iter().enumerate().skip(10) {
        assert!((planned - plan[2 * k]).abs() <= tolerance, "cycle {k}: plan {planned} against {}", plan[2 * k]);
        let copies = 0.25 * plan[2 * k] + 0.5 * plan[2 * k - 3] + 0.25 * plan[2 * k - 6];
        worst = worst.max((set - copies).abs());
    }
    assert!(worst <= tolerance, "the shaped setpoint {worst} rad off the copies of the plan as it ran");
}

/// The crane's cycle picks at segment 2 with the hook at 2.85 m. With its hook block and the floor, the payload stands on
/// the floor under the hook block: with the floor 2.7 m high the hook block would hang 0.15 m over it, inside the payload
/// (the two boxes' half heights are 0.28 m), and the cycle is refused with the segment and that reason; 2.5 m high, 0.35
/// m over it, it is taken, and without the hook block (the hook alone) at 2.7 m too. The sling is 1 m: over a floor at
/// 1.8 m the hook block would hang 1.05 m high, 5 cm short of the payload, and the cycle is refused for that; at 1.9 m
/// (0.95 m) it is taken. Before, a payload appeared on the sling in the air.
#[test]
fn a_pick_whose_hook_block_would_hang_inside_the_payload_is_refused() {
    let entry = sim_machines::find("overhead-crane").unwrap();
    let with = |floor: f64, hook_block: bool| {
        let mut cfg = entry.config();
        for set in [
            "effects.floor_contact = true".to_string(),
            format!("effects.hook_block = {hook_block}"),
            format!("crane.floor_height_m = {floor}"),
        ] {
            cfg.set_text(&set).unwrap();
        }
        Sim::new(entry, &cfg).err().map(|e| (e.key(), e.detail().to_string()))
    };
    assert_eq!(with(2.7, true), Some(("error-pick-hook-in-payload", "cycle.segment[2]".to_string())));
    assert_eq!(with(2.5, true), None);
    assert_eq!(with(2.7, false), None);
    assert_eq!(with(1.8, true), Some(("error-pick-out-of-sling-reach", "cycle.segment[2]".to_string())));
    assert_eq!(with(1.9, true), None);
    assert_eq!(with(1.8, false), None);
}

/// The margins at a pose of the cycle are taken in the payload state the cycle has there (`margin_payloads`), not the
/// start's. The single axis starts at 0.1 m with the payload on and the cycle's first segment arrives at 0.9 m with it
/// off (the second returns to the start with it on, a state already measured): two states, and the run at 0.9 m is
/// named for it and is, to the bit, the config started at 0.9 m with `effects.payload = false` and no cycle, which
/// is not what the same pose with the payload on measures. Fails where the runs keep the start's state (the run is
/// named `start.pose=[0.9]` and measures the loaded axis).
#[test]
fn the_margins_at_a_pose_follow_the_payload_the_cycle_has_there() {
    use sim_components::analysis::{margin_payloads, velocity_loop_margins};
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = entry.config();
    assert_eq!(margin_payloads(&cfg).unwrap(), [true, false]);
    let runs = velocity_loop_margins(entry, &cfg, &[]).unwrap();
    assert_eq!(
        runs.iter().map(|(name, _)| name.as_str()).collect::<Vec<_>>(),
        ["", "start.pose=[0.9] effects.payload=false"]
    );
    let figures = |cfg: &Config| {
        let measured = velocity_loop_margins(entry, cfg, &[]).unwrap();
        measured[0].1.iter().map(|m| (m.crossover_hz, m.phase_margin_deg, m.gain_margin_db)).collect::<Vec<_>>()
    };
    let at_0_9 = ["start.pose = [0.9]", "cycle.segment = []"];
    let unloaded = figures(&config_of(&cfg, &[at_0_9[0], at_0_9[1], "effects.payload = false"]));
    let loaded = figures(&config_of(&cfg, &at_0_9));
    let run: Vec<_> = runs[1].1.iter().map(|m| (m.crossover_hz, m.phase_margin_deg, m.gain_margin_db)).collect();
    assert_eq!(run, unloaded);
    assert_ne!(run, loaded);
}

/// With two poses, two friction states and one uncertain parameter there are
/// 2*2*(1+2) cases. Rebuild the unloaded upper endpoint in isolation.
#[test]
fn the_margin_sweep_crosses_poses_loads_bounds_and_friction() {
    use sim_components::analysis::{margin_sweep, velocity_loop_margins};
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = entry.config();
    let runs = margin_sweep(entry, &cfg, &[("mass.payload_kg".into(), 1., 2.)]).unwrap();
    assert_eq!(runs.len(), 12);
    let at = &runs
        .iter()
        .find(|r| r.0 == "friction=off start.pose=[0.9] effects.payload=false mass.payload_kg=2.0")
        .unwrap()
        .1[0];
    let single = config_of(
        &cfg,
        &[
            "start.pose = [0.9]",
            "cycle.segment = []",
            "effects.payload = false",
            "mass.payload_kg = 2.0",
            "effects.guide_friction = false",
            "effects.motor_friction = false",
        ],
    );
    let one = velocity_loop_margins(entry, &single, &[]).unwrap()[0].1[0];
    assert_eq!(at.phase_margin_deg, one.phase_margin_deg);
    assert_eq!(at.gain_margin_db, one.gain_margin_db);
    let weak = sim_components::analysis::LoopMargins { phase_margin_deg: 31.7, gain_margin_db: 7., ..one };
    assert!(weak.stable() && !weak.meets_targets(&Default::default()));
}

/// The friction feedforward (`Machine::steady_friction`) against the rigid model itself, the gearbox's loss on the weight
/// in it: at a steady speed along each axis, both ways, the loss-free feedforward plus `steady_friction` leaves the tool
/// no acceleration, to 1 % of what the loss-free one alone leaves (the loss on the speed's own torques, which some
/// machines leave out and which grows with its square, is what remains: hence 5 % of the axis' top speed). With the loss left off the weight, as the joint
/// machines, the crane and the strokes of the parallel SCARA and the wafer handler had it (the scissor lift had none), the six-axis arm's shoulder
/// (efficiency 0.75) misses a third of the arm's weight. The gears' mesh friction off: a rigid model has the faded
/// efficiency.
#[test]
fn the_steady_friction_leaves_the_rigid_model_no_acceleration() {
    let lift = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/scissor-lift.toml");
    let lift = sim_machines::load_file(&lift).unwrap();
    let ids = ["urdf-arm", "palletiser", "scara", "screw-axis", "parallel-scara", "wafer-handler", "overhead-crane"];
    for entry in ids.iter().map(|id| *MACHINES.iter().find(|m| m.id == *id).unwrap()).chain([lift]) {
        let id = entry.id;
        let mut cfg = entry.config();
        for key in [model_switch(&cfg), "effects.torque_ripple", "effects.gearbox_mesh_friction"] {
            if cfg.bool(key).is_ok() {
                cfg.set_text(&format!("{key} = false")).unwrap();
            }
        }
        let machine = (entry.build)(&cfg).unwrap();
        let axes = machine.axes().len();
        let pose = cfg.f64s("start.pose").unwrap();
        for axis in 0..axes {
            for sign in [1.0, -1.0] {
                let mut vel = vec![0.0; axes];
                vel[axis] = sign * 0.05 * machine.axes()[axis].max_vel;
                let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
                machine.equilibrium(&pose, &mut state, &mut torque);
                machine.set_tool_velocity(&mut state, &vel);
                let (mut ff, mut friction) = (torque.clone(), torque.clone());
                machine.feedforward_torque_moving(&pose, &vel, &vec![0.0; axes], &mut ff);
                machine.steady_friction(&pose, &vel, &mut friction);
                let acc = |t: &[f64]| -> Vec<f64> {
                    let mut rates = vec![0.0; machine.state_len()];
                    machine.derivatives(&state, t, &mut rates);
                    let velocity = |h: f64| {
                        let s: Vec<f64> = state.iter().zip(&rates).map(|(s, r)| s + h * r).collect();
                        let (mut p, mut v) = (vec![0.0; axes], vec![0.0; axes]);
                        machine.tool_state(&s, &mut p, &mut v);
                        v
                    };
                    velocity(1e-6).iter().zip(velocity(-1e-6)).map(|(a, b)| (a - b) / 2e-6).collect()
                };
                let whole: Vec<f64> = ff.iter().zip(&friction).map(|(a, b)| a + b).collect();
                let (left, without) = (acc(&whole), acc(&ff));
                let size = |a: &[f64]| a.iter().map(|x| x.abs()).fold(0.0, f64::max);
                assert!(size(&left) < 1e-2 * size(&without), "{id}, axis {axis}, {sign}: {left:?} against {without:?}");
            }
        }
    }
}

/// Every machine with a gearbox takes a transmission error, and starts at rest with it. By hand: with sum A sin(n s + p) the
/// rotor stands where s + e(s) is the output's place, so its angle moves by up to i A, and nothing else does: the axes hold their
/// start pose as they do without it. A start that left the error out would drop them by up to A = 5e-4 rad (the delta D4's tool
/// did, by 4e-4), or that times the lever of a rack, screw or belt; allowed are 1e-6.
#[test]
fn every_gearbox_takes_a_transmission_error_and_starts_at_rest_with_it() {
    let mut seen = 0;
    for entry in MACHINES {
        // The winder's gears are rigid ratios; the planar motor's rigid mover has none.
        if entry.config().get("effects.transmission_error").is_err() || entry.id == "planar-motor" {
            continue;
        }
        let run = |amplitude: f64| {
            let mut cfg = entry.config();
            for edit in [
                "effects.transmission_error = true".to_string(),
                "gearbox.transmission_error_orders = [3.0]".into(),
                format!("gearbox.transmission_error_amplitudes_rad = [{amplitude:?}]"),
                "gearbox.transmission_error_phases_deg = [50.0]".into(),
            ] {
                sim_components::set_config_text(entry, &mut cfg, &edit).unwrap();
            }
            // Shipped with rigid gears, on which the effect does nothing.
            if entry.id == "overhead-crane" {
                cfg.set("effects.joint_elasticity", true.into()).unwrap();
            }
            let mut sim = Sim::new(entry, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
            let motors = |sim: &Sim| {
                let (mut a, mut v) = (vec![0.0; sim.machine.motors().len()], vec![0.0; sim.machine.motors().len()]);
                sim.machine.motor_state(&sim.state, &mut a, &mut v);
                a
            };
            let axes = |sim: &Sim| {
                let (mut a, mut v) = (vec![0.0; sim.machine.axes().len()], vec![0.0; sim.machine.axes().len()]);
                sim.machine.axis_state(&sim.state, &mut a, &mut v);
                a
            };
            let (rotor, from) = (motors(&sim), axes(&sim));
            sim.run(0.1, |_| {});
            (rotor, axes(&sim).iter().zip(&from).map(|(a, b)| a - b).collect::<Vec<_>>())
        };
        let (on, off) = (run(5e-4), run(0.0));
        let turned = on.0.iter().zip(&off.0).filter(|(a, b)| (*a - *b).abs() > 1e-5).count();
        assert!(turned > 0, "{}: {on:?} {off:?}", entry.id);
        assert!(on.1.iter().zip(&off.1).all(|(a, b)| (a - b).abs() < 1e-6), "{}: {on:?} {off:?}", entry.id);
        seen += 1;
    }
    assert!(seen >= 30, "{seen}");
}
