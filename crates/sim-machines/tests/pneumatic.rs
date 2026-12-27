//! The pneumatic Z beside a servo X (machines/pneumatic-axis.toml, sim_components::pneumatic): its cycle commands the
//! valve and waits for the end-position sensors, the cylinder's stroke runs at the hand-calculated speed, its checks
//! are judged, and halving the integration step leaves the stroke time where it is.

use sim_components::analysis::{analyse_cycle, verdicts};
use sim_components::pneumatic::{Flow, R, RHO0, T0};
use sim_components::{Command, Sim};
use sim_core::{Config, MachineEntry};
use sim_machines::load_file;
use std::path::Path;

fn file(name: &str) -> &'static MachineEntry {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name);
    load_file(&path).unwrap_or_else(|e| panic!("{e}"))
}

fn entry() -> &'static MachineEntry {
    file("pneumatic-axis.toml")
}

/// The friction feedforward of the servo X passes through the cylinders' wrapper (which gave 0). By hand at 1 m/s with the
/// 0.5 kg part held: the guide (15 N x (200 + 6 g) / (200 + 5.5 g) + 20 N s/m x 1 m/s) x 19.8944 mm / (5 x 0.98) = 0.143279 N m,
/// the motor shaft at 251.327 rad/s 0.03 + 1e-4 x 251.327 = 0.055133 N m.
#[test]
fn the_servo_x_s_friction_passes_through() {
    let machine = (entry().build)(&sim_core::testkit::by_hand(entry().config())).unwrap();
    let (mut steady, mut planned) = ([0.0], [0.0]);
    machine.steady_friction(&[0.5], &[1.0], &mut steady);
    machine.planned_friction(&[0.5], &[1.0], &[0.0], 1e-3, &mut Vec::new(), &mut planned);
    for torque in [steady[0], planned[0]] {
        assert!((torque - 0.198412).abs() < 1e-6, "{steady:?} {planned:?}");
    }
}

/// Runs the cycle for `seconds` and records each named signal of `ids` every step.
fn run(cfg: &Config, seconds: f64, ids: &[&str]) -> Vec<Vec<f64>> {
    let mut sim = Sim::new(entry(), cfg).unwrap();
    let at: Vec<usize> = ids.iter().map(|id| sim.signal_index(id).unwrap_or_else(|| panic!("no {id}"))).collect();
    sim.command(Command::StartCycle).unwrap();
    let (mut rows, mut sample) = (Vec::new(), Vec::new());
    sim.run(seconds, |s| {
        s.sample_base(&mut sample);
        rows.push(at.iter().map(|&i| sample[i]).collect());
    });
    rows
}

/// The cycle: X goes to the pick, Z extends by its valve, the segment waits for the extended sensor, the gripper
/// takes the part, Z retracts, X travels, and so on. The servo X moves only while Z is up (the retracted sensor
/// reports), and Z runs down at the meter-out speed by hand: its throttle (C 0.15) in series with valve (0.87) and tube
/// (1.0), C = 0.14943 dm3/(s bar), choked, v = C rho0 R T0 / A2 = 1.4943e-9 * 99719 / 6.9115e-4 = 0.2156 m/s
/// whatever the load, gravity and seals (they set the rod side's pressure, not the choked flow).
#[test]
fn the_servo_x_and_the_pneumatic_z_run_their_cycle() {
    let ids =
        ["axis.x.velocity", "cylinder.z.position", "cylinder.z.velocity", "cylinder.z.sensor_retracted", "payload"];
    let rows = run(&entry().config(), 7.0, &ids);
    let [x_speed, z, z_speed, up, payload] = [0, 1, 2, 3, 4];
    // Z went all the way down and up again more than once, and gripped and let go: a down, up and travel of X takes
    // about 2.4 s.
    let downs = rows.windows(2).filter(|w| w[0][z] < 0.099 && w[1][z] >= 0.099).count();
    assert!(downs >= 3, "Z extended {downs} times in 7 s");
    assert!(rows.iter().any(|r| r[payload] == 0.0) && rows.iter().any(|r| r[payload] == 1.0));
    // X moves only with Z up.
    assert!(rows.iter().all(|r| r[x_speed].abs() < 0.01 || r[up] == 1.0), "X moved with Z down");
    assert!(rows.iter().any(|r| r[x_speed].abs() > 0.5), "X never travelled");
    // The extend speed in the middle of the stroke, against the hand value.
    let c = Flow::series(&[Flow::new(0.87, 0.3), Flow::new(1.0, 0.4), Flow::new(0.15, 0.3)]).c;
    let a2 = std::f64::consts::PI / 4.0 * (0.032f64.powi(2) - 0.012f64.powi(2));
    let expected = c * RHO0 * R * T0 / a2;
    assert!((expected - 0.2156).abs() < 1e-3, "hand speed {expected}");
    let middle: Vec<f64> =
        rows.iter().filter(|r| (0.04..0.06).contains(&r[z]) && r[z_speed] > 0.0).map(|r| r[z_speed]).collect();
    let mean = middle.iter().sum::<f64>() / middle.len() as f64;
    assert!((mean - expected).abs() < 0.03 * expected, "extending at {mean} m/s, by hand {expected}");
}

/// The analysis of the cycle judges the cylinder: the kinetic energy entering the cushion, about 1/2 * 1.0 kg (0.5 kg
/// moved, 0.5 kg payload) * 0.2156^2 = 0.023 J at the steady speed (the piston still swings on its air springs about
/// it, so within 30 %), against the DSBC-32's 0.4 J; the load factor, the weight (1 kg) against the retracting force
/// p A2 = 6e5 * 6.9115e-4 = 414.7 N: 9.807 / 414.7 = 0.0236 against 0.7. A rated energy below the impact fails.
#[test]
fn the_cylinder_s_checks_are_judged() {
    let cfg = entry().config();
    let mut sim = Sim::new(entry(), &cfg).unwrap();
    let load = analyse_cycle(&mut sim).unwrap();
    let judged = verdicts(&cfg, &load).unwrap();
    let find = |check: &str| judged.iter().find(|v| v.check == check).unwrap_or_else(|| panic!("no {check}")).clone();
    let (cushion, factor) = (find("cushion-energy"), find("load-factor"));
    assert!(cushion.ok && factor.ok, "{cushion:?} {factor:?}");
    assert!((cushion.value - 0.0232).abs() < 0.3 * 0.0232, "impact energy {}", cushion.value);
    assert!((factor.value - 9.80665 / 414.69).abs() < 1e-4, "load factor {}", factor.value);
    let mut tight = cfg.clone();
    tight.set_text("cylinder_z.rated_cushion_energy_j = 0.01").unwrap();
    let mut sim = Sim::new(entry(), &tight).unwrap();
    let load = analyse_cycle(&mut sim).unwrap();
    assert!(!verdicts(&tight, &load).unwrap().iter().find(|v| v.check == "cushion-energy").unwrap().ok);
}

/// The shipped cycle's figures as docs/mechanisms.md gives them (with the port throttle in series with the cushion's
/// bleed): stroke times, the speed and kinetic energy entering the cushion, the speed at the end stop, the air per
/// double stroke and its energy at the compressor (0.12 kWh/m3: 432 J per normal litre).
#[test]
fn the_shipped_cylinder_gives_its_documented_figures() {
    let ids = [
        "cylinder.z.stroke_time_extend",
        "cylinder.z.stroke_time_retract",
        "cylinder.z.impact_speed",
        "cylinder.z.impact_energy",
        "cylinder.z.end_speed",
        "cylinder.z.air_cycle",
        "cylinder.z.compressor_energy",
    ];
    let rows = run(&entry().config(), 7.0, &ids);
    // Each signal holds its figure of the last stroke: the values it took over the run.
    let taken = |i: usize| {
        let mut v: Vec<f64> = rows.iter().map(|r| r[i]).filter(|x| *x > 0.0).collect();
        v.dedup();
        v
    };
    let range = |i: usize| taken(i).iter().fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(*x), b.max(*x)));
    for (i, id) in ids.iter().enumerate() {
        println!("{id}: {:?}", taken(i));
    }
    let within = |i: usize, low: f64, high: f64| {
        let (a, b) = range(i);
        assert!(a >= low && b <= high, "{}: {a} to {b}, documented {low} to {high}", ids[i]);
    };
    // Run on 16 November 2026: extending 0.5506 to 0.5555 s, retracting 0.6523 to 0.6546 s, entering the cushion at 0.218
    // to 0.241 m/s with 0.0119 to 0.0289 J, at the end stop 0.058 to 0.088 m/s, 1.097 l per double stroke (474 J).
    within(0, 0.545, 0.565);
    within(1, 0.645, 0.655);
    within(2, 0.215, 0.245);
    within(3, 0.0115, 0.0295);
    within(4, 0.055, 0.095);
    // The air per double stroke once the first has ended (before it, the signal counts the stroke under way).
    let air = range(5).1;
    assert!((air - 1.10).abs() < 0.005, "{air} l");
    let energy = rows.last().unwrap()[6];
    assert!(energy > 0.0 && (air * 0.12 * 3.6e6 / 1e3 - 474.0).abs() < 1.0, "{air} l, {energy} J");
}

/// Halving the integration step (four sub-steps to eight) changes the cylinder's stroke times by less than 1 %.
#[test]
fn halving_the_step_leaves_the_stroke_time() {
    let times = |substeps: u32| {
        let mut cfg = entry().config();
        cfg.set_text(&format!("sim.substeps = {substeps}")).unwrap();
        cfg.set_text("sim.step_tolerance = 0.0").unwrap();
        let rows = run(&cfg, 3.0, &["cylinder.z.stroke_time_extend", "cylinder.z.stroke_time_retract"]);
        rows.last().unwrap().clone()
    };
    let (coarse, fine) = (times(4), times(8));
    for (c, f) in coarse.iter().zip(&fine) {
        assert!(*f > 0.1, "no stroke measured: {fine:?}");
        assert!((c - f).abs() < 0.01 * f, "stroke time {c} s, at half the step {f} s");
    }
}

/// A cylinder whose dead volume is too small for the integrator's step is refused through the file with its key.
#[test]
fn a_cylinder_too_stiff_for_the_step_is_refused_in_a_file() {
    let text =
        std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/pneumatic-axis.toml"))
            .unwrap()
            .replace("dead_volume_rod_m3 = 8.0e-6", "dead_volume_rod_m3 = 1.0e-9");
    let Err(error) = sim_machines::load_text(&text, "stiff") else { panic!("the stiff cylinder was taken") };
    assert_eq!(error.key(), "error-cylinder-unstable", "{error:?}");
}

/// The cylinder laid along X (0 degrees), free of friction and of the part, the drives off and the brake open: what it
/// pushes forwards the carriage gives way backwards. Along X the belt axis is rigid here (effects.belt_stretch off) and
/// heavy: 5.5 kg of carriage (the 0.5 kg the rod moves among them), 0.208 kg of belt (2.6 m), and the 8.53e-5 kg
/// m^2 of rotor and gearbox through 5^2 and the pulley's 2e-5 kg m^2 over (19.8944 mm)^2 = 5.439 kg: 11.147 kg. The momentum stays 0, so when the
/// rod has gone its 100 mm out the carriage has gone 100 * 0.5 / 11.147 = 4.486 mm back (in proportion to the 0.9 mm
/// more that the end stops give way); without effects.cylinder_reaction it stands.
#[test]
fn a_cylinder_along_its_carriage_pushes_it_back() {
    let moved = |reaction: bool| {
        let mut cfg = sim_core::testkit::by_hand(entry().config());
        for change in [
            "cylinder_z.incline_deg = 0.0",
            "start.pose = [0.5]",
            &format!("effects.cylinder_reaction = {reaction}"),
            "effects.payload = false",
            "effects.belt_stretch = false",
            "effects.guide_friction = false",
            "effects.motor_friction = false",
            "effects.gearbox_efficiency = false",
            "effects.torque_ripple = false",
            "effects.tooth_meshing = false",
            "effects.holding_brake = false",
            "effects.iron_loss = false",
        ] {
            cfg.set_text(change).unwrap();
        }
        let mut sim = Sim::new(entry(), &cfg).unwrap();
        let at = |sim: &Sim, id: &str| sim.signal_index(id).unwrap();
        let (x, rod) = (at(&sim, "axis.x.position"), at(&sim, "cylinder.z.position"));
        sim.command(Command::Disable).unwrap();
        sim.control.valves = vec![1.0];
        let (mut start, mut now) = (Vec::new(), Vec::new());
        sim.sample(&mut start);
        sim.run(1.5, |_| {});
        sim.sample(&mut now);
        (now[x] - start[x], now[rod] - start[rod])
    };
    let (back, rod) = moved(true);
    println!("{back} m, rod {rod} m");
    assert!((rod - 0.1).abs() < 2e-3 && (back / (-rod * 0.5 / 11.147) - 1.0).abs() < 2e-3, "{back} m, rod {rod} m");
    assert!(moved(false).0.abs() < 1e-9);
}

/// A segment that gives a valve its command or waits for a sensor is arrived at, also with corner blending on and
/// no dwell: blended over, the cylinder never got its command. The cylinder is out before the carriage leaves 0.3 m.
#[test]
fn a_segment_that_commands_a_valve_is_not_blended_over() {
    for (given, way) in [("0.0", "blending"), ("0.05", "a dwell of 50 ms")] {
        let mut cfg = entry().config();
        cfg.set_text("effects.corner_blending = true").unwrap();
        cfg.set_text(&format!(
            "cycle.segment = [\
             {{ target = [0.3], dwell_s = {given}, payload = true, valves = {{ z = 'extend' }}, wait = ['z.extended'] }}, \
             {{ target = [0.9], dwell_s = 0.05, payload = true }}, \
             {{ target = [0.1], dwell_s = 0.05, payload = true, valves = {{ z = 'retract' }}, wait = ['z.retracted'] }}]"
        ))
        .unwrap();
        let mut sim = Sim::new(entry(), &cfg).unwrap();
        let at = |id: &str| sim.signal_index(id).unwrap();
        let (x, rod) = (at("axis.x.position"), at("cylinder.z.position"));
        sim.command(Command::StartCycle).unwrap();
        let (mut row, mut out) = (Vec::new(), None);
        while sim.time() < 4.0 && out.is_none() {
            sim.step();
            assert!(sim.control.dwell_progress().is_none_or(|done| (0.0..=1.0).contains(&done)));
            row.clear();
            sim.sample(&mut row);
            out = (row[x] > 0.35).then_some(row[rod]);
        }
        assert!(out.is_some_and(|out| out > 0.09), "with {way} the rod is {out:?} m out past the segment");
    }
}

/// What the cylinder's pushes take out of the carriage is a row of its energy budget, which closes with them.
#[test]
fn the_energy_budget_closes_with_a_cylinder_along_its_carriage() {
    let mut cfg = entry().config();
    cfg.set_text("cylinder_z.incline_deg = 0.0").unwrap();
    let mut sim = Sim::new(entry(), &cfg).unwrap();
    let budget = analyse_cycle(&mut sim).unwrap().budget.unwrap();
    let row = budget.rows.iter().find(|r| r.id == "power.cylinder_reaction").unwrap().energy;
    let open = budget.unaccounted().abs() / budget.supply;
    println!("{row} J in the pushes, {open} of {} J open", budget.supply);
    assert!(row.abs() > 1e-3 && open < sim_components::analysis::BUDGET_TOLERANCE, "{row} J, {open}");
}

/// The servo-pneumatic Z (machines/servo-pneumatic-axis.toml, an MPYE by name) is a tool axis: the cycle takes it to any
/// place of its stroke with X, it passes every check, follows its setpoint and rests within its tolerance at 40 mm, where
/// no stop holds it. A loop asked for more damping than the valve can follow is called unstable; it swings, follows worse and
/// rests outside the tolerance.
#[test]
fn a_servo_pneumatic_axis_follows_its_setpoint_and_its_margins_tell_when_it_cannot() {
    let entry = file("servo-pneumatic-axis.toml");
    let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    let judged = |cfg: &Config| {
        let load = analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap();
        verdicts(cfg, &load).unwrap()
    };
    let shipped = judged(&cfg);
    let failed: Vec<_> = shipped.iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
    let of = |v: &[sim_components::analysis::Verdict], check: &str| v.iter().find(|v| v.check == check).unwrap().value;
    let names = ["cylinder-following", "cylinder-accuracy", "cylinder-valve", "cylinder-stability"];
    println!("{:?}", names.map(|name| of(&shipped, name)));
    assert!(of(&shipped, "cylinder-stability") > 1.0 && of(&shipped, "cylinder-following") < 0.005);

    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::MoveTo(vec![0.3, 0.04])).unwrap();
    sim.run(2.0, |_| {});
    let mut pose = vec![0.0; 2];
    sim.machine.tool_state(&sim.state, &mut pose, &mut [0.0; 2]);
    assert!((pose[0] - 0.3).abs() < 1e-4 && (pose[1] - 0.04).abs() < 5e-4, "{pose:?}");

    let mut hard = cfg.clone();
    hard.set_text("cylinder_z.loop_damping = 1.5").unwrap();
    let hard = judged(&hard);
    println!("{:?}", names.map(|name| of(&hard, name)));
    assert_eq!(of(&hard, "cylinder-stability"), sim_components::gripper::LIFTED);
    assert!(of(&hard, "cylinder-following") > 1.5 * of(&shipped, "cylinder-following"));
    assert!(of(&hard, "cylinder-accuracy") > 5e-4);
}

/// The hydraulic Z (machines/hydraulic-axis.toml) passes every check, and the checks tell the faults of a design: on edges equal on both
/// sides of a cylinder of 2:1 the hanging load sucks the cap side below ambient pressure going down, by hand: with q1 = (A1 / A2) q2,
/// 100 bar - p1 = 4.31 p2 (gauge) and p2 A2 - p1 A1 = m g = 1079 N, p1 = -9.6 bar, which the oil cannot hold; and going up it asks the valve
/// for more than it has. With an accumulator of next to nothing and a tenth of the pump the supply gives way. The pump's work over a
/// cycle covers what the load took.
#[test]
fn a_hydraulic_axis_passes_and_its_checks_tell_a_wrong_valve_and_a_small_supply() {
    let entry = file("hydraulic-axis.toml");
    let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    let failed: Vec<_> = verdicts(&cfg, &load).unwrap().into_iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
    // The highest of a signal over a stroke down and up again.
    let highest = |edits: &[&str], id: &str| {
        let mut cfg = cfg.clone();
        edits.iter().for_each(|e| cfg.set_text(e).unwrap());
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let at = sim.signal_infos().iter().position(|s| s.id == id).unwrap();
        let (mut most, mut row) = (0f64, Vec::new());
        for z in [0.17, 0.03] {
            sim.command(Command::MoveTo(vec![0.1, z])).unwrap();
            sim.run(1.2, |sim| {
                sim.sample_base(&mut row);
                most = most.max(row[at]);
            });
        }
        most
    };
    let (suction, dip) = ("cylinder.z.suction", "cylinder.z.supply_dip");
    let equal = highest(&["cylinder_z.valve_rod_share = 1.0", "cylinder_z.valve_flow_l_min = 12.0"], suction);
    let small = highest(&["cylinder_z.pump_flow_l_min = 1.0", "cylinder_z.accumulator_volume_m3 = 0.0"], dip);
    println!("suction {equal}, dip {small}");
    assert_eq!((highest(&[], suction), highest(&[], dip)), (0.0, 0.0));
    assert!(equal > 0.5 && small > 0.1, "suction {equal}, dip {small}");
}

/// The servo-pneumatic axis on a frame that gives way along z (100 kg on 2.5e7 N/m, 80 Hz): the loop has its setpoint there too, and the
/// rod's momentum is the frame's. Halfway through a stroke of 80 mm it goes at its 0.3 m/s with 2.5 kg, so the frame's spring
/// has taken an impulse of 0.75 N s, less what the frame itself still moves with (2 %); at the end the rod stands and it is
/// 0 again. Without effects.cylinder_reaction the frame feels nothing.
#[test]
fn a_servo_pneumatic_axis_pushes_the_frame_that_carries_it() {
    let entry = file("servo-pneumatic-axis.toml");
    let impulses = |reaction: bool| {
        let mut cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
        for change in [
            "effects.base_compliance = true",
            "base.stiffness_x_n_m = 0.0",
            "base.stiffness_z_n_m = 2.5e7",
            "effects.payload = false",
            &format!("effects.cylinder_reaction = {reaction}"),
        ] {
            cfg.set_text(change).unwrap();
        }
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let x = cfg.f64s("start.pose").unwrap()[0];
        let [frame, rod, speed] =
            ["base.z", "cylinder.z.position", "cylinder.z.velocity"].map(|id| sim.signal_index(id).unwrap());
        sim.command(Command::MoveTo(vec![x, 0.01])).unwrap();
        sim.run(1.5, |_| {});
        let (mut now, dt) = (Vec::new(), sim.dt);
        sim.command(Command::MoveTo(vec![x, 0.09])).unwrap();
        let (mut impulse, mut halfway) = (0.0, None);
        sim.run(1.5, |sim| {
            sim.sample(&mut now);
            impulse += 2.5e7 * now[frame] * dt;
            if now[rod] > 0.05 {
                halfway.get_or_insert((impulse, 2.5 * now[speed]));
            }
        });
        let halfway = halfway.unwrap();
        println!("{halfway:?} N s halfway, {impulse} N s and {} m at the end", now[rod]);
        assert!((now[rod] - 0.09).abs() < 5e-4);
        (halfway, impulse)
    };
    let ((taken, given), left) = impulses(true);
    assert!((given - 0.75).abs() < 0.075 && (taken / given - 1.0).abs() < 0.05 && left.abs() < 0.02, "{taken} {given}");
    let ((taken, _), _) = impulses(false);
    assert!(taken.abs() < 1e-3, "{taken}");
}

/// Its pushes on a frame that gives way along x and z and tilts are in the energy budget: on a frame the machine feels
/// (effects.base_reaction) with what they do to it, on one it does not feel, whose energy no row has, without. To 1e-6 of the
/// supply: the row itself is 6e-6 of it, so one left out or taken twice shows. Without the servo X's drag, lost motion and
/// stiction (`by_hand`): their losses over whole base steps leave 2.1e-6 open, 1.8e-7 with `sim.step_tolerance = 0`, 1.1e-7
/// without the lost motion alone.
#[test]
fn the_energy_budget_closes_with_a_cylinder_on_a_frame_that_gives_way() {
    let entry = file("servo-pneumatic-axis.toml");
    let shipped = sim_core::testkit::by_hand(sim_components::catalog::resolve(entry, &entry.config()).unwrap());
    for felt in [false, true] {
        let mut cfg = shipped.clone();
        for change in [
            "effects.base_compliance = true",
            &format!("effects.base_reaction = {felt}"),
            "base.stiffness_x_n_m = 2.5e6",
            "base.stiffness_z_n_m = 2.5e6",
            "base.tilt_stiffness_y_nm_rad = 1.0e6",
        ] {
            cfg.set_text(change).unwrap();
        }
        let budget = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap().budget.unwrap();
        let row = budget.rows.iter().find(|r| r.id == "power.cylinder_reaction").unwrap().energy;
        let open = budget.unaccounted().abs() / budget.supply;
        println!("felt {felt}: {row} J in the pushes, {open} of {} J open", budget.supply);
        assert!((row.abs() > 1e-4) == felt && open < 1e-6, "{row} J, {open}");
    }
}

/// What is added to an axis's setpoint (`Controller::setpoint_offset`: a step response, a learned correction) reaches the
/// cylinder's loop as it does a motor's: a step of 5 mm ends within the axis's 0.5 mm of it. It stood still, so its step
/// had no rise time and its frequency response no gain.
#[test]
fn a_step_reaches_the_cylinder_that_is_an_axis() {
    let entry = file("servo-pneumatic-axis.toml");
    let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    let step = sim_components::analysis::step_response(entry, &cfg, 1, 5e-3, 1.0).unwrap();
    let end = step.trace.last().unwrap().1;
    assert!((end - 5e-3).abs() < 5e-4, "{end}");
}

/// A scale reads the cylinder that is a tool axis where its rod is, as the tool has it on a stiff machine. A position loop
/// on that scale (effects.load_encoder) and the error budget, which reads it, take such a machine (both panicked).
#[test]
fn a_scale_reads_the_cylinder_that_is_an_axis() {
    let entry = file("servo-pneumatic-axis.toml");
    let mut cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    cfg.set("effects.load_encoder", true.into()).unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::MoveTo(vec![0.2, 0.05])).unwrap();
    sim.run(1.0, |_| {});
    let [mut tool, mut scale, mut rate] = [[0.0; 2]; 3];
    sim.machine.tool_state(&sim.state, &mut tool, &mut rate);
    sim.machine.scale_state(&sim.state, &mut scale, &mut rate);
    assert_eq!(scale[1], tool[1]);
    assert!((scale[0] - 0.2).abs() < 1e-4 && (scale[1] - 0.05).abs() < 5e-4, "{scale:?}");
    sim_components::error_budget::budget(entry, &entry.config()).unwrap();
}

/// A tool axis needs a valve that meters.
#[test]
fn a_cylinder_on_a_switching_valve_is_no_tool_axis() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/servo-pneumatic-axis.toml");
    let text = std::fs::read_to_string(path).unwrap();
    let text = text.replace("valve = \"MPYE-5-1/8-LF-010-B\"", "valve = \"\"");
    let switching = text.replace("valve = \"proportional\"", "valve = \"5/3\"");
    assert_ne!(switching, text);
    let Err(error) = sim_machines::load_text(&switching, "switching") else { panic!("the 5/3 valve was taken") };
    assert_eq!(error.key(), "error-cylinder-valve", "{error:?}");
}

/// Every key the pneumatic Z brings has an English and a German entry: its signals' owner and quantity keys, its
/// checks, its effect switches, its table's parameters and its refusal (the registered machines' test does not load
/// machine files).
#[test]
fn every_key_of_the_cylinder_has_an_entry_in_every_language() {
    use sim_components::pneumatic::{EFFECTS, TABLE, oil, servo};
    let entry = file("servo-pneumatic-axis.toml");
    let mut keys: Vec<String> = EFFECTS.iter().chain(&oil::EFFECTS).map(|e| format!("effect-{e}")).collect();
    for (entry, own) in [(entry, TABLE), (file("hydraulic-axis.toml"), oil::TABLE)] {
        let sim = Sim::new(entry, &entry.config()).unwrap();
        let signals = sim.signal_infos().into_iter().filter(|s| s.id.starts_with("cylinder."));
        keys.extend(signals.flat_map(|s| [s.owner_key, s.quantity_key]));
        keys.extend(sim.machine.rating_checks().iter().map(|c| format!("check-{}", c.check)));
        let table: toml::Table = [own, servo::VALVE_TABLE, servo::LOOP_TABLE].concat().parse().unwrap();
        keys.extend(table.keys().map(|k| format!("param-{k}")));
    }
    keys.extend(["error-cylinder-unstable", "error-cylinder-turned", "error-cylinder-valve"].map(String::from));
    for lang in sim_machines::LANGUAGES {
        let tr = sim_machines::translations(lang, entry);
        for key in &keys {
            assert!(tr.has(key), "no '{lang}' entry for '{key}'");
        }
    }
}
