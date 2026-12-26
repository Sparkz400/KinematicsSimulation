//! The other motors (motor.kind, crates/sim-components/src/stepper.rs and induction.rs) on machine files of their own:
//! each runs its cycle and is judged with the verdicts that apply to it.

use sim_components::Sim;
use sim_components::analysis::{BUDGET_TOLERANCE, ELECTRICAL_TOLERANCE, Verdict, analyse_cycle, verdicts};
use sim_components::drive::{DriveParams, Motor};
use sim_core::{Config, MachineEntry};
use sim_machines::load_file;
use std::path::Path;

fn file(name: &str) -> &'static MachineEntry {
    load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name))
        .unwrap_or_else(|e| panic!("{e}"))
}

/// The cycle's verdicts; and its energy budget closes, the electrical side (windings, DC link) as for the servo.
fn judged(entry: &'static MachineEntry, cfg: &Config) -> Vec<Verdict> {
    let load = analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap();
    let budget = load.budget.as_ref().unwrap();
    assert!(budget.electrical_unaccounted().abs() < ELECTRICAL_TOLERANCE * budget.supply, "{budget:?}");
    assert!(budget.unaccounted().abs() < BUDGET_TOLERANCE * budget.supply, "{budget:?}");
    verdicts(cfg, &load).unwrap()
}

fn check<'a>(v: &'a [Verdict], name: &str) -> &'a Verdict {
    v.iter().find(|v| v.check == name).unwrap_or_else(|| panic!("no {name}: {v:?}"))
}

/// The stepper belt axis (machines/stepper-axis.toml) runs its cycle in step: the load angle stays within the pull-out
/// angle, the torque within the pull-out curve, every check passes, and Siemens' S1 check, a servo motor's, is not made.
/// As shipped: load angle 0.42 rad (24 degrees) at most, 44 % of the pull-out curve, the winding at 59 K of its 80 K.
/// With a 25 kg payload the 5 m/s^2 alone ask for 26 kg * 5 m/s^2 * 0.016 m = 2.08 N m, over the holding torque
/// 0.318 N m/A * 3.5 A = 1.11 N m: the rotor falls out of step, the drive goes on counting, and "stepper-synchronism"
/// fails by more than pi (steps lost).
#[test]
fn the_stepper_axis_runs_its_cycle_in_step_and_a_heavy_payload_makes_it_lose_steps() {
    let entry = file("stepper-axis.toml");
    let cfg = entry.config();
    let v = judged(entry, &cfg);
    let failed: Vec<_> = v.iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
    let sync = check(&v, "stepper-synchronism");
    assert!(sync.value > 0.1 && sync.value < std::f64::consts::FRAC_PI_2, "{sync:?}");
    assert!(check(&v, "motor-peak").value < 1.0);
    assert!(v.iter().all(|v| v.check != "motor-s1"));
    let mut heavy = cfg.clone();
    heavy.set_text("mass.payload_kg = 25.0").unwrap();
    let sync = check(&judged(entry, &heavy), "stepper-synchronism").clone();
    assert!(!sync.ok && sync.value > std::f64::consts::PI, "{sync:?}");
}

/// With effects.standstill_current_reduction the standing axis draws the copper loss of half the current after 0.1 s: 0.9 ohm *
/// (3.5 A)^2 = 11.025 W before, 0.9 * 1.75^2 = 2.756 W after (cold winding), and the next move runs at the full current and
/// arrives in step. The shipped cycle, which stands for little more than those 0.1 s, passes and runs a kelvin and more cooler.
#[test]
fn a_standing_stepper_with_reduced_current_heats_a_quarter_as_much_and_still_runs_its_cycle() {
    let entry = file("stepper-axis.toml");
    let mut cfg = entry.config();
    cfg.set_text("effects.standstill_current_reduction = true").unwrap();
    cfg.set_text("effects.winding_heating = false").unwrap();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    let steps = |s: f64, dt: f64| (s / dt).round() as usize;
    for (seconds, watts) in [(0.09, 0.9 * 3.5 * 3.5), (0.5, 0.9 * 1.75 * 1.75)] {
        for _ in 0..steps(seconds, sim.dt) {
            sim.step();
        }
        let loss = sim.control.drives[0].copper_loss;
        assert!((loss - watts).abs() < 1e-3 * watts, "{loss} W after {seconds} s, by hand {watts}");
    }
    sim.command(sim_components::Command::MoveTo(vec![0.2])).unwrap();
    let mut most = 0f64;
    for _ in 0..steps(1.5, sim.dt) {
        sim.step();
        most = most.max(sim.control.drives[0].phases.load_angle.abs());
    }
    assert!(most > 0.1 && most < std::f64::consts::FRAC_PI_2, "load angle {most}");
    assert!((sim.control.drives[0].current - 1.75).abs() < 0.01, "{} A", sim.control.drives[0].current);

    let mut cfg = entry.config();
    let rise = |cfg: &sim_core::Config| check(&judged(entry, cfg), "motor-thermal").value;
    let full = rise(&cfg);
    cfg.set_text("effects.standstill_current_reduction = true").unwrap();
    let v = judged(entry, &cfg);
    let failed: Vec<_> = v.iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
    let reduced = check(&v, "motor-thermal").value;
    println!("{full} K at the full current, {reduced} K reduced");
    assert!(reduced < full - 1.0);
}

/// The same axis with its motor under control (machines/stepper-servo-axis.toml: an EMMT-ST-57-M by name) runs three times
/// as fast and passes every check, among them its torque reserve in place of the load angle. The torque by hand: the rotor's
/// 3e-5 and the pulley's 1e-5 kg m^2 and 1.5 kg on the pulley's 0.016 m make 4.24e-4 kg m^2; at 15 m/s^2, 937.5 rad/s^2, 0.3975
/// N m, and the friction of the feedforward's characteristic up to 0.127 N m more: 0.52 N m at 60 rad/s, of the
/// curve's 1.1 N m a share of 0.48, a reserve of 0.52; what the belt's vibration adds takes some of it. A load of 12 kg asks
/// for more than there is: no reserve is left, the axis lags and arrives all the same, where an open-loop motor would have
/// lost its steps. An axis thrown off its setpoint is a following error, as a servo's is.
#[test]
fn a_stepper_under_control_is_judged_by_its_torque_reserve_and_does_not_lose_its_position() {
    let entry = file("stepper-servo-axis.toml");
    let cfg = entry.config();
    let v = judged(entry, &cfg);
    let failed: Vec<_> = v.iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
    let reserve = check(&v, "stepper-torque-reserve");
    println!("{reserve:?}");
    assert!(reserve.value > 0.3 && reserve.value < 0.52, "{reserve:?}");
    assert!((reserve.value + check(&v, "motor-peak").value - 1.0).abs() < 1e-12);
    assert!(v.iter().all(|v| v.check != "stepper-synchronism" && v.check != "motor-s1"));

    let mut heavy = cfg.clone();
    heavy.set_text("mass.payload_kg = 12.0").unwrap();
    let mut sim = sim_components::Sim::new(entry, &heavy).unwrap();
    let load = sim_components::analysis::analyse_cycle(&mut sim).unwrap();
    let v = sim_components::analysis::verdicts(&heavy, &load).unwrap();
    let reserve = check(&v, "stepper-torque-reserve");
    assert!(!reserve.ok && reserve.value < 0.0, "{reserve:?}");
    // It rests on the encoder's count, whatever happened: no electrical turn is lost (2 pi / 50 rad, 2 mm on the belt).
    sim.command(sim_components::Command::Stop).unwrap();
    for _ in 0..(3.0 / sim.dt) as usize {
        sim.step();
    }
    let left = sim.control.drives[0].following_error;
    assert!(left.abs() < 0.1 * std::f64::consts::TAU / 50.0, "{left} rad");
}

/// A stepper under control has a rotor angle to read, a velocity loop and a current loop, so it takes the faults of all three, and
/// is refused those of a servo's magnets, transistors and Hall sensors and of an induction motor's bars. An open-loop one with two phases
/// crossed runs backwards, but in step: its load angle is that of the sound one
/// sent the other way.
#[test]
fn a_stepper_under_control_takes_the_faults_of_its_loops() {
    let entry = file("stepper-servo-axis.toml");
    let mut base = entry.config();
    let trip = "drive.motor_temperature_trip_rise_k = 100.0";
    for on in ["effects.drive_overload = true", "effects.drive_monitoring = true", trip] {
        sim_components::set_config_text(entry, &mut base, on).unwrap();
    }
    let probe = Sim::new(entry, &base).unwrap();
    let mut refused = Vec::new();
    for part in sim_components::inject::drive_parts(probe.machine.as_ref()) {
        for kind in part.kinds.iter().filter(|_| part.id.starts_with("motor.")) {
            let mut cfg = base.clone();
            let fault = format!(r#"fault = [{{ part = "{}", kind = "{kind}" }}]"#, part.id);
            sim_components::set_config_text(entry, &mut cfg, &fault).unwrap();
            match Sim::new(entry, &cfg) {
                Ok(mut sim) => {
                    sim.run(0.02, |_| {});
                    assert!(sim.state.iter().all(|x| x.is_finite()), "{kind}");
                }
                Err(sim_core::ConfigError::Part("error-fault-not-this-motor", _)) => refused.push(*kind),
                Err(e) => panic!("{kind}: {e:?}"),
            }
        }
    }
    let servos = ["magnet_loss", "phase_lost", "rotor_bar_broken", "transistor_open", "hall_steps", "hall_stuck"];
    refused.sort_unstable();
    let mut expected = servos.to_vec();
    expected.sort_unstable();
    assert_eq!(refused, expected);

    let entry = file("stepper-axis.toml");
    let furthest = |crossed: bool| {
        let mut cfg = entry.config();
        if crossed {
            let fault = r#"fault = [{ part = "motor.m", kind = "phases_swapped" }]"#;
            sim_components::set_config_text(entry, &mut cfg, fault).unwrap();
        }
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let to = cfg.f64s("start.pose").unwrap()[0] + if crossed { 0.05 } else { -0.05 };
        sim.command(sim_components::Command::MoveTo(vec![to])).unwrap();
        let mut most: f64 = 0.0;
        sim.run(0.5, |sim| most = most.max(sim.control.drives[0].phases.load_angle.abs()));
        most
    };
    let (sound, crossed) = (furthest(false), furthest(true));
    assert!(sound > 0.05 && (crossed / sound - 1.0).abs() < 1e-3, "{sound} rad, crossed {crossed} rad");
}

/// The induction motor lift (machines/induction-lift.toml), field-oriented under the drive's speed and position loops,
/// runs its cycle and passes every check; Siemens' S1 check is not made. Holding the 50 kg at rest asks for
/// 50 kg * 9.81 m/s^2 * 0.05 m / 10 = 2.45 N m at the motor (the gearbox's loss on top), a quarter of the rated torque.
#[test]
fn the_induction_lift_runs_its_cycle_field_oriented() {
    let entry = file("induction-lift.toml");
    let cfg = entry.config();
    let v = judged(entry, &cfg);
    let failed: Vec<_> = v.iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
    assert!(v.iter().all(|v| v.check != "motor-s1" && v.check != "stepper-synchronism"));
}

/// At the name plate's point the induction motor settles at its rated rise whatever heats it: its stator's and its rotor's
/// copper and 60 W of iron. With one node all of it is the winding's; with two, s = 0.3 of the resistance in the winding, the
/// winding sees 0.7 of what the rotor and the iron give the housing. Half the iron then takes 0.7 * 30 W R off its rise.
#[test]
fn an_induction_motor_s_iron_and_rotor_heat_it_to_its_rated_rise() {
    let entry = file("induction-lift.toml");
    for nodes in [false, true] {
        let mut cfg = entry.config();
        cfg.set_text("motor.rated_iron_loss_w = 60.0").unwrap();
        cfg.set_text(&format!("effects.motor_thermal_nodes = {nodes}")).unwrap();
        let p = DriveParams::from_config(&cfg, 1.0, 1.0).unwrap();
        let Motor::Induction(m) = &p.motor else { unreachable!() };
        let warm = p.resistance_at(p.rated_rise);
        let [stator, rotor] = m.rated_copper_loss(warm);
        assert!(stator > 0.0 && rotor > 0.0 && p.iron_loss_rated == 60.0);
        let (winding, housing) = if nodes { (stator, rotor + 60.0) } else { (stator + rotor, 60.0) };
        let current = (winding / warm).sqrt();
        assert!((p.settled_rise(current, housing) - p.rated_rise).abs() < 1e-9, "{}", p.settled_rise(current, housing));
        // K per W of the winding's own loss, and what the resistance's rise feeds back on top.
        let seen = if nodes { stator + 0.7 * (rotor + 60.0) } else { stator + rotor + 60.0 };
        let less = p.rated_rise * if nodes { 0.7 } else { 1.0 } * 30.0 / seen;
        let q = p.rated_rise / (1.0 + 0.0039 * p.rated_rise) * winding / seen;
        let wanted = p.rated_rise - less / (1.0 - 0.0039 * q);
        assert!((p.settled_rise(current, housing - 30.0) - wanted).abs() < 1e-9, "{wanted}");
    }
}

/// A catalogue motor brings its own iron loss, a fifth of its printed losses (51.70 W), and less stator resistance with it.
#[test]
fn a_named_induction_motor_brings_its_iron_loss() {
    let entry = file("induction-lift.toml");
    let named = |iron: bool| {
        let mut cfg = entry.config();
        cfg.set_text(&format!("effects.iron_loss = {iron}")).unwrap();
        sim_components::set_config_text(entry, &mut cfg, "parts.motor = \"1LE1003-0EB4\"").unwrap();
        sim_components::catalog::resolve(entry, &cfg).unwrap()
    };
    let (without, with) = (named(false), named(true));
    let iron = with.f64("motor.rated_iron_loss_w").unwrap();
    let stator = |cfg: &Config| cfg.f64("motor.resistance_ohm").unwrap();
    assert!((iron - 51.70).abs() < 0.01, "{iron}");
    assert!(stator(&with) < stator(&without));
}

/// The same lift laid flat as a conveyor and run open loop on V/f (drive.induction_control = "vf"): the cycle runs, the
/// converter following the plan's speed with the slip compensated, and nothing holds the position, so the carriage
/// stops off its targets by what the slip and the speed ramps leave. (Its warm start, "thermal-warm-start", settles 0.4 K
/// from where the pass started: the settled rise assumes a current that stays as the winding warms, and on V/f the
/// voltage is set, not the current.)
#[test]
fn the_induction_axis_runs_its_cycle_on_v_f() {
    let entry = file("induction-lift.toml");
    let mut cfg = entry.config();
    cfg.set_text("geometry.incline_deg = 0.0").unwrap();
    cfg.set_text("drive.induction_control = \"vf\"").unwrap();
    let v = judged(entry, &cfg);
    for ok in ["motor-peak", "motor-thermal", "drive-current", "drive-peak-current"] {
        assert!(check(&v, ok).ok, "{:?}", check(&v, ok));
    }
    // 9.4 mm off its target in the dwells, against 0.2 mm field-oriented: open loop.
    let settling = check(&v, "settling");
    assert!(settling.value > 2e-3 && settling.value < 0.02, "{settling:?}");
}

/// The XYZ portal with the stepper axis's motor on X (T_d = 0.04 N m, N = 50, its potential swinging by T_d / (2N) =
/// 0.4 mJ), X's drive on STO and the servos on OFF1 (a 10 s ramp from their rated speed): Z trips on its following error
/// (0.0125 rad) as the move brakes, X's pulses go off at once and it coasts from 18 rad/s while Y and Z still ramp down
/// (`Sim::advance_with_windings`, one drive's pulses off while another's are on). Coasting, its magnets' detent acts as
/// with the drives disabled: the drive's torque is -T_d sin(4 N (theta - theta_0)) at the rotor's angle (the iron's
/// drag is nil on this motor), and the work on the shaft each step is the detent potential's fall over it, to 1e-6 of
/// the 11.1 mJ it gave and took over the coast. Before 22 November the stepper coasted on the iron's drag alone, no work
/// done. The books are as with the detent off, to a thousandth of the detent's work (1.5e-6 J apart): the 0.75 mJ
/// they leave open either way (of 20.6 J lost) are the servos' OFF1 ramps'. Without the gearboxes' drag and lost motion and
/// the shafts' stiction (`by_hand`), whose losses over whole base steps differ by more between the two runs.
#[test]
fn a_tripped_stepper_coasts_on_its_detent_while_the_others_ramp() {
    let (off_torque, off_work, moved, open) = tripped_stepper_on_the_portal(true);
    assert!(off_torque < 1e-12, "the torque off the detent by {off_torque} N m");
    assert!(moved > 10.0 * 0.04 / 200.0 && off_work < 1e-6 * moved, "{off_work} J off the detent's {moved} J");
    let (_, _, _, without) = tripped_stepper_on_the_portal(false);
    assert!((open - without).abs() < 1e-3 * moved, "{open} J open, {without} J without the detent");
}

/// The run above, the detent on or off: how far the drive's torque was off the detent, the shaft's work off the
/// potential's fall, that fall's sum, and the books left open.
fn tripped_stepper_on_the_portal(detent: bool) -> (f64, f64, f64, f64) {
    use sim_components::{Command, Sim};
    let entry = file("xyz-portal.toml");
    let mut cfg = sim_core::testkit::by_hand(entry.config());
    for off in ["dc_link", "holding_brake", "winding_heating"] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    for set in [
        "effects.drive_monitoring = true",
        "drive.fault_reaction = \"off1\"",
        "drive.off1_ramp_s = 10.0",
        "drive.following_error_window_rad = 0.0125",
    ] {
        cfg.set_text(set).unwrap();
    }
    // The stepper axis's motor as X's own table, and its drive on STO with a window its load angle stays in. A motor's
    // table only overrides keys the shared one has, so the stepper's own go there too, for the servos that ignore them.
    let stepper = file("stepper-axis.toml").config();
    let (mut shared, mut own) = (String::from("kind = \"servo\"\n"), String::from("[motor.mx]\n"));
    for (key, value) in stepper.get("motor").unwrap().as_table().unwrap() {
        own += &format!("{key} = {value}\n");
        if key != "kind" && cfg.get(&format!("motor.{key}")).is_err() {
            shared += &format!("{key} = {value}\n");
        }
    }
    let text = (cfg.to_text().unwrap())
        .replacen("\n[effects]\n", &format!("\n[effects]\ndetent_torque = {detent}\n"), 1)
        .replacen("\n[motor]\n", &format!("\n[motor]\n{shared}"), 1)
        .replacen("\n[drive]\n", "\n[drive]\nmicrosteps = 16.0\nstepper_current_a = 3.5\n", 1)
        + &own
        + "[drive.mx]\nfault_reaction = \"sto\"\nfollowing_error_window_rad = 1.0\n";
    let mut sim = Sim::new(entry, &Config::parse(&text).unwrap()).unwrap();
    assert_eq!(sim.machine.motors()[0].id, "mx");
    let p = sim.control.drive_params_of(0).clone();
    let sim_components::drive::Motor::Stepper(s) = &p.motor else { panic!("X is no stepper") };
    assert_eq!(p.iron_drag(10.0), 0.0);
    let drives = sim.control.drives.len();
    let stored = |sim: &Sim| {
        (0..drives).map(|k| sim.control.drives[k].magnetic_energy(sim.control.drive_params_of(k))).sum::<f64>()
            + sim.machine.energy(&sim.state)
    };
    let start = stored(&sim);
    let lossy: Vec<usize> = (sim.machine.signal_infos().iter().enumerate())
        .filter(|(_, s)| s.id.starts_with(sim_core::LOSS_PREFIX))
        .map(|(i, _)| i)
        .collect();
    let loss = |sim: &Sim| {
        let mut signals = Vec::new();
        sim.machine.signals(&sim.state, &sim.machine_torque(), &mut signals);
        lossy.iter().map(|&i| signals[i]).sum::<f64>()
    };
    sim.command(Command::MoveTo(vec![0.3, 0.3, 0.0])).unwrap();
    let (mut angle, mut speed) = (vec![0.0; drives], vec![0.0; drives]);
    // The drives' electrical energy less copper, what their magnets gave, and the machine's own losses (the trapezoid
    // over each step).
    let mut books = [0.0f64; 3];
    let (mut coasted, mut worst_torque, mut off_work, mut moved, mut tripped_at) = (0, 0f64, 0f64, 0f64, 0f64);
    for _ in 0..40000 {
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        let (before, was_off, lost) = (angle[0], sim.control.drives[0].pulses_off, loss(&sim));
        sim.step();
        for d in &sim.control.drives {
            books[0] += (d.power - d.copper_loss) * sim.dt;
            books[1] += d.emf_loss * sim.dt;
        }
        books[2] += 0.5 * (lost + loss(&sim)) * sim.dt;
        let d = &sim.control.drives[0];
        if !(d.pulses_off && sim.control.reacting()) {
            continue;
        }
        if !was_off {
            // The trip's step: X's current still flowed over it.
            tripped_at = speed[0];
            continue;
        }
        coasted += 1;
        let origin = d.phases.origin;
        worst_torque = worst_torque.max((d.torque - s.detent_torque(before, origin)).abs());
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        let gave = s.detent_potential(before, origin) - s.detent_potential(angle[0], origin);
        off_work += (d.shaft_power * sim.dt - gave).abs();
        moved += gave.abs();
    }
    let open = books[0] - books[1] - books[2] - (stored(&sim) - start);
    println!(
        "detent {detent}: {:?}; X at {tripped_at} rad/s, coasted {coasted} steps: the torque off the detent by up to \
         {worst_torque} N m, the work off it {off_work} J of {moved} J; open {open:e} J of {} J lost",
        sim.control.fault, books[2]
    );
    let fault = sim.control.fault.as_ref().unwrap();
    assert!(fault.drive == 2 && tripped_at > 10.0 && coasted > 10000, "{fault:?}, {tripped_at} rad/s, {coasted} steps");
    (worst_torque, off_work, moved, open)
}

/// The stepper's detent (T_d = 0.04 N m, N = 50: its potential swings by T_d / (2N) = 0.4 mJ) across a disable and an
/// enable. The stepper axis without its losses moves, is disabled mid-move and coasts 50 ms on the detent alone (which
/// its magnets hold without current), is enabled again off its grid's full step and pulled there: over all of it the
/// drive's electrical energy less copper, less what the magnets gave (`emf`), less the change of the winding's stored
/// energy, is the machine's change of energy and its own losses (the belt's tooth mesh and so on, the trapezoid over each
/// step). Before 22 November the potential sat in the store while enabled only and the detent let go when disabled:
/// the books were out by 9.8e-5 J at the end of these moves, against 2.3e-6 J now (2.1e-6 J with the detent off).
#[test]
fn the_steppers_detent_neither_appears_nor_vanishes_at_a_disable_or_an_enable() {
    use sim_components::{Command, Sim};
    let entry = file("stepper-axis.toml");
    let mut cfg = sim_core::testkit::by_hand(entry.config());
    for off in ["dc_link", "guide_friction", "motor_friction", "belt_damping", "winding_heating"] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let stored = |sim: &Sim| {
        let d = &sim.control.drives[0];
        d.magnetic_energy(sim.control.drive_params_of(0)) + sim.machine.energy(&sim.state)
    };
    let start = stored(&sim);
    let lossy: Vec<usize> = (sim.machine.signal_infos().iter().enumerate())
        .filter(|(_, s)| s.id.starts_with(sim_core::LOSS_PREFIX))
        .map(|(i, _)| i)
        .collect();
    // The drive's electrical energy less copper, what the magnets gave, the machine's own losses, and the largest
    // torque while disabled.
    let mut books = [0.0, 0.0, 0.0, 0f64];
    let loss = |sim: &Sim| {
        let mut signals = Vec::new();
        sim.machine.signals(&sim.state, &sim.machine_torque(), &mut signals);
        lossy.iter().map(|&i| signals[i]).sum::<f64>()
    };
    let step = |sim: &mut Sim, books: &mut [f64; 4], n: usize| {
        for _ in 0..n {
            let before = loss(sim);
            sim.step();
            let d = &sim.control.drives[0];
            books[0] += (d.power - d.copper_loss) * sim.dt;
            books[1] += d.emf_loss * sim.dt;
            // The trapezoid over the step.
            books[2] += 0.5 * (before + loss(sim)) * sim.dt;
            if !sim.control.enabled() {
                books[3] = books[3].max(d.torque.abs());
            }
        }
    };
    let open = |sim: &Sim, books: &[f64; 4]| books[0] - books[1] - books[2] - (stored(sim) - start);
    sim.command(Command::MoveTo(vec![sim.control.planned_pos()[0] + 0.2])).unwrap();
    step(&mut sim, &mut books, 1600);
    sim.command(Command::Disable).unwrap();
    step(&mut sim, &mut books, 800);
    sim.command(Command::Enable).unwrap();
    step(&mut sim, &mut books, 3200);
    let ([drawn, gave, lost, detent_disabled], open) = (books, open(&sim, &books));
    println!(
        "drawn {drawn} J, the magnets {gave} J, lost {lost} J, open {open:e} J; the detent disabled up to \
         {detent_disabled} N m"
    );
    assert!(detent_disabled > 0.5 * 0.04, "the detent while disabled: {detent_disabled} N m");
    // The same moves with the detent off leave 2.1e-6 J open (the machine's own integration): within a twentieth of
    // the potential's T_d / (4 N) = 2e-4 J.
    assert!(open.abs() < 0.05 * 0.04 / 200.0, "{open} J open of {drawn} J");
}
