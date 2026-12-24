//! What is wrong with where a machine stands and with what ends its travels (`sim_components::base`, `sim_components::disturb`,
//! `wear.toml`), against hand calculations: a machine that is not level, a floor that shakes, a frame that has grown warm; an end
//! stop out of its place or crushed; a hose that pulls; a crane's wheels on a greasy rail and a loose crossbeam.

use sim_components::analysis::{BUDGET_TOLERANCE, analyse_cycle};
use sim_components::{DriveMode, Sim, set_config_text};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::find;

const G: f64 = 9.80665;

fn with(entry: &MachineEntry, mut cfg: Config, edits: &[&str], faults: &str) -> Sim {
    for e in edits.iter().copied().chain([format!("fault = [{faults}]").as_str()]) {
        set_config_text(entry, &mut cfg, e).unwrap_or_else(|x| panic!("{e}: {x:?}"));
    }
    Sim::new(entry, &cfg).unwrap_or_else(|x| panic!("{faults}: {x:?}"))
}

fn sim(id: &str, edits: &[&str], faults: &str) -> Sim {
    let entry = find(id).unwrap();
    with(entry, entry.config(), edits, faults)
}

fn refusal(id: &str, edits: &[&str], faults: &str) -> &'static str {
    let entry = find(id).unwrap();
    let mut cfg = entry.config();
    for e in edits.iter().copied().chain([format!("fault = [{faults}]").as_str()]) {
        set_config_text(entry, &mut cfg, e).unwrap();
    }
    match Sim::new(entry, &cfg).err() {
        Some(ConfigError::Part(key, _)) => key,
        other => panic!("{other:?}"),
    }
}

fn fault(part: &str, kind: &str) -> String {
    format!(r#"{{ part = "{part}", kind = "{kind}" }}"#)
}

fn tool(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

/// By hand: a rail out of level by t = 5 mrad pulls the 6 kg on it along with m g sin t = 6 x 9.80665 x 0.005 = 0.2942 N, which the
/// motor holds over 4 mm per radian: 1.177e-3 N m the other way. The healthy one holds nothing.
#[test]
fn a_machine_out_of_level_makes_its_motor_hold_the_slope() {
    let entry = find("single-axis").unwrap();
    let held = |faults: &str| {
        let cfg = machine_single_axis::lossless_config();
        let mut sim = with(entry, cfg, &["effects.belt_stretch = false"], faults);
        sim.run(1.5, |_| {});
        // (The encoder's steps show in the torque of one moment.)
        let (mut sum, mut n) = (0.0, 0.0);
        sim.run(0.5, |s| (sum, n) = (sum + s.torque[0], n + 1.0));
        sum / n
    };
    let (sound, off) = (held(""), held(&fault("base", "not_level")));
    let by_hand = -6.0 * G * 0.005 * 0.004;
    println!("{off} N m, by hand {by_hand}; level {sound}");
    assert!(sound.abs() < 1e-5 && (off - by_hand).abs() < 0.01 * by_hand.abs(), "{off} N m, by hand {by_hand}");
}

/// The slope's work is the weight's: the budget closes on machines of every family, also where the base gives way too.
#[test]
fn the_budget_closes_on_a_machine_out_of_level() {
    let two_way = ["effects.base_compliance = true", "effects.base_reaction = true"];
    for (id, edits) in [("delta-d3", &[][..]), ("t-gantry", &[]), ("scara", &[]), ("single-axis", &two_way)] {
        let begun = std::time::Instant::now();
        let budget = analyse_cycle(&mut sim(id, edits, &fault("base", "not_level"))).unwrap().budget.unwrap();
        let off = budget.unaccounted() / budget.supply;
        println!("{id}: {off:e} of {} J {:?}", budget.supply, begun.elapsed());
        assert!(off.abs() < BUDGET_TOLERANCE, "{id}: {off}");
    }
}

/// By hand: the base, 100 kg on 2.5 MN/m along x (25.16 Hz, 2 % damped), on a floor that swings at 10 Hz and 2 mm/s, 31.83 um: r =
/// 10 / 25.16 = 0.3974, and the base swings by sqrt(1 + (2 z r)^2) / sqrt((1 - r^2)^2 + (2 z r)^2) = 1.1875 times as far.
#[test]
fn a_shaking_floor_moves_the_machine_by_its_transmissibility() {
    let mut sim = sim("single-axis", &["effects.base_compliance = true"], &fault("floor", "vibrates"));
    sim.run(3.0, |_| {});
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    sim.run(0.2, |s| {
        let x = tool(s)[0];
        (low, high) = (low.min(x), high.max(x));
    });
    let r = 10.0 / ((2.5e6f64 / 100.0).sqrt() / std::f64::consts::TAU);
    let damped = 2.0 * 0.02 * r;
    let by_hand = 0.002 / (std::f64::consts::TAU * 10.0) * (1.0 + damped * damped).sqrt()
        / ((1.0 - r * r).powi(2) + damped * damped).sqrt();
    let swing = 0.5 * (high - low);
    println!("{swing} m, by hand {by_hand}");
    assert!((swing / by_hand - 1.0).abs() < 0.01, "{swing} m, by hand {by_hand}");
    assert_eq!(refusal("single-axis", &[], &fault("floor", "vibrates")), "error-fault-needs-effect");
}

/// The floor's work goes into the machine through the springs' feet: with the base in the energy the budget closes with it.
#[test]
fn the_budget_closes_on_a_shaking_floor() {
    let edits = ["effects.base_compliance = true", "effects.base_reaction = true"];
    let budget = analyse_cycle(&mut sim("single-axis", &edits, &fault("floor", "vibrates"))).unwrap().budget.unwrap();
    let off = budget.unaccounted() / budget.supply;
    let given = budget.rows.iter().find(|r| r.id == "fault").map_or(0.0, |r| r.energy);
    println!("{off:e} of {} J, the floor {given} J", budget.supply);
    assert!(given != 0.0 && off.abs() < BUDGET_TOLERANCE, "{off}");
}

/// By hand: a steel frame 15 K warmer grows by 12e-6 x 15 = 1.8e-4: 0.5 m to the side 90 um, 1.5 m high 270 um.
#[test]
fn a_warm_frame_carries_the_tool_away() {
    let stands = |faults: &str| {
        let mut sim = sim("delta-d3", &[], faults);
        sim.run(0.01, |_| {});
        tool(&sim)
    };
    let (sound, warm) = (stands(""), stands(&fault("frame", "warmed")));
    for (k, by_hand) in [90e-6, 90e-6, 270e-6].into_iter().enumerate() {
        assert!((warm[k] - sound[k] - by_hand).abs() < 1e-9, "{k}: {} m, by hand {by_hand}", warm[k] - sound[k]);
    }
}

/// Pressed into the end stop at 0.2 N m, 50 N at the belt: the axis (1 m, 1 MN/m) stands 50 um in the stop, with the stop 50 mm out of
/// its place at 0.95 m and 50 um, with a tenth of its stiffness left at 1 m and 500 um.
#[test]
fn an_axis_stands_in_its_moved_or_damaged_stop() {
    let stands = |faults: &str| {
        let entry = find("single-axis").unwrap();
        let edits = ["start.pose = [0.9]", "effects.belt_stretch = false", "hard_stop.damping_n_s_m = 5000.0"];
        let mut sim = with(entry, machine_single_axis::lossless_config(), &edits, faults);
        sim.set_drive_mode(0, DriveMode::Torque(0.2)).unwrap();
        sim.run(2.0, |_| {});
        tool(&sim)[0]
    };
    for (faults, by_hand) in [
        (String::new(), 1.0 + 50.0 / 1e6),
        (fault("stop", "moved"), 0.95 + 50.0 / 1e6),
        (fault("stop", "damaged"), 1.0 + 50.0 / 1e5),
    ] {
        let x = stands(&faults);
        println!("{faults}: {x} m, by hand {by_hand}");
        assert!((x - by_hand).abs() < 5e-6, "{faults}: {x} m, by hand {by_hand}");
    }
}

/// The stops of a machine whose axes are not its joints. A carousel's stop at 0.8 of 240 degrees holds it at 192 degrees; the three
/// carriages of the linear delta, pushed up alike, stand 50 mm lower at moved stops, and so does the level plate.
#[test]
fn a_moved_stop_holds_a_joint_and_a_carriage() {
    let quiet = ["start.pose = [3.2]", "effects.torque_ripple = false"];
    let turned = |faults: &str| {
        let mut sim = sim("rotary-table", &quiet, faults);
        let most = sim.control.drive_params_of(0).max_current;
        let push = 0.2 * sim.control.drive_params_of(0).torque_of(most);
        sim.set_drive_mode(0, DriveMode::Torque(push)).unwrap();
        sim.run(3.0, |_| {});
        tool(&sim)[0].to_degrees()
    };
    let (sound, moved) = (turned(""), turned(&fault("joint_stop", "moved")));
    println!("{sound} and {moved} degrees");
    assert!((sound - 240.0).abs() < 0.2 && (moved - 192.0).abs() < 0.2, "{sound} and {moved} degrees");

    let lifted = |faults: &str| {
        let mut sim = sim("delta-linear", &["effects.torque_ripple = false"], faults);
        sim.run(0.1, |_| {});
        let up = sim.torque.iter().sum::<f64>() / 3.0;
        for k in 0..3 {
            sim.set_drive_mode(k, DriveMode::Torque(3.0 * up)).unwrap();
        }
        sim.run(3.0, |_| {});
        tool(&sim)[2]
    };
    let stops = ["stop.1", "stop.2", "stop.3"].map(|s| fault(s, "moved")).join(", ");
    let (sound, moved) = (lifted(""), lifted(&stops));
    println!("plate at {sound} and {moved} m");
    assert!((sound - moved - 0.05).abs() < 5e-4, "{sound} and {moved} m");
}

/// By hand: a stiff hose of 20 N m/rad laid for 0.5 rad to one side of joint 1 (its axis upright: no weight on it) pulls with 10 N m, at
/// the motor behind 120 : 1 with 0.0833 N m. A snagged one holds back beyond its place alone, with 500 N m/rad.
#[test]
fn a_hose_pulls_the_joint_it_is_too_stiff_or_too_short_for() {
    let held = |kind: &str, at: f64| {
        let start = sim("urdf-arm", &[], "").control.set_pos[0];
        let hose = format!(r#"{{ part = "hose.j1", kind = "{kind}", position_m = {:?} }}"#, start + at);
        let quiet = ["joint_friction", "motor_friction", "gearbox_drag", "gearbox_efficiency", "torque_ripple"];
        let edits = quiet.map(|e| format!("effects.{e} = false"));
        let mut sim = sim("urdf-arm", &edits.each_ref().map(|e| e.as_str()), &hose);
        sim.run(1.5, |_| {});
        sim.torque[0]
    };
    for (kind, at, by_hand) in
        [("stiff", 0.5, -20.0 * 0.5 / 120.0), ("snagged", -0.02, 500.0 * 0.02 / 120.0), ("snagged", 0.02, 0.0)]
    {
        let torque = held(kind, at);
        println!("{kind} at {at}: {torque} N m, by hand {by_hand}");
        assert!((torque - by_hand).abs() < 2e-3, "{kind} at {at}: {torque} N m, by hand {by_hand}");
    }
}

/// By hand: on a greasy rail the bridge's wheels pass a tenth of the motor's peak torque, F = 0.1 T i / r, however hard the motor turns
/// them, so the bridge with its trolley (720 kg, with the wheels' rolling 0.006 of all the weight on them) sets off with F / m.
#[test]
fn a_crane_on_a_greasy_rail_sets_off_no_faster_than_its_wheels_grip() {
    let edits =
        ["effects.joint_elasticity = true", "effects.torque_ripple = false", "effects.gearbox_efficiency = false"];
    let mut sim = sim("overhead-crane", &edits, &fault("wheel.bridge", "slip"));
    let params = sim.control.drive_params_of(0).clone();
    let peak = params.torque_of(params.max_current);
    let ratio = {
        let (mut a, n) = ([[0.0; 3]; 2], sim.machine.axes().len());
        let start = tool(&sim);
        sim.machine.inverse(&start, &mut a[0]);
        let mut on = start;
        on[0] += 1.0;
        sim.machine.inverse(&on, &mut a[1]);
        assert_eq!(n, 3);
        a[1][0] - a[0][0]
    };
    sim.set_drive_mode(0, DriveMode::Torque(0.6 * peak)).unwrap();
    let speed = |s: &Sim| {
        let (mut p, mut v) = (vec![0.0; 3], vec![0.0; 3]);
        s.machine.axis_state(&s.state, &mut p, &mut v);
        v[0]
    };
    sim.run(0.05, |_| {});
    let before = speed(&sim);
    sim.run(0.1, |_| {});
    let grown = (speed(&sim) - before) / 0.1;
    let by_hand = (0.1 * peak * ratio - 0.006 * 985.0 * G) / 720.0;
    println!("{grown} m/s^2, by hand {by_hand}");
    assert!((grown / by_hand - 1.0).abs() < 0.05, "{grown} m/s^2, by hand {by_hand}");
}

/// By hand: with the trolley d from the middle the bridge's start turns it by m d a / k: a fifth of the stiffness against going askew
/// left, five times as far. And with the wheels of one side alone on grease that side lags.
#[test]
fn a_loose_crossbeam_goes_askew_five_times_as_far() {
    let edits = ["effects.bridge_skew = true", "effects.joint_elasticity = true", "effects.torque_ripple = false"];
    let askew = |faults: &str| {
        let mut sim = sim("overhead-crane", &edits, faults);
        let i = sim.signal_index("bridge.skew_angle").unwrap();
        let (mut row, mut most) = (Vec::new(), 0.0f64);
        let start = sim.control.set_pos.clone();
        let target = vec![start[0] + 1.0, start[1], start[2]];
        let points = sim.plan_path(&[sim_components::path::Piece::Line(target)], false).unwrap();
        sim.command(sim_components::Command::Trajectory(points)).unwrap();
        sim.run(1.0, |s| {
            s.sample_base(&mut row);
            most = most.max(row[i].abs());
        });
        most
    };
    let (sound, loose) = (askew(""), askew(&fault("crossbeam", "bolts_loose")));
    println!("{sound}, loose {loose} rad");
    assert!((loose / sound / 5.0 - 1.0).abs() < 0.15, "{sound} and {loose} rad");
}

/// By hand: with the trolley in the middle and the wheels of one side on grease, which pass a hundredth of the peak where the motor gives
/// two, the other side pulls ahead with 0.01 T i / r at half the gauge g: askew by that over the wheels' hold, k_w b^2 / 2.
#[test]
fn a_crane_with_grease_on_one_rail_goes_askew() {
    let edits = [
        "effects.bridge_skew = true",
        "effects.joint_elasticity = true",
        "effects.torque_ripple = false",
        "effects.gearbox_drag = false",
        "effects.gearbox_efficiency = false",
        "effects.motor_friction = false",
        "start.pose = [1.0, 2.5, 3.0]",
        "fault_law.wheel_grip_share_at_full = 0.01",
    ];
    let askew = |faults: &str| {
        let mut sim = sim("overhead-crane", &edits, faults);
        let i = sim.signal_index("bridge.skew_angle").unwrap();
        let params = sim.control.drive_params_of(0).clone();
        let peak = params.torque_of(params.max_current);
        sim.set_drive_mode(0, DriveMode::Torque(0.04 * peak)).unwrap();
        sim.run(0.1, |_| {});
        let (mut row, mut sum, mut n) = (Vec::new(), 0.0, 0.0);
        sim.run(0.5, |s| {
            s.sample_base(&mut row);
            (sum, n) = (sum + row[i], n + 1.0);
        });
        (sum / n, 0.01 * peak * 30.0 / 0.08 * 2.8 / (2.0e6 * 2.0 * 2.0 / 2.0))
    };
    let ((sound, _), (greasy, by_hand)) = (askew(""), askew(&fault("wheel.side_b", "slip")));
    println!("{sound} rad, one side on grease {greasy} rad, by hand {by_hand}");
    assert!((greasy.abs() / by_hand - 1.0).abs() < 0.1 && sound.abs() < 0.02 * by_hand, "{sound}, {greasy}, {by_hand}");
}
