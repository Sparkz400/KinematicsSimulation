//! What goes wrong with a machine's own parts and with what it holds, against hand calculations: a winder's dancer, cores and
//! brakes, a crane's hook, worn pins of a crank and a toggle, a worn cam, a loose tool, a torn belt, a worn telescope, a valve that
//! sticks, a gripper that holds less and a part that slides or stays.

use sim_components::analysis::{BUDGET_TOLERANCE, analyse_cycle};
use sim_components::{Command, Sim, set_config_text};
use sim_core::{Config, MachineEntry};

const G: f64 = 9.80665;

/// A registered machine, or the shipped machine file of that name.
fn find(id: &str) -> Option<&'static MachineEntry> {
    let file = || std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../machines/{id}.toml"));
    sim_machines::find(id).or_else(|| sim_machines::load_file(&file()).ok())
}

fn with(id: &str, mut cfg: Config, edits: &[&str], faults: &str) -> Sim {
    let entry = find(id).unwrap();
    for e in edits.iter().copied().chain([format!("fault = [{faults}]").as_str()]) {
        set_config_text(entry, &mut cfg, e).unwrap_or_else(|x| panic!("{e}: {x:?}"));
    }
    Sim::new(entry, &cfg).unwrap_or_else(|x| panic!("{id} {faults}: {x:?}"))
}

fn sim(id: &str, edits: &[&str], faults: &str) -> Sim {
    with(id, find(id).unwrap().config(), edits, faults)
}

fn at(part: &str, kind: &str, severity: f64, start_s: f64) -> String {
    format!(r#"{{ part = "{part}", kind = "{kind}", severity = {severity:?}, start_s = {start_s:?} }}"#)
}

fn fault(part: &str, kind: &str) -> String {
    at(part, kind, 1.0, 0.0)
}

fn tool(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

fn signal(sim: &Sim, id: &str) -> f64 {
    let (infos, mut row) = (sim.signal_infos(), Vec::new());
    sim.sample(&mut row);
    row[infos.iter().position(|i| i.id == id).unwrap_or_else(|| panic!("no signal {id}"))]
}

/// The energy budget of the machine's cycle closes with the fault coming in its middle.
fn closes(id: &str, edits: &[&str], part: &str, kind: &str) {
    let begun = std::time::Instant::now();
    let budget = analyse_cycle(&mut sim(id, edits, &at(part, kind, 1.0, 0.3))).unwrap().budget.unwrap();
    let off = budget.unaccounted() / budget.supply;
    println!("{id} {part}/{kind}: {off:e} of {} J in {:?}", budget.supply, begun.elapsed());
    assert!(off.abs() < BUDGET_TOLERANCE, "{id} {part}/{kind}: {off}");
}

/// By hand: the cylinder gives 2 T - m g for the tension T = 100 N; with a tenth of its air left the web carries m g + 0.1 (2 T - m g),
/// half of it in each span.
#[test]
fn a_dancer_without_air_lets_the_web_go_slack() {
    let cfg = machine_winder::lossless_config();
    let weight = cfg.f64("mass.dancer_kg").unwrap() * G;
    let mut off = with("winder", cfg, &["effects.payload = false"], &fault("dancer", "pressure_lost"));
    let set = signal(&off, "web.tension_setpoint");
    let mut sum = [0.0; 2];
    off.run(6.0, |_| {});
    off.run(2.0, |s| {
        for (k, sum) in sum.iter_mut().enumerate() {
            *sum += signal(s, ["web.span.1.tension", "web.span.2.tension"][k]) * s.dt / 2.0;
        }
    });
    let by_hand = 0.5 * (weight + 0.1 * (2.0 * set - weight));
    println!("{sum:?} N, by hand {by_hand}, set {set}, dancer {} m", signal(&off, "dancer.position"));
    assert!(sum.iter().all(|t| (t / by_hand - 1.0).abs() < 0.03), "{sum:?} N, by hand {by_hand}");
}

/// By hand: the core that holds half the tension's torque at the full roll, 0.5 x 100 N x 0.15 m = 7.5 N m, lets the web, which pulls
/// with T r, turn the roll of J = pi rho b (r^4 - r_c^4) / 2 + J_c on its shaft by (T r - 7.5) / J. (The motor's shaft stands still.)
#[test]
fn a_slipping_core_lets_the_web_turn_the_roll() {
    let cfg = machine_winder::lossless_config();
    let get = |key: &str| cfg.f64(key).unwrap();
    let (r, core) = (get("roll.full_radius_m"), get("roll.core_radius_m"));
    let ring = get("web.density_kg_m3") * get("web.width_m") * 0.5 * std::f64::consts::PI * (r.powi(4) - core.powi(4));
    let inertia = ring + get("roll.core_inertia_kgm2");
    let holds = 0.5 * get("web.tension_n") * r;
    let mut slips = with("winder", cfg, &[], &at("roll.unwind", "core_slip", 1.0, 0.1));
    slips.run(0.1, |_| {});
    let (before, pull) = (slips.state[3], signal(&slips, "web.span.1.tension"));
    slips.run(1e-3, |_| {});
    let turns = (slips.state[3] - before) / 1e-3;
    let by_hand = (pull * r - holds) / inertia;
    println!("{turns} rad/s^2, by hand {by_hand}");
    assert!((turns / by_hand - 1.0).abs() < 0.03, "{turns} rad/s^2, by hand {by_hand}");
}

/// By hand: with the drives off and its brake open the unwind roll is turned by the web with T r against the roll's inertia and its
/// rotor's through the gearbox, J + i^2 J_r; the other roll's brake holds, and so does its own where it is sound.
#[test]
fn an_unwinder_without_its_brake_coasts() {
    let turns = |faults: &str| {
        let cfg = machine_winder::lossless_config();
        let mut sim = with("winder", cfg, &["brake.engage_delay_s = 0.0"], faults);
        sim.run(0.1, |_| {});
        let pull = signal(&sim, "web.span.1.tension");
        sim.command(Command::Disable).unwrap();
        sim.run(2e-3, |_| {});
        let turns = [sim.state[3] / 2e-3, sim.state[4] / 2e-3];
        sim.run(0.5, |_| {});
        (turns, pull, signal(&sim, "web.span.1.tension"))
    };
    let cfg = machine_winder::lossless_config();
    let get = |key: &str| cfg.f64(key).unwrap();
    let (r, core) = (get("roll.full_radius_m"), get("roll.core_radius_m"));
    let ring = get("web.density_kg_m3") * get("web.width_m") * 0.5 * std::f64::consts::PI * (r.powi(4) - core.powi(4));
    let inertia = ring + get("roll.core_inertia_kgm2") + get("gearbox.ratio").powi(2) * get("motor.rotor_inertia_kgm2");
    let (_, before, held) = turns("");
    let ([free, other], pull, left) = turns(&fault("brake.unwind", "stuck_open"));
    let by_hand = pull * r / inertia;
    println!("{free} rad/s^2, by hand {by_hand}, the other {other}; {before} N, held {held} N, left {left} N");
    assert!((free / by_hand - 1.0).abs() < 0.03, "{free} rad/s^2, by hand {by_hand}");
    assert!(other.abs() < 0.1 * free && held > 0.5 * before && left < 0.2 * before, "{other}; {held} N, {left} N");
}

/// By hand: the hook hangs on what it has caught by 5e5 N/m; wherever the hoist pulls it, the rope has that much more to carry than the
/// load: k times the hook's way.
#[test]
fn a_caught_hook_loads_the_rope_by_what_holds_it() {
    let mut crane = sim("overhead-crane", &[], &at("hook", "caught", 1.0, 0.1));
    crane.run(0.1, |_| {});
    // (Its state holds the hook's place from 6 on.)
    let (rest, from, mut to) = (signal(&crane, "rope.tension"), crane.state[8], crane.control.set_pos.clone());
    to[2] += 0.02;
    crane.command(Command::MoveTo(to)).unwrap();
    crane.run(6.0, |_| {});
    let (more, up) = (signal(&crane, "rope.tension") - rest, crane.state[8] - from);
    println!("{more} N at {up} m, by hand {}", 5e5 * up);
    assert!(up > 1e-4 && (more / (5e5 * up) - 1.0).abs() < 0.02, "{more} N at {up} m, by hand {}", 5e5 * up);
}

/// By hand: a slider that hangs on its worn rod (0.2 mm of clearance, 1e8 N/m) stands 0.1 mm + m g / k below where the crank puts it,
/// and a toggle press's ram the same below its toggle.
#[test]
fn a_worn_pin_lets_the_slider_hang_lower() {
    for (id, part, kind, masses) in [
        ("slider-crank", "rod", "bearing_worn", &["slider.mass_kg", "mass.payload_kg"][..]),
        ("toggle-press", "toggle", "pin_worn", &["ram.mass_kg", "mass.payload_kg"]),
        ("toggle-press-screw", "toggle", "pin_worn", &["ram.mass_kg", "mass.payload_kg"]),
    ] {
        let cfg = find(id).unwrap().config();
        let mass: f64 = masses.iter().map(|key| cfg.f64(key).unwrap()).sum();
        let mut worn = sim(id, &["effects.process_force = false"], &fault(part, kind));
        worn.run(1.0, |_| {});
        let play = signal(&worn, "pin.play");
        let by_hand = 1e-4 + mass * G / 1e8;
        println!("{id}: {play} m, by hand {by_hand} with {mass} kg");
        assert!((play / by_hand - 1.0).abs() < 0.01, "{id}: {play} m, by hand {by_hand}");
    }
}

/// By hand: a cam worn by 0.3 mm at its highest lift lifts its follower 0.3 mm less there, and in proportion elsewhere.
#[test]
fn a_worn_cam_lifts_its_follower_less() {
    let lift = |faults: &str| {
        let mut cam = sim("disc-cam", &["start.pose = [2.6]"], faults);
        cam.run(0.5, |_| {});
        signal(&cam, "follower.lift")
    };
    let (sound, worn) = (lift(""), lift(&fault("cam", "worn")));
    println!("{sound} m, worn {worn} m");
    assert!((sound - worn - 3e-4).abs() < 1e-6, "{sound} m, worn {worn} m");
}

/// By hand: a sideways process force pushes the Z axis, loose by 0.2 mm at its centre of mass, that much farther than a fast one; its tool,
/// h_t = 0.65 m under the carriage where the centre of mass is h = 0.25 m under it, goes (1 / k_l + h h_t / k_t) / (1 / k_l + h^2 / k_t) =
/// 2.585 times as far: 0.517 mm. The machine file is its crate's twin.
#[test]
fn a_loose_tool_goes_to_the_end_of_its_play() {
    let edits = [
        "effects.tool_flex = true",
        "effects.process_force = true",
        "process.force_x_n = 100.0",
        "process.force_z_n = 0.0",
        "cycle.segment = [{ target = [0.1, 0.05], dwell_s = 3.0, payload = true }]",
    ];
    let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/t-gantry.toml");
    let (h, h_t, lateral, tilt) = (0.25, 0.65, 2.0e7, 1.2e4);
    let by_hand = 2e-4 * (1.0 / lateral + h * h_t / tilt) / (1.0 / lateral + h * h / tilt);
    for entry in [find("t-gantry").unwrap(), sim_machines::load_file(&file).unwrap()] {
        let pushed = |faults: &str| {
            let mut cfg = entry.config();
            for e in edits.iter().copied().chain([format!("fault = [{faults}]").as_str()]) {
                set_config_text(entry, &mut cfg, e).unwrap();
            }
            let mut gantry = Sim::new(entry, &cfg).unwrap();
            gantry.command(Command::StartCycle).unwrap();
            gantry.run(3.0, |_| {});
            tool(&gantry)[0]
        };
        let more = pushed(&fault("tool", "loose_on_flange")) - pushed("");
        println!("{more} m, by hand {by_hand}");
        assert!((more / by_hand - 1.0).abs() < 0.02, "{more} m, by hand {by_hand}");
    }
}

/// By hand: with the belts of all three columns torn above the carriages nothing holds the machine: once the sections below have let go of
/// their pretension it falls with g. (Without friction here.)
#[test]
fn a_delta_with_its_belts_torn_falls() {
    let cfg = machine_delta_linear::lossless_config();
    let torn = [1, 3, 5].map(|n| at(&format!("belt.{n}"), "cut", 1.0, 0.1)).join(", ");
    let mut delta = with("delta-linear", cfg, &[], &torn);
    delta.run(0.12, |_| {});
    let at = [0, 1, 2].map(|_| {
        let z = tool(&delta)[2];
        delta.run(0.02, |_| {});
        z
    });
    let falls = -(at[2] - 2.0 * at[1] + at[0]) / (0.02 * 0.02);
    println!("{at:?}: {falls} m/s^2, by hand {G}");
    assert!((falls / G - 1.0).abs() < 0.03, "{falls} m/s^2, by hand {G}");
}

/// By hand: the tool of a delta is turned there and back by a shaft whose splines give 0.0087 rad and whose joints 0.0052: that much of
/// its turn is lost at the reversal.
#[test]
fn a_worn_telescope_loses_its_play_at_a_reversal() {
    let lost = |faults: &str| {
        let mut delta = sim("delta-d4", &["axis.c.max_velocity_rad_s = 0.2"], faults);
        let start = delta.control.set_pos.clone();
        let mut lag = |by: f64| {
            let mut to = start.clone();
            to[3] += by;
            delta.command(Command::MoveTo(to)).unwrap();
            delta.run(0.5, |_| {});
            let n = delta.machine.motors().len();
            let (mut angle, mut speed, mut rigid) = (vec![0.0; n], vec![0.0; n], vec![0.0; 4]);
            delta.machine.motor_state(&delta.state, &mut angle, &mut speed);
            delta.machine.forward(&angle, &mut rigid);
            let lag = tool(&delta)[3] - rigid[3];
            delta.run(2.5, |_| {});
            lag
        };
        let there = lag(0.3);
        lag(0.0) - there
    };
    let sound = lost("");
    for (part, by_hand) in [("telescope", 0.0087), ("cardan", 0.0052)] {
        let play = lost(&fault(part, "worn")) - sound;
        println!("{part}: {play} rad, by hand {by_hand} ({sound} sound)");
        assert!((play / by_hand - 1.0).abs() < 0.03, "{part}: {play} rad, by hand {by_hand}");
    }
}

/// By hand: the palletiser's forearm, held by its rod over the lever c, sinks by 0.2 mm / c more on worn pins.
#[test]
fn a_loose_rod_lets_the_forearm_rock() {
    let rocks = |faults: &str| {
        let mut arm = sim("palletiser", &["effects.bar_rocking = true"], faults);
        arm.run(1.0, |_| {});
        signal(&arm, "bar.rocking")
    };
    let cfg = find("palletiser").unwrap().config();
    let (stiffness, pins) = (cfg.f64s("arm.bars_axial_stiffness_n_m").unwrap(), cfg.f64s("arm.bars_pin_m").unwrap());
    let i = stiffness.iter().position(|k| *k != 0.0).unwrap();
    let lever = pins[3 * i..3 * i + 3].iter().map(|v| v * v).sum::<f64>().sqrt();
    let (sound, loose) = (rocks(""), rocks(&fault(&format!("bar.{}", i + 1), "joint_loose")));
    let by_hand = sound.signum() * 2e-4 / lever;
    println!("{} rad, by hand {by_hand} ({sound} sound)", loose - sound);
    assert!(((loose - sound) / by_hand - 1.0).abs() < 0.02, "{} rad, by hand {by_hand}", loose - sound);
}

/// A valve that sticks leaves the cylinder in its end, whatever the cycle asks for; freed, it goes where it was last sent.
#[test]
fn a_stuck_valve_keeps_the_cylinder_where_it_is() {
    let farthest = |axis: &mut Sim| {
        let mut most = 0.0f64;
        for _ in 0..300 {
            axis.run(0.01, |_| {});
            most = most.max(signal(axis, "cylinder.z.position"));
        }
        most
    };
    let entry = find("pneumatic-axis").unwrap();
    let mut axis = sim("pneumatic-axis", &[], &fault("valve.z", "stuck"));
    axis.command(Command::StartCycle).unwrap();
    let stuck = farthest(&mut axis);
    axis.reconfigure(entry, &entry.config()).unwrap();
    let freed = farthest(&mut axis);
    println!("stuck {stuck} m, freed {freed} m");
    assert!(stuck < 1e-3 && freed > 0.099, "stuck {stuck} m, freed {freed} m");
}

/// A proportional valve's spool that sticks in the middle of a move stays at that opening.
#[test]
fn a_stuck_spool_of_a_servo_valve_stays_at_its_opening() {
    let mut axis = sim("servo-pneumatic-axis", &[], &at("valve.z", "stuck", 1.0, 0.15));
    axis.command(Command::StartCycle).unwrap();
    axis.run(0.15, |_| {});
    let opening = signal(&axis, "cylinder.z.spool");
    let mut farthest = 0.0f64;
    for _ in 0..60 {
        axis.run(0.01, |_| {});
        farthest = farthest.max((signal(&axis, "cylinder.z.spool") - opening).abs());
    }
    println!("{opening}, moved by {farthest}, told {}", signal(&axis, "cylinder.z.valve_command"));
    assert!(opening.abs() > 0.01 && farthest < 1e-3 * opening.abs(), "{opening}, moved by {farthest}");
    assert!((signal(&axis, "cylinder.z.valve_command") - opening).abs() > 0.01, "nothing asked of it");
}

/// The same faults in the gripper that is a moving body. By hand: the piston's 1e-4 m^2 at 6 bar gives a jaw 60 N, of which the guide's
/// friction takes 3; half a spring's fault leaves 0.65 of the 60: 36 N. Cups of 1.943e-3 m^2 at 89 kPa pull with 172.93 N; a leak half
/// the law's, 1.5 times the generator's flow, leaves 1 / 2.5 of that, a generator at half its fault 0.65.
#[test]
fn a_moving_gripper_holds_less_too() {
    let cups =
        ["gripper.kind = \"vacuum\"", "gripper.stiffness_lateral_n_m = 1e4", "gripper.stiffness_axial_n_m = 1e4"];
    for (edits, kind, by_hand) in [
        (&[][..], "spring_weak", 0.65 * 60.0 - 3.0),
        (&cups, "cup_leaks", 172.927 / 2.5),
        (&cups, "supply_low", 0.65 * 172.927),
    ] {
        let mut portal = sim("gripper-portal", edits, &at("gripper", kind, 0.5, 0.0));
        portal.run(0.5, |_| {});
        let force = signal(&portal, "gripper.force");
        println!("{kind}: {force} N, by hand {by_hand}");
        assert!(signal(&portal, "payload") == 1.0 && (force / by_hand - 1.0).abs() < 0.02, "{kind}: {force} N");
    }
}

const CUP: [&str; 9] = [
    "gripper.kind = \"vacuum\"",
    "gripper.cup_area_m2 = 7.0e-4",
    "gripper.holding_pressure_pa = 40000.0",
    "gripper.friction_coefficient = 0.5",
    "gripper.vacuum_pa = 80000.0",
    "gripper.cup_volume_m3 = 2.0e-5",
    "gripper.generator_flow_m3_s = 1.67e-4",
    "gripper.vent_flow_m3_s = 1.67e-4",
    "gripper.release_pressure_pa = 5000.0",
];

/// By hand: a cup of 7 cm^2 holds 2 kg (19.61 N) down to 28.0 kPa. A leak of 3 s times the generator's flow leaves it 80 / (1 + 3 s) kPa,
/// which is that at s = 0.619; a generator that gives (1 - 0.7 s) 80 kPa at s = 0.928. Jaws of 30 N with mu 0.5 hold 30 N across, and
/// that much less friction or force at s = (1 - 19.61 / 30) / 0.7 = 0.495.
#[test]
fn a_gripper_that_holds_less_lets_the_part_fall() {
    let jaws = ["gripper.kind = \"mechanical\"", "gripper.grip_force_n = 30.0", "gripper.friction_coefficient = 0.5"];
    let weight = 2.0 * G;
    let needs = weight / 7e-4;
    for (edits, kind, limit) in [
        (&CUP[..], "cup_leaks", (80_000.0 / needs - 1.0) / 3.0),
        (&CUP, "supply_low", (1.0 - needs / 80_000.0) / 0.7),
        (&jaws, "jaws_worn", (1.0 - weight / 30.0) / 0.7),
        (&jaws, "spring_weak", (1.0 - weight / 30.0) / 0.7),
    ] {
        let carries = |severity: f64| {
            let mut gantry = sim("t-gantry", edits, &at("gripper", kind, severity, 0.0));
            gantry.run(1.0, |_| {});
            signal(&gantry, "payload")
        };
        assert_eq!((carries(0.97 * limit), carries(1.03 * limit)), (1.0, 0.0), "{kind} at {limit}");
    }
}

const TRAY: [&str; 4] = [
    "payload.product.base_m = [0.1, 0.1]",
    "payload.product.centre_height_m = 0.02",
    "payload.product.support = \"stands\"",
    "payload.product.friction_coefficient = 0.3",
];

/// By hand: pads that keep 0.3 of a friction of 0.3 give the part b = 0.09 g = 0.883 m/s^2. The tool takes 0.1 m/s with a = 4 m/s^2 in
/// T = 25 ms: the part is behind by (a - b) T^2 / 2 and slower by (a - b) T, which the friction takes over (a - b)^2 T^2 / 2b more:
/// 4.41 mm in all; where the tool stops it slides back as far.
#[test]
fn a_part_on_worn_pads_slides() {
    let slow = ["axis.x.max_velocity_m_s = 0.1", "axis.x.max_acceleration_m_s2 = 4.0", "axis.x.max_jerk_m_s3 = 1.0e5"];
    let edits = [&slow[..], &["effects.belt_stretch = false"], &TRAY].concat();
    let mut axis = sim("single-axis", &edits, &fault("payload", "slips"));
    let mut to = axis.control.set_pos.clone();
    to[0] += 0.1;
    axis.command(Command::MoveTo(to)).unwrap();
    axis.run(0.5, |_| {});
    let behind = signal(&axis, "fault.part_slid");
    axis.run(1.5, |_| {});
    let after = signal(&axis, "fault.part_slid");
    let (a, b, t): (f64, f64, f64) = (4.0, 0.09 * G, 0.025);
    let by_hand = 0.5 * (a - b) * t * t + ((a - b) * t).powi(2) / (2.0 * b);
    println!("{behind} m, by hand {by_hand}; {after} m after the stop");
    assert!((behind / by_hand - 1.0).abs() < 0.03, "{behind} m, by hand {by_hand}");
    assert!(after < 0.05 * by_hand && signal(&axis, "payload") == 1.0, "{after}");
}

/// By hand: a part of 2 kg that stays in the gripper of a vertical axis after its cycle let go of it is held on: m g r / i more torque.
#[test]
fn a_part_that_sticks_stays_on_the_axis() {
    let holds = |faults: &str| {
        let mut axis =
            with("single-axis", machine_single_axis::lossless_config(), &["geometry.incline_deg = 90.0"], faults);
        axis.command(Command::StartCycle).unwrap();
        while axis.control.payload_share() > 0.0 {
            axis.step();
        }
        axis.command(Command::Stop).unwrap();
        axis.run(3.0, |_| {});
        let mut sum = 0.0;
        axis.run(0.5, |s| sum += s.torque[0] * s.dt / 0.5);
        (sum, signal(&axis, "payload"), axis.control.payload_share())
    };
    let cfg = machine_single_axis::lossless_config();
    let get = |key: &str| cfg.f64(key).unwrap();
    let (sound, stuck) = (holds(""), holds(&fault("payload", "stuck")));
    let by_hand = get("mass.payload_kg") * G * get("geometry.pulley_radius_m") / get("gearbox.ratio");
    println!("{sound:?} N m, stuck {stuck:?}, by hand {by_hand} more");
    assert_eq!((sound.1, sound.2, stuck.1, stuck.2), (0.0, 0.0, 1.0, 0.0));
    assert!(
        ((stuck.0 - sound.0) / by_hand - 1.0).abs() < 0.01,
        "{sound:?} N m, stuck {stuck:?}, by hand {by_hand} more"
    );
}

#[test]
fn the_budget_closes_with_faults_of_the_winder_and_the_crane() {
    closes("winder", &[], "roll.unwind", "core_slip");
    closes("winder", &[], "dancer", "pressure_lost");
    closes("overhead-crane", &["fault_law.hook_snag_stiffness_at_full_n_m = 2.0e3"], "hook", "caught");
}

#[test]
fn the_budget_closes_with_worn_pins_and_cams() {
    closes("slider-crank", &[], "rod", "bearing_worn");
    closes("toggle-press", &[], "toggle", "pin_worn");
    closes("toggle-press-screw", &[], "toggle", "pin_worn");
    closes("disc-cam", &[], "cam", "worn");
}

#[test]
fn the_budget_closes_with_a_loose_tool_rod_or_shaft() {
    closes("t-gantry", &[], "tool", "loose_on_flange");
    closes("palletiser", &["effects.bar_rocking = true"], "bar.2", "joint_loose");
    closes("delta-d4", &[], "telescope", "worn");
}

#[test]
fn the_budget_closes_with_parts_that_fall_slide_or_stay() {
    closes("t-gantry", &CUP, "gripper", "supply_low");
    closes("t-gantry", &TRAY, "payload", "slips");
    closes("wafer-handler", &[], "payload", "slips");
    closes("t-gantry", &[], "payload", "stuck");
    closes("gripper-portal", &[], "gripper", "jaws_worn");
}
