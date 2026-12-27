//! The app without its window. Phase 4 is done when switching machine or language needs no code
//! change, and switching one effect off changes the traces within one cycle.

use sim_app::model::{Analysis, JobRef, Model};
use sim_app::session::{Event, Request, Runner, Session};
use sim_components::Command;
use sim_core::{Config, MachineEntry};
use sim_machines::{LANGUAGES, MACHINES};
use std::sync::atomic::Ordering::Relaxed;
use std::time::{Duration, Instant};

/// The config's payload value: `mass.payload_kg` where the machine has a [mass] table, else the arms' payload, that of
/// a platform hung in cables or the rotary table's payload inertia (the slides have one; the arms, the platforms in
/// cables and the table have none).
fn payload_key(cfg: &Config) -> &'static str {
    ["mass.payload_kg", "arm.payload_kg", "platform.payload_kg", "table.payload_inertia_kgm2", "crane.payload_kg"]
        .into_iter()
        .find(|k| cfg.get(k).is_ok())
        .unwrap()
}

/// How long a test waits for the app's work: the waits end when the work is done (an analysis has answered, the live
/// machine has run so far), and this bound only stops one that never ends. A loaded 4-core CI runner took over 20 minutes
/// for an optimiser and over 30 s for half a second of the slowest machine's live run (14 November 2026), and failed the deadlines of
/// then; nextest stops a test that hangs before this bound (`.config/nextest.toml`).
const PATIENCE: Duration = Duration::from_secs(3600);

/// `check` on the machine at this place of `MACHINES`, on a thread named after it: a failure says "thread 'scara'
/// panicked".
fn on_machine(place: usize, check: fn(&'static MachineEntry)) {
    let entry = MACHINES[place];
    let named = std::thread::Builder::new().name(entry.id.into());
    if let Err(panic) = named.spawn(move || check(entry)).unwrap().join() {
        std::panic::resume_unwind(panic);
    }
}

/// A test per machine of the check `fn $check(entry)`, in a module of the same name: `$check::machine_06` checks
/// `MACHINES[6]` (by its place, as no machine is named outside its crate). nextest runs them in parallel and names the
/// one that failed; one `#[test]` looping over the 22 machines (14 November 2026) hid which, and took up to 25 minutes.
/// `every_machine_has_its_tests` fails when a machine is registered without a test here.
macro_rules! per_machine {
    ($check:ident) => {
        per_machine!($check: machine_00 0, machine_01 1, machine_02 2, machine_03 3, machine_04 4, machine_05 5,
            machine_06 6, machine_07 7, machine_08 8, machine_09 9, machine_10 10, machine_11 11, machine_12 12,
            machine_13 13, machine_14 14, machine_15 15, machine_16 16, machine_17 17, machine_18 18, machine_19 19,
            machine_20 20, machine_21 21,
    machine_22 22,
    machine_23 23,
    machine_24 24,
    machine_25 25,
    machine_26 26,
    machine_27 27,
    machine_28 28,
    machine_29 29,
    machine_30 30,
    machine_31 31,
    machine_32 32, machine_33 33, machine_34 34, machine_35 35, machine_36 36);
    };
    ($check:ident: $($test:ident $place:literal),*) => {
        mod $check {
            $(
                #[test]
                fn $test() {
                    super::on_machine($place, super::$check);
                }
            )*
        }
    };
}

/// Every registered machine has its tests from `per_machine!`.
#[test]
fn every_machine_has_its_tests() {
    assert_eq!(MACHINES.len(), 37, "give per_machine! a test for each machine");
}

/// Polls until the simulation thread has delivered samples and a scene.
fn wait_for_data(model: &mut Model) {
    let start = Instant::now();
    while (model.history.len() < 20 || model.scene.parts.is_empty()) && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// Switching machine needs no code change: every registered machine runs in the same model, with
/// scopes, scene, effect switches and parameters generated from what the machine supplies. The model is switched to
/// the machine from another one.
fn every_machine_runs_in_the_same_app_model(entry: &'static MachineEntry) {
    let mut model = Model::new(MACHINES.iter().copied().find(|other| other.id != entry.id).unwrap(), "en");
    model.set_machine(entry);
    assert_eq!(model.entry.id, entry.id);
    wait_for_data(&mut model);
    assert!(model.history.len() >= 20, "{}: no samples arrived", entry.id);
    assert!(model.scene.parts.len() >= 3, "{}: no scene arrived", entry.id);
    let signals = model.session.signals.len();
    assert!(model.history.iter().all(|row| row.len() == signals));
    // Every signal except time is on exactly one scope.
    let mut on_scopes: Vec<usize> = model.scopes.iter().flat_map(|s| s.lines.iter().map(|l| l.signal)).collect();
    on_scopes.sort();
    assert_eq!(on_scopes, (1..signals).collect::<Vec<_>>(), "{}", entry.id);
    assert!(model.scopes.iter().any(|s| s.visible));
    // Setpoints and commands share a scope with the value they ask for, as dashed references.
    // A quantity has a scope per unit (the SCARA's positions in rad and its quill's in m), so they are counted over all.
    for (quantity, references) in
        [("quantity-position", model.session.axes.len()), ("quantity-torque", model.session.motors.len())]
    {
        let lines: Vec<_> = model.scopes.iter().filter(|s| s.quantity_key == quantity).flat_map(|s| &s.lines).collect();
        assert_eq!(lines.iter().filter(|l| l.reference).count(), references, "{}: {quantity}", entry.id);
        // The axes' and motors' own values: a machine's further positions (the slider-crank's slider, the disc
        // cam's follower, since 13 November 2026) are asked for by no setpoint.
        let own = |id: &str| id.starts_with("axis.") || id.starts_with("motor.");
        let actual = lines.iter().filter(|l| !l.reference && own(&model.session.signals[l.signal].id)).count();
        assert_eq!(actual, references, "{}: {quantity}", entry.id);
    }
    assert!(!model.scene.labels.is_empty(), "{}: no live values in the 3D view", entry.id);
    assert_eq!(model.target.len(), model.session.axes.len());
    assert!(model.effects().len() >= 20 && model.param_groups().len() >= 8, "{}", entry.id);
}
per_machine!(every_machine_runs_in_the_same_app_model);

fn string_literals(source: &str) -> Vec<String> {
    let (mut out, mut chars) = (Vec::new(), source.chars().peekable());
    while let Some(c) = chars.next() {
        match c {
            '/' if chars.peek() == Some(&'/') => while chars.next().is_some_and(|c| c != '\n') {},
            // A char literal or a lifetime: skip what follows the quote, so '"' cannot open a string.
            '\'' => {
                if chars.next() == Some('\\') {
                    chars.next();
                }
            }
            '"' => {
                let mut text = String::new();
                while let Some(c) = chars.next() {
                    match c {
                        '\\' => text.extend(chars.next()),
                        '"' => break,
                        c => text.push(c),
                    }
                }
                out.push(text);
            }
            _ => {}
        }
    }
    out
}

fn window_sources() -> String {
    let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut files: Vec<_> = ["main.rs", "ui.rs", "model/simple.rs", "views.rs"].map(|f| src.join(f)).to_vec();
    files.extend(std::fs::read_dir(src.join("ui")).unwrap().map(|f| f.unwrap().path()));
    files.into_iter().map(|f| std::fs::read_to_string(f).unwrap()).collect()
}

/// No text for the user is written in the window code: every string there is a translation key,
/// an identifier, or punctuation around placeholders.
#[test]
fn window_code_holds_no_text_for_the_user() {
    let literals = string_literals(&window_sources());
    assert!(literals.len() > 30, "the scan found only {} strings", literals.len());
    // The names of file formats and languages read the same in every language too.
    let formats = ["3MF", "ABB RAPID", "G-code", "JointTrajectory", "KUKA KRL", "MuJoCo", "ROS 2"];
    for literal in literals.into_iter().filter(|l| !formats.contains(&l.as_str())) {
        // Drop {placeholders}; what is left may be a key fragment or an environment variable name.
        let mut rest = String::new();
        let mut depth = 0;
        for c in literal.chars() {
            match c {
                '{' => depth += 1,
                '}' => depth -= 1,
                c if depth == 0 => rest.push(c),
                _ => {}
            }
        }
        let key_like = rest.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || "-._/#".contains(c));
        let env_like = rest.chars().all(|c| c.is_ascii_uppercase() || c == '_');
        let no_letters = !rest.chars().any(char::is_alphabetic);
        // Units read the same in every language, as do an axis's letter, a line break's and the sign for a difference.
        let units = ["m", "s", "mm", "kg", "m³", "µm", "µrad", "Hz", "dB", "MPa", "RMS", "x", "y", "z", "n", "u", "Δ"];
        let units = rest.split(|c: char| !c.is_alphanumeric()).all(|word| word.is_empty() || units.contains(&word));
        assert!(key_like || env_like || no_letters || units, "text in window code: {literal:?}");
    }
}

/// Switching language needs no code change: every key the window can show has an entry in every
/// language, for every machine.
#[test]
fn every_label_exists_in_every_language() {
    let ui_keys: Vec<String> = string_literals(&window_sources())
        .into_iter()
        .filter(|l| ["ui-", "lang-", "charts-", "simple-"].iter().any(|p| l.starts_with(p)))
        .filter(|l| !l.contains('{') && !l.ends_with('-'))
        .collect();
    assert!(ui_keys.len() >= 15);
    // A label twice in a file: the later one stands in both places.
    for text in [include_str!("../i18n/en.ftl"), include_str!("../i18n/de.ftl")] {
        let mut keys: Vec<&str> = text.lines().filter_map(|l| l.split_once(" = ")).map(|(k, _)| k).collect();
        let count = keys.len();
        keys.sort_unstable();
        keys.dedup();
        assert_eq!(keys.len(), count);
    }
    let mut model = Model::new(MACHINES[0], "en");
    for entry in MACHINES {
        model.set_machine(entry);
        let mut seen = Vec::new();
        for lang in LANGUAGES {
            model.set_language(lang);
            assert_eq!(model.lang, *lang);
            let mut keys = model.keys_in_use();
            keys.extend(ui_keys.iter().cloned());
            keys.extend(LANGUAGES.iter().map(|l| format!("lang-{l}")));
            for key in &keys {
                assert!(model.tr.has(key), "{}: no '{lang}' entry for '{key}'", entry.id);
            }
            seen.push((
                model.tr.tr(entry.key).to_string(),
                model.tr.tr("ui-parameters").to_string(),
                model.signal_label(&model.session.signals[2]),
            ));
        }
        assert!(seen.windows(2).all(|w| w[0] != w[1]), "{}: the languages read the same: {seen:?}", entry.id);
    }
}

#[test]
fn editing_a_parameter_reaches_the_running_simulation() {
    let mut model = Model::new(MACHINES[0], "en");
    model.set_param("mass.payload_kg", toml::Value::Float(7.5));
    assert_eq!(model.config.f64("mass.payload_kg").unwrap(), 7.5);
    assert!(model.messages.is_empty());
    // A value the simulation refuses comes back as a message, and the simulation keeps running.
    model.set_param("drive.velocity_cycle_s", toml::Value::Float(1.0e-4));
    model.set_param("no.such_value", toml::Value::Float(1.0));
    let start = Instant::now();
    while model.messages.len() < 2 && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(5));
    }
    let keys: Vec<&str> = model.messages.iter().map(|m| m.0).collect();
    assert!(keys.contains(&"error-config-unknown") && keys.contains(&"error-config-invalid"), "{keys:?}");
    let before = model.history.len();
    wait_for_data(&mut model);
    let start = Instant::now();
    while model.history.len() <= before && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(model.history.len() > before);
}

fn samples(events: &[Event]) -> Vec<&Vec<f64>> {
    events.iter().filter_map(|e| if let Event::Sample(s, _) = e { Some(s) } else { None }).collect()
}

/// A config in which every effect has something to act on: low pretension so the belt can go
/// slack, a weak drive so the torque limit is reached, a low bus voltage so the voltage limit is, a via point so corner blending has a corner.
/// The machine's default config with one more cycle segment: a pass through the middle of the
/// workspace without stopping. It gives every machine's cycle a corner that blending can round. Where a segment already
/// ends in the middle, or a machine of one axis would turn back there, the pass is halfway from the last segment's
/// target to the first's instead: a stop that blending can leave out (as sim-machines' control test has it since 14
/// November 2026).
fn with_via_point(entry: &MachineEntry) -> Config {
    let cfg = entry.config();
    let machine = (entry.build)(&cfg).unwrap();
    let segments = cfg.array("cycle.segment").unwrap();
    let target = |k: usize| -> Vec<f64> {
        segments[k]["target"].as_array().unwrap().iter().map(|v| v.as_float().unwrap()).collect()
    };
    let (first, last) = (target(0), target(segments.len() - 1));
    let mut middle: Vec<f64> = machine.axes().iter().map(|a| 0.5 * (a.min + a.max)).collect();
    let at = |target: &[f64]| {
        middle.iter().zip(target).zip(machine.axes()).all(|((m, t), a)| (m - t).abs() < 1e-9 * (a.max - a.min))
    };
    // On one axis, and on every axis where the cycle has no corner of its own (every segment dwells: a crane's short
    // cycle in a corner of its runway), the middle has to lie between the last target and the first.
    let own_corner = segments.iter().any(|s| s.get("dwell_s").and_then(|d| d.as_float()) == Some(0.0));
    let turns = (0..middle.len()).any(|i| (middle[i] - last[i]) * (first[i] - middle[i]) < 0.0);
    let between =
        (machine.axes().len() > 1 || (middle[0] - last[0]) * (first[0] - middle[0]) > 0.0) && (own_corner || !turns);
    if (0..segments.len()).any(|k| at(&target(k))) || !between {
        middle = first.iter().zip(&last).map(|(f, l)| 0.5 * (f + l)).collect();
    }
    let middle: Vec<String> = middle.iter().map(|m| format!("{m:?}")).collect();
    let gripper = segments.last().unwrap().get("payload").unwrap().as_bool().unwrap();
    let segment =
        format!("\n[[cycle.segment]]\ntarget = [{}]\ndwell_s = 0.0\npayload = {gripper}\n", middle.join(", "));
    Config::parse(&format!("{}{segment}", entry.default_config)).unwrap()
}

fn demanding(entry: &MachineEntry) -> Config {
    let mut cfg = with_via_point(entry);
    // The pretension where there is a toothed belt (a conveyor's flat belt would slip on its drum for good).
    // The weak drive keeps half as much again as holding the start pose takes (0.3 N m on the belt machines; the
    // delta's arms need 0.52 N m held up, with less they lie on their stops), of the motors that take the common peak
    // (a planar motor's lift has a peak of its own).
    let own: Vec<bool> = (1..=(entry.build)(&cfg).unwrap().motors().len())
        .map(|k| cfg.get(&format!("drive.{k}.peak_torque_nm")).is_ok())
        .collect();
    if cfg.get("belt.pretension_n").is_ok() && !(entry.build)(&cfg).unwrap().belt_sections().is_empty() {
        cfg.set_text("belt.pretension_n = 20.0").unwrap();
    }
    let hold = {
        let machine = (entry.build)(&cfg).unwrap();
        let mut torque = vec![0.0; machine.motors().len()];
        machine.equilibrium(&cfg.f64s("start.pose").unwrap(), &mut Vec::new(), &mut torque);
        (0..torque.len()).filter(|&k| !own[k]).fold(0.0f64, |m, k| m.max(torque[k].abs()))
    };
    // And at least half the smallest motor peak of the default cycle, so that the drive still moves a machine whose
    // friction takes more than 0.3 N m (the screw's nut and guides) or whose motor values are in N (the linear motor).
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &entry.config()).unwrap())
        .unwrap();
    let peak = (0..load.motors.len()).filter(|&k| !own[k]).map(|k| load.motors[k].peak_torque);
    let peak = peak.fold(f64::INFINITY, f64::min);
    cfg.set_text(&format!("drive.peak_torque_nm = {:?}", 0.3f64.max(1.5 * hold).max(0.5 * peak))).unwrap();
    // 100 V at the winding; or the DC link that gives three quarters of the back EMF at the cycle's top motor speed, where
    // 100 V would hold the motor far below it all the time (the screw's 251 rad/s need 220 V), so that no switch shows.
    let top = load.motors.iter().map(|m| m.peak_speed).fold(0.0, f64::max);
    let emf = cfg.f64("motor.torque_constant_nm_a").unwrap() * top / 1.5f64.sqrt();
    let (old, bus) = (cfg.f64("drive.bus_voltage_v").unwrap(), 81.65f64.max(0.75 * emf));
    cfg.set_text(&format!("drive.bus_voltage_v = {bus:?}")).unwrap();
    // A DC link rated for a lower bus (a 48 V track's) keeps its chopper and its trip above the raised one, at their ratios.
    if bus > old {
        for key in ["ratings.braking_threshold_v", "ratings.dc_link_overvoltage_v"] {
            if let Ok(v) = cfg.f64(key) {
                cfg.set_text(&format!("{key} = {:?}", v * bus / old)).unwrap();
            }
        }
    }
    cfg
}

/// Seconds for one pass through the pick-and-place cycle.
fn cycle_time(entry: &'static MachineEntry, cfg: &Config) -> f64 {
    let mut runner = Runner::new(entry, cfg).unwrap();
    runner.handle(Request::Command(Command::StartCycle), &mut Vec::new());
    let (mut starts, mut last) = (Vec::new(), None);
    while starts.len() < 2 && runner.sim.time() < 60.0 {
        runner.sim.step();
        let now = runner.sim.control.cycle_segment();
        if now != last && now == Some(0) {
            starts.push(runner.sim.time());
        }
        last = now;
    }
    assert_eq!(starts.len(), 2, "{}: the cycle does not repeat within a minute", entry.id);
    starts[1] - starts[0]
}

/// Switching one effect off (or on) changes the traces within one cycle, without a restart.
/// Checked for every switch of every machine, against a run that was left alone. Every machine on a thread of its own:
/// one after the other, the 22 machines of 14 November 2026 with some 80 switches each took too long.
fn switching_an_effect_changes_the_traces_within_one_cycle(entry: &'static MachineEntry) {
    // Without the gears' drag, which leaves the SCARA's motors too little to reach the field weakening in.
    let base = sim_core::testkit::by_hand(demanding(entry));
    let limit = cycle_time(entry, &base);
    let effects: Vec<String> =
        base.leaves().into_iter().map(|(p, _)| p).filter(|p| p.starts_with("effects.")).collect();
    // Hard stops act only beyond the stroke and holding brakes (and their delays) only while the drives are disabled.
    // A cycle meets neither. The shaper follows the pose only where input shaping is on, which it is not here.
    // A crash needs an obstacle, and the configs have none; drive monitoring acts only on a trip, which a cycle never
    // has. The thermal warm start acts on the cycle analysis, not on a run. A swinging payload is the arms' alone (the
    // arm crate's other machines read the switch but have no payload to hang, the SCARA's sits at its flange with no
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
    let alone = Runner::new(entry, &base).unwrap().sim.machine.motors().len() < 2;
    // Nor does a switch act whose values are all zero (or all one) in this config, gravity where it loads no motor, part
    // heating where no part warms but the motors, and the rest of what sim-machines' control test
    // (`every_effect_switch_changes_the_traces`) leaves out, with its reasons there.
    let machine = (entry.build)(&base).unwrap();
    let zero = |keys: &[&str]| keys.iter().all(|k| base.f64(k).map_or(true, |v| v == 0.0));
    let hold = |cfg: &Config| {
        let m = (entry.build)(cfg).unwrap();
        let (mut state, mut hold) = (Vec::new(), vec![0.0; m.motors().len()]);
        m.equilibrium(&cfg.f64s("start.pose").unwrap(), &mut state, &mut hold);
        hold
    };
    let mut level = base.clone();
    level.set_text("effects.gravity = false").unwrap();
    let unloaded = hold(&base) == hold(&level);
    let cold = machine.thermal_parts().is_empty();
    let place = MACHINES.iter().position(|m| m.id == entry.id).unwrap();
    let idle = |e: &str| match e {
            "effects.gearbox_backlash" => zero(&["gearbox.backlash_rad", "rack.backlash_m"]),
            "effects.motor_friction" => zero(&["motor.friction_coulomb_nm", "motor.friction_viscous_nm_s_rad"]),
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
            "effects.torque_saturation" => (0..=machine.motors().len()).all(|k| {
                let of = |key: &str| base.f64(&if k == 0 { format!("motor.{key}") } else { format!("motor.{k}.{key}") });
                match (of("torque_constant_nm_a"), of("torque_constant_at_max_current_nm_a")) {
                    (Ok(rated), Ok(peak)) => rated == peak,
                    _ => k > 0,
                }
            }),
            "effects.gravity" => unloaded,
            "effects.part_heating" | "effects.thermal_feedback" => cold,
            "effects.link_bending" | "effects.link_bending_reaction" => base.get("link_bending.youngs_modulus_pa").is_err(),
            // A press frame's stretch where the config gives no frame to stretch (a shared common file's switch).
            "effects.frame_stretch" => base.get("frame.stretch_stiffness_n_m").is_err(),
            // Two more such switches: a follower that may lift off its disc, a table that twists on its shaft. A machine
            // that reads one shows its signal with it on; the others refuse it on (`error-effect-not-modelled`).
            "effects.follower_lift_off" | "effects.table_twist" => {
                let mut on = base.clone();
                on.set_text(&format!("{e} = true")).unwrap();
                let signal = if e == "effects.follower_lift_off" { "follower.gap" } else { "table.twist" };
                match (entry.build)(&on) {
                    Ok(machine) => !machine.signal_infos().iter().any(|s| s.id == signal),
                    Err(error) => {
                        assert_eq!(error.key(), "error-effect-not-modelled", "{}: {e}", entry.id);
                        true
                    }
                }
            }
            // An arm without a parallelogram rod (no bar with an axial stiffness) has nothing to stretch or rock on.
            "effects.bar_elasticity" | "effects.bar_rocking" => {
                base.f64s("arm.bars_axial_stiffness_n_m").map_or(true, |k| k.iter().all(|&k| k == 0.0))
            }
            "effects.braking_resistor_heating" => !base.bool("effects.dc_link").unwrap(),
            "effects.base_compliance" => {
                let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
                machine.equilibrium(&base.f64s("start.pose").unwrap(), &mut state, &mut torque);
                machine.frame_momentum(&state).is_none()
            }
            "effects.base_reaction" => !base.bool("effects.base_compliance").unwrap(),
            _ => false,
        } || UNREAD.contains(&(place, e))
            || CANNOT_ACT.contains(&(place, e));
    let effects: Vec<String> = effects
        .into_iter()
        .filter(|e| !skipped.contains(&e.as_str()) && !(alone && e == "effects.shared_dc_link") && !idle(e))
        .collect();
    // A switch that acts only in a setting the base has not is switched from that setting, in both runs: the belt's
    // wrap sets how many teeth hold against a tooth jump, and the drive's current limit acts where it gives less
    // torque than the motor (the gantries' drives give 10.9 A, 4.9 N m, far above the weak drive's). The drive's
    // overload acts where the current stays above its rating for the image's time (10 s against a cycle of a few,
    // with the weak drive far below its rating), so its drive has the weak drive's peak current I_p as its maximum,
    // a quarter of it rated, I_p for 10 ms from the rated load in an image of 50 ms: it trips at
    // 16 - 15 exp(-0.2) = 3.719, which I_p (16) reaches from cold in -0.05 ln(1 - 3.719 / 16) = 13 ms at the peak,
    // as in sim-machines' control test.
    let current = |share: f64| {
        share * base.f64("drive.peak_torque_nm").unwrap() / base.f64("motor.torque_constant_nm_a").unwrap()
    };
    let capped = [format!("ratings.drive_max_current_a = {:?}", current(0.8))];
    let peak = current(1.0);
    let overload = [
        format!("ratings.drive_max_current_a = {peak:?}"),
        format!("ratings.drive_rated_current_a = {:?}", 0.25 * peak),
        format!("ratings.drive_base_load_current_a = {:?}", 0.85 * 0.25 * peak),
        "ratings.drive_overload_time_constant_s = 0.05".into(),
        "ratings.drive_max_current_time_s = 0.01".into(),
    ];
    // The switches of 14 November 2026, as sim-machines' control test flips them: the braking resistor warms only
    // where it burns, so its chopper switches in just above the (low) bus; fine interpolation acts between profile
    // cycles, at a profile cycle of 2 ms against the position loop's 1 ms; the arm tube's inertia goes into the arms'
    // bending (effects.link_elasticity); the iron loss is what the stall current's copper loss has more than the
    // rated current's, none where a motor's two are equal and on either side where its catalogue prints them apart
    // (the 1FK2105-4AF's 4.65 A against 4.35 A), so both runs set the stall current a fifth above the rated one; and the
    // shipped friction feedforward has no torque in its characteristic, so it gets 0.05 N m.
    let resistor =
        [format!("ratings.braking_threshold_v = {:?}", 1.05 * base.f64("drive.bus_voltage_v").unwrap_or(0.0))];
    let stall = [format!("motor.stall_current_a = {:?}", 1.2 * base.f64("motor.rated_current_a").unwrap())];
    let characteristic = [format!(
        "drive.friction_feedforward_torque_nm = {:?}",
        vec![0.05; base.f64s("drive.friction_feedforward_speed_rad_s").map_or(0, |v| v.len())]
    )];
    let through: [(&str, &[String]); 10] = [
        ("effects.belt_wrap", &["effects.belt_tooth_jump = true".into()]),
        ("effects.drive_current_limit", &capped),
        ("effects.drive_overload", &overload),
        ("effects.braking_resistor_heating", &resistor),
        ("effects.fine_interpolation", &["profile.cycle_s = 2.0e-3".into()]),
        ("effects.arm_tube_inertia", &["effects.link_elasticity = true".into()]),
        ("effects.iron_loss", &stall),
        ("effects.friction_feedforward", &characteristic),
        ("effects.link_bending_reaction", &["effects.link_bending = true".into()]),
        ("effects.belt_pulley_conduction", &["effects.part_heating = true".into()]),
    ];
    // The 0.5 s before the switch run once per config, as two runs that must agree; each switch starts both of its runs
    // from a snapshot of them (`Sim::restore`, bit for bit). Run anew for every switch they took most of the six-axis
    // arm's 10 minutes and more (15 November 2026).
    let mut warmed: Vec<(Vec<&String>, sim_components::Snapshot)> = Vec::new();
    // Every switch without an effect, not the first alone.
    let mut unchanged = Vec::new();
    for effect in effects {
        let mut base = base.clone();
        let settings: Vec<&String> = through.iter().filter(|(e, _)| *e == effect).flat_map(|(_, s)| s.iter()).collect();
        for setting in &settings {
            base.set_text(setting).unwrap();
        }
        let mut runners = [Runner::new(entry, &base).unwrap(), Runner::new(entry, &base).unwrap()];
        if let Some((_, snapshot)) = warmed.iter().find(|(s, _)| *s == settings) {
            for runner in &mut runners {
                runner.sim.restore(snapshot).unwrap();
            }
        } else {
            let mut events = [Vec::new(), Vec::new()];
            for (runner, events) in runners.iter_mut().zip(&mut events) {
                runner.handle(Request::Command(Command::StartCycle), events);
                runner.advance(0.5, events);
            }
            assert!(
                samples(&events[0]) == samples(&events[1]) && samples(&events[0]).len() == 500,
                "{}: {effect}: {} and {} samples, the same: {}",
                entry.id,
                samples(&events[0]).len(),
                samples(&events[1]).len(),
                samples(&events[0]) == samples(&events[1])
            );
            warmed.push((settings, runners[0].sim.snapshot()));
        }

        let mut flipped = base.clone();
        flipped.set_text(&format!("{effect} = {}", !base.bool(&effect).unwrap())).unwrap();
        let mut answer = Vec::new();
        runners[1].handle(Request::Reconfigure(flipped), &mut answer);
        assert!(matches!(answer[..], [Event::Configured(Ok(_))]), "{}: {effect} was refused: {answer:?}", entry.id);

        let mut changed = false;
        while !changed && runners[0].sim.time() < 0.5 + limit {
            let mut step = [Vec::new(), Vec::new()];
            runners[0].advance(1e-3, &mut step[0]);
            runners[1].advance(1e-3, &mut step[1]);
            changed = samples(&step[0]) != samples(&step[1]);
        }
        if !changed {
            unchanged.push(effect);
        }
    }
    assert!(
        unchanged.is_empty(),
        "{}: switching {unchanged:?} changed nothing within one cycle of {limit:.2} s",
        entry.id
    );
}
per_machine!(switching_an_effect_changes_the_traces_within_one_cycle);

/// Effect switches a machine's config has but the machine does not read, by the machine's place in `MACHINES` (no
/// machine is named outside its crate), as sim-machines' control test lists them: the four-arm delta's arm tube
/// inertia, the disc cam's and the two indexing tables' process force and the first gantry's yaw (read by machine files'
/// gantries only).
const UNREAD: [(usize, &str); 5] = [
    (7, "effects.arm_tube_inertia"),
    (21, "effects.process_force"),
    (28, "effects.process_force"),
    (29, "effects.process_force"),
    (0, "effects.gantry_yaw"),
];

/// Effect switches that cannot act in the test's weak-drive cycle on a machine, as sim-machines' control test lists them:
/// the palletiser's motors and drives are named per motor, and the catalogue's replace the weak drive and the low bus;
/// the flying saw never gets fast enough for the voltage limit; the disc cam's cycle stays within the weak drive's torque.
/// And here, where the bus gives three quarters of the default cycle's top back EMF (`demanding`): the SCARA of parallel
/// arms, whose weak drive moves it slower than its default cycle, never meets the voltage limit, so neither that switch
/// nor field weakening changed anything within a cycle (14 November 2026). A crane's (31) weak drive keeps 1.5
/// times the hoist's holding torque, 7.8 N m, for its bridge and trolley too, which its short positioning cycle (0.2 m
/// at 0.4 m/s2) asks some 0.6 N m of (16 November 2026). Its hook stays 2.85 m high or more in the cycle, its load
/// never down on the floor (crane.floor_height_m 0.5). On machine 30 a run with the voltage limit or field
/// weakening off from its start is the same bit for bit; they passed here only because a reload set its coils' temperatures back to 0
/// (22 December 2026). A belt conveyor's friction (35) stops it before its drive has to brake, and a planar motor's coils (36)
/// take more to hold the mover up than its axes brake with, on one link: no braking resistor ever burns. Nor does its 48 V
/// link limit it: its coils of 1.8 ohm take 6.6 V to hold the mover up and some 5 V to push it along x with the weak drive.
/// A wafer arm (23) keeps its cycle on the weak drive's 0.3 N m within the 100 V at its derived winding; on 0.6 N m or a 40 V
/// link the voltage limit acts from its first 0.12 s (25 December 2026).
/// Its arms' gears stay below the first knee of their stiffness, 7 N m, and the arm on a track (25) never gets fast enough
/// for the voltage limit (27 December 2026).
const CANNOT_ACT: [(usize, &str); 22] = [
    (23, "effects.gearbox_stiffness_curve"),
    (25, "effects.voltage_limit"),
    (25, "effects.field_weakening"),
    (23, "effects.voltage_limit"),
    (23, "effects.field_weakening"),
    (36, "effects.voltage_limit"),
    (36, "effects.field_weakening"),
    (35, "effects.braking_resistor_heating"),
    (36, "effects.braking_resistor_heating"),
    (30, "effects.voltage_limit"),
    (30, "effects.field_weakening"),
    (31, "effects.floor_contact"),
    (31, "effects.torque_limit"),
    (17, "effects.torque_limit"),
    (17, "effects.voltage_limit"),
    (17, "effects.field_weakening"),
    (17, "effects.drive_current_limit"),
    (16, "effects.voltage_limit"),
    (16, "effects.field_weakening"),
    (21, "effects.torque_limit"),
    (4, "effects.voltage_limit"),
    (4, "effects.field_weakening"),
];

/// Effects that act all the time show up at once: within one position-loop cycle of 1 ms.
fn switching_friction_off_changes_the_traces_within_a_millisecond(entry: &'static MachineEntry) {
    let cfg = entry.config();
    let mut runner = Runner::new(entry, &cfg).unwrap();
    let mut events = Vec::new();
    runner.handle(Request::Command(Command::StartCycle), &mut events);
    runner.advance(0.5, &mut events);
    // The friction of a guide (the delta has none: its joints' friction acts at the arms).
    let Some(friction) = runner.sim.signal_infos().iter().position(|s| s.id.ends_with(".friction")) else {
        return;
    };
    assert!(
        samples(&events).last().unwrap()[friction].abs() > 1.0,
        "{}: not sliding at the moment of the switch",
        entry.id
    );

    let mut off = cfg.clone();
    off.set_text("effects.guide_friction = false").unwrap();
    let state_before = runner.sim.state.clone();
    runner.handle(Request::Reconfigure(off), &mut events);
    assert_eq!(runner.sim.state, state_before, "{}: the switch disturbed the running state", entry.id);
    let mut next = Vec::new();
    runner.advance(1e-3, &mut next);
    assert_eq!(samples(&next).len(), 1);
    assert_eq!(samples(&next)[0][friction], 0.0, "{}", entry.id);
}
per_machine!(switching_friction_off_changes_the_traces_within_a_millisecond);

/// Pause and slow motion: the thread paces the simulation, the core never sees the wall clock. Only what holds on a
/// busy machine is asserted: the simulation never runs ahead of the wall clock (at speed 1 at most the wall time, at
/// 0.1 a tenth of it, each plus 50 ms for the pacing step and a sample in flight), it sends nothing while paused, and it
/// goes on after the pause; how much it does in a given wall time is left out (a loaded machine gave 0 samples in 0.4 s).
#[test]
fn the_session_runs_in_real_time_and_can_pause_and_slow_down() {
    let session = Session::start(MACHINES[0], &MACHINES[0].config()).unwrap();
    let times = || -> Vec<f64> {
        let times: Vec<f64> = samples(&session.drain()).iter().map(|s| s[0]).collect();
        assert!(times.windows(2).all(|w| w[1] > w[0]), "time went backwards");
        times
    };
    // Waits up to 10 s for a sample later than `after`; its time.
    let first_after = |after: f64| -> f64 {
        let start = Instant::now();
        loop {
            if let Some(&t) = times().last().filter(|t| **t > after) {
                return t;
            }
            assert!(start.elapsed() < Duration::from_secs(10), "no sample after {after} s within 10 s");
            std::thread::sleep(Duration::from_millis(10));
        }
    };
    let mut mark = Instant::now();
    let mut last = first_after(f64::NEG_INFINITY);
    // Over a wall interval the simulation goes at most `speed` times as far.
    let ahead_check = |speed: f64, wall: Duration, last: &mut f64, mark: &mut Instant| {
        std::thread::sleep(wall);
        // The next interval counts from before the samples are taken: held up in between, the simulation goes on.
        let taken = Instant::now();
        let got = times();
        let elapsed = std::mem::replace(mark, taken).elapsed().as_secs_f64();
        if let Some(&now) = got.last() {
            assert!(
                now - *last <= speed * elapsed + 0.05,
                "{} s simulated in {elapsed} s of wall time at speed {speed}",
                now - *last
            );
            *last = now;
        }
    };
    ahead_check(1.0, Duration::from_millis(400), &mut last, &mut mark);

    session.send(Request::Speed(0.1));
    std::thread::sleep(Duration::from_millis(100));
    mark = Instant::now();
    if let Some(&t) = times().last() {
        last = t;
    }
    ahead_check(0.1, Duration::from_millis(400), &mut last, &mut mark);

    session.send(Request::Pause(true));
    std::thread::sleep(Duration::from_millis(100));
    let at_pause = times().last().copied().unwrap_or(last);
    std::thread::sleep(Duration::from_millis(200));
    assert!(times().is_empty(), "samples arrived while paused");
    session.send(Request::Pause(false));
    session.send(Request::Speed(1.0));
    assert!(first_after(at_pause) > at_pause);

    session.send(Request::Command(Command::MoveTo(vec![])));
    let start = Instant::now();
    while !session.drain().iter().any(|e| matches!(e, Event::Refused("error-target-out-of-range", _))) {
        assert!(start.elapsed() < Duration::from_secs(10), "no refusal within 10 s");
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Better traces: a time window, freezing, statistics per trace, readable units and CSV export.
#[test]
fn scopes_have_a_window_freeze_statistics_and_export() {
    use sim_app::model::display_scale;
    let mut model = Model::new(MACHINES[0], "en");
    model.command(Command::StartCycle);
    let start = Instant::now();
    while model.history.len() < 1500 && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(model.history.len() >= 1500);

    // The window shows the last second only.
    model.window_s = 1.0;
    let rows: Vec<f64> = model.visible_rows().map(|r| r[0]).collect();
    assert!(rows.len() > 900 && rows.len() <= 1002, "{} rows in a one-second window", rows.len());
    assert!(rows.last().unwrap() - rows[0] <= 1.0 + 1e-9);

    // Statistics are those of the visible rows.
    let torque = model.session.signals.iter().position(|s| s.quantity_key == "quantity-torque").unwrap();
    model.set_frozen(true);
    let values: Vec<f64> = model.visible_rows().map(|r| r[torque]).collect();
    let stats = model.stats(torque).unwrap();
    assert_eq!(stats.min, values.iter().copied().fold(f64::INFINITY, f64::min));
    assert_eq!(stats.max, values.iter().copied().fold(f64::NEG_INFINITY, f64::max));
    assert!((stats.rms - (values.iter().map(|v| v * v).sum::<f64>() / values.len() as f64).sqrt()).abs() < 1e-12);

    // Frozen traces stay as they are while the simulation runs on.
    let frozen_end = *rows.last().unwrap();
    std::thread::sleep(Duration::from_millis(200));
    model.poll();
    // On a busy machine 0.2 s of wall time may bring no sample: wait for one.
    let start = Instant::now();
    while model.history.back().unwrap()[0] <= frozen_end && start.elapsed() < PATIENCE {
        std::thread::sleep(Duration::from_millis(5));
        model.poll();
    }
    assert!(
        model.visible_rows().last().unwrap()[0] <= frozen_end + 0.2
            && model.history.back().unwrap()[0] > model.visible_rows().last().unwrap()[0]
    );

    // Export writes what the scopes show, in the background.
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("traces.csv");
    model.export_traces(&path);
    wait_for_exports(&mut model);
    let csv = std::fs::read_to_string(&path).unwrap();
    assert_eq!(csv.lines().count(), 1 + model.visible_rows().count());
    assert_eq!(csv.lines().next().unwrap().split(',').count(), model.session.signals.len());
    assert_eq!(model.messages.last().unwrap().0, "ui-exported");
    model.set_frozen(false);
    assert!(model.visible_rows().last().unwrap()[0] > frozen_end);

    // 40 micrometres read as 40 um, not as 0.00004 m.
    assert_eq!(display_scale(4e-5, "m"), (1e6, "µ"));
    assert_eq!(display_scale(0.016, "m"), (1e3, "m"));
    assert_eq!(display_scale(250.0, "rad/s"), (1.0, ""));
    assert_eq!(display_scale(0.5, ""), (1.0, ""));
}

/// Tuning help in the app: step and frequency response of an axis, measured in the background
/// with the parameters as they are, and changing when a gain is changed; with them the modes over the axis's stroke.
#[test]
fn tuning_measures_the_axis_with_the_current_gains() {
    let mut model = Model::new(MACHINES[0], "en");
    let measure = |model: &mut Model| {
        model.run_tuning(0);
        assert!(model.tuning_running());
        let start = Instant::now();
        while model.tuning_running() && start.elapsed() < PATIENCE {
            model.poll();
            std::thread::sleep(Duration::from_millis(20));
        }
        let tuning = model.tuning.take().expect("the tuning job returned nothing");
        // The modes over X at the start height (z = 0.35 m), as the machine reports them there: at every place at least
        // two (the frame's and the belts', up to four with the lean and Z), lowest first, the lowest between 15 and
        // 25 Hz; the middle place at x = 0.5 m.
        let machine = (model.entry.build)(&model.config).unwrap();
        let (at, modes) = &tuning.modes[sim_app::model::MODE_POINTS / 2];
        assert!(
            tuning.modes.len() == sim_app::model::MODE_POINTS
                && tuning.modes.iter().all(|(_, m)| {
                    m.len() >= 2 && m.windows(2).all(|w| w[0].hz <= w[1].hz) && m[0].hz > 15.0 && m[0].hz < 25.0
                }),
            "{:?}",
            tuning.modes
        );
        assert!((at - 0.5).abs() < 1e-12 && *modes == machine.modes(&[0.5, 0.35]), "{at}: {modes:?}");
        (tuning.step.rise_time, tuning.bandwidth.unwrap())
    };
    let (rise, band) = measure(&mut model);
    // Kv = 45 1/s: 7.2 Hz of the position loop alone; the velocity loop's integral part widens it (19.1 Hz).
    assert!(band > 4.0 && band < 25.0 && rise > 0.0, "bandwidth {band} Hz, rise time {rise} s");
    model.set_param("drive.kv_1_s", toml::Value::Float(100.0));
    let (faster_rise, wider_band) = measure(&mut model);
    assert!(
        faster_rise < 0.8 * rise && wider_band > 1.1 * band,
        "Kv doubled: {rise} -> {faster_rise} s, {band} -> {wider_band} Hz"
    );
}

/// Polls until the analysis jobs have answered, whatever they say (`PATIENCE`).
#[track_caller]
fn wait_for_jobs(model: &mut Model) {
    let start = Instant::now();
    while model.analysis_running() && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(!model.analysis_running(), "the analysis did not finish");
}

/// Polls until the CSV files being written in the background are written.
#[track_caller]
fn wait_for_exports(model: &mut Model) {
    let start = Instant::now();
    while model.exporting() && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(!model.exporting(), "the export did not finish");
}

/// Polls until the analysis jobs have answered, with a result and no complaint.
#[track_caller]
fn wait_for_analysis(model: &mut Model) {
    wait_for_jobs(model);
    assert!(model.messages.iter().all(|m| m.0.starts_with("limit-")), "{:?}", model.messages);
}

fn number(cell: &str) -> f64 {
    cell.parse().unwrap_or_else(|_| panic!("not a number: {cell}"))
}

/// The cells of the row that starts with `label`, after the label.
fn row<'a>(table: &'a [Vec<String>], label: &str) -> &'a [String] {
    &table.iter().find(|row| row[0] == label).unwrap_or_else(|| panic!("no row {label:?} in {table:?}"))[1..]
}

/// A cell shows this value, to the digits the tables give: four digits and at most three decimals, and
/// three digits for a value below 0.01 or from 100 000 up. An infinite value is shown as such (a winding that runs away,
/// `settled_rise`, uses an infinite share of its rating).
fn shows(cell: &str, value: f64) -> bool {
    if value.is_infinite() {
        return number(cell) == value;
    }
    let digits = value.abs() < 0.01 || value.abs() >= 1e5;
    (number(cell) - value).abs() <= if digits { 0.01 * value.abs() } else { 0.00051 * value.abs().max(1.0) }
}

/// Polls while the machine in the app runs for `seconds` of its own time.
fn simulate(model: &mut Model, seconds: f64) {
    let until = model.history.back().map_or(0.0, |row| row[0]) + seconds;
    let start = Instant::now();
    while model.history.back().is_none_or(|row| row[0] < until) && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// Where a signal of the machine in the app stands: the middle of the span it covers while the machine runs on for one
/// period of its lowest mode at `pose` (`Machine::resonance_hz`; the newest value where it reports none). A load that
/// swings free pulls the axis that carries it to and fro by its drive's give: the crane's undamped swing, 0.35 Hz on
/// its rope, puts up to 1.5 mm on the bridge after two moves whose swings add up (half the span over a period after the
/// path back, measured on the library over the swing's phase at the path's start, 0.06 to 1.49 mm), and the app starts a
/// path at the phase its analysis took to answer in, wall time. The middle of that span stands within 0.033 mm of the
/// same place whatever the phase. In the app (the path back started 1.4 s of the machine's time later than the test
/// runs it) the bridge stood 1.364 mm off home 0.2 s after the unreadable line, the middle of its span 0.001 mm. At
/// most 5 s: the crane's longest rope, 4.5 m, swings in 4.3 s.
fn standing(model: &mut Model, id: &str, pose: &[f64]) -> f64 {
    let machine = (model.entry.build)(&model.config).unwrap();
    let period =
        machine.resonance_hz(pose).filter(|hz| hz.is_finite() && *hz > 0.0).map_or(0.0, |hz| (1.0 / hz).min(5.0));
    let from = model.history.back().unwrap()[0];
    simulate(model, period);
    let column = model.session.signals.iter().position(|s| s.id == id).unwrap_or_else(|| panic!("no signal {id}"));
    let rows = model.history.iter().skip(model.history.first_at(from));
    let (low, high) =
        rows.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), row| (l.min(row[column]), h.max(row[column])));
    0.5 * (low + high)
}

/// The newest value of a signal in the app.
fn latest(model: &Model, id: &str) -> f64 {
    model.history.back().unwrap()
        [model.session.signals.iter().position(|s| s.id == id).unwrap_or_else(|| panic!("no signal {id}"))]
}

/// The part fields with the first of them filled.
fn parts_of(first: &[&str]) -> [String; sim_app::model::PARTS.len()] {
    std::array::from_fn(|i| first.get(i).copied().unwrap_or_default().to_string())
}

fn temp_file(entry: &MachineEntry, name: &str) -> String {
    std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("{}-app-{name}", entry.id))
        .to_str()
        .unwrap()
        .to_string()
}

/// The paths of the parts of this kind ("motor", "drive") the config names per motor, `parts.<motor>.<part>` (the
/// palletiser's motors and S210s, since 13 November 2026): their catalogue values come over the config's own
/// (`catalog::motor_config`), so a value set in `[motor]` or `[ratings]` reaches only motors that name no such part.
fn named_per_motor(cfg: &Config, part: &str) -> Vec<String> {
    let named = |path: &String| matches!(path.split('.').collect::<Vec<_>>()[..], ["parts", _, p] if p == part);
    cfg.leaves().into_iter().map(|(path, _)| path).filter(named).collect()
}

/// The machine's config, with a cycle of more than ten moves cut to its first four in the model and in it, for the tests
/// that analyse it dozens of times: a stacker crane's double cycle takes 35 s, 30 s to compute, and the optimiser ran past its
/// 15 minutes on it. As sim-machines' effect tests have it.
fn with_few_moves(model: &mut Model) -> Config {
    let mut cfg = model.entry.config();
    let moves = cfg.array("cycle.segment").cloned().unwrap_or_default();
    if moves.len() > 10 {
        let few = toml::Value::Array(moves[..4].to_vec());
        model.set_param("cycle.segment", few.clone());
        cfg.set("cycle.segment", few).unwrap();
    }
    cfg
}

/// The machine with one motor and the fewest bounded values, so that a search over the bounds stays short: since 13
/// November 2026 the platforms hung in cables have fewer (17 against the linear motor's 19), on four and eight motors
/// whose cycle takes five to nine times as long to compute.
fn fewest_bounds() -> &'static MachineEntry {
    let motors = |e: &MachineEntry| (e.build)(&e.config()).unwrap().motors().len();
    let bounded = |e: &MachineEntry| sim_components::analysis::bounds(&e.config()).unwrap().len();
    MACHINES.iter().copied().filter(|e| motors(e) == 1).min_by_key(|e| bounded(e)).unwrap()
}

/// The app shows what the command line computes: the analysed cycle with its headline numbers, the load on
/// each motor and one row per check, for every machine, in the background while the machine runs on, and
/// in both languages. The numbers are those of the analysis functions.
fn the_cycle_is_analysed_and_judged_in_the_app(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    let cfg = with_few_moves(&mut model);
    assert!(model.cycle_tables().is_empty());
    model.run_analysis(Analysis::Cycle);
    assert!(model.analysis_running());
    let before = model.history.len();
    wait_for_analysis(&mut model);
    // The simulation goes on beside the analysis (on a loaded machine its next sample can come after it).
    let start = Instant::now();
    while model.history.len() <= before && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(model.history.len() > before, "{}: the simulation stood still meanwhile", entry.id);
    // That seen, it stands for the rest (`the_app_optimises_the_cycle_and_applies_the_settings`).
    model.set_paused(true);

    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    let load = sim_components::analysis::analyse_cycle(&mut sim).unwrap();
    let verdicts = sim_components::analysis::verdicts(&cfg, &load).unwrap();
    let tables = model.cycle_tables();
    let [summary, motors, checks] = &tables[..] else { panic!("{} tables", tables.len()) };
    // One figure per row: cycle time, path error and dwell error in mm, lowest belt tension, and what
    // `sim-cli analyze` prints beside them: slack time, radial load, guide load and guide life.
    assert_eq!(summary[0], ["Figure", "Value"]);
    let life = sim_components::analysis::guide_life_km(&cfg, &load);
    let expected = [
        ("Cycle time [s]", Some(load.duration)),
        ("Path error, peak [mm]", Some(load.path_error_peak * 1e3)),
        ("Off target while dwelling, peak [mm]", Some(load.dwell_error_peak * 1e3)),
        ("Lowest belt tension [N]", load.belt_tension.map(|t| t.0)),
        ("Time with a slack belt section [s]", load.belt_slack_time),
        ("Radial load on a pulley shaft, peak [N]", load.radial_load_peak),
        ("Highest guide load [N]", load.guide_load.map(|g| g.0)),
        ("Guide life by the catalogue formula [km]", life),
        ("Guide life at the cycle's mean speed [h]", sim_components::analysis::guide_life_h(&cfg, &load)),
    ];
    // The belt machines have every belt figure, and the guide figures where their config rates the parts (guides,
    // pulley bearings, belt teeth: the gantries' do, the linear delta's EGC-80 axes are not in the catalogue, and it
    // tells its guides' load per carriage only); a machine without belts, pulleys and guides (the delta) has the first
    // three.
    let belted = !sim.machine.belt_sections().is_empty();
    // Rated since 13 November 2026, the linear delta's guides are still loaded per carriage only.
    let rated = entry.config().get("ratings.guide_dynamic_load_rating_n").is_ok() && load.guide_load.is_some();
    if belted {
        assert!(
            expected[..6].iter().all(|(_, value)| value.is_some()) && load.radial_load_peak.unwrap() > 100.0,
            "{}: {expected:?}",
            entry.id
        );
        assert!(
            !rated || (expected[6..].iter().all(|(_, value)| value.is_some()) && life.unwrap() > 1.0),
            "{}: {expected:?}",
            entry.id
        );
    }
    // And where the tool turns (an axis in rad, since 13 November 2026), its path and dwell errors in mrad.
    let turns = load.path_angle_error_peak > 0.0 || load.dwell_angle_error_peak > 0.0;
    let turned = [
        ("Path error of the turn, peak [mrad]", turns.then_some(load.path_angle_error_peak * 1e3)),
        ("Turned off target while dwelling, peak [mrad]", turns.then_some(load.dwell_angle_error_peak * 1e3)),
    ];
    let expected: Vec<(&str, Option<f64>)> =
        expected.into_iter().chain(turned).filter(|(_, value)| value.is_some()).collect();
    assert!(expected.len() >= 3);
    // And below them, a row each, the effects of the real machine that are switched off.
    let left = sim_components::full_physics::left_out(entry, &cfg).unwrap();
    let left = sim_components::full_physics::left_out_lines(&left, &model.tr);
    assert_eq!(summary.len(), 1 + expected.len() + left.len(), "{}: {summary:?}", entry.id);
    assert!(summary[1 + expected.len()..].iter().map(|r| &r[1]).eq(&left), "{}: {summary:?}", entry.id);
    // A guide life above `marks::LIFE_CAP_H` hours is shown as such, not as a figure.
    let cap = sim_components::marks::LIFE_CAP_H;
    for (label, value) in expected {
        let (cell, value) = (&row(summary, label)[0], value.unwrap());
        let capped = label == "Guide life at the cycle's mean speed [h]" && value > cap;
        assert!(
            if capped { *cell == format!("> {cap:e}") } else { shows(cell, value) },
            "{}: {label} {value:?} in {summary:?}",
            entry.id
        );
    }
    // One row per figure and one column per motor: peak, RMS and cubic-mean torque, winding rise, energy
    // drawn and fed back, the braking resistor's energy and mean power, the highest DC link voltage, the energy
    // fed back into the mains ("–" without the regenerative supply), and since the motor and drive model of
    // 14 November the housing's rise and the drive's overload image (zero with their switches off, as shipped):
    // 1 + 12 rows.
    assert_eq!(motors[0][0], "Figure");
    assert_eq!(
        motors[0][1..],
        model.session.motors.iter().map(|info| model.tr.tr(info.key).to_string()).collect::<Vec<_>>()
    );
    // And the lives in hours and the belt's tooth load, which both gantries' default configs have (not the
    // gearing's, which their cycles never take above its rated torque, nor the motor bearings', as their belts pull on a
    // gearbox); the delta has the gearbox's lives alone, a machine without a rated gearbox (the screw's coupling, the
    // linear delta's direct drives) none.
    let lives = {
        let (cfg, m) = (entry.config(), &load.motors[0]);
        let figures = [
            sim_components::analysis::pulley_bearing_life_h(&cfg, m),
            sim_components::analysis::gearbox_life_h(&cfg, m),
            sim_components::analysis::gearbox_gearing_life_h(&cfg, m),
            sim_components::analysis::motor_bearing_life_h(&cfg, m),
            sim_components::analysis::belt_tooth_utilisation(&cfg, m).unwrap(),
        ];
        figures.iter().filter(|l| l.is_some()).count()
    };
    assert_eq!(motors.len(), if belted && rated { 16 } else { 13 + lives }, "{}", entry.id);
    // No shipped machine has the regenerative supply on: its row reads "–", the switch it needs on hover (`off_cell`).
    assert!(row(motors, "Fed back into the mains [J]").iter().all(|cell| cell.starts_with('\u{2013}')), "{motors:?}");
    for (k, m) in load.motors.iter().enumerate() {
        let figures = [
            ("Peak torque [N m]", m.peak_torque),
            ("RMS torque [N m]", m.rms_torque),
            ("Cubic-mean torque [N m]", m.cubic_mean_torque),
            ("Winding rise [K]", m.winding_rise),
            ("Energy drawn [J]", m.energy_in),
            ("Energy fed back [J]", m.energy_regenerated),
            ("Highest DC link voltage [V]", m.peak_dc_link_voltage),
        ];
        for (label, value) in figures {
            assert!(value > 0.0 && shows(&row(motors, label)[k], value), "{}: {label} {value} in {motors:?}", entry.id);
        }
        // The cubic mean is weighted with the speed and the RMS with the time, so the first is not always the larger,
        // as checked here until 14 November 2026: the winches of the spatial platform in eight cables hold their
        // cables' tension at rest (1.51 N m against an RMS of 1.64 N m on its first).
        assert!(
            m.peak_dc_link_voltage > entry.config().f64("drive.bus_voltage_v").unwrap(),
            "{}: motor {k}: DC link {} V",
            entry.id,
            m.peak_dc_link_voltage
        );
        assert!(
            shows(&row(motors, "Braking resistor, energy [J]")[k], m.resistor_energy)
                && shows(&row(motors, "Braking resistor, mean power [W]")[k], m.resistor_energy / load.duration)
        );
        let cfg = entry.config();
        let lives = [
            (
                "Pulley shaft bearing, modified rating life [h]",
                sim_components::analysis::pulley_bearing_life_h(&cfg, m),
            ),
            ("Gearbox planet bearings, life [h]", sim_components::analysis::gearbox_life_h(&cfg, m)),
            (
                "Gearbox gearing, fatigue life above the rated torque [h]",
                sim_components::analysis::gearbox_gearing_life_h(&cfg, m),
            ),
            (
                "Belt tooth load, share of its rating",
                sim_components::analysis::belt_tooth_utilisation(&cfg, m).unwrap(),
            ),
        ];
        let gearing = lives[2].0;
        for (label, value) in
            lives.into_iter().filter(|(label, value)| (belted && rated && *label != gearing) || value.is_some())
        {
            assert!(shows(&row(motors, label)[k], value.unwrap()), "{}: {label} {value:?} in {motors:?}", entry.id);
        }
    }
    // One row per check: label, motor, value, limit, result, as the library judges it (every shipped config passes
    // since 14 November 2026; the D3 failed `settling` with its economy gearbox before).
    // Then a row per check the config asks for that has no figure (`marks::not_judged`), with its reason as result: not
    // judged, or answered by the machine's construction (one carriage on one guide cannot run into itself).
    let unjudged = sim_components::marks::not_judged(entry, &cfg, verdicts.iter().map(|v| (v.check, v.motor))).unwrap();
    assert_eq!(checks.len(), 1 + verdicts.len() + unjudged.len());
    assert_eq!(checks[0], ["Check", "Motor", "Value", "Limit", "Result", "Limit from", "Note"]);
    for (row, n) in checks[1 + verdicts.len()..].iter().zip(&unjudged) {
        let said = if n.is_answer() { "cannot happen" } else { "not judged" };
        assert!(row[2].is_empty() && row[4].starts_with(said), "{row:?}");
        assert_eq!(row[0], model.tr.tr(&model.check_key(n.check, n.motor)));
    }
    // The top bar's summary counts them: never "All N checks pass" with a check not judged (it said so before 13
    // December 2026).
    let counts = model.cycle_marks.as_ref().unwrap().counts;
    let open = sim_components::marks::open(&unjudged);
    assert_eq!(counts.not_judged, open, "{}", entry.id);
    assert_eq!(counts.text(&model.tr).starts_with("All "), open == 0 && counts.fail == 0, "{}", entry.id);
    for (row, v) in checks[1..].iter().zip(&verdicts) {
        assert_eq!(row[0], model.tr.tr(&model.check_key(v.check, v.motor)));
        assert!(model.tr.has(&format!("check-{}", v.check)), "no label for {}", v.check);
        assert_eq!(row[1].is_empty(), v.motor.is_none());
        // To the digits the tables give (an arm's wrist motor uses 0.011 of its curve, shown with three decimals).
        // A life above 1e6 h is shown as such (`marks::LIFE_CAP_H`), not as a figure.
        let capped = sim_components::marks::life_above_cap(v);
        assert!(
            (if capped { row[2] == "> 1e6" } else { shows(&row[2], v.value) }) && shows(&row[3], v.limit),
            "{row:?} against {v:?}"
        );
        assert_eq!(row[4], if v.ok { "ok" } else { "FAIL" });
        assert!(!row[5].is_empty(), "every limit has a source: {row:?}");
    }
    assert!(
        checks.iter().any(|row| row[0] == "Winding rise, settled [K]")
            && checks.iter().any(|row| row[0] == "Off target while dwelling [m]")
    );

    // A motor too weak for the cycle fails its check, in the words of the chosen language. With effects.iron_loss (on
    // since 14 November 2026) the winding settles at its rated rise at the stall current, so that is the weak one; a
    // motor named per motor would come over both (`named_per_motor`). The palletiser's own [motor] in place of its
    // named ones trips its drives on the way, which the app says beside the checks.
    model.set_language("de");
    for path in named_per_motor(&model.config, "motor") {
        model.set_param(&path, toml::Value::String(String::new()));
    }
    model.set_param("motor.rated_current_a", toml::Value::Float(0.02));
    if model.config.get("motor.stall_current_a").is_ok() {
        model.set_param("motor.stall_current_a", toml::Value::Float(0.02));
    }
    model.run_analysis(Analysis::Cycle);
    wait_for_jobs(&mut model);
    // So weak a winding heats without end on most machines: its rise is infinite, which the app names
    // (`verdict-not-finite`; `sim-cli verdicts` of the planar delta with both currents at 0.02 A prints motor-thermal inf).
    let noted =
        |m: &(&str, String)| m.0.starts_with("limit-") || m.0 == "ui-analysis-tripped" || m.0 == "verdict-not-finite";
    assert!(model.messages.iter().all(noted), "{}: {:?}", entry.id, model.messages);
    let checks = &model.cycle_tables()[2];
    assert_eq!(checks[0][0], "Prüfung");
    assert!(
        checks.iter().any(|row| row[0].starts_with("Übertemperatur der Wicklung") && row[4] == "NICHT BESTANDEN"),
        "{checks:?}"
    );
    model.clear_analysis();
    assert!(model.cycle_tables().is_empty());
}
per_machine!(the_cycle_is_analysed_and_judged_in_the_app);

/// With the regenerative supply switched on in the app, its tables show what the analysis computes: per motor the energy
/// fed back into the mains, the two line module checks, and the rows "fed back into the mains" and "line module loss"
/// of the energy budget; in German too.
fn the_regenerative_supply_shows_in_the_apps_tables(entry: &'static MachineEntry) {
    // Every machine on a thread of its own: one after the other, the 22 of 14 November 2026 took over 7 minutes alone.
    let mut model = Model::new(entry, "en");
    // The machine in the app stands meanwhile (`the_app_optimises_the_cycle_and_applies_the_settings`).
    model.set_paused(true);
    model.set_param("effects.regenerative_supply", toml::Value::Boolean(true));
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let cfg = model.config.clone();
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap()).unwrap();
    let tables = model.cycle_tables();
    let (motors, checks) = (&tables[1], &tables[2]);
    // On a shared link the motors that hold a floating mover up take what the others brake with (a planar motor's 25 W of
    // copper loss against a few watts): nothing gets to the mains, or a few mJ of a peak.
    let rows = &load.budget.as_ref().unwrap().rows;
    let copper = rows.iter().filter(|r| r.id.starts_with("copper."));
    let held: f64 = copper.map(|r| r.energy).sum::<f64>() / load.duration;
    let braking: f64 = load.motors.iter().map(|m| m.peak_regenerated_power).sum();
    let none = rows.iter().all(|r| r.id != "mains" || r.energy == 0.0);
    let taken = cfg.bool("effects.shared_dc_link").unwrap() && braking < held && none;
    for (k, m) in load.motors.iter().enumerate() {
        assert!(
            (m.mains_energy > 0.0 || taken && m.mains_energy == 0.0)
                && shows(&row(motors, "Fed back into the mains [J]")[k], m.mains_energy),
            "{}: {motors:?}",
            entry.id
        );
    }
    assert!(
        ["Line module, mean power either way [W]", "Line module, highest power either way [W]"]
            .iter()
            .all(|label| checks.iter().filter(|row| row[0] == *label && row[4] == "ok").count() == load.motors.len()),
        "{}: {checks:?}",
        entry.id
    );
    let budget = load.budget.unwrap();
    let shown = model.budget_table().unwrap();
    for (id, label) in [
        ("mains", "Drive · Fed back into the mains"),
        ("line_module", "Drive · Line module loss, drawing and feeding back"),
    ] {
        let energy = budget.rows.iter().find(|r| r.id == id).unwrap().energy;
        if id == "mains" && taken {
            assert!(
                energy == 0.0 && shown.iter().all(|cells| cells[0] != label),
                "{}: {energy} in {shown:?}",
                entry.id
            );
            continue;
        }
        assert!(energy > 0.0 && shows(&row(&shown, label)[0], energy), "{}: {label} {energy} in {shown:?}", entry.id);
    }
    model.set_language("de");
    assert!(row(&model.cycle_tables()[1], "Ins Netz zurückgespeist [J]").len() == load.motors.len());
    let german = model.budget_table().unwrap();
    assert!(german.iter().any(|cells| cells[0].ends_with("In das Netz zurückgespeist")) != taken);
}
per_machine!(the_regenerative_supply_shows_in_the_apps_tables);

/// A DC link without the regenerative supply: the budget has the rows the analysis counts, with the line module's loss
/// (it draws through the rectifier whether or not it feeds back) and no `mains` row, and the app's table and flow
/// diagram show one row and one bar per row that is not zero: the table the supply, those rows and what is left over,
/// the flow diagram two more than the rows (supply, shaft work) and one per side for what that side leaves over.
fn a_dc_link_without_regeneration_shows_the_budget_rows_it_has(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    model.set_paused(true);
    model.set_param("effects.dc_link", toml::Value::Boolean(true));
    model.set_param("effects.regenerative_supply", toml::Value::Boolean(false));
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let cfg = model.config.clone();
    let budget = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap())
        .unwrap()
        .budget
        .unwrap();
    let id = |id: &str| budget.rows.iter().find(|r| r.id == id).map(|r| r.energy);
    assert!(id("line_module").is_some_and(|e| e > 0.0) && id("mains").is_none(), "{}: {:?}", entry.id, budget.rows);
    let nonzero = budget.rows.iter().filter(|r| r.energy != 0.0).count();
    let shown = model.budget_table().unwrap();
    assert_eq!(shown.len(), 3 + nonzero, "{}: {shown:?}", entry.id);
    assert_eq!(rows_named(&shown, "Line module loss, drawing and feeding back"), 1, "{}: {shown:?}", entry.id);
    let [first, second, third] = model.budget_flows().unwrap();
    let electrical_rest = budget.electrical_unaccounted();
    let rests = [electrical_rest, budget.unaccounted() - electrical_rest].iter().filter(|e| **e != 0.0).count();
    assert_eq!(first.len() + second.len() + third.len(), 2 + nonzero + rests, "{}", entry.id);
}
per_machine!(a_dc_link_without_regeneration_shows_the_budget_rows_it_has);

/// The sensitivity ranking in the app: the values the config gives bounds, each run at its low and its high
/// bound, strongest first, the top rows shown with the parameter panel's names.
fn the_app_ranks_the_uncertain_parameters(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    assert!(model.sensitivity_table().is_none());
    with_few_moves(&mut model);
    model.run_analysis(Analysis::Sensitivity);
    wait_for_analysis(&mut model);
    let bounds = sim_components::analysis::bounds(&model.config).unwrap();
    let (nominal, rows) = model.sensitivity.as_ref().unwrap();
    assert_eq!(rows.len(), bounds.len(), "{}", entry.id);
    assert!(
        rows.windows(2).all(|w| w[0].strength(nominal) >= w[1].strength(nominal)) && rows[0].strength(nominal) > 0.01,
        "{}",
        entry.id
    );
    let table = model.sensitivity_table().unwrap();
    assert_eq!((table.len(), table[0].len()), (9, 6), "{}: {table:?}", entry.id);
    assert_eq!(table[0][0], "Parameter");
    for (shown, row) in table[1..].iter().zip(rows) {
        // "Belt · Pretension [N]": group and parameter as the parameter panel names them, a table within a table by
        // both names ("motor.4" is "group-motor-4", bounded on the D4 and the SCARA of parallel arms since 13 November
        // 2026).
        let (group, leaf) = row.path.rsplit_once('.').unwrap();
        let group = group.replace('.', "-");
        assert_eq!(
            shown[0],
            format!("{} · {}", model.tr.tr(&format!("group-{group}")), model.tr.tr(&format!("param-{leaf}")))
        );
        // To the digits the tables give: a bound of four digits below 0.01 (2.909e-4, since 13 November 2026) shows
        // three.
        assert!(shows(&shown[1], row.bounds.0) && shows(&shown[2], row.bounds.1), "{shown:?} against {row:?}");
        let peak = row.changes(nominal);
        assert_eq!(shown[3], format!("{:+.1} / {:+.1}", peak[0] * 100.0, peak[1] * 100.0));
    }
}
per_machine!(the_app_ranks_the_uncertain_parameters);

/// The optimiser in the app: cycle time before and after and the settings it would change; applying them
/// puts them into the config and the running simulation, whose cycle is then as short as promised. From cold, in the app
/// and here: the cycle times and how the settings are shown and applied are judged, nothing thermal, and the warm start
/// runs each of the optimiser's cycles once more.
fn the_app_optimises_the_cycle_and_applies_the_settings(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    // The machine in the app stands meanwhile, and takes the settings all the same: the live simulations of the 22
    // machines (14 November 2026) alone want more processors than there are, the slowest a whole one each.
    model.set_paused(true);
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    let mut cfg = with_few_moves(&mut model);
    model.run_analysis(Analysis::Optimise);
    // The optimiser starts only from a cycle that passes every verdict (the D3's did not before 14 November 2026).
    cfg.set_text("effects.thermal_warm_start = false").unwrap();
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap()).unwrap();
    let judged = sim_components::analysis::verdicts(&cfg, &load).unwrap();
    if !judged.iter().all(|v| v.ok) {
        wait_for_jobs(&mut model);
        // The refusal has a key of its own (`error-cycle-fails-already`), with the failing checks as its detail.
        let refusal = model.messages.iter().find(|m| m.0 == "error-cycle-fails-already");
        assert!(refusal.is_some_and(|m| !m.1.is_empty()), "{}: {:?}", entry.id, model.messages);
        // Shown by the checks' labels, not their ids ("residual-sway").
        let shown = model.tr.tr_arg("error-cycle-fails-already", &refusal.unwrap().1);
        let failing: Vec<_> = judged.iter().filter(|v| !v.ok).collect();
        let label = |check: &str| model.tr.tr(&model.check_key(check, None)).to_string();
        assert!(failing.iter().any(|v| shown.contains(&label(v.check))), "{}: {shown}", entry.id);
        for v in failing.iter().filter(|v| !label(v.check).contains(v.check)) {
            assert!(!shown.contains(v.check), "{}: the id {} is shown: {shown}", entry.id, v.check);
        }
        return;
    }
    // At least 5 % shorter; 2 % where the cycle as configured leaves less than a tenth of the settling tolerance, which
    // a faster move uses up (the screw's 46 of 50 um: 2.9 % shorter by acceleration and jerk alone).
    // A machine without an axis in m has "settling-angle" in its place (`analysis::verdicts`).
    let settling = judged.iter().find(|v| v.check == "settling" || v.check == "settling-angle");
    let shorter = if settling.is_some_and(|s| s.value > 0.9 * s.limit) { 0.98 } else { 0.95 };
    // And no more than a motor's heating allows: it goes as the torque squared, the torque that accelerates as 1 / T^2,
    // so a cycle T shorter by the factor f heats by 1 / f^4 (the torque against gravity does not grow, which leaves a
    // little more). The four-arm delta's motor 1, whose arm lies along the traverse, is at 90.2 % of its thermal limit
    // as configured: 0.902^(1/4) = 0.9745, 2.6 % shorter (the optimiser finds 0.720 to 0.698 s, 99.6 %; 1.1 times the
    // axes' limits 139.6 %). Every other machine is below 0.95^4 = 81.5 % (the flying saw's 40 % the most, 15 Nov).
    let heated = judged.iter().filter(|v| v.check == "motor-thermal").map(|v| v.value / v.limit).fold(0.0, f64::max);
    let shorter = f64::max(shorter, heated.powf(0.25));
    wait_for_analysis(&mut model);
    let table = model.optimised_table().unwrap();
    let found = model.optimised.clone().unwrap();
    assert_eq!(table[0], ["Setting", "Before", "After"]);
    assert_eq!(table[1][0], "Cycle time [s]");
    let (before, after) = (number(&table[1][1]), number(&table[1][2]));
    assert!(
        after < shorter * before && (before - cycle_time(entry, &cfg)).abs() < 2e-3,
        "{}: {before} s to {after} s",
        entry.id
    );
    let cycle = found.changes.iter().filter(|c| c.0 == "cycle.segment").count();
    let lift_rows = found.lifts.len() + found.lifts.iter().filter(|l| l.via.is_some()).count();
    // Where the tool turns (since 13 November 2026) a row of how far it turned off target while dwelling, after the
    // dwell error.
    let head = 3 + usize::from(found.before.dwell_angle_error_peak > 0.0);
    assert!(
        !found.changes.is_empty() && table.len() == head + found.changes.len() - cycle + lift_rows,
        "{}: {table:?}",
        entry.id
    );
    assert!(
        table[head..].iter().all(|row| row[1] != row[2] && !row[0].contains("param-") && !row[0].contains("effect-")),
        "{table:?}"
    );

    // An edit made since the optimiser ran: its settings, absolute values, used to be written over it
    // without a word. Now nothing is applied, with a message, until the edit is taken back.
    let key = payload_key(&model.config);
    let payload = model.config.f64(key).unwrap();
    model.set_param(key, toml::Value::Float(payload + 0.5));
    model.apply_optimised();
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-analysis-stale"), "{}", entry.id);
    assert!(model.optimised_table().is_some());
    for (path, before, _) in &found.changes {
        assert_eq!(&model.config.get(path).unwrap().to_string(), before, "{path} was applied over a changed config");
    }
    model.set_param(key, toml::Value::Float(payload));

    model.apply_optimised();
    assert!(model.optimised_table().is_none());
    for (path, _, value) in &found.changes {
        assert_eq!(&model.config.get(path).unwrap().to_string(), value, "{path}");
    }
    let applied = cycle_time(entry, &model.config);
    // Within one profile cycle of 2 ms, that cycle included: the cycle time is counted in whole profile cycles, and a
    // last bit in the arm's first inverse solution can move the end by one (3.896 s against 3.894 s on 15 November 2026).
    assert!((applied - after).abs() < 2e-3 + 1e-9, "{}: {applied} s applied, {after} s found", entry.id);
    // The running simulation took the config: no refusal comes back.
    std::thread::sleep(Duration::from_millis(100));
    model.poll();
    assert!(
        model.messages.iter().all(|m| m.0.starts_with("limit-") || m.0 == "ui-analysis-stale"),
        "{:?}",
        model.messages
    );
    for (path, _, value) in &found.changes {
        assert_eq!(&model.config.get(path).unwrap().to_string(), value, "{path}");
    }
}
per_machine!(the_app_optimises_the_cycle_and_applies_the_settings);

/// Waits until `done` of the job's progress moved: it is running its batch of runs.
#[track_caller]
fn wait_for_first_run(model: &mut Model, progress: &sim_components::analysis::Progress) {
    let start = Instant::now();
    while progress.done.load(Relaxed) == 0 && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(progress.done.load(Relaxed) > 0, "the job did not run a batch");
}

/// Waits up to `patience` until the job's thread has ended: it held a clone of the progress, which it lets go of last.
#[track_caller]
fn wait_for_thread_end(progress: &std::sync::Arc<sim_components::analysis::Progress>, patience: Duration) {
    let start = Instant::now();
    while std::sync::Arc::strong_count(progress) > 1 && start.elapsed() < patience {
        std::thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(std::sync::Arc::strong_count(progress), 1, "the job's thread is still running");
}

/// A cycle analysis with a thousand sampled bands (thousands of cycles) is cancelled once its first runs are done: it is
/// not running long before it would have finished (its runs done are far fewer than planned), the model says that it
/// was cancelled, the results from before stay as they were, and the thread ends.
#[test]
fn a_cancelled_analysis_ends_early_and_keeps_the_earlier_results() {
    let entry = fewest_bounds();
    let job = JobRef::Analysis(Analysis::Cycle);
    let mut model = Model::new(entry, "en");
    model.set_paused(true);
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let before = (model.cycle_tables(), model.bands.is_some());
    assert!(!before.0.is_empty());
    (model.inputs.bands, model.inputs.samples) = (true, 1000);
    let started = Instant::now();
    model.run_analysis(Analysis::Cycle);
    let progress = model.job_progress(job).expect("the job is running");
    wait_for_first_run(&mut model, &progress);
    // At least one cycle's time: the thread may finish the runs under way after the cancel, one per worker.
    let first_run = started.elapsed();
    let cancelled_at = Instant::now();
    model.cancel_job(job);
    wait_for_jobs(&mut model);
    let (done, total) = (progress.done.load(Relaxed), progress.total.load(Relaxed));
    assert!(done < total && total >= 1000, "{done} of {total} runs were done");
    assert!(cancelled_at.elapsed() < Duration::from_secs(600), "took {:?} to end", cancelled_at.elapsed());
    assert_eq!(model.messages.last(), Some(&("ui-job-cancelled", String::new())), "{:?}", model.messages);
    assert_eq!((model.cycle_tables(), model.bands.is_some()), before);
    assert!(model.job_progress(job).is_none());
    // The thread stops, not runs its thousand cycles to the end (which the model's answer alone would not show).
    wait_for_thread_end(&progress, first_run * 10 + Duration::from_secs(2));
}

/// Without a cancel the job gives its result, as before, and has done all the runs it planned.
#[test]
fn an_analysis_that_is_not_cancelled_gives_its_result_and_counts_all_its_runs() {
    let mut model = Model::new(fewest_bounds(), "en");
    model.set_paused(true);
    model.inputs.bands = true;
    model.run_analysis(Analysis::Cycle);
    let progress = model.job_progress(JobRef::Analysis(Analysis::Cycle)).expect("the job is running");
    wait_for_analysis(&mut model);
    let (done, total) = (progress.done.load(Relaxed), progress.total.load(Relaxed));
    assert!(total > 0 && done == total, "{done} of {total}");
    // (The cancel flag itself is set by then: a `Job` cancels itself when dropped, also after its answer was taken.)
    assert!(model.bands.is_some(), "{:?}", model.messages);
    assert!(!model.messages.iter().any(|m| m.0 == "ui-job-cancelled"), "{:?}", model.messages);
}

/// Switching the machine, or opening another config file, cancels the jobs under way: their flags are set, the model
/// has no job left, and the threads end (the jobs' results have nowhere to go).
#[test]
fn switching_the_machine_cancels_the_jobs_under_way() {
    let entry = fewest_bounds();
    let other = MACHINES.iter().copied().find(|m| m.id != entry.id).unwrap();
    let mut model = Model::new(entry, "en");
    model.set_paused(true);
    (model.inputs.bands, model.inputs.samples) = (true, 1000);
    model.run_analysis(Analysis::Cycle);
    model.trace_bands();
    let analysis = model.job_progress(JobRef::Analysis(Analysis::Cycle)).unwrap();
    let traces = model.job_progress(JobRef::Bands).unwrap();
    model.set_machine(other);
    let done = |p: &sim_components::analysis::Progress| p.done.load(Relaxed);
    let at_switch = (done(&analysis), done(&traces));
    assert!(analysis.cancel.load(Relaxed) && traces.cancel.load(Relaxed));
    assert!(!model.analysis_running());
    // Stopped, not run to their end (uncancelled, both end within a minute here, so time alone does not show it): after
    // the switch at most one more run per worker thread is done, of a thousand.
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    wait_for_thread_end(&analysis, PATIENCE);
    wait_for_thread_end(&traces, PATIENCE);
    assert!(done(&analysis) <= at_switch.0 + threads, "{} runs done, {} at the switch", done(&analysis), at_switch.0);
    assert!(done(&traces) <= at_switch.1 + threads, "{} traces done, {} at the switch", done(&traces), at_switch.1);
    // The same where another config file replaces the machine's.
    model.set_machine(entry);
    model.run_analysis(Analysis::Cycle);
    let again = model.job_progress(JobRef::Analysis(Analysis::Cycle)).unwrap();
    let path = std::env::temp_dir().join("cancel_on_open_config.toml");
    std::fs::write(&path, other.default_config).unwrap();
    assert_eq!(model.entry.id, entry.id);
    model.open_config(path.to_str().unwrap());
    std::fs::remove_file(&path).ok();
    assert!(again.cancel.load(Relaxed));
    let at_open = done(&again);
    wait_for_thread_end(&again, PATIENCE);
    assert!(done(&again) <= at_open + threads, "{} runs done, {at_open} at the opening", done(&again));
}

/// The kinematics comparison tries every catalogue motor on the task (thousands of cycles over the machines); it runs
/// its candidates on the job's threads, so a cancel stops it once its first runs are done: no candidate starts after.
#[test]
fn a_cancelled_kinematics_comparison_stops() {
    use sim_app::search_views::ViewJob;
    let job = JobRef::View(ViewJob::Kinematics);
    let mut model = Model::new(MACHINES[0], "en");
    model.set_paused(true);
    model.inputs.search.task_file =
        concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/pick-place-task.toml").to_string();
    model.views.start(ViewJob::Kinematics, model.entry, &model.config, &model.inputs);
    let progress = model.job_progress(job).expect("the comparison is running");
    wait_for_first_run(&mut model, &progress);
    model.cancel_job(job);
    model.poll();
    assert!(!model.views.running(ViewJob::Kinematics), "the model let go of the job");
    let (done, total) = (progress.done.load(Relaxed), progress.total.load(Relaxed));
    assert!(done < total, "{done} of {total} runs were done");
    // The candidates under way end, no new one starts: at most one more per worker thread (on 16 threads 21 of 96 were
    // done at the cancel and the thread ended 3 s later; uncancelled it runs all 96).
    wait_for_thread_end(&progress, PATIENCE);
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    assert!(
        progress.done.load(Relaxed) <= done + threads,
        "{} of {total} done in the end",
        progress.done.load(Relaxed)
    );
}

/// An unstable loop (an absurd position gain) leaves verdict values that are not finite: the app says so, once for the
/// analysis, with the key the components' translations have; the default config does not say it.
#[test]
fn an_analysis_with_values_that_are_not_finite_says_so_once() {
    let entry = MACHINES.iter().copied().find(|m| m.config().f64("drive.kv_1_s").is_ok()).unwrap();
    let said = |model: &Model| model.messages.iter().filter(|m| m.0 == "verdict-not-finite").count();
    let mut model = Model::new(entry, "en");
    model.set_paused(true);
    model.run_analysis(Analysis::Cycle);
    wait_for_jobs(&mut model);
    assert_eq!(said(&model), 0, "{:?}", model.messages);
    model.config.set_text("drive.kv_1_s = 20000.0").unwrap();
    model.run_analysis(Analysis::Cycle);
    wait_for_jobs(&mut model);
    assert_eq!(said(&model), 1, "{:?}", model.messages);
    for _ in 0..5 {
        model.poll();
    }
    assert_eq!(said(&model), 1, "{:?}", model.messages);
    assert!(model.tr.has("verdict-not-finite"));
}

/// The optimiser's lower lifts in the app: with `profile.min_clearance_m` = 0.1 m the two lifts of the machine with two axes go from
/// 0.35 m to 0.15 m (see `the_optimiser_lowers_the_lifts_to_the_clearance_and_saves_the_hand_calculated_time`); the table
/// has a row per lift, in both languages, and "Apply" writes the new cycle into the config.
#[test]
fn the_app_shows_and_applies_lower_lifts() {
    let entry = MACHINES.iter().copied().find(|e| e.config().f64s("start.pose").unwrap().len() == 2).unwrap();
    let mut model = Model::new(entry, "en");
    model.set_param("profile.min_clearance_m", toml::Value::Float(0.1));
    // From cold: the lifts are judged, nothing thermal, and the warm start runs each of the optimiser's cycles once more.
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    model.run_analysis(Analysis::Optimise);
    wait_for_analysis(&mut model);
    let table = model.optimised_table().unwrap();
    for segments in ["2, 3, 4", "5, 6, 1"] {
        let row = table
            .iter()
            .find(|row| row[0] == format!("Lift height, segments {segments} [m]"))
            .unwrap_or_else(|| panic!("{table:?}"));
        assert!(number(&row[1]) == 0.35 && (number(&row[2]) - 0.15).abs() < 1e-9, "{row:?}");
    }
    model.set_language("de");
    assert!(model.optimised_table().unwrap().iter().any(|row| row[0] == "Hubhöhe, Abschnitte 2, 3, 4 [m]"));
    model.apply_optimised();
    let lifted = model
        .config
        .array("cycle.segment")
        .unwrap()
        .iter()
        .filter(|s| (s["target"][1].as_float().unwrap() - 0.15).abs() < 1e-12)
        .count();
    assert_eq!(lifted, 4);
}

/// Disable and Enable from the app: disabled, no motor has current and a move is refused with the reason;
/// enabled again, the drives hold and the move runs.
fn the_drives_can_be_disabled_and_enabled_from_the_app(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    let torques: Vec<usize> =
        model.session.signals.iter().enumerate().filter(|(_, s)| s.id.ends_with(".torque")).map(|(i, _)| i).collect();
    assert_eq!(torques.len(), model.session.motors.len());
    let run = |model: &mut Model, seconds: f64| {
        let until = model.history.back().map_or(0.0, |row| row[0]) + seconds;
        let start = Instant::now();
        while model.history.back().is_none_or(|row| row[0] < until) && start.elapsed() < PATIENCE {
            model.poll();
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    let pushing = |model: &Model, last: usize| {
        model.history.iter().rev().take(last).any(|row| torques.iter().any(|&i| row[i] != 0.0))
    };
    model.command(Command::StartCycle);
    run(&mut model, 0.5);
    assert!(pushing(&model, 100), "{}: no torque in the cycle", entry.id);

    // Disabled, no motor has current: what torque is left is a coasting rotor's iron drag (`Drive::disabled_step`).
    let currents: Vec<usize> = (model.session.signals.iter().enumerate())
        .filter(|(_, s)| s.id.starts_with("motor.") && s.id.ends_with(".current"))
        .map(|(i, _)| i)
        .collect();
    assert_eq!(currents.len(), model.session.motors.len());
    // What the simulation had ahead of the last sample read here is still from before the command: read on until none is.
    model.poll();
    model.command(Command::Disable);
    let flowing =
        |model: &Model| model.history.iter().rev().take(100).any(|row| currents.iter().any(|&i| row[i] != 0.0));
    let asked = Instant::now();
    while flowing(&model) && asked.elapsed() < PATIENCE {
        run(&mut model, 0.1);
    }
    run(&mut model, 0.1);
    assert!(!flowing(&model), "{}: current while disabled", entry.id);
    model.command(Command::MoveTo(model.target.clone()));
    // The refusal comes back from the simulation's thread; on a slow machine after more than 0.1 s of simulated
    // time, so wait for it (10 s at most) rather than for the clock.
    let asked = Instant::now();
    while !model.messages.iter().any(|m| m.0 == "error-disabled") && asked.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(5));
    }
    run(&mut model, 0.1);
    assert_eq!(
        model.messages.iter().filter(|m| m.0 == "error-disabled").count(),
        1,
        "{}: {:?}",
        entry.id,
        model.messages
    );

    // Enabled, the move back to the start pose is accepted and takes torque.
    model.command(Command::Enable);
    model.command(Command::MoveTo(model.target.clone()));
    run(&mut model, 0.3);
    assert!(pushing(&model, 100), "{}: no torque after enabling", entry.id);
    assert_eq!(
        model.messages.iter().filter(|m| m.0.starts_with("error-")).count(),
        1,
        "{}: {:?}",
        entry.id,
        model.messages
    );
}
per_machine!(the_drives_can_be_disabled_and_enabled_from_the_app);

/// A config value the simulation refuses went into the model's config and stayed there: every later edit was
/// sent with it and refused too, each with the same message again. Now the config goes back to the last one
/// the simulation took, and a message that repeats the last one is not added.
#[test]
fn a_refused_config_value_is_rolled_back_and_reported_once() {
    let mut model = Model::new(MACHINES[0], "en");
    let good = model.config.f64("drive.velocity_cycle_s").unwrap();
    let wait = |model: &mut Model| {
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(300) {
            model.poll();
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    let errors = |model: &Model| model.messages.iter().filter(|m| m.0.starts_with("error-")).count();
    // The simulation answers from its own thread: on a loaded machine later than any fixed wait.
    let until = |model: &mut Model, done: &dyn Fn(&Model) -> bool| {
        let start = Instant::now();
        while !done(model) {
            assert!(start.elapsed() < PATIENCE, "no answer: {:?}", model.messages);
            model.poll();
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    model.set_param("drive.velocity_cycle_s", toml::Value::Float(1.0e-4));
    until(&mut model, &|model| errors(model) == 1);
    wait(&mut model);
    assert_eq!(model.config.f64("drive.velocity_cycle_s").unwrap(), good, "the refused value stayed in the config");
    assert_eq!(errors(&model), 1, "{:?}", model.messages);
    // The next edit is taken.
    model.set_param("mass.payload_kg", toml::Value::Float(3.5));
    wait(&mut model);
    assert_eq!((model.config.f64("mass.payload_kg").unwrap(), errors(&model)), (3.5, 1), "{:?}", model.messages);
    // The same refusal again goes back to the config with that edit, and does not pile up.
    model.set_param("drive.velocity_cycle_s", toml::Value::Float(1.0e-4));
    until(&mut model, &|model| model.config.f64("drive.velocity_cycle_s").unwrap() == good);
    wait(&mut model);
    assert_eq!(
        (model.config.f64("mass.payload_kg").unwrap(), model.config.f64("drive.velocity_cycle_s").unwrap()),
        (3.5, good)
    );
    assert_eq!(errors(&model), 1, "{:?}", model.messages);
    // Two edits on the way at once, the first of them refused: the second goes with it, as it was sent with
    // the refused value in it, and the config is again the one the simulation runs.
    model.set_param("drive.velocity_cycle_s", toml::Value::Float(1.0e-4));
    model.set_param("mass.payload_kg", toml::Value::Float(4.5));
    until(&mut model, &|model| model.config.f64("mass.payload_kg").unwrap() == 3.5);
    wait(&mut model);
    assert_eq!(
        (model.config.f64("mass.payload_kg").unwrap(), model.config.f64("drive.velocity_cycle_s").unwrap()),
        (3.5, good)
    );
    // And a second edit that puts the refused value right before the refusal is back: it is taken, and the
    // config shows it, not the config the refusal went back to.
    model.set_param("drive.velocity_cycle_s", toml::Value::Float(1.0e-4));
    model.set_param("drive.velocity_cycle_s", toml::Value::Float(2.0 * good));
    wait(&mut model);
    assert_eq!(
        (model.config.f64("mass.payload_kg").unwrap(), model.config.f64("drive.velocity_cycle_s").unwrap()),
        (3.5, 2.0 * good)
    );
    // A refused command twice over is one message as well.
    let refused = |model: &Model| model.messages.iter().filter(|m| m.0 == "error-target-out-of-range").count();
    model.command(Command::MoveTo(Vec::new()));
    model.command(Command::MoveTo(Vec::new()));
    until(&mut model, &|model| refused(model) > 0);
    wait(&mut model);
    assert_eq!(refused(&model), 1, "{:?}", model.messages);
}

/// The worst corner of the bounds, as `sim-cli verdicts --bands --worst` gives it: with both options on, the cycle
/// analysis also searches it (`verdict_worst`) and shows per check the worst value found, its limit, the result
/// and which bounded values are at their high and which at their low bound; in both languages. Without the option,
/// or without the bands, there is no such table. On the machine with the fewest bounded values (some 300 cycles).
/// The bands beside it come from the search's first runs (`verdict_worst_and_bands`, whose bands are those of
/// `verdict_bands`: `the_worst_corner_search_finds_the_hand_calculated_corner` checks that).
#[test]
fn the_app_searches_the_worst_corner_of_the_bounds() {
    use sim_components::analysis::{bounds, verdict_worst_and_bands};
    let entry = fewest_bounds();
    let mut model = Model::new(entry, "en");
    // From cold, in the app and below: how the search is shown is judged here, nothing thermal, and the warm start runs
    // each of its cycles once more.
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    model.inputs.worst = true;
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    assert!(model.worst_table().is_none(), "searched without the bands");
    model.inputs.bands = true;
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let mut cfg = entry.config();
    cfg.set_text("effects.thermal_warm_start = false").unwrap();
    let bounded = bounds(&cfg).unwrap();
    let (worst, bands, _) = verdict_worst_and_bands(entry, &cfg, &bounded).unwrap();
    let table = model.worst_table().unwrap();
    assert_eq!(table[0], ["Check", "Motor", "Worst value", "Limit", "Result", "At the high bound", "At the low bound"]);
    assert_eq!(table.len(), 1 + worst.len());
    for (row, w) in table[1..].iter().zip(&worst) {
        assert_eq!(row[0], model.tr.tr(&model.check_key(w.verdict.check, w.verdict.motor)));
        assert!(
            shows(&row[2], w.verdict.value)
                && shows(&row[3], w.verdict.limit)
                && row[4] == if w.verdict.ok { "ok" } else { "FAIL" },
            "{row:?} against {w:?}"
        );
        // Every bounded value at a bound is named once, at that bound; one as configured is not named.
        for (bound, high) in bounded.iter().zip(&w.high) {
            let named = |cell: &str| cell.split(", ").any(|path| path == bound.0);
            assert!(
                named(&row[5]) == (*high == Some(true)) && named(&row[6]) == (*high == Some(false)),
                "{}: {row:?}",
                bound.0
            );
        }
    }
    let tables = model.cycle_tables();
    assert_eq!(tables[3].len(), 1 + bands.len());
    for (row, band) in tables[3][1..].iter().zip(&bands) {
        // The share as the app shows it, cut at four decimals (`Band::share_shown`): 1 of 45 is 2.22 %.
        assert!(
            shows(&row[2], band.low) && shows(&row[3], band.high) && shows(&row[5], 100.0 * band.share_shown(4)),
            "{row:?} against {band:?}"
        );
    }
    model.set_language("de");
    assert_eq!(
        model.worst_table().unwrap()[0][2..],
        ["Ungünstigster Wert", "Grenze", "Ergebnis", "An der oberen Grenze", "An der unteren Grenze"]
    );
    model.inputs.worst = false;
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    assert!(model.worst_table().is_none());
}

/// Verdicts with error bands, as `sim-cli verdicts --bands` gives them: with the option on, the cycle analysis
/// also runs the cycle with every bounded value at its bounds, and every check gets the lowest and highest
/// value it took and the worst-case result. A result is marked when the config has changed since.
fn the_checks_get_error_bands_in_the_app(entry: &'static MachineEntry) {
    // The app runs the same code for every machine: that its bands are those of the library is checked on the machine
    // with the fewest bounded values, and on every machine that the tables show the bands the app found.
    banded_in_the_app(entry, entry.id == fewest_bounds().id);
}
per_machine!(the_checks_get_error_bands_in_the_app);

/// `the_checks_get_error_bands_in_the_app` on one machine, with `library` against `verdict_bands` and
/// `verdict_bands_sampled`. From cold, in the app and here: how the bands are shown is judged, nothing thermal, and
/// the warm start runs each of their cycles once more.
fn banded_in_the_app(entry: &'static MachineEntry, library: bool) {
    use sim_components::analysis::{bounds, verdict_bands, verdict_bands_sampled};
    let mut model = Model::new(entry, "en");
    // The machine in the app stands meanwhile (`the_app_optimises_the_cycle_and_applies_the_settings`).
    model.set_paused(true);
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    let mut cfg = with_few_moves(&mut model);
    model.inputs.bands = true;
    model.run_analysis(Analysis::Cycle);
    assert!(
        model.running(Analysis::Cycle) && !model.running(Analysis::Sensitivity) && !model.has_result(Analysis::Cycle)
    );
    wait_for_analysis(&mut model);
    assert!(model.has_result(Analysis::Cycle));
    cfg.set_text("effects.thermal_warm_start = false").unwrap();
    let bands = if library {
        verdict_bands(entry, &cfg, &bounds(&cfg).unwrap()).unwrap()
    } else {
        model.bands.clone().unwrap()
    };
    // A fourth table beside the three of the cycle: per check and motor the band and the worst-case result.
    let tables = model.cycle_tables();
    let [_, _, checks, banded] = &tables[..] else { panic!("{} tables", tables.len()) };
    assert_eq!(checks[0].len(), 7);
    assert_eq!(banded[0], ["Check", "Motor", "Lowest", "Highest", "Worst case", "Runs passed [%]", "Limit"]);
    assert_eq!(banded.len(), 1 + bands.len(), "{}", entry.id);
    for (row, band) in banded[1..].iter().zip(&bands) {
        assert_eq!(row[0], model.tr.tr(&model.check_key(band.verdict.check, band.verdict.motor)));
        assert_eq!(
            (row[1].is_empty(), row[4].as_str()),
            (band.verdict.motor.is_none(), if band.ok { "ok" } else { "FAIL" })
        );
        // The share as the app shows it, cut at four decimals (`Band::share_shown`): 1 of 45 is 2.22 %.
        assert!(
            shows(&row[2], band.low) && shows(&row[3], band.high) && shows(&row[5], 100.0 * band.share_shown(4)),
            "{row:?} against {band:?}"
        );
        assert!(band.low <= band.verdict.value && band.verdict.value <= band.high);
    }
    // The bounds move the checks: a band is not a line.
    assert!(bands.iter().any(|band| band.high > 1.05 * band.low), "{}: {bands:?}", entry.id);
    // The gearbox's peak torque, or the motor's where no gearbox is rated: more friction needs more torque, so its band
    // has a width, and it passes in the worst case (checked on the command line's bands until 14 November 2026).
    let peak = if cfg.get("ratings.gearbox_max_torque_nm").is_ok() { "gearbox-peak" } else { "motor-peak" };
    let band = bands.iter().find(|b| b.verdict.check == peak).unwrap();
    assert!(band.high > 1.02 * band.low && band.ok, "{}: {band:?}", entry.id);
    model.set_language("de");
    assert_eq!(
        model.cycle_tables()[3][0][2..],
        ["Kleinster Wert", "Größter Wert", "Ungünstigster Fall", "Bestandene Läufe [%]", "Grenze"]
    );
    model.set_language("en");
    assert_eq!(model.band_samples, 0);

    // The result is of the config it was computed for, and says so once that has changed.
    assert!(!model.outdated(Analysis::Cycle));
    let key = payload_key(&model.config);
    let payload = model.config.f64(key).unwrap();
    model.set_param(key, toml::Value::Float(payload + 0.5));
    assert!(model.outdated(Analysis::Cycle) && !model.outdated(Analysis::Search));
    model.set_param(key, toml::Value::Float(payload));
    assert!(!model.outdated(Analysis::Cycle));
    // With a number of samples the bands are those of `verdict_bands_sampled` with the seed 1.
    model.inputs.samples = 6;
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let sampled = if library {
        verdict_bands_sampled(entry, &cfg, &bounds(&cfg).unwrap(), 6, 1).unwrap()
    } else {
        model.bands.clone().unwrap()
    };
    let tables = model.cycle_tables();
    assert_eq!((model.band_samples, tables[3].len()), (6, 1 + sampled.len()), "{}", entry.id);
    for (row, band) in tables[3][1..].iter().zip(&sampled) {
        assert!(
            shows(&row[2], band.low) && shows(&row[3], band.high) && shows(&row[5], 100.0 * band.share_shown(4)),
            "{row:?} against {band:?}"
        );
    }
    assert!(sampled.iter().zip(&bands).any(|(sampled, alone)| sampled.high != alone.high), "{}", entry.id);
    // Without the option there are the three tables again.
    model.inputs.bands = false;
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    assert_eq!(model.cycle_tables().len(), 3);
}

/// The motor search in the app, as `sim-cli search`: the motors whose article number starts as asked, each
/// on the cycle, ranked as the library ranks them; a button per row that names the motor in the running
/// config; and inputs that cannot be searched are refused with a message.
fn the_app_searches_motors_and_names_one_in_the_config(entry: &'static MachineEntry) {
    use sim_components::catalog::search_motors;
    let series = "1FK2104";
    // What the running simulation says of a motor too weak for the machine: its limits, and on an arm that falls with it
    // the drive's trip (its DC link takes what the falling arm feeds back).
    let weak = |m: &(&str, String)| m.0.starts_with("limit-") || m.0 == "ui-drive-tripped";
    let mut model = Model::new(entry, "en");
    // The machine in the app stands meanwhile (`the_app_optimises_the_cycle_and_applies_the_settings`); it takes a named motor all the same.
    model.set_paused(true);
    // From cold, in the app and in the library's search below: what is judged is how the motors are ranked, shown and
    // named, nothing thermal, and the warm start runs each candidate's cycle once more.
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    let mut cold = with_few_moves(&mut model);
    cold.set_text("effects.thermal_warm_start = false").unwrap();
    assert!(model.search_table().is_none());
    model.inputs.supply = "110v".into();
    model.run_analysis(Analysis::Search);
    assert!(!model.analysis_running());
    assert_eq!(model.messages.last(), Some(&("ui-search-bad-supply", "110v".to_string())));
    model.inputs.supply = "400v".into();
    model.inputs.series = "9XX".into();
    model.run_analysis(Analysis::Search);
    wait_for_jobs(&mut model);
    assert_eq!(model.messages.last(), Some(&("ui-search-none", "9XX".to_string())));
    assert!(model.search_table().is_none() && !model.has_result(Analysis::Search));
    model.messages.clear();

    // A linear motor machine is offered the linear motors of a supply (since 13 November 2026), not the rotary ones:
    // the Siemens 1FN3 at the S120.
    let (series, supply) =
        if model.config.get("linear_motor").is_ok() { ("1FN3050", "s120") } else { (series, "400v") };
    (model.inputs.series, model.inputs.supply) = (series.into(), supply.into());
    model.run_analysis(Analysis::Search);
    wait_for_analysis(&mut model);
    let found = search_motors(entry, &cold, supply, &|article| article.starts_with(series), None);
    let table = model.search_table().unwrap();
    assert_eq!(
        table[0],
        [
            "Motor",
            "Gearbox",
            "Axis",
            "Motor and gearbox [kg]",
            "Installed mass [kg]",
            "Result",
            "Tightest check",
            "Value / limit",
            "Estimated"
        ]
    );
    assert!(found.len() >= 3 && table.len() == 1 + found.len(), "{}: {table:?}", entry.id);
    for (row, c) in table[1..].iter().zip(&found) {
        assert_eq!(
            (row[0].as_str(), row[1].as_str(), row[2].as_str(), row[5].as_str()),
            (c.article, "", "", if c.passes() { "ok" } else { "FAIL" })
        );
        assert!(shows(&row[3], c.mass) && shows(&row[4], c.cost), "{row:?}");
        match c.tightest() {
            Some((check, share)) => {
                assert!(row[6] == model.tr.tr(&format!("check-{check}")) && shows(&row[7], share), "{row:?}")
            }
            // Not run: the reason in words, and no figure.
            None => assert!(row[6].contains(' ') && row[7].is_empty(), "{row:?}"),
        }
    }
    // A 2000 r/min motor was screened out as too slow for the axis speed by its catalogue numbers alone. Since 14
    // November 2026 every candidate is simulated (`catalog::run_jobs`: the axis limits ruled out motors that passed
    // every verdict), so its row has the tightest check of its cycle and a figure. Not on the linear motor, which is
    // offered no rotary motors.
    if model.config.get("linear_motor").is_err() {
        model.inputs.series = "1FK2208-3AC".into();
        model.run_analysis(Analysis::Search);
        wait_for_analysis(&mut model);
        let row = &model.search_table().unwrap()[1];
        assert!(row[0].starts_with("1FK2208-3AC") && number(&row[7]) > 0.0, "{}: {row:?}", entry.id);
    }
    model.inputs.series = series.into();
    model.run_analysis(Analysis::Search);
    wait_for_analysis(&mut model);

    // The button of the first row: its motor is named in the config, and the running simulation takes it.
    model.use_candidate(0);
    settle(&mut model);
    assert_eq!(
        (part(&model, "motor"), part(&model, "motor_supply"), part(&model, "gearbox")),
        (found[0].article.to_string(), supply.to_string(), String::new())
    );
    assert!(model.messages.iter().all(weak), "{}: {:?}", entry.id, model.messages);
    // Naming a motor does not outdate the search, which put its own motors in: another row can follow.
    assert!(!model.outdated(Analysis::Search));
    model.use_candidate(1);
    settle(&mut model);
    assert_eq!(part(&model, "motor"), found[1].article);
    // A row that is not there does nothing.
    model.use_candidate(found.len());
    assert_eq!(part(&model, "motor"), found[1].article);
    // Any other change does: the motors passed or failed on another machine, so none of them is applied.
    let key = payload_key(&model.config);
    let payload = model.config.f64(key).unwrap();
    model.set_param(key, toml::Value::Float(payload + 0.5));
    assert!(model.outdated(Analysis::Search));
    model.use_candidate(0);
    settle(&mut model);
    // (Not counting what the running simulation says about the motor's limits meanwhile: the delta's 1FK2104 is too
    // weak for its axis limits.)
    let said = model.messages.iter().rev().find(|m| !weak(m)).map(|m| m.0);
    assert_eq!((said, part(&model, "motor")), (Some("ui-analysis-stale"), found[1].article.to_string()));
    model.clear(Analysis::Search);
    assert!(model.search_table().is_none() && !model.outdated(Analysis::Search));
}
per_machine!(the_app_searches_motors_and_names_one_in_the_config);

/// The part the config names under `parts.<key>`.
fn part(model: &Model, key: &str) -> String {
    model.config.get(&format!("parts.{key}")).unwrap().as_str().unwrap().to_string()
}

/// Lets the running simulation answer a change.
fn settle(model: &mut Model) {
    std::thread::sleep(Duration::from_millis(150));
    model.poll();
}

/// With a gearbox series in the motor search every motor is tried with the gearboxes of the series that fit it, and the
/// button names both.
#[test]
fn the_app_searches_motors_with_a_gearbox_series_and_names_both() {
    use sim_components::catalog::search_motors;
    let entry = MACHINES[0];
    let mut model = Model::new(entry, "de");
    (model.inputs.series, model.inputs.gearboxes) = ("1FK2104-5AK".into(), "NRK070".into());
    model.run_analysis(Analysis::Search);
    wait_for_analysis(&mut model);
    let found = search_motors(entry, &entry.config(), "400v", &|article| article == "1FK2104-5AK", Some("NRK070"));
    let table = model.search_table().unwrap();
    assert_eq!((table[0][1].as_str(), table[0][6].as_str()), ("Getriebe", "Knappste Prüfung"));
    assert!(found.len() >= 3 && table.len() == 1 + found.len(), "{table:?}");
    for (row, c) in table[1..].iter().zip(&found) {
        assert!(row[1] == c.gearbox && row[1].starts_with("NRK070-04-"), "{row:?}");
        // The NRK table prints no input speed or radial force, and no gearbox sets the bearing rating or the reference
        // speed: each row is judged on the config's ratings, and says so (`catalog::estimated_gearbox_data`).
        assert!(c.figures.as_ref().is_some_and(|f| f.estimated.contains(&"gearbox-ratings-kept")), "{c:?}");
        assert!(row[8].contains("Getriebegrenzwerte der Konfiguration"), "{row:?}");
    }
    model.use_candidate(0);
    settle(&mut model);
    assert_eq!((part(&model, "motor"), part(&model, "gearbox")), ("1FK2104-5AK".to_string(), found[0].gearbox.clone()));
    assert!(model.messages.iter().all(|m| m.0.starts_with("limit-")), "{:?}", model.messages);
    // A gearbox series the catalogue does not have: the message names the series. It used to say that the
    // catalogue had no motor whose article number starts with 1FK2104-5AK, which it has.
    model.inputs.gearboxes = "XYZ".into();
    model.run_analysis(Analysis::Search);
    wait_for_jobs(&mut model);
    assert_eq!(model.messages.last(), Some(&("ui-search-no-gearbox", "XYZ".to_string())));
}

/// Paths in the app, as `sim-cli run` and `analyze` with `--path` and `--trajectory`: a file of lines is
/// planned from where the machine stands, within the axis limits or as fast as the motors allow, analysed
/// like a cycle, and run by the machine in the app; a file of poses at times is run as it is. The planned
/// path can be drawn. Files that are missing or cannot be read, a path that starts elsewhere and a config
/// changed while the plan was made are answered with a message, and then the machine does not move.
fn a_path_is_planned_run_and_analysed_in_the_app(entry: &'static MachineEntry) {
    use sim_components::analysis::{analyse_trajectory, verdicts};
    let mut model = Model::new(entry, "en");
    wait_for_data(&mut model);
    let axes = model.session.axes.clone();
    let point = |share: f64| -> Vec<f64> { axes.iter().map(|a| a.min + share * (a.max - a.min)).collect() };
    let text = |pose: &[f64]| pose.iter().map(|v| format!("{v:?}")).collect::<Vec<_>>().join(",");
    let position = format!("axis.{}.position", axes[0].id);
    let home = entry.config().f64s("start.pose").unwrap();
    let (lines, timed) = (temp_file(entry, "path.csv"), temp_file(entry, "timed.csv"));
    std::fs::write(&lines, format!("# two lines\nline,{}\nline,{}\n", text(&point(0.5)), text(&point(0.75)))).unwrap();
    assert!(model.path_tables().is_empty() && model.path_plot().is_none());
    model.inputs.path_file = lines.clone();
    model.run_analysis(Analysis::Path);
    wait_for_analysis(&mut model);

    // The same by the library, from the start pose, where the machine in the app stands.
    let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    let pieces = sim_components::path::parse(&std::fs::read_to_string(&lines).unwrap()).unwrap();
    let points = sim.plan_path(&pieces, false).unwrap();
    let load = analyse_trajectory(&mut sim, points.clone()).unwrap();
    let judged = verdicts(&entry.config(), &load).unwrap();
    let tables = model.path_tables();
    let [summary, motors, checks] = &tables[..] else { panic!("{} tables", tables.len()) };
    let slow = number(&row(summary, "Duration [s]")[0]);
    // The app plans from where its machine stands, a few micrometres from the config's start pose, so
    // the plan can be a cycle longer and what depends on the first milliseconds differs in the last digits. And the
    // table rounds: to 10 ms from 10 s on (a crane's 14.236 s shows as 14.24).
    let shown = &row(summary, "Duration [s]")[0];
    // Only a rounding coarser than the 3 decimals (0.5 ms) the 2 ms were set with adds to them.
    let rounding = (0.5 * 10f64.powi(-(shown.split('.').nth(1).map_or(0, str::len) as i32)) - 5e-4).max(0.0);
    assert!(
        (slow - load.duration).abs() < 2e-3 + rounding && load.duration > 0.5,
        "{}: {} s in {summary:?}",
        entry.id,
        load.duration
    );
    // In mm where the tool moves, in mrad where it only turns (the rotary table): the tool's error is split into the
    // two since 13 November 2026.
    let (label, peak) = if load.tracking_error_peak > 0.0 {
        ("Tool position error, peak [mm]", load.tracking_error_peak)
    } else {
        ("Tool turn error, peak [mrad]", load.tracking_angle_error_peak)
    };
    let behind = number(&row(summary, label)[0]);
    // Behind at all, a micrometre and up, and shown as it is: the app writes the peak with three significant digits at
    // any size ("5.95e-3" mm). Below the 10 um this asked before 15 November 2026 lie a web line's rolls, geared to
    // the line position with their tension and inertia fed forward (9.8 um behind on this path), and a platform that
    // tilts under the torque feedforward (some 6 um).
    assert!(peak > 1e-6 && (behind / (peak * 1e3) - 1.0).abs() < 0.05, "{}: {peak} m or rad in {summary:?}", entry.id);
    assert_eq!(row(summary, "Planned path off the given one, at most [mm]")[0], "0.000");
    // A path has no cycle time and no dwell.
    assert!(summary.iter().all(|row| row[0] != "Cycle time [s]" && !row[0].starts_with("Off target")));
    for (k, m) in load.motors.iter().enumerate() {
        assert!(
            (number(&row(motors, "Peak torque [N m]")[k]) / m.peak_torque - 1.0).abs() < 0.02,
            "{}: {} N m in {motors:?}",
            entry.id,
            m.peak_torque
        );
    }
    assert_eq!(checks.len(), 1 + judged.len());
    for (row, v) in checks[1..].iter().zip(&judged) {
        assert_eq!(
            (row[0].as_str(), row[4].as_str()),
            (model.tr.tr(&model.check_key(v.check, v.motor)), if v.ok { "ok" } else { "FAIL" })
        );
    }
    // The operating points of the path, as its analysis has them, over the curves the cycle's plot has.
    let run = model.path_run.as_ref().unwrap();
    let (points_of_path, curves) = model.points_plot(Analysis::Path).unwrap();
    // Per motor its own drive's chart, as the path's run has it.
    let recorded = model.runs.iter().find(|r| r.kind == sim_app::runs::RunKind::Path).unwrap();
    assert_eq!(curves, recorded.torque_speed(), "{}", entry.id);
    assert_eq!(curves.len(), sim.machine.motors().len());
    for (k, m) in run.load.motors.iter().enumerate() {
        assert!(
            m.points.len() > 100 && points_of_path[k] == m.points.iter().map(|(s, t)| [*s, *t]).collect::<Vec<_>>(),
            "{}: motor {k}",
            entry.id
        );
    }
    // The planned path for the plot: every pose, from where the machine stood to the end of the file.
    let (across, up, line) = model.path_plot().unwrap();
    // In the unit of the axis drawn upwards: m, or rad on the rotary table.
    assert!(
        !across.is_empty() && (up.ends_with("[m]") || up.ends_with("[rad]")) && line.len().abs_diff(points.len()) <= 1,
        "{across}, {up}, {} points",
        line.len()
    );
    let (first, last) = (line[0], line[line.len() - 1]);
    // The plan starts at the setpoint at rest, up to the machine's slack from the start pose (the delta's sag).
    let slack = (entry.build)(&entry.config()).unwrap().setpoint_slack();
    if axes.len() == 1 {
        assert!(
            first[0] == 0.0 && (first[1] - home[0]).abs() < slack && (last[1] - point(0.75)[0]).abs() < 1e-9,
            "{first:?} to {last:?}"
        );
    } else {
        assert!(
            (first[0] - home[0]).abs() < slack
                && (last[0] - point(0.75)[0]).abs() < 1e-9
                && (last[1] - point(0.75)[1]).abs() < 1e-9,
            "{first:?} to {last:?}"
        );
    }
    // The same path as places in the 3D scene, from where the scene draws the tool now to where the
    // machine's own mapping puts the end of the file. A machine without that mapping has no line and no trail (the
    // rotary table: its tool pose is an angle, no point).
    let run = model.path_run.as_ref().unwrap();
    let apart = |a: [f64; 3], b: [f64; 3]| (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt();
    if let Some(end) = sim.machine.scene_point(&point(0.75)) {
        assert_eq!(run.scene_line.len(), run.points.len(), "{}", entry.id);
        let (planned_start, planned_end) = (run.scene_line[0], run.scene_line[run.scene_line.len() - 1]);
        // The line spans the way from the start pose to the end, not a point: half of it at least, not 0.1 m, which the
        // planar delta's 51 mm from its start to 3/4 of its strokes are not.
        let way = apart(sim.machine.scene_point(&home).unwrap(), end);
        assert!(apart(planned_end, end) < 1e-9 && apart(planned_start, planned_end) > 0.5 * way, "{}", entry.id);
        let twist = twist_in_scene(sim.machine.as_ref(), &home);
        // The trail starts once the machine has taken the path, not when it is sent.
        let sent = Instant::now();
        while model.trail.is_none() && sent.elapsed() < PATIENCE {
            model.poll();
            std::thread::sleep(Duration::from_millis(1));
        }
        assert!(model.trail.is_some(), "{}", entry.id);
        // And the machine in the app has been sent on its way: it arrives.
        simulate(&mut model, load.duration);
        let stands = standing(&mut model, &position, &point(0.75));
        assert!((stands - point(0.75)[0]).abs() < 1e-3, "{}: the machine stands at {stands}", entry.id);
        // The path the tool took, as the scenes reported it on the way: from the start of the planned line to
        // its end, never far from it.
        let trail = model.trail.clone().unwrap();
        let line = &model.path_run.as_ref().unwrap().scene_line;
        let off =
            trail.iter().map(|p| line.iter().map(|q| apart(*p, *q)).fold(f64::INFINITY, f64::min)).fold(0.0, f64::max);
        // A point per 0.1 mm of travel whatever the frame rate: no two further apart than that and one step.
        let widest = trail.windows(2).map(|w| apart(w[0], w[1])).fold(0.0, f64::max);
        assert!(widest < 3e-4, "{}: {widest} m between two points of the trail", entry.id);
        // The trail keeps the last 10 m (`TRAIL` points of 0.1 mm): of a crane's longer way its beginning is gone. And a
        // shaper on the travel alone holds it behind the other axes, by its mean delay at the highest speed at most.
        let (lags, _) = sim.control.shaper_delays(sim.machine.as_ref(), &home);
        let least = lags.iter().copied().fold(f64::INFINITY, f64::min);
        let behind: f64 = axes.iter().zip(&lags).map(|(a, lag)| a.max_vel * (lag - least)).sum();
        assert!(
            trail.len() >= 3
                && (trail.len() == sim_app::session::TRAIL || apart(trail[0], planned_start) < slack.max(1e-3) + twist)
                && apart(trail[trail.len() - 1], planned_end) < 2e-3 + twist
                && off < 5e-3 + twist + behind,
            "{}: {} points, {off} m off the planned line, {} m from its start, {} m from its end",
            entry.id,
            trail.len(),
            apart(trail[0], planned_start),
            apart(trail[trail.len() - 1], planned_end)
        );
    } else {
        assert!(run.scene_line.is_empty(), "{}", entry.id);
        simulate(&mut model, load.duration);
        let stands = standing(&mut model, &position, &point(0.75));
        assert!(
            model.trail.is_none() && (stands - point(0.75)[0]).abs() < 1e-3,
            "{}: the machine stands at {stands}",
            entry.id
        );
    }

    // Poses at times: the same path backwards, from where the machine stands now.
    let back: String = points
        .iter()
        .zip(points.iter().rev())
        .map(|((time, _), (_, pose))| format!("{time:?},{}\n", text(pose)))
        .collect();
    std::fs::write(&timed, format!("time,pose\n{back}")).unwrap();
    (model.inputs.path_file, model.inputs.path_timed) = (timed.clone(), true);
    model.run_analysis(Analysis::Path);
    wait_for_analysis(&mut model);
    assert!(
        (number(&row(&model.path_tables()[0], "Duration [s]")[0]) - load.duration).abs() < 2e-3 + rounding,
        "{}: {:?}",
        entry.id,
        model.path_tables()[0]
    );
    simulate(&mut model, load.duration);
    let stands = standing(&mut model, &position, &home);
    assert!((stands - home[0]).abs() < 1e-3, "{}: the machine stands at {stands}", entry.id);

    // What cannot be run says why, and leaves the last result and the machine alone: poses that start
    // where the machine is not, a file that is not there, and a line that is no piece of a path.
    model.run_analysis(Analysis::Path);
    wait_for_jobs(&mut model);
    assert_eq!(model.messages.last().map(|m| m.0), Some("error-trajectory-start"), "{:?}", model.messages);
    (model.inputs.path_file, model.inputs.path_timed) = (temp_file(entry, "no-such-file.csv"), false);
    model.run_analysis(Analysis::Path);
    wait_for_jobs(&mut model);
    let message = model.messages.last().unwrap();
    assert!(message.0 == "ui-file-unreadable" && message.1.contains("no-such-file.csv"), "{message:?}");
    std::fs::write(&timed, format!("line,{}\ncircle,1,2\n", text(&point(0.5)))).unwrap();
    model.inputs.path_file = timed.clone();
    model.run_analysis(Analysis::Path);
    wait_for_jobs(&mut model);
    let message = model.messages.last().unwrap();
    assert!(message.0 == "ui-file-line" && message.1.ends_with("circle,1,2"), "{message:?}");
    assert!(model.tr.tr_arg(message.0, &message.1).starts_with("This line of the file cannot be read: "));
    simulate(&mut model, 0.2);
    let stands = standing(&mut model, &position, &home);
    assert!(
        model.path_tables().len() == 3 && (stands - home[0]).abs() < 1e-3,
        "{}: {} tables, the machine stands at {stands}",
        entry.id,
        model.path_tables().len()
    );

    // As fast as the motors allow, and the config changed while the plan was made: the analysis is shown,
    // marked as of an earlier config, and the machine does not run a path planned for another config.
    (model.inputs.path_file, model.inputs.time_optimal) = (lines.clone(), true);
    model.messages.clear();
    model.run_analysis(Analysis::Path);
    let key = payload_key(&model.config);
    let payload = model.config.f64(key).unwrap();
    model.set_param(key, toml::Value::Float(payload + 0.5));
    wait_for_jobs(&mut model);
    // Where the motors cannot hold the load within the torque reserve somewhere on these lines, the plan is refused
    // as the library refuses it, and the machine stays (the turned and tilted poses of the six-legged platform and of
    // the spatial platform in eight cables, since 13 November 2026).
    let refused = sim_components::Sim::new(entry, &entry.config()).unwrap().plan_path(&pieces, true).err();
    if let Some(refused) = refused {
        assert_eq!(model.messages.last().map(|m| m.0), Some(refused.key), "{}: {:?}", entry.id, model.messages);
    } else {
        assert_eq!(model.messages.last().map(|m| m.0), Some("ui-analysis-stale"), "{:?}", model.messages);
        let fast = number(&row(&model.path_tables()[0], "Duration [s]")[0]);
        // Sooner where the motors bind before the belts: where the axis limits take a belt section below the tension the
        // time-optimal plan keeps, that plan is slower (the linear delta; cli.rs checks that it keeps the belts above it).
        let cfg = entry.config();
        let floor = cfg.f64("ratings.belt_min_tension_n").unwrap_or(f64::NEG_INFINITY)
            + cfg.f64("profile.tension_margin_n").unwrap_or(0.0);
        let belts_bind = load.belt_tension.is_some_and(|(slackest, _)| slackest < floor);
        // Likewise where the axis limits take a gearbox's or pulley's output torque above the share of its rating the
        // time-optimal plan keeps (profile.torque_reserve; a limit of that plan since 14 November): the planar delta's
        // lines within the axis limits take its gearbox 1 to 248 N m of its 192 N m, the plan keeps 0.8 * 192 = 153.6 N m
        // in its rigid model and takes 0.588 s against 0.581 s (sim-cli's test checks it is gentler then).
        // And a belt conveyor's sag: its lines within the axis limits take it to 0.89 % of the 1 % allowed, the plan keeps
        // 0.8 % (5.99 s against 5.15 s).
        let reserve = cfg.f64("profile.torque_reserve").unwrap();
        let gears_bind = judged
            .iter()
            .any(|v| matches!(v.check, "gearbox-peak" | "pulley-torque" | "belt-sag") && v.value > reserve * v.limit);
        // Or where the limits over the whole path (profile.time_optimal_cycle_limits, since 22 December 2026) slow it.
        let planned = |cfg: &Config| {
            sim_components::Sim::new(entry, cfg).unwrap().plan_path(&pieces, true).unwrap().last().unwrap().0
        };
        let mut points_only = cfg.clone();
        points_only.set_text("profile.time_optimal_cycle_limits = false").unwrap();
        let free = planned(&points_only);
        let cycle_binds = free < planned(&cfg) && free < slow;
        assert!(
            (fast < slow || belts_bind || gears_bind || cycle_binds) && model.outdated(Analysis::Path),
            "{}: {fast} s as fast as the motors allow, {slow} s within the axis limits",
            entry.id
        );
    }
    simulate(&mut model, 0.5);
    let stands = standing(&mut model, &position, &home);
    assert!((stands - home[0]).abs() < 1e-3, "{}: the machine ran a path planned for another config", entry.id);
    model.set_param(key, toml::Value::Float(payload));
    assert!(!model.outdated(Analysis::Path));
    model.clear(Analysis::Path);
    assert!(model.path_tables().is_empty() && model.path_plot().is_none());

    // From an end of the strokes, where a move has taken the machine: the plan starts where the motors
    // of a machine at rest there stand, some hundredths of a millimetre beyond the travel range, and was
    // refused for that (`error-trajectory`). It is run, and so is the path back onto the ends.
    let mut ends: Vec<f64> = axes.iter().map(|a| a.max).collect();
    // Where the corner of the strokes is outside the working range (the delta's cylinder), the ends of the first
    // and the last axis with the others in the middle: on the rim of its top.
    if sim.machine.unreachable(&ends, 0.0).is_some() {
        for i in 1..axes.len() - 1 {
            ends[i] = 0.5 * (axes[i].min + axes[i].max);
        }
    }
    model.messages.clear();
    model.set_speed(20.0);
    model.command(Command::MoveTo(ends.clone()));
    // 4 s, or where an axis takes longer over its whole stroke at its limits (a crane's bridge: 9 m at 0.8 m/s), that.
    let stroke = axes.iter().map(|a| (a.max - a.min) / a.max_vel + a.max_vel / a.max_acc + a.max_acc / a.max_jerk);
    // Half a second more, since a machine that starts at one end of its first axis needs all of it, and an input shaper's
    // whole length behind the plan.
    let stroke = stroke.fold(4.0, f64::max) + 0.5 + sim.control.shaper_delays(sim.machine.as_ref(), &ends).1;
    simulate(&mut model, stroke);
    // To 1 mm, or the machine's settling tolerance where that is wider: the palletiser's arms at full reach stand
    // 1.8 mm off with the twist of their gears, which the encoders do not see (its tolerance is 4 mm for that).
    let near = entry.config().f64("ratings.settling_tolerance_m").map_or(1e-3, |t| t.max(1e-3));
    assert!(
        (latest(&model, &position) - ends[0]).abs() < near,
        "{}: at {} for {} at {} s ({:?})",
        entry.id,
        latest(&model, &position),
        ends[0],
        model.history.back().unwrap()[0],
        model.messages
    );
    for (name, to) in [("from-the-ends.csv", point(0.5)), ("onto-the-ends.csv", ends.clone())] {
        let file = temp_file(entry, name);
        std::fs::write(
            &file,
            format!(
                "line,{}
",
                text(&to)
            ),
        )
        .unwrap();
        (model.inputs.path_file, model.inputs.time_optimal) = (file, false);
        model.run_analysis(Analysis::Path);
        wait_for_analysis(&mut model);
        simulate(&mut model, stroke);
        assert!(
            (latest(&model, &position) - to[0]).abs() < near,
            "{}: {name}: the machine stands at {} ({:?})",
            entry.id,
            latest(&model, &position),
            model.messages
        );
    }

    // Transition curves, where the machine has the two axes they are worked out in: a line, a quarter turn of
    // 50 mm radius and a line, towards the middle of the workspace. With a tolerance of 0.1 mm the
    // planned path is off by the 0.1 mm the library reports, which the table shows, and takes less time.
    if axes.len() != 2 {
        return;
    }
    let towards = |i: usize| (0.5 * (axes[i].min + axes[i].max) - home[i]).signum();
    let (dx, dz) = (towards(0), towards(1));
    let corner = [home[0] + 0.15 * dx, home[1]];
    let arc_end = [corner[0] + 0.05 * dx, corner[1] + 0.05 * dz];
    let turn = if dx * dz > 0.0 { "ccw" } else { "cw" };
    let rounded = temp_file(entry, "rounded.csv");
    // First onto the start pose, so that the line after it is the arc's tangent: the plan starts at the setpoint at
    // rest, which the planar delta's sagging arms hold some tenths of a millimetre above its start pose, and from there
    // the line to the corner would meet the arc more than 1 mrad off its tangent, a corner, where the path stops with
    // transition curves or without (as in cli.rs).
    let pieces = format!(
        "line,{}\nline,{}\narc,{},{},{turn}\nline,{}\n",
        text(&home),
        text(&corner),
        text(&arc_end),
        text(&[corner[0], arc_end[1]]),
        text(&[arc_end[0], arc_end[1] + 0.1 * dz])
    );
    std::fs::write(&rounded, &pieces).unwrap();
    let planned = |tolerance: f64| -> (f64, f64) {
        let mut model = Model::new(entry, "en");
        wait_for_data(&mut model);
        model.set_param("profile.path_tolerance_m", toml::Value::Float(tolerance));
        model.inputs.path_file = rounded.clone();
        model.run_analysis(Analysis::Path);
        wait_for_analysis(&mut model);
        let summary = &model.path_tables()[0];
        (
            number(&row(summary, "Duration [s]")[0]),
            number(&row(summary, "Planned path off the given one, at most [mm]")[0]),
        )
    };
    let mut blended = entry.config();
    blended.set_text("profile.path_tolerance_m = 1.0e-4").unwrap();
    let reported = sim_components::Sim::new(entry, &blended)
        .unwrap()
        .path_deviation(&sim_components::path::parse(&pieces).unwrap(), false)
        .unwrap();
    let ((given, none), (shorter, off)) = (planned(0.0), planned(1e-4));
    assert!(
        none == 0.0 && (reported - 1e-4).abs() < 1e-9 && (off - reported * 1e3).abs() < 1e-3,
        "{}: off by {off} mm, reported {reported} m",
        entry.id
    );
    assert!(shorter < 0.95 * given, "{}: {shorter} s with transition curves, {given} s without", entry.id);
    // A program with a feed reports its deviation per run: the first run is planned from the setpoint as the path
    // above, so its deviation is at most the library's for the same pieces (one value per run).
    let run = |pieces: &str| sim_components::program::Run {
        feed: Some(0.05),
        caps: Vec::new(),
        pieces: sim_components::path::parse(pieces).unwrap(),
        corner: None,
        dwell_s: 0.0,
    };
    let per_run =
        sim_components::Sim::new(entry, &blended).unwrap().program_deviations(&[run(&pieces)], false).unwrap();
    // At this feed the path as given may be as quick (the planar delta's), and is then taken.
    assert!(per_run.len() == 1 && per_run[0] < reported + 1e-9, "{}: {per_run:?} against {reported}", entry.id);
}
per_machine!(a_path_is_planned_run_and_analysed_in_the_app);

/// An analysed run has the machine's modes at poses along it (`Run::modes_along`, the start first, at most
/// `MODE_POSES`): those at its first sample are what `Machine::modes` says at the pose its position signals give, and
/// `Run::modes` holds every one of them. Each motor's chart axis has the unit of its own kind (`motor_speed_label`).
fn the_modes_are_asked_along_the_run_and_each_motor_has_its_own_axis_unit(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    // The machine as the run's simulation builds it (the parts the config names from the catalogue), with the payload
    // the run's first sample has.
    let mut machine = (entry.build)(&sim_components::catalog::resolve(entry, &entry.config()).unwrap()).unwrap();
    let run = model.runs.get(model.runs.reference()).unwrap();
    if let Some(payload) = run.column("payload") {
        machine.set_payload_attached(payload[0] != 0.0);
    }
    assert!(!run.modes_along.is_empty() && run.modes_along.len() <= sim_app::runs::MODE_POSES);
    assert_eq!(run.modes_along[0].0, 0.0);
    let pose: Vec<f64> =
        machine.axes().iter().map(|a| run.column(&format!("axis.{}.position", a.id)).unwrap()[0]).collect();
    // To the float order of the eigen solve (the palletiser's differ by 2e-15 relative).
    let hand: Vec<f64> = machine.modes(&pose).iter().map(|m| m.hz).collect();
    assert!(
        run.modes_along[0].1.len() == hand.len()
            && run.modes_along[0].1.iter().zip(&hand).all(|(a, b)| (a - b).abs() <= 1e-9 * b.abs()),
        "{}: {:?} against {hand:?}",
        entry.id,
        run.modes_along[0].1
    );
    for hz in run.modes_along.iter().flat_map(|(_, hz)| hz) {
        assert!(run.modes.iter().any(|m| (m - hz).abs() < 1e-6), "{}: {hz} Hz", entry.id);
    }
    for k in 0..machine.motors().len() {
        assert_eq!(model.motor_is_linear(k), machine.motor_linear(k));
        let (speed, torque) = (model.motor_speed_label(k), model.motor_torque_label(k));
        assert_eq!(speed.contains("m/s") && !speed.contains("rad/s"), machine.motor_linear(k), "{speed}");
        assert_eq!(torque.ends_with("[N]"), machine.motor_linear(k), "{torque}");
    }
}
per_machine!(the_modes_are_asked_along_the_run_and_each_motor_has_its_own_axis_unit);

/// A path starts where the machine's setpoint stands (`start_at_setpoint`): the tool is pushed off it by the rest sag
/// until the planned setpoint is the live one. On every machine with a sag (`setpoint_slack`), with each axis at each of
/// its ends in turn: inside the strokes the planned setpoint is the pose to 1e-10; where the push would leave a stroke,
/// the tool stands at that end exactly and only that axis keeps a gap (the URDF arm's second joint at -1.571 rad: its
/// sag of 3.71 mrad); where it would leave the envelope, that push is refused. A setpoint beyond an end is refused.
#[test]
fn a_path_starts_at_the_setpoint_and_a_push_past_a_strokes_end_stops_at_the_end() {
    let mut clamped = 0;
    for entry in MACHINES.iter().copied() {
        let config = entry.config();
        let sim = sim_components::Sim::new(entry, &config).unwrap();
        let (axes, slack) = (sim.machine.axes().to_vec(), sim.machine.setpoint_slack());
        if slack == 0.0 {
            continue;
        }
        let start = sim.control.planned_pos().to_vec();
        for (k, axis) in axes.iter().enumerate() {
            for end in [axis.min, axis.max] {
                let mut pose = start.clone();
                pose[k] = end;
                let mut beyond = pose.clone();
                beyond[k] += if end == axis.max { 1e-3 } else { -1e-3 } * (axis.max - axis.min);
                // Refused where the machine refuses to start there (a closed track's movers have no end).
                let mut cfg = config.clone();
                cfg.set_text(&format!("start.pose = {beyond:?}")).unwrap();
                assert_eq!(
                    sim_app::model::start_at_setpoint(entry, &config, &beyond).is_err(),
                    sim_components::Sim::new(entry, &cfg).is_err(),
                    "{}: {beyond:?}",
                    entry.id
                );
                // A pose off the machine's envelope is refused as a start of its own.
                let Ok((planned, from)) = sim_app::model::start_at_setpoint(entry, &config, &pose) else { continue };
                let tool = from.f64s("start.pose").unwrap();
                assert!(tool.iter().zip(&axes).all(|(t, a)| (a.min..=a.max).contains(t)), "{}: {tool:?}", entry.id);
                let off: Vec<f64> = pose.iter().zip(planned.control.planned_pos()).map(|(p, q)| p - q).collect();
                if off.iter().any(|d| d.abs() >= 1e-10) {
                    // The gap is left only on axes whose tool stands at a stroke's end (the others are planned to
                    // the pose), or where the next push would put the tool where the machine cannot start (off its
                    // envelope, beyond a joint's stop).
                    let at_end = |i: usize| tool[i] == axes[i].min || tool[i] == axes[i].max;
                    if (0..axes.len()).any(at_end) {
                        assert!(
                            (0..axes.len()).all(|i| off[i].abs() < 1e-10 || at_end(i)),
                            "{}: axis {k} at {end}, pose {pose:?}, tool {tool:?}, off {off:?}",
                            entry.id
                        );
                        clamped += 1;
                    } else {
                        let pushed: Vec<f64> = tool.iter().zip(&off).map(|(t, d)| t + d).collect();
                        let mut cfg = config.clone();
                        cfg.set_text(&format!("start.pose = {pushed:?}")).unwrap();
                        assert!(
                            sim_components::Sim::new(entry, &cfg).is_err(),
                            "{}: {pose:?} planned {off:?} off, tool {tool:?}",
                            entry.id
                        );
                    }
                }
            }
        }
    }
    assert!(clamped > 0, "no push left a stroke");
}

/// Where an arm's tool is drawn off its pose by the gears' twist under its weight: the distance in the scene of the tool
/// at `pose` and with every axis the machine's setpoint slack further. An arm's poses are joint angles, so its slack of
/// some mrad is some mm at its tool. 0 on a machine whose axes are all in metres, where the slack is a distance already.
fn twist_in_scene(machine: &dyn sim_core::Machine, pose: &[f64]) -> f64 {
    if machine.axes().iter().all(|a| a.unit == "m") {
        return 0.0;
    }
    let off: Vec<f64> = pose.iter().map(|p| p + machine.setpoint_slack()).collect();
    let (a, b) = (machine.scene_point(pose).unwrap(), machine.scene_point(&off).unwrap());
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

/// Trace replay and fit in the app, as `sim-cli replay` and `fit --trace`: a trace the simulator wrote itself
/// replays onto itself and fits the config's own values, with the advice in the chosen language. A file
/// that is no trace is refused with a message. Since 13 November also the delta, the SCARA and the arm, which are
/// fitted in their motors' coordinates (`identify::fit_joints`).
fn a_trace_is_replayed_and_fitted_in_the_app(entry: &'static MachineEntry) {
    // A trace as a run writes it: 6.2 s of the cycle, a row per millisecond, or one pass where that is longer (a stacker
    // crane drives back, a belt conveyor runs back only later: the fit needs both directions). The gripper stays empty,
    // because a trace does not say when a payload comes and goes. And the encoders count without steps: their quantisation
    // noise is not replayed sample by sample (the linear motor's 1 um scale under its stiff velocity loop makes some 10 N of it).
    let mut cfg = entry.config();
    cfg.set_text("effects.payload = false").unwrap();
    // Of the config fitted, without the payload, as the app asks it (the disc cam's inertia varies by 6.2 % with it, by
    // 4.1 % without: `trace::PER_AXIS_SPREAD`).
    let per_axis = sim_components::trace::per_axis_fit((entry.build)(&cfg).unwrap().as_ref());
    cfg.set_text("effects.encoder_resolution = false").unwrap();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let header: Vec<String> = sim.signal_infos().iter().map(|s| format!("{}[{}]", s.id, s.unit)).collect();
    let (mut rows, mut sample, every) = (vec![header.join(",")], Vec::new(), (1e-3 / sim.dt).round() as u64);
    let least = (6.2 / sim.dt).round() as u64;
    for step in 0.. {
        if step % every == 0 {
            sim.sample(&mut sample);
            rows.push(sample.iter().map(|v| format!("{v:.9e}")).collect::<Vec<_>>().join(","));
        }
        if step >= least && sim.control.cycle_passes() > 1 {
            break;
        }
        assert!(sim.time() < 60.0, "{}: the cycle does not repeat within a minute", entry.id);
        sim.step();
    }
    let file = temp_file(entry, "trace.csv");
    std::fs::write(&file, rows.join("\n")).unwrap();
    let measured = sim_components::trace::Trace::parse(&rows.join("\n"), sim.machine.motors()).unwrap();

    let mut model = Model::new(entry, "en");
    // The machine in the app stands meanwhile (`the_app_optimises_the_cycle_and_applies_the_settings`).
    model.set_paused(true);
    assert!(model.trace_tables().is_empty() && model.trace_advice().is_empty());
    model.set_param("effects.payload", toml::Value::Boolean(false));
    model.set_param("effects.encoder_resolution", toml::Value::Boolean(false));
    model.inputs.trace_file = file.clone();
    model.run_analysis(Analysis::Trace);
    wait_for_analysis(&mut model);
    let tables = model.trace_tables();
    let [replayed, fitted, _identified] = &tables[..] else { panic!("{} tables", tables.len()) };
    // Per motor the difference between trace and replay: within 0.5 % (RMS) and 5 % (peak) of the largest torque.
    assert_eq!((replayed.len(), replayed[0][0].as_str(), replayed[0].len()), (5, "Figure", 1 + measured.motors.len()));
    // Every motor works on the trace: at least 0.05 N m. An arm that carries a part held by friction alone asks its
    // reach motor for little (0.071 N m of a 1.95 N m motor, 15 November 2026), still far above the replay's error. A
    // small motor half a percent of its peak (a planar motor's coils tilt the mover by 1.5 degrees with 0.010 of 1.33 N m),
    // and one whose axis the cycle leaves alone any (its other tilt: 0.003 N m against what the others' moves do to it).
    let floor = |k: usize| {
        let setpoint = &measured.motors[k].setpoint;
        let moved = setpoint.iter().any(|s| (s - setpoint[0]).abs() > 1e-6);
        if moved { f64::min(0.05, 5e-3 * sim.control.drive_params_of(k).peak_torque) } else { 0.0 }
    };
    for (k, motor) in measured.motors.iter().enumerate() {
        let largest = motor.torque.iter().fold(0.0, |a: f64, b| a.max(b.abs()));
        let (rms, peak) =
            (number(&row(replayed, "Torque, RMS [N m]")[k]), number(&row(replayed, "Torque, peak [N m]")[k]));
        assert!(
            largest > floor(k) && rms > 0.0 && rms < 0.005 * largest && peak < 0.05 * largest,
            "{}: RMS {rms}, peak {peak} of {largest} N m",
            entry.id
        );
        assert!(number(&row(replayed, "Following error, peak [rad]")[k]) < 0.01, "{}: {replayed:?}", entry.id);
    }
    // Per axis the four fitted values next to the config's own: on its own trace the fit finds them.
    assert_eq!(fitted[0], ["Quantity", "Configuration", "Fitted", "Standard error"]);
    // Per axis four values; in the motors' coordinates four per motor (no payload's factor: the gripper is empty), and
    // on the SCARA and the arm the links' values the trace tells apart, by the link's name.
    let (owners, quantities, first) = if per_axis {
        // An axis whose every move one way is over within the fit's window of twice 40 ms, or that stands, has no fit (a
        // planar motor's lift of 1.5 mm in 73 ms, its idle tilt).
        let short = |i: usize| {
            let slow = 0.05 * model.session.axes[i].max_vel;
            let way = |sign: f64| measured.tool_rates[i][0].windows(80).any(|w| w.iter().all(|v| sign * v > slow));
            !(way(1.0) && way(-1.0))
        };
        let shown = |key: &str| fitted.iter().any(|r| r[0].starts_with(&format!("{} · ", model.tr.tr(key))));
        let axes = model.session.axes.iter().enumerate();
        (
            axes.filter(|(i, a)| shown(a.key) || !short(*i)).map(|(_, a)| a.key).collect::<Vec<_>>(),
            ["Moved mass [kg]", "Coulomb friction [N]"],
            ("Moved mass, axis ", "Bewegte Masse, Achse "),
        )
    } else {
        // As on the command line (`a_trace_from_run_replays_onto_itself_and_fits_its_own_config`): every machine's
        // cycle gets a fit, a cycle of short moves with a shorter window (15 November 2026).
        let fitted_motors = &model.session.motors[..];
        (
            fitted_motors.iter().map(|m| m.key).collect(),
            ["Coulomb friction [N m]"; 2],
            ("Inertia at motor ", "Trägheit an Motor "),
        )
    };
    let link_labels: Vec<String> = sim_components::identify::LINK_QUANTITIES
        .iter()
        .map(|q| model.tr.tr(&format!("ui-trace-{}", q.replace('_', "-"))).to_string())
        .collect();
    // After an axis's four values the friction beyond its sliding level where the trace tells it, as on the command
    // line: each at most once per axis, a number and its error.
    let turning = ["held-torque-nm", "breakaway-torque-nm", "presliding-stiffness-nm-rad"].map(String::from);
    let detail_labels: Vec<String> = sim_components::identify::FRICTION_DETAILS
        .iter()
        .map(|q| q.replace('_', "-"))
        .chain(turning)
        .map(|q| model.tr.tr(&format!("ui-trace-{q}")).to_string())
        .collect();
    let is_detail = |r: &Vec<String>| detail_labels.iter().any(|l| r[0].ends_with(l.as_str()));
    for detail in fitted.iter().skip(1).filter(|r| is_detail(r)) {
        assert!(
            per_axis && number(&detail[2]).is_finite() && number(&detail[3]).is_finite(),
            "{}: {detail:?}",
            entry.id
        );
        assert_eq!(fitted.iter().filter(|r| r[0] == detail[0]).count(), 1, "{}: {detail:?}", entry.id);
    }
    let own_rows = fitted
        .iter()
        .skip(1)
        .filter(|r| !link_labels.iter().any(|l| r[0].ends_with(l.as_str())) && !is_detail(r))
        .count();
    assert_eq!(own_rows, 4 * owners.len(), "{}: {fitted:?}", entry.id);
    let turns = |owner: &str| per_axis && model.session.axes.iter().any(|a| a.key == owner && a.unit == "rad");
    for owner in &owners {
        for quantity in if turns(owner) { ["Moved inertia [kg m²]", "Coulomb friction [N m]"] } else { quantities } {
            let cells = row(fitted, &format!("{} · {quantity}", model.tr.tr(owner)));
            let (config, fit, error) = (number(&cells[0]), number(&cells[1]), number(&cells[2]));
            // Within three standard errors, as on the command line
            // (`a_trace_from_run_replays_onto_itself_and_fits_its_own_config`).
            // (A mover that floats has no Coulomb friction to be found, on its axes or in its motors.)
            let contacts = 0..sim.machine.friction_contacts().len();
            let floats = quantity.starts_with("Coulomb")
                && cfg.f64("motor.friction_coulomb_nm").is_ok_and(|c| c == 0.0)
                && contacts.into_iter().all(|i| sim.machine.friction_curve(i, 1.0, 1.0)[0] == 0.0);
            assert!(
                (config > 0.0 || floats) && (fit - config).abs() < 3.0 * error && error > 0.0,
                "{}: {quantity} {cells:?}",
                entry.id
            );
        }
    }
    // What to change in the config, four lines per axis or motor (then the links' and what the values combine), in the
    // chosen language.
    let advice = model.trace_advice();
    assert!(
        advice.len() >= 4 * owners.len()
            && (owners.is_empty() || advice[0].starts_with(first.0) && advice[0].contains(" ± ")),
        "{advice:?}"
    );
    model.set_language("de");
    assert!(
        (owners.is_empty() || model.trace_advice()[0].starts_with(first.1))
            && model.trace_tables()[1][0][0] == "Größe"
            && model.trace_tables()[0][1][0] == "Moment, Effektivwert [N m]"
    );
    assert!(!model.outdated(Analysis::Trace));
    model.set_param("effects.payload", toml::Value::Boolean(true));
    assert!(model.outdated(Analysis::Trace));

    // A file that is not there, a file that is no trace and a trace too short to replay.
    let refused = |model: &mut Model, file: String| {
        model.inputs.trace_file = file;
        model.run_analysis(Analysis::Trace);
        wait_for_jobs(model);
        model.messages.last().unwrap().clone()
    };
    assert_eq!(refused(&mut model, temp_file(entry, "no-such-trace.csv")).0, "ui-file-unreadable");
    let other = temp_file(entry, "no-trace.csv");
    std::fs::write(&other, "line,0.5\n").unwrap();
    assert_eq!(refused(&mut model, other.clone()).0, "error-trace-column");
    std::fs::write(&other, rows[..4].join("\n")).unwrap();
    assert_eq!(refused(&mut model, other).0, "error-trace-short");
    // The result that was there stays.
    assert_eq!(model.trace_tables().len(), 3);
}
per_machine!(a_trace_is_replayed_and_fitted_in_the_app);

/// A drive that trips on DC link overvoltage takes all drives off, which used to show only as a machine that
/// stops. Now it is said, once per trip, for the machine in the app, and for an analysed cycle that trips.
/// The DC link here has a hundredth of its capacitors and a resistor that takes 5 W, so the first hard
/// braking is too much for it.
fn a_drive_that_trips_is_reported(entry: &'static MachineEntry) {
    let trips = |events: &[Event]| events.iter().filter(|e| matches!(e, Event::Refused("ui-drive-tripped", _))).count();
    let mut cfg = entry.config();
    // A drive named per motor brings its own DC link and resistor from the catalogue: the weak link is had without it.
    let named = named_per_motor(&cfg, "drive");
    named.iter().for_each(|path| cfg.set_text(&format!("{path} = \"\"")).unwrap());
    // Of every drive: one of another size than the shared one has its own capacitors in [ratings.<motor>].
    let small = |path: &str| match path.rsplit('.').next() {
        Some("dc_link_capacitance_uf") => Some(1.4),
        Some("braking_resistor_peak_w") => Some(5.0),
        _ => None,
    };
    let ratings = cfg.leaves().into_iter().filter(|(path, _)| path.starts_with("ratings."));
    let weak: Vec<(String, f64)> = ratings.filter_map(|(path, _)| Some((path.clone(), small(&path)?))).collect();
    weak.iter().for_each(|(path, value)| cfg.set_text(&format!("{path} = {value:?}")).unwrap());
    let mut runner = Runner::new(entry, &cfg).unwrap();
    let mut events = Vec::new();
    // A stacker crane reaches its first hard braking, the end of its long travel, after some 10 s. Returns how long it ran.
    let until_a_trip = |runner: &mut Runner, events: &mut Vec<Event>| {
        runner.handle(Request::Command(Command::StartCycle), events);
        (1..=4).find(|_| (runner.advance(5.0, events), trips(events) > 0).1).map_or(20.0, |n| 5.0 * f64::from(n))
    };
    let run = until_a_trip(&mut runner, &mut events);
    if trips(&events) == 0 {
        // A belt conveyor's friction stops it before its motor has to: its drive feeds back a millijoule a cycle, and
        // nothing lifts the link's voltage. Nor where the drives share a link and hold a floating mover up on it: a planar
        // motor's coils take more all the time (some 25 W) than its axes brake with (a few watts, 0.15 J a cycle).
        let load =
            sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &entry.config()).unwrap())
                .unwrap();
        let fed_back: f64 = load.motors.iter().map(|m| m.energy_regenerated).sum();
        let copper = load.budget.as_ref().unwrap().rows.iter().filter(|r| r.id.starts_with("copper."));
        let held: f64 = copper.map(|r| r.energy).sum::<f64>() / load.duration;
        let braking: f64 = load.motors.iter().map(|m| m.peak_regenerated_power).sum();
        let taken = cfg.bool("effects.shared_dc_link").unwrap() && braking < held;
        assert!(
            load.duration < run && (fed_back < 0.01 || taken),
            "{}: no trip, {fed_back} J fed back, at most {braking} W beside {held} W in the windings",
            entry.id
        );
        return;
    }
    assert!(trips(&events) == 1 && !runner.sim.control.enabled(), "{}: {} trips reported", entry.id, trips(&events));
    // Enabled and sent off again, the next trip is a new one.
    events.clear();
    runner.handle(Request::Command(Command::Enable), &mut events);
    runner.advance(0.5, &mut events);
    assert!(trips(&events) == 0 && runner.sim.control.enabled(), "{}: {events:?}", entry.id);
    until_a_trip(&mut runner, &mut events);
    assert_eq!(trips(&events), 1, "{}", entry.id);

    let mut model = Model::new(entry, "en");
    named.iter().for_each(|path| model.set_param(path, toml::Value::String(String::new())));
    weak.iter().for_each(|(path, value)| model.set_param(path, toml::Value::Float(*value)));
    model.run_analysis(Analysis::Cycle);
    wait_for_jobs(&mut model);
    assert!(model.runs.is_empty(), "{}: interrupted cycle was archived", entry.id);
    assert_eq!(
        model.messages.iter().filter(|m| m.0 == "ui-analysis-tripped").count(),
        1,
        "{}: {:?}",
        entry.id,
        model.messages
    );
    assert!(
        model.cycle_tables()[2].iter().any(|row| row[0] == "Highest DC link voltage [V]" && row[4] == "FAIL"),
        "{}: {:?}",
        entry.id,
        model.cycle_tables()[2]
    );
    model.set_speed(10.0);
    model.command(Command::StartCycle);
    simulate(&mut model, run + 3.0);
    assert_eq!(
        model.messages.iter().filter(|m| m.0 == "ui-drive-tripped").count(),
        1,
        "{}: {:?}",
        entry.id,
        model.messages
    );
    for lang in LANGUAGES {
        model.set_language(lang);
        assert!(model.tr.has("ui-drive-tripped") && model.tr.has("ui-analysis-tripped"));
    }
}
per_machine!(a_drive_that_trips_is_reported);

/// The travelled path for the 3D view. From the simulation steps, not from the frames: a point per 0.1 mm of
/// travel however long a frame takes (it was one point per frame, 13 mm apart at speed). It starts when the
/// machine takes a trajectory and not when it refuses one, ends on a reconfigure and on the start of a
/// cycle (and at its cap drops the oldest points: `the_travelled_path_drops_its_oldest_points_at_its_cap`).
fn the_travelled_path_follows_every_step_and_starts_and_ends_with_the_path(entry: &'static MachineEntry) {
    let apart = |a: [f64; 3], b: [f64; 3]| (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt();
    let starts = |events: &[Event]| {
        events.iter().filter_map(|e| if let Event::TrailStart(at) = e { Some(*at) } else { None }).collect::<Vec<_>>()
    };
    let mut runner = Runner::new(entry, &entry.config()).unwrap();
    // A trail needs the tool as a point in the scene, which a machine may not have (the rotary table: an angle).
    if runner.sim.tool_point().is_none() {
        return;
    }
    let axes = runner.sim.machine.axes().to_vec();
    let far: Vec<f64> = axes.iter().map(|a| a.min + 0.75 * (a.max - a.min)).collect();
    // The tool at rest is off its pose by what the gears give way (an arm's twist, some mm at its tool). On a machine
    // in metres that is its setpoint slack, a distance already: 0.1 mm on the belts, 2.32 mm on the delta (its
    // gearboxes' twist under the arms' weight and half their backlash). There, with the forearms as rods since
    // 13 November, the tool rests 1.48 mm off `far` (1.22 mm with the lumped forearms) and the trail ends 1.006 mm
    // off it (0.884 mm), past the 1 mm this bound had without the slack.
    let twist = if axes.iter().all(|a| a.unit == "m") {
        runner.sim.machine.setpoint_slack()
    } else {
        twist_in_scene(runner.sim.machine.as_ref(), &far)
    };
    let points = runner.sim.plan_path(&[sim_components::path::Piece::Line(far.clone())], false).unwrap();
    let duration = points[points.len() - 1].0;

    // Refused (it starts elsewhere): no trail, and none while the machine stands.
    let mut events = Vec::new();
    let elsewhere = points.iter().map(|(t, _)| (*t, far.clone())).collect();
    runner.handle(Request::Command(Command::Trajectory(elsewhere)), &mut events);
    runner.advance(0.05, &mut events);
    assert!(
        matches!(events[0], Event::Refused("error-trajectory-start", _))
            && starts(&events).is_empty()
            && trailed(&events).is_empty(),
        "{}",
        entry.id
    );

    // Taken: the trail starts where the tool stands and follows it in frames of 16 ms.
    events.clear();
    let from = runner.sim.tool_point().unwrap();
    runner.handle(Request::Command(Command::Trajectory(points)), &mut events);
    assert_eq!(starts(&events), [Some(from)], "{}", entry.id);
    for _ in 0..((duration + 0.3) / 0.016) as usize {
        runner.advance(0.016, &mut events);
    }
    let (trail, to) = (trailed(&events), runner.sim.machine.scene_point(&far).unwrap());
    let widest = std::iter::once(&from).chain(&trail).zip(&trail).map(|(a, b)| apart(*a, *b)).fold(0.0, f64::max);
    // 0.1 mm and what the tool travels in one step: below 0.2 mm on the belt machines, 0.1 mm + 3 m/s × 62.5 us on
    // the delta.
    let step = axes.iter().map(|a| a.max_vel * a.max_vel).sum::<f64>().sqrt() * runner.sim.dt;
    assert!(widest > 1e-4 && widest < f64::max(2e-4, 1e-4 + step), "{}: {widest} m between two points", entry.id);
    assert!(
        trail.len() as f64 > 0.9 * apart(from, to) / 2e-4 && apart(trail[trail.len() - 1], to) < 1e-3 + twist,
        "{}: {} points over {} m, {} m from its end",
        entry.id,
        trail.len(),
        apart(from, to),
        apart(trail[trail.len() - 1], to)
    );

    // The trail ends with the path: a move after it adds no points and says nothing, and the finished
    // trail stays until the reconfigure below.
    events.clear();
    let back: Vec<f64> = axes.iter().map(|a| a.min + 0.25 * (a.max - a.min)).collect();
    runner.handle(Request::Command(Command::MoveTo(back)), &mut events);
    runner.advance(1.0, &mut events);
    assert!(apart(runner.sim.tool_point().unwrap(), to) > 0.01, "{}: the move did not run", entry.id);
    assert!(
        starts(&events).is_empty() && trailed(&events).is_empty(),
        "{}: {} points from a move after the path",
        entry.id,
        trailed(&events).len()
    );

    // A reconfigure ends it, and so does a cycle after the next path; a cycle with no trail says nothing.
    events.clear();
    runner.handle(Request::Reconfigure(entry.config()), &mut events);
    assert_eq!(starts(&events), [None], "{}", entry.id);

    // Commands the machine takes while the path runs: a stop after the segment and an enable leave it
    // running, and the trail grows to the path's end (it stopped at the command). Drives off ends both.
    for (command, runs_on) in [(Command::Stop, true), (Command::Enable, true), (Command::Disable, false)] {
        let mut runner = Runner::new(entry, &entry.config()).unwrap();
        let points = runner.sim.plan_path(&[sim_components::path::Piece::Line(far.clone())], false).unwrap();
        events.clear();
        runner.handle(Request::Command(Command::Trajectory(points)), &mut events);
        runner.advance(0.5 * duration, &mut events);
        let before = trailed(&events).len();
        runner.handle(Request::Command(command.clone()), &mut events);
        // Past the first step, in which a tool that is let go still moves.
        runner.advance(0.01, &mut events);
        let at_command = trailed(&events).len();
        runner.advance(0.5 * duration + 0.3, &mut events);
        let trail = trailed(&events);
        assert!(before > 10 && starts(&events).len() == 1, "{}: {command:?}", entry.id);
        if runs_on {
            assert!(
                apart(trail[trail.len() - 1], to) < 1e-3 + twist,
                "{}: the trail ends {} m before the path's end after {command:?}",
                entry.id,
                apart(trail[trail.len() - 1], to)
            );
        } else {
            assert!(
                trail.len() == at_command && apart(trail[trail.len() - 1], to) > 0.01,
                "{}: {} points after {command:?}",
                entry.id,
                trail.len() - at_command
            );
        }
    }
    events.clear();
    runner.handle(Request::Command(Command::StartCycle), &mut events);
    runner.advance(0.5, &mut events);
    assert!(starts(&events).is_empty() && trailed(&events).is_empty(), "{}: {:?}", entry.id, starts(&events));
    let mut runner = Runner::new(entry, &entry.config()).unwrap();
    let points = runner.sim.plan_path(&[sim_components::path::Piece::Line(far.clone())], false).unwrap();
    events.clear();
    runner.handle(Request::Command(Command::Trajectory(points)), &mut events);
    runner.advance(duration + 0.3, &mut events);
    events.clear();
    runner.handle(Request::Command(Command::StartCycle), &mut events);
    runner.advance(0.5, &mut events);
    assert!(starts(&events) == [None] && trailed(&events).is_empty(), "{}: {:?}", entry.id, starts(&events));
}
per_machine!(the_travelled_path_follows_every_step_and_starts_and_ends_with_the_path);

/// The points of the travelled path in these events.
fn trailed(events: &[Event]) -> Vec<[f64; 3]> {
    events
        .iter()
        .filter_map(|e| if let Event::Trail(points) = e { Some(points.clone()) } else { None })
        .flatten()
        .collect()
}

/// The travelled path at its cap of points drops the oldest: in a trail, and in the queue of a window that does not read.
#[test]
fn the_travelled_path_drops_its_oldest_points_at_its_cap() {
    use sim_app::session::{Outbox, TRAIL, extend_trail};
    let numbered = |from: usize, to: usize| (from..to).map(|n| [n as f64, 0.0, 0.0]).collect::<Vec<_>>();
    let mut trail = numbered(0, TRAIL - 10);
    extend_trail(&mut trail, &numbered(TRAIL - 10, TRAIL + 25));
    assert_eq!((trail.len(), trail[0][0], trail[TRAIL - 1][0]), (TRAIL, 25.0, (TRAIL + 24) as f64));
    let mut outbox = Outbox::default();
    outbox.push(Event::Trail(numbered(0, 5)));
    outbox.push(Event::TrailStart(Some([0.0; 3])));
    for chunk in 0..TRAIL / 1000 + 2 {
        outbox.push(Event::Sample(vec![chunk as f64], None));
        outbox.push(Event::Trail(numbered(1000 * chunk, 1000 * (chunk + 1))));
    }
    let events = outbox.drain();
    // The points of the path before the start are gone, the rest is one event after the start.
    assert!(
        matches!(events[0], Event::TrailStart(Some(_)))
            && events.iter().filter(|e| matches!(e, Event::Trail(_))).count() == 1
    );
    let waiting = trailed(&events);
    assert_eq!((waiting.len(), waiting[0][0], waiting[TRAIL - 1][0]), (TRAIL, 2000.0, (TRAIL + 1999) as f64));
}

/// A config file in the app, as `--config FILE` on the command line: opened, it replaces the running config
/// as switching machine does; saved, it holds every value changed in the panels, with the comments and the
/// layout of the file it was read from; opened again, it is the same config. A file that cannot be read, or
/// that the machine refuses, is reported in words and the running config stays.
#[test]
fn a_config_file_is_opened_changed_saved_and_opened_again() {
    for entry in MACHINES.iter().copied() {
        let mut model = Model::new(entry, "en");
        let (original, saved) = (temp_file(entry, "config.toml"), temp_file(entry, "saved.toml"));
        std::fs::write(&original, entry.default_config).unwrap();
        model.open_config(&original);
        assert_eq!((model.config == entry.config(), model.inputs.config_file.as_str()), (true, original.as_str()));
        assert_eq!(model.messages.last(), Some(&("ui-config-opened", original.clone())));
        wait_for_data(&mut model);

        // A value and an effect switch changed in the panels.
        let key = payload_key(&model.config);
        let payload = model.config.f64(key).unwrap() + 0.75;
        model.set_param(key, toml::Value::Float(payload));
        let (switch, _, on) = model.effects().into_iter().next().unwrap();
        model.set_param(&switch, toml::Value::Boolean(!on));
        let changed = model.config.clone();
        model.save_config(&saved);
        assert_eq!(model.messages.last(), Some(&("ui-config-saved", saved.clone())));
        // Line for line the file it was read from, but for the two values.
        let text = std::fs::read_to_string(&saved).unwrap();
        assert_eq!(text.lines().count(), entry.default_config.lines().count(), "{text}");
        let differ: Vec<(&str, &str)> =
            entry.default_config.lines().zip(text.lines()).filter(|(a, b)| a != b).collect();
        assert_eq!(differ.len(), 2, "{}: {differ:?}", entry.id);
        assert!(
            differ.iter().any(|(_, line)| line.starts_with(&format!("{} = ", key.rsplit('.').next().unwrap()))),
            "{differ:?}"
        );

        // Opened again, it is the config as it was changed.
        model.open_config(&saved);
        assert!(model.config == changed && model.config.f64(key).unwrap() == payload, "{}", entry.id);
        wait_for_data(&mut model);
        assert!(
            model.messages.iter().all(|m| m.0.starts_with("limit-") || m.0.starts_with("ui-config-")),
            "{:?}",
            model.messages
        );

        // A changed array is not written over the old text: the file is written plainly and still reads back.
        let mut moved = model.config.clone();
        // 10 mm (a quarter of the range on a shorter axis: a mover's height has 3.5 mm) towards the middle of each axis: a start pose may be 10 mm from an end (the linear delta's at its top),
        // where -1.13 + 0.01 lies a rounding beyond -1.12.
        let middle = |a: &sim_core::AxisInfo| 0.5 * (a.min + a.max);
        let pose: Vec<f64> = moved
            .f64s("start.pose")
            .unwrap()
            .iter()
            .zip(&model.session.axes)
            .map(|(p, a)| p + 0.01_f64.min(0.25 * (a.max - a.min)) * (middle(a) - p).signum())
            .collect();
        moved.set_text(&format!("start.pose = {pose:?}")).unwrap();
        std::fs::write(&original, moved.to_text().unwrap()).unwrap();
        model.open_config(&original);
        assert!(model.config == moved, "{}: {:?}", entry.id, model.messages);

        // Files that do not load: a misspelt key, a value the machine refuses, a file that is not there. The
        // message says why in the user's language, and the config that runs stays.
        let mut refused = entry.config();
        refused.set_text(&format!("start.pose = {:?}", vec![1000.0; pose.len()])).unwrap();
        let bad_files = [
            ("format_version = 1\n[mass]\npayload_kgg = 1.0\n".to_string(), "error-config-unknown"),
            (refused.to_text().unwrap(), "error-config-invalid"),
            (String::new(), "ui-file-unreadable"),
        ];
        for (text, key) in bad_files {
            let broken = temp_file(entry, "broken.toml");
            let _ = std::fs::remove_file(&broken);
            if !text.is_empty() {
                std::fs::write(&broken, text).unwrap();
            }
            model.open_config(&broken);
            assert_eq!(model.messages.last().map(|m| m.0), Some(key), "{:?}", model.messages);
            assert!(model.config == moved && model.inputs.config_file == original, "{}", entry.id);
            for lang in LANGUAGES {
                model.set_language(lang);
                assert!(model.tr.has(key));
            }
            model.set_language("en");
        }
        // The simulation that was running runs on.
        wait_for_data(&mut model);
        let before = model.history.back().unwrap()[0];
        simulate(&mut model, 0.05);
        assert!(model.history.back().unwrap()[0] > before);
    }
}

/// Switching machine forgets the config file: Save wrote the new machine's config over the file of the machine
/// left. And a file that holds another machine's config is not overwritten, also when it is typed in: the
/// message says so in words and the file stays as it was.
#[test]
fn saving_after_a_machine_switch_does_not_overwrite_the_other_machines_file() {
    let (first, second) = (MACHINES[0], MACHINES[1]);
    let file = temp_file(first, "own-config.toml");
    std::fs::write(&file, first.default_config).unwrap();
    let mut model = Model::new(first, "en");
    model.open_config(&file);
    assert_eq!(model.inputs.config_file, file);
    model.set_machine(second);
    assert_eq!(model.inputs.config_file, "", "the file of the machine left is still in the field");
    model.save_config(&file);
    assert_eq!(
        std::fs::read_to_string(&file).unwrap(),
        first.default_config,
        "the other machine's file was overwritten"
    );
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-other-machine"), "{:?}", model.messages);
    for lang in LANGUAGES {
        model.set_language(lang);
        assert!(model.tr.has("ui-config-other-machine"));
    }
    // A file of the machine's own, or one that is no config, is written as before.
    let own = temp_file(second, "own-config.toml");
    std::fs::write(&own, "not a config").unwrap();
    model.save_config(&own);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-saved"));
    model.save_config(&own);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-saved"));
}

/// The motor a measured response was taken on is a number of the machine shown: switched to a machine with
/// fewer motors, it is one that machine has. It stayed at the old number, and the fit was refused with
/// `error-config-invalid` "motor".
#[test]
fn switching_to_a_machine_with_fewer_motors_keeps_the_sweep_motor_in_range() {
    let motors = |entry: &'static sim_core::MachineEntry| Model::new(entry, "en").session.motors.len();
    let many = MACHINES.iter().copied().max_by_key(|m| motors(m)).unwrap();
    let few = MACHINES.iter().copied().min_by_key(|m| motors(m)).unwrap();
    assert!(motors(many) > motors(few));
    let mut model = Model::new(many, "en");
    model.inputs.sweep_motor = motors(many) - 1;
    model.set_machine(few);
    assert!(
        model.inputs.sweep_motor < model.session.motors.len(),
        "motor {} of {}",
        model.inputs.sweep_motor,
        model.session.motors.len()
    );
}

/// Parts typed by name, as `--motor`, `--supply` and `--gearbox` on the command line: the config they give
/// is the one the command line runs, and the one the motor search's button gives for the same motor. Names
/// the catalogue does not have are refused in words. A file without `[parts]` takes names too, as on the command line.
#[test]
fn typed_part_names_give_the_config_of_the_search_button_and_the_command_line() {
    use sim_components::catalog::resolve;
    let entry = MACHINES[0];
    let motor = "1FK2104-5AK";
    let mut typed = Model::new(entry, "en");
    assert_eq!(typed.inputs.parts, parts_of(&["", "400v"]));
    // With the converter the search pairs with this motor, which its button names too.
    typed.inputs.parts = parts_of(&[motor, "400v", "", "6SL3210-5HE11-5UF0"]);
    typed.apply_parts();
    // The command line: `--motor 1FK2104-5AK --supply 400v`, the parts put in by `resolve`.
    let mut cli = entry.config();
    cli.set_text(&format!("parts.motor = {motor:?}")).unwrap();
    cli.set_text(r#"parts.motor_supply = "400v""#).unwrap();
    cli.set_text(r#"parts.drive = "6SL3210-5HE11-5UF0""#).unwrap();
    assert!(resolve(entry, &typed.config).unwrap() == resolve(entry, &cli).unwrap());
    // The search's button, for the same motor.
    let mut searched = Model::new(entry, "en");
    searched.inputs.series = motor.into();
    searched.run_analysis(Analysis::Search);
    wait_for_analysis(&mut searched);
    assert_eq!(searched.search_table().unwrap()[1][0], motor);
    searched.use_candidate(0);
    assert!(searched.config == *typed.config, "{:?}", searched.messages);
    assert_eq!(searched.inputs.parts, typed.inputs.parts);
    // The running simulation takes it.
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(300) {
        typed.poll();
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(typed.messages.iter().all(|m| m.0.starts_with("limit-")), "{:?}", typed.messages);
    // A gearbox too, and then none again.
    typed.inputs.parts[2] = "NRK070-04-5".into();
    typed.apply_parts();
    cli.set_text(r#"parts.gearbox = "NRK070-04-5""#).unwrap();
    assert!(resolve(entry, &typed.config).unwrap() == resolve(entry, &cli).unwrap());
    typed.inputs.parts[2] = String::new();
    typed.apply_parts();
    assert_eq!(typed.config.get("parts.gearbox").unwrap().as_str(), Some(""));

    // Names the catalogue does not have, and a supply it has no data for: refused, the config stays. The simulation refuses
    // the names, so its answer is waited for.
    let refused = |model: &mut Model, said: (&'static str, &str)| {
        let start = Instant::now();
        while model.messages.last().is_none_or(|(key, name)| (*key, name.as_str()) != said) {
            assert!(start.elapsed() < PATIENCE, "{said:?} is not said: {:?}", model.messages);
            model.poll();
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    let before = typed.config.clone();
    for (parts, (key, name)) in [
        (["1FK9999-9XX", "400v", "", "", "", "", ""], ("error-config-part-motor", "1FK9999-9XX")),
        ([motor, "400v", "NRK999-04-5", "", "", "", ""], ("error-config-part-gearbox", "NRK999-04-5")),
        ([motor, "110v", "", "", "", "", ""], ("ui-search-bad-supply", "110v")),
        ([motor, "400v", "", "6SL0000-0XX00-0XX0", "", "", ""], ("error-config-part-drive", "6SL0000-0XX00-0XX0")),
        ([motor, "400v", "", "", "XT5-25", "", ""], ("error-config-part-belt", "XT5-25")),
        ([motor, "400v", "", "", "", "EXCT-99", ""], ("error-config-part-axis", "EXCT-99")),
        ([motor, "400v", "", "", "", "", "8 81x40"], ("error-config-part-beam", "8 81x40")),
    ] {
        typed.inputs.parts = parts_of(&parts);
        typed.apply_parts();
        refused(&mut typed, (key, name));
        assert!(typed.config == before && typed.tr.tr_arg(key, name).contains(name));
    }
    // A config without `[parts]` takes a name, as on the command line, and one the catalogue does not have is refused.
    let mut table: toml::Table = entry.default_config.parse().unwrap();
    table.remove("parts");
    let file = temp_file(entry, "no-parts.toml");
    std::fs::write(&file, toml::to_string(&table).unwrap()).unwrap();
    typed.open_config(&file);
    assert_eq!(typed.inputs.parts, parts_of(&[]));
    let opened = typed.config.clone();
    typed.inputs.parts[0] = "1FK9999-9XX".into();
    typed.apply_parts();
    refused(&mut typed, ("error-config-part-motor", "1FK9999-9XX"));
    assert!(typed.config == opened);
    typed.inputs.parts[0] = motor.into();
    typed.apply_parts();
    let mut cli = sim_components::load_config(entry, &toml::to_string(&table).unwrap()).unwrap();
    sim_components::set_config_text(entry, &mut cli, &format!("parts.motor = {motor:?}")).unwrap();
    assert!(typed.config == cli && typed.config != opened, "{:?}", typed.messages.last());
}

/// The overlay of a replay in the app, as `sim-cli replay --out` writes it: per quantity and motor the trace and
/// the simulation of its setpoints, and exported as CSV the same file the command line writes
/// (`trace::overlay_csv`, which `cli.rs` checks against the command line's file).
fn the_replayed_trace_is_overlaid_and_exported_in_the_app(entry: &'static MachineEntry) {
    // Since 13 November the delta too: replay takes a transformation that is not linear. Every machine on a thread of
    // its own: one after the other, the 22 machines of 14 November 2026 (twice as many as before, some of them ten
    // times as slow to simulate, replay and fit) took over 15 minutes.
    let mut cfg = entry.config();
    cfg.set_text("effects.payload = false").unwrap();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let mut measured = sim_components::trace::Trace::default();
    for step in 0..=(3.0 / sim.dt).round() as u64 {
        if step % 4 == 0 {
            measured.record(&sim);
        }
        sim.step();
    }
    let ids: Vec<&str> = sim.machine.motors().iter().map(|m| m.id).collect();
    let file = temp_file(entry, "overlay-trace.csv");
    let mut text = String::from("time");
    for id in &ids {
        text += &["angle_setpoint", "angle", "speed", "torque"].map(|n| format!(",motor.{id}.{n}")).concat();
    }
    for (row, time) in measured.time.iter().enumerate() {
        text += &format!("\n{time:.9e}");
        for m in &measured.motors {
            text += &[m.setpoint[row], m.angle[row], m.speed[row], m.torque[row]].map(|v| format!(",{v:.9e}")).concat();
        }
    }
    std::fs::write(&file, &text).unwrap();
    let measured = sim_components::trace::Trace::parse(&text, sim.machine.motors()).unwrap();
    let simulated = sim_components::trace::replay(entry, &cfg, &measured).unwrap();

    let mut model = Model::new(entry, "en");
    // The machine in the app stands meanwhile (`the_app_optimises_the_cycle_and_applies_the_settings`).
    model.set_paused(true);
    assert!(model.overlay().is_empty());
    model.set_param("effects.payload", toml::Value::Boolean(false));
    model.inputs.trace_file = file;
    model.run_analysis(Analysis::Trace);
    wait_for_analysis(&mut model);
    let overlay = model.overlay();
    assert_eq!(
        overlay.iter().map(|(key, _)| *key).collect::<Vec<_>>(),
        ["ui-overlay-torque", "ui-overlay-speed", "ui-overlay-error"]
    );
    for (q, (_, motors)) in overlay.iter().enumerate() {
        assert_eq!(motors.len(), ids.len());
        for (k, [m, s]) in motors.iter().enumerate() {
            let column = |t: &sim_components::trace::MotorTrace| {
                [t.torque.clone(), t.speed.clone(), t.following_error()][q].clone()
            };
            let line = |values: Vec<f64>| measured.time.iter().zip(values).map(|(t, v)| [*t, v]).collect::<Vec<_>>();
            assert!(
                *m == line(column(&measured.motors[k])) && *s == line(column(&simulated.motors[k])),
                "{}: quantity {q}, motor {k}",
                entry.id
            );
        }
    }
    // The replay is close to the trace, and not the same: the drawn lines are two, of one motor at least (a stacker
    // crane's travel motor stands through these 3 s).
    assert!(overlay[0].1.iter().any(|[measured, simulated]| measured != simulated));
    let exported = temp_file(entry, "overlay.csv");
    model.export_overlay(std::path::Path::new(&exported));
    wait_for_exports(&mut model);
    assert_eq!(model.messages.last().unwrap().0, "ui-overlay-exported");
    let written = std::fs::read_to_string(&exported).unwrap();
    assert!(written == sim_components::trace::overlay_csv(&ids, &measured, &simulated), "{}", entry.id);
    assert!(
        written.starts_with(&format!(
            "time,motor.{0}.torque_measured,motor.{0}.torque_simulated,motor.{0}.speed_measured",
            ids[0]
        )) && written.lines().count() == 1 + measured.time.len()
    );
    model.clear(Analysis::Trace);
    assert!(model.overlay().is_empty());
}
per_machine!(the_replayed_trace_is_overlaid_and_exported_in_the_app);

/// The operating points in the app, as `sim-cli analyze --points` writes them (`MotorLoad::points`, which
/// `cli.rs` checks against the command line's file), over the torque-speed curves. The peak curve by hand: the peak
/// torque both ways up to the rated speed, falling straight to nothing at the no-load speed in the direction
/// of motion, and the peak torque against the motion at every speed. The S1 curve: the motor-s1 verdict's line, from the
/// static torque at standstill to the rated torque at the rated speed and on, both ways.
fn the_operating_points_are_shown_over_the_torque_speed_curve(entry: &'static MachineEntry) {
    // The machine in the app stands meanwhile (`the_app_optimises_the_cycle_and_applies_the_settings`).
    let mut model = Model::new(entry, "en");
    model.set_paused(true);
    assert!(
        model.points_plot(Analysis::Cycle).is_none()
            && model.points_plot(Analysis::Path).is_none()
            && model.points_table(0..10).is_none()
    );
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &entry.config()).unwrap())
        .unwrap();
    let all: Vec<(usize, (f64, f64))> =
        load.motors.iter().enumerate().flat_map(|(k, m)| m.points.iter().map(move |p| (k, *p))).collect();
    let (count, table) = model.points_table(0..all.len()).unwrap();
    // One per millisecond of the cycle (0.72 s on the delta).
    assert!(count == all.len() && count > 700 * load.motors.len(), "{}: {count} points", entry.id);
    // A machine of linear motors (the linear-motor axis, a track's movers) in m/s and N.
    let linear = model.motors_linear();
    let units =
        if linear { ["Motor speed [m/s]", "Motor force [N]"] } else { ["Motor speed [rad/s]", "Motor torque [N m]"] };
    assert_eq!(table[0], ["Motor", units[0], units[1]]);
    for (row, (k, (speed, torque))) in table[1..].iter().zip(&all) {
        // A linear motor beside rotary ones (the planar motor) says its units beside its name.
        let mut name = model.tr.tr(model.session.motors[*k].key).to_string();
        if model.motor_is_linear(*k) != linear {
            name += " [Motor speed [m/s]; Motor force [N]]";
        }
        assert!(
            row[0] == name && shows(&row[1], *speed) && shows(&row[2], *torque),
            "{}: {row:?} against {speed}, {torque}",
            entry.id
        );
    }
    // A window of the rows, as the window draws them: the header and the rows asked for.
    let (_, window) = model.points_table(count - 3..count + 5).unwrap();
    assert!(window.len() == 4 && shows(&window[3][2], all[count - 1].1.1), "{window:?}");

    let (points, curves) = model.points_plot(Analysis::Cycle).unwrap();
    for (k, m) in load.motors.iter().enumerate() {
        assert_eq!(points[k], m.points.iter().map(|(s, t)| [*s, *t]).collect::<Vec<_>>());
    }
    // Per motor its own drive's curves, sampled densely: the peak curve is `torque_curve` at every sampled speed
    // (with the fade without field weakening: the peak torque at standstill, nothing at the no-load speed in the
    // direction of motion), the S1 line the verdict's.
    let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    assert_eq!(curves.len(), load.motors.len());
    for (k, chart) in curves.iter().enumerate() {
        let drive = sim.control.drive_params_of(k);
        assert_eq!(chart.peak[0].len(), sim_components::charts::CURVE_POINTS);
        for (high, low) in chart.peak[0].iter().zip(&chart.peak[1]) {
            assert_eq!((low[1], high[1]), drive.torque_curve(high[0]), "{}: motor {k}", entry.id);
        }
        let middle = sim_components::charts::CURVE_POINTS / 2;
        // At standstill the peak torque; with field weakening (on by default since 13 November 2026) that of the d-q
        // model within the maximum current, a hair below it where the catalogue rounds (14.99994 of 15 N m).
        // The d-q model's current circle is the smaller of motor's and drive's: where the drive gives less current than
        // the motor takes at its peak torque (a 15 A Motor Module against the 1FK7's 17.8 A for 18 N m),
        // the curve stands at the drive's torque.
        let peak = if drive.field_weakening.is_some() && drive.drive_max_current < drive.max_current {
            drive.peak_torque.min(drive.torque_of(drive.drive_max_current))
        } else {
            drive.peak_torque
        };
        let standstill = drive.torque_curve(0.0).1;
        assert!(standstill <= peak && standstill > 0.999 * peak, "{}: {standstill} against {peak}", entry.id);
        assert_eq!(chart.peak[0][middle], [0.0, standstill]);
        // The S1 line, symmetric through standstill, is the motor-s1 verdict's (`analysis::s1_torque`; none without a
        // stall current, as the verdict has none then) wherever it is read, up to the rated speed both ways.
        let cfg = sim_components::catalog::motor_config(&entry.config(), &load.motors[k].id).unwrap();
        if sim_components::analysis::s1_torque(&cfg, 0.0).unwrap().is_none() {
            assert!(chart.s1.iter().all(|line| line.is_empty()), "{}: {:?}", entry.id, chart.s1);
        } else {
            // Symmetric through standstill, straight between its corners (standstill, and where it falls to nothing: the
            // small Z and turn motors of the four-axis parallel arms, whose config gives them the arms' stall current).
            let line = &chart.s1[0];
            let n = line.len();
            assert!(n % 2 == 1 && line[n / 2][0] == 0.0, "{}: {line:?}", entry.id);
            assert!(line.iter().zip(line.iter().rev()).all(|(a, b)| a[0] == -b[0] && a[1] == b[1]), "{}", entry.id);
            assert!(chart.s1[1].iter().zip(line).all(|(low, high)| low == &[high[0], -high[1]]), "{}", entry.id);
            let w = drive.rated_speed;
            for speed in [0.0, 0.5 * w, w, -0.5 * w, -w] {
                let i = line.windows(2).position(|p| p[0][0] <= speed && speed <= p[1][0]).unwrap();
                let ([a, ta], [b, tb]) = (line[i], line[i + 1]);
                let drawn = ta + (tb - ta) * (speed - a) / (b - a);
                let s1 = sim_components::analysis::s1_torque(&cfg, speed).unwrap().unwrap();
                assert!(
                    (drawn - s1).abs() < 1e-9 * s1,
                    "{}: motor {k} at {speed} rad/s: {drawn} against {s1}",
                    entry.id
                );
            }
        }
        // The cycle runs inside the motor's curve.
        for (speed, torque) in &load.motors[k].points {
            assert!(
                speed.abs() < drive.max_speed && torque.abs() <= drive.peak_torque,
                "{}: motor {k} at {speed} rad/s and {torque} N m, rated speed {} rad/s, maximum {} rad/s, peak {} N m",
                entry.id,
                drive.rated_speed,
                drive.max_speed,
                drive.peak_torque
            );
        }
    }
    // Nothing of a path before one was run.
    assert!(model.points_plot(Analysis::Path).is_none());
    model.set_language("de");
    let speed = if linear { "Motorgeschwindigkeit [m/s]" } else { "Motordrehzahl [rad/s]" };
    assert_eq!(model.points_table(0..1).unwrap().1[0][1], speed);
    model.clear_analysis();
    assert!(model.points_plot(Analysis::Cycle).is_none());
}
per_machine!(the_operating_points_are_shown_over_the_torque_speed_curve);

/// A frequency response as `sim-cli sweep` writes it.
fn sweep_csv(points: &[sim_components::analysis::SweepPoint]) -> String {
    let rows: Vec<String> =
        points.iter().map(|p| format!("{:.4},{:.6e},{:.3}", p.frequency, p.gain, p.phase_deg)).collect();
    format!("frequency_hz,gain_rad_s_per_nm,phase_deg\n{}\n", rows.join("\n"))
}

/// The open-loop frequency response in the app, as `sim-cli sweep` gives it (`frequency_sweep`, which `cli.rs`
/// checks against the command line's output): every motor at the frequencies and amplitude typed, the numbers
/// the same, and the dip of the load on the belt read off each (`identify::resonance`). A sweep from 0 Hz is
/// refused.
fn the_frequency_response_is_measured_in_the_app(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    assert!(model.sweep_table().is_none());
    // The defaults of `sim-cli sweep`.
    let defaults = (
        5.0,
        500.0,
        sim_components::analysis::SWEEP_POINTS,
        sim_components::analysis::default_sweep_amplitude(entry, &entry.config()).unwrap(),
    );
    assert_eq!(
        (model.inputs.sweep_from, model.inputs.sweep_to, model.inputs.sweep_count, model.inputs.sweep_amplitude),
        defaults
    );
    (model.inputs.sweep_from, model.inputs.sweep_to, model.inputs.sweep_count, model.inputs.sweep_amplitude) =
        (50.0, 130.0, 30, 1.5);
    model.run_analysis(Analysis::Sweep);
    assert!(model.running(Analysis::Sweep));
    let before = model.history.len();
    wait_for_analysis(&mut model);
    // The simulation goes on beside the analysis (on a loaded machine its next sample can come after it).
    let start = Instant::now();
    while model.history.len() <= before && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(model.history.len() > before, "{}: the simulation stood still meanwhile", entry.id);
    let sweeps = model.sweeps.as_ref().unwrap();
    assert_eq!(sweeps.len(), model.session.motors.len());
    let frequencies = sim_components::analysis::log_spaced(50.0, 130.0, 30);
    let table = model.sweep_table().unwrap();
    assert_eq!(table[0][0], "Figure");
    // The numbers are those of `frequency_sweep`, checked on the first machine (the app runs the same code for every
    // one); on every machine the table shows the dip of the sweep the app measured.
    let (library, mut first) = (entry.id == MACHINES[0].id, Vec::new());
    for (k, points) in sweeps.iter().enumerate() {
        let expected = if library {
            sim_components::analysis::frequency_sweep(entry, &entry.config(), k, &frequencies, 1.5).unwrap()
        } else {
            points.clone()
        };
        if k == 0 {
            first = expected.clone();
        }
        // A frequency the machine never settles at (a wandering response) is left out and named below the table.
        let named = model.sweep_left_out[k].as_deref().map_or(0, |hz| hz.split(", ").count());
        assert!(
            points.len() + named == 30
                && points
                    .iter()
                    .zip(&expected)
                    .all(|(a, b)| (a.frequency, a.gain, a.phase_deg) == (b.frequency, b.gain, b.phase_deg)),
            "{}: motor {k}",
            entry.id
        );
        match sim_components::identify::resonance(&expected) {
            Some(r) => assert!(
                shows(&row(&table, "Resonance [Hz]")[k], r.frequency)
                    && shows(&row(&table, "Damping ratio")[k], r.damping),
                "{}: {table:?}",
                entry.id
            ),
            None => assert!(row(&table, "Resonance [Hz]")[k].is_empty()),
        }
    }
    // The first motor of both belt machines has its dip in this range (59.9 Hz and 84.5 Hz); the delta's gearboxes
    // put no dip there, and the rest is about one.
    let Some(rising) = sim_components::identify::resonance(&first) else {
        assert!(
            row(&table, "Resonance [Hz]")[0].is_empty()
                && (entry.build)(&entry.config()).unwrap().belt_sections().is_empty(),
            "{}",
            entry.id
        );
        return;
    };
    assert!(number(&row(&table, "Resonance [Hz]")[0]) > 55.0, "{}: {table:?}", entry.id);
    // The range typed from high to low gives the same dip. Its damping came out negative.
    (model.inputs.sweep_from, model.inputs.sweep_to) = (130.0, 50.0);
    model.run_analysis(Analysis::Sweep);
    wait_for_analysis(&mut model);
    let falling = model.sweep_table().unwrap();
    assert!(
        shows(&row(&falling, "Resonance [Hz]")[0], rising.frequency)
            && shows(&row(&falling, "Damping ratio")[0], rising.damping),
        "{}: {falling:?}",
        entry.id
    );
    model.set_language("de");
    assert_eq!(model.sweep_table().unwrap()[1][0], "Resonanz [Hz]");
    let stiffness = if model.config.get("belt.stiffness_ea_n").is_ok() {
        "belt.stiffness_ea_n"
    } else {
        "gearbox.stiffness_nm_rad"
    };
    model.set_param(stiffness, toml::Value::Float(4.0e5));
    assert!(model.outdated(Analysis::Sweep));

    model.inputs.sweep_from = 0.0;
    model.run_analysis(Analysis::Sweep);
    wait_for_jobs(&mut model);
    assert_eq!(model.messages.last().unwrap(), &("error-config-invalid", "frequency".to_string()));
    model.clear(Analysis::Sweep);
    assert!(model.sweep_table().is_none());
}
per_machine!(the_frequency_response_is_measured_in_the_app);

/// Stage 2 of the fit in the app, as `sim-cli fit --sweep` gives it (`identify::fit_sweep`, which `cli.rs` checks
/// against the command line's output). The measured response is that of the default machine, whose belt has
/// EA = 500 kN (the linear delta's 600 kN); the app's config says 0.8 of it, 400 kN (480 kN). By hand the stiffness is
/// off by 1 / 0.8 = 1.25, and the fit says so within its standard error, half a step of the sweep at the dip's flanks
/// carried through f ~ k^s (`SweepFit::stiffness`; s a little below 1/2 where the gearbox or the frame shares the mode).
/// The sweep has 60 points from 30 to 130 Hz, 2.5 % apart (from 50 Hz the softened belt's dip lost its lower flank): on 3.4 % the one-axis belt machine, its mode moving as k^0.47
/// with the gearbox's spring in series, read 1.2503 with an error of 0.052, above the 0.05 asked.
/// A file without a dip, a missing one and one that is no sweep are refused.
fn the_belt_stiffness_is_fitted_to_a_measured_response_in_the_app(entry: &'static MachineEntry) {
    // A machine with a belt.
    if (entry.build)(&entry.config()).unwrap().belt_sections().is_empty() {
        return;
    }
    let sweep = |count| {
        sim_components::analysis::frequency_sweep(
            entry,
            &entry.config(),
            0,
            &sim_components::analysis::log_spaced(30.0, 130.0, count),
            1.5,
        )
        .unwrap()
    };
    let points = sweep(60);
    let file = temp_file(entry, "sweep.csv");
    let text = sweep_csv(&points);
    std::fs::write(&file, &text).unwrap();

    let mut model = Model::new(entry, "en");
    assert!(model.sweep_fit_table().is_none() && model.sweep_fit_advice().is_none());
    model
        .set_param("belt.stiffness_ea_n", toml::Value::Float(0.8 * entry.config().f64("belt.stiffness_ea_n").unwrap()));
    (model.inputs.sweep_file, model.inputs.sweep_amplitude, model.inputs.sweep_motor) = (file.clone(), 1.5, 0);
    model.run_analysis(Analysis::SweepFit);
    wait_for_analysis(&mut model);
    let measured = sim_components::identify::parse_sweep(&text).unwrap();
    let fit = sim_components::identify::fit_sweep(entry, &model.config, 0, &measured, 1.5).unwrap().unwrap();
    let table = model.sweep_fit_table().unwrap();
    assert_eq!(table[0], ["Quantity", "Configuration", "Fitted", "Standard error"]);
    let motor = model.tr.tr(model.session.motors[0].key).to_string();
    let resonance = row(&table, &format!("{motor} · Resonance [Hz]"));
    assert!(
        shows(&resonance[0], fit.config.frequency)
            && shows(&resonance[1], fit.fitted.frequency)
            && shows(&resonance[2], fit.fitted.frequency_error),
        "{table:?}"
    );
    let damping = row(&table, &format!("{motor} · Damping ratio"));
    assert!(
        shows(&damping[0], fit.config.damping) && shows(&damping[1], fit.fitted.damping) && damping[2].is_empty(),
        "{table:?}"
    );
    let (factor, error) = fit.stiffness();
    assert!((factor - 1.25).abs() < error && error < 0.05, "{}: x {factor} +- {error}", entry.id);
    let advice = model.sweep_fit_advice().unwrap();
    assert!(
        advice == model.tr.tr_arg("fit-stiffness", &format!("× {factor:.3} ± {error:.3}"))
            && advice.starts_with("Stiffness between motor and load: × 1.2"),
        "{advice}"
    );
    model.set_language("de");
    assert!(model.sweep_fit_advice().unwrap().starts_with("Steifigkeit zwischen Motor und Last: × 1.2"));

    let refused = |model: &mut Model, file: String| {
        model.inputs.sweep_file = file;
        model.run_analysis(Analysis::SweepFit);
        wait_for_jobs(model);
        model.messages.last().unwrap().0
    };
    // The same response below its lowest dip has no upper flank to it. (The points from 90 Hz on, taken here before, hold
    // the T-shaped belt gantry's second dip near 103 Hz, which the config's sweep, run beyond the file's range, shows with
    // both flanks; and since the guides' bristle damping fades with the speed, 13 December 2026, the fit sets that dip,
    // 104 Hz, against the config's, with the one at 64 Hz below it.)
    let other = temp_file(entry, "sweep-without-dip.csv");
    let lowest = sim_components::identify::resonance(&measured).unwrap().frequency;
    let below: Vec<_> = measured.iter().copied().filter(|p| p.frequency < lowest).collect();
    std::fs::write(&other, sweep_csv(&below)).unwrap();
    assert_eq!(refused(&mut model, other.clone()), "fit-no-resonance");
    assert_eq!(refused(&mut model, temp_file(entry, "no-such-sweep.csv")), "ui-file-unreadable");
    std::fs::write(&other, "line,0.5\n").unwrap();
    assert_eq!(refused(&mut model, other), "error-trace-column");
    // The result that was there stays.
    assert!(model.sweep_fit_table().is_some());
}
per_machine!(the_belt_stiffness_is_fitted_to_a_measured_response_in_the_app);

/// The effect views on every machine, against the analysis and the machine they come from. Live: per motor the
/// four parts of its torque and the torque itself over the scopes' window, the parts adding up to the torque at
/// every point. Over the analysed cycle: the peak and RMS of each part as `analyse_cycle` has them, and the energy
/// budget row by row, with what is not accounted for below `BUDGET_TOLERANCE` of the supply. Per friction contact:
/// the curve is the machine's `friction_curve` at the guide load of the newest sample, over the axis's speed limit
/// both ways, and the point is the newest speed and friction force, which the three parts add up to.
fn the_effect_views_show_torque_parts_energy_budget_and_friction(entry: &'static MachineEntry) {
    use sim_components::analysis::{BUDGET_TOLERANCE, analyse_cycle};
    let mut model = Model::new(entry, "en");
    assert!(model.breakdown_table().is_none() && model.budget_table().is_none());
    model.command(Command::StartCycle);
    simulate(&mut model, 1.0);
    let lines = model.breakdown_lines();
    assert_eq!(lines.len(), model.session.motors.len());
    for (k, ((title, parts), motor)) in lines.iter().zip(&model.session.motors).enumerate() {
        // N on a linear motor (the linear-motor axis, a track's movers).
        let unit = if model.motor_is_linear(k) { "N" } else { "N m" };
        assert_eq!(title, &format!("{} [{unit}]", model.tr.tr(motor.key)));
        assert_eq!(
            parts.iter().map(|p| p.0.as_str()).collect::<Vec<_>>(),
            ["Torque to inertia", "Torque to gravity", "Torque to friction", "Torque to belt and the rest", "Torque"]
        );
        let torque = &parts[4].1;
        assert!(torque.len() > 500, "{}: {} points", entry.id, torque.len());
        for (j, [time, total]) in torque.iter().enumerate() {
            let sum: f64 = parts[..4].iter().map(|p| p.1[j][1]).sum();
            assert!(
                parts[..4].iter().all(|p| p.1[j][0] == *time) && (sum - total).abs() < 1e-9 * total.abs().max(1.0),
                "{} at {time} s: {sum} against {total}",
                entry.id
            );
        }
        assert_eq!(torque.last().unwrap()[1], latest(&model, &format!("motor.{}.torque", motor.id)));
    }

    // The friction view, from the same newest sample.
    let machine = (entry.build)(&entry.config()).unwrap();
    let views = model.friction_views();
    assert_eq!(views.len(), machine.friction_contacts().len());
    // Every belt machine has guides; the arms of a delta offer their joints (a torque over an angular speed).
    assert!(!views.is_empty() || machine.belt_sections().is_empty());
    for (i, (view, contact)) in views.iter().zip(machine.friction_contacts()).enumerate() {
        let get = |part: &str| latest(&model, &format!("{}.friction_{part}", contact.id));
        let scale = get("load_scale");
        // The machine's own limit where it has one (a joint: its motor's top speed over the gearbox, in rad/s); else a
        // guide on no axis of its own (a delta's carriage) spans the fastest axis's limit.
        let fastest = model.session.axes.iter().map(|a| a.max_vel).fold(0.0, f64::max);
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let motor_speed: Vec<f64> =
            (0..machine.motors().len()).map(|k| sim.control.drive_params_of(k).max_speed).collect();
        let top = machine.friction_speed_limit(i, &motor_speed).unwrap_or_else(|| {
            model.session.axes.iter().find(|a| a.key == contact.owner_key).map_or(fastest, |a| a.max_vel)
        });
        assert_eq!(view.rotary, machine.friction_rotary(i));
        let (unit, total_label) = if view.rotary { ("N m", "Friction torque") } else { ("N", "Friction force") };
        assert_eq!(view.title, model.tr.tr(contact.owner_key));
        let curve = &view.curves[0].1;
        assert!(
            curve.len() == 200
                && curve[0][0] == -top
                && curve[199][0] == top
                && curve
                    .windows(2)
                    .all(|w| w[0][0] < w[1][0] && w[0][0] * w[1][0] > 0.0 || w[0][0] < 0.0 && w[1][0] > 0.0)
        );
        for (k, [v, force]) in curve.iter().enumerate() {
            let parts = machine.friction_curve(i, *v, scale);
            assert!(
                (force - parts.iter().sum::<f64>()).abs() < 1e-12
                    && (0..3).all(|p| view.curves[p + 1].1[k][1] == parts[p]),
                "{} at {v} m/s",
                entry.id
            );
        }
        let split = ["coulomb", "viscous", "stiction"].map(get);
        // The parts add up to the total, where the machine reports one (a guide's; a joint's friction has its parts alone).
        let total = format!("{}.friction", contact.id);
        assert!(
            model.session.signals.iter().all(|s| s.id != total)
                || (split.iter().sum::<f64>() - latest(&model, &total)).abs() < 1e-9
        );
        assert_eq!(view.now, Some([get("speed"), split.iter().sum::<f64>()]));
        assert!(
            shows(&row(&view.table, &format!("Coulomb friction [{unit}]"))[0], split[0])
                && shows(&row(&view.table, &format!("{total_label} [{unit}]"))[0], split.iter().sum()),
            "{:?}",
            view.table
        );
    }

    // Over the analysed cycle.
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let load = analyse_cycle(&mut sim_components::Sim::new(entry, &entry.config()).unwrap()).unwrap();
    let table = model.breakdown_table().unwrap();
    let motor = |k: usize| model.tr.tr(model.session.motors[k].key).to_string();
    assert_eq!(table[0][..3], ["Part".to_string(), format!("{} · peak", motor(0)), format!("{} · RMS", motor(0))]);
    assert_eq!(table.len(), 6);
    for (k, m) in load.motors.iter().enumerate() {
        let parts = m.torque_parts.unwrap();
        for (i, (peak, rms)) in parts.iter().chain([&(m.peak_torque, m.rms_torque)]).enumerate() {
            assert!(
                shows(&table[1 + i][1 + 2 * k], *peak) && shows(&table[1 + i][2 + 2 * k], *rms),
                "{}: {:?} against {peak}, {rms}",
                entry.id,
                table[1 + i]
            );
        }
    }
    let budget = load.budget.unwrap();
    let shown = model.budget_table().unwrap();
    assert_eq!(shown[0], ["Where it went", "Energy [J]", "Share of the supply [%]"]);
    assert!(
        shown[1][0] == "Drawn from the supply" && shows(&shown[1][1], budget.supply) && shown[1][2] == "100.0",
        "{:?}",
        shown[1]
    );
    let rows: Vec<_> = budget.rows.iter().filter(|r| r.energy != 0.0).collect();
    assert_eq!(shown.len(), 3 + rows.len());
    for (cells, r) in shown[2..].iter().zip(rows) {
        assert!(
            cells[0] == format!("{} · {}", model.tr.tr(&r.owner_key), model.tr.tr(&r.quantity_key))
                && shows(&cells[1], r.energy),
            "{cells:?} against {r:?}"
        );
    }
    let last = shown.last().unwrap();
    assert!(
        last[0] == "Not accounted for"
            && shows(&last[1], budget.unaccounted())
            && budget.unaccounted().abs() < BUDGET_TOLERANCE * budget.supply,
        "{last:?}"
    );
    assert!(
        rows_named(&shown, "Copper loss") == model.session.motors.len() && rows_named(&shown, "Friction loss") >= 1,
        "{shown:?}"
    );
    // The flow diagram: the first column (the supply and what stores gave back) adds up to the second, the shaft
    // work in the second's last bar passes on to the third, and the bars of the second and third, less what the
    // first has beyond the supply, are the supply, as the budget's rows and what it leaves unaccounted are. One
    // bar per row that is not zero, and one per side for what that side leaves unaccounted.
    let [first, second, third] = model.budget_flows().unwrap();
    let sum = |bars: &[(String, f64)]| bars.iter().map(|(_, e)| e).sum::<f64>();
    let close = |a: f64, b: f64| (a - b).abs() < 1e-9 * budget.supply;
    assert_eq!(first[0], ("Drawn from the supply".to_string(), budget.supply));
    assert_eq!(second.last().unwrap().0, "Shaft work");
    assert!(
        close(sum(&first), sum(&second)) && close(second.last().unwrap().1, sum(&third)),
        "{}: {first:?} {second:?} {third:?}",
        entry.id
    );
    assert!(
        close(sum(&second[..second.len() - 1]) + sum(&third) - (sum(&first) - budget.supply), budget.supply),
        "{}",
        entry.id
    );
    let electrical_rest = budget.electrical_unaccounted();
    let rests = [electrical_rest, budget.unaccounted() - electrical_rest].iter().filter(|e| **e != 0.0).count();
    let nonzero = budget.rows.iter().filter(|r| r.energy != 0.0).count();
    assert!(
        first.len() + second.len() + third.len() == 2 + nonzero + rests
            && [&first, &second, &third].iter().all(|c| c.iter().all(|(_, e)| *e > 0.0)),
        "{}",
        entry.id
    );

    model.set_language("de");
    assert_eq!(model.breakdown_table().unwrap()[0][0], "Anteil");
    assert_eq!(model.budget_table().unwrap()[1][0], "Aus der Einspeisung bezogen");
    assert_eq!(model.budget_flows().unwrap()[1].last().unwrap().0, "Wellenarbeit");
    assert_eq!(model.breakdown_lines()[0].1[0].0, "Moment für die Trägheit");
    if !views.is_empty() {
        assert_eq!(model.friction_views()[0].curves[0].0, "Reibkraft");
    }
    model.clear_analysis();
    assert!(model.breakdown_table().is_none() && model.budget_table().is_none());
}
per_machine!(the_effect_views_show_torque_parts_energy_budget_and_friction);

/// The workspace map of the delta, a slice at z = -1.0 m, ends where the hand-calculated reach ends. Along the row
/// through the middle (y = 0), away from arm 1 (towards -x), the reach ends where arm 1's forearm stands in line with
/// its upper arm: the platform's centre la + lb = 0.4 + 0.95 = 1.35 m from the arm's shoulder, which in the legs'
/// frame (the platform's radius taken off the base's) is at x = e = 0.2 - 0.05 = 0.15 m, so x = 0.15 - sqrt(1.35^2 -
/// 1.0^2) = 0.15 - 0.9069 = -0.7569 m. The other two arms reach there: in arm 2's frame that point is at x' = 0.378,
/// y' = 0.656, whose distance to its elbow circle (radius 0.4 about x' = 0.15) is at most 0.906 m, within its
/// forearm's 0.95 m. The grid spans the travel range of +-0.6 m and half its width beyond each end, +-1.2 m, in steps
/// of 2.4 / 240 = 0.01 m: the first node reached is x = -0.75 m, the 45th. The working envelope's bottom sphere (radius
/// (0.6^2 + 0.186^2) / (2 * 0.186) = 1.0607 m about z = -0.675 - 0.386 + 1.0607 = -0.0003 m) is 0.3545 m wide at
/// z = -1.0: the machine goes to x = 0.3 m but not to x = 0.5 m, which its arms reach (at 7.3 and 66.4 degrees). The
/// delta picker is the first machine registered with a map; machines that move their tool as their axes have none.
#[test]
fn the_workspace_map_ends_at_the_hand_calculated_reach_of_the_delta() {
    assert!(MACHINES.iter().any(|e| Model::new(e, "en").workspace_slice(5).is_none()));
    let entry = MACHINES.iter().copied().find(|e| Model::new(e, "en").workspace_slice(5).is_some()).unwrap();
    let mut model = Model::new(entry, "en");
    // The middle of the z range by default: -0.675 - 0.386 / 2.
    assert!((model.workspace_slice(5).unwrap().z + 0.868).abs() < 1e-12);
    model.inputs.workspace_z = Some(-1.0);
    let slice = model.workspace_slice(241).unwrap();
    assert_eq!((slice.x, slice.y, slice.z, slice.limit), ((-1.2, 1.2), (-1.2, 1.2), -1.0, 5.0));
    assert!((slice.heights.0 + 1.061).abs() < 1e-12 && slice.heights.1 == -0.675, "{:?}", slice.heights);
    let middle = &slice.nodes[120 * 241..121 * 241];
    let first = middle.iter().position(|(condition, _)| condition.is_finite()).unwrap();
    let reach = 0.15 - (1.35f64.powi(2) - 1.0).sqrt();
    let x = |i: usize| -1.2 + 0.01 * i as f64;
    assert!(first == 45 && x(first) >= reach && x(first - 1) < reach, "{first}");
    // Beyond arm 1's stop at 95 degrees there (124.7), so reached but not gone to.
    assert!(!middle[first].1);
    // The centre: gone to, the condition the signal kinematics.condition has there.
    let machine = (entry.build)(&entry.config()).unwrap();
    assert!(
        middle[120].1
            && middle[120].0 == machine.condition(&[0.0, 0.0, -1.0]).unwrap()
            && middle[120].0 >= 1.0
            && middle[120].0 < 3.6,
        "{:?}",
        middle[120]
    );
    assert!(middle[150].1 && middle[170].0.is_finite() && !middle[170].1, "{:?} {:?}", middle[150], middle[170]);
    // A height beyond the z range is taken at its end.
    model.inputs.workspace_z = Some(0.0);
    assert_eq!(model.workspace_slice(5).unwrap().z, -0.675);
}

/// A machine with more than three axes has its map too: the app probed it with a pose of three and panicked.
#[test]
fn the_workspace_map_of_a_machine_with_four_axes_or_more_is_drawn() {
    // The probe was a pose of three values, which a machine of four axes or more read past (a panic); ten machines draw
    // a map, five of them with four axes or more.
    let drawn = MACHINES.iter().filter(|e| Model::new(e, "en").workspace_slice(3).is_some()).count();
    assert!(drawn >= 10, "{drawn} maps");
}

/// How many rows of a table have a label that ends with `quantity`.
fn rows_named(table: &[Vec<String>], quantity: &str) -> usize {
    table.iter().filter(|row| row[0].ends_with(quantity)).count()
}

/// The thermal, belt and comparison views show what the simulation has, in its own numbers; the 3D view's colours
/// follow the heat and tension scales the views draw as their legends.
fn the_thermal_belt_and_comparison_views_show_the_simulation(entry: &'static MachineEntry) {
    use sim_app::model::{heat_color, part_color};
    use toml::Value;
    // Belt: its own colour at pretension, red at twice it, blue at none. Heat: blue cold, yellow at half the rated
    // rise, red at it, magenta beyond; it takes the place of the part's own colour.
    let close = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6);
    let own = [0.1, 0.2, 0.3];
    assert!(
        close(part_color(own, 0.0, None), own)
            && close(part_color(own, 1.0, None), [1.0, 0.1, 0.1])
            && close(part_color(own, -1.0, None), [0.1, 0.3, 1.0])
    );
    for (heat, color) in
        [(0.0, [0.15, 0.3, 0.75]), (0.5, [0.95, 0.8, 0.1]), (1.0, [0.95, 0.1, 0.05]), (1.5, [0.9, 0.2, 0.9])]
    {
        assert!(close(heat_color(heat), color), "{heat}: {:?}", heat_color(heat));
    }
    assert_eq!(part_color(own, 0.7, Some(0.5)), heat_color(0.5));
    let mut model = Model::new(entry, "en");
    // Without heating the view says that nothing warms.
    model.set_param("effects.winding_heating", Value::Boolean(false));
    assert!(model.thermal_view().off);
    // The temperature feedback warms the parts too, so they are shown with it alone.
    model.set_param("effects.thermal_feedback", Value::Boolean(true));
    let view = model.thermal_view();
    let parts = (entry.build)(&model.config).unwrap().thermal_parts().len();
    assert!(
        !view.off && view.lines.len() == model.session.motors.len() + parts,
        "{}: {} lines",
        entry.id,
        view.lines.len()
    );
    model.set_param("effects.thermal_feedback", Value::Boolean(false));
    model.set_param("effects.winding_heating", Value::Boolean(true));
    model.set_param("effects.part_heating", Value::Boolean(true));
    if model.config.get("thermal.guide_time_constant_s").is_ok() {
        model.set_param("thermal.guide_time_constant_s", Value::Float(0.5));
    }
    model.command(Command::StartCycle);
    simulate(&mut model, 1.5);
    let machine = (entry.build)(&model.config).unwrap();
    let parts = machine.thermal_parts();
    let view = model.thermal_view();
    assert!(
        !view.off
            && view.lines.len() == model.session.motors.len() + parts.len()
            && view.table.len() == 1 + view.lines.len(),
        "{}: {:?}",
        entry.id,
        view.table
    );
    assert_eq!(
        view.table[0],
        ["Part", "Now [K]", "Settles at on the cycle [K]", "Rated rise [K]", "Settled, of the rating [%]"]
    );
    for (k, motor) in model.session.motors.iter().enumerate() {
        let id = format!("motor.{}.winding_temperature", motor.id);
        let cells = row(&view.table, &format!("{} · Winding temperature rise", model.tr.tr(motor.key)));
        assert!(
            shows(&cells[0], latest(&model, &id))
                // The config's rating: 100 K on the catalogue motors, 60 K on a track's coils.
                && shows(&cells[2], model.config.f64("motor.rated_temperature_rise_k").unwrap())
                && view.lines[k].1.last().unwrap()[1] == latest(&model, &id),
            "{cells:?}"
        );
    }
    for part in &parts {
        let id = format!("temperature.{}", part.id);
        let rise = latest(&model, &id);
        let cells = row(
            &view.table,
            &format!(
                "{} · {}",
                model.tr.tr(part.owner_key),
                model.tr.tr(&format!("quantity-{}-temperature", part.kind))
            ),
        );
        assert!(
            shows(&cells[0], rise)
                && shows(&cells[2], model.config.f64(&format!("thermal.{}_max_rise_k", part.kind)).unwrap()),
            "{cells:?}"
        );
        if part.kind == "guide" {
            assert!(rise > 0.0, "{}: the guide {} has not warmed", entry.id, part.id);
        }
    }

    // The belt sections: tension and stretch now, against pretension and rating (where there is a belt).
    let sections = machine.belt_sections();
    let belted = !sections.is_empty();
    if belted {
        let belt = model.belt_view().unwrap();
        // The config's own pretension and rating: the belt machines differ in the rating (1500 N, 1000 N).
        let (pretension, rating) =
            (model.config.f64("belt.pretension_n").unwrap(), model.config.f64("ratings.belt_max_tension_n").unwrap());
        assert!(
            belt.tension.len() == sections.len()
                && belt.stretch.len() == sections.len()
                && belt.pretension == pretension
                && belt.rating == Some(rating),
            "{}",
            entry.id
        );
        assert_eq!(
            (belt.titles.clone(), belt.scale.clone()),
            (
                ["Tension [N]".to_string(), "Stretch [mm]".into()],
                ["slack 0 N".to_string(), format!("twice the pretension {:.0} N", 2.0 * pretension)]
            )
        );
        assert_eq!(
            belt.table[0],
            ["Section", "Tension [N]", "Pretension [N]", "Allowed [N]", "Of the rating [%]", "Stretch [mm]"]
        );
        for (i, section) in sections.iter().enumerate() {
            let (tension, stretch) = (
                latest(&model, &format!("{}.tension", section.id)),
                latest(&model, &format!("{}.stretch", section.id)),
            );
            let cells = row(&belt.table, model.tr.tr(section.owner_key));
            assert!(
                shows(&cells[0], tension)
                    && shows(&cells[1], pretension)
                    && shows(&cells[3], 100.0 * tension / rating)
                    && shows(&cells[4], stretch * 1e3),
                "{cells:?}"
            );
            assert!(
                belt.tension[i].1.last().unwrap()[1] == tension
                    && belt.stretch[i].1.last().unwrap()[1] == stretch * 1e3
            );
        }
    }
    // The friction the machine has: of its guides, of its arms' joints, of the winches of a platform in cables (since 13
    // November 2026), or of the dancer a web runs over.
    let effect = ["guide_friction", "joint_friction", "winch_friction", "dancer_friction"]
        .into_iter()
        .find(|e| model.config.get(&format!("effects.{e}")).is_ok())
        .unwrap();

    // Over the analysed cycle: where windings and parts settle.
    model.run_analysis(Analysis::Cycle);
    model.inputs.compare_effect = effect.into();
    model.run_analysis(Analysis::Compare);
    wait_for_analysis(&mut model);
    let view = model.thermal_view();
    let (load, ..) = model.cycle_report.as_ref().unwrap();
    for (k, motor) in model.session.motors.iter().enumerate() {
        assert!(shows(
            &row(&view.table, &format!("{} · Winding temperature rise", model.tr.tr(motor.key)))[1],
            load.motors[k].winding_rise
        ));
    }
    let budget = load.budget.as_ref().unwrap();
    for part in &parts {
        let lost = budget.rows.iter().find(|r| r.id == format!("power.{}", part.id)).unwrap().energy / load.duration;
        let resistance = (entry.build)(&model.config)
            .unwrap()
            .thermal_values(part.id)
            .map_or_else(|| model.config.f64(&format!("thermal.{}_resistance_k_w", part.kind)).unwrap(), |own| own.0);
        let settles = lost * resistance;
        let cells = row(
            &view.table,
            &format!(
                "{} · {}",
                model.tr.tr(part.owner_key),
                model.tr.tr(&format!("quantity-{}-temperature", part.kind))
            ),
        );
        assert!(shows(&cells[1], settles), "{}: {cells:?} against {settles} K", entry.id);
    }

    // The comparison: one line per motor for the torque, on and off, and the difference of each.
    // N on a linear motor (the linear-motor axis, a track's movers); a machine with both kinds has a view of each (the
    // planar motor's three forces and three torques).
    let motors = model.session.motors.len();
    let machine = (entry.build)(&model.config).unwrap();
    let contacts = machine.friction_contacts().len();
    let mut shown = 0;
    for (linear, torque_unit) in [(true, "N"), (false, "N m")] {
        let of_unit: Vec<usize> = (0..motors).filter(|&k| model.motor_is_linear(k) == linear).collect();
        if of_unit.is_empty() {
            continue;
        }
        model.inputs.compare_unit = torque_unit.into();
        let compare = model.compare_view().unwrap();
        let label = model.tr.tr(&format!("effect-{effect}")).to_string();
        let (compared, found) = model.comparison.as_ref().unwrap();
        assert!(
            compared == effect
                && compare.effect == label
                && (compared != "guide_friction" || label == "Guide friction")
                && compare.title == format!("Torque [{torque_unit}]"),
            "{} {}",
            compare.effect,
            compare.title
        );
        assert_eq!(compare.lines.len(), of_unit.len());
        assert_eq!(
            compare.table[0],
            [
                "Signal".to_string(),
                format!("Peak of on − off [{torque_unit}]"),
                format!("RMS of on − off [{torque_unit}]")
            ]
        );
        for ((name, on, off), k) in compare.lines.iter().zip(of_unit) {
            let motor = &model.session.motors[k];
            let i = found.signals.iter().position(|s| s.id == format!("motor.{}.torque", motor.id)).unwrap();
            let (peak, rms) = found.difference(i);
            let cells = row(&compare.table, name);
            // A joint without friction (a mover's lift and its turns, in the air) has nothing to compare.
            let floats = contacts == motors && machine.friction_curve(k, 1.0, 1.0) == [0.0; 3];
            assert!(
                shows(&cells[0], peak) && shows(&cells[1], rms) && (peak > 0.0 && on != off || floats),
                "{}: {name} {cells:?}",
                entry.id
            );
            shown += 1;
        }
    }
    assert_eq!(shown, motors);
    model.set_language("de");
    assert_eq!(model.thermal_view().table[0][0], "Bauteil");
    if belted {
        assert_eq!(model.belt_view().unwrap().table[0][0], "Abschnitt");
        assert_eq!(model.compare_view().unwrap().effect, "Führungsreibung");
    }
    model.clear(Analysis::Compare);
    assert!(model.compare_view().is_none());
}
per_machine!(the_thermal_belt_and_comparison_views_show_the_simulation);

/// The thermal table's share of the rating is that of the rise where a part settles on the analysed cycle, not of
/// the rise now (minutes into a climb of many minutes it is a few percent), and it is marked above 100 %; the checks
/// table judges the same settled rise. A guide of 20 K/W settles far above its rating.
#[test]
fn the_thermal_share_is_that_of_the_settled_rise_and_marked_above_the_rating() {
    use toml::Value;
    for entry in MACHINES.iter().copied() {
        // A machine with a guide that warms (the delta's arms have none).
        if !(entry.build)(&entry.config()).unwrap().thermal_parts().iter().any(|part| part.id == "guide_x") {
            continue;
        }
        let mut model = Model::new(entry, "en");
        model.set_param("effects.part_heating", Value::Boolean(true));
        model.set_param("thermal.guide_resistance_k_w", Value::Float(20.0));
        model.command(Command::StartCycle);
        simulate(&mut model, 0.5);
        model.run_analysis(Analysis::Cycle);
        wait_for_analysis(&mut model);
        let view = model.thermal_view();
        let (load, ..) = model.cycle_report.as_ref().unwrap();
        let rated = model.config.f64("thermal.guide_max_rise_k").unwrap();
        let (_, settles) = load.part_rises.iter().find(|(part, _)| part.id == "guide_x").unwrap();
        let owner = (entry.build)(&model.config)
            .unwrap()
            .thermal_parts()
            .into_iter()
            .find(|part| part.id == "guide_x")
            .unwrap()
            .owner_key;
        let cells = row(&view.table, &format!("{} · Guide temperature rise", model.tr.tr(owner)));
        let share = 100.0 * settles / rated;
        assert!(share > 100.0 && number(&cells[0]) < 0.1 * settles, "{}: {cells:?}", entry.id);
        assert!(
            shows(&cells[1], *settles)
                && cells[3] == format!("{} (above the rating)", cells[3].split(' ').next().unwrap())
                && shows(cells[3].split(' ').next().unwrap(), share),
            "{}: {cells:?} against {share} %",
            entry.id
        );
        // The checks table: the hottest guide where it settles, against its rated rise.
        let checks = &model.cycle_tables()[2];
        let check = row(checks, "Guide temperature rise, settled [K]");
        let hottest =
            load.part_rises.iter().filter(|(part, _)| part.kind == "guide").map(|(_, rise)| *rise).fold(0.0, f64::max);
        assert!(shows(&check[1], hottest) && shows(&check[2], rated) && check[3] == "FAIL", "{}: {check:?}", entry.id);
    }
}

/// A drive, a belt and an axis typed by name give the config of `--drive`, `--belt` and `--axis` on the command line;
/// and the search over every catalogue axis in the app is `search_axes`, its button naming the axis and the drive the
/// motor ran with as well.
#[test]
fn drives_belts_and_axes_are_named_in_the_app_and_searched_over() {
    use sim_components::catalog::{resolve, search_axes};
    // The machine with a Z stroke, which the X/Z gantries of the catalogue fit.
    let entry = MACHINES.iter().copied().find(|e| e.config().get("geometry.stroke_z_m").is_ok()).unwrap();
    let mut typed = Model::new(entry, "en");
    typed.inputs.parts = parts_of(&["", "400v", "", "6SL3120-1TE15-0AD0", "MTD5-25", "EXCT-30"]);
    typed.apply_parts();
    assert!(typed.messages.iter().all(|m| m.0.starts_with("limit-")), "{:?}", typed.messages);
    let mut cli = entry.config();
    for (key, name) in [("drive", "6SL3120-1TE15-0AD0"), ("belt", "MTD5-25"), ("axis", "EXCT-30")] {
        cli.set_text(&format!("parts.{key} = {name:?}")).unwrap();
    }
    let resolved = resolve(entry, &typed.config).unwrap();
    assert!(resolved == resolve(entry, &cli).unwrap());
    // The belt named after the axis is the one in the config: MTD5 at 25 mm, 1805 N.
    assert_eq!(
        (resolved.f64("ratings.belt_max_tension_n").unwrap(), resolved.f64("ratings.drive_max_current_a").unwrap()),
        (1805.0, 15.0)
    );

    let mut model = Model::new(entry, "en");
    (model.inputs.series, model.inputs.axes) = ("1FK2205-4AF".into(), true);
    model.run_analysis(Analysis::Search);
    wait_for_analysis(&mut model);
    let found = search_axes(entry, &entry.config(), "400v", &|article| article == "1FK2205-4AF", None);
    let table = model.search_table().unwrap();
    assert!(found.len() >= 4 && table.len() == 1 + found.len(), "{table:?}");
    for (row, c) in table[1..].iter().zip(&found) {
        assert_eq!((row[0].as_str(), row[2].as_str()), (c.article, c.axis.as_str()));
        // An axis ruled out has no motor, no masses and its reason in words.
        assert!(!c.article.is_empty() || (row[3].is_empty() && row[6].contains(' ')), "{row:?}");
    }
    let row = found.iter().position(|c| !c.article.is_empty()).unwrap();
    model.use_candidate(row);
    let part = |key: &str| model.config.get(&format!("parts.{key}")).unwrap().as_str().unwrap().to_string();
    assert_eq!(
        (part("motor"), part("axis"), part("drive")),
        (found[row].article.to_string(), found[row].axis.clone(), found[row].drive.to_string())
    );
}

/// A config file of another machine than the one shown switches to that machine (the screenshot hook's SIM_APP_CONFIG
/// could not open a config of any machine but the first, and SIM_APP_MACHINE now names one); a file no machine takes is
/// answered with the first machine's reason, and the model stays as it was.
#[test]
fn a_config_of_another_machine_opens_that_machine() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    for other in MACHINES.iter().copied().skip(1) {
        let text = other.default_config;
        if sim_components::load_config(MACHINES[0], text).is_ok() {
            continue;
        }
        let path = dir.join(format!("other-machine-{}.toml", other.id));
        std::fs::write(&path, text).unwrap();
        let mut model = Model::new(MACHINES[0], "en");
        model.open_config(path.to_str().unwrap());
        assert_eq!(model.entry.id, other.id, "{}", other.id);
        assert_eq!(model.inputs.config_file, path.to_str().unwrap());
        let bad = dir.join("no-machine.toml");
        std::fs::write(&bad, format!("{text}\n[nonsense]\nkey = 1.0\n")).unwrap();
        let mut model = Model::new(MACHINES[0], "en");
        model.open_config(bad.to_str().unwrap());
        assert_eq!(model.entry.id, MACHINES[0].id);
    }
}

/// A machine file (docs/machine-files.md) opened like a config brings its machine: the H-bot runs in the app, Save
/// writes back over its file, and a broken one is reported with its line while the machine shown stays.
#[test]
fn a_machine_file_opens_with_its_machine() {
    let shipped = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/h-bot.toml");
    let file = temp_file(MACHINES[0], "machine-file.toml");
    std::fs::copy(shipped, &file).unwrap();
    let mut model = Model::new(MACHINES[0], "en");
    model.open_config(&file);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-machine-file-opened"), "{:?}", model.messages);
    assert_eq!((model.entry.id, model.inputs.config_file.as_str()), ("h-bot", file.as_str()));
    wait_for_data(&mut model);
    model.save_config(&file);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-saved"), "{:?}", model.messages);

    let original = std::fs::read_to_string(shipped).unwrap();
    std::fs::write(&file, original.replacen("friction = \"friction_z\"", "fricton = \"friction_z\"", 1)).unwrap();
    let mut model = Model::new(MACHINES[1], "de");
    model.open_config(&file);
    let line = original.lines().position(|l| l == "friction = \"friction_z\"").unwrap() + 1;
    let (key, detail) = model.messages.last().cloned().unwrap();
    assert_eq!((key, model.entry.id), ("error-config-unknown", MACHINES[1].id));
    assert!(detail.ends_with(&format!(":{line}: machine.guide[guide_y].fricton")), "{detail}");
}

/// Save does not write a config that is no copy of a machine file over one: the file stays as it was, with a message
/// in both languages. The machine file that was opened is still written back (the test above).
#[test]
fn saving_over_a_machine_file_is_refused() {
    let shipped = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/h-bot.toml");
    let file = temp_file(MACHINES[0], "machine-file-target.toml");
    std::fs::copy(shipped, &file).unwrap();
    let before = std::fs::read(&file).unwrap();
    let mut model = Model::new(MACHINES[0], "en");
    model.save_config(&file);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-machine-file"), "{:?}", model.messages);
    assert_eq!(std::fs::read(&file).unwrap(), before, "the machine file was overwritten");
    for lang in LANGUAGES {
        model.set_language(lang);
        assert!(model.tr.has("ui-config-machine-file"));
    }
    // A JSON machine file, which a TOML parse does not see as one, is not written over either.
    let json = temp_file(MACHINES[0], "machine-file-target.json");
    let text = "{\"format_version\": 1, \"machine\": {\"version\": 1}}";
    std::fs::write(&json, text).unwrap();
    model.save_config(&json);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-machine-file"), "{:?}", model.messages);
    assert_eq!(std::fs::read_to_string(&json).unwrap(), text);
}

/// A machine file opened and changed where its text cannot keep the change in place (an array: the config is written
/// plainly) is saved with its `[machine]` table, opens again as the same machine, and saves once more.
#[test]
fn a_machine_file_written_plainly_keeps_its_machine() {
    let shipped = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/h-bot.toml");
    let file = temp_file(MACHINES[0], "machine-file-plain.toml");
    std::fs::copy(shipped, &file).unwrap();
    let mut model = Model::new(MACHINES[0], "en");
    model.open_config(&file);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-machine-file-opened"), "{:?}", model.messages);
    model.config.set_text("start.pose = [0.12, 0.3]").unwrap();
    model.save_config(&file);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-saved"), "{:?}", model.messages);
    let saved = std::fs::read_to_string(&file).unwrap();
    assert!(!saved.contains("# "), "written plainly, without the file's comments");
    let machine = |text: &str| Config::parse(text).unwrap().get("machine").unwrap().clone();
    assert_eq!(machine(&saved), machine(&std::fs::read_to_string(shipped).unwrap()));
    let mut again = Model::new(MACHINES[1], "en");
    again.open_config(&file);
    assert_eq!(again.messages.last().map(|m| m.0), Some("ui-machine-file-opened"), "{:?}", again.messages);
    assert_eq!(again.config.f64s("start.pose").unwrap(), vec![0.12, 0.3]);
    model.save_config(&file);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-saved"), "{:?}", model.messages);
}

/// A vendor-style trace (semicolons, decimal commas, encoder counts, 1/min) through a mapping file in
/// "Replay and fit": the same replay as the simulator's own columns, and a table of what the trace says by
/// itself per motor, the values `Identified` gives on the imported trace.
#[test]
fn a_vendor_trace_through_a_mapping_is_replayed_and_identified_per_motor() {
    // The machine with one motor, by the registry.
    let entry = MACHINES.iter().copied().find(|m| (m.build)(&m.config()).unwrap().motors().len() == 1).unwrap();
    let mut cfg = entry.config();
    cfg.set_text("effects.payload = false").unwrap();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let mut recorded = sim_components::trace::Trace::default();
    for _ in 0..=(3.0 / sim.dt).round() as u64 {
        recorded.record(&sim);
        sim.step();
    }
    let counts = 1048576.0;
    let comma = |v: f64| format!("{v}").replace('.', ",");
    let mut text = String::from(
        "time [ms];position setpoint [inc];position actual [inc];speed actual [1/min];torque actual [Nm]\n",
    );
    let m = &recorded.motors[0];
    for (row, t) in recorded.time.iter().enumerate() {
        let cells = [
            t * 1e3,
            (m.setpoint[row] / std::f64::consts::TAU * counts).round(),
            (m.angle[row] / std::f64::consts::TAU * counts).round(),
            m.speed[row] * 60.0 / std::f64::consts::TAU,
            m.torque[row],
        ];
        text += &(cells.map(comma).join(";") + "\n");
    }
    let (file, map) = (temp_file(entry, "vendor-trace.csv"), temp_file(entry, "vendor-map.toml"));
    std::fs::write(&file, &text).unwrap();
    let mapping = format!(
        "format = \"csv\"\ntime = \"time\"\n[[motor]]\nsetpoint = {{ signal = \"position setpoint\", per_rev = {counts} }}\nangle = {{ signal = \"position actual\", per_rev = {counts} }}\nspeed = \"speed actual\"\ntorque = \"torque actual\"\n"
    );
    std::fs::write(&map, &mapping).unwrap();

    let mut model = Model::new(entry, "de");
    model.set_param("effects.payload", toml::Value::Boolean(false));
    model.inputs.trace_file = file;
    model.inputs.trace_map = map;
    model.run_analysis(Analysis::Trace);
    wait_for_analysis(&mut model);
    let tables = model.trace_tables();
    assert_eq!(tables.len(), 3, "{:?}", model.messages);
    let imported =
        sim_components::import::import(&text, &sim_components::import::Mapping::parse(&mapping).unwrap()).unwrap();
    let expected = sim_components::motor_fit::Identified::of(&imported.trace.time, &imported.trace.motors[0], None);
    let inertia = expected.estimates()[0].1;
    let identified = &tables[2];
    assert_eq!(identified[0][2], "Wert");
    let row = identified.iter().find(|r| r[1] == model.tr.tr("identify-inertia_kg_m2")).expect("an inertia row");
    assert_eq!(
        (row[2].as_str(), row[3].as_str()),
        (sim_app::model::short(inertia.value).as_str(), sim_app::model::short(inertia.error).as_str())
    );
    // Values and qualities, all labelled.
    assert_eq!(identified.len() - 1, expected.estimates().len() + expected.qualities().len());
    assert!(identified[1..].iter().all(|r| !r[1].starts_with("identify-")), "{identified:?}");
}

/// The sizing report is written in the background, as PDF or HTML by the file's name, with an edited value marked as
/// set for this run, and says so when done.
#[test]
fn the_sizing_report_is_written_from_the_config_as_edited() {
    let mut model = Model::new(MACHINES[0], "en");
    model.set_param("mass.payload_kg", toml::Value::Float(2.5));
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    for name in ["app-report.html", "app-report.pdf"] {
        let path = dir.join(name);
        let _ = std::fs::remove_file(&path);
        model.export_report(path.to_str().unwrap());
        assert!(model.report_running());
        let start = Instant::now();
        while model.report_running() && start.elapsed() < PATIENCE {
            model.poll();
            std::thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(model.messages.last().map(|m| m.0), Some("ui-report-written"), "{:?}", model.messages.last());
        let bytes = std::fs::read(&path).unwrap();
        if name.ends_with(".pdf") {
            assert!(bytes.starts_with(b"%PDF"));
        } else {
            let html = String::from_utf8(bytes).unwrap();
            assert!(
                html.contains("<td>mass.payload_kg</td><td>2.5</td><td>set for this run</td>"),
                "the edit is marked"
            );
        }
    }
}

/// The belt axis that can stand upright, found by its key `geometry.incline_deg` (no test outside a machine's crate names
/// the machine).
fn inclinable_axis() -> &'static MachineEntry {
    MACHINES.iter().copied().find(|e| e.config().get("geometry.incline_deg").is_ok()).unwrap()
}

/// `sim-app --set` at start (`Model::set_at_start`): the inclinable belt axis stood upright, its frictions, gearbox losses
/// and ripple off, holds its moved masses with the motor torque m g r / i, r = 25 teeth * 5 mm / 2 pi = 19.8944 mm. 5 kg
/// more payload set at start needs 5 kg * 9.80665 m/s^2 * 0.0198944 m / 5 = 0.195097 N m more. The value is in the config, and a key the config does not
/// have stops the start with the CLI's refusal, with nothing applied.
#[test]
fn values_set_at_start_change_the_config_and_the_run() {
    let entry = inclinable_axis();
    let upright = [
        "geometry.incline_deg = 90.0",
        "effects.guide_friction = false",
        "effects.load_dependent_friction = false",
        "effects.motor_friction = false",
        "effects.motor_stiction = false",
        "effects.gearbox_efficiency = false",
        "effects.gearbox_drag = false",
        "effects.torque_ripple = false",
        "effects.tooth_meshing = false",
    ];
    let holding = |payload: f64| {
        let mut model = Model::new(entry, "en");
        let mut sets: Vec<String> = upright.map(String::from).to_vec();
        sets.push(format!("mass.payload_kg = {payload:?}"));
        model.set_at_start(&sets).unwrap();
        assert_eq!(model.config.f64("mass.payload_kg").unwrap(), payload);
        wait_for_data(&mut model);
        simulate(&mut model, 0.3);
        latest(&model, "motor.m.torque")
    };
    // (4 kg carriage + 2 kg payload) * 9.80665 * 0.0198944 / 5 = 0.234117 N m; a little ringing is left at 0.3 s.
    let (light, heavy) = (holding(2.0), holding(7.0));
    assert!((light - 0.234117).abs() < 1e-3, "{light} N m for 2 kg");
    assert!((heavy - light - 0.195097).abs() < 2e-3, "{} N m more for 5 kg", heavy - light);
    let mut model = Model::new(entry, "en");
    assert_eq!(
        model.set_at_start(&["mass.payload_kg = 3.0".into(), "mass.nope_kg = 1.0".into()]),
        Err(("error-config-unknown", "mass.nope_kg".to_string()))
    );
    assert_eq!(model.config.f64("mass.payload_kg").unwrap(), 2.0);
    assert_eq!(
        model.set_at_start(&["mass.payload_kg = true".into()]),
        Err(("error-config-type", "mass.payload_kg".to_string()))
    );
}

/// The parameter panel's "key = value" field (`Model::set_value`) applies any key the config has and refuses as
/// `sim-cli --set` does: an unknown key, a value of another type and text that is no assignment with the messages of
/// the config's errors, in English and German; a value the simulation refuses (a negative mass) comes back and is
/// rolled back like any edit.
#[test]
fn the_panel_field_sets_any_key_and_refuses_as_the_command_line_does() {
    let mut model = Model::new(inclinable_axis(), "en");
    wait_for_data(&mut model);
    let answered = |model: &mut Model, done: &dyn Fn(&Model) -> bool| {
        let start = Instant::now();
        while !done(model) {
            assert!(start.elapsed() < PATIENCE, "no answer: {:?}", model.messages);
            model.poll();
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    model.set_value("geometry.span_min_m = 0.2");
    assert_eq!(model.config.f64("geometry.span_min_m").unwrap(), 0.2);
    model.set_value("mass.nope_kg = 1.0");
    let shown = |model: &Model| {
        let (key, detail) = model.messages.last().unwrap();
        model.tr.tr_arg(key, detail).to_string()
    };
    assert_eq!(model.messages.last().unwrap(), &("error-config-unknown", "mass.nope_kg".to_string()));
    assert_eq!(shown(&model), "Configuration has a value this machine does not know: mass.nope_kg");
    model.set_value("mass.payload_kg = \"heavy\"");
    assert_eq!(model.messages.last().unwrap(), &("error-config-type", "mass.payload_kg".to_string()));
    model.set_value("mass.payload_kg");
    assert_eq!(model.messages.last().unwrap().0, "error-config-parse");
    model.set_language("de");
    model.set_value("mass.nope_kg = 1.0");
    assert!(
        shown(&model).ends_with(": mass.nope_kg")
            && shown(&model) != "Configuration has a value this machine does not know: mass.nope_kg"
    );
    model.set_value("mass.carriage_kg = -1.0");
    answered(&mut model, &|model| model.config.f64("mass.carriage_kg").unwrap() == 4.0);
    assert_eq!(model.messages.last().unwrap().0, "error-config-invalid", "{:?}", model.messages);
}

/// The app plans a path from where its machine's setpoint stands: the planned path's first pose is the live
/// setpoint within 1 um (1 urad on an arm's joints), on every machine. The planning model's tool is put one rest sag
/// below it (0.26 mm on the planar delta) so that its setpoint lands there.
fn a_planned_path_starts_at_the_live_setpoint(entry: &'static MachineEntry) {
    let mut model = Model::new(entry, "en");
    wait_for_data(&mut model);
    simulate(&mut model, 0.2);
    let axes = model.session.axes.clone();
    // The lines of `a_path_is_planned_run_and_analysed_in_the_app`, inside every machine's workspace.
    let point = |share: f64| -> String {
        axes.iter().map(|a| format!("{:?}", a.min + share * (a.max - a.min))).collect::<Vec<_>>().join(",")
    };
    let file = temp_file(entry, "from-setpoint.csv");
    std::fs::write(&file, format!("line,{}\nline,{}\n", point(0.5), point(0.75))).unwrap();
    let live: Vec<f64> = axes.iter().map(|a| latest(&model, &format!("axis.{}.position_setpoint", a.id))).collect();
    model.inputs.path_file = file;
    model.run_analysis(Analysis::Path);
    wait_for_analysis(&mut model);
    let first = &model.path_run.as_ref().unwrap().points[0].1;
    let off = first.iter().zip(&live).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!(off < 1e-6, "{}: the plan starts {off} off the live setpoint {live:?}: {first:?}", entry.id);
}
per_machine!(a_planned_path_starts_at_the_live_setpoint);

/// A torque peak one sample wide in a minute of samples, drawn with at most some six thousand points a line: a stride
/// of 60000 / 3000 = 20 samples stepped over sample 31234 (31234 = 20 · 1561 + 14), so the peak was not drawn. Each
/// stretch of 20 keeps its lowest and highest sample, and the stretch 1561 (samples 31220 to 31239) has the peak. The
/// report draws its plots with the same thinning (400 stretches of 150 samples).
#[test]
fn a_peak_one_sample_wide_survives_the_thinning_of_a_plotted_line() {
    let value = |i: usize| if i == 31234 { 5.0 } else { (i as f64 * 1e-3).sin() * 1e-3 };
    let line = sim_app::runs::plot_line(60_000, |i| [i as f64 * 1e-3, value(i)]);
    assert!(line.len() <= 6000, "{} points", line.len());
    assert!(line.contains(&[31.234, 5.0]), "the peak is gone");
    assert!(line.windows(2).all(|w| w[0][0] < w[1][0]), "the points are out of time order");
    let strided: Vec<f64> = (0..60_000).step_by(20).map(value).collect();
    assert!(strided.iter().all(|v| *v < 1.0), "the stride hit the peak: the test shows nothing");
    // The report's plots.
    let report = sim_components::report::peak_keeping(60_000, |i| [i as f64 * 1e-3, -value(i)], 400);
    assert!(report.len() <= 800 && report.contains(&[31.234, -5.0]));
    // Few points are drawn as they are.
    assert_eq!(sim_app::runs::plot_line(3, |i| [i as f64, 1.0]), [[0.0, 1.0], [1.0, 1.0], [2.0, 1.0]]);
}

/// Two runs of two machines, compared on the quantity both have: motor 0's torque. Run A (machine "a", motors a and b)
/// starts at 10 s with a sample per ms, its torque 1 + 100 t'; run B (machine "b", motors x, y and z) starts at 3 s with
/// a sample per 2 ms, its torque 1 + 50 t' (t' from each run's start). On A's time, B between its samples: at t' =
/// 1 ms 1.05 (halfway between 1.0 and 1.1), so A - B = 0.05; in general 50 t', over t' = 0 .. 8 ms where B ends (nine
/// samples). Peak 50 · 0.008 = 0.4; RMS 50 · 0.001 · sqrt((0 + 1 + 4 + ... + 64) / 9) = 0.05 · sqrt(204 / 9) = 0.23805.
#[test]
fn two_runs_overlay_with_aligned_time_and_a_correct_difference() {
    use sim_app::runs::{Channel, Quantity, Run, RunKind, RunStore, align};
    use sim_core::{MotorInfo, SignalInfo};
    let run = |machine: &'static str, motors: &[MotorInfo], start: f64, step: f64, n: usize, slope: f64| {
        let mut signals = vec![SignalInfo::new("time", "group-sim", "quantity-time", "s")];
        for m in motors {
            for (name, unit) in [("torque", "N m"), ("speed", "rad/s"), ("following_error", "rad")] {
                signals.push(SignalInfo::new(format!("motor.{}.{name}", m.id), m.key, "quantity-torque", unit));
            }
        }
        let rows: Vec<Vec<f64>> = (0..n)
            .map(|i| {
                let t = i as f64 * step;
                [vec![start + t], motors.iter().flat_map(|_| [1.0 + slope * t, 0.0, 0.0]).collect()].concat()
            })
            .collect();
        Run::from_rows(machine.into(), RunKind::Cycle, machine, signals, motors, rows.iter().map(Vec::as_slice))
    };
    let two = [MotorInfo { id: "a", key: "motor-a" }, MotorInfo { id: "b", key: "motor-b" }];
    let three =
        [MotorInfo { id: "x", key: "motor-x" }, MotorInfo { id: "y", key: "motor-y" }, MotorInfo { id: "z", key: "z" }];
    let (a, b) = (run("a", &two, 10.0, 1e-3, 11, 100.0), run("b", &three, 3.0, 2e-3, 5, 50.0));
    assert!(a.time()[0] == 0.0 && (a.time()[10] - 0.01).abs() < 1e-12, "the time is not from the run's start");
    // Aligned by quantity and motor place: the third motor of B has no partner.
    assert!(align(&a, &b, Channel { quantity: Quantity::Torque, motor: 2 }).is_none());
    let torque = Channel { quantity: Quantity::Torque, motor: 0 };
    let aligned = align(&a, &b, torque).unwrap();
    assert_eq!(aligned.time.len(), 9);
    assert!((aligned.b[1] - 1.05).abs() < 1e-12 && (aligned.difference[1] - 0.05).abs() < 1e-12, "{aligned:?}");
    for (t, d) in aligned.time.iter().zip(&aligned.difference) {
        assert!((d - 50.0 * t).abs() < 1e-12, "{d} at {t}");
    }
    let peak = aligned.difference.iter().fold(0.0f64, |peak, d| peak.max(d.abs()));
    let rms = (aligned.difference.iter().map(|d| d * d).sum::<f64>() / aligned.difference.len() as f64).sqrt();
    assert!((peak - 0.4).abs() < 1e-12 && (rms - 0.05 * (204.0f64 / 9.0).sqrt()).abs() < 1e-12, "{peak} {rms}");
    // The store compares each run with the reference, the first by default; the reference with nothing.
    let mut store = RunStore::default();
    store.add(b.clone());
    store.add(a.clone());
    assert!(store.against_reference(0, torque).is_none());
    let against = store.against_reference(1, torque).unwrap();
    assert_eq!(against, aligned);
    // A run again with the same label takes the place of the one before; past eight runs the oldest goes.
    store.add(a.clone());
    assert_eq!(store.len(), 2);
    for i in 0..8 {
        store.add(Run { label: format!("{i}"), ..a.clone() });
    }
    assert_eq!((store.len(), store.get(0).unwrap().label.as_str()), (8, "0"));

    // In the app: the analysed cycle is kept as a run, the same config recorded again takes its place, and the cycle
    // with another config is a second run, compared with the first on the same time.
    let entry = MACHINES[0];
    let mut model = Model::new(entry, "en");
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    assert_eq!(model.runs.len(), 1);
    let wait_for_runs = |model: &mut Model| {
        let start = Instant::now();
        while model.recording_runs() && start.elapsed() < PATIENCE {
            model.poll();
            std::thread::sleep(Duration::from_millis(20));
        }
    };
    model.record_run("", "");
    wait_for_runs(&mut model);
    assert_eq!(model.runs.len(), 1, "{:?}", model.runs.iter().map(|r| &r.label).collect::<Vec<_>>());
    model.record_run("effects.guide_friction = false", "");
    wait_for_runs(&mut model);
    assert_eq!(model.runs.len(), 2, "{:?}", model.messages);
    let table = model.runs_table().unwrap();
    // The figure, the two runs, and the second less the first (the reference), worked out here from the figures.
    assert_eq!(table[0].len(), 4);
    assert!(table[0][3].starts_with("Δ "), "{:?}", table[0]);
    let (of_first, of_second) = (model.runs.get(0).unwrap().figures(), model.runs.get(1).unwrap().figures());
    let by_hand = of_second.motors[0].peak_torque - of_first.motors[0].peak_torque;
    let peak_torque = model.tr.tr("ui-analysis-peak-torque").to_string();
    let row = table.iter().find(|r| r[0].contains(&peak_torque)).unwrap();
    let signed =
        if by_hand > 0.0 { format!("+{}", sim_app::model::short(by_hand)) } else { sim_app::model::short(by_hand) };
    assert_eq!(row[3], signed, "{row:?}");
    assert!(table.iter().all(|r| r.len() == 4), "{table:?}");
    let plots = model.run_plots();
    let torque = plots.iter().find(|p| p.quantity == Quantity::Torque).unwrap();
    assert_eq!((torque.lines.len(), torque.differences.len()), (4, 2));
    // Worked out once while the runs, units and language stay; hiding a run makes them anew, without its lines.
    assert!(std::sync::Arc::ptr_eq(&plots, &model.run_plots()), "worked out again for nothing");
    model.runs.set_shown(1, false);
    let hidden = model.run_plots();
    assert!(!std::sync::Arc::ptr_eq(&plots, &hidden));
    assert_eq!(hidden.iter().find(|p| p.quantity == Quantity::Torque).unwrap().lines.len(), 2);
    model.runs.set_shown(1, true);
    let (first, second) = (model.runs.get(0).unwrap(), model.runs.get(1).unwrap());
    let by_hand = align(second, first, Channel { quantity: Quantity::Torque, motor: 0 }).unwrap();
    assert!(by_hand.difference.iter().any(|d| d.abs() > 1e-3), "switching guide friction off changed no torque");
}

/// The views built from the machine (workspace map, friction, thermal parts, belt) build it once per config, and the
/// scopes' statistics are worked out once per window shown; a changed config or a new sample makes them anew.
#[test]
fn the_cache_of_the_views_is_made_anew_when_the_config_changes() {
    let entry = MACHINES.iter().copied().find(|e| Model::new(e, "en").workspace_slice(5).is_some()).unwrap();
    let mut model = Model::new(entry, "en");
    let first = model.workspace_slice(21).unwrap();
    assert!(std::sync::Arc::ptr_eq(&first, &model.workspace_slice(21).unwrap()), "worked out again for nothing");
    let limit = first.limit;
    model.set_param("ratings.max_condition_number", toml::Value::Float(limit + 2.0));
    let second = model.workspace_slice(21).unwrap();
    assert!(!std::sync::Arc::ptr_eq(&first, &second) && second.limit == limit + 2.0, "{} after {limit}", second.limit);
    // Another height is another slice too.
    model.inputs.workspace_z = Some(second.heights.0);
    assert_eq!(model.workspace_slice(21).unwrap().z, second.heights.0);
    // The statistics follow the samples.
    wait_for_data(&mut model);
    let before = model.stats(0).unwrap().max;
    simulate(&mut model, 0.05);
    assert!(model.stats(0).unwrap().max > before);
}

/// A trace saved by Excel starts with a byte order mark (EF BB BF), which the app read as part of the first column's
/// name: "error-trace-column: time". The command line decodes it (`import::decode`); now the app does too.
#[test]
fn a_trace_file_with_a_byte_order_mark_is_read() {
    let entry = MACHINES[0];
    let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let mut measured = sim_components::trace::Trace::default();
    for step in 0..=(1.0 / sim.dt).round() as u64 {
        if step % 4 == 0 {
            measured.record(&sim);
        }
        sim.step();
    }
    let ids: Vec<&str> = sim.machine.motors().iter().map(|m| m.id).collect();
    let mut text = String::from("\u{feff}time");
    for id in &ids {
        text += &["angle_setpoint", "angle", "speed", "torque"].map(|n| format!(",motor.{id}.{n}")).concat();
    }
    for (row, time) in measured.time.iter().enumerate() {
        text += &format!("\n{time:.9e}");
        for m in &measured.motors {
            text += &[m.setpoint[row], m.angle[row], m.speed[row], m.torque[row]].map(|v| format!(",{v:.9e}")).concat();
        }
    }
    let file = temp_file(entry, "bom-trace.csv");
    std::fs::write(&file, &text).unwrap();
    assert!(std::fs::read(&file).unwrap().starts_with(&[0xef, 0xbb, 0xbf]));
    let mut model = Model::new(entry, "en");
    model.inputs.trace_file = file;
    model.run_analysis(Analysis::Trace);
    // Typed while the fit runs: the runs are still named after the file fitted.
    model.inputs.trace_file = "typed-while-fitting.csv".into();
    wait_for_analysis(&mut model);
    assert!(model.trace_fit.is_some());
    // The measured trace and its replay are kept as runs, with the motors' torque in them.
    assert_eq!(model.runs.len(), 2);
    assert!(model.runs.iter().all(|run| run.label.contains("bom-trace.csv")), "{:?}", model.runs.get(0));
    let torque = sim_app::runs::Channel { quantity: sim_app::runs::Quantity::Torque, motor: 1 };
    assert!(model.runs.iter().all(|run| run.channel(torque).is_some_and(|t| t.len() == measured.time.len())));
}

/// The travelled path's points carry the time they were passed: scrubbed back to a time, the 3D view draws the path
/// up to it and not the newest (`runs::trail_until`). And the path's error is its distance from the path the plan
/// drew, as the path's analysis measures its path error: on a square of the first machine (a gantry) its peak was 1.089 mm against the
/// analysis's 0.755 mm, since the trail measured from the plan's newest setpoint, which moves once per profile cycle of
/// 1 ms, while the tool between two moves on by up to its speed times the cycle (0.8 mm at 0.8 m/s).
#[test]
fn the_trail_is_cut_at_the_scrubbed_time_and_its_error_is_the_path_error() {
    use sim_components::path::Piece;
    let entry = MACHINES[0];
    let mut runner = Runner::new(entry, &entry.config()).unwrap();
    let axes = runner.sim.machine.axes().to_vec();
    let at = |fx: f64, fy: f64| {
        vec![axes[0].min + fx * (axes[0].max - axes[0].min), axes[1].min + fy * (axes[1].max - axes[1].min)]
    };
    let square: Vec<Piece> = [(0.25, 0.25), (0.75, 0.25), (0.75, 0.75), (0.25, 0.75), (0.25, 0.25)]
        .map(|(x, y)| Piece::Line(at(x, y)))
        .into();
    let points = runner.sim.plan_path(&square, false).unwrap();
    let duration = points[points.len() - 1].0;
    let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    let analysed = sim_components::analysis::analyse_trajectory(&mut sim, points.clone()).unwrap();
    let mut events = Vec::new();
    runner.handle(Request::Command(Command::Trajectory(points)), &mut events);
    for _ in 0..((duration + 0.5) / 0.016) as usize {
        runner.advance(0.016, &mut events);
    }
    let trail = runner.trail_points.clone();
    let off = |p: &sim_app::session::TrailPoint| (0..3).map(|i| (p.at[i] - p.planned[i]).powi(2)).sum::<f64>().sqrt();
    let peak = trail.iter().map(off).fold(0.0, f64::max);
    let expected = analysed.path_error_peak;
    // Within 10 %: the trail measures a point per 0.1 mm of travel, the analysis a sample per millisecond.
    assert!((peak - expected).abs() < 0.1 * expected, "trail error peak {peak} m, path error peak {expected} m");

    use sim_app::runs::trail_until;
    assert!(trail.windows(2).all(|w| w[0].time <= w[1].time) && trail.len() > 100);
    let middle = trail[trail.len() / 2].time;
    let cut = trail_until(&trail, Some(middle));
    assert!(cut.len() < trail.len() && cut.iter().all(|p| p.time <= middle) && trail[cut.len()].time > middle);
    assert_eq!(trail_until(&trail, None).len(), trail.len());
    assert!(trail_until(&trail, Some(trail[0].time - 1.0)).is_empty());
}

/// One colour per motor in every plot: the scopes coloured a line by its owner's place among all owners of the signal
/// list (the time, the payload and the axes came first), the other plots by the motor's place in the machine's list.
/// Now both are the motor's place (`runs::owner_slot`), and an axis has its place among the axes.
#[test]
fn every_motor_has_one_colour_in_every_plot() {
    use sim_app::runs::owner_slot;
    for entry in MACHINES.iter().copied() {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let (signals, axes, motors) = (sim.signal_infos(), sim.machine.axes().to_vec(), sim.machine.motors().to_vec());
        for (k, motor) in motors.iter().enumerate() {
            let own = signals.iter().filter(|s| s.id.starts_with(&format!("motor.{}.", motor.id)));
            for signal in own {
                assert_eq!(owner_slot(&signal.owner_key, &signals, &axes, &motors), k, "{}: {}", entry.id, signal.id);
            }
            // The run comparison colours a line by its channel's motor: the same place.
            let run = sim_app::runs::Run::from_rows(
                String::new(),
                sim_app::runs::RunKind::Live,
                entry.id,
                signals.clone(),
                &motors,
                [],
            );
            assert!(run.channels().iter().filter(|c| c.motor == k).count() >= 3, "{}", entry.id);
        }
        for (i, axis) in axes.iter().enumerate().filter(|(_, a)| !motors.iter().any(|m| m.key == a.key)) {
            assert_eq!(owner_slot(axis.key, &signals, &axes, &motors), i, "{}: {}", entry.id, axis.key);
        }
    }
}

/// The search tab's views of one search (`search_views`): a cell of the candidates × checks heat map is that
/// candidate's utilisation of that check (`Figures::checks`), which for "motor-peak" is the cycle's peak torque demand
/// over the motor's peak torque (`MotorLoad::utilisation`, judged against 1; the second machine has one motor); and the
/// scatter of cost against margin marks as its front exactly the candidates of `search::front`, each at 1 less its
/// tightest check.
#[test]
fn the_search_views_show_each_candidates_checks_and_the_front_of_the_search() {
    use sim_app::search_views::{heatmap, scatter};
    let entry = sim_machines::MACHINES[1];
    let mut model = Model::new(entry, "en");
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    (model.inputs.series, model.inputs.search.drives) = ("1FK2104".into(), sim_components::catalog::Drives::Neighbours);
    model.run_analysis(Analysis::Search);
    wait_for_analysis(&mut model);
    let (found, _) = model.candidates.as_ref().unwrap();
    let map = heatmap(found);
    let peak = map.checks.iter().position(|c| *c == "motor-peak").expect("no motor-peak column");
    let mut cells = 0;
    for (row, c) in map.rows.iter().zip(found) {
        let Some((load, verdicts)) = &c.result else { continue };
        let demand = load.motors[0].utilisation;
        assert!((row[peak] - demand).abs() < 1e-12, "{}: {} against {demand}", c.article, row[peak]);
        for (j, check) in map.checks.iter().enumerate() {
            let by_hand = verdicts
                .iter()
                .filter(|v| v.check == *check)
                .map(sim_components::analysis::utilisation)
                .fold(f64::NAN, f64::max);
            let same = row[j] == by_hand || (row[j].is_nan() && by_hand.is_nan());
            assert!(same, "{} {check}: {} against {by_hand}", c.article, row[j]);
            cells += 1;
        }
    }
    assert!(cells > 20, "{cells} cells");
    let front = sim_components::search::front(found);
    let points = scatter(found);
    assert!(points.iter().any(|p| p.front) && points.len() >= 3, "{points:?}");
    for p in &points {
        assert_eq!(p.front, front[p.index]);
        assert_eq!(p.margin, 1.0 - found[p.index].tightest().unwrap().1);
    }
    // Every candidate of the front is drawn.
    assert!((0..found.len()).filter(|&i| front[i]).all(|i| points.iter().any(|p| p.index == i)));
}

/// The vendor filter searches every supply of that maker, and only those: Yaskawa's are yaskawa-200v and yaskawa-400v,
/// and every candidate of a search with it is at one of them; "all" is every supply, none the supply chosen alone.
#[test]
fn the_vendor_filter_keeps_only_that_makers_supplies() {
    use sim_app::search_views::supplies;
    use sim_components::catalog::{SUPPLIES, vendor_of};
    assert_eq!(supplies("yaskawa", "400v"), ["yaskawa-200v", "yaskawa-400v"]);
    assert_eq!(supplies("", "400v"), ["400v"]);
    assert_eq!(supplies("all", "400v"), SUPPLIES);
    assert!(supplies("nobody", "400v").is_empty());
    let entry = sim_machines::MACHINES[1];
    let mut model = Model::new(entry, "en");
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    (model.inputs.series, model.inputs.search.vendor) = ("SGM7J".into(), "yaskawa".into());
    model.run_analysis(Analysis::Search);
    wait_for_analysis(&mut model);
    let (found, _) = model.candidates.as_ref().unwrap();
    assert!(found.len() >= 3, "{}", found.len());
    assert!(found.iter().all(|c| vendor_of(c.supply) == "yaskawa" && c.article.starts_with("SGM7J")));
    // The button names each candidate at its own supply, not at the one chosen in the field (it named "400v").
    let at = found.iter().position(|c| c.supply == "yaskawa-200v").unwrap();
    model.use_candidate(at);
    let supply = model.config.get("parts.motor_supply").unwrap().as_str().unwrap().to_string();
    assert_eq!(supply, "yaskawa-200v", "{:?}", model.messages);
    model.inputs.search.vendor = "nobody".into();
    model.run_analysis(Analysis::Search);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-search-bad-supply"));
}

/// The ratio sweep of the search tab finds the classic optimum of a pure inertia: the second machine without its cable
/// chain turns J_L = 0.00247705 kg m^2 at the pulley (carriage and payload 6 kg and the belt's 2.6 m of 0.08 kg/m, 0.208 kg,
/// at r = 25 teeth * 5 mm / 2 pi = 19.8944 mm: 6.208 * 3.957872e-4; the pulley 2e-5) with a rotor and gearbox input of J_m = 0.43e-4 + 0.423e-4 kg m^2, so
/// the torque J_m i a + J_L a / i is least at i = sqrt(J_L / J_m) = sqrt(29.0393) = 5.3888.
#[test]
fn the_ratio_sweep_finds_the_root_of_the_inertia_ratio() {
    let entry = sim_machines::MACHINES[1];
    let mut model = Model::new(entry, "en");
    model.set_param("effects.cable_chain", toml::Value::Boolean(false));
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    let s = &mut model.inputs.search;
    (s.sweep_from, s.sweep_to, s.sweep_count) = (2.0, 40.0, 3);
    model.views.start(sim_app::search_views::ViewJob::Sweep, entry, &model.config, &model.inputs);
    wait_for_analysis(&mut model);
    let (_, sweep) = model.views.sweep.as_ref().unwrap();
    let by_hand = ((6.208 * 0.0198944f64.powi(2) + 2e-5) / 0.853e-4).sqrt();
    assert!((by_hand - 5.3888).abs() < 1e-4);
    assert!((sweep.classic / by_hand - 1.0).abs() < 1e-5, "{} against {by_hand}", sweep.classic);
    assert_eq!(sweep.rows.len(), 4);
    // The inertia ratio J_L / (i^2 J_m) falls as the ratio grows.
    let ratios: Vec<f64> = sweep.rows.iter().map(|r| r.inertia_ratio).collect();
    assert!(ratios.windows(2).all(|w| w[1] < w[0]), "{ratios:?}");
}

/// A cell of the path tab's torque map is the peak motor torque of the short move from that node: the first machine (a gantry) at the
/// corner of its travel, moved a tenth of the x travel along x, run here by hand on a simulation of its own.
#[test]
fn a_move_map_cell_is_the_peak_torque_of_a_hand_run_short_move() {
    use sim_components::{Command, Sim};
    let entry = sim_machines::MACHINES[0];
    let mut model = Model::new(entry, "en");
    model.inputs.map = sim_app::search_views::MapInputs { plane: [0, 1], axis: 0, distance: 0.0, n: 2 };
    model.views.start(sim_app::search_views::ViewJob::Map, entry, &model.config, &model.inputs);
    wait_for_analysis(&mut model);
    let (_, map) = model.views.map.as_ref().unwrap();
    let axes = &model.session.axes;
    let (x, z) = ((axes[0].min, axes[0].max), (axes[1].min, axes[1].max));
    assert_eq!((map.x, map.y, map.torque.len()), (x, z, 4));
    let distance = (x.1 - x.0) / 10.0;
    assert_eq!(map.distance, distance);
    // Node (0, 0): from the corner (x min, z min) a tenth of the travel to the right.
    let mut cfg = model.config.clone();
    cfg.set_text(&format!("start.pose = {:?}", [x.0, z.0])).unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let torques: Vec<usize> =
        sim.machine.motors().iter().map(|m| sim.signal_index(&format!("motor.{}.torque", m.id)).unwrap()).collect();
    sim.command(Command::MoveTo(vec![x.0 + distance, z.0])).unwrap();
    let (mut peak, mut row, mut arrived) = (0.0f64, Vec::new(), None);
    loop {
        sim.step();
        row.clear();
        sim.sample(&mut row);
        peak = torques.iter().map(|&i| row[i].abs()).fold(peak, f64::max);
        let now = sim.time();
        if !sim.control.busy() && now - *arrived.get_or_insert(now) >= 0.1 {
            break;
        }
    }
    assert!(peak > 0.1 && (map.torque[0] - peak).abs() <= 1e-12 * peak, "{} against {peak}", map.torque[0]);
    assert!(map.torque.iter().chain(&map.error).all(|v| v.is_finite() && *v > 0.0), "{map:?}");
}

/// The torque and error views on the analysed cycle's run of every machine (`sim_components::charts`): per motor the
/// chart's voltage-limit curve is the motor model's (`DriveParams::voltage_limited_torque`) at the lowest DC link the run
/// saw, at every sampled speed; the RMS point is sqrt(mean T²) at the mean |speed|, worked out here from the run's own
/// columns; the stacked torque parts end at the motor torque; the tool's error splits into a normal and a tangential part
/// whose lengths make up the axes' error where the tool moves; and the analysis's distance to the path is kept as a
/// series whose top is the peak the analysis reports.
fn the_torque_and_error_views_hold_the_motor_model_and_add_up(entry: &'static MachineEntry) {
    use sim_components::charts;
    let sim = sim_components::Sim::new(entry, &entry.config()).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
    let mut model = Model::new(entry, "en");
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let run = model.runs.iter().find(|r| r.kind == sim_app::runs::RunKind::Cycle).unwrap();
    assert_eq!(run.drives.len(), run.motors.len(), "{}", entry.id);
    for (k, (chart, motor)) in run.torque_speed().iter().zip(&run.motors).enumerate() {
        let drive = sim.control.drive_params_of(k);
        let dc = run.column(&format!("motor.{motor}.dc_link_voltage")).unwrap();
        let lowest = dc.iter().copied().filter(|u| *u > 0.0).fold(f64::INFINITY, f64::min);
        let lowest = if lowest.is_finite() { lowest } else { drive.bus_voltage };
        assert_eq!(chart.dc_voltage, lowest, "{}", entry.id);
        for (high, low) in chart.voltage[0].iter().zip(&chart.voltage[1]) {
            assert_eq!((low[1], high[1]), drive.voltage_limited_torque(high[0], lowest), "{}", entry.id);
        }
        let (speed, torque) = (
            run.column(&format!("motor.{motor}.speed")).unwrap(),
            run.column(&format!("motor.{motor}.torque")).unwrap(),
        );
        let n = torque.len() as f64;
        let by_hand =
            [speed.iter().map(|w| w.abs()).sum::<f64>() / n, (torque.iter().map(|t| t * t).sum::<f64>() / n).sqrt()];
        let rms = charts::rms_point(speed, torque);
        assert!((rms[0] - by_hand[0]).abs() < 1e-12 && (rms[1] - by_hand[1]).abs() < 1e-12, "{}", entry.id);
        let parts = charts::torque_parts(&run.signals, &run.columns, motor);
        if !parts.is_empty() {
            let stacked = charts::stack(&parts.iter().map(|(_, v)| *v).collect::<Vec<_>>());
            let top = stacked.last().unwrap();
            let off = top.iter().zip(torque).fold(0f64, |m, (s, t)| m.max((s - t).abs()));
            assert!(off < 1e-9 * (1.0 + torque.iter().fold(0f64, |m, t| m.max(t.abs()))), "{}: {off}", entry.id);
        }
    }
    let error = charts::tool_error(&run.signals, &run.columns).unwrap_or_default();
    // The real error: the plan at the sample (the held setpoint run on by `setpoint_age` with its speed and
    // acceleration) less where the tool is, of the axes in m.
    let age = run.column("setpoint_age").unwrap();
    let place: Vec<[&[f64]; 4]> = run
        .signals
        .iter()
        .filter(|s| s.unit == "m" && s.id.starts_with("axis.") && s.id.ends_with(".position"))
        .filter_map(|s| {
            let of = |what: &str| run.column(&s.id.replace(".position", what));
            Some([
                of(".position_setpoint")?,
                of(".velocity_setpoint")?,
                of(".acceleration_setpoint")?,
                of(".position")?,
            ])
        })
        .collect();
    for i in (0..error.normal.len()).step_by(37).filter(|_| !place.is_empty()) {
        let t = age[i];
        let length =
            place.iter().map(|[p, v, a, x]| (p[i] + (v[i] + 0.5 * a[i] * t) * t - x[i]).powi(2)).sum::<f64>().sqrt();
        let split = error.normal[i].hypot(error.tangential[i]);
        assert!((split - length).abs() <= 1e-9 * length.max(1e-9), "{}: {split} against {length}", entry.id);
    }
    let (load, _, _) = model.cycle_report.as_ref().unwrap();
    let top = run.off_path.iter().fold(0f64, |m, s| m.max(s[1]));
    assert!(!run.off_path.is_empty() && top == load.path_error_peak, "{}: {top}", entry.id);
    assert_eq!(run.off_path[0][0], 0.0);
}
per_machine!(the_torque_and_error_views_hold_the_motor_model_and_add_up);

/// The first registered machine with one axis, one motor and a belt: the single belt axis, without naming it.
fn belt_axis() -> &'static MachineEntry {
    MACHINES
        .iter()
        .copied()
        .find(|e| {
            let machine = (e.build)(&e.config()).unwrap();
            machine.axes().len() == 1 && machine.motors().len() == 1 && !machine.belt_sections().is_empty()
        })
        .unwrap()
}

/// The mode list of the single belt axis, with the effects that are not smooth at rest switched off (guide friction,
/// backlash and lost motion, in whose band the gearbox has no spring at rest and the pulley swings freely on the belt, the
/// drag and the shaft's breaking away, the gearbox's efficiency, which passes the spring's torque on to the rotor less than it takes back, ripple,
/// tooth meshing, the brake) and the belt's mass and damping too, so that its elastic model at rest
/// is a chain of three masses on two springs, motors free: the carriage and payload m1 = 4 + 2 = 6 kg on the belt's
/// two sections, k1 = EA / L1 + EA / L2; the pulley J_p / r_m^2; the rotor J_r i^2 / r_m^2 behind the gearbox's
/// k2 = k_g / r_m^2 (r_m = r / (1 + P / EA), the belt fed per radian). k1 is the one `modes` reports its frequency with
/// (carriage on the belt, pulley held): k1 = m1 (2 pi f)^2. The chain's two modes are the roots of
/// w^4 - w^2 [k1 (1/m1 + 1/m2) + k2 (1/m2 + 1/m3)] + k1 k2 (m1 + m2 + m3) / (m1 m2 m3) = 0; the lower one, the two-mass
/// mode of carriage against pulley and rotor. With the rotor held, as the reported mode has its motors, the chain is
/// two masses on k1 and k2, and its lower mode, x1 = 1, x2 = 1 - m1 w^2 / k1, the rotor still, is the list's linearised
/// partner: the mode of the reported shape, the carriage's, in the model with the rotors held (`shapes::mode_views`). The list reports the frequency `modes` reports, and its shape is the linearised model's; the belt holds most
/// of its strain energy.
#[test]
fn the_belt_axis_two_mass_mode_has_the_hand_calculated_shape() {
    let entry = belt_axis();
    let mut model = Model::new(entry, "en");
    for effect in [
        "guide_friction",
        "motor_friction",
        "motor_stiction",
        "gearbox_backlash",
        "gearbox_lost_motion",
        "gearbox_drag",
        "gearbox_efficiency",
        "torque_ripple",
        "tooth_meshing",
        "holding_brake",
        "belt_damping",
        "belt_mass",
    ] {
        model.set_param(&format!("effects.{effect}"), toml::Value::Boolean(false));
    }
    model.find_modes();
    let cfg = sim_components::catalog::resolve(entry, &model.config).unwrap();
    let pose = cfg.f64s("start.pose").unwrap();
    let reported = (entry.build)(&cfg).unwrap().modes(&pose);
    let (_, modes) = model.insight.modes.clone().expect("a mode list");
    assert_eq!(modes.len(), reported.len());
    let mode = &modes[0];
    assert!(mode.hz == reported[0].hz && !mode.from_machine, "{} against {:?}", mode.hz, reported[0]);
    let get = |key: &str| cfg.f64(key).unwrap();
    let (ea, pretension, r, ratio) =
        (get("belt.stiffness_ea_n"), get("belt.pretension_n"), get("geometry.pulley_radius_m"), get("gearbox.ratio"));
    let r_m = r / (1.0 + pretension / ea);
    let m1 = get("mass.carriage_kg") + get("mass.payload_kg");
    let m2 = get("pulley.inertia_kgm2") / (r_m * r_m);
    let m3 = (get("motor.rotor_inertia_kgm2") + get("gearbox.inertia_at_input_kgm2")) * ratio * ratio / (r_m * r_m);
    let k1 = m1 * (std::f64::consts::TAU * reported[0].hz).powi(2);
    let k2 = get("gearbox.stiffness_nm_rad") / (r_m * r_m);
    // The motors free: three masses; the lower nonzero root, the two-mass mode of carriage against pulley and rotor.
    let b = k1 * (1.0 / m1 + 1.0 / m2) + k2 * (1.0 / m2 + 1.0 / m3);
    let c = k1 * k2 * (m1 + m2 + m3) / (m1 * m2 * m3);
    let free = ((b - (b * b - 4.0 * c).sqrt()) / 2.0).sqrt() / std::f64::consts::TAU;
    // The rotor held, as the reported mode has it: carriage and pulley on k1 and k2, m1 m2 w^4 - (k1 m2 + (k1 + k2) m1)
    // w^2 + k1 k2 = 0, the lower root. The pulley held as well, `modes`' own k1 / m1, is the upper bound of it.
    let b = k1 * m2 + (k1 + k2) * m1;
    let w2 = (b - (b * b - 4.0 * m1 * m2 * k1 * k2).sqrt()) / (2.0 * m1 * m2);
    let x2 = 1.0 - m1 * w2 / k1;
    let linear = mode.linear.expect("a linearised mode");
    let hand_hz = w2.sqrt() / std::f64::consts::TAU;
    // The reported mode holds the motor, so the list takes the held model's: until 21 November the motor-free one.
    assert!(
        (linear.hz / hand_hz - 1.0).abs() < 2e-3 && (hand_hz - reported[0].hz).abs() < (free - reported[0].hz).abs(),
        "{} Hz against {hand_hz} Hz by hand ({free} Hz motor-free, {} Hz reported)",
        linear.hz,
        reported[0].hz
    );
    // The elastic state starts [x, pulley angle, motor angle]: the pulley's amplitude over the carriage's, the motor still.
    let (re, im) = (&mode.shape.re, &mode.shape.im);
    let along = |i: usize| (re[i] * re[0] + im[i] * im[0]) / (re[0] * re[0] + im[0] * im[0]);
    let pulley_per_metre = x2 / r_m;
    assert!(
        (along(1) / pulley_per_metre - 1.0).abs() < 5e-3 && along(2) == 0.0,
        "pulley {} rad per m against {pulley_per_metre} by hand, motor {}; {} Hz, {hand_hz} by hand; pose {:?}",
        along(1),
        along(2),
        linear.hz,
        mode.shape.pose
    );
    // The carriage moves by 1 m per unit of the shape (it moves the tool most).
    assert!((re[0].hypot(im[0]) - 1.0).abs() < 1e-4, "{} {}", re[0], im[0]);
    assert_eq!(mode.stiffness.first().map(|s| s.0), Some("belt"), "{:?}", mode.stiffness);
    let shares: f64 = mode.stiffness.iter().map(|s| s.1).sum();
    assert!((shares - 1.0).abs() < 0.05, "{:?}", mode.stiffness);
    // The table, and the mode picked for the 3D view, which then swings in it.
    let table = model.modes_table().unwrap();
    assert_eq!(
        table[0],
        ["Mode", "Frequency [Hz]", "Damping [%]", "Linearised [Hz · %]", "Shape", "Stiffness it lives in"]
    );
    assert!(table[1][4] == "linearised" && table[1][5].starts_with("belt "), "{table:?}");
    model.pick_mode(Some(0));
    assert_eq!(model.insight.picked, Some(0));
    let mut sim = sim_components::Sim::new(entry, &model.config).unwrap();
    sim.step();
    let at = |t: f64| sim_app::session::mode_scene(&sim, 10.0, t, Some(&mode.shape)).unwrap().tool.unwrap()[0];
    // A quarter of a swing on, the carriage stands out by the amplitude, 10 times 4 mm.
    let out = at(0.25) - at(0.0);
    assert!((out.abs() - 0.04).abs() < 2e-3, "{out}");
    model.set_language("de");
    assert_eq!(model.modes_table().unwrap()[1][4], "linearisiert");
}

/// The H4's tool on its amplifier's spring, the slide held, is a mode of that part alone (76.46 Hz): its row says that
/// the linearised model has none, and shows the machine's own shape, the tool turning and nothing else, not the 65.59 Hz
/// arms' mode it showed until 25 December 2026.
#[test]
fn the_mode_list_says_where_the_linearised_model_has_no_such_mode() {
    let entry = MACHINES.iter().find(|m| m.config().bool("effects.amplifier_backlash").is_ok()).unwrap();
    let mut model = Model::new(entry, "en");
    model.find_modes();
    let table = model.modes_table().unwrap();
    let row = table.last().unwrap();
    assert!(row[1].starts_with("76.4") && row[row.len() - 3..][..2] == ["none within 5 %", "the machine's"], "{row:?}");
    let last = model.insight.modes.as_ref().unwrap().1.last().unwrap();
    let moves = |x: &[f64]| x.iter().filter(|x| **x != 0.0).count();
    assert!(last.linear.is_none() && moves(&last.shape.re) == 1 && moves(&last.shape.im) == 0, "{:?}", last.shape);
    model.set_language("de");
    assert_eq!(model.modes_table().unwrap().last().unwrap()[row.len() - 3], "keine innerhalb 5 %");
}

/// The path that was run, coloured: the values along it are the analysis's (the distance to the path every millisecond,
/// `CycleLoad::path_error_series`, at the sample's time; the utilisation the torque-speed chart gives for each sample's
/// speed and torque), each at the tool's place in the scene, and the point marked is the highest. Read out there, the
/// table has every quantity.
#[test]
fn the_path_is_coloured_by_the_analysis_values_and_its_worst_point_is_their_maximum() {
    use sim_app::insight::PathQuantity;
    let entry = belt_axis();
    let mut model = Model::new(entry, "en");
    wait_for_data(&mut model);
    let axis = model.session.axes[0].clone();
    let file = temp_file(entry, "coloured.path");
    let at = |share: f64| axis.min + share * (axis.max - axis.min);
    std::fs::write(&file, format!("line,{:?}\nline,{:?}\n", at(0.5), at(0.8))).unwrap();
    model.inputs.path_file = file;
    model.run_analysis(Analysis::Path);
    wait_for_analysis(&mut model);
    let quantities = model.path_quantities();
    for q in [PathQuantity::PathError, PathQuantity::TrackingError, PathQuantity::Speed, PathQuantity::BeltTension] {
        assert!(quantities.contains(&q), "{q:?} in {quantities:?}");
    }
    assert!(quantities.contains(&PathQuantity::Utilisation(0)));
    let run = model.path_run.as_ref().unwrap().run.clone();
    let load = model.path_run.as_ref().unwrap().load.clone();
    let machine = (entry.build)(&model.config).unwrap();

    model.inputs.path_colour = Some(PathQuantity::PathError);
    let colours = model.path_colours().unwrap();
    assert_eq!(colours.values.len(), run.time().len());
    let position = run.column(&format!("axis.{}.position", axis.id)).unwrap();
    for (i, &t) in run.time().iter().enumerate() {
        let nearest =
            load.path_error_series.iter().min_by(|a, b| (a[0] - t).abs().total_cmp(&(b[0] - t).abs())).unwrap();
        assert_eq!(colours.values[i], nearest[1], "sample {i} at {t} s");
        assert_eq!(Some(colours.points[i]), machine.scene_point(&[position[i]]));
    }
    let top = colours.values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(colours.values[colours.worst] == top && top == load.path_error_peak && top > 0.0, "{top}");

    model.inputs.path_colour = Some(PathQuantity::Utilisation(0));
    let colours = model.path_colours().unwrap();
    let (speed, torque) = (run.column("motor.m.speed"), run.column("motor.m.torque"));
    let (speed, torque) = match (speed, torque) {
        (Some(s), Some(t)) => (s, t),
        _ => {
            let id = &run.motors[0];
            (run.column(&format!("motor.{id}.speed")).unwrap(), run.column(&format!("motor.{id}.torque")).unwrap())
        }
    };
    for i in 0..colours.values.len() {
        let hand = sim_components::charts::torque_utilisation(&run.drives[0], speed[i], torque[i]);
        assert_eq!(colours.values[i], hand);
    }
    let top = colours.values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(colours.values[colours.worst] == top && top > 0.1 && top < 1.5, "{top}");
    // Read out at the worst point: the time and every quantity, the utilisation in %.
    let table = model.path_values_at(colours.worst);
    assert_eq!(table.len(), 1 + quantities.len());
    let used = table.iter().find(|row| row[0].starts_with("Utilisation")).unwrap();
    assert!(shows(&used[1], 100.0 * top) && used[2] == "%", "{used:?}");
}

/// The workspace map of the linear delta at the centre of its slice, by hand. Upright columns at radius e = column less
/// plate radius and rods of L, the plate at x = y = 0: each rod rises s = sqrt(L^2 - e^2), and the inverse Jacobian
/// (carriage travel per plate motion) has the rows [(e / s) u_k, 1], u_k the column's direction outwards. Its J^T J is
/// diag(1.5 (e/s)^2, 1.5 (e/s)^2, 3): the condition number is sqrt(3) / (sqrt(1.5) e / s) = sqrt(2) s / e. The motor
/// torque for a plate acceleration a is (r / i) [M (e/s) u_k . a + M a_z + m_p ((2/3)(s/e) u_k . a + a_z / 3) + m a_z / 3]
/// plus the weight, with M = m_c + (J_pulley + J_rotor i^2) / r^2 the carriage with its share of the rods, pulley and
/// rotor, m_p the plate with its share of the rods and the payload. A rod pair of m is a slender rod of kinetic energy
/// m / 6 (v_c^2 + v_p^2 + v_c . v_p): a third of it at each end, and m / 6 times each end's acceleration upwards on the
/// other, which is m a_z / 6 at the carriage and, of the three rods' on the plate a third each (their carriages' add up to
/// 3 a_z), m a_z / 6 again. Its weight lies half on each end: (r / i) [carriage + m / 2 + (plate + payload + 3 m / 2) / 3] g.
/// The worst direction is along the row, so the largest acceleration in every direction is
/// (T_peak - weight torque) / |row|. All but the rotor's share of M, J_rotor i^2 / r^2, goes through the gearbox's teeth and
/// asks for 1 / eta of its torque: their loss 1 / eta = 1 / efficiency - i T_drag / T_at, the drag's own part being friction.
#[test]
fn the_workspace_map_has_the_hand_calculated_condition_and_acceleration_at_the_linear_deltas_centre() {
    let entry = MACHINES.iter().copied().find(|e| e.config().get("geometry.column_incline_deg").is_ok()).unwrap();
    let mut model = Model::new(entry, "en");
    // The belt's mass, which the machine lumps on its pulleys by the belt's length, is left out of the hand calculation.
    model.set_param("effects.belt_mass", toml::Value::Boolean(false));
    let slice = model.workspace_slice(41).unwrap();
    let centre = 20 * 41 + 20;
    let cfg = sim_components::catalog::resolve(entry, &model.config).unwrap();
    let get = |key: &str| cfg.f64(key).unwrap();
    assert_eq!(get("geometry.column_incline_deg"), 0.0);
    let (e, l) = (get("geometry.column_radius_m") - get("geometry.plate_radius_m"), get("geometry.rod_m"));
    let s = (l * l - e * e).sqrt();
    let hand_condition = (2f64.sqrt() * s / e).max(e / (2f64.sqrt() * s));
    assert!(
        (slice.nodes[centre].0 / hand_condition - 1.0).abs() < 1e-6,
        "{:?} against {hand_condition}",
        slice.nodes[centre]
    );
    let (r, ratio, rods) = (get("geometry.pulley_radius_m"), get("gearbox.ratio"), get("mass.rod_pair_kg"));
    let (carriage, plate) = (get("mass.carriage_kg"), get("mass.plate_kg") + get("mass.payload_kg"));
    let (m_c, m_p) = (carriage + rods / 3.0, plate + rods);
    let rotor = get("motor.rotor_inertia_kgm2") + get("gearbox.inertia_at_input_kgm2");
    let asks = 1.0 / get("gearbox.efficiency")
        - ratio * get("gearbox.no_load_torque_nm") / get("gearbox.efficiency_torque_nm");
    let own = rotor * ratio * ratio / (r * r);
    let big_m = own + asks * (m_c + get("pulley.inertia_kgm2") / (r * r));
    let across = big_m * e / s + asks * 2.0 / 3.0 * m_p * s / e;
    let row = r / ratio * across.hypot(big_m + asks * (m_p + rods) / 3.0);
    let weight = asks * r / ratio * (carriage + 0.5 * rods + (plate + 1.5 * rods) / 3.0) * 9.80665;
    let hand_acceleration = (get("drive.peak_torque_nm") - weight) / row;
    let shown = slice.acceleration[centre];
    assert!((shown / hand_acceleration - 1.0).abs() < 1e-6, "{shown} m/s2 against {hand_acceleration} by hand");
    // Out of reach there is no acceleration; the map's colour choice is the model's input.
    assert!(slice.acceleration.iter().zip(&slice.nodes).all(|(a, (c, _))| a.is_finite() == c.is_finite()));
    model.inputs.workspace_by = sim_app::insight::WorkspaceColour::Acceleration;
    assert!(model.workspace_slice(41).is_some());
}

#[test]
fn operating_points_keep_single_sample_extremes_on_both_axes() {
    let mut model = Model::new(MACHINES[0], "en");
    let mut points = vec![[0.0, 0.0]; 8000];
    points[1] = [3.0, 99.0];
    points[3] = [-87.0, 4.0];
    points[5] = [71.0, 5.0];
    points[7] = [1.0, -93.0];
    let runs = sim_app::insight::BandRuns { runs: 1, traces: vec![], points: vec![points] };
    model.insight.band_runs = Some((model.config.clone(), runs));
    let all = model.band_points(usize::MAX);
    let thin = model.band_points(4000);
    assert!(thin[0].len() <= 4000);
    for i in [1, 3, 5, 7] {
        assert!(thin[0].contains(&all[0][i]), "lost {:?}", all[0][i]);
    }
}

/// The bands over the cycle's traces on the machine with the fewest bounds, all but one of its bounds closed to the
/// config's own value, so that two runs are left (the kept bound at its low and at its high value): at each millisecond
/// the band is the lower and the higher of the two runs' traces, recorded here by hand as the analysis records a cycle,
/// and the nominal trace is the config's own cycle.
#[test]
fn the_band_over_a_trace_is_the_lowest_and_highest_of_the_bounds_runs() {
    use sim_components::analysis::{bounds, record_cycle, set_bounded};
    let entry = fewest_bounds();
    let mut model = Model::new(entry, "en");
    model.set_paused(true);
    model.set_param("effects.thermal_warm_start", toml::Value::Boolean(false));
    let all = bounds(&model.config).unwrap();
    let key = payload_key(&model.config);
    // Where the payload is a choice without a band, a moved mass or the motor's friction, which the torque follows too.
    let of = |key: &str| all.iter().find(|(path, ..)| path == key);
    let kept = [key, "mass.carriage_kg", "motor.friction_coulomb_nm"].into_iter().find_map(of).unwrap().clone();
    for (path, ..) in all.iter().filter(|(path, ..)| *path != kept.0) {
        let value = model.config.f64(path).unwrap();
        model.set_param(&format!("bounds.{path}"), toml::Value::Array(vec![value.into(), value.into()]));
    }
    model.trace_bands();
    assert!(model.bands_tracing());
    wait_for_analysis(&mut model);
    let (config, runs) = model.insight.band_runs.clone().unwrap();
    assert!(config == model.config && runs.runs == 2, "{} runs", runs.runs);
    let resolved = sim_components::catalog::resolve(entry, &model.config).unwrap();
    let at = |value: f64| {
        let mut cfg = resolved.clone();
        set_bounded(&mut cfg, &kept.0, value).unwrap();
        record_cycle(entry, &cfg).unwrap()
    };
    let (low_run, high_run, nominal) = (at(kept.1), at(kept.2), record_cycle(entry, &model.config).unwrap());
    let signals = sim_components::Sim::new(entry, &model.config).unwrap().signal_infos();
    let torque = runs.traces.iter().find(|t| t.signal.id.ends_with(".torque")).unwrap();
    let i = signals.iter().position(|s| s.id == torque.signal.id).unwrap();
    let n = low_run.len().max(high_run.len());
    assert_eq!((torque.low.len(), torque.high.len()), (n, n));
    for k in 0..n {
        let values: Vec<f64> = [&low_run, &high_run].iter().filter_map(|run| run.get(k).map(|row| row[i])).collect();
        let (low, high) = (
            values.iter().copied().fold(f64::INFINITY, f64::min),
            values.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        );
        assert!(
            torque.low[k] == low && torque.high[k] == high,
            "at {k}: {} {} against {low} {high}",
            torque.low[k],
            torque.high[k]
        );
    }
    assert!(torque.nominal == nominal.iter().map(|row| row[i]).collect::<Vec<_>>());
    // The kept bound moves the torque: the band has a width.
    assert!((0..n).any(|k| torque.high[k] > torque.low[k] + 0.01), "{}", kept.0);
    // The plots in at most `BAND_BUCKETS` stretches, each holding what its samples span; the cloud of operating points.
    let plots = model.band_plots();
    assert_eq!(plots.len(), runs.traces.len());
    let (_, _, stretches) = plots.iter().find(|(title, ..)| title.contains("Torque")).unwrap();
    assert!(stretches.len() <= sim_app::model::BAND_BUCKETS && stretches.iter().all(|s| s[2] <= s[3]));
    // The sample drawn still contains paired speed and torque at the extremes of both runs.
    let (all, thin) = (model.band_points(usize::MAX), model.band_points(100));
    assert!(all[0].len() > 100 && thin[0].len() <= 100);
    assert!(thin[0].iter().all(|p| all[0].contains(p)));
    let speed = signals.iter().position(|s| s.id == torque.signal.id.replace(".torque", ".speed")).unwrap();
    for run in [&low_run, &high_run] {
        for column in [speed, i] {
            for sign in [-1.0, 1.0] {
                let peak = run.iter().map(|r| r[column] * sign).fold(f64::NEG_INFINITY, f64::max);
                assert!(run.iter().any(
                    |r| r[column] * sign == peak && all[0].contains(&[r[speed] * model.motor_speed_scale(0), r[i]])
                ));
            }
        }
    }
}

/// A kept run without setpoint signals has only the drives' following error as its tool error: the comparison table
/// puts its values on a row of their own, labelled "motor side", and leaves the run with setpoints on the plain row.
/// Full run: setpoint 1.0000 m less position 0.9991 m = 0.9 mm; bare run: the encoder-side 0.1 mm.
#[test]
fn the_tool_error_of_a_run_without_setpoints_is_a_row_of_its_own() {
    use sim_app::runs::{Run, RunKind};
    use sim_core::SignalInfo;
    let run = |label: &str, ids: &[&str], row: &[f64]| {
        let signals = ids.iter().map(|id| SignalInfo::new(*id, "owner", "quantity", "m")).collect();
        Run::from_rows(label.into(), RunKind::Live, MACHINES[0].id, signals, &[], [row])
    };
    let mut model = Model::new(MACHINES[0], "en");
    model.runs.add(run("full", &["time", "axis.x.position", "axis.x.position_setpoint"], &[0.0, 0.9991, 1.0]));
    model.runs.add(run("bare", &["time", "axis.x.following_error"], &[0.0, 0.0001]));
    let table = model.runs_table().unwrap();
    let peak = model.tr.tr("ui-run-tool-error-peak").to_string();
    let side = format!("{peak} · {}", model.tr.tr("ui-run-motor-side"));
    let plain = table.iter().find(|r| r[0].starts_with(&peak) && !r[0].starts_with(&side)).unwrap();
    let motor_side = table.iter().find(|r| r[0].starts_with(&side)).unwrap();
    assert!(!plain[1].is_empty() && plain[2].is_empty(), "{plain:?}");
    assert!(motor_side[1].is_empty() && !motor_side[2].is_empty(), "{motor_side:?}");
}

/// The tool position error is one number (docs/model-reference.md, "Tool position error"): on the default cycles of the
/// T-shaped belt gantry (the one with idlers) and the palletiser the run's figure (the compare panel, the path colouring), the Views tab's chart and the
/// analysis's "Tool position error, peak" agree to 1 %. The run's rows, 1 ms apart, see the error at a phase of the
/// profile cycle of their own; the analysis sees every one. Before the plan was run on by `setpoint_age`, the gantry's
/// run read 0.794 mm against the analysis's 0.18 mm (the setpoint held up to a cycle while the tool moved on).
#[test]
fn the_tool_error_is_one_number_in_the_run_the_chart_and_the_analysis() {
    use sim_app::runs::{Run, RunKind};
    use sim_components::{Sim, analysis, charts};
    let gantry = MACHINES.iter().copied().find(|e| e.config().get("idler.radius_m").is_ok()).unwrap();
    for entry in [gantry, MACHINES.iter().copied().find(|e| e.id == "palletiser").unwrap()] {
        let id = entry.id;
        let cfg = entry.config();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let load = analysis::analyse_cycle(&mut sim).unwrap();
        let rows = analysis::record_cycle(entry, &cfg).unwrap();
        let run = Run::from_rows(
            id.into(),
            RunKind::Cycle,
            id,
            sim.signal_infos(),
            sim.machine.motors(),
            rows.iter().map(Vec::as_slice),
        );
        let figure = run.figures().tool_error_peak.unwrap();
        let chart = charts::tool_error(&run.signals, &run.columns).unwrap();
        let drawn = chart.normal.iter().zip(&chart.tangential).map(|(n, t)| n.hypot(*t)).fold(0.0, f64::max);
        let analysed = load.tracking_error_peak;
        println!("{id}: run {:.4} mm, chart {:.4} mm, analysis {:.4} mm", figure * 1e3, drawn * 1e3, analysed * 1e3);
        assert!((figure - drawn).abs() < 1e-12, "{id}: run {figure} m, chart {drawn} m");
        assert!((figure - analysed).abs() < 0.01 * analysed, "{id}: run {figure} m, analysis {analysed} m");
    }
}

/// The config's edits are steps to undo and redo: a drag (many edits of one value close together) is one step, a
/// step each for the others, at most 50 of them; the config is changed from what it came from until the edits are taken
/// back or it is saved; a new edit ends what could be redone; another machine starts with none.
#[test]
fn edits_are_undone_redone_and_counted_as_changes() {
    let mut model = Model::new(MACHINES[0], "en");
    assert!(!model.dirty() && !model.can_undo() && !model.can_redo());
    let old = model.config.f64("mass.payload_kg").unwrap();
    let (switch, _, was) = model.effects().remove(0);
    for k in 1..=5 {
        model.set_param("mass.payload_kg", toml::Value::Float(old + f64::from(k)));
    }
    model.set_param(&switch, toml::Value::Boolean(!was));
    assert!(model.dirty());
    model.undo();
    assert_eq!(model.config.bool(&switch).unwrap(), was);
    assert_eq!(model.config.f64("mass.payload_kg").unwrap(), old + 5.0, "the drag is one step");
    assert!(model.dirty());
    model.undo();
    assert_eq!(model.config.f64("mass.payload_kg").unwrap(), old);
    assert!(!model.dirty() && !model.can_undo(), "back at what it came from is no change");
    model.redo();
    model.redo();
    assert_eq!(model.config.f64("mass.payload_kg").unwrap(), old + 5.0);
    assert_eq!(model.config.bool(&switch).unwrap(), !was);
    assert!(model.dirty() && !model.can_redo());
    // A new edit after an undo ends the steps that were undone.
    model.undo();
    assert!(model.can_redo());
    model.set_param("mass.payload_kg", toml::Value::Float(old + 9.0));
    assert!(!model.can_redo());
    // Saved, the config is what the file has: not changed, until an edit is taken back.
    let file = temp_file(MACHINES[0], "undo-saved.toml");
    model.save_config(&file);
    assert!(!model.dirty(), "{:?}", model.messages);
    model.undo();
    assert!(model.dirty());
    // At most 50 steps, from edits of two values taking turns (those of one value close in time are one step).
    let mut model = Model::new(MACHINES[0], "en");
    for k in 0..60 {
        if k % 2 == 0 {
            let on = model.config.bool(&switch).unwrap();
            model.set_param(&switch, toml::Value::Boolean(!on));
        } else {
            model.set_param("mass.payload_kg", toml::Value::Float(old + f64::from(k)));
        }
    }
    let mut steps = 0;
    while model.can_undo() {
        model.undo();
        steps += 1;
    }
    assert_eq!(steps, 50);
    model.set_machine(MACHINES[1]);
    assert!(!model.dirty() && !model.can_undo());
}

/// The parameter filter matches the label or the dotted path in any case, and the list of changed values holds what
/// differs from the machine's default and nothing else.
#[test]
fn parameters_are_filtered_and_the_changed_ones_listed() {
    let mut model = Model::new(MACHINES[0], "en");
    assert!(model.changed_params().is_empty());
    assert!(model.param_matches("mass.payload_kg", ""));
    assert!(model.param_matches("mass.payload_kg", "PAYLOAD"), "any case");
    assert!(model.param_matches("mass.payload_kg", " mass.pay "), "the path, trimmed");
    assert!(!model.param_matches("mass.payload_kg", "no-such-word"));
    let old = model.config.f64("mass.payload_kg").unwrap();
    model.set_param("mass.payload_kg", toml::Value::Float(old + 1.0));
    let changed = model.changed_params();
    assert_eq!(changed.len(), 1, "{changed:?}");
    let (path, _, default, now) = &changed[0];
    assert_eq!(path, "mass.payload_kg");
    assert_eq!((default.as_ref().and_then(toml::Value::as_float), now.as_float()), (Some(old), Some(old + 1.0)));
    model.undo();
    assert!(model.changed_params().is_empty());
}

/// The search tab has no price list: a ranking by `price` (alone or in a mix) would rank every candidate as unpriced, in
/// the weight order, without a word, so it is refused as a ranking the tab does not know; `cost` runs.
#[test]
fn the_search_tab_refuses_a_ranking_by_price_it_has_no_list_for() {
    use sim_app::search_views::run_search;
    let entry = sim_machines::MACHINES[1];
    let model = Model::new(entry, "en");
    let mut inputs = model.inputs.clone();
    inputs.series = "1FK2104-5AK".into();
    for by in ["price", "cost=1,price=1"] {
        inputs.search.rank_by = by.into();
        let refused = run_search(entry, &model.config, &inputs).err();
        assert_eq!(refused, Some(("ui-search-bad-rank", by.to_string())));
    }
    inputs.search.rank_by = "cost".into();
    assert!(run_search(entry, &model.config, &inputs).is_ok());
}

/// Save does not write over a file it could not read: a UTF-16 config of another machine (read as no file by a UTF-8
/// read) and a `.json` machine file with a syntax error (read as an empty one) both stay as they were, with a message.
#[test]
fn saving_does_not_overwrite_a_file_it_could_not_read() {
    let (first, second) = (MACHINES[0], MACHINES[1]);
    let mut model = Model::new(first, "en");
    let utf16 = temp_file(first, "utf16-of-other-machine.toml");
    let bytes: Vec<u8> =
        [0xff, 0xfe].into_iter().chain(second.default_config.encode_utf16().flat_map(u16::to_le_bytes)).collect();
    std::fs::write(&utf16, &bytes).unwrap();
    model.save_config(&utf16);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-config-other-machine"), "{:?}", model.messages);
    assert_eq!(std::fs::read(&utf16).unwrap(), bytes, "the UTF-16 file was overwritten");
    let json = temp_file(first, "broken-machine.json");
    std::fs::write(&json, "{\"machine\": ").unwrap();
    model.save_config(&json);
    assert_eq!(model.messages.last().map(|m| m.0), Some("ui-file-unreadable"), "{:?}", model.messages);
    assert_eq!(std::fs::read_to_string(&json).unwrap(), "{\"machine\": ");
}

/// A way found for the cycle as it was is not shown after an edit: the search that has not answered is cancelled with
/// the edit (it kept running and its answer replaced the cycle's way after the edit).
#[test]
fn an_edit_cancels_the_route_search_in_progress() {
    let mut model = Model::new(MACHINES[0], "en");
    model.find_route();
    assert!(model.route_running());
    model.set_param("effects.guide_friction", toml::Value::Boolean(false));
    assert!(!model.route_running());
}

/// A message said before the model restarts (a file that could not be opened, then another opened) is still there.
#[test]
fn a_restart_keeps_the_messages_said_before() {
    let entry = MACHINES[0];
    let mut model = Model::new(entry, "en");
    model.open_config(&temp_file(entry, "no-such-config.toml"));
    let said = model.messages.clone();
    assert_eq!(said.len(), 1, "{said:?}");
    let file = temp_file(entry, "restart-keeps-messages.toml");
    std::fs::write(&file, entry.default_config).unwrap();
    model.open_config(&file);
    assert!(model.messages.contains(&said[0]), "{:?}", model.messages);
}

/// The run recorded of the cycle carries the path error the analysis found (`off_path`), as the cycle analysis's run does.
#[test]
fn a_recorded_cycle_run_has_its_off_path_series() {
    let mut model = Model::new(MACHINES[0], "en");
    model.record_run("", "");
    let start = Instant::now();
    while model.recording_runs() && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(20));
    }
    let run = model.runs.get(0).unwrap_or_else(|| panic!("{:?}", model.messages));
    assert!(!run.off_path.is_empty());
}

/// The sizing report names the file that was opened, not what was typed into the field since.
#[test]
fn the_sizing_report_names_the_opened_file() {
    let entry = MACHINES[0];
    let mut model = Model::new(entry, "en");
    let file = temp_file(entry, "report-opened-file.toml");
    std::fs::write(&file, entry.default_config).unwrap();
    model.open_config(&file);
    model.inputs.config_file = "typed-but-not-opened.toml".into();
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("app-report-source.html");
    model.export_report(path.to_str().unwrap());
    let start = Instant::now();
    while model.report_running() && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(20));
    }
    let html = std::fs::read_to_string(&path).unwrap();
    assert!(html.contains("report-opened-file.toml") && !html.contains("typed-but-not-opened"));
}

/// What runs on through a restart: a sizing report under way is still written, and a refusal at start-up
/// (`sim-app --machine-file missing.toml --set ...`, which restarts with the values set) is still said.
#[test]
fn a_restart_keeps_the_report_under_way_and_the_refusal_at_start_up() {
    let entry = MACHINES[0];
    let mut model = Model::new(entry, "en");
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("app-report-through-restart.html");
    let _ = std::fs::remove_file(&path);
    model.export_report(path.to_str().unwrap());
    let file = temp_file(entry, "report-through-restart.toml");
    std::fs::write(&file, entry.default_config).unwrap();
    model.open_config(&file);
    assert!(model.report_running());
    let start = Instant::now();
    while model.report_running() && start.elapsed() < PATIENCE {
        model.poll();
        std::thread::sleep(Duration::from_millis(20));
    }
    assert!(path.exists(), "the report was dropped with the restart: {:?}", model.messages);

    let mut model = Model::new(entry, "en");
    model.open_config(&temp_file(entry, "no-such-machine-file.toml"));
    let refusal = model.messages.last().cloned().unwrap();
    model.set_at_start(&["effects.guide_friction=false".to_string()]).unwrap();
    assert!(model.messages.contains(&refusal), "{:?}", model.messages);
}

/// Every change of the run store changes its version, which keys the cache of the run plots (`Model::run_plots`).
#[test]
fn every_change_of_the_run_store_changes_its_version() {
    use sim_app::runs::{Run, RunKind, RunStore};
    let run = |label: &str| Run::from_rows(label.into(), RunKind::Cycle, "m", Vec::new(), &[], std::iter::empty());
    let mut store = RunStore::default();
    let mut seen = vec![store.version()];
    let mut changed = |store: &RunStore, what: &str| {
        assert!(!seen.contains(&store.version()), "{what} kept the version");
        seen.push(store.version());
    };
    store.add(run("a"));
    changed(&store, "add");
    store.add(run("b"));
    changed(&store, "add");
    store.add(run("a"));
    changed(&store, "add in place");
    store.set_shown(0, false);
    changed(&store, "set_shown");
    store.set_reference(1);
    changed(&store, "set_reference");
    store.remove(0);
    changed(&store, "remove");
    store.clear();
    changed(&store, "clear");
}

/// A 2 s braking cycle returns 12 J at the shaft. With 2 J of winding
/// loss the grid receives 10 J. A 0 J net cycle has no percentage scale.
#[test]
fn braking_energy_does_not_draw_a_negative_bar_or_divide_by_zero() {
    let mut model = Model::new(MACHINES[1], "en");
    model.set_paused(true);
    model.run_analysis(Analysis::Cycle);
    wait_for_analysis(&mut model);
    let load = &mut model.cycle_report.as_mut().unwrap().0;
    load.duration = 2.;
    let budget = load.budget.as_mut().unwrap();
    budget.supply = -10.;
    budget.shaft_work = -12.;
    let row = |id: &str, energy| sim_components::analysis::BudgetRow {
        id: id.to_string(),
        owner_key: "budget-supply".into(),
        quantity_key: "budget-unaccounted".into(),
        energy,
    };
    budget.rows = vec![row("copper.A", 2.), row("energy.load", -12.)];
    let [first, second, third] = model.budget_flows().unwrap();
    let sum = |c: &[(String, f64)]| c.iter().map(|(_, e)| e).sum::<f64>();
    assert!(first.iter().chain(&second).chain(&third).all(|(_, e)| *e >= 0.));
    assert_eq!([sum(&first), sum(&second), sum(&third)], [12., 12., 0.]);
    model.cycle_report.as_mut().unwrap().0.budget.as_mut().unwrap().supply = 0.;
    assert_eq!(model.budget_table().unwrap()[1][2], "–");
}

/// Compare the app's delivered samples to the integration clock behind
/// run --every. No UI pacing or wall time enters the comparison.
#[test]
fn app_channel_contract_matches_the_base_clock_on_every_machine() {
    for &entry in MACHINES {
        let cfg = entry.config();
        let mut runner = Runner::new(entry, &cfg).unwrap();
        let mut model = sim_components::Sim::new(entry, &cfg).unwrap();
        let stride = (1e-3 / model.dt).round().max(1.0) as u64;
        let signals = runner.sim.signal_infos();
        assert_eq!(signals, model.signal_infos());
        let contract = sim_components::provenance::channels(entry, &cfg, &signals, runner.sim.dt, stride).unwrap();
        let mut events = Vec::new();
        runner.advance(4.0 * contract["period_s"].as_float().unwrap(), &mut events);
        let mut samples = events.iter().filter_map(|e| if let Event::Sample(s, _) = e { Some(s) } else { None });
        let mut row = Vec::new();
        for _ in 0..4 {
            for _ in 0..stride {
                model.step();
            }
            model.sample(&mut row);
            assert_eq!(row.len(), signals.len());
            assert_eq!(samples.next(), Some(&row), "{}", entry.id);
        }
        assert!(samples.next().is_none());
    }
}
