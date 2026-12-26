//! The effect views, part 2, against hand calculations: gearboxes and guides warming with their losses, the belt
//! sections at rest and in a static hold, and the comparison of the cycle with an effect on and off.

#[macro_use]
mod per_machine;

use sim_components::Sim;
use sim_components::analysis::{compare_configs, compare_effect};
use sim_core::{Config, MachineEntry, Scene};
use sim_machines::MACHINES;

#[test]
fn an_interrupted_cycle_is_not_a_completed_recording() {
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = edited(
        entry,
        &[
            "effects.drive_monitoring = true",
            "drive.torque_band = 0.05",
            "drive.torque_feedforward_model = \"inertia\"",
        ],
    );
    sim_components::set_config_text(
        entry,
        &mut cfg,
        r#"fault = [{ part = "guide", kind = "friction", severity = 1.0, start_s = 0.5 }]"#,
    )
    .unwrap();
    let (load, trace) =
        sim_components::analysis::analyse_cycle_recorded(&mut Sim::new(entry, &cfg).unwrap(), true, &mut |_| {})
            .unwrap();
    assert!(load.tripped && trace.is_empty());
    let recorded = sim_components::analysis::record_cycle(entry, &cfg);
    assert!(matches!(recorded, Err(sim_core::ConfigError::Part("error-drive-tripped", _))));
}

#[test]
fn checking_a_different_pose_does_not_seed_the_running_inverse() {
    let entry = sim_machines::find("palletiser").unwrap();
    let sim = Sim::new(entry, &entry.config()).unwrap();
    let before = sim.machine.memory();
    let mut target = sim.control.planned_pos().to_vec();
    target[0] += 0.01;
    let rest = vec![0.; target.len()];
    let mut values = Vec::new();
    sim.machine.rigid_checks(&target, &rest, &rest, &mut values);
    let after = sim.machine.memory();
    assert!(!values.is_empty() && !before.is_empty() && before.len() == after.len());
    assert!(before.iter().zip(after).all(|(a, b)| a.to_bits() == b.to_bits()));
}

#[test]
fn recording_during_analysis_keeps_the_same_clock_and_every_channel() {
    use sim_components::analysis::{analyse_cycle_recorded, record_cycle};
    for id in ["single-axis", "t-gantry", "palletiser"] {
        let entry = sim_machines::find(id).unwrap();
        let cfg = entry.config();
        let expected = record_cycle(entry, &cfg).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let (load, rows) = analyse_cycle_recorded(&mut sim, true, &mut |_| {}).unwrap();
        assert!(!load.tripped);
        assert_eq!(rows.len(), expected.len());
        for (i, (a, b)) in rows.iter().zip(&expected).enumerate() {
            assert!(a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.to_bits() == b.to_bits()), "{id} sample {i}");
        }
    }
}

#[test]
fn cycle_comparisons_require_overlap_and_interpolate_in_time() {
    use sim_components::analysis::Comparison;
    let mut c = Comparison {
        signals: vec![],
        on: vec![vec![0., 10.], vec![1., 5.], vec![2., 4.], vec![3., 9.]],
        off: vec![vec![0.5, 1.], vec![2.5, 5.]],
    };
    // The second signal is 2t. Only t = 1 and 2 overlap. Errors 3 and 0.
    assert_eq!(c.difference(1), (3., 4.5_f64.sqrt()));
    c.off.clear();
    let (peak, rms) = c.difference(1);
    assert!(peak.is_nan() && rms.is_nan());
}

fn edited(entry: &MachineEntry, edits: &[&str]) -> Config {
    let mut cfg = entry.config();
    for edit in edits {
        cfg.set_text(edit).unwrap();
    }
    cfg
}

fn signal(sim: &Sim, id: &str) -> f64 {
    let mut sample = Vec::new();
    sim.sample(&mut sample);
    sample[sim.signal_index(id).unwrap_or_else(|| panic!("no signal {id}"))]
}

/// A guide at constant speed loses P = (lambda F_c + b v) v; its rise settles at R P and closes the gap to it by
/// the factor e every time constant. With effects.part_heating off nothing warms, and the parts keep a rise of 0.
#[test]
fn a_guide_at_constant_speed_warms_to_resistance_times_its_loss() {
    for entry in MACHINES.iter().copied() {
        // On a machine with an X guide that warms (not the delta's arms).
        if !(entry.build)(&entry.config()).unwrap().thermal_parts().iter().any(|p| p.id == "guide_x") {
            continue;
        }
        // A short time constant, so that the guide settles within the cruise of a move.
        let mut cfg = edited(
            entry,
            &[
                "effects.part_heating = true",
                "thermal.guide_time_constant_s = 0.02",
                "thermal.guide_resistance_k_w = 2.0",
            ],
        );
        let machine = (entry.build)(&cfg).unwrap();
        let axis = &machine.axes()[0];
        let mut start: Vec<f64> = machine.axes().iter().map(|a| 0.5 * (a.min + a.max)).collect();
        start[0] = axis.min + 0.05 * (axis.max - axis.min);
        cfg.set_text(&format!("start.pose = {start:?}")).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let part = sim.heated.iter().position(|h| h.part.id == "guide_x").expect("an X guide that warms");
        let mut target = start.clone();
        target[0] = axis.max - 0.05 * (axis.max - axis.min);
        sim.command(sim_components::Command::MoveTo(target)).unwrap();
        let (top, tau) = (axis.max_vel, 0.02);
        let cruise = |sim: &mut Sim, seconds: f64| {
            for _ in 0..(seconds / sim.dt).round() as usize {
                sim.step();
                assert!(
                    (signal(sim, "axis.x.velocity_setpoint") - top).abs() < 1e-9,
                    "{}: the move stopped cruising",
                    entry.id
                );
            }
        };
        // Up to the cruise, and 0.15 s into it.
        while (signal(&sim, "axis.x.velocity_setpoint") - top).abs() > 1e-9 {
            sim.step();
        }
        cruise(&mut sim, 0.15);
        // From cold, one time constant later the guide has (1 - 1/e) of R P.
        sim.heated[part].rise = 0.0;
        cruise(&mut sim, tau);
        let by_hand = 2.0 * signal(&sim, "power.guide_x") * (1.0 - (-1f64).exp());
        let rise = signal(&sim, "temperature.guide_x");
        assert!(
            (rise - by_hand).abs() < 0.01 * by_hand,
            "{}: {rise} K after one time constant against {by_hand} K",
            entry.id
        );
        // Twelve time constants later it has settled at R P, P = (lambda F_c + b v) v by hand from the config.
        cruise(&mut sim, 12.0 * tau);
        let (scale, v) = (signal(&sim, "axis.x.friction_load_scale"), signal(&sim, "axis.x.friction_speed"));
        let force = scale * cfg.f64("friction_x.coulomb_n").unwrap() + cfg.f64("friction_x.viscous_n_s_m").unwrap() * v;
        let settled = 2.0 * force * v;
        let rise = signal(&sim, "temperature.guide_x");
        assert!(
            (rise - settled).abs() < 0.01 * settled,
            "{}: {rise} K against 2 K/W * {force} N * {v} m/s = {settled} K",
            entry.id
        );
        assert_eq!(rise, sim.heated[part].rise);
        // Switched off, nothing warms.
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        sim.run(0.5, |_| {});
        assert!(!sim.part_heating && sim.heated.iter().all(|h| h.rise == 0.0));
    }
}

/// The 3D view colours a heated part and a motor housing by rise over rated rise.
#[test]
fn the_scene_colours_warm_parts_by_their_rise_over_the_rating() {
    for entry in MACHINES.iter().copied() {
        let cfg = edited(
            entry,
            &[
                "effects.part_heating = true",
                "motor.start_temperature_rise_k = 25.0",
                "motor.rated_temperature_rise_k = 100.0",
            ],
        );
        let mut sim = Sim::new(entry, &cfg).unwrap();
        // A screw on a coupling, a linear motor: no part but the motor warms.
        let parts = !sim.heated.is_empty();
        if parts {
            sim.heated[0].rise = 0.5 * sim.heated[0].max_rise;
        }
        let mut scene = Scene::default();
        sim.scene(&mut scene);
        let motors: Vec<_> = scene.parts.iter().filter(|p| p.id == sim_core::scene::MOTOR_PART).collect();
        assert_eq!(motors.len(), sim.machine.motors().len());
        assert!(
            motors.iter().all(|p| p.heat == Some(0.25)),
            "{}: {:?}",
            entry.id,
            motors.iter().map(|p| p.heat).collect::<Vec<_>>()
        );
        if parts {
            let first = &sim.heated[0].part;
            let drawn = scene.parts.iter().filter(|p| p.id == first.scene_part).nth(first.scene_index);
            let drawn = drawn.unwrap_or_else(|| panic!("{}: no scene part {first:?}", entry.id));
            assert_eq!(drawn.heat, Some(0.5), "{}", entry.id);
        }
        // Without the heating effects the parts keep their colours.
        let mut scene = Scene::default();
        Sim::new(entry, &edited(entry, &["effects.winding_heating = false"])).unwrap().scene(&mut scene);
        assert!(scene.parts.iter().all(|p| p.heat.is_none()));
    }
}

/// At rest without gravity every section has the pretension, and is stretched by L P / (EA + P) over its length L. Held
/// against gravity, the sections balance the held weight: on the single axis inclined by 30 degrees T2 - T1 = m g sin
/// 30; on the T-gantry, whose Z axis hangs in a loop of section 2, 2 T2 - T1 - T3 = m_z g plus the weight of the belt's
/// vertical runs, and T1 = T3. The 3D view colours each section by (T - P) / P, from the same tensions.
#[test]
fn belt_sections_have_the_pretension_at_rest_and_carry_the_weight_in_a_static_hold() {
    for entry in MACHINES.iter().copied() {
        let sim = Sim::new(entry, &edited(entry, &["effects.gravity = false"])).unwrap();
        let sections = sim.machine.belt_sections();
        // A machine without belts reports no sections. The hand calculation below is the single axis's and the
        // T-gantry's; the linear delta's belts are checked in its own tests.
        if sections.is_empty() || entry.id == "delta-linear" {
            continue;
        }
        assert!(sections.len() >= 2, "{}", entry.id);
        let (p, ea) = (300.0, 451250.0);
        for section in &sections {
            assert_eq!(section.pretension, p);
            let tension = signal(&sim, &format!("{}.tension", section.id));
            assert!((tension - p).abs() < 1e-6, "{} {}: {tension} N", entry.id, section.id);
        }
        // The stretch, for the section from the motor to the carriage or clamp: on both machines 2 s_min + start x + z.
        let first = signal(&sim, "belt.1.stretch");
        let pose = sim.machine.axes().iter().map(|a| a.id).collect::<Vec<_>>();
        let start = entry.config().f64s("start.pose").unwrap();
        let length = if pose.len() == 1 { 0.15 + start[0] } else { 2.0 * 0.15 + start[0] + start[1] };
        assert!(
            (first - length * p / (ea + p)).abs() < 1e-12,
            "{}: {first} m against {} m",
            entry.id,
            length * p / (ea + p)
        );

        let held = if pose.len() == 1 { edited(entry, &["geometry.incline_deg = 30.0"]) } else { entry.config() };
        let sim = Sim::new(entry, &held).unwrap();
        let t: Vec<f64> = sections.iter().map(|s| signal(&sim, &format!("{}.tension", s.id))).collect();
        let g = 9.80665;
        if pose.len() == 1 {
            // Carriage and payload, 4 + 2 kg.
            let weight = 6.0 * g * 0.5;
            assert!((t[1] - t[0] - weight).abs() < 1e-6, "{}: {t:?} against {weight} N", entry.id);
        } else {
            // Z axis and payload, 5 + 2 kg, and the belt's vertical runs, 0.08 kg/m (4 * 0.15 + 2 * 0.5) m = 0.128 kg:
            // 69.9018 N.
            let weight = 7.128 * g;
            assert!(
                (2.0 * t[1] - t[0] - t[2] - weight).abs() < 1e-6 && (t[0] - t[2]).abs() < 1e-6,
                "{}: {t:?} against {weight} N",
                entry.id
            );
        }
        let mut scene = Scene::default();
        sim.scene(&mut scene);
        let shades: Vec<f32> = scene.parts.iter().filter(|p| p.id == "belt").map(|p| p.highlight).collect();
        for tension in &t {
            let shade = ((tension - p) / p) as f32;
            assert!(shades.contains(&shade), "{}: no strip with {shade} among {shades:?}", entry.id);
        }
        assert!(shades.iter().all(|s| t.iter().any(|t| ((t - p) / p) as f32 == *s)));
    }
}

/// The cycle against itself differs in nothing; guide friction on against off at constant speed differs in the motor
/// torque by r / i times the friction force (lambda F_c + b v), split between motors and corrected
/// for the gearbox efficiency in the direction of power flow (the mean over 0.1 s of the cruise).
fn comparing_friction_on_and_off_gives_the_friction_torque(entry: &MachineEntry) {
    let cfg = entry.config();
    let same = compare_configs(entry, &cfg, &cfg).unwrap();
    assert!(same.on.len() > 500 && same.on == same.off, "{}", entry.id);
    // The friction of an X guide (not the delta's joints, whose friction its own tests check).
    if !(entry.build)(&cfg).unwrap().friction_contacts().iter().any(|c| c.id == "axis.x") {
        return;
    }
    // Without torque ripple and tooth meshing, whose periodic torques the controller answers within a sample.
    let cfg = edited(entry, &["effects.torque_ripple = false", "effects.tooth_meshing = false"]);
    assert!(same.on.len() > 500 && same.on == same.off, "{}", entry.id);
    assert!((0..same.signals.len()).all(|i| same.difference(i) == (0.0, 0.0)));

    let found = compare_effect(entry, &cfg, "guide_friction").unwrap();
    let place = |id: &str| found.signals.iter().position(|s| s.id == id).unwrap();
    let machine = (entry.build)(&cfg).unwrap();
    let (set, acc) = (place("axis.x.velocity_setpoint"), place("axis.x.acceleration_setpoint"));
    let (scale, speed) = (place("axis.x.friction_load_scale"), place("axis.x.friction_speed"));
    let top = machine.axes()[0].max_vel;
    // The middle of the first stretch of 0.2 s at which X cruises at its top speed with every other axis at rest,
    // on both runs.
    let cruising = |row: &Vec<f64>| {
        let others = found
            .signals
            .iter()
            .zip(row)
            .filter(|(s, _)| s.id.ends_with(".velocity_setpoint") && s.id != "axis.x.velocity_setpoint");
        (row[set].abs() - top).abs() < 1e-9 && row[acc] == 0.0 && others.into_iter().all(|(_, v)| *v == 0.0)
    };
    let rows: Vec<usize> = (0..found.on.len().min(found.off.len()))
        .filter(|&i| cruising(&found.on[i]) && cruising(&found.off[i]))
        .collect();
    let run =
        rows.windows(200).find(|w| w[199] - w[0] == 199).unwrap_or_else(|| panic!("{}: no cruise of 0.2 s", entry.id));
    // Average the hand calculation over exactly the same 100 ms as the torque.
    // The Z bristles relax during this interval even with a stationary setpoint.
    let mean = |f: &dyn Fn(usize) -> f64| run[100..200].iter().map(|&i| f(i)).sum::<f64>() / 100.;
    let (r, ratio, eta) = (
        cfg.f64("geometry.pulley_radius_m").unwrap(),
        cfg.f64("gearbox.ratio").unwrap(),
        cfg.f64("gearbox.efficiency").unwrap(),
    );
    let coulomb = cfg.f64("friction_x.coulomb_n").unwrap();
    let viscous = cfg.f64("friction_x.viscous_n_s_m").unwrap();
    let force = mean(&|i| {
        let on = &found.on[i];
        on[scale] * coulomb * on[speed].signum() + viscous * on[speed]
    });
    // The T-gantry moves X with both motors, each giving half: k_r = r / (2 i).
    let share = 1.0 / machine.motors().len() as f64;
    let held_z =
        found.signals.iter().position(|s| s.id == "axis.z.friction").map_or(0.0, |j| mean(&|i| found.on[i][j]));
    for (k, motor) in machine.motors().iter().enumerate() {
        let (torque, turn) =
            (place(&format!("motor.{}.torque", motor.id)), place(&format!("motor.{}.speed", motor.id)));
        // In cruise the pulley turns with the motor through the positive ratio. It is the
        // transmitted torque that selects the efficiency direction. Shaft drag can make
        // the electromagnetic torque positive even when the load drives the gear back.
        let gear = place(&format!("gearbox.{}.output_torque", motor.id));
        // F_x splits evenly. F_z acts in opposite directions. Add their contribution
        // to the frictionless output load before reflecting each load to the motor.
        // On a horizontal axis the frictionless mean can be essentially zero.
        let baseline = mean(&|i| found.off[i][gear]);
        let added = share * r * (force + [1.0, -1.0][k] * held_z);
        let input = |out: f64, rows: &[Vec<f64>]| {
            let factor = if out * mean(&|i| rows[i][turn]) > 0. { 1. / eta } else { eta };
            out * factor / ratio
        };
        let by_hand = input(baseline + added, &found.on) - input(baseline, &found.off);
        // Allow 2% for the residual belt oscillations and the acceleration during the window.
        let difference = mean(&|i| found.on[i][torque] - found.off[i][torque]);
        println!("{} motor {}: {difference:.4} against {by_hand:.4} N m", entry.id, motor.id);
        assert!(
            (difference - by_hand).abs() < 0.02 * by_hand.abs(),
            "{} motor {} at {} s: {difference} N m against {by_hand} N m (F_x {force} N, F_z {held_z} N)",
            entry.id,
            motor.id,
            found.on[run[150]][0]
        );
        let (peak, rms) = found.difference(torque);
        assert!(peak >= difference.abs() && rms > 0.0 && rms <= peak);
    }
    assert!(compare_effect(entry, &cfg, "no_such_effect").is_err());
}

per_machine!(comparing_friction_on_and_off_gives_the_friction_torque);

/// A run file from before the signal `setpoint_age` (the CLI's `run`: a sample before every 16th or 4th step of
/// 62.5 us) has its tool error against the plan at the sample's time all the same: the age worked out from the run's
/// timing (`charts::setpoint_age_of`, the 1 ms profile cycle from the setpoints' changes) is the recorded one to
/// rounding, and the error with the column left out is the one with it. Taken as held, the setpoint read the
/// T-gantry's error up to a cycle's travel off: over the cycle's first second a peak of 0.446 mm against 0.082 mm.
#[test]
fn a_run_file_without_the_setpoint_age_has_it_from_its_timing() {
    use sim_components::Command;
    use sim_components::charts::{ToolError, setpoint_age_of, tool_error};
    let entry = MACHINES.iter().copied().find(|e| e.config().get("idler.radius_m").is_ok()).unwrap();
    let peak = |e: &ToolError| e.normal.iter().zip(&e.tangential).map(|(n, t)| n.hypot(*t)).fold(0.0, f64::max);
    for every in [16, 4] {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(Command::StartCycle).unwrap();
        let signals = sim.signal_infos();
        let (mut columns, mut sample) = (vec![Vec::new(); signals.len()], Vec::new());
        for step in 0..16_000 {
            if step % every == 0 {
                sim.sample(&mut sample);
                columns.iter_mut().zip(&sample).for_each(|(c, v)| c.push(*v));
            }
            sim.step();
        }
        let at = signals.iter().position(|s| s.id == "setpoint_age").unwrap();
        let held: Vec<&[f64]> = (signals.iter().zip(&columns))
            .filter(|(s, _)| s.id.starts_with("axis.") && s.id.ends_with("_setpoint"))
            .map(|(_, c)| c.as_slice())
            .collect();
        let rebuilt = setpoint_age_of(&columns[0], &held);
        let off = rebuilt.iter().zip(&columns[at]).fold(0f64, |m, (a, b)| m.max((a - b).abs()));
        assert!(off < 1e-12, "every {every}: the age off by {off} s");
        let with = tool_error(&signals, &columns).unwrap();
        let (mut old_signals, mut old_columns) = (signals.clone(), columns.clone());
        old_signals.remove(at);
        old_columns.remove(at);
        let without = tool_error(&old_signals, &old_columns).unwrap();
        let gap = (with.normal.iter().zip(&without.normal)).chain(with.tangential.iter().zip(&without.tangential));
        let gap = gap.fold(0f64, |m, (a, b)| m.max((a - b).abs()));
        println!(
            "every {every}: peak {:.4} mm with the age, {:.4} mm without it",
            peak(&with) * 1e3,
            peak(&without) * 1e3
        );
        assert!(gap < 1e-12, "every {every}: the error without the column off by {gap} m");
    }
}

/// Every rod, link, cable and rope that a shipped config names in its `[[section]]` is drawn with a stress as the machine
/// comes, with no bending effect on, and so are the machines whose beam, links or mast have a section. Where the machine
/// tells the force as a signal, the stress is that force over the section by hand: a cable's own tension over its fibres
/// (its strips in the order of the winches), a rod's over its tube of pi / 4 (20^2 - 16^2) = 113.1 mm2.
#[test]
fn a_shipped_machine_shows_the_stress_in_its_rods() {
    let beside = ["t-gantry", "urdf-arm", "scara", "arm-on-track", "dual-scara", "stacker-crane"];
    let mut rods = 0;
    for entry in MACHINES.iter().copied() {
        let cfg = entry.config();
        let named: Vec<String> = cfg.array("section").map_or(Vec::new(), |list| {
            list.iter().map(|s| s.get("part").unwrap().as_str().unwrap().to_string()).collect()
        });
        if named.is_empty() && !beside.contains(&entry.id) {
            continue;
        }
        let mut sim = Sim::new(entry, &cfg).unwrap();
        // The stacker crane serves its first bay with the fork before it travels.
        let first = match entry.id {
            "stacker-crane" => sim_components::Command::MoveTo(vec![4.0, 0.1, 0.0]),
            _ => sim_components::Command::StartCycle,
        };
        sim.command(first).unwrap();
        let motors: Vec<&str> = sim.machine.motors().iter().map(|m| m.id).collect();
        let told = match entry.id {
            "cable-planar" => Some(("cable", "tension", 2.83e-6)),
            "cable-spatial" => Some(("cable", "tension", 10.1e-6)),
            "hexapod-rotary" => Some(("rod", "force", 113.1e-6)),
            _ => None,
        };
        let mut top: f64 = 0.0;
        for _ in 0..8 {
            (0..(0.1 / sim.dt) as u32).for_each(|_| sim.step());
            let mut scene = Scene::default();
            sim.scene(&mut scene);
            for id in &named {
                let mut of = scene.parts.iter().filter(|p| p.id == id).peekable();
                assert!(of.peek().is_some() && of.all(|p| p.stress.is_some()), "{}: {id}", entry.id);
            }
            let stresses = || scene.parts.iter().filter_map(|p| Some((p.id, p.stress.as_deref()?)));
            let at = |s: &sim_core::scene::Stress| {
                [s.at(0.0, 0.7, 0.7), s.at(0.0, 0.7, -0.7), s.at(1.0, 0.7, 0.7)].into_iter().fold(0.0, f64::max)
            };
            top = stresses().map(|(_, s)| at(s)).fold(top, f64::max);
            if entry.id == "stacker-crane" {
                let foot = stresses().next().unwrap().1.ends[0][2];
                assert!((foot.abs() - signal(&sim, "mast.stress").abs()).abs() < 1.0, "{foot}");
            }
            let Some((of, what, area)) = told else { continue };
            let strips: Vec<f64> = stresses().filter(|(id, _)| *id == of).map(|(_, s)| s.ends[0][0]).collect();
            for (motor, own) in motors.iter().zip(strips.chunks(strips.len() / motors.len())) {
                let by_hand = signal(&sim, &format!("{of}.{motor}.{what}")).abs() / area;
                for shown in own {
                    let off = (shown.abs() - by_hand).abs();
                    assert!(off < 2e-2 * by_hand.max(1e6), "{} {motor}: {shown} {by_hand}", entry.id);
                }
            }
        }
        rods += named.len();
        println!("{}: {:.2} MPa", entry.id, top * 1e-6);
        assert!((1e4..5e8).contains(&top), "{}: {top} Pa", entry.id);
    }
    assert_eq!(rods, 18);
}

/// A direct linear drive's speed is the translator's velocity. Multiplying
/// it by 60/(2 pi) would invent an angular speed and change the plotted number.
#[test]
fn the_linear_report_keeps_force_and_velocity_in_si_units() {
    use sim_components::report::{Block, make};
    let entry = sim_machines::find("mover-track").unwrap();
    let cfg = entry.config();
    let tr = sim_machines::translations("en", entry);
    let report = make(entry, entry.default_config, "", &cfg, &cfg, [false, false], &tr).unwrap();
    let plots: Vec<_> =
        report.blocks.iter().filter_map(|b| if let Block::Plot(p) = b { Some(p) } else { None }).collect();
    let speeds = plots.iter().find(|p| p.y_label == "v [m/s]").unwrap();
    let curve = plots.iter().find(|p| p.y_label == "F [N]" && p.x_label == "v [m/s]").unwrap();
    let fastest = |points: &[[f64; 2]], k: usize| points.iter().map(|p| p[k].abs()).fold(0., f64::max);
    let top = fastest(&speeds.series[0].1, 1);
    assert!(top > 0.);
    assert_eq!(top, curve.series[..4].iter().map(|s| fastest(&s.1, 0)).fold(0., f64::max));
    assert!(plots.iter().all(|p| p.y_label != "M [N m]" && p.y_label != "n [1/min]"));
}
