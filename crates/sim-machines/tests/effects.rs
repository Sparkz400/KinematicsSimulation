//! The effect views on every machine: the parts of the motor torque add up to it, and the energy budget closes.

#[macro_use]
mod per_machine;
mod hand;

use sim_components::analysis::{
    BUDGET_TOLERANCE, CycleLoad, ELECTRICAL_TOLERANCE, analyse_cycle, analyse_cycle_with, bounds, sensitivity, verdicts,
};
use sim_components::{Command, Sim};
use sim_core::{Config, LOSS_PREFIX, MachineEntry, TORQUE_PARTS};
use sim_machines::{MACHINES, find};

/// Every config the effect views are checked on, with a name: the default, the rigid model, the loss-free
/// configs of the standard suite, without and with a shared DC link, every remaining effect on, and the
/// catalogue machine.
fn configs(entry: &MachineEntry) -> Vec<(String, Config)> {
    let edited = |edits: &[&str]| {
        let mut cfg = entry.config();
        for edit in edits {
            cfg.set_text(edit).unwrap();
        }
        cfg
    };
    let mut everything = entry.config();
    // Not the fieldbus jitter: the drives' position setpoint then holds for a cycle and jumps, and the budget's losses,
    // taken once per step, miss 0.12 % of the T-gantry's supply (0.03 % at half the step, so it is the sampling, not a
    // loss left out), beyond its 0.1 %.
    for effect in [
        "idlers",
        "cable_chain",
        "process_force",
        "belt_tooth_stiffness",
        "belt_material_damping",
        "sensor_noise",
        "fieldbus_delay",
        "part_heating",
        "thermal_feedback",
        "belt_tooth_jump",
        "belt_span_vibration",
        "belt_wrap",
    ] {
        if everything.bool(&format!("effects.{effect}")).is_ok() {
            everything.set_text(&format!("effects.{effect} = true")).unwrap();
        }
    }
    let mut out = vec![
        ("default".to_string(), entry.config()),
        (
            "rigid".into(),
            edited(&[&format!(
                "{} = false",
                [
                    "effects.belt_stretch",
                    "effects.joint_elasticity",
                    "effects.cable_stretch",
                    "effects.web_stretch",
                    "effects.rope_stretch"
                ]
                .into_iter()
                .find(|key| entry.config().bool(key).is_ok())
                .unwrap()
            )]),
        ),
        ("no DC link".into(), edited(&["effects.dc_link = false"])),
        ("shared DC link".into(), edited(&["effects.shared_dc_link = true"])),
        ("every effect".into(), everything),
    ];
    out.extend((entry.suite_configs)().into_iter().enumerate().map(|(i, cfg)| (format!("loss-free {i}"), cfg)));
    // Not the SCARA's loss-free elastic configs (2 and 3): with no damping at all its quill on the screw is a 570 Hz mode
    // that the velocity loop's delays drive unstable, a real property of a loop around an undamped mode and not of the
    // integration (0.05 N m s/rad of damping or a quarter of the gain holds it; the default config has 1 N m s/rad).
    // The standard suite checks those configs' energy without the controller. The same for the hexapod's: with its
    // gearboxes' damping at zero the elastic legs' mode runs away under the velocity loops (utilisation 31.6 and 2.8e11
    // on 14 November 2026, 0.076 on the default config with its damping). The tripod's legs alike: utilisation 1.1e11 to
    // 2.0e11 undamped, 0.053 with 0.05 N m s/rad at each coupling (15 November 2026; the default config has 0.3).
    out.retain(|(name, _)| {
        !(["scara", "dual-scara", "hexapod", "tripod"].contains(&entry.id)
            && (name == "loss-free 2" || name == "loss-free 3"))
    });
    // The elastic configs of the two machines whose magnets or coils are glued on keep a share of that bond's shipped damping,
    // for on none at all it is the same undamped mode, which the velocity loops ring up (25 December 2026). The planar
    // motor's took 187 J of copper in place of 0.1 J, and 3 % of the supply went into its integration; with a tenth the
    // budget closes to 3e-9 J of 83 J. The linear motor's, at 1743 Hz, drove the motor into its force limit (utilisation 0.98
    // to 1.02 for 0.43), a limit cycle whose supply moved with the step (40.8, 41.1, 41.0 and 40.9 J at 4, 8, 16 and 32
    // sub-steps); with a tenth still, with half, the least of its [bounds], 35.896, 35.899 and 35.898 J at 4, 8 and 16.
    let share = match entry.id {
        "planar-motor" => 0.1,
        "linear-motor-axis" => 0.5,
        _ => 0.0,
    };
    if share > 0.0 {
        let shipped = entry.config();
        for (_, cfg) in out.iter_mut().filter(|(name, _)| name == "loss-free 2" || name == "loss-free 3") {
            for key in ["gearbox", "gearbox.4", "gearbox.5", "gearbox.6"].map(|g| format!("{g}.damping_nm_s_rad")) {
                if let Ok(damping) = shipped.f64(&key) {
                    cfg.set(&key, toml::Value::Float(share * damping)).unwrap();
                }
            }
        }
    }
    if entry.id == machine_t_gantry::ENTRY.id {
        out.push(("EXCT-30".into(), sim_components::load_config(entry, machine_t_gantry::EXCT_30_CONFIG).unwrap()));
    }
    // A cycle of more than ten moves is cut to its first four: a stacker crane's double cycle takes 35 s, a dozen times over
    // here, and its first four (reach out, lift, take in, travel and hoist together) load every drive as the rest do. Its
    // whole cycle runs in its own verdicts.
    for (_, cfg) in &mut out {
        let moves = cfg.array("cycle.segment").cloned().unwrap_or_default();
        if moves.len() > 10 {
            cfg.set("cycle.segment", toml::Value::Array(moves[..4].to_vec())).unwrap();
        }
    }
    out
}

/// Every config of `configs` of the machine, each cycle analysed on a thread of its own with `edits` on top:
/// (name, its load).
fn analysed(entry: &MachineEntry, edits: &[&str]) -> Vec<(String, CycleLoad)> {
    analysed_where(entry, edits, |_| true)
}

/// `analysed`, of the configs whose name `which` takes.
fn analysed_where(entry: &MachineEntry, edits: &[&str], which: impl Fn(&str) -> bool) -> Vec<(String, CycleLoad)> {
    let runs: Vec<(String, Config)> = configs(entry)
        .into_iter()
        .map(|(name, cfg)| (format!("{} {name}", entry.id), with(&cfg, edits)))
        .filter(|(name, _)| which(name))
        .collect();
    std::thread::scope(|scope| {
        let workers: Vec<_> = runs
            .iter()
            .map(|(name, cfg)| {
                scope.spawn(move || (name.clone(), analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap()))
            })
            .collect();
        workers.into_iter().map(|w| w.join().unwrap()).collect()
    })
}

/// `check` on every config of `configs` of the machine, each on a thread of its own: (config name, config).
fn on_every_config(entry: &MachineEntry, check: impl Fn(&str, Config) + Sync) {
    let check = &check;
    std::thread::scope(|scope| {
        let workers: Vec<_> =
            configs(entry).into_iter().map(|(name, cfg)| scope.spawn(move || check(&name, cfg))).collect();
        workers.into_iter().for_each(|w| w.join().unwrap());
    });
}

/// `cfg` analysed from cold (effects.thermal_warm_start off; a config without the key starts cold anyway).
fn cold(cfg: &Config) -> Config {
    if cfg.get("effects.thermal_warm_start").is_err() {
        cfg.clone()
    } else {
        with(cfg, &["effects.thermal_warm_start = false"])
    }
}

/// The supply equals the copper loss, the resistor, each loss of the machine and what the stores hold more at the end
/// of the pass, to within `BUDGET_TOLERANCE` of the supply (0.1 %), on every config, the loss-free ones included.
/// Measured: at most 0.03 % (T-gantry loss-free elastic), 0.009 % on the default configs.
///
/// The electrical side is checked on its own, not closed by a remainder: supply = copper + resistor + Δ windings +
/// Δ capacitors + the work of the torques on the shafts, to within `ELECTRICAL_TOLERANCE` (1e-6) of the supply.
/// The current is integrated with the mechanics, so what is left is the integration's error: measured at most 3.2e-7
/// (single axis, loss-free, inclined), 1e-12 on the default configs.
fn the_energy_budget_closes_on_every_machine_and_config(entry: &MachineEntry) {
    let results = analysed(entry, &[]);
    for (name, load) in &results {
        let budget = load.budget.as_ref().expect("every machine reports its losses");
        for row in &budget.rows {
            println!("{name}: {} {:.6} J", row.id, row.energy);
        }
        let (supply, unaccounted, electrical) = (budget.supply, budget.unaccounted(), budget.electrical_unaccounted());
        println!(
            "{name}: supply {supply:.6} J, not accounted for {unaccounted:.3e} J ({:.4} %), electrical side {electrical:.3e} J ({:.2e})",
            100.0 * unaccounted / supply,
            electrical / supply
        );
    }
    for (name, load) in results {
        let budget = load.budget.unwrap();
        let (supply, unaccounted, electrical) = (budget.supply, budget.unaccounted(), budget.electrical_unaccounted());
        assert!(
            supply > 0.0 && unaccounted.abs() < BUDGET_TOLERANCE * supply,
            "{name}: {unaccounted} J of {supply} J not accounted for"
        );
        assert!(
            electrical.abs() < ELECTRICAL_TOLERANCE * supply,
            "{name}: the electrical side is off by {electrical} J of {supply} J"
        );
        // The line module (or rectifier) loses its share of what it draws either way, but feeds nothing back.
        assert!(
            !budget.rows.iter().any(|r| r.id == "mains"),
            "{name}: nothing fed back without the regenerative supply"
        );
    }
}

per_machine!(the_energy_budget_closes_on_every_machine_and_config);

/// With the gearboxes' mesh friction (effects.gearbox_mesh_friction) on every machine that has a gearbox, also where
/// its shipped config leaves it off: the friction's work and its bristle's store go into the gearbox's loss row and the
/// energy, and the budget of a pass closes as without it. (The standard suite cannot tell: it drives the machine without
/// `after_step`, so the friction's anchor never commits and the gearbox keeps its faded efficiency there.) The belt
/// axes among them: since the friction is booked as its whole power the single axis leaves under 1e-6 of its pass
/// unaccounted and the T-gantry 4e-6, as without the friction (it had missed 0.163 % under the earlier bookkeeping).
#[test]
fn the_energy_budget_closes_with_the_mesh_friction_on_every_gearbox() {
    std::thread::scope(|scope| {
        for entry in MACHINES.iter().copied().filter(|e| e.config().get("gearbox.efficiency").is_ok()) {
            std::thread::Builder::new()
                .name(entry.id.into())
                .spawn_scoped(scope, move || {
                    let mut table: toml::Table = entry.default_config.parse().unwrap();
                    let effects = table["effects"].as_table_mut().unwrap();
                    effects.insert("gearbox_mesh_friction".into(), toml::Value::Boolean(true));
                    let cfg = Config::parse(&toml::to_string(&table).unwrap()).unwrap();
                    let budget = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap().budget.unwrap();
                    let (supply, unaccounted) = (budget.supply, budget.unaccounted());
                    assert!(
                        supply > 0.0 && unaccounted.abs() < BUDGET_TOLERANCE * supply,
                        "{}: {unaccounted} J of {supply} J not accounted for",
                        entry.id
                    );
                })
                .unwrap();
        }
    });
}

/// The regenerative supply against a hand calculation on every config. A DC link of its own is held at the bus level
/// from both sides: below it the rectifier draws, above it the line module feeds back. So in every step the line module
/// takes what the motor feeds back and the rectifier gives what it draws: fed back to the mains is the efficiency times
/// the energy the motor regenerated (`MotorLoad::energy_regenerated`), drawn from the line the energy the motor drew
/// (`energy_in`) over the efficiency, lost in the line module the rest of both, and the braking resistor burns nothing.
/// With the efficiency of 0.98: 2 % of what is fed back and 1 / 0.98 - 1 = 2.04 % of what is drawn. A shared link nets
/// the drives first, so it feeds back no more than that. The budget closes, its electrical side to `ELECTRICAL_TOLERANCE`; the
/// two line module checks judge the mean and the highest power through it.
fn the_regenerative_supply_feeds_back_what_the_motors_regenerate(entry: &MachineEntry) {
    // From cold: the line module's share is judged here, nothing thermal; the budget of a warm start closes in
    // `the_energy_budget_closes_on_every_machine_and_config`, and the warm start would run each cycle once more.
    // A link is shared where its config shares it: in "shared DC link", and in every config of a machine that ships one.
    let shared: Vec<String> = configs(entry)
        .into_iter()
        .filter(|(_, c)| c.bool("effects.shared_dc_link").unwrap_or(false))
        .map(|(n, _)| format!("{} {n}", entry.id))
        .collect();
    for (name, load) in analysed(entry, &["effects.regenerative_supply = true", "effects.thermal_warm_start = false"])
        .into_iter()
        .filter(|(name, _)| !name.contains("no DC link"))
    {
        let budget = load.budget.as_ref().unwrap();
        let row = |id: &str| budget.rows.iter().find(|r| r.id == id).unwrap().energy;
        let (mains, line, resistor) = (row("mains"), row("line_module"), row("resistor"));
        let efficiency = 0.98;
        let regenerated: f64 = load.motors.iter().map(|m| m.energy_regenerated).sum();
        if shared.contains(&name) {
            // Nothing at all where the drives that hold a floating mover up take more than the others brake with: a planar
            // motor of 1.13 kg stands on 11.1 N, some 25 W in its coils, and brakes with a few watts.
            let copper: f64 = budget.rows.iter().filter(|r| r.id.starts_with("copper.")).map(|r| r.energy).sum();
            let braking: f64 = load.motors.iter().map(|m| m.peak_regenerated_power).sum();
            assert!(
                mains <= efficiency * regenerated + 1e-9 && (mains > 0.0 || braking < copper / load.duration),
                "{name}: {mains} J fed back of {regenerated} J, at most {braking} W beside {copper} J in the windings"
            );
        } else {
            // The budget starts a step later than the motors' figures (see `analyse_cycle`): to what one step at the line
            // module's highest power can make.
            let (drawn, step): (f64, f64) = (
                load.motors.iter().map(|m| m.energy_in).sum(),
                load.motors.iter().map(|m| 62.5e-6 * m.peak_line_module_power).sum::<f64>() + 1e-9,
            );
            assert!(
                (mains - efficiency * regenerated).abs() < step
                    && (line - (1.0 - efficiency) * regenerated - (1.0 / efficiency - 1.0) * drawn).abs() < step,
                "{name}: {mains} J and {line} J of {regenerated} J regenerated and {drawn} J drawn"
            );
            assert!(
                (budget.supply - drawn / efficiency).abs() < step,
                "{name}: {} J drawn, the motors drew {drawn} J",
                budget.supply
            );
            for m in &load.motors {
                assert!(
                    (m.mains_energy - efficiency * m.energy_regenerated).abs() < 1e-9 * m.energy_regenerated.max(1.0)
                        && (m.line_module_energy - m.energy_in - m.energy_regenerated).abs()
                            < 1e-9 * m.line_module_energy,
                    "{name}: {m:?}"
                );
            }
        }
        let bus = load.motors.iter().map(|m| m.peak_dc_link_voltage).fold(0.0, f64::max);
        println!(
            "{name}: fed back {mains:.4} J of {regenerated:.4} J regenerated, line module {line:.4} J, resistor {resistor} J, highest DC link {bus:.3} V"
        );
        assert!(
            resistor == 0.0 && load.motors.iter().all(|m| m.resistor_energy == 0.0),
            "{name}: the resistor burned {resistor} J"
        );
        assert!(
            budget.unaccounted().abs() < BUDGET_TOLERANCE * budget.supply
                && budget.electrical_unaccounted().abs() < ELECTRICAL_TOLERANCE * budget.supply,
            "{name}: {budget:?}"
        );
    }
}

per_machine!(the_regenerative_supply_feeds_back_what_the_motors_regenerate);

/// Step-size convergence of the supply: the cycle with twice the integrator's sub-steps (`sim.substeps`, all taken:
/// `sim.step_tolerance` 0; the base step
/// and so the controller unchanged) draws the same energy to within 0.5 %, on every config, the loss-free ones
/// included. Measured: at most 0.06 % (single axis, loss-free elastic, level: 0.4687 J against 0.4684 J).
///
/// Left out, and named here so that it shows: a cycle in which a drive ran into its torque limit (utilisation above
/// 1), where the loop no longer controls the motion and the run is a limit cycle that the integration step moves. Since
/// the default velocity gains were lowered for margin no config does (the single axis's loss-free elastic config,
/// level, did at 0.08: 70.5 J at 4 sub-steps, 73.8 J at 8, peak 3.9 N m).
///
/// Compared with 16 sub-steps instead of 8: the single axis's loss-free elastic config, inclined. Nothing damps it and
/// its gearbox knocks through the backlash, so one run can take another path: 20.925, 20.804, 20.924 and 20.925 J at 4,
/// 8, 16 and 32 sub-steps; the run at 8 alone is off.
fn the_supply_converges_with_the_integration_step_on_every_config(entry: &MachineEntry) {
    // From cold: the warm start would run each cycle once more and change nothing the step does. At 16 sub-steps only
    // the config compared there: run on every config, they took more than those at 4 and 8 together.
    let (cold, fixed) = ("effects.thermal_warm_start = false", "sim.step_tolerance = 0.0");
    let chaotic = "single-axis loss-free 3";
    let coarse = analysed(entry, &["sim.substeps = 4", cold, fixed]);
    let fine = analysed(entry, &["sim.substeps = 8", cold, fixed]);
    let finer = analysed_where(entry, &["sim.substeps = 16", cold, fixed], |name| name == chaotic);
    assert_eq!(finer.len(), usize::from(entry.id == "single-axis"));
    let mut saturated = Vec::new();
    for ((name, a), (_, b)) in coarse.iter().zip(&fine) {
        let b = if name == chaotic { &finer[0].1 } else { b };
        let (sa, sb) = (a.budget.as_ref().unwrap().supply, b.budget.as_ref().unwrap().supply);
        let utilisation = a.motors.iter().chain(&b.motors).map(|m| m.utilisation).fold(0.0, f64::max);
        println!(
            "{name}: supply {sa:.4} J at 4 sub-steps, {sb:.4} J at 8 or 16 ({:+.3} %), utilisation {utilisation:.3}",
            100.0 * (sb / sa - 1.0)
        );
        if utilisation >= 1.0 {
            saturated.push(name.clone());
        } else {
            assert!((sa - sb).abs() < 5e-3 * sb, "{name}: {sa} J at 4 sub-steps, {sb} J at 8 or 16");
        }
    }
    assert!(saturated.is_empty(), "{saturated:?}");
}

per_machine!(the_supply_converges_with_the_integration_step_on_every_config);

/// At every step of a cycle the four parts of each motor's torque add up to the motor torque, to rounding: the
/// rest is defined as what the other three leave.
fn the_torque_parts_add_up_to_the_motor_torque(entry: &MachineEntry) {
    on_every_config(entry, |name, cfg| {
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let parts: Vec<Vec<usize>> = sim
            .machine
            .motors()
            .iter()
            .map(|m| {
                TORQUE_PARTS.iter().map(|p| sim.signal_index(&format!("motor.{}.torque_{p}", m.id)).unwrap()).collect()
            })
            .collect();
        let torques: Vec<usize> =
            sim.machine.motors().iter().map(|m| sim.signal_index(&format!("motor.{}.torque", m.id)).unwrap()).collect();
        sim.command(Command::StartCycle).unwrap();
        let mut sample = Vec::new();
        for _ in 0..200 {
            sim.run(0.005, |_| {});
            sim.sample(&mut sample);
            for (places, &torque) in parts.iter().zip(&torques) {
                let sum: f64 = places.iter().map(|&i| sample[i]).sum();
                assert!(
                    (sum - sample[torque]).abs() < 1e-9 * sample[torque].abs().max(1.0),
                    "{} {name}: parts {sum} N m, torque {} N m",
                    entry.id,
                    sample[torque]
                );
            }
        }
    });
}

per_machine!(the_torque_parts_add_up_to_the_motor_torque);

fn with(cfg: &Config, edits: &[&str]) -> Config {
    let mut cfg = cfg.clone();
    for edit in edits {
        cfg.set_text(edit).unwrap();
    }
    cfg
}

/// A gearbox of ratio 1 is the coupling of a direct drive (the EXCT-30's `[gearbox]` table): there is no gearbox to
/// warm, and the loss of `power.gearbox_*` is named as the coupling's damping. A machine with a gearbox has its
/// gearboxes among the parts that warm, with the gearbox loss.
#[test]
fn a_direct_drive_has_no_gearbox_that_warms() {
    // Every gearbox of a config by its ratio: `gearbox.ratio`, a gearbox of one axis in a table of its own (a
    // `<axis>_gearbox` table such as a turning tool's), and one motor's own (`gearbox.<motor>.ratio`). Direct is all of
    // them at ratio 1.
    let ratios = |cfg: &Config| {
        cfg.leaves()
            .into_iter()
            .map(|(key, _)| key)
            .filter(|key| key.ends_with("gearbox.ratio") || key.starts_with("gearbox.") && key.ends_with(".ratio"))
            .collect::<Vec<_>>()
    };
    for entry in MACHINES {
        let mut direct_drive = ratios(&entry.config()).iter().map(|key| format!("{key} = 1.0")).collect::<Vec<_>>();
        // A gearbox named for one motor would bring its ratio back.
        let named = entry.config().leaves().into_iter().map(|(key, _)| key);
        let named = named.filter(|key| key.starts_with("parts.") && key.ends_with(".gearbox"));
        direct_drive.extend(named.map(|key| format!("{key} = \"\"")));
        let direct_drive = with(&entry.config(), &direct_drive.iter().map(String::as_str).collect::<Vec<_>>());
        for (name, cfg) in configs(entry).into_iter().chain([("ratio 1".to_string(), direct_drive)]) {
            let machine = (entry.build)(&cfg).unwrap();
            // An arm has its ratios per joint (`arm.gear_ratios`), and a SCARA's quill sits on its screw through a
            // coupling: each joint's gearbox warms and is named as such, each coupling neither.
            let direct =
                ratios(&cfg).iter().all(|key| cfg.f64(key).unwrap() == 1.0) && cfg.get("arm.gear_ratios").is_err();
            let gearboxes = machine.thermal_parts().iter().filter(|p| p.kind == "gearbox").count();
            let losses: Vec<_> = machine
                .signal_infos()
                .into_iter()
                .filter(|s| s.id.starts_with(&format!("{LOSS_PREFIX}gearbox")))
                .collect();
            let geared = losses.iter().filter(|s| s.quantity_key == "quantity-gearbox-loss-power").count();
            assert!(
                losses.len() == machine.motors().len()
                    && losses.iter().all(|s| s.quantity_key == "quantity-gearbox-loss-power"
                        || s.quantity_key == "quantity-coupling-loss-power"),
                "{} {name}: {losses:?}",
                entry.id
            );
            assert_eq!(gearboxes, geared, "{} {name}", entry.id);
            assert!(if direct { geared == 0 } else { geared > 0 }, "{} {name}: {geared} gearboxes", entry.id);
        }
    }
}

/// With effects.part_heating a part settles where its thermal resistance times its mean loss over the measured pass
/// puts it: R_th times its row of the energy budget over the cycle's duration. "gearbox-thermal" and "guide-thermal"
/// judge the hottest of each kind against `thermal.<kind>_max_rise_k`. Without the effect neither is judged.
fn the_part_thermal_verdicts_judge_where_the_parts_settle(entry: &MachineEntry) {
    on_every_config(entry, |name, cfg| {
        // The temperature feedback warms the parts too, so both are off here. From cold: with no part warming, no part
        // rise and no part's verdict can come up whatever the windings start at.
        let off = analyse_cycle_with(
            &mut Sim::new(
                entry,
                &cold(&with(&cfg, &["effects.part_heating = false", "effects.thermal_feedback = false"])),
            )
            .unwrap(),
            false,
        )
        .unwrap();
        let judged = verdicts(&cfg, &off).unwrap();
        assert!(
            off.part_rises.is_empty()
                && !judged.iter().any(|v| v.check.ends_with("-thermal") && v.check != "motor-thermal"),
            "{} {name}",
            entry.id
        );

        // From cold too: what is judged here, a settled rise as the mean loss times the resistance, holds whatever rises a
        // pass started at, and the warm start would run each cycle once or twice more.
        let cfg = cold(&with(&cfg, &["effects.part_heating = true"]));
        let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        let budget = load.budget.as_ref().unwrap();
        assert_eq!(load.part_rises.len(), (entry.build)(&cfg).unwrap().thermal_parts().len());
        for (part, rise) in &load.part_rises {
            let lost = budget.rows.iter().find(|r| r.id == format!("{LOSS_PREFIX}{}", part.id)).unwrap().energy;
            let resistance = (entry.build)(&cfg)
                .unwrap()
                .thermal_values(part.id)
                .map_or_else(|| cfg.f64(&format!("thermal.{}_resistance_k_w", part.kind)).unwrap(), |own| own.0);
            let by_hand = resistance * lost / load.duration;
            assert!(
                (rise - by_hand).abs() <= 1e-12 * by_hand.abs(),
                "{} {name} {}: {rise} K against {by_hand} K",
                entry.id,
                part.id
            );
        }
        let judged = verdicts(&cfg, &load).unwrap();
        for (kind, check) in [("gearbox", "gearbox-thermal"), ("guide", "guide-thermal")] {
            let hottest =
                load.part_rises.iter().filter(|(p, _)| p.kind == kind).map(|(_, rise)| *rise).reduce(f64::max);
            let verdict = judged.iter().find(|v| v.check == check);
            assert_eq!(verdict.map(|v| v.value), hottest, "{} {name} {check}", entry.id);
            if let Some(v) = verdict {
                assert!(
                    v.limit == cfg.f64(&format!("thermal.{kind}_max_rise_k")).unwrap() && v.ok == (v.value <= v.limit),
                    "{} {name}: {v:?}",
                    entry.id
                );
            }
        }
    });
}

per_machine!(the_part_thermal_verdicts_judge_where_the_parts_settle);

/// What the costly effect signals were split out for changes no number: the cheap loss powers are the `power.*`
/// signals, and a cycle analysed without the effect views has every figure and verdict of the full one.
fn the_cheap_signals_and_the_lean_analysis_change_no_number(entry: &MachineEntry) {
    let same = |a: &CycleLoad, b: &CycleLoad| {
        let motors = a.motors.iter().zip(&b.motors).all(|(a, b)| {
            (
                a.peak_torque,
                a.rms_torque,
                a.cubic_mean_torque,
                a.utilisation,
                a.winding_rise,
                a.energy_in,
                a.peak_dc_link_voltage,
                a.gearbox_torque,
            ) == (
                b.peak_torque,
                b.rms_torque,
                b.cubic_mean_torque,
                b.utilisation,
                b.winding_rise,
                b.energy_in,
                b.peak_dc_link_voltage,
                b.gearbox_torque,
            )
        });
        motors
            && (
                a.duration,
                a.belt_tension,
                a.belt_slack_time,
                a.radial_load_peak,
                a.guide_load,
                a.path_error_peak,
                a.dwell_error_peak,
            ) == (
                b.duration,
                b.belt_tension,
                b.belt_slack_time,
                b.radial_load_peak,
                b.guide_load,
                b.path_error_peak,
                b.dwell_error_peak,
            )
            && a.part_rises == b.part_rises
    };
    on_every_config(entry, |name, cfg| {
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let losses: Vec<usize> = sim
            .machine
            .signal_infos()
            .iter()
            .enumerate()
            .filter(|(_, s)| s.id.starts_with(LOSS_PREFIX))
            .map(|(i, _)| i)
            .collect();
        sim.command(Command::StartCycle).unwrap();
        let (mut all, mut cheap) = (Vec::new(), Vec::new());
        for _ in 0..100 {
            sim.run(0.01, |_| {});
            all.clear();
            cheap.clear();
            sim.machine.signals(&sim.state, &sim.torque, &mut all);
            sim.machine.loss_powers(&sim.state, &sim.torque, &mut cheap);
            assert_eq!(cheap, losses.iter().map(|&i| all[i]).collect::<Vec<_>>(), "{} {name}", entry.id);
        }
        // From cold: a warm pass runs the same steps from the rises the pass before settled at, which the two analyses
        // would share as they share every other figure, so it adds no case to compare.
        let cfg = cold(&with(&cfg, &["effects.part_heating = true"]));
        let (full, lean) = (
            analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap(),
            analyse_cycle_with(&mut Sim::new(entry, &cfg).unwrap(), false).unwrap(),
        );
        assert!(
            same(&full, &lean) && lean.budget.is_none() && lean.motors.iter().all(|m| m.torque_parts.is_none()),
            "{} {name}",
            entry.id
        );
        assert_eq!(verdicts(&cfg, &full).unwrap(), verdicts(&cfg, &lean).unwrap(), "{} {name}", entry.id);
    });
}

per_machine!(the_cheap_signals_and_the_lean_analysis_change_no_number);

/// The idlers', the cable chain's, the process's and the belt's own values are read by their effects alone: with those off
/// ten times each gives the same verdicts to the last digit and no bound, with one on it has its bound back.
#[test]
fn the_values_of_effects_that_are_off_change_no_verdict() {
    let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let gantry = sim_machines::load_file(&folder.join("h-bot.toml")).unwrap();
    for entry in [find("single-axis").unwrap(), find("t-gantry").unwrap(), gantry] {
        let cfg = entry.config();
        let mut other = cfg.clone();
        let mut set = 0;
        for (start, effect) in [
            ("idler.friction_nm", "idlers"),
            ("idler.inertia_kgm2", "idlers"),
            ("cable_chain.drag_n", "cable_chain"),
            ("cable_chain.mass_kg_m", "cable_chain"),
            ("belt.tooth_mesh_stiffness_n_m", "belt_tooth_stiffness"),
            ("belt.damping_time_s", "belt_material_damping"),
        ] {
            let Ok(value) = cfg.f64(start) else { continue };
            assert!(!cfg.bool(&format!("effects.{effect}")).unwrap(), "{} {effect}", entry.id);
            other.set_text(&format!("{start} = {:?}", 10.0 * value.max(1e-4))).unwrap();
            let bounded = |cfg: &Config| bounds(cfg).unwrap().iter().any(|(p, ..)| p == start);
            assert!(!bounded(&cfg), "{} {start}", entry.id);
            let on = with(&cfg, &[&format!("effects.{effect} = true")]);
            assert_eq!(bounded(&on), cfg.get(&format!("bounds.{start}")).is_ok(), "{} {start}", entry.id);
            set += 1;
        }
        assert!(set >= 4, "{}: {set}", entry.id);
        let judged = |cfg: &Config| {
            let rows = verdicts(cfg, &analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap()).unwrap();
            rows.iter().map(|v| (v.check, v.value, v.limit)).collect::<Vec<_>>()
        };
        assert!(judged(&cfg) == judged(&other), "{}", entry.id);
    }
}

/// The `[thermal]` values change nothing while effects.part_heating is off, so they get no runs then: no bounds for
/// the bands and no rows in the sensitivity. With the effect on they have their bounds. The same for the line module's
/// efficiency and the regenerative supply; the DC link's discharge time gets no runs at all.
#[test]
fn the_bounds_of_an_effect_that_is_off_get_no_runs() {
    for entry in MACHINES {
        let cfg = entry.config();
        assert!(!cfg.bool("effects.part_heating").unwrap());
        let thermal =
            |cfg: &Config| bounds(cfg).unwrap().into_iter().filter(|(path, ..)| path.starts_with("thermal.")).count();
        assert_eq!(thermal(&cfg), 0, "{}", entry.id);
        // A resistance and a time constant for each kind of part the machine has that warms (gearbox, guide), but those whose
        // values the machine works out from the part's size (`Machine::thermal_values`: the linear delta's belts).
        let machine = (entry.build)(&cfg).unwrap();
        let kinds = machine
            .thermal_parts()
            .iter()
            .filter(|p| machine.thermal_values(p.id).is_none())
            .map(|p| p.kind)
            .collect::<std::collections::BTreeSet<_>>()
            .len();
        assert_eq!(thermal(&with(&cfg, &["effects.part_heating = true"])), 2 * kinds, "{}", entry.id);
        let (_, rows) = sensitivity(entry, &cfg, &["thermal.gearbox_resistance_k_w".to_string()], 0.2).unwrap();
        assert!(rows.is_empty(), "{}", entry.id);
        // The line module's efficiency wherever the DC link is simulated (it loses its share of what it draws too, not
        // only of what it feeds back); the DC link's discharge, which acts only while the drives are disabled, never.
        let named = |cfg: &Config, path: &str| bounds(cfg).unwrap().iter().any(|(p, ..)| p == path);
        let regenerative = with(&cfg, &["effects.regenerative_supply = true"]);
        let linked = with(&cfg, &["effects.dc_link = true"]);
        assert!(
            !named(&with(&cfg, &["effects.dc_link = false"]), "ratings.line_module_efficiency")
                && named(&linked, "ratings.line_module_efficiency"),
            "{}",
            entry.id
        );
        assert!(
            !named(&regenerative, "ratings.dc_link_discharge_time_constant_s")
                && cfg.f64s("bounds.ratings.dc_link_discharge_time_constant_s").is_ok(),
            "{}",
            entry.id
        );
        // The temperature feedback's values only with it, and with it the [thermal] values, as it warms the parts; the
        // tooth jump factor only with the jumps.
        let feedback = with(&cfg, &["effects.thermal_feedback = true"]);
        let starting =
            |cfg: &Config, start: &str| bounds(cfg).unwrap().iter().filter(|(p, ..)| p.starts_with(start)).count();
        let feedback_bounds = cfg.get("bounds.thermal_feedback").ok().and_then(|t| t.as_table()).map_or(0, |t| t.len());
        assert_eq!(
            (starting(&cfg, "thermal_feedback."), starting(&feedback, "thermal_feedback."), thermal(&feedback)),
            (0, feedback_bounds, 2 * kinds),
            "{}",
            entry.id
        );
        assert!(feedback_bounds >= 3, "{}", entry.id);
        // A machine without a belt has no tooth jump.
        if cfg.bool("effects.belt_tooth_jump").is_ok() {
            assert!(
                !named(&cfg, "belt.tooth_jump_factor")
                    && named(&with(&cfg, &["effects.belt_tooth_jump = true"]), "belt.tooth_jump_factor"),
                "{}",
                entry.id
            );
        }
    }
}

/// effects.iron_loss's drag (`DriveParams::iron_drag_rated`) on the single axis: a printed rated torque of 1.1 N m at
/// the rated 2.822 A leaves k_t I_N (1 - s (I_N / I_max)^2) - M_N - friction = 1.25745 - 1.1 - 0.05140 = 0.10605 N m at
/// 314 rad/s. The pass's budget closes with it as without (its power in the `emf` row, which is then positive), and
/// on the loss-free level config with the holding brake off a rotor coasting with its drive disabled loses to the drag
/// exactly the work the drive books, 0.15745 N m there without the motor friction.
#[test]
fn the_iron_drag_closes_the_budget_enabled_and_coasting_disabled() {
    let entry = &machine_single_axis::ENTRY;
    let drag = ["motor.stall_current_a = 3.2", "drive.rated_torque_nm = 1.1"];
    let cfg = with(&hand::config(entry), &drag);
    let p = sim_components::drive::DriveParams::from_config(&cfg, 62.5e-6, 125e-6).unwrap();
    assert!((p.iron_drag_rated - 0.10605).abs() < 1e-5, "{} N m", p.iron_drag_rated);
    let budget = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap().budget.unwrap();
    let emf: f64 = budget.rows.iter().filter(|r| r.id.starts_with("emf.")).map(|r| r.energy).sum();
    let (supply, unaccounted, electrical) = (budget.supply, budget.unaccounted(), budget.electrical_unaccounted());
    println!("supply {supply} J, emf {emf} J, unaccounted {unaccounted:e} J, electrical {electrical:e} J");
    assert!(
        emf > 0.0 && unaccounted.abs() < BUDGET_TOLERANCE * supply && electrical.abs() < ELECTRICAL_TOLERANCE * supply
    );
    // Coasting with the drive disabled: the machine's energy falls by what the drive books as the drag's work.
    let free = (entry.suite_configs)().remove(0);
    let free = with(&free, &[&["effects.iron_loss = true", "effects.holding_brake = false"][..], &drag[..]].concat());
    let mut sim = Sim::new(entry, &free).unwrap();
    sim.command(Command::MoveTo(vec![sim.control.planned_pos()[0] + 0.5])).unwrap();
    sim.run(0.2, |_| {});
    sim.command(Command::Disable).unwrap();
    sim.step();
    let before = sim.machine.energy(&sim.state);
    let (mut booked, mut start_speed) = (0.0, 0.0);
    for _ in 0..8000 {
        let (mut angle, mut speed) = ([0.0], [0.0]);
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        let speed = speed[0];
        sim.step();
        let d = &sim.control.drives[0];
        booked += d.shaft_power * sim.dt;
        // What the step start's speed alone would have booked.
        start_speed -= sim.control.drive_params_of(0).iron_drag(speed) * speed * sim.dt;
    }
    let lost = sim.machine.energy(&sim.state) - before;
    println!("lost {lost} J, booked {booked} J, by the step start's speed {start_speed} J");
    assert!(booked < 0.0 && (lost - booked).abs() < 1e-6 * booked.abs(), "{lost} J against {booked} J");
}

/// drive.overmodulation: the six-step wave's fundamental over the sinusoidal limit, by the bridge. The single axis's
/// servo on a three-phase bridge: 2 sqrt 3 / pi = 1.10266 (six-step's 2 U / pi over space vector's U / sqrt 3); the
/// stepper axis's two H-bridges: 4 / pi = 1.27324 (a square wave of height U over a sine of amplitude U). Off: 1.
#[test]
fn overmodulation_takes_the_six_step_fundamental_of_the_bridge() {
    use sim_components::drive::{DriveParams, WINDING_PER_DC_LINK};
    let gain = |cfg: &Config| {
        let p = DriveParams::from_config(cfg, 62.5e-6, 125e-6).unwrap();
        assert!((p.max_voltage - WINDING_PER_DC_LINK * p.fundamental_gain * p.bus_voltage).abs() < 1e-9);
        p.fundamental_gain
    };
    let servo = machine_single_axis::ENTRY.config();
    let stepper = sim_machines::load_file(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/stepper-axis.toml"),
    )
    .unwrap_or_else(|e| panic!("{e}"))
    .config();
    let on = ["drive.overmodulation = true"];
    assert_eq!((gain(&servo), gain(&stepper)), (1.0, 1.0));
    assert!((gain(&with(&servo, &on)) - 1.102_657_790_8).abs() < 1e-9);
    assert!((gain(&with(&stepper, &on)) - 4.0 / std::f64::consts::PI).abs() < 1e-15);
}

/// A switch that a machine's config has with the others of its crate but that the machine does not model is refused
/// switched on (`error-effect-not-modelled`), not silently without effect; where the machine models it, not for that
/// reason. The table's twist is the indexers', the follower's lift-off the disc cam's, the links' bending (and its
/// reaction) the joint kit's arms'. Refused: on the five other crank-cam machines all four, on the disc cam and the two
/// indexers the three others, on the mover track and the joint kit's three slides and table the two of the links.
#[test]
fn a_switch_the_machine_does_not_model_is_refused_switched_on() {
    let arms: &[&str] = &["urdf-arm", "scara", "palletiser", "arm-on-track"];
    let modelled: [(&str, &[&str]); 4] = [
        ("table_twist", &["geneva-drive", "cam-indexer"]),
        ("follower_lift_off", &["disc-cam"]),
        ("link_bending", arms),
        ("link_bending_reaction", arms),
    ];
    let mut refused = 0;
    for entry in MACHINES.iter().copied() {
        for (effect, models) in modelled {
            let key = format!("effects.{effect}");
            let Ok(on) = entry.config().bool(&key) else { continue };
            assert!(!on, "{} ships {key} on", entry.id);
            let error = (entry.build)(&with(&entry.config(), &[&format!("{key} = true")])).err();
            let ours = error.as_ref().is_some_and(|e| e.key() == "error-effect-not-modelled" && e.detail() == key);
            assert_eq!(
                ours,
                !models.contains(&entry.id),
                "{} {key}: {:?}",
                entry.id,
                error.map(|e| e.detail().to_string())
            );
            refused += usize::from(ours);
        }
    }
    assert_eq!(refused, 5 * 4 + 3 * 3 + 2 + 8 * 2);
}

/// The cycle optimiser's second input shaper on the crane (`second_shaper_frequency`) is a swing the shaper acts on
/// (`Machine::sway_modes`), not the load's bounce on its rope, which the mode list has as its second mode without the
/// hook block (8.30 Hz at the start pose, z = 3 m). With the hook block it is the double pendulum's upper swing (2.55
/// Hz there); without it there is one swing alone, at the first shaper's frequency, and no second shaper to try. A
/// shaper that follows the pose takes the same list for its second mode (`Controller::shaper_halves`).
#[test]
fn the_cranes_second_shaper_is_its_upper_swing_not_the_bounce() {
    let entry = sim_machines::find("overhead-crane").unwrap();
    let pose = entry.config().f64s("start.pose").unwrap();
    for hook in [false, true] {
        let cfg = with(&entry.config(), &[&format!("effects.hook_block = {hook}")]);
        let m = (entry.build)(&cfg).unwrap();
        let second = sim_components::analysis::second_shaper_frequency(m.as_ref(), &pose, &cfg).unwrap();
        let (modes, sways) = (m.modes(&pose), m.sway_modes(&pose));
        if hook {
            assert!(sways.len() == 2 && (sways[1].hz - 2.55).abs() < 0.01, "{sways:?}");
            assert_eq!(second, Some(sways[1].hz));
        } else {
            assert!((modes[1].hz - 8.30).abs() < 0.01 && sways.len() == 1, "{modes:?} {sways:?}");
            assert_eq!(second, None, "{modes:?}");
        }
    }
}

/// Also exercise the actual drive tuning, including the independent filter.
#[test]
fn the_current_tool_turn_does_not_hammer_at_its_cycle_poses() {
    let entry = sim_machines::find("parallel-scara").unwrap();
    let mut cfg = entry.config();
    for friction in [true, false] {
        if !friction {
            for key in ["joint_friction", "motor_friction", "gearbox_drag", "motor_stiction", "iron_loss"] {
                cfg.set_text(&format!("effects.{key} = false")).unwrap();
            }
        }
        assert_eq!(sim_components::analysis::backlash_hammering(entry, &cfg, 3).unwrap(), None);
    }
}

/// The margin across a gearbox's play (`play_margin`) on the five-bar's tool turn, whose loop hammers across its 1 arcmin
/// play at 0.08 N m s/rad: there it reads -3.99 dB, at 0.033 +3.67 dB (the gain and the 10 ms of integral time it was
/// shipped with until 25 December 2026, which the figures below were worked out for), both saying the loop can hammer from
/// 0.0504 (the loop gain is kv times the rest). Both with the rotor's friction at its high bound, 0.1 N m: with the
/// config's 0.05 the loop at 0.08 swings under the test torque already, and nothing is measured. The time run from a kick
/// with the friction off (`backlash_hammering`) is to hammer within 5 % of it, quiet at 0.95 times it and hammering at
/// 1.05 times. With the config's friction it hammers between 0.06 and 0.07 (the friction still damps a swing of some
/// rad/s at the rotor). Until 25 December 2026 the margin was the describing function's kappa(A) on the gear's whole
/// impedance, which put it at 0.049, and the loop hammered at 0.95 times that.
///
/// By hand, the first harmonic alone. At the rotor the gear is k = 8250.592 / 64 = 128.9 N m/rad with c = 5 / 64 =
/// 0.0781 N m s/rad between J_m = 1.10e-5 (with the holding brake) + 6.7e-6 = 1.77e-5 and J_L = (2.0e-3 + 8.33e-3) / 64 = 1.614e-4 kg m2, the half
/// play b = 8 * 1.4545e-4 = 1.164e-3 rad. Over a twist A sin t the flanks pass k (A sin t - b) + c w A cos t beyond b, as
/// long as it pushes; its first harmonic over the twist's speed is the impedance N(A, w), and the loop reaches -1 at the
/// gain g where 1 + g C / (J_m s + N J_L s / (N + J_L s)) = 0, C = L / P measured. The least g over A is 0.0463 near 490
/// Hz, A = 1.4 b: at 500 Hz c w = 245 > k = 129, so the force has turned to a pull, and is cut, soon after the twist's
/// peak, and the damper is lost over the closing half of the contact. (With the harmonics 3 to 7 of twist and force in
/// the same balance the fold comes at 0.0436, 475 Hz: worked out beside this test, not in it.) Without the cut, N = kappa(A)
/// (c + k / s), it is 0.0548, the rotor alone at 405 Hz. (Without the brake
/// on the rotor, until 27 December 2026: 0.0413 and 0.0495, the time run's 0.0457.)
#[test]
fn the_margin_across_the_play_says_where_the_tool_turn_hammers() {
    use sim_components::analysis::{backlash_hammering, velocity_loop_margins, velocity_loop_response};
    let entry = sim_machines::find("parallel-scara").unwrap();
    let at = |kv: f64, friction: bool| {
        let mut cfg = entry.config();
        cfg.set_text(&format!("drive.4.velocity_kp_nm_s_rad = {kv}")).unwrap();
        cfg.set_text("drive.4.velocity_tn_s = 0.01").unwrap();
        // The drives' shared filter, not the turn's own 1.2 ms it ships with since 26 December 2026.
        cfg.set_text("drive.4.velocity_filter_s = 0.1e-3").unwrap();
        cfg.set_text("motor.friction_coulomb_nm = 0.1").unwrap();
        if !friction {
            for key in ["joint_friction", "motor_friction", "gearbox_drag", "motor_stiction", "iron_loss"] {
                cfg.set_text(&format!("effects.{key} = false")).unwrap();
            }
        }
        cfg
    };
    // The least over the poses the cycle stops at (`margin_poses`), as the time run hammers at any of them.
    let margin = |kv: f64| {
        let runs = velocity_loop_margins(entry, &at(kv, true), &[]).unwrap();
        runs.iter().map(|(_, m)| m[3].play_margin_db).fold(f64::INFINITY, f64::min)
    };
    let (hammers, quiet) = (margin(0.08), margin(0.033));
    assert!(hammers < 0.0 && quiet > 0.0, "{hammers} dB at 0.08, {quiet} dB at 0.033");
    let onset = 0.033 * 10f64.powf(quiet / 20.0);
    assert!((onset / (0.08 * 10f64.powf(hammers / 20.0)) - 1.0).abs() < 0.01, "{onset}");
    assert_eq!(backlash_hammering(entry, &at(0.95 * onset, false), 3).unwrap(), None, "{onset}");
    assert!(backlash_hammering(entry, &at(1.05 * onset, false), 3).unwrap().is_some(), "{onset}");

    type Cx = [f64; 2];
    let mul = |a: Cx, b: Cx| [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
    let over = |a: Cx, b: Cx| {
        let n = b[0] * b[0] + b[1] * b[1];
        [(a[0] * b[0] + a[1] * b[1]) / n, (a[1] * b[0] - a[0] * b[1]) / n]
    };
    let (k, c, jm, jl): (f64, f64, f64, f64) = (8250.592 / 64.0, 5.0 / 64.0, 1.77e-5, 10.33e-3 / 64.0);
    let mut closed = at(0.033, true);
    closed.set_text("effects.gearbox_backlash = false").unwrap();
    let band: Vec<f64> = (0..=40).map(|i| 380.0 + 8.0 * i as f64).collect();
    let loop_ = velocity_loop_response(entry, &closed, 3, &band, 0.059).unwrap();
    // The least gain at which L crosses the negative real axis at -1, over A / b, with the pull cut or not.
    let first_harmonic = |cut: bool| {
        let mut least = f64::INFINITY;
        for step in 0..=100 {
            let b = 1.0 - 0.75 * step as f64 / 100.0; // b / A
            let at_gain: Vec<Cx> = loop_
                .iter()
                .map(|p| {
                    let w = std::f64::consts::TAU * p.frequency;
                    let (mut on_twist, mut on_speed) = (0.0, 0.0);
                    for i in 0..720 {
                        let (sin, cos) = (std::f64::consts::TAU * (i as f64 + 0.5) / 720.0).sin_cos();
                        let beyond = (sin.abs() - b).max(0.0).copysign(sin);
                        // Without the cut the damper's share is the spring's: c w kappa(A) on the speed.
                        let force = k * beyond + if cut && beyond != 0.0 { c * w * cos } else { 0.0 };
                        let force = if cut && force * sin < 0.0 { 0.0 } else { force };
                        (on_twist, on_speed) = (on_twist + force * sin / 360.0, on_speed + force * cos / 360.0);
                    }
                    on_speed += if cut { 0.0 } else { on_twist / k * c * w };
                    let n = [on_speed / w, -on_twist / w];
                    let load = [0.0, jl * w];
                    let gear = over(mul(n, load), [n[0], n[1] + load[1]]);
                    over(over([p.re, p.im], p.plant), [gear[0], gear[1] + jm * w])
                })
                .collect();
            for pair in at_gain.windows(2).filter(|l| l[0][1] < 0.0 && l[1][1] >= 0.0 && l[0][0] < 0.0) {
                let share = pair[0][1] / (pair[0][1] - pair[1][1]);
                least = least.min(-0.033 / (pair[0][0] + (pair[1][0] - pair[0][0]) * share));
            }
        }
        least
    };
    let (cut, whole) = (first_harmonic(true), first_harmonic(false));
    assert!((cut / 0.0463 - 1.0).abs() < 0.01 && (whole / 0.0548 - 1.0).abs() < 0.01, "{cut} and {whole} by hand");
    assert!(cut < onset && onset < 1.12 * cut && onset < 0.95 * whole, "{onset} against {cut} and {whole} by hand");
}

/// The app's mode list and `modes --shapes` on the belt axis as shipped, its play, lost motion and guide friction on: list,
/// shape and linearised resonance are of the gear in contact. By hand, the rotor held: the carriage m1 = 4 + 2 = 6 kg on
/// the belt's two sections at x = 0.1 m, k1 = EA (1 + P / EA) (1 / 0.25 + 1 / 2.35) = 1.99835e6 N/m (EA 451250 N, P 300
/// N), alone 91.850 Hz, what `modes` reports with the pulley held; the pulley with the belt's 0.08 kg/m on 2.6 m, m2 =
/// 1e-4 / r_m^2 + 0.208 = 0.4610 kg (r_m = 0.0198944 / (1 + P / EA)), on the gearbox's k2 = 1e4 / r_m^2 = 2.52997e7 N/m.
/// The lower root of m1 m2 w^4 - (k1 m2 + (k1 + k2) m1) w^2 + k1 k2 = 0 is 88.406 Hz, with the pulley moving x2 = 1 -
/// m1 w^2 / k1 = 0.0736 m at its rim per metre of the carriage. Until 25 December 2026 the gear stood in its play and
/// the guide's bristles held the carriage: 45.1 Hz at a damping ratio of 0.48.
#[test]
fn the_mode_list_shows_the_belt_axis_with_its_gear_in_contact() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = hand::config(entry);
    for on in ["gearbox_backlash", "gearbox_lost_motion", "guide_friction"] {
        assert!(cfg.bool(&format!("effects.{on}")).unwrap(), "{on}");
    }
    let views = sim_components::shapes::mode_views(entry, &cfg, &[0.1]).unwrap();
    let (mode, linear) = (&views[0], views[0].linear.unwrap());
    assert!((mode.hz - 91.850).abs() < 0.01 && (linear.hz - 88.406).abs() < 0.02, "{} and {linear:?}", mode.hz);
    let r_m = 0.0198944 / (1.0 + 300.0 / 451250.0);
    // The state starts [x, pulley angle, motor angle]; the pulley's amplitude in the carriage's phase.
    let (re, im) = (&mode.shape.re, &mode.shape.im);
    let rim = r_m * (re[1] * re[0] + im[1] * im[0]) / (re[0] * re[0] + im[0] * im[0]);
    assert!((rim - 0.0736).abs() < 5e-4 && re[2] == 0.0 && im[2] == 0.0, "{rim} at the rim, {re:?} {im:?}");
}

/// The app's mode list over every shipped machine and with the effects that add modes: a linearised mode beside a
/// reported one is the same mode, within 5 % of its frequency, and no two rows show the same one (a symmetric machine's
/// pair has two shapes); a row without one shows the machine's own shape at the row's frequency. Until 25 December 2026
/// the oscillation nearest in frequency stood there: beside the H4's tool on its amplifier's spring (76.46 Hz) an arm's
/// mode of 65.59 Hz, beside the URDF arm's 7.14 and 42.18 Hz 9.11 and 53.12 Hz (its gears wound up by the weight, on K2),
/// beside the hexapod's pair of 176.81 Hz one shape twice. Two rows have none: the H4's tool on its amplifier alone,
/// sqrt(k / I) / 2 pi with the slide held, and the belt conveyor's gear, reported with the belt fixed to the drum while the
/// linearised belt creeps on it (72.4 Hz at a damping ratio of 0.23); with `belt_slip` off it has its partner.
#[test]
fn every_listed_mode_has_its_own_shape_or_none() {
    let with = |id: &str, on: &[&str]| {
        let entry = sim_machines::find(id).unwrap();
        let mut cfg = entry.config();
        on.iter().for_each(|on| cfg.set(&format!("effects.{on}"), true.into()).unwrap());
        (entry, cfg)
    };
    let shipped = sim_machines::MACHINES.iter().map(|entry| (*entry, entry.config()));
    let more = [
        with("urdf-arm", &["link_bending"]),
        with("urdf-arm", &["link_bending", "link_bending_reaction"]),
        with("urdf-arm", &["base_compliance"]),
        with("delta-h4", &["arm_bending"]),
        with("overhead-crane", &["hook_block", "joint_elasticity"]),
    ];
    let (conveyor, mut fixed) = with("belt-conveyor", &[]);
    fixed.set("effects.belt_slip", false.into()).unwrap();
    let more = more.into_iter().chain([(conveyor, fixed)]);
    for (entry, cfg) in shipped.chain(more) {
        let views = sim_components::shapes::mode_views(entry, &cfg, &cfg.f64s("start.pose").unwrap()).unwrap();
        let mut without = Vec::new();
        for (i, v) in views.iter().enumerate() {
            let what = format!("{}: {:.3} Hz, {:?}", entry.id, v.hz, v.linear);
            assert!(v.has_shape() && v.shape.re.iter().any(|x| *x != 0.0), "{what}");
            assert!((v.shape.hz / v.hz - 1.0).abs() <= 0.05, "{what}: a shape of {} Hz", v.shape.hz);
            match v.linear {
                Some(linear) => assert!((linear.hz / v.hz - 1.0).abs() <= 0.05, "{what}"),
                None => without.push(v.hz),
            }
            // The cosine between two shapes, as complex vectors: 1 for one shape in any scale and phase.
            let product = |a: &sim_components::shapes::ShownMode, b: &sim_components::shapes::ShownMode| {
                let of = |x: &[f64], y: &[f64]| x.iter().zip(y).map(|(x, y)| x * y).sum::<f64>();
                (of(&a.re, &b.re) + of(&a.im, &b.im)).hypot(of(&a.re, &b.im) - of(&a.im, &b.re))
            };
            for other in &views[..i] {
                let (a, b) = (&v.shape, &other.shape);
                let same = product(a, b) / (product(a, a) * product(b, b)).sqrt();
                assert!(same < 0.999, "{what} shows the shape of {:.3} Hz ({same})", other.hz);
            }
        }
        let none: &[f64] = match entry.id {
            "delta-h4" => &[76.456],
            "belt-conveyor" if cfg.bool("effects.belt_slip").unwrap() => &[54.343],
            _ => &[],
        };
        let as_told = without.len() == none.len() && without.iter().zip(none).all(|(a, b)| (a - b).abs() < 0.01);
        assert!(as_told, "{}: {without:?}", entry.id);
    }
}

/// The fit's twist of a train (`Machine::twist_at`) behind a screw whose stiffness follows the nut is the spring's where
/// the nut is, the rotor's angle over the ratio: the screw axis (fixed-supported, fixed bearing at -0.1 m, root
/// 21.744 mm, E A = 2.06e11 pi 0.021744^2 / 4 = 7.6496e7 N) with 1 N m at the motor and the nut 0.1 and 0.3 m along twists more at
/// 0.3 by i^2 T 0.2 / (E A) = 314.159^2 0.2 / 7.6496e7 = 2.5804e-4 rad, i = 2 pi / 0.02 m the motor's rad per metre.
/// The far end's spring (`twist`) has none of it.
#[test]
fn the_fits_twist_behind_a_screw_is_the_springs_at_the_nut() {
    let entry = sim_machines::find("screw-axis").unwrap();
    let cfg = entry.config();
    assert!(
        cfg.bool("effects.screw_stiffness_with_position").unwrap() && cfg.bool("effects.joint_elasticity").unwrap()
    );
    let m = (entry.build)(&cfg).unwrap();
    let twist = |s: f64| {
        let (mut angle, mut out) = ([0.0], [0.0]);
        m.inverse(&[s], &mut angle);
        m.twist_at(&angle, &[1.0], &[0.0], &mut out);
        (angle[0] / s, out[0])
    };
    let ((ratio, near), (_, far)) = (twist(0.1), twist(0.3));
    assert!((ratio - std::f64::consts::TAU / 0.02).abs() < 1e-9 * ratio, "{ratio}");
    let ea = 2.06e11 * std::f64::consts::PI * 0.021744f64.powi(2) / 4.0;
    let by_hand = ratio * ratio * 0.2 / ea;
    assert!((by_hand - 2.5804e-4).abs() < 1e-8, "{by_hand}");
    assert!(((far - near) / by_hand - 1.0).abs() < 1e-6, "{} against {by_hand} by hand", far - near);
    let mut held = [0.0];
    m.twist(&[1.0], &[0.0], &mut held);
    assert!(held[0] > far, "the far end's {} against {far} at 0.3 m", held[0]);
}

/// Behind a screw whose stiffness follows the nut (effects.screw_stiffness_with_position) the gear's dampers are laid out
/// where the nut is (`Gearbox::at`), as its spring is: the modes' damping ratios are the linearised machine's, its
/// rotors held, from the eigenvalue nearest each mode's pole (`shapes::eigen_near`) of d(derivatives)/d(state) by
/// central differences over the states the rotors' angles and speeds do not hang on. The losses that do not linearise
/// (friction, backlash, lost motion, efficiency, ripple) off; the rotors 1e-3 rad ahead so that each gear is in contact.
/// With the far end's dampers the tripod's three came out 0.01574, 0.01726, 0.01977 against 0.01946, 0.02134, 0.02444,
/// the hexapod's 19 % low, the parallel SCARA's quill at z = 0.18 m 0.0216 against 0.0400. The SCARA with its links
/// bending two-way (`JointMachine`'s coupled modes) too: its stroke's mode at 599 Hz (0.02710, 0.02282 with the far
/// end's dampers) and the links' pair above it, 680 and 737 Hz, whose ratios come from the damped problem's eigenvalues
/// (`matrix_modes_at`); taken on each mode's undamped shape they were off by 2 % either way (0.0756 and 0.0844 against
/// 0.0741 and 0.0860 linearised, the sum kept).
#[test]
fn the_modes_are_damped_as_the_linearised_machine_at_the_nut() {
    let two_way = ["effects.link_bending = true", "effects.link_bending_reaction = true"];
    for (name, pose, edits) in [
        ("tripod", None, &[][..]),
        ("hexapod", None, &[]),
        ("parallel-scara", Some(vec![0.0, -0.6, 0.18, 0.0]), &[]),
        ("scara", Some(vec![0.3, 0.2, 0.1, 0.0]), &[]),
        ("scara", Some(vec![0.3, 0.2, 0.1, 0.0]), &two_way),
    ] {
        let entry = sim_machines::find(name).unwrap();
        let mut cfg = entry.config();
        let quiet =
            ["friction", "backlash", "lost_motion", "efficiency", "ripple", "meshing", "cogging", "drag", "thermal"];
        for (key, _) in entry.config().leaves() {
            if key.starts_with("effects.") && quiet.iter().any(|q| key.contains(q)) && cfg.bool(&key).is_ok() {
                cfg.set_text(&format!("{key} = false")).unwrap();
            }
        }
        let cfg = with(&cfg, edits);
        assert!(cfg.bool("effects.screw_stiffness_with_position").unwrap(), "{name}");
        let m = (entry.build)(&cfg).unwrap();
        let pose = pose.unwrap_or_else(|| sim_core::testkit::mid_pose(m.as_ref()));
        let (mut s, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
        m.equilibrium(&pose, &mut s, &mut torque);
        let (n, k) = (s.len(), m.motors().len());
        let motors = |s: &[f64]| {
            let (mut p, mut v) = (vec![0.0; k], vec![0.0; k]);
            m.motor_state(s, &mut p, &mut v);
            (p, v)
        };
        let (p0, v0) = motors(&s);
        let (mut keep, mut rotors) = (Vec::new(), Vec::new());
        for i in 0..n {
            let mut t = s.clone();
            t[i] += 1e-3;
            let (p, v) = motors(&t);
            let moved = |a: &[f64], b: &[f64]| a.iter().zip(b).any(|(a, b)| (a - b).abs() > 1e-9);
            if moved(&p, &p0) {
                rotors.push(i);
            } else if !moved(&v, &v0) {
                keep.push(i);
            }
        }
        rotors.iter().for_each(|&i| s[i] += 1e-3);
        let size = keep.len();
        let mut a = vec![0.0; size * size];
        for (c, &i) in keep.iter().enumerate() {
            let h = 1e-7 * s[i].abs().max(1e-3);
            let (mut up, mut down) = (s.clone(), s.clone());
            (up[i], down[i]) = (s[i] + h, s[i] - h);
            let (mut fu, mut fd) = (vec![0.0; n], vec![0.0; n]);
            m.derivatives(&up, &torque, &mut fu);
            m.derivatives(&down, &torque, &mut fd);
            keep.iter().enumerate().for_each(|(r, &row)| a[r * size + c] = (fu[row] - fd[row]) / (2.0 * h));
        }
        let modes = m.modes(&pose);
        assert!(!modes.is_empty(), "{name}");
        for mode in modes {
            let (w, z) = (std::f64::consts::TAU * mode.hz, mode.damping);
            let ([re, im], _) =
                sim_components::shapes::eigen_near(&a, size, [-z * w, w * (1.0 - z * z).sqrt()]).unwrap();
            let linear = -re / re.hypot(im);
            assert!(
                (z / linear - 1.0).abs() < 5e-3,
                "{name} at {} Hz: damping ratio {z} against {linear} linearised",
                mode.hz
            );
        }
    }
}

/// Every machine whose payload is a mass carries the share of it a gripper has taken over (`Machine::set_payload_share`,
/// effects.gripper_time), in the controller's model and in the plant. Its rigid feedforward torque M(q) a + g(q) is
/// affine in the payload's mass, so with half the payload taken over it is the mean of the torques without and with it,
/// to 1e-9 of their difference; so is the plant's energy (`Machine::energy`, kinetic plus potential) at one state with
/// the tool moving, which the plant's own masses make. The overhead crane, whose sling is no fixed mass, takes the
/// payload as a step when the gripper is done: half way it has none. On every registered machine and every machine
/// file, at 0.3 of every axis's acceleration limit and speed, at its start pose or, where the payload changes no torque
/// there (a cam's dwell: the indexers, the disc cam), at the first of 15 poses across its axes' ranges where it does.
/// The winder alone is left out: its payload is a weight hung on its dancer, which no motor drives and no feedforward
/// holds, so its torques do not move at any pose, and in the state its equilibrium gives the dancer stands at its zero
/// (y = 0, v_y = 0), where the weight's energy -m g y and 1/2 m v_y^2 are nil too; it carries the share in its dancer's
/// mass, which this test cannot see without a state of the dancer's own.
#[test]
fn every_machine_with_a_payload_mass_carries_the_share_taken_over() {
    const STEP: [&str; 1] = ["overhead-crane"];
    let files = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let mut entries: Vec<&MachineEntry> = MACHINES.to_vec();
    let mut paths: Vec<_> = std::fs::read_dir(files).unwrap().map(|f| f.unwrap().path()).collect();
    paths.sort();
    entries.extend(
        paths
            .iter()
            .filter(|p| p.extension().is_some_and(|e| e == "toml"))
            .map(|p| sim_machines::load_file(p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))),
    );
    let (mut carried, mut untouched) = (Vec::new(), Vec::new());
    for entry in entries {
        let cfg = entry.config();
        let mut machine = (entry.build)(&cfg).unwrap();
        let axes = machine.axes().to_vec();
        let start = cfg.f64s("start.pose").ok().filter(|p| p.len() == axes.len());
        let across = (0..15).map(|j| axes.iter().map(|a| a.min + (j as f64 + 0.5) / 15.0 * (a.max - a.min)).collect());
        let acc: Vec<f64> = axes.iter().map(|a| 0.3 * a.max_acc).collect();
        let vel: Vec<f64> = axes.iter().map(|a| 0.3 * a.max_vel).collect();
        let mut held = vec![0.0; machine.motors().len()];
        // Per share: the feedforward torques and the plant's energy, at a state the empty machine holds at rest.
        let mut at = |pose: &Vec<f64>| {
            machine.set_payload_attached(false);
            machine.set_payload_share(0.0);
            let mut state = Vec::new();
            machine.equilibrium(pose, &mut state, &mut held);
            machine.set_tool_velocity(&mut state, &vel);
            [(false, 0.0), (true, 1.0), (false, 0.5)].map(|(attached, share)| {
                machine.set_payload_attached(attached);
                machine.set_payload_share(share);
                let mut out = vec![0.0; machine.motors().len()];
                machine.feedforward_torque(pose, &acc, &mut out);
                out.push(machine.energy(&state));
                out
            })
        };
        let spread = |[empty, full, _]: &[Vec<f64>; 3]| {
            let motors = empty.len() - 1;
            empty[..motors].iter().zip(&full[..motors]).map(|(e, f)| (f - e).abs()).fold(0.0, f64::max)
        };
        let found = start.into_iter().chain(across).map(|p| at(&p)).map(|t| (spread(&t), t)).find(|(s, _)| *s > 1e-9);
        let Some((spread, [empty, full, half])) = found else {
            untouched.push(entry.id);
            continue;
        };
        for k in 0..empty.len() {
            let expected = if STEP.contains(&entry.id) { empty[k] } else { 0.5 * (empty[k] + full[k]) };
            let energy = k + 1 == empty.len();
            let what = if energy { "energy".to_string() } else { format!("motor {k}") };
            // The energy's own difference or the torques' largest, and the rounding of the figure's sum of parts.
            let difference = if energy { (full[k] - empty[k]).abs() } else { spread };
            let tolerance = 1e-9 * difference + 1e-12 * empty[k].abs();
            assert!(
                (half[k] - expected).abs() <= tolerance,
                "{}: {what} {} half way, {expected} expected ({} without, {} with)",
                entry.id,
                half[k],
                empty[k],
                full[k]
            );
        }
        carried.push(entry.id);
    }
    println!("carry the share: {carried:?}\nno payload torque at any pose: {untouched:?}");
    assert!(carried.len() > 30 && untouched == ["winder"], "{carried:?}, {untouched:?}");
}
