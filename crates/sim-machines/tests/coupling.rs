use sim_components::analysis::{analyse_cycle, verdicts};
use sim_components::{Command, Sim, StopCategory, What, linear, load_config};
use sim_core::Config;

/// The single axis with one attachment of `mass` kg on 20 mm at `stiffness` N/m with 12 N s/m, and `effects`.
fn attached(mass: f64, stiffness: f64, effects: &str) -> Config {
    let entry = sim_machines::find("single-axis").unwrap();
    let own = format!(
        "[[coupling]]\nsource = \"hand\"\nmotor = 0\nradius_m = 0.02\nmass_kg = {mass:?}\nstiffness_n_m = {stiffness:?}\n\
         damping_ns_m = 12.0\n[coupling.effects]\n{effects}"
    );
    load_config(entry, &format!("{}\n{own}", entry.default_config)).unwrap()
}

/// A brake lining so light that a cycle heats it beyond its 310 K.
const HOT: &str = "thermal = { enabled=true, ambient_k=300.0, initial_k=300.0, contact_j_k=0.01, support_j_k=50.0, \
     link_w_k=0.01, convection_w_k=0.5, reference_k=300.0, stiffness_per_k=0.0, resistance_per_k=0.0, min_k=280.0, \
     max_k=310.0 }\nfriction = { enabled=true, static_n=4.0, sliding_n=2.0, transition_m_s=0.1, bristle_n_m=5000.0, \
     viscous_ns_m=0.2 }";
#[test]
fn live_load_changes_motion_and_rewinds() {
    let entry = sim_machines::find("single-axis").unwrap();
    let text = format!("{}\n{}", entry.default_config, include_str!("../../../examples/coupling.toml"));
    let cfg = load_config(entry, &text).unwrap();
    let mut loaded = Sim::new(entry, &cfg).unwrap();
    let mut bare = Sim::new(entry, &entry.config()).unwrap();
    for sim in [&mut loaded, &mut bare] {
        sim.command(Command::StartCycle).unwrap();
        sim.run(0.06, |_| {});
    }
    assert_ne!(loaded.state, bare.state);
    let snap = loaded.snapshot();
    let run = |s: &mut Sim| {
        s.run(0.02, |_| {});
        let mut v = vec![];
        s.sample(&mut v);
        assert!(v.iter().all(|x| x.is_finite()));
        assert_eq!(v.len(), s.signal_infos().len());
        v
    };
    let a = run(&mut loaded);
    loaded.restore(&snap).unwrap();
    assert_eq!(a, run(&mut loaded));
}

#[test]
fn rejects_missing_wrong_and_unstable_parameters() {
    let entry = sim_machines::find("single-axis").unwrap();
    let source = include_str!("../../../examples/coupling.toml");
    for (good, bad) in [
        ("mass_kg = 0.3", "mass_kg = 0"),
        ("bristle_n_m=5000.0", "bristle_n_m=1e20"),
        ("modal_mass_kg=0.05", "modal_mass_kg=1e-20"),
        ("stiffness_n_m = 20000", "stiffness_n_m = 1e16"),
        ("transition_m_s=0.1", "transition_m_s=0"),
        ("sliding_n=2.0", "sliding_n=5.0"),
        ("ripple=0.1", "ripple=1.0"),
        ("length_m=0.5", "length_m=0"),
        ("lever_m=0.1", "lever_m=0"),
        ("link_w_k=2.0", "link_w_k=-1"),
        ("max_k=400.0", "max_k=290"),
        ("rolling=0.01", "rolling=-0.01"),
        ("inductance_h=0.01", "inductance_h=1e-10"),
        ("bulk_pa=0.0", "bulk_pa=1e9"),
        ("release_s=0.2", "release_s=0.03"),
        ("lower_m=-0.5", "lower_m=5"),
        ("pitch_m=0.1", "pitch_m=0"),
        ("hardness_pa=1e9", "hardness_mpa=1000"),
        ("cycles=1000000.0", "cycles=0"),
        ("specific_sliding=0.3", "specific_sliding=-1"),
        (", specific_sliding=0.3", ""),
        ("max_wear_m=0.0001", "max_wear_m=0.0"),
        ("motor = 0", "motor = 99"),
        ("source = \"Synthetic dynamometer\"", ""),
    ] {
        assert!(source.contains(good), "{good}");
        let cfg = load_config(entry, &format!("{}\n{}", entry.default_config, source.replace(good, bad))).unwrap();
        assert!(Sim::new(entry, &cfg).is_err(), "{good}");
    }
}

#[test]
fn coupled_cycle_has_a_shaft_work_ledger() {
    let entry = sim_machines::find("single-axis").unwrap();
    let text = format!("{}\n{}", entry.default_config, include_str!("../../../examples/coupling.toml"));
    let cfg = load_config(entry, &text).unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let load = sim_components::analysis::analyse_cycle(&mut sim).unwrap();
    let budget = load.budget.unwrap();
    let work = budget.rows.iter().find(|r| r.id == "coupling").unwrap().energy;
    assert!(work > 0.);
    // The closed cycle supplies shaft work to both the machine and its attachment.
    assert!(
        budget.unaccounted().abs() <= budget.supply.abs() * sim_components::analysis::BUDGET_TOLERANCE,
        "{} of {}, attachment {}",
        budget.unaccounted(),
        budget.supply,
        work
    );
}

#[test]
fn series_route_uses_live_force_and_steady_heat_equation() {
    let entry = sim_machines::find("single-axis").unwrap();
    let text = format!("{}\n{}", entry.default_config, include_str!("../../../examples/coupling.toml"));
    let cfg = load_config(entry, &text).unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let mut scene = sim_core::Scene::default();
    sim.scene(&mut scene);
    let path = &scene.paths[0];
    assert_eq!(path.parts.len(), 3);
    // 20 W/m along 0.5 m, kA=0.05 W m/K. Centre rise = qL²/(8kA) = 12.5 K.
    assert_eq!(path.temperature(0.), Some(0.));
    assert_eq!(path.temperature(1.), Some(0.));
    assert_eq!(path.peak(), Some(12.5));
    sim.command(Command::StartCycle).unwrap();
    sim.run(0.04, |_| {});
    let mut sample = vec![];
    sim.sample(&mut sample);
    sim.scene(&mut scene);
    let k = sim.signal_index("coupling.0.force").unwrap();
    assert_eq!(scene.paths[0].force_n, Some(sample[k]));
    let wrong = load_config(entry, &text.replace("coupling.0.force", "coupling.0.work")).unwrap();
    assert!(Sim::new(entry, &wrong).is_err());
}

/// Stiff parts that ran away: an eddy brake of 60 kN s/m on 0.3 kg (2e5 1/s, 191726 N m reported as a result), bristles of
/// 1e6 N/m at a sliding force of 2 N (2.5e6 1/s at 5 m/s, NaN) and a coupling of 1e12 N/m to 1000 kg (5.4e9 N m).
/// None can ask more of the shaft than the motor's peak and what its rotor gives up: the same to 1 % at half the step.
#[test]
fn stiff_attachments_stay_stable() {
    let entry = sim_machines::find("single-axis").unwrap();
    let generator = "generator = { enabled=true, constant_vs_m=2.0, inductance_h=0.01, resistance_ohm=1.0, load_ohm=2.0, \
         brush_v=0.1, transition_a=0.05, eddy_ns_m=60000.0 }";
    let bristles = "friction = { enabled=true, static_n=4.0, sliding_n=2.0, transition_m_s=0.1, bristle_n_m=1e6, \
         viscous_ns_m=0.0 }";
    for (what, cfg) in [
        ("eddy", attached(0.3, 2e4, generator)),
        ("bristles", attached(0.3, 2e4, bristles)),
        ("rotor", attached(1000.0, 1e12, "")),
    ] {
        let peak = |substeps: i64| {
            let mut cfg = cfg.clone();
            cfg.set("sim.substeps", substeps.into()).unwrap();
            let mut sim = Sim::new(entry, &cfg).unwrap();
            let force = sim.signal_index("coupling.0.force").unwrap();
            sim.command(Command::StartCycle).unwrap();
            let (mut most, mut sample) = (0.0_f64, vec![]);
            for _ in 0..(0.1 / sim.dt) as usize {
                sim.step();
                sim.sample(&mut sample);
                most = most.max(sample[force].abs());
            }
            sim.check().unwrap_or_else(|e| panic!("{what}: {} {}", e.key(), e.detail()));
            most
        };
        let (coarse, fine) = (peak(4), peak(8));
        assert!(coarse > 1.0 && (coarse / fine - 1.0).abs() < 0.01, "{what}: {coarse} N, {fine} N at half the step");
    }
}

/// A lining at more than its 310 K: every study says so, naming the quantity, the value and its range. `stop` panicked
/// on such a run or judged it, `accuracy` took its figures.
#[test]
fn no_study_takes_figures_from_beyond_a_range() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = attached(0.3, 2e4, HOT);
    let told = |e: sim_core::ConfigError, what: &str| {
        assert_eq!(e.key(), "error-coupled-temperature", "{what}: {}", e.detail());
        assert!(
            e.detail().starts_with("coupling.0 31") && e.detail().ends_with("(280.000000 .. 310.000000)"),
            "{what}: {}",
            e.detail()
        );
    };
    let mut sim = Sim::new(entry, &cfg).unwrap();
    assert_eq!(analyse_cycle(&mut sim).unwrap_err().key, "error-coupled-temperature");
    told(sim.check().unwrap_err(), "cycle");
    assert_eq!(sim.outside().map(|o| o.what), Some(What::Temperature));
    told(sim_components::stop::study(entry, &cfg, StopCategory::Zero, 0).unwrap_err(), "stop");
    told(sim_components::accuracy::study(entry, &cfg, Default::default()).unwrap_err(), "accuracy");
}

/// The general guard: a run without attachments whose state is no number, or whose axis moves with energy that nothing
/// put in (its 5 kg and more at 1000 m/s: over 2.5 MJ within a step), has no result either.
#[test]
fn a_run_that_diverges_is_an_error_without_attachments_too() {
    let entry = sim_machines::find("single-axis").unwrap();
    for (what, broken) in [(What::Number, f64::NAN), (What::Energy, 1000.0)] {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(Command::StartCycle).unwrap();
        sim.run(0.05, |_| {});
        assert!(sim.check().is_ok());
        // The state that is the carriage's speed.
        let rate = |state: &[f64]| {
            let (mut place, mut rate) = ([0.0], [0.0]);
            sim.machine.tool_state(state, &mut place, &mut rate);
            rate[0]
        };
        let moves = |i: &usize| {
            let mut state = sim.state.clone();
            state[*i] += 1.0;
            rate(&state) > rate(&sim.state) + 0.5
        };
        let speed = (0..sim.state.len()).find(moves).unwrap();
        sim.state[speed] = broken;
        sim.run(0.005, |_| {});
        assert_eq!(sim.outside().map(|o| o.what), Some(what));
        assert_eq!(sim.check().unwrap_err().key(), "error-run-diverged");
    }
}

/// 0.3 kg on 20 mm at 20 kN/m, by hand. Rotor held: sqrt(20000 / 0.3) / 2 pi = 41.09 Hz. On a rotor of J = 3e-5 kg m²
/// that nothing else holds (the gearbox gone soft): w² = k (1 / m + r² / J) = 20000 (3.3333 + 13.3333) = 333333, 91.89 Hz,
/// and below it the shaft turns with both, at 1 / ((3e-5 + 1.2e-4) w).
#[test]
fn modes_and_the_linear_model_have_the_attachment() {
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = attached(0.3, 2e4, "");
    cfg.set("coupling", {
        let mut own = cfg.get("coupling").unwrap().clone();
        own.as_array_mut().unwrap()[0].as_table_mut().unwrap().insert("damping_ns_m".into(), 0.0.into());
        own
    })
    .unwrap();
    let machine = (entry.build)(&cfg).unwrap();
    let modes = sim_components::attachment_modes(&cfg, machine.as_ref()).unwrap();
    assert_eq!(modes.len(), 1);
    assert!((modes[0].hz - 41.09).abs() < 0.005, "{} Hz", modes[0].hz);
    let all = sim_components::all_modes(&cfg, machine.as_ref(), &[0.1]).unwrap();
    assert_eq!(all.len(), machine.modes(&[0.1]).len() + 1);

    for (key, value) in [
        ("gearbox.stiffness_nm_rad", 1e-6),
        ("gearbox.damping_nm_s_rad", 1e-9),
        ("gearbox.inertia_at_input_kgm2", 0.0),
        ("motor.rotor_inertia_kgm2", 3e-5),
    ] {
        cfg.set(key, value.into()).unwrap();
    }
    let model = linear::linearise(entry, &cfg, None, linear::Friction::None).unwrap();
    assert!(model.states.iter().any(|s| s == "coupling.0.position"), "{:?}", model.states);
    let speed = model.outputs.iter().position(|o| o.ends_with(".speed")).unwrap();
    let gain = |hz: f64| {
        let [re, im] = model.response(speed, 0, hz).unwrap();
        re.hypot(im)
    };
    // The peak between 80 and 100 Hz, in steps of 0.01 Hz.
    let peak = (8000..10000).map(|i| f64::from(i) * 0.01).max_by(|a, b| gain(*a).total_cmp(&gain(*b))).unwrap();
    assert!((peak - 91.89).abs() < 0.02, "{peak} Hz");
    let together = gain(2.0) * 1.5e-4 * std::f64::consts::TAU * 2.0;
    // (1 - (2 / 41.09)²) / (1 - (2 / 91.89)²) of the two-mass formula: 0.9981.
    assert!((together - 0.9981).abs() < 1e-3, "{together}");
}

/// The feedforward and the capability know the attachment as mass on the shaft: 0.3 kg on 20 mm is 1.2e-4 kg m². In the middle of the ramp of
/// constant acceleration, where nothing swings any more, it asks 1.2e-4 a more than without.
#[test]
fn the_feedforward_and_the_capability_carry_the_attachment() {
    let entry = sim_machines::find("single-axis").unwrap();
    let torque = |cfg: &Config| {
        let mut sim = Sim::new(entry, cfg).unwrap();
        sim.command(Command::StartCycle).unwrap();
        let mut most = 0.0_f64;
        sim.run(0.5, |s| most = most.max(s.control.drives[0].feedforward_torque.abs()));
        most
    };
    let cfg = entry.config();
    let (bare, loaded) = (torque(&cfg), torque(&attached(0.3, 2e4, "")));
    // The motor's highest acceleration: the axis's over the pulley's radius times the ratio.
    let a = cfg.f64("axis.x.max_acceleration_m_s2").unwrap() * 5.0 / cfg.f64("geometry.pulley_radius_m").unwrap();
    assert!(((loaded - bare) / (1.2e-4 * a) - 1.0).abs() < 0.01, "{bare} N m, {loaded} N m, {a} rad/s²");
    // What the drive can do at its peak torque T, i turns of the motor a metre: a = T / (i J + ...), so 1 / a grows by
    // i 1.2e-4 / T.
    let most = |cfg: &Config| {
        use sim_components::ability::{Quantity, body, limits};
        let sim = Sim::new(entry, cfg).unwrap();
        let limit = limits(&sim);
        (body(&*sim.machine, &[0.1], &limit, Quantity::Acceleration).unwrap().least, limit[0].torque)
    };
    let ((bare, peak), (loaded, _)) = (most(&cfg), most(&attached(0.3, 2e4, "")));
    let hand = 5.0 / cfg.f64("geometry.pulley_radius_m").unwrap() * 1.2e-4 / peak;
    assert!(((1.0 / loaded - 1.0 / bare) / hand - 1.0).abs() < 1e-3, "{bare} m/s², {loaded} m/s²");
}

/// A cylinder that pushes with 1e5 Pa * 1e-3 m² = 100 N asks 100 * 0.02 = 2 N m of the holding brake of an axis that has
/// nothing else to hold.
#[test]
fn the_brake_holds_the_attachments_steady_load() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cylinder = "cylinder = { enabled=true, area_m2=0.001, volume_m3=0.01, initial_pa=2e5, return_pa=1e5, feed_pa=2e5, \
         conductance_m3_s_pa=1e-8, bulk_pa=0.0, polytropic=1.4 }";
    let mut sim = Sim::new(entry, &attached(0.3, 2e4, cylinder)).unwrap();
    let load = analyse_cycle(&mut sim).unwrap();
    assert!((load.held[0] - 2.0).abs() < 1e-6, "{:?}", load.held);
}

/// In each pass of the cycle the grip closes 0.02 s after the pass began, whenever that was: the part has a speed only from
/// then until it opens again at 0.2 s. (Its times counted from the start of the run: it gripped once.)
#[test]
fn a_grip_comes_back_in_every_pass() {
    let entry = sim_machines::find("single-axis").unwrap();
    let grip = "grip = { enabled=true, mass_kg=0.05, normal_n=100.0, friction=0.5, stiffness_n_m=4000.0, close_s=0.02, \
         release_s=0.2, ramp_s=0.01, external_n=0.0 }";
    let mut sim = Sim::new(entry, &attached(0.3, 2e4, grip)).unwrap();
    let rate = sim.signal_index("coupling.0.object_rate").unwrap();
    sim.command(Command::StartCycle).unwrap();
    let (mut sample, mut passes) = (vec![], vec![]);
    let (mut count, mut began) = (sim.control.cycle_passes(), sim.time());
    while passes.len() < 3 {
        sim.step();
        sim.check().unwrap();
        if sim.control.cycle_passes() != count {
            (count, began) = (sim.control.cycle_passes(), sim.time());
            passes.push([f64::INFINITY, 0.0]);
        }
        sim.sample(&mut sample);
        if let (Some(p), true) = (passes.last_mut(), sample[rate] != 0.0) {
            *p = [p[0].min(sim.time() - began), sim.time() - began];
        }
    }
    for p in &passes[..2] {
        assert!((p[0] - 0.02).abs() < 1e-3 && (p[1] - 0.2).abs() < 1e-3, "{passes:?}");
    }
}

/// A program with a feed begins a pass as the cycle does: its grip closes 0.02 s after it began and opens at 0.2 s. (The
/// command that carries the times of the feed moves was none of those that begin one: nothing was gripped.)
#[test]
fn a_program_with_a_feed_grips_as_the_cycle_does() {
    let entry = sim_machines::find("single-axis").unwrap();
    let grip = "grip = { enabled=true, mass_kg=0.05, normal_n=100.0, friction=0.5, stiffness_n_m=4000.0, close_s=0.02, \
         release_s=0.2, ramp_s=0.01, external_n=0.0 }";
    let mut sim = Sim::new(entry, &attached(0.3, 2e4, grip)).unwrap();
    let rate = sim.signal_index("coupling.0.object_rate").unwrap();
    let from = sim.control.planned_pos().to_vec();
    let runs = sim_components::program::gcode("G1 X500 F24000", sim.machine.axes(), &from).unwrap();
    let points = sim.plan_program(&runs, false).unwrap();
    let command = sim.planned_command(points);
    assert!(matches!(command, Command::FedTrajectory(..)));
    sim.command(command).unwrap();
    let (mut sample, mut held, began) = (vec![], [f64::INFINITY, 0.0], sim.time());
    while sim.control.busy() {
        sim.step();
        sim.sample(&mut sample);
        if sample[rate] != 0.0 {
            held = [held[0].min(sim.time() - began), sim.time() - began];
        }
    }
    assert!((held[0] - 0.02).abs() < 1e-3 && (held[1] - 0.2).abs() < 1e-3, "{held:?}");
}

/// The measured pass wears and damages as every pass will: its share over the required life against the limits. The same
/// ratio of hours to pass by hand. A limit left out is said not to be judged.
#[test]
fn wear_and_damage_have_verdicts() {
    let entry = sim_machines::find("single-axis").unwrap();
    let parts = |limits: &str| {
        format!(
            "mesh = {{ enabled=true, backlash_m=0.0, ripple=0.0, pitch_m=0.02, phase_rad=0.0, hysteresis_n=0.0, \
             reversal_m=0.0005 }}\ndamage = {{ enabled=true, hardness_pa=1e9, area_m2=0.0001, archard=1e-8, \
             reference_n=5000.0, exponent=3.0, cycles=1e6, pitch_m=0.02, specific_sliding=0.3{limits} }}"
        )
    };
    let judged = |limits: &str| {
        let cfg = attached(0.3, 2e4, &parts(limits));
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let load = analyse_cycle(&mut sim).unwrap();
        let rows = verdicts(&cfg, &load).unwrap();
        let told = sim_components::marks::not_judged(entry, &cfg, rows.iter().map(|v| (v.check, v.motor))).unwrap();
        let of = |check: &str| rows.iter().find(|v| v.check == check).cloned();
        let left: Vec<String> =
            told.iter().filter(|n| n.check.starts_with("attachment")).map(|n| n.detail.clone()).collect();
        (load, of("attachment-wear"), of("attachment-damage"), left)
    };
    let (load, wear, damage, left) = judged(", max_wear_m=1e-12, max_damage=1e9");
    let (wear, damage) = (wear.unwrap(), damage.unwrap());
    let (_, [metres, index], _) = load.worn[0];
    assert!(metres > 0.0 && index > 0.0);
    // ratings.required_life_h of the single axis is 20000 h.
    assert!((wear.value / (metres * 20000.0) - 1.0).abs() < 1e-12 && !wear.ok && wear.motor == Some(0));
    assert!((damage.value / (index * 20000.0) - 1.0).abs() < 1e-12 && damage.ok);
    assert!(left.is_empty());
    let (_, wear, damage, left) = judged("");
    assert!(wear.is_none() && damage.is_none());
    assert_eq!(left, ["coupling.0.effects.damage.max_wear_m", "coupling.0.effects.damage.max_damage"]);
}

/// With the thermal warm start a cycle is measured where it repeats for good: the lining begins and ends its pass at the
/// same rise, and carries its mean loss away over 1 / 0.5 K/W to the surroundings.
#[test]
fn the_lining_is_measured_warm() {
    let entry = sim_machines::find("single-axis").unwrap();
    let hot = HOT.replace("contact_j_k=0.01", "contact_j_k=10.0").replace("link_w_k=0.01", "link_w_k=2.0");
    let hot = hot.replace("max_k=310.0", "max_k=400.0");
    let mut sim = Sim::new(entry, &attached(0.3, 2e4, &hot)).unwrap();
    let load = analyse_cycle(&mut sim).unwrap();
    let mut sample = vec![];
    sim.sample(&mut sample);
    let at = |id: &str| sample[sim.signal_index(&format!("coupling.0.{id}")).unwrap()];
    let warm = load.warm_start.expect("a warm start");
    assert!(warm.change < sim_components::analysis::WARM_START_TOLERANCE_K, "{warm:?}");
    // From cold a pass of some 2 s warms it by less than 0.1 K; its mean loss of some W holds it K above.
    assert!(at("support") - 300.0 > 0.5, "{} K", at("support"));
}
