use sim_components::{Command, Sim, load_config};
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
        ("ramp_s=0.01", "ramp_s=1e-12"),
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
        ("lower_m=-2.0", "lower_m=2"),
        ("pitch_m=0.1", "pitch_m=0"),
        ("hardness_pa=1e9", "hardness_mpa=1000"),
        ("cycles=1000000.0", "cycles=0"),
        ("motor = 0", "motor = 99"),
        ("source = \"Synthetic dynamometer\"", ""),
    ] {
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
