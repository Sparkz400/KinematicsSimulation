use sim_components::{Sim, sim::load_config};
use sim_core::ConfigError;

#[test]
fn only_calibrated_values_can_be_used_even_after_an_override() {
    let entry = sim_machines::MACHINES.iter().find(|e| e.id == "single-axis").unwrap();
    // A customer permits a clock in [dt, 2dt]. Both endpoints are included.
    let dt = entry.config().positive("sim.dt_s").unwrap();
    let text =
        format!("{}\n[[validity]]\npath='sim.dt_s'\nmin={dt}\nmax={}\nsource='test'\n", entry.default_config, 2. * dt);
    let mut cfg = load_config(entry, &text).unwrap();
    assert!(Sim::new(entry, &cfg).is_ok());
    cfg.set("sim.dt_s", (dt / 2.).into()).unwrap();
    assert!(matches!(Sim::new(entry,&cfg),Err(ConfigError::Invalid(p)) if p=="sim.dt_s"));
}
