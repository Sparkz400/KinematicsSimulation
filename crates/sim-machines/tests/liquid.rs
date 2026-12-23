//! A cup of water carried by the belt axis (`sim_components::liquid`).

use sim_components::{Sim, analysis, load_config, set_config_text};
use sim_machines::find;

/// The cup of 100 mm, 100 mm deep in water (0.785 kg, first mode at 3.02 Hz, 83.7 % of the slope) at 1.8 m/s^2: steady it
/// would tilt by R a / g = 9.18 mm. A ramp of exactly one period, up to 1.8 / 3.02 m/s, swings the first mode once to
/// twice its part and leaves nothing in the cruise: 9.18 (1 + 0.837) = 16.9 mm at the rim, over the 10 mm that linear
/// theory holds for (the belt's own swing adds under 5 %). The input shaper on the liquid's frequency takes the swing out: 9.18 mm, and the check passes. A cup
/// the payload's mass cannot hold is refused.
#[test]
fn a_cup_of_water_swings_to_the_hand_calculated_height_and_the_shaper_calms_it() {
    let entry = find("single-axis").unwrap();
    let period = 1.0 / 3.0232;
    let mut cfg = entry.config();
    for line in [
        "payload.liquid.shape = 'cylinder'",
        "payload.liquid.radius_m = 0.05",
        "payload.liquid.fill_m = 0.1",
        "payload.liquid.freeboard_m = 0.03",
        "payload.liquid.density_kg_m3 = 1000",
        "payload.liquid.damping = 0",
        "mass.payload_kg = 2",
        "axis.x.max_acceleration_m_s2 = 1.8",
        "axis.x.max_jerk_m_s3 = 100000",
        &format!("axis.x.max_velocity_m_s = {}", 1.8 * period),
        "cycle.segment = [{ target = [0.9], dwell_s = 1.0, payload = true }, { target = [0.1], dwell_s = 1.0, payload = true }]",
    ] {
        set_config_text(entry, &mut cfg, line).unwrap_or_else(|e| panic!("{line}: {e:?}"));
    }
    let judged = |cfg: &sim_core::Config| {
        let load = analysis::analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap();
        let all = analysis::verdicts(cfg, &load).unwrap();
        all.into_iter().find(|v| v.check == "liquid-spill").unwrap()
    };
    let steady = 0.05 * 1.8 / 9.80665;
    let plain = judged(&cfg);
    assert!((plain.value / (steady * 1.8367) - 1.0).abs() < 0.05 && !plain.ok, "{plain:?}");
    set_config_text(entry, &mut cfg, "payload.liquid.shape_moves = true").unwrap();
    let shaped = judged(&cfg);
    assert!((shaped.value / steady - 1.0).abs() < 0.05 && shaped.ok, "{shaped:?} against {steady}");
    // Its text loads as a config file too.
    load_config(entry, &cfg.to_text().unwrap()).unwrap();
    set_config_text(entry, &mut cfg, "mass.payload_kg = 0.5").unwrap();
    assert!(Sim::new(entry, &cfg).is_err());
}
