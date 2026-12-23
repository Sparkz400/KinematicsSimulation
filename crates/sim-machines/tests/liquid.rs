//! A cup of water carried by the belt axis (`sim_components::liquid`).

use sim_components::{Sim, analysis, load_config, set_config_text};
use sim_machines::find;

/// The cup of 100 mm, 100 mm deep in water (0.785 kg, first mode at 3.02 Hz) at 1.8 m/s^2: steady it would tilt by R a / g =
/// 9.18 mm. A ramp of exactly one period T = 0.3308 s, up to 1.8 T m/s, undamped: the height at the wall is R a / g times
/// sum c_n (1 - cos w_n t), c_n = 2 / (xi_n^2 - 1) with xi_n the zeros of J1' (1.8412, 5.3314, 8.5363, 11.7060, 14.8636,
/// ...) and w_n^2 = g xi_n tanh(xi_n h / R) / R. Summed over 40 modes its highest is 1.777 at 0.162 s: 16.3 mm at the rim,
/// over the 10 mm that linear theory holds for (the belt's own swing adds under 5 %). The input shaper on the liquid's
/// frequency takes the first mode's swing out; the higher ones, 16 % of the slope together, still ring, so the wave is
/// between 9.18 mm and 9.18 (1 + 0.163) = 10.7 mm. A cup the payload's mass cannot hold is refused.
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
    assert!((plain.value / (steady * 1.7767) - 1.0).abs() < 0.05 && !plain.ok, "{plain:?}");
    set_config_text(entry, &mut cfg, "payload.liquid.shape_moves = true").unwrap();
    let shaped = judged(&cfg);
    assert!((shaped.value / steady - 1.0).abs() < 0.05 && shaped.ok, "{shaped:?} against {steady}");
    // Its text loads as a config file too.
    load_config(entry, &cfg.to_text().unwrap()).unwrap();
    set_config_text(entry, &mut cfg, "mass.payload_kg = 0.5").unwrap();
    assert!(Sim::new(entry, &cfg).is_err());
}

/// The water pushes the machine: 1.70 kg in a cup of R = 60 mm, 150 mm deep, whose first mode (kh = 4.603, 2.761 Hz) has the
/// share 2 tanh(kh) / (kh (xi^2 - 1)) = 0.1818, m1 = 0.308 kg. At a = 1.8 m/s^2 put on at once it lags behind the cup: half a
/// period later its pendulum hangs at twice the steady angle and pulls with m1 a = 0.555 N more than the same mass held
/// fast, m1 a r / i = 2.22e-3 N m at the motor (r 20 mm, i 5). The books close with it.
#[test]
fn the_water_pushes_back_on_the_axis_that_carries_it() {
    let entry = find("single-axis").unwrap();
    let period = 1.0 / 2.7611;
    let torques = |water: bool| {
        let mut cfg = entry.config();
        let velocity = format!("axis.x.max_velocity_m_s = {}", 1.8 * period);
        let mut lines = vec![
            "mass.payload_kg = 2",
            "axis.x.max_acceleration_m_s2 = 1.8",
            "axis.x.max_jerk_m_s3 = 100000",
            velocity.as_str(),
            "cycle.segment = [{ target = [0.9], dwell_s = 1.0, payload = true }, { target = [0.1], dwell_s = 1.0, payload = true }]",
        ];
        if water {
            lines.extend([
                "payload.liquid.shape = 'cylinder'",
                "payload.liquid.radius_m = 0.06",
                "payload.liquid.fill_m = 0.15",
                "payload.liquid.freeboard_m = 0.03",
                "payload.liquid.density_kg_m3 = 1000",
                "payload.liquid.damping = 0",
            ]);
        }
        for line in lines {
            set_config_text(entry, &mut cfg, line).unwrap_or_else(|e| panic!("{line}: {e:?}"));
        }
        let load = analysis::analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        let budget = load.budget.unwrap();
        assert!(budget.unaccounted().abs() < analysis::BUDGET_TOLERANCE * budget.supply, "{}", budget.unaccounted());
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim.command(sim_components::control::Command::StartCycle).unwrap();
        let (mut back, mut out) = (false, Vec::new());
        sim.run(5.0, |s| {
            back |= s.control.set_vel[0] < 0.0;
            if back {
                out.push((s.time(), s.torque[0]));
            }
        });
        out
    };
    let (with, plain) = (torques(true), torques(false));
    let start = with[0].0;
    // Over 40 ms about half a period; the way back runs towards minus.
    let (mut sum, mut n) = (0.0, 0);
    for ((t, a), (_, b)) in with.iter().zip(&plain).filter(|((t, _), _)| (t - start - 0.5 * period).abs() < 0.02) {
        assert!(*t > start);
        (sum, n) = (sum + a - b, n + 1);
    }
    let (more, by_hand) = (-sum / f64::from(n), 0.3083 * 1.8 * 0.02 / 5.0);
    println!("{more:.3e} N m, by hand {by_hand:.3e}");
    assert!((more / by_hand - 1.0).abs() < 0.08, "{more:e} against {by_hand:e}");
}
