use super::*;

const TEST: &str = include_str!("../../../../examples/component-study.toml");

fn inputs() -> Signals {
    [
        ("belt.min", ("N", 100.)),
        ("motor.0.peak", ("N m", 0.08)),
        ("motor.0.speed", ("rad/s", 100.)),
        ("motor.0.current", ("A", 2.)),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_owned(), v))
    .collect()
}

fn get(rows: &[ResultRow], id: &str, key: &str) -> f64 {
    rows.iter().find(|x| x.id == id && x.quantity == key).unwrap_or_else(|| panic!("{id}/{key}")).value
}

fn check(rows: &[ResultRow], id: &str, key: &str, expected: f64) {
    let v = get(rows, id, key);
    // Closed forms, allow for the subtraction of almost equal diameters
    // and trig functions. No temporal integration or fitted tolerances.
    assert!((v - expected).abs() <= 2e-12 * expected.abs().max(1e-6), "{id}/{key}: {v}, expected {expected}");
}

#[test]
fn the_worked_examples_by_hand() {
    let rows = calculate(TEST, &inputs()).unwrap();
    // FL³/3EI = .48/48, ML/GJ=.16/8. First torsional
    // quarter wave sqrt(8/(.25*2))/4 = 1 Hz.
    for (id, key, value) in [
        ("shaft", "tip_deflection", 0.01),
        ("shaft", "tip_twist", 0.02),
        ("shaft", "twist_1", 1.),
        ("shaft", "twist_4", 7.),
        // String: speed sqrt(100/.25)=20 m/s. Wavelength 4/n m.
        ("run", "span_1", 5.),
        ("run", "span_4", 20.),
        // H=2, precession 3,4,0 gives moment 8,-6,0 across 100 mm.
        ("rotor", "moment_x", 8.),
        ("rotor", "moment_y", -6.),
        ("rotor", "bearing_force", 100.),
        ("breakaway", "reaction", -40.),
        ("breakaway", "loss", 0.),
        // .01 rad flank deflection, 1200 N m/rad, slip travel
        // 4(.01-.004) = .024 rad at 2 N m.
        ("gear", "elastic_torque", 12.),
        ("gear", "stored", 0.06),
        ("gear", "hysteresis_per_cycle", 0.048),
        // (.1*4+.1+.05)*80
        ("bearing", "total", 44.),
        // 1e-5*100*2*1e5/1e9 = 2e-7. 1/10 life at half stress, slope 3.
        ("pad", "volume", 2e-7),
        ("pad", "damage", 0.0125),
        // Time ln 2 at tau=1 halves the 40 K difference.
        ("housing", "temperature_a", 330.),
        ("housing", "temperature_b", 310.),
        ("housing", "transfer", 2000.),
        ("housing", "modulus_a", 197e9),
        ("housing", "expansion_a", 0.0006),
        // 4*2*1.1 + 5 + 2 + .4 + 2 W.
        ("losses", "total", 18.2),
        // Compression to half volume. pV=200 J throughout.
        ("cushion", "pressure", 2e5),
        ("cushion", "compression_work", 200. * 2f64.ln()),
        ("cushion", "tangent", 2e4),
        // Net flow .001-.0008-.0001 = .0001 into .001 m³.
        ("chamber", "pressure_rate", 1e8),
        ("chamber", "leak_loss", 100.),
        // Static 16 < 20. Sliding 12 leaves 8 N on 2 kg for .1 s.
        ("workpiece", "slip", 0.02),
        ("workpiece", "time_to_release", 0.1),
        // Critical damper x=t exp(-10t). At .1s, x=.1/e.
        // First zero of kx+cv at .2s, v=-exp(-2).
        ("buffer", "time_to_contact", 0.1),
        ("buffer", "required_stroke", 0.1 / std::f64::consts::E),
        ("buffer", "contact_time", 0.2),
        ("buffer", "rebound_speed", (-2f64).exp()),
        // Radial minimum (100-10-20)/2-10 µm
        ("bore", "radial_min", 25e-6),
        // .004*1000 + 4*6.28
        ("carriages", "total", 29.12),
    ] {
        check(&rows, id, key, value);
    }
    // Worked out by hand in part_friction's tests, to five figures there.
    for (id, key, value) in [
        ("spindle_bearing", "rolling", 14.8257e-3),
        ("spindle_bearing", "sliding", 1.96896e-3),
        ("spindle_bearing", "seals", 57.2318e-3),
        ("spindle_bearing", "loss", 74.0265e-3 * 50. * PI),
        ("pinion", "efficiency", 0.991345),
        ("pinion", "loss", 0.0086550 * 2000.),
    ] {
        let v = get(&rows, id, key);
        assert!((v / value - 1.).abs() < 1e-4, "{id}/{key}: {v}, expected {value}");
    }
}

#[test]
fn limits_do_not_manufacture_a_resonance_or_rebound_after_bottoming() {
    let mut signals = inputs();
    signals.insert("belt.min".into(), ("N", 0.));
    let text = TEST
        .replace("stroke_m = 0.05", "stroke_m = 0.001")
        .replace("speed_m_s = 0\napplied", "speed_m_s = -1\napplied")
        .replace("total_normal_n = 40", "total_normal_n = 50")
        .replace("mesh_phase_rad = 0", "mesh_phase_rad = 1.5707963267948966")
        .replace("spin_rad_s = \"motor.0.speed\"", "spin_rad_s = 0");
    let rows = calculate(&text, &signals).unwrap();
    assert!(!rows.iter().any(|r| r.quantity.starts_with("span_") || r.quantity == "rebound_speed"));
    assert!(get(&rows, "buffer", "stroke_reserve") < 0.);
    check(&rows, "breakaway", "reaction", 31.);
    check(&rows, "breakaway", "loss", 31.);
    check(&rows, "workpiece", "slip", 0.);
    check(&rows, "rotor", "bearing_force", 0.);
    check(&rows, "gear", "modulation_power", -0.2);
}

#[test]
fn contact_and_heat_limits() {
    for c in [0.0_f64, 39.99999, 40., 40.00001, 120.] {
        let text = TEST
            .replace("damping_n_s_m = 40", &format!("damping_n_s_m = {c}"))
            .replace("stroke_m = 0.05", "stroke_m = 1")
            .replace("conductance_w_k = 100", "conductance_w_k = 0");
        let rows = calculate(&text, &inputs()).unwrap();
        check(&rows, "housing", "temperature_a", 340.);
        check(&rows, "housing", "temperature_b", 300.);
        let rebound = get(&rows, "buffer", "rebound_speed");
        assert!((0.0..=1.0).contains(&rebound));
        check(&rows, "buffer", "lost_energy", 1. - rebound * rebound);
        if c == 0. {
            check(&rows, "buffer", "contact_time", PI / 10.);
        }
        if (c - 40.).abs() < 1e-4 {
            assert!((rebound - (-2f64).exp()).abs() < 1e-6);
        }
    }
}

#[test]
fn missing_units_misspellings_unphysical_inputs_and_mixed_axis_types_fail_closed() {
    assert!(calculate(TEST, &Signals::new()).is_err());
    let mut linear = inputs();
    linear.insert("motor.0.peak".into(), ("N", 5.));
    assert!(calculate(TEST, &linear).unwrap_err().contains("N ≠ N m"));
    for (key, bad) in [
        ("ripple = 0.2", "ripple = 1"),
        ("modes = 4", "modes = 0"),
        ("sliding_coefficient = 0.3", "sliding_coefficient = 0.5"),
        ("compression_m = 0.1", "compression_m = 0.2"),
        ("gas_fraction = 0", "gas_fraction = 1"),
        ("length_m = 2", "length_m = nan"),
        ("hardness_pa = 1e9", "hardness_mpa = 1e3"),
        ("engagement_m = 0.02", "engagement_m = 0.02\nunused = 3"),
        ("exponent = 1\n", "exponent = 0\n"),
        ("tilt_rad = 0", "tilt_rad = 2"),
        ("reference_rad_s = 10", "reference_rad_s = 0"),
        ("equivalent_resistance_ohm = 2", "equivalent_resistance_ohm = -1"),
        ("temperature_a_k = 340", "temperature_a_k = 0"),
        ("mass_kg = 2", "mass_kg = -1"),
        ("closing_m_s = 1", "closing_m_s = 0"),
        ("series = \"62\"", "series = \"6205\""),
        ("series = \"62\"", "series = \"72B\""),
        ("seals = \"RS1\"", "seals = \"RSH2\""),
        ("mate = \"rack\"", "mate = \"wheel\""),
        ("tip_radius_m = 0.022", "tip_radius_m = 0.018"),
        ("carriages = 4", "carriages = 1.5"),
    ] {
        let text = TEST.replace(key, bad);
        assert_ne!(text, TEST, "{key}");
        assert!(calculate(&text, &inputs()).is_err(), "{bad}");
    }
}
