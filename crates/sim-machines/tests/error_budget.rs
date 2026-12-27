//! Where the tool's error comes from (`sim_components::error_budget`), against hand calculations.

mod hand;

use sim_components::error_budget::{Bar, Budget, Moment, budget};
use sim_components::{Sim, load_config};
use sim_core::Config;
use sim_machines::{find, translations};

/// The belt axis with these effects and the loops' feedforward, nothing else.
fn only(effects: &[&str]) -> Config {
    only_of("single-axis", effects)
}

fn only_of(id: &str, effects: &[&str]) -> Config {
    let mut cfg = hand::config(find(id).unwrap());
    let all: Vec<String> = cfg.get("effects").unwrap().as_table().unwrap().keys().cloned().collect();
    for name in all {
        let kept = ["velocity_feedforward", "torque_feedforward", "fine_interpolation", "payload", "belt_damping"];
        let on = effects.contains(&name.as_str()) || kept.contains(&name.as_str());
        cfg.set(&format!("effects.{name}"), on.into()).unwrap();
    }
    cfg
}

fn of<'a>(b: &'a Budget, key: &str) -> &'a Moment {
    b.moments.iter().find(|m| m.key == key).unwrap()
}

fn bar<'a>(m: &'a Moment, cause: &str) -> &'a Bar {
    m.bars.iter().chain(&m.random).find(|b| b.cause == cause).unwrap()
}

/// By hand. The belt: the worst moment is that of the full acceleration, a = 10 m/s^2, where the carriage hangs back by
/// F / k = m a / k = a / w^2, w the mode with the pulley held at that place: within 6 % (the belt also rings a little). The
/// gearbox: M / K at the pulley's r = 20 mm, 6 kg * 10 m/s^2 * r^2 / 1e4 N m/rad = 2.4 um. Its play: half of 8.7e-4 rad on
/// the 20 mm, 8.7 um, on the loaded side. The second way to each bar agrees within a tenth, and the belt's lever, half as
/// stiff again, takes away the third that 1 / 1.5 says.
#[test]
fn belt_gearbox_and_play_are_what_they_come_to_by_hand() {
    let entry = find("single-axis").unwrap();
    let cfg = only(&["belt_stretch", "gearbox_backlash"]);
    let found = budget(entry, &cfg).unwrap();
    let m = of(&found, "error-in-motion");
    let machine = Sim::new(entry, &cfg).unwrap().machine;
    let w = std::f64::consts::TAU * machine.modes(&m.pose)[0].hz;
    let near = |cause: &str, hand: f64, share: f64| {
        let b = bar(m, cause);
        assert!((b.value / hand - 1.0).abs() < share, "{cause}: {:e} against {hand:e}", b.value);
        assert!((b.calculated.unwrap() / hand - 1.0).abs() < 0.1, "{cause}: {:?} against {hand:e}", b.calculated);
    };
    let axis = &machine.axes()[0];
    assert_eq!(axis.max_acc, 10.0);
    near("error-belt", 10.0 / (w * w), 0.2);
    near("error-gearbox-twist", 6.0 * 10.0 * 0.02 * 0.02 / 1e4, 0.08);
    near("error-backlash", 0.5 * 8.7e-4 * 0.02, 0.01);
    let belt = bar(m, "error-belt");
    let taken = belt.lever.as_ref().unwrap().change / belt.value;
    assert!((taken + 1.0 / 3.0).abs() < 0.05, "{taken}");
    let alone = budget(entry, &only(&["belt_stretch"])).unwrap();
    let belt = bar(of(&alone, "error-in-motion"), "error-belt").value;
    assert!((belt * w * w / 10.0 - 1.0).abs() < 0.06, "without play: {belt:e}");
}

/// The bars and the rest are the whole error, on a machine of one axis, on a gantry with its beam and its stand, and on a
/// delta; no cause is there twice, and the causes that swing are not among those with a sign.
#[test]
fn the_bars_and_the_rest_are_the_whole_error() {
    for id in ["single-axis", "t-gantry", "delta-d3"] {
        let entry = find(id).unwrap();
        let found = budget(entry, &entry.config()).unwrap();
        assert_eq!(found.moments.len(), 2, "{id}");
        for m in &found.moments {
            let sum: f64 = m.bars.iter().map(|b| b.value).sum();
            assert!(m.total > 0.0 && (sum + m.rest - m.total).abs() < 1e-12 * m.total.max(1.0), "{id}");
            let long: f64 = m.direction.iter().map(|x| x * x).sum::<f64>();
            assert!((long - 1.0).abs() < 1e-9);
            let mut names: Vec<_> = m.bars.iter().chain(&m.random).map(|b| b.cause).collect();
            let count = names.len();
            names.sort_unstable();
            names.dedup();
            assert!(names.len() == count && count >= 6, "{id}: {names:?}");
            for lang in ["en", "de"] {
                let tr = translations(lang, entry);
                assert!(names.iter().chain([&m.key]).all(|k| tr.tr(k) != *k), "{names:?}");
            }
        }
    }
    // The gantry's belts at rest hold the vertical axis: calculated from their stiffness within a tenth of the run, without
    // the gearboxes' play (with it the run without the belts' stretch stops on its other flank: 7.9e-5 m against 6.3e-5).
    let entry = find("t-gantry").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("effects.gearbox_backlash = false").unwrap();
    let found = budget(entry, &cfg).unwrap();
    let belt = bar(of(&found, "error-at-rest"), "error-belt");
    assert!((belt.calculated.unwrap() / belt.value - 1.0).abs() < 0.1, "{belt:?}");
}

/// The screw 10 K warm and fixed at x = 0: at the stop at x the tool is 11.5e-6 * 10 * x too far out, whatever else is there;
/// its lead error of 20 um/m comes on top as a bar of its own.
#[test]
fn heat_and_pitch_are_the_growth_and_the_table_at_the_place() {
    let entry = find("screw-axis").unwrap();
    let text = entry.default_config.replacen(
        "\n[effects]",
        "\n[effects]\nthermal_growth = true\nlead_error = true\n",
        1,
    ) + "\n[accuracy]\naxes = [{ axis = \"x\", drive = \"screw\", rise_k = 10.0, lead_error = [[0.0, 0.0], [0.8, 16.0e-6]] }]\n";
    let found = budget(entry, &load_config(entry, &text).unwrap()).unwrap();
    let m = of(&found, "error-at-rest");
    let x = m.pose[0];
    assert!(x > 0.05);
    for (cause, hand) in [("error-heat", 11.5e-6 * 10.0 * x), ("error-pitch", 20e-6 * x)] {
        // The error is the plan less the tool: too far out counts along -x.
        let value = bar(m, cause).value * -m.direction[0];
        assert!((value - hand).abs() < 1e-9, "{cause}: {value:e} against {hand:e} at {x} m");
    }
}

/// The screw axis on end, empty, at rest at x: the nut carries 15 kg * 9.81 m/s^2 on three springs in series, the shaft over
/// a = x + 0.1 m from its bearing (E A = 206 GPa * pi (21.744 mm)^2 / 4 = 7.650e7 N), the nut 2.889e8 and the bearing 7.5e8 N/m. At
/// 0.7 m: 147.1 N * (10.46 + 3.46 + 1.33) nm/N = 2.24 um, of which the shaft has 69 %. The run's bar and the second way both
/// give it, and with all three half as stiff again a third goes.
#[test]
fn the_screw_s_bar_has_its_shaft() {
    let entry = find("screw-axis").unwrap();
    let mut cfg = only_of("screw-axis", &["gravity", "joint_elasticity", "screw_stiffness_with_position"]);
    cfg.set_text("effects.payload = false").unwrap();
    cfg.set_text("slide.incline_deg = 90.0").unwrap();
    let found = budget(entry, &cfg).unwrap();
    let m = of(&found, "error-at-rest");
    let ea = 2.06e11 * std::f64::consts::PI * 0.021744f64.powi(2) / 4.0;
    let hand = 15.0 * 9.81 * ((m.pose[0] + 0.1) / ea + 1.0 / 2.889e8 + 1.0 / 7.5e8);
    let screw = bar(m, "error-screw");
    for value in [screw.value, screw.calculated.unwrap()] {
        assert!((value / hand - 1.0).abs() < 0.01, "{value:e} against {hand:e} at {:?}", m.pose);
    }
    let lever = screw.lever.as_ref().unwrap();
    assert!((lever.change / hand + 1.0 / 3.0).abs() < 0.01, "{lever:?}");
}

/// What the encoder's steps and the noise shake the axis by at a stop is in their own bars, and the swing beside them is the
/// machine's own: well below half of what they are together, as on the same axis without either. Taken from the full run
/// it would have both in it once more, at least their own size, and the scatter would be sqrt(2) times too large.
#[test]
fn the_scatter_counts_the_encoder_and_the_noise_once() {
    let entry = find("single-axis").unwrap();
    let shaken = budget(entry, &only(&["belt_stretch", "encoder_resolution", "sensor_noise"])).unwrap();
    let still = budget(entry, &only(&["belt_stretch"])).unwrap();
    let (m, alone) = (of(&shaken, "error-at-rest"), of(&still, "error-at-rest"));
    let (swing, own) = (bar(m, "error-swing").value, bar(alone, "error-swing").value);
    let shakes = ["error-encoder", "error-noise"].iter().map(|c| bar(m, c).value.powi(2)).sum::<f64>().sqrt();
    println!("{swing:e} {own:e} {shakes:e} {:e}", m.scatter());
    assert!(swing > 0.0 && swing < 0.4 * shakes && own < 0.4 * shakes, "{swing:e} {own:e} {shakes:e}");
    assert!((m.scatter() / shakes.hypot(swing) - 1.0).abs() < 1e-9, "{:e}", m.scatter());
}
