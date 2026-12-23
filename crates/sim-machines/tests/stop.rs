//! The stop analysis (`sim_components::stop::study`) on every registered machine, each on a thread of its own: it
//! reports stops where the axes are fastest and where the energy is largest (no grid here), the worst of them with the
//! longest tool distance, with finite figures.

use sim_components::StopCategory;
use sim_components::stop::{Moment, study};
use sim_machines::MACHINES;

#[test]
fn the_stop_study_reports_the_worst_stop_on_every_machine() {
    std::thread::scope(|scope| {
        for entry in MACHINES {
            scope.spawn(move || {
                let found = study(entry, &entry.config(), StopCategory::One, 0).unwrap();
                let id = entry.id;
                // Where an axis is fastest and the energy largest at the same moment, the stop there is named once.
                let chosen = |s: &&sim_components::stop::Stop| matches!(s.moment, Moment::Fastest(_) | Moment::Energy);
                assert!(!found.stops.is_empty() && found.stops.iter().all(|s| chosen(&s)), "{id}: {:?}", found.stops);
                let worst = &found.stops[found.worst];
                assert!(found.stops.iter().all(|s| s.tool_distance <= worst.tool_distance), "{id}: not the worst");
                for s in &found.stops {
                    let figures = [s.tool_distance, s.time, s.peak_deceleration, s.peak_dc_voltage, s.resistor_energy];
                    assert!(figures.iter().chain(&s.axis_distance).all(|v| v.is_finite() && *v >= 0.0), "{id}: {s:?}");
                }
                assert!(worst.tool_distance > 0.0 && worst.time > 0.0, "{id}: {worst:?}");
                assert!(found.verdicts.iter().all(|v| v.check != "stopping-distance"), "{id}: no rating, no verdict");
            });
        }
    });
}

/// The worst stop is judged against `ratings.max_stopping_distance_m` on a machine with an axis in m and against
/// `ratings.max_stopping_angle_rad` on one without (the rotary table, in rad): never a rad distance against a metre limit.
#[test]
fn the_stopping_distance_is_judged_in_the_machine_s_unit() {
    let limits = "
[ratings]
max_stopping_distance_m = 1.0e-9
max_stopping_angle_rad = 10.0
";
    for (id, limit, ok) in [("rotary-table", 10.0, true), ("single-axis", 1e-9, false)] {
        let entry = sim_machines::find(id).unwrap();
        let cfg = sim_components::load_config(
            entry,
            &entry.default_config.replacen(
                "
[ratings]",
                limits,
                1,
            ),
        )
        .unwrap();
        let found = study(entry, &cfg, StopCategory::One, 0).unwrap();
        let judged: Vec<_> = found.verdicts.iter().filter(|v| v.check == "stopping-distance").collect();
        assert_eq!(judged.len(), 1, "{id}: {:?}", found.verdicts);
        let worst = found.stops[found.worst].tool_distance;
        assert!(judged[0].limit == limit && judged[0].value == worst && judged[0].ok == ok, "{id}: {:?}", judged[0]);
        assert!(worst > 1e-9 && worst < 10.0, "{id}: {worst}");
    }
}

/// A stop that runs into an end stop fails `stopping-distance` whatever its distance: the end stop cut it short. The
/// single axis (stroke 0 to 1 m, its cycle from 0.1 m to 0.9 m at up to 1 m/s) stopped by category 1 on an OFF3 ramp of
/// 4 s, forty times the shipped one (SS1's timer moved out of its way), runs on into an end of its stroke. The limit, 10 m, is far beyond any distance the stroke allows, so only the end stop fails it.
#[test]
fn a_stop_into_an_end_stop_fails_the_stopping_distance() {
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("drive.off3_ramp_s = 4.0").unwrap();
    cfg.set_text("drive.ss1_time_s = 10.0").unwrap();
    sim_components::set_config_text(entry, &mut cfg, "ratings.max_stopping_distance_m = 10.0").unwrap();
    let found = study(entry, &cfg, StopCategory::One, 0).unwrap();
    assert!(found.stops.iter().any(|s| s.hard_stop), "{:?}", found.stops);
    let judged = found.verdicts.iter().find(|v| v.check == "stopping-distance").unwrap();
    assert!(judged.value < judged.limit && !judged.ok, "{judged:?}");
}

/// A stop is followed until the machine stands, however long its ramp. The single axis (pulley 20 mm, gearbox 5:1,
/// rated speed 314 rad/s) with a stroke of 5 m, its shuttle moved to 2.1 to 2.9 m so that no end stop is in the way
/// either way, stopped by category 1 on an OFF3 ramp
/// of 5 s (SS1's timer out of its way) from 1 m/s, its cruise (250 rad/s at the motor): the ramp brakes the motor at
/// 314 / 5 = 62.8 rad/s^2, the carriage at 62.8 * 0.02 / 5 = 0.2512 m/s^2, so it stands after 1 / 0.2512 = 3.981 s and
/// 1 / (2 * 0.2512) = 1.990 m (the stop time ends where it is below 10 mm/s, 0.04 s earlier; with
/// `safety.standstill_speed_m_s` at 0.1 m/s it ends another 0.09 / 0.2512 = 0.358 s earlier). Followed for
/// 3 s at most, as before, it had come 1 * 3 - 0.2512 * 9 / 2 = 1.870 m.
#[test]
fn a_stop_on_a_five_second_ramp_is_followed_until_it_stands() {
    let entry = sim_machines::find("single-axis").unwrap();
    let text = entry.default_config.replace("pose = [0.1]", "pose = [2.1]");
    let text = text.replace("target = [0.9]", "target = [2.9]").replace("target = [0.1]", "target = [2.1]");
    let mut cfg = sim_components::load_config(entry, &text).unwrap();
    cfg.set_text("drive.off3_ramp_s = 5.0").unwrap();
    cfg.set_text("drive.ss1_time_s = 10.0").unwrap();
    cfg.set_text("geometry.stroke_m = 5.0").unwrap();
    sim_components::set_config_text(entry, &mut cfg, "ratings.max_stopping_distance_m = 10.0").unwrap();
    let found = study(entry, &cfg, StopCategory::One, 0).unwrap();
    let worst = &found.stops[found.worst];
    assert!(found.stops.iter().all(|s| s.ended && !s.hard_stop), "{:?}", found.stops);
    assert!((worst.tool_distance - 1.990).abs() < 0.01 * 1.990, "{worst:?}");
    assert!((worst.time - 3.981).abs() < 0.02 * 3.981, "{worst:?}");
    assert!(found.verdicts.iter().find(|v| v.check == "stopping-distance").unwrap().ok, "{:?}", found.verdicts);
    let slowest = worst.time;
    sim_components::set_config_text(entry, &mut cfg, "safety.standstill_speed_m_s = 0.1").unwrap();
    let sooner = study(entry, &cfg, StopCategory::One, 0).unwrap();
    let earlier = slowest - sooner.stops[sooner.worst].time;
    assert!((earlier - 0.358).abs() < 0.05 * 0.358, "{earlier}");
}

/// A stop that does not end within its horizon is flagged and fails `stopping-distance`, never passes on the distance
/// it had come to. The single axis without friction and without its holding brake, its torque off at once (category 0),
/// coasts on at its speed over a stroke of 1 km: the horizon (3 s here: its ramps are short) ends it still moving. Its
/// DC link, which no coasting stop charges, fails `stop-dc-link` for the same reason: no trip, but no end either.
#[test]
fn a_stop_that_does_not_end_is_flagged_and_fails_the_stopping_distance() {
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = entry.config();
    for key in ["guide_friction", "load_dependent_friction", "motor_friction", "holding_brake"] {
        cfg.set_text(&format!("effects.{key} = false")).unwrap();
    }
    cfg.set_text("geometry.stroke_m = 1000.0").unwrap();
    sim_components::set_config_text(entry, &mut cfg, "ratings.max_stopping_distance_m = 1000.0").unwrap();
    let found = study(entry, &cfg, StopCategory::Zero, 0).unwrap();
    assert!(found.stops.iter().any(|s| !s.ended), "{:?}", found.stops);
    let judged = found.verdicts.iter().find(|v| v.check == "stopping-distance").unwrap();
    assert!(judged.value < judged.limit && !judged.ok, "{judged:?}");
    let link = found.verdicts.iter().find(|v| v.check == "stop-dc-link").unwrap();
    assert!(found.stops.iter().all(|s| !s.tripped) && link.value < link.limit && !link.ok, "{link:?}");
}
