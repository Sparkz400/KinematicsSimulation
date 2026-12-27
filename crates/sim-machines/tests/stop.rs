//! The stop analysis (`sim_components::stop::study`) on every registered machine, each on a thread of its own: it
//! reports stops where the axes are fastest and where the energy is largest (no grid here), the worst of them with the
//! longest tool distance, with finite figures.

#[macro_use]
mod per_machine;
mod hand;

use sim_components::StopCategory;
use sim_components::stop::{Moment, study};
use sim_core::MachineEntry;

/// Three categories times the two endpoints and the nominal. Check the
/// selected maximum and its time against all nine independent studies.
/// There is no emergency rating on the hand-entered gearbox.
#[test]
fn gear_envelope_counts_all_categories_and_recomputes_each_motion() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = entry.config();
    let key = "drive.velocity_kp_nm_s_rad";
    let x = cfg.f64(key).unwrap();
    let row = sim_components::stop::gear_envelope(entry, &cfg, &cfg, 0, &[(key.into(), 0.99 * x, 1.01 * x)], &[])
        .unwrap()
        .remove(0);
    let mut peaks = Vec::new();
    for gain in [x, 0.99 * x, 1.01 * x] {
        let mut changed = cfg.clone();
        changed.set(key, gain.into()).unwrap();
        for n in 0..3 {
            for s in study(entry, &changed, StopCategory::from_number(n).unwrap(), 0).unwrap().stops {
                let p = s.gear[0].unwrap();
                peaks.push((p.torque, n, s.at, p.after));
            }
        }
    }
    assert_eq!(row.triggers, peaks.len());
    let p = row.peak.unwrap();
    assert!(peaks.contains(&(p.torque, row.category, row.trigger_s, p.after)));
    assert!(peaks.iter().all(|v| v.0 <= p.torque));
    assert_eq!(row.passed(), None);
}

/// NRK050-02-3 prints 11 N m continuous, 17.5 peak, 22.5 in an emergency.
/// The largest magnitude among -21, 22.5 and 12 is exactly at the emergency limit.
/// A hand-defined replacement, even one of the same ratio, has no published limit.
#[test]
fn gearbox_stops_use_the_emergency_column_and_never_the_cycle_rating() {
    use sim_components::stop::{GearPeak, gear_findings};
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = entry.config();
    let mut found = study(entry, &cfg, StopCategory::One, 4).unwrap();
    assert!(found.stops.iter().any(|s| s.gear[0].is_some_and(|p| p.torque > 0.0 && p.after >= 0.0)));
    let machine = (entry.build)(&cfg).unwrap();
    let row = |study: &sim_components::stop::Study, cfg: &sim_core::Config| {
        let resolved = sim_components::catalog::resolve(entry, cfg).unwrap();
        gear_findings(study, cfg, &resolved, machine.motors()).unwrap().remove(0)
    };
    assert_eq!(row(&found, &cfg).ok, None);
    cfg.set_text("parts.gearbox = \"NRK050-02-3\"").unwrap();
    found.stops.truncate(3);
    for (s, torque) in found.stops.iter_mut().zip([21., 22.5, 12.]) {
        s.gear[0] = Some(GearPeak { torque, after: 0.1 });
        s.ended = true;
        s.hard_stop = false;
    }
    let peak = row(&found, &cfg);
    assert_eq!((peak.value, peak.limit, peak.ok), (22.5, Some(22.5), Some(true)));
    let mut partial = found.clone();
    partial.stops[1].gear.clear();
    assert_ne!(row(&partial, &cfg).ok, Some(true));
    found.stops[0].gear[0].as_mut().unwrap().torque = 22.51;
    assert_eq!(row(&found, &cfg).ok, Some(false));
    found.stops[0].gear[0].as_mut().unwrap().torque = 1.;
    found.stops[0].ended = false;
    assert_eq!(row(&found, &cfg).ok, Some(false));
    assert_eq!(sim_components::catalog::emergency_torque(&cfg, "m", 5.), None);
}

fn the_stop_study_reports_the_worst_stop_on_every_machine(entry: &MachineEntry) {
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
}

per_machine!(the_stop_study_reports_the_worst_stop_on_every_machine);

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
    let mut cfg = hand::config(entry);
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

/// The whole cycle is studied, however long: the single axis goes 50 mm, waits for 65 s and only then runs at its cruise of
/// 1 m/s (0.05 m at up to 5 m/s^2 are not enough for it: sqrt(5 * 0.05) = 0.5 m/s). By hand on an OFF3 ramp of 1 s from
/// 314 rad/s: 314 * 0.02 / 5 = 1.256 m/s^2 at the carriage, 1 / (2 * 1.256) = 0.398 m. A study of the first minute alone found
/// a quarter of it. Drives that trip in the pass leave the rest of it unseen, and nothing passes.
#[test]
fn a_cycle_of_over_a_minute_is_studied_to_its_end() {
    let entry = sim_machines::find("single-axis").unwrap();
    let text = entry.default_config.replacen(
        "\n[[cycle.segment]]",
        "\n[[cycle.segment]]\ntarget = [2.15]\ndwell_s = 65.0\npayload = false\n\n[[cycle.segment]]",
        1,
    );
    let text = text.replace("pose = [0.1]", "pose = [2.1]").replace("\nstroke_m = 1.0", "\nstroke_m = 5.0");
    let text = text.replace("target = [0.9]", "target = [2.9]").replace("target = [0.1]", "target = [2.1]");
    let mut cfg = sim_components::load_config(entry, &text).unwrap();
    for set in ["drive.off3_ramp_s = 1.0", "drive.ss1_time_s = 10.0"] {
        cfg.set_text(set).unwrap();
    }
    sim_components::set_config_text(entry, &mut cfg, "ratings.max_stopping_distance_m = 10.0").unwrap();
    let found = study(entry, &cfg, StopCategory::One, 0).unwrap();
    let worst = &found.stops[found.worst];
    assert!(found.whole && worst.at > 65.0, "{worst:?}");
    assert!((worst.tool_distance - 0.398).abs() < 0.02 * 0.398, "{worst:?}");
    let passes = |found: &sim_components::stop::Study| found.verdicts.iter().all(|v| v.ok);
    assert!(passes(&found), "{:?}", found.verdicts);
    // An undervoltage limit above the bus voltage trips the drive at once.
    sim_components::set_config_text(entry, &mut cfg, "ratings.dc_link_undervoltage_v = 5000.0").unwrap();
    let cut = study(entry, &cfg, StopCategory::One, 0).unwrap();
    assert!(!cut.whole && !passes(&cut), "{:?}", cut.verdicts);
}

/// A machine that no longer travels but rings is followed until its swing stays within the standstill window, beyond the
/// time a travelling one gets (3.1 s here): the Delta H4 with twice its largest payload inertia and its least friction and
/// damping, its brakes holding at once (30 ms more of the drives damp it to 3.0 s), turns its tool to and fro by more than
/// 1 mrad for 3.7 s. It was `ended: false`, as at the machine's worst corner
/// (3.004 s), where `safety` gave no distance.
#[test]
fn a_ringing_tool_is_followed_until_it_stands() {
    let entry = sim_machines::find("delta-h4").unwrap();
    let mut cfg = entry.config();
    for edit in [
        "tool.payload_inertia_kgm2 = 0.04",
        "tool.inertia_kgm2 = 0.006",
        "joint.friction_coulomb_nm = 0.15",
        "joint.friction_viscous_nm_s_rad = 0.03",
        "gearbox.damping_nm_s_rad = 4.0",
        "plate.amplifier_stiffness_nm_rad = 1500.0",
        "plate.amplifier_damping_nm_s_rad = 0.1",
        "motor.friction_coulomb_nm = 0.03",
        "motor.friction_viscous_nm_s_rad = 1.2e-4",
        "motor.friction_breakaway_nm = 0.05",
        "gearbox.no_load_torque_nm = 0.7",
        "brake.engage_delay_s = 0.0",
    ] {
        cfg.set_text(edit).unwrap();
    }
    let found = study(entry, &cfg, StopCategory::One, 5).unwrap();
    let longest = found.stops.iter().map(|s| s.time).fold(0.0, f64::max);
    println!("longest {longest} s");
    assert!(found.stops.iter().all(|s| s.ended && !s.hard_stop), "{:?}", found.stops);
    assert!(longest > 3.1, "{longest}");
}
