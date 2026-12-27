//! The study of a protective device's distance (`sim_components::safety::study`), against hand values. Written for what the
//! mutation run of 24 December 2026 found that no test noticed.

use sim_components::finding::Findings;
use sim_components::{safety, set_config_text};
use sim_core::ConfigError;
use sim_machines::find;

/// The study of the single axis with `texts` set, on the cycle's fastest moments alone.
fn study(texts: &[&str]) -> Result<Findings, ConfigError> {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    for text in texts {
        set_config_text(entry, &mut cfg, text).unwrap();
    }
    safety::study(entry, &cfg, 0, false)
}

/// Each device's formula on the time the study found, T: a two-hand control 1.6 T + 0.25 m, in the 2024 edition 0.55 m; a
/// scanner's field at 0.3 m of height 1.6 T + 1.2 - 0.4 * 0.3 = 1.6 T + 1.08 m, in 2024 1.2 m; a guard one reaches 0.12 m through
/// 1.6 T + 0.12 m; a curtain up to 1.65 m with the danger at 1.3 m 1.6 T + 0.65 m, for reaching over it.
#[test]
fn the_study_takes_the_device_and_the_edition_the_config_names() {
    let scanner =
        ["safety.device = \"scanner\"", "safety.detection_capability_m = 0.07", "safety.field_height_m = 0.3"];
    let newer = "safety.edition = \"2024\"";
    let hands = "safety.device = \"two-hand\"";
    let guard = ["safety.device = \"guard\"", "safety.guard_reach_m = 0.12"];
    let over = ["safety.device = \"light-curtain\"", "safety.curtain_top_m = 1.65", "safety.hazard_height_m = 1.3"];
    for (texts, device, supplement) in [
        (&[hands][..], "two-hand", 0.25),
        (&[hands, newer], "two-hand", 0.55),
        (&scanner, "scanner", 1.08),
        (&[scanner[0], scanner[1], scanner[2], newer], "scanner", 1.2),
        (&guard, "guard", 0.12),
        (&over, "light-curtain", 0.65),
    ] {
        let found = study(texts).unwrap();
        let of = |quantity: &str, id: &str| found.get(quantity, id).map(|r| r.value);
        let (t, s) = (of("total_stopping_time", "").unwrap(), of("safety_distance", device).unwrap());
        assert!((s - 1.6 * t - supplement).abs() < 1e-12 && t > 0.0, "{texts:?}: {s} {t}");
        assert_eq!(of("reach_over", ""), (device == "light-curtain").then_some(0.65), "{texts:?}");
        // The least height of a field is the 2010 edition's: 15 (70 - 50) = 300 mm.
        let height = found.get("field_height", "").map(|r| (r.ok, r.limit.map(|l| (l * 1e3).round())));
        assert_eq!(height, (texts == scanner).then_some((Some(true), Some(300.0))), "{texts:?}");
    }
    let low = study(&[scanner[0], scanner[1], "safety.field_height_m = 0.29"]).unwrap();
    assert_eq!(low.get("field_height", "").unwrap().ok, Some(false));
    // What the formulas do not cover is refused by the value that is to blame; 1 m of height is still covered.
    let refused = |texts: &[&str]| study(texts).unwrap_err().detail().to_string();
    assert_eq!(
        refused(&[scanner[0], "safety.field_height_m = 1.0", "safety.detection_capability_m = 0.08"]),
        "safety.detection_capability_m"
    );
    assert_eq!(refused(&[scanner[0], scanner[1], "safety.field_height_m = 1.1"]), "safety.field_height_m");
    assert_eq!(refused(&[scanner[0], "safety.detection_capability_m = 0.08"]), "safety.detection_capability_m");
}

/// What the brake holds is judged with the distance: upright, 6 kg * 9.80665 * 0.0198944 m / 5 = 0.2341 N m (the pulley's
/// 25 teeth of 5 mm over 2 pi) against 0.8 * 3.3 N m / 1.3 = 2.0308 N m, as in `practice.rs`; lying there is nothing to hold and nothing said of it.
#[test]
fn the_study_judges_the_holding_brake_where_gravity_pulls() {
    let of = |texts: &[&str]| study(texts).unwrap().rows.into_iter().find(|r| r.quantity == "brake_load");
    assert!(of(&[]).is_none());
    let up = of(&["geometry.incline_deg = 90.0"]).unwrap();
    assert!((up.value - 0.2341).abs() < 1e-3 && (up.limit.unwrap() - 2.0308).abs() < 1e-4, "{up:?}");
    assert!(up.ok == Some(true) && up.unit == "N m", "{up:?}");
    // A thousandth of what the brake may carry is nothing: 0.2341 sin(0.25 deg) = 0.00102 N m against 0.00203, and at
    // 0.75 deg 0.00306.
    assert!(of(&["geometry.incline_deg = 0.25"]).is_none() && of(&["geometry.incline_deg = 0.75"]).is_some());
    // What the reserve was taken as is named with the load it was taken for, and not without.
    let assumed = |texts: &[&str]| {
        let found = study(texts).unwrap();
        found.notes.iter().find(|n| n.0 == "practice-assumed").unwrap().1.contains("safety.brake_reserve")
    };
    assert!(assumed(&["geometry.incline_deg = 90.0"]) && !assumed(&[]));
}

/// A height of the hazard of 0 is none given, as practice.toml has it: up to 1.6 m a curtain is reached over by 0.75 m at worst,
/// and on the floor, where 0 was taken to be, by nothing. The study says which height it took, and names no value of 0 as one.
/// Without the curtain's own height it says that reaching over is open, and of a device one cannot reach over nothing.
#[test]
fn a_hazard_height_of_nought_is_none_given() {
    let top = "safety.curtain_top_m = 1.6";
    for texts in [&[top][..], &[top, "safety.hazard_height_m = 0.0"]] {
        let found = study(texts).unwrap();
        assert_eq!(found.get("reach_over", "").unwrap().value, 0.75, "{texts:?}");
        let s = found.get("safety_distance", "light-curtain").unwrap().value;
        assert!((s - 1.6 * found.get("total_stopping_time", "").unwrap().value - 0.75).abs() < 1e-12, "{s}");
        assert!(found.notes.iter().any(|n| n.0 == "safety-hazard-height"));
        assert!(!found.csv().contains("hazard_height_m"), "{}", found.csv());
        assert!(found.notes.iter().all(|n| n.0 != "safety-reach-over-open" && !n.1.contains("hazard_height_m")));
    }
    let known = study(&[top, "safety.hazard_height_m = 1.0"]).unwrap();
    assert_eq!(known.get("reach_over", "").unwrap().value, 0.0);
    let open = |f: &Findings| f.notes.iter().any(|n| n.0 == "safety-reach-over-open");
    assert!(known.notes.iter().all(|n| n.0 != "safety-hazard-height") && !open(&known));
    let bare = study(&[]).unwrap();
    assert!(open(&bare) && bare.notes.iter().all(|n| n.0 != "safety-hazard-height"));
    // Nothing mounted, nothing to judge its distance by; how far the axis travels is in its own unit.
    assert!(bare.get("mounted_distance", "").is_none());
    assert_eq!(bare.get("travel_while_stopping", "").unwrap().unit, "m");
    assert!(!open(&study(&["safety.device = \"two-hand\""]).unwrap()));
}

/// The distance is that of the brake's delay whatever effects.brake_delay says, which the shipped config has off, and the study
/// says that it counted it. The bounds of the worst stop have the delay in them.
#[test]
fn the_brake_s_delay_counts_with_its_switch_off() {
    let entry = find("single-axis").unwrap();
    assert_eq!(entry.config().bool("effects.brake_delay"), Ok(false));
    let zero = "safety.stop_category = 0";
    let (off, on) = (study(&[zero]).unwrap(), study(&[zero, "effects.brake_delay = true"]).unwrap());
    assert_eq!(off.rows, on.rows);
    let said = |f: &Findings| f.notes.iter().any(|n| n.0 == "stop-brake-delay-counted");
    assert!(said(&off) && !said(&on));
    // 30 ms more at 1 m/s.
    let none = study(&[zero, "brake.engage_delay_s = 0.0"]).unwrap();
    let travel = |f: &Findings| f.get("travel_while_stopping", "").unwrap().value;
    assert!((travel(&off) - travel(&none) - 0.03).abs() < 0.0105, "{} {}", travel(&off), travel(&none));
    assert!(none.notes.iter().any(|n| n.0 == "stop-brake-no-delay"));
    let bounds = sim_components::stop::stop_bounds(entry, &entry.config()).unwrap();
    assert!(bounds.contains(&("brake.engage_delay_s".to_string(), 0.01, 0.06)), "{bounds:?}");
}

/// A stop that ends in an end stop has no stopping time: on an OFF3 ramp of 4 s (SS1's timer out of its way) the axis runs on
/// into the end of its stroke of 1 m, as in `stop.rs`, and stands there. No distance follows from that, and a device mounted
/// 10 m away does not pass.
#[test]
fn a_stop_cut_short_by_an_end_stop_gives_no_distance() {
    let found = study(&["drive.off3_ramp_s = 4.0", "drive.ss1_time_s = 10.0", "safety.distance_m = 10.0"]).unwrap();
    assert_eq!(found.get("stop_ends", "").map(|r| r.ok), Some(Some(false)), "{}", found.csv());
    assert!(found.get("safety_distance", "light-curtain").unwrap().value.is_nan());
    assert_eq!(found.get("mounted_distance", "").unwrap().ok, Some(false));
}
