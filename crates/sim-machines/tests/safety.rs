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
    // What the formulas do not cover is refused by the value that is to blame.
    let refused = |texts: &[&str]| study(texts).unwrap_err().detail().to_string();
    assert_eq!(refused(&[scanner[0], scanner[1], "safety.field_height_m = 1.1"]), "safety.field_height_m");
    assert_eq!(refused(&[scanner[0], "safety.detection_capability_m = 0.08"]), "safety.detection_capability_m");
}

/// What the brake holds is judged with the distance: upright, 6 kg * 9.80665 * 0.0198944 m / 5 = 0.2341 N m (the pulley's
/// 25 teeth of 5 mm over 2 pi) against 0.8 * 1 N m / 1.3 = 0.6154 N m, as in `practice.rs`; lying there is nothing to hold and nothing said of it.
#[test]
fn the_study_judges_the_holding_brake_where_gravity_pulls() {
    let of = |texts: &[&str]| study(texts).unwrap().rows.into_iter().find(|r| r.quantity == "brake_load");
    assert!(of(&[]).is_none());
    let up = of(&["geometry.incline_deg = 90.0"]).unwrap();
    assert!((up.value - 0.2341).abs() < 1e-3 && (up.limit.unwrap() - 0.6154).abs() < 1e-4, "{up:?}");
    assert!(up.ok == Some(true) && up.unit == "N m", "{up:?}");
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
