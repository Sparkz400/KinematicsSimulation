//! The distance a protective device has to stand from the danger, from the time the machine needs to stop (`stop::study`),
//! after ISO 13855:2010: S = K T + C. The 2024 edition changed terms of it (reportedly a two-hand control's supplement from
//! 250 to 550 mm and a scanner's field without the height's deduction): this module calculates the 2010 edition only.
//! A design aid, no proof of safety: the standard wants the stopping time measured on the machine.

use crate::finding::{Finding, Findings};
use crate::practice::{choice, number, value};
use crate::{StopCategory, stop};
use sim_core::{Config, ConfigError, MachineEntry};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Device {
    LightCurtain,
    Scanner,
    TwoHand,
    Guard,
}

/// `safety.device`, in the order of `Device`.
pub const DEVICES: [&str; 4] = ["light-curtain", "scanner", "two-hand", "guard"];
const ORDER: [Device; 4] = [Device::LightCurtain, Device::Scanner, Device::TwoHand, Device::Guard];

/// The minimum distance, m, for the time `t` (s) from the reach to the standstill. `d` is the detection capability, `h` the
/// height of a scanner's field and `reach` how far a hand gets through a guard's opening, all in m. `None` for a detection
/// capability above 70 mm, which the formulas do not cover, or a field higher than 1 m, under which one can crawl.
///
/// ISO 13855:2010 in mm and s: a curtain across the approach, d up to 40 mm: S = 2000 T + 8 (d - 14), at least 100; where
/// that is above 500, S = 1600 T + 8 (d - 14), at least 500. d above 40 mm: S = 1600 T + 850. A field along the approach:
/// S = 1600 T + (1200 - 0.4 H), the supplement at least 850. A two-hand control: S = 1600 T + 250, at least 100. A guard
/// without locking: S = 1600 T + C, C the reach through its opening.
pub fn distance(device: Device, t: f64, d: f64, h: f64, reach: f64) -> Option<f64> {
    let walk = 1.6 * t;
    match device {
        // The least distances below would hide a stop that never ends.
        _ if t.is_nan() => None,
        Device::LightCurtain | Device::Scanner if d > 0.070 => None,
        Device::LightCurtain if d > 0.040 => Some(walk + 0.850),
        Device::LightCurtain => {
            let c = (8.0 * (d - 0.014)).max(0.0);
            let near = (2.0 * t + c).max(0.100);
            Some(if near > 0.500 { (walk + c).max(0.500) } else { near })
        }
        Device::Scanner => (h <= 1.0).then(|| walk + (1.200 - 0.4 * h).max(0.850)),
        Device::TwoHand => Some((walk + 0.250).max(0.100)),
        Device::Guard => Some(walk + reach),
    }
}

/// The lowest a scanner's field may lie for its detection capability, m: H = 15 (d - 50 mm).
pub fn least_field_height(d: f64) -> f64 {
    (15.0 * (d - 0.050)).max(0.0)
}

/// The cycle stopped at `grid` moments beside the fastest ones, and the distance for the longest of the stops.
pub fn study(entry: &MachineEntry, cfg: &Config, grid: usize) -> Result<Findings, ConfigError> {
    let device = ORDER[choice(cfg, "safety.device", &DEVICES)?];
    let [d, h, reach, mounted] = {
        let mut v = [0.0; 4];
        let keys = ["detection_capability_m", "field_height_m", "guard_reach_m", "distance_m"];
        for (v, key) in v.iter_mut().zip(keys) {
            *v = number(cfg, &format!("safety.{key}"), 0.0)?;
        }
        v
    };
    let invalid = |key: &str| ConfigError::Invalid(key.into());
    let category = value(cfg, "safety.stop_category")?
        .as_integer()
        .and_then(|c| StopCategory::from_number(u8::try_from(c).ok()?))
        .ok_or_else(|| invalid("safety.stop_category"))?;
    if distance(device, 0.0, d, h, reach).is_none() {
        return Err(invalid(if d > 0.070 { "safety.detection_capability_m" } else { "safety.field_height_m" }));
    }
    let responses = ["device_response_s", "controller_response_s", "drive_response_s"];
    let mut found = Findings::new("safety-title");
    let mut response = 0.0;
    for (key, quantity) in responses.into_iter().zip(["device_response", "controller_response", "drive_response"]) {
        let t = number(cfg, &format!("safety.{key}"), 0.0)?;
        found.rows.push(Finding::new(quantity, "", t, "s"));
        response += t;
    }
    let stops = stop::study(entry, cfg, category, grid)?;
    let angle = !(entry.build)(&crate::catalog::resolve(entry, cfg)?)?.axes().iter().any(|a| a.unit == "m");
    let longest = stops.stops.iter().max_by(|a, b| a.time.total_cmp(&b.time)).ok_or_else(|| invalid("cycle"))?;
    let travel = stops.stops.iter().map(|s| s.tool_distance).fold(0.0, f64::max);
    // A stop cut short by its horizon, or by an end stop, has no stopping time to build a distance on.
    let ended = stops.stops.iter().all(|s| s.ended && !s.hard_stop);
    let stopping = if ended { longest.time } else { f64::NAN };
    let total = response + stopping;
    let needed = distance(device, total, d, h, reach).unwrap_or(f64::NAN);
    found.rows.push(Finding::new("stopping_time", "", stopping, "s"));
    found.rows.push(Finding::new("total_stopping_time", "", total, "s"));
    found.rows.push(Finding::new("travel_while_stopping", "", travel, if angle { "rad" } else { "m" }));
    if device == Device::Scanner {
        found.rows.push(Finding::new("field_height", "", h, "m").at_least(least_field_height(d) - 1e-9));
    }
    found.rows.push(Finding::new("safety_distance", DEVICES[device as usize], needed, "m"));
    if mounted > 0.0 {
        found.rows.push(Finding::new("mounted_distance", "", mounted, "m").at_least(needed));
    }
    if !ended {
        found.rows.push(Finding { ok: Some(false), ..Finding::new("stop_ends", "", 0.0, "") });
        found.note("safety-not-stopped", "");
    } else {
        found.note("safety-longest-stop", format!("{:.3} s", longest.at));
    }
    found.note("safety-no-proof", "");
    found.note("safety-edition", "");
    Ok(found)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand, T = 0.2 s, 14 mm: 2000 * 0.2 + 0 = 400 mm. 30 mm: 400 + 8 * 16 = 528 mm > 500, so 1600 * 0.2 + 128 = 448,
    /// at least 500 mm. T = 0.4 s, 30 mm: 2000 * 0.4 + 128 = 928 > 500: 640 + 128 = 768 mm. T = 0.02 s, 14 mm: 40, at
    /// least 100 mm. 50 mm: 320 + 850 = 1170 mm. A scanner at 0.3 m: 320 + 1200 - 120 = 1400 mm; at 1 m: 1200 - 400 = 800,
    /// at least 850: 1170 mm. Two hands: 320 + 250 = 570 mm. A guard with 120 mm of reach: 320 + 120 = 440 mm. The least
    /// height for 70 mm: 15 * 20 = 300 mm.
    #[test]
    fn distances_are_the_standards_formulas() {
        let mm = |device, t, d: f64, h: f64, reach: f64| {
            distance(device, t, d / 1e3, h / 1e3, reach / 1e3).map(|s| (1e3 * s * 1e6).round() / 1e6)
        };
        assert_eq!(mm(Device::LightCurtain, 0.2, 14.0, 0.0, 0.0), Some(400.0));
        assert_eq!(mm(Device::LightCurtain, 0.2, 30.0, 0.0, 0.0), Some(500.0));
        assert_eq!(mm(Device::LightCurtain, 0.4, 30.0, 0.0, 0.0), Some(768.0));
        assert_eq!(mm(Device::LightCurtain, 0.02, 10.0, 0.0, 0.0), Some(100.0));
        assert_eq!(mm(Device::LightCurtain, 0.2, 50.0, 0.0, 0.0), Some(1170.0));
        assert_eq!(mm(Device::LightCurtain, 0.2, 80.0, 0.0, 0.0), None);
        assert_eq!(mm(Device::Scanner, 0.2, 50.0, 300.0, 0.0), Some(1400.0));
        assert_eq!(mm(Device::Scanner, 0.2, 50.0, 1000.0, 0.0), Some(1170.0));
        assert_eq!(mm(Device::Scanner, 0.2, 50.0, 1100.0, 0.0), None);
        assert_eq!(mm(Device::TwoHand, 0.2, 0.0, 0.0, 0.0), Some(570.0));
        assert_eq!(mm(Device::Guard, 0.2, 0.0, 0.0, 120.0), Some(440.0));
        assert!((least_field_height(0.070) - 0.300).abs() < 1e-12);
    }
}
