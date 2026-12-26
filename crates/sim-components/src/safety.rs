//! The distance a protective device has to stand from the danger, from the time the machine needs to stop (`stop::study`),
//! after ISO 13855: S = K T + C, with the supplements of its 2010 or its 2024 edition (`safety.edition`). And what gravity
//! asks of the holding brakes (`analysis::torque_at_rest`). A design aid, no proof of safety: the standard wants the
//! stopping time measured on the machine.

use crate::finding::{Finding, Findings};
use crate::practice::{choice, number, stop_category};
use crate::stop;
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

/// `safety.edition`: the edition of ISO 13855.
pub const EDITIONS: [&str; 2] = ["2010", "2024"];

/// How a device is chosen and mounted, all in m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layout {
    pub device: Device,
    /// The 2024 edition's supplements instead of the 2010 one's.
    pub newer: bool,
    /// The detection capability of a curtain or scanner.
    pub detects: f64,
    /// The height of a scanner's field.
    pub field_height: f64,
    /// How far a hand gets through a guard's opening.
    pub reach: f64,
    /// The supplement for reaching over a curtain's upper edge (`reaching_over`); 0 where it is not judged.
    pub over: f64,
    /// What the makers ask for on top.
    pub more: f64,
}

impl Layout {
    /// The minimum distance for the time `t` (s) from the reach to the standstill. `None` for a detection capability the
    /// formulas do not cover (above 70 mm, in the 2024 edition 120 mm), or a field higher than 1 m, under which one can crawl.
    ///
    /// ISO 13855:2010 in mm and s: a curtain across the approach, d up to 40 mm: S = 2000 T + 8 (d - 14), at least 100;
    /// where that is above 500, S = 1600 T + 8 (d - 14), at least 500. d above 40 mm: S = 1600 T + 850. Reaching over its
    /// upper edge: the same with C_RO for the supplement, and the larger of the two counts. A field along the approach:
    /// S = 1600 T + (1200 - 0.4 H), the supplement at least 850. A two-hand control: S = 1600 T + 250, at least 100. A guard
    /// without locking: S = 1600 T + C, C the reach through its opening.
    ///
    /// ISO 13855:2024 (DIN EN ISO 13855:2025-10) as DGUV FBHM-072 and dswerk.de reprint it: a curtain's supplement is
    /// 8 (d - 14) up to 40 mm, 12 (d - 40) + 208 up to 55 mm and 850 up to 120 mm; a field along the approach 1200, whatever
    /// its height; a two-hand control 550. No public source tells whether its walking and reaching speeds are chosen as in 2010:
    /// they are taken so here.
    pub fn distance(&self, t: f64) -> Option<f64> {
        let (walk, d) = (1.6 * t, self.detects);
        // The least distances below would hide a stop that never ends.
        if t.is_nan() {
            return None;
        }
        let across = |c: f64, least: f64| {
            let near = (2.0 * t + c).max(least);
            if near > 0.500 { (walk + c).max(0.500) } else { near }
        };
        let least = match self.device {
            Device::LightCurtain | Device::Scanner if d > if self.newer { 0.120 } else { 0.070 } => return None,
            Device::LightCurtain => {
                let through = if d <= 0.040 {
                    across((8.0 * (d - 0.014)).max(0.0), 0.100)
                } else if self.newer && d <= 0.055 {
                    walk + 12.0 * (d - 0.040) + 0.208
                } else {
                    walk + 0.850
                };
                through.max(if self.over > 0.0 { across(self.over, 0.0) } else { 0.0 })
            }
            Device::Scanner if self.field_height > 1.0 => return None,
            Device::Scanner if self.newer => walk + 1.200,
            Device::Scanner => walk + (1.200 - 0.4 * self.field_height).max(0.850),
            Device::TwoHand => (walk + if self.newer { 0.550 } else { 0.250 }).max(0.100),
            Device::Guard => walk + self.reach,
        };
        Some(least + self.more)
    }
}

/// The heights of a curtain's upper edge in `REACH_OVER`, mm.
const EDGES: [f64; 12] =
    [900.0, 1000.0, 1100.0, 1200.0, 1300.0, 1400.0, 1600.0, 1800.0, 2000.0, 2200.0, 2400.0, 2600.0];

/// ISO 13855:2010, Table 1, mm: the height of the hazard zone and the supplement C_RO for reaching over a curtain whose
/// upper edge is at each of `EDGES`. As the manuals of Schmersal (SLC/SLG 240 COM) and ReeR (Industrial Safety Guide)
/// reprint it; where they differ, the larger. The 2024 edition kept it (DGUV FBHM-072).
const REACH_OVER: [(f64, [f64; 12]); 15] = [
    (2600.0, [0.0; 12]),
    (2500.0, [400.0, 400.0, 350.0, 300.0, 300.0, 300.0, 300.0, 300.0, 250.0, 150.0, 100.0, 0.0]),
    (2400.0, [550.0, 550.0, 550.0, 500.0, 450.0, 450.0, 400.0, 400.0, 300.0, 250.0, 100.0, 0.0]),
    (2200.0, [800.0, 750.0, 750.0, 700.0, 650.0, 650.0, 600.0, 550.0, 400.0, 250.0, 0.0, 0.0]),
    (2000.0, [950.0, 950.0, 850.0, 850.0, 800.0, 750.0, 700.0, 550.0, 400.0, 0.0, 0.0, 0.0]),
    (1800.0, [1100.0, 1100.0, 950.0, 950.0, 850.0, 800.0, 750.0, 550.0, 0.0, 0.0, 0.0, 0.0]),
    (1600.0, [1150.0, 1150.0, 1100.0, 1000.0, 900.0, 850.0, 750.0, 450.0, 0.0, 0.0, 0.0, 0.0]),
    (1400.0, [1200.0, 1200.0, 1100.0, 1000.0, 900.0, 850.0, 650.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    (1200.0, [1200.0, 1200.0, 1100.0, 1000.0, 850.0, 800.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    (1000.0, [1200.0, 1150.0, 1050.0, 950.0, 750.0, 700.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    (800.0, [1150.0, 1050.0, 950.0, 800.0, 500.0, 450.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    (600.0, [1050.0, 950.0, 750.0, 550.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    (400.0, [900.0, 700.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    (200.0, [600.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    (0.0, [0.0; 12]),
];

/// The supplement C_RO, m, for reaching over a curtain whose upper edge is `top` over the floor to a hazard zone whose upper
/// edge is at `hazard`, or at the height that asks for most where that is not known. The table is not interpolated, as the
/// standard says: the next lower upper edge, and of the two heights around the hazard's the one that asks for more. `None`
/// below 0.9 m, over which one steps.
pub fn reaching_over(top: f64, hazard: Option<f64>) -> Option<f64> {
    let mm = |v: f64| (v * 1e4).round() / 10.0;
    let edge = EDGES.iter().rposition(|b| *b <= mm(top))?;
    let hazard = hazard.map(mm);
    // The rows go downwards: one counts where the hazard lies on it, or between it and the next one on either side.
    let around = |k: usize| {
        let above = k.checked_sub(1).map_or(f64::INFINITY, |k| REACH_OVER[k].0);
        let below = REACH_OVER.get(k + 1).map_or(f64::NEG_INFINITY, |r| r.0);
        hazard.is_none_or(|a| a == REACH_OVER[k].0 || (a > below && a < above && !REACH_OVER.iter().any(|r| r.0 == a)))
    };
    let of = REACH_OVER.iter().enumerate().filter(|(k, _)| around(*k)).map(|(_, r)| r.1[edge]);
    Some(of.fold(0.0, f64::max) / 1e3)
}

/// The lowest a scanner's field may lie for its detection capability, m: H = 15 (d - 50 mm).
pub fn least_field_height(d: f64) -> f64 {
    (15.0 * (d - 0.050)).max(0.0)
}

/// The cycle stopped at `grid` moments beside the fastest ones, and the distance for the longest of the stops; with `worst`
/// for the longest one within the bounds of what is uncertain (`stop::worst_case`).
pub fn study(entry: &MachineEntry, cfg: &Config, grid: usize, worst: bool) -> Result<Findings, ConfigError> {
    let device = ORDER[choice(cfg, "safety.device", &DEVICES)?];
    let newer = choice(cfg, "safety.edition", &EDITIONS)? == 1;
    let of = |key: &str| number(cfg, &format!("safety.{key}"), 0.0);
    let invalid = |key: &str| ConfigError::Invalid(key.into());
    let mounted = of("distance_m")?;
    let top = of("curtain_top_m")?;
    // 0 is none given, as for the curtain's own height: the height that asks for most then counts.
    let hazard = Some(of("hazard_height_m")?).filter(|height| *height > 0.0);
    let over = if device == Device::LightCurtain && top > 0.0 {
        Some(reaching_over(top, hazard).ok_or_else(|| invalid("safety.curtain_top_m"))?)
    } else {
        None
    };
    let layout = Layout {
        device,
        newer,
        detects: of("detection_capability_m")?,
        field_height: of("field_height_m")?,
        reach: of("guard_reach_m")?,
        over: over.unwrap_or(0.0),
        more: of("supplement_z_m")?,
    };
    let category = stop_category(cfg)?;
    if layout.distance(0.0).is_none() {
        let high = device == Device::Scanner && layout.field_height > 1.0;
        return Err(invalid(if high { "safety.field_height_m" } else { "safety.detection_capability_m" }));
    }
    let responses = ["device_response_s", "controller_response_s", "drive_response_s"];
    let mut found = Findings::new("safety-title");
    let mut response = 0.0;
    for (key, quantity) in responses.into_iter().zip(["device_response", "controller_response", "drive_response"]) {
        let t = of(key)?;
        found.rows.push(Finding::new(quantity, "", t, "s"));
        response += t;
    }
    let stops = stop::study(entry, cfg, category, grid)?;
    let (resolved, delay) = stop::with_brake_delay(entry, cfg)?;
    let machine = (entry.build)(&resolved)?;
    let unit = if machine.axes().iter().any(|a| a.unit == "m") { "m" } else { "rad" };
    let longest = stops.stops.iter().max_by(|a, b| a.time.total_cmp(&b.time)).ok_or_else(|| invalid("cycle"))?;
    let travel = stops.stops.iter().map(|s| s.tool_distance).fold(0.0, f64::max);
    // A stop cut short by its horizon, or by an end stop, has no stopping time to build a distance on.
    let mut ended = stops.whole && stops.stops.iter().all(|s| s.ended && !s.hard_stop);
    let time = |ended: bool, t: f64| if ended { t } else { f64::NAN };
    found.rows.push(Finding::new("stopping_time", "", time(ended, longest.time), "s"));
    found.rows.push(Finding::new("travel_while_stopping", "", travel, unit));
    let mut stopping = longest.time;
    let case = if worst { Some(stop::worst_case(entry, cfg, category, grid, &stops)?) } else { None };
    if let Some(case) = &case {
        (ended, stopping) = (case.ended, case.time);
        found.rows.push(Finding::new("stopping_time", "worst-case", time(ended, stopping), "s"));
        found.rows.push(Finding::new("travel_while_stopping", "worst-case", case.distance, unit));
    }
    let total = response + time(ended, stopping);
    let needed = layout.distance(total).unwrap_or(f64::NAN);
    found.rows.push(Finding::new("total_stopping_time", "", total, "s"));
    if device == Device::Scanner && !newer {
        let least = least_field_height(layout.detects) - 1e-9;
        found.rows.push(Finding::new("field_height", "", layout.field_height, "m").at_least(least));
    }
    if let Some(over) = over {
        found.rows.push(Finding::new("reach_over", "", over, "m"));
    }
    found.rows.push(Finding::new("safety_distance", DEVICES[device as usize], needed, "m"));
    if mounted > 0.0 {
        found.rows.push(Finding::new("mounted_distance", "", mounted, "m").at_least(needed));
    }
    let attached = crate::coupling::Attached::new(&resolved, &*machine)?.steady;
    for (k, torque) in crate::analysis::torque_at_rest(&*machine).into_iter().enumerate() {
        let (motor, torque) = (&machine.motors()[k], torque + attached[k]);
        if let Some(limit) = crate::analysis::brake_limit(&resolved, motor.id)?.filter(|limit| torque > 1e-3 * limit) {
            let unit = if machine.motor_linear(k) { "N" } else { "N m" };
            found.rows.push(Finding::new("brake_load", motor.id, torque, unit).at_most(limit));
        }
    }
    if !ended {
        found.rows.push(Finding { ok: Some(false), ..Finding::new("stop_ends", "", 0.0, "") });
        found.note(if stops.whole { "safety-not-stopped" } else { "stop-pass-cut" }, "");
    } else {
        found.note("safety-longest-stop", format!("{:.3} s", longest.at));
    }
    if let Some(case) = &case {
        stop::note_worst(&mut found, case);
    }
    if let Some((key, detail)) = delay {
        found.note(key, detail);
    }
    if over.is_some() && hazard.is_none() {
        found.note("safety-hazard-height", "");
    }
    if device == Device::LightCurtain && over.is_none() {
        found.note("safety-reach-over-open", "");
    }
    // What the device does not use is not named.
    let own: &[&str] = match device {
        Device::LightCurtain => &["detection_capability_m"],
        Device::Scanner => &["detection_capability_m", "field_height_m"],
        Device::TwoHand => &[],
        Device::Guard => &["guard_reach_m"],
    };
    let common = [
        "device",
        "edition",
        "supplement_z_m",
        "stop_category",
        "standstill_speed_m_s",
        "standstill_speed_rad_s",
        "standstill_window_m",
        "standstill_window_rad",
    ];
    let brakes = ["brake_reserve", "brake_torque_low_share"];
    let brakes = if found.rows.iter().any(|r| r.quantity == "brake_load") { &brakes[..] } else { &[] };
    let used = common[..2].iter().chain(own).chain(&responses).chain(&common[2..]).chain(brakes);
    crate::practice::assumed(&mut found, cfg, used.map(|key| format!("safety.{key}")));
    found.note("safety-no-proof", "");
    found.note(if newer { "safety-edition-2024" } else { "safety-edition" }, "");
    Ok(found)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn layout(device: Device) -> Layout {
        Layout { device, newer: false, detects: 0.014, field_height: 0.3, reach: 0.0, over: 0.0, more: 0.0 }
    }

    /// The table: a curtain up to 1.4 m, the hazard at 1.4 m: 850 mm. At 1.5 m the lower edge, 1.4 m, counts, and a
    /// hazard at 1.5 m takes the larger of 1.4 and 1.6 m (both 850). At 1.65 m the edge 1.6 m counts, between 1.0 and
    /// 1.2 m both are 0; at 1.3 m between 1.2 (0) and 1.4 m (650) 650. Not known: the column's most, 750. Below 0.9 m
    /// one steps over.
    /// T = 0.3 s with 850 mm: 2000 * 0.3 + 850 > 500, so 1600 * 0.3 + 850 = 1330 mm against 1600 * 0.3 = 480, at least 500,
    /// through the field: 1330. T = 0.05 s with 300 mm: 100 + 300 = 400 mm against 100.
    #[test]
    fn reaching_over_the_curtain_can_ask_for_more() {
        assert_eq!(reaching_over(1.4, Some(1.4)), Some(0.850));
        assert_eq!(reaching_over(1.5, Some(1.5)), Some(0.850));
        assert_eq!(reaching_over(1.65, Some(1.1)), Some(0.0));
        assert_eq!(reaching_over(1.65, Some(1.3)), Some(0.650));
        assert_eq!(reaching_over(1.65, None), Some(0.750));
        assert_eq!((reaching_over(0.85, Some(1.0)), reaching_over(3.0, Some(1.0))), (None, Some(0.0)));
        let over = |c, t: f64| Layout { over: c, ..layout(Device::LightCurtain) }.distance(t).unwrap();
        assert!((over(0.850, 0.3) - 1.330).abs() < 1e-12 && (over(0.0, 0.3) - 0.500).abs() < 1e-12);
        assert!((over(0.300, 0.05) - 0.400).abs() < 1e-12);
    }

    /// The 2024 edition, T = 0.3 s: the example of DGUV FBHM-072 with 55 mm: 12 * 15 + 208 = 388, 480 + 388 and its two
    /// supplements of 50 and 55 mm = 973 mm. 70 mm: 480 + 850 = 1330 mm; 130 mm is not covered. A field along the floor:
    /// 480 + 1200 = 1680 mm at any height. Two hands: 480 + 550 = 1030 mm. Up to 40 mm nothing changed.
    #[test]
    fn the_newer_edition_has_its_own_supplements() {
        let s = |device, d: f64, more| {
            Layout { newer: true, detects: d, more, ..layout(device) }.distance(0.3).map(|s| (1e6 * s).round() / 1e3)
        };
        assert_eq!(s(Device::LightCurtain, 0.055, 0.105), Some(973.0));
        assert_eq!((s(Device::LightCurtain, 0.070, 0.0), s(Device::LightCurtain, 0.130, 0.0)), (Some(1330.0), None));
        assert_eq!((s(Device::Scanner, 0.070, 0.0), s(Device::TwoHand, 0.0, 0.0)), (Some(1680.0), Some(1030.0)));
        let of = |newer| Layout { newer, detects: 0.030, ..layout(Device::LightCurtain) }.distance(0.3);
        assert_eq!(of(true), of(false));
    }

    /// By hand, T = 0.2 s, 14 mm: 2000 * 0.2 + 0 = 400 mm. 30 mm: 400 + 8 * 16 = 528 mm > 500, so 1600 * 0.2 + 128 = 448,
    /// at least 500 mm. T = 0.4 s, 30 mm: 2000 * 0.4 + 128 = 928 > 500: 640 + 128 = 768 mm. T = 0.02 s, 14 mm: 40, at
    /// least 100 mm. 50 mm: 320 + 850 = 1170 mm. A scanner at 0.3 m: 320 + 1200 - 120 = 1400 mm; at 1 m: 1200 - 400 = 800,
    /// at least 850: 1170 mm. Two hands: 320 + 250 = 570 mm. A guard with 120 mm of reach: 320 + 120 = 440 mm. The least
    /// height for 70 mm: 15 * 20 = 300 mm.
    #[test]
    fn distances_are_the_standards_formulas() {
        let mm = |device, t, d: f64, h: f64, reach: f64| {
            let at = Layout { detects: d / 1e3, field_height: h / 1e3, reach: reach / 1e3, ..layout(device) };
            at.distance(t).map(|s| (1e3 * s * 1e6).round() / 1e6)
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
