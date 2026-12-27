//! The lives of guides, bearings, gears and belts from the load of a pass.

use super::*;
use sim_core::{Config, ConfigError};

/// The exponent of a guide's life and the distance its rating C holds for, km (ISO 14728-1, as THK prints it): balls 3 and
/// 50 km, rollers (`ratings.guide_rollers`) 10/3 and 100 km.
pub fn guide_life_law(cfg: &Config) -> (f64, f64) {
    if cfg.bool("ratings.guide_rollers").unwrap_or(false) { (10.0 / 3.0, 100.0) } else { (3.0, 50.0) }
}

/// Nominal life of the guide that has the least, in km, where the machine reports guide loads and the config has
/// `ratings.guide_dynamic_load_rating_n`: L10 = (C / P)^p * L (`guide_life_law`), the catalogue formula,
/// with the dynamic load rating C and for P the mean with the same exponent of the guide load over the cycle's distance (weighted by
/// the axis's |speed|, as the pulley's radial load is; over time where the guide's axis is unknown). The lowest over
/// all guides (`CycleLoad::guides`).
///
/// This is the catalogue formula and nothing more, and it is not validated: no load factors for shock,
/// temperature or hardness, no moments on single blocks,
/// and a guide load that is itself an estimate from the rigid model.
pub fn guide_life_km(cfg: &Config, load: &CycleLoad) -> Option<f64> {
    let rating = cfg.f64("ratings.guide_dynamic_load_rating_n").ok()?;
    let (p, km) = guide_life_law(cfg);
    guides_of(load).iter().map(|g| (rating / g.equivalent).powf(p) * km).reduce(f64::min)
}

/// `guide_life_km` in hours: the distance over the mean speed of the guide's axis over the cycle (`GuideLoad::speed`),
/// times the reliability factor a1 as every other life (`reliability_factor`); the lowest over the guides whose axis is
/// known.
pub fn guide_life_h(cfg: &Config, load: &CycleLoad) -> Option<f64> {
    let rating = cfg.f64("ratings.guide_dynamic_load_rating_n").ok()?;
    let g = shortest_lived_guide(cfg, load)?;
    let (p, km) = guide_life_law(cfg);
    Some((rating / g.equivalent).powf(p) * km * 1e3 / (g.speed? * 3600.0) * reliability_factor(cfg)?)
}

/// The guide whose life in hours is the shortest: the one with the highest F^p v.
pub fn shortest_lived_guide(cfg: &Config, load: &CycleLoad) -> Option<GuideLoad> {
    cfg.f64("ratings.guide_dynamic_load_rating_n").ok()?;
    let p = guide_life_law(cfg).0;
    let wear = |g: &GuideLoad| g.speed.map(|v| g.equivalent.powf(p) * v);
    guides_of(load)
        .into_iter()
        .filter(|g| g.speed.is_some())
        .max_by(|a, b| wear(a).unwrap_or(0.0).total_cmp(&wear(b).unwrap_or(0.0)))
}

/// The guides of a load: `CycleLoad::guides` with a load across them, or the one pair of `guide_load` and
/// `guide_speed` where a load was built without them.
fn guides_of(load: &CycleLoad) -> Vec<GuideLoad> {
    if !load.guides.is_empty() {
        return load.guides.iter().filter(|g| g.peak > 0.0).cloned().collect();
    }
    load.guide_load
        .map(|(peak, equivalent)| GuideLoad { peak, equivalent, speed: load.guide_speed })
        .into_iter()
        .collect()
}

/// The width of the speed bands of `MotorLoad::gearbox_torque_by_speed`, rad/s of the motor.
pub const SPEED_BAND: f64 = 5.0;

/// The basic rating life of a ball bearing in hours (ISO 281): L10h = (C / P)^3 · 10^6 / (60 n), with the dynamic load
/// rating C and the equivalent load P in the same unit and the mean speed n in r/min.
pub fn rating_life_h(c: f64, p: f64, rpm: f64) -> f64 {
    (c / p).powi(3) * 1e6 / (60.0 * rpm)
}

/// The life factor a1 of ISO 281 for the reliability R of `ratings.bearing_reliability_percent`, which turns the L10 of
/// a bearing into the life R % of bearings reach: a1 = 0.95 · (ln(100 / R) / ln(100 / 90))^(2/3) + 0.05, the Weibull
/// form behind the standard's table (1 at 90 %, 0.64 at 95 %, 0.25 at 99 %). 1 where the config has no reliability;
/// `None` for one outside 90 to 99.95 %, where the standard gives no factor.
pub fn reliability_factor(cfg: &Config) -> Option<f64> {
    let Ok(r) = cfg.f64("ratings.bearing_reliability_percent") else { return Some(1.0) };
    (90.0..=99.95).contains(&r).then(|| 0.95 * ((100.0 / r).ln() / (100.0_f64 / 90.0).ln()).powf(2.0 / 3.0) + 0.05)
}

/// The config this motor sees (`catalog::motor_config`: its `[<table>.<id>]` over the shared ones, its parts applied), so
/// that a life figure shown reads the ratings and the ratio the verdict judges against, whichever config the caller
/// has. Applying it to a config that is already the motor's own changes nothing.
fn own_config(cfg: &Config, m: &MotorLoad) -> Config {
    crate::catalog::motor_config(cfg, &m.id).unwrap_or_else(|_| cfg.clone())
}

/// This motor's own `gearbox.ratio`, so a machine whose motors have different ratios gets each gearbox's own speed.
fn own_ratio(cfg: &Config) -> f64 {
    cfg.f64("gearbox.ratio").unwrap_or(1.0)
}

/// The mean speed of the gearbox output (the pulley) in r/min: the motor's over its own `gearbox.ratio`.
fn output_rpm(cfg: &Config, m: &MotorLoad) -> f64 {
    m.mean_speed * 30.0 / std::f64::consts::PI / own_ratio(cfg)
}

/// The rating life of the bearing that takes the belt's pull on this motor's pulley shaft, in hours, where the machine
/// reports that radial load and the config has `ratings.pulley_bearing_load_rating_n`: `rating_life_h` with that C, P the
/// cubic mean of the radial load weighted with the speed (`MotorLoad::radial_load_equivalent`) and the pulley's mean
/// speed, times the life factor a1 (`reliability_factor`) and, where the config has the lubrication (`lubrication`),
/// the life modification factor a_ISO (`life_modification_factor`): L_nm = a1 · a_ISO · L10. One bearing, all of the
/// pull on it, no axial load.
pub fn pulley_bearing_life_h(cfg: &Config, m: &MotorLoad) -> Option<f64> {
    let cfg = &own_config(cfg, m);
    let c = cfg.f64("ratings.pulley_bearing_load_rating_n").ok()?;
    let (p, rpm) = (m.radial_load_equivalent?, output_rpm(cfg, m));
    Some(reliability_factor(cfg)? * pulley_bearing_a_iso(cfg, p, rpm)? * rating_life_h(c, p, rpm))
}

/// a_ISO of the pulley shaft bearing at the equivalent load `p` and the mean speed `rpm`: `life_modification_factor` of
/// κ = ν / ν1 (`reference_viscosity`) and e_C · C_u / P. 1 where the config has no `lubrication`; `None` where it is
/// invalid. κ is that of the mean speed.
pub fn pulley_bearing_a_iso(cfg: &Config, p: f64, rpm: f64) -> Option<f64> {
    Some(match lubrication(cfg).ok()? {
        Some(l) => life_modification_factor(
            l.viscosity / reference_viscosity(rpm, l.mean_diameter_mm),
            l.contamination * l.fatigue_limit / p,
        ),
        None => 1.0,
    })
}

/// What a_ISO of the pulley shaft bearing is worked out from: the lubricant's kinematic viscosity at operating
/// temperature ν (mm²/s), the contamination factor e_C (ISO 281:2007, Table 13, for a mean diameter below 100 mm:
/// 1 extreme cleanliness, 0.8 to 0.6 high (typical of bearings sealed and greased for life), 0.6 to 0.5 normal, 0.5 to
/// 0.3 slight, 0.3 to 0.1 typical, 0.1 to 0 severe, 0 very severe contamination), the bearing's fatigue load limit C_u
/// (N) and its mean diameter D_pw (mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lubrication {
    pub viscosity: f64,
    pub contamination: f64,
    pub fatigue_limit: f64,
    pub mean_diameter_mm: f64,
}

/// The keys of `Lubrication`, in its order.
pub const LUBRICATION_KEYS: [&str; 4] = [
    "ratings.bearing_lubricant_viscosity_mm2_s",
    "ratings.bearing_contamination_factor",
    "ratings.pulley_bearing_fatigue_limit_n",
    "ratings.pulley_bearing_mean_diameter_mm",
];

/// The pulley shaft bearing's `Lubrication`, `None` where the config has none of its keys (then a_ISO is 1). A config
/// with some of them must have all: ν and D_pw above 0, e_C from 0 to 1, C_u not negative.
pub fn lubrication(cfg: &Config) -> Result<Option<Lubrication>, ConfigError> {
    if LUBRICATION_KEYS.iter().all(|key| cfg.get(key).is_err()) {
        return Ok(None);
    }
    let contamination = cfg.non_negative(LUBRICATION_KEYS[1])?;
    if contamination > 1.0 {
        return Err(ConfigError::Invalid(LUBRICATION_KEYS[1].into()));
    }
    let (viscosity, fatigue_limit, mean_diameter_mm) = (
        cfg.positive(LUBRICATION_KEYS[0])?,
        cfg.non_negative(LUBRICATION_KEYS[2])?,
        cfg.positive(LUBRICATION_KEYS[3])?,
    );
    Ok(Some(Lubrication { viscosity, contamination, fatigue_limit, mean_diameter_mm }))
}

/// The life in hours of a part with two halves that wear apart (a check with a `pair`: a ball screw's nut halves), from
/// each half's mean damage rate D_i over the pass (per hour; its life L_i = 1 / D_i):
/// (L_1^(-10/9) + L_2^(-10/9))^(-9/10) = (D_1^(10/9) + D_2^(10/9))^(-9/10), ISO 3408-5:2006, 7.2.3, Eq. (39.1). In
/// turns or in hours alike: the formula scales with the lives. One half unworn leaves the other's life, both infinite.
pub fn paired_life(damage: [f64; 2]) -> f64 {
    (damage[0].powf(10.0 / 9.0) + damage[1].powf(10.0 / 9.0)).powf(-0.9)
}

/// The rated viscosity ν1 of ISO 281:2007 (section 6.3.3.2), mm²/s: what the lubricant needs at operating temperature
/// for a bearing of mean diameter D_pw (`mean_diameter_mm`) at n (`rpm`, r/min): 45000 · n^-0.83 · D_pw^-0.5 below
/// 1000 r/min, 4500 · n^-0.5 · D_pw^-0.5 from 1000 r/min. The viscosity ratio is κ = ν / ν1.
pub fn reference_viscosity(rpm: f64, mean_diameter_mm: f64) -> f64 {
    if rpm < 1000.0 {
        45000.0 * rpm.powf(-0.83) / mean_diameter_mm.sqrt()
    } else {
        4500.0 / rpm.sqrt() / mean_diameter_mm.sqrt()
    }
}

/// The life modification factor a_ISO of ISO 281:2007 (section 6.3.3.3, radial ball bearings) for the viscosity ratio κ
/// and `load_ratio` = e_C · C_u / P: a_ISO = 0.1 · [1 - x · (e_C · C_u / P)^(1/3)]^-9.3, x = (2.5671 - 2.2649 /
/// κ^0.054381)^0.83 for 0.1 <= κ < 0.4, (2.5671 - 1.9987 / κ^0.19087)^0.83 for 0.4 <= κ < 1 and
/// (2.5671 - 1.9987 / κ^0.071739)^0.83 for 1 <= κ <= 4; at most 50, as the standard limits it.
pub fn life_modification_factor(kappa: f64, load_ratio: f64) -> f64 {
    // shortcut: κ below 0.1, where the standard gives no factor, is taken as 0.1 (a_ISO 0.1); above 4 as 4, as the
    // standard says. Upgrade if a machine runs its bearings that slowly with that thin a lubricant.
    let kappa = kappa.clamp(0.1, 4.0);
    let x = if kappa < 0.4 {
        2.5671 - 2.2649 / kappa.powf(0.054381)
    } else if kappa < 1.0 {
        2.5671 - 1.9987 / kappa.powf(0.19087)
    } else {
        2.5671 - 1.9987 / kappa.powf(0.071739)
    };
    let inner = 1.0 - x.max(0.0).powf(0.83) * load_ratio.cbrt();
    if inner <= 0.0 { 50.0 } else { (0.1 * inner.powf(-9.3)).min(50.0) }
}

/// The life of a planetary gearbox's planet bearings in hours by Siemens' formula (configuration manual "Planetary
/// gearboxes for S-1FK2 and S-1FT2 servomotors", 01/2023, section 6.3.3): L10h = 20000 h · (n2B / n2) · (M2N /
/// M2eq)^(10/3), with the reference output speed n2B (`ratings.gearbox_reference_speed_rpm`), the torque M2N the maker
/// states it at (`ratings.gearbox_life_reference_torque_nm`, from n2B's sheet; else the rated torque,
/// `ratings.gearbox_rated_torque_nm`), the mean output speed n2 and M2eq the mean of the output torque with the
/// exponent 10/3 weighted with the speed (`MotorLoad::gearbox_life_torque`). Where the machine reports the output
/// torque and the config has both ratings. Times the life factor a1 (`reliability_factor`): Siemens' figure is an L10
/// too.
pub fn gearbox_life_h(cfg: &Config, m: &MotorLoad) -> Option<f64> {
    let cfg = &own_config(cfg, m);
    let reference = cfg.f64("ratings.gearbox_reference_speed_rpm").ok()?;
    let rated = cfg
        .f64("ratings.gearbox_life_reference_torque_nm")
        .or_else(|_| cfg.f64("ratings.gearbox_rated_torque_nm"))
        .ok()?;
    Some(
        reliability_factor(cfg)? * 20000.0 * reference / output_rpm(cfg, m)
            * (rated / m.gearbox_life_torque?).powf(10.0 / 3.0),
    )
}

/// The lowest torque of `MotorLoad::gearbox_torque_spectrum`, N m, and the ratio of a band's upper torque to its lower:
/// bands 1 % wide, each judged at its upper torque, which overstates its damage by at most 1.01^k - 1 (9 % at k = 8.7).
pub(super) const TORQUE_FLOOR: f64 = 0.1;
pub(super) const TORQUE_BAND: f64 = 1.01;

/// The lower torque of band `i` of `MotorLoad::gearbox_torque_spectrum`, N m: 0.1 N m · 1.01^i.
pub fn torque_band_floor(i: usize) -> f64 {
    TORQUE_FLOOR * TORQUE_BAND.powi(i as i32)
}

/// The output revolutions a Siemens planetary gearbox takes at its maximum torque M2max (NRB, NRK, NLC: "for at most
/// 30 000 output revolutions", equipment manual 04/2025, chapter 6; `catalog/siemens/gearbox_nrb.meta.toml`).
pub const MAX_TORQUE_REVOLUTIONS: f64 = 30000.0;

/// The life of a gearing in hours by Palmgren and Miner's damage sum over a load spectrum of (output torque, output
/// revolutions per hour), on a Wöhler line through the maximum torque M2max at `MAX_TORQUE_REVOLUTIONS` with the
/// exponent k: a torque M above the rated torque M2N allows N = 30000 · (M2max / M)^k revolutions, one at or below M2N
/// any number (the knee of the line at M2N). The damage per hour is the sum of the revolutions over the allowed ones, the
/// life its inverse; infinite where no torque is above M2N.
pub fn gearing_life_h(spectrum: impl IntoIterator<Item = (f64, f64)>, rated: f64, max: f64, exponent: f64) -> f64 {
    // A fold, not `sum`: an empty sum of f64 is -0.0, whose inverse is -inf.
    1.0 / spectrum
        .into_iter()
        .filter(|&(torque, _)| torque > rated)
        .map(|(torque, revolutions)| revolutions / (MAX_TORQUE_REVOLUTIONS * (max / torque).powf(exponent)))
        .fold(0.0, |sum, d| sum + d)
}

/// The fatigue life of the gearbox's gearing in hours, where the machine reports the output torque and the config has
/// `ratings.gearbox_rated_torque_nm` (M2N), `ratings.gearbox_max_torque_nm` (M2max) and
/// `ratings.gearbox_gearing_wohler_exponent` (k): `gearing_life_h` over the cycle's load spectrum
/// (`MotorLoad::gearbox_torque_spectrum`), each band at its upper torque, with the output's revolutions per hour in it.
/// Siemens' own damage sum over overload partial cycles is in its gearbox configuration manual, which is not in the
/// repository; this is the textbook method on Siemens' two figures (M2N continuous, M2max for 30000 revolutions) with an
/// estimated exponent (the configs' comments say how). Torque at or below M2N does no damage: a cycle that never exceeds
/// it has no figure (`None`), as a rating left out is not judged; the life would be infinite.
pub fn gearbox_gearing_life_h(cfg: &Config, m: &MotorLoad) -> Option<f64> {
    let cfg = &own_config(cfg, m);
    let rating = |key: &str| cfg.f64(&format!("ratings.{key}")).ok();
    let (rated, max, exponent) = (
        rating("gearbox_rated_torque_nm")?,
        rating("gearbox_max_torque_nm")?,
        rating("gearbox_gearing_wohler_exponent")?,
    );
    m.gearbox_torque?;
    let per_hour = 3600.0 / (2.0 * std::f64::consts::PI) / own_ratio(cfg);
    let life = gearing_life_h(
        m.gearbox_torque_spectrum.iter().enumerate().map(|(i, speed)| (torque_band_floor(i + 1), speed * per_hour)),
        rated,
        max,
        exponent,
    );
    life.is_finite().then_some(life)
}

/// The rating life of the motor's own bearings in hours, where the belt's pulley sits on the motor shaft: where the
/// config has `ratings.motor_bearing_load_rating_n` and no gearbox (`gearbox.ratio` 1), `rating_life_h` with that C, the
/// pulley shaft's radial load (`MotorLoad::radial_load_equivalent`) and the motor's mean speed, times a1. Behind a
/// gearbox the motor's bearings carry no belt pull, the gearbox's output bearing takes it (`pulley_bearing_life_h`), and
/// there is no figure. Siemens gives no load rating for the 1FK2's bearings, only the radial force they allow for
/// L10h = 25000 h at a mean speed; C is worked out from that by the same formula (`catalog/siemens/motor_bearings_1fk2.csv`).
/// No a_ISO: Siemens' 25000 h are for its own grease and seals.
pub fn motor_bearing_life_h(cfg: &Config, m: &MotorLoad) -> Option<f64> {
    let cfg = &own_config(cfg, m);
    let c = cfg.f64("ratings.motor_bearing_load_rating_n").ok()?;
    if own_ratio(cfg) != 1.0 {
        return None;
    }
    Some(reliability_factor(cfg)? * rating_life_h(c, m.radial_load_equivalent?, output_rpm(cfg, m)))
}

/// The tooth load of the belt on this motor's pulley against its rating, by the method of Megadyne's MEGALINEAR handbook
/// (02.2026, page 9): the effective pull Fu = output torque / `geometry.pulley_radius_m` times the service factor
/// `ratings.belt_service_factor`, against the specific tooth load the teeth allow at the pulley's speed
/// (`ratings.belt_tooth_load_n_cm` at `ratings.belt_tooth_load_rpm`, interpolated, held beyond the ends) times the width in
/// cm (`ratings.belt_width_mm` / 10) and the teeth in mesh (at most 12): `ratings.belt_teeth_in_mesh`, or with
/// effects.belt_wrap those of the smallest wrap over the pass (`MotorLoad::belt_wrap`), wrap r / `belt.tooth_pitch_m`
/// (wrap / (2 pi) of the pulley's 2 pi r / p teeth). The highest ratio
/// over the cycle, each speed band (`MotorLoad::gearbox_torque_by_speed`) at its upper speed, where the rating is lowest.
/// `None` where the machine reports no output torque or the config lacks one of these values, and for a motor that turns
/// no pulley (the machine reports neither its pulley's radial load nor its wrap: a screw, rack or linear motor in a
/// machine file whose other motors drive belts). A rating, not a life: no belt maker publishes a life in hours or load
/// cycles for these belts.
pub fn belt_tooth_utilisation(cfg: &Config, m: &MotorLoad) -> Result<Option<f64>, ConfigError> {
    let Some([torque, rating, teeth]) = belt_tooth_worst(cfg, m)? else { return Ok(None) };
    let cfg = &own_config(cfg, m);
    let get = |key: &str| cfg.f64(key);
    let force = torque / get("geometry.pulley_radius_m")? * get("ratings.belt_service_factor")?;
    Ok(Some(force / (rating * get("ratings.belt_width_mm")? / 10.0 * teeth.min(12.0))))
}

/// The speed at which `belt_tooth_utilisation` is highest: the torque there (N m), what a tooth carries there (N per cm of
/// width) and the teeth in mesh.
pub fn belt_tooth_worst(cfg: &Config, m: &MotorLoad) -> Result<Option<[f64; 3]>, ConfigError> {
    let cfg = &own_config(cfg, m);
    let Ok(rpm) = cfg.f64s("ratings.belt_tooth_load_rpm") else { return Ok(None) };
    let get = |key: &str| cfg.f64(key).ok();
    let (Some(_), Some(teeth), Some(_), Some(radius)) = (
        get("ratings.belt_width_mm"),
        get("ratings.belt_teeth_in_mesh"),
        get("ratings.belt_service_factor"),
        get("geometry.pulley_radius_m"),
    ) else {
        return Ok(None);
    };
    let load = cfg.f64s("ratings.belt_tooth_load_n_cm")?;
    if load.len() != rpm.len() || rpm.is_empty() || rpm.windows(2).any(|w| w[0] >= w[1]) {
        return Err(ConfigError::Invalid("ratings.belt_tooth_load_rpm".into()));
    }
    if m.gearbox_torque.is_none() || (m.radial_load_equivalent.is_none() && m.belt_wrap.is_none()) {
        return Ok(None);
    }
    let table: Vec<[f64; 2]> = rpm.iter().zip(&load).map(|(&r, &l)| [r, l]).collect();
    let allowed = |n: f64| crate::drive::interpolate_clamped(&table, n).unwrap_or(load[0]);
    let ratio = own_ratio(cfg);
    let teeth = match m.belt_wrap {
        Some(wrap) => wrap * radius / cfg.positive("belt.tooth_pitch_m")?,
        None => teeth,
    };
    let band_rpm = |i: usize| (i + 1) as f64 * SPEED_BAND * 30.0 / std::f64::consts::PI / ratio;
    let bands = m.gearbox_torque_by_speed.iter().enumerate().map(|(i, torque)| [*torque, allowed(band_rpm(i)), teeth]);
    let worst = bands.max_by(|a, b| (a[0] / a[1]).total_cmp(&(b[0] / b[1])));
    Ok(Some(worst.unwrap_or([0.0, allowed(0.0), teeth])))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The lives and the tooth load from given loads, by hand. Pulley bearing (ISO 281): C 8469 N, P 600 N, the motor at
    /// 500 r/min behind a ratio of 5, so the pulley at 100 r/min: (8469 / 600)^3 * 10^6 / (60 * 100) = 468696 h. Gearbox
    /// (Siemens): 20000 h * (175 / 100) * (40 N m / 20 N m)^(10/3) = 352778 h. Guide: (5000 / 1000)^3 * 50 km = 6250 km,
    /// at 0.25 m/s 6944.4 h. Belt teeth (Megadyne): 2 N m at a motor speed up to 50 rad/s, the pulley at up to
    /// 95.49 r/min, where the table allows 35 - 95.49 / 100 = 34.045 N/cm; 100 N * 1.4 / (34.045 * 2.5 cm * 12 teeth,
    /// 14 capped) = 0.13707. Beyond the table's end (1000 r/min) its last value holds: 1.6 N m at up to 1000 rad/s,
    /// 80 N * 1.4 / (26 * 30) = 0.14359, the highest of the bands.
    #[test]
    fn the_lives_and_the_tooth_load_are_the_hand_calculated_ones() {
        let cfg = Config::parse(
            "format_version = 1\n[gearbox]\nratio = 5.0\n[geometry]\npulley_radius_m = 0.02\n[ratings]\npulley_bearing_load_rating_n = 8469.0\ngearbox_rated_torque_nm = 40.0\n\
             gearbox_reference_speed_rpm = 175.0\nguide_dynamic_load_rating_n = 5000.0\nbelt_tooth_load_rpm = [0.0, 100.0, 1000.0]\n\
             belt_tooth_load_n_cm = [35.0, 34.0, 26.0]\nbelt_width_mm = 25.0\nbelt_service_factor = 1.4\nbelt_teeth_in_mesh = 14.0\nbearing_reliability_percent = 90.0\n",
        )
        .unwrap();
        let mut bands = vec![0.0; 200];
        bands[9] = 2.0;
        let m = MotorLoad {
            mean_speed: 500.0 * std::f64::consts::PI / 30.0,
            radial_load_equivalent: Some(600.0),
            gearbox_life_torque: Some(20.0),
            gearbox_torque: Some((2.0, 1.0)),
            gearbox_torque_by_speed: bands.clone(),
            ..MotorLoad::default()
        };
        let close = |a: f64, b: f64, what: &str| assert!((a / b - 1.0).abs() < 1e-5, "{what}: {a} against {b} by hand");
        close(rating_life_h(8469.0, 600.0, 100.0), 468696.16, "rating life");
        close(pulley_bearing_life_h(&cfg, &m).unwrap(), 468696.16, "pulley bearing");
        close(gearbox_life_h(&cfg, &m).unwrap(), 352777.89, "gearbox");
        close(belt_tooth_utilisation(&cfg, &m).unwrap().unwrap(), 0.137073, "tooth load");
        bands[199] = 1.6;
        close(
            belt_tooth_utilisation(&cfg, &MotorLoad { gearbox_torque_by_speed: bands, ..m.clone() }).unwrap().unwrap(),
            112.0 / 780.0,
            "tooth load beyond the table",
        );
        let load = CycleLoad {
            duration: 1.0,
            belt_tension: None,
            belt_slack_time: None,
            belt_tooth_jumps: None,
            belt_span_detuning: None,
            held_alone: Vec::new(),
            worn: Vec::new(),
            held: Vec::new(),
            impacts: Vec::new(),
            radial_load_peak: None,
            condition_peak: None,
            space_margin: None,
            pressed: Vec::new(),
            press_margin: None,
            guide_load: Some((1500.0, 1000.0)),
            guide_speed: Some(0.25),
            guides: Vec::new(),
            path_error_peak: 0.0,
            path_error_rms: 0.0,
            tracking_error_peak: 0.0,
            dwell_error_peak: 0.0,
            path_angle_error_peak: 0.0,
            path_angle_error_rms: 0.0,
            tracking_angle_error_peak: 0.0,
            dwell_angle_error_peak: 0.0,
            unmeasured: [false; 2],
            undwelt: false,
            unslowed: None,
            unmoved: false,
            path_error_series: Vec::new(),
            tripped: false,
            faults: Vec::new(),
            motors: vec![m.clone()],
            budget: None,
            part_rises: Vec::new(),
            checks: Vec::new(),
            strength: Vec::new(),
            clearance: None,
            contact: None,
            own_clearance: None,
            braking_power_peak: 0.0,
            warm_start: None,
            conveyor: None,
            held_accelerations: Vec::new(),
            liquid_wave: None,
            grip: None,
            tool_coupling: None,
        };
        close(guide_life_km(&cfg, &load).unwrap(), 6250.0, "guide km");
        close(guide_life_h(&cfg, &load).unwrap(), 6944.444, "guide h");
        // Two guides, C = 5000 N: 2000 N at 0.1 m/s lives (5000/2000)^3 * 50 = 781.25 km = 2170.14 h; 1000 N at 3 m/s
        // lives 6250 km = 578.70 h. The km life is the first's, the hours the second's: each the lowest over the guides.
        let guide = |equivalent: f64, speed: f64| GuideLoad { peak: equivalent, equivalent, speed: Some(speed) };
        let two = CycleLoad { guides: vec![guide(2000.0, 0.1), guide(1000.0, 3.0)], ..load.clone() };
        close(guide_life_km(&cfg, &two).unwrap(), 781.25, "lowest guide km");
        close(guide_life_h(&cfg, &two).unwrap(), 578.704, "lowest guide h");
        // On rollers: (5000 / 1000)^(10/3) * 100 km = 213.75 * 100 km, 23 750 h at 0.25 m/s; and the mean of a load of 1000 N over one
        // half of the way and 2000 N over the other is ((1 + 2^(10/3)) / 2)^0.3 kN = 1671.3 N, with balls (4.5)^(1/3) = 1651.0 N.
        let mut rollers = cfg.clone();
        rollers.set_text_within("ratings.guide_rollers = true", &cfg, &["ratings.guide_rollers"]).unwrap();
        close(guide_life_km(&rollers, &load).unwrap(), 21374.7, "roller guide km");
        close(guide_life_h(&rollers, &load).unwrap(), 23749.7, "roller guide h");
        let half = |p: f64| mean_load(0.5 * 1000f64.powf(p) + 0.5 * 2000f64.powf(p), 1.0, p);
        close(half(guide_life_law(&rollers).0), 1671.266, "mean on rollers");
        close(half(guide_life_law(&cfg).0), 1650.96, "mean on balls");
        // What a config or a machine lacks gives no figure: no output torque, no radial load, no rating.
        assert_eq!(belt_tooth_utilisation(&cfg, &MotorLoad { gearbox_torque: None, ..m.clone() }).unwrap(), None);
        assert_eq!(pulley_bearing_life_h(&cfg, &MotorLoad { radial_load_equivalent: None, ..m.clone() }), None);
        assert_eq!(
            gearbox_life_h(
                &Config::parse("format_version = 1\n[ratings]\ngearbox_rated_torque_nm = 40.0\n").unwrap(),
                &m
            ),
            None
        );
        // Life factor a1 (ISO 281), by hand: 0.95 * (ln(100/99) / ln(100/90))^(2/3) + 0.05 = 0.248332 at 99 %
        // (the table's 0.25); 0.637912 at 95 % (0.64); 0.076832 at 99.95 % (0.077). Both bearing lives scale with it.
        let mut reliable = cfg.clone();
        for (percent, a1) in [(95.0, 0.637912), (99.0, 0.248332), (99.95, 0.076832)] {
            reliable.set_text(&format!("ratings.bearing_reliability_percent = {percent:?}")).unwrap();
            close(reliability_factor(&reliable).unwrap(), a1, "a1");
            close(pulley_bearing_life_h(&reliable, &m).unwrap(), a1 * 468696.16, "pulley bearing with a1");
            close(gearbox_life_h(&reliable, &m).unwrap(), a1 * 352777.89, "gearbox with a1");
            close(guide_life_h(&reliable, &load).unwrap(), a1 * 6944.444, "guide with a1");
        }
        assert_eq!(reliability_factor(&cfg), Some(1.0));
        assert_eq!(reliability_factor(&Config::parse("format_version = 1\n").unwrap()), Some(1.0));
        // Outside 90 to 99.95 % the standard has no factor: no life (the verdicts refuse it, `sim-machines/tests/life.rs`).
        reliable.set_text("ratings.bearing_reliability_percent = 89.0").unwrap();
        assert_eq!(pulley_bearing_life_h(&reliable, &m), None);
        // A table out of order is refused.
        let mut bad = cfg.clone();
        bad.set_text("ratings.belt_tooth_load_rpm = [0.0, 1000.0, 100.0]").unwrap();
        assert!(belt_tooth_utilisation(&bad, &m).is_err());
        // A life is judged from below: 6944 h against 20000 h is 2.88 times too short, and the search's badness says so.
        let v = at_least("guide-life", None, 6944.444, 20000.0);
        assert!(!v.ok && (utilisation(&v) - 2.88).abs() < 0.001 && (badness(&v) - 13055.556).abs() < 0.001);
    }

    /// a_ISO of ISO 281:2007 by hand from the standard's formulae (worked out separately in Python). Rated viscosity
    /// ν1 = 45000 * 100^-0.83 / sqrt(36) = 164.082 mm²/s at 100 r/min and D_pw 36 mm; 4500 / sqrt(1000) / sqrt(36) =
    /// 23.717 mm²/s at 1000 r/min. With e_C * C_u / P = 0.5 * 150 N / 600 N = 0.125, whose cube root is 0.5: at κ = 1,
    /// x = (2.5671 - 1.9987)^0.83 = 0.62568, a_ISO = 0.1 * (1 - 0.62568 * 0.5)^-9.3 = 3.27647; at κ = 0.2 (first
    /// branch) 0.198152, at 0.5 (second) 0.610291, at 2 (third) 6.03577, at 4 and above 11.0606; at κ 0.05, below the
    /// standard, as at 0.1: 0.100176; with e_C * C_u / P = 2 the bracket is below 0 and a_ISO is capped at 50. The
    /// pulley bearing of the life test with ν 120 mm²/s at 100 r/min: κ = 120 / 164.082 = 0.731341, a_ISO 1.555262,
    /// L_nm = 1.555262 * 468696.16 = 728945 h.
    #[test]
    fn a_iso_is_the_hand_calculated_one_of_iso_281() {
        let close = |a: f64, b: f64, what: &str| assert!((a / b - 1.0).abs() < 1e-5, "{what}: {a} against {b} by hand");
        close(reference_viscosity(100.0, 36.0), 164.082122, "ν1 below 1000 r/min");
        close(reference_viscosity(1000.0, 36.0), 23.717082, "ν1 from 1000 r/min");
        for (kappa, a_iso) in [
            (1.0, 3.276474),
            (0.2, 0.198152),
            (0.5, 0.610291),
            (2.0, 6.035768),
            (4.0, 11.060568),
            (8.0, 11.060568),
            (0.05, 0.100176),
        ] {
            close(life_modification_factor(kappa, 0.125), a_iso, &format!("a_ISO at κ {kappa}"));
        }
        // The three branches meet: the standard's curves are continuous.
        assert!(
            (life_modification_factor(0.4 - 1e-9, 0.125) / life_modification_factor(0.4, 0.125) - 1.0).abs() < 1e-3
        );
        assert!(
            (life_modification_factor(1.0 - 1e-9, 0.125) / life_modification_factor(1.0, 0.125) - 1.0).abs() < 1e-5
        );
        assert_eq!(life_modification_factor(4.0, 2.0), 50.0);
        let text = "format_version = 1\n[gearbox]\nratio = 5.0\n[ratings]\npulley_bearing_load_rating_n = 8469.0\nbearing_lubricant_viscosity_mm2_s = 120.0\n\
                    bearing_contamination_factor = 0.5\npulley_bearing_fatigue_limit_n = 150.0\npulley_bearing_mean_diameter_mm = 36.0\n";
        let cfg = Config::parse(text).unwrap();
        let m = MotorLoad {
            mean_speed: 500.0 * std::f64::consts::PI / 30.0,
            radial_load_equivalent: Some(600.0),
            ..MotorLoad::default()
        };
        close(pulley_bearing_life_h(&cfg, &m).unwrap(), 728945.29, "pulley bearing with a_ISO");
        // Some of the four values and not all, or e_C above 1, is refused by name; none of them is a_ISO = 1.
        let partial = Config::parse(&text.replace("pulley_bearing_mean_diameter_mm = 36.0\n", "")).unwrap();
        assert!(
            matches!(lubrication(&partial), Err(ConfigError::Missing(key)) if key == "ratings.pulley_bearing_mean_diameter_mm")
        );
        assert_eq!(pulley_bearing_life_h(&partial, &m), None);
        let mut dirty = cfg.clone();
        dirty.set_text("ratings.bearing_contamination_factor = 1.5").unwrap();
        assert!(
            matches!(lubrication(&dirty), Err(ConfigError::Invalid(key)) if key == "ratings.bearing_contamination_factor")
        );
        let bare = Config::parse(
            "format_version = 1\n[gearbox]\nratio = 5.0\n[ratings]\npulley_bearing_load_rating_n = 8469.0\n",
        )
        .unwrap();
        close(pulley_bearing_life_h(&bare, &m).unwrap(), 468696.16, "pulley bearing without a_ISO");
    }

    /// Palmgren-Miner over a two-level spectrum above the rated torque, by hand: M2N 40 N m, M2max 64 N m for 30000
    /// revolutions, Wöhler exponent 6. 1000 rev/h at 48 N m, which allows 30000 * (64 / 48)^6 = 30000 * 5.6186557 =
    /// 168560 rev, and 100 rev/h at 60 N m, 30000 * (64 / 60)^6 = 30000 * 1.4728969 = 44187 rev; 5000 rev/h at 30 N m do no
    /// damage. Damage 1000 / 168560 + 100 / 44187 = 0.0059326 + 0.0022631 = 0.0081957 per hour, life 122.0147 h. Through
    /// a cycle's spectrum (ratio 5, so 1000 rev/h of the output are 1000 * 2 pi * 5 / 3600 = 8.72665 rad/s of the motor):
    /// 48 N m lies in band 620 (ln(480) / ln(1.01) = 620.5), judged at its upper torque 0.1 * 1.01^621 = 48.2584 N m,
    /// 60 N m in band 642 at 60.0680 N m, 30 N m in band 573 (30.23 N m, below M2N): damage
    /// 1000 / (30000 * 5.4405290) + 100 / (30000 * 1.4629173) = 0.0061269 + 0.0022786 per hour, life 118.971 h.
    #[test]
    fn the_gearing_life_is_the_hand_calculated_damage_sum() {
        let close = |a: f64, b: f64, what: &str| assert!((a / b - 1.0).abs() < 1e-6, "{what}: {a} against {b} by hand");
        close(
            gearing_life_h([(30.0, 5000.0), (48.0, 1000.0), (60.0, 100.0)], 40.0, 64.0, 6.0),
            122.014741,
            "two levels",
        );
        assert_eq!(gearing_life_h([(30.0, 5000.0), (40.0, 5000.0)], 40.0, 64.0, 6.0), f64::INFINITY);
        // At M2max the line gives Siemens' 30000 revolutions: 30000 rev/h last one hour.
        close(gearing_life_h([(64.0, 30000.0)], 40.0, 64.0, 6.0), 1.0, "at M2max");
        let text = "format_version = 1\n[gearbox]\nratio = 5.0\n[ratings]\ngearbox_rated_torque_nm = 40.0\ngearbox_max_torque_nm = 64.0\n\
                    gearbox_gearing_wohler_exponent = 6.0\n";
        let cfg = Config::parse(text).unwrap();
        let rad_s = |rev_h: f64| rev_h * std::f64::consts::TAU * 5.0 / 3600.0;
        let mut spectrum = vec![0.0; 700];
        (spectrum[573], spectrum[620], spectrum[642]) = (rad_s(5000.0), rad_s(1000.0), rad_s(100.0));
        let m =
            MotorLoad { gearbox_torque: Some((60.0, 40.0)), gearbox_torque_spectrum: spectrum, ..MotorLoad::default() };
        close(torque_band_floor(621), 48.258422, "band 620's upper torque");
        close(gearbox_gearing_life_h(&cfg, &m).unwrap(), 118.971035, "through the spectrum");
        // Never above M2N: no figure, as the life would be infinite.
        let below = MotorLoad { gearbox_torque_spectrum: m.gearbox_torque_spectrum[..600].to_vec(), ..m.clone() };
        assert_eq!(gearbox_gearing_life_h(&cfg, &below), None);
        // No output torque reported, or a key missing: no figure.
        assert_eq!(gearbox_gearing_life_h(&cfg, &MotorLoad { gearbox_torque: None, ..m.clone() }), None);
        let without = Config::parse(&text.replace("gearbox_gearing_wohler_exponent = 6.0\n", "")).unwrap();
        assert_eq!(gearbox_gearing_life_h(&without, &m), None);
    }

    /// The motor's bearings, by hand from Siemens' figure for the 1FK2205: 1000 N at 1500 r/min for L10h = 25000 h is
    /// C = 1000 N * (25000 * 60 * 1500 / 10^6)^(1/3) = 1000 N * 2250^(1/3) = 13103.7 N. With the pulley on the shaft, 600 N
    /// at a mean 1000 r/min: 25000 h * (1000 / 600)^3 * (1500 / 1000) = 173611 h. Behind a gearbox there is no figure.
    #[test]
    fn the_motor_bearing_life_is_the_hand_calculated_one() {
        let cfg = Config::parse(
            "format_version = 1\n[gearbox]\nratio = 1.0\n[ratings]\nmotor_bearing_load_rating_n = 13103.7\n",
        )
        .unwrap();
        let m = MotorLoad {
            mean_speed: 1000.0 * std::f64::consts::PI / 30.0,
            radial_load_equivalent: Some(600.0),
            ..MotorLoad::default()
        };
        let life = motor_bearing_life_h(&cfg, &m).unwrap();
        assert!((life / 173611.11 - 1.0).abs() < 1e-5, "{life} against 173611 h by hand");
        let mut geared = cfg.clone();
        geared.set_text("gearbox.ratio = 5.0").unwrap();
        assert_eq!(motor_bearing_life_h(&geared, &m), None);
        assert_eq!(motor_bearing_life_h(&cfg, &MotorLoad { radial_load_equivalent: None, ..m }), None);
    }

    /// Two motors of one machine with gearbox ratios 5 and 10 at 500 r/min: the pulleys turn at 100 and 50 r/min, so the
    /// pulley bearing (C 8469 N, P 600 N, L10 = (C/P)^3 * 1e6 / (60 n) h) lives 468696.16 h and twice that.
    #[test]
    fn each_motor_gets_its_own_gearbox_ratio() {
        let cfg = Config::parse(
            "format_version = 1\n[gearbox]\nratio = 5.0\n[gearbox.b]\nratio = 10.0\n[ratings]\npulley_bearing_load_rating_n = 8469.0\nbearing_reliability_percent = 90.0\n",
        )
        .unwrap();
        let motor = |id: &str| MotorLoad {
            id: id.into(),
            mean_speed: 500.0 * std::f64::consts::PI / 30.0,
            radial_load_equivalent: Some(600.0),
            ..MotorLoad::default()
        };
        assert!((output_rpm(&own_config(&cfg, &motor("a")), &motor("a")) - 100.0).abs() < 1e-9);
        assert!((output_rpm(&own_config(&cfg, &motor("b")), &motor("b")) - 50.0).abs() < 1e-9);
        let (a, b) =
            (pulley_bearing_life_h(&cfg, &motor("a")).unwrap(), pulley_bearing_life_h(&cfg, &motor("b")).unwrap());
        assert!((a / 468696.16 - 1.0).abs() < 1e-5 && (b / a - 2.0).abs() < 1e-9, "{a} and {b}");
    }

    /// Motor "b" has ratings of its own (C 1000 N, ratio 10) over the shared ones (C 8469 N, ratio 5): the life figure
    /// read from the shared config is the one of the motor's own config, L10 = (1000/600)^3 * 1e6 / (60 * 50) h =
    /// 1543.21 h, not the shared ratings' 468696 h * 2.
    #[test]
    fn a_life_figure_reads_the_motors_own_ratings_from_the_shared_config() {
        let cfg = Config::parse(
            "format_version = 1\n[gearbox]\nratio = 5.0\n[gearbox.b]\nratio = 10.0\n[ratings]\npulley_bearing_load_rating_n = 8469.0\nbearing_reliability_percent = 90.0\n[ratings.b]\npulley_bearing_load_rating_n = 1000.0\n",
        )
        .unwrap();
        let m = MotorLoad {
            id: "b".into(),
            mean_speed: 500.0 * std::f64::consts::PI / 30.0,
            radial_load_equivalent: Some(600.0),
            ..MotorLoad::default()
        };
        let life = pulley_bearing_life_h(&cfg, &m).unwrap();
        assert!((life / 1543.2099 - 1.0).abs() < 1e-5, "{life} against 1543.21 h by hand");
        let own = crate::catalog::motor_config(&cfg, "b").unwrap();
        assert_eq!(pulley_bearing_life_h(&own, &m), Some(life));
    }

    /// With the belt's wrap known (effects.belt_wrap) the teeth in mesh are wrap r / p in place of
    /// `ratings.belt_teeth_in_mesh`: 2 rad on a pulley of r = 0.02 m with p = 5 mm, 8 teeth. The load of the lives' test,
    /// 2 N m at up to 95.49 r/min of the pulley: 100 N * 1.4 / (34.045 N/cm * 2.5 cm * 8) = 0.205610; half a turn,
    /// pi r / p = 12.57 teeth, is capped at 12 like the configured 14: 0.137073.
    #[test]
    fn the_tooth_load_counts_the_teeth_in_mesh_from_the_wrap() {
        let cfg = Config::parse(
            "format_version = 1
[gearbox]
ratio = 5.0
[geometry]
pulley_radius_m = 0.02
[belt]
tooth_pitch_m = 0.005
[ratings]
             belt_tooth_load_rpm = [0.0, 100.0, 1000.0]
belt_tooth_load_n_cm = [35.0, 34.0, 26.0]
belt_width_mm = 25.0
belt_service_factor = 1.4
             belt_teeth_in_mesh = 14.0
",
        )
        .unwrap();
        let mut bands = vec![0.0; 200];
        bands[9] = 2.0;
        let m = MotorLoad {
            gearbox_torque: Some((2.0, 1.0)),
            gearbox_torque_by_speed: bands,
            belt_wrap: Some(2.0),
            ..MotorLoad::default()
        };
        let close = |a: f64, b: f64| assert!((a / b - 1.0).abs() < 1e-5, "{a} against {b} by hand");
        close(belt_tooth_utilisation(&cfg, &m).unwrap().unwrap(), 0.205610);
        close(
            belt_tooth_utilisation(&cfg, &MotorLoad { belt_wrap: Some(std::f64::consts::PI), ..m.clone() })
                .unwrap()
                .unwrap(),
            0.137073,
        );
    }
}
