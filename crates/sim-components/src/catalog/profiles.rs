//! Aluminium construction profiles (`parts.beam`, the members of `[[frame.member]]`): item's and Bosch Rexroth's
//! cross-sections, by the name the catalogue has them by ("8 80x40 light", "45x90L").

use super::{Row, rows, set, set_or_add, table, unknown};
use sim_core::{Config, ConfigError};

/// Young's and the shear modulus of the profiles' aluminium (EN AW-6060/6063 T66), Pa: both makers calculate with 70 GPa;
/// G = E / (2 (1 + 0.33)).
pub const ALUMINIUM_E: f64 = 7.0e10;
pub const ALUMINIUM_G: f64 = 2.63e10;

const TABLES: [&str; 2] = ["item/profiles.csv", "rexroth/strut_profiles.csv"];

/// A cross-section, SI units: x and y as its maker draws it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Profile {
    pub name: &'static str,
    /// The outer sizes along x and y.
    pub size: [f64; 2],
    pub area: f64,
    /// The second moments of area about x and y.
    pub second_moment: [f64; 2],
    /// The torsion constant; where the maker gives none, that of a thin strip of the same area and longer side, the least
    /// such a section has.
    pub torsion: f64,
    /// The section moduli about x and y: the printed one, or 2 I over the side where that is smaller.
    pub modulus: [f64; 2],
    pub mass_per_m: f64,
}

impl Profile {
    /// The second moment and the section modulus standing on edge, as a beam under a load from above.
    pub fn upright(&self) -> (f64, f64) {
        let k = usize::from(self.second_moment[1] > self.second_moment[0]);
        (self.second_moment[k], self.modulus[k])
    }
}

fn read(r: &Row) -> Option<Profile> {
    let value = |key: &str| r[key].parse::<f64>().ok();
    let (size, second_moment) = ([value("width_m")?, value("height_m")?], [value("i_x_m4")?, value("i_y_m4")?]);
    let area = value("area_m2")?;
    // Bending about x goes across y.
    let modulus = |k: usize, key: &str| {
        let by_half = 2.0 * second_moment[k] / size[1 - k];
        value(key).map_or(by_half, |w| w.min(by_half))
    };
    let long = size[0].max(size[1]);
    Some(Profile {
        name: r["profile"],
        size,
        area,
        second_moment,
        torsion: value("i_t_m4").unwrap_or(long * (area / long).powi(3) / 3.0),
        modulus: [modulus(0, "w_x_m3"), modulus(1, "w_y_m3")],
        mass_per_m: value("mass_kg_m")?,
    })
}

/// Every profile of the catalogue, the lightest first.
pub fn profiles() -> Vec<Profile> {
    let mut all: Vec<Profile> = TABLES.iter().flat_map(|t| rows(table(t))).filter_map(|r| read(&r)).collect();
    all.sort_by(|a, b| a.mass_per_m.total_cmp(&b.mass_per_m));
    all
}

pub fn profile(name: &str) -> Option<Profile> {
    TABLES.iter().flat_map(|t| rows(table(t))).find(|r| r["profile"] == name).and_then(|r| read(&r))
}

/// Puts a profile standing on edge into the config's `[beam]`: its bending stiffness, mass per metre and section modulus.
pub(super) fn apply_beam(cfg: &mut Config, name: &str) -> Result<(), ConfigError> {
    let profile = profile(name).ok_or_else(|| unknown("beam", name))?;
    if cfg.get("beam.bending_stiffness_nm2").is_err() {
        return Err(ConfigError::Invalid("parts.beam (the config has no [beam])".into()));
    }
    let (second_moment, modulus) = profile.upright();
    set(cfg, "beam.bending_stiffness_nm2", ALUMINIUM_E * second_moment)?;
    set(cfg, "beam.mass_kg_m", profile.mass_per_m)?;
    set_or_add(cfg, "beam.section_modulus_m3", modulus)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// item's 8 80x40: 101.19 cm^4 on edge and 25.29 cm^3, whichever way it is drawn; Rexroth's 45x90L 2N, whose moduli are
    /// misprinted (6.0 for 26.9 / 2.25, 38.1 for 85.6 / 4.5): 19.0 cm^3, not the 38.1.
    #[test]
    fn a_profile_stands_on_edge_with_its_printed_values() {
        let (i, w) = profile("8 80x40").unwrap().upright();
        assert!((i - 1.0119e-6).abs() < 1e-12 && (w - 2.529e-5).abs() < 1e-10);
        let (i, w) = profile("45x90L 2N").unwrap().upright();
        assert!((i - 8.56e-7).abs() < 1e-12 && (w - 2.0 * 8.56e-7 / 0.09).abs() < 1e-12, "{w}");
        assert!(profile("8 80x41").is_none());
        let all = profiles();
        assert!(all.len() == 165 && all.windows(2).all(|p| p[0].mass_per_m <= p[1].mass_per_m));
    }
}
