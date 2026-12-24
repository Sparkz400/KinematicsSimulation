//! A delta's legs that are not as long as they were built (`Machine::set_fault`), which its controller does not know:
//!
//! - `arm.<motor>` / `length_error`: an upper arm made too long by severity x `fault_law.arm_length_error_at_full_m`.
//! - `rod.<n>` / `length_error` and `bent`, on a delta whose platform the other rods hold level: a forearm rod made too long by severity x
//!   `rod_length_error_at_full_m`, or with a bow of e = severity x `rod_bow_at_full_m` in it, its ends nearer by `nearer`. The pair's
//!   middle, which the level platform hangs on, is off by half of it. (Rods 2 n - 1 and 2 n are leg n's. Where a platform can tilt it is
//!   `loose`.)

use crate::inject::law;
use sim_core::{Config, ConfigError, FaultPart};

/// How much nearer the ends of a rod `length` long come by a bow `e` in it, a half sine: (pi e)^2 / 4 L, m.
pub fn nearer(e: f64, length: f64) -> f64 {
    (std::f64::consts::PI * e).powi(2) / (4.0 * length)
}

#[derive(Debug, Clone)]
pub struct Lengths<const N: usize> {
    arm_at_full: f64,
    rod_at_full: f64,
    bow_at_full: f64,
    /// A rod's length.
    rod: f64,
    arms: [f64; N],
    /// Per leg its two rods: too long by, and bowed by, m.
    longer: [[f64; 2]; N],
    bows: [[f64; 2]; N],
}

impl<const N: usize> Lengths<N> {
    /// Of a delta with forearm rods `rod` m long.
    pub fn new(cfg: &Config, rod: f64) -> Result<Self, ConfigError> {
        Ok(Self {
            arm_at_full: law(cfg, "arm_length_error_at_full_m")?,
            rod_at_full: law(cfg, "rod_length_error_at_full_m")?,
            bow_at_full: law(cfg, "rod_bow_at_full_m")?,
            rod,
            arms: [0.0; N],
            longer: [[0.0; 2]; N],
            bows: [[0.0; 2]; N],
        })
    }

    pub fn arm_parts<'a>(motors: impl Iterator<Item = &'a str>) -> impl Iterator<Item = FaultPart> {
        motors.map(|id| FaultPart { id: format!("arm.{id}"), kinds: vec!["length_error"], needs: None })
    }

    /// The rods', where the platform stays held.
    pub const ROD_KINDS: [&str; 2] = ["length_error", "bent"];

    /// Leg `leg`'s upper arm.
    pub fn set_arm(&mut self, leg: usize, severity: f64) {
        self.arms[leg] = severity * self.arm_at_full;
    }

    /// Rod `rod` (from 0); false for another kind.
    pub fn set_rod(&mut self, rod: usize, kind: &str, severity: f64) -> bool {
        match kind {
            "length_error" => self.longer[rod / 2][rod % 2] = severity * self.rod_at_full,
            "bent" => self.bows[rod / 2][rod % 2] = severity * self.bow_at_full,
            _ => return false,
        }
        true
    }

    /// What each upper arm and each forearm pair is too long by, m.
    pub fn arms(&self) -> [f64; N] {
        self.arms
    }
    pub fn forearms(&self) -> [f64; N] {
        std::array::from_fn(|i| {
            (0..2).map(|r| 0.5 * (self.longer[i][r] - nearer(self.bows[i][r], self.rod))).sum::<f64>()
        })
    }
}
