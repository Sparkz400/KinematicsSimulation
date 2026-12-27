//! The friction of a machine's parts from their geometry, load, speed and lubricant, by the formulas their makers and the
//! gear literature publish. They stand in for an estimate in a config until the machine is measured: a component study
//! (`study`, `sim-cli component`) prints them with their inputs.
//!
//! - `rolling_bearing`: "The SKF model for calculating the frictional moment" (SKF, 15 pages): rolling and sliding
//!   friction, contact seals. Its drag losses in an oil bath are left out: right for grease and oil-air only.
//! - `gear_mesh`: the load-dependent loss of an involute pair or of a pinion on its rack. Ohlendorf's loss factor and
//!   Schlenk's mean coefficient of friction, both as Fernandes, Marques, Martins and Seabra print them ("Influence of gear
//!   loss factor on the power loss prediction", Mech. Sci. 6 (2015) 81-88, Eqs. (2) and (13)).

/// SKF's constants of a ball bearing series: deep groove (Table 2a) or single-row angular contact (Table 2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Series {
    /// R1, R2, S1, S2.
    DeepGroove([f64; 4]),
    /// R1, R2, S1, S2 and R3 = S3, the balls' centrifugal force.
    AngularContact([f64; 5]),
}

impl Series {
    /// By the series as SKF writes it: "60", "62", "63", "64", "160", "161", "618", "619" and the other deep groove series
    /// of Table 2a; "72B", "73B", "72AC", "73AC" and "angular" (all other single-row angular contact bearings).
    pub fn from_name(name: &str) -> Option<Self> {
        use Series::{AngularContact as A, DeepGroove as D};
        Some(match name {
            "2" | "3" => D([4.4e-7, 1.7, 2.00e-3, 100.0]),
            "42" | "43" => D([5.4e-7, 0.96, 3.00e-3, 40.0]),
            "60" | "630" => D([4.1e-7, 1.7, 3.73e-3, 14.6]),
            "62" | "622" => D([3.9e-7, 1.7, 3.23e-3, 36.5]),
            "63" | "623" => D([3.7e-7, 1.7, 2.84e-3, 92.8]),
            "64" => D([3.6e-7, 1.7, 2.43e-3, 198.0]),
            "160" | "161" => D([4.3e-7, 1.7, 4.63e-3, 4.25]),
            "617" | "618" | "628" | "637" | "638" => D([4.7e-7, 1.7, 6.50e-3, 0.78]),
            "619" | "639" => D([4.3e-7, 1.7, 4.75e-3, 3.6]),
            "72B" => A([4.33e-7, 2.02, 1.82e-2, 0.71, 2.44e-12]),
            "73B" => A([4.54e-7, 2.02, 1.64e-2, 0.71, 1.84e-12]),
            "72AC" => A([3.58e-7, 3.64, 1.14e-2, 1.55, 3.55e-12]),
            "73AC" => A([3.48e-7, 3.64, 9.85e-3, 1.55, 1.66e-12]),
            "angular" => A([5.03e-7, 1.97, 1.30e-2, 0.68, 1.90e-12]),
            _ => return None,
        })
    }

    /// K_Z of Table 4.
    fn starvation(&self) -> f64 {
        match self {
            Self::DeepGroove(_) => 3.1,
            Self::AngularContact(_) => 4.4,
        }
    }
}

/// A grease-lubricated ball bearing at one operating point, SI units.
#[derive(Debug, Clone, Copy)]
pub struct Bearing {
    pub series: Series,
    pub bore: f64,
    pub outside: f64,
    /// C0, N; read for a deep groove bearing with an axial load.
    pub static_rating: f64,
    pub radial: f64,
    pub axial: f64,
    /// rad/s.
    pub speed: f64,
    /// The base oil's kinematic viscosity at the bearing's temperature, m2/s.
    pub viscosity: f64,
    /// mu_EHL, the sliding friction with a full film: 0.05 with mineral, 0.04 with synthetic oil (SKF, page 5).
    pub film_coefficient: f64,
}

impl Bearing {
    /// [rolling, sliding] moment in N m (M_rr and M_sl of the SKF model, seals apart).
    pub fn moments(&self) -> [f64; 2] {
        let (d, outer) = (self.bore * 1e3, self.outside * 1e3);
        let dm = 0.5 * (d + outer);
        let n = self.speed.abs() * 30.0 / std::f64::consts::PI;
        let nu = self.viscosity * 1e6;
        let (fr, fa) = (self.radial.abs(), self.axial.abs());
        let (rolling, sliding) = match self.series {
            Series::DeepGroove([r1, _, s1, _]) if fa == 0.0 => {
                (r1 * dm.powf(1.96) * fr.powf(0.54), s1 * dm.powf(-0.26) * fr.powf(5.0 / 3.0))
            }
            Series::DeepGroove([r1, r2, s1, s2]) => {
                let sin = (24.6 * (fa / self.static_rating).powf(0.24)).to_radians().sin();
                (
                    r1 * dm.powf(1.96) * (fr + r2 / sin * fa).powf(0.54),
                    s1 * dm.powf(-0.145) * (fr.powi(5) + s2 * dm.powf(1.5) / sin * fa.powi(4)).cbrt(),
                )
            }
            Series::AngularContact([r1, r2, s1, s2, r3]) => {
                let fg = r3 * dm.powi(4) * n * n;
                let four_thirds = |x: f64| x.powf(4.0 / 3.0);
                (
                    r1 * dm.powf(1.97) * (fr + fg + r2 * fa).powf(0.54),
                    s1 * dm.powf(0.26) * (four_thirds(fr + fg) + s2 * four_thirds(fa)),
                )
            }
        };
        // Inlet shear heating, and the raceways' starvation with grease (K_rs = 6e-8).
        let heating = 1.0 / (1.0 + 1.84e-9 * (n * dm).powf(1.28) * nu.powf(0.64));
        let starved = (-6e-8 * nu * n * (d + outer) * (self.series.starvation() / (2.0 * (outer - d))).sqrt()).exp();
        let mixed = (-2.6e-8 * (n * nu).powf(1.4) * dm).exp();
        // mu_bl: 0.15 to start, 0.12 in motion.
        let boundary = if n == 0.0 { 0.15 } else { 0.12 };
        let coefficient = mixed * boundary + (1.0 - mixed) * self.film_coefficient;
        [heating * starved * rolling * (nu * n).powf(0.6) * 1e-3, sliding * coefficient * 1e-3]
    }
}

/// The friction of a deep groove bearing's two contact seals, N m (SKF, Table 3): "RSL", "RSH" or "RS1", for the bearing's
/// outside diameter and the seals' counterface diameter in m. `None` for another seal or a size the table leaves out.
pub fn seal_moment(kind: &str, outside: f64, counterface: f64) -> Option<f64> {
    let (outer, ds) = (outside * 1e3, counterface * 1e3);
    let (k1, k2) = match kind {
        "RSL" if outer <= 25.0 => (0.0, 0.0),
        "RSL" if outer <= 52.0 => (0.0018, 0.0),
        "RSH" if outer <= 52.0 => (0.028, 2.0),
        "RS1" if outer <= 62.0 => (0.023, 2.0),
        "RS1" if outer <= 80.0 => (0.018, 20.0),
        "RS1" if outer <= 100.0 => (0.018, 15.0),
        "RS1" => (0.018, 0.0),
        _ => return None,
    };
    Some((k1 * ds.powf(2.25) + k2) * 1e-3)
}

/// The wheel a pinion meshes with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Mate {
    /// Its teeth, tip radius and the pair's centre distance, m.
    Wheel { teeth: f64, tip_radius: f64, centre_distance: f64 },
    /// How far the rack's tips stand beyond the pinion's pitch line, m.
    Rack { addendum: f64 },
}

/// An external involute pair, or a pinion on its rack, at one operating point, SI units.
#[derive(Debug, Clone, Copy)]
pub struct GearMesh {
    pub teeth: f64,
    /// The normal module, m.
    pub module: f64,
    /// The normal pressure angle and the helix angle, rad.
    pub pressure_angle: f64,
    pub helix: f64,
    pub tip_radius: f64,
    pub mate: Mate,
    pub face_width: f64,
    /// The tangential force at the pinion's pitch circle z m / (2 cos beta), N, and that circle's speed, m/s.
    pub force: f64,
    pub speed: f64,
    /// The oil's dynamic viscosity at its temperature, Pa s.
    pub viscosity: f64,
    /// The mean arithmetic roughness of the two flanks, m.
    pub roughness: f64,
    /// X_L, 1 for a mineral oil; from tests for another.
    pub lubricant: f64,
}

/// What `GearMesh::losses` works out.
#[derive(Debug, Clone, Copy)]
pub struct MeshLoss {
    /// Of the transverse section, epsilon_alpha.
    pub contact_ratio: f64,
    pub loss_factor: f64,
    pub coefficient: f64,
    /// 1 - mu H_V: the share of the power the teeth pass on, bearings, seals and churning apart.
    pub efficiency: f64,
}

impl GearMesh {
    /// `None` where the pair does not mesh: base circles further apart than the centres, tips below the base circle, or
    /// less than one tooth in contact (`contact_ratio` and the helix's overlap together).
    pub fn losses(&self) -> Option<MeshLoss> {
        let (z1, cos_helix) = (self.teeth, self.helix.cos());
        // The transverse section.
        let angle = (self.pressure_angle.tan() / cos_helix).atan();
        let pitch = |z: f64| z * self.module / (2.0 * cos_helix);
        let base = |z: f64| pitch(z) * angle.cos();
        let base_helix = (self.helix.sin() * self.pressure_angle.cos()).asin();
        let base_pitch = std::f64::consts::TAU * base(z1) / z1;
        // The path of contact beyond the pitch point up to a wheel's tip, in base pitches.
        let beyond = |z: f64, tip: f64, working: f64| {
            ((tip.powi(2) - base(z).powi(2)).sqrt() - base(z) * working.tan()) / base_pitch
        };
        let (working, inverse_ratio, ends, curvature) = match self.mate {
            Mate::Wheel { teeth: z2, tip_radius, centre_distance } => {
                let working = ((base(z1) + base(z2)) / centre_distance).acos();
                let (rho1, rho2) = (base(z1) * working.tan(), base(z2) * working.tan());
                let ends = [beyond(z1, self.tip_radius, working), beyond(z2, tip_radius, working)];
                (working, z1 / z2, ends, rho1 * rho2 / (rho1 + rho2))
            }
            Mate::Rack { addendum } => {
                let ends = [beyond(z1, self.tip_radius, angle), addendum / (angle.sin() * base_pitch)];
                (angle, 0.0, ends, base(z1) * angle.tan())
            }
        };
        let contact_ratio = ends[0] + ends[1];
        let overlap = self.face_width * self.helix.sin() / (std::f64::consts::PI * self.module);
        // (A NaN from a root or an arc cosine without a value fails here too.)
        if !(ends[0] > 0.0 && ends[1] > 0.0 && contact_ratio + overlap.abs() >= 1.0) {
            return None;
        }
        let loss_factor = std::f64::consts::PI * (1.0 + inverse_ratio) / (z1 * base_helix.cos())
            * (1.0 - contact_ratio + ends[0].powi(2) + ends[1].powi(2));
        // At the pitch point both flanks roll at the pitch line's speed times the sine of the working pressure angle.
        // The force and the speed are given at the reference circle; the working one is cos(alpha) / cos(working) wider.
        let normal = self.force.abs() / angle.cos();
        let sum_speed = 2.0 * self.speed.abs() * angle.cos() / working.cos() * working.sin();
        let coefficient = 0.048
            * (normal / (self.face_width * 1e3) / (sum_speed * curvature / base_helix.cos() * 1e3)).powf(0.2)
            * (self.viscosity * 1e3).powf(-0.05)
            * (self.roughness * 1e6).powf(0.25)
            * self.lubricant;
        Some(MeshLoss { contact_ratio, loss_factor, coefficient, efficiency: 1.0 - coefficient * loss_factor })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fzg(z1: f64, z2: f64, module: f64, tips: [f64; 2]) -> GearMesh {
        GearMesh {
            teeth: z1,
            module,
            pressure_angle: 20f64.to_radians(),
            helix: 15f64.to_radians(),
            tip_radius: tips[0] / 2e3,
            mate: Mate::Wheel { teeth: z2, tip_radius: tips[1] / 2e3, centre_distance: 91.5e-3 },
            face_width: 0.023,
            force: 1000.0,
            speed: 5.0,
            viscosity: 0.05,
            roughness: 0.3e-6,
            lubricant: 1.0,
        }
    }

    /// The two helical FZG pairs of Fernandes et al. (2015), Table 1, whose contact ratios it prints there and whose loss
    /// factors after Ohlendorf in Table 2. (Its spur pair C40 is left out: the printed tip diameter 115.54 mm of the wheel
    /// does not give the printed contact ratio 1.44, which m (z + 2 + 2 x) = 118.54 mm does.)
    #[test]
    fn the_loss_factors_of_the_fzg_gears_are_the_published_ones() {
        for (mesh, contact, factor) in [
            (fzg(20.0, 30.0, 3.5e-3, [80.37, 116.57]), 1.45, 0.1639),
            (fzg(38.0, 57.0, 1.75e-3, [76.23, 111.73]), 0.93, 0.0739),
        ] {
            let got = mesh.losses().unwrap();
            assert!((got.contact_ratio - contact).abs() < 0.015, "{got:?}");
            assert!((got.loss_factor / factor - 1.0).abs() < 1e-3, "{got:?}");
        }
    }

    /// A spur pinion of 20 teeth, module 2, addendum m, on a rack of addendum m, by hand: base pitch pi 2 cos 20 = 5.9043
    /// mm; the rack's end 2 / sin 20 / 5.9043 = 0.99040, the pinion's (sqrt(22^2 - 18.7939^2) - 20 sin 20) / 5.9043 =
    /// (11.4364 - 6.8404) / 5.9043 = 0.77842; H_V = pi / 20 (1 - 1.76882 + 0.98090 + 0.60594) = 0.128493.
    /// With 2000 N at 1 m/s on 20 mm: 2128.36 N / 20 mm = 106.418 N/mm, v_sum = 2 sin 20 = 0.684040 m/s, rho = 6.84040 mm:
    /// mu = 0.048 (106.418 / 4.67911)^0.2 100^-0.05 0.8^0.25 = 0.048 * 1.86797 * 0.794328 * 0.945742 = 0.0673572;
    /// the teeth pass on 1 - 0.0673572 * 0.128493 = 0.991345.
    #[test]
    fn a_pinion_on_its_rack_loses_the_hand_calculated_share() {
        let mesh = GearMesh {
            teeth: 20.0,
            module: 2e-3,
            pressure_angle: 20f64.to_radians(),
            helix: 0.0,
            tip_radius: 22e-3,
            mate: Mate::Rack { addendum: 2e-3 },
            face_width: 20e-3,
            force: 2000.0,
            speed: 1.0,
            viscosity: 0.1,
            roughness: 0.8e-6,
            lubricant: 1.0,
        };
        let got = mesh.losses().unwrap();
        for (value, hand) in [
            (got.contact_ratio, 1.76882),
            (got.loss_factor, 0.128493),
            (got.coefficient, 0.0673572),
            (got.efficiency, 0.991345),
        ] {
            assert!((value / hand - 1.0).abs() < 2e-5, "{value} against {hand}");
        }
        // A wheel of a million teeth is a rack.
        let z2 = 1e6;
        let wheel = Mate::Wheel { teeth: z2, tip_radius: z2 * 1e-3 + 2e-3, centre_distance: (20.0 + z2) * 1e-3 };
        let far = GearMesh { mate: wheel, ..mesh }.losses().unwrap();
        assert!((far.efficiency - got.efficiency).abs() < 1e-6, "{far:?} against {got:?}");
        assert!(GearMesh { tip_radius: 18e-3, ..mesh }.losses().is_none(), "tips inside the base circle");
    }

    /// A 6205 (25 x 52 mm, dm 38.5 mm, C0 7800 N) on a grease of 100 mm2/s at 1500 r/min, by hand. Radial 500 N:
    /// G_rr = 3.9e-7 38.5^1.96 500^0.54 = 0.0143223, (nu n)^0.6 = 1275.42, shear heating 0.958211, starvation 0.847011:
    /// M_rr = 14.8257 N mm; G_sl = 3.23e-3 38.5^-0.26 500^(5/3) = 39.3791 with a full film's 0.05: M_sl = 1.96896 N mm.
    /// With 200 N axial alpha = 24.6 (200 / 7800)^0.24 = 10.2113 degrees: G_rr = 0.0335446, G_sl = 91.1387, so 34.7239
    /// and 4.55694 N mm. A 7205 B (same size) at 3000 r/min, 50 mm2/s, 300 N radial, 800 N axial: F_g = 48.2475 N,
    /// G_rr = 0.0345280, G_sl = 363.140, factors 0.936363 and 0.820520: 33.8345 and 18.1570 N mm.
    #[test]
    fn a_ball_bearings_friction_is_the_skf_models_by_hand() {
        let deep = Bearing {
            series: Series::from_name("62").unwrap(),
            bore: 0.025,
            outside: 0.052,
            static_rating: 7800.0,
            radial: 500.0,
            axial: 0.0,
            speed: 1500.0 * std::f64::consts::PI / 30.0,
            viscosity: 100e-6,
            film_coefficient: 0.05,
        };
        let angular = Bearing {
            series: Series::from_name("72B").unwrap(),
            radial: 300.0,
            axial: 800.0,
            speed: 100.0 * std::f64::consts::PI,
            viscosity: 50e-6,
            ..deep
        };
        for (bearing, hand) in [
            (deep, [14.8257e-3, 1.96896e-3]),
            (Bearing { axial: 200.0, ..deep }, [34.7239e-3, 4.55694e-3]),
            (angular, [33.8345e-3, 18.1570e-3]),
        ] {
            for (got, hand) in bearing.moments().into_iter().zip(hand) {
                assert!((got / hand - 1.0).abs() < 1e-5, "{got} against {hand}");
            }
        }
        // To start: 0.15 G_sl and no rolling friction.
        let start = Bearing { speed: 0.0, ..deep }.moments();
        assert!(start[0] == 0.0 && (start[1] / (0.15 * 39.3791e-3) - 1.0).abs() < 1e-5, "{start:?}");
        assert_eq!(Series::from_name("6205"), None);
    }

    /// RS1 seals of a 6205 on a 31.8 mm counterface: 0.023 * 31.8^2.25 + 2 = 57.232 N mm, 3.4 times the bearing's own
    /// friction above, as SKF warns.
    #[test]
    fn the_contact_seals_take_what_the_table_says() {
        let moment = seal_moment("RS1", 0.052, 0.0318).unwrap();
        assert!((moment - 0.0572318).abs() < 1e-6, "{moment}");
        assert_eq!(seal_moment("RSL", 0.052, 0.0318), Some(0.0018 * 31.8f64.powf(2.25) * 1e-3));
        assert_eq!((seal_moment("RSH", 0.062, 0.04), seal_moment("2Z", 0.052, 0.03)), (None, None));
    }
}
