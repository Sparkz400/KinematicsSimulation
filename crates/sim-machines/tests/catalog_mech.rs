//! The catalogue's mechanics as the simulator uses them: other makers' gearboxes and which motor each fits, ball
//! screws, profile rail guides and linear motors, each against a figure worked out by hand from the catalogue's rows.

use sim_components::catalog::{
    GUIDE_CARRIAGES, GUIDE_STATIC_SAFETY, apply_axis, apply_gearbox, apply_motor, axes_for, gearbox_mass,
    gearboxes_for_motor, linear_motor_articles_for, mech_axes, paired_drive,
};
use sim_components::drive::DriveParams;
use sim_components::transmission::BallScrew;
use sim_core::Config;

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs()
}

fn screw_axis() -> Config {
    machine_joint_kit::SCREW.config()
}

fn linear_axis() -> Config {
    machine_joint_kit::LINEAR_MOTOR.config()
}

/// HIWIN's FDW 32-10B2 (ball_screws.csv): root diameter 27.324 mm... read from the row so the figure follows the data;
/// the hand calculation is in the comments.
#[test]
fn a_catalogue_screws_allowed_speed_agrees_with_the_makers_critical_speed_formula() {
    let mut cfg = screw_axis();
    apply_axis(&mut cfg, "25-5B2-FDW", None).unwrap();
    let screw = BallScrew::from_config(&cfg).unwrap();
    // 25-5B2-FDW: root diameter 22.324 mm; the screw axis: 1000 mm between the bearings, fixed-supported.
    assert!(close(screw.root_diameter, 0.022324, 1e-12));
    // HIWIN (ball_screw_mountings.csv, fixed-supported): Nc = f dr / L^2 10^7 = 18.6719 * 22.324 / 1000^2 * 1e7
    //   = 4168.3 r/min, and the permissible Np = 0.8 Nc = 3334.6 r/min.
    // The simulator: the first bending mode of a steel beam of the root diameter, (lambda / L)^2 sqrt(E I / (rho A))
    //   = 3.926602^2 * 0.022324 / 4 * sqrt(2.06e11 / 7850) = 15.4182 * 0.005581 * 5122.75 = 440.8 rad/s
    //   = 4209.4 r/min: 1.0 % above HIWIN's, whose factor holds its own E and rho.
    assert!(close(screw.critical_speed_rpm(), 4209.4, 1e-3), "{}", screw.critical_speed_rpm());
    assert!(close(screw.allowed_speed_rpm(), 0.8 * 4168.3, 0.015), "{}", screw.allowed_speed_rpm());
}

#[test]
fn a_guide_sets_life_is_the_cube_of_its_carriages_rating_over_the_load() {
    let mut cfg = linear_axis();
    apply_axis(&mut cfg, "HGH25CAx4", None).unwrap();
    // HGH25CA: C 34900 N for 50 km, C0 52820 N (linear_guides.csv); four carriages.
    let rating = cfg.f64("ratings.guide_dynamic_load_rating_n").unwrap();
    assert_eq!(GUIDE_CARRIAGES, 4.0);
    assert!(close(rating, 4.0 * 34900.0, 1e-12));
    assert!(close(cfg.f64("ratings.guide_max_load_n").unwrap(), 4.0 * 52820.0 / GUIDE_STATIC_SAFETY, 1e-12));
    // L10 = (C / P)^3 * 50 km (analysis::guide_life_km) at a mean load of 20000 N on the set:
    //   (139600 / 20000)^3 * 50 = 6.98^3 * 50 = 340.07 * 50 = 17003.6 km.
    let life = (rating / 20000.0_f64).powi(3) * 50.0;
    assert!(close(life, 17003.6, 1e-4), "{life}");
}

#[test]
fn a_screw_too_fast_for_the_axis_is_refused_before_any_motor_is_tried() {
    let cfg = screw_axis();
    let axes = mech_axes(&cfg);
    let refusal = |name: &str| axes.iter().find(|(n, ..)| n == name).map(|(_, r, _)| *r);
    // 0.8 m/s on a 5 mm lead is 9600 r/min: above 0.8 x 4168 r/min of the 25 x 5 at 1 m (and its d n of 70000).
    assert_eq!(refusal("25-5B2-FDW"), Some("axis-speed"));
    // A 25 x 25... the longest lead of the 25 mm screws carries it where the catalogue has one: 1920 r/min at 25 mm.
    assert!(axes.iter().any(|(_, r, _)| r.is_empty()), "{axes:?}");
    // The screw config rates no guides: the screws are tried alone, and `axes_for` lists them.
    assert!(axes.iter().all(|(n, ..)| !n.contains('+')));
    assert_eq!(axes_for(&cfg).len(), axes.len());
}

#[test]
fn a_linear_motors_force_follows_its_current_and_force_constant() {
    let mut cfg = linear_axis();
    let article = "1FN3050-2WC00-0xAx";
    assert!(linear_motor_articles_for("s120").contains(&article));
    apply_motor(&mut cfg, article, "s120").unwrap();
    // linear_motors_1fn3.csv: kF 73.6 N/A, FN 200 N at IN 2.72 A, FMAX 550 N at IMAX 8.15 A, coil 3 kg.
    assert!(close(cfg.f64("motor.torque_constant_nm_a").unwrap(), 73.6, 1e-12));
    assert!(close(cfg.f64("motor.rotor_inertia_kgm2").unwrap(), 3.0, 1e-12));
    assert!(close(cfg.f64("linear_motor.attraction_force_n").unwrap(), 996.0, 1e-12));
    let drive = DriveParams::from_config(&cfg, 62.5e-6, 125e-6).unwrap();
    // Saturation s = 1 - FMAX / (kF IMAX) = 1 - 550 / 599.84 = 0.08309; F(I) = kF I (1 - s (I / IMAX)^2).
    // At IMAX: 73.6 * 8.15 * (1 - 0.08309) = 550 N. At IN: 73.6 * 2.72 * (1 - 0.08309 * 0.11139) = 198.3 N, within 1 %
    // of the printed FN.
    assert!(close(drive.torque_of(8.15), 550.0, 1e-9), "{}", drive.torque_of(8.15));
    assert!(close(drive.torque_of(2.72), 198.34, 1e-3), "{}", drive.torque_of(2.72));
    // The S120 Motor Module for it: the smallest Single Motor Module whose rated current carries IN.
    assert!(!paired_drive(article, "s120").is_empty());
}

#[test]
fn siemens_offers_its_sp_gearbox_on_the_1ft2_only() {
    // The equipment manual, chapter 3.1: "Coaxial precision gearbox only for 1FT2".
    let on_1fk2 = gearboxes_for_motor("1FK2105-4AF", "siemens-sp");
    assert!(on_1fk2.is_empty(), "{on_1fk2:?}");
    let on_1ft2 = gearboxes_for_motor("1FT2105-4AF", "siemens-sp");
    assert!(on_1ft2.contains(&"SP100-05-20".to_string()), "{on_1ft2:?}");
    // The same frame takes the NRB on either motor.
    assert!(!gearboxes_for_motor("1FK2105-4AF", "siemens-nrb").is_empty());
    // As a size prefix, as the search took it before: the same.
    assert!(gearboxes_for_motor("1FK2105-4AF", "SP100").is_empty());
}

#[test]
fn the_reduced_backlash_option_and_the_sp_mass_come_from_the_table() {
    let mut cfg = linear_axis();
    apply_gearbox(&mut cfg, "SP100-05-20-r").unwrap();
    // gearbox_sp.csv: 3 arcmin reduced (Table 6-68), 5 standard; 7.3 kg (Table 6-72, the 1FT2105's column).
    assert!(close(cfg.f64("gearbox.backlash_rad").unwrap(), 3.0 / 60.0 * std::f64::consts::PI / 180.0, 1e-9));
    apply_gearbox(&mut cfg, "SP100-05-20").unwrap();
    assert!(close(cfg.f64("gearbox.backlash_rad").unwrap(), 5.0 / 60.0 * std::f64::consts::PI / 180.0, 1e-9));
    assert_eq!(gearbox_mass("SP100-05-20"), Some(7.3));
    assert_eq!(gearbox_mass("SP100-05-20-r"), Some(7.3));
    // A strain wave gear brings its stiffness curve: K1 for the stiffness, K2, K3 and the knees.
    apply_gearbox(&mut cfg, "CSF32-14-100").unwrap();
    assert!(cfg.f64("gearbox.stiffness_k3_nm_rad").unwrap() > cfg.f64("gearbox.stiffness_nm_rad").unwrap());
}

/// A mechanical axis in the parts list, by its pieces, by hand: the screw 25-5B2-FDW, whose row prints no mass, as a
/// steel bar of its 25 mm over the 1 m of the config, 7850 pi 0.025^2 / 4 = 3.8534 kg; four HGH25CA of 0.51 kg with two
/// rails of 3.21 kg/m as long as the config's stroke and two carriages of 84 mm.
#[test]
fn a_screw_and_its_guides_are_lines_of_the_parts_list() {
    use sim_components::catalog::{parts_list, resolve};
    let of = |entry: &sim_core::MachineEntry, axis: &str| {
        let mut cfg = entry.config();
        cfg.set_text(&format!("parts.axis = {axis:?}")).unwrap();
        let resolved = resolve(entry, &cfg).unwrap();
        (parts_list(entry, &cfg, &resolved).unwrap(), resolved)
    };
    let (screw, _) = of(&machine_joint_kit::SCREW, "25-5B2-FDW");
    assert_eq!((screw.len(), screw[0].count, screw[0].table), (1, 1.0, "hiwin/ball_screws.csv"));
    assert!(close(screw[0].mass_kg.unwrap(), 3.8534, 1e-4), "{screw:?}");
    let (guides, cfg) = of(&machine_joint_kit::LINEAR_MOTOR, "HGH25CAx4");
    assert_eq!((guides[0].name.as_str(), guides[0].count, guides[0].maker()), ("HGH25CA", 4.0, "hiwin"));
    let rail = cfg.f64("ratings.guide_rail_length_m").unwrap_or(cfg.f64("slide.stroke_m").unwrap() + 2.0 * 0.084);
    assert!(close(guides[0].mass_kg.unwrap(), 4.0 * 0.51 + 2.0 * rail * 3.21, 1e-9), "{guides:?}");
}

/// Festo ESBF-BS-40-10P (catalogue 2025/11, pp. 7 to 9) on the screw axis's stroke of 0.8 m. Efficiency at 3000 N and 5.6 N m:
/// 3000 * 0.010 / (2 pi 5.6) = 0.85262. 3000 N times the static safety of 2 as the rating the check divides again. The piston,
/// 0.467 + 2.6 * 0.8 = 2.547 kg, on the carriage of 15 kg. At 0.8 m/s 4800 r/min. Printed inertia J0 + JH s = 7.8e-6 + 4.8e-5 *
/// 0.8 = 4.620e-5 kg m2, of it the piston's 2.547 * (0.010 / 2 pi)^2 = 6.452e-6; a steel shaft of 16 mm and the travel's
/// 0.8 m has 4.041e-5, 1.4 % more together. Core: (32 (4.8e-5 - 2.6 * 2.533e-6) / (pi 7850))^(1/4) = 15.225 mm.
#[test]
fn an_electric_cylinder_is_the_screw_of_a_slide() {
    let mut cfg = screw_axis();
    apply_axis(&mut cfg, "ESBF-BS-40-10P", None).unwrap();
    let screw = BallScrew::from_config(&cfg).unwrap();
    assert!(close(screw.efficiency, 0.85262, 1e-4) && screw.lead == 0.01, "{screw:?}");
    assert!(close(screw.allowed_static_force(), 3000.0, 1e-9) && close(screw.allowed_speed_rpm(), 4800.0, 1e-9));
    assert!(close(screw.root_diameter, 0.015225, 1e-4), "{}", screw.root_diameter);
    assert!(close(cfg.f64("mass.carriage_kg").unwrap(), 17.547, 1e-9));
    let turning = screw.inertia() + 2.547 * (0.01 / std::f64::consts::TAU).powi(2);
    assert!(close(turning, 1.014 * 4.62e-5, 2e-3), "{turning}");
    // An EPCC-BS-60-12P (catalogue 2025/09, pp. 5 and 6) at 0.4 m: 7.79e-6 + 0.4 * 1.519e-5 = 1.3866e-5 kg m2, of it the piston's
    // (0.305 + 0.4 * 0.65) * (0.012 / 2 pi)^2 = 2.061e-6. A shaft of 12 mm and 0.4 m has only 6.39e-6 of the 1.1805e-5 left: it
    // is taken 0.4 * 1.1805 / 0.639 = 0.7387 m long.
    let mut short = screw_axis();
    short.set_text("slide.stroke_m = 0.4").unwrap();
    apply_axis(&mut short, "EPCC-BS-60-12P", None).unwrap();
    let screw = BallScrew::from_config(&short).unwrap();
    assert!(close(screw.inertia(), 1.1805e-5, 1e-3) && close(screw.length, 0.7387, 1e-3), "{screw:?}");
    // The axis asks for 8 m/s2, the pitch of 5 mm allows 5; a stroke of 0.8 m is too long for an EPCC; the lead screw's
    // efficiency, 1000 * 0.003 / (2 pi 2.4) = 0.20, locks it.
    let refused = |name: &str, set: &str| {
        let mut cfg = screw_axis();
        cfg.set_text(set).unwrap();
        apply_axis(&mut cfg, name, None).unwrap_err().detail().to_string()
    };
    let as_it_is = "slide.incline_deg = 0.0";
    assert!(refused("ESBF-BS-40-5P", as_it_is).contains("max_acceleration_m_s2 = 8, 5"));
    assert!(refused("EPCC-BS-60-12P", as_it_is).contains("slide.stroke_m = 0.8"));
    assert!(refused("ESBF-LS-40-3P", "axis.x.max_acceleration_m_s2 = 2.0").contains("self-locking: efficiency = 0.20"));
    assert!(apply_axis(&mut linear_axis(), "ESBF-BS-40-10P", None).is_err());
}

/// WITTENSTEIN VH+050MF, hub 24, ratio 28 (alpha Advanced Line, MF 1-stage): T2alpha 204 N m, efficiency 0.72 at full load,
/// inertia 1.1e-4 kg m2. On the rotary table the worm at its lead angle of 8 degrees: rho = atan(tan 8 / 0.72) - 8 =
/// 11.0450 - 8 = 3.0450 degrees, mu = tan(3.0450) cos 20 = 0.049987; it is driven back at tan(8 - 3.0450) / tan 8 =
/// 0.6169 (by the usual 2 - 1 / eta: 0.6111).
#[test]
fn a_worm_gearbox_makes_the_table_a_worm_table() {
    let entry = &machine_joint_kit::ROTARY_TABLE;
    let mut cfg = entry.config();
    apply_gearbox(&mut cfg, "VH+050MF-24-28").unwrap();
    assert_eq!(cfg.get("table.gear").unwrap().as_str(), Some("worm"));
    for (key, value) in [
        ("gearbox.ratio", 28.0),
        ("gearbox.efficiency", 0.72),
        ("gearbox.inertia_at_input_kgm2", 1.1e-4),
        ("ratings.gearbox_rated_torque_nm", 204.0),
        ("ratings.gearbox_max_torque_nm", 204.0),
        ("worm.friction_coefficient", 0.049987),
    ] {
        assert!(close(cfg.f64(key).unwrap(), value, 1e-4), "{key} = {}", cfg.f64(key).unwrap());
    }
    let worm = sim_components::transmission::WormGear::from_config(&cfg).unwrap();
    assert!(close(worm.efficiency(), 0.72, 1e-9) && close(worm.back_efficiency(), 0.6169, 1e-3), "{worm:?}");
    (entry.build)(&cfg).unwrap();
    let estimated = sim_components::catalog::estimated_gearbox_data(&cfg, "VH+050MF-24-28");
    assert!(estimated.contains(&"worm-rated-torque") && !estimated.contains(&"worm-back-driving"), "{estimated:?}");
    // On a belt axis the simulator loses the same both ways, and says so.
    let axis = machine_single_axis::ENTRY.config();
    assert!(sim_components::catalog::estimated_gearbox_data(&axis, "VH+050MF-24-28").contains(&"worm-back-driving"));
    // Only a search that names them tries worm gearboxes.
    let names = |series: &str| gearboxes_for_motor("1FK2205-4AF", series);
    let worm = |names: &[String]| names.iter().filter(|n| n.starts_with('V')).count();
    assert_eq!((worm(&names("")), worm(&names("wittenstein"))), (0, 0));
    assert!(worm(&names("wittenstein-worm")) > 0 && worm(&names("VH+050")) > 0);
}

/// Siemens 1FW3150-1.H with the hollow shaft (configuration manual 6SN1197-0AD70-0BP5, table 4-4): 105 N m at 7.3 A, 200 N m at
/// 17 A, 0.12 kg m2, 14 poles, at most 630 r/min on the converter (the shaft takes 1700). It turns a rotary table without a gear.
#[test]
fn a_torque_motor_turns_a_table_without_a_gear() {
    let entry = &machine_joint_kit::ROTARY_TABLE;
    let mut cfg = entry.config();
    let article = "1FW3150-1.H-hollow";
    let offered = |cfg: &Config| sim_components::catalog::articles_for(cfg, "s120").contains(&article);
    assert!(!offered(&cfg));
    cfg.set_text("gearbox.ratio = 1.0").unwrap();
    assert!(offered(&cfg));
    apply_motor(&mut cfg, article, "s120").unwrap();
    for (key, value) in [
        ("motor.rotor_inertia_kgm2", 0.12),
        ("motor.stall_current_a", 7.3),
        ("motor.torque_constant_nm_a", 105.0 / 7.3),
        ("motor.max_current_a", 17.0),
        ("motor.pole_pairs", 7.0),
        ("drive.peak_torque_nm", 200.0),
    ] {
        assert!(close(cfg.f64(key).unwrap(), value, 1e-4), "{key} = {}", cfg.f64(key).unwrap());
    }
    (entry.build)(&cfg).unwrap();
    // 7.3 A: the smallest Motor Module with 9 A.
    assert!(!paired_drive(article, "s120").is_empty());
}
