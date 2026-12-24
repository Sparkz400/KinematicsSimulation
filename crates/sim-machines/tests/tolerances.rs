//! Manufacturing and assembly tolerances at the tool (`sim_components::tolerances`) against hand calculations.

use sim_components::finding::Findings;
use sim_components::tolerances::{Settings, study};
use sim_components::{error_budget, load_config};
use sim_core::{Config, MachineEntry};
use sim_machines::{find, load_file};
use std::path::Path;

fn file(name: &str) -> &'static MachineEntry {
    load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name))
        .unwrap_or_else(|e| panic!("{e}"))
}

/// The machine's config with `[tolerances]` of nothing but `own`, and the start pose where the study looks first.
fn config(entry: &'static MachineEntry, start: &str, own: &str) -> Config {
    let mut table = String::from("\n[tolerances]\n");
    let none =
        ["angle_rad", "joint_place_m", "zero_m", "zero_rad", "pitch_m_per_m", "squareness_rad", "straightness_m_per_m"];
    for key in none.into_iter().filter(|k| !own.contains(k)) {
        table += &format!("{key} = 0.0\n");
    }
    let mut cfg = load_config(entry, &(entry.default_config.to_string() + &table + own + "\n")).unwrap();
    cfg.set_text(&format!("start.pose = {start}")).unwrap();
    cfg
}

/// Every length of the class but those given has the tolerance 0.
fn exact_but(entry: &'static MachineEntry, cfg: &Config, given: &[(&str, f64)]) -> String {
    let found = study(entry, cfg, Settings { poses: 1, samples: 1, seed: 1 }).unwrap();
    let all = found.rows.iter().filter(|r| r.quantity == "tolerance_share_dimension");
    let mut names: Vec<String> = all.map(|r| r.of.split(" [").next().unwrap().to_string()).collect();
    names.extend(given.iter().map(|g| g.0.to_string()));
    names.sort();
    names.dedup();
    let one = |n: &String| {
        let t = given.iter().find(|g| g.0 == n).map_or(0.0, |g| g.1);
        format!("[[tolerances.of]]\nkey = \"{n}\"\nplus_minus = {t:?}\n")
    };
    names.iter().map(one).collect()
}

fn at_start(found: &Findings, quantity: &str) -> f64 {
    found.rows.iter().find(|r| r.quantity == quantity && r.of.starts_with("start ")).unwrap().value
}

const MANY: Settings = Settings { poses: 6, samples: 6000, seed: 7 };

/// The mean, 95 % and 99.7 % of |e| for a normal e of the standard deviation 1.
const BELL: [f64; 3] = [0.797_88, 1.959_96, 2.967_74];

/// The portal at (0.5, 0.3, 0.2), one cause at a time, in the size of one standard deviation, a third of the tolerance:
/// a zero of 0.3 mm on each of the three axes makes sqrt(3) x 0.1 mm at the tool, of which the mean length is
/// sqrt(8 / pi) x 0.1 = 0.1596 mm and the 95 % 0.2795 mm; a pitch of 3e-4 makes 1e-4 of the way from zero, 1e-4 x
/// sqrt(0.5^2 + 0.3^2 + 0.2^2) = 61.6 um; 3e-4 rad between each two axes 1e-4 x sqrt(0.3^2 + 2 x 0.2^2) = 41.2 um or the
/// like, each angle times the travel of the axis that leans.
#[test]
fn the_portal_s_errors_are_the_hand_calculated_ones() {
    let entry = file("xyz-portal.toml");
    let run = |own: &str| study(entry, &config(entry, "[0.5, 0.3, 0.2]", own), MANY).unwrap();
    let zero = run("zero_m = 3e-4");
    let [mean, most] = ["tolerance_mean", "tolerance_95"].map(|q| at_start(&zero, q));
    println!("{}", zero.csv());
    assert!((mean / 1.5958e-4 - 1.0).abs() < 0.02 && (most / 2.7955e-4 - 1.0).abs() < 0.03, "{mean} {most}");
    let rms = |found: &Findings, q: &str| found.get(q, "workspace").unwrap().value;
    for q in ["tolerance_rms", "tolerance_rms_linear"] {
        assert!((rms(&zero, q) / (3f64.sqrt() * 1e-4) - 1.0).abs() < 0.015, "{q}");
    }
    assert!(
        zero.rows.iter().filter(|r| r.quantity == "tolerance_share_zero").all(|r| (r.value - 100.0 / 3.0).abs() < 1e-3)
    );

    // The mean of sqrt(a^2 x^2 + b^2 y^2 + c^2 z^2) has no short formula: compared is a machine of one axis's error.
    let one = |own: &str, share: &str| {
        let found = run(own);
        let shares =
            found.rows.iter().filter(|r| r.quantity == share).map(|r| (r.of.clone(), r.value)).collect::<Vec<_>>();
        (at_start(&found, "tolerance_mean"), shares, found)
    };
    // Between the largest part's mean alone and the root of the sum of the squares.
    let (pitch, shares, _) = one("pitch_m_per_m = 3e-4", "tolerance_share_pitch");
    assert!(pitch > 0.5e-4 * BELL[0] && pitch < 0.38f64.sqrt() * 1e-4, "{pitch}");
    assert_eq!(shares.len(), 3);
    let (lean, shares, _) = one("squareness_rad = 3e-4", "tolerance_share_square");
    assert!(lean > 0.3e-4 * BELL[0] && lean < 0.17f64.sqrt() * 1e-4, "{lean} {shares:?}");
    assert_eq!(shares.len(), 3);
    // A bow has the same spread all along: 6e-4 per m of travel from peak to peak, a half of it three deviations.
    let travel: f64 = {
        let machine = (entry.build)(&entry.config()).unwrap();
        machine.axes().iter().map(|a| 2.0 * (1e-4 * (a.max - a.min)).powi(2)).sum()
    };
    let (_, _, bow) = one("straightness_m_per_m = 6e-4", "tolerance_share_straight");
    for q in ["tolerance_rms", "tolerance_rms_linear"] {
        assert!((rms(&bow, q) / travel.sqrt() - 1.0).abs() < 0.015, "{q}: {} against {}", rms(&bow, q), travel.sqrt());
    }
}

/// A SCARA of lengths in its file: its first arm's length alone, +-0.3 mm, moves the tool by the same length in every pose,
/// so the figures are those of the bell curve times 0.1 mm. The zero of the shoulder alone would turn the tool about it: with
/// all three turning zeros at 3e-4 rad the tool is 1e-4 x sqrt(r1^2 + r2^2) off, r1 and r2 its distances from shoulder and
/// elbow; the same angles as leans of the two axes lift the tool by as much, straight up, so that the mean is the bell curve's.
#[test]
fn the_scara_s_errors_are_the_hand_calculated_ones() {
    let entry = file("scara.toml");
    let plain = config(entry, "[0.0, 0.5, 0.05, 0.0]", "");
    let run = |own: &str, given: &[(&str, f64)]| {
        let text = format!("{own}\n{}", exact_but(entry, &plain, given));
        study(entry, &config(entry, "[0.0, 0.5, 0.05, 0.0]", &text), MANY).unwrap()
    };
    let arm = run("", &[("geometry.arm1_m", 3e-4)]);
    println!("{}", arm.csv());
    for (q, share) in ["tolerance_mean", "tolerance_95", "tolerance_997"].iter().zip(BELL) {
        for r in arm.rows.iter().filter(|r| r.quantity == *q) {
            assert!((r.value / (share * 1e-4) - 1.0).abs() < 0.06, "{q} {}: {}", r.of, r.value);
        }
    }
    assert!((arm.get("tolerance_share_dimension", "geometry.arm1_m [m]").unwrap().value - 100.0).abs() < 1e-6);
    // Elbow at 0.5 rad: r1^2 = a^2 + b^2 + 2 a b cos 0.5, r2 = b.
    let (a, b) = (0.325f64, 0.275f64);
    let r1 = (a * a + b * b + 2.0 * a * b * 0.5f64.cos()).sqrt();
    let rms = |found: &Findings| {
        // The mean of the length of a vector in a plane lies between that of one direction and of two alike.
        at_start(found, "tolerance_mean")
    };
    let zeros = rms(&run("zero_rad = 3e-4", &[]));
    let both = 1e-4 * r1.hypot(b);
    assert!(zeros > 0.97 * BELL[0] * both && zeros < 1.02 * 0.8863 * both, "{zeros} against {both}");
    // Lifted by the lean of shoulder and elbow alone; the quill's and the flange's axes go through the tool.
    let lean = rms(&run("squareness_rad = 3e-4", &[]));
    assert!((lean / (BELL[0] * both) - 1.0).abs() < 0.03, "{lean} against {both}");
}

/// A linear delta at the middle of its range: with H the height of the rods' lower ends below the carriages and R the
/// radius between them, a rod longer by d_k moves the plate so that r_k . dp = L d_k, r_k = (-R cos, -R sin, -H). The
/// three rods are three parts, each off on its own: sigma_z = L s / (sqrt(3) H), sigma_x = sigma_y = L s sqrt(2 / 3) / R.
/// With L = 1.1, R = 0.52 - 0.07 = 0.45, H = sqrt(L^2 - R^2) = 1.0037 m and s = 0.1 mm: 63.3 um and twice 199.6 um, 289.3
/// um together. Had all three the one error of the config's one value it would be L s / H = 109.6 um.
#[test]
fn each_rod_of_a_delta_has_its_own_error() {
    let entry = find("delta-linear").unwrap();
    let plain = config(entry, "[0.0, 0.0, -1.17]", "");
    let own = exact_but(entry, &plain, &[("geometry.rod_m", 3e-4)]);
    let found = study(entry, &config(entry, "[0.0, 0.0, -1.17]", &own), MANY).unwrap();
    println!("{}", found.csv());
    // Of the squares of the lengths the linear sum is exact at the start pose: 289.3 um; the mean of the length lies
    // between that of two like directions and three.
    let mean = at_start(&found, "tolerance_mean");
    let hand = 289.3e-6;
    assert!(mean > 0.8863 * hand * 0.98 && mean < 0.9213 * hand * 1.02, "{mean}");
    let [drawn, linear] = ["tolerance_rms", "tolerance_rms_linear"].map(|q| found.get(q, "workspace").unwrap().value);
    assert!((drawn / linear - 1.0).abs() < 0.03, "{drawn} {linear}");
}

/// The same delta with nothing but its joints' places, +-0.3 mm: across the plane of column and axis they move no rod
/// lengthwise at the middle of the range, the plate's joints in height do by d H / L, as a rod longer by that. So
/// sigma_z = s / sqrt(3) = 57.7 um and sigma_x = sigma_y = s (H / R) sqrt(2 / 3) = 182.1 um with s = 0.1 mm, 263.9 um
/// together. (The radii and the rods are lengths of the config, with the tolerance 0 here.)
#[test]
fn each_joint_on_a_deltas_legs_is_off_its_place() {
    let entry = find("delta-linear").unwrap();
    let plain = config(entry, "[0.0, 0.0, -1.17]", "");
    let own = format!("joint_place_m = 3e-4\n{}", exact_but(entry, &plain, &[]));
    let found = study(entry, &config(entry, "[0.0, 0.0, -1.17]", &own), MANY).unwrap();
    println!("{}", found.csv());
    let (mean, hand) = (at_start(&found, "tolerance_mean"), 263.9e-6);
    assert!(mean > 0.8863 * hand * 0.98 && mean < 0.9213 * hand * 1.02, "{mean}");
    assert!(found.notes.iter().all(|n| n.0 != "tolerances-no-lean"), "{:?}", found.notes);
}

/// A delta whose arms' axes lean, +-3e-4 rad about each of the two lines square to them, with the plate off the middle. By
/// hand: the axis of arm k at the radius R - r stands across its azimuth; leaning by e about the radius r_k or the vertical
/// z it takes the elbow la (r_k cos t - z sin t) out of the arm's plane by la sin t e or la cos t e, and the plate stands
/// where the three forearms, as long as before, still meet: three spheres about the elbows, solved here by Newton. The mean
/// miss of the six parts together is that of the sum of their six moves, each times a normal number.
#[test]
fn a_deltas_leaning_arms_move_its_plate_as_three_spheres_do() {
    let entry = find("delta-d3").unwrap();
    let at = [0.25, 0.1, -0.85];
    let start = format!("{at:?}");
    let plain = config(entry, &start, "");
    let own = format!("squareness_rad = 3e-4\n{}", exact_but(entry, &plain, &[]));
    let found = study(entry, &config(entry, &start, &own), MANY).unwrap();
    let cfg = plain;
    let of = |key: &str| cfg.f64(key).unwrap();
    let (e, la, lb) = (
        of("geometry.base_radius_m") - of("geometry.platform_radius_m"),
        of("geometry.upper_arm_m"),
        of("geometry.forearm_m"),
    );
    // Each elbow from the closed form of its circle and the sphere about the plate.
    let elbows: [[f64; 3]; 3] = std::array::from_fn(|k| {
        let (s, c) = (k as f64 * 120f64.to_radians()).sin_cos();
        let (x, y, z) = (c * at[0] + s * at[1] - e, -s * at[0] + c * at[1], -at[2]);
        // la (x cos t + z sin t) = (x^2 + y^2 + z^2 + la^2 - lb^2) / 2, the elbow out.
        let lean = (x * x + y * y + z * z + la * la - lb * lb) / (2.0 * la);
        let t = z.atan2(x) - (lean / x.hypot(z)).acos();
        [(e + la * t.cos()) * c, (e + la * t.cos()) * s, -la * t.sin()]
    });
    let meet = |elbows: &[[f64; 3]; 3]| {
        let mut p = at;
        for _ in 0..20 {
            let d = elbows.map(|b| [p[0] - b[0], p[1] - b[1], p[2] - b[2]]);
            let miss = d.map(|d| 0.5 * (lb * lb - d.iter().map(|v| v * v).sum::<f64>()));
            let step = solve(d, miss);
            (0..3).for_each(|k| p[k] += step[k]);
        }
        [p[0] - at[0], p[1] - at[1], p[2] - at[2]]
    };
    assert!(meet(&elbows).iter().all(|v| v.abs() < 1e-9), "{:?}", meet(&elbows));
    let sigma = 1e-4;
    let moves: Vec<[f64; 3]> = (0..6)
        .map(|i| {
            let (s, c) = ((i / 2) as f64 * 120f64.to_radians()).sin_cos();
            let mut bent = elbows;
            let b = &mut bent[i / 2];
            let out = sigma * if i % 2 == 0 { -b[2] } else { b[0] * c + b[1] * s - e };
            (b[0], b[1]) = (b[0] - s * out, b[1] + c * out);
            meet(&bent)
        })
        .collect();
    let mut seed = 1u64;
    let mut unit = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    };
    const N: usize = 100_000;
    let hand = (0..N)
        .map(|_| {
            let mut sum = [0.0; 3];
            for m in &moves {
                let g = (-2.0 * unit().ln()).sqrt() * (std::f64::consts::TAU * unit()).cos();
                (0..3).for_each(|k| sum[k] += g * m[k]);
            }
            sum.iter().map(|v| v * v).sum::<f64>().sqrt()
        })
        .sum::<f64>()
        / N as f64;
    let mean = at_start(&found, "tolerance_mean");
    println!("{mean} m against {hand} m by hand");
    assert!((mean / hand - 1.0).abs() < 0.02, "{mean} against {hand}");
}

/// x of a x = b, a by rows, by Cramer's rule.
fn solve(a: [[f64; 3]; 3], b: [f64; 3]) -> [f64; 3] {
    let det = |m: [[f64; 3]; 3]| {
        (0..3)
            .map(|k| m[0][k] * (m[1][(k + 1) % 3] * m[2][(k + 2) % 3] - m[1][(k + 2) % 3] * m[2][(k + 1) % 3]))
            .sum::<f64>()
    };
    std::array::from_fn(|k| {
        let mut with = a;
        (0..3).for_each(|r| with[r][k] = b[r]);
        det(with) / det(a)
    })
}

/// The URDF arm holds its lengths in its file: each of its six joints counts with a place of its own, +-0.3 mm along x, y
/// and z, and so does the flange against the last joint: 0.1 mm x sqrt(3 x 7) = 0.458 mm at the flange in every pose. A key no tool hangs on is refused; what a
/// config does not say is named.
#[test]
fn a_urdf_arm_counts_its_joints_places_and_what_is_assumed_is_said() {
    let entry = find("urdf-arm").unwrap();
    let found = study(entry, &config(entry, "[0.0, -0.5, 1.0, 0.0, 0.5, 0.0]", "joint_place_m = 3e-4"), MANY).unwrap();
    println!("{}", found.csv());
    let hand = 21f64.sqrt() * 1e-4;
    for q in ["tolerance_rms", "tolerance_rms_linear"] {
        assert!((found.get(q, "workspace").unwrap().value / hand - 1.0).abs() < 0.015, "{q}");
    }
    let entry = file("scara.toml");
    let assumed = study(entry, &entry.config(), Settings { poses: 2, samples: 100, seed: 1 }).unwrap();
    let said = &assumed.notes.iter().find(|n| n.0 == "tolerances-assumed").unwrap().1;
    assert!(["class", "zero_rad", "squareness_rad"].iter().all(|k| said.contains(k)), "{said}");
    let wrong = "[[tolerances.of]]\nkey = \"mass.payload_kg\"\nplus_minus = 0.1";
    let refused = study(entry, &config(entry, "[0.0, 0.5, 0.05, 0.0]", wrong), MANY).unwrap_err();
    assert_eq!((refused.key(), refused.detail().to_string()), ("error-tolerance-of", "mass.payload_kg".into()));
}

/// The error budget has a bar of the tolerances only where the config has them: on the belt axis with nothing but a zero
/// of 0.3 mm a deviation of 0.1 mm, beside the sums of the run, which stay as they were.
#[test]
fn the_error_budget_has_the_tolerances_as_a_bar_of_their_own() {
    let entry = find("single-axis").unwrap();
    let plain = error_budget::budget(entry, &entry.config()).unwrap();
    let given = error_budget::budget(entry, &config(entry, "[0.1]", "zero_m = 3e-4")).unwrap();
    for (a, b) in plain.moments.iter().zip(&given.moments) {
        assert!(a.geometry.is_none() && a.total == b.total && a.scatter() == b.scatter());
        let bar = b.geometry.as_ref().unwrap();
        assert!((bar.value - 1e-4).abs() < 1e-9, "{bar:?}");
    }
}

/// On every machine the study runs, no pulley, pinion or lead counts as a length to be made (its size is that of its pitch,
/// a hundredth of the length class), nor does a travel (where the axis stops is not where it is), a rack's helix (it scales
/// the reading as the pitch does) or a foil. A robot in a URDF file has its joints' places, one on a track too; a cable robot
/// has the points its cables leave at, and no winch that leans as a joint. The drawn machines and the
/// linear sum agree at the tolerances assumed, but for the 3 / sqrt(2 x 400) = 11 % that chance may do.
#[test]
fn every_machine_has_its_tolerances() {
    for entry in sim_machines::MACHINES {
        let found = match study(entry, &entry.config(), Settings { poses: 4, samples: 400, seed: 3 }) {
            Ok(found) => found,
            Err(e) => panic!("{}: {} {}", entry.id, e.key(), e.detail()),
        };
        let shares: Vec<_> = found.rows.iter().filter(|r| r.quantity.starts_with("tolerance_share")).collect();
        println!("{}:\n{}{:?}", entry.id, found.csv(), found.notes);
        assert!(!shares.is_empty(), "{}", entry.id);
        let has = |q: &str| shares.iter().any(|r| r.quantity == q);
        if entry.config().get("arm.urdf_file").is_ok() {
            assert!(has("tolerance_share_place"), "{}", entry.id);
        }
        if entry.config().get("frame.exits_m").is_ok() {
            assert!(shares.iter().any(|r| r.of.contains("frame.exits_m[0][")) && !has("tolerance_share_tilt"));
        }
        for r in &shares {
            let drive = ["lead", "pulley", "pinion", "drum"].iter().any(|w| r.of.contains(w));
            let made = r.quantity == "tolerance_share_dimension";
            assert!(!made || !drive || r.value < 0.1, "{}: {} {}", entry.id, r.of, r.value);
            let no_length = ["stroke", "helix", "thickness"].iter().any(|w| r.of.contains(w));
            assert!(!made || !no_length, "{}: {}", entry.id, r.of);
        }
        for (a, b) in [("tolerance_rms", "tolerance_rms_linear"), ("tolerance_angle_rms", "tolerance_angle_rms_linear")]
        {
            if let (Some(a), Some(b)) = (found.get(a, "workspace"), found.get(b, "workspace")) {
                assert!((a.value / b.value - 1.0).abs() < 0.11, "{}: {} {}", entry.id, a.value, b.value);
            }
        }
    }
}
