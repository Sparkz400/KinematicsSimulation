use super::*;
use crate::PLANAR_MOTOR;
use crate::tests::{lagrange_bias, near};
use sim_components::Sim;

/// The six drives' losses are the coils': four arrays in a pinwheel, each with a force upwards and one along the floor. With A
/// from the eight forces to the wrench, the forces of the least sum of squares for a wrench w are A^T (A A^T)^-1 w and that
/// sum is w^T (A A^T)^-1 w: A A^T has to be diagonal, and its entries the squares of the drives' force constants by one array's.
#[test]
fn six_drives_lose_what_the_four_arrays_coils_lose() {
    let (side, force) = (0.118, 3.0);
    let d = 0.25 * side;
    // Place, and the direction along the floor.
    let arrays = [([d, d], [1.0, 0.0]), ([-d, d], [0.0, 1.0]), ([-d, -d], [1.0, 0.0]), ([d, -d], [0.0, 1.0])];
    let mut columns = Vec::new();
    for ([x, y], [fx, fy]) in arrays {
        columns.push([0.0, 0.0, 1.0, y, -x, 0.0]);
        columns.push([fx, fy, 0.0, 0.0, 0.0, x * fy - y * fx]);
    }
    let one = force / 2.0;
    let k = constants(force, side);
    for r in 0..6 {
        for c in 0..6 {
            let entry: f64 = columns.iter().map(|a| a[r] * a[c]).sum();
            let own = if r == c { (k[r] / one).powi(2) } else { 0.0 };
            assert!((entry - own).abs() < 1e-12, "{r}, {c}: {entry}, by the drives {own}");
        }
    }
}

/// Floating still with its payload: (0.53 + 0.6) kg * 9.80665 = 11.08151 N, 3.693838 A at 3 N/A, 1.8 Ohm of it 24.5600 W at
/// the reference gap of 1 mm; at 2.5 mm the field is weaker by e^(2 pi 1.5 / 30) and the loss higher by e^(4 pi 1.5 / 30) =
/// 1.874456: 46.0367 W. The gap under the corners of a mover tilted by 0.02 rad at 2.5 mm: 2.5 - 59 sin 0.02 = 1.320079 mm.
#[test]
fn the_floating_mover_takes_the_hand_calculated_power() {
    let float = |pose: &str| {
        let mut cfg = PLANAR_MOTOR.config();
        cfg.set_text(&format!("start.pose = {pose}")).unwrap();
        // (The tilted mover's weight stands beside its hold: its torque adds a little.)
        let mut sim = Sim::new(&PLANAR_MOTOR, &cfg).unwrap();
        let [power, gap] = ["coils.power", "mover.gap"].map(|id| sim.signal_index(id).unwrap());
        let (mut sample, mut mean, mut n) = (Vec::new(), 0.0, 0.0);
        sim.run(0.2, |s| {
            sample.clear();
            s.sample(&mut sample);
            if s.time() > 0.1 {
                (mean, n) = (mean + sample[power], n + 1.0);
            }
        });
        [mean / n, sample[gap]]
    };
    near(float("[0.3, 0.2, 0.001, 0.0, 0.0, 0.0]")[0], 24.5600, 2e-3, "power at 1 mm");
    near(float("[0.3, 0.2, 0.0025, 0.0, 0.0, 0.0]")[0], 46.0367, 2e-3, "power at 2.5 mm");
    near(float("[0.3, 0.2, 0.0025, 0.0, 0.02, 0.0]")[1], 1.320079e-3, 2e-3, "gap tilted");
}

/// Speeding up at 10 m/s^2 with the payload, whose mass centre is 9.85 + 30 = 39.85 mm up, and the mover's body, 4.925 mm:
/// (0.6 * 0.03985 + 0.23 * 0.004925) * 10 = 0.2504275 N m about y hold it upright, against a tilt.
#[test]
fn speeding_up_asks_for_the_hand_calculated_torque() {
    let p = assemble(&PLANAR_MOTOR.config()).unwrap().0;
    let (mut mass, mut bias) = ([0.0; 36], [0.0; 6]);
    p.dynamics(&[0.0; 6], &[0.0; 6], &mut mass, &mut bias);
    near(mass[4 * 6] * 10.0, 0.2504275, 1e-9, "torque about y");
    near(mass[3 * 6 + 1] * 10.0, -0.2504275, 1e-9, "torque about x");
    near(bias[2], 11.08151, 1e-6, "weight");
    let (q, qd) = ([0.1, 0.2, 0.002, 0.03, -0.02, 0.1], [1.0, 0.5, 0.01, 0.3, 0.2, 1.0]);
    p.dynamics(&q, &qd, &mut mass, &mut bias);
    for (h, by_energy) in bias.iter().zip(lagrange_bias(&p, &q, &qd)) {
        assert!((h - by_energy).abs() < 1e-7, "{h}, from the energies {by_energy}");
    }
}

/// At 4 mm the mover may tilt by the maker's 3.3 degrees: 4 - 59 sin 0.0576 = 0.6035 mm stay under its corner, above
/// the 0.5 mm it needs. At 3.8 mm 0.4035 mm are left, and the pose is refused.
#[test]
fn a_tilt_that_leaves_no_gap_is_refused() {
    let p = assemble(&PLANAR_MOTOR.config()).unwrap().0;
    near(p.gap(&[0.3, 0.2, 0.004, 0.0, 0.0576, 0.0]), 0.6035e-3, 1e-3, "gap");
    assert_eq!(p.unreachable(&[0.3, 0.2, 0.004, 0.0, 0.0576, 0.0], 0.0), None);
    assert_eq!(p.unreachable(&[0.3, 0.2, 0.0038, 0.0, 0.0576, 0.0], 0.0), Some("error-mover-gap"));
}

/// A drive whose force constant is not the coils' is refused, with the constant it has to have.
#[test]
fn a_force_constant_that_is_not_the_coils_is_refused() {
    let mut cfg = PLANAR_MOTOR.config();
    cfg.set_text("coils.force_constant_n_a = 4.0").unwrap();
    assert!(format!("{:?}", assemble(&cfg).err().unwrap()).contains("motor.1.torque_constant_nm_a (2.828427"));
}
