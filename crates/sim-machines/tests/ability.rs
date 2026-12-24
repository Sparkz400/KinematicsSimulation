//! What the motors can do at the tool (`sim_components::ability`), by hand and against `worst_acceleration`.

use sim_components::Sim;
use sim_components::ability::{Body, Quantity, body, compared, limits};
use sim_components::shapes::worst_acceleration;
use sim_machines::{MACHINES, find, load_file};
use std::path::Path;

fn at(sim: &Sim, pose: &[f64], quantity: Quantity) -> Body {
    body(&*sim.machine, pose, &limits(sim), quantity).unwrap_or_else(|| panic!("no body of {quantity:?}"))
}

/// The tool's pose it starts in.
fn start(sim: &Sim) -> Vec<f64> {
    let mut pose = vec![0.0; sim.machine.axes().len()];
    let mut speed = pose.clone();
    sim.machine.tool_state(&sim.state, &mut pose, &mut speed);
    pose
}

fn close(a: f64, b: f64, within: f64) {
    assert!((a - b).abs() <= within * b.abs(), "{a} is not {b}");
}

/// A cartesian portal: a box, each edge its own motor's: the pulley's radius times the motor's speed over the ratio.
#[test]
fn a_portals_speeds_are_a_box() {
    let entry = load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/xyz-portal.toml")).unwrap();
    let cfg = entry.config();
    let sim = Sim::new(entry, &cfg).unwrap();
    let pose = start(&sim);
    let fast = at(&sim, &pose, Quantity::Velocity);
    let motors = limits(&sim);
    let by_hand: [f64; 3] = std::array::from_fn(|i| {
        let ratio = cfg.f64(["gearbox.ratio", "gearbox.ratio", "gearbox.mz.ratio"][i]).unwrap();
        cfg.f64("geometry.pulley_radius_m").unwrap() * motors[i].speed / ratio
    });
    for i in 0..3 {
        close(fast.along[i], by_hand[i], 1e-6);
    }
    assert_eq!(fast.faces.len(), 6);
    assert!(fast.faces.iter().all(|f| f.len() == 4));
    let long = |v: &[f64; 3]| v.iter().map(|v| v * v).sum::<f64>().sqrt();
    close(fast.most, long(&by_hand), 1e-6);
    close(fast.least, by_hand[2], 1e-6);
    // The ellipsoid touches it on the axes.
    assert_eq!(fast.ellipse.len(), 3);
    close(fast.ellipse.iter().map(long).fold(0.0, f64::max), by_hand[0], 1e-6);
    // x and y are as fast as each other, z half as fast on twice the ratio.
    assert_eq!(compared(fast.along).map(|(_, worst, times)| (worst, (times * 1e6).round() / 1e6)), Some((2, 2.0)));
    // Down the weight helps: x and y, which carry none, are equal both ways; z pushes up with less.
    let push = at(&sim, &pose, Quantity::Force);
    assert!(push.along[2] < push.along[0], "{:?}", push.along);
}

/// The SCARA with its elbow at a right angle: l1 along x, l2 along y, so the tool moves by (-l2, l1) per radian of the
/// shoulder and by (-l2, 0) per radian of the elbow. Along x the elbow alone moves it, l2 w2; along y the shoulder l1
/// w1 with the elbow turning back as fast. A force along x loads both joints on the lever l2; one along y the
/// shoulder alone on l1.
#[test]
fn a_two_link_arm_at_a_right_angle_by_hand() {
    let entry = find("scara").unwrap();
    let sim = Sim::new(entry, &entry.config()).unwrap();
    let (l1, l2, i1, i2) = (0.325, 0.275, 100.0, 80.0);
    let limit = limits(&sim);
    let (w1, w2) = (limit[0].speed / i1, limit[1].speed / i2);
    let pose = [0.0, std::f64::consts::FRAC_PI_2, 0.1, 0.0];
    let fast = at(&sim, &pose, Quantity::Velocity);
    close(fast.along[0], l2 * w2, 1e-5);
    close(fast.along[1], l1 * w1.min(w2), 1e-5);
    let push = at(&sim, &pose, Quantity::Force);
    let (t1, t2) = (limit[0].torque * i1, limit[1].torque * i2);
    close(push.along[0], (t1 / l2).min(t2 / l2), 1e-5);
    close(push.along[1], t1 / l1, 1e-5);
    // Stretched out it cannot go along the arm: the body is flat, and the text can say so.
    let flat = at(&sim, &[0.0, 0.0, 0.1, 0.0], Quantity::Velocity);
    assert_eq!((flat.along[0], flat.faces.len()), (0.0, 1));
    assert!(flat.along[1] > 0.0 && flat.along[2] > 0.0);
}

/// The way each machine is slowest off the mark is `worst_acceleration`'s, found from its rows alone.
#[test]
fn the_least_acceleration_is_the_worst_directions() {
    let mut seen = 0;
    for entry in MACHINES {
        let sim = Sim::new(entry, &entry.config()).unwrap();
        let axes = sim.machine.axes();
        let pose = start(&sim);
        // Where the tool's point moves with the axes in metres one to one.
        let told = |i: usize| {
            let mut moved = pose.clone();
            moved[i] += 1e-3;
            let (a, b) = (sim.machine.scene_point(&pose)?, sim.machine.scene_point(&moved)?);
            Some((0..3).map(|k| (b[k] - a[k]).powi(2)).sum::<f64>().sqrt() * 1e3)
        };
        let plain = |i: usize| told(i).is_some_and(|d| (d - f64::from(u8::from(axes[i].unit == "m"))).abs() < 1e-6);
        if axes.len() > 6 || !(0..axes.len()).all(plain) {
            continue;
        }
        let limit = limits(&sim);
        let peak: Vec<f64> = limit.iter().map(|l| l.torque).collect();
        let Some(quick) = body(&*sim.machine, &pose, &limit, Quantity::Acceleration) else { continue };
        close(quick.least, worst_acceleration(&*sim.machine, &pose, &peak), 1e-4);
        seen += 1;
    }
    assert!(seen >= 10, "{seen} machines");
}

/// A carriage on a rack: the gearbox's stiffness on the pinion's radius (27 teeth, 0.18 m a turn) in series with the teeth's.
#[test]
fn a_racks_stiffness_by_hand() {
    let entry = find("rack-axis").unwrap();
    let cfg = entry.config();
    let sim = Sim::new(entry, &cfg).unwrap();
    let stiff = at(&sim, &start(&sim), Quantity::Stiffness);
    let of = |key: &str| cfg.f64(key).unwrap();
    let gear = of("gearbox.stiffness_nm_rad") / (0.18 / std::f64::consts::TAU).powi(2);
    close(stiff.along[0], 1.0 / (1.0 / gear + 1.0 / of("rack.stiffness_n_m")), 1e-3);
    assert!(stiff.line.is_some());
}

/// Every machine whose tool has a place answers, with bodies that hold together.
#[test]
fn every_machine_answers() {
    let mut seen = [0; 4];
    for entry in MACHINES {
        let sim = Sim::new(entry, &entry.config()).unwrap();
        for (n, quantity) in Quantity::ALL.into_iter().enumerate() {
            let Some(b) = body(&*sim.machine, &start(&sim), &limits(&sim), quantity) else { continue };
            seen[n] += 1;
            assert!(b.least >= 0.0 && b.least <= b.most && b.most.is_finite(), "{} {quantity:?}", entry.id);
            let most = b.along.iter().copied().fold(0.0, f64::max);
            assert!(most <= b.most * (1.0 + 1e-6), "{} {quantity:?} {:?}", entry.id, b.along);
        }
    }
    // Not those that only turn or stand at a dead centre; no force of the cables, no stiffness without a train told.
    assert_eq!(seen, [25, 23, 23, 20]);
}
