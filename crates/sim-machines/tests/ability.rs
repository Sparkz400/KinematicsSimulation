//! What the motors can do at the tool (`sim_components::ability`), by hand and against `worst_acceleration`.

mod hand;

use sim_components::Sim;
use sim_components::ability::{Body, Limit, Quantity, body, compared, limits};
use sim_components::shapes::worst_acceleration;
use sim_core::{AxisDrive, AxisInfo, Machine, MotorInfo, Scene, SignalInfo};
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
    // x and y are as fast as each other; z on twice the ratio, its motor 837.758 rad/s against their 542.768: 2 x 542.768 /
    // 837.758 = 1.295763 times slower.
    assert_eq!(compared(fast.along).map(|(_, worst, times)| (worst, (times * 1e6).round() / 1e6)), Some((2, 1.295763)));
    // x and y, which carry no weight, push with 3.75 N m x 5 / 19.8944 mm times what the teeth pass on: the NRB080's 0.98 at
    // 110 N m has the running torque of 0.275 N m in it, so 1 / (1 / 0.98 - 5 x 0.275 / 110) = 0.992154. On z's 0.96 at 38 N m
    // the running torque is more than all of the loss, so the teeth lose nothing: up it is 1.95 N m x 10 / 19.8944 mm less
    // the weight of 3.5 kg.
    let push = at(&sim, &pose, Quantity::Force);
    close(push.along[0], 3.75 * 5.0 / 0.0198944 * 0.992154, 1e-5);
    close(push.along[2], 1.95 * 10.0 / 0.0198944 - 3.5 * 9.80665, 1e-5);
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
    // The strain wave gears pass on 0.767 at 67 N m (ratio 100) and 63 N m (80); what their running torque takes of that loss
    // is friction, the rest the teeth's: with 0.2 N m of it 1 / (1 / 0.767 - 0.2 i / T).
    let teeth = |i: f64, at: f64| 1.0 / (1.0 / 0.767 - i * 0.2 / at);
    let (t1, t2) = (teeth(i1, 67.0) * limit[0].torque * i1, teeth(i2, 63.0) * limit[1].torque * i2);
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
        let Some(quick) = body(&*sim.machine, &pose, &limit, Quantity::Acceleration) else { continue };
        close(quick.least, worst_acceleration(&*sim.machine, &pose, &limit), 1e-4);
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
    // As stiff to one side as to the other: the line's ends lie across from each other.
    let [one, other] = stiff.line.unwrap();
    assert!(
        (one[0] + other[0]).abs() < 1e-6 && (one[0].abs() / stiff.along[0] - 1.0).abs() < 1e-9,
        "{one:?} {other:?}"
    );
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
    assert_eq!(seen, [28, 26, 26, 23]);
}

/// A table that two motors move along x and y, a metre a radian: they carry `hold` N m, and the trains give way by
/// `compliance` m/N.
struct Table {
    axes: Vec<AxisInfo>,
    motors: Vec<MotorInfo>,
    hold: [f64; 2],
    compliance: Option<[f64; 2]>,
}

impl Machine for Table {
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        motors.copy_from_slice(tool);
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        tool.copy_from_slice(motors);
    }
    fn state_len(&self) -> usize {
        0
    }
    fn equilibrium(&self, _: &[f64], _: &mut Vec<f64>, _: &mut [f64]) {}
    fn derivatives(&self, _: &[f64], _: &[f64], _: &mut [f64]) {}
    fn tool_state(&self, _: &[f64], _: &mut [f64], _: &mut [f64]) {}
    fn set_tool_velocity(&self, _: &mut [f64], _: &[f64]) {}
    fn motor_state(&self, _: &[f64], _: &mut [f64], _: &mut [f64]) {}
    fn feedforward_torque(&self, _: &[f64], _: &[f64], out: &mut [f64]) {
        out.copy_from_slice(&self.hold);
    }
    fn energy(&self, _: &[f64]) -> f64 {
        0.0
    }
    fn set_payload_attached(&mut self, _: bool) {}
    fn signal_infos(&self) -> Vec<SignalInfo> {
        Vec::new()
    }
    fn base_signals(&self, _: &[f64], _: &[f64], _: &mut Vec<f64>) {}
    fn scene(&self, _: &[f64], _: &mut Scene) {}
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some([tool[0], tool[1], 0.0])
    }
    fn axis_drive(&self, _: &[f64]) -> Option<AxisDrive> {
        let [x, y] = self.compliance?;
        Some(AxisDrive { moves: vec![vec![1.0, 0.0], vec![0.0, 1.0]], compliance: vec![vec![x, 0.0], vec![0.0, y]] })
    }
}

fn table(hold: [f64; 2], compliance: Option<[f64; 2]>) -> Body {
    let axis = |id| AxisInfo { id, key: id, unit: "m", min: -1.0, max: 1.0, max_vel: 1.0, max_acc: 1.0, max_jerk: 1.0 };
    let motor = |id| MotorInfo { id, key: id };
    let table = Table { axes: vec![axis("x"), axis("y")], motors: vec![motor("x"), motor("y")], hold, compliance };
    let quantity = if compliance.is_some() { Quantity::Stiffness } else { Quantity::Force };
    body(
        &table,
        &[0.0; 2],
        &[Limit { speed: 1.0, torque: 10.0, efficiency: 1.0, rotor: 0.0, attached: 0.0 }; 2],
        quantity,
    )
    .unwrap()
}

/// Motors of 10 N m, a metre a radian. The one along y carries 2 N m: it can push on with 8 N and back with 12 N; the
/// one along x 10 N both ways. The body is that rectangle, and what it can do along y either way is 8 N.
#[test]
fn a_motor_that_carries_a_load_pushes_harder_with_it_than_against_it() {
    let push = table([0.0, 2.0], None);
    let ends = |k: usize| {
        let of = push.faces[0].iter().map(|c| c[k]);
        of.fold((0.0f64, 0.0f64), |(low, high), v| (low.min(v), high.max(v)))
    };
    let ((left, right), (down, up)) = (ends(0), ends(1));
    for (value, hand) in [(left, -10.0), (right, 10.0), (down, -12.0), (up, 8.0), (push.along[1], 8.0)] {
        assert!((value - hand).abs() < 1e-6, "{value}, by hand {hand}: {:?}", push.faces);
    }
}

/// Trains that give 1 um/N along x and 4 um/N along y: 1e6 and 2.5e5 N/m; between the two, along (1, 1) / sqrt(2), they give
/// (1 + 4) / 2 = 2.5 um/N, 4e5 N/m, so the outline goes through (+-2.8284e5, +-2.8284e5) in all four quarters.
#[test]
fn between_two_axes_the_stiffness_is_that_of_both_trains() {
    let stiff = table([0.0; 2], Some([1e-6, 4e-6]));
    close(stiff.along[0], 1e6, 1e-9);
    close(stiff.along[1], 2.5e5, 1e-9);
    for (x, y) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        let hand = 4e5 / 2f64.sqrt();
        let near = |c: &[f64; 3]| (c[0] - x * hand).hypot(c[1] - y * hand) < 1.0;
        assert!(stiff.faces[0].iter().any(near), "({x}, {y}): {:?}", stiff.faces[0]);
    }
}

/// A drive told to stop short of what the motor could do turns no faster: 300 rad/s of its 420.
#[test]
fn a_drives_own_speed_limit_counts() {
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set("drive.max_speed_rad_s", 300.0.into()).unwrap();
    assert_eq!(cfg.f64("drive.no_load_speed_rad_s").unwrap(), 420.0);
    assert_eq!(limits(&Sim::new(entry, &cfg).unwrap())[0].speed, 300.0);
}

/// The single axis behind a drive of 5 A at most: 0.45 N m/A less what saturation takes there, (1 - 0.40 / 0.45) (5 / 9.5)^2
/// = 3.08 %, are 2.1807 N m of the motor's 3.8, as the check motor-peak has it. The teeth of the 5:1 pass on 1 / (1 / 0.95 -
/// 5 * 0.125 / 195) = 0.9529 (its running torque of 0.125 N m is the rest of the 0.95 at 195 N m), and on the pulley's 19.8944 mm
/// that pushes with 2.1807 * 5 * 0.9529 / 0.0198944 = 522.3 N; with the config's 10.9 A the motor's peak is the limit, 910.1 N.
/// The rotor takes its torque before the teeth: a = T / (J k + (M / k) / 0.9529), k = 5 / 0.0198944 1/m, J = 0.3e-4 kg m^2 and
/// M the rest of the model's own moved mass.
#[test]
fn a_drives_current_and_the_gearbox_limit_what_the_axis_pushes_with() {
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    let along = |cfg: &sim_core::Config, quantity| {
        let sim = Sim::new(entry, cfg).unwrap();
        at(&sim, &[0.5], quantity).along[0]
    };
    close(along(&cfg, Quantity::Force), 910.06, 1e-4);
    cfg.set("ratings.drive_max_current_a", 5.0.into()).unwrap();
    close(along(&cfg, Quantity::Force), 522.27, 1e-4);
    let machine = (entry.build)(&cfg).unwrap();
    let (mut still, mut moving, k) = ([0.0], [0.0], 5.0 / 0.0198944);
    machine.feedforward_torque(&[0.5], &[0.0], &mut still);
    machine.feedforward_torque(&[0.5], &[1.0], &mut moving);
    let (rigid, rotor) = (moving[0] - still[0], 0.3e-4 * k);
    assert!(rigid * k > 7.875 && rigid * k < 8.5, "{}", rigid * k);
    close(along(&cfg, Quantity::Acceleration), 2.18075 / (rotor + (rigid - rotor) / 0.9529), 1e-4);
}

/// The carriage on a screw of 20 mm lead: 15 N m * 2 pi / 0.02 m = 4712.4 N of a screw without loss, 0.9 of it on this one, whose
/// coupling loses nothing.
#[test]
fn a_screws_loss_is_not_pushed_with() {
    let entry = find("screw-axis").unwrap();
    let sim = Sim::new(entry, &entry.config()).unwrap();
    close(at(&sim, &start(&sim), Quantity::Force).along[0], 4241.2, 1e-4);
}
