//! The hexapod, the tripod, the parallel SCARA and both cable robots against an independent library: MuJoCo models of
//! the shipped configs' geometry and masses whose loops MuJoCo closes by its own equality constraints and whose cables
//! are its tendons (`reference/mujoco_reference.py`; the packages pinned in
//! `crates/machine-joint-kit/reference/requirements.txt`). Compared, in `reference/<machine>.csv`:
//!
//! - along the shipped cycle (40 states a leg) the motors' angles and the torques of inverse dynamics, rotors included
//!   (the cable robots, whose tensions are not unique: the force the torques give the platform, G^T tau);
//! - in `reference/<machine>-free.csv` the free response under constant motor torques, the simulator's rigid loss-free
//!   equations integrated here by RK4 beside MuJoCo's own time integration.

use sim_core::{Config, Machine, Rk4};
use sim_machines::find;

/// The largest difference over the largest value of the quantity in the file. The reference is good to 6e-10 N m (its own
/// steps halved and doubled). The simulator takes q'' along q' from a second difference of the forward kinematics over
/// h = 1e-4 (`JointMachine::joint_motion`), of rounding 4e-16 m / h^2 = 4e-8 at speed 1, so 4e-7 m/s^2 at the legs'
/// sum of squares of some 10; a rotor of 2.5e-4 kg m^2 at 628 rad/m makes 6e-8 N m of it, 5e-8 of the hexapod's largest 1.2.
const CYCLE: f64 = 1e-6;
/// MuJoCo's constraints are springs of a time constant of four steps: halving the step from 0.1 to 0.025 ms moved the
/// spatial cable robot's response by 9.5e-7 and 2.4e-7 of its largest move, towards the simulator's; at the file's 0.05 ms
/// a third of the first is left.
const FREE: f64 = 1e-6;

struct Case {
    machine: &'static str,
    settings: &'static [&'static str],
    cycle: &'static str,
    free: &'static str,
}

/// The references were computed on the configs of before 26 December 2026: this gearbox's inertia on the cable robots, and
/// the spatial one's platform inertia in its case.
const GEARBOX_INERTIA: &str = "gearbox.inertia_at_input_kgm2 = 3.0e-5";

const CASES: [Case; 5] = [
    Case {
        machine: "hexapod",
        settings: &["effects.joint_elasticity = false"],
        cycle: include_str!("../reference/hexapod.csv"),
        free: include_str!("../reference/hexapod-free.csv"),
    },
    Case {
        machine: "tripod",
        settings: &["effects.joint_elasticity = false"],
        cycle: include_str!("../reference/tripod.csv"),
        free: include_str!("../reference/tripod-free.csv"),
    },
    Case {
        machine: "parallel-scara",
        settings: &["effects.joint_elasticity = false"],
        cycle: include_str!("../reference/parallel-scara.csv"),
        free: include_str!("../reference/parallel-scara-free.csv"),
    },
    Case {
        machine: "cable-planar",
        settings: &["effects.cable_stretch = false", "cable.mass_per_m_kg = 0.0", GEARBOX_INERTIA],
        cycle: include_str!("../reference/cable-planar.csv"),
        free: include_str!("../reference/cable-planar-free.csv"),
    },
    Case {
        machine: "cable-spatial",
        settings: &[
            "effects.cable_stretch = false",
            "cable.mass_per_m_kg = 0.0",
            GEARBOX_INERTIA,
            "platform.inertia_kgm2 = [0.03, 0.03, 0.05]",
        ],
        cycle: include_str!("../reference/cable-spatial.csv"),
        free: include_str!("../reference/cable-spatial-free.csv"),
    },
];

fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines().skip(2).map(|l| l.split(',').map(|v| v.parse().unwrap()).collect()).collect()
}

/// The machine without a loss, rigid, with the case's settings and `changes`.
fn build(case: &Case, changes: &[&str]) -> Box<dyn Machine> {
    const LOSSES: [&str; 9] = [
        "joint_friction",
        "winch_friction",
        "motor_friction",
        "gearbox_drag",
        "gearbox_lost_motion",
        "gearbox_efficiency",
        "torque_ripple",
        "holding_brake",
        "cable_damping",
    ];
    let entry = find(case.machine).unwrap();
    let mut cfg: Config = entry.config();
    // The reference was made with the rotors without their holding brakes.
    let small = ["motor.3.rotor_inertia_kgm2 = 9.3e-6", "motor.4.rotor_inertia_kgm2 = 9.3e-6"];
    let (rotor, small) = match case.machine {
        "tripod" => ("motor.rotor_inertia_kgm2 = 3.5e-5", &small[..0]),
        "parallel-scara" => ("motor.rotor_inertia_kgm2 = 1.7e-4", &small[..]),
        _ => ("motor.rotor_inertia_kgm2 = 1.7e-4", &small[..0]),
    };
    std::iter::once(&rotor).chain(small).for_each(|line| cfg.set_text(line).unwrap());
    for effect in LOSSES.iter().filter(|e| cfg.get(&format!("effects.{e}")).is_ok()).collect::<Vec<_>>() {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    for line in case.settings.iter().chain(changes) {
        cfg.set_text(line).unwrap_or_else(|e| panic!("{line}: {e:?}"));
    }
    (entry.build)(&cfg).unwrap()
}

/// The worst difference over the largest reference value, of the numbers a row's `pick` gives.
#[derive(Default)]
struct Worst {
    off: f64,
    most: f64,
}

impl Worst {
    fn take(&mut self, ours: &[f64], reference: &[f64]) {
        assert_eq!(ours.len(), reference.len());
        for (a, b) in ours.iter().zip(reference) {
            self.off = if a.is_finite() { self.off.max((a - b).abs()) } else { f64::INFINITY };
            self.most = self.most.max(b.abs());
        }
    }
    fn share(&self) -> f64 {
        self.off / self.most
    }
}

/// The cycle's worst relative differences of the motors' angles and of their torques.
fn cycle(case: &Case, m: &dyn Machine) -> [f64; 2] {
    let (n, motors) = (m.axes().len(), m.motors().len());
    let rows = rows(case.cycle);
    assert!(rows.len() >= 120, "{}: {} states", case.machine, rows.len());
    let (mut angles, mut torques) = (Worst::default(), Worst::default());
    for row in &rows {
        let (pos, rest) = row.split_at(n);
        let (vel, rest) = rest.split_at(n);
        let (acc, rest) = rest.split_at(n);
        let (angle, force) = rest.split_at(motors);
        let (mut ours, mut torque) = (vec![0.0; motors], vec![0.0; motors]);
        m.inverse(pos, &mut ours);
        angles.take(&ours, angle);
        m.feedforward_torque_moving(pos, vel, acc, &mut torque);
        if force.len() == motors {
            torques.take(&torque, force);
        } else {
            let (g, w) = force.split_at(motors * n);
            let on: Vec<f64> = (0..n).map(|j| (0..motors).map(|k| g[k * n + j] * torque[k]).sum()).collect();
            torques.take(&on, w);
        }
    }
    [angles.share(), torques.share()]
}

/// The free response's worst difference of the tool's coordinates over their largest move, and of their speeds.
fn free(case: &Case, m: &dyn Machine) -> [f64; 2] {
    let n = m.axes().len();
    let torque: Vec<f64> = {
        let head = case.free.lines().next().unwrap();
        let text = head.split("constant motor torques ").nth(1).unwrap().split(" N m").next().unwrap();
        text.split(' ').map(|v| v.parse().unwrap()).collect()
    };
    let rows = rows(case.free);
    let start = &rows[0];
    let mut state = Vec::new();
    m.equilibrium(&start[1..=n], &mut state, &mut vec![0.0; torque.len()]);
    m.set_tool_velocity(&mut state, &start[n + 1..]);
    let (mut rk, h) = (Rk4::new(state.len()), 1e-4);
    let (mut places, mut speeds, mut done) = (Worst::default(), Worst::default(), 0);
    for row in &rows[1..] {
        while (done as f64) < row[0] / h - 0.5 {
            rk.step(|y, dy| m.derivatives(y, &torque, dy), &mut state, h);
            done += 1;
        }
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        m.tool_state(&state, &mut pos, &mut vel);
        let moved = |p: &[f64]| -> Vec<f64> { p.iter().zip(&start[1..]).map(|(a, b)| a - b).collect() };
        places.take(&moved(&pos), &moved(&row[1..=n]));
        speeds.take(&vel, &row[n + 1..]);
    }
    [places.share(), speeds.share()]
}

const WHAT: [(&str, f64); 4] = [
    ("motor angles along the cycle", CYCLE),
    ("motor torques along the cycle", CYCLE),
    ("free response, places", FREE),
    ("free response, speeds", FREE),
];

fn compare(case: &Case, changes: &[&str]) -> [f64; 4] {
    let m = build(case, changes);
    let ([a, b], [c, d]) = (cycle(case, m.as_ref()), free(case, m.as_ref()));
    [a, b, c, d]
}

#[test]
fn the_parallel_machines_and_cable_robots_match_mujoco() {
    let mut wrong = Vec::new();
    for case in &CASES {
        let off = compare(case, &[]);
        println!("{}: {off:?}", case.machine);
        for ((what, allowed), off) in WHAT.iter().zip(off) {
            sim_core::testkit::record_check(&format!("{}: {what}, relative", case.machine), 0.0, off, *allowed);
            if !(off < *allowed) {
                wrong.push(format!("{}: {what}: {off:e} over {allowed:e}", case.machine));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The comparison sees an error: with a part of the machine a percent heavier or a length a tenth of a millimetre off, each
/// machine is off MuJoCo's by ten times the tolerance and more, in the figures the error reaches.
#[test]
fn a_wrong_mass_or_length_is_caught() {
    let wrong: [(&str, &str, &[usize]); 12] = [
        ("hexapod", "leg.mass_kg = 4.04", &[1, 2, 3]),
        ("hexapod", "leg.base_part_inertia_kgm2 = 0.0", &[1, 2, 3]),
        ("hexapod", "hexapod.platform_radius_m = 0.2001", &[0, 1, 2, 3]),
        ("tripod", "mass.payload_offset_m = [0.0505, 0.0, 0.1]", &[1, 2, 3]),
        ("tripod", "tripod.base_radius_m = 0.3001", &[0, 1, 2, 3]),
        ("parallel-scara", "mass.elbow_kg = 0.404", &[1, 2, 3]),
        ("parallel-scara", "geometry.forearm_m = 0.7001", &[0, 1, 2, 3]),
        ("cable-planar", "platform.mass_kg = 3.03", &[1, 2, 3]),
        ("cable-planar", "pulley.radius_m = 0.0251", &[0, 1, 2, 3]),
        ("cable-spatial", "platform.mass_kg = 4.04", &[1, 2, 3]),
        // (The cycle hardly turns the platform: the free response alone feels its inertia.)
        ("cable-spatial", "platform.inertia_kgm2 = [0.0303, 0.03, 0.05]", &[2, 3]),
        ("cable-spatial", "pulley.radius_m = 0.0301", &[0, 1, 2, 3]),
    ];
    for (machine, change, reached) in wrong {
        let case = CASES.iter().find(|c| c.machine == machine).unwrap();
        let off = compare(case, &[change]);
        println!("{machine}, {change}: {off:?}");
        for &k in reached {
            assert!(off[k] > 10.0 * WHAT[k].1, "{machine}, {change}: {} only {:e}", WHAT[k].0, off[k]);
        }
    }
}
