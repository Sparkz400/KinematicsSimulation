//! Machine files with mechanisms other than belts (crates/sim-netlist, docs/machine-files.md): ball screws, racks,
//! linear motors and rotary tables beside belts. Each against a hand calculation, the joint kit's screw axis written as
//! a file against its crate, the two shipped files through the standard suite, and broken files refused by key and line.

use sim_components::drive::DriveParams;
use sim_core::{Config, ConfigError, Machine, MachineEntry};
use sim_machines::{MACHINES, find, load_file};
use std::f64::consts::PI;
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn file(name: &str) -> &'static MachineEntry {
    load_file(&root().join("machines").join(name)).unwrap_or_else(|e| panic!("{e}"))
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * (1.0 + a.abs().max(b.abs()))
}

/// A machine's signals by id.
fn signal(machine: &dyn Machine, state: &[f64], torque: &[f64], id: &str) -> f64 {
    let mut values = Vec::new();
    machine.signals(state, torque, &mut values);
    let at = machine.signal_infos().iter().position(|s| s.id == id).unwrap_or_else(|| panic!("no signal {id}"));
    values[at]
}

/// A shipped file, rigid and without the losses a hand calculation leaves out: guide, motor and nut friction, ripple,
/// the belt's teeth. The gearbox's (and screw's, rack's) efficiency stays.
fn rigid(name: &str) -> Box<dyn Machine> {
    let entry = file(name);
    let mut cfg = sim_core::testkit::by_hand(entry.config());
    for off in ["belt_stretch", "guide_friction", "motor_friction", "torque_ripple", "tooth_meshing"] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    (entry.build)(&cfg).unwrap()
}

/// The screw portal's Z by hand, rigid: the slide and payload, m = 2.5 + 1 = 3.5 kg, lifted at a = 2 m/s2 take
/// F = m (a + g) = 3.5 * 11.80665 = 41.3233 N from the nut. The screw 15 x 10 turns lever = lead / (2 pi) = 1.59155 mm
/// per radian, at 90 % efficiency; on the rotor side (coupling ratio 1) the rotor 1.1e-5, the coupling 6.1e-6 and the
/// shaft pi 7850 kg/m3 0.45 m 0.015^4 m^4 / 32 = 1.75569e-5 kg m2: J = 3.46569e-5 kg m2. Driving up,
/// T = J a / lever + F lever / eta = 0.0435511 + 0.0730756 = 0.1166267 N m gives exactly that acceleration; the
/// loss-free feedforward is 0.0435511 + 0.0657680 = 0.1093191 N m. The nut passes F to the slide, the coupling
/// F lever / eta; the screw turns at 0.3 m/s / 0.01 m = 30 r/s = 1800 r/min.
///
/// Its critical speed by hand (root diameter 12.869 mm, 0.45 m, fixed-supported, steel 206 GPa and 7850 kg/m3):
/// sqrt(E I / (rho A)) = d / 4 sqrt(E / rho) = 3.21725e-3 * 5122.70 = 16.4810 m2/s, (3.926602 / 0.45 m)^2 = 76.1393 1/m2,
/// omega = 1254.85 rad/s = 11982.9 r/min; the check allows 0.8 of it, 9586.4 r/min.
#[test]
fn a_screw_axis_takes_the_hand_calculated_torque_and_has_its_critical_speed() {
    let machine = rigid("screw-portal.toml");
    let (lever, eta, mass, acc) = (0.01 / (2.0 * PI), 0.9, 3.5, 2.0);
    let shaft = PI * 7850.0 * 0.45 * 0.015f64.powi(4) / 32.0;
    let inertia = 1.1e-5 + 6.1e-6 + shaft;
    let force = mass * (acc + 9.80665);
    let torque = inertia * acc / lever + force * lever / eta;
    assert!(close(shaft, 1.75569e-5, 1e-5) && close(torque, 0.1166267, 1e-6), "{shaft} {torque}");

    let pose = [0.5, 0.25, 0.15];
    let (mut state, mut held) = (Vec::new(), [0.0; 3]);
    machine.equilibrium(&pose, &mut state, &mut held);
    // Held at rest against the weight alone: m g lever = 0.0546265 N m (no efficiency on what stands still).
    assert!(close(held[2], mass * 9.80665 * lever, 1e-12), "{held:?}");
    machine.set_tool_velocity(&mut state, &[0.0, 0.0, 0.3]);
    let torques = [held[0], held[1], torque];
    let mut rates = vec![0.0; state.len()];
    machine.derivatives(&state, &torques, &mut rates);
    assert!(close(rates[3 + 2], acc, 1e-9), "Z acceleration {} against {acc} by hand", rates[5]);
    assert!(close(signal(machine.as_ref(), &state, &torques, "joint.mz.force"), force, 1e-9));
    assert!(close(signal(machine.as_ref(), &state, &torques, "gearbox.mz.output_torque"), force * lever / eta, 1e-9));
    assert!(close(signal(machine.as_ref(), &state, &torques, "screw.mz.speed"), 1800.0, 1e-12));
    let mut feedforward = [0.0; 3];
    machine.feedforward_torque(&pose, &[0.0, 0.0, acc], &mut feedforward);
    assert!(
        close(feedforward[2], inertia * acc / lever + force * lever, 1e-12) && close(feedforward[2], 0.1093191, 1e-6),
        "{feedforward:?}"
    );

    let critical = (3.926602f64 / 0.45).powi(2) * 0.012869 / 4.0 * (2.06e11f64 / 7850.0).sqrt() * 60.0 / (2.0 * PI);
    assert!(close(critical, 11982.95, 1e-6), "{critical}");
    let checks = machine.rating_checks();
    let speed = checks.iter().find(|c| c.check == "screw-speed").unwrap();
    assert!(
        speed.signal == "screw.mz.speed" && speed.motor == Some(2) && close(speed.limit, 0.8 * critical, 1e-6),
        "{speed:?}"
    );
    let names: Vec<&str> = checks.iter().map(|c| c.check).collect();
    assert_eq!(names, ["screw-speed", "screw-buckling", "screw-static", "screw-dn", "screw-life"]);
}

/// The same Z axis with effects.screw_lead_efficiency, which reads [screw_z].friction_coefficient: by hand (THK) with
/// tan beta = 0.01 / (pi 0.015) = 0.212207 and mu = 0.003, eta = (1 - mu tan beta) / (1 + mu / tan beta) =
/// 0.999363 / 1.014137 = 0.985432 in place of the table's 0.9; the motor's torque for 2 m/s2 up gives 2 m/s2.
#[test]
fn a_machine_file_s_screw_takes_its_efficiency_from_its_lead_and_friction() {
    let entry = file("screw-portal.toml");
    let mut cfg = entry.config();
    for off in ["belt_stretch", "guide_friction", "motor_friction", "torque_ripple", "tooth_meshing"] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    cfg.set_text("effects.screw_lead_efficiency = true").unwrap();
    let machine = (entry.build)(&cfg).unwrap();
    let tan_beta = 0.01 / (PI * 0.015);
    let eta = (1.0 - 0.003 * tan_beta) / (1.0 + 0.003 / tan_beta);
    assert!(close(tan_beta, 0.212207, 1e-6) && close(eta, 0.985432, 1e-6), "{tan_beta} {eta}");
    let (lever, mass, acc) = (0.01 / (2.0 * PI), 3.5, 2.0);
    let inertia = 1.1e-5 + 6.1e-6 + PI * 7850.0 * 0.45 * 0.015f64.powi(4) / 32.0;
    let torque = inertia * acc / lever + mass * (acc + 9.80665) * lever / eta;
    let (mut state, mut held) = (Vec::new(), [0.0; 3]);
    machine.equilibrium(&[0.5, 0.25, 0.15], &mut state, &mut held);
    machine.set_tool_velocity(&mut state, &[0.0, 0.0, 0.3]);
    let mut rates = vec![0.0; state.len()];
    machine.derivatives(&state, &[held[0], held[1], torque], &mut rates);
    assert!(close(rates[3 + 2], acc, 1e-9), "Z acceleration {} against {acc} by hand", rates[5]);
    // A coefficient of none is refused, naming the file's table.
    cfg.set_text("screw_z.friction_coefficient = 0.0").unwrap();
    let refused = (entry.build)(&cfg).err().map(|e| e.detail().to_string());
    assert!(refused.as_ref().is_some_and(|d| d.starts_with("screw_z.friction_coefficient")), "{refused:?}");
}

/// The rack gantry's X by hand, rigid: the pinion (module 2, 27 teeth, 19.5283 degrees helix) has the pitch radius
/// r = 0.002 * 27 / (2 cos 19.5283 deg) = 28.6479 mm, 180 mm per turn; behind ratio 10 the motor turns 10 x / r: at
/// x = 1 m, 349.065 rad (5.56 turns of the pinion, 55.6 of the motor). The bridge, Y carriage and payload and the Y
/// belt that rides on the bridge (its loop's 1.4 m at 0.08 kg/m, the file's spans), m = 12 + 4 + 1 + 0.112 = 17.112 kg, at
/// a = 2 m/s2 take F = 34.224 N from the rack; the pinion's teeth then carry F / 0.97 = 35.2825 N while driving. The
/// motor's torque for it, i / r = 349.065 rad/m, the gearbox 96 % and the rack 97 %, the rotor 4.3e-5, the gearbox 3.59e-5
/// and the pinion 1.89e-4 / 10^2 kg m2 on the rotor side: T = 8.079e-5 * 2 * 349.065 + 34.224 / (349.065 * 0.96 * 0.97)
/// = 0.0564020 + 0.1052885 = 0.1616905 N m.
///
/// The pinion loads the gearbox's output shaft sideways with the tooth force and the force that pushes pinion and
/// rack apart, F tan 20 deg / cos 19.5283 deg = 0.3861849 F at right angles to it: 35.2825 sqrt(1 + 0.3861849^2) =
/// 35.2825 * 1.0719789 = 37.82207 N, judged against the gearbox's shaft_max_radial_load_n, 1600 N (the NRB080's FR,max
/// in machines/single-axis.toml).
#[test]
fn a_rack_axis_turns_its_motor_by_x_over_r_and_feeds_its_force() {
    let machine = rigid("rack-gantry.toml");
    let r = 0.002 * 27.0 / (2.0 * 19.5283f64.to_radians().cos());
    assert!(close(r, 0.0286479, 1e-6));
    let mut motors = [0.0; 2];
    machine.inverse(&[1.0, 0.0], &mut motors);
    assert!(close(motors[0], 10.0 * 1.0 / r, 1e-12) && close(motors[0], 349.0654, 1e-6), "{motors:?}");

    let (ratio, mass, acc) = (10.0 / r, 17.112, 2.0);
    let torque = 8.079e-5 * acc * ratio + mass * acc / (ratio * 0.96 * 0.97);
    assert!(close(torque, 0.1616905, 1e-6), "{torque}");
    let (mut state, mut held) = (Vec::new(), [0.0; 2]);
    machine.equilibrium(&[1.0, 0.25], &mut state, &mut held);
    machine.set_tool_velocity(&mut state, &[0.3, 0.0]);
    let torques = [torque, held[1]];
    let mut rates = vec![0.0; state.len()];
    machine.derivatives(&state, &torques, &mut rates);
    assert!(close(rates[2], acc, 1e-9), "X acceleration {} against {acc} by hand", rates[2]);
    assert!(close(signal(machine.as_ref(), &state, &torques, "joint.mx.force"), 34.224, 1e-9));
    assert!(close(signal(machine.as_ref(), &state, &torques, "rack.mx.feed_force"), 34.224 / 0.97, 1e-9));
    let radial = signal(machine.as_ref(), &state, &torques, "rack.mx.radial_load");
    let apart = 20f64.to_radians().tan() / 19.5283f64.to_radians().cos();
    assert!(
        close(radial, 34.224 / 0.97 * (1.0 + apart * apart).sqrt(), 1e-9) && close(radial, 37.822069, 1e-6),
        "{radial}"
    );
    let check = machine.rating_checks();
    assert!(
        check.len() == 2
            && check[0].check == "rack-feed-force"
            && check[0].signal == "rack.mx.feed_force"
            && check[0].limit == 7672.0
            && check[1].check == "gearbox-radial-load"
            && check[1].signal == "rack.mx.radial_load"
            && check[1].limit == 1600.0,
        "{check:?}"
    );
}

/// A joint kit machine written as a machine file: its default config, the tables a machine file reads that the kit has
/// not taken from machines/single-axis.toml (the belt, hard stops, a guide's friction, the belt effects' switches), and
/// `netlist` as its [machine] table.
fn kit_as_file(id: &str, netlist: &str) -> Config {
    fn fill(into: &mut toml::Table, from: &toml::Table) {
        for (key, value) in from {
            match (into.get_mut(key), value) {
                (Some(toml::Value::Table(a)), toml::Value::Table(b)) => fill(a, b),
                (None, v) => {
                    into.insert(key.clone(), v.clone());
                }
                _ => {}
            }
        }
    }
    let mut kit: toml::Table = find(id).unwrap().default_config.parse().unwrap();
    let mut single: toml::Table =
        std::fs::read_to_string(root().join("machines/single-axis.toml")).unwrap().parse().unwrap();
    single.remove("machine");
    fill(&mut kit, &single);
    kit.insert("machine".into(), toml::Value::Table(netlist.parse().unwrap()));
    Config::parse(&toml::to_string(&kit).unwrap()).unwrap()
}

/// The joint kit's screw axis as a netlist: its motor "1" (so that its signals are named as the kit's joint 1), a
/// coupling, the screw of [screw], the carriage on the axis; stroke and incline are the kit's [slide] values.
const SCREW_NETLIST: &str = r#"
version = 1
id = "screw-axis-file"
axis = [{ id = "x", stroke_m = "slide.stroke_m", incline_deg = "slide.incline_deg" }]
motor = [{ id = "1" }]
gearbox = [{ id = "coupling", motor = "1" }]
screw = [{ id = "screw_x", gearbox = "coupling", axis = "x", values = "screw" }]
body = [{ id = "carriage", mass_kg = "mass.carriage_kg", payload_kg = "mass.payload_kg", axes = ["x"] }]
"#;

/// The kit's screw axis and its file, with the same changes. The kit's joint friction and the file's guide friction
/// (which would hold the nut's preload drag) are off: one is Coulomb at the joint, the other LuGre in a guide. The
/// file's hard stops are the kit's slide's. Vertical, so that gravity counts. `elastic` sets the kit's
/// joint_elasticity and the file's belt_stretch.
fn kit_screw(elastic: bool) -> [Box<dyn Machine>; 2] {
    let mut kit = find("screw-axis").unwrap().config();
    let mut from_file = kit_as_file("screw-axis", SCREW_NETLIST);
    for cfg in [&mut kit, &mut from_file] {
        for change in [
            "effects.joint_friction = false",
            "slide.incline_deg = 90.0",
            &format!("effects.joint_elasticity = {elastic}"),
        ] {
            cfg.set_text(change).unwrap();
        }
    }
    for change in [
        "effects.guide_friction = false",
        "hard_stop.stiffness_n_m = 2.0e6",
        "hard_stop.damping_n_s_m = 2000.0",
        &format!("effects.belt_stretch = {elastic}"),
    ] {
        from_file.set_text(change).unwrap();
    }
    [(find("screw-axis").unwrap().build)(&kit).unwrap(), sim_netlist::build(&from_file).unwrap()]
}

/// The joint kit's screw axis (crates/machine-joint-kit, its hand checks there and in transmission.rs) written as a
/// machine file is the same machine, elastic and rigid, with the payload on, set down and with the brake holding: axes,
/// kinematics, the rest state and holding torque, the derivatives of a moving state under torques, energy, feedforward,
/// the screw's signals and the torque breakdown, and the screw's checks, to 1e-9. The states are laid out apart: the
/// kit's elastic [q, q', rotor, rotor', brake, arm] are the file's [q, a, rotor, q', a', rotor', friction, slack, brake,
/// arm] with its pulley a = q (the arm the coupling's Maxwell arm behind the screw, `Gearbox::arm`); rigid [q, q', brake]
/// are [q, q', friction, brake]. Before writing this, `sim-cli verdicts` of the
/// kit and the file gave the same digits for the screw, rack, linear motor and rotary table axes (encoder counts off).
#[test]
fn the_joint_kits_screw_axis_as_a_machine_file_is_its_crate() {
    for elastic in [true, false] {
        let [mut kit, mut from_file] = kit_screw(elastic);
        let what = format!("elastic {elastic}");
        let axes =
            |m: &dyn Machine| m.axes().iter().map(|a| (a.id, a.unit, a.min, a.max, a.max_vel)).collect::<Vec<_>>();
        assert_eq!(axes(kit.as_ref()), axes(from_file.as_ref()), "{what}");
        let file_state = |s: &[f64]| {
            if elastic {
                vec![s[0], s[0], s[2], s[1], s[1], s[3], 0.0, 0.0, s[4], s[5]]
            } else {
                vec![s[0], s[1], 0.0, s[2]]
            }
        };
        // (kit, file) indices of the same rate: q', q'' (and rotor', rotor''), brake (and the arm's).
        let rates: &[(usize, usize)] =
            if elastic { &[(0, 0), (1, 3), (2, 2), (3, 5), (4, 8), (5, 9)] } else { &[(0, 0), (1, 1), (2, 3)] };
        assert_eq!(from_file.state_len(), file_state(&vec![0.0; kit.state_len()]).len(), "{what}");
        for (k, pose) in [0.1, 0.62, 0.4].into_iter().enumerate() {
            for m in [&mut kit, &mut from_file] {
                m.set_payload_attached(k != 1);
                m.set_brake_engaged(k == 2);
            }
            let what = format!("{what}, pose {pose}");
            let (mut a, mut b) = ([0.0], [0.0]);
            kit.inverse(&[pose], &mut a);
            from_file.inverse(&[pose], &mut b);
            assert!(close(a[0], b[0], 1e-12), "{what}: inverse {a:?} {b:?}");
            let (mut sa, mut sb, mut ta, mut tb) = (Vec::new(), Vec::new(), [0.0], [0.0]);
            kit.equilibrium(&[pose], &mut sa, &mut ta);
            from_file.equilibrium(&[pose], &mut sb, &mut tb);
            assert!(close(ta[0], tb[0], 1e-9), "{what}: holding torque {ta:?} {tb:?}");
            assert!(
                file_state(&sa).iter().zip(&sb).all(|(x, y)| close(*x, *y, 1e-9)),
                "{what}: rest state {sa:?} {sb:?}"
            );

            kit.set_tool_velocity(&mut sa, &[0.4]);
            // Off rest: every state moved a little (the coupling twisted, the brake slipped).
            for (i, x) in sa.iter_mut().enumerate() {
                *x += 1e-5 * (1.0 + i as f64);
            }
            let sb = file_state(&sa);
            let torque = [ta[0] + 0.7];
            let (mut da, mut db) = (vec![0.0; sa.len()], vec![0.0; sb.len()]);
            kit.derivatives(&sa, &torque, &mut da);
            from_file.derivatives(&sb, &torque, &mut db);
            for &(i, j) in rates {
                assert!(close(da[i], db[j], 1e-9), "{what}: rate {i}: crate {}, file {}", da[i], db[j]);
            }
            assert!(close(kit.energy(&sa), from_file.energy(&sb), 1e-9), "{what}: energy");
            let (mut fa, mut fb) = ([0.0], [0.0]);
            kit.feedforward_torque(&[pose], &[3.0], &mut fa);
            from_file.feedforward_torque(&[pose], &[3.0], &mut fb);
            assert!(close(fa[0], fb[0], 1e-9), "{what}: feedforward {fa:?} {fb:?}");
            for id in [
                "joint.1.force",
                "gearbox.1.output_torque",
                "screw.1.speed",
                "screw.1.dn",
                "screw.1.damage_rate_pos",
                "screw.1.damage_rate_neg",
                "motor.1.torque_inertia",
                "motor.1.torque_gravity",
                "motor.1.torque_friction",
                "motor.1.torque_rest",
                "power.shaft_1",
                "power.gearbox_1",
                "energy.kinetic",
                "energy.potential",
                "energy.elastic",
            ] {
                let (x, y) = (signal(kit.as_ref(), &sa, &torque, id), signal(from_file.as_ref(), &sb, &torque, id));
                assert!(close(x, y, 1e-9), "{what}: {id}: crate {x}, file {y}");
            }
        }
        // The file judges a rack pinion's radial load on the gearbox's shaft too, which the kit does not model.
        let checks = |m: &dyn Machine| {
            m.rating_checks()
                .into_iter()
                .filter(|c| c.check != "gearbox-radial-load")
                .map(|c| (c.check, c.signal, c.motor, c.limit, c.life, c.pair))
                .collect::<Vec<_>>()
        };
        assert_eq!(checks(kit.as_ref()), checks(from_file.as_ref()), "{what}");
    }
}

/// The joint kit's linear motor axis as a netlist: the motor "1" is the linear motor, with no gearbox node; a guide
/// carries the carriage, so that the attraction shows in its load.
const LINEAR_NETLIST: &str = r#"
version = 1
id = "linear-motor-axis-file"
axis = [{ id = "x", stroke_m = "slide.stroke_m" }]
motor = [{ id = "1" }]
linear_motor = [{ id = "forcer", motor = "1", axis = "x", values = "linear_motor" }]
body = [{ id = "carriage", mass_kg = "mass.carriage_kg", payload_kg = "mass.payload_kg", axes = ["x"] }]
guide = [{ id = "guide_x", axis = "x", friction = "friction_x", carries = ["carriage"] }]
"#;

/// The joint kit's linear motor axis as a file, by hand: carriage 5 kg, payload 5 kg and the forcer's 2 kg (its
/// motor.rotor_inertia_kgm2) at 10 m/s2 take F = 12 * 10 = 120 N, which at the force constant of 74 N/A (saturation
/// off) is 1.6216 A. The guide carries the carriage's and payload's weight, the forcer's and the attraction between forcer
/// and magnets: 1350 + 12 * 9.80665 = 1467.680 N (the kit's `axis.x.guide_load`). No transmission: the "motor angle" is
/// the travel.
#[test]
fn a_linear_motor_axis_draws_the_hand_calculated_current_for_its_force() {
    let mut cfg = kit_as_file("linear-motor-axis", LINEAR_NETLIST);
    cfg.set_text("effects.belt_stretch = false").unwrap();
    cfg.set_text("effects.torque_saturation = false").unwrap();
    let machine = sim_netlist::build(&cfg).unwrap();
    let mut angle = [0.0];
    machine.inverse(&[0.5], &mut angle);
    assert_eq!(angle, [0.5]);
    let mut force = [0.0];
    machine.feedforward_torque(&[0.5], &[10.0], &mut force);
    assert!(close(force[0], 120.0, 1e-12), "{force:?}");
    let drive =
        DriveParams::from_config(&cfg, cfg.f64("sim.dt_s").unwrap(), cfg.f64("drive.velocity_cycle_s").unwrap())
            .unwrap();
    assert!(close(drive.current_for(force[0]), 120.0 / 74.0, 1e-12), "{}", drive.current_for(force[0]));
    let (mut state, mut held) = (Vec::new(), [0.0]);
    machine.equilibrium(&[0.5], &mut state, &mut held);
    assert!(close(signal(machine.as_ref(), &state, &held, "axis.x.guide_load"), 1467.6798, 1e-9));
    assert!(machine.rating_checks().is_empty());
    // Its motor is a linear one (`Machine::motor_linear`), so the simulation's motor signals read m, m/s and N
    // (`Sim::signal_infos`, see `the_motor_signals_carry_the_motors_units`).
    assert!(machine.motor_linear(0));
}

/// What a base feels of a linear motor axis as a file, by hand at 0.2 m and 0.5 m/s: carriage, payload and forcer, 12 kg,
/// have 6 N s, 2.4 kg m and 0.48 kg m^2 about z, as the joint kit's axis has them; the forcer's mass was missing. And the
/// momentum it says per unit of its speeds is that momentum's.
#[test]
fn a_base_feels_the_forcer_of_a_linear_motor() {
    let kit = sim_machines::find("linear-motor-axis").unwrap();
    for elastic in ["effects.belt_stretch = false", "effects.belt_stretch = true"] {
        let mut cfg = kit_as_file("linear-motor-axis", LINEAR_NETLIST);
        cfg.set_text(elastic).unwrap();
        for m in [(kit.build)(&kit.config()).unwrap(), sim_netlist::build(&cfg).unwrap()] {
            let (mut state, mut torque) = (Vec::new(), [0.0]);
            m.equilibrium(&[0.2], &mut state, &mut torque);
            m.set_tool_velocity(&mut state, &[0.5]);
            let f = m.frame_momentum(&state).unwrap();
            let got = [f.linear[0], f.mass, f.first_moment[0], f.inertia[1][1], f.inertia[2][2]];
            let hand = [6.0, 12.0, 2.4, 0.48, 0.48];
            assert!(got.iter().zip(hand).all(|(g, h)| close(*g, h, 1e-9)), "{elastic}: {got:?}, by hand {hand:?}");
            let (speeds, _) = sim_components::base::speeds_of(m.as_ref(), &state, &torque);
            let mut momenta = vec![[0.0; 6]; speeds.len()];
            if m.speed_momenta(&state, &speeds, None, &mut momenta, &mut vec![0.0; speeds.len()]) {
                let whole: f64 = speeds.iter().zip(&momenta).map(|(&i, a)| state[i] * a[0]).sum();
                assert!(close(whole, 6.0, 1e-9), "{elastic}: {whole} N s of its speeds");
            }
        }
    }
}

/// Every registered machine's motor signals are in its motors' units: m, m/s and N for the linear motors (the joint kit's
/// linear motor axis, the mover track, the planar motor's x, y and z), rad, rad/s and N m for every other.
#[test]
fn the_motor_signals_carry_the_motors_units() {
    for entry in MACHINES {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let infos = sim.signal_infos();
        for (k, motor) in sim.machine.motors().iter().enumerate() {
            let linear =
                ["linear-motor-axis", "mover-track"].contains(&entry.id) || entry.id == "planar-motor" && k < 3;
            assert_eq!(sim.machine.motor_linear(k), linear, "{} motor {}", entry.id, motor.id);
            let unit = |name: &str| {
                let id = format!("motor.{}.{name}", motor.id);
                infos.iter().find(|s| s.id == id).unwrap_or_else(|| panic!("{}: {id}", entry.id)).unit.clone()
            };
            let expected = if linear { ["m", "m/s", "N"] } else { ["rad", "rad/s", "N m"] };
            assert_eq!([unit("angle"), unit("speed"), unit("torque")], expected, "{} motor {}", entry.id, motor.id);
        }
    }
}

/// A rotary table as a netlist: the joint kit's table and strain wave gear, its axis in rad.
const TABLE_NETLIST: &str = r#"
version = 1
id = "rotary-table-file"
axis = [{ id = "c", stroke_rad = 4.0 }]
motor = [{ id = "1" }]
gearbox = [{ id = "gear", motor = "1" }]
rotary = [{ id = "table", gearbox = "gear", axis = "c", inertia_kgm2 = "table.inertia_kgm2", payload_inertia_kgm2 = "table.payload_inertia_kgm2", strain_wave = "strain_wave" }]
"#;

/// The joint kit's rotary table as a file, by hand: its axis is in rad (limits axis.c.max_velocity_rad_s), the table
/// 3 kg m2 and its payload 1.5 kg m2 behind the strain wave gear of ratio 100 with the rotor 1.7e-4 + 1.4e-4 kg m2: at
/// 10 rad/s2 the loss-free motor torque is (4.5 * 10) / 100 + 3.1e-4 * 100 * 10 = 0.45 + 0.31 = 0.76 N m, the motor
/// 100 rad per rad. Its strain wave gear is judged for its life against ratings.required_life_h.
#[test]
fn a_rotary_axis_turns_in_rad_with_its_strain_wave_gear() {
    let mut cfg = kit_as_file("rotary-table", TABLE_NETLIST);
    cfg.set_text("effects.belt_stretch = false").unwrap();
    cfg.set_text("gearbox.inertia_at_input_kgm2 = 1.4e-4").unwrap();
    cfg.set_text("motor.rotor_inertia_kgm2 = 1.7e-4").unwrap();
    let machine = sim_netlist::build(&cfg).unwrap();
    assert_eq!((machine.axes()[0].unit, machine.axes()[0].max, machine.axes()[0].max_vel), ("rad", 4.0, 3.0));
    let mut angle = [0.0];
    machine.inverse(&[1.0], &mut angle);
    assert!(close(angle[0], 100.0, 1e-12));
    let mut torque = [0.0];
    machine.feedforward_torque(&[1.0], &[10.0], &mut torque);
    assert!(close(torque[0], 0.76, 1e-12), "{torque:?}");
    assert!(!machine.motor_linear(0));
    let checks = machine.rating_checks();
    assert!(
        checks.len() == 1
            && checks[0].check == "strain-wave-life"
            && checks[0].signal == "strain_wave.1.damage_rate"
            && checks[0].limit == 20000.0,
        "{checks:?}"
    );
}

/// The rotary table's bearing friction by hand: 2 N m Coulomb and 0.5 N m s/rad viscous at the axis, turning at
/// 1 rad/s, take 2 + 0.5 * 1 = 2.5 N m; through the gear of ratio 100 that is 2.5 / 100 = 0.025 N m at the motor (the
/// rotor at 100 rad/s, far above the motor's smoothing of 0.5 rad/s: tanh(200) = 1). The motor's own friction, the
/// gear's efficiency and the ripple are off, so the torque breakdown's friction part is the bearing's alone; with
/// effects.guide_friction off it is nothing.
#[test]
fn a_rotary_axis_has_the_hand_calculated_bearing_friction() {
    let netlist = TABLE_NETLIST.replace(
        "strain_wave = \"strain_wave\"",
        "strain_wave = \"strain_wave\", friction_coulomb_nm = 2.0, friction_viscous_nm_s_rad = 0.5",
    );
    let friction = |on: bool| {
        let mut cfg = sim_core::testkit::by_hand(kit_as_file("rotary-table", &netlist));
        for off in ["belt_stretch", "motor_friction", "gearbox_efficiency", "torque_ripple"] {
            cfg.set_text(&format!("effects.{off} = false")).unwrap();
        }
        cfg.set_text(&format!("effects.guide_friction = {on}")).unwrap();
        let machine = sim_netlist::build(&cfg).unwrap();
        let (mut state, mut torque) = (Vec::new(), [0.0]);
        machine.equilibrium(&[1.0], &mut state, &mut torque);
        machine.set_tool_velocity(&mut state, &[1.0]);
        signal(machine.as_ref(), &state, &torque, "motor.1.torque_friction")
    };
    let (on, off) = (friction(true), friction(false));
    assert!(close(on, 0.025, 1e-12), "{on} N m");
    assert!(off.abs() < 1e-15, "{off} N m");
}

/// Both shipped files pass the standard suite of every machine (round trip, static hold, determinism, energy
/// conservation without losses, the loss budget with them), without losses, elastic and rigid. Their X and Y lie flat:
/// backlash off, as for the portal they come from (machine_files.rs says why).
#[test]
fn the_mechanism_files_pass_the_standard_suite() {
    use std::sync::Mutex;
    static LOSSLESS: Mutex<Vec<Config>> = Mutex::new(Vec::new());
    fn lossless() -> Vec<Config> {
        LOSSLESS.lock().unwrap().clone()
    }
    for name in ["screw-portal.toml", "rack-gantry.toml"] {
        let shipped = file(name);
        let mut configs = Vec::new();
        for elastic in [true, false] {
            // The gearboxes' drag and lost motion and the shafts' stiction lose energy as well.
            let mut cfg = sim_core::testkit::by_hand(shipped.config());
            for effect in [
                "belt_damping",
                "guide_friction",
                "load_dependent_friction",
                "motor_friction",
                "gearbox_efficiency",
                "torque_ripple",
                "tooth_meshing",
                "temperature",
                "holding_brake",
                "gearbox_backlash",
            ] {
                cfg.set_text(&format!("effects.{effect} = false")).unwrap();
            }
            for damping in ["gearbox.damping_nm_s_rad = 0.0", "hard_stop.damping_n_s_m = 0.0"] {
                cfg.set_text(damping).unwrap();
            }
            if name == "screw-portal.toml" {
                cfg.set_text("gearbox.mz.damping_nm_s_rad = 0.0").unwrap();
            }
            cfg.set_text(&format!("effects.belt_stretch = {elastic}")).unwrap();
            configs.push(cfg);
        }
        *LOSSLESS.lock().unwrap() = configs;
        let entry = MachineEntry { suite_configs: lossless, ..*shipped };
        sim_core::testkit::run_standard_suite(&entry);
    }
}

fn line_with(text: &str, needle: &str) -> usize {
    text.lines().position(|l| l.contains(needle)).unwrap() + 1
}

/// A broken screw portal, refused by key and line: a field the screw node does not have, a misspelt key in its value
/// table, a screw shorter than its axis's stroke, and a gearbox that turns both a pulley and a screw.
#[test]
fn a_broken_mechanism_is_refused_with_its_key_and_line() {
    let text = std::fs::read_to_string(root().join("machines/screw-portal.toml")).unwrap().replace("\r\n", "\n");
    let known: Vec<Config> = MACHINES.iter().map(|m| m.config()).collect();
    let refused = |from: &str, to: &str| {
        let broken = text.replacen(from, to, 1);
        assert_ne!(broken, text, "the change applies");
        sim_netlist::from_text(&broken, true, "broken", &known, sim_machines::build_arm)
            .expect_err("a broken file loaded")
    };
    let (e, line) = refused("values = \"screw_z\"", "valeus = \"screw_z\"");
    assert_eq!(
        (e, line),
        (ConfigError::Unknown("machine.screw[screw_z].valeus".into()), Some(line_with(&text, "values = \"screw_z\"")))
    );
    let (e, line) = refused("lead_m = 0.01", "lead_mm = 10.0");
    assert_eq!((e, line), (ConfigError::Unknown("screw_z.lead_mm".into()), Some(line_with(&text, "lead_m = 0.01"))));
    let (e, line) = refused("length_m = 0.45", "length_m = 0.25");
    assert_eq!(
        (e, line),
        (
            ConfigError::Invalid("screw_z.length_m (shorter than the stroke of axis z)".into()),
            Some(line_with(&text, "length_m = 0.45"))
        )
    );
    // The screw on the Y gearbox, which turns Y's pulley: the motors are read in order, so Y's gearbox is named first.
    let (e, line) = refused("gearbox = \"gearbox_z\"\naxis = \"z\"", "gearbox = \"gearbox_y\"\naxis = \"z\"");
    assert_eq!(
        (e, line),
        (
            ConfigError::Invalid("machine.gearbox[gearbox_y] (one pulley, screw, rack or rotary per gearbox)".into()),
            Some(line_with(&text, "id = \"gearbox_y\""))
        )
    );
}
