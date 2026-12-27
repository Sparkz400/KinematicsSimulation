//! The machine's own parts against each other along a path (`PlanCheck::own`): a SCARA's forearm folded over its column,
//! two movers of the track brought to one place, and the shipped cycles of every machine.

use sim_components::collision::{Body, PlanCheck, check_cycle, check_path};
use sim_components::{Sim, analysis};
use sim_machines::{MACHINES, find, load_file};

/// The least clearance between the parts of `id` at rest at `pose`, m, and what the two parts are: a box by its own size, a
/// capsule by its width alone.
fn at_pose(id: &str, pose: &[f64]) -> (f64, [Vec<f64>; 2]) {
    let entry = find(id).unwrap();
    let machine = (entry.build)(&entry.config()).unwrap();
    let mut check = PlanCheck::keeping(0.0);
    check_path(machine.as_ref(), &[], &[pose.to_vec()], &mut check);
    let own = check.own.unwrap_or_else(|| panic!("{id} has parts to check"));
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(pose, &mut state, &mut torque);
    let parts = machine.own_parts(&state);
    let what = |body: Body| match body {
        // To the micrometre: a length of 0.45 m may come from a sum.
        Body::Box(k) => parts.turns[k].0.iter().map(|x| (x * 1e6).round() / 1e6).collect(),
        Body::Capsule(k) => vec![2.0 * parts.capsules[k].radius],
    };
    (own.clearance, own.bodies.map(what))
}

/// The hexapod (config/default.toml): each corner of the platform holds two rods' ends on a circle of 0.2 m, 20 degrees
/// apart, so 2 x 0.2 sin 10 deg = 0.069459 m, and from there the rods part downwards. The rods are 0.025 m thick: 0.069459
/// - 0.025 = 0.044459 m between their sides, the least the machine has at its start pose (z = 0.48).
///
/// Lowered to z = 0.3 (below the axis's 0.44, so no pose of a cycle) the legs are too long: a base joint at (0.3864,
/// -0.1035) and its platform joint at (0.1286, -0.1532) are 0.2625 m apart across, the leg sqrt(0.2625^2 + 0.3^2) =
/// 0.3986 m. The cylinder is drawn from 0.045 m to 0.405 m along it, 6 mm beyond the platform's joint: its middle line
/// meets that of the platform's edge there, 0.05 / 2 + 0.03 / 2 = 0.04 m deep.
#[test]
fn the_hexapods_rods_clear_each_other_by_hand_and_lowered_its_cylinders_run_into_the_platform() {
    let (clear, parts) = at_pose("hexapod", &[0.0, 0.0, 0.48, 0.0, 0.0, 0.0]);
    let by_hand = 0.4 * 10f64.to_radians().sin() - 0.025;
    assert!((clear - by_hand).abs() < 1e-6 && parts == [[0.025], [0.025]], "{clear} against {by_hand}, {parts:?}");

    let (clear, parts) = at_pose("hexapod", &[0.0, 0.0, 0.3, 0.0, 0.0, 0.0]);
    assert!((clear + 0.04).abs() < 1e-6 && parts == [[0.03], [0.05]], "{clear}, {parts:?}");
}

/// The tripod (config/default.toml) at its start pose, z = 0.54: the rod's end stands at the platform's joint (0.2, 0,
/// 0.54), 0.015 m its radius; the payload, 0.2 x 0.2 x 0.12 m, is gripped 0.05 m off the middle, its nearest edge at x =
/// 0.05 + 0.1 = 0.15 and z = 0.64 - 0.06 = 0.58. Clearance sqrt(0.05^2 + 0.04^2) - 0.015 = 0.049031 m.
///
/// Lowered to z = 0.35 (below the axis's 0.5) the leg from (0.3, 0, 0) is sqrt(0.1^2 + 0.35^2) = 0.3640 m long, and the
/// cylinder on it ends 0.405 m from the base joint, beyond the platform's joint: the two middle lines meet, 0.06 / 2 +
/// 0.04 / 2 = 0.05 m deep.
#[test]
fn the_tripods_payload_clears_its_rod_by_hand_and_lowered_its_cylinders_run_into_the_platform() {
    let (clear, parts) = at_pose("tripod", &[0.54, 0.0, 0.0]);
    let by_hand = 0.05f64.hypot(0.04) - 0.015;
    assert!((clear - by_hand).abs() < 1e-6 && parts == [vec![0.2, 0.2, 0.12], vec![0.03]], "{clear}, {parts:?}");

    let (clear, parts) = at_pose("tripod", &[0.35, 0.0, 0.0]);
    assert!((clear + 0.05).abs() < 1e-6 && parts == [[0.04], [0.06]], "{clear}, {parts:?}");
}

/// The overhead crane (config/default.toml) at y = 1 m: the trolley's plate, 0.4 x 0.5 x 0.03 m, begins at y = 1 - 0.25 =
/// 0.75, the runway's beam at y = -0.3, 0.15 m wide, ends at -0.225: 0.975 m between them (they overlap in height).
///
/// Driven past the end of the bridge to y = -0.1 (the axis begins at 0.5) the plate stands over the runway from y =
/// -0.35 on; its underside is at 5.27 m and the runway's top at 5.325 m: 0.055 m deep, the least way out.
#[test]
fn the_overhead_cranes_trolley_clears_the_runway_by_hand_and_runs_into_it_past_the_bridges_end() {
    let (clear, parts) = at_pose("overhead-crane", &[1.0, 1.0, 3.0]);
    let [runway, plate] = [vec![12.7, 0.15, 0.15], vec![0.4, 0.5, 0.03]];
    assert!((clear - 0.975).abs() < 1e-6 && parts == [runway.clone(), plate.clone()], "{clear}, {parts:?}");

    let (clear, parts) = at_pose("overhead-crane", &[1.0, -0.1, 3.0]);
    assert!((clear + 0.055).abs() < 1e-6 && parts == [runway, plate], "{clear}, {parts:?}");
}

/// The belt conveyor (config/conveyor.toml): three goods 0.45 m long stand 0.6 m apart on the belt, 0.15 m between
/// them. At q = 0 the first one's front is at 0.6 + 0.225 = 0.825 m; the goods held at the belt's end begin at 6.14 -
/// 0.2 = 5.94 m. At q = 5 there are 5.94 - 5.825 = 0.115 m left, at q = 5.2 the front stands 6.025 - 5.94 = 0.085 m
/// inside them.
#[test]
fn the_conveyors_goods_clear_the_held_ones_by_hand_and_run_into_them_further_on() {
    let [goods, held] = [vec![0.45, 0.35, 0.28], vec![0.4, 0.3, 0.2]];
    for (q, by_hand, other) in [(0.0, 0.15, &goods), (5.0, 0.115, &held), (5.2, -0.085, &held)] {
        let (clear, parts) = at_pose("belt-conveyor", &[q]);
        assert!((clear - by_hand).abs() < 1e-6, "{q}: {clear}, {parts:?}");
        assert!(parts.contains(&goods) && parts.contains(other), "{q}: {parts:?}");
    }
}

/// The SCARA (config/scara.toml, urdf/scara.urdf, payload off) draws its links as tubes as thick as
/// `link_bending.outer_diameter_m` says: capsule 0 the column from the floor to joint 1 at (0, 0, 0.4) and capsule 1 the
/// first arm to joint 2 at (0.325 cos q1, 0.325 sin q1, 0.4), both 0.12 m thick (radius 0.06); capsule 2 the second arm,
/// 0.1 m (0.05), to the quill's axis 0.275 further along the angle q1 + q2; capsule 3 the quill, down from the arm's
/// height by q3 + 0.2 to the flange, 0.8 of the thinnest tube (0.04); capsule 4 a point at the flange. Its flange is
/// box 0, 0.06 m on a side, at the end of the quill.
///
/// Folded back with q = (0, pi, 0.1, 0): the quill stands at (0.325 - 0.275, 0) = (0.05, 0), its top in the first arm's
/// axis: 0 - 0.06 - 0.04 = -0.1 m, at the last pose. It is deeper there than anywhere else: the quill and the column 0.05 -
/// 0.1 = -0.05 m, the flange box, 0.02 from the column's axis, 0.02 - 0.06 = -0.04 m. The two are not joined (the first
/// arm to the column and the second arm only). Opened by 0.5 rad (q2 = pi - 0.5): the quill at (0.325 - 0.275 cos 0.5,
/// 0.275 sin 0.5) = (0.08367, 0.13184), 0.13184 - 0.1 = 0.03184 m clear of the first arm; the second arm's end and the
/// column 0.15615 - 0.11 = 0.04615 m, the quill and the column 0.05615 m, the flange box and the column 0.11512 - 0.06 =
/// 0.05512 m: the least 0.03184 m, which passes a clearance of 10 mm. Both poses lie beyond joint 2's range in the URDF
/// (-2.5 to 2.5 rad), which the check does not judge: they show the check, not a collision the SCARA can reach.
#[test]
fn a_scara_folded_over_its_column_is_reported_with_the_two_parts_and_opened_it_passes() {
    let entry = find("scara").unwrap();
    let mut machine = (entry.build)(&entry.config()).unwrap();
    machine.set_payload_attached(false);
    let path = |q2: f64| vec![vec![0.0, 0.5, 0.1, 0.0], vec![0.0, q2, 0.1, 0.0]];

    let mut folded = PlanCheck::keeping(0.01);
    check_path(machine.as_ref(), &[], &path(std::f64::consts::PI), &mut folded);
    let own = folded.own.clone().expect("the SCARA has parts to check");
    assert_eq!(own.bodies, [Body::Capsule(1), Body::Capsule(3)], "{own:?}");
    assert!((own.clearance + 0.1).abs() < 1e-9, "{own:?}");
    assert!((own.pose[1] - std::f64::consts::PI).abs() < 1e-9, "{own:?}");
    assert!(folded.own_fails(0.01) && folded.own_fails(0.0));

    let mut opened = PlanCheck::keeping(0.01);
    check_path(machine.as_ref(), &[], &path(std::f64::consts::PI - 0.5), &mut opened);
    let own = opened.own.clone().unwrap();
    assert!((own.clearance - 0.03184).abs() < 1e-4, "{own:?}");
    assert!(!opened.own_fails(0.01), "{own:?}");
}

/// The same SCARA on a compliant base (effects.base_compliance: the arm wrapped in the base's model, `base::Based`)
/// keeps its links and their joints: folded back it names the first arm and the quill at -0.1 m, as the bare arm does
/// (the base tilts both together, within 10 um). Fails if the wrapper does not forward `self_collision_capsules` and
/// `connected_bodies`.
#[test]
fn a_scara_on_a_compliant_base_keeps_its_links() {
    let entry = find("scara").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("effects.base_compliance = true").unwrap();
    let mut machine = (entry.build)(&cfg).unwrap();
    machine.set_payload_attached(false);
    let path = [vec![0.0, 0.5, 0.1, 0.0], vec![0.0, std::f64::consts::PI, 0.1, 0.0]];
    let mut folded = PlanCheck::keeping(0.01);
    check_path(machine.as_ref(), &[], &path, &mut folded);
    let own = folded.own.expect("the SCARA on its base has parts to check");
    assert_eq!(own.bodies, [Body::Capsule(1), Body::Capsule(3)], "{own:?}");
    assert!((own.clearance + 0.1).abs() < 1e-5, "{own:?}");
}

/// The mover track's six movers (default.toml, six boxes of 0.07 x 0.06 x 0.05 m, payload off) stand 0.5 m apart along
/// the loop; none of the boxes touches another at the start, so none is joined. Mover 2 driven from s = 0.628 to 0.125,
/// where mover 1 stands, runs into its box: the overlap is the least of the two boxes' overlaps along each axis
/// (`Aabb::gap`), 0.05 m in z once the 0.07 m along the track overlap by 0.05 or more, from 0.02 m short of mover 1,
/// s = 0.145: -0.05 m between boxes 0 and 1, first at the last sample (1 mm apart) up to s = 0.145.
#[test]
fn two_movers_brought_to_the_same_place_are_reported() {
    let entry = find("mover-track").unwrap();
    let mut machine = (entry.build)(&entry.config()).unwrap();
    machine.set_payload_attached(false);
    let start = vec![0.125, 0.628116, 1.131233, 1.634349, 2.137465, 2.640582];
    let mut together = start.clone();
    together[1] = start[0];
    let mut check = PlanCheck::keeping(0.0);
    check_path(machine.as_ref(), &[], &[start.clone(), together.clone()], &mut check);
    let own = check.own.clone().expect("six boxes to check");
    assert_eq!(own.bodies, [Body::Box(0), Body::Box(1)], "{own:?}");
    assert!((own.clearance + 0.05).abs() < 1e-9 && (0.144..=0.145 + 1e-9).contains(&own.pose[1]), "{own:?}");
    assert!(check.own_fails(0.0));

    // The start pose alone keeps them apart.
    let mut apart = PlanCheck::keeping(0.0);
    check_path(machine.as_ref(), &[], std::slice::from_ref(&start), &mut apart);
    let own = apart.own.clone().unwrap();
    assert!(own.clearance > 0.0 && !apart.own_fails(0.0), "{own:?}");
}

/// The shipped cycle of every machine, built in and from machines/, keeps its parts clear of each other by
/// `collision::own_limit`, or the machine says why its parts can never meet; none is silent (39 of the 59 were "not
/// judged" before 26 December 2026). A failure here is a finding or a body drawn too coarse; the
/// check is not to be loosened for it.
#[test]
fn the_shipped_cycle_of_every_machine_keeps_its_parts_apart_or_says_why_they_cannot_meet() {
    let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let files = std::fs::read_dir(folder).unwrap().map(|f| f.unwrap().path());
    let files = files.filter(|f| f.extension().is_some_and(|e| e == "toml")).map(|f| load_file(&f).unwrap());
    let all: Vec<_> = MACHINES.iter().copied().chain(files).collect();
    assert!(all.len() >= 59, "{}", all.len());
    let texts = ["en", "de"].map(|language| {
        let mut all = sim_core::Translations::default();
        sim_components::I18N.iter().filter(|(l, _)| *l == language).for_each(|(_, text)| all.add(text));
        all
    });
    let mut failed = Vec::new();
    for entry in all {
        let cfg = entry.config();
        let limit = sim_components::collision::own_limit(&cfg).unwrap();
        // Without obstacles `None` is "not checked"; with obstacles `own` None is.
        let own = check_cycle(entry, &cfg).unwrap().and_then(|check| check.own.clone().map(|own| (check, own)));
        match (own, (entry.build)(&cfg).unwrap().own_parts_apart()) {
            (Some((check, own)), None) if check.own_fails(limit) => {
                failed.push(format!("{} (limit {limit}): {own:?}", entry.id));
            }
            (Some(_), None) => {}
            (None, Some(why)) if texts.iter().all(|tr| tr.has(why)) => {}
            (own, why) => failed.push(format!("{}: {own:?}, {why:?}", entry.id)),
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}

/// Parts are joined as they are at the machine's start pose, not at the first pose of a path. The mover track's movers
/// stand 0.5 m apart at the start, so nothing is joined there; a path that begins with mover 2 on mover 1 (s = 0.125
/// both) is reported at that first pose, -0.05 m between boxes 0 and 1. Taken at the first pose, the two would be
/// joined and nothing said.
#[test]
fn parts_are_joined_at_the_start_pose_not_at_a_paths_first() {
    let entry = find("mover-track").unwrap();
    let cfg = entry.config();
    let mut machine = (entry.build)(&cfg).unwrap();
    let start = cfg.f64s("start.pose").unwrap();
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(&start, &mut state, &mut torque);
    let mut check = PlanCheck::at_start(0.0, machine.as_ref(), &state, &start, || (entry.build)(&cfg)).unwrap();
    machine.set_payload_attached(false);
    let mut together = start.clone();
    together[1] = start[0];
    check_path(machine.as_ref(), &[], &[together.clone(), start], &mut check);
    let own = check.own.expect("the movers are not joined at the start");
    assert_eq!(own.bodies, [Body::Box(0), Body::Box(1)], "{own:?}");
    assert!((own.clearance + 0.05).abs() < 1e-9 && own.pose == together, "{own:?}");
}

/// A slide's payload sits on its carriage (carriage 0.06 m high from z = 0, payload 0.08 m from z = 0.06): the two
/// faces meet, 7e-18 m apart by rounding, and are joined. One carriage on one guide cannot run into the machine: that is
/// the answer (`Machine::own_parts_apart`), and the run has no verdict "self-collision".
#[test]
fn a_payload_on_its_carriage_is_joined_and_the_slide_cannot_collide() {
    for id in ["screw-axis", "rack-axis", "linear-motor-axis"] {
        let entry = find(id).unwrap();
        let cfg = entry.config();
        assert_eq!(check_cycle(entry, &cfg).unwrap(), None, "{id}");
        assert_eq!((entry.build)(&cfg).unwrap().own_parts_apart(), Some("own-parts-one-guide"), "{id}");
        let load = analysis::analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        assert_eq!(load.own_clearance, None, "{id}");
    }
}

/// Two parts brought nearer than `profile.min_clearance_m` are judged and refused as an obstacle hit is. The six-axis
/// arm's shipped cycle (config/arm.toml) brings box 2 within 13.4 mm of the link of capsule 5 at its first target, the
/// joint angles (0.8, 0.45, -0.55, 0.3, 0.5, 1.0) (`sim-cli verdicts urdf-arm` tells that planned figure); the two are
/// more than 50 mm apart at the start, or they would be joined. With 50 mm asked for, the cycle's verdict "self-collision" fails, its
/// value the run's least own clearance (below 50 mm); and the move from the start to that target, planned
/// time-optimal, is refused with `error-path-self-collision`. At the shipped 0 it passes.
#[test]
fn parts_nearer_than_the_clearance_fail_the_verdict_and_a_time_optimal_plan_is_refused() {
    let entry = find("urdf-arm").unwrap();
    let mut cfg = entry.config();
    let load = analysis::analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    let verdicts = analysis::verdicts(&cfg, &load).unwrap();
    assert!(verdicts.iter().any(|v| v.check == "self-collision" && v.ok), "{verdicts:?}");

    cfg.set_text("profile.min_clearance_m = 0.05").unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let line = [sim_components::path::Piece::Line(vec![0.8, 0.45, -0.55, 0.3, 0.5, 1.0])];
    assert_eq!(sim.plan_path(&line, true).unwrap_err().key, "error-path-self-collision");
    let load = analysis::analyse_cycle(&mut sim).unwrap();
    let own = load.own_clearance.unwrap();
    let verdicts = analysis::verdicts(&cfg, &load).unwrap();
    let verdict = verdicts.iter().find(|v| v.check == "self-collision").unwrap();
    assert!(own < 0.05 && !verdict.ok && verdict.value == own && verdict.limit == 0.05, "{verdict:?}");

    // With a limit of their own (0: only a contact fails) the obstacles' 50 mm does not hold for the own parts.
    // The arm's own config has no such key: one that a file may add.
    sim_components::set_config_text(entry, &mut cfg, "profile.min_own_clearance_m = 0.0").unwrap();
    let sim = Sim::new(entry, &cfg).unwrap();
    assert!(sim.plan_path(&line, true).is_ok());
    let verdicts = analysis::verdicts(&cfg, &load).unwrap();
    let verdict = verdicts.iter().find(|v| v.check == "self-collision").unwrap();
    assert!(verdict.ok && verdict.limit == 0.0, "{verdict:?}");
}

/// The point the SCARA draws at its flange (capsule 4, of no length) sits at the quill's end, the quill's 0.2 m from the
/// second arm's end (capsule 2) whatever the pose: 0.2 - 0.025 - 0.015 = 0.16 m between the two always, which a clearance
/// above it would fail on every cycle. The two are joined, as the quill (capsule 3) is to both. Fails if a link of no
/// length is joined only to the link it ends.
#[test]
fn the_scaras_flange_point_is_joined_to_the_arm_before_its_quill() {
    let entry = find("scara").unwrap();
    let mut machine = (entry.build)(&entry.config()).unwrap();
    machine.set_payload_attached(false);
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(&[0.3, 1.0, 0.1, 0.0], &mut state, &mut torque);
    let (boxes, capsules) = (machine.collision_bodies(&state).len(), machine.self_collision_capsules(&state).len());
    assert_eq!((boxes, capsules), (1, 5));
    let joined = machine.connected_bodies(&state, boxes, capsules).unwrap();
    for pair in [(1 + 2, 1 + 3), (1 + 3, 1 + 4), (1 + 2, 1 + 4)] {
        assert!(joined.contains(&pair), "{pair:?} not in {joined:?}");
    }
    assert!(!joined.contains(&(1 + 1, 1 + 3)), "{joined:?}");
}

/// The run's least own clearance goes with a snapshot and stays over a reconfiguration, as the obstacles' does: the
/// six-axis arm looks at its parts after its first step (the start pose), a simulation restored from that snapshot has
/// the same figure, and one reconfigured with the same config keeps it.
#[test]
fn the_own_clearance_goes_with_a_snapshot_and_stays_over_a_reconfiguration() {
    let entry = find("urdf-arm").unwrap();
    let cfg = entry.config();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.step();
    let seen = sim.own_parts.own.clone().expect("the arm has links to look at");
    let mut other = Sim::new(entry, &cfg).unwrap();
    assert_eq!(other.own_parts.own, None);
    other.restore(&sim.snapshot()).unwrap();
    assert_eq!(other.own_parts.own.as_ref(), Some(&seen));
    sim.reconfigure(entry, &cfg).unwrap();
    assert_eq!(sim.own_parts.own, Some(seen));
}
