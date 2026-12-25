//! Regression tests for the defects of the third review, each with the scenario the review found it in.
//! They run on every registered machine.

use sim_components::path::Piece;
use sim_components::{Command, Sim};
use sim_machines::MACHINES;

// ---------------------------------------------------------------------------------------------
// A path from an end of a stroke

/// A machine that stands on the end of a stroke has its setpoint up to 44 um beyond it (the setpoint is where
/// the motors stand, and belt stretch and gear twist put them there). A path planned from there starts that
/// far outside the travel range, and the controller refused it with `error-trajectory`, from every corner of
/// the gantry's workspace. A point-to-point move from the same pose always ran. Now the path runs too; a
/// path that leaves the range by a millimetre is refused as before.
#[test]
fn a_path_from_an_end_of_a_stroke_is_run() {
    let mut starts_beyond = 0;
    for entry in MACHINES.iter().copied() {
        let axes = Sim::new(entry, &entry.config()).unwrap().machine.axes().to_vec();
        let middle: Vec<f64> = axes.iter().map(|a| 0.5 * (a.min + a.max)).collect();
        let mut beyond_range = 0;
        // The corners of the strokes; a machine whose working range is not the box of its strokes (the delta's
        // cylinder) stands on the middles of the box's faces instead, which are on the edge of its range.
        let machine = (entry.build)(&entry.config()).unwrap();
        let corners: Vec<Vec<f64>> = (0..1 << axes.len())
            .map(|corner| {
                axes.iter().enumerate().map(|(i, a)| if corner >> i & 1 == 1 { a.max } else { a.min }).collect()
            })
            .collect();
        let faces: Vec<Vec<f64>> = (0..2 * axes.len())
            .map(|f| {
                axes.iter()
                    .enumerate()
                    .map(
                        |(i, a)| {
                            if i == f / 2 { if f % 2 == 1 { a.max } else { a.min } } else { 0.5 * (a.min + a.max) }
                        },
                    )
                    .collect()
            })
            .collect();
        // A mover at the end of its tilt has its corners in the floor at the middle height: such a face has one other axis at
        // an end of its own instead, the first with which it is within reach.
        let faces: Vec<Vec<f64>> = faces
            .into_iter()
            .enumerate()
            .map(|(f, face)| {
                let moved =
                    (0..axes.len()).filter(|k| *k != f / 2).flat_map(|k| [axes[k].min, axes[k].max].map(|v| (k, v)));
                let others =
                    moved.map(|(k, v)| face.iter().enumerate().map(|(i, p)| if i == k { v } else { *p }).collect());
                std::iter::once(face.clone())
                    .chain(others)
                    .find(|p: &Vec<f64>| machine.unreachable(p, 0.0).is_none())
                    .unwrap_or(face)
            })
            .collect();
        // Seven axes and more (the arm on a track) have 128 corners and more, each a run of seconds: there too the faces'
        // middles, 2 n poses, each at the end of one stroke, which is what the scenario needs.
        let few = axes.len() <= 6;
        let poses = if few && corners.iter().all(|p| machine.unreachable(p, 0.0).is_none()) { corners } else { faces };
        for pose in poses {
            let mut cfg = entry.config();
            cfg.set_text(&format!("start.pose = {pose:?}")).unwrap();
            let mut sim = Sim::new(entry, &cfg).unwrap();
            beyond_range += sim.control.set_pos.iter().zip(&axes).filter(|(p, a)| **p < a.min || **p > a.max).count();
            let path = sim
                .plan_path(&[Piece::Line(middle.clone())], false)
                .unwrap_or_else(|e| panic!("{}: from {pose:?}: {e:?}", entry.id));
            let duration = path[path.len() - 1].0;
            assert_eq!(
                sim.command(Command::Trajectory(path)).err().map(|e| e.key),
                None,
                "{}: path from {pose:?}",
                entry.id
            );
            sim.run(duration + 0.3, |_| {});
            let (mut tool, mut speed) = (middle.clone(), middle.clone());
            sim.machine.tool_state(&sim.state, &mut tool, &mut speed);
            // To 1 mm, or the machine's own settling tolerance where that is wider (an arm's gears twist under its weight,
            // which its motors' encoders do not see: 3 mrad).
            // The angle's tolerance too, where the config has one: the arm on a track judges its track in m (0.5 mm)
            // and its joints in rad (3 mrad; its shoulder's gear twists 2.3 mrad under the arm).
            let settling = |key: &str| cfg.f64(&format!("ratings.settling_tolerance_{key}")).unwrap_or(0.0);
            let tolerance = 1e-3_f64.max(settling("m")).max(settling("rad"));
            assert!(
                tool.iter().zip(&middle).all(|(t, m)| (t - m).abs() < tolerance),
                "{}: from {pose:?} the tool arrives at {tool:?}",
                entry.id
            );

            let mut sim = Sim::new(entry, &cfg).unwrap();
            // A millimetre beyond what the controller takes as the setpoint's give (`Machine::setpoint_slack`).
            let by = 1e-3 + sim.machine.setpoint_slack();
            let outside: Vec<f64> = pose
                .iter()
                .zip(&axes)
                .map(|(p, a)| {
                    if *p == a.max {
                        p + by
                    } else if *p == a.min {
                        p - by
                    } else {
                        *p
                    }
                })
                .collect();
            let leaves = vec![(0.0, sim.control.set_pos.clone()), (0.5, outside), (1.0, pose.clone())];
            assert_eq!(
                sim.command(Command::Trajectory(leaves)).err().map(|e| e.key),
                Some("error-trajectory"),
                "{}",
                entry.id
            );
        }
        starts_beyond += beyond_range;
    }
    // The scenario is there: some setpoint did start beyond its range (a belt that sags at rest; a screw on a coupling
    // or a linear motor stands where it is told).
    assert!(starts_beyond > 0, "no setpoint starts beyond its range");
}

// ---------------------------------------------------------------------------------------------
// A stream of setpoints near the speed limit

/// A PLC that streams one setpoint per setpoint interval, each further by what the axis travels at its speed
/// limit in that time. Two things were wrong. The way to a setpoint was counted from the profile cycle after
/// it came, so it ended a cycle late: the next setpoint found the plan a tenth short, the plan stood still
/// for a cycle and then ran a ninth faster than the stream. And the speed guard measured from where the plan
/// stood, so from 10/11 of the speed limit on it refused every setpoint after the first (39 of 40).
/// Now the stream is followed at its own speed, to the last bit, also when the setpoints come a cycle and a
/// half early and late in turn; a setpoint that jumps is refused as before.
#[test]
fn a_stream_of_setpoints_at_the_speed_limit_is_followed() {
    for entry in MACHINES.iter().copied() {
        let cfg = entry.config();
        let interval = cfg.f64("profile.setpoint_interval_s").unwrap();
        for (share, jitter) in [(1.0, 0usize), (0.95, 0), (1.0, 24), (0.5, 24)] {
            // The jitter turns the stream into steps of the speed by 30 % from one interval to the next: an acceleration
            // of 0.3 v_max per 10 ms, ten times an axis's limit. On a heavy axis (the arm on a track: 130 kg at 30 m/s^2,
            // its drive near its peak torque) the energy that brakes back then charges the DC links beyond their trip
            // level and the drives go off. Whether the braking resistors take a cycle's energy is the DC link verdicts'
            // question, not this one's (the timing of the stream): the jittered runs have the DC links off.
            let mut cfg = cfg.clone();
            if jitter > 0 && cfg.get("effects.dc_link").is_ok() {
                cfg.set_text("effects.dc_link = false").unwrap();
            }
            // The input shaper (on in the stacker crane) turns the stream's start into its impulses' steps, 0.645, 1.894 and
            // 2.5 m/s over the mast's half swings, as it should: not the timing asked here.
            if cfg.get("effects.input_shaping").is_ok() {
                cfg.set_text("effects.input_shaping = false").unwrap();
            }
            let mut sim = Sim::new(entry, &cfg).unwrap();
            let axis = sim.machine.axes()[0].clone();
            // From near the low end of the axis, 5 % of it in (on the gantries 50 mm from their start at 0.1 m).
            let mut low = sim.control.set_pos.clone();
            low[0] = low[0].min(axis.min + 0.05 * (axis.max - axis.min));
            sim.command(Command::MoveTo(low)).unwrap_or_else(|e| panic!("{}: {}", entry.id, e.key));
            while sim.control.busy() {
                sim.step();
            }
            let (per, step) = ((interval / sim.dt).round() as usize, share * axis.max_vel * interval);
            let mut target = sim.control.set_pos.clone();
            let (mut fastest, mut slowest) = (0f64, f64::INFINITY);
            // 40 setpoints, or as many as the stroke has room for with the two of the jump at the end.
            let room = ((axis.max - target[0] - 2.5 * axis.max_vel * interval) / step).floor() as usize;
            assert!(room > 20, "{}: room for {room} setpoints", entry.id);
            for k in 0..40.min(room) {
                target[0] += step;
                assert_eq!(
                    sim.command(Command::Setpoint(target.clone())).err().map(|e| e.key),
                    None,
                    "{}: setpoint {k} at {share} of the speed limit, jitter {jitter}",
                    entry.id
                );
                // Early and late in turn, by `jitter` base steps.
                for _ in 0..if k % 2 == 0 { per - jitter } else { per + jitter } {
                    sim.step();
                    if k > 0 && jitter == 0 {
                        (fastest, slowest) = (fastest.max(sim.control.set_vel[0]), slowest.min(sim.control.set_vel[0]));
                    }
                }
            }
            // Twice as far as the axis may go in one interval is still refused, back the way it came (ahead an arm may be out
            // of its reach, the dual SCARA is, and that is refused by another name). Asked while the stream runs: where it breaks
            // off the plan stands within an interval, and the drive brakes from full speed as hard as it can, which charged
            // the rack axis's DC link (0.95 m/s, 5.7 kW of braking resistor) to its trip at 820 V within 8 ms.
            let mut jump = target.clone();
            jump[0] -= 2.0 * axis.max_vel * interval;
            let refused = sim.command(Command::Setpoint(jump)).err().map(|e| e.key);
            assert_eq!(refused, Some("error-setpoint-too-far"), "{}", entry.id);
            sim.run(2.0 * interval, |_| {});
            assert_eq!(sim.control.planned_pos()[0], target[0], "{}: the stream ends elsewhere", entry.id);
            if jitter == 0 {
                let speed = share * axis.max_vel;
                assert!(
                    fastest <= speed * (1.0 + 1e-9) && slowest >= speed * (1.0 - 1e-9),
                    "{}: a stream at {speed} m/s is followed at {slowest} to {fastest} m/s",
                    entry.id
                );
            }
        }
    }
}

/// `verdicts --bands --samples N` and the app's column showed the share of runs passed rounded: one failed run
/// in 2001 and more read as 1.000 (100.0 %). The share is cut off instead, so only a check that passed every
/// run shows as 1.000; a share that is a whole number of thousandths keeps its digits.
#[test]
fn a_pass_share_below_one_never_shows_as_one() {
    use sim_components::analysis::{Band, Verdict};
    let shown = |passed: f64, runs: f64, decimals: i32| {
        let verdict = Verdict { check: "settling", motor: None, value: 0.0, limit: 1.0, ok: true };
        Band {
            verdict,
            low: 0.0,
            high: 0.0,
            nominal: true,
            limit_low: 1.0,
            limit_high: 1.0,
            ok: false,
            share: passed / runs,
            numerical: None,
        }
        .share_shown(decimals)
    };
    // As the command line prints it, and as the app does in percent.
    assert_eq!(format!("{:.3}", shown(2000.0, 2001.0, 3)), "0.999");
    assert_eq!(format!("{:.2}", 100.0 * shown(49_999.0, 50_000.0, 4)), "99.99");
    assert_eq!(format!("{:.3}", shown(2001.0, 2001.0, 3)), "1.000");
    for passed in 0..=200 {
        let thousandths = passed * 5;
        assert_eq!(
            format!("{:.3}", shown(passed as f64, 200.0, 3)),
            format!("{}.{:03}", thousandths / 1000, thousandths % 1000),
            "{passed} of 200 passed"
        );
    }
}
