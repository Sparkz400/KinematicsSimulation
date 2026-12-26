use super::*;
use crate::BELT_CONVEYOR;
use crate::tests::{lagrange_bias, near};
use sim_components::{Command, Sim};

/// Runs forwards for `time` with the assignments `edits` and gives the signals `ids` at each step.
fn run(edits: &[&str], to: f64, time: f64, ids: &[&str]) -> Vec<Vec<f64>> {
    let mut cfg = BELT_CONVEYOR.config();
    edits.iter().for_each(|e| cfg.set_text(e).unwrap());
    let mut sim = Sim::new(&BELT_CONVEYOR, &cfg).unwrap();
    let at: Vec<usize> = ids.iter().map(|id| sim.signal_index(id).unwrap()).collect();
    sim.command(Command::MoveTo(vec![to])).unwrap();
    let (mut sample, mut out) = (Vec::new(), Vec::new());
    sim.run(time, |s| {
        sample.clear();
        s.sample(&mut sample);
        out.push(std::iter::once(s.time()).chain(at.iter().map(|k| sample[*k])).collect());
    });
    out
}

/// By hand, 60 kg on the belt at a steady 1 m/s: the belt weighs 2.6 * 0.5 * (16 + 2 pi 0.08) = 21.4535 kg, the rollers 2.5 * 8 *
/// (1 / 0.25 + 1 / 1.5) = 93.3333 kg, so that DIN 22101 asks for C f g sum m = 4.5 * 0.02 * 9.80665 * 174.7868 = 154.2664 N;
/// the 40 kg at the stop drag with 0.3 * 40 * 9.80665 = 117.6798 N: 271.9462 N in all. The strands pull with 1500 +- 135.9731 N.
/// The drum can pass on 3000 (e^(0.35 pi) - 1) / (e^(0.35 pi) + 1) = 1500.75 N, 0.181207 of it in use, and the belt creeps on it
/// by atanh(0.181207) * 1500.75 / 4e5 = 0.687472 mm/s at 1 m/s. Sag: (1.3 + 60 / 1.8) * 9.80665 * 0.25 / (8 * 1364.027) = 0.778105 %.
#[test]
fn a_steady_belt_takes_the_hand_calculated_pull_tensions_and_creep() {
    let ids = ["belt.pull", "belt.tension_tight", "belt.tension_slack", "belt.grip_share", "belt.sag", "belt.slip"];
    let rows = run(&[], 5.0, 3.5, &ids);
    let cruise: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] > 2.0 && r[0] < 3.0).collect();
    let mean = |k: usize| cruise.iter().map(|r| r[k]).sum::<f64>() / cruise.len() as f64;
    near(mean(1), 271.9462, 2e-3, "pull");
    near(mean(2), 1635.9731, 1e-3, "tight strand");
    near(mean(3), 1364.0269, 1e-3, "slack strand");
    near(mean(4), 0.181207, 2e-3, "grip");
    near(mean(5), 0.00778105, 1e-3, "sag");
    let (first, last) = (cruise[0], cruise[cruise.len() - 1]);
    near((first[6] - last[6]) / (last[0] - first[0]), 0.687472e-3, 5e-3, "creep");
}

/// Pretensioned with 300 N only, the drum passes on 600 * 0.500250 = 300.150 N at most (Euler and Eytelwein), too little to
/// start 175 kg at 1 m/s^2 against 272 N: it slips through, and the pull stays at that.
#[test]
fn a_slack_belt_slips_at_eulers_and_eytelweins_limit() {
    let rows = run(&["belt.pretension_n = 300.0"], 5.0, 0.9, &["belt.pull", "belt.slip"]);
    let most = rows.iter().map(|r| r[1]).fold(0.0, f64::max);
    near(most, 300.150, 2e-3, "highest pull");
    assert!(rows[rows.len() - 1][2] < -0.1, "the belt has stayed behind by {} m", rows[rows.len() - 1][2]);
}

/// Started at 6 m/s^2, the belt runs away under its goods, which 0.4 * 9.80665 = 3.92266 m/s^2 speed up: 0.15 s after the
/// jerk's end the belt is ahead and they are still at that acceleration.
#[test]
fn goods_slip_where_the_belt_starts_faster_than_their_friction() {
    let edits = ["axis.x.max_acceleration_m_s2 = 6.0", "axis.x.max_jerk_m_s3 = 200.0", "belt.pretension_n = 3000.0"];
    let rows = run(&edits, 5.0, 0.15, &["load.speed", "belt.speed", "load.grip_share"]);
    let at = |t: f64| rows.iter().find(|r| r[0] >= t).unwrap();
    let (a, b) = (at(0.07), at(0.13));
    near((b[1] - a[1]) / (b[0] - a[0]), 3.92266, 5e-3, "acceleration of the goods");
    assert!(b[2] > b[1] + 0.05, "belt {} m/s, goods {} m/s", b[2], b[1]);
    near(b[3], 1.0, 5e-3, "grip");
}

/// A loaded incline whose drum its brake holds stands still, the drive off: at 10 degrees 60 kg weigh 60 * 9.80665 * sin 10 deg =
/// 102.174 N down it, a fifteenth of the drum's grip of 1500.75 N and 0.4408 of the goods' 0.4 * 60 g cos 10 deg = 231.782 N, so that both
/// stick. (Before 24 December 2026 they crept: the belt by 102.174 / 4e5 of the least speed 0.2 m/s, 0.051 mm/s, the goods by 0.002 m/s *
/// atanh(0.4408) = 0.947 mm/s.) After a move up it and a stop the drive's brake holds too, and the slips end where the stop left them.
/// At 25 degrees, steeper than atan 0.4 = 21.8, the goods slide at g (sin 25 - 0.4 cos 25) = 0.589332 m/s^2: 0.0736665 m in 0.5 s.
#[test]
fn a_loaded_incline_stands_still_behind_a_braked_drum() {
    let slips = |incline: f64, move_first: bool, seconds: [f64; 2]| {
        let mut cfg = BELT_CONVEYOR.config();
        cfg.set_text(&format!("belt.incline_deg = {incline}")).unwrap();
        cfg.set_text("effects.accumulation = false").unwrap();
        let mut sim = Sim::new(&BELT_CONVEYOR, &cfg).unwrap();
        if move_first {
            sim.command(Command::MoveTo(vec![0.5])).unwrap();
            sim.run(3.0, |_| {});
        }
        sim.command(Command::Disable).unwrap();
        let mut sample = Vec::new();
        seconds.map(|t| {
            sim.run(t, |_| {});
            sim.sample(&mut sample);
            ["belt.slip", "load.slip"].map(|id| sample[sim.signal_index(id).unwrap()])
        })
    };
    let [first, later] = slips(10.0, false, [1.0, 4.0]);
    assert!(first.iter().chain(&later).all(|x| x.abs() < 1e-6), "from the start: {first:?}, {later:?} m");
    let [first, later] = slips(10.0, true, [1.0, 4.0]);
    assert!((0..2).all(|k| (later[k] - first[k]).abs() < 1e-6), "after a stop: {first:?}, {later:?} m");
    let [_, slid] = slips(25.0, false, [0.25, 0.25]);
    near(slid[1], -0.0736665, 5e-3, "goods on a slope steeper than their friction");
}

/// Without friction an inclined belt with its goods is a Lagrangian system; and goods that have left take their mass with them.
#[test]
fn the_inclined_belts_terms_follow_from_the_energies() {
    let mut cfg = crate::lossless_config(&BELT_CONVEYOR);
    cfg.set_text("belt.incline_deg = 10.0").unwrap();
    let mut c = assemble(&cfg).unwrap().0;
    let read = |c: &Conveyor| {
        let (mut mass, mut bias) = ([0.0], [0.0]);
        c.dynamics(&[1.0], &[0.7], &mut mass, &mut bias);
        (mass[0], bias[0])
    };
    // 60 kg * 9.80665 * sin 10 deg = 102.1742 N.
    let (full, pull) = read(&c);
    near(pull, 102.1742, 1e-5, "pull of the slope");
    near(lagrange_bias(&c, &[1.0], &[0.7])[0], pull, 1e-6, "from the energies");
    c.set_payload_attached(false);
    let (empty, pull) = read(&c);
    near(full - empty, 60.0, 1e-9, "goods");
    assert_eq!(pull, 0.0);
}

/// The clocked belt (`cam.run`) goes one way, a pitch in each period, and passes its checks as the segments do.
#[test]
fn the_clocked_belt_goes_on_by_a_pitch_each_period_and_passes() {
    let mut cfg = BELT_CONVEYOR.config();
    cfg.set_text("cam.run = true").unwrap();
    let (load, verdicts) = crate::tests::judged(&BELT_CONVEYOR, &cfg);
    assert!(!load.tripped);
    assert!(verdicts.iter().all(|v| v.ok), "{verdicts:?}");
    let c = assemble(&cfg).unwrap().0;
    let mut out = [[0.0; 4]];
    c.cam_at(3.9, &mut out);
    near(out[0][0], 4.0 * 1.8, 1e-9, "way after four strokes");
}
