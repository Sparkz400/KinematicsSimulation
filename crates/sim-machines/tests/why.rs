//! What limits a cycle and what helps (`sim_components::why`), against a cycle timed by hand.

#[macro_use]
mod per_machine;
mod hand;

use sim_components::why::{Cause, answer, by_cause, standing, time_shares};
use sim_machines::find;

/// The shuttle of 0.8 m within 1 m/s, 5 m/s^2 and 100 m/s^3, by hand: the jerk takes a / j = 0.05 s, four times a move
/// (0.2 s); the acceleration stays v / a - a / j = 0.15 s, twice (0.3 s); at speed the rest of the way,
/// 0.8 / 1 - (v / a + a / j) = 0.55 s. Two moves and two dwells of 0.1 s: 0.4 + 0.6 + 1.1 + 0.2 = 2.3 s.
#[test]
fn the_shares_of_a_shuttle_are_the_hand_calculated_phases_and_add_up_to_the_cycle() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("axis.x.max_acceleration_m_s2 = 5.0").unwrap();
    let shares = time_shares(entry, &cfg).unwrap();
    let of = |cause| by_cause(&shares).iter().find(|s| s.0 == cause).map_or(0.0, |s| s.2);
    for (cause, hand) in [(Cause::Speed, 1.1), (Cause::Acceleration, 0.6), (Cause::Jerk, 0.4), (Cause::Dwell, 0.2)] {
        // A phase is counted to the cycle of the plan, 1 ms, at each of its ends.
        assert!((of(cause) - hand).abs() < 0.0085, "{cause:?}: {} against {hand} by hand", of(cause));
    }
    let total: f64 = shares.iter().map(|s| s.seconds).sum();
    let cycle = standing(entry, &cfg).unwrap().duration;
    assert!((total - cycle).abs() < 1e-6, "{total} against the cycle's {cycle}");
    // The dwell is the second segment's and the first's alike.
    assert_eq!(shares.iter().filter(|s| s.cause == Cause::Dwell).count(), 2);
}

/// Time-optimal, the same move is held by the motors' torque or an axis limit, never by a phase of the S-curve.
#[test]
fn a_time_optimal_cycle_is_limited_by_the_torque_where_no_axis_limit_holds() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("profile.cycle_timing = \"time_optimal\"").unwrap();
    cfg.set_text("axis.x.max_velocity_m_s = 3.0").unwrap();
    cfg.set_text("axis.x.max_acceleration_m_s2 = 100.0").unwrap();
    let shares = time_shares(entry, &cfg).unwrap();
    assert!(shares.iter().any(|s| s.cause == Cause::Torque), "{shares:?}");
    assert!(shares.iter().all(|s| s.cause != Cause::Jerk), "{shares:?}");
}

/// Every lever says what applying it gives: the changed config, run on its own, stands as the lever says. The best one
/// of the shuttle, which spends most of its time at speed, is the speed limit, and it is faster by what the hand formula
/// says: at 1.2 m/s the move takes 0.8 / 1.2 + 1.2 / 5 + 0.05 = 0.9567 s in place of 1.05 s, the cycle 2.1133 s.
#[test]
fn applying_a_lever_gives_what_it_says() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("axis.x.max_acceleration_m_s2 = 5.0").unwrap();
    let answer = answer(entry, &cfg).unwrap();
    assert!(answer.base.passes(), "{:?}", answer.base);
    let best = &answer.levers[0];
    assert_eq!(best.change.path(), "axis.x.max_velocity_m_s", "{:#?}", answer.levers);
    assert!((best.result.duration - 2.1133).abs() < 0.005, "{}", best.result.duration);
    for lever in &answer.levers {
        let run = standing(entry, &lever.change.apply(entry, &cfg).unwrap()).unwrap();
        assert_eq!(run, lever.result, "{:?}", lever.change);
        assert!(run.passes());
    }
}

#[test]
fn a_cycle_with_no_checks_is_not_a_passing_lever() {
    let entry = find("single-axis").unwrap();
    let cfg = entry.config();
    let load = sim_components::analysis::configured_cycle(entry, &cfg).unwrap();
    assert!(!sim_components::why::Standing::of(&cfg, (*load).clone(), Vec::new()).passes());
}

#[test]
fn where_a_check_fails_the_levers_bring_it_back() {
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set_text("mass.payload_kg = 30.0").unwrap();
    let answer = answer(entry, &cfg).unwrap();
    assert!(!answer.base.passes(), "{:?}", answer.base);
    let failed = answer.base.rows.iter().find(|r| !r.ok).unwrap();
    let responses = answer.responses(failed);
    assert!(!responses.is_empty());
    assert!(responses.iter().all(|(l, r)| !l.result.tripped && r.motor == failed.motor && r.check == failed.check));
    let mut broken = answer.clone();
    for l in &mut broken.trials {
        l.result.rows.retain(|v| v.motor != failed.motor || v.check != failed.check);
    }
    assert!(broken.responses(failed).is_empty());
    assert!(!answer.levers.is_empty());
    let u: Vec<f64> = answer.levers.iter().map(|l| l.result.utilisation()).collect();
    assert!(u.iter().zip(&answer.levers).all(|(u, l)| l.result.passes() || *u < answer.base.utilisation()), "{u:?}");
    println!("{:?}\n{:#?}", answer.base, answer.levers);
}

/// On every machine whose config has a cycle the shares add up to the cycle `analyse_cycle` measures.
fn on_every_machine_the_shares_add_up_to_the_cycle(entry: &sim_core::MachineEntry) {
    let cfg = entry.config();
    let shares = time_shares(entry, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
    let total: f64 = shares.iter().map(|s| s.seconds).sum();
    let cycle = standing(entry, &cfg).unwrap().duration;
    assert!((total - cycle).abs() < 1e-3 * cycle, "{}: {total} against {cycle}", entry.id);
    println!("{} {cycle:.3} s: {:?}", entry.id, by_cause(&shares));
}

per_machine!(on_every_machine_the_shares_add_up_to_the_cycle);
