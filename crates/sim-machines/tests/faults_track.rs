//! The coil segments of the mover track (`segment.<n>`/`force_loss`) against hand calculations: a mover gets `1 - loss` of the
//! force constant for the share of its magnet plate over each segment.

use sim_components::Sim;
use sim_machines::find;

fn sim(faults: &str) -> Sim {
    let entry = find("mover-track").unwrap();
    let mut cfg = entry.config();
    sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{faults}]")).unwrap();
    // Compared bit for bit with a run without a fault, which would take its steps whole.
    cfg.set_text("sim.step_tolerance = 0").unwrap();
    Sim::new(entry, &cfg).unwrap()
}

fn segment(n: usize, severity: f64) -> String {
    format!(r#"{{ part = "segment.{n}", kind = "force_loss", severity = {severity:?} }}"#)
}

/// The first mover stands at 0.125 m, its plate wholly over segment 1 (0 to 0.25 m): half the force constant lost there
/// takes twice the current to hold it (the weight of nothing: the cogging and the cable's pull it stands against, 0.049 A),
/// a segment under another mover changes nothing for it (bit for bit), and a dead segment leaves the drive at its limit with
/// the mover pushed off its place by what it could not hold.
#[test]
fn a_mover_over_a_weakened_segment_takes_the_current_the_lost_force_constant_asks() {
    let hold = |faults: &str| {
        let mut sim = sim(faults);
        sim.run(0.5, |_| {});
        (sim.control.drives[0].current, sim.state[0], sim.state[1])
    };
    let healthy = hold("");
    assert!((healthy.0.abs() - 0.049).abs() < 0.002, "{healthy:?}");
    let half = hold(&segment(1, 0.5));
    assert!((half.0 / healthy.0 - 2.0).abs() < 0.01, "{} A against {} A, by hand twice", half.0, healthy.0);
    assert!(((half.1 - healthy.1).abs()) < 1e-6, "the mover still holds its place");
    let elsewhere = hold(&segment(2, 1.0));
    assert!(
        elsewhere.0 == healthy.0 && elsewhere.1 == healthy.1 && elsewhere.2 == healthy.2,
        "{elsewhere:?} {healthy:?}"
    );
    let dead = hold(&segment(1, 1.0));
    assert!(dead.0.abs() > 10.0 && (dead.1 - healthy.1).abs() > 1e-4, "{dead:?}");
    assert!(dead.2 == healthy.2, "the other movers are not on segment 1");
}

/// The plate over two segments: a mover at the border of segments 1 and 2 (0.25 m) has half its plate over each, so with
/// 0.5 and 0.3 lost there the share of the force constant lost is 0.5 * 0.5 + 0.5 * 0.3 = 0.4; whole segments lose nothing,
/// and with no fault in the machine the hook says nothing.
#[test]
fn a_plate_over_two_segments_loses_the_shares_of_each() {
    let mut sim = sim(&format!("{}, {}", segment(1, 0.5), segment(2, 0.3)));
    assert!(sim.machine.motor_flux_loss(&sim.state).is_empty(), "no fault has begun");
    sim.step();
    let mut at = sim.state.clone();
    at[0] = 0.25;
    let loss = sim.machine.motor_flux_loss(&at);
    assert!((loss[0] - 0.4).abs() < 1e-12, "{loss:?}");
    at[0] = 0.125;
    assert!((sim.machine.motor_flux_loss(&at)[0] - 0.5).abs() < 1e-12);
    at[0] = 0.375;
    assert!((sim.machine.motor_flux_loss(&at)[0] - 0.3).abs() < 1e-12);
    assert!(sim.machine.motor_flux_loss(&sim.state).len() == sim.machine.motors().len());
}
