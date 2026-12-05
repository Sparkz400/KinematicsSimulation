//! `Sim::restore` takes the snapshot of a simulation of the same machine and refuses one whose controller has other
//! per-axis or per-motor vectors, so that a snapshot read from bytes cannot index outside them.

use sim_components::Sim;
use sim_machines::MACHINES;

#[test]
fn a_snapshot_with_another_controller_shape_is_refused_and_the_own_one_is_taken() {
    let new = |k: usize| Sim::new(MACHINES[k], &MACHINES[k].config()).unwrap();
    let (others, mut refused): (Vec<Sim>, usize) = ((0..MACHINES.len()).map(new).collect(), 0);
    for a in 0..MACHINES.len() {
        let mut mine = new(a);
        assert!(mine.restore(&others[a].snapshot()).is_ok(), "{} takes its own", MACHINES[a].id);
        for b in (0..MACHINES.len()).filter(|b| *b != a) {
            if !mine.control.same_shape(&others[b].control) {
                let snapshot = others[b].snapshot();
                assert!(mine.restore(&snapshot).is_err(), "{} takes {}", MACHINES[a].id, MACHINES[b].id);
                refused += 1;
            }
        }
    }
    assert!(refused > 0, "machines of different shapes are registered");
}
