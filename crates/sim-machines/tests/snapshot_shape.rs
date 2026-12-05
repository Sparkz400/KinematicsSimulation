//! `Sim::restore` takes the snapshot of a simulation of the same machine and refuses one whose controller has other
//! per-axis or per-motor vectors, so that a snapshot read from bytes cannot index outside them.

use sim_components::Sim;
use sim_machines::MACHINES;

/// The machine's own snapshot is taken; one whose controller has a single vector one longer, with the state, motor,
/// part and obstacle counts as the machine's, is refused (before `same_shape` only the drives were counted).
#[test]
fn a_snapshot_with_another_controller_shape_is_refused_and_the_own_one_is_taken() {
    let entry = MACHINES[0];
    let new = || Sim::new(entry, &entry.config()).unwrap();
    let mut mine = new();
    assert!(mine.restore(&new().snapshot()).is_ok(), "{} takes its own", entry.id);
    let longer: [(&str, fn(&mut Sim)); 6] = [
        ("set_pos", |s| s.control.set_pos.push(0.0)),
        ("set_vel", |s| s.control.set_vel.push(0.0)),
        ("set_acc", |s| s.control.set_acc.push(0.0)),
        ("tool_error", |s| s.control.tool_error.push(0.0)),
        ("setpoint_offset", |s| s.control.setpoint_offset.push(0.0)),
        ("valves", |s| s.control.valves.push(0.0)),
    ];
    for (name, lengthen) in longer {
        let mut other = new();
        lengthen(&mut other);
        assert!(mine.restore(&other.snapshot()).is_err(), "{}: {name} one longer is taken", entry.id);
    }
}
