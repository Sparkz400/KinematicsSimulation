//! The actual app sampling path for tools/check_interfaces.py, without a window.
use sim_app::session::{Event, Request, Runner};
use sim_components::{Command, provenance};
use sim_machines::MACHINES;

fn main() {
    let name = std::env::args().nth(1).expect("machine id");
    let entry = MACHINES.iter().find(|e| e.id == name).expect("registered machine");
    let cfg = entry.config();
    let mut runner = Runner::new(entry, &cfg).unwrap();
    let dt = runner.sim.dt;
    let stride = (1e-3 / dt).round().max(1.) as u64;
    let mut result = provenance::channels(entry, &cfg, &runner.sim.signal_infos(), dt, stride).unwrap();
    let mut events = vec![];
    runner.handle(Request::Command(Command::StartCycle), &mut events);
    runner.advance(16. * dt * stride as f64, &mut events);
    let rows: Vec<_> = events
        .into_iter()
        .filter_map(|event| match event {
            Event::Sample(row, _) => Some(row),
            _ => None,
        })
        .collect();
    assert_eq!(rows.len(), 16);
    result.insert("samples".into(), toml::Value::try_from(rows).unwrap());
    print!("{}", toml::to_string(&result).unwrap());
}
