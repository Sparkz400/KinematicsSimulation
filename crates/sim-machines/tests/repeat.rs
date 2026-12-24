//! A run goes on from a snapshot bit for bit as it went on from the moment itself, in the same simulation and in another one
//! that has been elsewhere: nothing the solver keeps for speed (the last winding step, the chain at the last pose, starting
//! points) is part of a result.

use sim_components::{Command, Sim};
use sim_core::MachineEntry;
use std::path::Path;

fn on(entry: &'static MachineEntry, all: bool) -> Result<(), String> {
    let mut cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    if all {
        cfg = sim_components::full_physics::full(entry, &cfg).map_err(|e| format!("{e:?}"))?.config;
    }
    let new = || Sim::new(entry, &cfg).map_err(|e| format!("{e:?}"));
    let mut sim = new()?;
    let start = |sim: &mut Sim| sim.command(Command::StartCycle).map_err(|e| e.key.to_string());
    start(&mut sim)?;
    let all_of = |sim: &Sim| {
        let mut now = Vec::new();
        sim.sample(&mut now);
        now.iter().chain(&sim.state).map(|x| x.to_bits()).collect::<Vec<u64>>()
    };
    sim.run(0.11, |_| {});
    let kept = sim.snapshot();
    sim.run(0.05, |_| {});
    let went = all_of(&sim);
    sim.run(0.02, |_| {});
    sim.restore(&kept).unwrap();
    sim.run(0.05, |_| {});
    let again = all_of(&sim);
    let mut other = new()?;
    start(&mut other)?;
    other.run(0.03, |_| {});
    other.restore(&kept).unwrap();
    other.run(0.05, |_| {});
    let elsewhere = all_of(&other);
    let infos = sim.signal_infos();
    for (what, now) in [("same", again), ("other", elsewhere)] {
        let differ: Vec<String> = (0..went.len())
            .filter(|i| went[*i] != now[*i])
            .map(|i| {
                let name = infos.get(i).map_or(format!("state {}", i - infos.len().min(i)), |s| s.id.to_string());
                format!("{name} {:e}", f64::from_bits(went[i]) - f64::from_bits(now[i]))
            })
            .collect();
        if !differ.is_empty() {
            return Err(format!("{what}: {} differ, {}", differ.len(), differ[..differ.len().min(6)].join(", ")));
        }
    }
    Ok(())
}

/// Every machine as shipped; with all effects those that take seconds for it, one for each thing a snapshot could miss: the
/// temperatures fed back (all of them), a cylinder's push on a yielding base (the two last).
#[test]
fn a_run_goes_on_from_a_snapshot_as_from_the_moment() {
    let mut entries: Vec<&'static MachineEntry> = sim_machines::MACHINES.to_vec();
    for file in std::fs::read_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines")).unwrap() {
        let path = file.unwrap().path();
        if path.extension().is_some_and(|e| e == "toml") {
            entries.push(sim_machines::load_file(&path).unwrap());
        }
    }
    let full = ["single-axis", "slider-crank", "delta-d2", "pneumatic-axis", "servo-pneumatic-axis", "hydraulic-axis"];
    let of_full = entries.iter().filter(|e| full.contains(&e.id)).map(|e| (*e, true));
    let cases: Vec<(&'static MachineEntry, bool)> = entries.iter().map(|e| (*e, false)).chain(of_full).collect();
    assert_eq!(cases.len(), entries.len() + full.len());
    let (next, bad) = (std::sync::atomic::AtomicUsize::new(0), std::sync::Mutex::new(Vec::new()));
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                while let Some((entry, all)) = cases.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                    if let Err(e) = on(entry, *all) {
                        bad.lock().unwrap().push(format!("{} (all effects: {all}): {e}", entry.id));
                    }
                }
            });
        }
    });
    let bad = bad.into_inner().unwrap();
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
