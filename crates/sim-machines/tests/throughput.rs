//! Same input, fixed physical horizon, separate construction and playback medians.
//! Run with cargo test --profile quick -p sim-machines --test throughput -- --ignored --nocapture.
use sim_components::{Command, Sim};
use sim_machines::MACHINES;
use std::hint::black_box;
use std::time::Instant;

#[test]
#[ignore = "timing depends on host load"]
fn playback() {
    for name in ["stacker-crane", "palletiser", "dual-scara", "hexapod"] {
        let entry = MACHINES.iter().find(|m| m.id == name).unwrap();
        let mut build = Vec::new();
        let mut step = Vec::new();
        let mut trace = Vec::new();
        for trial in 0..7 {
            let at = Instant::now();
            let mut s = Sim::new(entry, &entry.config()).unwrap();
            build.push(at.elapsed());
            s.command(Command::StartCycle).unwrap();
            let at = Instant::now();
            while s.time() < 1.0 {
                s.step();
            }
            step.push(at.elapsed());
            let mut row = vec![];
            s.sample(&mut row);
            assert!(row.iter().all(|v| v.is_finite()));
            let end: Vec<_> = row.iter().map(|x| x.to_bits()).collect();
            if trial == 0 {
                trace = end;
            } else {
                assert_eq!(trace, end);
            }
            black_box(s);
        }
        step.sort();
        build.sort();
        let fingerprint = trace.iter().fold(0u64, |acc, x| acc.rotate_left(11) ^ x);
        eprintln!("{name} setup {:?}, one second {:?}, trace {fingerprint:016x}", build[3], step[3]);
    }
}
