//! What two builds of the simulator give, compared: every signal of every registered machine and machine file
//! (`machines/*.toml`) over the first seconds of its cycle. For a change that must not move a figure, such as one to the
//! step's speed:
//!
//! ```text
//! cargo run --release -p sim-machines --example figures -- write before.bin          (the old code)
//! cargo run --release -p sim-machines --example figures -- compare before.bin        (the new code)
//! ```
//!
//! The comparison says per machine "bit for bit", or the signal that differs most at one instant and the one whose RMS
//! value over the run does, each over the largest value the signal has in the run (signals that stay under 1e-6 are left
//! out). A change at the rounding moves an encoder's tick here and there, and with it the measured torque of an instant
//! by a percent; what a change of the step alone does (`SUBSTEPS=2`: twice the config's sub-steps, all taken) says how much that
//! is. More arguments name the machines to run, `SECONDS=5` another length than 2 s.

use sim_core::MachineEntry;
use std::collections::BTreeMap;
use std::io::{Read, Write};

/// Samples a simulated second.
const ROWS_PER_S: f64 = 200.0;

struct Run {
    signals: usize,
    values: Vec<f64>,
}

fn run(entry: &MachineEntry, seconds: f64) -> (Vec<String>, Run) {
    let mut cfg = entry.config();
    if let Some(times) = std::env::var("SUBSTEPS").ok().and_then(|s| s.parse::<f64>().ok()) {
        let own = cfg.f64("sim.substeps").expect("sim.substeps");
        cfg.set_text(&format!("sim.substeps = {}", times * own)).expect("sim.substeps");
        cfg.set_text("sim.step_tolerance = 0.0").expect("sim.step_tolerance");
    }
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
    // A machine whose cycle does not start stands at its start pose.
    let _ = sim.command(sim_components::Command::StartCycle);
    let every = (1.0 / (ROWS_PER_S * sim.dt)).round() as u64;
    let ids: Vec<String> = sim.signal_infos().into_iter().map(|s| s.id).collect();
    let (mut values, mut row) = (Vec::new(), Vec::new());
    sim.run(seconds, |s| {
        if s.step.is_multiple_of(every) {
            row.clear();
            s.sample(&mut row);
            values.extend_from_slice(&row);
        }
    });
    (ids, Run { signals: row.len(), values })
}

fn read(path: &str) -> std::io::Result<BTreeMap<String, Run>> {
    let mut bytes = Vec::new();
    std::fs::File::open(path)?.read_to_end(&mut bytes)?;
    let (mut out, mut at) = (BTreeMap::new(), 0);
    let word = |at: &mut usize| {
        *at += 8;
        <[u8; 8]>::try_from(&bytes[*at - 8..*at]).expect("eight bytes")
    };
    while at < bytes.len() {
        let [name, signals, count] = std::array::from_fn(|_| u64::from_le_bytes(word(&mut at)) as usize);
        let id = String::from_utf8_lossy(&bytes[at..at + name]).into_owned();
        at += name;
        out.insert(id, Run { signals, values: (0..count).map(|_| f64::from_le_bytes(word(&mut at))).collect() });
    }
    Ok(out)
}

fn compare(id: &str, ids: &[String], new: &Run, old: Option<&Run>) {
    let Some(old) = old.filter(|o| o.signals == new.signals && o.values.len() == new.values.len()) else {
        return println!("{id:22} not in the file with these signals and this length");
    };
    let same = |(a, b): (&f64, &f64)| a.to_bits() == b.to_bits();
    if new.values.iter().zip(&old.values).all(same) {
        return println!("{id:22} bit for bit");
    }
    let (mut worst, mut worst_rms) = ((0.0, 0), (0.0, 0));
    for s in 0..new.signals {
        let column = |r: &Run| r.values.iter().skip(s).step_by(new.signals).copied().collect::<Vec<f64>>();
        let (a, b) = (column(new), column(old));
        let most = b.iter().chain(&a).fold(0.0f64, |m, v| m.max(v.abs()));
        if most < 1e-6 {
            continue;
        }
        let off = a.iter().zip(&b).map(|(a, b)| if same((a, b)) { 0.0 } else { (a - b).abs() });
        // (A NaN on one side only is the worst there is.)
        let off = off.fold(0.0, |m: f64, v| if v.is_nan() { f64::INFINITY } else { m.max(v) });
        let rms = |v: &[f64]| (v.iter().map(|v| v * v).sum::<f64>() / v.len() as f64).sqrt();
        for (worst, off) in [(&mut worst, off), (&mut worst_rms, (rms(&a) - rms(&b)).abs())] {
            if off / most > worst.0 {
                *worst = (off / most, s);
            }
        }
    }
    let name = |s: usize| &ids[s];
    println!("{id:22} at once {:.1e} {:32} RMS {:.1e} {}", worst.0, name(worst.1), worst_rms.0, name(worst_rms.1));
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (mode, path) = match &args[..] {
        [mode, path, ..] if mode == "write" || mode == "compare" => (mode.as_str(), path.as_str()),
        _ => panic!("figures write|compare <file> [machine ...]"),
    };
    let seconds = std::env::var("SECONDS").ok().and_then(|s| s.parse().ok()).unwrap_or(2.0);
    let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let mut files: Vec<_> = std::fs::read_dir(folder)?.filter_map(|f| f.ok().map(|f| f.path())).collect();
    files.retain(|f| f.extension().is_some_and(|e| e == "toml"));
    files.sort();
    let mut machines: Vec<(String, &MachineEntry)> =
        sim_machines::MACHINES.iter().map(|e| (e.id.to_string(), *e)).collect();
    for f in &files {
        let entry = sim_machines::load_file(f).unwrap_or_else(|e| panic!("{}: {e:?}", f.display()));
        machines.push((format!("file/{}", f.file_stem().unwrap_or_default().to_string_lossy()), entry));
    }
    machines.retain(|(id, _)| args.len() < 3 || args[2..].contains(id));
    let old = if mode == "compare" { read(path)? } else { BTreeMap::new() };
    let mut out = if mode == "write" { Some(std::io::BufWriter::new(std::fs::File::create(path)?)) } else { None };
    for (id, entry) in machines {
        let (ids, new) = run(entry, seconds);
        let Some(out) = &mut out else {
            compare(&id, &ids, &new, old.get(&id));
            continue;
        };
        for n in [id.len(), new.signals, new.values.len()] {
            out.write_all(&(n as u64).to_le_bytes())?;
        }
        out.write_all(id.as_bytes())?;
        for v in &new.values {
            out.write_all(&v.to_le_bytes())?;
        }
    }
    Ok(())
}
