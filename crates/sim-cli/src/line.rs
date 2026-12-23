//! `line FILE`: several machines at the same belts (`sim_components::line`).

use super::{Args, Failure, MOST, io, judged, output, write_file};
use sim_components::line::{Line, Outcome, Running};
use sim_core::Translations;
use std::io::Write;
use std::path::Path;

fn rows(out: &mut dyn Write, kind: &str, line: &Line, runs: &[Outcome]) -> Result<(), Failure> {
    let mean = |f: &dyn Fn(&Outcome) -> f64| runs.iter().map(f).sum::<f64>() / runs.len() as f64;
    for (b, belt) in line.belts.iter().enumerate() {
        let (parts, lost) = (mean(&|r| r.belts[b].0 as f64), mean(&|r| r.belts[b].1 as f64));
        writeln!(out, "{kind},belt,{},{parts:.1},{lost:.1},,,,", belt.name).map_err(io)?;
    }
    for (m, station) in line.machines.iter().enumerate() {
        let picked = mean(&|r| r.machines[m].picked as f64);
        let per_min = mean(&|r| 60.0 * r.machines[m].picked as f64 / r.time);
        let (busy, pass) = (mean(&|r| r.machines[m].busy), mean(&|r| r.machines[m].pass));
        writeln!(out, "{kind},machine,{},,,{picked:.1},{per_min:.2},{busy:.4},{pass:.4}", station.name).map_err(io)?;
    }
    Ok(())
}

fn above(args: &Args, name: &str) -> Result<Option<f64>, Failure> {
    match args.number(name)? {
        Some(v) if v <= 0.0 => Err(Failure("cli-error-bad-argument", format!("{name} {v}"))),
        v => Ok(v),
    }
}

pub(super) fn line(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let file = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let wrong = |e: String| Failure("cli-error-bad-argument", e);
    let mut line = sim_machines::load_line(Path::new(file)).map_err(wrong)?;
    let folder = Path::new(file).parent().unwrap_or(Path::new("."));
    if args.flag("--size") {
        let resolve = |m: &str, c: Option<&str>, s: &[String]| sim_machines::line_parts(folder, m, c, s);
        let (tried, best) = line.size(&resolve).map_err(wrong)?;
        let mut out = output(args, "--out")?;
        writeln!(out, "machines,spacing_m,speed_m_s,loss,loss_half_width,busy").map_err(io)?;
        for t in &tried {
            let loss = t.loss.map_or(",".into(), |[loss, half]| format!("{loss:.5},{half:.5}"));
            writeln!(out, "{},{:.4},{:.4},{loss},{:.4}", t.machines, t.spacing, t.speed, t.busy).map_err(io)?;
        }
        out.flush().map_err(io)?;
        let Some(text) = best else {
            eprintln!("{}", tr.tr("line-size-none"));
            judged(false);
            return Ok(());
        };
        if let Some(path) = args.option("--write") {
            write_file(path, text.as_bytes())?;
        }
        line = Line::parse(&text, &resolve).map_err(wrong)?;
        let found = format!("{}, {} m/s", line.machines.len(), line.belts[0].speed);
        eprintln!("{}", tr.tr_arg("line-size-best", &found));
        return Ok(());
    }
    line.repeats = args.whole("--repeats", line.repeats, 1, MOST)?;
    line.time = above(args, "--time")?.unwrap_or(line.time);
    let found = line.repeated().map_err(wrong)?;
    let full = match above(args, "--full")? {
        None => None,
        Some(seconds) => {
            let mut full = Running::new(&line, line.seed).map_err(wrong)?;
            while full.time() < seconds {
                full.step();
            }
            Some(full)
        }
    };
    let mut out = output(args, "--out")?;
    writeln!(out, "way,kind,name,parts,lost,picked,picks_per_min,busy,pass_s").map_err(io)?;
    rows(&mut out, "quick", &line, &found.runs)?;
    found.sentences(&line, tr).iter().for_each(|line| eprintln!("{line}"));
    if let Some(mut full) = full {
        rows(&mut out, "full", &line, &[full.outcome()])?;
        full.sentences(tr).iter().for_each(|line| eprintln!("{line}"));
    }
    out.flush().map_err(io)
}
