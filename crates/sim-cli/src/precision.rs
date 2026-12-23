//! How exact the machine is and how it gets more so: `error-budget` and `learn`.

use super::{Args, Failure, io, judged, machine_and_config, output};
use sim_components::error_budget::{Bar, budget};
use sim_components::learn::{Settings, Source, analysed, learn as run};
use sim_core::Translations;
use std::io::Write;

/// `error-budget <machine>`: what the tool's error is made of at the cycle's worst stop and in the worst moment of its moves
/// (`sim_components::error_budget`), a row per cause; the largest causes in words on the error stream.
pub(super) fn error_budget(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let found = budget(entry, &cfg)?;
    let (unit, per) = found.unit();
    let column = unit.replace('µ', "u");
    let mut out = output(args, "--out")?;
    writeln!(out, "moment,time_s,cause,kind,value_{column},calculated_{column},lever,factor,change_{column}")
        .map_err(io)?;
    for m in &found.moments {
        let at = format!("{},{:.4}", &m.key["error-".len()..], m.time);
        let mut row = |b: &Bar, kind: &str| {
            let calculated = b.calculated.map_or(String::new(), |c| format!("{:.4}", per * c));
            let lever = b.lever.as_ref().map_or(",,".into(), |l| {
                let factor = if l.factor.is_nan() { "on".to_string() } else { l.factor.to_string() };
                format!("{},{factor},{:.4}", l.paths.join(" "), per * l.change)
            });
            writeln!(out, "{at},{},{kind},{:.4},{calculated},{lever}", &b.cause["error-".len()..], per * b.value)
                .map_err(io)
        };
        m.bars.iter().try_for_each(|b| row(b, "systematic"))?;
        m.random.iter().try_for_each(|b| row(b, "random"))?;
        m.geometry.iter().try_for_each(|b| row(b, "tolerance"))?;
        writeln!(out, "{at},rest,rest,{:.4},,,,", per * m.rest).map_err(io)?;
        writeln!(out, "{at},total,total,{:.4},,,,", per * m.total).map_err(io)?;
        eprintln!("{}: {:.2} {unit}", tr.tr(m.key), per * m.total);
        for b in m.bars.iter().take(4) {
            let lever = b.lever.as_ref().map_or(String::new(), |l| format!(" ({})", found.lever_text(l, tr)));
            eprintln!("  {}: {:+.2} {unit}{lever}", tr.tr(b.cause), per * b.value);
        }
        eprintln!("  {}: {:+.2} {unit}", tr.tr("error-rest"), per * m.rest);
        eprintln!("  {}: ±{:.2} {unit}", tr.tr("error-scatter"), per * m.scatter());
        if let Some(b) = &m.geometry {
            eprintln!("  {}: ±{:.2} {unit}", tr.tr(b.cause), per * b.value);
        }
    }
    out.flush().map_err(io)
}

/// `learn <machine>`: a cycle's error learnt away pass by pass (`sim_components::learn`): a row per pass with the errors
/// read from the encoders, the scale and the tool; `--curve` a row per frequency with what a pass leaves of the error
/// there; `--table FILE` the correction. The verdicts are judged with the correction: exit code 1 where one fails.
pub(super) fn learn(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let d = Settings::default();
    let name = args.option("--source").unwrap_or(d.source.name());
    let source =
        Source::from_name(name).ok_or_else(|| Failure("cli-error-bad-argument", format!("--source {name}")))?;
    let settings = Settings {
        source,
        gain: args.number("--gain")?.unwrap_or(d.gain),
        cutoff_hz: args.number("--cutoff-hz")?.unwrap_or(d.cutoff_hz),
        passes: args.whole("--passes", d.passes, 1, 200)?,
    };
    let found = run(entry, &cfg, settings)?;
    let mut out = output(args, "--out")?;
    if args.flag("--curve") {
        writeln!(out, "hz,factor").map_err(io)?;
        for (hz, factor) in &found.factor {
            writeln!(out, "{hz:.4},{factor:.5}").map_err(io)?;
        }
    } else {
        let u = if found.angle { "urad" } else { "um" };
        let columns: String = Source::ALL.iter().map(|s| format!(",{0}_rms_{u},{0}_peak_{u}", s.name())).collect();
        writeln!(out, "pass{columns}").map_err(io)?;
        for (i, p) in found.passes.iter().enumerate() {
            let cells: String = (0..3).map(|s| format!(",{:.5},{:.5}", 1e6 * p.rms[s], 1e6 * p.peak[s])).collect();
            writeln!(out, "{i}{cells}").map_err(io)?;
        }
    }
    out.flush().map_err(io)?;
    if args.option("--table").is_some() {
        let mut table = output(args, "--table")?;
        let axes = (entry.build)(&sim_components::catalog::resolve(entry, &cfg)?)?.axes().to_vec();
        let columns: String = axes.iter().map(|a| format!(",{}_{}", a.id, a.unit)).collect();
        writeln!(table, "time_s{columns}").map_err(io)?;
        for k in 0..found.table.axes.first().map_or(0, Vec::len) {
            let cells: String = found.table.axes.iter().map(|a| format!(",{:.9}", a[k])).collect();
            writeln!(table, "{:.6}{cells}", k as f64 * found.table.cycle).map_err(io)?;
        }
        table.flush().map_err(io)?;
    }
    let load = analysed(entry, &cfg, &found)?;
    let verdicts = sim_components::analysis::verdicts(&cfg, &load)?;
    found.sentences(&verdicts, tr).iter().for_each(|line| eprintln!("{line}"));
    verdicts.iter().for_each(|v| _ = judged(v.ok));
    Ok(())
}
