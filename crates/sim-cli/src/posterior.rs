//! `posterior`: what a recording says about uncertain values, as probabilities.

use super::{Args, Failure, io, load_trace, machine_and_config, output, trace_file};
use sim_components::posterior::{Settings, study};
use sim_core::Translations;
use std::io::Write;

/// Correlations of two values worth a line: from here on the recording mostly tells the two together.
const TOGETHER: f64 = 0.7;
/// Fewer independent draws than this and the ends of the ranges move with the seed.
const ENOUGH: f64 = 100.0;

/// `posterior <machine> --trace FILE [--map FILE] --parameter KEY[=LOW:HIGH]...`: the values' probabilities given the
/// recording (`sim_components::posterior`), a row each; with `--predict N` also the cycle's results over N of the kept
/// combinations. Without a range the one in `[bounds]` holds. `--draws FILE` writes every kept combination.
pub(super) fn posterior(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let bad = |s: &str| Failure("cli-error-bad-argument", s.to_string());
    let mut parameters = Vec::new();
    for spec in args.options("--parameter") {
        parameters.push(match spec.split_once('=') {
            Some((key, range)) => {
                let (low, high) = range.split_once(':').ok_or_else(|| bad(spec))?;
                let number = |v: &str| v.parse::<f64>().map_err(|_| bad(spec));
                (key.to_string(), number(low)?, number(high)?)
            }
            None => match cfg.f64s(&format!("bounds.{spec}")).as_deref() {
                Ok([low, high]) => (spec.to_string(), *low, *high),
                _ => return Err(Failure("cli-posterior-no-range", spec.to_string())),
            },
        });
    }
    if parameters.is_empty() {
        return Err(Failure("cli-error-missing-value", "--parameter".into()));
    }
    let machine = (entry.build)(&cfg)?;
    let trace = load_trace(args, trace_file(args)?, machine.motors(), tr)?.trace;
    let settings = Settings {
        walkers: args.whole("--walkers", (4 * parameters.len()).max(16), 4, 4096)?,
        steps: args.whole("--steps", 200, 8, 1_000_000)?,
        seed: args.whole("--seed", 1, 0, usize::MAX)? as u64,
    };
    let predict = args.whole("--predict", 0, 0, 100_000)?;
    let found = study(entry, &cfg, &trace, &parameters, settings)?;

    let mut out = output(args, "--out")?;
    writeln!(out, "kind,name,prior_low,prior_high,config,low_5,median,high_95,learned,holds").map_err(io)?;
    for r in &found.rows {
        writeln!(
            out,
            "parameter,{},{:e},{:e},{:e},{:.6e},{:.6e},{:.6e},{:.3},",
            r.parameter, r.prior.0, r.prior.1, r.config, r.low, r.median, r.high, r.learned
        )
        .map_err(io)?;
    }
    if predict > 0 {
        for p in found.predict(entry, &cfg, predict)? {
            let holds = p.holds.map_or(String::new(), |h| format!("{h:.3}"));
            writeln!(out, "result,{},,,,{:.6e},{:.6e},{:.6e},,{holds}", p.result, p.low, p.median, p.high)
                .map_err(io)?;
        }
    }
    out.flush().map_err(io)?;
    if args.option("--draws").is_some() {
        let mut out = output(args, "--draws")?;
        let names: Vec<&str> = found.rows.iter().map(|r| r.parameter.as_str()).collect();
        writeln!(out, "{}", names.join(",")).map_err(io)?;
        for d in found.draws() {
            writeln!(out, "{}", d.iter().map(|v| format!("{v:.9e}")).collect::<Vec<_>>().join(",")).map_err(io)?;
        }
        out.flush().map_err(io)?;
    }
    for (k, (rows, worth)) in found.channels.iter().enumerate() {
        eprintln!("{}", tr.tr_arg("cli-posterior-channel", &format!("{}: {rows} / {worth:.0}", k + 1)));
    }
    for a in 0..found.rows.len() {
        for b in a + 1..found.rows.len() {
            let r = found.correlation(a, b);
            if r.abs() >= TOGETHER {
                let pair = format!("{}, {}: {r:.2}", found.rows[a].parameter, found.rows[b].parameter);
                eprintln!("{}", tr.tr_arg("cli-posterior-together", &pair));
            }
        }
    }
    let worth = format!("{:.0} ({:.0} %)", found.effective, 100.0 * found.accepted);
    eprintln!("{}", tr.tr_arg("cli-posterior-draws", &worth));
    if found.effective < ENOUGH {
        eprintln!("{}", tr.tr("cli-posterior-few"));
    }
    Ok(())
}
