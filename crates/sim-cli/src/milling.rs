//! `milling`: what a cut takes from the spindle, and the depth from which it chatters.

use super::{Args, Failure, io, judged, machine_and_config, output, read};
use sim_components::milling::{Tip, machine_tip, study};
use sim_core::Translations;
use std::io::Write;
use std::path::Path;

/// `milling [machine] --study FILE`: the study's cut (`sim_components::milling`), a row per result; `--along` and `--across`
/// add how that axis of the machine gives way. A tip's response in a file is looked for beside the study.
pub(super) fn milling(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let path = args.option("--study").ok_or(Failure("cli-error-missing-value", "--study".into()))?;
    let beside = |name: &str| {
        let file = sim_machines::beside(Path::new(path).parent().unwrap_or(Path::new("")), name)?;
        read(&file.to_string_lossy()).map_err(|_| file.display().to_string())
    };
    let mut study = study(&read(path)?, beside).map_err(|why| Failure("cli-error-milling", why))?;
    let axes = [args.option("--along"), args.option("--across")];
    if axes.iter().any(Option::is_some) {
        let (entry, cfg) = machine_and_config(args)?;
        for (tip, axis) in study.cut.tip.iter_mut().zip(axes) {
            let Some(axis) = axis else { continue };
            // Where the tip was measured, or from 1 Hz to three times its highest mode, 200 to a decade.
            let hz: Vec<f64> = if tip.table.is_empty() {
                let top = 3.0 * tip.modes.iter().map(|m| m.hz).fold(1000.0 / 3.0, f64::max);
                let n = (200.0 * top.log10()).ceil() as i32;
                (0..=n).map(|i| top.powf(f64::from(i) / f64::from(n))).collect()
            } else {
                tip.table.iter().map(|(f, _)| *f).collect()
            };
            let own = Tip { modes: Vec::new(), table: std::mem::take(&mut tip.table) };
            tip.table = machine_tip(entry, &cfg, axis, &hz)?;
            for (at, (_, more)) in tip.table.iter_mut().zip(&own.table) {
                at.1 = [at.1[0] + more[0], at.1[1] + more[1]];
            }
        }
    } else if args.positional(1).is_some() || args.option("--machine-file").is_some() {
        return Err(Failure("cli-error-missing-value", "--along".into()));
    }
    let cut = &study.cut;
    if cut.tip.iter().all(|t| t.modes.is_empty() && t.table.is_empty()) {
        return Err(Failure("cli-error-milling", "tip.x".into()));
    }
    let load = cut.load();
    let limit = cut.limit();
    let limits = cut.limits(&study.speeds);
    // Up to four times the averaged limit; without one, a tool's diameter.
    let most = limit.map_or(cut.diameter, |l| 4.0 * l.depth);
    let in_time = cut.limit_in_time(most);

    let mut out = output(args, "--out")?;
    writeln!(out, "quantity,value,limit,unit,result").map_err(io)?;
    let mut row = |name: &str, value: f64, limit: Option<f64>, unit: &str| {
        let result = limit.map_or("", |l| judged(value <= l));
        let limit = limit.map_or(String::new(), |l| format!("{l:.4}"));
        writeln!(out, "{name},{value:.4},{limit},{unit},{result}").map_err(io)
    };
    row("mean_force_along", load.mean_force[0], None, "N")?;
    row("mean_force_across", load.mean_force[1], None, "N")?;
    row("peak_force", load.peak_force, None, "N")?;
    row("mean_torque", load.mean_torque, None, "N m")?;
    row("peak_torque", load.peak_torque, study.torque, "N m")?;
    row("power", load.power, study.power, "W")?;
    row("removal", load.removal * 6e7, None, "cm3/min")?;
    let by_mean = limit.map(|l| l.depth);
    if let Some(l) = by_mean {
        row("depth", cut.depth * 1e3, Some(l * 1e3), "mm")?;
    }
    if let Some(l) = in_time {
        row("depth_in_time", cut.depth * 1e3, Some(l * 1e3), "mm")?;
    }
    // The chart's speed that takes off the most at its own limit.
    let best = study.speeds.iter().zip(&limits).filter_map(|(rpm, l)| Some((rpm, (*l)?.depth)));
    if let Some((rpm, depth)) = best.max_by(|a, b| (a.0 * a.1).total_cmp(&(b.0 * b.1))) {
        row("best_speed", *rpm, None, "rpm")?;
        row("depth_limit_there", depth * 1e3, None, "mm")?;
    }
    out.flush().map_err(io)?;
    drop(out);
    if args.option("--chart").is_some() {
        if study.speeds.is_empty() {
            return Err(Failure("cli-error-milling", "chart".into()));
        }
        let mut out = output(args, "--chart")?;
        writeln!(out, "speed_rpm,limit_mm,chatter_hz,limit_in_time_mm").map_err(io)?;
        for (rpm, l) in study.speeds.iter().zip(&limits) {
            let most = l.map_or(cut.diameter, |l| 4.0 * l.depth);
            let at_speed = sim_components::milling::Cut { rpm: *rpm, ..cut.clone() };
            let in_time = at_speed.limit_in_time(most).map_or(String::new(), |d| format!("{:.4}", d * 1e3));
            let (depth, hz) =
                l.map_or(Default::default(), |l| (format!("{:.4}", l.depth * 1e3), format!("{:.1}", l.hz)));
            writeln!(out, "{rpm},{depth},{hz},{in_time}").map_err(io)?;
        }
        out.flush().map_err(io)?;
    }
    if let Some(l) = limit.filter(|l| cut.depth > l.depth) {
        eprintln!("{}", tr.tr_arg("cli-milling-chatter", &format!("{:.0} Hz", l.hz)));
    }
    if in_time.is_none() && (cut.exit - cut.entry) * (cut.teeth as f64) < std::f64::consts::TAU {
        eprintln!("{}", tr.tr("cli-milling-narrow"));
    }
    Ok(())
}
