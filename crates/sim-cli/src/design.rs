//! From a task to a machine and to a better cycle: `design`, `why`, `order` and `place`.

use super::{
    Args, Failure, MOST, io, machine_and_config, no_resize, output, path_instead, price_list, read, search_supplies_of,
    write_file,
};
use sim_components::order::{Goal, Grid, best_order, best_place};
use sim_components::synthesis::{Design, Effort, Parts, design as find_design};
use sim_components::why::{self, Standing};
use sim_core::{Config, MachineEntry, Translations};
use sim_machines::{MACHINES, find};
use std::io::Write;
use std::sync::Mutex;

fn standing_columns(s: &Standing) -> String {
    let (check, used) = s.tightest.unwrap_or(("", 0.0));
    format!("{:.4},{:.3},{},{check},{used:.4}", s.duration, s.energy, if s.passes() { "ok" } else { "FAIL" })
}

/// `why <machine>`: what the cycle's time goes to and which single changes help (`why::answer`): in sentences on the error
/// stream, and every share and lever as a row.
pub(super) fn why(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let cfg = path_instead(args, entry, cfg)?;
    let answer = why::answer(entry, &cfg)?;
    let machine = (entry.build)(&cfg)?;
    let mut out = output(args, "--out")?;
    writeln!(out, "kind,what,segment,axis,from,to,seconds,cycle_s,energy_j,result,tightest_check,tightest_utilisation")
        .map_err(io)?;
    for s in &answer.shares {
        let axis = s.axis.map_or("", |a| machine.axes()[a].id);
        writeln!(out, "share,{},{},{axis},,,{:.4},,,,,", &s.cause.key()[4..], s.segment + 1, s.seconds).map_err(io)?;
    }
    writeln!(out, "base,,,,,,,{}", standing_columns(&answer.base)).map_err(io)?;
    for l in &answer.levers {
        let to = match &l.change {
            why::Change::Motor(article, ..) => article.to_string(),
            _ => format!("{:.6}", l.to),
        };
        writeln!(out, "lever,{},,,{:.6},{to},,{}", l.change.path(), l.from, standing_columns(&l.result)).map_err(io)?;
    }
    out.flush().map_err(io)?;
    answer.sentences(machine.axes(), 8, tr).iter().for_each(|line| eprintln!("{line}"));
    Ok(())
}

/// `--write FILE`: the config with what was found.
fn write_config(args: &Args, cfg: &Config) -> Result<(), Failure> {
    match args.option("--write") {
        Some(path) => write_file(path, cfg.to_text()?.as_bytes()),
        None => Ok(()),
    }
}

/// `order <machine>`: the cycle's jobs in the order with the shortest ways between them (`order::best_order`).
pub(super) fn order(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let found = best_order(entry, &cfg)?;
    let mut out = output(args, "--out")?;
    writeln!(out, "place,job").map_err(io)?;
    for (k, job) in found.order.iter().enumerate() {
        writeln!(out, "{},{}", k + 1, job + 1).map_err(io)?;
    }
    out.flush().map_err(io)?;
    eprintln!("{}", tr.tr_arg("cli-order-time", &format!("{:.4} s → {:.4} s", found.before, found.after)));
    eprintln!("{}", tr.tr(if found.proven { "cli-order-proven" } else { "cli-order-tried" }));
    write_config(args, &found.config)
}

/// `place <machine> --goal cycle|energy|reserve`: where in the working range the cycle's task runs best
/// (`order::best_place`): every place tried, for a map, and the best.
pub(super) fn place(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let goal = args.option("--goal").unwrap_or("cycle");
    let goal = Goal::parse(goal).ok_or_else(|| Failure("cli-error-bad-argument", format!("--goal {goal}")))?;
    let found = best_place(entry, &cfg, goal, Grid::default())?;
    let mut out = output(args, "--out")?;
    writeln!(
        out,
        "shift_x_m,shift_y_m,shift_z_m,turn_deg,refused,planned_s,rms_share,work_j,cycle_s,energy_j,result,tightest_check,tightest_utilisation,best"
    )
    .map_err(io)?;
    for (i, p) in found.places.iter().enumerate() {
        let screened = match &p.screen {
            Ok(s) => format!(",{:.4},{:.4},{:.3}", s.time, s.strain(), s.work),
            Err(key) => format!("{key},,,"),
        };
        let run = p.run.as_ref().map_or(",,,,".into(), standing_columns);
        let [x, y, z] = p.shift;
        writeln!(out, "{x:.4},{y:.4},{z:.4},{:.2},{screened},{run},{}", p.turn.to_degrees(), i == found.best)
            .map_err(io)?;
    }
    out.flush().map_err(io)?;
    let best = &found.places[found.best];
    let [x, y, z] = best.shift.map(|v| v * 1e3);
    eprintln!("{}", tr.tr_arg("cli-place-best", &format!("{x:.0}, {y:.0}, {z:.0} mm; {:.0}°", best.turn.to_degrees())));
    for (key, run) in [("cli-place-before", &found.places[0].run), ("cli-place-after", &best.run)] {
        if let Some(run) = run {
            eprintln!("{}", tr.tr_arg(key, &run.text(tr)));
        }
    }
    write_config(args, &found.config)
}

/// `design TASK.toml [--machines ID,ID,...]`: a machine for a task (`synthesis::design`): sizes, place, pace and motors
/// searched together, and the lightest or cheapest, the fastest and the most economical one named. Without `--machines`
/// those that have laws of size. `--write PREFIX` writes the three as configs, PREFIX-cheapest.toml and so on.
pub(super) fn design(args: &Args) -> Result<(), Failure> {
    let file = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let task = sim_components::task::Task::parse(&read(file)?)
        .map_err(|e| Failure("cli-error-bad-argument", format!("{file}: {e}")))?;
    no_resize(args)?;
    let mut entries: Vec<&'static MachineEntry> = match args.option("--machines") {
        Some(ids) => ids
            .split(',')
            .map(|id| find(id.trim()).ok_or(Failure("cli-error-unknown-machine", id.trim().to_string())))
            .collect::<Result<_, _>>()?,
        None if args.option("--machine-file").is_some() => Vec::new(),
        None => MACHINES.iter().copied().filter(|e| !e.design.is_empty()).collect(),
    };
    for path in args.options("--machine-file") {
        entries.push(
            sim_machines::load_file(std::path::Path::new(path))
                .map_err(|e| Failure(e.error.key(), format!("{path}: {}", e.error.detail())))?,
        );
    }
    let mut machines: Vec<(&'static MachineEntry, Config)> = Vec::new();
    for entry in entries {
        let mut cfg = entry.config();
        for assignment in args.options("--set") {
            sim_components::set_config_text(entry, &mut cfg, assignment)?;
        }
        search_supplies_of(args, &cfg)?;
        machines.push((entry, cfg));
    }
    let normal = if args.flag("--quick") { Effort::quick() } else { Effort::default() };
    let effort = Effort {
        sets: args.whole("--sets", normal.sets, 1, MOST)?,
        best: args.whole("--simulated", normal.best, 1, MOST)?,
        steps: args.whole("--steps", normal.steps, 0, MOST)?,
        seed: args.whole("--seed", 1, 0, MOST)? as u64,
        ..normal
    };
    let (prices, prefix) = (price_list(args)?, args.option("--series").unwrap_or(""));
    let parts = Parts {
        supplies: &|cfg: &Config| search_supplies_of(args, cfg).unwrap_or_default(),
        wanted: &|article: &str| article.starts_with(prefix),
        gearboxes: args.option("--gearboxes"),
        prices: prices.as_ref(),
    };
    let found = find_design(&task, &machines, &parts, effort, &Mutex::default())?;
    table(args, &found, &task)?;
    // The dimensions and the reasons are the machines' own words.
    let mut words = super::texts(args.option("--lang").unwrap_or("en"), MACHINES[0]);
    for (entry, _) in &machines {
        entry.i18n.iter().filter(|(l, _)| *l == args.option("--lang").unwrap_or("en")).for_each(|(_, t)| words.add(t));
    }
    let name = |id: &str| {
        machines.iter().find(|(e, _)| e.id == id).map_or(id.to_string(), |(e, _)| words.tr(e.key).to_string())
    };
    found.sentences(&name, &words).iter().for_each(|line| eprintln!("{line}"));
    if let (Some(proposals), Some(prefix)) = (found.proposals, args.option("--write")) {
        for (i, name) in proposals.iter().zip(["cheapest", "fastest", "economical"]) {
            write_file(&format!("{prefix}-{name}.toml"), found.all[*i].config.to_text()?.as_bytes())?;
        }
    }
    if found.proposals.is_none() {
        super::judged(false);
    }
    Ok(())
}

fn table(args: &Args, found: &Design, task: &sim_components::task::Task) -> Result<(), Failure> {
    let mut out = output(args, "--out")?;
    writeln!(
        out,
        "role,front,meets,machine,sizes,origin,turn_deg,pace,motor,gearbox,drive,supply,weight_kg,price,cycle_s,energy_j,result,tightest_check,tightest_utilisation,fails,fails_in_bands"
    )
    .map_err(io)?;
    let role = |i: usize| {
        let of = found.proposals.unwrap_or([usize::MAX; 3]);
        let names = [if found.priced { "cheapest" } else { "lightest" }, "fastest", "economical"];
        let named: Vec<&str> = of.iter().zip(names).filter(|(k, _)| **k == i).map(|(_, n)| n).collect();
        if named.is_empty() && found.near.contains(&i) { "near".to_string() } else { named.join(";") }
    };
    // The proposals, the front and the near ones first, then the rest as they were tried.
    let mut order: Vec<usize> = found.proposals.iter().flatten().copied().collect();
    order.extend(found.front.iter().chain(&found.near).copied());
    order.extend(0..found.all.len());
    let mut done = vec![false; found.all.len()];
    for i in order {
        if std::mem::replace(&mut done[i], true) {
            continue;
        }
        let p = &found.all[i];
        let sizes: Vec<String> = p.sizes.iter().map(|(key, v)| format!("{key}={v}")).collect();
        let origin: Vec<String> = p.placed.origin.iter().map(|v| format!("{v:.4}")).collect();
        writeln!(
            out,
            "{},{},{},{},{},{},{:.0},{:.3},{},{},{},{},{:.2},{},{},{},{}",
            role(i),
            found.front.contains(&i),
            p.meets(task),
            p.machine,
            sizes.join(";"),
            origin.join(";"),
            p.placed.turn.to_degrees(),
            p.pace,
            p.motor,
            p.gearbox,
            p.drive,
            p.supply,
            p.weight,
            p.price.map_or(String::new(), |v| format!("{v:.2}")),
            standing_columns(&p.standing),
            p.standing.fails.join(";"),
            p.bands.as_ref().map_or(String::new(), |b| b.join(";")),
        )
        .map_err(io)?;
    }
    out.flush().map_err(io)
}
