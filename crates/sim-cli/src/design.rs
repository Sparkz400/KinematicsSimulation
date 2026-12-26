//! From a task to a machine and to a better cycle: `design`, `why`, `order` and `place`; and what the machine stands on,
//! `stand`.

use super::{
    Args, Failure, MOST, io, machine_and_config, no_resize, output, path_instead, price_list, read, read_as,
    search_supplies_of, write_file,
};
use sim_components::order::{Goal, Grid, best_order, best_place};
use sim_components::synthesis::{Design, Effort, Parts, design as find_design};
use sim_components::why::{self, Standing};
use sim_core::upgrade::Kind;
use sim_core::{Config, MachineEntry, Translations};
use sim_machines::{MACHINES, find};
use std::io::Write;

fn standing_columns(s: &Standing) -> String {
    let (check, used) = s.tightest.unwrap_or(("", 0.0));
    format!(
        "{:.4},{:.3},{},{check},{used:.4}",
        s.duration,
        s.energy,
        if s.passes() {
            "ok"
        } else if s.rows.is_empty() && !s.tripped {
            "open"
        } else {
            "FAIL"
        }
    )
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
    if args.option("--responses").is_some() {
        let mut audit = output(args, "--responses")?;
        writeln!(audit,"check,motor,unit,rank,change,from,to,value,limit,utilisation,new_value,new_limit,new_utilisation,limit_changed,check_ok,cycle_ok").map_err(io)?;
        for v in answer.base.rows.iter().filter(|v| !v.ok) {
            let motor = v.motor.map_or("", |k| machine.motors()[k].id);
            let unit = super::project::field(&sim_components::marks::unit(&*machine, v));
            let usage = sim_components::analysis::utilisation;
            for (i, (l, a)) in answer.responses(v).iter().enumerate() {
                let to = match &l.change {
                    why::Change::Motor(article, ..) => article.to_string(),
                    _ => l.to.to_string(),
                };
                writeln!(
                    audit,
                    "{},{motor},{unit},{},{},{},{to},{},{},{},{},{},{},{},{},{}",
                    v.check,
                    i + 1,
                    l.change.path(),
                    l.from,
                    v.value,
                    v.limit,
                    usage(v),
                    a.value,
                    a.limit,
                    usage(a),
                    v.limit != a.limit,
                    a.ok,
                    l.result.passes()
                )
                .map_err(io)?;
            }
        }
        audit.flush().map_err(io)?;
    }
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

/// `text` as three lengths in m split by `by`.
fn three(option: &str, text: &str, by: char) -> Result<[f64; 3], Failure> {
    let values: Option<Vec<f64>> = text.split(by).map(|v| v.trim().parse().ok()).collect();
    values.and_then(|v| v.try_into().ok()).ok_or_else(|| Failure("cli-error-bad-argument", format!("{option} {text}")))
}

/// `stand <machine>`: the members of the machine's stand (`[stand]`) with their stress at rest, and its frequencies. With
/// `--table LxWxH --profile NAME [--at X,Y,Z]` on a table made for it (`stand::Table`), with `--choose stand|beam` every
/// profile of the catalogue in its place.
pub(super) fn stand(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::stand::{Stand, Table, beam_choices, own_frequencies, stand_choices};
    let (entry, mut cfg) = machine_and_config(args)?;
    if let Some(size) = args.option("--table") {
        let profile = args.option("--profile").ok_or(Failure("cli-error-bad-argument", "--profile".into()))?;
        let top = match args.option("--at") {
            Some(at) => three("--at", at, ',')?,
            None => Table::place((entry.build)(&cfg)?.as_ref()),
        };
        cfg = Table { size: three("--table", size, 'x')?, top, profile: profile.into() }.under(entry, &cfg)?;
    }
    write_config(args, &cfg)?;
    let mut out = output(args, "--out")?;
    match args.option("--choose") {
        Some(what @ ("stand" | "beam")) => {
            let found = if what == "stand" { stand_choices(entry, &cfg)? } else { beam_choices(entry, &cfg)? };
            writeln!(out, "profile,weight_kg,first_mode_hz,deflection_m,stress_pa,result").map_err(io)?;
            for c in &found {
                let hz = c.hz.map_or(String::new(), |v| format!("{v:.3}"));
                let deflection = c.deflection.map_or(String::new(), |v| format!("{v:.4e}"));
                let result = if c.ok { "ok" } else { "FAIL" };
                writeln!(out, "{},{:.3},{hz},{deflection},{:.4e},{result}", c.name, c.weight, c.stress).map_err(io)?;
            }
            out.flush().map_err(io)?;
            let limits = match what {
                "stand" => ["ratings.stand_min_frequency_hz", "ratings.stand_max_stress_pa"],
                _ => ["ratings.beam_max_deflection_m", "ratings.beam_max_stress_pa"],
            };
            if limits.iter().all(|key| cfg.get(key).is_err()) {
                eprintln!("{}", tr.tr_arg("cli-stand-no-limits", &limits.join(", ")));
                return Ok(());
            }
            match found.iter().find(|c| c.ok) {
                Some(c) => {
                    eprintln!("{}", tr.tr_arg("cli-stand-lightest", &format!("{} ({:.1} kg)", c.name, c.weight)))
                }
                None => eprintln!("{}", tr.tr("cli-stand-none")),
            }
            return Ok(());
        }
        Some(other) => return Err(Failure("cli-error-bad-argument", format!("--choose {other}"))),
        None => {}
    }
    let g = [0.0, 0.0, -sim_components::beam::G];
    let stand = Stand::of(&cfg, g)?.ok_or(sim_core::ConfigError::Missing("stand.member".into()))?;
    writeln!(out, "member,section,length_m,weight_kg,stress_at_rest_pa").map_err(io)?;
    for (((section, length), name), stress) in stand.members.iter().zip(&stand.names).zip(stand.stresses(&[0.0; 6])) {
        writeln!(out, "{name},{},{length:.4},{:.3},{stress:.4e}", section.name, section.mass_per_m * length)
            .map_err(io)?;
    }
    out.flush().map_err(io)?;
    let hz: Vec<String> = own_frequencies(&cfg, 6)?.iter().map(|f| format!("{f:.1}")).collect();
    eprintln!("{}", tr.tr_arg("cli-stand-weight", &format!("{:.1} kg", stand.weight)));
    eprintln!("{}", tr.tr_arg("cli-stand-modes", &format!("{} Hz", hz.join(", "))));
    if cfg.get("stand.joint_stiffness_nm_rad").is_err() {
        eprintln!("{}", tr.tr("cli-stand-stiff-corners"));
    }
    Ok(())
}

/// `design TASK.toml [--machines ID,ID,...]`: a machine for a task (`synthesis::design`): sizes, place, pace and motors
/// searched together, and the lightest or cheapest, the fastest and the most economical one named. Without `--machines`
/// those that have laws of size. `--write PREFIX` writes the three as configs, PREFIX-cheapest.toml and so on.
pub(super) fn design(args: &Args) -> Result<(), Failure> {
    let file = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let task = sim_components::task::Task::parse(&read_as(Kind::Task, file)?)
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
    let found = find_design(&task, &machines, &parts, effort, &|_| {})?;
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

/// `capability <machine> [--pose V1,V2,...]`: what the motors can do at the tool there (`ability::body`), by default at
/// the start pose: per quantity how far along x, y and z, the least and the most in any direction; and in words how
/// the ways compare.
pub(super) fn capability(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::ability::{Quantity, body, limits, words};
    let (entry, cfg) = machine_and_config(args)?;
    let sim = sim_components::Sim::new(entry, &cfg)?;
    let pose = match args.option("--pose") {
        Some(text) => {
            let values: Option<Vec<f64>> = text.split(',').map(|v| v.trim().parse().ok()).collect();
            values
                .filter(|v| v.len() == sim.machine.axes().len() && v.iter().all(|v: &f64| v.is_finite()))
                .ok_or_else(|| Failure("cli-error-bad-argument", format!("--pose {text}")))?
        }
        None => cfg.f64s("start.pose")?,
    };
    let limits = limits(&sim);
    let mut out = output(args, "--out")?;
    writeln!(out, "quantity,unit,x,y,z,least,most").map_err(io)?;
    let mut any = false;
    for quantity in Quantity::ALL {
        let Some(b) = body(&*sim.machine, &pose, &limits, quantity) else { continue };
        any = true;
        let [x, y, z] = b.along;
        let name = quantity.key().trim_start_matches("ability-");
        writeln!(out, "{name},{},{x:.6},{y:.6},{z:.6},{:.6},{:.6}", quantity.unit(), b.least, b.most).map_err(io)?;
        words(tr, quantity, &b).iter().for_each(|line| eprintln!("{line}"));
    }
    if !any {
        eprintln!("{}", tr.tr("ability-none"));
    }
    out.flush().map_err(io)
}

/// `urdf FILE [--out FILE]`: the arm of a URDF file as a machine file, joint by joint
/// (`sim_machines::urdf_as_machine_file`).
pub(super) fn urdf(args: &Args) -> Result<(), Failure> {
    let path = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let stem = std::path::Path::new(path).file_stem().and_then(|s| s.to_str()).unwrap_or("arm");
    let text = sim_machines::urdf_as_machine_file(&read(path)?, stem)?;
    let mut out = output(args, "--out")?;
    out.write_all(text.as_bytes()).map_err(io)?;
    out.flush().map_err(io)
}
