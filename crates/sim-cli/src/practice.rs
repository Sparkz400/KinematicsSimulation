//! What is needed to build and commission the machine: `tolerances`, `safety`, `stop`, `electrics`, `networks`, `accuracy`, `performance`,
//! `calibrate`, `measure` and `from-cad`; and what the machine bears: `coupled-margins`, `strength` and `full-physics`.

use super::{
    Args, Failure, io, judged, load_trace, machine_and_config, named_config, output, read, text_and_configs, write_file,
};
use sim_components::finding::Findings;
use sim_components::practice::{How, Study};
use sim_components::provenance::Provenance;
use sim_components::tolerances as fits;
use sim_components::trace::{Trace, TraceError};
use sim_components::{calibrate as calibration, measure as measuring, practice as commissioning, step};
use sim_core::{Config, MachineEntry, Translations};
use sim_machines::cad_machine::{Plan, joint_of};
use std::io::Write;
use std::path::Path;

/// The rows as CSV, the notes on the error stream, `--report FILE` as HTML or PDF, `--write FILE` the config; exit code 1
/// where a row fails.
fn tell(
    args: &Args,
    entry: &'static MachineEntry,
    found: &Findings,
    config: Option<&Config>,
    tr: &Translations,
) -> Result<(), Failure> {
    let mut out = output(args, "--out")?;
    out.write_all(found.csv().as_bytes()).and_then(|()| out.flush()).map_err(io)?;
    found.note_texts(tr).iter().for_each(|line| eprintln!("{line}"));
    if let Some(path) = args.option("--report") {
        let (_, text, _, named, cfg) = text_and_configs(args)?;
        let resolved = sim_components::catalog::resolve(entry, &cfg)?;
        let made = Provenance::of(entry, &text, &named, &resolved)?;
        let report = found.report(tr.tr(entry.key), Some(&made), tr);
        write_file(path, &report.file(path, args.option("--lang").unwrap_or("en"))?)?;
    }
    if let (Some(path), Some(config)) = (args.option("--write"), config) {
        // The parts named in the config stay named.
        let config = sim_components::catalog::with_found(entry, &named_config(args)?.1, config)?;
        write_file(path, config.to_text()?.as_bytes())?;
    }
    judged(found.passed());
    Ok(())
}

/// `tolerances <machine>`: how far the tool stands off by manufacture and assembly (`sim_components::tolerances`).
pub(super) fn tolerances(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let d = fits::Settings::default();
    let settings = fits::Settings {
        poses: args.whole("--poses", d.poses, 1, 1000)?,
        samples: args.whole("--samples", d.samples, 100, 100_000)?,
        seed: args.whole("--seed", 1, 0, 1_000_000_000)? as u64,
    };
    tell(args, entry, &fits::study(entry, &cfg, settings)?, None, tr)
}

/// `coupled-margins <machine>`: the stability of all motors' loops together at the cycle's poses (`sim_components::mimo`).
pub(super) fn coupled_margins(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    tell(args, entry, &sim_components::mimo::study(entry, &cfg)?, None, tr)
}

/// `strength <machine>`: struts, welds, bolts and the stand on the cycle's forces (`sim_components::strength`).
pub(super) fn strength(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    tell(args, entry, &sim_components::strength::study(entry, &cfg)?, None, tr)
}

/// `full-physics <machine>`: the cycle with every physical effect on against the config (`sim_components::full_physics`).
pub(super) fn full_physics(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, text, _, named, cfg) = text_and_configs(args)?;
    tell(args, entry, &with_full_physics(entry, &text, &named, &cfg)?, None, tr)
}

pub(super) fn with_full_physics(
    entry: &MachineEntry,
    text: &str,
    named: &Config,
    cfg: &Config,
) -> Result<Findings, Failure> {
    let made = Provenance::of(entry, text, named, &sim_components::catalog::resolve(entry, cfg)?)?;
    let assumed: Vec<&str> = made.assumed.iter().map(|(key, ..)| key.as_str()).collect();
    Ok(sim_components::full_physics::study(entry, cfg, &assumed)?)
}

/// `safety`, `stop --worst`, `electrics`, `networks`, `accuracy --bands` and `performance <machine>`: one study of the machine as it is
/// configured (`sim_components::practice::study`). `--points N` moments to stop at, `--nominal` without the worst case,
/// `--bands` with the lowest and highest value of each row over `--samples N` (20) runs, from `--seed N`.
pub(super) fn study(args: &Args, what: Study, tr: &Translations) -> Result<(), Failure> {
    let ((entry, named), (_, cfg)) = (named_config(args)?, machine_and_config(args)?);
    if !args.flag("--bands")
        && let Some(option) = ["--samples", "--seed"].into_iter().find(|o| args.option(o).is_some())
    {
        return Err(Failure("cli-error-bad-argument", option.into()));
    }
    let how = How {
        stops: args.whole("--points", 20, 0, 10_000)?,
        worst: !args.flag("--nominal"),
        samples: if args.flag("--bands") { args.whole("--samples", 20, 1, 100_000)? } else { 0 },
        seed: args.whole("--seed", 1, 0, super::MOST)? as u64,
    };
    let cfg = super::path_instead(args, entry, cfg)?;
    tell(args, entry, &commissioning::study(entry, &named, &cfg, what, how)?, None, tr)
}

/// `calibrate <machine>`: `--plan N` poses to measure as a table, or with `--poses FILE` the arms' lengths and the motors'
/// zeros from the filled one (`sim_components::calibrate`).
pub(super) fn calibrate(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let Some(path) = args.option("--poses") else {
        if args.option("--plan").is_none() {
            return Err(Failure("cli-error-missing-value", "--plan | --poses".into()));
        }
        let table = calibration::plan(entry, &cfg, args.whole("--plan", 40, 5, 10_000)?)?;
        let mut out = output(args, "--out")?;
        return out.write_all(table.as_bytes()).and_then(|()| out.flush()).map_err(io);
    };
    let poses = calibration::parse(entry, &cfg, &read(path)?)?;
    let done = calibration::fit(entry, &cfg, &poses, args.flag("--known-frame"))?;
    tell(args, entry, &done.findings, Some(&done.config), tr)
}

/// `measure <machine>`: `--plan DIR` the runs to record (`sim_components::measure::plan`), or with `--trace FILE` and
/// `--check FILE` (as often as there are recordings) how exact the model is, before and after it is matched.
pub(super) fn measure(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let machine = (entry.build)(&cfg)?;
    if let Some(folder) = args.option("--plan") {
        let runs = measuring::plan(entry, &cfg)?;
        sim_core::files::create_dir_all(folder).map_err(|e| Failure("cli-error-io", format!("{folder}: {e}")))?;
        for (name, bytes) in measuring::files(machine.as_ref(), &runs, tr) {
            write_file(&Path::new(folder).join(name).to_string_lossy(), &bytes)?;
        }
        eprintln!("{}", tr.tr_arg("cli-measure-planned", folder));
        return Ok(());
    }
    let motors = machine.motors().to_vec();
    let path = args.option("--trace").ok_or(Failure("cli-error-missing-value", "--plan | --trace".into()))?;
    let fit = load_trace(args, path, &motors, tr)?.trace;
    let checks: Vec<(String, Trace)> = args
        .options("--check")
        .into_iter()
        .map(|file| Ok((measuring::name_of(file), load_trace(args, file, &motors, tr)?.trace)))
        .collect::<Result<_, Failure>>()?;
    let matched = measuring::evaluate(entry, &cfg, &fit, &checks).map_err(|e: TraceError| Failure(e.key, e.detail))?;
    tell(args, entry, &matched.findings, Some(&matched.config), tr)
}

/// `from-cad FILE.step`: without a plan its solids, and with `--faces` the axes to choose joints from; with `--plan FILE`
/// (`sim_machines::cad_machine`) the machine file `--out` and the meshes of its links beside it.
pub(super) fn from_cad(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let path = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let bytes = sim_core::files::read(path).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))?;
    let model = step::read(&bytes, step::TOLERANCE_M).map_err(|e| Failure(e.key, format!("{path} {}", e.detail)))?;
    model.skipped.iter().for_each(|(key, what)| eprintln!("{}: {what}", tr.tr(key)));
    if let Some(tol) = args.number("--connections-m")? {
        use sim_machines::cad_machine::mates::{Kind, assembly};
        if args.flag("--faces") || args.option("--plan").is_some() || args.option("--mates-m").is_some() {
            return Err(Failure("cli-error-conflict", "--connections-m / --mates-m / --faces / --plan".into()));
        }
        if !tol.is_finite() || tol <= 0. {
            return Err(Failure("cli-error-bad-argument", "--connections-m".into()));
        }
        let (_, graph) = assembly(&model, tol);
        let mut out = output(args, "--out")?;
        writeln!(
            out,
            "component,solid_a,solid_b,path_a,path_b,plane_a,plane_b,cylinder_a,cylinder_b,surface_pairs,candidate"
        )
        .map_err(io)?;
        let name = |s: usize| {
            let p = &model.solids[s];
            super::project::field(&p.path.iter().chain([&p.name]).cloned().collect::<Vec<_>>().join("/"))
        };
        let mut used = vec![false; model.solids.len()];
        for e in &graph.edges {
            let [a, b] = e.solids;
            used[a] = true;
            used[b] = true;
            let ids = |faces: Option<[usize; 2]>| faces.map_or_else(|| ",".into(), |[i, j]| format!("{i},{j}"));
            let kind = match e.kind {
                Kind::Coaxial => "coaxial",
                Kind::Shoulder => "axial_stop",
                Kind::Plane => "plane",
                Kind::Interference => "interference",
            };
            writeln!(
                out,
                "{},{a},{b},{},{},{},{},{},{kind}",
                graph.component[a],
                name(a),
                name(b),
                ids(e.planes),
                ids(e.cylinders),
                e.evidence
            )
            .map_err(io)?;
        }
        for (i, _) in used.iter().enumerate().filter(|(_, u)| !**u) {
            writeln!(out, "{i},{i},,{},,,,,,0,unconnected", name(i)).map_err(io)?;
        }
        out.flush().map_err(io)?;
        if graph.truncated {
            return Err(Failure("cli-error-mates-limit", String::new()));
        }
        return Ok(());
    }
    if let Some(tol) = args.number("--mates-m")? {
        if args.flag("--faces") || args.option("--plan").is_some() {
            return Err(Failure("cli-error-conflict", "--mates-m / --faces / --plan".into()));
        }
        if !tol.is_finite() || tol <= 0. {
            return Err(Failure("cli-error-bad-argument", "--mates-m".into()));
        }
        let matches = sim_machines::cad_machine::mates::find(&model, tol);
        let mut out = output(args, "--out")?;
        writeln!(
            out,
            "shaft,shaft_path,shaft_face,bore,bore_path,bore_face,radial_clearance_m,overlap_m,offset_m,tilt_rad,status"
        )
        .map_err(io)?;
        let name = |i: usize| {
            let solid = &model.solids[i];
            let path = solid.path.iter().chain([&solid.name]).cloned().collect::<Vec<_>>().join("/");
            super::project::field(&path)
        };
        for m in &matches.pairs {
            let ((s, f), (b, g)) = (m.shaft, m.bore);
            writeln!(
                out,
                "{s},{},{f},{b},{},{g},{},{},{},{},candidate",
                name(s),
                name(b),
                m.radial_clearance,
                m.overlap,
                m.offset,
                m.tilt
            )
            .map_err(io)?;
        }
        out.flush().map_err(io)?;
        if matches.truncated {
            return Err(Failure("cli-error-mates-limit", String::new()));
        }
        return Ok(());
    }
    let Some(plan) = args.option("--plan") else {
        let mut out = output(args, "--out")?;
        let quoted = |name: &str| format!("\"{}\"", name.replace('"', "\"\""));
        if args.flag("--faces") {
            writeln!(out, "solid,name,face,moves,x_m,y_m,z_m,axis_x,axis_y,axis_z").map_err(io)?;
            for (s, solid) in model.solids.iter().enumerate() {
                for (f, joint) in solid.faces.iter().enumerate().filter_map(|(f, face)| Some((f, joint_of(face, "")?)))
                {
                    let ([x, y, z], [a, b, c]) = (joint.origin, joint.axis);
                    let moves = if joint.slides { "slides" } else { "turns" };
                    writeln!(out, "{s},{},{f},{moves},{x:.6},{y:.6},{z:.6},{a:.6},{b:.6},{c:.6}", quoted(&solid.name))
                        .map_err(io)?;
                }
            }
        } else {
            writeln!(out, "solid,name,volume_m3,com_x_m,com_y_m,com_z_m,closed").map_err(io)?;
            for (s, solid) in model.solids.iter().enumerate() {
                let [x, y, z] = solid.com;
                let (name, volume) = (quoted(&solid.name), solid.volume);
                writeln!(out, "{s},{name},{volume:.6e},{x:.6},{y:.6},{z:.6},{}", solid.closed).map_err(io)?;
            }
        }
        return out.flush().map_err(io);
    };
    let plan = Plan::parse(&read(plan)?)?;
    let target = args.option("--out").ok_or(Failure("cli-error-missing-value", "--out".into()))?;
    if Path::new(target).extension().is_none_or(|e| e != "toml") {
        return Err(Failure("cli-error-ending", format!("--out {target} (.toml)")));
    }
    let id = Path::new(target).file_stem().and_then(|s| s.to_str()).unwrap_or("machine");
    let built = plan.build(&model, id)?;
    built.save(Path::new(target)).map_err(|e| Failure("cli-error-io", e))?;
    for (k, body) in built.chain.bodies.iter().enumerate() {
        eprintln!("{} {}: {:.3} kg", k + 1, body.name, body.inertial.mass);
    }
    Ok(())
}
