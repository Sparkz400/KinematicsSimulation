//! Batch front end: runs the core as fast as the CPU allows and writes CSV.
//! Every message comes from the translation files; see `cli-help-*` there for the commands.

use sim_components::analysis::{
    SWEEP_POINTS, analyse_cycle_with, analyse_trajectory_with, bandwidth, closed_loop_response,
    default_sweep_amplitude, frequency_sweep, log_spaced, step_response,
};
use sim_components::identify::{BELT_STIFFNESS_KEY, fit_joints, fit_move_stiffness, fit_rigid, fit_sweep, parse_sweep};
use sim_components::import::{Imported, Mapping, decode, import};
use sim_components::motor_fit::{
    Estimate, Identified, TwoMass, frequency_response, ringing, two_mass, two_mass_from_ringing,
};
use sim_components::practice::Study;
use sim_components::shapes;
use sim_components::trace::{Trace, TraceError, differences, overlay_csv};
use sim_components::{Command, Sim};
use sim_core::config::nearest;
use sim_core::upgrade::Kind;
use sim_core::{Bound, Config, ConfigError, ConfigHint, MachineEntry, Translations};
use sim_machines::{LANGUAGES, MACHINES, find, translations};
use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};

mod bundle;
mod design;
mod evidence;
mod export;
mod help;
mod line;
mod milling;
mod posterior;
mod practice;
mod precision;
mod project;
mod report;

static I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

/// A failure as a translation key and its argument.
struct Failure(&'static str, String);

impl From<ConfigError> for Failure {
    fn from(e: ConfigError) -> Self {
        if let ConfigError::Bounded(bound, path) = &e {
            *BOUNDED.lock().unwrap_or_else(|p| p.into_inner()) = Some((*bound, path.clone()));
        }
        Failure(e.key(), e.detail().into())
    }
}

/// The limit and path of the last value a shared reader refused, wherever it was read (the machine, the analyses, the
/// verdicts), for `config_help`: a `Failure` carries key and path only.
static BOUNDED: std::sync::Mutex<Option<(Bound, String)>> = std::sync::Mutex::new(None);

impl From<TraceError> for Failure {
    fn from(e: TraceError) -> Self {
        Failure(e.key, e.detail)
    }
}

fn texts(lang: &str, entry: &MachineEntry) -> Translations {
    let mut tr = sim_fmi::texts(lang, entry);
    I18N.iter().filter(|(l, _)| *l == lang).for_each(|(_, text)| tr.add(text));
    tr
}

/// Command-line arguments: positional words, and `--name value` options that may repeat.
struct Args(Vec<String>);

/// Options every command takes, each with a value.
const COMMON: [&str; 34] = [
    "--machine-file",
    "--config",
    "--catalog",
    "--catalog-extra",
    "--motor",
    "--supply",
    "--gearbox",
    "--drive",
    "--belt",
    "--axis",
    "--beam",
    "--coupling",
    "--brake",
    "--pinion",
    "--rack",
    "--valve",
    "--cup",
    "--ejector",
    "--bearing",
    "--chain",
    "--scale",
    "--cable-chain",
    "--buffer",
    "--screw-bearing",
    "--rope",
    "--pulley",
    "--safety-device",
    "--safety-relay",
    "--set",
    "--resize",
    "--fault",
    "--frame",
    "--out",
    "--lang",
];
/// Options without a value.
const FLAGS: [&str; 23] = [
    "--campaign",
    "--onset",
    "--gear-envelope",
    "--faces",
    "--known-frame",
    "--curve",
    "--cycle",
    "--time-optimal",
    "--bands",
    "--all-poses",
    "--numerics",
    "--missing",
    "--worst",
    "--explain",
    "--axes",
    "--full-physics",
    "--nominal",
    "--stiffness",
    "--shapes",
    "--no-notch",
    "--quick",
    "--size",
    "--help",
];
/// The largest count any option takes: far more than a run could use, and exact as an f64.
const MOST: usize = 1_000_000_000;
/// The parts of `[parts]` and the option that names each.
const PART_OPTIONS: [(&str, &str); 24] = [
    ("motor", "--motor"),
    ("motor_supply", "--supply"),
    ("gearbox", "--gearbox"),
    ("drive", "--drive"),
    ("belt", "--belt"),
    ("axis", "--axis"),
    ("beam", "--beam"),
    ("coupling", "--coupling"),
    ("brake", "--brake"),
    ("pinion", "--pinion"),
    ("rack", "--rack"),
    ("valve", "--valve"),
    ("cup", "--cup"),
    ("ejector", "--ejector"),
    ("bearing", "--bearing"),
    ("chain", "--chain"),
    ("scale", "--scale"),
    ("cable_chain", "--cable-chain"),
    ("buffer", "--buffer"),
    ("screw_bearing", "--screw-bearing"),
    ("rope", "--rope"),
    ("pulley", "--pulley"),
    ("safety_device", "--safety-device"),
    ("safety_relay", "--safety-relay"),
];
/// The commands whose word is a file or folder and not a machine.
const TAKES_FILE: [&str; 9] =
    ["cell", "check-dataset", "compare-kinematics", "design", "from-cad", "line", "rerun", "upgrade", "urdf"];
/// The ways to say what the machine should do: one at most.
const MOTIONS: [&str; 4] = ["--cycle", "--move", "--trajectory", "--path"];

/// `--fault PART:KIND[:SEVERITY[:START_S]]` (severity 1 and start 0 where left out), as the one `--set fault=[...]` that
/// says the same (`[[fault]]` of the config), and `--frame` likewise: the words with those pairs taken out and the `--set`
/// last, and the first such word that does not read, if any.
///
/// `--name=value` is the two words `--name value`.
fn expand_words(words: Vec<String>) -> (Vec<String>, Option<String>) {
    let (mut rest, mut faults, mut bad) = (Vec::new(), Vec::new(), None);
    let mut words = words.into_iter().flat_map(|word| match word.split_once('=') {
        Some((name, value)) if name.starts_with("--") => vec![name.to_string(), value.to_string()],
        _ => vec![word],
    });
    while let Some(word) = words.next() {
        if word != "--fault" {
            rest.push(word);
            continue;
        }
        let Some(value) = words.next() else {
            rest.push(word);
            continue;
        };
        match sim_components::inject::Spec::parse(&value) {
            Some(sim_components::inject::Spec { part, kind, severity, start_s }) => {
                let start = start_s.unwrap_or(0.0);
                faults.push(format!(
                    "{{ part = \"{part}\", kind = \"{kind}\", severity = {severity:?}, start_s = {start:?} }}"
                ));
            }
            None => {
                bad.get_or_insert(format!("--fault {value}"));
            }
        }
    }
    // `--frame X,Y,Z[,RX,RY,RZ]`: where the workpiece of `--path` lies, as the two config values that say the same.
    while let Some(at) = rest.iter().position(|word| word == "--frame").filter(|at| at + 1 < rest.len()) {
        let value = rest.drain(at..at + 2).next_back().unwrap_or_default();
        let numbers: Option<Vec<f64>> =
            value.split(',').map(|v| v.trim().parse().ok().filter(|v: &f64| v.is_finite())).collect();
        match numbers {
            Some(n) if n.len() == 3 || n.len() == 6 => {
                rest.extend(["--set".to_string(), format!("program.frame_origin_m={:?}", &n[..3])]);
                if n.len() == 6 {
                    rest.extend(["--set".to_string(), format!("program.frame_turn_rad={:?}", &n[3..])]);
                }
            }
            _ => {
                bad.get_or_insert(format!("--frame {value}"));
            }
        }
    }
    if !faults.is_empty() {
        rest.extend(["--set".to_string(), format!("fault=[{}]", faults.join(", "))]);
    }
    (rest, bad)
}

impl Args {
    /// Refuses what would otherwise be ignored without a word: an option the command does not know (a
    /// misspelt one), an option without its value, and two motions at once. `known` are the command's own
    /// options beside the common ones.
    fn check(&self, known: &[&str]) -> Result<(), Failure> {
        let mut words = self.0.iter().map(String::as_str).peekable();
        while let Some(word) = words.next() {
            if !word.starts_with("--") {
                continue;
            }
            if !COMMON.contains(&word) && !known.contains(&word) {
                return Err(Failure("cli-error-unknown-option", word.into()));
            }
            if !self.is_flag(word) && words.next_if(|value| !value.starts_with("--")).is_none() {
                return Err(Failure("cli-error-missing-value", word.into()));
            }
        }
        let motions: Vec<&str> = MOTIONS.into_iter().filter(|motion| self.flag(motion)).collect();
        if motions.len() > 1 {
            return Err(Failure("cli-error-conflict", motions.join(" ")));
        }
        match self.option("--lang") {
            Some(lang) if !LANGUAGES.contains(&lang) => {
                Err(Failure("cli-error-bad-argument", format!("--lang {lang}")))
            }
            _ => Ok(()),
        }
    }

    /// Whether an option stands without a value: those of `FLAGS`, but `--size` of `line` alone (a step's size is a number).
    fn is_flag(&self, option: &str) -> bool {
        let line = || self.0.iter().find(|w| help::COMMANDS.contains(&w.as_str())).is_some_and(|w| w == "line");
        FLAGS.contains(&option) && (option != "--size" || line())
    }

    /// Refuses a word beyond those the command takes: it would be left out without a word (`verdicts A B` judged A
    /// alone, `run A cycle` ran the default move).
    fn no_word_left(&self) -> Result<(), Failure> {
        let file = usize::from(self.option("--machine-file").is_some());
        let most = match (self.positional(0), self.positional(1)) {
            (Some("list"), _) => 1,
            // The machine comes after the folder.
            (Some("project"), Some("add")) => 4 - file,
            (Some("project"), Some("status")) => 5,
            (Some("project"), Some("history" | "offer")) => 4,
            (Some("project"), _) => 3,
            (Some(command), _) if TAKES_FILE.contains(&command) => 2,
            (Some(command), _) if help::COMMANDS.contains(&command) => 2 - file,
            _ => return Ok(()),
        };
        self.positional(most).map_or(Ok(()), |word| Err(Failure("cli-error-surplus", word.into())))
    }

    fn options(&self, name: &str) -> Vec<&str> {
        self.0.windows(2).filter(|w| w[0] == name).map(|w| w[1].as_str()).collect()
    }
    fn option(&self, name: &str) -> Option<&str> {
        self.options(name).pop()
    }
    fn flag(&self, name: &str) -> bool {
        self.0.iter().any(|a| a == name)
    }
    fn number(&self, name: &str) -> Result<Option<f64>, Failure> {
        // "inf" and "nan" parse as numbers, and a run for an infinite time never returns.
        let finite = |v: &str| v.parse().ok().filter(|number: &f64| number.is_finite());
        self.option(name)
            .map(|v| finite(v).ok_or_else(|| Failure("cli-error-bad-argument", format!("{name} {v}"))))
            .transpose()
    }
    /// `name` as a whole number from `least` to `most`, or `None` without the option. A fraction, a negative
    /// number and one out of range are refused rather than cut to fit.
    fn whole_opt(&self, name: &str, least: usize, most: usize) -> Result<Option<usize>, Failure> {
        match self.number(name)? {
            Some(v) if v.fract() != 0.0 || v < least as f64 || v > most as f64 => {
                Err(Failure("cli-error-bad-argument", format!("{name} {v}")))
            }
            // The check above leaves a whole number inside the range of usize.
            found => Ok(found.map(|v| v as usize)),
        }
    }
    fn whole(&self, name: &str, default: usize, least: usize, most: usize) -> Result<usize, Failure> {
        Ok(self.whole_opt(name, least, most)?.unwrap_or(default))
    }
    /// The n-th word that is neither an option nor an option's value.
    fn positional(&self, n: usize) -> Option<&str> {
        let mut words = Vec::new();
        let mut i = 0;
        while i < self.0.len() {
            if self.0[i].starts_with("--") {
                i += if self.is_flag(&self.0[i]) { 1 } else { 2 };
            } else {
                words.push(self.0[i].as_str());
                i += 1;
            }
        }
        words.get(n).copied()
    }
}

fn main() {
    // First of all: nothing in the words may open a file before it.
    if let Some(folder) = std::env::var_os(bundle::CONFINED)
        && let Err(e) = sim_core::files::confine(std::path::Path::new(&folder))
    {
        eprintln!("{}: {e}", bundle::CONFINED);
        std::process::exit(2);
    }
    if std::env::var_os(bundle::CONFINED).is_some()
        && let Some(epoch) = std::env::var(bundle::EPOCH).ok().and_then(|s| s.parse().ok())
    {
        sim_components::report::set_clock(epoch);
    }
    let (words, bad_word) = expand_words(std::env::args().skip(1).collect());
    let args = Args(words);
    sim_components::provenance::built_from(sim_build::COMMIT, sim_build::MODIFIED);
    let lang = args.option("--lang").filter(|l| LANGUAGES.contains(l)).unwrap_or("en");
    if args.flag("--version") || args.flag("-V") {
        println!("sim-cli {}", sim_components::provenance::build_text(&texts(lang, MACHINES[0])));
        return;
    }
    // `help [TOPIC]`, `COMMAND --help` and `--help`: the help of the command, or the overview, on standard output.
    let command = args.positional(0).filter(|word| !word.starts_with('-'));
    if command == Some("help") || args.flag("--help") || args.flag("-h") {
        let tr = texts(lang, MACHINES[0]);
        let topic = if command == Some("help") { args.positional(1) } else { command };
        match help::text(&tr, topic) {
            Some(text) => println!("{text}"),
            None => {
                eprintln!("{}", unknown_command(&tr, topic.unwrap_or_default()));
                std::process::exit(2);
            }
        }
        return;
    }
    let entry = machine(&args).unwrap_or(MACHINES[0]);
    let tr = texts(lang, entry);
    if let Some(arg) = bad_word {
        eprintln!("{}", tr.tr_arg("cli-error-bad-argument", &arg));
        // What there is to name, of the machine meant.
        if let Ok((entry, cfg)) = machine_and_config(&args)
            && let Ok(rows) = sim_components::inject::fault_table(entry, &cfg)
        {
            let all: Vec<String> = rows.iter().map(|r| format!("{}:{}", r.part, r.kind)).collect();
            eprintln!("{}", tr.tr_arg("cli-hint-faults", &all.join(", ")));
        }
        std::process::exit(2);
    }
    let done = dispatch(&args, &tr).and_then(|()| made_with(&args));
    tell_upgrades(&tr);
    if let Err(Failure(key, arg)) = done {
        if key == "cli-usage" {
            // Not everything: the help of the command that was meant, or with no command the overview.
            match command {
                Some(name) if help::COMMANDS.contains(&name) => eprintln!("{}", tr.tr_arg("cli-usage-hint", name)),
                Some(name) => eprintln!("{}", unknown_command(&tr, name)),
                None => eprintln!("{}", help::text(&tr, None).unwrap_or_default()),
            }
        } else {
            eprintln!("{}{}", tr.tr_arg(key, &arg), hint(&args, &tr, key, &arg));
        }
        std::process::exit(2);
    }
    // The table is printed in full first; the exit code then says that a check failed (2 stays for usage and config).
    if CHECK_FAILED.load(Ordering::Relaxed) {
        std::process::exit(1);
    }
}

fn unknown_command(tr: &Translations, name: &str) -> String {
    let near =
        nearest(name, help::COMMANDS).map_or(String::new(), |c| format!(" {}", tr.tr_arg("cli-hint-nearest", c)));
    tr.tr_arg("cli-usage-unknown", name) + &near
}

/// The machine files of the repository (`machines/`), by the page that describes each: no machine is named in here.
fn shipped_files() -> impl Iterator<Item = &'static str> {
    const PAGE: &str = include_str!("../../../docs/machine-files.md");
    PAGE.split("machines/").skip(1).filter_map(|rest| {
        let (name, _) = rest.split_once(".toml")?;
        name.chars().all(|c| c.is_ascii_alphanumeric() || c == '-').then_some(name)
    })
}

/// What was probably meant, as a suffix of a refusal's message; empty where there is nothing to add.
fn hint(args: &Args, tr: &Translations, key: &str, arg: &str) -> String {
    let command = args.positional(0);
    let options = || COMMON.into_iter().chain(command_options(command).iter().copied());
    let near = |name: &str| ("cli-hint-nearest", name.to_string());
    let (key, arg) = match key {
        "cli-error-unknown-option" => match nearest(arg, options()) {
            Some(option) => near(option),
            None => ("cli-hint-help", command.unwrap_or_default().to_string()),
        },
        "cli-error-surplus" => match nearest(&format!("--{}", arg.trim_start_matches('-')), options()) {
            Some(option) => near(option),
            None if find(arg).is_some() => ("cli-hint-one-machine", String::new()),
            None => ("cli-hint-help", command.unwrap_or_default().to_string()),
        },
        "cli-error-unknown-machine" => {
            let file = format!("machines/{arg}.toml");
            // Only where a file may be opened: a bundle's command (`rerun`) must not ask for files outside it.
            let there = |path: &str| sim_core::files::place(std::path::Path::new(path)).is_ok_and(|p| p.is_file());
            if there(arg) {
                ("cli-hint-machine-file", arg.to_string())
            } else if let Some(m) = MACHINES.iter().find(|m| m.id.eq_ignore_ascii_case(arg)) {
                near(m.id)
            } else if shipped_files().any(|name| name == arg) || there(&file) {
                ("cli-hint-machine-file", file)
            } else if let Some(id) = nearest(arg, MACHINES.iter().map(|m| m.id)) {
                near(id)
            } else if let Some(name) = nearest(arg, shipped_files()) {
                near(&format!("--machine-file machines/{name}.toml"))
            } else {
                ("cli-hint-list", String::new())
            }
        }
        // `--axis` is a part of the catalogue, not one of the machine's axes.
        "error-config-part-axis" if options().any(|o| o == "--axis-index") => match machine(args) {
            Ok(entry) => match (entry.build)(&entry.config()) {
                Ok(machine) => ("cli-hint-axis-index", numbered(machine.axes().iter().map(|a| a.id))),
                Err(_) => return String::new(),
            },
            Err(_) => return String::new(),
        },
        "error-config-parse" if args.options("--set").contains(&arg) => ("cli-hint-set", String::new()),
        "error-config-missing" if arg.rsplit(": ").next() == Some("format_version") => {
            ("cli-hint-version", Kind::Config.current().to_string())
        }
        _ => return config_help(args, tr, key, arg),
    };
    format!(" {}", tr.tr_arg(key, &arg))
}

/// `0 = x, 1 = z`: which number stands for which axis or motor.
fn numbered<'a>(ids: impl Iterator<Item = &'a str>) -> String {
    ids.enumerate().map(|(i, id)| format!("{i} = {id}")).collect::<Vec<_>>().join(", ")
}

/// What `Config::hint` has to add to a config error, as a suffix of its message: the nearest path (a misspelt `--set`
/// path) or the value of the refused one. The config is built again for it, with the assignments that apply; an empty
/// suffix where there is nothing to add or the config cannot be built.
fn config_help(args: &Args, tr: &Translations, key: &str, arg: &str) -> String {
    // Of a config file the error names the file and the line before the path.
    let arg = arg.rsplit(": ").next().unwrap_or(arg);
    let error = match key {
        "error-config-missing" => ConfigError::Missing(arg.into()),
        "error-config-unknown" => ConfigError::Unknown(arg.into()),
        "error-config-invalid" => ConfigError::Invalid(arg.into()),
        "error-config-type" => ConfigError::Type(arg.into()),
        _ => return String::new(),
    };
    let (entry, named) = match (named_config(args), machine(args)) {
        (Ok(found), _) => found,
        // The file itself was refused: a misspelt key in it is near one of the machine's own.
        (Err(_), Ok(entry)) if matches!(error, ConfigError::Missing(_) | ConfigError::Unknown(_)) => {
            (entry, entry.config())
        }
        _ => return String::new(),
    };
    let Ok(mut cfg) = sim_components::catalog::resolve(entry, &named) else {
        return String::new();
    };
    for assignment in args.options("--set") {
        // The refused one is what the error is about.
        let _ = sim_components::set_config_text(entry, &mut cfg, assignment);
    }
    // With the limit it broke where a shared reader refused it (a check made elsewhere keeps the plain value).
    let error = match BOUNDED.lock().unwrap_or_else(|p| p.into_inner()).take() {
        Some((bound, path)) if key == "error-config-invalid" && path == arg => ConfigError::Bounded(bound, path),
        _ => error,
    };
    match sim_components::config_hint(entry, &cfg, &error) {
        Some(ConfigHint::Nearest(path)) => format!(" {}", tr.tr_arg("cli-hint-nearest", &path)),
        Some(ConfigHint::Value(value)) => format!(" {}", tr.tr_arg("cli-hint-value", &value)),
        Some(ConfigHint::Bounded(value, bound)) => {
            let key = match bound {
                Bound::Positive => "cli-hint-positive",
                Bound::NonNegative => "cli-hint-non-negative",
                Bound::Number => "cli-hint-number",
            };
            format!(" {}", tr.tr_arg(key, &value))
        }
        None => String::new(),
    }
}

/// Set by `judged` when a command that judges printed a failing row.
static CHECK_FAILED: AtomicBool = AtomicBool::new(false);

/// The result word of a judged row; a failing one makes the exit code 1.
fn judged(ok: bool) -> &'static str {
    if !ok {
        CHECK_FAILED.store(true, Ordering::Relaxed);
    }
    if ok { "ok" } else { "FAIL" }
}

/// The result word of a row whose numerical error was asked for: a pass by less than it is none, and makes the exit code
/// 1 as well.
fn decided(ok: bool, numerical: Option<sim_components::numerics::Numerical>) -> &'static str {
    if ok && numerical.is_some_and(|n| n.undecided) {
        judged(false);
        return "undecided";
    }
    judged(ok)
}

/// On the error stream, after a table of verdicts: that a result of it is not finite, and what to run to see the loop.
fn tell_not_finite<'a>(tr: &Translations, verdicts: impl IntoIterator<Item = &'a sim_components::analysis::Verdict>) {
    if sim_components::analysis::any_not_finite(verdicts) {
        eprintln!("{}", tr.tr("verdict-not-finite"));
    }
}

/// The options of a command beside the common ones.
fn command_options(command: Option<&str>) -> &'static [&'static str] {
    match command {
        Some("run") => &[
            "--channels",
            "--expect-channels",
            "--errors",
            "--move",
            "--cycle",
            "--trajectory",
            "--path",
            "--time-optimal",
            "--time",
            "--disable-at",
            "--stop-at",
            "--stop-category",
            "--every",
        ],
        Some("stop") => &[
            "--gear-envelope",
            "--corners",
            "--category",
            "--points",
            "--path",
            "--time-optimal",
            "--worst",
            "--bands",
            "--samples",
            "--seed",
            "--report",
        ],
        Some("accuracy") => &["--points", "--repeats", "--dwell", "--bands", "--samples", "--seed", "--report"],
        Some("analyze") => {
            &["--trajectory", "--path", "--time-optimal", "--points", "--breakdown", "--budget", "--balance"]
        }
        Some("sweep") => &["--from", "--to", "--count", "--amplitude"],
        Some("optimise") => &["--runs", "--nominal", "--pareto", "--worst", "--path", "--time-optimal"],
        Some("search") => &[
            "--vendor",
            "--series",
            "--gearboxes",
            "--axes",
            "--motor-id",
            "--drives",
            "--rank-by",
            "--prices",
            "--alternatives",
            "--part",
            "--weights",
            "--robust",
            "--path",
            "--time-optimal",
        ],
        Some("transmission") => &["--key", "--from", "--to", "--count", "--gearboxes"],
        Some("compare-kinematics") => &["--machines", "--vendor", "--series", "--gearboxes", "--drives", "--rank-by"],
        Some("verdicts") => &[
            "--bands",
            "--samples",
            "--seed",
            "--worst",
            "--path",
            "--time-optimal",
            "--explain",
            "--numerics",
            "--evidence",
        ],
        Some("numerics") => &["--path", "--time-optimal", "--converge"],
        Some("inventory") => &["--missing"],
        Some("component") => &["--study"],
        Some("milling") => &["--study", "--along", "--across", "--chart"],
        Some("uncertainty") => &["--sigma", "--correlation"],
        Some("posterior") => {
            &["--trace", "--map", "--parameter", "--walkers", "--steps", "--seed", "--predict", "--draws"]
        }
        Some("sensitivity") => &["--delta", "--group", "--method", "--samples", "--seed", "--result"],
        Some("step") => &["--axis-index", "--size", "--time"],
        Some("bode") => &["--axis-index", "--from", "--to", "--count", "--amplitude"],
        Some("tuning") => &["--size", "--amplitude"],
        Some("margins") => &["--bands", "--all-poses", "--corners"],
        Some("tune") => &["--phase-margin", "--gain-margin", "--no-notch", "--bands", "--corners"],
        Some("modes") => &["--axis-index", "--points", "--shapes"],
        Some("workspace") => &["--z", "--points", "--report"],
        Some("faults") => &[
            "--campaign",
            "--points",
            "--category",
            "--dataset",
            "--samples",
            "--severities",
            "--time",
            "--sample-s",
            "--seed",
            "--onset",
        ],
        Some("diagnose") => &["--report"],
        Some("replay") => &["--trace", "--map", "--tolerance"],
        Some("fit") => &[
            "--trace",
            "--map",
            "--sweep",
            "--sweep-motor",
            "--amplitude",
            "--stiffness",
            "--stiffness-key",
            "--dataset",
            "--report",
            "--within",
            "--write",
            "--sigmas",
        ],
        Some("identify") => &[
            "--trace",
            "--map",
            "--from",
            "--to",
            "--sweep",
            "--step-from",
            "--step-to",
            "--motor-inertia",
            "--overlay",
        ],
        Some("compare") => &["--effect", "--signal", "--differences"],
        Some("fmu") => &["--binary", "--fmi", "--author", "--model-version", "--licence"],
        Some("aas") => &["--shell", "--binary", "--fmi"],
        Some("parameters") => &["--family"],
        Some("report") => &["--bands", "--numerics", "--full-physics"],
        Some("why") => &["--path", "--time-optimal", "--responses"],
        Some("order") => &["--write"],
        Some("place") => &["--goal", "--write"],
        Some("stand") => &["--table", "--profile", "--at", "--choose", "--write"],
        Some("capability" | "cad") => &["--pose"],
        Some("export") => &["--path", "--time-optimal", "--time", "--every"],
        Some("linearise") => &["--pose", "--friction"],
        Some("error-budget") => &[],
        Some("tolerances") => &["--poses", "--samples", "--seed", "--report"],
        Some("safety") => &["--points", "--nominal", "--bands", "--samples", "--seed", "--report"],
        Some("electrics" | "networks" | "contact") => &["--bands", "--samples", "--seed", "--report"],
        Some("performance") => &["--report"],
        Some("coupled-margins" | "strength" | "full-physics") => &["--report"],
        Some("calibrate") => &["--plan", "--poses", "--known-frame", "--report", "--write"],
        Some("measure") => &["--plan", "--trace", "--map", "--check", "--report", "--write"],
        Some("from-cad") => &["--faces", "--plan", "--mates-m", "--connections-m"],
        Some("learn") => &["--source", "--gain", "--cutoff-hz", "--passes", "--curve", "--table"],
        Some("cell") => &["--time", "--report"],
        Some("line") => &["--repeats", "--time", "--full", "--size", "--write"],
        Some("design") => &[
            "--machines",
            "--vendor",
            "--series",
            "--gearboxes",
            "--prices",
            "--sets",
            "--simulated",
            "--steps",
            "--seed",
            "--quick",
            "--write",
        ],
        Some("parts") => &["--prices", "--report"],
        Some("project") => &["--name"],
        _ => &[],
    }
}

/// The catalogue the options name, for the rest of the process.
fn choose_catalogue(args: &Args) -> Result<(), Failure> {
    let folder = |option: &str| args.option(option).map(std::path::Path::new);
    if let (dir, own) = (folder("--catalog"), folder("--catalog-extra"))
        && (dir.is_some() || own.is_some())
    {
        sim_components::catalog::use_directories(dir, own)?;
    }
    Ok(())
}

/// The machine, the text its config was read from with that file's name (`None`: its own), the config with the parts
/// named and the one with every option in it.
type Configured = (&'static MachineEntry, String, Option<String>, Config, Config);

fn component(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::study;
    let path = args.option("--study").ok_or(Failure("cli-error-missing-value", "--study".into()))?;
    let text = read(path)?;
    let (entry, cfg) = machine_and_config(args)?;
    let mut sim = Sim::new(entry, &cfg)?;
    let load = analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))?;
    tell_faults(tr, &load.faults, sim.machine.motors());
    let signals = study::signals(&load, |i| sim.machine.motor_linear(i));
    let rows = study::calculate(&text, &signals).map_err(|why| Failure("cli-error-component", why))?;
    let mut out = output(args, "--out")?;
    writeln!(out, "case,model,quantity,value,unit,formula,source,inputs,status").map_err(io)?;
    for r in rows {
        use project::field;
        writeln!(
            out,
            "{},{},{},{},{},{},{},{},unvalidated",
            field(&r.id),
            field(&r.model),
            r.quantity,
            r.value,
            field(r.unit),
            field(r.formula),
            field(&r.source),
            field(&r.inputs)
        )
        .map_err(io)?;
    }
    out.flush().map_err(io)
}

fn inventory(args: &Args) -> Result<(), Failure> {
    if args.flag("--missing") {
        let entry = machine(args)?;
        let file = args.option("--config").ok_or(Failure("cli-error-missing-value", "--config".into()))?;
        if !args.options("--set").is_empty() || args.option("--resize").is_some() {
            return Err(Failure("cli-error-bad-argument", "--missing".into()));
        }
        let supplied = Config::parse(&read_as(Kind::Config, file)?)?;
        let missing = sim_components::provenance::omissions(&entry.config(), &supplied);
        let mut out = output(args, "--out")?;
        writeln!(out, "path,status").map_err(io)?;
        judged(missing.is_empty());
        for path in missing {
            writeln!(out, "{},absent_or_invalid", project::field(&path)).map_err(io)?;
        }
        return out.flush().map_err(io);
    }
    let (entry, text, _, named, cfg) = text_and_configs(args)?;
    let origins = sim_components::marks::Origins::new(entry, &text, &named, &cfg)?;
    let mut out = output(args, "--out")?;
    writeln!(out, "path,value,source,low,high,coverage").map_err(io)?;
    for v in sim_components::provenance::inventory(&text, cfg.table(), Some(&origins)) {
        let limits = v.bounds.map_or_else(|| ",".to_owned(), |[a, b]| format!("{a},{b}"));
        writeln!(out, "{},{},{},{limits},{}", project::field(&v.path), v.value, v.source.id(), v.coverage())
            .map_err(io)?;
    }
    out.flush().map_err(io)
}

fn text_and_configs(args: &Args) -> Result<Configured, Failure> {
    let ((entry, named), (_, cfg)) = (named_config(args)?, machine_and_config(args)?);
    let file = args.option("--config");
    let text = match file {
        Some(file) => read_as(Kind::Config, file)?,
        None => entry.default_config.to_string(),
    };
    Ok((entry, text, file.map(str::to_string), named, cfg))
}

/// Beside a result written with `--out FILE`, `FILE.source.toml`: what it was made with (`provenance::table`). Not where
/// the file says it itself (a report), or is an input rather than a result (a config).
fn made_with(args: &Args) -> Result<(), Failure> {
    use sim_components::provenance::{Provenance, table};
    let Some(path) = args.option("--out") else { return Ok(()) };
    let ends = |ends: &[&str]| ends.iter().any(|end| path.to_ascii_lowercase().ends_with(end));
    // A device or a pipe has nothing beside it.
    let file = sim_core::files::place(std::path::Path::new(path)).is_ok_and(|p| p.is_file());
    if ends(&[".pdf", ".html", ".htm", ".toml"]) || !file {
        return Ok(());
    }
    // A command without one machine's config: the program and the catalogue alone.
    let of = text_and_configs(args).ok().map(|(entry, text, _, named, cfg)| {
        Provenance::of(entry, &text, &named, &sim_components::catalog::resolve(entry, &cfg)?)
    });
    write_file(&format!("{path}.source.toml"), table(of.transpose()?.as_ref(), &args.0).to_string().as_bytes())
}

/// Refuses, before any work, a file whose ending says something else than what would be written into it: a report is PDF or
/// HTML, a table is neither, nor a workbook.
fn check_endings(args: &Args) -> Result<(), Failure> {
    use sim_components::report::ENDINGS;
    let ends = |path: &str, endings: &[&str]| endings.iter().any(|e| path.to_lowercase().ends_with(e));
    let refused =
        |option: &str, path: &str, takes: &str| Err(Failure("cli-error-ending", format!("{option} {path} ({takes})")));
    let out = args.option("--out");
    let document =
        matches!((args.positional(0), args.positional(1)), (Some("report"), _) | (Some("project"), Some("offer")));
    match out {
        Some(path) if document && !ends(path, &ENDINGS) => return refused("--out", path, &ENDINGS.join(", ")),
        Some(path) if !document && (ends(path, &ENDINGS) || ends(path, &[".docx", ".xlsx", ".xls", ".ods"])) => {
            let exported = export::endings();
            let takes = match args.positional(0) {
                Some("cad") => ".step, .stp, .glb, .3mf",
                Some("export") => &exported,
                Some("linearise") => ".m, .py",
                Some("fmu") => ".fmu",
                Some("aas") => ".aasx",
                Some("upgrade" | "urdf" | "from-cad") => ".toml",
                _ => ".csv, .xlsx",
            };
            if !(export::is_workbook(path) && takes.contains(".xlsx")) {
                return refused("--out", path, takes);
            }
        }
        _ => {}
    }
    match args.option("--report") {
        // That of `fit` is a folder.
        Some(path) if args.positional(0) != Some("fit") && !ends(path, &ENDINGS) => {
            refused("--report", path, &ENDINGS.join(", "))
        }
        _ => Ok(()),
    }
}

fn dispatch(args: &Args, tr: &Translations) -> Result<(), Failure> {
    // Its words after the first two are another command's.
    if args.0.first().is_some_and(|word| word == "bundle") {
        return bundle::bundle(args, tr);
    }
    args.check(command_options(args.positional(0)))?;
    args.no_word_left()?;
    check_endings(args)?;
    choose_catalogue(args)?;
    match args.positional(0) {
        Some("list") => {
            let lang = args.option("--lang").unwrap_or("en");
            let mut out = std::io::stdout().lock();
            for entry in MACHINES {
                // A closed pipe (`list | head`) ends the listing quietly.
                if writeln!(out, "{}\t{}", entry.id, translations(lang, entry).tr(entry.key)).is_err() {
                    break;
                }
            }
            Ok(())
        }
        Some("run") => run(args, tr),
        Some("analyze") => analyze(args, tr),
        Some("sweep") => sweep(args, tr),
        Some("sensitivity") => sensitivity(args, tr),
        Some("verdicts") => verdicts(args, tr),
        Some("inventory") => inventory(args),
        Some("component") => component(args, tr),
        Some("milling") => milling::milling(args, tr),
        Some("uncertainty") => precision::uncertainty(args, tr),
        Some("posterior") => posterior::posterior(args, tr),
        Some("numerics") => numerics(args, tr),
        Some("search") => search(args, tr),
        Some("transmission") => transmission(args, tr),
        Some("compare-kinematics") => compare_kinematics(args, tr),
        Some("optimise") => optimise(args, tr),
        Some("step") => step(args),
        Some("bode") => bode(args),
        Some("tuning") => tuning(args),
        Some("margins") => margins(args, tr),
        Some("tune") => tune(args, tr),
        Some("modes") => modes(args, tr),
        Some("workspace") => workspace(args, tr),
        Some("faults") => faults(args, tr),
        Some("diagnose") => diagnose(args, tr),
        Some("replay") => replay(args, tr),
        Some("fit") => fit(args, tr),
        Some("identify") => identify(args, tr),
        Some("check-dataset") => check_dataset(args, tr),
        Some("compare") => compare(args, tr),
        Some("fmu") => fmu(args),
        Some("aas") => aas(args),
        Some("parameters") => parameters(args, tr),
        Some("report") => report(args, tr),
        Some("parts") => parts(args, tr),
        Some("why") => design::why(args, tr),
        Some("order") => design::order(args, tr),
        Some("place") => design::place(args, tr),
        Some("stand") => design::stand(args, tr),
        Some("capability") => design::capability(args, tr),
        Some("cad") => cad(args, tr),
        Some("export") => export::export(args, tr),
        Some("linearise") => linearise(args, tr),
        Some("error-budget") => precision::error_budget(args, tr),
        Some("learn") => precision::learn(args, tr),
        Some("urdf") => design::urdf(args),
        Some("from-cad") => practice::from_cad(args, tr),
        Some("tolerances") => practice::tolerances(args, tr),
        Some("safety") => practice::study(args, Study::Safety, tr),
        Some("electrics") => practice::study(args, Study::Electrics, tr),
        Some("networks") => practice::study(args, Study::Networks, tr),
        Some("performance") => practice::study(args, Study::Performance, tr),
        Some("contact") => practice::study(args, Study::Contact, tr),
        Some("coupled-margins") => practice::coupled_margins(args, tr),
        Some("strength") => practice::strength(args, tr),
        Some("full-physics") => practice::full_physics(args, tr),
        Some("calibrate") => practice::calibrate(args, tr),
        Some("measure") => practice::measure(args, tr),
        Some("line") => line::line(args, tr),
        Some("cell") => line::cell(args, tr),
        Some("project") => project::project(args, tr),
        Some("design") => design::design(args),
        Some("stop") => stop(args, tr),
        Some("accuracy") => accuracy(args, tr),
        Some("upgrade") => upgrade(args, tr),
        Some("rerun") => bundle::rerun(args, tr),
        _ => Err(Failure("cli-usage", String::new())),
    }
}

/// The machine `--machine-file FILE` defines (docs/machine-files.md), or else the registered one named after the
/// command. A file's errors name the file and the line.
fn machine(args: &Args) -> Result<&'static MachineEntry, Failure> {
    if let Some(path) = args.option("--machine-file") {
        return sim_machines::load_file(std::path::Path::new(path)).map_err(|e| {
            let at = e.line.map_or(String::new(), |line| format!(":{line}"));
            Failure(e.error.key(), format!("{}{at}: {}", e.file.display(), e.error.detail()))
        });
    }
    let none = || Failure("cli-error-no-machine", args.positional(0).unwrap_or_default().into());
    let id = args.positional(1).ok_or_else(none)?;
    find(id).ok_or(Failure("cli-error-unknown-machine", id.into()))
}

/// The machine named on the command line with its config: the default, or `--config FILE`, with the
/// parts it names or `--motor`, `--supply`, `--gearbox`, `--drive`, `--belt` and `--axis` name put in from the catalogue, then every
/// `--resize key=value` and `--set path=value` applied on top.
fn machine_and_config(args: &Args) -> Result<(&'static MachineEntry, Config), Failure> {
    let (entry, mut cfg) = named_config(args)?;
    before_parts(args, entry, &mut cfg)?;
    // Only a catalogue drive is derated; the search puts one in for every candidate. After `before_parts`, which sets
    // the installation conditions `--set` names.
    if args.positional(0) != Some("search")
        && let Some(key) = sim_components::catalog::condition_without_drive(&cfg)
    {
        return Err(Failure("error-drive-derating-none", key.to_string()));
    }
    // Parts by name from the catalogue, here and not only in the simulator, so that single values can be set on top.
    Ok((entry, resized_and_set(args, entry, &resolved(args, entry, &cfg)?)?))
}

/// The config with its parts put in. A command that puts other motors into it, or the parts of `--part`, gets it with the
/// brake or that part still named (`catalog::resolve_but`).
fn resolved(args: &Args, entry: &MachineEntry, cfg: &Config) -> Result<Config, Failure> {
    use sim_components::catalog::{resolve, resolve_but};
    Ok(match args.positional(0) {
        Some("search") => resolve_but(entry, cfg, args.option("--part").unwrap_or("brake")),
        Some("transmission" | "design") => resolve_but(entry, cfg, "brake"),
        _ => resolve(entry, cfg),
    }?)
}

/// Refuses `--resize` where a command cannot take it.
fn no_resize(args: &Args) -> Result<(), Failure> {
    args.option("--resize").map_or(Ok(()), |text| Err(Failure("cli-error-bad-argument", format!("--resize {text}"))))
}

/// `--resize key=value`, all of them, then every `--set path=value` on top, on a config with its parts put in.
fn resized_and_set(args: &Args, entry: &MachineEntry, cfg: &Config) -> Result<Config, Failure> {
    let sizes: Vec<(String, f64)> = args
        .options("--resize")
        .into_iter()
        .map(|text| {
            let (key, value) = text.split_once('=')?;
            Some((key.trim().to_string(), value.trim().parse().ok()?))
        })
        .collect::<Option<_>>()
        .ok_or_else(|| Failure("cli-error-bad-argument", format!("--resize {}", args.options("--resize").join(" "))))?;
    let mut cfg = sim_components::design::resize(entry, cfg, &sizes)?;
    for assignment in args.options("--set").into_iter().filter(|a| !names_part(a)) {
        sim_components::set_config_text(entry, &mut cfg, assignment)?;
    }
    sim_components::domain::check(&cfg)?;
    Ok(cfg)
}

/// The `--set` assignments of a drive's installation conditions, which are read where its part is put in (it is derated
/// there): set before the parts are resolved, as the others are after.
fn before_parts(args: &Args, entry: &MachineEntry, cfg: &mut Config) -> Result<(), Failure> {
    for assignment in args.options("--set") {
        let path = assignment.split('=').next().unwrap_or("").trim();
        if sim_components::catalog::DRIVE_CONDITION_KEYS.contains(&path) {
            sim_components::set_config_text(entry, cfg, assignment)?;
        }
    }
    Ok(())
}

/// The machine and its config with the parts the command line names in `[parts]`, before they are resolved.
fn named_config(args: &Args) -> Result<(&'static MachineEntry, Config), Failure> {
    let entry = machine(args)?;
    let mut cfg = match args.option("--config") {
        Some(path) => config_file(entry, path)?,
        None => entry.config(),
    };
    // `sweep --motor N` picks a motor of the machine by number; an article number is never a plain number. Any number
    // (-1, 1.5) is left to that command, which refuses one that names no motor.
    let motor = args.option("--motor").filter(|m| m.parse::<f64>().is_err());
    for (key, option) in PART_OPTIONS {
        let name = if option == "--motor" { motor } else { args.option(option) };
        if let Some(name) = name {
            sim_components::set_config_text(entry, &mut cfg, &format!("parts.{key} = {name:?}"))?;
        }
    }
    // A part named by `--set` is put in as one named by its option, so that the other `--set` go on top of it.
    for assignment in args.options("--set").into_iter().filter(|a| names_part(a)) {
        sim_components::set_config_text(entry, &mut cfg, assignment)?;
    }
    Ok((entry, cfg))
}

/// The config of `--config FILE`; its errors name the file and, where the text has it, the line.
fn config_file(entry: &MachineEntry, path: &str) -> Result<Config, Failure> {
    let text = read(path)?;
    let upgraded = sim_core::upgrade::read(Kind::Config, text.clone(), path);
    sim_components::load_config(entry, &upgraded).map_err(|e| {
        let machine = |cfg: &toml::Table| cfg.get("machine").is_some_and(toml::Value::is_table);
        if !machine(entry.config().table()) && text.parse().is_ok_and(|table| machine(&table)) {
            return Failure("cli-error-config-is-machine", path.into());
        }
        // A text that does not parse names its line itself.
        let line = if matches!(e, ConfigError::Parse(_)) { None } else { sim_netlist::line_of(&text, e.detail()) };
        let at = line.map_or(String::new(), |line| format!(":{line}"));
        Failure(e.key(), format!("{path}{at}: {}", e.detail()))
    })
}

fn names_part(assignment: &str) -> bool {
    assignment.trim_start().starts_with("parts.")
}

fn start(
    args: &Args,
    tr: &Translations,
    trace: &mut Option<sim_components::numerics::Trace>,
) -> Result<(Sim, &'static MachineEntry, Config), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let mut sim = Sim::new(entry, &cfg)?;
    for v in &sim.limit_violations {
        let motor = tr.tr(sim.machine.motors()[v.motor].key);
        eprintln!("{}", tr.tr_arg(v.key, &format!("{motor}: {:.4} > {:.4}", v.needed, v.allowed)));
    }
    let command = if args.flag("--cycle") {
        Some(Command::StartCycle)
    } else if let Some(target) = args.option("--move") {
        Some(Command::MoveTo(axis_values("--move", target, sim.machine.axes())?))
    } else {
        poses(args, &sim, &cfg, tr)?.map(|points| sim.planned_command(points))
    };
    // Where the config has obstacles: what the motion keeps from them as planned, before it runs.
    let planned = match &command {
        Some(Command::StartCycle) => sim_components::collision::check_cycle(entry, &cfg)?,
        Some(Command::MoveTo(target)) => sim.check_plan(&[sim.control.planned_pos().to_vec(), target.clone()]),
        Some(Command::Trajectory(points) | Command::FedTrajectory(points, _)) => {
            sim.check_plan(&points.iter().map(|(_, pose)| pose.clone()).collect::<Vec<_>>())
        }
        _ => None,
    };
    tell_plan(tr, planned, sim.min_own_clearance);
    if args.option("--errors").is_some() {
        *trace = Some(sim_components::numerics::Trace::new(entry, &cfg, command.as_ref())?);
    }
    if let Some(command) = command {
        sim.command(command).map_err(|e| Failure(e.key, String::new()))?;
    }
    Ok((sim, entry, cfg))
}

/// One finite value per axis from `text`, separated by commas.
fn axis_values(option: &str, text: &str, axes: &[sim_core::AxisInfo]) -> Result<Vec<f64>, Failure> {
    let values: Option<Vec<f64>> =
        text.split(',').map(|v| v.trim().parse().ok().filter(|v: &f64| v.is_finite())).collect();
    let values = values.ok_or_else(|| Failure("cli-error-bad-argument", format!("{option} {text}")))?;
    one_per_axis(&format!("{option} {text}"), values.len(), axes)?;
    Ok(values)
}

fn one_per_axis(what: &str, given: usize, axes: &[sim_core::AxisInfo]) -> Result<(), Failure> {
    if given == axes.len() {
        return Ok(());
    }
    let ids: Vec<&str> = axes.iter().map(|a| a.id).collect();
    Err(Failure("cli-error-one-per-axis", format!("{what} ({given} ≠ {}: {})", axes.len(), ids.join(", "))))
}

/// With `--path FILE` (and `--time-optimal`) of `verdicts`, `search` and `optimise`: the config with that path in place
/// of the cycle (`sim::with_path`), so that every run they make runs the path. The path is planned once here, so that a
/// file that cannot be read or a path that cannot be planned is said with its line before any run.
fn path_instead(args: &Args, entry: &MachineEntry, cfg: Config) -> Result<Config, Failure> {
    let Some(file) = args.option("--path") else { return Ok(cfg) };
    let text = read(file)?;
    let sim = Sim::new(entry, &cfg)?;
    let reading = sim_components::program::Reading::of(&cfg)?;
    sim_components::program::read_with(file, &text, sim.machine.axes(), sim.control.planned_pos(), &reading)
        .map_err(|e| Failure(e.key, format!("{file}:{}: {}", e.line, e.detail)))?;
    tell_program(args, entry, &sim_components::program::notes(file, &text, &reading));
    let cfg = sim_components::sim::with_path(&cfg, file, &text, args.flag("--time-optimal"))?;
    Sim::new(entry, &cfg)?.plan_configured_path().transpose().map_err(|e| Failure(e.key, file.to_string()))?;
    Ok(cfg)
}

/// On the error stream: what is worth knowing about a program that reads (`program::notes`).
fn tell_program(args: &Args, entry: &MachineEntry, notes: &[sim_components::program::Note]) {
    let tr = texts(args.option("--lang").filter(|l| LANGUAGES.contains(l)).unwrap_or("en"), entry);
    notes.iter().for_each(|(key, detail)| eprintln!("{}", tr.tr_arg(key, detail)));
}

/// The poses at times to run: those of `--trajectory FILE`, or the lines and arcs of `--path FILE` (format:
/// see `sim_components::path`; or a G-code, KRL, RAPID or robot CSV program, see `sim_components::program`) with their
/// timing planned here, within the axis limits or with `--time-optimal` as fast as the motors allow. Where transition
/// curves or an arc beside its stated end take the planned path off the lines and arcs of the file
/// (`profile.path_tolerance_m`), the error stream says by how much (for a program of moves at one feed).
fn poses(args: &Args, sim: &Sim, cfg: &Config, tr: &Translations) -> Result<Option<Vec<(f64, Vec<f64>)>>, Failure> {
    if let Some(file) = args.option("--trajectory") {
        let points = sim_components::path::parse_trajectory(&read(file)?)
            .map_err(|line| Failure("cli-error-trajectory", format!("{file}:{line}")))?;
        if points.is_empty() {
            return Err(Failure("cli-error-empty-trace", file.into()));
        }
        points
            .iter()
            .try_for_each(|(t, pose)| one_per_axis(&format!("{file}, {t} s"), pose.len(), sim.machine.axes()))?;
        return Ok(Some(points));
    }
    let Some(file) = args.option("--path") else { return Ok(None) };
    let (text, reading) = (read(file)?, sim_components::program::Reading::of(cfg)?);
    let runs = sim_components::program::read_with(file, &text, sim.machine.axes(), sim.control.planned_pos(), &reading)
        .map_err(|e| Failure(e.key, format!("{file}:{}: {}", e.line, e.detail)))?;
    for (key, detail) in sim_components::program::notes(file, &text, &reading) {
        eprintln!("{}", tr.tr_arg(key, &detail));
    }
    let refused = |e: sim_components::CommandError| Failure(e.key, String::new());
    // A program with feeds is planned run by run (`Sim::plan_program`); one run at the axes' limits as a path file is.
    let Some(pieces) = sim_components::program::as_path(&runs) else {
        return sim.plan_program(&runs, args.flag("--time-optimal")).map(Some).map_err(refused);
    };
    let deviation = sim.path_deviation(pieces, args.flag("--time-optimal")).map_err(refused)?;
    // Not below what the figure can show: an arc with decimally rounded end coordinates is some 10 nm off.
    let shown = format!("{:.4}", deviation * 1e3);
    if shown != "0.0000" {
        eprintln!("{}", tr.tr_arg("path-deviation", &shown));
    }
    sim.plan_path(pieces, args.flag("--time-optimal")).map(Some).map_err(refused)
}

/// On the error stream: the faults (`--fault`, `[[fault]]`, and those a running simulation was given, `injected = true`),
/// one line each (`FaultLine`): what, how bad now, from when, and whether a drive's monitoring caught it (which monitor on
/// which motor, how long after the fault began, the stopping distance per axis and when the machine stood).
fn tell_faults(tr: &Translations, faults: &[sim_components::inject::FaultLine], motors: &[sim_core::MotorInfo]) {
    for f in faults {
        let what = format!("{} {}, {:.2} {} {:.4} s", f.part, f.kind, f.severity, tr.tr("cli-fault-from"), f.start_s);
        let line = if f.injected { "cli-fault-line-injected" } else { "cli-fault-line" };
        eprintln!("{}", tr.tr_arg(line, &what));
        match &f.detected {
            _ if !f.begun => eprintln!("{}", tr.tr("cli-fault-not-begun")),
            None => eprintln!("{}", tr.tr("cli-fault-undetected")),
            Some((trip, after)) => {
                let stopped = trip.stopped.map_or_else(|| "-".to_string(), |t| format!("{t:.4} s"));
                let detail = format!(
                    "{}: {}, {after:.4} s; {} ({stopped})",
                    tr.tr(trip.monitor.key()),
                    motors[trip.drive].id,
                    pose_text(&trip.stopping)
                );
                eprintln!("{}", tr.tr_arg("cli-fault-detected", &detail));
            }
        }
    }
}

fn pose_text(pose: &[f64]) -> String {
    pose.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(" ")
}

/// On the error stream: how the cycle's measured pass was started (effects.thermal_warm_start), by the largest change of
/// a rise over it (`analysis::WarmStart::change`); `None`: from cold. Not converged, with `repeat`
/// (`analysis::WarmStart::repeat`) beyond the tolerance, the cause: the cycle's motion does not repeat itself.
fn tell_start(tr: &Translations, change: Option<f64>, repeat: Option<f64>) {
    let tolerance = sim_components::analysis::WARM_START_TOLERANCE_K;
    let (key, arg) = match (change, repeat) {
        (None, _) => ("cli-thermal-start-cold", String::new()),
        (Some(c), _) if c <= tolerance => ("cli-thermal-start-warm", format!("{c:.3}")),
        (Some(_), Some(r)) if r > tolerance => ("cli-thermal-start-aperiodic", format!("{r:.3}")),
        (Some(c), _) => ("cli-thermal-start-unsettled", format!("{c:.3}")),
    };
    eprintln!("{}", tr.tr_arg(key, &arg));
}

/// On the error stream: the least clearance of a planned path to the obstacles, in mm, and its first pose in contact.
/// Nothing without obstacles. Then, apart from it, the least clearance between the machine's own parts that are not
/// joined, in mm, which two and at which pose, and (when it is below the clearance or a contact) that it fails; nothing
/// where the machine has no two parts to look at.
fn tell_plan(tr: &Translations, check: Option<sim_components::collision::PlanCheck>, limit: f64) {
    use sim_components::collision::Body;
    let Some(check) = check else { return };
    if check.nearest.is_some() {
        eprintln!("{}", tr.tr_arg("cli-planned-clearance", &format!("{:.1}", check.clearance * 1e3)));
    }
    if let Some(pose) = &check.contact {
        eprintln!("{}", tr.tr_arg("cli-planned-contact", &pose_text(pose)));
    }
    if let Some(own) = &check.own {
        let name = |body: Body| match body {
            Body::Box(i) => tr.tr_arg("cli-part-box", &(i + 1).to_string()),
            Body::Capsule(i) => tr.tr_arg("cli-part-capsule", &(i + 1).to_string()),
        };
        let detail = format!(
            "{:.1} mm, {} / {}, {}",
            own.clearance * 1e3,
            name(own.bodies[0]),
            name(own.bodies[1]),
            pose_text(&own.pose)
        );
        let key = if check.own_fails(limit) { "cli-planned-own-fails" } else { "cli-planned-own" };
        eprintln!("{}", tr.tr_arg(key, &detail));
    }
}

/// On the error stream: the least clearance of the run so far to the obstacles, in mm, and its first contact with one,
/// with effects.crash its largest contact force and its impact energy; and the drives' first trip (effects.
/// drive_monitoring): which monitor of which motor when, each drive's fault reaction, and the stopping distances.
fn tell_run(tr: &Translations, sim: &Sim) {
    if !sim.obstacles.is_empty() {
        eprintln!("{}", tr.tr_arg("cli-run-clearance", &format!("{:.1}", sim.least_clearance * 1e3)));
    }
    if let Some(c) = &sim.contact {
        let detail =
            format!("{}: {:.4} s, {:.4} /s, {}", sim.obstacles[c.obstacle].name, c.time, c.speed, pose_text(&c.pose));
        eprintln!("{}", tr.tr_arg("cli-run-contact", &detail));
        if sim.crash {
            let detail = format!("{:.1} N, {:.1} N, {:.4} J", c.peak_force, sim.contact_force, c.impact_energy);
            eprintln!("{}", tr.tr_arg("cli-run-impact", &detail));
        }
    }
    if let Some(why) = sim.pick_refused {
        eprintln!("{}", tr.tr(why));
    }
    tell_faults(tr, &sim.fault_report(), sim.machine.motors());
    if let Some(f) = &sim.control.fault {
        let motors = sim.machine.motors();
        let reactions: Vec<String> =
            (0..motors.len()).map(|k| tr.tr_arg(sim.control.fault_reaction(k).key(), motors[k].id)).collect();
        let detail =
            format!("{}: {}, {:.4} s; {}", tr.tr(f.monitor.key()), motors[f.drive].id, f.time, reactions.join(", "));
        eprintln!("{}", tr.tr_arg("cli-run-fault", &detail));
        let stopped = f.stopped.map_or_else(|| "-".to_string(), |t| format!("{t:.4} s"));
        eprintln!("{}", tr.tr_arg("cli-run-stopping", &format!("{} ({stopped})", pose_text(&f.stopping))));
    }
}

fn read(path: &str) -> Result<String, Failure> {
    sim_core::files::read_to_string(path).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))
}

/// `read` of a file with a version (`sim_core::upgrade`): an older one comes as this build reads it.
fn read_as(kind: Kind, path: &str) -> Result<String, Failure> {
    Ok(sim_core::upgrade::read(kind, read(path)?, path))
}

/// On the error stream: what was changed in the older files read since this was last said.
fn tell_upgrades(tr: &Translations) {
    for (key, detail) in sim_core::upgrade::noted() {
        eprintln!("{}", tr.tr_arg(key, &detail));
    }
}

/// `upgrade FILE`: a config, machine, task, project, line or settings file of an earlier version written as this one
/// has it, its comments kept: over the file, or to `--out`. What changed is said on the error stream.
fn upgrade(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let path = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let json = path.to_ascii_lowercase().ends_with(".json");
    let text = if json { sim_machines::json_to_toml(&read(path)?)? } else { read(path)? };
    let table: toml::Table =
        text.parse().map_err(|e: toml::de::Error| Failure("error-config-parse", format!("{path}: {e}")))?;
    let upgraded = sim_core::upgrade::upgrade(Kind::of(&table), &text)?;
    let out = match args.option("--out") {
        Some(out) => out,
        None if json && upgraded.is_some() => return Err(Failure("cli-error-missing-value", "--out FILE.toml".into())),
        None => path,
    };
    let (text, changes) = upgraded.unwrap_or((text, Vec::new()));
    for change in &changes {
        let (key, detail) = change.message();
        eprintln!("{}", tr.tr_arg(key, &detail));
    }
    if changes.is_empty() && out == path {
        eprintln!("{}", tr.tr_arg("cli-upgrade-none", path));
        return Ok(());
    }
    write_file(out, text.as_bytes())?;
    eprintln!("{}", tr.tr_arg("cli-upgrade-written", out));
    Ok(())
}

/// `replay <machine> --trace FILE`: the position setpoints of a drive trace run through the simulator.
/// Prints per motor how far simulated torque and following error are from the measured ones; `--out FILE`
/// also writes measured and simulated torque, speed and following error side by side, one line per row
/// of the trace. With `--tolerance NAME=LIMIT,...` (the names are the table's columns) the twin is judged instead: one
/// row per motor and limit, `motor,quantity,value,limit,result`, exit code 1 where a value is above its limit.
fn replay(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::trace::residual_names;
    let (entry, cfg) = machine_and_config(args)?;
    let machine = (entry.build)(&cfg)?;
    let motors = machine.motors().to_vec();
    let linear: Vec<_> = (0..motors.len()).map(|k| machine.motor_linear(k)).collect();
    let names: Vec<_> = [false, true].into_iter().filter(|l| linear.contains(l)).flat_map(residual_names).collect();
    let limits = match args.option("--tolerance") {
        None => None,
        Some(text) => {
            let bad = || Failure("cli-error-bad-argument", format!("--tolerance {text}"));
            let mut limits = std::collections::BTreeMap::new();
            for part in text.split(',') {
                let (name, value) = part.split_once('=').ok_or_else(bad)?;
                let name = name.trim();
                let limit = value.trim().parse::<f64>().ok().filter(|v| v.is_finite() && *v >= 0.0).ok_or_else(bad)?;
                if !names.contains(&name) || limits.insert(name, limit).is_some() {
                    return Err(bad());
                }
            }
            if linear.iter().any(|&l| !residual_names(l).iter().any(|n| limits.contains_key(n))) {
                return Err(bad());
            }
            Some(limits)
        }
    };
    let measured = load_trace(args, trace_file(args)?, &motors, tr)?.trace;
    let simulated = sim_components::trace::replay(entry, &cfg, &measured)?;
    match limits {
        None => {
            println!("motor,{}", names.join(","));
            for ((motor, &l), d) in motors.iter().zip(&linear).zip(differences(&measured, &simulated)) {
                let own = residual_names(l);
                let cells = names
                    .iter()
                    .map(|n| own.iter().position(|q| q == n).map(|k| format!("{:.6e}", d[k])).unwrap_or_default())
                    .collect::<Vec<_>>();
                println!("{},{}", motor.id, cells.join(","));
            }
        }
        Some(limits) => {
            println!("motor,quantity,value,limit,result");
            for ((motor, &l), d) in motors.iter().zip(&linear).zip(differences(&measured, &simulated)) {
                for (q, name) in residual_names(l).into_iter().enumerate() {
                    // A difference that is not a number is no pass.
                    if let Some(&limit) = limits.get(name) {
                        println!("{},{name},{:.6e},{limit:.6e},{}", motor.id, d[q], judged(d[q] <= limit));
                    }
                }
            }
        }
    }
    if args.option("--out").is_some() {
        let mut out = output(args, "--out")?;
        let ids: Vec<&str> = motors.iter().map(|m| m.id).collect();
        out.write_all(overlay_csv(&ids, &measured, &simulated).as_bytes()).map_err(io)?;
        out.flush().map_err(io)?;
    }
    Ok(())
}

/// `fit <machine>`: what a measurement says the config should be, as a table of the config's value, the
/// fitted one and its standard error, and on the error stream what to change in the config. With
/// `--trace FILE` the rigid values of each axis, or on a machine whose motors do not turn in proportion to its
/// axes or whose inertia changes with the pose (`trace::per_axis_fit`: the delta, the SCARA, the arm) the payload's
/// factor and per motor added inertia, friction and constant torque, on an arm or SCARA per link its mass factor and
/// first moment where the trace tells them from the motors' values, with what each value combines, what the trace
/// hardly excites and the pairs it cannot tell apart, and where the payload was picked or dropped during the trace
/// (`payload_step_s`) its factor before and after;
/// with `--stiffness` also the factor on the stiffness at `--stiffness-key` (the belts' by default) from the trace's
/// own moves; with `--sweep FILE` (a frequency response as `sweep` writes it, taken on motor `--sweep-motor` with
/// `--amplitude`) the load's resonance on the belt.
/// With `--dataset DIR --report OUT` the whole report of a dataset folder instead (`report::run`).
/// With `--within N` the twin is judged: each row whose fitted value is more than N standard errors from the config's
/// says FAIL (columns `apart` and `result`), exit code 1. With `--write FILE` the config is written with the fitted
/// values that are one key of it, and `[bounds]` of `--sigmas` standard errors (2 by default) about them.
fn fit(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let positive = |name: &str| -> Result<Option<f64>, Failure> {
        let value = args.number(name)?;
        match value.filter(|v| *v <= 0.0) {
            Some(v) => Err(Failure("cli-error-bad-argument", format!("{name} {v}"))),
            None => Ok(value),
        }
    };
    let (within, sigmas) = (positive("--within")?, positive("--sigmas")?);
    if args.option("--dataset").is_some() || args.option("--report").is_some() {
        // The report has no judgement or file of its own to write.
        if within.is_some() || sigmas.is_some() || args.option("--write").is_some() {
            return Err(Failure("cli-usage", String::new()));
        }
        return report::run(args, tr);
    }
    if sigmas.is_some() && args.option("--write").is_none() {
        return Err(Failure("cli-error-missing-value", "--write".into()));
    }
    let mut out = output(args, "--out")?;
    let (advice, result, rows) = fit_rows(args, tr, &mut *out, within)?;
    out.flush().map_err(io)?;
    advice.iter().for_each(|line| eprintln!("{line}"));
    // Nothing is written from a fit that failed.
    match args.option("--write") {
        Some(path) if result.is_ok() => write_fit(args, tr, &rows, path, sigmas.unwrap_or(2.0)),
        _ => result,
    }
}

/// One value of `fit` that has a config counterpart and a standard error: what `--within` judges and `--write` writes.
struct FitRow {
    quantity: String,
    of: String,
    config: f64,
    fitted: f64,
    error: f64,
}

/// The table of `fit` as it is written: with `--within` two columns more, how many standard errors the fitted value is
/// from the config's and the result (`ok`, `FAIL`, or `not judged` where the row has no standard error or no config's value).
struct FitTable<'a> {
    out: &'a mut dyn Write,
    within: Option<f64>,
    rows: Vec<FitRow>,
}

impl FitTable<'_> {
    fn header(&mut self) -> Result<(), Failure> {
        // "units" is the last of the six columns: the unit of the row's numbers, empty where there is none to name.
        let columns = if self.within.is_some() { ",apart,result" } else { "" };
        writeln!(self.out, "quantity,of,config,fitted,standard_error,units{columns}").map_err(io)
    }

    /// `line` is the row's six columns; `values` its config's value, the fitted one and the standard error, where it has them.
    fn row(&mut self, line: String, quantity: &str, of: &str, values: Option<[f64; 3]>) -> Result<(), Failure> {
        self.note(quantity, of, values);
        let Some(limit) = self.within else { return writeln!(self.out, "{line}").map_err(io) };
        let apart = values.filter(|[c, f, e]| c.is_finite() && f.is_finite() && *e > 0.0 && e.is_finite());
        let judgement = match apart {
            Some([c, f, e]) => {
                let apart = (f - c).abs() / e;
                format!("{apart:.2},{}", judged(apart <= limit))
            }
            None => ",not judged".into(),
        };
        writeln!(self.out, "{line},{judgement}").map_err(io)
    }

    /// A row of `identify`'s tables as the six columns: a config value that is judged in scientific notation, one that is
    /// not (a change's zero) as written, none as empty.
    fn fit_row(&mut self, r: &sim_components::identify::FitRow) -> Result<(), Failure> {
        let config = match r.config {
            Some(c) if r.judged => format!("{c:.6e}"),
            Some(c) => c.to_string(),
            None => String::new(),
        };
        let line = format!("{},{},{config},{:.6e},{:.3e},{}", r.quantity, r.of, r.fitted, r.error, r.units);
        self.row(line, r.quantity, &r.of, r.judged.then(|| [r.config.unwrap_or(f64::NAN), r.fitted, r.error]))
    }

    fn note(&mut self, quantity: &str, of: &str, values: Option<[f64; 3]>) {
        if let Some([config, fitted, error]) = values {
            self.rows.push(FitRow { quantity: quantity.into(), of: of.into(), config, fitted, error });
        }
    }
}

/// The table of `fit` written to `out`, what to change in the config, the failure that came after the table, and the
/// values the table has a config counterpart and standard error for.
fn fit_rows(
    args: &Args,
    tr: &Translations,
    out: &mut dyn Write,
    within: Option<f64>,
) -> Result<(Vec<String>, Result<(), Failure>, Vec<FitRow>), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let machine = (entry.build)(&cfg)?;
    if args.option("--trace").is_none() && args.option("--sweep").is_none() {
        return Err(Failure("cli-error-missing-value", "--trace | --sweep".into()));
    }
    let (mut advice, mut result) = (Vec::new(), Ok(()));
    let mut table = FitTable { out, within, rows: Vec::new() };
    table.header()?;
    if args.option("--trace").is_some() && !sim_components::trace::per_axis_fit(machine.as_ref()) {
        let measured = load_trace(args, trace_file(args)?, machine.motors(), tr)?.trace;
        match fit_joints(entry, &cfg, &measured)? {
            Some(fit) => {
                for row in fit.rows() {
                    table.fit_row(&row)?;
                }
                advice.extend(fit.advice().iter().map(|(key, detail)| tr.tr_arg(key, detail)));
            }
            None => advice.push(tr.tr("fit-joints-skipped").to_string()),
        }
    } else if args.option("--trace").is_some() {
        let measured = load_trace(args, trace_file(args)?, machine.motors(), tr)?.trace;
        for (axis, fit) in machine.axes().iter().zip(fit_rigid(entry, &cfg, &measured)?) {
            let Some(fit) = fit else {
                advice.push(tr.tr_arg("fit-axis-skipped", axis.id));
                continue;
            };
            for row in fit.rows(axis.id) {
                table.fit_row(&row)?;
            }
            advice.extend(fit.advice(axis.id).iter().map(|(key, detail)| tr.tr_arg(key, detail)));
        }
    }
    if args.flag("--stiffness") {
        let measured = load_trace(args, trace_file(args)?, machine.motors(), tr)?.trace;
        let key = args.option("--stiffness-key").unwrap_or(BELT_STIFFNESS_KEY);
        match fit_move_stiffness(entry, &cfg, &measured, key) {
            Ok(fit) => {
                let line = format!("stiffness_factor,{key},{:.6e},{:.6e},{:.3e},", 1.0, fit.factor, fit.error);
                table.row(line, "stiffness_factor", key, Some([1.0, fit.factor, fit.error]))?;
                table.row(format!("ringing_rms_nm,{key},,{:.6e},,", fit.ringing), "ringing_rms_nm", key, None)?;
                let line = format!("ringing_left_rms_nm,{key},,{:.6e},,", fit.residual);
                table.row(line, "ringing_left_rms_nm", key, None)?;
                let (key, detail) = fit.advice();
                advice.push(tr.tr_arg(key, &detail));
            }
            // A failure like any other, after what else the trace gave has been written.
            Err(e) => result = Err(Failure(e.key, e.detail)),
        }
    }
    if let Some(path) = args.option("--sweep") {
        let measured = parse_sweep(&read(path)?)?;
        let motor = args.whole("--sweep-motor", 0, 0, machine.motors().len().saturating_sub(1))?;
        match fit_sweep(
            entry,
            &cfg,
            motor,
            &measured,
            number(args, "--amplitude", default_sweep_amplitude(entry, &cfg)?)?,
        )? {
            Some(fit) => {
                let (id, (config, fitted)) = (machine.motors()[motor].id, (fit.config, fit.fitted));
                let line = format!(
                    "resonance_hz,{id},{:.6e},{:.6e},{:.3e},Hz",
                    config.frequency, fitted.frequency, fitted.frequency_error
                );
                table.row(
                    line,
                    "resonance_hz",
                    id,
                    Some([config.frequency, fitted.frequency, fitted.frequency_error]),
                )?;
                let line = format!("resonance_damping,{id},{:.6e},{:.6e},,", config.damping, fitted.damping);
                table.row(line, "resonance_damping", id, None)?;
                let (key, detail) = fit.advice();
                advice.push(tr.tr_arg(key, &detail));
            }
            // A failure like any other, after what the trace gave has been written.
            None => result = Err(Failure("fit-no-resonance", String::new())),
        }
    }
    Ok((advice, result, table.rows))
}

/// `fit --write FILE`: the config as the command line gives it, with each fitted quantity that is exactly one key of it
/// set to the fitted value and a `[bounds]` entry of `sigmas` standard errors either side of it. Only the factor on a
/// stiffness (`--stiffness`) is one key; every other quantity of the table is the trace's value of what several keys
/// make up (the moved mass of an axis, a friction that the motor, gearbox and guide share) or of none, and is named on
/// the error stream with the reason, as is a key the file cannot take. The payload's factor of a joint fit is not
/// written either: on a cycle that picks and places, the trace holds the payload part of the time, and the factor is a
/// share of that time as much as of the mass (the delta's cycle with 4 kg against its 3 kg came out at 0.72 times the
/// config's). Comments of the written file are not kept and its keys come in alphabetical order (`Config::to_text`).
fn write_fit(args: &Args, tr: &Translations, rows: &[FitRow], path: &str, sigmas: f64) -> Result<(), Failure> {
    let (entry, resolved) = machine_and_config(args)?;
    // The file would hold the dimensions as they were beside a stiffness fitted at another size.
    no_resize(args)?;
    // What the file holds: the config before the parts it names are put in, so that those stay named.
    let (_, mut file) = named_config(args)?;
    for assignment in args.options("--set") {
        sim_components::set_config_text(entry, &mut file, assignment)?;
    }
    let mut written = Vec::new();
    for row in rows {
        let name = format!("{} {}", row.quantity, row.of);
        if row.quantity != "stiffness_factor" {
            eprintln!("{}", tr.tr_arg("cli-fit-write-lumped", &name));
            continue;
        }
        // The factor and its error relative to the config's own, which is 1.
        let (factor, error) = (row.fitted / row.config, row.error / row.config.abs());
        match fitted_band(entry, &file, &resolved, &row.of, factor, error, sigmas) {
            Ok(band) => written.push((row.of.clone(), band)),
            Err(reason) => eprintln!("{}", tr.tr_arg(reason, &name)),
        }
    }
    if written.is_empty() {
        return Err(Failure("cli-fit-write-nothing", path.into()));
    }
    for (key, [value, low, high]) in &written {
        sim_components::analysis::set_bounded(&mut file, key, *value)?;
        let bound = format!("bounds.{key}");
        // A bound the file has not got yet is added.
        file.set_text_within(&format!("{bound} = [{low:?}, {high:?}]"), &file.clone(), &[bound.as_str()])?;
    }
    let text = file.to_text()?;
    // What is written has to load again, with its bounds read.
    let loaded = sim_components::load_config(entry, &text)?;
    sim_components::analysis::bounds(&loaded)?;
    write_file(path, text.as_bytes())?;
    eprintln!("{}", tr.tr_arg("cli-fit-write-done", path));
    Ok(())
}

/// The value `factor` times that of `key` and its band `[low, high]` of `sigmas` times `error` (relative) either side,
/// or the translation key of why it is not written: the file has no such key (`cli-fit-write-no-key`), a named part
/// sets it (the file's value is not the one the fit used: `cli-fit-write-by-part`), or the fitted value or its error is
/// not usable (`cli-fit-write-refused`). A value or bound the machine's readers refuse (a stiffness at or below 0) is
/// pulled in to the nearest one they take.
fn fitted_band(
    entry: &'static MachineEntry,
    file: &Config,
    resolved: &Config,
    key: &str,
    factor: f64,
    error: f64,
    sigmas: f64,
) -> Result<[f64; 3], &'static str> {
    let (Ok(base), Ok(own)) = (resolved.f64(key), file.f64(key)) else { return Err("cli-fit-write-no-key") };
    if (own - base).abs() > 1e-9 * base.abs() {
        return Err("cli-fit-write-by-part");
    }
    let builds = |v: f64| {
        let mut at = file.clone();
        sim_components::analysis::set_bounded(&mut at, key, v).is_ok()
            && sim_components::catalog::resolve(entry, &at).and_then(|r| (entry.build)(&r)).is_ok()
    };
    let value = base * factor;
    if !(error.is_finite() && error > 0.0 && value.is_finite() && builds(value)) {
        return Err("cli-fit-write-refused");
    }
    // Halving between the value and the bound found refused: the bound is the nearest one that builds.
    let taken = |bound: f64| {
        if builds(bound) {
            return bound;
        }
        let (mut good, mut bad) = (value, bound);
        for _ in 0..60 {
            let middle = 0.5 * (good + bad);
            if builds(middle) { good = middle } else { bad = middle }
        }
        good
    };
    let half = sigmas * base.abs() * error;
    Ok([value, taken(value - half), taken(value + half)])
}

/// The trace of the file `path`: through the mapping file `--map` (a vendor export; see
/// docs/measurement-procedure.md), or without one in the simulator's own columns for `motors`. Where a
/// machine is replayed or fitted, the mapping's motors have to be the machine's, in its order. How the export was
/// read other than it says (lines skipped, a time without unit taken as ms) goes to stderr.
fn load_trace(args: &Args, path: &str, motors: &[sim_core::MotorInfo], tr: &Translations) -> Result<Imported, Failure> {
    let text = decode(&sim_core::files::read(path).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))?);
    let imported = match args.option("--map") {
        Some(map) => {
            let imported = import(&text, &Mapping::parse(&read(map)?)?)?;
            if !motors.is_empty() && imported.trace.motors.len() != motors.len() {
                return Err(Failure(
                    "error-import-map",
                    format!("{} [[motor]] for {} motors", imported.trace.motors.len(), motors.len()),
                ));
            }
            imported.notes.iter().for_each(|(key, detail)| eprintln!("{}", tr.tr_arg(key, detail)));
            imported
        }
        None => {
            let trace = Trace::parse(&text, motors)?;
            Imported {
                ids: motors.iter().map(|m| m.id.to_string()).collect(),
                torque_setpoints: vec![None; trace.motors.len()],
                notes: Vec::new(),
                trace,
            }
        }
    };
    // A trace of a header alone has no first or last time to take: every command here reads one.
    if imported.trace.time.is_empty() {
        return Err(Failure("cli-error-empty-trace", path.into()));
    }
    Ok(imported)
}

/// The file `--trace` names.
fn trace_file(args: &Args) -> Result<&str, Failure> {
    args.option("--trace").ok_or(Failure("cli-error-missing-value", "--trace".into()))
}

/// One line of the `identify` table: quantity, motor, value, standard error and the 95 % interval.
fn estimate_row(out: &mut dyn Write, name: &str, of: &str, e: Estimate) -> Result<(), Failure> {
    let (low, high) = e.interval();
    writeln!(out, "{name},{of},{:.6e},{:.3e},{low:.6e},{high:.6e}", e.value, e.error).map_err(io)
}

/// A value without an error (a fit quality), in the same table.
fn value_row(out: &mut dyn Write, name: &str, of: &str, value: f64) -> Result<(), Failure> {
    writeln!(out, "{name},{of},{value:.6e},,,").map_err(io)
}

fn two_mass_rows(out: &mut dyn Write, of: &str, m: &TwoMass) -> Result<(), Failure> {
    let rows = [
        ("total_inertia_kg_m2", m.total_inertia),
        ("motor_side_inertia_kg_m2", m.motor_inertia),
        ("load_side_inertia_kg_m2", m.load_inertia),
        ("stiffness_nm_rad", m.stiffness),
        ("damping_nm_s_rad", m.damping),
        ("resonance_hz", m.resonance),
        ("anti_resonance_hz", m.anti_resonance),
    ];
    rows.into_iter().try_for_each(|(name, e)| estimate_row(out, name, of, e))
}

/// `identify [MACHINE] --trace FILE [--map FILE]`: one motor's drive train from its own trace, with no
/// machine config: inertia, friction (Coulomb, viscous, Stribeck, LuGre presliding stiffness), constant
/// torque, and the lag and dead time from torque setpoint to torque (where mapped) and from position
/// setpoint to position. `--motor N` picks the motor (default 0). `--from HZ --to HZ` also computes the
/// frequency response torque to speed from the trace (which needs an excitation in it) and fits the
/// two-mass model to it; `--sweep FILE` fits it to a measured response instead. `--step-from S [--step-to S]`
/// fits the ringing of the speed after a torque step, and with `--motor-inertia KGM2` (rotor and what sits on
/// it) and the fitted total inertia the two-mass model. Every value with its standard error and 95 %
/// interval, and how well each model reproduces the trace; `--overlay FILE` writes measured and modelled
/// signals side by side. Without `--map` the trace is in the simulator's columns of MACHINE.
fn identify(args: &Args, tr: &Translations) -> Result<(), Failure> {
    if args.option("--trace").is_none() && args.option("--sweep").is_none() {
        return Err(Failure("cli-error-missing-value", "--trace | --sweep".into()));
    }
    let mut out = output(args, "--out")?;
    writeln!(out, "quantity,of,value,standard_error,ci95_low,ci95_high").map_err(io)?;
    let mut result = Ok(());
    let mut overlay: Vec<(String, Vec<f64>)> = Vec::new();
    let mut time = Vec::new();
    if args.option("--trace").is_some() {
        let motors = match args.option("--map") {
            Some(_) => Vec::new(),
            None => {
                let (entry, cfg) = machine_and_config(args)?;
                (entry.build)(&cfg)?.motors().to_vec()
            }
        };
        let imported = load_trace(args, trace_file(args)?, &motors, tr)?;
        let k = args.whole("--motor", 0, 0, MOST)?;
        let (Some(m), Some(id)) = (imported.trace.motors.get(k), imported.ids.get(k)) else {
            return Err(motor_index(imported.ids.iter().map(String::as_str), imported.ids.len()));
        };
        let t = &imported.trace.time;
        time.clone_from(t);
        let found = Identified::of(t, m, imported.torque_setpoints[k].as_deref());
        for (name, e) in found.estimates() {
            estimate_row(&mut *out, name, id, e)?;
        }
        for (name, value) in found.qualities() {
            value_row(&mut *out, name, id, value)?;
        }
        let has_setpoint = imported.torque_setpoints[k].is_some();
        if found.friction.is_none() {
            eprintln!("{}", tr.tr_arg("error-identify-friction", id));
        }
        if found.position_loop.is_none() || (has_setpoint && found.current_loop.is_none()) {
            eprintln!("{}", tr.tr_arg("error-identify-lag", id));
        }
        let total_inertia = found.friction.as_ref().map(|f| f.inertia);
        if let Some(f) = &found.friction {
            overlay.push(("torque_measured".into(), m.torque.clone()));
            overlay.push(("torque_model".into(), f.model.clone()));
        }
        for (name, lag, output) in
            [("current_loop", &found.current_loop, &m.torque), ("position_loop", &found.position_loop, &m.angle)]
        {
            if let Some(l) = lag {
                overlay.push((format!("{name}_measured"), output.clone()));
                overlay.push((format!("{name}_model"), l.model.clone()));
            }
        }
        if let (Some(from), Some(to)) = (args.number("--from")?, args.number("--to")?) {
            if !(from > 0.0 && to > from) {
                return Err(Failure("cli-error-bad-argument", format!("--from {from} --to {to}")));
            }
            match frequency_response(t, &m.torque, &m.speed, &log_spaced(from, to, SWEEP_POINTS)) {
                Some(response) => {
                    value_row(
                        &mut *out,
                        "response_lowest_coherence",
                        id,
                        response.iter().map(|(_, c)| *c).fold(1.0, f64::min),
                    )?;
                    let points: Vec<_> = response.into_iter().map(|(p, _)| p).collect();
                    match two_mass(&points) {
                        Some(model) => two_mass_rows(&mut *out, id, &model)?,
                        None => result = Err(Failure("error-identify-two-mass", String::new())),
                    }
                }
                None => result = Err(Failure("error-identify-response", String::new())),
            }
        }
        if let Some(from) = args.number("--step-from")? {
            match ringing(t, &m.speed, from, number(args, "--step-to", t.last().copied().unwrap_or_default())?) {
                Some(r) => {
                    estimate_row(&mut *out, "ringing_frequency_hz", id, r.frequency)?;
                    estimate_row(&mut *out, "ringing_damping_ratio", id, r.damping_ratio)?;
                    value_row(&mut *out, "ringing_fit_percent", id, r.quality.fit_percent)?;
                    if let (Some(motor), Some(total)) = (args.number("--motor-inertia")?, total_inertia) {
                        two_mass_rows(
                            &mut *out,
                            id,
                            &two_mass_from_ringing(&r, total, Estimate { value: motor, error: 0.0 }),
                        )?;
                    }
                }
                None => result = Err(Failure("error-identify-ringing", String::new())),
            }
        }
    }
    if let Some(path) = args.option("--sweep") {
        match two_mass(&parse_sweep(&read(path)?)?) {
            Some(model) => two_mass_rows(&mut *out, "sweep", &model)?,
            None => result = Err(Failure("error-identify-two-mass", String::new())),
        }
    }
    out.flush().map_err(io)?;
    if let Some(path) = args.option("--overlay") {
        let mut file = Atomic::create(path)?;
        let names: Vec<&str> = overlay.iter().map(|(n, _)| n.as_str()).collect();
        writeln!(file, "time,{}", names.join(",")).map_err(io)?;
        for (row, t) in time.iter().enumerate() {
            let values: Vec<String> = overlay.iter().map(|(_, v)| format!("{:.9e}", v[row])).collect();
            writeln!(file, "{t:.9e},{}", values.join(",")).map_err(io)?;
        }
        file.flush().map_err(io)?;
    }
    result
}

/// `check-dataset DIR`: what keeps a dataset folder from being published (datasets/README.md).
fn check_dataset(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let dir = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let problems = sim_components::dataset::check(std::path::Path::new(dir));
    if problems.is_empty() {
        println!("{}", tr.tr_arg("dataset-ok", dir));
        return Ok(());
    }
    problems.iter().for_each(|p| println!("{}", tr.tr_arg("dataset-problem", p)));
    Err(Failure("dataset-problem", format!("{} problems in {dir}", problems.len())))
}

/// `parameters <machine>`: per motor, the drive settings of the config with the SINAMICS parameter that takes each, and its
/// value in that parameter's unit (`sim_components::parameters`). The config is read as the file states it, with
/// `--set` applied: the drive part is read before the parts are resolved.
fn parameters(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::parameters::{Error, Family, list_resolved};
    // The drive part is read from the config as named (the parts are emptied once resolved); the values come from the
    // resolved one with `--set` on top, as in every command.
    let (entry, named) = named_config(args)?;
    let (_, cfg) = machine_and_config(args)?;
    let family = match args.option("--family") {
        Some(text) => Some(
            Family::parse(text).ok_or_else(|| Failure("cli-error-choice", format!("--family {text} (s120, s210)")))?,
        ),
        None => None,
    };
    let rows = list_resolved(entry, &named, &cfg, family).map_err(|e| match e {
        Error::Config(e) => e.into(),
        e => Failure(e.message().0, e.message().1.to_string()),
    })?;
    // Six significant digits, without the trailing zeros of a fixed notation.
    let number = |x: f64| {
        if x != 0.0 && !(1e-4..1e7).contains(&x.abs()) {
            return format!("{x:.5e}");
        }
        let text = format!("{x:.6}");
        text.trim_end_matches('0').trim_end_matches('.').to_string()
    };
    let mut out = output(args, "--out")?;
    writeln!(out, "motor,key,value,unit,parameter,name,parameter_value,parameter_unit,basis").map_err(io)?;
    for r in &rows {
        let converted = r.parameter_value.map_or(String::new(), number);
        writeln!(
            out,
            "{},{},{},{},{},{},{converted},{},{}",
            r.motor,
            r.key,
            number(r.value),
            r.unit,
            r.parameter,
            r.name,
            r.parameter_unit,
            r.basis.name()
        )
        .map_err(io)?;
    }
    out.flush().map_err(io)?;
    eprintln!("{}", tr.tr("parameters-note"));
    Ok(())
}

fn io(e: std::io::Error) -> Failure {
    Failure("cli-error-io", e.to_string())
}

/// A file written beside its target and moved over it by `flush`, which every command calls once it has all it
/// writes: a command that fails before that, or is killed, leaves the target as it was, not emptied or cut short.
/// Writing after the `flush` is an error.
struct Atomic {
    writer: Option<std::io::BufWriter<std::fs::File>>,
    temp: std::path::PathBuf,
    target: std::path::PathBuf,
}

impl Atomic {
    fn create(path: &str) -> Result<Box<dyn Write>, Failure> {
        let target = std::path::PathBuf::from(path);
        // Only a file, or a name where nothing is, is replaced. A device or a pipe (`/dev/null`, and Windows' `NUL`,
        // whose metadata is an error) is written to directly: there is nothing to replace.
        let place = sim_core::files::place(&target).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))?;
        let replaced = match std::fs::metadata(&place) {
            Ok(m) => m.is_file(),
            Err(e) => e.kind() == std::io::ErrorKind::NotFound,
        };
        if !replaced {
            return Ok(Box::new(std::io::BufWriter::new(std::fs::File::create(&place).map_err(io)?)));
        }
        let (temp, file) =
            sim_core::files::create_beside(&target).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))?;
        Ok(Box::new(Atomic { writer: Some(std::io::BufWriter::new(file)), temp, target }))
    }
}

impl Write for Atomic {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        match &mut self.writer {
            Some(writer) => writer.write(buf),
            None => Err(std::io::Error::other("written after it was closed")),
        }
    }
    fn flush(&mut self) -> std::io::Result<()> {
        let Some(writer) = self.writer.take() else { return Ok(()) };
        let done = writer.into_inner().map_err(|e| e.into_error()).and_then(|file| file.sync_all());
        sim_core::files::finish(&self.temp, &self.target, done)
    }
}

impl Drop for Atomic {
    fn drop(&mut self) {
        if self.writer.take().is_some() {
            let _ = std::fs::remove_file(&self.temp);
        }
    }
}

/// `bytes` as the whole file `path`, replacing it only when all of it is written.
fn write_file(path: &str, bytes: &[u8]) -> Result<(), Failure> {
    let mut file = Atomic::create(path)?;
    file.write_all(bytes).and_then(|()| file.flush()).map_err(|e| Failure("cli-error-io", format!("{path}: {e}")))
}

/// Where the CSV goes: the file named by `option` (a workbook where it ends in .xlsx), or standard output.
fn output(args: &Args, option: &str) -> Result<Box<dyn Write>, Failure> {
    match args.option(option) {
        Some(path) if export::is_workbook(path) => {
            let name = args.positional(0).unwrap_or("table").into();
            Ok(Box::new(export::Table { path: path.into(), name, csv: Vec::new() }))
        }
        Some(path) => Atomic::create(path),
        None => Ok(Box::new(std::io::stdout().lock())),
    }
}

/// `optimise <machine>`: a shorter cycle that still passes every verdict, found by trying corner blending
/// and higher axis limits, with input shaping where a faster setting fails on settling alone, lower lifts down to
/// `profile.min_clearance_m` and lifts rounded through a via point (`--runs N` cycles at most, 40 by default). Prints
/// the cycle time and what to change in the config; per changed lift its segments, height before and after, and via point.
/// The result passes every verdict in the error bands of the config's `[bounds]` too: where the fastest setting found
/// fails there, the search's steps are gone back to the fastest that passes (rows `bands_*`, and on the error stream
/// what the bands cost). `--worst` judges at the worst corner of all bounds at once instead (`verdict_worst`, rows
/// `worst_*`), judging the search's steps from the fastest down. `--nominal` judges the config as written alone. `--pareto FILE`
/// writes the settings that no other beats in cycle time, energy per cycle from the supply and peak motor utilisation at once, as CSV.
fn optimise(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let cfg = path_instead(args, entry, cfg)?;
    let runs = args.whole("--runs", 40, 1, MOST)?;
    let options = sim_components::analysis::OptimiseOptions {
        max_runs: runs,
        robust: !args.flag("--nominal"),
        pareto: args.option("--pareto").is_some(),
        worst: args.flag("--worst"),
    };
    // The failing checks of a cycle that fails as configured by their labels, a linear motor's speed in m/s.
    let found = sim_components::analysis::optimise_cycle_with(entry, &cfg, &options).map_err(|e| match e.key() {
        key @ "error-cycle-fails-already" => {
            let linear = (entry.build)(&cfg).is_ok_and(|m| m.motor_linear(0));
            Failure(key, sim_components::report::check_labels(e.detail(), linear, tr))
        }
        _ => Failure::from(e),
    })?;
    let mut out = output(args, "--out")?;
    writeln!(out, "setting,before,after").map_err(io)?;
    writeln!(out, "cycle_s,{:.4},{:.4}", found.before.duration, found.after.duration).map_err(io)?;
    writeln!(out, "dwell_error_peak_m,{:.3e},{:.3e}", found.before.dwell_error_peak, found.after.dwell_error_peak)
        .map_err(io)?;
    let (before, after) = (found.before.dwell_angle_error_peak, found.after.dwell_angle_error_peak);
    writeln!(out, "dwell_angle_error_peak_rad,{before:.3e},{after:.3e}").map_err(io)?;
    if let Some(robust) = &found.robust {
        // The fastest setting on the verdicts as written, what it fails in the bands (or at the worst corner), and how
        // far the result went back.
        let judged = if robust.worst { "worst" } else { "bands" };
        writeln!(out, "{judged}_fastest_cycle_s,,{:.4}", robust.nominal_duration).map_err(io)?;
        writeln!(out, "{judged}_fastest_fails,,{}", robust.nominal_fails.join(" ")).map_err(io)?;
        writeln!(out, "{judged}_steps_back,,{}", robust.steps_back).map_err(io)?;
        // Failed by the cycle as configured already: the result is not judged on them.
        writeln!(out, "{judged}_excused,,{}", robust.excused.join(" ")).map_err(io)?;
        let key = if robust.worst { "cli-optimise-runs-worst" } else { "cli-optimise-runs" };
        eprintln!("{}", tr.tr_arg(key, &format!("{} + {}", found.runs, robust.runs)));
    }
    if let Some(path) = args.option("--pareto") {
        let mut front = Atomic::create(path)?;
        writeln!(front, "cycle_s,energy_j,peak_utilisation,velocity_factor,acceleration_factor,jerk_factor,corner_blending,input_shaping").map_err(io)?;
        for p in &found.front {
            let [v, a, j] = p.factors;
            writeln!(
                front,
                "{:.4},{:.3},{:.4},{v:.4},{a:.4},{j:.4},{},{}",
                p.duration, p.energy, p.utilisation, p.blending, p.shaping
            )
            .map_err(io)?;
        }
        front.flush().map_err(io)?;
    }
    // The new cycle itself is TOML with commas; its lifts say what changed in it.
    for (path, before, after) in found.changes.iter().filter(|c| c.0 != "cycle.segment") {
        writeln!(out, "{path},{before},{after}").map_err(io)?;
    }
    // A move given a way round the obstacles: its via points (the lines through them are rounded within corners_m).
    for route in &found.routes {
        let point: Vec<String> = route
            .via
            .iter()
            .map(|point| point.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(" "))
            .collect();
        writeln!(out, "cycle.segment[{}].via_m,,{}", route.segment, point.join("; ")).map_err(io)?;
    }
    for lift in &found.lifts {
        let [a, b, c] = lift.segments;
        writeln!(out, "cycle.segment[{a}-{b}-{c}].lift_m,{:.4},{:.4}", lift.before, lift.after).map_err(io)?;
        if let Some(via) = &lift.via {
            // Points apart by "; " (several for a height profile), axes by spaces.
            let point: Vec<String> =
                via.iter().map(|point| point.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(" ")).collect();
            writeln!(out, "cycle.segment[{a}-{b}-{c}].via_m,,{}", point.join("; ")).map_err(io)?;
        }
        if let Some(corner) = lift.corners {
            writeln!(out, "cycle.segment[{a}-{b}-{c}].corners_m,,{corner:.6}").map_err(io)?;
        }
    }
    out.flush().map_err(io)
}

/// `search <machine>`: every motor of the catalogue on the cycle of the config, each with the drive the catalogue
/// pairs with it, the passing ones first, cheapest first (installed weight stands in for the price). `--series
/// PREFIX` limits it to article numbers starting that way, `--supply` picks 230v or 400v (S210) or s120 (the S120
/// motors and Motor Modules), by default the config's own `parts.motor_supply`, else 400v; or any other of
/// `catalog::supplies` (another maker's at a line voltage, or the S210 with the new 6SL5310 converters). `--vendor NAME`
/// keeps the supplies of that maker (`vendor_of`; "all" every maker), all of them where `--supply` names none; the
/// candidates of several supplies are ranked together, each with its supply. `--gearboxes SERIES` also tries each motor
/// with the fitting gearboxes of that series, on a machine that has a gearbox; a motor none fits with the config's own
/// gearbox. SERIES is a maker (`wittenstein`), a maker's series (`wittenstein-sp`, `neugart-ple`, `siemens-nrk`), "" for
/// all, or a prefix of the size (`NRK`, as before); see `catalog::gearboxes_for_motor`. `--axes` tries every motor on
/// every axis of the catalogue of the machine's kind as well, the axis's weight in the cost: belt axes, and for a screw,
/// rack or linear motor machine the ball screws and guide sets (`catalog::mech_axes`; a linear motor machine's motors
/// are the supply's linear motors). `--motor-id ID` sizes one motor of a machine with several (a
/// machine file's): each candidate becomes that motor's own `[parts.ID]`, the other motors stay as the config has them,
/// and the cost, the tightest check, the peak torque and the winding rise are that motor's alone (`catalog::search_motor`);
/// not with `--axes`. Says on the error stream how many candidates could not be simulated (the reason is in the table),
/// with `--gearboxes` how many motors no gearbox of the series fits, and how long the search
/// took on how many processors.
///
/// The wide table (`search::Figures`) follows the parts and the tightest check: rank, front (`search::front`), cycle
/// time, energy, thermal and drive current utilisation, following and settling error, inertia ratio, the failing checks,
/// what is estimated, and one column `u_<check>` per check. `--rank-by` orders the passing ones (`search::rank_by`),
/// `--drives paired|neighbours|all` the drives tried with each motor (`catalog::Drives`), several `--config FILE` with
/// `--weights` a duty mix (`catalog::Options::duties`), and `--robust N` judges the first N passing ones at the worst
/// corner of their bounds (`search::robust_ranking`), with four columns more and on the error stream whether the order
/// changes.
/// The supplies a search on `cfg` runs at: `--supply`, else the config's own (`parts.motor_supply`), else 400 V; with
/// `--vendor` that maker's supplies ("all": every one), all of them unless `--supply` names one.
fn search_supplies_of(args: &Args, cfg: &Config) -> Result<Vec<&'static str>, Failure> {
    use sim_components::catalog::{Parts, supplies, vendor_of};
    let own_supply = Parts::of(cfg).map(|p| p.supply.to_string()).unwrap_or_default();
    let supply = args.option("--supply").or(Some(own_supply.as_str()).filter(|s| !s.is_empty())).unwrap_or("400v");
    let vendor = args.option("--vendor").filter(|v| *v != "all");
    let every = args.option("--supply").is_none() && args.option("--vendor").is_some();
    let supplies: Vec<&'static str> = supplies()
        .iter()
        .copied()
        .filter(|s| (every || *s == supply) && vendor.is_none_or(|v| vendor_of(s) == v))
        .collect();
    if supplies.is_empty() {
        // Without a vendor of this name its supplies would be an empty list; with one they are the way out.
        let vendors: std::collections::BTreeSet<&str> =
            sim_components::catalog::supplies().iter().map(|s| vendor_of(s)).collect();
        let known = vendor.is_none_or(|v| vendors.contains(v));
        let of = |s: &&&str| vendor.is_none_or(|v| vendor_of(s) == v);
        let (given, names): (String, Vec<&str>) = if known {
            (format!("--supply {supply}"), sim_components::catalog::supplies().iter().filter(of).copied().collect())
        } else {
            (format!("--vendor {}", vendor.unwrap_or_default()), vendors.into_iter().collect())
        };
        return Err(Failure("cli-error-choice", format!("{given} ({})", names.join(", "))));
    }
    Ok(supplies)
}

/// `--drives paired|neighbours|all` and `--rank-by CRITERIA` of `search` and `compare-kinematics`. With a price list
/// (`--prices` of `search`) the default ranking is by price; `price` without one is refused.
fn search_choices(
    args: &Args,
    prices: bool,
) -> Result<(sim_components::catalog::Drives, Vec<(sim_components::search::Criterion, f64)>), Failure> {
    use sim_components::search::Criterion;
    let drives = args.option("--drives").unwrap_or("paired");
    let drives = drives
        .parse()
        .map_err(|_| Failure("cli-error-choice", format!("--drives {drives} (paired, neighbours, all)")))?;
    let by = args.option("--rank-by").unwrap_or(if prices { "price" } else { "cost" });
    let by = sim_components::search::parse_ranking(by).ok_or_else(|| {
        let names: Vec<&str> = sim_components::search::CRITERIA.iter().map(|(name, _)| *name).collect();
        Failure("cli-error-choice", format!("--rank-by {by} ({})", names.join(", ")))
    })?;
    if !prices && by.iter().any(|(c, _)| *c == Criterion::Price) {
        return Err(Failure("cli-error-prices-needed", String::new()));
    }
    Ok((drives, by))
}

/// `--prices FILE` of `search`: the user's price list (`catalog::PriceList`).
fn price_list(args: &Args) -> Result<Option<sim_components::catalog::PriceList>, Failure> {
    let Some(file) = args.option("--prices") else { return Ok(None) };
    let list = sim_components::catalog::PriceList::parse(&read(file)?);
    list.map(Some).map_err(|(line, key, arg)| Failure(key, format!("{file}:{line}: {arg}")))
}

/// `price_list`, else the one of the company's own folder (`--catalog-extra`, `prices.csv`).
fn own_price_list(args: &Args) -> Result<Option<sim_components::catalog::PriceList>, Failure> {
    let own = sim_components::catalog::own_prices().filter(|_| args.option("--prices").is_none());
    let Some(text) = own else { return price_list(args) };
    let list = sim_components::catalog::PriceList::parse(text);
    list.map(Some).map_err(|(line, key, arg)| Failure(key, format!("prices.csv:{line}: {arg}")))
}

/// The duty mix of `search`: with several `--config FILE`, each file's config (with the parts and `--set` of the command
/// line, as `machine_and_config` makes them) and its weight from `--weights W1,W2,...` (1 each without); empty for one.
fn duties(args: &Args, entry: &'static MachineEntry) -> Result<Vec<(Config, f64)>, Failure> {
    let files = args.options("--config");
    let weights: Vec<f64> = match args.option("--weights") {
        None => vec![1.0; files.len()],
        Some(text) => text
            .split(',')
            .map(|w| w.trim().parse().ok().filter(|w: &f64| *w > 0.0 && w.is_finite()))
            .collect::<Option<_>>()
            .filter(|w: &Vec<f64>| w.len() == files.len())
            .ok_or_else(|| Failure("cli-error-bad-argument", format!("--weights {text}")))?,
    };
    if files.len() < 2 {
        return Ok(Vec::new());
    }
    let mut out = Vec::new();
    for (file, weight) in files.into_iter().zip(weights) {
        let mut cfg = sim_components::load_config(entry, &read_as(Kind::Config, file)?)?;
        for (key, option) in PART_OPTIONS {
            if let Some(name) = args.option(option) {
                sim_components::set_config_text(entry, &mut cfg, &format!("parts.{key} = {name:?}"))?;
            }
        }
        for assignment in args.options("--set").into_iter().filter(|a| names_part(a)) {
            sim_components::set_config_text(entry, &mut cfg, assignment)?;
        }
        before_parts(args, entry, &mut cfg)?;
        out.push((resized_and_set(args, entry, &resolved(args, entry, &cfg)?)?, weight));
    }
    Ok(out)
}

/// A list for one CSV cell: the names joined with ";".
fn cell(names: &[&str]) -> String {
    names.join(";")
}

/// `search --part KIND`: every machine element of the kind (`catalog::ELEMENTS`) on the config's cycle, all else as it is
/// (`catalog::search_elements`), one row each, those that pass first, the lightest at the top.
fn search_part(args: &Args, kind: &str) -> Result<(), Failure> {
    // Of the motor search only: beside a part they would be left out without a word.
    const MOTORS: [&str; 11] = [
        "--alternatives",
        "--vendor",
        "--series",
        "--gearboxes",
        "--axes",
        "--motor-id",
        "--drives",
        "--rank-by",
        "--weights",
        "--robust",
        "--prices",
    ];
    if let Some(other) = MOTORS.into_iter().find(|o| args.option(o).is_some() || args.flag(o)) {
        return Err(Failure("cli-error-bad-argument", format!("--part {kind} {other}")));
    }
    if !sim_components::catalog::ELEMENTS.iter().any(|e| e.key == kind) {
        return Err(Failure("cli-error-bad-argument", format!("--part {kind}")));
    }
    let (entry, cfg) = machine_and_config(args)?;
    let cfg = path_instead(args, entry, cfg)?;
    let found = sim_components::catalog::search_elements(entry, &cfg, kind)?;
    let mut out = output(args, "--out")?;
    writeln!(out, "part,part_number,maker,mass_kg,result,tightest_check,tightest_utilisation,refused,estimated")
        .map_err(io)?;
    for c in &found {
        let (check, utilisation) = c.tightest().map_or(("", String::new()), |t| (t.0, format!("{:.4}", t.1)));
        let mass = c.mass_kg.map_or(String::new(), |m| m.to_string());
        let result = if c.passes() { "ok" } else { "FAIL" };
        let (refused, estimated) = (c.refused.replace(',', ";").replace('"', "'"), cell(&c.estimated));
        writeln!(out, "{kind},{},{},{mass},{result},{check},{utilisation},{refused},{estimated}", c.name, c.maker)
            .map_err(io)?;
    }
    out.flush().map_err(io)
}

fn search(args: &Args, tr: &Translations) -> Result<(), Failure> {
    if let Some(kind) = args.option("--part") {
        return search_part(args, kind);
    }
    use sim_components::catalog::{motor_config, resolve};
    use sim_components::search::{front, rank_by, robust_ranking};
    let (entry, cfg) = machine_and_config(args)?;
    let cfg = path_instead(args, entry, cfg)?;
    let duties: Vec<(Config, f64)> = duties(args, entry)?
        .into_iter()
        .map(|(c, w)| Ok((path_instead(args, entry, c)?, w)))
        .collect::<Result<_, Failure>>()?;
    // With a duty mix the first file's config is searched on.
    let cfg = duties.first().map_or(cfg, |(first, _)| first.clone());
    let prefix = args.option("--series").unwrap_or("");
    let (gearboxes, wanted) = (args.option("--gearboxes"), |article: &str| article.starts_with(prefix));
    use sim_components::catalog::vendor_of;
    let supplies = search_supplies_of(args, &cfg)?;
    let (motor, axes) = (args.option("--motor-id"), args.flag("--axes"));
    if motor.is_some() && axes {
        return Err(Failure("cli-usage", String::new()));
    }
    let prices = price_list(args)?;
    let (drives, by) = search_choices(args, prices.is_some())?;
    let robust: Option<usize> = args
        .option("--robust")
        .map(|n| n.parse().map_err(|_| Failure("cli-error-bad-argument", format!("--robust {n}"))))
        .transpose()?;
    let started = std::time::Instant::now();
    let options = sim_components::catalog::Options { gearboxes, axes, motor, drives, duties: &duties };
    let mut found = sim_components::catalog::search(entry, &cfg, &supplies, &wanted, &options)?;
    if let Some(list) = &prices {
        let missing = sim_components::catalog::apply_prices(&mut found, list);
        let unpriced = found.iter().filter(|c| !c.parts.is_empty() && c.price.is_none()).count();
        if unpriced > 0 {
            let names = missing.iter().take(10).cloned().collect::<Vec<_>>().join(", ");
            eprintln!("{}", tr.tr_arg("cli-search-unpriced", &format!("{unpriced}: {names}")));
        }
        // A mix cannot weigh a candidate without a figure; a single price puts those last.
        let passing_unpriced = found.iter().filter(|c| c.passes() && c.price.is_none()).count();
        if by.len() > 1
            && by.iter().any(|(c, _)| *c == sim_components::search::Criterion::Price)
            && passing_unpriced > 0
        {
            return Err(Failure("cli-error-prices-mix", passing_unpriced.to_string()));
        }
    }
    rank_by(&mut found, &by);
    if let Some(file) = args.option("--alternatives") {
        if args.option("--out") == Some(file) {
            return Err(Failure("cli-error-conflict", "--out --alternatives".into()));
        }
        let shortlist = sim_components::search::alternatives(&found, prices.is_some());
        let mut out = output(args, "--alternatives")?;
        writeln!(
            out,
            "rank,axis,motor,gearbox,drive,supply,installed_mass_kg,energy_j,cycle_s,price,max_normalized_gap,estimated"
        )
        .map_err(io)?;
        for a in &shortlist {
            let c = &found[a.index];
            let f = c.figures.as_ref().unwrap();
            let price = c.price.map_or(String::new(), |p| p.to_string());
            writeln!(
                out,
                "{},{},{},{},{},{},{},{},{},{},{},{}",
                a.index + 1,
                project::field(&c.axis),
                project::field(c.article),
                project::field(&c.gearbox),
                project::field(c.drive),
                project::field(c.supply),
                c.cost,
                f.energy_j,
                f.cycle_s,
                price,
                a.regret,
                project::field(&f.estimated.join(" "))
            )
            .map_err(io)?;
        }
        out.flush().map_err(io)?;
        eprintln!("{}", tr.tr_arg("cli-search-alternatives", &shortlist.len().to_string()));
    }
    let on_front = front(&found);
    let robust = robust.map(|top| robust_ranking(entry, &cfg, &duties, &found, top));
    if let Some((_, changed)) = &robust {
        eprintln!("{}", tr.tr(if *changed { "cli-search-robust-changed" } else { "cli-search-robust-same" }));
    }
    let threads = sim_components::analysis::threads().min(found.len());
    let tried = found.iter().filter(|c| !c.article.is_empty());
    eprintln!(
        "{}",
        tr.tr_arg(
            "cli-search-screened",
            &format!("{} / {}", found.iter().filter(|c| c.result.is_none()).count(), found.len())
        )
    );
    // With a series of gearboxes, on a machine (or motor) that has a gearbox: the motors none of them fits.
    let own = motor.map_or(Ok(cfg.clone()), |id| motor_config(&cfg, id))?;
    if gearboxes.is_some() && resolve(entry, &own)?.f64("gearbox.ratio").unwrap_or(1.0) > 1.0 {
        let count = tried.filter(|c| c.gearbox.is_empty()).count();
        eprintln!("{}", tr.tr_arg("cli-search-own-gearbox", &count.to_string()));
    }
    let slowed = found.iter().filter(|c| c.passes() && c.figures.as_ref().is_some_and(|f| f.unslowed_s.is_some()));
    let slowed = slowed.count();
    if slowed > 0 {
        eprintln!("{}", tr.tr_arg("cli-search-slowed", &slowed.to_string()));
    }
    eprintln!("{}", tr.tr_arg("cli-search-time", &format!("{threads}: {:.1} s", started.elapsed().as_secs_f64())));
    let mut out = output(args, "--out")?;
    // Every check of any candidate, one column of utilisation each, in the order they first come up.
    let mut checks: Vec<&str> = Vec::new();
    for (check, _) in found.iter().filter_map(|c| c.figures.as_ref()).flat_map(|f| &f.checks) {
        if !checks.contains(check) {
            checks.push(check);
        }
    }
    let columns: String = checks.iter().map(|c| format!(",u_{c}")).collect();
    let robust_columns =
        if robust.is_some() { ",robust_rank,robust_result,robust_check,robust_utilisation" } else { "" };
    let price_header = if prices.is_some() { ",price" } else { "" };
    writeln!(out, "axis,motor,gearbox,drive,vendor,supply,mass_kg,cost_kg{price_header},result,tightest_check,tightest_utilisation,peak_torque_nm,winding_rise_k,rank,front,cycle_s,unslowed_cycle_s,energy_j,thermal_utilisation,drive_current_utilisation,following_error_m,settling_error_m,inertia_ratio,failing,estimated{robust_columns}{columns},torque_unit").map_err(io)?;
    // The unit of peak_torque_nm: N on a machine of linear motors (the first motor's kind), else N m.
    let torque_unit = if (entry.build)(&cfg).is_ok_and(|m| m.motor_linear(0)) { "N" } else { "N m" };
    for (rank, c) in found.iter().enumerate() {
        let (check, utilisation) = c.tightest().unwrap_or((c.refused, f64::NAN));
        // Of the searched motor alone with --motor-id (the others are the config's, alike for every candidate).
        let (peak, rise) = c.result.as_ref().map_or((f64::NAN, f64::NAN), |(load, _)| {
            let searched = || load.motors.iter().filter(|m| c.motor.is_empty() || m.id == c.motor);
            (
                searched().map(|m| m.peak_torque).fold(0.0, f64::max),
                searched().map(|m| m.winding_rise).fold(0.0, f64::max),
            )
        });
        let result = if c.passes() { "ok" } else { "FAIL" };
        // Empty where the candidate has no price.
        let price = if prices.is_some() {
            format!(",{}", c.price.map_or(String::new(), |p| format!("{p:.2}")))
        } else {
            String::new()
        };
        write!(
            out,
            "{},{},{},{},{},{},{:.2},{:.2}{price},{result},{check},{utilisation:.4},{peak:.4},{rise:.2}",
            c.axis,
            c.article,
            c.gearbox,
            c.drive,
            if c.supply.is_empty() { "" } else { vendor_of(c.supply) },
            c.supply,
            c.mass,
            c.cost
        )
        .map_err(io)?;
        let f = c.figures.clone().unwrap_or_else(|| sim_components::search::Figures {
            energy_j: f64::NAN,
            thermal: f64::NAN,
            drive_current: f64::NAN,
            following_error_m: f64::NAN,
            settling_error_m: f64::NAN,
            inertia_ratio: f64::NAN,
            cycle_s: f64::NAN,
            ..Default::default()
        });
        write!(
            out,
            ",{},{},{:.4},{},{:.2},{:.4},{:.4},{:.4e},{:.4e},{:.3},{},{}",
            rank + 1,
            on_front[rank],
            f.cycle_s,
            // Empty where the cycle runs at its full speed.
            f.unslowed_s.map_or(String::new(), |t| format!("{t:.4}")),
            f.energy_j,
            f.thermal,
            f.drive_current,
            f.following_error_m,
            f.settling_error_m,
            f.inertia_ratio,
            cell(&f.failing),
            cell(&f.estimated)
        )
        .map_err(io)?;
        if let Some((rows, _)) = &robust {
            match rows.iter().position(|r| r.index == rank) {
                Some(at) => {
                    let r = &rows[at];
                    let (check, u) = r.tightest.unwrap_or(("", f64::NAN));
                    let result = if !r.refused.is_empty() {
                        r.refused.replace(',', ";")
                    } else if r.passes {
                        "ok".into()
                    } else {
                        "FAIL".into()
                    };
                    write!(out, ",{},{result},{check},{u:.4}", at + 1).map_err(io)?;
                }
                None => write!(out, ",,,,").map_err(io)?,
            }
        }
        for check in &checks {
            match f.checks.iter().find(|(c, _)| c == check) {
                Some((_, u)) => write!(out, ",{u:.4}").map_err(io)?,
                None => write!(out, ",").map_err(io)?,
            }
        }
        writeln!(out, ",{torque_unit}").map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `transmission <machine>`: sweeps the gearbox ratio (`--key gearbox.ratio`, the default) or the pulley radius (`--key
/// geometry.pulley_radius_m`) of the config from `--from` to `--to` in `--count` values (by default half to twice the
/// config's, 9 values), each with the velocity gain retuned and run on the cycle, and the classic optimum (the least
/// torque per unit acceleration; for a pure inertia sqrt(J_load / J_motor)) beside them
/// (`search::transmission_sweep`). Per row: the value, the torque per unit acceleration, the inertia ratio, the cycle
/// time, and the result with its tightest check. With `--gearboxes SERIES` and a motor (`--motor` or the config's
/// `parts.motor`), the series' gearboxes that fit it around the best ratio are run as well, as rows "catalogue". The
/// error stream says the classic optimum and the best value for the cycle.
fn transmission(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, named) = named_config(args)?;
    let parts = sim_components::catalog::Parts::of(&named)?;
    let (motor, supply) = (parts.motor.to_string(), parts.supply.to_string());
    let (entry, cfg) = (entry, machine_and_config(args)?.1);
    let key = args.option("--key").unwrap_or("gearbox.ratio");
    if !["gearbox.ratio", "geometry.pulley_radius_m"].contains(&key) {
        return Err(Failure("cli-error-bad-argument", format!("--key {key}")));
    }
    let own = cfg.positive(key)?;
    let (from, to) = (args.number("--from")?.unwrap_or(own / 2.0), args.number("--to")?.unwrap_or(own * 2.0));
    let count = args.whole("--count", 9, 2, MOST)?;
    check_range(from, to, count, true)?;
    let snap = args
        .option("--gearboxes")
        .filter(|_| !motor.is_empty())
        .map(|series| (series, motor.as_str(), supply.as_str()));
    let sweep = sim_components::search::transmission_sweep(entry, &cfg, key, (from, to, count), snap)?;
    eprintln!("{}", tr.tr_arg("cli-transmission-optimum", &format!("{key}: {:.4}, {:.4}", sweep.classic, sweep.best)));
    let mut out = output(args, "--out")?;
    writeln!(
        out,
        "kind,value,gearbox,torque_per_acceleration,inertia_ratio,cycle_s,result,tightest_check,tightest_utilisation,torque_unit"
    )
    .map_err(io)?;
    // The unit of the torque in torque_per_acceleration, as `search` names it: N on a machine of linear motors.
    let torque_unit = if (entry.build)(&cfg).is_ok_and(|m| m.motor_linear(0)) { "N" } else { "N m" };
    let rows = sweep.rows.iter().map(|r| (if r.value == sweep.classic { "classic" } else { "sweep" }, r));
    for (kind, r) in rows.chain(sweep.snapped.iter().map(|r| ("catalogue", r))) {
        let (check, u) = r.tightest.unwrap_or((r.refused, f64::NAN));
        let result = if r.passes { "ok" } else { "FAIL" };
        writeln!(
            out,
            "{kind},{:.6},{},{:.6},{:.4},{:.4},{result},{check},{u:.4},{torque_unit}",
            r.value, r.gearbox, r.torque_per_acceleration, r.inertia_ratio, r.cycle_s
        )
        .map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `compare-kinematics TASK.toml --machines ID,ID,...`: the task (`search::Task`: pick and place in tool space, payload,
/// target cycle time) mapped onto each machine's own cycle (`search::task_config`; a machine the task cannot be mapped
/// onto is listed with the reason), the catalogue search run on each (with `--supply`, `--vendor`, `--series`,
/// `--gearboxes`, `--drives` and `--rank-by` as `search` takes them), and per machine the best combination and its
/// figures side by side. Machines by id, and every `--machine-file FILE` as well; each with its default config and
/// `--set`.
fn compare_kinematics(args: &Args, _tr: &Translations) -> Result<(), Failure> {
    let file = args.positional(1).ok_or(Failure("cli-usage", String::new()))?;
    let task = sim_components::search::Task::parse(&read_as(Kind::Task, file)?)
        .map_err(|e| Failure("cli-error-bad-argument", format!("{file}: {e}")))?;
    // Each machine has dimensions of its own.
    no_resize(args)?;
    let mut machines: Vec<(&'static MachineEntry, Config)> = Vec::new();
    let ids = args.option("--machines").map(|m| m.split(',').map(str::trim).collect::<Vec<_>>()).unwrap_or_default();
    let entries: Vec<&'static MachineEntry> = ids
        .iter()
        .map(|id| find(id).ok_or(Failure("cli-error-unknown-machine", id.to_string())))
        .chain(args.options("--machine-file").into_iter().map(|path| {
            sim_machines::load_file(std::path::Path::new(path))
                .map_err(|e| Failure(e.error.key(), format!("{path}: {}", e.error.detail())))
        }))
        .collect::<Result<_, _>>()?;
    if entries.is_empty() {
        return Err(Failure("cli-usage", String::new()));
    }
    for entry in entries {
        let mut cfg = entry.config();
        for assignment in args.options("--set") {
            sim_components::set_config_text(entry, &mut cfg, assignment)?;
        }
        machines.push((entry, cfg));
    }
    let prefix = args.option("--series").unwrap_or("");
    let (drives, by) = search_choices(args, false)?;
    let options =
        sim_components::catalog::Options { gearboxes: args.option("--gearboxes"), drives, ..Default::default() };
    // Each machine at its own supply, unless the command line names one.
    let supplies = |cfg: &Config| search_supplies_of(args, cfg).unwrap_or_default();
    for (_, cfg) in &machines {
        search_supplies_of(args, cfg)?;
    }
    let rows = sim_components::search::compare_kinematics(
        &task,
        &machines,
        &supplies,
        &|article: &str| article.starts_with(prefix),
        &options,
        &by,
    );
    let mut out = output(args, "--out")?;
    writeln!(out, "machine,result,refused,motor,gearbox,drive,supply,cost_kg,cycle_s,target_s,meets,energy_j,tightest_check,tightest_utilisation,thermal_utilisation,following_error_m,inertia_ratio,passing,tried,estimated").map_err(io)?;
    for row in &rows {
        let nan = f64::NAN;
        let target = row.target_s.map_or(String::new(), |t| format!("{t:.4}"));
        match (&row.refused, &row.best) {
            (Some(r), _) => writeln!(
                out,
                "{},refused,{} {},,,,,,,{target},false,,,,,,,0,0,",
                row.machine,
                r.key,
                r.detail.replace(',', ";")
            )
            .map_err(io)?,
            (None, None) => writeln!(out, "{},none,,,,,,,,{target},false,,,,,,,0,0,", row.machine).map_err(io)?,
            (None, Some(c)) => {
                let f = c.figures.clone().unwrap_or_default();
                let (check, u) = c.tightest().unwrap_or((c.refused, nan));
                writeln!(
                    out,
                    "{},{},,{},{},{},{},{:.2},{:.4},{target},{},{:.2},{check},{u:.4},{:.4},{:.4e},{:.3},{},{},{}",
                    row.machine,
                    if c.passes() { "ok" } else { "FAIL" },
                    c.article,
                    c.gearbox,
                    c.drive,
                    c.supply,
                    c.cost,
                    f.cycle_s,
                    row.meets(),
                    f.energy_j,
                    f.thermal,
                    f.following_error_m,
                    f.inertia_ratio,
                    row.passing,
                    row.tried,
                    cell(&f.estimated)
                )
                .map_err(io)?
            }
        }
    }
    out.flush().map_err(io)
}

/// A value with four significant digits and no exponent: the checks range from fractions of a millimetre
/// to thousands of r/min, and a fixed number of decimals shows the small ones as 0.0000.
fn significant(value: f64) -> String {
    let decimals = if value == 0.0 || !value.is_finite() { 0 } else { (3 - value.abs().log10().floor() as i32).max(0) };
    format!("{value:.*}", decimals as usize)
}

/// `verdicts <machine>`: the cycle judged against the motor data and the `[ratings]` of the config, one
/// line per check and motor. `--bands` adds the lowest and highest value each check takes when the
/// parameters with `[bounds]` in the config are at their bounds, one at a time, and the worst-case result.
/// `--bands --samples N` runs the cycle N times with all of them between their bounds at once instead (see
/// `verdict_bands_sampled`; `--seed S` picks another set of samples, 1 by default) and adds the share of
/// the runs in which each check passed. `--bands --worst` searches per check for the worst corner of the bounds
/// instead (`verdict_worst`) and prints its value, its result and which parameters are at their high and which at
/// their low bound there; the number of cycles it simulated goes to the error stream. Where the config has obstacles,
/// the error stream first says what the cycle as planned keeps from them (`collision::check_cycle`), and the check
/// "collision" judges the run. `--numerics` adds how far the numerics may have each value wrong (`numerics::study`); a
/// pass by less than that is "undecided".
fn verdicts(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::analysis::{bounds, verdict_bands, verdict_bands_sampled, verdict_worst};
    let ((_, named), (entry, cfg)) = (named_config(args)?, machine_and_config(args)?);
    let machine = (entry.build)(&cfg)?;
    let motors = machine.motors().to_vec();
    let ids: Vec<&str> = motors.iter().map(|m| m.id).collect();
    let text = match args.option("--config") {
        Some(file) => read_as(Kind::Config, file)?,
        None => entry.default_config.to_string(),
    };
    // A path's clearance is in its run's verdict "collision"; the configured cycle's is told here.
    if args.option("--path").is_none() {
        let limit = sim_components::collision::own_limit(&cfg)?;
        tell_plan(tr, sim_components::collision::check_cycle(entry, &cfg)?, limit);
    }
    let cfg = path_instead(args, entry, cfg)?;
    let origins = sim_components::marks::Origins::new(entry, &text, &named, &cfg)?;
    // The columns every table ends with: unit, where the limit comes from, notes (ids, `marks::Note::id`).
    let marks = |band: &sim_components::analysis::Band, banded: bool| {
        let notes = sim_components::marks::notes(band, banded, tr).iter().map(|n| n.id()).collect::<Vec<_>>();
        let v = &band.verdict;
        format!(",{},{},{}", sim_components::marks::unit(&*machine, v), origins.verdict(v, &ids).id(), notes.join(";"))
    };
    if args.flag("--explain") && args.flag("--bands") {
        return Err(Failure("cli-error-explain", String::new()));
    }
    let evidence = args.option("--evidence");
    if let Some(path) = evidence
        && args.option("--out").is_some_and(|csv| path == csv || path == format!("{csv}.source.toml"))
    {
        return Err(Failure("cli-error-bad-argument", path.to_string()));
    }
    let numerics = args.flag("--numerics") || evidence.is_some();
    if numerics && args.flag("--worst") {
        return Err(Failure("cli-error-numerics", String::new()));
    }
    if args.flag("--worst") {
        if !args.flag("--bands") || args.option("--samples").is_some() || args.option("--seed").is_some() {
            return Err(Failure("cli-error-worst", String::new()));
        }
        let bounded = bounds(&cfg)?;
        let (worst, runs) = verdict_worst(entry, &cfg, &bounded)?;
        eprintln!("{}", tr.tr_arg("cli-worst-runs", &runs.to_string()));
        let mut out = output(args, "--out")?;
        writeln!(out, "check,motor,worst,limit,worst_case,at_high_bound,at_low_bound,unit,source,note").map_err(io)?;
        for w in &worst {
            let v = &w.verdict;
            let at = |high: bool| {
                bounded
                    .iter()
                    .zip(&w.high)
                    .filter(|(_, h)| **h == Some(high))
                    .map(|(b, _)| b.0.as_str())
                    .collect::<Vec<_>>()
                    .join(";")
            };
            let result = judged(v.ok);
            let band = sim_components::analysis::Band::of(v.clone());
            writeln!(
                out,
                "{},{},{},{},{result},{},{}{}",
                v.check,
                v.motor.map_or("", |k| motors[k].id),
                significant(v.value),
                significant(v.limit),
                at(true),
                at(false),
                marks(&band, false)
            )
            .map_err(io)?;
        }
        tell_not_finite(tr, worst.iter().map(|w| &w.verdict));
        let nominal = sim_components::analysis::verdict_bands(entry, &cfg, &[])?;
        tell_not_judged(tr, entry, &cfg, &nominal, &motors)?;
        tell_left_out(tr, entry, &cfg)?;
        return out.flush().map_err(io);
    }
    // Whole numbers: at least one sample, and any seed from 0 on.
    let whole = |name: &str, least: usize| -> Result<Option<usize>, Failure> {
        let value = args.whole_opt(name, least, MOST)?;
        match (value, args.flag("--bands")) {
            (Some(v), false) => Err(Failure("cli-error-bad-argument", format!("{name} {v}"))),
            _ => Ok(value),
        }
    };
    let (samples, seed) = (whole("--samples", 1)?, whole("--seed", 0)?);
    if seed.is_some() && samples.is_none() {
        return Err(Failure("cli-error-missing-value", "--samples".into()));
    }
    let mut bands = match samples {
        Some(samples) => verdict_bands_sampled(entry, &cfg, &bounds(&cfg)?, samples, seed.unwrap_or(1) as u64)?,
        None => verdict_bands(entry, &cfg, &if args.flag("--bands") { bounds(&cfg)? } else { Vec::new() })?,
    };
    let study = numerics.then(|| sim_components::numerics::study(entry, &cfg)).transpose()?;
    if let Some(study) = &study {
        study.mark(&mut bands);
    }
    // The bands are many runs; the report is of the one run of the config as it is (nothing without faults).
    let mut sim = Sim::new(entry, &cfg)?;
    if !sim.injection.is_empty() {
        let load = analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))?;
        tell_faults(tr, &load.faults, &motors);
    }
    let row = |check: &str| bands.iter().find(|b| b.verdict.check == check).map(|b| b.verdict.value);
    tell_start(tr, row("thermal-warm-start"), row("thermal-cycle-repeat"));
    let result = judged;
    let mut out = output(args, "--out")?;
    let banded = args.flag("--bands");
    let share = if samples.is_some() { ",pass_share" } else { "" };
    writeln!(
        out,
        "check,motor,value,limit,result{}{share}{}{},unit,source,note",
        if banded { ",low,high,worst_case" } else { "" },
        if banded { ",limit_low,limit_high" } else { "" },
        if numerics { ",numerical_error,numerical_order" } else { "" }
    )
    .map_err(io)?;
    for band in &bands {
        let v = &band.verdict;
        let motor = v.motor.map_or("", |k| motors[k].id);
        let worst = if banded {
            format!(",{},{},{}", significant(band.low), significant(band.high), result(band.ok))
        } else {
            String::new()
        };
        let share = if samples.is_some() { format!(",{:.3}", band.share_shown(3)) } else { String::new() };
        let limits = if banded {
            format!(",{},{}", significant(band.limit_low), significant(band.limit_high))
        } else {
            String::new()
        };
        // A row only a run at a bound brought up has no value, limit or result of the config as it is.
        let nominal = if band.nominal {
            format!("{},{},{}", significant(v.value), significant(v.limit), decided(v.ok, band.numerical))
        } else {
            ",,".into()
        };
        let error = match (numerics, &band.numerical) {
            (false, _) => String::new(),
            (true, None) => ",,".into(),
            (true, Some(n)) => format!(",{:.1e},{}", n.error, order(n)),
        };
        writeln!(out, "{},{motor},{nominal}{worst}{share}{limits}{error}{}", v.check, marks(band, banded))
            .map_err(io)?;
    }
    if args.flag("--explain") {
        let mut sim = Sim::new(entry, &cfg)?;
        let load = analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))?;
        let rows: Vec<_> = bands.iter().map(|b| b.verdict.clone()).collect();
        for block in sim_components::explain::blocks(&*machine, &cfg, &load, &rows, tr)? {
            writeln!(out, "\n{}", block.join("\n")).map_err(io)?;
        }
    }
    tell_not_finite(tr, bands.iter().map(|b| &b.verdict));
    tell_not_judged(tr, entry, &cfg, &bands, &motors)?;
    tell_left_out(tr, entry, &cfg)?;
    if !numerics {
        eprintln!("{}", tr.tr("cli-verdicts-numerics-unchecked"));
    }
    if !banded {
        let nominal: Vec<_> = bands.iter().map(|b| &b.verdict).collect();
        let resting = sim_components::marks::on_estimates(&origins, &ids, nominal);
        if !resting.is_empty() {
            eprintln!("{}", tr.tr_arg("cli-verdicts-on-estimates", &resting.join(", ")));
        }
    }
    out.flush().map_err(io)?;
    if let Some(path) = evidence {
        evidence::Evidence {
            study: study.as_ref().expect("evidence requests a study"),
            entry,
            config: &cfg,
            named: &named,
            text: &text,
            origins: &origins,
            machine: &*machine,
            motors: &ids,
        }
        .write(path, args, &bands, tr)?;
    }
    Ok(())
}

/// The order a figure closed in with, empty where it did not.
fn order(n: &sim_components::numerics::Numerical) -> String {
    n.order.map_or(String::new(), |p| format!("{p:.1}"))
}

/// `numerics <machine>`: how far the numerics may have every figure and check of the cycle (or a `--path`) wrong
/// (`numerics::study`), one line each: its value, the error, the part of it that taking the figures at the steps leaves,
/// and the order it closed in with. A check that would pass by less than its error is "undecided" (exit code 1).
fn numerics(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let cfg = path_instead(args, entry, cfg)?;
    let machine = (entry.build)(&cfg)?;
    let id = |motor: Option<usize>| motor.map_or("", |k| machine.motors()[k].id);
    let relative = args.number("--converge")?;
    let (found, steps) = if let Some(target) = relative {
        sim_components::numerics::converge(entry, &cfg, target)?
    } else {
        (sim_components::numerics::study(entry, &cfg)?, 0)
    };
    let mut out = output(args, "--out")?;
    let extra = if relative.is_some() { ",substeps,relative_target,accuracy" } else { "" };
    writeln!(out, "figure,motor,value,limit,result,error,sampling_error,order,unit{extra}").map_err(io)?;
    let accuracy = |value, n: &sim_components::numerics::Numerical| {
        let Some(target) = relative else { return String::new() };
        let status = if n.within(value, target) {
            "within"
        } else {
            CHECK_FAILED.store(true, Ordering::Relaxed);
            "unresolved"
        };
        format!(",{steps},{target},{status}")
    };
    for f in &found.figures {
        let unit = f.unit(f.motor.is_some_and(|k| machine.motor_linear(k)));
        let (value, n) = (significant(f.value), &f.numerical);
        let quality = accuracy(f.value, n);
        writeln!(
            out,
            "{},{},{value},,,{:.1e},{:.1e},{},{unit}{quality}",
            f.id,
            id(f.motor),
            n.error,
            n.sampling,
            order(n)
        )
        .map_err(io)?;
    }
    for (v, n) in &found.checks {
        let quality = accuracy(v.value, n);
        let mut judged = *n;
        judged.undecided |= relative.is_some_and(|t| !n.within(v.value, t));
        writeln!(
            out,
            "{},{},{},{},{},{:.1e},{:.1e},{},{}{quality}",
            v.check,
            id(v.motor),
            significant(v.value),
            significant(v.limit),
            decided(v.ok, Some(judged)),
            n.error,
            n.sampling,
            order(n),
            sim_components::marks::unit(&*machine, v)
        )
        .map_err(io)?;
    }
    eprintln!("{}", tr.tr("cli-numerics-read"));
    out.flush().map_err(io)
}

/// On the error stream, after a table of verdicts: each check the config asks for that was not judged, and why
/// (`marks::not_judged`: a rating missing, no axis of its kind, no own parts to check, judged by `stop` alone). Such a
/// check is no failure: the exit code stays 0 for it.
fn tell_not_judged(
    tr: &Translations,
    entry: &MachineEntry,
    cfg: &Config,
    bands: &[sim_components::analysis::Band],
    motors: &[sim_core::MotorInfo],
) -> Result<(), Failure> {
    let nominal = bands.iter().filter(|b| b.nominal).map(|b| (b.verdict.check, b.verdict.motor));
    for n in sim_components::marks::not_judged(entry, cfg, nominal)? {
        let motor = n.motor.map_or(String::new(), |k| format!(" ({})", motors[k].id));
        eprintln!("{}{motor}: {}", n.check, n.text(tr));
    }
    Ok(())
}

/// On the error stream: the effects of the real machine the config has off, with their size where it is known without a run.
fn tell_left_out(tr: &Translations, entry: &MachineEntry, cfg: &Config) -> Result<(), Failure> {
    use sim_components::full_physics::{left_out, left_out_lines};
    let all = left_out(entry, cfg)?;
    if !all.is_empty() {
        eprintln!("{}:\n  {}", tr.tr("left-out-title"), left_out_lines(&all, tr).join("\n  "));
    }
    Ok(())
}

/// `sensitivity <machine>`: the cycle with each parameter at its low and at its high bound of the config,
/// or 20 % (or `--delta`) lower and higher where the config gives it no bounds, one at a
/// time, as relative changes of the results, strongest first. `--group NAME` (repeatable) limits it to
/// config tables; without it every table of machine and motor data is varied.
///
/// `--method morris|sobol` moves all values of `[bounds]` at once instead (`global_sensitivity`).
fn sensitivity(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let groups = args.options("--group");
    if let Some(method) = args.option("--method") {
        if args.option("--delta").is_some() {
            return Err(Failure("cli-error-conflict", "--delta --method".into()));
        }
        return global_sensitivity(args, tr, entry, &cfg, method, &groups);
    }
    if let Some(name) = ["--samples", "--seed", "--result"].into_iter().find(|name| args.option(name).is_some()) {
        return Err(Failure("cli-error-missing-value", format!("--method ({name})")));
    }
    let delta = args.number("--delta")?.unwrap_or(0.2);
    // Timing, switches, limits, gains and the cycle itself are choices, not uncertain machine data.
    let fixed = ["sim", "effects", "drive", "profile", "start", "axis", "temperature", "path"];
    let paths: Vec<String> = cfg
        .leaves()
        .into_iter()
        .map(|(path, _)| path)
        .filter(|path| path.contains('.'))
        .filter(|path| {
            let group = path.split('.').next().unwrap();
            if groups.is_empty() { !fixed.contains(&group) } else { groups.contains(&group) }
        })
        .collect();
    let (nominal, mut rows) = sim_components::analysis::sensitivity(entry, &cfg, &paths, delta)?;
    // A value of 0 without a range in [bounds] has nothing to scale and is not ranked: named on the error stream.
    let bounded = sim_components::analysis::bounds(&cfg)?;
    for path in paths.iter().filter(|p| cfg.f64(p).ok() == Some(0.0) && !bounded.iter().any(|b| &b.0 == *p)) {
        eprintln!("{}", tr.tr_arg("cli-sensitivity-zero", path));
    }
    let slack = |load: &sim_components::analysis::CycleLoad| load.belt_tension.map_or(0.0, |t| t.0);
    rows.sort_by(|a, b| b.strength(&nominal).total_cmp(&a.strength(&nominal)));
    let mut out = output(args, "--out")?;
    writeln!(out, "parameter,value,low,high,peak_torque_low,peak_torque_high,rms_torque_low,rms_torque_high,cycle_time_low,cycle_time_high,belt_tension_min_low_n,belt_tension_min_high_n")
        .map_err(io)?;
    for row in &rows {
        let n = row.changes(&nominal);
        writeln!(
            out,
            "{},{:?},{:?},{:?},{:+.4},{:+.4},{:+.4},{:+.4},{:+.4},{:+.4},{:.2},{:.2}",
            row.path,
            row.value,
            row.bounds.0,
            row.bounds.1,
            n[0],
            n[1],
            n[2],
            n[3],
            n[4],
            n[5],
            slack(&row.low),
            slack(&row.high)
        )
        .map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `sensitivity <machine> --method morris|sobol`: the global sensitivity of the cycle's results to the values of
/// `[bounds]` (only those of the tables `--group` names, where it is given), all moving at once
/// (`sim_components::sensitivity`). Morris: `--samples` trajectories (10 by default), (k + 1) cycles each; one row per
/// result and parameter with mu*, mu and sigma. Sobol: `--samples` base rows (64 by default), (k + 2) cycles each; S_i
/// and S_Ti with their bootstrap 95 % intervals. Rows ranked per result, strongest first; `--result NAME` (repeatable)
/// keeps only those results. `--seed S` (1 by default) picks other samples. The error stream says how many cycles ran
/// and, per result, the three parameters to measure first.
fn global_sensitivity(
    args: &Args,
    tr: &Translations,
    entry: &'static MachineEntry,
    cfg: &Config,
    method: &str,
    groups: &[&str],
) -> Result<(), Failure> {
    use sim_components::sensitivity::{morris, sobol};
    let whole = |name: &str, default: usize, least: usize| args.whole(name, default, least, MOST);
    let mut bounded = sim_components::analysis::bounds(cfg)?;
    if !groups.is_empty() {
        bounded.retain(|(path, ..)| groups.contains(&path.split('.').next().unwrap_or("")));
    }
    let (k, seed, wanted) = (bounded.len(), whole("--seed", 1, 0)? as u64, args.options("--result"));
    // Per result its rows as CSV fields after the rank, and the parameters in their order.
    let (header, runs, rankings): (&str, usize, Vec<(String, Vec<(String, String)>)>) = match method {
        "morris" => {
            let r = whole("--samples", 10, 1)?;
            let rankings = morris(entry, cfg, &bounded, r, seed)?;
            let rows = rankings.into_iter().map(|ranking| {
                let rows = ranking.rows.into_iter().map(|row| {
                    let fields =
                        format!("{},{},{}", significant(row.mu_star), significant(row.mu), significant(row.sigma));
                    (row.parameter, fields)
                });
                (ranking.result, rows.collect())
            });
            ("result,rank,parameter,mu_star,mu,sigma", r * (k + 1), rows.collect())
        }
        "sobol" => {
            let n = whole("--samples", 64, 2)?;
            let rankings = sobol(entry, cfg, &bounded, n, seed)?;
            let rows = rankings.into_iter().map(|ranking| {
                let rows = ranking.rows.into_iter().map(|row| {
                    let fields = format!(
                        "{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
                        row.first, row.first_ci.0, row.first_ci.1, row.total, row.total_ci.0, row.total_ci.1
                    );
                    (row.parameter, fields)
                });
                (ranking.result, rows.collect())
            });
            ("result,rank,parameter,first,first_low,first_high,total,total_low,total_high", n * (k + 2), rows.collect())
        }
        _ => return Err(Failure("cli-error-choice", format!("--method {method} (morris, sobol)"))),
    };
    if let Some(missing) = wanted.iter().find(|w| !rankings.iter().any(|(result, _)| result == *w)) {
        return Err(Failure("cli-error-bad-argument", format!("--result {missing}")));
    }
    eprintln!("{}", tr.tr_arg("cli-sensitivity-runs", &runs.to_string()));
    let mut out = output(args, "--out")?;
    writeln!(out, "{header}").map_err(io)?;
    for (result, rows) in rankings.iter().filter(|(result, _)| wanted.is_empty() || wanted.contains(&result.as_str())) {
        let first: Vec<&str> = rows.iter().take(3).map(|(parameter, _)| parameter.as_str()).collect();
        eprintln!("{}", tr.tr_arg("cli-measure-first", &format!("{result}: {}", first.join(", "))));
        for (rank, (parameter, fields)) in rows.iter().enumerate() {
            writeln!(out, "{result},{},{parameter},{fields}", rank + 1).map_err(io)?;
        }
    }
    out.flush().map_err(io)
}

/// `analyze <machine>`: peak and RMS torque, peak speed and use of the torque-speed curve per motor
/// over one pass of the cycle, or over a trajectory or path (see `poses`). `--points FILE` also writes the operating points,
/// `--breakdown FILE` the peak and RMS of each part of each motor's torque (inertia, gravity, friction, rest, and the
/// torque itself), `--budget FILE` where the energy drawn from the supply went, in joules and as a share of it.
fn analyze(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let mut sim = Sim::new(entry, &cfg)?;
    // The effect views cost a machine evaluation per step: only when they are written.
    let views = ["--breakdown", "--budget", "--balance"].iter().any(|key| args.option(key).is_some());
    let load = match poses(args, &sim, &cfg, tr)? {
        Some(points) => analyse_trajectory_with(&mut sim, points, views),
        None => analyse_cycle_with(&mut sim, views),
    }
    .map_err(|e| sim.told(e))?;
    tell_faults(tr, &load.faults, sim.machine.motors());
    if load.tripped {
        CHECK_FAILED.store(true, Ordering::Relaxed);
        eprintln!("{}", tr.tr_arg("cli-analyze-tripped", &format!("{:.3}", load.duration)));
    }
    tell_start(tr, load.warm_start.map(|w| w.change), load.warm_start.and_then(|w| w.repeat));
    if let Some(w) = load.warm_start.filter(|w| w.period > 1) {
        eprintln!("{}", tr.tr_arg("cli-thermal-start-period", &w.period.to_string()));
    }
    if let Some(c) = load.conveyor {
        let detail = format!(
            "{:.2} / min, {:.3} mm, {:.2} / min",
            c.picks_per_minute,
            c.tracking_peak * 1e3,
            c.missed_per_minute
        );
        eprintln!("{}", tr.tr_arg("cli-conveyor", &detail));
    }
    // Guides the model puts no load across: their columns stay empty, and why.
    if !load.guides.is_empty() && load.guide_load.is_none() {
        eprintln!("guide_load_peak_n, guide_life_km, guide_life_h: {}", tr.tr("not-judged-no-guide-load"));
    }
    let mut out = output(args, "--out")?;
    writeln!(out, "motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,energy_in_j,energy_regenerated_j,peak_regenerated_power_w,largest_regeneration_j,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,path_angle_error_peak_rad,path_angle_error_rms_rad,tracking_angle_error_peak_rad,dwell_angle_error_peak_rad,cubic_mean_torque_nm,braking_resistor_energy_j,braking_resistor_mean_power_w,dc_link_peak_voltage_v,belt_slack_time_s,radial_load_peak_n,guide_load_peak_n,guide_life_km,mains_energy_j,guide_life_h,pulley_bearing_life_h,gearbox_life_h,belt_tooth_utilisation,gearbox_gearing_life_h,motor_bearing_life_h,housing_rise_k,drive_overload,torque_unit,speed_unit").map_err(io)?;
    // The units of the motor's torque and speed columns (also of the points and the breakdown): N m and rad/s, N and m/s on a linear motor.
    let units = |k: usize| if sim.machine.motor_linear(k) { ("N", "m/s") } else { ("N m", "rad/s") };
    // Empty where the machine does not report the signal, the config has no load rating for the guide, or the model puts
    // no load across any guide.
    let or_empty = |value: Option<f64>| value.map_or(String::new(), |v| format!("{v:.4e}"));
    let machine_wide = format!(
        "{},{},{},{}",
        or_empty(load.belt_slack_time),
        or_empty(load.radial_load_peak),
        or_empty(load.guide_load.map(|g| g.0)),
        or_empty(sim_components::analysis::guide_life_km(&cfg, &load))
    );
    for (k, (motor, m)) in sim.machine.motors().iter().zip(&load.motors).enumerate() {
        let belt = load.belt_tension.map_or(String::from(","), |(low, high)| format!("{low:.2},{high:.2}"));
        let electrical = format!(
            "{:.4},{:.2},{:.3},{:.3},{:.2},{:.3}",
            m.rms_current,
            m.winding_rise,
            m.energy_in,
            m.energy_regenerated,
            m.peak_regenerated_power,
            m.largest_regeneration
        );
        let electrical = format!(
            "{electrical},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e}",
            load.path_error_peak,
            load.path_error_rms,
            load.tracking_error_peak,
            load.dwell_error_peak,
            load.path_angle_error_peak,
            load.path_angle_error_rms,
            load.tracking_angle_error_peak,
            load.dwell_angle_error_peak
        );
        let electrical = format!(
            "{electrical},{:.6},{:.3},{:.3},{:.2},{machine_wide},{:.3}",
            m.cubic_mean_torque,
            m.resistor_energy,
            m.resistor_energy / load.duration,
            m.peak_dc_link_voltage,
            m.mains_energy
        );
        // Lives in hours and the belt's tooth load; empty where the machine or the config lacks what they need.
        let tooth = sim_components::analysis::belt_tooth_utilisation(&cfg, m)?;
        let lives = [
            sim_components::analysis::guide_life_h(&cfg, &load),
            sim_components::analysis::pulley_bearing_life_h(&cfg, m),
            sim_components::analysis::gearbox_life_h(&cfg, m),
            tooth,
            sim_components::analysis::gearbox_gearing_life_h(&cfg, m),
            sim_components::analysis::motor_bearing_life_h(&cfg, m),
        ];
        let electrical = format!("{electrical},{}", lives.map(or_empty).join(","));
        // effects.motor_thermal_nodes and effects.drive_overload; 0 with them off.
        let electrical = format!("{electrical},{:.2},{:.4}", m.housing_rise, m.drive_overload);
        writeln!(
            out,
            "{},{:.6},{:.6},{:.6},{:.4},{:.4},{:.4},{belt},{electrical},{},{}",
            motor.id,
            load.duration,
            m.peak_torque,
            m.rms_torque,
            m.peak_speed,
            m.utilisation,
            m.thermal_utilisation,
            units(k).0,
            units(k).1
        )
        .map_err(io)?;
    }
    out.flush().map_err(io)?;
    tell_left_out(tr, entry, &cfg)?;
    if args.option("--points").is_some() {
        let mut out = output(args, "--points")?;
        writeln!(out, "motor,speed_rad_s,torque_nm,speed_unit,torque_unit").map_err(io)?;
        for (k, (motor, m)) in sim.machine.motors().iter().zip(&load.motors).enumerate() {
            for (speed, torque) in &m.points {
                writeln!(out, "{},{speed:.6e},{torque:.6e},{},{}", motor.id, units(k).1, units(k).0).map_err(io)?;
            }
        }
        out.flush().map_err(io)?;
    }
    if args.option("--breakdown").is_some() {
        let mut out = output(args, "--breakdown")?;
        writeln!(out, "motor,part,peak_torque_nm,rms_torque_nm,torque_unit").map_err(io)?;
        for (k, (motor, m)) in sim.machine.motors().iter().zip(&load.motors).enumerate() {
            for (part, (peak, rms)) in sim_core::TORQUE_PARTS.iter().zip(m.torque_parts.iter().flatten()) {
                writeln!(out, "{},{part},{peak:.6e},{rms:.6e},{}", motor.id, units(k).0).map_err(io)?;
            }
            writeln!(out, "{},torque,{:.6e},{:.6e},{}", motor.id, m.peak_torque, m.rms_torque, units(k).0)
                .map_err(io)?;
        }
        out.flush().map_err(io)?;
    }
    if args.option("--balance").is_some() {
        let mut out = output(args, "--balance")?;
        writeln!(out, "quantity,axis,unit,value,limit,result").map_err(io)?;
        let budget = load.budget.as_ref();
        if let Some(b) = budget {
            for (name, value, limit) in b.closure() {
                let (bound, status) = if let Some(max) = limit.filter(|_| value.is_finite()) {
                    (max.to_string(), judged(value.abs() <= max))
                } else {
                    CHECK_FAILED.store(true, Ordering::Relaxed);
                    (String::new(), "undecided")
                };
                writeln!(out, "{name},,J,{value},{bound},{status}").map_err(io)?;
            }
        } else {
            CHECK_FAILED.store(true, Ordering::Relaxed);
            writeln!(out, "total,,J,,,unavailable").map_err(io)?;
        }
        let fixed = !cfg.bool("effects.base_compliance").unwrap_or(false);
        if let Some(p) = budget.and_then(|b| b.impulse) {
            let mount = p.to_support(fixed);
            for (k, axis) in ["x", "y", "z", "rx", "ry", "rz"].into_iter().enumerate() {
                let unit = if k < 3 { "N s" } else { "N m s" };
                for (id, v) in [("momentum_change", p.change[k]), ("external_impulse", p.external[k])] {
                    writeln!(out, "{id},{axis},{unit},{v},,integrated").map_err(io)?;
                }
                if let Some(j) = mount {
                    writeln!(out, "support_impulse,{axis},{unit},{},,derived", j[k]).map_err(io)?;
                    if k < 3 {
                        writeln!(out, "first_moment_residual,{axis},kg m,{},,residual", p.first_residual[k])
                            .map_err(io)?;
                    }
                } else {
                    writeln!(out, "support_impulse,{axis},{unit},,,unavailable").map_err(io)?;
                }
            }
        } else {
            writeln!(out, "momentum_change,,,,,unavailable").map_err(io)?;
        }
        out.flush().map_err(io)?;
    }
    if args.option("--budget").is_some() {
        let mut out = output(args, "--budget")?;
        writeln!(out, "item,energy_j,share").map_err(io)?;
        if let Some(budget) = &load.budget {
            let rows = budget.rows.iter().map(|r| (r.id.as_str(), r.energy));
            for (item, energy) in
                std::iter::once(("supply", budget.supply)).chain(rows).chain([("unaccounted", budget.unaccounted())])
            {
                writeln!(out, "{item},{energy:.6e},{:.6}", energy / budget.supply).map_err(io)?;
            }
        }
        out.flush().map_err(io)?;
    }
    Ok(())
}

/// `sweep <machine>`: mechanical frequency response from one motor's torque to its speed. The frequencies the sweep
/// left out (the machine drifted to where its model has no answer) are named on the error stream.
fn sweep(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let number = |name: &str, default: f64| args.number(name).map(|v| v.unwrap_or(default));
    let frequencies = frequencies(args, 5.0, 500.0, SWEEP_POINTS)?;
    let (motor, machine) = (args.whole("--motor", 0, 0, MOST)?, (entry.build)(&cfg)?);
    let motors = machine.motors();
    if motor >= motors.len() {
        return Err(motor_index(motors.iter().map(|m| m.id), motors.len()));
    }
    let points = frequency_sweep(
        entry,
        &cfg,
        motor,
        &frequencies,
        number("--amplitude", default_sweep_amplitude(entry, &cfg)?)?,
    )?;
    let mut out = output(args, "--out")?;
    writeln!(out, "frequency_hz,gain_rad_s_per_nm,phase_deg").map_err(io)?;
    for p in &points {
        writeln!(out, "{:.4},{:.6e},{:.3}", p.frequency, p.gain, p.phase_deg).map_err(io)?;
    }
    if let Some(hz) = sim_components::analysis::left_out(&frequencies, &points) {
        eprintln!("{}", tr.tr_arg("sweep-left-out", &hz));
    }
    out.flush().map_err(io)
}

/// The refusal of a `--motor N` that numbers no motor.
fn motor_index<'a>(ids: impl Iterator<Item = &'a str>, count: usize) -> Failure {
    Failure("cli-error-motor-index", format!("{} ({})", count.saturating_sub(1), numbered(ids)))
}

fn number(args: &Args, name: &str, default: f64) -> Result<f64, Failure> {
    args.number(name).map(|v| v.unwrap_or(default))
}

/// The range `from` to `to` in `count` values, spaced on a logarithmic axis (`log_spaced`, the transmission sweep):
/// both ends above zero and, with one value, the end the start. With more the end differs from the start, and
/// where the command needs it (`ascending`) lies above it.
fn check_range(from: f64, to: f64, count: usize, ascending: bool) -> Result<(), Failure> {
    let order = if ascending { to > from } else { to != from };
    if from > 0.0 && to > 0.0 && (if count == 1 { to == from } else { order }) {
        Ok(())
    } else {
        Err(Failure("cli-error-range", format!("--from {from} --to {to} --count {count}")))
    }
}

/// `--from`, `--to` and `--count` of `sweep` and `bode`: the frequencies, evenly on a logarithmic axis.
fn frequencies(args: &Args, from: f64, to: f64, count: usize) -> Result<Vec<f64>, Failure> {
    let (from, to) = (number(args, "--from", from)?, number(args, "--to", to)?);
    let count = args.whole("--count", count, 1, MOST)?;
    // A frequency at or below 0 is refused by the sweep itself, with the frequency named.
    if from > 0.0 && to > 0.0 {
        check_range(from, to, count, false)?;
    }
    Ok(log_spaced(from, to, count))
}

/// `--axis-index N` of `step` and `bode`: a whole number naming one of the machine's axes, from 0. A float read
/// and cast took -1 as 0 and 1.7 as 1.
fn axis_index(args: &Args, entry: &MachineEntry, cfg: &Config) -> Result<usize, Failure> {
    let machine = (entry.build)(cfg)?;
    let axes = machine.axes();
    match args.option("--axis-index").map(|v| v.parse::<usize>()) {
        None => Ok(0),
        Some(Ok(i)) if i < axes.len() => Ok(i),
        _ => Err(Failure(
            "cli-error-axis-index",
            format!("{} ({})", axes.len() - 1, numbered(axes.iter().map(|a| a.id))),
        )),
    }
}

/// `step <machine>`: the answer of one axis to a small step of its position setpoint.
fn step(args: &Args) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let response = step_response(
        entry,
        &cfg,
        axis_index(args, entry, &cfg)?,
        number(args, "--size", 0.001)?,
        number(args, "--time", 0.5)?,
    )?;
    let mut out = output(args, "--out")?;
    writeln!(out, "time_s,setpoint,response").map_err(io)?;
    for (t, y) in &response.trace {
        writeln!(out, "{t:.6},{:.9e},{y:.9e}", response.size).map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `bode <machine>`: closed-loop frequency response of the position loop of one axis.
fn bode(args: &Args) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let frequencies = frequencies(args, 1.0, 200.0, 40)?;
    let points = closed_loop_response(
        entry,
        &cfg,
        axis_index(args, entry, &cfg)?,
        &frequencies,
        number(args, "--amplitude", 0.0005)?,
    )?;
    let mut out = output(args, "--out")?;
    writeln!(out, "frequency_hz,gain,gain_db,phase_deg").map_err(io)?;
    for p in points {
        writeln!(out, "{:.4},{:.6e},{:.3},{:.3}", p.frequency, p.gain, 20.0 * p.gain.log10(), p.phase_deg)
            .map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `tuning <machine>`: one line per axis with what the step and frequency responses say.
fn tuning(args: &Args) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let axes: Vec<&str> = (entry.build)(&cfg)?.axes().iter().map(|a| a.id).collect();
    let mut out = output(args, "--out")?;
    writeln!(out, "axis,rise_time_s,overshoot,settling_time_s,bandwidth_hz").map_err(io)?;
    // The bandwidth needs the response up to its first point below -3 dB: measured a batch of frequencies at a time, as
    // many as there are processors, lowest first, up to the batch that has that point.
    let batch = sim_components::analysis::threads();
    for (i, axis) in axes.iter().enumerate() {
        let step = step_response(entry, &cfg, i, number(args, "--size", 0.001)?, 0.5)?;
        let mut response = Vec::new();
        for frequencies in log_spaced(1.0, 200.0, 30).chunks(batch) {
            response.extend(closed_loop_response(entry, &cfg, i, frequencies, number(args, "--amplitude", 0.0005)?)?);
            if bandwidth(&response).is_some() {
                break;
            }
        }
        let band = bandwidth(&response).map_or(String::new(), |f| format!("{f:.3}"));
        writeln!(out, "{axis},{:.5},{:.4},{:.5},{band}", step.rise_time, step.overshoot, step.settling_time)
            .map_err(io)?;
    }
    out.flush().map_err(io)
}

fn corner_keys(args: &Args) -> Vec<String> {
    args.options("--corners").into_iter().flat_map(|s| s.split(',')).map(|s| s.trim().to_owned()).collect()
}

/// `margins <machine> [--bands]`: per motor the stability margins of its velocity loop (`velocity_loop_margins`), for
/// the config as it is at each pose its cycle stops at (`margin_poses`; the start pose's run is named "") and with
/// `--bands` with each value of `[bounds]` at its low and at its high bound at the start pose. With several poses each
/// motor's least phase margin, gain margin and margin across the play over them is named on stderr with its pose. A row whose
/// loop is unstable, whose measurement is not valid or that hammers across its gearbox's play (`LoopMargins::stable`)
/// says FAIL; one that hammers is named on stderr with the frequency and the torque's peak. The column before it is the
/// margin across the play (`LoopMargins::play_margin_db`, dB; empty where the play is not what limits the gain), told
/// and not judged.
fn margins(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::analysis::{bounds, velocity_loop_margins};
    let (entry, cfg) = machine_and_config(args)?;
    let motors = (entry.build)(&cfg)?.motors().to_vec();
    let sweep = args.flag("--all-poses") || args.option("--corners").is_some();
    let runs = if sweep {
        sim_components::analysis::margin_cases(entry, &cfg, &bounds(&cfg)?, &corner_keys(args), true)?
    } else {
        velocity_loop_margins(entry, &cfg, &if args.flag("--bands") { bounds(&cfg)? } else { Vec::new() })?
    };
    let mut out = output(args, "--out")?;
    writeln!(out, "run,motor,crossover_hz,phase_margin_deg,gain_margin_db,peak_sensitivity,peak_frequency_hz,play_margin_db,result")
        .map_err(io)?;
    for (run, margins) in &runs {
        for (motor, m) in motors.iter().zip(margins) {
            let result =
                judged(if sweep { m.meets_targets(&sim_components::tune::Targets::default()) } else { m.stable() });
            if let Some(h) = m.hammering {
                let at = format!("{:.0} Hz, {:.2} N m", h.frequency_hz, h.torque_nm);
                let run = if run.is_empty() { String::new() } else { format!("{run}, ") };
                eprintln!("{run}{}: {}", tr.tr(motor.key), tr.tr_arg("loop-hammers", &at));
            }
            // No gain crossover in the band (or no valid measurement): crossover and phase margin left empty, as a
            // missing band in `tuning`; the result is then the gain margin's alone.
            let cell = |x: f64| if x.is_nan() { String::new() } else { format!("{x:.1}") };
            let play = if m.play_margin_db.is_nan() { String::new() } else { format!("{:.2}", m.play_margin_db) };
            writeln!(
                out,
                "{run},{},{},{},{:.2},{:.3},{:.1},{play},{result}",
                motor.id,
                cell(m.crossover_hz),
                cell(m.phase_margin_deg),
                m.gain_margin_db,
                m.peak_sensitivity,
                m.peak_frequency_hz
            )
            .map_err(io)?;
        }
    }
    // The poses' runs come first (`velocity_loop_margins`): where over them each margin is least.
    let poses = if sweep {
        runs.len()
    } else {
        runs.iter().take_while(|(run, _)| run.is_empty() || run.starts_with("start.pose=")).count()
    };
    for (k, motor) in motors.iter().enumerate().filter(|_| poses > 1) {
        let least = |of: fn(&sim_components::analysis::LoopMargins) -> f64, unit: &str| {
            let (value, run) = runs[..poses]
                .iter()
                .map(|(run, m)| (of(&m[k]), run))
                .filter(|(x, _)| !x.is_nan())
                .min_by(|a, b| a.0.total_cmp(&b.0))?;
            Some(format!("{value:.2} {unit} {}", if run.is_empty() { "start.pose" } else { run }))
        };
        let found: Vec<String> = [
            least(|m| m.phase_margin_deg, "deg"),
            least(|m| m.gain_margin_db, "dB"),
            least(|m| m.play_margin_db, "dB"),
        ]
        .into_iter()
        .flatten()
        .collect();
        eprintln!("{}: {}", tr.tr(motor.key), tr.tr_arg("loop-least-over-poses", &found.join(", ")));
    }
    out.flush().map_err(io)
}

/// `tune <machine> [--phase-margin DEG] [--gain-margin DB] [--no-notch]`: per motor the largest velocity gain at which
/// the least phase and gain margin over the cycle's poses meet the targets (35 degrees and 6 dB by default), with Tn and
/// Kv following (`tune::velocity_loops`). One row per key (motor, key, before, after) with the least margins over the
/// poses before and after, each with its pose; a row of a motor whose targets are not met says FAIL (exit code 1). On
/// stderr: what the tuning did beyond the gain (a notch, a gain lowered by the joint check) and the `--set` words that
/// make the tuned config. Nothing is written to a file.
fn tune(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let defaults = sim_components::tune::Targets::default();
    let targets = sim_components::tune::Targets {
        phase_margin_deg: number(args, "--phase-margin", defaults.phase_margin_deg)?,
        gain_margin_db: number(args, "--gain-margin", defaults.gain_margin_db)?,
        notch: !args.flag("--no-notch"),
    };
    let tuned = if args.flag("--bands") || args.option("--corners").is_some() {
        sim_components::tune::robust_loops(entry, &cfg, &targets, &corner_keys(args))?
    } else {
        sim_components::tune::velocity_loops(entry, &cfg, &targets)?
    };
    let mut out = output(args, "--out")?;
    writeln!(
        out,
        "motor,key,before,after,phase_before_deg,phase_before_pose,gain_before_db,gain_before_pose,\
         phase_after_deg,phase_after_pose,gain_after_db,gain_after_pose,result"
    )
    .map_err(io)?;
    let pose = |p: &str| if p.is_empty() { "start.pose".to_string() } else { p.to_string() };
    let cell = |x: f64| if x.is_nan() { String::new() } else { format!("{x:.2}") };
    for m in &tuned.motors {
        let (b, a) = (&m.before_least, &m.after_least);
        let margins = format!(
            "{},{},{},{},{},{},{},{}",
            cell(b.phase_deg),
            pose(&b.phase_pose),
            cell(b.gain_db),
            pose(&b.gain_pose),
            cell(a.phase_deg),
            pose(&a.phase_pose),
            cell(a.gain_db),
            pose(&a.gain_pose)
        );
        let result = judged(m.met);
        writeln!(out, "{},{},{:?},{:?},{margins},{result}", m.id, m.kp_key, m.before.kp, m.after.kp).map_err(io)?;
        if m.after.kv != m.before.kv {
            writeln!(out, "{},{},{:?},{:?},{margins},{result}", m.id, m.kv_key, m.before.kv, m.after.kv).map_err(io)?;
        }
        if m.lowered_in_joint_check {
            eprintln!("{}", tr.tr_arg("tune-lowered", &m.id));
        }
    }
    for n in &tuned.notches {
        let id = &tuned.motors[n.motor].id;
        eprintln!("{}", tr.tr_arg("tune-notch", &n.text(id)));
    }
    if !tuned.met {
        eprintln!("{}", tr.tr("tune-not-met"));
    }
    let words: Vec<String> = tuned.settings().iter().flat_map(|s| ["--set".to_string(), s.clone()]).collect();
    eprintln!("{}", words.join(" "));
    out.flush().map_err(io)
}

/// `modes <machine>`: the modes the machine reports over the stroke of one axis (`--axis-index`, the first by default) at
/// `--points` places (21 by default), the other axes at the start pose: position, then frequency and damping ratio of
/// each mode, lowest first; a mode a place does not have is left empty. Where the machine's small-amplitude modes
/// (`Machine::modes_small_amplitude`, a gearbox's hysteresis stiffness) differ, each mode has a third column with that
/// frequency, `mode<i>_small_hz`.
fn modes(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    if args.flag("--shapes") {
        return mode_shapes(args, entry, &cfg);
    }
    let (axis, points) = (axis_index(args, entry, &cfg)?, args.whole("--points", 21, 2, MOST)?);
    let sim = Sim::new(entry, &cfg)?;
    // At the configured start pose, where the tool stands, not the plan at rest (the motors' pose by the rigid
    // kinematics, off it by the belt's stretch).
    let pose = cfg.f64s("start.pose")?;
    let mut rows = sim_components::analysis::modes_along(sim.machine.as_ref(), &pose, axis, points);
    let mut small = sim_components::analysis::small_amplitude_along(sim.machine.as_ref(), &pose, axis, &rows);
    // The shaft attachments' are the same at every place.
    let resolved = sim_components::catalog::resolve(entry, &cfg)?;
    let attached = sim_components::attachment_modes(&resolved, sim.machine.as_ref())?;
    if !attached.is_empty() {
        sim_components::join_modes(&attached, rows.iter_mut().map(|r| &mut r.1).chain(small.iter_mut().flatten()));
        let list: Vec<String> = attached.iter().map(|m| format!("{:.2} Hz", m.hz)).collect();
        eprintln!("{}", tr.tr_arg("cli-modes-attached", &list.join(", ")));
    }
    let count = rows.iter().map(|(_, modes)| modes.len()).max().unwrap_or(0);
    let mut out = output(args, "--out")?;
    let extra = |i: usize| if small.is_some() { format!(",mode{i}_small_hz") } else { String::new() };
    let header: String = (1..=count).map(|i| format!(",mode{i}_hz,mode{i}_damping{}", extra(i))).collect();
    writeln!(out, "position{header}").map_err(io)?;
    for (k, (position, modes)) in rows.iter().enumerate() {
        let cells: String = (0..count)
            .map(|i| {
                let large = modes.get(i).map_or(",,".into(), |m| format!(",{:.4},{:.5}", m.hz, m.damping));
                let small = small
                    .as_ref()
                    .map_or(String::new(), |s| s[k].get(i).map_or(",".into(), |m| format!(",{:.4}", m.hz)));
                large + &small
            })
            .collect();
        writeln!(out, "{position:.6}{cells}").map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `modes <machine> --shapes`: the modes at the start pose as the app's mode list has them (`shapes::mode_views`): per
/// mode its frequency and damping as the machine reports them, those of the same mode in the linearised model (empty where
/// it has none), where the shape comes from (`machine`, `linearised` or `none`), the share of its strain energy per kind of stiffness, and
/// the shape itself, per entry of the state its real and imaginary part.
fn mode_shapes(args: &Args, entry: &'static MachineEntry, cfg: &Config) -> Result<(), Failure> {
    let views = sim_components::shapes::mode_views(entry, cfg, &cfg.f64s("start.pose")?)?;
    let n = views.first().map_or(0, |v| v.shape.re.len());
    let mut out = output(args, "--out")?;
    let states: String = (0..n).map(|i| format!(",s{i}_re,s{i}_im")).collect();
    writeln!(out, "mode,hz,damping,linear_hz,linear_damping,shape,stiffness{states}").map_err(io)?;
    for (i, v) in views.iter().enumerate() {
        let linear = v.linear.map_or(",".into(), |l| format!("{:.4},{:.5}", l.hz, l.damping));
        let stiffness: Vec<String> = v.stiffness.iter().map(|(kind, share)| format!("{kind}={share:.4}")).collect();
        let shape: String = v.shape.re.iter().zip(&v.shape.im).map(|(re, im)| format!(",{re:.6e},{im:.6e}")).collect();
        let source = match v.from_machine {
            _ if !v.has_shape() => "none",
            true => "machine",
            false => "linearised",
        };
        writeln!(out, "{},{:.4},{:.5},{linear},{source},{}{shape}", i + 1, v.hz, v.damping, stiffness.join(";"))
            .map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `workspace <machine>`: the app's workspace map as CSV (`shapes::workspace_slice`): a horizontal slice at `--z` (the
/// middle of the third axis's range by default) with `--points` nodes a side (61): per node x, y, the condition number
/// (inf out of reach), whether the machine goes there (1) and the largest tool acceleration in the worst direction in
/// m/s^2, with each motor's peak torque.
fn workspace(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let points = args.whole("--points", 61, 2, MOST)?;
    let map = shapes::workspace(entry, &cfg, args.number("--z")?, points).map_err(|e| match e {
        ConfigError::Part(key @ "workspace-z", detail) => Failure(key, format!("--{detail}")),
        e => e.into(),
    })?;
    let (slice, axes) = (&map.slice, &map.axes);
    eprintln!("{}", tr.tr_arg("cli-workspace-slice", &format!("{} = {:.4} {}", axes[2].id, map.z, axes[2].unit)));
    // The machine's own axes, a unit other than m named: a map in x and y keeps its header "x,y".
    let column = |a: &sim_core::AxisInfo| if a.unit == "m" { a.id.to_string() } else { format!("{}_{}", a.id, a.unit) };
    let mut out = output(args, "--out")?;
    writeln!(out, "{},{},condition,goes,acceleration_m_s2", column(&axes[0]), column(&axes[1])).map_err(io)?;
    for k in 0..slice.n * slice.n {
        let [x, y] = map.place(k);
        let (condition, acceleration) = (slice.condition[k], slice.acceleration[k]);
        writeln!(out, "{x:.6},{y:.6},{condition:.6},{},{acceleration:.4}", u8::from(slice.goes[k])).map_err(io)?;
    }
    out.flush().map_err(io)?;
    let found = map.findings();
    study_report(args, found.title, found.blocks(tr), tr)
}

/// `--report FILE` of a study without findings of its own kind: its blocks as HTML or PDF, with what they were made with.
fn study_report(
    args: &Args,
    title: &str,
    blocks: Vec<sim_components::report::Block>,
    tr: &Translations,
) -> Result<(), Failure> {
    let Some(path) = args.option("--report") else { return Ok(()) };
    let (entry, text, _, named, cfg) = text_and_configs(args)?;
    let resolved = sim_components::catalog::resolve(entry, &cfg)?;
    let made = sim_components::provenance::Provenance::of(entry, &text, &named, &resolved)?;
    let report = sim_components::report::study(title, tr.tr(entry.key), blocks, Some(&made), tr);
    write_file(path, &report.file(path, args.option("--lang").unwrap_or("en"))?)
}

/// `faults <machine>`: every fault the machine takes as `part`, `kind` and what `--fault` does with that pair on this config: `ok`,
/// or the key of the refusal (`error-fault-needs-effect` with the switch, `error-fault-needs-value` with the keys), tab-separated.
fn faults(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    if let Some(folder) = args.option("--dataset") {
        return fault_dataset(args, folder, tr);
    }
    if let Some(option) = ["--samples", "--severities", "--time", "--sample-s", "--seed", "--onset"]
        .into_iter()
        .find(|o| args.flag(o) || args.option(o).is_some())
    {
        return Err(Failure("cli-error-bad-argument", format!("{option} (--dataset)")));
    }
    let mut out = output(args, "--out")?;
    if args.flag("--campaign") {
        let category = stop_category(args, "--category")?;
        let grid = args.whole("--points", 0, 0, 1000)?;
        let scenarios = sim_components::stop::campaign(entry, &cfg, category, grid)?;
        tell_brake_delay(entry, &cfg, tr)?;
        writeln!(out, "part,kind,triggers,max_time_s,max_distance,distance_unit,hard_stop,tripped,complete,result")
            .map_err(io)?;
        let unit = if (entry.build)(&cfg)?.axes().iter().any(|a| a.unit == "m") { "m" } else { "rad" };
        for scenario in scenarios {
            let part = project::field(&scenario.part);
            let kind = &scenario.kind;
            match scenario.outcome {
                Err(e) => {
                    let reason = project::field(&format!("{} {}", e.key(), e.detail()));
                    writeln!(out, "{part},{kind},0,,,{unit},,,false,{reason}").map_err(io)?;
                }
                Ok(s) => {
                    let hard = s.stops.iter().any(|p| p.hard_stop);
                    let tripped = s.stops.iter().any(|p| p.tripped);
                    let complete = s.whole && !s.stops.is_empty() && s.stops.iter().all(|p| p.ended);
                    let status = if hard || tripped || s.verdicts.iter().any(|v| !v.ok) {
                        "violation"
                    } else if complete {
                        "observed"
                    } else {
                        "incomplete"
                    };
                    let max = |f: fn(&sim_components::stop::Stop) -> f64| {
                        s.stops.iter().map(f).max_by(f64::total_cmp).map(|v| v.to_string()).unwrap_or_default()
                    };
                    writeln!(
                        out,
                        "{part},{kind},{},{},{},{unit},{hard},{tripped},{complete},{status}",
                        s.stops.len(),
                        max(|p| p.time),
                        max(|p| p.tool_distance)
                    )
                    .map_err(io)?;
                }
            }
        }
        return out.flush().map_err(io);
    }
    if args.option("--points").is_some() || args.option("--category").is_some() {
        return Err(Failure("cli-error-bad-argument", "--campaign".into()));
    }
    writeln!(out, "part\tkind\tresult").map_err(io)?;
    for row in sim_components::inject::fault_table(entry, &cfg)? {
        let result = row.refused.map_or("ok".to_string(), |(key, detail)| format!("{key}: {detail}"));
        writeln!(out, "{}\t{}\t{result}", row.part, row.kind).map_err(io)?;
    }
    out.flush().map_err(io)
}

/// `faults <machine> --dataset DIR`: labelled recordings of the faults of `--fault`, or of all the config takes (`fault_data`).
fn fault_dataset(args: &Args, folder: &str, tr: &Translations) -> Result<(), Failure> {
    use sim_components::fault_data::{How, Plan};
    if let Some(option) =
        ["--campaign", "--points", "--category", "--out"].into_iter().find(|o| args.flag(o) || args.option(o).is_some())
    {
        return Err(Failure("cli-error-conflict", format!("--dataset / {option}")));
    }
    let (entry, text, _, named, cfg) = text_and_configs(args)?;
    let default = How::default();
    let severities = match args.option("--severities") {
        None => default.severities,
        Some(list) => list
            .split(',')
            .map(|v| v.trim().parse().ok())
            .collect::<Option<_>>()
            .ok_or_else(|| Failure("cli-error-bad-argument", format!("--severities {list}")))?,
    };
    let how = How {
        draws: args.whole("--samples", default.draws, 1, 100_000)?,
        seed: args.whole("--seed", default.seed as usize, 0, MOST)? as u64,
        sample_s: args.number("--sample-s")?.unwrap_or(default.sample_s),
        time_s: args.number("--time")?,
        severities,
        onset: args.flag("--onset"),
    };
    let draws = how.draws;
    let plan = Plan::new(entry, &cfg, how)?;
    let resolved = sim_components::catalog::resolve(entry, &cfg)?;
    let made = sim_components::provenance::Provenance::of(entry, &text, &named, &resolved)?;
    let made = sim_components::provenance::table(Some(&made), &args.0);
    let told = |done| eprintln!("{}", tr.tr_arg("cli-dataset-draw", &format!("{done} / {draws}")));
    let done = plan.write(std::path::Path::new(folder), made, told)?;
    let line = |key, count: usize| (count > 0).then(|| eprintln!("{}", tr.tr_arg(key, &count.to_string())));
    line("cli-dataset-runs", done.runs);
    line("cli-dataset-left-out", plan.left_out.len());
    line("cli-dataset-refused", done.refused);
    line("cli-dataset-unseen", done.unseen);
    Ok(())
}

/// `diagnose <machine> --fault ...`: the signal that shows the config's faults best and where in it to look (`diagnose::diagnose`).
fn diagnose(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let found = sim_components::diagnose::diagnose(entry, &cfg)?;
    let mut out = output(args, "--out")?;
    for line in found.lines(tr) {
        writeln!(out, "{line}").map_err(io)?;
    }
    out.flush().map_err(io)?;
    study_report(args, "diagnose-title", found.blocks(tr), tr)
}

/// `run <machine>`: simulate a move or the cycle and write every signal as CSV. `--disable-at SECONDS`
/// switches the drives off at that time, to show the axes held by the brakes, coasting or falling; `--stop-at SECONDS`
/// stops them in the category of `--stop-category` (`Command::Halt`). Where the config has
/// obstacles, the error stream says what the motion keeps from them as planned before the run, and the least clearance
/// and first contact of the run after it.
fn run(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let mut trace = None;
    let (mut sim, entry, cfg) = start(args, tr, &mut trace)?;
    if let Some(path) = args.option("--errors")
        && ["--out", "--channels", "--expect-channels", "--config", "--path"]
            .iter()
            .any(|k| args.option(k) == Some(path))
    {
        return Err(Failure("cli-error-bad-argument", path.into()));
    }
    let not_negative = |name: &str| -> Result<Option<f64>, Failure> {
        let value = args.number(name)?;
        match value {
            Some(v) if v < 0.0 => Err(Failure("cli-error-bad-argument", format!("{name} {v}"))),
            _ => Ok(value),
        }
    };
    let seconds = not_negative("--time")?.unwrap_or(2.0);
    if (seconds / sim.dt).round() > sim_core::MOST_RUN_STEPS {
        return Err(Failure("cli-error-bad-argument", format!("--time {seconds}")));
    }
    let every = args.whole("--every", 16, 1, MOST)? as u64;
    let disable_at = not_negative("--disable-at")?.map(|seconds| (seconds / sim.dt).round() as u64);
    let stop_at = not_negative("--stop-at")?.map(|seconds| (seconds / sim.dt).round() as u64);
    let category = stop_category(args, "--stop-category")?;
    let signals = sim.signal_infos();
    if args.option("--channels").is_some() || args.option("--expect-channels").is_some() {
        let map = sim_components::provenance::channels(entry, &cfg, &signals, sim.dt, every)?;
        if let Some(path) = args.option("--expect-channels") {
            let expected =
                read(path)?.parse::<toml::Table>().map_err(|e| Failure("cli-error-channels", format!("{path} {e}")))?;
            if expected != map {
                let key = map
                    .keys()
                    .chain(expected.keys())
                    .find(|k| map.get(*k) != expected.get(*k))
                    .map_or("", String::as_str);
                let mut detail = key.to_owned();
                if key == "signal"
                    && let Some(rows) = expected.get(key).and_then(toml::Value::as_array)
                    && let Some(actual) = map.get(key).and_then(toml::Value::as_array)
                    && let Some(i) = rows.iter().zip(actual).position(|(a, b)| a != b)
                {
                    detail = format!("signal[{i}] {}", signals[i].id);
                }
                return Err(Failure("cli-error-channels", format!("{path} {detail}")));
            }
        }
        if let Some(path) = args.option("--channels") {
            if args.option("--out") == Some(path) || args.option("--expect-channels") == Some(path) {
                return Err(Failure("cli-error-bad-argument", path.to_string()));
            }
            let text = toml::to_string(&map).map_err(|e| Failure("cli-error-channels", e.to_string()))?;
            write_file(path, text.as_bytes())?;
        }
    }
    let mut error_file = trace.as_ref().map(|_| output(args, "--errors")).transpose()?;
    if let Some(file) = &mut error_file {
        writeln!(file, "time_s,signal,unit,value,integration_error,method,empirical_validation").map_err(io)?;
    }
    let mut errors = Vec::new();
    let mut out = output(args, "--out")?;
    let header: Vec<String> = signals.iter().map(|s| format!("{}[{}]", s.id, s.unit)).collect();
    writeln!(out, "{}", header.join(",")).map_err(io)?;
    let mut sample = Vec::new();
    let last = (seconds / sim.dt).round() as u64;
    for step in 0..=last {
        if step % every == 0 {
            sim.sample(&mut sample);
            if let (Some(study), Some(file)) = (&mut trace, &mut error_file) {
                study.sample(&sim, &sample, &mut errors);
                for ((s, v), n) in signals.iter().zip(&sample).zip(&errors) {
                    writeln!(
                        file,
                        "{},{},{},{v},{},{},not_evaluated",
                        sim.time(),
                        project::field(&s.id),
                        project::field(&s.unit),
                        n.error,
                        n.method()
                    )
                    .map_err(io)?;
                }
                if errors.iter().any(|n| n.undecided) {
                    judged(false);
                }
            }
            for (i, v) in sample.iter().enumerate() {
                write!(out, "{}{v:.9e}", if i == 0 { "" } else { "," }).map_err(io)?;
            }
            writeln!(out).map_err(io)?;
        }
        if step == last {
            break;
        }
        let mut apply = |command: Command| {
            if let Some(study) = &mut trace {
                study.command(&command)?;
            }
            sim.command(command)
        };
        if Some(step) == disable_at {
            apply(Command::Disable).map_err(|e| Failure(e.key, String::new()))?;
        }
        if Some(step) == stop_at {
            apply(Command::Halt(category)).map_err(|e| Failure(e.key, String::new()))?;
        }
        sim.step();
        if let Err(why) = sim.check() {
            // The rows up to here stand; from here on there is no result.
            out.flush().map_err(io)?;
            return Err(why.into());
        }
        if let Some(study) = &mut trace {
            study.step();
        }
    }
    if let Some(mut file) = error_file {
        file.flush().map_err(io)?;
    }
    tell_run(tr, &sim);
    out.flush().map_err(io)
}

/// The stop category of `option` (0, 1 or 2; 0 without it).
fn stop_category(args: &Args, option: &str) -> Result<sim_components::StopCategory, Failure> {
    let Some(text) = args.option(option) else { return Ok(sim_components::StopCategory::Zero) };
    text.parse()
        .ok()
        .and_then(sim_components::StopCategory::from_number)
        .ok_or_else(|| Failure("cli-error-bad-argument", format!("{option} {text}")))
}

/// Whether the stops counted the brakes' delay against the config's switch, or had none to count, on the error stream.
fn tell_brake_delay(entry: &MachineEntry, cfg: &Config, tr: &Translations) -> Result<(), Failure> {
    if let Some((key, detail)) = sim_components::stop::with_brake_delay(entry, cfg)?.1 {
        eprintln!("{}", tr.tr_arg(key, &detail));
    }
    Ok(())
}

/// `stop <machine> [--category N] [--points N]`: the stopping distance (`sim_components::stop::study`): the cycle, or the
/// path of `--path FILE`, run once and stopped in category N (0 without it) at the moments each axis is fastest, the
/// energy is largest, and at N moments evenly over the pass (20 without `--points`). One CSV line per stop, then the
/// worst again; its moment and the verdicts on it to the error stream. With `--worst`, `--bands` or `--report` one row per
/// figure instead, the worst case within the bounds among them (`practice::study`).
fn stop(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::stop::{Moment, Stop};
    if args.flag("--gear-envelope") {
        for option in ["--category", "--worst", "--samples", "--seed", "--report"] {
            if args.flag(option) {
                return Err(Failure("cli-error-conflict", format!("--gear-envelope {option}")));
            }
        }
        let (entry, cfg) = machine_and_config(args)?;
        let cfg = path_instead(args, entry, cfg)?;
        let (_, named) = named_config(args)?;
        let crossed = corner_keys(args);
        let bounds = if args.flag("--bands") || !crossed.is_empty() {
            sim_components::stop::stop_bounds(entry, &cfg)?
        } else {
            Vec::new()
        };
        let grid = args.whole("--points", 20, 0, 10_000)?;
        let gears = sim_components::stop::gear_envelope(entry, &named, &cfg, grid, &bounds, &crossed)?;
        tell_brake_delay(entry, &cfg, tr)?;
        let mut out = output(args, "--out")?;
        writeln!(
            out,
            "motor,triggers,complete,category,trigger_s,after_s,peak_nm,limit_at_peak_nm,min_reserve_nm,settings,result"
        )
        .map_err(io)?;
        let cell = |v: Option<f64>| v.map(|x| x.to_string()).unwrap_or_default();
        if gears.is_empty() {
            CHECK_FAILED.store(true, Ordering::Relaxed);
            eprintln!("{}", tr.tr("cli-no-gear-peaks"));
        }
        for g in gears {
            let result = g.passed().map(judged).unwrap_or_else(|| {
                CHECK_FAILED.store(true, Ordering::Relaxed);
                "undecided"
            });
            let keys = g.settings.iter().map(|(key, value)| format!("{key}={value}")).collect::<Vec<_>>().join(" ");
            let peak = g
                .peak
                .map(|p| format!("{},{},{},{}", g.category, g.trigger_s, p.after, p.torque))
                .unwrap_or_else(|| ",,,".into());
            writeln!(
                out,
                "{},{},{},{peak},{},{},{},{result}",
                g.motor,
                g.triggers,
                g.complete,
                cell(g.limit_at_peak),
                cell(g.reserve),
                project::field(&keys)
            )
            .map_err(io)?;
        }
        return out.flush().map_err(io);
    }
    if args.option("--corners").is_some() {
        return Err(Failure("cli-error-bad-argument", "--corners".into()));
    }
    if args.flag("--worst") || args.flag("--bands") || args.option("--report").is_some() {
        return practice::study(args, Study::Stop(Some(stop_category(args, "--category")?)), tr);
    }
    let (entry, cfg) = machine_and_config(args)?;
    let cfg = path_instead(args, entry, cfg)?;
    let category = stop_category(args, "--category")?;
    let points = args.whole("--points", 20, 0, 10_000)?;
    let study = sim_components::stop::study(entry, &cfg, category, points)?;
    let machine = (entry.build)(&cfg)?;
    let axes = machine.axes();
    let (_, named) = named_config(args)?;
    let gears = sim_components::stop::gear_findings(&study, &named, &cfg, machine.motors())?;
    let mut out = output(args, "--out")?;
    let mut distances: Vec<String> = axes.iter().map(|a| format!("{}_distance[{}]", a.id, a.unit)).collect();
    distances.extend(axes.iter().map(|a| format!("{}_trigger_rate[{}/s]", a.id, a.unit)));
    distances.extend(["held_share[1]".to_string(), "brake_after[s]".to_string()]);
    let gear_columns: Vec<_> = gears.iter().map(|g| machine.motors().iter().position(|m| m.id == g.of)).collect();
    for gear in &gears {
        distances.push(format!("{}_gearbox_peak[Nm]", gear.of));
        distances.push(format!("{}_gearbox_peak_after[s]", gear.of));
    }
    let motors = machine.motors();
    let braked: Vec<usize> =
        (0..motors.len()).filter(|&k| study.stops.iter().any(|s| s.brake_work[k].is_some())).collect();
    distances.extend(braked.iter().map(|&k| format!("{}_brake_work[J]", motors[k].id)));
    // As `stop::study` measures: over the axes in m, or over all of them where none is (then rad).
    let unit = if axes.iter().any(|a| a.unit == "m") { "m" } else { "rad" };
    writeln!(
        out,
        "moment,trigger[s],tool_distance[{unit}],stop_time[s],stood,peak_deceleration[{unit}/s2],hard_stop,peak_dc_link[V],\
         braking_resistor_energy[J],tripped,{}",
        distances.join(",")
    )
    .map_err(io)?;
    let row = |s: &Stop, moment: String| {
        let mut axes: Vec<String> = s.axis_distance.iter().map(|d| format!("{d:.6}")).collect();
        axes.extend(s.trigger_rates.iter().map(|rate| rate.to_string()));
        axes.push(s.held_share.to_string());
        axes.push(s.brake_after.map(|v| v.to_string()).unwrap_or_default());
        for &column in &gear_columns {
            if let Some(peak) = column.and_then(|k| s.gear.get(k).copied().flatten()) {
                axes.push(format!("{:.9e}", peak.torque));
                axes.push(format!("{:.9e}", peak.after));
            } else {
                axes.extend([String::new(), String::new()]);
            }
        }
        axes.extend(braked.iter().map(|&k| s.brake_work[k].map(|work| work.to_string()).unwrap_or_default()));
        format!(
            "{moment},{},{:.6},{},{},{:.3},{},{:.2},{:.4},{},{}",
            s.at,
            s.tool_distance,
            s.time,
            s.ended,
            s.peak_deceleration,
            s.hard_stop,
            s.peak_dc_voltage,
            s.resistor_energy,
            s.tripped,
            axes.join(",")
        )
    };
    let moment = |m: Moment| match m {
        Moment::Grid => "grid".to_string(),
        Moment::Fastest(k) => format!("fastest_{}", axes[k].id),
        Moment::Energy => "energy".to_string(),
    };
    for s in &study.stops {
        writeln!(out, "{}", row(s, moment(s.moment))).map_err(io)?;
    }
    if let Some(worst) = study.stops.get(study.worst) {
        writeln!(out, "{}", row(worst, "worst".into())).map_err(io)?;
        eprintln!("{}", tr.tr_arg("cli-stop-worst", &format!("{:.4} s ({})", worst.at, moment(worst.moment))));
    }
    if !study.whole {
        eprintln!("{}", tr.tr("stop-pass-cut"));
    }
    for gear in &gears {
        if let (Some(limit), Some(ok)) = (gear.limit, gear.ok) {
            let detail = format!(
                "stop-gearbox-peak ({}): {} / {} N m {}",
                gear.of,
                significant(gear.value),
                significant(limit),
                judged(ok)
            );
            eprintln!("{}", tr.tr_arg("cli-stop-verdict", &detail));
        } else {
            eprintln!("{}", tr.tr_arg("stop-no-gear-limit", &gear.of));
        }
    }
    let unrated = |k: &&usize| !study.verdicts.iter().any(|v| v.check == "brake-work" && v.motor == Some(**k));
    let unrated: Vec<&str> = braked.iter().filter(unrated).map(|&k| motors[k].id).collect();
    if !unrated.is_empty() {
        eprintln!("{}", tr.tr_arg("stop-no-brake-work-limit", &unrated.join(", ")));
    }
    tell_brake_delay(entry, &cfg, tr)?;
    for v in &study.verdicts {
        let result = judged(v.ok);
        let of = v.motor.map(|k| format!(" ({})", motors[k].id)).unwrap_or_default();
        let detail = format!("{}{of}: {} / {} {result}", v.check, significant(v.value), significant(v.limit));
        eprintln!("{}", tr.tr_arg("cli-stop-verdict", &detail));
    }
    tell_not_finite(tr, &study.verdicts);
    out.flush().map_err(io)
}

/// `accuracy <machine> [--points N] [--repeats N] [--dwell SECONDS]`: the static positioning accuracy and repeatability
/// (`sim_components::accuracy::study`), N targets per axis (5), each approached N times from each side (5), resting
/// `--dwell` seconds at each (0.3). One CSV line per axis and target with the mean deviations and their standard
/// deviations from below and above; per axis the ISO 230-2 figures, at the tool the ISO 9283 ones, and the verdicts to
/// the error stream. With `--bands` or `--report` one row per figure instead (`practice::study`).
fn accuracy(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let defaults = sim_components::accuracy::Settings::default();
    let count = |option: &str, default: usize, least: usize| args.whole(option, default, least, 1000);
    let dwell_s = match args.number("--dwell")? {
        Some(d) if !(d > 0.0 && d <= 60.0) => return Err(Failure("cli-error-bad-argument", format!("--dwell {d}"))),
        Some(d) => d,
        None => defaults.dwell_s,
    };
    let settings = sim_components::accuracy::Settings {
        points: count("--points", defaults.points, 2)?,
        repeats: count("--repeats", defaults.repeats, 2)?,
        dwell_s,
    };
    if args.flag("--bands") || args.option("--report").is_some() {
        return practice::study(args, Study::Accuracy(settings), tr);
    }
    let study = sim_components::accuracy::study(entry, &cfg, settings)?;
    let axes = (entry.build)(&cfg)?.axes().to_vec();
    let mut out = output(args, "--out")?;
    writeln!(out, "axis,unit,target,mean_up,mean_down,std_up,std_down,reversal").map_err(io)?;
    for r in &study.axes {
        let a = &axes[r.axis];
        for j in 0..r.targets.len() {
            writeln!(
                out,
                "{},{},{:.6},{:.4e},{:.4e},{:.4e},{:.4e},{:.4e}",
                a.id,
                a.unit,
                r.targets[j],
                r.mean_up[j],
                r.mean_down[j],
                r.std_up[j],
                r.std_down[j],
                r.mean_up[j] - r.mean_down[j]
            )
            .map_err(io)?;
        }
        let [low, high] = r.repeatability_interval;
        let detail = format!(
            "{} [{}]: B {:.3e}, R {:.3e} (95 %: {low:.3e} … {high:.3e}), E {:.3e}, M {:.3e}, A {:.3e}",
            a.id, a.unit, r.reversal, r.repeatability, r.systematic, r.mean_range, r.accuracy
        );
        eprintln!("{}", tr.tr_arg("cli-accuracy-axis", &detail));
    }
    let t = &study.tool;
    let [low, high] = t.repeatability_interval;
    let detail = format!(
        "AP {:.3e}, RP {:.3e} (95 %: {low:.3e} … {high:.3e}), vAP {:.3e}",
        t.accuracy, t.repeatability, t.direction_variation
    );
    eprintln!("{}", tr.tr_arg("cli-accuracy-tool", &detail));
    for k in &study.unmeasured {
        eprintln!("{}", tr.tr_arg("accuracy-unmeasured", axes[*k].id));
    }
    for v in &study.verdicts {
        let result = judged(v.ok);
        let detail = format!("{}: {} / {} {result}", v.check, significant(v.value), significant(v.limit));
        eprintln!("{}", tr.tr_arg("cli-accuracy-verdict", &detail));
    }
    tell_not_finite(tr, &study.verdicts);
    out.flush().map_err(io)
}

/// `fmu <machine> --out FILE.fmu [--fmi 2|3]`: the machine with its config as an FMI 2.0 (the default) or 3.0
/// Co-Simulation FMU (see `sim_fmi`), with the descriptions in the language of `--lang`. Its binaries are the files
/// `--binary` names (it may repeat: for FMI 2.0 a .dll goes to win64, a .so to linux64, a .dylib to darwin64; for
/// FMI 3.0 to `<architecture>-<system>`, the architecture read from the binary), or else the sim-fmi library built
/// next to this program. A machine file (`--machine-file`) goes into the FMU's resources, which builds its machine from it.
/// A config that names a file (`arm.urdf_file`, `cam.table_file`) other than a built-in one is refused: the FMU could not find it.
fn fmu(args: &Args) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let path = args.option("--out").ok_or(Failure("cli-error-missing-value", "--out".into()))?;
    let by = sim_fmi::Signature {
        author: args.option("--author").unwrap_or("").into(),
        version: args.option("--model-version").unwrap_or("").into(),
        licence: args.option("--licence").unwrap_or("").into(),
    };
    let lang = args.option("--lang").unwrap_or("en");
    let model = sim_fmi::Model::for_export(entry, &cfg.to_text()?, lang, fmi_version(args)?)?.signed(&by);
    let file = model.archive(fmu_binaries(args)?).map_err(|(key, detail)| match key {
        "fmi-error-binary-twice" => Failure(key, format!("--binary {}", args.options("--binary").join(" --binary "))),
        _ => Failure(key, detail),
    })?;
    write_file(path, &file)
}

/// The binaries of `--binary` for an FMU, by default the one beside this program: file name and content.
fn fmu_binaries(args: &Args) -> Result<Vec<(String, Vec<u8>)>, Failure> {
    let binaries: Vec<std::path::PathBuf> = args.options("--binary").into_iter().map(Into::into).collect();
    // The program's own lies beside it, not in the folder a rerun is held to.
    if binaries.is_empty() {
        return Ok(vec![sim_fmi::own_library().map_err(|e| Failure("cli-error-fmu-binary", e))?]);
    }
    let read = |binary: &std::path::PathBuf| {
        let name = binary.file_name().and_then(|n| n.to_str()).unwrap_or("").to_string();
        if sim_fmi::binary_path(&name).is_none() {
            return Err(Failure("fmi-error-binary", binary.display().to_string()));
        }
        Ok((
            name,
            sim_core::files::read(binary)
                .map_err(|e| Failure("cli-error-fmu-binary", format!("{}: {e}", binary.display())))?,
        ))
    };
    binaries.iter().map(read).collect()
}

/// `aas <machine> --shell FILE.toml --out FILE.aasx`: the machine as an Asset Administration Shell
/// (`sim_components::shell`) with its FMU inside.
fn aas(args: &Args) -> Result<(), Failure> {
    let ((entry, named), (_, cfg)) = (named_config(args)?, machine_and_config(args)?);
    let need = |name| args.option(name).ok_or(Failure("cli-error-missing-value", String::from(name)));
    let (path, file) = (need("--out")?, need("--shell")?);
    let shell = sim_components::shell::Shell::parse(&read(file)?)
        .map_err(|e| Failure("shell-error-file", format!("{file}: {e}")))?;
    let text = args.option("--config").map(read).transpose()?.unwrap_or(entry.default_config.to_string());
    let lang = args.option("--lang").unwrap_or("en");
    let model = sim_fmi::Model::for_export(entry, &cfg.to_text()?, lang, fmi_version(args)?)?
        .signed(&sim_fmi::shell::signature(&shell));
    let package = sim_fmi::shell::package(&shell, &model, fmu_binaries(args)?, (&named, &cfg, &text));
    write_file(path, &package.map_err(|(key, detail)| Failure(key, detail))?)
}

fn fmi_version(args: &Args) -> Result<u8, Failure> {
    match args.option("--fmi") {
        None | Some("2") => Ok(2),
        Some("3") => Ok(3),
        Some(other) => Err(Failure("cli-error-choice", format!("--fmi {other} (2, 3)"))),
    }
}

/// `--pose V1,V2,...`, if given.
fn pose_option(args: &Args, entry: &MachineEntry, cfg: &Config) -> Result<Option<Vec<f64>>, Failure> {
    let Some(text) = args.option("--pose") else { return Ok(None) };
    axis_values("--pose", text, (entry.build)(cfg)?.axes()).map(Some)
}

/// `linearise <machine> [--pose V1,V2,...] [--friction none|stuck] [--out FILE.m|.py]`: the mechanics as A, B, C, D around
/// a pose at rest (`sim_components::linear`); without `--out` the MATLAB script on the output.
fn linearise(args: &Args, tr: &Translations) -> Result<(), Failure> {
    use sim_components::linear::{Friction, linearise};
    let (entry, cfg) = machine_and_config(args)?;
    let name = args.option("--friction").unwrap_or("none");
    let friction = Friction::from_name(name)
        .ok_or_else(|| Failure("cli-error-choice", format!("--friction {name} (none, stuck)")))?;
    let model = linearise(entry, &cfg, pose_option(args, entry, &cfg)?.as_deref(), friction)?;
    let path = args.option("--out").unwrap_or("model.m");
    let text =
        model.file(path, entry.id, tr).ok_or_else(|| Failure("cli-error-ending", format!("--out {path} (.m, .py)")))?;
    let mut out = output(args, "--out")?;
    write!(out, "{text}").and_then(|()| out.flush()).map_err(io)
}

/// `cad <machine> --out FILE.step|.glb|.3mf [--pose V1,V2,...]`: the machine as it is drawn (`sim_components::cad`), at the
/// pose or at the start.
fn cad(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let path = args.option("--out").ok_or(Failure("cli-error-missing-value", "--out".into()))?;
    let scene = sim_components::cad::drawn(entry, &cfg, pose_option(args, entry, &cfg)?.as_deref())?;
    let file = sim_components::cad::file(path, entry.id, &scene)
        .ok_or_else(|| Failure("cli-error-ending", format!("--out {path} (.step, .stp, .glb, .3mf)")))?;
    write_file(path, &file)?;
    eprintln!("{}", tr.tr_arg("cad-written", path));
    Ok(())
}

/// `report <machine> --out FILE`: the sizing report a customer signs (`sim_components::report`): the machine, plots of
/// the cycle, every verdict with value, limit and margin, where each input comes from, and a sign-off block. PDF for a
/// file ending in .pdf, HTML for .html or .htm; `--bands` adds the error bands, `--numerics` the numerical error. The result goes to the error stream: every check
/// passes, some fail (exit code 1), or none fails and some were not judged (exit code 0; the report lists them).
fn report(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let path = args.option("--out").ok_or(Failure("cli-error-missing-value", "--out".into()))?;
    let (entry, text, file, named, cfg) = text_and_configs(args)?;
    let source = file.unwrap_or_else(|| tr.tr("report-default-config").to_string());
    let mut report = sim_components::report::make(
        entry,
        &text,
        &source,
        &named,
        &cfg,
        [args.flag("--bands"), args.flag("--numerics")],
        tr,
    )?;
    if args.flag("--full-physics") {
        use sim_components::report::Block;
        let found = practice::with_full_physics(entry, &text, &named, &cfg)?;
        // Before what the report was made with and the sign-off.
        let at = report.blocks.iter().position(|b| *b == Block::Heading(tr.tr("provenance-title").to_string()));
        let at = at.unwrap_or(report.blocks.len());
        let mut blocks = vec![Block::Heading(tr.tr(found.title).to_string())];
        blocks.extend(found.blocks(tr));
        report.blocks.splice(at..at, blocks);
    }
    write_file(path, &report.file(path, args.option("--lang").unwrap_or("en"))?)?;
    let said = match (judged(report.passed), report.not_judged) {
        ("ok", 0) => tr.tr_arg("cli-report-pass", path),
        ("ok", n) => tr.tr_arg(
            "cli-report-not-judged",
            &format!("{}: {path}", tr.tr_arg("verdicts-count-not-judged", &n.to_string())),
        ),
        _ => tr.tr_arg("cli-report-fail", path),
    };
    eprintln!("{said}");
    Ok(())
}

/// `parts <machine>`: the catalogue parts the config names (`catalog::parts_list`) as CSV; with `--prices FILE` the price
/// of each line (and its CO2, where the file has it), and on the error stream the total, or the parts the list lacks.
fn parts(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let ((entry, named), (_, cfg)) = (named_config(args)?, machine_and_config(args)?);
    let prices = own_price_list(args)?;
    let list = sim_components::catalog::parts_list(entry, &named, &cfg)?;
    let mut out = output(args, "--out")?;
    let with_co2 = prices.as_ref().filter(|l| l.has_co2);
    writeln!(
        out,
        "part,part_number,count,maker,mass_kg,table,estimated{}{}",
        if prices.is_some() { ",price" } else { "" },
        if with_co2.is_some() { ",co2_kg" } else { "" }
    )
    .map_err(io)?;
    for p in &list {
        let mass = p.mass_kg.map_or(String::new(), |m| format!("{m:.2}"));
        let price = prices.as_ref().map(|l| l.of(p).map_or(String::new(), |v| format!("{v:.2}")));
        let price = price.map_or(String::new(), |v| format!(",{v}"));
        let co2 = with_co2.map_or(String::new(), |l| l.co2_kg(p).map_or(",".into(), |v| format!(",{v:.2}")));
        writeln!(
            out,
            "{},{},{},{},{mass},{},{}{price}{co2}",
            p.kind,
            p.name,
            p.count,
            p.maker(),
            p.source(),
            cell(&p.estimated)
        )
        .map_err(io)?;
    }
    if list.is_empty() {
        eprintln!("{}", tr.tr("cli-parts-none"));
    } else if let Some(prices) = &prices {
        eprintln!("{}", prices.total_text(&list, tr));
        if let Some(text) = prices.co2_text(&list, tr) {
            eprintln!("{text}");
        }
    }
    out.flush().map_err(io)?;
    study_report(args, "report-parts", sim_components::report::parts_blocks(&list, prices.as_ref(), tr), tr)
}

/// `compare <machine> --effect NAME`: the cycle run with `effects.NAME` on and with it off (`compare_effect`). Writes
/// every signal, or those `--signal ID` names (it may repeat), once per millisecond of the measured pass, on and off
/// side by side; `--differences FILE` the peak and the RMS of on less off per signal.
fn compare(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let (entry, cfg) = machine_and_config(args)?;
    let effect = args.option("--effect").ok_or(Failure("cli-error-missing-value", "--effect".into()))?;
    let found = sim_components::analysis::compare_effect(entry, &cfg, effect)?;
    let named = args.options("--signal");
    let place = |id: &str| {
        found.signals.iter().position(|s| s.id == id).ok_or(Failure("cli-error-bad-argument", format!("--signal {id}")))
    };
    // Every signal but the time, which is the first column anyway.
    let chosen: Vec<usize> = if named.is_empty() {
        (1..found.signals.len()).collect()
    } else {
        named.into_iter().map(place).collect::<Result<_, _>>()?
    };
    let mut out = output(args, "--out")?;
    let header: Vec<String> =
        chosen.iter().map(|&i| &found.signals[i]).map(|s| format!("{0}.on[{1}],{0}.off[{1}]", s.id, s.unit)).collect();
    writeln!(out, "time[s],{}", header.join(",")).map_err(io)?;
    let mut matched = 0;
    let mut span = [0.0; 2];
    for at in found.matches() {
        if matched == 0 {
            span[0] = found.on[at.row][0];
        }
        span[1] = found.on[at.row][0];
        matched += 1;
        let on = &found.on[at.row];
        let cells: Vec<String> =
            chosen.iter().map(|&i| format!("{:.9e},{:.9e}", on[i], at.value(|j| found.off[j][i]))).collect();
        writeln!(out, "{},{}", on[0], cells.join(",")).map_err(io)?;
    }
    out.flush().map_err(io)?;
    if matched == 0 {
        return Err(Failure("cli-no-overlap", String::new()));
    }
    let coverage =
        format!("{matched} / {} (on), {} (off), {} … {} s", found.on.len(), found.off.len(), span[0], span[1]);
    eprintln!("{}", tr.tr_arg("cli-compare-coverage", &coverage));
    if args.option("--differences").is_some() {
        let mut out = output(args, "--differences")?;
        writeln!(out, "signal,unit,peak_difference,rms_difference").map_err(io)?;
        for &i in &chosen {
            let (peak, rms) = found.difference(i);
            writeln!(out, "{},{},{peak:.6e},{rms:.6e}", found.signals[i].id, found.signals[i].unit).map_err(io)?;
        }
        out.flush().map_err(io)?;
    }
    Ok(())
}
