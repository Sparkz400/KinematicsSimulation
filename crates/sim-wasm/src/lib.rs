//! The simulator in the browser: core, machines and analysis built for `wasm32-unknown-unknown`, behind a few C-ABI
//! functions that take and give UTF-8 text. `web/index.html` loads the module and runs a sizing check with it.
//!
//! The page writes a request into memory from `alloc`, calls `call(kind, ptr, len)` and reads the answer, JSON, from
//! `out_ptr()` and `out_len()`. `call` returns 0 when the answer is a result and 1 when it is `{"error": "..."}`.
//!
//! | kind | request lines                                        | answer                                            |
//! | ---- | ---------------------------------------------------- | ------------------------------------------------- |
//! | 0    | language                                             | `[{"id", "name", "file"}]`, every machine         |
//! | 1    | machine id                                           | `{"config"}`, the machine's default config (TOML) |
//! | 2    | machine id, language and options, a config (TOML)    | the run's load per motor and its verdicts         |
//! | 3    | machine id, language and options, a config (TOML)    | `{"dt_s", "low", "high", "motors", "sample"}`: the 3D view starts |
//! | 4    | file name, language, then a machine file (TOML)      | `{"id", "name", "config"}`: the machine to use as an id |
//! | 5    | machine id, language and options, a config (TOML)    | `{"motor", "points"}`: frequency response of one motor |
//! | 6    | machine id, language, a config, `---`, a trace (CSV) | `{"rows", "advice"}`: masses and friction fitted to the trace |
//! | 7    | language, then translation keys, one a line          | `{key: text}`: the page's texts and those keys    |
//! | 8    | machine id, language, a config (TOML)                | `{"params", "parts"}`: the values the page's form edits |
//! | 9    | machine id, language, a config, `---`, `path = value` lines | `{"config", "changed", "compact"}`: the values set in the config's own text |
//! | 10   | machine id, language, a config (TOML)                | `{"step_s", "time", "signals", "motors"}`: the scopes of one pass of the cycle |
//! | 11   | file name, language, then its text                   | `{"text", "notes"}`: a config or machine file as this build reads it |
//! | 12   | machine id, language, a config (TOML)                | `{"summary", "all_pass", "rows"}`: the verdicts with error bands |
//! | 13   | machine id, language and options, a config (TOML)    | `{"rows"}`: the catalogue's motors on the cycle, ranked |
//! | 14   | machine id, language and options, a config (TOML)    | `{"pdf"}`: the sizing report, in base64           |
//! | 15   | machine id, language, a config, `---`, a change      | `{"config", "dials", "faults", "hidden"}`: the simple mode's sliders and faults |
//! | 16   | machine id, language, a config (TOML)                | `{"config", "lines"}`: a setting that passes every check |
//! | 17   | machine id, language                                 | `[name]`: what the 3D view's forces act on, by the number in their records |
//!
//! An empty config is the machine's default one. Parts the config names (`[parts]`) come from the built-in catalogue,
//! as in every front end. WebAssembly starts no threads, so analyses that share the processors natively run one after
//! another here.
//!
//! Options follow the language on its line, separated by spaces: `path` runs the path (format: `sim_components::path`)
//! that follows the config after a line `---` instead of the cycle, timed within the axis limits or with
//! `time-optimal` as fast as the motors allow (kinds 2 and 3); `motor=K`, `from=HZ`, `to=HZ`, `count=N` and
//! `amplitude=NM` set the sweep of kind 5 as `sim-cli sweep` takes them; `series=PREFIX` and `supply=NAME` (or `all`)
//! those of kind 13 as `sim-cli search` does; `bands` adds the error bands to the report (kind 14); `numerics` checks how
//! far the numerics may have the figures wrong (kinds 2 and 14). A line `---` is never part of a TOML config.
//!
//! Two kinds have something to tell before their answer, which the page gets by its import `env.early`, JSON as well:
//! kind 2 `{"rough"}`, the simple mode's result of the first pass alone, and with `numerics` `{"run_s"}`, the seconds its
//! own run simulated, each of the five runs that follow about as many; kind 16 its answer for the first setting that works,
//! while a better one is looked for.
//!
//! Machines: the registered ones by their id, the machine files of `machines/` built into the module as
//! `file:<name>.toml`, and a file the page hands in (kind 4) as `upload:<name>`.
//!
//! The 3D view: kind 3 sets the machine at its start pose and starts its cycle or path; `low` and `high` are the corners
//! of the box round its scene there, to fit the camera to and to lay the floor under. Then the page calls `frame(seconds)`, which runs the simulation
//! on by that many seconds and returns where `frame_len()` 32-bit floats lie, no JSON: a head of `HEAD` floats
//! (`time_s`, `cycle_s`, the tool's x, y, z, the number of parts, of obstacles, of samples and of arrows; NaN for what is
//! not known yet), `RECORD` floats per part, per obstacle and per arrow of a force or a motor's torque, as `record`,
//! `record_force` and `record_torque` lay them out, and `sample` floats per sample as
//! `Player::sample` lays them out: the plots' and the trail's data since the last frame. A request that is not a
//! finite time from 0 to `MAX_FRAME_S` is refused: `frame` returns null and the error is the answer at `out_ptr`.

use sim_components::analysis::{
    Cancelled, Progress, SWEEP_POINTS, analyse_cycle_telling, analyse_trajectory_with, default_sweep_amplitude,
    frequency_sweep, log_spaced, verdicts, with_progress,
};
use sim_components::numerics::Numerical;
use sim_components::sim::with_path;
use sim_components::simple::{self, Offer, Told};
use sim_components::{Command, Sim, load_config};
use sim_core::draw::{cross, mix, norm, scale, unit};
use sim_core::scene::{Arrow, Obstacle, Part, Scene, Shape, part_color};
use sim_core::{Config, MachineEntry, Translations};
use sim_machines::{LANGUAGES, MACHINES, find, translations};
use std::cell::RefCell;
use std::fmt::Write;
use std::sync::Arc;
use std::sync::atomic::Ordering::Relaxed;

/// Floats in front of the parts in a frame.
pub const HEAD: usize = 9;
/// Floats per part in a frame.
pub const RECORD: usize = 24;

// The page's meshes, by the number in a record. Each lies in the unit cube about the origin, which the record's matrix
// stretches to the part; what keeps its shape whatever the part's proportions (a bevel, a bolt, a ball) is made in the
// record's `edge`. The app draws the same kinds of part by the same words (`look::design`).
/// A box with bevelled edges.
pub const BOX_MESH: f32 = 0.0;
/// A cylinder along y with bevelled rims.
pub const ROUND_MESH: f32 = 1.0;
/// The mesh number of an obstacle: a cube drawn see-through.
pub const OBSTACLE_MESH: f32 = 2.0;

/// The mesh of a triangle's plate: half the unit cube, cut along y: its corners in x and z are (-0.5, -0.5), (0.5, -0.5) and
/// (-0.5, 0.5).
pub const WEDGE_MESH: f32 = 3.0;
/// A strip of a rope, a cable or a hose along y, round at both ends so that a bend has no gaps.
pub const LINE_MESH: f32 = 4.0;
/// A screw along y; the record's `pitch` is its lead.
pub const SCREW_MESH: f32 = 5.0;
/// An aluminium profile along y with T-slots.
pub const PROFILE_MESH: f32 = 6.0;
/// A plate or block, thin along y, with a bolt in each corner.
pub const PLATE_MESH: f32 = 7.0;
/// A servo motor in a box, its shaft towards -y and its connector on +z.
pub const MOTOR_MESH: f32 = 8.0;
/// The same in a cylinder.
pub const ROUND_MOTOR_MESH: f32 = 9.0;
/// A toothed pulley along y between two flanges; the record's `pitch` is that of its teeth.
pub const PULLEY_MESH: f32 = 10.0;
/// A thin tube along y with a ball joint at each end.
pub const ROD_MESH: f32 = 11.0;
/// A gearbox's stepped housing along y.
pub const GEARBOX_MESH: f32 = 12.0;
/// A force's arrow from the origin to y = 1.
pub const FORCE_MESH: f32 = 13.0;
/// A torque's arrow bent about y.
pub const TORQUE_MESH: f32 = 14.0;
/// The most simulated time one `frame` runs, s: more is refused rather than left to hang the page.
pub const MAX_FRAME_S: f64 = 60.0;
/// Floats of a sample in front of its motors: time, the tool's x, y, z, and its distance from the plan.
pub const SAMPLE_HEAD: usize = 5;
/// Signals per motor in a sample, each as its lowest and highest value over the sample: torque, torque command,
/// speed, speed command, following error.
pub const MOTOR_SIGNALS: usize = 5;
/// How long a sample spans, s: the plots get every peak, as the lowest and highest value within it.
pub const SAMPLE_S: f64 = 1e-3;

/// The verdicts' labels are the app's: one translation source for every front end.
static CHECK_LABELS: &[(&str, &str)] =
    &[("en", include_str!("../../sim-app/i18n/en.ftl")), ("de", include_str!("../../sim-app/i18n/de.ftl"))];

/// The page's own texts; kind 7 hands them out.
static PAGE_TEXTS: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

/// The machine files shipped in `machines/`, built in so that the page needs no third file.
static SHIPPED: &[(&str, &str)] = &[
    ("corexy.toml", include_str!("../../../machines/corexy.toml")),
    ("h-bot.toml", include_str!("../../../machines/h-bot.toml")),
    ("planar-delta.toml", include_str!("../../../machines/planar-delta.toml")),
    ("rack-gantry.toml", include_str!("../../../machines/rack-gantry.toml")),
    ("screw-portal.toml", include_str!("../../../machines/screw-portal.toml")),
    ("single-axis.toml", include_str!("../../../machines/single-axis.toml")),
    ("t-gantry.toml", include_str!("../../../machines/t-gantry.toml")),
    ("xyz-portal.toml", include_str!("../../../machines/xyz-portal.toml")),
];

thread_local! {
    /// The machine files read so far, by the id the page uses for them.
    static FILES: RefCell<Vec<(String, &'static MachineEntry)>> = const { RefCell::new(Vec::new()) };
}

thread_local! {
    static OUT: std::cell::RefCell<Vec<u8>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Room for a request of `len` bytes, which the caller writes and hands to `call`; `call` frees it.
#[unsafe(no_mangle)]
pub extern "C" fn alloc(len: usize) -> *mut u8 {
    let mut buffer = Vec::<u8>::with_capacity(len.max(1));
    let ptr = buffer.as_mut_ptr();
    std::mem::forget(buffer);
    ptr
}

/// Where the last answer is.
#[unsafe(no_mangle)]
pub extern "C" fn out_ptr() -> *const u8 {
    OUT.with(|o| o.borrow().as_ptr())
}

/// How long the last answer is, in bytes.
#[unsafe(no_mangle)]
pub extern "C" fn out_len() -> usize {
    OUT.with(|o| o.borrow().len())
}

/// # Safety
/// `ptr` comes from `alloc(len)` and holds `len` bytes written by the caller; it is not used afterwards.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn call(kind: u32, ptr: *mut u8, len: usize) -> u32 {
    sim_components::provenance::built_from(sim_build::COMMIT, sim_build::MODIFIED);
    let request = unsafe { Vec::from_raw_parts(ptr, len, len.max(1)) };
    SIMULATED.set((0.0, 0.0));
    #[cfg(target_arch = "wasm32")]
    sim_components::report::set_clock(unsafe { now() } as u64);
    sim_components::analysis::on_step(Some(stepped));
    let runs = Arc::new(Progress::default());
    RUNS.set(runs.clone());
    let answer = with_progress(&runs, || handle(kind, &String::from_utf8_lossy(&request)))
        .unwrap_or_else(|Cancelled| Err("cancelled".into()));
    // Only a request tells the page; the 3D view's `frame` steps without.
    sim_components::analysis::on_step(None);
    let (answer, code) = match answer {
        Ok(json) => (json, 0),
        Err(message) => (format!("{{\"error\":{}}}", quote(&message)), 1),
    };
    OUT.with(|o| *o.borrow_mut() = answer.into_bytes());
    code
}

thread_local! {
    /// Seconds simulated in the current request (`call`), and how many of them the page was told.
    static SIMULATED: std::cell::Cell<(f64, f64)> = const { std::cell::Cell::new((0.0, 0.0)) };
    /// The runs of the current request: how many are done and planned.
    static RUNS: RefCell<Arc<Progress>> = RefCell::default();
}

/// How often the page hears how far a request has got, in simulated seconds.
const PROGRESS_EVERY_S: f64 = 0.5;

#[cfg(target_arch = "wasm32")]
#[link(wasm_import_module = "env")]
unsafe extern "C" {
    /// The page's (its worker's `env.progress`): seconds simulated so far in the current request, and how many of its
    /// runs are done, of how many (0 of 0 where it is one run).
    fn progress(simulated_s: f64, runs: f64, of: f64);
    /// The page's clock, s since 1970: the module has none of its own.
    fn now() -> f64;
    /// What a request has to tell before its answer, UTF-8 text read before this returns.
    fn early(ptr: *const u8, len: usize);
}

thread_local! {
    static EARLY: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

/// What requests told before their answers since this was last asked, for tests: in the browser the page has heard it.
pub fn told_early() -> Vec<String> {
    EARLY.take()
}

fn tell_early(json: String) {
    #[cfg(target_arch = "wasm32")]
    unsafe {
        early(json.as_ptr(), json.len())
    };
    #[cfg(not(target_arch = "wasm32"))]
    EARLY.with_borrow_mut(|told| told.push(json));
}

/// After every base step of a request: tells the page every `PROGRESS_EVERY_S` simulated.
fn stepped(dt: f64) {
    let (done, told) = SIMULATED.get();
    let done = done + dt;
    if done - told < PROGRESS_EVERY_S {
        SIMULATED.set((done, told));
        return;
    }
    SIMULATED.set((done, done));
    let (_runs, _of) = RUNS.with_borrow(|r| (r.done.load(Relaxed) as f64, r.total.load(Relaxed) as f64));
    #[cfg(target_arch = "wasm32")]
    unsafe {
        progress(done, _runs, _of)
    };
}

/// Seconds that pass, for `simple::make_it_work`.
fn clock() -> f64 {
    #[cfg(target_arch = "wasm32")]
    return unsafe { now() };
    #[cfg(not(target_arch = "wasm32"))]
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |t| t.as_secs_f64())
}

/// The answer to a request as `call` gets it, or the message of why there is none.
pub fn handle(kind: u32, request: &str) -> Result<String, String> {
    let r = Request::parse(request);
    match kind {
        0 => Ok(list(language(r.id))),
        1 => Ok(format!("{{\"config\":{}}}", quote(machine(r.id, "en")?.default_config))),
        2 => size(&r),
        3 => play(&r),
        4 => upload(r.id, r.lang, r.config),
        5 => sweep(&r),
        6 => fit(&r),
        7 => Ok(texts(language(r.id), request.lines().skip(1))),
        8 => form(&r),
        9 => apply(&r),
        10 => scopes(&r),
        11 => Ok(upgraded(&r)),
        12 => bands(&r),
        13 => search(&r),
        14 => report(&r),
        15 => simple_mode(&r),
        16 => make_it_work(&r),
        17 => force_names(&r),
        _ => Err(format!("unknown request kind: {kind}")),
    }
}

/// A request's lines: the machine, the language with options after it, the config, and after a line `---` the text
/// the options name (a path, a trace).
struct Request<'a> {
    id: &'a str,
    lang: &'static str,
    options: Vec<&'a str>,
    config: &'a str,
    extra: &'a str,
}

impl<'a> Request<'a> {
    fn parse(request: &'a str) -> Self {
        let mut lines = request.splitn(3, '\n');
        let (id, second, rest) =
            (lines.next().unwrap_or("").trim(), lines.next().unwrap_or(""), lines.next().unwrap_or(""));
        let mut words = second.split_whitespace();
        let lang = language(words.next().unwrap_or(""));
        let (config, extra) = match rest.strip_prefix("---\n").or(rest.strip_prefix("---\r\n")) {
            Some(extra) => ("", extra),
            None => rest.split_once("\n---\n").or(rest.split_once("\n---\r\n")).unwrap_or((rest, "")),
        };
        Request { id, lang, options: words.collect(), config, extra }
    }

    fn flag(&self, name: &str) -> bool {
        self.options.contains(&name)
    }

    /// The text of an option `name=text`; "" without it.
    fn text(&self, name: &str) -> &'a str {
        self.options.iter().find_map(|o| o.strip_prefix(name)?.strip_prefix('=')).unwrap_or("")
    }

    /// The config's text: the machine's default one where the request has none.
    fn config_text(&self, entry: &MachineEntry) -> &'a str {
        if self.config.trim().is_empty() { entry.default_config } else { self.config }
    }

    /// The number of an option `name=value`; `default` without it.
    fn number(&self, name: &str, default: f64) -> Result<f64, String> {
        let prefix = format!("{name}=");
        match self.options.iter().find_map(|o| o.strip_prefix(prefix.as_str())) {
            None => Ok(default),
            Some(v) => v.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| format!("{name}={v}")),
        }
    }
}

/// A machine by the id the page uses: a registered one, a machine file of `machines/` (read the first time it is
/// asked for) or one the page handed in.
fn machine(id: &str, lang: &str) -> Result<&'static MachineEntry, String> {
    if let Some(entry) = find(id) {
        return Ok(entry);
    }
    if let Some(entry) = FILES.with(|f| f.borrow().iter().find(|(k, _)| k == id).map(|(_, e)| *e)) {
        return Ok(entry);
    }
    match id.strip_prefix("file:").and_then(|name| SHIPPED.iter().find(|(f, _)| *f == name)) {
        Some((name, text)) => read_file(id, name, lang, text),
        None => Err(format!("unknown machine: {id}")),
    }
}

/// A machine file read and checked as `sim_machines::load_file` checks a file (TOML, or JSON by the extension of
/// `name`), kept under `id`. An error names the file and the line (a JSON file: the key alone).
fn read_file(id: &str, name: &str, lang: &str, text: &str) -> Result<&'static MachineEntry, String> {
    let known: Vec<Config> = MACHINES.iter().map(|m| m.config()).collect();
    let json = name.to_ascii_lowercase().ends_with(".json");
    let urdf = name.to_ascii_lowercase().ends_with(".urdf");
    let stem = name.rsplit_once('.').map_or(name, |(stem, _)| stem);
    let tr = translations(lang, MACHINES[0]);
    let converted = if json {
        sim_machines::json_to_toml(text).map_err(|e| tr.tr_arg(e.key(), e.detail()))?
    } else if urdf {
        sim_machines::urdf_as_machine_file(text, stem).map_err(|e| tr.tr_arg(e.key(), e.detail()))?
    } else {
        text.to_string()
    };
    let entry = sim_netlist::from_text(&converted, !json && !urdf, stem, &known, sim_machines::build_arm).map_err(
        |(e, line)| {
            let at = line.map_or(String::new(), |line| format!(":{line}"));
            tr.tr_arg(e.key(), &format!("{name}{at}: {}", e.detail()))
        },
    )?;
    FILES.with(|f| {
        let mut files = f.borrow_mut();
        files.retain(|(k, _)| k != id);
        files.push((id.to_string(), entry));
    });
    Ok(entry)
}

/// A machine file the page hands in (kind 4), TOML or JSON by its file name's extension; one of the same name before is
/// replaced.
fn upload(name: &str, lang: &str, text: &str) -> Result<String, String> {
    let name = if name.is_empty() { "machine.toml" } else { name };
    let id = format!("upload:{name}");
    let entry = read_file(&id, name, lang, text)?;
    Ok(format!(
        "{{\"id\":{},\"name\":{},\"config\":{}}}",
        quote(&id),
        quote(translations(lang, entry).tr(entry.key)),
        quote(entry.default_config)
    ))
}

/// A config or machine file the page opens, `id` its name, as this build reads it, and the lines on what was changed for
/// it (`sim_core::upgrade`); a text that is not read here comes back as it is, and the request it goes to refuses it.
fn upgraded(r: &Request) -> String {
    let text = sim_core::upgrade::read(sim_core::upgrade::Kind::Config, r.config.to_string(), r.id);
    let tr = translations(r.lang, MACHINES[0]);
    let notes: Vec<String> = sim_core::upgrade::noted().iter().map(|(key, d)| tr.tr_arg(key, d)).collect();
    format!("{{\"text\":{},\"notes\":{}}}", quote(&text), quote(&notes.join("\n")))
}

/// The machine, its translations with the checks' labels, and the config of the request as it is written, its parts named.
fn named(r: &Request) -> Result<(&'static MachineEntry, Translations, Config), String> {
    let entry = machine(r.id, r.lang)?;
    let mut tr = translations(r.lang, entry);
    CHECK_LABELS.iter().chain(PAGE_TEXTS).filter(|(l, _)| *l == r.lang).for_each(|(_, t)| tr.add(t));
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let cfg: Config =
        if r.config.trim().is_empty() { entry.config() } else { load_config(entry, r.config).map_err(refused)? };
    Ok((entry, tr, cfg))
}

/// `named` with the parts' values put in from the catalogue.
fn configured(r: &Request) -> Result<(&'static MachineEntry, Translations, Config), String> {
    let (entry, tr, cfg) = named(r)?;
    let cfg = sim_components::catalog::resolve(entry, &cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
    Ok((entry, tr, cfg))
}

/// The poses at times of the request's path (option `path`), planned from where `sim` stands, with what the planned
/// path is off the given one, mm, as `sim-cli` warns of it; `None` without the option.
fn planned_path(
    r: &Request,
    cfg: &Config,
    sim: &Sim,
    tr: &Translations,
) -> Result<Option<(Vec<(f64, Vec<f64>)>, f64)>, String> {
    if !r.flag("path") {
        return Ok(None);
    }
    // Read as `sim-cli --path` reads a file of no known extension: a path, or robot moves as CSV.
    let reading = sim_components::program::Reading::of(cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
    let runs = sim_components::program::read_with("", r.extra, sim.machine.axes(), sim.control.planned_pos(), &reading)
        .map_err(|e| tr.tr_arg("web-path-unreadable", &e.detail))?;
    if runs.iter().all(|run| run.pieces.is_empty()) {
        return Err(tr.tr("web-path-empty").to_string());
    }
    let optimal = r.flag("time-optimal");
    let refused = |e: sim_components::CommandError| tr.tr(e.key).to_string();
    let Some(pieces) = sim_components::program::as_path(&runs) else {
        return Ok(Some((sim.plan_program(&runs, optimal).map_err(refused)?, 0.0)));
    };
    let deviation = sim.path_deviation(pieces, optimal).map_err(refused)?;
    Ok(Some((sim.plan_path(pieces, optimal).map_err(refused)?, deviation * 1e3)))
}

/// The machine of the 3D view: its simulation, the frame it hands the page, and the cycle passes it has seen.
struct Player {
    sim: Sim,
    scene: Scene,
    frame: Vec<f32>,
    passes: u64,
    /// When the latest pass began, once one has been seen to begin.
    pass_began: Option<f64>,
    /// How long the latest whole pass took, s; NaN before one has run.
    cycle_s: f64,
    /// Base steps per sample, and how many of the sample being gathered have run.
    every: u64,
    gathered: u64,
    /// The sample being gathered: per motor and signal the lowest and highest value so far.
    range: Vec<f32>,
    /// The samples since the last frame, `sample_len` floats each.
    samples: Vec<f32>,
    /// What the forces drawn so far act on, translation keys; a force's record has its place here.
    owners: Vec<&'static str>,
    /// How large the arrows are drawn on this machine (`arrow_scale`).
    arrows: f64,
    /// The motors whose torque turns a shaft, which an arrow can go round: the place of the k-th's among them.
    turning: Vec<bool>,
    /// The motors' angles and speeds, room kept from one step to the next.
    angle: Vec<f64>,
    speed: Vec<f64>,
}

thread_local! {
    static PLAYER: RefCell<Option<Player>> = const { RefCell::new(None) };
}

/// What the forces drawn so far act on, in the language asked for; a force's record has its place in the list.
fn force_names(r: &Request) -> Result<String, String> {
    let tr = translations(r.lang, machine(r.id, r.lang)?);
    let owners = PLAYER.with(|p| p.borrow().as_ref().map_or(Vec::new(), |player| player.owners.clone()));
    Ok(format!("[{}]", owners.iter().map(|key| quote(tr.tr(key))).collect::<Vec<_>>().join(",")))
}

/// Floats per sample for a machine of `motors` motors.
pub fn sample_len(motors: usize) -> usize {
    SAMPLE_HEAD + 2 * MOTOR_SIGNALS * motors
}

/// Sets up the 3D view (kind 3): the machine at rest at its start pose, its cycle or its path commanded.
fn play(r: &Request) -> Result<String, String> {
    let (entry, tr, cfg) = configured(r)?;
    let mut sim = Sim::new(entry, &cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
    let command = match planned_path(r, &cfg, &sim, &tr)? {
        Some((points, _)) => Command::Trajectory(points),
        None => Command::StartCycle,
    };
    sim.command(command).map_err(|e| tr.tr(e.key).to_string())?;
    let motors = sim.machine.motors().to_vec();
    let infos = sim.signal_infos();
    let turning = motors.iter().map(|m| {
        let id = format!("motor.{}.torque", m.id);
        infos.iter().any(|s| s.id == id && s.unit == "N m")
    });
    let mut player = Player {
        turning: turning.collect(),
        owners: Vec::new(),
        arrows: 1.0,
        passes: sim.control.cycle_passes(),
        every: ((SAMPLE_S / sim.dt).round() as u64).max(1),
        gathered: 0,
        range: Vec::new(),
        samples: Vec::new(),
        angle: vec![0.0; motors.len()],
        speed: vec![0.0; motors.len()],
        sim,
        scene: Scene::default(),
        frame: Vec::new(),
        pass_began: None,
        cycle_s: f64::NAN,
    };
    player.advance(0.0);
    let drawn = (player.frame[5] + player.frame[6]) as usize * RECORD;
    let (lo, hi) = bounds(&player.frame[HEAD..HEAD + drawn]);
    player.arrows = arrow_scale(lo, hi);
    let corner = |at: [f32; 3]| at.map(|v| number(v.into())).join(",");
    let names: Vec<String> =
        motors.iter().map(|m| format!("{{\"id\":{},\"name\":{}}}", quote(m.id), quote(tr.tr(m.key)))).collect();
    let json = format!(
        "{{\"dt_s\":{},\"low\":[{}],\"high\":[{}],\"motors\":[{}],\"sample\":{}}}",
        number(player.sim.dt),
        corner(lo),
        corner(hi),
        names.join(","),
        sample_len(motors.len())
    );
    PLAYER.with(|p| *p.borrow_mut() = Some(player));
    Ok(json)
}

impl Player {
    /// Runs on by `seconds` (whole base steps) and writes the frame.
    fn advance(&mut self, seconds: f64) {
        self.samples.clear();
        for _ in 0..(seconds / self.sim.dt).round() as u64 {
            self.sim.step();
            // The controller counts the passes, as `analyse_cycle` does: from one count to the next is a pass.
            let passes = self.sim.control.cycle_passes();
            if passes != self.passes {
                let now = self.sim.time();
                if let Some(began) = self.pass_began {
                    self.cycle_s = now - began;
                }
                (self.passes, self.pass_began) = (passes, Some(now));
            }
            self.sample();
        }
        self.scene = Scene::default();
        self.sim.scene(&mut self.scene);
        let tool = self.scene.tool.map_or([f32::NAN; 3], |p| p.map(|v| v as f32));
        self.frame.clear();
        let samples = self.samples.len() / sample_len(self.speed.len());
        let mut drawn = Vec::new();
        let among = Among::of(&self.scene.parts);
        self.scene.parts.iter().for_each(|part| record(part, &among, &mut drawn));
        let (parts, obstacles) = (drawn.len() / RECORD, self.scene.obstacles.iter().filter(|o| !o.away).count());
        let head = [self.sim.time(), self.cycle_s, tool[0].into(), tool[1].into(), tool[2].into()];
        self.frame.extend(head.map(|v| v as f32));
        self.frame.extend([parts, obstacles, samples, 0].map(|n| n as f32));
        self.frame.append(&mut drawn);
        self.scene.obstacles.iter().filter(|o| !o.away).for_each(|o| record_obstacle(o, &mut self.frame));
        let before = self.frame.len();
        self.record_arrows();
        self.frame[8] = ((self.frame.len() - before) / RECORD) as f32;
        self.frame.extend_from_slice(&self.samples);
    }

    /// The arrows the app shows (`Overlays::forces`): the machine's forces over 0.5 N, and each turning motor's torque from
    /// 0.01 N m round its shaft.
    fn record_arrows(&mut self) {
        for arrow in &self.scene.arrows {
            if norm(arrow.force) > 0.5 {
                let owner = self.owners.iter().position(|o| *o == arrow.owner_key).unwrap_or_else(|| {
                    self.owners.push(arrow.owner_key);
                    self.owners.len() - 1
                });
                record_force(arrow, owner, self.arrows, &mut self.frame);
            }
        }
        // The k-th motor housing is motor k's; one without a rotor's bar after it has no shaft (a planar motor's coils).
        let parts = &self.scene.parts;
        let housings = parts.iter().enumerate().filter(|(_, p)| p.id == sim_core::scene::MOTOR_PART);
        for (k, (i, part)) in housings.take(self.turning.len()).enumerate() {
            let torque = self.sim.control.drives[k].torque;
            if self.turning[k] && torque.abs() >= 0.01 && parts[i..].iter().any(|p| p.id == "rotor-bar") {
                record_torque(part, k, torque, self.arrows, &mut self.frame);
            }
        }
    }

    /// Takes this base step's motor signals into the sample being gathered, and closes the sample after `every`
    /// steps: `SAMPLE_HEAD` floats (time, the tool's x, y, z in the scene, its distance from where the plan has it then,
    /// m; NaN where the machine has no mapping), then per motor the lowest and highest torque, torque command (N m),
    /// speed, speed command (rad/s) and following error (rad) over the sample.
    fn sample(&mut self) {
        let sim = &self.sim;
        sim.machine.motor_state(&sim.state, &mut self.angle, &mut self.speed);
        if self.gathered == 0 {
            self.range.clear();
            self.range.resize(2 * MOTOR_SIGNALS * self.speed.len(), f32::NAN);
        }
        for (k, d) in sim.control.drives.iter().enumerate() {
            let values = [d.torque, d.torque_command, self.speed[k], d.speed_command, d.following_error];
            for (i, v) in values.into_iter().enumerate() {
                let at = 2 * (MOTOR_SIGNALS * k + i);
                // NaN loses to any number in `min` and `max`: the first value starts the range.
                self.range[at] = self.range[at].min(v as f32);
                self.range[at + 1] = self.range[at + 1].max(v as f32);
            }
        }
        self.gathered += 1;
        if self.gathered < self.every {
            return;
        }
        self.gathered = 0;
        let tool = sim.tool_point();
        let planned = sim.machine.scene_point(&sim.control.set_pos);
        let gap = match (tool, planned) {
            (Some(t), Some(p)) => (0..3).map(|i| (t[i] - p[i]).powi(2)).sum::<f64>().sqrt(),
            _ => f64::NAN,
        };
        let tool = tool.unwrap_or([f64::NAN; 3]);
        self.samples.extend([sim.time(), tool[0], tool[1], tool[2], gap].map(|v| v as f32));
        self.samples.extend_from_slice(&self.range);
    }
}

/// An obstacle as the page draws it, `RECORD` floats as `record` lays them out: mesh `OBSTACLE_MESH` (the unit cube,
/// drawn see-through), stretched to the obstacle's box, grey, or red while a part of the machine touches it.
pub fn record_obstacle(obstacle: &Obstacle, out: &mut Vec<f32>) {
    let (c, s) = (obstacle.aabb.centre, obstacle.aabb.size.map(|v| v.abs().max(1e-6)));
    out.push(OBSTACLE_MESH);
    out.extend([s[0], 0.0, 0.0, 0.0, 0.0, s[1], 0.0, 0.0, 0.0, 0.0, s[2], 0.0].map(|v| v as f32));
    out.extend([c[0] as f32, c[1] as f32, c[2] as f32, 1.0]);
    out.extend(if obstacle.contact { [0.9, 0.15, 0.1] } else { [0.55, 0.57, 0.62] });
    out.extend([0.0, 0.6, 0.0, 0.0]);
}

/// How many times as large as on a machine of 1.5 m across the arrows are drawn: with the machine, as in the app
/// (`marks::scale`), so that a crane's are seen and a small stage's do not hide it.
pub fn arrow_scale(low: [f32; 3], high: [f32; 3]) -> f64 {
    (norm(std::array::from_fn(|i| f64::from(high[i] - low[i]))) / 1.5).clamp(0.4, 12.0)
}

/// Half the thickness of an arrow's shaft on a machine of 1.5 m, m, as in the app.
const SHAFT: f64 = 0.0045;

/// A force's arrow, `RECORD` floats laid out as a part's: mesh `FORCE_MESH`, the matrix that stretches it from where the force
/// acts to 0.1 log10(1 + F / 10 N) m along it, times `large`, and in place of the colour the force in N, `owner` and 0.
pub fn record_force(arrow: &Arrow, owner: usize, large: f64, out: &mut Vec<f32>) {
    let force = norm(arrow.force);
    let length = 0.1 * (1.0 + force / 10.0).log10() * large;
    let along = unit(arrow.force);
    let up = if along[2].abs() > 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 0.0, 1.0] };
    let across = unit(cross(along, up));
    // The head takes at most 0.6 of the arrow: 6 of its shaft's half thickness.
    let edge = (SHAFT * large).min(0.1 * length);
    push(FORCE_MESH, [across, scale(along, length), cross(across, along)], arrow.pos, [force, owner as f64, 0.0], out);
    out.extend([0.0, 0.0, edge as f32, 0.0]);
}

/// The arrow of motor `k`'s torque (N m) round its shaft at the flange, laid out as a force's: mesh `TORQUE_MESH`, bent about
/// the matrix's y at the length of its x, and in place of the colour the torque, `k` and the angle it goes round, positive
/// right-handed about y: an eighth of a turn up to 0.1 N m, three quarters from 100 N m, between them with the logarithm.
pub fn record_torque(motor: &Part, k: usize, torque: f64, large: f64, out: &mut Vec<f32>) {
    let [x, y, z] = motor.axes();
    // The shaft points along the housing's own -y (`draw::motor`).
    let (shaft, middle, length, across) = match &motor.shape {
        Shape::Box { size } => (scale(y, -1.0), motor.pos, size[1].abs(), size[0].hypot(size[2])),
        Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => {
            (scale(y, -1.0), motor.pos, length.abs(), radius * 8f64.sqrt())
        }
        Shape::Segment { to, width } => {
            let ([along, ..], length) = motor.strip(*to);
            (along, std::array::from_fn(|i| 0.5 * (motor.pos[i] + to[i])), length, width * 2f64.sqrt())
        }
        Shape::Prism { length, .. } => (scale(y, -1.0), motor.pos, length.abs(), motor.half_extent()[0]),
    };
    let up = if shaft[2].abs() > 0.9 { x } else { [0.0, 0.0, 1.0] };
    let from = unit(cross(shaft, if norm(cross(shaft, up)) > 1e-3 { up } else { z }));
    let reach = 0.62 * across;
    let turn = std::f64::consts::TAU * (0.125 + 0.625 * ((torque.abs() / 0.1).max(1.0).log10() / 3.0).min(1.0));
    let sense = if motor.reversed { -torque.signum() } else { torque.signum() };
    let at = std::array::from_fn(|i| middle[i] + 0.36 * length * shaft[i]);
    let columns = [scale(from, reach), shaft, scale(cross(from, shaft), -reach)];
    push(TORQUE_MESH, columns, at, [torque, k as f64, turn * sense], out);
    out.extend([0.0, 0.0, (SHAFT * large) as f32, 0.0]);
}

/// The first 20 floats of a record: mesh, matrix, three more.
fn push(mesh: f32, columns: [[f64; 3]; 3], at: [f64; 3], three: [f64; 3], out: &mut Vec<f32>) {
    out.push(mesh);
    for c in columns {
        out.extend([c[0] as f32, c[1] as f32, c[2] as f32, 0.0]);
    }
    out.extend([at[0] as f32, at[1] as f32, at[2] as f32, 1.0]);
    out.extend(three.map(|v| v as f32));
}

/// What a part's look takes from the parts it stands among.
#[derive(Debug, Default, Clone, Copy)]
pub struct Among {
    /// A track's segments or magnets: the motors are flat movers on it.
    track: bool,
    /// An electric cylinder: a rod slides into it and has no ball joints.
    cylinder: bool,
    /// How far apart the belts' teeth are, m: 5 mm where nothing says so.
    pitch: f32,
}

impl Among {
    pub fn of(parts: &[Part]) -> Self {
        let mut among = Among { pitch: 0.005, ..Default::default() };
        for part in parts {
            among.track |= part.is(&["segment", "magnet"]);
            among.cylinder |= matches!(part.shape, Shape::Segment { .. }) && part.is(&["cylinder"]);
            if part.id == "belt" && part.pitch > 0.0 {
                among.pitch = part.pitch;
            }
        }
        among
    }
}

/// The mesh of a part of `size` (as the mesh has it: along its own x, y and z) and, where that has a long or a thin axis,
/// which one of the part's own is the mesh's y. By the words of its id, as the app's `look::design`.
fn mesh_of(part: &Part, size: [f64; 3], among: &Among) -> (f32, usize) {
    let order = |a: usize, b: usize| size[a].total_cmp(&size[b]);
    let longest = (0..3).max_by(|a, b| order(*a, *b)).unwrap_or(1);
    let thinnest = (0..3).min_by(|a, b| order(*a, *b)).unwrap_or(1);
    let middle = size.iter().sum::<f64>() - size[longest] - size[thinnest];
    let slender = size[1] > 8.0 * size[0];
    let [r, g, b] = part.color;
    let grey = r.max(g).max(b) - r.min(g).min(b) < 0.1;
    let is = |words: &[&str]| part.is(words);
    let mark = ["-bar", "-spoke", "-mark"].iter().any(|end| part.id.ends_with(end)) || part.id == "belt-tooth";
    let mesh = match &part.shape {
        Shape::Prism { .. } => WEDGE_MESH,
        Shape::Screw { .. } => SCREW_MESH,
        Shape::Cylinder { .. } if is(&["motor"]) => ROUND_MOTOR_MESH,
        Shape::Cylinder { .. } if is(&["pinion"]) => ROUND_MESH,
        Shape::Cylinder { .. } if is(&["gearbox", "gear"]) => GEARBOX_MESH,
        Shape::Cylinder { .. } if is(&["pulley", "idler"]) && size[1] < 1.5 * size[0] => PULLEY_MESH,
        Shape::Cylinder { .. } if is(&["rod", "forearm"]) && slender => ROD_MESH,
        Shape::Cylinder { .. } => ROUND_MESH,
        Shape::Segment { .. } if part.is_round() => match () {
            _ if is(&["cable", "rope", "sling", "hose", "pipe", "wire"]) => LINE_MESH,
            _ if is(&["motor"]) => ROUND_MOTOR_MESH,
            _ if is(&["rod", "forearm"]) && slender && !among.cylinder => ROD_MESH,
            _ => ROUND_MESH,
        },
        Shape::Segment { .. } => {
            let bar = !is(&["belt", "web", "film", "sheet", "rack", "rail", "brace", "crank", "segment", "effector"])
                && !is(&["link", "lever", "arm", "shaft", "ram", "quill", "column", "gearbox"]);
            return if bar && grey && size[0] > 4.0 * size[1] && size[1] >= 0.02 {
                (PROFILE_MESH, 0)
            } else {
                (BOX_MESH, 1)
            };
        }
        Shape::Box { .. } if mark || part.id.ends_with("cable-chain") => BOX_MESH,
        Shape::Box { .. } if is(&["plug"]) && size[0] < 0.05 && size[1] > 1.5 * size[0] => ROUND_MESH,
        Shape::Box { .. } if is(&["motor"]) && size[thinnest] > 0.4 * size[longest] && !among.track => MOTOR_MESH,
        Shape::Box { .. } => {
            let ground = is(&["rail", "payload", "box", "workpiece", "quill", "follower", "blade", "window", "crank"])
                || is(&["fixture", "rod", "rack"]);
            let bolted = is(&["motor", "gearbox", "carriage", "slider", "trolley", "plate", "platform", "table"])
                || is(&["flange", "bracket", "base", "bed", "fixture", "slide", "effector"]);
            // Aluminium profiles are made up to some 160 mm wide: a stouter column is steel.
            if !ground && middle <= 2.5 * size[thinnest] && middle < 0.18 && size[longest] >= 4.0 * middle {
                return (PROFILE_MESH, longest);
            }
            return if bolted && middle > 0.03 { (PLATE_MESH, thinnest) } else { (BOX_MESH, 1) };
        }
    };
    (mesh, 1)
}

/// How metallic and how rough a part is, 0 to 1, by its kind and, where that says nothing, by its colour: grey is metal, any
/// other colour paint, as the app's `look::finish`. A colour with a meaning (warmth, a belt's tension) is on matt paint.
fn finish(part: &Part, mesh: f32) -> [f32; 2] {
    const PAINT: [f32; 2] = [0.0, 0.42];
    const PLASTIC: [f32; 2] = [0.0, 0.5];
    const RUBBER: [f32; 2] = [0.0, 0.8];
    const STEEL: [f32; 2] = [1.0, 0.34];
    const GROUND: [f32; 2] = [1.0, 0.25];
    let [r, g, b] = part.color;
    let (most, least) = (r.max(g).max(b), r.min(g).min(b));
    let (grey, dark) = (most - least < 0.1, most < 0.35);
    let is = |words: &[&str]| part.is(words);
    match mesh {
        _ if part.heat.is_some() => [0.0, 0.6],
        _ if is(&["conveyor", "bumper", "foot"]) || part.id.ends_with("belt") || part.id == "belt-tooth" => RUBBER,
        MOTOR_MESH | ROUND_MOTOR_MESH => PAINT,
        LINE_MESH if is(&["hose"]) => [0.0, 0.25],
        LINE_MESH if is(&["cable"]) => [0.0, 0.55],
        LINE_MESH if is(&["pipe"]) => STEEL,
        LINE_MESH => [0.55, 0.62],
        _ if is(&["plug"]) => STEEL,
        _ if is(&["glass"]) => [0.0, 0.1],
        _ if is(&["wafer"]) => [1.0, 0.1],
        _ if is(&["screw"]) || is(&["rail"]) && grey => GROUND,
        _ if is(&["chain"]) => [0.0, 0.75],
        _ if is(&["payload", "tote", "box", "workpiece", "core", "tile", "magnets", "roll", "web", "film"]) => PLASTIC,
        _ if !grey || mesh == BOX_MESH && is(&["base", "bed", "column", "gearbox", "cabinet"]) => PAINT,
        ROD_MESH | ROUND_MESH | PULLEY_MESH if !dark => STEEL,
        _ => [if dark { 0.85 } else { 1.0 }, 0.46],
    }
}

/// A part's colour without its load: the scenes' greys near black are lifted as in the app (`look::color`), or a dark arm is
/// a hole in the picture; what is of rubber, rope or cable and the marks on turning parts stay dark.
pub fn own_color(part: &Part) -> [f32; 3] {
    let [r, g, b] = part.color;
    let (most, least) = (r.max(g).max(b), r.min(g).min(b));
    let mark = ["-bar", "-spoke", "-mark"].iter().any(|end| part.id.ends_with(end));
    match part {
        _ if mark || most - least >= 0.1 || most >= 0.35 => part.color,
        _ if part.is(&["belt", "rope", "cable", "chain", "hose", "tile", "magnets", "bumper", "foot"]) => part.color,
        _ if part.is(&["gearbox"]) => [0.50, 0.47, 0.43],
        _ if part.is(&["carriage", "slider", "trolley", "ram", "arm", "link", "lever", "tool"]) => [0.29, 0.36, 0.46],
        _ => [0.38, 0.40, 0.43],
    }
}

/// One part as the page draws it, records of `RECORD` floats: the mesh (`*_MESH`), the matrix that takes the mesh to the part
/// in scene coordinates (4 × 4, column by column, as WebGL takes it), the colour (`part_color`, red, green, blue in 0..1),
/// how metallic and how rough it is, `edge` (m: its bevel, or what its mesh's details are made in) and `pitch` (m: a screw's
/// lead, a pulley's teeth). A strip is stretched from `pos` to `to`; a plate of any outline (`Shape::Prism`) is a record per
/// triangle of it, any other part one. `among` is what stands beside it.
pub fn record(part: &Part, among: &Among, out: &mut Vec<f32>) {
    // Sizes are drawn as their size, whatever the sign, and never flat, so that the shader can invert the matrix.
    let size = |v: f64| v.abs().max(1e-6);
    let axes = part.axes();
    let (axes, sizes, middle) = match &part.shape {
        Shape::Box { size } => (axes, *size, part.pos),
        Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => {
            (axes, [2.0 * radius, *length, 2.0 * radius], part.pos)
        }
        Shape::Segment { to, width } => {
            let ([along, across, through], length) = part.strip(*to);
            let middle = std::array::from_fn(|i| 0.5 * (part.pos[i] + to[i]));
            if part.is_round() {
                ([across, along, through], [*width, length, *width], middle)
            } else {
                ([along, across, through], [length, *width, part.thickness(*width)], middle)
            }
        }
        Shape::Prism { length, .. } => (axes, [1.0, *length, 1.0], part.pos),
    };
    let sizes = sizes.map(size);
    let (mesh, up) = mesh_of(part, sizes, among);
    let least = sizes[0].min(sizes[1]).min(sizes[2]);
    let radius = 0.5 * sizes[0];
    let bevel = (least / 12.0).clamp(0.0002, 0.004);
    let (edge, pitch) = match mesh {
        LINE_MESH => (radius, 0.0),
        SCREW_MESH => (0.5 * bevel, if let Shape::Screw { lead, .. } = part.shape { size(lead) } else { 0.0 }),
        // Half the slots' module's corner; a bolt's thread, a twelfth of the narrower side at most.
        PROFILE_MESH => (0.075 * sizes[(up + 1) % 3].min(sizes[(up + 2) % 3]), 0.0),
        PLATE_MESH => ((0.09 * sizes[(up + 1) % 3].min(sizes[(up + 2) % 3])).clamp(0.003, 0.012), 0.0),
        MOTOR_MESH => (0.06 * sizes[0].min(sizes[2]), 0.0),
        ROUND_MOTOR_MESH | GEARBOX_MESH => (0.04 * radius, 0.0),
        PULLEY_MESH => {
            (0.0035f64.min(0.15 * radius), f64::from(if part.pitch > 0.0 { part.pitch } else { among.pitch }))
        }
        ROD_MESH => ((1.7 * radius).min(0.2 * sizes[1]), 0.0),
        _ => (bevel, 0.0),
    };
    let colour = part_color(own_color(part), part.highlight, part.heat).map(f64::from);
    let [metal, rough] = finish(part, mesh);
    let look = [metal, rough, edge as f32, pitch as f32];
    if let Shape::Prism { outline, .. } = &part.shape {
        let [x, y, z] = axes;
        let point = |p: [f64; 2]| -> [f64; 3] { std::array::from_fn(|i| part.pos[i] + p[0] * x[i] + p[1] * z[i]) };
        for corners in sim_core::draw::ears(outline) {
            let [a, b, c] = corners.map(|i| point(outline[i]));
            let side = |to: [f64; 3]| -> [f64; 3] { std::array::from_fn(|i| to[i] - a[i]) };
            push(mesh, [side(b), scale(y, sizes[1]), side(c)], mix(b, c, 0.5), colour, out);
            out.extend(look);
        }
        return;
    }
    // The part's axis `up` as the mesh's y, the other two after it in turn: the frame stays right-handed.
    let column = |k: usize| scale(axes[k % 3], sizes[k % 3]);
    push(mesh, [column(up + 2), column(up), column(up + 1)], middle, colour, out);
    out.extend(look);
}

/// The box with edges along the axes round every part of `records` (`RECORD` floats each): lowest and highest corner.
pub fn bounds(records: &[f32]) -> ([f32; 3], [f32; 3]) {
    let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    for r in records.as_chunks::<RECORD>().0 {
        for i in 0..3 {
            // The mesh fits in the unit cube; that cube's corners reach half of each column out from its centre.
            let half = (r[1 + i].abs() + r[5 + i].abs() + r[9 + i].abs()) / 2.0;
            lo[i] = lo[i].min(r[13 + i] - half);
            hi[i] = hi[i].max(r[13 + i] + half);
        }
    }
    (lo, hi)
}

/// Runs the 3D view's machine on by `seconds` and returns its frame (see the module's documentation); null before
/// kind 3 has set one up, and null with the error as the answer at `out_ptr` for a time that is not finite, below 0
/// or over `MAX_FRAME_S` (an infinite one ran the steps' count to the largest integer and hung the page).
#[unsafe(no_mangle)]
pub extern "C" fn frame(seconds: f64) -> *const f32 {
    if !(0.0..=MAX_FRAME_S).contains(&seconds) {
        let error = format!("{{\"error\":{}}}", quote(&format!("frame: {seconds} s is not from 0 to {MAX_FRAME_S} s")));
        OUT.with(|o| *o.borrow_mut() = error.into_bytes());
        return std::ptr::null();
    }
    PLAYER.with(|p| {
        p.borrow_mut().as_mut().map_or(std::ptr::null(), |player| {
            player.advance(seconds);
            player.frame.as_ptr()
        })
    })
}

/// How many floats the last frame has.
#[unsafe(no_mangle)]
pub extern "C" fn frame_len() -> usize {
    PLAYER.with(|p| p.borrow().as_ref().map_or(0, |player| player.frame.len()))
}

fn language(asked: &str) -> &'static str {
    LANGUAGES.iter().copied().find(|l| *l == asked).unwrap_or("en")
}

/// The registered machines, then the machine files of `machines/` and those the page handed in (`"file": true`).
fn list(lang: &str) -> String {
    let mut rows: Vec<String> = MACHINES
        .iter()
        .map(|m| {
            let tr = translations(lang, m);
            let plain = |of: &str| quote(tr.tr(&format!("{}-simple{of}", m.key)));
            format!(
                "{{\"id\":{},\"name\":{},\"file\":false,\"use\":{},\"plain\":{},\"what\":{}}}",
                quote(m.id),
                quote(tr.tr(m.key)),
                quote(&Offer::of(m).group),
                plain(""),
                plain("-what")
            )
        })
        .collect();
    let shipped = SHIPPED.iter().map(|(name, _)| (format!("file:{name}"), name.to_string()));
    let uploaded = FILES.with(|f| {
        let files = f.borrow();
        let ids: Vec<String> = files.iter().map(|(id, _)| id.clone()).filter(|id| id.starts_with("upload:")).collect();
        ids.into_iter().map(|id| (id.clone(), id["upload:".len()..].to_string())).collect::<Vec<_>>()
    });
    for (id, file) in shipped.chain(uploaded) {
        // The file's own [machine] name, translated where it is a translation key; the file name where it does not
        // read. `of`: the registered machine whose name it takes, i.e. the file form of that machine.
        let entry = machine(&id, lang).ok();
        let name = entry.map_or(file.clone(), |e| translations(lang, e).tr(e.key).to_string());
        let of = entry.and_then(|e| MACHINES.iter().find(|m| m.key == e.key)).map_or("null".into(), |m| quote(m.id));
        rows.push(format!("{{\"id\":{},\"name\":{},\"file\":true,\"of\":{of}}}", quote(&id), quote(&name)));
    }
    format!("[{}]", rows.join(","))
}

/// The page's texts (`i18n/*.ftl` of this crate) in `lang`, and those of `keys` from the simulator's translations
/// and the app's (axis, quantity and check names), as one JSON object.
fn texts<'a>(lang: &str, keys: impl Iterator<Item = &'a str>) -> String {
    let mut tr = translations(lang, MACHINES[0]);
    CHECK_LABELS.iter().chain(PAGE_TEXTS).filter(|(l, _)| *l == lang).for_each(|(_, t)| tr.add(t));
    let own = PAGE_TEXTS[0].1.lines().filter_map(|l| l.split_once(" = ").map(|(k, _)| k.trim()));
    let keys: Vec<&str> =
        own.filter(|k| !k.starts_with('#')).chain(keys.map(str::trim).filter(|k| !k.is_empty())).collect();
    let rows: Vec<String> = keys.iter().map(|k| format!("{}:{}", quote(k), quote(tr.tr(k)))).collect();
    format!("{{{}}}", rows.join(","))
}

/// The cycle of the config, one pass measured by `analyse_cycle`, or the path of the request run through by
/// `analyse_trajectory`, and judged as `sim-cli verdicts` judges it; per motor every column of `sim-cli analyze`, with
/// the operating points and the torque-speed curve. The column names are fixed: a motor's `torque_unit` and
/// `speed_unit` say what its `*_torque_nm` and `peak_speed_rad_s` hold (N m and rad/s, on a linear motor N and m/s).
fn size(r: &Request) -> Result<String, String> {
    let (entry, tr, cfg) = configured(r)?;
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let mut sim = Sim::new(entry, &cfg).map_err(refused)?;
    let motors = sim.machine.motors().to_vec();
    let infos = sim.signal_infos();
    let unit_of = |motor: &str, signal: &str, rotary: &str| {
        let id = format!("motor.{motor}.{signal}");
        infos.iter().find(|s| s.id == id).map_or(rotary, |s| s.unit.as_str()).to_string()
    };
    let mut warnings: Vec<String> = sim
        .limit_violations
        .iter()
        .map(|v| tr.tr_arg(v.key, &format!("{}: {:.4} > {:.4}", tr.tr(motors[v.motor].key), v.needed, v.allowed)))
        .collect();
    let path = planned_path(r, &cfg, &sim, &tr)?;
    let on_path = path.is_some();
    let named =
        if r.config.trim().is_empty() { entry.config() } else { load_config(entry, r.config).map_err(refused)? };
    let offer = Offer::of(entry);
    let dials = offer.dials(entry, &named);
    // Without its marks nothing says what was not judged: the first pass is never green.
    let mut first = |load| {
        if let Ok(judged) = verdicts(&cfg, &load) {
            let told = Told::of(&tr, (&offer, &dials), &named, (&load, &judged), None, 0);
            tell_early(format!("{{\"rough\":{}}}", plain_words(&tr, &told, offer.parts > 0.0, false)));
        }
    };
    let load = match path {
        Some((points, deviation)) => {
            // As `sim-cli`: not below what the figure can show.
            let shown = format!("{deviation:.4}");
            if shown != "0.0000" {
                warnings.push(tr.tr_arg("path-deviation", &shown));
            }
            let reading = sim_components::program::Reading::of(&cfg).map_err(refused)?;
            let notes = sim_components::program::notes("", r.extra, &reading);
            warnings.extend(notes.iter().map(|(key, detail)| tr.tr_arg(key, detail)));
            analyse_trajectory_with(&mut sim, points, false)
        }
        None => analyse_cycle_telling(&mut sim, false, &mut first),
    }
    .map_err(|e| tr.tr(e.key).to_string())?;
    let judged = verdicts(&cfg, &load).map_err(refused)?;
    let numerics = if r.flag("numerics") {
        tell_early(format!("{{\"run_s\":{}}}", number(SIMULATED.get().0)));
        let of = if on_path { with_path(&cfg, "", r.extra, r.flag("time-optimal")) } else { Ok(cfg.clone()) };
        Some(of.and_then(|cfg| sim_components::numerics::study(entry, &cfg)).map_err(refused)?)
    } else {
        None
    };
    let or_null = |v: Option<f64>| v.map_or("null".to_string(), number);
    let belt = load.belt_tension;
    // The tool's place (axes in m) and turn (axes in rad) each by itself: a group without an axis has no error, not 0.
    let has = |unit: &str| sim.machine.axes().iter().any(|a| a.unit == unit);
    let (place, turn) = (has("m"), has("rad"));
    let machine_wide = [
        ("belt_tension_min_n", belt.map(|b| b.0)),
        ("belt_tension_max_n", belt.map(|b| b.1)),
        ("path_error_peak_m", place.then_some(load.path_error_peak)),
        ("path_error_rms_m", place.then_some(load.path_error_rms)),
        // As the app's table: tracking along a path, the settling at a dwell of the cycle; the other is no figure there.
        ("tracking_error_peak_m", (place && on_path).then_some(load.tracking_error_peak)),
        ("dwell_error_peak_m", (place && !on_path).then_some(load.dwell_error_peak)),
        ("path_angle_error_peak_rad", turn.then_some(load.path_angle_error_peak)),
        ("path_angle_error_rms_rad", turn.then_some(load.path_angle_error_rms)),
        ("tracking_angle_error_peak_rad", (turn && on_path).then_some(load.tracking_angle_error_peak)),
        ("dwell_angle_error_peak_rad", (turn && !on_path).then_some(load.dwell_angle_error_peak)),
        ("belt_slack_time_s", load.belt_slack_time),
        ("radial_load_peak_n", load.radial_load_peak),
        ("guide_load_peak_n", load.guide_load.map(|g| g.0)),
        ("guide_life_km", sim_components::analysis::guide_life_km(&cfg, &load)),
        ("guide_life_h", sim_components::analysis::guide_life_h(&cfg, &load)),
        // effects.thermal_warm_start: the largest change of a rise over the measured pass, K; null from cold.
        ("warm_start_change_k", load.warm_start.map(|w| w.change)),
    ];
    let machine_wide: Vec<String> = machine_wide.iter().map(|(k, v)| format!("{}:{}", quote(k), or_null(*v))).collect();
    let warnings: Vec<String> = warnings.iter().map(|w| quote(w)).collect();
    let text = if r.config.trim().is_empty() { entry.default_config } else { r.config };
    let made = sim_components::provenance::Provenance::of(entry, text, &named, &cfg).map_err(refused)?;
    let made = sim_components::provenance::table(Some(&made), &[]).to_string();
    let mut json = format!(
        "{{\"made_with\":{},\"machine\":{},\"cycle_s\":{},\"tripped\":{},\"warnings\":[{}],{},\"motors\":[",
        quote(&made),
        quote(entry.id),
        number(load.duration),
        load.tripped,
        warnings.join(","),
        machine_wide.join(",")
    );
    for (k, (motor, m)) in motors.iter().zip(&load.motors).enumerate() {
        // A figure whose effect is off is null (the page's "–"), not the 0 the analysis leaves in it.
        let p = sim.control.drive_params_of(k);
        let with = |on: bool, v: f64| on.then_some(v);
        let columns = [
            ("peak_torque_nm", Some(m.peak_torque)),
            ("rms_torque_nm", Some(m.rms_torque)),
            ("peak_speed_rad_s", Some(m.peak_speed)),
            ("utilisation", Some(m.utilisation)),
            ("thermal_utilisation", Some(m.thermal_utilisation)),
            ("rms_current_a", Some(m.rms_current)),
            ("peak_current_a", Some(m.peak_current)),
            ("winding_rise_k", Some(m.winding_rise)),
            ("housing_rise_k", with(p.heating && p.thermal_nodes.is_some(), m.housing_rise)),
            ("drive_overload", with(p.overload.is_some(), m.drive_overload)),
            ("energy_in_j", Some(m.energy_in)),
            ("energy_regenerated_j", Some(m.energy_regenerated)),
            ("peak_regenerated_power_w", Some(m.peak_regenerated_power)),
            ("largest_regeneration_j", Some(m.largest_regeneration)),
            ("cubic_mean_torque_nm", Some(m.cubic_mean_torque)),
            // Measured on the simulated DC link only; without it the verdicts judge the braking from the energies.
            ("braking_resistor_energy_j", with(p.dc_link, m.resistor_energy)),
            ("braking_resistor_mean_power_w", with(p.dc_link, m.resistor_energy / load.duration)),
            ("dc_link_peak_voltage_v", with(p.dc_link, m.peak_dc_link_voltage)),
            ("mains_energy_j", with(p.dc_link && p.regenerative, m.mains_energy)),
            ("pulley_bearing_life_h", sim_components::analysis::pulley_bearing_life_h(&cfg, m)),
            ("gearbox_life_h", sim_components::analysis::gearbox_life_h(&cfg, m)),
            ("belt_tooth_utilisation", sim_components::analysis::belt_tooth_utilisation(&cfg, m).map_err(refused)?),
            ("gearbox_gearing_life_h", sim_components::analysis::gearbox_gearing_life_h(&cfg, m)),
            ("motor_bearing_life_h", sim_components::analysis::motor_bearing_life_h(&cfg, m)),
        ];
        let _ = write!(
            json,
            "{}{{\"id\":{},\"name\":{},\"torque_unit\":{},\"speed_unit\":{}",
            if k == 0 { "" } else { "," },
            quote(motor.id),
            quote(tr.tr(motor.key)),
            quote(&unit_of(motor.id, "torque", "N m")),
            quote(&unit_of(motor.id, "speed", "rad/s"))
        );
        for (key, value) in columns {
            let _ = write!(json, ",{}:{}", quote(key), or_null(value));
        }
        let pair = |(s, t): (f64, f64)| format!("[{},{}]", number(s), number(t));
        let points: Vec<String> = m.points.iter().copied().map(pair).collect();
        let (curve, s1) = torque_speed_curve(sim.control.drive_params_of(k));
        let (curve, s1): (Vec<String>, Vec<String>) =
            (curve.into_iter().map(pair).collect(), s1.into_iter().map(pair).collect());
        let _ = write!(
            json,
            ",\"points\":[{}],\"curve\":[{}],\"s1\":[{}]}}",
            points.join(","),
            curve.join(","),
            s1.join(",")
        );
    }
    // What each verdict rests on and what was not judged (`marks`), as `sim-cli verdicts` gives it.
    let origins = sim_components::marks::Origins::new(entry, text, &named, &cfg).map_err(refused)?;
    let ids: Vec<&str> = motors.iter().map(|m| m.id).collect();
    let unjudged =
        sim_components::marks::not_judged(entry, &cfg, judged.iter().map(|v| (v.check, v.motor))).map_err(refused)?;
    let mut bands: Vec<_> = judged.iter().cloned().map(sim_components::analysis::Band::of).collect();
    if let Some(study) = &numerics {
        study.mark(&mut bands);
    }
    let counts = sim_components::marks::Counts::of(&bands, false, sim_components::marks::open(&unjudged));
    let label = |check: &str, motor: Option<usize>| {
        tr.tr(&sim_components::report::check_key(check, motor.is_some_and(|k| sim.machine.motor_linear(k)))).to_string()
    };
    // The effects of the real machine the config has off.
    let left_out: Vec<String> = sim_components::full_physics::left_out(entry, &cfg)
        .map_err(refused)?
        .iter()
        .map(|l| format!("{{\"effect\":{},\"text\":{}}}", quote(l.effect), quote(&l.text(&tr))))
        .collect();
    let not_judged: Vec<String> = unjudged
        .iter()
        .map(|n| {
            format!(
                "{{\"check\":{},\"label\":{},\"motor\":{},\"reason\":{}}}",
                quote(n.check),
                quote(&label(n.check, n.motor)),
                n.motor.map_or("null".into(), |k| quote(motors[k].id)),
                quote(&n.text(&tr))
            )
        })
        .collect();
    let _ = write!(
        json,
        "],\"summary\":{},\"all_pass\":{},\"not_judged\":[{}],\"left_out\":[{}]",
        quote(&counts.text(&tr)),
        counts.clean(),
        not_judged.join(","),
        left_out.join(",")
    );
    let _ = write!(
        json,
        ",\"numerics\":{}",
        numerics.map_or("null".into(), |study| numerics_rows(&study, &tr, &*sim.machine, label))
    );
    if !on_path {
        let gaps = unjudged.iter().filter(|n| n.is_gap()).count();
        let at_bounds = counts.fail_within_bounds + counts.undecided;
        let told = Told::of(&tr, (&offer, &dials), &named, (&load, &judged), Some(gaps), at_bounds);
        use sim_components::marks::Source;
        let estimates = judged
            .iter()
            .any(|v| matches!(origins.verdict(v, &ids), Source::NotStated | Source::Estimate | Source::Placeholder));
        let _ = write!(json, ",\"simple\":{}", plain_words(&tr, &told, offer.parts > 0.0, estimates));
    }
    json.push_str(",\"verdicts\":[");
    for (i, v) in judged.iter().enumerate() {
        let source = origins.verdict(v, &ids);
        let notes = sim_components::marks::notes(&bands[i], false, &tr);
        let note_ids = notes.iter().map(|n| n.id()).collect::<Vec<_>>().join(";");
        let notes: Vec<String> = notes.iter().map(|n| quote(&n.text(&tr))).collect();
        let _ = write!(
            json,
            "{}{{\"unit\":{},\"source\":{},\"source_label\":{},\"notes\":[{}],\"note_ids\":{},\"capped\":{},\"undecided\":{},",
            if i == 0 { "" } else { "," },
            quote(&sim_components::marks::unit(&*sim.machine, v)),
            quote(source.id()),
            quote(tr.tr(&source.key())),
            notes.join(","),
            quote(&note_ids),
            sim_components::marks::life_above_cap(v),
            v.ok && bands[i].numerical.is_some_and(|n| n.undecided)
        );
        let _ =
            write!(
                json,
                "\"check\":{},\"label\":{},\"motor\":{},\"value\":{},\"limit\":{},\"margin\":{},\"ok\":{}}}",
                quote(v.check),
                quote(tr.tr(&sim_components::report::check_key(
                    v.check,
                    v.motor.is_some_and(|k| sim.machine.motor_linear(k))
                ))),
                v.motor.map_or("null".into(), |k| quote(motors[k].id)),
                number(v.value),
                number(v.limit),
                // As the sizing report has it: the share of the limit left, 1 - value / limit (limit / value for a check
                // that must stay above its limit); null where there is none (0 of an at-least check).
                number(1.0 - sim_components::analysis::utilisation(v)),
                v.ok
            );
    }
    json.push_str("]}");
    Ok(json)
}

/// How far the numerics may have each figure and check wrong, the rows of `sim-cli numerics`: `error` null where a run
/// lacked the figure, `order` null where it did not close in evenly.
fn numerics_rows(
    study: &sim_components::numerics::Study,
    tr: &Translations,
    machine: &dyn sim_core::Machine,
    label: impl Fn(&str, Option<usize>) -> String,
) -> String {
    let row = |id: &str, label: &str, motor: Option<usize>, unit: &str, value: f64, n: &Numerical| {
        format!(
            "{{\"id\":{},\"label\":{},\"motor\":{},\"unit\":{},\"value\":{},\"error\":{},\"sampling_error\":{},\"order\":{},\"undecided\":{}}}",
            quote(id),
            quote(label),
            motor.map_or("null".into(), |k| quote(machine.motors()[k].id)),
            quote(unit),
            number(value),
            number(n.error),
            number(n.sampling),
            n.order.map_or("null".into(), number),
            n.undecided
        )
    };
    let figures = study.figures.iter().map(|f| {
        let unit = f.unit(f.motor.is_some_and(|k| machine.motor_linear(k)));
        row(f.id, &format!("{} [{unit}]", tr.tr(&f.key())), f.motor, unit, f.value, &f.numerical)
    });
    let checks = study.checks.iter().map(|(v, n)| {
        row(v.check, &label(v.check, v.motor), v.motor, &sim_components::marks::unit(machine, v), v.value, n)
    });
    format!("[{}]", figures.chain(checks).collect::<Vec<_>>().join(","))
}

/// A cycle's result as the simple mode says it, JSON: the light, the sentences, whether a limit is an estimate, and the big
/// figures as they are written, with what a kWh at a price of 1 costs in a year of one hour.
fn plain_words(tr: &Translations, told: &Told, parts: bool, estimates: bool) -> String {
    let light = match told.light {
        simple::Light::Red => "red",
        simple::Light::Amber => "amber",
        simple::Light::Green => "green",
    };
    let sentences: Vec<String> = told.sentences.iter().map(|s| quote(s)).collect();
    let figures = told.figures.map_or("null".to_string(), |f| {
        let shown = [
            ("time", format!("{} s", simple::decimal(tr, f.cycle_s, 2))),
            (if parts { "parts" } else { "cycles" }, simple::decimal(tr, f.per_hour, 0)),
            ("energy", simple::energy(tr, f.energy_j)),
            ("accuracy", f.off_target_text(tr)),
        ];
        let shown: Vec<String> = shown.iter().map(|(id, text)| format!("[{},{}]", quote(id), quote(text))).collect();
        format!("{{\"shown\":[{}],\"cost_h\":{}}}", shown.join(","), number(f.cost_per_year(1.0, 1.0)))
    });
    format!(
        "{{\"light\":{},\"sentences\":[{}],\"estimates\":{estimates},\"figures\":{figures}}}",
        quote(light),
        sentences.join(",")
    )
}

/// The verdicts of the config's cycle with each value of `[bounds]` at its low and at its high bound (kind 12), as
/// `sim-cli verdicts --bands`: per check the lowest and highest value and limit, whether the worst case passes and the
/// share of the runs that did, in per cent.
fn bands(r: &Request) -> Result<String, String> {
    use sim_components::analysis::{bounds, verdict_bands};
    let (entry, tr, cfg) = configured(r)?;
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let bounds = bounds(&cfg).map_err(refused)?;
    if bounds.is_empty() {
        return Err(tr.tr("web-no-bounds").into());
    }
    let bands = verdict_bands(entry, &cfg, &bounds).map_err(refused)?;
    let machine = (entry.build)(&cfg).map_err(refused)?;
    let judged = bands.iter().filter(|b| b.nominal).map(|b| (b.verdict.check, b.verdict.motor));
    let unjudged = sim_components::marks::not_judged(entry, &cfg, judged).map_err(refused)?;
    let counts = sim_components::marks::Counts::of(&bands, true, sim_components::marks::open(&unjudged));
    let rows: Vec<String> = bands
        .iter()
        .map(|b| {
            let motor = b.verdict.motor;
            let key = sim_components::report::check_key(b.verdict.check, motor.is_some_and(|k| machine.motor_linear(k)));
            format!(
                "{{\"check\":{},\"label\":{},\"motor\":{},\"low\":{},\"high\":{},\"limit\":[{},{}],\"ok\":{},\"share\":{}}}",
                quote(b.verdict.check),
                quote(tr.tr(&key)),
                motor.map_or("null".into(), |k| quote(machine.motors()[k].id)),
                number(b.low),
                number(b.high),
                number(b.limit_low),
                number(b.limit_high),
                b.ok,
                number(100.0 * b.share_shown(3))
            )
        })
        .collect();
    Ok(format!(
        "{{\"summary\":{},\"all_pass\":{},\"rows\":[{}]}}",
        quote(&counts.text(&tr)),
        counts.clean(),
        rows.join(",")
    ))
}

/// Every motor of the catalogue at a supply on the config's cycle (kind 13), each with the gearbox and drive that go with
/// it, ranked as `sim-cli search` ranks them: passing ones first, the lightest first. `set`: the lines that put the parts
/// into the config (kind 9).
fn search(r: &Request) -> Result<String, String> {
    use sim_components::catalog::{Options, Parts, SUPPLIES, search};
    let (entry, tr, cfg) = named(r)?;
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let own = Parts::of(&cfg).map_err(refused)?.supply;
    let supplies = match r.text("supply") {
        "" => vec![own],
        "all" => SUPPLIES.to_vec(),
        one => vec![*SUPPLIES.iter().find(|s| **s == one).ok_or_else(|| tr.tr_arg("ui-search-bad-supply", one))?],
    };
    let series = r.text("series");
    let found =
        search(entry, &cfg, &supplies, &|article| article.starts_with(series), &Options::default()).map_err(refused)?;
    if found.is_empty() {
        return Err(tr.tr_arg("ui-search-none", series));
    }
    let linear = (entry.build)(&sim_components::catalog::resolve(entry, &cfg).map_err(refused)?)
        .map_err(refused)?
        .motor_linear(0);
    let rows: Vec<String> = found
        .iter()
        .map(|c| {
            let (check, share) = match c.tightest() {
                Some((check, share)) => (tr.tr(&sim_components::report::check_key(check, linear)).to_string(), share),
                None if c.result.is_some() => (String::new(), f64::NAN),
                None => {
                    let reason = format!("ui-search-{}", c.refused);
                    (tr.tr(if tr.has(&reason) { &reason } else { "ui-search-refused" }).to_string(), f64::NAN)
                }
            };
            let set: Vec<String> = simple::part_lines(c, own).iter().map(|line| quote(line)).collect();
            format!(
                "{{\"motor\":{},\"gearbox\":{},\"drive\":{},\"supply\":{},\"mass\":{},\"cost\":{},\"ok\":{},\"check\":{},\"share\":{},\"set\":[{}]}}",
                quote(c.article),
                quote(&c.gearbox),
                quote(c.drive),
                quote(c.supply),
                number(c.mass),
                number(c.cost),
                c.passes(),
                quote(&check),
                number(share),
                set.join(",")
            )
        })
        .collect();
    Ok(format!("{{\"rows\":[{}]}}", rows.join(",")))
}

/// The sizing report of the config's cycle as `sim-cli report` writes it (kind 14), a PDF in base64; `bands` for the
/// error bands in it, `numerics` for the numerical error of every figure and check.
fn report(r: &Request) -> Result<String, String> {
    let (entry, tr, named) = named(r)?;
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let cfg = sim_components::catalog::resolve(entry, &named).map_err(refused)?;
    let text = r.config_text(entry);
    let source = tr.tr(if text == entry.default_config { "report-default-config" } else { "web-report-source" });
    let more = ["bands", "numerics"].map(|name| r.flag(name));
    let made = sim_components::report::make(entry, text, source, &named, &cfg, more, &tr).map_err(refused)?;
    Ok(format!("{{\"pdf\":\"{}\"}}", sim_components::report::base64(&made.pdf())))
}

/// The simple mode's view of a config (kind 15), after the change in the request's last part, if any: `start` (a config
/// still the machine's own becomes the one this mode starts with), `dial N VALUE` or `fault N on` / `off`. Answers the
/// config's text, the sliders and the faults there are, and what of the config neither shows.
fn simple_mode(r: &Request) -> Result<String, String> {
    let (entry, tr, mut cfg) = named(r)?;
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let (offer, before) = (Offer::of(entry), cfg.clone());
    let words: Vec<&str> = r.extra.split_whitespace().collect();
    let unknown = || format!("simple mode: {}", r.extra.trim());
    let at = |list: usize, text: &str| text.parse().ok().filter(|i: &usize| *i < list).ok_or_else(unknown);
    match words[..] {
        [] => {}
        ["start"] if cfg == entry.config() => cfg = offer.start(entry).map_err(refused)?,
        ["start"] => {}
        ["dial", i, value] => {
            let value = value.parse().ok().filter(|v: &f64| v.is_finite()).ok_or_else(unknown)?;
            let i = at(offer.sliders.len(), i)?;
            // Within the slider's range, as the app's slider keeps it.
            let dial = offer.dials(entry, &cfg).into_iter().find(|d| d.slider == i).ok_or_else(unknown)?;
            cfg = offer.set(entry, &cfg, i, value.clamp(dial.min, dial.max)).map_err(refused)?;
        }
        ["fault", i, on] => {
            let fault = &offer.faults[at(offer.faults.len(), i)?];
            let mut list = cfg.array("fault").cloned().unwrap_or_default();
            list.retain(|f| !simple::is_fault(f, fault));
            if on == "on" {
                list.push(simple::whole_fault(fault));
            }
            sim_components::set_config(entry, &mut cfg, "fault", toml::Value::Array(list)).map_err(refused)?;
        }
        _ => return Err(unknown()),
    }
    let text = r.config_text(entry);
    let text = if cfg == before { text.to_string() } else { edited(text, &cfg).map_err(refused)? };
    let dials: Vec<String> = offer
        .dials(entry, &cfg)
        .iter()
        .map(|d| {
            format!(
                "{{\"slider\":{},\"label\":{},\"hint\":{},\"unit\":{},\"value\":{},\"min\":{},\"max\":{},\"decimals\":{}}}",
                d.slider,
                quote(tr.tr(&format!("simple-slider-{}", d.kind))),
                quote(tr.tr(&format!("simple-slider-{}-hint", d.kind))),
                quote(&d.unit),
                number(d.value),
                number(d.min),
                number(d.max),
                d.decimals()
            )
        })
        .collect();
    let faults: Vec<String> = offer
        .faults
        .iter()
        .zip(offer.broken(&cfg))
        .map(|(fault, on)| format!("{{\"label\":{},\"on\":{on}}}", quote(tr.tr(&simple::fault_key(fault)))))
        .collect();
    let hidden: Vec<String> = offer.hidden(entry, &cfg).iter().map(|path| quote(&label(&tr, path))).collect();
    Ok(format!(
        "{{\"config\":{},\"dials\":[{}],\"faults\":[{}],\"hidden\":[{}]}}",
        quote(&text),
        dials.join(","),
        faults.join(","),
        hidden.join(",")
    ))
}

/// "Axis X · Highest velocity [m/s]" for `axis.x.max_velocity_m_s`, as the app's parameter panel names it.
fn label(tr: &Translations, path: &str) -> String {
    match path.rsplit_once('.') {
        Some(("effects", leaf)) => tr.tr(&format!("effect-{leaf}")).to_string(),
        Some((table, leaf)) => {
            let (group, param) = (format!("group-{}", table.replace('.', "-")), format!("param-{leaf}"));
            format!("{} · {}", tr.tr(&group), tr.tr(&param))
        }
        None => path.to_string(),
    }
}

/// "Make it work" (kind 16, `simple::make_it_work`): the config of a setting that passes every check and what was changed
/// for it, a sentence each; `config` null where none was found, with what to change instead. The first setting that works is
/// told early, in the same form.
fn make_it_work(r: &Request) -> Result<String, String> {
    let (entry, tr, cfg) = named(r)?;
    let offer = Offer::of(entry);
    let answer = |config: &str, lines: &[String]| {
        let lines: Vec<String> = lines.iter().map(|line| quote(line)).collect();
        format!("{{\"config\":{config},\"lines\":[{}]}}", lines.join(","))
    };
    let found = |fix: &simple::Fix| -> Result<String, String> {
        let text = edited(r.config_text(entry), &fix.config).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
        Ok(answer(&quote(&text), &simple::fix_steps(&tr, fix)))
    };
    let first = |fix| {
        if let Ok(json) = found(&fix) {
            tell_early(json);
        }
    };
    match simple::make_it_work(entry, &cfg, &offer, &clock, &first) {
        Ok(fix) => found(&fix),
        Err((key, detail)) => {
            let message =
                if key == "simple-fix-none" { (key, detail) } else { ("simple-fix-not-possible", String::new()) };
            Ok(answer("null", &simple::no_fix(&tr, &message, &offer.dials(entry, &cfg))))
        }
    }
}

/// The torque-speed curve of a motor's drive (`DriveParams::torque_curve`) as an outline of (speed rad/s, torque N m):
/// the highest torque from the no-load speed backwards to the no-load speed forwards, then the lowest torque back,
/// at the curve's corners and 40 speeds between (a field-weakened curve bends). And the continuous (S1) rating as the
/// app and the motor-s1 verdict have it (`charts::torque_speed`): its line for positive torque, then the one for
/// negative torque back, closed.
pub fn torque_speed_curve(drive: &sim_components::drive::DriveParams) -> (Vec<(f64, f64)>, Vec<(f64, f64)>) {
    let (top, rated) = (drive.no_load_speed, drive.rated_speed);
    let mut speeds: Vec<f64> = (0..=40).map(|i| top * (i as f64 / 20.0 - 1.0)).chain([-rated, 0.0, rated]).collect();
    speeds.sort_by(f64::total_cmp);
    speeds.dedup();
    let high = speeds.iter().map(|&s| (s, drive.torque_curve(s).1));
    let curve = high.chain(speeds.iter().rev().map(|&s| (s, drive.torque_curve(s).0))).collect();
    let [high, low] = sim_components::charts::torque_speed(drive, drive.bus_voltage).s1;
    let s1: Vec<(f64, f64)> = high.iter().chain(low.iter().rev()).chain(high.first()).map(|p| (p[0], p[1])).collect();
    (curve, s1)
}

/// The frequency response from one motor's torque to its speed (kind 5), as `sim-cli sweep` gives it. On a linear
/// motor `amplitude_nm` is a force in N and the gain is in (m/s)/N.
fn sweep(r: &Request) -> Result<String, String> {
    let (entry, tr, cfg) = configured(r)?;
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let motor = r.number("motor", 0.0)?;
    let count = r.number("count", SWEEP_POINTS as f64)?;
    if motor < 0.0 || motor.fract() != 0.0 || !(2.0..=1000.0).contains(&count) {
        return Err(format!("motor={motor} count={count}"));
    }
    let frequencies = log_spaced(r.number("from", 5.0)?, r.number("to", 500.0)?, count as usize);
    let amplitude = r.number("amplitude", default_sweep_amplitude(entry, &cfg).map_err(refused)?)?;
    let points = frequency_sweep(entry, &cfg, motor as usize, &frequencies, amplitude).map_err(refused)?;
    let rows: Vec<String> = points
        .iter()
        .map(|p| format!("[{},{},{}]", number(p.frequency), number(p.gain), number(p.phase_deg)))
        .collect();
    let note = sim_components::analysis::left_out(&frequencies, &points)
        .map_or(String::new(), |hz| tr.tr_arg("sweep-left-out", &hz));
    Ok(format!(
        "{{\"motor\":{motor},\"amplitude_nm\":{},\"points\":[{}],\"note\":{}}}",
        number(amplitude),
        rows.join(","),
        quote(&note)
    ))
}

/// What the fit (kind 6) is given after the request's `---`: the trace, then a mapping file for a vendor export, then a
/// measured sweep, split by lines of `%%%`; an empty part is none.
const FIT_PARTS: &str = "\n%%%\n";

/// Masses and friction fitted to a measured trace (kind 6), as `sim-cli fit` fits them: the trace in the simulator's own
/// columns, or a vendor export through its mapping file (`import`); per axis on a machine whose axes are its motors'
/// (`fit_rigid`), else per joint (`fit_joints`). With the option `stiffness` also the factor on the stiffness at the key
/// `stiffness-key=` (the belts' by default) from the trace's own moves (`fit_move_stiffness`); with a sweep (options
/// `motor=`, `amplitude=` as kind 5) the load's resonance (`fit_sweep`). Rows of quantity, of, config, fitted and
/// standard error, and the advice translated.
fn fit(r: &Request) -> Result<String, String> {
    use sim_components::identify::{
        BELT_STIFFNESS_KEY, fit_joints, fit_move_stiffness, fit_rigid, fit_sweep, parse_sweep,
    };
    let (entry, tr, cfg) = configured(r)?;
    let refused = |e: sim_components::trace::TraceError| tr.tr_arg(e.key, &e.detail);
    let machine = (entry.build)(&cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
    let parts: Vec<&str> = r.extra.split(FIT_PARTS).map(str::trim).collect();
    let part = |i: usize| parts.get(i).copied().filter(|p| !p.is_empty());
    if part(0).is_none() && part(2).is_none() {
        return Err(tr.tr("web-fit-nothing").to_string());
    }
    let (mut rows, mut advice, mut units) = (Vec::new(), Vec::new(), Vec::new());
    let row = |q: &str, of: &str, config: f64, fitted: f64, error: f64| {
        format!("[{},{},{},{},{}]", quote(q), quote(of), number(config), number(fitted), number(error))
    };
    let trace = match part(0) {
        None => None,
        Some(text) => Some(match part(1) {
            Some(map) => {
                use sim_components::import::{Mapping, import};
                let imported = import(text, &Mapping::parse(map).map_err(refused)?).map_err(refused)?;
                let motors = machine.motors().len();
                if motors != 0 && imported.trace.motors.len() != motors {
                    let detail = format!("{} [[motor]] for {motors} motors", imported.trace.motors.len());
                    return Err(tr.tr_arg("error-import-map", &detail));
                }
                advice.extend(imported.notes.iter().map(|(key, detail)| tr.tr_arg(key, detail)));
                imported.trace
            }
            None => sim_components::trace::Trace::parse(text, machine.motors()).map_err(refused)?,
        }),
    };
    if let Some(trace) = &trace {
        if sim_components::trace::per_axis_fit(machine.as_ref()) {
            for (axis, fit) in machine.axes().iter().zip(fit_rigid(entry, &cfg, trace).map_err(refused)?) {
                let Some(fit) = fit else {
                    advice.push(tr.tr_arg("fit-axis-skipped", axis.id));
                    continue;
                };
                for r in fit.rows(axis.id) {
                    rows.push(row(r.quantity, &r.of, r.config.unwrap_or(f64::NAN), r.fitted, r.error));
                    units.push(quote(r.units));
                }
                advice.extend(fit.advice(axis.id).iter().map(|(key, detail)| tr.tr_arg(key, detail)));
            }
        } else {
            match fit_joints(entry, &cfg, trace).map_err(refused)? {
                Some(fit) => {
                    for r in fit.rows() {
                        rows.push(row(r.quantity, &r.of, r.config.unwrap_or(f64::NAN), r.fitted, r.error));
                        units.push(quote(r.units));
                    }
                    advice.extend(fit.advice().iter().map(|(key, detail)| tr.tr_arg(key, detail)));
                }
                None => advice.push(tr.tr("fit-joints-skipped").to_string()),
            }
        }
        if r.flag("stiffness") {
            let key = r.options.iter().find_map(|o| o.strip_prefix("stiffness-key=")).unwrap_or(BELT_STIFFNESS_KEY);
            let fit = fit_move_stiffness(entry, &cfg, trace, key).map_err(refused)?;
            rows.push(row("stiffness_factor", key, 1.0, fit.factor, fit.error));
            rows.push(row("ringing_rms_nm", key, f64::NAN, fit.ringing, f64::NAN));
            rows.push(row("ringing_left_rms_nm", key, f64::NAN, fit.residual, f64::NAN));
            units.extend(["", "", ""].map(quote));
            let (key, detail) = fit.advice();
            advice.push(tr.tr_arg(key, &detail));
        }
    }
    if let Some(text) = part(2) {
        let measured = parse_sweep(text).map_err(refused)?;
        let motor = r.number("motor", 0.0)?;
        if motor < 0.0 || motor.fract() != 0.0 || motor as usize >= machine.motors().len() {
            return Err(format!("motor={motor}"));
        }
        let from_config = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
        let amplitude = r.number("amplitude", default_sweep_amplitude(entry, &cfg).map_err(from_config)?)?;
        let fit = fit_sweep(entry, &cfg, motor as usize, &measured, amplitude)
            .map_err(from_config)?
            .ok_or_else(|| tr.tr("fit-no-resonance").to_string())?;
        let id = machine.motors()[motor as usize].id;
        rows.push(row("resonance_hz", id, fit.config.frequency, fit.fitted.frequency, fit.fitted.frequency_error));
        rows.push(row("resonance_damping", id, fit.config.damping, fit.fitted.damping, f64::NAN));
        units.extend(["Hz", ""].map(quote));
        let (key, detail) = fit.advice();
        advice.push(tr.tr_arg(key, &detail));
    }
    let advice: Vec<String> = advice.iter().map(|a| quote(a)).collect();
    // `units`: the unit of each row's values, in the order of `rows` (empty for a joint value, which has none of its own).
    Ok(format!("{{\"rows\":[{}],\"advice\":[{}],\"units\":[{}]}}", rows.join(","), advice.join(","), units.join(",")))
}

/// The values of the page's form (kind 8): every number of the config but the effect switches and the bounds, with
/// its label (`param-<key>` and `group-<table>`, as the app's parameter panel), and the `[parts]` names with what the
/// catalogue offers for each: the supplies, the motors of the config's supply, the gearboxes that fit its motor, the
/// drives of its supply and the belt axes. Booleans, arrays and the other names are edited in the TOML.
fn form(r: &Request) -> Result<String, String> {
    use sim_components::catalog::{self, PART_KEYS, SUPPLIES};
    let entry = machine(r.id, r.lang)?;
    let tr = translations(r.lang, entry);
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let cfg =
        if r.config.trim().is_empty() { entry.config() } else { load_config(entry, r.config).map_err(refused)? };
    let mut params = Vec::new();
    for (path, value) in cfg.leaves() {
        let Some((table, leaf)) = path.rsplit_once('.') else { continue };
        let skipped = table == "effects" || table == "bounds" || table.starts_with("bounds.");
        if skipped || !(value.is_float() || value.is_integer()) {
            continue;
        }
        params.push(format!(
            "{{\"path\":{},\"group\":{},\"label\":{},\"value\":{}}}",
            quote(&path),
            quote(tr.tr(&format!("group-{}", table.replace('.', "-")))),
            quote(tr.tr(&format!("param-{leaf}"))),
            quote(&value.to_string())
        ));
    }
    let named = |key: &str| cfg.get(&format!("parts.{key}")).ok().and_then(|v| v.as_str()).unwrap_or("").to_string();
    let (supply, motor) = (named("motor_supply"), named("motor"));
    let mut parts = Vec::new();
    for key in PART_KEYS {
        if cfg.get(&format!("parts.{key}")).is_err() && !catalog::has_place(&cfg, key) {
            continue;
        }
        let options: Vec<String> = match key {
            "motor_supply" => SUPPLIES.iter().map(|s| s.to_string()).collect(),
            "motor" => catalog::articles_for(&cfg, &supply).into_iter().map(String::from).collect(),
            "gearbox" if !motor.is_empty() => catalog::gearboxes_for_motor(&motor, ""),
            "drive" => catalog::drives_for(&supply).into_iter().map(|d| d.0.to_string()).collect(),
            "axis" => catalog::axis_names(),
            "beam" => catalog::profiles().iter().map(|p| p.name.to_string()).collect(),
            "belt" => catalog::belt_names(),
            _ => catalog::element_names(key).into_iter().map(String::from).collect(),
        };
        let options: Vec<String> = options.iter().map(|o| quote(o)).collect();
        parts.push(format!(
            "{{\"key\":{},\"value\":{},\"options\":[{}]}}",
            quote(key),
            quote(&named(key)),
            options.join(",")
        ));
    }
    Ok(format!("{{\"params\":[{}],\"parts\":[{}]}}", params.join(","), parts.join(",")))
}

/// The page's changes set in its config (kind 9): each `path = value` line after `---` (TOML syntax; an unknown key or
/// another type refused, as `Config::set_text` refuses them) written over the value's own text, so that the comments
/// and the layout stay. Answers the text, every value that differs from the machine's default config as such a line
/// (what a share link carries), and whether those lines on the default config give this config back (`compact`: a
/// changed array, such as a cycle segment, is not among them, so the link then carries the whole text).
fn apply(r: &Request) -> Result<String, String> {
    let entry = machine(r.id, r.lang)?;
    let tr = translations(r.lang, entry);
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let text = if r.config.trim().is_empty() { entry.default_config } else { r.config };
    let mut cfg = Config::parse(text).map_err(refused)?;
    for line in r.extra.lines().filter(|l| !l.trim().is_empty()) {
        sim_components::set_config_text(entry, &mut cfg, line).map_err(refused)?;
    }
    let text = edited(text, &cfg).map_err(refused)?;
    let default = entry.config();
    let changed: Vec<String> = cfg
        .leaves()
        .into_iter()
        .filter(|(path, value)| default.get(path).ok() != Some(value))
        .map(|(path, value)| format!("{path} = {value}"))
        .collect();
    let mut rebuilt = default;
    let compact = changed.iter().all(|line| rebuilt.set_text(line).is_ok()) && rebuilt == cfg;
    let changed: Vec<String> = changed.iter().map(|c| quote(c)).collect();
    Ok(format!("{{\"config\":{},\"changed\":[{}],\"compact\":{compact}}}", quote(&text), changed.join(",")))
}

/// `text` with every value that `cfg` has changed written in place, so that its comments and layout stay; where that
/// does not give `cfg` back (an array was changed, a value is not where the text has it), `cfg` written plainly.
/// The app saves a config over its file the same way (`sim-app` `saved_text`, a copy of this: see there).
fn edited(text: &str, cfg: &Config) -> Result<String, sim_core::ConfigError> {
    use toml::Value;
    let plain = cfg.to_text()?;
    let (Ok(doc), Ok(old)) = (toml_edit::Document::parse(text), Config::parse(text)) else { return Ok(plain) };
    let mut edits = Vec::new();
    for (path, value) in cfg.leaves() {
        if old.get(&path).is_ok_and(|v| sim_core::config::same_numbers(v, &value)) {
            continue;
        }
        let new = match value {
            Value::Float(x) => toml_edit::Value::from(x),
            Value::Integer(n) => toml_edit::Value::from(n),
            Value::Boolean(on) => toml_edit::Value::from(on),
            Value::String(name) => toml_edit::Value::from(name),
            _ => return Ok(plain),
        };
        let at = |path: &str| path.split('.').try_fold(doc.as_item(), |item, key| item.get(key));
        // The span is the value's own text: the comment behind it stays.
        if let Some(span) = at(&path).and_then(toml_edit::Item::as_value).and_then(toml_edit::Value::span) {
            edits.push((span, new.to_string().trim().to_string()));
            continue;
        }
        // A key the file does not have (a kind of part none was named of): on a line below another value of its table.
        let beside = path.rsplit_once('.').and_then(|(table, key)| {
            let span = at(table)?.as_table()?.iter().find_map(|(_, item)| item.as_value()?.span())?;
            Some((span.end + text[span.end..].find('\n')?, key))
        });
        let Some((end, key)) = beside else { return Ok(plain) };
        edits.push((end..end, format!("\n{key} = {}", new.to_string().trim())));
    }
    edits.sort_by_key(|(span, _)| std::cmp::Reverse(span.start));
    let mut kept = text.to_string();
    for (span, new) in edits {
        kept.replace_range(span, &new);
    }
    Ok(if Config::parse(&kept).is_ok_and(|parsed| parsed.same_as(cfg)) { kept } else { plain })
}

/// The signals of the scopes (kind 10), per motor, by the end of their id `motor.<id>.<signal>`.
pub const SCOPE_SIGNALS: [&str; 6] = ["angle", "speed", "torque", "current", "following_error", "winding_temperature"];
/// The most rows a scope answer has: one a millisecond up to a pass of 30 s.
pub const SCOPE_ROWS: usize = 30_000;

/// Every how many milliseconds a run of `seconds` is kept for the scopes so that `SCOPE_ROWS` are not passed.
pub fn scope_stride(seconds: f64) -> usize {
    ((seconds / 1e-3).round() as usize).div_ceil(SCOPE_ROWS).max(1)
}

/// A path's run (`Command::Trajectory`, from rest) with 0.3 s of rest after its end as the sizing check gives it, every
/// signal once a millisecond, the time counted from the start: the rows `record_cycle` gives for the cycle. A path that
/// runs for more than `SCOPE_ROWS` ms keeps only every n-th of them (n is the second of the answer), n chosen from the
/// path's duration before the run, so that not every millisecond of a long path is held.
fn record_path(
    sim: &mut Sim,
    points: Vec<(f64, Vec<f64>)>,
) -> Result<(Vec<Vec<f64>>, usize), sim_components::CommandError> {
    let end = points.last().map_or(0.0, |p| p.0) + 0.3;
    sim.command(Command::Trajectory(points))?;
    let every = ((1e-3 / sim.dt).round() as u64).max(1);
    let thin = scope_stride(end);
    let (first, start) = (sim.step, sim.time());
    let (mut rows, mut sample, mut ms) = (Vec::new(), Vec::new(), 0usize);
    // A tripped drive never finishes the path.
    while sim.time() - start < end && sim.control.enabled() {
        sim.step();
        if (sim.step - first).is_multiple_of(every) {
            if ms.is_multiple_of(thin) {
                sim.sample(&mut sample);
                sample[0] = (sim.step - first) as f64 * sim.dt;
                rows.push(sample.clone());
            }
            ms += 1;
        }
    }
    if let Some(o) = sim.outside() {
        return Err(sim_components::CommandError { key: o.key() });
    }
    Ok((rows, thin))
}

/// One pass of the configured cycle, once a millisecond, as `sim-cli compare` records it (`record_cycle`: the second
/// pass, the time from its start), or with the option `path` the run of the request's path (`record_path`): per motor
/// its angle, speed, torque, current, following error and winding temperature rise. A longer pass keeps every n-th row,
/// `SCOPE_ROWS` at most. Numbers to 6 significant digits.
fn scopes(r: &Request) -> Result<String, String> {
    let (entry, tr, cfg) = configured(r)?;
    let refused = |e: sim_core::ConfigError| tr.tr_arg(e.key(), e.detail());
    let mut sim = Sim::new(entry, &cfg).map_err(refused)?;
    let signals = sim.signal_infos();
    let motors = sim.machine.motors().to_vec();
    let (rows, thinned) = match planned_path(r, &cfg, &sim, &tr)? {
        Some((points, _)) => record_path(&mut sim, points).map_err(|e| tr.tr(e.key).to_string())?,
        None => (sim_components::analysis::record_cycle(entry, &cfg).map_err(refused)?, 1),
    };
    // A row more or less than the duration says (a path that ran a step over) is still thinned to SCOPE_ROWS.
    let more = rows.len().div_ceil(SCOPE_ROWS).max(1);
    let every = thinned * more;
    let rows: Vec<&Vec<f64>> = rows.iter().step_by(more).collect();
    let column = |id: String| signals.iter().position(|s| s.id == id);
    let series = |c: Option<usize>| -> String {
        let values: Vec<String> = rows.iter().map(|row| c.map_or("null".into(), |c| short(row[c]))).collect();
        format!("[{}]", values.join(","))
    };
    // The label is the first motor's; each unit is listed per motor (a rotary and a linear motor may share a machine).
    let head = SCOPE_SIGNALS.map(|name| {
        let info = motors.first().and_then(|m| column(format!("motor.{}.{name}", m.id))).map(|c| &signals[c]);
        let (key, unit) = info.map_or((name.to_string(), ""), |s| (s.quantity_key.clone(), s.unit.as_str()));
        let units: Vec<String> = motors
            .iter()
            .map(|m| quote(column(format!("motor.{}.{name}", m.id)).map_or("", |c| signals[c].unit.as_str())))
            .collect();
        format!(
            "{{\"id\":{},\"label\":{},\"unit\":{},\"units\":[{}]}}",
            quote(name),
            quote(tr.tr(&key)),
            quote(unit),
            units.join(",")
        )
    });
    let mut json = format!(
        "{{\"step_s\":{},\"time\":{},\"signals\":[{}],\"motors\":[",
        number(1e-3 * every as f64),
        series(Some(0)),
        head.join(",")
    );
    for (k, m) in motors.iter().enumerate() {
        let data = SCOPE_SIGNALS.map(|name| series(column(format!("motor.{}.{name}", m.id))));
        let _ = write!(
            json,
            "{}{{\"id\":{},\"name\":{},\"data\":[{}]}}",
            if k == 0 { "" } else { "," },
            quote(m.id),
            quote(tr.tr(m.key)),
            data.join(",")
        );
    }
    json.push_str("]}");
    Ok(json)
}

/// A number to 6 significant digits, `null` where it is not finite: the scopes' rows, a third the size of `number`'s.
fn short(v: f64) -> String {
    if v.is_finite() { format!("{v:.5e}") } else { "null".into() }
}

/// JSON has no NaN or infinity: those are `null`.
fn number(v: f64) -> String {
    if v.is_finite() { format!("{v:?}") } else { "null".into() }
}

fn quote(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A path of more than 30 s is thinned while it is recorded: of its 31-odd thousand milliseconds every second is
    /// held, so no more than `SCOPE_ROWS` rows ever are, the first row at the first millisecond and the next 2 ms on.
    #[test]
    fn a_long_path_holds_no_more_than_the_scope_rows() {
        // The shipped machine file, so that no machine is named outside its crate.
        let entry = machine("file:single-axis.toml", "en").unwrap();
        let mut cfg = entry.config();
        for e in ["sim.dt_s = 2.5e-4", "drive.current_cycle_s = 2.5e-4", "drive.velocity_cycle_s = 2.5e-4"] {
            cfg.set_text(e).unwrap();
        }
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let pieces = sim_components::path::parse(&"line,0.9\nline,0.1\n".repeat(16)).unwrap();
        let points = sim.plan_path(&pieces, false).unwrap();
        let end = points.last().unwrap().0 + 0.3;
        assert!((30.5..60.0).contains(&end), "{end} s");
        let (rows, thin) = record_path(&mut sim, points).unwrap();
        assert_eq!(thin, 2);
        let ms = (end / 1e-3).round();
        assert!(rows.len() <= SCOPE_ROWS && (rows.len() as f64 - ms / 2.0).abs() <= 2.0, "{} rows", rows.len());
        assert!((rows[0][0] - 1e-3).abs() < 1e-9 && (rows[1][0] - 3e-3).abs() < 1e-9, "{} {}", rows[0][0], rows[1][0]);
    }
}
