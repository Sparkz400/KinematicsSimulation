//! Programs read into path pieces (`path::Piece`) for the path planner: a subset of G-code (DIN 66025 / ISO 6983), robot
//! moves as CSV, subsets of KUKA KRL and ABB RAPID, and drawings (`dxf`). `read` picks the reader by the file's extension.
//! `program.frame_origin_m` and `program.frame_turn_rad` say where the workpiece lies (`frame`), in whose coordinates the
//! file is then read; what a program itself says of its frame (G54, `$BASE`, `\WObj`) is not read, and `notes` says so.
//!
//! G-code (`.nc`, `.ngc`, `.gcode`, `.g`, `.cnc`, `.tap`), one block per line:
//! - G0 rapid, G1 line, G2 clockwise and G3 counterclockwise arc (seen from the plus side of the plane's normal),
//!   centre by I, J, K (from the start, always incremental) or radius R (negative: the longer of the two arcs);
//! - G17 (XY plane), G18 (ZX), G19 (YZ); G20 inch, G21 mm (the default); G90 absolute (the default), G91 incremental;
//! - F the feed per minute, needed before the first G1, G2 or G3: the speed along the path, in length units for a block
//!   with a linear axis and in degrees for a block that moves only rotary axes (A, B, C); where both move, the linear
//!   axes' distance at F sets the time and the rotary axes follow in it. This is Siemens SINUMERIK's reading with its
//!   default FGROUP (the geometry axes; a rotary axis in a mixed block is synchronised and has no F of its own;
//!   Fanuc's, which counts degrees like mm in a mixed block, is not taken: no primary source). G2 or G3 with I, J, K and
//!   no end is a full circle. F is modal and caps each piece at its own block's feed (`path::plan_feeds`, `Run::caps`):
//!   the moves between two G0 are one run planned as one path, with no stop where the feed changes (a corner still
//!   stops it, as it does without a feed); G0 runs at the axes' limits;
//! - X, Y, Z (and A, B, C in degrees) move the axes of the same name (ids x, y, z, a, b, c); the start is where the
//!   machine stands, an axis a block does not name stays;
//! - G4 P<seconds> a dwell: the path stops at the end of the move before, stands P seconds (0 to `MAX_DWELL_S`) and goes
//!   on (RS-274NGC's G4, as LinuxCNC reads it, but alone in its block; Siemens' G4 F and Fanuc's P in milliseconds are
//!   not read). G61 exact path (corner tolerance 0 from here on: corners are stopped at, lines in one direction are
//!   not), G64 (the config's `profile.corner_tolerance_m`, where LinuxCNC's G64 keeps the best speed at any deviation)
//!   and G64 P<length> (that tolerance in the program's unit, G20/G21 apply; P0 is G64 alone, as in LinuxCNC). P bounds
//!   the curve's distance from the two lines, where LinuxCNC's bounds it from the programmed corner: at a right angle the
//!   curve passes up to sqrt(2) P from the corner. G61.1 and G64 Q are not read; Siemens' G64 takes no P. The mode that
//!   governs a corner is the one in force for the block after it; a change of mode, like a dwell, ends the run, so the
//!   corner at the change is stopped at (`Run::corner`, `Run::dwell_s`);
//! - a G2 or G3 that also names the plane's third axis is a helix, which moves that axis evenly with the turn; P n (a whole
//!   number) adds n - 1 full circles; F is the speed along the helix;
//! - drilling cycles along the plane's third axis (Z in G17), as LinuxCNC has them: G81 (feed to the depth, rapid out), G82
//!   (with P seconds at the bottom), G83 (in pecks of Q, out to R after each) and G73 (in pecks of Q, backing off
//!   0.254 mm). X, Y, Z, R, Q and P keep their value from block to block, L repeats, each block that names an axis drills;
//!   G98 (the default) goes back to where the axis stood before the first cycle, G99 to R; G91 counts R from there and Z
//!   from R. G80 or another motion ends the cycle, and after G80 a motion has to be named again;
//! - taken and without effect: N, O, S, T words, M1, M3 to M9, M19, M48, M49, G40, G49, G54, G94; comments in ( ) and after
//!   ;; % lines; M2 and M30 end the program. Every other word or G code is refused with its line (M0 waits for the operator,
//!   M98 calls), and so is a word its block has no use for (R, I, J, K, P, Q, L), an arc on whose way A, B or C turns, whose
//!   start and end lie at different distances from its centre, or a word for an axis the machine does not have.
//!
//! Robot moves as CSV (any other extension, when a line starts with Move): `MoveL,x,y,z` and `MoveJ,x,y,z` straight to
//! the pose, `MoveC,via...,end...` on the circle through the via point to the end; one value per axis in the machine's
//! units (m, rad), as a path file has them; at the axes' limits.
//!
//! KRL (`.src`): `PTP {X 100, Y 0, Z 500}`, `LIN {...}`, `CIRC {aux}, {end}` with mm and degrees, components left out
//! kept from the point before (for a CIRC too, the auxiliary point's are not used: KUKA System Software 8.3, section
//! 11.5.3); A, B, C, S, T, E1... move axes of those names where the machine has them and are left out
//! otherwise. Where the machine's axes are x, y, z and a rotation vector rx, ry, rz (an arm in tool space), A, B, C are
//! the orientation (R = Rz(A) Ry(B) Rx(C), KUKA's) and set rx, ry, rz. Points declared in the file (`DECL E6POS P1={X 100,
//! ...}`, also POS and FRAME, in the program or a data list) or assigned are read by their name. `$VEL.CP = v` (m/s), also
//! as `$VEL = {CP v, ...}`, `BAS(#VEL_CP, v)` or `BAS(#CP_PARAMS, v)`, is the speed along the path of the LIN and CIRC moves
//! after it; a PTP runs at the axes' limits. `WAIT SEC t` stops the path for t seconds.
//!
//! RAPID (`.mod`, `.prg`): `MoveL`, `MoveJ` and `MoveC` to robtargets given in place (`[[x, y, z], [q1, q2, q3, q4],
//! ...]`) or declared (`CONST robtarget p10 := [[...]];`), positions in mm; where the machine has rx, ry, rz the
//! orientation quaternion (q1 the scalar part) sets them. The speed: `v100` (the predefined speeddata, mm/s), `vmax`
//! (the axes' limits), a speeddata given in place (`[150, 500, 5000, 1000]`, its TCP speed in mm/s) or declared (`CONST
//! speeddata vfast := [...];`) or `\\V:=200` (mm/s); the zone is left out. `WaitTime t` stops the path for t seconds,
//! `WaitRob` for none. A PTP or MoveJ is a straight line in the machine's axes, as a MoveL, at the move's speed along it.
//!
//! In both a `FOR` between whole numbers is written out (`PROGRAM_MOST` statements at most). The program is the first DEF, or
//! the PROC `main` (else the only one). What changes neither path nor time passes: declarations, outputs, messages, counters
//! (`KRL_HARMLESS`, `KRL_VARIABLES`, `RAPID_HARMLESS`), and so do the accelerations and axis speeds in whose place the
//! config's stand (`KRL_SETTINGS`, `RAPID_SETTINGS`), which `notes` names. Everything else is refused with its line: branches
//! and other loops, jumps, calls, waits for a signal, a move to a point the file does not give, other move instructions
//! (PTP_REL, SPLINE, MoveAbsJ).
//!
//! A robot's speed (KRL's `$VEL.CP`, RAPID's TCP speed) is the tool centre's, the position alone, and the reorientation
//! is limited by its own: `program.orientation_speed_rad_s` (default 500 degrees per second, the default of RAPID's
//! `v_ori`), on a machine whose tool space has rx, ry, rz. A move takes the longer of the tool centre's distance over
//! its speed and the angle between the two orientations over that rate, so a move that only reorients runs at the
//! rate; the planner's cap along the path (whose length counts the rotation vector's radians with the metres) is the
//! path's length over that time. A move with no speed (PTP, MoveJ, `vmax`) stays at the axes' limits. G-code keeps its
//! feed rule above.

use crate::dxf::Drawing;
use crate::frame::Frame;
use crate::path::Piece;
use sim_core::AxisInfo;

/// Moves planned as one path with no stop between them: the pieces, and the speed along the path each is capped at (axis
/// units per second, over all axes, as `path::plan_feeds` takes it): `caps`, one per piece. `feed` is the highest of them,
/// `None` where the run is at the axes' limits (and `caps` is empty).
#[derive(Debug, Clone, PartialEq)]
pub struct Run {
    pub feed: Option<f64>,
    pub caps: Vec<f64>,
    pub pieces: Vec<Piece>,
    /// The corner tolerance (m) of the G61 or G64 P in force for the run, `None` for the config's
    /// (`profile.corner_tolerance_m`).
    pub corner: Option<f64>,
    /// A run with no pieces is a dwell (G4): the path stands this long (s) where the run before ended.
    pub dwell_s: f64,
}

impl Run {
    /// The cap of each piece, `None` where the run is at the axes' limits; a run built with a feed and no caps has it for all.
    pub fn caps(&self) -> Option<Vec<f64>> {
        self.feed
            .map(|f| if self.caps.len() == self.pieces.len() { self.caps.clone() } else { vec![f; self.pieces.len()] })
    }
}

/// The pieces of a program that plans as a path file does (`Sim::plan_path`): one run at the axes' limits in the config's
/// corner tolerance. `None` for one to plan run by run (`Sim::plan_program`): with a feed, more runs, or a G61 or G64 P
/// whose corner tolerance only `plan_program` takes.
pub fn as_path(runs: &[Run]) -> Option<&[Piece]> {
    match runs {
        [run] if run.feed.is_none() && run.corner.is_none() => Some(&run.pieces),
        _ => None,
    }
}

/// The longest dwell (s) a G4 takes: the plan has a pose per profile cycle for it. This simulator's limit.
pub const MAX_DWELL_S: f64 = 3600.0;

/// A line of a program that cannot be read: its number (from 1), a translation key and the word or detail.
#[derive(Debug, Clone, PartialEq)]
pub struct ProgramError {
    pub line: usize,
    pub key: &'static str,
    pub detail: String,
}

type Result<T, E = ProgramError> = std::result::Result<T, E>;

fn fail<T>(line: usize, key: &'static str, detail: impl Into<String>) -> Result<T> {
    Err(ProgramError { line, key, detail: detail.into() })
}

/// The program in `text`, read by the file's extension (see the module): G-code, KRL, RAPID, robot moves as CSV, else a
/// path file (`path::parse`, one run at the axes' limits). Planned from `start`, on a machine with `axes`.
pub fn read(file_name: &str, text: &str, axes: &[AxisInfo], start: &[f64]) -> Result<Vec<Run>> {
    read_with(file_name, text, axes, start, &Reading::default())
}

/// What a config says of how its programs are read (`[program]`).
#[derive(Debug, Clone, PartialEq)]
pub struct Reading {
    /// How fast a robot program turns the tool, rad/s (`program.orientation_speed_rad_s`), `ORIENTATION_SPEED` without the
    /// key.
    pub orientation_speed: f64,
    /// Where the workpiece lies; `None`: programs are written in the machine's coordinates.
    pub frame: Option<Frame>,
    pub drawing: Drawing,
    /// The config has a process force that is on: it acts along moves at a feed (`process`), so `notes` names a path of none.
    pub process_force: bool,
}

impl Default for Reading {
    fn default() -> Self {
        Self { orientation_speed: ORIENTATION_SPEED, frame: None, drawing: Drawing::default(), process_force: false }
    }
}

impl Reading {
    pub fn of(cfg: &sim_core::Config) -> std::result::Result<Self, sim_core::ConfigError> {
        let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
        let forces = cfg.get("process").ok().and_then(|p| p.as_table());
        let acts = forces.is_some_and(|t| {
            t.iter().any(|(k, v)| k.starts_with("force_") && k.ends_with("_n") && number(v).is_some_and(|f| f != 0.0))
        });
        Ok(Self {
            orientation_speed: orientation_speed_of(cfg)?,
            frame: Frame::of(cfg)?,
            drawing: Drawing::of(cfg)?,
            process_force: acts && cfg.bool("effects.process_force").unwrap_or(false),
        })
    }
}

/// Whether a file of no known extension has robot moves, each with its speed, and not a path's pieces, which have none.
fn robot_moves(text: &str) -> bool {
    text.lines().any(|l| l.trim().to_ascii_lowercase().starts_with("move"))
}

fn extension(file_name: &str) -> String {
    file_name.rsplit_once('.').map_or("", |(_, e)| e).to_ascii_lowercase()
}

/// What to say beside a program's path: a translation key and its detail.
pub type Note = (&'static str, String);

/// What is worth knowing about a program that reads: a frame it names that nothing gives the values of, a process force that
/// acts nowhere as no move of a path file has a feed, and what a drawing has beside its closed contours.
pub fn notes(file_name: &str, text: &str, reading: &Reading) -> Vec<Note> {
    let named = |line: &str| -> Option<&'static str> {
        let line = line.to_ascii_uppercase();
        match extension(file_name).as_str() {
            "nc" | "ngc" | "gcode" | "g" | "cnc" | "tap" => {
                let code = line.split(['(', ';']).next().unwrap_or("").replace(' ', "");
                let after = code.split_once("G54")?.1;
                (!after.starts_with(|c: char| c.is_ascii_digit() || c == '.')).then_some("G54")
            }
            "src" => line.split(';').next().filter(|l| l.contains("$BASE") || l.contains("BAS(#BASE")).map(|_| "$BASE"),
            "mod" | "prg" => {
                let code = line.split('!').next()?;
                let object = code.split_once("\\WOBJ:=")?.1.trim_start();
                (!object.starts_with("WOBJ0")).then_some("\\WObj")
            }
            _ => None,
        }
    };
    let mut out = Vec::new();
    if reading.frame.is_none()
        && let Some((n, name)) = text.lines().enumerate().find_map(|(n, l)| Some((n, named(l)?)))
    {
        out.push(("program-note-frame", format!("{name} ({})", n + 1)));
    }
    let settings: Vec<String> = text
        .lines()
        .enumerate()
        .filter_map(|(n, l)| {
            let line = l.trim_start().to_ascii_uppercase();
            let name: String =
                line.chars().take_while(|c| !c.is_whitespace() && !matches!(c, '=' | ';' | ',')).collect();
            let found = match extension(file_name).as_str() {
                "src" => KRL_SETTINGS.iter().any(|s| name.starts_with(s)),
                "mod" | "prg" => RAPID_SETTINGS.contains(&name.as_str()),
                _ => false,
            };
            // RAPID gives the approximation as a zone in the move itself.
            let zone = |w: &&str| w.strip_prefix('Z').is_some_and(|r| r != "0" && r.parse::<u32>().is_ok());
            let zone = matches!(name.as_str(), "MOVEL" | "MOVEJ" | "MOVEC")
                .then(|| line.split([',', ' ', ';']).find(zone))
                .filter(|_| matches!(extension(file_name).as_str(), "mod" | "prg"))
                .flatten();
            found.then_some(name.as_str()).or(zone).map(|name| format!("{name} ({})", n + 1))
        })
        .collect();
    if !settings.is_empty() {
        let more = if settings.len() > 5 { " ..." } else { "" };
        out.push(("program-note-settings", format!("{}{more}", settings[..settings.len().min(5)].join(", "))));
    }
    let fed = match extension(file_name).as_str() {
        "dxf" => reading.drawing.speed.is_some(),
        "nc" | "ngc" | "gcode" | "g" | "cnc" | "tap" | "src" | "mod" | "prg" => true,
        _ => robot_moves(text),
    };
    if reading.process_force && !fed {
        out.push(("program-note-force", String::new()));
    }
    if extension(file_name) == "dxf"
        && let Ok(found) = crate::dxf::found(text, &reading.drawing)
    {
        out.push(("program-note-contours", found.contours.to_string()));
        if !found.open.is_empty() {
            let end = |p: [f64; 2]| format!("{:.3}, {:.3}", p[0] * 1e3, p[1] * 1e3);
            let ends: Vec<String> = found.open.iter().map(|[a, b]| format!("({}) / ({})", end(*a), end(*b))).collect();
            // The first few say where to look.
            let more = if ends.len() > 5 { " ..." } else { "" };
            out.push(("program-note-open", format!("{}: {}{more}", ends.len(), ends[..ends.len().min(5)].join("; "))));
        }
        if !found.skipped.is_empty() {
            let kinds: Vec<String> = found.skipped.iter().map(|(kind, n)| format!("{n} {kind}")).collect();
            out.push(("program-note-skipped", kinds.join(", ")));
        }
    }
    out
}

/// `read` as the config says (`Reading`).
pub fn read_with(file_name: &str, text: &str, axes: &[AxisInfo], start: &[f64], reading: &Reading) -> Result<Vec<Run>> {
    let Some(frame) = &reading.frame else { return read_from(file_name, text, axes, start, reading) };
    let start = frame.start(axes, start)?;
    let mut runs = read_from(file_name, text, axes, &start, reading)?;
    frame.place(axes, &start, &mut runs);
    Ok(runs)
}

fn read_from(file_name: &str, text: &str, axes: &[AxisInfo], start: &[f64], reading: &Reading) -> Result<Vec<Run>> {
    let orientation_speed = reading.orientation_speed;
    match extension(file_name).as_str() {
        "dxf" => {
            // The drawing lies at 0 of its frame, without one where the machine stands.
            let z = axes.get(2).filter(|a| a.id == "z").and(start.get(2)).copied();
            crate::dxf::read(text, start, z.map(|z| if reading.frame.is_some() { 0.0 } else { z }), &reading.drawing)
        }
        "nc" | "ngc" | "gcode" | "g" | "cnc" | "tap" => gcode(text, axes, start),
        "src" => krl_with(text, axes, start, orientation_speed),
        "mod" | "prg" => rapid_with(text, axes, start, orientation_speed),
        _ if robot_moves(text) => robot_csv(text, axes, start),
        _ => crate::path::parse(text)
            .map(|pieces| vec![Run { feed: None, caps: Vec::new(), pieces, corner: None, dwell_s: 0.0 }])
            // The first line that reads so is the one `parse` stopped at.
            .map_err(|line| ProgramError {
                line: text.lines().position(|l| l.trim() == line).map_or(0, |n| n + 1),
                key: "program-error-word",
                detail: line,
            }),
    }
}

/// The index of the axis a program letter names (X: id "x"), if the machine has it.
fn axis_of(axes: &[AxisInfo], letter: char) -> Option<usize> {
    axes.iter().position(|a| a.id.len() == 1 && a.id.eq_ignore_ascii_case(&letter.to_string()))
}

/// Whether the arc whose plane is spanned by axes `a` then `b` (a to the right, b up, seen from the plus side of the
/// normal a x b) is clockwise as `path` reads it: on two axes seen with the first to the right and the second up, on
/// three from +z, for the x-z plane from -y, for the y-z plane from +x (by position: the first axis is x). `turning` is
/// -1 for clockwise seen from a x b, +1 for counterclockwise.
fn path_clockwise(a: usize, b: usize, turning: f64) -> bool {
    // a x b = sign e_k; the path's viewing normal is +e_2, -e_1 or +e_0 for k = 2, 1, 0 (two axes: k = 2).
    let cyclic = matches!((a, b), (0, 1) | (1, 2) | (2, 0));
    let k = 3 - a - b;
    let viewed = if k == 1 { -1.0 } else { 1.0 };
    turning * if cyclic { 1.0 } else { -1.0 } * viewed < 0.0
}

fn cross(u: [f64; 3], v: [f64; 3]) -> [f64; 3] {
    [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
}

/// The arc from `from` through `via` to `to` (two or three axes, by position): its centre and whether `path` reads it
/// clockwise. `None` where the three points are on one line or so far out that the centre overflows.
fn arc_through(from: &[f64], via: &[f64], to: &[f64]) -> Option<(Vec<f64>, bool)> {
    let n = from.len();
    if !(2..=3).contains(&n) {
        return None;
    }
    let p = |x: &[f64]| [x[0], x[1], if n == 3 { x[2] } else { 0.0 }];
    let (s, v, e) = (p(from), p(via), p(to));
    let (u, w) = ([v[0] - s[0], v[1] - s[1], v[2] - s[2]], [e[0] - s[0], e[1] - s[1], e[2] - s[2]]);
    let normal = cross(u, w);
    let nn = normal.iter().map(|x| x * x).sum::<f64>();
    let scale = u.iter().chain(&w).map(|x| x * x).sum::<f64>();
    if nn <= 1e-18 * scale * scale {
        return None;
    }
    // Circumcentre: s + ((|u|^2 w - |w|^2 u) x n) / (2 |n|^2).
    let (uu, ww) = (u.iter().map(|x| x * x).sum::<f64>(), w.iter().map(|x| x * x).sum::<f64>());
    let m = cross([uu * w[0] - ww * u[0], uu * w[1] - ww * u[1], uu * w[2] - ww * u[2]], normal);
    let centre: Vec<f64> = (0..n).map(|i| s[i] + m[i] / (2.0 * nn)).collect();
    // Points near f64's range overflow the squares above: no centre to compute with.
    if !centre.iter().all(|c| c.is_finite()) {
        return None;
    }
    // The travel turns about `normal`; the path's viewing normal is +z, else -y, else +x.
    let viewing = if normal[2].abs() > 1e-12 * nn.sqrt() {
        [0.0, 0.0, 1.0]
    } else if normal[1].abs() > 1e-12 * nn.sqrt() {
        [0.0, -1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let along: f64 = normal.iter().zip(viewing).map(|(a, b)| a * b).sum();
    Some((centre, along < 0.0))
}

/// Adds `piece` to the last run where that moves at `feed`, else to a new run.
fn push(runs: &mut Vec<Run>, feed: Option<f64>, piece: Piece) {
    push_by(runs, feed, piece, false);
}

/// `push`; with `joined` a piece with a feed also joins a run at another feed, keeping its own cap (G-code: the feed is
/// modal and changes between blocks without a stop).
fn push_by(runs: &mut Vec<Run>, feed: Option<f64>, piece: Piece, joined: bool) {
    match runs.last_mut() {
        Some(run)
            if !run.pieces.is_empty() && (run.feed == feed || (joined && run.feed.is_some() && feed.is_some())) =>
        {
            run.pieces.push(piece);
            if let Some(f) = feed {
                run.caps.push(f);
                run.feed = run.feed.map(|g| g.max(f));
            }
        }
        _ => runs.push(Run { feed, caps: feed.into_iter().collect(), pieces: vec![piece], corner: None, dwell_s: 0.0 }),
    }
}

/// The most pieces, or statements of the loops written out, that a program is read into. This simulator's limit.
const PROGRAM_MOST: usize = 100_000;

/// How far G73 backs off and G83 stays above the bottom before the next peck (m): LinuxCNC's 0.010 inch.
const PECK_CLEARANCE: f64 = 0.254e-3;

/// The runs of a G-code program as they are read.
#[derive(Default)]
struct Moves {
    runs: Vec<Run>,
    count: usize,
    /// G61 (exact stop: tolerance 0) and G64 (the config's, or its P) as the modal corner tolerance.
    corner: Option<f64>,
    /// The next move starts a new run: after a change of `corner` or a dwell.
    split: bool,
}

impl Moves {
    fn add(&mut self, line: usize, rate: Option<f64>, piece: Piece) -> Result<()> {
        self.counted(line)?;
        if std::mem::take(&mut self.split) {
            let caps = rate.into_iter().collect();
            self.runs.push(Run { feed: rate, caps, pieces: vec![piece], corner: self.corner, dwell_s: 0.0 });
        } else {
            push_by(&mut self.runs, rate, piece, true);
            if let Some(run) = self.runs.last_mut() {
                run.corner = self.corner;
            }
        }
        Ok(())
    }

    fn dwell(&mut self, line: usize, seconds: f64) -> Result<()> {
        self.counted(line)?;
        stand(&mut self.runs, self.corner, seconds);
        self.split = true;
        Ok(())
    }

    /// One move or dwell more, at most `PROGRAM_MOST` of them.
    fn counted(&mut self, line: usize) -> Result<()> {
        self.count += 1;
        if self.count > PROGRAM_MOST {
            return fail(line, "program-error-size", PROGRAM_MOST.to_string());
        }
        Ok(())
    }
}

/// Adds a dwell: the path stops, stands `seconds` and goes on.
fn stand(runs: &mut Vec<Run>, corner: Option<f64>, seconds: f64) {
    runs.push(Run { feed: None, caps: Vec::new(), pieces: Vec::new(), corner, dwell_s: seconds });
}

/// A drilling cycle in force: its words keep their value until the program gives another.
#[derive(Clone, Copy)]
struct Drilling {
    code: u32,
    plane: u32,
    /// Where the drilling axis stood before the first of the cycles in a row: G98 goes back there.
    initial: f64,
    /// R and the depth as programmed (m), the peck Q (m) and the dwell P (s).
    retract: Option<f64>,
    depth: Option<f64>,
    peck: Option<f64>,
    dwell: Option<f64>,
}

/// G-code (see the module).
pub fn gcode(text: &str, axes: &[AxisInfo], start: &[f64]) -> Result<Vec<Run>> {
    let mut pos = start.to_vec();
    let (mut absolute, mut inch, mut plane, mut motion, mut feed) = (true, false, 17, None::<u32>, None::<(f64, f64)>);
    let (mut to_initial, mut drilling) = (true, None::<Drilling>);
    let mut moves = Moves::default();
    for (n, raw) in text.lines().enumerate() {
        let line = n + 1;
        // Comments in brackets and after a semicolon.
        let mut clean = String::new();
        let mut depth = 0;
        for c in raw.chars() {
            match c {
                '(' => depth += 1,
                ')' if depth > 0 => depth -= 1,
                ';' if depth == 0 => break,
                c if depth == 0 && !c.is_whitespace() => clean.push(c.to_ascii_uppercase()),
                _ => {}
            }
        }
        if clean.is_empty() || clean.starts_with('%') {
            continue;
        }
        // Words: a letter and a number.
        let mut words: Vec<(char, f64, &str)> = Vec::new();
        let mut rest = clean.as_str();
        while let Some(letter) = rest.chars().next() {
            let after = letter.len_utf8();
            let end = rest[after..].find(|c: char| c.is_ascii_alphabetic()).map_or(rest.len(), |i| i + after);
            let (word, number) = (&rest[..end], &rest[after..end]);
            match number.parse::<f64>() {
                Ok(v) if letter.is_ascii_alphabetic() && v.is_finite() => words.push((letter, v, word)),
                _ => return fail(line, "program-error-word", word),
            }
            rest = &rest[end..];
        }
        let (mut moving, mut ends) = (false, false);
        let (mut target, mut centre_offset, mut radius) = (pos.clone(), [None::<f64>; 3], None::<f64>);
        let (mut dwell, mut mode, mut p) = (false, None::<Option<f64>>, None::<(f64, &str)>);
        let (mut peck, mut repeats) = (None::<(f64, &str)>, None::<(f64, &str)>);
        // Modal words first: units and distances apply to the whole block.
        let mut own_motion = None::<u32>;
        for &(letter, v, word) in &words {
            if letter == 'G' {
                match v {
                    4.0 => dwell = true,
                    61.0 => mode = Some(Some(0.0)),
                    64.0 => mode = Some(None),
                    20.0 => inch = true,
                    21.0 => inch = false,
                    90.0 => absolute = true,
                    91.0 => absolute = false,
                    98.0 => to_initial = true,
                    99.0 => to_initial = false,
                    17.0 | 18.0 | 19.0 => plane = v as u32,
                    // Two motions in one block contradict each other.
                    0.0 | 1.0 | 2.0 | 3.0 | 73.0 | 81.0 | 82.0 | 83.0 if own_motion.is_none() => {
                        own_motion = Some(v as u32);
                    }
                    // G80 ends a drilling cycle; a motion in its block stands.
                    80.0 => motion = None,
                    40.0 | 49.0 | 54.0 | 94.0 => {}
                    _ => return fail(line, "program-error-word", word),
                }
            }
        }
        motion = own_motion.or(motion);
        let cycle = motion.filter(|m| *m > 3);
        let length = if inch { 0.0254 } else { 0.001 };
        for &(letter, v, word) in &words {
            match letter {
                'G' | 'N' | 'O' | 'S' | 'T' => {}
                // Program ends and optional stop, spindle, tool change, coolant, clamp and unclamp, override switches. M0 waits for the
                // operator, M98 calls, others are the machine builder's.
                'M' if [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 19.0, 30.0, 48.0, 49.0]
                    .contains(&v) =>
                {
                    ends |= v == 2.0 || v == 30.0;
                }
                'M' => return fail(line, "program-error-flow", word),
                // The feed as per second: length units, and degrees as radians for a block that only turns rotary axes.
                'F' if v > 0.0 => feed = Some((v * length / 60.0, v.to_radians() / 60.0)),
                'X' | 'Y' | 'Z' | 'A' | 'B' | 'C' => {
                    let Some(i) = axis_of(axes, letter) else { return fail(line, "program-error-axis", word) };
                    let scale = if axes[i].unit == "rad" { std::f64::consts::PI / 180.0 } else { length };
                    target[i] = if absolute { v * scale } else { target[i] + v * scale };
                    moving = true;
                }
                'I' | 'J' | 'K' if matches!(motion, Some(2 | 3)) => {
                    centre_offset[(letter as u8 - b'I') as usize] = Some(v * length);
                }
                'R' if motion.is_some_and(|m| m > 1) => radius = Some(v * length),
                'Q' if matches!(motion, Some(73 | 83)) => peck = Some((v * length, word)),
                'L' if cycle.is_some() => repeats = Some((v, word)),
                'P' => p = Some((v, word)),
                _ => return fail(line, "program-error-word", word),
            }
        }
        // A full circle (G2/G3 with I, J, K and no end) moves too.
        moving |= centre_offset.iter().any(Option::is_some);
        // P is the dwell's seconds (G4), the corner tolerance in the program's length unit (G64), an arc's turns or the
        // dwell at a hole's bottom (G82): RS-274NGC's (LinuxCNC); neither Siemens' G4 F nor Fanuc's G4 P in milliseconds
        // is read.
        let g64 = words.iter().any(|&(letter, v, _)| letter == 'G' && v == 64.0);
        let of_motion = !dwell && !g64 && moving && matches!(motion, Some(2 | 3 | 82));
        match p {
            None if dwell => return fail(line, "program-error-p", clean),
            Some(_) if of_motion => {}
            Some((_, word)) if !dwell && !g64 => return fail(line, "program-error-word", word),
            Some(_) if dwell && (g64 || moving) => return fail(line, "program-error-p", clean),
            // LinuxCNC: G64 P0 is G64 alone.
            Some((v, _)) if g64 && v >= 0.0 => mode = Some((v > 0.0).then_some(v * length)),
            Some((v, _)) if dwell && (0.0..=MAX_DWELL_S).contains(&v) => {}
            Some(_) => return fail(line, "program-error-p", clean),
            None => {}
        }
        // The mode in force for the block's moves: a corner is governed by the mode of the block that follows it. A change
        // starts a new run, so the corner at the change is stopped at (a path planned as one has one tolerance);
        // LinuxCNC's G-code reference does not say what governs that corner.
        if let Some(m) = mode.filter(|m| *m != moves.corner) {
            (moves.corner, moves.split) = (m, true);
        }
        if let (true, Some((seconds, _))) = (dwell, p) {
            moves.dwell(line, seconds)?;
        }
        // Another motion, plane or G80 ends the cycle and what its words were.
        drilling = drilling.filter(|d| cycle == Some(d.code) && d.plane == plane);
        let stated = radius.is_some() || peck.is_some() || repeats.is_some() || own_motion.is_some_and(|m| m > 3);
        if let Some(code) = cycle.filter(|_| moving || stated) {
            // LinuxCNC: a block of a cycle names an axis.
            if !moving {
                return fail(line, "program-error-cycle", clean);
            }
            let letter = drill_letter(plane);
            let Some(i) = axis_of(axes, letter) else {
                return fail(line, "program-error-axis", format!("G{plane}"));
            };
            let mut d = drilling.unwrap_or(Drilling {
                code,
                plane,
                initial: pos[i],
                retract: None,
                depth: None,
                peck: None,
                dwell: None,
            });
            d.retract = radius.or(d.retract);
            d.depth = words.iter().rev().find(|w| w.0 == letter).map(|w| w.1 * length).or(d.depth);
            d.peck = peck.map(|q| q.0).or(d.peck);
            d.dwell = p.filter(|_| of_motion).map(|p| p.0).or(d.dwell);
            drilling = Some(d);
            let repeats = repeats.map_or(1.0, |l| l.0);
            let rate = feed.ok_or_else(|| ProgramError { line, key: "program-error-feed", detail: clean.clone() })?.0;
            let turns = (0..axes.len()).any(|k| axes[k].unit == "rad" && target[k] != pos[k]);
            if turns || repeats < 1.0 || repeats.fract() != 0.0 {
                return fail(line, "program-error-cycle", clean);
            }
            drill(&mut moves, line, &clean, &d, i, &mut pos, &target, (absolute, to_initial, repeats, rate))?;
        } else if moving {
            let Some(kind) = motion else { return fail(line, "program-error-motion", clean) };
            let rate = if kind == 0 {
                None
            } else {
                let (linear, rotary) =
                    feed.ok_or_else(|| ProgramError { line, key: "program-error-feed", detail: clean.clone() })?;
                Some(path_feed(axes, &pos, &target, linear, rotary))
            };
            if kind < 2 {
                moves.add(line, rate, Piece::Line(target.clone()))?;
            } else {
                let turns = p.filter(|_| of_motion).map_or(1.0, |p| p.0);
                for piece in arc_block(line, axes, &pos, &target, plane, kind == 2, centre_offset, radius, turns)? {
                    moves.add(line, rate, piece)?;
                }
            }
            pos = target;
        }
        if ends {
            break;
        }
    }
    Ok(moves.runs)
}

/// The axis a drilling cycle feeds in the plane G17, G18 or G19: the plane's normal.
fn drill_letter(plane: u32) -> char {
    match plane {
        17 => 'Z',
        18 => 'Y',
        _ => 'X',
    }
}

/// The moves of one block of a drilling cycle as LinuxCNC's G-code reference has them: from below R first up to R; then for
/// each repeat a rapid across to the hole and along the drilling axis `i` to R, the cycle's own feeds, and a rapid back to
/// R (G99, or an initial level below R) or the initial level (G98). `modes`: absolute (G90), G98, the repeats, the feed.
#[allow(clippy::too_many_arguments)]
fn drill(
    moves: &mut Moves,
    line: usize,
    block: &str,
    d: &Drilling,
    i: usize,
    pos: &mut Vec<f64>,
    target: &[f64],
    (absolute, to_initial, repeats, rate): (bool, bool, f64, f64),
) -> Result<()> {
    let start = pos[i];
    let bad = |detail: &str| fail(line, "program-error-cycle", detail);
    let (Some(r), Some(z)) = (d.retract, d.depth) else { return bad(block) };
    // G91: R from where the axis stands, the depth from R.
    let r = if absolute { r } else { pos[i] + r };
    let bottom = if absolute { z } else { r + z };
    let clear = if to_initial { d.initial.max(r) } else { r };
    let peck = match (d.code, d.peck) {
        (73 | 83, Some(q)) if q > 0.0 => q,
        (73 | 83, _) => return bad(block),
        _ => f64::INFINITY,
    };
    let dwell = match (d.code, d.dwell) {
        (82, Some(s)) if (0.0..=MAX_DWELL_S).contains(&s) => Some(s),
        (82, _) => return fail(line, "program-error-p", block),
        _ => None,
    };
    if bottom > r {
        return bad(block);
    }
    // Before any of them is written out.
    if repeats * (1.0 + (r - bottom) / peck) > PROGRAM_MOST as f64 {
        return fail(line, "program-error-size", PROGRAM_MOST.to_string());
    }
    let by: Vec<f64> = target.iter().zip(pos.iter()).map(|(t, p)| if absolute { 0.0 } else { t - p }).collect();
    let along = |at: &[f64], to: f64| {
        let mut out = at.to_vec();
        out[i] = to;
        out
    };
    let first = along(pos, start.max(r));
    let mut go = |moves: &mut Moves, rate: Option<f64>, to: Vec<f64>| -> Result<()> {
        if to != *pos {
            moves.add(line, rate, Piece::Line(to.clone()))?;
            *pos = to;
        }
        Ok(())
    };
    let mut at = target.to_vec();
    for k in 0..repeats as usize {
        let level = if k > 0 { clear } else { start.max(r) };
        if k > 0 {
            (0..at.len()).filter(|j| *j != i).for_each(|j| at[j] += by[j]);
        } else {
            go(moves, None, first.clone())?;
        }
        go(moves, None, along(&at, level))?;
        go(moves, None, along(&at, r))?;
        // The last peck takes what rounding would leave over. Counted: a peck below the depth's rounding would never arrive.
        let pecks = if bottom < r { ((r - bottom - 1e-9) / peck).ceil().max(1.0) as usize } else { 0 };
        for n in 1..=pecks {
            let next = if n == pecks { bottom } else { r - n as f64 * peck };
            go(moves, Some(rate), along(&at, next))?;
            if next > bottom {
                if d.code == 83 {
                    go(moves, None, along(&at, r))?;
                }
                go(moves, None, along(&at, (next + PECK_CLEARANCE).min(r)))?;
            }
        }
        if let Some(seconds) = dwell {
            moves.dwell(line, seconds)?;
        }
        go(moves, None, along(&at, clear))?;
    }
    Ok(())
}

/// The speed along the path (over all axes, as `path::plan_at` takes it) that moves `from` to `to` at the F of the
/// block: `linear` m/s for the linear axes' distance, else `rotary` rad/s for the rotary axes' (a block that only
/// turns), and where both move the linear axes set the time and the rotary ones follow in it.
fn path_feed(axes: &[AxisInfo], from: &[f64], to: &[f64], linear: f64, rotary: f64) -> f64 {
    let (mut lin, mut rot) = (0.0, 0.0);
    for (i, a) in axes.iter().enumerate() {
        let d = (to[i] - from[i]).powi(2);
        if a.unit == "rad" { rot += d } else { lin += d }
    }
    if lin > 0.0 {
        linear * (lin + rot).sqrt() / lin.sqrt()
    } else if rot > 0.0 {
        rotary
    } else {
        linear
    }
}

/// The arc of a G2 (`clockwise`) or G3 block in `plane` from `from` to `to`, its centre from the offsets I, J, K or
/// the radius R, in the plane G17, G18 or G19 states (`Piece::Arc::plane`), with `turns` - 1 full circles before its end
/// (LinuxCNC's P). A full circle (`to` at `from`, centre by I, J, K) or more is laid in arcs of 120 degrees at most, as an
/// end cannot tell a full turn from none, and so is a helix (the plane's third axis moves evenly with the turn).
#[allow(clippy::too_many_arguments)]
fn arc_block(
    line: usize,
    axes: &[AxisInfo],
    from: &[f64],
    to: &[f64],
    plane: u32,
    clockwise: bool,
    offset: [Option<f64>; 3],
    radius: Option<f64>,
    turns: f64,
) -> Result<Vec<Piece>> {
    use std::f64::consts::TAU;
    // The plane's axes, the first to the right and the second up seen from the plus side of the normal, and their
    // offset letters.
    let (a, b) = match plane {
        17 => ('X', 'Y'),
        18 => ('Z', 'X'),
        _ => ('Y', 'Z'),
    };
    let letters = format!("G{plane}");
    let (Some(ia), Some(ib)) = (axis_of(axes, a), axis_of(axes, b)) else {
        return fail(line, "program-error-axis", letters);
    };
    let normal = axis_of(axes, drill_letter(plane)).filter(|i| ia < 3 && ib < 3 && *i == 3 - ia - ib);
    // The third axis may rise with the turn (a helix); A, B, C stay.
    if (0..from.len()).any(|i| i != ia && i != ib && Some(i) != normal && (to[i] - from[i]).abs() > 1e-12) {
        return fail(line, "program-error-helix", letters);
    }
    let index = |c: char| (c as u8 - b'X') as usize;
    // The centre by R or by the plane's own offsets.
    if offset[index(drill_letter(plane))].is_some() || (radius.is_some() && offset.iter().any(Option::is_some)) {
        return fail(line, "program-error-arc", letters);
    }
    if turns < 1.0 || turns.fract() != 0.0 {
        return fail(line, "program-error-arc", format!("P{turns}"));
    }
    if turns * 3.0 > PROGRAM_MOST as f64 {
        return fail(line, "program-error-size", PROGRAM_MOST.to_string());
    }
    let (sa, sb, ea, eb) = (from[ia], from[ib], to[ia], to[ib]);
    let (ca, cb) = match radius {
        Some(r) => {
            let (da, db) = (ea - sa, eb - sb);
            let d = (da * da + db * db).sqrt();
            if d == 0.0 || r.abs() < d / 2.0 * (1.0 - 1e-9) {
                return fail(line, "program-error-arc", format!("R{}", r * 1e3));
            }
            let h = (r * r - d * d / 4.0).max(0.0).sqrt();
            // Clockwise with R > 0 (the shorter arc) has its centre to the right of the chord.
            let side = if clockwise == (r > 0.0) { 1.0 } else { -1.0 };
            ((sa + ea) / 2.0 + side * h * db / d, (sb + eb) / 2.0 - side * h * da / d)
        }
        None => (sa + offset[index(a)].unwrap_or(0.0), sb + offset[index(b)].unwrap_or(0.0)),
    };
    let (r0, r1) = ((sa - ca).hypot(sb - cb), (ea - ca).hypot(eb - cb));
    if r0 == 0.0 || (r0 - r1).abs() > 1e-4 * r0 + 1e-6 {
        return fail(line, "program-error-arc", format!("{:.4} / {:.4} mm", r0 * 1e3, r1 * 1e3));
    }
    let mut centre = from.to_vec();
    (centre[ia], centre[ib]) = (ca, cb);
    let turning = if clockwise { -1.0 } else { 1.0 };
    let clockwise = path_clockwise(ia, ib, turning);
    // The plane's normal is the third of x, y, z by position: it is what a half turn, whose end lies opposite its start,
    // has no other way to tell the planner (G18 and G19 half turns lie in the x-z and y-z planes).
    let plane = (ia < 3 && ib < 3).then(|| std::array::from_fn(|k| if k == 3 - ia - ib { 1.0 } else { 0.0 }));
    let full = (ea - sa).hypot(eb - sb) <= 1e-12 * r0;
    let rise = normal.map_or(0.0, |i| to[i] - from[i]);
    if !full && turns == 1.0 && rise == 0.0 {
        return Ok(vec![Piece::Arc { to: to.to_vec(), centre, clockwise, plane }]);
    }
    let start = (sb - cb).atan2(sa - ca);
    let sweep = if full { TAU } else { (turning * ((eb - cb).atan2(ea - ca) - start)).rem_euclid(TAU) };
    let whole = sweep + (turns - 1.0) * TAU;
    let parts = (whole / (TAU / 3.0) - 1e-9).ceil().max(1.0) as usize;
    Ok((1..=parts)
        .map(|k| {
            let mut end = to.to_vec();
            if k < parts {
                let share = k as f64 / parts as f64;
                let angle = start + turning * share * whole;
                (end[ia], end[ib]) = (ca + r0 * angle.cos(), cb + r0 * angle.sin());
                if let Some(i) = normal {
                    end[i] = from[i] + share * rise;
                }
            }
            Piece::Arc { to: end, centre: centre.clone(), clockwise, plane }
        })
        .collect())
}

/// Robot moves as CSV (see the module).
pub fn robot_csv(text: &str, axes: &[AxisInfo], start: &[f64]) -> Result<Vec<Run>> {
    let mut pos = start.to_vec();
    let mut runs = Vec::new();
    for (n, raw) in text.lines().enumerate() {
        let line = n + 1;
        let raw = raw.trim();
        if raw.is_empty() || raw.starts_with('#') {
            continue;
        }
        let fields: Vec<&str> = raw.split(',').map(str::trim).collect();
        let numbers: Option<Vec<f64>> =
            fields[1..].iter().map(|v| v.parse().ok().filter(|x: &f64| x.is_finite())).collect();
        let Some(numbers) = numbers else { return fail(line, "program-error-word", raw) };
        let k = axes.len();
        let piece = match fields[0].to_ascii_lowercase().as_str() {
            "movel" | "movej" if numbers.len() == k => Piece::Line(numbers),
            "movec" if numbers.len() == 2 * k => circle(line, &pos, &numbers[..k], &numbers[k..])?,
            _ => return fail(line, "program-error-word", raw),
        };
        pos = match &piece {
            Piece::Line(to) | Piece::Arc { to, .. } | Piece::Spline(to) => to.clone(),
        };
        push(&mut runs, None, piece);
    }
    Ok(runs)
}

/// The arc from `from` through `via` to `to`; on more than three axes on the first three, the others carried along.
fn circle(line: usize, from: &[f64], via: &[f64], to: &[f64]) -> Result<Piece> {
    let n = from.len().min(3);
    match arc_through(&from[..n], &via[..n], &to[..n]) {
        Some((centre, clockwise)) => {
            // The plane of the three points: a half turn through them (end opposite start) is in no other plane.
            let at = |p: &[f64]| [p[0], p[1], p.get(2).copied().unwrap_or(0.0)];
            let (s, v, e) = (at(from), at(via), at(to));
            let normal = cross([v[0] - s[0], v[1] - s[1], v[2] - s[2]], [e[0] - s[0], e[1] - s[1], e[2] - s[2]]);
            let size = normal.iter().map(|x| x * x).sum::<f64>().sqrt();
            Ok(Piece::Arc { to: to.to_vec(), centre, clockwise, plane: (n == 3).then(|| normal.map(|x| x / size)) })
        }
        None => fail(line, "program-error-arc", format!("{via:?}")),
    }
}

/// The pose a robot position gives (`components`: name and value, mm and degrees): `from` with the axes of those
/// names set; names the machine has no axis of are left out.
fn robot_pose(axes: &[AxisInfo], from: &[f64], components: &[(String, f64)]) -> Vec<f64> {
    let mut pose = from.to_vec();
    for (name, v) in components {
        if let Some(i) = axes.iter().position(|a| a.id.eq_ignore_ascii_case(name)) {
            pose[i] = v * if axes[i].unit == "rad" { std::f64::consts::PI / 180.0 } else { 1e-3 };
        }
    }
    pose
}

/// The indices of the axes rx, ry, rz, where the machine's tool has an orientation as a rotation vector.
pub(crate) fn rotation_axes(axes: &[AxisInfo]) -> Option<[usize; 3]> {
    let at = |id: &str| axes.iter().position(|a| a.id == id);
    Some([at("rx")?, at("ry")?, at("rz")?])
}

/// KUKA's A, B, C (degrees) of a rotation vector: R = Rz(A) Ry(B) Rx(C).
fn abc_of(r: [f64; 3]) -> [f64; 3] {
    let m = crate::rigid::exp(r);
    [m[1][0].atan2(m[0][0]), (-m[2][0]).clamp(-1.0, 1.0).asin(), m[2][1].atan2(m[2][2])].map(f64::to_degrees)
}

/// The rotation vector of KUKA's A, B, C (degrees).
fn rotation_of_abc([a, b, c]: [f64; 3]) -> [f64; 3] {
    crate::rigid::log(&crate::rigid::rpy([c.to_radians(), b.to_radians(), a.to_radians()]))
}

/// The tool's reorientation speed a robot program runs at by default (rad/s): 500 degrees per second, the default of
/// ABB's `v_ori` (RAPID speeddata); `program.orientation_speed_rad_s` sets it.
pub const ORIENTATION_SPEED: f64 = 500.0 * std::f64::consts::PI / 180.0;

/// The config's `program.orientation_speed_rad_s` (above 0), `ORIENTATION_SPEED` where it has none: see `Reading`.
fn orientation_speed_of(cfg: &sim_core::Config) -> std::result::Result<f64, sim_core::ConfigError> {
    let key = "program.orientation_speed_rad_s";
    if cfg.get(key).is_ok() { cfg.positive(key) } else { std::result::Result::Ok(ORIENTATION_SPEED) }
}

/// The angle (rad) of the arc through `via` from `from` to `to` about `centre`, on the first three axes: the two
/// parts from the start to `via` and from `via` to the end, each taken as at most a half turn.
fn arc_angle(from: &[f64], via: &[f64], to: &[f64], centre: &[f64]) -> f64 {
    let n = from.len().min(3);
    let at = |p: &[f64]| (0..n).map(|i| p[i] - centre[i]).collect::<Vec<f64>>();
    let angle = |a: &[f64], b: &[f64]| {
        let (dot, size) = (a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>(), (norm(a) * norm(b)).max(1e-300));
        (dot / size).clamp(-1.0, 1.0).acos()
    };
    let (a, v, b) = (at(from), at(via), at(to));
    angle(&a, &v) + angle(&v, &b)
}

fn norm(a: &[f64]) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// The cap along the path (the planner's units: the length counts the rotation vector's radians with the metres) of a
/// piece that a robot program runs at the tool centre's speed `v` (`None`: the axes' limits) while the orientation
/// (the axes `rotation`, a rotation vector) turns at no more than `omega` rad/s (RAPID's `v_ori`): the piece takes
/// the longer of d / v for the tool centre's distance d (the axes that are not the rotation's, along the arc through
/// `via` on an arc) and theta / omega for the angle theta between the two orientations, and its length over that time
/// is the cap. A move that only reorients (d = 0) runs at `omega`. Without a rotation, `v` itself.
fn tcp_cap(
    rotation: Option<[usize; 3]>,
    from: &[f64],
    piece: &Piece,
    via: Option<&[f64]>,
    v: Option<f64>,
    omega: f64,
) -> Option<f64> {
    let v = v?;
    let Some(rotation) = rotation else { return Some(v) };
    let (Piece::Line(to) | Piece::Arc { to, .. } | Piece::Spline(to)) = piece;
    let others = |from_axis: usize| -> f64 {
        (from_axis..from.len()).filter(|i| !rotation.contains(i)).map(|i| (to[i] - from[i]).powi(2)).sum::<f64>()
    };
    let position = match (piece, via) {
        (Piece::Arc { centre, .. }, Some(via)) => {
            let r = norm(&from.iter().zip(centre).take(3).map(|(f, c)| f - c).collect::<Vec<f64>>());
            (r * arc_angle(from, via, to, centre)).hypot(others(3).sqrt())
        }
        _ => others(0).sqrt(),
    };
    use crate::rigid::{exp, log, matmul, transpose};
    let (a, b) = (rotation.map(|i| from[i]), rotation.map(|i| to[i]));
    let turn = log(&matmul(&exp(b), &transpose(&exp(a))));
    let theta = (turn[0] * turn[0] + turn[1] * turn[1] + turn[2] * turn[2]).sqrt();
    let chord = (0..3).map(|k| (b[k] - a[k]).powi(2)).sum::<f64>().sqrt();
    let time = (position / v).max(theta / omega);
    if time > 0.0 && time.is_finite() { Some(position.hypot(chord) / time) } else { Some(v) }
}

/// The loops with constant bounds written out: every `FOR` that `counter` reads up to its `ENDFOR`, as often as it runs.
/// One whose bounds or steps are not whole numbers, or whose counter its body sets, is refused, and so is a program that
/// grows beyond `PROGRAM_MOST` statements.
fn written_out(statements: &[(usize, String)], falling: bool) -> Result<Vec<(usize, String)>> {
    written_out_in(statements, falling, 0)
}

/// `written_out` inside `within` loops: more than `LOOPS_MOST` in one another are refused, each takes its part of the stack.
fn written_out_in(statements: &[(usize, String)], falling: bool, within: usize) -> Result<Vec<(usize, String)>> {
    const LOOPS_MOST: usize = 50;
    let word = |s: &str| s.split(|c: char| !c.is_ascii_alphanumeric()).next().unwrap_or("").to_ascii_uppercase();
    let mut out = Vec::new();
    let mut k = 0;
    while k < statements.len() {
        let (line, statement) = &statements[k];
        k += 1;
        if word(statement) != "FOR" {
            out.push((*line, statement.clone()));
            continue;
        }
        let refused = || ProgramError { line: *line, key: "program-error-flow", detail: statement.clone() };
        let (name, times) = counter(statement, falling).filter(|_| within < LOOPS_MOST).ok_or_else(refused)?;
        let (from, mut open) = (k, 1);
        while open > 0 {
            match statements.get(k).map(|s| word(&s.1)).as_deref() {
                None => return Err(refused()),
                Some("FOR") => open += 1,
                Some("ENDFOR") => open -= 1,
                Some(_) => {}
            }
            k += 1;
        }
        let body = &statements[from..k - 1];
        let sets = |s: &str| {
            let set = s.split_once('=').map(|(to, _)| to.trim_end_matches(':').trim().to_ascii_uppercase());
            set.as_deref() == Some(&name)
        };
        if body.iter().any(|(_, s)| sets(s)) {
            return Err(refused());
        }
        let body = written_out_in(body, falling, within + 1)?;
        if out.len() as f64 + body.len() as f64 * times > PROGRAM_MOST as f64 {
            return fail(*line, "program-error-size", PROGRAM_MOST.to_string());
        }
        // An empty body needs no rounds.
        for _ in 0..if body.is_empty() { 0 } else { times as usize } {
            out.extend(body.iter().cloned());
        }
    }
    Ok(out)
}

/// The counter of `FOR i = 1 TO 5 STEP 2` (KRL) or `FOR i FROM 1 TO 5 STEP 2 DO` (RAPID) in capitals, and how often its
/// loop runs. `falling`: without a STEP it counts down where its end is the lower, as RAPID's does and KRL's does not.
fn counter(statement: &str, falling: bool) -> Option<(String, f64)> {
    let text = statement.to_ascii_uppercase().replace('=', " FROM ");
    let words: Vec<&str> = text.split_whitespace().collect();
    let words = words.strip_suffix(&["DO"]).unwrap_or(&words);
    let whole = |s: &str| s.parse::<i32>().ok().map(f64::from);
    let (name, from, to, step) = match words {
        ["FOR", name, "FROM", a, "TO", b] => (name, whole(a)?, whole(b)?, None),
        ["FOR", name, "FROM", a, "TO", b, "STEP", s] => (name, whole(a)?, whole(b)?, Some(whole(s)?)),
        _ => return None,
    };
    let step = step.unwrap_or(if falling && to < from { -1.0 } else { 1.0 });
    (step != 0.0).then(|| (name.to_string(), (((to - from) / step).floor() + 1.0).max(0.0)))
}

/// The text split at the commas outside its brackets of any kind.
fn arguments(text: &str) -> Vec<&str> {
    let (mut out, mut depth, mut from) = (Vec::new(), 0, 0);
    for (i, c) in text.char_indices() {
        match c {
            '[' | '{' | '(' => depth += 1,
            ']' | '}' | ')' => depth -= 1,
            ',' if depth == 0 => {
                out.push(text[from..i].trim());
                from = i + 1;
            }
            _ => {}
        }
    }
    out.push(text[from..].trim());
    out
}

/// Seconds a robot program waits, as a number in the program.
fn seconds(line: usize, text: &str, whole: &str) -> Result<f64> {
    match text.trim().parse::<f64>() {
        Ok(s) if (0.0..=MAX_DWELL_S).contains(&s) => Ok(s),
        _ => fail(line, "program-error-flow", whole),
    }
}

/// Components of a robot position by name, as the program gives them (mm and degrees).
type Components = Vec<(String, f64)>;

/// KRL's `{X 100, Y 0, Z 500}` or `{E6POS: X 100, ...}`, names in capitals. The status and turn (S, T) are taken where they
/// are plain numbers; a bit pattern (`'B010'`) is left out, as no axis reads it.
fn aggregate(text: &str) -> Option<Components> {
    let inner = text.trim().strip_prefix('{')?.strip_suffix('}')?;
    let inner = inner.split_once(':').map_or(inner, |(_, r)| r);
    let mut out = Vec::new();
    for part in inner.split(',').map(str::trim).filter(|p| !p.is_empty()) {
        let (name, value) = part.split_once(char::is_whitespace).unwrap_or((part, ""));
        let name = name.to_ascii_uppercase();
        match value.trim().parse::<f64>() {
            Ok(v) if v.is_finite() => out.push((name, v)),
            _ if matches!(name.as_str(), "S" | "T") => {}
            _ => return None,
        }
    }
    Some(out)
}

/// KUKA KRL (see the module).
pub fn krl(text: &str, axes: &[AxisInfo], start: &[f64]) -> Result<Vec<Run>> {
    krl_with(text, axes, start, ORIENTATION_SPEED)
}

/// KRL statements that decide at run time what follows or when.
const KRL_FLOW: &[&str] = &[
    "FOR",
    "ENDFOR",
    "LOOP",
    "ENDLOOP",
    "WHILE",
    "ENDWHILE",
    "REPEAT",
    "UNTIL",
    "IF",
    "ELSE",
    "ENDIF",
    "SWITCH",
    "CASE",
    "DEFAULT",
    "ENDSWITCH",
    "GOTO",
    "EXIT",
    "HALT",
    "WAIT",
    "INTERRUPT",
    "TRIGGER",
    "BRAKE",
    "RESUME",
];
/// KRL statements that change neither the path nor its time: declarations of data without a position, outputs, advance run.
const KRL_HARMLESS: &[&str] = &[
    "INI", "CONTINUE", "PULSE", "ANOUT", "INT", "REAL", "BOOL", "CHAR", "SIGNAL", "ENUM", "STRUC", "EXT", "EXTFCT",
    "IMPORT", "DEFDAT", "ENDDAT",
];
/// KRL types whose data are positions.
const KRL_POSITIONS: &[&str] = &["E6POS", "POS", "FRAME", "E6AXIS", "AXIS"];
/// System variables a program may set without a word: outputs, flags, timers, the tool and the base (`notes` names the
/// base), and the settings of `KRL_SETTINGS`.
const KRL_VARIABLES: &[&str] = &[
    "$OUT",
    "$ANOUT",
    "$FLAG",
    "$CYCFLAG",
    "$TIMER",
    "$BWDSTART",
    "$ADVANCE",
    "$H_POS",
    "$LOAD",
    "$TOOL",
    "$BASE",
    "$ACT_TOOL",
    "$ACT_BASE",
];
/// Speeds, accelerations and approximations a KRL program sets in whose place the config's stand (`notes` names them).
const KRL_SETTINGS: &[&str] = &["$ACC", "$APO", "$VEL.ORI", "$VEL_AXIS"];

/// `krl` with the tool's reorientation speed `orientation_speed` (rad/s).
pub fn krl_with(text: &str, axes: &[AxisInfo], start: &[f64], orientation_speed: f64) -> Result<Vec<Run>> {
    // The first DEF is the program, a DEF after it a subprogram, which only a call would run; what stands outside of
    // them (a data list) is read first.
    let (mut data, mut program, mut routines, mut inside) = (Vec::new(), Vec::new(), 0, false);
    for (n, raw) in text.lines().enumerate() {
        let code = raw.split(';').next().unwrap_or("").trim();
        let first = code.split(|c: char| !c.is_ascii_alphanumeric() && c != '_').find(|w| !w.is_empty()).unwrap_or("");
        let code_word = if first.eq_ignore_ascii_case("GLOBAL") { code[6..].trim() } else { code };
        let word: String = code_word.chars().take_while(|c| c.is_ascii_alphanumeric()).collect();
        match word.to_ascii_uppercase().as_str() {
            "DEF" | "DEFFCT" => (routines, inside) = (routines + 1, true),
            "END" | "ENDFCT" => inside = false,
            _ if code.is_empty() || code.starts_with('&') || (inside && routines > 1) => {}
            _ if inside => program.push((n + 1, code.to_string())),
            _ => data.push((n + 1, code.to_string())),
        }
    }
    data.append(&mut program);
    let mut pos = start.to_vec();
    let mut runs = Vec::new();
    // The orientation as KUKA's A, B, C, where the machine has rx, ry, rz: components left out are kept.
    let rotation = rotation_axes(axes);
    let mut abc = rotation.map(|r| abc_of(r.map(|i| start[i])));
    let mut speed = None;
    let mut last: Option<Option<f64>> = None;
    let mut named: std::collections::HashMap<String, Components> = Default::default();
    for (line, code) in written_out(&data, false)? {
        let word_error = || ProgramError { line, key: "program-error-word", detail: code.clone() };
        let flow = || ProgramError { line, key: "program-error-flow", detail: code.clone() };
        let velocity =
            |v: &str| v.trim().parse::<f64>().ok().filter(|v| *v > 0.0 && v.is_finite()).ok_or_else(word_error);
        let upper = code.to_ascii_uppercase();
        // Declarations: `DECL E6POS P1={...}, P2={...}`, also `GLOBAL` or without `DECL`.
        let mut words = upper.split_whitespace().peekable();
        let mut declared = false;
        while words.next_if(|w| matches!(*w, "DECL" | "GLOBAL" | "CONST")).is_some() {
            declared = true;
        }
        let head: String =
            words.peek().unwrap_or(&"").chars().take_while(|c| c.is_ascii_alphanumeric() || *c == '_').collect();
        let head = head.as_str();
        if KRL_POSITIONS.contains(&head) {
            let rest = upper.split_once(head).map_or("", |(_, r)| r);
            for one in arguments(rest) {
                if let Some((name, value)) = one.split_once('=') {
                    named.insert(name.trim().to_string(), aggregate(value).ok_or_else(word_error)?);
                }
            }
            continue;
        }
        if upper.starts_with('$') {
            let (variable, value) = upper.split_once('=').ok_or_else(word_error)?;
            let variable = variable.trim();
            let has = |list: &[&str]| list.iter().any(|v| variable.starts_with(v));
            match variable {
                "$VEL.CP" => speed = Some(velocity(value)?),
                "$VEL" => {
                    let parts = aggregate(value).ok_or_else(word_error)?;
                    let cp = parts.iter().find(|p| p.0 == "CP").ok_or_else(word_error)?.1;
                    speed = Some(velocity(&cp.to_string())?);
                }
                // The override slows everything by its percentage.
                "$OV_PRO" if value.trim() == "100" => {}
                _ if has(KRL_VARIABLES) || has(KRL_SETTINGS) => {}
                _ => return Err(word_error()),
            }
            continue;
        }
        if head == "BAS" {
            // KUKA's BAS.SRC: #VEL_CP and #CP_PARAMS set `$VEL.CP`; the others set axis speeds, accelerations, tool and base.
            let inner = upper.split_once('(').and_then(|(_, r)| r.split_once(')')).ok_or_else(word_error)?.0;
            if let ["#VEL_CP" | "#CP_PARAMS", v] = arguments(inner)[..] {
                speed = Some(velocity(v)?);
            }
            continue;
        }
        if head == "WAIT"
            && let Some(time) = upper[4..].trim().strip_prefix("SEC")
        {
            stand(&mut runs, None, seconds(line, time, &code)?);
            continue;
        }
        // The interrupt on an emergency stop that every program of KUKA's editor declares, and an output at a point of the
        // path: neither acts on a run without a fault.
        let harmless = match head {
            "INTERRUPT" => upper.contains("$STOPMESS") || upper.contains(" ON ") || upper.contains(" OFF "),
            "TRIGGER" => upper.contains("DO $OUT") || upper.contains("DO PULSE"),
            _ => declared || KRL_HARMLESS.contains(&head),
        };
        if harmless {
            continue;
        }
        if head == "RETURN" {
            break;
        }
        if KRL_FLOW.contains(&head) {
            return Err(flow());
        }
        if !matches!(head, "PTP" | "LIN" | "CIRC") {
            let motion = ["PTP_", "LIN_", "CIRC_", "SPLINE", "SPL", "SLIN", "SCIRC", "SPTP"];
            if motion.iter().any(|k| head.starts_with(k)) {
                return Err(word_error());
            }
            let Some((name, value)) = upper.split_once('=') else {
                return Err(if upper.contains('(') { flow() } else { word_error() });
            };
            // An assignment: a position is taken where it can be read here, else forgotten, so that a move to it is refused.
            let (name, value) = (name.trim(), value.trim());
            let known = aggregate(value).or_else(|| named.get(value).cloned());
            let component = name.rsplit_once('.').and_then(|(p, c)| Some((p, c, value.parse::<f64>().ok()?)));
            match (known, component) {
                (Some(p), _) => drop(named.insert(name.to_string(), p)),
                (None, Some((point, c, v))) if v.is_finite() && named.contains_key(point) => {
                    let parts = named.entry(point.to_string()).or_default();
                    parts.retain(|p| p.0 != c);
                    parts.push((c.to_string(), v));
                }
                _ => drop(named.remove(name.split('.').next().unwrap_or(name))),
            }
            continue;
        }
        // The targets, and after the last of them the approximation, which is left out.
        let mut targets = arguments(upper[head.len()..].trim());
        let end = targets.pop().unwrap_or("");
        let cut = if end.starts_with('{') {
            end.find('}').ok_or_else(word_error)? + 1
        } else {
            end.find(char::is_whitespace).unwrap_or(end.len())
        };
        if end[cut..].split_whitespace().any(|w| !matches!(w, "C_PTP" | "C_DIS" | "C_VEL" | "C_ORI")) {
            return Err(word_error());
        }
        targets.push(&end[..cut]);
        let mut points = Vec::new();
        for target in targets {
            let found = if target.starts_with('{') {
                aggregate(target).ok_or_else(word_error)?
            } else {
                let missing = || ProgramError { line, key: "program-error-named", detail: code.clone() };
                named.get(target).cloned().ok_or_else(missing)?
            };
            // Joint angles say nothing on a machine without those joints.
            let joint = |n: &str| n.len() == 2 && n.starts_with('A') && n.as_bytes()[1].is_ascii_digit();
            let has = |n: &str| axes.iter().any(|a| a.id.eq_ignore_ascii_case(n));
            if let Some((name, _)) = found.iter().find(|(n, _)| joint(n) && !has(n)) {
                return fail(line, "program-error-axis", format!("{name} ({code})"));
            }
            points.push(found);
        }
        // A pose with its orientation from A, B, C where the machine has rx, ry, rz (the aux point's is not used).
        let mut oriented = |from: &[f64], components: &[(String, f64)]| {
            let mut pose = robot_pose(axes, from, components);
            if let (Some(rotation), Some(abc)) = (rotation, abc.as_mut()) {
                for (name, v) in components {
                    if let Some(k) = ["A", "B", "C"].iter().position(|c| name.eq_ignore_ascii_case(c)) {
                        abc[k] = *v;
                    }
                }
                for (i, r) in rotation.into_iter().zip(rotation_of_abc(*abc)) {
                    pose[i] = r;
                }
            }
            pose
        };
        let (piece, via, feed) = match (head, points.as_slice()) {
            ("PTP", [end]) => (Piece::Line(oriented(&pos, end)), None, None),
            ("LIN", [end]) => (Piece::Line(oriented(&pos, end)), None, speed),
            ("CIRC", [aux, end]) => {
                let via = robot_pose(axes, &pos, aux);
                let to = oriented(&pos, end);
                (circle(line, &pos, &via, &to)?, Some(via), speed)
            }
            _ => return Err(word_error()),
        };
        let capped = tcp_cap(rotation, &pos, &piece, via.as_deref(), feed, orientation_speed);
        pos = crate::path::piece_end(&piece).clone();
        // Moves at the same programmed speed are one run, whatever each one's cap along the path is.
        push_by(&mut runs, capped, piece, last == Some(feed));
        last = Some(feed);
    }
    Ok(runs)
}

/// ABB RAPID (see the module).
pub fn rapid(text: &str, axes: &[AxisInfo], start: &[f64]) -> Result<Vec<Run>> {
    rapid_with(text, axes, start, ORIENTATION_SPEED)
}

/// RAPID statements that change neither the path nor its time: outputs, messages, counters and clocks, the configuration
/// and load data, and the declarations beside robtargets and speeddata.
const RAPID_HARMLESS: &[&str] = &[
    "VAR", "PERS", "CONST", "RECORD", "SET", "RESET", "SETDO", "SETAO", "SETGO", "PULSEDO", "INVERTDO", "TPWRITE",
    "TPERASE", "ERRWRITE", "INCR", "DECR", "ADD", "CLEAR", "CLKSTART", "CLKSTOP", "CLKRESET", "CONFL", "CONFJ",
    "GRIPLOAD",
];
/// Accelerations a RAPID program sets in whose place the config's stand (`notes` names them).
const RAPID_SETTINGS: &[&str] = &["ACCSET", "PATHACCLIM", "WORLDACCLIM"];

/// The bytes of the block head a RAPID statement starts with, which ends without a semicolon; 0 without one.
fn rapid_head(statement: &str) -> usize {
    let upper = statement.to_ascii_uppercase();
    let word = |s: &str| s.chars().take_while(|c| c.is_ascii_alphanumeric()).count();
    let until = |c: char, over: usize| upper.find(c).map_or(upper.len(), |i| i + over);
    let first = word(&upper);
    let start = if matches!(&upper[..first], "LOCAL" | "TASK") {
        upper[first..].find(|c: char| !c.is_whitespace()).map_or(0, |i| first + i)
    } else {
        0
    };
    match &upper[start..start + word(&upper[start..])] {
        "MODULE" | "TRAP" => until('\n', 0),
        "PROC" | "FUNC" => until(')', 1),
        "FOR" => upper
            .match_indices("DO")
            .map(|(i, _)| i + 2)
            .find(|i| upper[..*i - 2].ends_with(char::is_whitespace))
            .unwrap_or(0),
        "ENDMODULE" | "ENDPROC" | "ENDFUNC" | "ENDTRAP" | "ENDFOR" | "ENDRECORD" | "ERROR" | "UNDO" | "BACKWARD" => {
            first
        }
        _ => 0,
    }
}

/// The statements of a RAPID text with the line each starts on: they end at ';', the heads of blocks at their own end. A '!'
/// starts a comment to the end of its line; neither counts in a string.
fn rapid_statements(text: &str) -> Vec<(usize, String)> {
    let mut whole: Vec<(usize, String)> = Vec::new();
    let (mut line, mut current, mut string, mut comment) = (1, (1, String::new()), false, false);
    for c in text.chars() {
        match c {
            '\n' => {
                (line, string, comment) = (line + 1, false, false);
                current.1.push(c);
            }
            _ if comment => {}
            '!' if !string => comment = true,
            ';' if !string => {
                whole.push(std::mem::take(&mut current));
                current.0 = line;
            }
            c => {
                string ^= c == '"';
                current.1.push(c);
            }
        }
    }
    whole.push(current);
    let mut out = Vec::new();
    for (mut line, statement) in whole {
        let mut rest = statement.as_str();
        loop {
            let begins = rest.len() - rest.trim_start().len();
            line += rest[..begins].matches('\n').count();
            rest = &rest[begins..];
            if rest.is_empty() {
                break;
            }
            let head = rapid_head(rest);
            let (one, after) = if head > 0 { rest.split_at(head) } else { (rest, "") };
            out.push((line, one.split_whitespace().collect::<Vec<_>>().join(" ")));
            line += one.matches('\n').count();
            rest = after;
        }
    }
    out
}

/// `rapid` with the tool's reorientation speed `orientation_speed` (rad/s).
pub fn rapid_with(text: &str, axes: &[AxisInfo], start: &[f64], orientation_speed: f64) -> Result<Vec<Run>> {
    // `main` runs, or the only PROC of a module without one; the others only a call would run, an error handler only an
    // error. What stands outside of them is read first.
    let mut data: Vec<(usize, String)> = Vec::new();
    let mut routines: Vec<(usize, String, Vec<(usize, String)>)> = Vec::new();
    let (mut inside, mut kept) = (false, false);
    for (line, statement) in rapid_statements(text) {
        let upper = statement.to_ascii_uppercase();
        let upper = upper.trim_start_matches("LOCAL ").trim_start_matches("TASK ");
        match upper.split([' ', '(']).next().unwrap_or("") {
            "PROC" => {
                let name = upper[4..].split('(').next().unwrap_or("").trim().to_string();
                routines.push((line, name, Vec::new()));
                (inside, kept) = (true, true);
            }
            "FUNC" | "TRAP" => (inside, kept) = (true, false),
            "ENDPROC" | "ENDFUNC" | "ENDTRAP" => (inside, kept) = (false, false),
            "ERROR" | "UNDO" | "BACKWARD" if inside => kept = false,
            "MODULE" | "ENDMODULE" | "ENDRECORD" => {}
            _ if !inside => data.push((line, statement)),
            _ if kept => routines.iter_mut().last().into_iter().for_each(|r| r.2.push((line, statement.clone()))),
            _ => {}
        }
    }
    if let Some(main) = routines.iter().position(|r| r.1 == "MAIN") {
        routines.swap(0, main);
    } else if let Some((line, name, _)) = routines.get(1) {
        return fail(*line, "program-error-routine", name.clone());
    }
    data.extend(routines.into_iter().next().map(|r| r.2).unwrap_or_default());
    // The numbers of a bracket of numbers, `[a, b, ...]`.
    let numbers = |text: &str| -> Option<Vec<f64>> {
        let inner = text.trim().strip_prefix('[')?;
        inner.split(']').next()?.split(',').map(|v| v.trim().parse().ok().filter(|v: &f64| v.is_finite())).collect()
    };
    // The [x, y, z] of a robtarget (mm), and its orientation [q1, q2, q3, q4] as "q1".."q4" where it has one.
    let position = |target: &str| -> Option<Components> {
        let inner = target.trim().strip_prefix('[')?;
        let place = numbers(inner)?;
        if place.len() != 3 {
            return None;
        }
        let mut out: Components = ["x", "y", "z"].iter().map(|s| s.to_string()).zip(place).collect();
        let rest = inner.split_once(']').map_or("", |(_, r)| r).trim_start().trim_start_matches(',');
        if let Some(q) = numbers(rest).filter(|q| q.len() == 4) {
            out.extend(["q1", "q2", "q3", "q4"].iter().map(|s| s.to_string()).zip(q));
        }
        Some(out)
    };
    let rotation = rotation_axes(axes);
    // A robtarget's pose: its position, and its orientation where the machine has rx, ry, rz.
    let oriented = |from: &[f64], components: &[(String, f64)]| {
        let mut pose = robot_pose(axes, from, components);
        let q: Vec<f64> = components.iter().filter(|(n, _)| n.starts_with('q')).map(|(_, v)| *v).collect();
        let size = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        if let (Some(rotation), true) = (rotation, q.len() == 4 && size > 0.0) {
            let r = crate::rigid::from_quaternion([q[0], q[1], q[2], q[3]].map(|v| v / size));
            for (i, r) in rotation.into_iter().zip(r) {
                pose[i] = r;
            }
        }
        pose
    };
    // By name in capitals, as RAPID does not tell them from small letters.
    let mut named: std::collections::HashMap<String, Components> = Default::default();
    // Declared speeddata: the TCP speed, m/s.
    let mut speeds: std::collections::HashMap<String, f64> = Default::default();
    let mut pos = start.to_vec();
    let mut runs = Vec::new();
    let mut last: Option<Option<f64>> = None;
    for (line, statement) in written_out(&data, true)? {
        let word_error = || ProgramError { line, key: "program-error-word", detail: statement.clone() };
        let flow = || ProgramError { line, key: "program-error-flow", detail: statement.clone() };
        let words: Vec<&str> = statement.split(' ').collect();
        let storage = ["LOCAL", "TASK", "VAR", "PERS", "CONST"];
        let first = words.iter().position(|w| !storage.iter().any(|s| w.eq_ignore_ascii_case(s))).unwrap_or(0);
        let declaration = words[first + 1..].join(" ");
        if words[first].eq_ignore_ascii_case("speeddata") {
            if let Some((name, value)) = declaration.split_once(":=") {
                let v = numbers(value).and_then(|v| v.first().copied()).filter(|v| *v > 0.0).ok_or_else(word_error)?;
                speeds.insert(name.trim().to_ascii_uppercase(), v * 1e-3);
            }
            continue;
        }
        if words[first].eq_ignore_ascii_case("robtarget") {
            if let Some((name, value)) = declaration.split_once(":=") {
                named.insert(name.trim().to_ascii_uppercase(), position(value).ok_or_else(word_error)?);
            }
            continue;
        }
        let upper = statement.to_ascii_uppercase();
        let head: String = upper.chars().take_while(|c| c.is_ascii_alphanumeric() || *c == '_').collect();
        // An assignment: a position or speed is taken where it can be read here, else forgotten, so that a move with it is
        // refused.
        if let Some((name, value)) = statement.split_once(":=").filter(|(n, _)| !n.trim().contains([' ', '\\', ','])) {
            let name = name.trim().to_ascii_uppercase();
            let base = name.split(['.', '{']).next().unwrap_or("").to_string();
            let (point, speed) = (named.remove(&base).is_some(), speeds.remove(&base).is_some());
            let from = value.trim().to_ascii_uppercase();
            if base == name {
                if let Some(p) = position(value).or_else(|| named.get(&from).cloned()) {
                    named.insert(name, p);
                } else if let Some(v) =
                    numbers(value).filter(|_| speed && !point).and_then(|v| v.first().copied()).filter(|v| *v > 0.0)
                {
                    speeds.insert(name, v * 1e-3);
                }
            }
            continue;
        }
        let args_text = statement[head.len()..].trim();
        let args = arguments(args_text);
        match head.as_str() {
            "WAITTIME" => {
                let time = args.iter().find(|a| !a.starts_with('\\')).copied().unwrap_or("");
                stand(&mut runs, None, seconds(line, time, &statement)?);
                continue;
            }
            // Until the arm has come to rest: a stop with no dwell.
            "WAITROB" => {
                stand(&mut runs, None, 0.0);
                continue;
            }
            "RETURN" => break,
            // The override in percent and the most the tool centre runs at; 100 % with a number for the other is the default.
            "VELSET" if args.first() == Some(&"100") => {
                if args.get(1).and_then(|v| v.parse::<f64>().ok()).is_none_or(|v| v < 5000.0) {
                    return Err(word_error());
                }
                continue;
            }
            h if RAPID_HARMLESS.contains(&h) || RAPID_SETTINGS.contains(&h) => continue,
            h if h.starts_with("MOVE") => {}
            _ => return Err(if head == "VELSET" { word_error() } else { flow() }),
        }
        let instruction = head.as_str();
        let target = |arg: &str| -> Result<Components> {
            let arg = arg.split('\\').next().unwrap_or(arg).trim();
            position(arg).or_else(|| named.get(&arg.to_ascii_uppercase()).cloned()).ok_or_else(|| ProgramError {
                line,
                key: "program-error-named",
                detail: arg.to_string(),
            })
        };
        // The speed along the path (m/s): `vmax` or none given, the axes' limits; `\V` in its place, `\T` is a time.
        let speed = |arg: Option<&&str>| -> Result<Option<f64>> {
            let Some(whole) = arg else { return Ok(None) };
            let mut parts = whole.split('\\').map(str::trim);
            let arg = parts.next().unwrap_or("");
            if let Some(option) = parts.next() {
                let v = option.split_once(":=").filter(|(n, _)| n.trim().eq_ignore_ascii_case("V"));
                return match v.and_then(|(_, v)| v.trim().parse::<f64>().ok()) {
                    Some(v) if v > 0.0 && v.is_finite() => Ok(Some(v * 1e-3)),
                    _ => fail(line, "program-error-word", *whole),
                };
            }
            if arg.eq_ignore_ascii_case("vmax") {
                return Ok(None);
            }
            let predefined = arg.strip_prefix(['v', 'V']).and_then(|n| n.parse::<f64>().ok());
            let given = numbers(arg).and_then(|v| v.first().copied());
            let declared = || speeds.get(&arg.to_ascii_uppercase()).copied();
            match predefined.or(given).map(|mm| mm * 1e-3).or_else(declared) {
                Some(v) if v > 0.0 && v.is_finite() => Ok(Some(v)),
                _ => fail(line, "program-error-named", arg),
            }
        };
        let (piece, via, feed) = match instruction {
            "MOVEL" | "MOVEJ" => (Piece::Line(oriented(&pos, &target(args[0])?)), None, speed(args.get(1))?),
            "MOVEC" if args.len() >= 2 => {
                let via = robot_pose(axes, &pos, &target(args[0])?);
                let to = oriented(&pos, &target(args[1])?);
                (circle(line, &pos, &via, &to)?, Some(via), speed(args.get(2))?)
            }
            _ => return Err(word_error()),
        };
        let capped = tcp_cap(rotation, &pos, &piece, via.as_deref(), feed, orientation_speed);
        pos = crate::path::piece_end(&piece).clone();
        push_by(&mut runs, capped, piece, last == Some(feed));
        last = Some(feed);
    }
    Ok(runs)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn axis(id: &'static str) -> AxisInfo {
        AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 1.0, max_acc: 10.0, max_jerk: 1000.0 }
    }

    /// Length of a planned path: the sum of its steps.
    fn length(axes: &[AxisInfo], start: &[f64], pieces: &[Piece]) -> f64 {
        let points = crate::path::plan(axes, start, pieces, 1e-3, 0.0, crate::path::ARC_SLACK).unwrap();
        let mut last = start.to_vec();
        let mut total = 0.0;
        for (_, p) in &points {
            total += p.iter().zip(&last).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt();
            last = p.clone();
        }
        total
    }

    /// A quarter circle in G-code: from (0, 0) G2 X10 Y10 I10 J0 in mm has its centre at (10, 0) mm, radius 10 mm, and
    /// turns clockwise from 180 to 90 degrees: a quarter, 10 pi / 2 = 15.708 mm long. G3 to the same end goes the other
    /// way round, three quarters, 47.124 mm. R10 gives the same centre (the shorter arc, to the right of the chord for
    /// G2), R-10 the longer arc around (0, 10). Measured on the path the planner runs.
    #[test]
    fn a_gcode_arc_has_its_centre_and_length() {
        let axes = [axis("x"), axis("y")];
        let start = [0.0, 0.0];
        let arc = |text: &str| -> (Vec<f64>, bool) {
            let runs = gcode(text, &axes, &start).unwrap();
            match &runs[0].pieces[0] {
                Piece::Arc { centre, clockwise, .. } => (centre.clone(), *clockwise),
                p => panic!("{p:?}"),
            }
        };
        for (text, centre, turn, long) in [
            ("G21 G17 F600\nG2 X10 Y10 I10 J0", [0.01, 0.0], true, PI / 2.0),
            ("F600\nG3 X10 Y10 I10", [0.01, 0.0], false, 1.5 * PI),
            ("F600\nG2 X10 Y10 R10", [0.01, 0.0], true, PI / 2.0),
            ("F600\nG2 X10 Y10 R-10", [0.0, 0.01], true, 1.5 * PI),
        ] {
            let (c, clockwise) = arc(text);
            assert!(c.iter().zip(centre).all(|(a, b)| (a - b).abs() < 1e-12) && clockwise == turn, "{text}: {c:?}");
            let runs = gcode(text, &axes, &start).unwrap();
            let l = length(&axes, &start, &runs[0].pieces);
            assert!((l - 0.01 * long).abs() < 1e-5, "{text}: {l} m against {}", 0.01 * long);
        }
        // F600 mm/min is 0.01 m/s.
        assert!((gcode("G1 X1 F600", &axes, &start).unwrap()[0].feed.unwrap() - 0.01).abs() < 1e-15);
    }

    /// F per minute is mm for linear axes and degrees for a block with rotary axes only. With x (m) and c (rad):
    /// `G1 X10 F600` is 10 mm at 10 mm/s, 1 s: path speed 0.01. `G1 C90 F3600` is pi/2 rad at 3600 deg/min = pi/3
    /// rad/s, 1.5 s. `G1 X10 C90 F600` takes 1 s for the 10 mm, so the path of length sqrt(0.01^2 + (pi/2)^2) runs at
    /// that length per second.
    #[test]
    fn feed_is_per_minute_in_mm_or_degrees() {
        let mut c = axis("c");
        c.unit = "rad";
        let axes = [axis("x"), c];
        let feed = |text: &str| gcode(text, &axes, &[0.0, 0.0]).unwrap()[0].feed.unwrap();
        assert!((feed("G1 X10 F600") - 0.01).abs() < 1e-15);
        assert!((feed("G1 C90 F3600") - PI / 3.0).abs() < 1e-12);
        assert!((feed("G1 X10 C90 F600") - (0.01f64.powi(2) + (PI / 2.0).powi(2)).sqrt()).abs() < 1e-12);
        // Planned (axes quick enough that the ramps take a few ms: v / a + a / j at most 1.05 + 1 ms), the three take 1,
        // 1.5 and 1 s.
        let quick = axes.map(|a| AxisInfo { max_vel: 10.0, max_acc: 1e3, max_jerk: 1e6, ..a });
        for (text, time) in [("G1 X10 F600", 1.0), ("G1 C90 F3600", 1.5), ("G1 X10 C90 F600", 1.0)] {
            let runs = gcode(text, &quick, &[0.0, 0.0]).unwrap();
            let caps = runs[0].caps().unwrap();
            let points =
                crate::path::plan_feeds(&quick, &[0.0, 0.0], &runs[0].pieces, &caps, 1e-3, 0.0, crate::path::ARC_SLACK)
                    .unwrap();
            let planned = points[points.len() - 1].0;
            assert!(planned >= time && planned <= time + 4e-3, "{text}: {planned} s");
        }
    }

    /// A feed that changes between blocks is a cap per piece inside one run, with no stop between: `F600 G1 X10 / F1200 G1
    /// X20 / F600 G1 X30` is 10 mm at 10 mm/s, 10 mm at 20 mm/s and 10 mm at 10 mm/s: 1 + 0.5 + 1 = 2.5 s (the ramps between
    /// the speeds add a few ms: 0.01 m/s over a jerk of 1000 m/s^3 takes 2 sqrt(0.01 / 1000) = 6.3 ms), and the path
    /// passes x = 10 mm at the lower feed, 10 mm/s, not at rest.
    #[test]
    fn a_feed_that_changes_between_blocks_is_a_cap_per_piece_in_one_run() {
        let axes = [axis("x"), axis("y")];
        let runs = gcode(
            "F600
G1 X10
F1200
G1 X20
F600
G1 X30",
            &axes,
            &[0.0; 2],
        )
        .unwrap();
        assert_eq!(runs.len(), 1);
        let caps = runs[0].caps().unwrap();
        assert!(caps.iter().zip([0.01, 0.02, 0.01]).all(|(a, b)| (a - b).abs() < 1e-15) && runs[0].feed == Some(0.02));
        let points =
            crate::path::plan_feeds(&axes, &[0.0; 2], &runs[0].pieces, &caps, 1e-3, 0.0, crate::path::ARC_SLACK)
                .unwrap();
        let (time, k) = (points[points.len() - 1].0, points.iter().position(|(_, p)| p[0] >= 0.01).unwrap());
        let speed = (points[k + 1].1[0] - points[k - 1].1[0]) / 2e-3;
        assert!((time - 2.5).abs() < 0.03 && (speed - 0.01).abs() < 1e-4, "{time} s, {speed} m/s at 10 mm");
    }

    /// `F600 / G1 X1 / G2 I10` is 1 mm, then a full circle of radius 10 mm: 0.001 + 2 pi 0.01 m on the planned path, which
    /// closes where the circle starts, (1, 0) mm, and reaches x = 21 mm and y = 10 and -10 mm on the way.
    #[test]
    fn a_full_circle_is_planned() {
        let axes = [axis("x"), axis("y")];
        let runs = gcode(
            "F600
G1 X1
G2 I10",
            &axes,
            &[0.0; 2],
        )
        .unwrap();
        let pieces = &runs[0].pieces;
        assert_eq!(pieces.len(), 4);
        let l = length(&axes, &[0.0; 2], pieces);
        assert!((l - (0.001 + 2.0 * PI * 0.01)).abs() < 1e-5, "{l}");
        let points = crate::path::plan(&axes, &[0.0; 2], pieces, 1e-3, 0.0, crate::path::ARC_SLACK).unwrap();
        let end = &points[points.len() - 1].1;
        assert!((end[0] - 0.001).abs() < 1e-12 && end[1].abs() < 1e-12, "ends at {end:?}");
        // The poses (some 1 mm apart) reach the circle's far side and both of its extremes in y.
        let most = |f: &dyn Fn(&[f64]) -> f64| points.iter().map(|(_, p)| f(p)).fold(f64::NEG_INFINITY, f64::max);
        let (x, up, down) = (most(&|p| p[0]), most(&|p| p[1]), most(&|p| -p[1]));
        assert!([x - 0.021, up - 0.01, down - 0.01].iter().all(|d| d.abs() < 2e-4), "{x} {up} {down}");
    }

    /// A KRL CIRC whose end leaves out a component keeps it from the point before, not from the auxiliary point: from
    /// (0, 0, 100) mm through {X 100, Y 100, Z 200} to {X 200, Y 0} ends at z = 100 mm, on the circle through the three
    /// points, and the planned path ends there.
    #[test]
    fn a_krl_circ_keeps_a_component_left_out_of_its_end_from_the_point_before() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let runs = krl("LIN {X 0, Y 0, Z 100}\nCIRC {X 100, Y 100, Z 200}, {X 200, Y 0}", &axes, &[0.0; 3]).unwrap();
        let pieces: Vec<Piece> = runs.iter().flat_map(|r| r.pieces.clone()).collect();
        let Piece::Arc { to, .. } = &pieces[1] else { panic!("{pieces:?}") };
        assert!(to.iter().zip([0.2, 0.0, 0.1]).all(|(a, b)| (a - b).abs() < 1e-12), "{to:?}");
        let points = crate::path::plan(&axes, &[0.0; 3], &pieces, 1e-3, 0.0, crate::path::ARC_SLACK).unwrap();
        let end = &points[points.len() - 1].1;
        assert!(end.iter().zip([0.2, 0.0, 0.1]).all(|(a, b)| (a - b).abs() < 1e-9), "{end:?}");
    }

    /// The other planes and units: G18 on a gantry of x and z: G2 is clockwise seen from +y, so counterclockwise seen
    /// from -y, where x is to the right and z up as the path reads two axes. G20 reads inches: X1 is 25.4 mm. G91 adds.
    #[test]
    fn gcode_planes_units_and_increments() {
        let xz = [axis("x"), axis("z")];
        let runs = gcode("G18 G20 F10\nG2 X1 Z1 I1 K0", &xz, &[0.0, 0.0]).unwrap();
        let Piece::Arc { to, centre, clockwise, .. } = &runs[0].pieces[0] else { panic!() };
        assert!(!clockwise && (to[0] - 0.0254).abs() < 1e-12 && (centre[0] - 0.0254).abs() < 1e-12 && centre[1] == 0.0);
        // Seen from -y, G2 from (0, 0) to (25.4, 25.4) mm around (25.4, 0) is the three-quarter way: 3/4 2 pi 25.4 mm.
        let l = length(&xz, &[0.0, 0.0], &runs[0].pieces);
        assert!((l - 1.5 * PI * 0.0254).abs() < 1e-5, "{l}");
        let runs = gcode("G91 G0 X10\nX10 Z-5", &xz, &[0.1, 0.1]).unwrap();
        assert_eq!(runs[0].feed, None);
        let Piece::Line(end) = &runs[0].pieces[1] else { panic!() };
        assert!((end[0] - 0.12).abs() < 1e-15 && (end[1] - 0.095).abs() < 1e-15, "{end:?}");
    }

    /// Half turns on three axes lie in the plane the program states: G18 from (10, 0, 0) mm to (-10, 0, 0) around the origin
    /// is in the x-z plane (y stays 0, z reaches the radius 10 mm), where the first plane holding the start's radius would
    /// have been x-y. The three points of a MoveC (-0.5, 0, 0), (0, 0, 0.5), (0.5, 0, 0) say x-z too (their normal is
    /// (1, 0, 1) x (2, 0, 0) = (0, 2, 0)), and the circle through them reaches z = 0.5.
    #[test]
    fn a_half_turn_on_three_axes_lies_in_the_plane_the_program_states() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let reach = |start: &[f64], pieces: &[Piece]| {
            let points = crate::path::plan(&axes, start, pieces, 1e-3, 0.0, crate::path::ARC_SLACK).unwrap();
            points.iter().fold((0f64, 0f64), |(y, z), (_, p)| (y.max(p[1].abs()), z.max(p[2].abs())))
        };
        let start = [0.01, 0.0, 0.0];
        let runs = gcode(
            "G18 F600
G2 X-10 Z0 I-10 K0",
            &axes,
            &start,
        )
        .unwrap();
        assert!(matches!(&runs[0].pieces[0], Piece::Arc { plane: Some(n), .. } if *n == [0.0, 1.0, 0.0]));
        let (y, z) = reach(&start, &runs[0].pieces);
        assert!(y < 1e-12 && (z - 0.01).abs() < 1e-4, "y {y} m, z {z} m");
        let runs = robot_csv(
            "MoveL,-0.5,0,0
MoveC,0,0,0.5,0.5,0,0",
            &axes,
            &[0.0; 3],
        )
        .unwrap();
        let (y, z) = reach(&[0.0; 3], &runs[0].pieces);
        assert!(y < 1e-12 && (z - 0.5).abs() < 1e-3, "y {y} m, z {z} m");
    }

    /// What G-code the reader does not take is refused with its line.
    #[test]
    fn unsupported_gcode_is_refused_by_line() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let error = |text: &str| gcode(text, &axes, &[0.0; 3]).unwrap_err();
        let path = read("p.csv", "# a path\nline,0.5\nline,abc\n", &axes, &[0.0; 3]).unwrap_err();
        assert_eq!((path.line, path.detail.as_str()), (3, "line,abc"));
        assert_eq!(error("G0 X1\nG41"), ProgramError { line: 2, key: "program-error-word", detail: "G41".into() });
        assert_eq!(error("G1 X1").key, "program-error-feed");
        assert_eq!(error("F100\nG2 X10 I3").key, "program-error-arc");
        assert_eq!(gcode("G0 A1", &axes[..2], &[0.0; 2]).unwrap_err().key, "program-error-axis");
        // Comments, line numbers and switching functions pass; M30 ends the program.
        let runs = gcode("%\nN10 G0 X1 (to the side) ; rapid\nM3 S1000\nM30\nG0 X2", &axes, &[0.0; 3]).unwrap();
        let line = vec![Piece::Line(vec![0.001, 0.0, 0.0])];
        assert_eq!(runs, vec![Run { feed: None, caps: vec![], pieces: line, corner: None, dwell_s: 0.0 }]);
    }

    /// G61, G64 and G64 P are modal and each change starts a run, with the tolerance in force for the block that follows
    /// the corner: G61 is 0, G64 the config's (`None`), G64 P0.5 in mm 0.0005 m and in inch (G20) P0.02 is 0.02 x 0.0254 =
    /// 0.000508 m. Without a change the moves stay one run.
    #[test]
    fn g61_and_g64_set_the_corner_tolerance_by_run() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let read = |text: &str| gcode(text, &axes, &[0.0; 3]).unwrap();
        let corners = |text: &str| read(text).iter().map(|r| (r.corner, r.pieces.len())).collect::<Vec<_>>();
        assert_eq!(corners("F6000\nG1 X10\nG1 Y10\nG1 X0"), [(None, 3)]);
        assert_eq!(
            corners("F6000\nG1 X10\nG1 Y10\nG61\nG1 X0\nG64 P0.5\nG1 Y0\nG1 X5\nG64\nG1 Y5"),
            [(None, 2), (Some(0.0), 1), (Some(0.0005), 2), (None, 1)]
        );
        // The same mode again is no change; the unit of P is the program's.
        assert_eq!(corners("F6000\nG61\nG1 X10\nG61\nG1 Y10"), [(Some(0.0), 2)]);
        // G64 P0 is G64 alone (LinuxCNC), not G61.
        assert_eq!(corners("F6000\nG61\nG1 X10\nG64 P0\nG1 Y10"), [(Some(0.0), 1), (None, 1)]);
        let inch = read("F100\nG20 G64 P0.02\nG1 X1")[0].corner.unwrap();
        assert!((inch - 0.000508).abs() < 1e-15, "{inch}");
        // P with G64 in the block of the move: the mode governs that move.
        assert_eq!(corners("F6000\nG1 X10\nG64 P1 G1 Y10")[1], (Some(0.001), 1));
    }

    /// G4 P<s> is a run of its own with no pieces and the time; the moves after it are a run of their own, so the path
    /// stops before and after it. G4 without P, with a negative P or one beyond an hour, with a move in its block, and
    /// a P with no G4 or G64 are refused with their line.
    #[test]
    fn g4_is_a_dwell_run_and_wrong_p_is_refused() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let runs = gcode("F6000\nG1 X10\nG4 P0.5\nG1 X20", &axes, &[0.0; 3]).unwrap();
        assert_eq!(runs.len(), 3, "{runs:?}");
        assert_eq!((runs[0].pieces.len(), runs[0].dwell_s), (1, 0.0));
        assert_eq!((runs[1].pieces.len(), runs[1].dwell_s, runs[1].feed), (0, 0.5, None));
        assert_eq!((runs[2].pieces.len(), runs[2].dwell_s), (1, 0.0));
        assert!((runs[2].feed.unwrap() - 0.1).abs() < 1e-12);
        for text in ["G4", "G4 P-1", "G4 P7200", "G0 X1\nG4 P1 X5", "G4 P1 G64", "G64 P-1"] {
            assert_eq!(gcode(text, &axes, &[0.0; 3]).unwrap_err().key, "program-error-p", "{text}");
        }
        assert_eq!(gcode("G0 X1\nP5", &axes, &[0.0; 3]).unwrap_err().key, "program-error-word");
    }

    /// Robot programs: MoveC through (0, 1) from (-1, 0) to (1, 0) is the upper half circle around (0, 0), clockwise as
    /// the path sees two axes; KRL and RAPID give the same in mm.
    #[test]
    fn robot_programs_read_lines_and_circles() {
        let axes = [axis("x"), axis("y")];
        let half = Piece::Arc { to: vec![1.0, 0.0], centre: vec![0.0, 0.0], clockwise: true, plane: None };
        let csv = robot_csv("MoveL,-1,0\nMoveC,0,1,1,0", &axes, &[0.0, 0.0]).unwrap();
        assert_eq!(csv[0].pieces, vec![Piece::Line(vec![-1.0, 0.0]), half.clone()]);
        let close = |a: &Piece, b: &Piece| match (a, b) {
            (Piece::Arc { to, centre, clockwise, .. }, Piece::Arc { to: t2, centre: c2, clockwise: w2, .. }) => {
                to.iter().chain(centre).zip(t2.iter().chain(c2)).all(|(x, y)| (x - y).abs() < 1e-12) && clockwise == w2
            }
            (Piece::Line(a), Piece::Line(b)) => a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12),
            _ => false,
        };
        let src =
            "DEF demo()\n  PTP {X -1000, Y 0, Z 500, A 0, B 90, C 0} ; start\n  CIRC {X 0, Y 1000}, {X 1000, Y 0}\nEND";
        let kuka = krl(src, &axes, &[0.0, 0.0]).unwrap();
        assert!(
            close(&kuka[0].pieces[0], &Piece::Line(vec![-1.0, 0.0])) && close(&kuka[0].pieces[1], &half),
            "{kuka:?}"
        );
        let module = "MODULE m\n CONST robtarget p1 := [[0,1000,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];\n PROC main()\n  MoveL [[-1000,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]], v100, z10, tool0;\n  MoveC p1, [[1000,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]], v100, fine, tool0; ! half\n ENDPROC\nENDMODULE";
        let abb = rapid(module, &axes, &[0.0, 0.0]).unwrap();
        assert!(close(&abb[0].pieces[0], &Piece::Line(vec![-1.0, 0.0])) && close(&abb[0].pieces[1], &half), "{abb:?}");
        assert_eq!(rapid("MoveAbsJ jpos, v100, fine, tool0;", &axes, &[0.0; 2]).unwrap_err().key, "program-error-word");
        assert_eq!(krl("PTP HOME", &axes, &[0.0; 2]).unwrap_err().key, "program-error-named");
        // The circle is the half turn: pi m long on the planned path.
        assert!((length(&axes, &[-1.0, 0.0], &[half]) - PI).abs() < 1e-4);
    }

    /// Robot programs carry their speeds and, on an arm in tool space (axes x, y, z, rx, ry, rz), their orientations.
    /// RAPID: v100 is 100 mm/s, 0.1 m/s; a speeddata declared as [250, 500, 5000, 1000] 0.25 m/s; vmax the axes' limits.
    /// The quaternion [cos 45°, 0, 0, sin 45°] is a quarter turn about z, the rotation vector (0, 0, pi / 2). KRL:
    /// `$VEL.CP = 0.2` is 0.2 m/s for the LIN after it, a PTP runs at the axes' limits; A 90 (B 0, C 0) is Rz(90°), the
    /// same quarter turn; positions in mm.
    #[test]
    fn robot_programs_carry_their_speeds_and_orientations() {
        let axes = ["x", "y", "z", "rx", "ry", "rz"].map(axis);
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let module = format!(
            "MODULE m\n VAR speeddata vfast := [250, 500, 5000, 1000];\n PROC main()\n  MoveL [[100,0,0],[{half},0,0,{half}],\
             [0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]], v100, z10, tool0;\n  MoveL [[200,0,0],[1,0,0,0],[0,0,0,0],\
             [9E9,9E9,9E9,9E9,9E9,9E9]], vfast, fine, tool0;\n  MoveJ [[0,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]], \
             vmax, fine, tool0;\n ENDPROC\nENDMODULE"
        );
        let runs = rapid(&module, &axes, &[0.0; 6]).unwrap();
        // The cap along the path is the path's length (the 0.1 m and the quarter turn's pi / 2 rad, counted together) over
        // the move's time: 0.1 m at 0.1 m/s takes 1 s, 0.1 m at 0.25 m/s 0.4 s, and the quarter turn at 500 degrees per
        // second only 0.18 s, so the tool centre's speed sets the time.
        let length = 0.1_f64.hypot(PI / 2.0);
        let feeds: Vec<_> = runs.iter().map(|r| r.feed).collect();
        assert!(
            feeds[0].is_some_and(|f| (f - length / 1.0).abs() < 1e-12)
                && feeds[1].is_some_and(|f| (f - length / 0.4).abs() < 1e-12)
                && feeds[2].is_none(),
            "{feeds:?}"
        );
        let Piece::Line(turned) = &runs[0].pieces[0] else { panic!() };
        assert!(
            turned.iter().zip([0.1, 0.0, 0.0, 0.0, 0.0, PI / 2.0]).all(|(a, b)| (a - b).abs() < 1e-12),
            "{turned:?}"
        );
        let src = "DEF demo()\n  PTP {X 0, Y 0, Z 0}\n  $VEL.CP = 0.2\n  LIN {X 100, A 90}\nEND";
        let runs = krl(src, &axes, &[0.0; 6]).unwrap();
        // 0.1 m at 0.2 m/s takes 0.5 s, longer than the quarter turn's 0.18 s.
        assert!(runs[0].feed.is_none() && runs[1].feed.is_some_and(|f| (f - length / 0.5).abs() < 1e-12));
        let Piece::Line(turned) = &runs[1].pieces[0] else { panic!() };
        assert!(
            turned.iter().zip([0.1, 0.0, 0.0, 0.0, 0.0, PI / 2.0]).all(|(a, b)| (a - b).abs() < 1e-12),
            "{turned:?}"
        );
        let unknown = rapid("MoveL [[0,0,0],[1,0,0,0]], vslow, fine, tool0;", &axes, &[0.0; 6]).unwrap_err();
        assert_eq!((unknown.key, unknown.detail.as_str()), ("program-error-named", "vslow"));
    }

    /// The tool centre's speed and the reorientation's are limited on their own (`tcp_cap`): a move takes the longer of
    /// its two times. 0.1 m at 1 m/s takes 0.1 s, the quarter turn (pi / 2 rad) at 500 degrees per second (8.7266 rad/s)
    /// 0.18 s: the move takes 0.18 s, and the cap along the path (0.1 m and pi / 2 rad counted together) is its length
    /// over that. A move that only reorients (v100, the position kept) runs at the 500 degrees per second: the cap is the
    /// rate itself, as the rotation vector's length is the angle. With 90 degrees per second the same move takes 1 s.
    #[test]
    fn a_robot_move_with_a_turn_takes_the_longer_of_the_two_times() {
        let axes = ["x", "y", "z", "rx", "ry", "rz"].map(axis);
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let module = |x: u32, speed: &str| {
            format!("MoveL [[{x},0,0],[{half},0,0,{half}],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]], {speed}, fine, tool0;")
        };
        let cap = |text: &str, omega: f64| rapid_with(text, &axes, &[0.0; 6], omega).unwrap()[0].feed.unwrap();
        let omega = ORIENTATION_SPEED;
        // To the rounding of the two ways of writing it (an ulp of 8.7 is 1.8e-15).
        assert!((omega - 500.0_f64.to_radians()).abs() < 1e-14);
        let time = (PI / 2.0) / omega;
        assert!((time - 0.18).abs() < 1e-12);
        assert!((cap(&module(100, "v1000"), omega) * 0.18 - 0.1_f64.hypot(PI / 2.0)).abs() < 1e-12);
        assert!((cap(&module(0, "v100"), omega) - omega).abs() < 1e-12);
        let slow = 90.0_f64.to_radians();
        assert!((cap(&module(0, "v100"), slow) - slow).abs() < 1e-12);
    }

    /// The extension picks the reader; a path file stays a path file.
    #[test]
    fn the_extension_picks_the_reader() {
        let axes = [axis("x"), axis("y")];
        assert!((read("part.NC", "F60\nG1 X10", &axes, &[0.0; 2]).unwrap()[0].feed.unwrap() - 0.001).abs() < 1e-15);
        assert_eq!(
            read("p.csv", "line,0.1,0.2", &axes, &[0.0; 2]).unwrap()[0].pieces,
            vec![Piece::Line(vec![0.1, 0.2])]
        );
        assert_eq!(
            read("p.csv", "MoveJ,0.1,0.2", &axes, &[0.0; 2]).unwrap()[0].pieces,
            vec![Piece::Line(vec![0.1, 0.2])]
        );
    }

    /// A run as its feed (mm/min), its end points (mm) and its dwell (s).
    fn told(runs: &[Run]) -> Vec<(Option<f64>, Vec<Vec<f64>>, f64)> {
        let mm = |p: &Piece| crate::path::piece_end(p).iter().map(|x| (x * 1e6).round() / 1e3 + 0.0).collect();
        let feed = |f: f64| (f * 6e7).round() / 1e3;
        runs.iter().map(|r| (r.feed.map(feed), r.pieces.iter().map(mm).collect(), r.dwell_s)).collect()
    }

    /// G81 by LinuxCNC's reference, from Z 50: a rapid to the hole (10, 10) and down to R 2, the feed to Z -5, a rapid
    /// out to R (G99); the next block repeats it at X 20 with the same Z and R; under G98 the third goes back to Z 50, where
    /// the axis stood before the first. After G80 a motion is named again. The feeds are 7 mm at 300 mm/min = 5 mm/s.
    #[test]
    fn g81_drills_block_by_block_and_goes_back_to_r_or_the_initial_level() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let read = |text: &str| gcode(text, &axes, &[0.0, 0.0, 0.05]);
        let runs = read("G99 G81 X10 Y10 Z-5 R2 F300\nX20\nG98 X30\nG80\nG0 X0").unwrap();
        let at = |x: f64, z: f64| vec![x, 10.0, z];
        let want = vec![
            (None, vec![at(10.0, 50.0), at(10.0, 2.0)], 0.0),
            (Some(300.0), vec![at(10.0, -5.0)], 0.0),
            (None, vec![at(10.0, 2.0), at(20.0, 2.0)], 0.0),
            (Some(300.0), vec![at(20.0, -5.0)], 0.0),
            (None, vec![at(20.0, 2.0), at(30.0, 2.0)], 0.0),
            (Some(300.0), vec![at(30.0, -5.0)], 0.0),
            (None, vec![at(30.0, 50.0), at(0.0, 50.0)], 0.0),
        ];
        assert_eq!(told(&runs), want);
        assert_eq!(read("G81 X10 Z-5 R2 F300\nG80\nX20").unwrap_err().key, "program-error-motion");
        // From below R the axis goes up to R before it goes across.
        let low = told(&gcode("G81 X10 Z-5 R2 F300", &axes, &[0.0; 3]).unwrap());
        assert_eq!(low[0].1, [vec![0.0, 0.0, 2.0], vec![10.0, 0.0, 2.0]]);
        // G18 drills along Y, in inches: 1 in = 25.4 mm.
        let side = told(&gcode("G18 G20 G81 X1 Y-1 R0 F10", &axes, &[0.0; 3]).unwrap());
        assert_eq!((side[1].0, side[1].1[0].clone()), (Some(254.0), vec![25.4, -25.4, 0.0]));
    }

    /// The pecks: with R 0, Z -12 and Q 5 the feeds end at -5, -10 and -12. G83 goes out to R after each and down again to
    /// 0.254 mm (LinuxCNC's 0.010 in) above the bottom, G73 only backs off by it. G82 with L2 under G91, from Z 10: R is
    /// 10 - 8 = 2, the depth 2 - 3 = -1, the holes 10 mm apart, each with 0.5 s at its bottom, and back to Z 10 (G98).
    #[test]
    fn the_pecks_dwells_and_repeats_of_drilling_cycles_are_those_by_hand() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let depths = |text: &str| -> Vec<f64> {
            let runs = told(&gcode(text, &axes, &[0.0; 3]).unwrap());
            runs.iter().flat_map(|r| r.1.iter().map(|p| p[2])).collect()
        };
        let peck = [0.0, -5.0, 0.0, -4.746, -10.0, 0.0, -9.746, -12.0, 0.0];
        assert_eq!(depths("G83 X10 Z-12 R0 Q5 F300"), peck);
        assert_eq!(depths("G73 X10 Z-12 R0 Q5 F300"), [0.0, -5.0, -4.746, -10.0, -9.746, -12.0, 0.0]);
        let runs = gcode("G91 G82 X10 Z-3 R-8 P0.5 L2 F300", &axes, &[0.0, 0.0, 0.01]).unwrap();
        let at = |x: f64, z: f64| vec![x, 0.0, z];
        let hole = |x: f64, down: Vec<Vec<f64>>| {
            [(None, down, 0.0), (Some(300.0), vec![at(x, -1.0)], 0.0), (None, vec![], 0.5)]
        };
        let mut want = hole(10.0, vec![at(10.0, 10.0), at(10.0, 2.0)]).to_vec();
        want.extend(hole(20.0, vec![at(10.0, 10.0), at(20.0, 10.0), at(20.0, 2.0)]));
        want.push((None, vec![at(20.0, 10.0)], 0.0));
        assert_eq!(told(&runs), want);
    }

    /// What a drilling cycle cannot be without, and words that a block has no use for, are refused and not left out.
    #[test]
    fn incomplete_cycles_and_words_without_a_use_are_refused() {
        let axes = [axis("x"), axis("y"), axis("z")];
        for (text, key) in [
            ("F9\nG81 X1 Z-5", "program-error-cycle"),
            ("F9\nG81 X1 R2", "program-error-cycle"),
            ("F9\nG81 Z-5 R-6", "program-error-cycle"),
            ("F9\nG81 R2", "program-error-cycle"),
            ("F9\nG83 Z-5 R2", "program-error-cycle"),
            ("F9\nG83 Z-5 R2 Q0", "program-error-cycle"),
            ("F9\nG81 Z-5 R2 L1.5", "program-error-cycle"),
            ("F9\nG82 Z-5 R2", "program-error-p"),
            ("\nG81 Z-5 R2", "program-error-feed"),
            ("F9\nG83 Z-900 R0 Q0.000001", "program-error-size"),
            ("F9\nG81 Z-5 R2 Q1", "program-error-word"),
            ("F9\nG1 X5 R2", "program-error-word"),
            ("F9\nG1 X5 I2", "program-error-word"),
            ("F9\nG0 G1 X5", "program-error-word"),
            ("F9\nG2 X10 I5 K1", "program-error-arc"),
            ("F9\nG2 X10 I5 R5", "program-error-arc"),
            ("F9\nG2 X10 I5 P0", "program-error-arc"),
            ("\nM0", "program-error-flow"),
            ("\nM98 P100", "program-error-flow"),
        ] {
            let error = gcode(text, &axes, &[0.0; 3]).unwrap_err();
            assert_eq!((error.line, error.key), (2, key), "{text}: {error:?}");
        }
    }

    /// A helix: from (10, 0, 0) mm counterclockwise around the origin to (-10, 0) and up to Z 6 with P2, one full circle and
    /// a half: 3 pi rad, L = sqrt((3 pi 10)^2 + 6^2) = 94.4387 mm, at 10 mm/s 9.444 s (the ramps take some 10 ms). Every pose
    /// lies on the radius 10 mm and at the height 6 theta / (3 pi). The same in the planes G18 and G19, clockwise and with a
    /// full circle (62.832 mm around, 6 up: 63.118 mm).
    #[test]
    fn a_helix_rises_evenly_with_its_turn_at_the_feed() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let plan = |text: &str, start: &[f64; 3]| {
            let run = gcode(text, &axes, start).unwrap().remove(0);
            let caps = run.caps().unwrap();
            crate::path::plan_feeds(&axes, start, &run.pieces, &caps, 1e-3, 0.0, crate::path::ARC_SLACK).unwrap()
        };
        let points = plan("F600\nG3 X-10 Y0 Z6 I-10 P2", &[0.01, 0.0, 0.0]);
        let mut turned = 0.0;
        let mut last = 0f64;
        for (t, p) in &points {
            let angle = p[1].atan2(p[0]);
            turned += (angle - last + PI).rem_euclid(2.0 * PI) - PI;
            last = angle;
            let off = [p[0].hypot(p[1]) - 0.01, p[2] - 0.006 * turned / (3.0 * PI)];
            assert!(off.iter().all(|d| d.abs() < 3e-8), "{off:?} at {t} s");
        }
        let (time, long) = (points[points.len() - 1].0, ((3.0 * PI * 0.01_f64).powi(2) + 0.006_f64.powi(2)).sqrt());
        assert!((turned - 3.0 * PI).abs() < 1e-6 && (time - long / 0.01 - 0.01).abs() < 0.01, "{turned} rad, {time} s");
        for (text, start, flat) in [
            ("G18 F600\nG2 X10 Z0 Y6 I-10", [0.01, 0.0, 0.0], [0, 2]),
            ("G19 F600\nG3 Y10 Z0 X6 J-10", [0.0, 0.01, 0.0], [1, 2]),
        ] {
            let points = plan(text, &start);
            let off = points.iter().map(|(_, p)| (p[flat[0]].hypot(p[flat[1]]) - 0.01).abs()).fold(0.0, f64::max);
            assert!(off < 3e-8, "{text}: {off} m off the circle");
            let quarter = &points[points.len() / 4].1;
            // From above the plane's normal G2 turns from +x to +z in G18 (Z to the right, X up), G3 from +y to +z in G19.
            assert!(quarter[2] > 0.0099, "{text}: {quarter:?}");
            let time = points[points.len() - 1].0;
            assert!((time - 6.3118 - 0.01).abs() < 0.01, "{text}: {time} s");
        }
        // A turn of the C axis on the way is no helix.
        let mut c = axis("c");
        c.unit = "rad";
        let four = [axis("x"), axis("y"), axis("z"), c];
        assert_eq!(gcode("F600\nG2 X10 I5 C9", &four, &[0.0; 4]).unwrap_err().key, "program-error-helix");
    }

    /// KRL waits stand still: `WAIT SEC 0.5` between two moves is a dwell of 0.5 s. A FOR between whole numbers is written
    /// out: from 1 to 5 by 2 it runs 3 times (1, 3, 5), from 3 to 1 without a STEP never; `$VEL.CP` set in it holds after it.
    #[test]
    fn krl_waits_and_counted_loops_are_run() {
        let axes = [axis("x"), axis("y")];
        let read = |text: &str| krl(text, &axes, &[0.0; 2]);
        let src = "DEF p()\n$VEL.CP=0.1\nFOR i=1 TO 5 STEP 2\n $VEL.CP=0.2\n LIN {X 10}\n WAIT SEC 0.5\n LIN {X 0}\n\
                   ENDFOR\nFOR k = 3 TO 1\n LIN {Y 9}\nENDFOR\nLIN {X 20}\nEND\nDEF other()\nLIN {X 99}\nEND";
        let runs = told(&read(src).unwrap());
        assert_eq!(runs.iter().filter(|r| r.1.is_empty() && r.2 == 0.5).count(), 3, "{runs:?}");
        let ends: Vec<f64> = runs.iter().flat_map(|r| r.1.iter().map(|p| p[0])).collect();
        assert_eq!(ends, [10.0, 0.0, 10.0, 0.0, 10.0, 0.0, 20.0]);
        assert!(runs.iter().all(|r| r.1.is_empty() || r.0 == Some(12000.0)), "{runs:?}");
        // The planned path stands still for the 0.5 s: PTP runs join only without a dwell between them.
        assert_eq!(read("PTP {X 1}\nWAIT SEC 1\nPTP {X 2}").unwrap().len(), 3);
        // The other ways to set the speed.
        for set in ["$VEL={CP 0.2,ORI1 200.0,ORI2 200.0}", "BAS(#VEL_CP,0.2)", "BAS (#CP_PARAMS, 0.2)"] {
            assert_eq!(told(&read(&format!("{set}\nLIN {{X 10}}")).unwrap())[0].0, Some(12000.0), "{set}");
        }
    }

    /// What decides at run time is refused with its line, in KRL and in RAPID, and what changes nothing passes.
    #[test]
    fn robot_programs_refuse_what_a_plan_cannot_know() {
        let axes = [axis("x"), axis("y")];
        for (text, key) in [
            ("LOOP\nPTP {X 1}\nENDLOOP", "program-error-flow"),
            ("IF $IN[1] THEN\nPTP {X 1}\nENDIF", "program-error-flow"),
            ("WHILE a<3\nENDWHILE", "program-error-flow"),
            ("REPEAT\nUNTIL TRUE", "program-error-flow"),
            ("SWITCH n\nENDSWITCH", "program-error-flow"),
            ("GOTO mark", "program-error-flow"),
            ("WAIT FOR $IN[1]", "program-error-flow"),
            ("WAIT SEC t", "program-error-flow"),
            ("HALT", "program-error-flow"),
            ("grip()", "program-error-flow"),
            ("FOR i=1 TO n\nENDFOR", "program-error-flow"),
            ("FOR i=1 TO 3\nPTP {X 1}", "program-error-flow"),
            ("FOR i=1 TO 3\ni=5\nENDFOR", "program-error-flow"),
            ("FOR i=1 TO 9999999\nPTP {X 1}\nENDFOR", "program-error-size"),
            ("$VEL.CP=v", "program-error-word"),
            ("$OV_PRO=50", "program-error-word"),
            ("$IPO_MODE=#TCP", "program-error-word"),
            ("LIN {X 1}, CA 180", "program-error-word"),
            ("LIN {X 1}:{X 2}", "program-error-word"),
            ("PTP {A1 10}", "program-error-axis"),
            ("gibberish", "program-error-word"),
        ] {
            let error = krl(&format!("DEF p()\n{text}\nEND"), &axes, &[0.0; 2]).unwrap_err();
            assert_eq!((error.line, error.key), (2, key), "{text}: {error:?}");
        }
        let quiet = "&ACCESS RVP\nDEF p()\nDECL INT i\nREAL r\nGLOBAL INTERRUPT DECL 3 WHEN $STOPMESS==TRUE DO IR_STOPM()\n\
                     INTERRUPT ON 3\nBAS(#INITMOV,0)\n$OUT[3]=TRUE\n$ACC.CP=2.3\n$APO.CDIS=5\ni=i+1\nCONTINUE\n\
                     PTP {X 1} C_PTP\nEND";
        assert_eq!(krl(quiet, &axes, &[0.0; 2]).unwrap().len(), 1);
        assert_eq!(
            notes("p.src", quiet, &Reading::default()),
            [("program-note-settings", "$ACC.CP (9), $APO.CDIS (10)".to_string())]
        );
        for (text, key) in [
            ("IF a THEN\nReset d;\nENDIF", "program-error-flow"),
            ("WHILE TRUE DO\nENDWHILE", "program-error-flow"),
            ("TEST a\nCASE 1:\nENDTEST", "program-error-flow"),
            ("GOTO mark;", "program-error-flow"),
            ("WaitDI di1, 1;", "program-error-flow"),
            ("WaitUntil a;", "program-error-flow"),
            ("WaitTime t;", "program-error-flow"),
            ("grip;", "program-error-flow"),
            ("Stop;", "program-error-flow"),
            ("FOR i FROM 1 TO n DO\nENDFOR", "program-error-flow"),
            ("VelSet 50, 5000;", "program-error-word"),
            ("MoveL [[1,0,0]], v100\\T:=5, fine, tool0;", "program-error-word"),
            ("MoveL Offs(p1,0,0,5), v100, fine, tool0;", "program-error-named"),
        ] {
            let error = rapid(&format!("PROC main()\n{text}\nENDPROC"), &axes, &[0.0; 2]).unwrap_err();
            assert_eq!((error.line, error.key), (2, key), "{text}: {error:?}");
        }
        let two = "PROC a()\nMoveL [[1,0,0]], v100, fine, tool0;\nENDPROC\nPROC b()\nENDPROC";
        let error = rapid(two, &axes, &[0.0; 2]).unwrap_err();
        assert_eq!((error.line, error.key), (4, "program-error-routine"));
    }

    /// What a short text could hang or crash on: pecks below what is left of the depth's digits (each ended where it began),
    /// dwells without end, and loops in one another by the thousand (each took its part of the stack).
    #[test]
    fn a_short_program_neither_hangs_nor_overflows() {
        let axes = [axis("x"), axis("y"), axis("z")];
        assert!(gcode("F9\nG91 G83 X1 Z-4 R10000000000000000 Q0.5", &axes, &[0.0; 3]).is_ok_and(|r| !r.is_empty()));
        // Nothing but dwells, a hundred thousand of them in every line.
        let error = gcode("F9\nG82 Z0 R0 P1 L100000\nG82 Z0 R0 P1 L100000", &axes, &[0.0; 3]).unwrap_err();
        assert_eq!((error.line, error.key), (3, "program-error-size"));
        let nested = "FOR I = 1 TO 1\n".repeat(20_000) + &"ENDFOR\n".repeat(20_000);
        let error = krl(&format!("DEF p()\n{nested}END"), &axes, &[0.0; 3]).unwrap_err();
        assert_eq!((error.line, error.key), (52, "program-error-flow"));
    }

    /// RAPID: `WaitTime 0.5` and `WaitTime\InPos, 0.5` are dwells, WaitRob a stop; a FOR without a STEP counts down where its
    /// end is the lower (3, 2, 1: three times); `main` runs, not the PROC before it nor its error handler; `\V:=200` is 200
    /// mm/s; names are the same in small letters and capitals; a '!' or ';' in a string is text.
    #[test]
    fn rapid_waits_and_counted_loops_are_run() {
        let axes = [axis("x"), axis("y")];
        let text = "MODULE m\nCONST robtarget P1 := [[10,0,0],[1,0,0,0]];\nPROC other()\nMoveL [[99,0,0]], v100, fine, tool0;\n\
                    ENDPROC\nPROC main()\nVAR num n := 0;\nTPWrite \"go; now!\";\nAccSet 50, 50;\nFOR i FROM 3 TO 1 DO\n\
                    MoveL p1, V100, fine, tool0;\nWaitTime 0.5;\nMoveL [[0,0,0]], v100\\V:=200, fine, tool0;\n\
                    WaitTime\\InPos, 0.25;\nIncr n;\nENDFOR\nWaitRob\\InPos;\nMoveJ [[5,0,0]], vmax, fine, tool0;\n\
                    ERROR\nRETRY;\nENDPROC\nENDMODULE";
        let runs = told(&rapid(text, &axes, &[0.0; 2]).unwrap());
        let mut want = Vec::new();
        for _ in 0..3 {
            want.push((Some(6000.0), vec![vec![10.0, 0.0]], 0.0));
            want.push((None, vec![], 0.5));
            want.push((Some(12000.0), vec![vec![0.0, 0.0]], 0.0));
            want.push((None, vec![], 0.25));
        }
        want.push((None, vec![], 0.0));
        want.push((None, vec![vec![5.0, 0.0]], 0.0));
        assert_eq!(runs, want);
        assert_eq!(notes("p.mod", text, &Reading::default())[0], ("program-note-settings", "ACCSET (9)".to_string()));
        let zones =
            "MoveL [[1,0,0]], v100, z10, tool0;\nMoveL [[2,0,0]], v100, z0, tool0;\nMoveL p1, v100, fine, tool0;";
        assert_eq!(notes("p.mod", zones, &Reading::default()), [("program-note-settings", "Z10 (1)".to_string())]);
        // A process force acts along moves at a feed: a path file has none, a drawing one with its speed alone.
        let config = |on: &str| -> sim_core::Config {
            let text = format!("format_version = 1\neffects.process_force = {on}\nprocess.force_tangential_n = 200");
            sim_core::Config::parse(&text).unwrap()
        };
        let named = |file: &str, text: &str, on: &str| {
            let reading = Reading::of(&config(on)).unwrap();
            notes(file, text, &reading).iter().any(|(key, _)| *key == "program-note-force")
        };
        assert!(named("p.path", "line,0.1,0.2", "true") && named("p.dxf", "", "true"));
        assert!(!named("p.path", "line,0.1,0.2", "false") && !named("p.nc", "G1 X1 F600", "true"));
        assert!(!named("p.csv", "MoveL,0.1,0.2,0.5", "true"));
    }

    /// Points a KRL file declares are moved to by their name, in small letters or capitals, from the program, a data list or
    /// an assignment; one component set alone changes that one. What cannot be read here is forgotten, and a move there refused.
    #[test]
    fn krl_moves_to_the_points_its_file_declares() {
        let axes = [axis("x"), axis("y"), axis("z")];
        let ends = |text: &str| krl(text, &axes, &[0.0; 3]).map(|runs| told(&runs).remove(0).1);
        let src = "DEFDAT p\nDECL E6POS XP1={X 10,Y 20,Z 30,A 0,B 0,C 0,S 2,T 'B010',E1 0.0}\nENDDAT\nDEF p()\n\
                   DECL POS p2\nDECL FRAME f1={X 1,Y 2,Z 3},f2={X 4}\np2={X 5}\np2.Y=7\nPTP xp1 C_PTP\nPTP P2\nPTP F1\nPTP F2\n\
                   f1=xp1\nPTP f1\nEND";
        let want = [[10., 20., 30.], [5., 7., 30.], [1., 2., 3.], [4., 2., 3.], [10., 20., 30.]];
        assert_eq!(ends(src).unwrap(), want.map(|p| p.to_vec()));
        let mut arc =
            krl("DECL POS A1={X 10,Y 10}\nDECL POS B1={X 20,Y 0}\nCIRC a1, b1 C_DIS", &axes, &[0.0; 3]).unwrap();
        assert!(matches!(arc.remove(0).pieces[0], Piece::Arc { .. }));
        for (text, line) in
            [("PTP P9", 1), ("DECL POS P1={X 1}\nP1=P2\nPTP P1", 3), ("DECL POS P1={X 1}\nP1.X=n\nPTP P1", 3)]
        {
            let error = krl(text, &axes, &[0.0; 3]).unwrap_err();
            assert_eq!((error.line, error.key), (line, "program-error-named"), "{text}");
        }
        assert_eq!(ends("DECL E6AXIS HOME={A1 0,A2 -90}\nPTP HOME").unwrap_err().key, "program-error-axis");
    }
}
