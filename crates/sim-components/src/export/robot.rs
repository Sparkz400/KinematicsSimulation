//! The cycle or path as a robot program: KUKA KRL, ABB RAPID or G-code. Lines and circles at stated speeds between the
//! points, corners rounded within the plan's tolerance, waits, and the gripper as a digital output. Written in the
//! machine's own coordinates, for the subsets `crate::program` reads back.

use super::{ConfigError, refused};
use crate::path::Piece;
use crate::rigid::{M3, about, cross, dot, exp, log, quaternion};
use crate::{Sim, program};
use sim_core::{AxisInfo, Config, MachineEntry, Translations};
use std::fmt::Write;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Language {
    Krl,
    Rapid,
    Gcode,
}

/// The way to the start pose, m/s: nothing is known of what stands in it.
const APPROACH: f64 = 0.1;
/// The output that closes the gripper: the first of a KUKA, a signal by this name at an ABB.
const GRIPPER: &str = "doGripper";

/// How the path goes on past a move's end.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Corner {
    Stop,
    /// Passed within this distance, m.
    Within(f64),
    /// The next move begins this long before this one ends (`profile.blend_time_s`), s.
    Early(f64),
}

#[derive(Debug, Clone, PartialEq)]
enum Step {
    /// To the piece's end, at this speed over all axes (`program::Run::caps`), or as fast as the axes go.
    Move(Piece, Option<f64>, Corner),
    Wait(f64),
    Grip(bool),
}

fn end(piece: &Piece) -> &[f64] {
    match piece {
        Piece::Line(to) | Piece::Arc { to, .. } | Piece::Spline(to) => to,
    }
}

/// Refuses a cycle whose motion is not in its points alone: a belt or cam it follows, a press, a stop at contact, valves.
pub(super) fn plain_cycle(sim: &Sim, cfg: &Config) -> Result<(), ConfigError> {
    let moving = sim.control.conveyor().is_some() || cfg.bool("conveyor.run").unwrap_or(false);
    if moving || sim.machine.cam().is_some() {
        return Err(refused("error-export-follows", ""));
    }
    let list = cfg.array("cycle.segment").cloned().unwrap_or_default();
    if list.is_empty() {
        return Err(refused("error-export-no-pass", ""));
    }
    for (i, segment) in list.iter().enumerate() {
        let known = ["target", "dwell_s", "payload", "via", "corners_m", "shape"];
        let other = segment.as_table().and_then(|t| t.keys().find(|k| !known.contains(&k.as_str())));
        if let Some(key) = other {
            return Err(refused("error-export-acts", format!("cycle.segment[{i}].{key}")));
        }
    }
    Ok(())
}

/// What the program does from the start pose on, and that pose.
fn steps(entry: &MachineEntry, cfg: &Config) -> Result<(Vec<f64>, Vec<Step>), ConfigError> {
    let sim = Sim::new(entry, cfg)?;
    // (The plan itself starts where the elastic machine sags to under its weight, some hundredths of a millimetre off.)
    let start = cfg.f64s("start.pose")?;
    let mut out = Vec::new();
    let tolerance = cfg.non_negative("profile.corner_tolerance_m")?;
    let within = |e: f64| if e > 0.0 { Corner::Within(e) } else { Corner::Stop };
    if let Some(run) = &sim.path {
        let runs = program::read_with(&run.file, &run.program, sim.machine.axes(), &start, &run.reading)
            .map_err(|e| refused(e.key, format!("{}:{}: {}", run.file, e.line, e.detail)))?;
        for run in &runs {
            if run.pieces.is_empty() {
                out.push(Step::Wait(run.dwell_s));
                continue;
            }
            let (caps, corner) = (run.caps(), within(run.corner.unwrap_or(tolerance)));
            for (k, piece) in run.pieces.iter().enumerate() {
                let corner = if k + 1 < run.pieces.len() { corner } else { Corner::Stop };
                out.push(Step::Move(piece.clone(), caps.as_ref().map(|c| c[k]), corner));
            }
        }
        return Ok((start, out));
    }
    plain_cycle(&sim, cfg)?;
    let gripper = crate::gripper::Gripper::from_config(cfg)?;
    let early = if cfg.bool("effects.corner_blending")? { cfg.non_negative("profile.blend_time_s")? } else { 0.0 };
    let segments = cfg.array("cycle.segment")?;
    // As the cycle's end leaves it, not as the simulation starts (holding): closed, it would come down on the first part.
    let ends = segments.last().and_then(|s| s.get("payload")).and_then(|p| p.as_bool());
    let mut held = ends.unwrap_or_else(|| sim.control.gripper_closed());
    out.push(Step::Grip(held));
    for (i, segment) in segments.iter().enumerate() {
        let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
        let point = |v: &toml::Value| -> Vec<f64> { v.as_array().into_iter().flatten().filter_map(number).collect() };
        // (The controller has read the segments already: what is missing here was refused there.)
        let target = segment.get("target").map(point).unwrap_or_default();
        let via: Vec<Vec<f64>> =
            segment.get("via").and_then(|v| v.as_array()).into_iter().flatten().map(point).collect();
        let own = segment.get("corners_m").and_then(number);
        let pieces = match own {
            Some(_) => crate::control::lines_through(&via, &target),
            None => crate::control::via_pieces(&via, &target),
        };
        let dwell = segment.get("dwell_s").and_then(number).unwrap_or(0.0);
        let hold = segment.get("payload").and_then(|p| p.as_bool()).unwrap_or(held);
        let last = pieces.len() - 1;
        for (k, piece) in pieces.into_iter().enumerate() {
            let goes_on = via.is_empty() && dwell == 0.0 && hold == held && early > 0.0 && i + 1 < segments.len();
            let corner = match () {
                () if k < last => within(own.unwrap_or(tolerance)),
                () if goes_on => Corner::Early(early),
                () => Corner::Stop,
            };
            out.push(Step::Move(piece, None, corner));
        }
        let grips = hold != held;
        if grips {
            out.push(Step::Grip(hold));
            held = hold;
        }
        // The dwell lasts at least as long as the gripper takes.
        let takes = gripper.filter(|_| grips).map_or(0.0, |g| if hold { g.close_s } else { g.open_s });
        if dwell.max(takes) > 0.0 {
            out.push(Step::Wait(dwell.max(takes)));
        }
    }
    Ok((start, out))
}

/// Which axes are the tool's place and how it turns.
struct Tool<'a> {
    axes: &'a [AxisInfo],
    /// x, y, z.
    place: [Option<usize>; 3],
    /// A rotation vector's three axes, or one about z.
    turn: Vec<usize>,
}

impl<'a> Tool<'a> {
    fn of(axes: &'a [AxisInfo], language: Language) -> Result<Self, ConfigError> {
        let at = |id: &str| axes.iter().position(|a| a.id == id);
        let place = ["x", "y", "z"].map(at);
        let mut turn: Vec<usize> = ["rx", "ry", "rz"].into_iter().filter_map(at).collect();
        if turn.is_empty() {
            turn.extend(at("c"));
        }
        let ids = || axes.iter().map(|a| a.id).collect::<Vec<_>>().join(", ");
        if language == Language::Gcode {
            // A word is one letter: any axes with one of G-code's.
            let word = |a: &AxisInfo| ["x", "y", "z", "a", "b", "c"].contains(&a.id);
            return if axes.iter().all(word) {
                Ok(Self { axes, place, turn })
            } else {
                Err(refused("error-export-gcode-axes", ids()))
            };
        }
        let known = place.iter().flatten().count() + turn.len();
        if place.contains(&None) || known != axes.len() || turn.len() == 2 {
            return Err(refused("error-export-robot-axes", ids()));
        }
        Ok(Self { axes, place, turn })
    }

    fn xyz(&self, pose: &[f64]) -> [f64; 3] {
        self.place.map(|i| i.map_or(0.0, |i| pose[i]))
    }

    fn rotation(&self, pose: &[f64]) -> M3 {
        match self.turn.as_slice() {
            [x, y, z] => exp([pose[*x], pose[*y], pose[*z]]),
            [c] => about([0.0, 0.0, 1.0], pose[*c]),
            _ => crate::rigid::IDENTITY,
        }
    }

    /// The highest `share` per second at which no axis goes over its speed limit on the line `from` to `to`.
    fn rate(&self, from: &[f64], to: &[f64]) -> f64 {
        let each = self.axes.iter().zip(from.iter().zip(to)).map(|(a, (f, t))| a.max_vel / (t - f).abs());
        each.fold(f64::INFINITY, f64::min)
    }

    /// The least of `limit` over the axes `which` of them.
    fn least(&self, which: impl IntoIterator<Item = usize>, limit: fn(&AxisInfo) -> f64) -> f64 {
        which.into_iter().map(|i| limit(&self.axes[i])).fold(f64::INFINITY, f64::min)
    }

    /// The length of the way the tool's point goes, m, its directions as it leaves and arrives, and where the piece is an
    /// arc its centre, its unit normal and the angle it turns about it.
    fn way(&self, from: &[f64], piece: &Piece) -> Result<Way, ConfigError> {
        let (a, b) = (self.xyz(from), self.xyz(end(piece)));
        let line = sub(b, a);
        let straight = |v: [f64; 3]| {
            let l = dot(v, v).sqrt();
            if l > 0.0 { v.map(|c| c / l) } else { v }
        };
        let Piece::Arc { to, centre, clockwise, plane } = piece else {
            let along = straight(line);
            return Ok(Way { length: dot(line, line).sqrt(), leaves: along, arrives: along, arc: None });
        };
        // The arc as `path` reads it: on the first three axes, its normal upwards (else towards -y, else +x), and seen
        // from there clockwise or not.
        let mut whole = centre.clone();
        whole.resize(from.len(), 0.0);
        let c = self.xyz(&whole);
        let (r0, r1) = (sub(a, c), sub(self.xyz(to), c));
        let (size, mut normal) = (dot(r0, r0).sqrt(), cross(r0, r1));
        let on_a_line = dot(normal, normal).sqrt() <= 1e-9 * size * dot(r1, r1).sqrt();
        if on_a_line {
            // A half turn leaves the plane open: the machine's only one, the stated one, or the first that holds it.
            let missing = self.place.iter().position(Option::is_none);
            let flat = [2, 1, 0].into_iter().find(|i| r0[*i].abs() < 1e-9 * size);
            let of = |k: usize| std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 });
            normal = missing.map(of).or(*plane).or(flat.map(of)).unwrap_or_default();
        }
        let first = self.place.iter().flatten().enumerate().all(|(k, axis)| k == *axis);
        if !first || size < 1e-6 || dot(normal, normal) == 0.0 || (on_a_line && dot(r0, r1) >= 0.0) {
            return Err(refused("error-export-arc", ""));
        }
        let normal = straight(normal);
        let view = [2, 1, 0]
            .into_iter()
            .find(|i| normal[*i].abs() > 1e-9)
            .map_or(1.0, |i| if i == 1 { -normal[i].signum() } else { normal[i].signum() });
        let normal = normal.map(|n| if *clockwise { -view * n } else { view * n });
        let angle = dot(cross(normal, r0), r1).atan2(dot(r0, r1)).rem_euclid(std::f64::consts::TAU);
        Ok(Way {
            length: angle * size,
            leaves: straight(cross(normal, r0)),
            arrives: straight(cross(normal, r1)),
            arc: Some((c, normal, angle)),
        })
    }
}

struct Way {
    length: f64,
    leaves: [f64; 3],
    arrives: [f64; 3],
    arc: Option<([f64; 3], [f64; 3], f64)>,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}

/// One statement's worth of motion, for every language.
struct Leg {
    from: Vec<f64>,
    to: Vec<f64>,
    way: Way,
    /// The tool point's speed, m/s; for a turn on the spot the turn's, rad/s.
    speed: f64,
    /// How far before the corner the robot may leave the line, and how near it then passes the corner, m; 0: it stops.
    zone: [f64; 2],
}

/// The cycle or path as a program named after `stem`.
pub(super) fn write(
    language: Language,
    stem: &str,
    entry: &'static MachineEntry,
    cfg: &Config,
    tr: &Translations,
) -> Result<String, ConfigError> {
    let machine = (entry.build)(cfg)?;
    let axes = machine.axes();
    let tool = Tool::of(axes, language)?;
    let (start, steps) = steps(entry, cfg)?;
    // The moves in space, each with its speed; then what each corner's neighbours allow.
    let mut at = start.clone();
    let mut legs: Vec<Option<Leg>> = Vec::new();
    for step in &steps {
        let Step::Move(piece, cap, _) = step else {
            legs.push(None);
            continue;
        };
        if matches!(piece, Piece::Spline(_)) {
            return Err(refused("error-export-spline", ""));
        }
        let to = end(piece).to_vec();
        let way = tool.way(&at, piece)?;
        let whole = at.iter().zip(&to).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt();
        let turned = if way.length > 0.0 { way.length } else { whole };
        let speed = match (cap, way.arc) {
            // A cap counts all axes; a circle has no others.
            (Some(cap), None) if whole > 0.0 => cap * turned / whole,
            (Some(cap), _) => *cap,
            (None, None) => tool.rate(&at, &to) * turned,
            (None, Some(_)) => tool.least(tool.place.into_iter().flatten(), |a| a.max_vel),
        };
        // Where the machine stands already nothing is to be written.
        let still = way.length == 0.0 && whole == 0.0;
        legs.push((!still).then(|| Leg {
            from: std::mem::replace(&mut at, to.clone()),
            to,
            way,
            speed,
            zone: [0.0; 2],
        }));
    }
    for k in 0..steps.len().saturating_sub(1) {
        let Step::Move(_, _, corner) = &steps[k] else { continue };
        let (Some(a), Some(b)) = (&legs[k], &legs[k + 1]) else { continue };
        // A blend that leaves the line d before the corner, as a parabola, passes it at d / 2 sin(turn / 2).
        let half = (0.5 * (1.0 - dot(a.way.arrives, b.way.leaves))).max(0.0).sqrt();
        let room = 0.5 * a.way.length.min(b.way.length);
        let d = match corner {
            Corner::Stop => continue,
            Corner::Within(e) => (2.0 * e / half.max(1e-9)).min(room),
            Corner::Early(t) => (0.5 * t * a.speed).min(room),
        };
        let near = match corner {
            Corner::Within(e) => *e,
            _ => 0.5 * d * half,
        };
        if let Some(leg) = &mut legs[k] {
            leg.zone = [d, near];
        }
    }
    let name = identifier(stem);
    let comments = header(language, entry, cfg, tr);
    let mut out = String::new();
    match language {
        Language::Krl => krl(&name, &comments, &tool, &start, &steps, &legs, &mut out),
        Language::Rapid => rapid(&name, &comments, &tool, &start, &steps, &legs, &mut out),
        Language::Gcode => gcode(&comments, &tool, &start, &steps, &legs, &mut out),
    }
    Ok(out)
}

/// A program name each controller takes: a letter, then letters, digits and underscores, 24 characters at most.
fn identifier(stem: &str) -> String {
    let clean: String =
        ascii(stem).chars().map(|c| if c.is_ascii_alphanumeric() { c.to_ascii_lowercase() } else { '_' }).collect();
    let lead = if clean.starts_with(|c: char| c.is_ascii_alphabetic()) { "" } else { "p" };
    format!("{lead}{clean}").chars().take(24).collect()
}

/// Controllers read ASCII.
fn ascii(text: &str) -> String {
    let mut out = String::new();
    for c in text.chars() {
        match c {
            'ä' => out.push_str("ae"),
            'ö' => out.push_str("oe"),
            'ü' => out.push_str("ue"),
            'Ä' => out.push_str("Ae"),
            'Ö' => out.push_str("Oe"),
            'Ü' => out.push_str("Ue"),
            'ß' => out.push_str("ss"),
            ' '..='~' => out.push(c),
            _ => out.push('?'),
        }
    }
    out
}

/// The comment every program begins with, line by line.
fn header(language: Language, entry: &MachineEntry, cfg: &Config, tr: &Translations) -> Vec<String> {
    let source = match cfg.get("path.file").ok().and_then(|f| f.as_str()) {
        Some(file) => format!("{}, {file}", entry.id),
        None => format!("{}, [[cycle.segment]]", entry.id),
    };
    let (units, frame, gripper) = match language {
        Language::Krl => ("mm, deg, m/s, deg/s, s", "$BASE, $TOOL", "$OUT[1]"),
        Language::Rapid => ("mm, mm/s, deg/s, s", "wobj0, tool0", GRIPPER),
        Language::Gcode => ("mm (G21), deg, mm/min (G94), s", "G54", "M10 / M11"),
    };
    let gears = matches!(language, Language::Krl).then(|| tr.tr("export-program-load"));
    [
        tr.tr_arg("export-program-source", &source),
        tr.tr("export-program-test").to_string(),
        tr.tr_arg("export-program-units", units),
        tr.tr_arg("export-program-frame", frame),
        tr.tr_arg("export-program-gripper", gripper),
    ]
    .into_iter()
    .chain(gears.map(str::to_string))
    .map(|line| ascii(&line))
    .collect()
}

/// mm to a tenth of a micrometre, degrees to 1e-5: never an exponent, no `-0`.
fn fixed(v: f64, digits: usize) -> String {
    let shown = format!("{v:.digits$}");
    let shown = if digits > 0 { shown.trim_end_matches('0').trim_end_matches('.') } else { &shown };
    if shown == "-0" || shown.is_empty() { "0".into() } else { shown.into() }
}

fn mm(v: f64) -> String {
    fixed(1e3 * v, 4)
}

fn krl(
    name: &str,
    comments: &[String],
    tool: &Tool,
    start: &[f64],
    steps: &[Step],
    legs: &[Option<Leg>],
    out: &mut String,
) {
    let place = |p: [f64; 3]| format!("X {}, Y {}, Z {}", mm(p[0]), mm(p[1]), mm(p[2]));
    // A, B, C: R = Rz(A) Ry(B) Rx(C).
    let pose = |pose: &[f64]| {
        let m = tool.rotation(pose);
        let [c, b, a] = super::ros::rpy_of(&m).map(|v| fixed(v.to_degrees(), 5));
        format!("{{{}, A {a}, B {b}, C {c}}}", place(tool.xyz(pose)))
    };
    let turn = tool.least(tool.turn.iter().copied(), |a| a.max_vel);
    let quick = tool.least(tool.place.into_iter().flatten(), |a| a.max_acc);
    _ = writeln!(out, "DEF {name}()");
    comments.iter().for_each(|c| _ = writeln!(out, "; {c}"));
    out.push_str(
        "INT I\n$BASE = {X 0, Y 0, Z 0, A 0, B 0, C 0}\n$TOOL = {X 0, Y 0, Z 0, A 0, B 0, C 0}\n$ADVANCE = 3\n\
         FOR I = 1 TO 6\n  $VEL_AXIS[I] = 10\n  $ACC_AXIS[I] = 10\nENDFOR\n",
    );
    _ = writeln!(out, "$ACC.CP = {}", fixed(quick, 4));
    if turn.is_finite() {
        _ = writeln!(out, "$VEL.ORI1 = {0}\n$VEL.ORI2 = {0}", fixed(turn.to_degrees(), 3));
    }
    _ = writeln!(out, "PTP {}", pose(start));
    let (mut speed, mut zone) = (String::new(), String::new());
    for (step, leg) in steps.iter().zip(legs) {
        match (step, leg) {
            (Step::Wait(s), _) => _ = writeln!(out, "WAIT SEC {}", fixed(*s, 4)),
            (Step::Grip(on), _) => _ = writeln!(out, "$OUT[1] = {}", if *on { "TRUE" } else { "FALSE" }),
            (Step::Move(..), Some(leg)) => {
                // (A turn on the spot goes at $VEL.ORI1.)
                let wanted = fixed(leg.speed, 5);
                if leg.way.length > 0.0 && wanted != speed {
                    _ = writeln!(out, "$VEL.CP = {wanted}");
                    speed = wanted;
                }
                let near = if leg.zone[0] > 0.0 { " C_DIS" } else { "" };
                let wanted = mm(leg.zone[0]);
                if leg.zone[0] > 0.0 && wanted != zone {
                    _ = writeln!(out, "$APO.CDIS = {wanted}");
                    zone = wanted;
                }
                for (aux, to, last) in halves(tool, leg) {
                    let near = if last { near } else { " C_DIS" };
                    _ = match aux {
                        Some(aux) => writeln!(out, "CIRC {{{}}}, {}{near}", place(aux), pose(&to)),
                        None => writeln!(out, "LIN {}{near}", pose(&to)),
                    };
                }
            }
            (Step::Move(..), None) => {}
        }
    }
    out.push_str("END\n");
}

/// The statements of a leg: a line, or an arc cut into pieces of at most half a turn, each with a point on its way.
fn halves(tool: &Tool, leg: &Leg) -> Vec<(Option<[f64; 3]>, Vec<f64>, bool)> {
    let Some((centre, normal, angle)) = leg.way.arc else { return vec![(None, leg.to.clone(), true)] };
    let first = sub(tool.xyz(&leg.from), centre);
    let at = |a: f64| -> [f64; 3] {
        let turned = crate::rigid::mul(&about(normal, a), first);
        std::array::from_fn(|i| centre[i] + turned[i])
    };
    // (Rounding must not cut a half turn in two.)
    let n = (angle / std::f64::consts::PI - 1e-9).ceil().max(1.0) as usize;
    let part = angle / n as f64;
    (0..n)
        .map(|k| {
            let share = (k + 1) as f64 / n as f64;
            let mut to: Vec<f64> = leg.from.iter().zip(&leg.to).map(|(a, b)| a + share * (b - a)).collect();
            let place = at((k + 1) as f64 * part);
            tool.place.iter().enumerate().for_each(|(i, axis)| {
                if let Some(axis) = axis {
                    to[*axis] = place[i];
                }
            });
            let last = k + 1 == n;
            (Some(at((k as f64 + 0.5) * part)), if last { leg.to.clone() } else { to }, last)
        })
        .collect()
}

fn rapid(
    name: &str,
    comments: &[String],
    tool: &Tool,
    start: &[f64],
    steps: &[Step],
    legs: &[Option<Leg>],
    out: &mut String,
) {
    let target = |xyz: [f64; 3], turn: &M3| {
        let q = quaternion(log(turn)).map(|v| fixed(v, 8));
        format!(
            "[[{}, {}, {}], [{}], [0, 0, 0, 0], [9E9, 9E9, 9E9, 9E9, 9E9, 9E9]]",
            mm(xyz[0]),
            mm(xyz[1]),
            mm(xyz[2]),
            q.join(", ")
        )
    };
    let pose = |pose: &[f64]| target(tool.xyz(pose), &tool.rotation(pose));
    let turn = tool.least(tool.turn.iter().copied(), |a| a.max_vel).to_degrees();
    let turn = if turn.is_finite() { turn } else { program::ORIENTATION_SPEED.to_degrees() };
    // (Not begun with the word every move begins with, which `program` looks for.)
    let lead = if name.starts_with("move") { "p" } else { "" };
    _ = writeln!(out, "MODULE {lead}{name}");
    comments.iter().for_each(|c| _ = writeln!(out, "  ! {c}"));
    out.push_str("  PROC main()\n    ConfJ\\Off;\n    ConfL\\Off;\n");
    _ = writeln!(out, "    MoveJ {}, v{}, fine, tool0;", pose(start), fixed(1e3 * APPROACH, 0));
    for (step, leg) in steps.iter().zip(legs) {
        match (step, leg) {
            (Step::Wait(s), _) => _ = writeln!(out, "    WaitTime {};", fixed(*s, 4)),
            (Step::Grip(on), _) => _ = writeln!(out, "    SetDO {GRIPPER}, {};", u8::from(*on)),
            (Step::Move(..), Some(leg)) => {
                // The predefined speeds' own leading and turning external axes, 5000 mm/s and 1000 deg/s.
                let v = if leg.way.length > 0.0 { 1e3 * leg.speed } else { 1e3 * APPROACH };
                let speed = format!("[{}, {}, 5000, 1000]", fixed(v, 3), fixed(turn, 3));
                let zone = match leg.zone[0] {
                    d if d > 0.0 => {
                        // As the predefined zones: the tool's turn within one and a half times the place's, a tenth in deg.
                        let (d, more) = (mm(d), mm(1.5 * d));
                        let deg = fixed(150.0 * leg.zone[0], 4);
                        format!("[FALSE, {d}, {more}, {more}, {deg}, {more}, {deg}]")
                    }
                    _ => "fine".into(),
                };
                for (aux, to, last) in halves(tool, leg) {
                    let zone = if last { &zone } else { "z0" };
                    _ = match aux {
                        Some(aux) => {
                            let aux = target(aux, &tool.rotation(&to));
                            writeln!(out, "    MoveC {aux}, {}, {speed}, {zone}, tool0;", pose(&to))
                        }
                        None => writeln!(out, "    MoveL {}, {speed}, {zone}, tool0;", pose(&to)),
                    };
                }
            }
            (Step::Move(..), None) => {}
        }
    }
    out.push_str("  ENDPROC\nENDMODULE\n");
}

fn gcode(comments: &[String], tool: &Tool, start: &[f64], steps: &[Step], legs: &[Option<Leg>], out: &mut String) {
    // Round brackets end a comment.
    comments.iter().for_each(|c| _ = writeln!(out, "({})", c.replace('(', "[").replace(')', "]")));
    let words = |pose: &[f64]| {
        let word = |(a, v): (&AxisInfo, &f64)| {
            let value = if a.unit == "rad" { fixed(v.to_degrees(), 5) } else { mm(*v) };
            format!(" {}{value}", a.id.to_ascii_uppercase())
        };
        tool.axes.iter().zip(pose).map(word).collect::<String>()
    };
    out.push_str("G21 G90 G94 G54 G17\nG61\n");
    _ = writeln!(out, "G1{} F{}", words(start), fixed(6e4 * APPROACH, 0));
    let (mut mode, mut plane, mut before) = ("G61".to_string(), 17, 0.0);
    for (step, leg) in steps.iter().zip(legs) {
        match (step, leg) {
            (Step::Wait(s), _) => _ = writeln!(out, "G4 P{}", fixed(*s, 4)),
            // M10 and M11: clamp and unclamp (ISO 6983-1).
            (Step::Grip(on), _) => out.push_str(if *on { "M10\n" } else { "M11\n" }),
            (Step::Move(..), Some(leg)) => {
                // A corner is rounded under the mode of the block after it: the one before it already has it, and the
                // last block of a rounded chain keeps it.
                let near = if leg.zone[1] > 0.0 { leg.zone[1] } else { before };
                before = leg.zone[1];
                let wanted = if near > 0.0 { format!("G64 P{}", mm(near)) } else { "G61".into() };
                if wanted != mode {
                    _ = writeln!(out, "{wanted}");
                    mode = wanted;
                }
                let feed = if leg.way.length > 0.0 { 6e4 * leg.speed } else { 60.0 * leg.speed.to_degrees() };
                let feed = fixed(feed, 3);
                let Some((centre, normal, _)) = leg.way.arc else {
                    _ = writeln!(out, "G1{} F{feed}", words(&leg.to));
                    continue;
                };
                // The plane whose normal the arc has: XY, ZX or YZ.
                let k = (0..3).max_by(|a, b| normal[*a].abs().total_cmp(&normal[*b].abs())).unwrap_or(2);
                let g = [19, 18, 17][k];
                if g != plane {
                    _ = writeln!(out, "G{g}");
                    plane = g;
                }
                // `Tool::of` took machines with any of the letters: an arc needs the plane's two.
                let way = if normal[k] > 0.0 { "G3" } else { "G2" };
                let from = tool.xyz(&leg.from);
                let offset: String = (0..3)
                    .filter(|i| *i != k)
                    .map(|i| format!(" {}{}", ["I", "J", "K"][i], mm(centre[i] - from[i])))
                    .collect();
                _ = writeln!(out, "{way}{}{offset} F{feed}", words(&leg.to));
            }
            (Step::Move(..), None) => {}
        }
    }
    if plane != 17 {
        out.push_str("G17\n");
    }
    out.push_str("M2\n");
}
