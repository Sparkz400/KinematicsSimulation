//! A path as it is written: its pieces, the file they are read from, and the curves they become, with what
//! `crate::frame` places.

use super::*;
use crate::control::CommandError;
use sim_core::AxisInfo;

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Piece {
    /// Straight to this point.
    Line(Vec<f64>),
    /// On a circle around `centre` to the point `to`. `plane` is the normal of the circle's plane where the program
    /// states it (G17, G18, G19, or the three points of a MoveC): on three axes or more it tells the plane of a half turn,
    /// which start, end and centre on one line leave open. `None`: the first of the x-y, x-z and y-z planes that holds the
    /// start's radius (see `arc3`).
    Arc {
        to: Vec<f64>,
        centre: Vec<f64>,
        clockwise: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        plane: Option<[f64; 3]>,
    },
    /// On a smooth curve through this point; consecutive ones form one curve.
    Spline(Vec<f64>),
}

/// Reads a path file (format: see the top of this file). The error is the line that cannot be read.
pub fn parse(text: &str) -> Result<Vec<Piece>, String> {
    let mut pieces = Vec::new();
    for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        let fields: Vec<&str> = line.split(',').map(str::trim).collect();
        let numbers = |fields: &[&str]| {
            fields.iter().map(|v| v.parse().ok().filter(|n: &f64| n.is_finite())).collect::<Option<Vec<f64>>>()
        };
        let turn = fields[fields.len() - 1];
        let piece = match fields[0] {
            "line" if fields.len() > 1 => numbers(&fields[1..]).map(Piece::Line),
            "spline" if fields.len() > 1 => numbers(&fields[1..]).map(Piece::Spline),
            // The end and the centre: two positions each, three each, or on more axes the end's and three.
            "arc" if fields.len() >= 6 && fields.len() != 7 && (turn == "cw" || turn == "ccw") => {
                let count = fields.len() - 2;
                let split = match count {
                    4 => 2,
                    6 => 3,
                    _ => count - 3,
                };
                numbers(&fields[1..fields.len() - 1]).map(|n| Piece::Arc {
                    to: n[..split].to_vec(),
                    centre: n[split..].to_vec(),
                    clockwise: turn == "cw",
                    plane: None,
                })
            }
            _ => None,
        };
        pieces.push(piece.ok_or(line.to_string())?);
    }
    Ok(pieces)
}

/// Reads a path given as poses at times: per line the time in seconds and one position per axis, with commas between
/// them, or with semicolons and then a comma or a point in the decimals (a spreadsheet's export). Lines that
/// do not start with a number (a header, comments) are skipped. The error is the line that cannot be read, behind its
/// number.
pub fn parse_trajectory(text: &str) -> Result<Vec<(f64, Vec<f64>)>, String> {
    let mut points = Vec::new();
    // A spreadsheet's file may start with a byte order mark.
    for (n, line) in text.trim_start_matches('\u{feff}').lines().enumerate() {
        // A line of numbers kept apart by something else (blanks) is no header, nor is one that starts with "nan".
        let digits = line.trim_start().trim_start_matches(['+', '-', '.']).starts_with(|c: char| c.is_ascii_digit());
        if !digits && line.split([',', ';']).next().is_none_or(|f| f.trim().parse::<f64>().is_err()) {
            continue;
        }
        let bad = || format!("{}: {}", n + 1, line.chars().take(200).collect::<String>());
        let row = if line.contains(';') { line.replace(',', ".").replace(';', ",") } else { line.to_string() };
        let mut fields = row.split(',').map(|f| f.trim().parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(bad));
        let time = fields.next().ok_or_else(bad)??;
        let pose: Vec<f64> = fields.collect::<Result<_, _>>()?;
        points.push((time, pose));
    }
    Ok(points)
}

/// The speed, acceleration and jerk along a piece that a planner allows, run no faster than a cap.
pub(super) type Limits<'a> = dyn Fn(&Geo, f64) -> [f64; 3] + 'a;

/// The path the planners time: the pieces laid end to end from `start`, with transition curves where the
/// tolerance allows them (`blend` between lines and arcs, `ease` where a spline meets a line or an arc), and how
/// far that path is from the given one at most. `limits` are the highest speed along a piece that the planner will
/// allow, which sets how long a transition has to be, and its acceleration and jerk there. On three axes the curves between lines and arcs are laid in the
/// arcs' planes (`blend3`); paths on other numbers of axes have only lines and run as given. Corners are rounded first,
/// within the corner tolerance (`round_corners`), and chains of short lines laid as curves (`smoothed_chords`).
pub(super) fn geometry(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    limits: &Limits,
    slack: f64,
) -> Result<(Vec<Geo>, f64), CommandError> {
    geometry_fed(axes, start, pieces, &[], tolerance, limits, slack).map(|(geo, off, _)| (geo, off))
}

/// `geometry` for pieces with a speed cap each (`feeds`, see `given_fed`): and per piece of the path its cap. Each stretch
/// of pieces at one cap is shaped on its own, with the cap as a bound on its speed, so that no corner is rounded and no
/// transition curve laid across a change of the cap (at the junction the path passes at the lower cap, as `timed` has it).
pub(super) fn geometry_fed(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    feeds: &[f64],
    tolerance: impl Into<Tolerance>,
    limits: &Limits,
    slack: f64,
) -> Result<(Vec<Geo>, f64, Vec<f64>), CommandError> {
    let tolerance = tolerance.into();
    let (geo, off, caps) = given_fed(start, pieces, feeds, slack)?;
    let turning = in_tool_space(axes).then(|| axes.len() - 3);
    // A line or an arc cut into pieces is one: before the shaping, which goes by a piece's length.
    let (geo, caps) = merged(geo, caps, turning);
    let (geo, caps, moved_start) = straight_from_rest(geo, caps, turning, slack);
    let (mut out, mut shaped, mut moved, mut at) = (Vec::new(), Vec::new(), 0.0f64, 0);
    while at < geo.len() {
        let cap = caps[at];
        let end = at + caps[at..].iter().take_while(|c| same_cap(cap, **c)).count();
        let capped = |g: &Geo, most: f64| limits(g, most.min(cap));
        let (part, deviation) = shape(axes, start.len(), geo[at..end].to_vec(), tolerance, &capped);
        shaped.extend(part.iter().map(|_| cap));
        out.extend(part);
        moved = moved.max(deviation);
        at = end;
    }
    Ok((out, off.max(moved_start) + moved, shaped))
}

/// Whether the axes are a tool's place and orientation: x, y, z, rx, ry, rz, or with an axis before them (an arm on a
/// track).
fn in_tool_space(axes: &[AxisInfo]) -> bool {
    let n = axes.len();
    (6..=7).contains(&n) && axes[n - 3..].iter().map(|a| a.id).eq(["rx", "ry", "rz"])
}

/// How often the corner tolerance is halved for the tolerances `quickest_corners` tries below it, on a path of up to
/// `CORNER_TRIES_PIECES` pieces.
///
/// shortcut: fewer on a longer one (in proportion, none above 800), for the time the planning takes; there a larger
/// tolerance can be slightly slower. Try each stretch between two stops on its own if long programs need it.
const CORNER_TRIES: usize = 8;
const CORNER_TRIES_PIECES: usize = 100;

/// The path `geo` with its corners passed within `corner` the quickest way, and how far that moves it at most. What is
/// quickest for one corner (`round_corners`) or one chain (`smoothed_chords`) is an estimate and can lengthen the way of
/// the next, so whole paths are timed (`time_within`): with and without curves laid along the chains, within `corner`
/// and within the powers of two below it (fixed, so that a larger tolerance has nearly all a smaller one has: on random
/// polylines it was slower in 3 of 768 steps, by 6 ms at most), and with a stop at each corner.
fn quickest_corners(geo: Vec<Geo>, corner: f64, axes: &[AxisInfo], limits: &Limits) -> (Vec<Geo>, f64) {
    if corner <= 0.0 || geo.len() < 2 {
        return (geo, 0.0);
    }
    let power = corner.log2().ceil() as i32 - 1;
    let tries = (CORNER_TRIES * CORNER_TRIES_PIECES / geo.len()).min(CORNER_TRIES) as i32;
    let tolerances = std::iter::once(corner).chain((0..tries).map(|k| 2f64.powi(power - k)));
    let mut best: (f64, Vec<Geo>, f64) = (time_within(axes, &geo, limits), geo.clone(), 0.0);
    let none = vec![0.0; geo.len()];
    let found = roundings(&geo, corner, &none, limits);
    let mut last = [(0, 0.0); 2];
    for tolerance in tolerances {
        let mut ways = vec![round_corners(geo.clone(), tolerance, &none, &found)];
        let (laid, by) = smoothed_chords(geo.clone(), tolerance, axes, limits);
        let smoothed = by.iter().copied().fold(0.0, f64::max);
        if smoothed > 0.0 {
            let found = roundings(&laid, tolerance, &by, limits);
            let (tried, rounded) = round_corners(laid, tolerance, &by, &found);
            ways.push((tried, rounded.max(smoothed)));
        }
        for ((tried, off), last) in ways.into_iter().zip(&mut last) {
            // The same path as within the tolerance before.
            if off == 0.0 || *last == (tried.len(), off) {
                continue;
            }
            *last = (tried.len(), off);
            let time = time_within(axes, &tried, limits);
            if time < best.0 {
                best = (time, tried, off);
            }
        }
    }
    (best.1, best.2)
}

/// The pieces as given, `geo`, shaped (see `geometry`) and how far that moves them at most.
fn shape(axes: &[AxisInfo], dims: usize, mut geo: Vec<Geo>, tolerance: Tolerance, limits: &Limits) -> (Vec<Geo>, f64) {
    let Tolerance { path: tolerance, corner } = tolerance;
    let (n, tool_space) = (axes.len(), in_tool_space(axes));
    let speed = |g: &Geo| limits(g, f64::INFINITY)[0];
    // An arc's tail (the axes after x, y, z) ends in rx, ry, rz: its orientation turns by slerp (`arc_on`), also where a
    // corner next to it is rounded (`trimmed` cuts the slerp).
    if tool_space {
        for g in &mut geo {
            if let Geo::Carried { turn, .. } = g {
                *turn = Some(n - 6);
            }
        }
    }
    let (mut geo, rounded) = quickest_corners(geo, corner, axes, limits);
    // An orientation as a rotation vector turns by slerp along a line (what is left of it after its corners are
    // rounded: the rounding curves pass the rotation vector as any other axis, within the corner tolerance).
    // x, y, z, rx, ry, rz, or with an axis before them (an arm on a track).
    if tool_space {
        for g in &mut geo {
            if let Geo::Line { from, dir, length } = g {
                let to = from.iter().zip(dir.iter()).map(|(f, d)| f + *length * d).collect();
                *g = Geo::Slerp { from: from.clone(), to, length: *length, at: n - 3 };
            }
        }
    }
    if tolerance <= 0.0 {
        return (geo, rounded);
    }
    // The speeds of the pieces as given, in space: `blend3` hands `blend` the pieces in a plane's coordinates.
    let speeds: Vec<f64> = geo.iter().map(&speed).collect();
    let (geo, moved) = match dims {
        2 => blend(geo, &speeds, axes, tolerance),
        3 => blend3(geo, &speeds, axes, tolerance),
        _ => (geo, 0.0),
    };
    let (geo, eased) = ease(geo, axes, tolerance, &speed);
    // The three change different places of the path, so the largest of them counts.
    (geo, moved.max(eased).max(rounded))
}

/// How far a planned path may leave the pieces as given: `path` for the transition curves where pieces meet in their
/// direction (`profile.path_tolerance_m`), `corner` for rounding the corners (`round_corners`,
/// `profile.corner_tolerance_m`). A tolerance alone is a path tolerance, with corners stopped at.
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tolerance {
    pub path: f64,
    pub corner: f64,
}

impl From<f64> for Tolerance {
    fn from(path: f64) -> Self {
        Self { path, corner: 0.0 }
    }
}

/// The speed, acceleration and jerk along a piece within the axis limits, as `plan` times it.
pub(super) fn axis_limits(axes: &[AxisInfo]) -> impl Fn(&Geo, f64) -> [f64; 3] {
    let bounds = axis_bounds(axes);
    move |geo, cap| {
        let [v, a, j] = limits(geo, &bounds);
        [v.min(cap), a, j]
    }
}

/// How far the path that is planned for these pieces is from the pieces as given, at most: the deviation
/// the transition curves make, plus how far an arc ends off its stated end (`given`). Zero with a tolerance of
/// zero and arcs that end on their circles. For the plan within the axis limits.
pub fn deviation(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<f64, CommandError> {
    deviation_fed(axes, start, pieces, &[], tolerance, slack)
}

/// `deviation` of the path of `plan_feeds`: a feed decides which corners are rounded (`round_corners`).
pub fn deviation_fed(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    feeds: &[f64],
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<f64, CommandError> {
    Ok(geometry_fed(axes, start, pieces, feeds, tolerance, &axis_limits(axes), slack)?.1)
}

/// For an arc that is the first piece: how far its end may be off the circle through its start (the planners'
/// `slack`). A path starts at the setpoint of the machine at rest, which is where the motors stand: under belt
/// stretch and gear twist that far from the pose the file was written for. The controller passes
/// `Machine::setpoint_slack` (12 and 46 um on a gantry holding its Z axis against gravity, within this default of
/// 0.1 mm; more on the delta, whose gearboxes sag under the platform); this is for a path from a stated point.
pub const ARC_SLACK: f64 = 1e-4;
/// A first arc has to end at least this far from where the machine stands, and at least ten times the slack.
/// Nearer, a full turn (whose end is up to the slack from there) cannot be told from a short arc (a 130 um arc ran
/// as a full turn), so neither is guessed: the path is refused, and the file states the start with a `line` to it
/// first, after which the arc is no longer the first piece. The margin of ten over the slack keeps a first arc that
/// is run at most a tenth longer or shorter than the one the file means.
const FIRST_ARC: f64 = 1e-3;
/// For every later arc: how far the stated end may be off the circle through the stated end before it.
const ARC_TOLERANCE: f64 = 1e-5;

pub(crate) fn piece_end(piece: &Piece) -> &Vec<f64> {
    let (Piece::Line(to) | Piece::Arc { to, .. } | Piece::Spline(to)) = piece;
    to
}

/// The pieces laid end to end from `start`, and how far a piece ends off its stated end at most: an arc is
/// laid on the circle through where the path stands, which its stated end may miss by the tolerances above.
/// Pieces without length are left out.
#[cfg(test)]
pub(super) fn given(start: &[f64], pieces: &[Piece], slack: f64) -> Result<(Vec<Geo>, f64), CommandError> {
    given_fed(start, pieces, &[], slack).map(|(geo, off, _)| (geo, off))
}

/// `given` and per piece it returns the speed cap along the path of the piece it came from (`feeds`: one per piece,
/// none or too few: no cap, infinite), the lowest of a run of spline pieces, which is one curve.
fn given_fed<'a>(
    start: &[f64],
    pieces: &'a [Piece],
    feeds: &[f64],
    slack: f64,
) -> Result<(Vec<Geo>, f64, Vec<f64>), CommandError> {
    let bad = Err(CommandError { key: "error-path" });
    // Beyond every machine's travel, and so far that the squares and cubes of its lengths overflow.
    let far = |p: &Vec<f64>| p.iter().any(|x| x.abs() > 1e9);
    if pieces.iter().any(|p| far(piece_end(p)) || matches!(p, Piece::Arc { centre, .. } if far(centre))) {
        return Err(CommandError { key: "error-path-range" });
    }
    let (mut here, mut out): (Vec<f64>, Vec<Geo>) = (start.to_vec(), Vec::new());
    let mut caps: Vec<f64> = Vec::new();
    let feed = |from: usize, to: usize| {
        (from..to).map(|i| feeds.get(i).copied().unwrap_or(f64::INFINITY)).fold(f64::INFINITY, f64::min)
    };
    // The end the file stated last; none before the first piece, where the path stands on the machine's setpoint.
    let (mut stated, mut off): (Option<&'a Vec<f64>>, f64) = (None, 0.0);
    let mut rest = pieces;
    while let Some((piece, after)) = rest.split_first() {
        rest = after;
        let index = pieces.len() - rest.len() - 1;
        let geo = match piece {
            Piece::Spline(_) if (2..=WIDEST).contains(&here.len()) => {
                // The whole run of spline pieces is one curve; a via point given twice counts once.
                let run = 1 + rest.iter().take_while(|p| matches!(p, Piece::Spline(_))).count();
                let mut points = vec![here.clone()];
                for to in std::iter::once(piece)
                    .chain(&rest[..run - 1])
                    .filter_map(|p| if let Piece::Spline(to) = p { Some(to) } else { None })
                {
                    if to.len() != here.len() {
                        return bad;
                    }
                    if distance(to, &points[points.len() - 1]) > 1e-9 {
                        points.push(to.clone());
                    }
                }
                rest = &rest[run - 1..];
                stated = Some(piece_end(&pieces[pieces.len() - rest.len() - 1]));
                if points.len() < 2 {
                    continue;
                }
                let end = &points[points.len() - 1];
                // The direction the piece before ends with, and the one the line or arc after starts with.
                let before = out.last().and_then(|g| wide(&g.at(g.length())[1]));
                let after = match rest.first() {
                    Some(Piece::Line(to)) if to.len() == end.len() && distance(to, end) > 1e-9 => {
                        wide(&to.iter().zip(end).map(|(t, e)| (t - e) / distance(to, end)).collect::<Vec<_>>())
                    }
                    Some(Piece::Arc { centre, clockwise, .. })
                        if centre.len() == 2 && end.len() == 2 && distance(end, centre) > 1e-6 =>
                    {
                        let (turn, radius) = (if *clockwise { -1.0 } else { 1.0 }, distance(end, centre));
                        wide(&[-turn * (end[1] - centre[1]) / radius, turn * (end[0] - centre[0]) / radius])
                    }
                    Some(Piece::Arc { to, centre, clockwise, plane })
                        if end.len() >= 3
                            && to.len() == end.len()
                            && (centre.len() == 3 || centre.len() == end.len()) =>
                    {
                        arc_on(end, to, centre, *clockwise, *plane).and_then(|g| wide(&g.at(0.0)[1]))
                    }
                    _ => None,
                };
                let Some(spans) = spline(&points, before, after) else { return bad };
                here = end.clone();
                caps.extend(spans.iter().map(|_| feed(index, index + run)));
                out.extend(spans);
                continue;
            }
            Piece::Line(to) if to.len() == here.len() => {
                let length = distance(to, &here);
                Geo::Line {
                    dir: to.iter().zip(&here).map(|(t, h)| (t - h) / length).collect(),
                    from: here.clone(),
                    length,
                }
            }
            Piece::Arc { to, centre, clockwise, .. } if here.len() == 2 && to.len() == 2 && centre.len() == 2 => {
                let radius = distance(&here, centre);
                // The arc starts where the path stands and takes its radius from there. What it is, a full turn
                // or by which angle it turns, is told from the points the file states: the end stated before
                // it and its own. Only a first piece has none before it and is told from where the machine
                // stands, with the slack that needs; too near to there it is not told at all (`FIRST_ARC`).
                let (from, slack) = match stated {
                    Some(p) => (&p[..], ARC_TOLERANCE),
                    None => (&here[..], slack),
                };
                if !(radius > 1e-6 && (distance(to, centre) - distance(from, centre)).abs() < slack) {
                    return bad;
                }
                if stated.is_none() && distance(to, from) < FIRST_ARC.max(10.0 * slack) {
                    return Err(CommandError { key: "error-path-first-arc" });
                }
                let angle = |p: &[f64]| (p[1] - centre[1]).atan2(p[0] - centre[0]);
                let turn = if *clockwise { -1.0 } else { 1.0 };
                let full = distance(to, from) < 1e-9;
                let sweep = if full {
                    std::f64::consts::TAU
                } else {
                    (turn * (angle(to) - angle(from))).rem_euclid(std::f64::consts::TAU)
                };
                Geo::Arc {
                    centre: [centre[0], centre[1]],
                    radius,
                    from_angle: angle(&here),
                    turn,
                    length: sweep * radius,
                }
            }
            Piece::Arc { to, centre, clockwise, plane: Some(normal) }
                if (3..=WIDEST).contains(&here.len())
                    && to.len() == here.len()
                    && centre.len() >= 3
                    && rise(&here, to, *normal).abs() > 1e-9 =>
            {
                let Some(spans) = helix(&here, to, centre, *clockwise, *normal, slack) else { return bad };
                caps.extend(spans.iter().map(|_| feed(index, index + 1)));
                out.extend(spans);
                // A helix is thousands of spans where its radius is absurd: a short program is not to fill the memory.
                if out.len() > 1_000_000 {
                    return Err(CommandError { key: "error-path-long" });
                }
                (here, stated) = (to.clone(), Some(to));
                continue;
            }
            // The centre may carry the machine's other axes too (a program's), of which the arc takes the first three.
            Piece::Arc { to, centre, clockwise, plane }
                if here.len() >= 3 && to.len() == here.len() && (centre.len() == 3 || centre.len() == here.len()) =>
            {
                let centre = &centre[..3];
                // Its end is told from the end stated before it, as on two axes. An arc in space is never a full turn,
                // so a first arc needs no distance from where the machine stands. On more than three axes the arc is
                // on the first three, and the others go along with it (`arc_on`).
                let (from, slack) = match stated {
                    Some(p) => (&p[..], ARC_TOLERANCE),
                    None => (&here[..], slack),
                };
                if (distance(&to[..3], centre) - distance(&from[..3], centre)).abs() >= slack {
                    return bad;
                }
                let Some(geo) = arc_on(&here, to, centre, *clockwise, *plane) else { return bad };
                geo
            }
            _ => return bad,
        };
        if geo.length() > 1e-9 {
            // The next piece starts where this one really ends, so the path has no jump.
            here = geo.at(geo.length())[0].clone();
            out.push(geo);
            caps.push(feed(index, index + 1));
        }
        stated = Some(piece_end(piece));
        off = off.max(distance(&here, piece_end(piece)));
    }
    // Below a nanometre it is rounding.
    if out.is_empty() { bad } else { Ok((out, if off > 1e-9 { off } else { 0.0 }, caps)) }
}

/// How far `to` lies from `from` along a plane's normal `n` (first three axes).
fn rise(from: &[f64], to: &[f64], n: [f64; 3]) -> f64 {
    dot3(std::array::from_fn(|i| to[i] - from[i]), n) / norm3(n).max(1e-300)
}

/// A helix: the arc around `centre` in the plane of the normal `n` while the path moves evenly along `n`, as a C2 spline
/// through points on it. A cubic through points a turn of theta apart is off a circle by R theta^4 / 384, which is held to
/// 10 nm (at 15 degrees at most); beside its ends, whose directions are given, it is off by 23 nm (R 1 mm to 1 m). `None` where the end is off the start's radius by `slack` or more.
fn helix(from: &[f64], to: &[f64], centre: &[f64], clockwise: bool, n: [f64; 3], slack: f64) -> Option<Vec<Geo>> {
    let n = n.map(|v| v / norm3(n));
    let along = rise(from, to, n);
    let shifted = |p: &[f64], by: f64| -> Vec<f64> { (0..3).map(|i| p[i] + by * n[i]).collect() };
    // The arc of the start's plane.
    let (centre, flat) = (shifted(centre, rise(centre, from, n)), shifted(to, -along));
    if (distance(&flat, &centre) - distance(&from[..3], &centre)).abs() >= slack {
        return None;
    }
    let arc = arc3(&from[..3], &flat, &centre, clockwise, Some(n))?;
    let (length, radius) = (arc.length(), distance(&from[..3], &centre));
    let step = (384.0 * 1e-8 / radius).powf(0.25).min(15f64.to_radians());
    let parts = (length / radius / step).ceil().max(1.0) as usize;
    let points: Vec<Vec<f64>> = (0..=parts)
        .map(|k| {
            let share = k as f64 / parts as f64;
            let mut p = shifted(&arc.at(share * length)[0], share * along);
            p.extend(from[3..].iter().zip(&to[3..]).map(|(a, b)| a + share * (b - a)));
            if k == parts { to.to_vec() } else { p }
        })
        .collect();
    let whole = length.hypot(along);
    let direction = |s: f64| {
        let mut d: Vec<f64> = (0..3).map(|i| (arc.at(s)[1][i] * length + along * n[i]) / whole).collect();
        d.resize(from.len(), 0.0);
        wide(&d)
    };
    spline(&points, direction(0.0), direction(length))
}

/// An arc in space from `from` around `centre` towards `to`, in the plane of the three points, turning clockwise or
/// counter-clockwise as seen from the side its normal points to: the normal taken upwards (+z), for a vertical plane
/// towards the viewer (-y), for the y-z plane along +x (see the top of the file). `None` where the three points leave
/// the plane open (on one line: a half or a full turn) or the radius is nil.
fn arc3(from: &[f64], to: &[f64], centre: &[f64], clockwise: bool, plane: Option<[f64; 3]>) -> Option<Geo> {
    let at = |p: &[f64]| [p[0] - centre[0], p[1] - centre[1], p[2] - centre[2]];
    let (a, b) = (at(from), at(to));
    let radius = norm3(a);
    let mut normal = cross3(a, b);
    let mut size = norm3(normal);
    if radius < 1e-6 {
        return None;
    }
    if size < 1e-9 * radius * norm3(b) {
        // A half turn (end opposite the start) leaves the plane open: the one the program states (`plane`, which the
        // start's radius has to lie in), else the first of the x-y, x-z and y-z planes that holds the start's radius, as
        // G17 before G18 before G19 would. A full turn has no end to tell it from.
        if dot3(a, b) >= 0.0 {
            return None;
        }
        let flat = |i: usize| a[i].abs() < 1e-9 * radius;
        normal = match plane {
            Some(n) if norm3(n) > 0.0 && dot3(a, n).abs() <= 1e-9 * radius * norm3(n) => n,
            Some(_) => return None,
            None if flat(2) => [0.0, 0.0, 1.0],
            None if flat(1) => [0.0, 1.0, 0.0],
            None if flat(0) => [1.0, 0.0, 0.0],
            None => return None,
        };
        size = norm3(normal);
    }
    normal = normal.map(|x| x / size);
    let view = if normal[2].abs() > 1e-9 {
        [0.0, 0.0, 1.0]
    } else if normal[1].abs() > 1e-9 {
        [0.0, -1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    if dot3(normal, view) < 0.0 {
        normal = normal.map(|x| -x);
    }
    // Counter-clockwise seen from the normal's side turns from u towards normal x u.
    let u = a.map(|x| x / radius);
    let w = cross3(normal, u).map(|x| if clockwise { -x } else { x });
    let angle = dot3(b, w).atan2(dot3(b, u)).rem_euclid(std::f64::consts::TAU);
    Some(Geo::Arc3 { centre: [centre[0], centre[1], centre[2]], u, w, radius, length: angle * radius })
}

/// `arc3` on three axes or more: the arc on the first three (the centre has three positions), and on a machine with more
/// axes the others carried along from where the arc starts to its end, each evenly with the distance (`Geo::Carried`):
/// a SCARA's or a delta's turn, an arm's orientation in tool space.
///
/// An arm's orientation (rx, ry, rz) goes along by the quaternion slerp between its two ends, as a line's does
/// (`shape` marks the piece, `Geo::Carried::turn`): the tool turns at an even rate about one axis, which per component
/// of the rotation vector it would not.
fn arc_on(from: &[f64], to: &[f64], centre: &[f64], clockwise: bool, plane: Option<[f64; 3]>) -> Option<Geo> {
    let arc = arc3(&from[..3], &to[..3], centre, clockwise, plane)?;
    if from.len() == 3 {
        return Some(arc);
    }
    let by: Vec<f64> = to[3..].iter().zip(&from[3..]).map(|(t, f)| t - f).collect();
    let length = (arc.length().powi(2) + by.iter().map(|b| b * b).sum::<f64>()).sqrt();
    Some(Geo::Carried { arc: Box::new(arc), from: from[3..].to_vec(), by, length, turn: None })
}

/// A planned pose with what rounding has put outside an axis's range back on its end. A path that ends on the
/// end of a stroke, or runs along it, comes out of the sines and sums a few 1e-17 m beyond it, and would be
/// refused as leaving the travel range.
pub(super) fn within(axes: &[AxisInfo], mut pose: Vec<f64>) -> Vec<f64> {
    for (p, axis) in pose.iter_mut().zip(axes) {
        let inside = p.clamp(axis.min, axis.max);
        if (*p - inside).abs() < 1e-9 {
            *p = inside;
        }
    }
    pose
}

#[cfg(test)]
mod frame_tests {
    use super::*;
    use crate::frame::Frame;
    use crate::program::Run;
    use crate::rigid::{exp, log, matmul, mul, rpy};

    fn axes(ids: &[&'static str]) -> Vec<AxisInfo> {
        let unit = |id: &str| if ["x", "y", "z"].contains(&id) { "m" } else { "rad" };
        ids.iter()
            .map(|id| AxisInfo {
                id,
                key: id,
                unit: unit(id),
                min: -9.0,
                max: 9.0,
                max_vel: 1.0,
                max_acc: 1.0,
                max_jerk: 1.0,
            })
            .collect()
    }

    /// The path of placed pieces is the pieces' own path, point by point moved by hand: p' = R p + t. For a quarter, a
    /// half and three quarters of a turn, either way round, in the drawing's plane and upright to it, with the plane
    /// stated and not, in frames that turn an arc's plane over, upright and by half.
    #[test]
    fn a_placed_path_is_the_path_moved_and_turned() {
        let xyz = axes(&["x", "y", "z"]);
        let start = [0.1, 0.0, 0.0];
        let arc = |to: [f64; 3], clockwise, plane| Piece::Arc { to: to.into(), centre: vec![0.0; 3], clockwise, plane };
        let mut tried = 0;
        for turn in
            [[0.0; 3], [0.0, 0.0, 0.7], [3.0, 0.2, 0.0], [std::f64::consts::FRAC_PI_2, 0.0, 0.3], [0.0, 2.0, 1.0]]
        {
            for (to, plane) in [
                ([0.0, 0.1, 0.0], None),
                ([0.0, 0.0, 0.1], None),
                ([0.0, 0.0, 0.1], Some([0.0, 1.0, 0.0])),
                ([-0.1, 0.0, 0.0], None),
                ([-0.1, 0.0, 0.0], Some([0.0, 0.0, 1.0])),
                ([-0.1, 0.0, 0.0], Some([0.0, 1.0, 0.0])),
                ([-0.1, 0.0, 0.0], Some([0.0, -1.0, 0.0])),
            ] {
                for clockwise in [false, true] {
                    let frame = Frame { origin: [0.3, -0.2, 0.5], turn: rpy(turn) };
                    let pieces = vec![arc(to, clockwise, plane), Piece::Line(vec![0.05, 0.05, 0.05])];
                    let out = |p: &[f64]| -> Vec<f64> {
                        let v = mul(&frame.turn, [p[0], p[1], p[2]]);
                        (0..3).map(|k| v[k] + frame.origin[k]).collect()
                    };
                    let mut runs =
                        [Run { feed: None, caps: Vec::new(), pieces: pieces.clone(), corner: None, dwell_s: 0.0 }];
                    frame.place(&xyz, &start, &mut runs);
                    let (own, _) = given(&start, &pieces, 1e-6).unwrap();
                    let (placed, _) = given(&out(&start), &runs[0].pieces, 1e-6).unwrap();
                    assert_eq!(own.len(), placed.len());
                    for (a, b) in own.iter().zip(&placed) {
                        for s in [0.0, 0.3, 0.5, 1.0] {
                            let (a, b) = (out(&a.at(s * a.length())[0]), &b.at(s * b.length())[0]);
                            assert!(distance(&a, b) < 1e-9, "{turn:?} {to:?} {clockwise} {plane:?}: {a:?} {b:?}");
                        }
                    }
                    tried += 1;
                }
            }
        }
        assert_eq!(tried, 70);
    }

    /// Two axes x and z: a turn about y by 90 degrees takes the drawing's x to -z and its z to x, and an arc stays one that
    /// turns the same way. A shift along y or a turn about z leaves the machine's plane and is refused.
    #[test]
    fn two_axes_take_a_frame_in_their_plane_only() {
        let xz = axes(&["x", "z"]);
        let frame = Frame { origin: [1.0, 0.0, 0.0], turn: rpy([0.0, std::f64::consts::FRAC_PI_2, 0.0]) };
        let piece = Piece::Arc { to: vec![0.0, 0.1], centre: vec![0.0, 0.0], clockwise: false, plane: None };
        let mut runs = [Run { feed: None, caps: Vec::new(), pieces: vec![piece], corner: None, dwell_s: 0.0 }];
        frame.place(&xz, &[0.1, 0.0], &mut runs);
        let Piece::Arc { to, centre, clockwise, .. } = &runs[0].pieces[0] else { panic!() };
        assert!(distance(to, &[1.1, 0.0]) < 1e-12 && distance(centre, &[1.0, 0.0]) < 1e-12 && !clockwise);
        let back = frame.start(&xz, &[1.0, -0.1]).unwrap();
        assert!(distance(&back, &[0.1, 0.0]) < 1e-12, "{back:?}");
        for bad in [
            Frame { origin: [0.0, 0.1, 0.0], turn: rpy([0.0; 3]) },
            Frame { origin: [0.0; 3], turn: rpy([0.0, 0.0, 0.1]) },
        ] {
            assert_eq!(bad.start(&xz, &[0.0, 0.0]).unwrap_err().key, "program-error-frame");
        }
        assert!(frame.start(&axes(&["a", "b"]), &[0.0, 0.0]).is_err());
        // Pieces of another number of positions are left for the planner to refuse.
        let xyz = axes(&["x", "y", "z"]);
        for piece in [
            Piece::Arc { to: vec![0.0, 0.1], centre: vec![0.0, 0.0], clockwise: false, plane: None },
            Piece::Arc { to: vec![0.0, 0.1, 0.0], centre: vec![0.0, 0.0], clockwise: false, plane: None },
            Piece::Line(vec![0.0]),
        ] {
            let mut runs =
                [Run { feed: None, caps: Vec::new(), pieces: vec![piece.clone()], corner: None, dwell_s: 0.0 }];
            frame.place(&xyz, &[0.1, 0.0, 0.0], &mut runs);
            assert_eq!(runs[0].pieces, [piece]);
            assert!(given(&[0.1, 0.0, 0.0], &runs[0].pieces, 1e-6).is_err());
        }
    }

    /// An arm's orientation turns with the frame, R' = F R, and so does the turn of a tool with one axis about z; the time
    /// of a move stays: its cap over its length is the same in both.
    #[test]
    fn the_tool_turns_with_the_frame() {
        let arm = axes(&["x", "y", "z", "rx", "ry", "rz"]);
        let frame = Frame { origin: [0.0; 3], turn: rpy([0.4, -0.3, 1.2]) };
        let (start, to) = ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.1, 0.0, 0.0, 0.5, 0.0, 0.0]);
        let mut runs = [Run {
            feed: Some(0.2),
            caps: vec![0.2],
            pieces: vec![Piece::Line(to.to_vec())],
            corner: None,
            dwell_s: 0.0,
        }];
        frame.place(&arm, &start, &mut runs);
        let Piece::Line(placed) = &runs[0].pieces[0] else { panic!() };
        let by_hand = log(&matmul(&frame.turn, &exp([0.5, 0.0, 0.0])));
        assert!(distance(&placed[3..], &by_hand) < 1e-12);
        let first = log(&frame.turn);
        let long = (0.01 + distance(&first, &by_hand).powi(2)).sqrt();
        assert!((long / runs[0].caps[0] - distance(&start, &to) / 0.2).abs() < 1e-12);
        assert_eq!(runs[0].feed, Some(runs[0].caps[0]));

        let with_c = axes(&["x", "y", "z", "c"]);
        let flat = Frame { origin: [0.0; 3], turn: rpy([0.0, 0.0, 0.5]) };
        assert!((flat.start(&with_c, &[0.0, 0.0, 0.0, 0.7]).unwrap()[3] - 0.2).abs() < 1e-12);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// On three axes: a line and a spline point have three positions, an arc its end and its centre with three each.
    /// A quarter circle of 0.1 m in the x-z plane, from +x to +z around its centre, is counter-clockwise seen from the
    /// viewer (-y, x to the right and z up, as on a two-axis machine with x and z): 0.1 pi / 2 long, through
    /// (0.1 cos 45, 0, 0.1 sin 45) about the centre halfway; clockwise it goes the other way round, three quarters.
    /// In the x-y plane, seen from +z, from +x to +y is counter-clockwise too. An arc whose start, end and centre lie on
    /// one line (a half turn) leaves its plane open and is laid in the x-y, else x-z, else y-z plane; where none holds
    /// it, it is refused. A centre with the machine's other axes too (a program's, four axes) works as one with three.
    #[test]
    fn arcs_on_three_axes_lie_in_the_plane_of_their_points() {
        let pieces = parse(
            "line,0.1,0.0,-0.8
arc,0.0,0.0,-0.7,0.0,0.0,-0.8,ccw
arc,-0.1,0.0,-0.8,0.0,0.0,-0.8,ccw",
        )
        .unwrap();
        assert_eq!(
            pieces[1],
            Piece::Arc { to: vec![0.0, 0.0, -0.7], centre: vec![0.0, 0.0, -0.8], clockwise: false, plane: None }
        );
        let geo = given(&[0.1, 0.0, -0.9], &pieces, ARC_SLACK).unwrap().0;
        assert_eq!(geo.len(), 3);
        let quarter = std::f64::consts::FRAC_PI_2 * 0.1;
        assert!((geo[1].length() - quarter).abs() < 1e-12 && (geo[2].length() - quarter).abs() < 1e-12);
        let half = 0.1 * std::f64::consts::FRAC_1_SQRT_2;
        let [mid, dir, curve] = geo[1].at(0.5 * quarter);
        assert!(
            distance(&mid, &[half, 0.0, -0.8 + half]) < 1e-12
                && distance(&dir, &[-std::f64::consts::FRAC_1_SQRT_2, 0.0, std::f64::consts::FRAC_1_SQRT_2]) < 1e-12
        );
        // Its curvature points at the centre, 1 / r long.
        assert!(
            distance(&curve, &[-10.0 * std::f64::consts::FRAC_1_SQRT_2, 0.0, -10.0 * std::f64::consts::FRAC_1_SQRT_2])
                < 1e-9
        );
        let cw = given(&[0.1, 0.0, -0.8], &parse("arc,0.0,0.0,-0.7,0.0,0.0,-0.8,cw").unwrap(), ARC_SLACK).unwrap().0;
        assert!((cw[0].length() - 3.0 * quarter).abs() < 1e-12 && cw[0].at(cw[0].length() / 3.0)[0][2] < -0.8);
        let flat = given(&[0.1, 0.0, -0.8], &parse("arc,0.0,0.1,-0.8,0.0,0.0,-0.8,ccw").unwrap(), ARC_SLACK).unwrap().0;
        assert!((flat[0].length() - quarter).abs() < 1e-12 && flat[0].at(0.5 * quarter)[0][1] > 0.0);
        // A half turn is laid in the x-y plane (the first plane that holds the start's radius): ccw from +x passes +y;
        // one whose radius lies in no coordinate plane stays refused.
        let half =
            given(&[0.1, 0.0, -0.8], &parse("arc,-0.1,0.0,-0.8,0.0,0.0,-0.8,ccw").unwrap(), ARC_SLACK).unwrap().0;
        assert!(
            (half[0].length() - 2.0 * quarter).abs() < 1e-12
                && distance(&half[0].at(quarter)[0], &[0.0, 0.1, -0.8]) < 1e-12
        );
        let tilted = parse("arc,-0.1,-0.1,-0.9,0.0,0.0,-0.8,ccw").unwrap();
        assert_eq!(given(&[0.1, 0.1, -0.7], &tilted, ARC_SLACK).err().unwrap().key, "error-path");
        // Planned within the axis limits, the path ends where it was told.
        let points = plan(&axes3(), &[0.1, 0.0, -0.9], &pieces, 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(distance(&points[points.len() - 1].1, &[-0.1, 0.0, -0.8]) < 1e-9);
    }

    /// A program's arc on four axes has its centre with four positions too (the other axis at its start value): a quarter
    /// of 0.1 m radius is 0.1 pi / 2 long, and a half turn there is laid in the x-y plane, 0.1 pi long.
    #[test]
    fn arcs_on_four_axes_take_a_centre_with_four_positions() {
        let arc = |to: [f64; 4]| Piece::Arc {
            to: to.to_vec(),
            centre: vec![0.0, 0.0, -0.8, 0.0],
            clockwise: false,
            plane: None,
        };
        let start = [0.1, 0.0, -0.8, 0.0];
        let quarter = given(&start, &[arc([0.0, 0.1, -0.8, 0.0])], ARC_SLACK).unwrap().0;
        assert!((quarter[0].length() - 0.1 * std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        let half = given(&start, &[arc([-0.1, 0.0, -0.8, 0.0])], ARC_SLACK).unwrap().0;
        assert!((half[0].length() - 0.1 * std::f64::consts::PI).abs() < 1e-12);
    }

    #[test]
    fn a_path_file_is_read_line_by_line() {
        let pieces =
            parse("# a corner rounded off\nline, 0.5, 0.35\n\narc,0.6,0.25,0.5,0.25,cw\nline,0.6,0.05\n").unwrap();
        assert_eq!(pieces.len(), 3);
        assert_eq!(pieces[0], Piece::Line(vec![0.5, 0.35]));
        assert_eq!(
            pieces[1],
            Piece::Arc { to: vec![0.6, 0.25], centre: vec![0.5, 0.25], clockwise: true, plane: None }
        );
        assert_eq!(parse("spline, 0.7,0.2").unwrap(), [Piece::Spline(vec![0.7, 0.2])]);
        for bad in [
            "circle,1,2",
            "line",
            "line,a",
            "arc,0.6,0.25,0.5,0.25",
            "arc,0.6,0.25,0.5,0.25,left",
            "line,inf",
            "spline",
            "spline,0.5,nan",
        ] {
            assert_eq!(parse(&format!("line,0.5\n{bad}")), Err(bad.to_string()));
        }
        // An arc whose end is not on the circle through the start, an arc on one axis and a point with the
        // wrong number of positions cannot be laid out.
        let refused = |start: &[f64], text: &str| {
            plan(&axes()[..start.len()], start, &parse(text).unwrap(), 1e-3, 0.0, ARC_SLACK).unwrap_err().key
        };
        assert_eq!(refused(&[0.5, 0.35], "arc,0.6,0.26,0.5,0.25,cw"), "error-path");
        // A start up to 0.1 mm off the circle (the setpoint of a machine at rest) is run; one a millimetre off
        // is not.
        let geo = given(&[0.0999876, 0.3500458], &parse("arc,0.3,0.35,0.2,0.35,cw").unwrap(), ARC_SLACK).unwrap().0;
        assert!((geo[0].length() - std::f64::consts::PI * 0.1).abs() < 1e-4, "{} m", geo[0].length());
        assert_eq!(refused(&[0.101, 0.35], "arc,0.3,0.35,0.2,0.35,cw"), "error-path");
        assert_eq!(refused(&[0.5], "arc,0.6,0.25,0.5,0.25,cw"), "error-path");
        assert_eq!(refused(&[0.5, 0.35], "line,0.6"), "error-path");
        assert_eq!(refused(&[0.5, 0.35], ""), "error-path");
        // A spline needs two axes too, and a point with two positions.
        assert_eq!(refused(&[0.5], "spline,0.6"), "error-path");
        assert_eq!(refused(&[0.5, 0.35], "spline,0.6,0.3,0.1"), "error-path");
    }

    /// An arc with a chord below 0.1 mm ran as a full circle: "ends where it starts" was judged with the slack
    /// that only the machine's rest setpoint needs. Around (0.3, 0.25) with r = 0.1 m, from the top:
    /// (a) after a line, an arc of 0.8 mrad (chord 80 um) is 80 um long and the path stays above z = 0.3499
    /// (it went down to 0.15); an arc back to the line's end is still a full turn, 0.6283 m.
    /// (b) As the first piece an arc that ends within 1 mm of where the machine stands is refused, because a
    /// full turn cannot be told from a short arc there: a 130 um arc written from the start pose (0.1, 0.35)
    /// ran as a full turn from the rest setpoint 47 um off it. So are the full turn and an arc of 0.5 mrad; a
    /// first arc of 2 mm is run as that. With its start stated by a line first, each is what the file says:
    /// the arc of 130 um or 50 um, also from a setpoint 47 um off, and the full turn.
    /// (c) A later arc whose end is 90 um off its circle is refused (it ended 90 um short, unsaid); one 8 um
    /// off is run and the 8 um are reported, on their own and on top of what transition curves take. Four
    /// quarter turns around one centre, each stated 9 um further out than the one before, end 36 um off: every
    /// arc keeps the radius the path has, so the offsets add up, and the sum is what is reported.
    #[test]
    fn a_short_arc_is_not_a_full_turn_and_an_arc_off_its_end_is_reported() {
        let (axes, top) = (axes(), vec![0.3, 0.35]);
        let arc = |by: f64, r: f64| Piece::Arc {
            to: vec![0.3 + r * by.sin(), 0.25 + r * by.cos()],
            centre: vec![0.3, 0.25],
            clockwise: true,
            plane: None,
        };
        let lengths = |start: &[f64], pieces: &[Piece]| {
            given(start, pieces, ARC_SLACK).unwrap().0.iter().map(Geo::length).collect::<Vec<f64>>()
        };
        let short = [Piece::Line(top.clone()), arc(8e-4, 0.1), Piece::Line(vec![0.5, 0.35])];
        assert!((lengths(&[0.1, 0.35], &short)[1] - 8e-5).abs() < 1e-12, "{:?}", lengths(&[0.1, 0.35], &short));
        let lowest = plan(&axes, &[0.1, 0.35], &short, 1e-3, 0.0, ARC_SLACK)
            .unwrap()
            .iter()
            .map(|p| p.1[1])
            .fold(f64::INFINITY, f64::min);
        assert!(lowest > 0.3499, "the path goes down to z = {lowest}");
        assert_eq!(deviation(&axes, &[0.1, 0.35], &short, 0.0, ARC_SLACK).unwrap(), 0.0);
        assert!(
            (lengths(&[0.1, 0.35], &[Piece::Line(top.clone()), arc(0.0, 0.1)])[1] - std::f64::consts::TAU * 0.1).abs()
                < 1e-12
        );

        let (pose, rest) = (vec![0.1, 0.35], [0.0999876, 0.3500458]);
        let up = |by: f64| Piece::Arc {
            to: vec![0.2 - 0.1 * by.cos(), 0.35 + 0.1 * by.sin()],
            centre: vec![0.2, 0.35],
            clockwise: true,
            plane: None,
        };
        for (start, first) in [
            (&rest[..], up(1.3e-3)),
            (&rest[..], up(0.0)),
            (&pose[..], up(0.0)),
            (&top[..], arc(5e-4, 0.1)),
            (&top[..], arc(9.9e-3, 0.1)),
        ] {
            assert_eq!(
                deviation(&axes, start, std::slice::from_ref(&first), 0.0, ARC_SLACK).unwrap_err().key,
                "error-path-first-arc",
                "{first:?} from {start:?}"
            );
        }
        assert!((lengths(&rest, &[up(0.02)])[0] - 2e-3).abs() < 1e-4);
        for (by, length) in [(1.3e-3, 1.3e-4), (0.0, std::f64::consts::TAU * 0.1)] {
            let stated = lengths(&rest, &[Piece::Line(pose.clone()), up(by)]);
            assert!(stated.len() == 2 && (stated[1] - length).abs() < 1e-7, "{stated:?}");
        }
        assert!((lengths(&top, &[Piece::Line(top.clone()), arc(5e-4, 0.1)])[0] - 5e-5).abs() < 1e-12);
        let sagged = lengths(&[0.300012, 0.350046], &[Piece::Line(top.clone()), arc(5e-4, 0.1)]);
        assert!(sagged.len() == 2 && (sagged[1] - 5e-5).abs() < 1e-12, "{sagged:?}");

        let off_by = |by: f64| {
            [Piece::Line(top.clone()), arc(std::f64::consts::FRAC_PI_2, 0.1 + by), Piece::Line(vec![0.4, 0.05])]
        };
        assert_eq!(deviation(&axes, &[0.1, 0.35], &off_by(-9e-5), 0.0, ARC_SLACK).unwrap_err().key, "error-path");
        let reported = deviation(&axes, &[0.1, 0.35], &off_by(8e-6), 0.0, ARC_SLACK).unwrap();
        assert!((reported - 8e-6).abs() < 1e-12, "{reported} m reported");
        let spiral: Vec<Piece> = std::iter::once(Piece::Line(top.clone()))
            .chain((1..=4).map(|k| arc(k as f64 * std::f64::consts::FRAC_PI_2, 0.1 + 9e-6 * k as f64)))
            .collect();
        let added = deviation(&axes, &[0.1, 0.35], &spiral, 0.0, ARC_SLACK).unwrap();
        assert!((added - 3.6e-5).abs() < 1e-12, "{added} m reported");
        let blended = deviation(&axes, &[0.1, 0.35], &off_by(8e-6), 1e-4, ARC_SLACK).unwrap();
        assert!((blended - 1.08e-4).abs() < 1e-6, "{blended} m reported with transition curves");
    }

    /// A line that ends on the end of a stroke, at z = 0: its last pose came out at z = -2.8e-17, outside the
    /// range, and the controller refused the whole path. Planned poses stay within the ranges of the axes.
    #[test]
    fn a_path_onto_the_end_of_a_stroke_stays_within_the_range() {
        let axes = axes();
        let points = plan(&axes, &[0.278, 0.231], &[Piece::Line(vec![0.525, 0.0])], 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(points.iter().all(|p| p.1[1] >= 0.0), "ends at z = {:e}", points[points.len() - 1].1[1]);
        assert_eq!(points[points.len() - 1].1, [0.525, 0.0]);
        // A path that leaves the range for good is left as it is, for the controller to refuse.
        let beyond = plan(&axes, &[0.278, 0.231], &[Piece::Line(vec![0.525, -0.001])], 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(beyond[beyond.len() - 1].1[1] < -0.000_999);
    }

    /// The angle (rad) between two orientations given as rotation vectors: 2 acos |q . q'| for their quaternions.
    fn angle_between(a: &[f64], b: &[f64]) -> f64 {
        let (qa, qb) = (crate::rigid::quaternion([a[0], a[1], a[2]]), crate::rigid::quaternion([b[0], b[1], b[2]]));
        2.0 * qa.iter().zip(qb).map(|(x, y)| x * y).sum::<f64>().abs().clamp(0.0, 1.0).acos()
    }

    /// An arc in tool space whose orientation turns from (1.2, 0, 0) to (0, 1.0, 0.8) rad, about an axis that changes
    /// per component of the rotation vector: by slerp the tool turns about one fixed axis at an even rate, so the angle
    /// between its orientations at equal distances along the arc is the same all along it (a quarter circle of radius
    /// 0.1 m, 10 steps). Evenly per component of the rotation vector it would differ between the steps (by 1e-6 of a
    /// step for small turns such as (0.3, 0, 0) to (0, 0.8, 0.5); more for these).
    #[test]
    fn a_tool_space_arc_turns_the_tool_at_an_even_rate() {
        let (from, to) = ([0.1, 0.0, 0.0, 1.2, 0.0, 0.0], [0.0, 0.1, 0.0, 0.0, 1.0, 0.8]);
        let Some(Geo::Carried { arc, from: tail, by, length, .. }) = arc_on(&from, &to, &[0.0; 3], false, None) else {
            panic!("an arc")
        };
        let arm = Geo::Carried { arc, from: tail, by, length, turn: Some(0) };
        let steps: Vec<f64> = (0..10)
            .map(|k| {
                angle_between(
                    &arm.at(length * k as f64 / 10.0)[0][3..],
                    &arm.at(length * (k + 1) as f64 / 10.0)[0][3..],
                )
            })
            .collect();
        let whole = angle_between(&from[3..], &to[3..]);
        for step in &steps {
            assert!((step - whole / 10.0).abs() < 1e-9, "{steps:?} against {}", whole / 10.0);
        }
        // Per component it is not even.
        let mut line = arm.clone();
        if let Geo::Carried { turn, .. } = &mut line {
            *turn = None;
        }
        let uneven: Vec<f64> = (0..10)
            .map(|k| {
                angle_between(
                    &line.at(length * k as f64 / 10.0)[0][3..],
                    &line.at(length * (k + 1) as f64 / 10.0)[0][3..],
                )
            })
            .collect();
        assert!(uneven.iter().any(|s| (s - whole / 10.0).abs() > 1e-4), "{uneven:?}");
    }

    /// An arc on four axes: on the first three a quarter circle of 0.1 m from +x to +y (L = 0.05 pi = 0.15708 m), and the
    /// fourth (a turn) carried from 0 to 1 rad evenly with the distance along it. The piece counts the distance on all
    /// four, sqrt(L^2 + 1^2) = 1.01226, so at a share w of it the arc is at the angle w pi / 2 and the fourth axis at w:
    /// the fourth axis is linear in the arc's length. The direction has length 1, as on a line.
    #[test]
    fn a_four_axis_arc_keeps_its_fourth_axis_linear_in_the_arc_length() {
        let pieces = parse("arc,0.0,0.1,0.0,1.0,0.0,0.0,0.0,ccw").unwrap();
        assert_eq!(
            pieces[0],
            Piece::Arc { to: vec![0.0, 0.1, 0.0, 1.0], centre: vec![0.0; 3], clockwise: false, plane: None }
        );
        let (geo, off) = given(&[0.1, 0.0, 0.0, 0.0], &pieces, ARC_SLACK).unwrap();
        let length = (0.05f64 * std::f64::consts::PI).hypot(1.0);
        assert!((length - 1.01226).abs() < 1e-5 && (geo[0].length() - length).abs() < 1e-12 && off < 1e-12);
        for k in 0..=8 {
            let w = k as f64 / 8.0;
            let [pose, dir, _] = geo[0].at(w * length);
            let angle = pose[1].atan2(pose[0]);
            assert!(
                (angle - w * std::f64::consts::FRAC_PI_2).abs() < 1e-12
                    && (pose[0].hypot(pose[1]) - 0.1).abs() < 1e-12
                    && pose[2].abs() < 1e-12
                    && (pose[3] - w).abs() < 1e-12
                    && (norm(&dir) - 1.0).abs() < 1e-12,
                "at {w}: {pose:?} {dir:?}"
            );
        }
        // Planned within the limits of four axes, it ends where it was given.
        let axis =
            AxisInfo { id: "", key: "", unit: "m", min: -1.0, max: 2.0, max_vel: 1.0, max_acc: 10.0, max_jerk: 100.0 };
        let points = plan(
            &[axis.clone(), axis.clone(), axis.clone(), axis],
            &[0.1, 0.0, 0.0, 0.0],
            &pieces,
            1e-3,
            0.0,
            ARC_SLACK,
        )
        .unwrap();
        assert!(distance(&points[points.len() - 1].1, &[0.0, 0.1, 0.0, 1.0]) < 1e-12);
    }

    /// A half turn on three axes lies in the plane its piece states: from (0.1, 0, 0) to (-0.1, 0, 0) around the origin,
    /// counter-clockwise, a normal along y (seen from -y, as the path reads x-z) goes through (0, 0, 0.1) at half way
    /// (u = e_x, w = n x u = (0, -1, 0) x (1, 0, 0) = (0, 0, 1)), a normal along z through (0, 0.1, 0), which is also what
    /// the plane left out gives (the first plane holding the start's radius); a normal the start's radius is not at right
    /// angles to (z for a start at (0, 0, 0.1)) is no plane for it.
    #[test]
    fn a_half_turn_takes_the_plane_its_piece_states() {
        let half = |plane| {
            let pieces = [Piece::Arc { to: vec![-0.1, 0.0, 0.0], centre: vec![0.0; 3], clockwise: false, plane }];
            given(&[0.1, 0.0, 0.0], &pieces, ARC_SLACK).map(|(geo, _)| geo[0].at(geo[0].length() / 2.0)[0].clone())
        };
        let near = |p: Vec<f64>, q: [f64; 3]| distance(&p, &q) < 1e-12;
        assert!(near(half(Some([0.0, 1.0, 0.0])).unwrap(), [0.0, 0.0, 0.1]));
        assert!(near(half(Some([0.0, 0.0, 1.0])).unwrap(), [0.0, 0.1, 0.0]));
        assert!(near(half(None).unwrap(), [0.0, 0.1, 0.0]));
        let up = [Piece::Arc {
            to: vec![0.0, 0.0, -0.1],
            centre: vec![0.0; 3],
            clockwise: false,
            plane: Some([0.0, 0.0, 1.0]),
        }];
        assert!(given(&[0.0, 0.0, 0.1], &up, ARC_SLACK).is_err());
    }
}
