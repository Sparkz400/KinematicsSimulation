//! Drawings (`.dxf`, the text form) as a path: LINE, ARC, CIRCLE, LWPOLYLINE and POLYLINE with their arcs, SPLINE. Edges
//! whose ends meet become one contour; the contours are run nearest first, with rapid moves between them. Arcs stay arcs.
//! What is not read (blocks, texts, other entities) is counted and said, as are contours that do not close.
//!
//! The drawing's x and y are the machine's first two axes (x, y, or x, z on a gantry of two axes), in the workpiece's frame
//! (`frame`) where the config has one; the third axis stays at the drawing's height: 0 of the frame, without one where the
//! machine stands. The file states its unit (`$INSUNITS`); one that does not is refused until `program.dxf_unit_m` says it.

use crate::path::Piece;
use crate::program::{ProgramError, Run};
use sim_core::{Config, ConfigError};
use std::collections::HashMap;

/// How a drawing is run.
#[derive(Debug, Clone, PartialEq)]
pub struct Drawing {
    /// Metres per unit of the drawing; `None`: as the file states.
    pub unit: Option<f64>,
    /// Ends this near to each other are one point, m.
    pub join: f64,
    /// The speed along the contours, m/s; `None`: the axes' limits.
    pub speed: Option<f64>,
    /// How far the third axis lifts between two contours, m.
    pub lift: f64,
}

impl Default for Drawing {
    fn default() -> Self {
        Self { unit: None, join: 1e-5, speed: None, lift: 0.0 }
    }
}

impl Drawing {
    pub fn of(cfg: &Config) -> Result<Self, ConfigError> {
        let positive = |key: &str| if cfg.get(key).is_ok() { cfg.positive(key).map(Some) } else { Ok(None) };
        let none = Self::default();
        Ok(Self {
            unit: positive("program.dxf_unit_m")?,
            join: positive("program.dxf_join_m")?.unwrap_or(none.join),
            speed: positive("program.dxf_speed_m_s")?,
            lift: if cfg.get("program.dxf_lift_m").is_ok() { cfg.f64("program.dxf_lift_m")? } else { none.lift },
        })
    }
}

type P = [f64; 2];

/// shortcut: joining and ordering compare every edge with every other, a second at this many; upgrade with a grid of the
/// ends.
const MOST_EDGES: usize = 20_000;

#[derive(Debug, Clone, PartialEq)]
enum Step {
    Line(P),
    Arc { to: P, centre: P, clockwise: bool },
    Spline(P),
}

impl Step {
    fn to(&self) -> P {
        match self {
            Step::Line(to) | Step::Arc { to, .. } | Step::Spline(to) => *to,
        }
    }
}

/// Steps from `from` on.
#[derive(Debug, Clone, PartialEq)]
struct Edge {
    from: P,
    steps: Vec<Step>,
}

impl Edge {
    fn end(&self) -> P {
        self.steps.last().map_or(self.from, Step::to)
    }

    fn reversed(&self) -> Self {
        let mut points = vec![self.from];
        points.extend(self.steps.iter().map(Step::to));
        let steps = self.steps.iter().enumerate().rev().map(|(i, step)| match step {
            Step::Line(_) => Step::Line(points[i]),
            Step::Spline(_) => Step::Spline(points[i]),
            Step::Arc { centre, clockwise, .. } => Step::Arc { to: points[i], centre: *centre, clockwise: !clockwise },
        });
        Self { from: self.end(), steps: steps.collect() }
    }

    /// `next` run on after this one, whose end is within the join of its start: a line next to the gap is drawn to the
    /// other's end, two that are none are joined by a line.
    fn append(&mut self, next: Edge) {
        if apart(self.end(), next.from) > 1e-9 && !matches!(next.steps.first(), Some(Step::Line(_))) {
            match self.steps.last_mut() {
                Some(Step::Line(to)) => *to = next.from,
                _ => self.steps.push(Step::Line(next.from)),
            }
        }
        self.steps.extend(next.steps);
    }
}

fn apart(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// What was found in a drawing beside its contours.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Found {
    pub contours: usize,
    /// The two ends of every contour that does not close, m, in the drawing's coordinates.
    pub open: Vec<[P; 2]>,
    /// Entities not read, by their type, and how many.
    pub skipped: Vec<(String, usize)>,
}

type Pair = (usize, i32, String);

fn wrong(line: usize, key: &'static str, detail: impl Into<String>) -> ProgramError {
    ProgramError { line, key, detail: detail.into() }
}

/// The file's pairs of a code and a value, with the code's line.
fn pairs(text: &str) -> Result<Vec<Pair>, ProgramError> {
    if text.starts_with("AutoCAD Binary DXF") {
        return Err(wrong(1, "program-error-dxf", "Binary DXF"));
    }
    let mut out = Vec::new();
    let mut lines = text.lines().enumerate();
    while let Some((n, code)) = lines.next() {
        let Some((_, value)) = lines.next() else { break };
        let code = code.trim().parse().map_err(|_| wrong(n + 1, "program-error-dxf", code.trim()))?;
        out.push((n + 1, code, value.trim().to_string()));
    }
    Ok(out)
}

/// A number a drawing can have: one so large that squaring it overflows is none.
fn finite(value: &str) -> Option<f64> {
    value.parse().ok().filter(|v: &f64| v.abs() < 1e12)
}

/// One entity: its type, line and pairs.
struct Entity<'a> {
    kind: &'a str,
    line: usize,
    pairs: &'a [Pair],
}

impl Entity<'_> {
    fn all(&self, code: i32) -> Result<Vec<f64>, ProgramError> {
        let of = self.pairs.iter().filter(|p| p.1 == code);
        of.map(|(line, _, v)| finite(v).ok_or_else(|| wrong(*line, "program-error-dxf", v))).collect()
    }

    fn get(&self, code: i32) -> Result<f64, ProgramError> {
        let missing = || wrong(self.line, "program-error-dxf", format!("{} {code}", self.kind));
        self.all(code)?.first().copied().ok_or_else(missing)
    }

    fn or(&self, code: i32, default: f64) -> Result<f64, ProgramError> {
        Ok(self.all(code)?.first().copied().unwrap_or(default))
    }

    /// Whether the entity's own plane is seen from below (its extrusion is -z, as AutoCAD's mirrored arcs): its x runs the
    /// other way. Any other plane than the drawing's is refused.
    fn mirrored(&self) -> Result<bool, ProgramError> {
        let n = [self.or(210, 0.0)?, self.or(220, 0.0)?, self.or(230, 1.0)?];
        if n[0].abs() > 1e-9 || n[1].abs() > 1e-9 {
            return Err(wrong(self.line, "program-error-dxf-plane", self.kind));
        }
        Ok(n[2] < 0.0)
    }
}

/// An arc from `from` to `to` that turns by `4 atan(bulge)`, counterclockwise for a positive one.
fn bulge(from: P, to: P, bulge: f64) -> Step {
    if bulge.abs() < 1e-12 || apart(from, to) < 1e-12 {
        return Step::Line(to);
    }
    // The centre is off the chord's middle by d / 2 (1 - b^2) / (2 b), to its left.
    let off = (1.0 - bulge * bulge) / (4.0 * bulge);
    let d = [to[0] - from[0], to[1] - from[1]];
    let centre = [(from[0] + to[0]) / 2.0 - off * d[1], (from[1] + to[1]) / 2.0 + off * d[0]];
    Step::Arc { to, centre, clockwise: bulge < 0.0 }
}

/// Counterclockwise about `centre` from the angle `from` by `sweep` (rad), in arcs of at most a third of a turn, as a full
/// turn's end does not tell it from none.
fn arc(centre: P, radius: f64, from: f64, sweep: f64) -> Edge {
    let at = |angle: f64| [centre[0] + radius * angle.cos(), centre[1] + radius * angle.sin()];
    let n = (sweep / (std::f64::consts::TAU / 3.0) - 1e-9).ceil().max(1.0) as usize;
    let to = |i: usize| at(from + sweep * i as f64 / n as f64);
    Edge { from: to(0), steps: (1..=n).map(|i| Step::Arc { to: to(i), centre, clockwise: false }).collect() }
}

fn polyline(vertices: &[(P, f64)], closed: bool) -> Option<Edge> {
    let n = vertices.len();
    let steps = (0..if closed { n } else { n.checked_sub(1)? })
        .map(|i| bulge(vertices[i].0, vertices[(i + 1) % n].0, vertices[i].1))
        .collect();
    Some(Edge { from: vertices.first()?.0, steps })
}

/// A point of the B-spline of `degree` with `knots` and the homogeneous control points (weight last) at `u` (de Boor).
fn de_boor(degree: usize, knots: &[f64], control: &[[f64; 3]], u: f64) -> P {
    let last = control.len() - 1;
    let k = (degree..=last).rev().find(|k| knots[*k] <= u && knots[*k] < knots[*k + 1]).unwrap_or(degree);
    let mut d: Vec<[f64; 3]> = (0..=degree).map(|j| control[j + k - degree]).collect();
    for r in 1..=degree {
        for j in (r..=degree).rev() {
            let (low, high) = (knots[j + k - degree], knots[j + 1 + k - r]);
            let a = if high > low { (u - low) / (high - low) } else { 0.0 };
            d[j] = std::array::from_fn(|i| (1.0 - a) * d[j - 1][i] + a * d[j][i]);
        }
    }
    [d[degree][0] / d[degree][2], d[degree][1] / d[degree][2]]
}

fn spline(e: &Entity, scale: f64) -> Result<Option<Edge>, ProgramError> {
    let points = |x: i32, y: i32| -> Result<Vec<P>, ProgramError> {
        let (x, y) = (e.all(x)?, e.all(y)?);
        if x.len() != y.len() {
            return Err(wrong(e.line, "program-error-dxf", e.kind));
        }
        Ok(x.into_iter().zip(y).map(|(x, y)| [x * scale, y * scale]).collect())
    };
    let (control, knots, weights) = (points(10, 20)?, e.all(40)?, e.all(41)?);
    // The first and the last hundredth of a span are straight: they hold the curve's own direction, which the planner would
    // else bend to that of the edge it meets.
    let curve = !control.is_empty();
    let through = if !curve {
        points(11, 21)?
    } else {
        let degree = e.get(71)?;
        let whole = degree.fract() == 0.0 && (1.0..=25.0).contains(&degree);
        let n = control.len();
        // Some span of the curve's own has a length, or there is no curve.
        let rising = knots.windows(2).all(|w| w[0] <= w[1]) && knots.get(degree as usize) < knots.get(n);
        if !whole || n <= degree as usize || knots.len() != n + degree as usize + 1 || !rising {
            return Err(wrong(e.line, "program-error-dxf", e.kind));
        }
        let weight = |i: usize| if weights.len() == n { weights[i] } else { 1.0 };
        if (0..n).any(|i| weight(i) <= 0.0) {
            return Err(wrong(e.line, "program-error-dxf", e.kind));
        }
        let control: Vec<[f64; 3]> =
            control.iter().enumerate().map(|(i, [x, y])| [x * weight(i), y * weight(i), weight(i)]).collect();
        let degree = degree as usize;
        // Eight points to each span: the smooth curve laid through them is of the same degree and leaves the drawing's by
        // some 1e-5 of a span.
        let mut at: Vec<f64> = Vec::new();
        for w in knots[degree..=n].windows(2).filter(|w| w[1] > w[0]) {
            at.extend((0..8).map(|i| w[0] + (w[1] - w[0]) * i as f64 / 8.0));
        }
        at.push(knots[n]);
        let (first, last) = (at[1] - at[0], at[at.len() - 1] - at[at.len() - 2]);
        at.insert(1, knots[degree] + 0.08 * first);
        at.insert(at.len() - 1, knots[n] - 0.08 * last);
        at.into_iter().map(|u| de_boor(degree, &knots, &control, u)).collect()
    };
    let Some((from, rest)) = through.split_first() else { return Ok(None) };
    let mut steps: Vec<Step> = rest.iter().map(|p| Step::Spline(*p)).collect();
    if let (true, [first, .., last]) = (curve, &mut steps[..]) {
        (*first, *last) = (Step::Line(first.to()), Step::Line(last.to()));
    }
    Ok(Some(Edge { from: *from, steps }))
}

/// Metres per unit by `$INSUNITS`.
fn unit_of(pairs: &[Pair]) -> Option<f64> {
    let at = pairs.iter().position(|p| p.1 == 9 && p.2 == "$INSUNITS")?;
    Some(match pairs.get(at + 1)?.2.as_str() {
        "1" => 0.0254,
        "2" => 0.3048,
        "4" => 1e-3,
        "5" => 0.01,
        "6" => 1.0,
        "8" => 25.4e-9,
        "9" => 25.4e-6,
        "10" => 0.9144,
        "13" => 1e-6,
        "14" => 0.1,
        _ => return None,
    })
}

fn edges(text: &str, drawing: &Drawing) -> Result<(Vec<Edge>, Vec<(String, usize)>), ProgramError> {
    let pairs = pairs(text)?;
    let scale =
        drawing.unit.or_else(|| unit_of(&pairs)).ok_or_else(|| wrong(0, "program-error-dxf-unit", "$INSUNITS"))?;
    // The section ENTITIES, cut at every code 0.
    let section = |p: &[Pair]| p[0].1 == 0 && p[0].2 == "SECTION" && p[1].1 == 2 && p[1].2 == "ENTITIES";
    let missing = || wrong(0, "program-error-dxf", "ENTITIES");
    let from = pairs.windows(2).position(section).ok_or_else(missing)? + 2;
    let rest = &pairs[from..];
    // Without its end the file was cut off, and an unknown part of the drawing with it.
    let end = rest.iter().position(|p| p.1 == 0 && p.2 == "ENDSEC");
    let rest = &rest[..end.ok_or_else(|| wrong(0, "program-error-dxf", "ENDSEC"))?];
    let starts: Vec<usize> = (0..rest.len()).filter(|i| rest[*i].1 == 0).collect();
    let (mut out, mut skipped): (Vec<Edge>, Vec<(String, usize)>) = (Vec::new(), Vec::new());
    // Where each kind stands in `skipped`.
    let mut kinds: HashMap<&str, usize> = HashMap::new();
    // An old POLYLINE under way: its vertices follow as entities of their own.
    let mut old: Option<(Vec<(P, f64)>, bool, f64)> = None;
    for (i, &start) in starts.iter().enumerate() {
        let end = starts.get(i + 1).copied().unwrap_or(rest.len());
        let e = Entity { kind: &rest[start].2, line: rest[start].0, pairs: &rest[start + 1..end] };
        // On paper space, not in the model.
        if e.or(67, 0.0)? == 1.0 {
            continue;
        }
        let side = |mirrored: bool| if mirrored { -scale } else { scale };
        let first = out.len();
        crate::analysis::check_cancelled();
        if first > MOST_EDGES {
            return Err(wrong(e.line, "program-error-dxf-large", MOST_EDGES.to_string()));
        }
        match e.kind {
            "LINE" => {
                let point = |x, y| Ok([e.get(x)? * scale, e.get(y)? * scale]);
                out.push(Edge { from: point(10, 20)?, steps: vec![Step::Line(point(11, 21)?)] });
            }
            "ARC" | "CIRCLE" => {
                let mirrored = e.mirrored()?;
                let centre = [e.get(10)? * side(mirrored), e.get(20)? * scale];
                let radius = e.get(40)? * scale;
                if radius <= 0.0 {
                    return Err(wrong(e.line, "program-error-dxf", e.kind));
                }
                let (a, b) =
                    if e.kind == "ARC" { (e.get(50)?.to_radians(), e.get(51)?.to_radians()) } else { (0.0, 0.0) };
                let sweep = (b - a).rem_euclid(std::f64::consts::TAU);
                let sweep = if sweep < 1e-9 { std::f64::consts::TAU } else { sweep };
                // Seen from below the angles run from -x and backwards.
                let from = if mirrored { std::f64::consts::PI - a - sweep } else { a };
                out.push(arc(centre, radius, from, sweep));
            }
            "LWPOLYLINE" => {
                let mirrored = e.mirrored()?;
                let mut vertices: Vec<(P, f64)> = Vec::new();
                for (line, code, value) in e.pairs {
                    if ![10, 20, 42].contains(code) {
                        continue;
                    }
                    let v = finite(value).ok_or_else(|| wrong(*line, "program-error-dxf", value))?;
                    match (code, vertices.last_mut()) {
                        (10, _) => vertices.push(([v * side(mirrored), 0.0], 0.0)),
                        (20, Some(last)) => last.0[1] = v * scale,
                        (42, Some(last)) => last.1 = if mirrored { -v } else { v },
                        _ => {}
                    }
                }
                out.extend(polyline(&vertices, e.or(70, 0.0)? as i64 & 1 == 1));
            }
            "POLYLINE" => {
                let flags = e.or(70, 0.0)? as i64;
                // A mesh or a curve in space is none in the drawing's plane.
                if flags & (8 | 16 | 64) != 0 {
                    return Err(wrong(e.line, "program-error-dxf-plane", e.kind));
                }
                old = Some((Vec::new(), flags & 1 == 1, side(e.mirrored()?)));
                continue;
            }
            "VERTEX" => {
                if let Some((vertices, _, side)) = &mut old {
                    // Not the frame points of a fitted curve.
                    if e.or(70, 0.0)? as i64 & 16 == 0 {
                        let at = [e.get(10)? * *side, e.get(20)? * scale];
                        vertices.push((at, e.or(42, 0.0)? * side.signum()));
                    }
                }
                continue;
            }
            "SEQEND" => {
                if let Some((vertices, closed, _)) = old.take() {
                    out.extend(polyline(&vertices, closed));
                }
                continue;
            }
            "SPLINE" => out.extend(spline(&e, scale)?),
            _ => {
                let at = *kinds.entry(e.kind).or_insert(skipped.len());
                if at == skipped.len() {
                    skipped.push((e.kind.to_string(), 0));
                }
                skipped[at].1 += 1;
            }
        }
        // Points and lines of no length make no edge.
        let long = |e: &Edge| {
            let mut from = e.from;
            e.steps.iter().any(|s| apart(std::mem::replace(&mut from, s.to()), s.to()) > 1e-9)
        };
        if out.len() > first && !long(&out[first]) {
            out.truncate(first);
        }
    }
    Ok((out, skipped))
}

/// The edges joined where their ends meet.
fn contours(mut edges: Vec<Edge>, join: f64) -> Vec<Edge> {
    let mut out = Vec::new();
    edges.reverse();
    while let Some(mut contour) = edges.pop() {
        // On from its end, then back from its start.
        for _ in 0..2 {
            while apart(contour.from, contour.end()) > join {
                crate::analysis::check_cancelled();
                let end = contour.end();
                let next = edges.iter().enumerate().rev().find_map(|(i, e)| {
                    let closed = apart(e.from, e.end()) <= join;
                    let forward = apart(e.from, end) <= join;
                    (!closed && (forward || apart(e.end(), end) <= join)).then_some((i, forward))
                });
                let Some((i, forward)) = next else { break };
                let edge = edges.remove(i);
                contour.append(if forward { edge } else { edge.reversed() });
            }
            contour = contour.reversed();
        }
        out.push(contour);
    }
    out
}

/// What is in the drawing, to be said beside its path.
pub fn found(text: &str, drawing: &Drawing) -> Result<Found, ProgramError> {
    let (edges, skipped) = edges(text, drawing)?;
    let contours = contours(edges, drawing.join);
    let open = contours.iter().map(|c| [c.from, c.end()]).filter(|[a, b]| apart(*a, *b) > drawing.join).collect();
    Ok(Found { contours: contours.len(), open, skipped })
}

/// The drawing as runs from `start` (in the workpiece's coordinates) at the third axis's height `height`.
pub fn read(text: &str, start: &[f64], height: Option<f64>, drawing: &Drawing) -> Result<Vec<Run>, ProgramError> {
    if start.len() < 2 || (drawing.lift != 0.0 && height.is_none()) {
        return Err(wrong(0, "program-error-axis", if start.len() < 2 { "y" } else { "z" }));
    }
    let mut left = contours(edges(text, drawing)?.0, drawing.join);
    if left.is_empty() {
        return Err(wrong(0, "program-error-dxf-empty", String::new()));
    }
    let run = |feed: Option<f64>, pieces: Vec<Piece>| {
        let caps = feed.map_or(Vec::new(), |f| vec![f; pieces.len()]);
        Run { feed, caps, pieces, corner: None, dwell_s: 0.0 }
    };
    let pose = |p: P, up: f64| {
        let mut pose = start.to_vec();
        pose[..2].copy_from_slice(&p);
        if let Some(height) = height {
            pose[2] = height + up;
        }
        pose
    };
    let mut at = [start[0], start[1]];
    let mut here = start.to_vec();
    let (mut runs, mut rapid): (Vec<Run>, Vec<Piece>) = (Vec::new(), Vec::new());
    while !left.is_empty() {
        crate::analysis::check_cancelled();
        // The nearest start next, an open contour from whichever end is nearer.
        let near = |c: &Edge| {
            let (start, end) = (apart(at, c.from), apart(at, c.end()));
            if end < start { (end, true) } else { (start, false) }
        };
        let (i, (_, back)) =
            left.iter().map(near).enumerate().min_by(|a, b| a.1.0.total_cmp(&b.1.0)).expect("not empty");
        let mut contour = left.remove(i);
        if back {
            contour = contour.reversed();
        }
        let ways = [here[..2].try_into().unwrap_or(at), contour.from].map(|p| pose(p, drawing.lift));
        let lifted = if drawing.lift != 0.0 { &ways[..] } else { &[] };
        for to in lifted.iter().cloned().chain([pose(contour.from, 0.0)]) {
            if to.iter().zip(&here).any(|(a, b)| (a - b).abs() > 1e-9) {
                rapid.push(Piece::Line(to.clone()));
                here = to;
            }
        }
        // At the axes' limits all the way it is one run, as a path file is.
        if drawing.speed.is_some() && !rapid.is_empty() {
            runs.push(run(None, std::mem::take(&mut rapid)));
        }
        let mut pieces = std::mem::take(&mut rapid);
        pieces.extend(contour.steps.iter().map(|step| match step {
            Step::Line(to) => Piece::Line(pose(*to, 0.0)),
            Step::Spline(to) => Piece::Spline(pose(*to, 0.0)),
            Step::Arc { to, centre, clockwise } => Piece::Arc {
                to: pose(*to, 0.0),
                centre: pose(*centre, 0.0),
                clockwise: *clockwise,
                plane: height.map(|_| [0.0, 0.0, 1.0]),
            },
        }));
        (at, here) = (contour.end(), pose(contour.end(), 0.0));
        match runs.last_mut() {
            Some(last) if drawing.speed.is_none() => last.pieces.extend(pieces),
            _ => runs.push(run(drawing.speed, pieces)),
        }
    }
    if drawing.lift != 0.0 {
        let up = vec![Piece::Line(pose(at, drawing.lift))];
        match runs.last_mut() {
            Some(last) if drawing.speed.is_none() => last.pieces.extend(up),
            _ => runs.push(run(None, up)),
        }
    }
    Ok(runs)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn drawing(unit: &str, entities: &str) -> String {
        let pairs = |words: &str| words.split_whitespace().map(|w| format!("{w}\n")).collect::<String>();
        let header = format!("0 SECTION 2 HEADER 9 $INSUNITS 70 {unit} 0 ENDSEC 0 SECTION 2 BLOCKS 0 LINE 0 ENDSEC");
        pairs(&format!("{header} 0 SECTION 2 ENTITIES {entities} 0 ENDSEC 0 EOF"))
    }

    fn runs(text: &str, start: &[f64], drawing: &Drawing) -> Vec<Run> {
        read(text, start, start.get(2).copied(), drawing).unwrap()
    }

    /// The length of the pieces from `start`, and how many are arcs.
    fn length(start: &[f64], pieces: &[Piece]) -> (f64, usize) {
        let (mut here, mut sum, mut arcs) = (start.to_vec(), 0.0, 0);
        for piece in pieces {
            let to = crate::path::piece_end(piece);
            if let Piece::Arc { centre, clockwise, .. } = piece {
                let angle = |p: &[f64]| (p[1] - centre[1]).atan2(p[0] - centre[0]);
                let turn = if *clockwise { -1.0 } else { 1.0 };
                sum += (turn * (angle(to) - angle(&here))).rem_euclid(2.0 * PI)
                    * (to[0] - centre[0]).hypot(to[1] - centre[1]);
                arcs += 1;
            } else {
                sum += apart([here[0], here[1]], [to[0], to[1]]);
            }
            here = to.clone();
        }
        (sum, arcs)
    }

    /// A square of a = 100 mm with corners rounded by r = 20 mm is 4 (a - 2 r) + 2 pi r = 365.664 mm around, with four
    /// arcs: as one polyline with bulges (tan(90 degrees / 4)), and as four lines and four arcs in any order and sense.
    #[test]
    fn a_rounded_square_keeps_its_length_and_its_arcs() {
        let b = (PI / 8.0).tan();
        let corners =
            [(20, 0, 0.0), (80, 0, b), (100, 20, 0.0), (100, 80, b), (80, 100, 0.0), (20, 100, b), (0, 80, 0.0)];
        let mut one: String = "0 LWPOLYLINE 90 8 70 1".into();
        for (x, y, bulge) in corners.into_iter().chain([(0, 20, b)]) {
            one += &format!(" 10 {x} 20 {y} 42 {bulge}");
        }
        let line = |a: [i32; 2], b: [i32; 2]| format!("0 LINE 10 {} 20 {} 11 {} 21 {}", a[0], a[1], b[0], b[1]);
        let arc = |x, y, from| format!("0 ARC 10 {x} 20 {y} 40 20 50 {from} 51 {}", from + 90);
        let loose = [
            line([20, 0], [80, 0]),
            arc(80, 80, 0),
            line([100, 80], [100, 20]),
            arc(20, 20, 180),
            line([80, 100], [20, 100]),
            arc(80, 20, 270),
            line([0, 20], [0, 80]),
            arc(20, 80, 90),
        ]
        .join(" ");
        let start = [0.02, 0.0];
        for entities in [one, loose] {
            let text = drawing("4", &entities);
            let runs = runs(&text, &start, &Drawing::default());
            assert_eq!(runs.len(), 1);
            let (long, arcs) = length(&start, &runs[0].pieces);
            assert!((long - (4.0 * 0.06 + 2.0 * PI * 0.02)).abs() < 1e-9 && arcs == 4, "{long} {arcs}");
            let found = found(&text, &Drawing::default()).unwrap();
            assert_eq!(found, Found { contours: 1, open: vec![], skipped: vec![] });
        }
    }

    /// Two circles of 10 mm: the nearer first, a lift of 5 mm between them, the speed on the contours only. A gap wider than
    /// the join leaves an open contour, whose ends are said.
    #[test]
    fn contours_run_nearest_first_with_a_lift_between() {
        let text = drawing("4", "0 CIRCLE 10 300 20 0 40 10 0 CIRCLE 10 100 20 0 40 10 0 TEXT 1 a 0 TEXT 1 b");
        let how = Drawing { speed: Some(0.1), lift: 0.005, ..Drawing::default() };
        let runs = runs(&text, &[0.0, 0.0, 0.2], &how);
        let ends: Vec<Vec<f64>> =
            runs.iter().filter_map(|r| r.pieces.last()).map(|p| crate::path::piece_end(p).clone()).collect();
        assert_eq!(runs.iter().map(|r| r.feed).collect::<Vec<_>>(), [None, Some(0.1), None, Some(0.1), None]);
        for (end, expected) in ends.iter().zip([[0.11, 0.2], [0.11, 0.2], [0.31, 0.2], [0.31, 0.2], [0.31, 0.205]]) {
            assert!((end[0] - expected[0]).abs() < 1e-12 && (end[2] - expected[1]).abs() < 1e-12, "{end:?}");
        }
        let (round, arcs) = length(&ends[0], &runs[1].pieces);
        assert!((round - 2.0 * PI * 0.01).abs() < 1e-12 && arcs == 3);
        assert_eq!(found(&text, &how).unwrap().skipped, [("TEXT".to_string(), 2)]);

        let open = drawing("4", "0 LINE 10 0 20 0 11 10 21 0 0 LINE 10 10.5 20 0 11 20 21 0");
        assert_eq!(found(&open, &Drawing::default()).unwrap().contours, 2);
        let wide = found(&open, &Drawing { join: 1e-3, ..Drawing::default() }).unwrap();
        assert!(wide.contours == 1 && apart(wide.open[0][1], [0.02, 0.0]) < 1e-12, "{wide:?}");
    }

    /// Weights of a rational spline: the quarter circle with control points (1, 0), (1, 1), (0, 1) and weights 1,
    /// 1 / sqrt 2, 1 lies on the circle, every point of it.
    #[test]
    fn a_rational_spline_is_the_circle_it_stands_for() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let knots = "40 0 40 0 40 0 40 1 40 1 40 1";
        let text = drawing("6", &format!("0 SPLINE 71 2 {knots} 41 1 41 {w} 41 1 10 1 20 0 10 1 20 1 10 0 20 1"));
        let pieces = &runs(&text, &[1.0, 0.0], &Drawing::default())[0].pieces;
        assert!(pieces.len() > 8);
        for piece in pieces {
            let to = crate::path::piece_end(piece);
            assert!((to[0].hypot(to[1]) - 1.0).abs() < 1e-12, "{to:?}");
        }
        assert!(apart(pieces.last().map(crate::path::piece_end).map(|to| [to[0], to[1]]).unwrap(), [0.0, 1.0]) < 1e-12);
    }

    /// An arc drawn from below (extrusion -z) runs mirrored: centre (-10, 0), from 0 to 90 degrees there is from (0, 0)
    /// on the drawing's right to (10, 10)... seen from above, about (10, 0) from 180 down to 90 degrees.
    #[test]
    fn a_mirrored_arc_and_a_missing_unit() {
        let text = drawing("4", "0 ARC 10 -10 20 0 40 10 50 0 51 90 210 0 220 0 230 -1");
        let edge = &edges(&text, &Drawing::default()).unwrap().0[0];
        assert!(apart(edge.from, [0.01, 0.01]) < 1e-12 && apart(edge.end(), [0.0, 0.0]) < 1e-12, "{edge:?}");
        let none = drawing("0", "0 LINE 10 0 20 0 11 10 21 0");
        assert_eq!(found(&none, &Drawing::default()).unwrap_err().key, "program-error-dxf-unit");
        let said = Drawing { unit: Some(0.001), ..Drawing::default() };
        assert_eq!(edges(&none, &said).unwrap().0[0].end(), [0.01, 0.0]);
        let tilted = drawing("4", "0 CIRCLE 10 0 20 0 40 10 210 1 220 0 230 0");
        assert_eq!(found(&tilted, &said).unwrap_err().key, "program-error-dxf-plane");
        let still = "0 SPLINE 71 1 40 1 40 1 40 1 40 1 10 0 20 0 10 1 20 1";
        for broken in [
            still,
            "0 LWPOLYLINE 10 nan 20 0 10 1 20 0",
            "0 LINE 10 0",
            "0 SPLINE 71 3 10 0 20 0",
            "0 ARC 10 x 20 0 40 1 50 0 51 1",
        ] {
            assert_eq!(found(&drawing("4", broken), &said).unwrap_err().key, "program-error-dxf", "{broken}");
        }
        assert_eq!(read(&drawing("4", ""), &[0.0; 2], None, &said).unwrap_err().key, "program-error-dxf-empty");
        // Cut off between two lines, both whole.
        let two = drawing("4", "0 LINE 10 0 20 0 11 10 21 0 0 LINE 10 10 20 0 11 10 21 10");
        assert_eq!(found(&two, &said).unwrap().contours, 1);
        let cut = &two[..two.rfind("LINE").unwrap() - 2];
        assert_eq!(found(cut, &said).unwrap_err().detail, "ENDSEC");
    }
}
