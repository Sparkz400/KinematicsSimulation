//! The long lines of the 3D view: the travelled path, the planned one, and the one coloured by its run. They stay on the
//! graphics card and only what changes of them is made anew. Drawn afresh each frame (`Gizmos`), a path of ten metres
//! was a hundred thousand points a frame.

use crate::*;
use sim_app::session::TrailPoint;

/// How many of the travelled path's points one piece of its line has: with new points only the last piece is made anew.
const PIECE: usize = 2048;

/// At most so many points following one another are left out where the line does not show them.
const LEFT_OUT: usize = 8;

/// What decides which points of the path the line needs, and where it draws them: with another, it starts over.
#[derive(Clone, Copy, PartialEq)]
struct Form {
    by: ui::TrailColor,
    /// In the tube, how many times further off the plan the points are drawn.
    tube: Option<f64>,
    /// The top of the colour scale where the user fixed it.
    top: Option<f64>,
    /// How far off the path the line may be, m.
    within: f64,
}

/// How the points kept are painted: with another, every piece is painted anew.
#[derive(Clone, Copy, PartialEq)]
struct Paint {
    range: Option<(f64, f64)>,
    tolerance: Option<f64>,
    planned: bool,
    /// The colours for the colour blind (`ui::told_apart`).
    distinct: bool,
}

/// The travelled path as a line in pieces, thinned where nothing of it is lost to the eye.
#[derive(Default)]
pub struct Trail {
    form: Option<Form>,
    pieces: Vec<Piece>,
    /// The travel since the tube's last line from the plan to the path, m.
    since: f64,
}

struct Piece {
    /// The times of its first and last point, and how many it has.
    from: f64,
    to: f64,
    count: usize,
    /// The lowest and highest value its points are coloured by.
    range: (f64, f64),
    /// The points the line goes through, the first the one the piece before ends with, and those after the last of them,
    /// of which the newest ends the line for now.
    kept: Vec<TrailPoint>,
    open: Vec<TrailPoint>,
    /// Where the tube has a line from the plan to the path.
    gaps: Vec<TrailPoint>,
    /// The line and the plan's, and what they show: how, and how many points up to when.
    lines: [Option<Entity>; 3],
    shows: Option<(Paint, usize, f64)>,
}

impl Form {
    fn place(&self, p: &TrailPoint) -> [f64; 3] {
        let factor = self.tube.unwrap_or(1.0);
        std::array::from_fn(|i| p.planned[i] + (p.at[i] - p.planned[i]) * factor)
    }

    /// Whether the straight line from `a` to `b` stands for `p` too: as near as `within`, and coloured as `p` is, to a
    /// two hundredth of the colour scale.
    fn stands_for(&self, a: &TrailPoint, b: &TrailPoint, p: &TrailPoint, scale: f64) -> bool {
        let share = |a: [f64; 3], b: [f64; 3], p: [f64; 3]| {
            let (along, whole) = (0..3)
                .fold((0.0, 0.0), |(n, d), i| (n + (p[i] - a[i]) * (b[i] - a[i]), d + (b[i] - a[i]) * (b[i] - a[i])));
            if whole > 0.0 { (along / whole).clamp(0.0, 1.0) } else { 0.0 }
        };
        let off = |a: [f64; 3], b: [f64; 3], p: [f64; 3], t: f64| {
            (0..3).map(|i| (a[i] + (b[i] - a[i]) * t - p[i]).powi(2)).sum::<f64>().sqrt()
        };
        let places = [a, b, p].map(|p| self.place(p));
        let t = share(places[0], places[1], places[2]);
        let (va, vb, v) = (trail_value(a, self.by), trail_value(b, self.by), trail_value(p, self.by));
        off(places[0], places[1], places[2], t) <= self.within
            && off(a.planned, b.planned, p.planned, share(a.planned, b.planned, p.planned)) <= self.within
            && (self.by == ui::TrailColor::Plain || (va + (vb - va) * t - v).abs() <= scale / 200.0)
    }
}

impl Trail {
    /// The lowest and highest value along the path, for its colour scale.
    pub fn range(&self) -> Option<(f64, f64)> {
        self.pieces.iter().map(|p| p.range).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
    }

    /// Takes in what `points` has gained and lost since the last call; the lines of the pieces gone are in the result.
    fn follow(&mut self, points: &[TrailPoint], form: Form) -> Vec<Entity> {
        let mut gone = Vec::new();
        let end = self.pieces.last().map_or(f64::NEG_INFINITY, |p| p.to);
        let first = points.first().map_or(f64::INFINITY, |p| p.time);
        // A path begun anew starts where the last one ended or later.
        let kept = if self.form == Some(form) && first < end {
            self.pieces.partition_point(|p| p.to < first)
        } else {
            self.pieces.len()
        };
        self.pieces.drain(..kept).for_each(|p| gone.extend(p.lines.into_iter().flatten()));
        if self.pieces.is_empty() {
            self.since = f64::INFINITY;
        }
        self.form = Some(form);
        let end = self.pieces.last().map_or(f64::NEG_INFINITY, |p| p.to);
        let mut whole = self.range();
        for p in &points[points.partition_point(|p| p.time <= end)..] {
            let value = trail_value(p, form.by);
            let (low, high) = whole.map_or((value, value), |(low, high)| (low.min(value), high.max(value)));
            whole = Some((low, high));
            self.push(p, form, form.top.unwrap_or(high - low));
        }
        gone
    }

    fn push(&mut self, p: &TrailPoint, form: Form, scale: f64) {
        let value = trail_value(p, form.by);
        let last = self.pieces.last().map(|piece| *piece.open.last().unwrap_or(&piece.kept[0]));
        if self.pieces.last().is_none_or(|piece| piece.count >= PIECE) {
            self.pieces.push(Piece {
                from: p.time,
                to: p.time,
                count: 0,
                range: (value, value),
                kept: vec![last.unwrap_or(*p)],
                open: Vec::new(),
                gaps: Vec::new(),
                lines: [None; 3],
                shows: None,
            });
        }
        self.since += last.map_or(0.0, |l| (0..3).map(|i| (p.at[i] - l.at[i]).powi(2)).sum::<f64>().sqrt());
        let Some(piece) = self.pieces.last_mut() else { return };
        if form.tube.is_some() && last.is_some() && self.since >= 0.02 {
            piece.gaps.push(*p);
            self.since = 0.0;
        }
        (piece.to, piece.count) = (p.time, piece.count + 1);
        piece.range = (piece.range.0.min(value), piece.range.1.max(value));
        let from = piece.kept[piece.kept.len() - 1];
        if piece.open.len() >= LEFT_OUT || piece.open.iter().any(|o| !form.stands_for(&from, p, o, scale)) {
            piece.kept.extend(piece.open.last().copied());
            piece.open.clear();
        }
        piece.open.push(*p);
    }
}

impl Piece {
    /// The points its line goes through up to `time`, `end` being the path's last by then: it ends the line, also where it
    /// is one the line leaves out, or the live line would trail the tool by a few points and catch up in jumps.
    fn line<'a>(&'a self, time: f64, end: Option<&'a TrailPoint>) -> impl Iterator<Item = &'a TrailPoint> + Clone {
        let end = end.filter(move |p| p.time >= self.from && p.time <= self.to);
        let open = end.or_else(|| self.open.last().filter(|p| p.time <= time));
        self.kept.iter().take_while(move |p| p.time <= time).chain(open)
    }
}

/// Which of the view's lines a kept one is drawn as.
#[derive(Component, Clone, Copy)]
pub enum LineOf {
    Travelled,
    Edge,
    Plan,
    Coloured,
}

/// A kept line drawn by `paint`, in place of the one at `slot`.
fn set_line(
    slot: &mut Option<Entity>,
    of: LineOf,
    commands: &mut Commands,
    (assets, lines): (&mut Assets<GizmoAsset>, &Query<&Gizmo>),
    paint: impl FnOnce(&mut GizmoAsset),
) {
    if let Some(mut asset) = slot.and_then(|e| lines.get(e).ok()).and_then(|line| assets.get_mut(&line.handle)) {
        asset.clear();
        return paint(&mut asset);
    }
    let mut asset = GizmoAsset::default();
    paint(&mut asset);
    slot.take().into_iter().for_each(|e| commands.entity(e).despawn());
    *slot = Some(commands.spawn((Gizmo { handle: assets.add(asset), ..default() }, of)).id());
}

/// The travelled path as it has grown, and cut where the timeline is. The path of the last seconds, which a cycle
/// draws, is `draw_paths`'s.
pub fn draw(
    mut state: ResMut<State>,
    mut commands: Commands,
    mut assets: ResMut<Assets<GizmoAsset>>,
    lines: Query<&Gizmo>,
) {
    let state = &mut *state;
    let shown =
        state.model.trail.is_some() && !state.model.views.machine_hidden() && state.model.path_colours().is_none();
    let overlays = state.overlays;
    let size = state.bounds.map_or(1.0, |(low, high)| f64::from((high - low).length()));
    let form = Form {
        by: overlays.trail,
        tube: overlays.tube.then_some(state.model.exaggeration),
        top: overlays.scale,
        // A fortieth of a pixel with the machine across a thousand of them: nearer by ten times it still cannot be seen.
        within: (size / 40_000.0).max(1e-5),
    };
    let points: &[TrailPoint] = if shown { &state.trail_points } else { &[] };
    state.trail.follow(points, form).into_iter().for_each(|e| commands.entity(e).despawn());
    let by = form.by;
    let paint = Paint {
        // The scale is the whole path's (or the one fixed), so that it does not change while scrubbing.
        range: state.trail.range().filter(|_| by != ui::TrailColor::Plain).map(|r| ui::trail_scale(overlays, r)),
        tolerance: overlays.tolerance.filter(|_| by == ui::TrailColor::FollowingError),
        planned: overlays.planned,
        distinct: ui::told_apart(),
    };
    let color = |p: &TrailPoint| match paint.range {
        _ if paint.tolerance.is_some_and(|limit| trail_value(p, by) > limit) => palette(ui::over_limit()),
        Some((low, high)) => {
            let [r, g, b] = ui::trail_color(((trail_value(p, by) - low) / (high - low).max(1e-12)) as f32);
            Color::srgb(r, g, b)
        }
        None => palette(ui::measured()),
    };
    // The live view draws a moment just before the newest (`replay::Pace`): the line ends at the tool there too.
    let time = state.drawn.time;
    let end = sim_app::runs::trail_until(&state.trail_points, Some(time)).last();
    for piece in &mut state.trail.pieces {
        let shows = (paint, if piece.from <= time { piece.count } else { 0 }, time.min(piece.to));
        if piece.shows == Some(shows) {
            continue;
        }
        piece.shows = Some(shows);
        let place = |p: &TrailPoint| to_bevy(form.place(p));
        let mut lines_of = std::mem::take(&mut piece.lines);
        // Two points make a line.
        let any = shows.1 > 0 && piece.line(time, end).nth(1).is_some();
        for (slot, of, wanted) in lines_of
            .iter_mut()
            .zip([LineOf::Travelled, LineOf::Edge, LineOf::Plan])
            .zip([any, any, any && paint.planned])
            .map(|((s, o), w)| (s, o, w))
        {
            if !wanted {
                slot.take().into_iter().for_each(|e| commands.entity(e).despawn());
                continue;
            }
            set_line(slot, of, &mut commands, (&mut assets, &lines), |line| match of {
                LineOf::Edge => line.linestrip(piece.line(time, end).map(place), TRAIL_EDGE),
                LineOf::Travelled => {
                    line.linestrip_gradient(piece.line(time, end).map(|p| (place(p), color(p))));
                    // The gap itself every 2 cm of travel, from the plan to the point drawn.
                    for p in piece.gaps.iter().take_while(|p| p.time <= time) {
                        line.line(to_bevy(p.planned), place(p), GAP);
                    }
                }
                _ => line.linestrip(
                    piece.line(time, end).map(|p| to_bevy(p.planned)),
                    palette(ui::planned()).with_alpha(0.8),
                ),
            });
        }
        piece.lines = lines_of;
    }
}

/// The planned path of the path that was run, and the run's own coloured by what happened on it (`Model::path_colours`)
/// on the scale the path tab shows: made once for each.
#[allow(clippy::type_complexity)]
pub fn draw_run(
    state: Res<State>,
    mut commands: Commands,
    mut assets: ResMut<Assets<GizmoAsset>>,
    lines: Query<&Gizmo>,
    mut drawn: Local<[(Option<(usize, usize, bool)>, Option<Entity>); 2]>,
) {
    let on = !state.model.views.machine_hidden();
    let run = state.model.path_run.as_ref().filter(|_| on).map(|run| &run.scene_line).filter(|line| line.len() > 1);
    let colours = state.model.path_colours().filter(|c| on && c.points.len() > 1);
    let keys = [
        run.map(|line| (line.as_ptr() as usize, line.len(), ui::told_apart())),
        colours.as_ref().map(|c| (std::sync::Arc::as_ptr(c) as usize, c.points.len(), ui::told_apart())),
    ];
    for (i, ((key, slot), now)) in drawn.iter_mut().zip(keys).enumerate() {
        if *key == now {
            continue;
        }
        *key = now;
        if now.is_none() {
            slot.take().into_iter().for_each(|e| commands.entity(e).despawn());
            continue;
        }
        let of = [LineOf::Plan, LineOf::Coloured][i];
        set_line(slot, of, &mut commands, (&mut assets, &lines), |line| match (of, run, &colours) {
            (LineOf::Plan, Some(points), _) => {
                line.linestrip(points.iter().map(|p| to_bevy(*p)), palette(ui::planned()))
            }
            (_, _, Some(colours)) => {
                let low = colours.values.iter().copied().fold(f64::INFINITY, f64::min);
                let high = colours.values[colours.worst];
                line.linestrip_gradient(colours.points.iter().zip(&colours.values).map(|(p, v)| {
                    let [r, g, b] = ui::trail_color(((v - low) / (high - low).max(1e-12)) as f32);
                    (to_bevy(*p), Color::srgb(r, g, b))
                }));
            }
            _ => {}
        });
    }
}

/// The kept lines as wide, and as far back, as the lines drawn each frame.
pub fn look(config: Res<GizmoConfigStore>, mut lines: Query<(&mut Gizmo, &LineOf)>) {
    for (mut line, of) in &mut lines {
        let config = match of {
            LineOf::Travelled => config.config::<DefaultGizmoConfigGroup>().0,
            LineOf::Plan => config.config::<PlanLine>().0,
            LineOf::Edge => config.config::<TrailEdge>().0,
            LineOf::Coloured => config.config::<PathGizmos>().0,
        };
        if line.line_config.width != config.line.width || line.depth_bias != config.depth_bias {
            (line.line_config, line.depth_bias) = (config.line.clone(), config.depth_bias);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(i: usize) -> TrailPoint {
        // A path of straight runs and arcs of 3 cm radius, a point per millimetre, up to 0.1 mm off the plan.
        let s = i as f64 * 1e-3;
        let turn = s / 0.03;
        let at = if (i / 1500).is_multiple_of(2) { [s, 0.0, 0.0] } else { [s, 0.03 * turn.sin(), 0.03 * turn.cos()] };
        let speed = 0.5 + 0.5 * (s * 7.0).sin();
        TrailPoint { at, planned: [at[0], at[1] + 1e-4 * (s * 11.0).sin(), at[2]], speed, time: i as f64 * 1e-3 }
    }

    const FORM: Form = Form { by: ui::TrailColor::Speed, tube: None, top: None, within: 5e-5 };

    /// Every point of the path lies on the thinned line, in place and in colour, and the line has far fewer points; taken
    /// in at once or a few at a time, it is the same.
    #[test]
    fn the_thinned_line_loses_nothing_of_the_path() {
        let points: Vec<_> = (0..20_000).map(point).collect();
        let mut trail = Trail::default();
        for end in (37..points.len()).step_by(37).chain([points.len()]) {
            trail.follow(&points[..end], FORM);
        }
        let mut at_once = Trail::default();
        at_once.follow(&points, FORM);
        let line = |t: &Trail| -> Vec<TrailPoint> {
            t.pieces.iter().flat_map(|p| p.line(f64::INFINITY, None)).copied().collect()
        };
        assert_eq!(line(&trail), line(&at_once));
        let thinned = line(&trail);
        assert!(thinned.len() < points.len() / 3, "{} points", thinned.len());
        let (low, high) = trail.range().unwrap();
        assert_eq!(trail_range(&points, FORM.by), Some((low, high)));
        for p in &points {
            let after = thinned.partition_point(|k| k.time < p.time);
            let (a, b) = (&thinned[after.saturating_sub(1)], &thinned[after]);
            // Measured here, not by what thins it: from the point to the line between its neighbours.
            let off = |of: fn(&TrailPoint) -> [f64; 3]| {
                let [a, b, p] = [a, b, p].map(|p| bevy::math::DVec3::from(of(p)));
                let t = ((p - a).dot(b - a) / (b - a).length_squared().max(1e-30)).clamp(0.0, 1.0);
                (a + (b - a) * t - p).length()
            };
            let (at, planned) = (off(|p| p.at), off(|p| p.planned));
            assert!(at < 5.1e-5 && planned < 5.1e-5, "{at} and {planned} m off at {} s", p.time);
            let near = 1.01 * (high - low) / 200.0;
            assert!(p.speed > a.speed.min(b.speed) - near && p.speed < a.speed.max(b.speed) + near, "at {} s", p.time);
        }
    }

    /// With new points only the last piece changes; with the oldest gone, whole pieces go; and a path begun anew leaves
    /// nothing of the last.
    #[test]
    fn the_line_follows_the_path_piece_by_piece() {
        let points: Vec<_> = (0..3 * PIECE + 100).map(point).collect();
        let mut trail = Trail::default();
        trail.follow(&points[..3 * PIECE + 50], FORM);
        assert_eq!(trail.pieces.iter().map(|p| p.count).collect::<Vec<_>>(), [PIECE, PIECE, PIECE, 50]);
        let before: Vec<_> = trail.pieces.iter().map(|p| p.kept.len()).collect();
        trail.follow(&points[PIECE + 5..], FORM);
        assert_eq!(trail.pieces.iter().map(|p| p.count).collect::<Vec<_>>(), [PIECE, PIECE, 100]);
        assert_eq!(trail.pieces[0].kept.len(), before[1]);
        // The line has no gap between two pieces.
        for pair in trail.pieces.windows(2) {
            assert_eq!(pair[0].line(f64::INFINITY, None).last(), pair[1].line(f64::INFINITY, None).next());
        }
        // Scrubbed back, it ends at the time.
        let cut = points[2 * PIECE + 3].time;
        let end = Some(&points[2 * PIECE + 3]);
        assert_eq!(trail.pieces[1].line(cut, end).last(), end);
        assert!(trail.pieces[1].line(cut, end).all(|p| p.time <= cut));
        let later: Vec<_> = (10_000..10_010).map(point).collect();
        trail.follow(&later, FORM);
        assert_eq!(trail.pieces.iter().map(|p| p.count).collect::<Vec<_>>(), [10]);
    }
}
