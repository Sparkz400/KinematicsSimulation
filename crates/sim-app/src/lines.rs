//! Cables, hoses and ropes: the strips the scene gives of one (`sim_core::draw::line`), each meeting the next, drawn as one
//! round line without a gap, with its fittings at its ends; and the cables a chain of links carries. What of a line stays
//! where it was is not made again.

use crate::belt::{Belt, joined};
use crate::look::{Design, Textures, Trim, design, is};
use crate::solid::{Ring, Skin, Solid};
use crate::*;

/// What a line is made of.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Jacket {
    /// A colour with a meaning, on matt paint (`look::MEANING`).
    Meaning,
    /// Laid of steel strands.
    Rope,
    /// A cable's matt sheath.
    Cable,
    /// A hose of polyurethane: smooth, and a little of it shines.
    Hose,
    /// A steel pipe.
    Pipe,
}

/// The ropes, cables and hoses among the scene's `parts`, each the places of its strips.
pub fn runs(parts: &[Part]) -> Vec<Vec<usize>> {
    joined(parts, |p| design(p, &[]) == Design::Line)
}

/// The chains of links among the scene's `parts`: links of one kind, one after the other, each at the next.
pub fn chains(parts: &[Part]) -> Vec<Vec<usize>> {
    let mut runs: Vec<Vec<usize>> = Vec::new();
    for (i, part) in parts.iter().enumerate().filter(|(_, p)| design(p, &[]) == Design::Link) {
        let long = look::size_of(part).x;
        let last = runs.last().and_then(|run| run.last()).filter(|k| **k + 1 == i).map(|k| &parts[*k]);
        let on = last.is_some_and(|p| p.id == part.id && to_bevy(p.pos).distance(to_bevy(part.pos)) < 1.6 * long);
        match runs.last_mut().filter(|_| on) {
            Some(run) => run.push(i),
            None => runs.push(vec![i]),
        }
    }
    runs
}

/// The rings a line through `points` is swept through, the strip between two of them in its colour. `soft`: between the
/// points it goes on as it bends there (a cubic through them, its slope at each the mean of the strips' either side), in as
/// many pieces as the bend needs; else straight. A corner of over 60 degrees stays one.
pub fn rings(points: &[Vec3], colours: &[Color], soft: bool) -> Vec<Ring> {
    let strips: Vec<(Vec3, f32, [f32; 4])> = points
        .windows(2)
        .zip(colours)
        .map(|(p, c)| ((p[1] - p[0]).normalize_or(Vec3::X), p[0].distance(p[1]), c.to_linear().to_f32_array()))
        .collect();
    let corner = |i: usize| strips[i - 1].0.dot(strips[i].0) < 0.5;
    let mut out = Vec::new();
    for (i, &(way, long, color)) in strips.iter().enumerate() {
        // How it leaves the point before and comes to the next.
        let mean = |j: usize| (strips[j - 1].0 + strips[j].0).normalize_or(way);
        let bent = |j: usize, inside: bool| if inside && !corner(j) { mean(j) } else { way };
        let (from, to) = (bent(i, i > 0), bent(i + 1, i + 1 < strips.len()));
        // Some five degrees a piece; the cubic bends up to three times as much near one end as on average.
        let bend = from.angle_between(way) + way.angle_between(to);
        let pieces = if soft { (bend / 0.08).ceil().clamp(1.0, 12.0) as usize } else { 1 };
        // A strip's own colour from its start: the ring where two of another colour meet is there twice.
        let first = usize::from(i > 0 && !corner(i) && strips[i - 1].2 == color);
        for k in first..=pieces {
            let t = k as f32 / pieces as f32;
            let (a, b, m, n) = (points[i], points[i + 1], from * long, to * long);
            let (t2, t3) = (t * t, t * t * t);
            let at =
                a * (2.0 * t3 - 3.0 * t2 + 1.0) + m * (t3 - 2.0 * t2 + t) + b * (3.0 * t2 - 2.0 * t3) + n * (t3 - t2);
            let along = (a - b) * (6.0 * t2 - 6.0 * t) + m * (3.0 * t2 - 4.0 * t + 1.0) + n * (3.0 * t2 - 2.0 * t);
            let (at, along) = if soft { (at, along) } else { (a.lerp(b, t), from.lerp(to, t)) };
            out.push(Ring { at, along: along.normalize_or(way), color });
        }
    }
    out
}

/// What a line is drawn from.
#[derive(PartialEq, Clone)]
struct Way {
    points: Vec<Vec3>,
    colours: Vec<Color>,
    radius: f32,
    jacket: Jacket,
    /// The radius it is drawn with, and how much of it is to be seen (`thin`).
    drawn: (f32, f32),
    sides: usize,
}

/// A line on screen: its entity and mesh, its two fittings, and what it was last drawn from.
pub struct Drawn {
    entity: Entity,
    mesh: Handle<Mesh>,
    ends: [Option<Entity>; 2],
    way: Way,
    /// Where it stands (`frame`): the mesh is made about it.
    frame: Transform,
    /// Whether it stands drawn out (`Drawn::stretched`) and so not as `way` has it.
    out: bool,
}

/// The frame of a line: at its start, y towards its end, turned from `last` the shortest way. A line's mesh is made anew
/// wherever its points went; that its frame went with its two ends gives the picture motion vectors, right to the side it
/// moves to, without which the smoothing over time (`Overlays::steady`) wipes a thin rope out.
fn frame(way: &Way, last: Quat) -> Transform {
    let (start, end) = (way.points[0], way.points[way.points.len() - 1]);
    let turn = Quat::from_rotation_arc(last * Vec3::Y, (end - start).normalize_or(last * Vec3::Y));
    Transform::from_translation(start).with_rotation((turn * last).normalize())
}

fn back(frame: &Transform) -> Transform {
    Transform::from_matrix(frame.to_matrix().inverse())
}

/// What every line shares: the jackets' materials and the fittings, made for a line 1 m thick (half).
pub struct Kit {
    /// Each as it is, and to be seen through where it is thinner than a line on screen (`thin`).
    jackets: std::collections::HashMap<(Jacket, bool), Handle<StandardMaterial>>,
    fittings: std::collections::HashMap<Jacket, Vec<(Skin, Handle<Mesh>)>>,
    /// A line nobody sees. Bevy keeps meshes of like vertices in one buffer and throws it away with the last of them: where
    /// every line moved, it was made anew for each picture.
    _still: Handle<Mesh>,
}

impl Kit {
    fn new(textures: &Textures, meshes: &mut Assets<Mesh>, materials: &mut Assets<StandardMaterial>) -> Self {
        let jackets = [
            (Jacket::Meaning, look::MEANING),
            (Jacket::Rope, look::ROPE),
            (Jacket::Cable, look::SHEATH),
            (Jacket::Hose, look::TUBING),
            (Jacket::Pipe, look::PIPE),
        ];
        let jackets = jackets.into_iter().flat_map(|(jacket, finish)| {
            [false, true].map(|faint| {
                let alpha_mode = if faint { AlphaMode::Blend } else { AlphaMode::Opaque };
                let mut material = StandardMaterial { alpha_mode, ..default() };
                finish.apply(&mut material, textures);
                ((jacket, faint), material)
            })
        });
        let jackets = jackets.map(|(key, material)| (key, materials.add(material))).collect();
        let mut made = |pieces: solid::Pieces| -> Vec<(Skin, Handle<Mesh>)> {
            pieces.into_iter().map(|(skin, solid)| (skin, meshes.add(solid.mesh()))).collect()
        };
        let fittings = [(Jacket::Cable, made(solid::gland())), (Jacket::Hose, made(solid::push_in()))];
        let still = Way {
            points: vec![Vec3::ZERO, Vec3::Y],
            colours: vec![Color::WHITE],
            radius: 1.0,
            jacket: Jacket::Rope,
            drawn: (1.0, 1.0),
            sides: 14,
        };
        let _still = meshes.add(mesh(&still, &Transform::IDENTITY));
        Self { jackets, fittings: fittings.into(), _still }
    }

    fn jacket(&self, way: &Way) -> Handle<StandardMaterial> {
        self.jackets[&(way.jacket, way.drawn.1 < 1.0)].clone()
    }
}

/// The colour a line's strip `k` is drawn in, and whether it has a meaning: `sync_scene` has worked both out.
fn colour(state: &State, k: usize) -> (Color, bool) {
    state.tints.get(k).copied().unwrap_or((Color::WHITE, false))
}

/// Draws the lines of the scene shown, each where its strips are now, and the cables in its chains.
#[allow(clippy::too_many_arguments)]
pub fn sync_lines(
    state: Res<State>,
    mut commands: Commands,
    (textures, seen): (Res<Textures>, Res<thin::Seen>),
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut kit: Local<Option<Kit>>,
    mut drawn: Local<Vec<Drawn>>,
    mut lines: Query<&mut Belt>,
    mut places: Query<&mut Transform, Or<(With<Trim>, With<Belt>)>>,
    cad: Query<(), With<CadPart>>,
) {
    let parts = &state.drawn.parts;
    let own = |run: &Vec<usize>| !state.parts.get(run[0]).is_some_and(|(entity, _)| cad.contains(*entity));
    let mut wanted: Vec<(Vec<usize>, Way, [bool; 2])> = Vec::new();
    // Nothing before the parts themselves are drawn (`sync_scene`).
    if state.parts.len() == parts.len() {
        let plugs: Vec<Vec3> =
            parts.iter().filter(|p| design(p, &[]) == Design::Plug).map(|p| to_bevy(p.pos)).collect();
        for run in runs(parts).into_iter().filter(own) {
            let mut points = vec![to_bevy(parts[run[0]].pos)];
            points.extend(run.iter().filter_map(|k| match &parts[*k].shape {
                Shape::Segment { to, .. } => Some(to_bevy(*to)),
                _ => None,
            }));
            let (colours, meant): (Vec<Color>, Vec<bool>) = run.iter().map(|&k| colour(&state, k)).unzip();
            let jacket = match &parts[run[0]] {
                _ if meant.contains(&true) => Jacket::Meaning,
                part if is(part, &["hose"]) => Jacket::Hose,
                part if is(part, &["pipe"]) => Jacket::Pipe,
                part if is(part, &["cable"]) => Jacket::Cable,
                _ => Jacket::Rope,
            };
            // A fitting at each end but where it has a connector of its own.
            let free = |end: Option<&Vec3>| end.is_some_and(|e| plugs.iter().all(|p| p.distance(*e) > 0.01));
            let fitted = [free(points.first()), free(points.last())];
            let radius = look::size_of(&parts[run[0]]).x / 2.0;
            wanted.push((run, Way { points, colours, radius, jacket, drawn: (radius, 1.0), sides: 14 }, fitted));
        }
        for run in chains(parts).into_iter().filter(own) {
            // Where its links' colour means something, the cables' own would seem to as well.
            let meant = run.iter().all(|&k| colour(&state, k).1);
            let tint = meant.then(|| colour(&state, run[0]).0);
            wanted.extend(carried(parts, &run).map(|mut way| {
                if let Some(tint) = tint {
                    (way.colours, way.jacket) = (vec![tint; way.colours.len()], Jacket::Meaning);
                }
                (run.clone(), way, [false; 2])
            }));
        }
    }
    for (_, way, _) in &mut wanted {
        way.sides = seen.sides(&way.points, way.radius);
        way.drawn = seen.line(way.points[way.points.len() / 2], way.radius);
    }
    let kit = kit.get_or_insert_with(|| Kit::new(&textures, &mut meshes, &mut materials));
    let kept = wanted.len().min(drawn.len());
    for old in drawn.drain(kept..) {
        commands.entity(old.entity).despawn();
    }
    for (i, (run, way, fitted)) in wanted.into_iter().enumerate() {
        // Another kind of line, or one that got or lost a fitting, is drawn anew.
        if drawn
            .get(i)
            .is_some_and(|d| d.way.jacket != way.jacket || d.ends.map(|e| e.is_some()) != has(kit, &way, fitted))
        {
            commands.entity(drawn[i].entity).despawn();
            let line = spawn(&mut commands, kit, &textures, &mut meshes, run, way, fitted);
            drawn[i] = line;
            continue;
        }
        let Some(old) = drawn.get_mut(i) else {
            drawn.push(spawn(&mut commands, kit, &textures, &mut meshes, run, way, fitted));
            continue;
        };
        if let Ok(mut line) = lines.get_mut(old.entity) {
            line.set_if_neq(Belt(run));
        }
        if let Some(stretched) = old.stretched(&way) {
            // A straight rope is its cylinder drawn out: nothing goes to the graphics card but where it is.
            (old.frame, old.out) = (Transform { scale: Vec3::ONE, ..stretched }, true);
            if let Ok(mut place) = places.get_mut(old.entity) {
                place.set_if_neq(stretched);
            }
            continue;
        }
        if old.out || !old.way.seems(&way, &seen) {
            (old.frame, old.out) = (frame(&way, old.frame.rotation), false);
            if let Ok(mut place) = places.get_mut(old.entity) {
                *place = old.frame;
            }
            let _ = meshes.insert(&old.mesh, mesh(&way, &old.frame));
            // Its box moved with it, by which the camera decides what it sees.
            commands.entity(old.entity).remove::<bevy::camera::primitives::Aabb>();
            for (end, at) in old.ends.iter().zip(fitting(&way, &old.frame)) {
                if let Some(mut place) = end.and_then(|e| places.get_mut(e).ok()) {
                    *place = at;
                }
            }
            if (old.way.drawn.1 < 1.0) != (way.drawn.1 < 1.0) {
                commands.entity(old.entity).insert(MeshMaterial3d(kit.jacket(&way)));
            }
            old.way = way;
        }
    }
}

impl Way {
    /// Its length where it is one straight round bar in one colour, whose skin shows no fittings' places.
    fn straight(&self) -> Option<f32> {
        let (start, end) = (self.points[0], self.points[self.points.len() - 1]);
        let way = (end - start).try_normalize()?;
        let on = |p: &Vec3| (*p - start).reject_from_normalized(way).length() < 0.02 * self.radius;
        (self.jacket == Jacket::Rope
            && self.colours.iter().all(|c| *c == self.colours[0])
            && self.points.iter().all(on))
        .then(|| start.distance(end))
    }

    /// Whether nobody could tell a line drawn as this one from `other`.
    fn seems(&self, other: &Way, seen: &thin::Seen) -> bool {
        let as_thick = |a: f32, b: f32| (a - b).abs() <= 0.01 * b;
        (self.jacket, self.sides, self.radius) == (other.jacket, other.sides, other.radius)
            && as_thick(self.drawn.0, other.drawn.0)
            && as_thick(self.drawn.1, other.drawn.1)
            && (self.drawn.1 < 1.0) == (other.drawn.1 < 1.0)
            && crate::belt::alike(&self.colours, &other.colours)
            && crate::belt::stayed(&self.points, &other.points, seen)
    }
}

impl Drawn {
    /// Where the line as it was made goes to be drawn as the straight line `way`: moved, and stretched along and across by no
    /// more than leaves its strands as they were. None where it has to be made anew.
    fn stretched(&self, way: &Way) -> Option<Transform> {
        let made = &self.way;
        let scale =
            Vec3::new(way.drawn.0 / made.drawn.0, way.straight()? / made.straight()?, way.drawn.0 / made.drawn.0);
        let near = scale.cmpge(Vec3::splat(0.8)).all() && scale.cmple(Vec3::splat(1.25)).all();
        let as_faint = (way.drawn.1 - made.drawn.1).abs() < 0.02 && (way.drawn.1 < 1.0) == (made.drawn.1 < 1.0);
        let alike = crate::belt::alike(&way.colours[..1], &made.colours[..1]);
        (near && as_faint && alike && way.sides == made.sides && self.ends == [None; 2])
            .then(|| frame(way, self.frame.rotation).with_scale(scale))
    }
}

/// Which ends of a line get a fitting: the `fitted` ones of a kind that has any.
fn has(kit: &Kit, way: &Way, fitted: [bool; 2]) -> [bool; 2] {
    fitted.map(|f| f && kit.fittings.contains_key(&way.jacket))
}

/// The mesh of a line about its frame. A rope runs straight between its points; what bends goes on bending between them.
fn mesh(way: &Way, frame: &Transform) -> Mesh {
    let mut line = Solid::new(Vec3::Y);
    let (radius, share) = way.drawn;
    let colours: Vec<Color> = way.colours.iter().map(|c| c.with_alpha(share)).collect();
    line.sweep(&rings(&way.points, &colours, way.jacket != Jacket::Rope), radius, way.sides);
    line.moved(back(frame)).mesh()
}

/// Where the fittings at a line's two ends stand in its frame, y along it from the end.
fn fitting(way: &Way, frame: &Transform) -> [Transform; 2] {
    let n = way.points.len();
    let at = |end: Vec3, next: Vec3| {
        let turn = Quat::from_rotation_arc(Vec3::Y, (next - end).normalize_or(Vec3::Y));
        back(frame) * Transform::from_translation(end).with_rotation(turn).with_scale(Vec3::splat(way.radius))
    };
    [at(way.points[0], way.points[1]), at(way.points[n - 1], way.points[n - 2])]
}

fn spawn(
    commands: &mut Commands,
    kit: &Kit,
    textures: &Textures,
    meshes: &mut Assets<Mesh>,
    run: Vec<usize>,
    way: Way,
    fitted: [bool; 2],
) -> Drawn {
    let frame = frame(&way, Quat::IDENTITY);
    let handle = meshes.add(mesh(&way, &frame));
    let material = MeshMaterial3d(kit.jacket(&way));
    let shown = (frame, Visibility::default());
    let entity = commands.spawn((Belt(run), Mesh3d(handle.clone()), material, shown)).id();
    let mut ends = [None; 2];
    for ((end, at), on) in ends.iter_mut().zip(fitting(&way, &frame)).zip(has(kit, &way, fitted)) {
        if on {
            let fitting = commands.spawn((Trim, at, Visibility::default(), ChildOf(entity))).id();
            for (skin, mesh) in &kit.fittings[&way.jacket] {
                let piece = (Mesh3d(mesh.clone()), MeshMaterial3d(textures.skin(*skin)));
                commands.spawn((piece, ChildOf(fitting)));
            }
            *end = Some(fitting);
        }
    }
    Drawn { entity, mesh: handle, ends, way, frame, out: false }
}

/// What a chain carries, side by side in its links: two cables and a hose between them.
fn carried(parts: &[Part], run: &[usize]) -> impl Iterator<Item = Way> {
    let half = look::size_of(&parts[run[0]]) / 2.0;
    // (how far across, as a share of half the width; how thick, m; its colour)
    let lines = [
        (-0.45f32, 0.009f32, sim_core::draw::CABLE_COLOR),
        (0.0, 0.007, [0.12; 3]),
        (0.42, 0.008, sim_core::draw::HOSE_COLOR),
    ];
    let spots: Vec<(Vec3, Vec3, Vec3)> = run
        .iter()
        .map(|&k| {
            let [along, across, _] = parts[k].axes().map(to_bevy);
            (to_bevy(parts[k].pos), along, across)
        })
        .collect();
    let many = run.len() > 1;
    lines.into_iter().filter(move |_| many).map(move |(side, thick, colour)| {
        let place = |(at, _, across): &(Vec3, Vec3, Vec3)| *at + *across * side * half.z;
        let mut points: Vec<Vec3> = spots.iter().map(place).collect();
        // Out of the last link at either end.
        let (first, last) =
            (points[0] - spots[0].1 * half.x, points[points.len() - 1] + spots[spots.len() - 1].1 * half.x);
        points.insert(0, first);
        points.push(last);
        let [r, g, b] = colour;
        let jacket = if colour == sim_core::draw::HOSE_COLOR { Jacket::Hose } else { Jacket::Cable };
        let radius = (0.5 * thick).min(0.6 * half.y);
        Way {
            colours: vec![Color::srgb(r, g, b); points.len() - 1],
            points,
            radius,
            jacket,
            drawn: (radius, 1.0),
            sides: 14,
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cable and a hose, one after the other, are a line each, and each mesh goes from end to end in one piece: every
    /// ring's vertices are used by the strip before and the one behind it, so that there is no gap. A second cable that
    /// begins elsewhere is one of its own.
    #[test]
    fn strips_that_meet_are_one_line_without_a_gap() {
        let mut parts = Vec::new();
        let bend = [[0.0; 3], [0.0, 0.0, 0.3], [0.3, 0.0, 0.3]];
        sim_core::draw::motor_cable(&mut parts, &bend);
        sim_core::draw::hose(&mut parts, &bend);
        sim_core::draw::line(&mut parts, "motor-cable", &[[2.0, 0.0, 0.0], [2.0, 0.0, 1.0]], 0.01, [0.5; 3]);
        assert_eq!(runs(&parts).iter().map(Vec::len).collect::<Vec<_>>(), [12, 12, 1]);
        let points: Vec<Vec3> = [[0.0; 3], [0.0, 0.0, 0.1], [0.05, 0.0, 0.17], [0.1, 0.0, 0.2]].map(to_bevy).to_vec();
        let way = rings(&points, &[Color::WHITE; 3], true);
        // No two rings lie further apart, nor turn more against each other, than a piece of the bend.
        assert!(way.windows(2).all(|r| r[0].along.angle_between(r[1].along) < 0.3), "{way:?}");
        assert!(way.windows(2).all(|r| r[0].at.distance(r[1].at) > 1e-6), "a ring twice");
        assert_eq!((way[0].at, way[way.len() - 1].at), (points[0], points[3]));
        assert!(points.iter().all(|p| way.iter().any(|r| r.at.distance(*p) < 1e-6)), "through every point");
    }

    /// A hanging rope of 1 m whose hook swings 20 mm aside: by its two frames its middle came from where it was, 10 mm aside,
    /// and its hook from its own place, to the hair (1e-4 m) by which a swinging rope's hook rises.
    #[test]
    fn a_ropes_frame_moves_with_it() {
        let way = |x: f32| Way {
            points: vec![Vec3::ZERO, Vec3::new(0.5 * x, -0.5, 0.0), Vec3::new(x, -1.0, 0.0)],
            colours: vec![Color::BLACK; 2],
            radius: 0.003,
            jacket: Jacket::Rope,
            drawn: (0.003, 1.0),
            sides: 14,
        };
        let before = frame(&way(0.0), Quat::IDENTITY);
        let now = frame(&way(0.02), before.rotation);
        for (was, is) in way(0.0).points.iter().zip(&way(0.02).points) {
            let from = before.transform_point(back(&now).transform_point(*is));
            assert!(from.distance(*was) < 3e-4, "{is} from {from}, not {was}");
        }
    }

    /// A hoist's straight rope that goes from 1.0 to 1.1 m is the same mesh, 1.1 times as long and as thick as before, from
    /// its drum to its hook; at 1.3 m, further than its strands may be drawn out, bent, or in another colour it is made anew.
    #[test]
    fn a_straight_rope_is_drawn_out_and_a_bent_one_is_not() {
        let way = |points: &[Vec3], colour: Color| Way {
            points: points.to_vec(),
            colours: vec![colour; points.len() - 1],
            radius: 0.003,
            jacket: Jacket::Rope,
            drawn: (0.003, 1.0),
            sides: 14,
        };
        let hung = |length: f32| way(&[Vec3::Y, Vec3::Y * (1.0 - length)], Color::BLACK);
        let made = hung(1.0);
        let frame = frame(&made, Quat::IDENTITY);
        let old = Drawn {
            entity: Entity::PLACEHOLDER,
            mesh: Handle::default(),
            ends: [None; 2],
            way: made,
            frame,
            out: false,
        };
        let longer = old.stretched(&hung(1.1)).unwrap();
        assert!((longer.scale - Vec3::new(1.0, 1.1, 1.0)).length() < 1e-5, "{longer:?}");
        // The hook's end of the mesh, 1 m along its frame.
        assert!(longer.transform_point(Vec3::Y).distance(Vec3::Y * -0.1) < 1e-5);
        assert!(old.stretched(&hung(1.3)).is_none());
        assert!(old.stretched(&way(&[Vec3::Y, Vec3::new(0.01, 0.5, 0.0), Vec3::ZERO], Color::BLACK)).is_none());
        assert!(old.stretched(&way(&[Vec3::Y, Vec3::ZERO], Color::WHITE)).is_none());
    }

    /// Two strips of different colours keep them up to where they meet, and a corner of 90 degrees stays one.
    #[test]
    fn a_strip_keeps_its_colour_and_a_corner_its_edge() {
        let points = [Vec3::ZERO, Vec3::X, Vec3::X * 2.0];
        let way = rings(&points, &[Color::BLACK, Color::WHITE], false);
        assert_eq!(
            way.iter().map(|r| (r.at.x, r.color[0])).collect::<Vec<_>>(),
            [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (2.0, 1.0)]
        );
        let way = rings(&[Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y], &[Color::BLACK; 2], true);
        assert_eq!(way.iter().map(|r| r.along).collect::<Vec<_>>(), [Vec3::X, Vec3::X, Vec3::Y, Vec3::Y]);
    }

    /// A chain's links are one chain, and what it carries runs from the first link's end to the last one's, inside them.
    #[test]
    fn a_chain_carries_its_cables_through_every_link() {
        let mut parts = Vec::new();
        sim_core::draw::cable_chain(
            &mut parts,
            [0.0; 3],
            [0.4, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            0.06,
            1.0,
        );
        let chains = chains(&parts);
        assert_eq!(chains.len(), 1);
        let ways: Vec<Way> = carried(&parts, &chains[0]).collect();
        assert_eq!(ways.len(), 3);
        for way in &ways {
            assert_eq!(way.points.len(), chains[0].len() + 2);
            for (p, k) in way.points[1..].iter().zip(&chains[0]) {
                let half = look::size_of(&parts[*k]) / 2.0;
                let own = look::place(&parts[*k]).compute_affine().inverse().transform_point3(*p).abs();
                assert!((own + way.radius).cmple(half).all() || own.x < 1e-5 && own.z + way.radius < half.z, "{own}");
            }
        }
    }
}
