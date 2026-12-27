//! Toothed belts: the strips of a belt the scene gives (`sim_core::scene::belt`), each meeting the next, drawn as one
//! rubber band with its teeth. The teeth are counted from where the strips begin, which is where the belt is clamped, so
//! that they keep their place on the belt and run round the pulleys with it as the strips move. They are cut out of a
//! texture (`look::teeth`), so that a belt of a thousand teeth is a mesh of a few dozen faces, made anew where it moved; near
//! the eye each is a solid.

use crate::look::{Design, TEETH_SIDE, TEETH_SOLID, TEETH_TOP, Textures, design};
use crate::solid::BELT;
use crate::*;
use bevy::mesh::Indices;

/// How many pixels a belt's pitch takes on screen from which its teeth are solids: below, the texture's edge is as sharp.
const NEAR: f32 = 4.0;
/// How many teeth at most are solids in one piece of a belt, and in all of it.
const CHUNK: f32 = 64.0;
const SOLID: usize = 3000;

/// A line drawn as one mesh, a belt or a cable (`lines`): the places of its strips among the scene's parts.
#[derive(Component, Debug, Clone, PartialEq)]
pub struct Belt(pub Vec<usize>);

/// The belts among the scene's `parts`.
pub fn runs(parts: &[Part]) -> Vec<Vec<usize>> {
    joined(parts, |p| design(p, &[]) == Design::Belt)
}

/// The lines among the strips `of` the scene's `parts`: runs of strips of one kind, each beginning where the one before
/// ended (what lies between them in the list, the belt teeth's marks, aside).
pub fn joined(parts: &[Part], of: impl Fn(&Part) -> bool) -> Vec<Vec<usize>> {
    let mut runs: Vec<Vec<usize>> = Vec::new();
    let mut end: Option<(&str, [f64; 3])> = None;
    for (i, part) in parts.iter().enumerate() {
        let Shape::Segment { to, .. } = &part.shape else { continue };
        if !of(part) {
            continue;
        }
        let on = end.is_some_and(|(id, e)| id == part.id && (0..3).all(|c| (e[c] - part.pos[c]).abs() < 1e-6));
        match runs.last_mut().filter(|_| on) {
            Some(run) => run.push(i),
            None => runs.push(vec![i]),
        }
        end = Some((part.id, *to));
    }
    runs
}

/// The distance between two teeth of a belt, `part` a strip of it: what the scene says, else 5 mm, an AT5's.
fn pitch(part: &Part) -> f32 {
    if part.pitch > 0.0 { part.pitch } else { 0.005 }
}

/// How thick the mark of a belt's tooth is drawn, as a share of its box: a print, a third of a millimetre proud of the belt.
pub fn mark(part: &Part) -> f32 {
    let height = crate::look::size_of(part).y;
    (2.0 * BELT[0] * pitch(part) + 0.0006) / height
}

/// How much further round its axis each pulley and pinion among `parts` is drawn, so that its teeth stand in the gaps of the
/// belt or the rack on it (`mesh_turn`), by its place.
pub fn meshed(parts: &[Part]) -> std::collections::HashMap<usize, Quat> {
    let mut belts: Option<Vec<(Vec<Vec3>, f32)>> = None;
    let mut turns = std::collections::HashMap::new();
    for (i, part) in parts.iter().enumerate().filter(|(_, p)| matches!(p.shape, Shape::Cylinder { .. })) {
        let turn = if crate::look::is(part, &["pulley", "idler"]) {
            let all = || runs(parts).iter().map(|run| (points(run, parts).0, pitch(&parts[run[0]]))).collect();
            belts.get_or_insert_with(all).iter().find_map(|(points, pitch)| mesh_turn(points, *pitch, part))
        } else if part.pitch > 0.0 && crate::look::is(part, &["pinion"]) {
            parts.iter().filter(|p| p.id == "rack").find_map(|rack| rack_turn(rack, part))
        } else {
            None
        };
        turns.extend(turn.map(|t| (i, t)));
    }
    turns
}

/// `mesh_turn` of a pinion on the `rack` under it: a tooth of the rack stands at its middle (`solid::rack`).
fn rack_turn(rack: &Part, part: &Part) -> Option<Quat> {
    let down = crate::mechanism::rack_normal(part, rack)?;
    let (bar, wheel) = (crate::look::place(rack), crate::look::place(part));
    let way = bar.rotation * Vec3::AXES[crate::solid::longest(crate::look::size_of(rack))];
    let at = (wheel.translation - bar.translation).dot(way);
    let off = (at / part.pitch).round() * part.pitch - at;
    Some(gap_to(part, part.pitch, down, way, off, 0.0))
}

/// The turn, no more than half a tooth, that brings a gap of the wheel `part`, its teeth `pitch` apart, to where the tooth stands that lies `off` further
/// along `way` than the wheel's side towards `arm`; `gap` is where a gap's middle is, as a share of a tooth.
fn gap_to(part: &Part, pitch: f32, arm: Vec3, way: Vec3, off: f32, gap: f32) -> Quat {
    let radius = crate::look::size_of(part).x / 2.0;
    let teeth = crate::solid::teeth(radius, pitch) as f32;
    let tooth = crate::look::place(part).rotation.inverse() * (arm * (off / radius).cos() + way * (off / radius).sin());
    // As `solid::extruded` lays the outline: (u, v) to (x, y, -z).
    let turns = f32::atan2(-tooth.z, tooth.x) / std::f32::consts::TAU * teeth - gap;
    Quat::from_rotation_y((turns - turns.round()) / teeth * std::f32::consts::TAU)
}

/// The middle of the round piece of a belt that runs on `part`, a pulley, as its place among the belt's points and how long
/// the belt is up to there.
pub(crate) fn wrap(points: &[Vec3], part: &Part) -> Option<(usize, f32)> {
    let Shape::Cylinder { radius, .. } = part.shape else { return None };
    let (centre, axis) = (to_bevy(part.pos), to_bevy(part.axes()[1]));
    let on = |p: &Vec3| {
        let d = *p - centre;
        (d.length() - radius as f32).abs() < 1e-3 + 0.05 * radius as f32 && d.dot(axis).abs() < 0.05
    };
    // The longest piece: a belt's end may stand just as far from the axis as its round piece.
    let mut first = 0;
    let pieces = points.chunk_by(|a, b| on(a) == on(b)).map(|piece| {
        first += piece.len();
        (first - piece.len(), piece)
    });
    let (first, count) = pieces.filter(|(_, p)| on(&p[0])).map(|(i, p)| (i, p.len())).max_by_key(|p| p.1)?;
    let middle = first + count / 2;
    let along = points[..=middle].windows(2).map(|p| p[0].distance(p[1])).sum();
    (count > 2).then_some((middle, along))
}

/// The points a run of strips goes through, and its width.
pub(crate) fn points(run: &[usize], parts: &[Part]) -> (Vec<Vec3>, f32) {
    let (mut points, mut width) = (vec![to_bevy(parts[run[0]].pos)], 0.0);
    for &k in run {
        if let Shape::Segment { to, width: w } = &parts[k].shape {
            (width, _) = (*w as f32, points.push(to_bevy(*to)));
        }
    }
    (points, width)
}

/// How far apart the teeth of a pulley are, m: as those of the belt on it.
pub fn pitch_on(part: &Part, parts: &[Part]) -> f32 {
    let on = runs(parts).into_iter().find(|run| wrap(&points(run, parts).0, part).is_some());
    on.map_or(0.005, |run| pitch(&parts[run[0]]))
}

/// How much further round its axis a pulley is drawn so that its gaps take the teeth of the belt through `points`: never
/// more than half a tooth, which the belt's stretch and a radius that is no whole number of teeth leave between them.
fn mesh_turn(points: &[Vec3], pitch: f32, part: &Part) -> Option<Quat> {
    let (middle, along) = wrap(points, part)?;
    // The belt's tooth nearest to the middle, on ahead by `off`.
    let off = ((along / pitch).floor() + 0.5) * pitch - along;
    let way = (points[middle + 1] - points[middle - 1]).normalize_or_zero();
    let arm = (points[middle] - to_bevy(part.pos)).normalize_or_zero();
    Some(gap_to(part, pitch, arm, way, off, crate::solid::GAP))
}

/// How many teeth, `pitch` apart, a belt went on by along itself between two pictures: its teeth are counted from where it
/// begins.
fn went(before: &[Vec3], now: &[Vec3], pitch: f32) -> f32 {
    let along = (now[1] - now[0]).normalize_or_zero();
    (now[0] - before[0]).dot(along).abs() / pitch
}

/// A cut belt: its longest strip, the lowest of those about as long, parted in the middle, with both ends hanging. (How
/// they hang is drawn, not computed.) Its points and colours, and the strip between the two ends, where there is no belt.
fn cut(points: &[Vec3], colours: &[Color]) -> (Vec<Vec3>, Vec<Color>, usize) {
    const STEPS: usize = 6;
    let length = |i: &usize| points[*i].distance(points[i + 1]);
    let longest = (0..colours.len()).map(|i| length(&i)).fold(0.0, f32::max);
    let height = |i: &usize| points[*i].y + points[i + 1].y;
    let long = (0..colours.len()).filter(|i| length(i) >= 0.95 * longest);
    let i = long.min_by(|a, b| height(a).total_cmp(&height(b))).unwrap_or(0);
    let (a, b) = (points[i], points[i + 1]);
    let end = |from: Vec3, to: Vec3, step: usize| {
        let t = step as f32 / STEPS as f32;
        from + (to - from) * (0.35 * t) - Vec3::Y * ((0.25 * longest).min(0.3) * t * t)
    };
    let mut hung = points[..=i].to_vec();
    hung.extend((1..=STEPS).map(|s| end(a, b, s)));
    hung.extend((1..=STEPS).rev().map(|s| end(b, a, s)));
    hung.extend(&points[i + 1..]);
    let mut tints = colours[..i].to_vec();
    tints.extend([colours[i]; 2 * STEPS + 1]);
    tints.extend(&colours[i + 1..]);
    (hung, tints, i + STEPS)
}

/// The pieces of at most `CHUNK` teeth a belt's strips are drawn in: each its strip and the shares of it where it begins and
/// ends.
fn chunks(points: &[Vec3], pitch: f32) -> Vec<(usize, [f32; 2])> {
    let count = |p: &[Vec3]| (p[0].distance(p[1]) / (CHUNK * pitch)).ceil().max(1.0) as usize;
    let strips = points.windows(2).map(count).enumerate();
    strips.flat_map(|(i, n)| (0..n).map(move |k| (i, [k, k + 1].map(|k| k as f32 / n as f32)))).collect()
}

/// Which of a belt's `chunks` are near enough to the eye for solid teeth, `SOLID` of them at most.
fn near(points: &[Vec3], pitch: f32, seen: &thin::Seen) -> Vec<bool> {
    let mut left = SOLID as f32;
    let close = |(i, [from, to]): (usize, [f32; 2])| {
        let at = |share: f32| points[i].lerp(points[i + 1], share);
        // A pixel is smallest at one end of a straight piece, or nowhere on it.
        let pixel = seen.pixel(at(from)).min(seen.pixel(at(to)));
        let teeth = at(from).distance(at(to)) / pitch;
        let solid = pitch >= NEAR * pixel && teeth <= left;
        left -= if solid { teeth } else { 0.0 };
        solid
    };
    chunks(points, pitch).into_iter().map(close).collect()
}

/// The band through `points` (Bevy's coordinates), `width` wide, each strip between two of them in its own colour, none
/// on the strip `gap`; its teeth `pitch` apart, solids on those of its `chunks` that are `near`. A `fast` one has its teeth's
/// mean, which fill half their height, in their place (`crate::motion`).
pub fn band(
    points: &[Vec3],
    width: f32,
    pitch: f32,
    colours: &[Color],
    gap: Option<usize>,
    fast: bool,
    near: &[bool],
) -> Mesh {
    let strips: Vec<(Vec3, f32)> =
        points.windows(2).map(|p| ((p[1] - p[0]).normalize_or(Vec3::X), p[0].distance(p[1]))).collect();
    // The belt runs in a plane: the sum of its turns' axes stands on it, on the side that says which way it goes round,
    // so that its teeth face the pulleys inside. A belt that is one straight strip lies across the scene's depth.
    let turns: Vec3 = strips.windows(2).map(|s| s[0].0.cross(s[1].0)).sum();
    let bent = strips.windows(2).map(|s| s[0].0.cross(s[1].0)).max_by(|a, b| a.length().total_cmp(&b.length()));
    let across = [turns, bent.unwrap_or(Vec3::ZERO), Vec3::Z, Vec3::Y]
        .into_iter()
        .find(|a| a.length() > 1e-3)
        .unwrap_or(Vec3::Z)
        .normalize();
    let (mut position, mut normal, mut uv, mut colour) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut index: Vec<u32> = Vec::new();
    let long: Vec<f32> = strips
        .iter()
        .scan(0.0, |along, strip| {
            *along += strip.1;
            Some(*along - strip.1)
        })
        .collect();
    // Towards the inside of the turn, at a joint the middle of the two strips' own, so that the band is smooth.
    let inside = |i: usize| across.cross(strips[i].0).normalize_or(Vec3::Y);
    let at_joint = |i: usize| {
        let (before, after) = (inside(i.saturating_sub(1).min(strips.len() - 1)), inside(i.min(strips.len() - 1)));
        // A sharp corner stays one.
        if before.dot(after) > 0.7 { (before + after).normalize() } else { after }
    };
    for (n, (i, [from, to])) in chunks(points, pitch).into_iter().enumerate() {
        if gap == Some(i) {
            continue;
        }
        let ends = (at_joint(i), if i + 1 < strips.len() { at_joint(i + 1) } else { inside(i) });
        let at = |share: f32| points[i].lerp(points[i + 1], share);
        let lean = |share: f32| ends.0.lerp(ends.1, share).normalize_or(ends.0);
        let (a, b, na, nb) = (at(from), at(to), lean(from), lean(to));
        let [ua, ub] = [from, to].map(|share| (long[i] + share * strips[i].1) / pitch);
        let tint = colours.get(i).copied().unwrap_or(Color::WHITE).to_linear().to_f32_array();
        // A face across the strip: from `from` to `to` (metres inwards of the line, share of half the width), its
        // normal at either end, and its texture's rows.
        let mut face = |from: (f32, f32), to: (f32, f32), normals: [Vec3; 2], rows: [f32; 2]| {
            let first = position.len() as u32;
            for (p, n, u, facing) in [(a, na, ua, normals[0]), (b, nb, ub, normals[1])] {
                for ((inwards, side), row) in [(from, rows[0]), (to, rows[1])] {
                    position.push(<[f32; 3]>::from(p + n * inwards + across * side * width / 2.0));
                    normal.push(<[f32; 3]>::from(facing));
                    uv.push([u, row]);
                    colour.push(tint);
                }
            }
            index.extend([first, first + 2, first + 1, first + 1, first + 2, first + 3]);
        };
        let [out, root, tip] = [-BELT[0], BELT[1], BELT[2]].map(|share| share * pitch);
        if near.get(n) == Some(&true) && !fast {
            face((out, -1.0), (out, 1.0), [-na, -nb], [TEETH_SOLID; 2]);
            face((root, 1.0), (root, -1.0), [na, nb], [TEETH_SOLID; 2]);
            face((out, 1.0), (root, 1.0), [across; 2], [TEETH_SOLID; 2]);
            face((root, -1.0), (out, -1.0), [-across; 2], [TEETH_SOLID; 2]);
            // Each tooth where its middle is, a trapezium as the texture has it, square to the belt there.
            for k in (ua - 0.5).ceil() as i32..(ub - 0.5).ceil() as i32 {
                let share = (k as f32 + 0.5 - ua) / (ub - ua).max(1e-9);
                let (middle, n) = (a.lerp(b, share), na.lerp(nb, share).normalize_or(na));
                let way = across.cross(n);
                let corner = |s: f32, inwards: f32, side: f32| {
                    let half = if inwards == root { 0.34 } else { 0.23 } * pitch;
                    middle + n * inwards + way * s * half + across * side * width / 2.0
                };
                let mut quad = |p: [Vec3; 4]| {
                    let facing = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or(n);
                    let first = position.len() as u32;
                    for p in p {
                        position.push(<[f32; 3]>::from(p));
                        normal.push(<[f32; 3]>::from(facing));
                        uv.push([0.5, TEETH_SOLID]);
                        colour.push(tint);
                    }
                    index.extend([first, first + 1, first + 2, first, first + 2, first + 3]);
                };
                // With `way`, `across` and `n` a right-handed turn.
                let c = corner;
                quad([c(-1.0, tip, -1.0), c(1.0, tip, -1.0), c(1.0, tip, 1.0), c(-1.0, tip, 1.0)]);
                for s in [1.0, -1.0] {
                    quad([c(s, root, -s), c(s, root, s), c(s, tip, s), c(s, tip, -s)]);
                    quad([c(s, root, s), c(-s, root, s), c(-s, tip, s), c(s, tip, s)]);
                }
            }
            continue;
        }
        if fast {
            let mean = tip / 2.0;
            face((out, -1.0), (out, 1.0), [-na, -nb], [TEETH_SOLID; 2]);
            face((mean, 1.0), (mean, -1.0), [na, nb], [TEETH_SOLID; 2]);
            face((out, 1.0), (mean, 1.0), [across; 2], [TEETH_SOLID; 2]);
            face((mean, -1.0), (out, -1.0), [-across; 2], [TEETH_SOLID; 2]);
            continue;
        }
        face((out, -1.0), (out, 1.0), [-na, -nb], [TEETH_SOLID; 2]);
        face((root, 1.0), (root, -1.0), [na, nb], [TEETH_SOLID; 2]);
        face((tip, 1.0), (tip, -1.0), [na, nb], [TEETH_TOP; 2]);
        face((out, 1.0), (tip, 1.0), [across; 2], TEETH_SIDE);
        face((tip, -1.0), (out, -1.0), [-across; 2], [TEETH_SIDE[1], TEETH_SIDE[0]]);
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, position)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normal)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uv)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colour)
        .with_inserted_indices(Indices::U32(index))
}

/// A belt on screen: its entity and mesh, and what it was last drawn from.
pub struct Drawn {
    entity: Entity,
    mesh: Handle<Mesh>,
    points: Vec<Vec3>,
    colours: Vec<Color>,
    fast: bool,
    near: Vec<bool>,
}

/// Whether two rows of colours are the same to the eye: none a step of the screen's 256 away from its own.
pub fn alike(a: &[Color], b: &[Color]) -> bool {
    let far = |a: &Color, b: &Color| (a.to_srgba().to_vec4() - b.to_srgba().to_vec4()).abs().max_element() > 0.004;
    a.len() == b.len() && !a.iter().zip(b).any(|(a, b)| a != b && far(a, b))
}

/// Whether a line went through `points` so near to where it goes `now` that no one sees it: a tenth of a pixel.
pub fn stayed(points: &[Vec3], now: &[Vec3], seen: &thin::Seen) -> bool {
    points.len() == now.len() && points.iter().zip(now).all(|(a, b)| a == b || a.distance(*b) < 0.1 * seen.pixel(*b))
}

/// Draws the belts of the scene shown, each where its strips are now, in their colours (tension, warmth, load).
#[allow(clippy::too_many_arguments)]
pub fn sync_belts(
    state: Res<State>,
    mut commands: Commands,
    (textures, seen): (Res<Textures>, Res<thin::Seen>),
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut material: Local<Option<Handle<StandardMaterial>>>,
    mut drawn: Local<Vec<Drawn>>,
    mut belts: Query<&mut Belt>,
    cad: Query<(), With<CadPart>>,
) {
    let scene = &state.drawn;
    let order = load_order(&state, scene);
    // Nothing before the parts themselves are drawn (`sync_scene`); a belt with a CAD mesh of its own is drawn as that.
    let mut runs = if state.parts.is_empty() { Vec::new() } else { runs(&scene.parts) };
    runs.retain(|run| !state.parts.get(run[0]).is_some_and(|(entity, _)| cad.contains(*entity)));
    let material = material.get_or_insert_with(|| {
        materials.add(StandardMaterial {
            base_color_texture: Some(textures.teeth.clone()),
            alpha_mode: AlphaMode::Mask(0.5),
            perceptual_roughness: 0.8,
            reflectance: 0.35,
            double_sided: true,
            cull_mode: None,
            ..default()
        })
    });
    let torn = crate::marks::belt_cut(&state);
    let kept = runs.len().min(drawn.len());
    for old in drawn.drain(kept..) {
        commands.entity(old.entity).despawn();
    }
    for (i, run) in runs.into_iter().enumerate() {
        let (mut points, width) = points(&run, &scene.parts);
        let pitch = pitch(&scene.parts[run[0]]);
        let mut colours: Vec<Color> = run
            .iter()
            .map(|&k| load_color(&state, scene, &order, k).unwrap_or_else(|| part_color(&scene.parts[k])))
            .collect();
        let mut gap = None;
        if torn {
            let (hung, tints, between) = cut(&points, &colours);
            (points, colours, gap) = (hung, tints, Some(between));
        }
        let near = near(&points, pitch, &seen);
        match drawn.get_mut(i) {
            Some(old) => {
                if let Ok(mut belt) = belts.get_mut(old.entity) {
                    belt.set_if_neq(Belt(run));
                }
                // Only what moved or changed colour is sent to the graphics card again.
                let fast = state.overlays.blur
                    && state.posed.is_none()
                    && crate::motion::belt(old.fast, went(&old.points, &points, pitch));
                let same = (old.fast, &old.near) == (fast, &near) && alike(&old.colours, &colours);
                if !same || !stayed(&old.points, &points, &seen) {
                    let _ = meshes.insert(&old.mesh, band(&points, width, pitch, &colours, gap, fast, &near));
                    // Its box moved with it, by which the camera decides what it sees.
                    commands.entity(old.entity).remove::<bevy::camera::primitives::Aabb>();
                    (old.points, old.colours, old.fast, old.near) = (points, colours, fast, near);
                }
            }
            None => {
                let mesh = meshes.add(band(&points, width, pitch, &colours, gap, false, &near));
                let entity = commands
                    .spawn((Belt(run), Mesh3d(mesh.clone()), MeshMaterial3d(material.clone()), Transform::default()))
                    .id();
                drawn.push(Drawn { entity, mesh, points, colours, fast: false, near });
            }
        }
    }
}

/// The strip of a drawn belt nearest to `at`, as its place among the scene's parts: which one a click hit.
pub fn nearest_strip(belt: &Belt, parts: &[Part], at: Vec3) -> Option<usize> {
    let distance = |i: &usize| {
        let part = &parts[*i];
        // A chain's links are no strips: by their middles.
        let to = if let Shape::Segment { to, .. } = &part.shape { *to } else { part.pos };
        let (from, to) = (to_bevy(part.pos), to_bevy(to));
        let along = ((at - from).dot(to - from) / (to - from).length_squared().max(1e-12)).clamp(0.0, 1.0);
        at.distance(from + (to - from) * along)
    };
    belt.0.iter().filter(|i| **i < parts.len()).min_by(|a, b| distance(a).total_cmp(&distance(b))).copied()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A pinion of module 2 mm and 20 teeth (radius 20 mm, pitch 2 pi = 6.283 mm) on a rack whose tooth 0 stands at x = 0:
    /// wherever its axis is and however it is turned, a gap of its (the nearest at a multiple of 18 degrees) has to stand
    /// where the rack's nearest tooth is, `off` along the rack and so off / r further round from straight down.
    #[test]
    fn a_pinions_gaps_take_the_racks_teeth() {
        let rack = Part::new("rack", Shape::Box { size: [1.0, 0.02, 0.02] }, [0.0; 3], [0.5; 3]);
        for (x, angle) in [(0.0, 0.0), (0.0, 0.1), (0.0021, 0.0), (0.2, 1.3), (-0.123, -7.0)] {
            let wheel = Shape::Cylinder { radius: 0.02, length: 0.02 };
            let pinion = Part::new("pinion-gear", wheel, [x, 0.0, 0.03], [0.5; 3]).pinion(20.0).turned(angle);
            let turn = meshed(&[rack.clone(), pinion.clone()])[&1];
            let stands = crate::look::place(&pinion).rotation * turn;
            // No more than half a tooth, 9 degrees.
            assert!(turn.to_axis_angle().1.abs() < 9.01f32.to_radians());
            let pitch = 0.002 * std::f32::consts::PI;
            let off = (x as f32 / pitch).round() * pitch - x as f32;
            let gap = (0..20).map(|k| stands * Quat::from_rotation_y((18.0 * k as f32).to_radians()) * Vec3::X);
            let wanted = Vec3::new((off / 0.02).sin(), -(off / 0.02).cos(), 0.0);
            let nearest = gap.map(|g| g.distance(wanted)).fold(f32::MAX, f32::min);
            assert!(nearest < 2e-3, "at {x}, turned {angle}: a gap {nearest} rad beside the tooth");
        }
    }

    /// Near the eye a belt's teeth are solids: of a belt 0.1 m long with a pitch of 5 mm 20, each with its tip 0.345 of 5 mm
    /// inside the line; each turned outwards, so that none is seen from its back.
    #[test]
    fn a_belt_near_the_eye_has_its_teeth_as_solids() {
        let points = [Vec3::ZERO, Vec3::X * 0.1];
        let far = band(&points, 0.02, 0.005, &[Color::BLACK], None, false, &[false]);
        let near = band(&points, 0.02, 0.005, &[Color::BLACK], None, false, &[true]);
        let count = |mesh: &Mesh| mesh.indices().unwrap().len() / 3;
        // Four faces of a strip, and five of each tooth, two triangles each.
        assert_eq!(count(&near), 2 * (4 + 20 * 5));
        assert!(count(&far) < 20);
        let bevy::mesh::VertexAttributeValues::Float32x3(at) = near.attribute(Mesh::ATTRIBUTE_POSITION).unwrap() else {
            panic!()
        };
        let bevy::mesh::VertexAttributeValues::Float32x3(n) = near.attribute(Mesh::ATTRIBUTE_NORMAL).unwrap() else {
            panic!()
        };
        let indices: Vec<usize> = near.indices().unwrap().iter().collect();
        let tip = at.iter().map(|p| p[1].abs()).fold(0.0, f32::max);
        assert!((tip - 0.001725).abs() < 1e-6, "{tip}");
        for t in indices.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| Vec3::from(at[i]));
            let facing = (b - a).cross(c - a).normalize();
            assert!(facing.dot(Vec3::from(n[t[0]])) > 0.9, "{a} {b} {c}: {facing} not {:?}", n[t[0]]);
        }
        // Each tooth's tip looks away from the belt's back, whose normal is the other way.
        let tips = at.iter().zip(n).filter(|(p, _)| (p[1].abs() - tip).abs() < 1e-6);
        assert!(tips.clone().any(|(p, n)| n[1] * p[1] > 0.0 && n[1].abs() > 0.99));
        // With a pixel of 1 mm at 1 m the pitch takes 5 pixels there, over `NEAR`, and 2.5 at 2 m.
        let from = |away: f32| super::near(&points, 0.005, &thin::Seen::from(Vec3::Z * away, 0.001));
        assert_eq!([from(1.0), from(2.0)], [vec![true], vec![false]]);
    }

    fn strips(path: &[[f64; 2]]) -> Vec<Part> {
        let mut parts = Vec::new();
        sim_core::scene::belt(&mut parts, path, 0.0, 0.02, 0.1, |_| 0.0);
        parts
    }

    /// Two belts one after the other in the scene are two runs, with the marks of their teeth left out; a click on one
    /// finds the strip it hit.
    #[test]
    fn strips_that_meet_are_one_belt() {
        let mut parts = strips(&[[0.0, 0.0], [0.6, 0.0], [0.6, 0.4]]);
        let first = parts.len();
        parts.extend(strips(&[[2.0, 0.0], [2.5, 0.0]]));
        let runs = runs(&parts);
        assert_eq!(runs.iter().map(Vec::len).collect::<Vec<_>>(), [2, 1]);
        assert!(runs[0].iter().all(|i| parts[*i].id == "belt" && *i < first) && runs[1][0] >= first);
        // Bevy's y is the scene's z: by the middle of the piece that goes up.
        assert_eq!(nearest_strip(&Belt(runs[0].clone()), &parts, Vec3::new(0.61, 0.2, 0.0)), Some(runs[0][1]));
    }

    /// By hand: a belt 1 m long and 0.1 m high is cut in its lower run. Each end keeps 0.35 m of it and hangs 0.25 m
    /// below, and nothing is drawn in the 0.3 m between them; the upper run stays.
    #[test]
    fn a_cut_belt_hangs_from_both_sides_of_a_gap_in_its_lower_run() {
        let loop_ = [[0.0, 0.1], [1.0, 0.1], [1.0, 0.0], [0.0, 0.0], [0.0, 0.1]];
        let points = loop_.map(|[x, y]: [f32; 2]| Vec3::new(x, y, 0.0));
        let (hung, tints, gap) = cut(&points, &[Color::BLACK; 4]);
        assert_eq!(tints.len(), hung.len() - 1);
        let near = |p: Vec3, x: f32, y: f32| assert!((p - Vec3::new(x, y, 0.0)).length() < 1e-6, "{p}");
        near(hung[gap], 0.65, -0.25);
        near(hung[gap + 1], 0.35, -0.25);
        assert_eq!((&hung[..3], &hung[hung.len() - 2..]), (&points[..3], &points[3..]));
        let faces = |gap| band(&hung, 0.02, 0.005, &tints, gap, false, &[]).count_vertices();
        assert_eq!(faces(None) - faces(Some(gap)), 20, "five faces of four corners");
    }

    /// The teeth are as far apart as the config says, on the belt and on its pulleys: 8 mm here, not the 5 mm of old.
    #[test]
    fn the_teeth_have_the_configs_pitch() {
        let entry =
            sim_machines::MACHINES.iter().copied().find(|m| m.config().f64("belt.tooth_pitch_m").is_ok()).unwrap();
        let mut config = entry.config();
        config.set("belt.tooth_pitch_m", toml::Value::Float(0.008)).unwrap();
        let mut scene = Scene::default();
        sim_app::session::Runner::new(entry, &config).unwrap().sim.scene(&mut scene);
        let on: Vec<f32> = scene.parts.iter().filter(|p| p.id == "pulley").map(|p| pitch_on(p, &scene.parts)).collect();
        assert!(!on.is_empty() && on.iter().all(|pitch| *pitch == 0.008), "{on:?}");
        assert!(scene.parts.iter().filter(|p| p.id == "belt").all(|p| p.pitch == 0.008));
    }

    /// A belt round two pulleys, at any place it has run to: at the middle of either wrap a tooth of the belt stands in the
    /// middle of a gap, and the pulley is drawn no further round than half a tooth.
    #[test]
    fn a_belts_teeth_stand_in_the_pulleys_gaps() {
        let radius = 30.0 * 0.005 / std::f64::consts::TAU;
        for angle in [0.0, 0.3, 1.234, 4.0] {
            // The belt begins where its clamp has gone.
            let start = ([radius * angle, -radius], 0.0);
            let round = [start, ([0.5, 0.0], radius), ([0.0, 0.0], radius), start];
            let (path, along) = sim_core::draw::round_pulleys(&round, false);
            let mut parts = Vec::new();
            sim_core::scene::belt_along(&mut parts, &path, &along, 0.0, 0.02, 0.1, |_| 0.0);
            let points = points(&runs(&parts)[0], &parts).0;
            for x in [0.0, 0.5] {
                let wheel = Shape::Cylinder { radius, length: 0.03 };
                let part = Part::new("pulley", wheel, [x, 0.0, 0.0], [0.5; 3]).turned(angle);
                assert_eq!(pitch_on(&part, &parts), 0.005);
                let turn = mesh_turn(&points, 0.005, &part).expect("the belt runs on it");
                assert!(turn.to_axis_angle().1.abs() <= std::f32::consts::PI / 30.0 + 1e-5);
                let (middle, along) = wrap(&points, &part).unwrap();
                let off = (((along / 0.005).floor() + 0.5) * 0.005 - along) / radius as f32;
                // Counter-clockwise round both, seen from the front.
                let arm = points[middle] - to_bevy(part.pos);
                let tooth = f32::atan2(arm.y, arm.x) + off;
                let at = crate::look::place(&part).rotation * turn;
                let gaps = (0..30).map(|i| {
                    let own = std::f32::consts::TAU * (i as f32 + crate::solid::GAP) / 30.0;
                    let gap = at * Vec3::new(own.cos(), 0.0, -own.sin());
                    (f32::atan2(gap.y, gap.x) - tooth).sin().hypot((f32::atan2(gap.y, gap.x) - tooth).cos() - 1.0)
                });
                assert!(gaps.fold(f32::MAX, f32::min) < 2e-3);
            }
        }
        assert!(
            mesh_turn(
                &[Vec3::ZERO, Vec3::X, Vec3::Y],
                0.005,
                &Part::new("pulley", Shape::Cylinder { radius: 0.1, length: 0.1 }, [5.0; 3], [0.5; 3])
            )
            .is_none()
        );
    }

    /// By hand: a belt round a square of 0.1 m, counter-clockwise, has its teeth towards the square's middle: the tops of
    /// the teeth (texture row `TEETH_TOP`) stand 0.345 of 5 mm, 1.725 mm, inside the line, its back 0.5 mm outside. At 5 mm a tooth the
    /// 0.3 m of three sides are 60 teeth, the last texture coordinate along it.
    #[test]
    fn a_belts_teeth_face_inwards_and_count_from_its_start() {
        let corners = [[0.0, 0.0], [0.1, 0.0], [0.1, 0.1], [0.0, 0.1]].map(|[x, y]: [f32; 2]| Vec3::new(x, y, 0.0));
        let mesh = band(&corners, 0.02, 0.005, &[Color::BLACK; 3], None, false, &[]);
        let points = mesh.attribute(Mesh::ATTRIBUTE_POSITION).and_then(|a| a.as_float3()).unwrap();
        let Some(bevy::mesh::VertexAttributeValues::Float32x2(uv)) = mesh.attribute(Mesh::ATTRIBUTE_UV_0) else {
            panic!("no texture coordinates")
        };
        let bottom = |row: f32| -> Vec<f32> {
            points.iter().zip(uv).filter(|(_, t)| t[1] == row && t[0] < 1e-6).map(|(p, _)| p[1]).collect()
        };
        assert!(bottom(TEETH_TOP).iter().all(|y| (y - 0.001725).abs() < 1e-6) && !bottom(TEETH_TOP).is_empty());
        assert!(bottom(TEETH_SIDE[0]).iter().all(|y| (y + 0.0005).abs() < 1e-6));
        let last = uv.iter().map(|t| t[0]).fold(0.0, f32::max);
        assert!((last - 60.0).abs() < 1e-3, "{last}");
        // The other way round, the teeth change sides with the turn.
        let back: Vec<Vec3> = corners.iter().rev().copied().collect();
        let mesh = band(&back, 0.02, 0.005, &[Color::BLACK; 3], None, false, &[]);
        let points = mesh.attribute(Mesh::ATTRIBUTE_POSITION).and_then(|a| a.as_float3()).unwrap();
        assert!(points.iter().all(|p| p[1] < 0.1 + 0.0005 + 1e-6), "the back outside, the teeth inside");
    }

    /// By hand, 144 pictures a second: at 3 m/s a belt goes on by 20.8 mm, 4.2 teeth of 5 mm, so its mean is drawn: without
    /// teeth, half as high (0.8625 of 1.725 mm). At 0.3 m/s it goes 2.1 mm, 0.42 teeth: as it was; at 0.2 m/s 0.28: its teeth.
    #[test]
    fn a_belts_teeth_too_fast_to_follow_are_their_mean() {
        let at = |x: f32| vec![Vec3::new(x, 0.0, 0.0), Vec3::new(x + 1.0, 0.0, 0.0)];
        let teeth = |speed: f32| went(&at(0.2), &at(0.2 - speed / 144.0), 0.005);
        assert!((teeth(3.0) - 4.167).abs() < 1e-3);
        // Its other motion, across, is none along itself.
        assert_eq!(went(&at(0.2), &[Vec3::new(0.2, 0.1, 0.0), Vec3::new(1.2, 0.1, 0.0)], 0.005), 0.0);
        for (speed, was, is) in [(3.0, false, true), (0.3, false, false), (0.3, true, true), (0.2, true, false)] {
            assert_eq!(crate::motion::belt(was, teeth(speed)), is, "{speed} m/s");
        }
        let high = |fast| {
            let mesh = band(&at(0.0), 0.02, 0.005, &[Color::BLACK], None, fast, &[]);
            let points = mesh.attribute(Mesh::ATTRIBUTE_POSITION).unwrap().as_float3().unwrap();
            points.iter().fold(f32::MIN, |h, p| h.max(p[1]))
        };
        assert!((high(false) - 0.001725).abs() < 1e-6 && (high(true) - 0.0008625).abs() < 1e-6, "{}", high(true));
        // Its 200 teeth lie in four pieces of 50, each of four faces.
        assert_eq!(band(&at(0.0), 0.02, 0.005, &[Color::BLACK], None, true, &[]).count_vertices(), 4 * 16);
    }
}
