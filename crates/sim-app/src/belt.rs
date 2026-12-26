//! Toothed belts: the strips of a belt the scene gives (`sim_core::scene::belt`), each meeting the next, drawn as one
//! rubber band with its teeth. The teeth are counted from where the strips begin, which is where the belt is clamped, so
//! that they keep their place on the belt and run round the pulleys with it as the strips move. They are cut out of a
//! texture (`look::teeth`), so that a belt of a thousand teeth is a mesh of a few dozen faces, made anew every frame.

use crate::look::{Design, TEETH_SIDE, TEETH_SOLID, TEETH_TOP, Textures, design};
use crate::*;
use bevy::mesh::Indices;

/// A belt's back and its teeth's height, in metres (an AT5's 2.7 mm in all, a little more to be seen), and how far the
/// middle between them, where the scene has the belt's line, lies from the back.
const BACK: f32 = 0.0016;
const TOOTH: f32 = 0.0016;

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
    let place = crate::look::place(part);
    let radius = crate::look::size_of(part).x / 2.0;
    let teeth = crate::solid::teeth(radius, pitch) as f32;
    // The belt's tooth nearest to the middle, on ahead by `off`.
    let off = ((along / pitch).floor() + 0.5) * pitch - along;
    let way = (points[middle + 1] - points[middle - 1]).normalize_or_zero();
    let arm = (points[middle] - place.translation).normalize_or_zero();
    let tooth = place.rotation.inverse() * (arm * (off / radius).cos() + way * (off / radius).sin());
    // As `solid::extruded` lays the outline: (u, v) to (x, y, -z).
    let turns = f32::atan2(-tooth.z, tooth.x) / std::f32::consts::TAU * teeth - crate::solid::GAP;
    Some(Quat::from_rotation_y((turns - turns.round()) / teeth * std::f32::consts::TAU))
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

/// The band through `points` (Bevy's coordinates), `width` wide, each strip between two of them in its own colour, none
/// on the strip `gap`; its teeth `pitch` apart. A `fast` one has its teeth's mean, which fill half their height, in their
/// place (`crate::motion`).
pub fn band(points: &[Vec3], width: f32, pitch: f32, colours: &[Color], gap: Option<usize>, fast: bool) -> Mesh {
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
    let mut along = 0.0;
    // Towards the inside of the turn, at a joint the middle of the two strips' own, so that the band is smooth.
    let inside = |i: usize| across.cross(strips[i].0).normalize_or(Vec3::Y);
    let at_joint = |i: usize| {
        let (before, after) = (inside(i.saturating_sub(1).min(strips.len() - 1)), inside(i.min(strips.len() - 1)));
        // A sharp corner stays one.
        if before.dot(after) > 0.7 { (before + after).normalize() } else { after }
    };
    for (i, (_, length)) in strips.iter().enumerate() {
        let (a, b) = (points[i], points[i + 1]);
        let (na, nb) = (at_joint(i), if i + 1 < strips.len() { at_joint(i + 1) } else { inside(i) });
        let (ua, ub) = (along / pitch, (along + length) / pitch);
        along += length;
        if gap == Some(i) {
            continue;
        }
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
        let (out, root, tip) = (-BACK, 0.0, TOOTH);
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
}

/// Draws the belts of the scene shown, each where its strips are now, in their colours (tension, warmth, load).
#[allow(clippy::too_many_arguments)]
pub fn sync_belts(
    state: Res<State>,
    mut commands: Commands,
    textures: Res<Textures>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut material: Local<Option<Handle<StandardMaterial>>>,
    mut drawn: Local<Vec<Drawn>>,
    mut belts: Query<&mut Belt>,
    cad: Query<(), With<CadPart>>,
    mut pulleys: Query<(&mut Transform, &crate::look::Drawn), Without<Belt>>,
) {
    let scene = &state.drawn;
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
        for (part, (entity, _)) in scene.parts.iter().zip(&state.parts) {
            if let Ok((mut at, drawn)) = pulleys.get_mut(*entity)
                && matches!(drawn.design, Design::Pulley(_))
                && let Some(turn) = mesh_turn(&points, pitch, part)
            {
                at.rotation *= turn;
            }
        }
        let mut colours: Vec<Color> =
            run.iter().map(|&k| load_color(&state, scene, k).unwrap_or_else(|| part_color(&scene.parts[k]))).collect();
        let mut gap = None;
        if torn {
            let (hung, tints, between) = cut(&points, &colours);
            (points, colours, gap) = (hung, tints, Some(between));
        }
        match drawn.get_mut(i) {
            Some(old) => {
                if let Ok(mut belt) = belts.get_mut(old.entity) {
                    belt.set_if_neq(Belt(run));
                }
                // Only what moved or changed colour is sent to the graphics card again.
                let fast = state.overlays.blur
                    && state.posed.is_none()
                    && crate::motion::belt(old.fast, went(&old.points, &points, pitch));
                if (&old.points, &old.colours, old.fast) != (&points, &colours, fast) {
                    let _ = meshes.insert(&old.mesh, band(&points, width, pitch, &colours, gap, fast));
                    // Its box moved with it, by which the camera decides what it sees.
                    commands.entity(old.entity).remove::<bevy::camera::primitives::Aabb>();
                    (old.points, old.colours, old.fast) = (points, colours, fast);
                }
            }
            None => {
                let mesh = meshes.add(band(&points, width, pitch, &colours, gap, false));
                let entity = commands
                    .spawn((Belt(run), Mesh3d(mesh.clone()), MeshMaterial3d(material.clone()), Transform::default()))
                    .id();
                drawn.push(Drawn { entity, mesh, points, colours, fast: false });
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
        let faces = |gap| band(&hung, 0.02, 0.005, &tints, gap, false).count_vertices();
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
    /// the teeth (texture row `TEETH_TOP`) stand 1.6 mm inside the line, its back 1.6 mm outside. At 5 mm a tooth the
    /// 0.3 m of three sides are 60 teeth, the last texture coordinate along it.
    #[test]
    fn a_belts_teeth_face_inwards_and_count_from_its_start() {
        let corners = [[0.0, 0.0], [0.1, 0.0], [0.1, 0.1], [0.0, 0.1]].map(|[x, y]: [f32; 2]| Vec3::new(x, y, 0.0));
        let mesh = band(&corners, 0.02, 0.005, &[Color::BLACK; 3], None, false);
        let points = mesh.attribute(Mesh::ATTRIBUTE_POSITION).and_then(|a| a.as_float3()).unwrap();
        let Some(bevy::mesh::VertexAttributeValues::Float32x2(uv)) = mesh.attribute(Mesh::ATTRIBUTE_UV_0) else {
            panic!("no texture coordinates")
        };
        let bottom = |row: f32| -> Vec<f32> {
            points.iter().zip(uv).filter(|(_, t)| t[1] == row && t[0] < 1e-6).map(|(p, _)| p[1]).collect()
        };
        assert!(bottom(TEETH_TOP).iter().all(|y| (y - TOOTH).abs() < 1e-6) && !bottom(TEETH_TOP).is_empty());
        assert!(bottom(TEETH_SIDE[0]).iter().all(|y| (y + BACK).abs() < 1e-6));
        let last = uv.iter().map(|t| t[0]).fold(0.0, f32::max);
        assert!((last - 60.0).abs() < 1e-3, "{last}");
        // The other way round, the teeth change sides with the turn.
        let back: Vec<Vec3> = corners.iter().rev().copied().collect();
        let mesh = band(&back, 0.02, 0.005, &[Color::BLACK; 3], None, false);
        let points = mesh.attribute(Mesh::ATTRIBUTE_POSITION).and_then(|a| a.as_float3()).unwrap();
        assert!(points.iter().all(|p| p[1] < 0.1 + BACK + 1e-6), "the back outside, the teeth inside");
    }

    /// By hand, 144 pictures a second: at 3 m/s a belt goes on by 20.8 mm, 4.2 teeth of 5 mm, so its mean is drawn: without
    /// teeth, half as high (0.8 of 1.6 mm). At 0.3 m/s it goes 2.1 mm, 0.42 teeth: as it was; at 0.2 m/s 0.28: its teeth.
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
            let mesh = band(&at(0.0), 0.02, 0.005, &[Color::BLACK], None, fast);
            let points = mesh.attribute(Mesh::ATTRIBUTE_POSITION).unwrap().as_float3().unwrap();
            points.iter().fold(f32::MIN, |h, p| h.max(p[1]))
        };
        assert!((high(false) - 0.0016).abs() < 1e-6 && (high(true) - 0.0008).abs() < 1e-6, "{}", high(true));
        assert_eq!(band(&at(0.0), 0.02, 0.005, &[Color::BLACK], None, true).count_vertices(), 16);
    }
}
