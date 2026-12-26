//! The measuring tool: two points picked on the machine, the straight way between them along each axis and the angle between
//! the faces or axes they lie on; or two parts, and the smallest distance between their surfaces as they are drawn. What is
//! picked goes with its part, so that the reading follows while the machine moves.

use crate::marks::Annotation;
use crate::*;
use bevy::math::Affine3A;
use sim_app::bvh::Bvh;
use sim_app::facets::triangles;
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Between {
    #[default]
    Points,
    Parts,
}

/// The tool while it is taken: what it measures between, and what was picked, two at most.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Measure {
    pub between: Between,
    pub picks: Vec<Pick>,
}

/// What a pick moves with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Anchor {
    /// A part, by its id and how many of that id come before it.
    Part(&'static str, usize),
    /// A link with a mesh of its own (`cad_view::draw_links`), by its place among the scene's frames.
    Link(usize),
    /// An obstacle of the config.
    Obstacle(usize),
    Stand,
    Floor,
    /// Where it was picked, whatever moves there: a belt runs through its place.
    Place,
}

/// Which way the surface faces at a point picked, in its part's own axes: a flat one's normal, or the axis of a round one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Way {
    Face(Vec3),
    Axis(Vec3),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pick {
    pub on: Anchor,
    /// The point, in the anchor's own axes and size (`place`).
    at: Vec3,
    way: Way,
}

/// What is measured, in the scene's lengths, m, and Bevy's axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reading {
    pub from: Vec3,
    pub to: Vec3,
    pub distance: f32,
    /// The angle between the two faces or axes, rad, and what it is between.
    pub angle: Option<(f32, Angle)>,
    /// How far two parallel faces, or two parallel axes, are apart square to them.
    pub apart: Option<f32>,
    /// The two parts' surfaces cross, or one part lies in the other: there is no distance between them.
    pub overlap: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Angle {
    Faces,
    Axes,
    /// A face and an axis: 0 where the axis runs along the face.
    FaceAxis,
}

impl Reading {
    /// Plan length, azimuth from +x towards +y and elevation from the xy
    /// plane in degrees. No azimuth for a vertical line or angles at zero.
    pub fn direction(&self) -> Option<(f32, Option<f32>, f32)> {
        let [x, y, z] = self.along();
        let xy = x.hypot(y);
        if self.overlap || !xy.is_finite() || !z.is_finite() || (xy == 0.0 && z == 0.0) {
            return None;
        }
        Some((xy, (xy > 0.0).then(|| y.atan2(x).to_degrees()), z.atan2(xy).to_degrees()))
    }

    /// The way from the first to the second along the scene's x, y and z.
    pub fn along(&self) -> [f32; 3] {
        let way = self.to - self.from;
        [way.x, -way.z, way.y]
    }
}

/// Two faces or axes this near to parallel are said to be so: what a mesh's rounding leaves, rad.
const PARALLEL: f32 = 2e-4;

/// Where an anchor stands: its own box of size 1 in Bevy's axes.
pub fn place(on: Anchor, scene: &Scene) -> Option<Affine3A> {
    Some(match on {
        Anchor::Part(id, nth) => part_transform(scene.parts.iter().filter(|p| p.id == id).nth(nth)?).compute_affine(),
        Anchor::Link(i) => cad_view::placed_link(&scene.frames.get(i).map(|f| (f.rot, f.pos))?).compute_affine(),
        Anchor::Obstacle(i) => {
            let at = scene.obstacles.get(i).filter(|o| !o.away)?.aabb;
            Transform::from_translation(to_bevy(at.centre)).with_scale(to_bevy(at.size).abs()).compute_affine()
        }
        Anchor::Stand | Anchor::Floor | Anchor::Place => Affine3A::IDENTITY,
    })
}

impl Pick {
    /// The point `at` on `on`'s surface, which faces along `normal` there.
    pub fn new(on: Anchor, scene: &Scene, at: Vec3, normal: Vec3) -> Option<Self> {
        let place = place(on, scene)?;
        let turn = place.to_scale_rotation_translation().1.inverse();
        let normal = turn * normal.normalize_or_zero();
        let part = match on {
            Anchor::Part(id, nth) => scene.parts.iter().filter(|p| p.id == id).nth(nth),
            _ => None,
        };
        // As `part_transform` stands them up.
        let axis = part.and_then(|p| match p.shape {
            Shape::Cylinder { .. } | Shape::Screw { .. } => Some(Vec3::Y),
            Shape::Segment { .. } if p.is_round() => Some(Vec3::X),
            _ => None,
        });
        let way = match axis {
            Some(axis) if normal.dot(axis).abs() < 0.5 => Way::Axis(axis),
            _ => Way::Face(normal),
        };
        Some(Self { on, at: place.inverse().transform_point3(at), way })
    }

    /// The point, the way its surface faces and, on a round part, a point of its axis, where they are in `scene`.
    fn now(&self, scene: &Scene) -> Option<(Vec3, Way, Vec3)> {
        let place = place(self.on, scene)?;
        let turn = place.to_scale_rotation_translation().1;
        let at = place.transform_point3(self.at);
        Some(match self.way {
            Way::Face(normal) => (at, Way::Face(turn * normal), at),
            Way::Axis(axis) => (at, Way::Axis(turn * axis), place.transform_point3(Vec3::ZERO)),
        })
    }
}

/// The points picked, as they are in `scene`.
pub fn points(measure: &Measure, scene: &Scene) -> Vec<Vec3> {
    measure.picks.iter().filter_map(|p| Some(p.now(scene)?.0)).collect()
}

/// What two points picked say.
fn between_points(a: &Pick, b: &Pick, scene: &Scene) -> Option<Reading> {
    let ((from, wa, ca), (to, wb, cb)) = (a.now(scene)?, b.now(scene)?);
    let (angle, square) = match (wa, wb) {
        (Way::Face(a), Way::Face(b)) => ((between(a, b), Angle::Faces), Some(a)),
        (Way::Axis(a), Way::Axis(b)) => ((between(a, b), Angle::Axes), None),
        (Way::Face(face), Way::Axis(axis)) | (Way::Axis(axis), Way::Face(face)) => {
            ((std::f32::consts::FRAC_PI_2 - between(face, axis), Angle::FaceAxis), Some(face))
        }
    };
    let apart = (angle.0 < PARALLEL).then(|| match (square, wa) {
        // From the axis, not from the point on the round part's skin.
        (Some(normal), _) => (cb - ca).dot(normal).abs(),
        (None, Way::Axis(axis) | Way::Face(axis)) => (cb - ca).reject_from(axis).length(),
    });
    Some(Reading { from, to, distance: from.distance(to), angle: Some(angle), apart, overlap: false })
}

/// The angle between two lines, 0 to a right angle, rad: by both its sine and its cosine, or a small one is lost to rounding.
fn between(a: Vec3, b: Vec3) -> f32 {
    a.cross(b).length().atan2(a.dot(b).abs())
}

/// A body: its meshes' triangles in their own axes, and where each stands.
type Body = Vec<(Arc<Bvh>, Affine3A)>;

/// The smallest distance between two bodies' surfaces.
fn between_parts(a: &Body, b: &Body) -> Option<Reading> {
    let mut best: Option<(Vec3, Vec3, f32)> = None;
    for (one, at) in a {
        for (other, there) in b {
            best = one.nearest(at, other, there, best.map_or(f32::INFINITY, |b| b.2)).or(best);
        }
    }
    let (from, to, distance) = best?;
    // One closed body in another touches it nowhere.
    let inside = |outer: &Body, inner: &Body| {
        inner.iter().filter_map(|(body, at)| Some((body.corner()?, at))).any(|(p, at)| {
            let p = at.transform_point3(p);
            outer.iter().any(|(body, at)| body.holds(at.inverse().transform_point3(p)))
        })
    };
    let overlap = distance == 0.0 || inside(a, b) || inside(b, a);
    let distance = if overlap { 0.0 } else { distance };
    Some(Reading { from, to, distance, angle: None, apart: None, overlap })
}

/// The trees of the meshes measured, for as long as they are.
#[derive(Default)]
pub struct Trees(HashMap<AssetId<Mesh>, Arc<Bvh>>);

/// Reads the tool, where the scene shown has what was picked.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn read(
    mut state: ResMut<State>,
    meshes: Res<Assets<Mesh>>,
    mut changes: MessageReader<AssetEvent<Mesh>>,
    transforms: TransformHelper,
    children: Query<&Children>,
    drawn: Query<&Mesh3d, (Without<Annotation>, Without<section::Face>)>,
    belts: Query<(Entity, &belt::Belt)>,
    links: Query<(Entity, &cad_view::LinkMesh)>,
    obstacles: Query<(Entity, &ObstacleFace)>,
    stands: Query<&Mesh3d, Without<section::Face>>,
    mut trees: Local<Trees>,
    mut last: Local<(Vec<(usize, Affine3A)>, Option<Reading>)>,
) {
    let state = &mut *state;
    changes.read().for_each(|e| {
        if let AssetEvent::Modified { id } | AssetEvent::Removed { id } = e {
            trees.0.remove(id);
        }
    });
    let Some([a, b]) = state.measure.as_ref().and_then(|m| <[Pick; 2]>::try_from(m.picks.clone()).ok()) else {
        state.reading = None;
        *trees = Trees::default();
        return;
    };
    if state.measure.as_ref().is_some_and(|m| m.between == Between::Points) {
        state.reading = between_points(&a, &b, &state.drawn);
        return;
    }
    let mut body = |on: Anchor| -> Body {
        let root = match on {
            Anchor::Part(id, nth) => {
                let index = state.drawn.parts.iter().enumerate().filter(|(_, p)| p.id == id).nth(nth).map(|(i, _)| i);
                let belt = index.and_then(|i| belts.iter().find(|(_, b)| b.0.contains(&i)));
                belt.map(|(e, _)| e).or_else(|| index.and_then(|i| state.parts.get(i)).map(|(e, _)| *e))
            }
            Anchor::Link(i) => links.iter().find(|(_, link)| link.0 == i).map(|(e, _)| e),
            Anchor::Obstacle(i) => obstacles.iter().find(|(_, face)| face.0 == i).map(|(e, _)| e),
            Anchor::Stand => state.stand,
            Anchor::Floor => state.floor.map(|(e, ..)| e),
            Anchor::Place => None,
        };
        let Some(root) = root else { return Vec::new() };
        let own =
            if matches!(on, Anchor::Stand | Anchor::Floor) { stands.get(root).ok() } else { drawn.get(root).ok() };
        let below = children.iter_descendants(root).filter_map(|e| Some((e, drawn.get(e).ok()?)));
        let pieces = own.map(|m| (root, m)).into_iter().chain(below);
        pieces
            .filter_map(|(entity, mesh)| {
                let at = transforms.compute_global_transform(entity).ok()?.affine();
                // One drawn at size 0 is not there.
                if at.matrix3.determinant().abs() < 1e-18 {
                    return None;
                }
                let tree = match trees.0.get(&mesh.id()) {
                    Some(tree) => tree.clone(),
                    None => {
                        let all = triangles(meshes.get(mesh.id())?);
                        let tree = Arc::new(Bvh::new(&all));
                        trees.0.insert(mesh.id(), tree.clone());
                        tree
                    }
                };
                Some((tree, at))
            })
            .collect()
    };
    let (a, b) = (body(a.on), body(b.on));
    // Standing still, there is nothing new to be found.
    let now: Vec<_> = a.iter().chain(&b).map(|(tree, at)| (Arc::as_ptr(tree) as usize, *at)).collect();
    if last.0 != now {
        *last = (now, between_parts(&a, &b));
    }
    state.reading = last.1;
}

/// The corner of the face hit nearest to the pointer, within a few of the window's pixels, or the point hit.
pub fn snapped(hit: Vec3, corners: Option<[Vec3; 3]>, seen: impl Fn(Vec3) -> Option<f32>) -> Vec3 {
    let near = corners.into_iter().flatten().filter_map(|c| Some((seen(c)?, c)));
    near.min_by(|a, b| a.0.total_cmp(&b.0)).filter(|(away, _)| *away < 9.0).map_or(hit, |(_, c)| c)
}

/// The way measured, drawn over everything: its ends, and dashed its three legs along the axes.
pub fn draw(state: Res<State>, mut gizmos: Gizmos<OnTop>) {
    let Some(measure) = &state.measure else { return };
    let color = palette(ui::chalk());
    let size = marks::scale(state.bounds) * 0.008;
    if measure.between == Between::Points {
        for at in points(measure, &state.drawn) {
            gizmos.sphere(Isometry3d::from_translation(at), size, color);
        }
    }
    if let Some(Reading { from, to, overlap: false, .. }) = state.reading {
        gizmos.line(from, to, color);
        // x, then y, then z of the scene.
        let (a, b) = (Vec3::new(to.x, from.y, from.z), Vec3::new(to.x, from.y, to.z));
        for (from, to, color) in [
            (from, a, Color::srgb_u8(235, 85, 85)),
            (a, b, Color::srgb_u8(95, 205, 105)),
            (b, to, Color::srgb_u8(95, 150, 245)),
        ] {
            if from.distance(to) > 1e-4 {
                gizmos.line(from, to, color.with_alpha(0.7));
            }
        }
    }
}

/// Lines drawn over the machine, not hidden by it.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct OnTop;

#[cfg(test)]
mod tests {
    use super::*;

    fn scene(parts: Vec<Part>) -> Scene {
        Scene { parts, ..Scene::default() }
    }

    fn block(id: &'static str, at: [f64; 3]) -> Part {
        Part::new(id, Shape::Box { size: [0.2, 0.2, 0.2] }, at, [0.5; 3])
    }

    /// By hand: from the right face of one block to the left face of another 0.5 m further right and 0.1 m up, the faces
    /// are parallel and 0.3 m apart. The second block then moves 0.1 m on and turns by 30 degrees about y: the point goes
    /// with it and the faces stand at 30 degrees.
    #[test]
    fn two_points_are_measured_and_go_with_their_parts() {
        let parts = |x: f64, turn: f64| scene(vec![block("a", [0.0; 3]), block("b", [x, 0.0, 0.1]).turned(turn)]);
        let start = parts(0.5, 0.0);
        let a = Pick::new(Anchor::Part("a", 0), &start, Vec3::new(0.1, 0.0, 0.0), Vec3::X).unwrap();
        let b = Pick::new(Anchor::Part("b", 0), &start, Vec3::new(0.4, 0.1, 0.0), Vec3::NEG_X).unwrap();
        let reading = between_points(&a, &b, &start).unwrap();
        assert!((reading.distance - 0.3f32.hypot(0.1)).abs() < 1e-6);
        assert!(reading.along().iter().zip([0.3, 0.0, 0.1]).all(|(a, b)| (a - b).abs() < 1e-6), "{reading:?}");
        let (angle, of) = reading.angle.unwrap();
        assert!(angle < 1e-6 && of == Angle::Faces && (reading.apart.unwrap() - 0.3).abs() < 1e-6);

        let reading = between_points(&a, &b, &parts(0.6, 30f64.to_radians())).unwrap();
        assert!((reading.angle.unwrap().0.to_degrees() - 30.0).abs() < 1e-3 && reading.apart.is_none());
        let end = [0.6 - 0.1 * 30f32.to_radians().cos(), 0.1 - 0.1 * 30f32.to_radians().sin()];
        assert!(reading.to.distance(Vec3::new(end[0], end[1], 0.0)) < 1e-6, "{reading:?}");
    }

    /// Two rollers side by side, clicked on their skins: 0.3 m between their axes, which run along each other; and along the
    /// floor, 0.4 m over it.
    #[test]
    fn round_parts_are_measured_by_their_axes() {
        let roller = |x: f64| Part::new("roll", Shape::Cylinder { radius: 0.05, length: 0.2 }, [x, 0.0, 0.4], [0.5; 3]);
        let scene = scene(vec![roller(0.0), roller(0.3)]);
        let a = Pick::new(Anchor::Part("roll", 0), &scene, Vec3::new(0.0, 0.45, 0.02), Vec3::Y).unwrap();
        let b = Pick::new(Anchor::Part("roll", 1), &scene, Vec3::new(0.25, 0.4, -0.03), Vec3::NEG_X).unwrap();
        let reading = between_points(&a, &b, &scene).unwrap();
        assert!(reading.angle.is_some_and(|(angle, of)| angle < 1e-5 && of == Angle::Axes));
        assert!((reading.apart.unwrap() - 0.3).abs() < 1e-6, "{reading:?}");
        let floor = Pick::new(Anchor::Floor, &scene, Vec3::new(0.2, 0.0, 0.3), Vec3::Y).unwrap();
        let reading = between_points(&a, &floor, &scene).unwrap();
        assert!(reading.angle.is_some_and(|(angle, of)| angle < 1e-5 && of == Angle::FaceAxis));
        assert!((reading.apart.unwrap() - 0.4).abs() < 1e-6, "{reading:?}");
    }

    /// Two bodies 0.3 m apart; one within the other; and the same drawn stretched to twice its width.
    #[test]
    fn two_parts_are_as_far_apart_as_their_surfaces() {
        let cube: Vec<_> = Mesh::from(Cuboid::new(1.0, 1.0, 1.0)).triangles().unwrap().map(|t| t.vertices).collect();
        let cube = Arc::new(Bvh::new(&cube));
        let at = |x: f32, scale: Vec3| {
            vec![(cube.clone(), Transform::from_xyz(x, 0.0, 0.0).with_scale(scale).compute_affine())]
        };
        let small = Vec3::splat(0.2);
        let reading = between_parts(&at(0.0, small), &at(0.5, small)).unwrap();
        assert!((reading.distance - 0.3).abs() < 1e-6 && !reading.overlap, "{reading:?}");
        let reading = between_parts(&at(0.0, Vec3::new(0.4, 0.2, 0.2)), &at(0.5, small)).unwrap();
        assert!((reading.distance - 0.2).abs() < 1e-6, "{reading:?}");
        let reading = between_parts(&at(0.0, small), &at(0.0, Vec3::ONE)).unwrap();
        assert!(reading.overlap && reading.distance == 0.0);
        assert!(between_parts(&at(0.0, small), &at(0.15, small)).unwrap().overlap);
    }

    /// A beam 2 x 0.1 x 0.1 m along x and the edge of a plate 0.02 m thick, turned by 30 degrees about z, whose middle lies
    /// 0.3 m over the beam's. By hand: the plate, 0.4 m wide, has its lowest corner 0.2 sin 30 + 0.01 cos 30 = 0.10866 m
    /// under its middle, so 0.3 - 0.05 - 0.10866 = 0.14134 m are left between them, straight up; the same from either part,
    /// and with a mirrored beam. The beam's own axes, in which it is a cube, are no measure for what is nearest.
    #[test]
    fn stretched_and_turned_parts_are_measured_in_the_scenes_lengths() {
        let cube: Vec<_> = Mesh::from(Cuboid::new(1.0, 1.0, 1.0)).triangles().unwrap().map(|t| t.vertices).collect();
        let cube = Arc::new(Bvh::new(&cube));
        let body = |at: Transform| vec![(cube.clone(), at.compute_affine())];
        let plate = Transform::from_xyz(0.0, 0.3, 0.0)
            .with_rotation(Quat::from_rotation_z(30f32.to_radians()))
            .with_scale(Vec3::new(0.4, 0.02, 0.1));
        for x in [2.0, -2.0] {
            let beam = Transform::from_scale(Vec3::new(x, 0.1, 0.1));
            for (a, b) in [(body(beam), body(plate)), (body(plate), body(beam))] {
                let reading = between_parts(&a, &b).unwrap();
                assert!((reading.distance - 0.14134).abs() < 1e-5 && !reading.overlap, "{reading:?}");
                let way = reading.to - reading.from;
                assert!(way.x.abs() < 1e-5 && way.z.abs() < 0.1 + 1e-5, "{reading:?}");
            }
        }
    }

    #[test]
    fn a_click_near_a_corner_takes_the_corner() {
        let corners = Some([Vec3::ZERO, Vec3::X, Vec3::Y]);
        let seen = |p: Vec3| Some(p.distance(Vec3::new(0.95, 0.0, 0.0)) * 100.0);
        assert_eq!(snapped(Vec3::new(0.95, 0.0, 0.0), corners, seen), Vec3::X);
        let middle = Vec3::new(0.3, 0.3, 0.0);
        assert_eq!(snapped(middle, corners, |p| Some(p.distance(middle) * 100.0)), middle);
    }
}
