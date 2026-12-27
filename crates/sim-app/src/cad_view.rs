//! CAD in the 3D view: the solids of a STEP file being made into a machine (`sim_app::cad`), in the colour of the link each
//! is given to, with the joints' axes and the face picked; and the machine made of them, drawn with its links' own meshes.

use crate::*;
use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use sim_components::rigid::{M3, V3, add, mul};
use sim_components::step::Solid;

/// What the CAD tab's solids are drawn as: the file they are of, and an entity for each.
#[derive(Default)]
pub struct Solids {
    read: Option<std::time::Instant>,
    drawn: Vec<(Entity, Handle<StandardMaterial>)>,
}

/// A solid of the file.
#[derive(Component)]
pub struct CadSolid;

/// The scene's rotation and position as Bevy's, for points given in the scene's axes or the file's: Bevy's (x, y, z) is
/// (x, z, -y).
fn placed((rot, pos): &(M3, V3)) -> Transform {
    let column = |i: usize| to_bevy([rot[0][i], rot[1][i], rot[2][i]]);
    let turn = Quat::from_mat3(&Mat3::from_cols(column(0), column(1), column(2)));
    Transform::from_translation(to_bevy(*pos)).with_rotation(turn)
}

fn mesh(solid: &Solid) -> Mesh {
    let (mut points, mut normals, mut corners) = (Vec::new(), Vec::new(), Vec::new());
    for face in &solid.faces {
        let first = points.len() as u32;
        points.extend_from_slice(&face.positions);
        normals.extend_from_slice(&face.normals);
        corners.extend(face.triangles.iter().flatten().map(|i| first + i));
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, points)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_indices(Indices::U32(corners))
}

/// Draws the file's solids while the CAD tab shows them, each moved with its link.
pub fn draw_solids(
    state: Res<State>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut solids: Local<Solids>,
    mut transforms: Query<&mut Transform, With<CadSolid>>,
    mut gizmos: Gizmos,
) {
    let work = state.model.views.cad.as_ref().filter(|_| state.model.views.cad_shown);
    if work.map(|w| w.read) != solids.read {
        solids.drawn.drain(..).for_each(|(entity, _)| commands.entity(entity).despawn());
        solids.read = work.map(|w| w.read);
        for solid in work.iter().flat_map(|w| &w.model.solids) {
            // Both sides: a solid whose surface has gaps, or whose file turns a face round, still shows.
            let look = StandardMaterial { double_sided: true, cull_mode: None, ..default() };
            let material = materials.add(look);
            let drawn = (Mesh3d(meshes.add(mesh(solid))), MeshMaterial3d(material.clone()), Transform::default());
            solids.drawn.push((commands.spawn((drawn, CadSolid)).id(), material));
        }
    }
    let Some(work) = work else { return };
    let places = work.plan.places(&work.at);
    let links = work.links();
    for (s, (entity, material)) in solids.drawn.iter().enumerate() {
        let link = links[s];
        if let Ok(mut transform) = transforms.get_mut(*entity) {
            transform.set_if_neq(placed(&places[link.unwrap_or(0)]));
        }
        let own = work.model.solids[s].color.map_or(Color::srgb(0.55, 0.57, 0.6), |[r, g, b]| Color::srgb(r, g, b));
        let colour = match link {
            None => own.with_luminance(0.6),
            Some(0) => Color::srgb(0.35, 0.37, 0.4),
            Some(k) => palette(ui::colours()[(k - 1) % ui::colours().len()]),
        };
        if materials.get(material).is_some_and(|m| m.base_color != colour)
            && let Some(mut m) = materials.get_mut(material)
        {
            m.base_color = colour;
        }
    }
    let at = |link: usize, p: V3| to_bevy(add(mul(&places[link].0, p), places[link].1));
    if let Some((s, f)) = work.picked {
        let face = &work.model.solids[s].faces[f];
        for t in &face.triangles {
            // A hair off the face, so that the lines are not in it.
            let corner = t.map(|i| {
                let (p, n) = (face.positions[i as usize], face.normals[i as usize]);
                at(links[s].unwrap_or(0), std::array::from_fn(|c| f64::from(p[c]) + 2e-4 * f64::from(n[c])))
            });
            gizmos.linestrip([corner[0], corner[1], corner[2], corner[0]], palette(ui::measured()));
        }
    }
    let [low, high] = state.bounds.map_or([Vec3::ZERO, Vec3::ONE], |(l, h)| [l, h]);
    let long = f64::from(0.15 * (high - low).length());
    for (k, joint) in work.plan.joints.iter().enumerate() {
        let size = joint.axis.iter().map(|a| a * a).sum::<f64>().sqrt().max(1e-12);
        let end = |by: f64| at(k, std::array::from_fn(|i| joint.origin[i] + by * joint.axis[i] / size));
        gizmos.arrow(end(-long), end(long), palette(ui::colours()[k % ui::colours().len()]));
    }
    if let Some(tool) = work.plan.tool {
        gizmos.sphere(Isometry3d::from_translation(at(work.plan.joints.len(), tool)), 0.03 * long as f32, Color::WHITE);
    }
}

/// The parts that stand for a link where it has no mesh of its own: they are not drawn beside one.
pub const STICKS: [&str; 8] = ["base", "base-ring", "link", "lever", "rail", "flange", "gearbox", "rotor-bar"];

/// The scene's frames that have a mesh, `<frame>.glb` in the config's `scene.meshes_dir` (`MeshSource`).
#[derive(Default)]
pub struct LinkMeshes {
    source: Option<(MeshSource, Vec<String>)>,
    drawn: Vec<(usize, Entity)>,
}

/// Whether links are drawn with meshes of their own, in place of the sticks.
#[derive(Resource, Default)]
pub struct Dressed(pub bool);

/// A link's mesh, by its place among the scene's frames, and how it lies in the link.
#[derive(Component)]
pub struct LinkMesh(pub usize, Transform);

pub fn draw_links(
    mut state: ResMut<State>,
    mut commands: Commands,
    mut links: Local<LinkMeshes>,
    mut dressed: ResMut<Dressed>,
    mut transforms: Query<(&mut Transform, &LinkMesh)>,
) {
    let state = &mut *state;
    let scene = &state.drawn;
    let hidden = state.model.views.machine_hidden();
    let same = links.source.as_ref().is_some_and(|(source, ids)| {
        !hidden && *source == state.meshes && ids.iter().eq(scene.frames.iter().map(|f| &f.id))
    });
    if !same {
        links.drawn.drain(..).for_each(|(_, entity)| commands.entity(entity).despawn());
        links.source = None;
        if !hidden && !scene.frames.is_empty() {
            for (i, frame) in scene.frames.iter().enumerate() {
                let Some(found) = state.meshes.mesh(&frame.id, 0) else { continue };
                let Some(world) = state.cad_files.take(&found.file) else { continue };
                let at = placed_link(&(frame.rot, frame.pos)) * found.place;
                let entity = commands.spawn((WorldAssetRoot(world), at, LinkMesh(i, found.place))).id();
                links.drawn.push((i, entity));
            }
            links.source = Some((state.meshes.clone(), scene.frames.iter().map(|f| f.id.clone()).collect()));
        }
    }
    dressed.0 = !links.drawn.is_empty();
    for (i, entity) in &links.drawn {
        if let (Ok((mut at, link)), Some(frame)) = (transforms.get_mut(*entity), scene.frames.get(*i)) {
            *at = placed_link(&(frame.rot, frame.pos)) * link.1;
        }
    }
}

/// `placed` for a glTF mesh, whose own axes are Bevy's: y up.
pub fn placed_link(frame: &(M3, V3)) -> Transform {
    let to_scene = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    let placed = placed(frame);
    placed.with_rotation(placed.rotation * to_scene)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_components::rigid::about;

    /// A point p of a link's frame is drawn where the scene has it, from the file's points and from the glTF's, which has p
    /// as (x, z, -y).
    #[test]
    fn a_link_is_drawn_where_the_scene_has_it() {
        let frame = (about([0.6, 0.0, 0.8], 0.7), [0.1, -0.2, 0.3]);
        let p = [0.05, 0.4, -0.3];
        let is = to_bevy(add(mul(&frame.0, p), frame.1));
        let raw = Vec3::from_array(p.map(|v| v as f32));
        assert!((placed(&frame) * raw).distance(is) < 1e-6);
        assert!((placed_link(&frame) * to_bevy(p)).distance(is) < 1e-6);
    }
}
