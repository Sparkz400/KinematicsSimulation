//! The section plane: what lies on one side of a plane across the scene is not drawn, and the parts cut read as solid
//! (`cut.wesl`). It is done where the materials are, not in the meshes: every part of the machine, drawn from its shape or
//! from a CAD file, belts, cables and the stand, is cut the same, wherever it moves, at the cost of its pixels alone. The
//! faces the cut leaves are worked out from each part's triangles (`sim_app::slice`), anew where it moves through the plane.

use crate::marks::Annotation;
use crate::*;
use bevy::material::OpaqueRendererMethod;
use bevy::pbr::{ExtendedMaterial, MaterialExtension, MaterialExtensionKey, MaterialExtensionPipeline};
use bevy::picking::mesh_picking::ray_cast::RayCastBackfaces;
use bevy::render::render_resource::{AsBindGroup, RenderPipelineDescriptor, SpecializedMeshPipelineError};
use bevy::shader::ShaderRef;

use sim_app::slice::slice;
use std::collections::{HashMap, HashSet};

/// A plane across one of the scene's axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Section {
    /// 0, 1 or 2: x, y or z.
    pub axis: usize,
    /// Where it stands on that axis, m.
    pub at: f64,
    /// What lies before the plane, towards lower values, is taken away, not what lies behind it.
    pub before: bool,
}

impl Section {
    pub fn follow(&mut self, tool: [f64; 3], offset: f64) {
        let at = tool[self.axis] + offset;
        if at.is_finite() {
            self.at = at;
        }
    }

    /// Through the middle of the machine, open towards the viewer in front of it.
    pub fn through(bounds: Option<(Vec3, Vec3)>, axis: usize) -> Self {
        let (low, high) = Self::range(bounds, axis);
        Self { axis, at: (low + high) / 2.0, before: axis == 1 }
    }

    /// How far the plane can go along an axis: over all the parts, wherever the axes take them.
    pub fn range(bounds: Option<(Vec3, Vec3)>, axis: usize) -> (f64, f64) {
        let (low, high) = bounds.unwrap_or((Vec3::splat(-1.0), Vec3::splat(1.0)));
        // Bevy's (x, y, z) is the scene's (x, z, -y).
        let (low, high) = [(low.x, high.x), (-high.z, -low.z), (low.y, high.y)][axis];
        (low as f64, high as f64)
    }

    /// The plane in Bevy's axes: its normal towards the side taken away, and its distance from the origin along that.
    pub fn plane(&self) -> Vec4 {
        let side = if self.before { -1.0 } else { 1.0 };
        let mut normal = [0.0; 3];
        normal[self.axis] = side;
        to_bevy(normal).extend((side * self.at) as f32)
    }

    /// Whether a place is on the side taken away.
    pub fn takes(&self, at: Vec3) -> bool {
        let plane = self.plane();
        plane.truncate().dot(at) > plane.w
    }

    /// The part of a look into the scene that is left: from the plane on, if it starts on the side taken away. `None`
    /// where it never comes to the other.
    pub fn ray(&self, ray: Ray3d) -> Option<Ray3d> {
        let plane = self.plane();
        let (over, along) = (plane.truncate().dot(ray.origin) - plane.w, plane.truncate().dot(*ray.direction));
        if over <= 0.0 {
            return Some(ray);
        }
        (along < 0.0).then(|| Ray3d { origin: ray.get_point(over / -along), ..ray })
    }
}

pub type CutMaterial = ExtendedMaterial<StandardMaterial, Cut>;

#[derive(Asset, AsBindGroup, TypePath, Clone, Debug, PartialEq)]
pub struct Cut {
    #[uniform(100)]
    plane: Vec4,
    /// How far apart the lines on a cut face are, m, and 1 for the material of such a face.
    #[uniform(101)]
    hatch: Vec4,
}

impl Cut {
    /// The plane, and for a cut face how far apart its lines are.
    pub fn lies(&self) -> (Vec4, Option<f32>) {
        (self.plane, (self.hatch.y != 0.0).then_some(self.hatch.x))
    }
}

/// The shader's name of its own: it is compiled in, not loaded.
const CUT_SHADER: Handle<Shader> = bevy::asset::uuid_handle!("0b7a5f0c-6d0e-4a7b-8f56-2f4f0f0d7c11");

impl MaterialExtension for Cut {
    fn fragment_shader() -> ShaderRef {
        CUT_SHADER.into()
    }
    fn prepass_fragment_shader() -> ShaderRef {
        CUT_SHADER.into()
    }
    /// The insides are drawn too: a CAD mesh that is not closed has no cut face, and shows them.
    fn specialize(
        _: &MaterialExtensionPipeline,
        descriptor: &mut RenderPipelineDescriptor,
        _: &bevy::mesh::MeshVertexBufferLayoutRef,
        _: MaterialExtensionKey<Self>,
    ) -> Result<(), SpecializedMeshPipelineError> {
        descriptor.primitive.cull_mode = None;
        Ok(())
    }
}

/// Takes the shader and the material into the app.
pub fn add(app: &mut App) {
    if let Some(mut shaders) = app.world_mut().get_resource_mut::<Assets<Shader>>() {
        let _ = shaders.insert(&CUT_SHADER, Shader::from_wesl(include_str!("cut.wesl"), "cut.wesl"));
    }
    app.add_plugins(MaterialPlugin::<CutMaterial>::default()).init_resource::<Cuts>().add_systems(
        PostUpdate,
        cap_parts
            .after(bevy::transform::TransformSystems::Propagate)
            .before(bevy::camera::visibility::VisibilitySystems::VisibilityPropagate)
            .before(bevy::asset::AssetEventSystems),
    );
}

/// Drawn cut: its own material, given back when the section is taken away.
#[derive(Component)]
pub struct Halved(pub Handle<StandardMaterial>);

/// A cut face, the child of the part it is of.
#[derive(Component)]
pub struct Face;

/// Per material of the parts cut, what stands in for it, and what its cut faces are drawn in.
#[derive(Resource, Default)]
pub struct Cuts(HashMap<AssetId<StandardMaterial>, [Handle<CutMaterial>; 2]>);

/// `material` as it is drawn cut, and as its cut faces are. An opaque one becomes one with holes, of which there are none:
/// only such a material's shader is asked where the lamps draw their shadows.
fn halved(material: &StandardMaterial, cut: &Cut) -> [CutMaterial; 2] {
    // Never ray traced (`live::why_not`), whatever the view is as these are made.
    let material = StandardMaterial { opaque_render_method: OpaqueRendererMethod::Forward, ..material.clone() };
    let mut base = material.clone();
    let face = StandardMaterial { normal_map_texture: None, base_color_texture: None, ..material };
    if base.alpha_mode == AlphaMode::Opaque {
        base.alpha_mode = AlphaMode::Mask(0.0);
    }
    let hatched = Cut { hatch: Vec4::new(cut.hatch.x, 1.0, 0.0, 0.0), ..cut.clone() };
    [CutMaterial { base, extension: cut.clone() }, CutMaterial { base: face, extension: hatched }]
}

/// Puts the cut material in the place of every part's own while there is a section, and theirs back after it. Marks, the
/// floor and the obstacles stay whole: they are no parts of the machine.
#[allow(clippy::type_complexity, clippy::too_many_arguments)]
pub fn cut_parts(
    state: Res<State>,
    mut commands: Commands,
    solids: Res<Assets<StandardMaterial>>,
    mut cuts: ResMut<Assets<CutMaterial>>,
    mut changes: MessageReader<AssetEvent<StandardMaterial>>,
    whole: Query<(Entity, &MeshMaterial3d<StandardMaterial>, Has<Annotation>), Without<ObstacleFace>>,
    half: Query<(Entity, Ref<Halved>)>,
    faces: Query<Entity, With<Face>>,
    mut made: ResMut<Cuts>,
    mut last: Local<Option<Cut>>,
) {
    let made = &mut made.0;
    let Some(section) = state.overlays.section else {
        changes.clear();
        if last.take().is_some() {
            made.clear();
            faces.iter().for_each(|face| commands.entity(face).despawn());
            for (entity, halved) in &half {
                commands.entity(entity).insert(MeshMaterial3d(halved.0.clone())).remove::<(
                    MeshMaterial3d<CutMaterial>,
                    Halved,
                    RayCastBackfaces,
                )>();
            }
        }
        return;
    };
    let size = state.bounds.map_or(1.0, |(low, high)| (high - low).length());
    let now = Cut { plane: section.plane(), hatch: Vec4::X * (0.006 * size).clamp(0.002, 0.03) };
    let moved = last.as_ref() != Some(&now);
    let changed: HashSet<_> =
        changes.read().filter_map(|e| if let AssetEvent::Modified { id } = e { Some(*id) } else { None }).collect();
    made.retain(|id, cut| {
        let Some(material) = solids.get(*id) else { return false };
        if moved || changed.contains(id) {
            for (cut, new) in cut.iter().zip(halved(material, &now)) {
                let _ = cuts.insert(cut, new);
            }
        }
        true
    });
    let mut cut_of = |own: &Handle<StandardMaterial>| {
        let material = solids.get(own)?;
        let cut = made.entry(own.id()).or_insert_with(|| halved(material, &now).map(|cut| cuts.add(cut)));
        Some(MeshMaterial3d(cut[0].clone()))
    };
    for (entity, MeshMaterial3d(own), annotation) in &whole {
        if annotation && state.stand != Some(entity) {
            continue;
        }
        let Some(cut) = cut_of(own) else { continue };
        commands
            .entity(entity)
            .insert((cut, Halved(own.clone()), RayCastBackfaces))
            .remove::<MeshMaterial3d<StandardMaterial>>();
    }
    // One whose own material is another by now (`paint_cad_parts`).
    for (entity, halved) in half.iter().filter(|(_, halved)| halved.is_changed()) {
        if let Some(cut) = cut_of(&halved.0) {
            commands.entity(entity).insert(cut);
        }
    }
    *last = Some(now);
}

/// Local bounds stay valid while a part moves. Include slice's 1e-5
/// corner bias and transform roundoff to keep grazing cuts.
#[derive(Clone, Copy)]
struct Bounds {
    centre: Vec3,
    extent: Vec3,
}

impl Bounds {
    fn of(body: &Mesh) -> Option<Self> {
        let vertices = body.try_attribute(Mesh::ATTRIBUTE_POSITION).ok()?.as_float3()?;
        let first = Vec3::from(*vertices.first()?);
        let (lo, hi) = vertices.iter().fold((first, first), |(lo, hi), v| {
            let p = Vec3::from(*v);
            (lo.min(p), hi.max(p))
        });
        Some(Self { centre: (lo + hi) * 0.5, extent: (hi - lo) * 0.5 })
    }

    fn misses(self, plane: Vec4) -> bool {
        let n = plane.truncate();
        let limit = n.abs().dot(self.extent) + 2e-5 * n.length() * (self.centre.abs() + self.extent).length();
        (n.dot(self.centre) - plane.w).abs() > limit
    }
}

/// Stream the triangles into the section instead of copying the entire CAD mesh.
fn cap(mesh: &Mesh, own: Vec4) -> Vec<[Vec3; 3]> {
    if let Ok(listed) = mesh.triangles() {
        return slice(listed.map(|t| t.vertices), own.truncate(), own.w);
    }
    if mesh.primitive_topology() == PrimitiveTopology::TriangleList
        && mesh.try_indices().is_err()
        && let Some(data) = mesh.try_attribute(Mesh::ATTRIBUTE_POSITION).ok().and_then(|v| v.as_float3())
    {
        return slice(data.as_chunks::<3>().0.iter().map(|t| t.map(Vec3::from)), own.truncate(), own.w);
    }
    Vec::new()
}

/// Gives every part cut the faces the plane leaves of it, once the parts are where this picture has them. A small part in a
/// large one (a bolt in its beam) is drawn over it: its face lies a hair nearer.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn cap_parts(
    state: Res<State>,
    cuts: Res<Cuts>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut changes: MessageReader<AssetEvent<Mesh>>,
    parts: Query<(Entity, &Mesh3d, &GlobalTransform, &Halved)>,
    mut faces: Query<(&Mesh3d, &mut GlobalTransform, &mut MeshMaterial3d<CutMaterial>), (With<Face>, Without<Halved>)>,
    // Per part its face, if it is cut at all, and what that was made of: the mesh and where the plane was in the part's axes.
    mut made: Local<HashMap<Entity, (Option<Entity>, AssetId<Mesh>, Vec4)>>,
    mut boxes: Local<HashMap<AssetId<Mesh>, Option<Bounds>>>,
) {
    let Some(section) = state.overlays.section else {
        changes.clear();
        boxes.clear();
        return made.clear();
    };
    let changed: HashSet<_> =
        changes.read().filter_map(|e| if let AssetEvent::Modified { id } = e { Some(*id) } else { None }).collect();
    if !boxes.is_empty() {
        boxes.retain(|id, _| !changed.contains(id) && meshes.contains(*id));
    }
    made.retain(|part, _| parts.contains(*part));
    let plane = section.plane();
    for (part, Mesh3d(mesh), place, halved) in &parts {
        let Some([_, material]) = cuts.0.get(&halved.0.id()) else { continue };
        let affine = place.affine();
        let normal = affine.matrix3.transpose() * plane.truncate();
        let own = normal.extend(plane.w - plane.truncate().dot(affine.translation.into()));
        let known = made.get(&part).filter(|(face, ..)| face.is_none_or(|face| faces.contains(face)));
        if let Some((face, of, was)) = known
            && *of == mesh.id()
            && was.abs_diff_eq(own, 1e-7)
            && !changed.contains(of)
        {
            if let Some((_, mut at, mut worn)) = face.and_then(|face| faces.get_mut(face).ok()) {
                *at = *place;
                worn.set_if_neq(MeshMaterial3d(material.clone()));
            }
            continue;
        }
        let Some(body) = meshes.get(mesh) else { continue };
        let bounds = boxes.entry(mesh.id()).or_insert_with(|| Bounds::of(body));
        let cut = if bounds.is_some_and(|b| b.misses(own)) { Vec::new() } else { cap(body, own) };
        let known = known.and_then(|(face, ..)| *face);
        if cut.is_empty() {
            known.into_iter().for_each(|face| commands.entity(face).despawn());
            made.insert(part, (None, mesh.id(), own));
            continue;
        }
        let (mut low, mut high) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        cut.iter().flatten().for_each(|p| (low, high) = (low.min(*p), high.max(*p)));
        let wide = affine.transform_vector3(high - low).length();
        let nearer = affine.inverse().transform_vector3(plane.truncate() * 2e-4 / (1.0 + 20.0 * wide));
        let corners: Vec<[f32; 3]> = cut.iter().flatten().map(|p| (*p + nearer).into()).collect();
        let facing = vec![own.truncate().normalize_or(Vec3::Y).to_array(); corners.len()];
        let face = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, corners)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, facing);
        let entity = match known.and_then(|entity| faces.get_mut(entity).ok().zip(Some(entity))) {
            Some(((mesh, mut at, mut worn), entity)) => {
                let _ = meshes.insert(&mesh.0, face);
                *at = *place;
                worn.set_if_neq(MeshMaterial3d(material.clone()));
                entity
            }
            None => {
                let looks = (Mesh3d(meshes.add(face)), MeshMaterial3d(material.clone()));
                // Never left out for being out of sight: its box changes with every cut.
                let face = (Face, looks, *place, bevy::camera::visibility::NoFrustumCulling, ChildOf(part));
                commands.spawn(face).id()
            }
        };
        made.insert(part, (Some(entity), mesh.id(), own));
    }
}

#[cfg(test)]
mod section_follow_tests {
    use super::*;
    #[test]
    fn broad_phase_keeps_grazing_and_oblique_sections() {
        let bounds = Bounds { centre: Vec3::new(0.0, 0.0, 3.0), extent: Vec3::ONE };
        // x+y+z ranges from 0 to 6. The test must also work for
        // unnormalised normals under a nonuniform scale.
        for scale in [0.01, 1., 25.] {
            assert!(!bounds.misses(Vec4::new(1., 1., 1., 6.00001) * scale));
            assert!(!bounds.misses(Vec4::new(1., 1., 1., 0.) * scale));
            assert!(bounds.misses(Vec4::new(1., 1., 1., 6.001) * scale));
            assert!(bounds.misses(Vec4::new(1., 1., 1., -0.01) * scale));
        }
    }

    #[test]
    fn section_and_inset_follow_the_same_tool() {
        let tool = [0.35, -0.5, 0.12];
        for (axis, coordinate) in tool.iter().enumerate() {
            let mut s = Section::through(None, axis);
            s.follow(tool, 0.001);
            assert!((s.at - coordinate - 0.001).abs() < 1e-14);
            let mut point = tool;
            point[axis] += 0.001;
            let p = s.plane();
            assert!((p.truncate().dot(to_bevy(point)) - p.w).abs() < 1e-6);
        }
        let target = to_bevy(tool);
        for view in 0..4 {
            let camera = inset_camera(target, view);
            let forward = camera.rotation * Vec3::NEG_Z;
            assert!(target.distance(camera.translation + forward * TOOL_VIEW_FROM.length()) < 1e-6);
        }
    }

    #[test]
    fn measurement_direction_handles_vertical_and_coincident_points() {
        let mut r = crate::measure::Reading {
            from: Vec3::ZERO,
            to: Vec3::new(3., 5., -4.),
            distance: 50_f32.sqrt(),
            angle: None,
            apart: None,
            overlap: false,
        };
        // 3-4-5 triangle in plan, rise 5 gives 45°. Bevy z points towards -y.
        let (xy, az, el) = r.direction().unwrap();
        assert_eq!(xy, 5.);
        assert!((az.unwrap() - 53.1301).abs() < 0.0001 && (el - 45.).abs() < 0.0001);
        r.to = Vec3::NEG_Y;
        assert_eq!(r.direction(), Some((0., None, -90.)));
        r.to = r.from;
        assert_eq!(r.direction(), None);
    }
}
