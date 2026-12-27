//! What the 3D view shows, for a ray-traced picture (`sim_app::tracer`): every part as the view has it, with its material,
//! cut where the section cuts it, the lamps, the room and the floor; not the marks and labels.

use crate::section::CutMaterial;
use crate::*;
use bevy::camera::Exposure;
use bevy::core_pipeline::tonemapping::TonemappingLuts;
use bevy::mesh::{Indices, VertexAttributeValues};
use sim_app::bvh::Bvh;
use sim_app::tracer::{self, Cover, Eye, Face, Picture, Surface, Tones};
use std::collections::HashMap;

/// The scene, from where it is looked at, and how its light comes to the screen.
pub fn gather(world: &mut World) -> Option<(tracer::World, Eye, Tones)> {
    let state = world.resource::<State>();
    let (light, stand) = (state.panels.light, state.stand);
    let clear = state.posed.as_ref().is_some_and(|posed| posed.clear);
    let mut cameras = world.query_filtered::<(&Camera, &GlobalTransform, &Projection), With<WorldCamera>>();
    let (camera, place, lens) = cameras.single(world).ok()?;
    let eye = Eye {
        world_from_clip: place.to_matrix() * camera.clip_from_view().inverse(),
        at: (!matches!(lens, Projection::Orthographic(_))).then(|| place.translation()),
        lens: None,
    };
    type Worn<'a> = (
        Option<&'a MeshMaterial3d<StandardMaterial>>,
        Option<&'a MeshMaterial3d<CutMaterial>>,
        Option<&'a MeshMaterial3d<stage::FloorMaterial>>,
    );
    type Mark = (Has<marks::Annotation>, Has<hall::Around>);
    let mut drawn = world.query::<(Entity, &Mesh3d, &GlobalTransform, &InheritedVisibility, Mark, Worn)>();
    let (meshes, images) = (world.resource::<Assets<Mesh>>(), world.resource::<Assets<Image>>());
    let solids = world.resource::<Assets<StandardMaterial>>();
    let cuts = world.resource::<Assets<CutMaterial>>();
    let floors = world.resource::<Assets<stage::FloorMaterial>>();
    let mut taken = Taken { images, pictures: Vec::new(), known: HashMap::new() };
    let (mut corners, mut faces, mut surfaces) = (Vec::new(), Vec::new(), Vec::new());
    let mut known: HashMap<bevy::asset::UntypedAssetId, u32> = HashMap::new();
    for (entity, Mesh3d(mesh), place, seen, (mark, around), (solid, cut, floor)) in drawn.iter(world) {
        if !seen.get() || (mark && !around && stand != Some(entity)) || (clear && floor.is_some()) {
            continue;
        }
        let Some(mesh) = meshes.get(mesh) else { continue };
        let ids = (solid.map(|m| m.id().untyped()), cut.map(|m| m.id().untyped()), floor.map(|m| m.id().untyped()));
        let Some(id) = ids.0.or(ids.1).or(ids.2) else { continue };
        let surface = match known.get(&id) {
            Some(surface) => *surface,
            None => {
                let looks = if let Some(material) = solid.and_then(|m| solids.get(m)) {
                    taken.surface(material)
                } else if let Some(material) = cut.and_then(|m| cuts.get(m)) {
                    let (plane, hatch) = material.extension.lies();
                    let looks = taken.surface(&material.base);
                    match hatch {
                        Some(apart) => Surface { hatch: Some((plane, apart)), ..looks },
                        None => Surface { cut: Some(plane), ..looks },
                    }
                } else if let Some(material) = floor.and_then(|m| floors.get(m)) {
                    Surface { fade: Some(material.extension.fades()), ..taken.surface(&material.base) }
                } else {
                    continue;
                };
                surfaces.push(looks);
                known.insert(id, surfaces.len() as u32 - 1);
                surfaces.len() as u32 - 1
            }
        };
        add(mesh, place, surface, &mut corners, &mut faces);
    }
    let exposure = Exposure::default().exposure();
    let [room, sky] = stage::surroundings(light).map(|(image, brightness)| cube(&image, brightness * exposure));
    let lamps = stage::lamps(light).map(|(towards, spread, lux, color)| tracer::Lamp {
        towards: towards.normalize(),
        spread,
        light: color.to_linear().to_vec3() * lux * exposure,
    });
    let scene = tracer::World {
        bodies: Bvh::new(&corners),
        faces,
        surfaces,
        pictures: taken.pictures,
        lamps: lamps.to_vec(),
        room,
        backdrop: (!clear).then_some(sky),
    };
    Some((scene, eye, tones(images.get(&world.resource::<TonemappingLuts>().tony_mc_mapface)?)?))
}

/// The textures taken so far, by the app's image.
struct Taken<'a> {
    images: &'a Assets<Image>,
    pictures: Vec<Picture>,
    known: HashMap<AssetId<Image>, Option<usize>>,
}

impl Taken<'_> {
    fn picture(&mut self, image: &Option<Handle<Image>>) -> Option<usize> {
        let id = image.as_ref()?.id();
        if let Some(known) = self.known.get(&id) {
            return *known;
        }
        let taken = self.images.get(id).and_then(texels).map(|picture| {
            self.pictures.push(picture);
            self.pictures.len() - 1
        });
        self.known.insert(id, taken);
        taken
    }

    fn surface(&mut self, of: &StandardMaterial) -> Surface {
        Surface {
            color: of.base_color.to_linear().to_vec4(),
            metallic: of.metallic,
            roughness: of.perceptual_roughness,
            reflectance: of.reflectance,
            glow: of.emissive.to_vec3(),
            unlit: of.unlit,
            cover: match of.alpha_mode {
                AlphaMode::Opaque => Cover::Whole,
                AlphaMode::Mask(least) => Cover::Holes(least),
                _ => Cover::Glass,
            },
            two_sided: of.cull_mode.is_none(),
            color_map: self.picture(&of.base_color_texture),
            normal_map: self.picture(&of.normal_map_texture),
            metal_map: self.picture(&of.metallic_roughness_texture),
            glow_map: self.picture(&of.emissive_texture),
            uv: of.uv_transform,
            ..default()
        }
    }
}

/// An image's largest size with 8 bits a channel; `None` for one of another kind, whose material is then plain.
fn texels(image: &Image) -> Option<Picture> {
    let of = &image.texture_descriptor;
    let srgb = match of.format {
        TextureFormat::Rgba8UnormSrgb => true,
        TextureFormat::Rgba8Unorm => false,
        _ => {
            let own = image.clone().try_into_dynamic().ok()?.to_rgba8();
            let size = [own.width() as usize, own.height() as usize];
            return Some(Picture { size, texels: own.into_raw().as_chunks().0.to_vec(), srgb: of.format.is_srgb() });
        }
    };
    let size = [of.size.width as usize, of.size.height as usize];
    let texels = image.data.as_ref()?.as_chunks::<4>().0.get(..size[0] * size[1])?.to_vec();
    Some(Picture { size, texels, srgb })
}

/// The triangles of a mesh, where it stands.
fn add<'a>(mesh: &'a Mesh, place: &GlobalTransform, surface: u32, corners: &mut Vec<[Vec3; 3]>, faces: &mut Vec<Face>) {
    let Some(at) = mesh.try_attribute(Mesh::ATTRIBUTE_POSITION).ok().and_then(|at| at.as_float3()) else { return };
    if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
        return;
    }
    let affine = place.affine();
    let turn = affine.matrix3.inverse().transpose();
    // A mirrored part's corners run round the other way.
    let mirrored = affine.matrix3.determinant() < 0.0;
    let of = |attribute| mesh.try_attribute(attribute).ok();
    let normals = of(Mesh::ATTRIBUTE_NORMAL).and_then(|n| n.as_float3());
    let uv = match of(Mesh::ATTRIBUTE_UV_0) {
        Some(VertexAttributeValues::Float32x2(uv)) => Some(uv),
        _ => None,
    };
    let four = |values: Option<&'a VertexAttributeValues>| {
        if let Some(VertexAttributeValues::Float32x4(v)) = values { Some(v) } else { None }
    };
    let (tangents, colors) = (four(of(Mesh::ATTRIBUTE_TANGENT)), four(of(Mesh::ATTRIBUTE_COLOR)));
    let mut triangle = |mut t: [usize; 3]| {
        if mirrored {
            t.swap(1, 2);
        }
        if t.iter().any(|i| *i >= at.len()) {
            return;
        }
        let own = t.map(|i| affine.transform_point3(at[i].into()));
        let flat = (own[1] - own[0]).cross(own[2] - own[0]).normalize_or_zero();
        // One that has no area is met by no ray, and has no normal either.
        if flat == Vec3::ZERO {
            return;
        }
        corners.push(own);
        faces.push(Face {
            normals: t
                .map(|i| normals.map_or(flat, |n| Vec3::from(turn * bevy::math::Vec3A::from(n[i])).normalize_or(flat))),
            uv: t.map(|i| uv.map_or(Vec2::ZERO, |uv| uv[i].into())),
            tangents: t.map(|i| {
                let own = tangents.map_or(Vec4::ZERO, |t| t[i].into());
                affine.transform_vector3(own.truncate()).normalize_or_zero().extend(own.w)
            }),
            colors: t.map(|i| colors.map_or(Vec4::ONE, |c| c[i].into())),
            surface,
        });
    };
    match mesh.try_indices() {
        Ok(Indices::U16(list)) => list.as_chunks::<3>().0.iter().for_each(|t| triangle(t.map(usize::from))),
        Ok(Indices::U32(list)) => list.as_chunks::<3>().0.iter().for_each(|t| triangle(t.map(|i| i as usize))),
        Err(_) => (0..at.len() / 3).for_each(|i| triangle([3 * i, 3 * i + 1, 3 * i + 2])),
    }
}

/// A cubemap's light, so many times as bright.
fn cube(image: &Image, bright: f32) -> tracer::Room {
    let size = image.width();
    // Bevy looks a cubemap up mirrored in z, as every graphics card has it; the tracer takes its faces as they are.
    let texel = |i: u32| {
        let (x, y, face) = (i % size, i / size % size, i / (size * size));
        let (x, y) = if face == 2 || face == 3 { (x, size - 1 - y) } else { (size - 1 - x, y) };
        let color = image.get_color_at_3d(x, y, if face > 3 { 9 - face } else { face });
        color.map_or(Vec3::ZERO, |c| c.to_linear().to_vec3() * bright)
    };
    tracer::Room::new(size as usize, (0..6 * size * size).map(texel).collect())
}

/// Bevy's table of tones, whose colours share an exponent (Rgb9e5).
fn tones(table: &Image) -> Option<Tones> {
    let colors = table.data.as_ref()?.as_chunks::<4>().0.iter().map(|texel| {
        let bits = u32::from_le_bytes(*texel);
        let scale = 2f32.powi((bits >> 27) as i32 - 24);
        Vec3::new((bits & 511) as f32, (bits >> 9 & 511) as f32, (bits >> 18 & 511) as f32) * scale
    });
    let size = table.width() as usize;
    let right = table.texture_descriptor.format == TextureFormat::Rgb9e5Ufloat;
    let colors: Vec<Vec3> = colors.take(size * size * size).collect();
    (right && colors.len() == size * size * size).then_some(Tones { size, colors })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The room lights a ray-traced picture from where it lights the 3D view: Bevy takes what lies towards -z from a
    /// cubemap's fifth face, the graphics card's +z (`environment_map.wesl`: `sample_dir.z = -sample_dir.z`).
    #[test]
    fn the_room_stands_the_same_way_round_as_in_the_view() {
        let mut image = stage::studio(false);
        let size = image.width();
        for i in 0..6 * size * size {
            let (x, y, face) = (i % size, i / size % size, i / (size * size));
            // The fifth face's right half: towards +x there.
            let lit = if face == 4 && x >= size / 2 { 1.0 } else { 0.0 };
            image.set_color_at_3d(x, y, face, Color::linear_rgb(lit, lit, lit)).unwrap();
        }
        let room = cube(&image, 1.0);
        let seen = |x: f32, z: f32| room.seen(Vec3::new(x, 0.1, z).normalize()).x;
        assert_eq!([seen(0.5, -1.0), seen(-0.5, -1.0), seen(0.5, 1.0), seen(1.0, 0.1)], [1.0, 0.0, 0.0, 0.0]);
    }
}
