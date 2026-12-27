//! The 3D view ray traced while the machine moves (`bevy_solari`), on a graphics card that can: the light of the lamp, a wide
//! one and so with soft shadows, and of the room, with what the parts throw on one another and mirror. A few paths a pixel
//! and picture are grainy; `live.wesl` smooths them over the last pictures and the neighbours.
//!
//! `bevy_solari` is experimental and draws only opaque standard materials: what is see-through, marks and lines are drawn over
//! its picture as ever, without its light; it needs perspective, and a section's cut parts are not of its materials. There
//! the view is drawn as without it (`Live::why_not`).

use crate::*;
use bevy::core_pipeline::core_3d::{main_opaque_pass_3d, main_transparent_pass_3d};
use bevy::core_pipeline::prepass::{DeferredPrepass, ViewPrepassTextures};
use bevy::core_pipeline::schedule::{Core3d, Core3dSystems};
use bevy::ecs::system::SystemParam;
use bevy::mesh::{Indices, VertexAttributeValues};
use bevy::pbr::DefaultOpaqueRendererMethod;
use bevy::render::camera::ExtractedCamera;
use bevy::render::diagnostic::RecordDiagnostics as _;
use bevy::render::extract_component::{ExtractComponent, ExtractComponentPlugin};
use bevy::render::render_resource::binding_types::{
    texture_2d, texture_depth_2d, texture_storage_2d, uniform_buffer, uniform_buffer_sized,
};
use bevy::render::render_resource::*;
use bevy::render::renderer::{RenderContext, RenderDevice, RenderQueue, ViewQuery};
use bevy::render::view::{ViewTarget, ViewUniform, ViewUniformOffset, ViewUniforms};
use bevy::render::{Render, RenderApp, RenderStartup, RenderSystems};
use bevy::shader::ShaderDefVal;
use bevy::solari::SolariPlugins;
use bevy::solari::realtime::{SolariLighting, SolariLightingPlugin};
use bevy::solari::scene::{RaytracingMesh3d, RaytracingScenePlugin};

/// Why the view is not ray traced though it is asked for: a translation key. `None` where nothing stands against it.
/// `capable` is whether the graphics card can (`State::can_trace`).
pub fn why_not(capable: bool, overlays: &ui::Overlays) -> Option<&'static str> {
    if !capable {
        Some("ui-view-rays-card")
    } else if overlays.ortho {
        Some("ui-view-rays-ortho")
    } else if overlays.section.is_some() {
        Some("ui-view-rays-section")
    } else {
        None
    }
}

/// Ray traced now.
pub fn on(state: &State) -> bool {
    state.overlays.rays && state.posed.is_none() && why_not(state.can_trace, &state.overlays).is_none()
}

const SHADER: Handle<Shader> = bevy::asset::uuid_handle!("5f3a0f2e-7c56-4b86-a6c0-0a9f4b7f2d63");
/// How far apart the neighbours are that each pass takes, in pixels.
const APART: [u32; 5] = [1, 2, 4, 8, 16];

/// `SolariPlugins`, of which nothing runs where the card cannot do it, or where there is none.
pub struct Rays;

impl Plugin for Rays {
    fn build(&self, app: &mut App) {
        RaytracingScenePlugin.build(app);
        SolariLightingPlugin.build(app);
        // The parts are drawn as ever until it is switched on.
        app.insert_resource(DefaultOpaqueRendererMethod::forward())
            .add_plugins(ExtractComponentPlugin::<Room>::default());
        let shader = Shader::from_wesl(include_str!("live.wesl"), "live.wesl");
        app.world_mut().resource_mut::<Assets<Shader>>().insert(&SHADER, shader).expect("the shader's own handle");
    }

    fn finish(&self, app: &mut App) {
        let wanted = SolariPlugins::required_wgpu_features();
        let card = app.get_sub_app(RenderApp).and_then(|render| render.world().get_resource::<RenderDevice>());
        if !card.is_some_and(|card| card.features().contains(wanted)) {
            return;
        }
        RaytracingScenePlugin.finish(app);
        SolariLightingPlugin.finish(app);
        app.world_mut().resource_mut::<State>().can_trace = true;
        app.sub_app_mut(RenderApp)
            .add_systems(RenderStartup, pipelines)
            .add_systems(Render, make_room.in_set(RenderSystems::PrepareResources))
            .add_systems(
                Core3d,
                smooth.after(main_opaque_pass_3d).before(main_transparent_pass_3d).in_set(Core3dSystems::MainPass),
            );
    }
}

/// What the floor fades into and where, for `live.wesl`; on the camera while it is ray traced.
#[derive(Component, Clone, Copy, PartialEq, ExtractComponent)]
#[extract_app(RenderApp)]
pub struct Room {
    pub pool: Vec4,
    pub backdrop: Vec4,
    /// Its height.
    pub floor: f32,
}

/// The mesh a part is traced with: its own, or where that has not all it takes (`Whole`) one made of it.
#[derive(Component)]
pub struct Traced(AssetId<Mesh>);

/// Whether the ray tracer takes a mesh as it is: triangles with 32-bit corners' numbers and exactly these of each corner.
fn whole(mesh: &Mesh) -> bool {
    let wanted = [Mesh::ATTRIBUTE_POSITION, Mesh::ATTRIBUTE_NORMAL, Mesh::ATTRIBUTE_UV_0, Mesh::ATTRIBUTE_TANGENT];
    mesh.primitive_topology() == PrimitiveTopology::TriangleList
        && matches!(mesh.indices(), Some(Indices::U32(_)))
        && mesh.attributes().map(|(a, _)| a.id).eq(wanted.map(|a| a.id))
}

/// `mesh` as the ray tracer takes it, `None` where it is no body of triangles.
fn completed(mesh: &Mesh) -> Option<Mesh> {
    let Some(VertexAttributeValues::Float32x3(at)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return None };
    if mesh.primitive_topology() != PrimitiveTopology::TriangleList || at.is_empty() {
        return None;
    }
    let index = match mesh.indices() {
        Some(indices) => indices.iter().map(|i| i as u32).collect(),
        None => (0..at.len() as u32).collect::<Vec<_>>(),
    };
    let mut made = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, at.clone())
        .with_inserted_indices(Indices::U32(index));
    match mesh.attribute(Mesh::ATTRIBUTE_NORMAL) {
        Some(VertexAttributeValues::Float32x3(normal)) => made.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normal.clone()),
        _ => made.compute_smooth_normals(),
    }
    let uv = match mesh.attribute(Mesh::ATTRIBUTE_UV_0) {
        Some(VertexAttributeValues::Float32x2(uv)) => uv.clone(),
        _ => vec![[0.0; 2]; at.len()],
    };
    made.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv);
    // Only a grain's fine lines ask for the way they run.
    made.insert_attribute(Mesh::ATTRIBUTE_TANGENT, vec![[1.0, 0.0, 0.0, 1.0]; at.len()]);
    Some(made)
}

#[derive(SystemParam)]
pub struct Drawn3d<'w, 's> {
    #[allow(clippy::type_complexity)]
    all: Query<
        'w,
        's,
        (
            Entity,
            &'static Mesh3d,
            &'static MeshMaterial3d<StandardMaterial>,
            &'static InheritedVisibility,
            Option<&'static Traced>,
            Has<marks::Annotation>,
        ),
    >,
    traced: Query<'w, 's, Entity, With<Traced>>,
    tool: Query<'w, 's, Entity, With<ToolCamera>>,
}

/// Gives every body its mesh to be traced with while the view is ray traced, and takes them all away after it. The
/// materials are drawn anew for it at both turns: opaque ones into the tracer's picture of faces, or as ever.
pub fn trace(
    state: Res<State>,
    stage: Res<stage::Stage>,
    mut commands: Commands,
    drawn: Drawn3d,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut changes: MessageReader<AssetEvent<Mesh>>,
    (mut last, mut begun): (Local<bool>, Local<bool>),
) {
    let now = on(&state);
    // `bevy_solari` 0.20.1 makes every mesh ready to be traced, on or off, and lets go of what it no longer needs of that only
    // as it builds the scene, which it does for as long as there is a body: without this one, a millimetre far below the
    // floor, all of it stayed on the card, 120 MiB for every 37 machines shown.
    if state.can_trace && !std::mem::replace(&mut *begun, true) {
        let speck = Mesh::from(Triangle3d::new(Vec3::ZERO, Vec3::X * 1e-3, Vec3::Z * 1e-3));
        if let Some(speck) = completed(&speck) {
            let (speck, plain) = (RaytracingMesh3d(meshes.add(speck)), MeshMaterial3d(materials.add(Color::BLACK)));
            commands.spawn((speck, plain, Transform::from_xyz(0.0, -1000.0, 0.0)));
        }
    }
    let changed: std::collections::HashSet<_> =
        changes.read().filter_map(|e| if let AssetEvent::Modified { id } = e { Some(*id) } else { None }).collect();
    if now != *last {
        *last = now;
        commands.insert_resource(if now {
            DefaultOpaqueRendererMethod::deferred()
        } else {
            DefaultOpaqueRendererMethod::forward()
        });
        // Touched, so that each is made anew for the way it is drawn now.
        let all: Vec<_> = materials.ids().collect();
        all.into_iter().for_each(|id| _ = materials.get_mut(id).map(|mut m| _ = &mut *m));
        if !now {
            drawn.traced.iter().for_each(|e| _ = commands.entity(e).remove::<(RaytracingMesh3d, Traced)>());
        }
        // The tool's own view has the same parts, and so their picture of faces too, lit as ever.
        for tool in &drawn.tool {
            if now {
                commands.entity(tool).insert(DeferredPrepass);
            } else {
                commands.entity(tool).remove::<DeferredPrepass>();
            }
        }
    }
    if let Some((floor, ..)) = state.floor {
        stage.lay(&mut commands.entity(floor), now);
    }
    if !now {
        return;
    }
    for (entity, mesh, material, seen, traced, mark) in &drawn.all {
        let body = seen.get() && (!mark || state.stand == Some(entity));
        let solid = body && materials.get(&material.0).is_some_and(|m| m.alpha_mode != AlphaMode::Blend && !m.unlit);
        if !solid {
            if traced.is_some() {
                commands.entity(entity).remove::<(RaytracingMesh3d, Traced)>();
            }
            continue;
        }
        let id = mesh.0.id();
        if traced.is_some_and(|t| t.0 == id) && !changed.contains(&id) {
            continue;
        }
        let Some(body) = meshes.get(id) else { continue };
        let with = if whole(body) { Some(mesh.0.clone()) } else { completed(body).map(|made| meshes.add(made)) };
        if let Some(with) = with {
            commands.entity(entity).insert((RaytracingMesh3d(with), Traced(id)));
        }
    }
}

/// What the camera needs for it.
pub type Eye = (SolariLighting, DeferredPrepass);

pub fn eye(quality: Quality) -> (Eye, bevy::camera::CameraMainTextureUsages) {
    let (primary_di_samples, max_bounces) = if quality == Quality::High { (8, 3) } else { (4, 2) };
    let light = SolariLighting { primary_di_samples, max_bounces, ..default() };
    let usages = bevy::camera::CameraMainTextureUsages::default().with(TextureUsages::STORAGE_BINDING);
    ((light, DeferredPrepass), usages)
}

const FORMAT: TextureFormat = TextureFormat::Rgba16Float;

#[derive(Resource)]
struct Pipelines {
    view: BindGroupLayoutDescriptor,
    gather: (BindGroupLayoutDescriptor, CachedComputePipelineId),
    pass: BindGroupLayoutDescriptor,
    smooth: [CachedComputePipelineId; APART.len()],
    finish: CachedComputePipelineId,
}

fn pipelines(mut commands: Commands, cache: Res<PipelineCache>) {
    let read = || texture_2d(TextureSampleType::Float { filterable: false });
    let write = || texture_storage_2d(FORMAT, StorageTextureAccess::WriteOnly);
    let both = || texture_storage_2d(FORMAT, StorageTextureAccess::ReadWrite);
    let layout = |name, entries: &[BindGroupLayoutEntry]| BindGroupLayoutDescriptor::new(name, entries);
    let compute = ShaderStages::COMPUTE;
    let faces = texture_2d(TextureSampleType::Uint);
    let room = uniform_buffer_sized(false, None);
    let view = layout(
        "live_view",
        &BindGroupLayoutEntries::sequential(
            compute,
            (uniform_buffer::<ViewUniform>(true), faces, texture_depth_2d(), read(), room),
        ),
    );
    let gather = layout(
        "live_gather",
        &BindGroupLayoutEntries::sequential(compute, (both(), read(), read(), read(), write(), write(), write())),
    );
    let pass = layout("live_pass", &BindGroupLayoutEntries::sequential(compute, (read(), both())));
    let make = |entry: &'static str, own: &BindGroupLayoutDescriptor, defs: Vec<ShaderDefVal>| {
        cache.queue_compute_pipeline(ComputePipelineDescriptor {
            label: Some(format!("live_{entry}").into()),
            layout: vec![view.clone(), own.clone()],
            shader: SHADER,
            shader_defs: defs,
            entry_point: Some(entry.into()),
            ..default()
        })
    };
    let gathers = make("gather", &gather, vec!["GATHER".into()]);
    let smooth =
        APART.map(|apart| make("smooth_out", &pass, vec!["SMOOTH".into(), ShaderDefVal::UInt("APART".into(), apart)]));
    let finish = make("finish", &pass, vec!["FINISH".into()]);
    commands.insert_resource(Pipelines { view, gather: (gather, gathers), pass, smooth, finish });
}

/// What is kept from one picture to the next, and what the passes hand on.
#[derive(Component)]
struct Kept {
    size: UVec2,
    /// Of the last picture and of this, by turns: light, its moments, its places.
    of: [[TextureView; 3]; 2],
    between: [TextureView; 2],
    room: Buffer,
    turn: usize,
}

fn make_room(
    mut views: Query<(Entity, &ExtractedCamera, &Room, Option<&mut Kept>)>,
    old: Query<Entity, (With<Kept>, Without<Room>)>,
    card: Res<RenderDevice>,
    queue: Res<RenderQueue>,
    mut commands: Commands,
) {
    old.iter().for_each(|view| _ = commands.entity(view).remove::<Kept>());
    for (view, camera, room, kept) in &mut views {
        let Some(size) = camera.physical_viewport_size else { continue };
        let fresh = kept.as_ref().is_none_or(|kept| kept.size != size);
        let words = [room.pool, room.backdrop, Vec4::new(room.floor, f32::from(u8::from(fresh)), 1.0, 0.0)];
        let words: Vec<u8> = words.iter().flat_map(|v| v.to_array()).flat_map(f32::to_ne_bytes).collect();
        if let Some(mut kept) = kept.filter(|_| !fresh) {
            queue.write_buffer(&kept.room, 0, &words);
            kept.turn ^= 1;
            continue;
        }
        let texture = |label| {
            let made = card.create_texture(&TextureDescriptor {
                label: Some(label),
                size: Extent3d { width: size.x, height: size.y, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D2,
                format: FORMAT,
                usage: TextureUsages::STORAGE_BINDING | TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            made.create_view(&TextureViewDescriptor::default())
        };
        let room = card.create_buffer_with_data(&BufferInitDescriptor {
            label: Some("live_room"),
            contents: &words,
            usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
        });
        let of = [(); 2].map(|()| ["live_light", "live_moments", "live_places"].map(texture));
        let kept = Kept { size, of, between: ["live_between_a", "live_between_b"].map(texture), room, turn: 0 };
        commands.entity(view).insert(kept);
    }
}

type Seen = (&'static Kept, &'static ViewTarget, &'static ViewPrepassTextures, &'static ViewUniformOffset);

fn smooth(
    view: ViewQuery<Seen>,
    pipelines: Option<Res<Pipelines>>,
    cache: Res<PipelineCache>,
    uniforms: Res<ViewUniforms>,
    mut ctx: RenderContext,
) {
    let (kept, target, prepass, offset) = view.into_inner();
    let Some(pipelines) = pipelines else { return };
    let program = |id: CachedComputePipelineId| cache.get_compute_pipeline(id);
    let (Some(gather), Some(finish), Some(faces), Some(depth), Some(motion), Some(seen)) = (
        program(pipelines.gather.1),
        program(pipelines.finish),
        prepass.deferred_view(),
        prepass.depth_only_view(),
        prepass.motion_vectors_view(),
        uniforms.uniforms.binding(),
    ) else {
        return;
    };
    let passes: Vec<_> = pipelines.smooth.iter().filter_map(|id| program(*id)).collect();
    if passes.len() != APART.len() {
        return;
    }
    let layout = |of: &BindGroupLayoutDescriptor| cache.get_bind_group_layout(of);
    let picture = target.main_texture_view();
    let (now, last) = (&kept.of[kept.turn], &kept.of[kept.turn ^ 1]);
    let [a, b] = &kept.between;
    let card = ctx.render_device().clone();
    let view = card.create_bind_group(
        "live_view",
        &layout(&pipelines.view),
        &BindGroupEntries::sequential((seen, faces, depth, motion, kept.room.as_entire_binding())),
    );
    let first = card.create_bind_group(
        "live_gather",
        &layout(&pipelines.gather.0),
        &BindGroupEntries::sequential((picture, &last[0], &last[1], &last[2], a, &now[1], &now[2])),
    );
    let group = |from: &TextureView, to: &TextureView| {
        card.create_bind_group("live_pass", &layout(&pipelines.pass), &BindGroupEntries::sequential((from, to)))
    };
    // The next picture goes on from the light smoothed once.
    let way = [a, &now[0], b, a, b, a];
    let steps: Vec<_> = way.windows(2).map(|step| group(step[0], step[1])).collect();
    let last_step = group(a, picture);

    let diagnostics = ctx.diagnostic_recorder();
    let diagnostics = diagnostics.as_deref();
    let descriptor = ComputePassDescriptor { label: Some("live_smooth"), timestamp_writes: None };
    let mut pass = ctx.command_encoder().begin_compute_pass(&descriptor);
    let span = diagnostics.time_span(&mut pass, "live_smooth");
    let [x, y] = [kept.size.x, kept.size.y].map(|n| n.div_ceil(8));
    pass.set_bind_group(0, &view, &[offset.offset]);
    let all = [(gather, &first)].into_iter().chain(passes.into_iter().zip(&steps)).chain([(finish, &last_step)]);
    for (program, group) in all {
        pass.set_pipeline(program);
        pass.set_bind_group(1, group, &[]);
        pass.dispatch_workgroups(x, y, 1);
    }
    span.end(&mut pass);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What stands against ray tracing is told, the card first; and a mesh without all the tracer takes is completed, its
    /// corners where they were.
    #[test]
    fn a_reason_is_told_and_a_mesh_completed() {
        let plain = ui::Overlays::default();
        assert_eq!(why_not(false, &plain), Some("ui-view-rays-card"));
        assert_eq!(why_not(true, &ui::Overlays { ortho: true, ..plain }), Some("ui-view-rays-ortho"));
        assert_eq!(why_not(true, &plain), None);
        let bare = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]);
        assert!(!whole(&bare));
        let made = completed(&bare).unwrap();
        assert!(whole(&made));
        assert_eq!(made.attribute(Mesh::ATTRIBUTE_POSITION).unwrap().len(), 3);
        assert!(whole(&solid::round_bar(0.1, 1.0, 0.0).mesh()));
    }
}
