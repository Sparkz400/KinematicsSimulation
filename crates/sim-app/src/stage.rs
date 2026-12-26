//! The studio the machine stands in: its light, the floor that runs into the background, and how much of it the graphics
//! card is asked for (`Quality`). All of it is made here, nothing is loaded.

use crate::look::{smooth_noise, tiled};
use crate::*;
use bevy::anti_alias::fxaa::Fxaa;
use bevy::anti_alias::smaa::{Smaa, SmaaPreset};
use bevy::anti_alias::taa::TemporalAntiAliasing;
use bevy::core_pipeline::oit::OrderIndependentTransparencySettings;
use bevy::core_pipeline::tonemapping::DebandDither;
use bevy::light::{CascadeShadowConfig, DirectionalLightShadowMap, EnvironmentMapLight, Skybox, SunDisk};
use bevy::math::{Affine2, Vec4Swizzles};
use bevy::pbr::generate::{GeneratorBindGroups, GeneratorPipelines};
use bevy::pbr::{
    ContactShadows, ExtendedMaterial, MaterialExtension, ScreenSpaceAmbientOcclusion,
    ScreenSpaceAmbientOcclusionQualityLevel,
};
use bevy::post_process::bloom::Bloom;
use bevy::post_process::motion_blur::MotionBlur;
use bevy::render::render_resource::{AsBindGroup, PipelineCache};
use bevy::render::renderer::{RenderAdapterInfo, RenderDevice};
use bevy::render::{Render, RenderApp, RenderSystems};
use bevy::shader::ShaderRef;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// How much the 3D view asks of the graphics card.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Quality {
    /// For a laptop on its battery: one shadow map, smoothed edges, nothing that is worked out from the screen.
    Low,
    /// With soft shadows, the shade in corners and where parts meet, finer edges, a glow on highlights, and what is seen
    /// through several bodies in its right order.
    #[default]
    Medium,
    /// With softer shadows, drawn at 1.5 times each dimension, and the machine mirrored in the floor.
    High,
}

fn effective(state: &State) -> Quality {
    if state.adaptive.reduced
        && state.overlays.adaptive
        && state.overlays.quality == Quality::High
        && (!state.model.paused || state.adaptive.moving())
        && state.posed.is_none()
        && !live::on(state)
    {
        Quality::Medium
    } else {
        state.overlays.quality
    }
}

impl Quality {
    pub const ALL: [Self; 3] = [Self::Low, Self::Medium, Self::High];

    /// Its name in the settings file; its label is the translation key `ui-view-quality-<id>`.
    pub fn id(self) -> &'static str {
        match self {
            Self::Low => "low",
            Self::Medium => "medium",
            Self::High => "high",
        }
    }

    pub fn from_id(id: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|q| q.id() == id)
    }

    /// How many lamps make up the main light: several close together are one wide one, whose shadows are sharp where a part
    /// stands on another and soft further off. Bevy draws ten at most, one of which shines from behind.
    fn lamps(self) -> usize {
        match self {
            Self::Low => 1,
            Self::Medium => 4,
            Self::High => 9,
        }
    }

    /// What to start with on a graphics card of this type (wgpu's name for it), until the user picks one: the processor's
    /// own graphics took 25 ms a frame on medium at 1920 x 1080 and 14 ms on low (a Ryzen 9800X3D's, measured).
    fn suited(card: &str) -> Self {
        if matches!(card, "Cpu" | "IntegratedGpu") { Self::Low } else { Self::default() }
    }

    /// How many times as wide and high as on screen the view is drawn, to be made smaller again with smooth edges.
    pub fn oversize(self) -> f32 {
        if self == Self::High { 1.5 } else { 1.0 }
    }
}

/// Where the processor or its built-in graphics draws the view (a laptop, a virtual machine, a remote desktop) it starts
/// at low quality, unless the user picked one.
pub fn suit_card(card: Option<Res<RenderAdapterInfo>>, mut state: ResMut<State>) {
    if let (Some(card), false) = (card, state.quality_picked) {
        // By its name: Bevy hands the type on without a way to name it.
        state.overlays.quality = Quality::suited(&format!("{:?}", card.device_type));
    }
}

/// The background's colour, which the floor fades into: a studio's plain grey without a tint, so that a part's colour is its
/// own.
pub fn backdrop(light: bool) -> Color {
    if light { Color::linear_rgb(1.0, 1.0, 0.99) } else { Color::srgb_u8(104, 105, 107) }
}

/// The floor's material: Bevy's own, with the machine's mirror image over it.
pub type FloorMaterial = ExtendedMaterial<StandardMaterial, Mirrored>;

#[derive(Asset, AsBindGroup, TypePath, Clone)]
pub struct Mirrored {
    /// The share mirrored looking straight down (0: no mirror) and the blur, as `floor.wesl` has them.
    #[uniform(100)]
    strength: Vec4,
    #[texture(101)]
    #[sampler(102)]
    picture: Handle<Image>,
    /// The backdrop, linear, and the round it leaves of the floor: the middle's x and z, the radii where the fading
    /// starts and ends.
    #[uniform(103)]
    backdrop: Vec4,
    #[uniform(104)]
    pool: Vec4,
}

impl Mirrored {
    /// Round where the floor fades, from how far and to where, and into what.
    pub fn fades(&self) -> (Vec2, [f32; 2], Vec3) {
        (self.pool.xy(), [self.pool.z, self.pool.w], self.backdrop.truncate())
    }
}

/// The floor's shader, by a name of its own: it is compiled in, not loaded.
const FLOOR_SHADER: Handle<Shader> = bevy::asset::uuid_handle!("6c1b8f0e-3f0a-4b52-9d6a-5f1c2c7f9e31");

impl MaterialExtension for Mirrored {
    fn fragment_shader() -> ShaderRef {
        FLOOR_SHADER.into()
    }
}

/// Takes the floor's shader and material into the app.
pub fn add(app: &mut App) {
    if let Some(mut shaders) = app.world_mut().get_resource_mut::<Assets<Shader>>() {
        let _ = shaders.insert(&FLOOR_SHADER, Shader::from_wesl(include_str!("floor.wesl"), "floor.wesl"));
    }
    app.add_plugins(MaterialPlugin::<FloorMaterial>::default());
    let lit = RoomsLit::default();
    let programs = Programs::default();
    if let Some(render) = app.get_sub_app_mut(RenderApp) {
        render
            .insert_resource(programs.clone())
            .insert_resource(lit.clone())
            .add_systems(Render, watch_rooms.in_set(RenderSystems::Cleanup));
    }
    app.insert_resource(programs).insert_resource(lit);
}

/// The renderer compiles material variants asynchronously. Keep a single
/// readiness bit, so a change of view never has to block the main thread.
#[derive(Resource, Clone, Default)]
pub struct Programs(Arc<AtomicBool>);
impl Programs {
    pub fn ready(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }
}

/// The light of the rooms has been worked out: told by the render world to the app.
#[derive(Resource, Clone, Default)]
pub struct RoomsLit(Arc<AtomicBool>);

/// Tells when both rooms' light has been worked out a few times over: the graphics card's programs for it are there (they
/// are compiled at the side) and so is all they work on.
fn watch_rooms(
    lit: Res<RoomsLit>,
    ready: Res<Programs>,
    rooms: Query<(), With<GeneratorBindGroups>>,
    programs: Option<Res<GeneratorPipelines>>,
    cache: Res<PipelineCache>,
    mut frames: Local<u32>,
) {
    ready.0.store(cache.waiting_pipelines().next().is_none(), Ordering::Relaxed);
    let there = programs.is_some_and(|p| {
        [p.downsample_first, p.downsample_second, p.copy, p.radiance, p.irradiance]
            .iter()
            .all(|id| cache.get_compute_pipeline(*id).is_some())
    });
    *frames = if there && rooms.iter().count() == 2 { *frames + 1 } else { 0 };
    if *frames == 5 {
        lit.0.store(true, Ordering::Relaxed);
    }
}

/// What the stage is built of, made once.
#[derive(Resource)]
pub struct Stage {
    /// The room the parts mirror, for the dark and the light theme: entities whose light is worked out from the room's
    /// picture (`light_rooms`) and then lent to the cameras.
    rooms: [Entity; 2],
    skies: [Handle<Image>; 2],
    floor: Handle<FloorMaterial>,
    /// The same without the mirror's picture, for the ray tracer, which mirrors by itself (`live`).
    bare: Handle<StandardMaterial>,
    slab: Handle<Mesh>,
    /// The stand's (`stand`): matt and nearly the floor's colour, so that it reads as the room's and not the machine's.
    pub stand: Handle<StandardMaterial>,
    /// What the camera below the floor sees.
    mirror: Handle<Image>,
}

/// The camera below the floor that sees the machine as the floor mirrors it.
#[derive(Component)]
pub struct Mirror;

/// A lamp of the main light.
#[derive(Component)]
pub struct Lamp;

/// The floor reaches this far either way, in metres: past where it has faded into the background.
const FLOOR: f32 = 120.0;
/// The floor's slabs, in metres; its texture shows two by two of them.
const SLAB: f32 = 1.0;

/// The studio the parts mirror, as a cubemap: a dark room (a bright one in the light theme) with a floor that bounces a
/// little light back, a large softbox overhead, a wide dim one low in front (faces turned to the viewer mirror what is
/// behind the viewer, a little below the horizon) and narrow bright strips at the sides and behind the machine. Most of it
/// is dark: a metal has no colour of its own but what it mirrors, and in a room bright all round it looks like white
/// plastic. Soft edges, so that the reflections on flat faces do not cut off hard, and each box brighter in its middle.
pub fn studio(light: bool) -> Image {
    // (where it faces, its width and height as tangents of the half angle, how bright)
    let boxes = [
        (Vec3::new(0.1, 1.0, 0.2), Vec2::new(0.75, 0.4), 8.0),
        (Vec3::new(-0.35, 0.1, 1.0), Vec2::new(0.6, 0.3), 3.4),
        (Vec3::new(0.45, 0.1, -1.0), Vec2::new(0.1, 0.7), 10.0),
        (Vec3::new(-1.0, 0.15, -0.35), Vec2::new(0.09, 0.8), 12.0),
        (Vec3::new(-1.0, 0.1, 0.5), Vec2::new(0.05, 0.6), 8.0),
        (Vec3::new(1.0, 0.25, 0.25), Vec2::new(0.13, 0.5), 8.0),
    ];
    // Prepare each softbox once, not six times for every cubemap texel.
    let boxes = boxes.map(|(towards, half, lamp)| {
        let normal = towards.normalize();
        let across = normal.cross(Vec3::Y).normalize_or(Vec3::X);
        (normal, across, across.cross(normal), half, lamp)
    });
    let (room, bounce) = if light { (0.42, 0.30) } else { (0.065, 0.13) };
    cubemap(128, |d| {
        let mut bright = room * (1.0 + 0.5 * d.y) + bounce * (-d.y).max(0.0).sqrt();
        for (normal, across, up, half, lamp) in boxes {
            let facing = d.dot(normal);
            if facing > 0.0 {
                let p = d / facing;
                let edge = |at: f32, half: f32| 1.0 - ((at.abs() - half) / (0.25 * half)).clamp(0.0, 1.0);
                let (x, y) = (p.dot(across), p.dot(up));
                let middle = 1.0 - 0.45 * (y / (1.25 * half.y)).abs().min(1.0);
                bright += lamp * middle * edge(x, half.x) * edge(y, half.y);
            }
        }
        // The floor bounces neutral light. The overhead softbox is cool.
        let sky = 0.045 * d.y.max(0.0);
        [bright * (1.0 - sky), bright, bright * (1.0 + sky)]
    })
}

/// How bright the room is, in cd/m² where its picture is 1, and how bright the background: so that it is on the screen as
/// its picture has it.
fn room_light(light: bool) -> f32 {
    if light { 1000.0 } else { 1200.0 }
}
const SKY: f32 = 998.0;

/// The room that lights the parts and the background behind them, each with its brightness.
pub fn surroundings(light: bool) -> [(Image, f32); 2] {
    [(studio(light), room_light(light)), (sky(light), SKY)]
}

/// The background: the theme's colour at the horizon and below it, where the floor fades into it, a little lighter just
/// above and darker towards the top.
fn sky(light: bool) -> Image {
    let base = backdrop(light).to_linear();
    cubemap(32, |d| {
        let up = d.y.max(0.0);
        let glow = if light { 0.10 } else { 0.45 } * (-(up - 0.12).powi(2) / 0.03).exp() * (up / 0.12).min(1.0);
        let shade = if light { 0.25 } else { 0.75 } * up.powf(0.8);
        [base.red, base.green, base.blue].map(|c| c * (1.0 + glow - shade))
    })
}

fn cubemap(size: u32, colour: impl Fn(Vec3) -> [f32; 3]) -> Image {
    let mut image = Image::new_fill(
        Extent3d { width: size, height: size, depth_or_array_layers: 6 },
        TextureDimension::D2,
        &[0; 8],
        TextureFormat::Rgba16Float,
        RenderAssetUsages::default(),
    );
    image.texture_view_descriptor =
        Some(TextureViewDescriptor { dimension: Some(TextureViewDimension::Cube), ..default() });
    for face in 0..6 {
        for y in 0..size {
            for x in 0..size {
                let (u, v) = ((x as f32 + 0.5) / size as f32 * 2.0 - 1.0, (y as f32 + 0.5) / size as f32 * 2.0 - 1.0);
                // The cube's faces in their GPU order: +x, -x, +y, -y, +z, -z.
                let d = [
                    Vec3::new(1.0, -v, -u),
                    Vec3::new(-1.0, -v, u),
                    Vec3::new(u, 1.0, v),
                    Vec3::new(u, -1.0, -v),
                    Vec3::new(u, -v, 1.0),
                    Vec3::new(-u, -v, -1.0),
                ][face as usize]
                    .normalize();
                let [r, g, b] = colour(d);
                image.set_color_at_3d(x, y, face, Color::linear_rgb(r, g, b)).unwrap();
            }
        }
    }
    image
}

/// How sealed the floor is at a place, 0 to 1: broad clouds where the coat lies thicker, and trodden patches in them.
fn sealed(u: f32, v: f32) -> f32 {
    0.55 * smooth_noise(u, v, [5, 5], 11)
        + 0.3 * smooth_noise(u, v, [13, 13], 14)
        + 0.15 * smooth_noise(u, v, [41, 41], 12)
}

/// How rough the sealed floor is, as `look::Finish::apply` has its maps: smoother where the coat is thick.
fn sealing() -> Image {
    tiled(256, 1, false, |u, v| [1.0, 1.0 - 0.12 * sealed(u, v), 1.0, 1.0])
}

/// The floor's colour as a share of its material's: ground and sealed concrete, its grains, a joint between its slabs, each
/// poured a shade of its own, and a fine line every tenth of one, which give the eye a scale. Two by two slabs.
fn concrete() -> Image {
    tiled(1024, 1, true, |u, v| {
        let speck = smooth_noise(u, v, [300, 300], 13);
        // A few grains darker than the rest.
        let grain = (smooth_noise(u, v, [170, 170], 15) - 0.82).max(0.0);
        let poured = [0.0, 0.009, 0.012, 0.004][usize::from(u > 0.5) + 2 * usize::from(v > 0.5)];
        let mut shade = 0.89 + 0.06 * sealed(u, v) + 0.045 * speck - 0.5 * grain - poured;
        // How far from the nearest line of a grid of `cells`, in shares of the texture.
        let line = |cells: f32| {
            let off = |t: f32| ((t * cells + 0.5).fract() - 0.5).abs() / cells;
            off(u).min(off(v))
        };
        shade *= 1.0 - 0.10 * (1.0 - line(20.0) / 0.0016).clamp(0.0, 1.0);
        shade *= 1.0 - 0.45 * (1.0 - line(2.0) / 0.0026).clamp(0.0, 1.0);
        // The cement's own faint warmth where it is worn.
        let warm = 0.012 * (1.0 - sealed(u, v));
        [shade, shade * (1.0 - 0.4 * warm), shade * (1.0 - warm), 1.0]
    })
}

impl Stage {
    pub fn new(
        commands: &mut Commands,
        images: &mut Assets<Image>,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<FloorMaterial>,
        solids: &mut Assets<StandardMaterial>,
    ) -> Self {
        let mirror = images.add(Image::new_target_texture(16, 16, TextureFormat::Rgba16Float, None));
        commands.spawn((
            Mirror,
            Camera3d::default(),
            Camera { order: -2, is_active: false, clear_color: ClearColorConfig::Custom(Color::NONE), ..default() },
            RenderTarget::Image(mirror.clone().into()),
            Transform::default(),
            Hdr,
            Msaa::Off,
            (Tonemapping::None, DebandDither::Disabled),
        ));
        let slabs = StandardMaterial {
            base_color_texture: Some(images.add(concrete())),
            metallic_roughness_texture: Some(images.add(sealing())),
            perceptual_roughness: 0.9,
            reflectance: 0.2,
            uv_transform: Affine2::from_scale(Vec2::splat(2.0 * FLOOR / (2.0 * SLAB))),
            ..default()
        };
        Self {
            rooms: [false, true].map(|light| {
                let room = GeneratedEnvironmentMapLight {
                    environment_map: images.add(studio(light)),
                    intensity: room_light(light),
                    ..default()
                };
                commands.spawn(room).id()
            }),
            skies: [false, true].map(|light| images.add(sky(light))),
            floor: materials.add(FloorMaterial {
                base: slabs.clone(),
                extension: Mirrored {
                    strength: Vec4::ZERO,
                    picture: mirror.clone(),
                    backdrop: Vec4::ZERO,
                    pool: Vec4::new(0.0, 0.0, 1.0, 2.0),
                },
            }),
            bare: solids.add(slabs),
            stand: solids.add(StandardMaterial { perceptual_roughness: 0.95, reflectance: 0.15, ..default() }),
            slab: meshes.add(Plane3d::default().mesh().size(2.0 * FLOOR, 2.0 * FLOOR)),
            mirror,
        }
    }

    /// The floor under the machine, its joints crossing at `middle`.
    pub fn floor(&self, middle: Vec3) -> impl Bundle + use<> {
        (
            Mesh3d(self.slab.clone()),
            MeshMaterial3d(self.floor.clone()),
            Transform::from_translation(middle),
            NotShadowCaster,
        )
    }

    /// Gives the floor the material it has while the view is ray traced, or as ever.
    pub fn lay(&self, floor: &mut EntityCommands, traced: bool) {
        if traced {
            floor.remove::<MeshMaterial3d<FloorMaterial>>().insert_if_new(MeshMaterial3d(self.bare.clone()));
        } else {
            floor.remove::<MeshMaterial3d<StandardMaterial>>().insert_if_new(MeshMaterial3d(self.floor.clone()));
        }
    }
}

/// Lends the light of the theme's room to the cameras, once it is worked out, and then stops working it out: Bevy filters
/// a room's picture anew every frame for as long as it is there, for a sky that moves, which this one does not, and on a
/// processor's own graphics that took longer than all the rest of a frame.
pub fn light_rooms(
    state: Res<State>,
    stage: Res<Stage>,
    mut commands: Commands,
    rooms: Query<&EnvironmentMapLight, Without<Camera3d>>,
    cameras: Query<(Entity, Option<&EnvironmentMapLight>), With<Camera3d>>,
    lit: Res<RoomsLit>,
) {
    if lit.0.swap(false, Ordering::Relaxed) {
        for room in stage.rooms {
            commands.entity(room).remove::<GeneratedEnvironmentMapLight>();
        }
    }
    let Ok(room) = rooms.get(stage.rooms[usize::from(state.panels.light)]) else { return };
    for (camera, lent) in &cameras {
        if lent.is_none_or(|lent| lent.specular_map != room.specular_map) {
            commands.entity(camera).insert(room.clone());
        }
    }
}

/// How wide the lines of the view are drawn, in the picture's pixels, of which `scale` make one of the window's: at a
/// display scale of 200 % twice as many, or the lines were half as wide there.
pub fn line_widths(lines: &mut GizmoConfigStore, scale: f32) {
    lines.config_mut::<DefaultGizmoConfigGroup>().0.line.width = 3.0 * scale;
    lines.config_mut::<measure::OnTop>().0.line.width = 3.0 * scale;
    lines.config_mut::<PathGizmos>().0.line.width = 5.0 * scale;
    lines.config_mut::<TrailEdge>().0.line.width = 5.5 * scale;
    lines.config_mut::<PlanLine>().0.line.width = 8.5 * scale;
}

/// The 3D view's picture as large as the panels leave it room (`State::view_rect`), and the mirror's half as large.
pub fn fit_picture(
    state: Res<State>,
    stage: Res<Stage>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut target: Single<&mut RenderTarget, With<WorldCamera>>,
    mut images: ResMut<Assets<Image>>,
    mut lines: ResMut<GizmoConfigStore>,
) {
    let [left, top, right, bottom] = state.view_rect;
    let RenderTarget::Image(picture) = &mut **target else { return };
    if right <= left || bottom <= top {
        return;
    }
    // Within what every graphics card can draw at once.
    let most = 8192.0;
    let size = Vec2::new(right - left, bottom - top);
    // A picture's edges are smooth already.
    let oversize =
        if state.posed.is_some() || (state.overlays.steady && state.overlays.can_steady()) || live::on(&state) {
            1.0
        } else {
            let quality = effective(&state);
            if quality == Quality::Medium && state.overlays.quality == Quality::High && state.adaptive.scaled {
                0.8
            } else {
                quality.oversize()
            }
        };
    let scale = (window.scale_factor() * oversize).min(most / size.max_element());
    if picture.scale_factor != scale {
        picture.scale_factor = scale;
        line_widths(&mut lines, scale);
    }
    let mut fit = |image: &Handle<Image>, size: Vec2| {
        let size = size.round().max(Vec2::ONE).as_uvec2();
        if images.get(image).is_some_and(|i| i.size() != size)
            && let Some(mut image) = images.get_mut(image)
        {
            image.resize(Extent3d { width: size.x, height: size.y, depth_or_array_layers: 1 });
        }
    };
    fit(&picture.handle, size * scale);
    // Keep an existing reflection target warm. During dragging neither
    // allocate nor repeatedly resize a texture no camera is using.
    if effective(&state) == Quality::High && !live::on(&state) {
        fit(&stage.mirror, size * window.scale_factor() * 0.5);
    }
}

/// Puts the mirror's camera as far below the floor as the view's is above it, looking up as steeply as that looks down.
/// Its own left and right are swapped in the mirror (a camera cannot be a mirror image of one): the floor swaps them back.
#[allow(clippy::type_complexity)]
pub fn follow_mirror(
    state: Res<State>,
    view: Single<(&Transform, &Projection), With<WorldCamera>>,
    mirror: Single<(&mut Transform, &mut Projection, &mut Camera), (With<Mirror>, Without<WorldCamera>)>,
) {
    let (from, lens) = view.into_inner();
    let (mut transform, mut projection, mut camera) = mirror.into_inner();
    let floor = state.floor.map(|(_, middle, _)| middle.y);
    let on = effective(&state) == Quality::High && !live::on(&state) && floor.is_some_and(|y| from.translation.y > y);
    if camera.is_active != on {
        camera.is_active = on;
    }
    if let Some(y) = floor.filter(|_| on) {
        *transform = below(from, y);
        *projection = lens.clone();
    }
}

/// Where the camera that sees what a floor at height `y` mirrors stands.
fn below(from: &Transform, y: f32) -> Transform {
    let mirrored = |v: Vec3| v * Vec3::new(1.0, -1.0, 1.0);
    let axes = Mat3::from_cols(-mirrored(*from.right()), mirrored(*from.up()), mirrored(*from.back()));
    let at = from.translation;
    Transform::from_xyz(at.x, 2.0 * y - at.y, at.z).with_rotation(Quat::from_mat3(&axes))
}

/// How far from the middle of the main light its lamps stand, for its distance: a softbox's half width.
const LAMP: f32 = 0.045;

/// A lamp of the main light, so far across and up from its middle.
fn sun_from(aside: Vec2) -> Transform {
    let across = SUN.any_orthonormal_vector();
    let up = SUN.cross(across).normalize();
    let at = SUN + (across * aside.x + up * aside.y) * SUN.length();
    Transform::from_translation(at).looking_at(Vec3::ZERO, Vec3::Y)
}

/// For a picture averaged of many (`shoot`): each is lit from other spots of the softbox, all over it, so that a shadow is
/// sharp where its part stands on the floor and soft further up.
pub fn sway(state: Res<State>, mut lamps: Query<(&DirectionalLight, &mut Transform), With<Lamp>>) {
    let Some(posed) = &state.posed else { return };
    let count = effective(&state).lamps();
    let all = (posed.of.max(1) * count) as f32;
    let mut main = lamps.iter_mut().filter(|(light, _)| light.shadow_maps_enabled);
    for i in 0..count {
        let Some((_, mut place)) = main.next() else { return };
        *place = sun_from(on_disc(posed.sample * count + i, all) * LAMP);
    }
}

/// The `k`-th of `all` places evenly over a disc of radius 1, as a sunflower has its seeds.
fn on_disc(k: usize, all: f32) -> Vec2 {
    Vec2::from_angle(k as f32 * 2.399_963_2) * ((k as f32 + 0.5) / all).sqrt()
}

/// What the stage was last set up for: another, and the cameras, lamps and floor are set up again.
#[derive(Clone, Copy, PartialEq)]
pub struct SetFor {
    quality: Quality,
    light: bool,
    ortho: bool,
    blur: bool,
    steady: bool,
    /// Ray traced (`live`).
    live: bool,
    /// How far shadows reach, in m, in steps of a quarter, so that a zoom does not set the lamps up again every frame.
    reach: i32,
    posed: bool,
    contact_size: f32,
    floor_y: f32,
    /// The round of floor that is lit (`Mirrored::pool`).
    pool: [f32; 4],
}

/// Which way the main light shines from: over the viewer's right shoulder.
const SUN: Vec3 = Vec3::new(2.2, 4.4, 4.2);

/// The main light and the one from behind, which only rims the edges: where from, how wide (`LAMP`), how much light in lux,
/// and its colour.
pub fn lamps(light: bool) -> [(Vec3, f32, f32, Color); 2] {
    let (sun, rim) = if light { (8000.0, 1200.0) } else { (6500.0, 7000.0) };
    [
        (SUN, LAMP, sun, Color::srgb(1.0, 0.985, 0.96)),
        (Vec3::new(-3.0, 2.0, -4.0), LAMP, rim, Color::srgb(0.9, 0.95, 1.0)),
    ]
}

/// Puts the quality and the theme in place, when either changes: what the cameras work out from the picture, the lamps
/// and their shadows, the room and the background. And, as the camera moves, where the floor fades away.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn light_stage(
    state: Res<State>,
    stage: Res<Stage>,
    mut commands: Commands,
    camera: Single<Entity, With<WorldCamera>>,
    old: Query<(Entity, &DirectionalLight), With<Lamp>>,
    (mut floors, mut solids): (ResMut<Assets<FloorMaterial>>, ResMut<Assets<StandardMaterial>>),
    mut clear: ResMut<ClearColor>,
    mut last: Local<Option<SetFor>>,
) {
    let (quality, light, ortho) = (effective(&state), state.panels.light, state.overlays.ortho);
    let size = state.bounds.map_or(1.0, |(low, high)| (high - low).length());
    let away =
        state.seen.as_ref().unwrap_or(&state.orbit).distance + if ortho { ortho_back(state.bounds) } else { 0.0 };
    let shadows = away + 1.2 * size;
    let middle = state.floor.map_or(Vec3::ZERO, |(_, middle, _)| middle);
    let now = SetFor {
        quality,
        light,
        ortho,
        // A picture averaged of many has its own (`shoot`).
        blur: state.overlays.blur && state.posed.is_none(),
        steady: state.overlays.steady && state.overlays.can_steady() && state.posed.is_none(),
        live: live::on(&state),
        reach: (shadows.max(0.1).ln() / 1.25f32.ln()).ceil() as i32,
        posed: state.posed.is_some(),
        contact_size: size.min(3.0),
        floor_y: middle.y,
        // In the hall the floor goes on to its walls and beyond.
        pool: if state.overlays.around.hall {
            [middle.x, middle.z, 0.8 * FLOOR, FLOOR]
        } else {
            // Over so long a way, and by the share of the picture's height it has gone (`floor.wesl`), that nobody sees where
            // the floor ends.
            [middle.x, middle.z, 0.4 * size, 4.5 * size + 1.0]
        },
    };
    if *last == Some(now) {
        return;
    }
    let previous = last.replace(now);
    let same_lamps = previous.is_some_and(|p| {
        p.quality == quality && p.light == light && p.live == now.live && p.ortho == ortho && p.posed == now.posed
    });
    let far = 1.25f32.powi(now.reach);

    // The lamps: a wide one is several, each a share of the light, all over a disc as wide as a softbox.
    let (map, cascades) = match quality {
        // A picture is no smaller for a smaller window.
        _ if state.posed.is_some() => (4096, 2),
        Quality::Low => (1024, 1),
        // One map of 4096: near by a tenth coarser than the first of two of 2048 was, further off finer, and half the views.
        Quality::Medium | Quality::High => (4096, 1),
    };
    if previous.is_none_or(|p| (p.quality == Quality::Low && !p.posed) != (quality == Quality::Low && !now.posed)) {
        commands.insert_resource(DirectionalLightShadowMap { size: map });
    }
    let shadow: CascadeShadowConfig = CascadeShadowConfigBuilder {
        num_cascades: cascades,
        first_cascade_far_bound: 0.45 * far,
        maximum_distance: far,
        minimum_distance: 0.05,
        ..default()
    }
    .build();
    if same_lamps {
        // Keep shadow views and temporal history across zoom steps. The
        // rear fill light has no cascades. Reuse the lights on a change
        // to the floor, blur or temporal smoothing as well.
        if previous.is_some_and(|p| p.reach != now.reach) {
            for (id, lamp) in &old {
                if lamp.shadow_maps_enabled {
                    commands.entity(id).insert(shadow.clone());
                }
            }
        }
        if previous.is_some_and(|p| SetFor { reach: now.reach, ..p } == now) {
            return;
        }
    } else {
        old.iter().for_each(|(lamp, _)| commands.entity(lamp).despawn());
        let [(.., sun, color), (behind, _, rim, rim_color)] = lamps(light);
        // One lamp as wide as the softbox, which the ray tracer takes as it is.
        let disc = SunDisk { angular_size: 2.0 * LAMP, ..SunDisk::OFF };
        let count = if now.live { 1 } else { quality.lamps() };
        for i in 0..count {
            let aside = if count == 1 { Vec2::ZERO } else { on_disc(i, count as f32) * LAMP };
            commands.spawn((
                Lamp,
                DirectionalLight {
                    illuminance: sun / count as f32,
                    shadow_maps_enabled: !now.live,
                    contact_shadows_enabled: quality != Quality::Low && !ortho && !now.live,
                    color,
                    ..default()
                },
                shadow.clone(),
                disc.clone(),
                sun_from(aside),
            ));
        }
        // The room fills the shade; the back light only rims the edges.
        commands.spawn((
            Lamp,
            DirectionalLight { illuminance: rim, color: rim_color, ..default() },
            disc,
            Transform::from_translation(behind).looking_at(Vec3::ZERO, Vec3::Y),
        ));
    }
    // A changed pool position does not change screen-space camera passes.
    if previous.is_none_or(|p| {
        !same_lamps || p.blur != now.blur || p.steady != now.steady || p.contact_size != now.contact_size || now.live
    }) {
        // What is worked out from the picture is made for perspective and goes without it.
        let mut world = commands.entity(*camera);
        world
        .remove::<(Smaa, Fxaa, Bloom, ScreenSpaceAmbientOcclusion, ContactShadows, TemporalAntiAliasing, MotionBlur)>();
        world.insert(Skybox { image: Some(stage.skies[usize::from(light)].clone()), brightness: SKY, ..default() });
        match quality {
            Quality::Low => world.insert(Fxaa::default()),
            Quality::Medium => {
                world.insert((Smaa { preset: SmaaPreset::High }, Bloom { intensity: 0.06, ..Bloom::NATURAL }))
            }
            Quality::High => {
                world.insert((Smaa { preset: SmaaPreset::Ultra }, Bloom { intensity: 0.08, ..Bloom::NATURAL }))
            }
        };
        if now.blur {
            world.insert(MotionBlur { shutter_angle: motion::SHUTTER, samples: motion::SAMPLES });
        }
        if now.steady {
            world.remove::<(Smaa, Fxaa)>().insert(TemporalAntiAliasing::default());
        }
        if now.live {
            let floor =
                live::Room { pool: now.pool.into(), backdrop: backdrop(light).to_linear().to_vec4(), floor: middle.y };
            world.insert((live::eye(quality), floor));
        } else {
            world.remove::<(live::Eye, live::Room)>();
        }
        if quality != Quality::Low && !ortho && !now.live {
            let quality_level = match quality {
                Quality::High => ScreenSpaceAmbientOcclusionQualityLevel::High,
                _ => ScreenSpaceAmbientOcclusionQualityLevel::Medium,
            };
            world.insert((
                ScreenSpaceAmbientOcclusion { quality_level, ..default() },
                // Keep the contact band short on fine assemblies. More samples
                // for close inspection, without raising the moving medium cost.
                ContactShadows {
                    linear_steps: if quality == Quality::High { 20 } else { 12 },
                    thickness: 0.006 * size.min(3.0),
                    length: 0.034 * size.min(3.0),
                },
            ));
        }
    }
    if previous.is_some_and(|p| p.light == light && p.quality == quality && p.pool == now.pool) {
        return;
    }
    clear.0 = backdrop(light);
    if let Some(mut stand) = solids.get_mut(&stage.stand) {
        stand.base_color = if light { Color::srgb(0.52, 0.52, 0.52) } else { Color::srgb(0.17, 0.17, 0.175) };
    }
    if let Some(mut bare) = solids.get_mut(&stage.bare) {
        bare.base_color = floor_colour(light);
    }
    if let Some(mut floor) = floors.get_mut(&stage.floor) {
        floor.base.base_color = floor_colour(light);
        (floor.extension.backdrop, floor.extension.pool) = (backdrop(light).to_linear().to_vec4(), now.pool.into());
        floor.extension.strength = if quality == Quality::High { Vec4::new(0.11, 0.013, 0.0, 0.0) } else { Vec4::ZERO };
    }
}

fn floor_colour(light: bool) -> Color {
    if light { Color::srgb(0.71, 0.70, 0.685) } else { Color::srgb(0.18, 0.178, 0.174) }
}

/// Sorts what is see-through pixel by pixel, where such bodies stand in one another: drawn one body after the other, the
/// nearer could end up behind. It takes memory for every pixel, so only while there is something to see through, and not
/// at low quality.
pub fn sort_glass(
    state: Res<State>,
    card: Option<Res<RenderDevice>>,
    images: Res<Assets<Image>>,
    mut commands: Commands,
    camera: Single<(Entity, &RenderTarget, Option<&OrderIndependentTransparencySettings>), With<WorldCamera>>,
) {
    let (camera, target, now) = camera.into_inner();
    let shown = &state.overlays;
    let bodies = shown.xray || state.cad_files.glass || !state.drawn.obstacles.is_empty();
    let glass = bodies || shown.reach || shown.ability.is_some();
    // The ghost lies where the machine is and is kept behind it by a bias, which the sorting does not know.
    let ghost = state.ghost.is_some() || state.posed.as_ref().is_some_and(|p| p.ghost.is_some());
    let wanted = glass && shown.quality != Quality::Low && !ghost;
    let size = target.as_image().and_then(|picture| images.get(picture)).map(|i| i.size().as_vec2());
    let settings = size.zip(card).filter(|_| wanted).map(|(size, card)| {
        // As much as the card lends one buffer, and no more than 1 GiB.
        let most = card.limits().max_storage_buffer_binding_size.min(1 << 30) as f32;
        layers(size, most)
    });
    match (settings, now) {
        (Some(layers), now) if now.is_none_or(|now| now.fragments_per_pixel_average != layers) => {
            commands.entity(camera).insert(OrderIndependentTransparencySettings {
                fragments_per_pixel_average: layers,
                sorted_fragment_max_count: 12,
                alpha_threshold: 0.0,
            });
        }
        (None, Some(_)) => {
            commands.entity(camera).remove::<OrderIndependentTransparencySettings>();
        }
        _ => {}
    }
}

/// How many see-through layers a pixel of a picture so large has room for on average: four, or what fits in `most` bytes
/// at 12 a layer.
fn layers(size: Vec2, most: f32) -> f32 {
    (most / (12.0 * size.x * size.y)).min(4.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A shader that does not parse has no imports for Bevy, and fails only on the graphics card, as a line in the log: a
    /// variable called `from`, a reserved word, once took the light rays away.
    #[test]
    fn the_floors_shaders_parse() {
        for (name, source) in [("floor.wesl", include_str!("floor.wesl")), ("live.wesl", include_str!("live.wesl"))] {
            assert!(!Shader::from_wesl(source, name).imports.is_empty(), "{name}");
        }
    }

    #[test]
    fn a_quality_is_known_by_its_name() {
        for quality in Quality::ALL {
            assert_eq!(Quality::from_id(quality.id()), Some(quality));
        }
        assert_eq!(Quality::from_id("ultra"), None);
        assert_eq!(Quality::default(), Quality::Medium);
        assert_eq!(
            ["Cpu", "IntegratedGpu", "DiscreteGpu", "Other"].map(Quality::suited),
            [Quality::Low, Quality::Low, Quality::Medium, Quality::Medium]
        );
    }

    /// The lamps' middle is the light's, near enough that the light comes from where it should, and none stands outside the
    /// softbox. By hand: a picture of 3840 x 2160 with four layers of 12 bytes takes 398 MB, one of 7680 x 4320 in 1 GiB
    /// has 2.7.
    #[test]
    fn the_lamps_fill_the_softbox_and_the_layers_fit_the_card() {
        for quality in Quality::ALL {
            let count = quality.lamps();
            let places: Vec<Vec2> = (0..count).map(|k| on_disc(k, count as f32)).collect();
            assert!(places.iter().all(|p| p.length() <= 1.0));
            assert!(count == 1 || (places.iter().sum::<Vec2>() / count as f32).length() < 0.2, "{places:?}");
        }
        assert_eq!(layers(Vec2::new(3840.0, 2160.0), 1073741824.0), 4.0);
        assert!((layers(Vec2::new(7680.0, 4320.0), 1073741824.0) - 2.697).abs() < 1e-3);
    }

    /// By hand: a camera 2 m up looking 45 degrees down at the origin is mirrored by the ground 2 m below it, looking 45
    /// degrees up at the same place; a point to the right of the machine's middle is on its left, as far out.
    #[test]
    fn the_mirrors_camera_looks_up_from_below_the_floor() {
        let above = Transform::from_xyz(0.0, 2.0, 2.0).looking_at(Vec3::ZERO, Vec3::Y);
        let under = below(&above, 0.0);
        assert!(under.translation.abs_diff_eq(Vec3::new(0.0, -2.0, 2.0), 1e-6));
        assert!(under.forward().abs_diff_eq(Vec3::new(0.0, 0.5f32.sqrt(), -0.5f32.sqrt()), 1e-6));
        let seen = |camera: &Transform, p: Vec3| camera.rotation.inverse() * (p - camera.translation);
        let (point, mirrored) = (Vec3::new(0.3, 0.4, 0.1), Vec3::new(0.3, -0.4, 0.1));
        let (a, b) = (seen(&above, mirrored), seen(&under, point));
        assert!(a.abs_diff_eq(b * Vec3::new(-1.0, 1.0, 1.0), 1e-6), "{a} {b}");
    }

    /// At the horizon and below it the background is the colour the floor fades into, so that no line shows between them.
    #[test]
    fn the_floor_meets_the_background_without_a_line() {
        for light in [false, true] {
            let image = sky(light);
            // The +z face's lower half looks below the horizon.
            let seen = image.get_color_at_3d(16, 20, 4).unwrap().to_linear();
            let floor = backdrop(light).to_linear();
            assert!((seen.red - floor.red).abs() < 1e-3 && (seen.blue - floor.blue).abs() < 1e-3, "{seen:?} {floor:?}");
        }
    }
}
