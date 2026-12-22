//! How a part of the scene looks: the solid it is drawn as (`Design`) and its material (`Finish`), from the kind of part
//! its id and shape say it is ("motor", "rail", "belt"), never from the machine. A part of no known kind is drawn from
//! its shape alone. The textures are made here, once, when the window opens.

use crate::solid::{self, Pieces, Skin, Solid};
use crate::{part_transform, to_bevy};
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
use bevy::math::Affine2;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use sim_core::{Part, Shape};
use std::collections::HashMap;
use std::f32::consts::TAU;

/// The solid a part is drawn as.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Design {
    /// A servo motor in a box, its flange towards this direction (one of the box's axes).
    Motor(Vec3),
    /// A motor in a cylinder, its flange at the top (`true`) or the bottom of the cylinder's axis.
    RoundMotor(bool),
    Gearbox,
    /// A toothed pulley with flanges.
    Pulley,
    /// A cylinder with bevelled rims: a roller, a drum, a table.
    Round,
    /// A thin tube with a ball joint at each end.
    Rod,
    /// An aluminium profile with T-slots along this axis of the box (0 x, 1 y, 2 z of Bevy's).
    Profile(usize),
    /// A guide rail along the longest edge.
    Rail,
    /// A plate or block bolted at its corners.
    Bolted,
    /// A box with bevelled edges.
    Block,
    /// A straight piece from one point to another: a round tube, a square bar, an aluminium profile.
    Tube,
    Beam,
    ProfileBeam,
    /// A rope or cable: round, and laid of strands.
    Cable,
    /// A web of film or paper: a thin sheet.
    Sheet,
    /// A strip of a toothed belt: drawn with the strips before and after it as one belt (`belt`).
    Belt,
}

/// The size a part has in its own frame, in metres: a box's edges as Bevy's axes have them, a cylinder's diameter and its
/// length along y, a straight piece's width and its length along y.
pub fn size_of(part: &Part) -> Vec3 {
    match &part.shape {
        Shape::Box { size } => Vec3::new(size[0] as f32, size[2] as f32, size[1] as f32).abs(),
        Shape::Cylinder { radius, length } => {
            Vec3::new(2.0 * *radius as f32, *length as f32, 2.0 * *radius as f32).abs()
        }
        Shape::Segment { to, width } => {
            Vec3::new(*width as f32, (to_bevy(*to) - to_bevy(part.pos)).length().max(1e-6), *width as f32)
        }
    }
    .max(Vec3::splat(1e-6))
}

/// Where a solid made at a part's size goes: as `part_transform`, but without its scale, and a straight piece with its
/// length along y, upright.
pub fn place(part: &Part) -> Transform {
    if let Shape::Segment { to, .. } = &part.shape {
        let (from, to) = (to_bevy(part.pos), to_bevy(*to));
        let along = (to - from).try_normalize().unwrap_or(Vec3::Y);
        if design_of_strip(part, &[]) == Design::Sheet {
            // A web lies across the scene's depth, Bevy's z, however its piece runs.
            let turn = Quat::from_rotation_arc(Vec3::X, along) * Quat::from_rotation_z(-std::f32::consts::FRAC_PI_2);
            return Transform::from_translation((from + to) / 2.0).with_rotation(turn);
        }
        return Transform::from_translation((from + to) / 2.0).with_rotation(solid::upright(along));
    }
    part_transform(part).with_scale(Vec3::ONE)
}

/// The words of a part's id: "rotor-bar" is a rotor's and a bar.
pub fn is(part: &Part, words: &[&str]) -> bool {
    part.id.split(['-', '_', '.', ' ']).any(|word| words.contains(&word))
}

/// A small sign on a turning part that shows its turn: a pulley's spoke, a shaft's bar.
pub fn is_mark(part: &Part) -> bool {
    part.id.ends_with("-bar") || part.id.ends_with("-spoke") || part.id.ends_with("-mark") || part.id == "belt-tooth"
}

/// Whether the part is bare metal by its colour: a grey, not a paint.
fn grey(part: &Part) -> bool {
    let [r, g, b] = part.color;
    r.max(g).max(b) - r.min(g).min(b) < 0.1
}

/// The solid for `part`, one of `parts` (its neighbours say which way a motor faces).
pub fn design(part: &Part, parts: &[Part]) -> Design {
    let size = size_of(part);
    match &part.shape {
        Shape::Cylinder { .. } if is(part, &["motor"]) => {
            RoundMotorTowards::of(part, parts).map_or(Design::RoundMotor(true), |up| Design::RoundMotor(up.0))
        }
        Shape::Cylinder { .. } if is(part, &["gearbox", "gear"]) => Design::Gearbox,
        Shape::Cylinder { .. } if is(part, &["pulley", "idler"]) && size.y < 1.5 * size.x => Design::Pulley,
        Shape::Cylinder { .. } if is(part, &["rod", "forearm"]) && size.y > 8.0 * size.x => Design::Rod,
        Shape::Cylinder { .. } => Design::Round,
        Shape::Segment { .. } => design_of_strip(part, parts),
        Shape::Box { .. } => {
            if is_mark(part) {
                return Design::Block;
            }
            // A flat motor (a linear motor's coil, a torque motor drawn as a plate) is a plate, and so is one that runs
            // on the track's segments itself.
            if is(part, &["motor"])
                && size.min_element() > 0.4 * size.max_element()
                && !parts.iter().any(|p| is(p, &["segment", "magnet"]))
            {
                return Design::Motor(motor_axis(part, parts));
            }
            if is(part, &["rail"]) {
                return Design::Rail;
            }
            let long = solid::longest(size);
            let section = [size[(long + 1) % 3], size[(long + 2) % 3]];
            let (thick, thin) = (section[0].max(section[1]), section[0].min(section[1]));
            // Aluminium profiles are made up to some 160 mm wide: a stouter column is steel.
            let bar = thick <= 2.5 * thin && thick < 0.18 && size[long] >= 4.0 * thick;
            // Long, but ground, forged or cut, or no part at all but a mark.
            let solid =
                ["payload", "box", "workpiece", "quill", "follower", "blade", "window", "crank", "fixture", "rod"];
            if bar && !is(part, &solid) {
                Design::Profile(long)
            } else if is(part, &["motor", "gearbox", "carriage", "slider", "trolley", "plate", "platform"])
                || is(part, &["table", "flange", "bracket", "base", "bed", "fixture", "slide", "effector"])
            {
                Design::Bolted
            } else {
                Design::Block
            }
        }
    }
}

/// The solid of a straight piece from one point to another (`Shape::Segment`).
fn design_of_strip(part: &Part, parts: &[Part]) -> Design {
    let size = size_of(part);
    match part.id {
        "belt" => Design::Belt,
        _ if is(part, &["motor"]) => Design::RoundMotor(true),
        _ if is(part, &["web", "film", "sheet"]) => Design::Sheet,
        _ if is(part, &["cable", "rope", "sling", "hose", "wire"]) => Design::Cable,
        // A cylinder's rod slides into it: a plain round bar however far it is out.
        _ if is(part, &["rod", "forearm"])
            && size.y > 8.0 * size.x
            && !parts.iter().any(|p| is(p, &["cylinder"]) && matches!(p.shape, Shape::Segment { .. })) =>
        {
            Design::Rod
        }
        _ if is(part, &["cylinder", "rod", "forearm", "link", "arm", "shaft", "screw", "ram", "quill"]) => Design::Tube,
        _ if is(part, &["column", "gearbox"]) => Design::Tube,
        // Steel bars, solid: a rack, a crank, a linear motor's track.
        _ if is(part, &["rack", "crank", "segment", "effector"]) => Design::Beam,
        _ if grey(part) && size.y > 4.0 * size.x && size.x >= 0.02 => Design::ProfileBeam,
        _ => Design::Beam,
    }
}

/// The nearest part to `part` that a motor drives or stands on, as a direction in the scene; else away from the bar on
/// its shaft, which is drawn at a motor's far end.
fn driven(part: &Part, parts: &[Part]) -> Option<Vec3> {
    let at = to_bevy(part.pos);
    let nearest = |words: &[&str]| {
        parts
            .iter()
            .filter(|p| !is_mark(p) && is(p, words))
            .map(|p| place(p).translation - at)
            .filter(|d| d.length() > 1e-4)
            .min_by(|a, b| a.length().total_cmp(&b.length()))
            // Only one that touches it: a machine's other motors' gearboxes say nothing.
            .filter(|d| d.length() < 2.0 * size_of(part).max_element())
    };
    let bar = |parts: &[Part]| {
        parts
            .iter()
            .filter(|p| p.id == "rotor-bar")
            .map(|p| at - to_bevy(p.pos))
            .filter(|d| d.length() > 1e-4 && d.length() < 2.0 * size_of(part).max_element())
            .min_by(|a, b| a.length().total_cmp(&b.length()))
    };
    nearest(&["gearbox", "pulley", "drum", "roll", "screw", "disc"]).or_else(|| bar(parts))
}

/// The axis of a motor in a box, in the box's own frame, towards its flange: the box's longest edge, or where none is
/// clearly longest the one that points at what it drives.
fn motor_axis(part: &Part, parts: &[Part]) -> Vec3 {
    let size = size_of(part);
    let long = solid::longest(size);
    let towards = driven(part, parts).map(|d| place(part).rotation.inverse() * d);
    let second = (0..3).filter(|i| *i != long).map(|i| size[i]).fold(0.0, f32::max);
    let axis = match towards {
        Some(d) if size[long] < 1.15 * second => solid::longest(d.abs()),
        _ => long,
    };
    let sign = towards.map_or(-1.0, |d| if d[axis] < 0.0 { -1.0 } else { 1.0 });
    Vec3::AXES[axis] * sign
}

/// Which end of a motor in a cylinder its flange is at: `None` where what it drives stands beside it.
struct RoundMotorTowards(bool);

impl RoundMotorTowards {
    fn of(part: &Part, parts: &[Part]) -> Option<Self> {
        let d = place(part).rotation.inverse() * driven(part, parts)?;
        (d.y.abs() > 0.3 * d.length()).then_some(Self(d.y > 0.0))
    }
}

/// The pieces a part of this design and size is put together from. `None`: nothing of its own (`Design::Belt`).
pub fn pieces(design: Design, size: Vec3) -> Option<Pieces> {
    let body = |solid: Solid| Some(vec![(Skin::Body, solid)]);
    let bevel = solid::bevel_of(size);
    match design {
        Design::Motor(towards) => Some(solid::square_motor(size, towards)),
        Design::RoundMotor(up) => Some(solid::round_motor(size.x / 2.0, size.y, if up { 1.0 } else { -1.0 })),
        Design::Gearbox => Some(solid::gearbox(size.x / 2.0, size.y)),
        Design::Pulley => Some(solid::pulley(size.x / 2.0, size.y)),
        Design::Round | Design::Tube => body(solid::round_bar(size.x / 2.0, size.y, bevel)),
        Design::Rod => Some(solid::jointed_rod(size.x / 2.0, size.y)),
        Design::Profile(axis) => {
            // The profile is made along y: turned to the box's long axis, its width and depth are the other two.
            let turn = solid::upright(Vec3::AXES[axis]);
            let own = (turn.inverse() * size).abs();
            body(solid::profile(own.x, own.y, own.z).moved(Transform::from_rotation(turn)))
        }
        Design::Rail => Some(solid::rail(size)),
        Design::Bolted => Some(solid::bolted(size)),
        Design::Block | Design::Beam => body(solid::bevelled(size, bevel)),
        Design::ProfileBeam => body(solid::profile(size.x, size.y, size.z)),
        Design::Cable => body(solid::round_bar(size.x / 2.0, size.y, 0.0)),
        Design::Sheet => body(solid::bevelled(Vec3::new(0.0012, size.y, size.z), 0.0002)),
        Design::Belt => None,
    }
}

/// What a part is drawn as, and the size its solid was made at: a part whose size changes a little is stretched, one that
/// changes more is made anew.
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct Drawn {
    pub design: Design,
    pub made: Vec3,
}

impl Drawn {
    /// Whether a part of `size` can still be drawn with the solid made, stretched to it.
    pub fn fits(&self, size: Vec3) -> bool {
        (size / self.made).cmpge(Vec3::splat(0.8)).all() && (size / self.made).cmple(Vec3::splat(1.25)).all()
    }
}

/// A piece of a part other than its body: its bolts, its flange.
#[derive(Component)]
pub struct Trim;

/// The meshes made, by design and size, so that equal parts share theirs.
#[derive(Resource, Default)]
pub struct Solids(Vec<(Drawn, Vec<(Skin, Handle<Mesh>)>)>);

impl Solids {
    /// The meshes of the pieces of a part so drawn; none for one that is not drawn by itself (`Design::Belt`).
    fn meshes(&mut self, drawn: Drawn, meshes: &mut Assets<Mesh>) -> Vec<(Skin, Handle<Mesh>)> {
        if let Some((_, made)) = self.0.iter().find(|(d, _)| *d == drawn) {
            return made.clone();
        }
        // The parts on screen hold their own: a rope that changes length all day leaves no pile of old ones here.
        if self.0.len() > 256 {
            self.0.clear();
        }
        let made: Vec<_> = pieces(drawn.design, drawn.made)
            .into_iter()
            .flatten()
            .map(|(skin, solid)| (skin, meshes.add(solid.mesh())))
            .collect();
        self.0.push((drawn, made.clone()));
        made
    }

    /// Gives `entity` the pieces of a part so drawn: its body in its own `material`, the others as its children.
    pub fn dress(
        &mut self,
        entity: &mut EntityCommands,
        drawn: Drawn,
        material: &Handle<StandardMaterial>,
        meshes: &mut Assets<Mesh>,
        textures: &Textures,
    ) {
        entity.despawn_related::<Children>().insert(drawn);
        for (skin, mesh) in self.meshes(drawn, meshes) {
            if skin == Skin::Body {
                entity.insert((Mesh3d(mesh), MeshMaterial3d(material.clone())));
            } else {
                entity.with_child((Trim, Mesh3d(mesh), MeshMaterial3d(textures.skin(skin))));
            }
        }
    }
}

/// What a surface feels like, as a texture.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Grain {
    /// Polished, or too small to see.
    None,
    /// Fine lines along the metal, as rolled, drawn or turned.
    Brushed,
    /// The slight unevenness of paint on a casting.
    Cast,
    /// The strands of a rope.
    Laid,
}

/// A part's material besides its colour.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Finish {
    pub metallic: f32,
    pub roughness: f32,
    pub reflectance: f32,
    pub clearcoat: f32,
    pub grain: Grain,
    /// How far the part's grey is lifted towards bare metal's own brightness, 0 to 1: a metal reflects most of the light
    /// that meets it, so a mid grey that reads as aluminium on paint reads as lead on metal.
    pub lift: f32,
}

const PAINT: Finish =
    Finish { metallic: 0.0, roughness: 0.42, reflectance: 0.5, clearcoat: 0.35, grain: Grain::Cast, lift: 0.0 };
/// What a colour with a meaning (heat, load, tension) is drawn on: matt paint, so that it reads the same on a profile as
/// on a motor and no reflection washes it out.
pub const MEANING: Finish =
    Finish { metallic: 0.0, roughness: 0.6, reflectance: 0.35, clearcoat: 0.0, grain: Grain::None, lift: 0.0 };
const ANODISED: Finish =
    Finish { metallic: 1.0, roughness: 0.38, reflectance: 0.5, clearcoat: 0.0, grain: Grain::Brushed, lift: 0.55 };
const STEEL: Finish =
    Finish { metallic: 1.0, roughness: 0.24, reflectance: 0.5, clearcoat: 0.0, grain: Grain::Brushed, lift: 0.35 };
const RUBBER: Finish =
    Finish { metallic: 0.0, roughness: 0.82, reflectance: 0.3, clearcoat: 0.0, grain: Grain::None, lift: 0.0 };
const ROPE: Finish =
    Finish { metallic: 0.55, roughness: 0.5, reflectance: 0.5, clearcoat: 0.0, grain: Grain::Laid, lift: 0.0 };
const PLASTIC: Finish =
    Finish { metallic: 0.0, roughness: 0.5, reflectance: 0.45, clearcoat: 0.0, grain: Grain::None, lift: 0.0 };
const MIRROR: Finish =
    Finish { metallic: 1.0, roughness: 0.06, reflectance: 0.5, clearcoat: 0.0, grain: Grain::None, lift: 0.2 };

/// The colour a part is drawn in: its own, but for the greys near black, which the scenes give a third of all parts and
/// which against a dark hall are holes in the picture. They are lifted, by kind: what slides a cool slate, a gearbox a
/// warm grey, the rest between them. And a belt's marks, near white in the scene, only a shade lighter than its rubber.
pub fn color(part: &Part) -> [f32; 3] {
    if part.id == "belt-tooth" {
        return [0.21, 0.21, 0.22];
    }
    let [r, g, b] = part.color;
    if !grey(part) || r.max(g).max(b) >= 0.35 || is_mark(part) || is(part, &["belt", "rope", "cable", "chain"]) {
        return part.color;
    }
    match part {
        _ if is(part, &["gearbox"]) => [0.50, 0.47, 0.43],
        _ if is(part, &["carriage", "slider", "trolley", "ram", "arm", "link", "tool"]) => [0.29, 0.36, 0.46],
        _ => [0.38, 0.40, 0.43],
    }
}

/// The finish of a part by its kind and, where that says nothing, by its colour: grey is metal, any other colour paint.
pub fn finish(part: &Part, design: Design) -> Finish {
    let [r, g, b] = part.color;
    let dark = r.max(g).max(b) < 0.35;
    match design {
        Design::Belt => RUBBER,
        Design::Cable => ROPE,
        Design::Sheet => Finish { roughness: 0.3, ..PLASTIC },
        Design::Motor(_) | Design::RoundMotor(_) => PAINT,
        _ if part.id == "belt-tooth" || is(part, &["conveyor"]) => RUBBER,
        _ if is(part, &["screw"]) => Finish { grain: Grain::Laid, ..STEEL },
        _ if is(part, &["chain", "payload", "box", "workpiece", "core", "material"]) => PLASTIC,
        _ if is(part, &["roll"]) => Finish { roughness: 0.55, ..PLASTIC },
        _ if is(part, &["wafer"]) => MIRROR,
        // Large castings and welded frames are painted, whatever their colour.
        _ if !grey(part)
            || is(part, &["base", "bed", "column", "gearbox"]) && !matches!(design, Design::Profile(_)) =>
        {
            PAINT
        }
        Design::Rail | Design::Rod | Design::Tube | Design::Round if !dark => STEEL,
        _ if dark => Finish { metallic: 0.85, roughness: 0.42, lift: 0.08, ..ANODISED },
        _ => ANODISED,
    }
}

impl Finish {
    /// The part's colour on this finish.
    pub fn tint(&self, color: [f32; 3]) -> Color {
        let [r, g, b] = color.map(|c| c + (0.93 - c) * self.lift);
        Color::srgb(r, g, b)
    }

    /// Sets this finish on a material, its colour and transparency aside.
    pub fn apply(&self, material: &mut StandardMaterial, textures: &Textures) {
        (material.metallic, material.perceptual_roughness, material.reflectance, material.clearcoat) =
            (self.metallic, self.roughness, self.reflectance, self.clearcoat);
        material.clearcoat_perceptual_roughness = 0.12;
        let texture = textures.normal(self.grain);
        material.uv_transform = Affine2::from_scale(texture.as_ref().map_or(Vec2::ONE, |t| t.1));
        material.normal_map_texture = texture.map(|t| t.0);
    }
}

/// The textures and materials every part shares.
#[derive(Resource)]
pub struct Textures {
    brushed: Handle<Image>,
    cast: Handle<Image>,
    laid: Handle<Image>,
    /// A toothed belt's teeth, cut out (`belt`).
    pub teeth: Handle<Image>,
    skins: HashMap<Skin, Handle<StandardMaterial>>,
}

impl Textures {
    /// The normal map of a grain and how many times it repeats per metre along and across it.
    fn normal(&self, grain: Grain) -> Option<(Handle<Image>, Vec2)> {
        match grain {
            Grain::None => None,
            Grain::Brushed => Some((self.brushed.clone(), Vec2::new(5.0, 16.0))),
            Grain::Cast => Some((self.cast.clone(), Vec2::splat(12.0))),
            Grain::Laid => Some((self.laid.clone(), Vec2::splat(25.0))),
        }
    }

    /// The material of a piece other than a part's body.
    pub fn skin(&self, skin: Skin) -> Handle<StandardMaterial> {
        self.skins.get(&skin).cloned().unwrap_or_default()
    }

    pub fn new(images: &mut Assets<Image>, materials: &mut Assets<StandardMaterial>) -> Self {
        let mut textures = Self {
            brushed: images.add(brushed()),
            cast: images.add(cast()),
            laid: images.add(laid()),
            teeth: images.add(teeth()),
            skins: HashMap::new(),
        };
        let skins = [
            (Skin::Steel, [0.62, 0.63, 0.65], STEEL),
            (Skin::Black, [0.045, 0.047, 0.05], PLASTIC),
            (Skin::Bolt, [0.16, 0.16, 0.17], Finish { roughness: 0.35, grain: Grain::None, lift: 0.0, ..STEEL }),
        ];
        for (skin, color, finish) in skins {
            let mut material = StandardMaterial { base_color: finish.tint(color), ..default() };
            finish.apply(&mut material, &textures);
            textures.skins.insert(skin, materials.add(material));
        }
        textures
    }
}

/// A number from 0 to 1 that looks random, always the same for the same place.
fn noise(x: i32, y: i32, seed: u32) -> f32 {
    let mut h = (x as u32).wrapping_mul(0x9e37_79b1) ^ (y as u32).wrapping_mul(0x85eb_ca77) ^ seed;
    h = (h ^ (h >> 15)).wrapping_mul(0x2c1b_3c6d);
    h = (h ^ (h >> 12)).wrapping_mul(0x297a_2d39);
    (h ^ (h >> 15)) as f32 / u32::MAX as f32
}

/// `noise` smoothed between a grid of `cells` across the unit square, which repeats at its edges.
pub fn smooth_noise(u: f32, v: f32, cells: [i32; 2], seed: u32) -> f32 {
    let (x, y) = (u * cells[0] as f32, v * cells[1] as f32);
    let (ix, iy) = (x.floor() as i32, y.floor() as i32);
    let ease = |t: f32| t * t * (3.0 - 2.0 * t);
    let (fx, fy) = (ease(x - x.floor()), ease(y - y.floor()));
    let at = |i: i32, j: i32| noise((ix + i).rem_euclid(cells[0]), (iy + j).rem_euclid(cells[1]), seed);
    let across = |j: i32| at(0, j) + (at(1, j) - at(0, j)) * fx;
    across(0) + (across(1) - across(0)) * fy
}

/// A square texture that repeats, with all its smaller sizes down to `least` pixels, each the mean of the one before:
/// without them a fine pattern glitters from afar.
pub fn tiled(size: usize, least: usize, srgb: bool, pixel: impl Fn(f32, f32) -> [f32; 4]) -> Image {
    let mut level: Vec<[f32; 4]> = (0..size * size)
        .map(|i| pixel(((i % size) as f32 + 0.5) / size as f32, ((i / size) as f32 + 0.5) / size as f32))
        .collect();
    let (mut data, mut n, mut levels) = (Vec::new(), size, 0);
    loop {
        data.extend(level.iter().flat_map(|p| p.map(|c| (c.clamp(0.0, 1.0) * 255.0).round() as u8)));
        levels += 1;
        if n <= least.max(1) {
            break;
        }
        let half = n / 2;
        level = (0..half * half)
            .map(|i| {
                let (x, y) = (2 * (i % half), 2 * (i / half));
                let four = [level[y * n + x], level[y * n + x + 1], level[(y + 1) * n + x], level[(y + 1) * n + x + 1]];
                std::array::from_fn(|c| four.iter().map(|p| p[c]).sum::<f32>() / 4.0)
            })
            .collect();
        n = half;
    }
    let format = if srgb { TextureFormat::Rgba8UnormSrgb } else { TextureFormat::Rgba8Unorm };
    let extent = Extent3d { width: size as u32, height: size as u32, depth_or_array_layers: 1 };
    // Filled by hand: `Image::new` expects the largest size alone.
    let mut image = Image::new_fill(extent, TextureDimension::D2, &[0; 4], format, RenderAssetUsages::RENDER_WORLD);
    image.data = Some(data);
    image.texture_descriptor.mip_level_count = levels;
    image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        mag_filter: ImageFilterMode::Linear,
        min_filter: ImageFilterMode::Linear,
        mipmap_filter: ImageFilterMode::Linear,
        anisotropy_clamp: 8,
        ..default()
    });
    image
}

/// The normal map of a surface whose height over the unit square is `height`, in units where 1 is as high as wide.
fn bumps(size: usize, height: impl Fn(f32, f32) -> f32) -> Image {
    let step = 1.0 / size as f32;
    tiled(size, 1, false, |u, v| {
        let du = (height(u + step, v) - height(u - step, v)) / (2.0 * step);
        let dv = (height(u, v + step) - height(u, v - step)) / (2.0 * step);
        let n = Vec3::new(-du, -dv, 1.0).normalize() * 0.5 + 0.5;
        [n.x, n.y, n.z, 1.0]
    })
}

fn brushed() -> Image {
    bumps(256, |u, v| {
        let v = v.rem_euclid(1.0);
        0.0011 * smooth_noise(u, v, [3, 128], 1) + 0.0007 * smooth_noise(u, v, [9, 64], 2)
    })
}

fn cast() -> Image {
    bumps(256, |u, v| 0.0012 * smooth_noise(u, v, [48, 48], 3) + 0.0024 * smooth_noise(u, v, [16, 16], 4))
}

fn laid() -> Image {
    // Strands at a slant, each round.
    bumps(128, |u, v| 0.05 * (TAU * (3.0 * u + 2.0 * v)).sin().abs())
}

/// How a belt's texture is laid out across it (v): solid rubber, the teeth seen from their side, and their tops.
pub const TEETH_SOLID: f32 = 0.125;
pub const TEETH_SIDE: [f32; 2] = [0.28, 0.72];
pub const TEETH_TOP: f32 = 0.875;

/// One tooth of a belt along u: white where there is rubber, clear where there is none. From the side, the belt's back
/// is solid from `TEETH_SIDE`'s start and the tooth narrows towards its end.
fn teeth() -> Image {
    tiled(64, 8, true, |u, v| {
        let from_middle = (u - 0.5).abs();
        let rubber = if v < 0.25 {
            true
        } else if v < 0.75 {
            let down = (v - TEETH_SIDE[0]) / (TEETH_SIDE[1] - TEETH_SIDE[0]);
            down < 0.45 || from_middle < 0.34 - 0.12 * down
        } else {
            from_middle < 0.23
        };
        [1.0, 1.0, 1.0, if rubber { 1.0 } else { 0.0 }]
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(id: &'static str, shape: Shape) -> Part {
        Part::new(id, shape, [0.0; 3], [0.62, 0.64, 0.68])
    }

    /// A part's solid comes from its kind (the words of its id) and, for a kind nobody named, from its shape: a long bar
    /// of nearly square section is a profile along its long axis (the scene's x, y and z are Bevy's x, z and y), a plate
    /// stays a block.
    #[test]
    fn a_part_looks_as_its_kind_and_shape_say() {
        let of = |id, shape| design(&part(id, shape), &[]);
        let bar = |size: [f64; 3]| of("thing", Shape::Box { size });
        assert_eq!(bar([1.4, 0.04, 0.04]), Design::Profile(0));
        assert_eq!(bar([0.04, 1.4, 0.05]), Design::Profile(2));
        assert_eq!(bar([0.04, 0.05, 1.4]), Design::Profile(1));
        assert_eq!(bar([1.0, 0.5, 0.01]), Design::Block);
        assert_eq!(bar([0.1, 0.1, 0.1]), Design::Block);
        assert_eq!(of("thing", Shape::Cylinder { radius: 0.04, length: 0.1 }), Design::Round);
        assert_eq!(of("gearbox", Shape::Cylinder { radius: 0.04, length: 0.07 }), Design::Gearbox);
        assert_eq!(of("pulley", Shape::Cylinder { radius: 0.04, length: 0.03 }), Design::Pulley);
        assert_eq!(of("rail", Shape::Box { size: [1.0, 0.02, 0.02] }), Design::Rail);
        assert_eq!(of("carriage", Shape::Box { size: [0.1, 0.1, 0.02] }), Design::Bolted);
        let strip = |width: f64| Shape::Segment { to: [1.0, 0.0, 0.0], width };
        assert_eq!(of("belt", strip(0.02)), Design::Belt);
        assert_eq!(of("rope", strip(0.02)), Design::Cable);
        assert_eq!(of("web", strip(0.3)), Design::Sheet);
        assert_eq!(of("rod", strip(0.02)), Design::Rod);
        assert_eq!(of("frame", strip(0.05)), Design::ProfileBeam);
        // A payload is no profile, however long.
        assert_eq!(of("payload", Shape::Box { size: [1.4, 0.04, 0.04] }), Design::Block);
        for id in ["thing", "motor", "gearbox", "rail", "rod"] {
            assert!(pieces(design(&part(id, strip(0.03)), &[]), Vec3::new(0.03, 1.0, 0.03)).is_some());
        }
    }

    /// What was guessed wrong by proportions alone, found by looking at every shipped machine: ground, forged and cut
    /// parts are no aluminium profiles, a steel column is none, and a mover on its track is no servo motor.
    #[test]
    fn long_parts_that_are_no_profiles_are_not_drawn_as_such() {
        let bar = |id| design(&part(id, Shape::Box { size: [0.04, 0.04, 0.5] }), &[]);
        for id in ["quill", "follower", "blade", "window", "crank-arm", "fixture", "rod"] {
            assert!(!matches!(bar(id), Design::Profile(_)), "{id}");
        }
        assert_eq!(bar("beam"), Design::Profile(1));
        assert_eq!(design(&part("column", Shape::Box { size: [0.2, 0.2, 4.0] }), &[]), Design::Block);
        let strip = |id, length| part(id, Shape::Segment { to: [length, 0.0, 0.0], width: 0.03 });
        for (id, expected) in [
            ("rack", Design::Beam),
            ("crank", Design::Beam),
            ("segment", Design::Beam),
            ("column", Design::Tube),
            ("gearbox", Design::Tube),
            ("frame", Design::ProfileBeam),
        ] {
            assert_eq!(design(&strip(id, 1.0), &[]), expected, "{id}");
        }
        // A delta's rod has a joint at each end, an electric cylinder's slides into it.
        assert_eq!(design(&strip("rod", 1.0), &[]), Design::Rod);
        assert_eq!(design(&strip("rod", 1.0), &[strip("cylinder", 0.5)]), Design::Tube);
        let mover = part("motor", Shape::Box { size: [0.1, 0.08, 0.06] });
        assert!(matches!(design(&mover, &[]), Design::Motor(_)));
        assert_eq!(design(&mover, &[strip("segment", 1.0)]), Design::Bolted);
    }

    /// A motor's flange faces what it drives: the gearbox in front of it (the scene's -y is Bevy's +z), whether the motor's
    /// box is longest along that axis or a cube; without one, away from the bar on its shaft.
    #[test]
    fn a_motor_faces_what_it_drives() {
        let motor = |size: [f64; 3]| part("motor", Shape::Box { size });
        let gearbox = |pos| Part::new("gearbox", Shape::Cylinder { radius: 0.03, length: 0.06 }, pos, [0.3; 3]);
        let front = [gearbox([0.0, -0.1, 0.0])];
        assert_eq!(design(&motor([0.07, 0.13, 0.07]), &front), Design::Motor(Vec3::Z));
        assert_eq!(design(&motor([0.08, 0.08, 0.08]), &[gearbox([0.1, 0.0, 0.0])]), Design::Motor(Vec3::X));
        assert_eq!(design(&motor([0.08, 0.08, 0.08]), &[gearbox([0.0, 0.0, -0.1])]), Design::Motor(Vec3::NEG_Y));
        let bar = Part::new("rotor-bar", Shape::Box { size: [0.06, 0.004, 0.01] }, [0.0, 0.0, 0.07], [0.1; 3]);
        assert_eq!(design(&motor([0.07, 0.07, 0.13]), &[bar]), Design::Motor(Vec3::NEG_Y));
        let round = part("motor", Shape::Cylinder { radius: 0.04, length: 0.08 });
        assert_eq!(design(&round, &front), Design::RoundMotor(true));
    }

    /// Bare metal is a metal, a paint is none, and a belt is rubber; a colour that means something is always matt paint.
    #[test]
    fn a_finish_follows_the_kind_of_part() {
        let finish_of = |id, shape: Shape, color| {
            let part = Part::new(id, shape, [0.0; 3], color);
            finish(&part, design(&part, &[]))
        };
        let bar = || Shape::Box { size: [1.4, 0.04, 0.04] };
        assert_eq!(finish_of("beam", bar(), [0.6, 0.62, 0.65]).metallic, 1.0);
        assert_eq!(finish_of("beam", bar(), [0.9, 0.45, 0.1]).metallic, 0.0);
        let belt = finish_of("belt", Shape::Segment { to: [1.0, 0.0, 0.0], width: 0.02 }, [0.08; 3]);
        assert!(belt.metallic == 0.0 && belt.roughness > 0.7);
        assert_eq!(MEANING.metallic, 0.0);
    }

    /// A texture holds every smaller size of itself: 64 x 64 down to 8 x 8 is 4096 + 1024 + 256 + 64 pixels of 4 bytes.
    #[test]
    fn a_texture_brings_its_smaller_sizes() {
        let image = teeth();
        assert_eq!(image.texture_descriptor.mip_level_count, 4);
        assert_eq!(image.data.unwrap().len(), 4 * (4096 + 1024 + 256 + 64));
    }
}
