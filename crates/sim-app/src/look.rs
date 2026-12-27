//! How a part of the scene looks: the solid it is drawn as (`Design`) and its material (`Finish`), from the kind of part
//! its id and shape say it is ("motor", "rail", "belt"), never from the machine. A part of no known kind is drawn from
//! its shape alone. The textures are made here, once, when the window opens.

use crate::solid::{self, Pieces, Skin, Solid};
use crate::{part_transform, to_bevy, turn_of};
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
use bevy::math::Affine2;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use sim_core::{Part, Shape};
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};
use std::hash::Hasher;

/// The solid a part is drawn as.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Design {
    /// A servo motor in a box, its shaft towards the part's own -y (`sim_core::draw::motor`).
    Motor,
    /// A motor in a cylinder, its shaft the same way.
    RoundMotor,
    Gearbox,
    /// A toothed pulley with flanges, the teeth so many metres apart as those of the belt on it.
    Pulley(f32),
    /// A pinion with teeth so many metres apart on its pitch circle, and its mean over its turn (`motion`).
    Pinion(f32),
    SpunPinion(f32),
    /// A rack with teeth so many metres apart, on the face along Bevy's axis 1 x, 2 y or 3 z, or against it (-1 ..).
    Rack(f32, i8),
    /// A robot's link, or of one drawn in pieces that from one share of its length to another; and whether it goes round a joint
    /// at its start and its end.
    Casting([f32; 2], [bool; 2]),
    /// A robot's tool flange, its tool along y.
    Flange,
    /// What a machine handles (`solid::Load`).
    Load(solid::Load),
    /// A cylinder with bevelled rims: a roller, a drum, a table.
    Round,
    /// A screw whose thread climbs so many metres a turn.
    Screw(f32),
    /// The mean of a pulley and of a screw over their turn (`motion`).
    SpunPulley(f32),
    SpunScrew(f32),
    /// Coloured by what is known of its inside (`field`), which has its mesh.
    Field,
    /// A plate of any outline: which one, as a number of its corners.
    Plate(u64),
    /// A thin tube with a ball joint at each end.
    Rod,
    /// An aluminium profile with T-slots along this axis of the box (0 x, 1 y, 2 z of Bevy's).
    Profile(usize),
    /// A hollow section of steel along this axis of the box.
    Hollow(usize),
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
    /// A strip of a rope, a cable or a hose, drawn with the whole line (`lines`).
    Line,
    /// The connector at a cable's end, along the part's own y.
    Plug,
    /// A link of a cable chain, along its x.
    Link,
    /// A web of film or paper: a thin sheet.
    Sheet,
    /// A stacking tote, in a rack with the angles it stands on.
    Tote(bool),
    /// A strip of a toothed belt: drawn with the strips before and after it as one belt (`belt`).
    Belt,
}

/// The size a part has in its own frame, in metres: a box's edges as Bevy's axes have them, a cylinder's diameter and its
/// length along y, a straight piece's width and its length along y.
pub fn size_of(part: &Part) -> Vec3 {
    match &part.shape {
        Shape::Box { size } => Vec3::new(size[0] as f32, size[2] as f32, size[1] as f32).abs(),
        Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => {
            Vec3::new(2.0 * *radius as f32, *length as f32, 2.0 * *radius as f32).abs()
        }
        // Made as large as it is; only its thickness could be stretched.
        Shape::Prism { length, .. } => Vec3::new(1.0, *length as f32, 1.0).abs(),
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
        let ([along, across, through], _) = part.strip(*to);
        let back = |v: [f64; 3]| v.map(|c| -c);
        return Transform::from_translation((to_bevy(part.pos) + to_bevy(*to)) / 2.0).with_rotation(turn_of([
            back(through),
            along,
            back(across),
        ]));
    }
    part_transform(part).with_scale(Vec3::ONE)
}

/// The words of a part's id: "rotor-bar" is a rotor's and a bar.
pub fn is(part: &Part, words: &[&str]) -> bool {
    part.is(words)
}

/// The design of a plate of any outline (`Shape::Prism`).
pub fn cut_of(part: &Part) -> Design {
    let mut hash = std::hash::DefaultHasher::new();
    if let Shape::Prism { outline, .. } = &part.shape {
        outline.iter().flatten().for_each(|v| hash.write_u64(v.to_bits()));
    }
    Design::Plate(hash.finish())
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

/// What a part is that a machine handles, a container aside.
fn load(part: &Part) -> Option<solid::Load> {
    let size = size_of(part);
    let handled = matches!(part.shape, Shape::Box { .. }) && is(part, &["payload", "goods"]);
    (handled && !tote(part, size)).then(|| solid::Load::of(size))
}

/// Whether a load has a Euro container's footprint, 400 by 600 mm, and is no higher than one is made.
fn tote(part: &Part, size: Vec3) -> bool {
    let foot = Vec2::new(size.x.min(size.z), size.x.max(size.z));
    is(part, &["payload", "tote"]) && foot.distance(Vec2::new(0.4, 0.6)) < 1e-3 && size.y < 0.42
}

/// Whether the part is bright bare metal: ground, or fresh from the lathe.
fn bright(part: &Part) -> bool {
    grey(part) && part.color[0] >= 0.62
}

/// The solid for `part`, one of `parts` (its neighbours say which way a motor faces).
pub fn design(part: &Part, parts: &[Part]) -> Design {
    let size = size_of(part);
    match &part.shape {
        Shape::Prism { .. } => cut_of(part),
        Shape::Screw { lead, .. } => Design::Screw(*lead as f32),
        Shape::Cylinder { .. } if is(part, &["motor"]) => Design::RoundMotor,
        // As many teeth as a gear has: a config may ask for any.
        Shape::Cylinder { .. } if is(part, &["pinion"]) && (8.0..=400.0).contains(&(PI * size.x / part.pitch)) => {
            Design::Pinion(part.pitch)
        }
        Shape::Cylinder { .. } if is(part, &["pinion"]) => Design::Round,
        Shape::Cylinder { .. } if is(part, &["gearbox", "gear"]) => Design::Gearbox,
        Shape::Cylinder { .. } if is(part, &["pulley", "idler"]) && size.y < 1.5 * size.x => {
            Design::Pulley(crate::belt::pitch_on(part, parts))
        }
        Shape::Cylinder { .. } if is(part, &["rod", "forearm"]) && size.y > 8.0 * size.x => Design::Rod,
        Shape::Cylinder { .. } => Design::Round,
        Shape::Segment { .. } => design_of_strip(part, parts),
        Shape::Box { .. } => {
            if is_mark(part) {
                return Design::Block;
            }
            if part.id.ends_with("cable-chain") {
                return Design::Link;
            }
            // A cable's connector (`sim_core::draw::PLUG`); a box a cable comes out of is one.
            if is(part, &["plug"]) && size.x < 0.05 && size.z > 1.5 * size.x {
                return Design::Plug;
            }
            if tote(part, size) {
                return Design::Tote(!is(part, &["payload"]));
            }
            if let Some(kind) = load(part) {
                return Design::Load(kind);
            }
            if part.id == "flange" && size.min_element() > 0.6 * size.max_element() {
                return Design::Flange;
            }
            if part.id == "rack"
                && let Some(teeth) = toothed(part, size, parts)
            {
                return teeth;
            }
            // A flat motor (a linear motor's coil, a torque motor drawn as a plate) is a plate, and so is one that runs
            // on the track's segments itself.
            if is(part, &["motor"])
                && size.min_element() > 0.4 * size.max_element()
                && !parts.iter().any(|p| is(p, &["segment", "magnet"]))
            {
                return Design::Motor;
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
            let solid = [
                "payload",
                "box",
                "workpiece",
                "quill",
                "follower",
                "blade",
                "window",
                "crank",
                "fixture",
                "rod",
                "rack",
            ];
            if bar && !is(part, &solid) {
                Design::Profile(long)
            } else if thick <= 2.5 * thin && size[long] >= 4.0 * thick && is(part, &["frame", "post", "column", "beam"])
            {
                Design::Hollow(long)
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

/// The teeth of a rack `size` large, as far apart as those of the pinion that rolls on it, on the face it rolls on. None where
/// none does, or the rack is too thin for them.
fn toothed(rack: &Part, size: Vec3, parts: &[Part]) -> Option<Design> {
    let pinions = parts.iter().filter(|p| p.pitch > 0.0 && is(p, &["pinion"]));
    let (pitch, n) = pinions.into_iter().find_map(|p| Some((p.pitch, crate::mechanism::rack_normal(p, rack)?)))?;
    let up = place(rack).rotation.inverse() * -n;
    let axis = up.abs().max_position();
    // shortcut: a rack of over 4000 teeth stays plain, draw them near the camera alone when one that long ships.
    let fits = size[axis] > pitch && size.max_element() < 4000.0 * pitch;
    fits.then_some(Design::Rack(pitch, (axis as i8 + 1) * up[axis].signum() as i8))
}

/// Where a straight piece begins and ends.
fn ends(part: &Part) -> Option<[Vec3; 2]> {
    match &part.shape {
        Shape::Segment { to, .. } => Some([to_bevy(part.pos), to_bevy(*to)]),
        _ => None,
    }
}

/// Which share of a robot's link the piece `part` is, where it is drawn in several, one after the other.
fn share(part: &Part, parts: &[Part]) -> [f32; 2] {
    let Some([start, end]) = ends(part) else { return [0.0, 1.0] };
    // Pieces of one link go on as they went, in the same width; the next link begins at its joint's place too, but bends off,
    // or has its own stress.
    let width = |p: &Part| size_of(p).x;
    let goes_on = |a: [Vec3; 2], b: [Vec3; 2]| {
        a[1].distance(b[0]) < 1e-6 && (a[1] - a[0]).normalize_or_zero().dot((b[1] - b[0]).normalize_or_zero()) > 0.99
    };
    let long = |[a, b]: [Vec3; 2]| a.distance(b);
    let Some(own) = parts.iter().position(|p| std::ptr::eq(p, part)) else { return [0.0, 1.0] };
    let same = |p: &&Part| p.id == part.id && p.stress.is_some() == part.stress.is_some() && width(p) == width(part);
    let near = |a: f32, b: f32| (a - b).abs() < 0.2 * a;
    let (mut before, mut after, mut last) = (0.0, 0.0, [start, end]);
    for p in parts[..own].iter().rev().take_while(same) {
        let Some(e) = ends(p).filter(|e| goes_on(*e, last) && near(long(*e), long([start, end]))) else { break };
        (before, last) = (before + long(e), e);
    }
    last = [start, end];
    for p in parts[own + 1..].iter().take_while(same) {
        let Some(e) = ends(p).filter(|e| goes_on(last, *e) && near(long(*e), long([start, end]))) else { break };
        (after, last) = (after + long(e), e);
    }
    let whole = before + long([start, end]) + after;
    // To a thousandth, or a link that bends would have other pieces in every frame.
    [before / whole, 1.0 - after / whole].map(|u| (1e3 * u).round() / 1e3)
}

/// The solid of a straight piece from one point to another (`Shape::Segment`).
fn design_of_strip(part: &Part, parts: &[Part]) -> Design {
    let size = size_of(part);
    match part.id {
        "belt" => Design::Belt,
        // Before the motor: a "motor-cable" was drawn as a row of round motors, caps and all.
        _ if is(part, &["cable", "rope", "sling", "hose", "pipe", "wire"]) => Design::Line,
        _ if is(part, &["motor"]) => Design::RoundMotor,
        _ if is(part, &["web", "film", "sheet"]) => Design::Sheet,
        // A cylinder's rod slides into it: a plain round bar however far it is out.
        _ if is(part, &["rod", "forearm"])
            && size.y > 8.0 * size.x
            && !parts.iter().any(|p| is(p, &["cylinder"]) && matches!(p.shape, Shape::Segment { .. })) =>
        {
            Design::Rod
        }
        // An arm's lever for its parallelogram ends in a pin on either side.
        "lever" => Design::Casting([0.0, 1.0], [true; 2]),
        // One of no length, a SCARA's tool link, is no housing: `Seen::part` would draw its round ends out for metres.
        _ if part.id == "link" && !bright(part) && size.y > 1e-3 => {
            // Another link goes on from a joint.
            let meets = |own: Vec3, end: usize| {
                let other = |p: &&Part| p.id == part.id && !std::ptr::eq(*p, part);
                parts.iter().filter(other).filter_map(ends).any(|e| e[end].distance(own) < 1e-6)
            };
            let round = ends(part).map_or([false; 2], |[start, end]| [meets(start, 1), meets(end, 0)]);
            Design::Casting(share(part, parts), round)
        }
        _ if is(part, &["cylinder", "rod", "forearm", "link", "lever", "arm", "shaft", "ram", "quill"]) => Design::Tube,
        _ if is(part, &["column", "gearbox"]) => Design::Tube,
        // Steel bars, solid: a rack, a crank, a linear motor's track.
        _ if is(part, &["rack", "rail", "brace", "crank", "segment", "effector"]) => Design::Beam,
        _ if grey(part) && size.y > 4.0 * size.x && size.x >= 0.02 => Design::ProfileBeam,
        _ => Design::Beam,
    }
}

/// The pieces a part of this design and size is put together from. `None`: nothing of its own (`Design::Belt`,
/// `Design::Line`).
pub fn pieces(design: Design, size: Vec3, part: &Part) -> Option<Pieces> {
    let body = |solid: Solid| Some(vec![(Skin::Body, solid)]);
    let bevel = solid::bevel_of(size);
    match design {
        // The scene's depth is Bevy's -z.
        Design::Motor => Some(solid::square_motor(size, Vec3::Z)),
        Design::RoundMotor => Some(solid::round_motor(size.x / 2.0, size.y, 1.0)),
        Design::Screw(lead) => body(solid::screw(size.x / 2.0, size.y, lead)),
        Design::Plate(_) => {
            let Shape::Prism { outline, .. } = &part.shape else { return None };
            body(solid::extruded(
                &outline.iter().map(|p| Vec2::new(p[0] as f32, p[1] as f32)).collect::<Vec<_>>(),
                size.y,
            ))
        }
        // A wheel, a drum, a table: bolted round its hub, so that its turn is seen.
        Design::Round
            if size.x > 0.03
                && !is(part, &["hub", "coupling", "roller", "core", "base", "bearing", "foot", "unit"]) =>
        {
            Some(solid::bolted_disc(size.x / 2.0, size.y, bevel))
        }
        Design::Gearbox => Some(solid::gearbox(size.x / 2.0, size.y)),
        Design::Pulley(pitch) => Some(solid::pulley(size.x / 2.0, size.y, pitch)),
        Design::Pinion(pitch) => Some(solid::pinion(size.x / 2.0, size.y, pitch)),
        Design::SpunPinion(pitch) => Some(crate::motion::spun_pinion(size.x / 2.0, size.y, pitch)),
        Design::Rack(pitch, face) => {
            let up = Vec3::AXES[face.unsigned_abs() as usize - 1] * f32::from(face.signum());
            body(solid::rack(size, pitch, up))
        }
        Design::Casting(piece, round) => Some(solid::casting(size, piece, round)),
        Design::Flange => Some(solid::flange(size)),
        Design::Load(kind) => Some(solid::load(kind, size)),
        // A pressure vessel's ends are domed.
        Design::Round if is(part, &["accumulator"]) => body(solid::round_bar(size.x / 2.0, size.y, 0.33 * size.x)),
        Design::Field => None,
        Design::SpunPulley(pitch) => Some(crate::motion::spun_pulley(size.x / 2.0, size.y, pitch)),
        Design::SpunScrew(lead) => Some(crate::motion::spun_screw(size.x / 2.0, size.y, lead)),
        Design::Round | Design::Tube => body(solid::round_bar(size.x / 2.0, size.y, bevel)),
        Design::Rod => Some(solid::jointed_rod(size.x / 2.0, size.y)),
        Design::Profile(axis) | Design::Hollow(axis) => {
            // Made along y: turned to the box's long axis, its width and depth are the other two.
            let turn = solid::upright(Vec3::AXES[axis]);
            let own = (turn.inverse() * size).abs();
            let made = match design {
                Design::Hollow(_) => vec![(Skin::Body, solid::hollow(own.x, own.y, own.z))],
                _ => solid::profile(own.x, own.y, own.z),
            };
            let turned = |(skin, solid): (Skin, Solid)| (skin, solid.moved(Transform::from_rotation(turn)));
            Some(made.into_iter().map(turned).collect())
        }
        Design::Rail => Some(solid::rail(size)),
        Design::Bolted => Some(solid::bolted(size)),
        Design::Block | Design::Beam => body(solid::bevelled(size, bevel)),
        Design::ProfileBeam => Some(solid::profile(size.x, size.y, size.z)),
        Design::Plug => Some(solid::plug(size.x / 2.0, size.z)),
        Design::Tote(angles) => Some(solid::tote(size, angles)),
        Design::Link => body(solid::chain_link(size)),
        Design::Sheet => body(solid::bevelled(Vec3::new(0.0012, size.y, size.z), 0.0002)),
        Design::Belt | Design::Line => None,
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
pub struct Solids {
    entries: std::collections::VecDeque<CachedSolid>,
    bytes: usize,
}

struct CachedSolid {
    drawn: Drawn,
    meshes: Vec<(Skin, Handle<Mesh>)>,
    bytes: usize,
}

// Active entities keep their own handles. Only spare cache references
// count toward these two limits.
const CACHE_BYTES: usize = 64 * 1024 * 1024;

impl Solids {
    #[cfg(test)]
    pub(crate) fn retained(&self) -> (usize, usize) {
        assert!(self.entries.len() <= 256 && self.bytes <= CACHE_BYTES);
        (self.entries.len(), self.bytes)
    }

    /// The meshes of the pieces of a part so drawn; none for one that is not drawn by itself (`Design::Belt`).
    fn meshes(&mut self, drawn: Drawn, part: &Part, meshes: &mut Assets<Mesh>) -> Vec<(Skin, Handle<Mesh>)> {
        if let Some(i) = self.entries.iter().rposition(|item| item.drawn == drawn) {
            let hit = self.entries.remove(i).unwrap();
            let made = hit.meshes.clone();
            self.entries.push_back(hit);
            return made;
        }
        let mut bytes = 0;
        let made: Vec<_> = pieces(drawn.design, drawn.made, part)
            .into_iter()
            .flatten()
            .map(|(skin, solid)| {
                bytes += solid.bytes();
                (skin, meshes.add(solid.mesh()))
            })
            .collect();
        if bytes <= CACHE_BYTES {
            while self.entries.len() >= 256 || self.bytes + bytes > CACHE_BYTES {
                self.bytes -= self.entries.pop_front().unwrap().bytes;
            }
            self.bytes += bytes;
            self.entries.push_back(CachedSolid { drawn, meshes: made.clone(), bytes });
        }
        made
    }

    /// Gives `entity` the pieces of a part so drawn: its body in its own `material`, the others as its children.
    pub fn dress(
        &mut self,
        entity: &mut EntityCommands,
        drawn: Drawn,
        part: &Part,
        material: &Handle<StandardMaterial>,
        meshes: &mut Assets<Mesh>,
        textures: &Textures,
    ) {
        entity.despawn_related::<Children>().insert(drawn);
        for (skin, mesh) in self.meshes(drawn, part, meshes) {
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
    /// Anodised aluminium: the faint lines of the die under an even, silky oxide.
    Satin,
    /// The unevenness of a sand casting under its paint.
    Cast,
    /// Paint on a smooth part, with its orange peel.
    Painted,
    /// Plastic out of an eroded mould, or of boards and card: a fine even texture.
    Moulded,
    /// Rubber, dusty here and there.
    Rubber,
    /// The strands of a rope.
    Laid,
    /// The passes of a face mill, side by side, each with the arcs its cutter leaves.
    Milled,
}

/// A part's material besides its colour.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Finish {
    pub metallic: f32,
    pub roughness: f32,
    pub reflectance: f32,
    pub grain: Grain,
    /// What a metal reflects of light that meets it head on, linear; its part's grey only says how dark it was made. None:
    /// the part's own colour.
    pub metal: Option<[f32; 3]>,
}

/// Measured, linear in sRGB's primaries: the materials "Aluminum", "Iron" and "Stainless Steel" of physicallybased.info
/// (api.physicallybased.info/materials, read 2026-12-24).
const ALUMINIUM: [f32; 3] = [0.916, 0.923, 0.924];
const IRON: [f32; 3] = [0.53, 0.513, 0.494];
const STAINLESS: [f32; 3] = [0.669, 0.639, 0.598];
/// What the clear oxide on anodised aluminium leaves of its brightness [estimate].
const OXIDE: f32 = 0.62;
/// The scene's grey for a bare part, from which up it is as bright as its metal.
const BARE: f32 = 0.62;

/// What the grooves leave of a milled face's brightness [estimate].
const MATT: f32 = 0.25;

const PAINT: Finish = Finish { metallic: 0.0, roughness: 0.42, reflectance: 0.5, grain: Grain::Painted, metal: None };
/// A casting's paint: thicker and duller than a motor's.
const CASTING: Finish = Finish { roughness: 0.5, grain: Grain::Cast, ..PAINT };
/// What a colour with a meaning (heat, load, tension) is drawn on: matt paint, so that it reads the same on a profile as
/// on a motor and no reflection washes it out.
pub const MEANING: Finish =
    Finish { metallic: 0.0, roughness: 0.6, reflectance: 0.35, grain: Grain::None, metal: None };
/// Anodised aluminium, silk matt; bright machined steel; what is ground, hardened and polished: rails, shafts, rods.
const ANODISED: Finish = Finish {
    metallic: 1.0,
    roughness: 0.46,
    reflectance: 0.5,
    grain: Grain::Satin,
    metal: Some([ALUMINIUM[0] * OXIDE, ALUMINIUM[1] * OXIDE, ALUMINIUM[2] * OXIDE]),
};
const STEEL: Finish =
    Finish { metallic: 1.0, roughness: 0.34, reflectance: 0.5, grain: Grain::Brushed, metal: Some(IRON) };
/// A plate or a bed's top as the face mill leaves it, in the grey of steel. Rough and dark enough that the softbox does not
/// burn a face that mirrors it out to white: its highlight is F D / 4 with D = 1 / (pi 0.66^4), 0.42 of F, about what a grey
/// paint of 0.18 gives everywhere.
const MILLED: Finish = Finish {
    roughness: 0.66,
    grain: Grain::Milled,
    metal: Some([IRON[0] * MATT, IRON[1] * MATT, IRON[2] * MATT]),
    ..STEEL
};
const GROUND: Finish = Finish { roughness: 0.25, metal: Some(STAINLESS), ..STEEL };
// Render proxies only. The normal-incidence dielectric reflectance is
// 0.16 * reflectance². An illustrative n = 1.5 gives ((n-1)/(n+1))² = 4%.
const GLASS: Finish = Finish { metallic: 0.0, roughness: 0.085, reflectance: 0.5, grain: Grain::None, metal: None };
const RUBBER: Finish = Finish { roughness: 0.81, reflectance: 0.36, grain: Grain::Rubber, ..GLASS };
pub const ROPE: Finish = Finish { metallic: 0.55, roughness: 0.62, reflectance: 0.5, grain: Grain::Laid, metal: None };
/// A cable's sheath of matt polyurethane, and a hose of the same, smooth.
pub const SHEATH: Finish =
    Finish { metallic: 0.0, roughness: 0.55, reflectance: 0.45, grain: Grain::Moulded, metal: None };
pub const TUBING: Finish = Finish { metallic: 0.0, roughness: 0.22, reflectance: 0.5, grain: Grain::None, metal: None };
/// A drawn steel pipe, zinc-plated.
pub const PIPE: Finish = Finish { grain: Grain::None, ..STEEL };
const PLASTIC: Finish = Finish { roughness: 0.48, grain: Grain::Moulded, ..GLASS };
/// Card and sawn wood: matt.
const BOARD: Finish = Finish { roughness: 0.85, reflectance: 0.3, ..PLASTIC };
const MIRROR: Finish =
    Finish { metallic: 1.0, roughness: 0.06, reflectance: 0.5, grain: Grain::None, metal: Some(STAINLESS) };

/// Whether the part is a bare plate as large as a hand and more, which no profile, sheet or casting is: what a machine is
/// built on, milled all over.
fn plate(part: &Part, design: Design) -> bool {
    let size = size_of(part);
    let (least, most) = (size.min_element(), size.max_element());
    let middle = size.element_sum() - least - most;
    matches!(part.shape, Shape::Box { .. })
        && matches!(design, Design::Block | Design::Bolted)
        && grey(part)
        && part.color[0] >= 0.5
        && middle >= 0.12
        && least < 0.4 * middle
        && !is(part, &["payload", "tote", "goods", "conveyor", "cabinet", "carriage", "magnet", "material"])
}

/// The colour a part is drawn in: its own, but for the greys near black, which the scenes give a third of all parts and
/// which against a dark hall are holes in the picture. They are lifted, by kind: what slides a dark graphite, a gearbox a
/// warm grey, the rest between them. A painted bed or base in the scene's light grey is as dark as a machine tool's, or its
/// large faces are white under the lamps, and a conveyor's belt is of dark rubber. And a belt's marks, near white in the scene, only a shade lighter than its rubber.
///
/// What a machine handles has the colour of what it is made of, and an arm's castings the off-white they are sold in.
pub fn color(part: &Part) -> [f32; 3] {
    match load(part) {
        Some(solid::Load::Block) => return [0.70, 0.71, 0.72],
        Some(solid::Load::Pouch) => return [0.88, 0.87, 0.83],
        Some(solid::Load::Carton) => return [0.68, 0.57, 0.43],
        Some(solid::Load::Crate) => return [0.74, 0.64, 0.48],
        None => {}
    }
    if matches!(part.id, "link" | "lever") && !bright(part) {
        return [0.80, 0.79, 0.76];
    }
    if part.id == "belt-tooth" {
        return [0.21, 0.21, 0.22];
    }
    let [r, g, b] = part.color;
    if grey(part) && r.max(g).max(b) >= 0.5 && is(part, &["conveyor"]) {
        return [0.17, 0.18, 0.19];
    }
    if grey(part) && r.max(g).max(b) >= 0.5 && is(part, &["base", "bed"]) && !plate(part, Design::Block) {
        return part.color.map(|c| 0.55 * c);
    }
    if !grey(part)
        || r.max(g).max(b) >= 0.35
        || is_mark(part)
        || is(part, &["belt", "rope", "cable", "chain", "hose", "tile", "magnets", "bumper", "foot"])
    {
        return part.color;
    }
    match part {
        _ if is(part, &["gearbox"]) => [0.50, 0.47, 0.43],
        _ if is(part, &["carriage", "slider", "trolley", "ram", "arm", "link", "lever", "tool"]) => [0.33, 0.35, 0.38],
        _ => [0.41, 0.41, 0.41],
    }
}

/// The finish of a part by its kind and, where that says nothing, by its colour: grey is metal, any other colour paint.
pub fn finish(part: &Part, design: Design) -> Finish {
    let [r, g, b] = part.color;
    let dark = r.max(g).max(b) < 0.35;
    match design {
        _ if is(part, &["glass"]) => GLASS,
        Design::Casting(..) | Design::Flange => CASTING,
        Design::Load(solid::Load::Block) => ANODISED,
        Design::Load(solid::Load::Pouch) => Finish { roughness: 0.32, ..PLASTIC },
        Design::Load(_) => BOARD,
        _ if part.id == "gripper-cup" => RUBBER,
        Design::Belt => RUBBER,
        Design::Line if is(part, &["hose"]) => TUBING,
        Design::Line if is(part, &["cable"]) => SHEATH,
        Design::Line if is(part, &["pipe"]) => PIPE,
        Design::Line => ROPE,
        Design::Plug => STEEL,
        Design::Sheet => Finish { roughness: 0.3, ..PLASTIC },
        Design::Motor | Design::RoundMotor => PAINT,
        _ if plate(part, design) => MILLED,
        _ if part.id == "belt-tooth" || is(part, &["conveyor"]) => RUBBER,
        _ if is(part, &["screw"]) => GROUND,
        // Matt: smooth, the links' narrow tops mirror the lamp from afar, a pixel here and a pixel there.
        _ if is(part, &["chain"]) => Finish { roughness: 0.75, reflectance: 0.15, ..PLASTIC },
        _ if is(part, &["payload", "tote", "box", "workpiece", "core"]) => PLASTIC,
        _ if is(part, &["material"]) && !grey(part) => PLASTIC,
        _ if is(part, &["bumper", "foot"]) => RUBBER,
        _ if is(part, &["tile", "magnets"]) => PLASTIC,
        _ if is(part, &["roll"]) => Finish { roughness: 0.55, ..PLASTIC },
        _ if is(part, &["wafer"]) => MIRROR,
        // Large castings and welded frames are painted, whatever their colour.
        _ if !grey(part)
            || is(part, &["base", "bed", "column", "gearbox", "cabinet"])
                && !matches!(design, Design::Profile(_) | Design::Round | Design::Tube) =>
        {
            if is(part, &["base", "bed", "column", "gearbox"]) { CASTING } else { PAINT }
        }
        Design::Rail => GROUND,
        Design::Rod | Design::Tube | Design::Round if !dark => STEEL,
        // Dyed as it was anodised, or blackened: the metal under it shines through its colour.
        _ if dark => Finish { metallic: 0.85, metal: None, ..ANODISED },
        _ => ANODISED,
    }
}

/// The finish of a colour a CAD file gives and nothing more: a light grey is metal, any other colour paint. Without a
/// grain, for which the file has no measure.
pub fn bare([r, g, b]: [f32; 3]) -> Finish {
    let (most, least) = (r.max(g).max(b), r.min(g).min(b));
    let metal = most - least < 0.06 && (0.3..0.95).contains(&most);
    Finish { grain: Grain::None, ..if metal { ANODISED } else { PLASTIC } }
}

/// Mends two of Bevy 0.20.1's shaders as they are loaded (`with_surface`, `with_luma`).
pub fn mend_shaders(mut added: MessageReader<AssetEvent<Shader>>, mut shaders: ResMut<Assets<Shader>>) {
    type Mend = (&'static str, fn(&str) -> Option<String>, &'static str);
    const MENDS: [Mend; 2] = [
        (
            "pbr_fragment.wesl",
            with_surface,
            "metal is drawn without its grain, thin rods glitter, see `look::with_surface`",
        ),
        ("smaa.wesl", with_luma, "edges in the dark stay jagged, see `look::with_luma`"),
    ];
    for event in added.read() {
        let AssetEvent::Added { id } = event else { continue };
        let Some(shader) = shaders.get(*id) else { continue };
        let Some((_, mend, without)) = MENDS.iter().find(|m| shader.path.ends_with(m.0)) else { continue };
        let Some(source) = mend(shader.source.as_str()) else {
            warn!("Bevy's shader has changed: {without}");
            continue;
        };
        if let Some(mut shader) = shaders.get_mut(*id) {
            shader.source = bevy::shader::Source::Wesl(source.into());
        }
    }
}

/// The smoothing of edges with their contrast taken as the eye sees it. Its thresholds are for that, as its own notice says,
/// but Bevy hands it the picture in linear light: there two greys shown as 0.20 and 0.35 are 0.07 apart, below the threshold of
/// 0.1, and most edges of a dark picture were left as they are.
fn with_luma(source: &str) -> Option<String> {
    let (mark, read) = ("/// Luma Edge Detection", "= dot(textureSample(color_texture,");
    let luma = "fn luma(color: vec3<f32>, weights: vec3<f32>) -> f32 {\n    \
                return pow(max(dot(color, weights), 0.0), 1.0 / 2.2);\n}\n\n@if(SMAA_EDGE_DETECTION)\n";
    (source.matches(read).count() == 7 && source.matches(mark).count() == 1)
        .then(|| source.replace(read, "= luma(textureSample(color_texture,").replace(mark, &format!("{luma}\n{mark}")))
}

/// `with_grain`, `with_spread`.
fn with_surface(source: &str) -> Option<String> {
    with_spread(&with_grain(source)?)
}

/// The shader with a surface that bends within a pixel as rough as that makes it: on a rod three pixels thick the lamp's
/// highlight is a line thinner than one, which came out as a row of dots that crawled as it moved. The spread of the normals
/// in a pixel is added to the square of the roughness (Tokuyoshi and Kaplanyan 2019, "Improved Geometric Specular
/// Antialiasing", with their variance of a quarter pixel). What is flat, or large on screen, stays as it is.
fn with_spread(source: &str) -> Option<String> {
    let set = "        pbr_input.material.perceptual_roughness = perceptual_roughness;";
    let spread = "        let bends = vec2(length(dpdx(in.world_normal)), length(dpdy(in.world_normal)));
        let as_rough = pow(perceptual_roughness, 4.0) + min(0.5 * dot(bends, bends), 0.5);
        pbr_input.material.perceptual_roughness = pow(min(as_rough, 1.0), 0.25);";
    (source.matches(set).count() == 1).then(|| source.replace(set, spread))
}

/// The shader with a metal's grain: with the direction worked out for every material that has a grain, and without the
/// texture it might come from. Bevy works it out only where it is built with that texture (which brings its glTF reader into
/// the lock file), and never where the surface's normal comes from the pass before, which the shade in corners needs: the
/// direction stays zero, and a metal with a grain comes out white or black.
fn with_grain(source: &str) -> Option<String> {
    let (before, rest) = source.split_once("        // Adjust based on the anisotropy map if there is one.")?;
    let (_, after) = rest.split_once("        pbr_input.anisotropy_strength = anisotropy_strength;")?;
    let whole = format!("{before}        pbr_input.anisotropy_strength = anisotropy_strength;{after}");
    let (texture, normals) = ("PBR_ANISOTROPY_TEXTURE_SUPPORTED && ", "LOAD_PREPASS_NORMALS");
    (whole.contains(texture) && whole.contains(normals))
        .then(|| whole.replace(texture, "").replace(normals, "(LOAD_PREPASS_NORMALS && !STANDARD_MATERIAL_ANISOTROPY)"))
}

impl Finish {
    /// The part's colour on this finish.
    pub fn tint(&self, color: [f32; 3]) -> Color {
        let [r, g, b] = color;
        let Some(metal) = self.metal else { return Color::srgb(r, g, b) };
        let shade = (r.max(g).max(b) / BARE).min(1.0);
        let [r, g, b] = metal.map(|c| c * shade * shade);
        Color::linear_rgb(r, g, b)
    }

    /// Sets this finish on a material, its colour and transparency aside.
    pub fn apply(&self, material: &mut StandardMaterial, textures: &Textures) {
        (material.metallic, material.perceptual_roughness, material.reflectance) =
            (self.metallic, self.roughness, self.reflectance);
        // What is brushed, milled or turned is rougher across its grooves than along them: its lights are drawn out across.
        // The meshes' tangents run along the grain.
        (material.anisotropy_strength, material.anisotropy_rotation) =
            if matches!(self.grain, Grain::Brushed | Grain::Satin) && self.metallic > 0.5 {
                (0.5, 0.25 * TAU)
            } else {
                (0.0, 0.0)
            };
        let relief = textures.grains.get(&self.grain);
        material.uv_transform = Affine2::from_scale(relief.map_or(Vec2::ONE, |r| r.often));
        material.normal_map_texture = relief.map(|r| r.normal.clone());
        // Green is how rough, blue how metallic, red how open to the light round about: one picture is both maps.
        material.metallic_roughness_texture = relief.map(|r| r.wear.clone());
        material.occlusion_texture = relief.map(|r| r.wear.clone());
    }
}

/// A grain's two maps and how many times they repeat per metre along and across it.
struct Relief {
    normal: Handle<Image>,
    wear: Handle<Image>,
    often: Vec2,
}

/// The textures and materials every part shares.
#[derive(Resource)]
pub struct Textures {
    grains: HashMap<Grain, Relief>,
    /// A toothed belt's teeth, cut out (`belt`).
    pub teeth: Handle<Image>,
    /// What a part coloured from point to point is drawn in (`field`).
    pub field: Handle<StandardMaterial>,
    skins: HashMap<Skin, Handle<StandardMaterial>>,
}

impl Textures {
    /// The material of a piece other than a part's body.
    pub fn skin(&self, skin: Skin) -> Handle<StandardMaterial> {
        self.skins.get(&skin).cloned().unwrap_or_default()
    }

    pub fn new(images: &mut Assets<Image>, materials: &mut Assets<StandardMaterial>) -> Self {
        let mut relief =
            |grain, normal, often| (grain, Relief { normal: images.add(normal), wear: images.add(wear(grain)), often });
        let grains = HashMap::from([
            relief(Grain::Brushed, brushed(), Vec2::new(5.0, 16.0)),
            relief(Grain::Satin, satin(), Vec2::new(4.0, 10.0)),
            relief(Grain::Cast, cast(), Vec2::splat(8.0)),
            relief(Grain::Painted, painted(), Vec2::splat(8.0)),
            relief(Grain::Moulded, moulded(), Vec2::splat(10.0)),
            relief(Grain::Rubber, moulded(), Vec2::splat(8.0)),
            relief(Grain::Laid, laid(), Vec2::splat(25.0)),
            // Two passes of a cutter 50 mm wide a tile.
            relief(Grain::Milled, milled(), Vec2::splat(10.0)),
        ]);
        let mut textures = Self {
            grains,
            teeth: images.add(teeth()),
            field: materials.add(crate::field::material(images)),
            skins: HashMap::new(),
        };
        let skins = [
            (Skin::Steel, [BARE; 3], STEEL),
            (Skin::Black, [0.045, 0.047, 0.05], PLASTIC),
            (Skin::Bolt, [0.24, 0.24, 0.25], Finish { roughness: 0.35, grain: Grain::None, metal: None, ..STEEL }),
            // The bluish green of Okabe and Ito's palette, which nobody takes for the orange and blue beside it.
            (Skin::Strap, [0.0, 0.62, 0.45], Finish { roughness: 0.4, grain: Grain::None, ..PLASTIC }),
        ];
        for (skin, color, finish) in skins {
            let mut material = StandardMaterial { base_color: finish.tint(color), ..default() };
            finish.apply(&mut material, &textures);
            textures.skins.insert(skin, materials.add(material));
        }
        let mut haze = StandardMaterial { alpha_mode: AlphaMode::Blend, ..default() };
        STEEL.apply(&mut haze, &textures);
        haze.base_color = STEEL.tint([0.62, 0.63, 0.65]).with_alpha(0.5);
        textures.skins.insert(Skin::Haze, materials.add(haze));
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
    bumps(256, |u, v| 0.0010 * smooth_noise(u, v, [72, 72], 3) + 0.0018 * smooth_noise(u, v, [24, 24], 4))
}

fn satin() -> Image {
    bumps(256, |u, v| 0.0004 * smooth_noise(u, v, [2, 96], 5) + 0.0003 * smooth_noise(u, v, [90, 90], 6))
}

fn painted() -> Image {
    bumps(256, |u, v| 0.0006 * smooth_noise(u, v, [50, 50], 7) + 0.0008 * smooth_noise(u, v, [12, 12], 8))
}

fn moulded() -> Image {
    bumps(256, |u, v| 0.0007 * smooth_noise(u, v, [100, 100], 9))
}

/// How a grain's surface differs from place to place, as shares of its finish: red how much light from round about reaches
/// it, green how rough it is, blue how metallic. Hands, oil and dust leave it smoother in broad patches; the mean is near
/// 0.9 everywhere, so that no tile shows as one from afar.
fn wear(grain: Grain) -> Image {
    let patches = |u: f32, v: f32, cells: i32, seed: u32| smooth_noise(u, v, [cells, cells], seed);
    tiled(256, 1, false, |u, v| {
        let (open, rough) = match grain {
            Grain::Brushed => (1.0, 0.24 * smooth_noise(u, v, [3, 90], 21) + 0.12 * patches(u, v, 4, 22) + 0.72),
            Grain::Satin => (1.0, 0.10 * smooth_noise(u, v, [2, 60], 23) + 0.14 * patches(u, v, 5, 24) + 0.78),
            Grain::Cast => {
                let pits = patches(u, v, 24, 4);
                (0.80 + 0.20 * pits, 0.14 * patches(u, v, 5, 25) + 0.10 * pits + 0.78)
            }
            Grain::Painted => (1.0, 0.24 * patches(u, v, 4, 26) + 0.06 * patches(u, v, 30, 27) + 0.75),
            Grain::Moulded => (1.0, 0.12 * patches(u, v, 6, 28) + 0.10 * patches(u, v, 64, 29) + 0.79),
            Grain::Rubber => (0.9 + 0.1 * patches(u, v, 40, 30), 0.20 * patches(u, v, 6, 31) + 0.80),
            // The light does not reach down between a rope's strands.
            Grain::Laid => (0.35 + 0.65 * (TAU * (3.0 * u + 2.0 * v)).sin().abs().sqrt(), 0.9),
            Grain::Milled => (1.0, 0.16 * patches(u, v, 6, 32) + 0.82),
            Grain::None => (1.0, 1.0),
        };
        [open, rough, 1.0, 1.0]
    })
}

fn laid() -> Image {
    // Strands at a slant, each round.
    bumps(128, |u, v| 0.05 * (TAU * (3.0 * u + 2.0 * v)).sin().abs())
}

/// Two passes of a face mill, there and back: arcs a thirtieth of the tile apart, and each pass leaning a hair the other way,
/// as the spindle does, so that they can be told apart from where the arcs no longer can.
fn milled() -> Image {
    tiled(256, 1, false, |u, v| {
        let (pass, across) = (if v < 0.5 { 1.0 } else { -1.0 }, 4.0 * v.rem_euclid(0.5) - 1.0);
        let arc = u + pass * 0.18 * (1.0 - 0.8 * across * across).sqrt();
        let wave = 0.05 * (TAU * 30.0 * arc).cos();
        let n = Vec3::new(wave + 0.02 * pass, 0.4 * wave * across * pass, 1.0).normalize() * 0.5 + 0.5;
        [n.x, n.y, n.z, 1.0]
    })
}

/// How a belt's texture is laid out across it (v): solid rubber, the teeth seen from their side, and their tops.
pub const TEETH_SOLID: f32 = 0.125;
pub const TEETH_SIDE: [f32; 2] = [0.28, 0.72];
pub const TEETH_TOP: f32 = 0.875;

/// One tooth of a belt along u: white where there is rubber, clear where there is none. From the side, the belt's back
/// is solid from `TEETH_SIDE`'s start and the tooth narrows towards its end.
fn teeth() -> Image {
    // Down to one pixel: from afar the gaps between the teeth close, where a coarser pitch would lie about it.
    tiled(256, 1, true, |u, v| {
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

    #[test]
    fn reuse_keeps_the_recent_mesh_and_evicts_the_oldest() {
        let mut cache = Solids::default();
        let mut assets = Assets::default();
        let p = part("thing", Shape::Box { size: [1.; 3] });
        let key = |n: u16| Drawn { design: design(&p, &[]), made: Vec3::splat(f32::from(n) / 100.) };
        let first = cache.meshes(key(1), &p, &mut assets)[0].1.clone();
        for n in 2..=256 {
            cache.meshes(key(n), &p, &mut assets);
        }
        assert_eq!(cache.meshes(key(1), &p, &mut assets)[0].1, first);
        cache.meshes(key(257), &p, &mut assets);
        assert!(cache.bytes <= CACHE_BYTES && cache.entries.len() <= 256);
        assert!(!cache.entries.iter().any(|e| e.drawn == key(2)));
        assert_eq!(cache.meshes(key(1), &p, &mut assets)[0].1, first);
        assert_eq!(cache.bytes, cache.entries.iter().map(|e| e.bytes).sum::<usize>());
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
        assert_eq!(of("pulley", Shape::Cylinder { radius: 0.04, length: 0.03 }), Design::Pulley(0.005));
        assert_eq!(of("rail", Shape::Box { size: [1.0, 0.02, 0.02] }), Design::Rail);
        assert_eq!(of("carriage", Shape::Box { size: [0.1, 0.1, 0.02] }), Design::Bolted);
        let strip = |width: f64| Shape::Segment { to: [1.0, 0.0, 0.0], width };
        assert_eq!(of("belt", strip(0.02)), Design::Belt);
        assert_eq!(of("rope", strip(0.02)), Design::Line);
        assert_eq!(of("motor-cable", strip(0.009)), Design::Line);
        assert_eq!(of("web", strip(0.3)), Design::Sheet);
        assert_eq!(of("rod", strip(0.02)), Design::Rod);
        assert_eq!(of("frame", strip(0.05)), Design::ProfileBeam);
        // A payload is no profile, however long, and looks like what is made in its size.
        let load = |size| of("payload", Shape::Box { size });
        assert_eq!(load([1.4, 0.04, 0.04]), Design::Load(solid::Load::Crate));
        assert_eq!(load([0.3, 0.2, 0.15]), Design::Load(solid::Load::Carton));
        assert_eq!(load([0.2, 0.15, 0.03]), Design::Load(solid::Load::Pouch));
        assert_eq!(load([0.06, 0.06, 0.04]), Design::Load(solid::Load::Block));
        for id in ["thing", "motor", "gearbox", "rail", "rod"] {
            let one = part(id, strip(0.03));
            assert!(pieces(design(&one, &[]), Vec3::new(0.03, 1.0, 0.03), &one).is_some());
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
        assert_eq!(design(&part("column", Shape::Box { size: [0.2, 0.2, 4.0] }), &[]), Design::Hollow(1));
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
        assert_eq!(design(&mover, &[]), Design::Motor);
        assert_eq!(design(&mover, &[strip("segment", 1.0)]), Design::Bolted);
    }

    /// A rack 0.5 m long under a pinion of module 2 mm has its teeth 2 pi = 6.283 mm apart on its top, Bevy's +y; one no pinion
    /// touches stays a bar. A link of an arm drawn in eight pieces, as one that bends is, is one casting, each piece its
    /// eighth of it, and the next link one of its own.
    #[test]
    fn a_rack_has_its_pinions_teeth_and_a_bent_link_is_one_casting() {
        let rack = part("rack", Shape::Box { size: [0.5, 0.02, 0.02] });
        let wheel =
            |z| Part { pos: [0.1, 0.0, z], ..part("pinion-gear", Shape::Cylinder { radius: 0.03, length: 0.02 }) };
        let on = [rack.clone(), wheel(0.04).pinion(30.0)];
        let pitch = (0.002 * std::f64::consts::PI) as f32;
        assert!(
            matches!(design(&rack, &on), Design::Rack(p, 2) if (p - pitch).abs() < 1e-8),
            "{:?}",
            design(&rack, &on)
        );
        assert_eq!(design(&on[1], &on), Design::Pinion(on[1].pitch));
        assert_eq!(design(&rack, &[rack.clone(), wheel(0.06).pinion(30.0)]), Design::Block);
        let piece = |from: [f64; 3], to: [f64; 3]| Part {
            color: [0.2, 0.22, 0.26],
            pos: from,
            ..part("link", Shape::Segment { to, width: 0.1 })
        };
        let mut arm: Vec<Part> =
            (0..8).map(|k| piece([0.1 * f64::from(k), 0.0, 0.0], [0.1 * f64::from(k + 1), 0.0, 0.0])).collect();
        arm.push(piece([0.8, 0.0, 0.0], [0.8, 0.0, 0.5]));
        assert_eq!(design(&arm[0], &arm), Design::Casting([0.0, 0.125], [false, true]));
        assert_eq!(design(&arm[5], &arm), Design::Casting([0.625, 0.75], [true; 2]));
        assert_eq!(design(&arm[8], &arm), Design::Casting([0.0, 1.0], [true, false]));
        assert!(solid::casting(Vec3::new(0.1, 0.1, 0.1), [0.625, 0.75], [true; 2]).len() == 1, "a cover on a piece");
    }

    /// A motor drawn by `sim_core::draw::motor` with its shaft along +x has its flange, the design's +z, there; round or
    /// square.
    #[test]
    fn a_motor_faces_what_it_drives() {
        let rot = sim_core::draw::facing([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        let square = part("motor", Shape::Box { size: [0.08, 0.13, 0.08] }).facing(rot);
        assert_eq!(design(&square, &[]), Design::Motor);
        assert!((place(&square).rotation * Vec3::Z).distance(Vec3::X) < 1e-6);
        let round = part("motor", Shape::Cylinder { radius: 0.04, length: 0.08 }).facing(rot);
        assert_eq!(design(&round, &[]), Design::RoundMotor);
        assert!((place(&round).rotation * Vec3::Y).distance(Vec3::X) < 1e-6);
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
        // What a machine stands on: a plate is milled, a block that is none is a painted casting.
        let base = |z| finish_of("base", Shape::Box { size: [0.4, 0.4, z] }, [0.62, 0.64, 0.68]);
        assert_eq!((base(0.05).grain, base(0.05).metallic), (Grain::Milled, 1.0));
        assert_eq!((base(0.3).grain, base(0.3).metallic), (Grain::Cast, 0.0));
        let belt = finish_of("belt", Shape::Segment { to: [1.0, 0.0, 0.0], width: 0.02 }, [0.08; 3]);
        assert!(belt.metallic == 0.0 && belt.roughness > 0.7);
        assert_eq!(MEANING.metallic, 0.0);
        let glass = finish_of("sight-glass", bar(), [0.05; 3]);
        assert_eq!(glass.metallic, 0.);
        assert!((0.16 * glass.reflectance.powi(2) - 0.04).abs() < 1e-6);
        assert!(glass.roughness < GROUND.roughness && STEEL.roughness < ANODISED.roughness);
    }

    /// What has a Euro container's footprint, 400 by 600 mm, is drawn as one, in a rack on its two angles; a load of 400 by
    /// 500 mm or half a metre high is none.
    #[test]
    fn a_load_the_size_of_a_container_is_one() {
        let of = |id, size| design(&Part::new(id, Shape::Box { size }, [0.0; 3], [0.5; 3]), &[]);
        assert!(of("payload", [0.4, 0.6, 0.32]) == Design::Tote(false));
        assert!(of("payload", [0.6, 0.4, 0.32]) == Design::Tote(false));
        assert!(of("tote", [0.4, 0.6, 0.405]) == Design::Tote(true));
        for size in [[0.4, 0.5, 0.32], [0.4, 0.6, 0.5]] {
            assert!(!matches!(of("payload", size), Design::Tote(_)), "{size:?}");
        }
    }

    /// Bare aluminium is as bright as its measured reflectance under the oxide, steel darker, and a part the scene gives half
    /// the grey a quarter of it (both are squared: the scene's greys are for the screen). By hand: 0.916 * 0.62 = 0.568.
    #[test]
    fn a_metal_is_as_bright_as_measured() {
        let red = |finish: Finish, grey: f32| finish.tint([grey; 3]).to_linear().red;
        assert!((red(ANODISED, 0.7) - 0.568).abs() < 1e-3 && (red(ANODISED, 0.31) - 0.142).abs() < 1e-3);
        assert!((red(STEEL, 0.7) - 0.53).abs() < 1e-3);
        assert_eq!(PAINT.tint([0.9, 0.45, 0.1]), Color::srgb(0.9, 0.45, 0.1));
    }

    /// A texture holds every smaller size of itself: 256 x 256 down to 1 x 1 is (4^9 - 1) / 3 = 87381 pixels of 4 bytes.
    #[test]
    fn a_texture_brings_its_smaller_sizes() {
        let image = teeth();
        assert_eq!(image.texture_descriptor.mip_level_count, 9);
        assert_eq!(image.data.unwrap().len(), 4 * 87381);
    }
}
