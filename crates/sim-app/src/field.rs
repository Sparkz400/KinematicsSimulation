//! What the model knows of a part's inside, as colour over it: the stress along a member and over its section, a motor's
//! warmth from the winding to the housing. Only that: a part the model has one number for is drawn in one colour, and one it
//! has none for in grey.
//!
//! The colour is looked up where it is drawn, from the value at each corner of the mesh, so that the scale is the same between
//! them; as the machine moves only those values change.

use crate::*;
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageSampler, ImageSamplerDescriptor};
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use sim_core::scene::Stress;
use std::f32::consts::{FRAC_PI_2, FRAC_PI_4};

/// What the parts are coloured by.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Field {
    #[default]
    Off,
    /// The equivalent stress in members and links whose inner forces are worked out (`Part::stress`).
    Stress,
    /// The rise above the surroundings (`Part::warmth`).
    Temperature,
    /// The same, where the analysed cycle settles it (`Model::settle` puts it into the scene).
    Settled,
}

impl Field {
    pub const ALL: [Self; 4] = [Self::Off, Self::Stress, Self::Temperature, Self::Settled];

    /// Its name in the settings file; its label is the translation key `ui-view-field-<id>`.
    pub fn id(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Stress => "stress",
            Self::Temperature => "temperature",
            Self::Settled => "settled",
        }
    }

    pub fn from_id(id: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|f| f.id() == id)
    }

    /// The highest value on a part, Pa or K; `None` where the model has none for it.
    pub fn peak(self, part: &Part) -> Option<f32> {
        match self {
            Self::Off => None,
            Self::Stress => {
                let stress = part.stress.as_deref()?;
                let at =
                    |xi: f64| rim(stress.round).into_iter().map(move |(p, _)| stress.at(xi, p.x as f64, p.y as f64));
                Some(at(0.0).chain(at(1.0)).fold(0.0, f64::max) as f32)
            }
            Self::Temperature | Self::Settled => part.warmth.map(|[inside, outside]| inside.max(outside)),
        }
    }

    /// Whether the model has a value for a part.
    pub fn known(self, part: &Part) -> bool {
        match self {
            Self::Off => false,
            Self::Stress => part.stress.is_some(),
            Self::Temperature | Self::Settled => part.warmth.is_some(),
        }
    }

    /// Whether a part has more than one value, and so a mesh of its own in this view.
    pub fn varies(self, part: &Part) -> bool {
        match self {
            Self::Off => false,
            Self::Stress => part.stress.is_some(),
            Self::Temperature | Self::Settled => {
                part.warmth.is_some_and(|[inside, outside]| inside != outside) && motor_size(part).is_some()
            }
        }
    }

    /// The one colour of a part that does not vary: its value's, or grey.
    pub fn flat(self, part: &Part, top: f32) -> Option<Color> {
        (self != Self::Off).then(|| {
            let [r, g, b] = self.peak(part).map_or(UNKNOWN, |v| field_color((v / top).min(1.0)));
            Color::srgb(r, g, b)
        })
    }

    /// The top of the scale for `parts`, where it went up to `last` so far: 1, 2 or 5 times a power of ten, never less than
    /// 1 MPa or 10 K, and not lowered while the view stays, so that a colour means the same all along.
    pub fn top(self, parts: &[Part], last: f32) -> f32 {
        let least = if self == Self::Stress { 1e6 } else { 10.0 };
        let highest = parts.iter().filter_map(|p| self.peak(p)).fold(last.max(least), f32::max);
        let decade = 10f32.powf(highest.log10().floor());
        let step = [1.0, 2.0, 5.0].into_iter().find(|s| s * decade >= highest * 0.9999);
        step.unwrap_or(10.0) * decade
    }
}

/// Monotone in every sRGB primary. The three channels never decrease,
/// so losing a hue cue cannot reverse the lightness order. The very
/// same function fills the material lookup texture, flat parts and key.
pub fn field_color(value: f32) -> [f32; 3] {
    if !value.is_finite() {
        return UNKNOWN;
    }
    const STOPS: [[f32; 3]; 5] =
        [[10., 23., 70.], [15., 86., 127.], [27., 153., 151.], [158., 202., 151.], [255., 242., 151.]];
    let at = value.clamp(0., 1.) * 4.;
    let i = (at as usize).min(3);
    std::array::from_fn(|k| (STOPS[i][k] + (at - i as f32) * (STOPS[i + 1][k] - STOPS[i][k])) / 255.)
}

/// The colour of a part the model has no value for.
const UNKNOWN: [f32; 3] = [0.62, 0.62, 0.62];
/// The scale as a picture: so many colours, then grey ones.
const COLOURS: usize = 254;
const GREY: f32 = f32::NAN;

/// Where on that picture a share of the scale is.
fn spot(share: f32) -> [f32; 2] {
    let at = if share.is_nan() { 255.5 } else { 0.5 + share.clamp(0.0, 1.0) * (COLOURS - 1) as f32 };
    [at / 256.0, 0.5]
}

/// The one material of all that varies.
pub fn material(images: &mut Assets<Image>) -> StandardMaterial {
    let pixel = |i: usize| if i < COLOURS { field_color(i as f32 / (COLOURS - 1) as f32) } else { UNKNOWN };
    let data = (0..256).map(pixel).flat_map(|[r, g, b]| [r, g, b, 1.0].map(|c| (c * 255.0).round() as u8)).collect();
    let size = Extent3d { width: 256, height: 1, depth_or_array_layers: 1 };
    let format = TextureFormat::Rgba8UnormSrgb;
    let mut scale = Image::new(size, TextureDimension::D2, data, format, RenderAssetUsages::default());
    scale.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor::linear());
    let look::Finish { metallic, roughness: perceptual_roughness, reflectance, .. } = look::MEANING;
    let base_color_texture = Some(images.add(scale));
    StandardMaterial { base_color_texture, metallic, perceptual_roughness, reflectance, ..default() }
}

/// Corners with their normals and their value as a share of the scale, along x: the member's length, the motor's shaft.
#[derive(Default)]
struct Body {
    at: Vec<Vec3>,
    normal: Vec<Vec3>,
    share: Vec<f32>,
    index: Vec<u32>,
}

impl Body {
    fn corner(&mut self, at: Vec3, normal: Vec3, share: f32) -> u32 {
        self.at.push(at);
        self.normal.push(normal);
        self.share.push(share);
        self.at.len() as u32 - 1
    }
    /// Four corners in order, counter-clockwise seen from outside.
    fn quad(&mut self, at: [Vec3; 4], normal: [Vec3; 4], share: [f32; 4]) {
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| self.corner(at[i], normal[i], share[i]));
        self.index.extend([a, b, c, a, c, d]);
    }
}

/// A way across the length.
fn across(way: Vec2) -> Vec3 {
    Vec3::new(0.0, way.x, way.y)
}

/// The outline of a section, -1 to 1 along its y and z, counter-clockwise, with the way out: a side's ends stand twice.
fn rim(round: bool) -> Vec<(Vec2, Vec2)> {
    if round {
        return (0..=32).map(|k| Vec2::from_angle(k as f32 * FRAC_PI_4 / 4.0)).map(|p| (p, p)).collect();
    }
    let sides = [Vec2::X, Vec2::Y, Vec2::NEG_X, Vec2::NEG_Y];
    sides.into_iter().flat_map(|n| (0..=8).map(move |k| (n + n.perp() * (k as f32 / 4.0 - 1.0), n))).collect()
}

/// A member under `stress`, `length` long: its colour is that of the equivalent stress at each point of its surface.
fn member(stress: &Stress, length: f32, top: f32) -> Body {
    const ALONG: usize = 4;
    let half = Vec3::new(length, stress.size[0] as f32, stress.size[1] as f32) / 2.0;
    let share = |xi: f64, p: Vec2| stress.at(xi, p.x as f64, p.y as f64) as f32 / top;
    let (mut body, rim) = (Body::default(), rim(stress.round));
    let round = rim.len() as u32;
    for i in 0..=ALONG {
        let xi = i as f32 / ALONG as f32;
        for (p, n) in &rim {
            let at = half * Vec3::new(2.0 * xi - 1.0, p.x, p.y);
            body.corner(at, across(*n), share(xi as f64, *p));
        }
    }
    let next: Vec<u32> = (0..round - 1).filter(|&j| rim[j as usize].0 != rim[j as usize + 1].0).collect();
    for i in 0..ALONG as u32 {
        for j in &next {
            let [a, b, c, d] = [i * round + j, i * round + j + 1, (i + 1) * round + j + 1, (i + 1) * round + j];
            body.index.extend([a, b, c, a, c, d]);
        }
    }
    for (xi, way) in [(0.0, Vec3::NEG_X), (1.0, Vec3::X)] {
        let middle = body.corner(half * way, way, share(xi, Vec2::ZERO));
        for (p, _) in &rim {
            body.corner(half * Vec3::new(way.x, p.x, p.y), way, share(xi, *p));
        }
        for j in &next {
            let [a, b] = if way.x > 0.0 { [1, 2] } else { [2, 1] }.map(|k| middle + j + k);
            body.index.extend([middle, a, b]);
        }
    }
    body
}

/// A motor's length, width and height, and whether it is round; `None` for what is none.
fn motor_size(part: &Part) -> Option<(Vec3, bool)> {
    match part.shape {
        Shape::Box { size: [x, y, z] } if part.id == sim_core::scene::MOTOR_PART => {
            Some((Vec3::new(y as f32, z as f32, x as f32).abs(), false))
        }
        Shape::Cylinder { radius, length } if part.id == sim_core::scene::MOTOR_PART => {
            Some((Vec3::new(length as f32, 2.0 * radius as f32, 2.0 * radius as f32), true))
        }
        _ => None,
    }
}

/// The rotor's surface, and between which radii the warmth falls from the winding's to the housing's, as shares of the
/// motor's: across the slots' insulation, where the drop is. What lies out from there (the stator's iron, the housing) the
/// model has at one temperature, and so the winding.
const ROTOR: f32 = 0.35;
const SLOTS: [f32; 2] = [0.55, 0.72];

/// A motor with the quarter `open` (0 to 3, from its y towards its z) cut out of it, warm by `inside` in the winding and
/// `outside` in stator and housing, both as shares of the scale. The rotor, whose warmth is not worked out, is grey.
fn motor(size: Vec3, round: bool, [inside, outside]: [f32; 2], open: usize) -> Body {
    let mut body = Body::default();
    let half = size / 2.0;
    let at = |x: f32, angle: f32, share: f32| {
        let way = Vec2::from_angle(angle);
        let out = if round { way } else { way / way.abs().max_element() } * share;
        half * Vec3::new(x, out.x, out.y)
    };
    // The rotor is round in a square motor too.
    let core = |x: f32, angle: f32| {
        let way = Vec2::from_angle(angle) * ROTOR * half.y.min(half.z);
        Vec3::new(half.x * x, way.x, way.y)
    };
    let from = open as f32 * FRAC_PI_2;
    // 32 steps are a turn, the first 8 of them the quarter taken out.
    let steps = |first: usize, count: usize| {
        (first..first + count).map(move |k| [k, k + 1].map(|k| from + k as f32 * FRAC_PI_4 / 4.0))
    };
    for [a, b] in steps(8, 24) {
        let normal = |angle: f32| {
            if round {
                return across(Vec2::from_angle(angle));
            }
            let way = Vec2::from_angle((a + b) / 2.0);
            if way.x.abs() > way.y.abs() { Vec3::Y * way.x.signum() } else { Vec3::Z * way.y.signum() }
        };
        let ring = [at(-1.0, a, 1.0), at(-1.0, b, 1.0), at(1.0, b, 1.0), at(1.0, a, 1.0)];
        body.quad(ring, [normal(a), normal(b), normal(b), normal(a)], [outside; 4]);
        body.quad([core(1.0, a), at(1.0, a, 1.0), at(1.0, b, 1.0), core(1.0, b)], [Vec3::X; 4], [outside; 4]);
        body.quad([core(-1.0, b), at(-1.0, b, 1.0), at(-1.0, a, 1.0), core(-1.0, a)], [Vec3::NEG_X; 4], [outside; 4]);
    }
    for [a, b] in steps(0, 8) {
        let normal = [a, b, b, a].map(|angle| across(Vec2::from_angle(angle)));
        body.quad([core(-1.0, a), core(-1.0, b), core(1.0, b), core(1.0, a)], normal, [GREY; 4]);
        for (x, way) in [(1.0, Vec3::X), (-1.0, Vec3::NEG_X)] {
            let [p, q] = if x > 0.0 { [a, b] } else { [b, a] };
            body.quad([Vec3::X * half.x * x, core(x, p), core(x, q), Vec3::X * half.x * x], [way; 4], [GREY; 4]);
        }
    }
    // The two faces of the cut, looking into the quarter taken out.
    let radii = [ROTOR, SLOTS[0], SLOTS[1], 1.0];
    let shares = [inside, inside, outside, outside];
    for (angle, turn) in [(from, FRAC_PI_2), (from + FRAC_PI_2, -FRAC_PI_2)] {
        let look = Vec2::from_angle(angle + turn);
        let out = |x: f32, k: usize| if k == 0 { core(x, angle) } else { at(x, angle, radii[k]) };
        for k in 0..3 {
            let mut corners = [out(-1.0, k), out(-1.0, k + 1), out(1.0, k + 1), out(1.0, k)];
            let mut share = [shares[k], shares[k + 1], shares[k + 1], shares[k]];
            if turn > 0.0 {
                corners.reverse();
                share.reverse();
            }
            body.quad(corners, [across(look); 4], share);
        }
    }
    body
}

/// A part that varies: its mesh in its own axes, and where it stands.
fn body(field: Field, part: &Part, top: f32, eye: Vec3) -> Option<(Body, Transform)> {
    let [x, y, z] = sim_core::draw::columns(&part.rot);
    let (body, middle, axes) = match (field, &part.shape) {
        (Field::Stress, Shape::Segment { to, .. }) => {
            let (axes, length) = part.strip(*to);
            let middle = (to_bevy(part.pos) + to_bevy(*to)) / 2.0;
            (member(part.stress.as_deref()?, length as f32, top), middle, axes)
        }
        (Field::Stress, Shape::Box { size }) => {
            (member(part.stress.as_deref()?, size[0].abs() as f32, top), to_bevy(part.pos), [x, y, z])
        }
        (Field::Temperature | Field::Settled, _) => {
            let ((size, round), warmth) = (motor_size(part)?, part.warmth?);
            // Open towards the viewer.
            let (middle, axes) = (to_bevy(part.pos), [y, z, x]);
            let to = [1, 2].map(|k| to_bevy(axes[k]).dot(eye - middle));
            let open = match to.map(|v| v >= 0.0) {
                [true, true] => 0,
                [false, true] => 1,
                [false, false] => 2,
                [true, false] => 3,
            };
            (motor(size, round, warmth.map(|w| w / top), open), middle, axes)
        }
        _ => return None,
    };
    let turn = Quat::from_mat3(&Mat3::from_cols_array_2d(&axes.map(|a| to_bevy(a).into())));
    Some((body, Transform::from_translation(middle).with_rotation(turn)))
}

/// Draws a part that varies: its place, and its mesh made new, or only its values where the mesh has the same corners.
pub fn draw(
    field: Field,
    part: &Part,
    top: f32,
    eye: Vec3,
    mesh: Option<&mut Mesh>,
) -> Option<(Transform, Option<Mesh>)> {
    let (body, place) = body(field, part, top, eye)?;
    let at: Vec<[f32; 3]> = body.at.iter().map(|p| p.to_array()).collect();
    let uv: Vec<[f32; 2]> = body.share.iter().map(|s| spot(*s)).collect();
    if let Some(mesh) = mesh
        && let Some(VertexAttributeValues::Float32x3(old)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        && *old == at
    {
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv);
        return Some((place, None));
    }
    let normal: Vec<[f32; 3]> = body.normal.iter().map(|n| n.to_array()).collect();
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, at)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normal)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uv)
        .with_inserted_indices(Indices::U32(body.index));
    Some((place, Some(mesh)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every face is seen from outside: its corners run round the way out its normals say.
    fn faces_out(body: &Body) {
        for t in body.index.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| body.at[i as usize]);
            let way = (b - a).cross(c - a);
            assert!(way.length() < 1e-12 || way.dot(body.normal[t[0] as usize]) > 0.0, "{a} {b} {c}");
        }
    }

    /// A member of 40 x 80 mm, 1 m long, bent up by 50 MPa at one end and nothing at the other, on a scale to 100 MPa: half
    /// the scale at its lower and upper edges there, none along its middle line, a quarter halfway.
    #[test]
    fn a_bent_member_is_coloured_at_its_edges_and_not_in_its_middle() {
        for round in [false, true] {
            let stress = Stress { size: [0.04, 0.08], round, ends: [[0.0, 0.0, 5e7, 0.0], [0.0; 4]] };
            let body = member(&stress, 1.0, 1e8);
            faces_out(&body);
            for (at, share) in body.at.iter().zip(&body.share) {
                let hand = 0.5 * (0.5 - at.x) * (at.z.abs() / 0.04);
                assert!((share - hand).abs() < 1e-5, "{share} at {at}, by hand {hand}");
            }
            let size = body.at.iter().fold(Vec3::ZERO, |m, p| m.max(p.abs()));
            assert!((size - Vec3::new(0.5, 0.02, 0.04)).length() < 1e-6, "{size}");
        }
    }

    /// A motor whose winding is 80 K and whose housing 60 K warm, on a scale to 100 K: all its outside at 0.6, 0.8 only
    /// within the slots, the rotor grey, and nothing in the quarter cut out but the rotor.
    #[test]
    fn a_cut_motor_is_warm_inside_and_as_its_housing_outside() {
        for (round, open) in [(false, 0), (true, 1), (false, 2), (true, 3)] {
            let body = motor(Vec3::new(0.2, 0.1, 0.1), round, [0.8, 0.6], open);
            faces_out(&body);
            let quarter = Vec2::from_angle(open as f32 * FRAC_PI_2 + FRAC_PI_4);
            for (at, share) in body.at.iter().zip(&body.share) {
                let across = at.yz();
                let out = if round { across.length() } else { across.abs().max_element() } / 0.05;
                match share {
                    s if s.is_nan() => assert!(out < ROTOR + 1e-4, "{at}"),
                    s if *s > 0.7 => assert!(*s == 0.8 && out < SLOTS[0] + 1e-4, "{at}"),
                    s => assert!(*s == 0.6 && (out > SLOTS[1] - 1e-4 || at.x.abs() > 0.0999), "{at}"),
                }
                let inside = across.normalize_or_zero().dot(quarter) > std::f32::consts::FRAC_1_SQRT_2 + 1e-3;
                assert!(!inside || share.is_nan(), "{at}");
            }
            assert!(body.share.contains(&0.8));
        }
    }

    /// For an ordered scale the brighter sample must always mean more.
    /// Check the quantised texture, including crude channel omission tests.
    #[test]
    fn field_colours_keep_their_order_in_greyscale() {
        let decode = |v: f32| {
            let v = (v * 255.0).round() / 255.0;
            if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
        };
        for weights in [[0.2126, 0.7152, 0.0722], [0., 0.9, 0.1], [0.8, 0., 0.2], [0.23, 0.77, 0.]] {
            let light = |i: usize| {
                let rgb = field_color(i as f32 / (COLOURS - 1) as f32).map(decode);
                rgb.iter().zip(weights).map(|(x, w)| x * w).sum::<f32>()
            };
            for i in 1..COLOURS {
                assert!(light(i) >= light(i - 1), "{i} {weights:?}");
            }
            for i in 10..COLOURS {
                assert!(light(i) > light(i - 10));
            }
        }
    }

    /// The scale's top: 1, 2 or 5 times a power of ten over the highest, not lower again, 1 MPa at least.
    #[test]
    fn the_scale_goes_up_in_round_steps_and_stays() {
        let bent = |pa: f64| {
            let stress = Stress { size: [0.1; 2], round: false, ends: [[pa, 0.0, 0.0, 0.0]; 2] };
            let shape = Shape::Box { size: [1.0, 0.1, 0.1] };
            [Part::new("beam", shape, [0.0; 3], [0.5; 3]).stressed(Some(stress))]
        };
        let top = |pa: f64, last: f32| Field::Stress.top(&bent(pa), last);
        assert_eq!([top(3e5, 0.0), top(1.2e7, 0.0), top(4.9e7, 0.0), top(5.1e7, 0.0)], [1e6, 2e7, 5e7, 1e8]);
        assert_eq!(top(3e5, 5e7), 5e7);
        assert_eq!(Field::Temperature.flat(&bent(1.0)[0], 10.0), Some(Color::srgb(0.62, 0.62, 0.62)));
    }
}
