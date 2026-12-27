//! Ray-traced pictures: light followed from the eye back to the lamps, on the processor alone. It takes the same triangles,
//! materials, lamps and room as the 3D view and works out what that only comes near to: shade in every corner, soft
//! shadows, parts mirrored in parts. Every pixel is the mean of many paths (Kajiya's path tracing), each with its own place
//! in the pixel, spread evenly (Sobol numbers, scrambled per pixel as Owen does). The lamps and the room's bright places are
//! aimed at, the mirrored directions followed, and what both find is weighed (Veach's power heuristic).

use crate::bvh::{Bvh, Hit};
use crate::film::{from_linear, in_bands};
use crate::model::Message;
use bevy::math::{Affine2, Mat4, Vec2, Vec3, Vec3Swizzles, Vec4, Vec4Swizzles};
use sim_components::analysis::{Progress, threads};
use std::f32::consts::{FRAC_1_PI, PI, TAU};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

/// Reflections followed at most. Past these a grey part gives back less than a thousandth.
const BOUNCES: u32 = 8;
/// Light that comes over a reflection counts up to this much, 1 being white on the screen: a glint of a glint, met by one
/// path in thousands, would leave a white dot.
const GLINT: f32 = 12.0;
/// Paths per pixel between two looks at whether to stop.
const PASS: u32 = 4;

/// A texture: 8 bits each of red, green, blue and alpha, repeated without end.
pub struct Picture {
    pub size: [usize; 2],
    pub texels: Vec<[u8; 4]>,
    /// Its colours are on the screen's scale, not light's.
    pub srgb: bool,
}

impl Picture {
    fn at(&self, uv: Vec2) -> Vec4 {
        let [w, h] = self.size;
        let p = (uv - uv.floor()) * Vec2::new(w as f32, h as f32) - 0.5;
        let (low, f) = (p.floor(), p - p.floor());
        let texel = |dx: i32, dy: i32| {
            let x = (low.x as i32 + dx).rem_euclid(w as i32) as usize;
            let y = (low.y as i32 + dy).rem_euclid(h as i32) as usize;
            let [r, g, b, a] = self.texels[y * w + x];
            let light = |c: u8| if self.srgb { LIGHT[c as usize] } else { f32::from(c) / 255.0 };
            Vec4::new(light(r), light(g), light(b), f32::from(a) / 255.0)
        };
        texel(0, 0).lerp(texel(1, 0), f.x).lerp(texel(0, 1).lerp(texel(1, 1), f.x), f.y)
    }
}

/// The light of the screen's 256 steps.
static LIGHT: std::sync::LazyLock<[f32; 256]> =
    std::sync::LazyLock::new(|| std::array::from_fn(|c| crate::film::to_linear(c as f32 / 255.0)));

/// How a surface covers what is behind it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cover {
    Whole,
    /// Where its alpha is above this.
    Holes(f32),
    /// By its alpha.
    Glass,
}

/// What a surface does with light; the values of Bevy's `StandardMaterial`.
#[derive(Clone, Debug)]
pub struct Surface {
    pub color: Vec4,
    pub metallic: f32,
    pub roughness: f32,
    pub reflectance: f32,
    pub glow: Vec3,
    /// It shows its colour whatever the light.
    pub unlit: bool,
    pub cover: Cover,
    /// Its backs are drawn as well where it is seen through.
    pub two_sided: bool,
    /// Pictures by their number: colour, normals, metallic (blue) and roughness (green), glow.
    pub color_map: Option<usize>,
    pub normal_map: Option<usize>,
    pub metal_map: Option<usize>,
    pub glow_map: Option<usize>,
    pub uv: Affine2,
    /// The section: the side of a plane that is taken away (its normal, and how far out it is), as `cut.wesl` has it.
    pub cut: Option<Vec4>,
    /// It is a face of the section, with lines so far apart, m.
    pub hatch: Option<(Vec4, f32)>,
    /// The floor: it fades into this colour, from so far round this place (x and z) and wholly so far out.
    pub fade: Option<(Vec2, [f32; 2], Vec3)>,
}

impl Default for Surface {
    fn default() -> Self {
        Self {
            color: Vec4::ONE,
            metallic: 0.0,
            roughness: 0.5,
            reflectance: 0.5,
            glow: Vec3::ZERO,
            unlit: false,
            cover: Cover::Whole,
            two_sided: false,
            color_map: None,
            normal_map: None,
            metal_map: None,
            glow_map: None,
            uv: Affine2::IDENTITY,
            cut: None,
            hatch: None,
            fade: None,
        }
    }
}

/// A triangle's looks: at each corner the normal, the place in the textures, and the tangent they run along.
#[derive(Clone, Copy, Debug)]
pub struct Face {
    pub normals: [Vec3; 3],
    pub uv: [Vec2; 3],
    pub tangents: [Vec4; 3],
    /// The corners' own colours, times the surface's.
    pub colors: [Vec4; 3],
    pub surface: u32,
}

/// A lamp far away: which way to it, how wide it is (the tangent of half the angle) and what it gives a surface that faces
/// it, 1 being what makes a white one white on the screen, times π.
#[derive(Clone, Copy, Debug)]
pub struct Lamp {
    pub towards: Vec3,
    pub spread: f32,
    pub light: Vec3,
}

impl Lamp {
    /// How much of the sky it takes up.
    fn angle(&self) -> f32 {
        TAU * (1.0 - self.edge())
    }

    fn edge(&self) -> f32 {
        1.0 / (1.0 + self.spread * self.spread).sqrt()
    }

    /// Its light per solid angle.
    fn bright(&self) -> Vec3 {
        self.light / self.angle()
    }
}

/// Light from all round, as the faces of a cube in the order the graphics card has them: +x, -x, +y, -y, +z, -z.
pub struct Room {
    size: usize,
    texels: Vec<Vec3>,
    /// How much of the light, seen so, comes from the texels up to each; and all of it.
    sums: Vec<f32>,
    all: f32,
}

impl Room {
    pub fn new(size: usize, texels: Vec<Vec3>) -> Self {
        assert_eq!(texels.len(), 6 * size * size);
        let mut all = 0.0f64;
        // A little everywhere: a direction that is never tried must be one no light comes from.
        let floor = texels.iter().map(|t| t.element_sum()).sum::<f32>() / texels.len() as f32 * 0.05;
        let sums: Vec<f64> = (0..texels.len())
            .map(|i| {
                all += f64::from((texels[i].element_sum() + floor) * texel_angle(size, i));
                all
            })
            .collect();
        let sums = sums.into_iter().map(|s| if all > 0.0 { (s / all) as f32 } else { 0.0 }).collect();
        Self { size, texels, sums, all: all as f32 }
    }

    fn texel_of(&self, d: Vec3) -> (usize, Vec2) {
        let a = d.abs();
        let (face, u, v, m) = if a.x >= a.y && a.x >= a.z {
            if d.x > 0.0 { (0, -d.z, -d.y, a.x) } else { (1, d.z, -d.y, a.x) }
        } else if a.y >= a.z {
            if d.y > 0.0 { (2, d.x, d.z, a.y) } else { (3, d.x, -d.z, a.y) }
        } else if d.z > 0.0 {
            (4, d.x, -d.y, a.z)
        } else {
            (5, -d.x, -d.y, a.z)
        };
        (face, (Vec2::new(u, v) / m * 0.5 + 0.5) * self.size as f32)
    }

    /// What comes from this direction.
    pub fn seen(&self, d: Vec3) -> Vec3 {
        let (face, at) = self.texel_of(d);
        let most = self.size as f32 - 1.0;
        let p = (at - 0.5).clamp(Vec2::ZERO, Vec2::splat(most));
        let (x, y) = (p.x as usize, p.y as usize);
        let (x1, y1) = ((x + 1).min(self.size - 1), (y + 1).min(self.size - 1));
        let texel = |x: usize, y: usize| self.texels[(face * self.size + y) * self.size + x];
        let f = p.fract();
        texel(x, y).lerp(texel(x1, y), f.x).lerp(texel(x, y1).lerp(texel(x1, y1), f.x), f.y)
    }

    /// How likely `aim` picks this direction, per solid angle.
    fn chance(&self, d: Vec3) -> f32 {
        if self.all <= 0.0 {
            return 0.0;
        }
        let (face, at) = self.texel_of(d);
        let place = |v: f32| (v as usize).min(self.size - 1);
        let i = (face * self.size + place(at.y)) * self.size + place(at.x);
        // Even over the texel's square, which is not even over the angles.
        let p = at / self.size as f32 * 2.0 - 1.0;
        let per_angle = (self.size * self.size) as f32 / 4.0 * (1.0 + p.length_squared()).powf(1.5);
        (self.sums[i] - if i == 0 { 0.0 } else { self.sums[i - 1] }) * per_angle
    }

    /// A direction, the more likely the more light comes from it.
    fn aim(&self, u: Vec2) -> Vec3 {
        let i = self.sums.partition_point(|s| *s <= u.x).min(self.texels.len() - 1);
        let below = if i == 0 { 0.0 } else { self.sums[i - 1] };
        // What is left of the number once it has picked the texel says where in it.
        let rest = ((u.x - below) / (self.sums[i] - below).max(f32::MIN_POSITIVE)).clamp(0.0, 1.0);
        texel_way(self.size, i, Vec2::new(rest, u.y))
    }
}

fn texel_way(size: usize, i: usize, within: Vec2) -> Vec3 {
    let (x, y) = (i % size, i / size % size);
    let (u, v) = ((x as f32 + within.x) / size as f32 * 2.0 - 1.0, (y as f32 + within.y) / size as f32 * 2.0 - 1.0);
    let way = match i / (size * size) {
        0 => Vec3::new(1.0, -v, -u),
        1 => Vec3::new(-1.0, -v, u),
        2 => Vec3::new(u, 1.0, v),
        3 => Vec3::new(u, -1.0, -v),
        4 => Vec3::new(u, -v, 1.0),
        _ => Vec3::new(-u, -v, -1.0),
    };
    way.normalize()
}

/// The solid angle of a texel of the cube.
fn texel_angle(size: usize, i: usize) -> f32 {
    let at = |k: usize| (k as f32 + 0.5) / size as f32 * 2.0 - 1.0;
    let (u, v) = (at(i % size), at(i / size % size));
    4.0 / (size * size) as f32 / (1.0 + u * u + v * v).powf(1.5)
}

/// All that is in the picture.
pub struct World {
    pub bodies: Bvh,
    pub faces: Vec<Face>,
    pub surfaces: Vec<Surface>,
    pub pictures: Vec<Picture>,
    pub lamps: Vec<Lamp>,
    /// What lights the parts; and what is seen behind them, `None` for nothing (the picture is transparent there).
    pub room: Room,
    pub backdrop: Option<Room>,
}

/// The radius of an exported picture's lens for the distance it is set on: a part half as far again is a disc of
/// 0.01 (1 - 1 / 1.5) = 0.0033 of its distance, some 9 pixels of a picture 2160 high.
pub const LENS: f32 = 0.01;

/// From where: what turns a place of the picture into one of the world, and the eye's own place, `None` for a view
/// without perspective.
#[derive(Clone, Copy, Debug)]
pub struct Eye {
    pub world_from_clip: Mat4,
    pub at: Option<Vec3>,
    /// How far away it is sharp, where it sees through a lens as wide as the exported picture's (`LENS`).
    pub lens: Option<f32>,
}

impl Eye {
    /// The ray through a place of the picture, `u` of 0 to 1 twice where on the lens it begins.
    fn through(&self, x: f32, y: f32, u: impl FnOnce() -> Vec2) -> (Vec3, Vec3) {
        let (from, way) = self.ray(x, y);
        let (Some(focus), Some(_)) = (self.lens, self.at) else { return (from, way) };
        let ahead = self.ray(0.0, 0.0).1;
        let (across, up) = ahead.any_orthonormal_pair();
        let u = u();
        let at = Vec2::from_angle(std::f32::consts::TAU * u.x) * u.y.sqrt() * LENS * focus;
        let begin = from + across * at.x + up * at.y;
        (begin, (from + way * (focus / way.dot(ahead)) - begin).normalize())
    }

    /// The ray through a place of the picture, both -1 to 1, up and to the right.
    fn ray(&self, x: f32, y: f32) -> (Vec3, Vec3) {
        // The nearer plane is at 1, as Bevy has its depths, and the farther may be at infinity.
        let near = self.world_from_clip.project_point3(Vec3::new(x, y, 1.0));
        match self.at {
            Some(at) => (at, (near - at).normalize()),
            None => (near, (self.world_from_clip.project_point3(Vec3::new(x, y, 0.5)) - near).normalize()),
        }
    }
}

/// Numbers from 0 to 1 for one path: evenly spread over the paths of a pixel in every pair of them, and looking random from
/// pixel to pixel (Burley, Practical Hash-based Owen Scrambling, 2020).
struct Numbers {
    pixel: u32,
    path: u32,
    pair: u32,
}

fn mix(mut h: u32) -> u32 {
    h = (h ^ (h >> 16)).wrapping_mul(0x7feb_352d);
    h = (h ^ (h >> 15)).wrapping_mul(0x846c_a68b);
    h ^ (h >> 16)
}

/// Owen's scrambling of a number's bits, from the first on.
fn scramble(v: u32, seed: u32) -> u32 {
    let mut v = v.reverse_bits();
    v ^= v.wrapping_mul(0x3d20_adea);
    v = v.wrapping_add(seed);
    v = v.wrapping_mul((seed >> 16) | 1);
    v ^= v.wrapping_mul(0x0552_6c56);
    v ^= v.wrapping_mul(0x53a2_2864);
    v.reverse_bits()
}

impl Numbers {
    fn two(&mut self) -> Vec2 {
        self.pair += 1;
        let seed = mix(self.pixel ^ mix(self.pair));
        // The path's place in the row, shuffled anew for each pair.
        let i = scramble(self.path, seed);
        let (x, mut y, mut step, mut n) = (i.reverse_bits(), 0u32, 1u32 << 31, i);
        while n > 0 {
            if n & 1 == 1 {
                y ^= step;
            }
            step ^= step >> 1;
            n >>= 1;
        }
        let one = |v: u32| ((v >> 8) as f32 + 0.5) / (1 << 24) as f32;
        Vec2::new(one(scramble(x, mix(seed ^ 0x5bd1_e995))), one(scramble(y, mix(seed ^ 0x9e37_79b9))))
    }
}

/// The surface at a place, as the light meets it there.
struct Spot {
    /// Of the light that goes in and comes out again anywhere.
    diffuse: Vec3,
    /// Mirrored looking straight on it, and how rough (the square of what a material calls so).
    mirror: Vec3,
    alpha: f32,
    normal: Vec3,
    /// The share of the light from the viewer's side that the surface mirrors, in all directions together, and what light
    /// that bounces about in the roughness adds (Turquin, 2019).
    mirror_share: Vec3,
    again: Vec3,
}

/// Steps of roughness and of facing in `SHARES`.
const STEPS: usize = 32;

/// What `shares` looks up: per roughness (from 0 to 1) and facing the two sums over all directions, each from 256 of them.
static SHARES: std::sync::LazyLock<Vec<Vec2>> = std::sync::LazyLock::new(|| {
    let sums = (0..STEPS * STEPS).map(|i| {
        let step = |k: usize| k as f32 / (STEPS - 1) as f32;
        let (alpha, facing) = (step(i / STEPS).max(0.089).powi(2), step(i % STEPS).max(1e-3));
        let view = Vec3::new((1.0 - facing * facing).sqrt(), 0.0, facing);
        let mut sum = Vec2::ZERO;
        for path in 0..256 {
            let half = half_way(alpha, view, Numbers { pixel: 1, path, pair: 0 }.two());
            let vh = view.dot(half);
            let nl = 2.0 * vh * half.z - facing;
            if nl > 0.0 {
                let hidden = 4.0 * facing * nl * shade(alpha, nl, facing) / seen_from(alpha, facing);
                let grazing = (1.0 - vh).clamp(0.0, 1.0).powi(5);
                sum += Vec2::new(1.0 - grazing, grazing) * hidden / 256.0;
            }
        }
        sum
    });
    sums.collect()
});

/// How much a surface that mirrors all mirrors in all directions together, and how much of that comes of grazing (Karis'
/// split of it).
fn shares(roughness: f32, facing: f32) -> (f32, f32) {
    let p = Vec2::new(facing, roughness).clamp(Vec2::ZERO, Vec2::ONE) * (STEPS - 1) as f32;
    let (x, y, f) = (p.x as usize, p.y as usize, p.fract());
    let at = |dx: usize, dy: usize| SHARES[(y + dy).min(STEPS - 1) * STEPS + (x + dx).min(STEPS - 1)];
    at(0, 0).lerp(at(1, 0), f.x).lerp(at(0, 1).lerp(at(1, 1), f.x), f.y).into()
}

/// The share of GGX's normals that is seen both from the lamp and from the viewer, over four times both cosines.
fn shade(alpha: f32, nl: f32, nv: f32) -> f32 {
    let a2 = alpha * alpha;
    0.5 / (nl * (nv * nv * (1.0 - a2) + a2).sqrt() + nv * (nl * nl * (1.0 - a2) + a2).sqrt())
}

/// GGX's normals: how many point along the half way.
fn normals_there(alpha: f32, nh: f32) -> f32 {
    let a2 = alpha * alpha;
    let d = nh * nh * (a2 - 1.0) + 1.0;
    a2 / (PI * d * d)
}

/// Smith's share of them that is seen from a direction.
fn seen_from(alpha: f32, n: f32) -> f32 {
    2.0 * n / (n + (alpha * alpha + (1.0 - alpha * alpha) * n * n).sqrt())
}

/// A half way for a direction `v` in the surface's own axes (z out), as likely as that normal is seen (Heitz, 2018).
fn half_way(alpha: f32, v: Vec3, u: Vec2) -> Vec3 {
    let vh = Vec3::new(alpha * v.x, alpha * v.y, v.z).normalize();
    let flat = vh.x * vh.x + vh.y * vh.y;
    let t1 = if flat > 0.0 { Vec3::new(-vh.y, vh.x, 0.0) / flat.sqrt() } else { Vec3::X };
    let t2 = vh.cross(t1);
    let (r, turn) = (u.x.sqrt(), TAU * u.y);
    let (a, b) = (r * turn.cos(), r * turn.sin());
    let s = 0.5 * (1.0 + vh.z);
    let b = (1.0 - s) * (1.0 - a * a).max(0.0).sqrt() + s * b;
    let n = t1 * a + t2 * b + vh * (1.0 - a * a - b * b).max(0.0).sqrt();
    Vec3::new(alpha * n.x, alpha * n.y, n.z.max(0.0)).normalize()
}

/// What a surface that mirrors `f0` looking straight on mirrors at the least angle: all, unless it mirrors nothing (Bevy's).
fn grazing(f0: Vec3) -> f32 {
    (f0.element_sum() * 50.0 / 3.0).min(1.0)
}

fn schlick(f0: Vec3, vh: f32) -> Vec3 {
    f0 + (grazing(f0) - f0) * (1.0 - vh).clamp(0.0, 1.0).powi(5)
}

impl Spot {
    fn prepare(mut self, view: Vec3, roughness: f32) -> Self {
        let (a, b) = shares(roughness, self.normal.dot(view).clamp(1e-3, 1.0));
        self.again = Vec3::ONE + self.mirror * (1.0 / (a + b).max(1e-3) - 1.0);
        self.mirror_share = ((self.mirror * a + grazing(self.mirror) * b) * self.again).min(Vec3::ONE);
        self
    }

    /// How likely a path goes on mirrored, and diffusely.
    fn picks(&self) -> [f32; 2] {
        let mirror = self.mirror_share.element_sum();
        let diffuse = (self.diffuse * (Vec3::ONE - self.mirror_share)).element_sum();
        let all = (mirror + diffuse).max(1e-6);
        [mirror / all, diffuse / all]
    }

    /// What of the light from `to` goes to `view`, with the cosine; and how likely `follow` takes that way.
    fn gives(&self, view: Vec3, to: Vec3) -> (Vec3, f32) {
        let (nl, half) = (self.normal.dot(to), (view + to).normalize_or_zero());
        let [mirror, diffuse] = self.picks();
        let (mut out, mut chance) = (Vec3::ZERO, 0.0);
        let (nv, nh) = (self.normal.dot(view), self.normal.dot(half));
        if nl > 0.0 && nv > 0.0 && nh > 0.0 {
            let there = normals_there(self.alpha, nh);
            let bent = schlick(self.mirror, view.dot(half).max(0.0));
            out += bent * self.again * there * shade(self.alpha, nl, nv) * nl;
            // As likely as `half_way` finds it.
            chance += mirror * there * seen_from(self.alpha, nv) / (4.0 * nv);
        }
        if nl > 0.0 {
            out += self.diffuse * (Vec3::ONE - self.mirror_share) * nl * FRAC_1_PI;
            chance += diffuse * nl * FRAC_1_PI;
        }
        (out, chance)
    }

    /// A way for the path to go on, likely where much light would come from.
    fn follow(&self, view: Vec3, which: f32, u: Vec2) -> Vec3 {
        let n = self.normal;
        let (x, y) = n.any_orthonormal_pair();
        if which < self.picks()[0] {
            let own = Vec3::new(view.dot(x), view.dot(y), view.dot(n).max(1e-4));
            let h = half_way(self.alpha, own, u);
            let h = x * h.x + y * h.y + n * h.z;
            2.0 * view.dot(h) * h - view
        } else {
            let (r, turn) = (u.x.sqrt(), TAU * u.y);
            x * r * turn.cos() + y * r * turn.sin() + n * (1.0 - u.x).max(0.0).sqrt()
        }
    }
}

/// How two ways of finding the same light share it, for the first.
fn weigh(own: f32, other: f32) -> f32 {
    if own <= 0.0 { 0.0 } else { own * own / (own * own + other * other) }
}

fn blend<T: std::ops::Mul<f32, Output = T> + std::ops::Add<Output = T> + Copy>(of: &[T; 3], hit: &Hit) -> T {
    of[0] * (1.0 - hit.u - hit.v) + of[1] * hit.u + of[2] * hit.v
}

/// So little is not told apart from nothing, where a path starts on a surface.
fn hair(at: Vec3) -> f32 {
    2e-5 * (1.0 + at.abs().max_element())
}

impl World {
    /// What of the picture's light a face's colour lets through: its colour and alpha there.
    fn color(&self, face: &Face, surface: &Surface, hit: &Hit) -> Vec4 {
        let own = surface.color * blend(&face.colors, hit);
        surface.color_map.map_or(own, |map| own * self.pictures[map].at(place(face, surface, hit)))
    }

    /// The first surface a ray meets. One that is seen through is met by as many of the rays as it covers of what is
    /// behind it, so that layers of glass lie over each other in their right order whatever that is.
    fn meet(&self, from: Vec3, way: Vec3, least: f32, most: f32, seed: u32) -> Option<Hit> {
        self.bodies.hit(from, way, least, most, |hit| {
            let face = &self.faces[hit.triangle as usize];
            let surface = &self.surfaces[face.surface as usize];
            if surface.cut.is_some_and(|plane| plane.xyz().dot(from + way * hit.t) > plane.w) {
                return false;
            }
            match surface.cover {
                Cover::Whole => true,
                Cover::Holes(least) => self.color(face, surface, hit).w >= least,
                Cover::Glass if hit.behind && !surface.two_sided => false,
                Cover::Glass => {
                    let dice = mix(seed ^ mix(hit.triangle.wrapping_add(1))) as f32 / u32::MAX as f32;
                    dice < self.color(face, surface, hit).w
                }
            }
        })
    }

    /// The light a path brings back, and whether it met anything.
    fn follow(&self, mut from: Vec3, mut way: Vec3, numbers: &mut Numbers) -> (Vec3, bool) {
        let (mut light, mut share) = (Vec3::ZERO, Vec3::ONE);
        // How likely this way was taken from the last surface; from the eye there was no other.
        let mut taken = f32::INFINITY;
        let mut least = 0.0;
        for bounce in 0..=BOUNCES {
            let first = bounce == 0;
            let limit = |c: Vec3| if first { c } else { c * (GLINT / c.max_element().max(GLINT)) };
            let seed = mix(numbers.pixel ^ mix(numbers.path ^ mix(bounce + 77)));
            let Some(hit) = self.meet(from, way, least, f32::INFINITY, seed) else {
                if first {
                    return self.backdrop.as_ref().map_or((Vec3::ZERO, false), |sky| (sky.seen(way), true));
                }
                let mut found = self.room.seen(way) * weigh(taken, self.room.chance(way));
                for lamp in self.lamps.iter().filter(|lamp| way.dot(lamp.towards) > lamp.edge()) {
                    found += lamp.bright() * weigh(taken, 1.0 / lamp.angle());
                }
                return (light + limit(share * found), true);
            };
            let face = &self.faces[hit.triangle as usize];
            let surface = &self.surfaces[face.surface as usize];
            let at = from + way * hit.t;
            let view = -way;
            let color = self.color(face, surface, &hit).xyz();
            if surface.unlit {
                return (light + limit(share * color), true);
            }
            if let Some((middle, [start, end], into)) = surface.fade {
                let t = ((at.xz().distance(middle) - start) / (end - start)).clamp(0.0, 1.0);
                let faded = t * t * (3.0 - 2.0 * t);
                light += limit(share * into * faded);
                share *= 1.0 - faded;
                if faded >= 1.0 {
                    return (light, true);
                }
            }
            let (spot, glow, flat) = self.spot(face, surface, &hit, at, color, view);
            light += limit(share * glow);
            // Paths start a hair off the surface, or it would shade itself.
            let start = at + flat * hair(at);
            // The lamps and the room, aimed at.
            for lamp in &self.lamps {
                let (u, (x, y)) = (numbers.two(), lamp.towards.any_orthonormal_pair());
                let c = 1.0 - u.x * (1.0 - lamp.edge());
                let (s, turn) = ((1.0 - c * c).max(0.0).sqrt(), TAU * u.y);
                let to = x * s * turn.cos() + y * s * turn.sin() + lamp.towards * c;
                let (gives, chance) = spot.gives(view, to);
                if gives.max_element() > 0.0 && to.dot(flat) > 0.0 && self.open(start, to, seed) {
                    light += limit(share * gives * lamp.light * weigh(1.0 / lamp.angle(), chance));
                }
            }
            let to = self.room.aim(numbers.two());
            let (likely, (gives, chance)) = (self.room.chance(to), spot.gives(view, to));
            if likely > 0.0 && gives.max_element() > 0.0 && to.dot(flat) > 0.0 && self.open(start, to, seed) {
                light += limit(share * gives * self.room.seen(to) / likely * weigh(likely, chance));
            }
            // And on.
            let (which, u) = (numbers.two().x, numbers.two());
            way = spot.follow(view, which, u);
            let (gives, chance) = spot.gives(view, way);
            if chance <= 0.0 || way.dot(flat) <= 0.0 || gives.max_element() <= 0.0 {
                break;
            }
            share *= gives / chance;
            if bounce >= 2 {
                // One that carries little ends, the more likely the less; those that go on stand for them.
                let goes_on = share.max_element().min(0.95);
                if numbers.two().x >= goes_on {
                    break;
                }
                share /= goes_on;
            }
            (from, taken, least) = (start, chance, 0.0);
        }
        (light, true)
    }

    fn open(&self, from: Vec3, to: Vec3, seed: u32) -> bool {
        self.meet(from, to, 0.0, f32::INFINITY, seed ^ 0x55aa_1234).is_none()
    }

    /// The surface where a ray met it, its own light, and the way out of its triangle on the viewer's side.
    fn spot(&self, face: &Face, surface: &Surface, hit: &Hit, at: Vec3, color: Vec3, view: Vec3) -> (Spot, Vec3, Vec3) {
        let side = if hit.behind { -1.0 } else { 1.0 };
        let flat = self.bodies.normal(hit.at) * side;
        let mut normal = (blend(&face.normals, hit) * side).try_normalize().unwrap_or(flat);
        let uv = place(face, surface, hit);
        let mut color = color;
        let (mut metallic, mut roughness, mut reflectance) = (surface.metallic, surface.roughness, surface.reflectance);
        if let Some(map) = surface.metal_map {
            let texel = self.pictures[map].at(uv);
            (roughness, metallic) = (roughness * texel.y, metallic * texel.z);
        }
        if let Some((plane, apart)) = surface.hatch {
            // As `cut.wesl` draws it.
            (metallic, roughness, reflectance) = (0.0, 0.7, 0.3);
            color *= 0.65;
            let across = plane.xyz().cross(Vec3::new(0.31, 0.77, 0.55)).normalize();
            let aslant = at.dot((across + plane.xyz().cross(across)).normalize()) / apart;
            if ((aslant - aslant.floor()) - 0.5).abs() < 0.08 {
                let dark = color.dot(Vec3::new(0.2126, 0.7152, 0.0722)) > 0.05;
                color = if dark { color * 0.4 } else { color * 3.0 + 0.05 };
            }
        }
        if let Some(map) = surface.normal_map {
            let t = blend(&face.tangents, hit);
            if let Some(along) = t.xyz().try_normalize() {
                let bump = self.pictures[map].at(uv).xyz() * 2.0 - 1.0;
                let across = normal.cross(along) * t.w.signum() * side;
                normal = (along * bump.x + across * bump.y + normal * bump.z).try_normalize().unwrap_or(normal);
            }
        }
        // One bent so far that its back would be seen, by a bump or a rough mesh, is bent back as far as it takes.
        let facing = normal.dot(view);
        if facing <= 0.02 {
            normal = (normal + view * (0.02 - facing)).normalize();
        }
        // As smooth as Bevy lets a surface be at most.
        let roughness = roughness.clamp(0.089, 1.0);
        let spot = Spot {
            diffuse: color * (1.0 - metallic),
            mirror: Vec3::splat(0.16 * reflectance * reflectance) * (1.0 - metallic) + color * metallic,
            alpha: roughness * roughness,
            normal,
            mirror_share: Vec3::ZERO,
            again: Vec3::ONE,
        };
        let glow = surface.glow_map.map_or(surface.glow, |map| surface.glow * self.pictures[map].at(uv).xyz());
        (spot.prepare(view, roughness), glow, flat)
    }
}

fn place(face: &Face, surface: &Surface, hit: &Hit) -> Vec2 {
    surface.uv.transform_point2(blend(&face.uv, hit))
}

/// The picture's light, row by row from the top: red, green and blue as they cover the pixel, and how much of it is
/// covered. `paths` for each pixel, on as many threads as the app's other work has; `progress` can stop it.
pub fn trace(
    world: &World,
    eye: &Eye,
    size: [u32; 2],
    paths: u32,
    progress: &Progress,
) -> Result<Vec<[f32; 4]>, Message> {
    let [width, height] = size.map(|s| s as usize);
    let mut light = vec![[0.0f32; 4]; width * height];
    let paths = paths.max(1);
    let passes = paths.div_ceil(PASS);
    progress.done.store(0, Relaxed);
    progress.total.store(passes as usize * height, Relaxed);
    let rows: Vec<Mutex<&mut [[f32; 4]]>> = light.chunks_mut(width).map(Mutex::new).collect();
    let next = AtomicUsize::new(0);
    std::thread::scope(|scope| {
        for _ in 0..threads().max(1) {
            scope.spawn(|| {
                crate::threads::give_way();
                loop {
                    let k = next.fetch_add(1, Relaxed);
                    if k >= passes as usize * height || progress.cancel.load(Relaxed) {
                        return;
                    }
                    let (pass, y) = ((k / height) as u32, k % height);
                    let Ok(mut row) = rows[y].lock() else { return };
                    for (x, sum) in row.iter_mut().enumerate() {
                        for path in pass * PASS..((pass + 1) * PASS).min(paths) {
                            let mut numbers = Numbers { pixel: mix((y * width + x) as u32), path, pair: 0 };
                            let u = numbers.two();
                            let across = (x as f32 + u.x) / width as f32 * 2.0 - 1.0;
                            let up = 1.0 - (y as f32 + u.y) / height as f32 * 2.0;
                            let (from, way) = eye.through(across, up, || numbers.two());
                            let (found, there) = world.follow(from, way, &mut numbers);
                            if there && found.is_finite() {
                                let found = found.extend(1.0).to_array();
                                sum.iter_mut().zip(found).for_each(|(sum, f)| *sum += f / paths as f32);
                            }
                        }
                    }
                    progress.done.fetch_add(1, Relaxed);
                }
            });
        }
    });
    drop(rows);
    if progress.cancel.load(Relaxed) { Err(("ui-job-cancelled", String::new())) } else { Ok(light) }
}

/// How the view brings its light to the screen: a cube of colours (TonyMcMapface's) for light 0 to infinity each way,
/// itself given as light 0 to 1.
pub struct Tones {
    pub size: usize,
    pub colors: Vec<Vec3>,
}

impl Tones {
    pub fn of(&self, light: Vec3) -> Vec3 {
        let light = light.max(Vec3::ZERO);
        let p = light / (light + 1.0) * (self.size as f32 - 1.0);
        let (low, f) = (p.floor(), p - p.floor());
        let at = |dx: usize, dy: usize, dz: usize| {
            let k = |v: f32, d: usize| (v as usize + d).min(self.size - 1);
            self.colors[(k(low.z, dz) * self.size + k(low.y, dy)) * self.size + k(low.x, dx)]
        };
        let plane = |z| at(0, 0, z).lerp(at(1, 0, z), f.x).lerp(at(0, 1, z).lerp(at(1, 1, z), f.x), f.y);
        plane(0).lerp(plane(1), f.z)
    }
}

/// The picture of `trace` as 8 bits each of red, green, blue and alpha.
pub fn develop(light: &[[f32; 4]], width: usize, tones: &Tones) -> Vec<u8> {
    let mut out = vec![[0u8; 4]; light.len()];
    in_bands(&mut out, width, |y, band| {
        for (i, out) in band.iter_mut().enumerate() {
            let [r, g, b, covered] = light[y * width + i];
            let color = tones.of(Vec3::new(r, g, b) / covered.max(1e-6)).to_array();
            // Half a step of chance, or a slow change of colour shows its steps.
            let chance = mix((y * width + i) as u32) as f32 / u32::MAX as f32;
            let step = |c: f32| (from_linear(c.clamp(0.0, 1.0)) * 255.0 + chance) as u8;
            *out = [step(color[0]), step(color[1]), step(color[2]), (covered.min(1.0) * 255.0).round() as u8];
        }
    });
    out.into_flattened()
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::camera::{CameraProjection, PerspectiveProjection};
    use bevy::prelude::Transform;

    fn quad(corners: [Vec3; 4], surface: u32) -> ([[Vec3; 3]; 2], [Face; 2]) {
        let [a, b, c, d] = corners;
        let n = (b - a).cross(c - a).normalize();
        let face =
            Face { normals: [n; 3], uv: [Vec2::ZERO; 3], tangents: [Vec4::ZERO; 3], colors: [Vec4::ONE; 3], surface };
        ([[a, b, c], [a, c, d]], [face; 2])
    }

    fn even(light: f32) -> Room {
        Room::new(4, vec![Vec3::splat(light); 96])
    }

    /// A floor 200 m wide with more on it, looked straight down on from 1 m.
    fn world(surfaces: Vec<Surface>, more: &[([Vec3; 4], u32)], room: Room, lamps: Vec<Lamp>) -> World {
        let w = 100.0;
        let floor = [Vec3::new(-w, 0.0, w), Vec3::new(w, 0.0, w), Vec3::new(w, 0.0, -w), Vec3::new(-w, 0.0, -w)];
        let (mut corners, mut faces) = (vec![], vec![]);
        for (body, surface) in [(floor, 0)].iter().chain(more) {
            let (c, f) = quad(*body, *surface);
            corners.extend(c);
            faces.extend(f);
        }
        World { bodies: Bvh::new(&corners), faces, surfaces, pictures: vec![], lamps, room, backdrop: Some(even(0.0)) }
    }

    /// The mean light of a small picture of a spot of the floor, looked at from `at`.
    fn seen(world: &World, at: Vec3, paths: u32) -> Vec3 {
        let up = if at.x == 0.0 && at.z == 0.0 { Vec3::NEG_Z } else { Vec3::Y };
        let place = Transform::from_translation(at).looking_at(Vec3::ZERO, up).to_matrix();
        let lens = PerspectiveProjection { fov: 0.01, aspect_ratio: 1.0, ..Default::default() }.get_clip_from_view();
        let eye = Eye { world_from_clip: place * lens.inverse(), at: Some(at), lens: None };
        let light = trace(world, &eye, [8, 8], paths, &Progress::default()).unwrap();
        light.iter().map(|p| Vec3::new(p[0], p[1], p[2])).sum::<Vec3>() / light.len() as f32
    }

    fn matt(color: f32) -> Surface {
        Surface { color: Vec4::new(color, color, color, 1.0), reflectance: 0.0, roughness: 1.0, ..Default::default() }
    }

    fn near(found: Vec3, right: f32, off: f32) {
        assert!((found - right).abs().max_element() <= off * right, "{found} for {right}");
    }

    /// A matt plane under a far lamp gives back its colour over π, times the lamp's light, times the cosine.
    #[test]
    fn a_matt_plane_under_a_lamp_is_as_bright_as_lambert_says() {
        for (tilt, spread) in [(0.0f32, 0.045), (60f32.to_radians(), 0.045), (30f32.to_radians(), 0.001)] {
            let towards = Vec3::new(tilt.sin(), tilt.cos(), 0.0);
            let lamp = Lamp { towards, spread, light: Vec3::splat(5.0) };
            let world = world(vec![matt(0.6)], &[], even(0.0), vec![lamp]);
            near(seen(&world, Vec3::new(0.0, 1.0, 0.0), 64), 0.6 / PI * 5.0 * tilt.cos(), 0.01);
        }
    }

    /// In a furnace, light all round of the same strength, a surface that swallows none cannot be told from it: matt,
    /// painted, metal, from straight above and aslant. What the fit of the mirrored share is off is allowed for.
    #[test]
    fn a_white_surface_vanishes_in_a_furnace() {
        let white =
            |metallic, roughness, reflectance| Surface { metallic, roughness, reflectance, ..Default::default() };
        let all = [(0.0, 1.0, 0.0), (0.0, 0.4, 0.5), (1.0, 0.3, 0.5), (1.0, 0.9, 0.5)];
        for (metallic, roughness, reflectance) in all {
            for at in [Vec3::new(0.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0), Vec3::new(2.0, 1.0, 0.0)] {
                let world = world(vec![white(metallic, roughness, reflectance)], &[], even(1.0), vec![]);
                let off = if reflectance == 0.0 { 0.001 } else { 0.01 };
                let found = seen(&world, at, 256);
                near(found, 1.0, off);
            }
        }
    }

    /// Before a black wall without end a plane sees half the sky; and light from a bright wall comes over it alone.
    #[test]
    fn a_wall_takes_half_the_sky_and_gives_its_own_light() {
        let wall = |s| {
            let (x, w) = (-0.02, 1e3);
            ([Vec3::new(x, 0.0, w), Vec3::new(x, 0.0, -w), Vec3::new(x, w, -w), Vec3::new(x, w, w)], s)
        };
        let glowing = Surface { glow: Vec3::splat(2.0), ..matt(0.0) };
        let above = Vec3::new(1.0, 1.0, 0.0);
        near(seen(&world(vec![matt(0.5), matt(0.0)], &[wall(1)], even(1.0), vec![]), above, 1024), 0.25, 0.02);
        near(seen(&world(vec![matt(0.5), glowing], &[wall(1)], even(0.0), vec![]), above, 1024), 0.5, 0.02);
    }

    /// Two sheets of glass let through what neither covers, and show the nearer one's colour over the farther's, whichever
    /// of them comes first in the list.
    #[test]
    fn glass_over_glass_is_seen_in_its_order() {
        let sheet = |y: f32, s| {
            ([Vec3::new(-1.0, y, 1.0), Vec3::new(1.0, y, 1.0), Vec3::new(1.0, y, -1.0), Vec3::new(-1.0, y, -1.0)], s)
        };
        let color = |c: Vec3, a: f32| Surface {
            color: c.extend(a),
            unlit: true,
            cover: if a < 1.0 { Cover::Glass } else { Cover::Whole },
            ..Default::default()
        };
        let surfaces = vec![color(Vec3::X, 1.0), color(Vec3::Y, 0.25), color(Vec3::Z, 0.5)];
        for more in [[sheet(0.2, 1), sheet(0.4, 2)], [sheet(0.4, 2), sheet(0.2, 1)]] {
            let found = seen(&world(surfaces.clone(), &more, even(0.0), vec![]), Vec3::new(0.0, 1.0, 0.0), 1024);
            assert!(found.abs_diff_eq(Vec3::new(0.5 * 0.75, 0.5 * 0.25, 0.5), 0.01), "{found}");
        }
    }

    /// The section takes away what is on its side, for the eye and for shadows; its faces are hatched.
    #[test]
    fn a_section_opens_the_way_for_light() {
        let lamp = Lamp { towards: Vec3::Y, spread: 0.045, light: Vec3::splat(PI) };
        let y = 0.5;
        let lid = [Vec3::new(-5.0, y, 5.0), Vec3::new(5.0, y, 5.0), Vec3::new(5.0, y, -5.0), Vec3::new(-5.0, y, -5.0)];
        let cut = Surface { cut: Some(Vec4::new(0.0, 1.0, 0.0, 0.3)), ..matt(0.0) };
        let at = Vec3::new(0.0, 1.0, 0.0);
        near(seen(&world(vec![matt(0.8), cut], &[(lid, 1)], even(0.0), vec![lamp]), at, 16), 0.8, 0.01);
        let shut = seen(&world(vec![matt(0.8), matt(0.0)], &[(lid, 1)], even(0.0), vec![lamp]), at, 16);
        assert_eq!(shut, Vec3::ZERO);
    }

    /// Where the room is bright it is aimed at as often as it is said to be: the chances of all directions make 1.
    #[test]
    fn the_rooms_light_is_aimed_at_evenly() {
        let size = 16;
        let texels = (0..6 * size * size).map(|i| texel_way(size, i, Vec2::splat(0.5)));
        let room = Room::new(size, texels.map(|d| Vec3::splat(if d.y > 0.8 { 9.0 } else { 0.1 })).collect());
        let all: f32 = (0..6 * size * size)
            .map(|i| room.chance(texel_way(size, i, Vec2::splat(0.5))) * texel_angle(size, i))
            .sum();
        assert!((all - 1.0).abs() < 1e-3, "{all}");
        for i in 0..200 {
            let d = room.aim(Vec2::new((i as f32 + 0.5) / 200.0, 0.3));
            let (texel, at) = room.texel_of(d);
            let k = (texel * size + at.y as usize) * size + at.x as usize;
            assert!(texel_way(size, k, at.fract()).abs_diff_eq(d, 1e-3) && room.chance(d) > 0.0);
        }
    }

    /// The first 64 paths of a pixel have one number in each 64th from 0 to 1, in both of a pair, and the pairs one in each
    /// square of 8 by 8: that evenness is what makes a picture of few paths calm.
    #[test]
    fn a_pixels_numbers_are_evenly_spread() {
        for pair in 0..5 {
            let points: Vec<Vec2> = (0..64).map(|path| Numbers { pixel: 1234, path, pair }.two()).collect();
            let cells =
                |cell: &dyn Fn(&Vec2) -> usize| points.iter().map(cell).collect::<std::collections::HashSet<_>>();
            assert_eq!(cells(&|p| (p.x * 64.0) as usize).len(), 64);
            assert_eq!(cells(&|p| (p.y * 64.0) as usize).len(), 64);
            assert_eq!(cells(&|p| (p.x * 8.0) as usize * 8 + (p.y * 8.0) as usize).len(), 64);
        }
    }

    /// Set on 2 m, every ray through one place of the picture meets the others 2 m ahead, wherever on the lens it begins, up
    /// to 2 * 0.01 = 20 mm aside; at 3 m they are 20 * (3 / 2 - 1) = 10 mm apart from the middle one at most.
    #[test]
    fn a_lens_is_sharp_where_it_is_set() {
        let lens = PerspectiveProjection { fov: 0.8, aspect_ratio: 1.0, ..Default::default() }.get_clip_from_view();
        let eye = Eye { world_from_clip: lens.inverse(), at: Some(Vec3::ZERO), lens: Some(2.0) };
        // Looking along -z: where a ray is at this depth.
        let meets = |(from, way): (Vec3, Vec3), depth: f32| from + way * ((-depth - from.z) / way.z);
        let middle = eye.ray(0.5, -0.3);
        for u in [Vec2::new(0.1, 1.0), Vec2::new(0.6, 1.0), Vec2::new(0.9, 0.3)] {
            let ray = eye.through(0.5, -0.3, || u);
            assert!((ray.0.length() - 0.02 * u.y.sqrt()).abs() < 1e-6, "{ray:?}");
            assert!(meets(ray, 2.0).distance(meets(middle, 2.0)) < 1e-5);
            assert!((meets(ray, 3.0).distance(meets(middle, 3.0)) - 0.01 * u.y.sqrt()).abs() < 1e-5);
        }
    }

    /// Stopped, it ends without a picture.
    #[test]
    fn a_picture_can_be_stopped() {
        let world = world(vec![matt(0.5)], &[], even(1.0), vec![]);
        let progress = Progress::default();
        progress.cancel.store(true, Relaxed);
        let eye = Eye { world_from_clip: Mat4::IDENTITY, at: None, lens: None };
        assert_eq!(trace(&world, &eye, [64, 64], 9, &progress).unwrap_err().0, "ui-job-cancelled");
    }
}
