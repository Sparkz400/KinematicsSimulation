//! A person 1.75 m tall, to see how large a machine is: a standing figure in work clothes, made of rounded limbs that run
//! into one another. The skin is found on a grid (surface nets: a vertex in every cell the skin passes through, a face
//! across every edge it cuts) and its light from the slope of the distance to it.

use crate::solid::Solid;
use bevy::prelude::*;

/// How tall the person is, m.
pub const TALL: f32 = 1.75;
/// The grid's cells, m.
const CELL: f32 = 0.011;

const SKIN: [f32; 3] = [0.47, 0.27, 0.18];
const HAIR: [f32; 3] = [0.035, 0.022, 0.015];
const VEST: [f32; 3] = [0.85, 0.17, 0.02];
const BAND: [f32; 3] = [0.62, 0.64, 0.62];
const SHIRT: [f32; 3] = [0.03, 0.055, 0.12];
const TROUSERS: [f32; 3] = [0.028, 0.032, 0.04];
const SHOES: [f32; 3] = [0.012, 0.012, 0.012];

/// A limb: from one end to the other, how thick (half) at each, how flat (its depth as a share of its width), its colour.
struct Limb(Vec3, Vec3, f32, f32, f32, [f32; 3]);

/// The figure, y up from the floor, looking along z; the limbs of the right side, mirrored for the left.
fn limbs() -> Vec<Limb> {
    let v = Vec3::new;
    let middle = [
        // The head, its jaw, the neck.
        Limb(v(0.0, 1.655, -0.008), v(0.0, 1.625, 0.004), 0.092, 0.080, 1.15, SKIN),
        Limb(v(0.0, 1.60, 0.012), v(0.0, 1.565, 0.03), 0.064, 0.045, 1.1, SKIN),
        Limb(v(0.0, 1.56, -0.012), v(0.0, 1.46, -0.022), 0.054, 0.062, 1.0, SKIN),
        // Chest, belly, hips.
        Limb(v(0.0, 1.35, -0.012), v(0.0, 1.21, 0.0), 0.165, 0.158, 0.70, VEST),
        Limb(v(0.0, 1.21, 0.0), v(0.0, 1.05, 0.0), 0.158, 0.150, 0.72, VEST),
        Limb(v(0.0, 0.98, -0.005), v(0.0, 0.93, -0.008), 0.158, 0.150, 0.74, TROUSERS),
    ];
    let side = [
        Limb(v(0.05, 1.445, -0.02), v(0.165, 1.415, -0.018), 0.055, 0.062, 1.0, VEST),
        Limb(v(0.195, 1.40, -0.018), v(0.238, 1.13, -0.03), 0.057, 0.045, 1.0, SHIRT),
        Limb(v(0.238, 1.13, -0.03), v(0.250, 0.89, 0.03), 0.045, 0.034, 1.0, SHIRT),
        Limb(v(0.251, 0.865, 0.036), v(0.247, 0.79, 0.058), 0.030, 0.036, 0.7, SKIN),
        Limb(v(0.247, 0.79, 0.058), v(0.240, 0.725, 0.072), 0.034, 0.020, 0.62, SKIN),
        Limb(v(0.085, 0.91, -0.008), v(0.100, 0.50, 0.004), 0.092, 0.064, 1.0, TROUSERS),
        Limb(v(0.100, 0.50, 0.004), v(0.108, 0.09, -0.022), 0.062, 0.052, 1.0, TROUSERS),
        Limb(v(0.108, 0.065, -0.035), v(0.128, 0.035, 0.135), 0.052, 0.040, 1.0, SHOES),
    ];
    let mirrored = |l: &Limb| Limb(l.0 * v(-1.0, 1.0, 1.0), l.1 * v(-1.0, 1.0, 1.0), l.2, l.3, l.4, l.5);
    let other: Vec<Limb> = side.iter().map(mirrored).collect();
    middle.into_iter().chain(side).chain(other).collect()
}

/// How far `p` is from the skin (less inside), and the colour of the limb nearest to it.
fn skin(limbs: &[Limb], p: Vec3) -> (f32, [f32; 3]) {
    let (mut all, mut nearest) = (f32::MAX, (f32::MAX, SKIN));
    for Limb(a, b, ra, rb, flat, colour) in limbs {
        // A limb flatter than round is measured in a space stretched in its depth.
        let stretch = Vec3::new(1.0, 1.0, 1.0 / flat);
        let (own, from, to) = (p * stretch, *a * stretch, *b * stretch);
        let t = ((own - from).dot(to - from) / (to - from).length_squared()).clamp(0.0, 1.0);
        let d = (own.distance(from.lerp(to, t)) - (ra + (rb - ra) * t)) * flat.min(1.0);
        // Run into one another over 3 cm.
        let mix = (0.03 - (all - d).abs()).max(0.0) / 0.03;
        all = all.min(d) - if all == f32::MAX { 0.0 } else { mix * mix * 0.03 / 4.0 };
        if d < nearest.0 {
            nearest = (d, *colour);
        }
    }
    // The soles stand on the floor.
    (all.max(-p.y), nearest.1)
}

/// The colour at a place on the skin: a limb's, with the hair and the vest's bright bands.
fn colour(p: Vec3, limb: [f32; 3]) -> [f32; 3] {
    let hair = p.y > 1.60 && p.y - 1.60 > 1.1 * (p.z + 0.012).max(-0.03) + 0.02;
    let band = [1.13, 1.01].iter().any(|y| (p.y - y).abs() < 0.026) || (p.x.abs() - 0.09).abs() < 0.024 && p.y > 1.13;
    match limb {
        SKIN if hair => HAIR,
        VEST if band => BAND,
        limb => limb,
    }
}

/// The figure as one mesh, its colours in its vertices.
pub fn figure() -> Solid {
    let limbs = limbs();
    let low = Vec3::new(-0.33, -2.0 * CELL, -0.2);
    let n = [(0.66 / CELL) as usize, (1.82 / CELL) as usize, (0.42 / CELL) as usize];
    let place = |i: [usize; 3]| low + Vec3::new(i[0] as f32, i[1] as f32, i[2] as f32) * CELL;
    let at = |i: [usize; 3]| i[0] + n[0] * (i[1] + n[1] * i[2]);
    let grid: Vec<f32> =
        (0..n[0] * n[1] * n[2]).map(|k| skin(&limbs, place([k % n[0], k / n[0] % n[1], k / n[0] / n[1]])).0).collect();
    let (mut solid, mut known) = (Solid::new(Vec3::Y), vec![u32::MAX; grid.len()]);
    let cells = |f: &mut dyn FnMut([usize; 3])| {
        for z in 0..n[2] - 1 {
            for y in 0..n[1] - 1 {
                (0..n[0] - 1).for_each(|x| f([x, y, z]));
            }
        }
    };
    cells(&mut |cell| {
        // The mean of where the skin cuts the cell's edges.
        let (mut sum, mut count) = (Vec3::ZERO, 0.0);
        for a in 0..8usize {
            for axis in (0..3).filter(|axis| a >> axis & 1 == 0) {
                let corner = |a: usize| [cell[0] + (a & 1), cell[1] + (a >> 1 & 1), cell[2] + (a >> 2)];
                let (p, q) = (corner(a), corner(a | 1 << axis));
                let (f, g) = (grid[at(p)], grid[at(q)]);
                if (f < 0.0) != (g < 0.0) {
                    (sum, count) = (sum + place(p).lerp(place(q), f / (f - g)), count + 1.0);
                }
            }
        }
        if count > 0.0 {
            let p = sum / count;
            let slope = |axis: Vec3| skin(&limbs, p + axis * 2e-3).0 - skin(&limbs, p - axis * 2e-3).0;
            let normal = Vec3::from(Vec3::AXES.map(slope)).normalize_or(Vec3::Y);
            known[at(cell)] = solid.coloured(p, normal, colour(p, skin(&limbs, p).1));
        }
    });
    cells(&mut |cell| {
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            if cell[u] == 0 || cell[v] == 0 {
                continue;
            }
            let step = |mut i: [usize; 3], axis: usize| {
                i[axis] -= 1;
                i
            };
            let mut next = cell;
            next[axis] += 1;
            let (inside, after) = (grid[at(cell)] < 0.0, grid[at(next)] < 0.0);
            if inside != after {
                let round = [cell, step(cell, u), step(step(cell, u), v), step(cell, v)].map(|i| known[at(i)]);
                let [a, b, c, d] = if inside { round } else { [round[3], round[2], round[1], round[0]] };
                solid.join([a, b, c, a, c, d]);
            }
        }
    });
    solid
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The figure stands on the floor, is as tall as it says to a centimetre, no wider than a door leaf's 0.6 m, and closed:
    /// every edge belongs to two triangles, once each way round. Every face looks the way its vertices' normals do.
    #[test]
    fn the_person_is_as_tall_as_said_and_whole() {
        let figure = figure();
        let points: Vec<(Vec3, Vec3)> = figure.points().collect();
        let (low, high) = points.iter().fold((Vec3::MAX, Vec3::MIN), |(low, high), (p, _)| (low.min(*p), high.max(*p)));
        assert!(low.y.abs() < 0.004 && (high.y - TALL).abs() < 0.01, "{low} {high}");
        assert!(high.x - low.x < 0.65 && high.z - low.z < 0.35, "{low} {high}");
        let mut edges = std::collections::HashMap::new();
        for [a, b, c] in figure.triangles() {
            for edge in [(a, b), (b, c), (c, a)] {
                *edges.entry(edge).or_insert(0) += 1;
            }
            let face = (points[b].0 - points[a].0).cross(points[c].0 - points[a].0);
            assert!(face.length() < 1e-9 || face.normalize().dot(points[a].1 + points[b].1 + points[c].1) > -0.3);
        }
        assert!(edges.iter().all(|((a, b), n)| edges.get(&(*b, *a)) == Some(n)), "a hole");
    }
}
