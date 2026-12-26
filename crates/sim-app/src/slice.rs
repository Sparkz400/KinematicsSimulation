//! The face a plane cuts through a body: the outline its triangles leave in the plane, filled. A body need not be perfectly
//! closed (a CAD file's often is not quite): only what is bounded on both sides is filled, so a gap costs a thin strip.

use bevy::math::{Vec2, Vec3};

/// More pieces of outline than this are not filled: a body of so many facets would hold up the picture each time it moves.
const MOST: usize = 20_000;
/// Nor one whose pieces run beside each other so often, over all bands: a file of a megabyte could ask for gigabytes.
const MOST_BESIDE: usize = 5_000_000;

/// The triangles of the cut face, their fronts towards `normal`, where the plane of the points `p` with `normal`·`p` = `at`
/// crosses the body.
pub fn slice(body: impl Iterator<Item = [Vec3; 3]>, normal: Vec3, at: f32) -> Vec<[Vec3; 3]> {
    let long = normal.length();
    if long == 0.0 {
        return Vec::new();
    }
    let (normal, at) = (normal / long, at / long);
    let across = normal.any_orthonormal_vector();
    let up = normal.cross(across);
    let flat = |p: Vec3| Vec2::new(p.dot(across), p.dot(up));
    // The outline in pieces, each with the body on the same side of its way.
    let mut outline: Vec<[Vec2; 2]> = Vec::new();
    for corners in body {
        // A corner in the plane counts as over it, so that an edge along the plane belongs to one side; and so does one under
        // it by a rounding, or a skin closed along the plane, whose two edges are never quite the same, would leave a gap.
        let over = corners.map(|c| c.dot(normal) - at + 1e-5 * c.length());
        let side = over.map(|o| o >= 0.0);
        if side[0] == side[1] && side[1] == side[2] {
            continue;
        }
        let alone = (0..3).find(|i| side[*i] != side[(i + 1) % 3] && side[*i] != side[(i + 2) % 3]).unwrap_or(0);
        let to = |other: usize| {
            let share = over[alone] / (over[alone] - over[other]);
            flat(corners[alone] + (corners[other] - corners[alone]) * share)
        };
        let (a, b) = (to((alone + 1) % 3), to((alone + 2) % 3));
        if outline.len() == MOST {
            return Vec::new();
        }
        outline.push(if side[alone] { [a, b] } else { [b, a] });
    }
    if outline.is_empty() {
        return Vec::new();
    }
    // Cut into bands at every corner of the outline: in a band its pieces run from edge to edge beside each other.
    let mut heights: Vec<f32> = outline.iter().flatten().map(|p| p.y).collect();
    heights.sort_unstable_by(f32::total_cmp);
    let finest = 1e-6 * (heights[heights.len() - 1] - heights[0]);
    heights.dedup_by(|next, last| *next - *last <= finest);
    let mut bands: Vec<Vec<u32>> = vec![Vec::new(); heights.len().saturating_sub(1)];
    let mut beside = 0;
    for (i, [a, b]) in outline.iter().enumerate() {
        let (low, high) = (a.y.min(b.y), a.y.max(b.y));
        let first = heights.partition_point(|h| *h < low - finest);
        for (band, h) in bands.iter_mut().zip(heights.windows(2)).skip(first) {
            let middle = 0.5 * (h[0] + h[1]);
            if middle >= high {
                break;
            }
            if middle > low {
                beside += 1;
                if beside > MOST_BESIDE {
                    return Vec::new();
                }
                band.push(i as u32);
            }
        }
    }
    let mut face = Vec::new();
    for (band, h) in bands.iter().zip(heights.windows(2)) {
        let mut pieces: Vec<([f32; 2], i32)> = band
            .iter()
            .map(|i| {
                let [a, b] = outline[*i as usize];
                let x = |y: f32| a.x + (b.x - a.x) * ((y - a.y) / (b.y - a.y)).clamp(0.0, 1.0);
                ([x(h[0]), x(h[1])], if b.y > a.y { 1 } else { -1 })
            })
            .collect();
        pieces.sort_unstable_by(|a, b| (a.0[0] + a.0[1]).total_cmp(&(b.0[0] + b.0[1])));
        let (mut inside, mut from) = (0, [0.0; 2]);
        for (x, turn) in pieces {
            if inside == 0 {
                from = x;
            }
            inside += turn;
            if inside == 0 {
                let back = |x: f32, y: f32| across * x + up * y + normal * at;
                let [a, b, c, d] = [back(from[0], h[0]), back(x[0], h[0]), back(x[1], h[1]), back(from[1], h[1])];
                face.extend([[a, b, c], [a, c, d]].into_iter().filter(|[a, b, c]| (b - a).cross(c - a) != Vec3::ZERO));
            }
        }
    }
    face
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::prelude::*;

    fn triangles(mesh: Mesh) -> Vec<[Vec3; 3]> {
        mesh.triangles().unwrap().map(|t| t.vertices.map(Vec3::from)).collect()
    }

    fn area(face: &[[Vec3; 3]], normal: Vec3) -> f32 {
        face.iter().map(|[a, b, c]| (b - a).cross(c - a).dot(normal) / 2.0).sum()
    }

    /// By hand: a cube of 2 m cut across is 4 m², cut at 45 degrees through two of its edges 2 x 2.83 m; a slant cut
    /// across a round bar is an ellipse of its area over the cosine; one that misses is nothing. All face the way asked.
    #[test]
    fn the_cut_faces_have_the_areas_of_the_sections() {
        let cube = triangles(Cuboid::new(2.0, 2.0, 2.0).into());
        let cut = |body: &[[Vec3; 3]], n: Vec3, at: f32| slice(body.iter().copied(), n, at);
        assert!((area(&cut(&cube, Vec3::Y, 0.3), Vec3::Y) - 4.0).abs() < 1e-5);
        assert!((area(&cut(&cube, Vec3::NEG_Y, 0.3), Vec3::NEG_Y) - 4.0).abs() < 1e-5);
        // Not of length 1: as a stretched part has it.
        let slant = Vec3::new(3.0, 3.0, 0.0);
        assert!((area(&cut(&cube, slant, 0.0), slant.normalize()) - 4.0 * 2f32.sqrt()).abs() < 1e-4);
        assert!(cut(&cube, Vec3::Y, 1.5).is_empty());
        let bar = triangles(Cylinder::new(0.5, 4.0).mesh().resolution(256).into());
        let n = Vec3::new(1.0, 2.0, 0.5).normalize();
        let wanted = std::f32::consts::PI * 0.25 / n.y;
        assert!((area(&cut(&bar, n, 0.1), n) / wanted - 1.0).abs() < 1e-3);
        assert!(cut(&bar, n, 0.1).iter().flatten().all(|p| (p.dot(n) - 0.1).abs() < 1e-5));
    }

    /// 4000 slats, each a little higher than the one before: 8000 pieces beside each other in 8000 bands, half of them in the
    /// mean, are 32 million, which are not worked through. A hundred are 20,000 and are filled.
    #[test]
    fn what_a_file_of_slats_asks_for_is_bounded() {
        let slats = |count: usize| {
            let wall = |x: f32, low: f32, turned: bool| {
                let at = |up: f32, z: f32| Vec3::new(up, x, z);
                let [a, b, c] = [at(low - 1.0, -1.0), at(low + 3.0, -1.0), at(low + 1.0, 1.0)];
                if turned { [a, c, b] } else { [a, b, c] }
            };
            let of = |i: usize| (i as f32 / count as f32, 0.4 / count as f32);
            let body =
                (0..count).flat_map(move |i| [wall(of(i).0, of(i).0, false), wall(of(i).0 + of(i).1, of(i).0, true)]);
            area(&slice(body, Vec3::Z, 0.0), Vec3::Z).abs()
        };
        // Each slat is 2 m high where it is cut and all of them together 0.4 m wide.
        assert!((slats(100) - 0.8).abs() < 1e-3, "{}", slats(100));
        assert_eq!(slats(4000), 0.0);
    }

    /// A pipe's section is a ring, and what is loose in it a face of its own. One wall missing, nothing is filled where the
    /// body has no other side.
    #[test]
    fn a_hollow_body_has_a_hole_and_an_open_one_no_face() {
        let mut pipe = triangles(Cylinder::new(1.0, 2.0).mesh().resolution(128).into());
        let bore = triangles(Cylinder::new(0.6, 3.0).mesh().resolution(128).into());
        pipe.extend(bore.into_iter().map(|[a, b, c]| [a, c, b]));
        pipe.extend(triangles(Cuboid::new(0.5, 0.5, 0.5).into()));
        let face = slice(pipe.iter().copied(), Vec3::Y, 0.1);
        let wanted = std::f32::consts::PI * (1.0 - 0.36) + 0.25;
        assert!((area(&face, Vec3::Y) / wanted - 1.0).abs() < 2e-3, "{}", area(&face, Vec3::Y));
        let sheet = [[Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, -1.0, 0.3), Vec3::new(0.0, 1.0, 0.0)]];
        assert!(slice(sheet.into_iter(), Vec3::Y, 0.0).is_empty());
    }
}
