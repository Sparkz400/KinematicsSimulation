//! Triangles that come without a word on how their surface bends (an STL file, a body worked out cell by cell) with the
//! normals that make them look as what they stand for: round where they bend a little, with an edge where they bend much.

use bevy::math::Vec3;
use bevy::mesh::{Mesh, PrimitiveTopology};
use std::collections::HashMap;

/// Faces that bend more than this against each other have an edge between them, as CAD programs take it for a mesh, rad.
pub const CREASE: f32 = 0.6;

/// Per triangle the normals at its corners: the mean of the faces that meet there and bend less than `crease` against its
/// own, each by the angle it has there, so that how a flat side was cut up does not show.
pub fn normals(triangles: &[[Vec3; 3]], crease: f32) -> Vec<[Vec3; 3]> {
    // -0 and 0 are one place.
    let key = |p: Vec3| p.to_array().map(|v| (v + 0.0).to_bits());
    let faces: Vec<Vec3> = triangles.iter().map(|[a, b, c]| (*b - *a).cross(*c - *a).normalize_or_zero()).collect();
    let mut around: HashMap<[u32; 3], Vec<(Vec3, f32)>> = HashMap::with_capacity(triangles.len() / 2);
    for (t, normal) in triangles.iter().zip(&faces) {
        for i in 0..3 {
            let (p, a, b) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
            around.entry(key(p)).or_default().push((*normal, (a - p).angle_between(b - p)));
        }
    }
    let near = crease.cos();
    let at = |p: Vec3, own: Vec3| {
        let around = &around[&key(p)];
        // Each of them is asked for each: a broken file may have all its triangles meet in one point.
        if around.len() > 1000 {
            return own;
        }
        let sum: Vec3 = around
            .iter()
            .filter(|(n, angle)| n.dot(own) >= near && angle.is_finite())
            .map(|(n, angle)| *n * *angle)
            .sum();
        sum.try_normalize().unwrap_or(own)
    };
    triangles.iter().zip(&faces).map(|(t, own)| t.map(|p| at(p, *own))).collect()
}

/// The corners of a mesh's triangles, whether it lists them by number or one after the other (some CAD exports do); none
/// for lines and for a mesh that is no longer here but on the graphics card.
pub fn triangles(mesh: &Mesh) -> Vec<[Vec3; 3]> {
    if let Ok(listed) = mesh.triangles() {
        return listed.map(|t| t.vertices).collect();
    }
    let at = mesh.try_attribute(Mesh::ATTRIBUTE_POSITION).ok().and_then(|at| at.as_float3());
    let plain = mesh.primitive_topology() == PrimitiveTopology::TriangleList && mesh.try_indices().is_err();
    at.filter(|_| plain).map_or(vec![], |at| at.as_chunks::<3>().0.iter().map(|t| t.map(Vec3::from)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::prelude::{Cuboid, Meshable, Sphere};

    /// A ball's normals point away from its middle, a cube's stay square to its faces.
    #[test]
    fn a_ball_is_round_and_a_cube_has_edges() {
        let ball = triangles(&Sphere::new(0.7).mesh().ico(8).unwrap());
        for (t, n) in ball.iter().zip(normals(&ball, CREASE)) {
            assert!((0..3).all(|i| t[i].normalize().dot(n[i]) > 0.999));
        }
        let cube = triangles(&Cuboid::new(1.0, 2.0, 3.0).into());
        for (t, n) in cube.iter().zip(normals(&cube, CREASE)) {
            let own = (t[1] - t[0]).cross(t[2] - t[0]).normalize();
            assert!(n.iter().all(|n| n.distance(own) < 1e-6));
        }
    }

    /// The same triangles from a mesh that numbers its corners and from one that repeats them.
    #[test]
    fn a_meshs_triangles_are_found_either_way() {
        let cube = Mesh::from(Cuboid::new(1.0, 1.0, 1.0));
        let found = triangles(&cube);
        assert_eq!(found.len(), 12);
        assert_eq!(triangles(&cube.with_duplicated_vertices()), found);
        assert!(triangles(&Mesh::new(PrimitiveTopology::LineList, Default::default())).is_empty());
    }
}
