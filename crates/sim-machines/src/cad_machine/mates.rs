//! Candidate coaxial mates from analytic STEP surfaces in the assembly frame.
//! They suggest where to inspect a joint. A coaxial pair alone cannot tell
//! a fixed fit, a sliding fit and a bearing apart.

mod graph;
use graph::connect;
pub use graph::{Edge, Graph, Kind};

pub fn assembly(model: &Model, tolerance: f64) -> (Matches, Graph) {
    let matches = find(model, tolerance);
    let graph = connect(model, tolerance, &matches);
    (matches, graph)
}

use super::{Face, Model, Surface, V3, cross, dot, sub};

#[derive(Debug, Clone)]
pub struct Mate {
    /// Solid and face, shaft first, bore second.
    pub shaft: (usize, usize),
    pub bore: (usize, usize),
    pub radial_clearance: f64,
    pub overlap: f64,
    pub offset: f64,
    pub tilt: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Matches {
    pub pairs: Vec<Mate>,
    pub truncated: bool,
}

struct Cylinder {
    id: (usize, usize),
    direction: V3,
    start: V3,
    end: V3,
    radius: f64,
    bore: bool,
}

fn norm(v: V3) -> f64 {
    dot(v, v).sqrt()
}

fn cylinder(id: (usize, usize), face: &Face) -> Option<Cylinder> {
    let Surface::Cylinder { axis, origin, radius } = face.surface else { return None };
    let size = norm(axis);
    if !size.is_finite() || size <= 0. || !radius.is_finite() || radius <= 0. {
        return None;
    }
    let direction = axis.map(|x| x / size);
    let along = |t: f64| std::array::from_fn(|i| origin[i] + t * direction[i]);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut slope = 0.;
    for (&p, &n) in face.positions.iter().zip(&face.normals) {
        let p = p.map(f64::from);
        let t = dot(sub(p, origin), direction);
        lo = lo.min(t);
        hi = hi.max(t);
        // Outward normals of a bore point towards its centreline.
        slope += dot(sub(p, along(t)), n.map(f64::from));
    }
    if hi <= lo || !slope.is_finite() || slope == 0. {
        return None;
    }
    Some(Cylinder { id, direction, start: along(lo), end: along(hi), radius, bore: slope < 0. })
}

fn matched(shaft: &Cylinder, bore: &Cylinder, tol: f64) -> Option<Mate> {
    if shaft.id.0 == bore.id.0 {
        return None;
    }
    let clearance = bore.radius - shaft.radius;
    if clearance.abs() > tol {
        return None;
    }
    let cosine = dot(shaft.direction, bore.direction);
    // Opposite STEP axes are equivalent. Reject intersecting axes even
    // when the intersection happens to be at the middle of both faces.
    let sine = norm(cross(shaft.direction, bore.direction));
    let tilt = sine.atan2(cosine.abs());
    if sine * shaft.radius.max(bore.radius) > tol || cosine.abs() < 0.5 {
        return None;
    }
    let project = |p| dot(sub(p, shaft.start), shaft.direction);
    let (t0, t1) = (project(bore.start), project(bore.end));
    let lo = t0.min(t1).max(0.);
    let hi = t0.max(t1).min(project(shaft.end));
    if hi <= lo {
        return None;
    }
    let separation = |t: f64| {
        let on_shaft = std::array::from_fn(|i| shaft.start[i] + t * shaft.direction[i]);
        norm(cross(sub(on_shaft, bore.start), bore.direction))
    };
    let offset = separation(lo).max(separation(hi));
    if !offset.is_finite() || offset > tol {
        return None;
    }
    Some(Mate { shaft: shaft.id, bore: bore.id, radial_clearance: clearance, overlap: hi - lo, offset, tilt })
}

/// Absolute search tolerance in metres. Work is bounded even for a STEP
/// assembly with thousands of identical fasteners. Return one pair of faces
/// per distinct occurrence, including repeated solid names.
pub fn find(model: &Model, tolerance: f64) -> Matches {
    let mut result = Matches::default();
    if !(tolerance > 0. && tolerance.is_finite()) {
        result.truncated = true;
        return result;
    }
    let mut shafts = Vec::new();
    let mut bores = Vec::new();
    for (s, solid) in model.solids.iter().enumerate() {
        for (f, face) in solid.faces.iter().enumerate() {
            if let Some(part) = cylinder((s, f), face) {
                if part.bore {
                    bores.push(part);
                } else {
                    shafts.push(part);
                }
            }
        }
    }
    bores.sort_by(|a, b| a.radius.total_cmp(&b.radius));
    let mut left = 2_000_000;
    for shaft in &shafts {
        let first = bores.partition_point(|b| b.radius < shaft.radius - tolerance);
        for bore in bores[first..].iter().take_while(|b| b.radius <= shaft.radius + tolerance) {
            if left == 0 || result.pairs.len() >= 1024 {
                result.truncated = true;
                return result;
            }
            left -= 1;
            if let Some(pair) = matched(shaft, bore, tolerance) {
                result.pairs.push(pair);
            }
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shoulder_and_bore_join_occurrences_but_not_edge_contacts() {
        use sim_components::step::Solid;
        let face = |x: f32, z: f32, sign: f64| Face {
            surface: Surface::Plane { origin: [0., 0., f64::from(z)], normal: [0., 0., sign] },
            positions: vec![[x, 0., z], [x + 1., 0., z], [x, 1., z]],
            normals: vec![[0., 0., sign as f32]; 3],
            triangles: vec![[0, 1, 2]],
        };
        let solid = |faces| Solid {
            faces,
            name: "repeat".into(),
            path: vec![],
            color: None,
            volume: 0.,
            com: [0.; 3],
            inertia: [[0.; 3]; 3],
            closed: false,
        };
        // Plane 0 faces 1 across 10 µm. Plane 2 only touches 0's vertex.
        // 3 has overlapping boxes but disjoint triangles. 4 misses by 1 mm.
        let model = Model {
            solids: vec![
                solid(vec![face(0., 0., 1.), round(0.01, 0., 1., 0.)]),
                solid(vec![face(0.25, 1e-5, -1.), round(0.01002, 0., -1., 0.)]),
                solid(vec![face(1., 0., -1.)]),
                solid(vec![{
                    let mut f = face(0.6, 0., -1.);
                    for p in &mut f.positions {
                        p[1] += 0.6;
                    }
                    f
                }]),
                solid(vec![face(0., 1e-3, -1.)]),
                solid(vec![round(0.00999, 0., -1., 0.)]),
            ],
            ..Model::default()
        };
        let result = connect(&model, 30e-6, &find(&model, 30e-6));
        assert_eq!(result.component, [0, 0, 2, 3, 4, 0]);
        assert_eq!(result.edges.len(), 2);
        assert_eq!(result.edges[0].kind, Kind::Shoulder);
        assert_eq!(result.edges[1].kind, Kind::Interference);
        assert!(!result.truncated);
        assert!(connect(&model, f64::NAN, &Matches::default()).truncated);
    }

    fn round(r: f64, offset: f64, sign: f32, z: f32) -> Face {
        let x = (r + offset) as f32;
        Face {
            surface: Surface::Cylinder { origin: [offset, 0., 20.], axis: [0., 0., f64::from(sign)], radius: r },
            positions: vec![[x, 0., z], [x, 0., z + 0.1]],
            normals: vec![[sign, 0., 0.]; 2],
            triangles: vec![],
        }
    }

    #[test]
    fn concentricity_needs_opposing_normals_and_axial_overlap() {
        // 20 mm shaft diameter, 20.04 mm bore diameter. The axes are
        // reversed and the face origins remote. Geometric radial play
        // is 20 µm before 5 µm eccentricity. 100 - 75 = 25 mm overlap.
        let shaft = cylinder((0, 0), &round(0.01, 0., 1., 0.)).unwrap();
        let bore = |x, t| cylinder((1, 1), &round(0.01002, x, -1., t)).unwrap();
        let hole = bore(5e-6, 0.075);
        assert!(hole.bore && !shaft.bore);
        let m = matched(&shaft, &hole, 30e-6).unwrap();
        assert!((m.offset - 5e-6).abs() < 1e-12 && (m.radial_clearance - 20e-6).abs() < 1e-12);
        assert!((m.overlap - 0.025).abs() < 1e-7 && m.tilt == 0.);
        assert!(matched(&shaft, &hole, 1e-6).is_none());
        assert!(matched(&shaft, &bore(0.001, 0.075), 30e-6).is_none());
        assert!(matched(&shaft, &bore(0., 0.11), 30e-6).is_none());
        assert!(matched(&shaft, &Cylinder { id: (0, 1), ..hole }, 30e-6).is_none());
    }
}
