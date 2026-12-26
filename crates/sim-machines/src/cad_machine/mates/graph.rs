//! Candidate constraints in assembly coordinates. Paths and repeated names
//! are metadata only. Components are indexed by the lowest solid occurrence.
use super::{Face, Matches, Model, Surface, V3, cross, dot, norm, sub};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Plane,
    Coaxial,
    Shoulder,
    Interference,
}

#[derive(Debug, Clone)]
pub struct Edge {
    pub solids: [usize; 2],
    pub planes: Option<[usize; 2]>,
    pub cylinders: Option<[usize; 2]>,
    pub kind: Kind,
    /// Number of supporting surface pairs. Additional pairs can also mean
    /// competing explanations, e.g. two parallel shafts on the same housing.
    pub evidence: usize,
}

#[derive(Debug, Clone, Default)]
pub struct Graph {
    pub component: Vec<usize>,
    pub edges: Vec<Edge>,
    pub truncated: bool,
}

struct Plane<'a> {
    solid: usize,
    index: usize,
    face: &'a Face,
    n: V3,
    origin: V3,
    low: V3,
    high: V3,
}

impl<'a> Plane<'a> {
    fn new(solid: usize, index: usize, face: &'a Face) -> Option<Self> {
        let Surface::Plane { origin, normal } = face.surface else { return None };
        let size = norm(normal);
        if face.triangles.is_empty() || size <= 0. || !size.is_finite() || !origin.iter().all(|v| v.is_finite()) {
            return None;
        }
        let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in &face.positions {
            for i in 0..3 {
                let v = f64::from(p[i]);
                if !v.is_finite() {
                    return None;
                }
                low[i] = low[i].min(v);
                high[i] = high[i].max(v);
            }
        }
        Some(Self { solid, index, face, n: normal.map(|v| v / size), origin, low, high })
    }
    fn triangle(&self, indices: [u32; 3]) -> Option<[V3; 3]> {
        let [Some(a), Some(b), Some(c)] =
            indices.map(|i| self.face.positions.get(i as usize).map(|p| p.map(f64::from)))
        else {
            return None;
        };
        (dot(cross(sub(b, a), sub(c, a)), self.n).abs() > 0.).then_some([a, b, c])
    }
    fn near(&self, points: &[V3; 3], tol: f64) -> bool {
        points.iter().all(|p| dot(sub(*p, self.origin), self.n).abs() <= tol)
    }
}

// Strict separating-axis test in the first plane. Edge-only and point-only
// contact provide no finite seating area. Project both triangles onto all
// six in-plane edge normals. Triangulation preserves cutouts.
fn overlap(a: &[V3; 3], b: &[V3; 3], n: V3) -> bool {
    for tri in [a, b] {
        for i in 0..3 {
            let axis = cross(n, sub(tri[(i + 1) % 3], tri[i]));
            let span = |t: &[V3; 3]| {
                t.iter()
                    .map(|p| dot(sub(*p, a[0]), axis))
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)))
            };
            let ((l, h), (r, s)) = (span(a), span(b));
            if l >= s || r >= h {
                return false;
            }
        }
    }
    true
}

fn seat(a: &Plane<'_>, b: &Plane<'_>, tol: f64, budget: &mut usize) -> Option<bool> {
    if a.solid == b.solid
        || dot(a.n, b.n) >= 0.
        || (0..3).any(|i| a.low[i] > b.high[i] + tol || b.low[i] > a.high[i] + tol)
    {
        return Some(false);
    }
    for &ia in &a.face.triangles {
        *budget = budget.checked_sub(1)?;
        let Some(u) = a.triangle(ia) else { continue };
        if !b.near(&u, tol) {
            continue;
        }
        for &ib in &b.face.triangles {
            *budget = budget.checked_sub(1)?;
            let Some(v) = b.triangle(ib) else { continue };
            if a.near(&v, tol) && overlap(&u, &v, a.n) {
                return Some(true);
            }
        }
    }
    Some(false)
}

fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

fn edge(edges: &mut BTreeMap<[usize; 2], Edge>, a: usize, b: usize) -> &mut Edge {
    let solids = [a.min(b), a.max(b)];
    let e =
        edges.entry(solids).or_insert(Edge { solids, planes: None, cylinders: None, kind: Kind::Plane, evidence: 0 });
    e.evidence += 1;
    e
}

pub(super) fn connect(model: &Model, tol: f64, matches: &Matches) -> Graph {
    let mut component: Vec<_> = (0..model.solids.len()).collect();
    if !(tol > 0. && tol.is_finite()) {
        return Graph { component, truncated: true, ..Graph::default() };
    }
    let mut edges = BTreeMap::new();
    let mut truncated = matches.truncated;
    for m in &matches.pairs {
        let ((s, f), (b, g)) = (m.shaft, m.bore);
        let e = edge(&mut edges, s, b);
        if m.radial_clearance < m.offset {
            e.kind = Kind::Interference;
            e.cylinders = Some(if s < b { [f, g] } else { [g, f] });
        } else if e.cylinders.is_none() {
            e.kind = Kind::Coaxial;
            e.cylinders = Some(if s < b { [f, g] } else { [g, f] });
        }
    }
    let mut planes: Vec<_> = model
        .solids
        .iter()
        .enumerate()
        .flat_map(|(s, solid)| solid.faces.iter().enumerate().filter_map(move |(f, face)| Plane::new(s, f, face)))
        .collect();
    planes.sort_by(|a, b| a.low[0].total_cmp(&b.low[0]));
    let mut budget = 2_000_000usize;
    'scan: for (i, a) in planes.iter().enumerate() {
        for b in &planes[i + 1..] {
            if b.low[0] > a.high[0] + tol {
                break;
            }
            if budget == 0 || edges.len() >= 2048 {
                truncated = true;
                break 'scan;
            }
            budget -= 1;
            match seat(a, b, tol, &mut budget) {
                Some(false) => continue,
                None => {
                    truncated = true;
                    break 'scan;
                }
                Some(true) => {}
            }
            let e = edge(&mut edges, a.solid, b.solid);
            let faces = if a.solid < b.solid { [a.index, b.index] } else { [b.index, a.index] };
            e.planes.get_or_insert(faces);
            if e.kind == Kind::Coaxial
                && let Some([f, _]) = e.cylinders
                && let Surface::Cylinder { axis, radius, .. } = model.solids[e.solids[0]].faces[f].surface
                && norm(cross(axis, a.n)) * radius <= tol * norm(axis)
            {
                e.kind = Kind::Shoulder;
                e.planes = Some(faces);
            }
        }
    }
    let edges: Vec<_> = edges.into_values().collect();
    for e in &edges {
        let [a, b] = e.solids.map(|s| root(&mut component, s));
        component[a.max(b)] = a.min(b);
    }
    for i in 0..component.len() {
        component[i] = root(&mut component, i);
    }
    Graph { component, edges, truncated }
}
