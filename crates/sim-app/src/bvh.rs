//! Triangles sorted into boxes within boxes, so that the one a ray meets first, or the nearest to another body, is found
//! without looking at them all: for the ray-traced pictures (`tracer`) and the measuring of parts (`measure` in the window).

use bevy::math::{Affine3A, Vec3, Vec3A};

/// Triangles to a leaf at most, where halving it further would not pay.
const LEAF: usize = 4;
/// The places tried for a cut along each axis.
const BINS: usize = 12;

#[derive(Clone, Copy, Debug)]
struct Node {
    low: Vec3A,
    high: Vec3A,
    /// A leaf's first triangle in `order` and how many; an inner node's right child (its left is the next node) and 0.
    first: u32,
    count: u32,
}

/// Bodies' triangles, for looking up.
#[derive(Debug, Default)]
pub struct Bvh {
    nodes: Vec<Node>,
    /// The triangles as the leaves have them, each a corner and the two edges from it, and which each was.
    triangles: Vec<[Vec3A; 3]>,
    order: Vec<u32>,
}

/// Where a ray meets a triangle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    /// How far along the ray, in lengths of its direction.
    pub t: f32,
    /// The triangle, by its place among those the tree was made of and by its place in the tree, and the weights of its
    /// second and third corner.
    pub triangle: u32,
    pub at: u32,
    pub u: f32,
    pub v: f32,
    /// It is met from behind: the corners run clockwise.
    pub behind: bool,
}

fn area(low: Vec3A, high: Vec3A) -> f32 {
    let d = (high - low).max(Vec3A::ZERO);
    d.x * d.y + d.y * d.z + d.z * d.x
}

impl Bvh {
    pub fn new(corners: &[[Vec3; 3]]) -> Self {
        let mut order: Vec<u32> = (0..corners.len() as u32).collect();
        let boxes: Vec<(Vec3A, Vec3A)> = corners
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(Vec3A::from);
                (a.min(b).min(c), a.max(b).max(c))
            })
            .collect();
        let mut nodes = Vec::with_capacity(corners.len());
        if !corners.is_empty() {
            split(&mut nodes, &mut order, 0, &boxes, 0);
        }
        let triangles = order
            .iter()
            .map(|i| {
                let [a, b, c] = corners[*i as usize].map(Vec3A::from);
                [a, b - a, c - a]
            })
            .collect();
        Self { nodes, triangles, order }
    }

    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// A corner of the body, any.
    pub fn corner(&self) -> Option<Vec3> {
        self.triangles.first().map(|t| t[0].into())
    }

    /// The least and greatest corner of all.
    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        self.nodes.first().map(|n| (n.low.into(), n.high.into()))
    }

    /// Which way a triangle faces, by its place in the tree (`Hit::at`): its corners run round against the clock there.
    pub fn normal(&self, at: u32) -> Vec3 {
        let [_, ab, ac] = self.triangles[at as usize];
        ab.cross(ac).normalize_or_zero().into()
    }

    /// The first triangle a ray meets between `from` and `to` along it that `takes` wants.
    pub fn hit(
        &self,
        origin: Vec3,
        direction: Vec3,
        from: f32,
        mut to: f32,
        takes: impl Fn(&Hit) -> bool,
    ) -> Option<Hit> {
        if self.nodes.is_empty() {
            return None;
        }
        let (origin, direction) = (Vec3A::from(origin), Vec3A::from(direction));
        let inverse = direction.recip();
        let enters = |n: &Node, to: f32| {
            let (a, b) = ((n.low - origin) * inverse, (n.high - origin) * inverse);
            let (near, far) = (a.min(b).max_element().max(from), a.max(b).min_element().min(to));
            // A hair wider, or a ray along a flat box's face misses it by rounding.
            if near <= far * (1.0 + 4.0 * f32::EPSILON) { near } else { f32::INFINITY }
        };
        let (mut found, mut stack, mut depth, mut at) = (None, [(0u32, 0.0f32); 64], 0, 0u32);
        if enters(&self.nodes[0], to) == f32::INFINITY {
            return None;
        }
        loop {
            let node = &self.nodes[at as usize];
            if node.count > 0 {
                for i in node.first..node.first + node.count {
                    let [a, ab, ac] = self.triangles[i as usize];
                    // Möller and Trumbore.
                    let p = direction.cross(ac);
                    let det = ab.dot(p);
                    if det == 0.0 {
                        continue;
                    }
                    let (over, s) = (1.0 / det, origin - a);
                    let u = s.dot(p) * over;
                    let q = s.cross(ab);
                    let v = direction.dot(q) * over;
                    let t = ac.dot(q) * over;
                    if u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > from && t < to {
                        let hit = Hit { t, triangle: self.order[i as usize], at: i, u, v, behind: det < 0.0 };
                        if takes(&hit) {
                            (to, found) = (t, Some(hit));
                        }
                    }
                }
            } else {
                let (left, right) = (at + 1, node.first);
                let (l, r) = (enters(&self.nodes[left as usize], to), enters(&self.nodes[right as usize], to));
                let (near, far, l, r) = if l <= r { (left, right, l, r) } else { (right, left, r, l) };
                if l < f32::INFINITY {
                    if r < f32::INFINITY {
                        stack[depth] = (far, r);
                        depth += 1;
                    }
                    at = near;
                    continue;
                }
            }
            loop {
                if depth == 0 {
                    return found;
                }
                depth -= 1;
                if stack[depth].1 < to {
                    at = stack[depth].0;
                    break;
                }
            }
        }
    }

    /// The nearest points of this body, which `here` puts into the scene, and `other`, which `there` does, if they are nearer
    /// than `best`: one on each, in the scene, whose lengths alone count (a part may be drawn stretched). The same point
    /// twice where the surfaces cross.
    pub fn nearest(&self, here: &Affine3A, other: &Bvh, there: &Affine3A, best: f32) -> Option<(Vec3, Vec3, f32)> {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return None;
        }
        // Each box as the scene has it: a box round the turned one.
        let moved = |n: &Node, at: &Affine3A| {
            let (middle, half) = (at.transform_point3a((n.low + n.high) / 2.0), (n.high - n.low) / 2.0);
            let axes = at.matrix3;
            let half = axes.x_axis.abs() * half.x + axes.y_axis.abs() * half.y + axes.z_axis.abs() * half.z;
            (middle - half, middle + half)
        };
        let apart = |a: &Node, b: &Node| {
            let ((low, high), (from, to)) = (moved(a, here), moved(b, there));
            (low - to).max(from - high).max(Vec3A::ZERO).length()
        };
        let (mut best, mut found) = (best, None);
        let mut stack = vec![(0u32, 0u32, apart(&self.nodes[0], &other.nodes[0]))];
        while let Some((i, j, d)) = stack.pop() {
            if d >= best {
                continue;
            }
            let (a, b) = (&self.nodes[i as usize], &other.nodes[j as usize]);
            if a.count > 0 && b.count > 0 {
                for t in &self.triangles[a.first as usize..(a.first + a.count) as usize] {
                    let t = [t[0], t[0] + t[1], t[0] + t[2]].map(|p| here.transform_point3a(p));
                    for s in &other.triangles[b.first as usize..(b.first + b.count) as usize] {
                        let s = [s[0], s[0] + s[1], s[0] + s[2]].map(|p| there.transform_point3a(p));
                        let (p, q) = nearest_of_triangles(&t, &s);
                        let d = p.distance(q);
                        if d < best {
                            (best, found) = (d, Some((p.into(), q.into(), d)));
                        }
                    }
                }
                if best == 0.0 {
                    break;
                }
                continue;
            }
            // The larger of the two is opened, and the nearer pair looked at first.
            let wide = |n: &Node| if n.count > 0 { -1.0 } else { area(n.low, n.high) };
            let pairs = if wide(a) >= wide(b) { [(i + 1, j), (a.first, j)] } else { [(i, j + 1), (i, b.first)] };
            let mut pairs = pairs.map(|(i, j)| (i, j, apart(&self.nodes[i as usize], &other.nodes[j as usize])));
            pairs.sort_by(|a, b| b.2.total_cmp(&a.2));
            stack.extend(pairs.into_iter().filter(|p| p.2 < best));
        }
        found
    }

    /// Whether a point lies inside: a ray from it leaves the body through a surface seen from behind.
    pub fn holds(&self, point: Vec3) -> bool {
        // Aslant to anything a machine is built along, so that it meets no edge.
        let way = Vec3::new(0.5377, 0.6211, 0.5702);
        self.hit(point, way, 0.0, f32::INFINITY, |_| true).is_some_and(|hit| hit.behind)
    }
}

/// So many cuts one under the other are made where they pay; from there on in halves, or a ray would have more boxes to
/// come back to than it has room to note (`Bvh::hit`).
const DEEPEST: usize = 36;

/// Makes the node over `order`, whose first is number `first`, and those under it; `depth` are above it.
fn split(nodes: &mut Vec<Node>, order: &mut [u32], first: usize, boxes: &[(Vec3A, Vec3A)], depth: usize) {
    let none = (Vec3A::INFINITY, Vec3A::NEG_INFINITY);
    let join = |a: (Vec3A, Vec3A), b: (Vec3A, Vec3A)| (a.0.min(b.0), a.1.max(b.1));
    let (low, high) = order.iter().fold(none, |all, i| join(all, boxes[*i as usize]));
    let at = nodes.len();
    nodes.push(Node { low, high, first: first as u32, count: order.len() as u32 });
    if order.len() <= 2 {
        return;
    }
    let middle = |i: u32| boxes[i as usize].0 + boxes[i as usize].1;
    let (start, end) = order.iter().fold(none, |all, i| join(all, (middle(*i), middle(*i))));
    let bin = |i: u32, axis: usize| {
        let share = (middle(i)[axis] - start[axis]) / (end[axis] - start[axis]);
        ((share * BINS as f32) as usize).min(BINS - 1)
    };
    // The cut that leaves the least surface to be hit, weighed with what lies behind it.
    let mut best = (f32::INFINITY, 0, 0);
    for axis in (0..3).filter(|a| end[*a] > start[*a] && depth < DEEPEST) {
        let mut bins = [(none, 0usize); BINS];
        for i in order.iter() {
            let bin = &mut bins[bin(*i, axis)];
            *bin = (join(bin.0, boxes[*i as usize]), bin.1 + 1);
        }
        let mut right = [0.0; BINS];
        let mut all = (none, 0);
        for k in (1..BINS).rev() {
            all = (join(all.0, bins[k].0), all.1 + bins[k].1);
            right[k] = area(all.0.0, all.0.1) * all.1 as f32;
        }
        let mut all = (none, 0);
        for k in 1..BINS {
            all = (join(all.0, bins[k - 1].0), all.1 + bins[k - 1].1);
            let cost = area(all.0.0, all.0.1) * all.1 as f32 + right[k];
            if all.1 > 0 && all.1 < order.len() && cost < best.0 {
                best = (cost, axis, k);
            }
        }
    }
    let whole = area(low, high) * order.len() as f32;
    if order.len() <= LEAF && best.0 + area(low, high) >= whole {
        return;
    }
    // All in one place: halved as they come, down to small leaves all the same.
    let cut = if best.0.is_finite() {
        let mut cut = 0;
        for i in 0..order.len() {
            if bin(order[i], best.1) < best.2 {
                order.swap(i, cut);
                cut += 1;
            }
        }
        cut
    } else {
        order.len() / 2
    };
    let (left, right) = order.split_at_mut(cut);
    split(nodes, left, first, boxes, depth + 1);
    let second = nodes.len() as u32;
    split(nodes, right, first + cut, boxes, depth + 1);
    (nodes[at].first, nodes[at].count) = (second, 0);
}

/// The nearest points of two pieces of lines (Ericson, Real-Time Collision Detection, 5.1.9).
fn nearest_of_lines(p: Vec3A, d: Vec3A, q: Vec3A, e: Vec3A) -> (Vec3A, Vec3A) {
    let r = p - q;
    let (a, b, c, f, g) = (d.dot(d), d.dot(e), d.dot(r), e.dot(r), e.dot(e));
    let share = |n: f32, d: f32| if d > 0.0 { (n / d).clamp(0.0, 1.0) } else { 0.0 };
    let s = share(b * f - c * g, a * g - b * b);
    let t = share(b * s + f, g);
    // The other end's clamp moves the first point too.
    let s = share(b * t - c, a);
    (p + d * s, q + e * t)
}

/// The point of a triangle nearest to `p` (Ericson, 5.1.5).
fn nearest_on_triangle(p: Vec3A, [a, b, c]: &[Vec3A; 3]) -> Vec3A {
    let (ab, ac, ap) = (*b - *a, *c - *a, p - *a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return *a;
    }
    let bp = p - *b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return *b;
    }
    let cp = p - *c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return *c;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return *a + ab * (d1 / (d1 - d3));
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return *a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return *b + (*c - *b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let over = 1.0 / (va + vb + vc);
    *a + ab * (vb * over) + ac * (vc * over)
}

/// The nearest points of two triangles, the same twice where they cross: an edge of one goes through the other, or else the
/// nearest pair is of two edges, or of a corner and a face.
fn nearest_of_triangles(t: &[Vec3A; 3], s: &[Vec3A; 3]) -> (Vec3A, Vec3A) {
    let crossing = |edges: &[Vec3A; 3], face: &[Vec3A; 3]| {
        let normal = (face[1] - face[0]).cross(face[2] - face[0]);
        (0..3).find_map(|i| {
            let (from, to) = (edges[i], edges[(i + 1) % 3]);
            let (a, b) = (normal.dot(from - face[0]), normal.dot(to - face[0]));
            if a * b > 0.0 || a == b {
                return None;
            }
            let p = from + (to - from) * (a / (a - b));
            let inside = (0..3).all(|k| (face[(k + 1) % 3] - face[k]).cross(p - face[k]).dot(normal) >= 0.0);
            inside.then_some(p)
        })
    };
    if let Some(p) = crossing(t, s).or_else(|| crossing(s, t)) {
        return (p, p);
    }
    let edges = (0..9).map(|k| {
        let (i, j) = (k / 3, k % 3);
        nearest_of_lines(t[i], t[(i + 1) % 3] - t[i], s[j], s[(j + 1) % 3] - s[j])
    });
    let corners = (0..3).flat_map(|k| [(t[k], nearest_on_triangle(t[k], s)), (nearest_on_triangle(s[k], t), s[k])]);
    let pairs = edges.chain(corners);
    pairs.min_by(|a, b| a.0.distance_squared(a.1).total_cmp(&b.0.distance_squared(b.1))).unwrap_or((t[0], s[0]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::math::Quat;
    use bevy::prelude::{Cuboid, Mesh, Meshable, Sphere, Transform};

    fn triangles(mesh: Mesh) -> Vec<[Vec3; 3]> {
        mesh.triangles().unwrap().map(|t| t.vertices).collect()
    }

    /// The tree finds what looking at every triangle finds, from anywhere in any direction.
    #[test]
    fn a_ray_meets_the_same_triangle_as_without_the_tree() {
        let all = triangles(Sphere::new(1.0).mesh().ico(3).unwrap());
        let tree = Bvh::new(&all);
        let one = |i: usize| Bvh::new(&all[i..=i]);
        for k in 0..60 {
            let turn = Quat::from_euler(bevy::math::EulerRot::XYZ, k as f32, 1.7 * k as f32, 0.3 * k as f32);
            let (from, way) = (turn * Vec3::new(0.3, 0.2, 3.0 - 0.05 * k as f32), turn * Vec3::new(0.1, -0.05, -1.0));
            let slow = (0..all.len())
                .filter_map(|i| one(i).hit(from, way, 0.0, f32::INFINITY, |_| true).map(|h| h.t))
                .min_by(f32::total_cmp);
            let fast = tree.hit(from, way, 0.0, f32::INFINITY, |_| true);
            assert_eq!(fast.map(|h| h.t), slow, "ray {k}");
        }
        assert!(tree.holds(Vec3::new(0.2, 0.1, -0.3)) && !tree.holds(Vec3::new(1.2, 0.0, 0.0)));
    }

    /// By hand: a cube of 1 m and another of 0.4 m turned by 45 degrees about y, 2 m off along x: its edge reaches
    /// 0.2 sqrt(2) m towards the first, 2 - 0.5 - 0.2828 = 1.2172 m. Lifted 2 m too, it is that and 1.3 m up. Moved into
    /// the first's face, both share a point.
    #[test]
    fn the_nearest_points_of_two_bodies_by_hand() {
        let (a, b) = (
            Bvh::new(&triangles(Cuboid::new(1.0, 1.0, 1.0).into())),
            Bvh::new(&triangles(Cuboid::new(0.4, 0.4, 0.4).into())),
        );
        let at = |x: f32, y: f32| {
            let turn = Quat::from_rotation_y(std::f32::consts::FRAC_PI_4);
            Transform::from_xyz(x, y, 0.1).with_rotation(turn).compute_affine()
        };
        let reach = 0.2 * 2f32.sqrt();
        let (p, q, d) = a.nearest(&Affine3A::IDENTITY, &b, &at(2.0, 0.0), f32::INFINITY).unwrap();
        assert!((d - (1.5 - reach)).abs() < 1e-5, "{d}");
        assert!((p.x - 0.5).abs() < 1e-5 && (q.x - 2.0 + reach).abs() < 1e-5 && (p.z - 0.1).abs() < 1e-5);
        let (_, _, d) = a.nearest(&Affine3A::IDENTITY, &b, &at(2.0, 2.0), f32::INFINITY).unwrap();
        assert!((d - (1.5 - reach).hypot(1.3)).abs() < 1e-5, "{d}");
        assert_eq!(a.nearest(&Affine3A::IDENTITY, &b, &at(0.6, 0.0), f32::INFINITY).unwrap().2, 0.0);
        assert!(a.nearest(&Affine3A::IDENTITY, &b, &at(2.0, 0.0), 0.5).is_none(), "nothing nearer than that");
    }
}
