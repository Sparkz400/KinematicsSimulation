//! Triangles of a polygon with holes, with points inside: ears cut off, then the diagonals turned until they are
//! Delaunay's. However ill the numbers, every edge of the polygon ends up at exactly one triangle: the mesh of a solid is
//! closed by that alone.

use super::part21::File;
use std::collections::HashMap;

pub type P2 = [f64; 2];

/// Twice the area of a, b, c; positive counter-clockwise.
pub fn turn(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

pub fn area(ring: &[P2]) -> f64 {
    let Some(&o) = ring.first() else { return 0.0 };
    ring.windows(2).map(|w| turn(o, w[0], w[1])).sum::<f64>() / 2.0
}

pub fn inside(ring: &[P2], p: P2) -> bool {
    let mut odd = false;
    for (i, a) in ring.iter().enumerate() {
        let b = ring[(i + 1) % ring.len()];
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
            odd = !odd;
        }
    }
    odd
}

/// No neighbour.
const NONE: u32 = u32::MAX;

pub struct Mesh {
    points: Vec<P2>,
    pub corners: Vec<[u32; 3]>,
    /// The triangle across the edge from corner i to i + 1.
    beyond: Vec<[u32; 3]>,
    /// The triangle of the point added last.
    last: u32,
}

/// The triangles over `points`: `rings` are ranges of them, the outer one counter-clockwise, the holes clockwise; the
/// points behind them lie inside. `None` where the work allowed is used up.
pub fn triangulate(points: Vec<P2>, rings: &[std::ops::Range<usize>], file: &File) -> Option<Mesh> {
    let ring = joined(&points, rings, file)?;
    let corners = ears(&points, ring, file)?;
    let mut open: HashMap<(u32, u32), (u32, usize)> = HashMap::new();
    let mut beyond = vec![[NONE; 3]; corners.len()];
    for (t, c) in corners.iter().enumerate() {
        for i in 0..3 {
            let (a, b) = (c[i], c[(i + 1) % 3]);
            if let Some((other, j)) = open.remove(&(b, a)) {
                beyond[t][i] = other;
                beyond[other as usize][j] = t as u32;
            } else {
                open.insert((a, b), (t as u32, i));
            }
        }
    }
    let mut mesh = Mesh { points, corners, beyond, last: 0 };
    let all = (0..mesh.corners.len() as u32).flat_map(|t| (0..3).map(move |i| (t, i))).collect();
    mesh.flip(all, file);
    for p in rings.last().map_or(0, |r| r.end)..mesh.points.len() {
        mesh.insert(p as u32, file)?;
    }
    Some(mesh)
}

/// The polygon with its holes joined to it by an edge there and back, each at the hole's rightmost point (Eberly).
fn joined(points: &[P2], rings: &[std::ops::Range<usize>], file: &File) -> Option<Vec<u32>> {
    let mut rings = rings.iter().map(|r| (r.start as u32..r.end as u32).collect::<Vec<u32>>());
    let mut out = rings.next()?;
    let at = |i: u32| points[i as usize];
    let mut holes: Vec<Vec<u32>> = rings
        .map(|mut hole| {
            let first = (0..hole.len()).max_by(|&a, &b| at(hole[a])[0].total_cmp(&at(hole[b])[0])).unwrap_or(0);
            hole.rotate_left(first);
            hole
        })
        .collect();
    holes.sort_by(|a, b| at(b[0])[0].total_cmp(&at(a[0])[0]));
    for hole in holes {
        if !file.burn(20 * out.len()) {
            return None;
        }
        let m = at(hole[0]);
        // The first edge to the right of it, and there the end that lies further right.
        let mut hit: Option<(f64, usize)> = None;
        for i in 0..out.len() {
            let j = (i + 1) % out.len();
            let (a, b) = (at(out[i]), at(out[j]));
            if a[1] <= m[1] && b[1] >= m[1] && a[1] != b[1] {
                let x = a[0] + (m[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                if x >= m[0] - 1e-12 && hit.is_none_or(|(best, _)| x < best) {
                    hit = Some((x, if a[0] > b[0] { i } else { j }));
                }
            }
        }
        let near = |i: usize| (at(out[i])[0] - m[0]).hypot(at(out[i])[1] - m[1]);
        let to = match hit {
            None => (0..out.len()).min_by(|&a, &b| near(a).total_cmp(&near(b)))?,
            Some((x, p)) => {
                // What stands in the triangle between hides that end: then the one nearest to the ray by angle.
                let (q, e) = (at(out[p]), [x, m[1]]);
                let (a, b) = if q[1] > m[1] { (e, q) } else { (q, e) };
                let slope = |i: usize| {
                    let d = [at(out[i])[0] - m[0], (at(out[i])[1] - m[1]).abs()];
                    (d[1].atan2(d[0]), d[0])
                };
                let hides = |i: &usize| {
                    let p = at(out[*i]);
                    let (before, after) = (at(out[(i + out.len() - 1) % out.len()]), at(out[(i + 1) % out.len()]));
                    p != q
                        && p[0] > m[0]
                        && turn(before, p, after) <= 0.0
                        && turn(m, a, p) >= 0.0
                        && turn(a, b, p) >= 0.0
                        && turn(b, m, p) >= 0.0
                };
                let first = (0..out.len()).filter(hides).min_by(|&a, &b| {
                    let (a, b) = (slope(a), slope(b));
                    a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1))
                });
                // A point several edges meet at stands in the list several times: the one whose corner sees the hole.
                let chosen = at(out[first.unwrap_or(p)]);
                let sees = |i: &usize| {
                    let (before, p, after) =
                        (at(out[(i + out.len() - 1) % out.len()]), at(out[*i]), at(out[(i + 1) % out.len()]));
                    let (l, r) = (turn(p, after, m) > 0.0, turn(before, p, m) > 0.0);
                    p == chosen && if turn(before, p, after) > 0.0 { l && r } else { l || r }
                };
                (0..out.len()).find(sees).unwrap_or(first.unwrap_or(p))
            }
        };
        let back = [hole[0], out[to]];
        out.splice(to + 1..to + 1, hole.into_iter().chain(back));
    }
    Some(out)
}

fn ears(points: &[P2], ring: Vec<u32>, file: &File) -> Option<Vec<[u32; 3]>> {
    let n = ring.len();
    let at = |i: usize| points[ring[i] as usize];
    let mut next: Vec<usize> = (0..n).map(|i| (i + 1) % n).collect();
    let mut prev: Vec<usize> = (0..n).map(|i| (i + n - 1) % n).collect();
    let mut out = Vec::with_capacity(n);
    let mut hollow: Vec<usize> = (0..n).filter(|&i| turn(at(prev[i]), at(i), at(next[i])) <= 0.0).collect();
    let mut gone = vec![false; n];
    let (mut i, mut left, mut tried) = (0, n, 0);
    while left > 3 {
        let (a, b, c) = (at(prev[i]), at(i), at(next[i]));
        let size = turn(a, b, c);
        if !file.burn(4 + hollow.len()) {
            return None;
        }
        // Once round without an ear: a corner without area goes, twice round: any does.
        let ear = if tried < left {
            size > 0.0
                && !hollow.iter().any(|&k| {
                    let p = at(k);
                    p != a && p != b && p != c && turn(a, b, p) >= 0.0 && turn(b, c, p) >= 0.0 && turn(c, a, p) >= 0.0
                })
        } else {
            size.abs() <= 1e-14 || tried >= 2 * left
        };
        if !ear {
            (i, tried) = (next[i], tried + 1);
            continue;
        }
        out.push([ring[prev[i]], ring[i], ring[next[i]]]);
        let (p, q) = (prev[i], next[i]);
        (next[p], prev[q], gone[i]) = (q, p, true);
        hollow.retain(|&k| !gone[k] && ((k != p && k != q) || turn(at(prev[k]), at(k), at(next[k])) <= 0.0));
        // Not the neighbour next: ears all round make better triangles than a fan.
        (i, left, tried) = (next[q], left - 1, 0);
    }
    if left == 3 {
        out.push([ring[prev[i]], ring[i], ring[next[i]]]);
    }
    Some(out)
}

impl Mesh {
    /// One more point inside.
    pub fn add(&mut self, p: P2, file: &File) -> Option<()> {
        self.points.push(p);
        self.insert(self.points.len() as u32 - 1, file)
    }

    /// Of a triangle, over its longest side.
    pub fn height(&self, t: [u32; 3]) -> f64 {
        let [a, b, c] = t.map(|i| self.at(i));
        let side = |a: P2, b: P2| (b[0] - a[0]).hypot(b[1] - a[1]);
        turn(a, b, c).abs() / side(a, b).max(side(b, c)).max(side(c, a)).max(1e-300)
    }

    fn at(&self, i: u32) -> P2 {
        self.points[i as usize]
    }

    fn link(&mut self, t: u32, i: usize, other: u32, a: u32) {
        // `a` is where the edge starts in t, so where it ends in the other.
        self.beyond[t as usize][i] = other;
        if other != NONE {
            let ends = self.corners[other as usize];
            if let Some(j) =
                (0..3).find(|&j| ends[(j + 1) % 3] == a && self.corners[t as usize][(i + 1) % 3] == ends[j])
            {
                self.beyond[other as usize][j] = t;
            }
        }
    }

    /// Turns the diagonals that are not Delaunay's, from the given edges on.
    fn flip(&mut self, mut stack: Vec<(u32, usize)>, file: &File) {
        // Each turn makes the triangulation better, but for rounding: the bound is for that.
        let mut turns = 100 * stack.len() + 1000;
        while let Some((t, i)) = stack.pop() {
            let other = self.beyond[t as usize][i];
            if turns == 0 || !file.burn(10) {
                return;
            }
            turns -= 1;
            if other == NONE || other == t {
                continue;
            }
            let c = self.corners[t as usize];
            let (a, b, p) = (c[i], c[(i + 1) % 3], c[(i + 2) % 3]);
            let o = self.corners[other as usize];
            let Some(j) = (0..3).find(|&j| o[j] == b && o[(j + 1) % 3] == a) else { continue };
            let q = o[(j + 2) % 3];
            let (pa, pb, pp, pq) = (self.at(a), self.at(b), self.at(p), self.at(q));
            // The angles over the edge together past a half turn, by the sine of their sum.
            let across = |o: P2, x: P2, y: P2| {
                let (x, y) = ([x[0] - o[0], x[1] - o[1]], [y[0] - o[0], y[1] - o[1]]);
                let size = (x[0].hypot(x[1]) * y[0].hypot(y[1])).max(1e-300);
                ((x[0] * y[1] - x[1] * y[0]) / size, (x[0] * y[0] + x[1] * y[1]) / size)
            };
            let ((s1, c1), (s2, c2)) = (across(pp, pa, pb), across(pq, pb, pa));
            let small = 1e-14;
            let folded = s1 < -small || s2 < -small;
            let bad = s1 * c2 + c1 * s2 < -1e-10 || (s1.abs() <= small && c1 < 0.0) || (s2.abs() <= small && c2 < 0.0);
            let (first, second) = (turn(pa, pq, pp), turn(pq, pb, pp));
            if folded || !bad || !(first > small && second > small) {
                continue;
            }
            let (ti, oj) = (t as usize, other as usize);
            let (bp, pa, aq, qb) = (
                self.beyond[ti][(i + 1) % 3],
                self.beyond[ti][(i + 2) % 3],
                self.beyond[oj][(j + 1) % 3],
                self.beyond[oj][(j + 2) % 3],
            );
            self.corners[ti] = [a, q, p];
            self.corners[oj] = [q, b, p];
            self.beyond[ti] = [NONE, other, NONE];
            self.beyond[oj] = [NONE, NONE, t];
            self.link(t, 0, aq, a);
            self.link(t, 2, pa, p);
            self.link(other, 0, qb, q);
            self.link(other, 1, bp, b);
            stack.extend([(t, 0), (t, 2), (other, 0), (other, 1)]);
        }
    }

    /// Puts point `p` into the triangle it is in, looked for from the last one on.
    fn insert(&mut self, p: u32, file: &File) -> Option<()> {
        let at = self.at(p);
        let out = |mesh: &Self, t: u32| {
            let c = mesh.corners[t as usize].map(|i| mesh.at(i));
            (0..3).find(|&i| turn(c[i], c[(i + 1) % 3], at) < 0.0)
        };
        let mut t = self.last;
        let mut found = false;
        for step in 0..200 {
            let c = self.corners[t as usize].map(|i| self.at(i));
            // From another edge on each time, or it may go in a ring.
            let leave = (0..3).map(|i| (i + step) % 3).find(|&i| turn(c[i], c[(i + 1) % 3], at) < 0.0);
            match leave.map(|i| self.beyond[t as usize][i]) {
                None => {
                    found = true;
                    break;
                }
                Some(NONE) => break,
                Some(other) => t = other,
            }
        }
        if !found {
            if !file.burn(5 * self.corners.len()) {
                return None;
            }
            match (0..self.corners.len() as u32).find(|&t| out(self, t).is_none()) {
                Some(inside) => t = inside,
                // On no triangle, by rounding: the mesh does without it.
                None => return Some(()),
            }
        }
        file.burn(200);
        let ([a, b, c], [ab, bc, ca]) = (self.corners[t as usize], self.beyond[t as usize]);
        let n = self.corners.len() as u32;
        self.corners[t as usize] = [a, b, p];
        self.corners.extend([[b, c, p], [c, a, p]]);
        self.beyond[t as usize] = [ab, n, n + 1];
        self.beyond.extend([[NONE, n + 1, t], [NONE, t, n]]);
        self.link(n, 0, bc, b);
        self.link(n + 1, 0, ca, c);
        self.last = t;
        self.flip(vec![(t, 0), (n, 0), (n + 1, 0)], file);
        Some(())
    }
}
