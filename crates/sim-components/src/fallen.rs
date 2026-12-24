//! A piece of a machine that has broken off: a rigid body, drawn by the machine it came from and no longer part of its
//! dynamics or its energy budget (what it took with it is the budget's row `fault`). It keeps the velocity its centre of mass
//! had and turns on at the spin it had, r = r0 + v0 t - g t^2 / 2, until it meets the floor, an obstacle or another part of the
//! machine. There it loses the speed into what it meets (a plastic impact at the point of contact, with Coulomb friction
//! `FRICTION`), so that it topples over an edge or onto its side and comes to lie. What it meets does not feel it: the push of a
//! falling piece on the machine is left out.

use crate::collision::Bodies;
use crate::rigid::{M3, V3, add, cross, dot, exp, log, matmul, mul};
use sim_core::{Capsule, Part, Shape};

/// Steel or aluminium sliding on a floor or on metal, [estimate].
const FRICTION: f64 = 0.4;
/// How deep a piece may stand in a part and still be pushed out of it, m: what it hung on overlaps it as drawn, deeper than
/// this, and lets it go.
const SKIN: f64 = 5e-3;
/// A piece lying on something stops rolling and rocking within about this time, s, [estimate]: a bar with joints at its ends does
/// not roll as a smooth round one does.
const SETTLES: f64 = 0.15;

/// The id its parts have in the scene.
pub const FALLEN_PART: &str = "fallen";

#[derive(Debug, Clone, PartialEq)]
pub struct Fallen {
    /// Its centre of mass, that centre's velocity, its turn since it came off (a rotation vector) and its spin.
    pub com: V3,
    pub velocity: V3,
    pub turn: V3,
    pub spin: V3,
    /// Its outline: segments from point to point as they lay round the centre of mass when it came off.
    pub outline: Vec<[V3; 2]>,
    /// Half its thickness round that line, m.
    pub radius: f64,
    pub floor: f64,
}

/// Where a piece touches something: the point from its centre of mass, the way out of it, and how deep it stands in it.
struct Contact {
    arm: V3,
    out: V3,
    depth: f64,
}

impl Fallen {
    /// The piece with the segments `outline` (scene frame), `radius` thick round them, coming off with its centre at
    /// `com`, moving at `velocity` and turning at `spin`; the floor is at the height `floor`.
    pub fn new(outline: &[[V3; 2]], com: V3, velocity: V3, spin: V3, [radius, floor]: [f64; 2]) -> Self {
        let from_com = |p: V3| std::array::from_fn(|i| p[i] - com[i]);
        let outline = outline.iter().map(|s| s.map(from_com)).collect();
        Self { com, velocity, turn: [0.0; 3], spin, outline, radius, floor }
    }

    /// A uniform bar between two points of given velocities; `size` its radius and the floor's height.
    pub fn bar(a: (V3, V3), b: (V3, V3), size: [f64; 2]) -> Self {
        let sub = |a: V3, b: V3| -> V3 { std::array::from_fn(|i| a[i] - b[i]) };
        let mean = |a: V3, b: V3| add(a, b).map(|x| 0.5 * x);
        let line = sub(b.0, a.0);
        let spin = cross(line, sub(b.1, a.1)).map(|w| w / dot(line, line));
        Self::new(&[[a.0, b.0]], mean(a.0, b.0), mean(a.1, b.1), spin, size)
    }

    /// Its segments where they are now.
    pub fn segments(&self) -> Vec<[V3; 2]> {
        let rot = exp(self.turn);
        self.outline.iter().map(|s| s.map(|p| add(self.com, mul(&rot, p)))).collect()
    }

    fn lowest(&self) -> f64 {
        self.segments().iter().flatten().map(|p| p[2] - self.radius).fold(self.com[2], f64::min)
    }

    /// `dt` seconds on under gravity `g`, among the obstacles and the machine's parts `around`: exact in free fall, the
    /// acceleration being constant.
    pub fn advance(&mut self, dt: f64, g: f64, around: &Bodies) {
        if self.velocity == [0.0; 3] && self.spin == [0.0; 3] && self.touching(around, 1e-6).len() > 1 {
            return;
        }
        self.com = add(self.com, self.velocity.map(|v| v * dt));
        self.com[2] -= 0.5 * g * dt * dt;
        self.velocity[2] -= g * dt;
        self.turn = log(&matmul(&exp(self.spin.map(|w| w * dt)), &exp(self.turn)));
        // (A piece that comes off below the floor, or rising from it, goes on up.)
        let below = self.floor - self.lowest();
        if below > 0.0 && self.velocity[2] <= 0.0 {
            self.com[2] += below;
        }
        // An end a hundredth of a millimetre up lies: else the two ends of a bar take turns in touching, and it never rests.
        let contacts = self.touching(around, 1e-5);
        if contacts.is_empty() {
            return;
        }
        self.meet(&contacts);
        if self.held(&contacts) {
            let left = (-dt / SETTLES).exp();
            (self.velocity, self.spin) = (self.velocity.map(|v| v * left), self.spin.map(|w| w * left));
            if dot(self.velocity, self.velocity) < 1e-6 && dot(self.spin, self.spin) < 1e-4 {
                (self.velocity, self.spin) = ([0.0; 3], [0.0; 3]);
            }
        }
        // What already leaves a part it started in goes by its speed, not by a jump.
        let leaves = |c: &&Contact| dot(add(self.velocity, cross(self.spin, c.arm)), c.out) > 1e-3;
        if let Some(deepest) = contacts.iter().filter(|c| !leaves(c)).max_by(|a, b| a.depth.total_cmp(&b.depth)) {
            self.com = add(self.com, deepest.out.map(|v| v * deepest.depth.max(0.0)));
        }
    }

    /// Where it touches the floor, an obstacle or a part of the machine, to within `near` m.
    fn touching(&self, around: &Bodies, near: f64) -> Vec<Contact> {
        let mut out = Vec::new();
        for [a, b] in self.segments() {
            for p in [a, b] {
                let depth = self.floor + self.radius - p[2];
                if depth > -near {
                    let arm = [p[0] - self.com[0], p[1] - self.com[1], self.floor - self.com[2]];
                    out.push(Contact { arm, out: [0.0, 0.0, 1.0], depth });
                }
            }
            let mut touch = |at: V3, on: V3, thick: f64| {
                let way: V3 = std::array::from_fn(|i| at[i] - on[i]);
                let apart = dot(way, way).sqrt();
                let depth = self.radius + thick - apart;
                if depth > -near && depth < SKIN && apart > 1e-9 {
                    let up = way.map(|v| v / apart);
                    let arm = std::array::from_fn(|i| on[i] + thick * up[i] - self.com[i]);
                    out.push(Contact { arm, out: up, depth });
                }
            };
            // A bar lies on a part with its ends or where it crosses the part's faces, or meets it at the nearest point.
            let point = |p: V3| Capsule { from: p, to: p, radius: 0.0 };
            let bar = Capsule { from: a, to: b, radius: 0.0 };
            let (low, high) = Capsule { radius: self.radius + near, ..bar }.extent();
            for part in &around.boxes {
                let (least, most) = part.extent();
                if (0..3).any(|i| low[i] > most[i] || high[i] < least[i]) {
                    continue;
                }
                let crossings = (0..3).flat_map(|i| [least[i], most[i]].map(|face| (face - a[i]) / (b[i] - a[i])));
                let crossings = crossings.filter(|t| (0.0..1.0).contains(t));
                let on_bar = |t: f64| -> V3 { std::array::from_fn(|i| a[i] + t * (b[i] - a[i])) };
                for spot in crossings.map(on_bar).chain([a, b]).map(point).chain([bar]) {
                    let (at, on, _) = spot.gap(part);
                    touch(at, on, 0.0);
                }
            }
            for part in &around.capsules {
                for spot in [bar, point(a), point(b)] {
                    let (at, on) = spot.nearest(part);
                    touch(at, on, part.radius);
                }
            }
        }
        out
    }

    /// Takes the speed into what it touches, by impulses at the contacts, one after the other until all are met, each held
    /// against sliding by the friction it can give. Per kilogram: the piece's mass cancels.
    fn meet(&mut self, contacts: &[Contact]) {
        let inverse = inverted(&self.inertia());
        let mut given = vec![(0.0, [0.0; 3]); contacts.len()];
        for _ in 0..12 {
            for (c, (push, rub)) in contacts.iter().zip(&mut given) {
                let speed = |piece: &Self| add(piece.velocity, cross(piece.spin, c.arm));
                let yields = |n: V3| 1.0 + dot(cross(mul(&inverse, cross(c.arm, n)), c.arm), n);
                let more = (*push - dot(speed(self), c.out) / yields(c.out)).max(0.0) - *push;
                *push += more;
                self.strike(&inverse, c.arm, c.out.map(|v| v * more));
                let v = speed(self);
                let along = dot(v, c.out);
                let slide: V3 = std::array::from_fn(|i| v[i] - along * c.out[i]);
                let fast = dot(slide, slide).sqrt();
                if fast > 1e-12 {
                    let stop = 1.0 / yields(slide.map(|v| v / fast));
                    let wanted: V3 = std::array::from_fn(|i| rub[i] - slide[i] * stop);
                    let most = FRICTION * *push / dot(wanted, wanted).sqrt().max(1e-300);
                    let held = wanted.map(|v| v * most.min(1.0));
                    self.strike(&inverse, c.arm, std::array::from_fn(|i| held[i] - rub[i]));
                    *rub = held;
                }
            }
        }
    }

    fn strike(&mut self, inverse: &M3, arm: V3, impulse: V3) {
        self.velocity = add(self.velocity, impulse);
        self.spin = add(self.spin, mul(inverse, cross(arm, impulse)));
    }

    /// Whether two of the contacts hold it up on either side of its centre of mass.
    fn held(&self, contacts: &[Contact]) -> bool {
        let up = |c: &&Contact| c.out[2] > 0.5;
        contacts.iter().filter(up).any(|a| {
            contacts.iter().filter(up).any(|b| {
                let across = [b.arm[0] - a.arm[0], b.arm[1] - a.arm[1]];
                let far2 = across[0] * across[0] + across[1] * across[1];
                let share = -(a.arm[0] * across[0] + a.arm[1] * across[1]) / far2.max(1e-12);
                let beside = (a.arm[0] * across[1] - a.arm[1] * across[0]).abs() / far2.max(1e-12);
                far2 > 1e-8 && (0.0..=1.0).contains(&share) && beside < 0.3
            })
        })
    }

    /// Its inertia about its centre of mass as it stands, per kilogram: bars of equal mass per length, `radius` thick.
    fn inertia(&self) -> M3 {
        let bars = self.segments();
        let long = |[a, b]: &[V3; 2]| (0..3).map(|i| (b[i] - a[i]).powi(2)).sum::<f64>().sqrt() + self.radius;
        let whole: f64 = bars.iter().map(long).sum();
        let mut out = [[0.0; 3]; 3];
        for bar in &bars {
            let share = long(bar) / whole;
            let middle: V3 = std::array::from_fn(|i| 0.5 * (bar[0][i] + bar[1][i]) - self.com[i]);
            let half: V3 = std::array::from_fn(|i| 0.5 * (bar[1][i] - bar[0][i]));
            // The integral over the bar of p p^T: its middle's, and a third of its half length's.
            let spread = dot(middle, middle) + dot(half, half) / 3.0;
            for (i, row) in out.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    let own = if i == j { spread + 0.5 * self.radius * self.radius } else { 0.0 };
                    *v += share * (own - middle[i] * middle[j] - half[i] * half[j] / 3.0);
                }
            }
        }
        out
    }

    pub fn draw(&self, parts: &mut Vec<Part>) {
        let bar = |[from, to]: [V3; 2]| {
            Part::new(FALLEN_PART, Shape::Segment { to, width: 2.0 * self.radius }, from, [0.55, 0.16, 0.12])
        };
        parts.extend(self.segments().into_iter().map(bar));
    }

    /// As plain numbers for `Machine::breakage`: 15, then six per segment.
    pub fn write(&self, out: &mut Vec<f64>) {
        out.push(self.outline.len() as f64);
        out.extend([self.com, self.velocity, self.turn, self.spin].concat());
        out.extend([self.radius, self.floor]);
        out.extend(self.outline.iter().flatten().flatten());
    }

    /// What `write` wrote, taken off the front of `from`; `None` where it is not one.
    pub fn read(from: &mut &[f64]) -> Option<Self> {
        let (head, rest) = from.split_at_checked(15)?;
        let (points, rest) = rest.split_at_checked(6 * head[0] as usize)?;
        *from = rest;
        let v = |at: usize| [head[at], head[at + 1], head[at + 2]];
        let outline = points.as_chunks::<6>().0.iter().map(|p| [[p[0], p[1], p[2]], [p[3], p[4], p[5]]]).collect();
        let [radius, floor] = [head[13], head[14]];
        Some(Self { com: v(1), velocity: v(4), turn: v(7), spin: v(10), radius, floor, outline })
    }
}

/// The inverse of a symmetric matrix that has one, by its cofactors.
fn inverted(m: &M3) -> M3 {
    let rows = [cross(m[1], m[2]), cross(m[2], m[0]), cross(m[0], m[1])];
    let whole = dot(m[0], rows[0]);
    rows.map(|r| r.map(|v| v / whole))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Aabb;

    const G: f64 = 9.81;

    /// By hand: a 1 m bar 20 mm thick, its middle line level at 2.01 m, moving sideways at 0.5 m/s and still in turn: after 0.5 s
    /// it has fallen 9.81 * 0.25 / 2 = 1.22625 m and gone 0.25 m, whatever the step; it reaches the floor, its line 10 mm over
    /// it, after sqrt(2 * 2 / 9.81) = 0.6386 s and lies there, 0.3193 m on: the blow of 6.26 m/s times the friction is more than
    /// the 0.5 m/s it goes along with.
    #[test]
    fn a_piece_falls_as_the_parabola_says_and_lies_on_the_floor() {
        let around = Bodies::default();
        let line = [[0.0, 0.0, 2.01], [1.0, 0.0, 2.01]];
        let mut piece = Fallen::new(&[line], [0.5, 0.0, 2.01], [0.5, 0.0, 0.0], [0.0; 3], [0.01, 0.0]);
        let dt = 1e-4;
        (0..5000).for_each(|_| piece.advance(dt, G, &around));
        assert!((piece.com[2] - (2.01 - 1.22625)).abs() < 1e-9, "{:?}", piece.com);
        assert!((piece.com[0] - 0.75).abs() < 1e-9);
        (0..5000).for_each(|_| piece.advance(dt, G, &around));
        assert!((piece.com[2] - 0.01).abs() < 2e-5 && (piece.com[0] - 0.8193).abs() < 1e-3, "{:?}", piece.com);
        let mut kept = Vec::new();
        piece.write(&mut kept);
        assert_eq!(Fallen::read(&mut &kept[..]), Some(piece));
    }

    /// A bar that lands on one end does not stay standing on it: it topples and lies on its side. By hand, the blow: a bar
    /// of length L, 45 degrees to the floor, whose lower end stops dead (friction 1 would hold it; 0.4 lets it slide, so the push is
    /// upright but for that) keeps turning; it is down within some tenths of a second, as any 1 m bar is.
    #[test]
    fn a_bar_that_lands_on_its_end_topples_over() {
        let up = 0.5f64.sqrt();
        let line = [[0.0, 0.0, 0.5], [up, 0.0, 0.5 + up]];
        let mut piece = Fallen::new(&[line], [0.5 * up, 0.0, 0.5 + 0.5 * up], [0.0; 3], [0.0; 3], [0.01, 0.0]);
        (0..30000).for_each(|_| piece.advance(1e-4, G, &Bodies::default()));
        let [a, b] = piece.segments()[0];
        assert!((a[2] - 0.01).abs() < 1e-4 && (b[2] - 0.01).abs() < 1e-4, "{a:?} {b:?}");
        assert!(piece.velocity == [0.0; 3] && piece.spin == [0.0; 3]);
        assert!(((0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt() - 1.0).abs() < 1e-9);
    }

    /// Dropped level across a 0.4 m wide table 0.5 m high, the bar comes to lie on it, 10 mm over its top; its middle 0.1 m
    /// beyond the table's edge it tips over, its end slides to the floor and it stays leaning on the edge: by hand, at 44 degrees the
    /// edge holds 0.50 of its weight, so the floor has to hold 0.34 of it sideways less what the edge's own friction takes, 0.14 at
    /// most, and gives up to 0.4 * 0.5 = 0.2; across a bar of the machine it comes to lean the same way, never
    /// inside it. A piece that starts deep in the part it hung on is let go.
    #[test]
    fn a_piece_meets_what_is_in_its_way() {
        let table = Aabb { centre: [0.0, 0.0, 0.25], size: [0.4, 0.4, 0.5] };
        let drop = |at: f64, around: &Bodies| {
            let line = [[at - 0.5, 0.0, 1.0], [at + 0.5, 0.0, 1.0]];
            let mut piece = Fallen::new(&[line], [at, 0.0, 1.0], [0.0; 3], [0.0; 3], [0.01, 0.0]);
            (0..40000).for_each(|_| piece.advance(1e-4, G, around));
            piece
        };
        let around = Bodies { boxes: vec![table], capsules: Vec::new() };
        let lies = drop(0.05, &around);
        assert!((lies.com[2] - 0.51).abs() < 1e-3 && lies.velocity == [0.0; 3], "{lies:?}");
        let off = drop(0.3, &around);
        assert!(off.lowest().abs() < 1e-3 && off.com[2] < 0.4 && off.velocity == [0.0; 3], "{off:?}");
        let arm = Capsule { from: [0.0, -1.0, 0.5], to: [0.0, 1.0, 0.5], radius: 0.03 };
        let around = Bodies { boxes: Vec::new(), capsules: vec![arm] };
        let over = drop(0.2, &around);
        let [from, to] = over.segments()[0];
        assert!(Capsule { from, to, radius: 0.01 }.gap_capsule(&arm) > -2e-3, "{over:?}");
        assert!(over.lowest().abs() < 1e-3 && over.velocity == [0.0; 3], "one end on the floor: {over:?}");
        // Through the arm's middle: it goes on down.
        let line = [[-0.5, 0.0, 0.5], [0.5, 0.0, 0.5]];
        let mut hung = Fallen::new(&[line], [0.0, 0.0, 0.5], [0.0; 3], [0.0; 3], [0.01, 0.0]);
        (0..1000).for_each(|_| hung.advance(1e-4, G, &around));
        assert!((hung.com[2] - (0.5 - 0.5 * G * 0.01)).abs() < 1e-6, "{hung:?}");
    }
}
