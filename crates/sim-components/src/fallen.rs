//! A piece of a machine that has broken off: a rigid body in free fall, drawn by the machine it came from and no longer
//! part of its dynamics or its energy budget (what it took with it is the budget's row `fault`). It keeps the velocity
//! its centre of mass had and turns on at the spin it had, r = r0 + v0 t - g t^2 / 2, until its lowest point reaches the
//! floor, where it lies. It meets nothing on its way: not the machine, no obstacle.

use crate::rigid::{V3, add, exp, log, matmul, mul};
use sim_core::{Part, Shape};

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
    pub floor: f64,
}

impl Fallen {
    /// The piece with the segments `outline` (scene frame), coming off with its centre at `com`, moving at `velocity` and
    /// turning at `spin`; it lies once a point of it is at `floor`.
    pub fn new(outline: &[[V3; 2]], com: V3, velocity: V3, spin: V3, floor: f64) -> Self {
        let from_com = |p: V3| std::array::from_fn(|i| p[i] - com[i]);
        Self { com, velocity, turn: [0.0; 3], spin, outline: outline.iter().map(|s| s.map(from_com)).collect(), floor }
    }

    /// A uniform bar between two points of given velocities.
    pub fn bar(a: (V3, V3), b: (V3, V3), floor: f64) -> Self {
        let sub = |a: V3, b: V3| -> V3 { std::array::from_fn(|i| a[i] - b[i]) };
        let mean = |a: V3, b: V3| add(a, b).map(|x| 0.5 * x);
        let line = sub(b.0, a.0);
        let spin = crate::rigid::cross(line, sub(b.1, a.1)).map(|w| w / crate::rigid::dot(line, line));
        Self::new(&[[a.0, b.0]], mean(a.0, b.0), mean(a.1, b.1), spin, floor)
    }

    /// Its segments where they are now.
    pub fn segments(&self) -> Vec<[V3; 2]> {
        let rot = exp(self.turn);
        self.outline.iter().map(|s| s.map(|p| add(self.com, mul(&rot, p)))).collect()
    }

    fn lowest(&self) -> f64 {
        self.segments().iter().flatten().map(|p| p[2]).fold(self.com[2], f64::min)
    }

    /// `dt` seconds on under gravity `g`: exact, the acceleration being constant.
    pub fn advance(&mut self, dt: f64, g: f64) {
        if self.velocity == [0.0; 3] && self.lowest() <= self.floor {
            return;
        }
        self.com = add(self.com, self.velocity.map(|v| v * dt));
        self.com[2] -= 0.5 * g * dt * dt;
        self.velocity[2] -= g * dt;
        self.turn = log(&matmul(&exp(self.spin.map(|w| w * dt)), &exp(self.turn)));
        // (A piece that comes off below the floor, or rising from it, goes on up.)
        let below = self.floor - self.lowest();
        if below >= 0.0 && self.velocity[2] <= 0.0 {
            self.com[2] += below;
            (self.velocity, self.spin) = ([0.0; 3], [0.0; 3]);
        }
    }

    pub fn draw(&self, width: f64, parts: &mut Vec<Part>) {
        parts.extend(
            self.segments()
                .into_iter()
                .map(|[from, to]| Part::new(FALLEN_PART, Shape::Segment { to, width }, from, [0.55, 0.16, 0.12])),
        );
    }

    /// As plain numbers for `Machine::breakage`: 14, then six per segment.
    pub fn write(&self, out: &mut Vec<f64>) {
        out.push(self.outline.len() as f64);
        out.extend([self.com, self.velocity, self.turn, self.spin].concat());
        out.push(self.floor);
        out.extend(self.outline.iter().flatten().flatten());
    }

    /// What `write` wrote, taken off the front of `from`; `None` where it is not one.
    pub fn read(from: &mut &[f64]) -> Option<Self> {
        let (head, rest) = from.split_at_checked(14)?;
        let (points, rest) = rest.split_at_checked(6 * head[0] as usize)?;
        *from = rest;
        let v = |at: usize| [head[at], head[at + 1], head[at + 2]];
        let outline = points.as_chunks::<6>().0.iter().map(|p| [[p[0], p[1], p[2]], [p[3], p[4], p[5]]]).collect();
        Some(Self { com: v(1), velocity: v(4), turn: v(7), spin: v(10), floor: head[13], outline })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand: a 1 m bar level at 2 m, moving sideways at 0.5 m/s and still in turn: after 0.5 s it has fallen
    /// 9.81 * 0.25 / 2 = 1.22625 m and gone 0.25 m, whatever the step; it reaches the floor after sqrt(2 * 2 / 9.81) =
    /// 0.6386 s and lies there, 0.3193 m on.
    #[test]
    fn a_piece_falls_as_the_parabola_says_and_lies_on_the_floor() {
        let mut piece =
            Fallen::new(&[[[0.0, 0.0, 2.0], [1.0, 0.0, 2.0]]], [0.5, 0.0, 2.0], [0.5, 0.0, 0.0], [0.0; 3], 0.0);
        let dt = 1e-4;
        (0..5000).for_each(|_| piece.advance(dt, 9.81));
        assert!((piece.com[2] - (2.0 - 1.22625)).abs() < 1e-9, "{:?}", piece.com);
        assert!((piece.com[0] - 0.75).abs() < 1e-9);
        (0..5000).for_each(|_| piece.advance(dt, 9.81));
        assert!(piece.com[2].abs() < 1e-12 && (piece.com[0] - 0.8193).abs() < 1e-4, "{:?}", piece.com);
        let mut kept = Vec::new();
        piece.write(&mut kept);
        assert_eq!(Fallen::read(&mut &kept[..]), Some(piece));
    }
}
