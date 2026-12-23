//! Where a workpiece lies (`program.frame_origin_m`, `program.frame_turn_rad`): a path or program written in the
//! workpiece's own coordinates, moved and turned into the machine's (`program::read_with`). G54, KRL's `$BASE` and RAPID's
//! `\WObj` name such a frame and leave its values to the control, so the config gives them.

use crate::path::Piece;
use crate::program::{ProgramError, Run, rotation_axes};
use crate::rigid::{M3, V3, cross, dot, exp, log, matmul, mul, rpy, transpose};
use sim_core::{AxisInfo, Config, ConfigError};

/// The workpiece's frame in the machine's coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub origin: V3,
    pub turn: M3,
}

/// The frame on the axes of one machine.
struct Placing<'a> {
    frame: &'a Frame,
    /// Per axis that moves along x, y or z: its index and which.
    linear: Vec<(usize, usize)>,
    rotation: Option<[usize; 3]>,
    /// The axis that turns the tool about z, where that is all the frame turns, and by how much.
    about: Option<(usize, f64)>,
    /// The path's first, second and third direction (the first three axes; on two the third is their cross product), in
    /// whose terms `Piece::Arc` states its turn and plane.
    view: M3,
}

impl Frame {
    /// The config's, `None` without the keys. The turn is about the machine's x, then y, then z axis.
    pub fn of(cfg: &Config) -> Result<Option<Self>, ConfigError> {
        let three = |key: &str| -> Result<Option<V3>, ConfigError> {
            if cfg.get(key).is_err() {
                return Ok(None);
            }
            let found = <V3>::try_from(cfg.f64s(key)?).ok().filter(|v| v.iter().all(|x| x.is_finite()));
            found.map(Some).ok_or(ConfigError::Invalid(key.into()))
        };
        let (origin, turn) = (three("program.frame_origin_m")?, three("program.frame_turn_rad")?);
        Ok((origin.is_some() || turn.is_some())
            .then(|| Self { origin: origin.unwrap_or_default(), turn: rpy(turn.unwrap_or_default()) }))
    }

    /// `None` where the machine cannot follow: an axis that is none of x, y, z among the first three, or a frame that takes
    /// the path out of the directions the machine has.
    fn on(&self, axes: &[AxisInfo]) -> Option<Placing<'_>> {
        let which = |a: &AxisInfo| ["x", "y", "z"].iter().position(|id| *id == a.id).filter(|_| a.unit == "m");
        let linear: Vec<(usize, usize)> = axes.iter().enumerate().filter_map(|(i, a)| Some((i, which(a)?))).collect();
        let n = axes.len().min(3);
        if linear.is_empty() || (0..n.min(2)).any(|i| which(&axes[i]).is_none()) {
            return None;
        }
        let has = |k: usize| linear.iter().any(|(_, j)| *j == k);
        let gone = |k: usize| !has(k);
        if (0..3)
            .filter(|k| gone(*k))
            .any(|k| self.origin[k].abs() > 1e-9 || (0..3).filter(|j| has(*j)).any(|j| self.turn[k][j].abs() > 1e-9))
        {
            return None;
        }
        let unit = |k: usize| std::array::from_fn(|i| f64::from(u8::from(i == k)));
        let direction = |i: usize| axes.get(i).and_then(which).map(unit);
        let first: V3 = direction(0)?;
        let second = direction(1).unwrap_or(unit((which(&axes[0])? + 1) % 3));
        let third = direction(2).unwrap_or(cross(first, second));
        let flat = self.turn[2][2] > 1.0 - 1e-12;
        let turns = axes.iter().position(|a| a.id == "c" && a.unit == "rad").filter(|_| flat);
        Some(Placing {
            frame: self,
            linear,
            rotation: rotation_axes(axes),
            about: turns.map(|i| (i, self.turn[1][0].atan2(self.turn[0][0]))),
            view: transpose(&[first, second, third]),
        })
    }

    /// The pose `start` of the machine in the workpiece's coordinates, from which a program is read.
    pub fn start(&self, axes: &[AxisInfo], start: &[f64]) -> Result<Vec<f64>, ProgramError> {
        self.on(axes).map(|p| p.in_frame(start)).ok_or(ProgramError {
            line: 0,
            key: "program-error-frame",
            detail: axes.iter().map(|a| a.id).collect::<Vec<_>>().join(", "),
        })
    }

    /// `runs`, read from `start` in the workpiece's coordinates, in the machine's. A piece with another number of positions
    /// than the machine has axes stays as it is, for the planner to refuse.
    pub fn place(&self, axes: &[AxisInfo], start: &[f64], runs: &mut [Run]) {
        let Some(placing) = self.on(axes) else { return };
        let fits = |p: &Piece| {
            crate::path::piece_end(p).len() == start.len()
                && !matches!(p, Piece::Arc { centre, .. } if centre.len() != start.len() && centre.len() != 3)
        };
        if !runs.iter().flat_map(|run| &run.pieces).all(fits) {
            return;
        }
        let mut from = start.to_vec();
        for run in runs {
            for (i, piece) in run.pieces.iter_mut().enumerate() {
                let to = crate::path::piece_end(piece).clone();
                let placed = placing.piece(piece, &from);
                if let Some(cap) = run.caps.get_mut(i) {
                    *cap *= placing.stretch(piece, &from, &to);
                }
                (*piece, from) = (placed, to);
            }
            run.feed = run.feed.map(|f| run.caps.iter().copied().reduce(f64::max).unwrap_or(f));
        }
    }
}

impl Placing<'_> {
    fn point(&self, p: &[f64]) -> V3 {
        let mut v = [0.0; 3];
        self.linear.iter().filter(|(i, _)| *i < p.len()).for_each(|(i, k)| v[*k] = p[*i]);
        v
    }

    fn set(&self, p: &[f64], at: V3) -> Vec<f64> {
        let mut out = p.to_vec();
        self.linear.iter().filter(|(i, _)| *i < p.len()).for_each(|(i, k)| out[*i] = at[*k]);
        out
    }

    /// A pose turned by `turn` and `by` about the c axis, its place at `at`.
    fn pose(&self, p: &[f64], at: V3, turn: &M3, by: f64) -> Vec<f64> {
        let mut out = self.set(p, at);
        if let Some(r) = self.rotation.filter(|r| r.iter().all(|i| *i < p.len())) {
            let turned = log(&matmul(turn, &exp(r.map(|i| p[i]))));
            r.into_iter().zip(turned).for_each(|(i, v)| out[i] = v);
        }
        if let Some((i, _)) = self.about.filter(|(i, _)| *i < p.len()) {
            out[i] += by;
        }
        out
    }

    fn in_frame(&self, p: &[f64]) -> Vec<f64> {
        let back = transpose(&self.frame.turn);
        let v = self.point(p);
        let at = mul(&back, std::array::from_fn(|k| v[k] - self.frame.origin[k]));
        self.pose(p, at, &back, -self.about.map_or(0.0, |a| a.1))
    }

    fn out(&self, p: &[f64]) -> Vec<f64> {
        let v = mul(&self.frame.turn, self.point(p));
        let at = std::array::from_fn(|k| v[k] + self.frame.origin[k]);
        self.pose(p, at, &self.frame.turn, self.about.map_or(0.0, |a| a.1))
    }

    fn piece(&self, piece: &Piece, from: &[f64]) -> Piece {
        match piece {
            Piece::Line(to) => Piece::Line(self.out(to)),
            Piece::Spline(to) => Piece::Spline(self.out(to)),
            Piece::Arc { to, centre, clockwise, plane } => {
                // The turn's axis, about which it goes counterclockwise, turned with the frame and stated anew.
                let normal = plane.unwrap_or_else(|| self.normal(from, to, centre));
                let turns = if (dot(normal, viewed_from(normal)) < 0.0) == *clockwise { 1.0 } else { -1.0 };
                let placed = |n: V3| {
                    mul(&transpose(&self.view), mul(&self.frame.turn, mul(&self.view, n)))
                        .map(|v| if v.abs() < 1e-12 { 0.0 } else { v })
                };
                let axis = placed(normal.map(|v| v * turns));
                Piece::Arc {
                    to: self.out(to),
                    centre: self.set(centre, {
                        let v = mul(&self.frame.turn, self.point(centre));
                        std::array::from_fn(|k| v[k] + self.frame.origin[k])
                    }),
                    clockwise: dot(axis, viewed_from(axis)) < 0.0,
                    plane: plane.map(placed).or_else(|| (from.len() >= 3).then_some(axis)),
                }
            }
        }
    }

    /// The normal of an arc whose program states no plane, as `path::arc3` finds it, in the path's directions.
    fn normal(&self, from: &[f64], to: &[f64], centre: &[f64]) -> V3 {
        if from.len() < 3 {
            return [0.0, 0.0, 1.0];
        }
        let at = |p: &[f64]| -> V3 { std::array::from_fn(|k| p[k] - centre[k]) };
        let (a, b) = (at(from), at(to));
        let normal = cross(a, b);
        let size = |v: V3| dot(v, v).sqrt();
        if size(normal) > 1e-9 * size(a) * size(b) {
            return normal.map(|v| v / size(normal));
        }
        let flat = |i: usize| a[i].abs() < 1e-9 * size(a);
        if flat(2) {
            [0.0, 0.0, 1.0]
        } else if flat(1) {
            [0.0, 1.0, 0.0]
        } else {
            [1.0, 0.0, 0.0]
        }
    }

    /// How much longer a piece is in the machine's coordinates, in the planner's units, which count a rotation vector's
    /// radians with the metres: the two ends' vectors lie differently far apart once both are turned.
    fn stretch(&self, piece: &Piece, from: &[f64], to: &[f64]) -> f64 {
        let Some(r) = self.rotation else { return 1.0 };
        let apart = |a: &[f64], b: &[f64]| r.iter().map(|i| (b[*i] - a[*i]).powi(2)).sum::<f64>();
        let others = (0..from.len()).filter(|i| !r.contains(i));
        let mut place = others.map(|i| (to[i] - from[i]).powi(2)).sum::<f64>();
        if let Piece::Arc { centre, .. } = piece {
            // An arc's length from its chord: the shorter way round, which is a bound where it goes the longer.
            let radius = (0..3).map(|k| (from[k] - centre[k]).powi(2)).sum::<f64>().sqrt();
            place = (2.0 * radius * (place.sqrt() / (2.0 * radius)).clamp(0.0, 1.0).asin()).powi(2);
        }
        let (before, after) = (place + apart(from, to), place + apart(&self.out(from), &self.out(to)));
        if before > 0.0 { (after / before).sqrt() } else { 1.0 }
    }
}

/// The side `path` looks at an arc's plane from: +z, for a plane upright to it -y, for the y-z plane +x.
pub(crate) fn viewed_from(normal: V3) -> V3 {
    let size = dot(normal, normal).sqrt();
    if normal[2].abs() > 1e-9 * size {
        [0.0, 0.0, 1.0]
    } else if normal[1].abs() > 1e-9 * size {
        [0.0, -1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    }
}
