//! What the motors can do at the tool at one pose, as a body around it: how fast it can go, how hard it can be pushed off
//! and how hard it can push in every direction, and how stiff the drive trains hold it. The first three are polytopes: each
//! motor has a limit of its own, and what lies between two flats is what all keep to. The ellipse of the textbooks, which
//! takes the motors' limits as one sum of squares, lies inside and is told beside it. Turning is held apart from moving: a
//! coordinate that does not move the tool's point (its turn) is held still.

use crate::chain::{eigen, invert, solve};
use crate::disturb::jacobian;
use sim_core::Machine;
use std::f64::consts::TAU;

type V3 = [f64; 3];

/// The step of a central difference over a tool coordinate, m or rad.
const H: f64 = 1e-6;
/// Along two directions this close (the cosine of a step in the numbers) a motor tells the same.
const FLAT: f64 = 1e-9;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quantity {
    /// m/s, at each motor's highest speed.
    Velocity,
    /// m/s^2 from rest, at each motor's highest torque (`Limit`), its load held.
    Acceleration,
    /// N on the tool, at each motor's highest torque (`Limit`), its load held.
    Force,
    /// N/m, of the drive trains.
    Stiffness,
}

impl Quantity {
    pub const ALL: [Self; 4] = [Self::Velocity, Self::Acceleration, Self::Force, Self::Stiffness];

    pub fn unit(self) -> &'static str {
        match self {
            Self::Velocity => "m/s",
            Self::Acceleration => "m/s^2",
            Self::Force => "N",
            Self::Stiffness => "N/m",
        }
    }

    /// Its name's translation key.
    pub fn key(self) -> &'static str {
        match self {
            Self::Velocity => "ability-velocity",
            Self::Acceleration => "ability-acceleration",
            Self::Force => "ability-force",
            Self::Stiffness => "ability-stiffness",
        }
    }
}

/// What a motor gives: its highest speed (rad/s) and its highest torque at rest (N m); m/s and N of a linear motor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limit {
    pub speed: f64,
    pub torque: f64,
    /// What its gearbox and a screw, rack or worm behind it pass on while the motor drives: at its limit it pushes, or
    /// speeds up, the way its torque points.
    pub efficiency: f64,
    /// What turns before the teeth and so takes its torque without their loss: the rotor and the gearbox's input, kg m^2.
    pub rotor: f64,
    /// What its shaft attachments (`[[coupling]]`) add to its inertia, kg m^2 (kg).
    pub attached: f64,
}

impl Limit {
    /// The motor's torque for `torque` of a rigid train without loss, `turn` the motor's own acceleration in it.
    pub(crate) fn asks(&self, torque: f64, turn: f64) -> f64 {
        // At the edge of the reach the turn is not to be had: the loss is then taken on all of it.
        let turn = if turn.is_finite() { turn } else { 0.0 };
        let own = self.rotor * turn;
        // An attachment sits on the motor's shaft: it is not in `torque`, and no teeth take a loss of it.
        own + self.attached * turn + (torque - own) / self.efficiency
    }
}

/// How far each motor turns per unit of tool coordinate `j` at `pose`.
pub(crate) fn turns(machine: &dyn Machine, pose: &[f64], j: usize) -> Vec<f64> {
    let at = |h: f64| {
        let (mut pose, mut out) = (pose.to_vec(), vec![0.0; machine.motors().len()]);
        pose[j] += h;
        machine.inverse(&pose, &mut out);
        out
    };
    at(H).into_iter().zip(at(-H)).map(|(up, down)| (up - down) * 0.5 / H).collect()
}

/// The body of one quantity, in the 3D view's directions and its unit, from the tool's point.
#[derive(Debug, Clone, Default)]
pub struct Body {
    /// Its flats' corners in order round each; one flat where the tool moves in a plane alone, none where on a line.
    pub faces: Vec<Vec<V3>>,
    /// The ends of the line where the tool moves on one alone.
    pub line: Option<[V3; 2]>,
    /// The textbook's ellipsoid: its half axes.
    pub ellipse: Vec<V3>,
    /// Along x, y and z how far it reaches, the smaller of both ways; 0 where the tool cannot go that way.
    pub along: V3,
    /// The least and the most in any direction the tool can go.
    pub least: f64,
    pub most: f64,
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn scale(a: V3, f: f64) -> V3 {
    a.map(|v| v * f)
}

/// What bounds the body: `low <= row . x <= high`, x the free coordinates, and the point a set x stands for, `map x`.
struct Region {
    rows: Vec<(Vec<f64>, f64, f64)>,
    /// Per free coordinate where one of it goes.
    map: Vec<V3>,
}

impl Region {
    /// The corners: where as many bounds as there are coordinates meet and all others are kept.
    fn corners(&self) -> Vec<V3> {
        let (p, n) = (self.map.len(), self.rows.len());
        let mut out: Vec<V3> = Vec::new();
        let mut pick: Vec<usize> = (0..p).collect();
        if p == 0 || n < p {
            return out;
        }
        let size = |row: &[f64]| row.iter().map(|v| v.abs()).fold(0.0, f64::max);
        loop {
            // Each row to size 1, so that a motor on metres and one on radians meet alike.
            let scales: Vec<f64> = pick.iter().map(|&k| size(&self.rows[k].0)).collect();
            if scales.iter().all(|s| *s > 0.0) {
                let m: Vec<f64> =
                    pick.iter().zip(&scales).flat_map(|(&k, s)| self.rows[k].0.iter().map(move |v| v / s)).collect();
                for signs in 0..1usize << p {
                    let bound = |i: usize| {
                        let (_, low, high) = self.rows[pick[i]];
                        if signs >> i & 1 == 1 { high } else { low }
                    };
                    let b: Vec<f64> = (0..p).map(|i| bound(i) / scales[i]).collect();
                    let Some(x) = solve(&m, &b).filter(|x| x.iter().all(|v| v.is_finite())) else { break };
                    let kept = |(row, low, high): &(Vec<f64>, f64, f64)| {
                        let v: f64 = row.iter().zip(&x).map(|(r, x)| r * x).sum();
                        let slack = 1e-7 * (high - low);
                        v >= low - slack && v <= high + slack
                    };
                    if self.rows.iter().all(kept) {
                        out.push(std::array::from_fn(|i| x.iter().zip(&self.map).map(|(x, m)| x * m[i]).sum()));
                    }
                }
            }
            // The next choice of p of the n rows.
            let Some(i) = (0..p).rev().find(|&i| pick[i] < n - p + i) else { break };
            pick[i] += 1;
            for j in i + 1..p {
                pick[j] = pick[j - 1] + 1;
            }
        }
        out
    }

    /// The half axes of the ellipsoid sum ((row . x) / reach)^2 <= 1 at the points: S = map Q^-1 map^T, its
    /// eigenvectors times the roots of its eigenvalues. Empty where the motors leave a coordinate free.
    fn ellipse(&self) -> Vec<V3> {
        let p = self.map.len();
        let mut q = vec![0.0; p * p];
        for (row, low, high) in &self.rows {
            let reach = 0.5 * (high - low);
            for (i, j) in (0..p).flat_map(|i| (0..p).map(move |j| (i, j))) {
                q[i * p + j] += row[i] * row[j] / (reach * reach);
            }
        }
        invert(&q, p).map_or_else(Vec::new, |c| half_axes(&ellipsoid(&c, &self.map)))
    }
}

/// map C map^T, 3 by 3.
fn ellipsoid(c: &[f64], map: &[V3]) -> Vec<f64> {
    let p = map.len();
    let mut s = vec![0.0; 9];
    for (i, j) in (0..p).flat_map(|i| (0..p).map(move |j| (i, j))) {
        for (a, b) in (0..3).flat_map(|a| (0..3).map(move |b| (a, b))) {
            s[a * 3 + b] += map[i][a] * c[i * p + j] * map[j][b];
        }
    }
    s
}

/// The eigenvectors of a symmetric 3 by 3 matrix, each as long as the root of its value.
fn half_axes(s: &[f64]) -> Vec<V3> {
    let (values, vectors) = eigen(s.to_vec(), 3);
    let most = values.iter().fold(0.0, |m: f64, v| m.max(*v));
    (0..3)
        .filter(|&k| values[k] > 1e-12 * most)
        .map(|k| std::array::from_fn(|i| vectors[i * 3 + k] * values[k].sqrt()))
        .collect()
}

/// The body round `points`: its flats, or what is left of it in a plane or on a line.
fn hull(points: Vec<V3>) -> Body {
    let most = points.iter().map(|p| dot(*p, *p).sqrt()).fold(0.0, f64::max);
    let mut body = Body { most, ..Body::default() };
    if !(most > 0.0 && most.is_finite()) {
        return body;
    }
    let near = 1e-6 * most;
    let mut corners: Vec<V3> = Vec::new();
    for p in points {
        if corners.iter().all(|c| dot(sub(p, *c), sub(p, *c)).sqrt() > near) {
            corners.push(p);
        }
    }
    // What the points span: a first line, a plane with it, a body with that.
    let unit = |v: V3| scale(v, 1.0 / dot(v, v).sqrt());
    let first =
        corners.iter().copied().max_by(|a, b| dot(*a, *a).total_cmp(&dot(*b, *b))).map(unit).unwrap_or_default();
    let off = |p: V3| sub(p, scale(first, dot(p, first)));
    let second = corners.iter().map(|p| off(*p)).max_by(|a, b| dot(*a, *a).total_cmp(&dot(*b, *b))).unwrap_or_default();
    if dot(second, second).sqrt() <= near {
        let ends = corners.iter().map(|p| dot(*p, first));
        let (low, high) = ends.fold((0.0f64, 0.0f64), |(l, h), v| (l.min(v), h.max(v)));
        body.line = Some([scale(first, low), scale(first, high)]);
        body.least = (-low).min(high);
        body.along = std::array::from_fn(|i| if first[i].abs() > 1.0 - FLAT { body.least } else { 0.0 });
        return body;
    }
    let up = cross(first, unit(second));
    let flat = corners.iter().all(|p| dot(*p, up).abs() <= near);
    // Each flat: a plane through three corners with all others on one side.
    let mut planes: Vec<(V3, f64)> = Vec::new();
    if flat {
        body.faces.push(ring(&corners, up));
        // Its edges bound it in its plane.
        let face = &body.faces[0];
        for (i, a) in face.iter().enumerate() {
            let n = unit(cross(sub(face[(i + 1) % face.len()], *a), up));
            planes.push((n, dot(n, *a)));
        }
    } else {
        let n = corners.len();
        for (i, j, k) in (0..n).flat_map(|i| (i + 1..n).flat_map(move |j| (j + 1..n).map(move |k| (i, j, k)))) {
            let normal = cross(sub(corners[j], corners[i]), sub(corners[k], corners[i]));
            let size = dot(normal, normal).sqrt();
            if size <= near * near {
                continue;
            }
            let mut normal = scale(normal, 1.0 / size);
            let mut at = dot(normal, corners[i]);
            let side = |s: f64| corners.iter().all(|c| s * (dot(normal, *c) - at) <= near);
            if !side(1.0) {
                if !side(-1.0) {
                    continue;
                }
                (normal, at) = (scale(normal, -1.0), -at);
            }
            if planes.iter().any(|(m, b)| dot(*m, normal) > 1.0 - 1e-9 && (b - at).abs() <= 2.0 * near) {
                continue;
            }
            planes.push((normal, at));
            let on: Vec<V3> = corners.iter().copied().filter(|c| (dot(normal, *c) - at).abs() <= near).collect();
            body.faces.push(ring(&on, normal));
        }
    }
    let reach = |dir: V3| {
        if flat && dot(dir, up).abs() > 1e-6 {
            return 0.0;
        }
        let far = planes.iter().filter(|(n, _)| dot(*n, dir) > 1e-12).map(|(n, at)| at / dot(*n, dir));
        far.fold(f64::INFINITY, f64::min).max(0.0)
    };
    body.along = std::array::from_fn(|i| {
        let dir: V3 = std::array::from_fn(|k| f64::from(u8::from(i == k)));
        reach(dir).min(reach(scale(dir, -1.0)))
    });
    // A flat's own normal is the way it lies nearest.
    body.least = planes.iter().map(|(_, at)| at.max(0.0)).fold(f64::INFINITY, f64::min);
    body
}

/// The corners of a flat in order round its middle.
fn ring(on: &[V3], normal: V3) -> Vec<V3> {
    let middle = scale(on.iter().fold([0.0; 3], |s, p| std::array::from_fn(|i| s[i] + p[i])), 1.0 / on.len() as f64);
    let first =
        on.iter().map(|p| sub(*p, middle)).max_by(|a, b| dot(*a, *a).total_cmp(&dot(*b, *b))).unwrap_or_default();
    let other = cross(normal, first);
    let angle = |p: &V3| dot(sub(*p, middle), other).atan2(dot(sub(*p, middle), first));
    let mut out = on.to_vec();
    out.sort_by(|a, b| angle(a).total_cmp(&angle(b)));
    out
}

/// The body of `quantity` at the tool pose `pose`, `limits` per motor. `None` where the tool's point is not known in the
/// 3D view, the machine is not there, or the motors do not bound it (a drive train without stiffness).
pub fn body(machine: &dyn Machine, pose: &[f64], limits: &[Limit], quantity: Quantity) -> Option<Body> {
    let (axes, motors) = (pose.len(), machine.motors().len());
    // Cables pull and do not push: what their motors hold at the tool is no body of torques alone.
    let cables = machine.tension_band().is_some() && matches!(quantity, Quantity::Force | Quantity::Acceleration);
    if limits.len() != motors || cables || machine.unreachable(pose, 0.0).is_some() {
        return None;
    }
    // How the tool's point moves with each coordinate; those that do not move it are held.
    let mut moved = Vec::new();
    for j in 0..axes {
        let at = |h: f64| {
            let mut pose = pose.to_vec();
            pose[j] += h;
            machine.scene_point(&pose)
        };
        let (up, down) = (at(H)?, at(-H)?);
        let column = scale(sub(up, down), 0.5 / H);
        // Rounded off to a millionth: a difference's noise is no direction.
        let column = column.map(|v| (v * 1e6).round() * 1e-6);
        if dot(column, column).sqrt() > 1e-5 {
            moved.push((j, column));
        }
    }
    let map: Vec<V3> = moved.iter().map(|(_, c)| *c).collect();
    let p = map.len();
    if p == 0 {
        return None;
    }
    let mut angle = vec![0.0; motors];
    machine.inverse(pose, &mut angle);
    if angle.iter().any(|a| !a.is_finite()) {
        return None;
    }
    let mut hold = vec![0.0; motors];
    machine.feedforward_torque(pose, &vec![0.0; axes], &mut hold);
    // What each motor gives to hold its load, and as `most` all it has.
    let held = |k: usize| limits[k].asks(hold[k], 0.0);
    let most = |k: usize| (-limits[k].torque - held(k), limits[k].torque - held(k));
    let bounded = |rows: Vec<Vec<f64>>| -> Vec<(Vec<f64>, f64, f64)> {
        rows.into_iter().enumerate().map(|(k, row)| (row, most(k).0, most(k).1)).collect()
    };
    let mut region = Region { rows: Vec::new(), map };
    match quantity {
        Quantity::Velocity => {
            // Each motor's turn per unit of each coordinate.
            let turns: Vec<Vec<f64>> = moved.iter().map(|(j, _)| turns(machine, pose, *j)).collect();
            let row = |k: usize| turns.iter().map(|turns| turns[k]).collect();
            region.rows = limits.iter().enumerate().map(|(k, l)| (row(k), -l.speed, l.speed)).collect();
        }
        Quantity::Acceleration => {
            let mut rows = vec![vec![0.0; p]; motors];
            let mut torque = vec![0.0; motors];
            for (c, (j, _)) in moved.iter().enumerate() {
                let mut acc = vec![0.0; axes];
                acc[*j] = 1.0;
                machine.feedforward_torque(pose, &acc, &mut torque);
                let turns = turns(machine, pose, *j);
                (0..motors).for_each(|k| rows[k][c] = limits[k].asks(torque[k] - hold[k], turns[k]));
            }
            region.rows = bounded(rows);
        }
        Quantity::Force => {
            // The directions the tool can go in: across them the guides hold it, not the motors.
            let ones: Vec<f64> = (0..p * p).map(|i| f64::from(u8::from(i % (p + 1) == 0))).collect();
            let span: Vec<V3> = half_axes(&ellipsoid(&ones, &region.map));
            let units: Vec<V3> = span.iter().map(|v| scale(*v, 1.0 / dot(*v, *v).sqrt())).collect();
            let j = jacobian(machine, &angle);
            // The torque that holds a force of 1 N along each: its work over each coordinate, over each motor's turn.
            let row = |k: usize| -> Vec<f64> {
                let torque = |u: &V3| moved.iter().map(|(a, c)| dot(*u, *c) * j[*a][k]).sum();
                units.iter().map(|u| limits[k].asks(torque(u), 0.0)).collect()
            };
            region.rows = bounded((0..motors).map(row).collect());
            region.map = units;
        }
        Quantity::Stiffness => return stiffness(machine, pose, &angle, &moved),
    }
    // A motor that cannot hold its load there has nothing left.
    if region.rows.iter().any(|(_, low, high)| !(*low <= 0.0 && *high >= 0.0 && high > low)) {
        return Some(Body::default());
    }
    // One that moves none of it bounds nothing.
    let most = region.rows.iter().flat_map(|(r, ..)| r.iter().map(|v| v.abs())).fold(0.0, f64::max);
    region.rows.retain(|(r, ..)| r.iter().any(|v| v.abs() > 1e-9 * most));
    let mut out = hull(region.corners());
    if out.most == 0.0 {
        return None;
    }
    out.ellipse = region.ellipse();
    Some(out)
}

/// The drive trains' stiffness at the tool: along a direction d the force over the way it gives in that direction,
/// 1 / (d . C d), with the compliance C = J c J^T of the trains' own (`Machine::axis_drive`, else each motor's train of
/// `Machine::trains`, k = (2 pi f)^2 J_load at the motor).
fn stiffness(machine: &dyn Machine, pose: &[f64], angle: &[f64], moved: &[(usize, V3)]) -> Option<Body> {
    let p = moved.len();
    let map: Vec<V3> = moved.iter().map(|(_, c)| *c).collect();
    let mut c = vec![0.0; p * p];
    if let Some(drive) = machine.axis_drive(pose) {
        for (i, j) in (0..p).flat_map(|i| (0..p).map(move |j| (i, j))) {
            c[i * p + j] = drive.compliance[moved[i].0][moved[j].0];
        }
    } else {
        let (trains, j) = (machine.trains(pose), jacobian(machine, angle));
        let (axes, motors) = (pose.len(), angle.len());
        let (mut hold, mut torque) = (vec![0.0; motors], vec![0.0; motors]);
        machine.feedforward_torque(pose, &vec![0.0; axes], &mut hold);
        for k in 0..motors {
            let train = trains.get(k).copied().flatten()?;
            let acc: Vec<f64> = (0..axes).map(|i| j[i][k]).collect();
            machine.feedforward_torque(pose, &acc, &mut torque);
            let load = train.load_share * (torque[k] - hold[k]);
            let stiff = (TAU * train.hz).powi(2) * load;
            if !(stiff > 0.0) {
                return None;
            }
            for (a, b) in (0..p).flat_map(|a| (0..p).map(move |b| (a, b))) {
                c[a * p + b] += j[moved[a].0][k] * j[moved[b].0][k] / stiff;
            }
        }
    }
    let s = ellipsoid(&c, &map);
    let soft = half_axes(&s);
    let gives: Vec<f64> = soft.iter().map(|v| dot(*v, *v)).collect();
    let (least, most) = gives.iter().fold((f64::INFINITY, 0.0f64), |(l, m), v| (l.min(*v), m.max(*v)));
    if !(most > 0.0 && least.is_finite()) {
        return None;
    }
    let at = |d: V3| -> f64 {
        let give: f64 = (0..3).flat_map(|a| (0..3).map(move |b| (a, b))).map(|(a, b)| d[a] * s[a * 3 + b] * d[b]).sum();
        // A way the trains do not go is the frame's and the guides', not theirs.
        let inside: f64 = soft.iter().map(|v| dot(*v, d).powi(2) / dot(*v, *v)).sum();
        if inside < 1.0 - 1e-6 { 0.0 } else { 1.0 / give }
    };
    let mut body = Body {
        along: std::array::from_fn(|i| at(std::array::from_fn(|k| f64::from(u8::from(i == k))))),
        least: 1.0 / most,
        most: 1.0 / least,
        ..Body::default()
    };
    let axes: Vec<V3> = soft.iter().map(|v| scale(*v, 1.0 / dot(*v, *v).sqrt())).collect();
    let point = |d: V3| scale(d, at(d));
    let on = |a: V3, b: V3, t: f64| -> V3 { std::array::from_fn(|i| a[i] * t.cos() + b[i] * t.sin()) };
    const ROUND: usize = 24;
    match axes[..] {
        [a] => body.line = Some([scale(point(a), -1.0), point(a)]),
        [a, b] => {
            body.faces.push((0..ROUND).map(|k| point(on(a, b, TAU * k as f64 / ROUND as f64))).collect());
        }
        [a, b, c] => {
            // A ball's strips, each of its points as far out as it is stiff there.
            let ball = |i: usize, k: usize| {
                let (t, u) = (std::f64::consts::PI * i as f64 / (ROUND / 2) as f64, TAU * k as f64 / ROUND as f64);
                point(on(c, on(a, b, u), t))
            };
            for (i, k) in (0..ROUND / 2).flat_map(|i| (0..ROUND).map(move |k| (i, k))) {
                body.faces.push(vec![ball(i, k), ball(i + 1, k), ball(i + 1, k + 1), ball(i, k + 1)]);
            }
        }
        _ => return None,
    }
    Some(body)
}

/// The two numbers in words: the way it is most and the one it is least of x, y and z, and how many times as much. `None`
/// where fewer than two of them count or they are the same to a twentieth.
pub fn compared(along: V3) -> Option<(usize, usize, f64)> {
    let ways = || (0..3).filter(|&i| along[i] > 0.0);
    let best = ways().max_by(|&a, &b| along[a].total_cmp(&along[b]))?;
    let worst = ways().min_by(|&a, &b| along[a].total_cmp(&along[b]))?;
    let times = along[best] / along[worst];
    (times > 1.05).then_some((best, worst, times))
}

/// Each motor's limit as its drive has it (`DriveParams`): the least of the motor's peak torque and of what its drive's
/// highest current (effects.drive_current_limit) and voltage give at rest, as the check motor-peak has it; the highest
/// speed it may turn at, its no-load speed where the voltage leaves it no torque there; and what its gearing passes on.
pub fn limits(sim: &crate::Sim) -> Vec<Limit> {
    let motors = 0..sim.machine.motors().len();
    let attached = &sim.control.plan_limits().attached;
    motors
        .map(|k| {
            let drive = sim.control.drive_params_of(k);
            let speed = if drive.max_speed > 0.0 { drive.max_speed } else { drive.no_load_speed };
            let speed = if drive.torque_curve(speed).1 > 0.0 { speed } else { speed.min(drive.no_load_speed) };
            let torque = drive.peak_torque.min(drive.torque_range(0.0).1);
            let gear = sim.control.plan_limits().gearbox.get(k).copied().flatten();
            let [_, rotor, _, efficiency] = gear.unwrap_or([1.0, 0.0, 0.0, 1.0]);
            let efficiency = efficiency * sim.machine.behind_gearbox_efficiency(k);
            Limit { speed, torque, rotor, efficiency, attached: attached.get(k).copied().unwrap_or(0.0) }
        })
        .collect()
}

/// The body in words: how the ways compare (`compared`) and which the tool cannot go here.
pub fn words(tr: &sim_core::Translations, quantity: Quantity, body: &Body) -> Vec<String> {
    const WAYS: [&str; 3] = ["x", "y", "z"];
    let mut out = Vec::new();
    if let Some((best, worst, times)) = compared(body.along) {
        let text = tr.tr(match quantity {
            Quantity::Velocity => "ability-velocity-compared",
            Quantity::Acceleration => "ability-acceleration-compared",
            Quantity::Force => "ability-force-compared",
            Quantity::Stiffness => "ability-stiffness-compared",
        });
        let text = text.replace("{ $times }", &format!("{times:.1}").replace('.', tr.tr("decimal-mark")));
        out.push(text.replace("{ $best }", WAYS[best]).replace("{ $worst }", WAYS[worst]));
    }
    let shut: Vec<&str> = (0..3).filter(|&i| body.along[i] == 0.0).map(|i| WAYS[i]).collect();
    if quantity == Quantity::Velocity && !shut.is_empty() {
        out.push(tr.tr_arg("ability-shut", &shut.join(", ")));
    }
    out
}
