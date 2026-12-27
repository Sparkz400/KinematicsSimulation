//! The motors' cables of a netlist machine as a builder lays them: from a motor that rides on an axis through that axis' cable
//! chain, one chain after another down to the frame, and from a motor that stands along the frame; all to one junction box.
//! Only to be seen. [estimate] every size here: chains of 40 mm with bends of 40 and 50 mm, plates of 2.4 to 12 mm.

use super::*;
use sim_core::draw::{PLUG, V3, add, apply, cable_chain, hanging, motor_cable, scale, sub};

const DARK: [f32; 3] = [0.3, 0.32, 0.36];
/// From one cable to the next beside it in a chain or on a tray, m.
const LANE: f64 = 0.009;

/// The beam the cables come together at: where its axis stands at 0, and its frame ([along, depth, up], as `running`).
#[derive(Clone, Copy)]
pub(super) struct Edge {
    pub at: V3,
    pub frame: [[f64; 3]; 3],
    pub stroke: f64,
}

impl Edge {
    fn put(&self, p: V3) -> V3 {
        add(self.at, apply(&self.frame, p))
    }

    /// `p` as [along, depth, up].
    fn own(&self, p: V3) -> V3 {
        let d = sub(p, self.at);
        std::array::from_fn(|k| (0..3).map(|i| self.frame[i][k] * d[i]).sum())
    }

    fn way(&self, d: V3) -> V3 {
        apply(&self.frame, d)
    }

    /// A box between two corners in the beam's frame.
    fn block(&self, id: &'static str, a: V3, b: V3, out: &mut Vec<Part>) {
        let size = std::array::from_fn(|k| (b[k] - a[k]).abs());
        let middle = scale(add(a, b), 0.5);
        out.push(Part::new(id, Shape::Box { size }, self.put(middle), DARK).facing(self.frame).seen());
    }

    fn cable(&self, points: &[V3], out: &mut Vec<Part>) {
        let points: Vec<V3> = points.iter().map(|p| self.put(*p)).collect();
        motor_cable(out, &points);
    }
}

/// The bar of the axis across as `ConfigMachine::on_the_arm` lays on it: a frame that begins on it where its slider stands at
/// 0, the first beam's, and in it where the axis up stands along that beam.
#[derive(Clone, Copy)]
struct Arm<'a> {
    edge: &'a Edge,
    bar: Edge,
    column: f64,
    before: f64,
    rise: f64,
}

impl<'a> Arm<'a> {
    fn new(stack: &Stack, edge: &'a Edge, x: f64) -> Self {
        let bar = Edge { at: edge.put([x, stack.before, stack.rise]), ..*edge };
        Self { edge, bar, column: stack.beside, before: stack.before, rise: stack.rise }
    }
}

/// A motor's plug: where the cable comes out, and the way it does, in the beam's frame; and the motor's reach in it.
struct Plug {
    motor: usize,
    at: V3,
    out: V3,
    low: V3,
    high: V3,
}

impl Plug {
    fn off(&self, by: f64) -> V3 {
        add(self.at, scale(self.out, by))
    }
}

impl ConfigMachine {
    /// The axes that carry motor `kk`.
    pub(super) fn rides(&self, kk: usize) -> Vec<bool> {
        match &self.direct[kk] {
            Some(d) => {
                let mut on = self.carriers(d.axis);
                on[d.axis] |= matches!(d.kind, DirectKind::Rack(_) | DirectKind::Linear { .. });
                on
            }
            None => self.pulley_body[kk].map_or_else(|| vec![false; self.n()], |b| self.bodies[b].axes.clone()),
        }
    }

    /// The cables of `housings` (motor and its housing), all to `edge`; without a level beam to lead them along, or on axes that
    /// do not stand on it one square to the other, each hangs to there.
    pub(super) fn cables(&self, housings: &[(usize, Part)], q: &[f64], edge: Option<Edge>, out: &mut Vec<Part>) {
        let level = edge.filter(|e| e.frame.iter().all(|row| row[2] == row[2].round()) && e.frame[2][2] == 1.0);
        let Some((edge, order)) = level.and_then(|e| Some((e, self.stacked(housings, &e)?))) else {
            return self.hang(housings, q, edge, out);
        };
        let plugs: Vec<Plug> = housings.iter().filter_map(|(kk, h)| plug(*kk, h, &edge)).collect();
        match (&order[..], &self.stack) {
            ([], _) => along(&plugs, &edge, out),
            ([_], _) => self.chained(&plugs, &order, q, &edge, None, out),
            (_, Some(stack)) if stack.before > 0.0 => {
                self.chained(&plugs, &order, q, &edge, Some(Arm::new(stack, &edge, q[order[0]])), out);
            }
            _ => self.hang(housings, q, Some(edge), out),
        }
    }

    /// The straight axes that carry motors, from the frame on: the beam's own, one across it and one up, as far as there are.
    /// `None`: others.
    fn stacked(&self, housings: &[(usize, Part)], edge: &Edge) -> Option<Vec<usize>> {
        let straight = |i: usize| self.dirs[i].iter().any(|d| *d != 0.0);
        let mut ridden: Vec<usize> =
            (0..self.stroke.len()).filter(|&i| straight(i) && housings.iter().any(|h| self.rides(h.0)[i])).collect();
        ridden.sort_by_key(|&i| self.carriers(i).iter().filter(|c| **c).count());
        let stands = |(k, i): (usize, &usize)| {
            let own = std::array::from_fn::<f64, 3, _>(|j| (0..3).map(|l| edge.frame[l][j] * self.dirs[*i][l]).sum());
            k < 3 && (own[k] - 1.0).abs() < 1e-9
        };
        ridden.iter().enumerate().all(stands).then_some(ridden)
    }

    /// A chain for each of the axes `order`, and what is fixed led round the beam's end into the same box.
    fn chained(&self, plugs: &[Plug], order: &[usize], q: &[f64], edge: &Edge, arm: Option<Arm>, out: &mut Vec<Part>) {
        let x = q[order[0]];
        let count = |axis: usize| plugs.iter().filter(|p| self.rides(p.motor)[axis]).count();
        // Each cable has its lane, from the middle to either side.
        let lane = |k: usize, n: usize| LANE * (k as f64 - 0.5 * (n as f64 - 1.0));
        // Behind the beam and under the motor of a rack there; where something hangs down behind it, before it.
        let front = arm.is_some();
        let (deep, top, bend, sign) = if front { (-0.075, -0.0465, 0.05, -1.0) } else { (0.16, -0.06, 0.04, 1.0) };
        let low = top - 2.0 * bend;
        let (up, ahead) = (edge.way([0.0, 0.0, 1.0]), edge.way([1.0, 0.0, 0.0]));
        let half = 0.5 * edge.stroke;
        let end = edge.stroke + 0.1;
        let bed = low - 0.0125;
        cable_chain(
            out,
            edge.put([half, deep, low]),
            edge.put([x, deep, low]),
            ahead,
            up,
            bend,
            half + 0.04 + std::f64::consts::PI * bend,
        );
        edge.block("chain-tray", [-0.1, deep - 0.03, bed - 0.004], [end, deep + 0.03, bed], out);
        if front {
            // The tray on a bar under the beam at either end, the chain's end on a plate at the drive across the beam.
            for a in [-0.1, end - 0.015] {
                edge.block("chain-tray", [a, deep - 0.03, bed - 0.028], [a + 0.015, 0.1, bed - 0.004], out);
                edge.block("chain-tray", [a, 0.05, bed - 0.004], [a + 0.015, 0.1, -0.105], out);
            }
            // Up to the end of the bar across, before the belt.
            let foot = top + 0.0125;
            let reach = arm.map_or(0.0, |a| a.rise) + 0.011;
            edge.block("chain-arm", [x - 0.02, deep - 0.02, foot], [x + 0.02, -0.045, foot + 0.008], out);
            edge.block("chain-arm", [x - 0.02, -0.053, foot + 0.008], [x + 0.02, -0.045, reach], out);
        } else {
            edge.block("chain-tray", [-0.1, 0.11, bed - 0.004], [end, 0.116, top], out);
            // At the side of the drive behind the beam: what runs along the bar across passes under and before it.
            if let Some(motor) = plugs.iter().find(|p| p.at[1] > 0.0 && self.rides(p.motor)[order[0]]) {
                let (side, foot) = (motor.high[0], top + 0.0125);
                edge.block("chain-arm", [x - 0.02, deep - 0.02, foot], [side + 0.008, deep + 0.02, foot + 0.008], out);
                let high = 0.5 * (motor.low[2] + motor.high[2]);
                edge.block("chain-arm", [side, deep - 0.02, foot + 0.008], [side + 0.008, deep + 0.02, high], out);
            }
        }
        let on_x = count(order[0]);
        let into = |k: usize| {
            let d = deep + lane(k, on_x);
            [[x - 0.05, d, top + 0.004], [x, d, top]]
        };
        let upper = arm.map(|a| self.on_the_arm(plugs, order, q, &a, out));
        // The box's face with the connectors in it, held under the tray.
        let under = bed - 0.035;
        let wide = 0.01 * (plugs.len() as f64 - 1.0) + 0.015;
        let face = [[-0.022, deep - wide, under - 0.5 * PLUG[2]], [-0.018, deep + wide, bed - 0.004]];
        edge.block("chain-tray", face[0], face[1], out);
        // What stands off behind the beam (a table under the workpiece) stands on a bar from it, under all that rides over.
        let off = plugs
            .iter()
            .find(|p| p.low[1] > 0.3 && !self.rides(p.motor)[order[0]] && self.hollow(p, plugs, q, edge).is_none());
        let foot = off.map(|p| {
            let [a, d] = [0, 1].map(|k| 0.5 * (p.low[k] + p.high[k]));
            let (a, u) = (a.max(0.08), (p.low[2] - 0.01).min(-0.26));
            edge.block("strut", [a - 0.02, 0.055, u - 0.04], [a + 0.02, d + 0.035, u], out);
            edge.block("strut", [a - 0.02, 0.055, u], [a + 0.02, 0.095, -0.105], out);
            edge.block("bracket", [a - 0.03, d - 0.035, u], [a + 0.03, d + 0.035, p.low[2]], out);
            [a, d, u]
        });
        let mut in_x = 0;
        for (nth, p) in plugs.iter().enumerate() {
            let rides = self.rides(p.motor);
            let mut from = vec![p.off(0.0), p.off(0.05)];
            if let Some((way, behind)) = self.hollow(p, plugs, q, edge) {
                edge.cable(&way, out);
                from = behind.to_vec();
            }
            if let (Some(on_it), true) = (&upper, rides[order[0]]) {
                from.clone_from(&on_it[in_x]);
                from.push([x - 0.07, deep, -0.01]);
            } else if rides[order[0]] {
                let [_, d, u] = from[1];
                let k = LANE * nth as f64;
                // Wider round the slider where the bar across leaves room over it.
                let wide = if self.stack.is_some_and(|s| s.rise > 0.0) { 0.025 } else { 0.0 };
                let (side, before) = (x - 0.05, 0.03 + wide);
                let mut d = d;
                let rail = self.direct[p.motor].as_ref().zip(self.rails()).filter(|(m, _)| m.side != 0.0);
                if let Some(near) = rail.map(|(_, [near, far])| near - far).filter(|near| d < *near) {
                    // From outside the first beam: back beside its motor, over the slider, past the drive of the axis
                    // across and along under the bar.
                    from.extend([[side, d + 0.02, u], [side, near - 0.03, before], [side, near + 0.04, before]]);
                    from.extend([[side, near + 0.08, -0.02], [side, near + 0.2, -0.028 - k]]);
                    d = -0.1;
                    from.extend([[x - k, near + 0.26, -0.028 - k], [x - k, d, -0.028 - k], [side, -0.075, -0.028]]);
                } else if d < -0.3 {
                    // From the beam across: along under the bar.
                    from.extend([[side, d + 0.02, u], [side, d + 0.05, -0.03], [x - k, d + 0.1, -0.028 - k]]);
                    d = -0.1;
                    from.extend([[x - k, d, -0.028 - k], [side, -0.075, -0.028]]);
                } else if d < 0.1 {
                    from.extend([[side, d - 0.05, u], [side, -0.055 - wide, -0.04], [side, -0.055 - wide, 0.0]]);
                }
                if d < 0.1 {
                    from.extend([[side, -0.055 - wide, before], [side, 0.0, before + 0.01], [side, 0.1, before]]);
                } else {
                    from.push([side, d, u - 0.03]);
                }
                from.push([side, deep, -0.01]);
            }
            // Along the tray to the beam's end and round it to the box under the tray.
            let across = deep + 0.02 * (nth as f64 - 0.5 * (plugs.len() as f64 - 1.0));
            if rides[order[0]] {
                from.extend(into(in_x));
                edge.cable(&from, out);
                let d = deep + lane(in_x, on_x);
                in_x += 1;
                from = vec![[half, d, low], [half - 0.06, d, bed + 0.005], [-0.1, d, bed + 0.005]];
                from.push([-0.145, d, bed - 0.02]);
            } else {
                let [a, d, u] = from[1];
                if let Some(foot) = foot.filter(|_| d > 0.3) {
                    // Down beside its motor, along the bar that carries it and under the beam.
                    let (k, on) = (LANE * nth as f64 - 0.01, foot[2] + 0.005);
                    from.extend([[a, d - 0.05, u], [a, d - 0.058, u - 0.09], [foot[0] + k, d - 0.09, on + 0.01]]);
                    from.extend([
                        [foot[0] + k, d - 0.13, on],
                        [foot[0] + k, 0.14, on],
                        [foot[0] + k, 0.107, on + 0.03],
                    ]);
                    from.extend([[foot[0] + k, 0.106, -0.15], [foot[0] - 0.03, 0.106, -0.116]]);
                    from.push([foot[0] - 0.06, 0.09 - k, -0.111]);
                    from.extend([[0.03, 0.08 - k, -0.111], [-0.04, 0.03, -0.15], [-0.07, -0.02, under]]);
                    from.extend([[-0.073, across + 0.02, under], [-0.06, across, under], [-0.04, across, under]]);
                    edge.cable(&from, out);
                    continue;
                }
                from.extend([[-0.165, d, u], [-0.165, d - 0.03, -0.11], [-0.165, across - sign * 0.03, bed - 0.02]]);
            }
            from.extend([[-0.12, across, under], [-0.09, across, under], [-0.04, across, under]]);
            edge.cable(&from, out);
        }
    }

    /// The chains of the axis across and of the one up with their trays and brackets, and the cables of all that rides on the
    /// first axis through them: each one's way from there on, as far as over the first slider, one after the other.
    fn on_the_arm(&self, plugs: &[Plug], order: &[usize], q: &[f64], arm: &Arm, out: &mut Vec<Part>) -> Vec<Vec<V3>> {
        let Arm { bar, column, .. } = arm;
        let (second, third) = (order[1], order.get(2).copied());
        let (y, long) = (q[second], self.stroke[second]);
        let half = 0.5 * long;
        let count = |axis: usize| plugs.iter().filter(|p| self.rides(p.motor)[axis]).count();
        let lane = |k: usize, n: usize| LANE * (k as f64 - 0.5 * (n as f64 - 1.0));
        let (up, ahead, across) = (bar.way([0.0, 0.0, 1.0]), [0.0, 0.0, -1.0], bar.way([0.0, 1.0, 0.0]));
        // The chain of the axis across lies beside its bar, on a tray from its motor's gearbox to the bar's end.
        const BESIDE: f64 = -0.066;
        let (under, over) = (0.032, 0.132);
        let way = half + 0.04 + std::f64::consts::PI * 0.05;
        cable_chain(out, bar.put([BESIDE, half, under]), bar.put([BESIDE, y, under]), across, up, 0.05, way);
        let mut block = |id: &'static str, a: V3, b: V3| bar.block(id, a, b, out);
        let ends = [long + 0.082, long + 0.09];
        let (near, wide) = (BESIDE + 0.02, BESIDE - 0.024);
        block("chain-tray", [wide, -0.065, 0.0155], [near, ends[1], 0.0195]);
        block("chain-tray", [wide, -0.065, -0.03], [-0.02, -0.04, -0.022]);
        block("chain-tray", [wide, -0.065, -0.022], [wide + 0.004, -0.04, 0.0155]);
        // Held under the bar's end, below its belt.
        block("chain-tray", [near, ends[0], -0.0149], [0.011, ends[1], -0.011]);
        block("chain-tray", [wide, ends[0], -0.0149], [near, ends[1], 0.0155]);
        // And a plate on the bar over the beam.
        block("chain-tray", [-0.046, 0.025 - arm.before, 0.011], [0.011, -0.165, 0.015]);
        // From the slider up beside the bar and over it, to the chain on one side and the axis up on the other.
        block("chain-arm", [-0.043, y - 0.025, -0.002], [-0.025, y + 0.025, 0.006]);
        block("chain-arm", [-0.043, y - 0.025, 0.006], [-0.035, y + 0.025, 0.11]);
        block("chain-arm", [BESIDE - 0.02, y - 0.025, 0.11], [(column - 0.037).max(near), y + 0.025, 0.118]);
        let back = if third.is_some() { 0.17 } else { 0.1 };
        block("chain-arm", [BESIDE - 0.02, y - back, 0.11], [near, y - 0.025, 0.118]);
        // Up beside the slider for what hangs from it on the other side.
        let hangs = |p: &&Plug| self.rides(p.motor)[second] && third.is_none_or(|i| !self.rides(p.motor)[i]);
        let own = |p: V3| bar.own(arm.edge.put(p));
        if plugs.iter().filter(hangs).any(|p| own(p.at)[2] < 0.1) {
            block("chain-arm", [0.025, y + 0.03, -0.004], [0.053, y + 0.075, 0.004]);
            block("chain-arm", [0.045, y + 0.04, 0.004], [0.053, y + 0.075, 0.11]);
            block("chain-arm", [0.0, y + 0.025, 0.11], [0.053, y + 0.075, 0.118]);
        }
        // The chain of the axis up hangs behind that one, from a post on the slider across.
        let post = third.map(|i| {
            let (z, high) = (q[i], 0.5 * self.stroke[i] + 0.1);
            let [a, b] = [column - 0.02, column + 0.02];
            block("chain-arm", [0.025, y - 0.17, 0.0], [b, y - 0.05, 0.008]);
            block("chain-arm", [0.025, y - 0.05, 0.0], [0.035, y - 0.03, 0.008]);
            block("chain-arm", [a, y - 0.17, 0.008], [b, y - 0.1625, high]);
            block("chain-arm", [near, y - 0.17, 0.11], [a, y - 0.15, 0.118]);
            block("chain-arm", [a + 0.005, y - 0.0575, z + 0.05], [b - 0.005, y - 0.025, z + 0.08]);
            block("chain-arm", [a, y - 0.0575, z + 0.05], [b, y - 0.05, z + 0.1]);
            (z, high)
        });
        if let Some((z, high)) = post {
            let way = 0.5 * self.stroke[order[2]] + 0.03 + std::f64::consts::PI * 0.04;
            let [fixed, moving] = [high, z + 0.1].map(|u| bar.put([*column, y - 0.15, u]));
            cable_chain(out, fixed, moving, ahead, across, 0.04, way);
        }
        let (mut on_z, mut on_y, mut ways) = (0, 0, Vec::new());
        for p in plugs {
            let rides = self.rides(p.motor);
            if !rides[order[0]] {
                continue;
            }
            let start = self.hollow(p, plugs, q, arm.edge).map_or_else(|| [p.off(0.0), p.off(0.05)], |(_, b)| b);
            let mut from: Vec<V3> = start.map(own).to_vec();
            if let (Some((z, high)), true) = (post, third.is_some_and(|i| rides[i])) {
                let k = lane(on_z, count(order[2]));
                on_z += 1;
                let [a, d, u] = from[1];
                let c = column + k;
                // From the head over its arm to before the axis up.
                if a > column + 0.05 {
                    from.push([0.5 * (a + column + 0.05), 0.5 * (d + y) - 0.015 + k, 0.5 * (u + z + 0.17) + 0.01]);
                }
                from.extend([[column + 0.05, y - 0.05 + k, z + 0.18], [c, y - 0.07, z + 0.16]]);
                from.extend([[c, y - 0.07, z + 0.13], [c, y - 0.07, z + 0.1]]);
                bar.cable(&from, out);
                // Down behind the post and along the plate to the next chain.
                from = vec![[c, y - 0.15, high], [c, y - 0.15, high + 0.035], [c, y - 0.18, high + 0.035]];
                from.extend([
                    [c, y - 0.18, high - 0.02],
                    [c - 0.01, y - 0.178, 0.17],
                    [column - 0.05, y - 0.165, 0.126],
                ]);
                from.extend([[column - 0.09, y - 0.16 + k, 0.124], [near, y - 0.158 + k, 0.124]]);
            }
            let lanes = [-0.013 - LANE * ways.len() as f64, 0.021];
            if rides[second] {
                let k = lane(on_y, count(second));
                on_y += 1;
                let at = BESIDE + k;
                if from.len() == 2 {
                    let [_, d, u] = from[1];
                    if u > 0.2 {
                        // Down along the bar of the axis up.
                        from = vec![from[0], own(p.off(0.02)), [column - 0.05, d, u - 0.05]];
                        from.extend([[column - 0.046, y, u - 0.12], [column - 0.046, y, 0.16], [0.03, y, 0.126]]);
                        from.extend([[-0.01, y - 0.01, 0.124], [-0.035, y - 0.05, 0.124]]);
                    } else {
                        from.extend([[0.08, d - 0.03, u + 0.01], [0.064, y + 0.07, 0.03], [0.064, y + 0.058, 0.08]]);
                        from.extend([
                            [0.066, y + 0.057, 0.135],
                            [0.03, y + 0.052, 0.133],
                            [0.0, y + 0.04, 0.126],
                            [-0.03, y - 0.02, 0.124],
                        ]);
                    }
                    from.push([at + 0.01, y - 0.09, 0.124]);
                } else {
                    from.push([at, y - 0.12, 0.124]);
                }
                from.extend([[at, y - 0.06, 0.128], [at, y, over]]);
                bar.cable(&from, out);
                from = vec![[at, half, under], [at, half - 0.06, 0.025], [at, 0.0, 0.025]];
                from.extend([[at + 0.01, -0.05, 0.027], [lanes[0], -0.11, 0.028]]);
            } else {
                // The drive's of the axis across, which hangs under the bar behind the beam.
                let [_, d, u] = from[1];
                from.extend([[-0.055, d, u], [-0.055, d - 0.09, u + 0.03], [-0.048, -0.13, -0.11]]);
                from.extend([[-0.042, -0.137, -0.04], [lanes[0], -0.145, 0.018]]);
            }
            // Along the plate over the beam, and over the first slider and the belt's clamp on it.
            let slider = -arm.before;
            from.extend([[lanes[0], -0.17, lanes[1]], [lanes[0], slider + 0.05, lanes[1]]]);
            from.extend([[lanes[0], slider + 0.01, 0.045], [lanes[0], slider - 0.03, 0.048]]);
            ways.push(from.into_iter().map(|p| arm.edge.own(bar.put(p))).collect());
        }
        ways
    }

    /// The cable of a motor that turns with a table goes through that one's hollow shaft: its way into the table's face,
    /// and where it comes out beside the plug of the motor that turns the table. `None`: it does not turn.
    fn hollow(&self, p: &Plug, plugs: &[Plug], q: &[f64], edge: &Edge) -> Option<(Vec<V3>, [V3; 2])> {
        let own = self.direct[p.motor].as_ref().filter(|d| matches!(d.kind, DirectKind::Rotary(_)))?.axis;
        let body = self.bodies.iter().find(|b| b.rotaries.contains(&own))?;
        let outer = &body.rotaries[..body.rotaries.iter().position(|r| *r == own)?];
        let (&table, before) = outer.split_last()?;
        let turner = plugs.iter().find(|p| self.direct[p.motor].as_ref().is_some_and(|d| d.axis == table))?;
        let turned = |v: V3| self.turned_by(outer, q, v);
        // Out along the outer one's axis, along its own motor and past the arm between them, onto the flange's face.
        let far = self.flange(table).off;
        let away = turned(scale(self.turn[table], self.flange(table).side));
        let along = turned(scale(self.turn[own], self.flange(own).side));
        let past = cross(away, along);
        let pivot = self.scene_at(q, &body.axes);
        let at =
            |a: f64, b: f64, c: f64| edge.own(add(pivot, add(add(scale(along, a), scale(past, b)), scale(away, c))));
        let beside = cross(turner.out, edge.own(add(edge.at, self.turned_by(before, q, self.turn[table]))));
        let behind = [0.0, 0.05].map(|by| add(turner.off(by), scale(beside, 0.012)));
        let way = [at(0.13, 0.05, far - 0.045), at(0.075, 0.06, far - 0.04), at(0.06, 0.06, far - 0.021)];
        Some(([vec![p.off(0.0), p.off(0.035)], way.to_vec()].concat(), behind))
    }

    /// Each cable from its plug to before the edge and on to it, hanging with slack enough for every pose where it rides along.
    fn hang(&self, housings: &[(usize, Part)], q: &[f64], edge: Option<Edge>, out: &mut Vec<Part>) {
        // Without a beam the box stands beside the machine.
        let (at, frame) =
            edge.map_or(([-0.2, 0.25, -0.12], sim_core::draw::UPRIGHT), |e| (e.put([0.15, 0.11, -0.06]), e.frame));
        for (row, (kk, housing)) in housings.iter().enumerate() {
            // Side by side, each connector square on the beam: with its middle half its length off it.
            let on = |out_by: f64| add(at, apply(&frame, [-0.03 * row as f64, out_by, 0.0]));
            let (edge, end) = (on(0.08), on(0.5 * PLUG[1]));
            let Shape::Box { size } = housing.shape else { continue };
            let plug =
                |out_by: f64| add(housing.pos, apply(&housing.rot, [0.0, 0.36 * size[1], 0.5 * size[2] + out_by]));
            let (from, over) = (plug(0.0), plug(0.05));
            // How much further from the edge it gets than it is now: over the travel of the axes it rides on.
            let rides = self.rides(*kk);
            let far = |to_end: bool| {
                let travel = |i: usize| if to_end { self.stroke[i] - q[i] } else { -q[i] };
                let there = (0..self.stroke.len())
                    .filter(|&i| rides[i])
                    .fold(over, |p, i| add(p, scale(self.dirs[i], travel(i))));
                sim_core::draw::norm(sub(there, edge))
            };
            let length = 1.08 * far(true).max(far(false)).max(sim_core::draw::norm(sub(over, edge)));
            let mut points = vec![from];
            points.extend(hanging(over, edge, length, 6));
            points.push(end);
            motor_cable(out, &points);
        }
    }
}

/// Where a motor's cable comes out, in the beam's frame.
fn plug(motor: usize, housing: &Part, edge: &Edge) -> Option<Plug> {
    let Shape::Box { size } = housing.shape else { return None };
    let at = add(housing.pos, apply(&housing.rot, [0.0, 0.36 * size[1], 0.5 * size[2]]));
    let out = edge.own(add(edge.at, apply(&housing.rot, [0.0, 0.0, 1.0])));
    let (middle, half) = (edge.own(housing.pos), edge.own(add(edge.at, housing.half_extent())));
    let half = half.map(f64::abs);
    Some(Plug { motor, at: edge.own(at), out, low: sub(middle, half), high: add(middle, half) })
}

/// Cables of motors that all stand: each along the beam's back to the box near its beginning, from the side its motor is on.
fn along(plugs: &[Plug], edge: &Edge, out: &mut Vec<Part>) {
    const BACK: f64 = 0.1155;
    let (from, to) = (0.08, 0.18);
    for (k, p) in plugs.iter().enumerate() {
        let near = p.at[0] < 0.13;
        let up = -0.05 - 0.02 * k as f64;
        let mut way = vec![p.off(0.0), p.off(0.05)];
        let [a, d, u] = way[1];
        if d < -0.2 {
            // Beside the bar that carries it, and under the beam.
            way.extend([
                [a, d + 0.04, -0.06],
                [a, 0.0, -0.09],
                [a, 0.03, -0.125],
                [a, 0.1, -0.125],
                [a + 0.02, 0.13, -0.11],
            ]);
        } else if d < 0.1 {
            way.push([a, 0.125, u.min(-0.08)]);
        }
        let side = if near { a.max(-0.07) } else { a.min(edge.stroke + 0.07) };
        way.push([side, BACK, up]);
        way.push([if near { from - 0.05 } else { to + 0.05 }, BACK, up]);
        way.push([if near { from } else { to }, BACK, up]);
        edge.cable(&way, out);
    }
}
