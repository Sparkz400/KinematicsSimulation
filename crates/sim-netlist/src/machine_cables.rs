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
    fn rides(&self, kk: usize) -> Vec<bool> {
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
        match order[..] {
            [] => along(&plugs, &edge, out),
            _ => self.chained(&plugs, &order, q, &edge, out),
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
    fn chained(&self, plugs: &[Plug], order: &[usize], q: &[f64], edge: &Edge, out: &mut Vec<Part>) {
        let x = q[order[0]];
        let count = |axis: usize| plugs.iter().filter(|p| self.rides(p.motor)[axis]).count();
        // Each cable has its lane, from the middle to either side.
        let lane = |k: usize, n: usize| LANE * (k as f64 - 0.5 * (n as f64 - 1.0));
        // Behind the beam and under the motor of a rack there; where something hangs down behind it, before it.
        let front = order.len() > 1;
        let (deep, top, bend, sign) = if front { (-0.21, -0.0465, 0.05, -1.0) } else { (0.16, -0.06, 0.04, 1.0) };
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
            edge.block("chain-arm", [x - 0.02, deep - 0.02, top + 0.0125], [x + 0.02, -0.1, top + 0.0205], out);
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
        // The chain of the axis across, beside its bar; clear of the tables that turn about its slider.
        let turns = self.direct.iter().flatten().any(|d| {
            matches!(d.kind, DirectKind::Rotary(_)) && order.get(1).is_some_and(|i| self.carriers(d.axis)[*i])
        });
        let beside = x + if turns { 0.18 } else { 0.085 };
        let mut upper: Vec<V3> = Vec::new();
        if let Some(&second) =
            order.get(1).filter(|_| order.len() > 2 || plugs.iter().any(|p| self.rides(p.motor)[order[1]]))
        {
            let (y, half) = (q[second], 0.5 * self.stroke[second]);
            let across = edge.way([0.0, 1.0, 0.0]);
            let (under, over) = (0.032, 0.132);
            let long = self.stroke[second];
            let way = half + 0.04 + std::f64::consts::PI * 0.05;
            cable_chain(out, edge.put([beside, half, under]), edge.put([beside, y, under]), across, up, 0.05, way);
            edge.block("chain-tray", [beside - 0.02, 0.0, 0.0155], [beside + 0.02, long + 0.09, 0.0195], out);
            edge.block("chain-tray", [x + 0.04, -0.02, 0.015], [beside + 0.02, 0.0, 0.0195], out);
            // Held under the bar's end, below its belt.
            let ends = [long + 0.082, long + 0.09];
            edge.block("chain-tray", [x - 0.011, ends[0], -0.0149], [x + 0.011, ends[1], -0.011], out);
            edge.block("chain-tray", [x + 0.011, ends[0], -0.0149], [beside + 0.02, ends[1], -0.0125], out);
            edge.block("chain-tray", [beside - 0.02, ends[0], -0.0125], [beside + 0.02, ends[1], 0.0155], out);
            // From the slider out beside what rides up and down, up there and over the chain.
            let stands = x + if turns { 0.115 } else { 0.045 };
            edge.block("chain-arm", [x + 0.025, y - 0.025, -0.002], [stands + 0.01, y + 0.025, 0.006], out);
            edge.block("chain-arm", [stands, y - 0.025, 0.006], [stands + 0.01, y + 0.025, 0.11], out);
            edge.block("chain-arm", [stands, y - 0.025, 0.11], [beside + 0.02, y + 0.025, 0.118], out);
            upper = vec![[beside, y - 0.07, over + 0.004], [beside, y, over]];
        }
        // The one of the axis up, beyond the tables: it hangs from a post on the slider across.
        let far = x - 0.32;
        let mut lifted: Option<[V3; 2]> = None;
        let mut arm = 0.0;
        if let (Some(&second), Some(&third)) = (order.get(1), order.get(2)) {
            let (y, z, half) = (q[second], q[third], 0.5 * self.stroke[third]);
            let fixed = [far, y - 0.04, half + 0.1];
            let moving = [far, y - 0.04, z + 0.1];
            let way = half + 0.03 + std::f64::consts::PI * 0.04;
            cable_chain(out, edge.put(fixed), edge.put(moving), scale(up, -1.0), edge.way([0.0, 1.0, 0.0]), 0.04, way);
            // In two steps over the motor behind the beam's end and its cable, beside what rides up and down.
            edge.block("chain-arm", [x - 0.055, y - 0.065, -0.008], [x - 0.025, y - 0.02, 0.0], out);
            edge.block("chain-arm", [x - 0.055, y - 0.065, 0.0], [x - 0.045, y - 0.02, 0.054], out);
            edge.block("chain-arm", [x - 0.088, y - 0.065, 0.046], [x - 0.055, y - 0.02, 0.054], out);
            edge.block("chain-arm", [x - 0.088, y - 0.065, 0.054], [x - 0.082, y - 0.02, 0.123], out);
            edge.block("chain-arm", [far - 0.02, y - 0.065, 0.115], [x - 0.088, y - 0.02, 0.123], out);
            edge.block("chain-arm", [far - 0.02, y - 0.065, 0.123], [far + 0.02, y - 0.053, half + 0.1], out);
            // From the motor under the table there, which nothing that turns comes to.
            let under =
                plugs.iter().filter(|p| self.rides(p.motor)[third]).min_by(|a, b| a.low[2].total_cmp(&b.low[2]));
            if let Some(motor) = under {
                let [low, high] = [0.02, 0.05].map(|by| motor.low[2] + by);
                arm = 0.5 * (low + high);
                let side = [y + 0.0525, y + 0.0625];
                edge.block("chain-arm", [far - 0.02, side[0], low], [far + 0.02, side[1], z + 0.1], out);
                edge.block("chain-arm", [far + 0.02, side[0], low], [x + 0.015, side[1], high], out);
                edge.block("chain-arm", [x - 0.015, motor.high[1], low], [x + 0.015, side[0], high], out);
            }
            lifted = Some([fixed, [far, y + 0.04, z + 0.1]]);
        }
        // The box's face with the connectors in it, held under the tray.
        let under = bed - 0.035;
        let wide = 0.01 * (plugs.len() as f64 - 1.0) + 0.015;
        let face = [[-0.022, deep - wide, under - 0.007], [-0.018, deep + wide, bed - 0.004]];
        edge.block("chain-tray", face[0], face[1], out);
        let (mut on_z, mut on_y, mut in_x) = (0, 0, 0);
        for (nth, p) in plugs.iter().enumerate() {
            let rides = self.rides(p.motor);
            let mut from = vec![p.off(0.0), p.off(0.05)];
            if let Some((way, behind)) = self.hollow(p, plugs, q, edge) {
                edge.cable(&way, out);
                from = behind.to_vec();
            }
            if let (Some([fixed, moving]), Some(true)) = (lifted, order.get(2).map(|i| rides[*i])) {
                let k = lane(on_z, count(order[2]));
                on_z += 1;
                let [a, d, u] = moving;
                if let [at, _, level] = from[1]
                    && at > far + 0.1
                {
                    if at > x {
                        // Round behind its own motor onto the chain's arm, along that one and over its end.
                        let on = d + 0.034;
                        from.extend([[at, on, level], [x + 0.02, on, arm], [far + 0.06, on, arm], [far, on, arm]]);
                        from.extend([[far, on, arm + 0.06], [far, on, u + 0.03], [a + k, on - 0.01, u + 0.08]]);
                    } else {
                        from.push([far + 0.035, d, level]);
                    }
                }
                from.extend([[a + k, d, u + 0.05], [a + k, d, u]]);
                edge.cable(&from, out);
                // Down the post, along the plate and before the slider to the next chain.
                let y = d - 0.04;
                from = vec![
                    [a + k, fixed[1], fixed[2]],
                    [a + k, fixed[1], fixed[2] + 0.04],
                    [a + 0.05, y - 0.045 + k, fixed[2] + 0.02],
                    [a + 0.05, y - 0.045 + k, 0.145],
                    [x - 0.12, y - 0.09 + k, 0.13],
                    [x - 0.075, y - 0.09 + k, 0.05],
                    [x + 0.03, y - 0.09 + k, 0.03],
                ];
            }
            if let (Some(&second), [before, end]) = (order.get(1), &upper[..])
                && rides[second]
            {
                let (y, k) = (q[second], lane(on_y, count(second)));
                on_y += 1;
                if from.len() == 2 {
                    let [a, d, u] = from[1];
                    if a < x - 0.02 {
                        // Round behind its own motor to the side the chain is on.
                        from.push([a, y + 0.07, u]);
                    }
                    let d = if d < y { d } else { d.max(y + 0.07) };
                    // Up first, as far as what rides on the axis up leaves room, then forward over the beam's edge.
                    let lifts = plugs.iter().filter(|p| order.get(2).is_some_and(|i| self.rides(p.motor)[*i]));
                    let room = lifts.map(|p| p.high[2]).fold(0.0, f64::min);
                    let side = x + if turns { 0.14 } else { 0.053 };
                    let under = u.max(room - 0.0095);
                    from.extend([[side, d, u], [side, d, under], [side, d - 0.04, under], [side, y - 0.07, under]]);
                    // Between the beam and the slider's bracket.
                    from.push([side, y - 0.075, -0.0095]);
                    from.push([side, y - 0.07, 0.1]);
                }
                from.extend([before, end].map(|p| [p[0] + k, p[1], p[2]]));
                edge.cable(&from, out);
                // From its other end over the belt along the beam and down before it.
                let half = 0.5 * self.stroke[second];
                let at = beside + k;
                from = vec![
                    [at, half, 0.032],
                    [at, half - 0.06, 0.025],
                    [at, 0.04, 0.025],
                    [at, 0.0, 0.055],
                    [at, -0.07, 0.055],
                    [at - 0.03, -0.17, 0.04],
                    [x - 0.03, -0.2, 0.01],
                ];
            } else if rides[order[0]] {
                let [_, d, u] = from[1];
                let k = LANE * nth as f64;
                if front {
                    from.extend([[x - 0.055, d, u], [x - 0.055, -0.13, -0.12]]);
                } else {
                    let (side, before) = (x - 0.05, 0.03);
                    let mut d = d;
                    if d < -0.3 {
                        // From the beam across: along under the bar.
                        from.extend([[side, d + 0.02, u], [side, d + 0.05, -0.03], [x - k, d + 0.1, -0.028 - k]]);
                        d = -0.1;
                        from.extend([[x - k, d, -0.028 - k], [side, -0.075, -0.028]]);
                    } else if d < 0.1 {
                        from.extend([[side, d - 0.02, u], [side, -0.055, -0.04], [side, -0.055, 0.0]]);
                    }
                    if d < 0.1 {
                        from.extend([[side, -0.055, before], [side, 0.0, before + 0.01], [side, 0.1, before]]);
                    } else {
                        from.push([side, d, u - 0.03]);
                    }
                    from.push([side, deep, -0.01]);
                }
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
                let [_, d, u] = from[1];
                from.extend([[-0.165, d, u], [-0.165, d - 0.03, -0.11], [-0.165, across - sign * 0.03, bed - 0.02]]);
            }
            from.extend([[-0.12, across, under], [-0.09, across, under], [-0.04, across, under]]);
            edge.cable(&from, out);
        }
    }

    /// The cable of a motor that turns with a table goes through that one's hollow shaft: its way into the table's face,
    /// and where it comes out beside the plug of the motor that turns the table. `None`: it does not turn.
    fn hollow(&self, p: &Plug, plugs: &[Plug], q: &[f64], edge: &Edge) -> Option<(Vec<V3>, [V3; 2])> {
        let own = self.direct[p.motor].as_ref().filter(|d| matches!(d.kind, DirectKind::Rotary(_)))?.axis;
        let body = self.bodies.iter().find(|b| b.rotaries.contains(&own))?;
        let outer = &body.rotaries[..body.rotaries.iter().position(|r| *r == own)?];
        let (&table, before) = outer.split_last()?;
        let turner = plugs.iter().find(|p| self.direct[p.motor].as_ref().is_some_and(|d| d.axis == table))?;
        let carried: Vec<bool> = (0..self.n()).map(|i| body.axes[i] && !body.rotaries.contains(&i)).collect();
        let axis = self.turned_by(before, q, self.turn[table]);
        let middle = self.scene_at(q, &carried);
        // Beside its own motor onto the face, whose middle the table's axis goes through 15 mm before the pivot.
        let past = cross(axis, self.turned_by(outer, q, self.turn[own]));
        let near = add(edge.put(p.off(0.04)), scale(past, 0.075));
        let up = dot(&sub(near, middle), &axis);
        let aside = sub(sub(near, middle), scale(axis, up));
        let aside = scale(aside, (0.12 / sim_core::draw::norm(aside).max(1e-9)).min(1.0));
        let entry = add(add(middle, aside), scale(axis, -0.015));
        let beside = cross(turner.out, edge.own(add(edge.at, axis)));
        let behind = [0.0, 0.05].map(|by| add(turner.off(by), scale(beside, 0.012)));
        Some((vec![p.off(0.0), p.off(0.04), edge.own(near), edge.own(entry)], behind))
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
