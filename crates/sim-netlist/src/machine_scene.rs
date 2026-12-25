//! What a netlist machine looks like: the guides its axes run on, a slider per body, a drive per motor with what it
//! turns, the idlers and the belts round them.

use super::*;
use sim_core::draw::{
    M3, Motor, UPRIGHT, V3, about, add, apply, columns, compose, facing, hanging, mix, motor, motor_cable, scale, sub,
    transpose,
};

const MOTOR_COLOR: [f32; 3] = [0.9, 0.45, 0.1];
const STEEL: [f32; 3] = [0.75, 0.75, 0.78];

/// The frame of something that runs along `e`: its x along `e`, its y as near to the depth as it goes.
fn running(e: V3) -> M3 {
    let depth = if e[1].abs() < 0.9 { [0.0, 1.0, 0.0] } else { [-1.0, 0.0, 0.0] };
    let z = cross(e, depth);
    let z = scale(z, 1.0 / dot(&z, &z).sqrt());
    transpose(&[e, cross(z, e), z])
}

impl ConfigMachine {
    /// The axes that carry axis `i`: those that move a body that `i` does not move.
    fn carriers(&self, i: usize) -> Vec<bool> {
        let with = self.bodies.iter().filter(|b| b.axes[i]);
        // Of the bodies `i` moves, the one that moves with the fewest others rides on it alone.
        let Some(own) = with.min_by_key(|b| b.axes.iter().filter(|a| **a).count()) else {
            return vec![false; self.n()];
        };
        (0..self.n()).map(|j| j != i && own.axes[j] && self.bodies.iter().any(|b| b.axes[j] && !b.axes[i])).collect()
    }

    /// Which way a body stands: along the last straight axis that moves it, turned with the rotaries it rides on.
    fn stands(&self, body: &Body, q: &[f64]) -> M3 {
        let last = (0..self.stroke.len()).rev().find(|&i| body.axes[i] && self.dirs[i].iter().any(|d| *d != 0.0));
        let along = if body.rotaries.is_empty() { last.map_or(UPRIGHT, |i| running(self.dirs[i])) } else { UPRIGHT };
        let turned = columns(&along).map(|c| self.turned_by(&body.rotaries, q, c));
        transpose(&turned)
    }

    /// The frame a wheel of a belt in `plane` ([along, up, depth]) is drawn in: seen from the side its axis comes out at,
    /// along to the right and up up (`Part::lay_flat` where the belt lies flat).
    fn faces(plane: [usize; 3]) -> M3 {
        let unit = |k: usize| std::array::from_fn::<f64, 3, _>(|i| if i == k { 1.0 } else { 0.0 });
        let (along, up) = (unit(plane[0]), unit(plane[1]));
        transpose(&[along, cross(up, along), up])
    }

    /// How a wheel turns, seen as it is drawn (`faces`), per rad its belt runs along the section's route: +1
    /// counter-clockwise. For a pulley per rad of its own, for an idler per rad of its positive `speed`.
    fn seen_turning(&self, w: Waypoint) -> f64 {
        let runs = |sec: usize| self.route_waypoints(sec).contains(&w);
        let round = |clockwise: bool| if clockwise { -1.0 } else { 1.0 };
        match w {
            Waypoint::Pulley(kk) => {
                let sec = (0..self.sections.len()).find(|&sec| self.sections[sec].f[kk] != 0.0 && runs(sec));
                sec.map_or(-1.0, |sec| self.route_sense(sec, kk) * round(self.clockwise.0[kk]))
            }
            Waypoint::Idler(d) => {
                let sec = (0..self.sections.len()).find(|&sec| runs(sec));
                let fed = sec.and_then(|sec| Some((sec, (0..self.m()).find(|&kk| self.sections[sec].f[kk] != 0.0)?)));
                fed.map_or(-1.0, |(sec, kk)| self.route_sense(sec, kk) * round(self.clockwise.1[d]))
            }
            Waypoint::Body(_) => 0.0,
        }
    }

    /// What motor `kk` drives without a belt: its screw, its rack with the pinion that rides on it, its magnets with the
    /// forcer, or its table; and where the motor's label goes.
    fn direct_parts(&self, kk: usize, d: &Direct, q: &[f64], rotor: f64, out: &mut Scene) -> V3 {
        let shaft = rotor / self.ratio[kk];
        let geared = (self.ratio[kk] - 1.0).abs() > 1e-9;
        let housing = Motor {
            size: [0.07, 0.11, 0.07],
            gearbox: geared.then_some([0.032, 0.05]),
            rotor,
            reversed: true,
            color: MOTOR_COLOR,
        };
        if let DirectKind::Rotary(_) = d.kind {
            // At the bodies that ride on it, where there are some, turned with the rotaries outside it.
            let on = self.bodies.iter().find_map(|b| Some((b, b.rotaries.iter().position(|r| *r == d.axis)?)));
            let at = on.map_or_else(
                || self.pulley_scene_at(kk, q),
                |(b, _)| {
                    let carried: Vec<bool> = (0..self.n()).map(|i| b.axes[i] && i != d.axis).collect();
                    self.scene_at(q, &carried)
                },
            );
            let outer = on.map_or(&[][..], |(b, place)| &b.rotaries[..place]);
            let axis = self.turned_by(outer, q, self.turn[d.axis]);
            let rest = facing(scale(self.turn[d.axis], -1.0), [0.0, 0.0, 1.0]);
            let rot = transpose(&columns(&rest).map(|c| self.turned_by(outer, q, c)));
            let below = |depth: f64| add(at, scale(axis, -depth));
            // Its top under the bodies' middle, so that what stands on it stands on it.
            let disc = Shape::Cylinder { radius: 0.15, length: 0.04 };
            let mark = Shape::Box { size: [0.27, 0.004, 0.02] };
            out.parts.push(Part::new("table", disc, below(0.035), [0.55, 0.55, 0.6]).facing(rot).turned(q[d.axis]));
            out.parts.push(Part::new("index-mark", mark, below(0.0145), [0.1; 3]).facing(rot).turned(q[d.axis]));
            motor(&mut out.parts, Motor { reversed: false, ..housing }, &rot, below(0.055));
            return at;
        }
        let e = self.dirs[d.axis];
        let own = self.bodies.iter().filter(|b| b.axes[d.axis]).min_by_key(|b| b.axes.iter().filter(|a| **a).count());
        let moves = own.map_or_else(|| (0..self.n()).map(|i| i == d.axis).collect(), |b| b.axes.clone());
        // At a yawing gantry's side: across the bridge from where its across axis puts the carriage at 0.
        let side = |p: V3| match self.gantry.as_ref().and_then(|g| g.across.map(|a| (a, d.side - g.shift))) {
            Some((a, across)) if d.side != 0.0 => add(p, scale(self.dirs[a], across)),
            _ => p,
        };
        let at = |travel: f64| {
            let mut pose = q.to_vec();
            pose[d.axis] = travel;
            side(self.scene_at(&pose, &moves))
        };
        let (start, here, stroke) = (at(0.0), at(q[d.axis]), self.stroke[d.axis]);
        let frame = running(e);
        let from = |p: V3, off: V3| add(p, apply(&frame, off));
        match d.kind {
            DirectKind::Rack(_) => {
                // The rack stands with the guide, the pinion rolls on it with the carriage, the motor behind it.
                let r = d.lever.unwrap_or(0.03).abs();
                let bar = Shape::Box { size: [stroke + 0.2, 0.025, 0.02] };
                out.parts.push(Part::new("rack", bar, from(at(0.5 * stroke), [0.0, 0.04, -0.01]), STEEL).facing(frame));
                let centre = from(here, [0.0, 0.04, r]);
                let wheel = Shape::Cylinder { radius: r, length: 0.025 };
                out.parts.push(Part::new("pinion-gear", wheel, centre, [0.55, 0.55, 0.6]).facing(frame).turned(-shaft));
                motor(&mut out.parts, housing, &frame, from(centre, [0.0, 0.013, 0.0]));
                centre
            }
            DirectKind::Linear { .. } => {
                let track = Shape::Box { size: [stroke + 0.2, 0.05, 0.01] };
                let track = Part::new("magnet-track", track, from(at(0.5 * stroke), [0.0, 0.0, -0.042]), STEEL);
                out.parts.push(track.facing(frame));
                let forcer = Shape::Box { size: [0.14, 0.05, 0.02] };
                let forcer = Part::new(MOTOR_PART, forcer, from(here, [0.0, 0.0, -0.026]), MOTOR_COLOR);
                out.parts.push(forcer.facing(frame));
                here
            }
            _ => {
                // The nut goes along `e` as the rotor turns forwards: a right-handed screw then turns against `e`.
                let lead = std::f64::consts::TAU * d.lever.unwrap_or(0.0).abs();
                let radius = 0.01;
                let rot = facing(e, frame.map(|row| row[2]));
                let length = stroke + 0.17;
                let middle = add(start, scale(e, 0.5 * stroke));
                let screw = Shape::Screw { radius, length, lead: lead.max(0.001) };
                out.parts.push(Part::new("screw", screw, middle, STEEL).facing(rot).turned(shaft));
                let from = |along: f64| add(start, scale(e, along));
                let shaft_end = facing(scale(e, -1.0), frame.map(|row| row[2]));
                for along in [-0.09, stroke + 0.09] {
                    sim_core::draw::bearing_block(&mut out.parts, &rot, from(along), radius);
                }
                sim_core::draw::coupling(&mut out.parts, &rot, from(-0.12), 0.016, 0.04, shaft);
                motor(&mut out.parts, housing, &shaft_end, from(-0.14));
                from(-0.14)
            }
        }
    }

    /// The guides: a beam under each axis nothing carries, a bar the slider rides on along each that others carry. Gives a
    /// place on the back of the first beam, off its end where a drive sits, for the cables to end at, and the beam's frame.
    fn guides(&self, q: &[f64], out: &mut Scene) -> Option<(V3, M3)> {
        let mut edge = None;
        let mut beams: Vec<(V3, V3)> = Vec::new();
        for i in 0..self.stroke.len() {
            let e = self.dirs[i];
            // A rotary axis has no way of its own.
            if e.iter().all(|c| *c == 0.0) || !self.bodies.iter().any(|b| b.axes[i]) {
                continue;
            }
            let carried = self.carriers(i);
            let mut at = self.scene_at(q, &carried);
            if let Some(d) = self.direct.iter().flatten().find(|d| d.axis == i && d.side != 0.0)
                && let Some((g, a)) = self.gantry.as_ref().and_then(|g| Some((g, g.across?)))
            {
                at = add(at, scale(self.dirs[a], d.side - g.shift));
            }
            let (frame, stroke) = (running(e), self.stroke[i]);
            let put = |off: V3| add(add(at, scale(e, 0.5 * stroke)), apply(&frame, off));
            if carried.iter().any(|c| *c) {
                // Beside the screw where one runs through the slider.
                let screwed = self.direct.iter().flatten().any(|d| d.axis == i);
                let bar = Shape::Box { size: [stroke + 0.18, 0.022, 0.022] };
                let off = [0.0, 0.0, if screwed { 0.026 } else { 0.0 }];
                out.parts.push(Part::new("guide", bar, put(off), [0.62, 0.64, 0.68]).facing(frame));
                continue;
            }
            // Two sliders on one beam have it once.
            if beams.iter().any(|(p, d)| *d == e && *p == at) {
                continue;
            }
            beams.push((at, e));
            edge = edge.or(Some((put([0.15 - 0.5 * stroke, 0.11, -0.06]), frame)));
            if let Some(b) = self.beam.as_ref().filter(|b| b.axis == i) {
                // Bent as under the carriage's weight alone (`BeamMode`), its drop there as the scene asks for it: a simple
                // span's line under a load a from one end and c from the other, y(x) ~ c x (l^2 - c^2 - x^2) up to it.
                let (l, a, drop) = (b.span, b.start + q[i], q[self.n()]);
                let line = |x: f64| {
                    let (x, a) = if x <= a { (x, a) } else { (l - x, l - a) };
                    let c = l - a;
                    drop * x * (l * l - c * c - x * x) / (2.0 * a * a * c).max(1e-12)
                };
                let spot = |x: f64| sub(put([x - b.start - 0.5 * stroke, 0.075, -0.06]), [0.0, 0.0, line(x)]);
                const PIECES: usize = 24;
                let ends: Vec<V3> = (0..=PIECES).map(|k| spot(l * k as f64 / PIECES as f64)).collect();
                for p in ends.windows(2) {
                    let along = sim_core::draw::unit(sub(p[1], p[0]));
                    let bar = Shape::Box { size: [sim_core::draw::norm(sub(p[1], p[0])), 0.07, 0.09] };
                    let middle = scale(add(p[0], p[1]), 0.5);
                    let rot = running(along);
                    out.parts.push(Part::new("beam", bar, middle, [0.62, 0.64, 0.68]).facing(rot));
                    let rail = Shape::Box { size: [sim_core::draw::norm(sub(p[1], p[0])), 0.018, 0.02] };
                    let at = add(middle, apply(&rot, [0.0, -0.043, 0.038]));
                    out.parts.push(Part::new("rail", rail, at, STEEL).facing(rot).seen());
                }
                continue;
            }
            let bar = Shape::Box { size: [stroke + 0.2, 0.07, 0.09] };
            out.parts.push(Part::new("beam", bar, put([0.0, 0.075, -0.06]), [0.62, 0.64, 0.68]).facing(frame));
            let rail = Shape::Box { size: [stroke + 0.2, 0.018, 0.02] };
            out.parts.push(Part::new("rail", rail, put([0.0, 0.032, -0.022]), STEEL).facing(frame).seen());
        }
        edge
    }

    /// What carries the pulleys and idlers that stand across from the beams: a bar from the nearest beam to under each.
    fn struts(&self, q: &[f64], out: &mut Vec<Part>) {
        let beams: Vec<Part> = out.iter().filter(|p| p.id == "beam").cloned().collect();
        let pulleys = (0..self.m()).filter(|&kk| self.direct[kk].is_none() && self.pulley_body[kk].is_none());
        let idlers = self.idlers.iter().filter(|d| d.body.is_none());
        let wheels = pulleys.map(|kk| self.pulley_scene_at(kk, q)).chain(idlers.map(|d| self.idler_scene_at(d, q)));
        for at in wheels {
            let on = |b: &Part| {
                let (along, Shape::Box { size }) = (b.axes()[0], &b.shape) else { return b.pos };
                let half = 0.5 * size[0] - 0.02;
                add(b.pos, scale(along, dot(&sub(at, b.pos), &along).clamp(-half, half)))
            };
            let far = |p: &V3| (p[0] - at[0]).hypot(p[1] - at[1]);
            let Some(foot) = beams.iter().map(on).min_by(|a, b| far(a).total_cmp(&far(b))) else { continue };
            // Those on the beam's own ends sit on it.
            if far(&foot) > 0.2 && (foot[2] - at[2]).abs() < 0.1 {
                let way = sub([at[0], at[1], foot[2]], foot);
                let bar = Shape::Box { size: [sim_core::draw::norm(way), 0.04, 0.04] };
                let bar = Part::new("strut", bar, add(foot, scale(way, 0.5)), [0.62, 0.64, 0.68]);
                out.push(bar.facing(running(sim_core::draw::unit(way))).seen());
            }
        }
    }

    pub(super) fn draw(&self, s: &[f64], out: &mut Scene) {
        use std::f64::consts::TAU;
        let (n, m) = (self.n(), self.m());
        let bent = self.bent(s, out.exaggeration);
        let q = &bent[..];
        let (mut rotor, mut rotor_speed) = (vec![0.0; m], vec![0.0; m]);
        self.motor_state(s, &mut rotor, &mut rotor_speed);
        out.parts.clear();
        out.labels.clear();
        // The tool from where the rotaries' axes meet to its tip.
        if let Some(t) = &self.tcp {
            let pivot: Vec<bool> = (0..n).map(|i| t.axes.contains(&i)).collect();
            let from = self.scene_at(q, &pivot);
            let to = add(from, self.turned_by(&t.rotaries, q, t.tool));
            out.parts.push(Part::new("tool", Shape::Segment { to, width: 0.015 }, from, [0.85, 0.2, 0.2]));
        }
        // The cables end in a box on the beam; without one beside the machine.
        let edge = self.guides(q, out).unwrap_or(([-0.2, 0.25, -0.12], UPRIGHT));
        self.struts(q, &mut out.parts);
        for (b, body) in self.bodies.iter().enumerate() {
            let (at, shade) = (self.body_scene_at(body, q), 0.2 + 0.1 * b as f32);
            let slider = Shape::Box { size: [0.16, 0.05, 0.03] };
            let color = [shade, shade + 0.02, shade + 0.06];
            let mut rot = self.stands(body, q);
            // What leans turns about the level axis square to the way its tip goes.
            if let Some(l) =
                self.lean.as_ref().filter(|l| body.axes[l.axis] && l.lever_axis.is_none_or(|z| body.axes[z]))
            {
                let angle = out.exaggeration * tip_slope(l, q)[0] * self.leaning(s).0;
                rot = compose(&about(cross(self.dirs[l.axis], [0.0, 0.0, 1.0]), angle), &rot);
            }
            out.parts.push(Part::new("carriage", slider, at, color).facing(rot));
        }
        let mut housings = Vec::new();
        for kk in 0..m {
            let before = out.parts.len();
            let at = match &self.direct[kk] {
                Some(d) => self.direct_parts(kk, d, q, rotor[kk], out),
                None => {
                    let (at, w) = (self.pulley_scene_at(kk, q), Waypoint::Pulley(kk));
                    let pulley = if self.elastic { s[n + kk] } else { rotor[kk] / self.ratio[kk] };
                    let seen = self.seen_turning(w);
                    let mut parts = Vec::new();
                    let unit = Motor::geared(rotor[kk], seen < 0.0, MOTOR_COLOR);
                    drive_unit(&mut parts, [0.0, 0.0], 0.0, self.r[kk], seen * pulley, unit);
                    let faces = Self::faces(self.wheel_plane(w));
                    out.parts.extend(parts.into_iter().map(|p| p.carried(&faces, at)));
                    at
                }
            };
            housings.extend(out.parts[before..].iter().find(|p| p.id == MOTOR_PART).cloned().map(|h| (kk, h)));
            let linear = matches!(self.direct[kk], Some(Direct { kind: DirectKind::Linear { .. }, .. }));
            let (value, unit_key, decimals) = if linear {
                (rotor_speed[kk], "unit-m-per-s", 2)
            } else {
                (rotor_speed[kk] * 60.0 / TAU, "unit-rpm", 0)
            };
            out.labels.push(Label {
                pos: [at[0], at[1], at[2] + 0.11],
                owner_key: self.motors[kk].key,
                value,
                unit_key,
                decimals,
            });
        }
        // Once every motor stands: they go round them all.
        for (row, (kk, housing)) in housings.into_iter().enumerate() {
            // Side by side, each connector square on the beam: with its middle half its length off it.
            let on = |out_by: f64| add(edge.0, apply(&edge.1, [-0.03 * row as f64, out_by, 0.0]));
            self.cable(&housing, kk, [on(0.08), on(0.5 * sim_core::draw::PLUG[1])], q, out);
        }
        for (i, d) in self.idlers.iter().enumerate() {
            let w = Waypoint::Idler(i);
            let mut parts = Vec::new();
            idler(&mut parts, [0.0, 0.0], 0.0, d.radius, self.seen_turning(w) * dot(&d.speed, q) / d.radius);
            let (faces, at) = (Self::faces(self.wheel_plane(w)), self.idler_scene_at(d, q));
            out.parts.extend(parts.into_iter().map(|p| p.carried(&faces, at)));
        }
        if let Some(at) = self.far_idler() {
            let (w, mut parts) = (Waypoint::Pulley(0), Vec::new());
            // It runs with the motor's pulley, on an axle in the beam's end.
            let pulley = if self.elastic { s[n] } else { rotor[0] / self.ratio[0] };
            idler(&mut parts, [0.0, 0.0], 0.0, self.r[0], self.seen_turning(w) * pulley);
            let faces = Self::faces(self.wheel_plane(w));
            out.parts.extend(parts.into_iter().map(|p| p.carried(&faces, at)));
            let put = |along: f64, deep: f64| add(add(at, scale(self.dirs[0], along)), [0.0, deep, 0.0]);
            let holder = Shape::Box { size: [0.12, 0.012, 0.08] };
            let holder = Part::new("bracket", holder, put(-0.03, 0.046), [0.45, 0.47, 0.5]);
            out.parts.push(holder.facing(running(self.dirs[0])).seen());
        }
        let tensions = self.tensions(s);
        let pretension = self.belt.pretension.max(1.0);
        let shade = |t: f64| ((t - self.belt.pretension) / pretension).clamp(-1.0, 1.0) as f32;
        for belt in self.belts(q) {
            let mut run = 0.0;
            for (section, points) in belt {
                let mut along = vec![run];
                for p in points.windows(2) {
                    run += sim_core::draw::norm(sub(p[1], p[0]));
                    along.push(run);
                }
                let faces = Self::faces(self.plane(section));
                belt_through(&mut out.parts, &points, &along, &faces, 0.02, 0.04, |_| shade(tensions[section]));
            }
        }
        self.clamps(q, out);
        for (i, axis) in self.axes.iter().enumerate() {
            let moves: Vec<bool> = (0..n).map(|l| l <= i).collect();
            let at = self.scene_at(q, &moves);
            let (value, unit_key, decimals) =
                if axis.unit == "m" { (q[i], "unit-m", 3) } else { (q[i].to_degrees(), "unit-deg", 1) };
            out.labels.push(Label {
                pos: [at[0], at[1], at[2] + 0.16 + 0.06 * i as f64],
                owner_key: axis.key,
                value,
                unit_key,
                decimals,
            });
        }
        self.sway_scene(s, out);
    }

    /// The clamps that hold the belts' ends on the bodies: a block on the belt and a plate behind it up to the body.
    fn clamps(&self, q: &[f64], out: &mut Scene) {
        const RED: [f32; 3] = [0.85, 0.3, 0.2];
        for s in 0..self.sections.len() {
            let (route, line, plane) = (self.route_waypoints(s), self.belt_line(s, q), self.plane(s));
            for (w, at) in [(route.first(), line.first()), (route.last(), line.last())] {
                let (Some(Waypoint::Body(b)), Some(at)) = (w, at) else { continue };
                let faces = Self::faces(plane);
                let block = Part::new("clamp", Shape::Box { size: [0.03, 0.024, 0.012] }, *at, RED);
                out.parts.push(block.facing(faces).seen());
                let way = sub(self.body_scene_at(&self.bodies[*b], q), *at);
                let (along, up, deep) = (way[plane[0]], way[plane[1]], way[plane[2]]);
                let mut middle = *at;
                middle[plane[0]] += 0.5 * along;
                middle[plane[1]] += 0.5 * up;
                middle[plane[2]] += 0.013f64.min(deep.abs()).copysign(deep);
                let mut size = [0.0; 3];
                size[plane[0]] = along.abs().max(0.02);
                size[plane[1]] = up.abs().max(0.02);
                size[plane[2]] = 0.006;
                out.parts.push(Part::new("clamp", Shape::Box { size }, middle, RED).seen());
            }
        }
    }

    /// The belts as they run, each from a clamp on a body, where its teeth keep their place, over its sections and round the
    /// pulleys between them to its other end: the pieces, each with the section whose tension it is shaded by (round a pulley
    /// the one that comes onto it).
    fn belts(&self, q: &[f64]) -> Vec<Vec<(usize, Vec<V3>)>> {
        let clamped = |w: Option<&Waypoint>| matches!(w, Some(Waypoint::Body(_)));
        let mut left: Vec<(usize, Vec<V3>, bool)> = Vec::new();
        for i in 0..self.sections.len() {
            let (route, mut line) = (self.route_waypoints(i), self.belt_line(i, q));
            let mut starts = clamped(route.first());
            if !starts && clamped(route.last()) {
                line.reverse();
                starts = true;
            }
            left.push((i, line, starts));
        }
        left.extend(self.pulley_wraps(q).into_iter().map(|(section, wrap)| (section, wrap, false)));
        left.retain(|(_, line, _)| line.len() > 1);
        let meets = |a: V3, b: V3| sim_core::draw::norm(sub(a, b)) < 1e-6;
        let mut belts: Vec<Vec<(usize, Vec<V3>)>> = Vec::new();
        while !left.is_empty() {
            let first = left.iter().position(|(.., starts)| *starts).unwrap_or(0);
            let (section, mut line, _) = left.remove(first);
            // A belt that begins where the last one ended is another one: a hair apart, the app counts its teeth anew.
            if belts.last().and_then(|b| b.last()).is_some_and(|(_, l)| meets(l[l.len() - 1], line[0])) {
                line[0] = mix(line[0], line[1], 3e-6 / sim_core::draw::norm(sub(line[1], line[0])));
            }
            let mut belt = vec![(section, line)];
            loop {
                let line = &belt[belt.len() - 1].1;
                let end = line[line.len() - 1];
                let next = left.iter().position(|(_, l, _)| meets(l[0], end) || meets(l[l.len() - 1], end));
                let Some((section, mut line, _)) = next.map(|i| left.remove(i)) else { break };
                if !meets(line[0], end) {
                    line.reverse();
                }
                belt.push((section, line));
            }
            belts.push(belt);
        }
        belts
    }

    /// What each belt section pulls with at both its ends, what each drive without a belt pushes its axis with, and on each
    /// body what moves and carries it, all that touches it together.
    pub(super) fn arrows(&self, s: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let n = self.n();
        let (_, v) = self.positions(s);
        let bent = self.bent(s, 1.0);
        let q = &bent[..];
        let mut put = |pos, force, owner_key| out.push(sim_core::Arrow { pos, force, owner_key });
        for (i, tension) in self.tensions(s).into_iter().enumerate() {
            let line = self.belt_line(i, q);
            if let ([a, b, ..], [.., c, d]) = (&line[..], &line[..]) {
                put(*a, scale(sim_core::draw::unit(sub(*b, *a)), tension), "force-belt");
                put(*d, scale(sim_core::draw::unit(sub(*c, *d)), tension), "force-belt");
            }
        }
        let mut rates = vec![0.0; s.len()];
        self.derivatives(s, torque, &mut rates);
        let acc = &rates[self.vel()..self.vel() + n];
        let rigid = if self.elastic { Vec::new() } else { self.rigid_solve(s, torque).out };
        for (kk, d) in self.direct.iter().enumerate() {
            let Some(d) = d.as_ref().filter(|d| !matches!(d.kind, DirectKind::Rotary(_))) else { continue };
            let push = if self.elastic {
                let ((theta, w), u, at) = (self.output(s, kk), self.arm(s, kk), n + self.m() + kk);
                self.gear_torque(kk, s[at], s[self.vel() + at], theta, w, u).output
            } else {
                rigid[kk]
            };
            let moves = self.bodies.iter().filter(|b| b.axes[d.axis]);
            let own = moves.min_by_key(|b| b.axes.iter().filter(|a| **a).count());
            let key = if matches!(d.kind, DirectKind::Screw(_)) { "force-screw" } else { "force-drive" };
            if let Some(body) = own {
                put(self.body_scene_at(body, q), scale(self.dirs[d.axis], push), key);
            }
        }
        let (sway, sway_rate) =
            (self.sway_direction(), if self.frame.is_some() { rates[self.vel() + self.frame_at()] } else { 0.0 });
        let up = self.g_along.first().zip(self.g_across.first()).map_or(0.0, |(a, b)| a.hypot(*b));
        for body in &self.bodies {
            let mut a = add(self.body_curve(body, q, v), scale(sway, sway_rate));
            for (row, acc) in self.body_jacobian(body, q).iter().zip(acc) {
                a = add(a, scale(*row, *acc));
            }
            let m = self.body_mass(body);
            put(self.body_scene_at(body, q), scale(add(a, [0.0, 0.0, up]), m), "force-moved");
        }
    }

    /// The motor's cable from its plug to before the machine's edge and on to it, hanging with slack enough for every pose where
    /// it rides along.
    fn cable(&self, housing: &Part, kk: usize, [edge, end]: [V3; 2], q: &[f64], out: &mut Scene) {
        let Shape::Box { size } = housing.shape else { return };
        let plug = |out_by: f64| add(housing.pos, apply(&housing.rot, [0.0, 0.36 * size[1], 0.5 * size[2] + out_by]));
        let (from, over) = (plug(0.0), plug(0.05));
        // How much further from the edge it gets than it is now: over the travel of the axes it rides on.
        let rides: Vec<bool> = match &self.direct[kk] {
            Some(d) => {
                let mut on = self.carriers(d.axis);
                on[d.axis] |= matches!(d.kind, DirectKind::Rack(_) | DirectKind::Linear { .. });
                on
            }
            None => self.pulley_body[kk].map_or_else(|| vec![false; self.n()], |b| self.bodies[b].axes.clone()),
        };
        let far = |to_end: bool| {
            let travel = |i: usize| if to_end { self.stroke[i] - q[i] } else { -q[i] };
            let there =
                (0..self.stroke.len()).filter(|&i| rides[i]).fold(over, |p, i| add(p, scale(self.dirs[i], travel(i))));
            sim_core::draw::norm(sub(there, edge))
        };
        let length = 1.08 * far(true).max(far(false)).max(sim_core::draw::norm(sub(over, edge)));
        let mut points = vec![from];
        points.extend(hanging(over, edge, length, 6));
        points.push(end);
        motor_cable(&mut out.parts, &points);
    }

    /// The axes' places, one on a screw, rack or rotary drive off where its motor holds it `k` times as far as it is
    /// (`sim_core::draw::give`); and after them how far the beam hangs down under the carriage and the leaning body's tip is off
    /// along its axis, `k` times as far as they are: what `scene_at` draws the bodies at.
    fn bent(&self, s: &[f64], k: f64) -> Vec<f64> {
        let mut q = self.positions(s).0.to_vec();
        if self.elastic && k != 1.0 {
            let (mut rotor, mut speed) = (vec![0.0; self.m()], vec![0.0; self.m()]);
            self.motor_state(s, &mut rotor, &mut speed);
            for (kk, d) in self.direct.iter().enumerate() {
                let Some(d) = d.as_ref().filter(|d| !matches!(d.kind, DirectKind::Linear { .. })) else { continue };
                // More than one axis (a gantry's yaw) is a move of the whole, not of this one.
                let own = self.k[kk][d.axis];
                if own != 0.0 && self.k[kk].iter().filter(|v| **v != 0.0).count() == 1 {
                    q[d.axis] = sim_core::draw::give(rotor[kk] / self.ratio[kk] / own, q[d.axis], k);
                }
            }
        }
        let q = &q[..];
        let drop = if self.beam.is_some() { self.deflection(s).0 } else { 0.0 };
        [q, &[k * drop, k * self.tip(q) * self.leaning(s).0]].concat()
    }

    /// The frame's sway, as many times larger as the scene asks for: the machine moves with it. And the tool's place, with
    /// all that is drawn larger.
    fn sway_scene(&self, s: &[f64], out: &mut Scene) {
        let k = out.exaggeration;
        let shift = scale(self.sway_direction(), k * self.sway(s).0);
        if shift.iter().any(|v| *v != 0.0) {
            out.carry_since([0; 3], &UPRIGHT, shift);
        }
        let q = self.bent(s, k);
        let mut tool = self.scene_at(&q, &vec![true; self.n()]);
        if let Some(t) = &self.tcp {
            tool = add(tool, self.turned_by(&t.rotaries, &q, t.tool));
        }
        tool[2] -= self.tip_drop();
        out.tool = Some(add(tool, shift));
    }
}

/// `running` keeps its x: what it is composed with stays a turn.
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_runs_along_an_axis_stands_square_to_it() {
        for e in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.6, 0.0, 0.8]] {
            let m = running(e);
            let back = compose(&m, &transpose(&m));
            assert!((0..3).all(|i| (0..3).all(|j| (back[i][j] - UPRIGHT[i][j]).abs() < 1e-12)), "{m:?}");
            assert!(sub(columns(&m)[0], e).iter().all(|v| v.abs() < 1e-12));
            assert!(sub(cross(columns(&m)[0], columns(&m)[1]), columns(&m)[2]).iter().all(|v| v.abs() < 1e-12));
        }
        assert_eq!(ConfigMachine::faces([0, 2, 1]), UPRIGHT);
        assert_eq!(ConfigMachine::faces([0, 1, 2]), sim_core::draw::FLAT);
    }
}
