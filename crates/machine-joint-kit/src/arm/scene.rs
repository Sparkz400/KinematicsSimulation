//! What an arm looks like: its links from joint to joint, bent as its modes have them, a gear at each joint with its motor
//! on the link before, the parallelogram's bars, the flange and what it carries.

use super::*;
use sim_components::chain::Moving;
use sim_core::draw::{self, Motor, apply, compose, mix, scale, unit};
use sim_core::scene::Stress;

const LINK: [f32; 3] = [0.2, 0.22, 0.26];
const FRAME: [f32; 3] = [0.62, 0.64, 0.68];
const MOTOR: [f32; 3] = [0.9, 0.45, 0.1];
/// Pieces a link that can bend is drawn with.
const PIECES: usize = 8;

/// A link as wide as this where the config has no `link_bending.outer_diameter_m` for any, m.
const PLAIN_WIDTH: f64 = 0.05;

/// How the bends move what rides beyond them: a turn, then a shift, per body of the chain and for the flange.
type Move = (M3, V3);

fn moved(by: &Move, p: V3) -> V3 {
    add(mul(&by.0, p), by.1)
}

/// The box of mass `m` and moments of inertia Ixx, Iyy and Izz about its centre: a^2 = 6 (Iyy + Izz - Ixx) / m, and so on;
/// where that is no box (a point, a sphere's shell, made-up numbers), a cube of 80 mm.
pub(super) fn box_of(body: &Inertial) -> V3 {
    let i = body.inertia;
    let sum = i[0][0] + i[1][1] + i[2][2];
    let size = std::array::from_fn(|k| (6.0 * (sum - 2.0 * i[k][k]) / body.mass).max(0.0).sqrt());
    if size.iter().all(|s: &f64| (0.01..5.0).contains(s)) { size } else { [0.08; 3] }
}

impl Arm {
    /// Link i, from the joint before body i to body i's, and the last to the flange: how wide it is drawn. The tubes of
    /// `link_bending` where the config has them; before the first the widest, after the last a little less than it.
    pub(super) fn link_width(&self, i: usize) -> f64 {
        let tube = |b: usize| self.tubes.get(b).copied().filter(|d| *d > 0.0);
        let known = || self.tubes.iter().copied().filter(|d| *d > 0.0);
        let last = i > self.chain.len() - 1;
        match i.checked_sub(1).and_then(tube) {
            Some(d) => d,
            None if known().next().is_none() => {
                if last {
                    0.03
                } else {
                    PLAIN_WIDTH
                }
            }
            None if (0..i.saturating_sub(1)).any(|b| tube(b).is_some()) => 0.8 * known().fold(f64::INFINITY, f64::min),
            None => known().fold(0.0, f64::max),
        }
    }

    /// The link before a joint that slides ends where the slide starts, and the link after it starts there too where it
    /// goes on the same way (a SCARA's quill): per link where it starts and ends, as the joints stand.
    fn link_ends(&self, full: &[f64]) -> Vec<[V3; 2]> {
        let frames = self.chain.frames(full);
        let n = frames.len();
        let from = |i: usize| if i == 0 { (IDENTITY, [0.0; 3]) } else { frames[i - 1] };
        let origin = |i: usize| add(from(i).1, mul(&from(i).0, self.chain.bodies[i].origin_pos));
        let slides_on = |b: usize| {
            let next = self.chain.bodies.get(b + 1).map_or(self.chain.tip_pos, |next| next.origin_pos);
            self.chain.bodies[b].prismatic && draw::norm(cross(self.chain.bodies[b].axis, next)) < 1e-9
        };
        (0..=n)
            .map(|i| {
                let start = if i > 0 && slides_on(i - 1) { origin(i - 1) } else { from(i).1 };
                let end = match self.chain.bodies.get(i) {
                    Some(b) if b.prismatic => origin(i),
                    Some(_) => frames[i].1,
                    None => self.chain.tip(full).1,
                };
                [start, end]
            })
            .collect()
    }

    /// How each body, and after them the flange, is moved by the bending modes at `amounts` (each link's mode with its tip
    /// deflection and its tip's turn per unit, and its coordinate).
    fn bent(&self, frames: &[(M3, V3)], tip: V3, amounts: &[(BentLink, f64, f64, f64)]) -> Vec<Move> {
        (0..=frames.len())
            .map(|j| {
                let own = frames.get(j).map_or(tip, |f| f.1);
                let mut total = (IDENTITY, [0.0; 3]);
                for (link, tip_by, turn_by, d) in amounts.iter().filter(|(l, ..)| l.body < j) {
                    let (rot, origin) = frames[link.body];
                    let end = add(origin, mul(&rot, link.dir.map(|v| v * link.length)));
                    let shift = mul(&rot, link.across).map(|v| v * tip_by * d);
                    let turn = about(mul(&rot, link.turn), turn_by * d);
                    // About the link's tip: x -> tip + shift + turn (x - tip). What a parallelogram holds does not turn.
                    let step = if j >= link.held_from {
                        (IDENTITY, add(shift, sub(mul(&turn, sub(own, end)), sub(own, end))))
                    } else {
                        (turn, add(shift, sub(end, mul(&turn, end))))
                    };
                    // The bends nearer the base carry the later ones with them.
                    total = (matmul(&total.0, &step.0), add(mul(&total.0, step.1), total.1));
                }
                total
            })
            .collect()
    }

    /// The motor of joint k and its gear: the gear at the joint, the motor on the link before it. A joint that turns across
    /// its links has the motor beside them, on its axis; one that turns along them, or slides, has it beside the link. Gives
    /// that link and the motor's plug.
    fn joint_drive(&self, k: usize, full: &[f64], rotor: f64, bend: &[Move], out: &mut Vec<Part>) -> (usize, [V3; 2]) {
        let b = self.motor_body(k);
        let frames = self.chain.frames(full);
        let ends = self.link_ends(full);
        // A joint that turns on what a slide along the same axis moves has its motor before the slide (a SCARA's quill).
        let axis = mul(&frames[b].0, self.chain.bodies[b].axis);
        let on_slide = b > 0
            && self.chain.bodies[b - 1].prismatic
            && draw::norm(cross(axis, mul(&frames[b - 1].0, self.chain.bodies[b - 1].axis))) < 1e-6;
        let seat = if on_slide { b - 1 } else { b };
        let base = if seat == 0 { IDENTITY } else { frames[seat - 1].0 };
        let at = if self.chain.bodies[seat].prismatic {
            add(if seat == 0 { [0.0; 3] } else { frames[seat - 1].1 }, mul(&base, self.chain.bodies[seat].origin_pos))
        } else {
            frames[seat].1
        };
        let [before, after] = [sub(ends[seat][1], ends[seat][0]), sub(ends[seat + 1][1], ends[seat + 1][0])];
        let along = |v: V3| draw::norm(v) > 1e-6 && dot(unit(v), axis).abs() > 0.9;
        let half = 0.5 * self.link_width(seat).max(self.link_width(seat + 1));
        let motor = |rot_out: V3, up: V3| {
            // Counter-clockwise looking at the shaft is about the way it points; a strain wave gear's output turns against
            // its input.
            let against = (dot(rot_out, axis) < 0.0) != self.strain_waves[k].is_some();
            let m = Motor { size: [0.07, 0.1, 0.07], gearbox: None, rotor, reversed: against, color: MOTOR };
            (m, draw::facing(scale(rot_out, -1.0), up))
        };
        let start = out.len();
        let plug = if self.track.is_some() && b == 0 {
            // On the carriage, its pinion down on the rack beside the rail.
            let (_, rails, side, lever) = self.track.unwrap_or_default();
            let y = if lever > 0.0 { side * lever } else { side * (0.5 * rails - 0.07) };
            let place = add(frames[0].1, [0.0, y, 0.02]);
            let (m, rot) = motor([0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
            // It rolls forwards on a rack to its left turning counter-clockwise seen from above, its motor above it.
            let m = Motor { reversed: side > 0.0, gearbox: Some([0.034, 0.04]), ..m };
            let radius = self.racks[k].as_ref().map_or(0.03, |(r, ..)| r.radius());
            let tooth = -side.signum() * full[0] / radius;
            let wheel = Part::new("pinion-gear", Shape::Cylinder { radius, length: 0.03 }, [0.0; 3], [0.55, 0.55, 0.6]);
            let teeth = self.racks[k].as_ref().map_or(0.0, |(r, ..)| r.teeth);
            out.push(wheel.pinion(teeth).facing(draw::facing([0.0, 0.0, 1.0], [1.0, 0.0, 0.0])).turned(tooth));
            out.last_mut().unwrap().pos = add(place, [0.0, 0.0, -0.045]);
            draw::motor(out, m, &rot, place);
            m.plug(&rot, place)
        } else if along(before) || along(after) || self.chain.bodies[b].prismatic {
            // Beside the link, away from where the next one goes; two at one seat behind each other.
            let square = |v: V3| sub(v, scale(axis, dot(v, axis)));
            let beyond =
                (seat + 1..ends.len()).map(|i| square(sub(ends[i][1], ends[seat][1]))).find(|v| draw::norm(*v) > 1e-3);
            let aside = match (draw::norm(square(before)) > 1e-3, beyond) {
                (true, _) => scale(unit(square(before)), -1.0),
                (_, Some(v)) => scale(unit(v), -1.0),
                _ => mul(&base, [0.0, -1.0, 0.0]),
            };
            let far = half + 0.045 + if on_slide { 0.08 } else { 0.0 };
            // It stands on the side of the joint its link comes from; at a joint that only slides, above.
            let (way, up) =
                if along(before) { (dot(before, axis).signum(), 0.03) } else { (dot(after, axis).signum(), half) };
            let place = add(at, add(scale(aside, far), scale(axis, -up * way)));
            let (m, rot) = motor(scale(axis, way), aside);
            draw::motor(out, m, &rot, place);
            m.plug(&rot, place)
        } else {
            let place = add(at, scale(axis, -(half + 0.05)));
            let (m, rot) = motor(axis, if draw::norm(before) > 1e-6 { before } else { after });
            draw::motor(out, m, &rot, place);
            m.plug(&rot, place)
        };
        if !self.prismatic[k] {
            // The gear in the joint, as wide as the link and a little more.
            let radius = half + 0.01;
            let across = !(along(before) || along(after));
            let length = if across { 2.0 * half + 0.1 } else { 0.05 };
            let shape = Shape::Cylinder { radius: if across { 0.8 * radius } else { radius }, length };
            let rot = draw::facing(axis, [0.0, 0.0, 1.0]);
            out.push(Part::new("gearbox", shape, at, [0.25, 0.25, 0.28]).facing(rot).turned(-full[b]));
        }
        // All of it sits on the link before the joint, but for the gear's output.
        let by = bend[seat];
        out[start..].iter_mut().for_each(|p| {
            p.pos = moved(&by, p.pos);
            p.rot = compose(&by.0, &p.rot);
        });
        (seat, plug.map(|p| moved(&by, p)))
    }

    /// The arm at the joints `q`, its links bent by `d`; without `rotors` it is drawn without its drives and cables, all that
    /// the collisions are looked for with.
    pub(super) fn draw(&self, q: &[f64], d: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let (n, k) = (self.ratios.len(), out.exaggeration);
        let mut q = q.to_vec();
        // The rocking is a deflection too.
        q.iter_mut().skip(n).take(self.rocks()).for_each(|r| *r *= if d.is_empty() { 1.0 } else { k });
        let full = self.full(&q);
        let frames = self.chain.frames(&full);
        let (tip_rot, tip) = self.chain.tip(&full);
        let shapes = if d.is_empty() { Vec::new() } else { self.amplitudes(&q, d) };
        let amounts: Vec<_> =
            self.bending.iter().zip(&shapes).map(|(l, x)| (*l, l.tip(), l.tip_turn(), k * x)).collect();
        let bend = self.bent(&frames, tip, &amounts);
        let ends = self.link_ends(&full);
        self.ground(&frames, out);
        // Up to a break the links as they are, the stub the last; what broke off where it falls.
        let standing = self.cut().map_or(frames.len(), |b| b + 1);
        let there = |j: usize| (compose(&bend[j].0, &frames[j].0), moved(&bend[j], frames[j].1));
        out.frames = std::iter::once((IDENTITY, [0.0; 3]))
            .chain((0..standing).map(there))
            .enumerate()
            .map(|(i, (rot, pos))| Frame { id: format!("link-{i}"), pos, rot })
            .collect();
        // On a track the bed and its rails are the first link.
        let bed = usize::from(self.track.is_some());
        let whole = if self.cut().is_some() { standing } else { ends.len() };
        for (i, [from, to]) in ends.iter().enumerate().take(whole).skip(bed) {
            let width = self.link_width(i);
            // Link i belongs to body i - 1, and rides on the bends before it.
            let on = i.checked_sub(1).map_or((IDENTITY, [0.0; 3]), |b| bend[b]);
            let own: Vec<_> = amounts.iter().filter(|(l, ..)| l.body + 1 == i).collect();
            let pieces = if own.is_empty() { 1 } else { PIECES };
            let spot = |xi: f64| {
                let mut p = mix(*from, *to, xi);
                for (l, _, _, d) in &own {
                    p = add(p, mul(&frames[l.body].0, l.across).map(|v| v * l.shape_at(xi) * d));
                }
                moved(&on, p)
            };
            // Its own axes, along it and the way its joint bends it, and the stress its bending and twist make in it.
            let axes = own.iter().find_map(|(l, ..)| {
                let side = match l.kind {
                    FlexKind::Bend => l.across,
                    FlexKind::BendAcross => cross(l.across, l.dir),
                    _ => return None,
                };
                let columns = [l.dir, side, cross(l.dir, side)].map(|v| mul(&on.0, mul(&frames[l.body].0, v)));
                Some(std::array::from_fn(|r| std::array::from_fn(|c| columns[c][r])))
            });
            let load = |xi: f64| {
                let mut load = [0.0; 4];
                for (l, x) in self.bending.iter().zip(&shapes).filter(|(l, _)| l.body + 1 == i) {
                    match l.kind {
                        FlexKind::Twist => load[3] += l.edge * x,
                        FlexKind::Bend => load[1] += l.stress_at(xi) * x,
                        _ => load[2] += l.stress_at(xi) * x,
                    }
                }
                load
            };
            for j in 0..pieces {
                let ends = [j, j + 1].map(|j| j as f64 / pieces as f64);
                let [a, b] = ends.map(spot);
                // What slides (a SCARA's quill) is a ground shaft, not a casting; the column on a track's carriage is one.
                let slides = i > usize::from(self.track.is_some()) && self.chain.bodies[i - 1].prismatic;
                let color = if slides { [0.75, 0.75, 0.78] } else { LINK };
                let mut part = Part::new("link", Shape::Segment { to: b, width }, a, color);
                if let Some(axes) = axes {
                    part = part.facing(axes);
                }
                let stress = Stress { size: [width; 2], round: true, ends: ends.map(load) };
                part = part.stressed((!own.is_empty()).then_some(stress));
                out.parts.push(part);
            }
        }
        self.failures.iter().flat_map(|f| &f.fallen).for_each(|(_, piece)| piece.draw(&mut out.parts));
        let mut plugs = Vec::new();
        for m in (0..rotors.len()).filter(|&m| self.motor_body(m) < standing) {
            let (on, plug) = self.joint_drive(m, &full, rotors[m], &bend, &mut out.parts);
            plugs.push((on, plug));
            out.labels.push(Label {
                pos: add(plug[1], [0.0, 0.0, 0.04]),
                owner_key: MOTOR_KEYS[self.first + m],
                value: rotor_speeds[m] * 60.0 / TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        if self.cut().is_some() {
            return;
        }
        self.draw_bars(&q, &bend, out);
        let flange = moved(&bend[frames.len()], tip);
        let turned = compose(&bend[frames.len()].0, &tip_rot);
        let hand = Shape::Box { size: [0.06, 0.06, 0.06] };
        out.parts.push(Part::new("flange", hand, flange, [0.3, 0.3, 0.32]).facing(turned));
        if self.attached && self.payload.mass > 0.0 {
            let hung = self.swing.is_some() && q.len() > n + self.rocks();
            let (rot, centre) = if hung {
                let swung = self.moving.frames(&self.moving_joints(&q));
                let (rot, at) = swung[swung.len() - 1];
                (rot, add(at, mul(&rot, self.moving.bodies[self.moving.len() - 1].inertial.com)))
            } else {
                let (rot, at) = frames[frames.len() - 1];
                (rot, add(at, mul(&rot, self.payload.com)))
            };
            let by = &bend[frames.len()];
            let (rot, centre) = (compose(&by.0, &rot), moved(by, centre));
            if hung {
                out.parts.push(Part::new("sling", Shape::Segment { to: centre, width: 0.01 }, flange, [0.1; 3]));
            }
            let load = Shape::Box { size: box_of(&self.payload) };
            let load = Part::new("payload", load, centre, [0.2, 0.7, 0.3]).facing(rot);
            if !hung {
                draw::gripper(&mut out.parts, flange, &load, 0.04);
            }
            out.parts.push(load);
        }
        out.tool = Some(flange);
        out.labels.push(Label {
            pos: [flange[0], flange[1], flange[2] - 0.1],
            owner_key: "axis-z",
            value: tip[2],
            unit_key: "unit-m",
            decimals: 3,
        });
        if rotors.is_empty() {
            return;
        }
        self.dress_pack(&full, &bend, &plugs, flange, &mut out.parts);
    }

    /// The foot the arm stands on, or the rails its carriage runs on with their rack.
    fn ground(&self, frames: &[(M3, V3)], out: &mut Scene) {
        let (Some((blocks, rails, side, lever)), Some((low, high))) = (self.track, self.chain.bodies[0].limits) else {
            let foot = self.foot();
            let shape = Shape::Box { size: [foot, foot, 0.05] };
            out.parts.push(Part::new("base", shape, [0.0, 0.0, -0.025], FRAME));
            // The foot of its column, bolted on the plate.
            let ring = Shape::Cylinder { radius: (0.85 * self.link_width(0)).min(0.48 * foot), length: 0.024 };
            let up = draw::facing([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]);
            out.parts.push(Part::new("base-ring", ring, [0.0, 0.0, 0.012], LINK).facing(up).seen());
            return;
        };
        let start = self.chain.bodies[0].origin_pos;
        let long = high - low + blocks + 0.2;
        let middle = add(start, [0.5 * (low + high), 0.0, 0.0]);
        let bed = Shape::Box { size: [long, rails + 0.16, 0.04] };
        out.parts.push(Part::new("base", bed, add(middle, [0.0, 0.0, -0.08]), FRAME));
        for y in [-0.5 * rails, 0.5 * rails] {
            let rail = Shape::Box { size: [long, 0.034, 0.03] };
            out.parts.push(Part::new("rail", rail, add(middle, [0.0, y, -0.045]), [0.75, 0.75, 0.78]));
            for x in [-0.5 * blocks, 0.5 * blocks] {
                let block = Shape::Box { size: [0.09, 0.07, 0.03] };
                let at = add(frames[0].1, [x, y, -0.02]);
                out.parts.push(Part::new("guide-block", block, at, [0.35, 0.36, 0.4]).seen());
            }
        }
        let radius = self.racks[0].as_ref().map_or(0.03, |(r, ..)| r.radius());
        let y = if lever > 0.0 { side * lever } else { side * (0.5 * rails - 0.07) };
        let rack = Shape::Box { size: [long, 0.02, 0.03] };
        let beside = y + side.signum() * (radius + 0.01);
        out.parts.push(Part::new("rack", rack, add(middle, [0.0, beside, -0.045]), [0.45, 0.45, 0.48]));
        let plate = Shape::Box { size: [blocks + 0.1, rails + 0.08, 0.03] };
        out.parts.push(Part::new("carriage", plate, add(frames[0].1, [0.0, 0.0, 0.01]), [0.3, 0.32, 0.36]));
        for (x, way) in [(low - 0.5 * blocks - 0.05, 1.0), (high + 0.5 * blocks + 0.05, -1.0)] {
            let at = add(start, [x, 0.0, 0.0]);
            draw::limit_stop(&mut out.parts, at, [way, 0.0, 0.0], [0.0, 0.0, -0.06]);
        }
    }

    /// The bars of the parallelograms and the four-bar, each from its pin as far beyond its centre as before it.
    fn draw_bars(&self, q: &[f64], bend: &[Move], out: &mut Scene) {
        if self.bars.is_empty() {
            return;
        }
        let states = self.bodies(q, &vec![0.0; q.len()]);
        let ends = self.link_ends(&self.full(q));
        for (bar, state) in self.bars.iter().zip(&states[states.len() - self.bars.len()..]) {
            // The lever of the link that holds the pin, where it lies off the link.
            let [from, to] = ends[bar.on + 1];
            let along = sub(to, from);
            let share = (dot(sub(state.origin, from), along) / dot(along, along).max(1e-12)).clamp(0.0, 1.0);
            let foot = mix(from, to, share);
            if draw::norm(sub(state.origin, foot)) > 0.5 * self.link_width(bar.on + 1) {
                let [a, b] = [foot, state.origin].map(|p| moved(&bend[bar.on], p));
                let width = 0.8 * self.link_width(bar.on + 1);
                out.parts.push(Part::new("lever", Shape::Segment { to: b, width }, a, LINK).seen());
            }
            let end = add(state.origin, scale(sub(state.com, state.origin), 2.0));
            // Each end rides on what it is pinned to: the pin's body, and beyond the bar the one it turns with.
            let (a, b) = (moved(&bend[bar.on], state.origin), moved(&bend[bar.turns.max(bar.on)], end));
            if a.iter().chain(&b).all(|v| v.is_finite()) {
                out.parts.push(Part::new("rod", Shape::Segment { to: b, width: 0.035 }, a, [0.75, 0.75, 0.78]));
            }
        }
    }

    /// The stress in the drawn `links` whose tubes `link_bending` names: at both ends
    /// what holds the bodies behind that place against their weight, moves them and stands against what pushes on the tool
    /// (force and moment, Newton-Euler), over the tube's section; a straight line between, as if the link's own weight sat at
    /// its end. With `effects.link_bending` the links' own swinging has set it (`draw`). Not for an arm whose bars share the
    /// links' load, nor a broken one.
    pub(crate) fn link_stresses(&self, moving: Moving, links: &mut dyn Iterator<Item = &mut Part>) {
        if !self.bending.is_empty() || !self.bars.is_empty() || self.cut().is_some() {
            return;
        }
        let Moving { q, qd, qdd, push, .. } = moving;
        const STEP: f64 = 1e-5;
        let at = |t: f64| {
            let place: Vec<f64> = (0..q.len()).map(|k| q[k] + t * qd[k] + 0.5 * t * t * qdd[k]).collect();
            let speed: Vec<f64> = (0..q.len()).map(|k| qd[k] + t * qdd[k]).collect();
            // The payload an arm has gripped is part of its last body.
            self.bodies(&place, &speed)
        };
        let (before, now, after) = (at(-STEP), at(0.0), at(STEP));
        let spun = |b: &BodyState| {
            mul(&b.rot, mul(&b.inertial.inertia, mul(&sim_components::rigid::transpose(&b.rot), b.spin)))
        };
        // Per body its centre, and the force and the moment about it that move and hold it.
        let needs: Vec<[V3; 3]> = (0..now.len())
            .map(|i| {
                let rate = |a: V3, b: V3| scale(sub(b, a), 0.5 / STEP);
                let lift = add(rate(before[i].velocity, after[i].velocity), [0.0, 0.0, self.g]);
                [now[i].com, scale(lift, now[i].inertial.mass), rate(spun(&before[i]), spun(&after[i]))]
            })
            .collect();
        let (full, first) = (self.full(q), usize::from(self.track.is_some()));
        let (tool, places) = (self.chain.tip(&full).1, self.link_ends(&full));
        for ((i, [from, to]), part) in places.into_iter().enumerate().skip(first).zip(links) {
            let Some(body) = i.checked_sub(1) else { continue };
            let [outer, wall] = [&self.tubes, &self.walls].map(|v| v.get(body).copied().unwrap_or(0.0));
            let ([x, y, z], length) = Part::new("link", Shape::Segment { to, width: outer }, from, LINK).strip(to);
            if outer <= 0.0 || wall <= 0.0 || length < 1e-6 {
                continue;
            }
            let inner = (outer - 2.0 * wall).max(0.0);
            let area = 0.25 * std::f64::consts::PI * (outer * outer - inner * inner);
            let modulus = 2.0 * sim_components::beam::tube_second_moment(outer, wall) / outer;
            // At `place` with the bodies from the `first` on behind it.
            let load = |place: V3, first: usize| {
                let start = (scale(push, -1.0), cross(sub(tool, place), scale(push, -1.0)));
                let (force, moment) = needs[first..].iter().fold(start, |(f, m), [com, force, turn]| {
                    (add(f, *force), add(m, add(cross(sub(*com, place), *force), *turn)))
                });
                // The side towards the arm's foot gives the other `force` and `moment`: pulled where they point back at it.
                [
                    -dot(force, x) / area,
                    dot(moment, z) / modulus,
                    -dot(moment, y) / modulus,
                    0.5 * dot(moment, x) / modulus,
                ]
            };
            let ends = [load(from, body), load(to, body + 1)];
            part.stress = Some(Box::new(Stress { size: [outer; 2], round: true, ends }));
        }
    }

    /// The way of the cables from the floor to the first link: over the foot, or on a track along a cable chain beside the bed
    /// to the carriage.
    fn cable_foot(&self, at: V3, out: &mut Vec<Part>) -> Vec<V3> {
        let (Some((_, rails, side, _)), Some((low, high))) = (self.track, self.chain.bodies[0].limits) else {
            let foot = 0.5 * self.foot();
            return vec![[-foot - 0.1, 0.0, -0.04], [-foot - 0.02, 0.0, -0.01], [0.02 - foot, 0.0, 0.015]];
        };
        // On the side the motor is not.
        let (start, radius) = (self.chain.bodies[0].origin_pos, 0.045);
        let (y, bed) = (-side.signum() * (0.5 * rails + 0.13), start[2] - 0.1);
        let fixed = [start[0] + 0.5 * (low + high), start[1] + y, bed + 0.02];
        let (along, length) = ([1.0, 0.0, 0.0], 0.5 * (high - low) + std::f64::consts::PI * radius + 0.1);
        let end = draw::cable_chain(out, fixed, [at[0], fixed[1], 0.0], along, [0.0, 0.0, 1.0], radius, length);
        let arm = Shape::Box { size: [0.04, 0.12, 0.012] };
        let middle = [at[0], at[1] + 0.93 * y, end[2] + 0.018];
        out.push(Part::new("chain-arm", arm, middle, [0.45, 0.45, 0.48]).seen());
        let out_by = |x: f64, by: f64| [fixed[0] + x, fixed[1] - side.signum() * by, bed + 0.01];
        draw::motor_cable(out, &[fixed, out_by(-0.08, 0.02), out_by(-0.12, 0.08)]);
        vec![end, add(at, [0.0, 0.8 * y, 0.05])]
    }

    /// How wide the foot is that an arm without a track stands on, m.
    fn foot(&self) -> f64 {
        0.05 + 1.8 * self.link_width(0).max(0.13)
    }

    /// The motors' cables together along the links, round each joint with room to turn, down to the foot; the hose of the
    /// gripper with them to the flange.
    fn dress_pack(&self, full: &[f64], bend: &[Move], plugs: &[(usize, [V3; 2])], flange: V3, out: &mut Vec<Part>) {
        let frames = self.chain.frames(full);
        let ends = self.link_ends(full);
        // Beside each link on its own left, at its start and its end.
        let beside = |i: usize, gap: f64| -> [V3; 2] {
            let rot = i.checked_sub(1).map_or(IDENTITY, |b| frames[b].0);
            let along = unit(sub(ends[i][1], ends[i][0]));
            let left = {
                let y = mul(&rot, [0.0, 1.0, 0.0]);
                let square = sub(y, scale(along, dot(y, along)));
                if draw::norm(square) > 0.3 { unit(square) } else { unit(cross(along, mul(&rot, [0.0, 0.0, 1.0]))) }
            };
            let off = scale(left, 0.5 * self.link_width(i) + gap);
            let on = i.checked_sub(1).map_or((IDENTITY, [0.0; 3]), |b| bend[b]);
            [0.25, 0.75].map(|f| moved(&on, add(mix(ends[i][0], ends[i][1], f), off)))
        };
        let long = |i: usize| draw::norm(sub(ends[i][1], ends[i][0])) > 0.12;
        let edge = self.cable_foot(frames[0].1, out);
        // The `m`-th line beside the one before it, from the foot on: in one place they flickered through each other.
        let trunk = |to: usize, m: usize| -> Vec<V3> {
            let apart = 0.01 * m as f64;
            let links = (0..=to).filter(|&i| long(i) && !(self.track.is_some() && i == 0));
            let foot = edge.iter().map(|p| add(*p, [0.0, apart, 0.0]));
            foot.chain(links.flat_map(|i| beside(i, 0.02 + apart))).collect()
        };
        let hose = self.attached && self.payload.mass > 0.0;
        let lines = plugs.len() + usize::from(hose);
        if self.track.is_none() && lines > 0 {
            // What holds the lines side by side where they come over the floor.
            let wide = 0.01 * (lines + 1) as f64;
            let middle = add(edge[0], [0.0, 0.5 * wide - 0.01, 0.0]);
            out.push(Part::new("bracket", Shape::Box { size: [0.03, wide, 0.016] }, middle, [0.45, 0.45, 0.48]).seen());
        }
        for (m, (on, [plug, out_of])) in plugs.iter().enumerate() {
            let mut way = trunk(*on, m);
            // The way past the motor's own plug is left out.
            while way.len() > edge.len().max(2)
                && draw::norm(sub(way[way.len() - 1], way[way.len() - 2]))
                    > draw::norm(sub(*out_of, way[way.len() - 2]))
            {
                way.pop();
            }
            way.extend([*out_of, *plug]);
            // From the motor on, its connector then lies at the foot.
            way.reverse();
            draw::motor_cable(out, &way);
        }
        if hose {
            let mut way = trunk(ends.len() - 1, plugs.len());
            way.push(add(flange, scale(apply(&bend[frames.len()].0, [0.0, 0.0, 1.0]), 0.03)));
            draw::hose(out, &way);
        }
    }
}
