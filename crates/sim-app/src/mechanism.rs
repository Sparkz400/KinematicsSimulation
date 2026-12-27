//! Display-only kinematics. All offsets are applied to a fresh copy of the
//! scene. Neither the solver nor collision tests see displaced geometry.
use crate::*;
use std::f32::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Explode {
    pub key: shown::Key,
    pub axis: usize,
    pub metres: f64,
}

impl Explode {
    /// Move every member of one pickable unit. In particular keep strips
    /// joined, with both ends translated, and leave the spans unchanged.
    pub fn apply(self, parts: &mut [Part]) -> Option<(Vec3, Vec3)> {
        if self.axis >= 3 || !self.metres.is_finite() {
            return None;
        }
        let keys = shown::keys(parts);
        let mut line = None;
        for (p, key) in parts.iter_mut().zip(keys) {
            if key != self.key {
                continue;
            }
            let origin = part_transform(p).translation;
            p.pos[self.axis] += self.metres;
            if let Shape::Segment { to, .. } = &mut p.shape {
                to[self.axis] += self.metres;
            }
            line.get_or_insert((origin, part_transform(p).translation));
        }
        line
    }
}

/// A tooth index from a real transverse pitch on the pitch circle.
/// Keep the detail view bounded, even with arbitrary input files.
fn count(part: &Part) -> Option<usize> {
    let Shape::Cylinder { radius, .. } = part.shape else { return None };
    let n = TAU * radius as f32 / part.pitch;
    ((2.0..=512.0).contains(&n.round()) && (n - n.round()).abs() < 1e-3).then_some(n.round() as usize)
}

/// The direction from a pinion to a matching rack face. Work in the
/// rack's own coordinates so a vertical feed works as well as a horizontal
/// one. Do not assign a contact to a distant or nonparallel rack.
pub(crate) fn rack_normal(part: &Part, rack: &Part) -> Option<Vec3> {
    let Shape::Box { size } = rack.shape else { return None };
    let Shape::Cylinder { radius, length } = part.shape else { return None };
    let delta = to_bevy(part.pos) - to_bevy(rack.pos);
    let [along, y, z] = rack.axes().map(to_bevy);
    if delta.dot(along).abs() > size[0] as f32 * 0.5 {
        return None;
    }
    let axis = to_bevy(part.axes()[1]);
    for (n, i, side, j) in [(y, 1, z, 2), (z, 2, y, 1)] {
        let d = delta.dot(n);
        if axis.dot(side).abs() > 0.9999
            && delta.dot(side).abs() < 0.5 * (size[j] + length) as f32
            && (d.abs() - (0.5 * size[i] + radius) as f32).abs() < 1e-5
        {
            return Some(-d.signum() * n);
        }
    }
    None
}

fn witness(part: &Part, parts: &[Part], ink: &mut Gizmos<measure::OnTop>) {
    let Shape::Cylinder { radius, length } = part.shape else { return };
    let [x, axis, z] = part.axes().map(to_bevy);
    let r = radius as f32;
    let centre = to_bevy(part.pos) - axis * (0.5 * length as f32);
    let radial = |a: f32| x * a.cos() + z * a.sin();
    let pitch = palette(ui::measured());
    let contact = palette(ui::planned());
    ink.linestrip((0..=64).map(|k| centre + r * radial(TAU * k as f32 / 64.)), pitch.with_alpha(0.82));
    // The asymmetric witness shows direction even on a rotationally
    // symmetric mesh. Phase comes from the simulated shaft angle.
    ink.line(centre, centre + x * r, contact);
    ink.line(centre + x * r, centre + x * r * 0.8 + z * r * 0.1, contact);
    if !part.is(&["pinion"]) {
        return;
    }
    if let Some(teeth) = count(part) {
        for i in 0..teeth {
            let at = r * radial(TAU * i as f32 / teeth as f32);
            ink.line(centre + at * 0.9, centre + at, pitch);
        }
    }
    if let Some(normal) = parts.iter().filter(|p| p.id == "rack").find_map(|rack| rack_normal(part, rack)) {
        let at = centre + r * normal;
        let tangent = axis.cross(normal);
        ink.line(at - r * 0.3 * tangent, at + r * 0.3 * tangent, contact);
        ink.line(at - r * 0.2 * normal, at + r * 0.2 * normal, contact);
    }
}

/// Pair of traction arrows: the section's signed axial stress acts on
/// opposite outward normals. These are not forces inferred from the
/// drawn outline (e.g. a tube's bore can be unknown).
fn traction(part: &Part, peak: f64, ink: &mut Gizmos<measure::OnTop>) {
    let Some(stress) = &part.stress else { return };
    let (a, b) = match part.shape {
        Shape::Box { size } => {
            let p = to_bevy(part.pos);
            let d = to_bevy(part.axes()[0]) * (size[0] as f32 * 0.5);
            (p - d, p + d)
        }
        Shape::Segment { to, .. } => (to_bevy(part.pos), to_bevy(to)),
        _ => return,
    };
    let Some(axis) = (b - a).try_normalize() else { return };
    let side = axis.any_orthonormal_vector();
    // Do not join the wrong signs across a zero of the axial stress.
    let [u, v] = stress.ends.map(|row| row[0]);
    if u.is_finite() && v.is_finite() && (u != 0. || v != 0.) {
        let colour = |value: f64| palette(if value > 0. { ui::measured() } else { ui::planned() });
        if u * v < 0. {
            let at = a.lerp(b, (u / (u - v)) as f32);
            ink.line(a, at, colour(u));
            ink.line(at, b, colour(v));
        } else {
            ink.line(a, b, colour(u + v));
        }
    }
    for (i, outward) in [-axis, axis].into_iter().enumerate() {
        let value = stress.ends[i][0];
        if value == 0. || !value.is_finite() {
            continue;
        }
        let dir = outward * value.signum() as f32;
        let base = if i == 0 { a.lerp(b, 0.28) } else { a.lerp(b, 0.72) };
        let length = a.distance(b) * 0.25 * (value.abs() / peak) as f32;
        let end = base + dir * length;
        let colour = palette(if value > 0. { ui::measured() } else { ui::planned() });
        ink.line(base, end, colour);
        for wing in [-side, side] {
            ink.line(end, end + (wing * 0.12 - dir * 0.28) * length, colour);
        }
    }
}

pub fn axial_peak(parts: &[Part]) -> f64 {
    parts
        .iter()
        .filter_map(|p| p.stress.as_ref())
        .flat_map(|s| s.ends.iter())
        .map(|r| r[0].abs())
        .filter(|v| v.is_finite())
        .fold(0., f64::max)
}

/// Follow only declared serial connections. One chevron per link
/// indicates the positive direction of the recorded force channel.
fn paths(state: &State, visible: impl Fn(usize) -> bool, ink: &mut Gizmos<measure::OnTop>) {
    let scene = &state.drawn;
    let overlay = state.overlays;
    let thermal = overlay.field == Field::Temperature;
    for path in &scene.paths {
        let at = |i: usize| to_bevy(scene.parts[i].pos);
        if path.parts.iter().any(|&i| i >= scene.parts.len() || !visible(i)) {
            continue;
        }
        let length = path.parts.windows(2).map(|w| at(w[0]).distance(at(w[1]))).sum::<f32>();
        if length <= 0. || !length.is_finite() {
            continue;
        }
        let mut start = 0.;
        for pair in path.parts.windows(2) {
            let (a, b) = (at(pair[0]), at(pair[1]));
            let Some(axis) = (b - a).try_normalize() else { continue };
            let span = a.distance(b);
            let eye = state.orbit.rotation() * Vec3::Z;
            let side = eye.cross(axis).try_normalize().unwrap_or_else(|| axis.any_orthonormal_vector());
            let scale = marks::scale(state.bounds);
            let heat = thermal && path.rise_k.is_some();
            if heat {
                // Screen-facing gradient ribbons use the same material scale as the legend.
                let cells = ((96. * span / length).ceil() as usize).max(1);
                for lane in -2..=2 {
                    let offset = side * (lane as f32 * scale * 0.0015);
                    ink.linestrip_gradient((0..=cells).map(|i| {
                        let t = i as f32 / cells as f32;
                        let xi = ((start + t * span) / length).clamp(0., 1.);
                        let rise = path.temperature(f64::from(xi)).unwrap();
                        let [r, g, b1] = field::field_color(rise as f32 / overlay.field_top);
                        (a.lerp(b, t) + offset, Color::srgb(r, g, b1))
                    }));
                }
            }
            if overlay.axial
                && let Some(n) = path.force_n.filter(|x| *x != 0.)
            {
                let color = palette(if n > 0. { ui::measured() } else { ui::planned() });
                // Keep the force arrow clear of the temperature ribbon, including
                // where both lie along the same segment.
                let r = (span * 0.12).min(scale * 0.022);
                let offset = if heat { side * (0.012 * scale + 0.5 * r) } else { Vec3::ZERO };
                if heat {
                    ink.line(a, a + offset, color);
                    ink.line(b, b + offset, color);
                }
                let (a, b) = (a + offset, b + offset);
                let tip = a.lerp(b, 0.5);
                ink.line(a, b, color);
                for sign in [-1., 1.] {
                    ink.line(tip, tip + (sign * side * 0.5 - axis * n.signum() as f32) * r, color);
                }
                ink.sphere(Isometry3d::from_translation(a), 0.0025 * scale, color);
                ink.sphere(Isometry3d::from_translation(b), 0.0025 * scale, color);
            }
            start += span;
        }
    }
}

pub fn draw(state: &State, ink: &mut Gizmos<measure::OnTop>) {
    let parts = &state.drawn.parts;
    if let Some((a, b)) = state.exploded {
        ink.line(a, b, palette(ui::planned()));
        ink.sphere(Isometry3d::from_translation(a), 0.004 * marks::scale(state.bounds), palette(ui::planned()));
    }
    let overlay = state.overlays;
    if !overlay.engagement && !overlay.axial && (state.drawn.paths.is_empty() || overlay.field != Field::Temperature) {
        return;
    }
    let keys = shown::keys(parts);
    let peak = if overlay.axial { axial_peak(parts) } else { 0. };
    let visible = |i: usize| state.shown.has(keys[i]);
    paths(state, visible, ink);
    for (i, part) in parts.iter().enumerate() {
        if !visible(i) {
            continue;
        }
        if overlay.engagement && part.is(&["pinion", "pulley", "idler", "rotor", "drum"]) {
            witness(part, parts, ink);
        }
        if peak > 0.0 {
            traction(part, peak, ink);
        }
    }
    if overlay.engagement {
        for run in belt::runs(parts).into_iter().filter(|run| visible(run[0])) {
            let (points, _) = belt::points(&run, parts);
            for (i, p) in parts.iter().enumerate().filter(|(_, p)| p.is(&["pulley", "idler"])) {
                if visible(i)
                    && let Some((k, _)) = belt::wrap(&points, p)
                {
                    let colour = palette(ui::planned());
                    ink.line(to_bevy(p.pos), points[k], colour);
                    ink.linestrip(points[k - 1..=k + 1].iter().copied(), colour);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pitch_is_arc_length_and_the_rack_has_to_be_at_the_pitch_circle() {
        // Diameter 60 mm, 30 teeth. Pitch = pi*60/30 mm. A rack
        // 20 mm deep and centred at z=-40 mm touches at z=-30 mm.
        let p = Part::new("pinion-gear", Shape::Cylinder { radius: 0.03, length: 0.02 }, [0.; 3], [0.; 3]).pinion(30.);
        assert!((p.pitch - 0.002 * std::f32::consts::PI).abs() < 1e-9);
        assert_eq!(count(&p), Some(30));
        let mut rack = Part::new("rack", Shape::Box { size: [0.5, 0.02, 0.02] }, [0., 0., -0.04], [0.; 3]);
        assert_eq!(rack_normal(&p, &rack), Some(Vec3::NEG_Y));
        rack.pos[2] -= 0.01;
        assert_eq!(rack_normal(&p, &rack), None);
    }
    #[test]
    fn explosion_keeps_a_whole_belt_together_and_leaves_the_shaft_alone() {
        let segment =
            |x| Part::new("belt", Shape::Segment { to: [x + 1., 0., 0.], width: 0.025 }, [x, 0., 0.], [0.; 3]);
        let mut parts = [
            segment(0.),
            segment(1.),
            Part::new("shaft", Shape::Cylinder { radius: 0.02, length: 0.04 }, [0.; 3], [0.; 3]),
        ];
        let displacement = Explode { key: ("belt", 0), axis: 2, metres: 0.2 };
        assert!(displacement.apply(&mut parts).is_some());
        assert_eq!(parts[1].pos, [1., 0., 0.2]);
        let Shape::Segment { to, .. } = parts[0].shape else { panic!() };
        assert_eq!(to, parts[1].pos);
        assert_eq!(parts[2].pos, [0.; 3]);
    }
}
