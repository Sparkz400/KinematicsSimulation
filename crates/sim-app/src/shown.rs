//! Which of the machine's parts the 3D view draws: those hidden, or the ones shown alone. Only the view's: what is hidden is
//! simulated, analysed and checked for collisions as before.

use crate::look::{Design, design, is_mark};
use crate::*;
use std::collections::BTreeSet;

/// A part as the view tells them apart: its id and how many of that id came before it. A belt is one, with all its strips
/// and the marks of its teeth, and a mark on a wheel goes with the wheel.
pub type Key = (&'static str, usize);

/// The parts hidden, or (`only`) the only ones shown.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Shown {
    only: bool,
    parts: BTreeSet<Key>,
}

impl Shown {
    pub fn has(&self, part: Key) -> bool {
        self.parts.contains(&part) == self.only
    }

    pub fn all(&self) -> bool {
        !self.only && self.parts.is_empty()
    }

    pub fn show(&mut self, part: Key, on: bool) {
        if on == self.only {
            self.parts.insert(part);
        } else {
            self.parts.remove(&part);
        }
    }

    pub fn alone(part: Key) -> Self {
        Self { only: true, parts: [part].into() }
    }
}

/// Each part's key, one for one.
pub fn keys(parts: &[Part]) -> Vec<Key> {
    let mut belts = std::collections::HashMap::new();
    for (n, run) in belt::runs(parts).into_iter().enumerate() {
        belts.extend(run.into_iter().map(|i| (i, n)));
    }
    // A cable's strips and a chain's links go by the first of them.
    let mut led = std::collections::HashMap::new();
    for run in crate::lines::runs(parts).into_iter().chain(crate::lines::chains(parts)) {
        led.extend(run.iter().map(|i| (*i, run[0])));
    }
    let (mut seen, mut last, mut last_belt) = (std::collections::HashMap::new(), None, 0);
    let mut keys: Vec<Key> = Vec::with_capacity(parts.len());
    for (i, part) in parts.iter().enumerate() {
        let own = occurrence(&mut seen, part.id);
        let key = if design(part, &[]) == Design::Belt {
            last_belt = belts.get(&i).copied().unwrap_or(last_belt);
            (part.id, last_belt)
        } else if part.id == "belt-tooth" {
            ("belt", last_belt)
        } else if is_mark(part) {
            last.unwrap_or(own)
        } else if let Some(first) = led.get(&i).filter(|first| **first < i) {
            keys[*first]
        } else {
            last = Some(own);
            own
        };
        keys.push(key);
    }
    keys
}

/// What of a `shown` machine is there to be listed: each part once, in the scene's order, with whether it is drawn.
pub fn list(parts: &[Part], shown: &Shown) -> Vec<(Key, bool)> {
    let mut seen = BTreeSet::new();
    let drawn = parts.iter().zip(keys(parts)).filter(|(p, key)| p.id != sim_app::cad::ROOM && seen.insert(*key));
    drawn.map(|(_, key)| (key, shown.has(key))).collect()
}

/// Whether a part is one of a storage rack's, which stand on either side of a crane.
pub(crate) fn racked(part: &Part) -> bool {
    matches!(part.id, "rack-post" | "rack-foot" | "rack-lace" | "rack-beam" | "rack-angle" | "tote")
}

/// From which side of the aisle (y of the scene: 1, -1) a camera at `at` that looks `ahead` (`parallel`: from far off) sees the
/// crane only through a rack. 0: from none, there is no rack or it stands in the aisle or over it.
fn through(parts: &[Part], at: Vec3, ahead: Vec3, parallel: bool) -> f64 {
    let face = parts.iter().filter(|p| racked(p)).map(|p| p.pos[1].abs()).fold(f64::INFINITY, f64::min);
    let across = f64::from(if parallel { ahead.z } else { -at.z });
    if across.abs() > if parallel { 0.1 } else { face } { across.signum() } else { 0.0 }
}

/// Hides and shows the drawn parts as `State::shown` says, and leaves out the rack between the camera and its crane, as
/// `hall::open_up` does with the walls.
pub fn hide_parts(
    state: Res<State>,
    camera: Single<&Transform, With<WorldCamera>>,
    mut visible: Query<&mut Visibility>,
    belts: Query<(Entity, &belt::Belt)>,
    mut hid: Local<bool>,
) {
    let parts = &state.drawn.parts;
    let before = through(parts, camera.translation, *camera.forward(), state.overlays.ortho);
    if state.shown.all() && before == 0.0 && !*hid {
        return;
    }
    *hid = !state.shown.all() || before != 0.0;
    // A rack occludes a whole side. In the common all-parts view this
    // needs neither belt grouping nor an occurrence table.
    let keys = (!state.shown.all()).then(|| keys(parts));
    let mut set = |entity: Entity, on: bool| {
        if let Ok(mut visible) = visible.get_mut(entity) {
            visible.set_if_neq(if on { Visibility::Inherited } else { Visibility::Hidden });
        }
    };
    for (i, ((entity, _), part)) in state.parts.iter().zip(parts).enumerate() {
        let on = keys.as_ref().is_none_or(|keys| state.shown.has(keys[i]));
        set(*entity, on && !(racked(part) && part.pos[1] * before > 0.0));
    }
    for (entity, belt) in &belts {
        set(
            entity,
            keys.as_ref()
                .and_then(|keys| belt.0.first().and_then(|i| keys.get(*i)))
                .is_none_or(|key| state.shown.has(*key)),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Racks 0.6 m to either side of the aisle: from 5 m before the crane (z of the window, -y of the scene) the one at
    /// y = -0.6 is in the way, from behind the other one; from 0.5 m off the middle, in the aisle, and without a rack none is.
    /// From far off the camera's direction counts, not its place, and from straight above none is in the way.
    #[test]
    fn the_rack_before_the_crane_is_left_out() {
        let part = |id, y| Part::new(id, Shape::Box { size: [0.1; 3] }, [2.0, y, 1.0], [0.5; 3]);
        let parts = [part("mast", 0.0), part("rack-post", 0.6), part("tote", -0.8), part("rack-beam", -0.6)];
        let from = |z: f32| through(&parts, Vec3::new(0.0, 2.0, z), Vec3::NEG_Y, false);
        assert_eq!([from(5.0), from(-5.0), from(0.5), from(-0.5)], [-1.0, 1.0, 0.0, 0.0]);
        assert_eq!(through(&parts[..1], Vec3::Z * 5.0, Vec3::NEG_Z, false), 0.0);
        let along = |ahead| through(&parts, Vec3::ZERO, ahead, true);
        assert_eq!([along(Vec3::NEG_Z), along(Vec3::Z), along(Vec3::NEG_Y)], [-1.0, 1.0, 0.0]);
        assert_eq!(parts.iter().filter(|p| racked(p)).count(), 3);
    }

    /// A wheel's spoke goes with its wheel, a belt's strips and teeth are one, and of two belts each is its own.
    #[test]
    fn what_belongs_together_is_hidden_together() {
        let disc = Shape::Cylinder { radius: 0.03, length: 0.02 };
        let part = |id, shape: &Shape| Part::new(id, shape.clone(), [0.0; 3], [0.5; 3]);
        let mut parts = vec![part("pulley", &disc), part("pulley-spoke", &disc), part("pulley", &disc)];
        let first = parts.len();
        sim_core::scene::belt(&mut parts, &[[0.0, 0.0], [0.6, 0.0], [0.6, 0.4]], 0.0, 0.02, 0.1, |_| 0.0);
        let second = parts.len();
        sim_core::scene::belt(&mut parts, &[[2.0, 0.0], [2.5, 0.0]], 0.0, 0.02, 0.1, |_| 0.0);
        let keys = keys(&parts);
        assert_eq!(keys[..3], [("pulley", 0), ("pulley", 0), ("pulley", 1)]);
        assert!(keys[first..second].iter().all(|k| *k == ("belt", 0)));
        assert!(keys[second..].iter().all(|k| *k == ("belt", 1)));

        let mut shown = Shown::default();
        shown.show(("belt", 0), false);
        let drawn = |shown: &Shown| list(&parts, shown).into_iter().filter(|p| p.1).map(|p| p.0).collect::<Vec<_>>();
        assert_eq!(drawn(&shown), [("pulley", 0), ("pulley", 1), ("belt", 1)]);
        shown.show(("belt", 0), true);
        assert!(shown.all());
        let mut shown = Shown::alone(("belt", 1));
        assert_eq!(drawn(&shown), [("belt", 1)]);
        shown.show(("pulley", 1), true);
        assert_eq!(drawn(&shown), [("pulley", 1), ("belt", 1)]);
    }
}
