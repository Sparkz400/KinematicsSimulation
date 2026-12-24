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

/// Hides and shows the drawn parts as `State::shown` says.
pub fn hide_parts(
    state: Res<State>,
    mut visible: Query<&mut Visibility>,
    belts: Query<(Entity, &belt::Belt)>,
    mut hid: Local<bool>,
) {
    if state.shown.all() && !*hid {
        return;
    }
    *hid = !state.shown.all();
    let keys = keys(&state.drawn.parts);
    let mut set = |entity: Entity, on: bool| {
        if let Ok(mut visible) = visible.get_mut(entity) {
            visible.set_if_neq(if on { Visibility::Inherited } else { Visibility::Hidden });
        }
    };
    for ((entity, _), key) in state.parts.iter().zip(&keys) {
        set(*entity, state.shown.has(*key));
    }
    for (entity, belt) in &belts {
        set(entity, belt.0.first().and_then(|i| keys.get(*i)).is_none_or(|key| state.shown.has(*key)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
