//! Where the values written beside the machine's parts go: next to the part, off the machine where there is room, never
//! over one another, and where they were a frame ago unless another place has become much better, so that they do not
//! jump about while the machine runs.

use bevy_egui::egui::{Pos2, Rect, Vec2, vec2};
use std::collections::HashMap;

/// At most so many values are written at once: with more, the ranks that do not fit whole show as dots with their label
/// under the pointer. Six motors, six legs and a height were a heap of thirteen that hid the machine.
pub const MOST: usize = 8;

/// The rank from which labels were asked for by a switch of their own (forces, travel limits): those are always shown.
pub const ASKED_FOR: u8 = 2;

/// How far a label may lie from its point, in pixels; a longer leader reads worse than a dot.
const RINGS: [f32; 7] = [9.0, 22.0, 40.0, 62.0, 90.0, 125.0, 165.0];
const DIRECTIONS: usize = 16;

/// A label's place as seen from its point: which ring, which direction.
pub type Place = (usize, usize);

/// Which of a label's rank and place in the list is which across frames.
pub type Key = (u8, usize);

/// A label to be placed: what it is called across frames, its point in the window and its size.
pub struct Wish {
    pub key: Key,
    pub at: Pos2,
    pub size: Vec2,
}

/// What the machine covers of the view, in cells of `CELL` pixels.
pub struct Cover {
    view: Rect,
    columns: usize,
    cells: Vec<bool>,
}

/// The cells' size, in pixels.
pub const CELL: f32 = 10.0;

impl Cover {
    pub fn new(view: Rect) -> Self {
        let of = |length: f32| (length / CELL).ceil().max(1.0) as usize;
        Self { view, columns: of(view.width()), cells: vec![false; of(view.width()) * of(view.height())] }
    }

    fn cell(&self, at: Pos2) -> Option<usize> {
        let at = at - self.view.min;
        let (x, y) = ((at.x / CELL).floor(), (at.y / CELL).floor());
        (x >= 0.0 && y >= 0.0 && (x as usize) < self.columns).then_some(y as usize * self.columns + x as usize)
    }

    pub fn mark(&mut self, at: Pos2) {
        if let Some(cell) = self.cell(at).and_then(|i| self.cells.get_mut(i)) {
            *cell = true;
        }
    }

    /// The share of `frame` the machine covers.
    fn share(&self, frame: Rect) -> f32 {
        let (nx, ny) = ((frame.width() / CELL).ceil() as usize, (frame.height() / CELL).ceil() as usize);
        let at = |i: usize, n: usize| (i as f32 + 0.5) / n as f32;
        let covered = (0..nx * ny)
            .filter(|i| {
                let p = frame.min + vec2(at(i % nx, nx) * frame.width(), at(i / nx, ny) * frame.height());
                self.cell(p).and_then(|i| self.cells.get(i)).is_some_and(|c| *c)
            })
            .count();
        covered as f32 / (nx * ny).max(1) as f32
    }
}

/// How many of the labels, given by their ranks in rising order, are written out: whole ranks while they stay within
/// `MOST`, the first in any case. Those of `ASKED_FOR` do not count.
pub fn written(ranks: &[u8]) -> u8 {
    let up_to = |rank: u8| ranks.iter().filter(|r| **r <= rank).count();
    (1..ASKED_FOR).take_while(|rank| up_to(*rank) <= MOST).last().unwrap_or(0)
}

/// The label's frame at a place.
fn frame(wish: &Wish, (ring, direction): Place) -> Rect {
    let along = Vec2::angled(std::f32::consts::TAU * direction as f32 / DIRECTIONS as f32);
    Rect::from_center_size(wish.at + along * RINGS[ring] + along * wish.size / 2.0, wish.size)
}

/// A frame for each of the `wishes`, in their order, within `room` and free of the frames `taken` (to which each is
/// added): `None` where there is none. `last` holds the places of the frame before.
pub fn place(
    wishes: &[Wish],
    room: Rect,
    taken: &mut Vec<Rect>,
    cover: &Cover,
    last: &mut HashMap<Key, Place>,
) -> Vec<Option<Rect>> {
    let mut now = HashMap::new();
    let mut frames = Vec::new();
    for wish in wishes {
        let cost = |place: Place| -> Option<f32> {
            let frame = frame(wish, place);
            // Neither the label nor the line that ties it to its point over another label.
            let end = frame.clamp(wish.at);
            let tie = |t: &Rect| (0..8).any(|i| t.contains(wish.at + (end - wish.at) * (i as f32 / 8.0)));
            if !room.contains_rect(frame)
                || taken.iter().any(|t| t.intersects(frame) || (!t.contains(wish.at) && tie(t)))
            {
                return None;
            }
            let hides = wishes.iter().filter(|w| w.key != wish.key && frame.contains(w.at)).count();
            let stays = last.get(&wish.key) == Some(&place);
            Some(RINGS[place.0] + 260.0 * cover.share(frame) + 60.0 * hides as f32 - if stays { 45.0 } else { 0.0 })
        };
        let best = (0..RINGS.len())
            .flat_map(|ring| (0..DIRECTIONS).map(move |direction| (ring, direction)))
            .filter_map(|place| Some((place, cost(place)?)))
            .min_by(|a, b| a.1.total_cmp(&b.1));
        let found = best.map(|(place, _)| (place, frame(wish, place)));
        if let Some((place, frame)) = found {
            now.insert(wish.key, place);
            // A little air between two labels.
            taken.push(frame.expand(2.0));
        }
        frames.push(found.map(|f| f.1));
    }
    *last = now;
    frames
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy_egui::egui::pos2;

    fn room() -> Rect {
        Rect::from_min_max(pos2(276.0, 58.0), pos2(1164.0, 644.0))
    }

    fn wish(n: usize, x: f32, y: f32, width: f32) -> Wish {
        Wish { key: (0, n), at: pos2(x, y), size: vec2(width, 24.0) }
    }

    /// What two parts hide, looked up a few points a frame, is in the end what one go finds: the first part after one frame,
    /// the second after the next.
    #[test]
    fn a_cover_made_bit_by_bit_is_the_whole_one() {
        use bevy::prelude::{Mat4, Transform, Vec2};
        // Seen square on from 5 m, two units of the scene high and wide on the screen.
        let part = |x: f32| Transform::from_xyz(x, 0.0, 0.5).with_scale(bevy::math::Vec3::splat(0.3));
        let job = || crate::Covered {
            places: vec![part(-0.5), part(0.5)],
            seen: Mat4::IDENTITY,
            away: Some(5.0),
            ..crate::Covered::nothing(room())
        };
        let (corner, size) = (Vec2::new(276.0, 58.0), Vec2::new(888.0, 586.0));
        let mut whole = job();
        crate::cover_more(&mut whole, corner, size, usize::MAX);
        let hidden = |job: &crate::Covered| job.cover.cells.iter().filter(|c| **c).count();
        assert!(whole.done == 2 && hidden(&whole) > 0);
        let mut bits = job();
        crate::cover_more(&mut bits, corner, size, 1);
        assert_eq!((bits.done, 2 * hidden(&bits)), (1, hidden(&whole)));
        crate::cover_more(&mut bits, corner, size, 1);
        assert!(bits.done == 2 && bits.cover.cells == whole.cover.cells);
    }

    /// Four motors on a plate seen nearly edge-on, as a four-arm delta shows them at 1600 x 900: their points in one row,
    /// the view's controls over the left one. All four find a place, none over another, over the controls or over
    /// another's point; and the next frame, the points a few pixels on, they move with them and not elsewhere.
    #[test]
    fn labels_whose_points_lie_in_a_row_all_find_room_and_keep_it() {
        let controls = Rect::from_min_max(pos2(276.0, 58.0), pos2(675.6, 238.0));
        let points = [(737.3, 209.4, 146.7), (671.0, 209.6, 143.8), (771.8, 209.8, 141.4), (700.4, 210.1, 148.0)];
        let at = |shift: f32| -> Vec<Wish> {
            points.iter().enumerate().map(|(i, p)| wish(i, p.0 + shift, p.1, p.2)).collect()
        };
        let (cover, mut last) = (Cover::new(room()), HashMap::new());
        let mut frames = |shift: f32| -> Vec<Rect> {
            let mut taken = vec![controls];
            let frames = place(&at(shift), room(), &mut taken, &cover, &mut last);
            frames.into_iter().map(|f| f.expect("room for every label")).collect()
        };
        let first = frames(0.0);
        for (i, a) in first.iter().enumerate() {
            assert!(room().contains_rect(*a) && !a.intersects(controls), "{a:?}");
            assert!(first[i + 1..].iter().all(|b| !a.intersects(*b)), "{first:?}");
            assert!(at(0.0).iter().all(|w| !a.contains(w.at)), "{a:?} over a point");
        }
        for (a, b) in first.iter().zip(frames(3.0)) {
            assert!((b.min - a.min - vec2(3.0, 0.0)).length() < 1e-2, "{a:?} then {b:?}");
        }
    }

    /// A label goes off the machine where there is room beside it: a point in the middle of a part 100 pixels wide has
    /// its label beside the part, not on it.
    #[test]
    fn a_label_stands_beside_the_machine_not_on_it() {
        let mut cover = Cover::new(room());
        (0..500).for_each(|i| cover.mark(pos2(650.0 + (i % 10) as f32 * CELL, 100.0 + (i / 10) as f32 * CELL)));
        let found = place(&[wish(0, 700.0, 300.0, 100.0)], room(), &mut Vec::new(), &cover, &mut HashMap::new());
        assert!(cover.share(found[0].unwrap()) < 0.1, "{found:?}");
    }

    /// Six motors and seven other values are more than are written: the motors alone; three of each all are.
    #[test]
    fn too_many_values_leave_the_later_ranks_as_dots() {
        assert_eq!(written(&[0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1]), 0);
        assert_eq!(written(&[0, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2]), 1);
    }
}
