//! Motion as a camera has it: what turns so fast that its teeth or its thread pass by more than half their pitch from one
//! picture to the next. Drawn at the angles it happens to have, it would seem to stand or to run backwards, and its motion
//! vector says as little; what an eye or an open shutter gets of it is the mean over its turn: a smooth body up to the
//! ground of the gaps, and above it a haze as dense as the teeth fill the ring. Slower turns, and all that travels, are
//! blurred along their motion vectors (`stage::light_stage`).

use crate::look::Design;
use crate::solid::{Pieces, Skin, round_bar, teeth, turned, wheel};
use bevy::prelude::*;

/// The share of a picture's time the shutter is open: half, a film camera's 180 degrees.
pub const SHUTTER: f32 = 0.5;
/// How many samples along the motion a pixel takes, to either side.
pub const SAMPLES: u32 = 8;

/// The design a part is drawn in that is drawn as `now`, is `size` large and went on by `turns` since the last picture: its
/// mean from half a pitch on, itself again below four tenths, so that it does not flicker between them.
pub fn design(now: Design, size: Vec3, turns: f64) -> Design {
    let of = |pitch: f32| turns.abs() * teeth(size.x / 2.0, pitch) as f64;
    match now {
        Design::Pulley(pitch) if of(pitch) > 0.5 => Design::SpunPulley(pitch),
        Design::SpunPulley(pitch) if of(pitch) < 0.4 => Design::Pulley(pitch),
        Design::Pinion(pitch) if of(pitch) > 0.5 => Design::SpunPinion(pitch),
        Design::SpunPinion(pitch) if of(pitch) < 0.4 => Design::Pinion(pitch),
        // A thread comes again once a turn.
        Design::Screw(lead) if turns.abs() > 0.5 => Design::SpunScrew(lead),
        Design::SpunScrew(lead) if turns.abs() < 0.4 => Design::Screw(lead),
        same => same,
    }
}

/// Whether a belt that went on by `teeth` since the last picture is drawn with its teeth's mean, as `design` has it.
pub fn belt(is: bool, teeth: f32) -> bool {
    teeth > if is { 0.4 } else { 0.5 }
}

/// A pulley's mean over a turn. Its teeth fill half the ring they stand in.
pub fn spun_pulley(radius: f32, length: f32, pitch: f32) -> Pieces {
    let (outer, inner) = crate::solid::tooth(radius, pitch);
    let (body, h) = (round_bar(inner, 0.88 * length, 0.0), 0.44 * length);
    vec![(Skin::Body, wheel(radius, length, body)), (Skin::Haze, turned(&[[outer, -h], [outer, h]]))]
}

/// A pinion's mean over a turn, between the ground and the tips of its teeth.
pub fn spun_pinion(radius: f32, length: f32, pitch: f32) -> Pieces {
    let m = 2.0 * radius / teeth(radius, pitch) as f32;
    let h = 0.5 * length;
    let (ground, tip) = (radius - 1.25 * m, radius + m);
    vec![(Skin::Body, round_bar(ground, length, 0.0)), (Skin::Haze, turned(&[[tip, -h], [tip, h]]))]
}

/// A screw's mean over a turn: its groove is half a lead wide, so half of what lies above its ground is there.
pub fn spun_screw(radius: f32, length: f32, lead: f32) -> Pieces {
    let deep = crate::solid::groove(radius, lead);
    let h = length / 2.0;
    vec![(Skin::Body, round_bar(radius - deep, length, 0.0)), (Skin::Haze, turned(&[[radius, -h], [radius, h]]))]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand: a pulley of 20 mm radius for a 5 mm belt has 2 pi 20 / 5 = 25 teeth. At 3000 rpm behind a gearbox of 5 it turns
    /// 10 times a second, 1/14.4 turn a picture at 144 a second: 1.74 teeth, so its mean is drawn. At a tenth of the speed they
    /// go on by 0.17, which is seen. Between 0.4 and 0.5 it stays as it is.
    #[test]
    fn teeth_that_pass_too_fast_to_follow_are_drawn_as_their_mean() {
        let (size, sharp, spun) = (Vec3::new(0.04, 0.03, 0.04), Design::Pulley(0.005), Design::SpunPulley(0.005));
        assert_eq!(teeth(0.02, 0.005), 25);
        assert_eq!(design(sharp, size, 10.0 / 144.0), spun);
        assert_eq!(design(spun, size, -1.0 / 144.0), sharp);
        for now in [sharp, spun] {
            assert_eq!(design(now, size, 0.45 / 25.0), now);
        }
        // A thread needs half a turn, and a motor has none.
        assert_eq!(design(Design::Screw(0.01), size, 0.3), Design::Screw(0.01));
        assert_eq!(design(Design::Screw(0.01), size, -0.6), Design::SpunScrew(0.01));
        assert_eq!(design(Design::Motor, size, 3.0), Design::Motor);
    }

    /// The mean is the same at every angle: each of its points stands at the same radii as those turned by any other angle; it
    /// reaches as far as the teeth and its solid part no further than their ground: under a belt of 5 mm 0.11 and 0.43 of that
    /// inside the 20 mm the belt runs at, 19.45 and 17.85 mm.
    #[test]
    fn the_mean_is_round_and_as_large_as_the_part() {
        for (pieces, outer, inner) in
            [(spun_pulley(0.02, 0.03, 0.005), 0.01945, 0.01785), (spun_screw(0.01, 0.5, 0.01), 0.01, 0.0088)]
        {
            let haze = pieces.iter().find(|(skin, _)| *skin == Skin::Haze).unwrap();
            assert!(haze.1.points().all(|(p, _)| (p.xz().length() - outer).abs() < 1e-6));
            // Of the body, the radii of the piece between the flanges.
            let radii: Vec<f32> = pieces[0].1.points().map(|(p, _)| p.xz().length()).collect();
            assert!(radii.iter().any(|r| (r - inner).abs() < 1e-6), "{inner}");
        }
    }
}
