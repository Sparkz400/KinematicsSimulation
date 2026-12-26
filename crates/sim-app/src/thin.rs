//! Rods, beams and cables thinner on screen than a line can be drawn without breaking up into dots that crawl as the view
//! turns: drawn that wide instead, and as much fainter, so that what reaches the eye stays the same. Parts wide enough are
//! drawn as ever, and cost nothing more.

use crate::*;
use bevy::camera::RenderTarget;

/// The least width of a line whose edges `Smaa` finds everywhere along it, pixels.
const LEAST: f32 = 1.5;
/// Longer than so many times its width a thing is a line; what is not just gets small.
const LONG: f32 = 8.0;
/// How finely the size of a pixel is told apart: not every step of a zoom draws anew.
const STEP: f32 = 1.1;

/// Where the view's camera stands, looks and how large a pixel of its picture is there.
#[derive(Resource, Default, Clone, Copy)]
pub struct Seen {
    eye: Vec3,
    ahead: Vec3,
    /// A pixel's width, m: everywhere in a parallel view, else at 1 m from the eye. 0: nothing is widened.
    pixel: f32,
    parallel: bool,
}

/// Keeps `Seen`, after the camera and its picture were set for this frame.
pub fn see(
    state: Res<State>,
    view: Single<(&Transform, &Projection, &RenderTarget), With<WorldCamera>>,
    mut seen: ResMut<Seen>,
) {
    let (at, lens, target) = view.into_inner();
    let sharp = if let RenderTarget::Image(picture) = target { picture.scale_factor } else { 1.0 };
    let high = (state.view_rect[3] - state.view_rect[1]) * sharp;
    let (across, parallel) = match lens {
        Projection::Perspective(lens) => (2.0 * (lens.fov / 2.0).tan(), false),
        Projection::Orthographic(lens) => match lens.scaling_mode {
            ScalingMode::FixedVertical { viewport_height } => (viewport_height * lens.scale, true),
            _ => (0.0, true),
        },
        _ => (0.0, true),
    };
    // A picture that is the mean of many has no need of it, and rays meet only what is not see-through (`live`).
    let off = high <= 0.0 || state.posed.is_some() || live::on(&state);
    *seen = Seen { eye: at.translation, ahead: *at.forward(), pixel: if off { 0.0 } else { across / high }, parallel };
}

impl Seen {
    /// An eye at `eye` that looks along -z, to which a pixel is `pixel` wide at 1 m.
    #[cfg(test)]
    pub fn from(eye: Vec3, pixel: f32) -> Self {
        Self { eye, ahead: Vec3::NEG_Z, pixel, parallel: false }
    }

    /// The nearest visible point sets the roundness for the entire sweep.
    /// For an inscribed n-gon the maximum silhouette error is r(1-cos(pi/n)).
    /// Limit that error to 0.2 px up to the close-up cap. Use a fine mesh
    /// in an export, where the view's size says nothing about the output.
    pub fn sides(&self, points: &[Vec3], radius: f32) -> usize {
        if self.pixel <= 0.0 {
            return 48;
        }
        let depth = if self.parallel {
            1.0
        } else {
            points.iter().map(|&p| (p - self.eye).dot(self.ahead)).fold(f32::INFINITY, f32::min)
        };
        let pixel = depth * self.pixel;
        // Upper bounds rounded outwards for 8, 14 and 24 sides.
        for (sides, error) in [(8, 0.07613), (14, 0.02508), (24, 0.00856)] {
            if radius * error <= 0.2 * pixel {
                return sides;
            }
        }
        48
    }

    /// How large a pixel is at `at`, m; 0 for a picture whose size the view does not know, and behind the eye.
    pub fn pixel(&self, at: Vec3) -> f32 {
        self.pixel * if self.parallel { 1.0 } else { (at - self.eye).dot(self.ahead).max(0.0) }
    }

    /// The least width of a line at `at`, m.
    fn least(&self, at: Vec3) -> f32 {
        let pixel = self.pixel(at);
        if pixel > 0.0 { LEAST * STEP.powf(pixel.log(STEP).ceil()) } else { 0.0 }
    }

    /// How much wider each way a part `size` large at `at` is drawn, and how much of it is to be seen (1: all).
    pub fn part(&self, at: Vec3, size: Vec3) -> (Vec3, f32) {
        let least = self.least(at);
        let [long, middle, _] = {
            let mut sorted = size.to_array();
            sorted.sort_by(|a, b| b.total_cmp(a));
            sorted
        };
        if middle >= least && size.min_element() >= least || long < LONG * least {
            return (Vec3::ONE, 1.0);
        }
        // What is wide one way (a strip, a sheet) is not fainter for it: it is seen from that side too.
        // Ease the change over four pixels of projected length. Crossing
        // the cut-off used to make a thin short segment pop in all at once.
        let t = ((long / least - LONG) / 4.0).clamp(0.0, 1.0);
        let width = t * t * (3.0 - 2.0 * t) * least;
        if width == 0.0 {
            return (Vec3::ONE, 1.0);
        }
        (size.map(|s| if s > 0.0 { (width / s).max(1.0) } else { 1.0 }), (middle / width).min(1.0))
    }

    /// The radius a round line through `at` is drawn with, and how much of it is to be seen.
    pub fn line(&self, at: Vec3, radius: f32) -> (f32, f32) {
        let least = self.least(at) / 2.0;
        if radius < least { (least, radius / least) } else { (radius, 1.0) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_detail_uses_the_near_end_and_caps_macro_views() {
        let seen = Seen { eye: Vec3::ZERO, ahead: Vec3::Z, pixel: 0.001, parallel: false };
        // At 2 m a 4 mm radius covers 2 px. Even the octagon is
        // within 2(1-cos(22.5°))=0.1523 px. At 1 m it needs 14 sides.
        let points = [Vec3::Z * 2., Vec3::Z];
        assert_eq!(seen.sides(&points[..1], 0.004), 8);
        assert_eq!(seen.sides(&points, 0.004), 14);
        assert_eq!(seen.sides(&points, 0.018), 24);
        assert_eq!(seen.sides(&points, 0.05), 48);
        assert_eq!(Seen::default().sides(&points, 0.004), 48);
    }

    /// From 20 m, looked at under 45 degrees on 1000 pixels, a pixel is 2 * 20 * tan 22.5 degrees / 1000 = 16.57 mm, told apart
    /// as 1.1^-43 = 16.60 mm, 1.5 of them 24.90 mm. A beam of 45 x 70 mm stays as it is; a rod of 10 mm is drawn 2.490 times as
    /// thick with 0.4016 of it to be seen; a flat bar of 5 x 100 mm 4.980 times as thick, all of it; a screw 40 mm long stays, and so does everything where nothing is to be widened. At 2 m the rod stays too.
    #[test]
    fn a_line_is_a_pixel_and_a_half_wide_and_as_much_fainter() {
        let pixel = 2.0 * (std::f32::consts::FRAC_PI_8).tan() / 1000.0;
        let seen = Seen { eye: Vec3::Z * 20.0, ahead: Vec3::NEG_Z, pixel, parallel: false };
        let near = |a: (Vec3, f32), b: ([f32; 3], f32)| {
            assert!(a.0.distance(b.0.into()) < 3e-3 && (a.1 - b.1).abs() < 1e-3, "{a:?} for {b:?}");
        };
        near(seen.part(Vec3::ZERO, Vec3::new(0.045, 5.0, 0.07)), ([1.0; 3], 1.0));
        near(seen.part(Vec3::ZERO, Vec3::new(0.01, 5.0, 0.01)), ([2.490, 1.0, 2.490], 0.4016));
        near(seen.part(Vec3::ZERO, Vec3::new(5.0, 0.1, 0.005)), ([1.0, 1.0, 4.980], 1.0));
        near(seen.part(Vec3::ZERO, Vec3::new(0.01, 0.04, 0.01)), ([1.0; 3], 1.0));
        near(seen.part(Vec3::Z * 18.0, Vec3::new(0.01, 5.0, 0.01)), ([1.0; 3], 1.0));
        near(Seen::default().part(Vec3::ZERO, Vec3::new(0.01, 5.0, 0.01)), ([1.0; 3], 1.0));
        let (radius, share) = seen.line(Vec3::ZERO, 0.004);
        assert!((radius - 0.012450).abs() < 1e-5 && (share - 0.3213).abs() < 1e-3, "{radius} {share}");
        // In a parallel view it does not depend on how far away it is.
        let flat = Seen { pixel: 0.0166, parallel: true, ..seen };
        assert_eq!(flat.line(Vec3::ZERO, 0.004), flat.line(Vec3::Z * 18.0, 0.004));
    }
}
