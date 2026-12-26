//! How the 3D view's camera moves: it glides to where the mouse, a view button or a double click wants it, and turns
//! slowly round the machine on its own while the presentation is on.

use bevy::prelude::*;
use std::f32::consts::TAU;

/// Orbit camera: angles in radians around a target point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Orbit {
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub target: Vec3,
}

/// The time in which the camera covers all but a third of the way it still has, in s: short enough that a drag feels
/// direct, long enough that it swings out when the mouse stops.
const GLIDE_S: f32 = 0.075;

/// How fast the presentation turns, in rad/s: half a minute for once round.
pub const TURNTABLE: f32 = TAU / 30.0;

/// Two clicks within this many seconds are a double click.
pub const DOUBLE_CLICK_S: f64 = 0.4;

impl Orbit {
    /// The way the camera looks.
    pub fn rotation(&self) -> Quat {
        Quat::from_euler(EulerRot::YXZ, self.yaw, -self.pitch, 0.0)
    }

    /// Where the camera is `dt` seconds on, on its way to `goal`: a share of what is left each time, the shorter way
    /// round, the distance in equal ratios. Where next to nothing is left it is there, so that the window can go idle.
    pub fn towards(self, goal: &Orbit, dt: f32) -> Orbit {
        // A goal some turns on is the same place.
        let yaw = self.yaw - TAU * ((self.yaw - goal.yaw) / TAU).round();
        let left = (yaw - goal.yaw).abs().max((self.pitch - goal.pitch).abs());
        let off = (self.target - goal.target).length() / goal.distance.max(1e-3);
        if left < 2e-4 && off < 2e-4 && (self.distance / goal.distance - 1.0).abs() < 2e-4 {
            return *goal;
        }
        let share = 1.0 - (-dt / GLIDE_S).exp();
        Orbit {
            yaw: yaw + (goal.yaw - yaw) * share,
            pitch: self.pitch + (goal.pitch - self.pitch) * share,
            distance: self.distance * (goal.distance / self.distance).powf(share),
            target: self.target + (goal.target - self.target) * share,
        }
    }
}

/// The target and the distance from which a camera turned by `rotation` sees all of `points` as large as the shares
/// `free` of the view's upper and lower half allow (what floats on it at the top and at the bottom takes the rest) and in
/// the middle of what is free.
/// `aspect` is the view's, its field of view 45 degrees up and down. `flat`: without perspective, where the distance
/// only sets the scale.
pub fn frame<'a>(
    points: impl IntoIterator<Item = &'a Vec3>,
    rotation: Quat,
    aspect: f32,
    free: [f32; 2],
    flat: bool,
) -> Option<(Vec3, f32)> {
    let tan = std::f32::consts::FRAC_PI_8.tan();
    let into_camera = rotation.inverse();
    let depth = |z: f32| if flat { 0.0 } else { z };
    // A point lies inside the right edge when p.x - x <= t (z - p.z).
    // Project once for all four edges. This also runs during a presentation.
    let slopes = Vec4::new(tan * aspect, tan * aspect, tan * free[0], tan * free[1]);
    let (mut near, mut far) = (f32::MIN, f32::MAX);
    let mut edges = Vec4::splat(f32::MIN);
    for point in points {
        let p = into_camera * *point;
        near = near.max(p.z);
        far = far.min(p.z);
        edges = edges.max(Vec4::new(p.x, -p.x, p.y, -p.y) + slopes * depth(p.z));
    }
    if near < far {
        return None;
    }
    let across = |over: f32, under: f32, above: f32, below: f32| {
        (move |z: f32| (over - under + (below - above) * z) / 2.0, (over + under) / (above + below))
    };
    let (x, zx) = across(edges.x, edges.y, slopes.x, slopes.y);
    let (y, zy) = across(edges.z, edges.w, slopes.z, slopes.w);
    let middle = (near + far) / 2.0;
    // A little room round it, and never nearer than the camera draws.
    let distance = 1.04 * (zx.max(zy) - depth(middle)).max(0.1);
    let z = depth(middle) + distance;
    Some((rotation * Vec3::new(x(z), y(z), middle), distance))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand, looking along -z at two points 1 m either side of the middle, 0 m and 1 m deep, in a square view: the
    /// near one at (1, 0, 0) needs the right edge at 1 = tan (z - 0) + x, the far one at (-1, 0, -1) the left one at
    /// 1 = tan (z + 1) - x. Together 2 = tan (2 z + 1), so z = 1 / tan - 0.5 and x = tan / 2, and either point lies on
    /// its edge. Without perspective the two are 1 m from the middle: the distance is 1 / tan.
    #[test]
    fn a_frame_fits_its_points_and_no_more() {
        let tan = std::f32::consts::FRAC_PI_8.tan();
        let points = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, -1.0)];
        let (target, distance) = frame(&points, Quat::IDENTITY, 1.0, [1.0; 2], false).unwrap();
        assert!((target - Vec3::new(tan / 2.0, 0.0, -0.5)).length() < 1e-5, "{target}");
        assert!((distance / 1.04 - 1.0 / tan).abs() < 1e-5, "{distance}");
        let (target, distance) = frame(&points, Quat::IDENTITY, 1.0, [1.0; 2], true).unwrap();
        assert!(target.x.abs() < 1e-6 && (distance / 1.04 - 1.0 / tan).abs() < 1e-5, "{target} {distance}");
        // In a view of which half the height is free, a tall pair needs twice the distance.
        let tall = points.map(|p| Vec3::new(p.y, p.x, 0.0));
        let of = |free| frame(&tall, Quat::IDENTITY, 1.0, free, false).unwrap().1;
        assert!((of([0.5; 2]) / of([1.0; 2]) - 2.0).abs() < 1e-5);
        // Half of the lower half free: the 2 m take 1.5 of the view's 2 halves, so z = 2 / (1.5 tan), and the target goes
        // down to a quarter of a half below the pair's middle: -0.25 tan * 1.04 z = -0.3467 m.
        let (target, distance) = frame(&tall, Quat::IDENTITY, 1.0, [1.0, 0.5], false).unwrap();
        assert!((distance / 1.04 - 2.0 / (1.5 * tan)).abs() < 1e-5, "{distance}");
        assert!((target.y + 0.25 * 1.04 * 2.0 / 1.5).abs() < 1e-5, "{target}");
        assert_eq!(frame(&[], Quat::IDENTITY, 1.0, [1.0; 2], false), None);
    }

    /// By hand: after one `GLIDE_S` the camera has 1/e = 0.3679 of its way left, whether in one step or in many, and
    /// after 1 s it stands exactly at the goal. From 350 to 10 degrees it goes forwards over 0, not back through 180.
    #[test]
    fn the_camera_glides_to_its_goal_the_shorter_way_and_arrives() {
        let at = |yaw: f32, distance| Orbit { yaw, pitch: 0.0, distance, target: Vec3::ZERO };
        let (from, goal) = (at(350f32.to_radians(), 1.0), at(10f32.to_radians(), 2.0));
        let left = (-1f32).exp();
        let once = from.towards(&goal, GLIDE_S);
        assert!((once.yaw.to_degrees() - (10.0 - 20.0 * left)).abs() < 1e-3, "{}", once.yaw.to_degrees());
        assert!((once.distance - 2f32.powf(1.0 - left)).abs() < 1e-5, "{}", once.distance);
        let many = (0..10).fold(from, |o, _| o.towards(&goal, GLIDE_S / 10.0));
        assert!((many.yaw - once.yaw).abs() < 1e-5 && (many.distance - once.distance).abs() < 1e-5);
        assert_eq!((0..60).fold(from, |o, _| o.towards(&goal, 1.0 / 60.0)), goal);
    }
}
