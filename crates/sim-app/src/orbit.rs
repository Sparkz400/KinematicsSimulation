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

#[cfg(test)]
mod tests {
    use super::*;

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
