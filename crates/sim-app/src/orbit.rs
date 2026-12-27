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

/// The camera comes no nearer to its target, in m.
pub const NEAREST: f32 = 0.2;

/// What a gamepad or a 3D mouse asks for, each from -1 to 1: the machine moved right and down, turned as by a drag of the
/// mouse to the left and down, and the camera nearer.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Push {
    pub pan: Vec2,
    pub turn: Vec2,
    pub near: f32,
}

/// How fast that goes at the most: rad/s, factors of e per second, and view heights per second.
const TURN: f32 = 2.0;
const ZOOM: f32 = 1.4;
const PAN: f32 = 0.8;

/// What two fingers did on their way from `before` to `now`: how far their middle went, and how many times as far apart
/// they were before.
pub fn pinched(before: [Vec2; 2], now: [Vec2; 2]) -> (Vec2, f32) {
    let apart = |p: [Vec2; 2]| p[0].distance(p[1]).max(1.0);
    ((now[0] + now[1] - before[0] - before[1]) / 2.0, apart(before) / apart(now))
}

/// How fast the presentation turns, in rad/s: half a minute for once round.
pub const TURNTABLE: f32 = TAU / 30.0;

/// Two clicks within this many seconds are a double click.
pub const DOUBLE_CLICK_S: f64 = 0.4;

impl Orbit {
    /// The way the camera looks.
    pub fn rotation(&self) -> Quat {
        Quat::from_euler(EulerRot::YXZ, self.yaw, -self.pitch, 0.0)
    }

    /// Turned by so much round `pivot`, which stays where it is seen.
    pub fn turned(self, yaw: f32, pitch: f32, pivot: Vec3) -> Orbit {
        let to = Orbit { yaw: self.yaw + yaw, pitch: (self.pitch + pitch).clamp(-1.55, 1.55), ..self };
        let turn = to.rotation() * self.rotation().inverse();
        Orbit { target: pivot + turn * (self.target - pivot), ..to }
    }

    /// `factor` times as far away, but no further than `farthest`, with `at` staying where it is seen: camera and target
    /// both go towards it.
    pub fn zoomed(self, factor: f32, at: Vec3, farthest: f32) -> Orbit {
        let distance = (self.distance * factor).clamp(NEAREST, farthest);
        Orbit { distance, target: at + (self.target - at) * (distance / self.distance), ..self }
    }

    /// Moved so that what is as far away as the target goes `by` across the view, in shares of its height, right and down.
    pub fn panned(self, by: Vec2) -> Orbit {
        let height = 2.0 * self.distance * std::f32::consts::FRAC_PI_8.tan();
        Orbit { target: self.target + self.rotation() * Vec3::new(-by.x, by.y, 0.0) * height, ..self }
    }

    /// `dt` seconds of a stick or cap held as far as `push` says.
    pub fn pushed(self, push: Push, dt: f32, farthest: f32) -> Orbit {
        // After an idle wait the clock has gone on without the hand.
        let dt = dt.min(0.05);
        self.turned(push.turn.x * TURN * dt, push.turn.y * TURN * dt, self.target)
            .zoomed((-push.near * ZOOM * dt).exp(), self.target, farthest)
            .panned(push.pan * PAN * dt)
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
        let distance = self.distance * (goal.distance / self.distance).powf(share);
        // The target covers the same share of its way as the distance of its own: what a zoom keeps under the pointer
        // stays there on the way too.
        let nearer = goal.distance - self.distance;
        let along = if nearer.abs() > 1e-3 * goal.distance { (distance - self.distance) / nearer } else { share };
        Orbit {
            yaw: yaw + (goal.yaw - yaw) * share,
            pitch: self.pitch + (goal.pitch - self.pitch) * share,
            distance,
            target: self.target + (goal.target - self.target) * along,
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

    /// Where the camera stands, and in which direction from it a point is, in its own axes.
    fn seen(o: &Orbit, p: Vec3) -> Vec3 {
        (o.rotation().inverse() * (p - o.target) - Vec3::Z * o.distance).normalize()
    }

    /// By hand: from 2 m in front of the origin, looking along -z, a wheel notch over the point (1, 0, 0) makes 1.8 m of the
    /// distance and puts the target at 1 + 0.9 (0 - 1) = 0.1, so that the point is still 1 / 2 = 0.9 / 1.8 to the right.
    /// So it is at every moment of the glide there, and where the zoom comes to its end.
    #[test]
    fn a_zoom_keeps_what_is_under_the_pointer() {
        let from = Orbit { yaw: 0.0, pitch: 0.0, distance: 2.0, target: Vec3::ZERO };
        let at = Vec3::new(1.0, 0.0, 0.0);
        let to = from.zoomed(0.9, at, 20.0);
        assert!((to.distance - 1.8).abs() < 1e-6 && (to.target - Vec3::new(0.1, 0.0, 0.0)).length() < 1e-6, "{to:?}");
        let at = Vec3::new(0.4, 0.3, -0.7);
        for factor in [0.9, 0.3, 1e-6, 3.0, 1e6] {
            let to = from.zoomed(factor, at, 20.0);
            assert!((NEAREST..=20.0).contains(&to.distance));
            let mut on_the_way = from;
            for _ in 0..200 {
                on_the_way = on_the_way.towards(&to, 1.0 / 60.0);
                assert!((seen(&on_the_way, at) - seen(&from, at)).length() < 1e-4, "{factor} {on_the_way:?}");
                // Never past the goal.
                assert!((on_the_way.distance - to.distance) * (from.distance - to.distance) >= -1e-6);
            }
            assert_eq!(on_the_way, to);
        }
    }

    /// By hand: a quarter turn to the left round the point (1, 0, 0) takes the target from the origin, 1 m to the left of
    /// it, to 1 m behind it, (1, 0, 1): R_y(90) (-1, 0, 0) = (0, 0, 1). The camera, 2 m along +z from the target before,
    /// then stands 2 m along +x from it, at (3, 0, 1), and has the point as far off and in the same direction as before.
    #[test]
    fn a_turn_goes_round_the_point_picked() {
        let from = Orbit { yaw: 0.0, pitch: 0.0, distance: 2.0, target: Vec3::ZERO };
        let pivot = Vec3::new(1.0, 0.0, 0.0);
        let to = from.turned(std::f32::consts::FRAC_PI_2, 0.0, pivot);
        assert!((to.target - Vec3::new(1.0, 0.0, 1.0)).length() < 1e-6, "{to:?}");
        assert!((to.rotation() * Vec3::Z * 2.0 + to.target - Vec3::new(3.0, 0.0, 1.0)).length() < 1e-6);
        assert!((seen(&to, pivot) - seen(&from, pivot)).length() < 1e-6);
        // The pitch ends short of straight down, and with it what goes round.
        let down = from.turned(0.3, 9.0, pivot);
        assert_eq!(down.pitch, 1.55);
        assert!((seen(&down, pivot) - seen(&from, pivot)).length() < 1e-5);
        // Round its own target it only turns.
        assert_eq!(from.turned(0.3, 0.2, Vec3::ZERO).target, Vec3::ZERO);
    }

    /// By hand: fingers 100 apart that go to 200 apart, their middle 10 to the right, bring what they hold twice as near:
    /// half the distance. A stick held right for 0.05 s moves by 0.8 * 0.05 = 0.04 of the view's height, which at 2 m is
    /// 0.04 * 2 * 2 tan 22.5 = 0.0663 m, the camera to the left.
    #[test]
    fn fingers_and_sticks_move_the_camera_as_far_as_they_say() {
        let v = Vec2::new;
        let (middle, factor) = pinched([v(0.0, 0.0), v(100.0, 0.0)], [v(-40.0, 0.0), v(160.0, 0.0)]);
        assert_eq!((middle, factor), (v(10.0, 0.0), 0.5));
        let from = Orbit { yaw: 0.0, pitch: 0.0, distance: 2.0, target: Vec3::ZERO };
        let to = from.pushed(Push { pan: Vec2::X, ..default() }, 3.0, 20.0);
        assert!((to.target - Vec3::new(-0.0663, 0.0, 0.0)).length() < 1e-4, "{to:?}");
        assert_eq!(from.pushed(Push::default(), 0.01, 20.0), from);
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
