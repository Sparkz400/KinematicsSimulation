//! A workpiece's frame (`sim_components::frame`): what an arc away from the frame's origin becomes, against hand values.
//! Written for what the mutation run of 24 December 2026 found that no test noticed.

use sim_components::frame::Frame;
use sim_components::path::Piece;
use sim_components::program::Run;
use sim_components::rigid::rpy;
use sim_core::{AxisInfo, Config};
use std::f64::consts::FRAC_PI_2;

fn axes(ids: &[&'static str]) -> Vec<AxisInfo> {
    let unit = |id: &str| if ["x", "y", "z"].contains(&id) { "m" } else { "rad" };
    let one = |id: &&'static str| AxisInfo {
        id,
        key: id,
        unit: unit(id),
        min: -9.0,
        max: 9.0,
        max_vel: 1.0,
        max_acc: 1.0,
        max_jerk: 1.0,
    };
    ids.iter().map(one).collect()
}

/// `piece` from `start` on the axes `ids`, with a cap of 0.2 m/s, placed by a frame at `origin` turned by `turn`.
fn placed(ids: &[&'static str], origin: [f64; 3], turn: [f64; 3], start: &[f64], piece: Piece) -> (Piece, f64) {
    let mut runs = [Run { feed: Some(0.2), caps: vec![0.2], pieces: vec![piece], corner: None, dwell_s: 0.0 }];
    Frame { origin, turn: rpy(turn) }.place(&axes(ids), start, &mut runs);
    (runs[0].pieces[0].clone(), runs[0].caps[0])
}

fn near(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9)
}

/// A config gives a place, a turn, or both; what it leaves out is nothing. A quarter about z takes x to y.
#[test]
fn a_frame_is_what_the_config_gives_of_it() {
    let of = |text: &str| Frame::of(&Config::parse(&format!("format_version = 1\n[program]\n{text}")).unwrap());
    assert_eq!(of("").unwrap(), None);
    let moved = of("frame_origin_m = [0.1, 0.2, 0.3]").unwrap().unwrap();
    assert_eq!((moved.origin, moved.turn), ([0.1, 0.2, 0.3], rpy([0.0; 3])));
    let turned = of(&format!("frame_turn_rad = [0.0, 0.0, {FRAC_PI_2}]")).unwrap().unwrap();
    assert!(turned.origin == [0.0; 3] && near(&turned.turn[1], &[1.0, 0.0, 0.0]), "{turned:?}");
    // Whose second axis is none of x, y and z has no plane to turn a path in.
    let refused = Frame { origin: [0.1, 0.0, 0.0], ..moved }.start(&axes(&["x", "a"]), &[0.0, 0.0]).unwrap_err();
    assert_eq!((refused.key, &refused.detail[..]), ("program-error-frame", "x, a"));
    assert_eq!(of("frame_origin_m = [0.1, 0.2]").unwrap_err().detail(), "program.frame_origin_m");
}

/// Around c = (0.5, 0.2, 0.3), from c + (0.1, 0, 0). A quarter counterclockwise to c + (0, 0.1, 0) turns about +z. The frame
/// turned a quarter about x takes (x, y, z) to (x, -z, y): its axis is -y, from where a path looks at an upright plane, so it
/// stays counterclockwise; the centre goes to (0.5, -0.3, 0.2), the end to (0.5, -0.3, 0.3). A half turn from c + (0.06, 0,
/// 0.08) to the point across, no plane stated, lies in x-z and is seen from -y: axis -y. The frame turned a quarter about z
/// takes (x, y, z) to (-y, x, z): axis +x, the centre at (-0.2, 0.5, 0.3), the end at (-0.2, 0.44, 0.22).
#[test]
fn an_arc_away_from_the_origin_keeps_its_plane_and_its_sense() {
    let arc = |to: [f64; 3]| Piece::Arc { to: to.into(), centre: vec![0.5, 0.2, 0.3], clockwise: false, plane: None };
    for (start, to, turn, hand) in [
        (
            [0.6, 0.2, 0.3],
            [0.5, 0.3, 0.3],
            [FRAC_PI_2, 0.0, 0.0],
            [[0.5, -0.3, 0.3], [0.5, -0.3, 0.2], [0.0, -1.0, 0.0]],
        ),
        (
            [0.56, 0.2, 0.38],
            [0.44, 0.2, 0.22],
            [0.0, 0.0, FRAC_PI_2],
            [[-0.2, 0.44, 0.22], [-0.2, 0.5, 0.3], [1.0, 0.0, 0.0]],
        ),
    ] {
        let (piece, _) = placed(&["x", "y", "z"], [0.0; 3], turn, &start, arc(to));
        let Piece::Arc { to, centre, clockwise, plane: Some(axis) } = piece else { panic!("{piece:?}") };
        assert!(near(&to, &hand[0]) && near(&centre, &hand[1]) && near(&axis, &hand[2]), "{to:?} {centre:?} {axis:?}");
        assert!(!clockwise, "{turn:?}");
    }
}

/// The time of a move stays though the frame turns the tool. A quarter of 0.1 m radius is 0.15708 m long, while the tool turns
/// 0.2 rad about x: sqrt(0.024674 + 0.04) = 0.25431 in the planner's units. In a frame turned a quarter about z the tool goes
/// from (0, 0, 1.570796) to the vector of Rz(90) Rx(0.2): cos(a/2) = cos 45 cos 0.1 = 0.703574, so a = 1.580763 about
/// (0.0993403, 0.0993403, 0.990082), (0.157032, 0.157032, 1.565086). Those lie sqrt(0.0493510) apart: sqrt(0.024674 +
/// 0.0493510) = 0.272076, the cap 0.2 * 0.272076 / 0.25431 = 0.213971 m/s.
#[test]
fn an_arc_with_a_turning_tool_takes_as_long_in_the_frame() {
    let arc = Piece::Arc {
        to: vec![0.2, 0.2, 0.0, 0.2, 0.0, 0.0],
        centre: vec![0.2, 0.1, 0.0],
        clockwise: false,
        plane: None,
    };
    let arm = ["x", "y", "z", "rx", "ry", "rz"];
    let (_, cap) = placed(&arm, [0.0; 3], [0.0, 0.0, FRAC_PI_2], &[0.3, 0.1, 0.0, 0.0, 0.0, 0.0], arc);
    assert!((cap - 0.213971).abs() < 2e-6, "{cap}");
}

/// An arm's tool turned 0.2 rad about x at (0.2, 0.1, 0), in a frame a quarter about z: the place goes to (-0.1, 0.2, 0), the turn
/// to that of the test above, (0.157032, 0.157032, 1.565086), all of it by the rotation vector: none of its three
/// numbers is an axis that turns about z on its own. A machine with such an axis, c, adds the quarter to it.
#[test]
fn a_pose_turns_with_the_frame() {
    let of = |ids: &[&'static str], to: Vec<f64>| {
        let start = vec![0.0; to.len()];
        let (piece, _) = placed(ids, [0.0; 3], [0.0, 0.0, FRAC_PI_2], &start, Piece::Line(to));
        let Piece::Line(to) = piece else { panic!("{piece:?}") };
        to
    };
    let arm = of(&["x", "y", "z", "rx", "ry", "rz"], vec![0.2, 0.1, 0.0, 0.2, 0.0, 0.0]);
    let hand = [-0.1, 0.2, 0.0, 0.157032, 0.157032, 1.565086];
    assert!(arm.iter().zip(hand).all(|(a, b)| (a - b).abs() < 2e-6), "{arm:?}");
    assert!(near(&of(&["x", "y", "z", "c"], vec![0.2, 0.1, 0.0, 0.3]), &[-0.1, 0.2, 0.0, 0.3 + FRAC_PI_2]));
}
