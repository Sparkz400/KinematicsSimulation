//! The pose a click means (`pick::pose_on_ray`): found by least squares on `scene_point`, against hand calculations
//! and round trips on machines of three kinds of axes.

use sim_components::pick::{Refusal, pose_on_ray};
use sim_core::{Config, Machine, MachineEntry};
use sim_machines::{find, load_file};

fn build(entry: &MachineEntry) -> Box<dyn Machine> {
    let cfg: Config = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    (entry.build)(&cfg).unwrap()
}

fn portal() -> &'static MachineEntry {
    load_file(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/xyz-portal.toml")).unwrap()
}

/// The portal draws its tool at pose + (0, -0.03, 0.06): the seed (0.5, 0.25, 0.25) is at (0.5, 0.22, 0.31). A
/// vertical ray down through x = 0.7, y = 0.1 leaves the depth free (three axes reach a volume): the pose is at the
/// seed's depth, z = 0.31 in the scene, so the pose (0.7, 0.13, 0.25).
#[test]
fn a_ray_down_through_the_portals_volume_lands_at_the_seeds_depth_by_hand() {
    let machine = build(portal());
    let pose = pose_on_ray(machine.as_ref(), [0.7, 0.1, 1.0], [0.0, 0.0, -1.0], &[0.5, 0.25, 0.25]).unwrap();
    for (got, want) in pose.iter().zip([0.7, 0.13, 0.25]) {
        assert!((got - want).abs() < 1e-4, "{pose:?}");
    }
}

/// The T-gantry's two axes reach a plane: an oblique ray through the scene point of a pose gives that pose back, from
/// a seed far from it.
#[test]
fn an_oblique_ray_through_the_gantrys_plane_gives_back_the_pose_it_went_through() {
    let entry = find("t-gantry").unwrap();
    let machine = build(entry);
    let aim = [0.6, 0.25];
    let at = machine.scene_point(&aim).unwrap();
    let direction = [0.3, -0.5, 0.8];
    let origin = [at[0] - direction[0], at[1] - direction[1], at[2] - direction[2]];
    let pose = pose_on_ray(machine.as_ref(), origin, direction, &[0.1, 0.05]).unwrap();
    assert!((pose[0] - aim[0]).abs() < 1e-4 && (pose[1] - aim[1]).abs() < 1e-4, "{pose:?}");
}

/// A delta (three axes, not Cartesian): the pose's scene point is on the ray and at the seed's depth along it.
#[test]
fn a_ray_through_a_deltas_workspace_is_met_at_the_seeds_depth() {
    let entry = find("delta-d3").unwrap();
    let machine = build(entry);
    let seed = [0.1525, 0.0, -0.75];
    let at = machine.scene_point(&[0.05, 0.03, -0.8]).unwrap();
    let direction = [0.2, 0.3, -0.9];
    let len = direction.iter().map(|d| d * d).sum::<f64>().sqrt();
    let unit = direction.map(|d| d / len);
    let origin = [at[0] - unit[0], at[1] - unit[1], at[2] - unit[2]];
    let pose = pose_on_ray(machine.as_ref(), origin, direction, &seed).unwrap();
    let depth = |p: [f64; 3]| (0..3).map(|c| (p[c] - origin[c]) * unit[c]).sum::<f64>();
    let (got, want) = (machine.scene_point(&pose).unwrap(), machine.scene_point(&seed).unwrap());
    let off: f64 = (0..3).map(|c| (got[c] - origin[c]) - depth(got) * unit[c]).map(|v| v * v).sum::<f64>().sqrt();
    assert!(off < 1e-3, "{off} m off the ray");
    assert!((depth(got) - depth(want)).abs() < 1e-3, "depth {} against {}", depth(got), depth(want));
}

/// A ray that passes the workspace by is refused, and so is one through a part of the plane the axes do not reach:
/// no pose is made up.
#[test]
fn a_ray_past_the_workspace_is_refused() {
    let machine = build(portal());
    let far = pose_on_ray(machine.as_ref(), [5.0, 5.0, 1.0], [0.0, 0.0, -1.0], &[0.5, 0.25, 0.25]);
    assert_eq!(far, Err(Refusal::OutOfReach));
    let gantry = build(find("t-gantry").unwrap());
    let beyond = gantry.scene_point(&[0.5, 0.2]).unwrap();
    let off =
        pose_on_ray(gantry.as_ref(), [beyond[0] + 5.0, beyond[1], beyond[2] + 1.0], [0.0, 0.0, -1.0], &[0.1, 0.05]);
    assert_eq!(off, Err(Refusal::OutOfReach));
}
