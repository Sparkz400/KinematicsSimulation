//! The rigid model for ROS 2: URDF with a ros2_control block, a description package around it, and the cycle or path as a
//! `trajectory_msgs/JointTrajectory`.

use super::{ConfigError, Rigid, inertia, num, refused, xml};
use crate::{Command, Sim};
use sim_core::model::{AxisJoint, Joint};
use sim_core::{Config, MachineEntry};
use std::fmt::Write;

const NOTE: &str = "Written by KinematicsSimulation. SI units. Links and joints of the rigid model, without the payload. A joint's
     friction and damping hold its motor's seen through the gear, its effort the motor's peak torque through the gear without
     losses. A URDF has no place for the motors' rotor inertia. Links have no pictures or collision bodies: the 3MF and STEP
     exports have the shapes. An inertia of mass x (1 mm)^2 stands where the machine knows none and none acts.";

/// A URDF's roll, pitch, yaw of a rotation, R = Rz(yaw) Ry(pitch) Rx(roll).
pub(super) fn rpy_of(m: &crate::rigid::M3) -> [f64; 3] {
    let pitch = (-m[2][0]).clamp(-1.0, 1.0).asin();
    // Pitched to the pole only the sum of roll and yaw is told: all of it as yaw.
    if pitch.cos() < 1e-9 {
        return [0.0, pitch, (-m[0][1]).atan2(m[1][1])];
    }
    [m[2][1].atan2(m[2][2]), pitch, m[1][0].atan2(m[0][0])]
}

fn origin(rot: &crate::rigid::M3, pos: &[f64; 3]) -> String {
    format!("<origin xyz=\"{}\" rpy=\"{}\"/>", super::nums(pos), super::nums(&rpy_of(rot)))
}

pub(super) fn urdf(name: &str, rigid: &Rigid) -> Result<String, ConfigError> {
    let model = &rigid.model;
    // A URDF is a tree: a closed chain without its closure would be another machine.
    if !model.loops.is_empty() {
        return Err(refused("error-export-tree", ""));
    }
    let mut out = format!(
        "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<!-- {NOTE} -->\n<robot name=\"{}\">\n  <link name=\"base_link\"/>\n",
        xml(name)
    );
    let mut control = String::new();
    for (k, b) in model.bodies.iter().enumerate().filter(|(_, b)| !b.payload) {
        let link = xml(&b.name);
        let parent = b.parent.map_or("base_link".into(), |p| xml(&model.bodies[p].name));
        let [xx, yy, zz, xy, xz, yz] = inertia(b.mass, &b.inertia).map(num);
        let still = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        _ = write!(
            out,
            "  <link name=\"{link}\">\n    <inertial>\n      {}\n      <mass value=\"{}\"/>\n      \
             <inertia ixx=\"{xx}\" ixy=\"{xy}\" ixz=\"{xz}\" iyy=\"{yy}\" iyz=\"{yz}\" izz=\"{zz}\"/>\n    \
             </inertial>\n  </link>\n",
            origin(&still, &b.com),
            num(b.mass)
        );
        let place = origin(&b.rot, &b.pos);
        let Joint::Axis(j) = &b.joint else {
            _ = write!(
                out,
                "  <joint name=\"{link}_mount\" type=\"fixed\">\n    <parent link=\"{parent}\"/>\n    \
                 <child link=\"{link}\"/>\n    {place}\n  </joint>\n"
            );
            continue;
        };
        let (joint, motors) = (xml(&j.name), rigid.motors_on(k).collect::<Vec<_>>());
        let through = |f: fn(&sim_core::model::Motor) -> f64, power: i32| -> f64 {
            motors.iter().map(|(i, per)| f(&model.motors[*i]) * per.abs().powi(power)).sum()
        };
        let (low, high) = j.range.unwrap_or((-std::f64::consts::PI, std::f64::consts::PI));
        _ = write!(
            out,
            "  <joint name=\"{joint}\" type=\"{}\">\n    <parent link=\"{parent}\"/>\n    <child link=\"{link}\"/>\n    \
             {place}\n    <axis xyz=\"{}\"/>\n    <limit lower=\"{}\" upper=\"{}\" effort=\"{}\" velocity=\"{}\"/>\n    \
             <dynamics damping=\"{}\" friction=\"{}\"/>\n  </joint>\n",
            if j.sliding { "prismatic" } else { "revolute" },
            super::nums(&j.axis),
            num(low),
            num(high),
            num(rigid.effort(k)),
            num(rigid.speed(k, j)),
            num(j.viscous + through(|m| m.viscous, 2)),
            num(j.coulomb + through(|m| m.coulomb, 1))
        );
        _ = write!(
            control,
            "    <joint name=\"{joint}\">\n      <command_interface name=\"position\">\n        <param name=\"min\">{}</param>\n        \
             <param name=\"max\">{}</param>\n      </command_interface>\n      <state_interface name=\"position\"/>\n      \
             <state_interface name=\"velocity\"/>\n    </joint>\n",
            num(low),
            num(high)
        );
        // A motor that moves several joints is no SimpleTransmission; its hardware has to take the joints as they are.
        if let [(i, per)] = motors.as_slice()
            && model.motors[*i].per.len() == 1
        {
            _ = write!(
                control,
                "    <transmission name=\"{joint}_transmission\">\n      \
                 <plugin>transmission_interface/SimpleTransmission</plugin>\n      <actuator name=\"{}\" role=\"actuator1\"/>\n      \
                 <joint name=\"{joint}\" role=\"joint1\">\n        <mechanical_reduction>{}</mechanical_reduction>\n      \
                 </joint>\n    </transmission>\n",
                xml(&rigid.drives[*i].0),
                num(*per)
            );
        }
    }
    _ = write!(
        out,
        "  <!-- mock_components/GenericSystem only mirrors the commands: put the real machine's hardware plugin here. -->\n  \
         <ros2_control name=\"{}_system\" type=\"system\">\n    <hardware>\n      \
         <plugin>mock_components/GenericSystem</plugin>\n    </hardware>\n{control}  </ros2_control>\n</robot>\n",
        xml(name)
    );
    Ok(out)
}

/// A number YAML and ROS read as a double: with a point.
fn double(v: f64) -> String {
    let shown = num(v);
    if shown.contains('.') { shown } else { shown + ".0" }
}

/// A text in YAML's double quotes, whose escapes are JSON's.
fn quoted(text: &str) -> String {
    serde_json::Value::from(text).to_string()
}

/// The zip of a ROS 2 package `<machine>_description`: the URDF, its limits and controllers and a launch file.
pub(super) fn package(name: &str, rigid: &Rigid) -> Result<Vec<u8>, ConfigError> {
    let urdf = urdf(name, rigid)?;
    // A package name has small letters, digits and underscores and begins with a letter (REP 144).
    let plain: String =
        name.chars().map(|c| if c.is_ascii_alphanumeric() { c.to_ascii_lowercase() } else { '_' }).collect();
    let plain = if plain.starts_with(|c: char| c.is_ascii_lowercase()) { plain } else { format!("machine_{plain}") };
    let package = format!("{plain}_description");
    let limit = |(k, j): (usize, &AxisJoint)| {
        let mut rows = format!("  {}:\n", quoted(&j.name));
        let mut row = |what: &str, value: Option<Vec<(&str, f64)>>| {
            _ = writeln!(rows, "    has_{what}_limits: {}", value.is_some());
            for (key, v) in value.into_iter().flatten() {
                _ = writeln!(rows, "    {key}: {}", double(v));
            }
        };
        row("position", j.range.map(|(a, b)| vec![("min_position", a), ("max_position", b)]));
        row("velocity", Some(vec![("max_velocity", rigid.speed(k, j))]));
        row("acceleration", j.machine_axis.map(|a| vec![("max_acceleration", rigid.axes[a][1])]));
        row("effort", Some(vec![("max_effort", rigid.effort(k))]));
        rows
    };
    let limits: String = rigid.joints().map(limit).collect();
    let joints: String = rigid.joints().map(|(_, j)| format!("      - {}\n", quoted(&j.name))).collect();
    let files = [
        (
            "package.xml".to_string(),
            format!(
                "<?xml version=\"1.0\"?>\n<package format=\"3\">\n  <name>{package}</name>\n  <version>0.0.1</version>\n  \
                 <description>{} as rigid bodies, written by KinematicsSimulation</description>\n  \
                 <!-- Name yourself and the licence of your machine's data before you pass this on. -->\n  \
                 <maintainer email=\"todo@example.com\">todo</maintainer>\n  <license>TODO</license>\n  \
                 <buildtool_depend>ament_cmake</buildtool_depend>\n  <exec_depend>controller_manager</exec_depend>\n  \
                 <exec_depend>joint_state_broadcaster</exec_depend>\n  \
                 <exec_depend>joint_trajectory_controller</exec_depend>\n  <exec_depend>launch_ros</exec_depend>\n  \
                 <exec_depend>robot_state_publisher</exec_depend>\n  <export>\n    <build_type>ament_cmake</build_type>\n  \
                 </export>\n</package>\n",
                xml(name)
            ),
        ),
        (
            "CMakeLists.txt".into(),
            format!(
                "cmake_minimum_required(VERSION 3.8)\nproject({package})\nfind_package(ament_cmake REQUIRED)\n\
                 install(DIRECTORY urdf config launch DESTINATION share/${{PROJECT_NAME}})\nament_package()\n"
            ),
        ),
        (format!("urdf/{plain}.urdf"), urdf),
        ("config/joint_limits.yaml".into(), format!("# rad or m, s, N m or N\njoint_limits:\n{limits}")),
        (
            "config/controllers.yaml".into(),
            format!(
                "controller_manager:\n  ros__parameters:\n    update_rate: 500\n    joint_state_broadcaster:\n      \
                 type: joint_state_broadcaster/JointStateBroadcaster\n    joint_trajectory_controller:\n      \
                 type: joint_trajectory_controller/JointTrajectoryController\n\njoint_trajectory_controller:\n  \
                 ros__parameters:\n    joints:\n{joints}    command_interfaces:\n      - position\n    \
                 state_interfaces:\n      - position\n      - velocity\n"
            ),
        ),
        (
            format!("launch/{plain}.launch.py"),
            format!(
                r#""""Shows the machine to ROS and starts its controllers on the hardware plugin the URDF names."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("{package}"))
    description = {{"robot_description": (share / "urdf" / "{plain}.urdf").read_text(encoding="utf-8")}}
    return LaunchDescription(
        [
            Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[description]),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[description, str(share / "config" / "controllers.yaml")],
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster", "joint_trajectory_controller"],
            ),
        ]
    )
"#
            ),
        ),
    ];
    let files: Vec<(String, Vec<u8>)> =
        files.into_iter().map(|(at, text)| (format!("{package}/{at}"), text.into_bytes())).collect();
    Ok(sim_core::zip::zip(&files))
}

/// The time between two points of the trajectory, s: the controller joins them by cubics.
const EVERY_S: f64 = 0.01;
/// A pass that has not ended by then does not end (a wait for a part that never comes), s.
const LONGEST_S: f64 = 600.0;

/// The planned tool poses over one pass of the cycle from the start pose, or over the config's path.
fn planned(sim: &mut Sim, cfg: &Config) -> Result<Vec<(f64, Vec<f64>)>, ConfigError> {
    if let Some(path) = sim.plan_configured_path() {
        return path.map_err(|e| refused(e.key, ""));
    }
    super::robot::plain_cycle(sim, cfg)?;
    sim.command(Command::StartCycle).map_err(|e| refused(e.key, ""))?;
    let start = sim.time();
    let mut points: Vec<(f64, Vec<f64>)> = Vec::new();
    let last = cfg.array("cycle.segment")?.len() - 1;
    let mut step = 0u64;
    // Stopped in the last segment, so that it ends at rest and does not blend into the next pass.
    while sim.control.cycle_segment().is_some() {
        let time = sim.time() - start;
        if time > LONGEST_S || !sim.control.enabled() {
            return Err(refused("error-export-no-pass", ""));
        }
        if sim.control.cycle_passes() == 1 && sim.control.cycle_segment() == Some(last) {
            sim.command(Command::Stop).map_err(|e| refused(e.key, ""))?;
        }
        sim.step();
        // The plan has a new value at every profile step and stands between them; a point is where it changes, so that the
        // neighbours of `trajectory`'s differences are the plan's own.
        if step.is_multiple_of(sim.control.profile_steps()) || sim.control.cycle_segment().is_none() {
            points.push((time, sim.control.planned_pos().to_vec()));
        }
        step += 1;
    }
    Ok(points)
}

/// The cycle or path as joint positions over time.
pub(super) fn trajectory(entry: &'static MachineEntry, cfg: &Config) -> Result<String, ConfigError> {
    let rigid = Rigid::of(entry, cfg)?;
    let mut sim = Sim::new(entry, cfg)?;
    let points = planned(&mut sim, cfg)?;
    let joints: Vec<(usize, &AxisJoint)> = rigid.joints().collect();
    let n = joints.len();
    // The joints of the motors' angles: motor k's is the sum of `per` times its joints'.
    let per = |k: usize, body: usize| -> f64 {
        rigid.model.motors[k].per.iter().filter(|(b, _)| *b == body).map(|(_, per)| per).sum()
    };
    let matrix: Vec<f64> =
        (0..n).flat_map(|k| joints.iter().map(move |(b, _)| (k, *b))).map(|(k, b)| per(k, b)).collect();
    let machine = sim.planner();
    let at = |pose: &[f64]| -> Result<Vec<f64>, ConfigError> {
        let mut angles = vec![0.0; n];
        machine.inverse(pose, &mut angles);
        if crate::chain::solve_in_place(&mut matrix.clone(), &mut angles) {
            Ok(angles)
        } else {
            Err(refused("error-export-no-pass", ""))
        }
    };
    let names: Vec<String> = joints.iter().map(|(_, j)| quoted(&j.name)).collect();
    let mut out = format!(
        "# trajectory_msgs/msg/JointTrajectory, written by KinematicsSimulation: the plan, not a recording. rad or m, s.\n\
         joint_names: [{}]\npoints:\n",
        names.join(", ")
    );
    let list = |v: Vec<f64>| v.into_iter().map(double).collect::<Vec<_>>().join(", ");
    let last = points.len() - 1;
    let mut due = 0.0;
    for (i, (t, pose)) in points.iter().enumerate() {
        if *t < due - 1e-9 && i != last {
            continue;
        }
        due = t + EVERY_S;
        // At rest at both ends, else the central difference of the plan's neighbouring points.
        let speeds = if i == 0 || i == last {
            vec![0.0; n]
        } else {
            let ((t0, p0), (t1, p1)) = (&points[i - 1], &points[i + 1]);
            at(p0)?.iter().zip(at(p1)?).map(|(a, b)| (b - a) / (t1 - t0)).collect()
        };
        let nanos = (t * 1e9).round() as u64;
        _ = write!(
            out,
            "  - positions: [{}]\n    velocities: [{}]\n    time_from_start: {{sec: {}, nanosec: {}}}\n",
            list(at(pose)?),
            list(speeds),
            nanos / 1_000_000_000,
            nanos % 1_000_000_000
        );
    }
    Ok(out)
}
