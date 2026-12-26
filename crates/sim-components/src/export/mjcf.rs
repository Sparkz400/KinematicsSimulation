//! The rigid model as MuJoCo's XML (MJCF).

use super::{ConfigError, Rigid, inertia, num, nums, xml};
use crate::rigid::{log, quaternion};
use sim_core::model::Joint;
use std::fmt::Write;

/// Beside what the file holds; an XML comment has no double hyphen.
const NOTE: &str = "Written by KinematicsSimulation. SI units, angles in rad. Rigid bodies: each motor's rotor is the joint's
     armature through the gear, its friction and the joint's are damping and frictionloss, its peak torque the control range.
     Not in it: gearbox efficiency, elasticity, backlash and no-load drag, stiction, ripple, controllers, the weight of
     belt runs and cable chains, end stop stiffness. An inertia of mass x (1 mm)^2 stands where the machine knows none and
     none acts. Spheres mark the centres of mass and touch nothing.";

pub(super) fn write(name: &str, rigid: &Rigid) -> Result<String, ConfigError> {
    let model = &rigid.model;
    let mut out = format!(
        "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<!-- {NOTE} -->\n<mujoco model=\"{}\">\n  \
         <compiler angle=\"radian\" autolimits=\"true\"/>\n  \
         <option gravity=\"0 0 {}\" timestep=\"0.0005\" integrator=\"implicitfast\"/>\n  <worldbody>\n",
        xml(name),
        num(-model.gravity)
    );
    for k in (0..model.bodies.len()).filter(|k| model.bodies[*k].parent.is_none()) {
        body(rigid, k, 2, &mut out);
    }
    out.push_str("  </worldbody>\n");
    // A motor that moves several joints pulls on their weighted sum, its own angle.
    let shared: Vec<usize> = (0..model.motors.len()).filter(|i| model.motors[*i].per.len() > 1).collect();
    if !shared.is_empty() {
        out.push_str("  <tendon>\n");
        for &i in &shared {
            let motor = &model.motors[i];
            _ = writeln!(
                out,
                "    <fixed name=\"{}\" damping=\"{}\" frictionloss=\"{}\">",
                xml(&rigid.drives[i].0),
                num(motor.viscous),
                num(motor.coulomb)
            );
            for (b, per) in &motor.per {
                let joint = model.bodies[*b].axis_joint().map_or("", |j| &j.name);
                _ = writeln!(out, "      <joint joint=\"{}\" coef=\"{}\"/>", xml(joint), num(*per));
            }
            out.push_str("    </fixed>\n");
        }
        out.push_str("  </tendon>\n");
    }
    if !model.loops.is_empty() {
        out.push_str("  <equality>\n");
        for pin in &model.loops {
            _ = writeln!(
                out,
                "    <connect body1=\"{}\" body2=\"{}\" anchor=\"{}\" solref=\"0.002 1\" solimp=\"0.99 0.999 0.001\"/>",
                xml(&model.bodies[pin.body].name),
                xml(&model.bodies[pin.onto].name),
                nums(&pin.at)
            );
        }
        out.push_str("  </equality>\n");
    }
    out.push_str("  <actuator>\n");
    for (motor, (id, peak, _)) in model.motors.iter().zip(&rigid.drives) {
        let (on, gear) = match motor.per.as_slice() {
            [(b, per)] => {
                (format!("joint=\"{}\"", xml(model.bodies[*b].axis_joint().map_or("", |j| &j.name))), num(*per))
            }
            _ => (format!("tendon=\"{}\"", xml(id)), "1".into()),
        };
        let peak = num(*peak);
        _ = writeln!(out, "    <motor name=\"{}\" {on} gear=\"{gear}\" ctrlrange=\"-{peak} {peak}\"/>", xml(id));
    }
    out.push_str("  </actuator>\n</mujoco>\n");
    Ok(out)
}

/// Body `k` with everything on it.
fn body(rigid: &Rigid, k: usize, depth: usize, out: &mut String) {
    let (b, pad) = (&rigid.model.bodies[k], "  ".repeat(depth));
    let turn = quaternion(log(&b.rot));
    _ = writeln!(out, "{pad}<body name=\"{}\" pos=\"{}\" quat=\"{}\">", xml(&b.name), nums(&b.pos), nums(&turn));
    _ = writeln!(
        out,
        "{pad}  <inertial pos=\"{}\" mass=\"{}\" fullinertia=\"{}\"/>",
        nums(&b.com),
        num(b.mass),
        nums(&inertia(b.mass, &b.inertia))
    );
    match &b.joint {
        Joint::Fixed => {}
        Joint::Axis(j) => {
            // A motor on this joint alone has its friction here, seen through its gear.
            let own = |f: fn(&sim_core::model::Motor) -> f64, power: i32| -> f64 {
                let alone = |(i, per): (usize, f64)| {
                    let motor = &rigid.model.motors[i];
                    if motor.per.len() == 1 { f(motor) * per.abs().powi(power) } else { 0.0 }
                };
                rigid.motors_on(k).map(alone).sum()
            };
            let kind = if j.sliding { "slide" } else { "hinge" };
            let range = j.range.map_or(String::new(), |(a, b)| format!(" range=\"{} {}\"", num(a), num(b)));
            _ = writeln!(
                out,
                "{pad}  <joint name=\"{}\" type=\"{kind}\" axis=\"{}\"{range} armature=\"{}\" damping=\"{}\" frictionloss=\"{}\"/>",
                xml(&j.name),
                nums(&j.axis),
                num(rigid.armatures[k]),
                num(j.viscous + own(|m| m.viscous, 2)),
                num(j.coulomb + own(|m| m.coulomb, 1))
            );
        }
        Joint::Ball => _ = writeln!(out, "{pad}  <joint type=\"ball\"/>"),
        Joint::Free3 => {
            for (axis, along) in [("x", "1 0 0"), ("y", "0 1 0"), ("z", "0 0 1")] {
                _ = writeln!(out, "{pad}  <joint name=\"{}-{axis}\" type=\"slide\" axis=\"{along}\"/>", xml(&b.name));
            }
        }
    }
    _ = writeln!(
        out,
        "{pad}  <geom type=\"sphere\" size=\"0.01\" pos=\"{}\" contype=\"0\" conaffinity=\"0\"/>",
        nums(&b.com)
    );
    for child in (0..rigid.model.bodies.len()).filter(|c| rigid.model.bodies[*c].parent == Some(k)) {
        body(rigid, child, depth + 1, out);
    }
    _ = writeln!(out, "{pad}</body>");
}
