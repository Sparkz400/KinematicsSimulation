//! What the machines of this crate are drawn with alike: the motor behind what it turns, pins, marks and the frame.

use sim_core::draw::{self, M3, Motor, UPRIGHT, V3, add};
use sim_core::{Part, Shape};

pub const GREY: [f32; 3] = [0.62, 0.64, 0.68];
pub const STEEL: [f32; 3] = [0.75, 0.75, 0.78];
pub const DARK: [f32; 3] = [0.2, 0.22, 0.26];
pub const DISC: [f32; 3] = [0.45, 0.47, 0.5];
pub const BLACK: [f32; 3] = [0.1; 3];
pub const LOAD: [f32; 3] = [0.2, 0.7, 0.3];
const ORANGE: [f32; 3] = [0.9, 0.45, 0.1];

/// The motor with its gearbox behind a shaft that ends at `at`, pointing to the front; the rotor's positive turn goes
/// counter-clockwise seen from there, as a joint's does. Its cable goes to `edge`.
pub fn motor_behind(out: &mut Vec<Part>, at: V3, rotor: f64, edge: &[V3]) {
    motor(out, &UPRIGHT, at, rotor, edge);
}

/// The cable of a motor that `motor` has drawn without one, from its plug (`rot` and `at` as the motor's) down to the floor
/// under all of `out`, behind the machine.
pub fn cable_to_floor(out: &mut Vec<Part>, rot: &M3, at: V3) {
    let [plug, over] = behind(0.0).plug(rot, at);
    let floor = sim_core::scene::lowest(out) + 0.01;
    let back = |y: f64, z: f64| [over[0], over[1].max(plug[1]) + y, z];
    draw::motor_cable(out, &[plug, over, back(0.06, over[2].min(plug[2]) - 0.02), back(0.1, floor), back(0.16, floor)]);
}

fn behind(rotor: f64) -> Motor {
    Motor { size: [0.09, 0.13, 0.09], gearbox: Some([0.045, 0.06]), rotor, reversed: false, color: ORANGE }
}

/// As `motor_behind`, standing as `rot` has it; without an `edge` it gets no cable.
pub fn motor(out: &mut Vec<Part>, rot: &M3, at: V3, rotor: f64, edge: &[V3]) {
    let m = behind(rotor);
    draw::motor(out, m, rot, at);
    if !edge.is_empty() {
        draw::motor_cable(out, &[&m.plug(rot, at)[..], edge].concat());
    }
}

/// A pin or shaft along the depth, from `y` 0 to 1 of `span`, turned by `angle`.
pub fn shaft(id: &'static str, [x, z]: [f64; 2], span: [f64; 2], radius: f64, angle: f64) -> Part {
    let length = span[1] - span[0];
    Part::new(id, Shape::Cylinder { radius, length }, [x, 0.5 * (span[0] + span[1]), z], STEEL).turned(angle)
}

/// A box from one corner to the other.
pub fn block(id: &'static str, low: V3, high: V3, color: [f32; 3]) -> Part {
    let size = std::array::from_fn(|i| high[i] - low[i]);
    Part::new(id, Shape::Box { size }, add(low, high).map(|v| 0.5 * v), color)
}
