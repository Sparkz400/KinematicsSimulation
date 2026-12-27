//! The machine interface: the one trait a kinematics has to implement.

use crate::{Config, ConfigError, Scene};

/// A tool-side axis. `key` is a translation key, `id` is used in signal ids and config paths.
#[derive(Debug, Clone)]
pub struct AxisInfo {
    pub id: &'static str,
    pub key: &'static str,
    pub unit: &'static str,
    pub min: f64,
    pub max: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub max_jerk: f64,
}

#[derive(Debug, Clone)]
pub struct MotorInfo {
    pub id: &'static str,
    pub key: &'static str,
}

/// A leg of a parallel machine at a tool pose (`Machine::leg_lines`), in the frame of the tool pose: the line between its two
/// joints (the middle one of a pair of rods), and how those can stand off their places in ways no length of the config
/// says. (The radii of the joints from the machine's axis, an arm's length and the rod's are such lengths.)
#[derive(Debug, Clone, PartialEq)]
pub struct Leg {
    /// The motor that drives it: turns or moves `top`, or changes the leg's length.
    pub motor: usize,
    pub top: [f64; 3],
    pub foot: [f64; 3],
    /// The unit directions `top` and `foot` can be off in, one for each part that is fitted.
    pub top_off: Vec<[f64; 3]>,
    pub foot_off: Vec<[f64; 3]>,
    /// Where the arm's axis or the carriage's rail starts, and the unit directions it can lean about: `top` goes along.
    pub pivot: [f64; 3],
    pub leans: Vec<[f64; 3]>,
}

/// One scope trace and one PLC variable. The label is built from two translation keys.
#[derive(Debug, Clone, PartialEq)]
pub struct SignalInfo {
    pub id: String,
    pub owner_key: String,
    pub quantity_key: String,
    pub unit: String,
}

impl SignalInfo {
    pub fn new(id: impl Into<String>, owner_key: &str, quantity_key: &str, unit: &str) -> Self {
        Self { id: id.into(), owner_key: owner_key.into(), quantity_key: quantity_key.into(), unit: unit.into() }
    }
}

/// The parts of a motor's torque that a machine can report as the signals `motor.<id>.torque_<part>` (N m), with
/// the quantity keys `quantity-torque-<part>`: what accelerates the moved masses and the rotors, what holds them
/// against gravity, what friction takes (guides, shafts, gearbox losses, idlers, cable chain), and the rest (belt
/// elasticity and vibration, ripple, tooth meshing, process force, end stops). The rest is the motor torque less
/// the other three, so the four add up to the motor torque.
pub const TORQUE_PARTS: [&str; 4] = ["inertia", "gravity", "friction", "rest"];
/// Signals whose id starts with this are powers lost (W) in one place of the machine: a friction contact, a damper,
/// the gearbox. Together with the energy signals they close the machine's energy balance: the work of the motor
/// torques equals the change of `energy.*` plus the time integral of every `power.*`.
pub const LOSS_PREFIX: &str = "power.";
/// The machine's energy split, as the signals `energy.<part>` (J), quantity keys `quantity-energy-<part>`. They add up
/// to `Machine::energy`.
pub const ENERGY_PARTS: [&str; 3] = ["kinetic", "potential", "elastic"];
/// What the signals of a friction contact end with, after its id (`<id>.friction_<part>`): its sliding speed, its
/// force split into Coulomb, viscous and stiction parts (they add up to the signal `<id>.friction`), and the factor
/// its levels are scaled with by the load.
pub const FRICTION_SIGNALS: [&str; 5] = ["speed", "coulomb", "viscous", "stiction", "load_scale"];

/// A friction contact with a Coulomb, viscous and Stribeck model, for the friction view: the id its signals start
/// with (see `FRICTION_SIGNALS`) and who it belongs to, as a translation key.
#[derive(Debug, Clone, PartialEq)]
pub struct FrictionContact {
    pub id: &'static str,
    pub owner_key: &'static str,
}

/// A belt section for the belt view: the id its signals start with, `<id>.tension` (N) and `<id>.stretch` (m, its
/// length less that of its belt unstretched), who it is as a translation key, and the tension it has at rest.
#[derive(Debug, Clone, PartialEq)]
pub struct BeltSection {
    pub id: &'static str,
    pub owner_key: &'static str,
    pub pretension: f64,
}

/// The kinds of part that can warm with their loss power (`ThermalPart`); each has the config keys
/// `thermal.<kind>_resistance_k_w`, `thermal.<kind>_time_constant_s` and `thermal.<kind>_max_rise_k`, and the quantity
/// key `quantity-<kind>-temperature`.
pub const THERMAL_KINDS: [&str; 3] = ["gearbox", "guide", "belt"];
/// What the simulation calls the temperature rise of a `ThermalPart` (`temperature.<id>`, K).
pub const TEMPERATURE_PREFIX: &str = "temperature.";

/// A part that warms with one of the machine's loss powers, `power.<id>`, with effects.part_heating: of which kind
/// (`THERMAL_KINDS`), who it belongs to as a translation key, and which part of the scene shows it: the
/// `scene_index`-th part with the id `scene_part`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ThermalPart {
    pub id: &'static str,
    pub kind: &'static str,
    pub owner_key: &'static str,
    pub scene_part: &'static str,
    pub scene_index: usize,
}

/// A part of a machine that can fail (`Machine::fault_parts`): the id a fault names it by, the kinds of failure the
/// machine models for it, and the effect switch (`effects.<needs>`) the model of that failure needs, where it has one.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FaultPart {
    pub id: String,
    pub kinds: Vec<&'static str>,
    pub needs: Option<&'static str>,
}

/// What a connection of a drive train holds the next part by, which says the ways it can come loose (`Loose`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LooseEnd {
    /// Motor, gearbox and the driven part itself: the clamps of the coupling, the gearbox's teeth.
    #[default]
    Shaft,
    /// A belt pulley on the shaft.
    Pulley,
    /// The pinion of a rack.
    Pinion,
    /// A wheel on its rail.
    Wheel,
    /// A ball screw, its nut in the carriage and its fixed bearing.
    Screw,
    /// A belt's end in its clamp on the carriage.
    Clamp,
    /// The web on a roller it turns.
    Web,
    /// A telescopic shaft between two cardan joints.
    Telescope,
}

/// A connection that can slip at a limit and rattle in a play: a drive train (`mech::Gearbox::loose`), a belt's end in its
/// clamp, a web on its roller. A sound one has an infinite limit and no play and changes nothing, to the bit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Loose {
    pub end: LooseEnd,
    /// A gearbox is in the train, whose teeth can strip.
    pub geared: bool,
    /// The lever (m) at which the joints behind the drive have their pins, where they have any: a clearance c there is
    /// a play of c / lever of the drive's output.
    pub pin_lever: Option<f64>,
    /// What it passes before it slips: N m at the motor for a drive train, N for a clamp, ln(T2 / T1) for a web.
    pub limit: f64,
    /// Half the play it has beside the gearbox's own backlash, in the output's unit (rad or m).
    pub half_play: f64,
    /// How far it has slipped since the start, in the output's unit (a clamp: m of belt paid out).
    pub slipped: f64,
    /// The work its friction has taken since it was last collected, J (`Sim` books it as the budget's fault row).
    pub heat: f64,
    /// The limit it had before `limit` fell in the run, until the end of the step after (0: it did not fall): what it held
    /// beyond the new one it lets go of, a store's fall, and only the way beyond the old one is slid at the new.
    pub fell_from: f64,
    /// The way from one tooth to the next in the output's unit, for a gear that can ratchet (a strain wave's flexspline); 0: none.
    pub tooth: f64,
    /// The share of `limit` that is left while such a gear's teeth ride over each other, from the mesh to the next one: it
    /// ratchets. 0: what slips slides on.
    pub ride: f64,
}

impl Loose {
    /// The teeth of a gear that ratchets stand between two meshes (each a whole `tooth` of slip from the others).
    #[inline]
    pub fn rides(&self) -> bool {
        let between = |teeth: f64| (teeth - teeth.round()).abs() > 1e-9;
        self.ride > 0.0 && self.tooth > 0.0 && between(self.slipped / self.tooth)
    }
}

impl Default for Loose {
    fn default() -> Self {
        Self {
            end: LooseEnd::Shaft,
            geared: false,
            pin_lever: None,
            limit: f64::INFINITY,
            half_play: 0.0,
            slipped: 0.0,
            heat: 0.0,
            fell_from: 0.0,
            tooth: 0.0,
            ride: 0.0,
        }
    }
}

/// A rating of one of the machine's own parts that the cycle is judged against (`Machine::rating_checks`), beside the
/// checks every machine gets from its motors, drives, gearbox, guides and belts. The analysis follows the signal `signal`
/// (one of `signal_infos`, among the base signals) over the measured pass.
#[derive(Debug, Clone, PartialEq)]
pub struct RatingCheck {
    /// The verdict's id; its label is the translation key `check-<check>`.
    pub check: &'static str,
    pub signal: String,
    pub motor: Option<usize>,
    pub limit: f64,
    /// `false`: the highest |signal| over the pass has to stay at or below `limit`. `true`: the signal is a damage
    /// rate, the share of the part's life used per hour, and the life in hours, 1 / its mean over the pass (Palmgren
    /// and Miner), or with a `pair` the two halves' lives combined, has to reach `limit`; such a check's id ends in
    /// "-life" and is one of `analysis::AT_LEAST`.
    pub life: bool,
    /// For a life check of a part whose two halves wear apart (a ball screw's two nut halves): the second half's damage
    /// rate, `signal` the first's. The life is then the halves' lives L_i (1 / each mean) combined as
    /// (L_1^(-10/9) + L_2^(-10/9))^(-9/10) (ISO 3408-5:2006, 7.2.3, Eq. (39.1)). `None` for every other check.
    pub pair: Option<String>,
    /// The config values `limit` is worked out from, as dotted paths (`ratings.web_max_tension_n`, `screw.length_m`): the
    /// verdict's source is the weakest of theirs (`marks::Origins::verdict`). Empty: the limit is fixed by what the check
    /// is (a share of 1, no slack at all). A life lists the load ratings it rests on, not the required life, which is a
    /// requirement and no datum.
    pub limit_keys: Vec<String>,
}

impl RatingCheck {
    /// `limit_keys` from string slices.
    pub fn keys(paths: &[&str]) -> Vec<String> {
        paths.iter().map(|p| p.to_string()).collect()
    }
}

/// A motor's elastic drive train as the time-optimal plan allows for it (`Machine::trains`), reduced to two masses on a
/// spring: the rotor's side and the load's, referred to the motor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Train {
    /// The load's frequency against the motor held, sqrt(k / J_load), Hz.
    pub hz: f64,
    /// The load's share of the motor's rigid inertia, J_load / (J_load + J_rotor side).
    pub load_share: f64,
}

impl Train {
    /// From the train's stiffness at the motor with the load held (N m/rad), the inertia on the motor's side of it and
    /// the motor's whole rigid inertia (kg m^2). `None` for a train with no stiffness to tell or no load beyond it.
    pub fn of(stiffness: f64, rotor_side: f64, whole: f64) -> Option<Self> {
        let load = whole - rotor_side;
        (stiffness > 0.0 && stiffness.is_finite() && load > 0.0 && whole.is_finite())
            .then(|| Self { hz: (stiffness / load).sqrt() / std::f64::consts::TAU, load_share: load / whole })
    }
}

/// A structural mode of a machine at a pose, from `Machine::modes`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mode {
    /// Its undamped natural frequency, Hz.
    pub hz: f64,
    /// Its damping ratio; 0 where the machine tells none.
    pub damping: f64,
}

/// What everything that moves on a machine's base does to it, for effects.base_compliance (`Machine::frame_momentum`).
/// In the frame of the tool pose's x, y and z (m; an axis the machine lacks stands at 0), about its origin: the tool is
/// at `Machine::tool_place`, and every mass and force stands where it is as seen from there. A part whose
/// mass does not change may leave out what of it does not move (its mass at a joint, the frame's own): the base takes
/// the load against that at rest at the start pose, so a constant cancels.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FrameMomentum {
    /// The sum of m v of the moving parts, N s.
    pub linear: [f64; 3],
    /// The sum of r x m v + I w about the origin, N m s, turning rotors, pulleys and links included.
    pub angular: [f64; 3],
    /// The moving mass and its first moment, the sum of m r: kg and kg m.
    pub mass: f64,
    pub first_moment: [f64; 3],
    /// Its inertia about the origin, the sum of m (r^2 1 - r r^T) and the bodies' own, kg m^2: what a base that turns
    /// (effects.base_reaction) turns with it, as it changes with the pose. What never changes may be left out.
    pub inertia: [[f64; 3]; 3],
    /// Gravity in this frame, m/s^2; zero with effects.gravity off.
    pub gravity: [f64; 3],
    /// A force from outside on the moving parts (a process force from a workpiece on the floor), N, and where it
    /// acts, m.
    pub external: [f64; 3],
    pub external_at: [f64; 3],
}

impl FrameMomentum {
    /// The same about an origin that lies `d` behind: everything stands `d` further along, at the same speeds. The
    /// angular momentum gains d x p, the first moment m d, the inertia Steiner's 2 (S.d) 1 - S d^T - d S^T + m (d^2 1 - d d^T).
    pub fn moved(mut self, d: [f64; 3]) -> Self {
        let (m, s, p) = (self.mass, self.first_moment, self.linear);
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let more = [d[1] * p[2] - d[2] * p[1], d[2] * p[0] - d[0] * p[2], d[0] * p[1] - d[1] * p[0]];
        for i in 0..3 {
            for j in 0..3 {
                let one = if i == j { 2.0 * dot(s, d) + m * dot(d, d) } else { 0.0 };
                self.inertia[i][j] += one - s[i] * d[j] - d[i] * s[j] - m * d[i] * d[j];
            }
            self.angular[i] += more[i];
            self.first_moment[i] += m * d[i];
            self.external_at[i] += d[i];
        }
        self
    }
}

/// The tool axes a base's motion moves (`Machine::base_shift`): those with these ids, by translation [x, y, z] and by
/// tilt about [x, y, z].
pub const BASE_AXES: [[&str; 3]; 2] = [["x", "y", "z"], ["rx", "ry", "rz"]];

/// `Machine::tool_place` of a machine whose tool axes x, y and z say it.
pub fn place_on_axes(axes: &[AxisInfo], tool_pose: &[f64]) -> [f64; 3] {
    BASE_AXES[0].map(|id| axes.iter().position(|a| a.id == id).map_or(0.0, |i| tool_pose[i]))
}

/// `Machine::base_shift` onto the axes with the ids of `BASE_AXES` for a tool at `place`.
pub fn shift_on_axes(axes: &[AxisInfo], place: [f64; 3], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) {
    let find = |ids: [&str; 3], k: usize| axes.iter().position(|a| a.id == ids[k]);
    let r: [f64; 3] = std::array::from_fn(|k| place[k] - pivot[k]);
    let t = [shift[3], shift[4], shift[5]];
    let moved = [t[1] * r[2] - t[2] * r[1], t[2] * r[0] - t[0] * r[2], t[0] * r[1] - t[1] * r[0]];
    out.fill(0.0);
    for k in 0..3 {
        if let Some(i) = find(BASE_AXES[0], k) {
            out[i] = shift[k] + moved[k];
        }
        if let Some(i) = find(BASE_AXES[1], k).or(if k == 2 { find(["", "", "c"], 2) } else { None }) {
            out[i] = t[k];
        }
    }
}

/// An electronic cam's curve as `Machine::cam_at` reads it, on its own (`Machine::cam_curve`): each slave at a master
/// position, as [s, s', s'', s'''].
pub type CamCurve = std::sync::Arc<dyn Fn(f64, &mut [[f64; 4]]) + Send + Sync>;

/// The master of an electronic cam that a machine runs as its cycle instead of `[[cycle.segment]]` (`Machine::cam`): its
/// steady speed (its unit per second), its travel per pass of the cycle, and how long it takes from rest to that speed
/// and back (a sin^2 ramp, `sim_components::cam::master_at`).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CamMaster {
    pub speed: f64,
    pub period: f64,
    pub ramp_s: f64,
}

/// The axes' own coordinates on their motors (`Machine::axis_drive`): each axis's travel per radian of each motor, and how far
/// axis i gives way per newton along axis j with the motors held, m/N (all 0 where rigid).
#[derive(Debug, Clone)]
pub struct AxisDrive {
    pub moves: Vec<Vec<f64>>,
    pub compliance: Vec<Vec<f64>>,
}

pub trait Machine: Send {
    /// For effects.base_compliance: the momentum, mass and outside force of everything that moves on the base at state
    /// `state` (see `FrameMomentum`). The base takes the rate of change of the momentum back, and the weight and the
    /// outside force. `None` where the machine cannot tell; then it cannot stand on a compliant base.
    fn frame_momentum(&self, _state: &[f64]) -> Option<FrameMomentum> {
        None
    }
    /// For a base that acts back (effects.base_reaction), and a machine that is not level: the mass matrix over the
    /// entries `speeds` of the state, the machine's speeds, row by row into `out`, as `energy` has them (T = 1/2 v^T M v).
    /// `false`, the default, where the machine does not say: the base then finds it from `energy` at unit speeds, in
    /// n (n + 1) / 2 evaluations.
    fn speed_mass(&self, _state: &[f64], _speeds: &[usize], _out: &mut [f64]) -> bool {
        false
    }
    /// Beside `speed_mass`: the momentum and the angular momentum of `frame_momentum` per unit of each of `speeds`, the
    /// angular one of a base that turns only. Such a one moves at `nu` (the velocity of the frame's origin and the turn,
    /// both constant along the frame's own axes): into `turning` then what the machine's own inertia puts on each of the
    /// speeds, against it, beyond what it puts there on a base that stands. `false`, the default: the base then asks
    /// `frame_momentum`, once per speed and for `turning` a little to both sides of the state.
    fn speed_momenta(
        &self,
        _state: &[f64],
        _speeds: &[usize],
        _nu: Option<&[f64; 6]>,
        _out: &mut [[f64; 6]],
        _turning: &mut [f64],
    ) -> bool {
        false
    }
    /// Where the tool is at `tool_pose` in the frame of `FrameMomentum`, m: by default the pose's own x, y and z, 0 for an
    /// axis the machine lacks. A machine whose axes say it otherwise (a radius and an angle) names it.
    fn tool_place(&self, tool_pose: &[f64]) -> [f64; 3] {
        place_on_axes(self.axes(), tool_pose)
    }
    /// For effects.base_compliance: how far the tool pose moves at `tool_pose` when the base moves by `shift`
    /// (translation [x, y, z] in m and a small tilt [x, y, z] in rad about `pivot`, in the frame of `FrameMomentum`),
    /// written into `out` (as long as the axes). By default the axes x, y, z take the move of the tool point r
    /// (`tool_place`), u + theta x (r - pivot), and a rotary axis with an id of `BASE_AXES[1]`, or `c` (about z), the
    /// tilt; a machine whose tool axes are its joints moves nothing.
    fn base_shift(&self, tool_pose: &[f64], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) {
        shift_on_axes(self.axes(), self.tool_place(tool_pose), pivot, shift, out);
    }

    /// The ratings of the machine's own parts (ball screw, rack, strain wave gear, ...) that its cycle is judged
    /// against. Empty where it has none beyond the common ones.
    fn rating_checks(&self) -> Vec<RatingCheck> {
        Vec::new()
    }

    /// The machine as rigid bodies on joints for the files other programs read, or the key of the reason why not: a
    /// closed chain without a model of its own is refused, never given as an open one.
    fn rigid_model(&self) -> Result<crate::model::Model, &'static str> {
        Err("error-export-no-bodies")
    }

    fn axes(&self) -> &[AxisInfo];
    fn motors(&self) -> &[MotorInfo];
    /// Whether motor `motor` is a linear motor: its angle, speed and torque signals are then m, m/s and N, and the
    /// "motor-speed" verdict's value is m/s. False by default, a rotary motor.
    fn motor_linear(&self, _motor: usize) -> bool {
        false
    }
    /// Tool pose to motor shaft angles, and back. Both are pure kinematics.
    fn inverse(&self, tool: &[f64], motors: &mut [f64]);
    fn forward(&self, motors: &[f64], tool: &mut [f64]);

    fn state_len(&self) -> usize;
    /// The state at rest at a tool pose, and the motor torques that hold it there.
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]);
    fn derivatives(&self, state: &[f64], torque: &[f64], out: &mut [f64]);
    fn tool_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]);
    /// What a load-side scale reads: the carriage (the tool) against the frame it is mounted on, so a frame's sway
    /// and a tool's lean are not in it. By default the tool state, in the room, as `tool_state` reports it.
    fn scale_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.tool_state(state, pos, vel);
    }
    /// Gives a state at rest (see `equilibrium`) the tool speeds `vel`: everything that moves with the
    /// tool, motors included, moves along as the kinematics say.
    fn set_tool_velocity(&self, state: &mut [f64], vel: &[f64]);
    fn motor_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]);
    /// Motor torques from the rigid model for a tool pose and acceleration, including gravity.
    fn feedforward_torque(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut [f64]);
    /// `feedforward_torque` with the tool's speed too, for what the speed asks of the motors (the centripetal and
    /// Coriolis part of the torque): from a kinematics that is not linear, and from a mass matrix that changes with the
    /// pose (an arm in joint space, whose motor angles are linear in its joints, has them too). The controller uses
    /// this one; the default leaves the speed out, which is exact only where the motor angles are linear in the tool
    /// pose and the inertia the motors see does not change with it (a gantry, one linear axis).
    fn feedforward_torque_moving(&self, tool_pos: &[f64], _tool_vel: &[f64], tool_acc: &[f64], out: &mut [f64]) {
        self.feedforward_torque(tool_pos, tool_acc, out);
    }
    /// Adds what the motors give against the process (a cut, a press force) at motor angles and speeds, which
    /// `rigid_motor_torque` leaves out as a drive does not know it: for the plan that judges the cycle's load.
    fn process_motor_torque(&self, _angle: &[f64], _speed: &[f64], _out: &mut [f64]) {}
    /// The motor torques of the same rigid, loss-free model at motor angles, speeds and accelerations: what fitting a
    /// trace in the motors' own coordinates needs (`identify::fit_joints`). By default through the tool: its pose by
    /// `forward`, its speed and acceleration by central differences along the motors' motion over ±0.1 ms, then
    /// `feedforward_torque_moving`. A machine whose `feedforward_torque_moving` leaves out the speed terms of a
    /// kinematics that is not linear overrides this.
    fn rigid_motor_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], out: &mut [f64]) {
        let (h, n) = (1e-4, self.axes().len());
        let at = |s: f64| {
            let motors: Vec<f64> = (0..angle.len()).map(|k| angle[k] + s * speed[k] + 0.5 * s * s * acc[k]).collect();
            let mut tool = vec![0.0; n];
            self.forward(&motors, &mut tool);
            tool
        };
        let (before, pos, after) = (at(-h), at(0.0), at(h));
        let vel: Vec<f64> = (0..n).map(|i| (after[i] - before[i]) / (2.0 * h)).collect();
        let tool_acc: Vec<f64> = (0..n).map(|i| (after[i] - 2.0 * pos[i] + before[i]) / (h * h)).collect();
        self.feedforward_torque_moving(&pos, &vel, &tool_acc, out);
    }
    /// Where a trace's row has the load of an elastic drive train, per motor in motor radians: the twist of the train
    /// that the motor `torque` holds, less what the rotor's own acceleration `acc` takes (the motor's angle less where
    /// the rigid model puts the motor for the load's pose). Zeros by default: the trains are rigid. For fitting a trace
    /// (`identify::fit_joints`), with `rigid_split_torque`.
    fn twist(&self, _torque: &[f64], _acc: &[f64], out: &mut [f64]) {
        out.fill(0.0);
    }
    /// `twist` with the motors at `angle` (motor radians, the trace's): behind a screw whose stiffness follows its nut,
    /// the train's spring where the nut is, on the shaft's point the rotor has turned to it. By default `twist`, for a
    /// machine whose trains have one stiffness along the stroke.
    fn twist_at(&self, _angle: &[f64], torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.twist(torque, acc, out)
    }
    /// `rigid_motor_torque` with the load at `angle`, `speed`, `acc` (where the rigid model puts the motors for it) and
    /// the rotors at their own acceleration `rotor_acc`: what an elastic train (`twist`) needs. By default the rigid
    /// torques at the load's motion, the rotors turning with it.
    fn rigid_split_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], _rotor_acc: &[f64], out: &mut [f64]) {
        self.rigid_motor_torque(angle, speed, acc, out);
    }
    /// The tension of each belt section (N, in the order of `belt_sections`) that the loss-free rigid model of
    /// `feedforward_torque` gives at a tool pose and acceleration: what the belt has to pull on the moved masses (not
    /// on the pulleys and rotors, which the motors turn), shared out so that the belt keeps its length. Linear in the
    /// acceleration. Appends nothing where the machine has no belt sections to tell.
    fn rigid_tensions(&self, _tool_pos: &[f64], _tool_acc: &[f64], _out: &mut Vec<f64>) {}
    /// `rigid_tensions` with the tool's velocity too, for machines whose carriages accelerate with the speed (a delta's
    /// rods turn: h'' = J^-1 (p'' - J_x^-1 w)). By default the speed does not matter.
    fn rigid_tensions_moving(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        let _ = tool_vel;
        self.rigid_tensions(tool_pos, tool_acc, out)
    }
    /// The band [least, most] (N) the time-optimal plan keeps `rigid_tensions` within, where the machine has it from
    /// its own parts (cables between winches and a platform); `None`: `ratings.belt_min_tension_n` and `belt_max_tension_n`.
    fn tension_band(&self) -> Option<[f64; 2]> {
        None
    }
    /// The load of each guide that reports `axis.<id>.guide_load` (N, in that order) in the loss-free rigid model at a
    /// tool pose and acceleration, as [rest, moving] for the load rest + |moving|: `moving` linear in the acceleration
    /// and zero without. The time-optimal plan keeps it within `ratings.guide_max_load_n`. Appends nothing where the
    /// machine does not tell.
    fn rigid_guide_loads(&self, _tool_pos: &[f64], _tool_acc: &[f64], _out: &mut Vec<[f64; 2]>) {}
    /// The steady friction of the guides (and other sliding contacts the motors drive, not the motors' own shafts and
    /// gearboxes) as torque at each motor (in the order of `motors`), while the tool at `tool_pos` moves along `tool_dir`
    /// (its rate per unit of path): [c, b] for c + b v at the speed v along the path, positive where the motor has to
    /// give positive torque against it. For the time-optimal plan. Appends nothing where the machine does not tell.
    fn rigid_friction(&self, _tool_pos: &[f64], _tool_dir: &[f64], _out: &mut Vec<[f64; 2]>) {}
    /// What `rigid_friction`'s c + b v leaves out near a standstill, the Stribeck rise: per motor a [level, speed] for each
    /// contact it drives, the torque level exp(-(v / speed)^2) more at the speed v along the path (the friction is then
    /// c + sum level exp(..) + b v; level signed as c, speed in the path's units, above 0). For the time-optimal plan,
    /// which holds the room for it at the most it takes over the speeds up to v. Appends nothing where the machine has no
    /// rise (the default).
    fn rigid_friction_rise(&self, _tool_pos: &[f64], _tool_dir: &[f64], _out: &mut Vec<Vec<[f64; 2]>>) {}
    /// The friction torque at each motor (N m, in the order of `motors`, into `out`) while the tool at `tool_pos` moves
    /// steadily at `tool_vel`: every friction of the machine's own model at that speed (guides at their steady sliding
    /// level, the motor shaft, the gearbox's drag, the joints, idlers, screws, the cable chain), carried to the motor as
    /// the rigid model carries a load (through the ratios, and the efficiencies where the motor drives). Positive where
    /// the motor has to give positive torque against it. For the friction feedforward from the machine's model
    /// (`drive.friction_feedforward_model = "machine"`). Zero by default: a machine that tells no friction.
    fn steady_friction(&self, _tool_pos: &[f64], _tool_vel: &[f64], out: &mut [f64]) {
        out.fill(0.0);
    }
    /// `steady_friction` along a plan that starts and stops, for the friction feedforward: a contact that sticks at rest
    /// (a guide's bristles) keeps the force it slid with when the plan stops, and turns it over within its presliding
    /// travel when the plan moves off again. `bristles` holds each such contact's state between the calls (empty: none is
    /// bent yet; the machine sizes it), taken on by `dt` seconds at `tool_vel`. The default, for a machine whose contacts
    /// let go at rest: `steady_friction`. `acc`, the plan's acceleration, is for a gearbox whose teeth lose a share of the
    /// torque that accelerates the load too.
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        _acc: &[f64],
        _dt: f64,
        _bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        self.steady_friction(pos, vel, out);
    }

    /// What limits the time-optimal plan among the machine's own parts: per check of `rating_checks` (in its order) the
    /// value of its signal in the loss-free rigid model at a tool pose, speed and acceleration (a screw's speed, its
    /// force, a rack's feed force), or NaN where the rigid model does not give it (a sync error). A life's value is its
    /// damage rate, 1/h, with the steady friction in the load, that of two halves (`RatingCheck::pair`) the sum of theirs.
    /// The plan keeps each value within its
    /// check's limit, a life over the whole cycle. Appends nothing where the machine does not tell (no row is planned).
    fn rigid_checks(&self, _tool_pos: &[f64], _tool_vel: &[f64], _tool_acc: &[f64], _out: &mut Vec<f64>) {}
    /// Kinetic plus potential energy, for the conservation check.
    fn energy(&self, state: &[f64]) -> f64;
    fn set_payload_attached(&mut self, attached: bool);
    /// The share of the payload's mass the machine carries, 0 to 1, while a gripper takes it over or gives it back
    /// (effects.gripper_time), told after every `set_payload_attached`. A machine whose payload is a mass carries that
    /// share of it; one that ignores it (the default) takes the payload as a step, when the gripper is done.
    fn set_payload_share(&mut self, _share: f64) {}
    /// The rigid bodies whose inertial parameters a trace can be fitted for (`identify::fit_joints`), by name: the links
    /// of a URDF chain. None by default.
    fn links(&self) -> Vec<String> {
        Vec::new()
    }
    /// Changes link `link`'s inertial parameters about its joint's frame, from those it was built with: mass, first
    /// moment and inertia all times `factor`, then `moment` (kg m, in its frame) added to the first moment with mass
    /// and inertia about the frame kept. The rigid torques are linear in each, which the fit takes its columns from.
    /// (1, [0; 3]) restores it. Nothing by default.
    fn set_link_change(&mut self, _link: usize, _factor: f64, _moment: [f64; 3]) {}
    /// Whether each motor drives a leg of its own to the platform (a delta, a Stewart platform): motor k's place in `inverse` then
    /// hangs on leg k's dimensions alone, and a calibration (`calibrate`) finds them per leg. `false` by default.
    fn own_legs(&self) -> bool {
        false
    }
    /// The legs of a parallel machine at a tool pose (`Leg`); none by default.
    fn leg_lines(&self, _tool_pose: &[f64]) -> Vec<Leg> {
        Vec::new()
    }
    /// Told every step whether the cycle dwells at a target, for machines with a process force there.
    fn set_dwelling(&mut self, _dwelling: bool) {}
    /// Told every step what the process puts on the tool along a feed move of a path, for machines with a process force: per
    /// axis (N) beside the constant one it has of its own (`process.force_<axis>_n`), which acts there too. `None` outside of
    /// feed moves. While it is set, `feedforward_torque_moving` has both in it.
    fn set_feed_force(&mut self, _force: Option<&[f64]>) {}
    /// An external force on the contact coordinates (`contact_state`, by default the tool's: one component per axis, N,
    /// or N m on a rotary axis; the generalised force of each), held until changed: an obstacle's push on the parts
    /// that can touch it (effects.crash). Returns whether the machine takes it; by default `false` (not supported), and
    /// the push then acts on the motors through the rigid kinematics. The force's power is not in the machine's loss
    /// rows: the simulation integrates it as the obstacles' work (the budget's crash row), F . the contact coordinates'
    /// rates. Machines that take it put its generalised forces into their equations beyond their transmissions, at every
    /// stage of the integration (`tool_force_on_rates`): the machine files' `ConfigMachine`, the joint machines
    /// (`chain::JointMachine`) and most machine crates. The default stays where the machine's equations are another's
    /// that does not take it.
    fn set_tool_force(&mut self, _force: &[f64]) -> bool {
        false
    }
    /// A force along each axis (N, one per axis) between its carriage and what carries it: a spot on its rail, an error of its
    /// drive. It acts on the axis's own coordinate (`axis_state`) alone, so not on the frame under the rail, on what leans on
    /// the carriage or on a joint beyond it, as `set_tool_force` does, and beside that one's force. Held until changed. Returns whether
    /// the machine takes it; by default `false`.
    fn set_axis_force(&mut self, _force: &[f64]) -> bool {
        false
    }
    /// The axes' own coordinates and rates, where `set_axis_force` acts: by default the tool's (`tool_state`); without a
    /// frame's sway, a lean or a tool centre point where the machine has one.
    fn axis_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.tool_state(s, pos, vel)
    }
    /// How the axes' own coordinates hang on the motors at a tool pose (`AxisDrive`). `None` by default: worked out from
    /// `forward` and `trains`, which is right where each motor's train stretches by itself.
    fn axis_drive(&self, _tool_pose: &[f64]) -> Option<AxisDrive> {
        None
    }
    /// The floor a compliant base stands on moves by `place` (m) at `speed` (m/s) along x, y and z alike, held until changed.
    /// Returns the power (W) that gives the machine at the state `state`; `None`, the default, where nothing gives way under it.
    fn shake_floor(&mut self, _state: &[f64], _place: f64, _speed: f64) -> Option<f64> {
        None
    }
    /// How many contact coordinates an obstacle's push acts on (`set_tool_force`): by default the tool's axes. A machine
    /// whose parts that can touch do not move with its tool alone (a load swinging under it, a dancer the web holds)
    /// gives coordinates of their own.
    fn contact_axes(&self) -> usize {
        self.axes().len()
    }
    /// The contact coordinates and their rates at state `s`: by default the tool's (`tool_state`). The rates are linear
    /// in the state's rates.
    fn contact_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.tool_state(s, pos, vel)
    }
    /// A state from `s` with the contact coordinates at `at`, the parts placed there for the slopes of an obstacle's
    /// clearance along them: by default the rest at the tool pose `at` (`equilibrium`).
    fn contact_placed(&self, _s: &[f64], at: &[f64], out: &mut Vec<f64>) {
        let mut torque = vec![0.0; self.motors().len()];
        self.equilibrium(at, out, &mut torque);
    }
    /// The tool's pose in `contact_placed`. A load on the tool asks for it on both sides of every slope at every step
    /// (`Sim::pushes`), so a machine that need not work the whole state out for it says it by itself.
    fn contact_tool(&self, s: &[f64], at: &[f64], tool: &mut [f64]) {
        let (mut state, mut rate) = (Vec::new(), vec![0.0; tool.len()]);
        self.contact_placed(s, at, &mut state);
        self.tool_state(&state, tool, &mut rate);
    }
    /// How many times finer still than the simulation's own refinement under a push on the contact coordinates
    /// (`Sim`'s `PUSH_SUBSTEPS`) a base step with one is to be taken: where the contact's spring holds a coordinate far
    /// lighter than the load's (a leaning axis pushed through its lever). 1 by default.
    fn push_substeps(&self) -> u32 {
        1
    }
    /// Told every step the tool axes' setpoint as [place, speed, acceleration], or none while the drives are disabled: for a
    /// machine that moves an axis by a loop of its own and not by a motor (a servo-pneumatic cylinder). Nothing by default.
    fn set_tool_setpoint(&mut self, _setpoint: Option<[&[f64]; 3]>) {}
    /// For what moves along `dir` (a unit vector) on the tool, on a machine that stands on a compliant base: how far each of
    /// the base's coordinates, the last of `contact_axes`, takes the tool along `dir` per unit; and what to add to the tool
    /// axes' place, speed and place again, weighted with `along`, for the tool's own along `dir`, the last without what
    /// the base does outside the energy budget. None without such a base.
    fn base_ride(&self, _state: &[f64], _along: &[f64], _dir: [f64; 3]) -> Option<(Vec<f64>, [f64; 3])> {
        None
    }
    /// Writes the following error of the axes it moves by a loop of its own into `out` (one per tool axis), leaving the others'.
    fn own_errors(&self, _out: &mut [f64]) {}
    /// Told every step whether the drives are disabled, for machines with holding brakes.
    fn set_brake_engaged(&mut self, _engaged: bool) {}
    /// How many parts the coming base step `dt` (s), taken in `substeps` sub-steps, is to have each sub-step cut into,
    /// at least 1, from its start state `s` and the motors' torques: for what changes faster than a sub-step resolves
    /// (a joint's stop met within the step, `mech::STOP_SUBSTEPS`). The model is the same; only its integration is finer
    /// (`integrate::advance_refined`). 1 by default.
    fn substeps_wanted(&self, _s: &[f64], _torque: &[f64], _dt: f64, _substeps: u32) -> u32 {
        1
    }
    /// Per motor the share of its force constant that the machine's own fault takes at the state `s`, where the loss
    /// depends on where the motor is (a track's dead coil segment): the drive makes `1 - loss` of the force for its
    /// current. Empty by default, and while there is none.
    fn motor_flux_loss(&self, _s: &[f64]) -> Vec<f64> {
        Vec::new()
    }
    /// Actuators that a valve moves and no drive (pneumatic cylinders): each one's id and the valve command it starts
    /// with (+1 extend, -1 retract, 0 the closed centre of a 5/3 valve), for a cycle segment's `valves` and `wait`. None
    /// by default.
    fn valves(&self) -> Vec<(String, f64)> {
        Vec::new()
    }
    /// Told every step the command of valve `valve` (of `valves`); the valve switches after its own delay.
    fn set_valve(&mut self, _valve: usize, _command: f64) {}
    /// Valve `valve`'s end-position sensors, [retracted, extended], each after its delay.
    fn end_sensors(&self, _valve: usize) -> [bool; 2] {
        [false; 2]
    }
    /// Called after every base step, for what happens at once and not by integration (a belt tooth that jumps):
    /// the machine may change `state` and must report what that took out of its energy among its loss powers
    /// over this step of `dt` seconds, so that the energy budget closes.
    fn after_step(&mut self, _state: &mut [f64], _dt: f64) {}
    /// After `after_step`: what has broken off the machine falls on by `dt` seconds, among the machine's own parts and the
    /// obstacles `around`.
    fn fall(&mut self, _state: &[f64], _dt: f64, _around: &[crate::Aabb]) {}
    /// What the machine carries from one step to the next outside `state` (the gearboxes' hysteresis anchors that
    /// `after_step` moves on, a numerical inverse's last solution), as a fixed count of numbers: a snapshot of the
    /// simulation keeps them and sets them back with `set_memory`. None by default.
    fn memory(&self) -> Vec<f64> {
        Vec::new()
    }
    /// Sets back what `memory` gave.
    fn set_memory(&mut self, _memory: &[f64]) {}
    /// With effects.thermal_feedback: the temperature rise (K) of each part of `thermal_parts`, in that order, for
    /// the friction and losses that change with it.
    fn set_part_temperatures(&mut self, _rises: &[f64]) {}

    /// Puts counterweights, gas springs and springs on the axes (`[[balancer]]`), once, right after the build. `Err` names
    /// the key that does not fit the machine; by default it takes none.
    fn set_balance(&mut self, _items: Vec<crate::balance::Balancer>) -> Result<(), String> {
        Err("effects.balancer".into())
    }

    /// The parts of the machine that can fail (fault injection, `[[fault]]` of a config): each with the id a fault
    /// names it by, the kinds of failure the machine models for it, and the effect switch it needs. None by default.
    fn fault_parts(&self) -> Vec<FaultPart> {
        Vec::new()
    }
    /// Sets how far `part` has failed in the way `kind` names, `severity` from 0 (healthy) to 1 (as bad as the kind
    /// goes), held until changed. Called when the severity changes, with 0 to take the fault away again. A machine keeps
    /// the values it was built with and works the faulted ones out from them, so that the same severity always gives
    /// the same machine, whatever came before. Returns whether the machine took it; by default `false`.
    fn set_fault(&mut self, _part: &str, _kind: &str, _severity: f64) -> bool {
        false
    }
    /// What a fault does to the state at the moment its severity changes, called right after `set_fault` with the severity it
    /// was given (a belt that skips a tooth): the energy it puts into or takes out of the machine is the budget's row `fault`.
    /// Not called when a snapshot is restored or the machine rebuilt, where the state is already as the fault left it. Nothing by
    /// default.
    fn fault_event(&mut self, _state: &mut [f64], _part: &str, _kind: &str, _severity: f64) {}
    /// The connections that can come loose (`Loose`) in the elastic model: each drive train's with the motor's index, a
    /// belt's end in its clamp with its section's, a web's with its roller's. The simulation sets their limits and plays from
    /// the faults in force and carries what they have slipped; `after_step` slides them. The rigid model has none, since
    /// nothing in it winds up to the limit. None by default.
    fn loose(&self) -> Vec<(usize, &Loose)> {
        Vec::new()
    }
    /// The same connections, in the order of `loose`.
    fn loose_mut(&mut self) -> Vec<&mut Loose> {
        Vec::new()
    }

    /// The energy (J) a part that broke of itself within the last step (a cracked link under its load) put into the machine
    /// (negative: took with it), once: booked in the budget's row `fault`. 0 by default.
    fn take_fault_energy(&mut self) -> f64 {
        0.0
    }
    /// What has broken and where the pieces are, beyond what the severities say (a crack that ran through, a link in free
    /// fall): kept by a snapshot and carried to a rebuilt machine, but unlike `memory` never given to the controller's
    /// healthy copy. Empty by default, of any length.
    fn breakage(&self) -> Vec<f64> {
        Vec::new()
    }
    /// Sets back what `breakage` gave, after the faults were set (`set_fault`); what no fault in force explains is dropped.
    fn set_breakage(&mut self, _breakage: &[f64]) {}

    /// Per motor at a tool pose its elastic drive train (`Train`), for the time-optimal plan to keep back the speed the
    /// train's twist adds to the motor's: `None`, or no entry, where the train is rigid (no allowance).
    fn trains(&self, _tool_pose: &[f64]) -> Vec<Option<Train>> {
        Vec::new()
    }

    /// The lowest structural resonance at a tool pose, for a controller that sets its input shaper by it.
    /// `None` where the machine has none to tell.
    fn resonance_hz(&self, _tool_pose: &[f64]) -> Option<f64> {
        None
    }
    /// The mode `resonance_hz` reports at a tool pose: its frequency in Hz and its shape, a direction in the state
    /// (as long as it, positions only, rates zero). The equilibrium at that pose plus a small amplitude times the
    /// shape, drawn with `scene`, shows how the machine moves in that mode; one unit of amplitude moves the tool by
    /// 1 m along its first axis. `None` where the machine tells no resonance.
    fn mode_shape(&self, _tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        None
    }
    /// Every structural mode the machine knows at a tool pose, lowest first: for a second input shaper, the resonance
    /// over an axis's stroke (`sim-cli modes`) and the app's plot of it. By default the one of `resonance_hz`, its
    /// damping unknown (0).
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.resonance_hz(tool_pose).map(|hz| Mode { hz, damping: 0.0 }).into_iter().collect()
    }
    /// `modes`, the same in the same order, each with its shape in the state as the machine's own problem has it:
    /// positions only, in any scale, a rotor taken as held at zero. NaN for a coordinate that problem leaves out (a
    /// link's bend beside the joints' modes): the shape says nothing of it. Empty for a mode the machine gives no shape
    /// of, by default every one but `mode_shape`'s. For telling which mode of another model of the machine each one is
    /// (`shapes::mode_views`).
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        let own = self.mode_shape(tool_pose);
        let shape = |m: &Mode| own.as_ref().filter(|(hz, _)| (hz - m.hz).abs() <= 1e-9 * m.hz);
        self.modes(tool_pose).into_iter().map(|m| (m, shape(&m).map_or(Vec::new(), |(_, s)| s.clone()))).collect()
    }
    /// The same modes as `modes` for small vibrations: where a joint's gearbox has hysteresis (`gearbox_lost_motion`),
    /// the stiffness it shows at a reversal is K1 + sigma, not the large-amplitude K1 `modes` uses. A shaper for the
    /// move's own swing takes `modes` (the twists of the move are far above the hysteresis loop); one for the residual
    /// ringing below about 1e-4 rad at the joint takes these. By default the same as `modes`.
    fn modes_small_amplitude(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.modes(tool_pose)
    }
    /// The modes an input shaper that follows the pose takes beyond the first (`profile.shaper_modes`, the shaping
    /// optimiser's second shaper), lowest first: by default `modes`. A machine whose `modes` hold modes the shaper does
    /// not act on (a crane's bounce of the load on its rope) gives the ones it does (the swing, and the hook block's
    /// upper swing).
    fn sway_modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.modes(tool_pose)
    }
    /// With effects.belt_wrap: the angle (rad) by which the belt wraps each driven pulley at a tool pose, from the places
    /// of the pulleys and idlers, in the order of `motors`; NaN for a motor that drives no belt. Empty where the machine
    /// gives no belt geometry or the effect is off: then `ratings.belt_teeth_in_mesh` stands for the teeth in mesh.
    fn belt_wraps(&self, _tool_pose: &[f64]) -> Vec<f64> {
        Vec::new()
    }

    /// Why a tool pose within the axis ranges cannot be gone to, as a translation key: out of reach of the
    /// kinematics, outside the working envelope, beyond a joint's stop. `slack` (m) widens the envelope at its
    /// edges, as it widens the axis ranges for a setpoint at rest. `None` where it can; machines whose workspace is
    /// the box of their axis ranges keep this default.
    fn unreachable(&self, _tool_pose: &[f64], _slack: f64) -> Option<&'static str> {
        None
    }

    /// Why the payload cannot be picked up with the tool at rest at `tool_pose` (a cycle segment that attaches it), as a
    /// translation key: the machine's own physical reason (a hook block that would hang inside the payload). `None`
    /// where it can, by default.
    fn refuses_pick(&self, _tool_pose: &[f64]) -> Option<&'static str> {
        None
    }

    /// The 2-norm condition number of the kinematics' Jacobian at a tool pose, for the workspace map: 1 where the
    /// motors move the tool equally well in every direction, larger towards a singularity, `f64::INFINITY` out of reach
    /// of the kinematics (whatever the envelope and the joints' stops say, which `unreachable` tells). `None` for a
    /// machine that has no map to show: one whose motor angles are a linear function of the tool pose.
    fn condition(&self, _tool_pose: &[f64]) -> Option<f64> {
        None
    }

    /// How far the setpoint of the machine at rest may be from the pose of its tool, m: the setpoint is where the
    /// motors stand, and what belts and gears give way under the load they hold puts the tool off it. The controller
    /// takes paths and trajectories that start or run this far beyond the travel range or the envelope. 0.1 mm by
    /// default (12 and 46 um on the gantry holding its Z axis).
    fn setpoint_slack(&self) -> f64 {
        1e-4
    }

    /// An electronic cam the controller runs as the cycle: the master's motion, `None` for a machine whose cycle is its
    /// `[[cycle.segment]]`. Each pass is one `period` of the master once it is up to speed; a stop runs it down.
    fn cam(&self) -> Option<CamMaster> {
        None
    }
    /// With `cam`: each tool axis (the slaves) at the master position `master`, as [s, s', s'', s'''], the rates over
    /// the master.
    fn cam_at(&self, _master: f64, _out: &mut [[f64; 4]]) {}
    /// With `cam`: the curve `cam_at` reads, apart from the machine, so that it still reads the same once the config
    /// has changed (the input shaper reads the plan of past cycles off it). `None` without a cam.
    fn cam_curve(&self) -> Option<crate::CamCurve> {
        None
    }
    /// A dual-drive gantry: the two motors that drive its axis side by side, the master first, for the drives'
    /// synchronisation (`gantry.sync`). `None` without one.
    fn gantry_motors(&self) -> Option<[usize; 2]> {
        None
    }

    /// Signals beyond axis and motor positions, speeds and torques, which every machine gets for free: first those
    /// of `base_signals`, then those of `effect_signals`.
    fn signal_infos(&self) -> Vec<SignalInfo>;
    /// The machine's own signals but those of the effect views; cheap enough to be asked for every step.
    fn base_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>);
    /// `base_signals`, or their first ones as far as the last gearbox's output torque (`gearbox.<id>.output_torque`): what a
    /// cycle's sums look at every step. A machine whose other signals cost much leaves them out.
    fn gear_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.base_signals(state, torque, out);
    }
    /// The signals of the effect views (`TORQUE_PARTS`, `LOSS_PREFIX`, `ENERGY_PARTS`, `FRICTION_SIGNALS`, belt
    /// stretch), appended after those of `base_signals`. They cost about one more evaluation of the machine's
    /// derivatives, so they are asked for only where they are recorded or added up.
    fn effect_signals(&self, _state: &[f64], _torque: &[f64], _out: &mut Vec<f64>) {}
    /// The loss powers alone, the signals `power.*` in their order among the signals, without the rest of
    /// `effect_signals`: what warms the parts every step (`thermal_parts`). Empty where the machine reports none.
    fn loss_powers(&self, _state: &[f64], _torque: &[f64], _out: &mut Vec<f64>) {}
    /// Every signal of `signal_infos`.
    fn signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.base_signals(state, torque, out);
        self.effect_signals(state, torque, out);
    }
    fn scene(&self, state: &[f64], out: &mut Scene);
    /// The forces worth seeing at `state` with the motors at `torque`, as arrows in the scene: what a belt, a rope, a rod
    /// or a guide pulls or pushes a part with, where it does. Those on the tool's body add up to its mass times what its
    /// acceleration has over gravity's.
    fn forces(&self, _state: &[f64], _torque: &[f64], _out: &mut Vec<crate::Arrow>) {}
    /// Gives the scene's `parts` of `state` the stress in them (`Part::stress`) that follows from what moves and holds them
    /// with the motors at `torque`, where `scene` alone, which knows no torque, could not.
    fn stresses(&self, _state: &[f64], _torque: &[f64], _parts: &mut [crate::Part]) {}
    /// Where the scene draws the tool when it is at `tool_pose`, in scene coordinates, so that a front end can
    /// draw a path of the tool into the scene. `None` for a machine that has no such mapping.
    fn scene_point(&self, _tool_pose: &[f64]) -> Option<[f64; 3]> {
        None
    }
    /// The parts of the machine that can hit an obstacle of the config, as boxes in scene coordinates at `state`. By
    /// default the tool alone, as a point where `scene_point` puts it (none without that mapping); a machine names
    /// the boxes of its scene that move with the tool through `scene::scene_boxes`.
    fn collision_bodies(&self, state: &[f64]) -> Vec<crate::Aabb> {
        let n = self.axes().len();
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        self.tool_state(state, &mut pos, &mut vel);
        self.scene_point(&pos).map(|centre| crate::Aabb { centre, size: [0.0; 3] }).into_iter().collect()
    }
    /// The boxes of `collision_bodies` as they stand turned, one for one: each its own size and its attitude. The planning
    /// check of the machine's own parts judges a box against a capsule with them, and an obstacle's push is shared among
    /// their corners (`collision::shared_depth`); `collision_bodies` gives the least upright
    /// box round each. Empty, the default, where they stand upright.
    fn collision_turns(&self, _state: &[f64]) -> Vec<([f64; 3], crate::draw::M3)> {
        Vec::new()
    }
    /// The slanted parts of the machine that can hit an obstacle (rods, arms, shafts), as capsules in scene coordinates
    /// at `state`, beside the boxes of `collision_bodies`. None by default.
    fn collision_capsules(&self, _state: &[f64]) -> Vec<crate::Capsule> {
        Vec::new()
    }
    /// The capsules the planning check of the machine's own parts looks at (`collision::check_path`): by default those
    /// of `collision_capsules`. A machine whose links are not checked against obstacles can add them here.
    fn self_collision_capsules(&self, state: &[f64]) -> Vec<crate::Capsule> {
        self.collision_capsules(state)
    }
    /// Which of the machine's own parts belong together and so are not checked against each other, at `state`, with
    /// `boxes` boxes (`collision_bodies`) and `capsules` capsules (`self_collision_capsules`): pairs of indices into
    /// the boxes followed by the capsules. `None`, the default, takes the rule that parts which touch, overlap or lie
    /// closer than their limit (`profile.min_own_clearance_m`) to each other at the first pose checked are joined (a carriage on its
    /// rail, a link at its joint) and every other pair is checked; that cannot see a collision of parts already in
    /// contact at that pose. A machine that knows its parts' adjacency tells it exactly. The step of the simulation is
    /// not touched: parts do not push each other there.
    fn connected_bodies(&self, _state: &[f64], _boxes: usize, _capsules: usize) -> Option<Vec<(usize, usize)>> {
        None
    }

    /// The machine's own parts as the check of them against each other takes them: by default those above
    /// (`collision_bodies`, `collision_turns`, `self_collision_capsules`, joined as `connected_bodies` tells). A machine
    /// whose frame, legs or drives its parts can run into gives them here: what an obstacle can hit stays as it is.
    fn own_parts(&self, state: &[f64]) -> crate::OwnParts {
        let (boxes, capsules) = (self.collision_bodies(state), self.self_collision_capsules(state));
        let turns = if boxes.len() + capsules.len() < 2 { Vec::new() } else { self.collision_turns(state) };
        crate::OwnParts { boxes, turns, capsules, ..Default::default() }
    }
    /// Why none of the machine's own parts can meet another, by its construction whatever the pose and the config's sizes: the
    /// key of the sentence that says so ("own-parts-..."). `None`, the default: they can, or nobody has looked.
    fn own_parts_apart(&self) -> Option<&'static str> {
        None
    }

    /// The friction contacts for the friction view. Empty where the machine tells none.
    fn friction_contacts(&self) -> Vec<FrictionContact> {
        Vec::new()
    }
    /// The steady sliding force of contact `i` at `speed`, with its levels scaled by `load_scale`, split into
    /// [Coulomb, viscous, stiction]. It opposes a positive speed.
    fn friction_curve(&self, _i: usize, _speed: f64, _load_scale: f64) -> [f64; 3] {
        [0.0; 3]
    }
    /// Whether contact `i` is a rotary one (a joint's bearings): its speed signal is an angular speed (rad/s) and its
    /// parts torques (N m), where a sliding one has m/s and N. The friction view draws the labels of its kind.
    fn friction_rotary(&self, _i: usize) -> bool {
        false
    }
    /// The speed (m/s, or rad/s for a rotary contact) up to which the friction view draws contact `i`'s curve, where
    /// the machine knows it from the highest speed of each motor's rotor, `motor_speed` (rad/s, from its drive);
    /// `None`: the owner axis's speed limit, or the fastest axis's.
    fn friction_speed_limit(&self, _i: usize, _motor_speed: &[f64]) -> Option<f64> {
        None
    }

    /// The belt sections for the belt view. Empty where the machine tells none.
    fn belt_sections(&self) -> Vec<BeltSection> {
        Vec::new()
    }

    /// The parts that warm with a loss power, for the thermal model and view. Empty where the machine tells none.
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        Vec::new()
    }

    /// The resistance to ambient (K/W) and the time constant (s) of the thermal part `id`, where the machine works them
    /// out from the part's own size (a belt: its surface and mass) in place of the config's `thermal.<kind>_resistance_k_w`
    /// and `thermal.<kind>_time_constant_s`; `None`: the config's.
    fn thermal_values(&self, _id: &str) -> Option<(f64, f64)> {
        None
    }

    /// What a rack, screw or worm behind motor `motor`'s gearbox passes on of what the gearbox gives it, where its loss is in
    /// the gearbox's row of `loss_powers` (and so warms its part): 1 without one.
    fn behind_gearbox_efficiency(&self, _motor: usize) -> f64 {
        1.0
    }

    /// Where the 13 states of a platform that a broken rod or arm lets go start (`sim_components::loose`), and after them its rods', on
    /// a machine whose config asks for such a fault; the last of its states, zero until it comes. `None`: it has none.
    fn loose_states(&self) -> Option<usize> {
        None
    }

    /// Carries a running state over to a machine rebuilt from a changed config.
    fn adopt_state(&self, old: &dyn Machine, old_state: &[f64]) -> Vec<f64> {
        if let Some(state) = adopt_as_it_is(self, old, old_state) {
            return state;
        }
        let (n, motors) = (self.axes().len(), self.motors().len());
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        old.tool_state(old_state, &mut pos, &mut vel);
        // The model changed its states (rigid <-> elastic) or its kinematics (ratio, pulley radius), and the
        // old motor and pulley angles belong to another tool pose now: kept, they would tear the belt. So the
        // same tool pose and speed, with belts and gears as they are at rest there. The controller goes on
        // with its motion, so a machine restarted at rest would be torn after a setpoint that is already moving.
        let mut state = Vec::new();
        self.equilibrium(&pos, &mut state, &mut vec![0.0; motors]);
        self.set_tool_velocity(&mut state, &vel);
        state
    }
}

/// `old_state` as `new` has it, where the two have the same kinematics (the same motor angles for the tool's pose, or none for a
/// pose no motors hold) and the same states, a loose platform's (`Machine::loose_states`) come or gone. `None` otherwise.
pub fn adopt_as_it_is<M: Machine + ?Sized>(new: &M, old: &dyn Machine, old_state: &[f64]) -> Option<Vec<f64>> {
    /// As `sim_components::loose::STATES`.
    const LOOSE: usize = 13;
    let (n, motors) = (new.axes().len(), new.motors().len());
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    old.tool_state(old_state, &mut pos, &mut vel);
    let (mut before, mut after) = (vec![0.0; motors], vec![0.0; motors]);
    old.inverse(&pos, &mut before);
    new.inverse(&pos, &mut after);
    let apart = |by: f64| before.iter().zip(&after).any(|(a, b)| (a - b).abs() > by || a.is_nan() != b.is_nan());
    let loose = old.loose_states().is_some_and(|at| old_state[at..at + LOOSE].iter().any(|v| *v != 0.0));
    if loose && apart(1e-2) {
        // Rods of another length would throw a loose platform about: a state that is none, which the simulation refuses.
        return Some(vec![f64::NAN; new.state_len()]);
    }
    // (An inverse found by iteration ends some 1e-12 rad beside itself, from another start.)
    if !loose && apart(1e-8) {
        return None;
    }
    let mut state = old_state.to_vec();
    // (Of two platforms with other rods' states the rods' come or go.)
    let at = match (old.loose_states(), new.loose_states()) {
        (Some(at), Some(_)) => Some(at + LOOSE),
        (there, here) => there.or(here),
    };
    let (had, has) = (state.len(), new.state_len());
    match at {
        Some(at) if has > had && at <= had => drop(state.splice(at..at, vec![0.0; has - had])),
        Some(at) if has < had && at + had - has <= had => drop(state.drain(at..at + had - has)),
        _ => {}
    }
    (state.len() == new.state_len()).then_some(state)
}

/// The generalised force of a force on the contact coordinates (`Machine::set_tool_force`, by default the tool's) on each of the
/// state's rates `rates`: its virtual power per unit of each rate, F . d v / d s_j, with their rates v as
/// `contact_state` gives them, linear in the state's rates (a unit step on each is exact). Its power on the rates is
/// then F . v, what the simulation books as the obstacles' work. `None` where the force is zero.
pub fn tool_force_on_rates<M: Machine + ?Sized>(
    machine: &M,
    s: &[f64],
    force: &[f64],
    rates: std::ops::Range<usize>,
) -> Option<Vec<f64>> {
    if force.iter().all(|f| *f == 0.0) {
        return None;
    }
    let n = force.len();
    let (mut pos, mut base, mut vel, mut at) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], s.to_vec());
    machine.contact_state(s, &mut pos, &mut base);
    let on = |j: usize| -> f64 {
        at[j] = s[j] + 1.0;
        machine.contact_state(&at, &mut pos, &mut vel);
        at[j] = s[j];
        force.iter().zip(vel.iter().zip(&base)).map(|(f, (v, b))| f * (v - b)).sum()
    };
    Some(rates.map(on).collect())
}

impl std::fmt::Debug for MachineEntry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "MachineEntry({})", self.id)
    }
}

/// One line of the registration list.
pub struct MachineEntry {
    pub id: &'static str,
    pub key: &'static str,
    pub default_config: &'static str,
    /// (language code, translation file contents)
    pub i18n: &'static [(&'static str, &'static str)],
    /// What the app's simple mode offers for the machine, as TOML: the group of its card, the faults it lets the user
    /// try and the sliders with the config values they set (`sim_components::simple::Offer`). Its card's texts are in `i18n`:
    /// `<key>-simple` the plain name, `<key>-simple-what` and `<key>-simple-for` a sentence each. "" where there is none
    /// (a machine file).
    pub simple: &'static str,
    /// The dimensions a design may change and what hangs on each, as TOML (`sim_components::design`). "" where the machine
    /// brings no laws of size.
    pub design: &'static str,
    pub build: fn(&Config) -> Result<Box<dyn Machine>, ConfigError>,
    /// Configs without friction and other losses, on which the standard suite checks energy.
    pub suite_configs: fn() -> Vec<Config>,
}

impl MachineEntry {
    pub fn config(&self) -> Config {
        Config::parse(self.default_config).expect("default config of a registered machine must parse")
    }
}
