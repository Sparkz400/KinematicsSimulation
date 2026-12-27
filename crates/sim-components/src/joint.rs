//! A motor-driven rotary joint: motor, gearbox (ratio, torsional stiffness, backlash, efficiency), holding brake, the
//! motor's own friction and torque ripple, friction in the joint itself and end stops on its angle. What a machine of
//! arms that turn about their joints needs per joint; it knows no machine.
//!
//! The joint's angle (the gearbox output, the arm) and the rotor's angle are apart by the gearbox. Elastic: both are
//! states, and the gearbox's spring passes the torque between them (`Gearbox::torque`). Rigid: the rotor turns with the
//! arm times the ratio, and its inertia counts at the arm times the ratio squared (`reflected_inertia`).
//!
//! Config, read here:
//!
//! - `[motor]`, `[gearbox]`: as for every machine (`ShaftFriction`, `Ripple`, `Gearbox`, `HoldingBrake`).
//! - `[joint]`: `friction_coulomb_nm`, `friction_viscous_nm_s_rad`, `friction_smoothing_rad_s` (effects.joint_friction),
//!   `min_angle_deg`, `max_angle_deg` (the stops), `stop_stiffness_nm_rad`, `stop_damping_nm_s_rad`
//!   (effects.hard_stops).

use crate::mech::{GearTorque, Gearbox, HardStop, HoldingBrake, Ripple, ShaftFriction};
use sim_core::{Config, ConfigError, FRICTION_SIGNALS, SignalInfo};

#[derive(Debug, Clone)]
pub struct RotaryJoint {
    pub gearbox: Gearbox,
    /// Rotor and gearbox input, kg m^2: what the brake holds and the motor turns.
    pub rotor_inertia: f64,
    /// Motor bearing friction, at the rotor.
    pub shaft: ShaftFriction,
    pub ripple: Ripple,
    pub brake: HoldingBrake,
    /// Friction in the joint (bearings of the arm), at the output, N m.
    pub friction: ShaftFriction,
    /// The stops at both ends of the angle range, N m/rad and N m s/rad; zero with effects.hard_stops off.
    pub stops: HardStop,
    /// The angles of the stops, rad.
    pub range: (f64, f64),
    /// What a screw, rack or worm puts on the configured gearbox's efficiency (1 for none): kept apart so that the
    /// gearbox's temperature can set its own share (`JointMachine::set_part_temperatures`), and so that the torque at
    /// the gearbox output can be told from the force at the joint.
    pub extra_efficiency: f64,
    /// The configured gearbox has ratio 1: it is the coupling of a direct drive, also with a screw or rack behind it
    /// (which changes the ratio). Nothing then warms as a gearbox, and its loss is the coupling's.
    pub coupled: bool,
    /// Behind a screw the shaft turns against the joint's travel (`spin`).
    pub(crate) against: bool,
    /// What a screw's or pinion's inertia J_c, reflected to the motor in `rotor_inertia` as J_c / i^2, has of angular
    /// momentum more than that per rad/s of the motor, J_c (1 / i - 1 / i^2) behind the gear i (`spin`).
    pub(crate) output_spin: f64,
}

impl RotaryJoint {
    pub fn from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let on = cfg.bool("effects.joint_friction")?;
        let (min, max) = (cfg.f64("joint.min_angle_deg")?.to_radians(), cfg.f64("joint.max_angle_deg")?.to_radians());
        if min >= max {
            return Err(ConfigError::Invalid("joint.max_angle_deg".into()));
        }
        let (stiffness, damping) =
            (cfg.positive("joint.stop_stiffness_nm_rad")?, cfg.non_negative("joint.stop_damping_nm_s_rad")?);
        let friction = ShaftFriction {
            coulomb: if on { cfg.non_negative("joint.friction_coulomb_nm")? } else { 0.0 },
            viscous: if on { cfg.non_negative("joint.friction_viscous_nm_s_rad")? } else { 0.0 },
            smoothing: cfg.positive("joint.friction_smoothing_rad_s")?,
            ..ShaftFriction::NONE
        };
        Self::with(cfg, friction, Self::stops(cfg, stiffness, damping)?, (min, max))
    }

    /// A joint that slides (a carriage on its guides), its coordinate the travel in m: `[slide]` `stroke_m` (the stops
    /// at 0 and the stroke), `friction_coulomb_n`, `friction_viscous_n_s_m`, `friction_smoothing_m_s` (the guides,
    /// effects.joint_friction), `stop_stiffness_n_m`, `stop_damping_n_s_m` (effects.hard_stops). Motor and gearbox as for
    /// `from_config`; a transmission (`transmission::Converter`) turns the gearbox into one in N and m.
    ///
    /// With effects.slide_presliding (a config without the switch has it off) the guides' friction is a presliding
    /// state (`ShaftFriction::presliding_force`) of stiffness `presliding_stiffness_n_m`, its level the breakaway force
    /// `friction_breakaway_n` at rest falling to the Coulomb level over `friction_stribeck_m_s`.
    ///
    /// With effects.film_friction (off where a config has no switch) the viscous part grows with the speed to the power 2/3,
    /// `friction_viscous_n_s_m` holding at `friction_film_speed_m_s` (`ShaftFriction::viscous_at`).
    pub fn linear_from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let on = cfg.bool("effects.joint_friction")?;
        let presliding = on && cfg.get("effects.slide_presliding").is_ok() && cfg.bool("effects.slide_presliding")?;
        let coulomb = if on { cfg.non_negative("slide.friction_coulomb_n")? } else { 0.0 };
        let film = cfg.get("effects.film_friction").is_ok() && cfg.bool("effects.film_friction")?;
        let friction = ShaftFriction {
            coulomb,
            film: if film { cfg.positive("slide.friction_film_speed_m_s")? } else { 0.0 },
            viscous: if on { cfg.non_negative("slide.friction_viscous_n_s_m")? } else { 0.0 },
            smoothing: cfg.positive("slide.friction_smoothing_m_s")?,
            ..ShaftFriction::NONE
        };
        let friction = if presliding {
            ShaftFriction {
                stiction: cfg.non_negative("slide.friction_breakaway_n")?.max(coulomb),
                stribeck: cfg.positive("slide.friction_stribeck_m_s")?,
                presliding: cfg.positive("slide.presliding_stiffness_n_m")?,
                ..friction
            }
        } else {
            friction
        };
        let stops =
            Self::stops(cfg, cfg.positive("slide.stop_stiffness_n_m")?, cfg.non_negative("slide.stop_damping_n_s_m")?)?;
        Self::with(cfg, friction, stops, (0.0, cfg.positive("slide.stroke_m")?))
    }

    fn stops(cfg: &Config, stiffness: f64, damping: f64) -> Result<HardStop, ConfigError> {
        Ok(if cfg.bool("effects.hard_stops")? {
            HardStop { stiffness, damping, ..HardStop::NONE }
        } else {
            HardStop::NONE
        })
    }

    /// Motor and gearbox from `[motor]` and `[gearbox]`, with the joint's own friction, stops and range.
    pub fn with(
        cfg: &Config,
        friction: ShaftFriction,
        stops: HardStop,
        range: (f64, f64),
    ) -> Result<Self, ConfigError> {
        let rotor_inertia =
            cfg.positive("motor.rotor_inertia_kgm2")? + cfg.non_negative("gearbox.inertia_at_input_kgm2")?;
        let mut gearbox = Gearbox::from_config(cfg)?;
        if cfg.get("strain_wave").is_ok() && gearbox.ratio.abs() >= 30.0 {
            // A flexspline has two teeth fewer than the circular spline and gives i = z / 2: one of its z = 2 i teeth is pi / i.
            gearbox.loose.tooth = std::f64::consts::PI / gearbox.ratio.abs();
        }
        Ok(Self {
            coupled: gearbox.is_coupling(),
            gearbox,
            rotor_inertia,
            shaft: ShaftFriction::from_config(cfg)?,
            ripple: Ripple::from_config(cfg)?,
            brake: HoldingBrake::from_config(cfg, rotor_inertia)?,
            friction,
            stops,
            range,
            extra_efficiency: 1.0,
            against: false,
            output_spin: 0.0,
        })
    }

    pub fn ratio(&self) -> f64 {
        self.gearbox.ratio
    }

    /// The angular momentum of all that turns with the motor per rad/s of it, kg m^2, about the joint's axis (a rack's
    /// pinion's): J_r + J_c / i, the motor's rotor at its own speed and a screw or pinion behind the gear at 1 / i of it,
    /// where the kinetic energy has J_c / i^2. Negative behind a screw, whose shaft turns against the way the joint
    /// moves: a right-hand thread's nut, held from turning, moves by -lead a turn of the shaft about the same direction (a
    /// screw turned clockwise seen from behind goes ahead of its nut, so one that cannot go ahead draws the nut back); a
    /// turning nut on a held shaft drives it the same way. A gear that reverses (i < 0) has it in the motor's speed.
    pub fn spin(&self) -> f64 {
        let spin = self.rotor_inertia + self.output_spin;
        if self.against { -spin } else { spin }
    }

    /// Its train for the time-optimal plan (`Machine::trains`): the gearbox's spring (K1, which holds a converter's own
    /// compliance behind it in series) between the rotor and the rest of `whole`, the motor's rigid inertia at a pose, all
    /// referred to the motor over the ratio squared.
    /// Behind a screw whose stiffness follows its nut, the far end's (`train_at` takes the pose's).
    pub fn train(&self, whole: f64) -> Option<sim_core::Train> {
        Self::train_of(&self.gearbox, self.ratio(), self.rotor_inertia, whole)
    }

    /// `train` with the joint at `travel`, where a screw's stiffness follows its nut (`Gearbox::at`).
    pub fn train_at(&self, travel: f64, whole: f64) -> Option<sim_core::Train> {
        Self::train_of(&self.gearbox.at(travel), self.ratio(), self.rotor_inertia, whole)
    }

    fn train_of(g: &Gearbox, ratio: f64, rotor: f64, whole: f64) -> Option<sim_core::Train> {
        // K1 holds a converter's compliance already (`Converter::apply_back`); `band_compliance` is that same spring.
        sim_core::Train::of(g.stiffness / (ratio * ratio), rotor, whole)
    }

    /// The rotor's inertia as the joint feels it in the rigid model.
    pub fn reflected_inertia(&self) -> f64 {
        self.gearbox.ratio * self.gearbox.ratio * self.rotor_inertia
    }

    /// The parts a sub-step is cut into where the joint at `angle` and `speed` meets its stops within a base step `dt`
    /// (`HardStop::substeps`).
    pub fn stop_substeps(&self, angle: f64, speed: f64, dt: f64) -> u32 {
        let (min, max) = self.range;
        self.stops.substeps(angle - min, speed, max - min, dt)
    }

    /// What acts on the arm at the joint besides the gearbox, at its angle and speed: the joint's friction and the
    /// stops (positive turns the angle up).
    pub fn output_torque(&self, angle: f64, speed: f64) -> f64 {
        let (min, max) = self.range;
        self.stops.force(angle - min, speed, max - min) - self.friction.torque_at(angle, speed)
    }

    /// Elastic model: the gearbox torques between rotor and arm, the rotor's acceleration under the motor's torque
    /// `command` (before ripple), and the rate of the brake's deflection `brake`.
    pub fn rotor(
        &self,
        command: f64,
        rotor: f64,
        rotor_speed: f64,
        angle: f64,
        speed: f64,
        brake: f64,
        engaged: bool,
    ) -> (GearTorque, f64, f64) {
        let gear = self.gearbox.torque(rotor, rotor_speed, angle, speed);
        let (acc, rate) = self.rotor_under(command, rotor, rotor_speed, gear, brake, engaged);
        (gear, acc, rate)
    }

    /// `rotor` with the gearbox's torques `gear` given (a gear with its Maxwell arm, `Gearbox::torque_with`): the
    /// rotor's acceleration and the brake's deflection rate.
    pub fn rotor_under(
        &self,
        command: f64,
        rotor: f64,
        rotor_speed: f64,
        gear: GearTorque,
        brake: f64,
        engaged: bool,
    ) -> (f64, f64) {
        let (held, rate) = self.brake.torque(engaged, rotor_speed, brake);
        let acc = (self.ripple.apply(command, rotor) - gear.rotor - self.shaft.torque(rotor_speed) - held)
            / self.rotor_inertia;
        (acc, rate)
    }

    /// Rigid model: the torque the motor puts on the arm through a loss-free gearbox with a massless rotor at the
    /// rotor's angle and speed (ripple, motor friction and the brake taken off), and the brake's deflection rate.
    pub fn rigid_drive(&self, command: f64, rotor: f64, rotor_speed: f64, brake: f64, engaged: bool) -> (f64, f64) {
        let (held, rate) = self.brake.torque(engaged, rotor_speed, brake);
        (self.gearbox.ratio * (self.ripple.apply(command, rotor) - self.shaft.torque(rotor_speed) - held), rate)
    }

    /// The joint's own friction torque at a steady speed at the output, split into [Coulomb, viscous, stiction] (N m;
    /// they add up to `friction.torque(speed)` of a joint without gearbox drag): the level `level` is Coulomb plus the
    /// Stribeck rise to the breakaway, both under the same tanh, and the viscous part. For the friction view.
    pub fn friction_split(&self, speed: f64) -> [f64; 3] {
        let f = &self.friction;
        let (s, seals) = (crate::mech::smooth_sign(speed / f.smoothing), f.seals);
        [seals * f.coulomb * s, f.viscous_at(speed), (f.level(speed) - seals * f.coulomb) * s]
    }

    /// The values of the friction view's signals `<id>.friction_<part>` (`sim_core::FRICTION_SIGNALS`) of this joint at
    /// an output speed: the speed, the three parts, and a load factor of 1 (a bearing's levels do not follow a load).
    pub fn friction_signals(&self, speed: f64) -> [f64; 5] {
        let [coulomb, viscous, stiction] = self.friction_split(speed);
        [speed, coulomb, viscous, stiction, 1.0]
    }

    /// The infos of `friction_signals` for a joint `id` of the owner `owner_key`: rad/s and N m.
    pub fn friction_infos(id: &str, owner_key: &str) -> Vec<SignalInfo> {
        FRICTION_SIGNALS
            .iter()
            .map(|part| {
                let unit = match *part {
                    "speed" => "rad/s",
                    "load_scale" => "",
                    _ => "N m",
                };
                let quantity = format!("quantity-friction-{}", part.replace('_', "-"));
                SignalInfo::new(format!("{id}.friction_{part}"), owner_key, &quantity, unit)
            })
            .collect()
    }

    /// Energy in the stops' springs at an angle.
    pub fn stop_energy(&self, angle: f64) -> f64 {
        let (min, max) = self.range;
        self.stops.energy(angle - min, max - min)
    }

    /// Powers lost at an angle and speed, rotor speed and brake: in the joint's friction, the stops, the motor's
    /// friction with the brake, and the gearbox's drag (W; the gearbox's loss, though it acts on the rotor).
    pub fn losses(&self, angle: f64, speed: f64, rotor_speed: f64, brake: f64, engaged: bool) -> [f64; 4] {
        let (min, max) = self.range;
        let held = self.brake.torque(engaged, rotor_speed, brake).0;
        let drag_torque = self.shaft.drag_torque(rotor_speed);
        let drag = drag_torque * rotor_speed;
        [
            self.friction.torque_at(angle, speed) * speed,
            self.stops.loss_power(angle - min, speed, max - min),
            (self.shaft.torque_by(rotor_speed, drag_torque) + held) * rotor_speed - drag,
            drag,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn joint_text() -> String {
        "format_version = 1\n[effects]\njoint_friction = true\nhard_stops = true\nmotor_friction = true\ntorque_ripple = false\ngearbox_backlash = false\ngearbox_efficiency = true\ngearbox_drag = false\nmotor_stiction = false\ngearbox_lost_motion = false\ngearbox_stiffness_curve = false\nthermal_feedback = false\nholding_brake = true\n\
            [motor]\nrotor_inertia_kgm2 = 1e-4\nfriction_coulomb_nm = 0.1\nfriction_viscous_nm_s_rad = 0.0\nfriction_smoothing_rad_s = 1e-3\nfriction_breakaway_nm = 0.1\nfriction_stribeck_rad_s = 2.0\nripple_fraction = 0.0\nripple_order = 6.0\ncogging_nm = 0.0\ncogging_order = 6.0\nbrake_torque_nm = 5.0\n\
            [gearbox]\nratio = 20.0\nefficiency = 0.9\nbacklash_rad = 0.0\nstiffness_nm_rad = 1e4\ndamping_nm_s_rad = 0.0\ninertia_at_input_kgm2 = 1e-4\nefficiency_torque_nm = 100.0\nno_load_torque_nm = 0.0\nno_load_speed_rpm = 3000.0\nlost_motion_band_rad = 0.0\nhysteresis_rad = 0.0\nstiffness_t1_nm = 100.0\nstiffness_t2_nm = 100.0\nstiffness_k2_nm_rad = 1e4\nstiffness_k3_nm_rad = 1e4\n\
            [joint]\nfriction_coulomb_nm = 2.0\nfriction_viscous_nm_s_rad = 0.5\nfriction_smoothing_rad_s = 1e-3\nmin_angle_deg = -45.0\nmax_angle_deg = 90.0\nstop_stiffness_nm_rad = 1e5\nstop_damping_nm_s_rad = 0.0\n".to_string()
    }

    fn joint() -> RotaryJoint {
        RotaryJoint::from_config(&Config::parse(&joint_text()).unwrap()).unwrap()
    }

    /// By hand: joint friction 2 N m + 0.5 N m s/rad at 4 rad/s is 4 N m against the motion; 0.01 rad beyond the upper
    /// stop pushes back with 1e5 * 0.01 = 1000 N m; the rotor (1e-4 + 1e-4 kg m^2) is felt at the arm as 2e-4 * 400 =
    /// 0.08 kg m^2; 1 N m at the motor with 0.1 N m friction gives 18 N m at the arm in the rigid model.
    #[test]
    fn a_joint_adds_friction_stops_and_the_rotor_as_calculated() {
        let j = joint();
        assert!((j.output_torque(0.0, 4.0) + 4.0).abs() < 1e-9);
        assert!((j.output_torque(90f64.to_radians() + 0.01, 0.0) + 1000.0).abs() < 1e-6);
        assert!((j.output_torque(-45f64.to_radians() - 0.01, 0.0) - 1000.0).abs() < 1e-6);
        assert!((j.reflected_inertia() - 0.08).abs() < 1e-12);
        assert!((j.rigid_drive(1.0, 0.0, 10.0, 0.0, false).0 - 18.0).abs() < 1e-9);
        // Elastic: twisted by 1 mrad at the output, the gearbox passes 10 N m to the arm and takes 0.5 N m from the rotor.
        let (gear, acc, _) = j.rotor(0.0, 20.0 * 1e-3, 0.0, 0.0, 0.0, 0.0, false);
        assert!((gear.output - 10.0).abs() < 1e-9 && (acc + 0.5 / 2e-4).abs() < 1e-6);
        // The losses at 4 rad/s at the arm and 80 rad/s at the rotor: 16 W in the joint, 8 W in the motor bearings.
        let [joint_loss, stop_loss, motor_loss, _] = j.losses(0.0, 4.0, 80.0, 0.0, false);
        assert!((joint_loss - 16.0).abs() < 1e-9 && stop_loss == 0.0 && (motor_loss - 8.0).abs() < 1e-9);
    }
    /// A pinion of 50 mm radius (stiffness 1e7 N/m, backlash 0.1 mm, 95 %, 0.04 kg m^2) behind the gearbox of ratio 20
    /// (1e4 N m/rad, 90 %, rotor and input 2e-4 kg m^2), by hand: ratio 20 / 0.05 = 400 rad/m; the gearbox seen at the
    /// rack 1e4 / 0.05^2 = 4e6 N/m, in series with 1e7: 1 / (2.5e-7 + 1e-7) = 2.857143e6 N/m; efficiency 0.9 * 0.95 =
    /// 0.855; the pinion at the rotor 0.04 / 400 = 1e-4, so 3e-4 kg m^2. Backlash off: none; on, the gearbox's 2 mrad
    /// seen at the rack (0.1 mm) plus the rack's 0.1 mm, half of it 0.1 mm.
    #[test]
    fn a_converter_behind_the_gearbox_gives_the_hand_calculated_joint() {
        use crate::transmission::Converter;
        let pinion = Converter {
            lever: 0.05,
            stiffness: 1e7,
            backlash: 1e-4,
            efficiency: 0.95,
            inertia: 0.04,
            damping_ratio: 0.0,
        };
        let mut cfg = Config::parse(&joint_text()).unwrap();
        let mut j = RotaryJoint::from_config(&cfg).unwrap();
        pinion.apply(&cfg, &mut j).unwrap();
        let close = |a: f64, b: f64| (a / b - 1.0).abs() < 1e-9;
        assert!(
            close(j.ratio(), 400.0) && close(j.gearbox.stiffness, 2.857142857e6) && close(j.gearbox.efficiency, 0.855)
        );
        assert!(close(j.rotor_inertia, 3e-4) && j.gearbox.half_backlash == 0.0);
        cfg.set_text("effects.gearbox_backlash = true").unwrap();
        cfg.set_text("gearbox.backlash_rad = 0.002").unwrap();
        let mut j = RotaryJoint::from_config(&cfg).unwrap();
        pinion.apply(&cfg, &mut j).unwrap();
        assert!(close(j.gearbox.half_backlash, 1e-4));
    }

    /// The mesh friction's bristle behind a converter is in N/m: a pinion of 50 mm (1e7 N/m) behind the 1e4 N m/rad
    /// gearbox gives the series 2.857143e6 N/m, MESH_STIFFNESS times it. A stiff gearbox (1e12 N m/rad) behind a rigid
    /// 50 mm lever would give 1e12 / 0.05^2 = 4e14 N/m; the cap is the rotor (2e-4 kg m^2) at 20 / 0.05 = 400 rad/m,
    /// 2e-4 * 400^2 = 32 kg, times (BRISTLE_RATE_MAX / 4)^2 = (2.5e4)^2: 32 * 6.25e8 = 2e10 N/m.
    #[test]
    fn a_converters_mesh_bristle_is_in_newtons_per_metre_and_capped() {
        use crate::transmission::Converter;
        let text = joint_text()
            .replace("gearbox_lost_motion = false", "gearbox_lost_motion = false\ngearbox_mesh_friction = true");
        let mut cfg = Config::parse(&text).unwrap();
        let mut j = RotaryJoint::from_config(&cfg).unwrap();
        Converter { lever: 0.05, stiffness: 1e7, backlash: 0.0, efficiency: 0.95, inertia: 0.04, damping_ratio: 0.0 }
            .apply(&cfg, &mut j)
            .unwrap();
        assert!((j.gearbox.mesh_stiffness / 2.857142857e6 - 1.0).abs() < 1e-9);
        cfg.set_text("gearbox.stiffness_nm_rad = 1e12").unwrap();
        let mut j = RotaryJoint::from_config(&cfg).unwrap();
        Converter {
            lever: 0.05,
            stiffness: f64::INFINITY,
            backlash: 0.0,
            efficiency: 1.0,
            inertia: 0.0,
            damping_ratio: 0.0,
        }
        .apply(&cfg, &mut j)
        .unwrap();
        assert!((j.gearbox.mesh_stiffness / 2e10 - 1.0).abs() < 1e-9);
    }

    /// The slide's own table: its stroke, its guides' friction in N, its stops in N/m.
    #[test]
    fn a_linear_joint_reads_its_slide() {
        let text = joint_text()
            + "[slide]
stroke_m = 0.8
friction_coulomb_n = 30.0
friction_viscous_n_s_m = 40.0
friction_smoothing_m_s = 1e-3
stop_stiffness_n_m = 2e6
stop_damping_n_s_m = 0.0
";
        let j = RotaryJoint::linear_from_config(&Config::parse(&text).unwrap()).unwrap();
        assert_eq!(j.range, (0.0, 0.8));
        // 30 N + 40 N s/m * 0.5 m/s against the motion; 1 mm beyond the far stop, 2000 N back.
        assert!((j.output_torque(0.4, 0.5) + 50.0).abs() < 1e-9);
        assert!((j.output_torque(0.801, 0.0) + 2000.0).abs() < 1e-6);
    }

    /// Hand value: at 2 rad/s (far above the 1e-3 smoothing) the joint of the text has Coulomb 2 N m, viscous
    /// 0.5 * 2 = 1 N m and no stiction rise; the parts add up to `friction.torque` and the signals carry them.
    #[test]
    fn friction_view_parts_add_up() {
        let j = joint();
        let [c, v, s] = j.friction_split(2.0);
        assert!((c - 2.0).abs() < 1e-9 && (v - 1.0).abs() < 1e-12 && s.abs() < 1e-12);
        assert!((c + v + s - j.friction.torque(2.0)).abs() < 1e-12);
        assert!((c + v + s + j.friction.torque(-2.0)).abs() < 1e-12, "odd in the speed");
        assert_eq!(j.friction_signals(2.0), [2.0, c, v, s, 1.0]);
        assert_eq!(RotaryJoint::friction_infos("joint.1", "arm-1").len(), sim_core::FRICTION_SIGNALS.len());
        // A breakaway level of 5 N m falling over 1 rad/s: at 1 rad/s the rise is (5 - 2) e^-1 = 1.10364 N m, the
        // Coulomb part stays 2 N m; together the torque less the viscous part.
        let mut j = j;
        (j.friction.stiction, j.friction.stribeck) = (5.0, 1.0);
        let [c, v, s] = j.friction_split(1.0);
        assert!((c - 2.0).abs() < 1e-9 && (s - 3.0 * (-1.0f64).exp()).abs() < 1e-9 && (v - 0.5).abs() < 1e-12);
        assert!((c + v + s - j.friction.torque(1.0)).abs() < 1e-12);
    }
}
