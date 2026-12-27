//! The verdicts: each a value of a load against its limit.

use super::*;
use sim_core::{Config, ConfigError};

/// The motor's S1 torque at a speed, as Siemens sizes a cycle (RMS torque at the mean speed against it): from the static
/// torque kt I_0 at standstill (`motor.stall_current_a`) straight to the rated torque at the rated speed, and on along
/// that line above it. `None` where the config has no stall current. Where it has the maker's printed curve
/// (`motor.s1_curve_speed_rad_s` and `motor.s1_curve_torque_nm`, digitised from the graph) the torque is read from it,
/// linearly between its points (`drive::s1_interpolated`), with the bend the voltage limit gives above the rated speed.
pub fn s1_torque(cfg: &Config, speed: f64) -> Result<Option<f64>, ConfigError> {
    let curve = crate::drive::s1_curve_of(cfg)?;
    let still = match cfg.get("motor.stall_current_a") {
        Ok(_) => cfg.positive("motor.torque_constant_nm_a")? * cfg.positive("motor.stall_current_a")?,
        Err(_) => 0.0,
    };
    let (rated, rated_speed) = (cfg.positive("drive.rated_torque_nm")?, cfg.positive("drive.rated_speed_rad_s")?);
    Ok(crate::drive::s1_at(&curve, still, rated, rated_speed, speed))
}

/// What `motor-s1` holds a motor's RMS torque against, by its own config: `s1_torque` at the load's mean speed, of a servo
/// motor. A stepper's and an induction motor's heat is judged by "motor-thermal" alone.
pub(crate) fn s1_limit(cfg: &Config, load: &MotorLoad) -> Result<Option<f64>, ConfigError> {
    let servo = cfg.get("motor.kind").ok().and_then(|v| v.as_str()).is_none_or(|kind| kind == "servo");
    if servo { s1_torque(cfg, load.mean_speed) } else { Ok(None) }
}

/// One judgement of a cycle: a value the cycle reached against what a part allows.
#[derive(Debug, Clone, PartialEq)]
pub struct Verdict {
    /// What is judged, e.g. "motor-thermal" or "belt-tension".
    pub check: &'static str,
    /// The motor it concerns, where it concerns one.
    pub motor: Option<usize>,
    pub value: f64,
    pub limit: f64,
    pub ok: bool,
}

/// Whether a value or a limit of these verdicts is NaN or infinite: what an unstable, diverging loop leaves behind
/// (a result that is not a number is not a pass either). Front ends say so (`verdict-not-finite`). A life of infinity
/// is no such result: a part that takes no load or no turn does not wear out, and passes (its row is kept).
pub fn any_not_finite<'a>(verdicts: impl IntoIterator<Item = &'a Verdict>) -> bool {
    verdicts.into_iter().any(|v| {
        let endless = v.check.ends_with("-life") && v.value == f64::INFINITY && v.limit.is_finite();
        !endless && (!v.value.is_finite() || !v.limit.is_finite())
    })
}

/// Keys that no default config has and a config file may add (see `load_config`): ratings that `verdicts` judges, the
/// `[conveyor]` table (`conveyor::Conveyor`), whose cycle picks from a belt, the `[gripper]` table and the motor kinds'
/// own keys (`drive::Motor`: a stepper's and an induction motor's).
pub const RATINGS_BEYOND_DEFAULT: &[&str] = &[
    "validity",
    "coupling",
    "field_path",
    // What the machine's own parts keep from each other (`collision::own_limit`).
    "profile.min_own_clearance_m",
    // The strength of struts, welds, bolts and the stand (`strength`).
    "strength",
    "strength.strut",
    "strength.weld",
    "strength.bolt",
    "strength.fatigue_safety_factor",
    "strength.stand_detail_category_pa",
    "strength.stand_aluminium_category_pa",
    "strength.stand_aluminium_slopes",
    "ratings.stand_min_buckling_factor",
    // Guides on rollers (`guide_life_law`).
    "ratings.guide_rollers",
    // The iron loss of an induction motor (`induction`).
    "motor.rated_iron_loss_w",
    // The disk margin all loops together are to keep (`mimo`).
    "ratings.min_disk_margin",
    // At which temperature rise of its winding, by its sensor, a drive switches off (`fault::Settings`).
    "drive.motor_temperature_trip_rise_k",
    // The limit switches beyond the travel (`switches`).
    "limit_switch",
    "limit_switch.overtravel_m",
    "limit_switch.overtravel_rad",
    // What manufacture and assembly leave of the dimensions (`tolerances`).
    "tolerances",
    "tolerances.class",
    "tolerances.distribution",
    "tolerances.angle_rad",
    "tolerances.joint_place_m",
    "tolerances.zero_m",
    "tolerances.zero_rad",
    "tolerances.pitch_m_per_m",
    "tolerances.squareness_rad",
    "tolerances.straightness_m_per_m",
    "tolerances.of",
    // The protective device, the wiring and the cabinet (`practice`).
    "safety",
    "safety.device",
    "safety.detection_capability_m",
    "safety.field_height_m",
    "safety.guard_reach_m",
    "safety.device_response_s",
    "safety.controller_response_s",
    "safety.drive_response_s",
    "safety.stop_category",
    "safety.distance_m",
    "safety.curtain_top_m",
    "safety.hazard_height_m",
    "safety.edition",
    "safety.supplement_z_m",
    "safety.standstill_speed_m_s",
    "safety.standstill_speed_rad_s",
    "safety.standstill_window_m",
    "safety.standstill_window_rad",
    "safety.brake_reserve",
    "safety.brake_torque_low_share",
    "wiring",
    "wiring.motor_cable_length_m",
    "wiring.motor_cable_mm2",
    "wiring.max_voltage_drop",
    "wiring.method",
    "wiring.ambient_c",
    "wiring.cables_together",
    "wiring.line_voltage_v",
    "wiring.phases",
    "wiring.supply_cable_length_m",
    "wiring.supply_cable_mm2",
    "wiring.power_factor",
    "wiring.other_power_w",
    "wiring.line_choke",
    "wiring.power_factor_with_choke",
    "wiring.precharge_ohm",
    "wiring.motor_cable_max_m",
    "wiring.supply_short_circuit_ka",
    "wiring.breaker_capacity_ka",
    "wiring.breaker_let_through_a2s",
    "wiring.motor_ambient_c",
    "wiring.altitude_m",
    // The supply networks (`networks`).
    "ratings.dc_link_undervoltage_v",
    "mains",
    "mains.dip_share",
    "mains.dip_s",
    "mains.interruption_s",
    "mains.outage_detection_s",
    "mains.outage_stop",
    "mains.undervoltage_share",
    "supply_24v",
    "supply_24v.rated_current_a",
    "supply_24v.overload",
    "supply_24v.boost",
    "supply_24v.short_time",
    "supply_24v.hold_up_s",
    "supply_24v.least_input_share",
    "supply_24v.buffer_s",
    "supply_24v.voltage_v",
    "supply_24v.tolerance",
    "supply_24v.protection",
    "supply_24v.controller_a",
    "supply_24v.controller_cable_m",
    "supply_24v.controller_cable_mm2",
    "supply_24v.controller_least_v",
    "supply_24v.controller_bridges_s",
    "supply_24v.drive_a",
    "supply_24v.drives_cable_m",
    "supply_24v.drives_cable_mm2",
    "supply_24v.drive_least_v",
    "supply_24v.brake_opening_a",
    "supply_24v.brake_holding_a",
    "supply_24v.brake_least_v",
    "supply_24v.brake_pull_in_v",
    "supply_24v.brake_coil_c",
    "supply_24v.brake_core_mm2",
    "supply_24v.valve_a",
    "supply_24v.valves_cable_m",
    "supply_24v.valves_cable_mm2",
    "supply_24v.valve_least_v",
    "supply_24v.other_a",
    "supply_24v.other_cable_m",
    "supply_24v.other_cable_mm2",
    "supply_24v.other_least_v",
    "cabinet",
    "cabinet.width_m",
    "cabinet.height_m",
    "cabinet.depth_m",
    "cabinet.placement",
    "cabinet.heat_transfer_w_m2k",
    "cabinet.ambient_c",
    "cabinet.max_inside_c",
    "cabinet.breaker_derating_1_k",
    "cabinet.other_heat_w",
    "cabinet.resistor_inside",
    "cabinet.drive_loss_idle_w",
    "cabinet.drive_loss_w_per_a",
    // The performance level of the stop function (`performance`).
    "stop_function",
    "stop_function.severity",
    "stop_function.exposure",
    "stop_function.avoidance",
    "stop_function.operations_per_hour",
    "stop_function.hours_per_day",
    "stop_function.days_per_year",
    "stop_input",
    "stop_input.pfh_per_h",
    "stop_input.category",
    "stop_input.mttfd_years",
    "stop_input.b10d_cycles",
    "stop_input.dc_avg",
    "stop_input.ccf_points",
    "stop_input.test_channel_mttfd_years",
    "stop_input.tests_per_demand",
    "stop_input.fault_exclusion",
    "stop_logic",
    "stop_logic.pfh_per_h",
    "stop_logic.category",
    "stop_logic.mttfd_years",
    "stop_logic.b10d_cycles",
    "stop_logic.dc_avg",
    "stop_logic.ccf_points",
    "stop_logic.test_channel_mttfd_years",
    "stop_logic.tests_per_demand",
    "stop_logic.fault_exclusion",
    // How fast the tool may hit a person (`contact`).
    "body_contact",
    "body_contact.area_m2",
    "body_contact.mass",
    "body_contact.moving_mass_kg",
    "body_contact.tool_mass_kg",
    "body_contact.region",
    // A changer and its tools (`tool_changer`).
    "tool_changer",
    "tool_changer.couple_s",
    "tool_changer.max_force_n",
    "tool_changer.max_moment_nm",
    "tool_changer.tool",
    "stop_output",
    "stop_output.pfh_per_h",
    "stop_output.category",
    "stop_output.mttfd_years",
    "stop_output.b10d_cycles",
    "stop_output.dc_avg",
    "stop_output.ccf_points",
    "stop_output.test_channel_mttfd_years",
    "stop_output.tests_per_demand",
    "stop_output.fault_exclusion",
    // The workpiece and the force control (`press`).
    "contact",
    "contact.axis",
    "contact.direction",
    "contact.position_m",
    "contact.stiffness_n_per_m",
    "contact.damping_ns_per_m",
    "contact.curve",
    "force_control",
    "force_control.source",
    "force_control.gain_m_per_ns",
    "force_control.sensor_delay_s",
    "force_control.sensor_noise_n",
    "force_control.tolerance_n",
    "ratings.press_max_overshoot",
    "ratings.press_min_phase_margin_deg",
    // Counterweights and springs on the axes (`balance`).
    "effects.balancer",
    "balancer",
    // The machine's beam (`beam::BeamRatings`), its profile, and the stand under the machine (`stand::Stand`).
    "parts.beam",
    "beam.section_modulus_m3",
    // What the drawn rods and ropes carry their force over (`carried::Sections`).
    "section",
    "ratings.beam_max_deflection_m",
    "ratings.beam_max_stress_pa",
    "stand",
    "stand.node",
    "stand.member",
    "stand.carries",
    "stand.machine_mass_kg",
    "stand.machine_centre_m",
    "stand.machine_inertia_kgm2",
    "stand.joint_stiffness_nm_rad",
    "stand.damping_ratio",
    "ratings.stand_min_frequency_hz",
    "ratings.stand_max_stress_pa",
    // The room a machine is given (`space`), and the mean power it may take from the supply.
    "space.centre_m",
    "space.size_m",
    "ratings.max_mean_power_w",
    // What a drive turns to heat (`electrics::drive_losses`), which a catalogue drive brings.
    "ratings.drive_power_loss_w",
    // A guide's moment ratings (Mx, My, Mz), which its equivalent load takes where a machine gives the moments.
    "ratings.guide_moment_x_nm",
    "ratings.guide_moment_y_nm",
    "ratings.guide_moment_z_nm",
    // Optional end stops of a joint that turns on without stops of its own.
    "joint.stop_min_deg",
    "joint.stop_max_deg",
    // A guide set's carriages and rail length for the catalogue's guides, and the share of the moved mass and of the guide
    // friction that the config's own guide carriages are (`catalog::mechanics`).
    "ratings.guide_carriages",
    "ratings.guide_rail_length_m",
    "mass.guide_carriages_kg",
    "friction_x.seal_drag_n",
    "friction.seal_drag_n",
    "slide.seal_drag_n",
    // The gear's presliding stiffnesses over K1 and the rack's pressure angle (`mech::Gearbox`, `transmission::RackPinion`).
    "gearbox.hysteresis_stiffness_factor",
    "gearbox.mesh_stiffness_factor",
    "rack.pressure_angle_deg",
    // A screw shaft's axial stiffness, where its root section does not give it (`transmission::BallScrew`).
    "screw.stiffness_ea_n",
    // The housing's highest rise (`charts::utilisation`).
    "ratings.housing_max_rise_k",
    // The maker's printed S1 curve (`s1_torque`).
    "motor.s1_curve_speed_rad_s",
    "motor.s1_curve_torque_nm",
    // What `stop::study` judges the worst stop against.
    "ratings.max_stopping_distance_m",
    "ratings.max_stopping_angle_rad",
    "ratings.brake_max_work_j",
    // A gearbox's thermal input speed n1N (`gearbox-thermal-speed`), which a catalogue gearbox brings.
    "ratings.gearbox_rated_input_speed_rpm",
    // The other ratings a part of the catalogue brings where the config has none: a coupling's or gearbox's, and those of
    // the bearing on a pulley's shaft.
    "ratings.gearbox_rated_torque_nm",
    "ratings.gearbox_max_torque_nm",
    "ratings.gearbox_max_input_speed_rpm",
    "ratings.gearbox_reference_speed_rpm",
    "ratings.pulley_bearing_load_rating_n",
    // The torque the planet bearings' n2B is stated at (`gearbox_life_h`), which a catalogue gearbox with n2B brings.
    "ratings.gearbox_life_reference_torque_nm",
    // The guides' bristle damping fading with the speed (`mech::Lugre::damping`), off where a config has no switch.
    "effects.bristle_damping_fade",
    // The gripper's time and hold (`gripper::Gripper`), and the hold's safety factor.
    "effects.gripper_time",
    "gripper",
    "gripper.kind",
    "gripper.close_s",
    "gripper.open_s",
    "gripper.cup_volume_m3",
    "gripper.generator_flow_m3_s",
    "gripper.vacuum_pa",
    "gripper.holding_pressure_pa",
    "gripper.vent_flow_m3_s",
    "gripper.release_pressure_pa",
    "gripper.cup_area_m2",
    "gripper.friction_coefficient",
    "gripper.grip_force_n",
    "gripper.lever_m",
    // The gripper as a moving body (`grasp::Grasp`).
    "effects.gripper_dynamics",
    "gripper.jaw_drive",
    "gripper.jaw_mass_kg",
    "gripper.jaw_travel_m",
    "gripper.jaw_friction_n",
    "gripper.jaw_clearance_m",
    "gripper.finger_stiffness_n_m",
    "gripper.finger_damping_ratio",
    "gripper.grip_force_n",
    "gripper.piston_area_m2",
    "gripper.chamber_dead_volume_m3",
    "gripper.supply_pressure_bar",
    "gripper.valve_c_dm3_s_bar",
    "gripper.valve_b",
    "gripper.drive_speed_m_s",
    "gripper.drive_force_n",
    "gripper.leak_flow_m3_s",
    "gripper.part_inertia_kgm2",
    "gripper.part_centre_m",
    "gripper.stiffness_lateral_n_m",
    "gripper.stiffness_axial_n_m",
    "gripper.stiffness_tilt_nm_rad",
    "gripper.stiffness_twist_nm_rad",
    "gripper.compliance_damping_ratio",
    "gripper.lose_slip_m",
    "ratings.part_slip_tolerance_m",
    "ratings.part_place_tolerance_m",
    // What the payload is (`gripper::Product`).
    "payload",
    "payload.product",
    "payload.product.base_m",
    "payload.product.centre_height_m",
    "payload.product.support",
    "payload.product.friction_coefficient",
    // The liquid in it (`liquid::Liquid`).
    "payload.liquid",
    "payload.liquid.shape",
    "payload.liquid.radius_m",
    "payload.liquid.size_m",
    "payload.liquid.fill_m",
    "payload.liquid.freeboard_m",
    "payload.liquid.density_kg_m3",
    "payload.liquid.damping",
    "payload.liquid.shape_moves",
    "ratings.product_safety_factor",
    "ratings.gripper_safety_factor",
    // What the process puts on the tool along a path's feed moves (`process::PathForce`).
    "process",
    "process.force_tangential_n",
    "process.force_normal_n",
    "process.force_axial_n",
    // A path in place of the cycle (`sim::with_path`).
    "path",
    "path.file",
    "path.program",
    "path.time_optimal",
    // How fast a robot program turns the tool (`program::read_with`).
    "program",
    "program.orientation_speed_rad_s",
    // Where the workpiece lies, and how a drawing is run (`frame`, `dxf`).
    "program.frame_origin_m",
    "program.frame_turn_rad",
    "program.dxf_unit_m",
    "program.dxf_join_m",
    "program.dxf_speed_m_s",
    "program.dxf_lift_m",
    // The factor on a program's programmed feeds, 1 without it (`control::Controller::feed_override`).
    "profile.feed_override",
    "ratings.settling_tolerance_rad",
    // The tool's error while it moves ("tracking", "tracking-angle"): no shipped config asks a limit for it.
    "ratings.tracking_tolerance_m",
    "ratings.tracking_tolerance_rad",
    "ratings.pulley_max_torque_nm",
    "ratings.motor_bearing_load_rating_n",
    // Where the 3D view finds CAD files of the parts: a directory relative to the config file, or a list (sim-app).
    "scene",
    "scene.meshes_dir",
    "scene.meshes",
    "conveyor",
    "conveyor.enabled",
    "conveyor.direction",
    "conveyor.speed_m_s",
    "conveyor.ramp_s",
    "conveyor.origin",
    "conveyor.length_m",
    "conveyor.pitch_s",
    "conveyor.arrivals_s",
    "conveyor.window_m",
    "conveyor.lift",
    "conveyor.grip_s",
    "conveyor.release_s",
    "conveyor.place",
    "conveyor.place_direction",
    "conveyor.place_speed_m_s",
    "conveyor.tracking_tolerance_m",
    "conveyor.source",
    "conveyor.source.arrival",
    "conveyor.source.min_gap_s",
    "conveyor.source.seed",
    "conveyor.source.spread",
    "conveyor.source.camera_error",
    "conveyor.source.kinds",
    // The machine elements of the catalogue (`catalog::ELEMENTS`) and what a named stepper brings.
    "parts.coupling",
    "parts.brake",
    "parts.pinion",
    "parts.rack",
    "parts.valve",
    "parts.cup",
    "parts.ejector",
    "parts.bearing",
    "parts.chain",
    "parts.scale",
    "parts.cable_chain",
    "parts.buffer",
    "parts.screw_bearing",
    "parts.rope",
    "parts.pulley",
    "parts.safety_device",
    "parts.safety_relay",
    // What the shock absorber, the cable chain and the screw bearing bring: the shock absorber ahead of an end stop, what the cables in a chain weigh and how tight
    // they bend, and the ratings of the bearing that takes a screw's thrust.
    "hard_stop.buffer_stroke_m",
    "hard_stop.buffer_stiffness_n_m",
    "hard_stop.buffer_damping_n_s_m",
    "hard_stop.buffer_energy_j",
    "hard_stop.buffer_mass_min_kg",
    "hard_stop.buffer_mass_max_kg",
    "cable_chain.cables_kg_m",
    "cable_chain.min_bend_radius_m",
    "screw.bearing_dynamic_load_rating_n",
    "screw.bearing_static_load_rating_n",
    "screw.bearing_preload_n",
    "screw.bearing_max_speed_rpm",
    "motor.pull_out_speed_rad_s",
    "motor.pull_out_torque_nm",
    "motor.kind",
    "motor.rotor_teeth",
    "motor.detent_torque_nm",
    "effects.detent_torque",
    "drive.microsteps",
    "drive.stepper_current_a",
    "drive.stepper_control",
    "effects.standstill_current_reduction",
    "drive.standstill_current_share",
    "drive.standstill_delay_s",
    "ratings.stepper_torque_reserve",
    "motor.rotor_resistance_ohm",
    "motor.magnetizing_inductance_h",
    "motor.stator_leakage_inductance_h",
    "motor.rotor_leakage_inductance_h",
    "motor.rated_voltage_v",
    "motor.rated_frequency_hz",
    "drive.induction_control",
    "drive.vf_boost_v",
    "drive.vf_slip_compensation",
    // The positioning accuracy test (`accuracy::study`): its two effects, the axes they act on, and its ratings.
    "effects.thermal_growth",
    "effects.lead_error",
    "effects.scale_error",
    "accuracy.scale_error_m",
    "accuracy.scale_error_length_m",
    "accuracy.scale_interpolation_error_m",
    "accuracy",
    "accuracy.axes",
    "accuracy.screw_expansion_per_k",
    "accuracy.belt_expansion_per_k",
    "ratings.max_positioning_error_m",
    "ratings.max_repeatability_m",
    "ratings.max_positioning_error_rad",
    "ratings.max_repeatability_rad",
    // The installation conditions of a catalogue drive, which derate its currents (`catalog::drive_derating`).
    "ratings.drive_ambient_c",
    "ratings.drive_altitude_m",
    "ratings.drive_pulse_frequency_hz",
    // Fault injection (`inject`): the `[[fault]]` entries and how the controller treats them.
    "fault",
    "fault_options",
    "fault_options.controller_knows",
    // The laws of the fault kinds, which a config may set in place of the shipped ones (`inject::law`).
    "fault_law",
    "fault_law.guide_friction_at_full",
    "fault_law.seal_leak_added",
    "fault_law.oil_seal_leak_added",
    "fault_law.brake_torque_left_at_full",
    "fault_law.tooth_jump_factor_left_at_full",
    "fault_law.tooth_mesh_stiffness_left_at_full",
    "fault_law.tooth_shear_jump_factor_left",
    "fault_law.tooth_shear_teeth_in_mesh_left",
    "fault_law.commutation_ripple_added",
    "fault_law.cogging_up_at_full",
    "fault_law.rope_cut_stiffness_left",
    "fault_law.web_break_modulus_left",
    "fault_law.belt_stiffness_up_at_full",
    "fault_law.belt_damping_left_at_full",
    "fault_law.belt_pretension_up_at_full",
    "fault_law.gearbox_backlash_onset_rad",
    "fault_law.rack_backlash_onset_m",
    "fault_law.locking_play_onset_rad",
    "fault_law.spring_left_at_full",
    "fault_law.belt_cut_stiffness_left",
    "fault_law.belt_cut_pretension_left",
    "fault_law.seized_friction_at_full",
    "fault_law.screw_seized_friction_at_full",
    "fault_law.coupling_shear_stiffness_left",
    "fault_law.band_cut_stiffness_left",
    "fault_law.band_cut_pretension_left",
    "fault_law.worm_friction_left_at_full",
    "fault_law.magnet_loss_at_full",
    "fault_law.current_limit_at_full",
    "fault_law.encoder_offset_at_full_rad",
    "fault_law.dead_band_at_full",
    "fault_law.payload_mass_at_full",
    "fault_law.cog_shift_at_full",
    "fault_law.ambient_rise_at_full_k",
    "fault_law.process_force_at_full",
    "fault_law.encoder_noise_at_full_rad",
    "fault_law.encoder_eccentricity_at_full_rad",
    "fault_law.eccentric_load_at_full",
    "fault_law.load_encoder_offset_at_full",
    "fault_law.frame_loss_at_full",
    "fault_law.latency_cycles_at_full",
    "fault_law.friction_at_full",
    "fault_law.cooling_resistance_at_full",
    "fault_law.service_life_h",
    "fault_law.wear_exponent",
    "fault_law.belt_pretension_left_at_full",
    "fault_law.belt_stiffness_left_at_full",
    "fault_law.gearbox_backlash_at_full",
    "fault_law.gearbox_stiffness_left_at_full",
    "fault_law.gearbox_efficiency_left_at_full",
    "fault_law.screw_preload_left_at_full",
    "fault_law.screw_stiffness_left_at_full",
    "fault_law.screw_friction_at_full",
    "fault_law.structure_stiffness_left_at_full",
    "fault_law.cable_chain_drag_at_full",
    // The maintenance slider: every kind of wear at one severity.
    "maintenance.level",
    "maintenance.hours",
    "maintenance.life_hours",
    "maintenance.wear_exponent",
    "maintenance.start_s",
    "maintenance.ramp_s",
    "fault_law.mains_sag_at_full",
    "fault_law.capacitance_left_at_full",
    // Of the periodic and position-dependent disturbances (`disturb`) and the parameter faults beside them.
    "fault_law.bearing_balls",
    "fault_law.bearing_ball_diameter_m",
    "fault_law.bearing_pitch_diameter_m",
    "fault_law.bearing_ripple_at_full",
    "fault_law.gear_planets",
    "fault_law.gear_sun_teeth",
    "fault_law.screw_ball_diameter_m",
    "fault_law.broken_tooth_at_full",
    "fault_law.disturbance_bump_share",
    "fault_law.pitting_ripple_at_full",
    "fault_law.misalignment_at_full",
    "fault_law.flange_rub_at_full",
    "fault_law.brake_drag_at_full",
    "fault_law.disturbance_smoothing_rad_s",
    "fault_law.disturbance_smoothing_m_s",
    "fault_law.dent_friction_at_full",
    "fault_law.dent_width_m",
    "fault_law.dry_zone_friction_at_full",
    "fault_law.dry_zone_width_m",
    "fault_law.dirt_friction_at_full",
    "fault_law.dirt_width_m",
    "fault_law.rail_step_force_at_full",
    "fault_law.rail_step_width_m",
    "fault_law.snag_force_at_full",
    "fault_law.snag_width_m",
    "fault_law.cord_break_error_m",
    "fault_law.cord_break_width_m",
    "fault_law.belt_foreign_body_error_m",
    "fault_law.belt_foreign_body_width_m",
    "fault_law.rack_broken_tooth_error_m",
    "fault_law.rack_joint_error_m",
    "fault_law.rack_spot_width_m",
    "fault_law.rack_pitch_error_m",
    "fault_law.rack_pitch_error_period_m",
    "fault_law.screw_lead_error_m_m",
    "fault_law.wrong_ratio_factor",
    "fault_law.ambient_drop_at_full_k",
    "fault_law.belt_loop_per_travel",
    "fault_law.tensioner_stuck_strain",
    "fault_law.screw_preload_up_at_full",
    "fault_law.block_seized_friction_at_full",
    "fault_law.web_tension_left_at_full",
    "fault_law.supply_pressure_left_at_full",
    "fault_law.cushion_bleed_up_at_full",
    "fault_law.strand_stiffness_left_at_full",
    "fault_law.attraction_up_at_full",
    "fault_law.commutation_offset_at_full_rad",
    "fault_law.phase_lost_at_full",
    "fault_law.loop_gain_left_at_full",
    "fault_law.winding_resistance_up_at_full",
    "fault_law.resolver_mismatch_at_full_rad",
    "fault_law.encoder_step_at_full_rad",
    // What comes loose and slips or rattles (`inject::LOOSE_KINDS`).
    "fault_law.clamp_torque_share_at_full",
    "fault_law.teeth_torque_share_at_full",
    "fault_law.pulley_play_at_full_rad",
    "fault_law.nut_play_at_full_m",
    "fault_law.bearing_play_at_full_m",
    "fault_law.belt_clamp_share_at_full",
    "fault_law.web_friction_at_full",
    "fault_law.pin_clearance_at_full_m",
    // Structural failures.
    "fault_law.link_bend_angle_at_full_rad",
    "fault_law.crack_stiffness_left_at_full",
    "fault_law.crack_fracture_stress_at_full_pa",
    "fault_law.link_break_at",
    "fault_law.rod_axial_stiffness_n_m",
    "fault_law.rod_axial_damping_n_s_m",
    "fault_law.cable_anchor_shift_at_full_m",
    "fault_law.drum_radius_added_at_full",
    "fault_law.flange_side_friction_at_full",
    "fault_law.tracking_touch_travel_m",
    "fault_law.tracking_jam_at_full",
    "fault_law.tooth_mesh_ripple_at_full",
    "fault_law.idler_runout_at_full_m",
    "fault_law.bald_spot_torque_share_at_full",
    "fault_law.bald_spot_width_m",
    "fault_law.clamp_plate_play_at_full_m",
    "fault_law.belt_side_load_at_full",
    "fault_law.web_width_carrying_at_full",
    "fault_law.roll_eccentricity_at_full_m",
    "fault_law.ratcheting_torque_share_at_full",
    "fault_law.ratcheting_torque_riding",
    "fault_law.screw_bow_at_full_m",
    "fault_law.screw_whirl_damping",
    "fault_law.guide_play_at_full_m",
    "fault_law.rail_bow_at_full_m",
    "fault_law.rail_stiffness_left_at_full",
    "fault_law.chips_drag_at_full",
    "fault_law.chips_width_m",
    "fault_law.attraction_left_at_full",
    "fault_law.turns_shorted_at_full",
    "fault_law.rotor_bar_resistance_at_full",
    "fault_law.brake_late_at_full_s",
    "fault_law.drive_sink_resistance_added",
    "fault_law.drive_sink_share",
    "fault_law.drive_sink_derating_band",
    "fault_law.drive_sink_time_constant_s",
    "fault_law.transistor_open_at_full",
    "fault_law.loop_gain_up_at_full",
    "fault_law.current_gain_left_at_full",
    "fault_law.current_gain_up_at_full",
    "fault_law.gate_glitch_at_full_s",
    "fault_law.overload_room_left_at_full",
    "fault_law.mains_high_at_full",
    "fault_law.mains_frequency_hz",
    "fault_law.resistor_cooling_left_at_full",
    "fault_law.resistor_size_left_at_full",
    "fault_law.current_offset_at_full",
    "fault_law.current_sensor_gain_at_full",
    "fault_law.temperature_sensor_off_at_full_k",
    "fault_law.scale_dirt_lost_at_full",
    "fault_law.scale_dirt_width",
    "fault_law.reference_switch_moved_at_full_m",
    "fault_law.reference_switch_moved_at_full_rad",
    "fault_law.limit_switch_moved_at_full_m",
    "fault_law.limit_switch_moved_at_full_rad",
    "fault_law.plc_slow_cycles_at_full",
    "fault_law.clock_drift_at_full",
    "fault_law.dancer_sensor_offset_at_full_m",
    "fault_law.link_filled_mass_at_full",
    "fault_law.dent_stiffness_left_at_full",
    "fault_law.bearing_tilt_at_full_rad",
    "fault_law.link_yield_moment_at_full_nm",
    "fault_law.link_yield_damping_nm_s_rad",
    "fault_law.link_bolt_play_at_full_rad",
    "fault_law.stop_moved_at_full_m",
    "fault_law.stop_moved_at_full_rad",
    "fault_law.stop_left_at_full",
    "fault_law.arm_length_error_at_full_m",
    "fault_law.hook_snag_stiffness_at_full_n_m",
    "fault_law.crank_pin_clearance_at_full_m",
    "fault_law.crank_pin_stiffness_n_m",
    "fault_law.crank_pin_damping_ratio",
    "fault_law.cam_wear_at_full_m",
    "fault_law.part_lost_at_m",
    "fault_law.tool_play_at_full_m",
    "fault_law.telescope_play_at_full_rad",
    "fault_law.cardan_play_at_full_rad",
    "fault_law.pad_friction_left_at_full",
    "fault_law.gripper_force_left_at_full",
    "fault_law.jaw_friction_left_at_full",
    "fault_law.vacuum_left_at_full",
    "fault_law.cup_leak_at_full",
    "fault_law.dancer_pressure_left_at_full",
    "fault_law.core_stiffness_nm_rad",
    "fault_law.core_grip_share_sound",
    "fault_law.core_grip_share_at_full",
    "fault_law.rod_bow_at_full_m",
    "fault_law.rod_bending_stiffness_nm2",
    "fault_law.rod_length_error_at_full_m",
    "fault_law.joint_grip_at_full_nm",
    "fault_law.socket_play_at_full_m",
    "fault_law.worn_socket_hold_at_full_n",
    "fault_law.rod_springs_hold_at_full_n",
    "fault_law.socket_depth_m",
    "fault_law.cable_paid_out_at_full_m",
    "fault_law.cable_creep_at_full",
    "fault_law.cable_stretched_stiffness_left_at_full",
    "fault_law.cable_strength_left_at_full",
    "fault_law.cable_snag_grip_at_full_n",
    "fault_law.wheel_grip_share_at_full",
    "fault_law.stop_range_left_at_full",
    "fault_law.crossbeam_stiffness_left_at_full",
    "fault_law.hose_stiffness_at_full_nm_rad",
    "fault_law.hose_snag_stiffness_at_full_nm_rad",
    "fault_law.level_error_at_full_rad",
    "fault_law.frame_warmed_at_full_k",
    "fault_law.frame_expansion_1_k",
    "fault_law.frame_half_width_m",
    "fault_law.frame_height_m",
    "fault_law.floor_speed_at_full_m_s",
    "fault_law.floor_vibration_hz",
];

pub(super) fn at_most(check: &'static str, motor: Option<usize>, value: f64, limit: f64) -> Verdict {
    Verdict { check, motor, value, limit, ok: value <= limit }
}

/// Whether the config's motor is a stepper on a closed-loop drive (`drive.stepper_control`).
pub(crate) fn closed_loop_stepper(cfg: &Config) -> bool {
    crate::catalog::motor_kind(cfg) == "stepper" && crate::stepper::closed_loop(cfg) == Ok(true)
}

pub(super) fn at_least(check: &'static str, motor: Option<usize>, value: f64, limit: f64) -> Verdict {
    Verdict { check, motor, value, limit, ok: value >= limit }
}

/// What a motor's holding brake may be asked to hold, N m: the lowest torque it is sure to have (the low bound of
/// `motor.brake_torque_nm`, else `safety.brake_torque_low_share` of it) over the reserve `safety.brake_reserve`. `None`
/// for a motor without a brake, and without effects.holding_brake.
pub(crate) fn brake_limit(cfg: &Config, id: &str) -> Result<Option<f64>, ConfigError> {
    let own = crate::catalog::motor_config(cfg, id)?;
    let torque = own.f64("motor.brake_torque_nm").unwrap_or(0.0);
    if torque <= 0.0 || !cfg.bool("effects.holding_brake").unwrap_or(false) {
        return Ok(None);
    }
    // The shared brake's bounds are not those of a motor with a brake of its own.
    let path = Some(format!("motor.{id}.brake_torque_nm")).filter(|path| cfg.f64(path).is_ok());
    let bound = cfg.f64s(&format!("bounds.{}", path.as_deref().unwrap_or("motor.brake_torque_nm"))).ok();
    let low = bound.and_then(|b| b.first().copied()).filter(|low| *low <= torque);
    let share = crate::practice::number(cfg, "safety.brake_torque_low_share", 0.0)?.min(1.0);
    Ok(Some(low.unwrap_or(share * torque) / crate::practice::positive(cfg, "safety.brake_reserve")?))
}

/// The checks whose value has to stay at or above its limit ("belt-least-tension": above); every other check's value has to
/// stay at or below it.
pub const AT_LEAST: [&str; 16] = [
    "belt-least-tension",
    "pulley-bearing-life",
    "gearbox-life",
    "gearbox-gearing-life",
    "motor-bearing-life",
    "guide-life",
    "belt-span-resonance",
    "screw-life",
    "screw-bearing-life",
    "strain-wave-life",
    "collision",
    "self-collision",
    "fits-space",
    "stand-first-mode",
    "press-margin",
    "stepper-torque-reserve",
];

/// Above 1 it fails (but "belt-least-tension" at exactly 1). A check of `AT_LEAST` at or below zero (a contact, "collision" at no
/// clearance; a belt section pushed, "belt-least-tension" with a negative tension) is infinitely far over: limit over value would
/// be negative there, and read as a margin above 100 %.
pub fn utilisation(v: &Verdict) -> f64 {
    // A distance has no share of a limit of nothing: it fits or it does not.
    if v.check == "fits-space" {
        return if v.ok { 0.0 } else { f64::INFINITY };
    }
    // A force or a stop not found, however short the way.
    if v.check == "press-travel" && !v.ok {
        return f64::INFINITY;
    }
    if AT_LEAST.contains(&v.check) && v.value <= 0.0 {
        return f64::INFINITY;
    }
    if AT_LEAST.contains(&v.check) { v.limit / v.value } else { v.value / v.limit }
}

/// Judges a cycle against the motor and drive data and the `[ratings]` of the config. A rating that the
/// config leaves out is not judged. Gearbox and pulley torques are those the machine reports at the gearbox
/// output (`MotorLoad::gearbox_torque`), so what the rotor's own inertia takes is not in them, and a load
/// that drives the gearbox back counts with what it puts on the output. On a machine that does not report
/// them, these three checks are not made.
///
/// "motor-peak" judges the torque the velocity loop asks for before the torque limit (`Drive::torque_demand`),
/// so a cycle that sits on the limit fails it.
///
/// "gearbox-thermal" and "guide-thermal" judge, with effects.part_heating (or thermal_feedback, which warms the parts
/// too), the hottest gearbox and guide where they settle on the cycle (`CycleLoad::part_rises`) against
/// `thermal.<kind>_max_rise_k`. Without either they are not judged.
///
/// "gearbox-continuous" judges the cubic mean of that torque against the gearbox's rated torque, as gearbox
/// makers do; it used to judge the RMS torque, which is for motors and their heat.
/// "belt-least-tension" also fails when any belt section spent time without tension.
/// With `effects.dc_link` the braking checks judge the simulated DC link: what the capacitors held at the
/// highest voltage, the mean and peak power the resistor burned, and the highest voltage against the trip
/// level. Without it they are estimated from the energy the motor fed back, as before.
///
/// "line-module-continuous" and "line-module-peak" judge, with effects.regenerative_supply (and the DC link), the line
/// module's mean and highest power either way against `ratings.line_module_rated_power_w` and `_max_power_w`.
///
/// "pulley-bearing-life", "gearbox-life", "gearbox-gearing-life", "motor-bearing-life" and "guide-life" judge
/// `pulley_bearing_life_h`, `gearbox_life_h`, `gearbox_gearing_life_h`, `motor_bearing_life_h` and `guide_life_h` against
/// `ratings.required_life_h` (they pass at or above it); "belt-tooth-load" judges `belt_tooth_utilisation` against 1.
///
/// The checks of `strength::CHECKS` judge the parts of `[strength]` and the stand's buckling, each by the part that uses the
/// most of what it bears, against 1.
///
/// "singularity" judges the highest condition number of the kinematics' Jacobian in the cycle
/// (`CycleLoad::condition_peak`, where the machine reports it) against `ratings.max_condition_number`: near a singularity
/// the motors' torques and speeds for a tool force or speed grow without bound, and a tool force or speed for the motors'
/// shrinks.
///
/// "fits-space" judges, with `[space]`, the least distance from the machine to the walls of the room it is given
/// (`CycleLoad::space_margin`; less than a millimetre through one counts as touching it) against 0; "supply-power" the mean power the cycle takes from the supply
/// (`supply_energy`) against `ratings.max_mean_power_w`.
///
/// "press-force" judges how far the force on the workpiece is from the one asked for where a segment's `press` ends
/// (`CycleLoad::pressed`) against `force_control.tolerance_n`, "press-overshoot" the share it went over it on the way,
/// "press-travel" how far the setpoint had to go for the force, or the tool to its stop, against the most it may; it fails
/// where neither was found. "press-margin" is the force loop's phase margin (`Controller::press_margin`).
///
/// "belt-tooth-jump" judges, with effects.belt_tooth_jump, the jumps of the belt's teeth during the cycle against 0;
/// "belt-span-resonance", with effects.belt_span_vibration, how close a span's first sideways mode came to an
/// excitation at steady speed (`CycleLoad::belt_span_detuning`) against `ratings.belt_span_resonance_band` (it passes
/// at or above it).
///
/// "collision" judges, where the config has obstacles, the least clearance of the run to them (`CycleLoad::clearance`)
/// against `profile.min_clearance_m`: it passes at or above it, never at a contact. Without obstacles it is not judged,
/// as a rating left out is not, so it cannot fail there. "self-collision" judges the least clearance between the
/// machine's own parts that are not joined at its start pose (`CycleLoad::own_clearance`) against the same limit, as
/// "collision" does; where the machine has no such two parts it is not judged.
pub fn verdicts(cfg: &Config, load: &CycleLoad) -> Result<Vec<Verdict>, ConfigError> {
    let cfg = &crate::catalog::parts_applied(cfg)?;
    // A rating that is no number (NaN) would otherwise count as left out, and not be judged.
    // The belt's tooth load table is two arrays; `belt_tooth_utilisation` checks them.
    // A table there is a motor's own ratings (`catalog::motor_config`), checked with that motor.
    for (name, value) in cfg.get("ratings").ok().and_then(|ratings| ratings.as_table()).into_iter().flatten() {
        if !value.is_array() && !value.is_table() {
            cfg.f64(&format!("ratings.{name}"))?;
        }
    }
    let rating = |name: &str| cfg.f64(&format!("ratings.{name}")).ok();
    let simulated = cfg.bool("effects.dc_link")?;
    let mut out = Vec::new();
    // An S120 line-up brakes through one Braking Module for all its axes (`drive.braking_module`): their braking power
    // is judged together, after the axes. An S210 has a resistor of its own and is judged per axis.
    let line_up = cfg.get("drive.braking_module").is_ok() && cfg.bool("drive.braking_module")?;
    let mut line_up_brakes = false;
    let mut regenerated_excess = 0.0;
    let shared = cfg;
    for (k, m) in load.motors.iter().enumerate() {
        // Each motor against its own motor, drive and ratings.
        let cfg = &crate::catalog::motor_config(shared, &m.id)?;
        let rating = |name: &str| cfg.f64(&format!("ratings.{name}")).ok();
        let (bus, rated_rise) = (cfg.positive("drive.bus_voltage_v")?, cfg.positive("motor.rated_temperature_rise_k")?);
        // Peak torque against the torque-speed curve, and the settled winding temperature against the rated rise.
        out.push(at_most("motor-peak", Some(k), m.utilisation, 1.0));
        out.push(at_most("motor-thermal", Some(k), m.winding_rise, rated_rise));
        // An open-loop stepper's load angle against its pull-out angle, pi / 2 electrical: beyond it the rotor falls out of
        // step. A closed-loop one keeps its field on the rotor and cannot: it is judged by what its torque-speed curve has
        // left where the cycle asks most of it.
        if let Some(angle) = m.load_angle {
            out.push(at_most("stepper-synchronism", Some(k), angle, std::f64::consts::FRAC_PI_2));
        }
        if let (true, Some(limit)) = (closed_loop_stepper(cfg), rating("stepper_torque_reserve")) {
            out.push(at_least("stepper-torque-reserve", Some(k), 1.0 - m.utilisation, limit));
        }
        // Siemens' S1 check: the RMS torque at the mean speed against the S1 curve.
        if let Some(limit) = s1_limit(cfg, m)? {
            out.push(at_most("motor-s1", Some(k), m.rms_torque, limit));
        }
        // The peak speed against the motor's maximum speed, where the config gives it (a catalogue motor does).
        if cfg.get("drive.max_speed_rad_s").is_ok() {
            out.push(at_most("motor-speed", Some(k), m.peak_speed, cfg.positive("drive.max_speed_rad_s")?));
        }
        // The drive's output current: the cycle's RMS against its rated current (a cycle of seconds against a power
        // unit that warms in seconds to minutes), its peak against the maximum current.
        if let Some(limit) = rating("drive_rated_current_a") {
            out.push(at_most("drive-current", Some(k), m.rms_current, limit));
        }
        if let Some(limit) = rating("drive_max_current_a") {
            out.push(at_most("drive-peak-current", Some(k), m.peak_current, limit));
        }
        // effects.drive_overload: the thermal image's peak, the cycle repeated, against the level at which the drive
        // lowers its current to the base load current.
        if let Some(o) = crate::drive::Overload::from_config(cfg)? {
            out.push(at_most("drive-overload", Some(k), m.drive_overload, o.trip));
        }
        if let (Some((peak, _)), Some(limit)) = (m.gearbox_torque, rating("pulley_max_torque_nm")) {
            out.push(at_most("pulley-torque", Some(k), peak, limit));
        }
        // The radial load on this motor's shaft against its own gearbox's rating (a smaller Z gearbox has its own).
        if let (Some(peak), Some(limit)) = (m.radial_load_peak, rating("shaft_max_radial_load_n")) {
            out.push(at_most("gearbox-radial-load", Some(k), peak, limit));
        }
        if let (Some((_, cubic_mean)), Some(limit)) = (m.gearbox_torque, rating("gearbox_rated_torque_nm")) {
            out.push(at_most("gearbox-continuous", Some(k), cubic_mean, limit));
        }
        if let Some(limit) = rating("gearbox_max_input_speed_rpm") {
            out.push(at_most("gearbox-input-speed", Some(k), m.peak_speed * 30.0 / std::f64::consts::PI, limit));
        }
        // The cycle's heat-equivalent input speed over the pass with its dwells against the gearbox's thermal rating n1N
        // (the makers' mean input speed at the rated torque and 20 °C, docs/catalogue.md); never below the time mean of
        // |n1| the makers average, so stricter than they are.
        if let Some(limit) = rating("gearbox_rated_input_speed_rpm") {
            out.push(at_most("gearbox-thermal-speed", Some(k), m.heat_speed * 30.0 / std::f64::consts::PI, limit));
        }
        if let (Some((peak, _)), Some(limit)) = (m.gearbox_torque, rating("gearbox_max_torque_nm")) {
            out.push(at_most("gearbox-peak", Some(k), peak, limit));
        }
        // Lives against the required life, and the belt's teeth against their speed-dependent rating.
        if reliability_factor(cfg).is_none() {
            return Err(ConfigError::Invalid("ratings.bearing_reliability_percent".into()));
        }
        lubrication(cfg)?;
        if let Some(required) = rating("required_life_h") {
            if let Some(life) = pulley_bearing_life_h(cfg, m) {
                out.push(at_least("pulley-bearing-life", Some(k), life, required));
            }
            if let Some(life) = gearbox_life_h(cfg, m) {
                out.push(at_least("gearbox-life", Some(k), life, required));
            }
            if let Some(life) = gearbox_gearing_life_h(cfg, m) {
                out.push(at_least("gearbox-gearing-life", Some(k), life, required));
            }
            if let Some(life) = motor_bearing_life_h(cfg, m) {
                out.push(at_least("motor-bearing-life", Some(k), life, required));
            }
        }
        if let Some(utilisation) = belt_tooth_utilisation(cfg, m)? {
            out.push(at_most("belt-tooth-load", Some(k), utilisation, 1.0));
        }
        // Braking: what the DC link capacitors take between the bus voltage and the threshold. If one
        // braking gives back more, the braking resistor has to take the mean and the peak power.
        if let (Some(capacitance), Some(room)) = (rating("dc_link_capacitance_uf"), dc_link_room(cfg)?) {
            // A threshold at or below the bus is a rating for another bus, not a DC link without room.
            if room <= 0.0 {
                return Err(ConfigError::Invalid("ratings.braking_threshold_v".into()));
            }
            let (continuous, peak) = (rating("braking_resistor_continuous_w"), rating("braking_resistor_peak_w"));
            // (energy in the capacitors above the bus level, whether the resistor is needed, its mean and peak power)
            let (stored, resistor, mean_power, peak_power) = if simulated {
                let stored = 0.5 * capacitance * 1e-6 * (m.peak_dc_link_voltage.powi(2) - bus * bus);
                (stored, m.resistor_energy > 0.0, m.resistor_energy / load.duration, m.peak_resistor_power)
            } else {
                // The capacitors take the braking up to their room; only what is above it goes to the resistor.
                // The run's own account where it kept one for this room, else the stretches of a load built by hand.
                let (excess, fill) = match &m.dc_link_account {
                    Some(account) if account.room == room => account.finish(),
                    // The run was kept for another link than this config's: no figure, not an empty one.
                    Some(_) => (f64::NAN, f64::NAN),
                    None => resistor_excess(&m.regeneration_events, room),
                };
                // Of the whole span measured, the load's time is that of a pass.
                let excess = excess / load.passes();
                regenerated_excess += excess;
                (fill, fill > room, excess / load.duration, m.peak_regenerated_power)
            };
            // With a resistor to fall back on, a full DC link is no failure in itself.
            out.push(Verdict {
                check: "dc-link-energy",
                motor: Some(k),
                value: stored,
                limit: room,
                ok: !stored.is_nan() && (!resistor || continuous.is_some()),
            });
            line_up_brakes |= resistor;
            if resistor && !line_up {
                if let Some(limit) = continuous {
                    out.push(at_most("braking-resistor-continuous", Some(k), mean_power, limit));
                }
                if let Some(limit) = peak {
                    out.push(at_most("braking-resistor-peak", Some(k), peak_power, limit));
                }
            }
        }
        // The simulated resistor never takes more than its peak power; what it cannot take shows here.
        if let (true, Some(limit)) = (simulated, rating("dc_link_overvoltage_v")) {
            out.push(at_most("dc-link-overvoltage", Some(k), m.peak_dc_link_voltage, limit));
        }
        // The line module of a regenerative supply, through which the drive draws and feeds back: its mean power
        // either way against its rated power, its highest against its maximum power.
        if simulated && cfg.bool("effects.regenerative_supply")? {
            if let Some(limit) = rating("line_module_rated_power_w") {
                out.push(at_most("line-module-continuous", Some(k), m.line_module_energy / load.duration, limit));
            }
            if let Some(limit) = rating("line_module_max_power_w") {
                out.push(at_most("line-module-peak", Some(k), m.peak_line_module_power, limit));
            }
        }
    }
    // The line-up's mean braking power is the sum of the axes' means; its peak the peak of their sum at each step.
    if line_up && line_up_brakes {
        let shared = simulated && cfg.bool("effects.shared_dc_link")?;
        let energy: f64 = match (simulated, shared) {
            (true, true) => load.motors.first().map_or(0.0, |m| m.resistor_energy),
            (true, false) => load.motors.iter().map(|m| m.resistor_energy).sum(),
            (false, _) => regenerated_excess,
        };
        if let Some(limit) = rating("braking_resistor_continuous_w") {
            out.push(at_most("braking-resistor-continuous", None, energy / load.duration, limit));
        }
        if let Some(limit) = rating("braking_resistor_peak_w") {
            out.push(at_most("braking-resistor-peak", None, load.braking_power_peak, limit));
        }
    }
    // Not where the machine has no axis of the kind, nor where the pass never dwelt: a row would pass on an error
    // nobody measured.
    if let (Some(limit), false, false) = (rating("settling_tolerance_m"), load.unmeasured[0], load.undwelt) {
        out.push(at_most("settling", None, load.dwell_error_peak, limit));
    }
    // The turn's (an arm's orientation, a turning tool or table), on its own: no metres and radians added.
    if let (Some(limit), false, false) = (rating("settling_tolerance_rad"), load.unmeasured[1], load.undwelt) {
        out.push(at_most("settling-angle", None, load.dwell_angle_error_peak, limit));
    }
    // The tool's error while it moves, from where its setpoint was at the same moment, where the config asks a limit
    // for it: the drives' following error window (p2546) trips a drive at its motor, this judges the tool. Not where
    // the setpoint never moved.
    if let (Some(limit), false, false) = (rating("tracking_tolerance_m"), load.unmeasured[0], load.unmoved) {
        out.push(at_most("tracking", None, load.tracking_error_peak, limit));
    }
    if let (Some(limit), false, false) = (rating("tracking_tolerance_rad"), load.unmeasured[1], load.unmoved) {
        out.push(at_most("tracking-angle", None, load.tracking_angle_error_peak, limit));
    }
    // A vacuum gripper (effects.gripper_time): the most the held part asked of the cup against its hold over the
    // safety factor (`gripper`).
    let handling = crate::gripper::Handling::from_config(cfg)?;
    if handling.judges() {
        let mut most = [0.0f64; 3];
        for held in &load.held_accelerations {
            for (most, asked) in most.iter_mut().zip(handling.asks(held)) {
                *most = most.max(asked.unwrap_or(0.0));
            }
        }
        let stands = handling.product.is_some_and(|p| p.stands.is_some());
        // Not where the run never held the part: a row would pass on one nobody moved (`marks::not_judged` names it).
        let held = !load.held_accelerations.is_empty();
        if let (Some((hold, ..)), Some(factor), false, true) =
            (handling.cup, rating("gripper_safety_factor"), stands, held)
        {
            out.push(at_most("gripper-hold", None, most[0], hold / factor));
        }
        if stands && held {
            let limit = 1.0 / rating("product_safety_factor").unwrap_or(1.0);
            out.push(at_most("product-tip", None, most[1], limit));
            out.push(at_most("product-slip", None, most[2], limit));
        }
    }
    if let (Some(wave), Some(liquid)) = (load.liquid_wave, crate::liquid::Liquid::from_config(cfg)?) {
        out.push(at_most("liquid-spill", None, wave, liquid.limit()));
    }
    if let Some([force, moment]) = load.tool_coupling {
        for (check, value, key) in [
            ("tool-coupling-force", force, "tool_changer.max_force_n"),
            ("tool-coupling-moment", moment, "tool_changer.max_moment_nm"),
        ] {
            if cfg.get(key).is_ok() {
                out.push(at_most(check, None, value, cfg.positive(key)?));
            }
        }
    }
    if let Some([slip, placed]) = load.grip {
        for (check, value, key) in
            [("part-slip", slip, "part_slip_tolerance_m"), ("part-placed", placed, "part_place_tolerance_m")]
        {
            if let Some(limit) = rating(key) {
                out.push(at_most(check, None, value, limit));
            }
        }
    }
    // Each motor's brake against what it holds when a balancer fails; one without a brake holds nothing.
    for (k, &torque) in load.held_alone.iter().enumerate().filter(|(_, t)| **t > 1e-9) {
        let id = load.motors.get(k).map_or("", |m| &m.id);
        let brake = crate::catalog::motor_config(shared, id)?.f64("motor.brake_torque_nm").unwrap_or(0.0);
        out.push(at_most("brake-holds-alone", Some(k), torque, brake));
    }
    // And against what gravity asks of it at rest, with the reserve a brake needs. What gravity does not pull has no row.
    for (k, &torque) in load.held.iter().enumerate() {
        let id = load.motors.get(k).map_or("", |m| &m.id);
        if let Some(limit) = brake_limit(shared, id)?.filter(|limit| torque > 1e-3 * limit) {
            out.push(at_most("brake-reserve", Some(k), torque, limit));
        }
    }
    // What a shaft attachment wears and is damaged over the required life, as fast as on this pass. Of several on one
    // motor the one nearest its limit.
    if let Some(hours) = rating("required_life_h") {
        for (q, check) in ["attachment-wear", "attachment-damage"].into_iter().enumerate() {
            for k in 0..load.motors.len() {
                let of_motor = load.worn.iter().filter(|(motor, ..)| *motor == k);
                let judged = of_motor.filter_map(|(_, rate, limit)| Some((rate[q] * hours, limit[q]?)));
                if let Some((value, limit)) = judged.max_by(|a, b| (a.0 / a.1).total_cmp(&(b.0 / b.1))) {
                    out.push(at_most(check, Some(k), value, limit));
                }
            }
        }
    }
    // A shock absorber ahead of the end stops (`mech::Buffer`), for an axis that runs into one at its highest speed with
    // its drives pushing on: E = m v^2 / 2 + F s against the energy it takes per stroke, and the effective mass
    // 2 E / v^2 within what it is made for (the larger of its shares of the most, and the least's of it, at most 1).
    if let Some(stroke) = shared.f64("hard_stop.buffer_stroke_m").ok().filter(|_| !load.impacts.is_empty()) {
        let key = |name: &str| shared.positive(&format!("hard_stop.buffer_{name}"));
        let (energy, least, most) = (key("energy_j")?, key("mass_min_kg")?, key("mass_max_kg")?);
        let taken = |i: &[f64; 3]| 0.5 * i[0] * i[1] * i[1] + i[2] * stroke;
        let worst = load.impacts.iter().map(taken).fold(0.0, f64::max);
        let masses = load.impacts.iter().map(|i| 2.0 * taken(i) / (i[1] * i[1]));
        let share = masses.map(|m| (m / most).max(least / m)).fold(0.0, f64::max);
        out.push(at_most("buffer-energy", None, worst, energy));
        out.push(at_most("buffer-mass", None, share, 1.0));
    }
    // The machine on its stand against what the stand should sway at least at: a property of the two, not of the cycle.
    if let (Some(limit), Some(stand)) = (rating("stand_min_frequency_hz"), crate::stand::Stand::of(cfg, [0.0; 3])?) {
        out.push(at_least("stand-first-mode", None, stand.frequencies().first().copied().unwrap_or(0.0), limit));
    }
    if let Some((slackest, tightest)) = load.belt_tension {
        if let Some(limit) = rating("belt_max_tension_n") {
            out.push(Verdict { check: "belt-tension", motor: None, value: tightest, limit, ok: tightest <= limit });
        }
        if let Some(limit) = rating("belt_min_tension_n") {
            // The one check where the value has to stay above its limit. The tension is looked at once per
            // millisecond; the slack time also counts what falls between.
            let never_slack = load.belt_slack_time.is_none_or(|time| time <= 0.0);
            out.push(Verdict {
                check: "belt-least-tension",
                motor: None,
                value: slackest,
                limit,
                ok: slackest > limit && never_slack,
            });
        }
    }
    if let Some(jumps) = load.belt_tooth_jumps {
        out.push(at_most("belt-tooth-jump", None, jumps, 0.0));
    }
    if let (Some(detuning), Some(band)) = (load.belt_span_detuning, rating("belt_span_resonance_band")) {
        out.push(at_least("belt-span-resonance", None, detuning, band));
    }
    // The machine's own parts (`Machine::rating_checks`): a peak at most its limit, a life (an L10) times the life
    // factor a1 at least its required life.
    for (check, value) in &load.checks {
        let a1 = reliability_factor(cfg)
            .ok_or_else(|| ConfigError::Invalid("ratings.bearing_reliability_percent".into()))?;
        out.push(if check.life {
            at_least(check.check, check.motor, value * a1, check.limit)
        } else {
            at_most(check.check, check.motor, *value, check.limit)
        });
    }
    out.extend(crate::strength::worst(&load.strength).map(|j| at_most(j.check, None, j.value, 1.0)));
    // The least clearance to the obstacles against `profile.min_clearance_m`; a contact fails whatever the limit.
    if let Some(clearance) = load.clearance {
        let limit = cfg.non_negative("profile.min_clearance_m")?;
        out.push(Verdict {
            check: "collision",
            motor: None,
            value: clearance,
            limit,
            ok: clearance >= limit && clearance > 0.0,
        });
    }
    if let Some(clearance) = load.own_clearance {
        let limit = crate::collision::own_limit(cfg)?;
        out.push(Verdict {
            check: "self-collision",
            motor: None,
            value: clearance,
            limit,
            ok: clearance >= limit && clearance > 0.0,
        });
    }
    if let Some(margin) = load.space_margin {
        // What stands on the room's floor sinks into it by the tenths of a millimetre its bearings give: that is no wall
        // hit. [estimate] a millimetre is.
        let margin = if margin > -1e-3 { margin.max(0.0) } else { margin };
        out.push(at_least("fits-space", None, margin, 0.0));
    }
    // The force control: the force at the end of the hold, the most it went over, how far it had to go for it (a stop
    // that was not met fails whatever the way), and how far the loop is from swinging.
    let presses = || load.pressed.iter().filter_map(|p| Some((p, p.force?)));
    if let Some(off) = presses().map(|(p, force)| (p.end - force).abs()).reduce(f64::max) {
        out.push(at_most("press-force", None, off, cfg.positive("force_control.tolerance_n")?));
    }
    if let (Some(over), Some(limit)) =
        (presses().map(|(p, force)| p.peak / force - 1.0).reduce(f64::max), rating("press_max_overshoot"))
    {
        out.push(at_most("press-overshoot", None, over.max(0.0), limit));
    }
    let share = |p: &crate::press::Pressed| p.travel / p.max_travel + f64::from(u8::from(!p.found));
    if let Some(p) = load.pressed.iter().max_by(|a, b| share(a).total_cmp(&share(b))) {
        let ok = p.found && p.travel <= p.max_travel;
        out.push(Verdict { check: "press-travel", motor: None, value: p.travel, limit: p.max_travel, ok });
    }
    if let (Some(margin), Some(limit)) = (load.press_margin, rating("press_min_phase_margin_deg")) {
        out.push(at_least("press-margin", None, margin, limit));
    }
    if let Some(limit) = rating("max_mean_power_w") {
        out.push(at_most("supply-power", None, supply_energy(cfg, load) / load.duration, limit));
    }
    if let (Some(value), Some(limit)) = (load.condition_peak, rating("max_condition_number")) {
        out.push(at_most("singularity", None, value, limit));
    }
    // Once for the machine only where no motor's shaft reports its own (judged per motor above); before 14 November 2026
    // always so, the highest of all shafts against the shared rating.
    let per_motor = load.motors.iter().any(|m| m.radial_load_peak.is_some());
    if let (Some(value), Some(limit), false) = (load.radial_load_peak, rating("shaft_max_radial_load_n"), per_motor) {
        out.push(at_most("gearbox-radial-load", None, value, limit));
    }
    if let (Some((peak, _)), Some(limit)) = (load.guide_load, rating("guide_max_load_n")) {
        out.push(at_most("guide-load", None, peak, limit));
    }
    if let (Some(life), Some(required)) = (guide_life_h(cfg, load), rating("required_life_h")) {
        out.push(at_least("guide-life", None, life, required));
    }
    // The hottest part of each kind where it settles (`CycleLoad::part_rises`), against its rated rise; only where
    // the parts warm, as a rating left out is not judged either.
    if crate::sim::heats(cfg)? {
        for (kind, check) in [("gearbox", "gearbox-thermal"), ("guide", "guide-thermal")] {
            let hottest =
                load.part_rises.iter().filter(|(part, _)| part.kind == kind).map(|(_, rise)| *rise).reduce(f64::max);
            if let Some(rise) = hottest {
                out.push(at_most(check, None, rise, cfg.positive(&format!("thermal.{kind}_max_rise_k"))?));
            }
        }
    }
    // How the measured pass was started (effects.thermal_warm_start): the most a rise it started at lies from the one it
    // settles at, against the warm start's tolerance. No row: from cold, or a change without a value (a run that stopped,
    // a winding that does not settle), whose cause fails a verdict of its own (the trip's, the crash's, motor-thermal).
    if let Some(warm) = load.warm_start.filter(|w| w.change.is_finite()) {
        out.push(at_most("thermal-warm-start", None, warm.change, WARM_START_TOLERANCE_K));
        // Where it did not converge: whether two passes started at the same rises settle alike (`WarmStart::repeat`).
        if let Some(apart) = warm.repeat {
            out.push(at_most("thermal-cycle-repeat", None, apart, WARM_START_TOLERANCE_K));
        }
    }
    // A pick from the conveyor: the tool on the part along the belt while the gripper closes, and no part left unpicked.
    if let Some(c) = load.conveyor {
        out.push(at_most("pick-tracking", None, c.tracking_peak, cfg.positive("conveyor.tracking_tolerance_m")?));
        out.push(at_most("parts-missed", None, c.missed_per_minute, 0.0));
    }
    // A drive's monitoring tripped (effects.drive_monitoring) and no other row says it failed: the run ends at the trip, so
    // its figures are no judgement of the cycle. An overvoltage trip fails "dc-link-overvoltage" and needs no row of its own.
    if load.tripped && !out.iter().any(|v| v.check == "dc-link-overvoltage" && !v.ok) {
        out.push(at_most("drive-trip", None, 1.0, 0.0));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The six-axis arm has no axis in m: its "settling" row read 0 against 5 mm, ok, on an error nobody measured.
    #[test]
    fn settling_and_tracking_are_not_judged_without_an_axis_of_their_kind() {
        use super::{CycleLoad, verdicts};
        let cfg = sim_core::Config::parse(
            "format_version = 1\n[effects]\ndc_link = false\npart_heating = false\nthermal_feedback = false\n\
             [ratings]\nsettling_tolerance_m = 1e-3\nsettling_tolerance_rad = 1e-3\ntracking_tolerance_m = 1e-3\n\
             tracking_tolerance_rad = 1e-3\n",
        )
        .unwrap();
        let judged = |unmeasured: [bool; 2]| -> Vec<&'static str> {
            let load = CycleLoad { unmeasured, ..CycleLoad::default() };
            let rows = verdicts(&cfg, &load).unwrap();
            ["settling", "settling-angle", "tracking", "tracking-angle"]
                .into_iter()
                .filter(|c| rows.iter().any(|v| v.check == *c))
                .collect()
        };
        assert_eq!(judged([false, false]), ["settling", "settling-angle", "tracking", "tracking-angle"]);
        assert_eq!(judged([true, false]), ["settling-angle", "tracking-angle"]);
        assert_eq!(judged([false, true]), ["settling", "tracking"]);
    }

    /// A cycle on a conveyor dwells nowhere the analysis looks (its grips follow the belt): its "settling" row read 0
    /// against 0.1 mm, ok, on an error nobody measured. A pass that never dwelt has no settling row, one in which the
    /// setpoint never moved no tracking row (`marks::not_judged` names them).
    #[test]
    fn settling_and_tracking_are_not_judged_without_a_dwell_or_a_move() {
        use super::{CycleLoad, verdicts};
        let cfg = sim_core::Config::parse(
            "format_version = 1\n[effects]\ndc_link = false\npart_heating = false\nthermal_feedback = false\n\
             [ratings]\nsettling_tolerance_m = 1e-3\nsettling_tolerance_rad = 1e-3\ntracking_tolerance_m = 1e-3\n\
             tracking_tolerance_rad = 1e-3\n",
        )
        .unwrap();
        let judged = |undwelt: bool, unmoved: bool| -> Vec<&'static str> {
            let load = CycleLoad { undwelt, unmoved, ..CycleLoad::default() };
            let rows = verdicts(&cfg, &load).unwrap();
            ["settling", "settling-angle", "tracking", "tracking-angle"]
                .into_iter()
                .filter(|c| rows.iter().any(|v| v.check == *c))
                .collect()
        };
        assert_eq!(judged(false, false), ["settling", "settling-angle", "tracking", "tracking-angle"]);
        assert_eq!(judged(true, false), ["tracking", "tracking-angle"]);
        assert_eq!(judged(false, true), ["settling", "settling-angle"]);
    }

    /// A value or limit of NaN or infinity is named, whether the row passes or not; finite ones are not.
    #[test]
    fn a_verdict_that_is_not_finite_is_found() {
        let row = |value: f64, limit: f64| Verdict { check: "motor-thermal", motor: None, value, limit, ok: false };
        assert!(!any_not_finite(&[row(435.1, 1.0), row(0.0, 2.0)]));
        assert!(any_not_finite(&[row(1.0, 2.0), row(f64::INFINITY, 2.0)]));
        assert!(any_not_finite(&[row(f64::NAN, 2.0)]));
        assert!(any_not_finite(&[row(1.0, f64::NAN)]));
        // A life of infinity passes, in every life check; a NaN life, or an infinite value of another check, does not.
        let life = |check, value: f64| Verdict { check, motor: None, value, limit: 20000.0, ok: value >= 20000.0 };
        for check in AT_LEAST.iter().filter(|c| c.ends_with("-life")) {
            assert!(!any_not_finite(&[life(check, f64::INFINITY)]), "{check}");
            assert!(any_not_finite(&[life(check, f64::NAN)]), "{check}");
        }
        assert!(any_not_finite(&[Verdict { limit: f64::INFINITY, ..life("guide-life", f64::INFINITY) }]));
    }

    /// The tool's error while it moves is judged only where the config asks a limit for it, in m and in rad each on
    /// its own: no row without the keys, and with them a row each that passes up to its limit.
    #[test]
    fn tracking_is_judged_where_a_limit_is_set() {
        let load = CycleLoad { tracking_error_peak: 2e-4, tracking_angle_error_peak: 3e-3, ..CycleLoad::default() };
        let base = "format_version = 1\n[effects]\ndc_link = false\npart_heating = false\nthermal_feedback = false\n";
        let checks = |text: &str| -> Vec<(&'static str, bool)> {
            let cfg = Config::parse(text).unwrap();
            verdicts(&cfg, &load)
                .unwrap()
                .into_iter()
                .filter(|v| v.check.starts_with("tracking"))
                .map(|v| (v.check, v.ok))
                .collect()
        };
        assert!(checks(base).is_empty());
        let set = format!("{base}[ratings]\ntracking_tolerance_m = 1e-4\ntracking_tolerance_rad = 5e-3\n");
        assert_eq!(checks(&set), [("tracking", false), ("tracking-angle", true)]);
    }

    /// A check judged from below at or below zero is infinitely far over: a belt section pushed (belt-least-tension with a
    /// tension of -12 N against 0.5 N) would otherwise have limit over value -0.0417, and the report a margin of
    /// +104.2 % beside "not ok". Above zero it stays limit over value: 0.5 / 2 = 0.25.
    #[test]
    fn an_at_least_check_at_or_below_zero_is_infinitely_far_over() {
        let pushed = Verdict { check: "belt-least-tension", motor: None, value: -12.0, limit: 0.5, ok: false };
        assert_eq!(utilisation(&pushed), f64::INFINITY);
        assert_eq!(utilisation(&Verdict { value: 0.0, ..pushed.clone() }), f64::INFINITY);
        assert_eq!(utilisation(&Verdict { value: 2.0, ok: true, ..pushed }), 0.25);
    }
}
