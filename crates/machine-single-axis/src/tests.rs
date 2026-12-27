//! Machine-specific checks, and the component checks that the plan runs once on this machine:
//! friction levels, backlash, belt natural frequency.

use super::*;
use sim_components::Sim;
use sim_components::analysis::{
    analyse_cycle, bandwidth, closed_loop_response, frequency_sweep, log_spaced, step_response,
};
use sim_components::identify::{fit_rigid, resonance};
use sim_components::trace::Trace;
use sim_core::testkit::{DT, Noise, PulseRun};
use sim_core::{Rk4, advance};

fn machine(mut cfg: Config, edit: &[&str]) -> SingleAxis {
    for e in edit {
        cfg.set_text(e).unwrap();
    }
    SingleAxis::new(&cfg).unwrap()
}

fn rigid(edit: &[&str]) -> SingleAxis {
    let mut all = vec!["effects.belt_stretch = false"];
    all.extend(edit);
    machine(lossless_config(), &all)
}

/// Runs from `state` with a torque that may depend on time; `each` sees (t, state, torque).
fn simulate(
    m: &SingleAxis,
    state: &mut [f64],
    seconds: f64,
    torque: impl Fn(f64) -> f64,
    mut each: impl FnMut(f64, &[f64], f64),
) {
    let mut rk = Rk4::new(state.len());
    for step in 0..(seconds / DT).round() as usize {
        let t = step as f64 * DT;
        advance(m, &mut rk, state, &[torque(t)], DT, 4);
        each(t + DT, state, torque(t));
    }
}

fn signal(m: &SingleAxis, state: &[f64], torque: f64, id: &str) -> f64 {
    let mut values = Vec::new();
    m.signals(state, &[torque], &mut values);
    values[m.signal_infos().iter().position(|s| s.id == id).unwrap()]
}

#[test]
fn constant_torque_gives_force_over_effective_mass() {
    let m = rigid(&["effects.belt_mass = false"]);
    let mut state = vec![0.1, 0.0, 0.0, 0.0];
    let t_end = 0.25;
    simulate(&m, &mut state, t_end, |_| 0.2, |_, _, _| {});
    let a = (0.2 * 5.0 / 0.02) / (6.0 + (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02));
    assert!((state[0] - 0.1 - 0.5 * a * t_end * t_end).abs() < 1e-9, "x {}", state[0]);
    assert!((state[1] - a * t_end).abs() < 1e-9);
}

#[test]
fn inclined_axis_needs_holding_torque() {
    let expected = 6.0 * G * 0.02 / 5.0;
    let (mut state, mut hold) = (Vec::new(), [0.0]);
    rigid(&["geometry.incline_deg = 90.0"]).equilibrium(&[0.5], &mut state, &mut hold);
    assert!((hold[0] - expected).abs() < 1e-12);
    // The elastic model agrees to within the belt strain (see Belt::section).
    machine(lossless_config(), &["geometry.incline_deg = 90.0"]).equilibrium(&[0.5], &mut state, &mut hold);
    assert!((hold[0] - expected).abs() < 1e-3 * expected, "{}", hold[0]);
}

#[test]
fn belt_mass_adds_to_the_pulley_inertia() {
    let (with, without) = (rigid(&[]), rigid(&["effects.belt_mass = false"]));
    // 0.1 kg/m on 0.15 + 0.45 + 2.0 m of belt, all moving at carriage speed.
    assert!((with.m_total() - without.m_total() - 0.1 * 2.6).abs() < 1e-12);
}

/// Friction levels: breakaway force equals the stiction level.
#[test]
fn breakaway_force_equals_the_stiction_level() {
    // The carriage runs on beyond the stroke here, so the end stops are off.
    let m = rigid(&["effects.guide_friction = true", "effects.hard_stops = false"]);
    let mut state = vec![0.5, 0.0, 0.0, 0.0];
    // Push with a force that rises by 5 N/s and watch the friction force until the carriage slides.
    let force_to_torque = 0.02 / 5.0;
    let mut peak = 0f64;
    simulate(
        &m,
        &mut state,
        6.0,
        |t| 5.0 * t * force_to_torque,
        |_, s, torque| {
            if s[1] < m.friction.stribeck_v {
                peak = peak.max(signal(&m, s, torque, "axis.x.friction"));
            }
        },
    );
    assert!(state[1] > 0.1, "the carriage never broke away");
    assert!((peak - 20.0).abs() < 0.02 * 20.0, "breakaway at {peak} N, stiction level is 20 N");
}

/// Friction levels: steady sliding force equals Coulomb plus viscous.
#[test]
fn steady_sliding_force_is_coulomb_plus_viscous() {
    // The carriage runs on beyond the stroke here, so the end stops are off.
    let m = rigid(&["effects.guide_friction = true", "effects.hard_stops = false"]);
    for direction in [1.0, -1.0] {
        let mut state = vec![0.5, 0.0, 0.0, 0.0];
        let torque = direction * 30.0 * 0.02 / 5.0;
        simulate(&m, &mut state, 6.0, |_| torque, |_, _, _| {});
        // 30 N = 15 N Coulomb + 20 N s/m * v  =>  v = 0.75 m/s.
        assert!((state[1] - direction * 0.75).abs() < 1e-3 * 0.75, "v {}", state[1]);
        let friction = signal(&m, &state, torque, "axis.x.friction");
        assert!((friction - direction * (15.0 + 20.0 * 0.75)).abs() < 1e-3 * 30.0, "friction {friction}");
    }
}

#[test]
fn friction_grows_with_payload_when_load_dependent() {
    let edit = ["effects.guide_friction = true", "effects.load_dependent_friction = true"];
    let mut m = machine(ENTRY.config(), &edit);
    // Levels are given for the empty carriage: preload 200 N plus 4 kg; the payload adds 2 kg.
    let expected = (200.0 + 6.0 * G) / (200.0 + 4.0 * G);
    assert!((m.load_scale() - expected).abs() < 1e-12);
    m.set_payload_attached(false);
    assert_eq!(m.load_scale(), 1.0);
}

/// Backlash: lost motion on reversal equals the configured backlash.
#[test]
fn lost_motion_on_reversal_equals_the_backlash() {
    let m = machine(
        lossless_config(),
        &[
            "effects.guide_friction = true",
            "effects.motor_friction = true",
            "effects.belt_damping = true",
            "gearbox.damping_nm_s_rad = 0.5",
        ],
    );
    let (mut state, mut hold) = (Vec::new(), [0.0]);
    m.equilibrium(&[0.5], &mut state, &mut hold);
    // 0.04 N m at the motor is 10 N at the carriage: below stiction, so the load stays put.
    let twist = |torque: f64, state: &mut Vec<f64>| {
        simulate(&m, state, 1.5, |_| torque, |_, _, _| {});
        assert!(state[5].abs() < 1e-6, "motor still turning at {} rad/s", state[5]);
        state[2] / 5.0 - state[1]
    };
    let forward = twist(0.04, &mut state);
    let x_forward = state[0];
    let backward = twist(-0.04, &mut state);
    assert!((state[0] - x_forward).abs() < 1e-4, "the load moved by {}", state[0] - x_forward);
    // The gear also winds up elastically by torque / stiffness on each side.
    let lost = forward - backward - 2.0 * (0.04 * 5.0) / 1.0e4;
    assert!((lost - 8.7e-4).abs() < 0.01 * 8.7e-4, "lost motion {lost} rad, backlash 8.7e-4 rad");
}

/// The frequency at which the carriage swings against the pulley on the belt, at x = 0.5 m.
fn belt_frequency(edit: &[&str]) -> f64 {
    // A very stiff gearbox without backlash, so motor and pulley turn as one inertia.
    let mut all = vec!["gearbox.stiffness_nm_rad = 1.0e7", "effects.gearbox_backlash = false"];
    all.extend(edit);
    let m = machine(lossless_config(), &all);
    let mut run = PulseRun::new(&m, DT, 0.1, 0.004);
    run.substeps = 16;
    run.run(0.004, |_| {});
    let (mut crossings, mut last) = (0, 0.0);
    let seconds = 0.5;
    run.run(seconds, |r| {
        // Carriage against pulley: the rate of the belt stretch.
        let rate = r.state[3] - m.r * r.state[4];
        if rate * last < 0.0 {
            crossings += 1;
        }
        last = rate;
    });
    crossings as f64 / 2.0 / seconds
}

/// Hand calculation: carriage (6 kg) and motor inertia joined by a belt of stiffness k.
fn two_mass_frequency(k: f64) -> f64 {
    let m_motor = (1.0e-4 + 0.1 * 2.6 * 0.02 * 0.02 + 25.0 * 0.3e-4) / (0.02 * 0.02);
    f64::sqrt(k * (1.0 / 6.0 + 1.0 / m_motor)) / std::f64::consts::TAU
}

/// Belt natural frequency matches the hand calculation from k and m within 5 %.
#[test]
fn belt_natural_frequency_matches_hand_calculation() {
    // At x = 0.5 m the two belt sections are 0.65 m and 1.95 m long and act side by side.
    let (measured, expected) = (belt_frequency(&[]), two_mass_frequency(5.0e5 * (1.0 / 0.65 + 1.0 / 1.95)));
    assert!((measured - expected).abs() < 0.05 * expected, "measured {measured} Hz, hand calculation {expected} Hz");
}

/// The same with the tooth stiffness: each section ends at the motor pulley once, so each has the
/// teeth in mesh in series, 1 / k = L / EA + 1 / k_tooth. With 1e6 N/m of tooth stiffness the belt
/// stiffness falls from 1.03e6 to 0.64e6 N/m and the frequency by a fifth.
#[test]
fn belt_natural_frequency_with_tooth_stiffness_matches_hand_calculation() {
    let measured = belt_frequency(&["effects.belt_tooth_stiffness = true", "belt.tooth_mesh_stiffness_n_m = 1.0e6"]);
    let k = 1.0 / (0.65 / 5.0e5 + 1.0 / 1.0e6) + 1.0 / (1.95 / 5.0e5 + 1.0 / 1.0e6);
    let expected = two_mass_frequency(k);
    assert!((measured - expected).abs() < 0.05 * expected, "measured {measured} Hz, hand calculation {expected} Hz");
    assert!(expected < 0.85 * two_mass_frequency(5.0e5 * (1.0 / 0.65 + 1.0 / 1.95)));
}

/// Tooth-jump flag. Moving at 1 m/s takes 15 N of Coulomb and 20 N of viscous friction, accelerating 6 kg
/// at 10 m/s2 another 60 N. The two belt sections share that force by stiffness, and the short one (0.25 m
/// at the start, against 2.35 m) takes nine tenths of it. A belt pretensioned to 20 N therefore has a section
/// without tension for most of the 1 s move; at 300 N the lowest tension stays above 200 N.
#[test]
fn a_slack_belt_section_is_counted_and_a_tight_one_is_not() {
    let slack_time = |pretension: &str| {
        let mut cfg = ENTRY.config();
        cfg.set_text(pretension).unwrap();
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
        sim.run(1.5, |_| {});
        let mut sample = Vec::new();
        sim.sample(&mut sample);
        sample[sim.signal_index("belt.slack_time").unwrap()]
    };
    let (loose, tight) = (slack_time("belt.pretension_n = 20.0"), slack_time("belt.pretension_n = 300.0"));
    assert!(loose > 0.5 && loose < 1.0, "{loose} s without tension");
    assert_eq!(tight, 0.0);

    // The cycle analysis reports the time, and "belt-least-tension" fails on it. On the way back the long section is
    // the one that slackens and takes less of the force, so the cycle has less than twice the move's time.
    let judged = |pretension: &str| {
        let mut cfg = ENTRY.config();
        cfg.set_text(pretension).unwrap();
        let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
        let ok = sim_components::analysis::verdicts(&cfg, &load)
            .unwrap()
            .iter()
            .find(|v| v.check == "belt-least-tension")
            .unwrap()
            .ok;
        (load.belt_slack_time.unwrap(), ok)
    };
    let (loose_cycle, ok) = judged("belt.pretension_n = 20.0");
    assert!(loose_cycle > loose && loose_cycle < 2.0 * loose && !ok, "{loose_cycle} s without tension in the cycle");
    assert_eq!(judged("belt.pretension_n = 300.0"), (0.0, true));
}

/// Rigid limit: with very high belt stiffness the full model matches the rigid reference within 1 %.
#[test]
fn stiff_belt_converges_to_the_rigid_reference() {
    let travel = |edit: &[&str], substeps: u32| {
        let mut all = vec!["effects.gearbox_backlash = false"];
        all.extend(edit);
        let m = machine(sim_core::testkit::by_hand(ENTRY.config()), &all);
        let mut run = PulseRun::new(&m, DT, 1.0, 0.1);
        run.substeps = substeps;
        let start = run.tool_pos()[0];
        run.run(1.0, |_| {});
        run.tool_pos()[0] - start
    };
    let rigid = travel(&["effects.belt_stretch = false"], 4);
    let stiff = travel(&["belt.stiffness_ea_n = 5.0e7", "gearbox.stiffness_nm_rad = 1.0e6"], 16);
    let soft = travel(&[], 4);
    assert!(rigid > 0.02, "the reference move is too small: {rigid}");
    assert!((stiff - rigid).abs() < 0.01 * rigid, "stiff {stiff} m, rigid {rigid} m");
    // The default belt is visibly softer, otherwise the check above would prove nothing.
    assert!((soft - rigid).abs() > (stiff - rigid).abs(), "soft {soft}, stiff {stiff}, rigid {rigid}");
}

/// A rigid, loss-free config with an ideal drive: what a hand calculation can follow exactly.
fn ideal_rigid() -> Config {
    let mut cfg = lossless_config();
    for e in [
        "effects.belt_stretch = false",
        "effects.belt_mass = false",
        "effects.payload = false",
        "effects.encoder_resolution = false",
        "effects.velocity_filter = false",
        "effects.torque_filter = false",
    ] {
        cfg.set_text(e).unwrap();
    }
    cfg
}

/// Analysis: peak and RMS torque of a reference cycle match a hand calculation.
#[test]
fn reference_cycle_torque_matches_hand_calculation() {
    let mut sim = Sim::new(&ENTRY, &ideal_rigid()).unwrap();
    let load = analyse_cycle(&mut sim).unwrap();

    // The cycle: 0.8 m there, 0.1 s dwell, 0.8 m back, 0.1 s dwell, at 1 m/s, 10 m/s^2, 100 m/s^3.
    let (v, a, j, dist, dwell) = (1.0, 10.0, 100.0, 0.8, 0.1);
    let tj: f64 = a / j;
    let ta = v / a - tj;
    let tv = (dist - v * (2.0 * tj + ta)) / v;
    let duration = 2.0 * (4.0 * tj + 2.0 * ta + tv + dwell);
    // Each of the four acceleration ramps: a rises over tj, holds for ta, falls over tj.
    let a_squared = 4.0 * a * a * (ta + 2.0 * tj / 3.0);
    // Torque per acceleration: carriage plus pulley and rotor inertia, through radius and gear ratio.
    let m_total = 4.0 + (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02);
    let per_acc = m_total * 0.02 / 5.0;
    let (peak, rms) = (per_acc * a, per_acc * (a_squared / duration).sqrt());

    assert!((load.duration - duration).abs() < 2e-3, "cycle {} s, by hand {duration} s", load.duration);
    let m = &load.motors[0];
    assert!((m.peak_torque - peak).abs() < 0.02 * peak, "peak {} N m, by hand {peak} N m", m.peak_torque);
    assert!((m.rms_torque - rms).abs() < 0.02 * rms, "RMS {} N m, by hand {rms} N m", m.rms_torque);
    // Operating points: top speed is v through radius and ratio, and the torque-speed curve
    // (3.8 N m up to 314 rad/s) is used to peak / 3.8.
    assert!((m.peak_speed - v * 5.0 / 0.02).abs() < 0.01 * 250.0, "peak speed {}", m.peak_speed);
    assert!((m.utilisation - peak / 3.8).abs() < 0.02 * peak / 3.8, "utilisation {}", m.utilisation);
    // Electrical energy: the cycle starts and ends at rest and this config has no friction, so what the motor
    // draws and does not feed back is the copper loss, R I^2 over the cycle (R rises by less than 1 % here).
    let copper = 4.0 * m.rms_current * m.rms_current * load.duration;
    assert!(m.energy_regenerated > 0.0 && m.largest_regeneration > 0.0 && m.peak_regenerated_power > 0.0);
    assert!(
        (m.energy_in - m.energy_regenerated - copper).abs() < 0.03 * copper,
        "{} J in, {} J back, {copper} J of copper loss",
        m.energy_in,
        m.energy_regenerated
    );
    // Each braking gives back the kinetic energy, less the copper loss on the way: at most 1/2 m_eff v^2.
    assert!(
        m.largest_regeneration < 0.5 * m_total * v * v && m.largest_regeneration > 0.3 * 0.5 * m_total * v * v,
        "{} J",
        m.largest_regeneration
    );
    // The winding settles where the copper loss of the RMS current balances: far below the rated 100 K.
    let rated_current = 2.822;
    let q = 100.0 / 1.39 * (m.rms_current / rated_current).powi(2);
    assert!((m.winding_rise - q / (1.0 - 0.0039 * q)).abs() < 1e-9 && m.winding_rise < 100.0, "{} K", m.winding_rise);
    // The thermal verdict: RMS torque over the rated torque of the config.
    assert!(
        (m.thermal_utilisation - m.rms_torque / 1.27).abs() < 1e-12,
        "thermal utilisation {}",
        m.thermal_utilisation
    );
    assert!(m.points.len() as f64 > 0.99 * duration * 1000.0);
}

#[test]
fn a_cycle_beyond_the_torque_speed_curve_shows_as_utilisation_above_one() {
    let mut cfg = ideal_rigid();
    // A weak drive: 0.25 N m up to 100 rad/s, falling to nothing at 260 rad/s. The cycle needs
    // 0.245 N m at half speed (125 rad/s), where only 0.25 * 135 / 160 = 0.21 N m is left, and is
    // still accelerating close to its top speed of 250 rad/s, where almost nothing is left. That is the linear fade's
    // curve: field weakening (on by default) would follow R, L and kE, not the two speeds.
    cfg.set_text("effects.field_weakening = false").unwrap();
    cfg.set_text("drive.rated_speed_rad_s = 100.0").unwrap();
    cfg.set_text("drive.no_load_speed_rad_s = 260.0").unwrap();
    cfg.set_text("drive.peak_torque_nm = 0.25").unwrap();
    cfg.set_text("effects.torque_limit = false").unwrap();
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    let utilisation = load.motors[0].utilisation;
    assert!(utilisation > 0.245 / 0.21, "{utilisation}");
}

/// Frequency sweep: a rigid machine is a pure inertia, gain 1 / (J w) at -90 degrees.
#[test]
fn frequency_sweep_of_the_rigid_machine_is_a_pure_inertia() {
    let j_motor_side = (6.0 * 0.02 * 0.02 + 1.0e-4) / 25.0 + 0.3e-4;
    let mut cfg = ideal_rigid();
    cfg.set_text("effects.payload = true").unwrap();
    for p in frequency_sweep(&ENTRY, &cfg, 0, &[5.0, 20.0, 80.0, 320.0], 0.05).unwrap() {
        let expected = 1.0 / (j_motor_side * std::f64::consts::TAU * p.frequency);
        assert!((p.gain - expected).abs() < 0.01 * expected, "{} Hz: gain {}, by hand {expected}", p.frequency, p.gain);
        assert!((p.phase_deg + 90.0).abs() < 1.0, "{} Hz: phase {}", p.frequency, p.phase_deg);
    }
}

/// A sweep at 1 uHz would need 8 periods of 1e6 s: refused at once, by all three sweeps, not run for days.
#[test]
fn a_sweep_of_endless_length_is_refused_at_once() {
    let cfg = ideal_rigid();
    let refused =
        |e: Result<_, ConfigError>| matches!(e.map(|_: Vec<()>| ()), Err(ConfigError::Part("error-sweep-long", _)));
    assert!(refused(frequency_sweep(&ENTRY, &cfg, 0, &[1e-6], 0.05).map(|_| vec![])));
    assert!(refused(closed_loop_response(&ENTRY, &cfg, 0, &[1e-6], 0.05).map(|_| vec![])));
    assert!(refused(sim_components::analysis::velocity_loop_response(&ENTRY, &cfg, 0, &[1e-6], 0.05).map(|_| vec![])));
}

/// Frequency sweep: with a stretching belt the load swings against the motor. Where the load
/// resonates on the belt with the motor held, the motor hardly moves (a dip in the response).
#[test]
fn frequency_sweep_shows_the_belt_resonance() {
    // A very stiff gearbox without backlash, so that the belt is the only spring (as in the
    // natural-frequency check); that stiffness needs a finer integration step.
    let mut cfg = lossless_config();
    for e in ["gearbox.stiffness_nm_rad = 1.0e7", "effects.gearbox_backlash = false", "sim.substeps = 16"] {
        cfg.set_text(e).unwrap();
    }
    // By hand, at the start pose x = 0.1 m: belt sections of 0.25 m and 2.35 m.
    let k = 5.0e5 * (1.0 / 0.25 + 1.0 / 2.35);
    let dip = f64::sqrt(k / 6.0) / std::f64::consts::TAU;
    let frequencies: Vec<f64> = (0..41).map(|i| dip * (0.8 + 0.01 * i as f64)).collect();
    let sweep = frequency_sweep(&ENTRY, &cfg, 0, &frequencies, 0.05).unwrap();
    let lowest = sweep.iter().min_by(|a, b| a.gain.total_cmp(&b.gain)).unwrap();
    assert!((lowest.frequency - dip).abs() < 0.05 * dip, "dip at {} Hz, by hand {dip} Hz", lowest.frequency);
    let far_below = frequency_sweep(&ENTRY, &cfg, 0, &[dip / 20.0], 0.05).unwrap()[0];
    // Far below the dip the machine still looks like its rigid inertia (within the belt's give).
    let j_motor_side = (6.0 * 0.02 * 0.02 + 1.0e-4 + 0.1 * 2.6 * 0.02 * 0.02) / 25.0 + 0.3e-4;
    let rigid = 1.0 / (j_motor_side * std::f64::consts::TAU * far_below.frequency);
    assert!(
        (far_below.gain - rigid).abs() < 0.03 * rigid,
        "gain {} at {} Hz, rigid {rigid}",
        far_below.gain,
        far_below.frequency
    );
    assert!(lowest.gain * lowest.frequency < 0.1 * far_below.gain * far_below.frequency, "no clear dip");
}

/// The velocity loop's open-loop response on the rigid loss-free axis against the loop by hand: PI on a pure
/// inertia, the position loop in parallel, the current loop a first-order lag of T = L / Kp_current = 0.25 ms.
/// |L| = Kp |1 + 1/(j w Tn)| |1 + Kv e^(-j w 0.5 ms)/(j w)| / (J w |1 + j w T|), the 0.5 ms the hold of the 1 ms
/// position cycle; delays move only the phase (and higher up the discrete current loop leaves the first-order lag:
/// 2.9 % off at 400 Hz). Measured 0.3976 against 0.3973 at 100 Hz, 0.1914 against 0.1898 at 200 Hz. J = 3e-5 + (1e-4 + 4 kg * 0.02^2) / 5^2 = 9.8e-5 kg m2. And the
/// gain margin follows the gain: Kp twice as high takes 20 log 2 = 6.02 dB off it.
#[test]
fn the_velocity_loop_response_is_the_hand_calculated_loop() {
    use sim_components::analysis::{loop_margins, velocity_loop_response};
    let mut cfg = ideal_rigid();
    for e in [
        "effects.drive_delay = false",
        "effects.back_emf = false",
        "effects.torque_saturation = false",
        "drive.velocity_kp_nm_s_rad = 0.025",
    ] {
        cfg.set_text(e).unwrap();
    }
    let (kp, tn, kv, t, j) = (0.025, 0.01, 50.0, 0.010 / 40.0, 3e-5 + (1e-4 + 4.0 * 0.02 * 0.02) / 25.0);
    for f in [100.0, 200.0] {
        let w: f64 = std::f64::consts::TAU * f;
        let position = ((1.0 + kv * (-w * 0.5e-3).sin() / w).powi(2) + (kv * (-w * 0.5e-3).cos() / w).powi(2)).sqrt();
        let by_hand = kp * (1.0 + 1.0 / (w * tn).powi(2)).sqrt() * position / (j * w * (1.0 + (w * t).powi(2)).sqrt());
        let p = velocity_loop_response(&ENTRY, &cfg, 0, &[f], 0.1).unwrap()[0];
        let gain = p.re.hypot(p.im);
        assert!((gain - by_hand).abs() < 0.02 * by_hand, "{f} Hz: |L| {gain}, by hand {by_hand}");
    }
    let frequencies = log_spaced(50.0, 2000.0, 40);
    let margin = |kp: f64| {
        let mut cfg = cfg.clone();
        cfg.set_text(&format!("drive.velocity_kp_nm_s_rad = {kp:?}")).unwrap();
        loop_margins(&velocity_loop_response(&ENTRY, &cfg, 0, &frequencies, 0.1).unwrap()).gain_margin_db
    };
    let (low, high) = (margin(0.025), margin(0.05));
    assert!((low - high - 20.0 * 2f64.log10()).abs() < 0.1, "gain margin {low} dB at Kp 0.025, {high} dB at 0.05");
}

/// The default config with a velocity gain of 0.3 N m s/rad, twelve times the shipped 0.025: the loop is unstable, and
/// the margins say so (not stable: a margin negative, or the measurement not valid as the loop ran into its torque
/// limit or moved on its own). The shipped gain is stable.
#[test]
fn an_unstable_velocity_loop_is_reported_unstable() {
    use sim_components::analysis::velocity_loop_margins;
    let mut cfg = ENTRY.config();
    assert!(velocity_loop_margins(&ENTRY, &cfg, &[]).unwrap()[0].1[0].stable());
    cfg.set_text("drive.velocity_kp_nm_s_rad = 0.3").unwrap();
    let m = velocity_loop_margins(&ENTRY, &cfg, &[]).unwrap()[0].1[0];
    println!("{m:?}");
    assert!(!m.stable(), "{m:?}");
}

/// Tuning: with a fast velocity loop the position loop is a first-order lag with time constant
/// 1 / Kv. The step response and the frequency response must both say so.
#[test]
fn step_and_frequency_response_show_the_position_loop_gain() {
    // Gains well below the velocity loop's bandwidth, where the first-order picture holds. The config's velocity gain
    // of 0.025, tuned for margin on the elastic axis, puts that bandwidth at Kp / J = 0.025 / 9.8e-5 = 255 rad/s, too
    // close to Kv = 50 (71 % of the step after 1 / Kv); 0.08 is stable on this rigid loss-free axis and puts it at 816.
    for kv in [25.0, 50.0] {
        let mut cfg = ideal_rigid();
        cfg.set_text("drive.velocity_kp_nm_s_rad = 0.08").unwrap();
        cfg.set_text(&format!("drive.kv_1_s = {kv:?}")).unwrap();
        let step = step_response(&ENTRY, &cfg, 0, 0.001, 0.4).unwrap();
        // By hand: 63.2 % after 1 / Kv, 10 % to 90 % in ln(9) / Kv.
        let at_tau = step.trace.iter().find(|(t, _)| *t >= 1.0 / kv).unwrap().1 / step.size;
        assert!((at_tau - 0.632).abs() < 0.05, "Kv {kv}: {at_tau} of the step after 1/Kv");
        let rise = 9f64.ln() / kv;
        assert!(
            (step.rise_time - rise).abs() < 0.1 * rise,
            "Kv {kv}: rise time {} s, by hand {rise} s",
            step.rise_time
        );
        assert!(
            step.overshoot < 0.05 && step.settling_time < 6.0 / kv,
            "Kv {kv}: {} overshoot, settled after {} s",
            step.overshoot,
            step.settling_time
        );
        assert!((step.trace.last().unwrap().1 - step.size).abs() < 1e-3 * step.size);

        // By hand: -3 dB and -45 degrees at Kv / 2 pi; gain 1 far below.
        let corner = kv / std::f64::consts::TAU;
        let response =
            closed_loop_response(&ENTRY, &cfg, 0, &log_spaced(corner / 8.0, corner * 4.0, 25), 0.0005).unwrap();
        let measured = bandwidth(&response).unwrap();
        assert!((measured - corner).abs() < 0.1 * corner, "Kv {kv}: bandwidth {measured} Hz, by hand {corner} Hz");
        assert!(
            (response[0].gain - 1.0).abs() < 0.02,
            "Kv {kv}: gain {} at {} Hz",
            response[0].gain,
            response[0].frequency
        );
        let at_corner = closed_loop_response(&ENTRY, &cfg, 0, &[corner], 0.0005).unwrap()[0];
        assert!((at_corner.phase_deg + 45.0).abs() < 10.0, "Kv {kv}: phase {} at the corner", at_corner.phase_deg);
    }
}

#[test]
fn too_much_gain_shows_as_overshoot_in_the_step_response() {
    let step = |edit: &str| {
        let mut cfg = ENTRY.config();
        cfg.set_text(edit).unwrap();
        step_response(&ENTRY, &cfg, 0, 0.002, 0.4).unwrap()
    };
    let (tame, hot) = (step("drive.kv_1_s = 50.0"), step("drive.kv_1_s = 400.0"));
    assert!(hot.overshoot > tame.overshoot + 0.1, "overshoot {} at Kv 400, {} at Kv 50", hot.overshoot, tame.overshoot);
    assert!(hot.rise_time < tame.rise_time);
}

/// Verdicts of the reference cycle against a hand calculation, and what happens when a part is too small.
/// A load whose DC link account was kept for another room than the config's is not judged by that account, nor passed
/// as a link that never filled: the judgement fails (no number).
#[test]
fn a_load_from_another_dc_link_room_does_not_pass() {
    let mut cfg = ideal_rigid();
    cfg.set_text("effects.dc_link = false").unwrap();
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    let judge = |cfg: &Config| {
        let all = sim_components::analysis::verdicts(cfg, &load).unwrap();
        all.into_iter().find(|v| v.check == "dc-link-energy").unwrap()
    };
    assert!(judge(&cfg).ok);
    cfg.set_text("ratings.dc_link_capacitance_uf = 47.0").unwrap();
    let v = judge(&cfg);
    assert!(!v.ok && v.value.is_nan(), "{v:?}");
}

#[test]
fn verdicts_match_the_hand_calculation_and_fail_where_a_part_is_too_small() {
    use sim_components::analysis::{Verdict, verdicts};
    let judged = |edit: &[&str]| -> (sim_components::analysis::CycleLoad, Vec<Verdict>) {
        let mut cfg = ideal_rigid();
        // The braking checks as estimated from what the motor feeds back; the simulated DC link has a test of its own.
        cfg.set_text("effects.dc_link = false").unwrap();
        for e in edit {
            cfg.set_text(e).unwrap();
        }
        let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
        let verdicts = verdicts(&cfg, &load).unwrap();
        (load, verdicts)
    };
    let find = |all: &[Verdict], check: &str| all.iter().find(|v| v.check == check).cloned();
    let (load, all) = judged(&[]);
    let m = &load.motors[0];
    assert!(all.iter().all(|v| v.ok), "{all:?}");
    // The gearbox output turns the pulley and moves the carriage, (m + J_pulley / r^2) r a = 4.25 kg * 0.02 m *
    // 10 m/s^2 = 0.85 N m, against the NRB120's 195 N m rated and 312 N m maximum. The rotor's own 25 J_rotor / r^2 =
    // 1.875 kg never pass through it: the motor torque times the ratio of 5 is 1.225 N m.
    let peak = find(&all, "gearbox-peak").unwrap();
    assert!(
        (peak.value - 0.85).abs() < 0.02 * 0.85
            && peak.limit == 312.0
            && (5.0 * m.peak_torque - 1.225).abs() < 0.02 * 1.225,
        "{} N m",
        peak.value
    );
    // Continuous: the cubic mean of the torque, weighted with the speed. Each of the four ramps is 0.1 s of
    // rising and 0.1 s of falling acceleration (a = 100 t, v = 50 t^2, and mirrored from v = 1 m/s), so the
    // integral of a^3 v dt over a ramp is 5e7 t^6 / 6 = 8.33 plus 1e6 u^4 / 4 - 5e7 u^6 / 6 = 16.67, 25 in all,
    // 100 over the cycle. The integral of v dt is the way, 1.6 m: the cubic mean acceleration is
    // (100 / 1.6)^(1/3) = 3.969 m/s^2, against an RMS of 3.4. Torque at the gearbox output per acceleration is
    // (m + J_pulley / r^2) r = 4.25 kg * 0.02 m; the motor's own cubic mean has the rotor in it, 6.125 kg.
    let continuous = find(&all, "gearbox-continuous").unwrap();
    let by_hand = 4.25 * 0.02 * (100.0f64 / 1.6).cbrt();
    assert!(
        (continuous.value - by_hand).abs() < 0.02 * by_hand && continuous.limit == 195.0,
        "{} N m, by hand {by_hand} N m",
        continuous.value
    );
    assert!(
        m.gearbox_torque == Some((peak.value, continuous.value))
            && (5.0 * m.cubic_mean_torque - by_hand * 6.125 / 4.25).abs() < 0.02 * by_hand
            && m.cubic_mean_torque > 1.1 * m.rms_torque
    );
    // The gearbox input turns at v i / r = 1 * 5 / 0.02 = 250 rad/s = 2387 r/min at most, against the NRB120's 6500 r/min.
    let speed = find(&all, "gearbox-input-speed").unwrap();
    assert!((speed.value - 2387.3).abs() < 0.01 * 2387.3 && speed.limit == 6500.0, "{} r/min", speed.value);
    // The rigid model's belt does not stretch: both sections pull the pulley shaft with the pretension, 2 * 300 N, against
    // the NRB120's 3800 N.
    assert_eq!(
        find(&all, "gearbox-radial-load").unwrap(),
        Verdict { check: "gearbox-radial-load", motor: Some(0), value: 600.0, limit: 3800.0, ok: true }
    );
    // The guide carries the carriage of 4 kg (this config has no payload): 39.23 N, against 2000 N.
    let guide = find(&all, "guide-load").unwrap();
    assert!((guide.value - 4.0 * G).abs() < 1e-9 && guide.limit == 2000.0, "{} N", guide.value);
    assert_eq!(
        find(&all, "motor-thermal").unwrap(),
        Verdict { check: "motor-thermal", motor: Some(0), value: m.winding_rise, limit: 100.0, ok: true }
    );
    // The DC link: 470 uF between 155.13 V and 224.65 V hold C (U2^2 - U1^2) / 2 = 6.2 J, more than one braking gives back.
    // The acceleration between two brakings draws more than a braking gave back, so the link starts each braking empty
    // and holds the one braking (2.9833 J) and what the controller's settling feeds back after it with too little drawn
    // between (0.5 mJ: 2.9838 J).
    let link = find(&all, "dc-link-energy").unwrap();
    assert!(
        (link.limit - 6.204).abs() < 1e-3
            && link.value >= m.largest_regeneration
            && link.value - m.largest_regeneration < 1e-3
            && link.value < link.limit
            && m.energy_regenerated > 0.0,
        "{link:?}, largest braking {} J",
        m.largest_regeneration
    );
    assert!(find(&all, "braking-resistor-continuous").is_none());

    // A tenth of the capacitance cannot hold a braking: the resistor has to, and is judged on mean and peak power. By hand
    // (see the DC link test below): the cycle's two brakings feed back 3.0625 J - 0.079 J of copper loss = 2.983 J each,
    // the link holds 47 uF (224.65^2 - 155.13^2) V^2 / 2 = 0.620 J of each and empties into the next acceleration, so the
    // resistor takes 2 (2.983 - 0.620) J = 4.725 J over the cycle's 2.202 s: 2.146 W (all of it fed back would be 2.71 W).
    let (load, all) = judged(&["ratings.dc_link_capacitance_uf = 47.0"]);
    let m = &load.motors[0];
    assert!(find(&all, "dc-link-energy").unwrap().value > 0.62 && all.iter().all(|v| v.ok), "{all:?}");
    let room = 0.5 * 47e-6 * (224.65f64.powi(2) - 155.13f64.powi(2));
    let mean = find(&all, "braking-resistor-continuous").unwrap().value;
    assert!(
        (mean - (m.energy_regenerated - 2.0 * room) / load.duration).abs() < 1e-3 * mean
            && (mean - 2.0 * (2.983 - 0.620) / 2.202).abs() < 0.01 * mean,
        "resistor {mean} W"
    );
    println!("resistor {mean} W over the cycle's {} s", load.duration);
    assert_eq!(find(&all, "braking-resistor-peak").unwrap().value, m.peak_regenerated_power);
    // A resistor that is too small for the mean power fails; so does a gearbox below the peak torque.
    let (_, all) = judged(&[
        "ratings.dc_link_capacitance_uf = 47.0",
        "ratings.braking_resistor_continuous_w = 0.5",
        "ratings.gearbox_max_torque_nm = 0.8",
    ]);
    let failed: Vec<&str> = all.iter().filter(|v| !v.ok).map(|v| v.check).collect();
    assert_eq!(failed, ["gearbox-peak", "braking-resistor-continuous"]);
    // So do a gearbox that may not turn that fast, a shaft and a guide that are too weak (the shaft is judged per motor,
    // among the motor's checks before the gearbox's speed).
    let (_, all) = judged(&[
        "ratings.gearbox_max_input_speed_rpm = 2000.0",
        "ratings.shaft_max_radial_load_n = 500.0",
        "ratings.guide_max_load_n = 30.0",
    ]);
    let failed: Vec<&str> = all.iter().filter(|v| !v.ok).map(|v| v.check).collect();
    assert_eq!(failed, ["gearbox-radial-load", "gearbox-input-speed", "guide-load"]);

    // Guide life. With the payload the guide carries 6 kg on the way out and through the dwell that follows
    // the way back, and 4 kg for the other half of the cycle: 58.84 N and 39.23 N for the same time each.
    // The cubic mean is ((58.84^3 + 39.23^3) / 2)^(1/3) = 50.92 N, and with C = 5000 N the life is
    // (5000 / 50.92)^3 * 50 km = 47.3 million km.
    let (load, all) = judged(&["effects.payload = true"]);
    let (peak, mean) = load.guide_load.unwrap();
    assert!((peak - 6.0 * G).abs() < 1e-9 && find(&all, "guide-load").unwrap().value == peak);
    assert!((mean - 50.92).abs() < 0.02, "cubic mean {mean} N");
    let life = sim_components::analysis::guide_life_km(&ideal_rigid(), &load).unwrap();
    assert!((life - 47.3e6).abs() < 0.01 * 47.3e6, "{life} km");
}

/// The DC link over a cycle. Each braking feeds back the kinetic energy, 6.125 kg * (1 m/s)^2 / 2 = 3.0625 J,
/// less the copper loss on the way: the current is 0.0245 N m s^2/m / 0.45 N m/A times the acceleration, whose
/// square over a ramp integrates to 2 * 100^2 * 0.1^3 / 3 = 6.67 m^2/s^3, so 4 Ohm * 0.0544^2 * 6.67 = 0.079 J.
/// The capacitors take the 2.983 J and the voltage rises from U1 = 155.13 V to U2 with C (U2^2 - U1^2) / 2 =
/// energy: with 470 uF to sqrt(155.13^2 + 2 * 2.983 / 470e-6) = 191.7 V, below the 224.65 V at which the
/// chopper switches on. With 4.7 uF there is room for 4.7 uF (224.65^2 - 155.13^2) / 2 = 0.062 J only, which
/// the capacitors give back to the next acceleration: of the two brakings of a cycle the resistor burns all but
/// 2 * 0.062 J, and its mean power is that over the cycle time. A resistor that takes 5 W cannot hold the
/// voltage against a braking of some 50 W, so the drive trips at 257.6 V.
#[test]
fn the_dc_link_takes_braking_energy_the_resistor_the_rest_and_too_small_a_resistor_trips() {
    use sim_components::analysis::verdicts;
    let run = |edit: &[&str]| {
        let mut cfg = ideal_rigid();
        cfg.set_text("effects.dc_link = true").unwrap();
        for e in edit {
            cfg.set_text(e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        let load = analyse_cycle(&mut sim).unwrap();
        let verdicts = verdicts(&cfg, &load).unwrap();
        (sim, load, verdicts)
    };
    let value =
        |all: &[sim_components::analysis::Verdict], check: &str| all.iter().find(|v| v.check == check).map(|v| v.value);

    let (_, load, all) = run(&[]);
    let m = &load.motors[0];
    let stored = 0.5 * 470e-6 * (m.peak_dc_link_voltage.powi(2) - 155.13 * 155.13);
    assert!(
        (stored - m.largest_regeneration).abs() < 1e-3 && (stored - 2.983).abs() < 0.01,
        "{stored} J stored, {} J fed back in one braking",
        m.largest_regeneration
    );
    assert!((m.peak_dc_link_voltage - 191.7).abs() < 0.1 && m.resistor_energy == 0.0, "{} V", m.peak_dc_link_voltage);
    assert!(
        all.iter().all(|v| v.ok)
            && (value(&all, "dc-link-energy").unwrap() - stored).abs() < 1e-9
            && value(&all, "dc-link-overvoltage") == Some(m.peak_dc_link_voltage)
    );
    assert!(value(&all, "braking-resistor-continuous").is_none());

    let (_, load, all) = run(&["ratings.dc_link_capacitance_uf = 4.7"]);
    let m = &load.motors[0];
    let by_hand = (m.energy_regenerated - 2.0 * 0.062) / load.duration;
    let mean = m.resistor_energy / load.duration;
    assert!((mean - by_hand).abs() < 0.01 * by_hand && mean > 1.0, "resistor {mean} W, by hand {by_hand} W");
    assert!(
        (m.peak_dc_link_voltage - 224.65).abs() < 0.01 && m.peak_resistor_power > 30.0 && m.peak_resistor_power < 62.0,
        "{} V, {} W",
        m.peak_dc_link_voltage,
        m.peak_resistor_power
    );
    assert!(all.iter().all(|v| v.ok), "{all:?}");
    assert_eq!(
        (value(&all, "braking-resistor-continuous"), value(&all, "braking-resistor-peak")),
        (Some(mean), Some(m.peak_resistor_power))
    );

    let (mut sim, load, all) = run(&["ratings.dc_link_capacitance_uf = 4.7", "ratings.braking_resistor_peak_w = 5.0"]);
    sim.step();
    assert!(sim.control.drives[0].tripped && !sim.control.enabled() && sim.torque[0] == 0.0);
    assert!(
        load.motors[0].peak_dc_link_voltage > 257.6 && load.motors[0].peak_dc_link_voltage < 258.6,
        "{} V",
        load.motors[0].peak_dc_link_voltage
    );
    let failed: Vec<&str> = all.iter().filter(|v| !v.ok).map(|v| v.check).collect();
    assert_eq!(failed, ["dc-link-overvoltage"]);
    // Tripped drives refuse commands like disabled ones. Enabling them keeps the DC link's charge (the horizontal axis
    // holds no current, so none of it goes to the winding), also above the trip level; in the next step the chopper's
    // 5 W take it below (0.26 V of 4.7 uF at 257.7 V), and the drive runs. The voltage rises by about 0.39 V a step
    // when it trips, and the chopper took about 0.2 V in the step off, so whether it is still above the trip level here
    // depends on where the last step landed (0.003 V above it, since 14 November): it is put 0.1 V above.
    assert_eq!(sim.command(sim_components::Command::StartCycle).unwrap_err().key, "error-disabled");
    sim.control.drives[0].dc_voltage = 257.7;
    let charged = sim.control.drives[0].dc_voltage;
    sim.command(sim_components::Command::Enable).unwrap();
    assert!(
        sim.control.enabled()
            && !sim.control.drives[0].tripped
            && sim.control.drives[0].dc_voltage == charged
            && charged > 257.6,
        "{charged} V"
    );
    sim.step();
    assert!(
        !sim.control.drives[0].tripped && sim.control.enabled() && sim.control.drives[0].dc_voltage < 257.6,
        "{charged} V, then {} V",
        sim.control.drives[0].dc_voltage
    );
    // A threshold that is not between the bus voltage and the trip level is refused.
    let mut cfg = ideal_rigid();
    cfg.set_text("effects.dc_link = true").unwrap();
    cfg.set_text("drive.bus_voltage_v = 260.0").unwrap();
    assert!(Sim::new(&ENTRY, &cfg).is_err());
}

/// Fieldbus delay: the drives get the setpoints three profile cycles of 1 ms late, so with everything
/// else alike the carriage does at t + 3 ms what it did at t without the delay. At the cruise speed of
/// 1 m/s that is 3 mm behind.
#[test]
fn a_fieldbus_delay_shifts_the_move_by_its_cycles() {
    let positions = |cycles: usize| {
        let mut cfg = ideal_rigid();
        cfg.set_text(&format!("effects.fieldbus_delay = {}", cycles > 0)).unwrap();
        cfg.set_text(&format!("profile.fieldbus_delay_cycles = {cycles}")).unwrap();
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
        let mut trace = Vec::new();
        sim.run(1.5, |s| trace.push(s.state[0]));
        trace
    };
    let (plain, late) = (positions(0), positions(3));
    let shift = (3.0 * 1e-3 / DT).round() as usize;
    let off = |shift: usize| plain.iter().zip(&late[shift..]).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!(off(shift) < 1e-12, "{} m off the shifted trace", off(shift));
    assert!((off(0) - 3e-3).abs() < 0.01 * 3e-3, "{} m behind", off(0));
    assert!((plain[plain.len() - 1] - 0.9).abs() < 1e-6 && (late[late.len() - 1] - 0.9).abs() < 1e-6);
}

/// A late frame leaves the drive the frame before, and the time since its setpoint runs on (it extrapolates the old
/// frame), so while the held setpoint is the same the time since it never falls back to 0: by hand, the same frame
/// held for one more cycle is one more cycle old.
#[test]
fn a_late_frame_is_extrapolated_not_restarted() {
    let mut cfg = ideal_rigid();
    for e in ["effects.fieldbus_jitter = true", "profile.fieldbus_jitter_cycles = 2"] {
        cfg.set_text(e).unwrap();
    }
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
    let (mut last, mut held, mut bad) = ((f64::NAN, 0.0), 0, 0);
    sim.run(1.0, |s| {
        let d = &s.control.drives[0];
        if d.vel_set > 100.0 && d.pos_set == last.0 && d.since_setpoint < last.1 {
            bad += 1;
        }
        held += (d.vel_set > 100.0 && d.pos_set == last.0) as usize;
        last = (d.pos_set, d.since_setpoint);
    });
    assert!(held > 0 && bad == 0, "{bad} restarts of a held setpoint in {held} steps");
}

/// The torque-band monitor on the axis standing up, with the constant-inertia feedforward (no weight in it): it expects
/// the weight besides the feedforward (`torque_hold`), so holding at rest, moving and dwelling trip nothing although the
/// band, 0.9 of the weight's torque 4 kg * g * 0.02 m / 5 = 0.1569 N m, is below it. A process force of twice the
/// weight pushing on the carriage while it dwells, which no model expects, is a lasting extra load: it trips there.
#[test]
fn the_torque_band_expects_the_held_weight_and_trips_on_a_lasting_extra_load() {
    let run = |process: bool| {
        let mut cfg = ideal_rigid();
        let band = 0.9 * 4.0 * G * 0.02 / 5.0 / cfg.f64("drive.peak_torque_nm").unwrap();
        for e in [
            "geometry.incline_deg = 90.0".to_string(),
            "drive.torque_feedforward_model = \"inertia\"".into(),
            "effects.drive_monitoring = true".into(),
            format!("drive.torque_band = {band:?}"),
            format!("effects.process_force = {process}"),
            format!("process.force_x_n = {:?}", 2.0 * 4.0 * G),
        ] {
            cfg.set_text(&e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.run(0.5, |_| {});
        assert!(sim.control.fault.is_none(), "at rest: {:?}", sim.control.fault);
        sim.command(sim_components::Command::StartCycle).unwrap();
        // Whether the cycle dwelt going into the step that tripped (the trip drops the cycle).
        let mut dwelling = false;
        while sim.time() < 4.0 && sim.control.fault.is_none() {
            dwelling = sim.control.dwell_progress().is_some();
            sim.step();
        }
        (sim.control.fault.clone(), dwelling)
    };
    let (fault, _) = run(false);
    assert!(fault.is_none(), "{fault:?}");
    let (fault, dwelling) = run(true);
    assert!(
        fault.as_ref().is_some_and(|f| f.monitor == sim_components::fault::Monitor::TorqueBand) && dwelling,
        "{fault:?}, dwelling {dwelling}"
    );
}

/// The same with the guide's and the motor's friction on (no friction feedforward): the monitor expects the friction as
/// it expects the weight (since 17 November 2026 the model's at the machine's state, before the steady friction at the
/// planned speed, `Machine::steady_friction`), so a band of the friction's size at the cycle's top speed, below the
/// friction itself, trips nothing over the cycle; the lasting extra load still trips.
#[test]
fn the_torque_band_expects_the_friction_at_the_planned_speed() {
    let run = |process: bool| {
        let mut cfg = ideal_rigid();
        for e in ["effects.guide_friction = true", "effects.motor_friction = true", "geometry.incline_deg = 90.0"] {
            cfg.set_text(e).unwrap();
        }
        // The friction at 1 m/s, the cycle's top speed, over what the model gives at rest, as the band.
        let machine = (ENTRY.build)(&cfg).unwrap();
        let mut friction = [0.0];
        machine.steady_friction(&[0.5], &[1.0], &mut friction);
        let mut still = [0.0];
        machine.steady_friction(&[0.5], &[0.0], &mut still);
        let band = (friction[0] - still[0]) / cfg.f64("drive.peak_torque_nm").unwrap();
        assert!(band > 0.0, "{friction:?} {still:?}");
        for e in [
            "drive.torque_feedforward_model = \"inertia\"".to_string(),
            "effects.drive_monitoring = true".into(),
            format!("drive.torque_band = {band:?}"),
            format!("effects.process_force = {process}"),
            format!("process.force_x_n = {:?}", 2.0 * 4.0 * G),
        ] {
            cfg.set_text(&e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.run(0.5, |_| {});
        sim.command(sim_components::Command::StartCycle).unwrap();
        let mut dwelling = false;
        while sim.time() < 4.0 && sim.control.fault.is_none() {
            dwelling = sim.control.dwell_progress().is_some();
            sim.step();
        }
        (sim.control.fault.clone(), dwelling, band)
    };
    let (fault, _, band) = run(false);
    assert!(fault.is_none(), "band {band}: {fault:?}");
    let (fault, dwelling, _) = run(true);
    assert!(
        fault.as_ref().is_some_and(|f| f.monitor == sim_components::fault::Monitor::TorqueBand) && dwelling,
        "{fault:?}, dwelling {dwelling}"
    );
}

/// The torque-band monitor at the cycle's reversals, the axis standing up with the guide's breakaway (20 N over its 15 N
/// Coulomb level, Stribeck speed 10 mm/s) and the motor's (0.03 over 0.02 N m) on: it expects the friction the machine's
/// own model takes of the torque at the machine's state (`motor.m.torque_friction`), so the bristles that hold the
/// carriage in the dwell and let it go behind the plan are expected as they act. Measured (17 November 2026) over the
/// reversals (the plan below a tenth of its top speed), where the friction reaches 0.098 N m: the torque less
/// feedforward, weight and that friction is within 0.038 N m; less the steady friction at the planned speed instead (as
/// the monitor took it before) 0.089 N m, nine tenths of the friction. What remains, 0.038, is the axis catching up with
/// the plan after it broke away behind it (at that instant the old expectation is off by as much, 0.0386 against 0.0379:
/// not friction); without friction 0.0028. So a band of 0.05 N m, half the friction, trips nothing over the cycle, where
/// the old expectation's 0.089 tripped it; a lasting extra load (a process force of twice the weight) still trips.
#[test]
fn the_torque_band_expects_the_model_s_friction_through_a_reversal() {
    let config = |friction: bool, band: f64, process: bool| {
        let mut cfg = ideal_rigid();
        for e in [
            format!("effects.guide_friction = {friction}"),
            format!("effects.motor_friction = {friction}"),
            "effects.motor_stiction = true".into(),
            "geometry.incline_deg = 90.0".into(),
            "drive.torque_feedforward_model = \"inertia\"".into(),
            "effects.drive_monitoring = true".into(),
            format!("drive.torque_band = {:?}", band / cfg.f64("drive.peak_torque_nm").unwrap()),
            format!("effects.process_force = {process}"),
            format!("process.force_x_n = {:?}", 2.0 * 4.0 * G),
        ] {
            cfg.set_text(&e).unwrap();
        }
        cfg
    };
    // Over the reversals (the plan below a tenth of its top speed of 250 rad/s), the most the torque is off by with the
    // model's friction at the state and with the steady friction at the planned speed, and the most friction there.
    let reversals = |friction: bool| {
        let mut sim = Sim::new(&ENTRY, &config(friction, 100.0, false)).unwrap();
        let at = sim.machine.signal_infos().iter().position(|s| s.id == "motor.m.torque_friction").unwrap();
        sim.run(0.5, |_| {});
        sim.command(sim_components::Command::StartCycle).unwrap();
        let (mut off, mut signals) = ([0.0f64; 3], Vec::new());
        while sim.time() < 3.5 {
            sim.step();
            let d = &sim.control.drives[0];
            if d.vel_set.abs() > 0.1 * 250.0 {
                continue;
            }
            signals.clear();
            sim.machine.signals(&sim.state, &[d.torque], &mut signals);
            let mut steady = [0.0];
            sim.machine.steady_friction(sim.control.planned_pos(), &sim.control.set_vel, &mut steady);
            let rest = d.torque - d.torque_ff - d.torque_hold;
            for (o, v) in off.iter_mut().zip([rest - signals[at], rest - steady[0], signals[at]]) {
                *o = o.max(v.abs());
            }
        }
        off
    };
    let (on, without) = (reversals(true), reversals(false));
    assert!(on[0] < 0.45 * on[2] && on[1] > 0.85 * on[2] && without[0] < 0.005, "{on:?} {without:?}");
    for (band, process, trips) in [(0.05, false, false), (0.05, true, true)] {
        let mut sim = Sim::new(&ENTRY, &config(true, band, process)).unwrap();
        sim.run(0.5, |_| {});
        sim.command(sim_components::Command::StartCycle).unwrap();
        sim.run(3.0, |_| {});
        let fault = sim.control.fault.clone();
        let tripped = fault.as_ref().is_some_and(|f| f.monitor == sim_components::fault::Monitor::TorqueBand);
        assert_eq!(tripped, trips, "{fault:?}");
    }
}

/// Fieldbus jitter against a hand calculation. Each frame takes the delay of 1 cycle plus j more, j drawn evenly from
/// 0 to N; the drive uses the newest frame that has arrived. So the frame it uses is older than the delay by more
/// than i cycles only if each of the frames i + 1 cycles late or less has not arrived: P(more than i) =
/// prod over k = 0..i of (N - k) / (N + 1). N = 1: 0 or 1 cycle late, 1/2 each. N = 2: 0, 1 and 2 cycles with 1/3, 4/9
/// and 2/9. At a constant motor speed w = 1 m/s * 5 / 0.02 m = 250 rad/s, a frame c cycles old is w c 1 ms = 0.25 c rad
/// behind, so the RMS of the position setpoint against that without jitter is 0.25 rad sqrt(E[c^2]): sqrt(1/2) * 0.25 =
/// 0.1768 rad for N = 1, sqrt(4/3) * 0.25 = 0.2887 rad for N = 2. The ~600 cruise cycles are a sample of this, so 5 %.
#[test]
fn a_fieldbus_jitter_spreads_the_setpoints_by_the_hand_calculated_rms() {
    let setpoints = |on: bool, jitter: usize| {
        let mut cfg = ideal_rigid();
        for e in [
            "effects.fieldbus_delay = true".to_string(),
            format!("effects.fieldbus_jitter = {on}"),
            format!("profile.fieldbus_jitter_cycles = {jitter}"),
        ] {
            cfg.set_text(&e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
        let mut out = Vec::new();
        sim.run(1.5, |s| {
            if s.step % 16 == 0 {
                out.push((s.control.drives[0].pos_set, s.control.drives[0].vel_set));
            }
        });
        out
    };
    let plain = setpoints(false, 3);
    for (jitter, shares, rms) in [
        (1, vec![0.5, 0.5], 0.5f64.sqrt() * 0.25),
        (2, vec![1.0 / 3.0, 4.0 / 9.0, 2.0 / 9.0], (4.0f64 / 3.0).sqrt() * 0.25),
    ] {
        let late = setpoints(true, jitter);
        let mut counts = vec![0.0; jitter + 1];
        let (mut sum, mut n) = (0.0, 0.0);
        for i in jitter + 1..plain.len() {
            // A cruise: the frames that can be used here all at 250 rad/s.
            if plain[i - jitter - 1..=i].iter().all(|(_, v)| (v - 250.0).abs() < 1e-6) {
                let behind = plain[i].0 - late[i].0;
                let cycles = (behind / 0.25).round();
                assert!(
                    (behind - 0.25 * cycles).abs() < 1e-9 && (0.0..=jitter as f64).contains(&cycles),
                    "{behind} rad behind"
                );
                counts[cycles as usize] += 1.0;
                (sum, n) = (sum + behind * behind, n + 1.0);
            }
        }
        let measured = (sum / n).sqrt();
        assert!(
            n > 500.0 && (measured - rms).abs() < 0.05 * rms,
            "N = {jitter}: RMS {measured} rad over {n} cycles, by hand {rms}"
        );
        for (count, share) in counts.iter().zip(&shares) {
            assert!(
                (count / n - share).abs() < 0.05,
                "N = {jitter}: shares {:?}, by hand {shares:?}",
                counts.iter().map(|c| c / n).collect::<Vec<_>>()
            );
        }
    }
    // Switched on with no cycles of jitter, the setpoints are those with the switch off.
    assert!(setpoints(true, 0) == plain);
}

/// A second input shaper against the ZVD residual by hand. A machine with two undamped modes, at 25 and 62 Hz (the
/// two-motor machine has its belt mode near the first and its sweep one near the second): each is set swinging by the setpoint
/// acceleration a(t), and what it keeps swinging with after the move is |sum of a(t) e^(-j w t) dt| / w. A ZVD shaper
/// with no damping (K = 1, copies at 0, T/2 and T, T = 1 / f_s, weights 1 : 2 : 1) multiplies that by
/// |H| = (1 + cos(w T / 2)) / 2 = cos^2(pi f / (2 f_s)). One shaper at 25 Hz: 0 at 25 Hz, cos^2(pi 62 / 50) = 0.5314
/// at 62 Hz. One at 62 Hz: cos^2(pi 25 / 124) = 0.6503 at 25 Hz. Both convolved: the product, 0 at both. The move is
/// 0.75 m: a jerk-limited move has zeros in its spectrum (at multiples of 1 / 0.8 s for 0.8 m, 25 Hz among them, where
/// the plain move starts no swing to compare with).
#[test]
fn a_second_shaper_suppresses_a_second_resonance_by_the_zvd_formula() {
    let accelerations = |shaping: bool, first: f64, second: f64| {
        let mut cfg = ideal_rigid();
        for e in [
            format!("effects.input_shaping = {shaping}"),
            format!("profile.shaper_frequency_hz = {first:?}"),
            format!("profile.shaper2_frequency_hz = {second:?}"),
            "profile.shaper_damping = 0.0".into(),
            "profile.shaper2_damping = 0.0".into(),
        ] {
            cfg.set_text(&e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.command(sim_components::Command::MoveTo(vec![0.85])).unwrap();
        let mut out = Vec::new();
        sim.run(1.5, |s| {
            if s.step % 16 == 1 {
                out.push(s.control.set_acc[0]);
            }
        });
        // The setpoint has arrived, with both shapers: the move ends at rest on the target.
        assert!(
            (sim.control.set_pos[0] - 0.85).abs() < 1e-12 && sim.control.set_acc[0] == 0.0,
            "{} m",
            sim.control.set_pos[0]
        );
        out
    };
    let swing = |acc: &[f64], f: f64| {
        let w = std::f64::consts::TAU * f;
        let (c, s) = acc.iter().enumerate().fold((0.0, 0.0), |(c, s), (n, a)| {
            (c + a * (w * n as f64 * 1e-3).cos(), s + a * (w * n as f64 * 1e-3).sin())
        });
        c.hypot(s) * 1e-3 / w
    };
    let plain = accelerations(false, 25.0, 0.0);
    let left = |acc: &[f64], f: f64| swing(acc, f) / swing(&plain, f);
    let (at_25, at_62, both) =
        (accelerations(true, 25.0, 0.0), accelerations(true, 62.0, 0.0), accelerations(true, 25.0, 62.0));
    println!(
        "left: shaper at 25 Hz {:.4} / {:.4}, at 62 Hz {:.4} / {:.4}, both {:.4} / {:.4}",
        left(&at_25, 25.0),
        left(&at_25, 62.0),
        left(&at_62, 25.0),
        left(&at_62, 62.0),
        left(&both, 25.0),
        left(&both, 62.0)
    );
    assert!(swing(&plain, 25.0) > 0.0 && swing(&plain, 62.0) > 0.0);
    assert!(left(&at_25, 25.0) < 0.01 && (left(&at_25, 62.0) - 0.5314).abs() < 0.02, "one shaper at 25 Hz");
    assert!(left(&at_62, 62.0) < 0.03 && (left(&at_62, 25.0) - 0.6503).abs() < 0.02, "one shaper at 62 Hz");
    assert!(left(&both, 25.0) < 0.1 && left(&both, 62.0) < 0.1, "both shapers");
}

/// Radial load on the pulley shaft against a hand calculation. On a vertical axis the 6 kg hang on the long
/// belt section: T2 - T1 = 58.84 N. The belt as a whole keeps its length, so L1 T1 + L2 T2 stays
/// (L1 + L2) * 300 N; with L1 = 0.65 m and L2 = 1.95 m at x = 0.5 m that gives T1 = 300 - 58.84 * 0.75 and
/// T2 = 300 + 58.84 * 0.25. Both pull the shaft the same way: T1 + T2 = 600 - 58.84 * 0.5 = 570.58 N.
#[test]
fn radial_load_on_the_pulley_shaft_is_the_sum_of_both_section_tensions() {
    let m = machine(lossless_config(), &["geometry.incline_deg = 90.0"]);
    let (mut state, mut hold) = (Vec::new(), [0.0]);
    m.equilibrium(&[0.5], &mut state, &mut hold);
    let radial = signal(&m, &state, hold[0], "pulley.m.radial_load");
    assert!((radial - 570.58).abs() < 0.02, "{radial} N");
    assert!((signal(&m, &state, hold[0], "belt.2.tension") - 300.0 - 58.84 * 0.25).abs() < 0.02);
    // Level, nothing hangs on the belt, and the guide carries the weight instead.
    let level = machine(lossless_config(), &[]);
    level.equilibrium(&[0.5], &mut state, &mut hold);
    assert!((signal(&level, &state, hold[0], "pulley.m.radial_load") - 600.0).abs() < 1e-6);
    assert!(
        (signal(&level, &state, hold[0], "axis.x.guide_load") - 6.0 * G).abs() < 1e-12
            && signal(&m, &state, hold[0], "axis.x.guide_load").abs() < 1e-12
    );
}

/// Hard stops against a hand calculation. The motor pushes the carriage into the stop at x = 0 with 0.1 N m,
/// which is 0.1 * 5 / 0.02 = 25 N; a stop of 1e6 N/m gives way by 25 um. The same at the far end. Friction
/// would hold part of the force, so it is off.
#[test]
fn a_carriage_pushed_into_the_hard_stop_rests_at_the_hand_calculated_depth() {
    let edit = [
        "effects.guide_friction = false",
        "effects.motor_friction = false",
        "effects.torque_ripple = false",
        "effects.tooth_meshing = false",
    ];
    // (how far beyond the end of the stroke, speed) after 2 s of pushing.
    let pushed = |m: &SingleAxis, end: f64, push: f64| {
        let (mut state, mut hold) = (Vec::new(), [0.0]);
        m.equilibrium(&[end], &mut state, &mut hold);
        simulate(m, &mut state, 2.0, |_| hold[0] + push, |_, _, _| {});
        (state[0] - end, state[3])
    };
    let m = machine(ENTRY.config(), &edit);
    for (end, push, by_hand) in [(0.0, -0.1, -25e-6), (1.0, 0.1, 25e-6)] {
        let (beyond, speed) = pushed(&m, end, push);
        assert!((beyond - by_hand).abs() < 0.01 * by_hand.abs(), "{beyond} m beyond the stroke, by hand {by_hand} m");
        assert!(speed.abs() < 1e-6, "still moving at {speed} m/s");
    }
    // Without stops nothing holds the carriage: in 2 s it is far beyond the end.
    let mut open = edit.to_vec();
    open.push("effects.hard_stops = false");
    assert!(pushed(&machine(ENTRY.config(), &open), 0.0, -0.1).0 < -1.0);
}

/// Error bands on the verdicts: with a bound on the moved mass, the band on the gearbox's peak torque is the
/// hand calculation at the low and at the high mass, and a verdict that passes with the config as it is
/// but not at a bound fails with bands.
#[test]
fn a_bound_on_the_moved_mass_gives_the_hand_calculated_band_and_fails_the_verdict_it_reaches() {
    use sim_components::analysis::{Band, bounds, verdict_bands};
    let mut cfg = ideal_rigid();
    let mass = [("mass.carriage_kg".to_string(), 3.0, 6.0)];
    // Torque is in proportion to the inertia moved. At the gearbox output, at 10 m/s^2:
    // (m + J_pulley / r^2) r a = 0.2 (m + 0.25) N m, so 0.65, 0.85 and 1.25 N m for 3, 4 and 6 kg.
    let by_hand = |m: f64| 0.2 * (m + 1.0e-4 / (0.02 * 0.02));
    let peak = |bands: Vec<Band>| bands.into_iter().find(|b| b.verdict.check == "gearbox-peak").unwrap();
    let band = peak(verdict_bands(&ENTRY, &cfg, &mass).unwrap());
    for (value, m) in [(band.low, 3.0), (band.verdict.value, 4.0), (band.high, 6.0)] {
        assert!((value - by_hand(m)).abs() < 0.02 * by_hand(m), "{value} N m with {m} kg, by hand {} N m", by_hand(m));
    }
    assert!(band.verdict.ok && band.ok);

    // A gearbox that allows 1 N m is enough for 4 kg and not for 6 kg.
    cfg.set_text("ratings.gearbox_max_torque_nm = 1.0").unwrap();
    let band = peak(verdict_bands(&ENTRY, &cfg, &mass).unwrap());
    assert!(band.verdict.ok && !band.ok, "{band:?}");
    // Without bounds the band is the value itself.
    let alone = peak(verdict_bands(&ENTRY, &cfg, &[]).unwrap());
    assert!(alone.ok && (alone.low, alone.high) == (alone.verdict.value, alone.verdict.value));

    // The bounds of a config are read from its [bounds]; one on a value the config does not have is refused.
    assert!(bounds(&ENTRY.config()).unwrap().contains(&("friction_x.coulomb_n".to_string(), 10.0, 20.0)));
    let typo = Config::parse(&ENTRY.default_config.replace("\n[bounds]", "\n[bounds]\nmass.cariage_kg = [3.0, 5.0]\n"))
        .unwrap();
    assert_eq!(bounds(&typo).unwrap_err().detail(), "mass.cariage_kg");
}

/// A float key written without a point (`carriage_kg = 4`) is the float 4.0 of the built-in config, not a count: the
/// config is the same, its bounds may be fractions, `--set` takes 4.5, and a bounded value is not rounded. A real count
/// (`sim.substeps`) stays an integer, and the file's own text is not what changed (the app's save compares by number).
#[test]
fn a_float_key_written_whole_is_not_a_count() {
    use sim_components::analysis::{bounds, set_bounded};
    use sim_components::{load_config, set_config_text};
    let whole = ENTRY.default_config.replace("carriage_kg = 4.0", "carriage_kg = 4");
    assert_ne!(whole, ENTRY.default_config);
    let mut cfg = load_config(&ENTRY, &whole).unwrap();
    assert_eq!(cfg, ENTRY.config());
    let raw = Config::parse(&whole).unwrap();
    assert!(cfg.same_as(&raw) && raw != cfg);
    assert!(cfg.get("sim.substeps").unwrap().is_integer());
    set_config_text(&ENTRY, &mut cfg, "mass.carriage_kg=4.5").unwrap();
    assert_eq!(cfg.f64("mass.carriage_kg").unwrap(), 4.5);
    // Hand calculation: the band [3.5, 5] around 4 is a fraction, which a count would refuse; set_bounded keeps 3.5.
    let banded = whole.replace("\n[bounds]", "\n[bounds]\nmass.carriage_kg = [3.5, 5]\n");
    let mut cfg = load_config(&ENTRY, &banded).unwrap();
    assert!(bounds(&cfg).unwrap().contains(&("mass.carriage_kg".to_string(), 3.5, 5.0)));
    set_bounded(&mut cfg, "mass.carriage_kg", 3.5).unwrap();
    assert_eq!(cfg.f64("mass.carriage_kg").unwrap(), 3.5);
}

/// A table set as a whole is checked key by key, as a file's keys are: a misspelt one is refused with the nearest key.
#[test]
fn a_table_set_as_a_whole_has_its_keys_checked() {
    use sim_components::{config_hint, set_config_text};
    let mut cfg = ENTRY.config();
    let err = set_config_text(&ENTRY, &mut cfg, "start={pose=[0.1], typo_key=5}").unwrap_err();
    assert_eq!((err.key(), err.detail()), ("error-config-unknown", "start.typo_key"));
    let err = set_config_text(&ENTRY, &mut cfg, "start={pos=[0.1]}").unwrap_err();
    assert!(matches!(config_hint(&ENTRY, &cfg, &err), Some(sim_core::ConfigHint::Nearest(p)) if p == "start.pose"));
    assert_eq!(cfg, ENTRY.config());
    set_config_text(&ENTRY, &mut cfg, "start={pose=[0.2]}").unwrap();
    assert_eq!(cfg.f64s("start.pose").unwrap(), [0.2]);
}

/// A speed or torque setpoint that is NaN or infinite is refused (it would latch in the drive's filters), and the
/// drive stays as it was, finite.
#[test]
fn a_non_finite_setpoint_is_refused() {
    use sim_components::DriveMode;
    let mut sim = Sim::new(&ENTRY, &ENTRY.config()).unwrap();
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for mode in [DriveMode::Torque(bad), DriveMode::Velocity(bad)] {
            assert_eq!(sim.set_drive_mode(0, mode).unwrap_err().key, "error-setpoint-not-finite");
        }
    }
    for _ in 0..50 {
        sim.step();
    }
    assert!(sim.state.iter().all(|x| x.is_finite()) && sim.control.drives[0].mode() == DriveMode::Position);
    sim.set_drive_mode(0, DriveMode::Torque(0.1)).unwrap();
}

/// The optimiser finds a shorter cycle that still passes every verdict, and refuses a cycle that fails
/// one to begin with.
#[test]
fn the_optimiser_shortens_the_cycle_within_the_verdicts() {
    use sim_components::analysis::{optimise_cycle, verdicts};
    let cfg = ENTRY.config();
    let found = optimise_cycle(&ENTRY, &cfg, 14).unwrap();
    assert!(
        found.runs <= 14 && found.after.duration < 0.95 * found.before.duration,
        "{} s to {} s",
        found.before.duration,
        found.after.duration
    );
    // The settings it reports give that cycle, and the cycle passes.
    let mut faster = cfg.clone();
    for (path, _, after) in &found.changes {
        faster.set_text(&format!("{path} = {after}")).unwrap();
    }
    assert!(!found.changes.is_empty());
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &faster).unwrap()).unwrap();
    assert!(
        (load.duration - found.after.duration).abs() < 1e-9 && verdicts(&faster, &load).unwrap().iter().all(|v| v.ok)
    );
    assert!(load.dwell_error_peak <= cfg.f64("ratings.settling_tolerance_m").unwrap());

    // With a tolerance no machine meets, the cycle as configured fails and there is nothing to start from; the refusal
    // names the check (before, it said "fails a verdict" for that and for a screen of the axis limits alike).
    let mut strict = cfg.clone();
    strict.set_text("ratings.settling_tolerance_m = 1.0e-9").unwrap();
    let refused = optimise_cycle(&ENTRY, &strict, 14).unwrap_err();
    assert_eq!((refused.key(), refused.detail()), ("error-cycle-fails-already", "settling"), "{refused:?}");
}

/// The robust optimiser steps back to the fastest setting that passes in the error bands. With one bound, the payload
/// between 2 and 20 kg, each setting judged in the bands costs 2 * 1 + 1 = 3 cycles. The 14 cycles of search on the
/// config as written accept velocity x1.5 (375 rad/s at the motor: above its rated 314 rad/s, within its maximum 420
/// rad/s, which the search may use since 14 November), then acceleration x1.5, then jerk x1.5. The fastest leaves the
/// belt slack with 20 kg on (24 kg at 15 m/s^2 pull 360 N against the 300 N pretension), the cycle as configured does
/// not (so nothing is excused), the step before the last (acceleration x1.5) leaves it slack too, and the one before that
/// (velocity x1.5 alone, 10 m/s^2) passes: four settings judged, 12 cycles, two steps back. The nominal search has no
/// robust part, and its result fails in the bands where the robust one passes.
#[test]
fn the_robust_optimiser_steps_back_to_the_fastest_setting_that_passes_in_the_bands() {
    use sim_components::analysis::{
        OptimiseOptions, Optimised, bounds, optimise_cycle, optimise_cycle_with, verdict_bands,
    };
    let mut cfg = ENTRY.config();
    cfg.set_text("bounds = { mass = { payload_kg = [2.0, 20.0] } }").unwrap();
    let nominal = optimise_cycle(&ENTRY, &cfg, 14).unwrap();
    let found =
        optimise_cycle_with(&ENTRY, &cfg, &OptimiseOptions { max_runs: 14, robust: true, pareto: false, worst: false })
            .unwrap();
    let robust = found.robust.clone().unwrap();
    assert_eq!(
        (robust.nominal_fails.as_slice(), robust.excused.len(), robust.steps_back, robust.runs),
        (["belt-least-tension"].as_slice(), 0, 2, 12),
        "{robust:?}"
    );
    assert!(
        nominal.robust.is_none() && robust.nominal_duration == nominal.after.duration,
        "{} s",
        robust.nominal_duration
    );
    assert!(
        found.after.duration > nominal.after.duration && found.after.duration < found.before.duration,
        "{} s to {} s",
        found.before.duration,
        found.after.duration
    );
    let applied = |found: &Optimised| {
        let mut out = cfg.clone();
        for (path, _, after) in &found.changes {
            out.set_text(&format!("{path} = {after}")).unwrap();
        }
        out
    };
    let passes = |cfg: &Config| verdict_bands(&ENTRY, cfg, &bounds(cfg).unwrap()).unwrap().iter().all(|b| b.ok);
    assert!(passes(&applied(&found)) && !passes(&applied(&nominal)));
}

/// The optimiser judged at the worst corner steps back to a setting that passes there, where the bands pass the fastest.
/// Two bounds, the belt's pretension 270 to 300 N and the payload 2 to 14 kg: each alone keeps the belt taut at the
/// fastest setting of the 14 cycles of search (the bands pass it; 4.3 N left with 14 kg), both at once, low pretension
/// and heavy payload, do not. With two bounds a worst-corner search runs the cycle as configured and each bound alone at
/// its low and high bound (2 * 2 + 1 = 5) and then corners, of which there are 2^2 = 4: 9 cycles at most. The search
/// took three steps (velocity x1.5, above the motor's rated speed since 14 November, acceleration x1.5, jerk x1.5);
/// judged are the fastest (5 + 4: its verdicts' sign corners are all four, one of them leaves the belt slack
/// and the search stops there; three of the four and 26 cycles in all before 24 December, which had fewer checks), the cycle as configured (5 + 4, whole, to find what it fails itself: nothing), then the
/// accepted steps from the fastest down (`fastest_passing`): step 2 (5 + 4, passes: 35.8 N left at the corner): 9 + 9 +
/// 9 = 27 cycles, the result step 2, one step back (the bisection before 17 November judged step 1 too: 35 cycles).
/// (Before 14 November the search took velocity x1.2 and the payload's bound was 18 kg, which leaves the belt slack
/// alone at x1.5.) The bands' result fails `verdict_worst`, this
/// one passes it.
#[test]
fn the_optimiser_at_the_worst_corner_steps_back_to_a_setting_that_passes_there() {
    use sim_components::analysis::{OptimiseOptions, Optimised, bounds, optimise_cycle_with, verdict_worst};
    let mut cfg = ENTRY.config();
    cfg.set_text("bounds = { belt = { pretension_n = [270.0, 300.0] }, mass = { payload_kg = [2.0, 14.0] } }").unwrap();
    let options = OptimiseOptions { max_runs: 14, robust: true, pareto: false, worst: false };
    let bands = optimise_cycle_with(&ENTRY, &cfg, &options).unwrap();
    let worst = optimise_cycle_with(&ENTRY, &cfg, &OptimiseOptions { worst: true, ..options }).unwrap();
    let (in_bands, at_worst) = (bands.robust.clone().unwrap(), worst.robust.clone().unwrap());
    assert!(in_bands.nominal_fails.is_empty() && in_bands.steps_back == 0 && !in_bands.worst, "{in_bands:?}");
    assert_eq!(
        (at_worst.nominal_fails.as_slice(), at_worst.excused.len(), at_worst.steps_back, at_worst.runs, at_worst.worst),
        (["belt-least-tension"].as_slice(), 0, 1, 27, true),
        "{at_worst:?}"
    );
    assert!(
        worst.after.duration > bands.after.duration && worst.after.duration < worst.before.duration,
        "{} s, {} s in the bands",
        worst.after.duration,
        bands.after.duration
    );
    let applied = |found: &Optimised| {
        let mut out = cfg.clone();
        for (path, _, after) in &found.changes {
            out.set_text(&format!("{path} = {after}")).unwrap();
        }
        out
    };
    let passes =
        |cfg: &Config| verdict_worst(&ENTRY, cfg, &bounds(cfg).unwrap()).unwrap().0.iter().all(|w| w.verdict.ok);
    assert!(passes(&applied(&worst)) && !passes(&applied(&bands)));
}

/// Energy against cycle time (`sim-cli optimise --pareto`). The 0.8 m moves cannot reach 1 m/s at these accelerations:
/// each is a jerk-limited triangle that peaks where v^2/a + v a/j = d, at 0.88944 m/s with a = 1 m/s^2 and 0.63121 m/s
/// with 0.5 m/s^2 (j = 100 m/s^3; v above a^2/j, so a is reached). Each of the cycle's two stops gives back 1/2 m v^2,
/// m = 6.125 kg (carriage, pulley and rotor through radius and ratio, as above): 2.4228 J and 1.2202 J, less the copper
/// loss on the way (4 Ohm * (0.0245 N m s^2/m * 1 m/s^2 / 0.45 N m/A)^2 = 0.012 W over the 0.9 s of a stop: 0.01 J). So
/// the lower acceleration gives back 2 * 1.2026 = 2.405 J less per cycle, within 2 %. With the DC link at 4.7 uF the
/// braking resistor burns all but 0.062 J of each stop, which the supply gives again at the next start: the energy from
/// the supply falls by as much over the rectifier's efficiency 0.98 (it draws 1 / 0.98 from the line for each joule it
/// puts into the DC link), within 3 % (the copper loss of the starts falls too, some 0.03 J).
#[test]
fn a_lower_acceleration_takes_the_hand_calculated_braking_energy_less_from_the_supply() {
    use sim_components::analysis::link_energy;
    let run = |a: f64| {
        let mut cfg = ideal_rigid();
        for e in [
            "effects.dc_link = true".to_string(),
            "ratings.dc_link_capacitance_uf = 4.7".into(),
            format!("axis.x.max_acceleration_m_s2 = {a:?}"),
        ] {
            cfg.set_text(&e).unwrap();
        }
        let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
        (load.motors[0].energy_regenerated, link_energy(&cfg, &load))
    };
    // The peak speed of the triangle: v^2 + (a^2/j) v - a d = 0.
    let kinetic = |a: f64| {
        let (j, d) = (100.0, 0.8);
        let v: f64 = (-a * a / j + (a.powi(4) / (j * j) + 4.0 * a * d).sqrt()) / 2.0;
        0.5 * 6.125 * v * v
    };
    assert!((kinetic(1.0) - 2.4228).abs() < 1e-4 && (kinetic(0.5) - 1.2202).abs() < 1e-4);
    let ((back_fast, supply_fast), (back_slow, supply_slow)) = (run(1.0), run(0.5));
    for (back, a) in [(back_fast, 1.0), (back_slow, 0.5)] {
        assert!(
            back < 2.0 * kinetic(a) && back > 0.98 * 2.0 * kinetic(a),
            "{back} J fed back at {a} m/s^2, by hand {} J",
            2.0 * kinetic(a)
        );
    }
    let less = 2.0 * (kinetic(1.0) - kinetic(0.5));
    assert!(
        ((back_fast - back_slow) / less - 1.0).abs() < 0.02,
        "{} J less fed back, by hand {less} J",
        back_fast - back_slow
    );
    assert!(
        ((supply_fast - supply_slow) / (less / 0.98) - 1.0).abs() < 0.03,
        "{supply_fast} J and {supply_slow} J from the supply, by hand {} J less",
        less / 0.98
    );
}

/// With effects.thermal_warm_start a path's passes after the first start from the machine's start state, with the
/// winding at the rise the pass before settled it at (a winding's settled rise depends on its current alone, so the second
/// pass starts at the cold pass's settled rise and the warm start ends there). That pass is the one a fresh machine runs
/// whose winding is put at that rise once its drives hold it at rest: the same figures to the bit, as nothing of the
/// first pass (the carriage's ringing, the loops' integrators) carries over. A machine whose winding starts at that rise
/// by its config (`motor.start_temperature_rise_k`) differs by 5e-8 of the RMS torque: its current loop held the load
/// with the warm winding's resistance from the start.
#[test]
fn a_warm_path_pass_starts_from_the_machines_start_state() {
    use sim_components::analysis::{CycleLoad, analyse_trajectory};
    let cfg = ENTRY.config();
    assert!(cfg.bool("effects.thermal_warm_start").unwrap() && cfg.bool("effects.winding_heating").unwrap());
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    let (mut tool, mut speed) = (vec![0.0], vec![0.0]);
    sim.machine.tool_state(&sim.state, &mut tool, &mut speed);
    let path = vec![(0.0, tool.clone()), (0.4, vec![tool[0] + 0.3]), (0.8, tool.clone())];
    let warm = analyse_trajectory(&mut sim, path.clone()).unwrap();
    assert_eq!(warm.warm_start.as_ref().map(|w| w.passes), Some(1), "{:?}", warm.warm_start);
    let mut cold = cfg.clone();
    cold.set_text("effects.thermal_warm_start = false").unwrap();
    let rise = analyse_trajectory(&mut Sim::new(&ENTRY, &cold).unwrap(), path.clone()).unwrap().motors[0].winding_rise;
    let mut fresh = Sim::new(&ENTRY, &cold).unwrap();
    fresh.control.drives[0].temperature_rise = rise;
    let second = analyse_trajectory(&mut fresh, path.clone()).unwrap();
    let figures =
        |l: &CycleLoad| (l.motors[0].rms_torque, l.motors[0].winding_rise, l.tracking_error_peak, l.path_error_peak);
    assert_eq!(figures(&warm), figures(&second));
}

/// The energy from the supply (`link_energy`, from the drives' sums) against the DC link's own books (the energy
/// budget): what the rectifier or line module drew from the line, less what the mains got back and what the capacitors
/// hold more at the end. With the DC link and the regenerative supply (efficiency 0.98 both ways, the line module's loss
/// counted on both) and with the DC link alone (the rectifier's loss on what it draws).
#[test]
fn the_supply_energy_closes_with_the_dc_links_books() {
    use sim_components::analysis::link_energy;
    for regenerative in [true, false] {
        let mut cfg = ideal_rigid();
        for e in [
            "effects.dc_link = true".to_string(),
            format!("effects.regenerative_supply = {regenerative}"),
            "ratings.dc_link_capacitance_uf = 4.7".into(),
        ] {
            cfg.set_text(&e).unwrap();
        }
        let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
        let budget = load.budget.as_ref().unwrap();
        let row = |id: &str| budget.rows.iter().filter(|r| r.id == id).map(|r| r.energy).sum::<f64>();
        let books = budget.supply - row("mains") - row("capacitors");
        let ours = link_energy(&cfg, &load);
        assert!(row("line_module") > 0.0 && (row("mains") > 0.0) == regenerative, "{:?}", budget.rows);
        assert!((ours - books).abs() < 1e-6 * books.abs(), "{regenerative}: {ours} J against the books' {books} J");
    }
}

/// The front of `sim-cli optimise --pareto` on the default config: the settings of the search that pass, and the
/// slower ones of the sweep (the six of them come on top of the 14 cycles of search). No row is beaten by another in
/// cycle time, energy and peak utilisation at once, fastest first; it reaches below the cycle as configured (the
/// sweep) and up to the result.
#[test]
fn every_row_of_the_energy_front_is_beaten_by_no_other() {
    use sim_components::analysis::{OptimiseOptions, optimise_cycle_with};
    let found = optimise_cycle_with(
        &ENTRY,
        &ENTRY.config(),
        &OptimiseOptions { max_runs: 14, robust: false, pareto: true, worst: false },
    )
    .unwrap();
    assert!(found.runs <= 14 + 6 && found.front.len() >= 3, "{} runs, {:?}", found.runs, found.front);
    let figures = |p: &sim_components::analysis::FrontPoint| [p.duration, p.energy, p.utilisation];
    for p in &found.front {
        for q in &found.front {
            let beats = figures(q).iter().zip(figures(p)).all(|(x, y)| *x <= y) && figures(q) != figures(p);
            assert!(!beats, "{q:?} beats {p:?}");
        }
    }
    assert!(found.front.windows(2).all(|w| w[0].duration <= w[1].duration));
    assert!(
        found.front[0].duration == found.after.duration && found.front.last().unwrap().duration > found.before.duration,
        "{:?}",
        found.front
    );
}

/// A drive trace of the axis going to the far end and back, one row per millisecond as a run writes it,
/// with measurement noise on torque, speed and angle of the standard deviations `levels` (`NOISE`).
fn noisy_trace(cfg: &Config, noise: &mut Noise, levels: [f64; 3]) -> Trace {
    let mut sim = Sim::new(&ENTRY, cfg).unwrap();
    let mut trace = Trace::default();
    for target in [0.9, 0.1] {
        sim.command(sim_components::Command::MoveTo(vec![target])).unwrap();
        for _ in 0..1300 {
            trace.record(&sim);
            sim.run(1e-3, |_| {});
        }
    }
    let m = &mut trace.motors[0];
    for row in 0..m.torque.len() {
        m.torque[row] += levels[0] * noise.next();
        m.speed[row] += levels[1] * noise.next();
        m.angle[row] += levels[2] * noise.next();
    }
    trace
}

/// The test noise: torque 0.005 N m (about 1 % of the peak), speed 0.1 rad/s (0.04 % of the top speed), angle 1e-5 rad.
const NOISE: [f64; 3] = [0.005, 0.1, 1e-5];

/// Fitting: measurements of a machine that is 1.5 kg heavier than the config, with 1.4 times the Coulomb
/// friction, 1.3 times the viscous friction and 0.7 times the belt stiffness, with noise on them, are
/// fitted against the unchanged config. The fit has to find these within its own error bands.
#[test]
fn the_fit_recovers_changed_masses_friction_and_belt_stiffness_from_noisy_measurements() {
    let coulomb = ["friction_x.coulomb_n", "friction_x.stiction_n", "motor.friction_coulomb_nm"];
    let viscous = ["friction_x.viscous_n_s_m", "motor.friction_viscous_nm_s_rad"];
    let scale = |cfg: &mut Config, paths: &[&str], factor: f64| {
        for path in paths {
            cfg.set_text(&format!("{path} = {:?}", cfg.f64(path).unwrap() * factor)).unwrap();
        }
    };
    let mut truth = sim_core::testkit::by_hand(ENTRY.config());
    scale(&mut truth, &["mass.carriage_kg", "mass.payload_kg"], 1.25);
    scale(&mut truth, &coulomb, 1.4);
    scale(&mut truth, &viscous, 1.3);
    scale(&mut truth, &["belt.stiffness_ea_n"], 0.7);
    let trace = noisy_trace(&truth, &mut Noise(1), NOISE);

    // Stage 1, the rigid values. The lumped mass of the config: 6 kg plus pulley, rotor and belt.
    let mut cfg = sim_core::testkit::by_hand(ENTRY.config());
    let fit = fit_rigid(&ENTRY, &cfg, &trace).unwrap()[0].clone().unwrap();
    let m_total = 6.0 + (1.0e-4 + 25.0 * 0.3e-4 + 0.1 * 2.6 * 0.02 * 0.02) / (0.02 * 0.02);
    assert!((fit.config[0] - m_total).abs() < 0.03 * m_total, "config mass {} kg, by hand {m_total} kg", fit.config[0]);
    let errors = [fit.error[0], fit.error[1] / fit.config[1], fit.error[2] / fit.config[2], fit.error[3]];
    let found = [
        fit.fitted[0] - fit.config[0],
        fit.fitted[1] / fit.config[1],
        fit.fitted[2] / fit.config[2],
        fit.fitted[3] - fit.config[3],
    ];
    // Mass in kg, friction as factors, and no constant force on a level axis. Within three standard errors, which hold
    // the noise alone (`identify::difference_share`; on the config's own trace with this noise they cover it, see
    // `the_fit_s_errors_cover_its_noise`), and what the rigid model mixes up between the values of a machine that differs
    // from the config (the gearbox's losses, the softer belt): 5 % of the mass's change, 0.02 on the friction's factors.
    // Without noise (16 November 2026) the first pass found + 1.570 kg, × 1.321 and × 1.388.
    for (q, (expected, model)) in [(1.5, 0.075), (1.3, 0.02), (1.4, 0.02), (0.0, 0.0)].into_iter().enumerate() {
        assert!(
            (found[q] - expected).abs() < 3.0 * errors[q] + model,
            "value {q}: {} ± {}, expected {expected}",
            found[q],
            errors[q]
        );
    }
    // The bands are narrow enough to be of use: 1 % of the mass, 2 % of the friction.
    assert!(errors[0] < 0.01 * fit.fitted[0] && errors[1] < 0.02 && errors[2] < 0.02, "{errors:?}");

    // The changes as the command line advises them, then a second pass. Through the gearbox's losses a
    // wrong friction looks a little like mass and the other way round; the second pass takes that out.
    let apply = |cfg: &mut Config, fit: &sim_components::identify::AxisFit| {
        cfg.set_text(&format!(
            "mass.carriage_kg = {:?}",
            cfg.f64("mass.carriage_kg").unwrap() + fit.fitted[0] - fit.config[0]
        ))
        .unwrap();
        scale(cfg, &viscous, fit.fitted[1] / fit.config[1]);
        scale(cfg, &coulomb, fit.fitted[2] / fit.config[2]);
    };
    apply(&mut cfg, &fit);
    let second = fit_rigid(&ENTRY, &cfg, &trace).unwrap()[0].clone().unwrap();
    apply(&mut cfg, &second);
    let (mass, drag, dry) =
        (cfg.f64("mass.carriage_kg").unwrap() + 2.0, cfg.f64(viscous[0]).unwrap(), cfg.f64(coulomb[0]).unwrap());
    // Two standard errors of the first pass, and for the friction 0.02 more: the belt is still the config's, stiffer than
    // the machine's (stage 2 fits it), and the second pass lands at 7.4997 kg, 25.99 N s/m and 21.31 N (1.5 % high).
    assert!((mass - 7.5).abs() < 2.0 * errors[0], "carriage and payload {mass} kg, in truth 7.5 kg ± {}", errors[0]);
    assert!(
        (drag / 26.0 - 1.0).abs() < 2.0 * errors[1] + 0.02 && (dry / 21.0 - 1.0).abs() < 2.0 * errors[2] + 0.02,
        "viscous {drag} N s/m of 26, Coulomb {dry} N of 21"
    );

    // Stage 2, the stiffness, from a frequency sweep of the measured machine with 2 % noise on its gains,
    // against the sweep of the config with the masses now right. The torque has to be large enough to
    // break the friction loose; the gearbox's play then lowers the dip, in both sweeps alike.
    let frequencies = log_spaced(50.0, 130.0, 40);
    let mut noise = Noise(2);
    let mut measured = frequency_sweep(&ENTRY, &truth, 0, &frequencies, 1.5).unwrap();
    measured.iter_mut().for_each(|p| p.gain *= 1.0 + 0.02 * noise.next());
    let (config, fitted) = (
        resonance(&frequency_sweep(&ENTRY, &cfg, 0, &frequencies, 1.5).unwrap()).unwrap(),
        resonance(&measured).unwrap(),
    );
    // By hand for the config: belt sections of 0.25 m and 2.35 m and the gearbox in series, 7.5 kg on them.
    // The play makes the spring softer than that, so the dip lies lower, but not by much.
    let k = 1.0 / (1.0 / (5.0e5 * (1.0 / 0.25 + 1.0 / 2.35)) + 0.02 * 0.02 / 1.0e4);
    let by_hand = f64::sqrt(k / 7.5) / std::f64::consts::TAU;
    assert!(
        config.frequency < by_hand && config.frequency > 0.85 * by_hand,
        "dip at {} Hz, by hand {by_hand} Hz",
        config.frequency
    );
    let stiffness = (fitted.frequency / config.frequency).powi(2);
    let band = 2.0 * stiffness * fitted.frequency_error / fitted.frequency;
    // The belt is not the only spring: with the gearbox in series, 0.7 on the belt is 0.72 on the whole.
    assert!(
        (stiffness - 0.7).abs() < 3.0 * band && band < 0.03,
        "stiffness factor {stiffness} ± {band}, belt in truth 0.7"
    );
    assert!(fitted.damping > 0.03 && fitted.damping < 0.3, "damping {}", fitted.damping);
}

/// The top speed of the time-optimal plan on the single axis whose motor may turn at 314 rad/s: 314 * 0.02 m / 5 =
/// 1.256 m/s less the 1 % the plan keeps back for the loops' following (`path::SPEED_KEPT`), 1.2434 m/s.
const TOP: f64 = 0.99 * 314.0 * 0.02 / 5.0;

/// Time-optimal timing against a hand calculation: on a straight line the motor gives its share of the peak
/// torque (0.8 of 0.5 N m) until it turns at its rated speed (less 1 %, `TOP`), and the same to brake. The acceleration
/// a comes and goes at the jerk limit j, which adds a / j: distance / v + v / a + a / j. With a jerk limit of
/// 1e5 m/s^3 that is 0.72 s, 0.16 ms more than without one. With the config's 100 m/s^3 a ramp to
/// v = 1.243 m/s is over before the acceleration reaches the 16.3 m/s^2 the torque allows (that takes a
/// change of speed of a^2 / j = 2.67 m/s): each ramp takes 2 sqrt(v / j) and reaches sqrt(v j) = 11.2 m/s^2,
/// so the line takes distance / v + 2 sqrt(v / j) = 0.866 s.
#[test]
fn a_time_optimal_line_takes_the_hand_calculated_time() {
    let mut cfg = ideal_rigid();
    cfg.set_text("drive.peak_torque_nm = 0.5").unwrap();
    // The motor's maximum speed at its rated speed: above it the plan would follow the torque-speed curve (limits.rs).
    cfg.set_text("drive.max_speed_rad_s = 314.0").unwrap();
    cfg.set_text("axis.x.max_jerk_m_s3 = 1.0e5").unwrap();
    // Carriage plus pulley and rotor inertia, through radius and gear ratio (as in the reference cycle).
    let m_total = 4.0 + (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02);
    let (a, v, dist) = (0.8 * 0.5 * 5.0 / 0.02 / m_total, TOP, 0.8);
    let by_hand = dist / v + v / a + a / 1e5;
    let line = [sim_components::path::Piece::Line(vec![0.9])];
    let duration = |cfg: &Config| {
        let points = Sim::new(&ENTRY, cfg).unwrap().plan_path(&line, true).unwrap();
        // To the last bit or the one before it: the end is the start plus the length of the line.
        assert!((points[points.len() - 1].1[0] - 0.9).abs() < 1e-15, "ends at {:?}", points[points.len() - 1].1);
        // The top speed and the hardest acceleration of the plan, by differences.
        let speed = points.windows(2).map(|w| (w[1].1[0] - w[0].1[0]) / 1e-3).fold(0.0, f64::max);
        let acc =
            points.windows(3).map(|w| ((w[2].1[0] - 2.0 * w[1].1[0] + w[0].1[0]) / 1e-6).abs()).fold(0.0, f64::max);
        (points[points.len() - 1].0, speed, acc)
    };
    let (time, top, hardest) = duration(&cfg);
    assert!((time - by_hand).abs() < 1.5e-3, "{time} s, by hand {by_hand} s");
    assert!(
        (top - v).abs() < 1e-3 * v && (hardest - a).abs() < 1e-3 * a,
        "{top} m/s, {hardest} m/s^2, by hand {v} m/s, {a} m/s^2"
    );
    cfg.set_text("axis.x.max_jerk_m_s3 = 100.0").unwrap();
    let (by_hand, gentler) = (dist / v + 2.0 * (v / 100.0f64).sqrt(), (v * 100.0f64).sqrt());
    let (time, top, hardest) = duration(&cfg);
    assert!((time - by_hand).abs() < 1.5e-3, "{time} s, by hand {by_hand} s");
    // The acceleration peaks for an instant, which differences over a cycle of 1 ms round off by 0.3 %.
    assert!(
        (top - v).abs() < 1e-3 * v && (hardest - gentler).abs() < 5e-3 * gentler,
        "{top} m/s, {hardest} m/s^2, by hand {v} m/s, {gentler} m/s^2"
    );
    // The plan within the axis limits (1 m/s, 10 m/s^2) is slower, and an arc needs two axes.
    cfg.set_text("drive.peak_torque_nm = 3.8").unwrap();
    let sim = Sim::new(&ENTRY, &cfg).unwrap();
    let (fast, slow) = (sim.plan_path(&line, true).unwrap(), sim.plan_path(&line, false).unwrap());
    assert!(fast[fast.len() - 1].0 < slow[slow.len() - 1].0);
    let arc = sim_components::path::parse("arc,0.9,0.5,0.5,0.5,cw").unwrap();
    assert_eq!(sim.plan_path(&arc, false).unwrap_err().key, "error-path");
}

/// The rigid single axis at 1e5 m/s^3 with the belt's ratings out of the way (at a hundred m/s^2 the carriage's pull
/// would take the slack side's room), and the motor's maximum speed at its rated 314 rad/s, so that the plan cruises
/// there (above it, it would follow the torque-speed curve; limits.rs tests that); the braking resistor's rating out of
/// the way too (braking at a hundred m/s^2 from 1.24 m/s feeds back some 700 W, beyond its 500 W).
fn ideal_rigid_quick() -> Config {
    let mut cfg = ideal_rigid();
    for e in [
        "axis.x.max_jerk_m_s3 = 1.0e5",
        "ratings.belt_min_tension_n = -1.0e6",
        "ratings.belt_max_tension_n = 1.0e6",
        "drive.max_speed_rad_s = 314.0",
        "ratings.braking_resistor_peak_w = 1.0e6",
    ] {
        cfg.set_text(e).unwrap();
    }
    cfg
}

/// The time-optimal line 0.1 -> 0.9 m on the rigid single axis: the planned duration, the top speed and the
/// acceleration up and down (the hardest of each, by differences over the 1 ms poses).
fn time_optimal_line(cfg: &Config) -> (f64, f64, f64, f64) {
    let points =
        Sim::new(&ENTRY, cfg).unwrap().plan_path(&sim_components::path::parse("line,0.9").unwrap(), true).unwrap();
    assert!((points[points.len() - 1].1[0] - 0.9).abs() < 1e-15, "ends at {:?}", points[points.len() - 1].1);
    let speed = points.windows(2).map(|w| (w[1].1[0] - w[0].1[0]) / 1e-3).fold(0.0, f64::max);
    let acc: Vec<f64> = points.windows(3).map(|w| (w[2].1[0] - 2.0 * w[1].1[0] + w[0].1[0]) / 1e-6).collect();
    (points[points.len() - 1].0, speed, acc.iter().fold(0.0, |m, a| m.max(*a)), acc.iter().fold(0.0, |m, a| m.max(-a)))
}

/// With effects.drive_current_limit the drive's maximum current limits the time-optimal plan where its torque is below
/// the motor's: 2 A through k_t 0.45 N m/A (no saturation) is 0.9 N m against the motor's 3.8 N m. Up a 30 degree
/// incline the carriage's weight along the axis, F = 4 kg * 9.80665 * 0.5 = 19.613 N, takes from the torque on the way
/// up and gives on the way down: a = (0.8 * 0.9 N m * 5 / 0.02 m -+ F) / 6.125 kg = (180 -+ 19.613) / 6.125 = 26.186 and
/// 32.590 m/s^2 (6.125 kg: the carriage, the pulley and the rotor through radius and ratio). The duration is the cruise
/// at the rated speed (`TOP`, 1.2434 m/s) plus half of each ramp: 0.8 / v + (v / a1 + a1 / j) / 2 + (v / a2 + a2 / j) /
/// 2 = 0.68649 s. Without the effect the drive does not hold its current, but "drive-peak-current" still judges the
/// rating: the plan keeps it all the same (since 15 November; before, the motor's torque limited it then). With the
/// rating left out, the motor's own 0.8 * 3.8 N m gives far more.
#[test]
fn the_drive_current_limits_the_time_optimal_acceleration_to_the_hand_calculated_one() {
    let mut cfg = ideal_rigid_quick();
    for e in ["effects.torque_saturation = false", "geometry.incline_deg = 30.0", "ratings.drive_max_current_a = 2.0"] {
        cfg.set_text(e).unwrap();
    }
    let (m_total, v, j, weight) = (4.0 + (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02), TOP, 1e5, 4.0 * G * 0.5);
    let (up, down) =
        ((0.8 * 0.45 * 2.0 * 5.0 / 0.02 - weight) / m_total, (0.8 * 0.45 * 2.0 * 5.0 / 0.02 + weight) / m_total);
    let by_hand = 0.8 / v + 0.5 * (v / up + up / j) + 0.5 * (v / down + down / j);
    assert!((up - 26.186).abs() < 1e-3 && (down - 32.590).abs() < 1e-3 && (by_hand - 0.68649).abs() < 1e-5);
    for limited in [true, false] {
        cfg.set_text(&format!("effects.drive_current_limit = {limited}")).unwrap();
        let (time, top, rising, falling) = time_optimal_line(&cfg);
        assert!((time - by_hand).abs() < 1.5e-3, "{limited}: {time} s, by hand {by_hand} s");
        assert!(
            (top - v).abs() < 1e-3 * v && (rising - up).abs() < 1e-3 * up && (falling - down).abs() < 1e-3 * down,
            "{limited}: {top} m/s, {rising} and {falling} m/s^2, by hand {v} m/s, {up} and {down} m/s^2"
        );
    }
    // The motor's own 0.8 * 3.8 N m gives far more without the drive's rating.
    cfg.set_text("ratings.drive_max_current_a = 1.0e6").unwrap();
    let (_, _, rising, _) = time_optimal_line(&cfg);
    let motor = (0.8 * 3.8 * 5.0 / 0.02 - weight) / m_total;
    assert!((rising - motor).abs() < 1e-3 * motor, "{rising} m/s^2, by hand {motor} m/s^2");
}

/// The gearbox's peak output torque rating (M2max) and the pulley's torque rating limit the time-optimal plan through
/// the transmission: the output drives the carriage and the pulley, 4 kg * 0.02 m + 1e-4 kg m^2 / 0.02 m = 0.085 N m
/// per m/s^2 (the motor's 0.0245 N m per m/s^2 less the rotor's 0.3e-4 kg m^2 * 250 rad/m, times the ratio 5). With
/// M2max 10 N m: a = 0.8 * 10 / 0.085 = 94.118 m/s^2 (the motor alone allows 0.8 * 3.8 / 0.0245 = 124.1 m/s^2); with the
/// pulley rated 8 N m below it, a = 0.8 * 8 / 0.085 = 75.294 m/s^2. Durations 0.8 / v + v / a + a / j.
#[test]
fn a_gearbox_or_pulley_rating_that_binds_limits_the_time_optimal_acceleration() {
    let mut cfg = ideal_rigid_quick();
    let (v, j) = (TOP, 1e5);
    let per_acc: f64 = 5.0 * (6.125 * 0.02 / 5.0 - 0.3e-4 * 5.0 / 0.02);
    assert!((per_acc - 0.085).abs() < 1e-12);
    for (rating, rated) in [("gearbox_max_torque_nm", 10.0), ("pulley_max_torque_nm", 8.0)] {
        // The single axis's config has no pulley rating of its own (a catalogue axis brings one): added to its text.
        if cfg.set_text(&format!("ratings.{rating} = {rated:.1}")).is_err() {
            let text = cfg.to_text().unwrap().replace(
                "[ratings]
",
                &format!(
                    "[ratings]
{rating} = {rated:.1}
"
                ),
            );
            cfg = Config::parse(&text).unwrap();
        }
        let a = 0.8 * rated / per_acc;
        let by_hand = 0.8 / v + v / a + a / j;
        let (time, _, rising, falling) = time_optimal_line(&cfg);
        assert!((time - by_hand).abs() < 1.5e-3, "{rating}: {time} s, by hand {by_hand} s");
        assert!(
            (rising - a).abs() < 1e-3 * a && (falling - a).abs() < 1e-3 * a,
            "{rating}: {rising} and {falling} m/s^2, by hand {a} m/s^2"
        );
    }
    assert!((0.8 * 10.0 / per_acc - 94.118).abs() < 1e-3 && (0.8 * 8.0 / per_acc - 75.294).abs() < 1e-3);
}

/// A lossy gearbox costs the time-optimal plan its loss: the motor gives what turns its rotor, 0.3e-4 kg m^2 * 250 rad/m =
/// 0.0075 N m per m/s^2, plus what the gearbox passes on, (0.0245 - 0.0075) / eta per m/s^2 (the output's load through
/// the ratio, driving it). With eta = 0.9 that is 0.0075 + 0.017 / 0.9 = 0.026389 N m per m/s^2, and the 0.8 * 0.5 N m
/// the motor may give accelerate the carriage at 15.158 m/s^2 (16.327 without the loss). Braking, the load drives the
/// motor and the gearbox passes eta of its torque: 0.0075 + 0.017 * 0.9 = 0.0228 N m per m/s^2, 17.544 m/s^2. The line
/// 0.1 -> 0.9 m then takes 0.8 / v + (v / a1 + a1 / j) / 2 + (v / a2 + a2 / j) / 2 = 0.71999 s at the rated speed less
/// 1 % v = 1.2434 m/s (`TOP`) and j = 1e5 m/s^3 (0.72556 s when braking was planned at 15.158 too).
#[test]
fn a_lossy_gearbox_lowers_the_time_optimal_acceleration_by_its_loss() {
    let mut cfg = ideal_rigid_quick();
    for e in ["drive.peak_torque_nm = 0.5", "effects.gearbox_efficiency = true", "gearbox.efficiency = 0.9"] {
        cfg.set_text(e).unwrap();
    }
    let (v, j, per_acc): (f64, f64, f64) = (TOP, 1e5, 0.0075 + (0.0245 - 0.0075) / 0.9);
    let (a, brake) = (0.8 * 0.5 / per_acc, 0.8 * 0.5 / (0.0075 + (0.0245 - 0.0075) * 0.9));
    let by_hand = 0.8 / v + 0.5 * (v / a + a / j) + 0.5 * (v / brake + brake / j);
    assert!((per_acc - 0.026389).abs() < 1e-6 && (a - 15.158).abs() < 1e-3 && (brake - 17.544).abs() < 1e-3);
    assert!((by_hand - 0.71999).abs() < 1e-5);
    let (time, _, rising, falling) = time_optimal_line(&cfg);
    assert!((time - by_hand).abs() < 1.5e-3, "{time} s, by hand {by_hand} s");
    assert!(
        (rising - a).abs() < 1e-3 * a && (falling - brake).abs() < 1e-3 * brake,
        "{rising} and {falling} m/s^2, by hand {a} and {brake} m/s^2"
    );
}

/// The time-optimal plan of `pieces` on the single axis: its poses at 1 ms and its duration.
fn planned(cfg: &Config, pieces: &str) -> (Vec<(f64, Vec<f64>)>, f64) {
    let points = Sim::new(&ENTRY, cfg).unwrap().plan_path(&sim_components::path::parse(pieces).unwrap(), true).unwrap();
    let duration = points[points.len() - 1].0;
    (points, duration)
}

/// Where a plan up the axis first reaches the place `at` (m), and its speed there by differences over the two cycles
/// around it.
fn speed_at(points: &[(f64, Vec<f64>)], at: f64) -> (f64, f64) {
    let k = points.iter().position(|(_, p)| p[0] >= at).unwrap();
    (points[k].1[0], (points[k + 1].1[0] - points[k - 1].1[0]) / 2e-3)
}

/// A line too short to reach the top speed, rest to rest: the motor accelerates at a = 0.8 * 0.5 N m * 5 / 0.02 m / 6.125
/// kg = 16.327 m/s^2 and brakes at the same, ramped at the jerk j = 1e5 m/s^3. A move of distance s that ramps up to a,
/// holds it for t1 and ramps down, then brakes alike, covers s = a (tau + t1) (2 tau + t1) with tau = a / j, so it takes
/// T = 2 (2 tau + t1) = tau + sqrt(tau^2 + 4 s / a); without the jerk limit (tau = 0) the bang-bang time 2 sqrt(s / a) =
/// 2 sqrt(s m r / (T_motor i)). For s = 0.05 m: 0.11084 s (the bang-bang 0.11068 s), peaking at a (tau + t1) = 0.902 m/s,
/// below the top speed.
#[test]
fn a_short_time_optimal_line_takes_the_hand_calculated_bang_bang_time() {
    let mut cfg = ideal_rigid_quick();
    cfg.set_text("drive.peak_torque_nm = 0.5").unwrap();
    let (a, s, j): (f64, f64, f64) = (0.8 * 0.5 * 5.0 / 0.02 / 6.125, 0.05, 1e5);
    let tau = a / j;
    let by_hand = tau + (tau * tau + 4.0 * s / a).sqrt();
    let peak = a * (tau + 0.5 * (-3.0 * tau + (tau * tau + 4.0 * s / a).sqrt()));
    assert!((by_hand - 0.11084).abs() < 1e-5 && (2.0 * (s / a).sqrt() - 0.11068).abs() < 1e-5 && peak < TOP);
    let (points, time) = planned(&cfg, "line,0.15");
    assert!((time - by_hand).abs() < 1.5e-3, "{time} s, by hand {by_hand} s");
    let top = points.windows(2).map(|w| (w[1].1[0] - w[0].1[0]) / 1e-3).fold(0.0, f64::max);
    assert!((top - peak).abs() < 1e-2 * peak, "{top} m/s, by hand {peak} m/s");
}

/// A hanging axis (the single axis turned upright, 90 degrees): gravity takes the carriage's weight, 4 kg * 9.80665 =
/// 39.227 N, from the motor's 0.8 * 0.5 N m * 5 / 0.02 m = 100 N on the way up and gives it on the way down, so up the
/// line 0.1 -> 0.9 m the plan speeds up at (100 - 39.227) / 6.125 = 9.922 m/s^2 and brakes at (100 + 39.227) / 6.125 =
/// 22.731 m/s^2. Its speed follows sqrt(2 a d) from the start and from the end (d the distance from them), the jerk's
/// ramps of a few 0.1 ms aside, and the top `TOP` between: at 0.05 m from the start 0.9961 m/s, in the middle 1.2434 m/s,
/// at 0.02 m before the end 0.9535 m/s. The other way, down, the two accelerations swap.
#[test]
fn on_a_hanging_axis_the_time_optimal_speed_follows_the_hand_calculated_limit_curve() {
    let mut cfg = ideal_rigid_quick();
    cfg.set_text("drive.peak_torque_nm = 0.5").unwrap();
    cfg.set_text("geometry.incline_deg = 90.0").unwrap();
    // The lowered weight feeds the braking resistor more than its mean power: only the limits at a point count here.
    cfg.set_text("profile.time_optimal_cycle_limits = false").unwrap();
    let (up, down) = ((100.0 - 4.0 * G) / 6.125, (100.0 + 4.0 * G) / 6.125);
    assert!((up - 9.922).abs() < 1e-3 && (down - 22.731).abs() < 1e-3);
    let curve = |a: f64, d: f64| (2.0 * a * d).sqrt().min(TOP);
    let (points, _) = planned(&cfg, "line,0.9");
    // The curve where the plan passes each place (its pose a cycle on lies up to 1.2 mm beyond the place).
    let by_hand = |x: f64| curve(up, x - 0.1).min(curve(down, 0.9 - x));
    for at in [0.15, 0.5, 0.88] {
        let (x, v) = speed_at(&points, at);
        assert!((v - by_hand(x)).abs() < 5e-3 * by_hand(x), "up, at {x} m: {v} m/s, by hand {} m/s", by_hand(x));
    }
    assert!((curve(up, 0.05) - 0.9961).abs() < 1e-4 && (curve(down, 0.02) - 0.9535).abs() < 1e-4);
    // Down from 0.9 m: braking at the bottom takes the weight on top of the inertia.
    cfg.set_text("start.pose = [0.9]").unwrap();
    let (points, _) = planned(&cfg, "line,0.1");
    let by_hand = |x: f64| curve(down, 0.9 - x).min(curve(up, x - 0.1));
    for at in [0.88, 0.5, 0.12] {
        let k = points.iter().position(|(_, p)| p[0] <= at).unwrap();
        let (x, v) = (points[k].1[0], (points[k - 1].1[0] - points[k + 1].1[0]) / 2e-3);
        assert!((v - by_hand(x)).abs() < 5e-3 * by_hand(x), "down, at {x} m: {v} m/s, by hand {} m/s", by_hand(x));
    }
}

/// The braking resistor's peak power, 50 W here, bounds how hard the plan may brake: the power the carriage feeds back
/// at the speed v is m a v (the loss-free rigid model, the losses would only take some of it), so it brakes at no more
/// than P / (m v) = 50 / (6.125 v): 6.565 m/s^2 from the top speed 1.2434 m/s, 8.163 at 1 m/s, 10.204 at 0.8 m/s, below
/// the 16.327 m/s^2 the motor's torque allows, which binds again below 0.5 m/s. Speeding up is not bounded by it. The plan
/// takes the ceilings of each speed band of 1/32 of the top speed at the band's top, so it brakes up to 4 % softer.
#[test]
fn the_braking_resistor_bounds_the_time_optimal_deceleration() {
    let mut cfg = ideal_rigid_quick();
    cfg.set_text("drive.peak_torque_nm = 0.5").unwrap();
    cfg.set_text("ratings.braking_resistor_peak_w = 50.0").unwrap();
    let (points, _) = planned(&cfg, "line,0.9");
    let state = |k: usize| {
        let x = |i: usize| points[i].1[0];
        ((x(k + 1) - x(k - 1)) / 2e-3, (x(k + 1) - 2.0 * x(k) + x(k - 1)) / 1e-6)
    };
    let braking: Vec<(f64, f64)> = (1..points.len() - 1).map(state).filter(|(_, a)| *a < 0.0).collect();
    for v in [1.2, 1.0, 0.8] {
        let (_, a) = braking.iter().copied().min_by(|p, q| (p.0 - v).abs().total_cmp(&(q.0 - v).abs())).unwrap();
        let by_hand = 50.0 / (6.125 * v);
        assert!(-a <= by_hand * 1.01 && -a > by_hand * 0.95, "at {v} m/s: braking at {} m/s^2, by hand {by_hand}", -a);
    }
    let rising = (1..points.len() - 1).map(|k| state(k).1).fold(0.0, f64::max);
    assert!((rising - 16.327).abs() < 1e-3 * 16.327, "{rising} m/s^2");
}

/// The gearbox's maximum input speed caps the plan's top speed below the motor's: 2000 r/min is 209.44 rad/s, 0.83776 m/s
/// through ratio 5 and 20 mm, less the 1 % kept back, 0.82938 m/s.
#[test]
fn the_gearbox_input_speed_caps_the_time_optimal_top_speed() {
    let mut cfg = ideal_rigid_quick();
    cfg.set_text("ratings.gearbox_max_input_speed_rpm = 2000.0").unwrap();
    let by_hand = 0.99 * 2000.0 * std::f64::consts::PI / 30.0 * 0.02 / 5.0;
    assert!((by_hand - 0.82938).abs() < 1e-5);
    let (_, top, _, _) = time_optimal_line(&cfg);
    assert!((top - by_hand).abs() < 1e-3 * by_hand, "{top} m/s, by hand {by_hand} m/s");
}

/// `profile.time_optimal_margin` takes its share of every limit: at 0.9 the top speed is 0.9 of `TOP` and the
/// acceleration 0.9 of the 16.327 m/s^2 (the reserve's 0.8 of the torque becomes 0.72), so the line takes
/// 0.8 / v + v / a + a / j with both 0.9 times as large.
#[test]
fn the_time_optimal_margin_plans_at_its_share_of_the_limits() {
    let mut cfg = ideal_rigid_quick();
    cfg.set_text("drive.peak_torque_nm = 0.5").unwrap();
    cfg.set_text("profile.time_optimal_margin = 0.9").unwrap();
    let (a, v, j) = (0.9 * 16.327, 0.9 * TOP, 1e5);
    let by_hand = 0.8 / v + v / a + a / j;
    let (time, top, rising, falling) = time_optimal_line(&cfg);
    assert!((time - by_hand).abs() < 1.5e-3, "{time} s, by hand {by_hand} s");
    assert!(
        (top - v).abs() < 1e-3 * v && (rising - a).abs() < 1e-3 * a && (falling - a).abs() < 1e-3 * a,
        "{top} m/s, {rising} and {falling} m/s^2, by hand {v} m/s, {a} m/s^2"
    );
    cfg.set_text("profile.time_optimal_margin = 1.5").unwrap();
    assert!(Sim::new(&ENTRY, &cfg).is_err());
}

/// `profile.time_optimal_cycle_limits`: the line 0.1 -> 0.9 m on the loss-free axis, the drive rated so low that its RMS
/// current over the line and the 0.3 s of rest after it binds, not the torque or the speed. The least of the integral of
/// a^2 dt for a distance d in the time T, rest to rest, has the parabola v = 6 d / T (x - x^2), x = t / T, for its speed
/// (its acceleration falls linearly) and is 12 d^2 / T^3. With J = 0.0245 N m per m/s^2 and k_t = 0.45 N m/A the fastest
/// move at the RMS current I takes the T with 12 (J d / k_t)^2 / T^3 = I^2 (T + 0.3): at I = 0.13 A 1.0095 s; a
/// symmetric trapezoid of thirds needs 13.5 for the 12 and a triangle 16. The plan keeps 5 % of the torque back
/// (`cycle::TORQUE_KEPT`), 0.13 A of a rating of 1.05 * 0.13 A: it may not be quicker than that optimum, and is at most
/// 1.5 % slower (1.0190 s, 0.9 %). The run keeps the rating too.
#[test]
fn a_time_optimal_line_under_an_rms_limit_takes_the_hand_calculated_least_loss_time() {
    let mut cfg = ideal_rigid_quick();
    let current = 0.13;
    for e in [
        "effects.torque_saturation = false".to_string(),
        "effects.iron_loss = false".to_string(),
        format!("ratings.drive_rated_current_a = {}", 1.05 * current),
    ] {
        cfg.set_text(&e).unwrap();
    }
    let (per_acc, d, rest) = (6.125 * 0.02 / 5.0, 0.8, 0.3);
    // The time at which `shape` d^2 / T^3 of a^2 dt uses the current up, by halving.
    let least = |shape: f64| {
        let over = |t: f64| shape * (per_acc * d / 0.45f64).powi(2) / t.powi(3) > current * current * (t + rest);
        let (mut short, mut long) = (0.1, 10.0);
        for _ in 0..60 {
            let t = 0.5 * (short + long);
            if over(t) { short = t } else { long = t }
        }
        long
    };
    let by_hand = least(12.0);
    // The peak speed 1.5 d / T stays under the motor's.
    assert!(1.5 * d / by_hand < TOP && (least(13.5) / by_hand - 1.0) > 0.02, "{by_hand} s");
    let (points, time) = planned(&cfg, "line,0.9");
    assert!(time > by_hand - 1e-3 && time < 1.015 * by_hand, "{time} s, by hand {by_hand} s");
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    let run = load.motors[0].rms_current;
    assert!((run - current).abs() < 0.03 * current, "{run} A, planned for {current} A");
    // Without the switch the plan takes what the motor gives.
    cfg.set_text("profile.time_optimal_cycle_limits = false").unwrap();
    assert!(planned(&cfg, "line,0.9").1 < 0.8 * by_hand);
}

/// The guide's life as a limit over the cycle: the carriage's weight, F = 4 kg * 9.80665 m/s^2 = 39.227 N, rests on it
/// all the way, so its life, (C / F)^3 * 50 km of travel (ball guides), is one of distance alone. At C = 373.6 N that is
/// 9.5241^3 * 50 km = 43 197 km, and 20 000 h of it allow a mean speed of 43 197 000 m / 72 000 000 s = 0.59995 m/s: 0.8 m
/// of line and its 0.3 s of rest take 1.3334 s, the line 1.0334 s. The plan aims 1 % below the limit (`cycle::AIM`): at
/// most 2 % of the period slower, never quicker. Without the limit it takes under 0.8 s.
#[test]
fn a_time_optimal_line_under_a_guides_life_takes_the_hand_calculated_time() {
    let mut cfg = ideal_rigid_quick();
    cfg.set_text("ratings.guide_dynamic_load_rating_n = 373.6").unwrap();
    let mean = (373.6 / (4.0 * 9.80665f64)).powi(3) * 50e3 / (20000.0 * 3600.0);
    let by_hand = 0.8 / mean - 0.3;
    assert!((by_hand - 1.0334).abs() < 1e-4, "{by_hand}");
    let (points, time) = planned(&cfg, "line,0.9");
    assert!(time > by_hand - 1e-3 && time < by_hand + 0.02 * (by_hand + 0.3), "{time} s, by hand {by_hand} s");
    // The run keeps the life the plan was made for.
    let load = sim_components::analysis::analyse_trajectory(&mut Sim::new(&ENTRY, &cfg).unwrap(), points).unwrap();
    let life = sim_components::analysis::guide_life_h(&cfg, &load).unwrap();
    assert!(life > 20000.0 && life < 20800.0, "{life} h");
    cfg.set_text("profile.time_optimal_cycle_limits = false").unwrap();
    assert!(planned(&cfg, "line,0.9").1 < 0.8);
}

/// The gearbox's rise as a limit over the cycle. Behind the gearbox m = 4 kg + 1e-4 kg m^2 / (0.02 m)^2 = 4.25 kg speed up
/// to v and brake again: at the efficiency 0.9 the teeth take 1/0.9 - 1 of the kinetic energy m v^2 / 2 on the way in and
/// 1 - 0.9 of it on the way out, together 0.21111 of it. Through 1.5 K/W a rise D allows m v^2 / 2 * 0.21111 per period
/// T + 0.3 s at D / 1.5 W. The least time for a top speed v is that of the trapezoid at the motor's full acceleration a,
/// T = d / v + v / a. At D = 0.5 K and a = 0.8 * 0.5 N m * 5 / 0.02 m / 6.125 kg = 16.33 m/s^2: v = 0.946 m/s and
/// T = 0.904 s. The plan keeps 5 % of the heat back (`cycle::TORQUE_KEPT`) and aims 1 % below.
#[test]
fn a_time_optimal_line_under_a_gearboxs_rise_takes_the_hand_calculated_time() {
    let mut cfg = ideal_rigid_quick();
    for e in [
        "effects.part_heating = true",
        "effects.gearbox_efficiency = true",
        "drive.peak_torque_nm = 0.5",
        "gearbox.efficiency = 0.9",
        "thermal.gearbox_resistance_k_w = 1.5",
        "thermal.gearbox_max_rise_k = 0.5",
    ] {
        cfg.set_text(e).unwrap();
    }
    let a = 0.8 * cfg.f64("drive.peak_torque_nm").unwrap() * 5.0 / 0.02 / 6.125;
    let time_at = |v: f64| 0.8 / v + v / a;
    // The top speed at which the heat is used up, by halving.
    let top = |allowed: f64| {
        let over = |v: f64| 1.5 * 0.5 * 4.25 * v * v * (1.0 / 0.9 - 0.9) > allowed * (time_at(v) + 0.3);
        let (mut low, mut high) = (0.01, TOP);
        for _ in 0..60 {
            let v = 0.5 * (low + high);
            if over(v) { high = v } else { low = v }
        }
        low
    };
    assert!(top(0.5) < 0.95 * TOP, "{} m/s", top(0.5));
    let (least, kept) = (time_at(top(0.5)), time_at(top(0.5 * 0.99 / 1.05)));
    let (points, time) = planned(&cfg, "line,0.9");
    assert!(time > least && (time - kept).abs() < 0.015 * kept, "{time} s, by hand {kept} s ({least} s at the limit)");
    let load = sim_components::analysis::analyse_trajectory(&mut Sim::new(&ENTRY, &cfg).unwrap(), points).unwrap();
    let rise = load.part_rises[0].1;
    assert!(rise < 0.5 && rise > 0.45, "{rise} K");
}

/// The shipped cycle timed time-optimal with the drive rated 0.16 A, too little for it at full speed: it runs slower,
/// says so with the time at full speed (that of the plan without the limits), and keeps the rating. With the shipped
/// rating nothing is slowed and nothing said. A path in place of the cycle alike. Without dwells it passes as well. A
/// config changed while the cycle runs is taken: the cycle goes on in its new time.
#[test]
fn a_cycle_slowed_for_its_motor_says_so_with_its_time_at_full_speed() {
    use sim_components::analysis::{analyse_cycle_with, verdicts};
    let mut quick = ideal_rigid_quick();
    quick.set_text("profile.cycle_timing = \"time_optimal\"").unwrap();
    let mut small = quick.clone();
    small.set_text("ratings.drive_rated_current_a = 0.16").unwrap();
    let run = |cfg: &Config| {
        let mut sim = Sim::new(&ENTRY, cfg).unwrap();
        let load = analyse_cycle_with(&mut sim, false).unwrap();
        let current = verdicts(cfg, &load).unwrap().into_iter().find(|v| v.check == "drive-current").unwrap();
        (load.duration, load.unslowed, current.ok, current.value)
    };
    let mut free = small.clone();
    free.set_text("profile.time_optimal_cycle_limits = false").unwrap();
    let (full, none, ok, _) = run(&free);
    assert!(none.is_none() && !ok);
    let (time, unslowed, ok, current) = run(&small);
    assert!(ok && time > 1.1 * full, "{time} s, {current} A");
    assert!((unslowed.unwrap() - full).abs() < 0.01, "{unslowed:?} against {full} s");
    let (time_quick, none, ..) = run(&quick);
    assert!(none.is_none() && (time_quick - full).abs() < 1e-9);

    // A path in the cycle's place says so alike.
    let path = |cfg: &Config| run(&sim_components::sim::with_path(cfg, "p.path", "line,0.9", true).unwrap());
    let ((time_path, slowed, ok, _), (full_path, none, ..)) = (path(&small), path(&quick));
    assert!(ok && none.is_none() && time_path > full_path, "{time_path} s, {full_path} s");
    assert!((slowed.unwrap() - full_path).abs() < 1e-9, "{slowed:?} against {full_path} s");

    // No dwell at all: the RMS current has no rest to fall in, so the cycle is slower on the way.
    let segments = |dwell: f64| {
        let text = small.to_text().unwrap();
        let lines =
            text.lines().map(|l| if l.starts_with("dwell_s") { format!("dwell_s = {dwell:?}") } else { l.into() });
        Config::parse(&lines.collect::<Vec<String>>().join("\n")).unwrap()
    };
    let (at_once, _, ok, _) = run(&segments(0.0));
    assert!(ok && at_once > time - 0.2 && at_once < time, "{at_once} s without, {time} s with 0.1 s of dwell");

    // Changed under way: the same figures as built with it.
    let mut sim = Sim::new(&ENTRY, &quick).unwrap();
    sim.command(sim_components::Command::StartCycle).unwrap();
    while sim.time() < 0.3 {
        sim.step();
    }
    sim.reconfigure(&ENTRY, &small).unwrap();
    let mut passes = Vec::new();
    while passes.len() < 4 {
        let before = sim.control.cycle_passes();
        sim.step();
        if sim.control.cycle_passes() != before {
            passes.push(sim.time());
        }
        assert!(sim.time() < 20.0 && sim.control.fault.is_none());
    }
    assert!((passes[3] - passes[2] - time).abs() < 2e-3, "{passes:?}, {time} s");
}

/// The motor of a hanging axis gives 39.227 N * 0.02 m / 5 = 0.1569 N m for the carriage's weight alone, 0.349 A at k_t =
/// 0.45 N m/A: a drive rated at 0.3 A cannot even hold it, and no cycle and no path passes, however slow. Both are refused
/// with a message of their own; a program with a feed on every move, which the limits could not slow, is planned.
#[test]
fn a_load_whose_holding_torque_is_over_the_rating_is_refused_for_its_cycle() {
    let mut cfg = ideal_rigid_quick();
    for e in ["geometry.incline_deg = 90.0", "ratings.drive_rated_current_a = 0.3"] {
        cfg.set_text(e).unwrap();
    }
    let line = sim_components::path::parse("line,0.9").unwrap();
    let refused = Sim::new(&ENTRY, &cfg).unwrap().plan_path(&line, true).unwrap_err();
    assert_eq!(refused.key, "error-cycle-limits");
    let sim = Sim::new(&ENTRY, &cfg).unwrap();
    let fed = sim_components::program::gcode("F6000\nG1 X900", sim.machine.axes(), &[0.1]).unwrap();
    assert!(sim.plan_program(&fed, true).is_ok());
    cfg.set_text("profile.cycle_timing = \"time_optimal\"").unwrap();
    assert_eq!(Sim::new(&ENTRY, &cfg).err().unwrap().key(), "error-cycle-limits");
    // A running simulation refuses the change and stays as it was.
    let mut sim = Sim::new(&ENTRY, &ideal_rigid_quick()).unwrap();
    assert_eq!(sim.reconfigure(&ENTRY, &cfg).err().unwrap().key(), "error-cycle-limits");
    cfg.set_text("profile.time_optimal_cycle_limits = false").unwrap();
    assert!(Sim::new(&ENTRY, &cfg).is_ok());
}

/// `profile.cycle_timing = "time_optimal"` times each cycle segment as fast as the motor allows, rest to rest: the
/// first segment, 0.1 -> 0.9 m, as the time-optimal line above, 0.8 / v + v / a + a / j = 0.71970 s with the motor's
/// 0.8 x 0.5 N m (a = 16.327 m/s^2, v = 1.2434 m/s, j = 1e5 m/s^3), where the S-curve within the axis limits (1 m/s,
/// 10 m/s^2) takes longer. Measured on the planned setpoint, from its first cycle off the start to its arrival.
#[test]
fn a_time_optimal_cycle_segment_takes_the_hand_calculated_time() {
    let mut cfg = ideal_rigid_quick();
    cfg.set_text("drive.peak_torque_nm = 0.5").unwrap();
    let m_total = 4.0 + (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02);
    let (a, v, j): (f64, f64, f64) = (0.8 * 0.5 * 5.0 / 0.02 / m_total, TOP, 1e5);
    let by_hand = 0.8 / v + v / a + a / j;
    assert!((a - 16.327).abs() < 1e-3 && (by_hand - 0.71970).abs() < 1e-5, "{a} m/s^2, {by_hand} s");
    let segment = |cfg: &Config| {
        let mut sim = Sim::new(&ENTRY, cfg).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        let (mut left, mut arrived) = (None, None);
        while arrived.is_none() && sim.time() < 3.0 {
            sim.step();
            let at = sim.control.planned_pos()[0];
            if left.is_none() && at > 0.1 + 1e-12 {
                left = Some(sim.time());
            }
            if (at - 0.9).abs() < 1e-12 {
                arrived = Some(sim.time());
            }
        }
        arrived.unwrap() - left.unwrap()
    };
    let within_axis_limits = segment(&cfg);
    cfg.set_text("profile.cycle_timing = \"time_optimal\"").unwrap();
    let time = segment(&cfg);
    // The first cycle off the start and the arrival are each read to a profile cycle (1 ms).
    assert!((time - by_hand).abs() < 2.5e-3, "{time} s, by hand {by_hand} s");
    assert!(time < within_axis_limits - 0.1, "{time} s, within the axis limits {within_axis_limits} s");
    // A timing the controller does not know is refused.
    cfg.set_text("profile.cycle_timing = \"fastest\"").unwrap();
    assert!(Sim::new(&ENTRY, &cfg).is_err());
}

/// A drive on its torque limit fails "motor-peak". With 120 kg of payload, accelerating at 10 m/s^2 takes
/// (124 kg + 2.125 kg of pulley and rotor) * 10 m/s^2 * 0.02 m / 5 = 5.05 N m, which the 3.8 N m motor does
/// not have: the drive sits on its limit and the carriage falls behind. The delivered torque never exceeds
/// the curve it is clamped to, so judged by it the cycle passed with 0.97; the torque the velocity loop
/// asks for shows the 5.05 / 3.8 = 1.33 and more. (Without the simulated DC link: braking 124 kg is more than
/// the placeholder braking resistor takes, and a drive that trips shows nothing of its torque limit.)
#[test]
fn a_cycle_on_the_torque_limit_fails_the_peak_verdict() {
    let mut cfg = ENTRY.config();
    cfg.set_text("mass.payload_kg = 120.0").unwrap();
    cfg.set_text("effects.dc_link = false").unwrap();
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    let m = &load.motors[0];
    assert!(
        m.peak_torque < 1.03 * 3.8 && load.tracking_error_peak > 0.01,
        "{} N m, {} m behind",
        m.peak_torque,
        load.tracking_error_peak
    );
    assert!(m.utilisation > 5.05 / 3.8, "utilisation {}", m.utilisation);
    let peak =
        sim_components::analysis::verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "motor-peak").unwrap();
    assert!(!peak.ok && peak.value == m.utilisation);
    // The default cycle asks for what it gets: the two ways of counting agree within the lag of the current loop.
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &ENTRY.config()).unwrap()).unwrap();
    let m = &load.motors[0];
    assert!(
        (m.utilisation - m.peak_torque / 3.8).abs() < 0.05 * m.utilisation,
        "utilisation {}, peak {} N m",
        m.utilisation,
        m.peak_torque
    );
}

/// effects.drive_current_limit: a move that asks more than a 0.5 A drive gives. Rigid model, payload off, the guide's
/// 15 N Coulomb friction the only loss (its viscous part set to 0, its stiction gone above the 0.01 m/s Stribeck speed).
/// Held at the drive's current, the motor gives 0.45 N m/A * 0.5 A = 0.225 N m, through the gearbox (5) and the pulley
/// (0.02 m) 56.25 N, of which friction takes 15 N, on the carriage and the rotor and pulley seen at the belt,
/// 4 + (1e-4 + 25 * 0.3e-4) / 0.02^2 = 6.125 kg: a = (k_t I_max i / r - F_friction) / m_total = 41.25 / 6.125 =
/// 6.7347 m/s^2, where the plan asks for 10. With the motor's peak torque at 0.18 N m, below the drive's 0.225 N m, the
/// motor's limit holds: a = (0.18 * 250 - 15) / 6.125 = 4.8980 m/s^2. Measured over 50 ms in the middle of the
/// acceleration, while the delivered torque sits on the limit. On the shipped cycle a drive of 70 % of the current the
/// cycle needs leaves the carriage further behind and fails "drive-peak-current" with the current asked for.
#[test]
fn a_move_held_at_the_drive_current_limit_accelerates_at_the_hand_calculated_rate() {
    let limited = |edits: &[&str]| {
        let mut cfg = ideal_rigid();
        let base = [
            "effects.drive_current_limit = true",
            "ratings.drive_max_current_a = 0.5",
            "effects.guide_friction = true",
            "friction_x.viscous_n_s_m = 0.0",
            "effects.torque_saturation = false",
        ];
        for e in base.iter().chain(edits) {
            cfg.set_text(e).unwrap();
        }
        cfg
    };
    for (edits, torque, by_hand) in
        [(&[][..], 0.225, 41.25 / 6.125), (&["drive.peak_torque_nm = 0.18"][..], 0.18, 30.0 / 6.125)]
    {
        let mut sim = Sim::new(&ENTRY, &limited(edits)).unwrap();
        sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
        let speed = |sim: &Sim| {
            let (mut pos, mut vel) = ([0.0], [0.0]);
            sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
            vel[0]
        };
        sim.run(0.12, |_| {});
        let before = speed(&sim);
        sim.run(0.05, |sim| {
            assert!(
                (sim.control.drives[0].torque - torque).abs() < 5e-3 * torque,
                "{} N m, not on the limit",
                sim.control.drives[0].torque
            )
        });
        let a = (speed(&sim) - before) / 0.05;
        assert!((a - by_hand).abs() < 0.01 * by_hand, "{a} m/s^2, by hand {by_hand} m/s^2");
    }
    // The shipped cycle against a drive of 70 % of its peak current: the check fails with what the loop asks for, and
    // the carriage falls further behind.
    let free = analyse_cycle(&mut Sim::new(&ENTRY, &ENTRY.config()).unwrap()).unwrap();
    let mut cfg = ENTRY.config();
    cfg.set_text(&format!("ratings.drive_max_current_a = {}", 0.7 * free.motors[0].peak_current)).unwrap();
    let held = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    let check = sim_components::analysis::verdicts(&cfg, &held)
        .unwrap()
        .into_iter()
        .find(|v| v.check == "drive-peak-current")
        .unwrap();
    assert!(
        !check.ok && check.value > 0.95 * free.motors[0].peak_current,
        "{} A against {} A",
        check.value,
        check.limit
    );
    assert!(
        held.tracking_error_peak > 1.2 * free.tracking_error_peak,
        "{} m behind, {} m without the limit",
        held.tracking_error_peak,
        free.tracking_error_peak
    );
}

/// The gearbox verdicts judge the torque at the gearbox output, not the motor torque times the ratio. On a
/// vertical axis with a gearbox of 0.9 efficiency the two differ both ways.
/// (a) Rigid model, 4 kg at a steady 0.5 m/s. The output holds the weight whichever way it moves:
/// 4 kg * 9.80665 m/s^2 * 0.02 m = 0.7845 N m. Lifting, the motor gives 0.7845 / (5 * 0.9) = 0.1743 N m, and
/// times the ratio that reads 0.8717 N m. Lowering, the load drives the gearbox back, the motor holds back
/// with 0.9 * 0.7845 / 5 = 0.1412 N m, and times the ratio that reads 0.7061 N m, a tenth too little.
/// (b) Elastic model, 6 kg lowered: the gear's spring passes 6 * 9.80665 * 0.02 = 1.1768 N m on to the pulley
/// while the motor holds back with 0.9 of it.
/// (c) The cycle of the vertical axis, 0.8 m up and down at 10 m/s^2: the output's peak is weight plus
/// carriage and pulley, (4 * 9.80665 + 4.25 * 10) N * 0.02 m = 1.6345 N m, reached lifting off and again
/// braking the fall. The motor's peak is the lift-off: 1.6345 / 0.9 through the gearbox and 25 J_rotor / r^2 =
/// 1.875 kg of its own rotor, 0.375 N m, together 2.191 N m at the output side, a third more than is there.
#[test]
fn the_gearbox_verdicts_judge_the_torque_at_the_gearbox_output() {
    let lossy = ["geometry.incline_deg = 90.0", "effects.gearbox_efficiency = true", "gearbox.efficiency = 0.9"];
    let m = rigid(&[&lossy[..], &["effects.payload = false", "effects.belt_mass = false"]].concat());
    let weight = 4.0 * G * 0.02;
    for (speed, motor) in [(0.5, weight / (5.0 * 0.9)), (-0.5, 0.9 * weight / 5.0)] {
        let (state, mut d) = ([0.5, speed, 0.0, 0.0], [0.0; N_RIGID]);
        m.derivatives(&state, &[motor], &mut d);
        let output = signal(&m, &state, motor, "gearbox.m.output_torque");
        assert!(
            d[1].abs() < 1e-9 && (output - weight).abs() < 1e-9 && (weight - 0.7845).abs() < 1e-4,
            "at {speed} m/s: {output} N m, {} m/s^2",
            d[1]
        );
        assert!((5.0 * motor / weight - if speed > 0.0 { 1.0 / 0.9 } else { 0.9 }).abs() < 1e-12);
    }

    let m = machine(
        lossless_config(),
        &[&lossy[..], &["effects.belt_damping = true", "gearbox.damping_nm_s_rad = 0.2"]].concat(),
    );
    let (mut state, mut hold) = (Vec::new(), [0.0]);
    m.equilibrium(&[0.6], &mut state, &mut hold);
    m.set_tool_velocity(&mut state, &[-0.5]);
    simulate(&m, &mut state, 0.4, |_| 0.9 * hold[0], |_, _, _| {});
    let output = signal(&m, &state, 0.9 * hold[0], "gearbox.m.output_torque");
    assert!((state[3] + 0.5).abs() < 2e-3 && (output - 1.1768).abs() < 0.01 * 1.1768, "{} m/s, {output} N m", state[3]);

    let mut cfg = ideal_rigid();
    for e in lossy.iter().chain(&["effects.dc_link = false"]) {
        cfg.set_text(e).unwrap();
    }
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    let peak = sim_components::analysis::verdicts(&cfg, &load)
        .unwrap()
        .into_iter()
        .find(|v| v.check == "gearbox-peak")
        .unwrap();
    let (by_hand, motor) = ((4.0 * G + 4.25 * 10.0) * 0.02, 5.0 * load.motors[0].peak_torque);
    assert!((peak.value - by_hand).abs() < 0.02 * by_hand, "{} N m at the output, by hand {by_hand} N m", peak.value);
    assert!((motor - (by_hand / 0.9 + 0.375)).abs() < 0.02 * motor, "{motor} N m by the motor torque");
    println!("output {} N m, by hand {by_hand} N m; motor torque times ratio {motor} N m", peak.value);
}

/// Error bands with an interaction: two values that each pass alone at their bound and fail together.
/// With the payload on, the gearbox output carries (carriage + payload + J_pulley / r^2) r a =
/// 0.2 (m_c + m_p + 0.25) N m at 10 m/s^2: 1.25 N m for 4 kg and 2 kg. The carriage may weigh up to 6 kg and
/// the payload up to 4 kg: either alone at its bound gives 0.2 * 8.25 = 1.65 N m, both together 0.2 * 10.25 =
/// 2.05 N m. A gearbox that allows 1.75 N m passes with each value alone at its bounds and fails as soon as the
/// two together are more than 2.5 kg over. Spread evenly over 2 kg by 2 kg that is the corner triangle with
/// sides of 1.5 kg, 1.125 / 4 = 28 % of the runs: 72 % pass.
#[test]
fn sampled_bands_find_the_two_masses_that_fail_only_together() {
    use sim_components::analysis::{Band, verdict_bands, verdict_bands_sampled};
    let mut cfg = ideal_rigid();
    cfg.set_text("effects.payload = true").unwrap();
    cfg.set_text("ratings.gearbox_max_torque_nm = 1.75").unwrap();
    let masses = [("mass.carriage_kg".to_string(), 4.0, 6.0), ("mass.payload_kg".to_string(), 2.0, 4.0)];
    let peak = |bands: Vec<Band>| bands.into_iter().find(|b| b.verdict.check == "gearbox-peak").unwrap();
    let near = |value: f64, by_hand: f64| (value - by_hand).abs() < 0.02 * by_hand;

    let alone = peak(verdict_bands(&ENTRY, &cfg, &masses).unwrap());
    assert!(
        alone.ok
            && alone.share == 1.0
            && near(alone.verdict.value, 1.25)
            && near(alone.low, 1.25)
            && near(alone.high, 1.65),
        "{alone:?}"
    );

    let together = peak(verdict_bands_sampled(&ENTRY, &cfg, &masses, 40, 1).unwrap());
    assert!(together.verdict.ok && !together.ok, "{together:?}");
    // No run is beyond the corner, and with 40 values spread over each range some come close to it.
    assert!(together.low > 0.98 * 1.25 && together.high < 1.02 * 2.05 && together.high > 1.85, "{together:?}");
    assert!((together.share - 0.72).abs() < 0.1, "{} of the runs pass, by hand 0.72", together.share);
    // The same seed gives the same runs, another seed others.
    assert_eq!(together, peak(verdict_bands_sampled(&ENTRY, &cfg, &masses, 40, 1).unwrap()));
    let other = peak(verdict_bands_sampled(&ENTRY, &cfg, &masses, 40, 2).unwrap());
    assert!(other.high != together.high && !other.ok && (other.share - 0.72).abs() < 0.1, "{other:?}");
    assert_eq!(verdict_bands_sampled(&ENTRY, &cfg, &masses, 0, 1).unwrap_err().detail(), "samples");
    println!(
        "alone {:.4} to {:.4} N m; together {:.4} to {:.4} N m, {:.3} pass; seed 2: {:.4} N m, {:.3} pass",
        alone.low, alone.high, together.low, together.high, together.share, other.high, other.share
    );
}

/// The search for the worst corner of the bounds (`verdict_worst`), against a hand calculation and against samples.
/// On the loss-free rigid axis with the payload on and a gearbox whose efficiency lies between 0.85 and 0.95, the
/// gearbox output carries 0.2 (m_c + m_p + 0.25) N m at 10 m/s^2 (see the test above): `gearbox-peak` is worst
/// with carriage and payload at their high bounds, 0.2 * (6 + 4 + 0.25) = 2.05 N m, whatever the efficiency. The
/// motor gives that through the gearbox, 2.05 / eta, plus its own rotor at the output side, 0.375 N m (see
/// `the_gearbox_verdicts_judge_the_torque_at_the_gearbox_output`), over the ratio 5: `motor-peak` is worst with both
/// masses high and the efficiency LOW, (2.05 / 0.85 + 0.375) / 5 = 0.5574 N m, 0.1467 of the 3.8 N m peak torque
/// (the motor runs at 250 rad/s at most, below the rated speed). A bound on the belt damping does nothing in the
/// rigid model. The search finds both corners, within 2 % of the hand calculation, and no sample of 40 (seeds 1
/// and 2) is worse. The bands it gives back from its first runs (`verdict_worst_and_bands`) are those of
/// `verdict_bands`, to the last bit.
#[test]
fn the_worst_corner_search_finds_the_hand_calculated_corner() {
    use sim_components::analysis::{verdict_bands, verdict_bands_sampled, verdict_worst, verdict_worst_and_bands};
    let mut cfg = ideal_rigid();
    for e in [
        "effects.payload = true",
        "effects.gearbox_efficiency = true",
        "gearbox.efficiency = 0.9",
        "effects.dc_link = false",
    ] {
        cfg.set_text(e).unwrap();
    }
    let bounds = [
        ("mass.carriage_kg".to_string(), 4.0, 6.0),
        ("mass.payload_kg".to_string(), 2.0, 4.0),
        ("gearbox.efficiency".to_string(), 0.85, 0.95),
        ("belt.damping_n_s_m".to_string(), 50.0, 200.0),
    ];
    let (worst, runs) = verdict_worst(&ENTRY, &cfg, &bounds).unwrap();
    let (again, bands, _) = verdict_worst_and_bands(&ENTRY, &cfg, &bounds).unwrap();
    assert!(again == worst && bands == verdict_bands(&ENTRY, &cfg, &bounds).unwrap());
    let find = |check: &str| worst.iter().find(|w| w.verdict.check == check).unwrap().clone();
    let (gearbox, motor) = (find("gearbox-peak"), find("motor-peak"));
    assert!(
        gearbox.high[..2] == [Some(true), Some(true)] && (gearbox.verdict.value / 2.05 - 1.0).abs() < 0.02,
        "{gearbox:?}"
    );
    assert!(
        motor.high[..3] == [Some(true), Some(true), Some(false)]
            && (motor.verdict.value / ((2.05 / 0.85 + 0.375) / 5.0 / 3.8) - 1.0).abs() < 0.02,
        "{motor:?}"
    );
    for seed in [1, 2] {
        let sampled = verdict_bands_sampled(&ENTRY, &cfg, &bounds, 40, seed).unwrap();
        for w in &worst {
            let band = sampled
                .iter()
                .find(|b| (b.verdict.check, b.verdict.motor) == (w.verdict.check, w.verdict.motor))
                .unwrap();
            // A check that has to stay above its limit (the belt's slack, the lives) is worst at its lowest.
            let below = sim_components::analysis::AT_LEAST.contains(&w.verdict.check);
            let sampled_worst = if below { band.low } else { band.high };
            let worse = if below { w.verdict.value <= sampled_worst } else { w.verdict.value >= sampled_worst };
            assert!(
                worse,
                "{}: {} at the corner, {sampled_worst} in a sample (seed {seed})",
                w.verdict.check, w.verdict.value
            );
        }
    }
    println!(
        "{runs} cycles; gearbox-peak {} N m, motor-peak {} at {:?}",
        gearbox.verdict.value, motor.verdict.value, motor.high
    );
}

/// Carriage with payload, pulley and rotor as mass at the belt, without belt mass:
/// 6 kg + (J_pulley + 25 J_rotor) / r^2 = 8.125 kg.
const M_RIGID: f64 = 6.0 + (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02);

/// Cable chain against a hand calculation at two positions. The chain is fixed at x = 0, so 0.3 m + x / 2
/// of it moves with the carriage: 0.5 kg/m * 0.35 m = 0.175 kg at x = 0.1 m, 0.5 * 0.75 = 0.375 kg at 0.9 m.
/// Accelerating at 8 m/s2 takes 1.4 N and 3.0 N more. At 0.5 m/s the chain drags with 3 N, and picking up
/// 0.25 kg per metre takes another 0.25 * 0.5^2 / 2 N. On an axis inclined by 30 degrees the motor also holds
/// half the weight of the moving run: 0.175 kg * 9.80665 m/s^2 / 2 = 0.858 N at x = 0.1 m, 1.839 N at 0.9 m.
#[test]
fn cable_chain_adds_the_hand_calculated_force_at_two_positions() {
    let chained = ["effects.cable_chain = true", "cable_chain.drag_n = 3.0", "effects.belt_mass = false"];
    let (m, plain) = (rigid(&chained), rigid(&["effects.belt_mass = false"]));
    for (x, chain) in [(0.1, 0.175), (0.9, 0.375)] {
        let (mut with, mut without) = ([0.0], [0.0]);
        m.feedforward_torque(&[x], &[8.0], &mut with);
        plain.feedforward_torque(&[x], &[8.0], &mut without);
        // Force to motor torque: r / i.
        let extra_force = (with[0] - without[0]) * 5.0 / 0.02;
        assert!((extra_force - chain * 8.0).abs() < 1e-9, "x = {x}: {extra_force} N");
        // The model answers that torque with that acceleration.
        let mut d = [0.0; N_RIGID];
        m.derivatives(&[x, 0.0, 0.0, 0.0], &with, &mut d);
        assert!((d[1] - 8.0).abs() < 1e-9, "x = {x}: {d:?}");
        // Coasting, the drag and the chain it picks up brake.
        m.derivatives(&[x, 0.5, 0.0, 0.0], &[0.0], &mut d);
        assert!((d[1] + (3.0 + 0.25 * 0.25 / 2.0) / (M_RIGID + chain)).abs() < 1e-9, "x = {x}: {}", d[1]);

        // The elastic model: the carriage alone (6 kg with payload) carries the chain.
        let elastic = machine(lossless_config(), &chained);
        let (mut state, mut hold, mut d) = (Vec::new(), [0.0], [0.0; N_ELASTIC]);
        elastic.equilibrium(&[x], &mut state, &mut hold);
        state[3] = 0.5;
        elastic.derivatives(&state, &hold, &mut d);
        assert!((d[3] + (3.0 + 0.25 * 0.25 / 2.0) / (6.0 + chain)).abs() < 1e-6, "x = {x}: {}", d[3]);

        // Inclined by 30 degrees, both models hold the moving run's weight along the axis as well.
        let incline = [&chained[..], &["geometry.incline_deg = 30.0"]].concat();
        let extra = chain * G * 0.5 * 0.02 / 5.0;
        for (model, tolerance) in [(rigid(&incline), 1e-12), (machine(lossless_config(), &incline), 2e-6)] {
            let bare = machine(
                lossless_config(),
                &[
                    "geometry.incline_deg = 30.0",
                    "effects.belt_mass = false",
                    if model.elastic { "effects.belt_stretch = true" } else { "effects.belt_stretch = false" },
                ],
            );
            let (mut with, mut without) = ([0.0], [0.0]);
            model.equilibrium(&[x], &mut state, &mut with);
            bare.equilibrium(&[x], &mut state, &mut without);
            assert!(
                (with[0] - without[0] - extra).abs() < tolerance,
                "x = {x}: {} N m more to hold, by hand {extra} N m",
                with[0] - without[0]
            );
        }
    }
}

/// Process force against a hand calculation. While the cycle dwells the carriage is pushed with 10 N towards
/// +x. The motor holds against it with r / i * F = 0.004 m * 10 N = 0.04 N m less. Friction would take a share
/// of a force this small, so it is off.
#[test]
fn process_force_changes_the_holding_torque_by_the_hand_calculated_amount() {
    let dwell_torque = |process: bool| {
        let mut cfg = Config::parse(&ENTRY.default_config.replace("dwell_s = 0.1", "dwell_s = 1.0")).unwrap();
        for effect in ["guide_friction", "motor_friction", "gearbox_efficiency", "torque_ripple", "tooth_meshing"] {
            cfg.set_text(&format!("effects.{effect} = false")).unwrap();
        }
        cfg.set_text(&format!("effects.process_force = {process}")).unwrap();
        cfg.set_text("process.force_x_n = 10.0").unwrap();
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        let index = sim.signal_index("motor.m.torque").unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        // Mean torque over the second half of the first dwell.
        let (mut sum, mut n, mut sample) = (0.0, 0.0, Vec::new());
        loop {
            sim.step();
            match sim.control.dwell_progress() {
                Some(done) if done > 0.5 => {
                    sim.sample(&mut sample);
                    (sum, n) = (sum + sample[index], n + 1.0);
                }
                None if n > 0.0 => return sum / n,
                _ => assert!(sim.time() < 10.0, "the cycle never dwells"),
            }
        }
    };
    let (with, without) = (dwell_torque(true), dwell_torque(false));
    assert!((with - without + 0.04).abs() < 0.02 * 0.04, "{} N m", with - without);
}

/// The process force along a path: 500 N against the motion of a feed move raise the motor's torque by F r / (i eta) =
/// 500 N * 0.02 m / (5 * 0.95) = 2.1053 N m at the steady feed, in either direction, and so do 500 N of the machine's own axis against a
/// motion towards +x (`process.force_x_n` = -500). The rapid at the same speed and a program's dwell are not loaded, and the
/// feedforward (loss-free) gives 2 N m of it: the drive's integrator has only the gearbox's loss to find.
#[test]
fn a_feed_move_against_a_process_force_takes_the_hand_calculated_torque() {
    let run = |edits: &[&str]| -> Vec<(f64, f64, f64)> {
        let mut cfg = ideal_rigid();
        for e in ["effects.gearbox_efficiency = true", "gearbox.efficiency = 0.95", "drive.peak_torque_nm = 5.0"]
            .iter()
            .chain(["axis.x.max_velocity_m_s = 0.2", "effects.torque_saturation = false"].iter())
            .chain(edits)
        {
            sim_components::set_config_text(&ENTRY, &mut cfg, e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        // Out at the feed, a dwell, back at the feed and out again as a rapid, all at 0.2 m/s over 0.4 m.
        let text = "F12000\nG1 X500\nG4 P0.5\nG1 X100\nG0 X500";
        let runs = sim_components::program::gcode(text, sim.machine.axes(), &[0.1]).unwrap();
        let points = sim.plan_program(&runs, false).unwrap();
        let end = points[points.len() - 1].0;
        sim.command(sim_components::Command::Trajectory(points)).unwrap();
        let mut out = Vec::new();
        while sim.time() < end {
            sim.step();
            out.push((sim.time(), sim.torque[0], sim.control.drives[0].torque_ff));
        }
        out
    };
    let on = "effects.process_force = true";
    let without = run(&["effects.process_force = false"]);
    let tangential = run(&[on, "process.force_x_n = 0.0", "process.force_tangential_n = 500.0"]);
    let constant = run(&[on, "process.force_x_n = -500.0"]);
    // 0.4 m at 0.2 m/s, 4 m/s^2 or more: each move takes some 2.1 s, so these are the middles of the moves and of the dwell.
    let whole = without[without.len() - 1].0;
    let each = (whole - 0.5) / 3.0;
    let at = |rows: &[(f64, f64, f64)], t: f64| rows[rows.partition_point(|r| r.0 < t)];
    let more = 500.0 * 0.02 / (5.0 * 0.95);
    for (what, t, sign) in [
        ("out", 0.5 * each, 1.0),
        ("dwell", each + 0.4, 0.0),
        ("back", 1.5 * each + 0.5, -1.0),
        ("rapid", 2.5 * each + 0.5, 0.0),
    ] {
        let ((_, torque, ff), (_, bare, bare_ff)) = (at(&tangential, t), at(&without, t));
        assert!((torque - bare - sign * more).abs() < 0.01 * more, "{what}: {} N m", torque - bare);
        assert!((ff - bare_ff - sign * 2.0).abs() < 0.01, "{what}: {} N m of feedforward", ff - bare_ff);
    }
    let out = at(&constant, 0.5 * each).1 - at(&without, 0.5 * each).1;
    assert!((out - more).abs() < 0.01 * more, "{out} N m");
    // A force to the side needs a second axis.
    let mut cfg = ideal_rigid();
    cfg.set_text(on).unwrap();
    sim_components::set_config_text(&ENTRY, &mut cfg, "process.force_normal_n = 5.0").unwrap();
    assert!(Sim::new(&ENTRY, &cfg).is_err());
}

/// Holding brake against a hand calculation, on the axis set upright. Disabled, the motor has to hold
/// m g r / i = 6 * 9.80665 * 0.02 / 5 = 0.2354 N m. A brake of 0.26 N m holds the carriage. One of 0.2 N m slips
/// with its torque: it carries 0.2 * 5 / 0.02 = 50 N of the 58.84 N weight, and the rest accelerates carriage,
/// pulley and rotor, a = 8.84 N / 8.125 kg = 1.088 m/s2, so it falls 136 mm in half a second. The same in the elastic
/// and in the rigid model (`effects.belt_stretch = false`), where the brake acts on the rotor as it does in the elastic one.
#[test]
fn the_holding_brake_holds_the_upright_axis_when_it_is_strong_enough() {
    use sim_components::Command;
    for elastic in [true, false] {
        let disabled = |brake_torque: f64| {
            let mut cfg = lossless_config();
            for e in [
                "effects.holding_brake = true",
                "effects.belt_mass = false",
                "geometry.incline_deg = 90.0",
                "start.pose = [0.5]",
                &format!("motor.brake_torque_nm = {brake_torque:?}"),
                &format!("effects.belt_stretch = {elastic}"),
            ] {
                cfg.set_text(e).unwrap();
            }
            let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
            sim.command(Command::Disable).unwrap();
            sim.run(0.5, |_| {});
            sim
        };
        let mut held = disabled(0.26);
        assert!(
            (held.state[0] - 0.5).abs() < 1e-4 && held.torque[0] == 0.0,
            "elastic {elastic}: held at {} m",
            held.state[0]
        );
        // Nothing moves a disabled machine; enabled again, the drive holds where it stands.
        assert_eq!(held.command(Command::MoveTo(vec![0.6])).unwrap_err().key, "error-disabled");
        held.command(Command::Enable).unwrap();
        held.run(0.3, |_| {});
        assert!((held.state[0] - 0.5).abs() < 1e-4 && held.command(Command::MoveTo(vec![0.6])).is_ok());

        let fell = 0.5 - disabled(0.2).state[0];
        let by_hand = 0.5 * (6.0 * G - 0.2 * 5.0 / 0.02) / M_RIGID * 0.5 * 0.5;
        assert!((fell - by_hand).abs() < 0.03 * by_hand, "elastic {elastic}: fell {fell} m, by hand {by_hand} m");
        println!("elastic {elastic}: fell {fell} m, by hand {by_hand} m");
    }
}

/// The mapping from a tool pose into the scene, for drawing paths there: it is where the scene draws the
/// carriage. By hand at x = 0.3 m: the beam starts 0.15 m left of x = 0, so 0.45 m across, 0.03 m in front of
/// the beam and 0.06 m above its middle. Moving the carriage moves the point by as much.
#[test]
fn the_scene_point_of_a_tool_pose_is_where_the_scene_draws_the_carriage() {
    for m in [rigid(&[]), machine(ENTRY.config(), &[])] {
        assert_eq!(m.scene_point(&[0.3]).unwrap().map(|v| (v * 1e12).round() / 1e12), [0.45, -0.03, 0.06]);
        for x in [0.0, 0.1, 0.3, 0.5, 1.0] {
            let (mut state, mut scene) = (Vec::new(), Scene::default());
            m.equilibrium(&[x], &mut state, &mut [0.0]);
            m.scene(&state, &mut scene);
            let carriage = scene.parts.iter().find(|p| p.id == "carriage").unwrap().pos;
            let (mut tool, mut speed) = ([0.0], [0.0]);
            m.tool_state(&state, &mut tool, &mut speed);
            let mapped = m.scene_point(&tool).unwrap();
            assert!(
                (0..3).all(|i| (mapped[i] - carriage[i]).abs() < 1e-12) && (mapped[0] - 0.15 - x).abs() < 1e-12,
                "at {x}: mapped {mapped:?}, drawn {carriage:?}"
            );
        }
    }
}

/// The vertical axis held, by hand: m g r / i = 6 * 9.80665 * 0.02 / 5 = 0.235360 N m is the gravity part, and at
/// rest it is the motor torque to within 0.2 %; inertia, friction and the rest (the controller dithering on the encoder
/// counts, the guide holding a little) stay below 0.5 % of it. Ripple, cogging
/// and tooth meshing are off: they are part of the rest, and at the start pose they take 0.7 % of the torque.
#[test]
fn holding_the_vertical_axis_is_all_gravity() {
    let by_hand = 6.0 * G * 0.02 / 5.0;
    assert!((by_hand - 0.235360).abs() < 1e-6);
    let mut cfg = hand_config();
    for edit in ["geometry.incline_deg = 90.0", "effects.torque_ripple = false", "effects.tooth_meshing = false"] {
        cfg.set_text(edit).unwrap();
    }
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    sim.run(0.2, |_| {});
    let part = |p: &str| {
        let mut values = Vec::new();
        sim.machine.signals(&sim.state, &sim.torque, &mut values);
        values[sim.machine.signal_infos().iter().position(|s| s.id == format!("motor.m.torque_{p}")).unwrap()]
    };
    assert!((part("gravity") - by_hand).abs() < 1e-12, "{} N m", part("gravity"));
    assert!((sim.torque[0] - by_hand).abs() < 2e-3 * by_hand, "torque {} N m", sim.torque[0]);
    let (inertia, friction, rest) = (part("inertia"), part("friction"), part("rest"));
    assert!(
        inertia.abs() < 5e-3 * by_hand && friction.abs() < 5e-3 * by_hand && rest.abs() < 5e-3 * by_hand,
        "{inertia}, {friction}, {rest}"
    );
}

/// The friction view's curve is the formula with the config's values (Fc 15 N, Fs 20 N, b 20 N s/m, vs 0.01 m/s):
/// at -0.01 m/s -15, -0.2 and -5 / e = -1.83940 N; at 1 m/s with the levels at 1.5 times 22.5, 20 and 0 N.
#[test]
fn the_friction_curve_is_the_formula() {
    let m = machine(ENTRY.config(), &[]);
    assert_eq!(m.friction_contacts().len(), 1);
    for (speed, scale, expected) in [(-0.01, 1.0, [-15.0, -0.2, -1.83940]), (1.0, 1.5, [22.5, 20.0, 0.0])] {
        let curve = m.friction_curve(0, speed, scale);
        assert!(curve.iter().zip(&expected).all(|(a, b)| (a - b).abs() < 1e-5), "{speed} m/s: {curve:?}");
    }
    assert_eq!(m.friction_curve(1, 0.5, 1.0), [0.0; 3]);
}

/// The carriage on the belt with the pulley held (`modes`): m = 4 + 2 kg, at x = 0.5 m the sections are 0.65 m and
/// 1.95 m long. Each is as stiff as dT/dL = EA / l of `Belt::section`, l its unstretched belt: the axis lies flat, so
/// both hold the 300 N pretension and l = L / (1 + 300 / 5e5). k = 5e5 * 1.0006 * (1 / 0.65 + 1 / 1.95) = 1.026256e6
/// N/m, f = sqrt(k / m) / (2 pi) = 65.8222 Hz; at x = 0.1 m, 0.25 m and 2.35 m, k = 2.214094e6 N/m, 96.6813 Hz (EA / L
/// of the stretched length gave 65.8025 and 96.6523 Hz). Damping ratio 2 * 100 N s/m / (2 m w): 0.040299 and 0.027436.
/// The rigid model tells none.
#[test]
fn the_carriage_mode_is_the_hand_calculated_one_at_two_places() {
    let m = machine(hand_config(), &[]);
    for (x, hz, damping) in [(0.5, 65.8222, 0.040299), (0.1, 96.6813, 0.027436)] {
        let modes = m.modes(&[x]);
        assert!(
            modes.len() == 1 && (modes[0].hz - hz).abs() < 1e-3 && (modes[0].damping - damping).abs() < 1e-5,
            "x = {x}: {modes:?}"
        );
        assert_eq!(m.resonance_hz(&[x]), Some(modes[0].hz));
    }
    assert!(rigid(&[]).modes(&[0.5]).is_empty());
    // The clamp holds the belt at the pulley's height, the idler at the far end is as large as the pulley: half a turn.
    let wraps = machine(hand_config(), &["effects.belt_wrap = true"]).belt_wraps(&[0.3]);
    assert!(wraps.len() == 1 && (wraps[0] - std::f64::consts::PI).abs() < 1e-12, "{wraps:?}");
}

/// The audit of 14 November suspected a phase bias of half a base step (0.5 dt 360 f degrees: 3.6 degrees at 320 Hz,
/// 11.25 at 1 kHz with dt = 62.5 us) between the torque and the time the speed is correlated at. There is none: the
/// torque of a step is the sine at the middle of the step, the centre of its hold, and the speed is taken against the
/// sine at the end of the step, where it is measured. The pure inertia is at -90 degrees to within 0.1 degree up to
/// 1 kHz. The closed-loop response reads its setpoint at the step's start, the instant the controller samples it: at
/// 1 Hz, Kv = 50/s, the first-order loop by hand is at -atan(2 pi / 50) = -7.1615 degrees.
#[test]
fn the_sweeps_measure_the_phase_at_the_time_the_signal_has() {
    let mut cfg = ideal_rigid();
    cfg.set_text("effects.payload = true").unwrap();
    for p in frequency_sweep(&ENTRY, &cfg, 0, &[320.0, 1000.0], 0.05).unwrap() {
        assert!((p.phase_deg + 90.0).abs() < 0.1, "{} Hz: phase {}", p.frequency, p.phase_deg);
    }
    let mut cfg = ideal_rigid();
    cfg.set_text("drive.velocity_kp_nm_s_rad = 0.08").unwrap();
    let p = closed_loop_response(&ENTRY, &cfg, 0, &[1.0], 0.0005).unwrap()[0];
    let by_hand = -(std::f64::consts::TAU / 50.0).atan().to_degrees();
    assert!((p.phase_deg - by_hand).abs() < 0.1, "phase {} at 1 Hz, by hand {by_hand}", p.phase_deg);
}

/// A payload picked during the trace, on the fit per axis (`fit_rigid`): the axis runs to 0.9 m and back twice with the
/// gripper empty, then picks the config's 2 kg payload at rest at 0.1 m (2.6 s in) and runs twice more. Noise as stage
/// 1's test. By hand: one step, in the rest before the third move (any row of the rest fits alike, so its time is known
/// to about the rest's length); the payload factor's change +1 within three standard errors, its band below 0.05; and
/// the mass, which is that before the step, 2 kg below the config's (whose replay holds the payload all along).
/// Measured (14 November): the step at 2.273 ± 0.109 s, + 1.022 ± 0.017, the mass − 2.037 ± 0.024 kg.
#[test]
fn a_payload_picked_during_the_trace_is_found_on_the_axis() {
    let cfg = ENTRY.config();
    assert!(cfg.bool("effects.payload").unwrap() && cfg.f64("mass.payload_kg").unwrap() == 2.0);
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    let mut trace = Trace::default();
    for (i, target) in [0.9, 0.1, 0.9, 0.1].into_iter().enumerate() {
        sim.control.payload_attached = i >= 2;
        sim.command(sim_components::Command::MoveTo(vec![target])).unwrap();
        for _ in 0..1300 {
            trace.record(&sim);
            sim.run(1e-3, |_| {});
        }
    }
    let mut noise = Noise(1);
    let m = &mut trace.motors[0];
    for row in 0..m.torque.len() {
        m.torque[row] += 0.005 * noise.next();
        m.speed[row] += 0.1 * noise.next();
        m.angle[row] += 1e-5 * noise.next();
    }
    let fit = fit_rigid(&ENTRY, &cfg, &trace).unwrap()[0].clone().unwrap();
    let [(time, time_error, change, error)] = fit.payload_steps[..] else { panic!("{:?}", fit.payload_steps) };
    assert!((2.2..=2.7).contains(&time) && time_error <= 0.3, "step at {time} ± {time_error}");
    assert!((change - 1.0).abs() < 3.0 * error && error < 0.05, "change {change} ± {error}");
    let lighter = fit.fitted[0] - fit.config[0];
    assert!((lighter + 2.0).abs() < 3.0 * fit.error[0], "mass {lighter} ± {}", fit.error[0]);
    assert!(fit.advice("x").iter().any(|(key, _)| *key == "fit-axis-payload-step"));
}

/// The axis on a soft base (effects.base_compliance), along x only and undamped: 100 kg on 2.5e6 N/m. After a move
/// the axis settles, but the base rings on at f = sqrt(k / M) / 2 pi = sqrt(25000) / 2 pi = 25.165 Hz, and the tool
/// with it: it crosses its mean every half period, pi sqrt(100 / 2.5e6) = 19.869 ms.
#[test]
fn a_move_on_a_soft_base_leaves_the_tool_ringing_at_the_base_s_natural_frequency() {
    let mut cfg = ENTRY.config();
    for edit in ["effects.base_compliance = true", "base.damping_ratio_x = 0.0"] {
        cfg.set_text(edit).unwrap();
    }
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    sim.command(sim_components::Command::MoveTo(vec![0.5])).unwrap();
    sim.run(1.5, |_| {});
    let (x, base) = (sim.signal_index("axis.x.position").unwrap(), sim.signal_index("base.x").unwrap());
    let mut trace = Vec::new();
    let mut sample = Vec::new();
    sim.run(1.0, |s| {
        s.sample(&mut sample);
        trace.push((s.time(), sample[x], sample[base]));
    });
    let peak = trace.iter().map(|(.., b)| b.abs()).fold(0.0, f64::max);
    assert!(peak > 1e-6, "the base hardly moved: {peak} m");
    let mean = trace.iter().map(|(_, p, _)| p).sum::<f64>() / trace.len() as f64;
    let crossings: Vec<f64> = trace
        .windows(2)
        .filter(|w| (w[0].1 - mean).signum() != (w[1].1 - mean).signum())
        .map(|w| w[0].0 + (w[1].0 - w[0].0) * (w[0].1 - mean) / (w[0].1 - w[1].1))
        .collect();
    let half = (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
    assert!((half / 0.019_869_18 - 1.0).abs() < 0.005, "half period {half} s from {} crossings", crossings.len());
}

/// A force held at rest moves the base, and the tool on it, by force over stiffness: the rigid axis on a base of
/// 2.5e6 N/m along x holds a process force of 50 N while it dwells; its motor's stator takes the 50 N, the base gives
/// way 50 / 2.5e6 = 20 um once its sway has died down (damping ratio 0.3 at 25 Hz: 2 s take it down by
/// exp(-0.3 x 157 x 2), nothing), and the tool, which the motor holds on the base, moves with it. The holding torque is
/// the equilibrium's for the tool at 0.3 m, with the carriage 20 um short of it on the moved base; cogging and the tooth
/// mesh, which change over those 20 um, are off, else the guide's bristles take the difference (0.25 um).
#[test]
fn a_held_force_moves_the_base_and_the_tool_by_force_over_stiffness() {
    let mut cfg = ENTRY.config();
    for edit in [
        "effects.base_compliance = true",
        "base.damping_ratio_x = 0.3",
        "effects.belt_stretch = false",
        "effects.process_force = true",
        "process.force_x_n = 50.0",
        "effects.torque_ripple = false",
        "effects.tooth_meshing = false",
    ] {
        cfg.set_text(edit).unwrap();
    }
    let mut m = (ENTRY.build)(&cfg).unwrap();
    let (mut state, mut torque, mut held) = (Vec::new(), [0.0], [0.0]);
    m.equilibrium(&[0.3], &mut state, &mut torque);
    let at = m.signal_infos().iter().position(|s| s.id == "base.x").unwrap();
    m.set_dwelling(true);
    m.equilibrium(&[0.3], &mut Vec::new(), &mut held);
    let mut rk = Rk4::new(state.len());
    for _ in 0..20_000 {
        advance(m.as_ref(), &mut rk, &mut state, &held, 1e-4, 1);
    }
    let mut values = Vec::new();
    m.signals(&state, &held, &mut values);
    assert!((values[at] - 2.0e-5).abs() < 1e-9, "the base gave way {} m", values[at]);
    let (mut pos, mut vel) = ([0.0], [0.0]);
    m.tool_state(&state, &mut pos, &mut vel);
    assert!((pos[0] - 0.3 - 2.0e-5).abs() < 1e-8, "the tool moved {} m", pos[0] - 0.3);
}

/// Friction feedforward from the machine's own model, by hand. In the cruise at 1 m/s the guide slides at its Coulomb
/// level times the load scale, (200 + 6 x 9.81) / (200 + 4 x 9.81) = 1.082012 with the 2 kg payload held, plus
/// 20 N s/m x 1 m/s: 36.23018 N (the Stribeck part exp(-(1 / 0.01)^2) is nothing); through r / (i eta) =
/// 0.02 / (5 x 0.95): 0.152548 N m. The shaft at 250 rad/s: 0.02 tanh(500) + 1e-4 x 250 = 0.045 N m. So 0.197548 N m,
/// which the drive gets as its friction feedforward. With it the velocity loop's integrator carries nothing in the
/// cruise (under 1 % of it, the belt ringing out of the speed-up); without it, it carries the whole friction.
#[test]
fn the_machine_friction_feedforward_is_the_steady_friction_and_the_integrator_carries_nothing() {
    let cruise = |model: bool| {
        let mut cfg = hand_config();
        cfg.set_text("effects.friction_feedforward = true").unwrap();
        let source = if model { "machine" } else { "characteristic" };
        cfg.set_text(&format!("drive.friction_feedforward_model = \"{source}\"")).unwrap();
        cfg.set_text("drive.friction_feedforward_torque_nm = [0.0, 0.0]").unwrap();
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
        let (mut ff, mut integrator, mut n) = (0.0, 0.0, 0);
        sim.run(0.8, |s| {
            // The last 0.3 s of the cruise, which ends at about 0.85 s.
            if s.time() > 0.5 && s.control.set_acc[0] == 0.0 && (s.control.set_vel[0] - 1.0).abs() < 1e-12 {
                (ff, integrator, n) =
                    (s.control.drives[0].friction_ff, integrator + s.control.drives[0].controller_torque, n + 1);
            }
        });
        assert!(n > 1000, "{n} samples in the cruise");
        (ff, integrator / n as f64)
    };
    let expected = 0.02 * 500f64.tanh() + 1e-4 * 250.0 + (15.0 * 258.86 / 239.24 + 20.0) * 0.02 / (5.0 * 0.95);
    let (ff, integrator) = cruise(true);
    assert!((ff - expected).abs() < 1e-4 * expected, "feedforward {ff} N m, by hand {expected}");
    assert!(integrator.abs() < 0.01 * expected, "the integrator carries {integrator} N m");
    let (ff, integrator) = cruise(false);
    assert!(ff == 0.0 && (integrator - expected).abs() < 0.02 * expected, "without: {integrator} N m");
}

/// The friction feedforward at the end of a move (`Machine::planned_friction`): the guide's bristles stay bent when the
/// plan stops, and so does the feedforward. By hand, with the 2 kg payload's load scale 1.082012 and the gearbox's loss
/// faded at rest, it holds between the Coulomb level's 15 x 1.082012 x 0.02 / 5 = 0.064921 N m and the stiction level's
/// 20 x ... = 0.086561 N m. The motor stands within 10 um of its setpoint at the belt (10e-6 x 250 = 2.5 mrad) from the
/// stop on. With the feedforward a function of the speed alone, 0 at rest, the integrator had nothing to hold the guide
/// with: the motor stood 33 um to 35 um short and crept in over 100 ms, so the tool settled worse with the feedforward
/// than without.
#[test]
fn the_friction_feedforward_holds_the_guide_at_the_end_of_a_move() {
    let mut cfg = hand_config();
    cfg.set_text("effects.friction_feedforward = true").unwrap();
    cfg.set_text("drive.friction_feedforward_model = \"machine\"").unwrap();
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
    let (mut worst, mut n) = (0.0f64, 0);
    sim.run(1.1, |s| {
        let (c, d) = (&s.control, &s.control.drives[0]);
        if s.time() > 0.5 && c.set_vel[0] == 0.0 {
            assert!((0.064921..0.086561).contains(&d.friction_ff), "{} N m at rest", d.friction_ff);
            (worst, n) = (worst.max(d.following_error.abs()), n + 1);
        }
    });
    assert!(n > 1000, "{n} samples at rest");
    assert!(worst < 2.5e-3, "the motor stands {worst} rad off");
}

/// The held friction is that of the way the plan went last. Two ways the axis can come to stand without the plan having
/// taken it there: an outside controller moved it in velocity mode, or the plan ran while the feedforward was switched off.
/// Both come back at 0.9 m from the side the last planned move did not (a push of the wrong sign, 0.065 N m to 0.087 N m
/// by hand as above, twice that off the guide's): the feedforward holds nothing until the next move bends the bristles,
/// and going back to position mode takes the old push out without a jump of the torque.
#[test]
fn the_held_friction_is_forgotten_where_the_plan_did_not_bend_it() {
    use sim_components::{Command, DriveMode};
    let mut sim = Sim::new(&ENTRY, &ENTRY.config()).unwrap();
    let go = |sim: &mut Sim, to: f64| {
        sim.command(Command::MoveTo(vec![to])).unwrap();
        sim.run(1.5, |_| {});
        assert_eq!(sim.control.set_vel[0], 0.0);
    };
    let held = |sim: &Sim| sim.control.drives[0].friction_ff;
    go(&mut sim, 0.9);
    assert!((0.064921..0.086561).contains(&held(&sim)), "{} N m", held(&sim));
    // An outside controller takes it back at 50 rad/s and stops it.
    for speed in [-50.0, 0.0] {
        sim.set_drive_mode(0, DriveMode::Velocity(speed)).unwrap();
        sim.run(0.3, |_| {});
    }
    let before = sim.control.drives[0].torque_demand;
    sim.set_drive_mode(0, DriveMode::Position).unwrap();
    sim.step();
    let after = sim.control.drives[0].torque_demand;
    assert!((after - before).abs() < 1e-3, "{before} N m before, {after} N m after");
    sim.run(0.1, |_| {});
    assert_eq!(held(&sim), 0.0, "after velocity mode");

    // The feedforward off while the plan goes back, and on again.
    go(&mut sim, 0.9);
    assert!(held(&sim) > 0.06);
    let with = |on: bool| {
        let mut cfg = ENTRY.config();
        cfg.set_text(&format!("effects.friction_feedforward = {on}")).unwrap();
        cfg
    };
    sim.reconfigure(&ENTRY, &with(false)).unwrap();
    go(&mut sim, 0.5);
    assert_eq!(held(&sim), 0.0);
    sim.reconfigure(&ENTRY, &with(true)).unwrap();
    sim.run(0.1, |_| {});
    assert_eq!(held(&sim), 0.0, "after the switch");
    go(&mut sim, 0.3);
    assert!((-0.086561..-0.064921).contains(&held(&sim)), "{} N m", held(&sim));
}

/// The default config with effects.gripper_time and a `[gripper]` table of `gripper` (TOML lines), and `edits`.
fn with_gripper(gripper: &str, edits: &[&str]) -> Config {
    let text =
        ENTRY.default_config.replace("[effects]\n", "[effects]\ngripper_time = true\n") + "\n[gripper]\n" + gripper;
    let mut cfg = Config::parse(&text).unwrap();
    for e in edits {
        cfg.set_text(e).unwrap();
    }
    cfg
}

const JAWS: &str = "kind = \"mechanical\"\nclose_s = 0.3\nopen_s = 0.25\n";

/// Gripper time by hand on the shuttle cycle: it lets go at 0.9 m (dwell 0.1 s) and grips at 0.1 m (dwell 0.1 s). Jaws
/// that open in 0.25 s and close in 0.3 s make those dwells 0.25 and 0.3 s, so the cycle takes 0.15 + 0.2 = 0.35 s
/// longer; jaws faster than the dwells (0.05 s) change nothing. The payload goes 0.25 s after the arrival at 0.9 m,
/// where without gripper time it goes on arrival. The switch off keeps the cycle bit for bit.
#[test]
fn the_gripper_time_lengthens_the_dwells_and_moves_the_payload_switch_by_hand() {
    use sim_components::analysis::analyse_cycle;
    let duration = |cfg: &Config| analyse_cycle(&mut Sim::new(&ENTRY, cfg).unwrap()).unwrap().duration;
    let plain = duration(&ENTRY.config());
    let slow = duration(&with_gripper(JAWS, &[]));
    assert!((slow - plain - 0.35).abs() < 1e-9, "{plain} s, with the gripper {slow} s");
    let quick = duration(&with_gripper("kind = \"mechanical\"\nclose_s = 0.05\nopen_s = 0.05\n", &[]));
    assert_eq!(quick, plain);
    assert_eq!(duration(&with_gripper(JAWS, &["effects.gripper_time = false"])), plain);
    // When the payload goes, from the start of the cycle.
    let released = |cfg: &Config| {
        let mut sim = Sim::new(&ENTRY, cfg).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        let mut at = None;
        sim.run(3.0, |s| {
            if at.is_none() && !s.control.payload_attached {
                at = Some(s.time());
            }
        });
        at.unwrap()
    };
    let (on_arrival, gripped) = (released(&ENTRY.config()), released(&with_gripper(JAWS, &[])));
    assert!((gripped - on_arrival - 0.25).abs() < 1.5e-3, "on arrival {on_arrival} s, with the gripper {gripped} s");
}

/// A vacuum cup on the carriage, the 2 kg payload under it, pushed along x by the carriage's acceleration: it asks
/// m g + m a / mu of the cup (`gripper::demand`). The rigid axis accelerates at 10 m/s^2 (the jerk-limited ramp
/// reaches it), so 2 x 9.80665 + 2 x 10 / 0.5 = 59.6133 N, which the verdict sees within 5 % (61.86 N: the carriage follows the planned ramp with an overshoot of the servo, 10.56 m/s^2 at its peak). A cup holding 70 N passes,
/// one holding 55 N fails. The optimiser counts the verdict as any other: with a cup of 63 N, which the cycle as
/// configured passes, it stops where the cup still holds, a longer cycle than it finds with the hold not judged.
#[test]
fn the_gripper_hold_judges_the_held_part_against_the_cup_and_the_optimiser_keeps_to_it() {
    use sim_components::analysis::{analyse_cycle, optimise_cycle, verdicts};
    // 0.12 s to grip, a 70 N hold: A = 70 N / 60 kPa.
    let cup = |area: f64| {
        format!(
            "kind = \"vacuum\"\ncup_volume_m3 = 2.0e-5\ngenerator_flow_m3_s = 1.6666666666666666e-4\nvacuum_pa = 80000.0\n\
             holding_pressure_pa = 60000.0\nvent_flow_m3_s = 6.666666666666667e-4\nrelease_pressure_pa = 10000.0\n\
             cup_area_m2 = {area:e}\nfriction_coefficient = 0.5\n"
        )
    };
    let judged = |area: f64| {
        let mut cfg = with_gripper(&cup(area), &["effects.belt_stretch = false"]);
        cfg = Config::parse(&cfg.to_text().unwrap().replace("[ratings]\n", "[ratings]\ngripper_safety_factor = 1.0\n"))
            .unwrap();
        let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
        let v = verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "gripper-hold").unwrap();
        (cfg, v)
    };
    let (_, holds) = judged(70.0 / 60000.0);
    let by_hand = 2.0 * 9.80665 + 2.0 * 10.0 / 0.5;
    assert!(
        (holds.value - by_hand).abs() < 0.05 * by_hand && (holds.limit - 70.0).abs() < 1e-9 && holds.ok,
        "{holds:?}"
    );
    let (_, drops) = judged(55.0 / 60000.0);
    assert!(!drops.ok, "{drops:?}");
    let (cfg, tight) = judged(63.0 / 60000.0);
    assert!(tight.ok, "{tight:?}");
    let found = optimise_cycle(&ENTRY, &cfg, 14).unwrap();
    let mut faster = cfg.clone();
    for (path, _, after) in &found.changes {
        faster.set_text(&format!("{path} = {after}")).unwrap();
    }
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &faster).unwrap()).unwrap();
    assert!(verdicts(&faster, &load).unwrap().iter().all(|v| v.ok), "{:?}", found.changes);
    // The same gripper and its time, the hold not judged (no safety factor).
    let free = with_gripper(&cup(63.0 / 60000.0), &["effects.belt_stretch = false"]);
    let unbound = optimise_cycle(&ENTRY, &free, 14).unwrap();
    assert!(found.after.duration > unbound.after.duration + 1e-3, "{:?} against {:?}", found.changes, unbound.changes);
}

/// The cup's check needs a part that was held: with the held samples gone, as in a run whose pick never came, there is no
/// "gripper-hold" row of 0 N that passes, and the check is named as never held, a gap in the sign-off.
#[test]
fn a_part_that_was_never_held_does_not_pass_the_gripper_s_check() {
    use sim_components::analysis::{analyse_cycle, verdicts};
    let cup = "kind = \"vacuum\"\ncup_volume_m3 = 2.0e-5\ngenerator_flow_m3_s = 1.6666666666666666e-4\n\
               vacuum_pa = 80000.0\nholding_pressure_pa = 60000.0\nvent_flow_m3_s = 6.666666666666667e-4\n\
               release_pressure_pa = 10000.0\ncup_area_m2 = 1.0e-3\nfriction_coefficient = 0.5\n";
    let cfg = with_gripper(cup, &[]);
    let cfg = cfg.to_text().unwrap().replace("[ratings]\n", "[ratings]\ngripper_safety_factor = 1.0\n");
    let cfg = Config::parse(&cfg).unwrap();
    let mut load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    for held in [true, false] {
        if !held {
            load.held_accelerations.clear();
        }
        let rows = verdicts(&cfg, &load).unwrap();
        assert_eq!(rows.iter().any(|v| v.check == "gripper-hold"), held);
        let open = sim_components::marks::not_judged(&ENTRY, &cfg, rows.iter().map(|v| (v.check, v.motor))).unwrap();
        let never = open.iter().find(|n| n.check == "gripper-hold");
        assert_eq!(never.map(|n| (n.reason, n.is_gap())), (!held).then_some(("not-judged-never-held", true)));
    }
}

/// A run stepped from outside with its plots limited (`Tally::limit_plots`, as `kinematics_sim.Sim` does) keeps of the
/// gripper's held samples only the one that asks most of the cup, and 8 operating points per motor, and judges every
/// check as the run that keeps them all, bit for bit; with jaws (no cup to judge) it keeps no held sample.
#[test]
fn a_limited_tally_keeps_the_worst_held_sample_and_judges_as_the_whole_run() {
    use sim_components::analysis::{Tally, verdicts};
    let cup = "kind = \"vacuum\"\ncup_volume_m3 = 2.0e-5\ngenerator_flow_m3_s = 1.6666666666666666e-4\n\
               vacuum_pa = 80000.0\nholding_pressure_pa = 60000.0\nvent_flow_m3_s = 6.666666666666667e-4\n\
               release_pressure_pa = 10000.0\ncup_area_m2 = 1.0e-3\nfriction_coefficient = 0.5\n";
    for (gripper, kept_held) in [(cup, 1), (JAWS, 0)] {
        let mut cfg = with_gripper(gripper, &["effects.belt_stretch = false"]);
        cfg = Config::parse(&cfg.to_text().unwrap().replace("[ratings]\n", "[ratings]\ngripper_safety_factor = 1.0\n"))
            .unwrap();
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        let (mut whole, mut kept) = (Tally::new(&sim, false), Tally::new(&sim, false));
        kept.limit_plots(8, &cfg);
        sim.command(sim_components::Command::StartCycle).unwrap();
        let end = sim.time() + 1.5;
        while sim.time() < end {
            sim.step();
            whole.step(&sim);
            kept.step(&sim);
        }
        let (whole, kept) = (whole.finish(&sim, sim.time()), kept.finish(&sim, sim.time()));
        assert!(whole.held_accelerations.len() > 100, "{} held samples", whole.held_accelerations.len());
        assert_eq!(kept.held_accelerations.len(), kept_held);
        assert!(whole.motors[0].points.len() > 1000 && kept.motors[0].points.len() <= 8);
        let (a, b) = (verdicts(&cfg, &whole).unwrap(), verdicts(&cfg, &kept).unwrap());
        assert_eq!(a.iter().any(|v| v.check == "gripper-hold"), kept_held == 1);
        assert_eq!(format!("{a:?}"), format!("{b:?}"));
    }
}

/// A carton stands on the carriage, 60 mm deep along the travel, its centre of mass 40 mm up, mu 0.6. The cycle's 10 m/s^2
/// use 10 x 0.04 / (9.80665 x 0.03) = 136 % of what tips it and 10 / (0.6 x 9.80665) = 170 % of what the friction holds; at
/// 3 m/s^2 it stands (41 % and 51 %). Seen within 7 %: the carriage overshoots the ramp a little, at the
/// lower acceleration, whose ramp is shorter, up to a quarter.
#[test]
fn a_carton_on_the_carriage_tips_and_slips_in_the_fast_cycle_alone() {
    use sim_components::analysis::{analyse_cycle, verdicts};
    let judged = |acceleration: f64| {
        let mut cfg = with_gripper(
            JAWS,
            &["effects.belt_stretch = false", &format!("axis.x.max_acceleration_m_s2 = {acceleration:?}")],
        );
        cfg = Config::parse(&format!(
            "{}\n[payload.product]\nbase_m = [0.06, 0.4]\ncentre_height_m = 0.04\nsupport = \"stands\"\n\
             friction_coefficient = 0.6\n",
            cfg.to_text().unwrap()
        ))
        .unwrap();
        let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
        let all = verdicts(&cfg, &load).unwrap();
        ["product-tip", "product-slip"].map(|c| all.iter().find(|v| v.check == c).unwrap().clone())
    };
    for a in [10.0, 3.0] {
        let [tip, slip] = judged(a);
        let by_hand = [a * 0.04 / (9.80665 * 0.03), a / (0.6 * 9.80665)];
        let most = if a > 5.0 { 0.07 } else { 0.3 };
        assert!((tip.value / by_hand[0] - 1.0).abs() < most, "{a}: {tip:?}");
        assert!((slip.value / by_hand[1] - 1.0).abs() < most, "{a}: {slip:?}");
        assert!(tip.ok == (a < 5.0) && slip.ok == (a < 5.0));
    }
}

/// Drive modes from outside (`DriveMode`): torque and speed setpoints of an outside controller on the rigid axis.
mod outside_control {
    use super::*;
    use sim_components::{Command, DriveMode};

    /// `ideal_rigid` with what would take torque between the winding and the shaft switched off: the motor's torque
    /// constant is 0.45 N m/A at every current, and no iron loss.
    fn config(edit: &[&str]) -> Config {
        let mut cfg = ideal_rigid();
        for e in ["effects.torque_saturation = false", "effects.iron_loss = false"].iter().chain(edit) {
            cfg.set_text(e).unwrap();
        }
        cfg
    }

    fn motor_speed(sim: &Sim) -> f64 {
        let (mut angle, mut speed) = ([0.0], [0.0]);
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        speed[0]
    }

    fn run(sim: &mut Sim, seconds: f64) {
        for _ in 0..(seconds / sim.dt).round() as usize {
            sim.step();
        }
    }

    /// Carriage 4 kg, pulley 1e-4 kg m^2, rotor 0.3e-4 kg m^2 through ratio 5, radius 0.02 m. At the motor:
    /// J = 4 (0.02/5)^2 + 1e-4 / 25 + 0.3e-4 = 6.4e-5 + 4e-6 + 3e-5 = 9.8e-5 kg m^2.
    const INERTIA: f64 = 4.0 * 0.004 * 0.004 + 1.0e-4 / 25.0 + 0.3e-4;

    /// 0.5 N m in torque mode: the motor accelerates at 0.5 / 9.8e-5 = 5102 rad/s^2, the carriage at that times
    /// 0.02 / 5 = 20.4 m/s^2, and the current is 0.5 / 0.45 = 1.111 A. Measured between 4 and 12 ms, after the torque
    /// delay and the current loop have settled (the speed then 20 to 60 rad/s, far below the voltage limit).
    #[test]
    fn a_constant_torque_accelerates_the_load_by_the_hand_calculated_rate() {
        let mut sim = Sim::new(&ENTRY, &config(&[])).unwrap();
        sim.set_drive_mode(0, DriveMode::Torque(0.5)).unwrap();
        run(&mut sim, 0.004);
        let (w1, t1) = (motor_speed(&sim), sim.time());
        run(&mut sim, 0.008);
        let (w2, t2) = (motor_speed(&sim), sim.time());
        let acc = (w2 - w1) / (t2 - t1);
        let by_hand = 0.5 / INERTIA;
        assert!((acc - by_hand).abs() < 1e-3 * by_hand, "{acc} rad/s^2, by hand {by_hand}");
        let (mut pos, mut vel) = ([0.0], [0.0]);
        sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
        assert!((vel[0] - w2 * 0.02 / 5.0).abs() < 1e-9, "the rigid carriage at {} m/s", vel[0]);
        let d = &sim.control.drives[0];
        assert!((d.torque_command - 0.5).abs() < 1e-12, "{} N m commanded", d.torque_command);
        assert!((d.current - 0.5 / 0.45).abs() < 1e-3 * 0.5 / 0.45, "{} A", d.current);
    }

    /// 10 N m asked for: the torque limit `drive.peak_torque_nm` = 3.8 N m holds it, so the current is 3.8 / 0.45 =
    /// 8.44 A (below the motor's 9.5 A and the drive's 10.9 A). Without the voltage limit: with it, the 155 V DC link
    /// cannot drive 8.44 A through 4 ohm and 0.01 H against the back-EMF of the speed this torque reaches within the
    /// current's rise, and the current falls short of the setpoint (that limit has tests of its own in `drive`).
    #[test]
    fn a_torque_above_the_limit_is_clamped_to_the_limit() {
        let mut sim = Sim::new(&ENTRY, &config(&["effects.voltage_limit = false"])).unwrap();
        sim.set_drive_mode(0, DriveMode::Torque(10.0)).unwrap();
        run(&mut sim, 0.003);
        let d = &sim.control.drives[0];
        assert!((d.torque_command - 3.8).abs() < 1e-12, "{} N m commanded", d.torque_command);
        assert!(d.at_limit);
        assert!((d.current - 3.8 / 0.45).abs() < 2e-3 * 3.8 / 0.45, "{} A", d.current);
    }

    /// 50 rad/s in velocity mode with the motor's own friction alone: it settles at 50 rad/s against
    /// 0.02 tanh(50 / 0.5) + 1e-4 50 = 0.025 N m (Coulomb plus viscous, `[motor]`).
    #[test]
    fn a_constant_speed_setpoint_settles_at_that_speed_against_friction() {
        let mut sim = Sim::new(&ENTRY, &config(&["effects.motor_friction = true"])).unwrap();
        sim.set_drive_mode(0, DriveMode::Velocity(50.0)).unwrap();
        run(&mut sim, 0.5);
        let by_hand = 0.02 * (50.0f64 / 0.5).tanh() + 1e-4 * 50.0;
        let d = &sim.control.drives[0];
        assert!((motor_speed(&sim) - 50.0).abs() < 1e-6, "{} rad/s", motor_speed(&sim));
        assert!((d.torque - by_hand).abs() < 1e-6, "{} N m, by hand {by_hand}", d.torque);
        assert_eq!(d.following_error, 0.0, "the position setpoint tracks the motor");
    }

    /// Switching mode makes no jump in the torque the drive's loops ask for: at standstill on the inclined axis
    /// (holding 6 g 0.02 / 5 = 0.235 N m from position to velocity mode) and at 50 rad/s from velocity back to position
    /// mode, where without the bumpless transfer the PI's proportional part alone would jump by 0.025 N m s/rad times
    /// the 50 rad/s it then lacks, 1.25 N m.
    #[test]
    fn switching_mode_at_standstill_and_at_speed_does_not_jump_the_torque() {
        let mut sim = Sim::new(&ENTRY, &config(&["geometry.incline_deg = 90.0", "effects.payload = true"])).unwrap();
        run(&mut sim, 0.05);
        let before = sim.control.drives[0].torque_demand;
        assert!((before - 6.0 * G * 0.02 / 5.0).abs() < 1e-3, "{before} N m holding");
        sim.set_drive_mode(0, DriveMode::Velocity(0.0)).unwrap();
        sim.step();
        let after = sim.control.drives[0].torque_demand;
        assert!((after - before).abs() < 1e-6, "{before} N m before, {after} N m after");

        sim.set_drive_mode(0, DriveMode::Velocity(50.0)).unwrap();
        run(&mut sim, 0.3);
        assert!((motor_speed(&sim) - 50.0).abs() < 1e-3);
        let before = sim.control.drives[0].torque_demand;
        sim.set_drive_mode(0, DriveMode::Position).unwrap();
        sim.step();
        let after = sim.control.drives[0].torque_demand;
        assert!((after - before).abs() < 1e-3, "{before} N m before, {after} N m after");
        // The plan stands where the motor stood at the switch: the position loop brings it back there and holds.
        let (mut at, mut speed) = ([0.0], [0.0]);
        sim.machine.motor_state(&sim.state, &mut at, &mut speed);
        let held = sim.control.drives[0].position_setpoint;
        run(&mut sim, 1.0);
        sim.machine.motor_state(&sim.state, &mut at, &mut speed);
        assert!((at[0] - held).abs() < 1e-3 && speed[0].abs() < 1e-3, "at {} rad, {} rad/s", at[0], speed[0]);
    }

    /// Out of position mode the plan commands are refused, and into it only while no move runs.
    #[test]
    fn plan_commands_wait_for_position_mode() {
        let mut sim = Sim::new(&ENTRY, &config(&[])).unwrap();
        sim.command(Command::MoveTo(vec![0.6])).unwrap();
        assert_eq!(sim.set_drive_mode(0, DriveMode::Torque(0.0)).unwrap_err().key, "error-busy");
        run(&mut sim, 2.0);
        sim.set_drive_mode(0, DriveMode::Torque(0.0)).unwrap();
        assert_eq!(sim.command(Command::MoveTo(vec![0.5])).unwrap_err().key, "error-outside-mode");
        sim.set_drive_mode(0, DriveMode::Position).unwrap();
        sim.command(Command::MoveTo(vec![0.5])).unwrap();
    }
}

/// The stops of `Command::Halt` on the rigid, loss-free axis of `ideal_rigid` (6.125 kg reflected: 4 kg carriage and
/// the rotor's and gearbox's 2.125 kg), cruising at 1 m/s from 0.1 to 0.9 m and stopped at 0.4 s, with `edit` on top:
/// (speed and pose when stopped, pose 1.5 s later, time from the stop until the speed is below 1 mm/s for good, peak
/// deceleration over 1 ms, the simulation).
fn stopped(category: sim_components::StopCategory, edit: &[&str]) -> (f64, f64, f64, f64, f64, Sim) {
    use sim_components::Command;
    let mut cfg = ideal_rigid();
    for e in edit {
        cfg.set_text(e).unwrap();
    }
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    sim.command(Command::MoveTo(vec![0.9])).unwrap();
    sim.run(0.4, |_| {});
    let (mut x, mut v) = ([0.0], [0.0]);
    sim.machine.tool_state(&sim.state, &mut x, &mut v);
    let (x0, v0) = (x[0], v[0]);
    sim.command(Command::Halt(category)).unwrap();
    let (mut moving, mut peak, mut last) = (0.0, 0.0f64, v0);
    let every = (1e-3 / sim.dt).round() as u64;
    for step in 1..=(1.5 / sim.dt).round() as u64 {
        sim.step();
        sim.machine.tool_state(&sim.state, &mut x, &mut v);
        if v[0].abs() >= 1e-3 {
            moving = step as f64 * sim.dt;
        }
        if step % every == 0 {
            peak = peak.max((last - v[0]).abs() / (every as f64 * sim.dt));
            last = v[0];
        }
    }
    (v0, x0, x[0], moving, peak, sim)
}

/// Category 1 by hand: the OFF3 ramp of 0.2512 s from the rated 314 rad/s is 1250 rad/s^2 at the motor, 5 m/s^2 at the
/// carriage (0.02 m / 5); from v = 1 m/s it stops in v^2 / (2 a) = 0.1 m and v / a = 0.2 s, the drive with its torque
/// on until the motor stands, then off. The velocity loop follows the ramp a little behind, which the 3 % allow for.
/// Category 2: the plan brakes at the axis' 10 m/s^2 in 0.05 m and 0.1 s, and the drive holds there with torque on.
#[test]
fn the_stops_travel_the_hand_calculated_distance_in_the_hand_calculated_time() {
    use sim_components::StopCategory;
    let (v, x0, x1, time, peak, sim) = stopped(StopCategory::One, &["drive.off3_ramp_s = 0.2512"]);
    let (by_hand, t_hand) = (v * v / (2.0 * 5.0), v / 5.0);
    assert!((v - 1.0).abs() < 1e-3, "cruising at {v} m/s");
    assert!((x1 - x0 - by_hand).abs() < 0.03 * by_hand, "category 1: {} m, by hand {by_hand} m", x1 - x0);
    assert!((time - t_hand).abs() < 0.03 * t_hand, "category 1: {time} s, by hand {t_hand} s");
    // The speed loop takes the ramp from the position loop with a step in its slope, and overshoots it at first.
    assert!(peak > 0.97 * 5.0 && peak < 1.3 * 5.0, "category 1: {peak} m/s^2");
    assert!(!sim.control.enabled() && sim.control.brake_engaged() && sim.torque[0] == 0.0);

    let (v, x0, x1, time, peak, sim) = stopped(StopCategory::Two, &[]);
    let (by_hand, t_hand) = (v * v / (2.0 * 10.0), v / 10.0);
    assert!((x1 - x0 - by_hand).abs() < 0.03 * by_hand, "category 2: {} m, by hand {by_hand} m", x1 - x0);
    // The plan stops in 0.1 s; the tool follows it behind by the position loop, whose last 1 mm/s take some 15 ms more.
    assert!(time > t_hand && time < 1.2 * t_hand, "category 2: {time} s, by hand {t_hand} s");
    // The plan's deceleration steps from 0 to 10 m/s^2 and back (no jerk limit in a stop); the loops overshoot the steps.
    assert!(peak > 0.97 * 10.0 && peak < 1.5 * 10.0, "category 2: {peak} m/s^2");
    assert!(sim.control.enabled() && !sim.control.brake_engaged() && !sim.control.busy());
}

/// Category 0 by hand: the torque goes off at once and the carriage coasts against the guide's 10 N (Coulomb and
/// stiction alike, no viscous part) until the brake engages 0.03 s later, then against the guide and the brake's
/// 0.2 N m * 5 / 0.02 m = 50 N. From v = 1 m/s on 6.125 kg: during the delay it slows to v1 = v - F t / m = 0.95102 m/s
/// over v t - F t^2 / (2 m) = 0.029265 m, then stops in m v1^2 / (2 (F + F_b)) = 0.046170 m: 0.075435 m in all. Without
/// the delay (effects.brake_delay off) m v^2 / (2 (F + F_b)) = 0.051042 m.
#[test]
fn a_category_0_stop_coasts_the_hand_calculated_distance_with_the_brake_delay() {
    use sim_components::StopCategory;
    let friction = [
        "effects.guide_friction = true",
        "friction_x.coulomb_n = 10.0",
        "friction_x.stiction_n = 10.0",
        "friction_x.viscous_n_s_m = 0.0",
        "effects.holding_brake = true",
        "motor.brake_torque_nm = 0.2",
        "brake.engage_delay_s = 0.03",
    ];
    let (m, f, f_b, t) = (6.125, 10.0, 50.0, 0.03);
    for delayed in [true, false] {
        let mut edit = friction.to_vec();
        let switch = format!("effects.brake_delay = {delayed}");
        edit.push(&switch);
        let (v, x0, x1, _, _, sim) = stopped(StopCategory::Zero, &edit);
        let v1 = if delayed { v - f * t / m } else { v };
        let by_hand = if delayed { v * t - f * t * t / (2.0 * m) } else { 0.0 } + m * v1 * v1 / (2.0 * (f + f_b));
        assert!((x1 - x0 - by_hand).abs() < 0.01 * by_hand, "delay {delayed}: {} m, by hand {by_hand} m", x1 - x0);
        assert!(!sim.control.enabled() && sim.control.brake_engaged());
    }
}

/// A hanging axis during the brake's engagement delay, by hand: the axis upright, held at rest at 0.5 m, its torque
/// taken off (category 0). Its 4 kg weigh 39.227 N, of which the guide holds 10 N; the rest accelerates the 6.125 kg
/// at 4.7717 m/s^2, so in the 0.03 s before the brake engages it falls 4.7717 * 0.03^2 / 2 = 2.1473 mm. The brake's
/// 1 N m (250 N at the carriage) then stops it. Without the delay it does not fall before the brake holds. The hand
/// calculation takes the guide's 10 N from the first instant: with effects.bristle_damping_fade the LuGre bristles build
/// it up over their presliding, 10 N / 5e5 N/m = 20 um, unhelped by their damping, and the axis falls 2.25 mm (5 %
/// more); the constant damping takes up the force at once, so the test runs with it.
#[test]
fn a_hanging_axis_sags_by_hand_while_its_brake_engages() {
    use sim_components::{Command, StopCategory};
    for delayed in [true, false] {
        let mut cfg = ideal_rigid();
        for e in [
            "effects.guide_friction = true",
            "friction_x.coulomb_n = 10.0",
            "friction_x.stiction_n = 10.0",
            "friction_x.viscous_n_s_m = 0.0",
            "effects.bristle_damping_fade = false",
            "effects.holding_brake = true",
            "motor.brake_torque_nm = 1.0",
            "geometry.incline_deg = 90.0",
            "start.pose = [0.5]",
            "brake.engage_delay_s = 0.03",
            &format!("effects.brake_delay = {delayed}"),
        ] {
            cfg.set_text(e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.run(0.2, |_| {});
        let start = sim.state[0];
        sim.command(Command::Halt(StopCategory::Zero)).unwrap();
        let mut steps = 0;
        while !sim.control.brake_engaged() {
            sim.step();
            steps += 1;
        }
        let fell = start - sim.state[0];
        let by_hand = if delayed { 0.5 * (4.0 * G - 10.0) / 6.125 * 0.03 * 0.03 } else { 0.0 };
        assert_eq!(steps, if delayed { 480 } else { 1 }, "engaged after {steps} steps");
        assert!((fell - by_hand).abs() < 0.02 * by_hand + 1e-6, "delay {delayed}: fell {fell} m, by hand {by_hand} m");
        sim.run(0.3, |_| {});
        assert!(start - sim.state[0] < 1.5 * by_hand + 1e-4, "held at {} m", sim.state[0]);
    }
}

/// The DC link in a category 1 stop, by hand: the kinetic energy 6.125 kg * (1 m/s)^2 / 2 = 3.0625 J comes back less
/// the copper loss: 30.625 N at the carriage is 0.1225 N m at the motor, 0.27222 A through k_t 0.45 N m/A, 4 Ohm *
/// 0.27222^2 * 0.2 s = 0.0593 J. The 470 uF take the 3.0032 J from 155.13 V to sqrt(155.13^2 + 2 * 3.0032 / 470e-6) =
/// 191.95 V, below the chopper's 224.65 V. With 4.7 uF they have room for 4.7e-6 (224.65^2 - 155.13^2) / 2 = 0.0620 J,
/// and the resistor burns the other 2.9412 J.
#[test]
fn a_category_1_stop_brings_the_hand_calculated_energy_to_the_dc_link() {
    use sim_components::StopCategory;
    for (capacitance, voltage, burned) in [(470.0, 191.95, 0.0), (4.7, 224.65, 2.9412)] {
        let uf = format!("ratings.dc_link_capacitance_uf = {capacitance:?}");
        let edit = ["drive.off3_ramp_s = 0.2512", "effects.dc_link = true", uf.as_str()];
        let mut cfg = ideal_rigid();
        for e in edit {
            cfg.set_text(e).unwrap();
        }
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.command(sim_components::Command::MoveTo(vec![0.9])).unwrap();
        sim.run(0.4, |_| {});
        sim.command(sim_components::Command::Halt(StopCategory::One)).unwrap();
        let (mut peak, mut resistor) = (0.0f64, 0.0);
        sim.run(0.4, |s| {
            peak = peak.max(s.control.drives[0].dc_voltage);
            resistor += s.control.drives[0].resistor_power * s.dt;
        });
        assert!((peak - voltage).abs() < 0.3, "{capacitance} uF: {peak} V, by hand {voltage} V");
        assert!((resistor - burned).abs() < 0.02 * burned + 1e-9, "{capacitance} uF: {resistor} J, by hand {burned} J");
    }
}

/// The gearbox's loss on the weight is in the friction feedforward (`steady_friction`). 30 degree incline, 6 kg: the
/// weight along the guide W = 6 x 9.80665 x sin 30 = 29.41995 N, no guide friction, eta = 0.95, r / i = 0.02 / 5 = 0.004 m.
/// Moving up the motor drives the gearbox: weight torque r W / (i eta) = 0.123873 N m, of which the rigid feedforward
/// carries r W / i = 0.117680; moving down it is driven back: 0.004 x 29.41995 x 0.95 = 0.111799 N m (the feedforward
/// gave 0.117680 both ways).
#[test]
fn the_steady_friction_has_the_gearbox_loss_on_the_weight() {
    let m = rigid(&["geometry.incline_deg = 30.0", "effects.gearbox_efficiency = true", "gearbox.efficiency = 0.95"]);
    for (speed, by_hand) in [(0.5, 0.123873), (-0.5, 0.111799)] {
        let (mut weight, mut friction) = ([0.0], [0.0]);
        m.feedforward_torque(&[0.5], &[0.0], &mut weight);
        m.steady_friction(&[0.5], &[speed], &mut friction);
        assert!((weight[0] + friction[0] - by_hand).abs() < 1e-5, "{speed} m/s: {} N m", weight[0] + friction[0]);
    }
}

/// The coverage of the fit's standard errors, by experiment (run by hand: `--run-ignored only --no-capture`): the
/// axis's own config to 0.9 m and back as `noisy_trace`, with the noise of seeds 1 to 40 (`FIT_SEEDS` sets the count,
/// `FIT_SPEED_NOISE` the speed noise in rad/s, 0.1 by default; `FIT_TRUTH=changed` measures the changed machine of
/// `the_fit_recovers_changed_masses_friction_and_belt_stiffness_from_noisy_measurements`), fitted against the config:
/// per value (mass, viscous and Coulomb friction) the mean and standard deviation of (fitted − config − expected) /
/// error, which should be near 0 and 1. Then the trace without noise, a self-replay, whose error must not collapse.
#[test]
#[ignore = "an experiment of 40 fits that prints figures and checks nothing"]
fn the_fit_s_errors_cover_its_noise() {
    let env = |key: &str, default: f64| std::env::var(key).ok().and_then(|v| v.parse().ok()).unwrap_or(default);
    let (seeds, speed_noise) = (env("FIT_SEEDS", 40.0) as u64, env("FIT_SPEED_NOISE", 0.1));
    let mut truth = ENTRY.config();
    let mut expected = [0.0; 3];
    if std::env::var("FIT_TRUTH").is_ok_and(|v| v == "changed") {
        for (paths, factor) in [
            (&["mass.carriage_kg", "mass.payload_kg"][..], 1.25),
            (&["friction_x.coulomb_n", "friction_x.stiction_n", "motor.friction_coulomb_nm"][..], 1.4),
            (&["friction_x.viscous_n_s_m", "motor.friction_viscous_nm_s_rad"][..], 1.3),
            (&["belt.stiffness_ea_n"][..], 0.7),
        ] {
            for path in paths {
                truth.set_text(&format!("{path} = {:?}", truth.f64(path).unwrap() * factor)).unwrap();
            }
        }
        expected = [1.5, 0.3, 0.4];
    }
    let clean = noisy_trace(&truth, &mut Noise(1), [0.0; 3]);
    let cfg = ENTRY.config();
    // Mass in kg, the friction as its factor less 1.
    let z = |fit: &sim_components::identify::AxisFit| -> [(f64, f64); 3] {
        [
            (fit.fitted[0] - fit.config[0] - expected[0], fit.error[0]),
            (fit.fitted[1] / fit.config[1] - 1.0 - expected[1], fit.error[1] / fit.config[1]),
            (fit.fitted[2] / fit.config[2] - 1.0 - expected[2], fit.error[2] / fit.config[2]),
        ]
    };
    let mut scores = vec![Vec::new(); 3];
    let from = env("FIT_FROM", 1.0) as u64;
    for seed in from..from + seeds {
        let trace = noisy_trace(&truth, &mut Noise(seed), [NOISE[0], speed_noise, NOISE[2]]);
        let fit = fit_rigid(&ENTRY, &cfg, &trace).unwrap()[0].clone().unwrap();
        for (q, (d, e)) in z(&fit).into_iter().enumerate() {
            scores[q].push(d / e);
            if seed < from + 2 {
                eprintln!("seed {seed} value {q}: {d:+.5} ± {e:.5}");
            }
        }
    }
    for (q, s) in scores.iter().enumerate() {
        let mean = s.iter().sum::<f64>() / s.len() as f64;
        let sd = (s.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (s.len() - 1) as f64).sqrt();
        eprintln!("value {q}: z mean {mean:+.3}, standard deviation {sd:.3} over {} seeds", s.len());
    }
    let fit = fit_rigid(&ENTRY, &cfg, &clean).unwrap()[0].clone().unwrap();
    for (q, (d, e)) in z(&fit).into_iter().enumerate() {
        eprintln!("no noise, value {q}: {d:+.3e} ± {e:.3e} ({:+.2} σ)", d / e);
    }
}

/// A drive that tripped on its monitoring (effects.drive_monitoring, a following error window of 1e-6 rad that the first
/// acceleration exceeds) ends the run at the trip: on a cycle run (no conveyor, so no "error-conveyor-unreachable") and on
/// a path run its verdicts fail "drive-trip", so the candidate does not pass and is ranked by it.
#[test]
fn a_drive_that_tripped_on_monitoring_fails_the_verdicts() {
    use sim_components::analysis::{analyse_trajectory, verdicts};
    let mut cfg = ideal_rigid();
    for e in ["effects.drive_monitoring = true", "drive.following_error_window_rad = 1e-6"] {
        cfg.set_text(e).unwrap();
    }
    let judged = |load: &sim_components::analysis::CycleLoad| {
        let all = verdicts(&cfg, load).unwrap();
        (load.tripped, all.iter().filter(|v| !v.ok).map(|v| v.check).collect::<Vec<_>>())
    };
    let cycle = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    let (tripped, failed) = judged(&cycle);
    assert!(tripped && failed.contains(&"drive-trip"), "{failed:?}");
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    let (mut tool, mut speed) = (vec![0.0], vec![0.0]);
    sim.machine.tool_state(&sim.state, &mut tool, &mut speed);
    let path = vec![(0.0, tool.clone()), (0.4, vec![tool[0] + 0.3]), (0.8, tool)];
    let run = analyse_trajectory(&mut sim, path).unwrap();
    let (tripped, failed) = judged(&run);
    assert!(tripped && failed.contains(&"drive-trip"), "{failed:?}");
    let candidate = sim_components::catalog::Candidate {
        result: Some((run.clone(), verdicts(&cfg, &run).unwrap())),
        ..Default::default()
    };
    assert!(!candidate.passes() && candidate.tightest() == Some(("drive-trip", f64::INFINITY)));
}

/// A motor, pulley and guide that take no load and make no turn (what a still axis leaves, the cubic means 0 where
/// nothing moved) have lives of infinity: they pass, and the verdicts are not "not finite".
#[test]
fn a_still_axis_has_infinite_lives_that_pass() {
    use sim_components::analysis::{analyse_trajectory, any_not_finite, verdicts};
    let cfg = ideal_rigid();
    let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
    let (mut tool, mut speed) = (vec![0.0], vec![0.0]);
    sim.machine.tool_state(&sim.state, &mut tool, &mut speed);
    let mut run = analyse_trajectory(&mut sim, vec![(0.0, tool.clone()), (0.8, tool)]).unwrap();
    let m = &mut run.motors[0];
    m.mean_speed = 0.0;
    m.gearbox_life_torque = m.gearbox_life_torque.map(|_| 0.0);
    m.radial_load_equivalent = m.radial_load_equivalent.map(|_| 0.0);
    for g in &mut run.guides {
        g.equivalent = 0.0;
        g.speed = g.speed.map(|_| 0.0);
    }
    run.guide_load = run.guide_load.map(|(p, _)| (p, 0.0));
    run.guide_speed = run.guide_speed.map(|_| 0.0);
    let all = verdicts(&cfg, &run).unwrap();
    let lives: Vec<_> = all.iter().filter(|v| v.check.ends_with("-life")).map(|v| (v.check, v.value, v.ok)).collect();
    let infinite = |check| (check, f64::INFINITY, true);
    assert_eq!(lives, [infinite("pulley-bearing-life"), infinite("gearbox-life"), infinite("guide-life")]);
    assert!(!any_not_finite(&all));
}

/// The gearbox's thermal input speed n1N against the cycle's heat-equivalent input speed, (mean |n1|^(5/3))^(3/5) with
/// the dwells. The ideal cycle moves 0.8 m out and 0.8 m back, each in 1 s (0.6 s at 1 m/s, 250 rad/s at the motor
/// through 5 / 0.02 m, and two S-ramps of 0.2 s: jerk 100 m/s^3 to 10 m/s^2, v = 50 t^2 to 0.5 m/s, then mirrored), and
/// dwells 0.1 s after each. Over a ramp the integral of (v / 1 m/s)^(5/3) is 0.082397 s (numerically), so the mean of
/// (n / 250 rad/s)^(5/3) over 2.2 s is 2 (0.6 + 2 * 0.082397) / 2.2 = 0.695267, and the speed 250 * 0.695267^(3/5) =
/// 201.016 rad/s = 1919.6 r/min (the time mean the makers average, 1.6 m in 2.2 s, 1736.2 r/min, judged until 14
/// December 2026). A rating of 2000 r/min passes, 1850 r/min fails (1850 passed the time mean); a config without the
/// rating is not judged.
#[test]
fn the_mean_input_speed_is_judged_against_the_gearbox_s_thermal_speed() {
    use sim_components::analysis::verdicts;
    let mut cfg = ideal_rigid();
    cfg.set_text("effects.dc_link = false").unwrap();
    let load = analyse_cycle(&mut Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    assert!(verdicts(&cfg, &load).unwrap().iter().all(|v| v.check != "gearbox-thermal-speed"));
    for (rating, ok) in [(2000.0, true), (1850.0, false)] {
        let key = "ratings.gearbox_rated_input_speed_rpm";
        cfg.set_text_within(&format!("{key} = {rating:?}"), &cfg.clone(), &[key]).unwrap();
        let all = verdicts(&cfg, &load).unwrap();
        let v = all.iter().find(|v| v.check == "gearbox-thermal-speed").unwrap();
        assert!((v.value - 1919.6).abs() < 0.01 * 1919.6 && v.limit == rating && v.ok == ok, "{v:?}");
    }
}
