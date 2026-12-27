//! The standard machine test suite. Every kinematics must pass it unchanged:
//! transformation round trip, static hold, energy conservation, step-size convergence, determinism, and the
//! energy balance with the losses the machine reports.

use crate::{Config, ENERGY_PARTS, LOSS_PREFIX, Machine, MachineEntry, Rk4, advance, advance_refined};

pub const DT: f64 = 62.5e-6;
pub const SUBSTEPS: u32 = 4;
/// The suite's pulse: short enough to ring the belt, smooth enough to leave the gear mode alone.
const PULSE_S: f64 = 0.02;
const PULSE_ACC: f64 = 0.1;

pub fn run_standard_suite(entry: &MachineEntry) {
    let default = (entry.build)(&entry.config()).unwrap();
    round_trip(default.as_ref());
    frame_momentum_moves_its_first_moment(default.as_ref());
    static_hold(default.as_ref());
    determinism(default.as_ref());
    loss_budget(default.as_ref());
    let configs = (entry.suite_configs)();
    assert!(!configs.is_empty(), "{}: no loss-free config for the suite", entry.id);
    // A config to a thread: the six-axis arm's four took half a minute one after the other.
    std::thread::scope(|scope| {
        for config in &configs {
            scope.spawn(move || {
                let machine = (entry.build)(config).unwrap();
                round_trip(machine.as_ref());
                static_hold(machine.as_ref());
                energy_conservation(machine.as_ref());
                step_convergence(machine.as_ref());
                determinism(machine.as_ref());
                loss_budget(machine.as_ref());
            });
        }
    });
}

/// `cfg` without the beam's sag, the gearbox's drag and lost motion and the shaft's breaking away, where it has them: on in the
/// shipped files, and left out where a test calculates by hand.
pub fn by_hand(mut cfg: Config) -> Config {
    for effect in ["beam_sag", "gearbox_drag", "gearbox_lost_motion", "motor_stiction"] {
        if cfg.get(&format!("effects.{effect}")).is_ok() {
            cfg.set_text(&format!("effects.{effect} = false")).unwrap();
        }
    }
    cfg
}

/// The motor, gearbox, drive and pretension the hand calculations of the two belt machines are written for. The shipped
/// configs name real parts since 26 December 2026: these prove the equations, not the shipped values.
pub const HAND_DRIVE_TRAIN: [&str; 50] = [
    "belt.pretension_n = 300.0",
    "drive.back_emf_constant_v_s_rad = 0.0",
    "drive.bus_voltage_v = 155.13",
    "drive.current_kp_v_a = 40.0",
    "drive.current_tn_s = 0.0025",
    "drive.encoder_counts_per_rev = 1048576.0",
    "drive.encoder_noise_counts = 1.0",
    "drive.max_speed_rad_s = 420.0",
    "drive.no_load_speed_rad_s = 420.0",
    "drive.peak_torque_nm = 3.8",
    "drive.rated_speed_rad_s = 314.0",
    "gearbox.backlash_rad = 0.00087",
    "gearbox.efficiency = 0.95",
    "gearbox.efficiency_torque_nm = 195.0",
    "gearbox.inertia_at_input_kgm2 = 0.0",
    "gearbox.no_load_torque_nm = 0.125",
    "gearbox.stiffness_k2_nm_rad = 10000.0",
    "gearbox.stiffness_k3_nm_rad = 10000.0",
    "gearbox.stiffness_nm_rad = 10000.0",
    "gearbox.stiffness_t1_nm = 195.0",
    "gearbox.stiffness_t2_nm = 195.0",
    "motor.brake_torque_nm = 1.0",
    "motor.d_inductance_h = 0.01",
    "motor.friction_breakaway_nm = 0.03",
    "motor.friction_coulomb_nm = 0.02",
    "motor.inductance_h = 0.01",
    "motor.max_current_a = 9.5",
    "motor.rated_current_a = 2.822",
    "motor.resistance_ohm = 4.0",
    "motor.rotor_inertia_kgm2 = 3e-05",
    "motor.stall_current_a = 2.822",
    "motor.thermal_time_constant_s = 1800.0",
    "motor.torque_constant_at_max_current_nm_a = 0.4",
    "motor.torque_constant_nm_a = 0.45",
    "pulley.inertia_kgm2 = 0.0001",
    "ratings.braking_resistor_continuous_w = 20.0",
    "ratings.braking_resistor_peak_w = 500.0",
    "ratings.braking_threshold_v = 224.65",
    "ratings.dc_link_capacitance_uf = 470.0",
    "ratings.dc_link_overvoltage_v = 257.6",
    "ratings.drive_base_load_current_a = 2.55",
    "ratings.drive_max_current_a = 10.9",
    "ratings.drive_rated_current_a = 3.0",
    "ratings.gearbox_max_input_speed_rpm = 6500.0",
    "ratings.gearbox_max_torque_nm = 312.0",
    "ratings.gearbox_rated_torque_nm = 195.0",
    "ratings.gearbox_reference_speed_rpm = 805.0",
    "ratings.pulley_bearing_fatigue_limit_n = 193.0",
    "ratings.pulley_bearing_load_rating_n = 8469.0",
    "ratings.shaft_max_radial_load_n = 3800.0",
];

/// Repeatable measurement noise from a linear congruential generator: for tests, and for the drives'
/// sensor noise, which has to be the same in every run.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct Noise(pub u64);

impl Noise {
    /// Evenly spread from 0 up to, but not including, 1.
    pub fn uniform(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Roughly normal with standard deviation 1: twelve uniform numbers summed.
    #[allow(clippy::should_implement_trait)] // an endless source, not an iterator: every test calls it by this name
    pub fn next(&mut self) -> f64 {
        (0..12).map(|_| self.uniform()).sum::<f64>() - 6.0
    }
}

pub fn mid_pose(m: &dyn Machine) -> Vec<f64> {
    m.axes().iter().map(|a| 0.5 * (a.min + a.max)).collect()
}

/// Forward of inverse returns the starting pose within 1e-9, on a grid over the whole workspace: the box of the
/// axis ranges, less the poses the machine reports it cannot go to (`Machine::unreachable`).
pub fn round_trip(m: &dyn Machine) {
    let axes = m.axes();
    let (mut motors, mut back) = (vec![0.0; m.motors().len()], vec![0.0; axes.len()]);
    let mut tried = 0;
    for k in 0..5usize.pow(axes.len() as u32) {
        let pose: Vec<f64> = axes
            .iter()
            .enumerate()
            .map(|(i, a)| a.min + (a.max - a.min) * ((k / 5usize.pow(i as u32)) % 5) as f64 / 4.0)
            .collect();
        if m.unreachable(&pose, 0.0).is_some() {
            continue;
        }
        tried += 1;
        m.inverse(&pose, &mut motors);
        m.forward(&motors, &mut back);
        for (p, b) in pose.iter().zip(&back) {
            assert!((p - b).abs() < 1e-9, "round trip at {pose:?} gave {back:?}");
        }
    }
    assert!(2 * tried > 5usize.pow(axes.len() as u32) / 2, "only {tried} poses of the grid are in the workspace");
}

/// At the equilibrium state, under the holding torques, nothing moves for one second.
pub fn static_hold(m: &dyn Machine) {
    let n = m.axes().len();
    let pose = mid_pose(m);
    let (mut state, mut hold) = (Vec::new(), vec![0.0; m.motors().len()]);
    m.equilibrium(&pose, &mut state, &mut hold);
    assert_eq!(state.len(), m.state_len());
    let mut rk = Rk4::new(state.len());
    for _ in 0..(1.0 / DT) as usize {
        advance(m, &mut rk, &mut state, &hold, DT, SUBSTEPS);
    }
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    m.tool_state(&state, &mut pos, &mut vel);
    for i in 0..n {
        assert!((pos[i] - pose[i]).abs() < 1e-7, "axis {i} moved from {} to {}", pose[i], pos[i]);
        assert!(vel[i].abs() < 1e-6, "axis {i} has speed {}", vel[i]);
    }
}

/// A run that starts at rest, gets one smooth torque pulse and then only the holding torques.
pub struct PulseRun<'a> {
    m: &'a dyn Machine,
    rk: Rk4,
    pub state: Vec<f64>,
    pub hold: Vec<f64>,
    /// The torques of the last step.
    pub torque: Vec<f64>,
    delta: Vec<f64>,
    motor0: Vec<f64>,
    step: usize,
    dt: f64,
    pulse_s: f64,
    pub substeps: u32,
}

impl<'a> PulseRun<'a> {
    /// The pulse is sin^2 shaped, `pulse_s` long, and asks for `acc_fraction` of each axis's
    /// acceleration limit at its peak.
    pub fn new(m: &'a dyn Machine, dt: f64, acc_fraction: f64, pulse_s: f64) -> Self {
        let pose = mid_pose(m);
        let motors = m.motors().len();
        let (mut state, mut hold) = (Vec::new(), vec![0.0; motors]);
        m.equilibrium(&pose, &mut state, &mut hold);
        let acc: Vec<f64> = m.axes().iter().map(|a| acc_fraction * a.max_acc).collect();
        let (mut with, mut without) = (vec![0.0; motors], vec![0.0; motors]);
        m.feedforward_torque(&pose, &acc, &mut with);
        m.feedforward_torque(&pose, &vec![0.0; acc.len()], &mut without);
        let delta = with.iter().zip(&without).map(|(a, b)| a - b).collect();
        let mut run = Self {
            m,
            rk: Rk4::new(state.len()),
            torque: hold.clone(),
            state,
            hold,
            delta,
            motor0: vec![0.0; motors],
            step: 0,
            dt,
            pulse_s,
            substeps: SUBSTEPS,
        };
        run.motor0 = run.motor_pos();
        run
    }

    fn motor_pos(&self) -> Vec<f64> {
        let n = self.m.motors().len();
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        self.m.motor_state(&self.state, &mut pos, &mut vel);
        pos
    }

    pub fn tool_pos(&self) -> Vec<f64> {
        let n = self.m.axes().len();
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        self.m.tool_state(&self.state, &mut pos, &mut vel);
        pos
    }

    pub fn run(&mut self, seconds: f64, mut each: impl FnMut(&Self)) {
        for _ in 0..(seconds / self.dt).round() as usize {
            let t = self.step as f64 * self.dt;
            let pulse = if t < self.pulse_s { (std::f64::consts::PI * t / self.pulse_s).sin().powi(2) } else { 0.0 };
            self.torque = self.hold.iter().zip(&self.delta).map(|(h, d)| h + d * pulse).collect();
            advance_refined(self.m, &mut self.rk, &mut self.state, &self.torque, self.dt, self.substeps);
            self.step += 1;
            each(self);
        }
    }

    /// Energy minus the work of the constant holding torques: constant once the pulse is over.
    fn invariant(&self) -> f64 {
        let work: f64 =
            self.motor_pos().iter().zip(&self.motor0).zip(&self.hold).map(|((p, p0), h)| h * (p - p0)).sum();
        self.m.energy(&self.state) - work
    }
}

/// With friction and control off, total energy drifts less than 0.1 % over 10 s.
/// The drift is measured against the energy the pulse put in, which is far stricter than
/// measuring against the gravitational potential.
pub fn energy_conservation(m: &dyn Machine) {
    let (worst, injected) = energy_drift(m);
    assert!(injected > 0.0, "the pulse put in no energy ({injected})");
    assert!(worst < 1e-3 * injected, "energy drifted by {:.4} % of the {injected} J put in", 100.0 * worst / injected);
}

/// The run of `energy_conservation`: how far the energy drifted at most over the 10 s after the pulse, and what the
/// pulse put in (J).
pub fn energy_drift(m: &dyn Machine) -> (f64, f64) {
    energy_drift_at(m, DT)
}

/// `energy_drift` in base steps of `dt` (s).
pub fn energy_drift_at(m: &dyn Machine, dt: f64) -> (f64, f64) {
    let mut run = PulseRun::new(m, dt, PULSE_ACC, PULSE_S);
    let before = run.invariant();
    run.run(PULSE_S, |_| {});
    let after = run.invariant();
    let mut worst = 0f64;
    run.run(10.0, |r| worst = worst.max((r.invariant() - after).abs()));
    (worst, after - before)
}

/// A run into a stop: at rest under the holding torques in the middle of the axes but axis `axis`, which stands 5 % of
/// its range short of the end it is pushed towards, a constant push on top that asks for `acc` (signed) of its
/// acceleration limit, for `seconds` in base steps `dt`, each cut as the machine
/// asks (`advance_refined`), and no longer than `settle` after the first step cut (the contact and its bounce; a push
/// held on can take a parallel machine through a singular pose). The energy less the work of the constant torques changes only by what the losses take.
pub struct StopRun {
    /// How far the energy less the torques' work drifted from its start at most (J).
    pub drift: f64,
    /// The most work the push did on the way (J).
    pub push_work: f64,
    /// Base steps cut finer, and all.
    pub cut: u64,
    pub steps: u64,
    /// The run went to a state that is not finite (out of the kinematics), and stopped there.
    pub broke: bool,
}

pub fn stop_run(m: &dyn Machine, axis: usize, acc: f64, dt: f64, seconds: f64, settle: f64) -> StopRun {
    let mut pose = mid_pose(m);
    let a = &m.axes()[axis];
    pose[axis] = a.min + (0.5 + 0.45 * acc.signum()) * (a.max - a.min);
    let motors = m.motors().len();
    let (mut state, mut hold) = (Vec::new(), vec![0.0; motors]);
    m.equilibrium(&pose, &mut state, &mut hold);
    let mut wanted: Vec<f64> = vec![0.0; pose.len()];
    wanted[axis] = acc * m.axes()[axis].max_acc;
    let (mut with, mut without) = (vec![0.0; motors], vec![0.0; motors]);
    m.feedforward_torque(&pose, &wanted, &mut with);
    m.feedforward_torque(&pose, &vec![0.0; pose.len()], &mut without);
    let push: Vec<f64> = with.iter().zip(&without).map(|(a, b)| a - b).collect();
    let torque: Vec<f64> = hold.iter().zip(&push).map(|(h, p)| h + p).collect();
    let angles = |state: &[f64]| {
        let (mut pos, mut vel) = (vec![0.0; motors], vec![0.0; motors]);
        m.motor_state(state, &mut pos, &mut vel);
        pos
    };
    let (start, energy) = (angles(&state), m.energy(&state));
    let work = |state: &[f64], torques: &[f64]| -> f64 {
        angles(state).iter().zip(&start).zip(torques).map(|((a, s), t)| t * (a - s)).sum()
    };
    let mut rk = Rk4::new(state.len());
    let mut out = StopRun { drift: 0.0, push_work: 0.0, cut: 0, steps: 0, broke: false };
    let mut left = seconds;
    while left > 0.5 * dt {
        let cut = advance_refined(m, &mut rk, &mut state, &torque, dt, SUBSTEPS) > 1;
        if cut && out.cut == 0 {
            left = left.min(settle);
        }
        (out.cut, out.steps, left) = (out.cut + u64::from(cut), out.steps + 1, left - dt);
        if !state.iter().all(|x| x.is_finite()) {
            out.broke = true;
            break;
        }
        out.push_work = out.push_work.max(work(&state, &push).abs());
        out.drift = out.drift.max((m.energy(&state) - energy - work(&state, &torque)).abs());
    }
    out
}

/// Tolerance of `loss_budget`, as a share of the work the motor torques did either way.
pub const LOSS_BUDGET_TOLERANCE: f64 = 1e-3;

/// The energy balance with losses: over a run with a strong torque pulse, the work of the motor torques
/// (sum of torque times rotor angle turned, exact for torques held over a step) equals the change of the
/// machine's energy plus the time integral of every loss power it reports (signals starting with `LOSS_PREFIX`),
/// to within `LOSS_BUDGET_TOLERANCE`. The run takes the integrator's own sub-steps (`DT / SUBSTEPS`, one each) as its
/// steps; the powers are taken at the end of each and summed times the step, which is the trapezoid rule but for the
/// two ends of the run. What is left is that rule's error on powers that change within a step (the bristles of a
/// friction contact settle within microseconds when the speed reverses), and on a power that jumps, up to half of
/// it times the step: a stop's damper takes c v^2 as soon as the axis touches it. On the linear delta, whose
/// carriages the pulse takes into their upper stops, one touches at 0.533 m/s 1.7 us before the end of a step:
/// 5000 N s/m * 0.533^2 = 1422 W, of which the trapezoid booked 0.5 * 1422 W * 62.5 us = 0.044 J where 0.002 J were
/// lost, 0.042 J off against the 0.018 J allowed; on the 15.6 us sub-steps at most 0.011 J.
/// The energy parts it reports (`energy.*`) add up to `Machine::energy`. A machine that reports no loss powers is
/// not checked.
pub fn loss_budget(m: &dyn Machine) {
    let infos = m.signal_infos();
    let pick = |prefix: &str| {
        infos.iter().enumerate().filter(|(_, s)| s.id.starts_with(prefix)).map(|(i, _)| i).collect::<Vec<_>>()
    };
    let (losses, parts) = (pick(LOSS_PREFIX), pick("energy."));
    if losses.is_empty() {
        return;
    }
    assert_eq!(parts.len(), ENERGY_PARTS.len(), "the energy parts are not all reported");
    let mut run = PulseRun::new(m, DT / SUBSTEPS as f64, 0.5, 0.1);
    run.substeps = 1;
    let start = m.energy(&run.state);
    let (mut before, mut work, mut gross, mut lost, mut signals) = (run.motor_pos(), 0.0, 0.0, 0.0, Vec::new());
    run.run(1.0, |r| {
        let after = r.motor_pos();
        let step: f64 = r.torque.iter().zip(after.iter().zip(&before)).map(|(t, (a, b))| t * (a - b)).sum();
        (work, gross, before) = (work + step, gross + step.abs(), after);
        signals.clear();
        m.signals(&r.state, &r.torque, &mut signals);
        lost += losses.iter().map(|&i| signals[i]).sum::<f64>() * r.dt;
        let (energy, sum) = (m.energy(&r.state), parts.iter().map(|&i| signals[i]).sum::<f64>());
        assert!((sum - energy).abs() <= 1e-9 * energy.abs().max(1.0), "energy parts add up to {sum}, not {energy}");
    });
    let stored = m.energy(&run.state) - start;
    let off = work - stored - lost;
    println!(
        "loss budget: work {work:.6} J (gross {gross:.6}), stored {stored:.6} J, lost {lost:.6} J, off {off:.3e} J"
    );
    assert!(
        off.abs() < LOSS_BUDGET_TOLERANCE * gross,
        "work {work} J, stored {stored} J, lost {lost} J: off by {off} J of {gross} J"
    );
}

/// Halving the time step changes the result by less than 1 %, or by less than 0.2 um (a cable robot's platform sags some
/// 13 um in the pulse).
pub fn step_convergence(m: &dyn Machine) {
    let travel = |dt: f64| {
        let mut run = PulseRun::new(m, dt, PULSE_ACC, PULSE_S);
        let start = run.tool_pos();
        run.run(1.0, |_| {});
        run.tool_pos().iter().zip(&start).map(|(p, s)| p - s).collect::<Vec<f64>>()
    };
    let (coarse, fine) = (travel(DT), travel(DT / 2.0));
    for (c, f) in coarse.iter().zip(&fine) {
        assert!(f.abs() > 1e-6, "axis did not move, the check would be empty");
        assert!((c - f).abs() < 0.01 * f.abs().max(2e-5), "step halving changed travel from {c} to {f}");
    }
}

/// Where a machine tells its `frame_momentum`, the linear momentum is the rate of the first moment of what moves: at the
/// middle of the axes, every axis moving at a tenth of its top speed, d/dt sum m r by central differences over +-1 us
/// along the state's rate equals sum m v within 1e-6 of it (plus 1e-9 N s).
pub fn frame_momentum_moves_its_first_moment(m: &dyn Machine) {
    let pose = mid_pose(m);
    let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
    m.equilibrium(&pose, &mut state, &mut torque);
    let Some(_) = m.frame_momentum(&state) else { return };
    let vel: Vec<f64> = m.axes().iter().map(|a| 0.1 * a.max_vel).collect();
    m.set_tool_velocity(&mut state, &vel);
    let mut rate = vec![0.0; state.len()];
    m.derivatives(&state, &torque, &mut rate);
    let h = 1e-6;
    let at = |s: f64| {
        let moved: Vec<f64> = state.iter().zip(&rate).map(|(x, r)| x + s * r).collect();
        m.frame_momentum(&moved).unwrap()
    };
    let (now, before, after) = (at(0.0), at(-h), at(h));
    for k in 0..3 {
        let moved = (after.first_moment[k] - before.first_moment[k]) / (2.0 * h);
        assert!(
            (moved - now.linear[k]).abs() <= 1e-6 * now.linear[k].abs() + 1e-9,
            "{k}: the first moment moves at {moved} kg m/s, the momentum is {} N s",
            now.linear[k]
        );
    }
}

/// Where a machine tells its `frame_momentum`, its weight sits at the first moment: at the middle of the axes, every
/// axis moving at a tenth of its top speed, the potential energy (`energy.potential`) changes along the state's rate as
/// -g . d/dt sum m r, by central differences over +-1 us, within 1e-6 of it (plus 1e-9 W). V + g . c is then the same
/// along any motion, as it is for any body whose weight is m g at its centre of mass.
pub fn weight_is_at_the_first_moment(m: &dyn Machine) {
    weight_is_at_the_first_moment_at(m, &mid_pose(m));
}

/// `weight_is_at_the_first_moment` at `pose`: off the middle a part whose shape changes with the pose (a beam's mode
/// under a carriage) moves its first moment with the pose too.
pub fn weight_is_at_the_first_moment_at(m: &dyn Machine, pose: &[f64]) {
    let pose = pose.to_vec();
    let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
    m.equilibrium(&pose, &mut state, &mut torque);
    let Some(f) = m.frame_momentum(&state) else { return };
    let potential = m.signal_infos().iter().position(|s| s.id == "energy.potential").expect("energy.potential");
    let vel: Vec<f64> = m.axes().iter().map(|a| 0.1 * a.max_vel).collect();
    m.set_tool_velocity(&mut state, &vel);
    let mut rate = vec![0.0; state.len()];
    m.derivatives(&state, &torque, &mut rate);
    let h = 1e-6;
    let at = |s: f64| {
        let moved: Vec<f64> = state.iter().zip(&rate).map(|(x, r)| x + s * r).collect();
        let mut out = Vec::new();
        m.signals(&moved, &torque, &mut out);
        let c = m.frame_momentum(&moved).unwrap().first_moment;
        (out[potential], (0..3).map(|k| f.gravity[k] * c[k]).sum::<f64>())
    };
    let ((v0, c0), (v1, c1)) = (at(-h), at(h));
    let (dv, dgc) = ((v1 - v0) / (2.0 * h), (c1 - c0) / (2.0 * h));
    assert!(dgc.abs() > 1e-6, "the first moment did not move vertically, the check would be empty");
    assert!(
        (dv + dgc).abs() <= 1e-6 * dgc.abs() + 1e-9,
        "the potential changes at {dv} W, the weight's -g.c at {}",
        -dgc
    );
}

/// The same config and the same commands give bit-identical traces.
pub fn determinism(m: &dyn Machine) {
    let trace = || {
        let mut run = PulseRun::new(m, DT, PULSE_ACC, PULSE_S);
        let mut bits = Vec::new();
        run.run(0.1, |r| bits.extend(r.state.iter().map(|v| v.to_bits())));
        bits
    };
    assert!(trace() == trace(), "two identical runs differ");
}

/// Appends one check against an outside number as a JSON line to the file `KS_VALIDATION_OUT` names, for the
/// validation dashboard (tools/validation_dashboard.py); nothing when the variable is unset. It asserts nothing: the
/// test's own assert stays the judge. `allowed` is the largest difference the test accepts, in the reference's unit
/// (a relative tolerance times |reference|, or the absolute one). The test is the running thread's name, as libtest
/// and nextest name it, and the source line is the caller's.
#[track_caller]
pub fn record_check(what: &str, reference: f64, simulated: f64, allowed: f64) {
    let Some(path) = std::env::var_os("KS_VALIDATION_OUT") else { return };
    let at = std::panic::Location::caller();
    let thread = std::thread::current();
    let number = |v: f64| if v.is_finite() { format!("{v:e}") } else { "null".into() };
    let line = format!(
        "{{\"test\":{},\"file\":{},\"line\":{},\"what\":{},\"reference\":{},\"simulated\":{},\"allowed\":{}}}\n",
        json_string(thread.name().unwrap_or("")),
        json_string(&at.file().replace('\\', "/")),
        at.line(),
        json_string(what),
        number(reference),
        number(simulated),
        number(allowed),
    );
    // One write per line in append mode: the tests of a run write to the same file at once.
    use std::io::Write;
    let file = std::fs::OpenOptions::new().create(true).append(true).open(&path);
    if let Err(e) = file.and_then(|mut f| f.write_all(line.as_bytes())) {
        panic!("KS_VALIDATION_OUT={}: {e}", path.to_string_lossy());
    }
}

fn json_string(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out + "\""
}

#[cfg(test)]
mod record_tests {
    #[test]
    fn a_string_is_escaped_as_json() {
        assert_eq!(super::json_string("a\"b\\c\nd ü"), r#""a\"b\\c\u000ad ü""#);
    }
}
