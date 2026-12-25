//! What the tests of several of the files share: axes, a machine, and measures of a planned path.

use super::*;
use sim_core::{AxisInfo, Machine};

pub(super) fn axes() -> [AxisInfo; 2] {
    let axis = |max_vel: f64, max_acc: f64| AxisInfo {
        id: "",
        key: "",
        unit: "m",
        min: 0.0,
        max: 1.0,
        max_vel,
        max_acc,
        max_jerk: 100.0,
    };
    [axis(0.8, 8.0), axis(0.4, 6.0)]
}

pub(super) fn axes3() -> [AxisInfo; 3] {
    let axis = |min: f64, max: f64| AxisInfo {
        id: "",
        key: "",
        unit: "m",
        min,
        max,
        max_vel: 3.0,
        max_acc: 50.0,
        max_jerk: 2500.0,
    };
    [axis(-0.6, 0.6), axis(-0.6, 0.6), axis(-1.1, -0.6)]
}

thread_local! {
    /// The steps `piece_at` has moved on from one piece to the next, on this thread.
    pub(super) static WALKED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// The pieces `piece_at` walks over while `f` runs.
pub(super) fn walked<T>(f: impl FnOnce() -> T) -> (T, usize) {
    let before = WALKED.with(|w| w.get());
    let out = f();
    (out, WALKED.with(|w| w.get()) - before)
}

/// Rates of the planned poses by differences over one cycle: the largest speed, acceleration and jerk
/// of each axis.
pub(super) fn peak_rates(points: &[(f64, Vec<f64>)], cycle: f64) -> [[f64; 2]; 3] {
    let mut peak = [[0f64; 2]; 3];
    for w in points.windows(4) {
        for i in 0..2 {
            let p = [w[0].1[i], w[1].1[i], w[2].1[i], w[3].1[i]];
            let rates = [
                (p[1] - p[0]) / cycle,
                (p[2] - 2.0 * p[1] + p[0]) / cycle.powi(2),
                (p[3] - 3.0 * p[2] + 3.0 * p[1] - p[0]) / cycle.powi(3),
            ];
            for (peak, rate) in peak.iter_mut().zip(rates) {
                peak[i] = peak[i].max(rate.abs());
            }
        }
    }
    peak
}

/// A path as points 0.05 mm apart along it, whose straight pieces cut a curve of 5 mm radius by 0.06 um at most.
pub(super) fn polyline(geo: &[Geo]) -> Vec<Vec<f64>> {
    let mut out = vec![geo[0].at(0.0)[0].clone()];
    for g in geo {
        let parts = (g.length() / 5e-5).ceil().max(1.0) as usize;
        out.extend((1..=parts).map(|k| g.at(g.length() * k as f64 / parts as f64)[0].clone()));
    }
    out
}

/// How far a point is from a path given as `polyline`: from the nearest of its straight pieces. Any number of axes.
pub(super) fn off_line(line: &[Vec<f64>], p: &[f64]) -> f64 {
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
    line.windows(2)
        .map(|w| {
            let ab: Vec<f64> = w[1].iter().zip(&w[0]).map(|(b, a)| b - a).collect();
            let ap: Vec<f64> = p.iter().zip(&w[0]).map(|(p, a)| p - a).collect();
            let t = (dot(&ab, &ap) / dot(&ab, &ab).max(1e-300)).clamp(0.0, 1.0);
            ap.iter().zip(&ab).map(|(p, b)| (p - t * b) * (p - t * b)).sum::<f64>().sqrt()
        })
        .fold(f64::INFINITY, f64::min)
}

/// A table of 1 kg on two linear axes, each driven by a motor through a pinion of 10 mm (100 rad per m): the motor's
/// torque per acceleration is 0.01 N m per m/s^2.
pub(super) struct Table {
    pub(super) axes: [AxisInfo; 2],
    pub(super) motors: [sim_core::MotorInfo; 2],
    /// The load's frequency of the drive trains (Hz) at x < 0 and at x >= 0; 0: rigid.
    pub(super) train_hz: [f64; 2],
}

impl Machine for Table {
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[sim_core::MotorInfo] {
        &self.motors
    }
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        (motors[0], motors[1]) = (tool[0] / 0.01, tool[1] / 0.01);
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        (tool[0], tool[1]) = (motors[0] * 0.01, motors[1] * 0.01);
    }
    fn state_len(&self) -> usize {
        4
    }
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        *state = vec![tool[0], tool[1], 0.0, 0.0];
        torque.fill(0.0);
    }
    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        out.copy_from_slice(&[s[2], s[3], torque[0] / 0.01, torque[1] / 0.01]);
    }
    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        pos.copy_from_slice(&s[..2]);
        vel.copy_from_slice(&s[2..]);
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        s[2..].copy_from_slice(vel);
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        (pos[0], pos[1], vel[0], vel[1]) = (s[0] / 0.01, s[1] / 0.01, s[2] / 0.01, s[3] / 0.01);
    }
    fn feedforward_torque(&self, _: &[f64], acc: &[f64], out: &mut [f64]) {
        (out[0], out[1]) = (acc[0] * 0.01, acc[1] * 0.01);
    }
    fn energy(&self, s: &[f64]) -> f64 {
        0.5 * (s[2] * s[2] + s[3] * s[3])
    }
    fn trains(&self, pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        let hz = self.train_hz[(pose[0] >= 0.0) as usize];
        vec![(hz > 0.0).then_some(sim_core::Train { hz, load_share: 0.5 }); 2]
    }
    fn set_payload_attached(&mut self, _: bool) {}
    fn signal_infos(&self) -> Vec<sim_core::SignalInfo> {
        Vec::new()
    }
    fn base_signals(&self, _: &[f64], _: &[f64], _: &mut Vec<f64>) {}
    fn scene(&self, _: &[f64], _: &mut sim_core::Scene) {}
}
