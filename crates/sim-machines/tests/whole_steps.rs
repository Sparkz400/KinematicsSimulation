//! `sim.step_tolerance`: a base step is taken whole where its error allows it, and in `sim.substeps` where not.

use sim_components::{Command, Sim};
use sim_core::MachineEntry;
use sim_machines::MACHINES;

/// One second of the cycle: per motor the RMS torque and the peak current, per axis the RMS following error, each with the
/// size it is judged by; and the share taken whole of the base steps for which the machine asks no finer ones (`cuts`), not
/// a number where there are none.
fn figures(entry: &MachineEntry, edits: &[String]) -> (Vec<(String, f64, f64)>, f64) {
    let mut cfg = entry.config();
    edits.iter().for_each(|e| cfg.set_text(e).unwrap());
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let ids: Vec<String> = sim.signal_infos().into_iter().map(|s| s.id).collect();
    let judged: Vec<usize> = (0..ids.len())
        .filter(|&i| {
            let own = ids[i].starts_with("motor.") && [".torque", ".current"].iter().any(|e| ids[i].ends_with(e));
            own || (ids[i].starts_with("axis.") && ids[i].ends_with(".following_error"))
        })
        .collect();
    let (mut sums, mut peaks, mut row) = (vec![0.0; judged.len()], vec![0.0f64; judged.len()], Vec::new());
    let mut steps = 0.0;
    sim.run(1.0, |s| {
        s.sample(&mut row);
        steps += 1.0;
        for (at, &i) in judged.iter().enumerate() {
            sums[at] += row[i] * row[i];
            peaks[at] = peaks[at].max(row[i].abs());
        }
    });
    let of = |(at, &i): (usize, &usize)| (ids[i].clone(), f64::sqrt(sums[at] / steps), peaks[at]);
    (judged.iter().enumerate().map(of).collect(), sim.whole_steps as f64 / (steps - sim.refined_steps as f64))
}

/// The bound `sim.step_tolerance` is chosen for: on every shipped machine the RMS torques, currents and following errors
/// over a second of the cycle are within 0.5 % of their peak of those at eight times the config's sub-steps, all fixed.
/// (A signal that stays under 1e-6 is an axis that stands still.) And most steps are taken whole, or the speed is not
/// what it is for; but where the machine itself asks for finer ones (the belt conveyor, whose belt creeps on its drum).
#[test]
fn whole_steps_give_the_figures_of_fine_ones() {
    let left: Vec<String> = std::thread::scope(|scope| {
        let runs: Vec<_> = MACHINES
            .iter()
            .map(|entry| {
                scope.spawn(move || {
                    let fine = 8.0 * entry.config().f64("sim.substeps").unwrap();
                    let fixed = [format!("sim.substeps = {fine}"), "sim.step_tolerance = 0.0".into()];
                    let ((shipped, whole), (exact, none)) = (figures(entry, &[]), figures(entry, &fixed));
                    assert!(none == 0.0 || none.is_nan(), "{}: a tolerance of 0 takes none whole", entry.id);
                    let mut left = Vec::new();
                    if whole < 0.5 {
                        left.push(format!("{}: {whole:.3} whole", entry.id));
                    }
                    for ((id, a, _), (_, b, peak)) in shipped.iter().zip(&exact).filter(|(_, b)| b.2 > 1e-6) {
                        // (Not a number fails.)
                        let within = (a - b).abs() < 5e-3 * *peak;
                        if !within {
                            left.push(format!("{} {id}: {a:.5e} for {b:.5e}, peak {peak:.3e}", entry.id));
                        }
                    }
                    left
                })
            })
            .collect();
        runs.into_iter().flat_map(|r| r.join().unwrap()).collect()
    });
    assert!(left.is_empty(), "{left:#?}");
}

/// A step the fastest rate does not allow is found by its error, not by the run blowing up: the slides' bristles of the
/// linear delta relax at sigma_0 |v| / g(v), which passes RK4's bound of 2.785 / 62.5 us = 44 560 1/s at speed. Every step
/// taken whole, whatever its error, its run ends in no number.
#[test]
fn a_step_too_long_for_the_friction_is_taken_again_finer() {
    let entry = sim_machines::find("delta-linear").unwrap();
    let finite = |tolerance: &str| {
        let (figures, whole) = figures(entry, &[format!("sim.step_tolerance = {tolerance}")]);
        (figures.iter().all(|(_, rms, peak)| rms.is_finite() && peak.is_finite()), whole)
    };
    let (shipped, share) = finite(&entry.config().f64("sim.step_tolerance").unwrap().to_string());
    assert!(shipped && share < 1.0, "{share}");
    assert!(!finite("1.0e9").0);
}
