//! The numerical error the study tells (`sim_components::numerics`) against a run far finer than its own, and what it
//! does to a check that passes by less.

use sim_components::analysis::{Band, analyse_cycle_with, verdicts};
use sim_components::numerics::{Study, study};
use sim_components::{Sim, catalog, marks};
use sim_core::Config;
use sim_core::machine::MachineEntry;

fn entry(id: &str) -> &'static MachineEntry {
    sim_machines::MACHINES.iter().find(|e| e.id == id).unwrap()
}

/// `study` runs the cycle with up to four times the config's sub-steps; at 32 times the integration has no error left that
/// matters. Every check's value as configured has to lie within its told error of that run's: on a belt axis, on a delta,
/// whose cranks and rods carry the friction with bristles, and on the arm on strain wave gears.
#[test]
fn a_far_finer_run_lies_within_the_error_told() {
    let ids = ["single-axis", "delta-d3", "scara"];
    let judge = |id: &&str| {
        let entry = entry(id);
        let cfg = catalog::resolve(entry, &entry.config()).unwrap();
        let mut fine = cfg.clone();
        fine.set("sim.substeps", (32 * cfg.f64("sim.substeps").unwrap() as i64).into()).unwrap();
        fine.set("sim.step_tolerance", 0.0.into()).unwrap();
        let (found, finest) = std::thread::scope(|scope| {
            let finest = scope.spawn(|| analyse_cycle_with(&mut Sim::new(entry, &fine).unwrap(), false).unwrap());
            (study(entry, &cfg).unwrap(), finest.join().unwrap())
        });
        let finest = verdicts(&cfg, &finest).unwrap();
        for (v, n) in &found.checks {
            let fine = finest.iter().find(|f| f.check == v.check && f.motor == v.motor).unwrap();
            assert!(
                (v.value - fine.value).abs() <= n.error + 1e-9 * v.value.abs(),
                "{id} {} {:?}: {} against {}, told {n:?}",
                v.check,
                v.motor,
                v.value,
                fine.value
            );
        }
        let confirmed = found.figures.iter().filter(|f| f.numerical.confirmed()).count();
        let worst = found.figures.iter().filter(|f| f.value != 0.0).map(|f| f.numerical.error / f.value.abs());
        println!(
            "{id}: {confirmed} of {} figures at fourth order, worst {:.1e}",
            found.figures.len(),
            worst.fold(0.0, f64::max)
        );
    };
    std::thread::scope(|scope| ids.iter().for_each(|id| drop(scope.spawn(move || judge(id)))));
}

/// A check with its limit half the numerical error above its value passes, and is undecided; ten errors above it is
/// decided. An undecided one is no clean result and makes the report's result no pass.
#[test]
fn a_pass_by_less_than_the_error_is_undecided() {
    let entry = entry("single-axis");
    let mut cfg = catalog::resolve(entry, &entry.config()).unwrap();
    let settling = |found: &Study| found.checks.iter().find(|(v, _)| v.check == "settling").unwrap().clone();
    let (v, n) = settling(&study(entry, &cfg).unwrap());
    assert!(v.ok && !n.undecided && n.error > 0.0, "{v:?} {n:?}");
    let with_room = |cfg: &mut Config, room: f64| {
        cfg.set("ratings.settling_tolerance_m", (v.value + room * n.error).into()).unwrap();
        let found = study(entry, cfg).unwrap();
        let mut bands: Vec<Band> = found.checks.iter().map(|(v, _)| Band::of(v.clone())).collect();
        found.mark(&mut bands);
        (settling(&found), marks::Counts::of(&bands, false, 0))
    };
    let ((v, n), counts) = with_room(&mut cfg, 10.0);
    assert!(v.ok && !n.undecided && counts.undecided == 0, "{v:?} {n:?}");
    let ((v, n), counts) = with_room(&mut cfg, 0.5);
    assert!(v.ok && n.undecided && counts.undecided == 1 && !counts.clean(), "{v:?} {n:?}");
    let tr = sim_machines::translations("en", entry);
    let report = |numerics: bool| {
        sim_components::report::make(entry, entry.default_config, "", &cfg, &cfg, [false, numerics], &tr).unwrap()
    };
    let (unchecked, checked) = (report(false), report(true));
    assert!(unchecked.passed && !checked.passed);
    assert!(unchecked.html("en").contains(&tr.tr("report-numerics-unchecked").replace('"', "&quot;")));
    assert!(checked.html("en").contains(tr.tr("report-undecided")));
}
