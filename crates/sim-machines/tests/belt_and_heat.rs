//! Temperature feedback, belt tooth jump and the sideways vibration of the belt spans, against hand calculations.

mod hand;

use sim_components::analysis::{BUDGET_TOLERANCE, WARM_START_PASSES, analyse_cycle, verdicts};
use sim_components::{Command, Sim};
use sim_core::{Config, MachineEntry};
use sim_machines::MACHINES;

fn edited(entry: &MachineEntry, edits: &[&str]) -> Config {
    let mut cfg = hand::config(entry);
    for edit in edits {
        cfg.set_text(edit).unwrap();
    }
    cfg
}

fn signal(sim: &Sim, id: &str) -> f64 {
    let mut sample = Vec::new();
    sim.sample(&mut sample);
    sample[sim.signal_index(id).unwrap_or_else(|| panic!("no signal {id}"))]
}

/// Viscosity factor of the configs' law (B 4000 K, ambient and reference 20 °C) at a rise.
fn viscosity(rise: f64) -> f64 {
    (4000.0 * (1.0 / (293.15 + rise) - 1.0 / 293.15)).exp()
}

/// With effects.thermal_feedback, at a fixed rise of 30 K the guides' viscous friction is exp(4000 (1/323.15 -
/// 1/293.15)) = 0.281749 of the configured one, their Coulomb level stays, and effects.temperature's hand-set factor
/// (1.5) is not used; at 0 K they are as configured. A gearbox's loss in a cruise falls with the share of it that is
/// viscous: (1 - 0.967956) / (1 - 0.95) = 0.64088 of what it was (the same share whatever the efficiency at 20 °C).
/// The guides are the friction contacts with a `[friction_<axis>]` table; a machine without effects.temperature (it has
/// no hand-set factors) is run without it. The gearbox's no-load drag (effects.gearbox_drag, on in the deltas' configs)
/// is off: with it the teeth are loss-free and the drag follows the oil by its own law (`mech::GearDrag`, tested there).
#[test]
fn with_thermal_feedback_friction_and_gearbox_loss_follow_the_temperature() {
    for entry in MACHINES.iter().copied() {
        if let Some((ratio, low, high)) = judge(entry, !SEALS_LOAD_THE_GEAR_AT_ONCE.contains(&entry.id)) {
            assert!(ratio > low - 0.005 && ratio < high + 0.005, "{}: {ratio} not within {low} to {high}", entry.id);
        }
    }
}

/// Machines whose gear torque is solved from the torque balance at the rotor (a rigid gearbox): the motor shaft's seals
/// follow the oil too (thermal_feedback.seal_viscosity_exponent, tested in mech.rs), and in the state warmed at once
/// below their lower torque passes into the gearbox at once, which the ratio leaves out. The crane's bridge, whose
/// wheels roll against 58 N: the seals took 0.06 of the 0.16 N m of the cruise, and the gear's loss rose to 0.672 of
/// itself (bounds 0.627 to 0.641; 0.641 with the motor's friction off). Where the gear's torque is its twist's, the
/// seals do not enter: every other machine keeps the bounds with the motor's friction on, and the 23 measured both
/// ways have the same ratio on and off, to 1e-4 (16 November 2026). On these the motor's friction is off.
const SEALS_LOAD_THE_GEAR_AT_ONCE: &[&str] = &["overhead-crane"];

/// The run of `with_thermal_feedback_friction_and_gearbox_loss_follow_the_temperature` on one machine, the motor's
/// friction (its seals) on or off: the warm gearbox's loss over the cold one's and the bounds it must lie in. `None`
/// without a gearbox that warms.
fn judge(entry: &'static MachineEntry, seals: bool) -> Option<(f64, f64, f64)> {
    let mut cfg = edited(entry, &["effects.part_heating = true", "effects.thermal_feedback = true"]);
    let friction = if seals { "effects.motor_friction = true" } else { "effects.motor_friction = false" };
    // No input shaper: one that follows the pose cruises 6e-8 m/s off its speed while another axis moves (the crane's).
    let switches =
        ["effects.temperature = true", "effects.gearbox_drag = false", "effects.input_shaping = false", friction];
    for switch in switches {
        if cfg.bool(switch.split(' ').next().unwrap()).is_ok() {
            cfg.set_text(switch).unwrap();
        }
    }
    // A speed limit at which the move below cruises: its S-curve ramps take v^2 / a + v a / j, here at most 0.8 of
    // the move (the knife roll's 6.8 rad do not hold its 20 rad/s: 17.2 rad/s).
    let axis = (entry.build)(&cfg).unwrap().axes()[0].clone();
    let (d, a, lead) = (
        axis.max - 0.05 * axis.max - axis.min - 0.05 * (axis.max - axis.min),
        axis.max_acc,
        axis.max_acc / axis.max_jerk,
    );
    let v = 0.5 * a * ((lead * lead + 3.2 * d / a).sqrt() - lead);
    if v < axis.max_vel {
        cfg.set_text(&format!("axis.{}.max_velocity_{}_s = {v:?}", axis.id, axis.unit)).unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let guide = |id: &str| cfg.get(&format!("friction_{}", id.trim_start_matches("axis."))).is_ok();
    let contacts: Vec<_> =
        sim.machine.friction_contacts().into_iter().enumerate().filter(|(_, c)| guide(c.id)).collect();
    for (i, contact) in contacts.iter().map(|(i, c)| (*i, c)) {
        let table = format!("friction_{}", contact.id.trim_start_matches("axis."));
        let [coulomb, viscous, _] = sim.machine.friction_curve(i, 0.5, 1.0);
        assert_eq!(
            (coulomb, viscous),
            (
                cfg.f64(&format!("{table}.coulomb_n")).unwrap(),
                0.5 * cfg.f64(&format!("{table}.viscous_n_s_m")).unwrap()
            ),
            "{}",
            entry.id
        );
    }
    // Into a cruise, then the same state with every part 30 K warm. From near the low end of the range, as the long
    // moves of control.rs: from the start pose the D2's 228 mm peaked at 2.91 m/s of its 3, and the loop waiting for
    // the cruise stepped on for ever.
    let axis = sim.machine.axes()[0].clone();
    let mut low = sim.control.set_pos.clone();
    low[0] = low[0].min(axis.min + 0.05 * (axis.max - axis.min));
    sim.command(Command::MoveTo(low)).unwrap();
    while sim.control.busy() {
        sim.step();
    }
    let mut target: Vec<f64> = cfg.f64s("start.pose").unwrap();
    target[0] = axis.max - 0.05 * axis.max;
    sim.command(Command::MoveTo(target)).unwrap();
    while sim.control.busy()
        && (signal(&sim, &format!("axis.{}.velocity_setpoint", axis.id)) - axis.max_vel).abs() > 1e-9
    {
        sim.step();
    }
    assert!(sim.control.busy(), "{}: the move ended without a cruise at {} {}/s", entry.id, axis.max_vel, axis.unit);
    sim.run(0.1, |_| {});
    // The first gearbox that warms, which the move of axis 0 drives; the wafer handler's first is its column's,
    // which stands while the arm reaches out along r (its axis 0): there the upper arm's, motor 2's.
    let first = if entry.id == "wafer-handler" { "gearbox_2" } else { "" };
    let gearbox = sim
        .heated
        .iter()
        .position(|h| h.part.kind == "gearbox" && (first.is_empty() || h.part.id == first))
        .map(|i| format!("power.{}", sim.heated[i].part.id));
    let cold = gearbox.as_ref().map(|id| signal(&sim, id));
    for part in &mut sim.heated {
        part.rise = 30.0;
    }
    sim.feed_temperatures_back();
    for (i, contact) in contacts.iter().map(|(i, c)| (*i, c)) {
        let table = format!("friction_{}", contact.id.trim_start_matches("axis."));
        let [coulomb, viscous, _] = sim.machine.friction_curve(i, 0.5, 1.0);
        let by_hand = 0.5 * cfg.f64(&format!("{table}.viscous_n_s_m")).unwrap() * 0.281749;
        assert!(
            coulomb == cfg.f64(&format!("{table}.coulomb_n")).unwrap() && (viscous - by_hand).abs() < 1e-5,
            "{}: {viscous} N against {by_hand} N",
            entry.id
        );
    }
    let (id, cold) = (gearbox?, cold?);
    let warm = signal(&sim, &id);
    // The gearbox's own shortfall 1 - g falls to 0.64088 of itself; that of a screw, a rack or a crane's driven wheel behind
    // it (efficiency e) stays: with the stacker crane's wheel of 98 % behind 96 % the ratio is 0.751 to 0.762. The loss is T w (1 - eta) with the torque into the gearbox set, T w (1 - eta) / eta with the torque
    // out of it set, eta = g e; the ratio warm to cold lies between the two (by hand 0.6409 and 0.6338 for a
    // gearbox of 97 %, 0.6409 and 0.5724 for a strain wave gear's 75 %).
    // The gearbox's own efficiency, `[gearbox.<motor>]` over `[gearbox]` where its motor has its own (an arm on a
    // track: its track's planetary gearbox of 96 % beside the arm's strain wave gears of 75 %).
    let motor = id.trim_start_matches("power.gearbox_");
    let own = sim_components::catalog::motor_config(&cfg, motor).unwrap();
    let g = own.f64("gearbox.efficiency").unwrap();
    // A joint that slides (its force in N) runs on the rack or screw behind its gearbox, an arm's track too.
    let slides = sim.signal_infos().iter().any(|s| s.id == format!("joint.{motor}.force") && s.unit == "N");
    // An arm's heated gearboxes are those of its turning joints, with nothing behind them, as the parallel
    // SCARA's first (its screw is the quill's) and the wafer handler's arm (its screw is the lift's).
    let e = if !slides
        && (cfg.get("arm.gear_ratios").is_ok() || ["parallel-scara", "wafer-handler"].contains(&entry.id))
    {
        1.0
    } else {
        ["rack.efficiency", "screw.efficiency", "travel.efficiency"].iter().find_map(|k| cfg.f64(k).ok()).unwrap_or(1.0)
    };
    let warm_eta = (1.0 - 0.64088 * (1.0 - g)) * e;
    let (input_set, output_set) =
        ((1.0 - warm_eta) / (1.0 - g * e), (1.0 - warm_eta) / warm_eta / ((1.0 - g * e) / (g * e)));
    let ratio = warm / cold;
    Some((ratio, output_set.min(input_set), output_set.max(input_set)))
}

/// A guide at constant speed with the feedback on settles where its heat flow balances its loss, which now falls as
/// it warms: rise = R (lambda F_c + b nu(rise) / nu_ref v) v. Single axis, R 2 K/W, at 1 m/s with lambda =
/// (200 + 6 g) / (200 + 4 g) = 1.08199: rise = 2 (16.230 + 20 nu(rise) / nu_ref), solved by hand by iteration from 72.46 K
/// (the rise without the feedback) to 40.18 K, where nu / nu_ref = 0.1943. The run's own speed and load scale are used
/// for the balance; it is solved here by bisection.
#[test]
fn a_guide_settles_where_its_loss_and_heat_flow_balance() {
    let entry = &machine_single_axis::ENTRY;
    let mut cfg = edited(
        entry,
        &[
            "effects.part_heating = true",
            "effects.thermal_feedback = true",
            "thermal.guide_time_constant_s = 0.02",
            "thermal.guide_resistance_k_w = 2.0",
        ],
    );
    cfg.set_text("start.pose = [0.05]").unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let part = sim.heated.iter().position(|h| h.part.id == "guide_x").unwrap();
    sim.command(Command::MoveTo(vec![0.95])).unwrap();
    while (signal(&sim, "axis.x.velocity_setpoint") - 1.0).abs() > 1e-9 {
        sim.step();
    }
    // Fourteen time constants of cruise.
    sim.run(0.28, |sim| {
        assert!((signal(sim, "axis.x.velocity_setpoint") - 1.0).abs() < 1e-9, "the move stopped cruising")
    });
    let (scale, v) = (signal(&sim, "axis.x.friction_load_scale"), signal(&sim, "axis.x.friction_speed"));
    let balance = |rise: f64| 2.0 * (scale * 15.0 + 20.0 * viscosity(rise) * v) * v - rise;
    let (mut low, mut high) = (0.0, 100.0);
    for _ in 0..60 {
        let mid = 0.5 * (low + high);
        if balance(mid) > 0.0 { low = mid } else { high = mid }
    }
    let rise = sim.heated[part].rise;
    assert!((rise - low).abs() < 0.01 * low, "{rise} K against {low} K");
    assert!((low - 40.18).abs() < 0.5, "the balance at the run's speed {v} m/s and scale {scale}: {low} K");
}

/// effects.thermal_warm_start with a winding whose resistance rises with its temperature (effects.winding_heating,
/// copper 0.39 %/K). Single axis, its shipped cycle, the motor's rated current set to 0.5 A so that the winding warms
/// well, and its stall current with it (the shipped motor has the two equal: no iron loss, effects.iron_loss, and the
/// copper loss referred to the rated current): the cycle's RMS current 0.44604 A (with the machine's friction in the
/// feedforward; 0.4458 A without) settles it at q / (1 - 0.0039 q),
/// q = 100 K / (1 + 0.0039 * 100) * (0.44604 / 0.5)^2 = 57.25 K: at 73.71 K. Started warm, the measured pass's copper
/// loss is R (1 + 0.0039 * 73.71) I^2 = 4 ohm * 1.28747 * 0.44604^2 A^2 = 1.0246 W; from cold 4 * 0.44604^2 = 0.7958 W, as if
/// the winding stayed at ambient.
#[test]
fn a_winding_started_warm_loses_the_hand_calculated_copper_power_at_its_settled_rise() {
    let entry = &machine_single_axis::ENTRY;
    let run = |warm: bool| {
        let cfg = edited(
            entry,
            &[
                &machine_single_axis::HAND_VALUES[..],
                &[
                    "effects.gearbox_drag = false",
                    "effects.gearbox_lost_motion = false",
                    "effects.motor_stiction = false",
                    "motor.rated_current_a = 0.5",
                    "motor.stall_current_a = 0.5",
                    &format!("effects.thermal_warm_start = {warm}"),
                ],
            ]
            .concat(),
        );
        let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        let copper =
            load.budget.as_ref().unwrap().rows.iter().find(|r| r.id == "copper.m").unwrap().energy / load.duration;
        (load, copper)
    };
    let by_hand = |rms: f64, rise: f64| 4.0 * (1.0 + 0.0039 * rise) * rms * rms;
    let ((cold, cold_loss), (warm, warm_loss)) = (run(false), run(true));
    let (c, w) = (&cold.motors[0], &warm.motors[0]);
    assert!(cold.warm_start.is_none() && warm.warm_start.is_some_and(|s| s.converged()), "{:?}", warm.warm_start);
    assert!(
        (w.rms_current - 0.44604).abs() < 5e-4 && (w.winding_rise - 73.71).abs() < 0.1,
        "{} A, {} K",
        w.rms_current,
        w.winding_rise
    );
    assert!(
        (warm_loss - by_hand(w.rms_current, w.winding_rise)).abs() < 2e-3 * warm_loss,
        "{warm_loss} W, by hand {} W",
        by_hand(w.rms_current, w.winding_rise)
    );
    assert!((warm_loss - 1.0231).abs() < 5e-3 * 1.0231, "{warm_loss} W");
    // From cold the winding warms by a fifth of a kelvin over the two passes (time constant 30 min).
    assert!(
        (cold_loss - by_hand(c.rms_current, 0.0)).abs() < 2e-3 * cold_loss,
        "{cold_loss} W, by hand {} W",
        by_hand(c.rms_current, 0.0)
    );
}

/// A guide with effects.thermal_feedback, started warm: the single axis's shipped cycle with the parts warming
/// (part_heating) settles its guide where loss and heat flow balance, now at 10.03 K (12.51 K judged from cold: its
/// viscous friction falls as it warms). The measured pass ran with the guide there, so its viscous friction at 0.5 m/s
/// is 0.5 m/s * 20 N s/m * nu(10.03 K) / nu_ref = 10 N * exp(4000 K (1/303.18 K - 1/293.15 K)) = 10 N * 0.63673 =
/// 6.3673 N, where the cold start had 10 N at the start and 5.721 N only at the rise it would have settled at.
#[test]
fn a_guide_started_warm_has_the_hand_calculated_friction_at_its_settled_rise() {
    let entry = &machine_single_axis::ENTRY;
    let cfg = edited(
        entry,
        &["effects.part_heating = true", "effects.thermal_feedback = true", "effects.thermal_warm_start = true"],
    );
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let load = analyse_cycle(&mut sim).unwrap();
    let start = load.warm_start.unwrap();
    assert!(start.converged() && start.passes >= 1 && start.passes <= WARM_START_PASSES, "{start:?}");
    let settled = load.part_rises.iter().find(|(p, _)| p.id == "guide_x").unwrap().1;
    assert!((settled - 10.03).abs() < 0.05, "{settled} K");
    // The guide ran the pass at that rise, within the tolerance and what it drifted over 2.2 s of a 40 min time constant.
    let now = sim.heated.iter().find(|h| h.part.id == "guide_x").unwrap().rise;
    assert!((now - settled).abs() < 0.15, "{now} K against {settled} K");
    let guide = sim.machine.friction_contacts().iter().position(|c| c.id == "axis.x").unwrap();
    let viscous = sim.machine.friction_curve(guide, 0.5, 1.0)[1];
    assert!(
        (viscous - 10.0 * viscosity(settled)).abs() < 2e-3 * viscous && (viscous - 6.3673).abs() < 0.01 * 6.3673,
        "{viscous} N, by hand {} N",
        10.0 * viscosity(settled)
    );
    let cold = edited(
        entry,
        &["effects.part_heating = true", "effects.thermal_feedback = true", "effects.thermal_warm_start = false"],
    );
    let cold = analyse_cycle(&mut Sim::new(entry, &cold).unwrap()).unwrap();
    assert!(
        cold.warm_start.is_none()
            && (cold.part_rises.iter().find(|(p, _)| p.id == "guide_x").unwrap().1 - 12.51).abs() < 0.05
    );
}

/// The warm start converges on the default T-gantry within its pass limit, its windings alone (the shipped switches)
/// and with the parts warming and acting back (part_heating, thermal_feedback), and says so in its verdict row.
#[test]
fn the_warm_start_converges_on_the_default_t_gantry_within_its_pass_limit() {
    let entry = &machine_t_gantry::ENTRY;
    for edits in [&[][..], &["effects.part_heating = true", "effects.thermal_feedback = true"][..]] {
        let cfg = edited(entry, edits);
        let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        let start = load.warm_start.unwrap();
        assert!(start.converged() && start.passes >= 1 && start.passes <= WARM_START_PASSES, "{edits:?}: {start:?}");
        let row = verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "thermal-warm-start").unwrap();
        assert!(row.ok && row.value == start.change, "{row:?}");
    }
}

/// Single axis standing upright (incline 90 degrees) and holding at x = 0.1 m: the carriage hangs on section 2,
/// T2 - T1 = W, and the sections share their belt, so (to first order in the strain) T1 = P - W L2 / (L1 + L2) with
/// L1 = 0.25 m, L2 = 2.35 m. The teeth climb out at W > c T1, c = 2.4 * 10 * 0.005 / 0.02 = 6:
/// W = 6 P / (1 + 6 L2 / (L1 + L2)) = 1800 / 6.42308 = 280.24 N, 28.576 kg. At 2 % less nothing jumps in a second of
/// holding; at 2 % more the belt slides towards the tight side and the first jump ends exactly one pitch on, u = -5 mm.
#[test]
fn the_belt_teeth_jump_at_the_hand_calculated_pull() {
    let entry = &machine_single_axis::ENTRY;
    let hold = |share: f64| {
        let payload = share * 28.5765 - 4.0;
        let cfg = edited(
            entry,
            &[
                "effects.belt_tooth_jump = true",
                "effects.tooth_meshing = false",
                "effects.torque_ripple = false",
                "geometry.incline_deg = 90.0",
                &format!("mass.payload_kg = {payload}"),
            ],
        );
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let (t1, t2) = (signal(&sim, "belt.1.tension"), signal(&sim, "belt.2.tension"));
        assert!(
            (t2 - t1 - share * 280.24).abs() < 0.01 * 280.0 && (t1 - (300.0 - share * 280.24 * 2.35 / 2.6)).abs() < 1.0,
            "{t1} N, {t2} N"
        );
        let mut first = None;
        for _ in 0..16000 {
            sim.step();
            if first.is_none() && signal(&sim, "pulley.m.tooth_jumps") >= 1.0 {
                first = Some(signal(&sim, "pulley.m.tooth_slip"));
            }
        }
        first
    };
    assert_eq!(hold(0.98), None);
    assert_eq!(hold(1.02), Some(-0.005));
}

/// The same hold with the teeth in mesh from the belt's wrap (effects.belt_wrap): the belt wraps the motor pulley by
/// half a turn, so c = 2.4 pi = 7.539822 in place of 6, and W = c P / (1 + c L2 / (L1 + L2)) = 2261.947 / 7.814839 =
/// 289.4425 N, 29.5149 kg. At 2 % less nothing jumps (where 6 would have let the teeth go at 280.24 N), at 2 % more the
/// first jump ends one pitch on.
#[test]
fn with_the_wrap_the_belt_teeth_jump_at_the_pull_of_half_a_turn() {
    let entry = &machine_single_axis::ENTRY;
    let hold = |share: f64| {
        let payload = share * 29.5149 - 4.0;
        let cfg = edited(
            entry,
            &[
                "effects.belt_tooth_jump = true",
                "effects.belt_wrap = true",
                "effects.tooth_meshing = false",
                "effects.torque_ripple = false",
                "geometry.incline_deg = 90.0",
                &format!("mass.payload_kg = {payload}"),
            ],
        );
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let mut first = None;
        for _ in 0..16000 {
            sim.step();
            if first.is_none() && signal(&sim, "pulley.m.tooth_jumps") >= 1.0 {
                first = Some(signal(&sim, "pulley.m.tooth_slip"));
            }
        }
        first
    };
    assert_eq!(hold(0.98), None);
    assert_eq!(hold(1.02), Some(-0.005));
}

/// Teeth that jump in a cycle fail "belt-tooth-jump", and what they take closes the energy budget like every other
/// loss: the single axis with 90 N of pretension, where its acceleration pulls the slack side below a sixth of the
/// pull (with 100 N the slack side keeps 20.9 N against 119.5 N of pull, just above a sixth, and nothing jumps).
/// Once they jump, they go on jumping (240 jumps, 11.3 J). The budget closes to 1 % here, not to the 0.1 % of the
/// other configs: a jump is found at the end of a base step, so it lands up to a step late. Measured 0.33 %, 0.21 %
/// and 0.14 % at the base step, its half and its quarter (with the current cycle along) on Windows, and 0.61 % at the
/// base step on Linux, where the 240 jumps fall a little differently with the platform's floating-point library. A
/// budget that left the jumps out would miss their 11.3 J, 15 % of the supply.
#[test]
fn jumping_teeth_fail_the_check_and_close_the_energy_budget() {
    let entry = &machine_single_axis::ENTRY;
    let cfg = edited(entry, &["effects.belt_tooth_jump = true", "belt.pretension_n = 90.0"]);
    let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    let jumps = load.belt_tooth_jumps.unwrap();
    assert!(jumps > 0.0, "no jump");
    let budget = load.budget.as_ref().unwrap();
    let lost = budget.rows.iter().find(|r| r.id == "power.tooth_jump").unwrap().energy;
    assert!(
        lost > 0.0 && budget.unaccounted().abs() < 10.0 * BUDGET_TOLERANCE * budget.supply,
        "{jumps} jumps, {lost} J in them, {} J of {} J not accounted for",
        budget.unaccounted(),
        budget.supply
    );
    let v = verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "belt-tooth-jump").unwrap();
    assert!(!v.ok && v.value == jumps && v.limit == 0.0);
    // The default config's teeth hold: the check passes.
    let cfg = edited(entry, &["effects.belt_tooth_jump = true"]);
    let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    assert_eq!(load.belt_tooth_jumps, Some(0.0));
}

/// The spans at rest, single axis at x = 0.1 m with 300 N and 0.1 kg/m: f1 = sqrt(3000) / (2 L), L = 0.25, 1.3 and
/// 1.05 m: 109.545, 21.066 and 26.082 Hz; nothing excites them at rest. The T-gantry's first span (clamp down to the
/// carriage idler, 0.15 m + z) at its start pose by the same formula.
///
/// In the cycle's cruise at 1 m/s the teeth mesh at 1 / 0.005 = 200 Hz. With 1.109e-3 kg/m the span of 1.3 m has
/// 300 N / 1.109e-3 = sqrt -> 520.1 m/s, f1 = 200.0 Hz: "belt-span-resonance" fails; with the 0.1 kg/m of the config
/// every span stays below 110 Hz and the check passes with the cap of 1.
#[test]
fn a_span_vibrates_at_its_string_frequency_and_a_cruise_on_resonance_fails() {
    let entry = &machine_single_axis::ENTRY;
    let sim = Sim::new(
        entry,
        &edited(entry, &[&machine_single_axis::HAND_VALUES[..], &["effects.belt_span_vibration = true"]].concat()),
    )
    .unwrap();
    for (i, by_hand) in [(1, 109.5445), (2, 21.06625), (3, 26.08203)] {
        let f = signal(&sim, &format!("belt.span.{i}.frequency"));
        assert!((f - by_hand).abs() < 1e-3, "span {i}: {f} Hz against {by_hand} Hz");
    }
    assert_eq!(signal(&sim, "belt.span_detuning"), 1.0);
    let gantry = &machine_t_gantry::ENTRY;
    let cfg = sim_core::testkit::by_hand(edited(
        gantry,
        &[&machine_t_gantry::HAND_VALUES[..], &["effects.belt_span_vibration = true"]].concat(),
    ));
    let sim = Sim::new(gantry, &cfg).unwrap();
    let (z, t1) = (cfg.f64s("start.pose").unwrap()[1], signal(&sim, "belt.1.tension"));
    let by_hand = (t1 / 0.1f64).sqrt() / (2.0 * (0.15 + z));
    assert!((signal(&sim, "belt.span.1.frequency") - by_hand).abs() < 1e-9 * by_hand);
    let judged = |mass: &str| {
        let cfg = edited(
            entry,
            &[&machine_single_axis::HAND_VALUES[..], &["effects.belt_span_vibration = true", mass]].concat(),
        );
        let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "belt-span-resonance").unwrap()
    };
    let on = judged("belt.mass_kg_m = 1.109e-3");
    assert!(!on.ok && on.value < 0.1 && on.limit == 0.1, "{on:?}");
    let off = judged("belt.mass_kg_m = 0.1");
    assert!(off.ok && off.value == 1.0, "{off:?}");
}

/// The gearbox's drag warms the gearbox, not the motor (effects.gearbox_drag with part_heating). The single axis at its
/// cruise of 1 m/s turns its pulley (20 mm) at 50 rad/s and its motor at 5 * 50 = 250 rad/s: by Palmgren's law the drag
/// is 0.125 N m (250 / 314.159)^(2/3) = 0.107342 N m, 26.8355 W. With the efficiency off and no lost motion the drag is
/// the gearbox's whole loss in a cruise; with a time constant of 1 ms the gearbox's rise follows it, 2 K/W * 26.8355 W
/// = 53.671 K. The motor's friction row keeps its own share: its torque at the shaft less the drag.
#[test]
fn the_gearbox_drag_warms_the_gearbox_to_its_resistance_times_the_drag_power() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = edited(
        entry,
        &[
            "effects.part_heating = true",
            "effects.gearbox_drag = true",
            "effects.gearbox_efficiency = false",
            "effects.gearbox_lost_motion = false",
            "effects.thermal_feedback = false",
            "thermal.gearbox_resistance_k_w = 2.0",
            "thermal.gearbox_time_constant_s = 1e-3",
        ],
    );
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let axis = sim.machine.axes()[0].clone();
    let mut target = sim.control.set_pos.clone();
    target[0] = axis.max - 0.05 * axis.max;
    sim.command(Command::MoveTo(target)).unwrap();
    while sim.control.busy() && (signal(&sim, "axis.x.velocity_setpoint") - 1.0).abs() > 1e-9 {
        sim.step();
    }
    sim.run(0.02, |_| {});
    assert!(sim.control.busy(), "the move ended without a cruise");
    let gearbox = sim.heated.iter().find(|h| h.part.kind == "gearbox").unwrap();
    assert!((gearbox.loss_power - 26.8355).abs() < 0.01 * 26.8355, "{} W", gearbox.loss_power);
    assert!((gearbox.rise - 53.671).abs() < 0.01 * 53.671, "{} K", gearbox.rise);
}

/// effects.thermal_warm_start with effects.motor_thermal_nodes and effects.iron_loss (single axis, winding share s = 0.3):
/// each pass starts the housing where the winding's rise settles it, (1 - s) * rise + s * (1 - s) * h with h the iron
/// heating (`analysis::housing_at`), not at (1 - s) * rise. So the measured pass ends with the housing at the rise the
/// pass settles it at, within what it drifts in 2 s of its 37 min time constant, where the old start left it
/// s * (1 - s) * h too low.
#[test]
fn a_warm_start_with_iron_loss_starts_the_housing_where_it_settles() {
    let entry = &machine_single_axis::ENTRY;
    let cfg = edited(
        entry,
        &[
            "effects.motor_thermal_nodes = true",
            "effects.thermal_warm_start = true",
            "motor.rated_current_a = 0.5",
            "motor.stall_current_a = 0.7",
        ],
    );
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let load = analyse_cycle(&mut sim).unwrap();
    assert!(load.warm_start.is_some_and(|s| s.converged()), "{:?}", load.warm_start);
    let (m, p) = (&load.motors[0], sim.control.drive_params_of(0));
    let (s, h) = (p.thermal_nodes.as_ref().unwrap().winding_share, p.iron_heating(m.iron_loss));
    let gap = s * (1.0 - s) * h;
    let now = sim.control.drives[0].housing_rise;
    println!("housing {now} K, settled {} K, winding {} K, s(1-s)h {gap} K", m.housing_rise, m.winding_rise);
    assert!((now - m.housing_rise).abs() < 0.1 * gap, "{now} K against {} K (gap {gap} K)", m.housing_rise);
}
