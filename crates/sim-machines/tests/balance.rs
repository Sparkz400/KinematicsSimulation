//! Counterweights, gas springs and springs on the axes (`[[balancer]]`, sim_core::balance) on every kind of machine that
//! takes them: against values worked out by hand, and against energy, loss budget and momentum.

use sim_components::analysis::{Verdict, analyse_cycle, verdicts};
use sim_components::{Sim, set_config_text};
use sim_core::testkit::{self, record_check};
use sim_core::{Config, Machine, MachineEntry};
use sim_machines::{find, load_file};
use std::path::Path;

const G: f64 = 9.80665;

fn entry(id: &str) -> &'static MachineEntry {
    let file = || load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(id)).unwrap();
    find(id).unwrap_or_else(file)
}

fn with(entry: &MachineEntry, mut cfg: Config, balancer: &str, edits: &[&str]) -> Config {
    let given = format!("balancer = [{balancer}]");
    for edit in [&given, "effects.balancer = true"].iter().chain(edits) {
        set_config_text(entry, &mut cfg, edit).unwrap_or_else(|e| panic!("{edit}: {e:?}"));
    }
    cfg
}

fn build(entry: &MachineEntry, cfg: &Config) -> Box<dyn Machine> {
    (entry.build)(cfg).unwrap()
}

fn close(what: &str, by_hand: f64, got: f64) {
    let allowed = 1e-9 * by_hand.abs().max(1.0);
    record_check(what, by_hand, got, allowed);
    assert!((got - by_hand).abs() <= allowed, "{what}: {got} against {by_hand}");
}

fn signal(m: &dyn Machine, s: &[f64], torque: &[f64], id: &str) -> f64 {
    let mut out = Vec::new();
    m.signals(s, torque, &mut out);
    out[m.signal_infos().iter().position(|i| i.id == id).unwrap_or_else(|| panic!("no {id}"))]
}

/// A vertical rigid axis that moves 10 kg in all (rotor, pulleys and belt taken off).
fn lift(balancer: &str) -> (Config, Box<dyn Machine>) {
    let e = entry("single-axis");
    let cfg = with(
        e,
        machine_single_axis::lossless_config(),
        balancer,
        &[
            "geometry.incline_deg = 90.0",
            "effects.belt_stretch = false",
            "effects.belt_mass = false",
            "motor.rotor_inertia_kgm2 = 1.0e-15",
            "pulley.inertia_kgm2 = 1.0e-15",
            "effects.payload = true",
            "mass.carriage_kg = 6.0",
            "mass.payload_kg = 4.0",
        ],
    );
    let m = build(e, &cfg);
    (cfg, m)
}

/// 10 kg to lift, 8 kg to help, 1 : 1 over a rope: at rest the drive holds the difference, (10 - 8) g = 19.6 N instead of
/// 98.1 N; upwards at 5 m/s2 it moves both, (10 - 8) g + (10 + 8) 5 = 109.6 N instead of 10 (g + 5) = 148.1 N. At a
/// ratio of 2 half the weight, 4 kg, holds the same and is felt with 4 x 2^2 = 16 kg.
#[test]
fn the_counterweight_takes_its_weight_and_adds_its_mass() {
    let force = |balancer: &str, acc: f64| {
        let (cfg, m) = lift(balancer);
        let mut torque = [0.0];
        m.feedforward_torque(&[0.3], &[acc], &mut torque);
        let radius = cfg.f64("geometry.pulley_radius_m").unwrap();
        torque[0] * cfg.f64("gearbox.ratio").unwrap() / radius
    };
    let weight = "{ axis = \"x\", kind = \"counterweight\", mass_kg = 8.0 }";
    close("held with the counterweight", 2.0 * G, force(weight, 0.0));
    close("upwards at 5 m/s2", 2.0 * G + 18.0 * 5.0, force(weight, 5.0));
    let geared = "{ axis = \"x\", kind = \"counterweight\", mass_kg = 4.0, ratio = 2.0 }";
    close("the same, geared, held", 2.0 * G, force(geared, 0.0));
    close("the same, geared, upwards", 2.0 * G + 26.0 * 5.0, force(geared, 5.0));
}

/// A gas spring of 80 N, progression 1.3 over 0.2 m: pushed in fully it pushes with 104 N and has taken in
/// (80 + 104) / 2 x 0.2 = 18.4 J. At 50 degrees its gas pushes 323.15 / 293.15 as hard. Its place in the stroke is 1 there.
#[test]
fn the_gas_spring_pushes_with_its_stroke() {
    let spring = |more: &str| {
        format!(
            "{{ axis = \"x\", kind = \"gas_spring\", force_n = 80.0, progression = 1.3, stroke_m = 0.2, \
             released_at_m = 0.5{more} }}"
        )
    };
    let (_, m) = lift(&spring(""));
    let at = |x: f64| {
        let (mut s, mut torque) = (Vec::new(), [0.0]);
        m.equilibrium(&[x], &mut s, &mut torque);
        (signal(m.as_ref(), &s, &torque, "balancer.1.force"), m.energy(&s), s, torque)
    };
    let (out, inside) = (at(0.5), at(0.3));
    close("released", 80.0, out.0);
    close("pushed in", 104.0, inside.0);
    // The 10 kg went down 0.2 m meanwhile.
    close("the energy it took in", 18.4, inside.1 - out.1 + 10.0 * G * 0.2);
    close("its place in the stroke", 1.0, signal(m.as_ref(), &inside.2, &inside.3, "balancer.1.stroke_use"));
    let (_, warm) = lift(&spring(", temperature_c = 50.0"));
    let force = signal(warm.as_ref(), &inside.2, &inside.3, "balancer.1.force");
    close("pushed in at 50 degrees", 104.0 * 323.15 / 293.15, force);
}

const GANTRY: &str = "{ axis = \"z\", kind = \"counterweight\", mass_kg = 5.0, carried_by = [\"x\"] }";
const SPRUNG: &str = "{ axis = \"z\", kind = \"gas_spring\", force_n = 40.0, progression = 1.3, stroke_m = 0.6, \
                      released_at_m = 0.55 }";
const PORTAL: &str =
    "{ axis = \"z\", kind = \"counterweight\", mass_kg = 2.0, ratio = 0.5, carried_by = [\"x\", \"y\"] }";
/// The six-axis arm's shoulder: a counterweight on a lever, and a tension spring between arm and column.
const LEVER: &str = "{ axis = \"2\", kind = \"counterweight\", mass_kg = 6.0, lever_m = 0.2, level_rad = 0.3 }";
const STRUT: &str = "{ axis = \"2\", kind = \"spring\", force_n = 50.0, stiffness_n_m = 2000.0, lever_m = 0.15, \
                     anchor_m = 0.4, dead_centre_rad = 0.4, released_length_m = 0.25 }";

fn arm() -> &'static MachineEntry {
    sim_machines::MACHINES.iter().find(|m| m.id.contains("urdf")).unwrap()
}

/// What the standard suite asks of every machine, of the balanced ones too: at rest nothing moves, energy stays where
/// nothing takes it, the first moment moves with the momentum, and with friction the losses account for all that is lost.
#[test]
fn balanced_machines_pass_the_suites_checks() {
    let gantry = machine_t_gantry::ENTRY.id;
    let upright = "{ axis = \"x\", kind = \"counterweight\", mass_kg = 3.0 }";
    let cases = [
        (entry("single-axis"), upright.to_string()),
        (entry(gantry), GANTRY.to_string()),
        (entry(gantry), SPRUNG.to_string()),
        (entry("t-gantry.toml"), GANTRY.to_string()),
        (entry("xyz-portal.toml"), PORTAL.to_string()),
        (arm(), LEVER.to_string()),
        (arm(), STRUT.to_string()),
    ];
    std::thread::scope(|scope| {
        for (e, text) in &cases {
            scope.spawn(move || {
                println!("{}: {text}", e.id);
                let edits = if text == upright { &["geometry.incline_deg = 90.0"][..] } else { &[] };
                let real = with(e, e.config(), &text.replace(" }", ", friction_n = 5.0 }"), edits);
                let real = build(e, &real);
                testkit::static_hold(real.as_ref());
                testkit::loss_budget(real.as_ref());
                testkit::frame_momentum_moves_its_first_moment(real.as_ref());
                if text.contains("counterweight") {
                    testkit::weight_is_at_the_first_moment(real.as_ref());
                }
                // A machine file's own config has its losses on; the energy check wants them off.
                for cfg in (e.suite_configs)().iter().take(1) {
                    testkit::energy_conservation(build(e, &with(e, cfg.clone(), text, edits)).as_ref());
                }
            });
        }
    });
}

/// A torn rope leaves the drive with the whole weight and the counterweight's mass still on the carriage; a spring that
/// has lost a quarter of its force pushes with three quarters.
#[test]
fn a_failed_balancer_leaves_the_weight_to_the_drive() {
    let (_, mut m) = lift("{ axis = \"x\", kind = \"counterweight\", mass_kg = 8.0 }");
    let held = |m: &dyn Machine| {
        let mut torque = [0.0];
        m.feedforward_torque(&[0.3], &[0.0], &mut torque);
        torque[0]
    };
    let whole = held(m.as_ref());
    assert!(m.set_fault("balancer", "lost", 1.0) && !m.set_fault("balancer", "weak", 0.5));
    close("five times the force", 5.0 * whole, held(m.as_ref()));
    let (_, mut m) = lift(SPRUNG.replace("\"z\"", "\"x\"").as_str());
    let whole = held(m.as_ref());
    assert!(m.set_fault("balancer", "lost", 1.0));
    let alone = held(m.as_ref());
    assert!(m.set_fault("balancer", "lost", 0.0) && m.set_fault("balancer", "weak", 0.25));
    close("three quarters of the spring", alone - 0.75 * (alone - whole), held(m.as_ref()));
}

fn judged(edits: &[&str], balancer: &str) -> Vec<Verdict> {
    let e = entry("single-axis");
    let cfg = with(e, e.config(), balancer, edits);
    let load = analyse_cycle(&mut Sim::new(e, &cfg).unwrap()).unwrap();
    verdicts(&cfg, &load).unwrap()
}

/// The brake has to hold the whole weight, not only what the counterweight leaves; a rope is slack from g / ratio on; a
/// spring's stroke has to cover the axis's.
#[test]
fn the_brake_the_rope_and_the_stroke_are_judged() {
    let of = |all: &[Verdict], check: &str| all.iter().find(|v| v.check == check).cloned().unwrap();
    let weight = "{ axis = \"x\", kind = \"counterweight\", mass_kg = 4.0 }";
    let upright = ["geometry.incline_deg = 90.0", "motor.brake_torque_nm = 0.01"];
    let all = judged(&upright, weight);
    let brake = of(&all, "brake-holds-alone");
    assert!(!brake.ok && brake.limit == 0.01 && brake.value > 0.01, "{brake:?}");
    let cfg = entry("single-axis").config();
    let top = cfg.f64("limits.max_acceleration_m_s2").unwrap_or(f64::NAN);
    let rope = of(&all, "balancer-rope");
    assert_eq!(rope.ok, rope.value <= 1.0);
    println!("rope {} at a limit of {top} m/s2", rope.value);
    assert!(rope.value > 0.0);
    // Its stroke of 0.1 m is not the axis's.
    let short = "{ axis = \"x\", kind = \"gas_spring\", force_n = 40.0, progression = 1.2, stroke_m = 0.1, \
                 released_at_m = 1.0 }";
    assert!(!of(&judged(&upright, short), "balancer-stroke").ok);
}

/// What a machine cannot take is refused by its key.
#[test]
fn a_balancer_that_does_not_fit_is_refused_by_its_key() {
    let refused = |id: &str, balancer: &str| {
        let e = entry(id);
        format!("{:?}", (e.build)(&with(e, e.config(), balancer, &[])).err().unwrap())
    };
    for (id, balancer, key) in [
        ("single-axis", "{ axis = \"y\", kind = \"counterweight\", mass_kg = 1.0 }", "balancer[0].axis"),
        ("single-axis", "{ axis = \"x\", kind = \"counterweight\", mass_kg = 0.0 }", "balancer[0].mass_kg"),
        ("single-axis", "{ axis = \"x\", kind = \"weight\" }", "balancer[0].kind"),
        ("single-axis", LEVER.replace("\"2\"", "\"x\"").as_str(), "balancer[0].axis"),
        ("t-gantry", "{ axis = \"z\", kind = \"counterweight\", mass_kg = 1.0 }", "balancer[0].carried_by"),
        ("t-gantry", "{ axis = \"x\", kind = \"counterweight\", mass_kg = 1.0 }", "balancer[0].axis"),
        ("delta-d3", "{ axis = \"x\", kind = \"counterweight\", mass_kg = 1.0 }", "effects.balancer"),
    ] {
        let error = refused(id, balancer);
        assert!(error.contains(key), "{id}: {error} without {key}");
    }
}

/// The gantry's counterweight is drawn behind the beam and goes down by its ratio as the Z axis goes up.
#[test]
fn the_gantrys_counterweight_is_drawn_and_goes_the_other_way() {
    let gantry = entry("t-gantry");
    let m = build(gantry, &with(gantry, gantry.config(), GANTRY, &[]));
    let height = |z: f64| {
        let (mut s, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
        m.equilibrium(&[0.4, z], &mut s, &mut torque);
        let mut scene = sim_core::Scene::default();
        m.scene(&s, &mut scene);
        scene.parts.iter().find(|p| p.id == "counterweight").expect("drawn").pos[2]
    };
    let fell = height(0.0) - height(0.1);
    assert!((fell - 0.1).abs() < 1e-3, "{fell}");
}
