use super::*;

fn port() -> Port {
    let table = include_str!("../../../../examples/coupling.toml").parse::<toml::Table>().unwrap();
    table["coupling"][0].clone().try_into().unwrap()
}

fn run(p: &Port, s: &[f64], angle: f64, speed: f64) -> (Vec<f64>, [f64; 2], [f64; 2]) {
    let mut rates = vec![0.; s.len()];
    let mut torque = [0.; 2];
    let drive = Drive { angle: &[angle, 0.], speed: &[speed, 3.], origin: 0., time: 0.1 };
    let forces = p.stage(s, &mut rates, drive, &mut torque);
    (rates, torque, forces)
}

// All comparisons here are sums and products at a single stage. Allow
// 1e-11 relative or absolute near zero for the transcendental functions.
fn close(a: f64, b: f64) {
    assert!((a - b).abs() <= 1e-11 * b.abs().max(1.), "{a} vs {b}")
}

#[test]
fn failed_pressure_at_an_intermediate_stage_is_latched() {
    let p = port();
    let mut values = vec![0.; p.size()];
    p.initial(&mut values);
    let mut network = Network { ports: vec![p], memory: Memory { values: values.clone(), ..Memory::default() } };
    network.observe(&values);
    assert!(network.valid());
    let mut collapsed = values.clone();
    collapsed[PRESSURE] = 0.;
    network.observe(&collapsed);
    network.accept(&values);
    assert!(!network.valid());
}

#[test]
fn breakaway_and_sliding_store_only_recoverable_energy() {
    let p = port().effects.friction.unwrap();
    // 0.4 mm at 5000 N/m holds 2 N at rest. At 1 m/s the
    // exponential is exp(-100), negligible. All 2.2 W become heat.
    assert_eq!(p.slide(0.0004, 0.), (2., 0., 0.));
    let (f, zd, w) = p.slide(0.0004, 1.);
    close(f, 2.2);
    close(zd, 0.);
    close(w, 2.2);
    let (f, zd, w) = p.slide(0.0004, -1.);
    close(-f - 2. * zd, w);
    assert!(w > 0. && zd < 0.);
}

#[test]
fn backlash_both_flanks_hysteresis_and_variable_stiffness() {
    let mut p = port();
    p.effects = Effects { mesh: p.effects.mesh, ..Default::default() };
    let mut s = [0.; MODES];
    // +/- 50 um lies inside the gap even at a nonzero speed.
    for sign in [-1., 1.] {
        let (d, t, _) = run(&p, &s, sign * 0.0025, 1.);
        close(t[0], 0.);
        close(d[HYST], 0.);
        // At one full pitch k=22 kN/m. Half a gap is 100 um.
        let (_, t, f) = run(&p, &s, sign, 0.);
        close(f[0], sign * 22000. * 0.0199);
        close(t[0], -0.02 * f[0]);
    }
    s[HYST] = 1.;
    let (d, _, _) = run(&p, &s, 0.5, -1.);
    close(d[HYST], -0.04 / 0.0005);
    // Quarter pitch. The gradient of stored mesh energy acts at the input.
    let (_, t, f) = run(&p, &s, 0.25, 0.);
    close(t[0] / 0.02 + f[0], 0.5 * 0.0049_f64.powi(2) * 2000. * TAU / 0.02);
}

#[test]
fn tension_modes_and_gyroscopic_power() {
    let mut p = port();
    p.effects = Effects {
        belt: p.effects.belt,
        modes: p.effects.modes,
        gyro: Some(Gyro { enabled: true, polar_kgm2: 0.2, spin_rad_s: 10., cross_motor: 1. }),
        ..Default::default()
    };
    let mut s = vec![0.; p.size()];
    let (d, t, f) = run(&p, &s, 0., 2.);
    // H=2 Nms, speeds 2 and 3. Remove the 0.48 N damper first.
    close(f[1], 50.);
    close(t[0] + 0.02 * f[0], -6.);
    close(t[1], 4.);
    close(2. * t[0] + 3. * t[1] + d[WORK], 0.);
    s[X] = 0.1;
    let (d, _, f) = run(&p, &s, 0., 0.);
    close(f[1], 0.);
    // 2000 + 2/0.1² and 3000 + 1/0.1², reflected at the lever.
    close(d[MODES + 1], 2200. * 0.05 / 0.05);
    close(d[MODES + 3], 3100. * 0.02 / 0.01);
    s[X] = 0.;
    s[BOW] = 0.001;
    let (d, _, f) = run(&p, &s, 0., 0.);
    close(d[BOW_RATE] * 0.05, -PI * PI * 0.001 * f[1]);
}

#[test]
fn generator_and_two_bodies_conserve_heat() {
    let mut p = port();
    p.effects = Effects {
        generator: p.effects.generator,
        thermal: p.effects.thermal,
        bearing: p.effects.bearing,
        ..Default::default()
    };
    let mut s = [0.; MODES];
    s[V] = 2.;
    s[CURRENT] = 1.;
    s[CONTACT] = 310.;
    s[SUPPORT] = 300.;
    let (d, _, f) = run(&p, &s, 1., 100.);
    // 10 K above reference. 1.04 ohm, 1% less stiffness.
    close(f[0], 0.02 * 19800.);
    close(d[COPPER], 1.04);
    close(d[BRUSH], 0.1);
    close(d[OUTPUT], 2.);
    close(d[EDDY], 0.08);
    close(d[CURRENT] * 0.01, 4. - 1.04 - 2. - 0.1);
    close(d[BEARING], 2. * (0.01 * (10. + 0.2 * 396.) + 0.2));
    close(50. * d[SUPPORT], 20.);
    close(10. * d[CONTACT] + 50. * d[SUPPORT], d[COPPER] + d[BRUSH] + d[EDDY] + d[BEARING]);
    assert!(p.valid(&s));
    s[CONTACT] = 401.;
    assert!(!p.valid(&s));
}

#[test]
fn gas_oil_grip_and_stops() {
    let mut p = port();
    let mut c = p.effects.cylinder.take().unwrap();
    // A=1 cm², V=1 litre, v=1 m/s, no flow. Fractional expansion 0.1/s.
    close(c.rates(1e5, 0., 1.).1, -14000.);
    c.polytropic = 0.;
    c.bulk_pa = 1e9;
    close(c.rates(1e5, 0., 1.).1, -1e8);
    close(c.rates(2e5, 0., 0.).0, 10.);
    let stop = p.effects.stops.take().unwrap();
    close(stop.force(2., 1.), 0.);
    close(stop.force(2.01, 0.), -100.);
    close(stop.force(-2.01, 1.), 90.);
    close(stop.force(2.01, -20.), 0.);
    p.effects = Effects { grip: p.effects.grip, ..Default::default() };
    let mut s = [0.; MODES];
    s[V] = 1.;
    s[GRASP] = 0.00125;
    let (d, _, f) = run(&p, &s, 0., 0.);
    // At 5 N the part slides. Equal and opposite transfer.
    close(d[GRASP], 0.);
    close(d[OBJECT_RATE], 100.);
    close(d[V] * 0.3 + 0.05 * d[OBJECT_RATE], f[0]);
}

#[test]
fn eccentricity_wear_and_exhaustion() {
    let mut p = port();
    p.effects = Effects { alignment: p.effects.alignment, damage: p.effects.damage, ..Default::default() };
    let mut s = [0.; MODES];
    let (d, _, f) = run(&p, &s, 0., 1.);
    let v = 0.02 * (0.001_f64.cos() + TAU * 0.00002 / 0.1);
    close(f[0], 0.2 + 12. * v);
    close(d[WEAR] * 1e11, f[0] * v);
    close(d[DAMAGE] * 1e6, (f[0] / 50.).powi(3) * v / 0.02);
    s[DAMAGE] = 1.;
    assert!(!p.valid(&s));
}
