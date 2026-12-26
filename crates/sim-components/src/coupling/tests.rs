use super::*;
use sim_core::Rk4;

fn port() -> Port {
    let table = include_str!("../../../../examples/coupling.toml").parse::<toml::Table>().unwrap();
    table["coupling"][0].clone().try_into().unwrap()
}

fn run(p: &Port, s: &[f64], angle: f64, speed: f64) -> (Vec<f64>, [f64; 2], [f64; 2]) {
    let mut rates = vec![0.; s.len()];
    let mut torque = [0.; 2];
    // In the middle of a grip.
    let hold = Hold { now: Some([0., 1.]), next: None, has: true };
    let drive = Drive { angle: &[angle, 0.], speed: &[speed, 3.], origin: 0., time: 0.1, hold };
    let forces = p.stage(s, &mut rates, drive, &mut torque);
    (rates, torque, forces)
}

/// A network of `p` alone on the first of two motors, at rest.
fn network(p: Port) -> Network {
    let mut values = vec![0.; p.size()];
    p.initial(&mut values, 2).unwrap();
    let memory =
        Memory { values, origins: vec![0.; 2], holds: vec![Hold::default()], balances: vec![0.], ..Memory::default() };
    let mut out = Network { ports: vec![p], memory };
    out.rebase(&[0.; 2], &[0.; 2]);
    out
}

/// `n` steps of `dt` with the shaft turned as `shaft` says (angle and speed at a time), as `Sim` takes them; the most
/// torque it puts on the shaft.
fn turn(net: &mut Network, from: f64, dt: f64, n: usize, shaft: impl Fn(f64) -> (f64, f64)) -> f64 {
    let mut rk = Rk4::new(net.len());
    let mut y = Vec::new();
    net.append(&mut y);
    let mut most = 0.0_f64;
    for i in 0..n {
        let time = from + i as f64 * dt;
        net.grips(time, dt);
        net.memory.values.clone_into(&mut y);
        let (angle, speed) = shaft(time);
        let mut relaxing = Vec::new();
        let at = [[angle, 0.], [speed, 0.]];
        let (p, drive) = (&net.ports[0], net.drive(0, &at[0], &at[1], time));
        p.relaxing(&net.memory.values, &drive, dt, |entry, rate| {
            if rate > 0. {
                relaxing.push(Relaxing { entry, rate })
            }
        });
        let parts = net.cuts(&[angle, 0.], &[speed, 0.], time, dt, &[0.; 2]).unwrap_or(1);
        let h = dt / f64::from(parts);
        for part in 0..parts {
            let at = time + f64::from(part) * h;
            let mut after = [0., 0.5 * h, 0.5 * h, h].into_iter();
            let rates = |s: &[f64], d: &mut [f64]| {
                let time = at + after.next().unwrap();
                let (angle, speed) = shaft(time);
                let mut torque = [0.; 2];
                net.rates(s, d, &[angle, 0.], &[speed, 0.], time, &mut torque);
                most = most.max(torque[0].abs());
            };
            rk.step_relaxing(rates, &mut y, h, &relaxing);
        }
        let end = from + (i + 1) as f64 * dt;
        let (angle, speed) = shaft(end);
        net.accept(&y, &[angle, 0.], &[speed, 0.], end);
    }
    most
}

// All comparisons here are sums and products at a single stage. Allow
// 1e-11 relative or absolute near zero for the transcendental functions.
fn close(a: f64, b: f64) {
    assert!((a - b).abs() <= 1e-11 * b.abs().max(1.), "{a} vs {b}")
}

#[test]
fn failed_pressure_at_an_intermediate_stage_is_latched() {
    let p = port();
    let mut network = network(p);
    let values = network.memory.values.clone();
    network.observe(&values);
    assert_eq!(network.outside(), None);
    let mut collapsed = values.clone();
    collapsed[PRESSURE] = 0.;
    network.observe(&collapsed);
    network.accept(&values, &[0.; 2], &[0.; 2], 0.);
    let left = network.outside().unwrap();
    assert_eq!((left.what, left.port, left.value), (What::Pressure, Some(0), Some(0.)));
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
    assert_eq!(p.outside(0, &s), None);
    s[CONTACT] = 401.;
    let left = p.outside(0, &s).unwrap();
    assert_eq!(
        (left.key(), left.detail().as_str()),
        ("error-coupled-temperature", "coupling.0 401.000000 K (280.000000 .. 400.000000)")
    );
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
    close(stop.force(4.5, 1.), 0.);
    close(stop.force(4.51, 0.), -100.);
    close(stop.force(-0.51, 1.), 90.);
    close(stop.force(4.51, -20.), 0.);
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
    // The flanks slide by 0.3 of the way they roll and by the stretch, both at v here.
    close(d[WEAR] * 1e13, f[0] * 1.3 * v);
    close(d[DAMAGE] * 1e6, (f[0] / 500.).powi(3) * v / 0.02);
    s[DAMAGE] = 1.01;
    assert_eq!(p.outside(0, &s).map(|o| o.what), Some(What::Damage));
}

/// Archard at a steady speed: a belt that carries F at v and slides by the share s of its way wears
/// K F s v t / (H A) = 1e-8 * 100 N * 0.3 * 2 m/s * 10 s / (1e9 Pa * 1e-4 m²) = 6e-11 m. (It was 0: only the stretch's rate
/// counted, and a steady load does not stretch on.) The index: (100 / 500)^3 per pitch of 0.02 m over 1e6 cycles, 20 m:
/// 0.008 * 1000 / 1e6 = 8e-6.
#[test]
fn a_steady_load_wears_the_flanks() {
    let mut p = port();
    p.effects = Effects { damage: p.effects.damage, ..Default::default() };
    let mut s = vec![0.; MODES];
    // 100 N at 20 kN/m: 5 mm behind the shaft, which turns at 100 rad/s on 0.02 m.
    (s[X], s[V]) = (-0.005, 2.);
    let (d, _, f) = run(&p, &s, 0., 100.);
    close(f[0], 100.);
    close(d[WEAR] * 10. * 1e11, 6.);
    close(d[DAMAGE] * 10. * 1e6, 8.);
}

/// The bristles of a stiff brush at speed relax in |v| k / F = 5 m/s * 1e6 N/m / 2 N = 2.5e6 1/s, 1250 times faster than a
/// step of 0.5 ms resolves; the eddy brake of 60 kN s/m on 0.3 kg in 2e5 1/s. Both hold their steady force: the bristles
/// F = 2 N at z = F / k = 2 um, the brake 60000 * v. Without the relaxing states and the cuts both ran away to
/// infinity (the bristles) or to 1e5 N m (the brake).
#[test]
fn stiff_bristles_and_eddy_brakes_settle() {
    let mut p = port();
    p.effects = Effects { friction: p.effects.friction, ..Default::default() };
    let f = p.effects.friction.as_mut().unwrap();
    (f.static_n, f.sliding_n, f.bristle_n_m, f.viscous_ns_m) = (2., 2., 1e6, 0.);
    let mut net = network(p);
    // 5 m/s at the rim, reached in 0.1 s.
    let ramp = |t: f64| if t < 0.1 { (1250. * t * t, 2500. * t) } else { (12.5 + 250. * (t - 0.1), 250.) };
    turn(&mut net, 0., 5e-4, 800, ramp);
    assert_eq!(net.outside(), None);
    let s = &net.memory.values;
    assert!((s[BRISTLE] - 2e-6).abs() < 1e-9 && (s[V] - 5.).abs() < 1e-3, "{} m, {} m/s", s[BRISTLE], s[V]);

    let mut p = port();
    p.effects = Effects { generator: p.effects.generator, ..Default::default() };
    p.effects.generator.as_mut().unwrap().eddy_ns_m = 60000.;
    let mut net = network(p);
    // 1 rad/s: 0.02 m/s behind the spring, which the brake holds at first; it follows at k / c = 1/3 1/s.
    let most = turn(&mut net, 0., 5e-4, 400, |t| (t, 1.));
    assert_eq!(net.outside(), None);
    // After 0.2 s the spring is at most 0.2 * 0.02 m long: 80 N, 1.6 N m.
    assert!(most < 1.61, "{most} N m");
}

/// A gripper that closes in 0.1 ms on 0.5 g with fingers of 4e7 N/m and 0.5 N of friction, at 1 m/s: the slip relaxes in
/// 1 * 4e7 / 0.5 = 8e7 1/s once it is closed, and at the start of the step it closes in not at all. The part is
/// taken along at 0.5 N / 0.5 g = 1000 m/s², in 1 ms. The two swing on the coupling about the shaft's 1 m/s, after 40 ms
/// by 1 e^(-0.0775 * 258 1/s * 0.04 s) = 0.45 m/s at most. Its fingers
/// never pull harder than the friction's 0.5 N. (With the rate of the step's start they do.)
#[test]
fn a_hard_grip_closes_without_running_away() {
    let mut p = port();
    p.effects = Effects { grip: p.effects.grip, ..Default::default() };
    let g = p.effects.grip.as_mut().unwrap();
    (g.mass_kg, g.normal_n, g.stiffness_n_m, g.ramp_s) = (5e-4, 1., 4e7, 1e-4);
    let mut net = network(p);
    net.pass_begins(0., false);
    let dt = 62.5e-6;
    for i in 0..640 {
        turn(&mut net, f64::from(i) * dt, dt, 1, |t| (50. * t, 50.));
        let pull = 4e7 * net.memory.values[GRASP];
        assert!(pull.abs() < 0.5 * 1.001, "{pull} N in step {i}");
    }
    assert_eq!(net.outside(), None);
    let s = &net.memory.values;
    assert!((s[OBJECT_RATE] - s[V]).abs() < 1e-3 && (s[V] - 1.).abs() < 0.5, "{} and {} m/s", s[OBJECT_RATE], s[V]);
}

/// A rate that no step up to `MOST_CUTS` parts resolves is refused, and told.
#[test]
fn what_no_step_resolves_is_refused() {
    let mut p = port();
    p.effects = Effects::default();
    p.stiffness_n_m = 1e16;
    let net = network(p);
    // sqrt(1e16 / 0.3) = 1.8e8 1/s, 1e5 parts of 0.5 ms at least.
    let left = net.cuts(&[0.; 2], &[0.; 2], 0., 5e-4, &[0.; 2]).unwrap_err();
    assert_eq!((left.key(), left.port), ("error-coupled-step", Some(0)));
    assert!(left.value.unwrap() > 1e5);
}

/// The ledger: what came in at the shaft and from outside is what was handed on, stored and lost, with every effect on
/// and the shaft swinging. And the heat balance has every loss: the nodes' warmth and what they gave away.
#[test]
fn the_attachments_ledger_closes() {
    let mut p = port();
    let t = p.effects.thermal.as_mut().unwrap();
    // Insulated, and with a stiffness that keeps: what warms them is all that was lost.
    (t.convection_w_k, t.stiffness_per_k) = (0., 0.);
    p.effects.alignment.as_mut().unwrap().offset_m = 0.;
    let stops = p.effects.stops.as_mut().unwrap();
    // The way swings by 0.02 m * 1.5 rad = 30 mm to both sides: into both stops.
    (stops.lower_m, stops.upper_m) = (-0.025, 0.025);
    let mut net = network(p);
    net.memory.holds[0].now = Some([0.02, 0.2]);
    net.memory.pass = Some(0.);
    let w = 40.;
    turn(&mut net, 0., 1e-4, 5000, |t| (1.5 * (w * t).sin(), 1.5 * w * (w * t).cos()));
    assert_eq!(net.outside(), None);
    let s = &net.memory.values;
    let at = [[1.5 * (w * 0.5_f64).sin(), 0.], [1.5 * w * (w * 0.5_f64).cos(), 0.]];
    let drive = net.drive(0, &at[0], &at[1], 0.5);
    let (left, lost) = (net.ports[0].balance(s, &drive) - net.memory.balances[0], HEAT.map(|k| s[k]));
    let heat: f64 = lost.iter().sum();
    assert!(lost.iter().all(|x| *x > 0.), "every loss: {lost:?}");
    assert!(left.abs() < 1e-3 * heat, "{left} J of {heat} J");
    let warmed = 10. * (s[CONTACT] - 300.) + 50. * (s[SUPPORT] - 300.);
    assert!((warmed / heat - 1.).abs() < 1e-9, "{warmed} J of {heat} J");
}

/// An offset of 1 mm at 20 kN/m was a spring let go with 20 N, 0.4 N m on the shaft. At rest the mass stands where the
/// shaft puts it. Against a cylinder that pushes with 1e5 Pa * 1e-4 m² = 10 N it stands 10 / 20000 = 0.5 mm further on, and
/// the shaft holds 10 N * 0.02 m = 0.2 N m.
#[test]
fn a_run_starts_in_equilibrium() {
    let mut p = port();
    p.effects = Effects { alignment: p.effects.alignment, cylinder: p.effects.cylinder, ..Default::default() };
    p.effects.alignment.as_mut().unwrap().offset_m = 1e-3;
    p.effects.alignment.as_mut().unwrap().angle_rad = 0.;
    p.effects.alignment.as_mut().unwrap().eccentricity_m = 0.;
    let c = p.effects.cylinder.as_mut().unwrap();
    (c.initial_pa, c.feed_pa) = (2e5, 2e5);
    let mut net = network(p);
    let s = &net.memory.values;
    assert!((s[X] - 1.5e-3).abs() < 1e-12, "{}", s[X]);
    let mut torque = [0.; 2];
    net.react(&[0.; 2], &[0.; 2], 0., &mut torque);
    assert!((torque[0] - 0.2).abs() < 1e-9, "{}", torque[0]);
    turn(&mut net, 0., 5e-4, 200, |_| (0., 0.));
    assert!((net.memory.values[X] - 1.5e-3).abs() < 1e-9 && net.memory.values[V].abs() < 1e-9);
}

/// The times of a grip count from where its pass begins, in every pass; at the end of the pass it opens within its ramp,
/// or, with `carry_over`, holds on until its `release_s`, on the clock of the next pass.
#[test]
fn a_grip_keeps_the_clock_of_its_pass() {
    let shares = |carry_over: bool| {
        let mut p = port();
        p.effects = Effects { grip: p.effects.grip, ..Default::default() };
        let g = p.effects.grip.as_mut().unwrap();
        // Closes 0.02 s into its pass and is open again 0.3 s into it, 0.05 s after the pass of 0.25 s has ended.
        (g.release_s, g.carry_over) = (0.3, carry_over);
        let mut net = network(p);
        let mut out = Vec::new();
        // The machine moves to its start first, for 10 s.
        turn(&mut net, 9.9, 1e-3, 100, |_| (0., 0.));
        out.push(net.memory.holds[0].share(0.01, 10.));
        for pass in 0..2 {
            let start = 10. + 0.25 * f64::from(pass);
            net.pass_begins(start, pass > 0);
            turn(&mut net, start, 1e-3, 125, |_| (0., 0.));
            out.push(net.memory.holds[0].share(0.01, start + 0.015));
            out.push(net.memory.holds[0].share(0.01, start + 0.125));
            turn(&mut net, start + 0.125, 1e-3, 125, |_| (0., 0.));
        }
        net.pass_ends(10.5, false);
        out.push(net.memory.holds[0].share(0.01, 10.505));
        out.push(net.memory.holds[0].share(0.01, 10.52));
        assert_eq!(net.outside(), None);
        out.into_iter().map(|x| (x * 1e6).round() / 1e6).collect::<Vec<_>>()
    };
    // Before a pass: open. The first pass: not yet at 0.015 s, closed at 0.125 s. The second likewise, the first's grip
    // open by then. After the end: half open after half its ramp, then open.
    assert_eq!(shares(false), [0., 0., 1., 0., 1., 0.5, 0.]);
    // Holding on: 0.015 s into the second pass the first's grip still has it, and closed again for the second.
    assert_eq!(shares(true), [0., 0., 1., 0., 1., 1., 1.]);
}

/// A pass that ends before the gripper closes has not done what its config says.
#[test]
fn a_grip_that_the_pass_never_reaches_is_an_error() {
    let mut p = port();
    p.effects = Effects { grip: p.effects.grip, ..Default::default() };
    let mut net = network(p);
    net.pass_begins(1., false);
    net.pass_ends(1.01, false);
    let left = net.outside().unwrap();
    assert_eq!((left.key(), left.value), ("error-coupled-grip", Some(0.02)));
}

/// Two nodes that take 3 W in the contact, by hand: all of it leaves by convection, so the support settles 3 / 0.5 = 6 K
/// above the surroundings and the contact 3 / 2 = 1.5 K above that, with C = 10 and 50 J/K. From one pass of 100 s, cold,
/// the warm start knows them.
#[test]
fn the_heat_balance_starts_where_it_settles() {
    let mut p = port();
    p.effects = Effects { thermal: p.effects.thermal, ..Default::default() };
    let mut net = network(p);
    let from = net.rises();
    let [mut contact, mut support] = [0.0_f64; 2];
    let h = 1e-3;
    for _ in 0..100_000 {
        // Heun, exact to 1e-9 K here.
        let rate = |c: f64, s: f64| ((3. - 2. * (c - s)) / 10., (2. * (c - s) - 0.5 * s) / 50.);
        let (a, b) = rate(contact, support);
        let (c, d) = rate(contact + h * a, support + h * b);
        (contact, support) = (contact + 0.5 * h * (a + c), support + 0.5 * h * (b + d));
    }
    (net.memory.values[CONTACT], net.memory.values[SUPPORT]) = (300. + contact, 300. + support);
    let settled = net.settled(&from, 100.);
    assert!((settled[0] - 7.5).abs() < 1e-5 && (settled[1] - 6.).abs() < 1e-5, "{settled:?}");
    net.warm(&settled, &[0.; 2], &[0.; 2]);
    assert_eq!(net.rises().iter().map(|r| (r * 1e4).round() / 1e4).collect::<Vec<_>>(), [7.5, 6.]);
}
