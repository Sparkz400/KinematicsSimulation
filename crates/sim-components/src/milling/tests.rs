use super::*;

const N_MM2: f64 = 1e6;

/// A slot with a tool that is rigid but for what the test gives it.
fn slot() -> Cut {
    Cut {
        teeth: 4,
        diameter: 0.01,
        helix: 0.0,
        entry: 0.0,
        exit: PI,
        depth: 1e-3,
        feed: 5e-5,
        rpm: 6000.0,
        tangential: Law::Linear { cutting: 800.0 * N_MM2, edge: 20e3 },
        radial: Law::Linear { cutting: 200.0 * N_MM2, edge: 15e3 },
        tip: Default::default(),
    }
}

/// By hand (Altintas): over a slot the mean forces are N b (c kr / 4 + kre / pi) against the feed and
/// N b (c kt / 4 + kte / pi) across it: 4 x 1 mm x (0.05 x 200 / 4 + 15 / pi) = 29.0986 N and
/// 4 x (0.05 x 800 / 4 + 20 / pi) = 65.4648 N. The torque is N b (2 c kt + pi kte) / (2 pi) x D / 2 =
/// 4 (2 x 40 + 20 pi) / (2 pi) x 5 mm = 0.454648 N m; at 6000 1/min 285.664 W; 10 x 1 x 0.05 x 4 x 100 = 200 mm³/s. A helix
/// changes none of the means.
#[test]
fn the_mean_forces_of_a_slot_are_the_hand_calculated_ones() {
    for helix in [0.0f64, 30.0] {
        let l = Cut { helix: helix.to_radians(), ..slot() }.load();
        let near = |a: f64, b: f64, what: &str| assert!((a / b - 1.0).abs() < 2e-3, "{what}: {a} against {b}");
        near(l.mean_force[0], -29.0986, "along");
        near(l.mean_force[1], 65.4648, "across");
        near(l.mean_torque, 0.454648, "torque");
        near(l.power, 285.664, "power");
        near(l.removal, 200e-9, "removal");
    }
}

/// Two teeth of the slot's four are always in the cut, 90 degrees apart: a torque of b (c kt (sin + cos) + 2 kte) D / 2, at
/// most at 45 degrees: 1 mm x (40 x 1.41421 + 40) N/mm x 5 mm = 0.482843 N m.
#[test]
fn the_peak_torque_of_a_slot_is_the_hand_calculated_one() {
    let top = slot().load().peak_torque;
    assert!((top / 0.482843 - 1.0).abs() < 1e-4, "{top}");
}

/// Kienzle's force on a chip of 1 mm x 0.1 mm with kc1.1 = 700 N/mm², m = 0.25: 700 x 0.1^0.75 = 124.480 N; its rise with
/// the thickness 0.75 x 700 x 0.1^-0.25 = 933.597 N/mm².
#[test]
fn kienzles_force_and_its_rise_are_the_hand_calculated_ones() {
    let law = Law::Kienzle { k11: 700.0 * N_MM2, m: 0.25 };
    assert!((law.per_width(1e-4) * 1e-3 - 124.480).abs() < 1e-3);
    assert!((law.slope(1e-4) / N_MM2 - 933.597).abs() < 1e-3);
}

/// One mode along the feed in a slot. By hand: a depth of 2 pi / (N kt |a_xx| |least real part of G|), with
/// a_xx = -pi kr / kt over the slot and G's least real part -1 / (4 z (1 + z) k), is 8 z (1 + z) k / (N kr) =
/// 8 x 0.02 x 1.02 x 2e7 / (4 x 2e8) = 4.08 mm, at f (1 + 2 z)^0.5 = 1019.80 Hz. No speed is below it, some touch it.
#[test]
fn the_least_limit_of_one_mode_is_the_hand_calculated_one() {
    let mut cut = slot();
    cut.tip[0].modes = vec![Mode { hz: 1000.0, damping: 0.02, stiffness: 2e7 }];
    let speeds: Vec<f64> = (2000..12000).step_by(5).map(f64::from).collect();
    let least = cut.limits(&speeds).into_iter().flatten().min_by(|a, b| a.depth.total_cmp(&b.depth)).unwrap();
    assert!((least.depth / 4.08e-3 - 1.0).abs() < 1e-3, "{least:?}");
    assert!((least.hz - 1019.80).abs() < 1.5, "{least:?}");
}

/// Over a slot with four teeth the sums of sin² and of sin cos over the two teeth in the cut do not change with the angle, so
/// the averaged coefficients are exact: the integration in time, which knows nothing of the characteristic equation, has
/// to find the same depth. Two modes along the feed and one across it, at speeds on a lobe's flank, foot and peak.
#[test]
fn the_integration_in_time_finds_the_slots_limits() {
    let mut cut = slot();
    cut.tip[0].modes =
        vec![Mode { hz: 900.0, damping: 0.03, stiffness: 2e7 }, Mode { hz: 1400.0, damping: 0.02, stiffness: 4e7 }];
    cut.tip[1].modes = vec![Mode { hz: 1050.0, damping: 0.025, stiffness: 2.5e7 }];
    for rpm in [3700.0, 5000.0, 7300.0, 9000.0, 12000.0, 14500.0] {
        cut.rpm = rpm;
        let by_mean = cut.limit().unwrap().depth;
        let in_time = cut.limit_in_time(3.0 * by_mean).unwrap();
        println!("{rpm}: {by_mean} {in_time}");
        assert!((in_time / by_mean - 1.0).abs() < 0.02, "{rpm}: {in_time} in time, {by_mean} by the mean");
    }
}

/// A cut so narrow that a tooth is out of it after 2 % of its time is a blow (Davies et al. 2000): between two blows the
/// mode swings freely, at a blow its speed changes by -q (x - the last tooth's x). It doubles its period where
/// x_n = (-1)^n X solves that: q = det(E + I) / (2 e12), with E the free swing over a tooth's time, det(E + I) =
/// 1 + 2 e cos + e², e12 = e sin / w. By hand for 1000 Hz, z = 0.02, two teeth, 19000 1/min: T = 1.578947 ms,
/// w = 6281.929 rad/s, wT = 9.918835, e = exp(-0.1984171) = 0.820028, cos = -0.881016, sin = -0.473087. There e12 is
/// negative, no blow doubles it. At 21000 1/min: T = 1.428571 ms, wT = 8.974184, e = 0.835659, cos = -0.901136, sin =
/// 0.433537, det = 0.192208, e12 = 5.76717e-5 s, q = 1666.40 1/s. The averaged coefficients see nothing of it.
#[test]
fn a_narrow_cut_doubles_its_period_at_the_hand_calculated_depth() {
    let mut cut = slot();
    let mode = Mode { hz: 1000.0, damping: 0.02, stiffness: 2e7 };
    cut.tip[0].modes = vec![mode];
    (cut.teeth, cut.exit, cut.rpm) = (2, 0.02 * PI, 21000.0);
    // The blow per depth: the force's integral over the arc (kt sin cos + kr sin²) by the mass and the speed.
    let mass = mode.stiffness / (TAU * mode.hz).powi(2);
    let arc = |phi: f64| 0.5 * 800e6 * phi.sin().powi(2) + 200e6 * 0.5 * (phi - phi.sin() * phi.cos());
    let blow = arc(cut.exit) / (mass * cut.rpm / 60.0 * TAU);
    let by_hand = 1666.40 / blow;
    let in_time = cut.limit_in_time(3.0 * by_hand).unwrap();
    println!("by hand {by_hand}, in time {in_time}, by the mean {:?}", cut.limit());
    assert!((in_time / by_hand - 1.0).abs() < 0.03, "{in_time} against {by_hand}");
    assert!(cut.limit().is_none_or(|l| l.depth > 1.5 * by_hand), "{:?}", cut.limit());
}

const EXAMPLE: &str = include_str!("../../../../examples/milling/slot-7075.toml");

fn example(name: &str) -> Checked<String> {
    match name {
        "tip-feed.csv" => Ok(include_str!("../../../../examples/milling/tip-feed.csv").into()),
        "tip-cross-feed.csv" => Ok(include_str!("../../../../examples/milling/tip-cross-feed.csv").into()),
        _ => Err(name.into()),
    }
}

/// Eynian's 42 measured limits of a slot in 7075-T651 with a four-flute 10 mm end mill (Mendeley Data x9vvn84xgw.2)
/// against the tip's response from the impact test and the force coefficients Olvera et al. measured with another tool on
/// 7075-T6 (kt = 4 (53.3 e^(-0.0067 v) + 201), kr = 4 (84.4 e^(-0.0045 v) + 20) N/mm², v in m/min). Nothing is fitted. The
/// least depth comes out 0.38 mm (measured 0.30), the chatter's frequency within 2.6 % rms. The lobes' peaks stand 2 to 5 %
/// of the speed too high: the running spindle's modes lie lower than the stationary one's, as the dataset says.
#[test]
fn a_measured_slot_chatters_near_the_calculated_depth_and_frequency() {
    let measured: Vec<[f64; 3]> = include_str!("../../../../examples/milling/stability-measured.csv")
        .lines()
        .filter(|l| l.starts_with(|c: char| c.is_ascii_digit()))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect::<Vec<f64>>().try_into().unwrap())
        .collect();
    assert_eq!(measured.len(), 42);
    let modal = study(EXAMPLE, example).unwrap().cut;
    let mut by_table = modal.clone();
    for (tip, file) in by_table.tip.iter_mut().zip(["tip-feed.csv", "tip-cross-feed.csv"]) {
        *tip = Tip { modes: Vec::new(), table: response(&example(file).unwrap()).unwrap() };
    }
    for (what, mut cut) in [("modes", modal), ("table", by_table)] {
        let (mut least, mut off) = ([f64::INFINITY; 2], 0.0);
        for [rpm, depth, hz] in &measured {
            let v = PI * cut.diameter * rpm;
            cut.rpm = *rpm;
            cut.tangential = Law::Linear { cutting: 4.0 * (53.3 * (-0.0067 * v).exp() + 201.0) * N_MM2, edge: 0.0 };
            cut.radial = Law::Linear { cutting: 4.0 * (84.4 * (-0.0045 * v).exp() + 20.0) * N_MM2, edge: 0.0 };
            let found = cut.limit().unwrap();
            least = [least[0].min(found.depth * 1e3), least[1].min(*depth)];
            off += (found.hz / hz - 1.0).powi(2) / measured.len() as f64;
        }
        println!("{what}: least {} of {} mm, frequency {} rms", least[0], least[1], off.sqrt());
        assert!((least[0] - 0.38).abs() < 0.01 && least[1] == 0.3, "{what}: {least:?}");
        assert!(off.sqrt() < 0.027, "{what}: {}", off.sqrt());
    }
}

#[test]
fn a_studys_mistakes_are_named() {
    assert_eq!(study(EXAMPLE, example).unwrap().speeds.len(), 81);
    for (from, to, named) in [
        ("teeth = 4", "teeth = 4.5", "tool.teeth"),
        ("teeth = 4", "flutes = 4", "tool.flutes"),
        ("width_mm = 10.0", "width_mm = 11.0", "cut.width_mm"),
        ("direction = \"up\"", "direction = \"left\"", "cut.direction"),
        ("krc_n_mm2 = 179.0", "kr1_1_n_mm2 = 179.0", "material.mr"),
        ("krc_n_mm2 = 179.0", "", "material.krc_n_mm2"),
        ("damping_ratio = 0.0220", "damping_ratio = 1.2", "tip.y"),
        ("source = \"Olvera", "# source = \"Olvera", "material.source"),
        ("step_rpm = 50.0", "step_rpm = 0.0", "chart.step_rpm"),
    ] {
        assert!(EXAMPLE.contains(from), "{from}");
        assert_eq!(study(&EXAMPLE.replacen(from, to, 1), example).unwrap_err(), named);
    }
    let with = |x: &str| study(&EXAMPLE.replace("[tip]\nx = [", &format!("[tip]\n{x}\nz = [")), example);
    assert_eq!(with("x = \"nothing.csv\"").unwrap_err(), "tip.z");
    for bad in ["frequency_hz,gain\n1,2,3\n", "frequency_hz,real_m_n,imaginary_m_n\n2,0,0\n1,0,0\n"] {
        assert_eq!(response(bad), None);
    }
}
