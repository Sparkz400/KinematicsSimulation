//! The belt's runs following a yawing gantry (`machine.span` yaw_lever_m): the H-bot's runs along the bridge ride its
//! ends, 0.3 m either side of its centre, so a yaw rate adds lever times rate to their speed over ground along x.

use super::*;

fn hbot(levers: bool) -> ConfigMachine {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/h-bot.toml");
    let mut cfg = Config::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
    cfg.set_text("effects.gantry_yaw = true").unwrap();
    let net = Netlist::parse(&cfg).unwrap();
    let mut machine = ConfigMachine::new(&cfg, &net).unwrap();
    if !levers {
        machine.spans.iter_mut().for_each(|s| s.lever = None);
    }
    machine
}

/// By hand on machines/h-bot.toml at (x, y) = (0.37, 0.2) m, yaw 0: the runs along x lie at the bridge's ends (span_2
/// and span_6 at -0.3 m, span_3 and span_7 at +0.3 m) and move with it along x, so their speed over ground has the
/// lever times the yaw rate in its yaw column (`span_rows`), and the belt's mass matrix mu = 0.08 kg/m times L_s V' V of
/// those runs gets the yaw with it. Their lengths L = 0.15 + x, 0.15 + x, 1.15 - x, 1.15 - x add to 2.6 m, so the
/// yaw's own entry grows by mu 0.3^2 2.6 = 0.01872 kg m^2; its coupling to x by mu 0.3 (-L_2 - L_3 + L_6 + L_7) = 0.01248
/// (the runs' x speeds are +x, -x, -x, +x per unit speed of x) and to y by mu (-0.3) 2.6 = -0.0624 (+y, -y, +y, -y). Without
/// the levers (every run as if the yaw did not move it) none of it is there.
#[test]
fn the_belts_runs_along_the_bridge_ride_its_yaw() {
    let (with, bare) = (hbot(true), hbot(false));
    let q = [0.37, 0.2, 0.0];
    let g = with.gantry.as_ref().unwrap();
    assert_eq!(g.coord, 2);
    let lever = |m: &ConfigMachine, id: &str| {
        let i = m.spans.iter().position(|s| s.key.ends_with(id)).unwrap();
        m.span_rows(&m.spans[i], &q).unwrap()[0][g.coord]
    };
    for (id, hand) in [("span_2", -0.3), ("span_3", 0.3), ("span_6", -0.3), ("span_7", 0.3), ("span_4", 0.0)] {
        assert!((lever(&with, id) - hand).abs() < 1e-12, "{id}: {}", lever(&with, id));
        assert_eq!(lever(&bare, id), 0.0);
    }
    let (a, b) = (with.runs_mass(&q, [0.0; 3]).0, bare.runs_mass(&q, [0.0; 3]).0);
    for (row, hand) in [(2, 0.01872), (0, 0.01248), (1, -0.0624)] {
        for (got, name) in [(a[row][2] - b[row][2], "column"), (a[2][row] - b[2][row], "row")] {
            assert!((got - hand).abs() < 1e-9, "{name} {row} of the yaw: {got} against {hand}");
        }
    }
    // The bridge's own x and y entries do not change: the levers act through the yaw's column alone.
    assert!((a[0][0] - b[0][0]).abs() < 1e-12 && (a[1][1] - b[1][1]).abs() < 1e-12);
}
