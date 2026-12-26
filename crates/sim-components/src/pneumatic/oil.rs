//! Hydraulics: a cylinder of `medium = "oil"`. Its piston, seals, stops, ride, position loop and proportional valve are the
//! pneumatic cylinder's (`super`, `servo`); what is in its chambers is oil with some air entrained, and its supply a power
//! unit of its own: a pressure-compensated pump, an accumulator and a relief valve, drawing from a tank at ambient pressure.
//!
//! - **The oil.** A volume of 1 at ambient pressure pa, of it the share a of air, takes at the absolute pressure p
//!   v(p) = (1 - a) (1 - (p - pa) / E0) + a (pa / p)^(1/n),
//!   E0 the oil's own bulk modulus, the air's bubbles compressed with the exponent n (none of it dissolves: the softest case).
//!   Its bulk modulus is E(p) = -v / (dv/dp), and what it has stored in elastic energy
//!   w(p) = (1 - a) (p^2 - pa^2) / (2 E0) + a / (n - 1) (p (pa / p)^(1/n) - pa);
//!   a flow q, counted in volume at ambient pressure, carries q h, h = w + p v (dh = v dp).
//!   Below 0.05 bar, where E ends to fall, it stays what it is there: the bubbles take what the piston leaves empty (cavitation,
//!   which `cylinder-suction` judges before it comes to that).
//! - **A chamber** of the volume V: dp/dt = E(p) / V (q v(p) - dV/dt). Both chambers under the piston are a spring, w0^2 =
//!   (E1 A1^2 / V1 + E2 A2^2 / V2) / m: with A1 = A2 = A in mid-stroke sqrt(4 E A^2 / (V m)), V both volumes together.
//! - **An edge** of the valve open by the share o lets through q = o k dp / (dp^2 + pl^2)^(1/4), the square-root law with k = Q_N /
//!   sqrt(dp_N) of the data sheet's nominal flow at its pressure drop per edge, laminar below some pl. An underlap
//!   (`valve_overlap` below 0) is the spool's leakage at its centre. The rod side's edges have the share `valve_rod_share` of the cap
//!   side's flow: with equal ones on a cylinder of unequal areas a load that pulls sucks the cap side empty. Past the piston seal q = k_l (p1 - p2).
//! - **The supply** ps: the accumulator's gas Vg = V0 (p0 / ps)^(1/n) above its precharge p0, the rest of its shell and the line
//!   full of oil V: (Vg / (n ps) + V / E) dps/dt = v (q_pump - q_relief - q_valve). The pump gives its full flow up to the set
//!   pressure and none a control band above it, with a lag; the relief valve opens in proportion to the pressure above its own.
//! - **The balance**: pump's work in = change of (chambers' + accumulator's + mechanical energy - pa times the oil in the system) +
//!   heat (every throttling q (h_up - h_down): edges, leak, relief) + work lost to seals and stops; `Oil::balance`.
//!
//! Left out: the lines' own dynamics between valve and ports (their volume is in the dead volumes) and the oil's temperature.

use super::*;
use sim_core::draw::{M3, UPRIGHT, V3, add, facing, laid, line};
use sim_core::{Part, Shape};

/// The keys of an oil cylinder's table. docs/config-reference.md tells them.
pub const TABLE: &str = r#"
medium = "oil"
piston_diameter_m = 0.04
rod_diameter_m = 0.028
stroke_m = 0.2
moved_mass_kg = 50.0
payload_kg = 0.0
incline_deg = 0.0
dead_volume_cap_m3 = 5.0e-5
dead_volume_rod_m3 = 5.0e-5
supply_pressure_bar = 100.0
ambient_pressure_pa = 101325.0
ambient_temperature_k = 313.15
bulk_modulus_pa = 1.6e9
entrained_air_share = 0.005
gas_exponent = 1.4
valve = "proportional"
valve_flow_l_min = 24.0
valve_flow_drop_bar = 35.0
valve_rod_share = 1.0
valve_laminar_bar = 1.0
seal_leak_l_min_bar = 0.0
pump_flow_l_min = 27.0
pump_band_bar = 4.0
pump_lag_s = 0.05
pump_efficiency = 0.85
relief_pressure_bar = 120.0
relief_flow_l_min_bar = 5.0
accumulator_volume_m3 = 1.0e-3
accumulator_precharge_bar = 80.0
line_volume_m3 = 3.0e-4
stop_stiffness_n_m = 1.0e8
stop_damping_n_s_m = 20000.0
friction_coulomb_n = 50.0
friction_coulomb_n_bar = 1.0
friction_stiction_ratio = 1.3
friction_stribeck_m_s = 0.01
friction_viscous_n_s_m = 200.0
friction_smoothing_m_s = 0.002
load_force_n = 0.0
sensor_band_m = 0.002
sensor_delay_s = 0.005
start = "retracted"
load_factor_limit = 0.67
rated_pressure_bar = 160.0
rated_speed_m_s = 0.5
supply_dip_limit = 0.1
suction_limit = 0.5
buckling_length_m = 0.5
buckling_limit = 0.286
"#;
/// The effects a file with an oil cylinder has beside every cylinder's.
pub const EFFECTS: [&str; 2] = ["cylinder_entrained_air", "cylinder_supply_dynamics"];

/// Where an oil cylinder keeps in its state what a pneumatic one keeps of its gas: both chambers' pressures, the supply's and the
/// pump's flow; then the running totals: oil through the valve (m^3), the pump's work, the throttling's heat (J).
pub const P1: usize = M1;
pub const P2: usize = U1;
pub const PS: usize = M2;
const PUMP: usize = U2;
const OIL: usize = AIR;
pub const WORK: usize = H_IN;
pub const HEATED: usize = H_OUT;

/// The signals of an oil cylinder, after `cylinder.<id>.`; the first ones are every cylinder's.
pub const SIGNALS: [(&str, &str); 18] = [
    ("position", "m"),
    ("velocity", "m/s"),
    ("pressure_cap", "Pa"),
    ("pressure_rod", "Pa"),
    ("spool", ""),
    ("sensor_retracted", ""),
    ("sensor_extended", ""),
    ("load_factor", ""),
    ("pressure_supply", "Pa"),
    ("pump_flow", "l/min"),
    ("valve_flow", "l/min"),
    ("oil", "l"),
    ("pump_power", "W"),
    ("heat_power", "W"),
    ("pressure_highest", "Pa"),
    ("supply_dip", ""),
    ("suction", ""),
    ("buckling", ""),
];
/// Its checks: name, signal, the key of its limit.
const CHECKS: [(&str, &str, &str); 5] = [
    ("cylinder-pressure", "pressure_highest", "rated_pressure_bar"),
    ("cylinder-speed", "velocity", "rated_speed_m_s"),
    ("cylinder-supply", "supply_dip", "supply_dip_limit"),
    ("cylinder-suction", "suction", "suction_limit"),
    ("cylinder-buckling", "buckling", "buckling_limit"),
];
/// Young's modulus of the rod's steel, Pa.
/// Where the bubbles' softening ends, Pa.
const LEAST: f64 = 5e3;
const STEEL_E: f64 = 2.06e11;
const L_MIN: f64 = 1e-3 / 60.0;

#[derive(Debug, Clone, Copy)]
pub struct Oil {
    ambient: f64,
    bulk: f64,
    air: f64,
    n: f64,
    /// k of a fully open edge, m^3/(s sqrt(Pa)), the pressure drop the flow is laminar below, and the seal's leak, m^3/(s Pa).
    edge: f64,
    /// The rod side's edges against the cap side's.
    sides: [f64; 2],
    laminar: f64,
    leak: f64,
    /// The supply stands still at its set pressure (effects.cylinder_supply_dynamics off).
    steady: bool,
    set: f64,
    pump: f64,
    band: f64,
    lag: f64,
    efficiency: f64,
    relief: [f64; 2],
    accumulator: [f64; 2],
    line: f64,
    limits: [f64; 5],
    /// The force that buckles the rod (Euler), N.
    buckling: f64,
}

/// A hydraulic hose of black rubber through `points`, `thick` outside; only to be seen.
pub(super) fn rubber(out: &mut Vec<Part>, points: &[V3], thick: f64) {
    strips(out, "hose", points, thick, [0.07, 0.07, 0.075]);
}

/// A bent steel pipe, the same.
pub(super) fn pipework(out: &mut Vec<Part>, points: &[V3], thick: f64) {
    strips(out, "pipe", points, thick, [0.75, 0.75, 0.78]);
}

fn strips(out: &mut Vec<Part>, id: &'static str, points: &[V3], thick: f64, color: [f32; 3]) {
    let from = out.len();
    line(out, id, points, thick, color);
    out[from..].iter_mut().for_each(|p| p.visual = true);
}

/// The flows of one moment, m^3/s at ambient pressure: into each chamber, out of the supply through the valve, and the heat of
/// the throttling, W.
struct Through {
    into: [f64; 2],
    supply: f64,
    heat: f64,
}

impl Oil {
    pub(super) fn from_config(cfg: &Config, path: &str, ambient: f64, supply: f64) -> Result<Self, ConfigError> {
        let at = |k: &str| format!("{path}.{k}");
        let pos = |k: &str| cfg.positive(&at(k));
        let nonneg = |k: &str| cfg.non_negative(&at(k));
        let air = if cfg.bool("effects.cylinder_entrained_air")? { nonneg("entrained_air_share")? } else { 0.0 };
        let n = pos("gas_exponent")?;
        let relief = ambient + pos("relief_pressure_bar")? * 1e5;
        let band = pos("pump_band_bar")? * 1e5;
        for (wrong, key) in [
            (air >= 0.2, "entrained_air_share"),
            (n <= 1.0, "gas_exponent"),
            (pos("pump_efficiency")? > 1.0, "pump_efficiency"),
            (relief < supply + band, "relief_pressure_bar"),
            (supply <= ambient, "supply_pressure_bar"),
        ] {
            if wrong {
                return Err(ConfigError::Invalid(at(key)));
            }
        }
        let rod = pos("rod_diameter_m")?;
        let inertia = std::f64::consts::PI * rod.powi(4) / 64.0;
        let limits = ["rated_pressure_bar", "rated_speed_m_s", "supply_dip_limit", "suction_limit", "buckling_limit"];
        let mut limit = [0.0; 5];
        for (l, key) in limit.iter_mut().zip(limits) {
            *l = pos(key)?;
        }
        limit[0] = ambient + limit[0] * 1e5;
        Ok(Self {
            ambient,
            bulk: pos("bulk_modulus_pa")?,
            air,
            n,
            edge: pos("valve_flow_l_min")? * L_MIN / (pos("valve_flow_drop_bar")? * 1e5).sqrt(),
            sides: [1.0, pos("valve_rod_share")?],
            laminar: pos("valve_laminar_bar")? * 1e5,
            leak: nonneg("seal_leak_l_min_bar")? * L_MIN / 1e5,
            steady: !cfg.bool("effects.cylinder_supply_dynamics")?,
            set: supply,
            pump: pos("pump_flow_l_min")? * L_MIN,
            band,
            lag: pos("pump_lag_s")?,
            efficiency: pos("pump_efficiency")?,
            relief: [relief, pos("relief_flow_l_min_bar")? * L_MIN / 1e5],
            accumulator: [nonneg("accumulator_volume_m3")?, ambient + nonneg("accumulator_precharge_bar")? * 1e5],
            line: pos("line_volume_m3")?,
            limits: limit,
            buckling: (std::f64::consts::PI / pos("buckling_length_m")?).powi(2) * STEEL_E * inertia,
        })
    }

    /// The power unit as it is drawn, its feet's middle at `at` and its long side along x: the tank, and on its lid the electric
    /// motor with the pump, the accumulator, the valve block with relief valve and gauge, and the return filter. Only to be
    /// seen. The accumulator holds the config's gas, the motor and the pump go by the config's flow and pressure; the rest
    /// are proportions. Gives the ways the pressure line and the return take out of it: from their fittings to before the
    /// tank's front, a hand's breadth over its lid.
    pub(super) fn draw_unit(&self, at: V3, out: &mut Vec<Part>) -> [[V3; 3]; 2] {
        let cube = |v: f64| v.cbrt();
        // [estimate] from memory: a tank of three minutes of the pump's flow under 15 % of air, in the proportions 1.5 : 1 : 0.85.
        let k = cube(self.pump * 60.0 * 3.0 * 1.15 / (1.5 * 0.85));
        let (long, deep, high) = (1.5 * k, k, 0.85 * k);
        // [estimate] from memory: an IEC motor of 7.5 kW is 260 mm thick and 400 mm long, a swash plate pump of 27 l/min 130 mm
        // and 200 mm: both grow with the cube root of what they do.
        let power = cube(self.pump * (self.set - self.ambient) / self.efficiency / 7.5e3).max(0.3);
        let flow = cube(self.pump / (27.0 * L_MIN)).max(0.3);
        let (motor, bell, pump) =
            ([0.13 * power, 0.4 * power], [0.1 * power, 0.09 * power], [0.065 * flow, 0.2 * flow]);
        let (paint, dark, steel) = ([0.2, 0.33, 0.42], [0.3, 0.32, 0.36], [0.75, 0.75, 0.78]);
        let lid = 0.06 + high + 0.012;
        let mut put = |id, shape: Shape, p: V3, color, rot: M3| {
            out.push(Part::new(id, shape, add(at, p), color).facing(rot).seen());
        };
        let (lying, standing) = (facing([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]), facing([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]));
        let block = |size: V3| Shape::Box { size };
        let round = |[radius, length]: [f64; 2]| Shape::Cylinder { radius, length };
        for (x, y) in [(-0.45, -0.42), (0.45, -0.42), (-0.45, 0.42), (0.45, 0.42)] {
            put("unit-foot", block([0.06, 0.06, 0.06]), [x * long, y * deep, 0.03], dark, UPRIGHT);
        }
        put("unit-tank", block([long, deep, high]), [0.0, 0.0, 0.06 + 0.5 * high], paint, UPRIGHT);
        put("unit-lid-plate", block([long + 0.03, deep + 0.03, 0.012]), [0.0, 0.0, lid - 0.006], [0.6; 3], UPRIGHT);
        put(
            "unit-glass",
            block([0.03, 0.012, 0.4 * high]),
            [0.3 * long, -0.5 * deep, 0.06 + 0.6 * high],
            [0.05; 3],
            UPRIGHT,
        );
        // Motor, bell housing and pump in one line, on two rails.
        let (y, axis) = (0.2 * deep, lid + 0.03 + motor[0]);
        let mut x = 0.62 * long - (motor[1] + bell[1] + pump[1]);
        for side in [-0.6, 0.6] {
            let rail = block([motor[1] * 0.8, 0.04, 0.03 + 0.4 * motor[0]]);
            let z = lid + 0.5 * (0.03 + 0.4 * motor[0]);
            put("unit-mount", rail, [x + 0.5 * motor[1], y + side * motor[0], z], dark, UPRIGHT);
        }
        let line = [("unit-motor", motor, paint), ("unit-bell", bell, dark), ("unit-pump", pump, [0.12, 0.13, 0.14])];
        for (id, size, color) in line {
            put(id, round(size), [x + 0.5 * size[1], y, axis], color, lying);
            x += size[1];
        }
        let outlet = add(at, [x - 0.5 * pump[1], y - pump[0], axis]);
        // The valve block at the front of the lid, its gauge towards the front, the relief valve on its side.
        let valves = [0.28 * long, -0.28 * deep, lid + 0.06];
        let on = |x: f64, y: f64, z: f64| add(valves, [x, y, z]);
        put("unit-block", block([0.18, 0.1, 0.12]), valves, steel, UPRIGHT);
        put("unit-relief", round([0.018, 0.08]), on(-0.13, 0.0, 0.02), steel, lying);
        put("unit-gauge", round([0.032, 0.025]), on(0.04, -0.06, 0.03), [0.12; 3], UPRIGHT);
        put("unit-dial", round([0.028, 0.004]), on(0.04, -0.074, 0.03), [0.92; 3], UPRIGHT);
        // The return filter's head on the lid.
        let back = [-0.1 * long, -0.28 * deep, lid];
        put("unit-filter", round([0.045, 0.09]), add(back, [0.0, 0.0, 0.045]), dark, standing);
        // [estimate] a bladder accumulator takes half as much room again as its gas and is 2.65 times as long as thick.
        let gas = self.accumulator[0];
        if gas > 0.0 {
            let radius = cube(1.5 * gas / (5.3 * std::f64::consts::PI));
            let foot = [-0.38 * long, -0.25 * deep, lid];
            let up = 0.05 + 2.65 * radius;
            put(
                "unit-accumulator",
                round([radius, 5.3 * radius]),
                add(foot, [0.0, 0.0, up]),
                [0.45, 0.1, 0.09],
                standing,
            );
            put("unit-neck", round([0.02, 0.05]), add(foot, [0.0, 0.0, 0.025]), steel, standing);
            put("unit-clamp", block([2.3 * radius, 2.3 * radius, 0.025]), add(foot, [0.0, 0.0, up]), dark, UPRIGHT);
            let post = block([0.04, 0.02, up + 0.04]);
            put("unit-post", post, add(foot, [0.0, 1.15 * radius + 0.01, 0.5 * up + 0.02]), dark, UPRIGHT);
            // Behind the filter to the block.
            let pipe = [
                add(foot, [0.02, 0.0, 0.03]),
                add(foot, [0.05, 0.0, 0.03]),
                [foot[0] + 0.09, valves[1] + 0.075, foot[2] + 0.03],
                on(-0.15, 0.075, -0.03),
                on(-0.12, 0.035, -0.03),
                on(-0.09, 0.035, -0.03),
            ];
            pipework(out, &pipe.map(|p| add(at, p)), 0.012);
        }
        let from_pump =
            [outlet, add(outlet, [0.0, -0.06, 0.0]), add(at, on(0.02, 0.06, 0.1)), add(at, on(0.02, 0.0, 0.06))];
        rubber(out, &laid(&from_pump, 0.12, 5), 0.022);
        let before = |x: f64| add(at, [x, -0.5 * deep - 0.07, lid + 0.1]);
        let (pressure, back) = (on(0.09, 0.0, 0.02), add(back, [0.0, -0.045, 0.06]));
        [
            [add(at, pressure), add(at, add(pressure, [0.07, -0.02, 0.02])), before(pressure[0] + 0.07)],
            [add(at, back), add(at, add(back, [0.0, -0.05, 0.02])), before(back[0])],
        ]
    }

    /// What the liquid and what the air's bubbles take at `p` (from `LEAST` on).
    fn parts(&self, p: f64) -> [f64; 2] {
        let bubbles = if self.air > 0.0 { self.air * (self.ambient / p).powf(1.0 / self.n) } else { 0.0 };
        [(1.0 - self.air) * (1.0 - (p - self.ambient) / self.bulk), bubbles]
    }
    /// v(p): the volume of what takes 1 at ambient pressure.
    pub fn volume(&self, p: f64) -> f64 {
        let [liquid, bubbles] = self.parts(p.max(LEAST));
        (liquid + bubbles) * ((LEAST - p).max(0.0) / self.stiffness(p)).exp()
    }
    /// E(p), Pa.
    pub fn stiffness(&self, p: f64) -> f64 {
        let p = p.max(LEAST);
        let [liquid, bubbles] = self.parts(p);
        (liquid + bubbles) / ((1.0 - self.air) / self.bulk + bubbles / (self.n * p))
    }
    /// w(p), J per m^3 at ambient pressure.
    fn stored(&self, p: f64) -> f64 {
        let (pa, held) = (self.ambient, p.max(LEAST));
        let above = (1.0 - self.air) * (held * held - pa * pa) / (2.0 * self.bulk)
            + (held * self.parts(held)[1] - pa * self.air) / (self.n - 1.0);
        // Below LEAST, with E held: the integral of -p dv.
        let e = self.stiffness(p);
        above + (held + e) * self.volume(held) - (p + e) * self.volume(p)
    }
    /// h(p) = w + p v, J/m^3.
    fn enthalpy(&self, p: f64) -> f64 {
        self.stored(p) + p * self.volume(p)
    }

    /// The flow through an edge open by `open` from `up` to `down` (backwards below 0), m^3/s.
    pub fn through(&self, open: f64, up: f64, down: f64) -> f64 {
        let drop = up - down;
        open * self.edge * drop / (drop * drop + self.laminar * self.laminar).powf(0.25)
    }

    /// The accumulator's gas and the oil beside it (its shell's rest and the line), m^3, at the supply pressure `ps`.
    fn supply_volumes(&self, ps: f64) -> [f64; 2] {
        let [shell, precharge] = self.accumulator;
        let gas = if ps > precharge { shell * (precharge / ps).powf(1.0 / self.n) } else { shell };
        [gas, self.line + shell - gas]
    }
    /// dV/dp of the supply, m^3/Pa.
    fn supply_give(&self, ps: f64) -> f64 {
        let [gas, oil] = self.supply_volumes(ps);
        oil / self.stiffness(ps) + if ps > self.accumulator[1] { gas / (self.n * ps) } else { 0.0 }
    }

    /// What the pump is asked for at the supply pressure `ps`, and what the relief valve lets off.
    fn asked(&self, ps: f64) -> f64 {
        self.pump * ((self.set + self.band - ps) / self.band).clamp(0.0, 1.0)
    }
    fn relieved(&self, ps: f64) -> f64 {
        self.relief[1] * (ps - self.relief[0]).max(0.0)
    }
}

impl Cylinder {
    fn oil_flows(&self, oil: &Oil, s: &[f64], spool: f64) -> Through {
        let mut f = Through { into: [0.0; 2], supply: 0.0, heat: 0.0 };
        let mut heat = |q: f64, up: f64, down: f64| f.heat += q * (oil.enthalpy(up) - oil.enthalpy(down));
        for (i, p) in [s[P1], s[P2]].into_iter().enumerate() {
            let toward = if i == 0 { spool } else { -spool };
            let [from, to] = [toward, -toward].map(|y| self.spool.map_or(0.0, |v| v.opening(y)));
            let side = oil.sides[i];
            let (fed, drained) = (oil.through(side * from, s[PS], p), oil.through(side * to, p, oil.ambient));
            heat(fed, s[PS], p);
            heat(drained, p, oil.ambient);
            f.supply += fed;
            f.into[i] = fed - drained;
        }
        let past = oil.leak * (s[P1] - s[P2]);
        heat(past, s[P1], s[P2]);
        f.into[0] -= past;
        f.into[1] += past;
        f
    }

    /// The rates of an oil cylinder's states but its place, speed and spool (`Cylinder::derivatives_with`).
    pub(super) fn oil_rates(&self, oil: &Oil, s: &[f64], out: &mut [f64]) {
        let f = self.oil_flows(oil, s, s[SPOOL]);
        let volumes = self.volumes(s[X]);
        let grows = [self.a1 * s[V], -self.a2 * s[V]];
        for (i, at) in [P1, P2].into_iter().enumerate() {
            out[at] = oil.stiffness(s[at]) / volumes[i] * (f.into[i] * oil.volume(s[at]) - grows[i]);
        }
        let ps = s[PS];
        // (A supply that stands still: the pump gives what the valve takes.)
        let (pump, relieved) = if oil.steady { (f.supply, 0.0) } else { (s[PUMP], oil.relieved(ps)) };
        let net = pump - relieved - f.supply;
        out[PS] = if oil.steady { 0.0 } else { oil.volume(ps) * net / oil.supply_give(ps) };
        out[PUMP] = if oil.steady { 0.0 } else { (oil.asked(ps) - s[PUMP]) / oil.lag };
        let lift = oil.enthalpy(ps) - oil.ambient;
        out[OIL] = f.supply;
        out[WORK] = pump * lift;
        out[HEATED] = f.heat + relieved * lift;
        out[HEAT] = 0.0;
    }

    /// The oil's states at rest with the chambers at the pressures `p`: the pump replaces what the valve leaks at its centre.
    pub(super) fn oil_rest(&self, oil: &Oil, p: [f64; 2], s: &mut [f64]) {
        (s[P1], s[P2], s[PS]) = (p[0], p[1], oil.set);
        if oil.steady {
            return;
        }
        // By halving: the pressure in the control band at which the pump gives what the valve leaks.
        let (mut low, mut high) = (oil.set, oil.set + oil.band);
        for _ in 0..60 {
            s[PS] = 0.5 * (low + high);
            s[PUMP] = oil.asked(s[PS]);
            let more = s[PUMP] > self.oil_flows(oil, s, s[SPOOL]).supply;
            (low, high) = if more { (s[PS], high) } else { (low, s[PS]) };
        }
    }

    /// What the system has stored (chambers, accumulator, piston), J, less the ambient pressure's work on the oil in it: its
    /// change is the pump's work less the heat and the work lost (`WORK`, `HEATED`, `LOSS`). None for a pneumatic cylinder.
    pub fn oil_energy(&self, s: &[f64]) -> Option<f64> {
        let oil = self.oil.as_ref()?;
        let volumes = self.volumes(s[X]);
        let held = |v: f64, p: f64| v / oil.volume(p) * (oil.stored(p) - oil.ambient);
        let mut energy = self.mechanical_energy(s) + held(volumes[0], s[P1]) + held(volumes[1], s[P2]);
        if !oil.steady {
            let [gas, beside] = oil.supply_volumes(s[PS]);
            energy += held(beside, s[PS]) + s[PS].max(oil.accumulator[1]) * gas / (oil.n - 1.0);
        }
        Some(energy)
    }

    /// w0^2 and the piston's jerk per share of the valve's opening, extending or retracting (`servo`): the oil's.
    pub(super) fn oil_spring(&self, oil: &Oil, x: f64, p: [f64; 2]) -> f64 {
        let v = self.volumes(x);
        (oil.stiffness(p[0]) * self.a1 * self.a1 / v[0] + oil.stiffness(p[1]) * self.a2 * self.a2 / v[1]) / self.moved()
    }
    pub(super) fn oil_drive(&self, oil: &Oil, x: f64, p: [f64; 2], extending: bool) -> f64 {
        let v = self.volumes(x);
        let fill = |i: usize| oil.through(oil.sides[i], oil.set, p[i]);
        let empty = |i: usize| oil.through(oil.sides[i], p[i], oil.ambient);
        let (one, two) = if extending { (fill(0), empty(1)) } else { (empty(0), fill(1)) };
        let rate = |i: usize, q: f64| oil.stiffness(p[i]) * oil.volume(p[i]) * q.max(0.0) / v[i];
        // At least a tenth of the nominal gain: a chamber at the supply's pressure would ask for an opening without end.
        let least = 0.1 * oil.through(1.0, oil.set, oil.ambient);
        (self.a1 * rate(0, one.max(least * oil.sides[0])) + self.a2 * rate(1, two.max(least * oil.sides[1])))
            / self.moved()
    }

    /// `Cylinder::stiffest` for oil: the edges and the leak on the smallest chamber, the pump and the edges on the supply where
    /// the accumulator is empty, and the piston on both chambers.
    pub(super) fn oil_stiffest(&self, oil: &Oil) -> Vec<(&'static str, f64)> {
        let stiff = oil.stiffness(oil.relief[0]);
        let edge = oil.edge / oil.laminar.sqrt();
        let small = self.dead[0].min(self.dead[1]);
        let ends = [0.0, self.stroke].map(|x| self.oil_spring(oil, x, [oil.relief[0]; 2]) * self.moved() / self.mass);
        vec![
            ("flow", stiff * (edge + 2.0 * oil.leak) / small),
            ("supply", stiff * (2.0 * edge + oil.relief[1]) / oil.line),
            ("pump", 1.0 / oil.lag),
            ("oil spring", ends[0].max(ends[1]).sqrt()),
        ]
    }

    pub(super) fn oil_signals(&self, oil: &Oil, s: &[f64], out: &mut Vec<f64>) {
        let f = self.oil_flows(oil, s, s[SPOOL]);
        let sensors = self.sensors();
        let (pump, relieved) = if oil.steady { (f.supply, 0.0) } else { (s[PUMP], oil.relieved(s[PS])) };
        let lift = oil.enthalpy(s[PS]) - oil.ambient;
        out.extend([
            s[X],
            s[V],
            s[P1],
            s[P2],
            s[SPOOL],
            sensors[0] as u8 as f64,
            sensors[1] as u8 as f64,
            self.load_factor(),
            s[PS],
            pump / L_MIN,
            f.supply / L_MIN,
            s[OIL] * 1e3,
            pump * lift / oil.efficiency,
            f.heat + relieved * lift,
            s[P1].max(s[P2]),
            ((oil.set - s[PS]) / (oil.set - oil.ambient)).max(0.0),
            (1.0 - s[P1].min(s[P2]) / oil.ambient).max(0.0),
            // What presses the rod: the cap side's force less the rod side's.
            ((s[P1] - oil.ambient) * self.a1 - (s[P2] - oil.ambient) * self.a2).max(0.0) / oil.buckling,
        ]);
    }

    pub(super) fn oil_checks(
        &self,
        oil: &Oil,
    ) -> impl Iterator<Item = (&'static str, &'static str, &'static str, f64)> {
        CHECKS.iter().zip(oil.limits).map(|(&(check, signal, key), limit)| (check, signal, key, limit))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Rk4;

    const H: f64 = 1e-5;

    /// The cylinder of `TABLE` (40 mm bore, 28 mm rod: A1 = 1.256637e-3 m2, A2 = 6.408849e-4 m2, 200 mm stroke, 50 kg), horizontal,
    /// without friction unless `changes` say.
    fn cylinder(changes: &[&str]) -> Cylinder {
        let mut cfg = Config::parse(&format!(
            "format_version = 1\n[effects]\ngravity = true\npayload = true\ncylinder_friction = false\ncylinder_cushion = true\n\
             cylinder_reaction = true\ncylinder_entrained_air = true\ncylinder_supply_dynamics = true\n[c]\n{TABLE}{}{}",
            servo::VALVE_TABLE,
            servo::LOOP_TABLE
        ))
        .unwrap();
        for change in changes {
            cfg.set_text(change).unwrap();
        }
        Cylinder::from_config(&cfg, "z", "cylinder", "c", H).unwrap()
    }

    fn run(c: &Cylinder, s: &mut [f64], spool: f64, seconds: f64, mut each: impl FnMut(f64, &[f64])) {
        let mut rk = Rk4::new(STATES);
        for k in 0..(seconds / H).round() as usize {
            rk.step(|y, dy| c.derivatives_with(y, spool, dy), s, H);
            each((k + 1) as f64 * H, s);
        }
    }

    fn near(a: f64, b: f64, tol: f64, what: &str) {
        assert!((a - b).abs() <= tol * b.abs(), "{what}: {a} against {b} (tolerance {tol})");
    }

    /// Oil of 1.6 GPa with 0.5 % of air at 50 bar absolute, by hand: the bubbles take 0.005 (1.01325 / 50)^(1/1.4) = 3.086763e-4, the
    /// liquid 0.995 (1 - 4.898675e6 / 1.6e9) = 0.9919536, together v = 0.9922623; its give is 0.995 / 1.6e9 + 3.086763e-4 / (1.4 *
    /// 5e6) = 6.659720e-10 1/Pa, E = 1.489947 GPa. v and E belong together, and w's rise is the work done on it, dw = -p dv.
    /// Without the air E = v E0.
    #[test]
    fn air_in_the_oil_softens_it_by_the_hand_calculated_amount() {
        let oil = cylinder(&[]).oil.unwrap();
        near(oil.volume(5e6), 0.9922623, 1e-7, "v");
        near(oil.stiffness(5e6), 1.489947e9, 1e-6, "E");
        for p in [-2e3, 3e3, 2e5, 1e6, 5e6, 2e7f64] {
            let (d, two) = (p.abs() * 1e-4, 2e-4 * p.abs());
            let dv = (oil.volume(p + d) - oil.volume(p - d)) / two;
            near(-oil.volume(p) / dv, oil.stiffness(p), 1e-5, "E from v");
            near((oil.stored(p + d) - oil.stored(p - d)) / two, -p * dv, 1e-5, "w");
        }
        let pure = cylinder(&["effects.cylinder_entrained_air = false"]).oil.unwrap();
        near(pure.stiffness(5e6), 1.6e9 * (1.0 - 4.898675e6 / 1.6e9), 1e-9, "E without air");
    }

    /// The power unit is as large as what the config gives it, by hand: three minutes of 27 l/min are 81 l, with 15 % of air a
    /// tank of 0.09315 m3; 1 l of gas takes a bottle of 1.5 l, 2.65 times as long as thick: a radius of (1.5e-3 / (5.3 pi))^(1/3)
    /// = 44.83 mm. Eight times the gas is twice as thick, and without an accumulator there is none.
    #[test]
    fn the_power_unit_is_drawn_as_large_as_the_config_s_flow_and_gas_ask_for() {
        let drawn = |changes: &[&str]| {
            let mut parts = Vec::new();
            cylinder(changes).oil.unwrap().draw_unit([0.0; 3], &mut parts);
            let of = |id: &str| parts.iter().find(|p| p.id == id).map(|p| p.shape.clone());
            let Some(Shape::Box { size }) = of("unit-tank") else { panic!("no tank") };
            let bottle = of("unit-accumulator").map(|s| match s {
                Shape::Cylinder { radius, length } => [radius, length],
                _ => panic!("no bottle"),
            });
            (size[0] * size[1] * size[2], bottle)
        };
        let (tank, bottle) = drawn(&[]);
        near(tank, 0.09315, 1e-9, "the tank");
        let [radius, length] = bottle.unwrap();
        near(radius, 0.04483, 1e-3, "the bottle's radius");
        near(length, 5.3 * 0.04483, 1e-3, "the bottle's length");
        near(drawn(&["c.accumulator_volume_m3 = 8.0e-3"]).1.unwrap()[0], 2.0 * 0.04483, 1e-3, "of 8 l");
        near(drawn(&["c.pump_flow_l_min = 54.0"]).0, 2.0 * 0.09315, 1e-9, "the tank of twice the flow");
    }

    /// A valve of 24 l/min at 35 bar per edge lets 24 sqrt(2) = 33.941 l/min through at 70 bar (the laminar 1 bar takes 5e-5 of it), as
    /// much backwards, half of it half open.
    #[test]
    fn an_edge_lets_through_by_the_square_root_of_its_drop() {
        let oil = cylinder(&[]).oil.unwrap();
        near(oil.through(1.0, 80e5, 10e5) / L_MIN, 33.941, 1e-4, "at 70 bar");
        near(oil.through(0.5, 10e5, 80e5) / L_MIN, -16.9706, 1e-4, "backwards, half open");
        near(oil.through(1.0, 45e5, 10e5) / L_MIN, 24.0, 3e-4, "the nominal flow");
    }

    /// The hydraulic natural frequency, by hand: a piston with a rod of next to nothing (1 mm) has A1 = A2 = A = 1.256637e-3 m2, and in
    /// mid-stroke V = 2 (0.5e-4 + 1.256637e-4) = 3.513274e-4 m3 between its ports. Pure oil at the closed centre's level, 50 bar gauge,
    /// has E = 1.6e9 (1 - 5e6 / 1.6e9) = 1.595e9 Pa: w0 = sqrt(4 E A^2 / (V m)) = sqrt(4 * 1.595e9 * 1.579137e-6 / (3.513274e-4 * 50)) =
    /// 757.31 1/s, 120.53 Hz. Left to ring there on closed ports the piston keeps that time.
    #[test]
    fn the_piston_rings_at_the_hydraulic_natural_frequency() {
        let c = cylinder(&["c.rod_diameter_m = 0.001", "effects.cylinder_entrained_air = false"]);
        let p = c.level();
        near(p[0], 5e6 + 101325.0, 1e-3, "the level");
        near(c.spring(0.1, p).sqrt(), 757.31, 1e-3, "w0");
        let mut s = Vec::new();
        c.still(0.1, p, &mut s);
        s[V] = 1e-3;
        let (mut crossings, mut last) = (Vec::new(), 0.0);
        run(&c, &mut s, 0.0, 0.2, |t, s| {
            if last < 0.1 && s[X] >= 0.1 {
                crossings.push(t);
            }
            last = s[X];
        });
        let turns = (crossings.len() - 1) as f64;
        near(turns / (crossings.last().unwrap() - crossings[0]), 120.53, 2e-3, "the ringing");
    }

    /// The steady speed, by hand: with the valve fully open the cap side takes A1 v = k sqrt(ps - p1) and the rod side gives A2 v = k
    /// sqrt(p2) (gauge), k = 4e-4 / sqrt(35e5) = 2.138090e-7 m3/(s sqrt(Pa)), and p1 A1 - p2 A2 = F: v = k sqrt((ps A1 - F) / (A1^3 + A2^3))
    /// = 0.50555 m/s at 100 bar and no load, 0.39229 m/s against 5000 N. With the rod side's edges half as wide its A2 v is k / 2
    /// sqrt(p2), A2^3 counts four times: 0.43490 m/s. (That the oil shrinks by 0.3 % at 50 bar is not in it.)
    #[test]
    fn a_loaded_piston_runs_at_the_hand_calculated_speed() {
        for (load, share, speed) in [(0.0, 1.0, 0.50555), (5000.0, 1.0, 0.39229), (0.0, 0.5, 0.43490)] {
            let c = cylinder(&[
                &format!("c.load_force_n = {load:?}"),
                &format!("c.valve_rod_share = {share:?}"),
                "effects.cylinder_supply_dynamics = false",
                "effects.cylinder_entrained_air = false",
                "c.stroke_m = 1.0",
            ]);
            let mut s = Vec::new();
            c.still(0.1, c.level(), &mut s);
            run(&c, &mut s, 1.0, 1.0, |_, _| ());
            near(s[V], speed, 5e-3, "the speed");
        }
    }

    /// The accumulator, by hand: 1 l precharged to 80 bar holds at 100 bar V0 (81.01325 / 101.01325)^(1/1.4) = 0.854192 l of gas. 0.1 l
    /// of pure oil (counted at ambient pressure) is 0.1 (1 - 9.3e6 / 1.6e9) = 0.09942 l at the mean 93 bar, and the 0.45 l left in the
    /// line and the shell, 0.40 l in the mean, give 0.40 * 14.4e5 / 1.6e9 = 0.00036 l of it: the gas has 0.953252 l and 81.01325 /
    /// 0.953252^1.4 = 86.629 bar absolute.
    #[test]
    fn the_accumulator_gives_its_oil_by_the_gas_s_law() {
        let c =
            cylinder(&["c.pump_flow_l_min = 1e-6", "c.valve_overlap = -0.1", "effects.cylinder_entrained_air = false"]);
        let mut s = Vec::new();
        c.still(0.1, c.level(), &mut s);
        s[PS] = 100e5 + 101325.0;
        let mut at = 0.0;
        run(&c, &mut s, 0.0, 6.0, |_, s| {
            if at == 0.0 && s[OIL] >= 1e-4 {
                at = s[PS];
            }
        });
        near(at, 86.629e5, 3e-4, "the pressure after 0.1 l");
    }

    /// The balance of a whole stroke out and back, with everything on: friction, stops, leak, air, a pump that is late and a relief
    /// valve that opens: the pump's work is what the system has more, the throttling's heat and the work lost, to 1e-6 of it.
    #[test]
    fn the_pump_s_work_is_stored_throttled_or_rubbed_away() {
        let c = cylinder(&[
            "effects.cylinder_friction = true",
            "c.seal_leak_l_min_bar = 0.01",
            "c.relief_pressure_bar = 104.0",
            "c.pump_lag_s = 0.3",
            "c.incline_deg = 40.0",
        ]);
        let mut s = Vec::new();
        c.still(0.1, c.level(), &mut s);
        let before = c.oil_energy(&s).unwrap();
        let mut highest = 0f64;
        for spool in [0.6, -0.9, 0.0] {
            run(&c, &mut s, spool, 0.6, |_, s| highest = highest.max(s[PS]));
        }
        assert!(highest > 105.5e5, "the relief valve never opened: {highest}");
        assert!(s[WORK] > 1000.0 && s[HEATED] > 500.0 && s[LOSS] > 10.0, "{s:?}");
        let rest = s[WORK] - (c.oil_energy(&s).unwrap() - before) - s[HEATED] - s[LOSS];
        assert!(rest.abs() < 1e-6 * s[WORK], "{rest} J of {} J", s[WORK]);
    }
}
