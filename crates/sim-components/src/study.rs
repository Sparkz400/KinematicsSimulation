//! Component calculations fed by identified inputs and actual cycle extrema.
//! Deliberately separate from the time integrator. A peak of one signal and
//! the peak of another need not coincide. No result here releases a machine.
//! No material constants, friction coefficients or loads are filled in; what a printed formula itself fixes (SKF's
//! constants per bearing series, Schlenk's 0.048) comes with the formula.
use crate::analysis::CycleLoad;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use toml::{Table, Value};

/// Each referenced value carries a unit. Linear motors must never supply
/// a torque or an angular speed in place of a force or a linear speed.
pub type Signals = BTreeMap<String, (&'static str, f64)>;

pub fn signals(load: &CycleLoad, linear: impl Fn(usize) -> bool) -> Signals {
    let mut values = Signals::new();
    values.insert("cycle.duration".into(), ("s", load.duration));
    if let Some((lo, hi)) = load.belt_tension {
        values.insert("belt.min".into(), ("N", lo));
        values.insert("belt.max".into(), ("N", hi));
    }
    if let Some(peak) = load.radial_load_peak {
        values.insert("bearing.peak".into(), ("N", peak));
    }
    for (i, m) in load.motors.iter().enumerate() {
        let (effort, speed) = if linear(i) { ("N", "m/s") } else { ("N m", "rad/s") };
        for (key, unit, value) in [
            ("peak", effort, m.peak_torque),
            ("rms", effort, m.rms_torque),
            ("speed", speed, m.peak_speed),
            ("current", "A", m.rms_current),
            ("winding_rise", "K", m.winding_rise),
            ("housing_rise", "K", m.housing_rise),
            ("energy_in", "J", m.energy_in),
            ("regenerated", "J", m.energy_regenerated),
        ] {
            values.insert(format!("motor.{i}.{key}"), (unit, value));
        }
    }
    values
}

#[derive(Debug)]
pub struct ResultRow {
    pub id: String,
    pub model: String,
    pub source: String,
    pub inputs: String,
    pub quantity: String,
    pub unit: &'static str,
    pub value: f64,
    pub formula: &'static str,
}

struct Case<'a> {
    fields: Table,
    signals: &'a Signals,
    used: Vec<String>,
    results: Vec<(String, &'static str, f64, &'static str)>,
}

type Checked<T> = Result<T, String>;

fn require(ok: bool, what: &str) -> Checked<()> {
    if ok { Ok(()) } else { Err(what.into()) }
}

impl Case<'_> {
    fn number(&mut self, key: &str, unit: &str) -> Checked<f64> {
        let field = self.fields.remove(key).ok_or_else(|| format!("{key} [{unit}]"))?;
        let (origin, value) = match field {
            Value::Float(x) => (String::new(), x),
            Value::Integer(i) if i.unsigned_abs() <= 1 << 53 => (String::new(), i as f64),
            Value::String(name) => {
                let &(found, x) = self.signals.get(&name).ok_or_else(|| format!("{key} = {name} [{unit}]"))?;
                require(found == unit, &format!("{key} = {name} [{found} ≠ {unit}]"))?;
                (format!("{name}="), x)
            }
            _ => return Err(format!("{key} [{unit}]")),
        };
        require(value.is_finite(), key)?;
        self.used.push(format!("{key}={origin}{value} {unit}"));
        Ok(value)
    }

    fn pos(&mut self, key: &str, unit: &str) -> Checked<f64> {
        let x = self.number(key, unit)?;
        require(x > 0., &format!("{key} > 0"))?;
        Ok(x)
    }

    fn nonneg(&mut self, key: &str, unit: &str) -> Checked<f64> {
        let x = self.number(key, unit)?;
        require(x >= 0., &format!("{key} ≥ 0"))?;
        Ok(x)
    }

    /// A name that picks a row of a formula's table.
    fn word(&mut self, key: &str) -> Checked<String> {
        match self.fields.remove(key) {
            Some(Value::String(s)) if !s.trim().is_empty() && !s.contains(['\n', '\r']) => {
                self.used.push(format!("{key}={s}"));
                Ok(s)
            }
            _ => Err(key.into()),
        }
    }

    fn order(&mut self) -> Checked<u32> {
        let x = self.pos("modes", "1")?;
        require(x.fract() == 0. && x <= 32., "modes ∈ {1,…,32}")?;
        Ok(x as u32)
    }

    fn put(&mut self, key: impl Into<String>, unit: &'static str, value: f64, formula: &'static str) {
        self.results.push((key.into(), unit, value, formula));
    }

    fn calculate(&mut self, model: &str) -> Checked<()> {
        match model {
            "cantilever" => {
                // Prismatic stock, clamped-free at both bending and torsion.
                let l = self.pos("length_m", "m")?;
                let m = self.pos("mass_kg", "kg")?;
                let ei = self.pos("bending_nm2", "N m²")?;
                let gj = self.pos("torsion_nm2", "N m²")?;
                let polar = self.pos("polar_inertia_kgm2", "kg m²")?;
                let force = self.number("tip_force_n", "N")?;
                let torque = self.number("tip_torque_nm", "N m")?;
                let x = self.nonneg("station_m", "m")?;
                require(x <= l, "station_m ≤ length_m")?;
                let deflection = force * l.powi(3) / (3. * ei);
                let angle = torque * l / gj;
                self.put("tip_deflection", "m", deflection, "FL³/(3EI)");
                self.put("tip_twist", "rad", angle, "ML/GJ");
                self.put("strain_energy", "J", 0.5 * (force * deflection + torque * angle), "(Fδ+Mθ)/2");
                for n in 1..=self.order()? {
                    let beta = crate::beam::bending_root(n).ok_or("modes")?;
                    let k = (f64::from(n) - 0.5) * PI;
                    self.put(
                        format!("bend_{n}"),
                        "Hz",
                        beta * beta * (ei / (m * l.powi(3))).sqrt() / TAU,
                        "β²√(EI/(mL³))/(2π)",
                    );
                    self.put(
                        format!("bend_shape_{n}"),
                        "1",
                        crate::beam::bending_shape(n, x / l).ok_or("station_m")?,
                        "φ(x)/φ(L)",
                    );
                    self.put(format!("twist_{n}"), "Hz", k * (gj / (polar * l)).sqrt() / TAU, "(2n−1)√(GJ/(IₚL))/4");
                    self.put(format!("twist_shape_{n}"), "1", (k * x / l).sin() / k.sin(), "sin(kx/L)/sin(k)");
                }
            }
            "span" => {
                // Uniform simply supported span, axial extension held fixed
                // for each instantaneous frequency. No frequencies at slack.
                let l = self.pos("length_m", "m")?;
                let mu = self.pos("mass_kg_m", "kg/m")?;
                let ei = self.nonneg("bending_nm2", "N m²")?;
                let ea = self.pos("axial_n", "N")?;
                let t = self.nonneg("tension_n", "N")?;
                let dl = self.number("extension_m", "m")?;
                let c = self.nonneg("damping_n_s_m", "N s/m")?;
                let v = self.number("extension_rate_m_s", "m/s")?;
                let modes = self.order()?;
                require(l + dl > 0., "length_m + extension_m > 0")?;
                let tension = (t + ea * dl / l + c * v).max(0.);
                self.put("tension", "N", tension, "max(0,T₀+EAΔL/L+cΔv)");
                self.put("damping_loss", "W", if tension > 0. { c * v * v } else { 0. }, "taut: cΔv²");
                if tension > 0. {
                    for n in 1..=modes {
                        let k = PI * f64::from(n) / (l + dl);
                        self.put(
                            format!("span_{n}"),
                            "Hz",
                            k * ((tension + ei * k * k) / mu).sqrt() / TAU,
                            "k√((T+EIk²)/μ)/(2π)",
                        );
                    }
                }
            }
            "rotor" => {
                // Rigid spin about local z. dH/dt = Ω × H.
                let inertia = self.pos("polar_inertia_kgm2", "kg m²")?;
                let speed = self.number("spin_rad_s", "rad/s")?;
                let h = inertia * speed;
                let x = self.number("precession_x_rad_s", "rad/s")?;
                let y = self.number("precession_y_rad_s", "rad/s")?;
                let arm = self.pos("bearing_spacing_m", "m")?;
                self.put("momentum", "N m s", h, "Iω");
                self.put("moment_x", "N m", h * y, "HΩy");
                self.put("moment_y", "N m", -h * x, "−HΩx");
                self.put("bearing_force", "N", h.abs() * x.hypot(y) / arm, "|Ω×H|/L");
            }
            "friction" => {
                // A force-controlled stop holds the actual applied load at
                // rest until the static limit. No arbitrary speed deadband.
                let normal = self.nonneg("normal_n", "N")?;
                let mu0 = self.nonneg("static_coefficient", "1")?;
                let mu = self.nonneg("sliding_coefficient", "1")?;
                require(mu0 >= mu, "static_coefficient ≥ sliding_coefficient")?;
                let v0 = self.pos("stribeck_m_s", "m/s")?;
                let v = self.number("speed_m_s", "m/s")?;
                let drive = self.number("applied_n", "N")?;
                let c = self.nonneg("viscous_n_s_m", "N s/m")?;
                let limit = mu0 * normal;
                let level = normal * (mu + (mu0 - mu) * (-(v / v0).powi(2)).exp());
                let force = if v == 0. { -drive.clamp(-limit, limit) } else { -level * v.signum() - c * v };
                self.put("breakaway_reserve", "N", limit - drive.abs(), "μsN−|F|");
                self.put("reaction", "N", force, "stick: −clip(F,±μsN), slip: −sgn(v)g(v)−cv");
                self.put("net", "N", drive + force, "F+R");
                self.put("loss", "W", -force * v, "−Rv");
            }
            "mesh" => {
                // Output-referred stiffness modulation. The mesh phase is
                // independent of elastic twist. Work at the phase port is
                // essential when stiffness varies under load.
                let stiffness = self.pos("stiffness_nm_rad", "N m/rad")?;
                let ripple = self.nonneg("ripple", "1")?;
                require(ripple < 1., "ripple < 1")?;
                let phase = self.number("mesh_phase_rad", "rad")?;
                let rate = self.number("mesh_rate_rad_s", "rad/s")?;
                let gap = 0.5 * self.nonneg("backlash_rad", "rad")?;
                let twist = self.number("twist_rad", "rad")?;
                let amplitude = self.nonneg("cycle_amplitude_rad", "rad")?;
                let k = self.pos("slider_stiffness_nm_rad", "N m/rad")?;
                let yield_torque = self.nonneg("slider_limit_nm", "N m")?;
                let x = twist - twist.clamp(-gap, gap);
                let km = stiffness * (1. + ripple * phase.cos());
                self.put("flank_stiffness", "N m/rad", km, "K(1+ε cos φ)");
                self.put("elastic_torque", "N m", km * x, "K(φ)·sgn(θ)·max(0,|θ|−b/2)");
                self.put("stored", "J", 0.5 * km * x * x, "K(φ)x²/2");
                self.put(
                    "modulation_power",
                    "W",
                    -0.5 * stiffness * ripple * phase.sin() * rate * x * x,
                    "(dK/dt)x²/2",
                );
                // Jenkins spring-slider, symmetric steady loop in contact
                // twist. The dissipation is the area of its parallelogram.
                let a = (amplitude - gap).max(0.);
                self.put("slider_peak", "N m", (k * a).min(yield_torque), "min(ka,T)");
                self.put(
                    "hysteresis_per_cycle",
                    "J",
                    4. * yield_torque * (a - yield_torque / k).max(0.),
                    "4T max(0,a−T/k)",
                );
            }
            "bearing" => {
                let w = self.number("speed_rad_s", "rad/s")?.abs();
                let w0 = self.pos("reference_rad_s", "rad/s")?;
                let visc = self.pos("viscosity_pa_s", "Pa s")?;
                let visc0 = self.pos("reference_pa_s", "Pa s")?;
                let m0 = self.nonneg("reference_drag_nm", "N m")?;
                let force = self.nonneg("radial_n", "N")?;
                let mu = self.nonneg("rolling_coefficient", "1")?;
                let r = self.pos("radius_m", "m")?;
                let seal = self.nonneg("seal_nm", "N m")?;
                let drag = m0 * (w / w0 * visc / visc0).powf(2. / 3.);
                self.put("rolling", "W", mu * r * force * w, "μFr|ω|");
                self.put("seal", "W", seal * w, "Mseal|ω|");
                self.put("drag", "W", drag * w, "M₀(η|ω|/(η₀ω₀))^(2/3)|ω|");
                self.put("total", "W", (drag + mu * r * force + seal) * w, "(Mdrag+Mroll+Mseal)|ω|");
            }
            "ball_bearing" => {
                // The SKF model with grease, two contact seals at most. The loads act on this one bearing.
                use crate::part_friction::{Bearing, Series, seal_moment};
                let series = self.word("series")?;
                let bearing = Bearing {
                    series: Series::from_name(&series).ok_or_else(|| format!("series = {series}"))?,
                    bore: self.pos("bore_m", "m")?,
                    outside: self.pos("outside_m", "m")?,
                    static_rating: self.pos("static_rating_n", "N")?,
                    radial: self.nonneg("radial_n", "N")?,
                    axial: self.nonneg("axial_n", "N")?,
                    speed: self.number("speed_rad_s", "rad/s")?,
                    viscosity: self.pos("viscosity_m2_s", "m²/s")?,
                    film_coefficient: self.nonneg("film_coefficient", "1")?,
                };
                require(bearing.outside > bearing.bore, "outside_m > bore_m")?;
                let seals = match self.word("seals")?.as_str() {
                    "none" => 0.,
                    kind => {
                        require(matches!(bearing.series, Series::DeepGroove(_)), &format!("seals = {kind}"))?;
                        let counterface = self.pos("seal_diameter_m", "m")?;
                        seal_moment(kind, bearing.outside, counterface).ok_or_else(|| format!("seals = {kind}"))?
                    }
                };
                let [rolling, sliding] = bearing.moments();
                let total = rolling + sliding + seals;
                self.put("rolling", "N m", rolling, "φish φrs Grr(νn)^0.6");
                self.put("sliding", "N m", sliding, "Gsl(φbl μbl+(1−φbl)μEHL)");
                self.put("seals", "N m", seals, "KS1 ds^β+KS2");
                self.put("total", "N m", total, "Mrr+Msl+Mseal");
                self.put("loss", "W", total * bearing.speed.abs(), "M|ω|");
            }
            "guide" => {
                let normal = self.nonneg("normal_n", "N")?;
                let mu = self.nonneg("rolling_coefficient", "1")?;
                let blocks = self.pos("carriages", "1")?;
                require(blocks.fract() == 0., "carriages ∈ {1,2,…}")?;
                let seal = self.nonneg("seal_drag_n", "N")?;
                self.put("rolling", "N", mu * normal, "μW");
                self.put("seals", "N", blocks * seal, "nS");
                self.put("total", "N", mu * normal + blocks * seal, "μW+nS");
            }
            "tooth_mesh" => {
                // The load-dependent tooth loss alone. Bearings, seals and churning are not in it.
                use crate::part_friction::{GearMesh, Mate};
                let mate = match self.word("mate")?.as_str() {
                    "rack" => Mate::Rack { addendum: self.pos("rack_addendum_m", "m")? },
                    "wheel" => Mate::Wheel {
                        teeth: self.pos("wheel_teeth", "1")?,
                        tip_radius: self.pos("wheel_tip_radius_m", "m")?,
                        centre_distance: self.pos("centre_distance_m", "m")?,
                    },
                    other => return Err(format!("mate = {other}")),
                };
                let mesh = GearMesh {
                    teeth: self.pos("teeth", "1")?,
                    module: self.pos("module_m", "m")?,
                    pressure_angle: self.pos("pressure_angle_rad", "rad")?,
                    helix: self.number("helix_angle_rad", "rad")?,
                    tip_radius: self.pos("tip_radius_m", "m")?,
                    mate,
                    face_width: self.pos("face_width_m", "m")?,
                    force: self.pos("force_n", "N")?,
                    speed: self.pos("speed_m_s", "m/s")?,
                    viscosity: self.pos("viscosity_pa_s", "Pa s")?,
                    roughness: self.pos("roughness_m", "m")?,
                    lubricant: self.pos("lubricant_factor", "1")?,
                };
                let loss = mesh.losses().ok_or("εα+εβ ≥ 1")?;
                self.put("contact_ratio", "1", loss.contact_ratio, "ε₁+ε₂");
                self.put("loss_factor", "1", loss.loss_factor, "π(1+z₁/z₂)/(z₁cosβb)(1−εα+ε₁²+ε₂²)");
                self.put("coefficient", "1", loss.coefficient, "0.048(w/(vΣρ))^0.2 η^−0.05 Ra^0.25 XL");
                self.put("efficiency", "1", loss.efficiency, "1−μHV");
                self.put("loss", "W", (1. - loss.efficiency) * mesh.force * mesh.speed, "(1−η)Fv");
            }
            "wear" => {
                let normal = self.nonneg("normal_n", "N")?;
                let travel = self.nonneg("travel_m", "m")?;
                let hardness = self.pos("hardness_pa", "Pa")?;
                let area = self.pos("area_m2", "m²")?;
                let wear = self.nonneg("wear_coefficient", "1")?;
                let count = self.nonneg("cycles", "1")?;
                let range = self.nonneg("stress_range_pa", "Pa")?;
                let ref_range = self.pos("reference_range_pa", "Pa")?;
                let ref_cycles = self.pos("reference_cycles", "1")?;
                let slope = self.pos("slope", "1")?;
                let volume = wear * normal * travel * count / hardness;
                self.put("volume", "m³", volume, "kFs n/H");
                self.put("mean_depth", "m", volume / area, "V/A");
                self.put("damage", "1", count / ref_cycles * (range / ref_range).powf(slope), "(n/N₀)(Δσ/Δσ₀)^m");
            }
            "thermal_pair" => {
                // Exact solution of an insulated two-body transient. Heat
                // capacities and conductance are constant over the interval.
                let ca = self.pos("capacity_a_j_k", "J/K")?;
                let cb = self.pos("capacity_b_j_k", "J/K")?;
                let g = self.nonneg("conductance_w_k", "W/K")?;
                let t = self.nonneg("time_s", "s")?;
                let a = self.pos("temperature_a_k", "K")?;
                let b = self.pos("temperature_b_k", "K")?;
                let reference = self.pos("reference_k", "K")?;
                let modulus = self.pos("modulus_pa", "Pa")?;
                let slope = self.number("modulus_slope_pa_k", "Pa/K")?;
                let expansion = self.number("expansion_1_k", "1/K")?;
                let length = self.pos("length_m", "m")?;
                let c = 1. / (1. / ca + 1. / cb);
                let heat = -(a - b) * c * (-g * t / c).exp_m1();
                let (ta, tb) = (a - heat / ca, b + heat / cb);
                let e = modulus + slope * (ta - reference);
                let dl = length * expansion * (ta - reference);
                require(e > 0. && length + dl > 0., "E(T) > 0, L(T) > 0")?;
                self.put("transfer", "J", heat, "Ceq(Ta−Tb)(1−exp(−Gt/Ceq))");
                self.put("temperature_a", "K", ta, "Ta−Q/Ca");
                self.put("temperature_b", "K", tb, "Tb+Q/Cb");
                self.put("modulus_a", "Pa", e, "E₀+E′(Ta−T₀)");
                self.put("expansion_a", "m", dl, "αL(Ta−T₀)");
            }
            "electric" => {
                let current = self.nonneg("rms_current_a", "A")?;
                let resistance = self.pos("equivalent_resistance_ohm", "Ω")?;
                let rise = self.number("temperature_change_k", "K")?;
                let alpha = self.number("temperature_coefficient_1_k", "1/K")?;
                let f = self.nonneg("electrical_hz", "Hz")?;
                let a = self.nonneg("hysteresis_w_hz", "W/Hz")?;
                let b = self.nonneg("eddy_w_hz2", "W/Hz²")?;
                let ron = self.nonneg("equivalent_on_ohm", "Ω")?;
                let energy = self.nonneg("switch_energy_j", "J")?;
                let rate = self.nonneg("events_s", "1/s")?;
                require(1. + alpha * rise > 0., "R(T) > 0")?;
                let copper = current * current * resistance * (1. + alpha * rise);
                let on = current * current * ron;
                self.put("copper", "W", copper, "I²R₀(1+αΔT)");
                self.put("hysteresis", "W", a * f, "a f");
                self.put("eddy", "W", b * f * f, "b f²");
                self.put("conduction", "W", on, "I²Ron");
                self.put("switching", "W", energy * rate, "E·events/s");
                self.put("total", "W", copper + a * f + b * f * f + on + energy * rate, "ΣP");
            }
            "gas" => {
                let p = self.pos("pressure_abs_pa", "Pa")?;
                let v = self.pos("volume_m3", "m³")?;
                let area = self.pos("area_m2", "m²")?;
                let travel = self.number("compression_m", "m")?;
                let n = self.pos("exponent", "1")?;
                let back = self.pos("back_pressure_abs_pa", "Pa")?;
                let end = v - travel * area;
                require(end > 0., "V−Ax > 0")?;
                let log = -(-travel * area / v).ln_1p();
                let pressure = p * (n * log).exp();
                let work = if n == 1. { p * v * log } else { p * v * ((n - 1.) * log).exp_m1() / (n - 1.) };
                self.put("pressure", "Pa", pressure, "p₀(V₀/V)^n");
                self.put("force", "N", (pressure - back) * area, "A(p−pb)");
                self.put("compression_work", "J", work, "∫−p dV");
                self.put("tangent", "N/m", n * pressure * area * area / end, "npA²/V");
            }
            "oil" => {
                let p = self.pos("pressure_abs_pa", "Pa")?;
                let back = self.pos("back_pressure_abs_pa", "Pa")?;
                let vapour = self.nonneg("vapour_abs_pa", "Pa")?;
                require(p > vapour && back > vapour, "min(p,pb) > pv")?;
                let v = self.pos("volume_m3", "m³")?;
                let bulk = self.pos("bulk_pa", "Pa")?;
                let air = self.nonneg("gas_fraction", "1")?;
                require(air < 1., "gas_fraction < 1")?;
                let n = self.pos("exponent", "1")?;
                let a = self.pos("area_m2", "m²")?;
                let q = self.number("inflow_m3_s", "m³/s")?;
                let speed = self.number("speed_m_s", "m/s")?;
                let leak = self.nonneg("leak_m3_s_pa", "m³/(s Pa)")?;
                let modulus = 1. / ((1. - air) / bulk + air / (n * p));
                self.put("bulk", "Pa", modulus, "1/((1−α)/K+α/(np))");
                self.put(
                    "pressure_rate",
                    "Pa/s",
                    modulus / v * (q - a * speed - leak * (p - back)),
                    "Keff(Q−Av−CΔp)/V",
                );
                self.put("leak_loss", "W", leak * (p - back).powi(2), "CΔp²");
                self.put("tangent", "N/m", modulus * a * a / v, "Keff A²/V");
            }
            "grip" => {
                // Step in tangential demand from a change of payload. At
                // t=0 the workpiece and jaws have no relative velocity.
                let mass = self.pos("mass_kg", "kg")?;
                let accel = self.number("relative_acceleration_m_s2", "m/s²")?;
                let external = self.number("external_n", "N")?;
                let normal = self.nonneg("total_normal_n", "N")?;
                let start = self.nonneg("static_coefficient", "1")?;
                let slide = self.nonneg("sliding_coefficient", "1")?;
                require(slide <= start, "static_coefficient ≥ sliding_coefficient")?;
                let t = self.nonneg("duration_s", "s")?;
                let clearance = self.pos("engagement_m", "m")?;
                let demand = mass * accel + external;
                let reserve = start * normal - demand.abs();
                let rate = if reserve < 0. { (demand - demand.signum() * slide * normal) / mass } else { 0. };
                let distance = 0.5 * rate * t * t;
                self.put("reserve", "N", reserve, "μsN−|ma+F|");
                self.put("slip", "m", distance.clamp(-clearance, clearance), "clip(aᵣt²/2,±L)");
                self.put("engagement_reserve", "m", clearance - distance.abs(), "L−|aᵣ|t²/2");
                if rate != 0. {
                    self.put("time_to_release", "s", (2. * clearance / rate.abs()).sqrt(), "√(2L/|aᵣ|)");
                }
            }
            "stop" => {
                // Approach to a rigid plane with constant relative
                // acceleration, then an unforced unilateral Kelvin-Voigt
                // contact through the first unloading force zero.
                let gap = self.nonneg("gap_m", "m")?;
                let v = self.nonneg("closing_m_s", "m/s")?;
                let a = self.number("approach_m_s2", "m/s²")?;
                let stroke = self.pos("stroke_m", "m")?;
                let mass = self.pos("effective_mass_kg", "kg")?;
                let k = self.pos("stiffness_n_m", "N/m")?;
                let c = self.nonneg("damping_n_s_m", "N s/m")?;
                let square = v * v + 2. * a * gap;
                require(square > 0., "v²+2as > 0")?;
                let impact = square.sqrt();
                self.put("time_to_contact", "s", 2. * gap / (v + impact), "2s/(v+√(v²+2as))");
                self.put("impact_energy", "J", 0.5 * mass * square, "mvᵢ²/2");
                let w = (k / mass).sqrt();
                let z = c / (2. * mass * w);
                let peak = if z == 1. {
                    1. / w
                } else if z < 1. {
                    z.acos() / (w * (1. - z * z).sqrt())
                } else {
                    z.acosh() / (w * (z * z - 1.).sqrt())
                };
                let ratio = (-w * z * peak).exp();
                let compression = impact * ratio / w;
                self.put("time_to_peak", "s", peak, "first zero of dx/dt");
                self.put("required_stroke", "m", compression, "vᵢ exp(−ζωtₚ)/ω");
                self.put("stroke_reserve", "m", stroke - compression, "smax−xmax");
                if compression <= stroke {
                    // For x=(v/wd) exp(-ζwt) sin(wd t), kx+c dx/dt
                    // first vanishes at twice the time to peak compression.
                    self.put("contact_time", "s", 2. * peak, "2tₚ");
                    self.put("rebound_speed", "m/s", impact * ratio * ratio, "vᵢ exp(−2ζωtₚ)");
                    self.put("impulse", "N s", mass * impact * (1. + ratio * ratio), "m(vᵢ+vᵣ)");
                    self.put("lost_energy", "J", 0.5 * mass * square * (1. - ratio.powi(4)), "m(vᵢ²−vᵣ²)/2");
                }
            }
            "fit" => {
                let bore = self.pos("bore_m", "m")?;
                let shaft = self.pos("shaft_m", "m")?;
                let bore_tol = self.nonneg("bore_tolerance_m", "m")?;
                let shaft_tol = self.nonneg("shaft_tolerance_m", "m")?;
                let eccentricity = self.nonneg("eccentricity_m", "m")?;
                let angle = self.nonneg("tilt_rad", "rad")?;
                let length = self.nonneg("length_m", "m")?;
                require(angle < PI / 2. && bore > bore_tol && shaft > shaft_tol, "θ < π/2, D > ΔD, d > Δd")?;
                let axis = length * angle.tan() + eccentricity;
                self.put(
                    "radial_min",
                    "m",
                    0.5 * (bore - bore_tol - (shaft + shaft_tol) / angle.cos()) - axis,
                    "(Dmin−dmax/cosθ)/2−e−L tanθ",
                );
                self.put("radial_max_aligned", "m", 0.5 * (bore + bore_tol - shaft + shaft_tol), "(Dmax−dmin)/2");
            }
            _ => return Err(format!("model = {model}")),
        }
        Ok(())
    }
}

/// A whole study is checked before any row is returned. Unused keys and
/// unavailable cycle quantities are errors rather than implicit zeros.
pub fn calculate(text: &str, signals: &Signals) -> Checked<Vec<ResultRow>> {
    let mut document = toml::from_str::<Table>(text).map_err(|e| e.to_string())?;
    let Some(Value::Array(cases)) = document.remove("case") else { return Err("[[case]]".into()) };
    require(!cases.is_empty() && document.is_empty(), "[[case]]")?;
    let mut rows = Vec::new();
    let mut ids = BTreeSet::new();
    for (i, case) in cases.into_iter().enumerate() {
        let Value::Table(mut fields) = case else { return Err(format!("case[{i}]")) };
        let mut word = |key: &str| match fields.remove(key) {
            Some(Value::String(s)) if !s.trim().is_empty() && !s.contains(['\n', '\r']) => Ok(s),
            _ => Err(format!("case[{i}].{key}")),
        };
        let (id, model, source) = (word("id")?, word("model")?, word("source")?);
        require(ids.insert(id.clone()), &format!("id = {id}"))?;
        let mut case = Case { fields, signals, used: vec![], results: vec![] };
        case.calculate(&model).map_err(|e| format!("{id}: {e}"))?;
        if let Some(key) = case.fields.keys().next() {
            return Err(format!("{id}: {key} ?"));
        }
        let inputs = case.used.join(" | ");
        for (quantity, unit, value, formula) in case.results {
            require(value.is_finite(), &format!("{id}: {quantity}"))?;
            rows.push(ResultRow {
                id: id.clone(),
                model: model.clone(),
                source: source.clone(),
                inputs: inputs.clone(),
                quantity,
                unit,
                value,
                formula,
            });
        }
    }
    Ok(rows)
}

#[cfg(test)]
mod tests;
