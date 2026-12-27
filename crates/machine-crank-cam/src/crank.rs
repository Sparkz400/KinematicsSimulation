//! A slider-crank: a crank of radius r turned by the motor through its gearbox, a connecting rod of length l, a slider
//! on a straight guide through the crank's centre, as in mechanical and servo presses, pushers and pick-and-place by
//! crank. The joint is the crank angle theta (rad), 0 where the slider is furthest out (the outer dead centre, a press's
//! bottom dead centre). The slider's distance from the crank's centre:
//!
//!   x(theta) = r cos(theta) + sqrt(l^2 - r^2 sin^2(theta)),
//!   x' = -r sin(theta) - r^2 sin(theta) cos(theta) / w,    w = sqrt(l^2 - r^2 sin^2(theta)),
//!   x'' = -r cos(theta) - r^2 cos(2 theta) / w - r^4 sin^2(theta) cos^2(theta) / w^3.
//!
//! The rod's mass is split into a share at the crank pin (`rod.crank_end_share`) and the rest at the slider. The load's
//! inertia at the crank depends on the angle: J(theta) = J_crank + m_pin r^2 + m_x x'^2, m_x slider, die (payload) and the
//! rod's slider end; its speed term is m_x x' x'' theta'^2 (dJ/dtheta theta'^2 / 2). Gravity, the guide inclined by
//! `slider.incline_deg` (from the crank towards the slider, -90 for a ram below the crank): V = g (m_x x sin(beta) +
//! m_pin r sin(theta + beta)).
//!
//! The process force (effects.process_force) is a table over the slider's distance from the outer dead centre
//! (`process.distance_m`, `process.force_n`): it pushes back on the slider while it moves outwards, as forming does, and
//! not on the way back (springback and stripping left out). At the crank it is the torque -F x'(theta).
//!
//! Signals: the slider's position, speed and acceleration, the process force, the rod force, the guide's load across
//! (the rod's side push and the weight across), the crank bearing's load and the inertia J(theta) at the crank; the
//! rod force, the guide's and the bearing's load are judged against `ratings.rod_max_force_n`,
//! `ratings.slider_guide_max_load_n` and `ratings.crank_bearing_max_load_n`.

use crate::pin::{self, Pin, gap};
use crate::{Table, axis, forwards, gravity, machine, master, payload};
use sim_components::cam::Cam;
use sim_components::chain::Mechanism;
use sim_components::joint::RotaryJoint;
use sim_core::{CamMaster, Config, ConfigError, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo};
use std::f64::consts::TAU;

pub struct SliderCrank {
    pub r: f64,
    pub l: f64,
    /// The crank's own inertia about its axis, kg m^2.
    pub j_crank: f64,
    /// The slider and the rod's slider end, the die on it (payload) apart.
    pub m_slider: f64,
    pub payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    pub payload_share: f64,
    /// The rod's crank end, at the crank pin.
    pub m_pin: f64,
    pub g: f64,
    /// The guide's incline from the crank towards the slider, rad.
    pub beta: f64,
    pub(crate) process: Option<Table>,
    /// The process force fades in from rest to this slider speed, m/s.
    pub smoothing: f64,
    pub cam: Option<(Cam, CamMaster)>,
    /// `rod/bearing_worn`, where the config asks for it.
    pin: Option<Pin>,
    limits: [f64; 3],
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let joint = RotaryJoint::from_config(cfg)?;
    let crank = SliderCrank::from_config(cfg)?;
    let theta = axis(cfg, "crank", "axis-crank", "rad", joint.range)?;
    machine(cfg, crank, (joint, None, "rad"), theta, true)
}

impl SliderCrank {
    pub fn from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let (r, l) = (cfg.positive("crank.radius_m")?, cfg.positive("rod.length_m")?);
        if l <= r {
            return Err(ConfigError::Invalid("rod.length_m".into()));
        }
        let share = cfg.non_negative("rod.crank_end_share")?;
        if share > 1.0 {
            return Err(ConfigError::Invalid("rod.crank_end_share".into()));
        }
        let rod = cfg.non_negative("rod.mass_kg")?;
        let incline = cfg.f64("slider.incline_deg")?;
        if !(-90.0..=90.0).contains(&incline) {
            return Err(ConfigError::Invalid("slider.incline_deg".into()));
        }
        let cam = crank_cam(cfg)?;
        let master = master(cfg, cam.period * cfg.positive("crank.strokes_per_min")? / 60.0, cam.period)?;
        Ok(SliderCrank {
            r,
            l,
            j_crank: cfg.positive("crank.inertia_kgm2")?,
            m_slider: cfg.positive("slider.mass_kg")? + (1.0 - share) * rod,
            payload: payload(cfg)?,
            payload_share: 1.0,
            m_pin: share * rod,
            g: gravity(cfg)?,
            beta: incline.to_radians(),
            process: if cfg.bool("effects.process_force")? {
                Some(Table::from_config(cfg, "process.distance_m", "process.force_n")?)
            } else {
                None
            },
            smoothing: cfg.positive("process.smoothing_m_s")?,
            limits: ["rod_max_force_n", "slider_guide_max_load_n", "crank_bearing_max_load_n"]
                .map(|k| cfg.f64(&format!("ratings.{k}")).unwrap_or(f64::INFINITY)),
            cam: master.map(|m| (cam, m)),
            pin: Pin::from_config(cfg, "bearing_worn")?,
        })
    }
}

/// The crank's cam: one linear segment over a turn (constant speed, `crank.motion = "constant"`), or `[cam]`'s.
fn crank_cam(cfg: &Config) -> Result<Cam, ConfigError> {
    match cfg.get("crank.motion")?.as_str() {
        Some("constant") => Ok(Cam::from_segments(&[sim_components::cam::Segment {
            master: TAU,
            slave: TAU,
            law: sim_components::cam::Law::Linear,
        }])
        .expect("one turn at constant speed")),
        Some("cam") => Cam::from_config(cfg, "cam"),
        _ => Err(ConfigError::Invalid("crank.motion".into())),
    }
}

/// x, x' and x'' of a slider-crank of crank r and rod l at the crank angle theta (the module's formulas): also the toggle
/// press's two links in line, the upper one the crank.
pub fn slider_motion(r: f64, l: f64, theta: f64) -> [f64; 3] {
    let (s, c) = theta.sin_cos();
    let w = (l * l - r * r * s * s).sqrt();
    [
        r * c + w,
        -r * s - r * r * s * c / w,
        -r * c - r * r * (c * c - s * s) / w - r.powi(4) * s * s * c * c / w.powi(3),
    ]
}

impl SliderCrank {
    /// x, x' and x'' at the crank angle theta (the module's formulas).
    pub fn slider(&self, theta: f64) -> [f64; 3] {
        slider_motion(self.r, self.l, theta)
    }

    fn m_x(&self) -> f64 {
        self.m_slider + self.payload_share * self.payload
    }

    /// J(theta): what the crank feels of crank, pin and slider.
    pub fn inertia(&self, theta: f64) -> f64 {
        let x1 = self.slider(theta)[1];
        self.j_crank + self.m_pin * self.r * self.r + self.m_x() * x1 * x1
    }

    /// The process force on the slider at the angle and speed, N, pushing it back towards the crank.
    pub fn process_force(&self, theta: f64, speed: f64) -> f64 {
        if self.process.is_none() {
            return 0.0;
        }
        let [x, x1, _] = self.slider(theta);
        self.process_at(x, x1 * speed)
    }
    /// The same with the slider at x and its speed.
    fn process_at(&self, x: f64, speed: f64) -> f64 {
        self.process.as_ref().map_or(0.0, |table| table.at(self.r + self.l - x) * forwards(speed, self.smoothing))
    }

    /// The pin, once it is worn.
    fn worn(&self) -> Option<&Pin> {
        self.pin.as_ref().filter(|p| p.free)
    }

    /// The rod's force (tension positive), the guide's load across and the crank bearing's load, N, at the crank's
    /// angle, speed and acceleration. Slider along x: -T cos(phi) + F_x = m_x x'', F_x the process force and the weight
    /// along; across: N + T sin(phi) - m_x g cos(beta) = 0, sin(phi) = r sin(theta) / l. The bearing holds the pin's
    /// mass on its circle against gravity and the rod's pull T (x - r cos, -r sin) / l.
    pub fn loads(&self, theta: f64, speed: f64, acc: f64) -> [f64; 3] {
        let [_, x1, x2] = self.slider(theta);
        let slider_acc = x2 * speed * speed + x1 * acc;
        let along = -self.process_force(theta, speed) - self.m_x() * self.g * self.beta.sin();
        self.loads_under(along - self.m_x() * slider_acc, theta, speed, acc)
    }
    /// The same from the joints, with what a worn pin gives the slider.
    fn loads_now(&self, q: &[f64], qd: &[f64], qdd: &[f64]) -> [f64; 3] {
        let ([g, gd, _], [theta, speed, acc]) = (gap(q, qd, &[]), [q[0], qd[0], qdd[0]]);
        match self.worn() {
            Some(pin) => self.loads_under(pin.hold(self.m_x(), g, gd)[0], theta, speed, acc),
            None => self.loads(theta, speed, acc),
        }
    }
    /// The same with the rod's pull on the slider along the guide, T cos(phi).
    fn loads_under(&self, pull: f64, theta: f64, speed: f64, acc: f64) -> [f64; 3] {
        let (r, l, m) = (self.r, self.l, self.m_x());
        let x = self.slider(theta)[0];
        let (s, c) = theta.sin_cos();
        let (sb, cb) = self.beta.sin_cos();
        let w = x - r * c;
        let tension = pull * l / w;
        let guide = (m * self.g * cb - tension * r * s / l).abs();
        let pin_acc = [r * (-acc * s - speed * speed * c), r * (acc * c - speed * speed * s)];
        let rod = [tension * w / l, -tension * r * s / l];
        let gravity = [-self.g * sb, -self.g * cb];
        let bearing: Vec<f64> = (0..2).map(|k| self.m_pin * (pin_acc[k] - gravity[k]) - rod[k]).collect();
        [tension, guide, bearing[0].hypot(bearing[1])]
    }
}

impl Mechanism for SliderCrank {
    /// In the scene's frame (x, z in the crank's plane, z up): the crank turning about -y, the rod's crank end at the
    /// pin, the slider with the rod's other end and the die on the guide, the rotor about the crank's axis; the process
    /// force pushing the slider back along the guide.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<sim_core::FrameMomentum> {
        use sim_components::base::{add_point, add_spin};
        let (sb, cb) = self.beta.sin_cos();
        let at = |a: f64, b: f64| [a * cb - b * sb, 0.0, a * sb + b * cb];
        let ((s, c), [x, x1, _], w) = (q[0].sin_cos(), self.slider(q[0]), qd[0]);
        let [g, gd, _] = gap(q, qd, &[]);
        let (x, v) = (x + g, x1 * w + gd);
        let process = self.process_at(x, v);
        let mut f = sim_core::FrameMomentum {
            gravity: [0.0, 0.0, -self.g],
            external: at(-process, 0.0),
            external_at: at(x, 0.0),
            ..Default::default()
        };
        add_point(&mut f, self.m_pin, at(self.r * c, self.r * s), at(-self.r * s * w, self.r * c * w));
        add_point(&mut f, self.m_x(), at(x, 0.0), at(v, 0.0));
        add_spin(&mut f, [0.0, -1.0, 0.0], self.j_crank, w);
        f.angular[1] -= rotor_spin[0];
        Some(f)
    }
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let [x, x1, x2] = self.slider(q[0]);
        mass[0] = self.inertia(q[0]);
        bias[0] = self.m_x() * x1 * x2 * qd[0] * qd[0]
            + self.g * (self.m_x() * x1 * self.beta.sin() + self.m_pin * self.r * (q[0] + self.beta).cos());
        if self.pin.is_some() {
            let ([g, gd, _], m) = (gap(q, qd, &[]), self.m_x());
            let own = self.worn().map(|pin| {
                let process = self.process_at(x + g, x1 * qd[0] + gd);
                [m * self.g * self.beta.sin() + process, process, pin.hold(m, g, gd)[0]]
            });
            pin::on_its_own(mass, bias, [m, x1, x2], qd[0], own);
        }
    }
    fn potential(&self, q: &[f64]) -> f64 {
        let place = self.slider(q[0])[0] + q.get(1).copied().unwrap_or(0.0);
        let pin = self.worn().map_or(0.0, |p| p.hold(self.m_x(), q[1], 0.0)[1]);
        self.g * (self.m_x() * place * self.beta.sin() + self.m_pin * self.r * (q[0] + self.beta).sin()) + pin
    }
    crate::pin::pin_joint!("rod", "bearing_worn", "group-rod");
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    /// The speed term of J(theta) needs the feedforward's speed terms.
    fn tool_is_joints(&self) -> bool {
        false
    }
    fn has_process(&self) -> bool {
        self.process.is_some()
    }
    fn process_torque(&self, q: &[f64], qd: &[f64], out: &mut [f64]) {
        // (With a worn pin it acts on the slider's own joint, in `dynamics`.)
        if self.worn().is_none() {
            out[0] -= self.process_force(q[0], qd[0]) * self.slider(q[0])[1];
        }
    }
    fn process_power(&self, q: &[f64], qd: &[f64]) -> Option<f64> {
        let [x, x1, _] = self.slider(q[0]);
        let ([g, gd, _], v) = (gap(q, qd, &[]), x1 * qd[0]);
        self.worn().map(|_| -self.process_at(x + g, v + gd) * (v + gd))
    }
    fn cam(&self) -> Option<CamMaster> {
        self.cam.as_ref().map(|(_, m)| *m)
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        if let Some((cam, _)) = &self.cam {
            out[0] = cam.at(master);
        }
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        let cam = self.cam.as_ref()?.0.clone();
        Some(std::sync::Arc::new(move |master, out: &mut [[f64; 4]]| out[0] = cam.at(master)))
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        [
            ("slider.position", "group-slider", "quantity-position", "m"),
            ("slider.speed", "group-slider", "quantity-speed", "m/s"),
            ("slider.acceleration", "group-slider", "quantity-acceleration", "m/s²"),
            ("slider.process_force", "group-process", "quantity-process-force", "N"),
            ("rod.force", "group-rod", "quantity-rod-force", "N"),
            ("slider.guide_load", "group-slider", "quantity-guide-load", "N"),
            ("crank.bearing_load", "group-crank", "quantity-bearing-load", "N"),
            ("crank.inertia", "group-crank", "quantity-reflected-inertia", "kg m²"),
        ]
        .into_iter()
        .map(|(id, owner, quantity, unit)| SignalInfo::new(id, owner, quantity, unit))
        .collect()
    }
    fn signals(&self, q: &[f64], qd: &[f64], qdd: &[f64], _force: &[f64], out: &mut Vec<f64>) {
        let [mut x, x1, x2] = self.slider(q[0]);
        let [mut v, mut a] = [x1 * qd[0], x2 * qd[0] * qd[0] + x1 * qdd[0]];
        if self.worn().is_some() {
            let [g, gd, gdd] = gap(q, qd, qdd);
            (x, v, a) = (x + g, v + gd, a + gdd);
        }
        let [rod, guide, bearing] = self.loads_now(q, qd, qdd);
        out.extend([x, v, a, self.process_at(x, v), rod, guide, bearing, self.inertia(q[0])]);
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        [
            ("rod-force", "rod.force", "ratings.rod_max_force_n"),
            ("slider-guide-load", "slider.guide_load", "ratings.slider_guide_max_load_n"),
            ("crank-bearing-load", "crank.bearing_load", "ratings.crank_bearing_max_load_n"),
        ]
        .into_iter()
        .zip(self.limits)
        .filter(|(_, limit)| limit.is_finite())
        .map(|((check, signal, key), limit)| RatingCheck {
            check,
            signal: signal.into(),
            motor: None,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(&[key]),
        })
        .collect()
    }

    /// The frame with the motor, the crank, the rod, the slider in its guide and what it carries.
    fn own_bodies(&self) -> Option<sim_core::OwnBodies> {
        let joints = vec![(0, 1), (1, 2), (2, 3), (3, 0), (3, 4)];
        Some((joints, |part, _| match part.id {
            "frame" | "guide" | "motor" | "gearbox" => Some(0),
            "crank" | "crank-arm" | "crank-shaft" => Some(1),
            "rod" => Some(2),
            "slider" => Some(3),
            "payload" => Some(4),
            _ => None,
        }))
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["slider", "payload"]
    }

    /// Seen from the front: the crank disc at the origin with its pin, the rod in front of it to the slider between its
    /// guides, all inclined as configured; the motor behind the crank.
    /// The rod's pull on the pin and on the slider, the guide's push on the slider and the process's.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let sim_components::chain::Moving { q, qd, qdd, .. } = moving;
        let (theta, m) = (q[0], self.m_x());
        let ([x, x1, _], [g, gd, _]) = (self.slider(theta), gap(q, qd, &[]));
        let [tension, ..] = self.loads_now(q, qd, qdd);
        let pin = [self.r * theta.cos(), self.r * theta.sin()];
        let rod = [tension * (x - pin[0]) / self.l, -tension * pin[1] / self.l];
        let guide = m * self.g * self.beta.cos() + rod[1];
        let process = -self.process_at(x + g, x1 * qd[0] + gd) * f64::from(x1 != 0.0);
        let tilt = sim_core::draw::inclined(self.beta);
        let mut put = |at: [f64; 2], force: [f64; 2], owner_key| {
            let [pos, force] = [at, force].map(|v| sim_core::draw::apply(&tilt, [v[0], 0.0, v[1]]));
            out.push(sim_core::Arrow { pos, force, owner_key });
        };
        put(pin, rod, "force-rod");
        let x = x + g;
        put([x, 0.0], rod.map(|f| -f), "force-rod");
        put([x, -0.06], [0.0, guide], "force-guide");
        put([x + 0.06, 0.0], [process, 0.0], "force-process");
    }
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        use crate::draw::*;
        let (r, l, theta) = (self.r, self.l, q[0]);
        let x = self.slider(theta)[0] + q.get(1).copied().unwrap_or(0.0);
        let pin = [r * theta.cos(), 0.0, r * theta.sin()];
        let (start, end, web) = (l - r - 0.1, l + r + 0.1, 1.25 * r);
        let bed = web + 0.03;
        let mut parts = vec![
            block("frame", [-web - 0.04, -0.09, -bed - 0.05], [end, 0.09, -bed], GREY),
            // The crank's bearing behind its disc, the guides behind and beneath the slider.
            block("frame", [-0.05, 0.03, -bed], [0.05, 0.06, 0.05], GREY),
            block("guide", [start, -0.05, -0.08], [end, 0.05, -0.06], STEEL),
            block("guide", [start, 0.052, 0.02], [end, 0.07, 0.05], STEEL),
            block("frame", [start, -0.05, -bed], [end, 0.05, -0.08], GREY),
            block("frame", [start, 0.07, -bed], [end, 0.09, 0.05], GREY),
        ];
        let disc = Shape::Cylinder { radius: web, length: 0.02 };
        parts.push(Part::new("crank", disc, [0.0, 0.015, 0.0], DISC).turned(theta));
        let mark = Shape::Box { size: [r, 0.004, 0.2 * r] };
        parts.push(Part::new("crank-arm", mark, [0.5 * pin[0], 0.004, 0.5 * pin[2]], BLACK).turned(theta));
        parts.push(shaft("crank-shaft", [0.0, 0.0], [0.02, 0.09], 0.018, theta));
        parts.push(shaft("pin", [pin[0], pin[2]], [-0.022, 0.015], 0.009, theta).seen());
        parts.push(Part::new("rod", Shape::Segment { to: [x, 0.0, 0.0], width: 0.03 }, pin, STEEL));
        parts.push(Part::new("slider", Shape::Box { size: [0.12, 0.1, 0.12] }, [x, 0.0, 0.0], DARK));
        parts.push(shaft("pin", [x, 0.0], [-0.055, 0.0], 0.012, 0.0).seen());
        if self.payload_share > 0.0 && self.payload > 0.0 {
            let load = Shape::Box { size: [0.06, 0.08, 0.1] };
            parts.push(Part::new("payload", load, [x + 0.09, 0.0, 0.0], LOAD));
        }
        motor_behind(&mut parts, [0.0, 0.09, 0.0], rotors[0], &[]);
        let tilt = sim_core::draw::inclined(self.beta);
        let at = |a: f64, b: f64| sim_core::draw::apply(&tilt, [a, 0.0, b]);
        out.parts.extend(parts.into_iter().map(|p| p.carried(&tilt, [0.0; 3])));
        // The floor is under all of the slider's way with its load, wherever it is now.
        let far = block("slider", [end - 0.16, -0.05, -0.06], [end + 0.02, 0.05, 0.06], DARK).carried(&tilt, [0.0; 3]);
        let floor = sim_core::scene::lowest(&out.parts).min(sim_core::scene::lowest(&[far]));
        cable_to_floor(&mut out.parts, &tilt, [0.0, 0.09, 0.0], floor);
        out.labels.push(Label {
            pos: at(0.0, web + 0.08),
            owner_key: "motor-joint-1",
            value: rotor_speeds[0] * 60.0 / TAU,
            unit_key: "unit-rpm",
            decimals: 0,
        });
        out.labels.push(Label {
            pos: at(x, 0.15),
            owner_key: "group-slider",
            value: self.r + self.l - x,
            unit_key: "unit-m",
            decimals: 4,
        });
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        let (sb, cb) = self.beta.sin_cos();
        let x = self.slider(tool[0])[0];
        Some([x * cb, 0.0, x * sb])
    }
}
