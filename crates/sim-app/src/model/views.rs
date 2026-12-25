//! What the effect views show of the machine: friction, heat, belts, the comparison of an effect, the workspace, what
//! the motors can do, the modes, the coloured path and the bands over the traces.

use super::*;
use crate::runs::plot_line;
use sim_components::Sim;
use sim_core::TEMPERATURE_PREFIX;

/// Per motor its drive's highest speed and torque (`DriveParams`), and its limits (`ability::limits`).
pub(super) struct Drives {
    max_speed: Vec<f64>,
    limits: Vec<sim_components::ability::Limit>,
}

/// The tool's point in the scene and what the motors can do there (`Model::ability`).
pub type Ability = ([f64; 3], sim_components::ability::Body);

/// The ids of a machine's belt sections.
fn belt_ids_of(machine: &dyn Machine) -> Vec<&'static str> {
    machine.belt_sections().iter().map(|b| b.id).collect()
}

/// `Model::workspace_slice` at the height `z`.
fn workspace_of(
    entry: &MachineEntry,
    config: &Config,
    machine: &dyn Machine,
    z: Option<f64>,
    n: usize,
) -> Option<WorkspaceSlice> {
    let axes = machine.axes();
    let heights = (axes.get(2)?.min, axes[2].max);
    let z = z.unwrap_or((heights.0 + heights.1) / 2.0).clamp(heights.0, heights.1);
    crate::insight::slice_pose(machine, z)?;
    // Each motor's peak torque, from its own drive (`Run::rated` takes it so too).
    let sim = Sim::new(entry, config).ok()?;
    let peak: Vec<f64> = (0..machine.motors().len()).map(|k| sim.control.drive_params_of(k).peak_torque).collect();
    let slice = crate::insight::workspace_slice(machine, z, n, &peak)?;
    let nodes = slice.condition.iter().copied().zip(slice.goes.iter().copied()).collect();
    let (x, y, acceleration) = (slice.x, slice.y, slice.acceleration);
    let limit = config.f64("ratings.max_condition_number").unwrap_or(10.0);
    Some(WorkspaceSlice { x, y, z, n, nodes, limit, heights, acceleration })
}

/// The part colours live in the core, so that the browser's 3D view (sim-wasm) colours as this one does.
pub use sim_core::scene::{heat_color, part_color};

/// The temperatures in the effect view: one line per winding and, with effects.part_heating or thermal_feedback, per
/// heated part, over the scopes' window, and the table of where each is now, where it settles on the analysed cycle and
/// what it is rated for.
pub struct ThermalView {
    /// Per motor winding and heated part its name and the points (time, temperature rise in K).
    pub lines: Vec<(String, Vec<[f64; 2]>)>,
    pub table: Table,
    /// Neither the windings nor the parts warm (effects.winding_heating, part_heating and thermal_feedback off).
    pub off: bool,
}

/// The belt sections in the effect view: tension and stretch per section over the scopes' window, the pretension and
/// the rating to compare them with, and the table of the newest sample.
pub struct BeltView {
    /// Per section its name and the points (time, tension in N) and (time, stretch in mm).
    pub tension: Vec<(String, Vec<[f64; 2]>)>,
    pub stretch: Vec<(String, Vec<[f64; 2]>)>,
    pub pretension: f64,
    /// `ratings.belt_max_tension_n`, where the config has it.
    pub rating: Option<f64>,
    pub table: Table,
    /// The titles of the two plots with their units, and the ends of the 3D view's colour scale (no tension, twice
    /// the pretension) with their numbers.
    pub titles: [String; 2],
    pub scale: [String; 2],
}

/// The effect comparison: one scope's quantity with the effect on (solid) and off (dashed), and per line the peak and
/// RMS of the difference.
pub struct CompareView {
    /// The effect's label, and the quantity with its unit.
    pub effect: String,
    pub title: String,
    /// Per signal of the quantity its owner's name and the points (time, value) on and off.
    pub lines: Vec<(String, Vec<[f64; 2]>, Vec<[f64; 2]>)>,
    pub table: Table,
}

/// A horizontal slice through what the machine can reach, for the workspace map (`Model::workspace_slice`).
pub struct WorkspaceSlice {
    /// The span of the first two axes the grid covers, (low, high) each, and the slice's height on the third.
    pub x: (f64, f64),
    pub y: (f64, f64),
    pub z: f64,
    /// Nodes per side: node (i, j) is at x.0 + i (x.1 - x.0) / (n - 1), and likewise in y with j.
    pub n: usize,
    /// Per node, row after row (j outer): the condition number there, `INFINITY` out of reach of the kinematics, and
    /// whether the machine goes there (`Machine::unreachable` has nothing against it: within the envelope and the
    /// joints' stops, and not near a singularity).
    pub nodes: Vec<(f64, bool)>,
    /// Where the colour scale ends: `ratings.max_condition_number`, or 10 where the config has none.
    pub limit: f64,
    /// The range the height can be chosen in: the third axis's.
    pub heights: (f64, f64),
    /// Per node as `nodes`, the largest tool acceleration the motors can give there in the worst direction, m/s^2
    /// (`insight::worst_acceleration`, with each motor's peak torque); NaN out of reach.
    pub acceleration: Vec<f64>,
}

/// One friction contact in the effect view.
pub struct FrictionView {
    /// Whose it is, translated.
    pub title: String,
    /// Steady sliding over the speed, with the levels at the guide load of the newest sample: the friction force
    /// and its Coulomb, viscous and stiction parts, each with its label.
    pub curves: [(String, Vec<[f64; 2]>); 4],
    /// Where the contact is now, by the newest sample: (speed, friction force).
    pub now: Option<[f64; 2]>,
    /// The newest sample as a table: speed, the three parts, the friction force and the load factor.
    pub table: Table,
    /// A joint's bearings: the speed is an angular speed (rad/s) and the force a torque (N m).
    pub rotary: bool,
}

/// The most stretches a band over a trace is drawn in (`Model::band_plots`): each is a filled shape of its own.
pub const BAND_BUCKETS: usize = 600;

impl Model {
    /// A horizontal slice through what the machine can reach, at the height `inputs.workspace_z` (the middle of the
    /// third axis's range where it is `None`, and within that range), for the workspace map: per node of a grid the
    /// condition number of the kinematics there (`Machine::condition`). The grid spans the first two axes' ranges and
    /// half of their width beyond each end, so that the reach shows where it goes past the travel range. `None` for a
    /// machine with fewer than three axes or no condition to tell, and for a config it does not build.
    /// Worked out once per config, height and grid: 3721 nodes each frame cost the path tab its frame rate.
    pub fn workspace_slice(&self, n: usize) -> Option<Arc<WorkspaceSlice>> {
        let (z, version) = (self.inputs.workspace_z, self.config.version());
        let work = move |entry: &'static MachineEntry, config: Config| {
            crate::insight::build(entry, &config).ok().and_then(|m| workspace_of(entry, &config, m.as_ref(), z, n))
        };
        let mut cache = self.cache();
        let slice = cache.workspace.get((version, z.map(f64::to_bits), n), || {
            let work = self.with_config_of(work);
            move || work().map(Arc::new)
        });
        slice.cloned().flatten()
    }

    /// All the places the machine can take its tool to, as a body in the scene (`reach`), once per config. `None` until it is
    /// worked out, `Some(None)` for a machine that tells no place or only turns its tool.
    pub fn reach(&self) -> Option<Option<Arc<sim_components::reach::Reach>>> {
        let mut cache = self.cache();
        let body = cache.reach.get(self.config.version(), || {
            let work = |entry: &'static MachineEntry, config: Config| {
                sim_components::reach::reach(entry, &config).ok().flatten().map(Arc::new)
            };
            self.with_config_of(work)
        });
        body.cloned()
    }

    /// Per friction contact of the machine its curve of steady sliding and where it is now (see `FrictionView`). The
    /// curve runs over the axis's speed limit both ways, with its points closer together near standstill, where the
    /// Stribeck drop is. Empty for a machine that tells no contacts, or a config it does not build.
    pub fn friction_views(&self) -> Vec<FrictionView> {
        let Some(drives) = self.drives() else { return Vec::new() };
        self.with_machine(|machine| self.friction_of(machine, &drives.max_speed)).unwrap_or_default()
    }

    /// The catalogue parts the config names (`catalog::parts_list`), once per config. Empty for one that names none or
    /// does not build.
    pub fn parts(&self) -> Vec<sim_components::catalog::Part> {
        let list = |entry: &'static MachineEntry, config: Config| {
            let resolved = sim_components::catalog::resolve(entry, &config)?;
            sim_components::catalog::parts_list(entry, &config, &resolved)
        };
        let mut cache = self.cache();
        let parts = cache.parts.get(self.config.version(), || {
            let list = self.with_config_of(list);
            move || list().unwrap_or_default()
        });
        parts.cloned().unwrap_or_default()
    }

    /// The drive settings with the SINAMICS parameter of each (`sim_components::parameters`), once per config; of the
    /// drive's own family where the inputs name none. `None` while they are worked out.
    pub fn drive_parameters(&self) -> Option<Result<Vec<DriveParameter>, Message>> {
        let family = self.inputs.family;
        let list = move |entry: &'static MachineEntry, config: Config| {
            sim_components::parameters::list(entry, &config, family)
                .map_err(|e| (e.message().0, e.message().1.to_string()))
        };
        let mut cache = self.cache();
        cache.parameters.get((self.config.version(), family), || self.with_config_of(list)).cloned()
    }

    /// What the motors' drives give, once per config: the simulation is built for it, which takes longer than a frame.
    /// `None` for a config that does not start.
    fn drives(&self) -> Option<Arc<Drives>> {
        let of = |entry: &'static MachineEntry, config: Config| {
            let sim = Sim::new(entry, &config).ok()?;
            let motors = 0..sim.machine.motors().len();
            Some(Arc::new(Drives {
                max_speed: motors.map(|k| sim.control.drive_params_of(k).max_speed).collect(),
                limits: sim_components::ability::limits(&sim),
            }))
        };
        let mut cache = self.cache();
        cache.drives.get(self.config.version(), || self.with_config_of(of)).cloned().flatten()
    }

    /// What the motors can do at the tool where it is at `time` (the newest sample at `None`): the tool's point in the
    /// scene and the body around it (`ability::body`). `None` for a machine that has none there. Worked out anew where
    /// the pose has moved by a thousandth (of a metre or a radian).
    pub fn ability(&self, time: Option<f64>, quantity: sim_components::ability::Quantity) -> Option<Arc<Ability>> {
        let last = self.history.len().checked_sub(1)?;
        let row = self.history.get(time.map_or(last, |t| self.history.first_at(t).min(last)))?;
        let at = |id: &str| self.session.signals.iter().position(|s| s.id == format!("axis.{id}.position"));
        let pose: Vec<f64> = self.session.axes.iter().map(|a| Some(row[at(a.id)?])).collect::<Option<_>>()?;
        let drives = self.drives()?;
        {
            let cache = self.cache();
            if let Some((of, by, kept, body)) = &cache.ability
                && *of == quantity
                && Arc::ptr_eq(by, &drives)
                && kept.len() == pose.len()
                && kept.iter().zip(&pose).all(|(a, b)| (a - b).abs() < 1e-3)
            {
                return body.clone();
            }
        }
        let body = self.with_machine(|machine| {
            let body = sim_components::ability::body(machine, &pose, &drives.limits, quantity)?;
            Some(Arc::new((machine.scene_point(&pose)?, body)))
        });
        let body = body.flatten();
        self.cache().ability = Some((quantity, drives, pose, body.clone()));
        body
    }

    fn friction_of(&self, machine: &dyn Machine, motor_speed: &[f64]) -> Vec<FrictionView> {
        let tr = |key: &str| self.tr.tr(key).to_string();
        let views = machine.friction_contacts().into_iter().enumerate().map(|(i, contact)| {
            let get = |part: &str| self.latest(&format!("{}.friction_{part}", contact.id));
            let scale = get("load_scale").unwrap_or(1.0);
            // The machine's own limit where it has one (a joint: its motor's top speed over the gearbox), else the
            // contact's axis, else the fastest axis (a carriage on no axis of its own).
            let fastest = self.session.axes.iter().map(|a| a.max_vel).fold(0.0, f64::max);
            let top = machine.friction_speed_limit(i, motor_speed).unwrap_or_else(|| {
                self.session.axes.iter().find(|a| a.key == contact.owner_key).map_or(fastest, |a| a.max_vel)
            });
            let rotary = machine.friction_rotary(i);
            let (speed_unit, force_unit) = if rotary { ("rad/s", "N m") } else { ("m/s", "N") };
            let speeds = (1..=100)
                .rev()
                .map(|j| -top * (j as f64 / 100.0).powi(3))
                .chain((1..=100).map(|j| top * (j as f64 / 100.0).powi(3)));
            let mut points: [Vec<[f64; 2]>; 4] = Default::default();
            for v in speeds {
                let parts = machine.friction_curve(i, v, scale);
                points[0].push([v, parts.iter().sum()]);
                (0..3).for_each(|k| points[k + 1].push([v, parts[k]]));
            }
            let labels = [tr("ui-effects-total")].into_iter().chain(FRICTION_KEYS.map(tr));
            let split: Option<Vec<f64>> = ["coulomb", "viscous", "stiction"].iter().map(|part| get(part)).collect();
            let (speed, total) = (get("speed"), split.as_ref().map(|s| s.iter().sum::<f64>()));
            let mut table = vec![self.header(&["ui-effects-part", "ui-effects-now"])];
            let cell = |value: Option<f64>| value.map_or(String::new(), short);
            table.push(vec![format!("{} [{speed_unit}]", tr("quantity-friction-speed")), cell(speed)]);
            for (k, key) in FRICTION_KEYS.iter().enumerate() {
                table.push(vec![format!("{} [{force_unit}]", tr(key)), cell(split.as_ref().map(|s| s[k]))]);
            }
            let total_key = if rotary { "ui-effects-total-torque" } else { "ui-effects-total" };
            table.push(vec![format!("{} [{force_unit}]", tr(total_key)), cell(total)]);
            table.push(vec![tr("quantity-friction-load-scale"), cell(get("load_scale"))]);
            let mut curves = labels.zip(points);
            FrictionView {
                title: tr(contact.owner_key),
                curves: std::array::from_fn(|_| curves.next().unwrap()),
                now: speed.zip(total).map(|(v, f)| [v, f]),
                table,
                rotary,
            }
        });
        views.collect()
    }

    /// `f` of the machine as the config builds it, for what it tells the views; `None` for a config it does not build.
    /// The machine is built once per config, not once per view and frame; where a window waits, in the background, and
    /// the one from before answers meanwhile.
    pub fn with_machine<T>(&self, f: impl FnOnce(&dyn Machine) -> T) -> Option<T> {
        let mut cache = self.cache();
        let built = cache.machine.get(self.config.version(), || {
            self.with_config_of(|entry, config| crate::insight::build(entry, &config).ok())
        });
        built?.as_deref().map(f)
    }

    /// The ids of the machine's belt sections, for the path's quantities.
    fn belt_ids(&self) -> Vec<&'static str> {
        self.with_machine(belt_ids_of).unwrap_or_default()
    }

    /// The points (time, value times `scale`) of a signal over the scopes' window, its peaks kept (`plot_line`).
    fn line_of(&self, id: &str, scale: f64) -> Vec<[f64; 2]> {
        let Some(i) = self.session.signals.iter().position(|s| s.id == id) else { return Vec::new() };
        self.trace(i).points.iter().map(|[t, v]| [*t, v * scale]).collect()
    }

    /// Gives the motors and the heated parts of a scene the rises the analysed cycle settles them at (`Part::warmth`), and
    /// every other part none; none at all without an analysis.
    pub fn settle(&self, scene: &mut Scene) {
        scene.parts.iter_mut().for_each(|p| p.warmth = None);
        let Some((load, ..)) = &self.cycle_report else { return };
        let mut warm = |id: &str, index: usize, rises: [f64; 2]| {
            if let Some(part) = scene.parts.iter_mut().filter(|p| p.id == id).nth(index) {
                part.warmth = Some(rises.map(|r| r as f32));
            }
        };
        for (k, m) in load.motors.iter().enumerate() {
            // Without the two thermal nodes the motor has one temperature.
            let housing = if m.housing_rise > 0.0 { m.housing_rise } else { m.winding_rise };
            warm(sim_core::scene::MOTOR_PART, k, [m.winding_rise, housing]);
        }
        for (part, rise) in &load.part_rises {
            warm(part.scene_part, part.scene_index, [*rise; 2]);
        }
    }

    /// The thermal view (see `ThermalView`). The windings are rated for `motor.rated_temperature_rise_k`, the parts
    /// for `thermal.<kind>_max_rise_k`; a part settles at its thermal resistance times its mean loss over the analysed
    /// cycle (`CycleLoad::part_rises`), a winding at `MotorLoad::winding_rise`. The share of the rating is that of the
    /// settled rise, which is what the verdicts judge (the rise now is a climb of many minutes); above 100 % it is
    /// marked.
    pub fn thermal_view(&self) -> ThermalView {
        let tr = |key: &str| self.tr.tr(key).to_string();
        let on = |effect: &str| self.config.bool(&format!("effects.{effect}")).unwrap_or(false);
        let load = self.cycle_report.as_ref().map(|r| &r.0);
        let kelvin = |key: &str, unit: &str| format!("{} [{unit}]", tr(key));
        let mut table = vec![vec![
            tr("ui-effects-component"),
            kelvin("ui-effects-now", "K"),
            kelvin("ui-effects-settles", "K"),
            kelvin("ui-effects-rated", "K"),
            kelvin("ui-effects-settled-of-rated", "%"),
        ]];
        let mut lines = Vec::new();
        let mut add = |name: String, id: String, settles: Option<f64>, rated: Option<f64>| {
            let now = self.latest(&id);
            let share = settles.zip(rated).map(|(settles, rated)| 100.0 * settles / rated);
            let mut row: Vec<String> = [name.clone()]
                .into_iter()
                .chain([now, settles, rated, share].map(|v| v.map_or(String::new(), short)))
                .collect();
            if share.is_some_and(|share| share > 100.0) {
                row[4] = format!("{} {}", row[4], tr("ui-effects-over-rating"));
            }
            table.push(row);
            lines.push((name, self.line_of(&id, 1.0)));
        };
        let winding_rated = self.config.positive("motor.rated_temperature_rise_k").ok();
        for (k, motor) in self.session.motors.iter().enumerate() {
            let settles = load.and_then(|l| l.motors.get(k)).map(|m| m.winding_rise);
            add(
                format!("{} · {}", tr(motor.key), tr("quantity-winding-temperature")),
                format!("motor.{}.winding_temperature", motor.id),
                settles,
                winding_rated,
            );
        }
        // The temperature feedback warms the parts too (`sim::heats`).
        let parts = on("part_heating") || on("thermal_feedback");
        if parts {
            for part in self.with_machine(|m| m.thermal_parts()).unwrap_or_default() {
                let key = |name: &str| format!("thermal.{}_{name}", part.kind);
                let settles =
                    load.and_then(|l| l.part_rises.iter().find(|(p, _)| p.id == part.id)).map(|(_, rise)| *rise);
                let name = format!("{} · {}", tr(part.owner_key), tr(&format!("quantity-{}-temperature", part.kind)));
                add(
                    name,
                    format!("{TEMPERATURE_PREFIX}{}", part.id),
                    settles,
                    self.config.positive(&key("max_rise_k")).ok(),
                );
            }
        }
        ThermalView { lines, table, off: !on("winding_heating") && !parts }
    }

    /// The belt view (see `BeltView`); `None` for a machine that tells no belt sections. Stretch in mm.
    pub fn belt_view(&self) -> Option<BeltView> {
        let sections = self.with_machine(|m| m.belt_sections())?;
        let pretension = sections.first()?.pretension;
        let rating = self.config.positive("ratings.belt_max_tension_n").ok();
        let tr = |key: &str| self.tr.tr(key).to_string();
        let unit = |key: &str, unit: &str| format!("{} [{unit}]", tr(key));
        let mut table = vec![vec![
            tr("ui-effects-section"),
            unit("ui-effects-tension", "N"),
            unit("ui-effects-pretension", "N"),
            unit("ui-effects-rating", "N"),
            unit("ui-effects-of-rated", "%"),
            unit("ui-effects-stretch", "mm"),
        ]];
        let (mut tension, mut stretch) = (Vec::new(), Vec::new());
        for section in &sections {
            let (pull, long) = (format!("{}.tension", section.id), format!("{}.stretch", section.id));
            let now = self.latest(&pull);
            let cells = [
                now,
                Some(section.pretension),
                rating,
                now.zip(rating).map(|(t, r)| 100.0 * t / r),
                self.latest(&long).map(|e| e * 1e3),
            ];
            table.push(
                [tr(section.owner_key)].into_iter().chain(cells.map(|v| v.map_or(String::new(), short))).collect(),
            );
            tension.push((tr(section.owner_key), self.line_of(&pull, 1.0)));
            stretch.push((tr(section.owner_key), self.line_of(&long, 1e3)));
        }
        let titles = [unit("ui-effects-tension", "N"), unit("ui-effects-stretch", "mm")];
        let scale = [
            format!("{} 0 N", tr("ui-effects-slack")),
            format!("{} {:.0} N", tr("ui-effects-double"), 2.0 * pretension),
        ];
        Some(BeltView { tension, stretch, pretension, rating, table, titles, scale })
    }

    /// The effect comparison (see `CompareView`) for the quantity `inputs.compare_quantity`; `None` before one was run,
    /// and for a quantity the comparison has no signal of.
    pub fn compare_view(&self) -> Option<CompareView> {
        let (effect, found) = self.comparison.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut scopes = scopes_for(&found.signals);
        scopes.retain(|s| s.quantity_key == self.inputs.compare_quantity);
        let chosen = scopes.iter().position(|s| s.unit == self.inputs.compare_unit).unwrap_or(0);
        let scope = scopes.into_iter().nth(chosen)?;
        let unit = |key: &str| format!("{} [{}]", tr(key), scope.unit);
        let mut table =
            vec![vec![tr("ui-effects-signal"), unit("ui-effects-difference-peak"), unit("ui-effects-difference-rms")]];
        let mut lines = Vec::new();
        for line in scope.lines.iter().filter(|l| !l.reference) {
            let i = line.signal;
            let points = |rows: &Vec<Vec<f64>>| plot_line(rows.len(), |n| [rows[n][0], rows[n][i]]);
            let name = tr(&found.signals[i].owner_key);
            let (peak, rms) = found.difference(i);
            table.push(vec![name.clone(), short(peak), short(rms)]);
            lines.push((name, points(&found.on), points(&found.off)));
        }
        Some(CompareView {
            effect: tr(&format!("effect-{effect}")),
            title: format!("{} [{}]", tr(&scope.quantity_key), scope.unit),
            lines,
            table,
        })
    }

    /// The machine's modes at the pose its setpoint stands at (where it starts, before any sample), each with its shape
    /// and the stiffness it lives in (`insight::mode_views`), for the mode list. The 3D view goes back to the machine's
    /// own mode.
    pub fn find_modes(&mut self) {
        let pose = self.standing().or_else(|| self.config.f64s("start.pose").ok()).unwrap_or_default();
        let (entry, config) = (self.entry, self.config.clone());
        let job = Job::soon(move |_| {
            let views = crate::insight::mode_views(entry, &config, &pose).map_err(refusal)?;
            let small = crate::insight::build(entry, &config)
                .map(|m| m.modes_small_amplitude(&pose).iter().map(|m| m.hz).collect::<Vec<_>>())
                .ok();
            Ok((config, views, small))
        });
        self.insight.modes_job = Some((job, std::time::Instant::now()));
        self.take_modes();
    }

    /// Takes in the modes found.
    pub(super) fn take_modes(&mut self) {
        let Some(found) = self.insight.modes_job.as_ref().and_then(|(job, _)| answer(job)) else { return };
        self.insight.modes_job = None;
        match found {
            Ok((config, views, small)) => {
                let views_hz: Vec<f64> = views.iter().map(|v| v.hz).collect();
                self.insight.small_modes = small.filter(|s| *s != views_hz);
                self.insight.modes = Some((config, views));
            }
            Err(message) => self.say(message),
        }
        self.pick_mode(None);
    }

    /// Shows mode `i` of the mode list swinging in the 3D view; `None`, and for a mode without a shape, the machine's own
    /// (`Machine::mode_shape`).
    pub fn pick_mode(&mut self, i: Option<usize>) {
        let modes = self.insight.modes.as_ref().map(|(_, modes)| modes);
        let shape = i.and_then(|i| modes?.get(i).filter(|m| m.has_shape()).map(|m| m.shape.clone()));
        self.insight.picked = i.filter(|_| shape.is_some());
        self.session.send(Request::ModeShape(shape));
    }

    /// The mode list was found for a config that has changed since.
    pub fn modes_outdated(&self) -> bool {
        self.insight.modes.as_ref().is_some_and(|(config, _)| *config != self.config)
    }

    /// The mode list as a table: per mode its frequency and damping (in %) as the machine reports them, the mode of the
    /// linearised model that is the same one (or that it has none), where the shape comes from, and the kinds of stiffness
    /// that hold at least 5 % of its strain energy, largest first. `None` before the modes were asked for.
    pub fn modes_table(&self) -> Option<Table> {
        let (_, modes) = self.insight.modes.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        // The small-amplitude frequency (a gearbox's hysteresis stiffness) beside the reported one, where it differs.
        let small = self.insight.small_modes.as_ref();
        let mut keys = vec!["ui-modes-mode", "ui-modes-hz"];
        keys.extend(small.map(|_| "ui-modes-small-hz"));
        keys.extend(["ui-modes-damping", "ui-modes-linear", "ui-modes-shape", "ui-modes-stiffness"]);
        let mut table = vec![self.header(&keys)];
        for (i, m) in modes.iter().enumerate() {
            let linear = m.linear.map(|l| format!("{} · {}", short(l.hz), short(100.0 * l.damping)));
            let linear = linear.unwrap_or_else(|| tr("ui-modes-no-linear"));
            let source = tr(match m.from_machine {
                _ if !m.has_shape() => "ui-modes-no-shape",
                true => "ui-modes-from-machine",
                false => "ui-modes-from-linear",
            });
            let stiffness: Vec<String> = m
                .stiffness
                .iter()
                .filter(|(_, share)| *share >= 0.05)
                .map(|(kind, share)| format!("{} {:.0} %", tr(&format!("ui-modes-stiffness-{kind}")), 100.0 * share))
                .collect();
            let mut row = vec![(i + 1).to_string(), short(m.hz)];
            row.extend(small.map(|s| s.get(i).map_or(String::new(), |hz| short(*hz))));
            row.extend([short(100.0 * m.damping), linear, source, stiffness.join(", ")]);
            table.push(row);
        }
        Some(table)
    }

    /// What the path that was run can be coloured by: the quantities its run has (`PathQuantity::values`).
    pub fn path_quantities(&self) -> Vec<crate::insight::PathQuantity> {
        use crate::insight::PathQuantity::*;
        let Some(run) = self.path_run.as_ref().map(|p| &p.run) else { return Vec::new() };
        let belts = self.belt_ids();
        let all = [PathError, TrackingError, Speed].into_iter().chain((0..run.motors.len()).map(Utilisation));
        all.chain([BeltTension]).filter(|q| q.values(run, &belts).is_some()).collect()
    }

    /// A quantity's label: motor k's utilisation with the motor's name.
    pub fn path_quantity_label(&self, quantity: crate::insight::PathQuantity) -> String {
        let label = self.tr.tr(quantity.key()).to_string();
        match quantity {
            crate::insight::PathQuantity::Utilisation(k) => match self.session.motors.get(k) {
                Some(motor) => format!("{label} · {}", self.tr.tr(motor.key)),
                None => label,
            },
            crate::insight::PathQuantity::TrackingError
                if self.path_run.as_ref().is_some_and(|p| p.run.tool_error_is_motor_side()) =>
            {
                format!("{label} ({})", self.tr.tr("ui-run-motor-side"))
            }
            _ => label,
        }
    }

    /// The path that was run, coloured by `inputs.path_colour` (`insight::PathColours`): per millisecond of the run the
    /// tool's place in the scene (`Machine::scene_point` of the axes' positions) and the quantity's value there, and the
    /// sample of its highest value. `None` without a path, a quantity, or a place in the scene for the tool.
    pub fn path_colours(&self) -> Option<Arc<crate::insight::PathColours>> {
        let quantity = self.inputs.path_colour?;
        let run = &self.path_run.as_ref()?.run;
        let key = (quantity, run.time().as_ptr() as usize, run.time().len());
        if let Some((kept, colours)) = &self.cache().path
            && *kept == key
        {
            return colours.clone();
        }
        let colours = self
            .with_machine(|machine| {
                let belts = belt_ids_of(machine);
                let values = quantity.values(run, &belts)?;
                let axes = machine.axes();
                let columns: Vec<&[f64]> =
                    axes.iter().map(|a| run.column(&format!("axis.{}.position", a.id))).collect::<Option<_>>()?;
                let mut pose = vec![0.0; axes.len()];
                let points = (0..values.len())
                    .map(|i| {
                        pose.iter_mut().zip(&columns).for_each(|(p, c)| *p = c[i]);
                        machine.scene_point(&pose)
                    })
                    .collect::<Option<Vec<_>>>()?;
                let worst = (0..values.len()).max_by(|&a, &b| values[a].total_cmp(&values[b]))?;
                Some(Arc::new(crate::insight::PathColours {
                    quantity,
                    points,
                    time: run.time().to_vec(),
                    values,
                    worst,
                }))
            })
            .flatten();
        self.cache().path = Some((key, colours.clone()));
        colours
    }

    /// Every quantity of `path_quantities` at sample `i` of the path that was run, with the time, as a table of label,
    /// value and unit.
    pub fn path_values_at(&self, i: usize) -> Table {
        let Some(run) = self.path_run.as_ref().map(|p| &p.run) else { return Vec::new() };
        let belts = self.belt_ids();
        let mut table = vec![vec![
            self.tr.tr("ui-time").to_string(),
            run.time().get(i).map_or(String::new(), |t| short(*t)),
            "s".into(),
        ]];
        for quantity in self.path_quantities() {
            let value = quantity.values(run, &belts).and_then(|v| v.get(i).copied());
            // As the path tab's scale shows them: errors in mm, the utilisation in %.
            let (factor, unit) = match quantity.unit() {
                "" => (100.0, "%"),
                "m" => (1e3, "mm"),
                unit => (1.0, unit),
            };
            let shown = value.map(|v| v * factor);
            table.push(vec![self.path_quantity_label(quantity), shown.map_or(String::new(), short), unit.to_string()]);
        }
        table
    }

    /// Runs the cycle with each bounded value at its bounds in the background and keeps their traces' envelope
    /// (`insight::band_runs`); the answer comes with `poll`.
    pub fn trace_bands(&mut self) {
        let (entry, config) = (self.entry, self.config.clone());
        self.insight.band_job = Some(Job::spawn(move |progress| {
            let runs =
                crate::insight::band_runs(entry, &config, progress).map_err(|e| (e.key(), e.detail().to_string()));
            runs.map(|runs| (config, runs))
        }));
    }

    /// The bounds runs are being run.
    pub fn bands_tracing(&self) -> bool {
        self.insight.band_job.is_some()
    }

    /// The bounds runs are of a config that has changed since.
    pub fn bands_outdated(&self) -> bool {
        self.insight.band_runs.as_ref().is_some_and(|(config, _)| *config != self.config)
    }

    /// The traces of the bounds runs for the plots: per traced signal its title with the unit, the nominal trace
    /// (time, value) with its peaks kept (`plot_line`), and the envelope in at most `BAND_BUCKETS` stretches, each from
    /// its first time to the next one's with the lowest and highest value of the stretch: [t0, t1, low, high].
    pub fn band_plots(&self) -> Vec<(String, Vec<[f64; 2]>, Vec<[f64; 4]>)> {
        let Some((_, runs)) = &self.insight.band_runs else { return Vec::new() };
        runs.traces
            .iter()
            .map(|trace| {
                let title = self.signal_label(&trace.signal);
                let n = trace.low.len().min(trace.time.len());
                let nominal = plot_line(trace.nominal.len(), |i| [trace.time[i], trace.nominal[i]]);
                let every = n.div_ceil(BAND_BUCKETS).max(1);
                let stretches = (0..n)
                    .step_by(every)
                    .map(|from| {
                        let to = (from + every).min(n);
                        let low = trace.low[from..to].iter().copied().fold(f64::INFINITY, f64::min);
                        let high = trace.high[from..to].iter().copied().fold(f64::NEG_INFINITY, f64::max);
                        [trace.time[from], trace.time[to.min(n - 1)], low, high]
                    })
                    .collect();
                (title, nominal, stretches)
            })
            .collect()
    }

    /// Per motor the operating points of the bounds runs (speed in the unit chosen, torque), for the cloud on the
    /// torque-speed view, at most about `most` per motor (every n-th, thinned before they are scaled); empty before the
    /// bounds were run.
    pub fn band_points(&self, most: usize) -> Vec<Vec<[f64; 2]>> {
        let Some((_, runs)) = &self.insight.band_runs else { return Vec::new() };
        runs.points
            .iter()
            .enumerate()
            .map(|(k, points)| {
                let rpm = self.motor_speed_scale(k);
                let every = points.len().div_ceil(most).max(1);
                points.iter().step_by(every).map(|[w, t]| [w * rpm, *t]).collect()
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_components::analysis::MotorLoad;

    /// The view "warmth, settled": each motor of the scene has its winding's and its housing's rise from the analysis, one
    /// temperature where the model has one, a heated part its own, and nothing has any before an analysis.
    #[test]
    fn a_scene_takes_the_settled_temperatures_of_the_analysis() {
        let mut model = Model::new(MACHINES[0], "en");
        let motor = || {
            sim_core::Part::new(
                sim_core::scene::MOTOR_PART,
                sim_core::Shape::Box { size: [0.1; 3] },
                [0.0; 3],
                [0.5; 3],
            )
        };
        let mut now = motor();
        now.warmth = Some([1.0, 1.0]);
        let mut scene = Scene { parts: vec![now, motor()], ..Scene::default() };
        model.settle(&mut scene);
        assert!(scene.parts.iter().all(|p| p.warmth.is_none()));
        let rises = [(60.0, 45.0), (50.0, 0.0)];
        let motors =
            rises.map(|(winding_rise, housing_rise)| MotorLoad { winding_rise, housing_rise, ..MotorLoad::default() });
        let load = CycleLoad { duration: 1.0, motors: motors.to_vec(), ..CycleLoad::default() };
        model.cycle_report = Some((load, Vec::new(), Vec::new()));
        model.settle(&mut scene);
        let shown: Vec<_> = scene.parts.iter().map(|p| p.warmth.unwrap()).collect();
        assert_eq!(shown, [[60.0, 45.0], [50.0, 50.0]]);
    }
}
