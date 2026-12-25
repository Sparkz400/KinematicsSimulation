//! Editing the config: one value, the obstacles and the way round them, the faults, the cycle's waypoints, each edit a
//! step to undo.

use super::*;
use crate::numbers;

/// The ways round the obstacles that `Model::find_route` found: the cycle's segments with them written in
/// (`Model::apply_route` makes them the config's), which moves they are for, and the lines through their via points as
/// the scene draws them, to show before they are taken.
#[derive(Debug, Clone)]
pub struct RoutePreview {
    pub segments: Vec<Value>,
    pub moved: Vec<usize>,
    pub lines: Vec<Vec<[f64; 3]>>,
}

/// Steps along each straight piece of a way round that the preview draws.
const ROUTE_STEPS: usize = 24;

/// One fault of the config as the panel shows it (`Model::fault_list`): the part and kind, the severity (0 to 1), when it begins and
/// how long it takes to get there (s).
#[derive(Debug, Clone, PartialEq)]
pub struct FaultEntry {
    pub part: String,
    pub kind: String,
    pub severity: f64,
    pub start_s: f64,
    pub ramp_s: f64,
    /// What the panel does not show (the pattern), kept with the entry as it is written back.
    pub rest: toml::Table,
}

/// One entry of the config's `obstacles` as the panel shows it (`Model::obstacle_list`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ObstacleEntry {
    pub name: String,
    pub centre: [f64; 3],
    pub size: [f64; 3],
    /// Its contact stiffness and damping, its motion and whether the cycle waits for it, as the config has them.
    pub rest: toml::Table,
}

/// The least size of an obstacle's edge, m (the config refuses 0), and the edge of a new one.
pub const MIN_OBSTACLE_M: f64 = 1e-3;

const NEW_OBSTACLE_M: f64 = 0.1;

/// How many edits of the config `Model::undo` goes back.
const UNDO_STEPS: usize = 50;

/// Edits of one value this close together are one step: a drag changes it every frame.
const SAME_EDIT: std::time::Duration = std::time::Duration::from_millis(600);

impl Model {
    /// The axis limits that ask too much of the motors, in place of those reported before.
    pub(super) fn say_limits(&mut self, violations: Vec<sim_components::LimitViolation>) {
        self.messages.retain(|(key, _)| !key.starts_with("limit-"));
        for v in violations {
            let motor = self.tr.tr(self.session.motors[v.motor].key).to_string();
            self.say((v.key, format!("{motor}: {:.4} > {:.4}", v.needed, v.allowed)));
        }
    }

    /// Sends the config as edited to the running simulation. Its answer comes with `poll`.
    pub(super) fn reconfigure(&mut self) {
        // A way found was for the cycle as it was.
        (self.route, self.route_job) = (None, None);
        self.sent.push_back(self.config.clone());
        self.session.send(Request::Reconfigure(self.config.clone()));
    }

    /// Makes `next` the config, an edit to undo (`same` as `record_edit` has it), and applies it to the running
    /// simulation; one that changes nothing asks nothing of it. None is taken while another machine is on its way in
    /// place of this one: it would go with it.
    pub(super) fn edit(&mut self, next: Config, same: Option<&str>) {
        if self.opening.is_some() {
            return self.say(("ui-opening-edit", String::new()));
        }
        let version = self.config.version();
        let before = self.config.replace(next);
        self.record_edit(before, same);
        if self.config.version() != version {
            self.reconfigure();
        }
    }

    /// `edit` by `change`; what that refuses is said, and changes nothing.
    fn change(
        &mut self,
        same: Option<&str>,
        change: impl FnOnce(&'static MachineEntry, &mut Config) -> Result<(), ConfigError>,
    ) {
        let mut next = self.config.clone();
        match change(self.entry, &mut next) {
            Ok(()) => self.edit(next, same),
            Err(e) => self.say(refusal(e)),
        }
    }

    /// Edits one config value and applies the config to the running simulation.
    pub fn set_param(&mut self, path: &str, value: Value) {
        self.change(Some(path), |entry, config| sim_components::set_config(entry, config, path, value));
    }

    /// The obstacles of the config as the editor lists them: none where it has none or the list does not read.
    pub fn obstacle_list(&self) -> Vec<ObstacleEntry> {
        if sim_components::collision::obstacles(&self.config).is_err() {
            return Vec::new();
        }
        let number = |v: &Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).unwrap_or(0.0);
        let list = self.config.array("obstacles").cloned().unwrap_or_default();
        let entry = |item: Value| {
            let Value::Table(mut rest) = item else { return ObstacleEntry::default() };
            let mut three = |key: &str| {
                let values =
                    rest.remove(key).and_then(|v| v.as_array().map(|a| a.iter().map(number).collect::<Vec<_>>()));
                values.and_then(|v| v.try_into().ok()).unwrap_or_default()
            };
            let (centre, size) = (three("centre_m"), three("size_m"));
            let name = rest.remove("name").and_then(|n| n.as_str().map(String::from)).unwrap_or_default();
            ObstacleEntry { name, centre, size, rest }
        };
        list.into_iter().map(entry).collect()
    }

    /// Writes `list` as the config's `obstacles`: the edits of a field close together (a drag) are one step to undo.
    pub fn set_obstacles(&mut self, list: &[ObstacleEntry]) {
        self.write_obstacles(list, true);
    }

    /// Takes the obstacle `i` out of the config, a step of its own.
    pub fn remove_obstacle(&mut self, i: usize) {
        let mut list = self.obstacle_list();
        if i < list.len() {
            list.remove(i);
            self.write_obstacles(&list, false);
        }
    }

    /// `list` as the config's `obstacles`, one edit: undo takes it back whole, and with `merge` the edits close
    /// together are one step. A size is kept above `MIN_OBSTACLE_M` (the config refuses 0).
    fn write_obstacles(&mut self, list: &[ObstacleEntry], merge: bool) {
        let triple = |v: [f64; 3]| Value::Array(v.iter().map(|x| Value::Float(*x)).collect());
        let entries = list.iter().map(|o| {
            let mut table = o.rest.clone();
            table.insert("name".into(), Value::String(o.name.clone()));
            table.insert("centre_m".into(), triple(o.centre));
            table.insert("size_m".into(), triple(o.size.map(|s| s.max(MIN_OBSTACLE_M))));
            Value::Table(table)
        });
        let entries = Value::Array(entries.collect());
        self.change(merge.then_some("obstacles"), |entry, config| {
            sim_components::set_config(entry, config, "obstacles", entries)
        });
    }

    /// The faults of the config as the panel lists them: part, kind, severity and the times (none where it has none or the list does not read).
    pub fn fault_list(&self) -> Vec<FaultEntry> {
        let Ok(faults) = self.config.array("fault") else { return Vec::new() };
        let text = |f: &Value, key: &str| f.get(key).and_then(Value::as_str).unwrap_or_default().to_string();
        let number = |f: &Value, key: &str| f.get(key).and_then(Value::as_float).unwrap_or(0.0);
        faults
            .iter()
            .map(|f| FaultEntry {
                part: text(f, "part"),
                kind: text(f, "kind"),
                severity: number(f, "severity"),
                start_s: number(f, "start_s"),
                ramp_s: number(f, "ramp_s"),
                rest: f
                    .as_table()
                    .map(|t| {
                        let shown = ["part", "kind", "severity", "start_s", "ramp_s"];
                        t.iter()
                            .filter(|(k, _)| !shown.contains(&k.as_str()))
                            .map(|(k, v)| (k.clone(), v.clone()))
                            .collect()
                    })
                    .unwrap_or_default(),
            })
            .collect()
    }

    /// What the machine can be given as a fault: each part and its kinds, its own and the drive side's (what `sim-cli faults` lists
    /// before it tries them on the config; one the config refuses is said so when it is added).
    pub fn fault_choices(&self) -> Vec<(String, Vec<&'static str>)> {
        self.with_machine(|m| {
            let mut parts = m.fault_parts();
            parts.extend(sim_components::inject::drive_parts(m));
            parts.into_iter().map(|p| (p.id, p.kinds)).collect()
        })
        .unwrap_or_default()
    }

    /// Writes `list` over the config's `fault`: an entry that is there keeps what the panel does not show (its pattern), the edits
    /// of one field close together are one step to undo, and a refusal of the config (`error-fault-*`) is said and leaves it as it was.
    pub fn set_faults(&mut self, list: &[FaultEntry]) {
        self.write_faults(list, true);
    }

    /// A new fault of `part` and `kind` at severity 1, from the start, a step of its own.
    pub fn add_fault(&mut self, part: &str, kind: &str) {
        let mut list = self.fault_list();
        list.push(FaultEntry {
            part: part.into(),
            kind: kind.into(),
            severity: 1.0,
            start_s: 0.0,
            ramp_s: 0.0,
            rest: Default::default(),
        });
        self.write_faults(&list, false);
    }

    /// Looks in the background for the signal that shows the config's faults best (`diagnose::diagnose`); the answer comes with `poll`.
    pub fn diagnose_faults(&mut self) {
        let (entry, config) = (self.entry, self.config.clone());
        self.insight.diagnosis_job = Some(Job::spawn(move |_| {
            let found = sim_components::diagnose::diagnose(entry, &config);
            found.map(|found| (config, found)).map_err(|e| (e.key(), e.detail().to_string()))
        }));
    }

    /// Takes fault `i` out of the config, a step of its own.
    pub fn remove_fault(&mut self, i: usize) {
        let mut list = self.fault_list();
        if i < list.len() {
            list.remove(i);
            self.write_faults(&list, false);
        }
    }

    fn write_faults(&mut self, list: &[FaultEntry], merge: bool) {
        let entries = list.iter().map(|f| {
            let mut table = f.rest.clone();
            table.insert("part".into(), Value::String(f.part.clone()));
            table.insert("kind".into(), Value::String(f.kind.clone()));
            table.insert("severity".into(), Value::Float(f.severity));
            for (key, value) in [("start_s", f.start_s), ("ramp_s", f.ramp_s)] {
                if value != 0.0 {
                    table.insert(key.into(), Value::Float(value));
                } else {
                    table.remove(key);
                }
            }
            Value::Table(table)
        });
        // The machine's own refusals (`error-fault-*`) come when the simulation takes the config, with `poll`.
        let entries = Value::Array(entries.collect());
        self.change(merge.then_some("fault"), |entry, config| {
            sim_components::set_config(entry, config, "fault", entries)
        });
    }

    /// The targets of the cycle's segments, in order (none where the config has no `cycle.segment`).
    pub fn waypoints(&self) -> Vec<Vec<f64>> {
        let Ok(segments) = self.config.array("cycle.segment") else { return Vec::new() };
        let target = |s: &Value| s.get("target")?.as_array()?.iter().map(Value::as_float).collect::<Option<Vec<f64>>>();
        segments.iter().filter_map(target).collect()
    }

    /// The cycle's segments, where the machine runs them: not with an electronic cam or a conveyor in their place.
    pub fn cycle_segments(&self) -> Option<Vec<Value>> {
        let segments = self.config.array("cycle.segment").ok().filter(|s| !s.is_empty())?;
        let replaced = self.config.bool("conveyor.enabled").unwrap_or(false)
            || self.with_machine(|m| m.cam().is_some()).unwrap_or(true);
        (!replaced).then(|| segments.clone())
    }

    /// How long each segment of the cycle takes, s, and whether that was measured: as the last pass ran them, once each
    /// has run through under this config, before that as planned at the axis limits (`CyclePlan`). `None` where neither
    /// is known (a cycle with via points or waits before its first pass).
    pub fn segment_times(&self) -> Option<(Vec<f64>, bool)> {
        let count = self.config.array("cycle.segment").map_or(0, |s| s.len());
        if let Some(times) = self.measured.iter().copied().collect::<Option<Vec<f64>>>().filter(|t| t.len() == count) {
            return Some((times, true));
        }
        let plan = |entry: &'static MachineEntry, config: Config| {
            let cfg = sim_components::catalog::resolve(entry, &config).ok()?;
            let machine = (entry.build)(&cfg).ok()?;
            Some(sim_components::control::CyclePlan::of(&cfg, machine.as_ref()).ok()??.times(1.0))
        };
        let mut cache = self.cache();
        let times = cache.plan.get(self.config.version(), || self.with_config_of(plan));
        times.cloned().flatten().map(|times| (times, false))
    }

    /// The segment of the cycle under way and for how long, s; `None` while the cycle stands or since when is not known
    /// (the config changed meanwhile).
    pub fn segment_now(&self) -> Option<(usize, f64)> {
        let (i, since) = self.segment?;
        // A segment's start is told at its step, the next sample comes up to a sample later.
        Some((i, (self.history.back()?.first()? - since?).max(0.0)))
    }

    pub(super) fn forget_times(&mut self) {
        self.measured = vec![None; self.config.array("cycle.segment").map_or(0, |s| s.len())];
        self.segment = self.segment.map(|(i, _)| (i, None));
    }

    /// Where the scene draws the tool at `pose` (`Machine::scene_point`).
    pub fn scene_place(&self, pose: &[f64]) -> Option<[f64; 3]> {
        self.with_machine(|m| m.scene_point(pose)).flatten()
    }

    /// Where the scene draws the cycle's targets (`Machine::scene_point`): the places the clicks made, for the view.
    pub fn waypoint_places(&self) -> Vec<[f64; 3]> {
        let targets = self.waypoints();
        self.with_machine(|m| targets.iter().filter_map(|t| m.scene_point(t)).collect()).unwrap_or_default()
    }

    /// Whether a click in the 3D view can mean a pose: the machine maps its axes into the scene and the config has a
    /// cycle of segments to add to.
    pub fn can_place(&self) -> bool {
        !self.waypoints().is_empty() && self.scene_place(&self.target).is_some()
    }

    /// A click in the view, as the ray it looked along (scene coordinates): the pose that puts the tool on it, found
    /// from the last target (`sim_components::pick`), is added to the cycle as a segment. A ray that no pose within
    /// the axes' limits meets is said in Messages, and nothing is added.
    pub fn place_waypoint(&mut self, origin: [f64; 3], direction: [f64; 3], after: Option<usize>) {
        let waypoints = self.waypoints();
        let Some(seed) = after.and_then(|i| waypoints.get(i)).or(waypoints.last()).cloned() else { return };
        let found = self.with_machine(|m| sim_components::pick::pose_on_ray(m, origin, direction, &seed));
        match found {
            Some(Ok(pose)) => self.add_waypoint(pose, after),
            Some(Err(refusal)) => self.say((refusal.key(), String::new())),
            None => self.say((sim_components::pick::Refusal::NoMapping.key(), String::new())),
        }
    }

    pub fn route_running(&self) -> bool {
        self.route_job.is_some()
    }

    /// Looks for a way round the obstacles for each move of the cycle that comes nearer to one than the clearance
    /// (`sim_components::route`), in the background: the fastest set of ways is kept as `route`, drawn in the view, and
    /// taken into the cycle by `apply_route`. Nothing changes in the config.
    pub fn find_route(&mut self) {
        self.route = None;
        let (entry, config) = (self.entry, self.config.clone());
        self.route_job = Some(Job::spawn(move |_| {
            let refused = |e: ConfigError| (e.key(), e.detail().to_string());
            let Some((found, routes)) = sim_components::route::reroute_cycle(entry, &config).map_err(refused)? else {
                return Ok(None);
            };
            let resolved = sim_components::catalog::resolve(entry, &found).map_err(refused)?;
            let machine = (entry.build)(&resolved).map_err(refused)?;
            let segments = found.array("cycle.segment").map_err(refused)?.clone();
            let targets: Vec<Vec<f64>> = segments
                .iter()
                .filter_map(|s| s.get("target")?.as_array()?.iter().map(Value::as_float).collect())
                .collect();
            // The lines through the via points, each piece of them in steps along the axes, as the scene draws the tool.
            let lines = routes
                .iter()
                .map(|r| {
                    let from = targets[(r.segment + targets.len() - 1) % targets.len()].clone();
                    let corners: Vec<&Vec<f64>> =
                        std::iter::once(&from).chain(&r.via).chain(std::iter::once(&targets[r.segment])).collect();
                    corners
                        .windows(2)
                        .flat_map(|w| {
                            (0..=ROUTE_STEPS).map(|k| {
                                let t = k as f64 / ROUTE_STEPS as f64;
                                let pose: Vec<f64> = w[0].iter().zip(w[1]).map(|(a, b)| a + (b - a) * t).collect();
                                machine.scene_point(&pose)
                            })
                        })
                        .collect::<Option<Vec<_>>>()
                        .ok_or(("error-pick-no-mapping", String::new()))
                })
                .collect::<Result<Vec<_>, _>>()?;
            Ok(Some(RoutePreview { segments, moved: routes.iter().map(|r| r.segment).collect(), lines }))
        }));
    }

    /// Makes the way round found by `find_route` the cycle's: one undo step.
    pub fn apply_route(&mut self) {
        if let Some(route) = self.route.take() {
            self.write_segments(route.segments, None);
        }
    }

    /// Adds a segment to the cycle that goes to `pose`, no dwell, with the payload of the segment it follows: after
    /// segment `after`, or at the end (the way round from the last to the first is the one the cycle takes already).
    /// One undo step.
    pub fn add_waypoint(&mut self, pose: Vec<f64>, after: Option<usize>) {
        let Ok(mut segments) = self.config.array("cycle.segment").cloned() else { return };
        let at = after.map_or(segments.len(), |i| (i + 1).min(segments.len()));
        let payload = at
            .checked_sub(1)
            .and_then(|i| segments.get(i))
            .and_then(|s| s.get("payload"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let mut table = toml::Table::new();
        table.insert("target".into(), Value::Array(pose.into_iter().map(Value::Float).collect()));
        table.insert("dwell_s".into(), Value::Float(0.0));
        table.insert("payload".into(), Value::Boolean(payload));
        segments.insert(at, Value::Table(table));
        self.write_segments(segments, None);
    }

    /// Moves target `i` of the cycle to the pose that puts the tool on the ray of the pointer, as a drag in the view
    /// goes on: the drag's edits are one undo step, and a ray no pose meets leaves the target where it was, without a
    /// message every frame.
    pub fn move_waypoint(&mut self, i: usize, origin: [f64; 3], direction: [f64; 3]) {
        let Ok(mut segments) = self.config.array("cycle.segment").cloned() else { return };
        let Some(seed) = self.waypoints().get(i).cloned() else { return };
        let found = self.with_machine(|m| sim_components::pick::pose_on_ray(m, origin, direction, &seed));
        if let (Some(Ok(pose)), Some(Value::Table(segment))) = (found, segments.get_mut(i)) {
            segment.insert("target".into(), Value::Array(pose.into_iter().map(Value::Float).collect()));
            self.write_segments(segments, Some(&format!("cycle.segment.{i}.target")));
        }
    }

    /// Takes segment `i` out of the cycle, one undo step.
    pub fn remove_waypoint(&mut self, i: usize) {
        let Ok(mut segments) = self.config.array("cycle.segment").cloned() else { return };
        if i < segments.len() {
            segments.remove(i);
            self.write_segments(segments, None);
        }
    }

    /// Makes `segments` the cycle's; `same` names the edit a drag repeats, which is then one step to undo.
    pub fn write_segments(&mut self, segments: Vec<Value>, same: Option<&str>) {
        let segments = Value::Array(segments);
        self.change(same, |entry, config| sim_components::set_config(entry, config, "cycle.segment", segments));
    }

    /// A new obstacle, a cube of `NEW_OBSTACLE_M` beside where the tool is now (0.3 m along the view's x), named after
    /// the ones there.
    pub fn add_obstacle(&mut self) {
        let mut list = self.obstacle_list();
        let name = (list.len() + 1..).map(|n| format!("obstacle-{n}")).find(|n| list.iter().all(|o| &o.name != n));
        let tool = self.scene.tool.unwrap_or([0.0; 3]);
        list.push(ObstacleEntry {
            name: name.unwrap_or_default(),
            centre: [tool[0] + 0.3, tool[1], tool[2]],
            size: [NEW_OBSTACLE_M; 3],
            rest: Default::default(),
        });
        self.write_obstacles(&list, false);
    }

    /// Notes `before` as the state an edit leaves, for `undo`; `same` names the value the edit changed, where
    /// repeated edits of it are one step. An edit that changed nothing is none.
    fn record_edit(&mut self, before: Config, same: Option<&str>) {
        let now = std::time::Instant::now();
        let repeated = same.is_some_and(|path| {
            self.last_edit.as_ref().is_some_and(|(last, at)| last == path && now.duration_since(*at) < SAME_EDIT)
        });
        self.last_edit = same.map(|path| (path.to_string(), now));
        if before == self.config || repeated {
            return;
        }
        self.redone.clear();
        self.undone.push(before);
        if self.undone.len() > UNDO_STEPS {
            self.undone.remove(0);
        }
    }

    pub fn can_undo(&self) -> bool {
        !self.undone.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redone.is_empty()
    }

    /// Takes the last edit of the config back, and applies the config to the running simulation.
    pub fn undo(&mut self) {
        self.step_history(true);
    }

    /// Does the edit again that `undo` took back.
    pub fn redo(&mut self) {
        self.step_history(false);
    }

    fn step_history(&mut self, back: bool) {
        if self.opening.is_some() {
            return self.say(("ui-opening-edit", String::new()));
        }
        // A state equal to the present one (an edit the simulation refused and rolled back) is no step.
        while let Some(state) = if back { self.undone.pop() } else { self.redone.pop() } {
            if state == self.config {
                continue;
            }
            let from = self.config.replace(state);
            let to = if back { &mut self.redone } else { &mut self.undone };
            to.push(from);
            self.last_edit = None;
            self.reconfigure();
            self.show_parts();
            return;
        }
    }

    /// Applies one `path = value` (TOML value) to the config and the running simulation, as `sim-cli --set` does:
    /// a key the config does not have, a value of another type or text that is no assignment is refused with the
    /// CLI's message; a value the simulation refuses (outside a bound) comes back with `poll`, as with any edit.
    pub fn set_value(&mut self, assignment: &str) {
        match numbers::assignment(assignment) {
            Ok(assignment) => {
                self.change(None, |entry, config| sim_components::set_config_text(entry, config, &assignment))
            }
            Err(number) => self.say(("ui-number-refused", number)),
        }
    }

    /// `sim-app --set path=value`, each in turn, before the window opens: the machine restarts with them, and a
    /// saved file still has the comments and order of the one read. The first refusal is returned, with nothing
    /// applied.
    pub fn set_at_start(&mut self, assignments: &[String]) -> Result<(), Message> {
        if assignments.is_empty() {
            return Ok(());
        }
        let refused = |e: ConfigError| (e.key(), e.detail().to_string());
        let mut config = self.config.clone();
        for assignment in assignments {
            sim_components::set_config_text(self.entry, &mut config, assignment).map_err(refused)?;
        }
        let fresh = Self::with_config(self.entry, self.lang, config, self.config_text.clone()).map_err(refused)?;
        let (file, opened) = (self.inputs.config_file.clone(), self.file.clone());
        let amplitude = default_sweep_amplitude(self.entry, &self.config).ok();
        self.restart(fresh, amplitude);
        (self.inputs.config_file, self.file) = (file, opened);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::tests::until;
    use sim_components::set_config_text;

    /// A drag sends an edit a frame, and the simulation applies the newest of those that wait: the model still knows which
    /// config it has, an edit that changes nothing asks nothing of it, and one refused leaves the last one taken.
    #[test]
    fn a_drags_edits_end_in_the_newest_and_a_refused_one_goes_back_to_it() {
        let mut model = Model::new(MACHINES[0], "en");
        let path = "drive.peak_torque_nm";
        let torque = |config: &Config| config.f64(path).unwrap();
        let was = torque(&model.config);
        model.set_param(path, Value::Float(was));
        assert!(model.sent.is_empty() && !model.can_undo(), "nothing changed");
        for i in 1..=50 {
            model.set_param(path, Value::Float(was - 0.001 * f64::from(i)));
        }
        until(&mut model, "the drag taken", |m| m.sent.is_empty());
        assert_eq!((torque(&model.accepted), torque(&model.config)), (was - 0.05, was - 0.05), "{:?}", model.messages);
        let told = model.messages.len();
        model.set_param(path, Value::Float(was - 0.1));
        model.set_param(path, Value::Float(-1.0));
        until(&mut model, "the refusal", |m| m.sent.is_empty());
        assert_eq!((torque(&model.accepted), torque(&model.config)), (was - 0.1, was - 0.1));
        assert_eq!(model.messages.len(), told + 1, "{:?}", model.messages);
    }

    /// An edit does not build the machine, which takes a window several frames: not for a key the config has not got yet
    /// either (a part of a kind it named none of, taken over from a search). A motor's own table asks the machine.
    #[test]
    fn a_key_is_added_without_building_the_machine() {
        let entry = MachineEntry { build: |_| panic!("the machine is built"), ..*MACHINES[0] };
        let mut config = entry.config();
        for key in PARTS {
            set_config_text(&entry, &mut config, &format!("parts.{key} = \"named\"")).unwrap();
            assert_eq!(config.get(&format!("parts.{key}")).unwrap().as_str(), Some("named"));
        }
        sim_components::set_config(&entry, &mut config, "fault", Value::Array(Vec::new())).unwrap();
    }
}
