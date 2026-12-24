//! What a picture or a film of the 3D view takes of the model: enough of it to draw the same machine in an app of its own,
//! while this one goes on (`shoot`).

use super::*;
use crate::session::Driver;

/// A copy of what the view shows of a model.
pub struct Sitting {
    entry: &'static MachineEntry,
    lang: &'static str,
    config: Config,
    file: String,
    units: Units,
    exaggeration: f64,
    window_s: f64,
    history: History,
    scene: Scene,
    cycle_report: Option<(CycleLoad, Vec<Verdict>, Curves)>,
    route: Option<RoutePreview>,
    path_run: Option<Arc<PathRun>>,
    trail: Option<Vec<[f64; 3]>>,
    inputs: Inputs,
    recorded: Option<crate::line::Recorded>,
    line_shown: bool,
    cad: Option<crate::cad::CadWork>,
    cad_shown: bool,
}

impl Model {
    pub fn sitting(&self) -> Sitting {
        let views = &self.views;
        Sitting {
            entry: self.entry,
            lang: self.lang,
            config: (*self.config).clone(),
            file: self.file.clone(),
            units: self.units,
            exaggeration: self.exaggeration,
            window_s: self.window_s,
            history: self.history.clone(),
            scene: self.scene.clone(),
            cycle_report: self.cycle_report.clone(),
            route: self.route.clone(),
            path_run: self.path_run.clone(),
            trail: self.trail.clone(),
            inputs: self.inputs.clone(),
            recorded: views.recorded.clone().filter(|_| views.line_shown),
            line_shown: views.line_shown,
            cad: views.cad.clone().filter(|_| views.cad_shown),
            cad_shown: views.cad_shown,
        }
    }

    /// The model again, whose simulation goes only as far as the driver is told to, from its start.
    pub fn of_sitting(of: Sitting) -> Result<(Self, Driver), Message> {
        let (session, driver) = Session::driven(of.entry, &of.config).map_err(refusal)?;
        let mut model = Self::with_session(of.entry, of.lang, of.config, String::new(), session).map_err(refusal)?;
        model.file = of.file;
        (model.units, model.exaggeration, model.window_s) = (of.units, of.exaggeration, of.window_s);
        (model.history, model.scene, model.paused) = (of.history, of.scene, true);
        (model.cycle_report, model.route) = (of.cycle_report, of.route);
        (model.path_run, model.trail, model.inputs) = (of.path_run, of.trail, of.inputs);
        (model.views.recorded, model.views.line_shown) = (of.recorded, of.line_shown);
        (model.views.cad, model.views.cad_shown) = (of.cad, of.cad_shown);
        Ok((model, driver))
    }

    /// Sets the machine going as a film shows it, from its start: on the path that was run, else on its cycle.
    pub fn perform(&mut self) {
        self.history = History::new(HISTORY);
        self.command(match &self.path_run {
            Some(run) => Command::Trajectory(run.points.clone()),
            None => Command::StartCycle,
        });
    }

    /// How long that takes, s, where it is known: the path's length, or once through the cycle.
    pub fn performance_s(&self) -> Option<f64> {
        if let Some(line) = self.views.recorded.as_ref().filter(|_| self.views.line_shown) {
            return Some(line.length());
        }
        let path = self.path_run.as_ref().and_then(|run| run.points.last()).map(|(end, _)| *end);
        path.or_else(|| self.segment_times().map(|(times, _)| times.iter().sum()).filter(|s| *s > 0.0))
    }
}
