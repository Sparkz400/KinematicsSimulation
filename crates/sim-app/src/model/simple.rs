//! The simple mode's side of the model: the sliders and faults of the config shown, "Start" and "Make it work"
//! (`crate::simple` has the rules, `ui/simple.rs` the look). It edits the same config as the expert's panels do, with
//! the same undo.

use super::*;
use crate::simple::{
    Dial, Figures, Fix, Light, Offer, Step, advice, decimal, has_room, light, make_it_work, sentences, undone,
};

/// What the simple mode shows of a config, worked out when the config changes (`Model::refresh_simple`).
pub struct Shown {
    config: Config,
    pub offer: Offer,
    pub dials: Vec<Dial>,
    /// Per fault of `offer.faults`, whether the config has it.
    pub broken: Vec<bool>,
    /// What the config holds that the sliders and faults do not show, by its labels.
    pub hidden: Vec<String>,
}

#[derive(Default)]
pub struct Simple {
    pub shown: Option<Shown>,
    job: Option<(Config, Job<Fix>)>,
    /// The last setting "Make it work" found, while the config is that setting.
    pub fixed: Option<Fix>,
    /// The config changed by a slider, a fault button or "Make it work", which bring in nothing that is not shown.
    own: bool,
    /// The config "Start" was last pressed for.
    started: Option<Config>,
    /// A setting was found and put into the config: the window starts the machine anew with it.
    pub start_again: bool,
    /// What "Make it work" answered where it changed nothing, and the config it said that of.
    no_fix: Option<(Config, Message)>,
    /// The simulation refused the last change, and the config is back at what it was before.
    pub refused: bool,
}

/// Where the result of the simple mode stands.
pub enum Outcome {
    /// Not started yet, or the settings have changed since.
    None,
    Changed,
    Running,
    /// Started, but there is no result: stopped, or it could not be worked out.
    Failed,
    Done(Verdicts),
}

/// A result in plain words.
pub struct Verdicts {
    pub light: Light,
    pub sentences: Vec<String>,
    /// The failing checks by their expert names, each with value and limit.
    pub technical: Vec<String>,
    /// Some limits judged against are estimates, not a maker's figures.
    pub estimates: bool,
    /// `None` where the machine does not do its task (red, or a fault is on): nobody gets these parts an hour.
    pub figures: Option<Figures>,
}

impl Model {
    /// The simple mode shown in place of the expert's panels, or left (`on` false): the machine runs in real time and is
    /// drawn as it is there, where only the expert's panels have the speed and the exaggeration. A machine still as it
    /// is shipped starts where the simple mode has it (`Offer::start`), one step to undo.
    pub fn show_simple(&mut self, on: bool) {
        self.pace_of_view(on);
        if on && self.config == self.entry.config() {
            match Offer::of(self.entry).start(self.entry) {
                Ok(start) if start != self.config => {
                    let before = std::mem::replace(&mut self.config, start);
                    // Nothing of the user's: no work to save.
                    self.clean = self.config.clone();
                    self.record_edit(before, None);
                    self.reconfigure();
                }
                Ok(_) => {}
                Err(e) => self.say((e.key(), e.detail().into())),
            }
        }
    }

    pub(super) fn pace_of_view(&mut self, simple: bool) {
        let (speed, exaggeration) = if simple { (1.0, 1.0) } else { (self.speed, self.exaggeration) };
        self.session.send(Request::Speed(speed));
        self.session.send(Request::Exaggeration(exaggeration));
    }

    /// Works out what the simple mode shows, where the config has changed since, and takes in what "Make it work" found:
    /// only here, so that it never changes the config under the expert's panels.
    pub fn refresh_simple(&mut self) {
        self.poll_simple();
        if self.simple.fixed.as_ref().is_some_and(|fix| fix.config != self.config) {
            self.simple.fixed = None;
        }
        if self.simple.shown.as_ref().is_some_and(|shown| shown.config == self.config) {
            self.simple.own = false;
            return;
        }
        let offer = Offer::of(self.entry);
        let own = std::mem::take(&mut self.simple.own);
        let hidden = match self.simple.shown.take() {
            Some(shown) if own => shown.hidden,
            _ => offer.hidden(self.entry, &self.config).iter().map(|path| self.param_label(path)).collect(),
        };
        self.simple.shown = Some(Shown {
            dials: offer.dials(self.entry, &self.config),
            broken: offer.broken(&self.config),
            config: self.config.clone(),
            offer,
            hidden,
        });
    }

    /// The config is no file's and differs from the machine's only by the sliders and faults shown: no work to save, only
    /// what they do not show is asked about.
    pub fn only_sliders(&self) -> bool {
        self.file.is_empty() && self.simple.shown.as_ref().is_some_and(|s| s.hidden.is_empty())
    }

    /// Slider `i` of the offer at `value`; a drag is one step to undo.
    pub fn set_dial(&mut self, i: usize, value: f64) {
        let Some(shown) = &self.simple.shown else { return };
        self.simple.refused = false;
        match shown.offer.set(self.entry, &self.config, i, value) {
            Ok(next) => {
                let before = std::mem::replace(&mut self.config, next);
                self.simple.own = true;
                self.record_edit(before, Some(&format!("simple.{i}")));
                self.reconfigure();
            }
            Err(_) => self.simple.refused = true,
        }
    }

    /// Fault `i` of the offer put in, or taken out again.
    pub fn set_broken(&mut self, i: usize, broken: bool) {
        let Some((part, kind)) = self.simple.shown.as_ref().and_then(|s| s.offer.faults.get(i).cloned()) else {
            return;
        };
        (self.simple.own, self.simple.refused) = (true, false);
        if broken {
            self.add_fault(&part, &kind);
        } else if let Some(at) = self.fault_list().iter().position(|f| f.part == part && f.kind == kind) {
            self.remove_fault(at);
        }
    }

    /// Starts the machine anew from its start position with the config as it is, runs its cycle, and judges it in the
    /// background. (An enable and a start on the running machine would not do: it is busy, or stands where a fault
    /// left it.)
    pub fn start_simple(&mut self) {
        (self.simple.start_again, self.simple.refused) = (false, false);
        self.analysis_jobs.retain(|(kind, ..)| *kind != Analysis::Cycle);
        self.simple.started = Some(self.config.clone());
        match Session::start(self.entry, &self.config) {
            Ok(session) => {
                if session.signals.len() != self.session.signals.len() {
                    self.scopes = scopes_for(&session.signals);
                }
                self.session = session;
            }
            Err(e) => return self.say((e.key(), e.detail().into())),
        }
        (self.accepted, self.ended) = (self.config.clone(), false);
        self.sent.clear();
        (self.history, self.frozen, self.trail) = (History::new(HISTORY), None, None);
        self.set_paused(false);
        self.pace_of_view(true);
        self.command(Command::StartCycle);
        // The error bands are the expert's: many more runs than a first look needs.
        let bands = std::mem::take(&mut self.inputs.bands);
        self.run_analysis(Analysis::Cycle);
        self.inputs.bands = bands;
    }

    /// Looks for a setting that passes every check, in the background (`simple::make_it_work`).
    pub fn make_it_work(&mut self) {
        let (entry, config, offer) = (self.entry, self.config.clone(), Offer::of(self.entry));
        let started = config.clone();
        self.simple.no_fix = None;
        let job = Job::spawn(move |progress| make_it_work(entry, &config, &offer, progress));
        self.simple.job = Some((started, job));
    }

    pub(super) fn fix_progress(&self) -> Option<Arc<Progress>> {
        self.simple.job.as_ref().map(|(_, job)| job.progress.clone())
    }

    /// Takes in the setting "Make it work" found: one step to undo.
    fn poll_simple(&mut self) {
        let Some((config, result)) = self.simple.job.as_ref().and_then(|(c, job)| Some((c.clone(), answer(job)?)))
        else {
            return;
        };
        self.simple.job = None;
        let answer = match result {
            Ok(_) if config != self.config => ("simple-fix-stale", String::new()),
            Ok(fix) => {
                let before = std::mem::replace(&mut self.config, fix.config.clone());
                self.simple.own = true;
                self.record_edit(before, None);
                self.reconfigure();
                self.show_parts();
                (self.simple.fixed, self.simple.start_again) = (Some(fix), true);
                return;
            }
            Err(message) if message.0 == "simple-fix-none" => message,
            Err(("ui-job-cancelled", _)) => ("simple-fix-stopped", String::new()),
            Err(_) => ("simple-fix-not-possible", String::new()),
        };
        self.simple.no_fix = Some((self.config.clone(), answer));
    }

    /// What "Make it work" said of the config as it is where it changed nothing, and what to change instead.
    pub fn no_fix(&self) -> Option<Vec<String>> {
        let (_, (key, check)) = self.simple.no_fix.as_ref().filter(|(config, _)| *config == self.config)?;
        let left = if check.is_empty() { String::new() } else { self.tr.tr(&format!("simple-check-{check}")).into() };
        let mut lines = vec![self.tr.tr_arg(key, &left)];
        // The time is no way out: the search went through it.
        let free = |d: &&Dial| d.kind != "time" && has_room(d);
        let kinds: Vec<&str> =
            self.simple.shown.iter().flat_map(|s| &s.dials).filter(free).map(|d| d.kind.as_str()).collect();
        if let Some(class) = advice(check, &kinds).filter(|_| !check.is_empty()) {
            lines.push(self.tr.tr(&format!("simple-advice-{class}")).into());
        } else if ["simple-fix-none", "simple-fix-not-possible"].contains(key) && !kinds.is_empty() {
            let names: Vec<String> =
                kinds.iter().map(|kind| self.tr.tr(&format!("simple-slider-{kind}")).into()).collect();
            lines.push(self.tr.tr_arg("simple-advice-sliders", &names.join(", ")));
        }
        Some(lines)
    }

    /// The result to show: only ever that of the config as it is.
    pub fn outcome(&self) -> Outcome {
        if self.running(Analysis::Cycle) {
            return Outcome::Running;
        }
        let Some((load, verdicts, _)) = self.cycle_report.as_ref().filter(|_| !self.outdated(Analysis::Cycle)) else {
            return match &self.simple.started {
                Some(config) if *config == self.config => Outcome::Failed,
                Some(_) => Outcome::Changed,
                None => Outcome::None,
            };
        };
        use sim_components::marks::{NotJudged, Source};
        let marks = self.cycle_marks.as_ref();
        let gaps = marks.map(|m| m.not_judged.iter().filter(|n| NotJudged::is_gap(n)).count());
        let shown = self.simple.shown.as_ref();
        let faulty = self.config.array("fault").is_ok_and(|list| !list.is_empty());
        let broken: Vec<(String, String)> = shown.map_or(Vec::new(), |s| {
            s.offer.faults.iter().zip(&s.broken).filter(|(_, on)| **on).map(|(fault, _)| fault.clone()).collect()
        });
        let at_bounds = marks.map_or(0, |m| m.counts.fail_within_bounds);
        let judged = light(verdicts, load.tripped, gaps, at_bounds, faulty);
        let light = if broken.iter().any(undone) { Light::Red } else { judged };
        let kinds: Vec<&str> =
            shown.iter().flat_map(|s| &s.dials).filter(|d| has_room(d)).map(|d| d.kind.as_str()).collect();
        let technical = verdicts.iter().filter(|v| !v.ok).map(|v| {
            let (value, limit) = short_pair(v.value, v.limit, v.ok);
            format!("{}: {value} / {limit}", self.tr.tr(&self.check_key(v.check, v.motor)))
        });
        Outcome::Done(Verdicts {
            light,
            sentences: sentences(&self.tr, light, verdicts, gaps, &kinds, &broken, faulty),
            technical: technical.collect(),
            estimates: marks.is_some_and(|m| {
                m.sources.iter().any(|s| matches!(s, Source::NotStated | Source::Estimate | Source::Placeholder))
            }),
            figures: (light != Light::Red && !faulty)
                .then(|| Figures::of(&self.config, load, verdicts, shown.map_or(0.0, |s| s.offer.parts))),
        })
    }

    /// What "Make it work" changed, a sentence each.
    pub fn fix_steps(&self, fix: &Fix) -> Vec<String> {
        let seconds = |s: f64| decimal(&self.tr, s, 2);
        let step = |step: &Step| match step {
            Step::Repaired(faults) => {
                let names: Vec<String> =
                    faults.iter().map(|f| self.tr.tr(&crate::simple::fault_key(f)).to_string()).collect();
                self.tr.tr_arg("simple-fixed-repaired", &names.join(", "))
            }
            Step::Motor(article) => self.tr.tr_arg("simple-fixed-motor", article),
            Step::Tuned => self.tr.tr("simple-fixed-tuned").to_string(),
            Step::Time(from, to) => {
                self.tr.tr_arg("simple-fixed-time", &format!("{} → {}", seconds(*from), seconds(*to)))
            }
        };
        fix.steps.iter().map(step).collect()
    }
}
