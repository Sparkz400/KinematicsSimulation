//! The simple mode's side of the model: the sliders and faults of the config shown, "Start" and "Make it work"
//! (`crate::simple` has the rules, `ui/simple.rs` the look). It edits the same config as the expert's panels do, with
//! the same undo.

use super::*;
use crate::simple::{Dial, Figures, Fix, Light, Offer, Room, Step, decimal, light, make_it_work, planned, sentences};

/// What the simple mode shows of a config, worked out when the config changes (`Model::refresh_simple`).
pub struct Shown {
    config: Config,
    pub offer: Offer,
    pub dials: Vec<Dial>,
    /// Per fault of `offer.faults`, whether the config has it.
    pub broken: Vec<bool>,
    /// What the config holds that the sliders and faults do not show, by its labels.
    pub hidden: Vec<String>,
    /// The time of a cycle the machine moves, s.
    moving_s: f64,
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
    pub figures: Figures,
}

impl Model {
    /// Works out what the simple mode shows, where the config has changed since.
    pub fn refresh_simple(&mut self) {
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
            moving_s: planned(self.entry, &self.config).map_or(0.0, |(_, moving)| moving),
            config: self.config.clone(),
            offer,
            hidden,
        });
    }

    /// Slider `i` of the offer at `value`; a drag is one step to undo.
    pub fn set_dial(&mut self, i: usize, value: f64) {
        let Some(shown) = &self.simple.shown else { return };
        match shown.offer.set(self.entry, &self.config, i, value) {
            Ok(next) => {
                let before = std::mem::replace(&mut self.config, next);
                self.simple.own = true;
                self.record_edit(before, Some(&format!("simple.{i}")));
                self.reconfigure();
            }
            Err(e) => self.say((e.key(), e.detail().into())),
        }
    }

    /// Fault `i` of the offer put in, or taken out again.
    pub fn set_broken(&mut self, i: usize, broken: bool) {
        let Some((part, kind)) = self.simple.shown.as_ref().and_then(|s| s.offer.faults.get(i).cloned()) else {
            return;
        };
        self.simple.own = true;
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
        self.simple.start_again = false;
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
        self.set_speed(self.speed);
        self.set_exaggeration(self.exaggeration);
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
        let job = Job::spawn(move |progress| make_it_work(entry, &config, &offer, progress));
        self.simple.job = Some((started, job));
    }

    pub(super) fn fix_progress(&self) -> Option<Arc<Progress>> {
        self.simple.job.as_ref().map(|(_, job)| job.progress.clone())
    }

    /// Takes in the setting "Make it work" found: one step to undo.
    pub(super) fn poll_simple(&mut self) {
        let Some((config, result)) = self.simple.job.as_ref().and_then(|(c, job)| Some((c.clone(), answer(job)?)))
        else {
            return;
        };
        self.simple.job = None;
        match result {
            Ok(_) if config != self.config => self.say(("ui-analysis-stale", String::new())),
            Ok(fix) => {
                let before = std::mem::replace(&mut self.config, fix.config.clone());
                self.simple.own = true;
                self.record_edit(before, None);
                self.reconfigure();
                self.show_parts();
                (self.simple.fixed, self.simple.start_again) = (Some(fix), true);
            }
            Err(message) => self.say(message),
        }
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
        let broken = shown.is_some_and(|s| s.broken.contains(&true));
        let at_bounds = marks.map_or(0, |m| m.counts.fail_within_bounds);
        let light = light(verdicts, load.tripped, gaps, at_bounds, broken);
        let has = |kind: &str| shown.is_some_and(|s| s.dials.iter().any(|d| d.kind == kind));
        let room = Room {
            lighter: has("weight"),
            slower: has("time"),
            pause: has("pause"),
            broken,
            moving_s: shown.map_or(0.0, |s| s.moving_s),
        };
        let technical = verdicts.iter().filter(|v| !v.ok).map(|v| {
            let (value, limit) = short_pair(v.value, v.limit, v.ok);
            format!("{}: {value} / {limit}", self.tr.tr(&self.check_key(v.check, v.motor)))
        });
        Outcome::Done(Verdicts {
            light,
            sentences: sentences(&self.tr, light, verdicts, gaps, room),
            technical: technical.collect(),
            estimates: marks.is_some_and(|m| {
                m.sources.iter().any(|s| matches!(s, Source::NotStated | Source::Estimate | Source::Placeholder))
            }),
            figures: Figures::of(&self.config, load, shown.map_or(0.0, |s| s.offer.parts)),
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
