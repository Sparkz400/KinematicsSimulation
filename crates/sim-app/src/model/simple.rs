//! The simple mode's side of the model: the sliders and faults of the config shown, "Start" and "Make it work"
//! (`crate::simple` has the rules, `ui/simple.rs` the look). It edits the same config as the expert's panels do, with
//! the same undo.

use super::*;
use crate::simple::{
    Dial, Figures, Fix, Light, Offer, Step, advice, decimal, has_room, light, make_it_work, sentences, undone,
};

/// What the simple mode shows of a config, worked out when the config changes (`Model::refresh_simple`).
pub struct Shown {
    /// The version of the config shown (`Edited::version`).
    version: u64,
    pub offer: Offer,
    pub dials: Vec<Dial>,
    /// Per fault of `offer.faults`, whether the config has it.
    pub broken: Vec<bool>,
    /// What the config holds that the sliders and faults do not show, by its labels.
    pub hidden: Vec<String>,
}

/// The load and checks of the first pass of the cycle being worked out, once it has run.
pub(super) type Rough = Arc<Mutex<Option<(CycleLoad, Vec<Verdict>)>>>;

/// "Make it work" on its way.
struct Search {
    /// The config it looks for a setting of; once a first setting was found and taken in (`told`), that one.
    of: Config,
    job: Job<Fix>,
    first: Arc<Mutex<Option<Fix>>>,
    told: bool,
}

#[derive(Default)]
pub struct Simple {
    pub shown: Option<Shown>,
    search: Option<Search>,
    pub(super) rough: Rough,
    /// The last setting "Make it work" found, while the config is that setting.
    pub fixed: Option<Fix>,
    /// What `Shown` is made of (the config's version, the sliders, what they do not show), and up to which version only a
    /// slider, a fault button or "Make it work" changed the config, which bring in nothing that is not shown.
    work: Kept<u64, (u64, Vec<Dial>, Vec<String>)>,
    own: u64,
    /// The slider moved last and its value, and the config with the one before being worked out, for which version of the
    /// config, since when.
    wanted: Option<(usize, f64)>,
    #[allow(clippy::type_complexity)]
    dial: Option<(u64, usize, Job<Config>, std::time::Instant)>,
    /// The config "Start" was last pressed for.
    started: Option<Config>,
    /// A setting was found and put into the config: the window starts the machine anew with it.
    pub start_again: bool,
    /// What "Make it work" answered where it changed nothing, and the config it said that of.
    no_fix: Option<(Config, Message)>,
    /// The simulation refused the last change, and the config is back at what it was before.
    pub refused: bool,
}

impl Simple {
    /// Since when the background has been at work for the sliders.
    pub(super) fn since(&self) -> Option<std::time::Instant> {
        self.work.since().into_iter().chain(self.dial.as_ref().map(|d| d.3)).min()
    }
}

/// Where the result of the simple mode stands.
pub enum Outcome {
    /// Not started yet, or the settings have changed since.
    None,
    Changed,
    Running,
    /// Still running, and what the first pass showed: from a cold start, before the machine has settled into its cycle. Never
    /// green.
    Rough(Verdicts),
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
                    // Nothing of the user's: no work to save.
                    self.clean = start.clone();
                    self.edit(start, None);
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
        self.poll_dial();
        if self.simple.fixed.as_ref().is_some_and(|fix| fix.config != self.config) {
            self.simple.fixed = None;
        }
        let (entry, version) = (self.entry, self.config.version());
        if self.simple.shown.as_ref().is_some_and(|shown| shown.version == version) {
            return;
        }
        let config = &self.config;
        let work = self.simple.work.get(version, || {
            let config = (**config).clone();
            move || {
                let offer = Offer::of(entry);
                (version, offer.dials(entry, &config), offer.hidden(entry, &config))
            }
        });
        let Some((version, dials, hidden)) = work.cloned() else { return };
        if self.simple.shown.as_ref().is_some_and(|shown| shown.version == version) {
            return;
        }
        let offer = Offer::of(entry);
        let hidden = match self.simple.shown.take() {
            Some(shown) if version <= self.simple.own => shown.hidden,
            _ => {
                self.simple.own = version;
                hidden.iter().map(|path| self.param_label(path)).collect()
            }
        };
        self.simple.shown = Some(Shown { version, dials, broken: offer.broken(&self.config), offer, hidden });
    }

    /// The config was changed by the simple mode itself, from `before`.
    fn own_edit(&mut self, before: u64) {
        if before <= self.simple.own {
            self.simple.own = self.config.version();
        }
    }

    /// The config is no file's and differs from the machine's only by the sliders and faults shown: no work to save, only
    /// what they do not show is asked about.
    pub fn only_sliders(&self) -> bool {
        self.file.is_empty() && self.simple.shown.as_ref().is_some_and(|s| s.hidden.is_empty())
    }

    /// Slider `i` of the offer at `value`; a drag is one step to undo.
    pub fn set_dial(&mut self, i: usize, value: f64) {
        self.simple.refused = false;
        self.simple.wanted = Some((i, value));
        self.poll_dial();
    }

    /// Takes in the config with the slider moved, and works out the next where it has moved on. One worked out from a
    /// config changed since is dropped.
    fn poll_dial(&mut self) {
        // No edit is taken while something is being opened (`edit`): the slider's waits.
        while self.opening.is_none() {
            let found = self.simple.dial.as_ref().and_then(|(of, i, job, _)| Some((*of, *i, answer(job)?)));
            if let Some((of, i, found)) = found {
                self.simple.dial = None;
                match found {
                    Ok(next) if of == self.config.version() => {
                        self.edit(next, Some(&format!("simple.{i}")));
                        self.own_edit(of);
                    }
                    Ok(_) => {}
                    Err(_) => self.simple.refused = true,
                }
            }
            if self.simple.dial.is_some() {
                return;
            }
            let (Some((i, value)), Some(shown)) = (self.simple.wanted.take(), &self.simple.shown) else { return };
            let (entry, config, offer) = (self.entry, self.config.clone(), shown.offer.clone());
            let job = Job::soon(move |_| offer.set(entry, &config, i, value).map_err(refusal));
            self.simple.dial = Some((self.config.version(), i, job, std::time::Instant::now()));
        }
    }

    /// Fault `i` of the offer put in, or taken out again.
    pub fn set_broken(&mut self, i: usize, broken: bool) {
        let Some((part, kind)) = self.simple.shown.as_ref().and_then(|s| s.offer.faults.get(i).cloned()) else {
            return;
        };
        self.simple.refused = false;
        let before = self.config.version();
        if broken {
            self.add_fault(&part, &kind);
        } else if let Some(at) = self.fault_list().iter().position(|f| f.part == part && f.kind == kind) {
            self.remove_fault(at);
        }
        self.own_edit(before);
    }

    /// Starts the machine anew from its start position with the config as it is, runs its cycle, and judges it in the
    /// background. (An enable and a start on the running machine would not do: it is busy, or stands where a fault
    /// left it.)
    pub fn start_simple(&mut self) {
        // Another machine on its way is the one to start, once it is there.
        if self.machine_leaves() {
            return;
        }
        (self.simple.start_again, self.simple.refused) = (false, false);
        self.analysis_jobs.retain(|(kind, ..)| *kind != Analysis::Cycle);
        self.simple.started = Some(self.config.clone());
        let (entry, config) = (self.entry, self.config.clone());
        let started = config.clone();
        let start = move || Session::start(entry, &config).map_err(refusal);
        self.open(Opened::Start, start, move |model, session| {
            let session = match session {
                Ok(session) => session,
                Err(message) => {
                    model.say(message);
                    return false;
                }
            };
            if session.signals.len() != model.session.signals.len() {
                model.scopes = scopes_for(&session.signals);
            }
            model.session = session;
            model.config.replace(started.clone());
            (model.accepted, model.ended) = (started, false);
            model.sent.clear();
            (model.history, model.frozen, model.trail) = (History::new(HISTORY), None, None);
            model.set_paused(false);
            model.pace_of_view(true);
            model.command(Command::StartCycle);
            // The error bands and the numerical error are the expert's: many more runs than a first look needs.
            let more = (model.inputs.bands, model.inputs.numerics);
            (model.inputs.bands, model.inputs.numerics) = (false, false);
            model.run_analysis(Analysis::Cycle);
            (model.inputs.bands, model.inputs.numerics) = more;
            true
        });
    }

    /// Looks for a setting that passes every check, in the background (`simple::make_it_work`).
    pub fn make_it_work(&mut self) {
        let (entry, config, offer) = (self.entry, self.config.clone(), Offer::of(self.entry));
        let started = config.clone();
        self.simple.no_fix = None;
        let first = Arc::new(Mutex::new(None));
        let slot = first.clone();
        let tell = move |fix| {
            if let Ok(mut slot) = slot.lock() {
                *slot = Some(fix);
            }
        };
        let job = Job::spawn(move |_| make_it_work(entry, &config, &offer, &tell));
        self.simple.search = Some(Search { of: started, job, first, told: false });
    }

    pub(super) fn fix_progress(&self) -> Option<Arc<Progress>> {
        self.simple.search.as_ref().map(|search| search.job.progress.clone())
    }

    /// "Make it work" has put a setting that works into the config and looks for a better one.
    pub fn refining(&self) -> bool {
        self.simple.search.as_ref().is_some_and(|search| search.told)
    }

    /// Takes in the setting "Make it work" found, and before it the first one that works: together one step to undo.
    fn poll_simple(&mut self) {
        let Some(search) = self.simple.search.as_mut().filter(|_| self.opening.is_none()) else { return };
        let told = search.told;
        if told && search.of != self.config {
            // Changed or undone since: the first setting is not wanted, and neither is a better one.
            self.simple.search = None;
            return;
        }
        let Some(result) = answer(&search.job) else {
            let first = search.first.lock().ok().and_then(|mut first| first.take());
            if let Some(fix) = first.filter(|_| search.of == self.config) {
                (search.of, search.told) = (fix.config.clone(), true);
                self.take_fix(fix, false);
            }
            return;
        };
        let of = self.simple.search.take().map(|search| search.of);
        let answer = match result {
            Ok(_) if of.as_ref() != Some(&*self.config) => ("simple-fix-stale", String::new()),
            Ok(fix) => return self.take_fix(fix, told),
            // Stopped with a setting that works in place: that one stays.
            Err(_) if told => return,
            Err(message) if message.0 == "simple-fix-none" => message,
            Err(("ui-job-cancelled", _)) => ("simple-fix-stopped", String::new()),
            Err(_) => ("simple-fix-not-possible", String::new()),
        };
        self.simple.no_fix = Some((self.config.clone(), answer));
    }

    /// Puts a setting found into the config and has the machine start with it; `again`: in place of the first one, which
    /// was the step to undo.
    fn take_fix(&mut self, fix: Fix, again: bool) {
        if again && fix.config == *self.config {
            return;
        }
        let before = self.config.version();
        if again {
            self.config.replace(fix.config.clone());
            self.reconfigure();
        } else {
            self.edit(fix.config.clone(), None);
        }
        self.own_edit(before);
        self.show_parts();
        (self.simple.fixed, self.simple.start_again) = (Some(fix), true);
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
        let starting = self.opening.as_ref().is_some_and(|o| o.kind == Opened::Start);
        if starting || self.running(Analysis::Cycle) {
            let rough = self.simple.rough.lock().ok().filter(|_| !starting);
            let current = self.simple.shown.as_ref().is_some_and(|shown| shown.version == self.config.version())
                && self.simple.started.as_ref() == Some(&*self.config);
            return match rough.as_ref().and_then(|rough| rough.as_ref()).filter(|_| current) {
                Some((load, verdicts)) => Outcome::Rough(self.in_words(load, verdicts, None)),
                None => Outcome::Running,
            };
        }
        let Some((load, verdicts, _)) = self.cycle_report.as_ref().filter(|_| !self.outdated(Analysis::Cycle)) else {
            return match &self.simple.started {
                Some(config) if *config == self.config => Outcome::Failed,
                Some(_) => Outcome::Changed,
                None => Outcome::None,
            };
        };
        // The sliders and faults the sentences speak of are still being worked out for this config.
        if self.simple.shown.as_ref().is_some_and(|shown| shown.version != self.config.version()) {
            return Outcome::Running;
        }
        Outcome::Done(self.in_words(load, verdicts, self.cycle_marks.as_ref()))
    }

    /// A result in plain words. Without `marks` nothing says what was not judged: no green light.
    fn in_words(&self, load: &CycleLoad, verdicts: &[Verdict], marks: Option<&CycleMarks>) -> Verdicts {
        use sim_components::marks::{NotJudged, Source};
        let gaps = marks.map(|m| m.not_judged.iter().filter(|n| NotJudged::is_gap(n)).count());
        let shown = self.simple.shown.as_ref();
        let faulty = self.config.array("fault").is_ok_and(|list| !list.is_empty());
        let broken: Vec<(String, String)> = shown.map_or(Vec::new(), |s| {
            s.offer.faults.iter().zip(&s.broken).filter(|(_, on)| **on).map(|(fault, _)| fault.clone()).collect()
        });
        let at_bounds = marks.map_or(0, |m| m.counts.fail_within_bounds + m.counts.undecided);
        let judged = light(verdicts, load.tripped, gaps, at_bounds, faulty);
        let light = if broken.iter().any(undone) { Light::Red } else { judged };
        let kinds: Vec<&str> =
            shown.iter().flat_map(|s| &s.dials).filter(|d| has_room(d)).map(|d| d.kind.as_str()).collect();
        let technical = verdicts.iter().filter(|v| !v.ok).map(|v| {
            let (value, limit) = short_pair(v.value, v.limit, v.ok);
            format!("{}: {value} / {limit}", self.tr.tr(&self.check_key(v.check, v.motor)))
        });
        Verdicts {
            light,
            sentences: sentences(&self.tr, light, verdicts, gaps, &kinds, &broken, faulty),
            technical: technical.collect(),
            estimates: marks.is_some_and(|m| {
                m.sources.iter().any(|s| matches!(s, Source::NotStated | Source::Estimate | Source::Placeholder))
            }),
            figures: (light != Light::Red && !faulty)
                .then(|| Figures::of(&self.config, load, verdicts, shown.map_or(0.0, |s| s.offer.parts))),
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The simple mode's model, its sliders worked out.
    fn started() -> Model {
        let mut model = Model::new(MACHINES[1], "en");
        until(&mut model, |m| m.simple.shown.is_some());
        model
    }

    fn until(model: &mut Model, done: impl Fn(&Model) -> bool) {
        let start = std::time::Instant::now();
        while !done(model) {
            assert!(start.elapsed().as_secs() < 600, "{:?}", model.messages);
            model.poll();
            model.take_opened();
            model.refresh_simple();
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    /// The first pass of a run has its result before the run has: shown while that goes on, never green, with the cycle's
    /// time, and no longer once a setting has changed. The final result is green on this machine.
    #[test]
    fn the_first_pass_gives_a_rough_result_that_is_never_green() {
        let mut model = started();
        model.start_simple();
        until(&mut model, |m| matches!(m.outcome(), Outcome::Done(_)));
        let Outcome::Done(last) = model.outcome() else { unreachable!() };
        assert_eq!(last.light, Light::Green, "{:?}", last.sentences);
        // As it stood a moment before: the run without its answer.
        assert!(model.simple.rough.lock().unwrap().is_some(), "the run told its first pass");
        let (_running, answer) = std::sync::mpsc::channel();
        model.analysis_jobs.push((Analysis::Cycle, model.config.clone(), Job::of(answer)));
        let Outcome::Rough(rough) = model.outcome() else { panic!("no rough result") };
        assert_eq!(rough.light, Light::Amber);
        let (rough, last) = (rough.figures.unwrap(), last.figures.unwrap());
        assert!((rough.cycle_s - last.cycle_s).abs() < 0.02 * last.cycle_s, "{rough:?} {last:?}");
        model.set_param("mass.payload_kg", Value::Float(1.5));
        until(&mut model, |m| m.simple.shown.as_ref().unwrap().version == m.config.version());
        assert!(matches!(model.outcome(), Outcome::Running));
    }

    /// The first setting that works goes into the config while a better one is looked for, which then takes its place:
    /// one step to undo. Stopped before that, the first stays; undone, the search ends.
    #[test]
    fn the_first_setting_that_works_is_taken_in_and_then_the_better_one() {
        let mut model = started();
        let own = model.config.clone();
        let fix = |kg: f64| {
            let mut config = own.clone();
            config.set("mass.payload_kg", Value::Float(kg)).unwrap();
            Fix { config, steps: vec![Step::Tuned] }
        };
        let search = |model: &mut Model| {
            let (answer, job) = std::sync::mpsc::channel();
            let first = Arc::new(Mutex::new(Some(fix(1.25))));
            model.simple.search = Some(Search { of: own.clone(), job: Job::of(job), first, told: false });
            model.refresh_simple();
            assert!(model.refining() && model.simple.start_again && *model.config == fix(1.25).config);
            answer
        };
        let answer = search(&mut model);
        answer.send(Ok(fix(1.5))).unwrap();
        model.refresh_simple();
        assert!(!model.refining() && *model.config == fix(1.5).config && model.simple.fixed == Some(fix(1.5)));
        model.undo();
        assert_eq!(model.config, own);

        let _answer = search(&mut model);
        model.cancel_job(JobRef::Fix);
        model.refresh_simple();
        assert!(!model.refining() && model.simple.fixed == Some(fix(1.25)) && model.no_fix().is_none());
        model.undo();

        let _answer = search(&mut model);
        model.undo();
        model.refresh_simple();
        assert!(!model.refining() && model.no_fix().is_none() && *model.config == own);
    }
}
