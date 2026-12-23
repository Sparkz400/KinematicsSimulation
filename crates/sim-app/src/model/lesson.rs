//! A lesson under way (`crate::lesson` has the lessons and what they measure, `ui/lesson.rs` the look). It runs on a
//! model of its own; the one the user had waits inside it, and is back as it was when the lesson ends.

use super::*;
use crate::lesson::{Goal, Lesson, lessons, measure};
use sim_components::ability::Quantity;

pub struct Course {
    /// What the user had, paused as long as the lesson runs.
    back: Box<Model>,
    was_paused: bool,
    /// What the view drew at the tool before.
    pub ability_before: Option<Quantity>,
    pub lesson: &'static Lesson,
    pub step: usize,
    /// Per step what it measured, as `Step::show` lists it.
    pub measured: Vec<Option<Vec<f64>>>,
    /// The goal's value as the learner has it, and what it measured with that.
    pub value: f64,
    pub reached: Option<f64>,
    jobs: Vec<(What, Job<Vec<f64>>)>,
}

/// What a job measures: a step's setting, or the step shown with the goal's value at this.
#[derive(Clone, Copy, PartialEq)]
enum What {
    Step(usize),
    Goal(f64),
}

impl Course {
    pub fn goal(&self) -> Option<&'static Goal> {
        self.lesson.step[self.step].goal.as_ref()
    }

    /// The step's goal is met, or it has none.
    pub fn done(&self) -> bool {
        self.goal().is_none_or(|goal| self.reached.is_some_and(|v| goal.met(v)))
    }

    pub fn measuring(&self) -> bool {
        !self.jobs.is_empty()
    }

    /// Measures what `what` asks for, once.
    fn ask(&mut self, what: What) {
        let (i, value) = match what {
            What::Step(i) if self.measured[i].is_some() => return,
            What::Step(i) => (i, None),
            What::Goal(value) => {
                self.jobs.retain(|(of, _)| !matches!(of, What::Goal(_)));
                (self.step, Some(value))
            }
        };
        if self.jobs.iter().any(|(of, _)| *of == what) {
            return;
        }
        let lesson = self.lesson;
        let job = Job::spawn(move |_| {
            let step = &lesson.step[i];
            let set = lesson.setting(i).and_then(|(entry, mut cfg)| {
                if let (Some(goal), Some(value)) = (&step.goal, value) {
                    cfg.set(&goal.key, Value::Float(value))?;
                    return measure(entry, &cfg, &[&goal.measure]);
                }
                measure(entry, &cfg, &step.show.iter().map(String::as_str).collect::<Vec<_>>())
            });
            set.map_err(|e| (e.key(), e.detail().to_string()))
        });
        self.jobs.push((what, job));
    }
}

impl Model {
    /// Starts lesson `i` of `lessons`; `ability` is what the view draws at the tool now.
    pub fn start_lesson(&mut self, i: usize, ability: Option<Quantity>) {
        let (Some(lesson), None) = (lessons().get(i), &self.course) else { return };
        let (lang, units) = (self.lang, self.units);
        self.open(
            Opened::Lesson,
            move || Self::step_model(lesson, 0, lang, units),
            move |model, fresh| {
                let fresh = match fresh {
                    Ok(fresh) => fresh,
                    Err(message) => {
                        model.say(message);
                        return false;
                    }
                };
                let was_paused = model.paused;
                model.set_paused(true);
                let back = Box::new(std::mem::replace(model, fresh));
                model.course = Some(Course {
                    back,
                    was_paused,
                    ability_before: ability,
                    lesson,
                    step: 0,
                    measured: vec![None; lesson.step.len()],
                    value: 0.0,
                    reached: None,
                    jobs: Vec::new(),
                });
                model.begin_step();
                true
            },
        );
    }

    /// A model of its own with the machine as step `i` has it, in the language and units of the one shown.
    fn step_model(lesson: &Lesson, i: usize, lang: &'static str, units: Units) -> Result<Self, Message> {
        let (entry, cfg) = lesson.setting(i).map_err(refusal)?;
        let text = cfg.to_text().map_err(refusal)?;
        let mut fresh = Self::with_config(entry, lang, cfg, text).map_err(refusal)?;
        fresh.units = units;
        Ok(fresh)
    }

    /// Shows step `i` of the lesson under way.
    pub fn lesson_step(&mut self, i: usize) {
        let Some(lesson) = self.course.as_ref().map(|c| c.lesson).filter(|l| i < l.step.len()) else { return };
        let (lang, units) = (self.lang, self.units);
        self.open(
            Opened::Lesson,
            move || Self::step_model(lesson, i, lang, units),
            move |model, fresh| {
                let mut fresh = match fresh {
                    Ok(fresh) => fresh,
                    Err(message) => {
                        model.say(message);
                        return false;
                    }
                };
                fresh.course = model.course.take();
                *model = fresh;
                if let Some(course) = &mut model.course {
                    course.step = i;
                }
                model.begin_step();
                true
            },
        );
    }

    /// The step's cycle started, its values asked for, and the goal's slider where the setting has it.
    fn begin_step(&mut self) {
        self.pace_of_view(true);
        let Some(course) = &mut self.course else { return };
        let step = &course.lesson.step[course.step];
        course.reached = None;
        course.jobs.retain(|(of, _)| matches!(of, What::Step(_)));
        if let Some(goal) = &step.goal {
            course.value = self.config.f64(&goal.key).unwrap_or(goal.min);
        }
        course.ask(What::Step(course.step));
        course.lesson.against(course.step).into_iter().for_each(|i| course.ask(What::Step(i)));
        if step.cycle {
            self.command(Command::StartCycle);
        }
    }

    /// The goal's value turned to `value`: the machine runs with it at once; what it measures comes after.
    pub fn lesson_value(&mut self, value: f64) {
        let Some(course) = &mut self.course else { return };
        let Some(goal) = course.goal() else { return };
        course.value = value;
        course.reached = None;
        course.ask(What::Goal(value));
        let cycle = course.lesson.step[course.step].cycle;
        self.set_param(&goal.key, Value::Float(value));
        if cycle {
            self.command(Command::StartCycle);
        }
    }

    /// Ends the lesson: the machine is the one from before, as it was.
    pub fn end_lesson(&mut self) {
        // A step still on its way does not come any more.
        self.opening.take_if(|o| o.kind == Opened::Lesson);
        let Some(course) = self.course.take() else { return };
        let (lang, was_paused) = (self.lang, course.was_paused);
        *self = *course.back;
        if self.lang != lang {
            self.set_language(lang);
        }
        self.set_paused(was_paused);
    }

    /// The model the user works on: the one waiting while a lesson runs.
    pub fn own(&self) -> &Self {
        self.course.as_ref().map_or(self, |course| &course.back)
    }

    /// Takes in what the lesson's jobs have measured. Every frame.
    pub fn poll_lesson(&mut self) {
        let Some(course) = &mut self.course else { return };
        let mut said = Vec::new();
        let (measured, reached) = (&mut course.measured, &mut course.reached);
        course.jobs.retain(|(what, job)| match answer(job) {
            None => true,
            Some(Ok(values)) => {
                match what {
                    What::Step(i) => measured[*i] = Some(values),
                    What::Goal(_) => *reached = values.first().copied(),
                }
                false
            }
            Some(Err(message)) => {
                said.push(message);
                false
            }
        });
        said.into_iter().for_each(|message| self.say(message));
    }

    /// Whether the lesson's step lights the scene's part `id`.
    pub fn lit(&self, id: &str) -> bool {
        self.course.as_ref().is_some_and(|c| c.lesson.step[c.step].highlight.iter().any(|h| h == id))
    }
}
