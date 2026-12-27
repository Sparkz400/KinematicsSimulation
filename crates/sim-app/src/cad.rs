//! A machine from a CAD file: the STEP file as read, what was picked from it so far (`sim_machines::cad_machine::Plan`), and
//! what the 3D view needs to draw it in place of the machine. The window picks faces with the pointer (`cad_view`), the tab
//! `ui/cad.rs` shares the solids out.

use crate::model::{Job, Message, Model, answer};
use sim_components::rigid::{V3, tmul};
use sim_components::step::{self, Solid};
use sim_core::{Part, Scene, Shape};
use sim_machines::cad_machine::{self, Joint, Plan, Weight, joint_of, middle};
use std::path::Path;

/// The part that stands for the file's solids where the view is framed; not drawn.
pub const ROOM: &str = "cad-room";

#[derive(Clone)]
pub struct CadWork {
    /// When it was read: another reading of the same file is drawn anew.
    pub read: std::time::Instant,
    pub model: step::Model,
    pub matches: cad_machine::mates::Matches,
    pub connections: cad_machine::mates::Graph,
    pub plan: Plan,
    /// Explicit choice before replacing a plan when a file changes.
    pub replacement: Option<Box<CadWork>>,
    /// How far each joint is moved in the view, to see whether it turns the right things the right way.
    pub at: Vec<f64>,
    /// The solid and the face of it clicked last.
    pub picked: Option<(usize, usize)>,
    /// A box as large as the file's solids, which the view frames in place of the machine's parts.
    pub stand_in: Scene,
}

#[derive(Debug, Clone, PartialEq)]
pub enum CadAction {
    /// A dialog asks for the STEP file.
    Pick,
    /// The view shows the file, or the machine again.
    Show(bool),
    Close,
    Replace(bool),
    /// The plan as the tab now has it.
    Plan(Plan),
    Move(Vec<f64>),
    /// The face picked becomes a joint, the next one out from the base.
    AddJoint,
    Inspect(usize, usize),
    RemoveJoint(usize),
    /// The middle of the face picked is the tool's point.
    Tool,
    /// The plan is read from or written to a file a dialog asks for.
    LoadPlan,
    SavePlan,
    /// The machine file and its meshes go to where a dialog says, and the machine is opened.
    Build,
}

fn wrong(e: sim_core::ConfigError) -> Message {
    (e.key(), e.detail().to_string())
}

/// Reads a STEP file for the tab.
pub fn read(file: &str) -> Result<CadWork, Message> {
    let bytes = sim_core::files::read(file).map_err(|e| ("ui-file-unreadable", format!("{file}: {e}")))?;
    let model = step::read(&bytes, step::TOLERANCE_M).map_err(|e| (e.key, e.detail))?;
    let (matches, connections) = cad_machine::mates::assembly(&model, step::TOLERANCE_M);
    let mut work = CadWork {
        read: std::time::Instant::now(),
        matches,
        connections,
        model,
        plan: Plan { up: 2, ..Plan::default() },
        replacement: None,
        at: Vec::new(),
        picked: None,
        stand_in: Scene::default(),
    };
    work.frame();
    Ok(work)
}

impl CadWork {
    /// Reading the same solids again keeps what was already picked from them.
    pub fn keep(&mut self, old: CadWork) {
        // Repeated part names can belong to distinct instances. Do not
        // silently transfer joint origins across a geometry revision.
        if self.model.solids == old.model.solids {
            (self.plan, self.at) = (old.plan, old.at);
            self.frame();
        } else if old.plan != (Plan { up: 2, ..Plan::default() }) {
            let next = std::mem::replace(self, old);
            self.replacement = Some(Box::new(next));
        }
    }

    /// The box the view frames, with the axis the plan has upright.
    fn frame(&mut self) {
        let turn = cad_machine::upright(self.plan.up);
        let points = self.model.solids.iter().flat_map(|s| &s.faces).flat_map(|f| &f.positions);
        let mut ends = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
        for p in points {
            let p = sim_components::rigid::mul(&turn, p.map(f64::from));
            for i in 0..3 {
                (ends[0][i], ends[1][i]) = (ends[0][i].min(p[i]), ends[1][i].max(p[i]));
            }
        }
        let [low, high] = ends;
        if low[0] > high[0] {
            return;
        }
        let size = std::array::from_fn(|i| (high[i] - low[i]).max(1e-3));
        let middle = std::array::from_fn(|i| 0.5 * (low[i] + high[i]));
        self.stand_in.parts = vec![Part::new(ROOM, Shape::Box { size }, middle, [0.5; 3])];
    }

    /// The link of each solid, if it is given to one.
    pub fn links(&self) -> Vec<Option<usize>> {
        let mut links = vec![None; self.model.solids.len()];
        for part in &self.plan.parts {
            if let Some(link) = links.get_mut(part.solid) {
                *link = Some(part.link);
            }
        }
        links
    }

    /// Picks the face a ray of the scene meets first, with the links where the view has them; none on empty space.
    pub fn pick(&mut self, from: V3, along: V3) {
        let links = self.links();
        let hits = self.plan.places(&self.at).into_iter().enumerate().filter_map(|(k, (rot, pos))| {
            // The ray as the link's solids have it in the file.
            let from = tmul(&rot, std::array::from_fn(|i| from[i] - pos[i]));
            cad_machine::hit(&self.model, from, tmul(&rot, along), |s| links[s].unwrap_or(0) == k)
        });
        self.picked = hits.min_by(|a, b| a.2.total_cmp(&b.2)).map(|(s, f, _)| (s, f));
    }

    /// The link solid `s` belongs to, if any.
    pub fn link_of(&self, s: usize) -> Option<usize> {
        self.plan.parts.iter().find(|p| p.solid == s).map(|p| p.link)
    }

    /// The joint the picked face stands for.
    pub fn picked_joint(&self) -> Option<Joint> {
        let (s, f) = self.picked?;
        joint_of(self.model.solids.get(s)?.faces.get(f)?, &format!("joint-{}", self.plan.joints.len() + 1))
    }

    fn picked_middle(&self) -> Option<V3> {
        let (s, f) = self.picked?;
        middle(self.model.solids.get(s)?.faces.get(f)?)
    }

    /// Solid `s` on `link` with `weight`, or left out of the machine.
    pub fn assign(plan: &mut Plan, s: usize, solid: &Solid, to: Option<(usize, Weight)>) {
        plan.parts.retain(|p| p.solid != s);
        if let Some((link, weight)) = to {
            let name = solid.name.clone();
            let at = plan.parts.partition_point(|p| p.solid < s);
            plan.parts.insert(at, cad_machine::Part { solid: s, name, link, weight });
        }
    }
}

impl Model {
    /// What the tab or the view asks of the file being worked on; what needs a dialog is the window's (`main`).
    pub fn cad(&mut self, action: CadAction) {
        let Some(work) = &mut self.views.cad else { return };
        match action {
            CadAction::Plan(plan) => {
                let turned = plan.up != work.plan.up;
                work.at.resize(plan.joints.len(), 0.0);
                work.plan = plan;
                if turned {
                    work.frame();
                }
            }
            CadAction::Move(at) => work.at = at,
            CadAction::Replace(accept) => {
                if let Some(next) = work.replacement.take()
                    && accept
                {
                    *work = *next;
                }
            }
            CadAction::Inspect(s, f) => {
                if work.model.solids.get(s).and_then(|b| b.faces.get(f)).is_some() {
                    work.picked = Some((s, f));
                    self.views.cad_shown = true;
                    self.views.line_shown = false;
                }
            }
            CadAction::AddJoint => {
                let Some(joint) = work.picked_joint() else {
                    return self.messages.push(("ui-cad-no-axis", String::new()));
                };
                work.plan.joints.push(joint);
                work.at.push(0.0);
            }
            CadAction::RemoveJoint(k) if k < work.plan.joints.len() => {
                work.plan.joints.remove(k);
                work.at = vec![0.0; work.plan.joints.len()];
                // What the joint carried goes to the link before it, what comes after moves up.
                work.plan.parts.iter_mut().filter(|p| p.link > k).for_each(|p| p.link -= 1);
            }
            CadAction::Tool => work.plan.tool = work.picked_middle(),
            CadAction::Show(shown) => {
                self.views.cad_shown = shown;
                self.views.line_shown &= !shown;
            }
            CadAction::Close => (self.views.cad, self.views.cad_shown) = (None, false),
            _ => {}
        }
    }

    pub fn load_cad_plan(&mut self, path: &str) {
        let Some(work) = &self.views.cad else { return };
        let plan = sim_core::files::read_to_string(path)
            .map_err(|e| ("ui-file-unreadable", format!("{path}: {e}")))
            // Its solids have to be this file's.
            .and_then(|text| Plan::parse(&text).and_then(|p| p.links(&work.model).map(|_| p)).map_err(wrong));
        match plan {
            Ok(plan) => self.cad(CadAction::Plan(plan)),
            Err(e) => self.messages.push(e),
        }
    }

    pub fn save_cad_plan(&mut self, path: &str) {
        let Some(work) = &self.views.cad else { return };
        let written = sim_core::files::write_atomic(Path::new(path), work.plan.to_text());
        self.messages.push(written.map_or_else(
            |e| ("ui-report-failed", format!("{path}: {e}")),
            |()| ("ui-project-written", path.to_string()),
        ));
    }

    /// Writes the machine file and its meshes in the background; `take_cad_built` then gives the file, to open it.
    pub fn build_cad(&mut self, path: &str) {
        let Some(work) = &self.views.cad else { return };
        let (model, plan, path) = (work.model.clone(), work.plan.clone(), path.to_string());
        self.views.cad_build = Some(Job::spawn(move |_| {
            let id = Path::new(&path).file_stem().map_or(String::new(), |s| s.to_string_lossy().into_owned());
            let built = plan.build(&model, &id).map_err(wrong)?;
            built.save(Path::new(&path)).map_err(|e| ("ui-report-failed", e))?;
            Ok(path)
        }));
    }

    /// The machine file `build_cad` has written, once.
    pub fn take_cad_built(&mut self) -> Option<String> {
        let built = self.views.cad_build.as_ref().and_then(answer)?;
        self.views.cad_build = None;
        let path = built.map_err(|e| self.say(e)).ok()?;
        self.say(("ui-project-written", path.clone()));
        Some(path)
    }
}
