//! A second run beside the machine's, drawn as a see-through ghost: the same machine with one thing otherwise (`Other`),
//! told the same commands and kept in step (`replay::Track`), and how far the two tools are apart.

use crate::*;
use sim_app::replay::Track;
use std::path::PathBuf;

/// What the compared run has otherwise than the machine shown.
#[derive(Debug, Clone, PartialEq)]
pub enum Other {
    /// The effect of this config path, switched the other way.
    Effect(String),
    /// One value of the config, as `path = value`.
    Value(String),
    /// Another config file of the same machine.
    File(PathBuf),
    /// The variant of this name of the project open.
    Variant(String),
}

impl Other {
    /// As the list to pick from has it.
    pub fn name(&self, model: &Model) -> String {
        match self {
            Self::Effect(path) => {
                model.tr.tr(&format!("effect-{}", path.strip_prefix("effects.").unwrap_or(path))).to_string()
            }
            Self::Value(text) | Self::Variant(text) => text.clone(),
            Self::File(path) => path.file_name().unwrap_or(path.as_os_str()).to_string_lossy().into_owned(),
        }
    }
}

/// The compared run.
pub struct Ghost {
    pub session: Session,
    /// What it has otherwise, in the user's words.
    pub label: String,
    /// The version of the machine's config the run was made from: with another, the comparison says nothing and ends.
    pub version: u64,
    pub config: Config,
    pub scene: Scene,
    /// It was given a command.
    pub commanded: bool,
    /// Paused, speed and exaggeration as last sent, to follow the machine's run.
    pub sent: Option<(bool, f64, f64)>,
    /// Its samples, for keeping its window as a run (`Action::KeepGhost`), and its scenes by the machine's time, as
    /// `State::recorded` and `State::live` have the machine's, so that both are drawn at the same moment.
    pub history: History,
    pub recorded: Scenes,
    pub live: Scenes,
    pub track: Track,
    /// The machine's time less its own: the two runs started at different times on clocks of their own.
    pub ahead: Option<f64>,
    /// The commands of both, by when each took it, `ahead` was last matched by, and whether that is as good as it gets
    /// (`Track::ahead_of`).
    pub matched: Option<([Option<f64>; 2], bool)>,
}

impl Ghost {
    pub fn new(session: Session, label: String, version: u64, config: Config) -> Self {
        Self {
            session,
            label,
            version,
            config,
            scene: Scene::default(),
            commanded: false,
            sent: None,
            history: History::new(sim_app::model::HISTORY),
            recorded: Scenes::new(),
            live: Scenes::new(),
            track: Track::default(),
            ahead: None,
            matched: None,
        }
    }

    pub fn command(&mut self, command: Command) {
        self.commanded = true;
        self.session.send(Request::Command(command));
    }

    /// The scene the view draws: at the machine's moment (`picture`), from the ghost's scenes.
    pub fn shown(&self, timeline: ui::Timeline, now: f64) -> Scene {
        let between = match timeline.time {
            Some(time) => replay::at(&self.recorded, time),
            None => replay::at(&self.live, now),
        };
        between.unwrap_or_else(|| self.scene.clone())
    }

    /// How far its tool is from the machine's at the same moment of the same motion, m, however much larger the
    /// deflections are drawn. `None` where the two are not in step, or it is not known well enough.
    pub fn apart(&self, machine: &Track, timeline: ui::Timeline, now: f64) -> Option<f64> {
        self.matched?;
        let time = timeline.time.unwrap_or(now);
        Some(distance(machine.tool_at(time)?, self.track.tool_at(time - self.ahead?)?))
    }
}

pub fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

/// The legend: what the ghost has otherwise, and how far its tool is away.
pub fn legend(model: &Model, label: &str, apart: Option<f64>) -> String {
    // Two digits past the point: a hundredth of a millimetre, about what the effects do.
    let apart = apart.map(|m| model.tr.tr_arg("ui-compare-apart", &format!("{:.2}", m * 1e3)));
    apart.map_or(label.to_string(), |apart| format!("{label}\n{apart}"))
}

/// Starts a run beside the machine's with `other` in its config. In the background: a machine whose Jacobian is worked
/// out numerically takes the better part of a second to start.
pub fn start_ghost(state: &mut State, other: Other) {
    state.compared = Some(other.clone());
    let model = &mut state.model;
    let (entry, version, mut config) = (model.entry, model.config.version(), model.config.clone());
    let mut label = other.name(model);
    if let Other::Effect(path) = &other {
        let on = !config.bool(path).unwrap_or(false);
        label = model.tr.tr_arg(if on { "ui-compare-ghost-on" } else { "ui-compare-ghost-off" }, &label);
    }
    let variants = model.views.project.as_ref().map_or(&[][..], |p| &p.project.variants);
    let variant = match &other {
        Other::Variant(name) => variants.iter().find(|v| v.name == *name).map(|v| (v.entry, v.config.clone())),
        _ => None,
    };
    let standing = model.standing();
    state.ghost_job = Some(Job::soon(move |_| {
        let refused = |e: sim_core::ConfigError| (e.key(), e.detail().to_string());
        let read = match &other {
            Other::Effect(path) => {
                let on = !config.bool(path).unwrap_or(false);
                config.set(path, toml::Value::Boolean(on)).map_err(refused)?;
                None
            }
            Other::Value(text) => {
                sim_components::set_config_text(entry, &mut config, text).map_err(refused)?;
                None
            }
            Other::File(path) => Some(sim_app::model::config_of(entry, &path.to_string_lossy())?),
            Other::Variant(name) => Some(variant.ok_or(("ui-compare-gone", name.clone()))?),
        };
        if let Some((of, other)) = read {
            // The same commands mean the same motion only to the same machine.
            if of.id != entry.id {
                return Err(("ui-compare-other-machine", label));
            }
            config = other;
        }
        // It stands where the machine does, or as its own config has it where it cannot reach that.
        let mut there = config.clone();
        if let Some(at) = standing {
            let at = at.into_iter().map(toml::Value::Float).collect();
            there.set("start.pose", toml::Value::Array(at)).map_err(refused)?;
        }
        let session = Session::start(entry, &there).or_else(|_| Session::start(entry, &config)).map_err(refused)?;
        Ok(Ghost::new(session, label, version, config))
    }));
    take_ghost(state);
}

/// The compared run in place, once it has started.
fn take_ghost(state: &mut State) {
    let Some(found) = state.ghost_job.as_ref().and_then(answer) else { return };
    state.ghost_job = None;
    match found {
        Ok(ghost) => {
            state.ghost = Some(ghost);
        }
        Err(message) => state.model.messages.push(message),
    }
}

/// No run is compared any more.
pub fn end_ghost(state: &mut State) {
    (state.ghost, state.ghost_job) = (None, None);
}

/// A part of the compared run's ghost, and the design and size its solid was made of.
#[derive(Component)]
pub struct GhostPart;

/// The solid of a part, whole: one see-through material has no use for its bolts apart. Ropes, cables and belts, which
/// the machine's are drawn as one line each, are the strips the scene has.
fn solid(part: &Part, design: Design, size: Vec3) -> Mesh {
    let own = match design {
        Design::Line => Design::Tube,
        Design::Belt => Design::Beam,
        design => design,
    };
    let mut whole = solid::Solid::new(Vec3::Y);
    let pieces = look::pieces(own, size, part).unwrap_or_default();
    pieces.iter().for_each(|(_, piece)| whole.add(piece, Transform::IDENTITY));
    whole.mesh()
}

/// The compared run: ended where the machine or its config changed, kept running, paused and drawn larger as the
/// machine's is, and drawn as the see-through solids of its scene's parts, on entities of its own. Its scenes are
/// recorded as the machine's are: scrubbed, the timeline shows both at the same time.
pub fn sync_ghost(
    mut state: ResMut<State>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut transforms: Query<&mut Transform, With<GhostPart>>,
    mut material: Local<Option<Handle<StandardMaterial>>>,
) {
    let state = &mut *state;
    take_ghost(state);
    if state.ghost.as_ref().is_some_and(|g| g.version != state.model.config.version()) {
        state.ghost = None;
    }
    let Some(ghost) = &mut state.ghost else {
        state.ghost_parts.drain().for_each(|(_, (entity, _))| commands.entity(entity).despawn());
        return;
    };
    // The machine's cycle may have begun before this run was there, or be told of only later.
    if state.model.track.cycling() && !ghost.commanded {
        ghost.command(Command::StartCycle);
    }
    // Waits while the machine waits: paused, scrubbed back, or showing its mode.
    let wanted = (state.model.paused || state.mode_sent, state.model.speed, state.model.exaggeration);
    if ghost.sent != Some(wanted) {
        [Request::Pause(wanted.0), Request::Speed(wanted.1), Request::Exaggeration(wanted.2)]
            .into_iter()
            .for_each(|r| ghost.session.send(r));
        ghost.sent = Some(wanted);
    }
    let (now, window, pace) = (state.model.scene.time, state.model.window_s, state.model.speed.max(1.0));
    let mut came = false;
    for event in ghost.session.drain() {
        ghost.track.take(&event, window);
        match event {
            Event::Sample(sample, _) => ghost.history.push(&sample),
            Event::Scene(scene, _) => {
                // Both clocks run at the same pace; one that fell behind before a command matched them is set anew.
                let near = |a: &f64| ghost.matched.is_some() || (scene.time + a - now).abs() < 0.1 * pace;
                let ahead = ghost.ahead.filter(near).unwrap_or(now - scene.time);
                ghost.ahead = Some(ahead);
                if !state.mode_sent {
                    replay::record(&mut ghost.recorded, scene.time + ahead, &scene, window);
                    replay::arrive(&mut ghost.live, scene.time + ahead, scene.clone());
                }
                (ghost.scene, came) = (scene, true);
            }
            // A command the compared run refuses leaves it standing: say so, or it looks like the effect did it.
            Event::Refused(key, detail) => {
                let why = format!("{} {}", state.model.tr.tr(key), detail);
                state.model.messages.push(("ui-compare-refused", why.trim().to_string()));
            }
            _ => {}
        }
    }
    let taken = [state.model.track.taken(), ghost.track.taken()];
    let settled = ghost.matched.is_some_and(|(by, best)| by == taken && best);
    if let (Some(about), false) = (ghost.ahead, settled)
        && let Some((ahead, best)) = state.model.track.ahead_of(&ghost.track, about)
    {
        if (ahead - about).abs() > 1e-9 {
            // Its scenes so far were laid beside the wrong moments of the machine's.
            (ghost.recorded, ghost.live) = (Scenes::new(), Scenes::new());
        }
        (ghost.ahead, ghost.matched) = (Some(ahead), Some((taken, best)));
    }
    // Each thread has the wall clock to itself: what one lost to the other is made up, a fifth at a picture.
    if let (Some(ahead), true) = (ghost.ahead.filter(|_| came && ghost.matched.is_some()), !state.mode_sent) {
        let late = now - (ghost.scene.time + ahead);
        let share = if wanted.0 { late.max(0.0) } else { 0.2 * late };
        if late.abs() > if wanted.0 { 1e-6 } else { 0.005 * pace } && share != 0.0 {
            ghost.session.send(Request::Late(share));
        }
    }
    let material = material
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: GHOST,
                alpha_mode: AlphaMode::Blend,
                depth_bias: GHOST_BEHIND,
                ..default()
            })
        })
        .clone();
    let posed = state.posed.as_ref().and_then(|p| p.ghost.clone());
    let parts = &posed.unwrap_or_else(|| ghost.shown(state.timeline, state.now)).parts;
    // By id and how many of that id came before, as `sync_scene`: a belt's parts change their order nearly every picture.
    let mut left = std::mem::take(&mut state.ghost_parts);
    let mut seen = std::collections::HashMap::new();
    for part in parts {
        let (key, size) = (occurrence(&mut seen, part.id), look::size_of(part));
        // One that grew, or whose outline is another, is another solid.
        let same = |drawn: &Drawn| {
            drawn.fits(size) && (!matches!(drawn.design, Design::Plate(_)) || drawn.design == look::cut_of(part))
        };
        let (entity, drawn) = match left.remove(&key) {
            Some((entity, drawn)) if same(&drawn) => (entity, drawn),
            old => {
                let drawn = Drawn { design: look::design(part, parts), made: size };
                let looks = (Mesh3d(meshes.add(solid(part, drawn.design, size))), MeshMaterial3d(material.clone()));
                let new = (GhostPart, looks, look::place(part), NotShadowCaster);
                old.into_iter().for_each(|(entity, _)| commands.entity(entity).despawn());
                (commands.spawn(new).id(), drawn)
            }
        };
        if let Ok(mut transform) = transforms.get_mut(entity) {
            transform.set_if_neq(look::place(part).with_scale(size / drawn.made));
        }
        state.ghost_parts.insert(key, (entity, drawn));
    }
    left.into_values().for_each(|(entity, _)| commands.entity(entity).despawn());
}

/// Keeps the ghost run's window (as long as the scopes') as a run.
pub fn keep_ghost(state: &mut State) {
    let (Some(ghost), model) = (&state.ghost, &mut state.model) else { return };
    let label = format!("{} · {}", model.tr.tr(RunKind::Ghost.key()), ghost.label);
    let of = (ghost.session.signals.clone(), ghost.session.motors.clone());
    let rows = ghost.history.last_seconds(model.window_s);
    model.keep_run(label, RunKind::Ghost, rows, of, ghost.config.clone());
}
