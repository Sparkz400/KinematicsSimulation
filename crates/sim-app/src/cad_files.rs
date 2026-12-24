//! Parts drawn from CAD files in place of the simple shapes: which file a part takes (`MeshSource`), how it lies in the
//! part (`Entry`), the files read in the background (`Files`, `read`), and a file fitted to a part (`fit`).

pub mod glb;

use crate::maker_cad::{self, Library, Named};
use crate::*;
use bevy::tasks::{IoTaskPool, Task, futures::check_ready};
use serde::Deserialize;
use sim_app::facets;
use sim_components::step;
use std::path::{Component, Path, PathBuf, Prefix};
use std::sync::Arc;

/// The files that are read, in the order they are looked for beside each other.
pub const KINDS: [&str; 4] = ["glb", "step", "stp", "stl"];

/// The largest file that is read, in bytes: many times a motor or a gearbox, and still no more than memory has room for.
const MOST: u64 = 100_000_000;

/// Whether a path as a config writes it stays on this computer: it names no share and no device, on whichever system it
/// was written. Told by its text alone: only asking whether a file is there makes Windows sign in to the computer named.
/// Neither does it begin with `\\?\`, which nobody types and after which Windows takes `/` for a letter of a name.
fn local(text: &str) -> bool {
    let mark = |c: Option<char>| matches!(c, Some('/' | '\\'));
    let mut chars = text.chars();
    let (first, second) = (chars.next(), chars.next());
    !(mark(first) && (mark(second) || second == Some('?')))
}

/// An entry of the config's `scene.meshes`: the CAD file of a part and how it lies there.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Entry {
    /// The part's id; without a `number` all parts of it.
    pub part: String,
    /// Which of the parts of this id, from 1.
    pub number: Option<usize>,
    /// Relative to the config or machine file, or absolute.
    pub file: String,
    /// Metres per unit of the file (`unit_of` without it).
    pub scale: Option<f64>,
    /// Turned about the view's x, then its y (up), then its z.
    #[serde(default)]
    pub turn_deg: [f64; 3],
    /// Where the file's origin lies from the part's middle.
    #[serde(default)]
    pub shift_m: [f64; 3],
}

impl Entry {
    fn turn(&self) -> Quat {
        let [x, y, z] = self.turn_deg.map(|a| a.to_radians() as f32);
        Quat::from_rotation_z(z) * Quat::from_rotation_y(y) * Quat::from_rotation_x(x)
    }

    /// Where the file lies in its part, in the axes the part is drawn in (y up).
    pub fn place(&self) -> Transform {
        let scale = self.scale.unwrap_or_else(|| unit_of(&self.file)) as f32;
        let shift = Vec3::from_array(self.shift_m.map(|v| v as f32));
        Transform::from_translation(shift).with_rotation(self.turn()).with_scale(Vec3::splat(scale))
    }

    /// The entry with its file placed so: rounded, so that the config reads well.
    fn placed(mut self, turn: Quat, shift: Vec3) -> Self {
        let (z, y, x) = turn.to_euler(EulerRot::ZYX);
        // No "-0" in the config.
        let round = |v: f32, to: f64| (f64::from(v) * to).round() / to + 0.0;
        self.turn_deg = [x, y, z].map(|a| round(a.to_degrees(), 1e2));
        self.shift_m = shift.to_array().map(|v| round(v, 1e6));
        self
    }

    /// Turned a quarter further about the part's middle and one of the view's axes.
    fn turned(self, axis: usize) -> Self {
        let quarter = Quat::from_axis_angle(Vec3::AXES[axis], std::f32::consts::FRAC_PI_2);
        let (turn, shift) = (quarter * self.turn(), quarter * self.place().translation);
        self.placed(turn, shift)
    }

    fn is_for(&self, id: &str, nth: usize) -> bool {
        self.part == id && self.number.is_none_or(|n| n == nth + 1)
    }

    fn toml(&self) -> String {
        let mut out = toml::Table::new();
        out.insert("part".into(), self.part.clone().into());
        self.number.map(|n| out.insert("number".into(), (n as i64).into()));
        out.insert("file".into(), self.file.clone().into());
        self.scale.map(|s| out.insert("scale".into(), s.into()));
        out.insert("turn_deg".into(), self.turn_deg.to_vec().into());
        out.insert("shift_m".into(), self.shift_m.to_vec().into());
        // As a value on one line, as `scene.meshes = [...]` takes it.
        toml::Value::Table(out).to_string()
    }
}

/// Metres per unit of a file that does not say: an STL file has no unit, and CAD programs write them in mm. A STEP file
/// names its own, which its reader has applied, and glTF is in metres.
fn unit_of(file: &str) -> f64 {
    if kind(Path::new(file)) == "stl" { 1e-3 } else { 1.0 }
}

pub fn kind(file: &Path) -> String {
    file.extension().map(|e| e.to_string_lossy().to_lowercase()).unwrap_or_default()
}

/// The entries of the config; an error says what is wrong with them.
pub fn entries(model: &Model) -> Result<Vec<Entry>, String> {
    match model.config.get("scene.meshes") {
        Ok(value) => Vec::<Entry>::deserialize(value.clone()).map_err(|e| e.to_string().trim().to_string()),
        Err(_) => Ok(Vec::new()),
    }
}

/// Where the parts of the machine on screen look for their CAD files: the file the config was opened from or saved to
/// (not the field's, which a typed name changes at every key), what the config's `[scene]` says, and how many files have
/// been read, since a part is drawn as its simple shape until then. Drawn parts are made anew when any of it changes.
#[derive(Clone, Default, PartialEq, Debug)]
pub struct MeshSource {
    pub file: String,
    pub dir: Option<String>,
    pub entries: Vec<Entry>,
    /// What is wrong with the config's entries, which are then none.
    pub wrong: Option<String>,
    pub read: usize,
    /// The user's folder of makers' files, and the order numbers to look for in it (`maker_cad`).
    pub library: Option<Arc<Library>>,
    pub named: Vec<Named>,
}

/// A CAD file in its part.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    pub file: PathBuf,
    pub place: Transform,
    /// The part it was found for in the user's folder: where it lies is told by its shape (`Files::lie`).
    pub named: Option<Named>,
}

impl MeshSource {
    /// `of`, with the user's folder of makers' files.
    pub fn with(model: &Model, library: Option<&Arc<Library>>) -> Self {
        let named = library.map_or_else(Vec::new, |_| maker_cad::named(&model.config, &model.session.motors));
        Self { library: library.cloned(), named, ..Self::of(model) }
    }

    pub fn of(model: &Model) -> Self {
        let dir = model.config.get("scene.meshes_dir").ok().and_then(|v| v.as_str()).map(str::to_string);
        let (entries, wrong) = match entries(model) {
            Ok(entries) => (entries, None),
            Err(why) => (Vec::new(), Some(why)),
        };
        Self { file: model.file.clone(), dir, entries, wrong, ..default() }
    }

    /// What a path of the config stands for: relative to the config or machine file. None where it is not `local`, or goes
    /// through a link, which could lead off this computer too (as `sim_core::files::within` has it).
    fn beside(&self, path: &str) -> Option<PathBuf> {
        let home = Path::new(&self.file).parent().unwrap_or(Path::new(""));
        let mut at = std::path::absolute(if home == Path::new("") { Path::new(".") } else { home }).ok()?;
        if !local(path) {
            return None;
        }
        let relative = Path::new(path).is_relative();
        let kept = |at: &Path| at.components().next().map(|c| c.as_os_str().to_owned());
        let from = kept(&at);
        for part in Path::new(path).components() {
            // `push` takes a part that itself begins with a mark or a drive for a new path.
            if matches!(part, Component::Normal(name) if name.to_string_lossy().contains(['/', '\\', ':'])) {
                return None;
            }
            at.push(part);
            let link = || std::fs::symlink_metadata(&at).is_ok_and(|m| m.file_type().is_symlink());
            if relative && matches!(part, Component::Normal(_)) && link() {
                return None;
            }
        }
        // The config's own drive or share, or another drive.
        let drive = matches!(at.components().next(), Some(Component::Prefix(p)) if matches!(p.kind(), Prefix::Disk(_)));
        (drive || kept(&at) == from).then_some(at)
    }

    /// The paths of the config that are not followed (`beside`), each with the key it stands under.
    fn refused(&self) -> Vec<String> {
        let dir = self.dir.iter().map(|dir| ("scene.meshes_dir".to_string(), dir));
        let files = self.entries.iter().map(|e| (format!("scene.meshes, {}", e.part), &e.file));
        let refused = dir.chain(files).filter(|(_, path)| self.beside(path).is_none());
        refused.map(|(key, path)| format!("{key}: {path}")).collect()
    }

    /// The CAD file of the `nth` part with this id, if one is to be had: the config's own entry for it (for this one before
    /// one for all), else `<id>-<number>` or `<id>` of a known kind in `scene.meshes_dir`, else the assets folder's
    /// `meshes/<config file name>/<id>.glb`. A part without one is drawn as its simple shape.
    pub fn mesh(&self, id: &str, nth: usize) -> Option<Found> {
        let mine = self.entries.iter().filter(|e| e.is_for(id, nth)).max_by_key(|e| e.number.is_some());
        if let Some(entry) = mine {
            return Some(Found { file: self.beside(&entry.file)?, place: entry.place(), named: None });
        }
        // The id comes from a file too: as a file's name it must not lead anywhere else.
        if id.contains(['/', '\\', ':']) || !matches!(Path::new(id).components().next(), Some(Component::Normal(_))) {
            return None;
        }
        let as_is = |file: &Path| Transform::from_scale(Vec3::splat(unit_of(&file.to_string_lossy()) as f32));
        if let Some(dir) = &self.dir {
            let names = [format!("{id}-{}", nth + 1), id.to_string()];
            let mut files = names.iter().flat_map(|n| KINDS.map(|k| self.beside(&format!("{dir}/{n}.{k}")))).flatten();
            if let Some(file) = files.find(|f| f.is_file()) {
                return Some(Found { place: as_is(&file), file, named: None });
            }
        }
        let name = Path::new(&self.file).file_stem()?.to_str()?;
        let file = FileAssetReader::get_base_path().join("assets/meshes").join(name).join(format!("{id}.glb"));
        file.is_file().then_some(Found { file, place: Transform::IDENTITY, named: None })
    }

    /// `mesh`, else the maker's own file in the user's folder (`maker_cad`) for the `nth` of `count` parts with this id.
    pub fn found(&self, id: &str, nth: usize, count: usize) -> Option<Found> {
        self.mesh(id, nth).or_else(|| {
            let named = maker_cad::of(&self.named, id, nth, count)?;
            let file = self.library.as_ref()?.find(&named.number)?.to_path_buf();
            Some(Found { file, place: Transform::IDENTITY, named: Some(named.clone()) })
        })
    }
}

/// What a file holds, ready to be drawn, and what of it is not (`glb::Missing`).
struct Solid {
    bodies: Vec<Body>,
    missing: glb::Missing,
}

/// Reads a file in the background, by our own readers alone: Bevy's asset server never hears of it, so that nothing the
/// file or its name says is followed.
fn read(path: &Path) -> Result<Solid, Message> {
    let file = path.file_name().unwrap_or_default().to_string_lossy();
    let told = |(key, what): Message| (key, if what.is_empty() { file.to_string() } else { format!("{file}: {what}") });
    let wrong = |e: std::io::Error| told(("ui-mesh-unreadable", e.to_string()));
    let about = std::fs::metadata(path).map_err(wrong)?;
    let kind = kind(path);
    if !about.is_file() || !KINDS.contains(&kind.as_str()) {
        return Err(told(("ui-mesh-unreadable", String::new())));
    }
    if about.len() > MOST {
        return Err(told(("ui-mesh-too-large", String::new())));
    }
    let bytes = sim_core::files::read(path).map_err(wrong)?;
    // A reader that gives up on a broken file in the hard way must not take the app with it.
    let done = std::panic::catch_unwind(|| match kind.as_str() {
        "glb" => glb::read(&bytes),
        _ => bodies(&kind, &bytes).map(|(bodies, shapes)| (bodies, glb::Missing { shapes, pictures: false })),
    });
    let (bodies, missing) = done.unwrap_or(Err(("ui-mesh-unreadable", String::new()))).map_err(told)?;
    if bodies.is_empty() {
        return Err(told(("ui-mesh-empty", String::new())));
    }
    Ok(Solid { bodies, missing })
}

/// How far a file is.
enum Stage {
    Reading(Task<Result<Solid, Message>>),
    Read(Handle<WorldAsset>),
    Refused,
}

/// The files asked for, and how far each is.
#[derive(Default)]
pub struct Files {
    known: std::collections::HashMap<PathBuf, Stage>,
    /// How many have been read (`MeshSource::read`).
    pub read: usize,
    /// One of them is see-through in places (`stage::sort_glass`).
    pub glass: bool,
    /// What the picked part's controls asked for, done by `watch`.
    pub pick: Option<CadPick>,
    /// A file that is to be fitted to a part once it is read.
    fitting: Option<(PathBuf, Entry, Vec3)>,
    /// The user's folder of makers' files, once its names have been read, and the one being read.
    pub library: Option<Arc<Library>>,
    scanning: Option<Task<Library>>,
    /// The corners of each file read from it, by which it is laid into its part.
    corners: std::collections::HashMap<PathBuf, Vec<Vec3>>,
    /// Such files that turned out to be another part's: said once.
    unfit: Vec<(PathBuf, String)>,
}

impl Files {
    /// The file's bodies, once they are read; asks for them the first time.
    pub fn take(&mut self, file: &Path) -> Option<Handle<WorldAsset>> {
        let stage = self.known.entry(file.to_path_buf()).or_insert_with(|| {
            let path = file.to_path_buf();
            Stage::Reading(IoTaskPool::get().spawn(async move { read(&path) }))
        });
        if let Stage::Read(handle) = stage { Some(handle.clone()) } else { None }
    }

    /// Looks through `dir` for makers' files, or forgets the folder.
    pub fn look_in(&mut self, dir: Option<&str>) {
        self.library = None;
        // As a config's path: a folder on another computer is not asked for (`local`).
        let dir = dir.map(str::trim).filter(|d| !d.is_empty() && local(d)).map(PathBuf::from);
        self.scanning = dir.map(|dir| IoTaskPool::get().spawn(async move { Library::read(&dir) }));
    }

    /// Where a file found for a `named` part lies in the part drawn (in the axes the part is drawn in), once it has been
    /// read: a motor's by its shaft and flange, its flange on the end of the part its shaft comes from; a gearbox's in the
    /// middle, turned as it fits best. None, and noted, where it cannot be that part.
    pub fn lie(&mut self, file: &Path, named: &Named, part: &Part) -> Option<Transform> {
        let points = self.corners.get(file)?;
        let units: &[f64] = if kind(file) == "stl" { &[1e-3, 1.0, 0.0254] } else { &[1.0] };
        let size = look::size_of(part);
        let place = match &named.shaft {
            Some(shaft) => maker_cad::lie(points, shaft, units).map(|lies| {
                // A motor in a box has its shaft along the drawn part's z, one in a cylinder along its y.
                let round = matches!(part.shape, Shape::Cylinder { .. });
                let turn = if round { Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2) } else { Quat::IDENTITY };
                let out = if round { Vec3::Y * size.y } else { Vec3::Z * size.z };
                Transform::from_translation(out / 2.0).with_rotation(turn) * lies
            }),
            None => {
                let (low, high) = points.iter().fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(*p), h.max(*p)));
                let (scale, turn) = fit((high - low).max(Vec3::splat(1e-9)), size, units);
                let is = (turn * (high - low) * scale as f32).abs();
                // Twice as large or half as large is another part.
                let near = (is / size).max_element() < 2.0 && (is / size).min_element() > 0.5;
                let shift = -(turn * ((low + high) / 2.0 * scale as f32));
                near.then(|| {
                    Transform::from_translation(shift).with_rotation(turn).with_scale(Vec3::splat(scale as f32))
                })
            }
        };
        let known = (file.to_path_buf(), named.number.clone());
        if place.is_none() && !self.unfit.contains(&known) {
            self.unfit.push(known);
        }
        place
    }

    /// Files are being read.
    pub fn reading(&self) -> bool {
        self.scanning.is_some() || self.known.values().any(|stage| matches!(stage, Stage::Reading(_)))
    }
}

/// Takes in the files that have been read, says which cannot be, and fits the one that was chosen for a part.
pub fn watch(
    mut state: ResMut<State>,
    mut worlds: ResMut<Assets<WorldAsset>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut seen: Local<MeshSource>,
    mut said: Local<usize>,
) {
    let state = &mut *state;
    if let Some(library) = state.cad_files.scanning.as_mut().and_then(check_ready) {
        state.cad_files.scanning = None;
        state.model.say(("ui-cad-folder-read", format!("{} ({})", library.dir.display(), library.len())));
        state.cad_files.library = Some(Arc::new(library));
    }
    // Those said already stay in the list, up to where it was said.
    while let Some((file, number)) = state.cad_files.unfit.get(*said).cloned() {
        *said += 1;
        state.model.say(("ui-cad-unfit", format!("{number}: {}", file.display())));
    }
    let now = MeshSource::of(&state.model);
    if now != *seen {
        if let Some(why) = &now.wrong {
            state.model.say(("ui-mesh-entry-wrong", why.clone()));
        }
        now.refused().into_iter().for_each(|what| state.model.say(("ui-mesh-refused", what)));
        *seen = now;
    }
    if let Some(pick) = state.cad_files.pick.take() {
        apply(state, pick);
    }
    let files = &mut state.cad_files;
    for (file, stage) in &mut files.known {
        let next = match stage {
            Stage::Reading(task) => match check_ready(task) {
                Some(Ok(Solid { bodies, missing })) => {
                    if missing.shapes > 0 {
                        state.model.say(("ui-mesh-left-out", format!("{}: {}", file.display(), missing.shapes)));
                    }
                    if missing.pictures {
                        state.model.say(("ui-mesh-pictures", file.display().to_string()));
                    }
                    let mut world = World::new();
                    let root = world.spawn((Transform::default(), Visibility::default())).id();
                    if files.library.as_ref().is_some_and(|l| file.starts_with(&l.dir)) {
                        let corners = |b: &Body| facets::triangles(&b.mesh).into_iter().flatten().collect::<Vec<_>>();
                        files.corners.insert(file.clone(), bodies.iter().flat_map(corners).collect());
                    }
                    for Body { mesh, look } in bodies {
                        files.glass |= look.as_ref().is_some_and(|look| look.alpha_mode == AlphaMode::Blend);
                        // The default material is one that the part's own finish paints (`paint_cad_parts`).
                        let look = look.map_or(Handle::default(), |look| materials.add(look));
                        let mesh = Mesh3d(meshes.add(mesh));
                        world.spawn((mesh, MeshMaterial3d(look), Transform::default(), ChildOf(root)));
                    }
                    files.read += 1;
                    Stage::Read(worlds.add(WorldAsset::new(world)))
                }
                Some(Err((key, what))) => {
                    // The file's own words, which may be one line of many megabytes.
                    state.model.say((key, what.chars().take(200).collect()));
                    Stage::Refused
                }
                None => continue,
            },
            _ => continue,
        };
        *stage = next;
    }
    let Some((file, entry, size)) = files.fitting.take() else { return };
    match files.known.get(&file) {
        Some(Stage::Read(handle)) => {
            let Some((low, high)) = worlds.get(handle).and_then(|w| bounds(&w.world, &meshes)) else {
                state.model.say(("ui-mesh-empty", file.display().to_string()));
                return;
            };
            let units: &[f64] = if kind(Path::new(&entry.file)) == "stl" { &[1e-3, 1.0, 0.0254] } else { &[1.0] };
            let (scale, turn) = fit((high - low).max(Vec3::splat(1e-9)), size, units);
            let shift = -(turn * ((low + high) / 2.0 * scale as f32));
            // How the file and the simulation compare is said: a part of another size is another part.
            let mm = |v: Vec3| v.to_array().map(|x| numbers::shown(&format!("{:.0}", x * 1e3))).join(" x ");
            let is = (turn * (high - low) * scale as f32).abs();
            state.model.say(("ui-mesh-fitted", format!("{}: {} mm / {} mm", entry.file, mm(is), mm(size))));
            let entry = Entry { scale: (units.len() > 1).then_some(scale), ..entry }.placed(turn, shift);
            put(&mut state.model, Some(entry.clone()), &entry.part, entry.number);
        }
        Some(Stage::Reading(_)) => files.fitting = Some((file, entry, size)),
        _ => {}
    }
}

/// The box round all meshes of what a file holds, m or its own unit.
fn bounds(world: &World, meshes: &Assets<Mesh>) -> Option<(Vec3, Vec3)> {
    let mut ends: Option<(Vec3, Vec3)> = None;
    for at in world.iter_entities() {
        let Some(mesh) = at.get::<Mesh3d>().and_then(|m| meshes.get(&m.0)) else { continue };
        let mut place = Mat4::IDENTITY;
        let mut up = Some(at.id());
        while let Some(entity) = up {
            place = world.get::<Transform>(entity).map_or(Mat4::IDENTITY, Transform::to_matrix) * place;
            up = world.get::<ChildOf>(entity).map(ChildOf::parent);
        }
        for p in facets::triangles(mesh).iter().flatten().map(|p| place.transform_point3(*p)) {
            ends = Some(ends.map_or((p, p), |(low, high)| (low.min(p), high.max(p))));
        }
    }
    ends
}

/// The unit, of those given, and the quarter turns that bring a box of size `from` nearest to one of size `to`, each edge
/// compared as a ratio; of turns that do as well, the smallest.
fn fit(from: Vec3, to: Vec3, units: &[f64]) -> (f64, Quat) {
    let mut best = (f32::INFINITY, 1.0, Quat::IDENTITY);
    for &unit in units {
        for (i, x) in Vec3::AXES.into_iter().enumerate() {
            for y in Vec3::AXES.into_iter().enumerate().filter(|(j, _)| *j != i).map(|(_, y)| y) {
                for (a, b) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                    let turn = Quat::from_mat3(&Mat3::from_cols(a * x, b * y, (a * x).cross(b * y)));
                    let is = (turn * from).abs() * unit as f32;
                    let off = (is / to.max(Vec3::splat(1e-6))).to_array().map(|r| r.ln().powi(2)).iter().sum::<f32>();
                    // A turn is worth a hundredth of a percent of size: less than any real difference.
                    let off = off + 1e-6 * turn.angle_between(Quat::IDENTITY);
                    if off < best.0 {
                        best = (off, unit, turn);
                    }
                }
            }
        }
    }
    (best.1, best.2)
}

/// What the picked part's controls ask for.
#[derive(Debug, Clone, PartialEq)]
pub enum CadPick {
    /// A file from a dialog, for this part or for all of its id.
    Choose {
        part: shown::Key,
        all: bool,
    },
    /// A quarter turn about an axis of the view.
    Turn {
        part: shown::Key,
        axis: usize,
    },
    /// The simple shape again.
    Remove(shown::Key),
    /// The user's folder of makers' files, picked in a dialog.
    Folder,
    NoFolder,
    /// The maker's page with the part's CAD data, in the user's browser.
    Page(String),
}

fn apply(state: &mut State, pick: CadPick) {
    match pick {
        CadPick::Folder => {
            if let Some(folder) = desk::dialog().pick_folder() {
                state.cad_folder = Some(folder.display().to_string());
                state.cad_files.look_in(state.cad_folder.as_deref());
            }
        }
        CadPick::NoFolder => {
            state.cad_folder = None;
            state.cad_files.look_in(None);
        }
        CadPick::Page(address) => {
            if let Err(why) = sim_app::places::show(Path::new(&address)) {
                state.model.say(why);
            }
        }
        CadPick::Choose { part, all } => {
            if let Some(path) = desk::dialog().add_filter("CAD", &KINDS).pick_file() {
                choose(state, part, all, &path);
            }
        }
        CadPick::Turn { part: (id, nth), axis } => {
            if let Some(entry) = entry_of(&state.model, id, nth) {
                let (part, number) = (entry.part.clone(), entry.number);
                put(&mut state.model, Some(entry.turned(axis)), &part, number);
            }
        }
        CadPick::Remove((id, nth)) => {
            if let Some(entry) = entry_of(&state.model, id, nth) {
                put(&mut state.model, None, &entry.part, entry.number);
            }
        }
    }
}

/// The config's entry a part is drawn by.
pub fn entry_of(model: &Model, id: &str, nth: usize) -> Option<Entry> {
    entries(model).ok()?.into_iter().filter(|e| e.is_for(id, nth)).max_by_key(|e| e.number.is_some())
}

/// Reads the file chosen for a part, to be fitted to it (`watch`).
pub fn choose(state: &mut State, (id, nth): shown::Key, all: bool, path: &Path) {
    let Some(part) = state.model.scene.parts.iter().filter(|p| p.id == id).nth(nth) else { return };
    let source = MeshSource::of(&state.model);
    let Some(home) = source.beside("") else { return };
    // A file beside the config or below it moves with it.
    let near = path.strip_prefix(&home).ok().filter(|_| !source.file.is_empty());
    let entry = Entry {
        part: id.to_string(),
        number: (!all).then_some(nth + 1),
        file: near.unwrap_or(path).to_string_lossy().replace('\\', "/"),
        scale: None,
        turn_deg: [0.0; 3],
        shift_m: [0.0; 3],
    };
    // A file on a share is not written into the config, which would not follow it there.
    let Some(file) = source.beside(&entry.file) else {
        return state.model.say(("ui-mesh-refused", entry.file));
    };
    // Chosen again it is read again: it may have been changed.
    state.cad_files.known.remove(&file);
    state.cad_files.take(&file);
    state.cad_files.fitting = Some((file, entry, part_transform(part).scale.abs()));
}

/// Sets the entry for a part (or all of an id) in place of the one before, or takes it away.
fn put(model: &mut Model, entry: Option<Entry>, part: &str, number: Option<usize>) {
    let mut all = match entries(model) {
        Ok(all) => all,
        // The user's own, which has a mistake in it: not to be written over.
        Err(why) => return model.say(("ui-mesh-entry-wrong", why)),
    };
    all.retain(|e| e.part != part || (number.is_some() && e.number != number));
    all.extend(entry);
    let all: Vec<String> = all.iter().map(Entry::toml).collect();
    model.set_value(&format!("scene.meshes = [{}]", all.join(", ")));
}

/// What a file holds of one colour; without a look of its own, the part's.
struct Body {
    mesh: Mesh,
    look: Option<StandardMaterial>,
}

impl Body {
    /// Triangles, corner by corner.
    fn of(points: Vec<Vec3>, normals: Vec<Vec3>, look: Option<StandardMaterial>) -> Self {
        let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, points)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
        // Both sides: a body whose surface has gaps, or whose file turns a face round, still shows.
        let look = look.map(|look| StandardMaterial { double_sided: true, cull_mode: None, ..look });
        Self { mesh, look }
    }
}

/// A CAD file's triangles by colour, turned from its z upright to the view's y; and how many of its shapes were left out.
fn bodies(kind: &str, bytes: &[u8]) -> Result<(Vec<Body>, usize), Message> {
    let up = |[x, y, z]: [f32; 3]| [x, z, -y];
    if kind == "stl" {
        let triangles: Vec<[Vec3; 3]> = stl(bytes)?.into_iter().map(|t| t.map(|p| Vec3::from_array(up(p)))).collect();
        let normals = facets::normals(&triangles, facets::CREASE).into_iter().flatten().collect();
        return Ok((vec![Body::of(triangles.into_iter().flatten().collect(), normals, None)], 0));
    }
    let model = step::read(bytes, step::TOLERANCE_M).map_err(|e| (e.key, e.detail))?;
    let mut colors: Vec<Option<[f32; 3]>> = Vec::new();
    for solid in &model.solids {
        if !colors.contains(&solid.color) {
            colors.push(solid.color);
        }
    }
    // One mesh for all bodies of a colour: a motor's file may have hundreds of screws.
    let of = |color: Option<[f32; 3]>| {
        let (mut points, mut normals) = (Vec::new(), Vec::new());
        for face in model.solids.iter().filter(|s| s.color == color).flat_map(|s| &s.faces) {
            let corners = || face.triangles.iter().flatten().map(|i| *i as usize);
            points.extend(corners().map(|i| Vec3::from_array(up(face.positions[i]))));
            normals.extend(corners().map(|i| Vec3::from_array(up(face.normals[i]))));
        }
        let look = color.map(|color| {
            let finish = look::bare(color);
            StandardMaterial {
                base_color: finish.tint(color),
                metallic: finish.metallic,
                perceptual_roughness: finish.roughness,
                reflectance: finish.reflectance,
                ..default()
            }
        });
        Body::of(points, normals, look)
    };
    Ok((colors.into_iter().map(of).collect(), model.skipped.len()))
}

/// The triangles of an STL file, binary or as text, in its own unit; those of no area are left out.
fn stl(bytes: &[u8]) -> Result<Vec<[[f32; 3]; 3]>, Message> {
    let wrong = |what: String| ("ui-mesh-stl-wrong", what);
    let count = bytes.get(80..84).map(|n| u32::from_le_bytes(n.try_into().unwrap()) as usize);
    // By its length: a binary file's header may begin with "solid" too.
    let mut out: Vec<[[f32; 3]; 3]> = if count.is_some_and(|n| bytes.len() - 84 >= n.saturating_mul(50) && n > 0) {
        let number = |at: &[u8]| f32::from_le_bytes(at.try_into().unwrap());
        let triangles = bytes[84..].as_chunks::<50>().0.iter().take(count.unwrap_or(0));
        let point = |t: &[u8], i: usize| std::array::from_fn(|k| number(&t[12 + 12 * i + 4 * k..][..4]));
        triangles.map(|t| std::array::from_fn(|i| point(t, i))).collect()
    } else {
        let text = std::str::from_utf8(bytes).map_err(|e| wrong(e.to_string()))?;
        let mut points = Vec::new();
        for (row, line) in text.lines().enumerate() {
            let mut words = line.split_ascii_whitespace();
            if words.next().is_some_and(|w| w.eq_ignore_ascii_case("vertex")) {
                let numbers: Vec<f32> = words.map_while(|w| w.parse().ok()).collect();
                points.push(<[f32; 3]>::try_from(numbers).map_err(|_| wrong(format!("{}: {line}", row + 1)))?);
            }
        }
        points.as_chunks::<3>().0.to_vec()
    };
    if out.iter().flatten().flatten().any(|v| !v.is_finite()) {
        return Err(wrong("NaN".into()));
    }
    out.retain(|t| {
        let [a, b, c] = t.map(Vec3::from_array);
        (b - a).cross(c - a) != Vec3::ZERO
    });
    if out.is_empty() { Err(("ui-mesh-empty", String::new())) } else { Ok(out) }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A box of an STL file, its edges and its lowest corner in the file's unit, as text or binary.
    pub fn stl_box(size: Vec3, low: Vec3, text: bool) -> Vec<u8> {
        let triangles = facets::triangles(&Cuboid::from_size(size).into());
        let at = |p: &Vec3| *p + size / 2.0 + low;
        if text {
            let mut out = "solid box\n".to_string();
            for t in &triangles {
                out += "facet normal 0 0 0\nouter loop\n";
                t.iter().map(at).for_each(|p| out += &format!("vertex {} {} {:e}\n", p.x, p.y, p.z));
                out += "endloop\nendfacet\n";
            }
            return (out + "endsolid box\n").into_bytes();
        }
        // A header that begins as a text file does, as some programs write it.
        let mut out = b"solid".to_vec();
        out.resize(80, b' ');
        out.extend((triangles.len() as u32).to_le_bytes());
        for t in &triangles {
            out.extend([0; 12]);
            t.iter().map(at).flat_map(|p| p.to_array()).for_each(|v| out.extend(v.to_le_bytes()));
            out.extend([0; 2]);
        }
        out
    }

    #[test]
    fn an_stl_file_is_read_as_text_and_binary_and_a_broken_one_refused() {
        let size = Vec3::new(1.0, 2.0, 3.0);
        let [text, binary] = [true, false].map(|text| stl(&stl_box(size, Vec3::ZERO, text)).unwrap());
        assert_eq!((text.len(), &text), (12, &binary));
        for (bytes, key) in [
            (&b"solid nothing\nendsolid"[..], "ui-mesh-empty"),
            (b"vertex 1 2\n", "ui-mesh-stl-wrong"),
            (&[0xff; 90], "ui-mesh-stl-wrong"),
        ] {
            assert_eq!(stl(bytes).unwrap_err().0, key);
        }
        // Three equal corners are no face.
        assert_eq!(stl(b"vertex 1 1 1\nvertex 1 1 1\nvertex 1 1 1\n").unwrap_err().0, "ui-mesh-empty");
    }

    /// By hand: a file 100 x 40 x 60 in mm for a part 0.04 x 0.1 x 0.06 m: its x becomes the part's y. A part of the
    /// file's own proportions is not turned, and one in inches is known by its size.
    #[test]
    fn a_file_is_turned_and_scaled_to_match_its_part() {
        let units = [1e-3, 1.0, 0.0254];
        let (scale, turn) = fit(Vec3::new(100.0, 40.0, 60.0), Vec3::new(0.04, 0.1, 0.06), &units);
        assert_eq!(scale, 1e-3);
        assert!((turn * Vec3::X).abs().abs_diff_eq(Vec3::Y, 1e-6), "{turn}");
        assert!((turn.angle_between(Quat::IDENTITY) - std::f32::consts::FRAC_PI_2).abs() < 1e-3, "the smallest turn");
        assert_eq!(fit(Vec3::new(2.0, 1.0, 3.0), Vec3::new(0.05, 0.026, 0.075), &units), (0.0254, Quat::IDENTITY));
    }

    /// A quarter turn turns the file about the part's middle, and four of them are none.
    #[test]
    fn four_quarter_turns_are_none() {
        let entry = Entry {
            part: "motor".into(),
            number: None,
            file: "a.stl".into(),
            scale: None,
            turn_deg: [90.0, 0.0, 90.0],
            shift_m: [0.01, 0.02, -0.03],
        };
        let point = Vec3::new(5.0, -7.0, 11.0);
        for axis in 0..3 {
            let quarter = Quat::from_axis_angle(Vec3::AXES[axis], std::f32::consts::FRAC_PI_2);
            let mut turned = entry.clone();
            for _ in 0..4 {
                let before = turned.place() * point;
                turned = turned.turned(axis);
                assert!((turned.place() * point).abs_diff_eq(quarter * before, 1e-5));
            }
            assert!((turned.place() * point).abs_diff_eq(entry.place() * point, 1e-5));
        }
    }

    /// Names of other computers and of devices, in each way of writing them: decided by the text, so nothing here is
    /// opened or asked for. The names of the parts and frames, which a file may give too, lead nowhere else either.
    #[test]
    fn a_config_leads_to_no_other_computer() {
        let shares = [
            r"\\sim.invalid\share\x.glb",
            "//sim.invalid/share/x.glb",
            r"\/sim.invalid\share\x.glb",
            r"/\sim.invalid/share/x.glb",
            r"\\?\UNC\sim.invalid\share\x.glb",
            "//?/UNC/sim.invalid/share/x.glb",
            r"\??\UNC\sim.invalid\share\x.glb",
            r"\\.\UNC\sim.invalid\share\x.glb",
            r"\\.\pipe\x.glb",
            r"\\?\GLOBALROOT\x.glb",
            // `push` made shares of these.
            r"\\?\C:\//sim.invalid/share/x.glb",
            r"\\?\C:\a\//sim.invalid/x.glb",
            r"\\?\c:/\sim.invalid\x.glb",
        ];
        let entry = |file: &str| Entry {
            part: "motor".into(),
            number: None,
            file: file.into(),
            scale: None,
            turn_deg: [0.0; 3],
            shift_m: [0.0; 3],
        };
        let home = std::env::temp_dir();
        let source = |file: &str, dir: Option<&str>| MeshSource {
            file: home.join("machine.toml").to_string_lossy().into_owned(),
            dir: dir.map(str::to_string),
            entries: vec![entry(file)],
            ..default()
        };
        for share in shares {
            let of = source(share, Some(share));
            assert_eq!(of.beside(share), None, "{share}");
            assert_eq!(of.mesh("motor", 0), None, "{share}");
            assert_eq!(of.mesh("belt", 0), None, "{share}");
            assert_eq!(of.refused(), [format!("scene.meshes_dir: {share}"), format!("scene.meshes, motor: {share}")]);
        }
        for id in [r"\\sim.invalid\share\x", "//sim.invalid/x", "../x", "..", "a/b", "C:x", ""] {
            assert_eq!(source("a.glb", Some("cad")).mesh(id, 0), None, "{id}");
        }
        // What the user's own files are named by stays.
        let full = home.join("a.glb");
        for good in ["a.glb", "cad/a.glb", "../a.glb", full.to_str().unwrap()] {
            let of = source(good, None);
            assert_eq!(of.mesh("motor", 0).unwrap().file, home.join(good), "{good}");
            assert!(of.refused().is_empty(), "{good}");
        }
        assert!(local(r"C:\cad\a.glb") && local("/home/cad/a.glb"));
    }

    /// What is told by the file's name and size; the rest is `glb`'s.
    #[test]
    fn a_file_too_large_or_of_another_kind_is_not_read() {
        let folder = std::env::temp_dir().join(format!("sim-app-check-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        for (name, long, why) in [
            ("a.stl", 5, Some("ui-mesh-empty")),
            ("a.gltf", 2, Some("ui-mesh-unreadable")),
            ("a.glb", 0, Some("ui-mesh-unreadable")),
            ("b.stl", MOST + 1, Some("ui-mesh-too-large")),
            ("b.GLB", MOST + 1, Some("ui-mesh-too-large")),
        ] {
            std::fs::File::create(folder.join(name)).unwrap().set_len(long).unwrap();
            assert_eq!(read(&folder.join(name)).err().map(|why| why.0), why, "{name}");
        }
        std::fs::remove_dir_all(&folder).unwrap();
    }
}
