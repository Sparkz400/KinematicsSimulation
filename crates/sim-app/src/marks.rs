//! What is drawn into the scene to be read, not seen: the forces and torques as solid arrows, the part that touches an
//! obstacle and the parts a fault acts on.

use crate::look::{is, is_mark, place, size_of};
use crate::solid::{Solid, bent_arrow, straight_arrow};
use crate::*;
use bevy::camera::visibility::NoFrustumCulling;

/// The motors' torques: a violet none of the palette's meaning colours is near.
pub const TORQUE: egui::Color32 = egui::Color32::from_rgb(178, 140, 255);

/// What the motors can do at the tool: a blue of its own.
const ABILITY: egui::Color32 = egui::Color32::from_rgb(90, 160, 255);

/// The unit the motors' torque signals are in.
pub const TORQUE_UNIT: &str = "N m";

/// How large the arrows are drawn on this machine: as they are on one of a metre and a half, and larger or smaller with
/// the machine, so that a crane's are seen and a small stage's do not hide it.
pub fn scale(bounds: Option<(Vec3, Vec3)>) -> f32 {
    bounds.map_or(1.0, |(low, high)| ((high - low).length() / 1.5).clamp(0.4, 12.0))
}

/// How far round a motor's axis a torque's arrow goes, in radians: growing with the torque's order of magnitude, a
/// tenth of a newton metre an eighth of a turn, a hundred and more three quarters.
pub fn torque_turn(torque: f32) -> f32 {
    std::f32::consts::TAU * (0.125 + 0.625 * ((torque.abs() / 0.1).max(1.0).log10() / 3.0).min(1.0))
}

/// Each turning motor's torque at the time shown: the motor's part among the scene's, N m. A linear motor's force, the
/// torque of coils without a shaft for an arrow to go round (a planar motor's, which turn its mover) and one too small to
/// matter are left out.
pub fn torques(state: &State, scene: &Scene) -> Vec<(usize, f64)> {
    let session = &state.model.session;
    let history = &state.model.history;
    let row = history.get(history.first_at(scene.time).min(history.len().saturating_sub(1)));
    let Some(row) = row else { return Vec::new() };
    let parts = scene.parts.iter().enumerate().filter(|(_, p)| p.id == "motor").map(|(i, _)| i);
    session
        .motors
        .iter()
        .zip(parts)
        .filter(|(_, part)| on_a_shaft(scene, *part))
        .filter_map(|(motor, part)| {
            let id = format!("motor.{}.torque", motor.id);
            let k = session.signals.iter().position(|s| s.id == id && s.unit == TORQUE_UNIT)?;
            row.get(k).filter(|t| t.abs() >= 0.01).map(|t| (part, *t))
        })
        .collect()
}

/// Whether the motor whose housing is the scene's part `housing` has a rotor: its own bar is the first after its housing.
fn on_a_shaft(scene: &Scene, housing: usize) -> bool {
    scene.parts[housing..].iter().any(|p| p.id == "rotor-bar")
}

/// Where a motor's torque arrow goes: round its shaft at the flange, upright about its axis; and how far it reaches.
pub fn torque_place(part: &Part) -> (Transform, f32) {
    let size = size_of(part);
    // The part's own -y, which its shaft points along, as `look::place` has it.
    let axis = if matches!(part.shape, Shape::Box { .. }) { Vec3::Z } else { Vec3::Y };
    let across = size * (Vec3::ONE - axis.abs());
    let at = place(part);
    let middle = at.translation + at.rotation * (axis * (size * axis.abs()).element_sum() * 0.36);
    (
        Transform::from_translation(middle).with_rotation(solid::upright((at.rotation * axis).normalize())),
        0.62 * across.length(),
    )
}

/// Which way round its shaft a motor's torque arrow goes: the way the rotor is drawn to turn with it.
fn sense(motor: &Part, torque: f64) -> f32 {
    if motor.reversed { -torque.signum() as f32 } else { torque.signum() as f32 }
}

/// The meshes of the arrows, one per colour, made anew while they are shown and something moves.
pub fn draw_arrows(
    state: Res<State>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawn: Local<Option<[(Entity, Handle<Mesh>); 2]>>,
    mut visible: Query<&mut Visibility>,
    mut last: Local<Vec<[f32; 6]>>,
) {
    let scene = &state.drawn;
    let on = state.overlays.forces;
    let scale = scale(state.bounds);
    // What they are drawn from: another, and they are made anew.
    let mut from: Vec<[f32; 6]> = Vec::new();
    let mut solids = [Solid::new(Vec3::Y), Solid::new(Vec3::Y)];
    if on {
        for arrow in &scene.arrows {
            let (at, force) = (to_bevy(arrow.pos), to_bevy(arrow.force));
            if force.length() > 0.5 {
                from.push([at.x, at.y, at.z, force.x, force.y, force.z]);
                let place =
                    Transform::from_translation(at).with_rotation(Quat::from_rotation_arc(Vec3::Y, force.normalize()));
                solids[0].add(&straight_arrow(arrow_length(force.length()) * scale, 0.0045 * scale), place);
            }
        }
        for (part, torque) in torques(&state, scene) {
            let (place, reach) = torque_place(&scene.parts[part]);
            let (at, turn) = (place.translation, torque_turn(torque as f32) * sense(&scene.parts[part], torque));
            let axis = place.rotation * Vec3::Y * turn;
            from.push([at.x, at.y, at.z, axis.x, axis.y, axis.z]);
            solids[1].add(&bent_arrow(reach, 0.0045 * scale, turn), place);
        }
    }
    let drawn = drawn.get_or_insert_with(|| {
        [ui::over_limit(), TORQUE].map(|color| {
            let mesh = meshes.add(straight_arrow(1.0, 0.1).mesh());
            let color = palette(color);
            // Lit from within a little: an arrow keeps its colour in the machine's shade.
            let material = materials.add(StandardMaterial {
                base_color: color,
                emissive: color.to_linear() * 0.35,
                perceptual_roughness: 0.55,
                ..default()
            });
            let bundle =
                (Mesh3d(mesh.clone()), MeshMaterial3d(material), Visibility::Hidden, NotShadowCaster, NoFrustumCulling);
            (commands.spawn((bundle, Annotation)).id(), mesh)
        })
    });
    if *last == from {
        return;
    }
    *last = from;
    for ((entity, mesh), solid) in drawn.iter().zip(solids) {
        if let Ok(mut visible) = visible.get_mut(*entity) {
            *visible = if solid.is_empty() { Visibility::Hidden } else { Visibility::Inherited };
        }
        // Bevy warns of a mesh with nothing in it.
        if !solid.is_empty() {
            let _ = meshes.insert(mesh, solid.mesh());
        }
    }
}

/// What the motors can do at the tool (`Overlays::ability`): a see-through body of blue as far across as the machine's
/// arrows are long, its edges, and the textbook's ellipse in it as a pale line.
pub fn draw_ability(
    state: Res<State>,
    mut gizmos: Gizmos<PathGizmos>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawn: Local<Option<(Entity, Handle<Mesh>)>>,
    mut visible: Query<&mut Visibility>,
    mut last: Local<Option<(std::sync::Arc<sim_app::model::Ability>, f32)>>,
) {
    let ability = state.overlays.ability.and_then(|quantity| state.model.ability(state.timeline.time, quantity));
    let hide = |drawn: &Option<(Entity, Handle<Mesh>)>, visible: &mut Query<&mut Visibility>, on: bool| {
        if let Some(mut v) = drawn.as_ref().and_then(|(entity, _)| visible.get_mut(*entity).ok()) {
            v.set_if_neq(if on { Visibility::Inherited } else { Visibility::Hidden });
        }
    };
    let Some(ability) = ability.filter(|a| a.1.most > 0.0) else {
        hide(&drawn, &mut visible, false);
        *last = None;
        return;
    };
    let (at, body) = (to_bevy(ability.0), &ability.1);
    let size = 0.3 * scale(state.bounds) / body.most as f32;
    let place = |p: [f64; 3]| at + to_bevy(p) * size;
    let edge = palette(ABILITY).with_alpha(0.7);
    // The stiffness is round: its many small faces have no edges to show.
    if body.faces.len() < 100 {
        body.faces.iter().for_each(|f| gizmos.linestrip(f.iter().chain(f.first()).map(|p| place(*p)), edge));
    }
    if let Some([a, b]) = body.line {
        gizmos.line(place(a), place(b), edge);
    }
    let pale = Color::WHITE.with_alpha(0.45);
    for (i, a) in body.ellipse.iter().enumerate() {
        for b in &body.ellipse[i + 1..] {
            let on = |k: i32| {
                let (s, c) = (std::f64::consts::TAU * f64::from(k) / 48.0).sin_cos();
                place(std::array::from_fn(|n| a[n] * c + b[n] * s))
            };
            gizmos.linestrip((0..=48).map(on), pale);
        }
    }
    if last.as_ref().is_some_and(|(of, was)| std::sync::Arc::ptr_eq(of, &ability) && *was == size) {
        return;
    }
    let mut solid = Solid::new(Vec3::Y);
    body.faces.iter().for_each(|f| solid.face(&f.iter().map(|p| place(*p)).collect::<Vec<_>>()));
    // A line alone has no faces, and Bevy warns of a mesh with nothing in it.
    let any = !solid.is_empty();
    if any {
        match &*drawn {
            Some((_, mesh)) => {
                let _ = meshes.insert(mesh, solid.mesh());
            }
            None => {
                let mesh = meshes.add(solid.mesh());
                let material = materials.add(StandardMaterial {
                    base_color: palette(ABILITY).with_alpha(0.22),
                    alpha_mode: AlphaMode::Blend,
                    unlit: true,
                    cull_mode: None,
                    ..default()
                });
                let look = (Mesh3d(mesh.clone()), MeshMaterial3d(material), NotShadowCaster, NoFrustumCulling);
                *drawn = Some((commands.spawn((look, Visibility::Inherited, Annotation)).id(), mesh));
            }
        }
    }
    hide(&drawn, &mut visible, any);
    *last = Some((ability, size));
}

/// Something drawn to be read: a click goes through it.
#[derive(Component)]
pub struct Annotation;

/// The part that touches an obstacle: the one nearest to where the scene says the two meet. `None` while nothing does.
pub fn touching(scene: &Scene) -> Option<usize> {
    let (at, ..) = scene.clearance.filter(|_| scene.obstacles.iter().any(|o| o.contact))?;
    let at = to_bevy(at);
    let away = |part: &Part| {
        let (place, half) = (place(part), size_of(part) / 2.0);
        let own = place.rotation.inverse() * (at - place.translation);
        (own.abs() - half).max(Vec3::ZERO).length()
    };
    let parts = scene.parts.iter().enumerate().filter(|(_, p)| !is_mark(p) && p.id != "belt");
    // Among several it lies in, the smallest is the one that says most.
    parts
        .min_by(|(_, a), (_, b)| {
            let volume = |p: &Part| size_of(p).element_product();
            away(a).total_cmp(&away(b)).then(volume(a).total_cmp(&volume(b)))
        })
        .map(|(i, _)| i)
}

/// The scene's part a fault of the config acts on (its `part`, "motor.a" or "gearbox"), or `None` for one the scene does
/// not show (the supply, the field bus). `motors` are the machine's motors in the order the scene draws them.
pub fn faulty(parts: &[Part], motors: &[&str], fault: &str) -> Option<usize> {
    let (kind, which) = fault.split_once('.').unwrap_or((fault, ""));
    let words: &[&str] = match kind {
        "motor" | "drive" => &["motor"],
        "gearbox" => &["gearbox"],
        "belt" => &["belt"],
        "cable" | "rope" => &["cable", "rope"],
        "screw" => &["screw"],
        "rack" => &["rack"],
        "idler" => &["idler", "pulley"],
        "guide" => &["carriage", "slider", "trolley", "rail"],
        "cylinder" => &["cylinder"],
        "payload" | "gripper" => &["payload"],
        "rod" => &["rod"],
        "hook" => &["hook"],
        "roll" => &["roll"],
        "cardan" => &["cardan"],
        "telescope" => &["shaft"],
        "web" => &["web"],
        "dancer" => &["dancer"],
        "cable_chain" => &["chain"],
        _ => return None,
    };
    let nth = motors.iter().position(|m| *m == which);
    let nth = nth.or_else(|| which.parse::<usize>().ok()?.checked_sub(1)).unwrap_or(0);
    // The first word that names a part: a guide is shown by its carriage where there is one.
    let of = |word: &&str| -> Option<usize> {
        let found: Vec<usize> =
            parts.iter().enumerate().filter(|(_, p)| !is_mark(p) && is(p, &[*word])).map(|(i, _)| i).collect();
        found.get(nth).or(found.first()).copied()
    };
    words.iter().find_map(of)
}

/// The time of the scene shown.
fn shown_time(state: &State) -> f64 {
    state.drawn.time
}

/// Whether the machine's belt is cut by the time shown (the config's fault "belt" / "cut", which acts from half on).
pub fn belt_cut(state: &State) -> bool {
    let now = shown_time(state);
    state
        .model
        .fault_list()
        .iter()
        .any(|f| f.part == "belt" && f.kind == "cut" && f.severity >= 0.5 && f.start_s <= now)
}

/// The signs that say in the view what its colours say: at each part drawn close to its limit or over it (the load view)
/// its share, and where the travelled path is farthest past the tolerance its error.
pub fn signs(state: &State, scene: &Scene) -> Vec<(Vec3, String)> {
    let mut signs = Vec::new();
    if state.overlays.load && !state.model.views.machine_hidden() {
        // One of a belt's many strips and teeth is enough.
        let mut seen: Vec<&str> = Vec::new();
        for part in &scene.parts {
            let nth = seen.iter().filter(|id| **id == part.id).count();
            seen.push(part.id);
            if (nth > 0 && part.id.starts_with("belt")) || part.id == "belt-tooth" {
                continue;
            }
            if let Some(text) = ui::load_text(&state.model, part.id, nth) {
                signs.push((part_transform(part).translation, text));
            }
        }
    }
    let by = ui::TrailColor::FollowingError;
    if let Some(limit) = state.overlays.tolerance.filter(|_| state.overlays.trail == by) {
        let error = |p: &TrailPoint| trail_value(p, by);
        let worst = state.trail_points.iter().max_by(|a, b| error(a).total_cmp(&error(b)));
        signs.extend(
            worst
                .filter(|p| error(p) > limit)
                .map(|p| (to_bevy(p.at), format!("{} {:.3} mm", ui::sign(ui::over_limit()), 1e3 * error(p)))),
        );
    }
    signs
}

/// The scene's parts the config's faults act on by the time shown, with what the faults panel calls each.
pub fn faults(state: &State, scene: &Scene) -> Vec<(usize, String)> {
    let list = state.model.fault_list();
    if list.is_empty() || state.model.views.machine_hidden() {
        return Vec::new();
    }
    let now = shown_time(state);
    let motors: Vec<&str> = state.model.session.motors.iter().map(|m| m.id).collect();
    list.iter()
        .filter(|f| f.severity > 0.0 && f.start_s <= now)
        .filter_map(|f| Some((faulty(&scene.parts, &motors, &f.part)?, format!("{} / {}", f.part, f.kind))))
        .collect()
}

/// The tool's way through the recorded scenes (`State::recorded`) with its speed, for a machine that runs its cycle and
/// no path; none where the tool has not moved.
pub fn recent(recorded: &Scenes) -> Vec<TrailPoint> {
    let mut points: Vec<TrailPoint> = Vec::new();
    for (time, scene) in recorded {
        let Some(at) = scene.tool else { continue };
        let speed = points.last().map_or(0.0, |last| {
            (0..3).map(|i| (at[i] - last.at[i]).powi(2)).sum::<f64>().sqrt() / (time - last.time).max(1e-9)
        });
        points.push(TrailPoint { at, planned: scene.planned.unwrap_or(at), speed, time: *time });
    }
    // The first came at the speed it goes on with.
    if let [first, second, ..] = &mut points[..] {
        first.speed = second.speed;
    }
    if points.iter().all(|p| p.speed == 0.0) { Vec::new() } else { points }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::{Aabb, Obstacle};

    fn part(id: &'static str, pos: [f64; 3]) -> Part {
        Part::new(id, Shape::Box { size: [0.1, 0.1, 0.1] }, pos, [0.5; 3])
    }

    /// On every machine and machine file, with every motor that turns: the bar on the rotor's end goes round the way the
    /// torque's arrow points while the motor's torque and speed have the same sign, as they have while it speeds up.
    #[test]
    fn a_torque_arrow_points_the_way_its_motor_speeds_up() {
        let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines");
        let mut files: Vec<_> = std::fs::read_dir(folder).unwrap().map(|f| f.unwrap().path()).collect();
        files.retain(|f| f.extension().is_some_and(|e| e == "toml"));
        let files = files.iter().map(|f| sim_machines::load_file(f).unwrap_or_else(|e| panic!("{e}")));
        for entry in MACHINES.iter().copied().chain(files) {
            let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
            sim.command(Command::StartCycle).unwrap();
            let signals: Vec<String> = sim.signal_infos().into_iter().map(|s| s.id).collect();
            let turns: Vec<bool> = (0..sim.machine.motors().len()).map(|k| !sim.machine.motor_linear(k)).collect();
            let mut met = vec![0; turns.len()];
            for _ in 0..60 {
                if met.iter().zip(&turns).all(|(m, t)| *m > 1 || !t) {
                    break;
                }
                sim.run(0.05, |_| {});
                let (mut row, mut before, mut after) = (Vec::new(), Scene::default(), Scene::default());
                sim.sample(&mut row);
                sim.scene(&mut before);
                sim.run(1e-3, |_| {});
                sim.scene(&mut after);
                let housings = before.parts.iter().enumerate().filter(|(_, p)| p.id == "motor").map(|(i, _)| i);
                for ((k, motor), housing) in sim.machine.motors().iter().enumerate().zip(housings) {
                    let of = |what: &str| signals.iter().position(|s| *s == format!("motor.{}.{what}", motor.id));
                    let (torque, speed) = (row[of("torque").unwrap()], row[of("speed").unwrap()]);
                    // Its own bar is the first one after its housing.
                    let Some(bar) = (housing..before.parts.len()).find(|&i| before.parts[i].id == "rotor-bar") else {
                        // Coils that turn a mover: no motor of the machine has a rotor, and the app draws no arrow.
                        let coils = !before.parts.iter().any(|p| p.id == "rotor-bar");
                        assert!(!turns[k] || coils, "{}: motor {} has no bar", entry.id, motor.id);
                        assert!(!on_a_shaft(&before, housing));
                        continue;
                    };
                    if !turns[k] || torque * speed <= 0.0 || speed.abs() < 5.0 {
                        continue;
                    }
                    let (from, to) = (&before.parts[bar], &after.parts[bar]);
                    // The bar's own x goes round the arrow's axis.
                    let [x, later] = [from, to].map(|p| to_bevy(p.axes()[0]));
                    let part = &before.parts[housing];
                    let axis = torque_place(part).0.rotation * Vec3::Y * sense(part, torque);
                    assert!(x.cross(later).dot(axis) > 0.0, "{}: motor {}'s arrow points back", entry.id, motor.id);
                    met[k] += 1;
                }
            }
            println!("{}: {met:?}", entry.id);
            assert!(met.iter().zip(&turns).any(|(m, t)| *m > 0 || !t), "{}: no motor was seen to speed up", entry.id);
        }
    }

    /// By hand: 0.1 N m and less is an eighth of a turn, 100 N m and more three quarters, 10^0.5 N m, half way between
    /// them in orders of magnitude, 0.4375 of one.
    #[test]
    fn a_torques_arrow_grows_with_its_order_of_magnitude() {
        for (torque, turn) in [(0.01, 0.125), (0.1, 0.125), (-10f32.powf(0.5), 0.4375), (100.0, 0.75), (1e4, 0.75)] {
            assert!((torque_turn(torque) / std::f32::consts::TAU - turn).abs() < 1e-5, "{torque}");
        }
    }

    #[test]
    fn a_fault_is_marked_on_the_part_it_acts_on() {
        let parts = ["motor", "rotor-bar", "gearbox", "motor", "belt", "belt", "carriage"].map(|id| part(id, [0.0; 3]));
        let of = |fault| faulty(&parts, &["a", "b"], fault);
        assert_eq!((of("motor.a"), of("motor.b"), of("drive.2")), (Some(0), Some(3), Some(3)));
        assert_eq!((of("gearbox"), of("belt.2"), of("guide")), (Some(2), Some(5), Some(6)));
        // A machine with fewer of them than the fault counts shows it on the one it has; what is not drawn is not marked.
        assert_eq!((of("gearbox.b"), of("supply"), of("cable.1")), (Some(2), None, None));
    }

    /// The part marked is the one the contact lies on, and none while the obstacles are clear of the machine.
    #[test]
    fn the_part_that_touches_an_obstacle_is_found() {
        let aabb = Aabb { centre: [1.0, 0.0, 0.0], size: [0.1; 3] };
        let mut scene = Scene {
            parts: vec![part("beam", [0.0; 3]), part("tool", [0.9, 0.0, 0.0])],
            obstacles: vec![Obstacle { name: "wall".into(), aabb, contact: true, ..Default::default() }],
            clearance: Some(([0.95, 0.0, 0.0], [0.95, 0.0, 0.0], 0.0)),
            ..Default::default()
        };
        assert_eq!(touching(&scene), Some(1));
        scene.obstacles[0].contact = false;
        assert_eq!(touching(&scene), None);
    }

    /// 30 mm in 0.1 s are 0.3 m/s; a machine that stands still draws no line.
    #[test]
    fn the_tools_last_way_has_its_speed() {
        let at = |x: f64| Scene { tool: Some([x, 0.0, 0.0]), ..Default::default() };
        let way = recent(&Scenes::from([(1.0, at(0.0)), (1.1, at(0.03)), (1.2, at(0.03))]));
        let speeds: Vec<f64> = way.iter().map(|p| (p.speed * 1e6).round() / 1e6).collect();
        assert_eq!(speeds, [0.3, 0.3, 0.0]);
        assert!(recent(&Scenes::from([(1.0, at(0.2)), (1.1, at(0.2))])).is_empty());
    }
}
