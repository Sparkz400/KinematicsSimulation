//! What looks into the machine in the 3D view: the section, parts hidden and shown alone, measuring, the camera going with
//! the tool, and the body of the places it reaches.

use super::*;
use crate::measure::{Anchor, Between};
use crate::section::{CutMaterial, Halved};

const SHIFT: (KeyCode, Key) = (KeyCode::ShiftLeft, Key::Shift);

impl Driver {
    fn letter(&mut self, code: KeyCode, c: &str) {
        self.key(code, Key::Character(c.into()));
        self.frames(2);
    }

    /// The machine set up so that nothing moves by itself, and a click on the middle of the first part `id`.
    fn click_part(&mut self, id: &str) -> Vec2 {
        let at = to_bevy(self.state().drawn.parts.iter().find(|p| p.id == id).expect("in the scene").pos);
        let at = self.on_screen(at);
        self.click_at(at);
        self.frames(2);
        at
    }

    fn visible(&self, i: usize) -> bool {
        let entity = self.state().parts[i].0;
        *self.app.world().get::<Visibility>(entity).unwrap() != Visibility::Hidden
    }

    pub fn says(&mut self, text: &str) -> bool {
        self.widgets().iter().any(|w| w.label.contains(text) || w.value.contains(text))
    }

    fn count<C: Component>(&mut self) -> usize {
        let world = self.app.world_mut();
        world.query::<&C>().iter(world).count()
    }
}

/// The key puts every part's cut material in the place of its own and back; what is cut away is clicked through.
#[test]
fn a_section_cuts_every_part_and_the_clicks_on_it() {
    let mut d = Driver::new();
    d.click_part("payload");
    assert!(d.state().panels.part.is_some());
    let whole = d.count::<MeshMaterial3d<StandardMaterial>>();
    d.letter(KeyCode::KeyX, "x");
    let section = d.state().overlays.section.expect("on");
    assert_eq!((section.axis, section.before), (1, true), "open towards the front");
    d.frames(2);
    let cut = d.count::<MeshMaterial3d<CutMaterial>>();
    let faces = d.count::<crate::section::Face>();
    assert!(faces > 10 && d.count::<Halved>() == cut - faces, "{faces} of {cut}");
    let entities: Vec<Entity> = d.state().parts.iter().map(|p| p.0).collect();
    let world = d.app.world();
    let drawn = |e: &&Entity| world.get::<Mesh3d>(**e).is_some();
    assert!(entities.iter().filter(drawn).all(|e| world.get::<MeshMaterial3d<CutMaterial>>(*e).is_some()));
    // Through the middle of the payload, a cube without its bevels: the face is the square, in the plane, and gone with the
    // part when that is hidden; where the plane misses the part it has none.
    let payload = d.state().drawn.parts.iter().position(|p| p.id == "payload").unwrap();
    let (entity, part) = (d.state().parts[payload].0, d.state().drawn.parts[payload].clone());
    let Shape::Box { size } = part.shape else { panic!("a box") };
    let face_at = |d: &mut Driver, at: f64| {
        d.state_mut().overlays.section = Some(crate::section::Section { axis: 1, at, before: true });
        d.frames(3);
        let world = d.app.world_mut();
        let mut faces = world.query_filtered::<(&ChildOf, &Mesh3d, &GlobalTransform), With<crate::section::Face>>();
        let (_, mesh, place) = faces.iter(world).find(|(of, ..)| of.0 == entity)?;
        let mesh = world.resource::<Assets<Mesh>>().get(&mesh.0).unwrap();
        let corners: Vec<Vec3> = sim_app::facets::triangles(mesh).concat();
        Some(corners.into_iter().map(|c| place.transform_point(c)).collect::<Vec<_>>())
    };
    let corners = face_at(&mut d, part.pos[1]).expect("cut");
    let plane = -part.pos[1] as f32;
    assert!(corners.iter().all(|c| (c.z - plane).abs() < 1e-3), "in the plane");
    let area: f32 = corners.as_chunks::<3>().0.iter().map(|[a, b, c]| (b - a).cross(c - a).z / 2.0).sum();
    assert!((area / (size[0] * size[2]) as f32 - 1.0).abs() < 0.02, "{area} of {size:?}");
    assert!(face_at(&mut d, part.pos[1] + size[1]).is_none());
    // Everything taken away: a click meets nothing.
    d.state_mut().overlays.section = Some(crate::section::Section { axis: 0, at: 99.0, before: true });
    d.frames(2);
    d.click_part("payload");
    assert_eq!(d.state().panels.part, None);
    d.letter(KeyCode::KeyX, "x");
    d.frames(2);
    assert_eq!(d.count::<MeshMaterial3d<CutMaterial>>(), 0);
    assert_eq!(d.count::<MeshMaterial3d<StandardMaterial>>(), whole);
    d.click_part("payload");
    assert!(d.state().panels.part.is_some());
}

/// The plane's sides, by hand: open towards the front, what lies at lower y is gone; a look from there starts at the plane.
#[test]
fn a_look_starts_where_the_section_does() {
    let section = crate::section::Section { axis: 1, at: 0.2, before: true };
    let from = to_bevy([0.0, -3.0, 0.5]);
    let into = Ray3d { origin: from, direction: Dir3::new(to_bevy([0.0, 1.0, 0.0])).unwrap() };
    let left = section.ray(into).unwrap();
    assert!(left.origin.distance(to_bevy([0.0, 0.2, 0.5])) < 1e-6);
    let away = Ray3d { direction: -into.direction, ..into };
    assert!(section.ray(away).is_none(), "looks only at what is gone");
    let behind = Ray3d { origin: to_bevy([0.0, 1.0, 0.0]), ..into };
    assert_eq!(section.ray(behind), Some(behind));
}

/// A part clicked is hidden, said to be so with the controls folded, clicked through, and still in the scene the checks go
/// by; and shown again, alone, and with all the others.
#[test]
fn a_part_is_hidden_shown_alone_and_shown_again() {
    let mut d = Driver::new();
    // A straight beam: the sagging one's pieces push the carriage out of sight in the list of parts.
    let sagging = d.state().drawn.parts.len();
    d.state_mut().model.set_param("effects.beam_sag", toml::Value::Boolean(false));
    d.wait("the straight beam drawn", |d| d.state().drawn.parts.len() < sagging);
    d.settle();
    let index = d.state().drawn.parts.iter().position(|p| p.id == "payload").unwrap();
    let said = d.state().model.tr.tr_arg("ui-parts-hidden", "1");
    assert!(!d.says(&said));
    d.click_part("payload");
    assert_eq!(d.state().panels.part, Some(("payload", 0)));
    let count = d.state().drawn.parts.len();
    d.letter(KeyCode::KeyH, "h");
    assert!(!d.visible(index) && d.says(&said));
    assert_eq!(d.state().drawn.parts.len(), count);
    d.click_part("payload");
    assert_ne!(d.state().panels.part, Some(("payload", 0)), "clicked through");
    d.button_of("ui-parts-all");
    d.frames(2);
    assert!(d.visible(index) && !d.says(&said));

    d.click_part("payload");
    d.letter(KeyCode::KeyI, "i");
    d.frames(1);
    let shown = (0..count).filter(|i| d.visible(*i)).count();
    assert_eq!((shown, d.visible(index)), (1, true));
    // In the list the next is ticked too.
    d.state_mut().overlays.controls = true;
    d.settle();
    d.button_of("ui-parts");
    d.settle();
    let other = d.tr("part-carriage");
    d.click(Role::CheckBox, &other);
    d.frames(2);
    assert!((0..count).filter(|i| d.visible(*i)).count() > 1);
    d.hold(SHIFT.0, SHIFT.1, true);
    d.letter(KeyCode::KeyH, "H");
    d.hold(SHIFT.0, SHIFT.1, false);
    d.frames(2);
    assert!((0..count).all(|i| d.visible(i)));
}

/// Two parts clicked are measured surface to surface, and the reading is another when one of them has moved. Escape puts the
/// tool away.
#[test]
fn a_reading_follows_the_parts() {
    let mut d = Driver::new();
    d.state_mut().model.set_exaggeration(1.0);
    d.letter(KeyCode::KeyM, "m");
    assert!(d.state().measure.is_some());
    let label = d.tr("ui-measure-parts");
    d.click(Role::RadioButton, &label);
    d.settle();
    d.click_part("payload");
    let first = d.state().measure.as_ref().unwrap().picks[0].on;
    assert_eq!(first, Anchor::Part("payload", 0));
    // The motor is far from it, and does not move with it.
    let motor = d.state().drawn.parts.iter().filter(|p| p.id == "motor").count();
    assert!(motor > 0);
    d.click_part("motor");
    let measure = d.state().measure.clone().unwrap();
    assert_eq!((measure.between, measure.picks.len()), (Between::Parts, 2), "{measure:?}");
    d.wait("a reading", |d| d.state().reading.is_some());
    let before = d.state().reading.unwrap();
    assert!(before.distance > 0.01 && !before.overlap, "{before:?}");
    let shown = ui::inspect::said(&d.state().model, Between::Parts, &before)[0].clone();
    assert!(d.says(&shown), "{shown}");
    assert_eq!(d.state().panels.part, None, "measuring picks no part to inspect");
    d.state_mut().model.command(Command::StartCycle);
    d.wait("another reading", |d| d.state().reading.is_some_and(|r| (r.distance - before.distance).abs() > 0.02));
    d.key(KeyCode::Escape, Key::Escape);
    d.frames(2);
    assert!(d.state().measure.is_none() && d.state().reading.is_none());
}

/// The camera goes with the tool, which stays where it is seen; let go, it stays where it is.
#[test]
fn the_camera_goes_with_the_tool() {
    let mut d = Driver::new();
    d.letter(KeyCode::KeyF, "f");
    d.camera_still();
    d.state_mut().model.command(Command::StartCycle);
    let start = d.state().drawn.tool.unwrap();
    d.wait("the tool gone some way", |d| {
        let tool = d.state().drawn.tool.unwrap();
        (tool[0] - start[0]).hypot(tool[2] - start[2]) > 0.1
    });
    let tool = to_bevy(d.state().drawn.tool.unwrap());
    let (seen, way) = (camera(&mut d), d.state().orbit);
    let ahead = (tool - seen.translation).normalize();
    assert!(ahead.dot(*seen.forward()) > 0.99999, "in the middle of the picture: {ahead} {:?}", seen.forward());
    assert!(way.target.distance(tool) < 1e-5);
    d.letter(KeyCode::KeyF, "f");
    d.camera_still();
    let stays = camera(&mut d);
    let there = d.state().drawn.tool.unwrap();
    d.wait("the tool gone on", |d| {
        let tool = d.state().drawn.tool.unwrap();
        (tool[0] - there[0]).hypot(tool[2] - there[2]) > 0.05
    });
    assert_eq!(camera(&mut d), stays);
}

/// In the crane's hall framed whole its hook is a few pixels high: to follow it the camera comes near. A camera that is
/// nearer already stays as near, and framed anew the whole hall is seen again.
#[test]
fn the_camera_comes_to_a_hook_in_a_hall() {
    let hangs = |e: &&&'static sim_core::MachineEntry| {
        let (e, mut scene) = (**e, sim_core::Scene::default());
        sim_components::Sim::new(e, &e.config()).unwrap().scene(&mut scene);
        scene.parts.iter().any(|p| p.id == "hook")
    };
    let mut d = Driver::of(MACHINES.iter().find(hangs).expect("a machine with a hook"), "en");
    d.camera_still();
    let high = |d: &mut Driver| {
        let at = to_bevy(d.state().drawn.parts.iter().find(|p| p.id == "hook").unwrap().pos);
        d.on_screen(at + 0.045 * Vec3::Y).distance(d.on_screen(at - 0.045 * Vec3::Y))
    };
    let (far, small) = (d.state().orbit.distance, high(&mut d));
    d.letter(KeyCode::KeyF, "f");
    d.camera_still();
    assert!(far > 2.0 * BY_THE_TOOL && d.state().orbit.distance == BY_THE_TOOL, "{far}");
    let large = high(&mut d);
    assert!(large > 2.0 * small && large > 15.0, "{small} to {large} pixels");
    d.letter(KeyCode::KeyF, "f");
    d.state_mut().orbit.distance = 1.0;
    d.letter(KeyCode::KeyF, "f");
    d.camera_still();
    assert_eq!(d.state().orbit.distance, 1.0);
    d.state_mut().fit = true;
    d.camera_still();
    assert!((d.state().orbit.distance / far - 1.0).abs() < 0.05, "{} from {far}", d.state().orbit.distance);
}

/// The body of the places reached is worked out in the background, drawn, and taken away again; the values its colours stand
/// for are written.
#[test]
fn the_reach_is_drawn_with_its_scale() {
    let entry = MACHINES.iter().find(|e| {
        let model = Model::new(e, "en");
        model.workspace_slice(3).is_some_and(|s| s.nodes.iter().any(|n| !n.1))
    });
    let mut d = Driver::of(entry.expect("a machine with an envelope"), "en");
    let before = d.count::<Mesh3d>();
    d.state_mut().overlays.controls = true;
    d.settle();
    let label = d.tr("ui-view-reach");
    d.click(Role::CheckBox, &label);
    d.wait_result("the reach", |d| d.state().model.reach().is_some());
    d.frames(3);
    assert_eq!(d.count::<Mesh3d>(), before + 1);
    let reach = d.state().model.reach().unwrap().unwrap();
    assert!(reach.condition.len() == reach.points.len() && reach.points.len() > 1000);
    let within = numbers::shown(&format!("{:.0}", (reach.within * 1e3).max(1.0)));
    let note = d.state().model.tr.tr_arg("ui-view-reach-within", &within);
    assert!(d.says(&note), "{note}");
    d.click(Role::CheckBox, &label);
    d.frames(3);
    assert_eq!(d.count::<Mesh3d>(), before);
}

/// Folded, the controls with the colours' scales take little of the view, and none of the panel beside it.
#[test]
fn the_folded_controls_leave_the_view_free() {
    for language in ["en", "de"] {
        let mut d = Driver::new();
        d.state_mut().model.set_language(language);
        d.settle();
        let [.., right, _] = d.state().view_rect;
        let world = d.app.world_mut();
        let controls = world
            .query::<&mut EguiContext>()
            .iter_mut(world)
            .find_map(|mut c| c.get_mut().memory(|m| m.area_rect("view-controls")))
            .unwrap();
        assert!(controls.height() < 110.0 && controls.right() <= right, "{language}: {controls} beside {right}");
    }
}

/// Crossing a shadow range boundary changes cascade distances, but
/// should not destroy the whole set of lights or restart antialiasing.
#[test]
fn zoom_preserves_the_lamps() {
    let mut d = Driver::new();
    let ids = |d: &mut Driver| {
        let w = d.app.world_mut();
        let mut v = w.query_filtered::<Entity, With<stage::Lamp>>().iter(w).collect::<Vec<_>>();
        v.sort_unstable();
        v
    };
    d.frames(3);
    let initial = ids(&mut d);
    assert!(!initial.is_empty());
    d.state_mut().orbit.distance *= 4.;
    d.frames(4);
    assert_eq!(ids(&mut d), initial);
}
