//! Parts drawn from CAD files the user chose.

use super::*;
use crate::cad_files::glb::tests::{DRAWN, ONE, glb, triangle};
use crate::cad_files::tests::stl_box;
use crate::cad_files::{CadPick, choose, entry_of};

/// A folder of its own that is taken away at the end.
struct Folder(std::path::PathBuf);

impl Folder {
    fn new(name: &str) -> Self {
        let folder = std::env::temp_dir().join(format!("sim-app-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        Self(folder)
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

impl Driver {
    /// Frames until the CAD files are read and drawn.
    fn read_files(&mut self) {
        let start = std::time::Instant::now();
        self.frames(2);
        while self.state().cad_files.reading() {
            assert!(start.elapsed().as_secs() < 30, "the CAD files are not read");
            self.frames(1);
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        self.frames(6);
    }

    /// The box round what part `i` is drawn as, in the scene's place (Bevy's axes); none where it has no mesh.
    fn drawn_box(&mut self, i: usize) -> Option<(Vec3, Vec3)> {
        let root = self.state().parts[i].0;
        let world = self.app.world_mut();
        let mut found = Vec::new();
        let mut open = vec![root];
        while let Some(entity) = open.pop() {
            open.extend(world.get::<Children>(entity).into_iter().flat_map(|c| c.iter()));
            if let (Some(mesh), Some(at)) = (world.get::<Mesh3d>(entity), world.get::<GlobalTransform>(entity)) {
                found.push((mesh.0.clone(), *at));
            }
        }
        let meshes = world.resource::<Assets<Mesh>>();
        let points = found.iter().flat_map(|(mesh, at)| {
            let triangles = sim_app::facets::triangles(meshes.get(mesh).unwrap());
            triangles.into_iter().flatten().map(|p| at.transform_point(p)).collect::<Vec<_>>()
        });
        points.fold(None, |ends, p| Some(ends.map_or((p, p), |(a, b): (Vec3, Vec3)| (a.min(p), b.max(p)))))
    }

    fn choose_file(&mut self, part: (&'static str, usize), all: bool, file: &std::path::Path) {
        choose(&mut self.state_mut(), part, all, file);
        self.read_files();
    }
}

/// An STL file in mm, its axes others than the part's and its origin off its middle, chosen for a motor: it fills the
/// motor's box, the message compares the sizes, a turn turns it about its middle, and it is the
/// simple shape again when it is taken away. A file that is none leaves the simple shape and is named.
#[test]
fn a_chosen_file_fills_its_part() {
    let folder = Folder::new("cad-parts");
    let mut d = Driver::new();
    d.frames(3);
    let motor = |d: &Driver| d.state().drawn.parts.iter().position(|p| p.id == "motor").unwrap();
    let i = motor(&d);
    let size = part_transform(&d.state().drawn.parts[i]).scale.abs();
    // The file's z is up: the view has its (x, y, z) as (x, z, -y). Its x is made the view's y, and so on round.
    let [x, y, z] = (size * 1000.0).to_array();
    let file = folder.0.join("motor.stl");
    std::fs::write(&file, stl_box(Vec3::new(y, x, z), Vec3::new(300.0, -20.0, 7.0), false)).unwrap();
    let simple = d.state().parts[i].0;
    d.choose_file(("motor", 0), false, &file);
    let entry = entry_of(&d.state().model, "motor", 0).expect("in the config");
    assert_eq!((entry.number, entry.scale), (Some(1), Some(1e-3)));
    assert!(d.state().model.messages.iter().any(|(key, _)| *key == "ui-mesh-fitted"));
    let i = motor(&d);
    assert_ne!(d.state().parts[i].0, simple);
    let fills = |d: &mut Driver, size: Vec3| {
        let i = d.state().drawn.parts.iter().position(|p| p.id == "motor").unwrap();
        let t = part_transform(&d.state().drawn.parts[i]);
        let half = (Mat3::from_quat(t.rotation).abs() * size) / 2.0;
        let (low, high) = d.drawn_box(i).expect("drawn");
        assert!(low.abs_diff_eq(t.translation - half, 1e-4), "{low} for {}", t.translation - half);
        assert!(high.abs_diff_eq(t.translation + half, 1e-4), "{high} for {}", t.translation + half);
    };
    fills(&mut d, size);
    // Turned about the view's y: its x and z change places.
    d.state_mut().cad_files.pick = Some(CadPick::Turn { part: ("motor", 0), axis: 1 });
    d.read_files();
    fills(&mut d, Vec3::new(size.z, size.y, size.x));
    d.state_mut().cad_files.pick = Some(CadPick::Remove(("motor", 0)));
    d.read_files();
    let i = motor(&d);
    assert_eq!(entry_of(&d.state().model, "motor", 0), None);
    assert!(d.app.world().get::<CadPart>(d.state().parts[i].0).is_none());
    // Not a CAD file.
    let broken = folder.0.join("broken.stl");
    std::fs::write(&broken, "a letter").unwrap();
    d.choose_file(("motor", 0), false, &broken);
    let said: Vec<&str> = d.state().model.messages.iter().map(|m| m.0).collect();
    assert!(said.contains(&"ui-mesh-empty"), "{said:?}");
    let i = motor(&d);
    assert!(d.drawn_box(i).is_some() && d.app.world().get::<CadPart>(d.state().parts[i].0).is_none());
}

/// A STEP file for all parts of a kind, on machines whose parts slide, swing and hang: while they run each is drawn from
/// it, at its true size in the middle of its part; the picked part's controls name the file.
#[test]
fn a_step_file_is_drawn_for_every_part_of_its_kind_on_any_machine() {
    let block = concat!(env!("CARGO_MANIFEST_DIR"), "/../sim-components/tests/step/block.step");
    let block = std::path::Path::new(block);
    // Of all kinds; every machine takes half a minute.
    for entry in MACHINES.iter().step_by(3) {
        let id = entry.id;
        let mut d = Driver::of(entry, "en");
        d.frames(3);
        // The motors, or on a machine without any what it moves.
        let parts = &d.state().drawn.parts;
        let kind = parts.iter().find(|p| p.id == "motor").unwrap_or(&parts[0]).id;
        d.choose_file((kind, 0), true, block);
        d.state_mut().model.set_paused(false);
        d.state_mut().model.command(sim_components::Command::StartCycle);
        let start = std::time::Instant::now();
        while d.state().model.scene.time < 0.1 {
            assert!(start.elapsed().as_secs() < 60, "{id} does not run");
            d.frames(1);
        }
        let parts = d.state().drawn.parts.clone();
        let motors: Vec<usize> = (0..parts.len()).filter(|&i| parts[i].id == kind).collect();
        let mut sizes = Vec::new();
        for &i in &motors {
            let (low, high) = d.drawn_box(i).unwrap();
            let middle = part_transform(&d.state().drawn.parts[i]).translation;
            assert!(((low + high) / 2.0).abs_diff_eq(middle, 1e-4), "{id}: {low} {high} round {middle}");
            sizes.push((high - low).length());
        }
        assert!(sizes.iter().all(|s| *s > 1e-3), "{id}: {sizes:?}");
        d.state_mut().panels.part = Some((kind, 0));
        d.frames(3);
        assert!(d.says("block.step"), "{id}: the picked part does not name its file");
    }
}

/// The .glb files a config names: one beside it (whatever the case of its name) and one by its full path are drawn, one
/// with pictures without them. One that keeps its numbers elsewhere and one on another computer leave the simple shape.
/// What there is to say is said once.
#[test]
fn only_whole_files_on_this_computer_are_drawn() {
    let folder = Folder::new("cad-whole");
    let write = |name: &str, bytes: Vec<u8>| std::fs::write(folder.0.join(name), bytes).unwrap();
    let drawn = format!(r#""meshes":[{ONE}],{DRAWN}"#);
    write("whole.glb", triangle("", &drawn));
    write("upper.GLB", triangle("", &drawn));
    write("image.glb", triangle("", &format!(r#"{drawn},"images":[{{"uri":"other.png"}}]"#)));
    write("buffer.glb", glb(r#""buffers":[{"byteLength":4,"uri":"other.bin"}]"#, &[]));
    write("other.bin", vec![0; 4]);
    let full = folder.0.join("whole.glb").to_string_lossy().replace('\\', "/");
    for (file, there, word) in [
        ("whole.glb", true, None),
        ("upper.GLB", true, None),
        (&full, true, None),
        ("image.glb", true, Some("ui-mesh-pictures")),
        ("buffer.glb", false, Some("ui-mesh-outside")),
        ("whole.glb#Scene0", false, Some("ui-mesh-unreadable")),
        ("//sim.invalid/share/x.glb", false, Some("ui-mesh-refused")),
    ] {
        let mut d = Driver::new();
        d.state_mut().model.file = folder.0.join("machine.toml").to_string_lossy().into_owned();
        d.state_mut().model.set_value(&format!("scene.meshes = [{{ part = \"motor\", file = \"{file}\" }}]"));
        d.frames(3);
        d.read_files();
        let i = d.state().drawn.parts.iter().position(|p| p.id == "motor").unwrap();
        let drawn = d.app.world().get::<CadPart>(d.state().parts[i].0).is_some();
        let said: Vec<&str> =
            d.state().model.messages.iter().map(|m| m.0).filter(|k| k.starts_with("ui-mesh")).collect();
        assert_eq!((drawn, said), (there, word.into_iter().collect()), "{file}");
    }
    // Chosen again after it was changed: what is there now is drawn, and looked at like any other.
    let file = folder.0.join("changed.glb");
    let cube = |half: f32| stl_box(Vec3::splat(2.0 * half), Vec3::ZERO, false);
    let stl = folder.0.join("changed.stl");
    let mut d = Driver::new();
    d.frames(3);
    let mut sizes = Vec::new();
    for half in [20.0, 30.0] {
        std::fs::write(&stl, cube(half)).unwrap();
        d.choose_file(("motor", 0), false, &stl);
        let i = d.state().drawn.parts.iter().position(|p| p.id == "motor").unwrap();
        let (low, high) = d.drawn_box(i).unwrap();
        sizes.push((high - low).max_element() / entry_of(&d.state().model, "motor", 0).unwrap().scale.unwrap() as f32);
    }
    assert!((sizes[1] / sizes[0] - 1.5).abs() < 1e-3, "{sizes:?}");
    std::fs::copy(folder.0.join("whole.glb"), &file).unwrap();
    d.choose_file(("motor", 0), false, &file);
    std::fs::copy(folder.0.join("buffer.glb"), &file).unwrap();
    d.choose_file(("motor", 0), false, &file);
    assert_eq!(d.state().model.messages.iter().filter(|m| m.0 == "ui-mesh-outside").count(), 1);
}
