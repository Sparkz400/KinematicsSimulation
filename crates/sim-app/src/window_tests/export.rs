//! Pictures and films of the view into files (`shoot`), as far as they need no graphics card: the dialog, ray-traced pictures
//! and the command line. The others: `cargo nextest run -p sim-app --run-ignored all -E 'test(on_a_card)'`.

use super::*;
use crate::shoot::{Ending, Form, Kind};
use sim_app::film::Timing;
use std::path::PathBuf;

/// A file of the test's own that is not there yet.
fn own_file(name: &str) -> PathBuf {
    let folder = std::env::temp_dir().join(format!("sim-app-export-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let path = folder.join(name);
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_dir_all(path.with_extension(""));
    path
}

fn picture(path: &std::path::Path) -> Image {
    let bytes = std::fs::read(path).unwrap();
    let kind = bevy::image::ImageType::Extension("png");
    let formats = bevy::image::CompressedImageFormats::NONE;
    Image::from_buffer(&bytes, kind, formats, true, default(), RenderAssetUsages::default()).unwrap()
}

/// How many pixels are see-through, and how many colours the others have.
fn told(picture: &Image) -> (usize, usize) {
    let pixels = picture.data.as_ref().unwrap().as_chunks::<4>().0;
    let colors: std::collections::HashSet<_> = pixels.iter().filter(|p| p[3] == 255).collect();
    (pixels.iter().filter(|p| p[3] == 0).count(), colors.len())
}

/// The key opens the dialog, what it is asked with is kept, and the picture it makes is there with its message, while the
/// window goes on; stopped, nothing is left of it.
#[test]
fn a_picture_is_made_beside_the_window() {
    let mut d = Driver::new();
    d.state_mut().panels.over = Some(ui::Over::Export);
    d.frames(3);
    let traced = d.tr("ui-export-traced");
    d.click(Role::RadioButton, &traced);
    d.frames(2);
    assert_eq!(d.state().shooting.form.kind, Kind::Traced);
    let path = own_file("beside.png");
    let small = Form { size: [96, 54], paths: 4, kind: Kind::Traced, clear: true, ..default() };
    d.state_mut().shooting.form = small.clone();
    crate::shoot_to(&mut d.state_mut(), path.clone());
    assert!(d.state().panels.over.is_none() && crate::moving(d.state()));
    d.wait("the picture", |d| d.state().shooting.progress().is_none());
    let said = d.state().model.messages.last().cloned().unwrap();
    assert_eq!(said, ("ui-shoot-saved", path.display().to_string()));
    let made = picture(&path);
    assert_eq!([made.width(), made.height()], [96, 54]);
    let (clear, colors) = told(&made);
    assert!(clear > 96 * 54 / 3 && colors > 50, "{clear} {colors}");

    let path = own_file("stopped.png");
    d.state_mut().shooting.form = Form { size: [1920, 1080], paths: 4096, ..small };
    crate::shoot_to(&mut d.state_mut(), path.clone());
    d.wait("its beginning", |d| d.state().shooting.progress().is_some_and(|(done, _)| done > 0));
    d.button_of("ui-job-cancel");
    d.wait("its end", |d| d.state().shooting.progress().is_none());
    assert_eq!(d.state().model.messages.last().unwrap().0, "ui-shoot-stopped");
    assert!(!path.exists());
}

/// A part's CAD file is in the picture too, which waits until it is read there.
#[test]
fn a_cad_file_is_in_the_picture() {
    let mut d = Driver::new();
    let block = concat!(env!("CARGO_MANIFEST_DIR"), "/../sim-components/tests/step/block.step").replace('\\', "/");
    let pictures = ["", &format!("{{ part = \"beam\", file = \"{block}\" }}")].map(|entry| {
        d.state_mut().model.set_value(&format!("scene.meshes = [{entry}]"));
        d.wait("the file read", |d| !d.state().cad_files.reading());
        let path = own_file(if entry.is_empty() { "simple.png" } else { "cad.png" });
        let small = Form { size: [96, 54], paths: 4, kind: Kind::Traced, clear: true, ..default() };
        d.state_mut().shooting.form = small;
        crate::shoot_to(&mut d.state_mut(), path.clone());
        d.wait("the picture", |d| d.state().shooting.progress().is_none());
        assert_eq!(d.state().model.messages.last().unwrap().0, "ui-shoot-saved");
        told(&picture(&path)).0
    });
    // The block is much smaller than the long beam it stands for.
    assert!(pictures[1] > pictures[0], "{pictures:?}");
}

/// Without a window, as a script asks; what is wrong with the asking is said and makes no file.
#[test]
fn a_script_gets_its_picture() {
    let path = own_file("script.png");
    let ask = |more: &str| {
        let of = |file: &std::path::Path| file.display().to_string();
        let args: Vec<String> = std::iter::once("sim-app".to_string())
            .chain(
                more.split_whitespace()
                    .map(|word| word.replace("FILE", &of(&path)).replace("ANY", sim_machines::MACHINES[0].id)),
            )
            .collect();
        crate::shoot_as_told(&args, None, &[], &Settings::default(), "en")
    };
    let made = ask("--export-picture FILE --machine ANY --traced --size 64x48 --samples 2 --at 0.2 --view 90,10");
    assert_eq!(made.unwrap().unwrap()[0].0, "ui-shoot-saved");
    let made = picture(&path);
    assert_eq!([made.width(), made.height()], [64, 48]);
    assert!(told(&made).1 > 50);
    std::fs::remove_file(&path).unwrap();
    assert!(ask("--machine ANY").is_none());
    for (wrong, why) in [
        ("--export-picture", "ui-shoot-no-file"),
        ("--export-picture FILE", "ui-shoot-which"),
        ("--export-picture FILE --machine none", "ui-shoot-no-machine"),
        ("--export-picture FILE --machine ANY --size 64", "ui-shoot-unread"),
        ("--export-picture FILE --machine ANY --size 64000x20", "ui-shoot-size"),
        ("--export-video FILE.avi --machine ANY", "ui-film-ending"),
        ("--export-video FILE.mp4 --machine ANY --size 64x48 --speed 0", "ui-shoot-timing"),
    ] {
        assert_eq!(ask(wrong).unwrap().unwrap_err().0, why, "{wrong}");
        assert!(!path.exists());
    }
}

/// A picture with and one without background and marks, and a film as pictures, in which the axes move and what stands does
/// not.
#[test]
#[ignore = "needs a graphics card"]
fn pictures_and_films_are_drawn_on_a_card() {
    let mut d = Driver::new();
    let make = |d: &mut Driver, form: Form, path: &PathBuf| {
        d.state_mut().shooting.form = form;
        crate::shoot_to(&mut d.state_mut(), path.clone());
        d.wait("the file", |d| d.state().shooting.progress().is_none());
        assert_eq!(d.state().model.messages.last().unwrap().0, "ui-shoot-saved");
    };
    let small = Form { size: [320, 180], ..default() };
    let path = own_file("whole.png");
    make(&mut d, small.clone(), &path);
    assert_eq!(told(&picture(&path)).0, 0);
    let path = own_file("alone.png");
    make(&mut d, Form { marks: false, clear: true, ..small.clone() }, &path);
    let (clear, colors) = told(&picture(&path));
    assert!(clear > 320 * 180 / 3 && colors > 100, "{clear} {colors}");
    let path = own_file("film.png");
    let timing = Timing { start: 0.1, length: 0.2, speed: 1.0, fps: 10, samples: 4, open: 0.5 };
    make(&mut d, Form { kind: Kind::Film, ending: Ending::Png, timing, marks: false, ..small }, &path);
    let folder = path.with_extension("");
    let frames = [1, 2].map(|n| picture(&folder.join(format!("{n:06}.png"))).data.unwrap());
    assert!(!folder.join("000003.png").exists());
    let same = frames[0].iter().zip(&frames[1]).filter(|(a, b)| a.abs_diff(**b) < 3).count();
    assert!(same > frames[0].len() / 2 && same < frames[0].len(), "{same} of {}", frames[0].len());
}
