//! Property tests of the readers of CAD files: STEP (`step::read`) and DXF (`dxf::found`, `dxf::read`). Whatever the
//! bytes, a result with finite figures or an error value, never a panic. Seeds: tests/step, fuzz/seeds/dxf. The
//! environment's PROPTEST_CASES sets the number of cases (100000 for a search by hand).

#[path = "../../sim-core/tests/edits/mod.rs"]
mod edits;

use proptest::prelude::*;
use sim_components::dxf::{self, Drawing};
use sim_components::path::Piece;
use sim_components::step;
use std::time::{Duration, Instant};

fn solids() -> Vec<(String, String)> {
    edits::files("crates/sim-components/tests/step", ".step")
}

fn drawings() -> Vec<(String, String)> {
    let mut out = edits::files("fuzz/seeds/dxf", ".dxf");
    out.extend(edits::files("examples", ".dxf"));
    out
}

fn check_step(bytes: &[u8]) -> Result<(), TestCaseError> {
    let Ok(model) = step::read(bytes, 1e-3) else { return Ok(()) };
    for solid in &model.solids {
        let figures = solid.inertia.iter().flatten().chain(&solid.com).chain([&solid.volume]);
        prop_assert!(figures.into_iter().all(|v| v.is_finite()), "{}: {solid:?}", solid.name);
        for face in &solid.faces {
            prop_assert_eq!(face.positions.len(), face.normals.len());
            prop_assert!(face.positions.iter().chain(&face.normals).flatten().all(|v| v.is_finite()));
            prop_assert!(face.triangles.iter().flatten().all(|i| (*i as usize) < face.positions.len()));
        }
    }
    Ok(())
}

fn check_dxf(text: &str) -> Result<(), TestCaseError> {
    for (start, height, unit, lift) in [(vec![0.0; 2], None, None, 0.0), (vec![0.0; 3], Some(0.2), Some(1e-3), 0.01)] {
        let drawing = Drawing { unit, lift, ..Drawing::default() };
        if let Ok(found) = dxf::found(text, &drawing) {
            prop_assert!(found.open.iter().flatten().flatten().all(|v| v.is_finite()), "{found:?}");
        }
        for run in dxf::read(text, &start, height, &drawing).into_iter().flatten() {
            for piece in &run.pieces {
                let finite = match piece {
                    Piece::Line(v) | Piece::Spline(v) => v.iter().all(|x| x.is_finite()),
                    Piece::Arc { to, centre, .. } => to.iter().chain(centre).all(|x| x.is_finite()),
                };
                prop_assert!(finite, "{piece:?}");
            }
        }
    }
    Ok(())
}

/// Single bits of a file turned over.
fn flipped(seeds: Vec<(String, String)>) -> impl Strategy<Value = Vec<u8>> {
    let bits = prop::collection::vec((any::<usize>(), 0..8u8), 1..12);
    (prop::sample::select(seeds), bits).prop_map(|((_, text), bits)| {
        let mut bytes = text.into_bytes();
        for (at, bit) in bits {
            let at = at % bytes.len();
            bytes[at] ^= 1 << bit;
        }
        bytes
    })
}

proptest! {
    #[test]
    fn any_text_is_a_cad_file_or_refused(text in ".{0,300}") {
        check_step(text.as_bytes())?;
        check_step(format!("ISO-10303-21;DATA;#1={text}").as_bytes())?;
        check_dxf(&text)?;
    }

    #[test]
    fn edited_step_files_are_read_or_refused((_, text) in edits::edited(solids())) {
        check_step(text.as_bytes())?;
    }

    #[test]
    fn step_files_with_flipped_bits_are_read_or_refused(bytes in flipped(solids())) {
        check_step(&bytes)?;
    }

    #[test]
    fn edited_drawings_are_read_or_refused((_, text) in edits::edited(drawings())) {
        check_dxf(&text)?;
    }

    #[test]
    fn drawings_with_flipped_bits_are_read_or_refused(bytes in flipped(drawings())) {
        check_dxf(&String::from_utf8_lossy(&bytes))?;
    }
}

/// Every entity of a file taken out in turn, and every reference of a small one turned to every entity in turn, itself
/// and those that lead back to it among them.
#[test]
fn missing_entities_and_references_in_circles() {
    for (name, text) in solids().into_iter().filter(|(_, text)| text.len() < 10_000) {
        let entities: Vec<usize> = text.match_indices("\n#").map(|(at, _)| at + 1).collect();
        for &at in &entities {
            let end = at + text[at..].find(';').unwrap();
            check_step([&text[..at], &text[end + 1..]].concat().as_bytes()).unwrap_or_else(|e| panic!("{name}: {e}"));
        }
        if text.len() > 2500 {
            continue;
        }
        let id = |at: usize| text[at + 1..].split(|c: char| !c.is_ascii_digit()).next().unwrap();
        for (at, _) in text.match_indices('#').filter(|(at, _)| !entities.contains(at)) {
            for &to in &entities {
                let turned = [&text[..at + 1], id(to), &text[at + 1 + id(at).len()..]].concat();
                check_step(turned.as_bytes()).unwrap_or_else(|e| panic!("{name} at {at}: {e}"));
            }
        }
    }
}

/// Units that are none: of no size, negative, not a number, defined by themselves, by a length where an angle belongs.
#[test]
fn wrong_units() {
    let (_, text) = solids().into_iter().find(|(name, _)| name == "cone.step").unwrap();
    let start = text.find("( LENGTH_UNIT()").expect("the fixture's length unit");
    let at = text[..start].rfind('#').unwrap();
    let own = &text[at..at + text[at..].find([' ', '=']).unwrap()];
    let end = start + text[start..].find(';').unwrap();
    for by in ["0.", "-1.", "1.E300", "1.E-300", "1.E999", "$", "'mm'"] {
        for of in [own, "#90002", "#90001", "#99999"] {
            let unit = format!(
                "( CONVERSION_BASED_UNIT('X',#90001) LENGTH_UNIT() NAMED_UNIT(*) );
                 #90001=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({by}),{of});
                 #90002=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )"
            );
            check_step([&text[..start], &unit, &text[end..]].concat().as_bytes()).unwrap();
        }
    }
    let lines = edits::files("fuzz/seeds/dxf", "lines.dxf").remove(0).1;
    for unit in ["0", "-1", "99", "4.0", "1e999", "nan", "", "mm"] {
        let text = lines.replacen("70\n4\n", &format!("70\n{unit}\n"), 1);
        assert_ne!(text, lines);
        check_dxf(&text).unwrap();
        let error = dxf::found(&text, &Drawing::default()).unwrap_err();
        assert_eq!(error.key, "program-error-dxf-unit", "{unit}");
    }
}

/// Files made to be slow: none takes the time of the square of its length.
#[test]
fn large_files_end_in_time() {
    let timed = |what: &str, run: &dyn Fn()| {
        let start = Instant::now();
        run();
        assert!(start.elapsed() < Duration::from_secs(20), "{what}: {:?}", start.elapsed());
    };
    let drawing = |entities: String| {
        format!("0\nSECTION\n9\n$INSUNITS\n70\n4\n0\nSECTION\n2\nENTITIES\n{entities}0\nENDSEC\n0\nEOF\n")
    };
    // A type of its own for each of 300 000 entities.
    let kinds = drawing((0..300_000).map(|i| format!("0\nKIND{i}\n")).collect());
    timed("kinds", &|| {
        assert_eq!(dxf::found(&kinds, &Drawing::default()).unwrap().skipped.len(), 300_000);
    });
    // Loose lines, some and more than a drawing may have.
    let loose = |n: usize| drawing((0..n).map(|i| format!("0\nLINE\n10\n{i}\n20\n0\n11\n{i}\n21\n0.5\n")).collect());
    timed("lines", &|| assert_eq!(dxf::found(&loose(5_000), &Drawing::default()).unwrap().contours, 5_000));
    timed("too many", &|| {
        assert_eq!(dxf::found(&loose(20_002), &Drawing::default()).unwrap_err().key, "program-error-dxf-large");
    });
    // Solids that all fail, each with a message of its own.
    let solids: String =
        (0..100_000).map(|i| format!("#{}=MANIFOLD_SOLID_BREP('',#{});\n", i + 10, i + 200_000)).collect();
    let mut step = format!("ISO-10303-21;DATA;\n{solids}");
    for rep in 0..1000 {
        let items: Vec<String> = (0..100).map(|i| format!("#{}", rep * 100 + i + 10)).collect();
        step += &format!("#{}=SHAPE_REPRESENTATION('',({}),$);\n", rep + 400_000, items.join(","));
    }
    timed("solids", &|| _ = step::read(step.as_bytes(), 1e-3));
}
