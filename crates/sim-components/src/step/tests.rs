//! The reader against hand calculation, against what OpenCascade finds in the same files
//! (`tools/cad/make_step_fixtures.py`), and against damage.

use super::*;
use sim_core::scene::{Part, Shape as Drawing};
use std::f64::consts::{PI, TAU};
use std::path::{Path, PathBuf};

const TENTH: f64 = 1e-4;

fn fixtures() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/step")
}

/// How far `solid` is off a solid of `expected.json`: volume and inertia relative, centre and box in m.
struct Off {
    volume: f64,
    com: f64,
    inertia: f64,
    bounds: f64,
    /// How far it is out of the box: OpenCascade's own is too wide at times on B-spline faces.
    beyond: f64,
}

fn triple(v: &serde_json::Value) -> V3 {
    std::array::from_fn(|i| v[i].as_f64().unwrap())
}

fn length(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// The flat triangles alone: their volume, and the least cosine between a triangle's normal and its corners'.
fn flat(solid: &Solid, tolerance: f64) -> (f64, f64) {
    let (mut volume, mut least) = (0.0, 1.0f64);
    for face in &solid.faces {
        for t in &face.triangles {
            let [a, b, c] = t.map(|i| face.positions[i as usize].map(f64::from));
            volume += dot(a, cross(b, c)) / 6.0;
            let n = cross(sub(b, a), sub(c, a));
            // One lower than twice the tolerance may lie across: two edges are nearer there than their chords are true.
            let long = length(sub(b, a)).max(length(sub(c, a))).max(length(sub(c, b)));
            if length(n) > 2.0 * tolerance * long {
                let own = t.map(|i| face.normals[i as usize].map(f64::from));
                least = own.iter().map(|m| dot(*m, n) / length(n)).fold(least, f64::min);
            }
        }
    }
    (volume, least)
}

fn compare(solid: &Solid, want: &serde_json::Value) -> Off {
    let volume = want["volume"].as_f64().unwrap();
    let tensor: [V3; 3] = std::array::from_fn(|r| triple(&want["inertia"][r]));
    let size = tensor[0][0] + tensor[1][1] + tensor[2][2];
    let worst = (0..9).map(|k| (solid.inertia[k / 3][k % 3] - tensor[k / 3][k % 3]).abs()).fold(0.0, f64::max);
    let mut ends = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
    for p in solid.faces.iter().flat_map(|f| &f.positions) {
        for i in 0..3 {
            ends[0][i] = ends[0][i].min(p[i].into());
            ends[1][i] = ends[1][i].max(p[i].into());
        }
    }
    let bounds = [("min", 0), ("max", 1)]
        .iter()
        .flat_map(|(key, k)| sub(ends[*k], triple(&want[*key])))
        .fold(0.0, |m: f64, v| m.max(v.abs()));
    let beyond = (0..3)
        .fold(0.0, |m: f64, i| m.max(triple(&want["min"])[i] - ends[0][i]).max(ends[1][i] - triple(&want["max"])[i]));
    Off {
        volume: (solid.volume / volume - 1.0).abs(),
        com: length(sub(solid.com, triple(&want["com"]))),
        inertia: worst / size,
        bounds,
        beyond,
    }
}

/// The solid of the model that `want` describes: the nearest centre of mass.
fn matching<'m>(model: &'m Model, want: &serde_json::Value) -> &'m Solid {
    let com = triple(&want["com"]);
    let off = |s: &&Solid| length(sub(s.com, com));
    model.solids.iter().min_by(|a, b| off(a).total_cmp(&off(b))).unwrap()
}

/// The figures of a folder against its `expected.json`, for a search by hand (`--random` of the script).
#[test]
#[ignore = "reads the folder STEP_FOLDER"]
fn a_folder_of_files() {
    let folder = std::env::var("STEP_FOLDER").map_or(fixtures(), PathBuf::from);
    let tolerance = std::env::var("STEP_TOLERANCE").map_or(TENTH, |t| t.parse().unwrap());
    let expected: serde_json::Value =
        serde_json::from_slice(&std::fs::read(folder.join("expected.json")).unwrap()).unwrap();
    for (name, wants) in expected.as_object().unwrap() {
        let text = std::fs::read(folder.join(name)).unwrap();
        let start = std::time::Instant::now();
        let model = match read(&text, tolerance) {
            Ok(model) => model,
            Err(e) => {
                println!("!! {name}: {e:?}");
                continue;
            }
        };
        let took = start.elapsed().as_millis();
        let wants = wants.as_array().unwrap();
        for want in wants {
            let solid = matching(&model, want);
            let off = compare(solid, want);
            let (volume, least) = flat(solid, tolerance);
            let triangles: usize = solid.faces.iter().map(|f| f.triangles.len()).sum();
            let bad =
                off.volume > 1e-4 || off.inertia > 1e-4 || off.beyond > 1.5 * tolerance || !solid.closed || least < 0.5;
            println!(
                "{} {name}: volume {:.1e} centre {:.1e} m inertia {:.1e} box {:.1e} m, flat volume {:.1e}, cosine {least:.2}, \
                 closed {}, {} of {} faces, {triangles} triangles, {took} ms",
                if bad { "!!" } else { "  " },
                off.volume,
                off.com,
                off.inertia,
                off.bounds,
                volume / want["volume"].as_f64().unwrap() - 1.0,
                solid.closed,
                solid.faces.len(),
                want["faces"],
            );
        }
        if model.solids.len() != wants.len() || !model.skipped.is_empty() {
            println!("!! {name}: {} of {} solids, {:?}", model.solids.len(), wants.len(), model.skipped);
        }
    }
}

/// Every fixture against OpenCascade: mass figures, box, faces, and the cylinders' axes in the assembly's frame.
#[test]
fn the_fixtures_match_opencascade() {
    let expected: serde_json::Value =
        serde_json::from_slice(&std::fs::read(fixtures().join("expected.json")).unwrap()).unwrap();
    for (name, wants) in expected.as_object().unwrap() {
        let model = read(&std::fs::read(fixtures().join(name)).unwrap(), TENTH).unwrap();
        let wants = wants.as_array().unwrap();
        assert_eq!((model.solids.len(), &model.skipped), (wants.len(), &vec![]), "{name}");
        for want in wants {
            let solid = matching(&model, want);
            let off = compare(solid, want);
            assert!(solid.closed, "{name}");
            assert!(off.volume < 1e-4 && off.inertia < 1e-4, "{name}: {:e} {:e}", off.volume, off.inertia);
            assert!(off.com < 2e-6 && off.bounds < 1.5e-4, "{name}: {:e} {:e}", off.com, off.bounds);
            let (volume, least) = flat(solid, TENTH);
            assert!((volume / want["volume"].as_f64().unwrap() - 1.0).abs() < 0.015 && least > 0.8, "{name} {volume}");
            assert_eq!(solid.faces.len() as u64, want["faces"].as_u64().unwrap(), "{name}");
            for cylinder in want["cylinders"].as_array().unwrap() {
                let (at, along) = (triple(&cylinder["origin"]), triple(&cylinder["axis"]));
                let r = cylinder["radius"].as_f64().unwrap();
                let found = solid.faces.iter().any(|f| match f.surface {
                    Surface::Cylinder { origin, axis, radius } => {
                        (radius - r).abs() < 1e-9
                            && length(cross(axis, along)) < 1e-9
                            && length(cross(sub(origin, at), along)) < 1e-9
                    }
                    _ => false,
                });
                assert!(found, "{name}: {cylinder}");
            }
        }
    }
}

/// The names of the parts and of the assemblies above them, and their colours.
#[test]
fn an_assembly_keeps_its_names_and_colours() {
    let model = read(&std::fs::read(fixtures().join("assembly.step")).unwrap(), TENTH).unwrap();
    let mut found: Vec<String> = model.solids.iter().map(|s| format!("{}/{}", s.path.join("/"), s.name)).collect();
    found.sort();
    assert_eq!(found.iter().filter(|f| f.starts_with("carrier/gripper")).count(), 6, "{found:?}");
    assert!(found.contains(&"carrier/beam".to_string()), "{found:?}");
    for solid in model.solids.iter().filter(|s| s.name.contains("finger")) {
        let [r, g, b] = solid.color.unwrap();
        assert!(r > 2.0 * g && r > 2.0 * b, "{:?}", solid.color);
    }
}

fn own(parts: &[Part]) -> String {
    crate::cad::step("Maschine", &crate::cad::bodies(parts))
}

fn box_and_tube() -> Vec<Part> {
    vec![
        Part::new("box 'ä'", Drawing::Box { size: [0.1, 0.2, 0.3] }, [1.0, 2.0, 3.0], [0.2, 0.4, 0.6]).turned(0.5),
        Part::new("tube", Drawing::Cylinder { radius: 0.05, length: 0.4 }, [-1.0, 0.0, 0.5], [0.5, 0.5, 0.5]),
    ]
}

/// What this program writes itself, by hand: a box of a, b, c has the volume a b c and m (b^2 + c^2) / 12 about x, a
/// cylinder pi r^2 l, m r^2 / 2 along and m (3 r^2 + l^2) / 12 across.
#[test]
fn a_box_and_a_cylinder_by_hand() {
    let model = read(own(&box_and_tube()).as_bytes(), TENTH).unwrap();
    assert!(model.skipped.is_empty() && model.solids.iter().all(|s| s.closed));
    let [cube, tube] = model.solids.as_slice() else { panic!("{}", model.solids.len()) };
    assert_eq!((cube.name.as_str(), cube.path.as_slice()), ("box 'ä'", ["Maschine".to_string()].as_slice()));
    assert_eq!(cube.color.unwrap().map(|c| (c * 10.0).round() as u8), [2, 4, 6]);
    assert!((cube.volume - 0.006).abs() < 1e-12 && length(sub(cube.com, [1.0, 2.0, 3.0])) < 1e-9);
    // Turned by 0.5 from x to z: I = R diag R^T, the product with the sign of a negative integral.
    let (x, z) = (0.006 * (0.04 + 0.09) / 12.0, 0.006 * (0.01 + 0.04) / 12.0);
    let (s, c) = 0.5f64.sin_cos();
    assert!((cube.inertia[0][0] - (c * c * x + s * s * z)).abs() < 1e-12, "{:?}", cube.inertia);
    assert!((cube.inertia[0][2] - s * c * (x - z)).abs() < 1e-12, "{:?}", cube.inertia);
    assert!((cube.inertia[1][1] - 0.006 * (0.01 + 0.09) / 12.0).abs() < 1e-12);

    let volume = PI * 0.0025 * 0.4;
    assert!((tube.volume / volume - 1.0).abs() < 1e-5, "{:e}", tube.volume / volume - 1.0);
    let (along, across) = (volume * 0.0025 / 2.0, volume * (3.0 * 0.0025 + 0.16) / 12.0);
    assert!((tube.inertia[1][1] / along - 1.0).abs() < 2e-5 && (tube.inertia[0][0] / across - 1.0).abs() < 2e-5);
    let round = tube.faces.iter().find_map(|f| match f.surface {
        Surface::Cylinder { origin, axis, radius } => Some((origin, axis, radius)),
        _ => None,
    });
    let (origin, axis, radius) = round.unwrap();
    assert!((radius - 0.05).abs() < 1e-12 && (axis[1].abs() - 1.0).abs() < 1e-12);
    assert!(length(sub(origin, [-1.0, 0.0, 0.5])) < 1e-9);
    // Every plane's normal points out of its solid.
    for solid in &model.solids {
        for face in &solid.faces {
            if let Surface::Plane { origin, normal } = face.surface {
                assert!(dot(sub(origin, solid.com), normal) > 0.0);
            }
        }
    }
}

/// The curved triangles' error falls with the fourth power of their size, so with the square of the tolerance.
#[test]
fn the_volume_converges() {
    let text = own(&box_and_tube()[1..]);
    let off = |tolerance: f64| (read(text.as_bytes(), tolerance).unwrap().solids[0].volume / (PI * 0.001) - 1.0).abs();
    let (coarse, fine) = (off(1e-4), off(1e-5));
    assert!(fine < coarse / 50.0 && fine > 1e-10, "{coarse:e} {fine:e}");
}

/// The same relation told the other way round: the frames are items of their representations, and that decides.
#[test]
fn a_relationship_the_other_way_round() {
    let text = own(&box_and_tube());
    let mut turned = String::new();
    for line in text.lines() {
        let swapped = line.split_once("(REPRESENTATION_RELATIONSHIP('','',").and_then(|(start, rest)| {
            let (pair, rest) = rest.split_once(')')?;
            let (a, b) = pair.split_once(',')?;
            Some(format!("{start}(REPRESENTATION_RELATIONSHIP('','',{b},{a}){rest}"))
        });
        turned += &swapped.unwrap_or(line.into());
        turned += "\n";
    }
    assert_ne!(text, turned);
    let (a, b) = (read(text.as_bytes(), TENTH).unwrap(), read(turned.as_bytes(), TENTH).unwrap());
    assert_eq!(a.solids, b.solids);
}

/// Metres make 1000^3 of mm, and an angle in degrees the cone it means.
#[test]
fn units() {
    let text = own(&box_and_tube()[..1]);
    let large = read(text.replace(".MILLI.", "$").as_bytes(), TENTH).unwrap();
    assert!((large.solids[0].volume / 6e6 - 1.0).abs() < 1e-9);
    let cone = std::fs::read_to_string(fixtures().join("cone.step")).unwrap();
    let start = cone.find("CONICAL_SURFACE").unwrap();
    let end = start + cone[start..].find(");").unwrap();
    let angle = cone[..end].rfind(',').unwrap() + 1;
    let degrees = cone[angle..end].trim().parse::<f64>().unwrap().to_degrees();
    let mut other = format!("{}{degrees:.12}{}", &cone[..angle], &cone[end..]);
    let start = other.find("( NAMED_UNIT(*) PLANE_ANGLE_UNIT()").unwrap();
    let end = start + other[start..].find(';').unwrap();
    other.replace_range(
        start..end,
        "( CONVERSION_BASED_UNIT('DEGREE',#90001) NAMED_UNIT(#90002) PLANE_ANGLE_UNIT() );
         #90001 = PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.0174532925199433),#90003);
         #90003 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )",
    );
    let (a, b) = (read(cone.as_bytes(), TENTH).unwrap(), read(other.as_bytes(), TENTH).unwrap());
    assert!((a.solids[0].volume / b.solids[0].volume - 1.0).abs() < 1e-9);
}

/// An inch file as CAD systems write it, the inch as a conversion of 25.4 mm: the box of 100 x 200 x 300 is one of inches,
/// 6e6 in^3 = 98.32 m^3. Without a unit, or with a prefix that is none, the numbers are taken as mm (6e-3 m^3) and that is
/// said, once.
#[test]
fn an_inch_file_is_one_and_a_missing_unit_is_said() {
    let text = own(&box_and_tube()[..1]);
    let start = text.find("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))").expect("the length unit");
    let end = start + text[start..].find(';').unwrap();
    let with = |unit: &str| format!("{}{unit}{}", &text[..start], &text[end..]);
    let inch = with(
        "( CONVERSION_BASED_UNIT('INCH',#90001) LENGTH_UNIT() NAMED_UNIT(#90002) );
         #90001 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#90003);
         #90002 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
         #90003 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )",
    );
    let model = read(inch.as_bytes(), TENTH).unwrap();
    assert!((model.solids[0].volume / 98.322_384 - 1.0).abs() < 1e-6, "{}", model.solids[0].volume);
    assert!(model.skipped.is_empty(), "{:?}", model.skipped);
    for unit in ["( NAMED_UNIT(*) RATIO_UNIT() )", "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.HALF.,.METRE.) )"] {
        let model = read(with(unit).as_bytes(), TENTH).unwrap();
        assert!((model.solids[0].volume / 6e-3 - 1.0).abs() < 1e-9);
        assert_eq!(model.skipped.iter().map(|s| s.0).collect::<Vec<_>>(), ["step-no-unit"], "{unit}");
    }
}

fn wrapped(data: &str) -> String {
    format!("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{data}\nENDSEC;\nEND-ISO-10303-21;\n")
}

/// A corner of the unit cube cut off, in mm: 1/6 mm^3, in points alone.
const TETRAHEDRON: &str = "#1=CARTESIAN_POINT('',(0.,0.,0.));#2=CARTESIAN_POINT('',(1.,0.,0.));
    #3=CARTESIAN_POINT('',(0.,1.,0.));#4=CARTESIAN_POINT('',(0.,0.,1.));
    #11=POLY_LOOP('',(#1,#3,#2));#12=POLY_LOOP('',(#1,#2,#4));#13=POLY_LOOP('',(#1,#4,#3));#14=POLY_LOOP('',(#2,#3,#4));
    #21=FACE_OUTER_BOUND('',#11,.T.);#22=FACE_OUTER_BOUND('',#12,.T.);#23=FACE_OUTER_BOUND('',#13,.T.);
    #24=FACE_OUTER_BOUND('',#14,.T.);
    #31=DIRECTION('',(0.,0.,-1.));#32=DIRECTION('',(0.,-1.,0.));#33=DIRECTION('',(-1.,0.,0.));
    #34=DIRECTION('',(1.,1.,1.));
    #41=AXIS2_PLACEMENT_3D('',#1,#31,$);#42=AXIS2_PLACEMENT_3D('',#1,#32,$);#43=AXIS2_PLACEMENT_3D('',#1,#33,$);
    #44=AXIS2_PLACEMENT_3D('',#2,#34,$);
    #51=PLANE('',#41);#52=PLANE('',#42);#53=PLANE('',#43);#54=PLANE('',#44);
    #61=FACE_SURFACE('',(#21),#51,.T.);#62=FACE_SURFACE('',(#22),#52,.T.);#63=FACE_SURFACE('',(#23),#53,.T.);
    #64=FACE_SURFACE('',(#24),#54,.T.);";

/// Faces between points, in a body, an open sheet, and one used three times by MAPPED_ITEM: moved, mirrored, and twice as
/// large.
#[test]
fn points_sheets_and_mapped_items() {
    let body = format!("{TETRAHEDRON}#71=CLOSED_SHELL('',(#61,#62,#63,#64));#72=FACETED_BREP('part',#71);");
    let context = "#80=(GEOMETRIC_REPRESENTATION_CONTEXT(3)REPRESENTATION_CONTEXT('',''));";
    let one = format!("{body}{context}#81=SHAPE_REPRESENTATION('',(#72),#80);");
    let model = read(wrapped(&one).as_bytes(), TENTH).unwrap();
    let part = &model.solids[0];
    assert!(part.closed && (part.volume * 1e9 - 1.0 / 6.0).abs() < 1e-12 && part.name == "part", "{part:?}");
    assert!(length(sub(part.com, [2.5e-4; 3])) < 1e-12);

    let sheet = format!(
        "{TETRAHEDRON}#71=OPEN_SHELL('',(#61,#62,#63));#72=SHELL_BASED_SURFACE_MODEL('',(#71));{context}
         #81=SHAPE_REPRESENTATION('',(#72),#80);"
    );
    let model = read(wrapped(&sheet).as_bytes(), TENTH).unwrap();
    assert!(!model.solids[0].closed && model.solids[0].faces.len() == 3);

    let mapped = format!(
        "{one}#82=DIRECTION('',(0.,0.,1.));#83=AXIS2_PLACEMENT_3D('',#1,#82,$);#84=REPRESENTATION_MAP(#83,#81);
         #85=CARTESIAN_POINT('',(10.,0.,0.));#86=AXIS2_PLACEMENT_3D('',#85,#82,$);#87=MAPPED_ITEM('',#84,#86);
         #88=DIRECTION('',(1.,0.,0.));#89=DIRECTION('',(0.,-1.,0.));
         #90=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,#88,#89,#1,1.,#82);#91=MAPPED_ITEM('',#84,#90);
         #92=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,$,#85,2.,$);#93=MAPPED_ITEM('',#84,#92);
         #94=SHAPE_REPRESENTATION('',(#87,#91,#93),#80);"
    );
    let model = read(wrapped(&mapped).as_bytes(), TENTH).unwrap();
    let mut found: Vec<(f64, V3)> =
        model.solids.iter().map(|s| (s.volume * 6e9, s.com.map(|v| (v * 1e6).round() / 1e3))).collect();
    found.sort_by(|a, b| a.1[0].total_cmp(&b.1[0]));
    let want = [(1.0, [0.25, -0.25, 0.25]), (1.0, [10.25, 0.25, 0.25]), (8.0, [10.5, 0.5, 0.5])];
    assert_eq!(found.len(), 3, "{found:?}");
    for (volume, com) in want {
        assert!(found.iter().any(|f| (f.0 - volume).abs() < 1e-9 && f.1 == com), "{found:?}");
    }
    // The mirrored one still has its outside outside.
    assert!(model.solids.iter().all(|s| flat(s, 1e-9).0 > 0.0 && flat(s, 1e-9).1 > 0.99));
}

/// Comments, strings with quotes and escapes, complex instances, typed values, `$` and `*`, numbers as they may be.
#[test]
fn the_syntax() {
    let text = wrapped(
        "/* #1=NOT('this'); */ #1 = A('it''s; #2=B(1)', /* here */ $, *, .T., (1,(2.,-3.5E-2)), LENGTH_MEASURE(25.4), #7);
         #2=(P(1)Q('(',#1)R());#3=S('unclosed);",
    );
    let file = File::new(text.as_bytes()).unwrap();
    let a = file.get(1).unwrap();
    assert_eq!((a.kind(), a.arg(0).text().as_str()), ("A", "it's; #2=B(1)"));
    assert_eq!((a.arg(1), a.arg(2), a.arg(3).flag()), (&Value::Null, &Value::Null, Some(true)));
    assert_eq!(a.arg(4).list().unwrap()[1], Value::List(vec![Value::Num(2.0), Value::Num(-0.035)]));
    assert_eq!((a.arg(5).num(), a.arg(6).id()), (Some(25.4), Some(7)));
    assert_eq!(file.get(2).unwrap().part("Q").unwrap()[1].id(), Some(1));
    assert_eq!((file.of("R"), file.of("NOT"), file.of("B")), ([2].as_slice(), [].as_slice(), [].as_slice()));
    assert!(file.get(3).is_none() && !file.whole);
    let text = |raw: &str| part21::text(raw.as_bytes());
    assert_eq!(text(r"\X2\00E4D83DDE00\X0\ \X\DF \S\d a\\b \X4\0001F600\X0\"), "ä😀 ß ä a\\b 😀");
    assert_eq!((part21::text(b"\xe4"), text(r"\X2\00"), text("ü")), ("ä".into(), "\0".into(), "ü".into()));
}

/// Without seams, as some programs write them: a tube between two circles, the tip of a cone within one, and the whole of
/// a sphere and a torus without any edge. Their areas by hand.
#[test]
fn faces_without_seams() {
    let file = File::new(b"ISO-10303-21;").unwrap();
    let frame = Frame::new([0.1, 0.2, 0.3], [0.0, 0.6, 0.8], [1.0, 0.0, 0.0]);
    let circle = |r: f64, z: f64, back: bool| -> Vec<(V3, V3)> {
        let f = Frame { o: frame.out([0.0, 0.0, z]), ..frame };
        let start = f.out([r, 0.0, 0.0]);
        let edge = mesh::edge(&geom::Curve::Ellipse(f, r, r), back, start, start, 1e-5, &file);
        edge.points.into_iter().zip(edge.mids).collect()
    };
    let area = |shape: Shape, lines: &[Vec<(V3, V3)>]| {
        let mesh = mesh::face(&shape, lines, 1e-5, &file).unwrap();
        let parts = mesh.triangles.iter().map(|t| {
            let [a, b, c] = t.map(|i| mesh.points[i as usize]);
            dot(cross(sub(b, a), sub(c, a)), mesh.normals[t[0] as usize]) / 2.0
        });
        parts.sum::<f64>()
    };
    let near = |a: f64, b: f64| assert!((a / b - 1.0).abs() < 2e-3, "{a} {b}");
    let tube = [circle(0.05, 0.0, false), circle(0.05, 0.1, true)];
    near(area(Shape::Cylinder(frame, 0.05), &tube), TAU * 0.05 * 0.1);
    near(area(Shape::Cone(frame, 0.05, 0.5), &[circle(0.05, 0.0, true)]), PI * 0.05 * 0.05 * 5f64.sqrt());
    near(area(Shape::Sphere(frame, 0.05), &[]), 2.0 * TAU * 0.0025);
    near(area(Shape::Torus(frame, 0.05, 0.02), &[]), TAU * TAU * 0.05 * 0.02);
    // The small cap or the rest of the ball, by the way of the edge alone.
    let (cap, rest) = (TAU * 0.05 * 0.01, TAU * 0.05 * 0.09);
    near(area(Shape::Sphere(frame, 0.05), &[circle(0.03, 0.04, false)]), cap);
    near(area(Shape::Sphere(frame, 0.05), &[circle(0.03, 0.04, true)]), rest);
    // A quarter of the tube of a ring, or the other three.
    let fillet = |back: bool| [circle(0.07, 0.0, back), circle(0.05, 0.02, !back)];
    let quarter = 0.02 * TAU * (0.05 * PI / 2.0 + 0.02);
    near(area(Shape::Torus(frame, 0.05, 0.02), &fillet(false)), quarter);
    near(area(Shape::Torus(frame, 0.05, 0.02), &fillet(true)), TAU * TAU * 0.05 * 0.02 - quarter);
}

/// The kinds of splines whose knots go without saying: a quarter circle as a rational Bezier curve, a uniform cubic
/// whose ends are (p0 + 4 p1 + p2) / 6, and a quasi-uniform one that starts and ends in its points.
#[test]
fn splines_without_knots() {
    let points =
        "#1=CARTESIAN_POINT('',(1.,0.,0.));#2=CARTESIAN_POINT('',(1.,1.,0.));#3=CARTESIAN_POINT('',(0.,1.,0.));
        #4=CARTESIAN_POINT('',(0.,3.,0.));
        #5=(BEZIER_CURVE()B_SPLINE_CURVE(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.)BOUNDED_CURVE()CURVE()
            RATIONAL_B_SPLINE_CURVE((1.,0.707106781186548,1.))REPRESENTATION_ITEM(''));
        #6=UNIFORM_CURVE('',3,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.);
        #7=QUASI_UNIFORM_CURVE('',2,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.);";
    let text = wrapped(points);
    let file = File::new(text.as_bytes()).unwrap();
    let reader = Reader { file: &file, length: 1.0, angle: 1.0 };
    let curve = |id: u64| reader.curve(id).unwrap().0;
    for k in 0..=10 {
        let p = curve(5).eval(f64::from(k) / 10.0).0;
        assert!((length(p) - 1.0).abs() < 1e-12, "{p:?}");
    }
    assert!(length(sub(curve(6).eval(0.0).0, [5.0 / 6.0, 5.0 / 6.0, 0.0])) < 1e-12);
    let (a, b) = (curve(7).eval(0.0).0, curve(7).eval(2.0).0);
    assert!(length(sub(a, [1.0, 0.0, 0.0])) < 1e-12 && length(sub(b, [0.0, 3.0, 0.0])) < 1e-12);
    // The derivative against a difference.
    let (d, h) = (curve(5).eval(0.3).1, 1e-6);
    let slope = sub(curve(5).eval(0.3 + h).0, curve(5).eval(0.3 - h).0).map(|v| v / (2.0 * h));
    assert!(length(sub(d, slope)) < 1e-8);
}

/// A file cut off anywhere is read or refused, and said to be cut off.
#[test]
fn a_file_cut_off_anywhere() {
    let text = own(&box_and_tube()[1..]);
    for end in 0..text.len() {
        match read(&text.as_bytes()[..end], 1e-3) {
            Ok(model) => assert!(end > text.len() - 3 || model.skipped[0].0 == "step-truncated"),
            Err(e) => assert!(["step-not-a-step-file", "step-no-solids"].contains(&e.key)),
        }
    }
}

/// Characters changed at random: no panic, no hanging.
#[test]
fn a_garbled_file() {
    let mut seed = 1u64;
    let mut random = |n: usize| {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (seed >> 33) as usize % n
    };
    for name in ["cone.step", "whole_ball.step", "torus.step", "loft.step"] {
        let text = std::fs::read(fixtures().join(name)).unwrap();
        for _ in 0..250 {
            let mut bad = text.clone();
            for _ in 0..=random(8) {
                let at = random(bad.len());
                bad[at] = b"0123456789.,()#$*'-E;T\\"[random(23)];
            }
            _ = read(&bad, 1e-3);
        }
    }
}

/// What would run for ever, fill the memory or the stack, or divide by nothing.
#[test]
fn hostile_files() {
    let good = own(&box_and_tube()[1..]);
    let far = good.replace("CARTESIAN_POINT('',(50.,", "CARTESIAN_POINT('',(5.E300,");
    assert_ne!(good, far);
    for bad in ["1.E999", "NAN", "-0.", "1.E-300", "0."] {
        _ = read(good.replace("(50.,", &format!("({bad},")).as_bytes(), TENTH);
        _ = read(good.replace(",50.000000000)", &format!(",{bad})")).as_bytes(), TENTH);
    }
    _ = read(far.as_bytes(), f64::NAN);
    // An assembly within itself, and one of 2^60 parts.
    let product = |id: usize| {
        format!(
            "#{id}0=PRODUCT('p{id}','',$,());#{id}1=PRODUCT_DEFINITION_FORMATION('','',#{id}0);
             #{id}2=PRODUCT_DEFINITION('','',#{id}1,$);"
        )
    };
    let mut deep = format!("{TETRAHEDRON}#71=CLOSED_SHELL('',(#61,#62,#63,#64));#72=FACETED_BREP('',#71);");
    deep += "#73=SHAPE_REPRESENTATION('',(#72),$);#74=PRODUCT_DEFINITION_SHAPE('','',#1602);
        #75=SHAPE_DEFINITION_REPRESENTATION(#74,#73);";
    for id in 100..=160 {
        deep += &product(id);
        for twice in 3..5 {
            let next = if id < 160 { id + 1 } else { 100 };
            if id < 160 {
                deep += &format!("#{id}{twice}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('','','',#{id}2,#{next}2,$);");
            }
        }
    }
    let model = read(wrapped(&deep).as_bytes(), TENTH).unwrap();
    assert!(model.solids.len() <= MOST_PLACED && model.skipped.iter().any(|(k, _)| *k == "step-too-large"));
    let ring = deep + "#1603=NEXT_ASSEMBLY_USAGE_OCCURRENCE('','','',#1602,#1002,$);";
    assert_eq!(read(wrapped(&ring).as_bytes(), TENTH).unwrap().solids.len(), 1);
    // Entities that refer to themselves, knots without end, lists in lists.
    let face = |curve: &str, surface: &str| {
        wrapped(&format!(
            "{TETRAHEDRON}#90=VERTEX_POINT('',#1);#91=VERTEX_POINT('',#2);#92={curve};#93=EDGE_CURVE('',#90,#91,#92,.T.);
             #94=ORIENTED_EDGE('',*,*,#93,.T.);#95=EDGE_LOOP('',(#94));#96=FACE_BOUND('',#95,.T.);#97={surface};
             #98=ADVANCED_FACE('',(#96),#97,.T.);#99=CLOSED_SHELL('',(#98));#100=MANIFOLD_SOLID_BREP('',#99);
             #101=SHAPE_REPRESENTATION('',(#100),$);"
        ))
    };
    let line = "LINE('',#1,#31)";
    for (curve, surface) in [
        ("TRIMMED_CURVE('',#92,(),(),.T.,.CARTESIAN.)", "PLANE('',#41)"),
        ("SURFACE_CURVE('',#92,(#92),.CURVE_3D.)", "PLANE('',#41)"),
        ("B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.U.,.F.,.F.,(4000000000,2),(0.,1.),.U.)", "PLANE('',#41)"),
        ("B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.U.,.F.,.F.,(2,2),(1.,0.),.U.)", "PLANE('',#41)"),
        ("B_SPLINE_CURVE_WITH_KNOTS('',1,(),.U.,.F.,.F.,(),(),.U.)", "PLANE('',#41)"),
        ("BEZIER_CURVE('',9E18,(#1,#2),.U.,.F.,.F.)", "PLANE('',#41)"),
        (line, "RECTANGULAR_TRIMMED_SURFACE('',#97,0.,1.,0.,1.,.T.,.T.)"),
        (line, "SURFACE_OF_REVOLUTION('',#92,#97)"),
        (line, "SPHERICAL_SURFACE('',#41,0.)"),
        (line, "CONICAL_SURFACE('',#41,1.,1.5707963267948966)"),
        (line, "BEZIER_SURFACE('',1,1,((#1,#1),(#1,#1)),.U.,.F.,.F.,.F.)"),
    ] {
        let error = read(face(curve, surface).as_bytes(), TENTH).unwrap_err();
        assert!(error.key == "step-no-solids" && error.detail.contains("#98"), "{curve} {surface}: {error:?}");
    }
    let nested = wrapped(&format!("#1=A({}", "(".repeat(1_000_000)));
    assert_eq!(read(nested.as_bytes(), TENTH).unwrap_err().key, "step-no-solids");
}

/// Files of some hundred kilobytes that ask for far more than they hold. Before their work and memory were counted each
/// of them took over a minute or over 6 GB, or ended the program; now none takes more than some seconds.
#[test]
fn small_files_that_ask_for_much() {
    let shell = |faces: &str, more: &str| {
        format!(
            "{TETRAHEDRON}{more}#71=CLOSED_SHELL('',({faces}));#72=MANIFOLD_SOLID_BREP('b',#71);
             #81=SHAPE_REPRESENTATION('',(#72),$);"
        )
    };
    let good = "#61,#62,#63,#64";
    let edge = "#88=DIRECTION('',(1.,0.,0.));#89=VECTOR('',#88,1.);#90=VERTEX_POINT('',#1);#91=VERTEX_POINT('',#2);
        #92=LINE('',#1,#89);#93=EDGE_CURVE('',#90,#91,#92,.T.);#94=ORIENTED_EDGE('',*,*,#93,.T.);
        #95=ORIENTED_EDGE('',*,*,#93,.F.);#97=FACE_BOUND('',#96,.T.);#98=ADVANCED_FACE('',(#97),#51,.T.);";
    let long = |what: &str, n: usize| vec![what; n].join(",");
    let sweep = |surface: &str| {
        let n = 20_000;
        let ones = long("1", n - 4);
        let knots: Vec<String> = (0..n - 2).map(|k| k.to_string()).collect();
        format!(
            "{edge}#96=POLY_LOOP('',({}));#200=B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.U.,.F.,.F.,(4,{ones},4),({}),.U.);
             #201={surface};#99=ADVANCED_FACE('',(#97),#201,.T.);",
            long("#1,#2,#3", n / 3),
            long("#1,#2,#3,#4", n / 4),
            knots.join(",")
        )
    };
    // 2^16 times the same solid, in a product within a product.
    let mut nested = String::new();
    for id in (1000..=1160).step_by(10) {
        nested += &format!(
            "#{id}=PRODUCT('p','',$,());#{}=PRODUCT_DEFINITION_FORMATION('','',#{id});#{}=PRODUCT_DEFINITION('','',#{},$);",
            id + 1,
            id + 2,
            id + 1
        );
        for k in [3, 4].iter().filter(|_| id < 1160) {
            let (own, next) = (id + 2, id + 12);
            nested += &format!("#{}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('','','',#{own},#{next},$);", id + k);
        }
    }
    nested += "#74=PRODUCT_DEFINITION_SHAPE('','',#1162);#75=SHAPE_DEFINITION_REPRESENTATION(#74,#81);";
    let name = "N".repeat(200_000);
    let files = [
        ("words after words", format!("#1=X({}(1));", "A ".repeat(400_000))),
        ("one edge often", shell("#98", &format!("{edge}#96=EDGE_LOOP('',({}));", long("#94", 300_000)))),
        ("there and back", shell("#98", &format!("{edge}#96=EDGE_LOOP('',({}));", long("#94,#95", 150_000)))),
        ("a drawn spline", shell("#99", &sweep("SURFACE_OF_LINEAR_EXTRUSION('',#200,#89)"))),
        ("a turned spline", shell("#99", &sweep("SURFACE_OF_REVOLUTION('',#200,#41)"))),
        ("solids in solids", shell(&long(good, 3000), "") + &nested),
        (
            "a long name",
            shell(good, "")
                + &format!("#1000=PRODUCT('p','{name}',$,());#1001=PRODUCT_DEFINITION_FORMATION('','',#1000);")
                + "#1002=PRODUCT_DEFINITION('','',#1001,$);#74=PRODUCT_DEFINITION_SHAPE('','',#1002);
                   #75=SHAPE_DEFINITION_REPRESENTATION(#74,#81);",
        ),
        (
            "a Bezier curve of no points",
            shell(
                &format!("{good},#99"),
                "#200=BEZIER_CURVE('',3,(),.U.,.F.,.F.);#201=SURFACE_OF_REVOLUTION('',#200,#41);
                 #97=FACE_BOUND('',#11,.T.);#99=ADVANCED_FACE('',(#97),#201,.T.);",
            ),
        ),
        ("entities of many kinds", {
            let items: String = (600..2600).map(|id| format!("#{id}=STYLED_ITEM('',(#500),#72);")).collect();
            shell(good, "") + &format!("#500=({});", "A()".repeat(500_000)) + &items
        }),
    ];
    let look = |what: &str, data: &str| {
        let started = std::time::Instant::now();
        let bytes = read(wrapped(data).as_bytes(), TENTH).map_or(0, |model| {
            let of_face = |f: &Face| size_of::<Face>() + 24 * f.positions.len() + 12 * f.triangles.len();
            let of_path = |s: &Solid| s.path.iter().map(String::len).sum::<usize>();
            model.solids.iter().map(|s| of_path(s) + s.faces.iter().map(of_face).sum::<usize>()).sum()
        });
        assert!(bytes <= 5 * (MOST_BYTES / 4), "{what}: {bytes} bytes");
        let took = started.elapsed().as_secs_f64();
        assert!(took < 40.0, "{what}: {took:.0} s");
    };
    std::thread::scope(|scope| {
        for (what, data) in &files {
            scope.spawn(move || look(what, data));
        }
    });
}

/// A face that cannot be read is named, the rest of the solid is there, and it is not taken for closed.
#[test]
fn a_face_left_out_is_said() {
    let text = own(&box_and_tube()[..1]);
    let at = text.find("PLANE(").unwrap();
    let bad = format!("{}OFFSET_{}", &text[..at], &text[at..]);
    let model = read(bad.as_bytes(), TENTH).unwrap();
    assert!(!model.solids[0].closed && model.solids[0].faces.len() == 5);
    assert_eq!(model.skipped.len(), 1);
    assert!(
        model.skipped[0].0 == "step-skipped-face" && model.skipped[0].1.contains("OFFSET_PLANE"),
        "{:?}",
        model.skipped
    );
}
