//! The browser module's requests, run natively: the same code the page runs once built for wasm32.

use sim_wasm::handle;

/// Every machine of the registry is listed, in the language asked for.
#[test]
fn lists_every_machine() {
    let list = handle(0, "de").unwrap();
    for entry in sim_machines::MACHINES {
        assert!(list.contains(&format!("\"id\":\"{}\"", entry.id)), "{list}");
    }
}

/// The sizing check gives what `sim-cli verdicts` gives: the same checks, values and results.
#[test]
fn sizing_matches_the_command_line_verdicts() {
    let entry = sim_machines::MACHINES[0];
    let json = handle(2, &format!("{}\nen\n", entry.id)).unwrap();
    let cfg = entry.config();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    let load = sim_components::analysis::analyse_cycle_with(&mut sim, false).unwrap();
    let judged = sim_components::analysis::verdicts(&cfg, &load).unwrap();
    assert!(!judged.is_empty());
    for v in &judged {
        let row = format!("\"check\":\"{}\"", v.check);
        assert!(json.contains(&row), "{row} missing in {json}");
        assert!(json.contains(&format!("\"value\":{:?}", v.value)), "{json}");
    }
    assert!(json.contains(&format!("\"cycle_s\":{:?}", load.duration)), "{json}");
    // Labels come from the translations, not the check ids.
    assert!(json.contains("Winding rise"), "{json}");
    // Each row says its unit, its limit's source and its notes; the summary and the checks not judged come along.
    for key in [
        "\"unit\":",
        "\"source\":",
        "\"note_ids\":",
        "\"capped\":",
        "\"summary\":",
        "\"not_judged\":[",
        "\"left_out\":[{",
    ] {
        assert!(json.contains(key), "{key} missing in {json}");
    }
}

/// A sizing check's answer without `made_with`, which tells the second it was made at.
fn figures(request: &str) -> String {
    let answer = handle(2, request).unwrap();
    format!("{{{}", &answer[answer.find("\"machine\":").expect("whose figures")..])
}

/// A config the page sends is read as a config file: a changed value counts, a misspelt key is refused by name.
#[test]
fn a_config_from_the_page_is_checked_and_used() {
    let entry = sim_machines::MACHINES[0];
    let base = figures(&format!("{}\nen\n", entry.id));
    // The config's own text, its tags with it: the same check, every limit's source as the shipped config gives it.
    assert_eq!(figures(&format!("{}\nen\n{}", entry.id, entry.default_config)), base);
    // A changed value counts.
    let mut cfg = entry.config();
    cfg.set_text(&format!("mass.payload_kg = {:?}", 2.0 * cfg.f64("mass.payload_kg").unwrap())).unwrap();
    assert_ne!(figures(&format!("{}\nen\n{}", entry.id, cfg.to_text().unwrap())), base);
    let error = handle(2, &format!("{}\nen\n{}\n[no_such_table]\nno_such_key = 1\n", entry.id, entry.default_config))
        .unwrap_err();
    assert!(error.contains("no_such"), "{error}");
    assert!(handle(2, "no-such-machine\nen\n").unwrap_err().contains("no-such-machine"));
    assert!(handle(1, entry.id).unwrap().contains("[sim]"));
}

/// The C functions as the page calls them: a request in memory from `alloc`, the answer at `out_ptr`.
#[test]
fn the_c_functions_hand_back_json() {
    let request = b"en";
    let ptr = sim_wasm::alloc(request.len());
    unsafe { std::ptr::copy_nonoverlapping(request.as_ptr(), ptr, request.len()) };
    assert_eq!(unsafe { sim_wasm::call(0, ptr, request.len()) }, 0);
    let answer = unsafe { std::slice::from_raw_parts(sim_wasm::out_ptr(), sim_wasm::out_len()) };
    assert!(std::str::from_utf8(answer).unwrap().starts_with("[{\"id\":"));
    let ptr = sim_wasm::alloc(0);
    assert_eq!(unsafe { sim_wasm::call(99, ptr, 0) }, 1);
}

/// The 3D view's frame for every machine, read as the page reads it, against the machine's own scene from a native
/// simulation: at the start pose and after 0.5 s of its cycle, part by part the mesh, where the part's centre is, how
/// long the mesh is stretched along each axis of the part, and its colour.
#[test]
fn the_frame_draws_the_native_scene_of_every_machine_at_the_start_and_after_half_a_second() {
    for entry in sim_machines::MACHINES {
        let view = handle(3, &format!("{}\nen\n", entry.id)).unwrap();
        assert!(view.contains("\"low\":["), "{view}");
        let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        for seconds in [0.0, 0.5] {
            let ptr = sim_wasm::frame(seconds);
            let frame = unsafe { std::slice::from_raw_parts(ptr, sim_wasm::frame_len()) };
            sim.run(seconds, |_| {});
            let mut scene = sim_core::Scene::default();
            sim.scene(&mut scene);
            let (head, parts) = frame.split_at(sim_wasm::HEAD);
            assert_eq!(head[0], sim.time() as f32, "{}", entry.id);
            // A plate of any outline is a record per triangle: two fewer than its corners.
            let records = |part: &sim_core::Part| match &part.shape {
                sim_core::Shape::Prism { outline, .. } => outline.len() - 2,
                _ => 1,
            };
            let drawn: usize = scene.parts.iter().map(records).sum();
            assert_eq!(head[5] as usize, drawn, "{}", entry.id);
            let samples = head[7] as usize * sim_wasm::sample_len(sim.machine.motors().len());
            // Obstacles and the arrows of forces and torques.
            let obstacles = (head[6] + head[8]) as usize * sim_wasm::RECORD;
            assert_eq!(parts.len(), sim_wasm::RECORD * drawn + obstacles + samples, "{}", entry.id);
            assert_eq!(head[6] as usize, scene.obstacles.len(), "{}", entry.id);
            let mut parts = parts[..sim_wasm::RECORD * drawn].as_chunks::<{ sim_wasm::RECORD }>().0;
            if let Some(tool) = scene.tool {
                assert_eq!(&head[2..5], &tool.map(|v| v as f32), "{}", entry.id);
            }
            for part in &scene.parts {
                let (own, rest) = parts.split_at(records(part));
                parts = rest;
                let r = &own[0];
                let column = |c: usize| (r[1 + 4 * c..4 + 4 * c].iter().map(|v| v * v).sum::<f32>()).sqrt() as f64;
                // A profile's and a plate's own axes are turned in turn, for the mesh's y to be the long or the thin one.
                let turn = |mut lengths: [f64; 3]| {
                    let up = (0..3).find(|k| {
                        (0..3).all(|c| {
                            (column(c) - lengths[(k + 2 + c) % 3].abs().max(1e-6)).abs() < 1e-4 * (1.0 + column(c))
                        })
                    });
                    lengths.rotate_left((up.expect("another size") + 2) % 3);
                    lengths
                };
                let (round, centre, lengths) = match &part.shape {
                    sim_core::Shape::Box { size } => (None, part.pos, turn(*size)),
                    sim_core::Shape::Cylinder { radius, length } | sim_core::Shape::Screw { radius, length, .. } => {
                        (Some(true), part.pos, [2.0 * radius, *length, 2.0 * radius])
                    }
                    sim_core::Shape::Prism { outline, length } => {
                        // Between them the triangles reach as far along the plate's own x as its corners do.
                        let x = part.axes()[0];
                        let far = outline.iter().map(|p| p[0]).fold(f64::MIN, f64::max);
                        let corners = own.iter().flat_map(|r| {
                            [(-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5)].map(|(u, v)| {
                                let place = |i: usize| r[13 + i] + u * r[1 + i] + v * r[9 + i];
                                (0..3).map(|i| (place(i) as f64 - part.pos[i]) * x[i]).sum::<f64>()
                            })
                        });
                        let reach = corners.fold(f64::MIN, f64::max);
                        assert!((reach - far).abs() < 1e-5, "{} {}: {reach} for {far}", entry.id, part.id);
                        assert!(own.iter().all(|r| (r[0], &r[17..20]) == (3.0, &own[0][17..20])) && *length > 0.0);
                        continue;
                    }
                    sim_core::Shape::Segment { to, width } => {
                        let length = (0..3).map(|i| (to[i] - part.pos[i]).powi(2)).sum::<f64>().sqrt();
                        let middle = std::array::from_fn(|i| (part.pos[i] + to[i]) / 2.0);
                        match part.is_round() {
                            true => (Some(true), middle, [*width, length, *width]),
                            false => (Some(false), middle, turn([length, *width, part.thickness(*width)])),
                        }
                    }
                };
                let what = format!("{} {} at {seconds} s", entry.id, part.id);
                let boxes = [sim_wasm::BOX_MESH, sim_wasm::PROFILE_MESH, sim_wasm::PLATE_MESH, sim_wasm::MOTOR_MESH];
                assert!(round.is_none_or(|round| round != boxes.contains(&r[0])), "{what}: mesh {}", r[0]);
                assert!(r[20..24].iter().all(|v| v.is_finite() && *v >= 0.0) && r[20] <= 1.0 && r[21] <= 1.0, "{what}");
                for i in 0..3 {
                    assert!((r[13 + i] as f64 - centre[i]).abs() < 1e-5, "{what}: {r:?}");
                    assert!((column(i) - lengths[i].max(1e-6)).abs() < 1e-5 * (1.0 + lengths[i]), "{what}: {r:?}");
                }
                let own = sim_wasm::own_color(part);
                assert_eq!(&r[17..20], &sim_core::scene::part_color(own, part.highlight, part.heat), "{what}");
            }
        }
    }
}

/// By hand: a box 0.2 × 0.4 × 0.6 m at (1, 2, 3) turned a quarter turn from +x towards +z has its x side along +z,
/// its y side along y and its z side along -x. It then reaches 0.3 m in x (half of 0.6), 0.2 m in y and 0.1 m in z
/// out from its centre. A belt strip from the origin to (3, 0, 4), 0.02 m wide: 5 m long along (0.6, 0, 0.8), its
/// width along y, its 4 mm thickness along (0.6, 0, 0.8) × (0, 1, 0) = (-0.8, 0, 0.6), centred at (1.5, 0, 2).
#[test]
fn records_and_bounds_by_hand() {
    use sim_core::scene::{Part, Shape};
    let alone = sim_wasm::Among::default();
    let mut out = Vec::new();
    let part = Part::new("x", Shape::Box { size: [0.2, 0.4, 0.6] }, [1.0, 2.0, 3.0], [0.5, 0.5, 0.5]);
    sim_wasm::record(&part.turned(std::f64::consts::FRAC_PI_2), &alone, &mut out);
    let strip = Part::new("belt", Shape::Segment { to: [3.0, 0.0, 4.0], width: 0.02 }, [0.0; 3], [0.1, 0.1, 0.1]);
    sim_wasm::record(&strip, &alone, &mut out);
    // A wheel of radius 0.1 m and length 0.03 m drawn upright at (1, -3, 2), laid flat: at (1, 2, 3), its axis (the
    // mesh's y column) along -z, its x column along x and its z column along +y.
    let mut wheel = Part::new("drum", Shape::Cylinder { radius: 0.1, length: 0.03 }, [1.0, -3.0, 2.0], [0.5, 0.5, 0.5]);
    wheel.lay_flat();
    sim_wasm::record(&wheel, &alone, &mut out);
    let expected: [[f32; 20]; 3] = [
        [0.0, 0.0, 0.0, 0.2, 0.0, 0.0, 0.4, 0.0, 0.0, -0.6, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 1.0, 0.5, 0.5, 0.5],
        [0.0, 3.0, 0.0, 4.0, 0.0, 0.0, 0.02, 0.0, 0.0, -0.0032, 0.0, 0.0024, 0.0, 1.5, 0.0, 2.0, 1.0, 0.1, 0.1, 0.1],
        [1.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0, -0.03, 0.0, 0.0, 0.2, 0.0, 0.0, 1.0, 2.0, 3.0, 1.0, 0.5, 0.5, 0.5],
    ];
    assert_eq!(out.len(), 3 * sim_wasm::RECORD);
    for (got, want) in out.as_chunks::<{ sim_wasm::RECORD }>().0.iter().zip(expected) {
        assert!(got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-6), "{got:?}");
    }
    let (lo, hi) = sim_wasm::bounds(&out[..sim_wasm::RECORD]);
    let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6);
    assert!(near(lo, [0.7, 1.8, 2.9]) && near(hi, [1.3, 2.2, 3.1]), "{lo:?} {hi:?}");
}

/// What a part is drawn as goes by its kind: a level bar 40 mm square and 1 m long is a profile, its long side the mesh's y; a
/// plate 10 mm thin has its thin side there and bolts of 0.09 × 100 = 9 mm; a rod of radius 5 mm has balls of 1.7 × 5 = 8.5
/// mm; a pulley takes the pitch of the belt it stands among; a warm motor is matt paint in the colour of its warmth.
#[test]
fn parts_are_drawn_as_what_they_are() {
    use sim_core::scene::{Part, Shape};
    let grey = [0.7; 3];
    let mut belt = Part::new("belt", Shape::Segment { to: [1.0, 0.0, 0.0], width: 0.02 }, [0.0; 3], [0.1; 3]);
    belt.pitch = 0.008;
    let among = sim_wasm::Among::of(&[belt.clone()]);
    let of = |id: &'static str, shape: Shape, change: fn(&mut Part)| {
        let mut part = Part::new(id, shape, [0.0; 3], grey);
        change(&mut part);
        let mut out = Vec::new();
        sim_wasm::record(&part, &among, &mut out);
        assert_eq!(out.len(), sim_wasm::RECORD);
        out
    };
    let near = |a: f32, b: f32| (a - b).abs() < 1e-6;
    let bar = of("beam", Shape::Box { size: [1.0, 0.04, 0.04] }, |_| {});
    // Its x, 1 m, as the mesh's y (the second column); its own z and y beside it.
    assert!(
        bar[0] == sim_wasm::PROFILE_MESH && near(bar[5], 1.0) && near(bar[3], 0.04) && near(bar[10], 0.04),
        "{bar:?}"
    );
    let plate = of("plate", Shape::Box { size: [0.2, 0.1, 0.01] }, |_| {});
    assert!(plate[0] == sim_wasm::PLATE_MESH && near(plate[7], 0.01) && near(plate[22], 0.009), "{plate:?}");
    let rod = of("rod", Shape::Cylinder { radius: 0.005, length: 0.3 }, |_| {});
    assert!(rod[0] == sim_wasm::ROD_MESH && near(rod[22], 0.0085) && rod[20] == 1.0, "{rod:?}");
    let pulley = of("pulley", Shape::Cylinder { radius: 0.03, length: 0.025 }, |_| {});
    assert!(pulley[0] == sim_wasm::PULLEY_MESH && near(pulley[23], 0.008), "{pulley:?}");
    let motor = of("motor", Shape::Box { size: [0.08, 0.14, 0.08] }, |p| p.heat = Some(0.5));
    assert!(motor[0] == sim_wasm::MOTOR_MESH && motor[20..22] == [0.0, 0.6], "{motor:?}");
    assert_eq!(motor[17..20], sim_core::scene::part_color(grey, 0.0, Some(0.5)));
    let rope = of("rope", Shape::Segment { to: [0.0, 0.0, 2.0], width: 0.006 }, |_| {});
    assert!(rope[0] == sim_wasm::LINE_MESH && near(rope[7], 2.0) && near(rope[22], 0.003), "{rope:?}");
    // Near black, an arm is drawn in slate, or it is a hole in the picture; a rope stays dark, a blue its own.
    let coloured = |id, color| sim_wasm::own_color(&Part::new(id, Shape::Box { size: [0.1; 3] }, [0.0; 3], color));
    assert_eq!(coloured("upper-arm", [0.15, 0.16, 0.18]), [0.29, 0.36, 0.46]);
    assert_eq!(coloured("rope", [0.15; 3]), [0.15; 3]);
    assert_eq!(coloured("upper-arm", [0.1, 0.1, 0.3]), [0.1, 0.1, 0.3]);
}

/// By hand, on a machine 3 m across, drawn 3 / 1.5 = 2 times as large. A force of 90 N along +z is 0.1 log10(1 + 90 / 10) × 2 =
/// 0.2 m long, its shaft 2 × 4.5 = 9 mm thick (half); one of 1 N, 0.1 log10(1.1) × 2 = 8.28 mm, has a shaft of a tenth of
/// that. A torque of 10 N m on a motor 60 × 100 × 80 mm at the origin, whose shaft points along -y: round the point 36 mm
/// (0.36 × 100) towards the shaft, 0.62 × hypot(60, 80) = 62 mm out, and 2 pi (0.125 + 0.625 × log10(100) / 3) = 3.4034 rad
/// round it; the other way for a motor that turns the other way.
#[test]
fn arrows_by_hand() {
    use sim_core::scene::{Arrow, Part, Shape};
    let near = |a: f32, b: f32| (a - b).abs() < 1e-5;
    let large = sim_wasm::arrow_scale([0.0; 3], [1.0, 2.0, 2.0]);
    assert!((large - 2.0).abs() < 1e-12);
    let mut out = Vec::new();
    let mut arrow = Arrow { pos: [1.0, 2.0, 3.0], force: [0.0, 0.0, 90.0], owner_key: "x" };
    sim_wasm::record_force(&arrow, 4, large, &mut out);
    assert_eq!(out.len(), sim_wasm::RECORD);
    assert_eq!(out[0], sim_wasm::FORCE_MESH);
    assert!(near(out[5], 0.0) && near(out[6], 0.0) && near(out[7], 0.2) && out[13..16] == [1.0, 2.0, 3.0], "{out:?}");
    assert!(out[17..20] == [90.0, 4.0, 0.0] && near(out[22], 0.009), "{out:?}");
    out.clear();
    arrow.force = [0.0, 0.0, 1.0];
    sim_wasm::record_force(&arrow, 0, large, &mut out);
    assert!(near(out[7], 0.008_279) && near(out[22], 0.000_828), "{out:?}");
    out.clear();
    let mut motor = Part::new("motor", Shape::Box { size: [0.06, 0.1, 0.08] }, [0.0; 3], [0.5; 3]);
    sim_wasm::record_torque(&motor, 1, 10.0, large, &mut out);
    assert!(out[0] == sim_wasm::TORQUE_MESH && near(out[14], -0.036) && near(out[6], -1.0), "{out:?}");
    // Out along x, on along the mesh's z: its x, its axis and its z turn right-handed (x × -y = -z, so z = y' × x).
    let [x, y, z] = [1, 5, 9].map(|at| [out[at], out[at + 1], out[at + 2]].map(f64::from));
    let on = sim_core::draw::cross(y, x);
    assert!((0..3).all(|i| (on[i] - z[i]).abs() < 1e-6) && (sim_core::draw::norm(x) - 0.062).abs() < 1e-6, "{out:?}");
    assert!(out[17..19] == [10.0, 1.0] && near(out[19], 3.403_392), "{out:?}");
    out.clear();
    motor.reversed = true;
    sim_wasm::record_torque(&motor, 1, 10.0, large, &mut out);
    assert!(near(out[19], -3.403_392), "{out:?}");
}

/// The view's arrows are the native scene's forces over 0.5 N, in their order and size, and the turning motors' torques; the
/// page gets a name for each force, in its language.
#[test]
fn the_view_has_the_scenes_forces_and_the_motors_torques() {
    let mut forces = 0;
    for entry in sim_machines::MACHINES {
        handle(3, &format!("{}\nen\n", entry.id)).unwrap();
        let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        let frame = unsafe { std::slice::from_raw_parts(sim_wasm::frame(0.2), sim_wasm::frame_len()) };
        sim.run(0.2, |_| {});
        let mut scene = sim_core::Scene::default();
        sim.scene(&mut scene);
        let from = sim_wasm::HEAD + sim_wasm::RECORD * (frame[5] + frame[6]) as usize;
        let arrows = &frame[from..from + sim_wasm::RECORD * frame[8] as usize];
        let (own, torques): (Vec<&[f32; sim_wasm::RECORD]>, Vec<_>) =
            arrows.as_chunks::<{ sim_wasm::RECORD }>().0.iter().partition(|r| r[0] == sim_wasm::FORCE_MESH);
        let names = json(&handle(17, &format!("{}\nde\n", entry.id)).unwrap());
        let tr = sim_machines::translations("de", entry);
        let sizes = scene.arrows.iter().map(|a| (a, sim_core::draw::norm(a.force))).filter(|(_, f)| *f > 0.5);
        assert_eq!(own.len(), sizes.clone().count(), "{}", entry.id);
        for (r, (arrow, force)) in own.iter().zip(sizes) {
            assert_eq!(r[17], force as f32, "{}", entry.id);
            assert_eq!(names[r[18] as usize], tr.tr(arrow.owner_key), "{}", entry.id);
        }
        for r in &torques {
            assert_eq!(r[17], sim.control.drives[r[18] as usize].torque as f32, "{}", entry.id);
        }
        forces += own.len();
    }
    assert!(forces > 0);
}

/// The view's camera, worked out by the page's own script in Node; without Node it says so and passes. By hand, the field
/// of view 0.8 rad, t = tan(0.4) = 0.422793:
/// - looking along -x (yaw 0, pitch 0) from 5 m, the picture's right is +y and its up +z; (0, 1, 0) lies at 1 / (5 t) =
///   0.473045 of half the height, half of that across a picture twice as wide; the camera stands at (5, 0, 0);
/// - a cube of side 2 seen so in a picture as wide as high: its near face, 1 m nearer, needs 1 + 1 / t = 3.365224 m, with
///   the margin of 8 % 3.634442; half as wide as high, 1 + 2 / t = 5.730448, 6.188884;
/// - a drag by half the picture's height moves what is 5 m off by 5 t: the camera's middle goes by -2.113967 along y;
/// - zooming in at a point of the picture leaves what lies there where it is;
/// - the lamp's map: straight from above, a point 1 m over the middle of a map 2 m wide and 4 m deep lies at depth -1/4;
/// - a box from (0, -1, -1) to (2, 1, 1) holds a tool at (2, 0.5, unknown); one at (2, -3, 0) widens it to 3 m either way in y;
/// - a machine of 1 m radius stands on a grid of 0.1 m, one of 5 m on 1 m.
#[test]
fn the_camera_by_hand() {
    let page = include_str!("../web/index.html");
    let script = page.split("<script id=\"camera\">").nth(1).unwrap().split("</script>").next().unwrap();
    let test = r#"
        const near = (a, b, what) => { if (!(Math.abs(a - b) < 1e-5)) throw new Error(`${what}: ${a}, not ${b}`); };
        const camera = { yaw: 0, pitch: 0, zoom: 1, pan: [0, 0, 0], fitted: 5 }, m = new Float64Array(16), eye = [0, 0, 0];
        const seen = (p, aspect) => {
          cameraMatrix(m, eye, camera, camera.pan, aspect, 0.1, 100);
          const at = [0, 1, 2, 3].map((r) => m[r] * p[0] + m[4 + r] * p[1] + m[8 + r] * p[2] + m[12 + r]);
          return at.slice(0, 3).map((v) => v / at[3]);
        };
        near(seen([0, 1, 0], 1)[0], 0.473045, "right"); near(seen([0, 1, 0], 2)[0], 0.236523, "wide"); near(seen([0, 0, 1], 2)[1], 0.473045, "up");
        near(eye[0], 5, "eye"); near(seen([4.9, 0, 0], 1)[2], -1, "near"); near(seen([-95, 0, 0], 1)[2], 1, "far");
        near(fitDistance([-1, -1, -1], [1, 1, 1], camera, 1), 3.634442, "fit"); near(fitDistance([-1, -1, -1], [1, 1, 1], camera, 0.5), 6.188884, "fit, upright");
        panCamera(camera, 1, 0); near(camera.pan[1], -2.113967, "pan"); near(camera.pan[0], 0, "pan"); near(seen([0, 0, 0], 1)[0], 1, "pan follows");
        Object.assign(camera, { yaw: 0.7, pitch: 0.4, pan: [0.1, 0.2, 0.3] });
        const [right, up] = cameraAxes(camera), k = 5 * Math.tan(0.4), p = camera.pan.map((v, i) => v + k * (0.5 * 1.6 * right[i] - 0.3 * up[i]));
        near(seen(p, 1.6)[0], 0.5, "before"); zoomCamera(camera, 0.4, 0.5, -0.3, 1.6); near(camera.zoom, 0.4, "zoom");
        near(seen(p, 1.6)[0], 0.5, "under the pointer, across"); near(seen(p, 1.6)[1], -0.3, "under the pointer, up");
        zoomCamera(camera, 1e9); near(camera.zoom, 20, "the most");
        flatCamera(m, [0, 0, 1], [1, 2, 3], 2, 4); near(m[10] * 4 + m[14], -0.25, "depth"); near(m[0] * 3 + m[4] * 2 + m[8] * 4 + m[12], 1, "edge");
        const fit = { centre: [1, 0, 0], low: [0, -1, -1], high: [2, 1, 1] };
        if (reachOut(fit, [9, 2, 0.5, NaN], 1) || !reachOut(fit, [9, 2, -3, 0], 1)) throw new Error("reach");
        near(fit.low[1], -3, "reach"); near(fit.high[1], 3, "reach"); near(fit.high[0], 2, "reach");
        near(gridCell(1), 0.1, "grid"); near(gridCell(5), 1, "grid");
    "#;
    match std::process::Command::new("node").args(["-e", &format!("{script}\n{test}")]).output() {
        Ok(out) => assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr)),
        Err(e) => eprintln!("skipped: no node ({e})"),
    }
}

/// The cycle time in the 3D view's legend is a pass from one start of the cycle to the next, which is the pass the
/// sizing check measures: the two agree to one base step once the view has run three passes.
#[test]
fn the_view_times_the_cycle_as_the_sizing_check_does() {
    let entry = sim_machines::MACHINES[0];
    let cfg = entry.config();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    let load = sim_components::analysis::analyse_cycle_with(&mut sim, false).unwrap();
    handle(3, &format!("{}\nen\n", entry.id)).unwrap();
    let ptr = sim_wasm::frame(3.0 * load.duration + 1.0);
    let cycle = unsafe { *ptr.add(1) } as f64;
    assert!((cycle - load.duration).abs() <= 1.01 * sim.dt, "{cycle} against {}", load.duration);
}

/// The error the page reads when `frame` refuses: the answer at `out_ptr`, as JSON; `None` where it ran.
fn refused(seconds: f64) -> Option<String> {
    sim_wasm::frame(seconds).is_null().then(|| {
        let answer = unsafe { std::slice::from_raw_parts(sim_wasm::out_ptr(), sim_wasm::out_len()) };
        String::from_utf8(answer.to_vec()).unwrap()
    })
}

/// An infinite, a NaN, a negative and an over-long time are refused with an error, and the view runs on afterwards;
/// before the fix an infinite time ran the step count to `u64::MAX` and hung the page.
#[test]
fn frame_refuses_times_that_are_not_finite_or_too_long() {
    handle(3, &format!("{}\nen\n", sim_machines::MACHINES[1].id)).unwrap();
    for seconds in [f64::INFINITY, f64::NAN, -1.0, sim_wasm::MAX_FRAME_S + 1.0, 1e300] {
        let error = refused(seconds).unwrap_or_else(|| panic!("{seconds} was run"));
        assert!(error.starts_with("{\"error\":\"frame: "), "{error}");
    }
    assert!(refused(0.01).is_none());
    // 0.01 s at 62.5 µs a step: 160 steps, and nothing more for 0 s.
    let ptr = sim_wasm::frame(0.0);
    assert!((unsafe { *ptr } as f64 - 0.01).abs() < 1e-6);
}

/// The machine files of machines/ are listed and run; one handed in is checked as a file (an error names the file
/// and the line) and is then a machine like the others.
#[test]
fn machine_files_are_listed_handed_in_and_run() {
    let list = handle(0, "en").unwrap();
    let names = [
        "corexy.toml",
        "h-bot.toml",
        "planar-delta.toml",
        "rack-gantry.toml",
        "screw-portal.toml",
        "single-axis.toml",
        "t-gantry.toml",
        "xyz-portal.toml",
    ];
    // Listed by their own [machine] name, not the file name; one that takes a registered machine's name (its key) is
    // marked as that machine's file form.
    let rows: Vec<serde_json::Value> = serde_json::from_str(&list).unwrap();
    for name in names {
        let row = rows.iter().find(|r| r["id"] == format!("file:{name}")).unwrap_or_else(|| panic!("{name}: {list}"));
        assert_eq!(row["file"], true);
        assert!(!row["name"].as_str().unwrap().ends_with(".toml"), "{row}");
    }
    let of = |file: &str| rows.iter().find(|r| r["id"] == format!("file:{file}")).unwrap()["of"].clone();
    assert_eq!(of("corexy.toml"), serde_json::Value::Null);
    for lang in ["en", "de"] {
        let rows: Vec<serde_json::Value> = serde_json::from_str(&handle(0, lang).unwrap()).unwrap();
        let file = rows.iter().find(|r| r["id"] == "file:single-axis.toml").unwrap();
        let builtin = rows.iter().find(|r| r["id"] == file["of"]).unwrap_or_else(|| panic!("{file}"));
        assert_eq!((file["name"].clone(), builtin["file"].clone()), (builtin["name"].clone(), false.into()), "{lang}");
    }
    let names_de: Vec<serde_json::Value> = serde_json::from_str(&handle(0, "de").unwrap()).unwrap();
    let single =
        |rows: &[serde_json::Value]| rows.iter().find(|r| r["id"] == "file:single-axis.toml").unwrap()["name"].clone();
    assert_ne!(single(&rows), single(&names_de), "translated");
    let text = include_str!("../../../machines/single-axis.toml");
    assert!(handle(1, "file:single-axis.toml").unwrap().contains("[machine]"));
    let shipped = figures("file:single-axis.toml\nen\n");
    assert!(shipped.contains("\"verdicts\":[{"), "{shipped}");
    // Handed in under a name of its own: the same machine and config give the same sizing check.
    let loaded = handle(4, &format!("mine.toml\nen\n{text}")).unwrap();
    assert!(loaded.starts_with("{\"id\":\"upload:mine.toml\""), "{loaded}");
    assert!(handle(0, "en").unwrap().contains("\"id\":\"upload:mine.toml\""));
    assert_eq!(figures("upload:mine.toml\nen\n"), shipped);
    assert!(handle(3, "upload:mine.toml\nen\n").unwrap().contains("\"low\":"));
    // A misspelt key in the file: refused, by file, line and key.
    let broken = text.replacen("\n[sim]", "\n[sim]\nno_such_key = 1\n", 1);
    let line = broken.lines().position(|l| l.starts_with("no_such_key")).unwrap() + 1;
    let error = handle(4, &format!("broken.toml\nen\n{broken}")).unwrap_err();
    assert!(error.contains(&format!("broken.toml:{line}")) && error.contains("no_such_key"), "{error}");
}

/// A JSON machine file is read as the same machine as its TOML text (`sim_machines::json_to_toml` converts it): the same
/// sizing check; a broken one is refused with its file name.
#[test]
fn a_json_machine_file_is_the_same_machine() {
    let text = include_str!("../../../machines/single-axis.toml");
    let value: toml::Value = toml::from_str(text).unwrap();
    let as_json = serde_json::to_string(&value).unwrap();
    let loaded = handle(4, &format!("mine.json\nen\n{as_json}")).unwrap();
    assert!(loaded.starts_with("{\"id\":\"upload:mine.json\""), "{loaded}");
    // The same check; a JSON file carries no comments, so its limits' sources are "not stated" but those a named part
    // brings.
    let untagged = |request: &str| {
        let mut json: serde_json::Value = serde_json::from_str(&figures(request)).unwrap();
        let mut sources = Vec::new();
        for row in json["verdicts"].as_array_mut().unwrap() {
            let row = row.as_object_mut().unwrap();
            sources.push(row.remove("source").unwrap());
            row.remove("source_label");
        }
        (json, sources)
    };
    let (json, file) = (untagged("upload:mine.json\nen\n"), untagged("file:single-axis.toml\nen\n"));
    assert_eq!(json.0, file.0);
    let unstated = |sources: &[serde_json::Value]| sources.iter().filter(|s| *s == "not-stated").count();
    assert!(unstated(&json.1) > unstated(&file.1), "{:?} against {:?}", json.1, file.1);
    assert!(handle(4, "broken.json\nen\n{\"machine\": ").unwrap_err().contains("line"));
}

/// The scopes of a path's run: one row a millisecond from the start of the path to 0.3 s after its end, time from 0.
#[test]
fn scopes_of_a_path_run_to_its_end() {
    let entry = sim_machines::MACHINES[1];
    let path = "line,0.5\nline,0.2\n";
    let answer = json(&handle(10, &format!("{}\nen path\n\n---\n{path}", entry.id)).unwrap());
    let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    let end = sim.plan_path(&sim_components::path::parse(path).unwrap(), false).unwrap().last().unwrap().0;
    let time = answer["time"].as_array().unwrap();
    // The last row is the last whole millisecond within the path and the rest, and the first is the first one.
    let (first, last) = (time[0].as_f64().unwrap(), time.last().unwrap().as_f64().unwrap());
    assert!((first - 1e-3).abs() < 1e-9 && (last - (end + 0.3)).abs() < 2e-3, "{first} {last} {end}");
    assert!(answer["motors"][0]["data"][1].as_array().unwrap().iter().any(|v| v.as_f64().is_some_and(|v| v != 0.0)));
}

/// A path's scopes choose the stride from its duration before recording: none up to 30 s (30 000 ms rows), then the
/// least that keeps 30 000 rows at most (31 s: 31 000 ms rows, every 2nd; 90 s every 3rd).
#[test]
fn a_long_path_is_thinned_before_it_is_recorded() {
    use sim_wasm::scope_stride;
    assert_eq!([0.0, 0.3, 30.0].map(scope_stride), [1, 1, 1]);
    assert_eq!([30.001, 31.0, 60.0, 60.001, 90.0].map(scope_stride), [2, 2, 2, 3, 3]);
}

/// A fit without a trace or a sweep says so.
#[test]
fn fit_wants_a_trace_or_a_sweep() {
    assert!(handle(6, &format!("{}\nen\n\n---\n\n%%%\n\n%%%\n", first())).is_err());
}

/// The fit's rows (quantity, of, fitted) of the page's answer.
fn fitted_rows(answer: &str) -> Vec<(String, String, Option<f64>)> {
    let rows = json(answer)["rows"].as_array().unwrap().clone();
    rows.iter()
        .map(|r| (r[0].as_str().unwrap().to_string(), r[1].as_str().unwrap().to_string(), r[3].as_f64()))
        .collect()
}

/// A vendor export through its mapping file, the dataset `example-synthetic-belt-axis` as `sim-cli fit --map` reads it:
/// the page fits what `import` and `fit_rigid` fit, number for number, and with the option `stiffness` adds the
/// stiffness rows of `fit_move_stiffness` on the same trace (or refuses with its message where its moves do not ring).
#[test]
fn a_vendor_export_is_fitted_through_its_mapping_file() {
    use sim_components::identify::{BELT_STIFFNESS_KEY, fit_move_stiffness, fit_rigid};
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../datasets/example-synthetic-belt-axis/");
    let (trace, map) = (
        std::fs::read_to_string(format!("{dir}trace.csv")).unwrap(),
        std::fs::read_to_string(format!("{dir}map.toml")).unwrap(),
    );
    // The machine the dataset was recorded on, by its own dataset.toml (the tests name no machine).
    let dataset: toml::Value = toml::from_str(&std::fs::read_to_string(format!("{dir}dataset.toml")).unwrap()).unwrap();
    let entry = sim_machines::find(dataset["machine"]["simulator"].as_str().unwrap()).unwrap();
    let mut cfg = entry.config();
    cfg.set_text("effects.payload = false").unwrap();
    let request = |options: &str| {
        format!("{}\nen{options}\n{}\n---\n{trace}\n%%%\n{map}\n%%%\n", entry.id, cfg.to_text().unwrap())
    };
    let rows = fitted_rows(&handle(6, &request("")).unwrap());
    let resolved = sim_components::catalog::resolve(entry, &cfg).unwrap();
    let imported =
        sim_components::import::import(&trace, &sim_components::import::Mapping::parse(&map).unwrap()).unwrap().trace;
    let own = fit_rigid(entry, &resolved, &imported).unwrap()[0].clone().unwrap();
    // The rigid values, then the friction beyond its sliding level the trace shows, as `sim-cli fit` writes them.
    let rigid = ["moved_mass_kg", "viscous_friction_n_s_m", "coulomb_friction_n", "constant_force_n"];
    let expected: Vec<(&str, Option<f64>)> = (rigid.iter().zip(own.fitted).map(|(q, v)| (*q, Some(v))))
        .chain(own.details.iter().map(|d| (d.quantity, Some(d.fitted))))
        .collect();
    assert!(own.payload_steps.is_empty() && !own.details.is_empty(), "{own:?}");
    assert_eq!(rows.iter().map(|r| (r.0.as_str(), r.2)).collect::<Vec<_>>(), expected);
    // The run had no payload: the fitted mass is the config's moved mass within the fit's error.
    assert!((own.fitted[0] - own.config[0]).abs() < 3.0 * own.error[0].max(1e-3 * own.config[0]), "{own:?}");
    match fit_move_stiffness(entry, &resolved, &imported, BELT_STIFFNESS_KEY) {
        Ok(fit) => {
            let rows = fitted_rows(&handle(6, &request(" stiffness")).unwrap());
            assert_eq!(
                rows[expected.len()..expected.len() + 3].iter().map(|r| r.2).collect::<Vec<_>>(),
                [Some(fit.factor), Some(fit.ringing), Some(fit.residual)]
            );
            assert_eq!(rows[expected.len()].1, BELT_STIFFNESS_KEY);
        }
        Err(e) => assert!(handle(6, &request(" stiffness")).unwrap_err().contains(&e.detail), "{}", e.detail),
    }
}

/// A measured sweep in the page's fit is `fit_sweep` of it: the config's own sweep of the first machine whose first motor
/// has a resonance dip between 40 and 130 Hz (as `sim-cli fit --sweep` is tested) gives the config's resonance back to
/// 1e-3, and the page's numbers are the library's.
#[test]
fn a_measured_sweep_is_fitted_in_the_page() {
    use sim_components::analysis::{frequency_sweep, log_spaced};
    let frequencies = log_spaced(40.0, 130.0, 36);
    let (entry, cfg, points) = sim_machines::MACHINES
        .iter()
        .find_map(|entry| {
            let mut cfg = entry.config();
            if cfg.bool("effects.gearbox_lost_motion").is_ok() {
                cfg.set_text("effects.gearbox_lost_motion = false").unwrap();
            }
            let points = frequency_sweep(entry, &cfg, 0, &frequencies, 1.5).ok()?;
            sim_components::identify::resonance(&points).map(|_| (*entry, cfg, points))
        })
        .expect("a machine with a dip");
    let csv: String = std::iter::once("frequency_hz,gain_rad_s_per_nm".to_string())
        .chain(points.iter().map(|p| format!("{:?},{:?}", p.frequency, p.gain)))
        .collect::<Vec<_>>()
        .join("\n");
    let answer = handle(
        6,
        &format!("{}\nen motor=0 amplitude=1.5\n{}\n---\n\n%%%\n\n%%%\n{csv}", entry.id, cfg.to_text().unwrap()),
    )
    .unwrap();
    let rows = fitted_rows(&answer);
    let measured = sim_components::identify::parse_sweep(&csv).unwrap();
    let resolved = sim_components::catalog::resolve(entry, &cfg).unwrap();
    let shared = sim_components::identify::fit_sweep(entry, &resolved, 0, &measured, 1.5).unwrap().unwrap();
    assert_eq!(
        rows.iter().map(|r| r.0.as_str()).collect::<Vec<_>>(),
        ["resonance_hz", "resonance_damping"],
        "{}",
        entry.id
    );
    assert_eq!((rows[0].2, rows[1].2), (Some(shared.fitted.frequency), Some(shared.fitted.damping)));
    assert!((shared.fitted.frequency / shared.config.frequency - 1.0).abs() < 1e-3, "{}: {answer}", entry.id);
    assert!(handle(6, &format!("{}\nen motor=7\n\n---\n\n%%%\n\n%%%\n{csv}", entry.id)).is_err());
}

/// The second machine's path from 0.1 m (its start pose) to 0.5 m and back to 0.2 m: the sizing check of the path is
/// `analyse_trajectory` of the same planned poses, and the 3D view runs it to its end and stands where a native run
/// of it stands.
#[test]
fn a_path_runs_in_the_sizing_check_and_the_view() {
    let entry = sim_machines::MACHINES[1];
    let path = "line,0.5\n# back\nline,0.2\n";
    let json = handle(2, &format!("{}\nen path\n\n---\n{path}", entry.id)).unwrap();
    let cfg = entry.config();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    let pieces = sim_components::path::parse(path).unwrap();
    let points = sim.plan_path(&pieces, false).unwrap();
    let end = points.last().unwrap().0;
    let load = sim_components::analysis::analyse_trajectory_with(&mut sim, points, false).unwrap();
    assert!(json.contains(&format!("\"cycle_s\":{:?}", load.duration)), "{json}");
    assert!(json.contains(&format!("\"peak_torque_nm\":{:?}", load.motors[0].peak_torque)), "{json}");
    assert!(handle(2, &format!("{}\nen path time-optimal\n\n---\n{path}", entry.id)).unwrap().contains("\"verdicts\""));
    handle(3, &format!("{}\nen path\n\n---\n{path}", entry.id)).unwrap();
    let x = unsafe { *sim_wasm::frame(end + 1.0).add(2) };
    let mut native = sim_components::Sim::new(entry, &cfg).unwrap();
    native.command(sim_components::Command::Trajectory(native.plan_path(&pieces, false).unwrap())).unwrap();
    native.run(end + 1.0, |_| {});
    assert_eq!(x, native.tool_point().unwrap()[0] as f32);
    assert!(handle(2, &format!("{}\nen path\n\n---\nline,oops\n", entry.id)).unwrap_err().contains("oops"));
    assert!(handle(2, &format!("{}\nen path\n\n---\n# nothing\n", entry.id)).is_err());
}

/// The samples of 0.5 s of the first machine's cycle: 62.5 µs a step and 1 ms a sample make 16 steps a sample and 500
/// samples, the first at 1 ms and the last at 0.5 s; and the highest torque and the lowest following error of motor 0
/// over the samples are those of a native run, step by step.
#[test]
fn samples_keep_every_peak_of_the_steps() {
    let entry = sim_machines::MACHINES[0];
    let view = handle(3, &format!("{}\nen\n", entry.id)).unwrap();
    let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    let size = sim_wasm::sample_len(sim.machine.motors().len());
    assert!(view.contains(&format!("\"sample\":{size}")), "{view}");
    sim.command(sim_components::Command::StartCycle).unwrap();
    let (mut peak, mut lowest) = (f64::MIN, f64::MAX);
    sim.run(0.5, |s| {
        peak = peak.max(s.control.drives[0].torque);
        lowest = lowest.min(s.control.drives[0].following_error);
    });
    let ptr = sim_wasm::frame(0.5);
    let frame = unsafe { std::slice::from_raw_parts(ptr, sim_wasm::frame_len()) };
    assert_eq!(frame[7], 500.0);
    let at = sim_wasm::HEAD + sim_wasm::RECORD * (frame[5] + frame[6] + frame[8]) as usize;
    let samples: Vec<&[f32]> = frame[at..].chunks(size).collect();
    assert_eq!(samples.len(), 500);
    assert!((samples[0][0] - 0.001).abs() < 1e-6 && (samples[499][0] - 0.5).abs() < 1e-6);
    let head = sim_wasm::SAMPLE_HEAD;
    // Motor 0: torque lowest, highest at head, head + 1; following error at head + 8, head + 9.
    let high = samples.iter().map(|s| s[head + 1]).fold(f32::MIN, f32::max);
    let low = samples.iter().map(|s| s[head + 8]).fold(f32::MAX, f32::min);
    assert_eq!((high, low), (peak as f32, lowest as f32));
    assert!(samples.iter().all(|s| s[head] <= s[head + 1] && s[4] >= 0.0));
}

/// By hand: an obstacle with its centre at (0.5, 0.2, 0.06) and 0.1 m on each side is the cube stretched by 0.1 along
/// each axis, moved to its centre, grey; touched, red. The second machine's config with it draws it in its frame.
#[test]
fn obstacles_are_drawn() {
    let mut obstacle = sim_core::scene::Obstacle {
        name: "fixture".into(),
        aabb: sim_core::Aabb { centre: [0.5, 0.2, 0.06], size: [0.1, 0.1, 0.1] },
        contact: false,
        ..Default::default()
    };
    let mut out = Vec::new();
    sim_wasm::record_obstacle(&obstacle, &mut out);
    obstacle.contact = true;
    sim_wasm::record_obstacle(&obstacle, &mut out);
    let want = [2.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.1, 0.0, 0.5, 0.2, 0.06, 1.0];
    assert!(out[..17].iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-7), "{out:?}");
    assert_eq!(&out[17..20], &[0.55, 0.57, 0.62]);
    assert_eq!(&out[sim_wasm::RECORD + 17..sim_wasm::RECORD + 20], &[0.9, 0.15, 0.1]);
    let entry = sim_machines::MACHINES[1];
    let cfg = entry.default_config.replacen(
        "\nobstacles = []",
        "\nobstacles = [{ name = \"fixture\", centre_m = [0.5, 0.2, 0.06], size_m = [0.1, 0.1, 0.1] }]",
        1,
    );
    handle(3, &format!("{}\nen\n{cfg}", entry.id)).unwrap();
    let frame = unsafe { std::slice::from_raw_parts(sim_wasm::frame(0.0), sim_wasm::frame_len()) };
    assert_eq!(frame[6], 1.0);
    let at = sim_wasm::HEAD + sim_wasm::RECORD * frame[5] as usize;
    assert_eq!(frame[at], sim_wasm::OBSTACLE_MESH);
    assert_eq!(&frame[at + 13..at + 16], &[0.5, 0.2, 0.06]);
}

/// The sizing check has every column of `sim-cli analyze`: housing rise, drive overload, current and energy among
/// them, the values of the native analysis; and per motor the operating points and the torque-speed curve. A figure
/// whose effect is off is null (the page's "–"), not a 0 that reads as measured: the housing rise without
/// effects.motor_thermal_nodes, the drive overload without effects.drive_overload, the braking resistor and DC link
/// figures without effects.dc_link, the energy fed back into the mains without effects.regenerative_supply, and the
/// dwell error on a path.
#[test]
fn sizing_has_the_columns_of_analyze() {
    let entry = sim_machines::MACHINES[0];
    let on = |cfg: &str| {
        let mut text = entry.default_config.to_string();
        for effect in ["motor_thermal_nodes", "drive_overload", "regenerative_supply"] {
            text = text.replacen(&format!("\n{effect} = false\n"), &format!("\n{effect} = true\n"), 1);
        }
        if cfg == "dc_link off" {
            text = text.replacen("\ndc_link = true\n", "\ndc_link = false\n", 1);
        }
        text
    };
    let text = on("");
    let json = handle(2, &format!("{}\nen\n{text}", entry.id)).unwrap();
    let mut sim = sim_components::Sim::new(entry, &sim_core::Config::parse(&text).unwrap()).unwrap();
    let load = sim_components::analysis::analyse_cycle_with(&mut sim, false).unwrap();
    let m = &load.motors[0];
    assert!(m.housing_rise > 0.0 && m.drive_overload > 0.0 && m.mains_energy > 0.0, "{m:?}");
    for (key, value) in [
        ("rms_current_a", m.rms_current),
        ("housing_rise_k", m.housing_rise),
        ("drive_overload", m.drive_overload),
        ("energy_in_j", m.energy_in),
        ("mains_energy_j", m.mains_energy),
        ("dc_link_peak_voltage_v", m.peak_dc_link_voltage),
        ("path_error_peak_m", load.path_error_peak),
        ("dwell_error_peak_m", load.dwell_error_peak),
    ] {
        assert!(json.contains(&format!("\"{key}\":{value:?}")), "{key} {value:?} missing in {json}");
    }
    for key in
        ["belt_tension_min_n", "guide_life_h", "motor_bearing_life_h", "\"points\":[[", "\"curve\":[[", "\"s1\":[["]
    {
        assert!(json.contains(key), "{key}");
    }
    let nulls = |json: &str| -> Vec<String> {
        let v: serde_json::Value = serde_json::from_str(json).unwrap();
        let motor = v["motors"][0].as_object().unwrap().iter().filter(|(_, x)| x.is_null()).map(|(k, _)| k.clone());
        let wide = v.as_object().unwrap().iter().filter(|(_, x)| x.is_null()).map(|(k, _)| k.clone());
        motor.chain(wide).collect()
    };
    let default = nulls(&handle(2, &format!("{}\nen\n", entry.id)).unwrap());
    for key in ["housing_rise_k", "drive_overload", "mains_energy_j", "tracking_error_peak_m"] {
        assert!(default.contains(&key.to_string()), "{key} not null in {default:?}");
    }
    assert!(!default.contains(&"dc_link_peak_voltage_v".to_string()), "{default:?}");
    let without_link = nulls(&handle(2, &format!("{}\nen\n{}", entry.id, on("dc_link off"))).unwrap());
    for key in
        ["braking_resistor_energy_j", "braking_resistor_mean_power_w", "dc_link_peak_voltage_v", "mains_energy_j"]
    {
        assert!(without_link.contains(&key.to_string()), "{key} not null in {without_link:?}");
    }
    let single = sim_machines::MACHINES[1].id;
    let on_path = nulls(&handle(2, &format!("{single}\nen path\n\n---\nline,0.5\n")).unwrap());
    assert!(
        on_path.contains(&"dwell_error_peak_m".to_string()) && !on_path.contains(&"tracking_error_peak_m".to_string())
    );
    // A tool without an axis in m has no place error (null, not 0); one without an axis in rad no turn error.
    let units = |e: &'static sim_core::MachineEntry| {
        let sim = sim_components::Sim::new(e, &e.config()).unwrap();
        sim.machine.axes().iter().map(|a| a.unit).collect::<Vec<_>>()
    };
    assert!(!units(entry).contains(&"rad"));
    assert!(default.contains(&"path_angle_error_peak_rad".to_string()), "{default:?}");
    let turning = sim_machines::MACHINES.iter().find(|e| units(e).iter().all(|&u| u == "rad")).unwrap();
    let turning = nulls(&handle(2, &format!("{}\nen\n", turning.id)).unwrap());
    for (key, null) in [("path_error_peak_m", true), ("dwell_error_peak_m", true), ("path_angle_error_peak_rad", false)]
    {
        assert_eq!(turning.contains(&key.to_string()), null, "{key} in {turning:?}");
    }
}

/// By hand from the first machine's motor 0 drive: the curve starts and ends at the no-load speed backwards, passes 0 rad/s
/// at the peak torque both ways, has the rated speed both ways as corners, and the S1 outline is the app's S1 line
/// (`charts::torque_speed`), closed: the verdict's S1 torque at standstill and at the rated speed, both ways.
#[test]
fn torque_speed_curve_by_hand() {
    let entry = sim_machines::MACHINES[0];
    let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    let drive = sim.control.drive_params_of(0);
    let (curve, s1) = sim_wasm::torque_speed_curve(drive);
    assert_eq!(curve[0].0, -drive.no_load_speed);
    assert_eq!(curve.last().unwrap().0, -drive.no_load_speed);
    let at_rest: Vec<f64> = curve.iter().filter(|p| p.0 == 0.0).map(|p| p.1).collect();
    assert_eq!(at_rest, [drive.peak_torque, -drive.peak_torque]);
    for s in [drive.rated_speed, -drive.rated_speed] {
        assert!(curve.iter().any(|p| p.0 == s), "{s}");
    }
    assert_eq!(s1.first(), s1.last());
    let line = sim_components::charts::torque_speed(drive, drive.bus_voltage).s1;
    assert_eq!(s1.len(), 2 * line[0].len() + 1);
    let still = drive.s1_torque(0.0).unwrap();
    assert!(s1.contains(&(0.0, still)) && s1.contains(&(0.0, -still)), "{s1:?}");
}

/// The page's sweep is `frequency_sweep` at the same frequencies: 3 from 10 Hz to 1000 Hz are 10, 100 and 1000 Hz.
#[test]
fn sweep_is_the_command_lines() {
    let entry = sim_machines::MACHINES[1];
    let json = handle(5, &format!("{}\nen motor=0 from=10 to=1000 count=3\n", entry.id)).unwrap();
    let cfg = entry.config();
    let amplitude = sim_components::analysis::default_sweep_amplitude(entry, &cfg).unwrap();
    let points = sim_components::analysis::frequency_sweep(entry, &cfg, 0, &[10.0, 100.0, 1000.0], amplitude).unwrap();
    assert_eq!(points.len(), 3);
    for p in points {
        assert!(json.contains(&format!("[{:?},{:?},{:?}]", p.frequency, p.gain, p.phase_deg)), "{json}");
    }
    assert!(handle(5, &format!("{}\nen motor=0.5\n", entry.id)).is_err());
    assert!(handle(5, &format!("{}\nen count=nope\n", entry.id)).unwrap_err().contains("count=nope"));
}

/// A trace that lacks the simulator's columns is refused with the trace's error, translated.
#[test]
fn fit_refuses_a_trace_without_its_columns() {
    let error = handle(6, &format!("{}\nen\n\n---\ntime,something\n0,1\n", sim_machines::MACHINES[1].id)).unwrap_err();
    assert!(error.contains("motor."), "{error}");
}

/// The page's texts come in the language asked for, with the simulator's quantity names asked for by key; every
/// English text has a German one.
#[test]
fn page_texts_in_both_languages() {
    let de = handle(7, "de\nquantity-torque\n").unwrap();
    assert!(de.contains("\"web-title\":\"Maschinensimulator\""), "{de}");
    assert!(de.contains("\"quantity-torque\":\"Drehmoment\""), "{de}");
    let en = handle(7, "en").unwrap();
    assert!(en.contains("\"web-col-housing_rise_k\":\"Housing rise [K]\""), "{en}");
    assert!(en.contains("\"web-col-mains_energy_j\":\"Fed back into the mains [J]\""), "{en}");
    let keys = |ftl: &str| -> Vec<String> {
        let lines = ftl.lines().filter(|l| !l.starts_with('#'));
        lines.filter_map(|l| l.split_once(" = ").map(|(k, _)| k.to_string())).collect()
    };
    assert_eq!(keys(include_str!("../i18n/en.ftl")), keys(include_str!("../i18n/de.ftl")));
}

/// The first registered machine: the tests name no machine (the architecture test).
fn first() -> &'static str {
    sim_machines::MACHINES[0].id
}

fn json(text: &str) -> serde_json::Value {
    serde_json::from_str(text).unwrap_or_else(|e| panic!("{e}: {text}"))
}

/// Every verdict has its margin as the sizing report has it: what is left of the limit. By hand for a check that must
/// stay below its limit: value 3 of limit 4 leaves 1 - 3 / 4 = +25 %; here from the run's own value and limit, and a
/// check passes exactly where its margin is not below 0.
#[test]
fn verdicts_have_their_margins() {
    let answer = json(&handle(2, &format!("{}\nen\n", first())).unwrap());
    let verdicts = answer["verdicts"].as_array().unwrap();
    let peak = verdicts.iter().find(|v| v["check"] == "motor-peak").expect("the first machine judges motor-peak");
    let (value, limit) = (peak["value"].as_f64().unwrap(), peak["limit"].as_f64().unwrap());
    assert!((peak["margin"].as_f64().unwrap() - (1.0 - value / limit)).abs() < 1e-12, "{peak}");
    for v in verdicts {
        let Some(margin) = v["margin"].as_f64() else { continue };
        assert_eq!(v["ok"].as_bool().unwrap(), margin >= 0.0, "{v}");
    }
}

/// The scopes are the rows `sim-cli compare` records of the cycle's second pass, one a millisecond, to 6 significant
/// digits: per motor angle, speed, torque, current, following error and winding temperature rise.
#[test]
fn scopes_are_the_recorded_pass() {
    let entry = sim_machines::MACHINES[0];
    let cfg = entry.config();
    let rows = sim_components::analysis::record_cycle(entry, &cfg).unwrap();
    let signals = sim_components::Sim::new(entry, &cfg).unwrap().signal_infos();
    let answer = json(&handle(10, &format!("{}\nen\n", first())).unwrap());
    let time = answer["time"].as_array().unwrap();
    assert_eq!(time.len(), rows.len());
    assert_eq!(answer["step_s"].as_f64(), Some(1e-3));
    let names: Vec<&str> = answer["signals"].as_array().unwrap().iter().map(|s| s["id"].as_str().unwrap()).collect();
    assert_eq!(names, sim_wasm::SCOPE_SIGNALS);
    assert_eq!(answer["signals"][2]["unit"], "N m");
    for motor in answer["motors"].as_array().unwrap() {
        for (i, name) in sim_wasm::SCOPE_SIGNALS.iter().enumerate() {
            let id = format!("motor.{}.{name}", motor["id"].as_str().unwrap());
            let c = signals.iter().position(|s| s.id == id).unwrap();
            for r in [0, rows.len() / 3, rows.len() - 1] {
                let got = motor["data"][i][r].as_f64().unwrap();
                assert!((got - rows[r][c]).abs() <= 5e-6 * rows[r][c].abs(), "{id} row {r}: {got}");
            }
        }
    }
    assert!(handle(10, "no-such-machine\nen\n").is_err());
}

/// A linear motor's numbers are in N and m/s wherever the page reads them: the sizing's per-motor units, the motor-speed
/// verdict's label, and the scopes' units.
#[test]
fn a_linear_motor_is_in_newtons_and_metres_per_second() {
    let sizing = json(&handle(2, "linear-motor-axis\nen\n").unwrap());
    let motor = &sizing["motors"][0];
    assert!(motor["torque_unit"] == "N" && motor["speed_unit"] == "m/s", "{motor}");
    let speed =
        sizing["verdicts"].as_array().unwrap().iter().find(|v| v["check"] == "motor-speed").expect("motor-speed");
    assert!(speed["label"].as_str().unwrap().contains("[m/s]"), "{speed}");
    let scopes = json(&handle(10, "linear-motor-axis\nen\n").unwrap());
    let units = |i: usize| scopes["signals"][i]["units"][0].as_str().unwrap().to_string();
    assert_eq!((units(0), units(1), units(2)), ("m".into(), "m/s".into(), "N".into()));
}

/// The form offers every number of the config with its label, and the catalogue's names for the parts: the motors of
/// the config's supply, and the gearboxes of a named motor only.
#[test]
fn the_form_offers_the_values_and_the_catalogue() {
    let form = json(&handle(8, &format!("{}\nde\n", first())).unwrap());
    let params = form["params"].as_array().unwrap();
    let payload = params.iter().find(|p| p["path"] == "mass.payload_kg").unwrap();
    assert_eq!(payload["value"], "2.0");
    assert_eq!(payload["label"], "Nutzlast [kg]", "{payload}");
    assert!(params.iter().all(|p| !p["path"].as_str().unwrap().starts_with("effects.")));
    let part = |form: &serde_json::Value, key: &str| {
        form["parts"].as_array().unwrap().iter().find(|p| p["key"] == key).unwrap()["options"].as_array().unwrap().len()
    };
    assert!(part(&form, "motor") > 10 && part(&form, "drive") > 3 && part(&form, "motor_supply") > 10, "{form}");
    assert_eq!(part(&form, "gearbox"), 0);
    let entry = sim_machines::MACHINES[0];
    let motor = entry.default_config.replacen("motor = \"\"", "motor = \"1FK2205-4AF\"", 1);
    assert!(part(&json(&handle(8, &format!("{}\nen\n{motor}", first())).unwrap()), "gearbox") > 0);
}

/// A change from the form is written over the value's own text, comments kept; the answer lists what differs from the
/// default, and those lines alone give the config back unless an array changed.
#[test]
fn changes_keep_the_comments_and_make_the_share_link() {
    let entry = sim_machines::MACHINES[0];
    let answer =
        json(&handle(9, &format!("{}\nen\n\n---\nmass.payload_kg = 3.5\ndrive.kv_1_s = 40", first())).unwrap());
    let text = answer["config"].as_str().unwrap();
    assert!(
        text.contains("payload_kg = 3.5 # [chosen] the task\n") && text.contains("kv_1_s = 40.0 # [chosen]\n"),
        "{text}"
    );
    for line in entry.default_config.lines().filter(|l| l.starts_with('#')) {
        assert!(text.contains(line), "{line}");
    }
    assert_eq!(answer["changed"], serde_json::json!(["drive.kv_1_s = 40.0", "mass.payload_kg = 3.5"]));
    assert_eq!(answer["compact"], true);
    // The link's lines on the default config give the same text.
    let from_link =
        json(&handle(9, &format!("{}\nen\n\n---\ndrive.kv_1_s = 40.0\nmass.payload_kg = 3.5", first())).unwrap());
    assert_eq!(from_link["config"], answer["config"]);
    // A part of a kind the config names none of gets a line of its own.
    let named = json(&handle(9, &format!("{}\nen\n\n---\nparts.bearing = \"6205-C\"", first())).unwrap());
    let text = named["config"].as_str().unwrap();
    assert!(text.contains("\nbearing = \"6205-C\"\n"));
    assert_eq!(text.lines().count(), entry.default_config.lines().count() + 1);
    // An unknown key and a value of another type are refused by name.
    assert!(handle(9, &format!("{}\nen\n\n---\nmass.no_such_kg = 1", first())).unwrap_err().contains("no_such_kg"));
    assert!(
        handle(9, &format!("{}\nen\n\n---\nmass.payload_kg = \"heavy\"", first())).unwrap_err().contains("payload_kg")
    );
    // A changed array (a cycle segment) is no `path = value` line: the link carries the whole text.
    // The first `dwell_s = 0.1` is the first segment's dwell.
    let moved = entry.default_config.replacen("dwell_s = 0.1\n", "dwell_s = 0.123\n", 1);
    assert_ne!(moved, entry.default_config);
    let answer = json(&handle(9, &format!("{}\nen\n{moved}\n---\n", first())).unwrap());
    assert_eq!(answer["compact"], false, "{answer}");
}

/// The module built for the browser against the native numbers (WebAssembly's libm against the platform's maths library,
/// amplified by the simulation). Since the simulation takes whole steps where its error allows and shafts break away from
/// rest (25 December 2026), rounding alone decides now and then for a step more or less, on one platform too: with 1e-10 to 1e-6 kg
/// more or less payload the CoreXY's peak following error lies between 9.208 and 9.220 mrad, and a belt gantry's warm
/// start leaves 0.03 to 0.26 mK. So: the cycle time to 1e-4; the scopes' RMS to 3e-4, their peaks, one base step's
/// value, to 3e-3; a check's value to 1e-3 of it or of its limit, the warm start's to 5e-3 of its 0.1 K; a margin to
/// 1e-3. Runs the built `sim_wasm.wasm` in Node; without either (no wasm build, no Node) it says so and passes. CI's job
/// `wasm` builds the module before the tests, so it runs there.
#[test]
fn the_wasm_build_agrees_with_the_native_numbers() {
    let target =
        std::env::var("CARGO_TARGET_DIR").unwrap_or_else(|_| format!("{}/../../target", env!("CARGO_MANIFEST_DIR")));
    let module = format!("{target}/wasm32-unknown-unknown/wasm/sim_wasm.wasm");
    if !std::path::Path::new(&module).exists() {
        eprintln!("skipped: no {module} (cargo build -p sim-wasm --profile wasm --target wasm32-unknown-unknown)");
        return;
    }
    let script = [
        "const [file, kind, text] = process.argv.slice(1);",
        // The page's import: the last seconds simulated it was told go to stderr.
        "let told = 0; const env = { progress: (s) => { told = s; }, early: () => {}, now: () => 86400 * 366 };",
        "WebAssembly.instantiate(require('fs').readFileSync(file), { env }).then(({ instance: { exports: w } }) => {",
        "const bytes = new TextEncoder().encode(text), ptr = w.alloc(bytes.length);",
        "new Uint8Array(w.memory.buffer, ptr, bytes.length).set(bytes);",
        "const code = w.call(+kind, ptr, bytes.length);",
        "process.stdout.write(new TextDecoder().decode(new Uint8Array(w.memory.buffer, w.out_ptr(), w.out_len())));",
        "process.stderr.write(String(told)); process.exitCode = code; });",
    ]
    .join("\n");
    let told = std::cell::Cell::new(0.0);
    let in_wasm = |kind: u32, request: &str| -> Option<serde_json::Value> {
        let run =
            std::process::Command::new("node").args(["-e", &script, &module, &kind.to_string(), request]).output();
        match run {
            Ok(out) if out.status.success() => {
                told.set(String::from_utf8_lossy(&out.stderr).trim().parse().unwrap_or(f64::NAN));
                Some(json(&String::from_utf8_lossy(&out.stdout)))
            }
            Ok(out) => panic!("node: {}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr)),
            Err(e) => {
                eprintln!("skipped: no node ({e})");
                None
            }
        }
    };
    let close = |a: f64, b: f64, scale: f64, share: f64, what: &str| {
        let tolerance = share * a.abs().max(b.abs()).max(scale) + 1e-12;
        assert!((a - b).abs() <= tolerance, "{what}: wasm {a}, native {b}");
    };
    for id in [first(), "file:corexy.toml"] {
        let request = format!("{id}\nen\n");
        let Some(wasm) = in_wasm(2, &request) else { return };
        // The page's clock: here 366 days after 1 January 1970.
        assert!(wasm["made_with"].as_str().unwrap().contains("1971-01-02T00:00:00Z"), "{}", wasm["made_with"]);
        let native = json(&handle(2, &request).unwrap());
        close(wasm["cycle_s"].as_f64().unwrap(), native["cycle_s"].as_f64().unwrap(), 0.0, 1e-4, "cycle_s");
        // The page heard how far it got: at least the measured cycle, less the 0.5 s between two reports. (How many
        // passes run before it depends on the machine's warm start, so no more is asked.)
        let cycle = native["cycle_s"].as_f64().unwrap();
        assert!(told.get() >= cycle - 0.5, "{id}: told {} s for a cycle of {cycle} s", told.get());
        let (wv, nv) = (wasm["verdicts"].as_array().unwrap(), native["verdicts"].as_array().unwrap());
        assert_eq!(wv.len(), nv.len());
        for (w, n) in wv.iter().zip(nv) {
            assert_eq!(w["check"], n["check"]);
            let what = format!("{id} {} {}", w["check"], w["motor"]);
            // The largest tooth load is a peak of the ringing in the backlash, which rounding alone moves: native too, 0.1529
            // to 0.1574 of the limit on the first machine with its payload changed in the 9th to the 14th digit.
            let near = if ["thermal-warm-start", "belt-tooth-load"].contains(&n["check"].as_str().unwrap()) {
                5.0
            } else {
                1.0
            };
            let limit = near * n["limit"].as_f64().unwrap_or(0.0).abs();
            for key in ["value", "limit"] {
                // A life goes with the load to the power of 3 to 10, and beyond 1e6 h the results only say so.
                let most = if n["check"].as_str().unwrap().ends_with("-life") { 1e6 } else { f64::INFINITY };
                let [a, b] = [w, n].map(|v| v[key].as_f64().unwrap_or(0.0).min(most));
                close(a, b, limit, 1e-3, &format!("{what} {key}"));
            }
            let (wm, nm) = (w["margin"].as_f64().unwrap_or(0.0), n["margin"].as_f64().unwrap_or(0.0));
            assert!((wm - nm).abs() <= near * 1e-3, "{what} margin: wasm {wm}, native {nm}");
        }
        // A machine that passes as it is ends "Make it work" at its first run: the others stop without an unwind, which the
        // module cannot do.
        let fixed = in_wasm(16, &request).unwrap();
        assert!(fixed["config"].is_string(), "{fixed}");
        let (wasm, native) = (in_wasm(10, &request).unwrap(), json(&handle(10, &request).unwrap()));
        for (wm, nm) in wasm["motors"].as_array().unwrap().iter().zip(native["motors"].as_array().unwrap()) {
            for (i, name) in sim_wasm::SCOPE_SIGNALS.iter().enumerate() {
                let stats = |v: &serde_json::Value| {
                    let xs: Vec<f64> = v.as_array().unwrap().iter().filter_map(serde_json::Value::as_f64).collect();
                    let peak = xs.iter().fold(0f64, |m, x| m.max(x.abs()));
                    (peak, (xs.iter().map(|x| x * x).sum::<f64>() / xs.len().max(1) as f64).sqrt())
                };
                let ((wp, wr), (np, nr)) = (stats(&wm["data"][i]), stats(&nm["data"][i]));
                close(wp, np, 0.0, 3e-3, &format!("{id} {} {name} peak", nm["id"]));
                close(wr, nr, 0.0, 3e-4, &format!("{id} {} {name} rms", nm["id"]));
            }
        }
    }
}

/// A path text is read as `sim-cli --path` and the Python module read it: robot moves as CSV are a path as well, and
/// give the figures of the same moves written as lines.
#[test]
fn a_path_of_robot_moves_is_read_like_a_path_file() {
    let entry = sim_machines::MACHINES[1];
    let request = |path: &str| figures(&format!("{}\nen path\n\n---\n{path}", entry.id));
    assert_eq!(request("movel,0.5\nmovel,0.2\n"), request("line,0.5\nline,0.2\n"));
}

/// Of the machines `with` something the one with the shortest cycle: for the tests that run it many times.
fn quickest(with: impl Fn(&sim_core::Config) -> bool) -> &'static sim_core::MachineEntry {
    let time = |m: &'static sim_core::MachineEntry| {
        let cfg = m.config();
        with(&cfg).then(|| sim_components::simple::planned(m, &cfg)).flatten()
    };
    let timed = sim_machines::MACHINES.iter().filter_map(|m| Some((*m, time(m)?)));
    timed.min_by(|a, b| a.1.total_cmp(&b.1)).expect("such a machine").0
}

/// The error bands of the page are those of `sim-cli verdicts --bands`, row for row; without `[bounds]` it says so.
#[test]
fn the_error_bands_are_the_command_lines() {
    use sim_components::analysis::{bounds, verdict_bands};
    // Two bounds are enough to compare: of moved masses, which every torque follows.
    let masses = |cfg: &sim_core::Config| -> Vec<_> {
        bounds(cfg).unwrap().into_iter().filter(|b| b.0.starts_with("mass.")).take(2).collect()
    };
    let entry = quickest(|cfg| !masses(cfg).is_empty());
    let kept = masses(&entry.config());
    let with = |bounds: &[(String, f64, f64)]| {
        let mut table: toml::Table = entry.default_config.parse().unwrap();
        table.remove("bounds");
        let lines: Vec<String> =
            bounds.iter().map(|(path, low, high)| format!("{path} = [{low:?}, {high:?}]")).collect();
        format!("{table}\n[bounds]\n{}", lines.join("\n"))
    };
    let cfg = sim_components::load_config(entry, &with(&kept)).unwrap();
    let answer = json(&handle(12, &format!("{}\nen\n{}", entry.id, with(&kept))).unwrap());
    let native = verdict_bands(entry, &cfg, &kept).unwrap();
    let rows = answer["rows"].as_array().unwrap();
    assert_eq!(rows.len(), native.len());
    for (row, band) in rows.iter().zip(&native) {
        assert_eq!(row["check"], band.verdict.check);
        assert_eq!((row["low"].as_f64(), row["high"].as_f64()), (Some(band.low), Some(band.high)));
        assert_eq!(row["ok"], band.ok);
    }
    assert!(rows.iter().any(|r| r["low"] != r["high"]), "no value moved a check");
    let none = handle(12, &format!("{}\nen\n{}", entry.id, with(&[]))).unwrap_err();
    assert!(none.contains("[bounds]"), "{none}");
}

/// The motor search ranks as `sim-cli search`, and the lines of a row put its parts into the config, which then gives the
/// row's result.
#[test]
fn the_motor_search_is_the_command_lines_and_its_parts_can_be_used() {
    use sim_components::catalog::{Options, Parts, motor_articles_for, search};
    let entry = quickest(|cfg| Parts::of(cfg).is_ok_and(|p| p.supply == "400v"));
    let cfg = entry.config();
    let supply = Parts::of(&cfg).unwrap().supply;
    // All articles that begin as the first does but for its last characters: a handful.
    let first = motor_articles_for(supply)[0];
    let series = &first[..first.len() - 5];
    let request = format!("{}\nen series={series}\n", entry.id);
    let answer = json(&handle(13, &request).unwrap());
    let native = search(entry, &cfg, &[supply], &|a| a.starts_with(series), &Options::default()).unwrap();
    let rows = answer["rows"].as_array().unwrap();
    assert_eq!(rows.len(), native.len());
    for (row, c) in rows.iter().zip(&native) {
        assert_eq!((row["motor"].as_str(), row["ok"].as_bool()), (Some(c.article), Some(c.passes())));
    }
    let row = rows.iter().find(|r| !r["share"].is_null()).expect("one that ran");
    let set: Vec<&str> = row["set"].as_array().unwrap().iter().filter_map(|l| l.as_str()).collect();
    let used = json(&handle(9, &format!("{}\nen\n\n---\n{}", entry.id, set.join("\n"))).unwrap());
    let again = json(&handle(2, &format!("{}\nen\n{}", entry.id, used["config"].as_str().unwrap())).unwrap());
    let passes = again["verdicts"].as_array().unwrap().iter().all(|v| v["ok"] == true);
    assert_eq!(row["ok"], passes, "{row}");
    assert!(handle(13, &format!("{}\nen series=no-such\n", entry.id)).unwrap_err().contains("no-such"));
    assert!(handle(13, &format!("{}\nen supply=12v\n", entry.id)).unwrap_err().contains("12v"));
}

/// The report is a whole PDF: its head and end as the format has them, and base64 worked out by hand (RFC 4648: "f", "fo",
/// "foo" are "Zg==", "Zm8=", "Zm9v").
#[test]
fn the_report_is_a_pdf_in_base64() {
    use sim_components::report::base64;
    assert_eq!([b"f".as_slice(), b"fo", b"foo"].map(base64), ["Zg==", "Zm8=", "Zm9v"]);
    let answer = json(&handle(14, &format!("{}\nde\n", quickest(|_| true).id)).unwrap());
    let pdf = answer["pdf"].as_str().unwrap();
    // "%PDF-1" is six bytes: whole groups of three.
    assert!(pdf.starts_with(&base64(b"%PDF-1")), "{}", &pdf[..20]);
    assert!(pdf.len() > 10_000);
}

/// The numerical study in the sizing check: row for row `numerics::study`, of the cycle and of a path, with how long its own
/// run was told before; without it the answer says that nothing was checked.
#[test]
fn the_numerical_study_is_the_command_lines() {
    let entry = quickest(|_| true);
    let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    assert!(json(&handle(2, &format!("{}\nen\n", entry.id)).unwrap())["numerics"].is_null());
    let start = cfg.f64s("start.pose").unwrap();
    let to: Vec<String> = start.iter().map(|x| format!("{:?}", x + 0.05)).collect();
    let path = format!("line,{}", to.join(","));
    let on_path = sim_components::sim::with_path(&cfg, "", &path, false).unwrap();
    for (options, cfg) in [("", &cfg), (" path", &on_path)] {
        sim_wasm::told_early();
        let answer = json(&handle(2, &format!("{}\nen numerics{options}\n\n---\n{path}", entry.id)).unwrap());
        let native = sim_components::numerics::study(entry, cfg).unwrap();
        let rows = answer["numerics"].as_array().unwrap();
        assert_eq!(rows.len(), native.figures.len() + native.checks.len());
        let figures = native.figures.iter().map(|f| (f.id, f.value, f.numerical));
        let checks = native.checks.iter().map(|(v, n)| (v.check, v.value, *n));
        for (row, (id, value, n)) in rows.iter().zip(figures.chain(checks)) {
            assert_eq!(row["id"], id);
            assert!(!row["label"].as_str().unwrap().starts_with("figure-"), "{row}");
            let finite = |x: f64| Some(x).filter(|x| x.is_finite());
            assert_eq!((row["value"].as_f64(), row["error"].as_f64()), (finite(value), finite(n.error)), "{id}");
            assert_eq!((row["order"].as_f64(), row["undecided"].as_bool()), (n.order, Some(n.undecided)), "{id}");
        }
        for v in answer["verdicts"].as_array().unwrap() {
            let of = native.checks.iter().find(|(c, _)| v["check"] == c.check).unwrap();
            assert!(v["undecided"] == false || of.1.undecided, "{v}");
        }
        let told: Vec<_> = sim_wasm::told_early().iter().map(|t| json(t)).collect();
        assert!(told.last().unwrap()["run_s"].is_number(), "{told:?}");
    }
}

/// The simple mode hears of the first pass before the answer: the same words for it, never green, with a cycle time near
/// the final one.
#[test]
fn the_first_pass_is_told_before_the_answer() {
    let entry = quickest(|_| true);
    sim_wasm::told_early();
    let answer = json(&handle(2, &format!("{}\nen\n", entry.id)).unwrap());
    let told = sim_wasm::told_early();
    let [rough] = &told[..] else { panic!("{told:?}") };
    let rough = &json(rough)["rough"];
    assert_ne!(rough["light"], "green");
    let time = |of: &serde_json::Value| -> f64 {
        let shown = of["figures"]["shown"][0][1].as_str().unwrap();
        shown.split_whitespace().next().unwrap().parse().unwrap()
    };
    let (first, last) = (time(rough), time(&answer["simple"]));
    assert!((first - last).abs() <= 0.02 * last + 0.01, "{first} {last}");
}

/// "Make it work" tells the first setting that works before it has looked for a better one: a config that passes, and what
/// was changed.
#[test]
fn the_first_setting_that_works_is_told_before_the_answer() {
    let entry = one_motor_with_faults();
    let mut config = String::new();
    for kind in ["weight", "time"] {
        let ask = |change: &str| {
            json(&handle(15, &format!("{}\nen\n{config}\n---\n{change}", entry.id)).unwrap())["config"].clone()
        };
        let dials = sim_components::simple::Offer::of(entry).dials(entry, &entry.config());
        let d = dials.iter().find(|d| d.kind == kind).unwrap();
        config =
            ask(&format!("dial {} {}", d.slider, if kind == "time" { d.min } else { d.max })).as_str().unwrap().into();
    }
    sim_wasm::told_early();
    let last = json(&handle(16, &format!("{}\nen\n{config}", entry.id)).unwrap());
    let told = sim_wasm::told_early();
    let [first] = &told[..] else { panic!("{told:?}") };
    let first = json(first);
    assert!(!first["lines"].as_array().unwrap().is_empty());
    assert_ne!(first["config"], config.as_str());
    assert_ne!(first["config"], last["config"]);
    for found in [&first, &last] {
        let request = format!("{}\nen\n{}", entry.id, found["config"].as_str().unwrap());
        assert_ne!(json(&handle(2, &request).unwrap())["simple"]["light"], "red", "{}", found["lines"]);
    }
}

/// A machine of one motor with a fault to try in the simple mode: the quickest to judge many times.
fn one_motor_with_faults() -> &'static sim_core::MachineEntry {
    sim_machines::MACHINES
        .iter()
        .filter(|m| (m.build)(&m.config()).is_ok_and(|built| built.motors().len() == 1))
        .find(|m| !sim_components::simple::Offer::of(m).faults.is_empty())
        .expect("a machine with a fault to try")
}

/// The simple mode: a slider moved writes its value, a fault goes in and comes out again, the light follows, and "Make it
/// work" gives a config that passes. A slider is kept within its range.
#[test]
fn the_simple_mode_sets_breaks_judges_and_repairs() {
    let entry = one_motor_with_faults();
    let ask =
        |config: &str, change: &str| json(&handle(15, &format!("{}\nen\n{config}\n---\n{change}", entry.id)).unwrap());
    let started = ask("", "start");
    let config = started["config"].as_str().unwrap();
    let dial = |view: &serde_json::Value, i: usize| view["dials"][i].clone();
    for i in 0..started["dials"].as_array().unwrap().len() {
        let d = dial(&started, i);
        let max = d["max"].as_f64().unwrap();
        let moved = ask(config, &format!("dial {} {}", d["slider"], 10.0 * max));
        let now = dial(&moved, i)["value"].as_f64().unwrap();
        assert!((now - max).abs() < 1e-6 * max, "{d}: {now}");
        assert!(!d["label"].as_str().unwrap().starts_with("simple-"), "{d}");
    }
    let light = |config: &str| {
        json(&handle(2, &format!("{}\nen\n{config}", entry.id)).unwrap())["simple"]["light"]
            .as_str()
            .unwrap()
            .to_string()
    };
    assert_ne!(light(config), "red", "the machine as this mode starts it does its task");
    let broken = ask(config, "fault 0 on");
    assert_eq!(broken["faults"][0]["on"], true);
    let broken = broken["config"].as_str().unwrap();
    assert_ne!(light(broken), "green");
    let whole = ask(broken, "fault 0 off");
    assert_eq!(whole["faults"][0]["on"], false);
    let fixed = json(&handle(16, &format!("{}\nen\n{broken}", entry.id)).unwrap());
    let repaired = fixed["config"].as_str().unwrap();
    assert_ne!(light(repaired), "red");
    assert!(!fixed["lines"].as_array().unwrap().is_empty());
    for bad in ["dial 99 1", "dial 0 much", "fault 99 on", "nonsense"] {
        assert!(handle(15, &format!("{}\nen\n\n---\n{bad}", entry.id)).unwrap_err().contains(bad), "{bad}");
    }
}

/// Every text the page asks the app for by key is there in both languages, and every key it uses is one the module hands
/// out: a missing one would stand on the page as its key.
#[test]
fn every_text_the_page_uses_is_there() {
    let page = include_str!("../web/index.html");
    let app = page.split("const APP_TEXTS = [").nth(1).unwrap().split(']').next().unwrap();
    let app: Vec<&str> = app.split('"').skip(1).step_by(2).collect();
    let mut used: Vec<&str> = ["data-t=\"", "data-tp=\"", "data-ta=\"", "data-th=\"", "data-tl=\"", "tr(\""]
        .iter()
        .flat_map(|before| page.split(before).skip(1).filter_map(|rest| rest.split_once('"')))
        .filter(|(_, rest)| !rest.trim_start().starts_with('+')) // a key put together: "simple-use-" + use
        .map(|(key, _)| key)
        .collect();
    used.extend(&app);
    for lang in ["en", "de"] {
        let texts = json(
            &handle(
                7,
                &format!(
                    "{lang}\n{}\nquantity-torque\nquantity-torque-command\nquantity-speed\nquantity-speed-command",
                    app.join("\n")
                ),
            )
            .unwrap(),
        );
        for key in &used {
            let text = texts[key].as_str().unwrap_or_else(|| panic!("{key}: not handed out"));
            assert_ne!(text, *key, "{lang}: no text");
        }
    }
}
