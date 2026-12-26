//! A CAD file made into a machine (`sim_machines::cad_machine`).

use sim_components::rigid::{V3, dot};
use sim_components::step::{self, Model, Surface};
use sim_machines::cad_machine::{Joint, Part, Plan, Weight, hit, joint_of};

fn model(name: &str) -> Model {
    let path = format!("{}/../sim-components/tests/step/{name}.step", env!("CARGO_MANIFEST_DIR"));
    step::read(&std::fs::read(path).unwrap(), 1e-4).unwrap()
}

/// Every solid of the assembly on one link that turns about a level axis (the file's y) through the origin: held level, its
/// motor bears the weight, the sum of density x volume x g, at the lever of the common centre, to 1e-3 (the torque of
/// the shaft times the gearbox's ratio; no efficiency at rest).
#[test]
fn a_link_from_cad_weighs_what_its_volume_does() {
    let model = model("assembly");
    let density = 2700.0;
    let parts = model.solids.iter().enumerate().map(|(k, s)| Part {
        solid: k,
        name: s.name.clone(),
        link: 1,
        weight: Weight::Density(density),
    });
    let plan = Plan {
        up: 2,
        joints: vec![Joint {
            name: "arm".into(),
            slides: false,
            origin: [0.0; 3],
            axis: [0.0, 1.0, 0.0],
            limits: [-1.0, 1.0],
        }],
        parts: parts.collect(),
        tool: None,
    };
    assert_eq!(Plan::parse(&plan.to_text()).unwrap(), plan);
    let built = plan.build(&model, "from-cad").unwrap();
    let mass: f64 = model.solids.iter().map(|s| density * s.volume).sum();
    let x: f64 = model.solids.iter().map(|s| density * s.volume * s.com[0]).sum::<f64>() / mass;
    let mut torque = [0.0];
    built.chain.inverse_dynamics(&[0.0], &[0.0], &[0.0], 9.81, None, &mut torque);
    // About +y a weight at +x pulls with + m g x; the joint holds it with the opposite.
    assert!((torque[0] + mass * 9.81 * x).abs() < 1e-3 * mass * 9.81 * x.abs(), "{torque:?} {mass} {x}");
    // The file is a machine that runs, and its scene has a frame for the link's mesh.
    let dir = std::env::temp_dir().join(format!("ks-cad-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("from-cad.toml");
    std::fs::write(&path, &built.machine).unwrap();
    let entry = sim_machines::load_file(&path).unwrap();
    let cfg = entry.config();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    (0..1000).for_each(|_| sim.step());
    let scene = sim_components::cad::drawn(entry, &cfg, None).unwrap();
    assert_eq!(scene.frames.iter().map(|f| f.id.as_str()).collect::<Vec<_>>(), ["link-0", "link-1"]);
    assert_eq!(built.meshes[0].0, "link-1.glb");
    assert!(built.meshes[0].1.starts_with(b"glTF"));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The block of 80 x 50 x 20 mm about the origin, its corner hole of 8 mm at (30, -15): a ray straight down beside it meets
/// the top plane 0.99 m on, one that leans 4 mm in 1 m passes the rim 0.04 mm inside and meets the bore's wall at half
/// height. A click on a face gives a joint about its axis, beside the face.
#[test]
fn a_click_on_a_bore_gives_its_axis() {
    let model = model("block");
    let face = |from: V3, along: V3| {
        let (s, f, far) = hit(&model, from, along, |_| true).unwrap();
        (joint_of(&model.solids[s].faces[f], "a").unwrap(), far)
    };
    let (top, far) = face([0.0, -0.02, 1.0], [0.0, 0.0, -1.0]);
    assert!(top.slides && (far - 0.99).abs() < 1e-6 && top.axis[2] > 0.999, "{top:?} {far}");
    let (bore, far) = face([0.03, -0.015, 1.0], [0.004, 0.0, -1.0]);
    assert!(!bore.slides && (far - 1.0).abs() < 0.03, "{bore:?} {far}");
    for (is, at) in bore.origin.iter().zip([0.03, -0.015, 0.0]) {
        assert!((is - at).abs() < 1e-6, "{bore:?}");
    }
    assert!(hit(&model, [0.02, 0.0, 1.0], [0.0, 0.0, -1.0], |_| false).is_none());
    for face in model.solids.iter().flat_map(|s| &s.faces) {
        let joint = joint_of(face, "j");
        match face.surface {
            Surface::Cylinder { origin, axis, radius } => {
                let joint = joint.unwrap();
                let on: V3 = std::array::from_fn(|i| joint.origin[i] - origin[i]);
                let off: V3 = std::array::from_fn(|i| on[i] - dot(on, axis) * axis[i]);
                assert!(!joint.slides && dot(off, off).sqrt() < 1e-12, "{joint:?}");
                // A point of the face is the radius off that axis.
                let p = face.positions[0].map(f64::from);
                let to: V3 = std::array::from_fn(|i| p[i] - joint.origin[i]);
                let across: V3 = std::array::from_fn(|i| to[i] - dot(to, axis) * axis[i]);
                assert!((dot(across, across).sqrt() - radius).abs() < 1e-6);
            }
            Surface::Plane { normal, .. } => assert!(joint.unwrap().slides && dot(normal, normal) > 0.999),
            _ => {}
        }
    }
}

/// What does not fit is refused by name: another file's solid, a joint that carries nothing, a misspelt key.
#[test]
fn a_plan_that_does_not_fit_is_refused() {
    let model = model("block");
    let joint = Joint { name: "a".into(), slides: true, origin: [0.0; 3], axis: [0.0, 0.0, 1.0], limits: [0.0, 0.2] };
    let part = Part { solid: 0, name: model.solids[0].name.clone(), link: 1, weight: Weight::Mass(1.0) };
    let plan = Plan { up: 1, joints: vec![joint], parts: vec![part], tool: None };
    plan.build(&model, "ok").unwrap();
    let mut other = plan.clone();
    other.parts[0].name = "something else".into();
    assert!(format!("{:?}", other.build(&model, "x").unwrap_err()).contains("something else"));
    let mut empty = plan.clone();
    empty.parts[0].link = 0;
    assert!(format!("{:?}", empty.build(&model, "x").unwrap_err()).contains("joint a"));
    assert!(Plan::parse(&plan.to_text().replace("min_m", "min_mm")).is_err());
}

/// Where the view puts a link's solids is where the machine's chain has them: the tool's point moved with its link is the
/// chain's tip, with a turn, a slide and another turn, and the file's y up.
#[test]
fn the_view_moves_the_links_as_the_machine_does() {
    use sim_components::rigid::{add, mul};
    let model = model("assembly");
    let joint =
        |name: &str, slides, origin, axis| Joint { name: name.into(), slides, origin, axis, limits: [-1.0, 1.0] };
    let part = |k: usize, link| Part { solid: k, name: model.solids[k].name.clone(), link, weight: Weight::Mass(1.0) };
    let tool = [0.4, -0.1, 0.2];
    let plan = Plan {
        up: 1,
        joints: vec![
            joint("a", false, [0.1, 0.0, 0.05], [0.0, 1.0, 0.0]),
            joint("b", true, [0.2, 0.0, 0.0], [0.0, 0.6, 0.8]),
            joint("c", false, [0.3, 0.1, 0.0], [2.0, 0.0, 0.0]),
        ],
        parts: (1..=3).map(|k| part(k, k)).collect(),
        tool: Some(tool),
    };
    let at = [0.7, 0.05, -0.4];
    let (rot, pos) = plan.places(&at)[3];
    let (_, tip) = plan.chain(&model).unwrap().tip(&at);
    for (seen, is) in add(mul(&rot, tool), pos).iter().zip(tip) {
        assert!((seen - is).abs() < 1e-12, "{seen} {is}");
    }
}

/// Positive principal moments are insufficient. For a finite distribution
/// Ixx + Iyy - Izz = 2 ∫ z² dm cannot be negative. [1,1,3] violates this
/// even though the inertia tensor is positive definite.
#[test]
fn cad_rejects_nonphysical_inertias_and_nonfinite_mass() {
    let mut solid = model("block").solids.remove(0);
    assert!(solid.closed);
    let load = |s: &step::Solid, m| sim_machines::cad_machine::inertial(s, Weight::Mass(m));
    assert!(load(&solid, f64::INFINITY).is_err());
    solid.inertia = [[1., 0., 0.], [0., 1., 0.], [0., 0., 3.]];
    assert!(load(&solid, 2.).is_err());
    // The same impossible tensor turned by 45 degrees about y.
    solid.inertia = [[2., 0., 1.], [0., 1., 0.], [1., 0., 2.]];
    assert!(load(&solid, 2.).is_err());
}
