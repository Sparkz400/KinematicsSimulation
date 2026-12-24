//! Reads the bodies of a binary glTF file for the 3D view: triangles, normals, colours, and where the file's nodes put
//! them. A config may name a file that someone else made, so this does not leave it to Bevy's reader, which follows the
//! file's names to other files and copies whatever is named as often as it is named. Here nothing outside the file's own
//! block of data is read, and the work is counted before it is done.

use super::Body;
use crate::*;
use gltf::accessor::{DataType, Dimensions};
use gltf::{Accessor, Document, Node, Primitive, json};
use sim_app::facets;
use std::collections::BTreeMap;

/// The longest text, in bytes: some ten thousand bodies. Taken apart it takes up to eighty times that.
const MOST_TEXT: usize = 10_000_000;
/// The most corners of triangles, counted for each place a body is drawn at: four million triangles, 300 MB as they are
/// kept and twice that while normals are worked out.
const MOST_CORNERS: usize = 12_000_000;
/// The most nodes gone through; one that lies below several others counts below each.
const MOST_NODES: usize = 100_000;
/// How deep nodes may lie in one another.
const DEEPEST: usize = 64;

/// What of a file is not drawn.
#[derive(Debug, Default, PartialEq)]
pub struct Missing {
    pub shapes: usize,
    pub pictures: bool,
}

pub(super) fn read(bytes: &[u8]) -> Result<(Vec<Body>, Missing), Message> {
    let wrong = |e: gltf::Error| ("ui-mesh-unreadable", e.to_string());
    let too_much = |what: String| ("ui-mesh-too-much", what);
    let glb = gltf::binary::Glb::from_slice(bytes).map_err(wrong)?;
    if glb.json.len() > MOST_TEXT {
        return Err(too_much(format!("{} B > {MOST_TEXT} B", glb.json.len())));
    }
    let root = json::deserialize::from_slice(&glb.json).map_err(|e| wrong(gltf::Error::Deserialize(e)))?;
    let file = Document::from_json(root).map_err(wrong)?;
    // Those that change how a surface looks, and lamps, can be left out; any other changes what the numbers mean.
    let looks = ["KHR_materials_", "KHR_texture_transform", "KHR_lights_punctual"];
    if let Some(other) = file.extensions_required().find(|e| !looks.iter().any(|l| e.starts_with(l))) {
        return Err(("ui-mesh-unreadable", other.to_string()));
    }
    if file.buffers().any(|b| matches!(b.source(), gltf::buffer::Source::Uri(_))) {
        return Err(("ui-mesh-outside", String::new()));
    }
    let bin = glb.bin.as_deref().unwrap_or(&[]);

    let mut places = vec![Vec::new(); file.meshes().len()];
    let mut nodes = 0;
    for node in file.default_scene().or(file.scenes().next()).iter().flat_map(|scene| scene.nodes()) {
        if !walk(&node, Mat4::IDENTITY, 0, &mut nodes, &mut places) {
            return Err(too_much(format!("{MOST_NODES} / {DEEPEST}")));
        }
    }
    // Lines and points, which some exports have beside a body's faces, are no loss.
    let drawn = || {
        let used = file.meshes().zip(&places).filter(|(_, places)| !places.is_empty());
        used.flat_map(|(mesh, places)| mesh.primitives().map(move |p| (p, places)))
    };
    // The corners as they are written, and once the points they are taken from.
    let work = |p: &Primitive, places: usize| {
        let points = p.get(&gltf::Semantic::Positions).map_or(0, |a| a.count());
        points.saturating_add(p.indices().map_or(points, |a| a.count()).saturating_mul(places))
    };
    let all = drawn().fold(0usize, |all, (p, places)| all.saturating_add(work(&p, places.len())));
    if all > MOST_CORNERS {
        return Err(too_much(format!("{} > {}", all / 3, MOST_CORNERS / 3)));
    }

    let mut missing = Missing { shapes: 0, pictures: file.images().len() > 0 };
    let mut parts: BTreeMap<Option<usize>, (Option<StandardMaterial>, Vec<Vec3>, Vec<Vec3>)> = BTreeMap::new();
    for (primitive, places) in drawn() {
        use gltf::mesh::Mode;
        match primitive.mode() {
            Mode::Triangles => {}
            Mode::TriangleStrip | Mode::TriangleFan => {
                missing.shapes += 1;
                continue;
            }
            _ => continue,
        }
        let Some((points, normals)) = triangles(&primitive, bin) else {
            missing.shapes += 1;
            continue;
        };
        let material = primitive.material();
        let into = parts.entry(material.index()).or_insert_with(|| (look(&material), vec![], vec![]));
        for place in places {
            let moved = points.iter().map(|p| place.transform_point3(*p));
            if !moved.clone().all(|p| p.is_finite()) {
                missing.shapes += 1;
                continue;
            }
            let first = into.1.len();
            into.1.extend(moved);
            // A surface's normal goes with its edges, not with the points; a mirrored body is turned inside out.
            let m = Mat3::from_mat4(*place);
            let side = m.determinant().signum();
            let m = Mat3::from_cols(m.y_axis.cross(m.z_axis), m.z_axis.cross(m.x_axis), m.x_axis.cross(m.y_axis));
            into.2.extend(normals.iter().map(|n| (m * *n * side).normalize_or_zero()));
            if side < 0.0 {
                into.1[first..].as_chunks_mut::<3>().0.iter_mut().for_each(|t| t.swap(1, 2));
                into.2[first..].as_chunks_mut::<3>().0.iter_mut().for_each(|t| t.swap(1, 2));
            }
        }
    }
    let bodies = parts.into_values().filter(|(_, points, _)| !points.is_empty());
    Ok((bodies.map(|(look, points, normals)| Body::of(points, normals, look)).collect(), missing))
}

/// Notes where the meshes of a node and of all below it lie. False when there are too many, too deep or without end.
fn walk(node: &Node, above: Mat4, deep: usize, nodes: &mut usize, places: &mut [Vec<Mat4>]) -> bool {
    *nodes += 1;
    if *nodes > MOST_NODES || deep > DEEPEST {
        return false;
    }
    let place = above * Mat4::from_cols_array_2d(&node.transform().matrix());
    if let Some(mesh) = node.mesh() {
        places[mesh.index()].push(place);
    }
    node.children().all(|child| walk(&child, place, deep + 1, nodes, places))
}

/// The corners of a primitive's triangles one after the other, and their normals: the file's, or worked out where it has
/// none that can be used. None where its numbers are of a kind that is not read, or not where the file says.
fn triangles(of: &Primitive, bin: &[u8]) -> Option<(Vec<Vec3>, Vec<Vec3>)> {
    let vectors = |a: &Accessor| -> Option<Vec<Vec3>> {
        let number = |at: &[u8], i: usize| f32::from_le_bytes(at[4 * i..][..4].try_into().unwrap());
        let all = elements(a, bin).filter(|_| a.data_type() == DataType::F32 && a.dimensions() == Dimensions::Vec3)?;
        Some(all.map(|at| Vec3::from_array(std::array::from_fn(|i| number(at, i)))).collect())
    };
    let points = vectors(&of.get(&gltf::Semantic::Positions)?)?;
    let list: Vec<usize> = match of.indices() {
        None => (0..points.len()).collect(),
        Some(a)
            if a.dimensions() == Dimensions::Scalar
                && matches!(a.data_type(), DataType::U8 | DataType::U16 | DataType::U32) =>
        {
            elements(&a, bin)?.map(|at| at.iter().rev().fold(0, |all, byte| all << 8 | usize::from(*byte))).collect()
        }
        Some(_) => return None,
    };
    if list.iter().any(|i| *i >= points.len()) {
        return None;
    }
    let list = list.as_chunks::<3>().0;
    // Counted before they are read: those of another length may be many, and be named by each of many primitives.
    let own = of.get(&gltf::Semantic::Normals).filter(|a| a.count() == points.len()).and_then(|a| vectors(&a));
    let own = own.filter(|n| list.iter().flatten().all(|i| n[*i].is_finite() && n[*i].length_squared() > 1e-6));
    let corners: Vec<[Vec3; 3]> = list.iter().map(|t| t.map(|i| points[i])).collect();
    let normals = match own {
        Some(n) => list.iter().flatten().map(|i| n[*i]).collect(),
        None => facets::normals(&corners, facets::CREASE).into_iter().flatten().collect(),
    };
    Some((corners.into_iter().flatten().collect(), normals))
}

/// The bytes of each element, once all of them are known to lie in the file's block and none in another.
fn elements<'a>(of: &Accessor, bin: &'a [u8]) -> Option<impl Iterator<Item = &'a [u8]>> {
    let view = of.view().filter(|v| v.buffer().index() == 0 && of.sparse().is_none())?;
    let (size, count) = (of.size(), of.count());
    let step = view.stride().unwrap_or(size);
    let held = bin.get(view.offset()..view.offset().checked_add(view.length())?)?.get(of.offset()..)?;
    let end = count.checked_sub(1)?.checked_mul(step)?.checked_add(size)?;
    (step >= size && end <= held.len()).then(|| (0..count).map(move |i| &held[i * step..][..size]))
}

/// A material's colour and shine; none for the one a file has where it says nothing.
fn look(of: &gltf::Material) -> Option<StandardMaterial> {
    of.index()?;
    let surface = of.pbr_metallic_roughness();
    let [r, g, b, a] = surface.base_color_factor();
    let clear = of.alpha_mode() == gltf::material::AlphaMode::Blend;
    // With a picture of them the two numbers mean nothing by themselves.
    let (metallic, rough) = match surface.metallic_roughness_texture() {
        Some(_) => (0.0, 0.5),
        None => (surface.metallic_factor(), surface.roughness_factor()),
    };
    Some(StandardMaterial {
        base_color: Color::linear_rgba(r, g, b, if clear { a } else { 1.0 }),
        alpha_mode: if clear { AlphaMode::Blend } else { AlphaMode::Opaque },
        metallic,
        perceptual_roughness: rough,
        ..default()
    })
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A .glb of this text (without the braces and the version) and data.
    pub fn glb(text: &str, bin: &[u8]) -> Vec<u8> {
        let mut text = format!(r#"{{"asset":{{"version":"2.0"}},{text}}}"#).into_bytes();
        text.resize(text.len().next_multiple_of(4), b' ');
        let mut bin = bin.to_vec();
        bin.resize(bin.len().next_multiple_of(4), 0);
        let mut out = b"glTF\x02\0\0\0".to_vec();
        out.extend((28 + text.len() as u32 + bin.len() as u32).to_le_bytes());
        for (kind, piece) in [(b"JSON", text), (b"BIN\0", bin)] {
            out.extend((piece.len() as u32).to_le_bytes());
            out.extend(kind);
            out.extend(piece);
        }
        out
    }

    /// One triangle with the corners 0, x and y, its three indices after it; `rest` says who draws it.
    pub fn triangle(more: &str, rest: &str) -> Vec<u8> {
        let bin: Vec<u8> = [0f32, 0., 0., 1., 0., 0., 0., 1., 0.].iter().flat_map(|v| v.to_le_bytes()).collect();
        let bin = [bin, vec![0, 1, 2, 0]].concat();
        let text = format!(
            r#""buffers":[{{"byteLength":40}}],
            "bufferViews":[{{"buffer":0,"byteLength":36}},{{"buffer":0,"byteOffset":36,"byteLength":3}}],
            "accessors":[{{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[1,1,0]}},
            {{"bufferView":1,"componentType":5121,"count":3,"type":"SCALAR"}}{more}],{rest}"#
        );
        glb(&text, &bin)
    }

    pub const ONE: &str = r#"{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}"#;
    pub const DRAWN: &str = r#""scenes":[{"nodes":[0]}],"nodes":[{"mesh":0}]"#;

    fn said(bytes: &[u8]) -> Option<&'static str> {
        read(bytes).err().map(|why| why.0)
    }

    fn times(n: usize, what: &str) -> String {
        format!("[{}]", vec![what; n].join(","))
    }

    fn corners(body: &Body, of: bevy::mesh::MeshVertexAttribute) -> Vec<Vec3> {
        body.mesh.attribute(of).unwrap().as_float3().unwrap().iter().map(|p| Vec3::from(*p)).collect()
    }

    /// One mesh at two nodes: moved, turned a quarter about z and doubled by the node above; and mirrored in x. By hand.
    #[test]
    fn nodes_place_turn_scale_and_mirror_a_body() {
        let half = std::f32::consts::FRAC_1_SQRT_2;
        let bytes = triangle(
            "",
            &format!(
                r#""materials":[{{"pbrMetallicRoughness":{{"baseColorFactor":[0.5,0.25,0,1],"metallicFactor":0.3,"roughnessFactor":0.7}}}}],
                "meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":1,"material":0}}]}}],"scenes":[{{"nodes":[0,2]}}],
                "nodes":[{{"scale":[2,2,2],"translation":[10,0,0],"children":[1]}},
                {{"mesh":0,"rotation":[0,0,{half},{half}],"translation":[0,1,0]}},{{"mesh":0,"scale":[-1,1,1]}}]"#
            ),
        );
        let (bodies, missing) = read(&bytes).unwrap();
        assert_eq!((bodies.len(), missing), (1, Missing::default()));
        let at = corners(&bodies[0], Mesh::ATTRIBUTE_POSITION);
        let hand = [[10., 2., 0.], [10., 4., 0.], [8., 2., 0.], [0., 0., 0.], [0., 1., 0.], [-1., 0., 0.]];
        assert!(at.len() == 6 && at.iter().zip(hand).all(|(p, h)| p.abs_diff_eq(h.into(), 1e-5)), "{at:?}");
        // Seen from the side that its corners go round to the left on, also where it is mirrored.
        let normals = corners(&bodies[0], Mesh::ATTRIBUTE_NORMAL);
        for (t, n) in at.chunks(3).zip(normals.chunks(3)) {
            let face = (t[1] - t[0]).cross(t[2] - t[0]).normalize();
            assert!(n.iter().all(|n| n.abs_diff_eq(face, 1e-5)), "{n:?} for {face}");
        }
        let look = bodies[0].look.as_ref().unwrap();
        assert_eq!(look.base_color, Color::linear_rgba(0.5, 0.25, 0.0, 1.0));
        assert_eq!((look.metallic, look.perceptual_roughness), (0.3, 0.7));
    }

    /// The .glb the app and the command line write of a machine's bodies comes back with its colours and places.
    #[test]
    fn our_own_export_is_read_back() {
        let shell = |x: f64, color| sim_components::cad::Shell {
            name: "body".into(),
            color,
            at: [x, 0.0, 0.0],
            axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            points: vec![[0.0; 3], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]],
            normals: vec![[0.0, 0.0, 1.0]; 3],
            corners: vec![0, 1, 2],
        };
        let bytes = sim_components::cad::glb("all", "", &[shell(0.0, [1.0, 0.0, 0.0]), shell(2.0, [0.0, 0.0, 1.0])]);
        let (bodies, missing) = read(&bytes).unwrap();
        assert_eq!((bodies.len(), missing), (2, Missing::default()));
        for (body, (x, red)) in bodies.iter().zip([(0.0, 1.0), (2.0, 0.0)]) {
            assert!(corners(body, Mesh::ATTRIBUTE_POSITION)[0].abs_diff_eq(Vec3::X * x, 1e-6));
            assert_eq!(body.look.as_ref().unwrap().base_color.to_linear().red, red);
        }
    }

    #[test]
    fn nothing_outside_the_files_own_block_is_read() {
        let drawn = |buffers: &str, view: &str| {
            glb(
                &format!(
                    r#""buffers":{buffers},"bufferViews":[{view}],"accessors":[{{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[1,1,0]}}],
                "meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}}}}]}}],{DRAWN}"#
                ),
                &[0; 36],
            )
        };
        let view = r#"{"buffer":0,"byteLength":36}"#;
        for uri in [
            r#""other.bin""#,
            r#""//sim.invalid/x.bin""#,
            r#""data:application/octet-stream;base64,AAAA""#,
            r#""data:a,b;base64,AAAA""#,
        ] {
            assert_eq!(
                said(&drawn(&format!(r#"[{{"byteLength":36,"uri":{uri}}}]"#), view)),
                Some("ui-mesh-outside"),
                "{uri}"
            );
        }
        // No name is no name: the block, once.
        assert_eq!(said(&drawn(r#"[{"byteLength":36,"uri":null}]"#, view)), None);
        // Beyond the block, or in a second one that is not there: not drawn, and said.
        for (buffers, view) in [
            (r#"[{"byteLength":4000}]"#, r#"{"buffer":0,"byteOffset":3000,"byteLength":36}"#),
            (r#"[{"byteLength":4000}]"#, r#"{"buffer":0,"byteOffset":4,"byteLength":36}"#),
            (r#"[{"byteLength":36}]"#, r#"{"buffer":0,"byteLength":20}"#),
            (r#"[{"byteLength":36},{"byteLength":36}]"#, r#"{"buffer":1,"byteLength":36}"#),
            (r#"[{"byteLength":36}]"#, r#"{"buffer":0,"byteOffset":18446744073709551615,"byteLength":36}"#),
        ] {
            let (bodies, missing) = read(&drawn(buffers, view)).unwrap();
            assert_eq!((bodies.len(), missing.shapes), (0, 1), "{view}");
        }
        // Pictures are not looked at, wherever they are said to be.
        let images = r#","images":[{"uri":"//sim.invalid/x.png"},{"uri":"data:image/png;base64,AAAA","bufferView":0,"mimeType":"image/png"}]"#;
        let (bodies, missing) = read(&triangle("", &format!(r#""meshes":[{ONE}],{DRAWN}{images}"#))).unwrap();
        assert_eq!((bodies.len(), missing), (1, Missing { shapes: 0, pictures: true }));
        for bytes in [&b""[..], b"glTF", b"glTF\x02\0\0\0\x01\0\0\0", b"{}", &glb("", &[])] {
            let read = std::panic::catch_unwind(|| said(bytes));
            assert!(read.is_err() || read.unwrap() == Some("ui-mesh-unreadable"));
        }
        let needs = |what: &str| {
            triangle(
                "",
                &format!(r#""extensionsUsed":["{what}"],"extensionsRequired":["{what}"],"meshes":[{ONE}],{DRAWN}"#),
            )
        };
        assert_eq!(said(&needs("KHR_draco_mesh_compression")), Some("ui-mesh-unreadable"));
    }

    /// Numbers of another kind than they are used as, and normals that are none.
    #[test]
    fn numbers_that_do_not_fit_are_left_out_or_worked_out() {
        let of = |attributes: &str, indices: usize| {
            let kinds = r#",{"bufferView":0,"componentType":5126,"count":9,"type":"SCALAR"},
                {"bufferView":1,"componentType":5121,"count":1,"type":"VEC3","min":[0,0,0],"max":[1,1,1]},{"bufferView":0,"componentType":5126,"count":2,"type":"VEC3"},
                {"bufferView":0,"byteOffset":12,"componentType":5125,"count":3,"type":"SCALAR"}"#;
            let mesh = format!(
                r#""meshes":[{{"primitives":[{{"attributes":{{{attributes}}},"indices":{indices}}}]}}],{DRAWN}"#
            );
            read(&triangle(kinds, &mesh)).unwrap()
        };
        // Too few normals, ones of another kind, ones of no length: all worked out.
        for normals in [
            r#""POSITION":0,"NORMAL":2"#,
            r#""POSITION":0,"NORMAL":3"#,
            r#""POSITION":0,"NORMAL":4"#,
            r#""POSITION":0,"NORMAL":0"#,
        ] {
            let (bodies, missing) = of(normals, 1);
            assert_eq!((bodies.len(), missing.shapes), (1, 0), "{normals}");
            assert_eq!(corners(&bodies[0], Mesh::ATTRIBUTE_NORMAL), [Vec3::Z; 3], "{normals}");
        }
        // Points that are no points, and indices of numbers that are none or name no point.
        for (points, indices) in [(3, 1), (0, 0), (0, 5)] {
            let (bodies, missing) = of(&format!(r#""POSITION":{points}"#), indices);
            assert_eq!((bodies.len(), missing.shapes), (0, 1), "{points} {indices}");
        }
    }

    /// Small files, each piece of which is in order, that ask for far more together. Beside each one that asks a little.
    #[test]
    fn a_small_file_that_asks_for_much_is_refused() {
        let nodes_of = |n: usize| (0..n).map(|i| i.to_string()).collect::<Vec<_>>().join(",");
        let primitive = r#"{"attributes":{"POSITION":0},"indices":1}"#;
        let shared = |primitives, nodes| {
            let (primitives, all) = (times(primitives, primitive), times(nodes, r#"{"mesh":0}"#));
            format!(
                r#""meshes":[{{"primitives":{primitives}}}],"scenes":[{{"nodes":[{}]}}],"nodes":{all}"#,
                nodes_of(nodes)
            )
        };
        // Nodes that each hold the next one `n` times.
        let below = |n: usize, deep: usize, last: &str| {
            let child = |i: usize| format!(r#"{{"children":{}}}"#, times(n, &i.to_string()));
            let nodes: Vec<String> = (1..deep).map(child).chain([last.to_string()]).collect();
            format!(r#""meshes":[{ONE}],"scenes":[{{"nodes":[0]}}],"nodes":[{}]"#, nodes.join(","))
        };
        for (what, few, many) in [
            ("one body in many places", shared(10, 10), shared(3000, 3000)),
            ("nodes shared", below(1, 8, r#"{"mesh":0}"#), below(2, 40, r#"{"mesh":0}"#)),
            ("too deep", below(1, 60, r#"{"mesh":0}"#), below(1, 100, r#"{"mesh":0}"#)),
            ("without end", below(1, 2, "{}"), below(1, 2, r#"{"children":[0]}"#)),
        ] {
            assert_eq!(
                [said(&triangle("", &few)), said(&triangle("", &many))],
                [None, Some("ui-mesh-too-much")],
                "{what}"
            );
            assert!(many.len() < 200_000, "{what}: {}", many.len());
        }
        // A count beyond all sense is told before anything is made ready for it; and one just not refused by its count
        // is not where the file says.
        let huge = |count: u64| {
            let more = format!(r#",{{"bufferView":1,"componentType":5121,"count":{count},"type":"SCALAR"}}"#);
            triangle(
                &more,
                &format!(r#""meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":2}}]}}],{DRAWN}"#),
            )
        };
        assert_eq!(said(&huge(4_000_000_000)), Some("ui-mesh-too-much"));
        assert_eq!(read(&huge(11_000_000)).unwrap().1.shapes, 1);
        assert_eq!(said(&glb(&format!(r#""extras":"{}""#, " ".repeat(MOST_TEXT)), &[])), Some("ui-mesh-too-much"));
    }

    /// Many small bodies that each name the same long list of normals, which fits none of them: read, it would be 24 000
    /// times 3 MB.
    #[test]
    fn a_long_list_that_does_not_fit_is_not_read_for_each_body() {
        let bin = [[0f32, 0., 0., 1., 0., 0., 0., 1., 0.].map(f32::to_le_bytes).concat(), vec![0; 3_000_000]].concat();
        let bodies = times(24_000, r#"{"attributes":{"POSITION":0,"NORMAL":1}}"#);
        let text = format!(
            r#""buffers":[{{"byteLength":3000036}}],"bufferViews":[{{"buffer":0,"byteLength":3000036}}],
            "accessors":[{{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[1,1,0]}},
            {{"bufferView":0,"componentType":5126,"count":250000,"type":"VEC3"}}],"meshes":[{{"primitives":{bodies}}}],{DRAWN}"#
        );
        let start = std::time::Instant::now();
        let (bodies, missing) = read(&glb(&text, &bin)).unwrap();
        assert_eq!((bodies[0].mesh.count_vertices(), missing.shapes), (72_000, 0));
        assert!(start.elapsed().as_secs() < 5, "{:?}", start.elapsed());
    }
}
