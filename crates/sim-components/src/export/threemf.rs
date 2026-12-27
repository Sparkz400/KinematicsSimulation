//! The drawn bodies as a 3MF file (3MF Core Specification): millimetres, a named and coloured closed mesh per body.

use super::{num, xml};
use crate::cad::{Body, NOTE, mesh};
use std::fmt::Write;

/// A mesh with its corners shared: `mesh` gives every face its own, for the shading, but a solid's faces have to meet in
/// the same vertices. Two points nearer than 1 nm are one.
fn welded(points: &[[f64; 3]], corners: &[u32]) -> (Vec<[f64; 3]>, Vec<[usize; 3]>) {
    let mut kept: Vec<[f64; 3]> = Vec::new();
    let place: Vec<usize> = points
        .iter()
        .map(|p| {
            let same = |q: &[f64; 3]| (0..3).all(|i| (p[i] - q[i]).abs() < 1e-9);
            kept.iter().position(same).unwrap_or_else(|| {
                kept.push(*p);
                kept.len() - 1
            })
        })
        .collect();
    let triangles = corners.as_chunks::<3>().0.iter().map(|t| t.map(|i| place[i as usize]));
    // One whose corners fell together has no area; its neighbours then share the edge left.
    (kept.clone(), triangles.filter(|[a, b, c]| a != b && b != c && c != a).collect())
}

pub fn write(name: &str, bodies: &[Body]) -> Vec<u8> {
    let mut bases = String::new();
    let (mut objects, mut items) = (String::new(), String::new());
    for (k, body) in bodies.iter().enumerate() {
        let [r, g, b] = body.color.map(|c| (c.clamp(0.0, 1.0) * 255.0).round() as u8);
        let (label, id) = (xml(&body.name), k + 2);
        _ = writeln!(bases, "      <base name=\"{label}\" displaycolor=\"#{r:02X}{g:02X}{b:02X}\"/>");
        let (points, _, corners) = mesh(&body.form);
        let (points, triangles) = welded(&points, &corners);
        _ = writeln!(
            objects,
            "    <object id=\"{id}\" name=\"{label}\" type=\"model\" pid=\"1\" pindex=\"{k}\">\n      <mesh>\n        \
             <vertices>"
        );
        for p in points {
            // Into the machine's frame, in mm.
            let at: [f64; 3] =
                std::array::from_fn(|i| 1e3 * (body.at[i] + (0..3).map(|a| p[a] * body.axes[a][i]).sum::<f64>()));
            _ = writeln!(objects, "          <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>", num(at[0]), num(at[1]), num(at[2]));
        }
        objects.push_str("        </vertices>\n        <triangles>\n");
        for [a, b, c] in triangles {
            _ = writeln!(objects, "          <triangle v1=\"{a}\" v2=\"{b}\" v3=\"{c}\"/>");
        }
        objects.push_str("        </triangles>\n      </mesh>\n    </object>\n");
        _ = writeln!(items, "    <item objectid=\"{id}\"/>");
    }
    let head = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    let model = format!(
        "{head}<model unit=\"millimeter\" xml:lang=\"en-US\" \
         xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n  <metadata name=\"Title\">{}</metadata>\n  \
         <metadata name=\"Description\">{NOTE}</metadata>\n  <metadata name=\"Application\">KinematicsSimulation</metadata>\n  \
         <resources>\n    <basematerials id=\"1\">\n{bases}    </basematerials>\n{objects}  </resources>\n  \
         <build>\n{items}  </build>\n</model>\n",
        xml(name)
    );
    let types = format!(
        "{head}<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\"><Default Extension=\"rels\" \
         ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/><Default Extension=\"model\" \
         ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/></Types>"
    );
    let rels = format!(
        "{head}<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\"><Relationship \
         Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\" \
         Target=\"/3D/3dmodel.model\"/></Relationships>"
    );
    sim_core::zip::zip(&[
        ("[Content_Types].xml".into(), types.into_bytes()),
        ("_rels/.rels".into(), rels.into_bytes()),
        ("3D/3dmodel.model".into(), model.into_bytes()),
    ])
}
