//! The machine as it is drawn, for a CAD program: STEP (AP214, an assembly with a product per part) and GLB. The bodies are
//! the boxes, cylinders and straight pieces of the scene, by name and in place: what the machine takes up, for the room it
//! is to stand in, and no drawing to make it from. The file says so.

use serde_json::json;
use sim_core::draw::{V3, cross, dot, ears};
use sim_core::scene::{Part, Shape};
use std::fmt::Write as _;

/// Said in the file: a reader of the file alone has to know.
pub const NOTE: &str = "Envelope bodies of a simulation model for space planning; not a manufacturing drawing";

#[derive(Debug, Clone, PartialEq)]
pub enum Form {
    /// Edges along the body's own axes.
    Box(V3),
    /// Along the body's own z.
    Cylinder { radius: f64, length: f64 },
    /// A closed outline in the body's own x and y, counter-clockwise, drawn out along its z.
    Prism { outline: Vec<[f64; 2]>, length: f64 },
}

/// One body: its middle in the scene (m, z up), and its own axes there.
#[derive(Debug, Clone, PartialEq)]
pub struct Body {
    pub name: String,
    pub form: Form,
    pub at: V3,
    pub axes: [V3; 3],
    pub color: [f32; 3],
}

/// The scene's parts as bodies, each with its id and, where several share one, a number. What has no volume is left out.
pub fn bodies(parts: &[Part]) -> Vec<Body> {
    let mut out: Vec<Body> = Vec::new();
    for (k, part) in parts.iter().enumerate() {
        let [x, y, z] = part.axes();
        let back = |v: V3| v.map(|c| -c);
        let (form, at, axes) = match &part.shape {
            Shape::Box { size } => (Form::Box(*size), part.pos, [x, y, z]),
            Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => {
                (Form::Cylinder { radius: *radius, length: *length }, part.pos, [x, back(z), y])
            }
            Shape::Prism { outline, length } => {
                (Form::Prism { outline: outline.clone(), length: *length }, part.pos, [x, z, back(y)])
            }
            Shape::Segment { to, width } => {
                let (axes, length) = part.strip(*to);
                let middle = std::array::from_fn(|i| 0.5 * (part.pos[i] + to[i]));
                if length < 1e-9 {
                    continue;
                }
                if part.is_round() {
                    let round = Form::Cylinder { radius: width / 2.0, length };
                    (round, middle, [axes[1], axes[2], axes[0]])
                } else {
                    (Form::Box([length, *width, part.thickness(*width)]), middle, axes)
                }
            }
        };
        let empty = match &form {
            Form::Box(size) => size.iter().any(|s| *s < 1e-9),
            Form::Cylinder { radius, length } => *radius < 1e-9 || *length < 1e-9,
            Form::Prism { outline, length } => outline.len() < 3 || *length < 1e-9,
        };
        if empty || !at.iter().chain(axes.iter().flatten()).all(|v| v.is_finite()) {
            continue;
        }
        let same = |p: &&Part| p.id == part.id;
        let name = match parts.iter().filter(same).count() {
            1 => part.id.to_string(),
            _ => format!("{} {}", part.id, parts[..=k].iter().filter(same).count()),
        };
        out.push(Body { name, form, at, axes, color: part.color });
    }
    out
}

/// A text of a STEP file: a quote doubled, what is not ASCII as `\X2\` with its UTF-16 units.
fn text(value: &str) -> String {
    let mut out = String::from("'");
    for c in value.chars() {
        match c {
            '\'' => out.push_str("''"),
            '\\' => out.push_str("\\\\"),
            ' '..='~' => out.push(c),
            c if c.is_control() => out.push(' '),
            c => {
                out.push_str("\\X2\\");
                c.encode_utf16(&mut [0; 2]).iter().for_each(|unit| _ = write!(out, "{unit:04X}"));
                out.push_str("\\X0\\");
            }
        }
    }
    out + "'"
}

/// The entities of a STEP file, numbered as they are added.
struct Step(String, usize);

impl Step {
    fn add(&mut self, entity: &str) -> usize {
        self.1 += 1;
        _ = writeln!(self.0, "#{}={entity};", self.1);
        self.1
    }

    fn triple(kind: &str, v: V3) -> String {
        // No "-0." and always a point: a STEP real has one.
        let one = |x: f64| {
            let shown = format!("{:.9}", if x.abs() < 5e-10 { 0.0 } else { x });
            let shown = shown.trim_end_matches('0');
            shown.to_string()
        };
        format!("{kind}('',({},{},{}))", one(v[0]), one(v[1]), one(v[2]))
    }

    fn point(&mut self, mm: V3) -> usize {
        self.add(&Self::triple("CARTESIAN_POINT", mm))
    }

    fn place(&mut self, mm: V3, z: V3, x: V3) -> usize {
        let at = self.point(mm);
        let (z, x) = (self.add(&Self::triple("DIRECTION", z)), self.add(&Self::triple("DIRECTION", x)));
        self.add(&format!("AXIS2_PLACEMENT_3D('',#{at},#{z},#{x})"))
    }

    fn vertex(&mut self, mm: V3) -> usize {
        let at = self.point(mm);
        self.add(&format!("VERTEX_POINT('',#{at})"))
    }

    /// The straight edge from one vertex to another.
    fn edge(&mut self, (a, from): (usize, V3), (b, to): (usize, V3)) -> usize {
        let along: V3 = std::array::from_fn(|i| to[i] - from[i]);
        let length = dot(along, along).sqrt();
        let start = self.point(from);
        let direction = self.add(&Self::triple("DIRECTION", along.map(|v| v / length)));
        let vector = self.add(&format!("VECTOR('',#{direction},1.)"));
        let line = self.add(&format!("LINE('',#{start},#{vector})"));
        self.add(&format!("EDGE_CURVE('',#{a},#{b},#{line},.T.)"))
    }

    /// A face on `surface`, bounded by edges, each with whether it runs its own way.
    fn face(&mut self, surface: usize, edges: &[(usize, bool)]) -> usize {
        let mut oriented = Vec::new();
        for (edge, same) in edges {
            let way = if *same { ".T." } else { ".F." };
            oriented.push(format!("#{}", self.add(&format!("ORIENTED_EDGE('',*,*,#{edge},{way})"))));
        }
        let ring = self.add(&format!("EDGE_LOOP('',({}))", oriented.join(",")));
        let bound = self.add(&format!("FACE_OUTER_BOUND('',#{ring},.T.)"));
        self.add(&format!("ADVANCED_FACE('',(#{bound}),#{surface},.T.)"))
    }

    fn plane(&mut self, mm: V3, normal: V3, x: V3) -> usize {
        let place = self.place(mm, normal, x);
        self.add(&format!("PLANE('',#{place})"))
    }

    /// The body about its own origin, mm.
    fn solid(&mut self, form: &Form, name: &str) -> usize {
        let faces: Vec<usize> = match form {
            Form::Box(size) => {
                let half = size.map(|s| s * 500.0);
                let corner =
                    |i: usize| -> V3 { std::array::from_fn(|k| if i >> k & 1 == 1 { half[k] } else { -half[k] }) };
                let corners: Vec<(usize, V3)> = (0..8).map(|i| (self.vertex(corner(i)), corner(i))).collect();
                // The twelve edges, each from the corner with the smaller number.
                let mut edges = Vec::new();
                for a in 0..8usize {
                    for k in (0..3).filter(|k| a >> k & 1 == 0) {
                        edges.push(((a, a | 1 << k), self.edge(corners[a], corners[a | 1 << k])));
                    }
                }
                let mut faces = Vec::new();
                for k in 0..3 {
                    for high in [false, true] {
                        // Round the face counter-clockwise seen from outside.
                        let (u, v) = if high { ((k + 1) % 3, (k + 2) % 3) } else { ((k + 2) % 3, (k + 1) % 3) };
                        let base = if high { 1 << k } else { 0 };
                        let ring = [base, base | 1 << u, base | 1 << u | 1 << v, base | 1 << v];
                        let sides: Vec<(usize, bool)> = (0..4)
                            .map(|i| {
                                let (a, b) = (ring[i], ring[(i + 1) % 4]);
                                let found = edges.iter().find(|(ends, _)| *ends == (a.min(b), a.max(b)));
                                (found.expect("an edge of the box").1, a < b)
                            })
                            .collect();
                        let unit = |k: usize, s: f64| -> V3 { std::array::from_fn(|i| if i == k { s } else { 0.0 }) };
                        let surface = self.plane(corner(base), unit(k, if high { 1.0 } else { -1.0 }), unit(u, 1.0));
                        faces.push(self.face(surface, &sides));
                    }
                }
                faces
            }
            Form::Cylinder { radius, length } => {
                let (r, half) = (radius * 1e3, length * 500.0);
                let (low, high) = ([r, 0.0, -half], [r, 0.0, half]);
                let (a, b) = (self.vertex(low), self.vertex(high));
                let mut circle = |z: f64, v: usize| {
                    let place = self.place([0.0, 0.0, z], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                    let circle = self.add(&format!("CIRCLE('',#{place},{r:.9})"));
                    self.add(&format!("EDGE_CURVE('',#{v},#{v},#{circle},.T.)"))
                };
                let (bottom, top) = (circle(-half, a), circle(half, b));
                let seam = self.edge((a, low), (b, high));
                let place = self.place([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                let side = self.add(&format!("CYLINDRICAL_SURFACE('',#{place},{r:.9})"));
                let side = self.face(side, &[(bottom, true), (seam, true), (top, false), (seam, false)]);
                let under = self.plane([0.0, 0.0, -half], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
                let over = self.plane([0.0, 0.0, half], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                vec![side, self.face(under, &[(bottom, false)]), self.face(over, &[(top, true)])]
            }
            Form::Prism { outline, length } => {
                let (n, half) = (outline.len(), length * 500.0);
                let at = |i: usize, z: f64| -> V3 { [outline[i % n][0] * 1e3, outline[i % n][1] * 1e3, z] };
                let mut ring = |z: f64| -> (Vec<(usize, V3)>, Vec<usize>) {
                    let corners: Vec<(usize, V3)> = (0..n).map(|i| (self.vertex(at(i, z)), at(i, z))).collect();
                    let edges = (0..n).map(|i| self.edge(corners[i], corners[(i + 1) % n])).collect();
                    (corners, edges)
                };
                let ((low, bottom), (high, top)) = (ring(-half), ring(half));
                let posts: Vec<usize> = (0..n).map(|i| self.edge(low[i], high[i])).collect();
                let mut faces: Vec<usize> = (0..n)
                    .map(|i| {
                        let (a, b, j) = (low[i].1, low[(i + 1) % n].1, (i + 1) % n);
                        let along = sim_core::draw::unit(sim_core::draw::sub(b, a));
                        let surface = self.plane(a, cross(along, [0.0, 0.0, 1.0]), along);
                        self.face(surface, &[(bottom[i], true), (posts[j], true), (top[i], false), (posts[i], false)])
                    })
                    .collect();
                let under = self.plane([0.0, 0.0, -half], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
                let over = self.plane([0.0, 0.0, half], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                faces.push(self.face(under, &bottom.iter().rev().map(|e| (*e, false)).collect::<Vec<_>>()));
                faces.push(self.face(over, &top.iter().map(|e| (*e, true)).collect::<Vec<_>>()));
                faces
            }
        };
        let faces: Vec<String> = faces.iter().map(|f| format!("#{f}")).collect();
        let shell = self.add(&format!("CLOSED_SHELL('',({}))", faces.join(",")));
        self.add(&format!("MANIFOLD_SOLID_BREP({},#{shell})", text(name)))
    }

    /// A product with its definition and the shape that stands for it: (definition, shape).
    fn product(&mut self, name: &str, kind: &str, items: &str, [context, about, design]: [usize; 3]) -> (usize, usize) {
        let named = text(name);
        let product = self.add(&format!("PRODUCT({named},{named},{},(#{about}))", text(NOTE)));
        self.add(&format!("PRODUCT_RELATED_PRODUCT_CATEGORY('part','',(#{product}))"));
        let formation = self.add(&format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
        let definition = self.add(&format!("PRODUCT_DEFINITION('design','',#{formation},#{design})"));
        let shape = self.add(&format!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));
        let representation = self.add(&format!("{kind}({named},({items}),#{context})"));
        self.add(&format!("SHAPE_DEFINITION_REPRESENTATION(#{shape},#{representation})"));
        (definition, representation)
    }
}

/// The bodies as a STEP file (ISO 10303-21, AP214), in mm, z up: the assembly `name` with one part per body.
pub fn step(name: &str, bodies: &[Body]) -> String {
    let mut s = Step(String::new(), 0);
    let app = s.add("APPLICATION_CONTEXT('automotive design')");
    s.add(&format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})"));
    let about = s.add(&format!("PRODUCT_CONTEXT('',#{app},'mechanical')"));
    let design = s.add(&format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"));
    let mm = s.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
    let rad = s.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
    let sr = s.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
    let off =
        s.add(&format!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04),#{mm},'distance_accuracy_value','')"));
    let context = s.add(&format!(
        "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{off}))\
         GLOBAL_UNIT_ASSIGNED_CONTEXT((#{mm},#{rad},#{sr}))REPRESENTATION_CONTEXT('',''))"
    ));
    let contexts = [context, about, design];
    let origin = |s: &mut Step| s.place([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let base = origin(&mut s);
    let places: Vec<usize> = bodies.iter().map(|b| s.place(b.at.map(|v| v * 1e3), b.axes[2], b.axes[0])).collect();
    let items: String = std::iter::once(base).chain(places.iter().copied()).map(|i| format!("#{i},")).collect();
    let (whole, whole_shape) = s.product(name, "SHAPE_REPRESENTATION", items.trim_end_matches(','), contexts);
    let mut styled = Vec::new();
    for (k, (body, place)) in bodies.iter().zip(places).enumerate() {
        let own = origin(&mut s);
        let solid = s.solid(&body.form, &body.name);
        let items = format!("#{own},#{solid}");
        let (part, shape) = s.product(&body.name, "ADVANCED_BREP_SHAPE_REPRESENTATION", &items, contexts);
        let used = text(&body.name);
        let use_of = s.add(&format!("NEXT_ASSEMBLY_USAGE_OCCURRENCE('{}',{used},'',#{whole},#{part},$)", k + 1));
        let placed = s.add(&format!("PRODUCT_DEFINITION_SHAPE('','',#{use_of})"));
        let moved = s.add(&format!("ITEM_DEFINED_TRANSFORMATION('','',#{own},#{place})"));
        let related = s.add(&format!(
            "(REPRESENTATION_RELATIONSHIP('','',#{shape},#{whole_shape})\
             REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{moved})SHAPE_REPRESENTATION_RELATIONSHIP())"
        ));
        s.add(&format!("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{related},#{placed})"));
        let [r, g, b] = body.color.map(|c| c.clamp(0.0, 1.0));
        let colour = s.add(&format!("COLOUR_RGB('',{r:.4},{g:.4},{b:.4})"));
        let fill = s.add(&format!("FILL_AREA_STYLE_COLOUR('',#{colour})"));
        let fill = s.add(&format!("FILL_AREA_STYLE('',(#{fill}))"));
        let area = s.add(&format!("SURFACE_STYLE_FILL_AREA(#{fill})"));
        let side = s.add(&format!("SURFACE_SIDE_STYLE('',(#{area}))"));
        let usage = s.add(&format!("SURFACE_STYLE_USAGE(.BOTH.,#{side})"));
        let style = s.add(&format!("PRESENTATION_STYLE_ASSIGNMENT((#{usage}))"));
        styled.push(format!("#{}", s.add(&format!("STYLED_ITEM('',(#{style}),#{solid})"))));
    }
    if !styled.is_empty() {
        s.add(&format!(
            "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({}),#{context})",
            styled.join(",")
        ));
    }
    let version = env!("CARGO_PKG_VERSION");
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(({}),'2;1');\n\
         FILE_NAME({},'{}T00:00:00',(''),(''),'kinematics-sim {version}','kinematics-sim {version}','');\n\
         FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
        text(NOTE),
        text(name),
        crate::report::today(),
        s.0
    )
}

/// How many flat faces a cylinder's side has in a GLB.
const SIDES: usize = 32;

/// A body's triangles about its own origin, m: points, normals and the corners of the triangles, seen from outside
/// counter-clockwise.
pub(crate) fn mesh(form: &Form) -> (Vec<V3>, Vec<V3>, Vec<u32>) {
    let (mut points, mut normals, mut corners) = (Vec::new(), Vec::new(), Vec::new());
    match form {
        Form::Box(size) => {
            for k in 0..3 {
                for sign in [-1.0, 1.0] {
                    let (u, v) = if sign > 0.0 { ((k + 1) % 3, (k + 2) % 3) } else { ((k + 2) % 3, (k + 1) % 3) };
                    let first = points.len() as u32;
                    for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                        let mut p = [0.0; 3];
                        (p[k], p[u], p[v]) = (sign * size[k] / 2.0, a * size[u] / 2.0, b * size[v] / 2.0);
                        points.push(p);
                        normals.push(std::array::from_fn(|i| if i == k { sign } else { 0.0 }));
                    }
                    corners.extend([0, 1, 2, 0, 2, 3].map(|i| first + i));
                }
            }
        }
        Form::Cylinder { radius, length } => {
            let round = |i: usize| (i as f64 * std::f64::consts::TAU / SIDES as f64).sin_cos();
            for i in 0..=SIDES {
                let (sin, cos) = round(i);
                for z in [-0.5, 0.5] {
                    points.push([radius * cos, radius * sin, z * length]);
                    normals.push([cos, sin, 0.0]);
                }
            }
            for i in 0..SIDES as u32 {
                corners.extend([0, 2, 3, 0, 3, 1].map(|k| 2 * i + k));
            }
            for z in [-1.0, 1.0] {
                let first = points.len() as u32;
                for i in 0..SIDES {
                    let (sin, cos) = round(i);
                    points.push([radius * cos, z * radius * sin, z * length / 2.0]);
                    normals.push([0.0, 0.0, z]);
                }
                corners.extend((1..SIDES as u32 - 1).flat_map(|i| [first, first + i, first + i + 1]));
            }
        }
        Form::Prism { outline, length } => {
            let (n, half) = (outline.len(), length / 2.0);
            for i in 0..n {
                let (a, b) = (outline[i], outline[(i + 1) % n]);
                let long = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-12);
                let out = [(b[1] - a[1]) / long, (a[0] - b[0]) / long, 0.0];
                let first = points.len() as u32;
                points.extend([[a[0], a[1], -half], [b[0], b[1], -half], [b[0], b[1], half], [a[0], a[1], half]]);
                normals.extend([out; 4]);
                corners.extend([0, 1, 2, 0, 2, 3].map(|k| first + k));
            }
            for z in [-1.0, 1.0] {
                let first = points.len() as u32;
                points.extend(outline.iter().map(|p| [p[0], p[1], z * half]));
                normals.extend(outline.iter().map(|_| [0.0, 0.0, z]));
                for [a, b, c] in ears(outline) {
                    let (b, c) = if z > 0.0 { (b, c) } else { (c, b) };
                    corners.extend([a, b, c].map(|i| first + i as u32));
                }
            }
        }
    }
    (points, normals, corners)
}

/// Triangles of one colour, for `glb`: points and normals in the body's own axes, three corners a triangle.
pub struct Shell {
    pub name: String,
    pub color: [f32; 3],
    pub at: V3,
    pub axes: [V3; 3],
    pub points: Vec<V3>,
    pub normals: Vec<V3>,
    pub corners: Vec<u32>,
}

/// The bodies as a binary glTF 2.0 file (`glb`), saying that they are envelopes.
fn bodies_glb(name: &str, bodies: &[Body]) -> Vec<u8> {
    let shell = |b: &Body| {
        let (points, normals, corners) = mesh(&b.form);
        Shell { name: b.name.clone(), color: b.color, at: b.at, axes: b.axes, points, normals, corners }
    };
    glb(name, NOTE, &bodies.iter().map(shell).collect::<Vec<Shell>>())
}

/// Shells as a binary glTF 2.0 file: a node per shell under one called `name`, in m; y up, as glTF has it.
pub fn glb(name: &str, note: &str, bodies: &[Shell]) -> Vec<u8> {
    let mut bin: Vec<u8> = Vec::new();
    let (mut views, mut accessors, mut meshes, mut materials, mut nodes) = (vec![], vec![], vec![], vec![], vec![]);
    for (k, body) in bodies.iter().enumerate() {
        let Shell { points, normals, corners, .. } = body;
        for (list, target) in [(points, true), (normals, false)] {
            views.push(json!({"buffer": 0, "byteOffset": bin.len(), "byteLength": list.len() * 12, "target": 34962}));
            list.iter().flatten().for_each(|v| bin.extend((*v as f32).to_le_bytes()));
            let mut accessor =
                json!({"bufferView": views.len() - 1, "componentType": 5126, "count": list.len(), "type": "VEC3"});
            if target {
                let end = |f: fn(f32, f32) -> f32, start: f32| -> [f32; 3] {
                    std::array::from_fn(|i| list.iter().map(|p| p[i] as f32).fold(start, f))
                };
                accessor["min"] = json!(end(f32::min, f32::INFINITY));
                accessor["max"] = json!(end(f32::max, f32::NEG_INFINITY));
            }
            accessors.push(accessor);
        }
        views.push(json!({"buffer": 0, "byteOffset": bin.len(), "byteLength": corners.len() * 4, "target": 34963}));
        corners.iter().for_each(|c| bin.extend(c.to_le_bytes()));
        accessors.push(
            json!({"bufferView": views.len() - 1, "componentType": 5125, "count": corners.len(), "type": "SCALAR"}),
        );
        meshes.push(json!({"name": body.name, "primitives": [{
            "attributes": {"POSITION": 3 * k, "NORMAL": 3 * k + 1}, "indices": 3 * k + 2, "material": k,
        }]}));
        // glTF's colours are linear, the scene's as a screen has them.
        let linear = |c: f32| if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) };
        let [r, g, b] = body.color.map(|c| linear(c.clamp(0.0, 1.0)));
        materials.push(json!({"pbrMetallicRoughness": {
            "baseColorFactor": [r, g, b, 1.0], "metallicFactor": 0.1, "roughnessFactor": 0.7,
        }}));
        let [x, y, z] = body.axes;
        let columns: Vec<f64> =
            [(x, 0.0), (y, 0.0), (z, 0.0), (body.at, 1.0)].iter().flat_map(|(v, w)| [v[0], v[1], v[2], *w]).collect();
        nodes.push(json!({"name": body.name, "mesh": k, "matrix": columns}));
    }
    // z up to y up: a quarter turn back about x.
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let children: Vec<usize> = (0..nodes.len()).collect();
    let mut root = json!({"name": name, "rotation": [-half, 0.0, 0.0, half], "extras": {"note": note}});
    if !children.is_empty() {
        root["children"] = json!(children);
    }
    nodes.push(root);
    let mut file = json!({
        "asset": {"version": "2.0", "generator": format!("kinematics-sim {}", env!("CARGO_PKG_VERSION"))},
        "scene": 0, "scenes": [{"nodes": [nodes.len() - 1]}], "nodes": nodes,
    });
    if !bodies.is_empty() {
        for (key, list) in
            [("bufferViews", views), ("accessors", accessors), ("meshes", meshes), ("materials", materials)]
        {
            file[key] = json!(list);
        }
        file["buffers"] = json!([{"byteLength": bin.len()}]);
    }
    let mut text = file.to_string().into_bytes();
    text.resize(text.len().next_multiple_of(4), b' ');
    let mut out = b"glTF\x02\0\0\0".to_vec();
    let total = 12 + 8 + text.len() + if bin.is_empty() { 0 } else { 8 + bin.len() };
    out.extend((total as u32).to_le_bytes());
    out.extend((text.len() as u32).to_le_bytes());
    out.extend(b"JSON");
    out.extend(text);
    if !bin.is_empty() {
        out.extend((bin.len() as u32).to_le_bytes());
        out.extend(b"BIN\0");
        out.extend(bin);
    }
    out
}

/// The scene's bodies as the file `path` is to hold them: GLB, STEP or 3MF by its ending, else `None`.
pub fn file(path: &str, name: &str, scene: &sim_core::Scene) -> Option<Vec<u8>> {
    let (path, found) = (path.to_lowercase(), bodies(&scene.parts));
    if path.ends_with(".glb") {
        Some(bodies_glb(name, &found))
    } else if path.ends_with(".step") || path.ends_with(".stp") {
        Some(step(name, &found).into_bytes())
    } else if path.ends_with(".3mf") {
        Some(crate::export::threemf::write(name, &found))
    } else {
        None
    }
}

/// The machine of `entry` drawn at the tool pose `pose`, by default at the start of the config.
pub fn drawn(
    entry: &'static sim_core::MachineEntry,
    cfg: &sim_core::Config,
    pose: Option<&[f64]>,
) -> Result<sim_core::Scene, sim_core::ConfigError> {
    let mut cfg = cfg.clone();
    if let Some(pose) = pose {
        crate::set_config_text(entry, &mut cfg, &format!("start.pose = {pose:?}"))?;
    }
    let mut scene = sim_core::Scene::default();
    crate::Sim::new(entry, &cfg)?.scene(&mut scene);
    Ok(scene)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: V3, b: V3) {
        assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-12), "{a:?} {b:?}");
    }

    fn part(id: &'static str, shape: Shape) -> Part {
        Part::new(id, shape, [1.0, 2.0, 3.0], [0.5, 0.5, 0.5])
    }

    /// Every body's axes are right-handed; a box turned a quarter turn has its x along z; one laid flat its z along y.
    #[test]
    fn bodies_stand_as_the_scene_has_them() {
        let size = [0.1, 0.2, 0.3];
        let mut flat = part("plate", Shape::Box { size });
        flat.lay_flat();
        let rope = Shape::Segment { to: [1.0, 2.0, 1.0], width: 0.01 };
        let strip = Shape::Segment { to: [0.0, 2.0, 3.0], width: 0.02 };
        let nothing = Shape::Segment { to: [1.0, 2.0, 3.0], width: 0.02 };
        let parts = [
            part("arm", Shape::Box { size }).turned(std::f64::consts::FRAC_PI_2),
            flat,
            part("rope", rope),
            part("arm", Shape::Cylinder { radius: 0.1, length: 0.5 }),
            part("belt", strip),
            part("mark", nothing),
        ];
        let found = bodies(&parts);
        assert_eq!(
            found.iter().map(|b| b.name.as_str()).collect::<Vec<_>>(),
            ["arm 1", "plate", "rope", "arm 2", "belt"]
        );
        for body in &found {
            near(cross(body.axes[0], body.axes[1]), body.axes[2]);
        }
        near(found[0].axes[0], [0.0, 0.0, 1.0]);
        near(found[1].axes[2], [0.0, 1.0, 0.0]);
        near(found[1].at, [1.0, 3.0, -2.0]);
        assert_eq!(found[2].form, Form::Cylinder { radius: 0.005, length: 2.0 });
        near(found[2].at, [1.0, 2.0, 2.0]);
        near(found[2].axes[2], [0.0, 0.0, -1.0]);
        near(found[3].axes[2], [0.0, 1.0, 0.0]);
        assert_eq!(found[4].form, Form::Box([1.0, 0.02, 0.004]));
    }

    /// A mesh encloses its body's volume with its faces outward (the divergence theorem over the triangles): the box's
    /// exactly, the cylinder's that of the prism of `SIDES` sides, n/2 r^2 sin(2 pi / n) l.
    #[test]
    fn a_mesh_encloses_its_volume() {
        let volume = |form: Form| {
            let (points, normals, corners) = mesh(&form);
            corners.chunks(3).fold(0.0, |sum, t| {
                let [a, b, c] = [0, 1, 2].map(|i| points[t[i] as usize]);
                let side = |p: V3| -> V3 { std::array::from_fn(|i| p[i] - a[i]) };
                assert!(dot(cross(side(b), side(c)), normals[t[0] as usize]) > 0.0);
                sum + dot(a, cross(b, c)) / 6.0
            })
        };
        assert!((volume(Form::Box([0.1, 0.2, 0.3])) - 0.006).abs() < 1e-12);
        let n = SIDES as f64;
        let prism = n / 2.0 * 0.01 * (std::f64::consts::TAU / n).sin() * 0.5;
        assert!((volume(Form::Cylinder { radius: 0.1, length: 0.5 }) - prism).abs() < 1e-12);
        // An L of three squares of 0.1 m, 0.2 m thick: 3 * 0.01 * 0.2 = 0.006 m3.
        let l = [[0.0, 0.0], [0.2, 0.0], [0.2, 0.1], [0.1, 0.1], [0.1, 0.2], [0.0, 0.2]];
        assert!((volume(Form::Prism { outline: l.to_vec(), length: 0.2 }) - 0.006).abs() < 1e-12);
    }

    /// Every number of a STEP file that is referred to is there, each edge of a solid is used once each way, and the file
    /// says what it is not.
    #[test]
    fn a_step_file_is_whole() {
        let parts = [
            part("box 'ä'", Shape::Box { size: [0.1; 3] }),
            part("tube", Shape::Cylinder { radius: 0.1, length: 0.5 }),
        ];
        let file = step("Maschine", &bodies(&parts));
        assert!(file.contains("not a manufacturing drawing") && file.contains("'box ''\\X2\\00E4\\X0\\'''"));
        let data = file.split("DATA;").nth(1).unwrap();
        let defined: std::collections::HashSet<&str> =
            data.lines().filter_map(|l| l.strip_prefix('#')?.split_once('=')).map(|(n, _)| n).collect();
        for refers in data.split('#').skip(1) {
            let n = refers.split(|c: char| !c.is_ascii_digit()).next().unwrap();
            assert!(defined.contains(n), "#{n}");
        }
        let used = |way: &str| {
            let mut out: Vec<&str> = data
                .lines()
                .filter(|l| l.contains("ORIENTED_EDGE") && l.contains(way))
                .map(|l| l.split(',').nth(3).unwrap())
                .collect();
            out.sort();
            out
        };
        assert_eq!(used(".T.").len(), 12 + 3);
        assert_eq!(used(".T."), used(".F."));
    }
}
