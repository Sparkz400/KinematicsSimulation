//! CAD files in STEP (ISO 10303-21; the solids of AP203, AP214 and AP242) as triangles, in metres in the frame of the
//! outermost assembly: to be looked at, to pick axes from by their faces, and to take masses from.
//!
//! `part21` reads the text, `geom` the curves and surfaces, `mesh` makes triangles of a face (`triangulate` the flat part
//! of it); here the solids are put together, placed by the assembly, and named and coloured. A file is not trusted: work,
//! depth and size are bounded, and what cannot be read is listed (`Model::skipped`) while the rest is still loaded.

mod geom;
mod mesh;
mod part21;
#[cfg(test)]
mod tests;
mod triangulate;

use crate::rigid::{M3, V3, add, cross, dot, matmul, mul, transpose};
use geom::{Frame, Reader, Shape};
use part21::{Entity, File, Value};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Model {
    pub solids: Vec<Solid>,
    /// What was left out or taken for granted and why, for the user: a translation key and what it is about (number and kind of the entity).
    pub skipped: Vec<(&'static str, String)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Solid {
    pub name: String,
    /// The names of the assemblies above it, the outermost first.
    pub path: Vec<String>,
    /// Red, green, blue as the file has them, 0 to 1.
    pub color: Option<[f32; 3]>,
    pub faces: Vec<Face>,
    /// m^3.
    pub volume: f64,
    /// Centre of mass, m.
    pub com: V3,
    /// The inertia tensor per unit of density about the centre of mass, m^5; the products are negative integrals, as in
    /// `rigid::Inertial`.
    pub inertia: M3,
    /// Every edge of the mesh is used once each way. Where it is not, the mass figures are not to be trusted.
    pub closed: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Face {
    pub surface: Surface,
    pub positions: Vec<[f32; 3]>,
    /// Out of the solid.
    pub normals: Vec<[f32; 3]>,
    /// Counter-clockwise seen from outside.
    pub triangles: Vec<[u32; 3]>,
}

/// What the face lies on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Surface {
    /// The normal points out of the solid.
    Plane {
        origin: V3,
        normal: V3,
    },
    Cylinder {
        origin: V3,
        axis: V3,
        radius: f64,
    },
    /// The radius is that at the origin; along the axis it grows with the tangent of the half angle.
    Cone {
        origin: V3,
        axis: V3,
        radius: f64,
        half_angle: f64,
    },
    Sphere {
        centre: V3,
        radius: f64,
    },
    Torus {
        centre: V3,
        axis: V3,
        major: f64,
        minor: f64,
    },
    Other,
}

/// Why a file gives nothing at all: a translation key and what it is about.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StepError {
    pub key: &'static str,
    pub detail: String,
}

/// The entity that cannot be used.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Fail(u64);

/// Placements of parts in a file: more is a mistake or malice.
const MOST_PLACED: usize = 100_000;
/// Memory for all solids together: some million triangles.
const MOST_BYTES: usize = 1 << 30;
const DEEPEST_ASSEMBLY: usize = 64;
const TOO_LARGE: &str = "step-too-large";
/// Notes on what was left out; of more only the number is told.
const MOST_SAID: usize = 1000;
/// Points of one face's outline: a sheet with ten thousand round holes has a third of them.
const MOST_OUTLINE: usize = 1_000_000;

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn unit(a: V3) -> Option<V3> {
    let size = dot(a, a).sqrt();
    (size > 1e-150 && size.is_finite()).then(|| a.map(|v| v / size))
}

/// How far the triangles are off the true surfaces when a file is opened to be looked at, m.
pub const TOLERANCE_M: f64 = 1e-4;

/// Reads a STEP file. `tolerance`: how far the triangles may be off the true surfaces, m.
pub fn read(text: &[u8], tolerance: f64) -> Result<Model, StepError> {
    let fail = |key| StepError { key, detail: String::new() };
    let file = File::new(text).ok_or(fail("step-not-a-step-file"))?;
    let mut loader = Loader::new(&file, if tolerance.is_finite() { tolerance.clamp(1e-7, 1.0) } else { 1e-4 });
    loader.load();
    if !file.burn(1) {
        loader.too_large();
    }
    let mut model = loader.model;
    if loader.unsaid > 0 {
        model.skipped.push(("step-skipped-more", loader.unsaid.to_string()));
    }
    if !file.whole {
        model.skipped.insert(0, ("step-truncated", String::new()));
    }
    if model.solids.is_empty() {
        let detail = model.skipped.iter().map(|(_, what)| what.as_str()).find(|d| !d.is_empty()).unwrap_or("").into();
        return Err(StepError { key: "step-no-solids", detail });
    }
    Ok(model)
}

/// A turn (with a scale, if the file has one) and a shift.
#[derive(Debug, Clone, Copy)]
struct Place(M3, V3);

const HERE: Place = Place([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0; 3]);

impl Place {
    /// From the frame's own coordinates to those it is given in.
    fn of(f: &Frame) -> Place {
        Place(transpose(&[f.x, f.y, f.z]), f.o)
    }
    fn back(f: &Frame) -> Place {
        let turn = [f.x, f.y, f.z];
        Place(turn, mul(&turn, f.o).map(|v| -v))
    }
    /// `inner` first.
    fn after(&self, inner: &Place) -> Place {
        Place(matmul(&self.0, &inner.0), self.at(inner.1))
    }
    fn at(&self, p: V3) -> V3 {
        add(mul(&self.0, p), self.1)
    }
    /// The volume it makes of 1; negative for a mirror.
    fn det(&self) -> f64 {
        dot(self.0[0], cross(self.0[1], self.0[2]))
    }
}

/// A solid where the file draws it, used once or several times.
struct Drawn {
    name: String,
    color: Option<[f32; 3]>,
    /// The surface, whether its normal points into the solid, and the triangles.
    faces: Vec<(Shape, bool, mesh::FaceMesh)>,
    volume: f64,
    com: V3,
    /// The integrals of x x, x y and so on about the centre of mass.
    second: M3,
    closed: bool,
    /// What it takes where it is placed.
    bytes: usize,
}

/// A part placed: the product, the placement, and the representations that are its shape from elsewhere.
struct Child {
    product: u64,
    place: Option<Place>,
}

struct Loader<'a, 'f> {
    file: &'f File<'a>,
    tolerance: f64,
    model: Model,
    /// What `skip` has said.
    said: HashSet<(&'static str, String)>,
    /// How many times more there was something to say.
    unsaid: usize,
    drawn: HashMap<u64, Option<Rc<Drawn>>>,
    /// Of each solid drawn, in which `turn` it was; those of an earlier one are not loaded again.
    done: HashMap<u64, u64>,
    turn: u64,
    /// The colours of solids, shells and faces.
    colors: HashMap<u64, [f32; 3]>,
    /// Product definition to the representations of its shape, and back.
    shapes: HashMap<u64, Vec<u64>>,
    owner: HashMap<u64, u64>,
    children: HashMap<u64, Vec<Child>>,
    /// Representations that are the same one: the assembly's and that with the solids.
    same: HashMap<u64, Vec<u64>>,
    /// Representations placed in another without a product structure.
    within: HashMap<u64, Vec<(u64, Place)>>,
    /// The products and representations on the way to where the loader is.
    way: Vec<u64>,
    placed: usize,
    bytes: usize,
}

/// The entities that stand for a body, and where their shells are.
fn is_solid(kind: &str) -> bool {
    matches!(
        kind,
        "MANIFOLD_SOLID_BREP"
            | "BREP_WITH_VOIDS"
            | "FACETED_BREP"
            | "SHELL_BASED_SURFACE_MODEL"
            | "FACE_BASED_SURFACE_MODEL"
    )
}

impl<'a, 'f> Loader<'a, 'f> {
    fn new(file: &'f File<'a>, tolerance: f64) -> Self {
        Loader {
            file,
            tolerance,
            model: Model::default(),
            said: HashSet::new(),
            unsaid: 0,
            drawn: HashMap::new(),
            done: HashMap::new(),
            turn: 0,
            colors: HashMap::new(),
            shapes: HashMap::new(),
            owner: HashMap::new(),
            children: HashMap::new(),
            same: HashMap::new(),
            within: HashMap::new(),
            way: Vec::new(),
            placed: 0,
            bytes: 0,
        }
    }

    fn skip(&mut self, key: &'static str, id: u64, of: &str) {
        let what = self.file.show(id);
        self.say(key, if of.is_empty() { what } else { format!("{of}: {what}") });
    }

    /// Once.
    fn say(&mut self, key: &'static str, what: String) {
        let entry = (key, what);
        if self.said.contains(&entry) {
            return;
        }
        if self.said.len() >= MOST_SAID && key != TOO_LARGE {
            self.unsaid += 1;
            return;
        }
        self.said.insert(entry.clone());
        self.model.skipped.push(entry);
    }

    fn too_large(&mut self) {
        self.say(TOO_LARGE, String::new());
    }

    fn load(&mut self) {
        self.read_colors();
        self.read_products();
        self.read_relations();
        let below: HashSet<u64> = self.children.values().flatten().map(|c| c.product).collect();
        let mut roots: Vec<u64> = self.shapes.keys().chain(self.children.keys()).copied().collect();
        roots.retain(|p| !below.contains(p));
        roots.sort_unstable();
        roots.dedup();
        for root in roots {
            self.product(root, HERE, &mut Vec::new());
        }
        // What no product led to: files without products, and assemblies that contain themselves.
        let mut bare: Vec<u64> = Vec::new();
        for kind in ["ADVANCED_BREP_SHAPE_REPRESENTATION", "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"]
            .into_iter()
            .chain(["FACETED_BREP_SHAPE_REPRESENTATION", "SHAPE_REPRESENTATION"])
        {
            bare.extend(self.file.of(kind));
        }
        // First those that are not placed in another.
        let mut placed: HashSet<u64> = self.within.values().flatten().map(|(rep, _)| *rep).collect();
        placed.extend(self.file.of("REPRESENTATION_MAP").iter().filter_map(|&map| self.file.get(map)?.arg(1).id()));
        for inner in [false, true] {
            for rep in bare.iter().filter(|rep| placed.contains(rep) == inner) {
                self.turn += 1;
                self.representation(*rep, HERE, &[]);
            }
        }
    }

    /// STYLED_ITEM to a colour, by whatever way the styles take to a surface's.
    fn read_colors(&mut self) {
        for kind in ["STYLED_ITEM", "OVER_RIDING_STYLED_ITEM"] {
            for &id in self.file.of(kind) {
                let Some(e) = self.file.get(id) else { continue };
                // (name, styles, item)
                let Some(args) = e.part("STYLED_ITEM").or_else(|| e.part(kind)) else { continue };
                let from = usize::from(args.first().is_some_and(|a| matches!(a, Value::Str(_))));
                let (Some(styles), Some(item)) = (args.get(from), args.get(from + 1).and_then(Value::id)) else {
                    continue;
                };
                let mut todo = Vec::new();
                styles.refs(&mut todo);
                let mut steps = 0;
                while let Some(id) = todo.pop() {
                    steps += 1;
                    let Some(e) = self.file.get(id).filter(|_| steps < 100) else { continue };
                    if e.kind() == "COLOUR_RGB" {
                        let rgb: Vec<f32> =
                            (1..4).filter_map(|i| Some(e.arg(i).num()?.clamp(0.0, 1.0) as f32)).collect();
                        if let Ok(rgb) = rgb.try_into() {
                            self.colors.insert(item, rgb);
                            break;
                        }
                    } else if let Some(args) = e.part("DRAUGHTING_PRE_DEFINED_COLOUR") {
                        let rgb = match args.first().map(Value::text).unwrap_or_default().as_str() {
                            "red" => [1.0, 0.0, 0.0],
                            "green" => [0.0, 1.0, 0.0],
                            "blue" => [0.0, 0.0, 1.0],
                            "yellow" => [1.0, 1.0, 0.0],
                            "magenta" => [1.0, 0.0, 1.0],
                            "cyan" => [0.0, 1.0, 1.0],
                            "black" => [0.0; 3],
                            _ => [1.0; 3],
                        };
                        self.colors.insert(item, rgb);
                        break;
                    } else if !matches!(e.kind(), "CURVE_STYLE" | "POINT_STYLE" | "SURFACE_STYLE_BOUNDARY") {
                        e.0.iter().flat_map(|(_, args)| args).for_each(|a| a.refs(&mut todo));
                    }
                }
            }
        }
    }

    /// Which representations are the shape of which product definition, and which product is used in which.
    fn read_products(&mut self) {
        // PRODUCT_DEFINITION_SHAPE to what it is the shape of.
        let of = |id: Option<u64>| self.file.get(id?)?.arg(2).id();
        for &id in self.file.of("SHAPE_DEFINITION_REPRESENTATION") {
            let Some(e) = self.file.get(id) else { continue };
            let (Some(product), Some(rep)) = (of(e.arg(0).id()), e.arg(1).id()) else { continue };
            if self.file.get(product).is_some_and(|p| p.kind().starts_with("PRODUCT_DEFINITION")) {
                self.shapes.entry(product).or_default().push(rep);
                self.owner.insert(rep, product);
            }
        }
        // The relation of the shapes by the use of a product in another.
        let mut relation: HashMap<u64, u64> = HashMap::new();
        for &id in self.file.of("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
            let Some(e) = self.file.get(id) else { continue };
            if let (Some(by), Some(usage)) = (e.arg(0).id(), of(e.arg(1).id())) {
                relation.insert(usage, by);
            }
        }
        for &id in self.file.of("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
            let Some(e) = self.file.get(id) else { continue };
            let (Some(parent), Some(product)) = (e.arg(3).id(), e.arg(4).id()) else { continue };
            let place = match relation.get(&id) {
                None => None,
                Some(&by) => match self.related(by, Some(product)) {
                    Some((_, _, place)) => Some(place),
                    None => {
                        self.skip("step-skipped-placement", id, "");
                        continue;
                    }
                },
            };
            self.children.entry(parent).or_default().push(Child { product, place });
        }
        for by in relation.into_values() {
            // Said by the product structure: not a second time by the shapes.
            self.within.entry(by).or_default();
        }
    }

    /// The representations related with each other but by the use of a product.
    fn read_relations(&mut self) {
        let used = std::mem::take(&mut self.within);
        for kind in ["SHAPE_REPRESENTATION_RELATIONSHIP", "REPRESENTATION_RELATIONSHIP"] {
            for &id in self.file.of(kind) {
                let Some(e) = self.file.get(id).filter(|_| !used.contains_key(&id)) else { continue };
                // Seen under its other name.
                if kind == "REPRESENTATION_RELATIONSHIP" && e.part("SHAPE_REPRESENTATION_RELATIONSHIP").is_some() {
                    continue;
                }
                if e.part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION").is_some() {
                    match self.related(id, None) {
                        Some((child, parent, place)) => self.within.entry(parent).or_default().push((child, place)),
                        None => self.skip("step-skipped-placement", id, ""),
                    }
                } else if let Some((a, b)) = ends(&e) {
                    self.same.entry(a).or_default().push(b);
                    self.same.entry(b).or_default().push(a);
                }
            }
        }
    }

    /// Of a relationship with a transformation: the representation that is placed, the one it is placed in, and how.
    /// The first of the two is the placed one, but there are files that have it the other way: where `product` is known, its
    /// shape decides.
    fn related(&self, id: u64, product: Option<u64>) -> Option<(u64, u64, Place)> {
        let e = self.file.get(id)?;
        let (first, second) = ends(&e)?;
        let by = e.part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")?.last()?.id()?;
        let own = |rep: u64| product.is_some_and(|p| self.shapes.get(&p).is_some_and(|reps| reps.contains(&rep)));
        let turned = own(second) && !own(first);
        let (child, parent) = if turned { (second, first) } else { (first, second) };
        let (inner, outer) = (self.reader(child), self.reader(parent));
        let t = self.file.get(by)?;
        if t.kind() != "ITEM_DEFINED_TRANSFORMATION" {
            return Some((child, parent, self.operator(by, &outer)?));
        }
        let (mut from, mut to) = (t.arg(2).id()?, t.arg(3).id()?);
        // Each frame is an item of the representation it stands in; else they come in the order of these.
        let has = |rep: u64, item: u64| {
            self.file.get(rep).is_some_and(|e| e.arg(1).list().is_some_and(|l| l.contains(&Value::Ref(item))))
        };
        let by_items = has(child, to) && !has(child, from) || has(parent, from) && !has(parent, to);
        let as_ordered = has(child, from) || has(parent, to);
        if by_items && !as_ordered || !as_ordered && turned {
            (from, to) = (to, from);
        }
        let (from, to) = (inner.frame(from).ok()?, outer.frame(to).ok()?);
        Some((child, parent, Place::of(&to).after(&Place::back(&from))))
    }

    /// CARTESIAN_TRANSFORMATION_OPERATOR_3D: (name, name, description, axis1, axis2, origin, scale, axis3).
    fn operator(&self, id: u64, reader: &Reader) -> Option<Place> {
        let e = self.file.get(id)?;
        let args: Vec<&Value> = e.0.iter().flat_map(|(_, args)| args).collect();
        if !e.0.iter().any(|(name, _)| name.starts_with("CARTESIAN_TRANSFORMATION_OPERATOR")) {
            return Some(Place::of(&reader.frame(id).ok()?));
        }
        let (mut origin, mut axes) = ([0.0; 3], Vec::new());
        for id in args.iter().filter_map(|a| a.id()) {
            let target = self.file.get(id)?;
            if target.kind() == "CARTESIAN_POINT" {
                origin = reader.point(id).ok()?;
            } else {
                let v: Vec<f64> = target.arg(1).list()?.iter().filter_map(Value::num).collect();
                axes.push(unit(v.try_into().ok()?)?);
            }
        }
        let scale = args.iter().find_map(|a| a.num()).unwrap_or(1.0);
        if !(1e-6..1e6).contains(&scale) {
            return None;
        }
        let x = axes.first().copied().unwrap_or([1.0, 0.0, 0.0]);
        let y = axes.get(1).copied().unwrap_or([0.0, 1.0, 0.0]);
        let z = axes.get(2).copied().unwrap_or(cross(x, y));
        let f = Frame::new(origin, z, x);
        // A left-handed one is a mirror.
        let side = if dot(f.y, y) < 0.0 { -scale } else { scale };
        Some(Place(transpose(&[f.x.map(|v| v * scale), f.y.map(|v| v * side), f.z.map(|v| v * scale)]), origin))
    }

    /// With the units of a representation; mm and rad where it says none (`solid` tells the user of the length).
    fn reader(&self, rep: u64) -> Reader<'a, 'f> {
        let [length, angle] = self.units(rep);
        Reader { file: self.file, length: length.unwrap_or(1e-3), angle: angle.unwrap_or(1.0) }
    }

    /// A representation's units of length and angle, in m and rad, where it says them.
    fn units(&self, rep: u64) -> [Option<f64>; 2] {
        let mut out = [None; 2];
        let context = self.file.get(rep).and_then(|e| self.file.get(e.0.first()?.1.last()?.id()?));
        let Some(units) = context.as_ref().and_then(|c| c.part("GLOBAL_UNIT_ASSIGNED_CONTEXT")?.last()?.list()) else {
            return out;
        };
        for unit in units.iter().filter_map(Value::id) {
            let Some(e) = self.file.get(unit) else { continue };
            let Some(size) = self.unit(&e, 0).filter(|s| (1e-9..1e6).contains(s)) else { continue };
            if e.part("LENGTH_UNIT").is_some() {
                out[0] = Some(size);
            } else if e.part("PLANE_ANGLE_UNIT").is_some() {
                out[1] = Some(size);
            }
        }
        out
    }

    /// A unit in m or rad.
    fn unit(&self, e: &Entity, depth: usize) -> Option<f64> {
        if let Some(args) = e.part("SI_UNIT") {
            let [prefix, _] = args.get(args.len().checked_sub(2)?..)? else { return None };
            return Some(match prefix {
                Value::Enum(b"KILO") => 1e3,
                Value::Enum(b"DECI") => 1e-1,
                Value::Enum(b"CENTI") => 1e-2,
                Value::Enum(b"MILLI") => 1e-3,
                Value::Enum(b"MICRO") => 1e-6,
                Value::Enum(b"NANO") => 1e-9,
                Value::Null => 1.0,
                _ => return None,
            });
        }
        let by = self.file.get(e.part("CONVERSION_BASED_UNIT").filter(|_| depth < 4)?.last()?.id()?)?;
        let (value, unit) = by.0.iter().find_map(|(_, args)| Some((args.first()?.num()?, args.get(1)?.id()?)))?;
        Some(value * self.unit(&self.file.get(unit)?, depth + 1)?)
    }

    /// The name of a product definition's product.
    fn name(&self, definition: u64) -> String {
        let product = || {
            let formation = self.file.get(self.file.get(definition)?.arg(2).id()?)?;
            let product = self.file.get(formation.arg(2).id()?)?;
            let (id, name) = (product.arg(0).text(), product.arg(1).text());
            Some(if name.trim().is_empty() { id } else { name })
        };
        product().unwrap_or_default().trim().to_string()
    }

    fn product(&mut self, id: u64, place: Place, path: &mut Vec<String>) {
        if self.way.contains(&id) || self.way.len() > DEEPEST_ASSEMBLY {
            self.skip("step-skipped-placement", id, "");
            return;
        }
        self.placed += 1;
        if self.placed > MOST_PLACED || !self.file.burn(100) {
            self.too_large();
            return;
        }
        self.way.push(id);
        path.push(self.name(id));
        let reps = self.shapes.get(&id).cloned().unwrap_or_default();
        let mut mapped = false;
        for &rep in &reps {
            mapped |= self.representation(rep, place, path);
        }
        let children: Vec<(u64, Option<Place>)> =
            self.children.get(&id).into_iter().flatten().map(|c| (c.product, c.place)).collect();
        for (child, own) in children {
            // Without a place of its own it is where the parent's shape maps it, and was loaded there.
            if own.is_some() || !mapped {
                self.product(child, place.after(&own.unwrap_or(HERE)), path);
            }
        }
        path.pop();
        self.way.pop();
    }

    /// Loads the solids of a representation, and of those that are the same or placed in it; whether it maps others.
    /// `path` ends with the name of the product it belongs to.
    fn representation(&mut self, rep: u64, place: Place, path: &[String]) -> bool {
        let mut mapped = false;
        let mut group = vec![rep];
        let mut next = 0;
        let mut items: Vec<(u64, u64)> = Vec::new();
        let own = self.owner.get(&rep).copied();
        while let Some(&rep) = group.get(next) {
            next += 1;
            // Not into the shape of another product: that has its own place.
            let foreign = |r: &u64| own.is_some() && self.owner.get(r).is_some_and(|o| Some(*o) != own);
            let more: Vec<u64> = self.same.get(&rep).into_iter().flatten().copied().filter(|r| !foreign(r)).collect();
            if !self.file.burn(more.len() * group.len()) {
                break;
            }
            for other in more {
                if !group.contains(&other) && group.len() < 1000 {
                    group.push(other);
                }
            }
            if let Some(e) = self.file.get(rep) {
                items.extend(e.arg(1).list().into_iter().flatten().filter_map(Value::id).map(|item| (rep, item)));
            }
        }
        let solids: Vec<(u64, u64)> = items
            .iter()
            .copied()
            .filter(|(_, item)| self.file.get(*item).is_some_and(|e| is_solid(e.kind())))
            .collect();
        for (k, &(rep, solid)) in solids.iter().enumerate() {
            if self.done.get(&solid).is_none_or(|turn| *turn == self.turn) {
                self.solid(solid, rep, place, path, (k, solids.len()));
            }
        }
        for (rep, item) in items {
            let Some(e) = self.file.get(item) else { continue };
            match e.kind() {
                "MAPPED_ITEM" => {
                    mapped = true;
                    if !self.map(&e, rep, place, path) {
                        self.skip("step-skipped-placement", item, "");
                    }
                }
                // Frames, lines and texts are no bodies, nor is a set of curves.
                kind if ["_SOLID", "SOLID_REPLICA", "TESSELLATED", "SURFACE_SET", "BOOLEAN_RESULT"]
                    .iter()
                    .any(|part| kind.contains(part))
                    && !is_solid(kind) =>
                {
                    self.skip("step-skipped-item", item, path.last().map_or("", String::as_str));
                }
                _ => {}
            }
        }
        for rep in group {
            for (child, own) in self.within.get(&rep).cloned().unwrap_or_default() {
                if self.enter(child) {
                    self.representation(child, place.after(&own), path);
                    self.way.pop();
                }
            }
        }
        mapped
    }

    /// Goes into a representation that is placed in another, unless it is on the way already.
    fn enter(&mut self, rep: u64) -> bool {
        self.placed += 1;
        let fits = !self.way.contains(&rep) && self.way.len() < DEEPEST_ASSEMBLY && self.placed <= MOST_PLACED;
        if fits && self.file.burn(100) {
            // With the product it is the shape of last, where it is one's: its relations are read by that.
            self.way.push(rep);
            return true;
        }
        self.skip("step-skipped-placement", rep, "");
        false
    }

    fn map(&mut self, item: &Entity, rep: u64, place: Place, path: &[String]) -> bool {
        let source = || {
            let map = self.file.get(item.arg(1).id()?)?;
            let (origin, child) = (map.arg(0).id()?, map.arg(1).id()?);
            let from = self.reader(child).frame(origin).ok()?;
            let to = self.operator(item.arg(2).id()?, &self.reader(rep))?;
            Some((child, to.after(&Place::back(&from))))
        };
        let Some((child, own)) = source() else { return false };
        let mut path = path.to_vec();
        if let Some(&owner) = self.owner.get(&child) {
            path.push(self.name(owner));
        }
        if self.enter(child) {
            self.representation(child, place.after(&own), &path);
            self.way.pop();
        }
        true
    }

    /// Adds the solid `id` of the representation `rep`, the `of.0`th of `of.1` there, at `place`.
    fn solid(&mut self, id: u64, rep: u64, place: Place, path: &[String], of: (usize, usize)) {
        if !self.drawn.contains_key(&id) {
            let name = path.last().map_or("", String::as_str).to_string();
            let drawn = self.draw(id, rep, &name).map(Rc::new);
            if drawn.is_some() && self.units(rep)[0].is_none() {
                self.skip("step-no-unit", rep, "");
            }
            self.drawn.insert(id, drawn);
            self.done.insert(id, self.turn);
        }
        let Some(drawn) = self.drawn[&id].clone() else { return };
        self.bytes += drawn.bytes + path.iter().map(String::len).sum::<usize>();
        if self.bytes > MOST_BYTES || self.model.solids.len() >= MOST_PLACED {
            self.too_large();
            return;
        }
        let product = path.last().filter(|n| !n.is_empty());
        let name = match (product, drawn.name.as_str()) {
            (Some(product), _) if of.1 == 1 => product.clone(),
            (Some(product), "") => format!("{product} {}", of.0 + 1),
            (Some(product), own) if product != own => format!("{product} {own}"),
            (None, "") => format!("#{id}"),
            (_, own) => own.to_string(),
        };
        let det = place.det();
        let com = place.at(drawn.com);
        let volume = drawn.volume * det.abs();
        let second = matmul(&matmul(&place.0, &drawn.second), &transpose(&place.0));
        let trace = second[0][0] + second[1][1] + second[2][2];
        let inertia = std::array::from_fn(|r| {
            std::array::from_fn(|c| det.abs() * (if r == c { trace } else { 0.0 } - second[r][c]))
        });
        let faces = drawn.faces.iter().map(|(shape, inward, mesh)| placed_face(shape, *inward, mesh, &place)).collect();
        let above = path.len().saturating_sub(1);
        self.model.solids.push(Solid {
            name,
            path: path[..above].to_vec(),
            color: drawn.color,
            faces,
            volume,
            com,
            inertia,
            closed: drawn.closed,
        });
    }

    /// The solid in the frame of its representation; `None` where nothing of it can be drawn.
    fn draw(&mut self, id: u64, rep: u64, of: &str) -> Option<Drawn> {
        let reader = self.reader(rep);
        let e = self.file.get(id)?;
        let mut shells: Vec<(u64, bool)> = Vec::new();
        match e.kind() {
            "SHELL_BASED_SURFACE_MODEL" | "FACE_BASED_SURFACE_MODEL" => {
                shells.extend(e.arg(1).list()?.iter().filter_map(Value::id).map(|s| (s, false)));
            }
            _ => {
                shells.push((e.arg(1).id()?, false));
                shells.extend(e.arg(2).list().into_iter().flatten().filter_map(Value::id).map(|s| (s, true)));
            }
        }
        let sheet = e.kind().ends_with("SURFACE_MODEL");
        let mut edges: HashMap<u64, Rc<mesh::Edge>> = HashMap::new();
        let mut out = Drawn {
            name: e.arg(0).text().trim().to_string(),
            color: None,
            faces: Vec::new(),
            volume: 0.0,
            com: [0.0; 3],
            second: [[0.0; 3]; 3],
            closed: true,
            bytes: 0,
        };
        let mut total = [0.0; 10];
        let mut origin: Option<V3> = None;
        let mut tally: HashMap<[u8; 3], usize> = HashMap::new();
        let whole = self.colors.get(&id).copied();
        for (shell, void) in shells {
            let mut oriented = shell;
            let mut entity = self.file.get(shell);
            if let Some(e) =
                entity.as_ref().filter(|e| e.kind().starts_with("ORIENTED_") && e.kind().ends_with("_SHELL"))
            {
                oriented = e.arg(2).id().unwrap_or(shell);
                entity = self.file.get(oriented);
            }
            let faces: Option<Vec<u64>> = entity
                .filter(|e| e.kind().ends_with("_SHELL") || e.kind() == "CONNECTED_FACE_SET")
                .and_then(|e| Some(e.arg(1).list()?.iter().filter_map(Value::id).collect()));
            let Some(faces) = faces else {
                self.skip("step-skipped-item", shell, of);
                out.closed = false;
                continue;
            };
            let color = self.colors.get(&oriented).copied().or(whole);
            let first = out.faces.len();
            let wrong = against_neighbours(&reader, &faces);
            for face in faces {
                if !self.file.burn(100) {
                    out.closed = false;
                    break;
                }
                match draw_face(&reader, face, wrong.contains(&face), self.tolerance, &mut edges) {
                    Ok(face) => out.faces.push(face),
                    Err(Fail(at)) => {
                        let what = if at == face { String::new() } else { format!(" {}", self.file.show(at)) };
                        self.say("step-skipped-face", format!("{of}: {}{what}", self.file.show(face)));
                        out.closed = false;
                    }
                }
                if let Some(rgb) = self.colors.get(&face).copied().or(color) {
                    *tally.entry(rgb.map(|c| (c * 255.0).round() as u8)).or_default() += 1;
                }
            }
            let new = &mut out.faces[first..];
            let Some(&o) = new.iter().find_map(|(_, _, m)| m.points.first()) else { continue };
            let o = *origin.get_or_insert(o);
            let closed = is_closed(new.iter().map(|(_, inward, mesh)| (mesh, *inward)));
            out.closed &= closed;
            let mut sums = [0.0; 10];
            for (_, inward, mesh) in new.iter() {
                let mut own = [0.0; 10];
                for (t, mids) in mesh.triangles.iter().zip(&mesh.mids) {
                    mesh::moments(t.map(|i| mesh.points[i as usize]), *mids, o, &mut own);
                }
                self.file.burn(200 * mesh.triangles.len());
                (0..10).for_each(|i| sums[i] += if *inward { -own[i] } else { own[i] });
            }
            // A shell that is inside out: the body is on the inner side of the outer one and the outer side of a void.
            if closed && (sums[0] < 0.0) != void && (!sheet || sums[0] < 0.0) {
                new.iter_mut().for_each(|(_, inward, _)| *inward = !*inward);
                sums = sums.map(|v| -v);
            }
            (0..10).for_each(|i| total[i] += sums[i]);
        }
        if out.faces.is_empty() {
            return None;
        }
        let of_face = |m: &mesh::FaceMesh| 24 * m.points.len() + 12 * m.triangles.len() + size_of::<Face>();
        out.bytes = size_of::<Solid>() + out.faces.iter().map(|(_, _, m)| of_face(m)).sum::<usize>();
        // By number, then by value, for the same file to give the same colour each time.
        out.color =
            tally.into_iter().max_by_key(|(rgb, n)| (*n, *rgb)).map(|(rgb, _)| rgb.map(|c| f32::from(c) / 255.0));
        let v = total[0];
        out.closed &= v > 0.0;
        if v.abs() > 1e-30 {
            let c = [total[1] / v, total[2] / v, total[3] / v];
            let [xx, yy, zz, xy, yz, zx] = [total[4], total[5], total[6], total[7], total[8], total[9]];
            let about = [[xx, xy, zx], [xy, yy, yz], [zx, yz, zz]];
            out.second = std::array::from_fn(|r| std::array::from_fn(|k| about[r][k] - v * c[r] * c[k]));
            out.com = add(origin.unwrap_or_default(), c);
            out.volume = v;
        }
        Some(out)
    }
}

/// The two representations of a relationship.
fn ends(e: &Entity) -> Option<(u64, u64)> {
    let args = e.part("REPRESENTATION_RELATIONSHIP").or_else(|| e.part("SHAPE_REPRESENTATION_RELATIONSHIP"))?;
    Some((args.get(2)?.id()?, args.get(3)?.id()?))
}

/// Every edge of the triangles is there as often one way as the other. Points are the same where their bits are: the two
/// faces at an edge have them from the same sampling.
fn is_closed<'m>(faces: impl Iterator<Item = (&'m mesh::FaceMesh, bool)>) -> bool {
    let mut points: HashMap<[u64; 3], u32> = HashMap::new();
    let mut open: HashMap<(u32, u32), i32> = HashMap::new();
    for (mesh, inward) in faces {
        let ids: Vec<u32> = mesh
            .points
            .iter()
            .map(|p| {
                let next = points.len() as u32;
                *points.entry(p.map(|v| (v + 0.0).to_bits())).or_insert(next)
            })
            .collect();
        for t in &mesh.triangles {
            let [a, b, c] = t.map(|i| ids[i as usize]);
            for (a, b) in [(a, b), (b, c), (c, a)].into_iter().filter(|(a, b)| a != b) {
                let way = if (a < b) != inward { 1 } else { -1 };
                *open.entry((a.min(b), a.max(b))).or_default() += way;
            }
        }
    }
    !open.is_empty() && open.values().all(|n| *n == 0)
}

/// Takes out each edge that a face runs along both ways, the seam where its surface closes: what is left are the true
/// borders of the face.
/// Taken as it is where the work allowed is used up.
fn without_seams(mut loops: Vec<Vec<(u64, bool)>>, file: &File) -> Vec<Vec<(u64, bool)>> {
    loop {
        if !file.burn(50 * loops.iter().map(Vec::len).sum::<usize>()) {
            return loops;
        }
        let mut seen: HashMap<(u64, bool), (usize, usize)> = HashMap::new();
        let mut pair = None;
        'all: for (l, edges) in loops.iter().enumerate() {
            for (i, &(edge, way)) in edges.iter().enumerate() {
                if let Some(&other) = seen.get(&(edge, !way)) {
                    pair = Some((other, (l, i)));
                    break 'all;
                }
                seen.insert((edge, way), (l, i));
            }
        }
        let Some(((k, i), (l, j))) = pair else { return loops };
        let second = loops[l].clone();
        if k == l {
            // One line is cut in two.
            loops[l] = second[i + 1..j].to_vec();
            loops.push([&second[j + 1..], &second[..i]].concat());
        } else {
            // Two are joined.
            let first = &loops[k];
            loops[k] = [&first[i + 1..], &first[..i], &second[j + 1..], &second[..j]].concat();
            loops.remove(l);
        }
        loops.retain(|l| !l.is_empty());
    }
}

/// The edges of an EDGE_LOOP and whether each is run its own way; the other way round and in reverse where not `way`.
fn run(reader: &Reader, ring: &Entity, id: u64, way: bool) -> Result<Vec<(u64, bool)>, Fail> {
    let mut out = Vec::new();
    for oriented in ring.arg(1).list().ok_or(Fail(id))?.iter().filter_map(Value::id) {
        let o = reader.get(oriented)?;
        out.push((o.arg(3).id().ok_or(Fail(oriented))?, (o.arg(4).flag() != Some(false)) == way));
    }
    if !way {
        out.reverse();
    }
    Ok(out)
}

/// The faces that run along every edge they share the same way as their neighbour, not against it: there are files
/// with such ones, and on a torus the way of its edges is all that tells a fillet from the rest of the ring.
fn against_neighbours(reader: &Reader, faces: &[u64]) -> HashSet<u64> {
    let mut runs: Vec<(u64, Vec<(u64, bool)>)> = Vec::new();
    for &face in faces {
        let mut own = Vec::new();
        let Ok(e) = reader.get(face) else { continue };
        for bound in e.arg(1).list().into_iter().flatten().filter_map(Value::id) {
            let Ok(b) = reader.get(bound) else { continue };
            let Some(ring) = b.arg(1).id() else { continue };
            if let Some(e) = reader.file.get(ring).filter(|e| e.kind() == "EDGE_LOOP") {
                own.extend(run(reader, &e, ring, b.arg(2).flag() != Some(false)).unwrap_or_default());
            }
        }
        runs.push((face, own));
    }
    // Each edge: uses its own way less uses against it, and all uses.
    let mut uses: HashMap<u64, (i32, i32)> = HashMap::new();
    for (edge, way) in runs.iter().flat_map(|(_, own)| own) {
        let entry = uses.entry(*edge).or_default();
        *entry = (entry.0 + if *way { 1 } else { -1 }, entry.1 + 1);
    }
    let mut wrong = HashSet::new();
    for (face, own) in &runs {
        let ways: HashSet<(u64, bool)> = own.iter().copied().collect();
        let seams: HashSet<u64> = own.iter().filter(|(e, way)| ways.contains(&(*e, !way))).map(|(e, _)| *e).collect();
        let mut shared = own.iter().filter(|(e, _)| uses[e].1 == 2 && !seams.contains(e)).peekable();
        if shared.peek().is_some() && shared.all(|(e, _)| uses[e].0 != 0) {
            wrong.insert(*face);
            own.iter().filter(|(e, _)| !seams.contains(e)).for_each(|(e, way)| {
                uses.entry(*e).or_default().0 -= if *way { 2 } else { -2 };
            });
        }
    }
    wrong
}

/// A face: its surface, whether `Su x Sv` points into the solid, and its triangles. `wrong`: its edges are run the
/// other way than the file has them.
fn draw_face(
    reader: &Reader,
    id: u64,
    wrong: bool,
    tolerance: f64,
    edges: &mut HashMap<u64, Rc<mesh::Edge>>,
) -> Result<(Shape, bool, mesh::FaceMesh), Fail> {
    let e = reader.get(id)?;
    if !matches!(e.kind(), "ADVANCED_FACE" | "FACE_SURFACE") {
        return Err(Fail(id));
    }
    let (shape, back) = reader.surface(e.arg(2).id().ok_or(Fail(id))?)?;
    let inward = back != (e.arg(3).flag() == Some(false));
    let mut loops: Vec<Vec<(u64, bool)>> = Vec::new();
    let mut lines: Vec<Vec<(V3, V3)>> = Vec::new();
    // What all its lines have together, counted before they are written out: a loop and an edge may be named again and again.
    let mut outline = 0;
    let mut fits = |more: usize| {
        outline += more;
        outline <= MOST_OUTLINE && reader.file.burn(50 * more)
    };
    for bound in e.arg(1).list().ok_or(Fail(id))?.iter().filter_map(Value::id) {
        let b = reader.get(bound)?;
        // Left of the edges seen against the surface's own normal, not the face's.
        let way = (b.arg(2).flag() != Some(false)) != (inward != wrong);
        let ring = b.arg(1).id().ok_or(Fail(bound))?;
        let ring_entity = reader.get(ring)?;
        match ring_entity.kind() {
            // A point: the tip of a cone, or a corner on a whole sphere.
            "VERTEX_LOOP" => {}
            "POLY_LOOP" => {
                let mut points: Vec<V3> = Vec::new();
                let list = ring_entity.arg(1).list().ok_or(Fail(ring))?;
                if !fits(list.len()) {
                    return Err(Fail(id));
                }
                for p in list {
                    points.push(reader.point(p.id().ok_or(Fail(ring))?)?);
                }
                if !way {
                    points.reverse();
                }
                let next = points.iter().cycle().skip(1);
                lines.push(points.iter().zip(next).map(|(a, b)| (*a, add(*a, *b).map(|v| 0.5 * v))).collect());
            }
            "EDGE_LOOP" => loops.push(run(reader, &ring_entity, ring, way)?),
            _ => return Err(Fail(ring)),
        }
    }
    for &(edge, _) in loops.iter().flatten() {
        if let std::collections::hash_map::Entry::Vacant(free) = edges.entry(edge) {
            let e = reader.get(edge)?;
            let vertex = |i: usize| {
                let v = reader.get(e.arg(i).id().ok_or(Fail(edge))?)?;
                reader.point(v.arg(1).id().ok_or(Fail(edge))?)
            };
            let (from, to) = (vertex(1)?, vertex(2)?);
            let curve = e.arg(3).id().filter(|_| e.kind() == "EDGE_CURVE").ok_or(Fail(edge))?;
            let (curve, back) = reader.curve(curve)?;
            let back = back != (e.arg(4).flag() == Some(false));
            let sampled = mesh::edge(&curve, back, from, to, tolerance, reader.file).ok_or(Fail(edge))?;
            if !reader.file.burn(100) || !sampled.points.iter().chain(&sampled.mids).flatten().all(|v| v.is_finite()) {
                return Err(Fail(edge));
            }
            free.insert(Rc::new(sampled));
        }
    }
    // An edge without a length bounds nothing.
    for ways in &mut loops {
        ways.retain(|(edge, _)| edges[edge].points.len() > 1);
    }
    let points = !loops.is_empty() && loops.iter().all(Vec::is_empty) && matches!(shape, Shape::Plane(_));
    if points {
        // All its edges are without a length: a face without an area, as some programs leave them.
        let empty = mesh::FaceMesh { points: vec![], normals: vec![], triangles: vec![], mids: vec![] };
        return Ok((shape, inward, empty));
    }
    loops.retain(|l| !l.is_empty());
    if !loops.iter().flatten().all(|(edge, _)| fits(edges[edge].mids.len())) {
        return Err(Fail(id));
    }
    for ways in without_seams(loops, reader.file) {
        let mut line = Vec::new();
        for (edge, way) in ways {
            let edge = &edges[&edge];
            let n = edge.mids.len();
            line.extend((0..n).map(|i| {
                if way { (edge.points[i], edge.mids[i]) } else { (edge.points[n - i], edge.mids[n - 1 - i]) }
            }));
        }
        lines.push(line);
    }
    let mesh = mesh::face(&shape, &lines, tolerance, reader.file).ok_or(Fail(id))?;
    if !mesh.points.iter().chain(&mesh.normals).chain(mesh.mids.iter().flatten()).flatten().all(|v| v.is_finite()) {
        return Err(Fail(id));
    }
    Ok((shape, inward, mesh))
}

fn placed_face(shape: &Shape, inward: bool, mesh: &mesh::FaceMesh, place: &Place) -> Face {
    let small = |v: V3| v.map(|v| v as f32);
    let axis = |v: V3| unit(mul(&place.0, v)).unwrap_or(v);
    let size = place.det().abs().cbrt();
    let surface = match shape {
        Shape::Plane(f) => {
            let normal = axis(f.z);
            Surface::Plane { origin: place.at(f.o), normal: if inward { normal.map(|v| -v) } else { normal } }
        }
        Shape::Cylinder(f, r) => Surface::Cylinder { origin: place.at(f.o), axis: axis(f.z), radius: r * size },
        Shape::Cone(f, r, k) => {
            Surface::Cone { origin: place.at(f.o), axis: axis(f.z), radius: r * size, half_angle: k.atan() }
        }
        Shape::Sphere(f, r) => Surface::Sphere { centre: place.at(f.o), radius: r * size },
        Shape::Torus(f, major, minor) => {
            Surface::Torus { centre: place.at(f.o), axis: axis(f.z), major: major * size, minor: minor * size }
        }
        _ => Surface::Other,
    };
    let turned = inward != (place.det() < 0.0);
    let triangles = mesh.triangles.iter().filter(|t| {
        let [a, b, c] = t.map(|i| mesh.points[i as usize]);
        a != b && b != c && c != a
    });
    Face {
        surface,
        positions: mesh.points.iter().map(|p| small(place.at(*p))).collect(),
        normals: mesh.normals.iter().map(|n| small(if inward { axis(*n).map(|v| -v) } else { axis(*n) })).collect(),
        triangles: triangles.map(|[a, b, c]| if turned { [*a, *c, *b] } else { [*a, *b, *c] }).collect(),
    }
}
