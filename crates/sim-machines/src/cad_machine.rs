//! A machine from a CAD file: a STEP file's solids (`sim_components::step`) shared out among the links of a serial chain,
//! the joints between them picked from the solids' own faces, the masses taken from their volumes, and all of it as a
//! machine file with a mesh per link. What was picked is a small TOML file (`Plan`), which the app writes and the command
//! line reads, so that a changed CAD file can be taken again.

pub mod mates;

use crate::urdf::chain_as_machine_file;
use sim_components::cad::{Shell, glb};
use sim_components::rigid::{Body, Chain, IDENTITY, Inertial, M3, V3, about, add, cross, dot, matmul, mul, transpose};
use sim_components::step::{Face, Model, Solid, Surface};
use sim_core::{ConfigError, files};
use toml::{Table, Value};

/// kg/m^3, by the key of the material's name [catalogue: Tabellenbuch Metall, rounded].
pub const MATERIALS: [(&str, f64); 6] = [
    ("material-steel", 7850.0),
    ("material-stainless", 7900.0),
    ("material-aluminium", 2700.0),
    ("material-cast-iron", 7200.0),
    ("material-pom", 1410.0),
    ("material-cfk", 1550.0),
];

/// What a solid is of.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Weight {
    /// kg/m^3 times the solid's volume.
    Density(f64),
    /// kg, spread as the solid's volume is: a motor or a bought part, which is no full block.
    Mass(f64),
}

/// A solid of the file that belongs to the machine.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    /// Its place in the file, from 0, and its name there, so that another file's solid is not taken for it.
    pub solid: usize,
    pub name: String,
    /// 0 the base, 1 what the first joint carries, and so on.
    pub link: usize,
    pub weight: Weight,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    pub name: String,
    /// Along `axis` instead of about it.
    pub slides: bool,
    /// A point of the axis and its direction, in the file's frame (m), with the machine as the file has it.
    pub origin: V3,
    pub axis: V3,
    /// How far it goes from there, rad or m.
    pub limits: [f64; 2],
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Plan {
    /// Which of the file's axes points up: 0 x, 1 y, 2 z.
    pub up: usize,
    pub joints: Vec<Joint>,
    pub parts: Vec<Part>,
    /// The tool's point in the file's frame, m; without it the last link's centre of mass.
    pub tool: Option<V3>,
}

/// What a plan makes.
#[derive(Debug, Clone, PartialEq)]
pub struct Built {
    /// The machine file, which looks for its meshes in the directory `meshes_dir` beside it.
    pub machine: String,
    pub meshes_dir: String,
    /// File names in that directory, and what they hold.
    pub meshes: Vec<(String, Vec<u8>)>,
    pub chain: Chain,
}

impl Built {
    /// Writes the machine file and its meshes beside it; the error names the file.
    pub fn save(&self, path: &std::path::Path) -> Result<(), String> {
        let failed = |p: &std::path::Path, e: std::io::Error| format!("{}: {e}", p.display());
        let folder = path.parent().unwrap_or(std::path::Path::new("")).join(&self.meshes_dir);
        files::create_dir_all(&folder).map_err(|e| failed(&folder, e))?;
        for (name, bytes) in &self.meshes {
            files::write_atomic(&folder.join(name), bytes).map_err(|e| failed(&folder.join(name), e))?;
        }
        files::write_atomic(path, &self.machine).map_err(|e| failed(path, e))
    }
}

fn invalid(what: impl Into<String>) -> ConfigError {
    ConfigError::Invalid(what.into())
}

/// The joint a face stands for: about the axis of a round one (a bore, a shaft, a bearing seat), along the normal of a
/// flat one. `None` for a face that has no axis.
pub fn joint_of(face: &Face, name: &str) -> Option<Joint> {
    let (origin, axis, slides) = match face.surface {
        Surface::Plane { normal, .. } => (middle(face)?, normal, true),
        Surface::Cylinder { origin, axis, .. } | Surface::Cone { origin, axis, .. } => (origin, axis, false),
        Surface::Torus { centre, axis, .. } => (centre, axis, false),
        Surface::Sphere { .. } | Surface::Other => return None,
    };
    // The point of the axis beside the face itself: a cylinder's origin may lie far outside the part.
    let along = dot(sub(middle(face)?, origin), axis);
    let origin = add(origin, axis.map(|a| a * along));
    let most = if slides { 0.25 } else { std::f64::consts::FRAC_PI_2 };
    let limits = if slides { [0.0, most] } else { [-most, most] };
    Some(Joint { name: name.into(), slides, origin, axis, limits })
}

/// The middle of a face's box, m.
pub fn middle(face: &Face) -> Option<V3> {
    let first = face.positions.first()?;
    let (low, high) = face.positions.iter().fold((*first, *first), |(l, h), p| {
        (std::array::from_fn(|i| l[i].min(p[i])), std::array::from_fn(|i| h[i].max(p[i])))
    });
    Some(std::array::from_fn(|i| 0.5 * (f64::from(low[i]) + f64::from(high[i]))))
}

fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] - b[i])
}

/// The file's axes to the machine's, whose z is up.
pub fn upright(up: usize) -> M3 {
    match up {
        0 => [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]],
        1 => [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
        _ => IDENTITY,
    }
}

/// Mass, centre and inertia of a solid in the file's frame.
pub fn inertial(solid: &Solid, weight: Weight) -> Result<Inertial, ConfigError> {
    let refuse = || invalid(format!("part {}", solid.name));
    // The volume of a solid whose surface has gaps is nothing to multiply a density with.
    let sound = solid.closed && solid.volume > 0.0 && solid.volume.is_finite();
    if solid.closed && !sound {
        return Err(refuse());
    }
    let body = match weight {
        Weight::Density(d) if sound && d > 0.0 => {
            Ok(Inertial { mass: d * solid.volume, com: solid.com, inertia: solid.inertia.map(|r| r.map(|v| d * v)) })
        }
        Weight::Mass(m) if sound && m > 0.0 => {
            Ok(Inertial { mass: m, com: solid.com, inertia: solid.inertia.map(|r| r.map(|v| m / solid.volume * v)) })
        }
        // Of a leaky solid the box about it, full: mass / 12 (b^2 + c^2) about each axis.
        Weight::Mass(m) if m > 0.0 => {
            let points = || solid.faces.iter().flat_map(|f| &f.positions);
            let end = |f: fn(f32, f32) -> f32, from: f32| -> V3 {
                std::array::from_fn(|i| f64::from(points().map(|p| p[i]).fold(from, f)))
            };
            let (low, high) = (end(f32::min, f32::INFINITY), end(f32::max, f32::NEG_INFINITY));
            if points().next().is_none() || points().flatten().any(|v| !v.is_finite()) {
                return Err(refuse());
            }
            let size = sub(high, low);
            let mut inertia = [[0.0; 3]; 3];
            for (i, row) in inertia.iter_mut().enumerate() {
                row[i] = m / 12.0 * (size[(i + 1) % 3].powi(2) + size[(i + 2) % 3].powi(2));
            }
            Ok(Inertial { mass: m, com: std::array::from_fn(|i| 0.5 * (low[i] + high[i])), inertia })
        }
        _ => Err(refuse()),
    }?;
    body.physically_possible().then_some(body).ok_or_else(refuse)
}

impl Plan {
    /// Mass, centre and inertia of each link in the file's frame, the base first; a link without parts weighs nothing.
    pub fn links(&self, model: &Model) -> Result<Vec<Inertial>, ConfigError> {
        let mut links = vec![Inertial::default(); self.joints.len() + 1];
        let mut taken = vec![false; model.solids.len()];
        for part in &self.parts {
            let solid = model.solids.get(part.solid).filter(|s| s.name == part.name);
            let solid = solid.ok_or_else(|| invalid(format!("part {} {}", part.solid, part.name)))?;
            if std::mem::replace(&mut taken[part.solid], true) {
                return Err(invalid(format!("part {} {} (twice)", part.solid, part.name)));
            }
            let link = links.get_mut(part.link).ok_or_else(|| invalid(format!("part {} link", part.name)))?;
            // The base carries nothing that moves: its parts are only drawn, and need no mass.
            if part.link > 0 {
                *link = link.merged(&inertial(solid, part.weight)?, &IDENTITY, [0.0; 3]);
                if !link.physically_possible() {
                    return Err(invalid(format!("part {} link", part.name)));
                }
            }
        }
        Ok(links)
    }

    /// The serial chain: every link's frame at its joint's point, its axes the machine's; the base frame under the first
    /// joint's point on the file's origin plane.
    pub fn chain(&self, model: &Model) -> Result<Chain, ConfigError> {
        if self.joints.is_empty() {
            return Err(invalid("joint"));
        }
        let links = self.links(model)?;
        let turn = upright(self.up);
        let mut before = [0.0; 3];
        let mut bodies = Vec::new();
        for (joint, link) in self.joints.iter().zip(&links[1..]) {
            let bad = |what: &str| invalid(format!("joint {} {what}", joint.name));
            let size = dot(joint.axis, joint.axis).sqrt();
            if !(size > 1e-9 && size.is_finite()) || joint.origin.iter().any(|v| !v.is_finite()) {
                return Err(bad("axis"));
            }
            let [low, high] = joint.limits;
            if !(low < high && low.is_finite() && high.is_finite()) {
                return Err(bad("limits"));
            }
            // A link that weighs nothing has no motion of its own: a joint that carries nothing.
            if link.mass <= 0.0 {
                return Err(bad("link without a part"));
            }
            let at = mul(&turn, joint.origin);
            bodies.push(Body {
                name: joint.name.clone(),
                origin_rot: IDENTITY,
                origin_pos: sub(at, before),
                axis: mul(&turn, joint.axis.map(|a| a / size)),
                prismatic: joint.slides,
                inertial: Inertial {
                    mass: link.mass,
                    com: sub(mul(&turn, link.com), at),
                    inertia: matmul(&matmul(&turn, &link.inertia), &transpose(&turn)),
                },
                limits: Some((low, high)),
            });
            before = at;
        }
        let tool = self.tool.unwrap_or(links[links.len() - 1].com);
        Ok(Chain { bodies, tip_rot: IDENTITY, tip_pos: sub(mul(&turn, tool), before) })
    }

    /// Where each link is with the joints at `at`: its solids turned and shifted from where the file has them, in the
    /// machine's axes; the base first.
    pub fn places(&self, at: &[f64]) -> Vec<(M3, V3)> {
        let (mut rot, mut pos) = (IDENTITY, [0.0; 3]);
        let mut out = vec![(rot, pos)];
        for (joint, q) in self.joints.iter().zip(at) {
            let size = dot(joint.axis, joint.axis).sqrt().max(1e-12);
            let axis = joint.axis.map(|a| a / size);
            // About an axis through `origin`: p to R (p - origin) + origin.
            let (r, d) = if joint.slides {
                (IDENTITY, axis.map(|a| a * q))
            } else {
                let r = about(axis, *q);
                (r, sub(joint.origin, mul(&r, joint.origin)))
            };
            pos = add(pos, mul(&rot, d));
            rot = matmul(&rot, &r);
            out.push((rot, pos));
        }
        let turn = upright(self.up);
        out.into_iter().map(|(r, p)| (matmul(&turn, &r), mul(&turn, p))).collect()
    }

    /// The machine file called `id` and the meshes of its links (`sim_core::scene::Frame`).
    pub fn build(&self, model: &Model, id: &str) -> Result<Built, ConfigError> {
        let chain = self.chain(model)?;
        let turn = upright(self.up);
        let mut meshes = Vec::new();
        for link in 0..=self.joints.len() {
            let at = if link == 0 { [0.0; 3] } else { mul(&turn, self.joints[link - 1].origin) };
            let shells: Vec<Shell> = self
                .parts
                .iter()
                .filter(|p| p.link == link)
                .filter_map(|p| model.solids.get(p.solid))
                .map(|s| shell(s, &turn, at))
                .collect();
            if !shells.is_empty() {
                let name = format!("link-{link}");
                meshes.push((format!("{name}.glb"), glb(&name, "Made from a CAD file", &shells)));
            }
        }
        let meshes_dir = format!("{id}-meshes");
        let text = chain_as_machine_file(&chain, id)?;
        let mut file: Table = text.parse().map_err(|e: toml::de::Error| ConfigError::Parse(e.to_string()))?;
        let scene = file.entry("scene").or_insert_with(|| Value::Table(Table::new()));
        if let Some(scene) = scene.as_table_mut() {
            scene.insert("meshes_dir".into(), meshes_dir.clone().into());
        }
        // What the machine is to carry is not in the CAD file; the template's payload is another machine's.
        if let Some(arm) = file.get_mut("arm").and_then(Value::as_table_mut) {
            arm.insert("payload_kg".into(), 0.0.into());
        }
        let machine = toml::to_string(&file).map_err(|e| ConfigError::Parse(e.to_string()))?;
        Ok(Built { machine, meshes_dir, meshes, chain })
    }

    pub fn to_text(&self) -> String {
        use std::fmt::Write as _;
        let three = |v: V3| format!("[{:?}, {:?}, {:?}]", v[0], v[1], v[2]);
        let mut out = format!("up = \"{}\"\n", ["x", "y", "z"][self.up.min(2)]);
        if let Some(tool) = self.tool {
            let _ = writeln!(out, "tool_m = {}", three(tool));
        }
        for j in &self.joints {
            let (moves, unit) = if j.slides { ("slides", "m") } else { ("turns", "rad") };
            let _ = writeln!(
                out,
                "\n[[joint]]\nname = {}\nmoves = \"{moves}\"\norigin_m = {}\naxis = {}\nmin_{unit} = {:?}\nmax_{unit} = {:?}",
                Value::String(j.name.clone()),
                three(j.origin),
                three(j.axis),
                j.limits[0],
                j.limits[1]
            );
        }
        for p in &self.parts {
            let weight = match p.weight {
                Weight::Density(d) => format!("density_kgm3 = {d:?}"),
                Weight::Mass(m) => format!("mass_kg = {m:?}"),
            };
            let name = Value::String(p.name.clone());
            let _ = writeln!(out, "\n[[part]]\nsolid = {}\nname = {name}\nlink = {}\n{weight}", p.solid, p.link);
        }
        out
    }

    /// Reads what `to_text` writes; a key it does not know is refused, so that a misspelt one does not pass.
    pub fn parse(text: &str) -> Result<Self, ConfigError> {
        let table: Table = text.parse().map_err(|e: toml::de::Error| ConfigError::Parse(e.to_string()))?;
        let known = |t: &Table, keys: &[&str], at: &str| match t.keys().find(|k| !keys.contains(&k.as_str())) {
            Some(key) => Err(ConfigError::Unknown(format!("{at}{key}"))),
            None => Ok(()),
        };
        known(&table, &["up", "tool_m", "joint", "part"], "")?;
        let number = |v: &Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).filter(|v| v.is_finite());
        let three = |t: &Table, key: &str, at: &str| -> Result<V3, ConfigError> {
            let list: Option<Vec<f64>> =
                t.get(key).and_then(Value::as_array).and_then(|a| a.iter().map(number).collect());
            list.and_then(|l| l.try_into().ok()).ok_or_else(|| invalid(format!("{at}{key}")))
        };
        let of = |t: &Table, key: &str, at: &str| -> Result<f64, ConfigError> {
            t.get(key).and_then(number).ok_or_else(|| invalid(format!("{at}{key}")))
        };
        let text_of = |t: &Table, key: &str, at: &str| -> Result<String, ConfigError> {
            t.get(key).and_then(Value::as_str).map(str::to_string).ok_or_else(|| invalid(format!("{at}{key}")))
        };
        let count = |t: &Table, key: &str, at: &str| -> Result<usize, ConfigError> {
            let v = t.get(key).and_then(Value::as_integer).and_then(|v| usize::try_from(v).ok());
            v.ok_or_else(|| invalid(format!("{at}{key}")))
        };
        let tables = |key: &str| -> Result<Vec<Table>, ConfigError> {
            let Some(list) = table.get(key) else { return Ok(Vec::new()) };
            let list = list.as_array().ok_or_else(|| invalid(key))?;
            list.iter().map(|t| t.as_table().cloned().ok_or_else(|| invalid(key))).collect()
        };
        let up = match table.get("up").map_or(Some("z"), Value::as_str) {
            Some("x") => 0,
            Some("y") => 1,
            Some("z") => 2,
            _ => return Err(invalid("up")),
        };
        let tool = if table.contains_key("tool_m") { Some(three(&table, "tool_m", "")?) } else { None };
        let mut joints = Vec::new();
        for (k, t) in tables("joint")?.iter().enumerate() {
            let at = format!("joint {} ", k + 1);
            let slides = match text_of(t, "moves", &at)?.as_str() {
                "slides" => true,
                "turns" => false,
                _ => return Err(invalid(format!("{at}moves"))),
            };
            let (low, high) = if slides { ("min_m", "max_m") } else { ("min_rad", "max_rad") };
            known(t, &["name", "moves", "origin_m", "axis", low, high], &at)?;
            joints.push(Joint {
                name: text_of(t, "name", &at)?,
                slides,
                origin: three(t, "origin_m", &at)?,
                axis: three(t, "axis", &at)?,
                limits: [of(t, low, &at)?, of(t, high, &at)?],
            });
        }
        let mut parts = Vec::new();
        for (k, t) in tables("part")?.iter().enumerate() {
            let at = format!("part {} ", k + 1);
            known(t, &["solid", "name", "link", "density_kgm3", "mass_kg"], &at)?;
            let weight = match (t.contains_key("density_kgm3"), t.contains_key("mass_kg")) {
                (true, false) => Weight::Density(of(t, "density_kgm3", &at)?),
                (false, true) => Weight::Mass(of(t, "mass_kg", &at)?),
                _ => return Err(invalid(format!("{at}density_kgm3 | mass_kg"))),
            };
            parts.push(Part {
                solid: count(t, "solid", &at)?,
                name: text_of(t, "name", &at)?,
                link: count(t, "link", &at)?,
                weight,
            });
        }
        Ok(Self { up, joints, parts, tool })
    }
}

/// A solid's triangles in a link's frame, which has the machine's axes and its origin `at` there.
fn shell(solid: &Solid, turn: &M3, at: V3) -> Shell {
    let (mut points, mut normals, mut corners) = (Vec::new(), Vec::new(), Vec::new());
    for face in &solid.faces {
        let first = points.len() as u32;
        points.extend(face.positions.iter().map(|p| sub(mul(turn, p.map(f64::from)), at)));
        normals.extend(face.normals.iter().map(|n| mul(turn, n.map(f64::from))));
        corners.extend(face.triangles.iter().flatten().map(|c| first + c));
    }
    Shell {
        name: solid.name.clone(),
        color: solid.color.unwrap_or([0.65, 0.68, 0.72]),
        at: [0.0; 3],
        axes: IDENTITY,
        points,
        normals,
        corners,
    }
}

/// The nearest face a ray meets: the solid, the face in it and how far along `along` it is.
pub fn hit(model: &Model, from: V3, along: V3, shown: impl Fn(usize) -> bool) -> Option<(usize, usize, f64)> {
    let mut nearest: Option<(usize, usize, f64)> = None;
    for (s, solid) in model.solids.iter().enumerate().filter(|(s, _)| shown(*s)) {
        for (f, face) in solid.faces.iter().enumerate() {
            for t in &face.triangles {
                let [a, b, c] = t.map(|i| face.positions[i as usize].map(f64::from));
                // Moeller and Trumbore: the ray against the triangle's plane, in the triangle's own two edges.
                let (ab, ac, to) = (sub(b, a), sub(c, a), sub(from, a));
                let across = cross(along, ac);
                let det = dot(ab, across);
                if det.abs() < 1e-18 {
                    continue;
                }
                let (u, q) = (dot(to, across) / det, cross(to, ab));
                let (v, far) = (dot(along, q) / det, dot(ac, q) / det);
                if u >= 0.0 && v >= 0.0 && u + v <= 1.0 && far > 0.0 && nearest.is_none_or(|n| far < n.2) {
                    nearest = Some((s, f, far));
                }
            }
        }
    }
    nearest
}
