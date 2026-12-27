//! What a machine looks like, as data. A machine never renders; a front end draws these parts.
//! Coordinates in metres: x to the right, y into the depth, z up.

use crate::draw::{FLAT, M3, Motor, UPRIGHT, V3, add, apply, between_turns, columns, compose, dot, mix, norm};

#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    /// Box centred on `pos`, its edges along the part's own axes. A motor's shaft runs along its own y and leaves the
    /// housing towards its own -y (`draw::motor`).
    Box { size: [f64; 3] },
    /// Cylinder centred on `pos`, axis along the part's own y (pulleys and motors seen from the front).
    Cylinder { radius: f64, length: f64 },
    /// A screw: a cylinder along the part's own y with a right-handed thread that climbs `lead` a turn.
    Screw { radius: f64, length: f64, lead: f64 },
    /// Straight strip from `pos` to `to` (a belt span), its width along the part's own y, as far as that is square to it.
    Segment { to: [f64; 3], width: f64 },
    /// A plate of any outline, centred on `pos`, its faces square to the part's own y: a cam, a Geneva wheel. The outline
    /// is a simple closed polygon in the part's own x and z about `pos`, counter-clockwise as seen from the front.
    Prism { outline: Vec<[f64; 2]>, length: f64 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    pub id: &'static str,
    pub shape: Shape,
    pub pos: [f64; 3],
    /// How far the part has turned about its own y axis, in radians, from its own +x towards its own +z (seen from the
    /// front, counter-clockwise): what turns a pulley and its spoke. It counts whole turns, so that a view between two
    /// scenes turns the way and as far as the part did.
    pub angle: f64,
    /// Which way the part stands: its own axes in the scene as the columns, before `angle` turns it in itself. Upright
    /// (`draw::UPRIGHT`) they are the scene's.
    pub rot: M3,
    pub color: [f32; 3],
    /// -1..1, drawn as a colour shift: belt tension below or above pretension.
    pub highlight: f32,
    /// Temperature rise as a share of the part's rated limit, where it is computed: drawn from cold to hot in place
    /// of the part's colour. Set by the simulation, not by the machine.
    pub heat: Option<f32>,
    /// Only there to be seen and to be in the CAD file: a cable, a hose, a coupling, a limit stop. It takes no part in
    /// collisions and clearances, nor in the room the machine needs.
    pub visual: bool,
    /// Of a motor: its positive torque turns the shaft against `angle` (`draw::motor`).
    pub reversed: bool,
    /// Of a belt or pinion: how far apart its teeth are, m; 0 where nothing says so. Set by the simulation from the config
    /// (`belt.tooth_pitch_m`), or by a machine that knows it otherwise.
    pub pitch: f32,
    /// How warm the part is above its surroundings, K, inside and at its surface, where that is simulated: a motor's
    /// winding and housing, the same twice where the model has one temperature for it. Set like `heat`.
    pub warmth: Option<[f32; 2]>,
    /// What the material carries along the part, where the model knows it.
    pub stress: Option<Box<Stress>>,
}

/// The stress over a long part (a box along its own x, a strip along itself): Pa, linear between its two ends and, as a
/// beam has it, over the section.
#[derive(Debug, Clone, PartialEq)]
pub struct Stress {
    /// The section, which may be another than the one drawn: along the part's own y and z (`Part::strip`), m.
    pub size: [f64; 2],
    /// A tube or bar and not a box.
    pub round: bool,
    /// At either end: the pull along the part, what bending adds at the edge towards its y and at the one towards its z,
    /// and the shear at the surface where it is twisted.
    pub ends: [[f64; 4]; 2],
}

impl Stress {
    /// The equivalent stress (von Mises), Pa, at `xi` along the part and `y`, `z` over half its section, -1 to 1:
    /// sqrt(s^2 + 3 t^2), s = pull + y bend_y + z bend_z, the shear t growing from the middle to the surface.
    pub fn at(&self, xi: f64, y: f64, z: f64) -> f64 {
        let [pull, bend_y, bend_z, twist] =
            std::array::from_fn(|k| self.ends[0][k] + (self.ends[1][k] - self.ends[0][k]) * xi);
        let out = if self.round { y.hypot(z) } else { y.abs().max(z.abs()) };
        (pull + y * bend_y + z * bend_z).hypot(3f64.sqrt() * twist * out)
    }
}

impl Part {
    pub fn new(id: &'static str, shape: Shape, pos: [f64; 3], color: [f32; 3]) -> Self {
        let (highlight, heat, visual, reversed, pitch) = (0.0, None, false, false, 0.0);
        let (warmth, stress) = (None, None);
        let (angle, rot) = (0.0, UPRIGHT);
        Self { id, shape, pos, angle, rot, color, highlight, heat, visual, reversed, warmth, stress, pitch }
    }
    /// Transverse pitch on the pitch circle, also for helical pinions.
    /// No indexing marks on an unknown or fractional tooth count.
    pub fn pinion(mut self, teeth: f64) -> Self {
        if let Shape::Cylinder { radius, .. } = self.shape
            && teeth >= 2.0
            && teeth.fract() == 0.0
            && radius.is_finite()
            && radius > 0.0
        {
            self.pitch = (std::f64::consts::TAU * radius / teeth) as f32;
        }
        self
    }

    pub fn turned(mut self, angle: f64) -> Self {
        self.angle = angle;
        self
    }
    /// Stands with its own axes along the columns of `rot`, where it is.
    pub fn facing(mut self, rot: M3) -> Self {
        self.rot = rot;
        self
    }
    pub fn highlighted(mut self, highlight: f32) -> Self {
        self.highlight = highlight;
        self
    }
    pub fn stressed(mut self, stress: Option<Stress>) -> Self {
        self.stress = stress.map(Box::new);
        self
    }
    /// Only to be seen (`Part::visual`).
    pub fn seen(mut self) -> Self {
        self.visual = true;
        self
    }
    /// Turns the part by `rot` about the origin and moves it by `at`: from the frame of a link it was drawn in to where
    /// that link is.
    pub fn carry(&mut self, rot: &M3, at: V3) {
        self.pos = add(apply(rot, self.pos), at);
        if let Shape::Segment { to, .. } = &mut self.shape {
            *to = add(apply(rot, *to), at);
        }
        self.rot = compose(rot, &self.rot);
    }
    pub fn carried(mut self, rot: &M3, at: V3) -> Self {
        self.carry(rot, at);
        self
    }
    /// Turns the part, drawn upright, a quarter turn about the x axis through the origin: (x, y, z) to (x, z, -y). Seen
    /// from above it then looks as it looked from the front, a wheel facing up, its `angle` turning from +x towards +y.
    /// For a wheel of a belt in the x-y plane (an H-bot's): draw it upright at (x, y) in the x-z plane at depth -z, then
    /// lay it flat.
    pub fn lay_flat(&mut self) {
        self.carry(&FLAT, [0.0; 3]);
    }
    /// Whether the part was laid flat, no more and no less.
    pub fn is_flat(&self) -> bool {
        self.rot == FLAT
    }
    /// The part's own axes in the scene, turned by its `angle`: x, y and z.
    pub fn axes(&self) -> [V3; 3] {
        let (sin, cos) = self.angle.sin_cos();
        let [x, y, z] = columns(&self.rot);
        [std::array::from_fn(|i| x[i] * cos + z[i] * sin), y, std::array::from_fn(|i| z[i] * cos - x[i] * sin)]
    }
    /// The axes of a strip (`Shape::Segment`) and its length: along it, across its width and through its thickness. A
    /// strip of no length lies along the part's own x.
    pub fn strip(&self, to: V3) -> ([V3; 3], f64) {
        use crate::draw::{cross, norm, scale, sub, unit};
        let ([x, y, z], along) = (columns(&self.rot), sub(to, self.pos));
        let length = norm(along);
        let along = if length > 1e-9 { scale(along, 1.0 / length) } else { x };
        // Its width as near to the own y as it goes; a strip along the own y has it along the own z.
        let across = cross(along, cross(y, along));
        let across = if norm(across) > 1e-3 { unit(across) } else { unit(cross(along, cross(z, along))) };
        ([along, across, cross(along, across)], length)
    }
    /// Whether one of the words of its id ("rotor-bar" is a rotor's and a bar) is one of `words`.
    pub fn is(&self, words: &[&str]) -> bool {
        self.id.split(['-', '_', '.', ' ']).any(|word| words.contains(&word))
    }
    /// The thickness of a strip `width` wide: 4 mm of a belt or a web, anything else is as thick as it is wide.
    pub fn thickness(&self, width: f64) -> f64 {
        if self.is(&["belt", "web", "film", "sheet"]) { 0.004 } else { width }
    }
    /// Whether a strip is round: a rope, a hose, a rod.
    pub fn is_round(&self) -> bool {
        self.is(&["cable", "rope", "sling", "hose", "pipe", "wire", "rod", "forearm", "cylinder", "leg", "strut"])
    }
    /// The least box along the scene's axes round a box, cylinder or plate, as half its edges; a strip's is of its `pos`
    /// alone.
    pub fn half_extent(&self) -> V3 {
        let axes = self.axes();
        let over = |half: V3| -> V3 { std::array::from_fn(|i| (0..3).map(|k| axes[k][i].abs() * half[k]).sum()) };
        match &self.shape {
            Shape::Box { size } => over(size.map(|s| s.abs() / 2.0)),
            // A disc reaches r sin(angle between its axis and the direction).
            Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => std::array::from_fn(|i| {
                let a = axes[1][i];
                a.abs() * length.abs() / 2.0 + radius * (1.0 - a * a).max(0.0).sqrt()
            }),
            Shape::Prism { outline, length } => {
                let far = |i: usize| {
                    outline.iter().map(|p| (p[0] * axes[0][i] + p[1] * axes[2][i]).abs()).fold(0.0, f64::max)
                };
                std::array::from_fn(|i| far(i) + axes[1][i].abs() * length.abs() / 2.0)
            }
            Shape::Segment { .. } => [0.0; 3],
        }
    }
    /// This part on its way to `next`, the same part a little later: `f` from 0 to 1.
    fn between(&self, next: &Part, f: f64) -> Part {
        let near = if f < 0.5 { self } else { next };
        let mix32 = |a: f32, b: f32| a + (b - a) * f as f32;
        let shape = match (&self.shape, &next.shape) {
            (Shape::Box { size: a }, Shape::Box { size: b }) => Shape::Box { size: mix(*a, *b, f) },
            (Shape::Cylinder { radius: a, length: l }, Shape::Cylinder { radius: b, length: m }) => {
                Shape::Cylinder { radius: a + (b - a) * f, length: l + (m - l) * f }
            }
            (Shape::Screw { radius, length: l, lead }, Shape::Screw { length: m, .. }) => {
                Shape::Screw { radius: *radius, length: l + (m - l) * f, lead: *lead }
            }
            (Shape::Segment { to: a, width }, Shape::Segment { to: b, width: w }) => {
                Shape::Segment { to: mix(*a, *b, f), width: width + (w - width) * f }
            }
            _ => near.shape.clone(),
        };
        Part {
            id: near.id,
            shape,
            pos: mix(self.pos, next.pos, f),
            angle: self.angle + (next.angle - self.angle) * f,
            rot: between_turns(&self.rot, &next.rot, f),
            color: std::array::from_fn(|c| mix32(self.color[c], next.color[c])),
            highlight: mix32(self.highlight, next.highlight),
            heat: match (self.heat, next.heat) {
                (Some(a), Some(b)) => Some(mix32(a, b)),
                _ => near.heat,
            },
            visual: near.visual,
            reversed: near.reversed,
            pitch: near.pitch,
            warmth: near.warmth,
            stress: near.stress.clone(),
        }
    }
}

/// A live value shown in the 3D view next to the part it belongs to, e.g. a motor's speed.
/// Both keys are translation keys; the front end formats "owner value unit".
#[derive(Debug, Clone, PartialEq)]
pub struct Label {
    pub pos: [f64; 3],
    pub owner_key: &'static str,
    pub value: f64,
    pub unit_key: &'static str,
    pub decimals: usize,
}

/// A force that acts at a place in the machine, drawn as an arrow: on what (`owner_key`, a translation key)
/// and how much, in newtons, along the scene's axes.
#[derive(Debug, Clone, PartialEq)]
pub struct Arrow {
    pub pos: [f64; 3],
    pub force: [f64; 3],
    pub owner_key: &'static str,
}

/// Where a link of the machine is: `link-0` the base, `link-1` what the first joint carries, and so on.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub id: String,
    pub pos: [f64; 3],
    /// The link's axes in the scene, as the columns of a rotation matrix.
    pub rot: [[f64; 3]; 3],
}

/// A directed route through identified parts in this scene. Endpoint
/// indices refer to the current geometry, including exploded views.
#[derive(Debug, Clone, PartialEq)]
pub struct FieldPath {
    pub parts: Vec<usize>,
    pub force_n: Option<f64>,
    /// End rises and the coefficient of xi*(1-xi) for steady conduction.
    pub rise_k: Option<[f64; 3]>,
}

impl FieldPath {
    pub fn temperature(&self, xi: f64) -> Option<f64> {
        let [a, b, c] = self.rise_k?;
        Some(a + (b - a) * xi + c * xi * (1. - xi))
    }
    pub fn peak(&self) -> Option<f64> {
        let [a, b, c] = self.rise_k?;
        self.temperature(if c == 0. { f64::from(u8::from(a < b)) } else { (0.5 + (b - a) / (2. * c)).clamp(0., 1.) })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Scene {
    pub paths: Vec<FieldPath>,
    /// The simulated time it shows, s. Filled in by whoever steps the machine, not by the machine.
    pub time: f64,
    pub parts: Vec<Part>,
    pub labels: Vec<Label>,
    /// The frames of the machine's links, for a CAD mesh of each (`<id>.glb`, in the link's frame) to move with. Filled
    /// in by a machine whose links turn freely in space; the parts stand for those without a mesh.
    pub frames: Vec<Frame>,
    /// Forces worth seeing, e.g. the belt's pull on the carriage. Filled in by the machine.
    pub arrows: Vec<Arrow>,
    /// Where the tool is in the scene right now (`Machine::scene_point` of its pose), for drawing the path
    /// it travels. A machine that draws its deflections larger fills in where the tool then is; else whoever steps the
    /// machine does. `None` where there is no mapping.
    pub tool: Option<[f64; 3]>,
    /// Where the plan has the tool now (`Machine::scene_point` of the planned pose), filled in like `tool`.
    pub planned: Option<[f64; 3]>,
    /// Asked of the machine, not filled in by it: how many times larger to draw the parts' deflections (frame
    /// sway, the Z axis leaning), which are micrometres. 1 draws them as they are.
    pub exaggeration: f64,
    /// The obstacles of the config, each marked while a part of the machine touches it. Filled in like `tool`.
    pub obstacles: Vec<Obstacle>,
    /// Where there are obstacles: the nearest points of the machine's parts and of an obstacle (`Aabb::gap`), and the
    /// clearance between them, m. Filled in like `tool`.
    pub clearance: Option<([f64; 3], [f64; 3], f64)>,
    /// The simulated time of the first contact with an obstacle so far, s. Filled in like `tool`.
    pub first_contact: Option<f64>,
}

impl Default for Scene {
    fn default() -> Self {
        Self {
            time: 0.0,
            parts: Vec::new(),
            labels: Vec::new(),
            frames: Vec::new(),
            arrows: Vec::new(),
            paths: Vec::new(),
            tool: None,
            planned: None,
            exaggeration: 1.0,
            obstacles: Vec::new(),
            clearance: None,
            first_contact: None,
        }
    }
}

/// The places in `after` of what `before` has at each place, matched by its name and by which one of that name it is.
/// The same names in the same order, as a machine draws them from one moment to the next, are matched as they stand.
fn matches<T, K: Eq + std::hash::Hash>(before: &[T], after: &[T], name: impl Fn(&T) -> K) -> Vec<Option<usize>> {
    if before.len() == after.len() && before.iter().zip(after).all(|(a, b)| name(a) == name(b)) {
        return (0..before.len()).map(Some).collect();
    }
    let mut places: std::collections::HashMap<K, std::collections::VecDeque<usize>> = Default::default();
    for (i, item) in after.iter().enumerate() {
        places.entry(name(item)).or_default().push_back(i);
    }
    before.iter().map(|item| places.get_mut(&name(item))?.pop_front()).collect()
}

/// A part that goes faster than this between two scenes did not go there: it is another one of its name (a part on a
/// conveyor that moved up in the list), or was put there. m/s; nothing the machines move is a third as fast.
const JUMP: f64 = 40.0;

impl Scene {
    /// The scene at `time` between this one and `next`, a later one of the same machine: places, turns, the ends of
    /// strips, forces and values go evenly from one to the other. What only one of the two has, or what jumped, is as in the nearer
    /// one.
    pub fn between(&self, next: &Scene, time: f64) -> Scene {
        let span = next.time - self.time;
        let f = if span > 0.0 { ((time - self.time) / span).clamp(0.0, 1.0) } else { 1.0 };
        // Which way round does not matter to what is mixed: the nearer scene's list is the one kept.
        let (near, far, g) = if f < 0.5 { (self, next, f) } else { (next, self, 1.0 - f) };
        let reach = JUMP * span + 1e-3;
        let went = |a: V3, b: V3| (0..3).all(|i| (a[i] - b[i]).abs() <= reach);
        let point = |a: Option<V3>, b: Option<V3>| match (a, b) {
            (Some(a), Some(b)) if went(a, b) => Some(mix(a, b, g)),
            _ => a,
        };
        fn mixed<T: Clone, K: Eq + std::hash::Hash>(
            near: &[T],
            far: &[T],
            name: impl Fn(&T) -> K,
            mix: impl Fn(&T, &T) -> Option<T>,
        ) -> Vec<T> {
            let places = matches(near, far, name);
            near.iter()
                .zip(places)
                .map(|(a, at)| at.and_then(|i| mix(a, &far[i])).unwrap_or_else(|| a.clone()))
                .collect()
        }
        Scene {
            time: self.time + span * f,
            paths: near
                .paths
                .iter()
                .enumerate()
                .map(|(i, a)| {
                    let Some(b) = far.paths.get(i).filter(|b| b.parts == a.parts) else { return a.clone() };
                    FieldPath {
                        parts: a.parts.clone(),
                        force_n: a.force_n.zip(b.force_n).map(|(x, y)| x + g * (y - x)).or(a.force_n),
                        rise_k: a.rise_k.zip(b.rise_k).map(|(x, y)| mix(x, y, g)).or(a.rise_k),
                    }
                })
                .collect(),
            parts: mixed(&near.parts, &far.parts, |p| p.id, |a, b| went(a.pos, b.pos).then(|| a.between(b, g))),
            labels: mixed(
                &near.labels,
                &far.labels,
                |l| (l.owner_key, l.unit_key),
                |a, b| went(a.pos, b.pos).then(|| Label { pos: mix(a.pos, b.pos, g), ..a.clone() }),
            ),
            frames: mixed(
                &near.frames,
                &far.frames,
                |f| f.id.clone(),
                |a, b| {
                    let rot = between_turns(&a.rot, &b.rot, g);
                    Some(Frame { id: a.id.clone(), pos: mix(a.pos, b.pos, g), rot })
                },
            ),
            arrows: mixed(
                &near.arrows,
                &far.arrows,
                |a| a.owner_key,
                |a, b| {
                    let force = mix(a.force, b.force, g);
                    went(a.pos, b.pos).then(|| Arrow { pos: mix(a.pos, b.pos, g), force, owner_key: a.owner_key })
                },
            ),
            tool: point(near.tool, far.tool),
            planned: point(near.planned, far.planned),
            exaggeration: near.exaggeration,
            obstacles: mixed(
                &near.obstacles,
                &far.obstacles,
                |o| o.name.clone(),
                |a, b| {
                    (went(a.aabb.centre, b.aabb.centre) && a.away == b.away).then(|| {
                        let mut o = a.clone();
                        o.aabb.centre = mix(a.aabb.centre, b.aabb.centre, g);
                        o
                    })
                },
            ),
            clearance: match (near.clearance, far.clearance) {
                (Some(a), Some(b)) if went(a.0, b.0) && went(a.1, b.1) => {
                    Some((mix(a.0, b.0, g), mix(a.1, b.1, g), a.2 + (b.2 - a.2) * g))
                }
                (a, _) => a,
            },
            first_contact: near.first_contact,
        }
    }

    /// Draws the deflections `exaggeration` times as large: `rest` is the same machine drawn at the same moment with nothing
    /// deflected, part for part, and everything goes from its place there that many times as far as it did, turns included.
    pub fn enlarge(&mut self, rest: &Scene) {
        let k = self.exaggeration;
        let same =
            self.parts.len() == rest.parts.len() && self.parts.iter().zip(&rest.parts).all(|(a, b)| a.id == b.id);
        if k == 1.0 || !same || self.arrows.len() != rest.arrows.len() || self.frames.len() != rest.frames.len() {
            return;
        }
        for (part, rest) in self.parts.iter_mut().zip(&rest.parts) {
            let far = rest.between(part, k);
            (part.pos, part.rot, part.angle, part.shape) = (far.pos, far.rot, far.angle, far.shape);
        }
        for (frame, rest) in self.frames.iter_mut().zip(&rest.frames) {
            (frame.pos, frame.rot) = (mix(rest.pos, frame.pos, k), between_turns(&rest.rot, &frame.rot, k));
        }
        self.arrows.iter_mut().zip(&rest.arrows).for_each(|(a, rest)| a.pos = mix(rest.pos, a.pos, k));
        self.labels.iter_mut().zip(&rest.labels).for_each(|(l, rest)| l.pos = mix(rest.pos, l.pos, k));
        if let (Some(tool), Some(rest)) = (&mut self.tool, rest.tool) {
            *tool = mix(rest, *tool, k);
        }
    }

    /// Turns by `rot` and moves by `at` everything drawn since the scene had `parts` parts, `labels` labels and `arrows`
    /// arrows (`Scene::marks`).
    pub fn carry_since(&mut self, [parts, labels, arrows]: [usize; 3], rot: &M3, at: V3) {
        self.parts[parts..].iter_mut().for_each(|p| p.carry(rot, at));
        self.labels[labels..].iter_mut().for_each(|l| l.pos = add(apply(rot, l.pos), at));
        for a in &mut self.arrows[arrows..] {
            (a.pos, a.force) = (add(apply(rot, a.pos), at), apply(rot, a.force));
        }
    }

    /// How many parts, labels and arrows there are.
    pub fn marks(&self) -> [usize; 3] {
        [self.parts.len(), self.labels.len(), self.arrows.len()]
    }
}

/// A box with its edges along the scene's axes: an obstacle, or a part of the machine that can hit one
/// (`Machine::collision_bodies`). Metres, in scene coordinates.
#[derive(Debug, Default, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Aabb {
    pub centre: [f64; 3],
    pub size: [f64; 3],
}

impl Aabb {
    /// The least and greatest corner.
    pub fn extent(&self) -> ([f64; 3], [f64; 3]) {
        (
            std::array::from_fn(|i| self.centre[i] - self.size[i] / 2.0),
            std::array::from_fn(|i| self.centre[i] + self.size[i] / 2.0),
        )
    }

    /// The nearest points of the two boxes, one on each, and the clearance between them: the distance of the two
    /// points; where the boxes overlap, the depth of the overlap, negative: how far one box would have to move to part
    /// from the other, along the axis where that is least (both points then lie in the middle of the overlap). A box
    /// inside the other along an axis has to leave by the nearer face; the intersection's width (the depth until 14
    /// November) is the depth only where neither box holds the other, and was 0 for a point inside a box.
    pub fn gap(&self, other: &Aabb) -> ([f64; 3], [f64; 3], f64) {
        let (mut p, mut q, mut apart, mut overlap) = ([0.0; 3], [0.0; 3], 0.0, f64::INFINITY);
        for i in 0..3 {
            let (lo, hi) = (self.centre[i] - self.size[i] / 2.0, self.centre[i] + self.size[i] / 2.0);
            let (other_lo, other_hi) = (other.centre[i] - other.size[i] / 2.0, other.centre[i] + other.size[i] / 2.0);
            (p[i], q[i]) = if hi < other_lo {
                (hi, other_lo)
            } else if other_hi < lo {
                (lo, other_hi)
            } else {
                overlap = f64::min(overlap, f64::min(hi - other_lo, other_hi - lo));
                let middle = (lo.max(other_lo) + hi.min(other_hi)) / 2.0;
                (middle, middle)
            };
            apart += (q[i] - p[i]).powi(2);
        }
        (p, q, if apart > 0.0 { apart.sqrt() } else { -overlap })
    }
}

/// A capsule: every point within `radius` of the segment from `from` to `to`. A slanted rod, arm or shaft as a part
/// that can hit an obstacle (`Machine::collision_capsules`), where a box along the scene's axes around it would be up to
/// its length wider than it. Metres, in scene coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capsule {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub radius: f64,
}

impl Capsule {
    /// The clearance between two capsules (the planning check of the machine's own parts, `Machine::connected_bodies`):
    /// the distance of the two segments (closest points as Ericson, Real-Time Collision Detection 5.1.9) less both
    /// radii. Negative in an overlap, then up to the radii's sum where the segments cross (a measure of how deep, not
    /// the exact depth).
    pub fn gap_capsule(&self, other: &Capsule) -> f64 {
        let (p, q) = self.nearest(other);
        let apart = (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt();
        apart - self.radius - other.radius
    }

    /// The nearest points of the two capsules' middle lines, one on each.
    pub fn nearest(&self, other: &Capsule) -> ([f64; 3], [f64; 3]) {
        let sub = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] { std::array::from_fn(|i| a[i] - b[i]) };
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let (d1, d2, r) = (sub(self.to, self.from), sub(other.to, other.from), sub(self.from, other.from));
        let (a, e, f) = (dot(d1, d1), dot(d2, d2), dot(d2, r));
        const TINY: f64 = 1e-18;
        let (s, t) = if a <= TINY && e <= TINY {
            (0.0, 0.0)
        } else if a <= TINY {
            (0.0, (f / e).clamp(0.0, 1.0))
        } else {
            let c = dot(d1, r);
            if e <= TINY {
                ((-c / a).clamp(0.0, 1.0), 0.0)
            } else {
                let b = dot(d1, d2);
                let denom = a * e - b * b;
                let s = if denom > TINY { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
                let t = (b * s + f) / e;
                if t < 0.0 {
                    ((-c / a).clamp(0.0, 1.0), 0.0)
                } else if t > 1.0 {
                    (((b - c) / a).clamp(0.0, 1.0), 1.0)
                } else {
                    (s, t)
                }
            }
        };
        (std::array::from_fn(|i| self.from[i] + s * d1[i]), std::array::from_fn(|i| other.from[i] + t * d2[i]))
    }

    /// The least and greatest corner of the box along the scene's axes around the capsule.
    pub fn extent(&self) -> ([f64; 3], [f64; 3]) {
        (
            std::array::from_fn(|i| self.from[i].min(self.to[i]) - self.radius),
            std::array::from_fn(|i| self.from[i].max(self.to[i]) + self.radius),
        )
    }

    /// The nearest points of the capsule and the box, one on each, and the clearance between them, as `Aabb::gap` has
    /// them: the least signed distance of the segment's points to the box, less the radius. Negative in an overlap,
    /// where it is the depth to the box face nearest to the segment's deepest point (both points then on the
    /// segment). The signed distance of a point to a box is convex along a line, so its least along the segment is
    /// found by a golden-section search, to the last bit of the segment's parameter: exact, as is the box's.
    pub fn gap(&self, other: &Aabb) -> ([f64; 3], [f64; 3], f64) {
        let at = |t: f64| -> [f64; 3] { std::array::from_fn(|i| self.from[i] + t * (self.to[i] - self.from[i])) };
        let signed = |t: f64| {
            let q: [f64; 3] = std::array::from_fn(|i| (at(t)[i] - other.centre[i]).abs() - other.size[i] / 2.0);
            q.iter().map(|v| v.max(0.0).powi(2)).sum::<f64>().sqrt() + q[0].max(q[1]).max(q[2]).min(0.0)
        };
        let golden = (5f64.sqrt() - 1.0) / 2.0;
        let (mut a, mut b) = (0.0, 1.0);
        let (mut c, mut d) = (b - golden * (b - a), a + golden * (b - a));
        let (mut fc, mut fd) = (signed(c), signed(d));
        // 0.618^80 is 2e-17: the interval is down to the last bit of the parameter.
        for _ in 0..80 {
            if fc < fd {
                (b, d, fd) = (d, c, fc);
                c = b - golden * (b - a);
                fc = signed(c);
            } else {
                (a, c, fc) = (c, d, fd);
                d = a + golden * (b - a);
                fd = signed(d);
            }
        }
        let t = [0.0, 1.0, 0.5 * (a + b)].into_iter().min_by(|x, y| signed(*x).total_cmp(&signed(*y))).unwrap_or(0.0);
        let (p, distance) = (at(t), signed(t));
        if distance <= 0.0 {
            return (p, p, distance - self.radius);
        }
        let q: [f64; 3] = std::array::from_fn(|i| {
            p[i].clamp(other.centre[i] - other.size[i] / 2.0, other.centre[i] + other.size[i] / 2.0)
        });
        let surface = std::array::from_fn(|i| p[i] + (q[i] - p[i]) * (self.radius / distance).min(1.0));
        (surface, q, distance - self.radius)
    }
}

/// An obstacle of the config (`[[obstacles]]`), and whether a part of the machine touches it now. With effects.crash
/// it pushes back on a part that goes into it with `stiffness` (N/m) times the depth and `damping` (N s/m) times the
/// speed into it.
#[derive(Debug, Default, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Obstacle {
    pub name: String,
    pub aabb: Aabb,
    pub contact: bool,
    pub stiffness: f64,
    pub damping: f64,
    /// How it moves (`[[obstacles]] motion`); `None` stands. `moved_to` puts the box where it is then.
    #[serde(default)]
    pub motion: Option<Motion>,
    /// Its velocity where it is, m/s.
    #[serde(default)]
    pub velocity: [f64; 3],
    /// It is off the belt it rides on: neither drawn nor in the way.
    #[serde(default)]
    pub away: bool,
}

/// How an obstacle moves from `home`, where its config has its centre.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Motion {
    pub home: [f64; 3],
    pub course: Course,
    /// The cycle's moves wait until it is out of their way (`wait = true`).
    pub wait: bool,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Course {
    /// Straight from place to place (from home, m) at times (s, rising); before the first at the first, after the last
    /// at the last, or with `repeat` from the first again.
    Places { places: Vec<(f64, [f64; 3])>, repeat: bool },
    /// On a belt: from home, `ahead` metres in at time 0, on at `velocity` for `length` metres and, `round` metres after
    /// it entered, in again.
    Belt { velocity: [f64; 3], ahead: f64, length: f64, round: f64 },
}

impl Course {
    /// How far from home it is at time `t`, its velocity there, and whether it is there at all.
    fn at(&self, t: f64) -> ([f64; 3], [f64; 3], bool) {
        match self {
            Self::Places { places, repeat } => {
                let (Some(first), Some(last)) = (places.first(), places.last()) else {
                    return ([0.0; 3], [0.0; 3], true);
                };
                let t = if *repeat && t > first.0 { first.0 + (t - first.0) % (last.0 - first.0) } else { t };
                let next = places.partition_point(|p| p.0 <= t);
                if next == 0 || next == places.len() {
                    return (if next == 0 { first.1 } else { last.1 }, [0.0; 3], true);
                }
                let ((t0, a), (t1, b)) = (places[next - 1], places[next]);
                let v = std::array::from_fn(|i| (b[i] - a[i]) / (t1 - t0));
                (std::array::from_fn(|i| a[i] + v[i] * (t - t0)), v, true)
            }
            Self::Belt { velocity, ahead, length, round } => {
                let speed = velocity.iter().map(|v| v * v).sum::<f64>().sqrt();
                let s = (ahead + speed * t).rem_euclid(*round);
                (velocity.map(|v| v / speed * s), *velocity, s <= *length)
            }
        }
    }
}

impl Obstacle {
    /// Puts it where it is at time `t`, s; one that stands is left as it is.
    pub fn move_to(&mut self, t: f64) {
        let Some(motion) = &self.motion else { return };
        let (shift, velocity, there) = motion.course.at(t);
        self.aabb.centre = std::array::from_fn(|i| motion.home[i] + shift[i]);
        (self.velocity, self.away) = (if there { velocity } else { [0.0; 3] }, !there);
    }

    /// The boxes it sweeps over all time, each standing: one per way from place to place, or the belt's tunnel. One
    /// that stands is its own.
    pub fn swept(&self) -> Vec<Self> {
        let Some(motion) = &self.motion else { return vec![self.clone()] };
        let ways: Vec<[[f64; 3]; 2]> = match &motion.course {
            Course::Places { places, .. } if places.len() > 1 => places.windows(2).map(|w| [w[0].1, w[1].1]).collect(),
            Course::Places { places, .. } => places.iter().map(|p| [p.1; 2]).collect(),
            Course::Belt { velocity, length, .. } => {
                let speed = velocity.iter().map(|v| v * v).sum::<f64>().sqrt();
                vec![[[0.0; 3], velocity.map(|v| v / speed * length)]]
            }
        };
        ways.into_iter()
            .map(|[a, b]| Self {
                aabb: Aabb {
                    centre: std::array::from_fn(|i| motion.home[i] + 0.5 * (a[i] + b[i])),
                    size: std::array::from_fn(|i| self.aabb.size[i] + (b[i] - a[i]).abs()),
                },
                motion: None,
                velocity: [0.0; 3],
                away: false,
                ..self.clone()
            })
            .collect()
    }
}

/// How low the parts reach, m.
pub fn lowest(parts: &[Part]) -> f64 {
    let low = |part: &Part| match part.shape {
        Shape::Segment { to, width } => part.pos[2].min(to[2]) - 0.5 * width,
        _ => part.pos[2] - part.half_extent()[2],
    };
    parts.iter().map(low).fold(f64::INFINITY, f64::min)
}

/// The boxes among `parts` (as a machine draws them in its scene) whose id is one of `ids`: what
/// `Machine::collision_bodies` takes for the parts that move with the tool. A machine passes only the parts it needs:
/// drawing the whole scene every base step made the live check about three times as slow as the run without it.
/// A part that stands turned (`Part::rot`) gives the least box along the scene's axes round it; its `angle`, a lean of
/// thousandths of a radian where a box has one, is left out.
pub fn scene_boxes(parts: &[Part], ids: &[&str]) -> Vec<Aabb> {
    parts
        .iter()
        .filter(|part| ids.contains(&part.id))
        .filter_map(|part| match part.shape {
            Shape::Box { .. } => {
                let upright = Part { angle: 0.0, ..part.clone() };
                Some(Aabb { centre: part.pos, size: upright.half_extent().map(|h| 2.0 * h) })
            }
            _ => None,
        })
        .collect()
}

/// How the boxes of `scene_boxes` stand, one for one: each its own size and attitude (`Machine::collision_turns`).
pub fn scene_turns(parts: &[Part], ids: &[&str]) -> Vec<(V3, crate::draw::M3)> {
    let boxes = parts.iter().filter(|part| ids.contains(&part.id));
    boxes.filter_map(|p| if let Shape::Box { size } = p.shape { Some((size, p.rot)) } else { None }).collect()
}

/// The machine's own parts, for the check of them against each other (`Machine::own_parts`): its boxes, how each stands
/// (its own size and attitude, `Machine::collision_turns`; empty where all stand upright), and its capsules.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct OwnParts {
    pub boxes: Vec<Aabb>,
    pub turns: Vec<(V3, crate::draw::M3)>,
    /// Which of the boxes stand for a cylinder about their own y, whose side faces every way alike; empty where none does.
    pub round: Vec<bool>,
    pub capsules: Vec<Capsule>,
    /// Which body each part belongs to, the boxes first, and the pairs of bodies that touch by design: a joint, a guide, a
    /// weld. Parts of one body and of such a pair are not checked against each other. `None`: `Machine::connected_bodies`
    /// tells it.
    pub bodies: Option<(Vec<usize>, Vec<(usize, usize)>)>,
}

/// The bodies of a machine's drawn parts (`OwnParts::drawn`): the pairs that touch by design, and which body a part is of,
/// by the part and which one of its id it is (from 0).
pub type OwnBodies = (Vec<(usize, usize)>, fn(&Part, usize) -> Option<usize>);

impl OwnParts {
    /// Those of the drawn `parts` (but what is only to be seen) that `body` gives a body, by the part and which one of
    /// its id it is (from 0); `joints` the pairs of bodies that touch by design. A segment is a capsule as thick
    /// as it is wide, a cylinder a `round` box of its own size, a prism the box round it.
    pub fn drawn(
        parts: &[Part],
        joints: Vec<(usize, usize)>,
        mut body: impl FnMut(&Part, usize) -> Option<usize>,
    ) -> Self {
        let mut seen: Vec<(&str, usize)> = Vec::new();
        let (mut out, mut of_boxes, mut of_capsules) = (Self::default(), Vec::new(), Vec::new());
        for part in parts {
            let at = seen.iter().position(|(id, _)| *id == part.id).unwrap_or(seen.len());
            if at == seen.len() {
                seen.push((part.id, 0));
            }
            seen[at].1 += 1;
            let Some(on) = body(part, seen[at].1 - 1).filter(|_| !part.visual) else { continue };
            let axes = part.axes();
            let (centre, size, round) = match &part.shape {
                Shape::Segment { to, width } => {
                    out.capsules.push(Capsule { from: part.pos, to: *to, radius: 0.5 * width });
                    of_capsules.push(on);
                    continue;
                }
                Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => {
                    (part.pos, [2.0 * radius, *length, 2.0 * radius], true)
                }
                Shape::Box { size } => (part.pos, *size, false),
                Shape::Prism { outline, length } => {
                    let end =
                        |k: usize, pick: fn(f64, f64) -> f64, from: f64| outline.iter().map(|p| p[k]).fold(from, pick);
                    let low = [0, 1].map(|k| end(k, f64::min, f64::INFINITY));
                    let high = [0, 1].map(|k| end(k, f64::max, f64::NEG_INFINITY));
                    let across = |k: usize| crate::draw::scale(axes[2 * k], 0.5 * (low[k] + high[k]));
                    let centre = crate::draw::add(part.pos, crate::draw::add(across(0), across(1)));
                    (centre, [high[0] - low[0], *length, high[1] - low[1]], false)
                }
            };
            // The least box along the scene's axes round it.
            let extent = std::array::from_fn(|i| {
                let along = axes[1][i].abs();
                if round {
                    along * size[1] + size[0] * (1.0 - along * along).max(0.0).sqrt()
                } else {
                    (0..3).map(|k| axes[k][i].abs() * size[k]).sum()
                }
            });
            out.boxes.push(Aabb { centre, size: extent });
            out.turns.push((size, crate::draw::transpose(&axes)));
            out.round.push(round);
            of_boxes.push(on);
        }
        of_boxes.append(&mut of_capsules);
        out.bodies = Some((of_boxes, joints));
        out
    }

    /// The pairs of parts that belong together (`bodies`), by their places among the boxes followed by the capsules.
    pub fn joined(&self) -> Option<Vec<(usize, usize)>> {
        let (on, joints) = self.bodies.as_ref()?;
        let together = |a: usize, b: usize| a == b || joints.contains(&(a, b)) || joints.contains(&(b, a));
        let pairs = (0..on.len()).flat_map(|i| (i + 1..on.len()).map(move |j| (i, j)));
        Some(pairs.filter(|&(i, j)| together(on[i], on[j])).collect())
    }
}

/// The colour of the heat scale at a temperature rise of `heat` times the rated one: cold blue, yellow at half, red at
/// the rated rise, and magenta beyond it.
pub fn heat_color(heat: f32) -> [f32; 3] {
    const SCALE: [[f32; 3]; 3] = [[0.15, 0.3, 0.75], [0.95, 0.8, 0.1], [0.95, 0.1, 0.05]];
    if heat > 1.0 {
        return [0.9, 0.2, 0.9];
    }
    let at = 2.0 * heat.max(0.0);
    let (i, f) = if at < 1.0 { (0, at) } else { (1, at - 1.0) };
    std::array::from_fn(|c| SCALE[i][c] + (SCALE[i + 1][c] - SCALE[i][c]) * f)
}

/// The colour a 3D view draws a part in: where its warmth is computed (`Part::heat`) the heat scale in its place;
/// otherwise its own colour, shifted towards red by belt tension above pretension (`highlight` up to 1, at twice the
/// pretension) and towards blue below it (-1 at no tension).
pub fn part_color(color: [f32; 3], highlight: f32, heat: Option<f32>) -> [f32; 3] {
    if let Some(heat) = heat {
        return heat_color(heat);
    }
    let h = highlight.clamp(-1.0, 1.0);
    let (toward, amount) = if h >= 0.0 { ([1.0, 0.1, 0.1], h) } else { ([0.1, 0.3, 1.0], -h) };
    std::array::from_fn(|c| color[c] + (toward[c] - color[c]) * amount)
}

/// A point on a circle, for laying a belt path around a pulley. `turn` is in radians from +x.
pub fn on_circle(centre: [f64; 2], radius: f64, turn: f64) -> [f64; 2] {
    [centre[0] + radius * turn.cos(), centre[1] + radius * turn.sin()]
}

/// The colour of a belt strip at pretension; its highlight shifts it.
pub const BELT_COLOR: [f32; 3] = [0.08, 0.08, 0.09];

/// Draws a belt along a path in the x-z plane at depth `y`: one strip per path segment, and teeth
/// at a fixed spacing of belt length counted from the start of the path.
///
/// Start the path where the belt is clamped. Then the teeth sit at fixed places on the belt, and
/// when the path changes with the pose they travel along it and around the pulleys by themselves.
/// `shade(i)` is the highlight of the strip from point i to point i + 1.
pub fn belt(
    out: &mut Vec<Part>,
    path: &[[f64; 2]],
    y: f64,
    width: f64,
    tooth_spacing: f64,
    shade: impl Fn(usize) -> f32,
) {
    let along: Vec<f64> = std::iter::once(0.0)
        .chain(path.windows(2).scan(0.0, |sum, p| {
            *sum += (p[1][0] - p[0][0]).hypot(p[1][1] - p[0][1]);
            Some(*sum)
        }))
        .collect();
    belt_along(out, path, &along, y, width, tooth_spacing, shade);
}

/// `belt` with the belt length of each path point given (`along`, rising) rather than taken from the drawn path:
/// for a drawn path that is not the belt's length, e.g. a span drawn sagging larger than it is. Each tooth keeps its
/// place in belt length and sits on the drawn segment whose ends' belt lengths hold it, at the same share between them.
pub fn belt_along(
    out: &mut Vec<Part>,
    path: &[[f64; 2]],
    along: &[f64],
    y: f64,
    width: f64,
    tooth_spacing: f64,
    shade: impl Fn(usize) -> f32,
) {
    let points: Vec<V3> = path.iter().map(|p| [p[0], y, p[1]]).collect();
    belt_through(out, &points, along, &UPRIGHT, width, tooth_spacing, shade);
}

/// `belt_along` through points in space, for a belt whose wheels turn about the own y of `faces`. The teeth's places
/// count from the belt's length 0, also where the first point is further on: a belt drawn in several pieces keeps them.
pub fn belt_through(
    out: &mut Vec<Part>,
    points: &[V3],
    along: &[f64],
    faces: &M3,
    width: f64,
    tooth_spacing: f64,
    shade: impl Fn(usize) -> f32,
) {
    let (strip, tooth) = (BELT_COLOR, [0.75, 0.75, 0.7]);
    let first = along.first().map_or(0.0, |c| (c / tooth_spacing - 0.5).ceil());
    let mut next_tooth = (first + 0.5) * tooth_spacing;
    for (i, pair) in points.windows(2).enumerate() {
        let (a, b, (c0, c1)) = (pair[0], pair[1], (along[i], along[i + 1]));
        let way: V3 = std::array::from_fn(|k| b[k] - a[k]);
        if norm(way) < 1e-9 || c1 - c0 < 1e-9 {
            continue;
        }
        let part = Part::new("belt", Shape::Segment { to: b, width }, a, strip);
        out.push(part.facing(*faces).highlighted(shade(i)));
        let [x, front, z] = columns(faces);
        let angle = dot(way, z).atan2(dot(way, x));
        while next_tooth < c1 {
            // Painted across the belt, a hair over its back and its front edge: it is some 3 mm thick.
            let pos = add(mix(a, b, (next_tooth - c0) / (c1 - c0)), front.map(|v| -0.0002 * v));
            let mark = Part::new("belt-tooth", Shape::Box { size: [0.004, width, 0.0034] }, pos, tooth);
            out.push(mark.facing(*faces).turned(angle));
            next_tooth += tooth_spacing;
        }
    }
}

/// The id of a motor's housing in the scene (`drive_unit`): the k-th such part is motor k's, and the simulation
/// colours it by the warmth of that motor's winding.
pub const MOTOR_PART: &str = "motor";

/// Draws a motor with gearbox and belt pulley at `centre` (x, z), the pulley in the belt plane at depth `y` and the motor
/// behind it (`draw::motor`). A cross on the pulley turns with the pulley, `pulley_angle` from +x towards +z, a bar on the
/// motor's far end with its shaft, so that both speeds can be seen.
pub fn drive_unit(out: &mut Vec<Part>, centre: [f64; 2], y: f64, radius: f64, pulley_angle: f64, motor: Motor) {
    crate::draw::motor(out, motor, &UPRIGHT, [centre[0], y + 0.015, centre[1]]);
    let at = |depth: f64| [centre[0], y + depth, centre[1]];
    let spoke = |size, color| Part::new("pulley-spoke", Shape::Box { size }, at(-0.0151), color).turned(pulley_angle);
    out.extend([
        Part::new("pulley", Shape::Cylinder { radius, length: 0.03 }, at(0.0), [0.55, 0.55, 0.6]).turned(pulley_angle),
        spoke([1.8 * radius, 0.0006, 0.1 * radius], [0.95, 0.95, 0.95]),
        spoke([0.1 * radius, 0.0006, 1.8 * radius], [0.2, 0.2, 0.2]),
    ]);
}

/// Draws a free-running pulley with a bar that shows its rotation.
pub fn idler(out: &mut Vec<Part>, centre: [f64; 2], y: f64, radius: f64, angle: f64) {
    let bar = Shape::Box { size: [1.7 * radius, 0.0006, 0.12 * radius] };
    out.extend([
        Part::new("idler", Shape::Cylinder { radius, length: 0.03 }, [centre[0], y, centre[1]], [0.5, 0.5, 0.55])
            .turned(angle),
        Part::new("idler-bar", bar, [centre[0], y - 0.0151, centre[1]], [0.9, 0.9, 0.9]).turned(angle),
        // The axle it turns on, out behind it.
        Part::new(
            "idler-axle",
            Shape::Cylinder { radius: 0.3 * radius, length: 0.05 },
            [centre[0], y + 0.009, centre[1]],
            [0.7, 0.7, 0.74],
        )
        .seen(),
    ]);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand, halfway along where the ends' values are their means: pull 10, bending 40 towards y and 0 towards z, twist
    /// 30. At the edge towards y the normal stress is 10 + 40 = 50 and the shear 30: sqrt(50^2 + 3 x 30^2) = 72.111; at
    /// the other 10 - 40 = -30: sqrt(900 + 2700) = 60. In the middle only the pull is left, 10.
    #[test]
    fn the_equivalent_stress_over_a_section_by_hand() {
        let stress = Stress { size: [0.1; 2], round: true, ends: [[0.0, 60.0, -10.0, 30.0], [20.0, 20.0, 10.0, 30.0]] };
        for ([y, z], hand) in [([1.0, 0.0], 5200f64.sqrt()), ([-1.0, 0.0], 60.0), ([0.0, 0.0], 10.0)] {
            assert!((stress.at(0.5, y, z) - hand).abs() < 1e-12, "{} at {y}, {z}", stress.at(0.5, y, z));
        }
    }

    /// By hand: a 0.2 m cube at the origin and a 0.1 m cube at (0.4, 0.3, 0): 0.25 m apart in x (0.4 - 0.1 - 0.05),
    /// 0.15 m in y, overlapping in z, so 0.29155 m apart. Moved to (0.12, 0, 0.02) they overlap by 0.03 m in x, the
    /// least of 0.03, 0.1 and 0.1.
    /// By hand: a point at (0.02, 0, 0.01) inside a 0.1 m cube at the origin leaves it by the nearest face, x = 0.05,
    /// 0.03 m away (z = 0.05 is 0.04 away). A 0.02 m cube there leaves by 0.03 + 0.01 = 0.04 m.
    #[test]
    fn a_box_inside_another_is_as_deep_as_its_way_out() {
        let cube = Aabb { centre: [0.0; 3], size: [0.1; 3] };
        let (_, _, d) = cube.gap(&Aabb { centre: [0.02, 0.0, 0.01], size: [0.0; 3] });
        assert!((d + 0.03).abs() < 1e-12, "{d}");
        let (_, _, d) = cube.gap(&Aabb { centre: [0.02, 0.0, 0.01], size: [0.02; 3] });
        assert!((d + 0.04).abs() < 1e-12, "{d}");
    }

    #[test]
    fn gap_between_boxes_by_hand() {
        let big = Aabb { centre: [0.0; 3], size: [0.2; 3] };
        let (p, q, d) = big.gap(&Aabb { centre: [0.4, 0.3, 0.0], size: [0.1; 3] });
        assert!((d - (0.25f64.powi(2) + 0.15f64.powi(2)).sqrt()).abs() < 1e-12, "{d}");
        let near = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12);
        assert!(near(p, [0.1, 0.1, 0.0]) && near(q, [0.35, 0.25, 0.0]), "{p:?} {q:?}");
        let (_, _, d) = big.gap(&Aabb { centre: [0.12, 0.0, 0.02], size: [0.1; 3] });
        assert!((d + 0.03).abs() < 1e-12, "{d}");
    }

    /// By hand: a rod of radius 6 mm slanted at 45 degrees in the x-z plane, from (0, 0, 0) to (0.3, 0, 0.3), and a
    /// 0.1 m cube centred at (0.25, 0, 0.05). The cube's top edge nearest to the rod runs along y through
    /// (0.2, y, 0.1); the rod's line x = z is (0.2 - 0.1) / sqrt(2) = 70.711 mm from it, its nearest point (0.15, 0,
    /// 0.15) within the segment, so the clearance is 70.711 - 6 = 64.711 mm. The old box around the rod (0.312 m wide)
    /// overlapped the cube. Shifted to centre (0.15, 0, 0.1), the cube holds the rod's point (0.125, 0, 0.125), 25 mm
    /// inside its top face and its left face: the overlap is 25 + 6 = 31 mm deep.
    #[test]
    fn a_slanted_capsule_keeps_the_hand_calculated_clearance_to_a_box() {
        let rod = Capsule { from: [0.0; 3], to: [0.3, 0.0, 0.3], radius: 0.006 };
        let (p, q, d) = rod.gap(&Aabb { centre: [0.25, 0.0, 0.05], size: [0.1; 3] });
        assert!((d - (0.1 / 2f64.sqrt() - 0.006)).abs() < 1e-12, "{d}");
        let near = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9);
        let s = 0.006 / 2f64.sqrt();
        assert!(near(q, [0.2, 0.0, 0.1]) && near(p, [0.15 + s, 0.0, 0.15 - s]), "{p:?} {q:?}");
        let boxed = Aabb { centre: [0.15, 0.0, 0.15], size: [0.312, 0.012, 0.312] };
        assert!(boxed.gap(&Aabb { centre: [0.25, 0.0, 0.05], size: [0.1; 3] }).2 < 0.0);
        let (_, _, d) = rod.gap(&Aabb { centre: [0.15, 0.0, 0.1], size: [0.1; 3] });
        assert!((d + 0.031).abs() < 1e-12, "{d}");
    }

    #[test]
    fn belt_teeth_keep_their_place_on_the_belt_when_the_path_changes() {
        let teeth = |path: &[[f64; 2]]| {
            let mut parts = Vec::new();
            belt(&mut parts, path, 0.0, 0.02, 0.1, |_| 0.0);
            parts.into_iter().filter(|p| p.id == "belt-tooth").map(|p| p.pos).collect::<Vec<_>>()
        };
        // An L-shaped path of 1 m: 0.6 m right, then 0.4 m up. Ten teeth, 0.1 m apart.
        let before = teeth(&[[0.0, 0.0], [0.6, 0.0], [0.6, 0.4]]);
        assert_eq!(before.len(), 10);
        assert!((before[0][0] - 0.05).abs() < 1e-12 && (before[9][2] - 0.35).abs() < 1e-12);
        // The corner moves 0.1 m to the left: the same belt, one tooth more on the vertical part.
        let after = teeth(&[[0.0, 0.0], [0.5, 0.0], [0.5, 0.5]]);
        assert_eq!(after.len(), 10);
        assert_eq!(before.iter().filter(|p| p[2] > 0.0).count() + 1, after.iter().filter(|p| p[2] > 0.0).count());
    }

    #[test]
    fn belt_strips_carry_the_shade_of_their_section() {
        let mut parts = Vec::new();
        belt(&mut parts, &[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]], 0.0, 0.02, 10.0, |i| i as f32 * 0.5);
        let shades: Vec<f32> = parts.iter().filter(|p| p.id == "belt").map(|p| p.highlight).collect();
        assert_eq!(shades, vec![0.0, 0.5]);
    }
}
