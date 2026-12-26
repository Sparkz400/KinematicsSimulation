//! The stand under a machine as a structure of straight members (`[stand]`, `[[stand.node]]`, `[[stand.member]]`): the
//! stiffness and mass that `base` gives the machine to stand on, worked out from profiles instead of typed in, and the
//! stress in its members.
//!
//! Every member is an Euler-Bernoulli beam in space (12 coordinates: three moves and three turns at each end), cut in
//! two halves so that the middle, where its own weight bends it most, is a node too. Its bending in a plane is written
//! by the end turns against the chord, phi_i = theta_i - (v2 - v1) / L, whose flexibility is
//!
//!   L / (6 E I) [[2, -1], [-1, 2]] + diag(1 / k_1, 1 / k_2)
//!
//! with k_i the turning stiffness of the joint at that end (`stand.joint_stiffness_nm_rad`, infinite without it): the
//! screwed corner of a profile frame gives way, and is often softer than the profile. The machine is a rigid body bolted
//! to the nodes in `stand.carries`; the nodes between follow at rest (Guyan):
//!
//!   u = T q,   K = T^T K_n T,   M = T^T M_n T + M_machine
//!
//! q the machine's move and turn at its centre of mass. The stiffness is exact for loads through the machine, the lowest
//! frequency comes out a little high (the whole structure's is at least as low): `own_frequencies` has that.
//!
//! Shear lets a member give way further (Timoshenko): it turns both ends against the chord alike by 1 / (G A_v L) per
//! moment, added to all four entries of that flexibility, with the shear area of a rectangular hollow section, A h / (b + h)
//! (EN 1993-1-1, 6.2.6(3)), which for an aluminium profile with its many webs is an estimate.
//!
//! Buckling (`critical_factor`): the least factor on the members' compressions P at which the frame gives way, from
//! det(K - a K_g) = 0 with the geometric stiffness K_g of the cubic shape, P / 30 L [[36, 3 L, -36, 3 L], ...]: the whole
//! frame, whether it sways or its members bow.

use crate::catalog::{ALUMINIUM_E, ALUMINIUM_G, profile};
use crate::chain::{generalized_eigen, solve_in_place};
use serde::Deserialize;
use sim_core::{Config, ConfigError, MachineEntry};

/// Steel's Young's and shear modulus (EN 1993-1-1, 3.2.6), Pa, and density, kg/m3; aluminium's density (EN 1999-1-1).
const STEEL: (f64, f64, f64) = (2.1e11, 8.1e10, 7850.0);
const ALUMINIUM_DENSITY: f64 = 2700.0;

/// The six coordinates of a node or of the machine: three moves, three turns.
const SIX: usize = 6;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Node {
    id: String,
    at_m: [f64; 3],
    /// Bolted down: neither moves nor turns.
    #[serde(default)]
    fixed: bool,
    /// Standing on a foot: does not move, may turn.
    #[serde(default)]
    pinned: bool,
    /// What else sits there (a cabinet), kg.
    #[serde(default)]
    mass_kg: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Member {
    from: String,
    to: String,
    /// A profile of the catalogue, or
    profile: Option<String>,
    /// a rectangular tube: height, width and wall, mm.
    tube_mm: Option<[f64; 3]>,
    /// The tube's: "steel" (as without it) or "aluminium".
    material: Option<String>,
    /// Turned about its length from standing on edge.
    #[serde(default)]
    turn_deg: f64,
}

/// A cross-section with its material: second moments, section moduli and sizes for bending up (standing on edge) and
/// sideways.
#[derive(Debug, Clone, PartialEq)]
pub struct Section {
    /// The profile's name, or the tube's sizes.
    pub name: String,
    /// Else aluminium.
    pub steel: bool,
    pub e: f64,
    pub g: f64,
    pub area: f64,
    pub second_moment: [f64; 2],
    pub modulus: [f64; 2],
    pub torsion: f64,
    pub size: [f64; 2],
    pub mass_per_m: f64,
}

impl Section {
    /// A profile of the catalogue, standing on edge.
    pub fn of_profile(name: &str) -> Option<Self> {
        let p = profile(name)?;
        // About x a profile bends across y.
        let up = usize::from(p.second_moment[1] > p.second_moment[0]);
        Some(Self {
            name: p.name.into(),
            steel: false,
            e: ALUMINIUM_E,
            g: ALUMINIUM_G,
            area: p.area,
            second_moment: [p.second_moment[up], p.second_moment[1 - up]],
            modulus: [p.modulus[up], p.modulus[1 - up]],
            torsion: p.torsion,
            size: [p.size[1 - up], p.size[up]],
            mass_per_m: p.mass_per_m,
        })
    }

    /// A rectangular tube of height, width and wall `mm`, sharp corners; its torsion constant is Bredt's,
    /// 4 A_m^2 t / u_m over the wall's middle line.
    fn of_tube(mm: [f64; 3], steel: bool) -> Option<Self> {
        let [h, b, t] = mm.map(|v| v * 1e-3);
        if !(h > 0.0 && b > 0.0 && t > 0.0 && 2.0 * t < h.min(b)) {
            return None;
        }
        let (e, g, density) = if steel { STEEL } else { (ALUMINIUM_E, ALUMINIUM_G, ALUMINIUM_DENSITY) };
        let (hi, bi) = (h - 2.0 * t, b - 2.0 * t);
        let area = h * b - hi * bi;
        let second_moment = [(b * h.powi(3) - bi * hi.powi(3)) / 12.0, (h * b.powi(3) - hi * bi.powi(3)) / 12.0];
        let (hm, bm) = (h - t, b - t);
        Some(Self {
            name: format!("{}x{}x{} {}", mm[0], mm[1], mm[2], if steel { "steel" } else { "aluminium" }),
            steel,
            e,
            g,
            area,
            second_moment,
            modulus: [2.0 * second_moment[0] / h, 2.0 * second_moment[1] / b],
            torsion: 2.0 * (hm * bm).powi(2) * t / (hm + bm),
            size: [h, b],
            mass_per_m: density * area,
        })
    }

    /// A round bar or tube of outer and inner diameter `mm` (0: solid).
    fn of_round(mm: [f64; 2], steel: bool) -> Option<Self> {
        let [d, i] = mm.map(|v| v * 1e-3);
        if !(d > 0.0 && i >= 0.0 && i < d) {
            return None;
        }
        let (e, g, density) = if steel { STEEL } else { (ALUMINIUM_E, ALUMINIUM_G, ALUMINIUM_DENSITY) };
        let area = std::f64::consts::PI / 4.0 * (d * d - i * i);
        let second_moment = std::f64::consts::PI / 64.0 * (d.powi(4) - i.powi(4));
        Some(Self {
            name: format!("{}/{} {}", mm[0], mm[1], if steel { "steel" } else { "aluminium" }),
            steel,
            e,
            g,
            area,
            second_moment: [second_moment; 2],
            modulus: [2.0 * second_moment / d; 2],
            torsion: 2.0 * second_moment,
            size: [d; 2],
            mass_per_m: density * area,
        })
    }

    /// The section a table of the config names in one of the three ways; `whose` is the table's path.
    pub(crate) fn given(
        name: Option<&str>,
        tube_mm: Option<[f64; 3]>,
        round_mm: Option<[f64; 2]>,
        material: Option<&str>,
        whose: &str,
    ) -> Result<Self, ConfigError> {
        let invalid = |what: &str| ConfigError::Invalid(format!("{whose} ({what})"));
        let steel = match material {
            None | Some("steel") => true,
            Some("aluminium") => false,
            Some(other) => return Err(invalid(&format!("material \"{other}\""))),
        };
        match (name, tube_mm, round_mm) {
            (Some(name), None, None) if material.is_none() => {
                Self::of_profile(name).ok_or_else(|| ConfigError::Part("error-config-part-beam", name.into()))
            }
            (None, Some(mm), None) => Self::of_tube(mm, steel).ok_or_else(|| invalid("tube_mm")),
            (None, None, Some(mm)) => Self::of_round(mm, steel).ok_or_else(|| invalid("round_mm")),
            _ => Err(invalid("either profile or tube_mm")),
        }
    }

    /// What the shear in a plane works against: G times the walls that stand in that plane's direction.
    fn shear(&self, plane: usize) -> f64 {
        self.g * self.area * self.size[plane] / (self.size[0] + self.size[1])
    }
}

/// Half a member: between two nodes of the mesh.
struct Element {
    nodes: [usize; 2],
    member: usize,
    length: f64,
    /// Along the member, up (the way it stands on edge) and sideways, unit vectors.
    axes: [[f64; 3]; 3],
    /// The turning stiffness of the joint at each end, `None` where the member goes on.
    joints: [Option<f64>; 2],
}

/// What a member's stress is made of at one end of an element: for the axial force, the bending up and the bending
/// sideways a row over the machine's six coordinates and the share under the weight at rest, each already over the
/// section's area or modulus, so in Pa.
#[derive(Debug, Clone)]
struct StressAt {
    member: usize,
    rows: [[f64; SIX]; 3],
    rest: [f64; 3],
}

/// A mesh node's place and how it follows the machine's six coordinates (`rows`, one per coordinate of the node).
#[derive(Debug, Clone)]
struct Point {
    at: [f64; 3],
    rows: [[f64; SIX]; SIX],
}

/// The frame as the machine stands on it.
#[derive(Debug, Clone)]
pub struct Stand {
    /// The machine's centre of mass, which the six coordinates are about.
    pub centre: [f64; 3],
    /// Stiffness, mass and damping over the machine's three moves and three turns, row by row.
    pub stiffness: Vec<f64>,
    pub mass: Vec<f64>,
    pub damping: Vec<f64>,
    /// Without the machine, kg.
    pub weight: f64,
    /// Each member's section and length.
    pub members: Vec<(Section, f64)>,
    pub names: Vec<String>,
    points: Vec<Point>,
    /// The mesh nodes of each element with its member.
    lines: Vec<([usize; 2], usize)>,
    /// Each element's axis to its side (`axes`).
    pub sides: Vec<[f64; 3]>,
    stress: Vec<StressAt>,
    /// `ratings.stand_max_stress_pa`, where it is given.
    pub max_stress: Option<f64>,
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(v: [f64; 3]) -> [f64; 3] {
    let n = v.iter().map(|x| x * x).sum::<f64>().sqrt();
    v.map(|x| x / n)
}

/// A member's axes: along it, up and sideways. Up is the vertical (z) made square to it, for an upright member the y
/// axis; both turned by `turn` about its length.
fn axes(along: [f64; 3], turn: f64) -> [[f64; 3]; 3] {
    let e = unit(along);
    let up = if e[2].abs() > 0.999 { [0.0, 1.0, 0.0] } else { [0.0, 0.0, 1.0] };
    let side = unit(cross(e, up));
    let up = cross(side, e);
    let (s, c) = turn.sin_cos();
    let turned = std::array::from_fn(|k| c * up[k] + s * side[k]);
    [e, turned, cross(e, turned)]
}

/// How a node at `at` follows a rigid body turning about `centre`: its move is q + theta x (at - centre).
fn rigid(at: [f64; 3], centre: [f64; 3]) -> [[f64; SIX]; SIX] {
    let r: [f64; 3] = std::array::from_fn(|k| at[k] - centre[k]);
    let mut rows = [[0.0; SIX]; SIX];
    (0..SIX).for_each(|k| rows[k][k] = 1.0);
    for turn in 0..3 {
        let mut e = [0.0; 3];
        e[turn] = 1.0;
        let moved = cross(e, r);
        (0..3).for_each(|k| rows[k][3 + turn] = moved[k]);
    }
    rows
}

impl Element {
    /// The turning stiffness [k11, k12, k22] against the chord in a plane of the section (0: up, 1: sideways; see the
    /// module).
    fn turning(&self, s: &Section, plane: usize) -> [f64; 3] {
        let (l, ei) = (self.length, s.e * s.second_moment[plane]);
        let slip = 1.0 / (s.shear(plane) * l);
        let give = |k: Option<f64>| k.map_or(0.0, |k| 1.0 / k);
        let end = |k| l / (3.0 * ei) + slip + give(k);
        let (a, b, d) = (end(self.joints[0]), slip - l / (6.0 * ei), end(self.joints[1]));
        let det = a * d - b * b;
        [d / det, -b / det, a / det]
    }

    /// The element's rows from the 12 nodal coordinates to its own: elongation, twist and, for bending up and sideways,
    /// the two end turns against the chord. A turn about the sideways axis (e3 = e1 x e2) lifts the member up, one about
    /// the up axis turns it away from sideways.
    fn strains(&self) -> [[f64; 12]; 6] {
        let (l, [e1, e2, e3]) = (self.length, self.axes);
        let mut rows = [[0.0; 12]; 6];
        for k in 0..3 {
            (rows[0][k], rows[0][6 + k]) = (-e1[k], e1[k]);
            (rows[1][3 + k], rows[1][9 + k]) = (-e1[k], e1[k]);
            for end in 0..2 {
                // v' - chord, up: theta . e3 - (v2 - v1) . e2 / L; sideways: -theta . e2 - (v2 - v1) . e3 / L.
                rows[2 + end][3 + 6 * end + k] = e3[k];
                rows[4 + end][3 + 6 * end + k] = -e2[k];
                (rows[2 + end][k], rows[2 + end][6 + k]) = (e2[k] / l, -e2[k] / l);
                (rows[4 + end][k], rows[4 + end][6 + k]) = (e3[k] / l, -e3[k] / l);
            }
        }
        rows
    }

    /// The forces that go with `strains`: axial force, torque, and the end moments of the two bendings, for each of the 12
    /// nodal coordinates.
    fn forces(&self, s: &Section) -> [[f64; 12]; 6] {
        let (l, b) = (self.length, self.strains());
        let (up, side) = (self.turning(s, 0), self.turning(s, 1));
        std::array::from_fn(|r| {
            std::array::from_fn(|c| match r {
                0 => s.e * s.area / l * b[0][c],
                1 => s.g * s.torsion / l * b[1][c],
                2 => up[0] * b[2][c] + up[1] * b[3][c],
                3 => up[1] * b[2][c] + up[2] * b[3][c],
                4 => side[0] * b[4][c] + side[1] * b[5][c],
                _ => side[1] * b[4][c] + side[2] * b[5][c],
            })
        })
    }

    /// What a compression of 1 N takes from the element's stiffness: with v' the chord's slope c plus the bending against
    /// it, whose end turns are r, the work of the force is half of L c^2 + L / 30 (4 r1^2 - 2 r1 r2 + 4 r2^2). The end turns
    /// are the member's own, not its joints': r = L / (6 E I) [[2, -1], [-1, 2]] M.
    fn pressed(&self, s: &Section) -> [[f64; 12]; 12] {
        let (l, b, f) = (self.length, self.strains(), self.forces(s));
        let mut out = [[0.0; 12]; 12];
        for plane in 0..2 {
            let (row, give) = (2 + 2 * plane, l / (6.0 * s.e * s.second_moment[plane]));
            // The chord's slope: the moves in the bending's rows.
            let slope: [f64; 12] = std::array::from_fn(|k| if k % SIX < 3 { b[row][k] } else { 0.0 });
            let turns: [[f64; 12]; 2] =
                std::array::from_fn(|e| std::array::from_fn(|k| give * (2.0 * f[row + e][k] - f[row + 1 - e][k])));
            for i in 0..12 {
                for j in 0..12 {
                    let bent: f64 = (0..2).map(|e| turns[e][i] * (4.0 * turns[e][j] - turns[1 - e][j])).sum();
                    out[i][j] += l * slope[i] * slope[j] + l / 30.0 * bent;
                }
            }
        }
        out
    }

    /// The consistent mass matrix: the cubic shape's 156, 22 L, 54, 13 L over 420 in both planes, the linear shape's
    /// third and sixth along it and in twist.
    fn mass(&self, s: &Section) -> [[f64; 12]; 12] {
        let (l, m) = (self.length, s.mass_per_m * self.length);
        let polar = (s.second_moment[0] + s.second_moment[1]) / s.area;
        let mut own = [[0.0; 12]; 12];
        let mut put = |i: usize, j: usize, v: f64| (own[i][j], own[j][i]) = (v, v);
        for (at, scale) in [(0, m), (3, m * polar)] {
            put(at, at, scale / 3.0);
            put(at + 6, at + 6, scale / 3.0);
            put(at, at + 6, scale / 6.0);
        }
        // Up: (v, theta about sideways); sideways: (v, -theta about up).
        for (v, t, sign) in [(1, 5, 1.0), (2, 4, -1.0)] {
            let (w, u) = (v + 6, t + 6);
            for (i, j, c) in [
                (v, v, 156.0),
                (w, w, 156.0),
                (v, w, 54.0),
                (v, t, 22.0 * l * sign),
                (v, u, -13.0 * l * sign),
                (w, t, 13.0 * l * sign),
                (w, u, -22.0 * l * sign),
                (t, t, 4.0 * l * l),
                (u, u, 4.0 * l * l),
                (t, u, -3.0 * l * l),
            ] {
                put(i, j, m * c / 420.0);
            }
        }
        // Into the frame's axes: each triple turned by the element's.
        let turned = |i: usize, k: usize| self.axes[i % 3][k % 3] * f64::from(i / 3 == k / 3);
        let half: [[f64; 12]; 12] =
            std::array::from_fn(|i| std::array::from_fn(|c| (0..12).map(|j| own[i][j] * turned(j, c)).sum()));
        std::array::from_fn(|r| std::array::from_fn(|c| (0..12).map(|i| turned(i, r) * half[i][c]).sum()))
    }

    /// The element's own weight at its nodes: half of it at each end with the clamped beam's moments, +-q L^2 / 12.
    fn weight(&self, s: &Section, g: [f64; 3]) -> [f64; 12] {
        let (l, half) = (self.length, 0.5 * s.mass_per_m * self.length);
        let turn = cross(self.axes[0], g).map(|m| m * s.mass_per_m * l * l / 12.0);
        std::array::from_fn(|k| match k / 3 {
            0 | 2 => half * g[k % 3],
            1 => turn[k % 3],
            _ => -turn[k % 3],
        })
    }
}

pub(crate) fn list<T: serde::de::DeserializeOwned>(cfg: &Config, path: &str) -> Result<Vec<T>, ConfigError> {
    let items = cfg.array(path)?;
    let read = |(i, item): (usize, &toml::Value)| {
        // What serde says names the key, so the message can.
        item.clone().try_into().map_err(|e: toml::de::Error| {
            ConfigError::Invalid(format!("{path}[{i}] ({})", e.message().lines().next().unwrap_or("")))
        })
    };
    items.iter().enumerate().map(read).collect()
}

fn three(cfg: &Config, path: &str) -> Result<[f64; 3], ConfigError> {
    cfg.f64s(path)?.try_into().map_err(|_| ConfigError::Invalid(path.into()))
}

/// The structure before the machine is put on it.
/// The most nodes, and members, a stand may have: its matrices are full, and the work grows with the cube of their number.
const MOST: usize = 100;

struct Mesh {
    at: Vec<[f64; 3]>,
    held: Vec<[bool; SIX]>,
    extra: Vec<f64>,
    elements: Vec<Element>,
    sections: Vec<Section>,
    names: Vec<String>,
    carries: Vec<usize>,
}

impl Mesh {
    fn read(cfg: &Config) -> Result<Self, ConfigError> {
        let nodes: Vec<Node> = list(cfg, "stand.node")?;
        let members: Vec<Member> = list(cfg, "stand.member")?;
        let invalid = |what: String| ConfigError::Invalid(what);
        for (what, count) in [("stand.node", nodes.len()), ("stand.member", members.len())] {
            if count > MOST {
                return Err(invalid(format!("{what} ({count} > {MOST})")));
            }
        }
        for (i, n) in nodes.iter().enumerate() {
            let twice = nodes[..i].iter().any(|o| o.id == n.id || o.at_m == n.at_m);
            if twice || n.at_m.iter().any(|v| !v.is_finite()) || !(n.mass_kg >= 0.0) {
                return Err(invalid(format!("stand.node \"{}\"", n.id)));
            }
        }
        let find = |id: &str, whose: &str| {
            nodes.iter().position(|n| n.id == id).ok_or_else(|| invalid(format!("{whose} (no node \"{id}\")")))
        };
        let joint = match cfg.get("stand.joint_stiffness_nm_rad") {
            Ok(_) => Some(cfg.positive("stand.joint_stiffness_nm_rad")?),
            Err(_) => None,
        };
        let mut mesh = Self {
            at: nodes.iter().map(|n| n.at_m).collect(),
            held: nodes.iter().map(|n| std::array::from_fn(|k| n.fixed || (n.pinned && k < 3))).collect(),
            extra: nodes.iter().map(|n| n.mass_kg).collect(),
            elements: Vec::new(),
            sections: Vec::new(),
            names: Vec::new(),
            carries: Vec::new(),
        };
        for (i, m) in members.iter().enumerate() {
            let whose = format!("stand.member[{i}]");
            let (a, b) = (find(&m.from, &whose)?, find(&m.to, &whose)?);
            let section = Section::given(m.profile.as_deref(), m.tube_mm, None, m.material.as_deref(), &whose)?;
            if a == b || !m.turn_deg.is_finite() {
                return Err(invalid(whose));
            }
            let (from, to) = (mesh.at[a], mesh.at[b]);
            let along: [f64; 3] = std::array::from_fn(|k| to[k] - from[k]);
            let length = 0.5 * along.iter().map(|v| v * v).sum::<f64>().sqrt();
            let middle = mesh.at.len();
            mesh.at.push(std::array::from_fn(|k| 0.5 * (from[k] + to[k])));
            mesh.held.push([false; SIX]);
            mesh.extra.push(0.0);
            let axes = axes(along, m.turn_deg.to_radians());
            for (nodes, joints) in [([a, middle], [joint, None]), ([middle, b], [None, joint])] {
                mesh.elements.push(Element { nodes, member: i, length, axes, joints });
            }
            mesh.sections.push(section);
            mesh.names.push(format!("{} - {}", m.from, m.to));
        }
        let carries = cfg.array("stand.carries")?;
        for id in carries {
            let id = id.as_str().ok_or_else(|| ConfigError::Type("stand.carries".into()))?;
            let at = find(id, "stand.carries")?;
            if mesh.held[at].contains(&true) {
                return Err(invalid(format!("stand.carries (\"{id}\" is held to the floor)")));
            }
            mesh.carries.push(at);
        }
        if mesh.carries.is_empty() || mesh.elements.is_empty() {
            return Err(invalid("stand.carries".into()));
        }
        Ok(mesh)
    }

    /// The structure's stiffness and mass over all nodal coordinates, row by row, and its weight's forces.
    fn assemble(&self, g: [f64; 3]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let n = SIX * self.at.len();
        let (mut stiffness, mut mass, mut load) = (vec![0.0; n * n], vec![0.0; n * n], vec![0.0; n]);
        for e in &self.elements {
            let section = &self.sections[e.member];
            let (b, f, m, w) = (e.strains(), e.forces(section), e.mass(section), e.weight(section, g));
            let place = |k: usize| SIX * e.nodes[k / SIX] + k % SIX;
            for r in 0..12 {
                load[place(r)] += w[r];
                for c in 0..12 {
                    let at = place(r) * n + place(c);
                    stiffness[at] += (0..6).map(|k| b[k][r] * f[k][c]).sum::<f64>();
                    mass[at] += m[r][c];
                }
            }
        }
        for (i, extra) in self.extra.iter().enumerate() {
            for k in 0..3 {
                mass[(SIX * i + k) * (n + 1)] += extra;
                load[SIX * i + k] += extra * g[k];
            }
        }
        (stiffness, mass, load)
    }

    /// What the elements' compressions `force` take from the stiffness.
    fn pressed(&self, force: &[f64]) -> Vec<f64> {
        let n = SIX * self.at.len();
        let mut out = vec![0.0; n * n];
        for (e, p) in self.elements.iter().zip(force).filter(|(_, p)| **p > 0.0) {
            let g = e.pressed(&self.sections[e.member]);
            let place = |k: usize| SIX * e.nodes[k / SIX] + k % SIX;
            for r in 0..12 {
                (0..12).for_each(|c| out[place(r) * n + place(c)] += p * g[r][c]);
            }
        }
        out
    }

    /// How many coordinates the structure has with the machine on it as a rigid body about `centre` (its six, then the
    /// free ones), and a matrix over all nodal coordinates brought onto them.
    fn with_machine(&self, centre: [f64; 3]) -> (usize, impl Fn(&[f64]) -> Vec<f64>) {
        let n = SIX * self.at.len();
        let free: Vec<usize> =
            (0..n).filter(|&i| !self.held[i / SIX][i % SIX] && !self.carries.contains(&(i / SIX))).collect();
        let m = SIX + free.len();
        let mut t = vec![0.0; n * m];
        for &c in &self.carries {
            for (k, row) in rigid(self.at[c], centre).iter().enumerate() {
                t[(SIX * c + k) * m..(SIX * c + k) * m + SIX].copy_from_slice(row);
            }
        }
        free.iter().enumerate().for_each(|(j, &i)| t[i * m + SIX + j] = 1.0);
        let onto = move |a: &[f64]| {
            let mut half = vec![0.0; n * m];
            for r in 0..n {
                for k in (0..n).filter(|k| a[r * n + k] != 0.0) {
                    (0..m).for_each(|c| half[r * m + c] += a[r * n + k] * t[k * m + c]);
                }
            }
            let mut out = vec![0.0; m * m];
            for k in 0..n {
                for r in (0..m).filter(|r| t[k * m + r] != 0.0) {
                    (0..m).for_each(|c| out[r * m + c] += t[k * m + r] * half[k * m + c]);
                }
            }
            out
        };
        (m, onto)
    }
}

/// T^T A T for the n x n matrix `a` and the n rows `t` over the machine's six coordinates.
fn onto_machine(a: &[f64], t: &[[f64; SIX]]) -> Vec<f64> {
    let n = t.len();
    let mut out = vec![0.0; SIX * SIX];
    for (r, tr) in t.iter().enumerate() {
        for (c, tc) in t.iter().enumerate() {
            let v = a[r * n + c];
            if v == 0.0 {
                continue;
            }
            for i in 0..SIX {
                for j in 0..SIX {
                    out[i * SIX + j] += tr[i] * v * tc[j];
                }
            }
        }
    }
    // Exactly symmetric, as the solvers take it.
    for i in 0..SIX {
        for j in 0..i {
            let mean = 0.5 * (out[i * SIX + j] + out[j * SIX + i]);
            (out[i * SIX + j], out[j * SIX + i]) = (mean, mean);
        }
    }
    out
}

/// Whether a config describes a frame.
pub fn given(cfg: &Config) -> bool {
    cfg.get("stand.member").is_ok()
}

/// The damping matrix that gives every mode of `mass` and `stiffness` (n x n) the ratio `zeta`:
/// C = sum of 2 zeta w (M x)(M x)^T over the modes x, x^T M x = 1. `None` where the mass is not positive definite.
fn modal_damping(mass: &[f64], stiffness: &[f64], n: usize, zeta: f64) -> Option<Vec<f64>> {
    let mut out = vec![0.0; n * n];
    for (w2, x) in generalized_eigen(mass, stiffness, n)? {
        let mx: Vec<f64> = (0..n).map(|r| (0..n).map(|c| mass[r * n + c] * x[c]).sum()).collect();
        let c = 2.0 * zeta * w2.max(0.0).sqrt();
        for r in 0..n {
            (0..n).for_each(|k| out[r * n + k] += c * mx[r] * mx[k]);
        }
    }
    Some(out)
}

impl Stand {
    /// The frame of `cfg`, with gravity `g` in the frame's axes; `None` where it has none.
    pub fn of(cfg: &Config, g: [f64; 3]) -> Result<Option<Self>, ConfigError> {
        if !given(cfg) {
            return Ok(None);
        }
        let mesh = Mesh::read(cfg)?;
        let (stiffness, mass, load) = mesh.assemble(g);
        let centre = three(cfg, "stand.machine_centre_m")?;
        let machine = cfg.positive("stand.machine_mass_kg")?;
        let inertia = three(cfg, "stand.machine_inertia_kgm2")?;
        if inertia.iter().any(|v| !(*v > 0.0)) {
            return Err(ConfigError::Invalid("stand.machine_inertia_kgm2".into()));
        }
        let zeta = cfg.non_negative("stand.damping_ratio")?;

        // The free coordinates, solved for the machine's six unit moves and for the weight with the machine held.
        let n = SIX * mesh.at.len();
        let mut rows = vec![[0.0; SIX]; n];
        for &c in &mesh.carries {
            for (k, row) in rigid(mesh.at[c], centre).into_iter().enumerate() {
                rows[SIX * c + k] = row;
            }
        }
        let free: Vec<usize> =
            (0..n).filter(|&i| !mesh.held[i / SIX][i % SIX] && !mesh.carries.contains(&(i / SIX))).collect();
        let matrix: Vec<f64> =
            free.iter().flat_map(|&r| free.iter().map(move |&c| (r, c))).map(|(r, c)| stiffness[r * n + c]).collect();
        // A node held by nothing leaves a pivot of rounding size, which elimination takes for a very soft spring.
        let loose = |solved: &[f64]| solved.iter().any(|x| x.abs() > 1e3);
        let mechanism =
            || ConfigError::Invalid("stand.member (the frame is a mechanism: it can move without bending)".into());
        let solved = |mut rhs: Vec<f64>| -> Result<Vec<f64>, ConfigError> {
            let ok = free.is_empty() || solve_in_place(&mut matrix.clone(), &mut rhs);
            if ok && !loose(&rhs) { Ok(rhs) } else { Err(mechanism()) }
        };
        for q in 0..SIX {
            let push = free
                .iter()
                .map(|&r| {
                    -mesh
                        .carries
                        .iter()
                        .flat_map(|&c| SIX * c..SIX * (c + 1))
                        .map(|c| stiffness[r * n + c] * rows[c][q])
                        .sum::<f64>()
                })
                .collect();
            for (&i, x) in free.iter().zip(solved(push)?) {
                rows[i][q] = x;
            }
        }
        let mut hanging = vec![0.0; n];
        for (&i, x) in free.iter().zip(solved(free.iter().map(|&i| load[i]).collect())?) {
            hanging[i] = x;
        }

        let k6 = onto_machine(&stiffness, &rows);
        let mut m6 = onto_machine(&mass, &rows);
        for k in 0..SIX {
            m6[k * (SIX + 1)] += if k < 3 { machine } else { inertia[k - 3] };
        }
        let damping =
            modal_damping(&m6, &k6, SIX, zeta).ok_or_else(|| ConfigError::Invalid("stand.machine_mass_kg".into()))?;
        // At rest under the machine's weight and the frame's own.
        let mut rest: Vec<f64> = (0..SIX)
            .map(|q| (0..n).map(|i| rows[i][q] * load[i]).sum::<f64>() + if q < 3 { machine * g[q] } else { 0.0 })
            .collect();
        if !solve_in_place(&mut k6.clone(), &mut rest) || loose(&rest) {
            return Err(mechanism());
        }
        let still: Vec<f64> =
            (0..n).map(|i| hanging[i] + (0..SIX).map(|q| rows[i][q] * rest[q]).sum::<f64>()).collect();

        let mut stress = Vec::new();
        for e in &mesh.elements {
            let s = &mesh.sections[e.member];
            let (f, w) = (e.forces(s), e.weight(s, g));
            let place = |k: usize| SIX * e.nodes[k / SIX] + k % SIX;
            for end in 0..2 {
                // The moments at the ends less those the clamped element's own weight brings with it.
                let own = |axis: [f64; 3]| (0..3).map(|k| w[3 + 6 * end + k] * axis[k]).sum::<f64>();
                let parts = [
                    (0, s.area, 0.0),
                    (2 + end, s.modulus[0], own(e.axes[2])),
                    (4 + end, s.modulus[1], -own(e.axes[1])),
                ];
                stress.push(StressAt {
                    member: e.member,
                    rows: parts.map(|(r, over, _)| {
                        std::array::from_fn(|q| (0..12).map(|c| f[r][c] * rows[place(c)][q]).sum::<f64>() / over)
                    }),
                    rest: parts
                        .map(|(r, over, own)| ((0..12).map(|c| f[r][c] * still[place(c)]).sum::<f64>() - own) / over),
                });
            }
        }
        let lengths = |member: usize| mesh.elements.iter().filter(|e| e.member == member).map(|e| e.length).sum();
        let members: Vec<(Section, f64)> =
            mesh.sections.iter().cloned().enumerate().map(|(i, s)| (s, lengths(i))).collect();
        Ok(Some(Self {
            centre,
            stiffness: k6,
            mass: m6,
            damping,
            weight: members.iter().map(|(s, l)| s.mass_per_m * l).sum::<f64>() + mesh.extra.iter().sum::<f64>(),
            members,
            names: mesh.names,
            points: mesh
                .at
                .iter()
                .enumerate()
                .map(|(i, &at)| Point { at, rows: std::array::from_fn(|k| rows[SIX * i + k]) })
                .collect(),
            lines: mesh.elements.iter().map(|e| (e.nodes, e.member)).collect(),
            sides: mesh.elements.iter().map(|e| e.axes[2]).collect(),
            stress,
            max_stress: match cfg.get("ratings.stand_max_stress_pa") {
                Ok(_) => Some(cfg.positive("ratings.stand_max_stress_pa")?),
                Err(_) => None,
            },
        }))
    }

    /// The load at both ends of every element, the machine moved by `d` from where it rests: its member, the axial force (a
    /// pull positive) and the moments bending it up and sideways.
    pub fn ends(&self, d: &[f64; SIX]) -> Vec<(usize, f64, [f64; 2])> {
        let load = |at: &StressAt| {
            let s = &self.members[at.member].0;
            let of = |k: usize| at.rest[k] + at.rows[k].iter().zip(d).map(|(a, b)| a * b).sum::<f64>();
            (at.member, of(0) * s.area, [of(1) * s.modulus[0], of(2) * s.modulus[1]])
        };
        self.stress.iter().map(load).collect()
    }

    /// What each element (`lines`) carries at its two ends, Pa, the machine moved by `d`: the pull, and what bending adds at
    /// its upper edge and at the one towards its side (`axes`). The moments turn the element's ends against each other, so
    /// that a positive one pulls the upper edge at the start and presses it at the end.
    pub fn edges(&self, d: &[f64; SIX]) -> Vec<[[f64; 3]; 2]> {
        let load = |at: &StressAt| -> [f64; 3] {
            std::array::from_fn(|k| at.rest[k] + at.rows[k].iter().zip(d).map(|(a, b)| a * b).sum::<f64>())
        };
        let [start, end] = [0, 1].map(|k| self.stress.iter().skip(k).step_by(2).map(load));
        start.zip(end).map(|(a, [pull, up, side])| [a, [pull, -up, -side]]).collect()
    }

    /// The highest stress in each member, Pa, with the machine moved by `d` from where it rests: |N| / A + |M_up| / W_up
    /// + |M_side| / W_side, the corner that all three load alike, at both ends and in the middle.
    pub fn stresses(&self, d: &[f64; SIX]) -> Vec<f64> {
        let mut out = vec![0.0; self.members.len()];
        for at in &self.stress {
            let sum: f64 = at
                .rows
                .iter()
                .zip(&at.rest)
                .map(|(row, rest)| (rest + row.iter().zip(d).map(|(a, b)| a * b).sum::<f64>()).abs())
                .sum();
            out[at.member] = f64::max(out[at.member], sum);
        }
        out
    }

    pub fn highest_stress(&self, d: &[f64; SIX]) -> f64 {
        self.stresses(d).into_iter().fold(0.0, f64::max)
    }

    /// The frequencies of the machine on the frame, Hz, lowest first.
    pub fn frequencies(&self) -> Vec<f64> {
        let mut hz: Vec<f64> = generalized_eigen(&self.mass, &self.stiffness, SIX)
            .unwrap_or_default()
            .into_iter()
            .map(|(w2, _)| w2.max(0.0).sqrt() / std::f64::consts::TAU)
            .collect();
        hz.sort_by(f64::total_cmp);
        hz
    }

    /// The members as lines in the frame's coordinates, moved with the machine's `d`: from, to, the member's depth and
    /// which member.
    pub fn lines(&self, d: &[f64; SIX]) -> Vec<([f64; 3], [f64; 3], f64, usize)> {
        let place = |i: usize| -> [f64; 3] {
            let p = &self.points[i];
            std::array::from_fn(|k| p.at[k] + p.rows[k].iter().zip(d).map(|(a, b)| a * b).sum::<f64>())
        };
        self.lines.iter().map(|&([a, b], m)| (place(a), place(b), self.members[m].0.size[0], m)).collect()
    }
}

/// The structure's own lowest `count` frequencies with the machine on it as a rigid body, Hz: every node free to sway on its
/// own, which `Stand::frequencies` does not let it. Slower: an eigenvalue problem over all the nodes.
pub fn own_frequencies(cfg: &Config, count: usize) -> Result<Vec<f64>, ConfigError> {
    let mesh = Mesh::read(cfg)?;
    let (stiffness, mass, _) = mesh.assemble([0.0; 3]);
    let centre = three(cfg, "stand.machine_centre_m")?;
    let inertia = three(cfg, "stand.machine_inertia_kgm2")?;
    let (m, onto) = mesh.with_machine(centre);
    let (k, mut mass) = (onto(&stiffness), onto(&mass));
    let machine = cfg.positive("stand.machine_mass_kg")?;
    (0..SIX).for_each(|i| mass[i * (m + 1)] += if i < 3 { machine } else { inertia[i - 3] });
    let modes = generalized_eigen(&mass, &k, m).ok_or_else(|| ConfigError::Invalid("stand.machine_mass_kg".into()))?;
    let mut hz: Vec<f64> = modes.into_iter().map(|(w2, _)| w2.max(0.0).sqrt() / std::f64::consts::TAU).collect();
    hz.sort_by(f64::total_cmp);
    hz.truncate(count);
    Ok(hz)
}

/// The least factor on the elements' compressions `force` (N, two elements a member, in their order) at which the frame
/// buckles, the machine on it as a rigid body: infinite without any. The largest root 1 / a of K_g x = 1 / a K x by the
/// power method, which finds it for a positive definite K and a K_g without a negative root.
pub fn critical_factor(cfg: &Config, force: &[f64]) -> Result<f64, ConfigError> {
    if force.iter().any(|f| f.is_nan()) {
        return Ok(f64::NAN);
    }
    if force.iter().all(|f| *f <= 0.0) {
        return Ok(f64::INFINITY);
    }
    let mesh = Mesh::read(cfg)?;
    let (n, onto) = mesh.with_machine(three(cfg, "stand.machine_centre_m")?);
    let (mut l, pressed) = (onto(&mesh.assemble([0.0; 3]).0), onto(&mesh.pressed(force)));
    let mechanism = || ConfigError::Invalid("stand.member".into());
    // K = L L^T in place.
    for i in 0..n {
        for j in 0..=i {
            let s = l[i * n + j] - (0..j).map(|p| l[i * n + p] * l[j * n + p]).sum::<f64>();
            if i == j && !(s > 0.0) {
                return Err(mechanism());
            }
            l[i * n + j] = if i == j { s.sqrt() } else { s / l[j * n + j] };
        }
    }
    // Every shape is in the start: no two entries alike.
    let mut x: Vec<f64> = (0..n).map(|i| 1.0 + (i as f64 * 1.618).fract()).collect();
    let mut root = 0.0;
    for _ in 0..2000 {
        // y = L^-T x, z = L^-1 K_g y: one step of the symmetric problem, whose Rayleigh quotient is x . z / x . x.
        let mut y = x.clone();
        for i in (0..n).rev() {
            y[i] = (y[i] - (i + 1..n).map(|k| l[k * n + i] * y[k]).sum::<f64>()) / l[i * n + i];
        }
        let mut z: Vec<f64> = (0..n).map(|r| (0..n).map(|c| pressed[r * n + c] * y[c]).sum()).collect();
        for i in 0..n {
            z[i] = (z[i] - (0..i).map(|k| l[i * n + k] * z[k]).sum::<f64>()) / l[i * n + i];
        }
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
        let (next, size) = (dot(&x, &z) / dot(&x, &x), dot(&z, &z).sqrt());
        if !(size > 0.0) {
            return Ok(f64::INFINITY);
        }
        x = z.iter().map(|v| v / size).collect();
        let settled = (next - root).abs() <= 1e-9 * next;
        root = next;
        if settled {
            break;
        }
    }
    Ok(1.0 / root)
}

/// A table under a machine: four legs and a ring of rails at the top and one at the feet's knee height, all of one
/// profile. `size` is its length (x), width (y) and height, `top` the middle of its top, in the machine's coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    pub size: [f64; 3],
    pub top: [f64; 3],
    pub profile: String,
}

/// How high above the floor the lower ring of a `Table` runs, over its height.
const LOWER_RING: f64 = 0.15;

impl Table {
    /// Where a table for the machine stands without a place given: under the middle of its working range along x and y,
    /// its top at the lowest z.
    pub fn place(machine: &dyn sim_core::Machine) -> [f64; 3] {
        let of = |id: &str, value: &dyn Fn(&sim_core::AxisInfo) -> f64| {
            machine.axes().iter().find(|a| a.id == id && a.unit == "m").map_or(0.0, value)
        };
        let middle = |a: &sim_core::AxisInfo| 0.5 * (a.min + a.max);
        [of("x", &middle), of("y", &middle), of("z", &|a| a.min)]
    }

    /// `cfg` with the machine on this table (effects.base_compliance on): its mass and inertia as `[base]` has them, its
    /// centre of mass at `[base]`'s pivot. The corners are taken as stiff; `stand.joint_stiffness_nm_rad` makes them give.
    pub fn under(&self, entry: &MachineEntry, cfg: &Config) -> Result<Config, ConfigError> {
        let [l, w, h] = self.size;
        if [l, w, h].iter().any(|v| !(*v > 0.0 && v.is_finite())) {
            return Err(ConfigError::Invalid("stand".into()));
        }
        let mut out = cfg.clone();
        let corners = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)];
        let at = |(x, y): (f64, f64), z: f64| [self.top[0] + x * l, self.top[1] + y * w, z];
        let (top, floor) = (self.top[2], self.top[2] - h);
        let (mut nodes, mut members) = (Vec::new(), Vec::new());
        for (i, corner) in corners.into_iter().enumerate() {
            for (name, z) in [("foot", floor), ("knee", floor + LOWER_RING * h), ("top", top)] {
                let held = if name == "foot" { ", fixed = true" } else { "" };
                nodes.push(format!("{{ id = \"{name}{i}\", at_m = {:?}{held} }}", at(corner, z)));
            }
            let next = (i + 1) % 4;
            for (a, b) in [
                (format!("foot{i}"), format!("knee{i}")),
                (format!("knee{i}"), format!("top{i}")),
                (format!("knee{i}"), format!("knee{next}")),
                (format!("top{i}"), format!("top{next}")),
            ] {
                members.push(format!("{{ from = \"{a}\", to = \"{b}\", profile = {:?} }}", self.profile));
            }
        }
        let inertia: Vec<f64> =
            ["x", "y", "z"].iter().map(|a| cfg.f64(&format!("base.inertia_{a}_kgm2"))).collect::<Result<_, _>>()?;
        for line in [
            format!("stand.node = [{}]", nodes.join(", ")),
            format!("stand.member = [{}]", members.join(", ")),
            "stand.carries = [\"top0\", \"top1\", \"top2\", \"top3\"]".to_string(),
            format!("stand.machine_mass_kg = {:?}", cfg.f64("base.mass_kg")?),
            format!("stand.machine_centre_m = {:?}", cfg.f64s("base.pivot_m")?),
            format!("stand.machine_inertia_kgm2 = {inertia:?}"),
            "stand.damping_ratio = 0.02".to_string(),
            "effects.base_compliance = true".to_string(),
        ] {
            crate::set_config_text(entry, &mut out, &line)?;
        }
        Stand::of(&out, [0.0; 3])?;
        Ok(out)
    }
}

/// What a profile of the catalogue would do in place of the one the config has.
#[derive(Debug, Clone, PartialEq)]
pub struct Choice {
    pub name: String,
    /// Of the whole beam or stand, kg.
    pub weight: f64,
    /// The machine's lowest frequency on the stand, Hz.
    pub hz: Option<f64>,
    /// The beam's highest deflection in the cycle, m.
    pub deflection: Option<f64>,
    /// The highest stress, Pa: of a stand at rest, of a beam in the cycle.
    pub stress: f64,
    /// Whether it keeps the limits `[ratings]` gives; one that gives none is not judged.
    pub ok: bool,
}

/// `cfg` with the profile `name` in all the stand's members that are of a profile.
pub fn with_profile(entry: &MachineEntry, cfg: &Config, name: &str) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    let mut members = cfg.array("stand.member")?.clone();
    for member in members.iter_mut().filter_map(|m| m.as_table_mut()).filter(|m| m.contains_key("profile")) {
        member.insert("profile".into(), name.into());
    }
    crate::set_config(entry, &mut out, "stand.member", members.into())?;
    Ok(out)
}

/// Every profile of the catalogue in all the members that are of a profile, the lightest first.
pub fn stand_choices(entry: &MachineEntry, cfg: &Config) -> Result<Vec<Choice>, ConfigError> {
    let machine = (entry.build)(cfg)?;
    let pose = crate::sim::start_pose(cfg, machine.as_ref())?;
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(&pose, &mut state, &mut torque);
    let g = machine.frame_momentum(&state).map_or([0.0; 3], |f| f.gravity);
    if !given(cfg) {
        return Err(ConfigError::Missing("stand.member".into()));
    }
    let limit = |key: &str| cfg.f64(key).ok();
    let (least_hz, most_stress) = (limit("ratings.stand_min_frequency_hz"), limit("ratings.stand_max_stress_pa"));
    let mut out = Vec::new();
    for p in crate::catalog::profiles() {
        let Some(stand) = Stand::of(&with_profile(entry, cfg, p.name)?, g)? else { continue };
        let (hz, stress) = (stand.frequencies().first().copied(), stand.highest_stress(&[0.0; SIX]));
        let ok =
            least_hz.is_none_or(|least| hz.is_some_and(|hz| hz >= least)) && most_stress.is_none_or(|m| stress <= m);
        out.push(Choice { name: p.name.into(), weight: stand.weight, hz, deflection: None, stress, ok });
    }
    out.sort_by(|a, b| a.weight.total_cmp(&b.weight));
    Ok(out)
}

/// Every profile of the catalogue as the machine's beam, the lightest first, from one run of the config's cycle: its load
/// stays, so the deflection goes with 1 / I and the stress with 1 / W, plus the beam's own weight, q L^2 / 8. A softer
/// beam also swings slower and a heavier one longer; the cycle with the chosen profile tells.
pub fn beam_choices(entry: &MachineEntry, cfg: &Config) -> Result<Vec<Choice>, ConfigError> {
    let mut asked = cfg.clone();
    if cfg.get("effects.beam_vertical_mode").is_err() {
        return Err(ConfigError::Missing("beam".into()));
    }
    let on = |key: &str| cfg.bool(key).unwrap_or(false);
    if !on("effects.beam_vertical_mode") && !on("effects.beam_sag") {
        asked.set("effects.beam_vertical_mode", true.into())?;
    }
    // With a modulus of 1 m3 the signal of the stress is the bending moment; limits of nothing have both followed.
    for line in
        ["beam.section_modulus_m3 = 1.0", "ratings.beam_max_deflection_m = 1.0", "ratings.beam_max_stress_pa = 1.0"]
    {
        crate::set_config_text(entry, &mut asked, line)?;
    }
    let mut sim = crate::Sim::new(entry, &asked)?;
    let load = crate::analysis::analyse_cycle_with(&mut sim, false).map_err(|e| ConfigError::Invalid(e.key.into()))?;
    let peak = |check: &str| {
        load.checks.iter().find(|(c, _)| c.check == check).map(|(_, v)| *v).ok_or(ConfigError::Missing("beam".into()))
    };
    let (deflection, moment) = (peak("beam-deflection")?, peak("beam-stress")?);
    let (ei, own, span) =
        (cfg.positive("beam.bending_stiffness_nm2")?, cfg.positive("beam.mass_kg_m")?, cfg.positive("beam.span_m")?);
    let limit = |key: &str| cfg.f64(key).ok();
    let (most, most_stress) = (limit("ratings.beam_max_deflection_m"), limit("ratings.beam_max_stress_pa"));
    Ok(crate::catalog::profiles()
        .into_iter()
        .map(|p| {
            let (i, w) = p.upright();
            let deflection = deflection * ei / (ALUMINIUM_E * i);
            let stress = (moment + (p.mass_per_m - own) * crate::beam::G * span * span / 8.0) / w;
            let ok = most.is_none_or(|m| deflection <= m) && most_stress.is_none_or(|m| stress <= m);
            let weight = p.mass_per_m * span;
            Choice { name: p.name.into(), weight, hz: None, deflection: Some(deflection), stress, ok }
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    const DOWN: [f64; 3] = [0.0, 0.0, -9.80665];

    fn stand(text: &str) -> Result<Stand, ConfigError> {
        Stand::of(&Config::parse(text).unwrap(), DOWN).map(Option::unwrap)
    }

    /// A post clamped at the floor with the machine on its top.
    fn post(joint: &str, along: &str) -> String {
        format!(
            r#"
format_version = 1
[stand]
carries = ["top"]
machine_mass_kg = 20.0
machine_centre_m = {along}
machine_inertia_kgm2 = [1e-6, 1e-6, 1e-6]
damping_ratio = 0.02
{joint}
node = [{{ id = "floor", at_m = [0.0, 0.0, 0.0], fixed = true }}, {{ id = "top", at_m = {along} }}]
member = [{{ from = "floor", to = "top", tube_mm = [60.0, 60.0, 4.0] }}]
"#
        )
    }

    /// The steel tube 60 x 60 x 4 of 1.2 m by hand: A = 60^2 - 52^2 = 896 mm2, I = (60^4 - 52^4) / 12 = 470698.67 mm4,
    /// so EI = 98846.7 N m2 and 3 EI / L^3 = 171609 N/m sideways at the top held from nothing, 12 EI / L^3 at the top held
    /// from turning; EA / L = 1.568e8 N/m along it; Bredt's torsion constant 2 (56 x 56)^2 x 4 / 112 = 702464 mm4. A joint
    /// of k turns the top by F L / k more: 1 / K = L^3 / (3 EI) + L^2 / k. The shear of A / 2 = 448 mm2 adds L / (G A_v) =
    /// 1.2 / (8.1e10 * 4.48e-4) = 3.307e-8 m/N, half a per cent of the bending's 5.827e-6.
    #[test]
    fn a_post_gives_way_as_the_cantilever_by_hand() {
        let (l, ei) = (1.2_f64, 2.1e11 * 4.7069866667e-7);
        let f = stand(&post("", "[0.0, 0.0, 1.2]")).unwrap();
        let k = |i: usize, j: usize| f.stiffness[i * 6 + j];
        let close = |a: f64, b: f64| (a / b - 1.0).abs() < 1e-8;
        let shear = l / (8.1e10 * 4.48e-4);
        let held = 1.0 / (l.powi(3) / (12.0 * ei) + shear);
        assert!(close(k(0, 0), held) && close(k(1, 1), held), "{}", k(0, 0));
        assert!(close(k(2, 2), 2.1e11 * 8.96e-4 / l), "{}", k(2, 2));
        assert!(
            close(k(3, 3), ei / l + held * l * l / 4.0) && close(k(5, 5), 8.1e10 * 7.02464e-7 / l),
            "{} {}",
            k(3, 3),
            k(5, 5)
        );
        let give = |f: &Stand| {
            let mut x = vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            assert!(solve_in_place(&mut f.stiffness.clone(), &mut x));
            x[0]
        };
        assert!(close(give(&f), l.powi(3) / (3.0 * ei) + shear), "{}", 1.0 / give(&f));
        // With both ends' joints, of which the top's carries no moment under a force there.
        let soft = stand(&post("joint_stiffness_nm_rad = 2e4", "[0.0, 0.0, 1.2]")).unwrap();
        assert!(close(give(&soft), l.powi(3) / (3.0 * ei) + shear + l * l / 2e4), "{}", 1.0 / give(&soft));
    }

    /// The same post pressed by 1000 N, its top free to sway: pi^2 EI / (4 L^2) = 169.4 kN, a factor of 169.4 (the two
    /// elements are 0.05 % above it, the shear 1 / (1 + 169.4 / 36288) = 0.5 % below). With a joint of 2e4 N m/rad at the foot
    /// u tan u = k L / EI = 0.24280, u = 0.4735, P = u^2 EI / L^2 = 15.39 kN.
    #[test]
    fn a_post_buckles_at_eulers_load() {
        let factor = |more: &str| {
            critical_factor(&Config::parse(&post(more, "[0.0, 0.0, 1.2]")).unwrap(), &[1000.0, 1000.0]).unwrap()
        };
        assert!((factor("") / 169.4 - 1.0).abs() < 6e-3, "{}", factor(""));
        let soft = factor("joint_stiffness_nm_rad = 2e4");
        assert!((soft / 15.39 - 1.0).abs() < 3e-3, "{soft}");
        let cfg = Config::parse(&post("", "[0.0, 0.0, 1.2]")).unwrap();
        assert_eq!(critical_factor(&cfg, &[0.0, 0.0]).unwrap(), f64::INFINITY);
        // Under its own weight and 20 kg the lower element carries 20 + 3/4 * 8.44 kg: pressed, not pulled.
        let f = stand(&post("", "[0.0, 0.0, 1.2]")).unwrap();
        let foot = f.ends(&[0.0; 6])[0].1;
        assert!(foot < 0.0 && (-foot / (9.80665 * (20.0 + 0.75 * 8.4403)) - 1.0).abs() < 1e-3, "{foot}");
    }

    /// With 20 kg on top, near the exact cantilever's with a tip mass (`beam::cantilever_first_frequency`) with the shear
    /// that the tip mass alone causes, and the whole structure's own frequency nearer still.
    #[test]
    fn a_post_with_a_machine_on_top_sways_at_the_textbook_frequency() {
        let text = post("", "[0.0, 0.0, 1.2]");
        let f = stand(&text).unwrap();
        let ei = 2.1e11 * 4.7069866667e-7;
        let exact = crate::beam::cantilever_first_frequency(ei, f.weight, 20.0, 0.0, 1.2) / std::f64::consts::TAU;
        let (reduced, own) = (f.frequencies()[0], own_frequencies(&Config::parse(&text).unwrap(), 2).unwrap());
        assert!((f.weight - 7850.0 * 8.96e-4 * 1.2).abs() < 1e-9);
        // Shear makes the top 3 EI / (G A_v L^2) = 0.5675 % softer, the frequency half of that lower.
        let exact = exact / (1.0 + 3.0 * ei / (8.1e10 * 4.48e-4 * 1.44)).sqrt();
        assert!((-2e-4..2e-3).contains(&(reduced / exact - 1.0)), "{reduced} {exact}");
        assert!((-2e-4..4e-4).contains(&(own[0] / exact - 1.0)), "{own:?} {exact}");
    }

    /// A lying arm with 20 kg at its end and its own 8.44 kg over 1.2 m: at the clamp M = m g L + q L^2 / 2, W = 2 I / h =
    /// 15689.96 mm3; the machine pushed down by d more adds 3 EI / L^2 d (its end free to turn), less for the shear.
    #[test]
    fn a_lying_arm_is_stressed_as_by_hand() {
        let f = stand(&post("", "[1.2, 0.0, 0.0]")).unwrap();
        let (l, g, w) = (1.2, 9.80665, 2.0 * 4.7069866667e-7 / 0.06);
        let rest = (20.0 * g * l + 7850.0 * 8.96e-4 * g * l * l / 2.0) / w;
        let still = f.highest_stress(&[0.0; 6]);
        assert!((still / rest - 1.0).abs() < 1e-6, "{still} {rest}");
        let ei = 2.1e11 * 4.7069866667e-7;
        // The force for it: d = F (L^3 / (3 EI) + L / (G A_v)); its end turns by F L^2 / (2 EI) about y (down along -z is a
        // positive turn about y).
        let force = 1e-3 / (l * l * l / (3.0 * ei) + l / (8.1e10 * 4.48e-4));
        let pushed = f.highest_stress(&[0.0, 0.0, -1e-3, 0.0, force * l * l / (2.0 * ei), 0.0]);
        assert!((pushed / (rest + force * l / w) - 1.0).abs() < 1e-6, "{pushed}");
        // Along it, an element to its middle and one from there: at the clamp the upper edge is pulled by all of that, in
        // the middle by (m g L / 2 + q L^2 / 8) / W from both sides, at the free end by nothing.
        let half = (20.0 * g * l / 2.0 + 7850.0 * 8.96e-4 * g * l * l / 8.0) / w;
        let upper = f.edges(&[0.0; 6]).concat();
        for ([pull, up, side], hand) in upper.iter().zip([rest, half, half, 0.0]) {
            assert!((up - hand).abs().max(pull.abs()).max(side.abs()) < 1e-6 * rest, "{upper:?}");
        }
    }

    /// A beam of item 8 80x40 (101.19 cm4 on edge, 25.29 cm3, 2.53 kg/m or so) on two feet: flat it bends as its other
    /// axis, a quarter turn laid on the corner of nothing else; and what cannot stand is refused.
    #[test]
    fn a_profile_stands_on_edge_and_a_loose_frame_is_refused() {
        let beam = |turn: &str, end: &str| {
            stand(&format!(
                r#"
format_version = 1
[stand]
carries = ["middle"]
machine_mass_kg = 15.0
machine_centre_m = [0.65, 0.0, 0.0]
machine_inertia_kgm2 = [1.0, 1.0, 1.0]
damping_ratio = 0.02
node = [
  {{ id = "left", at_m = [0.0, 0.0, 0.0], fixed = true }},
  {{ id = "middle", at_m = [0.65, 0.0, 0.0] }},
  {{ id = "right", at_m = [1.3, 0.0, 0.0], {end} }},
]
member = [
  {{ from = "left", to = "middle", profile = "8 80x40"{turn} }},
  {{ from = "middle", to = "right", profile = "8 80x40"{turn} }},
]
"#
            ))
        };
        let p = profile("8 80x40").unwrap();
        // Each half gives L^3 / (12 EI) + L / (G A_v), A_v the walls along the bending.
        let along = |i: f64, h: f64| {
            let walls = ALUMINIUM_G * p.area * h / (p.size[0] + p.size[1]);
            2.0 / (0.65_f64.powi(3) / (12.0 * ALUMINIUM_E * i) + 0.65 / walls)
        };
        let edge = beam("", "fixed = true").unwrap();
        assert!((edge.stiffness[14] / along(p.second_moment[0].max(p.second_moment[1]), 0.08) - 1.0).abs() < 1e-9);
        let flat = beam(", turn_deg = 90.0", "fixed = true").unwrap();
        assert!((flat.stiffness[14] / along(p.second_moment[0].min(p.second_moment[1]), 0.04) - 1.0).abs() < 1e-9);
        assert!(beam("", "pinned = true").is_ok() && beam(", turn = 3.0", "fixed = true").is_err());
        // Nothing holds the frame of posts without a floor.
        let loose = post("", "[0.0, 0.0, 1.2]").replace(", fixed = true", "");
        assert!(matches!(stand(&loose), Err(ConfigError::Invalid(what)) if what.contains("mechanism")));
    }

    /// The damping matrix gives each mode its ratio: x^T C x = 2 zeta w for x^T M x = 1.
    #[test]
    fn every_mode_is_damped_by_its_ratio() {
        let f = stand(&post("", "[0.0, 0.0, 1.2]")).unwrap();
        for (w2, x) in generalized_eigen(&f.mass, &f.stiffness, 6).unwrap() {
            let c: f64 =
                (0..6).flat_map(|i| (0..6).map(move |j| (i, j))).map(|(i, j)| x[i] * f.damping[6 * i + j] * x[j]).sum();
            assert!((c / (2.0 * 0.02 * w2.sqrt()) - 1.0).abs() < 1e-6, "{c}");
        }
    }
}
