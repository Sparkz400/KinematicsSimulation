//! What stands round the machine, each to be switched on (`Surroundings`): a factory hall, a control cabinet, a guard fence
//! at the distance the safety study worked out, and a person to see the size by. All of it is only to be seen: it stands
//! clear of all the machine reaches, is no obstacle to it and is not picked, measured or cut. The sizes are those of common
//! products, drawn, not computed [estimate].

use crate::marks::Annotation;
use crate::person;
use crate::solid::{Solid, bevelled, extruded, round_bar};
use crate::*;
use bevy::light::NotShadowCaster;
use sim_app::search_views::ViewJob;
use std::f32::consts::PI;

/// Which of them are shown; kept in the settings.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Surroundings {
    pub hall: bool,
    pub cabinet: bool,
    pub fence: bool,
    pub person: bool,
}

impl Surroundings {
    /// Their names in the settings and for the developer's hooks, in the order of `flags`.
    pub const NAMES: [&str; 4] = ["hall", "cabinet", "fence", "person"];

    pub fn flags(&mut self) -> [&mut bool; 4] {
        [&mut self.hall, &mut self.cabinet, &mut self.fence, &mut self.person]
    }

    /// Those named in `words`, separated by commas; other words are left out.
    pub fn named(words: &str) -> Self {
        let mut all = Self::default();
        for (flag, name) in all.flags().into_iter().zip(Self::NAMES) {
            *flag = words.split(',').any(|w| w.trim() == name);
        }
        all
    }

    pub fn names(mut self) -> String {
        let shown = self.flags().into_iter().zip(Self::NAMES).filter(|(on, _)| **on);
        shown.map(|(_, name)| name).collect::<Vec<_>>().join(",")
    }
}

/// Part of the surroundings; of the hall's walls and its roof, the plane beyond which the camera sees through it.
#[derive(Component)]
pub struct Around(Option<Vec4>);

/// What a piece is made of.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Look {
    /// Painted sheet or steel: its colour and roughness.
    Paint([f32; 3], f32),
    Zinc,
    Glow([f32; 3], f32),
    /// The wire mesh of the fence, seen from the machine's side and from outside, where it is in the way.
    Wire(bool),
    /// The colours of its vertices.
    Cloth,
}

/// A piece: what it is made of, its mesh, and the plane beyond which it is not in the way (`Around`).
type Piece = (Look, Solid, Option<Vec4>);

/// The box round all the machine reaches, its stand included, its floor and how far the fence stands from it (none
/// where none is shown).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Room {
    pub low: Vec3,
    pub high: Vec3,
    pub fence: Option<f32>,
}

impl Room {
    /// Out to where the fence stands, or to a gangway's 0.8 m round the machine without one: nothing else is nearer.
    fn clear(&self) -> (Vec2, Vec2) {
        let out = Vec2::splat(self.fence.unwrap_or(0.8).max(0.5));
        (self.low.xz() - out, self.high.xz() + out)
    }

    /// Where the cabinet stands (its box, m): behind the machine to its left, out of the view from the front.
    pub fn cabinet(&self) -> (Vec3, Vec3) {
        let (low, _) = self.clear();
        let from = Vec3::new(low.x, self.low.y, low.y - 0.25 - CABINET.z);
        (from, from + CABINET)
    }

    /// Where the person stands: at the right of the machine, in front of its middle.
    pub fn person(&self) -> Vec3 {
        let (low, high) = self.clear();
        Vec3::new(high.x + 0.35, self.low.y, 0.35 * low.y + 0.65 * high.y)
    }

    /// The hall's inside: a gangway round all of it, whole metres, 6 m high at least.
    pub fn hall(&self) -> (Vec3, Vec3) {
        let (low, high) = self.clear();
        let wide = (high - low + 7.0).max(Vec2::new(13.0, 11.0)).ceil() / 2.0;
        let middle = (low + high) / 2.0;
        let up = (self.high.y - self.low.y + 2.5).max(6.0).ceil();
        let at = |s: f32| Vec3::new(middle.x + s * wide.x, self.low.y, middle.y + s * wide.y);
        (at(-1.0), at(1.0) + Vec3::Y * up)
    }
}

/// A cabinet 800 mm wide, 500 mm deep and 2 m high on its plinth of 100 mm.
const CABINET: Vec3 = Vec3::new(0.8, 2.1, 0.5);
/// The fence's height, m.
const FENCE: f32 = 2.0;

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::from_xyz(x, y, z)
}

fn block(size: [f32; 3], place: [f32; 3]) -> Solid {
    let size = Vec3::from(size);
    bevelled(size, (0.1 * size.min_element()).min(0.004)).moved(at(place[0], place[1], place[2]))
}

/// All of `parts` as one.
fn all(parts: impl IntoIterator<Item = Solid>) -> Solid {
    let mut whole = Solid::new(Vec3::Y);
    parts.into_iter().for_each(|p| whole.add(&p, Transform::IDENTITY));
    whole
}

/// A control cabinet, its front towards +z, its low back left corner at the origin.
fn cabinet() -> Vec<Piece> {
    let (w, h, d) = (CABINET.x, CABINET.y, CABINET.z);
    let grey = Look::Paint([0.68, 0.69, 0.68], 0.45);
    let dark = Look::Paint([0.05, 0.05, 0.055], 0.5);
    let round = |r: f32, long: f32, x: f32, y: f32, z: f32| {
        round_bar(r, long, 0.15 * r).moved(at(x, y, z).with_rotation(Quat::from_rotation_x(PI / 2.0)))
    };
    let body = all([
        block([w, h - 0.1, d - 0.02], [w / 2.0, 0.1 + (h - 0.1) / 2.0, (d - 0.02) / 2.0]),
        // The door, a gap round it.
        block([w - 0.012, h - 0.112, 0.022], [w / 2.0, 0.1 + (h - 0.1) / 2.0, d - 0.006]),
    ]);
    // The seam round the door, the plinth, the fans' grilles with their blades, the hinges.
    let grille = |y: f32| {
        let blades =
            (0..9).map(move |i| block([0.22, 0.012, 0.01], [w / 2.0, y - 0.096 + 0.024 * i as f32, d + 0.012]));
        blades.chain([block([0.255, 0.255, 0.008], [w / 2.0, y, d + 0.008])])
    };
    let trim = all([
        block([w - 0.002, h - 0.102, 0.006], [w / 2.0, 0.1 + (h - 0.1) / 2.0, d - 0.018]),
        block([w - 0.01, 0.1, d - 0.03], [w / 2.0, 0.05, (d - 0.03) / 2.0]),
    ]
    .into_iter()
    .chain(grille(0.42))
    .chain(grille(1.78))
    .chain([0.35, 1.1, 1.85].map(|y| block([0.014, 0.09, 0.026], [0.008, y, d + 0.002]))));
    // The handle in its trough, the eyebolts on top.
    let zinc = all([
        block([0.03, 0.17, 0.02], [w - 0.055, 1.12, d + 0.014]),
        block([0.022, 0.11, 0.018], [w - 0.055, 1.13, d + 0.03]),
    ]
    .into_iter()
    .chain([(0.06, 0.06), (w - 0.06, 0.06), (0.06, d - 0.08), (w - 0.06, d - 0.08)].map(|(x, z)| {
        let ring =
            solid::bent_arrow(0.016, 0.005, 6.2).moved(Transform::from_rotation(Quat::from_rotation_x(PI / 2.0)));
        all([round_bar(0.012, 0.02, 0.001), ring.moved(at(0.0, 0.024, 0.0))]).moved(at(x, h + 0.01, z))
    })));
    // The main switch, the lamps and the light on top, which stands at green.
    let mut pieces = vec![
        (grey, body, None),
        (dark, trim, None),
        (Look::Zinc, zinc, None),
        (Look::Paint([0.95, 0.72, 0.02], 0.4), block([0.07, 0.07, 0.006], [0.62, 1.5, d + 0.007]), None),
        (
            Look::Paint([0.75, 0.02, 0.02], 0.35),
            all([round(0.026, 0.02, 0.62, 1.5, d + 0.02), block([0.013, 0.05, 0.016], [0.62, 1.5, d + 0.036])]),
            None,
        ),
        (Look::Paint([0.95, 0.96, 0.96], 0.5), block([0.16, 0.05, 0.002], [0.2, 1.58, d + 0.006]), None),
        (dark, all([(0.16), (0.21), (0.26)].map(|x| round(0.015, 0.008, x, 1.5, d + 0.008))), None),
        (Look::Glow([0.05, 1.0, 0.2], 3.0), round(0.011, 0.012, 0.16, 1.5, d + 0.014), None),
        (Look::Paint([0.85, 0.87, 0.88], 0.3), round(0.011, 0.012, 0.21, 1.5, d + 0.014), None),
        (Look::Paint([0.1, 0.2, 0.7], 0.3), round(0.011, 0.012, 0.26, 1.5, d + 0.014), None),
        (
            dark,
            all([
                round_bar(0.03, 0.012, 0.002).moved(at(0.1, h + 0.006, d / 2.0)),
                round_bar(0.01, 0.12, 0.001).moved(at(0.1, h + 0.07, d / 2.0)),
                round_bar(0.028, 0.02, 0.002).moved(at(0.1, h + 0.14, d / 2.0)),
                round_bar(0.028, 0.016, 0.003).moved(at(0.1, h + 0.315, d / 2.0)),
            ]),
            None,
        ),
    ];
    let lamps = [
        Look::Glow([0.05, 1.0, 0.25], 4.0),
        Look::Paint([0.9, 0.45, 0.02], 0.25),
        Look::Paint([0.7, 0.03, 0.02], 0.25),
    ];
    pieces.extend(lamps.into_iter().enumerate().map(|(i, look)| {
        (look, round_bar(0.027, 0.051, 0.002).moved(at(0.1, h + 0.178 + 0.052 * i as f32, d / 2.0)), None)
    }));
    pieces
}

/// A guard fence round a room from `low` to `high` on the floor at `floor`: posts on their plates, panels of welded wire in
/// frames, 10 cm off the floor, and in front a door with its switch.
fn fence(low: Vec2, high: Vec2, floor: f32) -> Vec<Piece> {
    let (mut posts, mut feet, mut frames) = (Vec::new(), Vec::new(), Vec::new());
    let (mut near, mut far) = (Solid::new(Vec3::Y), Solid::new(Vec3::Y));
    let mut door = Vec::new();
    // The sides in turn, each with the machine at its left.
    let corners = [Vec2::new(low.x, high.y), high, Vec2::new(high.x, low.y), low];
    for (i, from) in corners.into_iter().enumerate() {
        let to = corners[(i + 1) % 4];
        let (along, long) = ((to - from).normalize(), from.distance(to));
        let count = (long / 1.5).ceil().max(1.0) as usize;
        let (step, turn) = (long / count as f32, Quat::from_rotation_y(-along.y.atan2(along.x)));
        // A place on this side: how far along it, how high, how far out.
        let place = |x: f32, y: f32, out: f32| {
            let p = from + along * x + Vec2::new(-along.y, along.x) * out;
            Transform::from_xyz(p.x, floor + y, p.y).with_rotation(turn)
        };
        for k in 0..count {
            let x = k as f32 * step;
            posts.push(bevelled(Vec3::new(0.06, FENCE, 0.06), 0.004).moved(place(x, FENCE / 2.0, 0.0)));
            feet.push(bevelled(Vec3::new(0.12, 0.008, 0.16), 0.001).moved(place(x, 0.004, 0.0)));
            for out in [-0.06, 0.06] {
                feet.push(round_bar(0.008, 0.016, 0.002).moved(place(x, 0.016, out)));
            }
            let (wide, tall) = (step - 0.09, FENCE - 0.12);
            let bar = |size: [f32; 3], x: f32, y: f32| bevelled(Vec3::from(size), 0.002).moved(place(x, y, 0.0));
            let (mid, up) = (x + step / 2.0, 0.1 + tall / 2.0);
            for s in [-0.5, 0.5] {
                frames.push(bar([0.02, tall, 0.02], mid + s * (wide - 0.02), up));
                frames.push(bar([wide, 0.02, 0.02], mid, up + s * (tall - 0.02)));
                frames.push(bar([0.05, 0.03, 0.012], mid + s * (wide + 0.03), up + 0.7));
                frames.push(bar([0.05, 0.03, 0.012], mid + s * (wide + 0.03), up - 0.7));
            }
            let corner = |a: f32, b: f32| place(mid + a * wide / 2.0, up + b * tall / 2.0, 0.0).translation;
            let (a, b, c, d) = (corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0));
            let size = Vec2::new(wide, tall);
            near.pane([a, b, c, d], size);
            far.pane([b, a, d, c], size);
            // The door is the middle panel of the front.
            if i == 0 && k == count / 2 {
                door.push(bevelled(Vec3::new(0.05, 0.16, 0.05), 0.004).moved(place(x + 0.02, 1.05, 0.05)));
                door.push(bevelled(Vec3::new(0.03, 0.22, 0.03), 0.004).moved(place(x + 0.09, 1.05, 0.04)));
            }
        }
    }
    vec![
        (Look::Paint([0.93, 0.62, 0.02], 0.4), all(posts), None),
        (Look::Zinc, all(feet), None),
        (Look::Paint([0.03, 0.03, 0.035], 0.5), all(frames), None),
        (Look::Wire(false), near, None),
        (Look::Wire(true), far, None),
        (Look::Paint([0.75, 0.03, 0.02], 0.4), all(door), None),
    ]
}

/// The hall from `low` to `high`: walls of ribbed sheet on a concrete base with a band of windows, steel columns, a roof on
/// girders with its lamps, a gate, and a yellow line round `marked` on the floor.
fn hall(low: Vec3, high: Vec3, marked: (Vec2, Vec2)) -> Vec<Piece> {
    let (size, middle) = (high - low, (low + high) / 2.0);
    let sheet = Look::Paint([0.60, 0.63, 0.66], 0.6);
    let concrete = Look::Paint([0.36, 0.36, 0.35], 0.9);
    let steel = Look::Paint([0.17, 0.22, 0.28], 0.5);
    let dark = Look::Paint([0.09, 0.10, 0.11], 0.6);
    let mut pieces = Vec::new();
    // An I of 0.2 m, y along it.
    let beam = |long: f32| {
        let (f, w, t) = (0.1, 0.0045, 0.012);
        let half = [[-f, -f], [f, -f], [f, t - f], [w, t - f], [w, f - t], [f, f - t], [f, f], [-f, f]];
        let rest = [[-f, f - t], [-w, f - t], [-w, t - f], [-f, t - f]];
        extruded(&half.into_iter().chain(rest).map(Vec2::from).collect::<Vec<_>>(), long)
    };
    // Each wall as seen from inside, from its left end: x along it, z into the hall.
    for k in 0..4 {
        let turn = Quat::from_rotation_y(-PI / 2.0 * k as f32);
        let (long, away) = if k % 2 == 0 { (size.x, size.z / 2.0) } else { (size.z, size.x / 2.0) };
        let wall = Transform::from_xyz(middle.x, low.y, middle.z).with_rotation(turn) * at(-long / 2.0, 0.0, -away);
        let inwards = turn * Vec3::Z;
        let plane = Some(inwards.extend(inwards.dot(wall.translation)));
        let mut put = |look: Look, solid: Solid| pieces.push((look, solid.moved(wall), plane));
        let (base, window, top) = (1.0, size.y - 1.7, size.y);
        put(concrete, block([long, base, 0.12], [long / 2.0, base / 2.0, 0.0]));
        let mut ribs = Solid::new(Vec3::Y);
        let count = (long / 0.25).round() as usize;
        let step = long / count as f32;
        for (from, to) in [(base, window), (window + 0.9, top)] {
            for i in 0..count {
                let x = i as f32 * step;
                let way = [(0.0, 0.0), (0.42, 0.0), (0.5, 0.035), (0.92, 0.035), (1.0, 0.0)];
                for pair in way.windows(2) {
                    let [(a, za), (b, zb)] = [pair[0], pair[1]];
                    let (a, b) = (Vec3::new(x + a * step, 0.0, za), Vec3::new(x + b * step, 0.0, zb));
                    ribs.face(&[a + Vec3::Y * from, b + Vec3::Y * from, b + Vec3::Y * to, a + Vec3::Y * to]);
                }
            }
        }
        put(sheet, ribs);
        let mut panes = Solid::new(Vec3::Y);
        let glass = |x: f32, y: f32| Vec3::new(x, y, 0.01);
        panes.face(&[glass(0.0, window), glass(long, window), glass(long, window + 0.9), glass(0.0, window + 0.9)]);
        put(Look::Glow([0.78, 0.88, 1.0], 1.3), panes);
        let bars = (long / 1.25).round() as usize;
        let mullions =
            (0..=bars).map(|i| block([0.05, 0.9, 0.05], [long * i as f32 / bars as f32, window + 0.45, 0.03]));
        let sills = [window, window + 0.9].map(|y| block([long, 0.06, 0.07], [long / 2.0, y, 0.03]));
        put(dark, all(mullions.chain(sills)));
        let bays = (long / 5.0).round().max(2.0) as usize;
        let columns = (0..=bays).map(|i| {
            let x = (long * i as f32 / bays as f32).clamp(0.12, long - 0.12);
            let plate = block([0.32, 0.02, 0.32], [x, 0.01, 0.2]);
            all([beam(top).moved(at(x, top / 2.0, 0.2)), plate])
        });
        put(steel, all(columns));
        // In the wall at the back a gate for lorries, folded of slats.
        if k == 0 {
            let (wide, tall) = (3.5f32.min(0.4 * long), 3.6f32.min(window - 0.3));
            let x = long - 0.5 * long / bays as f32 - wide / 2.0 - 0.3;
            let slats = (0..(tall / 0.3) as usize).map(|i| block([wide, 0.29, 0.04], [x, 0.15 + 0.3 * i as f32, 0.09]));
            put(Look::Paint([0.70, 0.72, 0.73], 0.5), all(slats));
            let frame = [-0.5, 0.5].map(|s| block([0.12, tall + 0.1, 0.16], [x + s * (wide + 0.12), tall / 2.0, 0.1]));
            put(
                Look::Paint([0.93, 0.62, 0.02], 0.45),
                all(frame.into_iter().chain([block([wide + 0.36, 0.3, 0.3], [x, tall + 0.15, 0.14])])),
            );
        }
    }
    // The roof: girders across, sheet on them, lamps in rows between them.
    let up = Some(Vec3::NEG_Y.extend(-high.y));
    let bays = (size.x / 5.0).round().max(2.0) as usize;
    let girders = (0..=bays).map(|i| {
        let x = low.x + (size.x * i as f32 / bays as f32).clamp(0.12, size.x - 0.12);
        beam(size.z).moved(at(x, high.y - 0.12, middle.z).with_rotation(Quat::from_rotation_x(PI / 2.0)))
    });
    pieces.push((steel, all(girders), up));
    let mut roof = Solid::new(Vec3::X);
    let corner = |x: f32, z: f32| Vec3::new(x, high.y, z);
    roof.face(&[corner(low.x, low.z), corner(high.x, low.z), corner(high.x, high.z), corner(low.x, high.z)]);
    pieces.push((Look::Paint([0.52, 0.54, 0.56], 0.8), roof, up));
    let rows = (size.z / 3.5).round().max(2.0) as usize;
    let spots: Vec<Vec3> = (0..bays)
        .flat_map(|i| (0..rows).map(move |j| (i, j)))
        .map(|(i, j)| {
            let x = low.x + size.x * (i as f32 + 0.5) / bays as f32;
            Vec3::new(x, high.y - 0.45, low.z + size.z * (j as f32 + 0.5) / rows as f32)
        })
        .collect();
    let row = |size: Vec3, down: f32| {
        all(spots.iter().map(|p| bevelled(size, 0.004).moved(Transform::from_translation(*p - Vec3::Y * down))))
    };
    pieces.push((dark, row(Vec3::new(1.5, 0.06, 0.2), 0.0), up));
    pieces.push((Look::Glow([1.0, 0.97, 0.92], 14.0), row(Vec3::new(1.46, 0.012, 0.16), 0.034), up));
    let (from, to) = (marked.0 - 0.15, marked.1 + 0.15);
    let (wide, deep, mid) = (to.x - from.x, to.y - from.y, (from + to) / 2.0);
    let line = |x: f32, z: f32, a: f32, b: f32| bevelled(Vec3::new(a, 0.002, b), 0.0).moved(at(x, low.y + 0.001, z));
    let lines = [
        line(mid.x, from.y, wide + 0.1, 0.1),
        line(mid.x, to.y, wide + 0.1, 0.1),
        line(from.x, mid.y, 0.1, deep - 0.1),
        line(to.x, mid.y, 0.1, deep - 0.1),
    ];
    pieces.push((Look::Paint([0.85, 0.62, 0.03], 0.6), all(lines), None));
    pieces
}

/// The wire of the fence's mesh, 40 mm apart, as a picture of two by two of its meshes.
fn wire() -> Image {
    look::tiled(128, 1, true, |u, v| {
        let near = |t: f32| ((2.0 * t).rem_euclid(1.0) - 0.5).abs();
        // 3 mm of 40.
        let there = near(u).max(near(v)) > 0.5 - 0.0375;
        [0.03, 0.03, 0.035, if there { 1.0 } else { 0.0 }]
    })
}

/// The distance the safety study found for the config as it is now (`safety::study`), m, once it has run.
pub fn distance(model: &Model) -> Option<f32> {
    let study = model.views.practice.iter().find(|s| s.kind == ViewJob::Safety && s.config == model.config)?;
    let row = study.findings.rows.iter().find(|r| r.quantity == "safety_distance")?;
    row.value.is_finite().then_some(row.value as f32)
}

/// What the surroundings were last built for.
type BuiltFor = (Surroundings, Room);

/// The room of the machine on screen.
pub fn room(state: &State) -> Option<Room> {
    let (_, middle, _) = state.floor?;
    let ends = state.outline.iter().fold(None, |ends: Option<(Vec3, Vec3)>, p| {
        Some(ends.map_or((*p, *p), |(low, high)| (low.min(*p), high.max(*p))))
    });
    let (low, high) = ends?;
    let fence = state.overlays.around.fence.then(|| distance(&state.model)).flatten();
    Some(Room { low: low.with_y(middle.y + 0.001), high, fence })
}

/// Builds what is switched on, and anew where the machine is another or the fence has another distance.
pub fn build(
    mut state: ResMut<State>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    old: Query<Entity, With<Around>>,
    mut built: Local<Option<BuiltFor>>,
) {
    // A line of machines has a place of its own (`sim_components::line`).
    let shown = if state.model.views.machine_hidden() { Surroundings::default() } else { state.overlays.around };
    let now = room(&state).filter(|_| shown != Surroundings::default()).map(|room| (shown, room));
    if *built == now {
        return;
    }
    *built = now;
    // Framed anew with what came or went, unless the user has moved the camera.
    state.fit |= !state.moved;
    old.iter().for_each(|e| commands.entity(e).despawn());
    let Some((shown, room)) = now else { return };
    let mut pieces: Vec<(Look, Solid, Option<Vec4>, bool)> = Vec::new();
    let clear = room.clear();
    if shown.hall {
        let (low, high) = room.hall();
        pieces.extend(hall(low, high, clear).into_iter().map(|(look, solid, plane)| (look, solid, plane, false)));
    }
    if shown.cabinet {
        let place = Transform::from_translation(room.cabinet().0);
        pieces.extend(cabinet().into_iter().map(|(look, solid, plane)| (look, solid.moved(place), plane, true)));
    }
    if room.fence.is_some() {
        let all = fence(clear.0, clear.1, room.low.y).into_iter();
        pieces.extend(all.map(|(look, solid, plane)| (look, solid, plane, !matches!(look, Look::Wire(_)))));
    }
    if shown.person {
        // Looking at the machine.
        let stands = room.person();
        let to = (room.low + room.high) / 2.0 - stands;
        let place = Transform::from_translation(stands).with_rotation(Quat::from_rotation_y(to.x.atan2(to.z)));
        pieces.push((Look::Cloth, person::figure().moved(place), None, true));
    }
    for (look, solid, plane, shadow) in pieces {
        let paint = |[r, g, b]: [f32; 3], roughness: f32| StandardMaterial {
            base_color: Color::srgb(r, g, b),
            perceptual_roughness: roughness,
            reflectance: 0.4,
            ..default()
        };
        let material = match look {
            Look::Paint(color, roughness) => paint(color, roughness),
            Look::Cloth => StandardMaterial { perceptual_roughness: 0.85, reflectance: 0.25, ..default() },
            Look::Zinc => StandardMaterial { metallic: 1.0, ..paint([0.66, 0.67, 0.68], 0.45) },
            Look::Glow([r, g, b], bright) => StandardMaterial {
                base_color: Color::srgb(r, g, b),
                emissive: LinearRgba::rgb(r, g, b) * bright,
                ..default()
            },
            Look::Wire(near) => StandardMaterial {
                base_color: Color::srgba(1.0, 1.0, 1.0, if near { 0.35 } else { 1.0 }),
                base_color_texture: Some(images.add(wire())),
                uv_transform: bevy::math::Affine2::from_scale(Vec2::splat(12.5)),
                alpha_mode: AlphaMode::Blend,
                perceptual_roughness: 0.6,
                ..default()
            },
        };
        let mut piece = commands.spawn((
            Around(plane),
            Annotation,
            Mesh3d(meshes.add(solid.mesh())),
            MeshMaterial3d(materials.add(material)),
        ));
        if !shadow {
            piece.insert(NotShadowCaster);
        }
    }
}

/// Hides the walls and the roof the camera is behind, which would be between it and the machine.
pub fn open_up(
    camera: Single<&Transform, With<WorldCamera>>,
    mut walls: Query<(&Around, &mut Visibility)>,
    ortho: Res<State>,
) {
    let at = camera.translation;
    for (Around(plane), mut seen) in &mut walls {
        let Some(plane) = plane else { continue };
        // A camera without perspective stands far off.
        let inside = plane.truncate().dot(at) > plane.w + 0.3
            && !(ortho.overlays.ortho && plane.truncate().dot(*camera.forward()) > 0.0);
        seen.set_if_neq(if inside { Visibility::Inherited } else { Visibility::Hidden });
    }
}

/// What else the camera frames: the cabinet and the person, the fence.
pub fn framed(state: &State) -> Vec<Vec3> {
    let shown = state.overlays.around;
    let Some(room) = room(state).filter(|_| shown != Surroundings { hall: shown.hall, ..default() }) else {
        return Vec::new();
    };
    let mut ends = Vec::new();
    if shown.cabinet {
        let (low, high) = room.cabinet();
        ends.extend([low, high, Vec3::new(low.x, high.y, high.z), Vec3::new(high.x, low.y, high.z)]);
    }
    if shown.person {
        let stands = room.person();
        ends.extend([-0.3, 0.3].into_iter().flat_map(|x| [0.0, person::TALL].map(|y| stands + Vec3::new(x, y, 0.0))));
    }
    if room.fence.is_some() {
        let (low, high) = room.clear();
        ends.extend([low.x, high.x].into_iter().flat_map(|x| [low.y, high.y].map(|z| Vec3::new(x, room.low.y, z))));
    }
    ends
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Nothing of the surroundings stands in the machine's room, whatever its size and the fence's distance: the cabinet
    /// and the person are clear of it and of the fence, outside it and inside the hall; the fence stands as far out as the
    /// study says all round.
    #[test]
    fn the_surroundings_stand_clear_of_all_the_machine_reaches() {
        let sizes = [Vec3::splat(0.3), Vec3::new(3.0, 2.0, 1.0), Vec3::new(20.0, 9.0, 6.0)];
        for (size, fence) in sizes.into_iter().flat_map(|s| [None, Some(0.6), Some(1.9)].map(|f| (s, f))) {
            let low = Vec3::new(-0.4, 0.2, -1.3);
            let room = Room { low, high: low + size, fence };
            let out = fence.unwrap_or(0.0);
            let ((from, to), (in_, end)) = (room.cabinet(), room.hall());
            // Behind the fence, or the machine.
            assert!(to.z < low.z - out && from.x >= in_.x && from.z > in_.z && from.y == low.y, "{room:?}");
            let stands = room.person();
            assert!(stands.x - 0.3 > room.high.x + out && stands.x + 0.3 < end.x, "{room:?}");
            assert!((stands.z - low.z) * (stands.z - room.high.z) < out * out + 1.0 && end.y > room.high.y + 1.0);
            let Some(out) = fence else { continue };
            let (a, b) = room.clear();
            for (_, solid, _) in super::fence(a, b, low.y) {
                for (p, _) in solid.points() {
                    let off = (low.xz() - p.xz()).max(p.xz() - room.high.xz()).max_element();
                    assert!((off - out).abs() < 0.12 && p.y >= low.y - 1e-4, "{p} is {off} m out, not {out}");
                }
            }
        }
    }

    /// Their names go to the settings and back.
    #[test]
    fn what_is_shown_is_kept_by_name() {
        let shown = Surroundings { cabinet: true, person: true, ..default() };
        assert_eq!(shown.names(), "cabinet,person");
        assert_eq!(Surroundings::named(&shown.names()), shown);
        assert_eq!(Surroundings::named("tree"), Surroundings::default());
    }

    /// Every face of them looks the way its vertices' normals do, and the walls look inwards: the light falls right.
    #[test]
    fn the_surroundings_face_the_right_way() {
        let (low, high) = (Vec3::ZERO, Vec3::new(14.0, 6.0, 12.0));
        let marked = (Vec2::splat(5.0), Vec2::splat(7.0));
        let hall = hall(low, high, marked);
        for (look, solid, plane) in hall.iter().chain(&cabinet()).chain(&fence(marked.0, marked.1, 0.0)) {
            let points: Vec<(Vec3, Vec3)> = solid.points().collect();
            for t in solid.triangles() {
                let [a, b, c] = t.map(|i| points[i]);
                let face = (b.0 - a.0).cross(c.0 - a.0);
                assert!(face.length() < 1e-10 || face.dot(a.1 + b.1 + c.1) > 0.0, "{look:?}: a face is inside out");
                if let (Look::Glow(..), Some(plane)) = (look, plane) {
                    let into = face.normalize_or(Vec3::ZERO).dot(plane.truncate());
                    assert!(plane.y < 0.0 || into > 0.99, "a window looks out: {into}");
                }
            }
        }
    }
}
