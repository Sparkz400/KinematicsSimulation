//! The maker's own CAD model of a part the config names: found in a folder of files the user loaded from the maker (by the
//! order number in the file's name), and laid into the part by what the catalogue says of its shaft and flange. The app
//! loads nothing from the net: `page` is the address the user's browser is sent to.

use crate::cad_files::{KINDS, kind};
use bevy::prelude::*;
use sim_components::catalog::{self, MotorShaft};
use sim_core::{Config, MotorInfo};
use std::path::{Path, PathBuf};

/// A folder of the user's CAD files, the names of all in it and the folders below.
#[derive(Debug, Default)]
pub struct Library {
    pub dir: PathBuf,
    files: Vec<PathBuf>,
}

/// One reading of a folder is another than the next: told apart by which it is, not by its thousands of names.
impl PartialEq for Library {
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self, other)
    }
}

impl Library {
    /// Reads the names, at most 20 000 in folders at most six deep: a whole disk chosen by mistake must not hold up the app.
    pub fn read(dir: &Path) -> Self {
        let (mut files, mut open) = (Vec::new(), vec![(dir.to_path_buf(), 0)]);
        while let Some((folder, deep)) = open.pop() {
            for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
                let Ok(of) = entry.file_type() else { continue };
                let path = entry.path();
                // A link could lead round in a ring, or off this computer.
                if of.is_dir() && deep < 6 {
                    open.push((path, deep + 1));
                } else if of.is_file() && KINDS.contains(&kind(&path).as_str()) {
                    files.push(path);
                }
                if files.len() >= 20_000 {
                    open.clear();
                    break;
                }
            }
        }
        files.sort();
        Self { dir: dir.to_path_buf(), files }
    }

    pub fn len(&self) -> usize {
        self.files.len()
    }

    /// The file whose name fits the order number best, if any does.
    pub fn find(&self, number: &str) -> Option<&Path> {
        let fits = |file: &PathBuf| fit(&file.file_stem()?.to_string_lossy(), number);
        let best = self.files.iter().filter_map(|f| Some((fits(f)?, f))).max_by(|(a, f), (b, g)| {
            // Of files that fit alike the shorter name, which says least else.
            a.cmp(b).then(g.as_os_str().len().cmp(&f.as_os_str().len()))
        })?;
        Some(best.1)
    }
}

/// How well a file's name fits an order number: how many of its letters and figures the two share, counted from the number's
/// start; None where the name is another part's. Case, and what stands between the letters, does not count. The number may
/// stand anywhere in the name, whole. In the name an "x" stands for any one letter or figure where the number has another
/// (AM8052-xx0A), and after a part of the name that begins as the number does, the name may say more than the number
/// (AM8052 and AM8052-xx0A) or less (AM8052 for AM8052-0F20), but at least five letters and one figure.
fn fit(name: &str, number: &str) -> Option<usize> {
    let plain = |text: &str| -> Vec<char> {
        text.chars().filter(|c| c.is_ascii_alphanumeric()).map(|c| c.to_ascii_uppercase()).collect()
    };
    let wanted = plain(number);
    if wanted.len() < 5 || !wanted.iter().any(char::is_ascii_digit) {
        return None;
    }
    // Where a part of the name begins: at its start, and after what is neither letter nor figure.
    let letters: Vec<(usize, char)> = name.char_indices().filter(|(_, c)| c.is_ascii_alphanumeric()).collect();
    let begins = |k: usize| k == 0 || letters[k - 1].0 + 1 != letters[k].0;
    let shared = |from: usize| -> Option<usize> {
        let (mut same, mut any) = (0, 0);
        let mut at = from;
        for &c in &wanted {
            match letters.get(at).map(|(_, own)| own.to_ascii_uppercase()) {
                Some(own) if own == c => same += 1,
                Some('X') => any += 1,
                Some(_) => return (begins(at) && same + any >= 5 && ended(number, same + any)).then_some(same),
                None => return (same + any >= 5 && ended(number, same + any)).then_some(same),
            }
            at += 1;
        }
        // The number is at its end: the name goes on with another part, or is another number that begins as this does.
        (at == letters.len() || begins(at)).then_some(same + 1)
    };
    (0..letters.len()).filter(|k| begins(*k)).filter_map(shared).filter(|same| *same >= 5).max()
}

/// Whether one of the parts of an order number ends after so many letters and figures: "AM8052-0F20" after six.
fn ended(number: &str, count: usize) -> bool {
    let mut seen = 0;
    number.chars().any(|c| {
        seen += usize::from(c.is_ascii_alphanumeric());
        !c.is_ascii_alphanumeric() && seen == count
    })
}

/// A part of the config's that a maker has a CAD model of.
#[derive(Debug, Clone, PartialEq)]
pub struct Named {
    /// The scene's parts it is: the id, and which of them, or all.
    pub id: &'static str,
    pub nth: Option<usize>,
    pub number: String,
    /// The maker's folder in the catalogue.
    pub maker: String,
    /// A motor's shaft and flange, where the catalogue has them.
    pub shaft: Option<MotorShaft>,
}

/// The motors and gearboxes the config takes from the catalogue, by the machine's motors.
pub fn named(cfg: &Config, motors: &[MotorInfo]) -> Vec<Named> {
    let mut all = Vec::new();
    for (nth, motor) in motors.iter().enumerate() {
        for (id, key) in [("motor", "motor"), ("gearbox", "gearbox")] {
            let Some((number, maker)) = catalog::part_and_maker(cfg, motor.id, key) else { continue };
            let shaft = if id == "motor" { catalog::motor_shaft(&number) } else { None };
            all.push(Named { id, nth: Some(nth), number, maker, shaft });
        }
    }
    all
}

/// The one of `all` that the `nth` part with this id is; `count`: how many such parts the scene has. Where it has as many as
/// the machine has motors each is its own motor's; else only what all motors have alike can be told.
pub fn of<'a>(all: &'a [Named], id: &str, nth: usize, count: usize) -> Option<&'a Named> {
    let of_kind: Vec<&Named> = all.iter().filter(|n| n.id == id).collect();
    if of_kind.len() == count {
        return of_kind.into_iter().find(|n| n.nth.is_none_or(|own| own == nth));
    }
    let first = *of_kind.first()?;
    of_kind.iter().all(|n| n.number == first.number).then_some(first)
}

/// The maker's page with the CAD data of a part.
pub fn page(maker: &str, number: &str) -> Option<String> {
    let pages: toml::Table = toml::from_str(include_str!("../cad_pages.toml")).ok()?;
    // The number is the config's own text: nothing of it but letters, figures and dashes goes into an address.
    let plain: String = number.chars().filter(|c| c.is_ascii_alphanumeric() || *c == '-').collect();
    Some(pages.get(maker)?.as_str()?.replace("{number}", &plain))
}

/// How a motor's file lies: taken so, its flange's face is at the origin, its shaft points along z and what stands out from
/// its housing furthest (its connectors) up along y. Found by trying every way the shaft can point and every unit: at its end
/// the body must be as thick as the catalogue's shaft, and that shaft's length behind it as wide as the flange. None where
/// nothing in the file is that shaft on that flange: another part's file.
pub fn lie(points: &[Vec3], shaft: &MotorShaft, units: &[f64]) -> Option<Transform> {
    let [thick, long, flange] = [shaft.diameter_m, shaft.length_m, shaft.flange_m].map(|v| v as f32);
    let mut best: Option<(f32, Transform)> = None;
    for unit in units.iter().map(|u| *u as f32) {
        for (axis, s) in (0..3).flat_map(|axis| [(axis, 1.0f32), (axis, -1.0)]) {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            let top = points.iter().map(|p| p[axis] * s).fold(f32::MIN, f32::max) * unit;
            // The box, across, of what lies between two heights.
            let across = |low: f32, high: f32| {
                let inside = points.iter().filter(|p| (low..=high).contains(&(p[axis] * s * unit)));
                let ends = inside.fold((Vec2::MAX, Vec2::MIN), |(l, h), p| {
                    let p = Vec2::new(p[u], p[v]) * unit;
                    (l.min(p), h.max(p))
                });
                (ends.0.x <= ends.1.x).then_some(ends)
            };
            let face = top - long;
            let Some((low, high)) = across(top - 0.5 * long, top) else { continue };
            // The flange: its face to a thirtieth of its width deep, a hair of the drawing's own rounding in front.
            let Some((l, h)) = across(face - 0.03 * flange, face + 1e-4) else { continue };
            let off = |is: f32, said: f32| (is / said - 1.0).abs();
            let wrong = [
                off((high - low).x, thick),
                off((high - low).y, thick),
                off((h - l).x, flange),
                off((h - l).y, flange),
                ((h + l) - (high + low)).abs().max_element() / flange,
            ];
            let wrong = wrong.into_iter().fold(0.0, f32::max);
            if wrong > 0.12 || best.as_ref().is_some_and(|(least, _)| *least <= wrong) {
                continue;
            }
            let middle = (low + high) / 2.0;
            let (mut to, mut up) = (Vec3::ZERO, Vec3::ZERO);
            (to[axis], to[u], to[v]) = (s * face, middle.x, middle.y);
            // What stands out furthest behind the flange, to a side.
            let mut most = 0.51 * flange;
            for (i, t) in [(v, 1.0f32), (v, -1.0), (u, 1.0), (u, -1.0)] {
                let out = points.iter().map(|p| t * (p[i] * unit - to[i])).fold(f32::MIN, f32::max);
                if out > most * 1.01 || up == Vec3::ZERO {
                    (up, most) = (Vec3::AXES[i] * t, out.max(most));
                }
            }
            let z = Vec3::AXES[axis] * s;
            let turn = Quat::from_mat3(&Mat3::from_cols(up.cross(z), up, z)).inverse();
            let place = Transform::from_translation(turn * -to).with_rotation(turn).with_scale(Vec3::splat(unit));
            best = Some((wrong, place));
        }
    }
    best.map(|(_, place)| place)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The names makers give their files, as Beckhoff's folder and the CAD portals write them: the number whole and anywhere,
    /// with any marks between its parts, with x for what the file leaves open, or the family alone. Another number that
    /// begins alike is another part.
    #[test]
    fn a_file_is_found_by_the_order_number_in_its_name() {
        let siemens = "1FK2104-4AF00-0SB0";
        for name in ["1FK2104-4AF00-0SB0", "1fk2104_4af00_0sb0", "siemens 1FK21044AF000SB0 3D", "1FK2104-4AFxx-xxBx"] {
            assert!(fit(name, siemens).is_some(), "{name}");
        }
        for name in ["1FK2104-4AK00-0SB0", "1FK2105-4AF00-0SB0", "1FK21044AF000SB01", "motor", "1FK2", "drawing-2104"] {
            assert_eq!(fit(name, siemens), None, "{name}");
        }
        assert!(fit("AM8052-xx0A_stp", "AM8052-0F20").is_none(), "another shaft");
        assert!(fit("AM8052-xx0A_stp", "AM8052").is_some() && fit("AM8052", "AM8052-0F20").is_some());
        assert!(fit("AM8053-xx0A_stp", "AM8052").is_none() && fit("AM80521", "AM8052").is_none());
        // The nearest one of several, whichever comes first.
        let files = ["AM8052.step", "old/AM8052-xx20.step", "AM8052-0F20.step", "AM8052-0F20 copy of last year.step"];
        let library = Library { dir: PathBuf::new(), files: files.map(PathBuf::from).to_vec() };
        assert_eq!(library.find("AM8052-0F20"), Some(Path::new("AM8052-0F20.step")));
        assert_eq!(library.find("AM8052-1F20"), Some(Path::new("old/AM8052-xx20.step")));
        assert_eq!(library.find("AM8052-0F30"), Some(Path::new("AM8052.step")));
        assert_eq!(library.find("AM8061-0F20"), None);
        assert_eq!(library.find(""), None);
    }

    /// Only files we read are in the library, from the folders below too.
    #[test]
    fn the_library_reads_the_folders_below() {
        let dir = std::env::temp_dir().join(format!("sim-app-library-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("siemens/1FK2")).unwrap();
        for file in ["siemens/1FK2/1FK2104-4AF00-0SB0.STP", "readme.txt", "AM8052.zip"] {
            std::fs::write(dir.join(file), "x").unwrap();
        }
        let library = Library::read(&dir);
        assert_eq!(library.len(), 1);
        assert!(library.find("1FK2104-4AF00-0SB0").is_some_and(|f| f.ends_with("1FK2104-4AF00-0SB0.STP")));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A motor as a maker draws it, in mm: the shaft 19 x 40 mm along -y, the flange 80 mm square 10 mm thick with its pilot
    /// of 70 x 3 mm before it, the housing 76 mm square and 150 mm long, a connector 30 mm above it along x. By hand: scaled
    /// by 0.001, the shaft's end is at z = 40 mm, the flange's face at 0, its corner at (40, 40, 0) mm, the housing's end at
    /// -160 mm and the connector's top at y = 38 + 30 = 68 mm. The same file is no motor of another size, nor in inches.
    #[test]
    fn a_motors_file_lies_with_its_shaft_and_flange_where_the_catalogue_has_them() {
        let shaft = MotorShaft { diameter_m: 0.019, length_m: 0.04, flange_m: 0.08 };
        // Off the origin, as assemblies are.
        let off = Vec3::new(100.0, -20.0, 7.0);
        let block = |low: [f32; 3], high: [f32; 3]| {
            let ends = [Vec3::from(low), Vec3::from(high)];
            (0..8).map(move |i| Vec3::new(ends[i & 1].x, ends[i >> 1 & 1].y, ends[i >> 2].z) + off)
        };
        let mut points: Vec<Vec3> = Vec::new();
        for k in 0..24 {
            let round = Vec2::from_angle(std::f32::consts::TAU * k as f32 / 24.0);
            for (r, y) in [(9.5, -40.0), (9.5, -3.0), (35.0, -3.0), (35.0, 0.0)] {
                points.push(Vec3::new(r * round.x, y, r * round.y) + off);
            }
        }
        points.extend(block([-40.0, 0.0, -40.0], [40.0, 10.0, 40.0]));
        points.extend(block([-38.0, 10.0, -38.0], [38.0, 160.0, 38.0]));
        points.extend(block([38.0, 120.0, -12.0], [68.0, 145.0, 12.0]));
        let place = lie(&points, &shaft, &[1e-3, 1.0, 0.0254]).expect("the catalogue's motor");
        let at = |p: [f32; 3]| place.transform_point(Vec3::from(p) + off) * 1e3;
        assert!(at([0.0, -40.0, 0.0]).distance(Vec3::Z * 40.0) < 1e-2, "{}", at([0.0, -40.0, 0.0]));
        assert!(at([0.0, 160.0, 0.0]).distance(Vec3::Z * -160.0) < 1e-2);
        assert!((at([68.0, 130.0, 0.0]).y - 68.0).abs() < 1e-2, "{}", at([68.0, 130.0, 0.0]));
        assert!((at([40.0, 0.0, 40.0]).abs() - Vec3::new(40.0, 40.0, 0.0)).length() < 1e-2);
        // Not mirrored.
        assert!((place.rotation.length() - 1.0).abs() < 1e-5);
        assert_eq!(lie(&points, &MotorShaft { diameter_m: 0.024, length_m: 0.05, flange_m: 0.11 }, &[1e-3, 1.0]), None);
        assert_eq!(lie(&points, &shaft, &[1.0, 0.0254]), None);
        assert_eq!(lie(&[], &shaft, &[1.0]), None);
    }

    /// Of two motors that are drawn each is its own; where a scene draws more or fewer, only what all have alike is known.
    #[test]
    fn a_drawn_motor_is_the_one_the_config_names() {
        let motor = |nth, number: &str| Named {
            id: "motor",
            nth: Some(nth),
            number: number.into(),
            maker: "siemens".into(),
            shaft: None,
        };
        let two = [motor(0, "A"), motor(1, "B")];
        assert_eq!(of(&two, "motor", 1, 2).unwrap().number, "B");
        assert!(of(&two, "motor", 1, 3).is_none() && of(&two, "gearbox", 0, 2).is_none());
        assert_eq!(of(&[motor(0, "A"), motor(1, "A")], "motor", 2, 3).unwrap().number, "A");
    }

    /// Every address is a page of the web, over a safe line, and an order number cannot lead it elsewhere.
    #[test]
    fn a_makers_page_is_an_address_of_the_maker() {
        let pages: toml::Table = toml::from_str(include_str!("../cad_pages.toml")).unwrap();
        assert!(pages.len() > 5);
        for (maker, page) in &pages {
            assert!(page.as_str().unwrap().starts_with("https://"), "{maker}");
        }
        assert_eq!(
            page("siemens", "1FK2104/../?x=\"&1").unwrap(),
            "https://sieportal.siemens.com/en-ww/products-services/detail/1FK2104x1"
        );
        assert_eq!(page("nobody", "1"), None);
    }
}
