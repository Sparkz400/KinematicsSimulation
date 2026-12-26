//! A project from its folder: variants held to requirements, their prices, and the offer.

use sim_components::project::{Held, money};
use sim_components::report::{Block, Picture};
use sim_components::set_config_text;
use sim_machines::{find, project, translations};
use std::path::PathBuf;

fn folder(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

/// A 2 by 1 PNG, red and green, without transparency.
const PNG: &[u8] = b"\x89PNG\r\n\x1a\n\0\0\0\rIHDR\0\0\0\x02\0\0\0\x01\x08\x02\0\0\0\x7b\x40\xe8\xdd\
    \0\0\0\x0fIDAT\x78\x9c\x63\xf8\xcf\xc0\xc0\xf0\x9f\x01\0\x07\x00\x01\xff\0\0\0\0\0\0\0\0IEND\xae\x42\x60\x82";

/// Two variants of one axis, one twice as heavy: the cycle's time and the payload are read off, the budget is met by the
/// sum of the parts at 1.25 times their price and the position, by hand: 2 x 1.25 x ... = 700 x 1.25 + 120 x 1.25 + 500.
#[test]
fn a_project_holds_its_variants_to_what_was_asked_and_makes_the_offer() {
    let dir = folder("project");
    project::new(&dir, "Cell 7").unwrap();
    assert!(project::new(&dir, "Cell 7").is_err(), "a project is not written over");
    let entry = find("single-axis").unwrap();
    let drive = sim_components::catalog::paired_drive("1FK2104-5AK", "400v");
    let config = |more: &[&str]| {
        let mut cfg = entry.config();
        for set in
            ["parts.motor = \"1FK2104-5AK\"", "parts.motor_supply = \"400v\"", &format!("parts.drive = {drive:?}")]
                .iter()
                .chain(more)
        {
            set_config_text(entry, &mut cfg, set).unwrap();
        }
        cfg
    };
    let (light, heavy) = (config(&[]), config(&["mass.payload_kg = 3.25"]));
    project::add(&dir, "Light", entry, entry.default_config, &light, "Light added").unwrap();
    project::add(&dir, "Heavy, 2", entry, entry.default_config, &heavy, "Heavy added").unwrap();
    assert!(project::add(&dir, "Light", entry, entry.default_config, &light, "again").is_err(), "two of one name");
    // The variant's file is the config as it was, with its comments.
    assert_eq!(std::fs::read_to_string(dir.join("heavy--2.toml")).unwrap(), entry.default_config);

    let path = dir.join("project.toml");
    let text = std::fs::read_to_string(&path).unwrap().replace("customer = \"\"", "customer = \"Miller & Sons\"");
    let asked = "\n[[requirement]]\nname = \"Payload\"\nof = \"mass.payload_kg\"\nmin = 3.0\n\
        [[requirement]]\nname = \"Cycle\"\nof = \"cycle_time_s\"\nmax = 100.0\n\
        [[requirement]]\nname = \"Budget\"\nof = \"price\"\nmax = 1525.0\n\
        [[requirement]]\nof = \"motor-peak\"\n\
        [offer]\nnumber = \"A-1\"\ncompany = [\"Robots Ltd\"]\nlogo = \"logo.png\"\nmarkup = 0.25\nprices = \"p.csv\"\n\
        notes = [\"Without the guard\"]\n[[offer.position]]\ntext = \"Assembly\"\nprice = 250\ncount = 2\n";
    std::fs::write(&path, text + asked).unwrap();
    std::fs::write(dir.join("logo.png"), PNG).unwrap();
    let prices = |rows: &str| {
        std::fs::write(dir.join("p.csv"), format!("part_number,price,currency,date\n{rows}")).unwrap();
        let found = project::load(&dir).unwrap();
        let checked = found.check();
        (found, checked)
    };
    let all = format!("1FK2104-5AK,700,EUR,2026-12-01\n{drive},120,EUR,2026-12-01\n");
    let (found, checked) = prices(&all);
    assert_eq!(found.changes.len(), 2);
    assert!(found.variants[1].config.same_as(&heavy));
    let light_payload = entry.config().f64("mass.payload_kg").unwrap();
    assert_eq!(checked[0].held[0], Held { value: Some(light_payload), ok: Some(light_payload >= 3.0) });
    assert_eq!(checked[1].held[0], Held { value: Some(3.25), ok: Some(true) });
    assert_eq!(checked[1].held[1].ok, Some(true));
    let sum = 1.25 * (700.0 + 120.0) + 2.0 * 250.0;
    assert_eq!(checked[1].held[2], Held { value: Some(sum), ok: Some(true) });
    let peak = checked[1].facts.as_ref().unwrap().bands.iter().find(|b| b.verdict.check == "motor-peak").unwrap();
    assert_eq!(checked[1].held[3], Held { value: Some(peak.verdict.value), ok: Some(peak.verdict.ok) });

    let tr = translations("de", entry);
    let offer = found.offer(1, &checked[1], "de", &tr).unwrap();
    // Isolate the aggregate. No verdict is no evidence. A genuine missing
    // rating blocks approval, a physically inapplicable check does not.
    let mut trial = checked[1].clone();
    trial.held.clear();
    let facts = trial.facts.as_mut().unwrap();
    facts.not_judged.clear();
    facts.bands.retain(|b| b.verdict.ok);
    assert_eq!(trial.meets(), Some(true));
    let gap = |reason| sim_components::marks::NotJudged {
        check: "gearbox-life",
        motor: Some(0),
        reason,
        detail: String::new(),
    };
    trial.facts.as_mut().unwrap().not_judged.push(gap("not-judged-no-dwell"));
    assert_eq!(trial.meets(), Some(true));
    trial.facts.as_mut().unwrap().not_judged.push(gap("not-judged-missing"));
    assert_eq!(trial.meets(), None);
    assert!(!found.offer(1, &trial, "de", &tr).unwrap().passed);
    trial.facts.as_mut().unwrap().not_judged.clear();
    trial.facts.as_mut().unwrap().bands.clear();
    assert_eq!(trial.meets(), None);
    trial.held.push(Held { value: Some(0.0), ok: Some(false) });
    assert_eq!(trial.meets(), Some(false));
    let html = offer.html("de");
    for part in ["Miller &amp; Sons", "Angebot A-1", "Robots Ltd", "Without the guard", "data:image/png;base64,iVBOR"] {
        assert!(html.contains(part), "{part}");
    }
    assert!(html.contains(&money(sum, "EUR", "de")) && html.contains("875,00 EUR") && html.contains(">Summe<"));
    assert!(!html.contains("0.25") && !html.contains("25 %"), "the markup is not the customer's to know");
    let pdf = offer.file("x.pdf", "de").unwrap();
    assert!(pdf.windows(11).any(|w| w == b"/I1 5 0 R >") || pdf.windows(4).any(|w| w == b"/I1 "));

    // A part without a price: the offer says so in its line and at the sum, and the budget is open, not met.
    let (found, checked) = prices("1FK2104-5AK,700,EUR,2026-12-01\n");
    assert_eq!(checked[1].held[2], Held { value: None, ok: None });
    let html = found.offer(1, &checked[1], "de", &tr).unwrap().html("de");
    assert!(html.contains("unvollständig") && html.contains(">offen<") && !html.contains(">Summe<"));
    // What is wrong is said by its key, not by the customer's name.
    std::fs::write(&path, std::fs::read_to_string(&path).unwrap().replace("min = 3.0", "")).unwrap();
    let wrong = project::load(&dir).err().unwrap();
    assert!(wrong.contains("requirement[0]: min or max") && !wrong.contains("Miller"), "{wrong}");
}

#[test]
fn a_status_changes_and_an_unknown_one_leaves_the_file() {
    let dir = folder("project-status");
    project::new(&dir, "x").unwrap();
    let entry = find("single-axis").unwrap();
    project::add(&dir, "A", entry, entry.default_config, &entry.config(), "A").unwrap();
    project::set_status(&dir, "A", "chosen", "A chosen").unwrap();
    assert_eq!(project::load(&dir).unwrap().variants[0].status, "chosen");
    let before = std::fs::read(dir.join("project.toml")).unwrap();
    assert!(project::set_status(&dir, "A", "sold", "").is_err() && project::set_status(&dir, "B", "idea", "").is_err());
    assert_eq!(std::fs::read(dir.join("project.toml")).unwrap(), before);
}

#[test]
fn a_logo_is_a_picture_and_a_pdf_takes_one_without_transparency() {
    assert!(Picture::read(b"GIF89a".to_vec()).is_none());
    let (object, size) = Picture::read(PNG.to_vec()).unwrap().pdf().unwrap();
    assert_eq!(size, [2.0, 1.0]);
    assert!(object.windows(12).any(|w| w == b"/Columns 2 >"));
    let mut clear = PNG.to_vec();
    clear[25] = 6;
    let clear = Picture::read(clear).unwrap();
    assert!(clear.pdf().is_none());
    let report = sim_components::report::Report {
        title: String::new(),
        blocks: vec![Block::Picture(clear)],
        passed: true,
        not_judged: 0,
    };
    assert_eq!(report.file("a.PDF", "en").unwrap_err().key(), "error-report-logo");
    assert!(report.file("a.html", "en").is_ok());
    // Cut short anywhere, it is refused or taken, never run into.
    for end in 0..PNG.len() {
        Picture::read(PNG[..end].to_vec()).and_then(|p| p.pdf());
    }
    for end in 3..12 {
        Picture::read(vec![0xff, 0xd8, 0xff, 0xe0, 0, 4, 0, 0, 0xff, 0xc0, 0, 9][..end].to_vec()).and_then(|p| p.pdf());
    }
}

/// The example in the repository: read, run, and its offer open where no price is given.
#[test]
fn the_example_project_is_checked() {
    let found =
        project::load(std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/project"))).unwrap();
    let checked = found.check();
    assert_eq!(checked[0].held[1], Held { value: Some(3.5), ok: Some(true) });
    let facts = checked[0].facts.as_ref().unwrap();
    let priced = found.priced(facts);
    assert!(!priced.complete && priced.sum == 1500.0 && facts.parts[0].name == "1FK2104-5AK");
}

/// A project from someone else opens no file by its full path, drive or share; one reached from its folder is read.
#[test]
fn a_project_names_only_files_reached_from_its_folder() {
    let folder = std::path::Path::new("here");
    for name in ["/etc/a.png", "//host/share/a.png", r"\\host\share\a.png", "\\a.png"] {
        assert!(sim_machines::beside(folder, name).is_err(), "{name}");
        let text = format!("[project]\nname = \"P\"\n[offer]\nlogo = '{name}'\n");
        assert!(sim_machines::project_file(&text, folder).err().unwrap().contains("relative"), "{name}");
    }
    // Nor through a value of the config, also where the assignment's own reader trims what TOML does not take as a space.
    for around in ["", "\u{a0}", "\n"] {
        let set = [format!("{around}cam.table_file{around} = '//host/share/a.csv'")];
        let cam = |m: &&&sim_core::MachineEntry| m.config().get("cam.table_file").is_ok();
        let id = sim_machines::MACHINES.iter().find(cam).unwrap().id;
        assert!(sim_machines::line_parts(folder, id, None, &set).err().unwrap().contains("relative"), "{set:?}");
    }
    #[cfg(windows)]
    assert!(sim_machines::beside(folder, "C:/a.png").is_err() && sim_machines::beside(folder, "C:a.png").is_err());
    assert_eq!(sim_machines::beside(folder, "../a.toml").unwrap(), folder.join("../a.toml"));
}
