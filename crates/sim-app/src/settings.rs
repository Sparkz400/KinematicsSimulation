//! What the window remembers between starts: the language, the theme, the unit switches, the speed, and the config
//! or machine file last opened with the machine picked. A small TOML file in the user's config folder, or where
//! `SIM_APP_SETTINGS` points. Nothing here reads the environment or the disk of its own accord, so that the tests
//! and the developer hooks can keep clear of the user's file (`path`).

use crate::formula::Formula;
use crate::model::Message;
use std::path::{Path, PathBuf};

/// Where the 3D view's camera stood, by a name of the user's: angles in rad, places in m.
#[derive(Debug, Clone, PartialEq)]
pub struct SavedView {
    pub name: String,
    /// The id of the machine it is of.
    pub machine: String,
    pub yaw: f64,
    pub pitch: f64,
    pub distance: f64,
    pub target: [f64; 3],
    pub parallel: bool,
}

/// The values kept; `None` where the file has none (a first start), so that the default shows.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Settings {
    pub lang: Option<String>,
    pub light: Option<bool>,
    /// How much the 3D view asks of the graphics card: low, medium or high.
    pub quality: Option<String>,
    /// Motion blur, and edges smoothed over time.
    pub motion_blur: Option<bool>,
    pub adaptive: Option<bool>,
    pub steady_edges: Option<bool>,
    /// The 3D view ray traced as it runs (`live`).
    pub ray_tracing: Option<bool>,
    /// What the parts are coloured by (`field::Field::id`).
    pub field: Option<String>,
    /// The user's folder of makers' CAD files (`maker_cad`).
    pub cad_folder: Option<String>,
    /// What is shown round the machine (`hall::Surroundings`), by name, separated by commas.
    pub surroundings: Option<String>,
    /// All rows of the 3D view's controls shown.
    pub view_controls: Option<bool>,
    pub rpm: Option<bool>,
    pub mm: Option<bool>,
    /// Files for other programs, and what is copied, have a decimal comma.
    pub comma: Option<bool>,
    pub speed: Option<f64>,
    /// How large the window's text is, 1 as made; and the colours that tell apart for the colour blind too.
    pub text_size: Option<f64>,
    pub distinct: Option<bool>,
    /// The machine's sound is on, and how loud, 0 to 1.
    pub sound: Option<bool>,
    pub volume: Option<f64>,
    /// The 3D view is recorded at 60 frames a second in place of 30.
    pub smooth_video: Option<bool>,
    /// Where recordings, exports and reports go, in place of the system's own folders for them (`places`).
    pub folder: Option<String>,
    /// The ffmpeg that makes the films, where the user has chosen one (`film::find_ffmpeg`).
    pub ffmpeg: Option<String>,
    /// The user's formulas over the scopes' signals.
    pub formulas: Option<Vec<Formula>>,
    /// The 3D views the user saved, of all machines.
    pub views: Option<Vec<SavedView>>,
    /// The config or machine file last opened or saved, and the id of the machine that was shown.
    pub config_file: Option<String>,
    pub machine: Option<String>,
    /// The simple mode in place of the expert's panels (`starts_simple`), and its first-run hints seen or skipped.
    pub simple: Option<bool>,
    pub hints_seen: Option<bool>,
    /// The simple mode's price of a kWh and hours a machine runs in a year.
    pub kwh_price: Option<f64>,
    pub hours_per_year: Option<f64>,
}

impl Settings {
    /// The settings in `text`; a text that is no TOML, or of another version of the file, is refused.
    pub fn parse(text: &str) -> Result<Self, Message> {
        use sim_core::upgrade::{Kind, upgrade};
        let upgraded = upgrade(Kind::Settings, text).map_err(|e| match e {
            sim_core::ConfigError::Parse(e) => ("ui-settings-ignored", e),
            _ => ("ui-settings-outdated", String::new()),
        })?;
        let text = upgraded.as_ref().map_or(text, |(text, _)| text);
        let table = text.parse::<toml::Table>().map_err(|e| ("ui-settings-ignored", e.message().to_string()))?;
        let text = |key: &str| table.get(key).and_then(toml::Value::as_str).map(str::to_string);
        let flag = |key: &str| table.get(key).and_then(toml::Value::as_bool);
        let number = |key: &str| table.get(key).and_then(toml::Value::as_float).filter(|x| x.is_finite() && *x >= 0.0);
        let formulas = table.get("formula").and_then(toml::Value::as_array).map(|list| {
            let formula = |f: &toml::Value| {
                let text = |key: &str| f.get(key).and_then(toml::Value::as_str).map(str::to_string);
                let comma = f.get("decimal_comma").and_then(toml::Value::as_bool).unwrap_or(false);
                Some(Formula { name: text("name")?, text: text("text")?, comma })
            };
            list.iter().filter_map(formula).collect()
        });
        let views = table.get("view").and_then(toml::Value::as_array).map(|list| {
            let view = |v: &toml::Value| {
                let text = |key: &str| v.get(key).and_then(toml::Value::as_str).map(str::to_string);
                let number = |key: &str| v.get(key).and_then(toml::Value::as_float).filter(|x| x.is_finite());
                Some(SavedView {
                    name: text("name")?,
                    machine: text("machine")?,
                    yaw: number("yaw_rad")?,
                    pitch: number("pitch_rad")?,
                    distance: number("distance_m").filter(|d| *d > 0.0)?,
                    target: [number("x_m")?, number("y_m")?, number("z_m")?],
                    parallel: v.get("parallel").and_then(toml::Value::as_bool).unwrap_or(false),
                })
            };
            list.iter().filter_map(view).collect()
        });
        Ok(Self {
            formulas,
            views,
            lang: text("language"),
            light: flag("light"),
            quality: text("quality"),
            motion_blur: flag("motion_blur"),
            adaptive: flag("adaptive"),
            steady_edges: flag("steady_edges"),
            ray_tracing: flag("ray_tracing"),
            field: text("part_colours"),
            surroundings: text("surroundings"),
            cad_folder: text("cad_folder"),
            view_controls: flag("view_controls"),
            rpm: flag("rpm"),
            mm: flag("mm"),
            comma: flag("decimal_comma"),
            text_size: number("text_size"),
            distinct: flag("distinct_colours"),
            sound: flag("sound"),
            volume: number("volume"),
            smooth_video: flag("smooth_video"),
            folder: text("folder").filter(|f| !f.trim().is_empty()),
            ffmpeg: text("ffmpeg").filter(|f| !f.trim().is_empty()),
            speed: table.get("speed").and_then(toml::Value::as_float).filter(|s| s.is_finite() && *s > 0.0),
            config_file: text("config_file").filter(|f| !f.is_empty()),
            machine: text("machine"),
            simple: flag("simple"),
            hints_seen: flag("hints_seen"),
            kwh_price: number("kwh_price"),
            hours_per_year: number("hours_per_year"),
        })
    }

    /// Whether the window opens in the simple mode: as it was left; before the first choice, simple for a new user, who
    /// has no settings file, and the expert's panels for whoever has one from before there was a simple mode, or one
    /// that could not be read.
    pub fn starts_simple(&self, has_file: bool) -> bool {
        self.simple.unwrap_or(!has_file)
    }

    pub fn to_text(&self) -> String {
        let mut table = toml::Table::new();
        table.insert("version".into(), sim_core::upgrade::Kind::Settings.current().into());
        let strings = [
            ("language", &self.lang),
            ("quality", &self.quality),
            ("part_colours", &self.field),
            ("surroundings", &self.surroundings),
            ("cad_folder", &self.cad_folder),
            ("config_file", &self.config_file),
            ("machine", &self.machine),
            ("folder", &self.folder),
            ("ffmpeg", &self.ffmpeg),
        ];
        for (key, value) in strings {
            if let Some(value) = value {
                table.insert(key.into(), value.clone().into());
            }
        }
        let flags = [
            ("light", self.light),
            ("motion_blur", self.motion_blur),
            ("adaptive", self.adaptive),
            ("steady_edges", self.steady_edges),
            ("ray_tracing", self.ray_tracing),
            ("view_controls", self.view_controls),
            ("rpm", self.rpm),
            ("mm", self.mm),
            ("decimal_comma", self.comma),
            ("distinct_colours", self.distinct),
            ("sound", self.sound),
            ("smooth_video", self.smooth_video),
            ("simple", self.simple),
            ("hints_seen", self.hints_seen),
        ];
        for (key, value) in flags {
            if let Some(value) = value {
                table.insert(key.into(), value.into());
            }
        }
        let numbers = [
            ("speed", self.speed),
            ("text_size", self.text_size),
            ("volume", self.volume),
            ("kwh_price", self.kwh_price),
            ("hours_per_year", self.hours_per_year),
        ];
        for (key, value) in numbers {
            if let Some(value) = value {
                table.insert(key.into(), value.into());
            }
        }
        if let Some(formulas) = self.formulas.as_ref().filter(|list| !list.is_empty()) {
            let formula = |f: &Formula| {
                let mut table = toml::Table::new();
                table.insert("name".into(), f.name.clone().into());
                table.insert("text".into(), f.text.clone().into());
                table.insert("decimal_comma".into(), f.comma.into());
                toml::Value::Table(table)
            };
            table.insert("formula".into(), formulas.iter().map(formula).collect::<Vec<_>>().into());
        }
        if let Some(views) = self.views.as_ref().filter(|list| !list.is_empty()) {
            let view = |v: &SavedView| {
                let mut table = toml::Table::new();
                table.insert("name".into(), v.name.clone().into());
                table.insert("machine".into(), v.machine.clone().into());
                let numbers = [("yaw_rad", v.yaw), ("pitch_rad", v.pitch), ("distance_m", v.distance)];
                let place = ["x_m", "y_m", "z_m"].into_iter().zip(v.target);
                numbers.into_iter().chain(place).for_each(|(key, n)| _ = table.insert(key.into(), n.into()));
                table.insert("parallel".into(), v.parallel.into());
                toml::Value::Table(table)
            };
            table.insert("view".into(), views.iter().map(view).collect::<Vec<_>>().into());
        }
        table.to_string()
    }
}

/// The file the settings are kept in, from the environment `env` (a lookup by name): `SIM_APP_SETTINGS` where set;
/// else none while the screenshot hook runs or in a test, which must not read or write the user's file; else the app's
/// folder in the user's config folder (`APPDATA` on Windows, `XDG_CONFIG_HOME` or `~/.config` elsewhere,
/// `~/Library/Application Support` on macOS). `None` where the environment names no such folder.
pub fn path(env: impl Fn(&str) -> Option<String>) -> Option<PathBuf> {
    if let Some(file) = env("SIM_APP_SETTINGS").filter(|f| !f.is_empty()) {
        return Some(file.into());
    }
    if cfg!(test) || env("SIM_APP_SCREENSHOT").is_some() {
        return None;
    }
    let home = || env("HOME").filter(|h| !h.is_empty()).map(PathBuf::from);
    let folder = if cfg!(windows) {
        env("APPDATA").filter(|a| !a.is_empty()).map(PathBuf::from)
    } else if cfg!(target_os = "macos") {
        home().map(|h| h.join("Library").join("Application Support"))
    } else {
        env("XDG_CONFIG_HOME")
            .filter(|x| !x.is_empty())
            .map(PathBuf::from)
            .or_else(|| home().map(|h| h.join(".config")))
    };
    folder.map(|f| f.join("KinematicsSimulation").join("settings.toml"))
}

/// The settings stored in `path`: none where there is no file yet; where it cannot be read, is no TOML or is of
/// another version, none either, and the message that says so.
pub fn load(path: &Path) -> (Settings, Option<Message>) {
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return (Settings::default(), None),
        Err(e) => return (Settings::default(), Some(("ui-settings-ignored", format!("{}: {e}", path.display())))),
    };
    match Settings::parse(&text) {
        Ok(settings) => (settings, None),
        Err((key, detail)) => {
            let detail =
                if detail.is_empty() { path.display().to_string() } else { format!("{}: {detail}", path.display()) };
            (Settings::default(), Some((key, detail)))
        }
    }
}

pub fn save(path: &Path, settings: &Settings) -> Result<(), Message> {
    let written = path
        .parent()
        .filter(|folder| !folder.as_os_str().is_empty())
        .map_or(Ok(()), std::fs::create_dir_all)
        .and_then(|()| sim_core::files::write_atomic(path, settings.to_text()));
    written.map_err(|e| ("ui-settings-unsaved", format!("{}: {e}", path.display())))
}

/// The language to start in: the environment's `SIM_APP_LANG` first, then the stored one, then the system's, then
/// the first of `languages`; one of them that the app does not have is passed over.
pub fn language(
    languages: &'static [&'static str],
    asked: Option<&str>,
    stored: Option<&str>,
    system: Option<&str>,
) -> &'static str {
    [asked, stored, system]
        .into_iter()
        .flatten()
        .find_map(|wanted| languages.iter().copied().find(|l| *l == wanted))
        .unwrap_or(languages[0])
}

/// The system's language code from the locale variables (`LC_ALL`, `LC_MESSAGES`, `LANG`; "de_DE.UTF-8" is "de"),
/// where there are any. Windows has none of them: the app stays English there.
pub fn system_language(env: impl Fn(&str) -> Option<String>) -> Option<String> {
    ["LC_ALL", "LC_MESSAGES", "LANG"].into_iter().find_map(|name| {
        let locale = env(name).filter(|l| !l.is_empty() && l != "C" && l != "POSIX")?;
        Some(locale.split(['_', '.', '@']).next()?.to_ascii_lowercase())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp(name: &str) -> PathBuf {
        let folder = std::env::temp_dir().join(format!("sim-app-settings-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&folder);
        folder.join("settings.toml")
    }

    fn stored() -> Settings {
        Settings {
            lang: Some("de".into()),
            light: Some(true),
            quality: Some("high".into()),
            motion_blur: Some(true),
            adaptive: Some(true),
            steady_edges: Some(false),
            ray_tracing: Some(true),
            field: Some("stress".into()),
            surroundings: Some("hall,person".into()),
            cad_folder: Some("D:\\CAD \"new\"".into()),
            view_controls: Some(true),
            rpm: Some(true),
            mm: Some(false),
            comma: Some(true),
            speed: Some(0.25),
            text_size: Some(1.25),
            distinct: Some(true),
            sound: Some(true),
            volume: Some(0.25),
            smooth_video: Some(true),
            folder: Some("my exports".into()),
            ffmpeg: Some("C:\\tools\\ffmpeg.exe".into()),
            views: Some(vec![SavedView {
                name: "Kopf".into(),
                machine: "some-machine".into(),
                yaw: 0.1f32 as f64,
                pitch: -0.25,
                distance: 1.5,
                target: [0.0, -0.5, 2.0],
                parallel: true,
            }]),
            formulas: Some(vec![Formula { name: "Power".into(), text: "1,5*motor.a.torque".into(), comma: true }]),
            config_file: Some("my machine.toml".into()),
            machine: Some("some-machine".into()),
            simple: Some(true),
            hints_seen: Some(true),
            kwh_price: Some(0.25),
            hours_per_year: Some(6000.0),
        }
    }

    /// A new user, who has no settings file, starts in the simple mode; a file from before there was one, or one that
    /// cannot be read, keeps the expert's panels; and what was chosen stays.
    #[test]
    fn a_new_user_starts_simple_and_a_file_from_before_keeps_the_expert_panels() {
        let file = temp("simple");
        let starts = |file: &Path| load(file).0.starts_simple(file.exists());
        assert!(starts(&file), "no file: a new user");
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(&file, "version = 1\nlanguage = \"de\"\nspeed = 1.0\n").unwrap();
        assert!(!starts(&file), "a file of the version before");
        std::fs::write(&file, "version = [oops").unwrap();
        assert!(!starts(&file), "a file that cannot be read is no new user");
        for simple in [true, false] {
            save(&file, &Settings { simple: Some(simple), ..stored() }).unwrap();
            assert_eq!(starts(&file), simple, "as it was left");
        }
    }

    /// What is stored comes back, from a folder that did not exist; the language and the theme with it.
    #[test]
    fn what_is_saved_is_loaded_again() {
        let file = temp("roundtrip");
        save(&file, &stored()).unwrap();
        assert_eq!(load(&file), (stored(), None));
        assert_eq!(load(&temp("none")), (Settings::default(), None), "no file yet is no message");
    }

    /// The environment's language beats the stored one, which beats the system's; a language the app lacks is passed
    /// over; with none of them, English.
    #[test]
    fn the_language_comes_from_the_environment_then_the_file_then_the_system() {
        let langs = &["en", "de"];
        assert_eq!(language(langs, Some("en"), Some("de"), Some("de")), "en");
        assert_eq!(language(langs, None, Some("de"), None), "de");
        assert_eq!(language(langs, None, None, Some("de")), "de");
        assert_eq!(language(langs, Some("xx"), Some("yy"), Some("fr")), "en");
        let env = |name: &str| (name == "LANG").then(|| "de_DE.UTF-8".to_string());
        assert_eq!(system_language(env).as_deref(), Some("de"));
        assert_eq!(system_language(|_| Some("C".into())), None);
        assert_eq!(system_language(|_| None), None);
    }

    /// A file that is no TOML, or is of another version, is ignored with a message, and so is one that cannot be read
    /// as a file (a folder).
    #[test]
    fn a_broken_or_outdated_file_is_ignored_with_a_message() {
        let file = temp("broken");
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(&file, "language = [oops").unwrap();
        let (settings, message) = load(&file);
        assert_eq!((settings, message.map(|m| m.0)), (Settings::default(), Some("ui-settings-ignored")));
        std::fs::write(&file, "version = 99\nlanguage = \"de\"\n").unwrap();
        let (settings, message) = load(&file);
        assert_eq!((settings, message.map(|m| m.0)), (Settings::default(), Some("ui-settings-outdated")));
        std::fs::write(&file, "language = \"de\"\n").unwrap();
        assert_eq!(load(&file).1.map(|m| m.0), Some("ui-settings-outdated"), "a file without a version");
        assert_eq!(load(file.parent().unwrap()).1.map(|m| m.0), Some("ui-settings-ignored"));
    }

    /// Tests and the screenshot hook have no file of their own unless one is named; the user's is never theirs.
    #[test]
    fn the_file_is_where_the_environment_says_and_never_the_users_in_a_test() {
        let with = |pairs: &'static [(&str, &str)]| {
            move |name: &str| pairs.iter().find(|(k, _)| *k == name).map(|(_, v)| v.to_string())
        };
        assert_eq!(path(with(&[("SIM_APP_SETTINGS", "x.toml")])), Some(PathBuf::from("x.toml")));
        assert_eq!(path(with(&[("APPDATA", "a"), ("HOME", "h"), ("XDG_CONFIG_HOME", "x")])), None, "under test");
    }
}
