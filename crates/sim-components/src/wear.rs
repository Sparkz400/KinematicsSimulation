//! The wear a part of any machine can have (`wear.toml`): per kind, the config values it scales and the law that gives the
//! factor at severity 1 (`faults.toml`). The rules look the machine's config over by key, so no machine has code for it.

use sim_core::Config;
use std::sync::OnceLock;

/// What a law gives: the factor the values are multiplied by at severity 1, or an amount added to them (backlash that starts from
/// zero has nothing to scale).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Mode {
    #[default]
    Scale,
    Add,
}

/// Values of the config that a law changes together.
#[derive(Debug, Clone, serde::Deserialize)]
pub struct Group {
    /// Dotted config paths, `*` for any run of characters and `?` for one.
    pub keys: Vec<String>,
    pub law: String,
    #[serde(default)]
    pub mode: Mode,
}

/// One kind of wear or failure.
#[derive(Debug, Clone, serde::Deserialize)]
pub struct Rule {
    pub part: String,
    pub kind: String,
    /// The law (`faults.toml`) that gives the factor on the values at severity 1 (or the amount added, with `mode = "add"`).
    pub law: String,
    #[serde(default)]
    pub mode: Mode,
    /// Dotted config paths, `*` for any run of characters and `?` for one.
    pub keys: Vec<String>,
    /// Effect switches of which one at least has to be on for the values to count; none: always.
    #[serde(default)]
    pub needs_any: Vec<String>,
    /// Config values with which the rule does not apply, as the machine then has its own in their place.
    #[serde(default)]
    pub without: Vec<String>,
    /// A failure that has no half: the law's full change from severity 0.5 up, none below (a seized joint, a parted belt).
    #[serde(default)]
    pub discrete: bool,
    /// Whether the maintenance slider sets it: not where it would count a value twice (the guide's own friction law beside the
    /// general lubrication loss) or say the opposite of another (a belt that hardens beside one that softens).
    #[serde(default = "yes")]
    pub slider: bool,
    /// Further values with laws of their own that the same fault changes (a belt that hardens gets stiffer and less damped).
    #[serde(default)]
    pub also: Vec<Group>,
}

fn yes() -> bool {
    true
}

#[derive(serde::Deserialize)]
struct File {
    wear: Vec<Rule>,
}

/// Every rule, as shipped.
pub fn rules() -> &'static [Rule] {
    static RULES: OnceLock<Vec<Rule>> = OnceLock::new();
    RULES.get_or_init(|| toml::from_str::<File>(include_str!("../wear.toml")).expect("wear.toml reads").wear)
}

/// The rule for a kind of wear of a part.
pub fn find(part: &str, kind: &str) -> Option<&'static Rule> {
    rules().iter().find(|r| r.part == part && r.kind == kind)
}

/// The rule a fault's part and kind name, and the selector where the part is one of a kind (`guide.x`: the rule `guide`, the values of
/// the x axis): a key is selected when one of its dotted segments is the selector or its first segment ends in `_<selector>`.
pub fn resolve<'a>(part: &'a str, kind: &str) -> Option<(&'static Rule, Option<&'a str>)> {
    if let Some(rule) = find(part, kind) {
        return Some((rule, None));
    }
    let (base, selector) = part.split_once('.')?;
    find(base, kind).map(|rule| (rule, Some(selector)))
}

/// Whether a key belongs to what `selector` names.
fn selected(key: &str, selector: &str) -> bool {
    let mut segments = key.split('.');
    let first = segments.next().unwrap_or("");
    first.ends_with(&format!("_{selector}")) || key.split('.').any(|s| s == selector)
}

/// The parts the rules name, each with its kinds in file order.
pub fn parts() -> Vec<(&'static str, Vec<&'static str>)> {
    let mut out: Vec<(&str, Vec<&str>)> = Vec::new();
    for r in rules() {
        match out.iter_mut().find(|(p, _)| *p == r.part) {
            Some((_, kinds)) => kinds.push(&r.kind),
            None => out.push((&r.part, vec![&r.kind])),
        }
    }
    out
}

impl Group {
    /// The config values of `cfg` the group changes, sorted; with a selector, those it selects. The sections `bounds.*` (limits the
    /// parameter panel keeps) are not values.
    pub fn keys_in(&self, cfg: &Config, selector: Option<&str>) -> Vec<String> {
        let mut keys: Vec<String> = cfg
            .number_keys()
            .into_iter()
            .filter(|k| !k.starts_with("bounds.") && self.keys.iter().any(|pattern| matches(pattern, k)))
            .filter(|k| selector.is_none_or(|s| selected(k, s)))
            .collect();
        keys.sort();
        keys
    }

    /// The factor and the amount added to a value at the severity `stepped` (0 to 1), for the law's value `law`.
    pub fn change(&self, law: f64, stepped: f64) -> (f64, f64) {
        match self.mode {
            Mode::Scale => (1.0 + stepped * (law - 1.0), 0.0),
            Mode::Add => (1.0, stepped * law),
        }
    }
}

impl Rule {
    /// The rule's own group first, then the `also` ones.
    pub fn groups(&self) -> Vec<Group> {
        let own = Group { keys: self.keys.clone(), law: self.law.clone(), mode: self.mode };
        std::iter::once(own).chain(self.also.iter().cloned()).collect()
    }

    /// The config values of `cfg` the rule changes, in the config's order.
    pub fn keys_in(&self, cfg: &Config) -> Vec<String> {
        self.keys_for(cfg, None)
    }

    /// As `keys_in`, with the selector of a part (`guide.x`).
    pub fn keys_for(&self, cfg: &Config, selector: Option<&str>) -> Vec<String> {
        if !self.applies(cfg) {
            return Vec::new();
        }
        let mut keys: Vec<String> = self.groups().iter().flat_map(|g| g.keys_in(cfg, selector)).collect();
        keys.sort();
        keys.dedup();
        keys
    }

    /// Whether the rule would change something in `cfg`: the effect is on, and some value is there that a scale does not leave at zero.
    pub fn active(&self, cfg: &Config, selector: Option<&str>) -> bool {
        self.effect_on(cfg)
            && self.applies(cfg)
            && self.groups().iter().any(|g| {
                g.keys_in(cfg, selector).iter().any(|k| {
                    g.mode == Mode::Add
                        || cfg
                            .f64(k)
                            .map(|v| v != 0.0)
                            .unwrap_or_else(|_| cfg.f64s(k).is_ok_and(|vs| vs.iter().any(|v| *v != 0.0)))
                })
            })
    }

    /// Whether the machine has nothing of its own in the values' place (`without`).
    fn applies(&self, cfg: &Config) -> bool {
        !self.without.iter().any(|key| cfg.get(key).is_ok())
    }

    /// Whether the config has an effect on for the values to count (always, where the rule names none).
    pub fn effect_on(&self, cfg: &Config) -> bool {
        self.needs_any.is_empty() || self.needs_any.iter().any(|e| cfg.bool(&format!("effects.{e}")) == Ok(true))
    }
}

/// `pattern` with `*` for any run of characters and `?` for one, against all of `text`.
pub fn matches(pattern: &str, text: &str) -> bool {
    fn go(p: &[u8], t: &[u8]) -> bool {
        match p.split_first() {
            None => t.is_empty(),
            Some((b'*', rest)) => (0..=t.len()).any(|n| go(rest, &t[n..])),
            Some((b'?', rest)) => !t.is_empty() && go(rest, &t[1..]),
            Some((c, rest)) => t.first() == Some(c) && go(rest, &t[1..]),
        }
    }
    go(pattern.as_bytes(), text.as_bytes())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The patterns by hand: `?` is one character, `*` any run, the whole key.
    #[test]
    fn a_pattern_matches_the_whole_key_with_star_and_question_mark() {
        assert!(matches("friction_?.coulomb_n", "friction_x.coulomb_n"));
        assert!(!matches("friction_?.coulomb_n", "friction_xy.coulomb_n"));
        assert!(!matches("friction_?.coulomb_n", "bounds.friction_x.coulomb_n"));
        assert!(matches("gearbox.*.stiffness_nm_rad", "gearbox.ma.stiffness_nm_rad"));
        assert!(!matches("gearbox.*.stiffness_nm_rad", "gearbox.stiffness_nm_rad"));
        assert!(matches("upper_arm.*stiffness*", "upper_arm.bending_stiffness_nm_rad"));
    }

    /// Every rule has a law the shipped file has, and a part and kind of its own.
    #[test]
    fn every_rule_names_a_law_the_shipped_file_has_and_none_is_listed_twice() {
        let cfg = Config::parse(&format!("format_version = {}\n", sim_core::config::FORMAT_VERSION)).unwrap();
        for (i, r) in rules().iter().enumerate() {
            assert!(crate::inject::law(&cfg, &r.law).is_ok(), "{}: {}", r.kind, r.law);
            assert!(rules()[..i].iter().all(|o| (&o.part, &o.kind) != (&r.part, &r.kind)), "{}/{}", r.part, r.kind);
        }
    }
}
