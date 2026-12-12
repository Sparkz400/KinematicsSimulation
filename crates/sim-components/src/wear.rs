//! The wear a part of any machine can have (`wear.toml`): per kind, the config values it scales and the law that gives the
//! factor at severity 1 (`faults.toml`). The rules look the machine's config over by key, so no machine has code for it.

use sim_core::Config;
use std::sync::OnceLock;

/// One kind of wear.
#[derive(Debug, Clone, serde::Deserialize)]
pub struct Rule {
    pub part: String,
    pub kind: String,
    /// The law (`faults.toml`) that gives the factor on the values at severity 1.
    pub law: String,
    /// Dotted config paths, `*` for any run of characters and `?` for one.
    pub keys: Vec<String>,
    /// Effect switches of which one at least has to be on for the values to count; none: always.
    #[serde(default)]
    pub needs_any: Vec<String>,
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

impl Rule {
    /// The config values of `cfg` the rule scales, in the config's order. A config that is a machine's own: the sections
    /// `bounds.*` (limits the parameter panel keeps) are not values.
    pub fn keys_in(&self, cfg: &Config) -> Vec<String> {
        let mut keys: Vec<String> = cfg
            .number_keys()
            .into_iter()
            .filter(|k| !k.starts_with("bounds.") && self.keys.iter().any(|pattern| matches(pattern, k)))
            .collect();
        keys.sort();
        keys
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
