//! The performance level of the machine's stop function after ISO 13849-1:2023: what the risk asks for (PLr), and what the
//! chain of a sensor, a logic and what switches off reaches, each from its maker's figure or from its architecture:
//! category, mean time to a dangerous failure, diagnostic coverage and measures against a common cause. An estimate
//! for the layout, no proof: that also wants the software, the systematic failures and a validation.
//!
//! What the edition of 2023 changed is taken from its authors at the IFA ("Fourth edition of EN ISO 13849-1", DGUV p022540),
//! not from the standard's own text: the simplified procedure and Annex K stayed but for two things, the conditions on
//! the tests of category 2 hold everywhere, and no level e rests on fault exclusions alone. So the numbers of 2015 stand.

use crate::finding::{Finding, Findings};
use crate::practice::{assumed, choice, keys_of, number, positive, switch, value};
use sim_core::{Config, ConfigError};

/// The categories of `stop_input.category` and its like, in the order of `Category`.
pub const CATEGORIES: [&str; 5] = ["B", "1", "2", "3", "4"];
/// The levels and the highest probability of a dangerous failure per hour of each (Table 2 of the standard).
const LEVELS: [(&str, f64); 5] = [("a", 1e-4), ("b", 1e-5), ("c", 3e-6), ("d", 1e-6), ("e", 1e-7)];
const HOURS_PER_YEAR: f64 = 8760.0;
/// The points Annex F asks for from category 2 on.
const COMMON_CAUSE_POINTS: f64 = 65.0;
/// Category 2 is tested this many times as often as it is asked for (or on demand, before the hazard); down to a quarter of it
/// its failures count 1.1 times (IFA Report 2/2017e, on Annex K).
const TESTS_PER_DEMAND: f64 = 100.0;
const FEWEST_TESTS_PER_DEMAND: f64 = 25.0;
const RARELY_TESTED: f64 = 1.1;
/// How long the standard takes a safety function to be used, years.
const MISSION_YEARS: f64 = 20.0;

/// ISO 13849-1, Table K.1, as Omron reprints it (Safety Solution Advanced Guide, Y221-E1, edition 2015): per mean time to a dangerous
/// failure of a channel (years) the probability of a dangerous failure per hour of category 2 with low and with medium
/// diagnostic coverage, and of category 3 with the same. Low is calculated with 60 %, medium with 90 %. Categories B and 1
/// are 1 / MTTFd.
const TABLE_K1: [(f64, [f64; 4]); 38] = [
    (3.0, [2.58e-5, 1.99e-5, 1.26e-5, 6.09e-6]),
    (3.3, [2.33e-5, 1.79e-5, 1.13e-5, 5.41e-6]),
    (3.6, [2.13e-5, 1.62e-5, 1.03e-5, 4.86e-6]),
    (3.9, [1.95e-5, 1.48e-5, 9.37e-6, 4.40e-6]),
    (4.3, [1.76e-5, 1.33e-5, 8.39e-6, 3.89e-6]),
    (4.7, [1.60e-5, 1.20e-5, 7.58e-6, 3.48e-6]),
    (5.1, [1.47e-5, 1.10e-5, 6.91e-6, 3.15e-6]),
    (5.6, [1.33e-5, 9.87e-6, 6.21e-6, 2.80e-6]),
    (6.2, [1.19e-5, 8.80e-6, 5.53e-6, 2.47e-6]),
    (6.8, [1.08e-5, 7.93e-6, 4.98e-6, 2.20e-6]),
    (7.5, [9.75e-6, 7.10e-6, 4.45e-6, 1.95e-6]),
    (8.2, [8.87e-6, 6.43e-6, 4.02e-6, 1.74e-6]),
    (9.1, [7.94e-6, 5.71e-6, 3.57e-6, 1.53e-6]),
    (10.0, [7.18e-6, 5.14e-6, 3.21e-6, 1.36e-6]),
    (11.0, [6.44e-6, 4.53e-6, 2.81e-6, 1.18e-6]),
    (12.0, [5.84e-6, 4.04e-6, 2.49e-6, 1.04e-6]),
    (13.0, [5.33e-6, 3.64e-6, 2.23e-6, 9.21e-7]),
    (15.0, [4.53e-6, 3.01e-6, 1.82e-6, 7.44e-7]),
    (16.0, [4.21e-6, 2.77e-6, 1.67e-6, 6.76e-7]),
    (18.0, [3.68e-6, 2.37e-6, 1.41e-6, 5.67e-7]),
    (20.0, [3.26e-6, 2.06e-6, 1.22e-6, 4.85e-7]),
    (22.0, [2.93e-6, 1.82e-6, 1.07e-6, 4.21e-7]),
    (24.0, [2.65e-6, 1.62e-6, 9.47e-7, 3.70e-7]),
    (27.0, [2.32e-6, 1.39e-6, 8.04e-7, 3.10e-7]),
    (30.0, [2.06e-6, 1.21e-6, 6.94e-7, 2.65e-7]),
    (33.0, [1.85e-6, 1.06e-6, 5.94e-7, 2.30e-7]),
    (36.0, [1.67e-6, 9.39e-7, 5.16e-7, 2.01e-7]),
    (39.0, [1.53e-6, 8.40e-7, 4.53e-7, 1.78e-7]),
    (43.0, [1.37e-6, 7.34e-7, 3.87e-7, 1.54e-7]),
    (47.0, [1.24e-6, 6.49e-7, 3.35e-7, 1.34e-7]),
    (51.0, [1.13e-6, 5.80e-7, 2.93e-7, 1.19e-7]),
    (56.0, [1.02e-6, 5.10e-7, 2.52e-7, 1.03e-7]),
    (62.0, [9.06e-7, 4.43e-7, 2.13e-7, 8.84e-8]),
    (68.0, [8.17e-7, 3.90e-7, 1.84e-7, 7.68e-8]),
    (75.0, [7.31e-7, 3.40e-7, 1.57e-7, 6.62e-8]),
    (82.0, [6.61e-7, 3.01e-7, 1.35e-7, 5.79e-8]),
    (91.0, [5.88e-7, 2.61e-7, 1.14e-7, 4.94e-8]),
    (100.0, [5.28e-7, 2.29e-7, 1.01e-7, 4.29e-8]),
];
/// The same of category 4 (diagnostic coverage 99 %).
const TABLE_K1_CATEGORY_4: [(f64, f64); 49] = [
    (30.0, 9.54e-8),
    (33.0, 8.57e-8),
    (36.0, 7.77e-8),
    (39.0, 7.11e-8),
    (43.0, 6.37e-8),
    (47.0, 5.76e-8),
    (51.0, 5.26e-8),
    (56.0, 4.73e-8),
    (62.0, 4.22e-8),
    (68.0, 3.80e-8),
    (75.0, 3.41e-8),
    (82.0, 3.08e-8),
    (91.0, 2.74e-8),
    (100.0, 2.47e-8),
    (110.0, 2.23e-8),
    (120.0, 2.03e-8),
    (130.0, 1.87e-8),
    (150.0, 1.61e-8),
    (160.0, 1.50e-8),
    (180.0, 1.33e-8),
    (200.0, 1.19e-8),
    (220.0, 1.08e-8),
    (240.0, 9.81e-9),
    (270.0, 8.67e-9),
    (300.0, 7.76e-9),
    (330.0, 7.04e-9),
    (360.0, 6.44e-9),
    (390.0, 5.94e-9),
    (430.0, 5.38e-9),
    (470.0, 4.91e-9),
    (510.0, 4.52e-9),
    (560.0, 4.11e-9),
    (620.0, 3.70e-9),
    (680.0, 3.37e-9),
    (750.0, 3.05e-9),
    (820.0, 2.79e-9),
    (910.0, 2.51e-9),
    (1000.0, 2.28e-9),
    (1100.0, 2.07e-9),
    (1200.0, 1.90e-9),
    (1300.0, 1.75e-9),
    (1500.0, 1.51e-9),
    (1600.0, 1.42e-9),
    (1800.0, 1.26e-9),
    (2000.0, 1.13e-9),
    (2200.0, 1.03e-9),
    (2300.0, 9.85e-10),
    (2400.0, 9.44e-10),
    (2500.0, 9.06e-10),
];

/// The level the risk asks for, 0 to 4 for a to e (the graph of Annex A): severity, exposure and avoidance, 0 for the
/// lesser one of each.
pub fn required([severity, exposure, avoidance]: [usize; 3]) -> usize {
    if severity == 0 { exposure + avoidance } else { 2 + exposure + avoidance }
}

/// The level a probability of a dangerous failure per hour lies in; `None` from 1e-4 on.
pub fn level(pfh: f64) -> Option<usize> {
    LEVELS.iter().rposition(|l| pfh < l.1)
}

/// One part of the chain, from its architecture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Architecture {
    /// By its place in `CATEGORIES`.
    pub category: usize,
    /// Mean time to a dangerous failure of one channel, years.
    pub mttfd: f64,
    pub coverage: f64,
    pub common_cause: f64,
    /// Category 2 only: mean time to a dangerous failure of the channel that tests, years, and the tests per demand.
    pub test_mttfd: f64,
    pub tests_per_demand: f64,
}

impl Architecture {
    /// The probability of a dangerous failure per hour, from the next lower row of the table. `None` where the category's
    /// demands are not met: a channel of at least 3 years (30 in the categories 1 and 4), a coverage of at least 60 % in 2
    /// and 3 and 99 % in 4, and 65 points against a common cause from 2 on; in 2 `tested`.
    pub fn failures_per_hour(&self) -> Option<f64> {
        // A channel counts for at most 100 years, in category 4 for 2500.
        let years = self.mttfd.min(if self.category == 4 { 2500.0 } else { 100.0 });
        let least = if matches!(self.category, 1 | 4) { 30.0 } else { 3.0 };
        let covered = [0.0, 0.0, 0.60, 0.60, 0.99][self.category];
        if (self.category == 2 && !self.tested())
            || years < least
            || self.coverage < covered
            || (self.category >= 2 && self.common_cause < COMMON_CAUSE_POINTS)
        {
            return None;
        }
        let medium = usize::from(self.coverage >= 0.90);
        match self.category {
            // Category B is worth 30 years at most: above, it would be category 1.
            0 => Some(1.0 / (years.min(30.0) * HOURS_PER_YEAR)),
            1 => Some(1.0 / (years * HOURS_PER_YEAR)),
            4 => TABLE_K1_CATEGORY_4.iter().rfind(|r| r.0 <= years).map(|r| r.1),
            c => {
                let rarely = c == 2 && self.tests_per_demand < TESTS_PER_DEMAND;
                let row = TABLE_K1.iter().rfind(|r| r.0 <= years)?;
                Some(row.1[2 * (c - 2) + medium] * if rarely { RARELY_TESTED } else { 1.0 })
            }
        }
    }

    /// What category 2 asks of its tests: often enough, and by a channel that lasts more than half as long as the tested one.
    fn tested(&self) -> bool {
        self.tests_per_demand >= FEWEST_TESTS_PER_DEMAND && self.test_mttfd > 0.5 * self.mttfd
    }

    /// The highest level the category allows, 0 to 4.
    fn highest(&self) -> usize {
        [1, 2, 3, 4, 4][self.category]
    }
}

/// The numbers of a key that has one or a list, without the zeros that stand for none.
fn numbers(cfg: &Config, key: &str) -> Result<Vec<f64>, ConfigError> {
    let all: Vec<toml::Value> = match value(cfg, key)? {
        toml::Value::Array(list) => list,
        one => vec![one],
    };
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
    let read: Option<Vec<f64>> = all.iter().map(|v| number(v).filter(|v| v.is_finite() && *v >= 0.0)).collect();
    Ok(read.ok_or_else(|| ConfigError::Invalid(key.into()))?.into_iter().filter(|v| *v > 0.0).collect())
}

/// The stop function of `[stop_function]` with its parts `[stop_input]`, `[stop_logic]` and `[stop_output]` in a row.
pub fn study(cfg: &Config) -> Result<Findings, ConfigError> {
    let mut found = Findings::new("performance-title");
    let risk = [("severity", ["S1", "S2"]), ("exposure", ["F1", "F2"]), ("avoidance", ["P1", "P2"])];
    let mut asked = [0; 3];
    for (asked, (key, choices)) in asked.iter_mut().zip(&risk) {
        *asked = choice(cfg, &format!("stop_function.{key}"), choices)?;
    }
    let wanted = required(asked);
    let shown = |level: Option<usize>| level.map_or("PL -".to_string(), |l| format!("PL {}", LEVELS[l].0));
    found.rows.push(Finding::new("required_performance_level", shown(Some(wanted)), LEVELS[wanted].1, "1/h"));
    let of = |key: &str| positive(cfg, &format!("stop_function.{key}"));
    // Operations a year: days times hours over the time between two.
    let operations = of("days_per_year")? * of("hours_per_day")? * of("operations_per_hour")?;
    found.rows.push(Finding::new("operations_per_year", "", operations, "1/a"));
    let mut used: Vec<String> = keys_of("stop_function").collect();
    let (mut sum, mut lowest, mut short, mut wearing) = (0.0, Some(4), Vec::new(), Vec::new());
    let (mut untested, mut excluded) = (Vec::new(), Vec::new());
    for part in ["input", "logic", "output"] {
        let table = format!("stop_{part}");
        let key = |key: &str| format!("{table}.{key}");
        let given = number(cfg, &key("pfh_per_h"), 0.0)?;
        let (pfh, highest) = if switch(cfg, &key("fault_exclusion"))? {
            // No dangerous failure is left to count, but level e must not rest on that alone.
            excluded.push(table.clone());
            (Some(0.0), 3)
        } else if given > 0.0 {
            used.push(key("pfh_per_h"));
            (Some(given), 4)
        } else {
            let cycles = numbers(cfg, &key("b10d_cycles"))?;
            let years = numbers(cfg, &key("mttfd_years"))?;
            if cycles.is_empty() && years.is_empty() {
                return Err(ConfigError::Invalid(key("mttfd_years")));
            }
            // MTTFd = B10d / (0.1 n_op) (Annex C), the parts of a channel in a row.
            let rates = cycles.iter().map(|b| 0.1 * operations / b).chain(years.iter().map(|y| 1.0 / y));
            let mttfd = 1.0 / rates.sum::<f64>();
            let coverage = number(cfg, &key("dc_avg"), 0.0)?;
            if coverage > 1.0 {
                return Err(ConfigError::Invalid(key("dc_avg")));
            }
            let common_cause = number(cfg, &key("ccf_points"), 0.0)?;
            let category = choice(cfg, &key("category"), &CATEGORIES)?;
            let test_mttfd = number(cfg, &key("test_channel_mttfd_years"), 0.0)?;
            // Neither a 0 that stands for none nor what only category 2 asks for was reckoned with.
            used.extend(keys_of(&table).filter(|k| match k.rsplit('.').next() {
                Some("pfh_per_h") => false,
                Some("b10d_cycles") => !cycles.is_empty(),
                Some("test_channel_mttfd_years") => category == 2 && test_mttfd > 0.0,
                Some("tests_per_demand") => category == 2,
                _ => true,
            }));
            let tests_per_demand = number(cfg, &key("tests_per_demand"), 0.0)?;
            let built = Architecture { category, mttfd, coverage, common_cause, test_mttfd, tests_per_demand };
            if category == 2 && !built.tested() {
                untested.push(table.clone());
            }
            found.rows.push(Finding::new("channel_mttfd", part, mttfd, "a"));
            // A tenth of the parts have failed dangerously after T10d = B10d / n_op: they are changed by then.
            if let Some(least) = cycles.iter().copied().reduce(f64::min) {
                found.rows.push(Finding::new("replace_after", part, (least / operations).min(MISSION_YEARS), "a"));
                if least / operations < MISSION_YEARS {
                    wearing.push(format!("stop_{part}"));
                }
            }
            (built.failures_per_hour(), built.highest())
        };
        let reached = pfh.and_then(level).map(|l| l.min(highest));
        if reached.is_none() {
            short.push(table.clone());
        }
        let row =
            Finding::new("dangerous_failures", format!("{part} {}", shown(reached)), pfh.unwrap_or(f64::NAN), "1/h");
        found.rows.push(row);
        sum += pfh.unwrap_or(f64::NAN);
        lowest = lowest.zip(reached).map(|(a, b): (usize, usize)| a.min(b));
    }
    // In a row the failures add up, and the chain is never better than its weakest part.
    let reached = lowest.zip(level(sum)).map(|(a, b)| a.min(b));
    let row = Finding::new("performance_level", shown(reached), sum, "1/h");
    let ok = Some(reached.is_some_and(|l| l >= wanted));
    found.rows.push(Finding { limit: Some(LEVELS[wanted].1), ok, ..row });
    if !short.is_empty() {
        found.note("performance-architecture", short.join(", "));
    }
    if !untested.is_empty() {
        found.note("performance-untested", untested.join(", "));
    }
    if !excluded.is_empty() {
        found.note("performance-excluded", excluded.join(", "));
    }
    if !wearing.is_empty() {
        found.note("performance-replace", wearing.join(", "));
    }
    assumed(&mut found, cfg, used);
    found.note("performance-no-proof", "");
    Ok(found)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The risk graph: S1 F1 P1 is a, S2 F1 P1 c, S2 F2 P1 and S2 F1 P2 d, S2 F2 P2 e.
    #[test]
    fn the_risk_graph_and_the_levels() {
        assert_eq!(
            [[0, 0, 0], [0, 1, 1], [1, 0, 0], [1, 1, 0], [1, 0, 1], [1, 1, 1]].map(required),
            [0, 2, 2, 3, 3, 4]
        );
        assert_eq!(
            [2e-4, 5e-5, 5e-6, 2e-6, 5e-7, 5e-8, 1e-9].map(level),
            [None, Some(0), Some(1), Some(2), Some(3), Some(4), Some(4)]
        );
    }

    /// 1 / (30 * 8760) = 3.805e-6 for category 1 at 30 years; category 3 at 100 years with medium coverage 4.29e-8
    /// (also at 200: a channel counts for 100), with low 1.01e-7; category 4 at 100 years 2.47e-8. At 35 years the row of 33
    /// counts. Below the category's demands there is none.
    #[test]
    fn the_table_is_read_on_the_safe_side() {
        let at = |category, mttfd, coverage, common_cause| {
            let (test_mttfd, tests_per_demand) = (60.0, 100.0);
            Architecture { category, mttfd, coverage, common_cause, test_mttfd, tests_per_demand }.failures_per_hour()
        };
        assert!((at(1, 30.0, 0.0, 0.0).unwrap() - 3.805e-6).abs() < 1e-9);
        assert_eq!((at(3, 100.0, 0.9, 65.0), at(3, 200.0, 0.99, 65.0)), (Some(4.29e-8), Some(4.29e-8)));
        assert_eq!((at(3, 100.0, 0.6, 65.0), at(4, 100.0, 0.99, 65.0)), (Some(1.01e-7), Some(2.47e-8)));
        assert_eq!(at(2, 35.0, 0.6, 65.0), at(2, 33.0, 0.6, 65.0));
        for none in [at(3, 100.0, 0.5, 65.0), at(3, 100.0, 0.9, 60.0), at(1, 20.0, 0.0, 0.0), at(4, 100.0, 0.9, 65.0)] {
            assert_eq!(none, None);
        }
        // The tables fall from row to row, and the better coverage is always the better.
        assert!(TABLE_K1.windows(2).all(|w| w[0].0 < w[1].0 && (0..4).all(|c| w[0].1[c] > w[1].1[c])));
        assert!(TABLE_K1.iter().all(|r| r.1[0] > r.1[1] && r.1[1] > r.1[2] && r.1[2] > r.1[3]));
        assert!(TABLE_K1_CATEGORY_4.windows(2).all(|w| w[0].0 < w[1].0 && w[0].1 > w[1].1));
    }

    /// Category 2 of ISO 13849-1:2023, a channel of 100 years at low coverage, 5.28e-7: tested 100 times per demand by a channel of
    /// more than 50 years it stands; tested 25 times it counts 1.1 times, 5.808e-7; less often, or by one of 50 years, it is none.
    #[test]
    fn category_2_is_as_good_as_its_tests() {
        let at = |test_mttfd, tests_per_demand| {
            let (mttfd, coverage, common_cause) = (100.0, 0.6, 65.0);
            Architecture { category: 2, mttfd, coverage, common_cause, test_mttfd, tests_per_demand }
                .failures_per_hour()
        };
        assert_eq!(at(51.0, 100.0), Some(5.28e-7));
        assert!((at(51.0, 25.0).unwrap() - 5.808e-7).abs() < 1e-15);
        assert_eq!((at(51.0, 24.0), at(50.0, 100.0)), (None, None));
        // In the chain: without a word on the testing channel the part has no level, and the result says why.
        let text = "format_version = 1\n[stop_logic]\ncategory = \"2\"\n";
        let cfg = Config::parse(text).unwrap();
        let found = study(&cfg).unwrap();
        assert!(!found.passed() && found.notes.iter().any(|n| *n == ("performance-untested", "stop_logic".into())));
        let cfg = Config::parse(&format!("{text}test_channel_mttfd_years = 60.0\n")).unwrap();
        assert!(study(&cfg).unwrap().notes.iter().all(|n| n.0 != "performance-untested"));
    }

    /// Every fault of the input excluded: nothing to add, 2.47e-8 + 6.62e-8 is left. Of a chain that would be PL e (a maker's
    /// 1e-9 for the others) it leaves PL d.
    #[test]
    fn no_level_e_on_fault_exclusions() {
        let text = |rest: &str| format!("format_version = 1\n[stop_input]\nfault_exclusion = true\n{rest}");
        let level = |text: &str| {
            let found = study(&Config::parse(text).unwrap()).unwrap();
            assert!(found.notes.iter().any(|n| *n == ("performance-excluded", "stop_input".into())));
            found.rows.iter().find(|r| r.quantity == "performance_level").cloned().unwrap()
        };
        assert!((level(&text("")).value - (2.47e-8 + 6.62e-8)).abs() < 1e-15);
        let makers = "[stop_logic]\npfh_per_h = 1e-9\n[stop_output]\npfh_per_h = 1e-9\n";
        assert_eq!(level(&text(makers)).of, "PL d");
        let without = text(makers).replace("fault_exclusion = true", "pfh_per_h = 1e-9");
        assert_eq!(study(&Config::parse(&without).unwrap()).unwrap().rows.last().unwrap().of, "PL e");
    }

    /// The chain of `practice.toml`: 250 d * 16 h * 10 = 40 000 operations a year. The contactor's 1.3e6 cycles are
    /// 1.3e6 / 4000 = 325 years, with 100 years beside it 1 / (1/325 + 1/100) = 76.47 years: the row of 75, 6.62e-8. Input and logic: 2.47e-8 each.
    /// The sum 1.156e-7 is PL d, which S2 F2 P1 asks for; S2 F2 P2 asks for e and fails. Its cycles last 32.5 years, beyond
    /// the 20 of its use.
    #[test]
    fn the_chain_adds_up() {
        let mut cfg = Config::parse("format_version = 1\n[stop_function]\navoidance = \"P1\"\n").unwrap();
        let found = study(&cfg).unwrap();
        let row = |found: &Findings, q: &str| found.rows.iter().find(|r| r.quantity == q).cloned().unwrap();
        assert_eq!(row(&found, "operations_per_year").value, 40_000.0);
        let output = found.get("channel_mttfd", "output").unwrap().value;
        assert!((output - 76.4706).abs() < 1e-3, "{output}");
        let level = row(&found, "performance_level");
        assert!((level.value - (2.0 * 2.47e-8 + 6.62e-8)).abs() < 1e-12, "{level:?}");
        assert_eq!((level.of.as_str(), level.ok), ("PL d", Some(true)));
        assert_eq!(found.get("replace_after", "output").unwrap().value, 20.0);
        assert!(found.notes.iter().any(|n| n.0 == "practice-assumed" && !n.1.contains("avoidance")));
        // Named is what was reckoned with: the contactor's cycles, no empty list of them, nothing category 2 alone asks for.
        let assumed = found.notes.iter().find(|n| n.0 == "practice-assumed").unwrap().1.clone();
        assert!(assumed.contains("stop_output.b10d_cycles"), "{assumed}");
        assert!(["stop_input.b10d_cycles", "test_channel_mttfd", "tests_per"].iter().all(|k| !assumed.contains(k)));
        cfg.set_text("stop_function.avoidance = \"P2\"").unwrap();
        assert!(!study(&cfg).unwrap().passed());
        // Too little against a common cause: no level at all.
        cfg = Config::parse("format_version = 1\n[stop_logic]\nccf_points = 40\n").unwrap();
        let found = study(&cfg).unwrap();
        assert_eq!((row(&found, "performance_level").of.as_str(), found.passed()), ("PL -", false));
    }
}
