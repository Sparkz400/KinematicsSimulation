//! Every formula shown for a verdict (`sim_components::explain`), worked out again from the text and the numbers shown.

use sim_components::{Sim, analysis, explain, explain::Formula};
use sim_core::Config;
use sim_machines::{LANGUAGES, MACHINES, translations};

/// A calculator for what a formula may hold: + - * / ^, brackets, sqrt, cbrt, abs, min and max.
struct Sum<'a>(std::iter::Peekable<std::str::Chars<'a>>);

impl Sum<'_> {
    fn next(&mut self, c: char) -> bool {
        while self.0.next_if_eq(&' ').is_some() {}
        self.0.next_if_eq(&c).is_some()
    }

    fn sum(&mut self) -> f64 {
        let mut a = self.product();
        loop {
            if self.next('+') {
                a += self.product();
            } else if self.next('-') {
                a -= self.product();
            } else {
                return a;
            }
        }
    }

    fn product(&mut self) -> f64 {
        let mut a = self.power();
        loop {
            if self.next('*') {
                a *= self.power();
            } else if self.next('/') {
                a /= self.power();
            } else {
                return a;
            }
        }
    }

    fn power(&mut self) -> f64 {
        let a = self.atom();
        if self.next('^') { a.powf(self.atom()) } else { a }
    }

    fn atom(&mut self) -> f64 {
        if self.next('-') {
            return -self.atom();
        }
        if self.next('(') {
            let a = self.sum();
            assert!(self.next(')'));
            return a;
        }
        let mut word = String::new();
        while let Some(c) = self.0.next_if(|c| c.is_alphanumeric() || *c == '.' || *c == '-' && word.ends_with('e')) {
            word.push(c);
        }
        if let Ok(number) = word.parse() {
            return number;
        }
        assert!(self.next('('), "{word}");
        let a = self.sum();
        let b = if self.next(',') { self.sum() } else { f64::NAN };
        assert!(self.next(')'));
        match word.as_str() {
            "sqrt" => a.sqrt(),
            "cbrt" => a.cbrt(),
            "abs" => a.abs(),
            "min" => a.min(b),
            "max" => a.max(b),
            _ => panic!("{word}"),
        }
    }
}

fn worked_out(f: &Formula) -> f64 {
    let text = f.exact();
    let mut sum = Sum(text.chars().peekable());
    let value = sum.sum();
    assert_eq!(sum.0.collect::<String>().trim(), "", "{text}");
    value
}

fn check(
    entry: &sim_core::MachineEntry,
    cfg: &Config,
    load: &analysis::CycleLoad,
    seen: &mut std::collections::BTreeMap<&'static str, bool>,
) {
    let doc = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/model-reference.md")).unwrap();
    let anchors: Vec<String> = doc
        .lines()
        .filter(|l| l.starts_with('#'))
        .map(|l| l.trim_start_matches('#').trim().to_lowercase())
        .map(|l| l.chars().filter(|c| c.is_alphanumeric() || " -_".contains(*c)).collect::<String>().replace(' ', "-"))
        .collect();
    for v in analysis::verdicts(cfg, load).unwrap() {
        let e = explain::explain(cfg, load, &v).unwrap();
        for (formula, shown) in [(&e.value, v.value), (&e.limit, v.limit)] {
            let Some(f) = formula else { continue };
            let again = worked_out(f);
            let same = again == shown || (again - shown).abs() <= 1e-9 * shown.abs();
            assert!(same, "{}, {}: {} gives {again}, not {shown}", entry.id, v.check, f.exact());
        }
        assert!(anchors.iter().any(|a| a == e.section), "{}: no section {}", v.check, e.section);
        let real = e.value.as_ref().is_some_and(|f| f.terms[0].symbol != f.text);
        *seen.entry(v.check).or_default() |= real;
        for lang in LANGUAGES {
            let lines = e.lines(&v, "N m", &translations(lang, entry)).join("\n");
            assert!(!lines.contains("term-"), "{lang}: {lines}");
        }
    }
}

/// On the first three machines, as shipped and with the effects that bring checks of their own: the value and the limit
/// come out of the formula shown to nine digits, every link names a section there is, and at least fifteen checks have a
/// formula rather than a figure read off the cycle.
#[test]
fn every_formula_shown_gives_the_number_of_its_verdict() {
    let mut seen = std::collections::BTreeMap::new();
    for entry in &MACHINES[..3] {
        let mut more = entry.config();
        for effect in
            ["dc_link", "iron_loss", "part_heating", "motor_thermal_nodes", "belt_wrap", "regenerative_supply"]
        {
            let _ = more.set(&format!("effects.{effect}"), true.into());
        }
        sim_components::set_config_text(entry, &mut more, "ratings.max_mean_power_w = 100").unwrap();
        // The first without the gearboxes' drag, which leaves the braking resistors nothing.
        for cfg in [sim_core::testkit::by_hand(entry.config()), more] {
            let load = analysis::analyse_cycle_with(&mut Sim::new(entry, &cfg).unwrap(), false).unwrap();
            check(entry, &cfg, &load, &mut seen);
        }
    }
    let with: Vec<_> = seen.iter().filter(|(_, real)| **real).map(|(check, _)| *check).collect();
    assert!(with.len() >= 15, "{with:?}");
}

/// The same on every other machine as shipped.
#[test]
fn every_formula_shown_gives_the_number_of_its_verdict_on_every_machine() {
    std::thread::scope(|threads| {
        for entry in &MACHINES[3..] {
            threads.spawn(|| {
                let load = analysis::analyse_cycle_with(&mut Sim::new(entry, &entry.config()).unwrap(), false).unwrap();
                check(entry, &entry.config(), &load, &mut std::collections::BTreeMap::new());
            });
        }
    });
}

/// By hand: 0.0887 N^2 m^2 s over 2.202 s are sqrt(0.0887 / 2.202) = 0.2007 N m, and the text says so.
#[test]
fn the_effective_torque_reads_as_on_paper() {
    use sim_components::analysis::{CycleLoad, MotorLoad, Verdict};
    let entry = MACHINES[1];
    let mut sim = Sim::new(entry, &entry.config()).unwrap();
    let real = analysis::analyse_cycle_with(&mut sim, false).unwrap();
    let motors = vec![MotorLoad { rms_torque: (0.0887f64 / 2.202).sqrt(), ..real.motors[0].clone() }];
    let load = CycleLoad { duration: 2.202, motors, ..real };
    let v = Verdict { check: "motor-s1", motor: Some(0), value: load.motors[0].rms_torque, limit: 1.0, ok: true };
    let lines = explain::explain(&entry.config(), &load, &v).unwrap().lines(&v, "N m", &translations("en", entry));
    assert_eq!(lines[0], "Value: sqrt(A / T) = sqrt(0.08870 / 2.202) = 0.2007 N m");
    assert_eq!(lines[2], "  T = 2.202 s (cycle time)");
}
