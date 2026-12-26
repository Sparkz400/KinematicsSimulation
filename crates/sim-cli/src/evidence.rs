//! A machine-readable record of exactly what the verdict table judged.
//! Numerical error applies to the nominal cycle only. An interval from
//! parameter variation is neither a numerical error nor a validity domain.
use super::{Args, Failure, decided, judged, write_file};
use sim_components::analysis::Band;
use sim_components::marks::{self, Counts, Origins};
use sim_components::provenance::{self, Provenance};
use sim_core::{Config, MachineEntry, Translations};
use toml::{Table, Value};

pub(super) struct Evidence<'a> {
    pub study: &'a sim_components::numerics::Study,
    pub entry: &'a MachineEntry,
    pub config: &'a Config,
    pub named: &'a Config,
    pub text: &'a str,
    pub origins: &'a Origins,
    pub machine: &'a dyn sim_core::Machine,
    pub motors: &'a [&'a str],
}

impl Evidence<'_> {
    pub fn write(&self, path: &str, args: &Args, bands: &[Band], tr: &Translations) -> Result<(), Failure> {
        let cfg = self.config;
        let banded = args.flag("--bands");
        let p = Provenance::of(self.entry, self.text, self.named, cfg)?;
        let mut record = provenance::table(Some(&p), &args.0);
        // Keep a bundled result reproducible byte for byte. The bundle
        // manifest already records the date. Still compare all verdicts.
        if std::env::var_os(super::bundle::CONFINED).is_some() {
            record.remove("date");
        }
        let inventory = provenance::inventory(self.text, cfg.table(), Some(self.origins));
        for category in ["unbounded", "outside", "invalid"] {
            let paths = inventory.iter().filter(|v| v.coverage() == category).map(|v| Value::from(v.path.as_str()));
            record.insert(category.into(), Value::Array(paths.collect()));
        }
        let nominal = bands.iter().filter(|b| b.nominal).map(|b| (b.verdict.check, b.verdict.motor));
        let omitted = marks::not_judged(self.entry, cfg, nominal)?;
        let counts = Counts::of(bands, banded, omitted.iter().filter(|r| r.is_gap()).count());
        let status = if counts.fail + counts.fail_within_bounds > 0 {
            "failed"
        } else if counts.clean() && bands.iter().all(|b| !b.nominal || b.numerical.is_some()) {
            "model_pass"
        } else {
            "open"
        };
        judged(status == "model_pass");
        record.insert("status".into(), status.into());
        record.insert("empirical_validation".into(), "not_evaluated".into());
        let scope = if args.option("--samples").is_some() {
            "sampled"
        } else if banded {
            "individual_bounds"
        } else {
            "nominal"
        };
        record.insert("scope".into(), scope.into());
        let identity = |check: &str, motor: Option<usize>| {
            let mut item = Table::new();
            item.insert("check".into(), check.into());
            if let Some(k) = motor {
                item.insert("motor".into(), self.motors[k].into());
            }
            item
        };
        // Conservative, run-wide warning. No dependency analysis is implied.
        let uncertain_inputs = inventory.iter().any(|r| {
            !matches!(r.coverage(), "switch" | "bound")
                && (r.source.uncertain() || matches!(r.coverage(), "outside" | "invalid"))
        });
        let quality = |item: &mut Table, n: Option<sim_components::numerics::Numerical>| {
            item.insert("empirical_validation".into(), "not_evaluated".into());
            item.insert("run_has_uncertain_inputs".into(), uncertain_inputs.into());
            item.insert("numerical_method".into(), n.map_or("not_evaluated", |n| n.method()).into());
        };
        let figures = self.study.figures.iter().map(|f| {
            let mut item = Table::new();
            item.insert("figure".into(), f.id.into());
            if let Some(k) = f.motor {
                item.insert("motor".into(), self.motors[k].into());
            }
            item.insert("unit".into(), f.unit(f.motor.is_some_and(|k| self.machine.motor_linear(k))).into());
            item.insert("value".into(), f.value.into());
            item.insert("numerical_error".into(), f.numerical.error.into());
            item.insert("sampling_error".into(), f.numerical.sampling.into());
            if let Some(order) = f.numerical.order {
                item.insert("order".into(), order.into());
            }
            quality(&mut item, Some(f.numerical));
            Value::Table(item)
        });
        record.insert("figure".into(), Value::Array(figures.collect()));
        let missing = omitted.iter().map(|n| {
            let mut item = identity(n.check, n.motor);
            quality(&mut item, None);
            item.insert("reason".into(), n.reason.into());
            item.insert("detail".into(), n.detail.as_str().into());
            item.insert("gap".into(), n.is_gap().into());
            Value::Table(item)
        });
        record.insert("not_judged".into(), Value::Array(missing.collect()));
        let rows = bands.iter().map(|b| {
            let v = &b.verdict;
            let mut item = identity(v.check, v.motor);
            quality(&mut item, b.numerical);
            item.insert("unit".into(), marks::unit(self.machine, v).into());
            item.insert("limit_source".into(), self.origins.verdict(v, self.motors).id().into());
            let notes = marks::notes(b, banded, tr).into_iter().map(|n| Value::from(n.id()));
            item.insert("notes".into(), Value::Array(notes.collect()));
            if b.nominal {
                item.insert("value".into(), v.value.into());
                item.insert("limit".into(), v.limit.into());
                let result = if let Some(n) = b.numerical {
                    item.insert("numerical_error".into(), n.error.into());
                    item.insert("sampling_error".into(), n.sampling.into());
                    if let Some(order) = n.order {
                        item.insert("order".into(), order.into());
                    }
                    decided(v.ok, Some(n))
                } else if v.ok {
                    "undecided"
                } else {
                    "FAIL"
                };
                item.insert("result".into(), result.into());
            }
            if banded {
                item.insert("range".into(), Value::Array(vec![b.low.into(), b.high.into()]));
                item.insert("limit_range".into(), Value::Array(vec![b.limit_low.into(), b.limit_high.into()]));
                item.insert("worst_case".into(), judged(b.ok).into());
                if scope == "sampled" {
                    item.insert("pass_share".into(), b.share.into());
                }
            }
            Value::Table(item)
        });
        record.insert("verdict".into(), Value::Array(rows.collect()));
        write_file(path, record.to_string().as_bytes())
    }
}
