//! A project: a customer's machine from the first idea to the offer. `project.toml` names what the machine has to do and
//! the variants tried, each a machine with its config; `Project::check` runs every variant and holds it to every
//! requirement, `Project::offer` makes the offer for one as a `report::Report`. What is wrong in the file is said by its key,
//! never by the customer's name or a price.

use crate::analysis::{Band, configured_cycle, on_all_cores, supply_energy, utilisation};
use crate::catalog::{self, Part, PriceList};
use crate::line::{Read, number, tables};
use crate::report::{Block, Picture, Report, check_key};
use crate::{Sim, marks};
use sim_core::{Config, MachineEntry, Translations};

/// What a requirement can be about besides a config value and a check (`marks`), with its unit.
pub const QUANTITIES: [(&str, &str); 9] = [
    ("cycle_time_s", "s"),
    ("energy_j", "J"),
    ("power_w", "W"),
    ("path_error_m", "m"),
    ("tracking_error_m", "m"),
    ("dwell_error_m", "m"),
    ("parts_mass_kg", "kg"),
    ("price", ""),
    ("checks", ""),
];

/// How far a variant has got, and a project.
pub const VARIANT_STATUS: [&str; 4] = ["idea", "proposed", "chosen", "rejected"];
pub const PROJECT_STATUS: [&str; 5] = ["open", "offered", "ordered", "delivered", "lost"];

#[derive(Debug, Clone, PartialEq)]
pub struct Requirement {
    pub name: String,
    /// One of `QUANTITIES`, a check of `verdicts`, or a config value ("mass.payload_kg").
    pub of: String,
    pub min: Option<f64>,
    pub max: Option<f64>,
}

#[derive(Clone)]
pub struct Variant {
    pub name: String,
    pub entry: &'static MachineEntry,
    pub config: Config,
    /// The config file as read, for its comments (`marks::Origins`).
    pub text: String,
    pub status: String,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Change {
    pub date: String,
    pub text: String,
}

/// A line of the offer that is no part of the catalogue: assembly, engineering, a frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Position {
    pub text: String,
    pub count: f64,
    pub price: Option<f64>,
}

#[derive(Debug, Clone, Default)]
pub struct Offer {
    pub number: String,
    /// The company that offers, line by line.
    pub company: Vec<String>,
    pub logo: Option<Picture>,
    pub valid_until: String,
    /// On the parts' purchase prices: 0.25 sells at 1.25 times. The offer does not say it.
    pub markup: f64,
    pub notes: Vec<String>,
    pub positions: Vec<Position>,
}

#[derive(Clone)]
pub struct Project {
    pub name: String,
    pub customer: String,
    pub status: String,
    pub requirements: Vec<Requirement>,
    pub variants: Vec<Variant>,
    pub changes: Vec<Change>,
    pub offer: Offer,
    pub prices: Option<PriceList>,
}

/// Gives a variant's machine, config and config text by the words of the file: `machine`, `config`, `set`.
pub type Resolve<'a> =
    &'a dyn Fn(&str, Option<&str>, &[String]) -> Result<(&'static MachineEntry, Config, String), String>;
/// Reads a file the project names, by its path beside the project's.
pub type File<'a> = &'a dyn Fn(&str) -> Result<Vec<u8>, String>;

/// What a variant's cycle came to.
#[derive(Debug, Clone)]
pub struct Facts {
    pub cycle_time: f64,
    pub energy: f64,
    pub path_error: f64,
    pub tracking_error: f64,
    pub dwell_error: f64,
    pub parts: Vec<Part>,
    pub bands: Vec<Band>,
    pub not_judged: Vec<marks::NotJudged>,
    /// The checks that rest on estimates (`marks::on_estimates`).
    pub on_estimates: Vec<&'static str>,
}

/// A variant held to a requirement: its value, and whether it is met; `None` where that cannot be said (a price or a
/// weight the lists do not have, a check this config is not judged by).
#[derive(Debug, Clone, PartialEq)]
pub struct Held {
    pub value: Option<f64>,
    pub ok: Option<bool>,
}

/// A variant checked: why it could not be run, or its facts and one `Held` per requirement.
#[derive(Debug, Clone)]
pub struct Checked {
    pub facts: Result<Facts, String>,
    pub held: Vec<Held>,
}

impl Checked {
    /// Every check and every requirement met: `Some(true)`; one not: `Some(false)`; else something open: `None`.
    pub fn meets(&self) -> Option<bool> {
        let Ok(facts) = &self.facts else { return Some(false) };
        let all = || self.held.iter().map(|h| h.ok).chain([facts.judgement()]);
        if all().any(|ok| ok == Some(false)) { Some(false) } else { all().all(|ok| ok == Some(true)).then_some(true) }
    }
}

impl Facts {
    /// The facts of the machine's cycle: `named` the config as given, its parts by name, `cfg` what it resolves to (the
    /// config run), `text` the file it came from, for where each value comes from.
    pub fn of(entry: &'static MachineEntry, named: &Config, cfg: &Config, text: &str) -> Result<Self, String> {
        let wrong = |e: sim_core::ConfigError| format!("{}: {}", e.key(), e.detail());
        let sim = Sim::new(entry, cfg).map_err(wrong)?;
        let load = configured_cycle(entry, cfg).map_err(|e| e.detail().to_string())?;
        let verdicts = crate::analysis::verdicts(cfg, &load).map_err(wrong)?;
        let ids: Vec<&str> = sim.machine.motors().iter().map(|m| m.id).collect();
        let origins = marks::Origins::new(entry, text, named, cfg).map_err(wrong)?;
        Ok(Self {
            cycle_time: load.duration,
            energy: supply_energy(cfg, &load),
            path_error: load.path_error_peak,
            tracking_error: load.tracking_error_peak,
            dwell_error: load.dwell_error_peak,
            parts: catalog::parts_list(entry, named, cfg).map_err(wrong)?,
            not_judged: marks::not_judged(entry, cfg, verdicts.iter().map(|v| (v.check, v.motor))).map_err(wrong)?,
            on_estimates: marks::on_estimates(&origins, &ids, &verdicts),
            bands: verdicts.into_iter().map(Band::of).collect(),
        })
    }

    /// A failed check is decisive. No applicable check or an unresolved
    /// rating leaves approval open, even when every available row passed.
    pub fn judgement(&self) -> Option<bool> {
        if self.bands.iter().any(|b| !b.verdict.ok) {
            Some(false)
        } else if self.bands.is_empty() || self.not_judged.iter().any(marks::NotJudged::is_gap) {
            None
        } else {
            Some(true)
        }
    }

    pub fn passed(&self) -> bool {
        self.judgement() == Some(true)
    }

    /// The checks that fail, each once.
    pub fn failing(&self) -> Vec<&'static str> {
        let mut out = Vec::new();
        for band in self.bands.iter().filter(|b| !b.verdict.ok) {
            if !out.contains(&band.verdict.check) {
                out.push(band.verdict.check);
            }
        }
        out
    }
}

/// The offer's lines: text, count, price of one, price of all; and their sum, with whether every line has a price.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Priced {
    pub rows: Vec<(String, f64, Option<f64>, Option<f64>)>,
    pub sum: f64,
    pub complete: bool,
}

/// A price in cents, so that the lines printed add up to the sum printed.
fn cents(price: f64) -> f64 {
    (price * 100.0).round() / 100.0
}

/// Two decimals, with the separators of the language.
pub fn money(value: f64, currency: &str, lang: &str) -> String {
    let text = format!("{value:.2}");
    let (whole, part) = text.split_once('.').unwrap_or((&text, "00"));
    let (thousands, point) = if lang == "de" { ('.', ',') } else { (',', '.') };
    let digits = whole.trim_start_matches('-');
    let mut out = String::from(if value < 0.0 { "-" } else { "" });
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i) % 3 == 0 {
            out.push(thousands);
        }
        out.push(c);
    }
    format!("{out}{point}{part} {currency}").trim_end().to_string()
}

/// One change to an effective input (including catalog substitutions).
/// Absence is distinct from an explicitly empty TOML string.
#[derive(Clone, Debug)]
pub struct Difference {
    pub key: String,
    pub before: Option<String>,
    pub after: Option<String>,
}

impl Project {
    /// Compare all current variants to a named baseline. Do not infer
    /// historical states or connect free-form log entries to variants.
    pub fn differences(&self, base: usize) -> Result<Vec<Vec<Difference>>, String> {
        use std::collections::{BTreeMap, BTreeSet};
        let values = |v: &Variant| {
            let config =
                catalog::resolve(v.entry, &v.config).map_err(|e| format!("{}: {} {}", v.name, e.key(), e.detail()))?;
            Ok::<_, String>(crate::provenance::canonical(&config).into_iter().collect::<BTreeMap<_, _>>())
        };
        let reference = values(self.variants.get(base).ok_or("variant")?)?;
        self.variants
            .iter()
            .enumerate()
            .map(|(i, v)| {
                if i == base {
                    return Ok(Vec::new());
                }
                let current = values(v)?;
                let keys = reference.keys().chain(current.keys()).collect::<BTreeSet<_>>();
                Ok(keys
                    .into_iter()
                    .filter_map(|key| {
                        let (a, b) = (reference.get(key), current.get(key));
                        if matches!((a,b),(Some(x),Some(y)) if sim_core::config::same_numbers(x,y)) {
                            return None;
                        }
                        Some(Difference {
                            key: key.clone(),
                            before: a.map(ToString::to_string),
                            after: b.map(ToString::to_string),
                        })
                    })
                    .collect())
            })
            .collect()
    }

    /// A project file (TOML): `[project]` with `name`, `customer`, `status`; `[[requirement]]` with `name`, `of`, `min`,
    /// `max`; `[[variant]]` with `name`, `machine`, `config`, `set`, `status`, `note`; `[[change]]` with `date`, `text`;
    /// `[offer]` with `number`, `company`, `logo`, `valid_until`, `markup`, `prices`, `notes` and `[[offer.position]]` with
    /// `text`, `count`, `price`. The error names the key.
    pub fn parse(text: &str, resolve: Resolve, file: File) -> Result<Self, String> {
        let table = sim_core::upgrade::table(sim_core::upgrade::Kind::Project, text)?;
        let top = Read { name: "file".into(), table: &table };
        top.only(&["project", "requirement", "variant", "change", "offer"])?;
        let empty = toml::Table::new();
        let section = |key: &str| match table.get(key) {
            None => Ok(Read { name: key.into(), table: &empty }),
            Some(v) => v.as_table().map(|t| Read { name: key.into(), table: t }).ok_or(format!("{key}: a table")),
        };
        let one_of = |r: &Read, known: &[&str]| {
            let status = r.text_or("status", known[0])?;
            let found = known.contains(&status).then(|| status.to_string());
            found.ok_or(format!("{}.status: one of {}", r.name, known.join(", ")))
        };
        let texts = |r: &Read, key: &str| -> Result<Vec<String>, String> {
            let Some(list) = r.table.get(key) else { return Ok(Vec::new()) };
            let read = list.as_array().and_then(|l| l.iter().map(|v| v.as_str().map(String::from)).collect());
            read.ok_or(format!("{}.{key}: a list of texts", r.name))
        };
        let maybe = |r: &Read, key: &str| match r.table.get(key) {
            None => Ok(None),
            Some(v) => number(v).map(Some).ok_or(format!("{}.{key}: a number", r.name)),
        };
        let head = section("project")?;
        head.only(&["name", "customer", "status"])?;
        let mut requirements: Vec<Requirement> = Vec::new();
        for r in tables(&table, "requirement")? {
            r.only(&["name", "of", "min", "max"])?;
            let of = r.text("of")?.to_string();
            let found = Requirement {
                name: r.text_or("name", &of)?.into(),
                min: maybe(&r, "min")?,
                max: maybe(&r, "max")?,
                of,
            };
            let quantity = QUANTITIES.iter().any(|(q, _)| *q == found.of);
            let check = crate::marks::UNITS.iter().any(|(check, _)| *check == found.of);
            if !(quantity || check || found.of.contains('.')) {
                let known = QUANTITIES.map(|(q, _)| q).join(", ");
                return Err(format!("{}.of: {known}, a check or a config value", r.name));
            }
            if (found.min, found.max) == (None, None) && !check && found.of != "checks" {
                return Err(format!("{}: min or max", r.name));
            }
            if requirements.iter().any(|other| other.name == found.name) {
                return Err(format!("{}.name: twice", r.name));
            }
            requirements.push(found);
        }
        let mut variants: Vec<Variant> = Vec::new();
        for v in tables(&table, "variant")? {
            v.only(&["name", "machine", "config", "set", "status", "note"])?;
            let config = v.table.get("config").map(|_| v.text("config")).transpose()?;
            let resolved = resolve(v.text("machine")?, config, &texts(&v, "set")?);
            let (entry, config, text) = resolved.map_err(|e| format!("{}: {e}", v.name))?;
            let name = v.text("name")?.to_string();
            if variants.iter().any(|other| other.name == name) {
                return Err(format!("{}.name: twice", v.name));
            }
            let (status, note) = (one_of(&v, &VARIANT_STATUS)?, v.text_or("note", "")?.into());
            variants.push(Variant { name, entry, config, text, status, note });
        }
        let day = |r: &Read, key: &str| {
            let date = r.text(key)?;
            if catalog::is_date(date) { Ok(date.to_string()) } else { Err(format!("{}.{key}: YYYY-MM-DD", r.name)) }
        };
        let mut changes = Vec::new();
        for c in tables(&table, "change")? {
            c.only(&["date", "text"])?;
            changes.push(Change { date: day(&c, "date")?, text: c.text("text")?.into() });
        }
        let o = section("offer")?;
        o.only(&["number", "company", "logo", "valid_until", "markup", "prices", "notes", "position"])?;
        let mut positions = Vec::new();
        for p in tables(o.table, "position")? {
            let p = Read { name: format!("offer.{}", p.name), table: p.table };
            p.only(&["text", "count", "price"])?;
            let count = p.above("count", Some(1.0))?;
            let price = p.table.get("price").map(|_| p.at_least("price", None, 0.0)).transpose()?;
            positions.push(Position { text: p.text("text")?.into(), count, price });
        }
        let logo = match o.table.get("logo") {
            None => None,
            Some(_) => {
                let bytes = file(o.text("logo")?).map_err(|e| format!("offer.logo: {e}"))?;
                Some(Picture::read(bytes).ok_or("offer.logo: a PNG, JPEG or SVG picture")?)
            }
        };
        let prices = match o.table.get("prices") {
            None => catalog::own_prices().map(PriceList::parse).transpose().map_err(|(line, ..)| (line, String::new())),
            Some(_) => {
                let bytes = file(o.text("prices")?).map_err(|e| format!("offer.prices: {e}"))?;
                PriceList::parse(&String::from_utf8_lossy(&bytes)).map(Some).map_err(|(line, ..)| (line, String::new()))
            }
        };
        Ok(Self {
            name: head.text("name")?.into(),
            customer: head.text_or("customer", "")?.into(),
            status: one_of(&head, &PROJECT_STATUS)?,
            requirements,
            variants,
            changes,
            offer: Offer {
                number: o.text_or("number", "")?.into(),
                company: texts(&o, "company")?,
                logo,
                valid_until: o
                    .table
                    .get("valid_until")
                    .map(|_| day(&o, "valid_until"))
                    .transpose()?
                    .unwrap_or_default(),
                markup: o.at_least("markup", Some(0.0), 0.0)?,
                notes: texts(&o, "notes")?,
                positions,
            },
            prices: prices.map_err(|(line, _)| format!("offer.prices: line {line}"))?,
        })
    }

    /// Every variant's cycle run and held to every requirement, in the order of the file; on all processors.
    pub fn check(&self) -> Vec<Checked> {
        on_all_cores(self.variants.len(), |i| {
            let v = &self.variants[i];
            let resolved = catalog::resolve(v.entry, &v.config).map_err(|e| format!("{}: {}", e.key(), e.detail()));
            let facts =
                resolved.as_ref().map_err(Clone::clone).and_then(|cfg| Facts::of(v.entry, &v.config, cfg, &v.text));
            let held = |r: &Requirement| match (&facts, &resolved) {
                (Ok(facts), Ok(cfg)) => self.held(r, cfg, facts),
                _ => Held { value: None, ok: Some(false) },
            };
            Checked { held: self.requirements.iter().map(held).collect(), facts }
        })
    }

    fn held(&self, r: &Requirement, resolved: &Config, facts: &Facts) -> Held {
        let within = |value: Option<f64>| Held {
            value,
            ok: value.map(|v| r.min.is_none_or(|low| v >= low) && r.max.is_none_or(|high| v <= high)),
        };
        let mass = || facts.parts.iter().map(|p| p.mass_kg).sum::<Option<f64>>().filter(|_| !facts.parts.is_empty());
        match r.of.as_str() {
            "cycle_time_s" => within(Some(facts.cycle_time)),
            "energy_j" => within(Some(facts.energy)),
            "power_w" => within(Some(facts.energy / facts.cycle_time)),
            "path_error_m" => within(Some(facts.path_error)),
            "tracking_error_m" => within(Some(facts.tracking_error)),
            "dwell_error_m" => within(Some(facts.dwell_error)),
            "parts_mass_kg" => within(mass()),
            "price" => within(Some(self.priced(facts)).filter(|p| p.complete).map(|p| p.sum)),
            "checks" => {
                let failing = facts.failing().len() as f64;
                let most = r.max.unwrap_or(0.0);
                let known = !facts.bands.is_empty() && !facts.not_judged.iter().any(marks::NotJudged::is_gap);
                Held { value: Some(failing), ok: (known || failing > most).then_some(failing <= most) }
            }
            path if path.contains('.') => within(resolved.f64(path).ok()),
            check => {
                // Of a check per motor the row nearest its limit speaks for all.
                let rows = facts.bands.iter().map(|b| &b.verdict).filter(|v| v.check == check);
                let worst = rows.max_by(|a, b| utilisation(a).total_cmp(&utilisation(b)));
                match worst {
                    None => Held { value: None, ok: None },
                    Some(v) if (r.min, r.max) == (None, None) => Held { value: Some(v.value), ok: Some(v.ok) },
                    Some(v) => within(Some(v.value)),
                }
            }
        }
    }

    /// The parts with their price to the customer, and the offer's own positions.
    pub fn priced(&self, facts: &Facts) -> Priced {
        let mut out = Priced { complete: true, ..Priced::default() };
        let parts = facts.parts.iter().map(|p| {
            let bought = self.prices.as_ref().and_then(|list| list.of(p)).map(|all| all / p.count);
            (p.name.clone(), p.count, bought.map(|one| cents(one * (1.0 + self.offer.markup))))
        });
        let own = self.offer.positions.iter().map(|p| (p.text.clone(), p.count, p.price.map(cents)));
        for (text, count, one) in parts.chain(own) {
            let all = one.map(|one| cents(one * count));
            out.sum += all.unwrap_or(0.0);
            out.complete &= all.is_some();
            out.rows.push((text, count, one, all));
        }
        // Nothing listed is no price of nothing.
        out.complete &= !out.rows.is_empty();
        out
    }

    /// The offer for `variant`, whose check is `checked`: who offers what to whom, what the machine does against what was
    /// asked, its parts and prices, and what the figures rest on. The markup is in the prices and is not told.
    pub fn offer(&self, variant: usize, checked: &Checked, lang: &str, tr: &Translations) -> Result<Report, String> {
        let facts = checked.facts.as_ref().map_err(Clone::clone)?;
        let (v, o) = (&self.variants[variant], &self.offer);
        let t = |key: &str| tr.tr(key).to_string();
        let mut blocks: Vec<Block> = o.logo.clone().map(Block::Picture).into_iter().collect();
        blocks.extend(o.company.iter().cloned().map(Block::Text));
        let head = [
            ("offer-customer", self.customer.clone()),
            ("offer-project", self.name.clone()),
            ("offer-number", o.number.clone()),
            ("report-date", crate::report::today()),
            ("offer-valid-until", o.valid_until.clone()),
            ("report-machine-name", tr.tr(v.entry.key).to_string()),
            ("offer-variant", v.name.clone()),
            ("offer-variant-note", v.note.clone()),
        ];
        let filled = head.into_iter().filter(|(_, value)| !value.is_empty());
        blocks.push(Block::Table(
            vec![t("report-item"), t("report-value")],
            filled.map(|(key, value)| (vec![t(key), value], false)).collect(),
        ));

        blocks.push(Block::Heading(t("offer-performance")));
        blocks.push(Block::Text(t("offer-performance-text")));
        let shown = crate::report::number;
        let mut rows = vec![
            (
                vec![t("report-cycle-time"), format!("{} s", shown(facts.cycle_time)), String::new(), String::new()],
                false,
            ),
            (
                vec![
                    t("offer-power"),
                    format!("{} W", shown(facts.energy / facts.cycle_time)),
                    String::new(),
                    String::new(),
                ],
                false,
            ),
        ];
        for (r, held) in self.requirements.iter().zip(&checked.held) {
            let value = held.value.map_or("–".into(), |v| r.with_unit(v));
            rows.push((vec![r.name.clone(), value, r.asked(), t(met_key(held.ok))], held.ok == Some(false)));
        }
        blocks.push(Block::Table(
            ["offer-quantity", "report-value", "offer-asked", "report-result"].map(t).to_vec(),
            rows,
        ));
        blocks.push(Block::Text(t(met_key(checked.meets()))));
        if facts.judgement() == Some(false) {
            let failing = crate::report::check_labels(&facts.failing().join(", "), v.linear(), tr);
            blocks.push(Block::Text(tr.tr_arg("offer-failing", &failing)));
        }

        blocks.push(Block::Heading(t("offer-parts")));
        let priced = self.priced(facts);
        let currency = self.prices.as_ref().map_or("", |p| p.currency.as_str());
        let cash = |v: Option<f64>| v.map_or(t("offer-price-open"), |v| money(v, currency, lang));
        let described = |i: usize| match facts.parts.get(i) {
            Some(p) => (tr.tr(&format!("report-part-{}", p.kind)).to_string(), p.maker().to_string()),
            None => (String::new(), String::new()),
        };
        let mut rows: Vec<(Vec<String>, bool)> = Vec::new();
        for (i, (text, count, one, all)) in priced.rows.iter().enumerate() {
            let ((kind, maker), open) = (described(i), all.is_none());
            rows.push((
                vec![(i + 1).to_string(), kind, text.clone(), maker, count.to_string(), cash(*one), cash(*all)],
                open,
            ));
        }
        let sum = t(if priced.complete { "offer-sum" } else { "offer-sum-incomplete" });
        let blank = String::new;
        rows.push((
            vec![blank(), blank(), sum, blank(), blank(), blank(), money(priced.sum, currency, lang)],
            !priced.complete,
        ));
        let columns = [
            "offer-position",
            "report-part",
            "offer-text",
            "report-maker",
            "report-count",
            "offer-unit-price",
            "offer-price",
        ];
        blocks.push(Block::Table(columns.map(t).to_vec(), rows));

        blocks.push(Block::Heading(t("offer-assumptions")));
        blocks.push(Block::Text(t("offer-assumptions-text")));
        blocks.extend(o.notes.iter().map(|note| Block::Text(format!("• {note}"))));
        if !facts.on_estimates.is_empty() {
            let checks = facts.on_estimates.iter().map(|c| tr.tr(&check_key(c, v.linear())).to_string());
            blocks.push(Block::Text(tr.tr_arg("offer-on-estimates", &checks.collect::<Vec<_>>().join("; "))));
        }
        let gaps: Vec<&marks::NotJudged> = facts.not_judged.iter().filter(|n| n.is_gap()).collect();
        if !gaps.is_empty() {
            let mut names: Vec<String> = Vec::new();
            for gap in &gaps {
                let name = tr.tr(&check_key(gap.check, v.linear())).to_string();
                if !names.contains(&name) {
                    names.push(name);
                }
            }
            blocks.push(Block::Text(tr.tr_arg("offer-not-judged", &names.join("; "))));
        }
        blocks.extend(crate::provenance::blocks(None, tr));
        let roles = ["offer-offered", "report-accepted"].map(t).to_vec();
        let fields = ["report-name", "report-company", "report-date", "report-signature"].map(t).to_vec();
        blocks.push(Block::SignOff(roles, fields));
        Ok(Report {
            title: if o.number.is_empty() { t("offer-title") } else { format!("{} {}", t("offer-title"), o.number) },
            blocks,
            passed: checked.meets() == Some(true),
            not_judged: gaps.len(),
        })
    }
}

impl Variant {
    fn linear(&self) -> bool {
        (self.entry.build)(&self.config).is_ok_and(|m| (0..m.motors().len()).any(|k| m.motor_linear(k)))
    }
}

/// The label key of a requirement met, not met, or open.
pub fn met_key(ok: Option<bool>) -> &'static str {
    match ok {
        Some(true) => "project-met",
        Some(false) => "project-not-met",
        None => "project-open",
    }
}

impl Requirement {
    /// `value` with the unit of the quantity; a config value's is the ending of its name.
    pub fn with_unit(&self, value: f64) -> String {
        let unit = QUANTITIES.iter().find(|(q, _)| *q == self.of).map_or("", |(_, unit)| unit);
        format!("{} {unit}", crate::report::number(value)).trim_end().to_string()
    }

    /// What was asked: "≤ 0.8 s", "1 … 2".
    pub fn asked(&self) -> String {
        match (self.min, self.max) {
            (None, None) => String::new(),
            (Some(low), None) => format!("min. {}", self.with_unit(low)),
            (None, Some(high)) => format!("max. {}", self.with_unit(high)),
            (Some(low), Some(high)) => format!("{} – {}", crate::report::number(low), self.with_unit(high)),
        }
    }
}

fn quoted(text: &str) -> String {
    toml::Value::from(text).to_string()
}

/// A new project file: its head, and one requirement and the offer's keys as comments to fill in.
pub fn new_file(name: &str) -> String {
    format!(
        "[project]\nname = {}\ncustomer = \"\"\nstatus = \"open\"\n\n\
         # [[requirement]]\n# name = \"\"\n# of = \"cycle_time_s\"\n# max = 1.0\n\n\
         # [offer]\n# number = \"\"\n# company = []\n# logo = \"logo.png\"\n# prices = \"prices.csv\"\n# markup = 0.0\n# notes = []\n",
        quoted(name)
    )
}

/// The project file with a variant after what it has, and a line in its list of changes; the rest as written.
pub fn with_variant(
    text: &str,
    name: &str,
    machine: &str,
    config: Option<&str>,
    set: &[String],
    change: &str,
) -> String {
    let config = config.map_or(String::new(), |c| format!("config = {}\n", quoted(c)));
    let set: Vec<String> = set.iter().map(|s| format!("    {},\n", quoted(s))).collect();
    let set = if set.is_empty() { String::new() } else { format!("set = [\n{}]\n", set.concat()) };
    let variant = format!(
        "\n[[variant]]\nname = {}\nmachine = {}\n{config}{set}status = \"proposed\"\n",
        quoted(name),
        quoted(machine)
    );
    with_change(&format!("{}\n{variant}", text.trim_end()), change)
}

fn with_change(text: &str, change: &str) -> String {
    let date = crate::report::today();
    format!("{}\n\n[[change]]\ndate = \"{date}\"\ntext = {}\n", text.trim_end(), quoted(change))
}

/// The project file with the status of variant number `index` changed, and a line in its list of changes; the rest as
/// written. `None` where the file has no such variant as a table of its own.
pub fn with_status(text: &str, index: usize, status: &str, change: &str) -> Option<String> {
    let table = |line: &str| line.trim_start().starts_with('[');
    let mut lines: Vec<String> = text.lines().map(String::from).collect();
    let is = |line: &&String| line.split('#').next().unwrap_or("").replace(' ', "").trim() == "[[variant]]";
    let at = lines.iter().enumerate().filter(|(_, l)| is(l)).nth(index)?.0;
    let end = lines[at + 1..].iter().position(|l| table(l)).map_or(lines.len(), |n| at + 1 + n);
    let key = |line: &String| line.split_once('=').is_some_and(|(key, _)| key.trim() == "status");
    match lines[at + 1..end].iter().position(key) {
        Some(n) => lines[at + 1 + n] = format!("status = {}", quoted(status)),
        None => lines.insert(at + 1, format!("status = {}", quoted(status))),
    }
    Some(with_change(&lines.join("\n"), change))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_price_is_written_in_the_languages_way() {
        assert_eq!(money(1234567.891, "EUR", "de"), "1.234.567,89 EUR");
        assert_eq!(money(1234.5, "", "en"), "1,234.50");
        assert_eq!(money(12.0, "EUR", "en"), "12.00 EUR");
    }

    /// The file keeps its words and comments; a status is changed in the variant asked for alone.
    #[test]
    fn a_variant_and_a_status_go_into_the_file_as_it_is_written() {
        let text = new_file("Cell \"7\"") + "# ours\n";
        let text = with_variant(&text, "A", "m", None, &["a.b = \"c\"".into()], "added A");
        let text = with_variant(&text, "B", "m", Some("b.toml"), &[], "added B");
        let changed = with_status(&text, 1, "chosen", "B chosen").unwrap();
        assert!(changed.contains("# ours\n"));
        let table: toml::Table = changed.parse().unwrap();
        assert_eq!(table["project"]["name"].as_str(), Some("Cell \"7\""));
        let of = |i: usize, key: &str| table["variant"][i].get(key).and_then(|v| v.as_str());
        assert_eq!((of(0, "status"), of(1, "status")), (Some("proposed"), Some("chosen")));
        assert_eq!((of(0, "config"), of(1, "config")), (None, Some("b.toml")));
        assert_eq!(table["change"].as_array().unwrap().len(), 3);
        assert_eq!(table["variant"][0]["set"][0].as_str(), Some("a.b = \"c\""));
        assert!(with_status(&changed, 2, "chosen", "").is_none());
    }
}
