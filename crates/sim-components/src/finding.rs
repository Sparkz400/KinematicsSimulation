//! One shape for the results of the studies around commissioning a machine (`safety`, `electrics`, `calibrate`,
//! `stop`, `accuracy`, `performance`, `measure`): rows of a quantity with its value, unit and limit, and notes. The command line prints the rows as CSV, the
//! app and the report show them with the quantity's name (`finding-<quantity>`), so a new row needs no new code there.

use crate::provenance::Provenance;
use crate::report::{Block, Plot, Report};
use sim_core::Translations;

#[derive(Debug, Clone, PartialEq)]
pub struct Finding {
    /// Its name in the CSV; its label is the key `finding-<quantity>`, with `-` for `_`.
    pub quantity: &'static str,
    /// What it is of: a motor's id, a leg, a config key; "" for the whole machine.
    pub of: String,
    pub value: f64,
    /// The standard error, where the value was fitted.
    pub error: Option<f64>,
    /// The lowest and the highest value within the bounds of what is uncertain (`practice::banded`), or that a repeatability
    /// from few repeats may have (`accuracy::std_interval`).
    pub band: Option<[f64; 2]>,
    pub unit: &'static str,
    /// What the value is judged against, and whether it passes.
    pub limit: Option<f64>,
    pub ok: Option<bool>,
    /// The quantity is one of the checks: its label is `check-<quantity>`.
    pub check: bool,
    /// The value it is compared with, where the study compares two runs.
    pub before: Option<f64>,
    /// A translation key that says more of this row, or "".
    pub note: &'static str,
}

impl Finding {
    pub fn new(quantity: &'static str, of: impl Into<String>, value: f64, unit: &'static str) -> Self {
        let of = of.into();
        Self {
            quantity,
            of,
            value,
            error: None,
            band: None,
            unit,
            limit: None,
            ok: None,
            check: false,
            before: None,
            note: "",
        }
    }

    /// Judged: passes up to `limit`. A value that is no number fails.
    pub fn at_most(mut self, limit: f64) -> Self {
        (self.limit, self.ok) = (Some(limit), Some(self.value <= limit));
        self
    }

    /// Judged: passes from `limit` on.
    pub fn at_least(mut self, limit: f64) -> Self {
        (self.limit, self.ok) = (Some(limit), Some(self.value >= limit));
        self
    }

    pub fn with_error(mut self, error: f64) -> Self {
        self.error = Some(error);
        self
    }

    pub fn label_key(&self) -> String {
        format!("{}-{}", if self.check { "check" } else { "finding" }, self.quantity.replace('_', "-"))
    }
}

/// The result of a study: its rows, notes (a translation key and its argument) and plots.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Findings {
    /// The translation key of the study's title.
    pub title: &'static str,
    pub rows: Vec<Finding>,
    pub notes: Vec<(&'static str, String)>,
    pub plots: Vec<Plot>,
}

/// Four digits, for people; the CSV has them all.
pub fn shown(value: f64) -> String {
    let digits = if value == 0.0 || !value.is_finite() { 0 } else { 3 - value.abs().log10().floor() as i32 };
    if (0..=6).contains(&digits) {
        format!("{value:.*}", digits as usize)
    } else if (-3..0).contains(&digits) {
        format!("{value:.0}")
    } else {
        format!("{value:.3e}")
    }
}

impl Findings {
    pub fn new(title: &'static str) -> Self {
        Self { title, ..Default::default() }
    }

    pub fn passed(&self) -> bool {
        self.rows.iter().all(|r| r.ok != Some(false))
    }

    pub fn get(&self, quantity: &str, of: &str) -> Option<&Finding> {
        self.rows.iter().find(|r| r.quantity == quantity && r.of == of)
    }

    pub fn note(&mut self, key: &'static str, detail: impl Into<String>) {
        self.notes.push((key, detail.into()));
    }

    /// Whether two runs are compared: only then are there columns for it.
    fn compares(&self) -> bool {
        self.rows.iter().any(|r| r.before.is_some())
    }

    pub fn csv(&self) -> String {
        let mut out = String::from("quantity,of,value,standard_error,unit,limit,result,low,high");
        out += if self.compares() { ",before,note\n" } else { "\n" };
        for r in &self.rows {
            let number = |v: Option<f64>| v.map_or(String::new(), |v| format!("{v:.6e}"));
            let result = r.ok.map_or("", |ok| if ok { "ok" } else { "FAIL" });
            out += &format!(
                "{},{},{},{},{},{},{result},{},{}",
                r.quantity,
                field(&r.of),
                number(Some(r.value)),
                number(r.error),
                r.unit,
                number(r.limit),
                number(r.band.map(|b| b[0])),
                number(r.band.map(|b| b[1]))
            );
            if self.compares() {
                out += &format!(",{},{}", number(r.before), field(r.note));
            }
            out.push('\n');
        }
        out
    }

    /// The table's titles and rows in the language of `tr`, each row with whether it failed.
    pub fn table(&self, tr: &Translations) -> (Vec<String>, Vec<(Vec<String>, bool)>) {
        let t = |key: &str| tr.tr(key).to_string();
        let compares = self.compares();
        let mut titles =
            ["finding-quantity", "finding-of", "finding-value", "finding-limit", "finding-result"].map(t).to_vec();
        if compares {
            titles.insert(2, t("finding-before"));
            titles.push(t("finding-note"));
        }
        let rows = self.rows.iter().map(|r| {
            let error = r.error.map_or(String::new(), |e| format!(" ± {}", shown(e)));
            let band = r.band.map_or(String::new(), |[low, high]| format!(" ({} … {})", shown(low), shown(high)));
            let of = if tr.has(&r.of) { t(&r.of) } else { crate::practice::of_text(tr, &r.of) };
            let mut cells = vec![
                t(&r.label_key()),
                of,
                format!("{}{error}{band} {}", shown(r.value), r.unit).trim_end().to_string(),
                r.limit.map_or(String::new(), |l| format!("{} {}", shown(l), r.unit)),
                r.ok.map_or(String::new(), |ok| t(if ok { "finding-ok" } else { "finding-fails" })),
            ];
            if compares {
                cells.insert(
                    2,
                    r.before.map_or(String::new(), |b| format!("{} {}", shown(b), r.unit).trim_end().into()),
                );
                let check = format!("check-{}", r.note);
                cells.push(match r.note {
                    "" => String::new(),
                    _ if tr.has(&check) => t(&check),
                    note => t(note),
                });
            }
            (cells, r.ok == Some(false))
        });
        (titles, rows.collect())
    }

    pub fn note_texts(&self, tr: &Translations) -> Vec<String> {
        self.notes
            .iter()
            .map(|(key, arg)| if arg.is_empty() { tr.tr(key).to_string() } else { tr.tr_arg(key, arg) })
            .collect()
    }

    /// The plots, their lines' names (translation keys) in the language of `tr`.
    pub fn shown_plots(&self, tr: &Translations) -> Vec<Plot> {
        let mut plots = self.plots.clone();
        for plot in plots.iter_mut().filter(|p| tr.has(&p.title)) {
            plot.title = tr.tr(&plot.title).to_string();
        }
        for line in plots.iter_mut().flat_map(|p| &mut p.series) {
            line.0 = tr.tr(&line.0).to_string();
        }
        plots
    }

    /// Its table, plots and notes as a part of a report.
    pub fn blocks(&self, tr: &Translations) -> Vec<Block> {
        let (titles, rows) = self.table(tr);
        let mut blocks = vec![Block::Table(titles, rows)];
        blocks.extend(self.shown_plots(tr).into_iter().map(Block::Plot));
        blocks.extend(self.note_texts(tr).into_iter().map(Block::Text));
        blocks
    }

    /// The study as a report that is saved as HTML or PDF (`Report::file`).
    /// `of` says what it was made with, where it is of one machine's config.
    pub fn report(&self, machine: &str, of: Option<&Provenance>, tr: &Translations) -> Report {
        Report { passed: self.passed(), ..crate::report::study(self.title, machine, self.blocks(tr), of, tr) }
    }
}

/// A field of a CSV line (RFC 4180): quoted where it has a comma, a quote or a line's end. Names come from the user's or
/// someone else's file: one that a spreadsheet would run as a formula gets a quote in front.
fn field(text: &str) -> std::borrow::Cow<'_, str> {
    let formula = text.starts_with(['=', '+', '-', '@', '\t', '\r']);
    if !formula && !text.contains([',', '"', '\n', '\r']) {
        return text.into();
    }
    format!("\"{}{}\"", if formula { "'" } else { "" }, text.replace('"', "\"\"")).into()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A name with a comma stays one field, and one that a spreadsheet would run is text.
    #[test]
    fn a_name_cannot_forge_a_column_or_a_formula() {
        for (name, want) in
            [("left, right", "\"left, right\""), ("=1+1", "\"'=1+1\""), ("a\"b", "\"a\"\"b\""), ("a / b", "a / b")]
        {
            assert_eq!(field(name), want);
        }
    }
}
