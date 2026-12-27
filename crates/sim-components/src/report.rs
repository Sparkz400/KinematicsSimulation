//! The sizing report a customer signs: the machine, plots of the cycle, every verdict with its value, limit and
//! margin, the error bands, where each input comes from (`[catalogue]`, `[estimate]`, `[cad]` in the config's
//! comments) and a sign-off block. One document model, written as self-contained HTML (plots as inline SVG) or as
//! PDF. The PDF is written here: A4, the standard Helvetica fonts, no compression, so no dependency is needed.

use crate::analysis::{Band, bounds, record_cycle, utilisation, verdict_bands};
use crate::{Sim, catalog, charts};
use sim_core::{Config, ConfigError, MachineEntry, Translations};
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// The label key of a verdict: "check-<check>", and for "motor-speed" on a linear motor (m/s, not rad/s) the key with
/// "-linear" appended.
pub fn check_key(check: &str, linear: bool) -> String {
    if linear && check == "motor-speed" { "check-motor-speed-linear".into() } else { format!("check-{check}") }
}

/// The ids of failing checks, joined by ", " (as `error-cycle-fails-already` carries them, one per motor that fails
/// it), as their labels, each once, joined by "; " (a label has commas of its own); an id with no label stays as it is.
pub fn check_labels(ids: &str, linear: bool, tr: &Translations) -> String {
    let label = |id: &str| {
        let key = check_key(id, linear);
        if tr.has(&key) { tr.tr(&key).to_string() } else { id.to_string() }
    };
    let mut labels: Vec<String> = Vec::new();
    for shown in ids.split(", ").map(label) {
        if !labels.contains(&shown) {
            labels.push(shown);
        }
    }
    labels.join("; ")
}

/// One part of the report, in reading order.
#[derive(Debug, Clone, PartialEq)]
pub enum Block {
    Heading(String),
    Text(String),
    /// Column titles, and rows with whether the row reports a failed check.
    Table(Vec<String>, Vec<(Vec<String>, bool)>),
    /// Input coverage. A highlighted row needs review and contributes no failed verdict.
    Coverage(Vec<String>, Vec<(Vec<String>, bool)>),
    Plot(Plot),
    /// A company's logo, at most 60 points high.
    Picture(Picture),
    /// The roles that sign, each with the lines to fill in.
    SignOff(Vec<String>, Vec<String>),
}

/// A picture file as it is read, for the head of an offer.
#[derive(Debug, Clone, PartialEq)]
pub struct Picture {
    bytes: Vec<u8>,
    mime: &'static str,
}

impl Picture {
    /// A PNG, JPEG or SVG file; `None` for anything else.
    pub fn read(bytes: Vec<u8>) -> Option<Self> {
        let svg = || std::str::from_utf8(&bytes).is_ok_and(|t| t.contains("<svg"));
        let mime = if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
            "image/png"
        } else if bytes.starts_with(&[0xff, 0xd8, 0xff]) {
            "image/jpeg"
        } else if svg() {
            "image/svg+xml"
        } else {
            return None;
        };
        Some(Self { bytes, mime })
    }

    /// The picture as a PDF image object with its width and height, or `None` for what a PDF cannot take as it is: an
    /// SVG, an interlaced PNG or one with transparency, a JPEG in CMYK.
    pub fn pdf(&self) -> Option<(Vec<u8>, [f64; 2])> {
        let b = &self.bytes;
        let word = |at: usize| b.get(at..at + 2).map(|w| usize::from(u16::from_be_bytes([w[0], w[1]])));
        let long = |at: usize| b.get(at..at + 4).map(|w| u32::from_be_bytes([w[0], w[1], w[2], w[3]]) as usize);
        let (size, colours, bits, filter, data);
        if self.mime == "image/jpeg" {
            // The frame header (SOF0 to SOF2) after the segments before it.
            let mut at = 2;
            while !(b.get(at) == Some(&0xff) && matches!(b.get(at + 1), Some(0xc0..=0xc2))) {
                at += 2 + word(at + 2).filter(|_| b[at] == 0xff)?;
            }
            size = [word(at + 7)?, word(at + 5)?];
            colours = match b.get(at + 9)? {
                1 => "/DeviceGray".to_string(),
                3 => "/DeviceRGB".to_string(),
                _ => return None,
            };
            bits = 8;
            (filter, data) = ("/Filter /DCTDecode".to_string(), b.clone());
        } else if self.mime == "image/png" {
            let (mut at, mut palette, mut packed) = (8, Vec::new(), Vec::new());
            size = [long(16)?, long(20)?];
            let head = b.get(24..29)?;
            bits = head[0];
            if bits > 8 || head[4] != 0 {
                return None;
            }
            while let Some(length) = long(at) {
                let (kind, body) = (b.get(at + 4..at + 8)?, b.get(at + 8..at.checked_add(8)?.checked_add(length)?)?);
                match kind {
                    b"PLTE" => palette = body.to_vec(),
                    b"IDAT" => packed.extend(body),
                    b"tRNS" => return None,
                    _ => {}
                }
                at += 12 + length;
            }
            let channels;
            (colours, channels) = match head[1] {
                0 => ("/DeviceGray".to_string(), 1),
                2 => ("/DeviceRGB".to_string(), 3),
                3 if !palette.is_empty() && palette.len() % 3 == 0 => {
                    let hex: String = palette.iter().map(|v| format!("{v:02x}")).collect();
                    (format!("[/Indexed /DeviceRGB {} <{hex}>]", palette.len() / 3 - 1), 1)
                }
                _ => return None,
            };
            filter = format!(
                "/Filter /FlateDecode /DecodeParms << /Predictor 15 /Colors {channels} /BitsPerComponent {bits} /Columns {} >>",
                size[0]
            );
            data = packed;
        } else {
            return None;
        }
        if size.contains(&0) || data.is_empty() {
            return None;
        }
        let mut object = format!(
            "<< /Type /XObject /Subtype /Image /Width {} /Height {} /ColorSpace {colours} /BitsPerComponent {bits} {filter} /Length {} >>\nstream\n",
            size[0],
            size[1],
            data.len()
        )
        .into_bytes();
        object.extend(data);
        object.extend(b"\nendstream");
        Some((object, size.map(|v| v as f64)))
    }

    fn html(&self) -> String {
        let data = base64(&self.bytes);
        format!("<img alt=\"\" style=\"max-height:80px;max-width:320px\" src=\"data:{};base64,{data}\">", self.mime)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Plot {
    pub title: String,
    pub x_label: String,
    pub y_label: String,
    /// Name, points, and whether they are drawn as dots (operating points) rather than a line.
    /// A non-finite point breaks the line without starting a new series.
    pub series: Vec<(String, Vec<[f64; 2]>, bool)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    pub title: String,
    pub blocks: Vec<Block>,
    /// No check failed (with `bands`: in the worst case either). Not that every check passed: see `not_judged`.
    pub passed: bool,
    /// The checks the config asks for that were not judged (`marks::not_judged`), listed in the report.
    pub not_judged: usize,
}

/// The source of each value of a config text, by dotted path, as its comments say: a comment line naming
/// `[catalogue]`, `[estimate]`, `[cad]`, `[derived]` (worked out of values with a source), `[chosen]` (a decision of the
/// design) or `[requirement]` (a choice such as a required life, no datum; any case) marks the keys right below it, up to
/// a blank line or the next comment; a `[cad]` line, which the CAD tools write per key, marks only the key right below it. A tag in a comment
/// at the end of a key's line marks that key. One right above or after a table header marks every key of the table
/// that has none of its own; in a list of tables (`[[name]]`, the path without the place in the list) also of the ones
/// after it, and a key that carries different tags in it has them all. A comment naming two tags gives both, "[catalogue] / [estimate]": which value is which
/// is in its words. A comment that calls its values a placeholder ("Placeholder:", "Placeholders for a drive of this
/// size", or the tag "[placeholder]") gives "[placeholder]". A switch (true or false, `effects.*`) is a choice, not a
/// datum: it gets no source, though a comment above it may name a tag of the values it switches on.
pub fn sources(text: &str) -> BTreeMap<String, String> {
    let tags = |comment: &str| {
        let lower = comment.to_lowercase();
        let mut found: Vec<(usize, &str)> =
            ["catalogue", "source", "estimate", "cad", "derived", "chosen", "requirement"]
                .into_iter()
                .filter_map(|t| lower.find(&format!("[{t}]")).map(|at| (at, t)))
                .chain(lower.find("placeholder").map(|at| (at, "placeholder")))
                .collect();
        found.sort();
        (!found.is_empty()).then(|| found.iter().map(|(_, t)| format!("[{t}]")).collect::<Vec<_>>().join(" / "))
    };
    let open = |code: &str| code.matches('[').count() as i32 - code.matches(']').count() as i32;
    let mut out: BTreeMap<String, String> = BTreeMap::new();
    let (mut table, mut table_tag, mut lists) = (String::new(), None, BTreeMap::new());
    // The brackets still open of a list written over several lines.
    let mut depth = 0;
    // The tags of the comment block just read (`Some(None)`: a block without one), and those the keys below carry.
    let (mut block, mut current): (Option<Option<String>>, Option<String>) = (None, None);
    for line in text.lines().map(str::trim) {
        let (code, comment) = line.split_once('#').map_or((line, ""), |(code, comment)| (code.trim(), comment));
        if depth > 0 {
            depth += open(code);
        } else if line.is_empty() {
            (block, current) = (None, None);
        } else if code.is_empty() {
            // The tag nearest the key wins.
            block = Some(tags(comment).or(block.flatten()));
        } else if let Some(name) = code.strip_prefix("[[").and_then(|l| l.split(']').next()) {
            let name = name.trim().to_string();
            table_tag = tags(comment).or(block.flatten()).or_else(|| lists.get(&name).cloned());
            if let Some(tag) = &table_tag {
                lists.insert(name.clone(), tag.clone());
            }
            (table, block, current) = (name, None, None);
        } else if let Some(name) = code.strip_prefix('[').and_then(|l| l.split(']').next()) {
            (table, table_tag, block, current) =
                (name.trim().to_string(), tags(comment).or(block.flatten()), None, None);
        } else if let Some((key, value)) = code.split_once('=') {
            depth = open(value);
            if let Some(found) = block.take() {
                current = found;
            }
            let key = key.trim().trim_matches('"');
            let path = if table.is_empty() { key.to_string() } else { format!("{table}.{key}") };
            let switch = matches!(value.trim(), "true" | "false");
            if let (false, Some(t)) = (switch, tags(comment).or_else(|| current.clone()).or_else(|| table_tag.clone()))
            {
                let tag = out.entry(path).or_insert_with(|| t.clone());
                if !tag.contains(&t) {
                    *tag = format!("{tag} / {t}");
                }
            }
            if current.as_deref() == Some("[cad]") {
                current = None;
            }
        }
    }
    out
}

/// The mark of a value in `sources`: its own, or that of the list or inline table it stands in.
pub fn mark<'a>(sources: &'a BTreeMap<String, String>, path: &str) -> Option<&'a String> {
    sources.get(path).or_else(|| mark(sources, path.rsplit_once('.')?.0))
}

/// The report of a config: `text` is the config file as read (for its comments), `source` names where it came from,
/// `named` is the file with the parts named for this run in `[parts]` and not yet resolved, and `cfg` the config the
/// run uses (`named`, resolved or not, with whatever was set on top). With `bands`, the error bands of `verdict_bands`
/// over the config's `[bounds]` too; with `numerics`, the numerical error of every figure and check (`numerics::study`),
/// without it the words that it was not checked.
pub fn make(
    entry: &MachineEntry,
    text: &str,
    source: &str,
    named: &Config,
    cfg: &Config,
    [bands, numerics]: [bool; 2],
    tr: &Translations,
) -> Result<Report, ConfigError> {
    let resolved = catalog::resolve(entry, cfg)?;
    let sim = Sim::new(entry, &resolved)?;
    let motors = sim.machine.motors().to_vec();
    let signals = sim.signal_infos();
    let mut judged = verdict_bands(entry, &resolved, &if bands { bounds(&resolved)? } else { Vec::new() })?;
    let numerics = if numerics { Some(crate::numerics::study(entry, &resolved)?) } else { None };
    if let Some(study) = &numerics {
        study.mark(&mut judged);
    }
    let rows = record_cycle(entry, &resolved)?;
    let t = |key: &str| tr.tr(key).to_string();
    let motor_name =
        |k: Option<usize>| k.map_or(String::new(), |k| format!("{} ({})", motors[k].id, tr.tr(motors[k].key)));
    let nominal: Vec<_> = judged.iter().filter(|b| b.nominal).map(|b| b.verdict.clone()).collect();
    let unjudged = crate::marks::not_judged(entry, &resolved, nominal.iter().map(|v| (v.check, v.motor)))?;
    let counts = crate::marks::Counts::of(&judged, bands, crate::marks::open(&unjudged));
    // A check not judged is no failure: the report says so and which (exit code and sign-off as before).
    let mut passed = !nominal.is_empty() && counts.fail == 0 && counts.fail_within_bounds == 0 && counts.undecided == 0;
    let missing = unjudged.iter().filter(|n| n.is_gap()).count();

    let mut blocks = vec![Block::Heading(t("report-machine"))];
    let summary = counts.text(tr);
    // The last row is stamped at the start of its sample: the cycle lasts one sample step longer.
    let duration =
        rows.last().map_or(0.0, |r| r[0] + if rows.len() > 1 { r[0] - rows[rows.len() - 2][0] } else { 0.0 });
    let facts = [
        ("report-machine-name", tr.tr(entry.key).to_string()),
        ("report-config", source.to_string()),
        ("report-date", today()),
        ("report-version", crate::provenance::build_text(tr)),
        ("report-cycle-time", format!("{duration:.3} s")),
        ("report-result", summary),
    ];
    blocks.push(Block::Table(
        vec![t("report-item"), t("report-value")],
        facts.into_iter().map(|(k, v)| (vec![t(k), v], false)).collect(),
    ));
    let origins = crate::marks::Origins::new(entry, text, named, &resolved)?;
    let source_of = provenance(&origins, tr);
    let inputs = crate::provenance::inventory(text, resolved.table(), Some(&origins));
    let uncertain =
        inputs.iter().filter(|v| !v.value.is_bool() && !v.path.starts_with("bounds.") && v.source.uncertain()).count();
    let outside = inputs.iter().filter(|v| matches!(v.coverage(), "invalid" | "outside")).collect::<Vec<_>>();
    blocks.push(Block::Heading(t("audit-title")));
    blocks.push(Block::Text(t("audit-method")));
    let coverage = [("audit-uncertain", uncertain), ("audit-outside", outside.len()), ("report-not-judged", missing)];
    blocks.push(Block::Coverage(
        vec![t("report-item"), t("audit-count")],
        coverage.into_iter().map(|(key, n)| (vec![t(key), n.to_string()], n > 0)).collect(),
    ));
    for input in &outside {
        blocks.push(Block::Text(format!("{} = {} ({})", input.path, input.value, t("audit-outside"))));
    }
    if missing > 0 || uncertain > 0 || !outside.is_empty() || numerics.is_none() {
        blocks.push(Block::Text(t("audit-open")));
    }
    let ids: Vec<&str> = motors.iter().map(|m| m.id).collect();
    // Resolving empties `[parts]`: its names come from `named`.
    let parts =
        named.leaves().into_iter().filter(|(path, value)| path.starts_with("parts.") && value.as_str() != Some(""));
    let described: Vec<(Vec<String>, bool)> = parts
        .chain(
            resolved
                .leaves()
                .into_iter()
                .filter(|(path, _)| path.starts_with("mass.") || path.starts_with("geometry.")),
        )
        .map(|(path, value)| (vec![label(&path, tr), shown(&value), source_of(&path)], false))
        .collect();
    blocks.push(Block::Table(vec![t("report-quantity"), t("report-value"), t("report-source")], described));

    blocks.push(Block::Heading(t("report-parts")));
    let list = catalog::parts_list(entry, named, &resolved)?;
    if list.is_empty() {
        blocks.push(Block::Text(t("report-parts-none")));
    } else {
        blocks.push(Block::Text(t("report-parts-text")));
        blocks.push(parts_table(&list, tr));
    }

    blocks.push(Block::Heading(t("report-cycle")));
    blocks.push(Block::Text(t("report-cycle-text")));
    let column = |id: String| signals.iter().position(|s| s.id == id);
    // Keep forces separate from shaft torques, including mixed machines.
    let load_axis = |linear| if linear { "F [N]" } else { "M [N m]" };
    let speed_axis = |linear| if linear { "v [m/s]" } else { "n [1/min]" };
    let speed_scale = |linear| if linear { 1. } else { 60. / std::f64::consts::TAU };
    for linear in [false, true] {
        let series = |quantity: &str, scale: f64| -> Vec<(String, Vec<[f64; 2]>, bool)> {
            motors
                .iter()
                .enumerate()
                .filter(|(k, _)| sim.machine.motor_linear(*k) == linear)
                .filter_map(|(_, m)| {
                    column(format!("motor.{}.{quantity}", m.id))
                        .map(|c| (m.id.to_string(), rows.iter().map(|r| [r[0], r[c] * scale]).collect(), false))
                })
                .collect()
        };
        let loads = series("torque", 1.);
        if loads.is_empty() {
            continue;
        }
        blocks.push(Block::Plot(Plot {
            title: t(if linear { "report-plot-force" } else { "report-plot-torque" }),
            x_label: "t [s]".into(),
            y_label: load_axis(linear).into(),
            series: loads,
        }));
        blocks.push(Block::Plot(Plot {
            title: t(if linear { "report-plot-velocity" } else { "report-plot-speed" }),
            x_label: "t [s]".into(),
            y_label: speed_axis(linear).into(),
            series: series("speed", speed_scale(linear)),
        }));
    }
    // Per motor its operating points against its own drive's torque-speed chart (`charts::torque_speed`), the points in
    // four quarters of the cycle's time, with the RMS point; then the tool's error, the torque split and the utilisation.
    let columns: Vec<Vec<f64>> = (0..signals.len()).map(|i| rows.iter().map(|r| r[i]).collect()).collect();
    for (k, m) in motors.iter().enumerate() {
        let linear = sim.machine.motor_linear(k);
        let rpm = speed_scale(linear);
        let in_rpm = |line: &[[f64; 2]]| line.iter().map(|p| [p[0] * rpm, p[1]]).collect::<Vec<_>>();
        let drive = sim.control.drive_params_of(k);
        let get = |name: &str| column(format!("motor.{}.{name}", m.id)).map(|c| columns[c].as_slice());
        let (Some(speed), Some(torque)) = (get("speed"), get("torque")) else { continue };
        let chart = charts::torque_speed(drive, charts::dc_link_of(drive, get("dc_link_voltage")));
        let n = speed.len();
        let mut series: Vec<(String, Vec<[f64; 2]>, bool)> = (0..4)
            .map(|q| {
                let points = (q * n / 4..(q + 1) * n / 4).map(|i| [speed[i] * rpm, torque[i]]).collect();
                (format!("{}–{} %", q * 25, (q + 1) * 25), points, true)
            })
            .collect();
        let samples: Vec<_> = speed.iter().zip(torque).map(|(&w, &t)| [w, t]).collect();
        for (name, [w, tau]) in chart.closest(&samples) {
            series.push((format!("{} · {}", t("charts-nearest"), t(name)), vec![[w * rpm, tau]], true));
        }
        let [w, rms] = charts::rms_point(speed, torque);
        series.push((t("charts-rms-point"), vec![[w * rpm, rms]], true));
        for (key, lines) in
            [("charts-peak", &chart.peak), ("charts-s1", &chart.s1), ("charts-voltage-limit", &chart.voltage)]
        {
            series.extend(lines.iter().map(|line| (t(key), in_rpm(line), false)));
        }
        if let Some(limit) = chart.current_limit {
            let top = chart.peak[0].last().map_or(0.0, |p| p[0] * rpm);
            for sign in [1.0, -1.0] {
                series.push((t("charts-current-limit"), vec![[-top, sign * limit], [top, sign * limit]], false));
            }
        }
        blocks.push(Block::Plot(Plot {
            title: format!(
                "{} · {} ({:.0} V)",
                motor_name(Some(k)),
                t(if linear { "report-plot-force-curve" } else { "report-plot-curve" }),
                chart.dc_voltage
            ),
            x_label: speed_axis(linear).into(),
            y_label: load_axis(linear).into(),
            series,
        }));
    }
    if let Some(error) = charts::tool_error(&signals, &columns).filter(|e| !e.normal.is_empty()) {
        // Without an axis in m the error is the angle, in mrad; never a row of zeros in µm.
        let (unit, scale, first, second) = if error.place {
            ("µm", 1e6, error.normal.as_slice(), Some(error.tangential.as_slice()))
        } else {
            ("mrad", 1e3, error.angle.as_slice(), None)
        };
        let scaled = |v: &[f64]| v.iter().zip(&error.time).map(|(v, t)| [*t, v * scale]).collect::<Vec<_>>();
        let name = t(if error.place { "charts-normal" } else { "charts-angle-error" });
        let mut series = vec![(name.clone(), scaled(first), false)];
        series.extend(second.map(|v| (t("charts-tangential"), scaled(v), false)));
        blocks.push(Block::Plot(Plot {
            title: t("charts-tool-error"),
            x_label: "t [s]".into(),
            y_label: format!("e [{unit}]"),
            series,
        }));
        let steps = charts::histogram(first, 40)
            .iter()
            .flat_map(|(low, high, n)| [[low * scale, *n as f64], [high * scale, *n as f64]])
            .collect();
        blocks.push(Block::Plot(Plot {
            title: t("charts-histogram"),
            x_label: format!("{name} [{unit}]"),
            y_label: "n".into(),
            series: vec![(name, steps, false)],
        }));
    }
    for (k, m) in motors.iter().enumerate() {
        let parts = charts::torque_parts(&signals, &columns, m.id);
        if !parts.is_empty() {
            let stacked = charts::stack(&parts.iter().map(|(_, v)| *v).collect::<Vec<_>>());
            let series = parts
                .iter()
                .zip(&stacked)
                .map(|((part, _), v)| {
                    let line = v.iter().zip(&columns[0]).map(|(v, t)| [*t, *v]).collect();
                    (format!("+ {}", t(&format!("quantity-torque-{part}"))), line, false)
                })
                .collect();
            blocks.push(Block::Plot(Plot {
                title: format!(
                    "{} · {}",
                    motor_name(Some(k)),
                    t(if sim.machine.motor_linear(k) { "charts-force-split" } else { "charts-torque-split" })
                ),
                x_label: "t [s]".into(),
                y_label: load_axis(sim.machine.motor_linear(k)).into(),
                series,
            }));
        }
        let shares = charts::utilisation(sim.control.drive_params_of(k), &signals, &columns, m.id);
        if !shares.is_empty() {
            let series = shares
                .iter()
                .map(|(key, v)| {
                    (t(key), v.iter().zip(&columns[0]).map(|(v, t)| [*t, (v * 100.0).min(1e4)]).collect(), false)
                })
                .collect();
            blocks.push(Block::Plot(Plot {
                title: format!("{} · {}", motor_name(Some(k)), t("charts-utilisation")),
                x_label: "t [s]".into(),
                y_label: "[%]".into(),
                series,
            }));
        }
    }

    // A cycle that cannot be told apart (it waits longer than it lasts) has no such section.
    if let Ok(answer) = crate::why::answer(entry, cfg) {
        blocks.push(Block::Heading(t("report-why")));
        blocks.extend(answer.sentences(sim.machine.axes(), 5, tr).into_iter().map(Block::Text));
    }

    blocks.push(Block::Heading(t("report-verdicts")));
    blocks.push(Block::Text(t("report-verdicts-text")));
    let head = [
        "report-check",
        "report-motor",
        "report-value",
        "report-limit",
        "report-margin",
        "report-result",
        "report-limit-source",
        "report-note",
    ]
    .map(t)
    .to_vec();
    let result = |ok: bool| t(if ok { "report-ok" } else { "report-not-ok" });
    let check = |b: &Band| {
        let linear = b.verdict.motor.is_some_and(|k| sim.machine.motor_linear(k));
        tr.tr(&check_key(b.verdict.check, linear)).to_string()
    };
    let verdict_rows = judged.iter().filter(|b| b.nominal).map(|b| {
        let v = &b.verdict;
        let within = bands && v.ok && !b.ok;
        let undecided = v.ok && b.numerical.is_some_and(|n| n.undecided);
        let capped = crate::marks::life_above_cap(v);
        let notes = crate::marks::notes(b, bands, tr).iter().map(|n| n.text(tr)).collect::<Vec<_>>().join("; ");
        (
            vec![
                check(b),
                motor_name(v.motor),
                if capped { format!("> {:e}", crate::marks::LIFE_CAP_H) } else { number(v.value) },
                number(v.limit),
                if capped { "–".into() } else { margin(1.0 - utilisation(v)) },
                match (within, undecided) {
                    (true, _) => t("report-ok-fails-within-bounds"),
                    (_, true) => t("report-undecided"),
                    _ => result(v.ok),
                },
                tr.tr(&origins.verdict(v, &ids).key()).to_string(),
                notes,
            ],
            !v.ok || within || undecided,
        )
    });
    blocks.push(Block::Table(head, verdict_rows.collect()));

    blocks.push(Block::Heading(t("report-numerics")));
    if let Some(study) = &numerics {
        blocks.push(Block::Text(t("report-numerics-text")));
        let mut run = Sim::new(entry, &resolved)?;
        let detailed = crate::analysis::analyse_cycle(&mut run).map_err(|e| run.told(e))?;
        blocks.push(Block::Text(t("audit-formulas")));
        if let Some(b) = detailed.budget {
            let mut rows = Vec::new();
            for (id, value, limit) in b.closure() {
                let decided = value.is_finite() && limit.is_some();
                let ok = decided && limit.is_some_and(|max| value.abs() <= max);
                passed &= ok;
                let label = t(if id == "total" { "audit-total" } else { "audit-electrical" });
                let word = if decided { result(ok) } else { t("report-undecided") };
                rows.push((
                    vec![label, format!("{value:.4e} J"), limit.map_or("–".into(), |v| format!("{v:.4e} J")), word],
                    !ok,
                ));
            }
            blocks.push(Block::Table(
                ["report-quantity", "report-value", "report-limit", "report-result"].map(t).to_vec(),
                rows,
            ));
            let fixed = !resolved.bool("effects.base_compliance").unwrap_or(false);
            if let Some(p) = b.impulse {
                let reaction = p.to_support(fixed);
                let rows = ["x", "y", "z", "rx", "ry", "rz"]
                    .into_iter()
                    .enumerate()
                    .map(|(k, axis)| {
                        let unit = if k < 3 { "N s" } else { "N m s" };
                        (
                            vec![
                                format!("{axis} [{unit}]"),
                                format!("{:.4e}", p.change[k]),
                                format!("{:.4e}", p.external[k]),
                                reaction.map_or("–".into(), |j| format!("{:.4e}", j[k])),
                            ],
                            false,
                        )
                    })
                    .collect();
                blocks.push(Block::Table(
                    ["report-quantity", "audit-momentum", "audit-external", "audit-support"].map(t).to_vec(),
                    rows,
                ));
            } else {
                blocks.push(Block::Text(t("audit-no-momentum")));
            }
        } else {
            passed = false;
            blocks.push(Block::Text(t("audit-no-budget")));
        }
        let order = |n: &crate::numerics::Numerical| n.order.map_or("–".into(), |p| format!("{p:.1}"));
        let error = |n: &crate::numerics::Numerical| format!("± {:.1e}", n.error);
        let figures = study.figures.iter().map(|f| {
            let unit = f.unit(f.motor.is_some_and(|k| sim.machine.motor_linear(k)));
            let name = format!("{} [{unit}]", tr.tr(&f.key()));
            let n = f.numerical;
            let missing = n.undecided || !n.error.is_finite();
            passed &= !missing;
            let status = t(&format!("resolution-{}", n.method()));
            (
                vec![name, motor_name(f.motor), number(f.value), error(&f.numerical), order(&f.numerical), status],
                missing,
            )
        });
        let checks = study.checks.iter().map(|(v, n)| {
            let name = check(&Band::of(v.clone()));
            let status = if n.undecided { t("report-undecided") } else { result(v.ok) };
            (vec![name, motor_name(v.motor), number(v.value), error(n), order(n), status], n.undecided || !v.ok)
        });
        let head = [
            "report-quantity",
            "report-motor",
            "report-value",
            "report-numerical-error",
            "report-order",
            "report-result",
        ];
        blocks.push(Block::Table(head.map(t).to_vec(), figures.chain(checks).collect()));
    } else {
        blocks.push(Block::Text(t("report-numerics-unchecked")));
    }
    // The formulas, of a run of their own: the verdicts' keeps no figures.
    let load = crate::analysis::configured_cycle(entry, &resolved);
    if let Ok(load) = load {
        let rows = crate::explain::blocks(&*sim.machine, &resolved, &load, &nominal, tr)?;
        blocks.push(Block::Heading(t("report-formulas")));
        blocks.push(Block::Text(t("report-formulas-text")));
        let rows = rows.into_iter().map(|mut lines| {
            let head = lines.remove(0);
            lines.pop();
            (vec![head, lines.iter().map(|l| l.trim()).collect::<Vec<_>>().join("; ")], false)
        });
        blocks.push(Block::Table(["report-check", "report-formula"].map(t).to_vec(), rows.collect()));
    }
    if !unjudged.is_empty() {
        blocks.push(Block::Text(t("report-not-judged-text")));
        let rows = unjudged.iter().map(|n| {
            let linear = n.motor.is_some_and(|k| sim.machine.motor_linear(k));
            (vec![tr.tr(&check_key(n.check, linear)).to_string(), motor_name(n.motor), n.text(tr)], false)
        });
        blocks
            .push(Block::Table(["report-check", "report-motor", "report-not-judged"].map(t).to_vec(), rows.collect()));
    }
    let left_out = crate::full_physics::left_out(entry, &resolved)?;
    if !left_out.is_empty() {
        blocks.push(Block::Text(format!("{}:", t("left-out-title"))));
        let lines = crate::full_physics::left_out_lines(&left_out, tr);
        blocks.extend(lines.into_iter().map(|line| Block::Text(format!("• {line}"))));
    }
    if !bands {
        let resting = crate::marks::on_estimates(&origins, &ids, &nominal);
        if !resting.is_empty() {
            let named = resting.iter().map(|c| tr.tr(&check_key(c, false)).to_string()).collect::<Vec<_>>();
            blocks.push(Block::Text(tr.tr_arg("report-on-estimates", &named.join("; "))));
        }
    }
    if bands {
        blocks.push(Block::Heading(t("report-bands")));
        blocks.push(Block::Text(tr.tr_arg("report-bands-text", &bounds(&resolved)?.len().to_string())));
        let head = ["report-check", "report-motor", "report-low", "report-high", "report-limit", "report-worst-case"]
            .map(t)
            .to_vec();
        let band_rows = judged.iter().map(|b| {
            // A limit with bounds of its own: its range, as the worst case may fail on it.
            let limit = if b.limit_low == b.limit_high {
                number(b.limit_low)
            } else {
                format!("{} … {}", number(b.limit_low), number(b.limit_high))
            };
            (vec![check(b), motor_name(b.verdict.motor), number(b.low), number(b.high), limit, result(b.ok)], !b.ok)
        });
        blocks.push(Block::Table(head, band_rows.collect()));
    }

    blocks.push(Block::Heading(t("report-inputs")));
    blocks.push(Block::Text(t("report-inputs-text")));
    let value = |path: &str, value: toml::Value| {
        if path.starts_with("parts.") { named.get(path).map_or(String::new(), shown) } else { shown(&value) }
    };
    let inputs = resolved
        .leaves()
        .into_iter()
        .filter(|(path, _)| path != "format_version")
        .map(|(path, v)| (vec![path.clone(), value(&path, v), source_of(&path)], false));
    blocks.push(Block::Table(vec![t("report-parameter"), t("report-value"), t("report-source")], inputs.collect()));

    let made = crate::provenance::Provenance::of(entry, text, named, &resolved)?;
    blocks.extend(crate::provenance::blocks(Some(&made), tr));

    blocks.push(Block::Heading(t("report-sign-off")));
    blocks.push(Block::Text(t("report-sign-off-text")));
    let roles = ["report-prepared", "report-checked", "report-accepted"].map(t).to_vec();
    blocks.push(Block::SignOff(
        roles,
        ["report-name", "report-company", "report-date", "report-signature"].map(t).to_vec(),
    ));
    Ok(Report { title: format!("{} – {}", t("report-title"), tr.tr(entry.key)), blocks, passed, not_judged: missing })
}

/// A study's `blocks` as a report of its own: `title` a key, `of` what it was made with, where it is of one machine's config.
pub fn study(
    title: &str,
    machine: &str,
    mut blocks: Vec<Block>,
    of: Option<&crate::provenance::Provenance>,
    tr: &Translations,
) -> Report {
    blocks.extend(crate::provenance::blocks(of, tr));
    Report { title: format!("{}: {machine}", tr.tr(title)), blocks, passed: true, not_judged: 0 }
}

/// The parts list as a report's part: the table with each line's price (and CO2, where the list has it), and the
/// totals or the parts the price list lacks.
pub fn parts_blocks(list: &[catalog::Part], prices: Option<&catalog::PriceList>, tr: &Translations) -> Vec<Block> {
    if list.is_empty() {
        return vec![Block::Text(tr.tr("report-parts-none").to_string())];
    }
    let mut table = parts_table(list, tr);
    if let (Some(prices), Block::Table(head, rows)) = (prices, &mut table) {
        head.push(tr.tr("offer-price").to_string());
        for ((row, _), part) in rows.iter_mut().zip(list) {
            row.push(prices.of(part).map_or("–".into(), |price| format!("{price:.2}")));
        }
        if prices.has_co2 {
            head.push(tr.tr("report-co2").to_string());
            for ((row, _), part) in rows.iter_mut().zip(list) {
                row.push(prices.co2_kg(part).map_or("–".into(), number));
            }
        }
    }
    let said = prices.map(|prices| Block::Text(prices.total_text(list, tr)));
    let emitted = prices.and_then(|prices| prices.co2_text(list, tr)).map(Block::Text);
    [Block::Text(tr.tr("report-parts-text").to_string()), table].into_iter().chain(said).chain(emitted).collect()
}

/// The parts list (`catalog::parts_list`) as a table: a weight the catalogue does not have is a dash.
pub fn parts_table(list: &[catalog::Part], tr: &Translations) -> Block {
    let head = ["part", "part-number", "count", "maker", "weight", "source", "estimated"];
    let rows = list.iter().map(|p| {
        let kind = tr.tr(&format!("report-part-{}", p.kind)).to_string();
        let mass = p.mass_kg.map_or("–".into(), number);
        let own = if p.own { format!(" ({})", tr.tr("report-own-data")) } else { String::new() };
        let estimated: Vec<String> = p.estimated.iter().map(|e| tr.tr(&format!("estimate-{e}")).to_string()).collect();
        let source = format!("{}{own}", p.table);
        let row = vec![kind, p.name.clone(), p.count.to_string(), p.maker().into(), mass, source, estimated.join(", ")];
        (row, false)
    });
    Block::Table(head.map(|k| tr.tr(&format!("report-{k}")).to_string()).to_vec(), rows.collect())
}

/// Where each value the run used comes from: set on top of the file, brought by a part named in `[parts]`, or the
/// file's own comment tag (see `sources`), as `marks::Origins` tells it.
fn provenance<'a>(origins: &'a crate::marks::Origins, tr: &'a Translations) -> impl Fn(&str) -> String + 'a {
    use crate::marks::{Origin, Source};
    move |path: &str| match origins.of(path) {
        Origin::Set => tr.tr("report-source-set").to_string(),
        Origin::Parts if origins.source(path) == Source::Derived => tr.tr("report-source-parts-derived").to_string(),
        Origin::Parts => tr.tr("report-source-parts").to_string(),
        Origin::Tag(tag) => tag,
        Origin::None => tr.tr("report-source-none").to_string(),
    }
}

/// A config path with its parameter label where the translations have one (`param-<leaf>`).
fn label(path: &str, tr: &Translations) -> String {
    let key = format!("param-{}", path.rsplit('.').next().unwrap_or(path));
    if tr.has(&key) { format!("{} ({path})", tr.tr(&key)) } else { path.to_string() }
}

fn shown(value: &toml::Value) -> String {
    value.as_str().map_or_else(|| value.to_string(), str::to_string)
}

/// Four significant digits, as `sim-cli verdicts` prints them.
pub(crate) fn number(value: f64) -> String {
    let decimals = if value == 0.0 || !value.is_finite() { 0 } else { (3 - value.abs().log10().floor() as i32).max(0) };
    format!("{value:.*}", decimals as usize)
}

fn margin(share: f64) -> String {
    if share.is_finite() { format!("{:+.1} %", share * 100.0) } else { "–".into() }
}

/// The time a browser told (`set_clock`), s since 1970.
static CLOCK: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// `bytes` in base64, as a data URL has them.
pub fn base64(bytes: &[u8]) -> String {
    const LETTERS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut data = String::with_capacity(bytes.len() * 4 / 3 + 4);
    for three in bytes.chunks(3) {
        let n = three.iter().fold(0u32, |n, b| n << 8 | u32::from(*b)) << (8 * (3 - three.len()));
        for i in 0..4 {
            let letter = LETTERS[(n >> (18 - 6 * i)) as usize & 63];
            data.push(if i > three.len() { '=' } else { letter as char });
        }
    }
    data
}

/// Tells the time, s since 1970, where the system has no clock to ask: a WebAssembly module, in which `SystemTime::now`
/// ends the program. A confined rerun also sets this once to the archived clock.
pub fn set_clock(seconds: u64) {
    CLOCK.store(seconds, std::sync::atomic::Ordering::Relaxed);
}

/// Seconds since 1970 (UTC).
fn seconds() -> u64 {
    let fixed = CLOCK.load(std::sync::atomic::Ordering::Relaxed);
    if cfg!(target_family = "wasm") || fixed != 0 {
        return fixed;
    }
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

/// Now as `2026-12-23T14:05:09Z`.
pub fn now() -> String {
    let now = seconds();
    let s = now % 86_400;
    format!("{}T{:02}:{:02}:{:02}Z", date(now), s / 3600, s / 60 % 60, s % 60)
}

/// Today's date (UTC) as YYYY-MM-DD, from the days since 1970 (H. Hinnant's civil-from-days).
pub fn today() -> String {
    date(seconds())
}

fn date(seconds: u64) -> String {
    let z = (seconds / 86_400) as i64 + 719_468;
    let (era, doe) = (z.div_euclid(146_097), z.rem_euclid(146_097));
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let (d, m) = (doy - (153 * mp + 2) / 5 + 1, if mp < 10 { mp + 3 } else { mp - 9 });
    format!("{:04}-{m:02}-{d:02}", yoe + era * 400 + i64::from(m <= 2))
}

const COLORS: [(f64, f64, f64); 6] = [
    (0.16, 0.38, 0.72),
    (0.85, 0.42, 0.10),
    (0.20, 0.60, 0.30),
    (0.55, 0.30, 0.65),
    (0.45, 0.45, 0.45),
    (0.45, 0.45, 0.45),
];

/// What a plot is drawn with, in a box of `w` by `h` with y downward: lines, dots, and text with its anchor (0 start,
/// 0.5 middle, 1 end).
enum Mark {
    Line(Vec<[f64; 2]>, (f64, f64, f64), f64),
    Dot([f64; 2], (f64, f64, f64)),
    Text([f64; 2], String, f64, f64),
}

/// At most `2 buckets` of the `n` points `point(0)` .. `point(n - 1)`, in their order, for drawing a long line: the
/// points cut into `buckets` stretches of about equal count, and of each the lowest and the highest point (one, where
/// they are the same). A stride would step over a peak one sample wide; this keeps every stretch's extremes, so the
/// drawn line reaches every peak there is. Fewer points than `2 buckets` are given as they are.
pub fn peak_keeping(n: usize, point: impl Fn(usize) -> [f64; 2], buckets: usize) -> Vec<[f64; 2]> {
    if n <= 2 * buckets {
        return (0..n).map(point).collect();
    }
    let mut out = Vec::with_capacity(2 * buckets);
    for b in 0..buckets {
        let (from, to) = (b * n / buckets, (b + 1) * n / buckets);
        let (mut low, mut high) = ((from, point(from)[1]), (from, point(from)[1]));
        for i in from + 1..to {
            let y = point(i)[1];
            // NaN is neither: a gap stays out of the extremes.
            if y < low.1 || low.1.is_nan() {
                low = (i, y);
            }
            if y > high.1 || high.1.is_nan() {
                high = (i, y);
            }
        }
        let (low, high) = (low.0, high.0);
        out.push(point(low.min(high)));
        if low != high {
            out.push(point(low.max(high)));
        }
    }
    out
}

/// A step of 1, 2 or 5 times a power of ten that cuts `span` into about five.
fn tick_step(span: f64) -> f64 {
    let raw = (span / 5.0).max(1e-12);
    let power = 10f64.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0].into_iter().map(|f| f * power).find(|s| *s >= raw).unwrap_or(10.0 * power)
}

/// A tick's value with as many decimals as its step needs.
fn tick(value: f64, step: f64) -> String {
    let decimals = (-step.log10().floor()).max(0.0) as usize;
    // "-0" where a sum of steps lands a rounding below zero.
    format!("{:.*}", decimals, if value.abs() < step * 1e-6 { 0.0 } else { value })
}

fn marks(plot: &Plot, w: f64, h: f64) -> Vec<Mark> {
    let (left, right, top, bottom) = (52.0, w - 10.0, 34.0, h - 40.0);
    let valid = |p: &[f64; 2]| p[0].is_finite() && p[1].is_finite();
    let all = || plot.series.iter().flat_map(|s| s.1.iter()).filter(|p| valid(p));
    let range = |i: usize| {
        let (lo, hi) = all().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[i]), hi.max(p[i])));
        if lo.is_finite() && hi > lo {
            (lo, hi)
        } else if lo.is_finite() {
            (lo - 1.0, lo + 1.0)
        } else {
            (0.0, 1.0)
        }
    };
    let ((x0, x1), (y0, y1)) = (range(0), range(1));
    let (sx, sy) = (tick_step(x1 - x0), tick_step(y1 - y0));
    let (x0, x1, y0, y1) =
        ((x0 / sx).floor() * sx, (x1 / sx).ceil() * sx, (y0 / sy).floor() * sy, (y1 / sy).ceil() * sy);
    let at = |p: &[f64; 2]| {
        [left + (p[0] - x0) / (x1 - x0) * (right - left), bottom - (p[1] - y0) / (y1 - y0) * (bottom - top)]
    };
    let grey = (0.75, 0.75, 0.75);
    let mut out = vec![Mark::Text([left, 12.0], plot.title.clone(), 10.0, 0.0)];
    let mut x = x0;
    while x <= x1 + sx * 1e-6 {
        out.push(Mark::Line(vec![at(&[x, y0]), at(&[x, y1])], grey, 0.4));
        out.push(Mark::Text([at(&[x, y0])[0], bottom + 12.0], tick(x, sx), 7.0, 0.5));
        x += sx;
    }
    let mut y = y0;
    while y <= y1 + sy * 1e-6 {
        out.push(Mark::Line(vec![at(&[x0, y]), at(&[x1, y])], grey, 0.4));
        out.push(Mark::Text([left - 4.0, at(&[x0, y])[1] + 2.5], tick(y, sy), 7.0, 1.0));
        y += sy;
    }
    out.push(Mark::Text([(left + right) / 2.0, bottom + 24.0], plot.x_label.clone(), 8.0, 0.5));
    out.push(Mark::Text([left, top - 6.0], plot.y_label.clone(), 8.0, 0.5));
    let mut legend = left;
    for (i, (name, points, dots)) in plot.series.iter().enumerate() {
        let color = COLORS[i.min(COLORS.len() - 1)];
        // At most about 800 points a series: a cycle sampled each millisecond would make the PDF large for nothing. The
        // lowest and highest of each stretch stay, so that a peak one sample wide still shows.
        if *dots {
            out.extend(charts::scatter(points, 800).iter().filter(|p| valid(p)).map(|p| Mark::Dot(at(p), color)));
        } else {
            for segment in points.split(|p| !valid(p)).filter(|s| !s.is_empty()) {
                if let [point] = segment {
                    out.push(Mark::Dot(at(point), color));
                } else {
                    let buckets = (400 * segment.len() / points.len()).max(1);
                    let shown = peak_keeping(segment.len(), |i| segment[i], buckets);
                    out.push(Mark::Line(shown.iter().map(at).collect(), color, 1.0));
                }
            }
        }
        out.push(Mark::Line(vec![[legend, h - 6.0], [legend + 14.0, h - 6.0]], color, 2.0));
        out.push(Mark::Text([legend + 18.0, h - 3.5], name.clone(), 7.0, 0.0));
        legend += 30.0 + width(name, 7.0, false);
    }
    out
}

impl Plot {
    /// The plot as one SVG picture of 720 by 300, as the report draws it; the app saves its plots with it too.
    pub fn svg(&self) -> String {
        let plot = self;
        let mut out = String::new();
        let (w, h) = (720.0, 300.0);
        _ = write!(
            out,
            "<svg viewBox=\"0 0 {w} {h}\" xmlns=\"http://www.w3.org/2000/svg\" font-family=\"Helvetica,Arial,sans-serif\">"
        );
        for mark in marks(plot, w, h) {
            match mark {
                Mark::Line(points, c, width) => {
                    let p: Vec<String> = points.iter().map(|p| format!("{:.1},{:.1}", p[0], p[1])).collect();
                    _ = write!(
                        out,
                        "<polyline fill=\"none\" stroke=\"{}\" stroke-width=\"{width}\" points=\"{}\"/>",
                        rgb(c),
                        p.join(" ")
                    );
                }
                Mark::Dot(p, c) => {
                    _ = write!(out, "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"1\" fill=\"{}\"/>", p[0], p[1], rgb(c))
                }
                Mark::Text(p, text, size, anchor) => {
                    let anchor = if anchor == 0.0 {
                        "start"
                    } else if anchor == 1.0 {
                        "end"
                    } else {
                        "middle"
                    };
                    _ = write!(
                        out,
                        "<text x=\"{:.1}\" y=\"{:.1}\" font-size=\"{size}\" text-anchor=\"{anchor}\">{}</text>",
                        p[0],
                        p[1],
                        escape(&text)
                    );
                }
            }
        }
        out + "</svg>"
    }
}

fn escape(text: &str) -> String {
    text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn rgb(c: (f64, f64, f64)) -> String {
    format!("rgb({},{},{})", (c.0 * 255.0) as u8, (c.1 * 255.0) as u8, (c.2 * 255.0) as u8)
}

/// The endings a report's file may have: PDF, and HTML under both its names.
pub const ENDINGS: [&str; 3] = [".pdf", ".html", ".htm"];

impl Report {
    /// The file `path` is to hold: a PDF or HTML by its ending, any other refused (a .docx that holds HTML opens
    /// nowhere). A logo a PDF cannot take is refused.
    pub fn file(&self, path: &str, lang: &str) -> Result<Vec<u8>, ConfigError> {
        let ending = path.to_lowercase();
        if !ENDINGS.iter().any(|e| ending.ends_with(e)) {
            return Err(ConfigError::Part("error-report-ending", path.into()));
        }
        if !ending.ends_with(".pdf") {
            return Ok(self.html(lang).into_bytes());
        }
        if self.blocks.iter().any(|b| matches!(b, Block::Picture(p) if p.pdf().is_none())) {
            return Err(ConfigError::Part("error-report-logo", "offer.logo".into()));
        }
        Ok(self.pdf())
    }

    /// One HTML file with no outside references, for a browser or for printing.
    pub fn html(&self, lang: &str) -> String {
        let mut out = format!(
            "<!doctype html>\n<html lang=\"{lang}\"><head><meta charset=\"utf-8\"><title>{0}</title><style>\
             @page{{size:A4;margin:18mm}} body{{font:13px/1.45 Helvetica,Arial,sans-serif;color:#111;max-width:960px;margin:24px auto;padding:0 16px}}\
             h1{{font-size:22px}} h2{{font-size:16px;margin-top:28px;border-bottom:1px solid #999}} table{{border-collapse:collapse;width:100%;margin:8px 0}}\
             th,td{{border:1px solid #bbb;padding:3px 6px;text-align:left;vertical-align:top}} th{{background:#eee}} tr.fail td{{background:#fbe3e3;color:#900}} tr.review td{{background:#fff1ce;color:#674100}}\
             svg{{width:100%;max-width:720px;display:block;margin:8px 0}} .sign{{display:grid;grid-template-columns:repeat(3,1fr);gap:16px}}\
             .sign div{{border:1px solid #999;padding:8px}} .sign p{{margin:18px 0 0;border-bottom:1px solid #333;font-size:11px;color:#555}}\
             tr{{break-inside:avoid}} .sign,svg{{break-inside:avoid}}</style></head><body>\n<h1>{0}</h1>\n",
            escape(&self.title)
        );
        for block in &self.blocks {
            match block {
                Block::Heading(text) => _ = writeln!(out, "<h2>{}</h2>", escape(text)),
                Block::Text(text) => _ = writeln!(out, "<p>{}</p>", escape(text)),
                Block::Table(head, rows) | Block::Coverage(head, rows) => {
                    let marked = if matches!(block, Block::Coverage(..)) {
                        "<tr class=\"review\">"
                    } else {
                        "<tr class=\"fail\">"
                    };
                    out += "<table><tr>";
                    head.iter().for_each(|h| _ = write!(out, "<th>{}</th>", escape(h)));
                    out += "</tr>\n";
                    for (cells, highlight) in rows {
                        out += if *highlight { marked } else { "<tr>" };
                        cells.iter().for_each(|c| _ = write!(out, "<td>{}</td>", escape(c)));
                        out += "</tr>\n";
                    }
                    out += "</table>\n";
                }
                Block::Plot(plot) => out += &(plot.svg() + "\n"),
                Block::Picture(picture) => out += &(picture.html() + "\n"),
                Block::SignOff(roles, fields) => {
                    out += "<div class=\"sign\">";
                    for role in roles {
                        _ = write!(out, "<div><b>{}</b>", escape(role));
                        fields.iter().for_each(|f| _ = write!(out, "<p>{}</p>", escape(f)));
                        out += "</div>";
                    }
                    out += "</div>\n";
                }
            }
        }
        out + "</body></html>\n"
    }

    /// The same report as a PDF of A4 pages.
    pub fn pdf(&self) -> Vec<u8> {
        let mut pdf = Pdf::new();
        pdf.text(MARGIN, &self.title, 16.0, true);
        pdf.y += 8.0;
        for block in &self.blocks {
            match block {
                Block::Heading(text) => {
                    pdf.room(60.0);
                    pdf.y += 10.0;
                    pdf.text(MARGIN, text, 12.0, true);
                    pdf.rule(pdf.y + 2.0, 0.6);
                    pdf.y += 6.0;
                }
                Block::Text(text) => {
                    for line in wrap(text, WIDTH, 9.0, false) {
                        pdf.room(12.0);
                        pdf.text(MARGIN, &line, 9.0, false);
                    }
                    pdf.y += 4.0;
                }
                Block::Table(head, rows) => pdf.table(head, rows, (0.98, 0.88, 0.88)),
                Block::Coverage(head, rows) => pdf.table(head, rows, (1.0, 0.95, 0.81)),
                Block::Picture(picture) => {
                    let Some((object, [w, h])) = picture.pdf() else { continue };
                    let scale = (60.0 / h).min(240.0 / w);
                    pdf.room(h * scale + 8.0);
                    pdf.images.push(object);
                    let (n, y) = (pdf.images.len(), PAGE.1 - pdf.y - h * scale);
                    let (w, h) = (w * scale, h * scale);
                    _ = writeln!(Bytes(pdf.page()), "q {w:.2} 0 0 {h:.2} {MARGIN} {y:.2} cm /I{n} Do Q");
                    pdf.y += h + 8.0;
                }
                Block::Plot(plot) => {
                    let (w, h) = (WIDTH, 230.0);
                    pdf.room(h + 6.0);
                    let (x0, y0) = (MARGIN, pdf.y);
                    for mark in marks(plot, w, h) {
                        match mark {
                            Mark::Line(points, c, width) => {
                                pdf.line(&points.iter().map(|p| [x0 + p[0], y0 + p[1]]).collect::<Vec<_>>(), c, width)
                            }
                            Mark::Dot(p, c) => {
                                pdf.line(&[[x0 + p[0] - 0.6, y0 + p[1]], [x0 + p[0] + 0.6, y0 + p[1]]], c, 1.2)
                            }
                            Mark::Text(p, text, size, anchor) => pdf.text_at(
                                x0 + p[0] - anchor * width(&text, size, false),
                                y0 + p[1],
                                &text,
                                size,
                                false,
                            ),
                        }
                    }
                    pdf.y += h + 6.0;
                }
                Block::SignOff(roles, fields) => {
                    let column = WIDTH / roles.len() as f64;
                    pdf.room(40.0 + 30.0 * fields.len() as f64);
                    let top = pdf.y;
                    for (i, role) in roles.iter().enumerate() {
                        let x = MARGIN + i as f64 * column;
                        pdf.text_at(x, top + 12.0, role, 10.0, true);
                        for (j, field) in fields.iter().enumerate() {
                            let y = top + 46.0 + 30.0 * j as f64;
                            pdf.line(&[[x, y], [x + column - 14.0, y]], (0.2, 0.2, 0.2), 0.5);
                            pdf.text_at(x, y + 9.0, field, 7.0, false);
                        }
                    }
                    pdf.y = top + 46.0 + 30.0 * fields.len() as f64;
                }
            }
        }
        pdf.finish(&self.title)
    }
}

const PAGE: (f64, f64) = (595.0, 842.0);
const MARGIN: f64 = 40.0;
const WIDTH: f64 = PAGE.0 - 2.0 * MARGIN;
const BOTTOM: f64 = PAGE.1 - 50.0;

/// Helvetica's advance widths of the printable ASCII characters (AFM, per 1000 units of the font size).
const HELVETICA: [u16; 95] = [
    278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556,
    556, 556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833,
    722, 778, 667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556, 333, 556, 556, 500, 556,
    556, 278, 556, 556, 222, 222, 500, 222, 833, 556, 556, 556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334,
    260, 334, 584,
];

/// Text width in points. Bold is taken as 6 % wider: shortcut: the bold metrics are not in the table, upgrade if a
/// bold column ever needs to fit exactly.
fn width(text: &str, size: f64, bold: bool) -> f64 {
    let units: f64 =
        text.chars().map(|c| HELVETICA.get((c as usize).wrapping_sub(32)).copied().unwrap_or(556) as f64).sum();
    units * size / 1000.0 * if bold { 1.06 } else { 1.0 }
}

/// `text` broken at spaces into lines no wider than `room`; a word wider than the room is cut.
fn wrap(text: &str, room: f64, size: f64, bold: bool) -> Vec<String> {
    let mut lines = vec![String::new()];
    for word in text.split(' ') {
        let last = lines.last_mut().unwrap();
        let joined = if last.is_empty() { word.to_string() } else { format!("{last} {word}") };
        if width(&joined, size, bold) <= room || last.is_empty() {
            *last = joined;
        } else {
            lines.push(word.to_string());
        }
        while width(lines.last().unwrap(), size, bold) > room && lines.last().unwrap().chars().count() > 1 {
            let long = lines.pop().unwrap();
            let fit = (1..=long.chars().count())
                .take_while(|&n| width(&long.chars().take(n).collect::<String>(), size, bold) <= room)
                .last()
                .unwrap_or(1);
            lines.push(long.chars().take(fit).collect());
            lines.push(long.chars().skip(fit).collect());
        }
    }
    lines
}

/// A text as a PDF string in WinAnsiEncoding, the encoding of the standard fonts: Latin-1 as it is, the few
/// typographic characters it has elsewhere, anything else as "?".
fn pdf_string(text: &str) -> Vec<u8> {
    let mut out = vec![b'('];
    for c in text.chars() {
        let byte = match c {
            ' '..='~' | '\u{a0}'..='\u{ff}' => c as u8,
            '–' => 0x96,
            '—' => 0x97,
            '‚' => 0x82,
            '„' => 0x84,
            '‘' => 0x91,
            '’' => 0x92,
            '“' => 0x93,
            '”' => 0x94,
            '•' => 0x95,
            '…' => 0x85,
            '€' => 0x80,
            '−' => b'-',
            _ => b'?',
        };
        if matches!(byte, b'(' | b')' | b'\\') {
            out.push(b'\\');
        }
        out.push(byte);
    }
    out.push(b')');
    out
}

/// Pages being written; `y` is the next line's top, from the top of the page.
struct Pdf {
    pages: Vec<Vec<u8>>,
    y: f64,
    /// The pictures, "/I1" and on.
    images: Vec<Vec<u8>>,
}

impl Pdf {
    fn new() -> Self {
        Pdf { pages: vec![Vec::new()], y: MARGIN, images: Vec::new() }
    }

    /// A new page unless `height` still fits on this one.
    fn room(&mut self, height: f64) {
        if self.y + height > BOTTOM {
            self.pages.push(Vec::new());
            self.y = MARGIN;
        }
    }

    fn page(&mut self) -> &mut Vec<u8> {
        self.pages.last_mut().unwrap()
    }

    fn text_at(&mut self, x: f64, y: f64, text: &str, size: f64, bold: bool) {
        let page = self.page();
        _ = write!(Bytes(page), "BT /{} {size} Tf {x:.2} {:.2} Td ", if bold { "F2" } else { "F1" }, PAGE.1 - y);
        page.extend(pdf_string(text));
        page.extend(b" Tj ET\n");
    }

    /// A line of text at the left edge `x`, moving down by its leading.
    fn text(&mut self, x: f64, text: &str, size: f64, bold: bool) {
        self.y += size * 1.3;
        self.text_at(x, self.y - size * 0.3, text, size, bold);
    }

    fn line(&mut self, points: &[[f64; 2]], c: (f64, f64, f64), width: f64) {
        let Some(first) = points.first() else { return };
        let page = self.page();
        _ = write!(Bytes(page), "{width} w {} {} {} RG {:.2} {:.2} m", c.0, c.1, c.2, first[0], PAGE.1 - first[1]);
        points[1..].iter().for_each(|p| _ = write!(Bytes(page), " {:.2} {:.2} l", p[0], PAGE.1 - p[1]));
        page.extend(b" S\n");
    }

    fn rule(&mut self, y: f64, width: f64) {
        self.line(&[[MARGIN, y], [MARGIN + WIDTH, y]], (0.5, 0.5, 0.5), width);
    }

    fn fill(&mut self, x: f64, y: f64, w: f64, h: f64, c: (f64, f64, f64)) {
        _ = writeln!(
            Bytes(self.page()),
            "{} {} {} rg {x:.2} {:.2} {w:.2} {h:.2} re f 0 0 0 rg",
            c.0,
            c.1,
            c.2,
            PAGE.1 - y - h
        );
    }

    /// A table across the page: columns as wide as their widest cell where all fit, the wide ones narrowed in
    /// proportion where not; cells wrap. The header repeats on each new page.
    fn table(&mut self, head: &[String], rows: &[(Vec<String>, bool)], highlight: (f64, f64, f64)) {
        let (size, pad) = (7.5, 3.0);
        let natural: Vec<f64> = (0..head.len())
            .map(|i| {
                std::iter::once(width(&head[i], size, true))
                    .chain(rows.iter().map(|r| width(&r.0[i], size, false)))
                    .fold(0.0, f64::max)
                    + 2.0 * pad
            })
            .collect();
        let fair = WIDTH / head.len() as f64;
        let narrow: f64 = natural.iter().filter(|w| **w <= fair).sum();
        let wide: f64 = natural.iter().filter(|w| **w > fair).sum();
        let scale = if narrow + wide <= WIDTH { 1.0 } else { (WIDTH - narrow) / wide };
        let widths: Vec<f64> = natural.iter().map(|w| if *w <= fair { *w } else { w * scale }).collect();
        let draw = |pdf: &mut Pdf, cells: &[String], bold: bool, shade: Option<(f64, f64, f64)>| {
            let lines: Vec<Vec<String>> =
                cells.iter().zip(&widths).map(|(c, w)| wrap(c, w - 2.0 * pad, size, bold)).collect();
            let height = lines.iter().map(Vec::len).max().unwrap_or(1) as f64 * size * 1.25 + 2.0 * pad;
            pdf.room(height);
            let top = pdf.y;
            if let Some(color) = shade {
                pdf.fill(MARGIN, top, widths.iter().sum(), height, color);
            }
            let mut x = MARGIN;
            for (cell, w) in lines.iter().zip(&widths) {
                for (n, line) in cell.iter().enumerate() {
                    pdf.text_at(x + pad, top + pad + size * (1.0 + 1.25 * n as f64) - 1.0, line, size, bold);
                }
                x += w;
            }
            pdf.line(
                &[[MARGIN, top + height], [MARGIN + widths.iter().sum::<f64>(), top + height]],
                (0.7, 0.7, 0.7),
                0.4,
            );
            pdf.y = top + height;
        };
        self.room(30.0);
        draw(self, head, true, Some((0.92, 0.92, 0.92)));
        for (cells, marked) in rows {
            if self.y + 20.0 > BOTTOM {
                self.room(BOTTOM);
                draw(self, head, true, Some((0.92, 0.92, 0.92)));
            }
            draw(self, cells, false, marked.then_some(highlight));
        }
        self.y += 6.0;
    }

    /// The pages with a footer each, in a PDF file.
    fn finish(mut self, title: &str) -> Vec<u8> {
        let count = self.pages.len();
        for n in 0..count {
            let footer = format!("{title} – {} / {count}", n + 1);
            let page = &mut self.pages[n];
            _ = write!(Bytes(page), "BT /F1 7 Tf {MARGIN} 28 Td ");
            page.extend(pdf_string(&footer));
            page.extend(b" Tj ET\n");
        }
        // Objects: 1 catalogue, 2 page tree, 3 and 4 fonts, then per page its page object and its contents.
        let mut objects: Vec<Vec<u8>> = vec![
            b"<< /Type /Catalog /Pages 2 0 R >>".to_vec(),
            format!(
                "<< /Type /Pages /Count {count} /Kids [{}] >>",
                (0..count).map(|n| format!("{} 0 R", 5 + 2 * n)).collect::<Vec<_>>().join(" ")
            )
            .into_bytes(),
            b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>".to_vec(),
            b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>".to_vec(),
        ];
        // The pictures follow the pages.
        let images: String =
            (0..self.images.len()).map(|n| format!("/I{} {} 0 R ", n + 1, 5 + 2 * count + n)).collect();
        for (n, content) in self.pages.into_iter().enumerate() {
            let page = format!(
                "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {} {}] /Resources << /Font << /F1 3 0 R /F2 4 0 R >> /XObject << {images}>> >> /Contents {} 0 R >>",
                PAGE.0,
                PAGE.1,
                6 + 2 * n
            );
            objects.push(page.into_bytes());
            let mut stream = format!("<< /Length {} >>\nstream\n", content.len()).into_bytes();
            stream.extend(content);
            stream.extend(b"\nendstream");
            objects.push(stream);
        }
        objects.extend(self.images);
        let mut out = b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n".to_vec();
        let mut offsets = Vec::new();
        for (i, object) in objects.iter().enumerate() {
            offsets.push(out.len());
            out.extend(format!("{} 0 obj\n", i + 1).bytes());
            out.extend(object);
            out.extend(b"\nendobj\n");
        }
        let xref = out.len();
        out.extend(format!("xref\n0 {}\n0000000000 65535 f \n", objects.len() + 1).bytes());
        offsets.iter().for_each(|o| out.extend(format!("{o:010} 00000 n \n").bytes()));
        out.extend(
            format!("trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n", objects.len() + 1).bytes(),
        );
        out
    }
}

/// `write!` into a byte buffer.
struct Bytes<'a>(&'a mut Vec<u8>);

impl std::fmt::Write for Bytes<'_> {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        self.0.extend(s.as_bytes());
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_gap_splits_the_saved_line_but_not_its_legend() {
        let points = vec![[0., 0.], [1., 1.], [f64::NAN; 2], [3., 1.], [4., 0.]];
        let plot = Plot {
            title: String::new(),
            x_label: String::new(),
            y_label: String::new(),
            series: vec![("signal".into(), points, false)],
        };
        let svg = plot.svg();
        assert_eq!(svg.matches("signal").count(), 1);
        assert_eq!(svg.matches("stroke-width=\"1\"").count(), 2);
        assert!(!svg.contains("NaN"));
    }

    #[test]
    fn exported_dots_keep_an_isolated_peak() {
        let mut points = vec![[0.0, 0.0]; 1600];
        points[1] = [1.0, 1.0];
        let plot = Plot {
            title: String::new(),
            x_label: String::new(),
            y_label: String::new(),
            series: vec![(String::new(), points, true)],
        };
        // Both axes run from 0 to 1, so the one peak reaches the top right of the plot.
        assert!(marks(&plot, 720.0, 300.0).iter().any(|m| matches!(m, Mark::Dot([710.0, 34.0], _))));
    }

    /// The ids of an `error-cycle-fails-already` detail become the labels, each once, joined by "; "; a linear motor's speed
    /// has its own unit, and an id with no label stays as it is.
    #[test]
    fn failing_check_ids_are_shown_by_their_labels() {
        let tr = |lang| Translations::parse(crate::I18N.iter().find(|(l, _)| *l == lang).unwrap().1);
        let (en, de) = (tr("en"), tr("de"));
        // One id per motor that fails the check: the label once.
        let ids = "motor-speed, no-such-check, motor-speed";
        assert_eq!(check_labels(ids, false, &en), "Motor speed, peak [rad/s]; no-such-check");
        assert_eq!(check_labels(ids, true, &en), "Motor speed, peak [m/s]; no-such-check");
        assert_eq!(check_labels("motor-speed", false, &de), "Motordrehzahl, Spitze [rad/s]");
    }

    #[test]
    fn sources_follow_the_comments() {
        let text = "format_version = 1
# [estimate] all of these
[mass]
# [catalogue] from the data sheet
a_kg = 1.0
b_kg = 2.0

c_kg = 3.0
# [CAD] model.step: m=4
d_kg = 4.0
d2_kg = 4.5
# a note without a tag
e_kg = 5.0
f_kg = 6.0   # [catalogue] at the end of the line
# [catalogue] a line module; its efficiency [estimate]
g = 0.9
[belt]
f = 1
[thermal] # [estimate]
h = 2
[effects]
# Off in the shipped configs: the stiffnesses are [estimate]s.
base_compliance = false
[ratings]
# Placeholders for a drive of this size: the capacitors take the braking.
dc_link_capacitance_uf = 110.0
[[cycle.segment]] # [chosen] the task
g = 1
scales = [
    [1.0, 0.0],
]
h = 2
[[cycle.segment]]
g = 2 # [estimate]
[bounds]
i = 1
";
        let s = sources(text);
        let get = |path: &str| s.get(path).map(String::as_str);
        assert_eq!(get("mass.a_kg"), Some("[catalogue]"));
        assert_eq!(get("mass.b_kg"), Some("[catalogue]"), "a tag holds for the keys right below it");
        assert_eq!(get("mass.c_kg"), Some("[estimate]"), "after a blank line the table's tag holds");
        assert_eq!(get("mass.d_kg"), Some("[cad]"));
        assert_eq!(get("mass.d2_kg"), Some("[estimate]"), "a [cad] line marks one key");
        assert_eq!(
            get("mass.e_kg"),
            Some("[estimate]"),
            "a comment without a tag ends the one above, the table's holds"
        );
        assert_eq!(get("mass.f_kg"), Some("[catalogue]"), "a tag at the end of the line");
        assert_eq!(get("mass.g"), Some("[catalogue] / [estimate]"));
        assert_eq!(get("belt.f"), None);
        assert_eq!(get("thermal.h"), Some("[estimate]"), "a tag after the header");
        assert_eq!(get("effects.base_compliance"), None, "a switch is no datum");
        assert_eq!(get("ratings.dc_link_capacitance_uf"), Some("[placeholder]"), "a comment calling it a placeholder");
        assert_eq!(get("cycle.segment.g"), Some("[chosen] / [estimate]"), "a list of tables: every tag of a key in it");
        assert_eq!(get("cycle.segment.h"), Some("[chosen]"), "after a list over several lines");
        assert_eq!(s.len(), 13, "{s:?}");
        assert_eq!(mark(&s, "cycle.segment.h.share").unwrap(), "[chosen]", "in a list of inline tables: the list's");
        assert_eq!(mark(&s, "belt.f"), None);
    }

    #[test]
    fn dates_and_numbers() {
        assert_eq!(today().len(), 10);
        assert_eq!(number(0.012345), "0.01235");
        assert_eq!(margin(0.25), "+25.0 %");
        assert_eq!(margin(f64::INFINITY), "–");
        assert_eq!(tick_step(10.0), 2.0);
        assert_eq!(tick_step(0.7), 0.2);
        assert_eq!(
            (tick(0.5, 0.5), tick(2.0, 1.0), tick(-1e-17, 0.2), tick(0.4, 0.2)),
            ("0.5".into(), "2".into(), "0.0".into(), "0.4".into())
        );
    }

    #[test]
    fn pdf_is_well_formed() {
        let rows: Vec<(Vec<String>, bool)> = (0..200)
            .map(|i| {
                (
                    vec![
                        format!(
                            "row {i} (with brackets) and a long text that wraps over more than one line of its column"
                        ),
                        "1.0".into(),
                    ],
                    i == 3,
                )
            })
            .collect();
        let plot = Plot {
            title: "p".into(),
            x_label: "x".into(),
            y_label: "y".into(),
            series: vec![("a".into(), vec![[0.0, 1.0], [1.0, -2.0]], false), ("b".into(), vec![[0.5, 0.5]], true)],
        };
        let report = Report {
            title: "Größe – test".into(),
            blocks: vec![
                Block::Heading("h".into()),
                Block::Coverage(vec!["Count".into()], vec![(vec!["2".into()], true), (vec!["0".into()], false)]),
                Block::Table(vec!["a".into(), "b".into()], rows),
                Block::Plot(plot),
                Block::SignOff(vec!["x".into()], vec!["Name".into()]),
            ],
            passed: true,
            not_judged: 0,
        };
        let pdf = report.pdf();
        // One character per byte, so that offsets in the text are offsets in the file.
        let text: String = pdf.iter().map(|&b| if b.is_ascii() { b as char } else { '?' }).collect();
        assert!(text.starts_with("%PDF-1.4") && text.ends_with("%%EOF\n"));
        // Every object starts where the cross-reference table says.
        let xref: usize = text.rsplit("startxref\n").next().unwrap().lines().next().unwrap().parse().unwrap();
        let entries: Vec<usize> =
            text[xref..].lines().skip(3).take_while(|l| l.ends_with(" n ")).map(|l| l[..10].parse().unwrap()).collect();
        for (i, offset) in entries.iter().enumerate() {
            assert!(pdf[*offset..].starts_with(format!("{} 0 obj", i + 1).as_bytes()), "object {}", i + 1);
        }
        let pages = text.matches("/Type /Page ").count();
        assert!(pages >= 3, "200 wrapped rows take several pages: {pages}");
        assert!(text.contains(&format!("/Count {pages}")));
        // Each stream's length is right.
        for part in text.split("<< /Length ").skip(1) {
            let length: usize = part.split_whitespace().next().unwrap().parse().unwrap();
            let body = part.split_once("stream\n").unwrap().1;
            assert_eq!(&body.as_bytes()[length..length + 10], b"\nendstream");
        }
        assert!(pdf.windows(4).any(|w| w == b"Gr\xf6\xdf"), "German letters in WinAnsi");
        assert!(text.contains("\\(with brackets\\)"));
        let html = report.html("en");
        assert_eq!(html.matches("<tr class=\"review\">").count(), 1);
        assert_eq!(html.matches("<tr class=\"fail\">").count(), 1);
        assert!(html.contains("<svg") && html.contains("Größe"));
    }
}
