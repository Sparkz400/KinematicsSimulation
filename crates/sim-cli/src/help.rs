//! The help text: one translation key per line (`cli-help-<command>-<n>`, see `i18n/en.ftl`), so that a line of the file
//! is a line of the text, and the commands' parts can be printed alone.

use sim_core::Translations;

/// Where a line is wrapped, in characters.
const WIDTH: usize = 100;
/// The column an option's description starts in.
const COLUMN: usize = 30;

/// The commands, in the order of the overview.
pub(super) const COMMANDS: [&str; 67] = [
    "list",
    "run",
    "analyze",
    "sweep",
    "optimise",
    "search",
    "transmission",
    "compare-kinematics",
    "design",
    "why",
    "order",
    "place",
    "stand",
    "capability",
    "cad",
    "export",
    "line",
    "cell",
    "verdicts",
    "inventory",
    "component",
    "milling",
    "numerics",
    "uncertainty",
    "posterior",
    "sensitivity",
    "step",
    "bode",
    "tuning",
    "margins",
    "coupled-margins",
    "strength",
    "full-physics",
    "tune",
    "modes",
    "linearise",
    "workspace",
    "faults",
    "diagnose",
    "replay",
    "fit",
    "identify",
    "check-dataset",
    "compare",
    "stop",
    "accuracy",
    "error-budget",
    "learn",
    "report",
    "parts",
    "project",
    "fmu",
    "aas",
    "parameters",
    "urdf",
    "from-cad",
    "tolerances",
    "safety",
    "electrics",
    "networks",
    "performance",
    "contact",
    "calibrate",
    "measure",
    "upgrade",
    "bundle",
    "rerun",
];

/// The topics beside the commands: the options every command takes, the path formats and the units.
const TOPICS: [&str; 3] = ["options", "paths", "units"];

/// `text` in lines of at most `WIDTH` characters, the first behind `first`, the others behind blanks as wide.
fn wrap(first: &str, text: &str) -> Vec<String> {
    // What fits stays as written: a line may be aligned by hand.
    if first.chars().count() + text.chars().count() <= WIDTH {
        return vec![format!("{first}{text}")];
    }
    let rest = " ".repeat(first.chars().count());
    let mut lines: Vec<String> = Vec::new();
    for word in text.split_whitespace() {
        match lines.last_mut() {
            Some(line) if line.chars().count() + 1 + word.chars().count() <= WIDTH => {
                line.push(' ');
                line.push_str(word);
            }
            Some(_) => lines.push(format!("{rest}{word}")),
            None => lines.push(format!("{first}{word}")),
        }
    }
    lines
}

/// The lines `prefix-1`, `prefix-2`, ... of the translation. An option line (`--option ARG  what it does`) comes in two
/// columns, any other line as it is, indented.
fn lines(tr: &Translations, prefix: &str) -> Vec<String> {
    let texts = (1..).map(|n| format!("{prefix}-{n}")).take_while(|key| tr.has(key));
    let mut out = Vec::new();
    for key in texts {
        let text = tr.tr(&key);
        match text.split_once("  ").filter(|_| text.starts_with("--")) {
            Some((option, what)) if option.chars().count() < COLUMN - 2 => {
                out.extend(wrap(&format!("  {option:<width$}", width = COLUMN - 2), what));
            }
            Some((option, what)) => {
                out.push(format!("  {option}"));
                out.extend(wrap(&" ".repeat(COLUMN), what));
            }
            None => out.extend(wrap("  ", text)),
        }
    }
    out
}

/// The help of one command: its usage line, what it does and its options.
fn command(tr: &Translations, name: &str) -> Vec<String> {
    let mut out = lines(tr, &format!("cli-help-{name}"));
    if !out.is_empty() {
        // The usage line stands at the margin, what the command does under it.
        out[0] = out[0].trim_start().to_string();
        out.insert(1, format!("  {}", tr.tr(&format!("cli-help-brief-{name}"))));
    }
    out
}

/// Every command with a few words on what it does, and where to find more.
fn overview(tr: &Translations) -> Vec<String> {
    let mut out: Vec<String> = lines(tr, "cli-help-overview").iter().map(|l| l.trim_start().to_string()).collect();
    for name in COMMANDS {
        out.extend(wrap(&format!("  {name:<20}"), tr.tr(&format!("cli-help-brief-{name}"))));
    }
    out.push(String::new());
    out.extend(lines(tr, "cli-help-more").iter().map(|l| l.trim_start().to_string()));
    out
}

/// The help for `topic`: a command, one of `TOPICS`, or (none) the overview; `None` for a word that is none of these.
pub(super) fn text(tr: &Translations, topic: Option<&str>) -> Option<String> {
    let body = match topic {
        None => overview(tr),
        Some(name) if COMMANDS.contains(&name) => command(tr, name),
        Some(name) if TOPICS.contains(&name) => lines(tr, &format!("cli-help-{name}")),
        Some(_) => return None,
    };
    Some(body.join("\n"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_machines::{LANGUAGES, MACHINES};

    fn texts(lang: &str) -> Translations {
        super::super::texts(lang, MACHINES[0])
    }

    /// Every command and topic has a help in both languages, no line is wider than 100 characters, and the German has
    /// the lines of the English (a line of one without the other is a gap).
    #[test]
    fn every_command_has_help_in_both_languages_within_100_columns() {
        for lang in LANGUAGES {
            let tr = texts(lang);
            for topic in COMMANDS.iter().chain(&TOPICS) {
                let help = text(&tr, Some(topic)).unwrap_or_default();
                assert!(help.lines().count() > 1, "{lang} {topic}: {help}");
                assert!(!help.contains("cli-help"), "{lang} {topic}: a key without its text");
                assert!(help.lines().all(|l| l.chars().count() <= WIDTH), "{lang} {topic}: {help}");
            }
            let overview = text(&tr, None).unwrap();
            assert!(!overview.contains("cli-help"), "{lang}: {overview}");
            assert!(overview.lines().all(|l| l.chars().count() <= WIDTH), "{lang}: {overview}");
            assert!(COMMANDS.iter().all(|c| overview.contains(c)), "{lang}: every command is in the overview");
        }
        let (en, de) = (texts("en"), texts("de"));
        // Per key, so that wrapping does not matter: as many lines, and the same option first on each option line.
        let keys = |tr: &Translations, name: &str| -> Vec<String> {
            (1..)
                .map(|n| format!("cli-help-{name}-{n}"))
                .take_while(|key| tr.has(key))
                .map(|key| tr.tr(&key).split_whitespace().next().unwrap_or("").to_string())
                .map(|word| if word.starts_with("--") { word } else { String::new() })
                .collect()
        };
        for name in COMMANDS.iter().chain(&TOPICS) {
            assert_eq!(keys(&en, name), keys(&de, name), "{name}: the same lines and options in both languages");
        }
        assert!(text(&en, Some("no-such-command")).is_none());
    }

    /// The help of a command names every option its parser accepts, and the help of the options every option all commands
    /// take (a misspelt option is refused, so an option the help leaves out could not be found): the options of the
    /// parser and the help cannot drift apart.
    #[test]
    fn the_help_names_every_option_the_parser_takes() {
        let tr = texts("en");
        for name in COMMANDS {
            let help = text(&tr, Some(name)).unwrap();
            for option in super::super::command_options(Some(name)) {
                let named = help.split(|c: char| !(c.is_alphanumeric() || c == '-')).any(|word| word == *option);
                assert!(named, "{name}: {option} is not in\n{help}");
            }
        }
        let common = text(&tr, Some("options")).unwrap();
        for option in super::super::COMMON {
            assert!(common.contains(option), "{option} is not in\n{common}");
        }
    }

    /// The rows of a page's table whose first cell is `head`: their cells.
    fn table(page: &'static str, head: &str) -> Vec<Vec<&'static str>> {
        let first = format!("| {head} |");
        let rows = page.lines().skip_while(|line| !line.starts_with(&first)).skip(2);
        rows.take_while(|line| line.starts_with('|'))
            .map(|line| line.trim_matches('|').split(" | ").map(str::trim).collect())
            .collect()
    }

    /// The names a cell gives; `None` for a dash, which has to come with its reason.
    fn names(cell: &str) -> Option<Vec<&str>> {
        if let Some(reason) = cell.strip_prefix('—') {
            assert!(reason.trim().len() >= 6, "a dash without its reason: {cell}");
            return None;
        }
        let names: Vec<&str> = cell.split(", ").map(|name| name.trim_matches('`')).collect();
        assert!(cell.matches('`').count() == 2 * names.len(), "names or a dash with the reason: {cell}");
        Some(names)
    }

    /// The parity table of docs/integrations.md has every command, every function of the Python module and every tool of the
    /// MCP server, and nothing that is not there; each command has its counterpart in the app, in Python and over MCP, or
    /// the reason why not; what it says the app shows is a text of the app, and the German page gives the same names.
    #[test]
    fn parity_of_the_front_ends_is_in_the_documentation() {
        use std::collections::BTreeSet;
        let pages = [
            ("en", include_str!("../../../docs/integrations.md"), "What", ['"', '"']),
            ("de", include_str!("../../../docs/de/integrationen.md"), "Was", ['„', '“']),
        ];
        let stubs = include_str!("../../sim-py/python/kinematics_sim/kinematics_sim.pyi");
        let server = include_str!("../../sim-py/python/kinematics_sim/mcp.py");
        let word = |line: &'static str| line.split(['(', ':']).next().unwrap();
        let functions: BTreeSet<&str> = stubs
            .lines()
            .filter_map(|line| line.strip_prefix("def ").or(line.strip_prefix("class ")).map(word))
            .filter(|name| !["Cancelled", "MachineRow"].contains(name))
            .collect();
        let tools: BTreeSet<&str> = server
            .split("\n@_tool\n")
            .skip(1)
            .filter_map(|text| text.trim_start_matches("async ").strip_prefix("def ").map(word))
            .collect();
        assert!(functions.len() > 50 && tools.len() > 50, "{functions:?} {tools:?}");
        let mut given = Vec::new();
        for (lang, page, what, quotes) in pages {
            let (commands, others) = (table(page, "`sim-cli`"), table(page, what));
            let listed: Vec<&str> = commands.iter().map(|row| row[0].trim_matches('`')).collect();
            assert_eq!(listed, COMMANDS, "{lang}: every command, in the order of the help");
            let all = || commands.iter().chain(&others);
            for (column, there) in [(2, &functions), (3, &tools)] {
                let named: BTreeSet<&str> = all().filter_map(|row| names(row[column])).flatten().collect();
                assert_eq!(&named, there, "{lang}, column {column}: the page, then the code");
            }
            assert!(others.iter().all(|row| names(row[4]).is_none()), "{lang}: no command, with its reason");
            // The texts of the app, as its language files have them.
            let app = [sim_components::I18N, APP].concat();
            let texts: BTreeSet<&str> = app
                .iter()
                .filter(|(l, _)| *l == lang)
                .flat_map(|(_, text)| text.lines())
                .filter_map(|line| line.split_once(" = ").map(|(_, text)| text))
                .collect();
            for cell in all().map(|row| row[1]) {
                if !cell.starts_with('—') {
                    let labels: Vec<&str> = cell.split(quotes).filter(|text| !["", ", "].contains(text)).collect();
                    let unknown: Vec<_> = labels.iter().filter(|label| !texts.contains(**label)).collect();
                    assert!(!labels.is_empty() && unknown.is_empty(), "{lang}: not in the app: {unknown:?} of {cell}");
                } else {
                    names(cell);
                }
            }
            given.push(all().map(|row| (names(row[2]), names(row[3]), row[1].starts_with('—'))).collect::<Vec<_>>());
        }
        assert_eq!(given[0], given[1], "the same on both pages");
    }

    const APP: &[(&str, &str)] =
        &[("en", include_str!("../../sim-app/i18n/en.ftl")), ("de", include_str!("../../sim-app/i18n/de.ftl"))];
}
