"""Checks the documents under docs/ (CI job `catalogue`, tools/prepr.ps1; needs only Python):

- every relative link and anchor in docs/*.md and docs/de/*.md leads somewhere, and every table row stands in a table
  and has as many cells as its head;
- each German document (docs/de/) has the build of its English one: the same headings (level by level), the same code
  blocks, the same tables with the same rows, and the same numbers in each row.

    python tools/check_docs.py          -> prints what differs, exit code 1
    python tools/check_docs.py test     -> its own tests
"""

import difflib
import re
import sys
from collections import Counter
from pathlib import Path

import mdbook_repo_links

DOCS = Path(__file__).resolve().parent.parent / "docs"
PAIRS = {
    "fieldbus-emulation": "feldbus-emulation",
    "fmi": "fmi",
    "install": "installation",
    "integrations": "integrationen",
    "machine-files": "maschinendateien",
    "measurement-procedure": "messanleitung",
    "mechanisms": "mechanismen",
    "model-reference": "modellreferenz",
    "overview": "ueberblick",
    "plc": "sps",
    "python": "python",
    "quick-start": "schnellstart",
    "user-guide": "benutzerhandbuch",
    "validation": "validierung",
    "web": "web",
}
# English only: reference tables of keys and names, and pages for developers.
ENGLISH_ONLY = {"SUMMARY", "catalogue", "config-reference", "dashboard", "mcp"}

LINK = re.compile(r"\]\((?![a-z][a-z0-9+.-]*:)([^)#\s]*)(?:#([^)\s]+))?\)")
NUMBER = re.compile(r"\d+(?:[.,]\d+)*")


def parse(text):
    """(headings [(level, title, line)], code blocks [(language, lines, line)], tables [[(cells, line)]], prose [(line, text)])"""
    headings, blocks, tables, prose = [], [], [], []
    fence, row_before = None, False
    for n, line in enumerate(text.splitlines(), 1):
        mark = re.match(r"\s*(`{3,}|~{3,})(.*)", line)
        if fence:
            if mark and mark[1].startswith(fence) and not mark[2].strip():
                fence = None
            else:
                blocks[-1][1].append(line.strip())
            continue
        if mark:
            fence, row_before = mark[1], False
            blocks.append((mark[2].strip(), [], n))
            continue
        prose.append((n, line))
        heading = re.match(r"(#{1,6})\s+(.*?)\s*$", line)
        if heading:
            headings.append((len(heading[1]), heading[2], n))
        row = line.strip().startswith("|")
        if row:
            if not row_before:
                tables.append([])
            tables[-1].append((re.split(r"(?<!\\)\|", line.strip().strip("|")), n))
        row_before = row
    return headings, blocks, [t for t in tables if is_table(t)], prose


def is_table(rows):
    """A line of prose may begin with |x| too: a table has the line of dashes."""
    return len(rows) > 1 and all(re.fullmatch(r"\s*:?-+:?\s*", c) for c in rows[1][0])


def slug(title):
    """The anchor GitHub (and mdBook) gives a heading."""
    title = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", title)
    return re.sub(r"[^\w\- ]", "", title.lower()).replace(" ", "-")


def anchors(text):
    seen, out = Counter(), set()
    for _, title, _ in parse(text)[0]:
        s = slug(title)
        out.add(f"{s}-{seen[s]}" if seen[s] else s)
        seen[s] += 1
    return out | set(re.findall(r'<a (?:id|name)="([^"]+)"', text))


def numbers(cells):
    """A row's numbers without code and the unit 1/min (English r/min); a decimal comma counts as a point."""
    text = re.sub(r"`[^`]*`|\]\([^)]*\)|\b1/(min|s)\b", " ", " | ".join(cells))
    return Counter(n.replace(",", ".") for n in NUMBER.findall(text))


def code(language, lines):
    """What both languages share of a code block. Comments are translated; outside TOML so are printed text and made-up
    names (`report.pdf`), and German commands say `--lang de`: there the number of lines, the numbers and the options."""
    bare = [line for line in (re.sub(r"(^|\s)(#|//|<!--).*", "", line).rstrip() for line in lines) if line]
    if language == "toml":
        return bare
    text = "\n".join(bare)
    return len(bare), Counter(NUMBER.findall(text)), Counter(re.findall(r"(?<!\S)--[a-z][a-z0-9-]*", text)) - Counter({"--lang": 99})


def section(items, start, end):
    """The code blocks or tables between two lines."""
    return [i for i in items if start <= (i[2] if isinstance(i, tuple) else i[0][1]) < end]


def compare(en, de):
    """What the German text lacks or has too much, as (German line, message)."""
    (h_en, b_en, t_en, _), (h_de, b_de, t_de, _) = parse(en), parse(de)
    out = []
    matcher = difflib.SequenceMatcher(None, [h[0] for h in h_en], [h[0] for h in h_de], autojunk=False)
    for op, a, b, c, d in matcher.get_opcodes():
        if op != "equal":
            line = h_de[min(c, len(h_de) - 1)][2] if h_de else 0
            out.append((line, f"headings: English {[h[1] for h in h_en[a:b]]}, German {[h[1] for h in h_de[c:d]]}"))
    if out:
        return out  # without the same headings there are no sections to compare
    ends_en, ends_de = ([h[2] for h in hs[1:]] + [10**9] for hs in (h_en, h_de))
    for (_, title, from_en), to_en, (_, _, from_de), to_de in zip(h_en, ends_en, h_de, ends_de):
        blocks = section(b_en, from_en, to_en), section(b_de, from_de, to_de)
        if len(blocks[0]) != len(blocks[1]):
            out.append((from_de, f"{title}: code blocks: English {len(blocks[0])}, German {len(blocks[1])}"))
        else:
            for (lang_en, lines_en, n_en), (lang_de, lines_de, n_de) in zip(*blocks):
                if lang_en != lang_de or code(lang_en, lines_en) != code(lang_de, lines_de):
                    out.append((n_de, f"code block differs from the English one at line {n_en}"))
        tables = section(t_en, from_en, to_en), section(t_de, from_de, to_de)
        if len(tables[0]) != len(tables[1]):
            out.append((from_de, f"{title}: tables: English {len(tables[0])}, German {len(tables[1])}"))
            continue
        for table_en, table_de in zip(*tables):
            n_en, n_de = table_en[0][1], table_de[0][1]
            if len(table_en) != len(table_de):
                out.append((n_de, f"table: English {len(table_en)} rows (line {n_en}), German {len(table_de)}"))
                continue
            for (cells_en, n_en), (cells_de, n_de) in zip(table_en, table_de):
                if len(cells_en) > len(cells_de):  # a German table may name a key in German in a column of its own
                    out.append((n_de, f"columns: English {len(cells_en)} (line {n_en}), German {len(cells_de)}"))
                elif (in_en := numbers(cells_en)) - (in_de := numbers(cells_de)) or len(cells_en) == len(cells_de) and in_en != in_de:
                    out.append((n_de, f"numbers: only English (line {n_en}) {sorted((in_en - in_de).elements())}, "
                                f"only German {sorted((in_de - in_en).elements())}"))
    return out


def broken_rows(text):
    out = []
    prose = parse(text)[3]
    head = None
    for i, (n, line) in enumerate(prose):
        if not line.startswith("|") or not line.rstrip().endswith("|"):
            head = None
            continue
        cells = len(re.split(r"(?<!\\)\|", line.strip().strip("|")))
        if head is None:
            head = cells
            if i + 1 == len(prose) or not re.fullmatch(r"\|(\s*:?-+:?\s*\|)+\s*", prose[i + 1][1]):
                out.append((n, "a row outside a table (a blank line above it, or text between it and the table?)"))
        elif cells != head:
            out.append((n, f"{cells} cells in a table of {head} columns"))
    return out


def broken_links(path):
    out = []
    for n, line in parse(path.read_text(encoding="utf-8"))[3]:
        for target, anchor in LINK.findall(re.sub(r"`[^`]*`", "", line)):
            file = (path.parent / target).resolve() if target else path
            if not file.exists():
                out.append((n, f"no such file: {target}"))
            elif anchor and file.suffix == ".md" and anchor not in anchors(file.read_text(encoding="utf-8")):
                out.append((n, f"no such heading: {target}#{anchor}"))
    return out


def interface_options(text):
    """Include prose and inline fragments, not only fenced examples."""
    return set(re.findall(r"(?<![\w-])--[a-z][a-z0-9-]*", text)) - {"--lang"}


def messages(text):
    """Fluent message keys and variables, including continuation lines."""
    found = {}
    for key, body in re.findall(r"^([a-z][\w-]*)[ \t]*=(.*(?:\n[ \t]+.*)*)", text, re.M):
        if key in found:
            raise ValueError(f"duplicate message {key}")
        found[key] = set(re.findall(r"\$([\w-]+)", body))
    return found


def language_errors():
    crates = DOCS.parent / "crates"
    known = set()
    # Include secondary resources such as import.de.ftl and detect a file
    # missing in either direction. The runtime reads one message per line.
    pairs = {(f.parent, f.name[:-6]) for f in crates.glob("*/i18n/*.ftl")
             if f.name.endswith(("en.ftl", "de.ftl"))}
    for folder, prefix in sorted(pairs):
        path, twin = folder / (prefix + "en.ftl"), folder / (prefix + "de.ftl")
        try:
            en, de = (messages(p.read_text(encoding="utf-8")) for p in (path, twin))
        except (ValueError, OSError) as exc:
            yield twin, 0, str(exc)
            continue
        known.update(en.keys() & de.keys())
        for file in (path,twin):
            for i, line in enumerate(file.read_text(encoding="utf-8").splitlines(), 1):
                if not line.strip() or line.lstrip().startswith("#"):
                    continue
                if not re.match(r"^[a-z][\w-]*[ \t]*=[ \t]*\S",line):
                    yield file, i, "empty or invalid single-line translation"
        for key in sorted(en.keys() | de.keys()):
            if en.get(key) != de.get(key):
                yield twin, 0, f"{key}: missing message or different variables ({en.get(key)} / {de.get(key)})"


    # Equality of the two tables alone misses an absent key on both sides.
    literal = re.compile(r'"((?:ui|error|cli-error|report|group|resolution|fmi|signal|param|figure)-[a-z][a-z0-9_-]*[a-z0-9])"')
    direct = re.compile(r'\b(?:tr|tr_arg|Failure)\(\s*"([a-z][a-z0-9_-]*-[a-z0-9_-]+)"')
    for file in sorted(crates.glob("*/src/**/*.rs")):
        text = file.read_text(encoding="utf-8")
        # Translation parser unit tests use their own tiny in-memory catalogue.
        if file == crates / "sim-core/src/i18n.rs":
            text = text.partition("#[cfg(test)]")[0]
        for key in sorted((set(literal.findall(text)) | set(direct.findall(text))) - known):
            # One command name and a dispatcher sentinel that requests usage.
            if key not in {"error-budget", "cli-usage"}:
                yield file, 1 + text[:text.index(f'"{key}"')].count("\n"), f"unknown message {key}"


def main():
    found = list(language_errors())
    for path in sorted(DOCS.glob("*.md")) + sorted((DOCS / "de").glob("*.md")):
        found += [(path, n, m) for n, m in broken_links(path) + broken_rows(path.read_text(encoding="utf-8"))]
    for stem in sorted({p.stem for p in DOCS.glob("*.md")} - ENGLISH_ONLY - PAIRS.keys()):
        found.append((DOCS / f"{stem}.md", 0, "neither a German twin (PAIRS) nor in ENGLISH_ONLY of tools/check_docs.py"))
    for en, de in PAIRS.items():
        twin = DOCS / "de" / f"{de}.md"
        if not twin.exists():
            found.append((twin, 0, f"missing: the German docs/{en}.md"))
            continue
        texts = [p.read_text(encoding="utf-8") for p in (DOCS / f"{en}.md", twin)]
        found += [(twin, n, m) for n, m in compare(*texts)]
        left, right = map(interface_options, texts)
        if left != right:
            found.append((twin, 0, f"inline options only English {sorted(left - right)}, only German {sorted(right - left)}"))
    for path, n, message in found:
        print(f"{path.relative_to(DOCS.parent).as_posix()}:{n}: {message}")
    sys.exit(bool(found))


def test():
    en = "# A\n\n| x | y |\n| --- | --- |\n| 1.5 `k = 2` | a |\n\n```toml\nk = 1  # why\n```\n\n## B (c)\n"
    de = "# Ä\n\n| x | y |\n| --- | --- |\n| 1,5 `k = 2` | b |\n\n```toml\nk = 1  # warum\n```\n\n## Ü (c)\n"
    assert compare(en, de) == []
    assert "numbers" in compare(en, de.replace("1,5", "1,6"))[0][1]
    assert "code block" in compare(en, de.replace("k = 1", "k = 2"))[0][1]
    sh = "# A\n```sh\nx a.toml --n 2\n```\n"
    assert compare(sh, sh.replace("a.toml", "b.toml --lang de")) == [] != compare(sh, sh.replace("--n", "--m"))
    assert "headings" in compare(en, de.replace("## Ü", "### Ü"))[0][1]
    assert "rows" in compare(en, de.replace("| 1,5 `k = 2` | b |\n", ""))[0][1]
    assert anchors(de + "## Ü (c)\n") == {"ä", "ü-c", "ü-c-1"}
    assert broken_rows(en) == broken_rows(de) == []
    assert [n for n, _ in broken_rows(en.replace("| 1.5", "\n| 1.5"))] == [6]
    assert "cells" in broken_rows(en.replace("| a |", "| |a| |"))[0][1]
    assert interface_options("run --test a --lang de") == {"--test"}
    assert messages("x = First\n    More { $amount }\ny = Other") == {"x": {"amount"}, "y": set()}
    try:
        messages("x = First\nx = Second")
        assert False, "duplicate message missed"
    except ValueError:
        pass
    mdbook_repo_links.test()
    print("ok")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    test() if sys.argv[1:] == ["test"] else main()
