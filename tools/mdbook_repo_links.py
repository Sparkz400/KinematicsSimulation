"""mdBook preprocessor (docs/book.toml): links from docs/ to files elsewhere in the repository, such as
`../crates/machine-delta-d3/default.toml`, point to the file on GitHub, since the site holds only docs/. So do links to
pages of docs/ that are not in SUMMARY.md, such as development/PROGRESS.md.

mdBook calls it as `mdbook_repo_links.py supports <renderer>` (answer: yes) and then with `[context, book]` as JSON
on stdin, expecting the book back on stdout.
"""

import json
import posixpath
import re
import sys

BLOB = "https://github.com/Sparkz400/KinematicsSimulation/blob/main/"
# A Markdown inline link's target: `](target)` or `](target#anchor)`, not a web or mail link.
LINK = re.compile(r"\]\((?![a-z][a-z0-9+.-]*:)([^)#\s]+)")


def page(path):
    """A page's name in the book: mdBook writes a README.md as index.html, but leaves links to it alone."""
    return re.sub(r"(^|/)README\.md$", r"\1index.md", path.replace("\\", "/"))


def rewrite(content, chapter_path, pages=()):
    base = posixpath.dirname(chapter_path.replace("\\", "/"))

    def repl(m):
        target = posixpath.normpath(posixpath.join("docs", base, m.group(1)))
        if target.startswith("docs/"):
            if not target.endswith(".md"):
                return m.group(0)
            if page(target[len("docs/") :]) in pages:
                return "](" + page(m.group(1))
        return "](" + BLOB + target

    return LINK.sub(repl, content)


def chapters(items):
    for item in items:
        chapter = item.get("Chapter") if isinstance(item, dict) else None
        if chapter:
            if chapter.get("path"):
                yield chapter
            yield from chapters(chapter.get("sub_items", []))


def test():
    pages = {"fmi.md", "de/index.md"}
    assert rewrite("[a](../crates/x.toml#k)", "x.md") == "[a](" + BLOB + "crates/x.toml#k)"
    assert rewrite("[a](../../README.md)", "de/x.md") == "[a](" + BLOB + "README.md)"
    assert rewrite("[a](../fmi.md#b) [c](https://x.org/a)", "de/x.md", pages) == "[a](../fmi.md#b) [c](https://x.org/a)"
    assert rewrite("[a](../development/P.md#b)", "de/x.md", pages) == "[a](" + BLOB + "docs/development/P.md#b)"
    assert rewrite("[a](README.md) ![b](img/c.png)", "de/x.md", pages) == "[a](index.md) ![b](img/c.png)"


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "supports":
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == "test":
        return test()
    # UTF-8 both ways: the default encoding on Windows would mangle the German pages.
    _context, book = json.load(sys.stdin.buffer)
    found = list(chapters(book.get("items", book.get("sections", []))))
    pages = {page(c["path"]) for c in found}
    for c in found:
        c["content"] = rewrite(c["content"], c["path"], pages)
    sys.stdout.buffer.write(json.dumps(book).encode("utf-8"))


if __name__ == "__main__":
    main()
