"""What the extraction scripts of the tables of 23 December 2026 share: the lines of a `pdftotext -table` text, their
cells with positions, and writing a table."""

import csv
import re
from pathlib import Path


def lines(path):
    """The lines of a text file that are not blank."""
    return [line for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip()]


def cells(line):
    """The cells of a line: what two or more spaces part."""
    return [c for c in re.split(r" {2,}", line.strip()) if c]


def after(text, pattern, start=0):
    """Index of the first line from `start` that matches; stops the script when there is none."""
    for i in range(start, len(text)):
        if re.search(pattern, text[i]):
            return i
    raise ValueError(f"no line {pattern!r}")


def number(text):
    """A printed number with a decimal comma or point, as text with a point."""
    value = text.replace(",", ".")
    float(value)
    return value


def write(path, rows):
    """Writes the rows; every row has the columns of the first."""
    header = list(rows[0])
    for row in rows:
        if list(row) != header:
            raise ValueError(f"{path}: columns {list(row)} for {header}")
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=header, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(f"{Path(path).name}: {len(rows)} rows")
