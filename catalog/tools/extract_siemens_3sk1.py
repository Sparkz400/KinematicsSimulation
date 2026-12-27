"""Extracts Siemens' SIRIUS 3SK1 safety relays from their data sheets into catalog/siemens/safety_relays.csv.

    pdftotext -table -enc UTF-8 3SK1111-1AB30.pdf 3SK1111-1AB30.txt      (xpdf 4.x; one per article)
    python tools/catalog.py extract siemens_3sk1 3SK1111-1AB30.txt 3SK1111-2AB30.txt ...
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, cells, lines, write  # noqa: E402


def relay(path):
    text = [line.strip() for line in lines(path)]

    def last(label):
        """The cells of a line after the label: the value (with its unit)."""
        return " ".join(cells(text[after(text, label)])[1:]).replace(",", ".")

    article = cells(text[0])[-1]
    value, unit = re.fullmatch(r"([\d.]+) (k?g)", last(r"^Net Weight")).groups()
    if "typical" not in text[after(text, r"^backslide delay time after opening") + 1]:
        raise ValueError(f"{article}: not a typical time")
    # The PL and its category of the electronic outputs stand on the line below "performance level (PL)" or on it.
    level = next(m[1] for m in (re.search(r"\b([a-e])$", line) for line in text[after(text, r"^performance level \(PL\)"):]) if m)
    delay = [line for line in text if line.startswith("adjustable OFF-delay")]
    slow = re.findall(r"[\d.]+", delay[0].replace(" ... ", " ")) if delay else ["", ""]
    return {"part_number": article, "vendor": "siemens", "series": "3SK1", "kind": "safety relay",
            "category": last(r"^category according to EN ISO 13849-1"), "performance_level": level,
            "sil": re.search(r"SIL ?(\d)", text[after(text, r"^● .*according to IEC 62061")])[1],
            "pfh_per_h": format(float(last(r"^PFHD with high demand rate according to IEC 62061")), ".1e").replace("e-0", "e-"),
            "mission_time_s": str(int(re.search(r"(\d+) +a$", text[after(text, r"service life according to IEC 61508")])[1]) * 365 * 24 * 3600),
            "response_time_s": format(float(last(r"^backslide delay time after opening").split()[0]) / 1000, "g"),
            "off_delay_min_s": slow[0], "off_delay_max_s": slow[1],
            "mass_kg": value if unit == "kg" else format(float(value) / 1000, "g")}


def main(first, out_dir, *others):
    write(Path(out_dir) / "safety_relays.csv", [relay(path) for path in (first, *others)])


if __name__ == "__main__":
    main(*sys.argv[1:])
