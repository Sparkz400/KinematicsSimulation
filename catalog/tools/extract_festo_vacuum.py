"""Extracts Festo's suction cups VAS and bellows cups VASB (2023/05) into catalog/festo/suction_cups.csv and the vacuum
generators VN (2025/09) into catalog/festo/vacuum_generators.csv.

    pdftotext -table -enc UTF-8 VAS_EN.PDF vas.txt      (xpdf 4.x; VN_EN.PDF alike)
    python tools/catalog.py extract festo_vacuum vas.txt vn.txt

Cups: per data sheet one table with a value per diameter ("SI: 31" and "PUR: 34" where the two materials differ) and the
ordering tables with weight and part number. Generators: "Performance data" per ejector characteristic and nozzle.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, cells, lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402


def cups(text):
    rows = []
    starts = [i for i, line in enumerate(text) if re.match(r"^Suction cup @\s+\[mm\]\s+\d+\s+\d", line)]
    if len(starts) != 4:
        raise ValueError(f"{len(starts)} data tables of cups, expected 4")
    for s, start in enumerate(starts):
        end = starts[s + 1] if s + 1 < len(starts) else len(text)
        sizes = cells(text[start])[2:]
        n = len(sizes)

        def get(label):
            values = cells(text[after(text, label, start)])[2:]
            if len(values) != n:
                raise ValueError(f"table {s + 1} {label}: {values}")
            return values

        force_line = after(text, r"^Holding force at nominal", start)
        force, second = get(r"^Holding force at nominal"), text[force_line + 1]
        volume, stroke = get(r"^Suction cup volume\s"), get(r"^Suction cup height")
        effective = get(r"^Effective suction cup") if s in (0, 2) else [""] * n
        other = iter(re.findall(r"PUR: ([\d.]+)", second))
        forces = {}
        for size, value in zip(sizes, force):
            if value.startswith("SI: "):
                forces[size] = {"SI": value[4:], "PUR": next(other)}
            else:
                forces[size] = {m: value for m in ("SI", "PUR", "NBR")}
        if next(other, None) is not None:
            raise ValueError(f"table {s + 1}: more PUR forces than SI ones")
        for line in text[start:end]:
            m = re.search(r"(\d+)\s+(\S+)\s+(\d+)\s+[a-z]?(\d{5,7})\s+((VASB?)-(\d+)-(\S+?)-(NBR|SI-B|PUR-B))\s*$", line)
            if not m:
                continue
            size, connection, weight, article, name, shape, named, _, material = m.groups()
            if size != named:
                raise ValueError(f"{name} in the row of {size} mm")
            i = sizes.index(size)
            rows.append({"part_number": name, "vendor": "festo", "series": shape, "order_number": article,
                         "shape": "flat" if shape == "VAS" else "bellows with 1.5 convolutions", "material": material.removesuffix("-B"),
                         "connection": connection, "diameter_m": to_si(size, "milli"),
                         "effective_diameter_m": to_si(effective[i], "milli"), "force_vacuum_pa": "70000",
                         "holding_force_n": forces[size][material.removesuffix("-B")], "volume_m3": to_si(volume[i], "cubic_centi"),
                         "height_compensation_m": to_si(stroke[i], "milli"), "mass_kg": to_si(weight, "milli")})
    if len(rows) != 11 + 18 + 8 + 16:
        raise ValueError(f"{len(rows)} cups, expected 53")
    return rows


def generators(text):
    rows = []
    high, low = after(text, r"^Performance data – High vacuum"), after(text, r"^Performance data – High suction rate")
    for start, kinds in ((high, "HHHHHHMMM"), (low, "LLLLLLN")):
        n = len(kinds)

        def get(label, offset=0):
            values = cells(text[after(text, label, start) + offset])[2:]
            if len(values) != n:
                raise ValueError(f"{kinds} {label}: {values}")
            return [number(v) for v in values]

        nozzle, rate, at = get(r"^Nominal width of Laval"), get(r"^Max. suction rate"), get(r"^Operating pressure for max. suction rate")
        vent = get(r"^Pressurisation time")
        vacuum, best = (get(r"^Max. vacuum"), get(r"^Operating pressure for max. vacuum")) if start == high else ([""] * n, [""] * n)
        for i, kind in enumerate(kinds):
            name = {"0.45": "05", "0.7": "07", "0.95": "10", "1.4": "14", "2.0": "20", "3.0": "30"}[nozzle[i]]
            rows.append({"part_number": f"VN-{name}-{kind}", "vendor": "festo", "series": "VN",
                         "characteristic": {"H": "high vacuum standard", "M": "high vacuum inline", "L": "high suction rate standard",
                                            "N": "high suction rate inline"}[kind],
                         "nozzle_diameter_m": to_si(nozzle[i], "milli"), "max_vacuum": to_si(vacuum[i], "percent"),
                         "max_vacuum_at_supply_pa": to_si(best[i], "bar"), "max_suction_flow_m3_s": to_si(rate[i], "litre_minute"),
                         "max_suction_flow_at_supply_pa": to_si(at[i], "bar"), "vent_time_1_litre_s": vent[i], "vent_residual_vacuum_pa": "5000"})
    return rows


def main(vas, out_dir, vn):
    write(Path(out_dir) / "suction_cups.csv", cups(lines(vas)))
    write(Path(out_dir) / "vacuum_generators.csv", generators(lines(vn)))


if __name__ == "__main__":
    main(*sys.argv[1:4])
