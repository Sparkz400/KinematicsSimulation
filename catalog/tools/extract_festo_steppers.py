"""Extracts Festo's stepper motors EMMT-ST (2026/09) and EMMS-ST (2023/06) into catalog/festo/stepper_motors.csv, and the
peak torque over speed of the EMMT-ST at 48 V DC, without and with field weakening, into
catalog/festo/stepper_torque_curves.csv.

    pdftotext -table -enc UTF-8 EMMT-ST_EN.PDF emmt.txt      (xpdf 4.x; EMMS-ST alike)
    python tools/catalog.py extract festo_steppers emmt.txt emms.txt EMMT-ST_EN.PDF

A row of the data tables has one value per motor length, or one value for all, or merged cells: then a value holds for
the lengths up to where the next value stands. The curves (EMMT-ST pages 11 to 13) are read from the PDF's vector paths;
the curve "[2] Peak torque at 48V DC" is the one that starts at the printed peak torque and ends without torque at the
printed "Max. rotational speed" (within 1 %). "[4] Field weakened peak torque at 48V DC" is the one that holds the peak
torque up to the highest speed; its last line falls straight down where the drive's frequency ends.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib import pdfvec  # noqa: E402
from cataloglib.extraction import after, lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

EMMT = [("42", ["L", "S"]), ("57", ["L", "M"]), ("87", ["L", "M", "S"])]
WORDS = {"L": "Long", "M": "Medium", "S": "Short"}


def spread(found, columns, what):
    """One value per column from the values found with their positions."""
    if len(found) == len(columns):
        return [v for v, _ in found]
    if len(found) == 1:
        return [found[0][0]] * len(columns)
    out = []
    for i in range(len(columns)):
        end = columns[i + 1] if i + 1 < len(columns) else 10 ** 9
        before = [v for v, at in found if at < end]
        if not before:
            raise ValueError(f"{what}: {found} for columns at {columns}")
        out.append(before[-1])
    return out


def printed(line, unit):
    return [(m.group(1).replace(",", ""), m.start()) for m in re.finditer(rf"(?<![\d.,])([\d.,]+) {unit}(?![\w²])", line)]


def volts_per_rad(mv_min):
    """mV min (mV per r/min) -> V s/rad."""
    return to_si(mv_min, "v_per_krpm")


def emmt(text):
    rows, brake = [], after(text, r"^Technical data – Brakes")
    get_brake = lambda label, unit: [v for v, _ in printed(text[after(text, label, brake)], unit)]
    b_torque, b_open = get_brake("^Brake holding torque", "Nm"), get_brake("^Brake separation time", "ms")
    b_close = get_brake("^Brake closing time", "ms")
    weights = [w.replace(",", "") for w in re.findall(r"([\d,]+) g\b", text[after(text, r"^Product weight")])]
    if len(weights) != 14:
        raise ValueError(f"weights {weights}")
    for s, (size, lengths) in enumerate(EMMT):
        start = after(text, rf"^General technical data – EMMT-ST-{size}")
        head = text[after(text, r"^Length ", start)]
        columns = [head.index(WORDS[length]) for length in lengths]
        get = lambda label, unit: spread(printed(text[after(text, label, start)], unit), columns, f"EMMT-ST-{size} {label}")
        c = {k: get(label, unit) for k, label, unit in [
            ("rated_i", "^Nominal motor current", "A"), ("stall_i", "^Continuous stall current", "A"), ("peak_i", "^Peak current", "A"),
            ("hold", "^Motor holding torque", "Nm"), ("rated_t", r"^Nominal torque 1\)", "Nm"), ("peak_t", "^Peak torque", "Nm"),
            ("rated_n", "^Nominal rotary speed", "rpm"), ("max_n", "^Max. rotational speed", "rpm"), ("mech_n", "^Max. mechanical speed", "rpm"),
            ("km", "^Motor constant", "Nm/A"), ("ke", "^Voltage constant, phase", "mVmin"), ("tau", "^Thermal time constant", "min"),
            ("r", "^Phase winding resistance", "Ohm"), ("l", "^Phase winding inductance", "mH"), ("ld", "^Winding longitudinal", "mH"), ("lq", "^Winding cross", "mH")]}
        for i, length in enumerate(lengths):
            title = after(text, rf"^Total output moment\s+of\s+inertia - EMMT-ST-{size}")
            while WORDS[length] not in text[title + 2]:
                title = after(text, rf"^Total output moment\s+of\s+inertia - EMMT-ST-{size}", title + 1)
            j = [v for v, _ in printed(text[after(text, r"^Total mass moment of inertia", title)], "kgcm²")]
            if len(j) != 6:
                raise ValueError(f"EMMT-ST-{size}-{length}: inertia {j}")
            w = 2 * (sum(len(n) for _, n in EMMT[:s]) + i)
            rows.append(row(f"EMMT-ST-{size}-{length}", "EMMT-ST", size, c["rated_i"][i], c["stall_i"][i], c["peak_i"][i], c["hold"][i], c["rated_t"][i],
                            c["rated_n"][i], c["peak_t"][i], c["max_n"][i], c["mech_n"][i], c["km"][i], c["ke"][i], c["r"][i], c["l"][i],
                            c["ld"][i], c["lq"][i], c["tau"][i], j[0], j[1] if size != "87" else j[3], weights[w], weights[w + 1],
                            b_torque[s], b_close[s], b_open[s]))
    return rows


def emms(text):
    rows = []
    masses = after(text, r"^Weights \[g\]")
    names = text[after(text, r"^Size ", masses)].split()[1:]
    weigh = {k: dict(zip(names, text[after(text, label, masses)].split()[-7:])) for k, label in [("no", "^Product weight"), ("brake", "^With brake")]}
    for sizes in (["28", "42"], ["57-S", "57-M"], ["87-S", "87-M", "87-L"]):
        start = after(text, r"^Size\s+" + r"\s+".join(sizes) + r"\s*$")
        brake = after(text, r"^Brake\s*$", start)

        def get(label, at=start):
            line = text[after(text, label, at)]
            values = [v for v in line[line.index("]") + 1:].split() if not v.startswith("±")]
            if len(values) == 1:
                values *= len(sizes)
            if len(values) != len(sizes):
                raise ValueError(f"EMMS-ST {sizes} {label}: {values}")
            return values

        c = {k: get(label) for k, label in [("i", "^Nominal current"), ("n", "^Max. rotational speed"), ("hold", "^Holding torque"),
                                            ("ke", "^Voltage constant"), ("r", "^Winding resistance"), ("l", "^Winding inductance"),
                                            ("j", "^Mass moment of inertia of rotor")]}
        c["b"], c["open"] = get("^Holding torque", brake), get("^Separation time", brake)
        # "0.2 9/0.302)": rotor / rotor with brake, with the footnote mark 2) run into the value.
        line = text[after(text, "^Output moment of inertia", start)]
        with_brake = re.findall(r"/([\d.]+)2\)", line)
        for i, name in enumerate(sizes):
            part = f"EMMS-ST-{ {'28': '28-L', '42': '42-S'}.get(name, name)}"
            rows.append(row(part, "EMMS-ST", name[:2], c["i"][i], "", "", c["hold"][i], "", "", "", c["n"][i], "", "", c["ke"][i], c["r"][i], c["l"][i],
                            "", "", "", c["j"][i], with_brake[i], weigh["no"][name], weigh["brake"][name], c["b"][i], "", c["open"][i]))
    return rows


def row(part, series, size, rated_i, stall_i, peak_i, hold, rated_t, rated_n, peak_t, max_n, mech_n, km, ke, r, l, ld, lq, tau, j, j_brake, mass, mass_brake,
        brake, close, separate):
    return {"part_number": part, "vendor": "festo", "series": series, "flange_m": to_si(size, "milli"), "pole_pairs": "50",
            "step_angle_rad": to_si("1.8", "degree"), "dc_link_voltage_v": "48", "holding_torque_nm": hold, "rated_current_a": rated_i,
            "stall_current_a": stall_i, "max_current_a": peak_i, "rated_torque_nm": rated_t, "rated_speed_rad_s": to_si(rated_n, "rpm"),
            "max_torque_nm": peak_t, "max_speed_rad_s": to_si(max_n, "rpm"), "max_speed_mechanical_rad_s": to_si(mech_n, "rpm"),
            "detent_torque_nm": "", "torque_constant_nm_a": km, "phase_voltage_constant_v_s_rad": volts_per_rad(ke), "phase_resistance_ohm": r,
            "phase_inductance_h": to_si(l, "milli"), "phase_inductance_d_h": to_si(ld, "milli"), "phase_inductance_q_h": to_si(lq, "milli"),
            "thermal_time_constant_s": to_si(tau, "minute"), "rotor_inertia_kgm2": to_si(j, "kgcm2"),
            "rotor_inertia_with_brake_kgm2": to_si(j_brake, "kgcm2"), "mass_kg": to_si(mass, "milli"), "mass_with_brake_kg": to_si(mass_brake, "milli"),
            "brake_torque_nm": brake, "brake_engage_delay_s": to_si(close, "milli"), "brake_release_delay_s": to_si(separate, "milli")}


def whole(numbers):
    """The numbers of an axis: a number the PDF writes in pieces ("80", "0") is put together."""
    out = []
    for text, x, y, size in numbers:
        if out and out[-1][2] == y and 0 <= x - out[-1][1] < 0.6 * size * len(out[-1][0]):
            out[-1] = (out[-1][0] + text, *out[-1][1:])
        else:
            out.append((text, x, y, size))
    return out


def curves(pdf, motors):
    data, objs = pdfvec.load(pdf)
    rows, order = [], ["42-S", "42-L", "57-M", "57-L", "87-S", "87-M", "87-L"]
    graphs = []
    for page in (10, 11, 12):
        paths, texts = pdfvec.interpret(pdfvec.content(objs, pdfvec.pages(data, objs)[page]))
        frames = sorted({(round(min(x for x, _ in s)), round(min(y for _, y in s)), round(max(x for x, _ in s)), round(max(y for _, y in s)))
                         for s in rectangles(paths)}, key=lambda f: -f[1])
        graphs += [(f, paths, texts) for f in frames]
    if len(graphs) != len(order):
        raise ValueError(f"{len(graphs)} graphs, expected {len(order)}")
    for name, ((x0, y0, x1, y1), paths, texts) in zip(order, graphs):
        numbers = whole([t for t in texts if re.fullmatch(r"[\d.]+", t[0])])
        speeds = [t for t in numbers if y0 - 25 < t[2] < y0 - 8 and x0 - 6 < t[1] < x1 + 10]
        torques = [t for t in numbers if t[1] < x0 - 3 and y0 - 10 < t[2] < y1 + 6]
        n_max, m_max = max(float(s[0]) for s in speeds), max(float(t[0]) for t in torques)
        ticks_y = sorted({round(s[0][1], 1) for s in strokes(paths) if len(s) == 2 and abs(s[0][1] - s[1][1]) < 0.1 and abs(abs(s[0][0] - s[1][0]) - 6) < 0.5
                          and abs((s[0][0] + s[1][0]) / 2 - x0) < 1.5 and y0 - 1 < s[0][1] < y1 + 1})
        ticks_x = sorted({round(s[0][0], 1) for s in strokes(paths) if len(s) == 2 and abs(s[0][0] - s[1][0]) < 0.1 and abs(abs(s[0][1] - s[1][1]) - 6) < 0.5
                          and abs((s[0][1] + s[1][1]) / 2 - y0) < 1.5 and x0 - 1 < s[0][0] < x1 + 1})
        per_rpm, per_nm = n_max / (ticks_x[-1] - ticks_x[0]), m_max / (ticks_y[-1] - ticks_y[0])
        motor = next(m for m in motors if m["part_number"] == "EMMT-ST-" + name)
        peak, limit = float(motor["max_torque_nm"]), float(motor["max_speed_rad_s"]) / to_si_rpm()
        drawn = [sorted(((x - ticks_x[0]) * per_rpm, (y - ticks_y[0]) * per_nm) for x, y in s) for s in joined(
            [s for s in strokes(paths, 0.5) if all(x0 - 1 < x < x1 + 1 and y0 - 1 < y < y1 + 1 for x, y in s)], x0)]
        drawn = [points for points in drawn if abs(points[0][1] / peak - 1) < 0.02]
        found = [points for points in drawn if abs(points[-1][0] / limit - 1) < 0.01 and abs(points[-1][1]) < 0.02 * m_max]
        if len(found) != 1:
            raise ValueError(f"EMMT-ST-{name}: {len(found)} curves end at {limit:.0f} r/min, {found}")
        weakened = max((points for points in drawn if len(points) > 5), key=lambda points: points[1][0])
        # Its end: the last torque, then nothing one r/min on (the vertical line's two ends have one speed).
        end = [points for points in weakened if points[0] > weakened[-1][0] - 2]
        weakened = weakened[:-len(end)] + [(end[0][0], max(m for _, m in end)), (end[0][0] + 1, 0.0)]
        for quantity, points in (("peak_torque_48v", found[0]), ("field_weakened_peak_torque_48v", weakened)):
            for speed, torque in points:
                rows.append({"part_number": "EMMT-ST-" + name, "quantity": quantity, "speed_rad_s": to_si(f"{max(speed, 0):.0f}", "rpm"),
                             "torque_nm": repr(round(max(torque, 0), 3))})
    return rows


def to_si_rpm():
    return float(to_si("1", "rpm"))


def strokes(paths, wider=0):
    """The stroked lines; the curves are 1 wide, the grid and the ticks 0.25."""
    return [s for p in paths if p["kind"] == "S" and p["w"] > wider for s in p["subs"]]


def joined(parts, x0):
    """The curves whose pieces are drawn one by one: two pieces that meet away from the torque axis are one."""
    parts = [list(s) for s in parts]
    near = lambda a, b: abs(a[0] - b[0]) < 0.3 and abs(a[1] - b[1]) < 0.3
    i = 0
    while i < len(parts):
        for j in range(len(parts)):
            if j == i:
                continue
            a, b = parts[i], parts[j]
            for one, other in ((a, b), (a[::-1], b), (a, b[::-1]), (a[::-1], b[::-1])):
                if near(one[-1], other[0]) and one[-1][0] > x0 + 2:
                    parts[i] = one + other[1:]
                    del parts[j]
                    i = -1
                    break
            if i == -1:
                break
        i += 1
    return parts


def rectangles(paths):
    """The plot areas: the extent of the horizontal grid lines that have the same left and right end."""
    ends = {}
    for s in strokes(paths):
        if len(s) == 2 and abs(s[0][1] - s[1][1]) < 0.1 and abs(s[0][0] - s[1][0]) > 100:
            ends.setdefault((round(min(s[0][0], s[1][0])), round(max(s[0][0], s[1][0]))), []).append(s[0][1])
    out = []
    for (x0, x1), ys in ends.items():
        ys = sorted(set(ys))
        group = [ys[0]]
        for y in ys[1:] + [10 ** 6]:
            if y - group[-1] > 40:
                if len(group) > 3:
                    out.append([(x0, group[0]), (x1, group[-1])])
                group = []
            group.append(y)
    return out


def main(emmt_text, out_dir, emms_text, emmt_pdf):
    motors = emmt(lines(emmt_text)) + emms(lines(emms_text))
    if len(motors) != 14:
        raise ValueError(f"{len(motors)} motors, expected 14")
    write(Path(out_dir) / "stepper_motors.csv", motors)
    write(Path(out_dir) / "stepper_torque_curves.csv", curves(emmt_pdf, motors))


if __name__ == "__main__":
    main(*sys.argv[1:5])
