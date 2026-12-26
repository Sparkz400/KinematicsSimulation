"""Print-ready SVG of a replay and its residual on the same clock. No external resources."""
import math
from html import escape


def vertices(values, width):
    """Keep actual samples at both ends and both extrema of each group, in acquisition order."""
    stride = max(1, math.ceil(len(values) / width))
    for start in range(0, len(values), stride):
        group = range(start, min(start + stride, len(values)))
        yield from sorted({start, group[-1], min(group, key=values.__getitem__), max(group, key=values.__getitem__)})


def ticks(values):
    """Enclose the data and zero with a round, readable spacing."""
    low, high = min(0, min(values)), max(0, max(values))
    if low == high:
        return [-1, 0, 1]
    scale = 10 ** math.floor(math.log10((high - low) / 4))
    step = next(s * scale for s in [1, 2, 2.5, 5, 10] if s * scale >= (high - low) / 4)
    return [i * step for i in range(math.floor(low / step), math.ceil(high / step) + 1)]


def figure(title, name, unit, rows, stats, lang="en"):
    """rows is the exact time, measurement, simulation subset used for stats."""
    def tr(en, de):
        return de if lang == "de" else en

    def num(value):
        s = f"{value:.6g}"
        return s.replace(".", ",") if lang == "de" else s

    time, measured, model = zip(*rows)
    errors = [p - m for m, p in zip(measured, model)]
    t0, t1 = time[0], time[-1]
    ink, muted, blue, red = "#132737", "#465d6d", "#006da8", "#b54316"
    left, right = 126, 1128
    width = right - left
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="750" viewBox="0 0 1200 750" role="img">',
           f'<title>{escape(title)} · {escape(name)}</title>',
           '<rect width="1200" height="750" fill="white"/>',
           '<g font-family="Segoe UI, Arial, sans-serif" font-size="17" style="font-variant-numeric:tabular-nums">']

    def label(x, y, text, anchor="start", color=ink, size=17, weight=400):
        svg.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" fill="{color}" '
                   f'font-size="{size}" font-weight="{weight}">{escape(text)}</text>')

    def line(x1, y1, x2, y2, color, stroke=1, dash="none"):
        svg.append(f'<path d="M{x1} {y1}L{x2} {y2}" stroke="{color}" stroke-width="{stroke}" '
                   f'stroke-dasharray="{dash}"/>')

    def x(t):
        return left + width * ((t - t0) / (t1 - t0) if t1 > t0 else 0.5)

    def scale(values, top, bottom):
        marks = ticks(values)

        def y(v):
            return bottom - (v - marks[0]) / (marks[-1] - marks[0]) * (bottom - top)

        for tick in marks:
            line(left, y(tick), right, y(tick), "#81939f" if not tick else "#dbe3e7")
            label(left - 14, y(tick) + 6, num(tick), "end", muted)
        return y

    def curve(values, y, color, dash="none"):
        points = " ".join(f"{x(time[i]):.3f},{y(values[i]):.3f}" for i in vertices(values, width))
        svg.append(f'<polyline points="{points}" stroke="{color}" fill="none" stroke-width="2.4" '
                   f'stroke-linejoin="round" stroke-linecap="round" stroke-dasharray="{dash}"/>')
        if len(values) == 1:
            svg.append(f'<circle cx="{x(t0)}" cy="{y(values[0])}" r="3" fill="{color}"/>')

    label(52, 48, title, size=26, weight=600)
    label(right, 48, f"{len(rows)} " + tr("pairs", "Wertepaare"), "end", muted)
    label(left, 98, f"{name}  [{unit}]", weight=600)
    for pos, color, dash, text in [(744, ink, "none", tr("Measured", "Messung")),
                                   (944, blue, "8 5", tr("Simulation", "Simulation"))]:
        line(pos, 92, pos + 46, 92, color, 3, dash)
        label(pos + 56, 98, text, color=color)
    signal_y = scale(measured + model, 128, 365)
    curve(measured, signal_y, ink)
    curve(model, signal_y, blue, "8 5")
    label(left, 419, tr("Model minus measurement", "Modell minus Messung") + f"  [{unit}]", weight=600)
    peak = stats["signed_at_max"]
    label(right, 419, tr("Largest deviation", "Größte Abweichung") + f"   {num(peak)} {unit}   "
          + tr("at", "bei") + f" {num(stats['peak_time_s'])} s", "end", red)
    residual_y = scale(errors, 448, 613)
    curve(errors, residual_y, red)
    svg.append(f'<circle cx="{x(stats["peak_time_s"])}" cy="{residual_y(peak)}" r="5" '
               f'fill="white" stroke="{red}" stroke-width="3"/>')
    for t in ([t0 + i * (t1 - t0) / 4 for i in range(5)] if t1 > t0 else [t0]):
        label(x(t), 648, num(t) + " s", "middle", muted)
    line(52, 674, right, 674, "#acbac3")
    label(52, 715, tr("RMS error", "Effektivwert des Fehlers") + f"   {num(stats['rms'])} {unit}", weight=600)
    label(right, 715, tr("Mean error", "Mittlerer Fehler") + f"   {num(stats['bias'])} {unit}", "end", weight=600)
    return "\n".join(svg + ["</g></svg>"])
