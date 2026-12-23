"""Edges of a CAD model as a path file for sim-cli --path. No CAD needed here: simsizing.edges gives the edges.

An edge is (kind, points, centre): "line" with its two ends, "arc" with its ends and points between them at most a third of a
turn apart, "spline" with points along the curve; mm, as CAD has them. centre is None but for an arc."""

import math


def _turns_clockwise(a, b, centre):
    """As the path file counts it: seen from +z, for a plane upright to it from -y, for the y-z plane from +x; in a
    drawing of two axes with the first to the right and the second upwards."""
    p, q = ([x - c for x, c in zip(v, centre)] for v in (a, b))
    if len(p) == 2:
        return p[0] * q[1] - p[1] * q[0] < 0
    n = (p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0])
    size = math.hypot(*n) or 1.0
    if abs(n[2]) > 1e-9 * size:
        return n[2] < 0
    return n[1] > 0 if abs(n[1]) > 1e-9 * size else n[0] < 0


def chained(edges, join=1e-3):
    """The edges in order, each turned so that it starts where the one before ends; refused where they do not meet."""
    rest = [(kind, [tuple(p) for p in points], centre) for kind, points, centre in edges]
    if not rest:
        raise ValueError("no edge selected")
    out = [rest.pop(0)]
    while rest:
        for i, (kind, points, centre) in enumerate(rest):
            fits = {
                "on": math.dist(points[0], out[-1][1][-1]), "on back": math.dist(points[-1], out[-1][1][-1]),
                "before": math.dist(points[-1], out[0][1][0]), "before back": math.dist(points[0], out[0][1][0]),
            }
            how = min(fits, key=fits.get)
            if fits[how] <= join:
                edge = (kind, points[::-1] if how.endswith("back") else points, centre)
                out.insert(0 if how.startswith("before") else len(out), edge)
                rest.pop(i)
                break
        else:
            raise ValueError(f"{len(rest)} of the selected edges do not meet the others")
    return out


def path_text(edges, axes="xyz", source=""):
    """The path file: straight to where the first edge starts, then the edges. `axes`: the machine's, "xyz", "xz" or "xy"."""
    keep = ["xyz".index(a) for a in axes]
    edges = chained(edges)
    if len(axes) == 2:
        gone = ({0, 1, 2} - set(keep)).pop()
        flat = [p[gone] for _, points, _ in edges for p in points]
        if max(flat) - min(flat) > 1e-3:
            raise ValueError(f"the edges do not lie in the machine's plane {axes}")

    def cells(p):
        return ",".join(f"{p[k] / 1000:.9g}" for k in keep)

    lines = [f"# {source}" if source else "# from CAD", f"line,{cells(edges[0][1][0])}"]
    for kind, points, centre in edges:
        for a, b in zip(points, points[1:]):
            if kind == "arc":
                turn = _turns_clockwise([a[k] for k in keep], [b[k] for k in keep], [centre[k] for k in keep])
                lines.append(f"arc,{cells(b)},{cells(centre)},{'cw' if turn else 'ccw'}")
            else:
                lines.append(f"{kind},{cells(b)}")
    return "\n".join(lines) + "\n"
