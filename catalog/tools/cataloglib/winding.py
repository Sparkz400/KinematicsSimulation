"""Winding resistance and inductance of a permanent magnet motor from its row of an armature short-circuit braking table
(Siemens configuration manuals: 1FK7 Table 6-15 to 6-17, 1FK2 and 1FT2 Table 5-2).

A shorted winding with the resistance R and the reactance X = p w L of a phase at the speed w the braking starts at carries
I_k / sqrt(1 + x^2), x = R / X, I_k = ke / (p L) (phase, RMS), and brakes with M(n) = 2 M_max / (n / x + x / n), n the share of w.
Its mean over the speed is M_max f(x), f(x) = x ln(1 + 1 / x^2), at most 0.8047 M_max at x = x_opt = 0.5050; and the loss
3 I^2 R at x w is the mechanical power there: M_max = 3 I_k^2 X / (2 w). The six printed columns are then

    external resistor          x_opt X - R
    mean torque without, with  M_max f(R / X), M_max f(x_opt)
    greatest torque            M_max
    current without, with      I_k / sqrt(1 + (R / X)^2), I_k / sqrt(1 + x_opt^2): the current at the speed w

Six numbers for R, X and I_k: least squares, each weighted by its rounding. The manual of the 1FK7 (12.2006) prints R and L
of each motor beside the table: `dynamic_braking_1fk7.csv`, on which the check `the_braking_table_gives_the_printed_resistances`
holds the method (40 rows: the derived R 0.86 to 1.09 of the printed one, median 0.99; the derived L 0.97 to 1.24, median
1.06; the voltage constant ke = I_k X / w within 2.5 % where the data sheet's text gives it).
"""

import math

X_OPT = 0.5050
COLUMNS = ("optimum_resistance_ohm", "braking_torque_rms_nm", "braking_torque_rms_with_resistor_nm", "max_braking_torque_nm",
           "braking_current_rms_a", "braking_current_rms_with_resistor_a")
# The printed R over the derived one on the 1FK7: 1 / 1.09 and 1 / 0.86, rounded outwards.
LOWEST, HIGHEST = 0.91, 1.17


def mean_share(x):
    return x * math.log(1 + 1 / x**2)


def rounding(text, coarse):
    """Half the step a printed number is rounded to; `coarse`: the 1FK2 table prints in steps of 5 of the last digit but one
    (1.35, 7.5, 31.5) and small numbers in full steps."""
    value, digits = float(text), len(text.split(".")[1]) if "." in text else 0
    if not coarse:
        return 0.5 * 10**-digits
    if digits == 0 or (value >= 5 and text.endswith(".5")):
        return 0.25 if value >= 4 else 0.05
    return 0.025 if digits == 2 and value > 0.5 else 0.5 * 10**-digits


def solve(a, b):
    """The solution of a small linear system, by elimination with pivots."""
    n, m = len(b), [row[:] + [v] for row, v in zip(a, b)]
    for i in range(n):
        p = max(range(i, n), key=lambda r: abs(m[r][i]))
        m[i], m[p] = m[p], m[i]
        for r in range(n):
            if r != i:
                k = m[r][i] / m[i][i]
                m[r] = [x - k * y for x, y in zip(m[r], m[i])]
    return [m[i][n] / m[i][i] for i in range(n)]


def fit(row, speed, coarse=True, leave_out=()):
    """(R, X, I_k, M_max, sum of squares) of a row; `speed` in rad/s, or None to leave M_max free (its speed is then
    3 I_k^2 X / (2 M_max)). `leave_out`: columns not used."""
    printed = [float(row[c]) for c in COLUMNS]
    weight = [0.0 if c in leave_out else math.sqrt(3) / rounding(row[c], coarse) for c in COLUMNS]

    def off(p):
        r, x, i = (math.exp(v) for v in p[:3])
        top = math.exp(p[3]) if speed is None else 1.5 * i * i * x / speed
        at = r / x
        model = [X_OPT * x - r, top * mean_share(at), top * mean_share(X_OPT), top, i / math.sqrt(1 + at**2), i / math.sqrt(1 + X_OPT**2)]
        return [(m - v) * w for m, v, w in zip(model, printed, weight)]

    x = printed[0] / 0.4
    p = [math.log(0.1 * x), math.log(x), math.log(printed[4])] + ([math.log(printed[3])] if speed is None else [])
    now, damping = off(p), 1e-3
    for _ in range(500):
        jacobian = [[(a - b) / 1e-6 for a, b in zip(off([v + (1e-6 if j == k else 0) for j, v in enumerate(p)]), now)] for k in range(len(p))]
        normal = [[sum(a * b for a, b in zip(u, v)) * (1 + damping if i == j else 1) for j, v in enumerate(jacobian)] for i, u in enumerate(jacobian)]
        step = solve(normal, [-sum(a * b for a, b in zip(u, now)) for u in jacobian])
        tried = [v + s for v, s in zip(p, step)]
        new = off(tried) if max(map(abs, step)) < 3 else [math.inf]
        if sum(v * v for v in new) <= sum(v * v for v in now):
            p, now, damping = tried, new, damping / 5
            if max(map(abs, step)) < 1e-10:
                break
        else:
            damping *= 5
            if damping > 1e12:
                break
    r, x, i = (math.exp(v) for v in p[:3])
    return r, x, i, math.exp(p[3]) if speed is None else 1.5 * i * i * x / speed, sum(v * v for v in now)


def derive(row, rated_speed):
    """The winding of a 1FK2 or 1FT2: phase resistance with its bounds, pole pairs times phase inductance, the voltage
    constant (line to line, RMS) and the speed the row was computed for. A row that does not fit its rated speed (sum of squares above 15) is read at the speed its own six
    numbers give; the bounds then span both readings."""
    # Printed 6.5 A with the resistor above 6.1 A without: a misprint.
    leave_out = ("braking_current_rms_with_resistor_a",) if row["part_number"].endswith("2306-2AC") else ()
    r, x, i, _, misfit = fit(row, rated_speed, leave_out=leave_out)
    speed, low, high = rated_speed, r, r
    if misfit > 15:
        own, x, i, top, _ = fit(row, None, leave_out=leave_out)
        speed = 1.5 * i * i * x / top
        # The windings for 6000 r/min were computed at 3000 r/min: their speed comes out within 4 % of it.
        if abs(speed / (rated_speed / 2) - 1) < 0.05:
            speed = rated_speed / 2
            own, x, i, _, _ = fit(row, speed, leave_out=leave_out)
            r = low = high = own
        else:
            low, high, r = min(r, own), max(r, own), own
    return r, low * LOWEST, high * HIGHEST, x / speed, math.sqrt(3) * i * x / speed, speed
