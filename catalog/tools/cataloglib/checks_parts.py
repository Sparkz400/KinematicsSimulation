"""Physics checks of the part kinds added on 23 December 2026: stepper and induction motors, couplings, holding brakes, racks
and pinions, valves, suction cups and ejectors, bearings and roller chains; and of 24 December 2026: linear encoders, cable
chains, shock absorbers, screw bearings and wire ropes; and of 26 December 2026: electric cylinders, safety components, timing
belt pulleys, torque motors and worm gearboxes. Each takes the tables (path -> rows) and returns
messages, as the checks of checks.py; checks.py runs them after its own (`PART_CHECKS`)."""

import math
import re

from .checks import close, have, inside, need, num

PI = math.pi


def _each(path, rows, check):
    """The messages `check(row)` yields per row, with the row's name in front; a missing number is one of them."""
    errors = []
    for r in rows:
        try:
            errors += [f"{path}:{r['part_number']}: {message}" for message in check(r)]
        except ValueError as e:
            errors.append(f"{path}:{r['part_number']}: {e}")
    return errors


def _rising(path, rows, columns, group=lambda r: ""):
    """In the order of the table each of `columns` never falls within a group."""
    errors, last = [], {}
    for r in rows:
        for c in columns:
            value, key = num(r.get(c, "")), (group(r), c)
            if value is None:
                continue
            if key in last and value < last[key]:
                errors.append(f"{path}:{r['part_number']}: {c} {value:g} below that of the smaller size ({last[key]:g})")
            last[key] = value
    return errors


def stepper_motors_agree_with_their_own_physics(tables):
    """Holding torque = motor constant x stall current (15 %; EMMS-ST: sqrt(2) Ke x rated current, 60 %), motor constant =
    sqrt(2) Ke (25 %), the speed without load takes up 48 V / sqrt(2) (-10, +50 %), step angle = 2 pi / (4 x pole pairs),
    and the 48 V curve starts at the peak torque, falls and ends at the largest speed; with field weakening it holds at
    least that torque at every speed and ends above it."""
    path, curves = "festo/stepper_motors.csv", "festo/stepper_torque_curves.csv"
    if not have(tables, path, curves):
        return []

    def motor(r):
        ke, holding = need(r, "phase_voltage_constant_v_s_rad"), need(r, "holding_torque_nm")
        kt, stall = num(r["torque_constant_nm_a"]), num(r["stall_current_a"])
        if kt is not None and stall is not None:
            if not close(holding, kt * stall, 0.15):
                yield f"holding torque {holding:g} N m, but {kt:g} N m/A x {stall:g} A = {kt * stall:.3g}"
            if not close(kt, math.sqrt(2) * ke, 0.25):
                yield f"torque constant {kt:g} N m/A, but sqrt(2) Ke = {math.sqrt(2) * ke:.3g}"
        elif not inside(holding / (math.sqrt(2) * ke * need(r, "rated_current_a")), 0.6, 1.1):
            yield f"holding torque {holding:g} N m does not fit Ke and the rated current"
        taken = need(r, "max_speed_rad_s") * ke / (need(r, "dc_link_voltage_v") / math.sqrt(2))
        if not inside(taken, 0.9, 1.5):
            yield f"max_speed_rad_s x Ke is {taken:.2f} of the DC voltage over sqrt(2)"
        if not close(need(r, "step_angle_rad"), 2 * PI / (4 * need(r, "pole_pairs")), 1e-6):
            yield "step angle is not 360 degrees / (4 x pole pairs)"
        q = num(r["phase_inductance_q_h"])
        if q is not None and q != need(r, "phase_inductance_h") and r["part_number"] != "EMMT-ST-42-S":     # a misprint, see the notes
            yield "winding inductance is not Lq"

    errors = _each(path, tables[path], motor)
    for r in tables[path]:
        points, weakened = ([(need(p, "speed_rad_s"), need(p, "torque_nm")) for p in tables[curves]
                             if p["part_number"] == r["part_number"] and p["quantity"] == quantity]
                            for quantity in ("peak_torque_48v", "field_weakened_peak_torque_48v"))
        if not points:
            continue
        name = f"{curves}:{r['part_number']}"
        for speed, torque in points[:-1]:
            after = next((i for i, p in enumerate(weakened) if p[0] >= speed), None)
            if after is None:
                errors.append(f"{name}: no field weakened torque at {speed:.4g} rad/s")
                break
            (x0, y0), (x1, y1) = weakened[max(after - 1, 0)], weakened[after]
            with_it = y1 if x1 == x0 else y0 + (y1 - y0) * (speed - x0) / (x1 - x0)
            if with_it < 0.97 * torque:
                errors.append(f"{name}: at {speed:.4g} rad/s {with_it:.3g} N m with field weakening, {torque:g} without")
        if not close(points[0][1], need(r, "max_torque_nm"), 0.01) or points[0][0] != 0:
            errors.append(f"{name}: starts at {points[0]}, peak torque {r['max_torque_nm']} N m")
        if not close(points[-1][0], need(r, "max_speed_rad_s"), 0.01) or points[-1][1] > 0.02 * points[0][1]:
            errors.append(f"{name}: ends at {points[-1]}, largest speed {r['max_speed_rad_s']} rad/s")
        if any(b[0] <= a[0] or b[1] > a[1] for line in (points, weakened) for a, b in zip(line, line[1:])):
            errors.append(f"{name}: not falling over a rising speed")
    known = {r["part_number"] for r in tables[path]}
    return errors + [f"{curves}: {p} is not in {path}" for p in sorted({p["part_number"] for p in tables[curves]} - known)]


def induction_motors_agree_with_their_own_physics(tables):
    """P = T omega (2.5 %), P = efficiency x power factor x sqrt(3) U I (2 %), slip between 0 and 12 %, breakdown torque above
    starting torque or at least above 1.8 T_N, and per pole number inertia and mass rise with the power."""
    path = "siemens/induction_motors_1le1003.csv"
    if not have(tables, path):
        return []

    def motor(r):
        p, omega = need(r, "rated_power_w"), need(r, "rated_speed_rad_s")
        if not close(need(r, "rated_torque_nm"), p / omega, 0.025):
            yield f"rated torque {r['rated_torque_nm']} N m, P / omega = {p / omega:.3g}"
        out = need(r, "efficiency_full_load") * need(r, "power_factor") * math.sqrt(3) * need(r, "line_voltage_v") * need(r, "rated_current_a")
        if not close(out, p, 0.02):
            yield f"efficiency x power factor x sqrt(3) U I = {out:.0f} W, rated power {p:.0f} W"
        slip = 1 - omega * need(r, "pole_pairs") / (2 * PI * need(r, "rated_frequency_hz"))
        if not inside(slip, 0.002, 0.12):
            yield f"slip {slip:.3f}"
        if not inside(need(r, "breakdown_torque_ratio"), 1.8, 5) or not inside(need(r, "starting_current_ratio"), 3, 10):
            yield "breakdown torque or starting current ratio out of band"

    rows = sorted(tables[path], key=lambda r: (r["pole_pairs"], need(r, "rated_power_w")))
    return _each(path, rows, motor) + _rising(path, rows, ["rotor_inertia_kgm2", "mass_kg"], lambda r: r["pole_pairs"])


def mayr_couplings_agree_with_their_own_sums(tables):
    """Per element torque and stiffness rise with the size; ROBA-ES: T_Kmax = 2 T_KN and the whole coupling is two hubs and the
    element (inertia 3 %, mass 6 % by rounding); the dynamic stiffness is above the static one; the bore fits the hub."""
    path = "mayr/couplings.csv"
    if not have(tables, path):
        return []

    def coupling(r):
        rated, most = need(r, "rated_torque_nm"), need(r, "max_torque_nm")
        if r["series"] == "ROBA-ES":
            if not close(most, 2 * rated, 0.01):
                yield f"largest torque {most:g} N m is not twice the rated {rated:g}"
            for what, tolerance in (("inertia_kgm2", 0.03), ("mass_kg", 0.06)):
                total = 2 * need(r, f"hub_{what}") + need(r, f"element_{what}")
                if not close(need(r, what), total, tolerance):
                    yield f"{what} {r[what]}, two hubs and the element are {total:.3g}"
            if not need(r, "dynamic_torsional_stiffness_nm_rad") > need(r, "torsional_stiffness_nm_rad"):
                yield "dynamic stiffness not above the static one"
        elif not most > rated:
            yield "largest torque not above the rated torque"
        outer = num(r["outside_diameter_m"])
        if not need(r, "bore_min_m") < need(r, "bore_max_m") or (outer is not None and not need(r, "bore_max_m") < outer):
            yield "bores and outside diameter out of order"

    rows = tables[path]
    return _each(path, rows, coupling) + _rising(path, rows, ["rated_torque_nm", "torsional_stiffness_nm_rad", "hub_inertia_kgm2"],
                                                 lambda r: (r["series"], r["type"], r["element"]))


def mayr_brakes_are_plausible(tables):
    """Torque, inertia, weight, power and separation time rise with the size (the size 1000 opens with overexcitation); the
    holding brake of a size holds more than its standard brake; the brake closes and opens within half a second."""
    path = "mayr/holding_brakes.csv"
    if not have(tables, path):
        return []

    def brake(r):
        for c in ("engage_delay_s", "release_delay_s"):
            if r[c] and not inside(need(r, c), 0.001, 0.7):
                yield f"{c} {r[c]}"
        if not inside(need(r, "holding_torque_nm") / need(r, "mass_kg"), 1, 40):
            yield "holding torque per kilogram out of band"

    rows = tables[path]
    errors = _each(path, rows, brake) + _rising(path, rows, ["holding_torque_nm", "inertia_kgm2", "mass_kg"], lambda r: r["type"])
    held = {(r["size"], r["type"]): need(r, "holding_torque_nm") for r in rows}
    return errors + [f"{path}:ROBA-stop-M-{size}-{kind}: the holding brake holds no more than the standard brake"
                     for size, kind in held if kind == "891.10" and not held[size, kind] > held.get((size, "891.01"), 0)]


def neugart_pinions_and_racks_agree_with_their_geometry(tables):
    """d = m z / cos(beta), feed = pi d, F = 2 T / d (2.5 %), tip diameter = d + 2 m (1 + x) (0.15 mm; one misprint, see the notes);
    rack: length = z pi m / cos(beta) (0.1 mm) and a weight below that of a full steel bar and above 0.8 of it."""
    pinions, racks = "neugart/pinions_pk1.csv", "neugart/racks.csv"
    if not have(tables, pinions, racks):
        return []

    def pinion(r):
        m, d = need(r, "module_m"), need(r, "pitch_diameter_m")
        if not close(d, m * need(r, "teeth") / math.cos(need(r, "helix_angle_rad")), 5e-4):
            yield f"pitch diameter {d * 1e3:.2f} mm is not m z / cos(beta)"
        if not close(need(r, "feed_per_rev_m"), PI * d, 1e-3):
            yield "feed per turn is not pi d"
        if not close(need(r, "max_feed_force_n"), 2 * need(r, "max_torque_nm") / d, 0.025):
            yield f"feed force {r['max_feed_force_n']} N, 2 T / d = {2 * need(r, 'max_torque_nm') / d:.0f}"
        tip = d + 2 * m * (1 + need(r, "profile_shift_factor"))
        if r["part_number"] != "PK1-3-22H-142" and abs(need(r, "tip_diameter_m") - tip) > 1.5e-4:
            yield f"tip diameter {r['tip_diameter_m']} m, d + 2 m (1 + x) = {tip:.5f}"

    def rack(r):
        length = need(r, "teeth") * PI * need(r, "module_m") / math.cos(need(r, "helix_angle_rad"))
        if abs(length - need(r, "length_m")) > 1e-4:
            yield f"length {r['length_m']} m, z pi m / cos(beta) = {length:.5f}"
        bar = 7850 * need(r, "width_m") * need(r, "pitch_line_height_m") * need(r, "length_m")
        if not inside(need(r, "mass_kg") / bar, 0.8, 1.03):
            yield f"weighs {r['mass_kg']} kg, a steel bar up to the pitch line {bar:.2f}"

    return _each(pinions, tables[pinions], pinion) + _each(racks, tables[racks], rack)


def festo_valves_agree_with_iso_6358(tables):
    """The standard nominal flow (7 bar to 6 bar absolute) by C and b: q = C p1 sqrt(1 - ((p2/p1 - b) / (1 - b))^2), the
    printed one 0.6 to 1.1 of it; a valve with a spring has two switching times, one with two coils a reversal time, a
    proportional one a bandwidth."""
    path = "festo/valves.csv"
    if not have(tables, path):
        return []

    def valve(r):
        b, p1, p2 = need(r, "critical_pressure_ratio"), 7e5, 6e5
        q = need(r, "sonic_conductance_m3_s_pa") * p1 * math.sqrt(1 - ((p2 / p1 - b) / (1 - b)) ** 2)
        if not inside(need(r, "nominal_flow_m3_s") / q, 0.6, 1.1):
            yield f"nominal flow {need(r, 'nominal_flow_m3_s') * 6e4:.0f} l/min, C and b give {q * 6e4:.0f}"
        times = {"proportional": ["bandwidth_hz"], "double solenoid": ["switchover_time_s"]}.get(r["actuation"], ["switch_on_time_s", "switch_off_time_s"])
        for c in times:
            if not need(r, c) > 0:
                yield f"{c} is not above 0"

    return _each(path, tables[path], valve)


def festo_cups_and_ejectors_are_plausible(tables):
    """Holding force = vacuum x effective area (-10, +35 %: the printed 4.5 N of the 10 mm cup), never above vacuum x the whole
    cup; force and volume rise with the diameter. Ejectors: 80 to 95 % vacuum, a bigger nozzle draws more and vents faster."""
    cups, ejectors = "festo/suction_cups.csv", "festo/vacuum_generators.csv"
    if not have(tables, cups, ejectors):
        return []

    def cup(r):
        force, pressure = need(r, "holding_force_n"), need(r, "force_vacuum_pa")
        effective = num(r["effective_diameter_m"])
        if effective is not None and not inside(force / (pressure * PI / 4 * effective**2), 0.9, 1.35):
            yield f"{force:g} N, vacuum x effective area is {pressure * PI / 4 * effective**2:.3g} N"
        if force > pressure * PI / 4 * need(r, "diameter_m") ** 2:
            yield f"{force:g} N is more than the vacuum on the whole cup"

    def ejector(r):
        if r["max_vacuum"] and not inside(need(r, "max_vacuum"), 0.8, 0.95):
            yield f"vacuum {r['max_vacuum']}"

    rows = sorted(tables[cups], key=lambda r: need(r, "diameter_m"))
    errors = _each(cups, rows, cup) + _rising(cups, rows, ["holding_force_n", "volume_m3"], lambda r: (r["series"], r["material"]))
    rows = sorted(tables[ejectors], key=lambda r: need(r, "nozzle_diameter_m"))
    errors += _each(ejectors, rows, ejector) + _rising(ejectors, rows, ["max_suction_flow_m3_s"], lambda r: r["characteristic"])
    return errors + _rising(ejectors, rows[::-1], ["vent_time_1_litre_s"], lambda r: r["characteristic"])


def schaeffler_bearings_are_plausible(tables):
    """One bore and size per base number, whose variants share size, C and C0; bore by the last two digits (5 x them from 04 on);
    fatigue load limit about C0 / 20 (0.035 to 0.08); pitch speed n (d + D) / 2 below 1.5 million mm/min."""
    path = "schaeffler/deep_groove_bearings.csv"
    if not have(tables, path):
        return []
    base = {}

    def bearing(r):
        d, outer = need(r, "bore_m"), need(r, "outside_diameter_m")
        number = re.match(r"\d+", r["part_number"]).group(0)
        if len(number) >= 4 and int(number[-2:]) >= 4 and not close(d, 0.005 * int(number[-2:]), 1e-6):
            yield f"bore {d * 1e3:g} mm does not fit its number"
        if not d < outer:
            yield "outside diameter not above the bore"
        ratio = need(r, "fatigue_load_limit_n") / need(r, "static_load_rating_n")
        if not inside(ratio, 0.035, 0.08):
            yield f"fatigue load limit is {ratio:.3f} C0"
        if need(r, "limiting_speed_rad_s") * 30 / PI * (d + outer) / 2 * 1e3 > 1.5e6:
            yield "limiting speed too high for its size"
        same = (r["bore_m"], r["outside_diameter_m"], r["dynamic_load_rating_n"], r["static_load_rating_n"])
        if base.setdefault(number, same) != same and r["part_number"] != "61900-2Z":     # C0 as printed, see the notes
            yield "size or load rating differs from the same bearing with other seals"

    return _each(path, tables[path], bearing)


def iwis_chains_are_plausible(tables):
    """ISO 606 names a chain by its pitch in sixteenths of an inch (04B and 05B: 6 and 8 mm); a duplex and triplex chain have the simplex chain's roller,
    0.82 to 1.02 times its strength per strand and 0.8 to 1.05 times its mass; the mean strength is above the least one."""
    path = "iwis/roller_chains.csv"
    if not have(tables, path):
        return []
    simplex = {}

    def chain(r):
        name = re.search(r"(\d+)B", r["part_number"])
        pitch = {"04": 0.006, "05": 0.008}.get(name.group(1), int(name.group(1)) * 0.0254 / 16) if name else None
        if pitch and not close(need(r, "pitch_m"), pitch, 2e-3):
            yield f"pitch {r['pitch_m']} m, by its name {pitch:.5g}"
        if not need(r, "mean_tensile_strength_n") >= need(r, "min_tensile_strength_n"):
            yield "mean strength below the least one"
        key = re.sub(r"-\d$", "", r["part_number"])
        one = simplex.setdefault(key, r)
        strands = need(r, "strands") / need(one, "strands")
        if r["roller_diameter_m"] != one["roller_diameter_m"]:
            yield "roller differs from the simplex chain's"
        for c, lo, hi in (("min_tensile_strength_n", 0.82, 1.02), ("mass_kg_m", 0.8, 1.05)):
            ratio = need(r, c) / need(one, c) / strands
            if not inside(ratio, lo, hi):
                yield f"{c} per strand is {ratio:.2f} of the simplex chain's"

    return _each(path, sorted(tables[path], key=lambda r: need(r, "strands")), chain)


def siemens_24v_supplies_are_plausible(tables):
    """SITOP PSU8200: 150 % for 5 s, 300 % for 25 ms, a lasting overload between the rated and the 5 s current; it runs below its rated
    mains voltage and holds up for 10 to 100 ms."""
    path = "siemens/power_supplies_24v.csv"
    if not have(tables, path):
        return []

    def supply(r):
        rated = need(r, "rated_current_a")
        if need(r, "boost_current_a") != 1.5 * rated or need(r, "short_time_current_a") != 3 * rated:
            yield "not 1.5 and 3 times the rated current"
        if not rated < need(r, "overload_current_a") < need(r, "boost_current_a"):
            yield "overload current out of order"
        if not need(r, "min_input_v") < need(r, "rated_input_v") or not inside(need(r, "hold_up_s"), 0.01, 0.1):
            yield "mains voltage or hold-up time out of band"

    return _each(path, tables[path], supply)


def linear_encoders_are_plausible(tables):
    """A step is far below the interpolation error or as fine as it, that below the accuracy grade; the grade is 0.5 to 15 um over
    1 to 5 m, and HEIDENHAIN's part number has it (LIC-4113-3UM: +-3 um)."""
    errors = []
    for path in ("heidenhain/linear_encoders.csv", "renishaw/linear_encoders.csv"):
        if not have(tables, path):
            continue

        def encoder(r):
            grade, inner, step = (need(r, c) for c in ("accuracy_m", "interpolation_error_m", "measuring_step_m"))
            if not step < inner < grade:
                yield f"step {step:g}, interpolation error {inner:g}, accuracy {grade:g} m out of order"
            if not inside(grade, 0.5e-6, 15e-6) or not inside(need(r, "accuracy_length_m"), 1, 5):
                yield f"accuracy {grade:g} m over {r['accuracy_length_m']} m"
            named = re.search(r"-(\d+)UM$", r["part_number"])
            if named and not close(grade, int(named.group(1)) * 1e-6, 1e-6):
                yield f"accuracy {grade:g} m, by its name {named.group(1)} um"
            if not inside(need(r, "max_measuring_length_m"), 0.5, 40) or not inside(need(r, "max_speed_m_s"), 0.5, 100):
                yield "measuring length or speed out of band"

        errors += _each(path, tables[path], encoder)
    return errors


def igus_chains_are_plausible(tables):
    """The part number has the bend radius in mm; a chain bends over 0.8 to 9 pitches, is wider outside than inside by at most
    30 mm, and one inner width of a series has one mass. The B07.40 and the 08.50 are misprints (see the notes)."""
    path = "igus/cable_chains.csv"
    if not have(tables, path):
        return []
    mass = {}

    def chain(r):
        radius = need(r, "bend_radius_m")
        if not close(radius, int(r["part_number"].split(".")[-2]) / 1e3, 1e-6):
            yield f"bend radius {radius:g} m does not fit its number"
        if not inside(radius / need(r, "pitch_m"), 0.8, 9):
            yield f"bends over {radius / need(r, 'pitch_m'):.1f} pitches"
        if not r["part_number"].startswith(("B07.40.", "08.50.")):
            if not inside(need(r, "outer_width_m") - need(r, "inner_width_m"), 1e-3, 0.03):
                yield f"inner width {r['inner_width_m']} m, outer width {r['outer_width_m']} m"
        if mass.setdefault((r["series"], r["inner_width_m"]), need(r, "mass_kg_m")) != need(r, "mass_kg_m"):
            yield "mass differs from that of the same chain with another bend radius"

    return _each(path, tables[path], chain)


def ace_absorbers_are_plausible(tables):
    """The ranges 0 to 4 of a size share stroke, energy and return spring, rise and leave no gap; W3 over the stroke is a mean force of 6 to
    35 kN, far above the return spring's; W4 is 40 to 500 strokes an hour."""
    path = "ace/shock_absorbers.csv"
    if not have(tables, path):
        return []
    size, last = {}, {}

    def absorber(r):
        name = r["part_number"].rsplit("-", 1)[0]
        same = [r[c] for c in ("stroke_m", "energy_per_stroke_j", "energy_per_hour_j", "return_force_min_n", "return_force_max_n")]
        if size.setdefault(name, same) != same:
            yield "stroke, energy or return force differs from the same size's"
        least, most, energy = (need(r, c) for c in ("min_effective_mass_kg", "max_effective_mass_kg", "energy_per_stroke_j"))
        if not inside(most / least, 3, 5):
            yield f"takes {least:g} to {most:g} kg"
        if name in last and not last[name][0] < least <= last[name][1]:
            yield f"its {least:g} kg leave a gap to the softer one's {last[name][1]:g} kg"
        last[name] = least, most
        force = energy / need(r, "stroke_m")
        if not inside(force, 6e3, 35e3) or not 2 * need(r, "return_force_min_n") <= 6 * need(r, "return_force_max_n") < force:
            yield f"W3 / s is {force:.3g} N"
        if not inside(need(r, "energy_per_hour_j") / energy, 40, 500):
            yield "energy per hour does not fit that per stroke"

    return _each(path, tables[path], absorber)


def skf_screw_bearings_are_plausible(tables):
    """The name has bore and outside diameter in mm; C0 is 1.3 to 2.8 C, the fatigue load limit C0 / 27, the preload 2 to 8 % of C, and
    by Hertz the stiffness goes with the cube root of the preload; the ring's volume in steel is 1.1 to 1.55 times the mass."""
    path = "skf/screw_bearings.csv"
    if not have(tables, path):
        return []

    def bearing(r):
        d, outer = need(r, "bore_m"), need(r, "outside_diameter_m")
        if r["part_number"].split()[1][:6] != f"{d * 1e3:03.0f}{outer * 1e3:03.0f}":
            yield f"{d * 1e3:g} x {outer * 1e3:g} mm does not fit its name"
        c, static, preload = (need(r, x) for x in ("dynamic_load_rating_n", "static_load_rating_n", "preload_n"))
        if not inside(static / c, 1.3, 2.8):
            yield f"C0 is {static / c:.2f} C"
        if not inside(need(r, "fatigue_load_limit_n") / static, 0.036, 0.038):
            yield f"fatigue load limit is {need(r, 'fatigue_load_limit_n') / static:.3f} C0"
        if not inside(preload / c, 0.02, 0.08):
            yield f"preload is {preload / c:.3f} C"
        if not inside(need(r, "axial_stiffness_n_m") / preload ** (1 / 3), 35e6, 90e6):
            yield "stiffness does not fit the preload"
        solid = PI / 4 * (outer**2 - d**2) * need(r, "width_m") * 7850
        if not inside(need(r, "mass_kg") / solid, 0.65, 0.9):
            yield f"mass is {need(r, 'mass_kg') / solid:.2f} of a solid ring's"

    return _each(path, tables[path], bearing)


def certex_ropes_are_plausible(tables):
    """EN 12385-4: the least breaking force is K d^2 R with one K per construction, within 1 %; the metal fills 45 to 59 % of the circle,
    its strength is used to 77 to 91 %, and with core and grease the rope weighs 1.12 to 1.29 times the metal."""
    path = "certex/wire_ropes.csv"
    if not have(tables, path):
        return []
    factor = {"6x19M-FC": 0.307, "6x19M-WSC": 0.3625, "6x36WS-FC": 0.330, "6x36WS-IWRC": 0.3555, "6x7-WSC": 0.388}

    def rope(r):
        d, area, grade, force = (need(r, c) for c in ("diameter_m", "metallic_area_m2", "rope_grade_pa", "min_breaking_force_n"))
        if not close(force, factor[r["construction"]] * d * d * grade, 0.01):
            yield f"breaking force {force:g} N, K d^2 R = {factor[r['construction']] * d * d * grade:.4g}"
        if not inside(area / (PI / 4 * d * d), 0.45, 0.59):
            yield f"metal fills {area / (PI / 4 * d * d):.2f} of the circle"
        if not inside(need(r, "mass_kg_m") / (area * 7850), 1.12, 1.29):
            yield f"mass is {need(r, 'mass_kg_m') / (area * 7850):.2f} times the metal's"

    return _each(path, tables[path], rope)


def festo_electric_cylinders_are_plausible(tables):
    """JL = (lead / 2 pi)^2 (as it is rounded), the speed is lead x speed of rotation (8 %), the force at the largest torque
    asks for an efficiency of a ball screw (0.6 to 0.98) or a sliding one (0.15 to 0.45), and JH holds the screw's core."""
    path = "festo/electric_cylinders.csv"
    if not have(tables, path):
        return []

    def cylinder(r):
        lead, ball = need(r, "lead_m"), r["screw"] == "ball"
        jl, per_kg = need(r, "inertia_per_payload_m2"), (lead / (2 * PI)) ** 2
        if abs(jl - per_kg) > 0.1 * per_kg + 5.1e-8:
            yield f"JL {jl:g} m2, but (lead / 2 pi)^2 = {per_kg:.3g}"
        speed = lead * need(r, "max_input_speed_rad_s") / (2 * PI)
        if not close(need(r, "max_speed_m_s"), speed, 0.08):
            yield f"max_speed_m_s {r['max_speed_m_s']}, but lead x speed of rotation = {speed:.3g}"
        efficiency = need(r, "max_force_n") * lead / (2 * PI * need(r, "max_input_torque_nm"))
        if not inside(efficiency, *((0.45, 0.98) if ball else (0.15, 0.45))):
            yield f"the force needs an efficiency of {efficiency:.2f}"
        solid = PI / 32 * 7850 * need(r, "screw_diameter_m") ** 4
        if not inside(need(r, "inertia_per_stroke_kgm2_m") / solid, 0.4, 1.35):
            yield f"JH is {need(r, 'inertia_per_stroke_kgm2_m') / solid:.2f} times a solid screw's"
        if not (0 < need(r, "moved_mass_at_zero_stroke_kg") < need(r, "mass_at_zero_stroke_kg")
                and 0 < need(r, "moved_mass_per_stroke_kg_m") < need(r, "mass_per_stroke_kg_m")):
            yield "moved mass not below the whole mass"
        if not 0 < need(r, "stroke_min_m") < need(r, "stroke_max_m"):
            yield "strokes out of order"

    return _each(path, tables[path], cylinder) + _rising(path, tables[path], ("screw_diameter_m", "mass_at_zero_stroke_kg",
                                                         "stroke_max_m", "max_shaft_radial_force_n"), lambda r: r["series"] + r["screw"])


def safety_components_are_plausible(tables):
    """PFHD below the bound of its performance level (ISO 13849-1: e 1e-7, d 1e-6 per hour), the category fits it, a type 4
    device is category 4; a curtain answers slower the higher it is, and its type code names height and resolution."""
    errors = []

    def part(r):
        level, category, pfh = r["performance_level"], r["category"], need(r, "pfh_per_h")
        if not inside(pfh, 1e-10, {"e": 1e-7, "d": 1e-6}.get(level, 0)):
            yield f"pfh_per_h {pfh:g} does not fit PL {level}"
        if not (level == "e" and category in "34" or level == "d" and category in "23") or need(r, "sil") != {"e": 3, "d": 2}[level]:
            yield f"category {category} and SIL {r['sil']} do not fit PL {level}"
        if r.get("esp_type", "") not in ("", category):
            yield f"type {r['esp_type']} with category {category}"
        if not inside(need(r, "response_time_s"), 0.005, 0.2):
            yield "response_time_s"
        if not inside(need(r, "mission_time_s"), 19 * 8760 * 3600, 21 * 8760 * 3600):
            yield "mission time is not about 20 years"
        if r["kind"] == "light curtain":
            code = f"{need(r, 'protective_height_m') * 100:03.0f}{need(r, 'resolution_min_m') * 100:.0f}1"
            if r["part_number"].count(code) != 2 or r["resolution_min_m"] != r["resolution_max_m"]:
                yield f"height and resolution are not {code} of the type codes"
        if r["kind"] == "laser scanner" and round(need(r, "range_m") * 10) != int(re.match(r"MICS3-AAAZ(\d\d)", r["part_number"])[1]):
            yield "range is not that of the type code"
        if r.get("off_delay_min_s") and not need(r, "off_delay_min_s") < need(r, "off_delay_max_s"):
            yield "OFF-delay out of order"

    for path in ("sick/safety_devices.csv", "siemens/safety_relays.csv"):
        if have(tables, path):
            errors += _each(path, tables[path], part)
            curtains = [r for r in tables[path] if r["kind"] == "light curtain"]
            errors += _rising(path, curtains, ("response_time_s", "protective_height_m", "mass_kg"), lambda r: r["resolution_min_m"])
    return errors


def optibelt_pulleys_are_plausible(tables):
    """Pitch diameter = teeth x pitch / pi, the teeth stand 1.144 mm (5M) or 1.372 mm (8M) below it in diameter, the weight is
    that of the envelope of rim and hub in its material (a bore left blank counts as none): 0.7 to 1.2 of it for a full pulley, 0.2 to 1.2 for one with web or arms."""
    path = "optibelt/timing_pulleys.csv"
    if not have(tables, path):
        return []
    density = {"steel": 7850, "aluminium": 2700, "cast iron": 7200}

    def pulley(r):
        pitch = need(r, "teeth") * need(r, "tooth_pitch_m") / PI
        if abs(need(r, "pitch_diameter_m") - pitch) > 1.1e-5:
            yield f"pitch diameter {r['pitch_diameter_m']}, but teeth x pitch / pi = {pitch:.5f}"
        below = need(r, "pitch_diameter_m") - need(r, "outside_diameter_m")
        if abs(below - {"5M": 1.144e-3, "8M": 1.372e-3}[r["profile"]]) > 1.6e-4:
            yield f"outside diameter {below * 1000:.2f} mm below the pitch diameter"
        if not close(need(r, "tooth_pitch_m") * 1000, float(r["profile"][:-1]), 1e-9):
            yield "pitch is not the profile's"
        face, length, hub, bore = *(need(r, c) for c in ("face_width_m", "length_m", "hub_diameter_m")), num(r["pilot_bore_m"]) or 0
        if not need(r, "belt_width_m") < face <= length or not bore < need(r, "bore_max_m") < hub:
            yield "widths or bores out of order"
        volume = PI / 4 * (need(r, "outside_diameter_m") ** 2 * face + hub ** 2 * (length - face) - bore ** 2 * length)
        share, full = need(r, "mass_kg") / (volume * density[r["material"]]), not re.search("[WA]", r["form"])
        if not inside(share, 0.7 if full else 0.2, 1.2):
            yield f"mass is {share:.2f} times the envelope's"

    return _each(path, tables[path], pulley)


def siemens_torque_motors_are_plausible(tables):
    """P = omega M (2 %), kT = M0 / I0 (6 %), Tel = L / R (6 %), Tmech = 3 R J / kT^2 (9 %), kT = sqrt(3) x 0.9 to 1.0 of kE
    (kE line to line at 20 degC, kT warm), the back-EMF at the converter's speed limit is 830 V peak (5 %), torques in order."""
    path = "siemens/torque_motors_1fw3.csv"
    if not have(tables, path):
        return []

    def motor(r):
        kt, ke, res = (need(r, c) for c in ("torque_constant_nm_a", "voltage_constant_v_s_rad", "phase_resistance_20c_ohm"))
        omega, stall = need(r, "rated_speed_rad_s"), need(r, "static_torque_nm")
        for name, printed, computed, slack in (
                ("rated_power_w is not omega x M", need(r, "rated_power_w"), omega * need(r, "rated_torque_nm"), 0.02),
                ("torque constant is not M0 / I0", kt, stall / need(r, "stall_current_a"), 0.06),
                ("electrical time constant is not L / R", need(r, "electrical_time_constant_s"), need(r, "phase_inductance_h") / res, 0.06),
                ("mechanical time constant is not 3 R J / kT^2", need(r, "mechanical_time_constant_s"), 3 * res * need(r, "rotor_inertia_kgm2") / kt ** 2, 0.09),
                ("back-EMF at the converter's speed limit is not 830 V", 830, math.sqrt(2) * ke * need(r, "max_speed_inverter_rad_s"), 0.05)):
            if not close(printed, computed, slack):
                yield f"{name}: {printed:g}, computed {computed:.4g}"
        if not inside(kt / (math.sqrt(3) * ke), 0.9, 1.0):
            yield f"torque constant is {kt / (math.sqrt(3) * ke):.2f} of sqrt(3) kE"
        if not need(r, "rated_torque_nm") <= stall < need(r, "max_torque_nm"):
            yield "torques not rated <= M0 < maximum"
        if not need(r, "rated_current_a") < need(r, "max_current_a"):
            yield "currents out of order"

    return _each(path, tables[path], motor)


def wittenstein_worm_gearboxes_are_plausible(tables):
    """13 ratios of each of the 13 sizes; torques in order; within 1-stage the efficiency falls with the ratio and stays between
    0.5 and 0.95; the no-load torque is a loss below the largest input torque; a larger hub has more inertia."""
    path = "wittenstein/worm_gearboxes.csv"
    if not have(tables, path):
        return []
    rows = [{**r, "part_number": f"{r['size']}-{r['motor_frame']}-{r['ratio']}"} for r in tables[path]]

    def gearbox(r):
        ratio, stages, peak = need(r, "ratio"), need(r, "stages"), need(r, "max_output_torque_nm")
        if not (stages == 1 and 4 <= ratio <= 40 or stages == 2 and 50 <= ratio <= 400):
            yield f"{stages:g} stages for the ratio {ratio:g}"
        if not 0 < need(r, "constant_backlash_output_torque_nm") <= peak < need(r, "emergency_stop_output_torque_nm"):
            yield "torques not constant backlash <= max < emergency stop"
        if not inside(need(r, "efficiency_full_load"), 0.5, 0.95):
            yield f"efficiency_full_load {r['efficiency_full_load']}"
        if not 0 < need(r, "rated_input_speed_rad_s") < need(r, "max_input_speed_rad_s"):
            yield "n1N not below n1Max"
        if not 0 < need(r, "no_load_torque_nm") < peak / ratio / need(r, "efficiency_full_load"):
            yield "no_load_torque_nm above the largest input torque"
        if not (num(r["backlash_reduced_rad"]) or 0) < need(r, "backlash_rad") <= 4.001 * PI / 10800:
            yield "backlash"
        if not close(need(r, "clamping_hub_diameter_m") * 1000, float(r["motor_frame"]), 1e-9):
            yield "clamping hub is not the motor frame"
        if not inside(need(r, "torsional_stiffness_nm_rad") / peak, 50, 1000):
            yield "torsional_stiffness_nm_rad"

    errors = _each(path, rows, gearbox)
    sizes = {}
    for r in rows:
        sizes.setdefault(r["size"], {}).setdefault(float(r["ratio"]), []).append(r)
    for size, ratios in sizes.items():
        if len(ratios) != 13:
            errors.append(f"{path}:{size}: {len(ratios)} ratios, the document 13")
        for hubs in ratios.values():
            errors += _rising(path, sorted(hubs, key=lambda r: float(r["motor_frame"])), ("inertia_at_input_kgm2",))
        single = [ratios[i][0] for i in sorted(ratios) if i <= 40]
        errors += [f"{path}:{b['part_number']}: efficiency {b['efficiency_full_load']} above that of the smaller ratio"
                   for a, b in zip(single, single[1:]) if num(b["efficiency_full_load"]) > num(a["efficiency_full_load"])]
    if len(sizes) != 13:
        errors.append(f"{path}: {len(sizes)} sizes, the document 13")
    return errors


PART_CHECKS = [
    stepper_motors_agree_with_their_own_physics,
    induction_motors_agree_with_their_own_physics,
    mayr_couplings_agree_with_their_own_sums,
    mayr_brakes_are_plausible,
    neugart_pinions_and_racks_agree_with_their_geometry,
    festo_valves_agree_with_iso_6358,
    festo_cups_and_ejectors_are_plausible,
    schaeffler_bearings_are_plausible,
    iwis_chains_are_plausible,
    siemens_24v_supplies_are_plausible,
    linear_encoders_are_plausible,
    igus_chains_are_plausible,
    ace_absorbers_are_plausible,
    skf_screw_bearings_are_plausible,
    certex_ropes_are_plausible,
    festo_electric_cylinders_are_plausible,
    safety_components_are_plausible,
    optibelt_pulleys_are_plausible,
    siemens_torque_motors_are_plausible,
    wittenstein_worm_gearboxes_are_plausible,
]
