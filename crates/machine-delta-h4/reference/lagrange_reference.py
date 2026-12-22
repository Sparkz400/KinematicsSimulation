"""Independent reference for the four-arm delta's rigid, loss-free dynamics, written by another route than the crate's.

The crate takes the arm angles as its coordinates and puts every body on them through the Jacobian of (x, y, z, h), the
two plate parts at p -+ h d by its formula. Here nothing of that is used. The coordinates are the four arm angles, the
place of EACH plate part, the place of the carriage and the tool's turn, 14 in all, and what joins them are constraints:

    |P_k - E_k|^2 = L_b^2                4   the forearms, on the part their arm carries
    A + B - 2 C = 0                      3   the pinion keeps the carriage midway between the racks
    (B - A) . z = 0, (B - A) . s = 0     2   the parts guide each other: they part along the slide only (s across it)
    c r_p / i_p - (B - A) . d / 2 = 0    1   the pinion rolls on the racks, the gear stage turns the tool

SymPy differentiates the Lagrangian, the constraints enter with Lagrange multipliers (10), and the arms' equations are
left with the motor torques.

Writes inverse_dynamics.csv next to this file: the motor torques at 60 random poses, turns, speeds and accelerations in
the working range (seed 2026), with lumped forearms and with the forearms as rods
(`h4_inverse_dynamics_matches_the_lagrangian`).

Run from the repository root with the pinned packages of crates/machine-delta-h4/reference/requirements.txt:

    python crates/machine-delta-h4/reference/lagrange_reference.py
"""

import math
import tomllib
from pathlib import Path

import numpy as np
import sympy as sp
from scipy.optimize import brentq

HERE = Path(__file__).parent
cfg = tomllib.loads((HERE.parent / "default.toml").read_text(encoding="utf-8"))

G = 9.80665
geo, mass, plate, joint, ws = cfg["geometry"], cfg["mass"], cfg["plate"], cfg["joint"], cfg["workspace"]
R, r, La, Lb = geo["base_radius_m"], geo["plate_radius_m"], geo["upper_arm_m"], geo["forearm_m"]
ratio = cfg["gearbox"]["ratio"]
j_rotor = cfg["motor"]["rotor_inertia_kgm2"] + cfg["gearbox"]["inertia_at_input_kgm2"]
m_fb = mass["forearm_pair_kg"]
m_mid = mass["carriage_kg"] + mass["payload_kg"]
j_tool = cfg["tool"]["inertia_kgm2"] + cfg["tool"]["payload_inertia_kgm2"]
roll = plate["pinion_radius_m"] / plate["gear_ratio"]  # half slide per radian of the tool
PHI = [k * math.pi / 2 for k in range(4)]
STOPS = (math.radians(joint["min_angle_deg"]), math.radians(joint["max_angle_deg"]))
HALF = 1 / math.sqrt(2)
SLIDE, ACROSS = np.array([HALF, -HALF, 0.0]), np.array([HALF, HALF, 0.0])

names = "th1:5", "A0:3", "B0:3", "C0:3", "c"
q = sp.Matrix([s for n in names for s in np.atleast_1d(sp.symbols(n))])
qd = sp.Matrix([sp.Symbol(f"{s}_d") for s in q])
th, A, B, C, turn = q[:4], sp.Matrix(q[4:7]), sp.Matrix(q[7:10]), sp.Matrix(q[10:13]), q[13]


def rate(expr):
    """Time derivative of an expression in q along q'."""
    return expr.jacobian(q) * qd


# Arm k stands at the azimuth phi_k (theta down from horizontal) and turns about Rz(phi_k) (0, 1, 0); arms 1 and 2 carry
# part A, arms 3 and 4 part B.
legs = []
for k in range(4):
    out = sp.Matrix([sp.cos(PHI[k]), sp.sin(PHI[k]), 0]).evalf(30)
    axis = sp.Matrix([-out[1], out[0], 0])
    elbow = (R + La * sp.cos(th[k])) * out - sp.Matrix([0, 0, La * sp.sin(th[k])])
    legs.append((elbow, (A if k < 2 else B) + r * out, axis))


def lagrangian(rods):
    """Kinetic energy T(q, q') and potential energy V(q)."""
    share = mass["forearm_elbow_share"]
    va, vb, vc = rate(A), rate(B), rate(C)
    T = mass["plate_part_kg"] * (va.dot(va) + vb.dot(vb)) / 2 + m_mid * vc.dot(vc) / 2 + j_tool * qd[13] ** 2 / 2
    V = G * (mass["plate_part_kg"] * (A[2] + B[2]) + m_mid * C[2])
    for k, (elbow, end, axis) in enumerate(legs):
        T += (mass["upper_arm_inertia_kgm2"] + j_rotor * ratio**2) * qd[k] ** 2 / 2
        V -= G * mass["upper_arm_kg"] * mass["upper_arm_cg_m"] * sp.sin(th[k])
        ve, vp = rate(elbow), rate(end)
        T += mass["elbow_kg"] * ve.dot(ve) / 2
        # The pair's weight acts at its middle whether its inertia is lumped or a rod's.
        V += G * (mass["elbow_kg"] * elbow[2] + m_fb * (elbow[2] + end[2]) / 2)
        if rods:
            T += m_fb / 6 * (ve.dot(ve) + ve.dot(vp) + vp.dot(vp))
            e = (end - elbow) / Lb
            n = axis.cross(e)
            n = n / sp.sqrt(n.dot(n))
            T += mass["forearm_rod_spin_inertia_kgm2"] * rate(n).dot(e.cross(n)) ** 2
        else:
            T += m_fb * (share * ve.dot(ve) + (1 - share) * vp.dot(vp)) / 2
    return T, V


def equations(rods):
    """Numeric M(q), h(q, q') + dV/dq, Phi_q(q) and the constraints' convective term."""
    T, V = (sp.Matrix([e]) for e in lagrangian(rods))
    t_qd = T.jacobian(qd).T
    m = t_qd.jacobian(qd)
    rest = t_qd.jacobian(q) * qd - T.jacobian(q).T + V.jacobian(q).T
    gap = B - A
    phi = sp.Matrix(
        [(end - elbow).dot(end - elbow) - Lb**2 for elbow, end, _ in legs]
        + list(A + B - 2 * C)
        + [gap[2], gap.dot(sp.Matrix(ACROSS)), turn * roll - gap.dot(sp.Matrix(SLIDE)) / 2]
    )
    phi_q = phi.jacobian(q)
    conv = (phi_q * qd).jacobian(q) * qd
    fs = [sp.lambdify((*q, *qd), e, "numpy", cse=True) for e in (m, rest, phi, phi_q, conv)]
    return [lambda qv, qdv, f=f: np.array(f(*qv, *qdv), dtype=float).squeeze() for f in fs]


def leg_angle(k, end):
    """Arm k's angle for its forearms' end: the root of the leg's constraint with the elbow further out."""
    c, s = math.cos(PHI[k]), math.sin(PHI[k])
    x, y, z = c * end[0] + s * end[1] + r - R, -s * end[0] + c * end[1], end[2]
    f = lambda t: (x - La * math.cos(t)) ** 2 + y**2 + (z + La * math.sin(t)) ** 2 - Lb**2
    grid = np.linspace(-math.pi, math.pi, 721)
    roots = [brentq(f, a, b, xtol=1e-16, rtol=1e-15) for a, b in zip(grid[:-1], grid[1:]) if f(a) * f(b) < 0]
    return max(roots, key=math.cos) if len(roots) == 2 else None


def bodies(tool, turn_value):
    """A, B, C and c for the tool's (x, y, z) and turn; also for speeds and accelerations, which are as linear."""
    h = turn_value * roll
    return np.concatenate([tool - h * SLIDE, tool + h * SLIDE, tool, [turn_value]])


def motor_torques(model, pos, vel, acc):
    m, rest, phi, phi_q, conv = model
    free, zero = bodies(pos[:3], pos[3]), np.zeros(14)
    theta = [leg_angle(k, free[0:3] if k < 2 else free[3:6]) for k in range(4)]
    if None in theta or not all(STOPS[0] < t < STOPS[1] for t in theta):
        return None
    qv = np.concatenate([theta, free])
    assert np.abs(phi(qv, zero)).max() < 1e-12, "the pose does not hold the constraints"
    jq = phi_q(qv, zero)
    # The four legs' rows give the arms' speeds and accelerations from the bodies'.
    a_th, a_free = np.diag(jq[:4, :4]), jq[:4, 4:]
    v_free, w_free = bodies(vel[:3], vel[3]), bodies(acc[:3], acc[3])
    qdv = np.concatenate([-a_free @ v_free / a_th, v_free])
    qdd = np.concatenate([-(a_free @ w_free + conv(qv, qdv)[:4]) / a_th, w_free])
    assert np.abs(jq @ qdd + conv(qv, qdv)).max() < 1e-9, "the accelerations do not hold the constraints"
    lhs = m(qv, qdv) @ qdd + rest(qv, qdv)
    lam = np.linalg.solve(jq[:, 4:].T, lhs[4:])
    return (lhs[:4] - jq[:, :4].T @ lam) / ratio


def in_range(pos):
    """The working range of [workspace]: a cylinder below the top, its bottom a sphere."""
    sag = ws["height_centre_m"] - ws["height_edge_m"]
    sphere = (ws["radius_m"] ** 2 + sag**2) / (2 * sag)
    centre = ws["top_z_m"] - ws["height_centre_m"] + sphere
    rho2 = pos[0] ** 2 + pos[1] ** 2
    return rho2 <= ws["radius_m"] ** 2 and pos[2] <= ws["top_z_m"] and rho2 + (pos[2] - centre) ** 2 <= sphere**2


def main():
    models = [equations(False), equations(True)]
    rng = np.random.default_rng(2026)
    ax = cfg["axis"]
    v_max = np.array([*(ax[a]["max_velocity_m_s"] for a in "xyz"), ax["c"]["max_velocity_rad_s"]])
    a_max = np.array([*(ax[a]["max_acceleration_m_s2"] for a in "xyz"), ax["c"]["max_acceleration_rad_s2"]])
    c_max = math.radians(ax["c"]["max_angle_deg"])
    low = [-ws["radius_m"], -ws["radius_m"], ws["top_z_m"] - ws["height_centre_m"], -c_max]
    high = [ws["radius_m"], ws["radius_m"], ws["top_z_m"], c_max]
    rows = []
    while len(rows) < 60:
        pos, vel, acc = rng.uniform(low, high), rng.uniform(-v_max, v_max), rng.uniform(-a_max, a_max)
        if not in_range(pos):
            continue
        torques = [motor_torques(m, pos, vel, acc) for m in models]
        if torques[0] is not None:
            rows.append((*pos, *vel, *acc, *torques[0], *torques[1]))
    with open(HERE / "inverse_dynamics.csv", "w", encoding="utf-8", newline="\n") as f:
        f.write("# Written by lagrange_reference.py from default.toml. Regenerate when the model or the config changes.\n")
        f.write("x,y,z,c,vx,vy,vz,vc,ax,ay,az,ac,lumped_1,lumped_2,lumped_3,lumped_4,rods_1,rods_2,rods_3,rods_4\n")
        f.writelines(",".join(repr(float(v)) for v in row) + "\n" for row in rows)
    print(f"{len(rows)} states, largest motor torque {max(abs(v) for row in rows for v in row[12:]):.3f} N m")


if __name__ == "__main__":
    main()
