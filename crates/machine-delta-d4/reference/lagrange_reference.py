"""Independent reference for the four-axis delta's rigid, loss-free dynamics, written by another route than the crate's.

The crate takes its arms from the three-arm delta, puts a share of the telescopic shaft's mass on the platform, and adds
the shaft's spin inertia to the tool's turn as if it turned with the tool. Here the coordinates are the three arm angles,
the platform's place and the turn of the gearbox's output, SymPy differentiates the Lagrangian, and the legs' constraints
|P_i - E_i|^2 = L_b^2 enter with multipliers. Two models of the shaft:

  documented  as the crate's doc has it: the platform's share of its mass at the platform, its spin with the tool
  shaft       as bodies: an outer tube on the upper cardan joint and an inner one on the lower, half the mass each, as
              long as the shaft can be short, uniform, on the line between the joints. The cross of the upper joint sets
              how they turn: its pin on the shaft, v, is at right angles to the driving yoke's pin u (horizontal, at the
              gearbox's angle) and to the shaft. No cardan formula is used. The lower joint's yoke is in phase, so its
              pin on the shaft is v too, and the tool's pin, horizontal and at right angles to v, is u again: the tool
              turns as the gearbox (asserted below).

Writes inverse_dynamics.csv next to this file: the motor torques at 60 random poses, turns, speeds and accelerations in
the working range (seed 2026): documented with lumped forearms and with rods, and with the shaft as bodies (rods)
(`d4_inverse_dynamics_matches_the_lagrangian`, `the_lumped_shaft_costs_little`).

Run from the repository root with the pinned packages of crates/machine-delta-d3/reference/requirements.txt:

    python crates/machine-delta-d4/reference/lagrange_reference.py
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
geo, mass, joint, shaft, tool, ws = (cfg[t] for t in ("geometry", "mass", "joint", "shaft", "tool", "workspace"))
R, r, La, Lb = geo["base_radius_m"], geo["platform_radius_m"], geo["upper_arm_m"], geo["forearm_m"]
ratio, ratio_4 = cfg["gearbox"]["ratio"], cfg["gearbox"]["4"]["ratio"]
j_rotor = cfg["motor"]["rotor_inertia_kgm2"] + cfg["gearbox"]["inertia_at_input_kgm2"]
j_rotor_4 = cfg["motor"]["4"]["rotor_inertia_kgm2"] + cfg["gearbox"]["4"]["inertia_at_input_kgm2"]
m_fb = mass["forearm_pair_kg"]
m_plate = mass["platform_kg"] + mass["payload_kg"]
j_tool = tool["inertia_kgm2"] + tool["payload_inertia_kgm2"]
PHI = [0.0, 2 * math.pi / 3, 4 * math.pi / 3]
STOPS = (math.radians(joint["min_angle_deg"]), math.radians(joint["max_angle_deg"]))

q = sp.Matrix(sp.symbols("th1:4 x y z c"))
qd = sp.Matrix([sp.Symbol(f"{s}_d") for s in q])
th, p, c = q[:3], sp.Matrix(q[3:6]), q[6]
UP = sp.Matrix([0, 0, 1])


def rate(expr):
    """Time derivative of an expression in q along q'."""
    return expr.jacobian(q) * qd


legs = []
for i in range(3):
    out = sp.Matrix([sp.cos(PHI[i]), sp.sin(PHI[i]), 0]).evalf(30)
    elbow = (R + La * sp.cos(th[i])) * out - sp.Matrix([0, 0, La * sp.sin(th[i])])
    legs.append((elbow, p + r * out, UP.cross(out)))

# The shaft from the upper joint down to the lower, its unit vector, the upper joint's cross.
upper = sp.Matrix([0, 0, shaft["upper_joint_z_m"]])
lower = p + sp.Matrix([0, 0, shaft["lower_joint_offset_m"]])
length = sp.sqrt((lower - upper).dot(lower - upper))
along = (lower - upper) / length
pin_in = sp.Matrix([sp.cos(c), sp.sin(c), 0])
pin = along.cross(pin_in)
pin = pin / sp.sqrt(pin.dot(pin))


def lagrangian(rods, bodies):
    """Kinetic energy T(q, q') and potential energy V(q)."""
    share = mass["forearm_elbow_share"]
    lumped = 0 if bodies else shaft["platform_share"] * shaft["mass_kg"]
    v = rate(p)
    T = (m_plate + lumped) * v.dot(v) / 2 + (j_tool + j_rotor_4 * ratio_4**2) * qd[6] ** 2 / 2
    V = (m_plate + lumped) * G * p[2]
    if bodies:
        half, tube = shaft["mass_kg"] / 2, shaft["min_length_m"]
        spin = rate(pin).dot(along.cross(pin))
        swing = rate(along)
        T += shaft["spin_inertia_kgm2"] * spin**2 / 2
        for middle in (upper + along * tube / 2, lower - along * tube / 2):
            vm = rate(middle)
            T += half * vm.dot(vm) / 2 + half * tube**2 / 12 * swing.dot(swing) / 2
            V += half * G * middle[2]
    else:
        T += shaft["spin_inertia_kgm2"] * qd[6] ** 2 / 2
    for i, (elbow, end, axis) in enumerate(legs):
        T += (mass["upper_arm_inertia_kgm2"] + j_rotor * ratio**2) * qd[i] ** 2 / 2
        V -= G * mass["upper_arm_kg"] * mass["upper_arm_cg_m"] * sp.sin(th[i])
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


def equations(rods, bodies):
    """Numeric M(q), h(q, q') + dV/dq, Phi_q(q) and the constraints' convective term."""
    T, V = (sp.Matrix([e]) for e in lagrangian(rods, bodies))
    t_qd = T.jacobian(qd).T
    m = t_qd.jacobian(qd)
    rest = t_qd.jacobian(q) * qd - T.jacobian(q).T + V.jacobian(q).T
    phi_q = sp.Matrix([(end - elbow).dot(end - elbow) for elbow, end, _ in legs]).jacobian(q)
    conv = (phi_q * qd).jacobian(q) * qd
    fs = [sp.lambdify((*q, *qd), e, "numpy", cse=True) for e in (m, rest, phi_q, conv)]
    return [lambda qv, qdv, f=f: np.array(f(*qv, *qdv), dtype=float).squeeze() for f in fs]


def leg_angle(i, pos):
    """Arm i's angle at the platform's place: the root of its leg's constraint with the elbow further out."""
    ci, s = math.cos(PHI[i]), math.sin(PHI[i])
    x, y, z = ci * pos[0] + s * pos[1] + r - R, -s * pos[0] + ci * pos[1], pos[2]
    f = lambda t: (x - La * math.cos(t)) ** 2 + y**2 + (z + La * math.sin(t)) ** 2 - Lb**2
    grid = np.linspace(-math.pi, math.pi, 721)
    roots = [brentq(f, a, b, xtol=1e-16, rtol=1e-15) for a, b in zip(grid[:-1], grid[1:]) if f(a) * f(b) < 0]
    assert len(roots) == 2, f"pose {pos} out of reach"
    return max(roots, key=math.cos)


def motor_torques(model, pos, vel, acc):
    m, rest, phi_q, conv = model
    theta = [leg_angle(i, pos) for i in range(3)]
    assert all(STOPS[0] < t < STOPS[1] for t in theta), "an arm beyond its stop"
    qv = np.concatenate([theta, pos])
    jq = phi_q(qv, np.zeros(7))
    a_th, a_free = np.diag(jq[:, :3]), jq[:, 3:]
    qdv = np.concatenate([-a_free @ vel / a_th, vel])
    qdd = np.concatenate([-(a_free @ acc + conv(qv, qdv)) / a_th, acc])
    lhs = m(qv, qdv) @ qdd + rest(qv, qdv)
    # The platform's three equations give the multipliers; the turn is on no constraint.
    lam = np.linalg.solve(jq[:, 3:6].T, lhs[3:6])
    return np.concatenate([(lhs[:3] - jq[:, :3].T @ lam) / ratio, [lhs[6] / ratio_4]])


def in_range(pos):
    """The working range of [workspace] (a cylinder below the top, its bottom a sphere), the shaft within its limits."""
    sag = ws["height_centre_m"] - ws["height_edge_m"]
    sphere = (ws["radius_m"] ** 2 + sag**2) / (2 * sag)
    centre = ws["top_z_m"] - ws["height_centre_m"] + sphere
    rho2 = pos[0] ** 2 + pos[1] ** 2
    drop = shaft["upper_joint_z_m"] - pos[2] - shaft["lower_joint_offset_m"]
    reach = shaft["min_length_m"] <= math.sqrt(rho2 + drop**2) <= shaft["max_length_m"]
    bend = math.degrees(math.atan2(math.sqrt(rho2), drop)) <= shaft["max_cardan_angle_deg"]
    return (rho2 <= ws["radius_m"] ** 2 and pos[2] <= ws["top_z_m"] and rho2 + (pos[2] - centre) ** 2 <= sphere**2
            and reach and bend)


def main():
    models = [equations(False, False), equations(True, False), equations(True, True)]
    cross = sp.lambdify((*q,), sp.Matrix.hstack(pin, pin_in), "numpy")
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
        # The lower joint gives the tool the gearbox's angle back: its pin, horizontal and across the shaft's.
        v, u = np.array(cross(0, 0, 0, *pos), dtype=float).T
        back = np.cross(v, [0, 0, 1])
        assert np.allclose(np.cross(back, u), 0, atol=1e-12), "the pair of joints does not cancel"
        rows.append((*pos, *vel, *acc, *(t for m in models for t in motor_torques(m, pos, vel, acc))))
    head = [f"{m}_{k}" for m in ("lumped", "rods", "shaft") for k in range(1, 5)]
    with open(HERE / "inverse_dynamics.csv", "w", encoding="utf-8", newline="\n") as f:
        f.write("# Written by lagrange_reference.py from default.toml. Regenerate when the model or the config changes.\n")
        f.write("x,y,z,c,vx,vy,vz,vc,ax,ay,az,ac," + ",".join(head) + "\n")
        f.writelines(",".join(repr(float(v)) for v in row) + "\n" for row in rows)
    a = np.array(rows)
    rods, full = a[:, 16:20], a[:, 20:24]
    print(f"{len(rows)} states, largest torques: arms {np.abs(rods[:, :3]).max():.3f}, tool {np.abs(rods[:, 3]).max():.4f} N m")
    print(f"shaft as bodies: arms off by at most {np.abs(full - rods)[:, :3].max():.4f}, "
          f"tool by {np.abs(full - rods)[:, 3].max():.5f} N m")


if __name__ == "__main__":
    main()
