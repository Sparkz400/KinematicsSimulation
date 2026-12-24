"""Independent reference for the parallel machines and the cable robots: the hexapod, the tripod, the parallel SCARA and
both cable robots as MuJoCo models with the geometry and the masses of the shipped configs and MuJoCo's own equations.

Each model is an open tree of bodies whose loops MuJoCo closes by equality constraints: a leg is a cylinder on a universal
joint (the tripod: a hinge) with its rod on a slide, the rod's end `connect`ed to the free platform; the five-bar's
forearms hang on the elbows and are `connect`ed to the plate; a cable is a spatial tendon that leaves its winch, wraps
the pulley (a cylinder on a swivelling body) and ends on the platform, and a tendon equality ties its length to the
winch's slide. The rotors are the driven joints' armature. No formula of the simulator's documentation is used: places,
speeds and accelerations come from the constraints alone.

For each state of the shipped cycle (the config's targets one after the other in a straight line of the tool's
coordinates, at the axes' limits, the payload on throughout) the script solves the closed chain:

    place         Newton on g(q) = (MuJoCo's constraint violation, the tool's pose less the asked one) = 0
    speed         S q' = (0, pose'), S = dg/dq: MuJoCo's constraint Jacobian over the tool's
    acceleration  S q'' = (0, pose'') - d^2 g / ds^2 along q's own motion at constant speed (five-point differences)
    motors        f = M q'' + h (mj_inverse on the open tree) = E tau + J^T lambda, solved for tau and lambda; what is
                  left over is checked to be rounding.

The cables' tensions are not unique (more cables than freedoms): there the file has the motors' travel per tool
coordinate G = d motor / d tool and the generalised force w that G^T tau has to give. The free response is MuJoCo's own
time integration (RK4, 0.05 ms) with its constraint solver, from a pose at rest or at a speed under constant motor torques.

Left out, and switched off on the simulator's side: friction, gearbox losses, elasticity, the cables' own mass and
stretch. The forearms of the five-bar are uniform rods; what the config's lumped masses change is printed.

Writes <machine>.csv (the cycle) and <machine>-free.csv next to this file; tests/mujoco.rs compares the simulator with
them. Run from the repository root with the packages of crates/machine-joint-kit/reference/requirements.txt in a venv:

    .venv/Scripts/python crates/sim-machines/reference/mujoco_reference.py
"""

import math
import tomllib
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).parent
CRATES = HERE.parent.parent
G = 9.80665  # the crates'
TINY = 1e-9  # MuJoCo wants positive inertias; a point mass, or a slim body about its own axis, gets this
PER_LEG = 40  # states per leg of the cycle
OFF = mujoco.mjtDisableBit


def config(*files):
    return tomllib.loads("\n".join((CRATES / f).read_text(encoding="utf-8") for f in files))


def vec(v):
    return " ".join(repr(float(x)) for x in v)


def quat(rows):
    """The quaternion of the frame whose axes are the rows."""
    out = np.zeros(4)
    mujoco.mju_mat2Quat(out, np.array(rows, dtype=float).T.flatten())
    return vec(out)


def unit(v):
    return np.asarray(v, dtype=float) / np.linalg.norm(v)


def rotation_vector(m):
    q, v = np.zeros(4), np.zeros(3)
    mujoco.mju_mat2Quat(q, m.flatten())
    mujoco.mju_quat2Vel(v, q if q[0] >= 0 else -q, 1.0)
    return v


class Machine:
    """A MuJoCo model with its driven joints (name, motor radians per unit) and its tool's pose as a function of the data."""

    def __init__(self, xml, drives, tool, guess, own=None):
        text = (
            f'<mujoco><compiler angle="radian"/><option gravity="0 0 {-G}" timestep="5e-5" integrator="RK4" jacobian="dense"'
            f' solver="Newton" iterations="200" tolerance="0"/><default><equality solref="0.0002 1" solimp="0.9999 0.9999 0.001"/></default>'
            f"{xml}</mujoco>"
        )
        self.m = mujoco.MjModel.from_xml_string(text)
        self.m.opt.disableflags |= OFF.mjDSBL_CONTACT | OFF.mjDSBL_LIMIT | OFF.mjDSBL_WARMSTART
        self.d = mujoco.MjData(self.m)
        self.tool, self.own = tool, own or (lambda d: np.zeros(0))
        self.ratio = np.array([r for _, r in drives])
        self.dof = [self.m.joint(n).dofadr[0] for n, _ in drives]
        self.at = [self.m.joint(n).qposadr[0] for n, _ in drives]
        self.q = self.m.qpos0.copy()
        guess(self)

    def look(self, q):
        self.d.qpos[:] = q
        mujoco.mj_fwdPosition(self.m, self.d)
        return np.concatenate([self.d.efc_pos, self.own(self.d), self.tool(self.d)])

    def moved(self, q, v):
        out = q.copy()
        mujoco.mj_integratePos(self.m, out, v, 1.0)
        return out

    def slope(self, q):
        """dg/dq: MuJoCo's constraint Jacobian, and five-point differences of the rest."""
        self.look(q)
        n = self.d.nefc
        s = np.zeros((len(self.look(q)), self.m.nv))
        s[:n] = self.d.efc_J.reshape(n, self.m.nv)
        h = 1e-3
        for k in range(self.m.nv):
            e = np.eye(self.m.nv)[k] * h
            a, b, c, d = (self.look(self.moved(q, x * e))[n:] for x in (-2, -1, 1, 2))
            s[n:, k] = (a - 8 * b + 8 * c - d) / (12 * h)
        return s, n

    def place(self, pose):
        q = self.q
        for _ in range(60):
            miss = self.look(q)
            miss[-len(pose):] -= pose
            if np.abs(miss).max() < 1e-13:
                break
            s, _ = self.slope(q)
            step = np.linalg.lstsq(s, -miss, rcond=1e-10)[0]
            q = self.moved(q, step * min(1.0, 0.3 / max(np.abs(step).max(), 1e-12)))
        assert np.abs(miss).max() < 1e-11, f"the chain does not close: {np.abs(miss).max()}"
        self.q = q
        return q

    def motors(self, q):
        return np.array([q[a] for a in self.at]) * self.ratio

    def state(self, pose, vel, acc):
        """The joints at a state of the tool, the motors' angles, d motor / d tool and the motors' torques."""
        q = self.place(pose)
        s, n = self.slope(q)
        tail = lambda x: np.concatenate([np.zeros(s.shape[0] - len(x)), x])
        solve = lambda b: np.linalg.lstsq(s, b, rcond=1e-10)[0]
        qd = solve(tail(vel))
        h = 1e-3
        a, b, c, d, e = (self.look(self.moved(q, k * h * qd)) for k in (-2, -1, 0, 1, 2))
        qdd = solve(tail(acc) - (-a + 16 * b - 30 * c + 16 * d - e) / (12 * h * h))
        travel = np.array([solve(tail(x)) for x in np.eye(len(pose))]).T
        gear = travel[self.dof] * self.ratio[:, None]
        # The open tree's forces: MuJoCo's inverse dynamics without its constraints.
        self.m.opt.disableflags |= OFF.mjDSBL_CONSTRAINT
        self.d.qpos[:], self.d.qvel[:], self.d.qacc[:] = q, qd, qdd
        mujoco.mj_inverse(self.m, self.d)
        f = self.d.qfrc_inverse.copy()
        self.m.opt.disableflags &= ~int(OFF.mjDSBL_CONSTRAINT)
        drive = np.zeros((self.m.nv, len(self.dof)))
        for k, i in enumerate(self.dof):
            drive[i, k] = self.ratio[k]
        both = np.hstack([drive, s[:n].T])
        x = np.linalg.lstsq(both, f, rcond=1e-10)[0]
        left = np.abs(both @ x - f).max() / max(np.abs(f).max(), 1.0)
        assert left < 1e-7, f"forces no motor and no constraint holds: {left}"
        return q, qd, self.motors(q), gear, x[: len(self.dof)]

    def free(self, pose, vel, torque, seconds, rows, kinematic=None):
        q, qd, *_ = self.state(pose, vel, np.zeros(len(pose)))
        self.d = mujoco.MjData(self.m)
        d, n = self.d, len(pose)
        d.qpos[:], d.qvel[:] = q, qd
        d.qfrc_applied[self.dof] = np.asarray(torque) * self.ratio
        out, steps = [np.concatenate([[0.0], pose, vel])], round(seconds / self.m.opt.timestep)
        for k in range(1, steps + 1):
            if kinematic:
                kinematic(self)
            mujoco.mj_step(self.m, d)
            if k % (steps // rows) == 0:
                at, v = d.qpos.copy(), d.qvel.copy()
                probe, h, keep = mujoco.MjData(self.m), 1e-4, self.d
                self.d = probe
                a, b, c, e = (self.look(self.moved(at, x * h * v))[-n:] for x in (-2, -1, 1, 2))
                here = self.look(at)[-n:]
                self.d = keep
                out.append(np.concatenate([[k * self.m.opt.timestep], here, (a - 8 * b + 8 * c - e) / (12 * h)]))
        return out


def s_curve(d, v, a, j):
    """[(duration, jerk)] of the symmetric S-curve over d within the speed, acceleration and jerk limits."""
    def ramp(top):
        tj = min(a / j, math.sqrt(top / j))
        return tj, top / (j * tj) + tj
    if v * ramp(v)[1] > d:
        low, high = 0.0, v
        for _ in range(200):
            mid = 0.5 * (low + high)
            low, high = (mid, high) if mid * ramp(mid)[1] < d else (low, mid)
        v = low
    tj, ta = ramp(v)
    up = [(tj, j), (ta - 2 * tj, 0.0), (tj, -j)]
    return up + [(d / v - ta, 0.0)] + [(t, -x) for t, x in up]


def cycle(cfg, axes):
    corners = [np.array(cfg["start"]["pose"])] + [np.array(s["target"]) for s in cfg["cycle"]["segment"]]
    for a, b in zip(corners[:-1], corners[1:]):
        by = b - a
        limits = []
        for what, rate in (("velocity", "s"), ("acceleration", "s2"), ("jerk", "s3")):
            keys = [next(v for k, v in cfg["axis"][x].items() if k.startswith(f"max_{what}")) for x in axes]
            limits.append(min(l / abs(x) for l, x in zip(keys, by) if x))
        pieces = s_curve(1.0, *limits)
        whole = sum(t for t, _ in pieces)
        for k in range(PER_LEG):
            left, x = whole * (k + 0.5) / PER_LEG, np.zeros(3)
            for t, jerk in pieces:
                h = min(t, left)
                x = np.array([x[0] + x[1] * h + x[2] * h * h / 2 + jerk * h**3 / 6, x[1] + x[2] * h + jerk * h * h / 2, x[2] + jerk * h])
                left -= h
            yield a + by * x[0], by * x[1], by * x[2]


def write(name, note, cfg, axes, machine, free):
    rows = []
    for pose, vel, acc in cycle(cfg, axes):
        _, _, motors, gear, torque = machine.state(pose, vel, acc)
        square = len(motors) == len(pose)
        tail = [torque] if square else [gear.flatten(), gear.T @ torque]
        rows.append(np.concatenate([pose, vel, acc, motors, *tail]))
    m = len(motors)
    names = [f"{p}{x}" for p in ("", "d", "dd") for x in axes] + [f"motor{k}" for k in range(1, m + 1)]
    names += [f"torque{k}" for k in range(1, m + 1)] if square else [f"g{k}{x}" for k in range(1, m + 1) for x in axes] + [f"w{x}" for x in axes]
    what = "their torques (N m)" if square else "d motor / d tool row by row and the generalised force G^T torque"
    save(f"{name}.csv", f"states of the shipped cycle: the tool's pose, speed and acceleration (m, rad), the motors' angles (rad), {what}.{note}", names, rows)
    seconds, torque, vel = free["seconds"], free["torque"], free.get("vel", np.zeros(len(axes)))
    rows = machine.free(np.array(free["pose"], dtype=float), np.array(vel, dtype=float), torque, seconds, 20, free.get("kinematic"))
    save(f"{name}-free.csv", f"the free response under the constant motor torques {vec(torque)} N m: time (s), the tool's pose and speed.{note}", ["t"] + [f"{p}{x}" for p in ("", "d") for x in axes], rows)
    print(name, "largest motor angle", np.abs(motors).max(), "free end", rows[-1][1:1 + len(axes)] - rows[0][1:1 + len(axes)])


def save(file, note, names, rows):
    lines = [f"# MuJoCo {mujoco.__version__}, reference/mujoco_reference.py, {note}", ",".join(names)]
    lines += [",".join(f"{v:.13g}" for v in r) for r in rows]
    (HERE / file).write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def leg_parts(leg):
    share = leg["platform_share"]
    base = ((1 - share) * leg["mass_kg"], leg["base_part_centre_m"], leg["base_part_inertia_kgm2"])
    rod = (share * leg["mass_kg"], leg["platform_part_centre_m"], leg["platform_part_inertia_kgm2"])
    return base, rod


def screw_ratio(cfg):
    return cfg["gearbox"]["ratio"] * math.tau / cfg["screw"]["lead_m"]


def shaft(cfg):
    """The screw's shaft about its axis: a solid steel cylinder (7850 kg/m^3) of the nominal diameter, m d^2 / 8."""
    d, length = cfg["screw"]["nominal_diameter_m"], cfg["screw"]["length_m"]
    return 7850 * math.pi / 4 * d * d * length * d * d / 8


def rotor(cfg, motor=None, gearbox=None):
    j = {**cfg["motor"], **(motor or {})}["rotor_inertia_kgm2"]
    return j + {**cfg["gearbox"], **(gearbox or {})}["inertia_at_input_kgm2"]


def cylinders(cfg, base, anchors, platform, pose, hinges):
    """A platform (its XML) on legs from the points `base` to the points `anchors` on it. A leg's body has its x along the
    leg; `hinges` gives the axes of the joints that turn it, in that frame, and its y."""
    leg = cfg["leg"]
    (mb, cb, ib), (mr, cr, ir) = leg_parts(leg)
    closed, ratio = leg["closed_length_m"], screw_ratio(cfg)
    bodies, ties, drives = "", "", []
    for i, (b, a) in enumerate(zip(base, anchors)):
        way = np.array(pose[:3]) + a - b
        x = unit(way)
        axes, y = hinges(i, x)
        turn = quat([x, y, np.cross(x, y)])
        joints = "".join(f'<joint name="turn{i}{k}" type="hinge" axis="{vec(e)}"/>' for k, e in enumerate(axes))
        bodies += (
            f'<body name="cylinder{i}" pos="{vec(b)}" quat="{turn}">{joints}'
            f'<inertial pos="{cb} 0 0" mass="{mb}" diaginertia="{TINY} {ib} {ib}"/>'
            # The slide's place is the cylinder's extension: the joint on the platform stands closed_length + q out.
            f'<body name="rod{i}" pos="{closed} 0 0"><joint name="leg{i}" type="slide" axis="1 0 0" armature="{(rotor(cfg) + shaft(cfg) / cfg["gearbox"]["ratio"] ** 2) * ratio**2}"/>'
            f'<inertial pos="{-cr} 0 0" mass="{mr}" diaginertia="{TINY} {ir} {ir}"/></body></body>'
        )
        ties += f'<connect body1="rod{i}" body2="platform" anchor="0 0 0"/>'
        drives.append((f"leg{i}", ratio))

    def guess(machine):
        # MuJoCo takes the anchor on the second body from the reference pose; here it is the platform's own point.
        for i, a in enumerate(anchors):
            machine.m.eq_data[i, 3:6] = a
        for i, (b, a) in enumerate(zip(base, anchors)):
            machine.q[machine.at[i]] = np.linalg.norm(np.array(pose[:3]) + a - b) - closed

    xml = f'<worldbody><body name="platform" pos="{vec(pose[:3])}"><freejoint/>{platform}</body>{bodies}</worldbody><equality>{ties}</equality>'
    return xml, drives, guess


def on_circle(radius, degrees):
    return np.array([radius * math.cos(math.radians(degrees)), radius * math.sin(math.radians(degrees)), 0.0])



def hexapod():
    cfg = config("machine-hexapod/default.toml")
    h, mass = cfg["hexapod"], cfg["mass"]
    side = lambda i: -1 if i % 2 == 0 else 1
    base = [on_circle(h["base_radius_m"], 120 * (i // 2) + side(i) * h["base_half_angle_deg"]) for i in range(6)]
    anchors = [on_circle(h["platform_radius_m"], 120 * (i // 2) + side(i) * (60 - h["platform_half_angle_deg"])) for i in range(6)]
    inertia = np.array(mass["platform_inertia_kgm2"]) + mass["payload_inertia_kgm2"]
    platform = f'<inertial pos="0 0 0" mass="{mass["platform_kg"] + mass["payload_kg"]}" diaginertia="{vec(inertia)}"/>'

    def universal(i, x):
        y = unit(np.cross([0, 0, 1], x))
        return [(0, 1, 0), (0, 0, 1)], y

    pose = cfg["start"]["pose"]
    xml, drives, guess = cylinders(cfg, base, anchors, platform, pose, universal)
    tool = lambda d: np.concatenate([d.xpos[1], rotation_vector(d.xmat[1])])
    machine = Machine(xml, drives, tool, guess)
    target = cfg["cycle"]["segment"][0]["target"]
    write("hexapod", " Payload on.", cfg, ["x", "y", "z", "rx", "ry", "rz"], machine, dict(pose=target, torque=np.zeros(6), seconds=0.2))


def tripod():
    cfg = config("machine-tripod/default.toml")
    t, mass = cfg["tripod"], cfg["mass"]
    angles = [0, 120, 240]
    base = [on_circle(t["base_radius_m"], a) for a in angles]
    anchors = [on_circle(t["platform_radius_m"], a) for a in angles]
    platform = (
        f'<inertial pos="0 0 0" mass="{mass["platform_kg"]}" diaginertia="{vec(mass["platform_inertia_kgm2"])}"/>'
        f'<body name="payload" pos="{vec(mass["payload_offset_m"])}"><inertial pos="0 0 0" mass="{mass["payload_kg"]}" diaginertia="{vec(mass["payload_inertia_kgm2"])}"/></body>'
    )

    def trunnion(i, x):
        # One hinge about the tangent of the base's circle, the leg swinging in the plane through the centre.
        return [(0, 1, 0)], np.array([-math.sin(math.radians(angles[i])), math.cos(math.radians(angles[i])), 0.0])

    z = cfg["start"]["pose"][0]
    xml, drives, guess = cylinders(cfg, base, anchors, platform, [0, 0, z], trunnion)

    def tool(d):
        n = d.xmat[1].reshape(3, 3)[:, 2]  # the platform's normal: Rx(rx) Ry(ry) e_z
        return np.array([d.xpos[1][2], math.atan2(-n[1], n[2]), math.asin(n[0])])

    machine = Machine(xml, drives, tool, guess)
    target = cfg["cycle"]["segment"][0]["target"]
    write("tripod", " Payload on.", cfg, ["z", "rx", "ry"], machine, dict(pose=target, torque=np.zeros(3), seconds=0.1))


def five_bar_machine(cfg, rods):
    geo, mass, z, turn = cfg["geometry"], cfg["mass"], cfg["z_axis"], cfg["tool_turn"]
    la, lb, share, pair = geo["upper_arm_m"], geo["forearm_m"], mass["forearm_elbow_share"], mass["forearm_pair_kg"]
    out = geo["base_radius_m"] - geo["platform_radius_m"]
    elbow = mass["elbow_kg"] + (0 if rods else share * pair)
    plate = mass["platform_kg"] + z["unit_kg"] + turn["unit_kg"] + (0 if rods else 2 * (1 - share) * pair)
    rod = (pair, lb / 2, pair * lb * lb / 12) if rods else (TINY, 0.0, TINY)
    ratio = cfg["gearbox"]["ratio"]
    i_arm = mass["upper_arm_inertia_kgm2"] - mass["upper_arm_kg"] * mass["upper_arm_cg_m"] ** 2
    x, y, zz, c = cfg["start"]["pose"]
    bodies, ties = "", ""
    for i, s in enumerate((1, -1)):
        # Each arm's frame: x outwards along the arm at angle 0, the arm's angle positive towards -y.
        bodies += (
            f'<body name="arm{i}" pos="{s * out} 0 0" quat="{quat([(s, 0, 0), (0, s, 0), (0, 0, 1)])}">'
            f'<joint name="arm{i}" type="hinge" axis="0 0 {-s}" armature="{rotor(cfg) * ratio**2}"/>'
            f'<inertial pos="{mass["upper_arm_cg_m"]} 0 0" mass="{mass["upper_arm_kg"]}" diaginertia="{i_arm} {i_arm} {i_arm}"/>'
            f'<body name="elbow{i}" pos="{la} 0 0"><inertial pos="0 0 0" mass="{elbow}" diaginertia="{TINY} {TINY} {TINY}"/></body>'
            f'<body name="forearm{i}" pos="{la} 0 0"><joint name="forearm{i}" type="hinge" axis="0 0 1"/>'
            f'<inertial pos="{rod[1]} 0 0" mass="{rod[0]}" diaginertia="{max(rod[2], TINY)} {max(rod[2], TINY)} {max(rod[2], TINY)}"/></body></body>'
        )
        ties += f'<connect body1="forearm{i}" body2="plate" anchor="{lb} 0 0"/>'
    lift, spin = cfg["motor"]["3"], cfg["motor"]["4"]
    up, round_ = cfg["gearbox"]["3"], cfg["gearbox"]["4"]
    screw = up["ratio"] * math.tau / cfg["screw"]["lead_m"]
    xml = (
        f'<worldbody>{bodies}<body name="plate"><joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" axis="0 1 0"/>'
        f'<inertial pos="0 0 0" mass="{plate}" diaginertia="{TINY} {TINY} {TINY}"/>'
        f'<body name="carriage"><joint name="z" type="slide" axis="0 0 1" armature="{(rotor(cfg, lift, up) + shaft(cfg) / up["ratio"] ** 2) * screw**2}"/>'
        f'<inertial pos="0 0 0" mass="{z["carriage_kg"]}" diaginertia="{TINY} {TINY} {TINY}"/>'
        f'<body name="tool"><joint name="c" type="hinge" axis="0 0 1" armature="{rotor(cfg, spin, round_) * round_["ratio"] ** 2}"/>'
        f'<inertial pos="0 0 0" mass="{mass["payload_kg"]}" diaginertia="{(j := turn["inertia_kgm2"] + turn["payload_inertia_kgm2"])} {j} {j}"/></body></body></body></worldbody>'
        f"<equality>{ties}</equality>"
    )

    def guess(machine):
        for i in range(2):
            machine.m.eq_data[i, 3:6] = 0
        for i, s in enumerate((1, -1)):
            elbow = np.array([s * (out + la), 0.0])
            at = lambda n: machine.m.joint(n).qposadr[0]
            way = (np.array([x, y]) - elbow) * s
            machine.q[at(f"forearm{i}")] = math.atan2(way[1], way[0])
        machine.q[[machine.m.joint(n).qposadr[0] for n in "xyzc"]] = [x, y, zz, c]

    def tool(d):
        b = d.body if hasattr(d, "body") else None
        p, t = b("plate").xpos, b("tool")
        m = t.xmat.reshape(3, 3)
        return np.array([p[0], p[1], t.xpos[2], TURN[0] + wrap(math.atan2(m[1, 0], m[0, 0]) - TURN[0])])

    drives = [("arm0", ratio), ("arm1", ratio), ("z", screw), ("c", round_["ratio"])]
    return Machine(xml, drives, tool, guess)


TURN = [0.0]


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


def five_bar():
    cfg = config("machine-parallel-scara/default.toml")
    axes = ["x", "y", "z", "c"]
    rods, lumped = five_bar_machine(cfg, True), five_bar_machine(cfg, False)
    write("parallel-scara", " Payload on.", cfg, axes, rods,
          dict(pose=[0.05, -0.45, 0.05, 0.2], vel=[0.6, -0.4, 0.1, 1.0], torque=[1.0, -0.5, 0.4, 0.02], seconds=0.15))
    most = peak = 0.0
    for state in cycle(cfg, axes):
        a, b = (m.state(*state)[4] for m in (lumped, rods))
        most, peak = max(most, np.abs(a - b)[:2].max()), max(peak, np.abs(b)[:2].max())
    print(f"parallel-scara: lumped forearms change the arms' torques by {most:.4f} N m of {peak:.4f}")


def cable(name, *files):
    cfg = config(*files)
    frame, platform, drum = cfg["frame"], cfg["platform"], cfg["winch"]["drum_radius_m"]
    spatial, r = platform["spatial"], cfg["pulley"]["radius_m"]
    exits, winds = np.array(frame["exits_m"]), np.array(frame["winch_directions"])
    anchors = np.array(platform["anchors_m"]) if spatial else np.zeros((len(exits), 3))
    centre, ratio = exits.mean(axis=0), cfg["gearbox"]["ratio"] / drum
    pose = cfg["start"]["pose"]
    start = np.array(pose[:3]) if spatial else np.array([pose[0], 0.0, pose[1]])
    mass = platform["mass_kg"] + platform["payload_kg"]
    winch = cfg["winch"]["drum_inertia_kgm2"] / drum**2 + rotor(cfg) * ratio**2
    lead = 0.1  # the cable's straight way onto the pulley, along the winch's direction
    pulleys = tendons = ties = slides = sites = ""
    for k, (e, w, a) in enumerate(zip(exits, winds, anchors)):
        up = unit(w)
        inward = centre - e
        ex = unit(inward - up * (inward @ up))
        swivel = f'<joint name="swivel{k}" type="hinge" axis="0 1 0" armature="SWIVEL"/>' if spatial else ""
        pulleys += (
            f'<body name="pulley{k}" pos="{vec(e)}" quat="{quat([ex, up, np.cross(ex, up)])}">{swivel}'
            f'<inertial pos="0 0 0" mass="{TINY}" diaginertia="{TINY} {TINY} {TINY}"/>'
            f'<site name="in{k}" pos="0 {lead} 0"/><site name="side{k}" pos="{r - 1.2 * r} {-1.2 * r} 0"/>'
            f'<geom name="wheel{k}" type="cylinder" pos="{r} 0 0" size="{r} 0.005" contype="0" conaffinity="0" mass="0"/></body>'
        )
        sites += f'<site name="on{k}" pos="{vec(a)}"/>'
        tendons += (
            f'<spatial name="cable{k}"><site site="in{k}"/><geom geom="wheel{k}" sidesite="side{k}"/><site site="on{k}"/></spatial>'
            f'<fixed name="wound{k}"><joint joint="winch{k}" coef="1"/></fixed>'
        )
        ties += f'<tendon tendon1="cable{k}" tendon2="wound{k}" polycoef="0 1 0 0 0"/>'
        slides += f'<body name="winch{k}"><joint name="winch{k}" type="slide" axis="1 0 0" armature="{winch}"/><inertial pos="0 0 0" mass="{TINY}" diaginertia="{TINY} {TINY} {TINY}"/></body>'
    if spatial:
        joints, inertia = "<freejoint/>", vec(platform["inertia_kgm2"])
    else:
        joints, inertia = '<joint name="x" type="slide" axis="1 0 0"/><joint name="z" type="slide" axis="0 0 1"/>', f"{TINY} {TINY} {TINY}"
    # The winches' slides lie level: gravity does not pull on them.
    xml = (
        f'<worldbody><body name="platform" pos="{vec(start)}">{joints}<inertial pos="0 0 0" mass="{mass}" diaginertia="{inertia}"/>{sites}</body>'
        f"{pulleys}{slides}</worldbody><tendon>{tendons}</tendon><equality>{ties}</equality>"
    )
    count = len(exits)

    def aside(d):
        """How far each anchor lies out of its pulley's plane: a swivelling pulley turns until it is in it."""
        if not spatial:
            return np.zeros(0)
        out = []
        for k in range(count):
            b, s = d.body(f"pulley{k}"), d.site(f"on{k}")
            out.append((s.xpos - b.xpos) @ b.xmat.reshape(3, 3)[:, 2])
        return np.array(out)

    def tool(d):
        p = d.body("platform")
        return np.concatenate([p.xpos, rotation_vector(p.xmat)]) if spatial else p.xpos[[0, 2]].copy()

    class Cables(Machine):
        def motors(self, q):
            self.look(q)
            return (np.array([q[a] for a in self.at]) + self.m.tendon_length0[::2] - lead) * self.ratio

        def follow(self):
            """The swivels carried along with their cables: turned to them and at their speed before each step."""
            d, probe = self.d, self.probe
            for k in range(count):
                j = self.m.joint(f"swivel{k}")
                at, dof, body = j.qposadr[0], j.dofadr[0], self.m.body(f"pulley{k}")
                turned = np.zeros(4)
                sides = []
                for by in (-1e-6, 1e-6):
                    q = self.moved(d.qpos, by * d.qvel)
                    probe.qpos[:] = q
                    mujoco.mj_kinematics(self.m, probe)
                    way = probe.site(f"on{k}").xpos - body.pos
                    m = np.zeros(9)
                    mujoco.mju_quat2Mat(m, body.quat)
                    way = m.reshape(3, 3).T @ way
                    sides.append(math.atan2(-way[2], way[0]))
                d.qpos[at], d.qvel[dof] = 0.5 * (sides[0] + sides[1]), (sides[1] - sides[0]) / 2e-6

    machine = Cables(xml.replace("SWIVEL", "0"), [(f"winch{k}", ratio) for k in range(count)], tool, lambda m: None, aside)
    axes = ["x", "y", "z", "rx", "ry", "rz"] if spatial else ["x", "z"]
    target = np.array(cfg["cycle"]["segment"][0]["target"])
    # The motors hold 0.8 of the weight there, on top of the reference tension's own balance.
    n = len(axes)
    _, _, _, gear, torque = machine.state(target, np.zeros(n), np.zeros(n))
    free = 0.8 * np.linalg.pinv(gear.T) @ (gear.T @ torque)
    heavy = Cables(xml.replace("SWIVEL", "1e3"), [(f"winch{k}", ratio) for k in range(count)], tool, lambda m: None, aside)
    heavy.probe = mujoco.MjData(heavy.m)
    response = dict(pose=target, torque=np.round(free, 6), seconds=0.2)
    if spatial:
        response["kinematic"] = Cables.follow
    machine.free = lambda *a: heavy.free(*a)
    write(name, " Payload on; massless cables that do not stretch.", cfg, axes, machine, response)


if __name__ == "__main__":
    hexapod()
    tripod()
    five_bar()
    cable("cable-planar", "machine-cable-robot/config/common.toml", "machine-cable-robot/config/planar.toml")
    cable("cable-spatial", "machine-cable-robot/config/common.toml", "machine-cable-robot/config/spatial.toml")
