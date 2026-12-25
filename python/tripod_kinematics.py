"""3-RRS heave / roll / pitch motion platform -- kinematic and static model.

Mechanism (one leg i = 0, 1, 2, legs 120 deg apart):

    motor shaft (R, tangential axis t_i)  ->  crank a
    crank tip   (R, axis parallel t_i)    ->  push-rod L
    rod top     (S, ball / rod-end, or U-joint + axial swivel)  ->  seat platform

Each leg is R-R-S (5 joint DOF), so Gruebler gives 6*(8-9-1) + 3*5 = 3 DOF:
heave z, and two tilts. x, y and yaw are NOT free -- they are "parasitic"
motions fixed by the three leg planes (closed form below).

Everything is plain `math` (no numpy) and written as small pure functions so
it ports 1:1 to Teensy C++. Units: mm, degrees at the API, radians inside;
forces N, torques Nm.

Run `python tripod_kinematics.py` for a self-test and a design report, or
`python tripod_kinematics.py --geometry my.json` for your own dimensions.
See docs/3DOF_Kinematic_Model.md for the derivation.
"""

from __future__ import annotations

import argparse
import json
import math
import sys

G = 9.81
DEG = math.pi / 180.0

# --------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------
# base_radius      R_b  radial distance base centre -> motor shaft axis        [mm]
# shaft_height     Z_b  height of the motor shaft axis above the base origin   [mm]
# crank            a    motor shaft axis -> crank-tip hinge axis               [mm]
# rod              L    crank-tip hinge axis -> ball centre                    [mm]
# platform_radius  r_p  platform centre -> ball centre (in the ball plane)     [mm]
# leg0_azimuth     phi0 azimuth of leg 0; legs at phi0, +120, +240             [deg]
#                       (base frame: x = forward, y = left, z = up)
# neutral_crank    theta0 crank angle at the neutral pose (0 = horizontal,
#                       pointing inward, + = tip up)                           [deg]
# crank_min/max    mechanical crank limits                                     [deg]
# branch           +1 / -1: which of the two crank solutions (elbow) is built
# min_transmission minimum allowed angle between crank and rod                 [deg]
# max_ball_angle   max misalignment of the top joint (rod-end/Unibal)          [deg]
# Mass properties are about the platform (ball-plane centre) frame.

PRESETS = {
    # Dimensions documented in cad/FlightSim_Tripod_Skeleton.md. Used to
    # cross-check this model against cad/FlightSim_Tripod_Calculations.json.
    "skeleton": {
        "base_radius": 225.0, "shaft_height": 230.0, "crank": 75.0, "rod": 260.0,
        "platform_radius": 145.0, "leg0_azimuth": 90.0, "neutral_crank": 0.0,
        "crank_min": -30.0, "crank_max": 30.0, "branch": -1,
        "min_transmission": 25.0, "max_ball_angle": 25.0,
    },
    # Independent proposal 2026-11-29 (docs/3DOF_proposal_sketch.svg):
    # optimised for the ball joint TBS16 (18 deg), base <= 650 x 650,
    # top plate <= 400 x 400, top plate underside ~320 mm at neutral.
    # Drives: right-angle planetary ~1:70, motors pointing inward under the seat.
    "proposal_v3": {
        "base_radius": 260.0, "shaft_height": 95.0, "crank": 120.0, "rod": 180.0,
        "platform_radius": 150.0, "leg0_azimuth": 180.0, "neutral_crank": 5.0,
        "crank_min": -38.0, "crank_max": 55.0, "branch": -1,
        "min_transmission": 30.0, "max_ball_angle": 18.0, "stud_axis": "normal",
    },
    # cad/SimMotion_v6.sc measured 2026-11-29 (then: motor shafts r 260 at z 65, lever 120),
    # push rod hinge -> ball centre 186.0, ball circle r 143 (stud on the rod, housing
    # in the plate, bush axis = platform normal). Leg 0 = Motor_1 (rear, CAD +x);
    # model x = forward = CAD -x. CAD motor angle = -theta (CAD + = lever tip down).
    # Top joint: ball joint TBS12 (ball 22, M12x1.75 stud, M30x1.5 housing),
    # angular travel 20 deg (decided 2026-12-13; CAD free to 20.9 deg).
    # 2026-12-13: lever shortened 120 -> 100 mm (less gearbox torque); motor shafts moved
    # inward 260 -> 240 so the crank tip stays at r 140 (rod, plate and neutral pose unchanged).
    # Crank limits so that, within heave +-40 mm, the ball joint (20 deg) / transmission
    # angle (25 deg) limit the workspace, not the cranks: needed -42.0..+52.3 deg,
    # set -43..+53 (CAD motor angle = -theta: -53..+43 deg). The lever edge hit the
    # support base at +37.8 deg tip down; support_v4 got a 12 mm chamfer (Lever_relief),
    # now clear beyond +60 deg.
    "cad_v6": {
        "base_radius": 240.0, "shaft_height": 65.0, "crank": 100.0, "rod": 186.0,
        "platform_radius": 143.0, "leg0_azimuth": 180.0, "neutral_crank": 0.0,
        "crank_min": -43.0, "crank_max": 53.0, "branch": -1,
        "min_transmission": 25.0, "max_ball_angle": 20.0, "stud_axis": "normal",
    },
    # CAD data given by Joe 2026-11-28: lower radius 225, upper radius 120,
    # lever 120, rod 120, 1-D hinge at the lever, U-joints at the platform,
    # 2 legs in front + 1 behind (leg 0 at 180 deg = rear). Shaft height and
    # neutral crank angle not given yet: shaft height only shifts z, the
    # neutral crank was chosen by the sweep (best tilt/heave envelope).
    "cad_v2": {
        "base_radius": 225.0, "shaft_height": 45.0, "crank": 120.0, "rod": 120.0,
        "platform_radius": 120.0, "leg0_azimuth": 180.0, "neutral_crank": 10.0,
        "crank_min": -40.0, "crank_max": 70.0, "branch": -1,
        "min_transmission": 25.0,
        # Ball joint TBS16x1.5 (ball 27, M16 stud, M39 housing): mechanical
        # +-20 deg cone, software limit 18 deg; stud perpendicular to platform.
        "max_ball_angle": 18.0, "stud_axis": "normal",
    },
    # ROUGH reading of cad/base_plate_cpl_motion.sc (bounding boxes of the
    # lever_arm_thick / push_rod / Unibal bodies). Phase 1 of the project plan
    # replaces these numbers with values measured in SolidCraft.
    "cad_estimate": {
        "base_radius": 230.0, "shaft_height": 44.5, "crank": 130.0, "rod": 117.0,
        "platform_radius": 152.0, "leg0_azimuth": 0.0, "neutral_crank": 20.0,
        "crank_min": -10.0, "crank_max": 60.0, "branch": -1,
        "min_transmission": 25.0, "max_ball_angle": 25.0,
    },
}

DEFAULT_LOAD = {
    "mass_kg": 100.0,            # everything that moves: seat, pilot, frame, controls
    "cg_height_mm": 450.0,       # CG above the ball plane
    "cg_offset_x_mm": 0.0,       # CG forward of the platform centre
    "cg_offset_y_mm": 0.0,
    "inertia_kgm2": (25.0, 25.0, 15.0),  # about the CG (Ixx, Iyy, Izz)
    "motor_torque_nm": 1.27,     # rated continuous motor torque
    "motor_peak_torque_nm": 3.81,  # DB60-01330A6-A datasheet
    "motor_rpm": 3000.0,           # rated speed
    "motor_max_rpm": 4000.0,       # gearbox rated input speed (motor max 6000)
    "rotor_inertia_kgm2": 0.52e-4,  # DB60-01330A6-A
    "gearbox_inertia_kgm2": 0.34e-4,  # PLF060 100:1 (input side), datasheet
    "gear_ratio": 100.0,
    "gear_efficiency": 0.94,       # PLF060 2-stage datasheet (>= 94 %)
    # Pneumatic support cylinder (air tank -> ~constant force), base pivot
    # below the platform centre, acting vertically on the ball-plane centre
    # (+ support_height_mm above it). 0 disables it.
    "support_force_n": 500.0,
    "support_height_mm": 0.0,
}


def make_geometry(overrides: dict | None = None, preset: str = "cad_estimate") -> dict:
    g = dict(PRESETS[preset])
    if overrides:
        g.update(overrides)
    g["leg_azimuth"] = [g["leg0_azimuth"] + 120.0 * i for i in range(3)]
    g["neutral_height"] = neutral_height(g)
    return g


# --------------------------------------------------------------------------
# Small vector helpers (become inline functions / a Vec3 struct in C++)
# --------------------------------------------------------------------------

def v_add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def v_sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def v_scale(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_norm(a): return math.sqrt(v_dot(a, a))
def v_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def m_vec(m, v):
    return tuple(m[r][0] * v[0] + m[r][1] * v[1] + m[r][2] * v[2] for r in range(3))
def v_angle(a, b):
    c = v_dot(a, b) / (v_norm(a) * v_norm(b))
    return math.acos(max(-1.0, min(1.0, c)))


def leg_axes(g: dict, i: int):
    """Radial unit u_i and tangential unit t_i (= motor shaft axis) of leg i."""
    phi = g["leg_azimuth"][i] * DEG
    return (math.cos(phi), math.sin(phi), 0.0), (-math.sin(phi), math.cos(phi), 0.0)


# --------------------------------------------------------------------------
# Orientation: roll/pitch -> platform normal -> zero-torsion rotation
# --------------------------------------------------------------------------

def normal_from_roll_pitch(roll_deg: float, pitch_deg: float):
    """Platform normal n = R*z for aircraft roll (right wing down +) and
    pitch (nose up +), base frame x fwd / y left / z up, R = Ry(-pitch)Rx(roll)."""
    r, p = roll_deg * DEG, pitch_deg * DEG
    return (-math.sin(p) * math.cos(r), -math.sin(r), math.cos(p) * math.cos(r))


def roll_pitch_from_normal(n):
    roll = math.asin(max(-1.0, min(1.0, -n[1])))
    pitch = math.atan2(-n[0], n[2])
    return roll / DEG, pitch / DEG


def rotation_from_normal(n):
    """Zero-torsion rotation taking z to n (tilt about a horizontal axis).

    For the symmetric 3-RRS this is the ONLY orientation family the mechanism
    can reach (r12 == r21 constraint, see docs). Singularity-free at n = z.
    """
    nx, ny, c = n
    k = 1.0 / (1.0 + c)
    return ((c + ny * ny * k, -nx * ny * k, nx),
            (-nx * ny * k, c + nx * nx * k, ny),
            (-nx, -ny, c))


def parasitic_xy(g: dict, n):
    """Platform centre x, y forced by the three leg planes (closed form).

    Derived in the leg-0 frame (legs at 0/120/240 deg):
        x' = r_p (ny'^2 - nx'^2) / (2 (1 + nz)),   y' = r_p nx' ny' / (1 + nz)
    then rotated back by leg0_azimuth.
    """
    phi0 = g["leg0_azimuth"] * DEG
    c0, s0 = math.cos(phi0), math.sin(phi0)
    nxp = c0 * n[0] + s0 * n[1]          # rotate normal by -phi0
    nyp = -s0 * n[0] + c0 * n[1]
    k = g["platform_radius"] / (1.0 + n[2])
    xp = 0.5 * k * (nyp * nyp - nxp * nxp)
    yp = k * nxp * nyp
    return c0 * xp - s0 * yp, s0 * xp + c0 * yp


# --------------------------------------------------------------------------
# Single leg
# --------------------------------------------------------------------------

def crank_tip(g: dict, i: int, theta: float):
    """Crank-tip hinge centre C_i for crank angle theta [rad]."""
    u, _ = leg_axes(g, i)
    rho = g["base_radius"] - g["crank"] * math.cos(theta)
    z = g["shaft_height"] + g["crank"] * math.sin(theta)
    return (rho * u[0], rho * u[1], z)


def leg_ik(g: dict, i: int, ball):
    """Crank angle [rad] that puts rod top on `ball`, or None if unreachable.

    In the leg plane (rho radial, zeta up), S = (R_b, Z_b),
    C = S + a(-cos th, sin th), |P - C| = L  =>  A cos th + B sin th = K with
    A = R_b - rho_P, B = zeta_P - Z_b, K = (|P-S|^2 + a^2 - L^2) / (2a).
    """
    u, _ = leg_axes(g, i)
    rho = v_dot(ball, u)
    A = g["base_radius"] - rho
    B = ball[2] - g["shaft_height"]
    a, L = g["crank"], g["rod"]
    K = (A * A + B * B + a * a - L * L) / (2.0 * a)
    M = math.hypot(A, B)
    if M < 1e-9 or abs(K) > M:
        return None
    return math.atan2(B, A) + g["branch"] * math.acos(K / M)


def neutral_height(g: dict) -> float:
    """Ball-plane height when all cranks sit at neutral_crank."""
    th = g["neutral_crank"] * DEG
    rho_c = g["base_radius"] - g["crank"] * math.cos(th)
    z_c = g["shaft_height"] + g["crank"] * math.sin(th)
    dr = g["platform_radius"] - rho_c
    return z_c + math.sqrt(g["rod"] ** 2 - dr * dr)


# --------------------------------------------------------------------------
# Inverse kinematics of the whole platform
# --------------------------------------------------------------------------

def platform_pose(g: dict, heave_mm: float, roll_deg: float, pitch_deg: float,
                  pivot_height_mm: float = 0.0):
    """Pose (R, p) of the ball-plane frame for a heave/roll/pitch command.

    heave is measured from the neutral height. With pivot_height_mm = h > 0
    the tilt is made "about" a point h above the ball plane (e.g. the pilot's
    head) in the vertical sense: z is raised by h(1 - cos tilt) so that point
    keeps its height (x/y cannot be compensated -- no DOF for it).
    """
    n = normal_from_roll_pitch(roll_deg, pitch_deg)
    R = rotation_from_normal(n)
    x, y = parasitic_xy(g, n)
    z = g["neutral_height"] + heave_mm + pivot_height_mm * (1.0 - n[2])
    return R, (x, y, z)


def ball_positions(g: dict, R, p):
    out = []
    for i in range(3):
        u, _ = leg_axes(g, i)
        b = v_scale(u, g["platform_radius"])     # ball i in platform frame
        out.append(v_add(p, m_vec(R, b)))
    return out


def inverse_kinematics(g: dict, heave_mm: float, roll_deg: float, pitch_deg: float,
                       pivot_height_mm: float = 0.0):
    """Return crank angles [deg] (list of 3, None where unreachable) and pose."""
    R, p = platform_pose(g, heave_mm, roll_deg, pitch_deg, pivot_height_mm)
    balls = ball_positions(g, R, p)
    thetas = []
    for i in range(3):
        th = leg_ik(g, i, balls[i])
        thetas.append(None if th is None else th / DEG)
    return thetas, R, p, balls


# --------------------------------------------------------------------------
# Forward kinematics (encoder crank angles -> pose), Newton on the IK
# --------------------------------------------------------------------------

def jacobian(g: dict, q, h=1e-3, pivot_height_mm=0.0):
    """J[i][j] = d theta_i [deg] / d q_j, q = (heave mm, roll deg, pitch deg)."""
    J = [[0.0] * 3 for _ in range(3)]
    for j in range(3):
        qp, qm = list(q), list(q)
        qp[j] += h
        qm[j] -= h
        tp = inverse_kinematics(g, *qp, pivot_height_mm)[0]
        tm = inverse_kinematics(g, *qm, pivot_height_mm)[0]
        if None in tp or None in tm:
            return None
        for i in range(3):
            J[i][j] = (tp[i] - tm[i]) / (2.0 * h)
    return J


def solve3(A, b):
    """3x3 linear solve by Cramer's rule; None if singular."""
    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(A)
    if abs(d) < 1e-12:
        return None
    x = []
    for c in range(3):
        m = [list(r) for r in A]
        for r in range(3):
            m[r][c] = b[r]
        x.append(det(m) / d)
    return x


def forward_kinematics(g: dict, thetas_deg, q0=(0.0, 0.0, 0.0), iters=8, tol=1e-6):
    """Crank angles [deg] -> (heave, roll, pitch). Warm-start q0 with the last
    solution; converges in 2-3 iterations at 1 kHz."""
    q = list(q0)
    for _ in range(iters):
        t = inverse_kinematics(g, *q)[0]
        J = jacobian(g, q)
        if None in t or J is None:
            return None
        err = [thetas_deg[i] - t[i] for i in range(3)]
        dq = solve3(J, err)
        if dq is None:
            return None
        q = [q[i] + dq[i] for i in range(3)]
        if max(abs(e) for e in err) < tol:
            break
    return tuple(q)


# --------------------------------------------------------------------------
# Statics: rod forces, lateral leg loads and motor torques
# --------------------------------------------------------------------------

def solve_linear(A, b):
    """Gaussian elimination with partial pivoting (n x n)."""
    n = len(b)
    M = [list(A[r]) + [b[r]] for r in range(n)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[piv][c]) < 1e-12:
            return None
        M[c], M[piv] = M[piv], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            for k in range(c, n + 1):
                M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x


def leg_statics(g: dict, load: dict, heave_mm, roll_deg, pitch_deg,
                accel=(0.0, 0.0, 0.0), ang_accel=(0.0, 0.0, 0.0), pivot_height_mm=0.0):
    """Forces in each leg for gravity + optional platform acceleration.

    Each R-R-S leg can push on the platform only along its rod (axial f_a,
    driven by the motor) and perpendicular to its plane along t_i (lateral f_t,
    carried by rod bending, hinge and gearbox shaft). 6 unknowns, 6 equations.
    accel [m/s^2] linear acceleration of the CG, ang_accel [rad/s^2].
    Returns None if unreachable, else dict with per-leg lists.
    """
    thetas, R, p, balls = inverse_kinematics(g, heave_mm, roll_deg, pitch_deg, pivot_height_mm)
    if None in thetas:
        return None
    m = load["mass_kg"]
    cg_local = (load["cg_offset_x_mm"], load["cg_offset_y_mm"], load["cg_height_mm"])
    cg = v_scale(v_add(p, m_vec(R, cg_local)), 1e-3)                    # [m]
    F_ext = (-m * accel[0], -m * accel[1], -m * (G + accel[2]))          # gravity + d'Alembert
    I = load["inertia_kgm2"]
    M_ext = v_sub(v_cross(cg, F_ext), (I[0] * ang_accel[0], I[1] * ang_accel[1], I[2] * ang_accel[2]))
    f_sup = load.get("support_force_n", 0.0)
    if f_sup:
        sp = v_scale(v_add(p, m_vec(R, (0.0, 0.0, load.get("support_height_mm", 0.0)))), 1e-3)
        F_ext = v_add(F_ext, (0.0, 0.0, f_sup))
        M_ext = v_add(M_ext, v_cross(sp, (0.0, 0.0, f_sup)))

    cols, info = [], []
    for i in range(3):
        _, t = leg_axes(g, i)
        th = thetas[i] * DEG
        C = crank_tip(g, i, th)
        e = v_scale(v_sub(balls[i], C), 1.0 / v_norm(v_sub(balls[i], C)))
        P = v_scale(balls[i], 1e-3)
        info.append((th, C, e, t))
        cols.append((e, v_cross(P, e)))
    for i in range(3):
        t = info[i][3]
        P = v_scale(balls[i], 1e-3)
        cols.append((t, v_cross(P, t)))
    # A * f = -(F_ext, M_ext); columns: 3 axial then 3 lateral
    A = [[cols[c][0][r] for c in range(6)] for r in range(3)] + \
        [[cols[c][1][r] for c in range(6)] for r in range(3)]
    f = solve_linear(A, [-F_ext[0], -F_ext[1], -F_ext[2], -M_ext[0], -M_ext[1], -M_ext[2]])
    if f is None:
        return None
    out = {"thetas_deg": thetas, "rod_force_n": f[:3], "lateral_force_n": f[3:],
           "motor_torque_nm": [], "gear_torque_nm": [], "transmission_deg": []}
    eff = load["gear_ratio"] * load["gear_efficiency"]
    # Rotor (+ gearbox input) inertia: tau = J_rot * N * crank angular accel.
    # Crank accel from platform accel via the IK Jacobian (velocity terms ignored).
    tau_rotor = [0.0, 0.0, 0.0]
    j_rot = load.get("rotor_inertia_kgm2", 0.0) + load.get("gearbox_inertia_kgm2", 0.0)
    if j_rot and (any(accel) or any(ang_accel)):
        Jq = jacobian(g, (heave_mm, roll_deg, pitch_deg), pivot_height_mm=pivot_height_mm)
        qdd = (accel[2] * 1000.0, ang_accel[0] / DEG, -ang_accel[1] / DEG)  # mm/s2, deg/s2
        for i in range(3):
            thdd = sum(Jq[i][k] * qdd[k] for k in range(3)) * DEG            # rad/s2
            tau_rotor[i] = j_rot * load["gear_ratio"] * thdd
    for i in range(3):
        th, C, e, _ = info[i]
        u, _ = leg_axes(g, i)
        dC = v_add(v_scale(u, g["crank"] * math.sin(th)), (0.0, 0.0, g["crank"] * math.cos(th)))
        tau_gear = f[i] * v_dot(e, dC) * 1e-3                          # [Nm] at gearbox output
        out["gear_torque_nm"].append(tau_gear)
        out["motor_torque_nm"].append(tau_gear / eff + tau_rotor[i])
        S = (g["base_radius"] * u[0], g["base_radius"] * u[1], g["shaft_height"])
        out["transmission_deg"].append(v_angle(v_sub(C, S), v_sub(balls[i], C)) / DEG)
    return out


# --------------------------------------------------------------------------
# Limits and envelope
# --------------------------------------------------------------------------

def joint_angles(g: dict, heave_mm, roll_deg, pitch_deg, pivot_height_mm=0.0):
    """Per-leg diagnostics used for limit checks."""
    thetas, R, p, balls = inverse_kinematics(g, heave_mm, roll_deg, pitch_deg, pivot_height_mm)
    res = {"thetas_deg": thetas, "p": p, "transmission_deg": [None] * 3,
           "ball_clevis_deg": [None] * 3, "ball_cone_deg": [None] * 3,
           "yaw_deg": math.atan2(R[1][0], R[0][0]) / DEG}
    # neutral rod direction per leg, for cone angle
    thetas0, R0, p0, balls0 = inverse_kinematics(g, 0.0, 0.0, 0.0)
    for i in range(3):
        if thetas[i] is None:
            continue
        u, t = leg_axes(g, i)
        th = thetas[i] * DEG
        S = (g["base_radius"] * u[0], g["base_radius"] * u[1], g["shaft_height"])
        C = crank_tip(g, i, th)
        rod_dir = v_sub(balls[i], C)
        res["transmission_deg"][i] = v_angle(v_sub(C, S), rod_dir) / DEG
        # bolt parallel to motor shaft (clevis / fork): misalignment = angle(R t, t)
        res["ball_clevis_deg"][i] = v_angle(m_vec(R, t), t) / DEG
        # spherical / U-joint with axial swivel: rod direction relative to platform
        C0 = crank_tip(g, i, thetas0[i] * DEG)
        rod0 = v_sub(balls0[i], C0)
        # stud / housing axis fixed to the platform: along the neutral rod
        # ("rod") or perpendicular to the platform ("normal", usually better)
        stud = (0.0, 0.0, 1.0) if g.get("stud_axis", "rod") == "normal" else rod0
        res["ball_cone_deg"][i] = v_angle(rod_dir, m_vec(R, stud)) / DEG
        res.setdefault("ujoint_deg", [None] * 3)[i] = ujoint_angles(t, rod0, rod_dir, R)
    return res


def rot_axis(k, ang):
    """Rotation matrix about unit axis k by ang [rad] (Rodrigues)."""
    c, s, v = math.cos(ang), math.sin(ang), 1.0 - math.cos(ang)
    x, y, z = k
    return ((c + x * x * v, x * y * v - z * s, x * z * v + y * s),
            (y * x * v + z * s, c + y * y * v, y * z * v - x * s),
            (z * x * v - y * s, z * y * v + x * s, c + z * z * v))


def ujoint_angles(t, rod0, rod_dir, R):
    """Angles needed in a U-joint + rod swivel at the platform end.

    Rod frame (at neutral): x = t (U-axis 1, rod-fixed, parallel to the crank
    hinge), z = neutral rod direction, y = z x x (U-axis 2, platform-fixed,
    ~radial). The rod itself only rotates about t (angle d_alpha). The
    platform relative to the rod is written as Rz(psi) Rx(b1) Ry(b2):
    psi = swivel about the rod axis, b1/b2 = the two U-joint bend angles.
    Returns (b1, b2, psi) in degrees.
    """
    z = v_scale(rod0, 1.0 / v_norm(rod0))
    x = t
    y = v_cross(z, x)
    d_alpha = math.atan2(v_dot(t, v_cross(rod0, rod_dir)), v_dot(rod0, rod_dir))
    Rrod = rot_axis(t, d_alpha)
    # Rrel = Rrod^T R  (platform relative to rod, world axes at neutral)
    Rrel = tuple(tuple(sum(Rrod[k][r] * R[k][c] for k in range(3)) for c in range(3)) for r in range(3))
    F = (x, y, z)  # rows = rod-frame axes in world
    M = [[v_dot(F[r], m_vec(Rrel, F[c])) for c in range(3)] for r in range(3)]
    b1 = math.asin(max(-1.0, min(1.0, M[2][1])))
    b2 = math.atan2(-M[2][0], M[2][2])
    c1, s1, c2, s2 = math.cos(b1), math.sin(b1), math.cos(b2), math.sin(b2)
    N = ((c2, 0.0, s2), (s1 * s2, c1, -s1 * c2), (-c1 * s2, s1, c1 * c2))
    # Rz(psi) = M N^T
    m00 = sum(M[0][k] * N[0][k] for k in range(3))
    m10 = sum(M[1][k] * N[0][k] for k in range(3))
    psi = math.atan2(m10, m00)
    return b1 / DEG, b2 / DEG, psi / DEG


def check_pose(g: dict, load: dict | None, heave_mm, roll_deg, pitch_deg,
               pivot_height_mm=0.0, ball_mode="clevis", torque="peak"):
    """Return None if the pose is OK, else the name of the first violated limit."""
    d = joint_angles(g, heave_mm, roll_deg, pitch_deg, pivot_height_mm)
    for i in range(3):
        th = d["thetas_deg"][i]
        if th is None:
            return f"leg {i}: unreachable"
        if th < g["crank_min"] or th > g["crank_max"]:
            return f"leg {i}: crank limit ({th:.1f} deg)"
        mu = d["transmission_deg"][i]
        if mu < g["min_transmission"] or mu > 180.0 - g["min_transmission"]:
            return f"leg {i}: transmission angle ({mu:.1f} deg)"
        if ball_mode == "ujoint":
            # cardan: the yokes collide at a TOTAL bend angle (rod vs stud axis)
            ball = d["ball_cone_deg"][i]
        else:
            ball = d["ball_clevis_deg" if ball_mode == "clevis" else "ball_cone_deg"][i]
        if ball > g["max_ball_angle"]:
            return f"leg {i}: ball joint angle ({ball:.1f} deg)"
    if load is not None:
        s = leg_statics(g, load, heave_mm, roll_deg, pitch_deg, pivot_height_mm=pivot_height_mm)
        if s is None:
            return "statics singular"
        limit = load["motor_peak_torque_nm"] if torque == "peak" else load["motor_torque_nm"]
        for i in range(3):
            if abs(s["motor_torque_nm"][i]) > limit:
                return f"leg {i}: static motor torque {s['motor_torque_nm'][i]:.2f} Nm"
    return None


def max_tilt(g, load, direction_deg, heave_mm=0.0, hi=60.0, **kw):
    """Largest tilt [deg] along azimuth direction_deg in the roll/pitch plane
    (0 = +roll, 90 = +pitch) and the limit that stops it."""
    cr, sp = math.cos(direction_deg * DEG), math.sin(direction_deg * DEG)
    if check_pose(g, load, heave_mm, 0.0, 0.0, **kw):
        return 0.0, check_pose(g, load, heave_mm, 0.0, 0.0, **kw)
    lo, why = 0.0, "search bound"
    if check_pose(g, load, heave_mm, hi * cr, hi * sp, **kw) is None:
        return hi, why
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        r = check_pose(g, load, heave_mm, mid * cr, mid * sp, **kw)
        if r is None:
            lo = mid
        else:
            hi, why = mid, r
    return lo, why


def heave_range(g, load, **kw):
    out = []
    for sgn in (-1.0, 1.0):
        lo, hi, why = 0.0, 400.0, "search bound"
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            r = check_pose(g, load, sgn * mid, 0.0, 0.0, **kw)
            if r is None:
                lo = mid
            else:
                hi, why = mid, r
        out.append((sgn * lo, why))
    return out


def rate_limits(g, load, q=(0.0, 0.0, 0.0), rpm=None):
    """Max heave [mm/s], roll and pitch rate [deg/s] from gearbox output speed."""
    J = jacobian(g, q)
    rpm = load["motor_rpm"] if rpm is None else rpm
    w = rpm / load["gear_ratio"] * 6.0      # deg/s at gearbox output
    return [w / max(abs(J[i][j]) for i in range(3)) for j in range(3)]


# --------------------------------------------------------------------------
# Self-test and report
# --------------------------------------------------------------------------

def self_test(g: dict) -> None:
    worst_plane = worst_rod = worst_fk = 0.0
    for heave in (-30.0, 0.0, 25.0):
        for roll in (-15.0, 0.0, 12.0):
            for pitch in (-14.0, 0.0, 10.0):
                thetas, R, p, balls = inverse_kinematics(g, heave, roll, pitch)
                if None in thetas:
                    continue
                for i in range(3):
                    _, t = leg_axes(g, i)
                    worst_plane = max(worst_plane, abs(v_dot(balls[i], t)))
                    C = crank_tip(g, i, thetas[i] * DEG)
                    worst_rod = max(worst_rod, abs(v_norm(v_sub(balls[i], C)) - g["rod"]))
                q = forward_kinematics(g, thetas)
                if q is not None:
                    worst_fk = max(worst_fk, max(abs(a - b) for a, b in zip(q, (heave, roll, pitch))))
                # orthonormality
                for a in range(3):
                    for b in range(3):
                        dot = sum(R[k][a] * R[k][b] for k in range(3))
                        assert abs(dot - (1.0 if a == b else 0.0)) < 1e-12
    assert worst_plane < 1e-9, worst_plane
    assert worst_rod < 1e-9, worst_rod
    assert worst_fk < 1e-6, worst_fk
    print(f"self-test OK: leg-plane residual {worst_plane:.1e} mm, rod closure "
          f"{worst_rod:.1e} mm, FK round trip {worst_fk:.1e}")


def report(g: dict, load: dict, ball_mode="clevis", pivot=0.0) -> dict:
    print("\n=== geometry ===")
    for k in ("base_radius", "shaft_height", "crank", "rod", "platform_radius",
              "leg0_azimuth", "neutral_crank", "crank_min", "crank_max"):
        print(f"  {k:16s} {g[k]}")
    print(f"  neutral ball-plane height {g['neutral_height']:.1f} mm")
    kw = {"ball_mode": ball_mode, "pivot_height_mm": pivot}

    print("\n=== neutral statics (gravity only) ===")
    s = leg_statics(g, load, 0.0, 0.0, 0.0)
    for i in range(3):
        print(f"  leg {i}: rod {s['rod_force_n'][i]:7.0f} N  lateral {s['lateral_force_n'][i]:6.0f} N"
              f"  gearbox {s['gear_torque_nm'][i]:6.1f} Nm  motor {s['motor_torque_nm'][i]:5.2f} Nm"
              f"  transmission {s['transmission_deg'][i]:5.1f} deg")

    print("\n=== heave range (pure heave) ===")
    hr = heave_range(g, load, **kw)
    for v, why in hr:
        print(f"  {v:+7.1f} mm   limited by: {why}")

    print(f"\n=== tilt envelope at heave 0 (ball mode '{ball_mode}', peak torque) ===")
    env = {}
    for name, d in (("+roll", 0), ("+pitch", 90), ("-roll", 180), ("-pitch", 270),
                    ("diag 45", 45), ("diag 135", 135), ("diag 225", 225), ("diag 315", 315)):
        a, why = max_tilt(g, load, d, **kw)
        env[name] = a
        print(f"  {name:8s} {a:5.1f} deg   limited by: {why}")
    print("\n  same, geometry only (no torque check):")
    for name, d in (("+roll", 0), ("+pitch", 90), ("-roll", 180), ("-pitch", 270)):
        a, why = max_tilt(g, None, d, **kw)
        print(f"  {name:8s} {a:5.1f} deg   limited by: {why}")

    print("\n=== tilt vs heave (min over 8 directions, geometry only) ===")
    for h in (hr[0][0] * 0.75, hr[0][0] * 0.4, 0.0, hr[1][0] * 0.4, hr[1][0] * 0.75):
        worst = min(max_tilt(g, None, d, heave_mm=h, **kw)[0] for d in range(0, 360, 45))
        print(f"  heave {h:+6.1f} mm -> guaranteed tilt {worst:5.1f} deg")

    rl = rate_limits(g, load)
    print("\n=== speed limits at neutral (gearbox output %.0f rpm) ===" % (load["motor_rpm"] / load["gear_ratio"]))
    print(f"  heave {rl[0]:6.0f} mm/s   roll {rl[1]:5.0f} deg/s   pitch {rl[2]:5.0f} deg/s")
    rl = rate_limits(g, load, rpm=load["motor_max_rpm"])
    print(f"  at max motor speed {load['motor_max_rpm']:.0f} rpm: heave {rl[0]:6.0f} mm/s   roll {rl[1]:5.0f} deg/s   pitch {rl[2]:5.0f} deg/s")

    print("\n=== parasitic motion at 15 deg roll + 15 deg pitch ===")
    d = joint_angles(g, 0.0, 15.0, 15.0)
    print(f"  x {d['p'][0]:+.1f} mm  y {d['p'][1]:+.1f} mm  (yaw as Euler angle {d['yaw_deg']:+.2f} deg)")
    return env


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--preset", default="cad_v2", choices=sorted(PRESETS))
    ap.add_argument("--geometry", help="JSON file with geometry overrides")
    ap.add_argument("--ball-mode", default="cone", choices=("clevis", "cone", "ujoint"),
                    help="clevis: rod end, bolt || motor shaft; cone: spherical joint; ujoint: U-joint (axis 1 || hinge) + rod swivel")
    ap.add_argument("--pivot", type=float, default=0.0, help="heave compensation pivot height [mm]")
    ap.add_argument("--ik", nargs=3, type=float, metavar=("HEAVE", "ROLL", "PITCH"))
    ap.add_argument("--export-vectors", metavar="FILE",
                    help="write IK golden test vectors (for the C++ port) to a JSON file")
    args = ap.parse_args(argv)

    over = None
    if args.geometry:
        with open(args.geometry, encoding="utf-8") as fh:
            over = json.load(fh)
    g = make_geometry(over, args.preset)
    load = dict(DEFAULT_LOAD)
    if over and "load" in over:
        load.update(over["load"])

    if args.export_vectors:
        vectors = []
        for heave in (-40.0, -15.0, 0.0, 15.0, 40.0):
            for roll in (-20.0, -7.5, 0.0, 7.5, 20.0):
                for pitch in (-20.0, -7.5, 0.0, 7.5, 20.0):
                    thetas, _, p, _ = inverse_kinematics(g, heave, roll, pitch, args.pivot)
                    vectors.append({"q": [heave, roll, pitch], "thetas_deg": thetas, "p_mm": list(p),
                                    "limit": check_pose(g, None, heave, roll, pitch, args.pivot, args.ball_mode)})
        with open(args.export_vectors, "w", encoding="utf-8") as fh:
            json.dump({"geometry": g, "pivot_height_mm": args.pivot, "vectors": vectors}, fh, indent=1)
        print(f"wrote {len(vectors)} vectors to {args.export_vectors}")
        return 0

    if args.ik:
        thetas, R, p, _ = inverse_kinematics(g, *args.ik, pivot_height_mm=args.pivot)
        print("crank angles [deg]:", ["unreachable" if t is None else round(t, 3) for t in thetas])
        print("platform centre [mm]:", tuple(round(v, 2) for v in p))
        print("limit:", check_pose(g, load, *args.ik, pivot_height_mm=args.pivot, ball_mode=args.ball_mode) or "OK")
        return 0

    self_test(g)
    report(g, load, args.ball_mode, args.pivot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
