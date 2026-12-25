#!/usr/bin/env python3
"""Leg, shaft and gearbox loads of the 3-RRS rig (preset cad_v6) over the motion envelope.

    python python\\rig_load_analysis.py [mass_kg] [cg_height_mm]

Hand-calculation level: rigid parts, no friction, no FEM. Forces come from
tripod_kinematics.leg_statics; this script adds the loads on the lever shaft, i.e. what the
gearbox output bearing and the outer bearing see, and the envelope maxima per load case.
"""
from __future__ import annotations

import math
import sys

import tripod_kinematics as tk

G9 = 9.81
Y_GEAR, Y_OUT = -43.0, 31.4   # assumed gearbox bearing / outer bearing centre along the shaft [mm]


def shaft_loads(g, s, pose):
    """Per leg: torque, axial force and radial bearing reactions on the lever shaft."""
    _, _, _, balls = tk.inverse_kinematics(g, *pose)
    out = []
    for i in range(3):
        u, t = tk.leg_axes(g, i)
        S = (g["base_radius"] * u[0], g["base_radius"] * u[1], g["shaft_height"])
        C = tk.crank_tip(g, i, s["thetas_deg"][i] * tk.DEG)
        e = tk.v_sub(balls[i], C)
        e = tk.v_scale(e, 1 / tk.v_norm(e))
        F = tk.v_scale(tk.v_add(tk.v_scale(e, s["rod_force_n"][i]), tk.v_scale(t, s["lateral_force_n"][i])), -1)
        M = tk.v_cross(tk.v_sub(balls[i], S), F)                      # [N mm] about the lever centre
        axial, torque = tk.v_dot(F, t), tk.v_dot(M, t) / 1000
        Fr = tk.v_sub(F, tk.v_scale(t, axial))
        Mp = tk.v_sub(M, tk.v_scale(t, tk.v_dot(M, t)))
        # reactions Ro at +Y_OUT*t, Rg at Y_GEAR*t:  sum F = 0, sum M = 0 (worst of both shaft directions)
        best = (0, 0)
        for sg in (1, -1):
            tt = tk.v_scale(t, sg)
            L = Y_OUT - Y_GEAR
            c = tk.v_cross(tt, Mp)                                     # t x (t x R y) = -R y
            Ro = tk.v_scale(tk.v_add(tk.v_scale(Fr, Y_GEAR), c), 1 / L)
            Rg = tk.v_scale(tk.v_add(Fr, Ro), -1)
            best = max(best, (tk.v_norm(Rg), tk.v_norm(Ro)))
        out.append({"torque": torque, "axial": abs(axial), "Rg": best[0], "Ro": best[1]})
    return out


def poses(g, tilt_cap=None):
    for h in (-40.0, 0.0, 40.0):
        for d in range(0, 360, 15):
            lim, _ = tk.max_tilt(g, None, d, h, ball_mode="cone")
            lim = min(lim, tilt_cap) if tilt_cap else lim
            for f in (0.0, 0.5, 1.0):
                yield (h, f * lim * math.cos(d * tk.DEG), f * lim * math.sin(d * tk.DEG)), f * lim


def cases(load):
    """(name, [(CG acceleration m/s2, angular acceleration rad/s2), ...])"""
    h, al = load["cg_height_mm"] / 1000, 3.0                          # tilt cue 3 rad/s2 about the ball plane
    dirs = [(math.cos(a * tk.DEG), math.sin(a * tk.DEG)) for a in range(0, 360, 30)]
    yield "static", [((0, 0, 0), (0, 0, 0))]
    yield "+0.5 g heave", [((0, 0, 0.5 * G9), (0, 0, 0))]
    yield "tilt accel 3 rad/s2", [((al * s * h, -al * c * h, 0), (al * c, al * s, 0)) for c, s in dirs]
    yield "+0.5 g and tilt acc.", [((al * s * h, -al * c * h, 0.5 * G9), (al * c, al * s, 0)) for c, s in dirs]
    yield "3 m/s2 horizontal", [((3 * c, 3 * s, 0), (0, 0, 0)) for c, s in dirs]
    yield "+0.5 g and 3 m/s2", [((3 * c, 3 * s, 0.5 * G9), (0, 0, 0)) for c, s in dirs]


def envelope(g, load, tilt_cap=None):
    pp = list(poses(g, tilt_cap))
    for name, acc in cases(load):
        m = dict.fromkeys(("rod+", "rod-", "lat", "T", "Tm", "Rg", "Ro"), 0.0)
        for pose, _ in pp:
            for a, aa in acc:
                s = tk.leg_statics(g, load, *pose, accel=a, ang_accel=aa)
                sh = shaft_loads(g, s, pose)
                m["rod+"] = max(m["rod+"], *s["rod_force_n"])
                m["rod-"] = min(m["rod-"], *s["rod_force_n"])
                m["lat"] = max(m["lat"], *(abs(x) for x in s["lateral_force_n"]))
                m["T"] = max(m["T"], *(abs(x) for x in s["gear_torque_nm"]))
                m["Tm"] = max(m["Tm"], *(abs(x) for x in s["motor_torque_nm"]))
                m["Rg"] = max(m["Rg"], *(x["Rg"] for x in sh))
                m["Ro"] = max(m["Ro"], *(x["Ro"] for x in sh))
        yield name, m


def tilt_for_torque(g, load, limit):
    """Largest tilt that keeps every gearbox torque below limit in all directions (heave 0, static)."""
    worst = 99.0
    for d in range(0, 360, 15):
        a = 0.0
        while a < 20:
            s = tk.leg_statics(g, load, 0, a * math.cos(d * tk.DEG), a * math.sin(d * tk.DEG))
            if max(abs(x) for x in s["gear_torque_nm"]) > limit:
                break
            a += 0.1
        worst = min(worst, a)
    return worst


def main():
    g = tk.make_geometry({"leg0_azimuth": 180.0}, preset="cad_v6")
    load = dict(tk.DEFAULT_LOAD)
    load["mass_kg"] = float(sys.argv[1]) if len(sys.argv) > 1 else 100.0
    load["cg_height_mm"] = float(sys.argv[2]) if len(sys.argv) > 2 else 450.0
    print(f"mass {load['mass_kg']} kg, CG {load['cg_height_mm']} mm above the balls, spring "
          f"{load['support_force_n']} N, 1:{load['gear_ratio']:.0f}, eta {load['gear_efficiency']}")
    for label, ld in (("neutral", load), ("neutral, no spring", {**load, "support_force_n": 0.0})):
        s = tk.leg_statics(g, ld, 0, 0, 0)
        sh = shaft_loads(g, s, (0, 0, 0))
        print(f"{label}: rod {s['rod_force_n'][0]:.0f} N, gearbox {s['gear_torque_nm'][0]:.1f} Nm, motor "
              f"{s['motor_torque_nm'][0]:.2f} Nm, gearbox radial {sh[0]['Rg']:.0f} N, outer {sh[0]['Ro']:.0f} N, "
              f"check torque {sh[0]['torque']:.1f}")
    for cap in (10.0, None):
        print(f"\nheave -40..40, all tilt directions up to {cap or 'the mechanical limit'}")
        print(f"{'case':22}{'rod max':>9}{'rod min':>9}{'lateral':>9}{'gear Nm':>9}{'motor Nm':>9}{'R gear':>8}{'R outer':>8}")
        for n, m in envelope(g, load, cap):
            print(f"{n:22}{m['rod+']:9.0f}{m['rod-']:9.0f}{m['lat']:9.0f}{m['T']:9.1f}{m['Tm']:9.2f}{m['Rg']:8.0f}{m['Ro']:8.0f}")
    lims = [tk.max_tilt(g, None, d, 0.0, ball_mode="cone")[0] for d in range(0, 360, 15)]
    print(f"\nmechanical tilt limit at heave 0: {min(lims):.1f}..{max(lims):.1f} deg")
    for lim in (16, 24, 32, 95, 108):
        print(f"static tilt possible with a gearbox limit of {lim} Nm: {tilt_for_torque(g, load, lim):.1f} deg")
    for tm in (1.27, 3.81):
        T = tm * load["gear_ratio"] * load["gear_efficiency"]
        k = s["gear_torque_nm"][0] / s["rod_force_n"][0]
        print(f"motor {tm} Nm -> gearbox output {T:.0f} Nm -> rod force at neutral {T / k:.0f} N")


if __name__ == "__main__":
    main()
