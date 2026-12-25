#!/usr/bin/env python3
"""Compare motor + PLF gearbox combinations against the rig's load cases (preset cad_v6).

    python python\\drive_selection.py [mass_kg] [cg_height_mm]

Motor torque = load / (ratio * eta) + (rotor + gearbox inertia) * ratio * crank acceleration, worst pose.
Gearbox data: PLF datasheet (rated, max 1.5x, emergency 2x); motor data: seller table.
"""
import sys

import rig_load_analysis as r
import tripod_kinematics as tk

ETA = 0.94
MOTORS = {  # rated Nm, peak Nm, rotor 1e-4 kg m2, rated rpm, max rpm
    "60 / 400 W": (1.27, 3.81, 0.52, 3000, 6000), "80 / 750 W": (2.39, 7.17, 1.48, 3000, 6000),
    "80 / 1 kW": (3.18, 9.54, 2.27, 3000, 6000), "110 / 1.5 kW": (5.0, 15.0, 6.3, 2000, 4000),
    "130 / 1.5 kW": (6.0, 18.0, 12.6, 2000, 4000)}
RATIOS = (15, 20, 25, 28, 30, 35, 40, 50, 70, 100)
GEARS = {  # inertia 1e-4 kg m2 (>= 50:1 the same or lower), radial N, rated input rpm, rated Nm per ratio
    "PLF080": (0.74, 400, 3500, (50, 90, 90, 90, 50, 90, 90, 90, 48, 22)),
    "PLF090": (1.49, 450, 3500, (96, 122, 122, 122, 96, 122, 122, 122, 95, 56)),
    "PLF120": (12.18, 1240, 3500, (161, 210, 210, 210, 161, 210, 210, 210, 170, 86))}


def load_points(g, load):
    """[(case, gearbox Nm, crank acceleration rad/s2)] for every pose, direction and leg."""
    ld = {**load, "gear_ratio": 1.0, "gear_efficiency": 1.0, "rotor_inertia_kgm2": 1.0, "gearbox_inertia_kgm2": 0.0}
    want = ("static", "+0.5 g heave", "tilt accel 3 rad/s2", "+0.5 g and tilt acc.")
    pts = []
    for pose, _ in r.poses(g):
        for name, acc in r.cases(ld):
            if name in want:
                for a, aa in acc:
                    s = tk.leg_statics(g, ld, *pose, accel=a, ang_accel=aa)
                    pts += [(name, T, m - T) for T, m in zip(s["gear_torque_nm"], s["motor_torque_nm"])]
    return pts


def main():
    g = tk.make_geometry({"leg0_azimuth": 180.0}, preset="cad_v6")
    load = dict(tk.DEFAULT_LOAD)
    load["mass_kg"] = float(sys.argv[1]) if len(sys.argv) > 1 else 100.0
    load["cg_height_mm"] = float(sys.argv[2]) if len(sys.argv) > 2 else 450.0
    pts = load_points(g, load)
    hold = max(abs(T) for n, T, _ in pts if n == "static")
    top = max(abs(T) for _, T, _ in pts)
    print(f"{load['mass_kg']:.0f} kg, CG {load['cg_height_mm']:.0f}: hold {hold:.0f} Nm, peak {top:.0f} Nm")
    v0 = 419.0 / 40.0                                            # heave mm/s per crank rpm at neutral
    for mn, (mr, mp, mj, rr, rx) in MOTORS.items():
        for gn, (gj, _, gin, rated) in GEARS.items():
            for i, T2 in zip(RATIOS, rated):
                J = (mj + gj) * 1e-4
                need = max(abs(T / (i * ETA) + J * i * a) for _, T, a in pts)
                h = hold / (i * ETA)
                if hold <= T2 and top <= 2.0 * T2 and h <= mr and need <= mp:
                    v = min(rr, gin) / i * v0
                    print(f"{mn:13}{gn} 1:{i:<4} gear {T2}/{1.5 * T2:.0f} (peak uses {100 * top / (1.5 * T2):3.0f} %)  "
                          f"hold {h:.2f}/{mr} ({100 * h / mr:3.0f} %)  peak {need:5.2f}/{mp} ({100 * need / mp:3.0f} %)  "
                          f"motor peak at output {mp * i * ETA:.0f} (emergency {2 * T2})  heave {v:.0f} mm/s")


if __name__ == "__main__":
    main()
