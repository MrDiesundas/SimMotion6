#!/usr/bin/env python3
"""Build the two-stage 1:100 cycloidal reducer for the 60 mm / 400 W servo in SolidCraft (headless).

    python python\\cad_cycloidal_reducer.py            parts + assembly
    python python\\cad_cycloidal_reducer.py parts      parts only
    python python\\cad_cycloidal_reducer.py assembly   assembly only (parts must exist)
    python python\\cad_cycloidal_reducer.py exploded   Cycloidal_100_exploded.sc from the saved assembly

Writes one .sc per part and Cycloidal_100_cpl.sc (linked) to cad\\cycloidal_reducer_100\\.
All z values below are assembly heights: z = 0 is the motor mounting face, the shaft points to +z.
Two stages in series, each 10 lobes in 11 fixed ring pins: (-1/10) * (-1/10) = +1/100.
"""
from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from solidcraft_live import SolidCraftLive, find_cli  # noqa: E402

CAD = Path(__file__).resolve().parent.parent / "cad"
OUT = CAD / "cycloidal_reducer_100"
MOTOR = CAD / "ServorMotor_60mm_400W.sc"
ASSEMBLY = "Cycloidal_100_cpl"

# --- gear data -----------------------------------------------------------------------------------
LOBES, RING_PINS = 10, 11
R_RING, R_PIN, ECC = 50.0, 5.0, 2.5     # ring pin circle radius, pin radius, eccentricity
GAP = 0.03                              # running clearance on the disc flanks (radial offset)
N_OUT, R_OUT = 8, 31.0                  # output pins (r 5) and their circle radius
OUT_GAP = 0.03                          # radial clearance output pin / disc hole
R_JOURNAL, R_BORE, T_DISC = 15.0, 17.5, 13.0    # needle cage K30x35x13
R_SCREW, N_SCREW = 61.5, 8              # housing screws M5
Z_DISC = {1: (12.5, 26.5), 2: (64.5, 78.5)}     # bottom faces of disc A, B of each stage
STEEL, ALU = "Steel", "Aluminum"


class Headless(SolidCraftLive):
    def __init__(self):
        self.proc = subprocess.Popen([find_cli(), "mcp", "--headless", "--allow-path", str(CAD)],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, text=True, encoding="utf-8", bufsize=1)
        self._id = 0
        self.request("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                                    "clientInfo": {"name": "reducer", "version": "1"}})
        self._send({"jsonrpc": "2.0", "method": "notifications/initialized"})

    def cmd(self, command: str, **params):
        try:
            return self.tool("execute", {"command": command, "params": params})
        except RuntimeError as exc:
            raise RuntimeError(f"{command} {json.dumps(params)[:300]}\n   {exc}") from exc


def polar(r, deg):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


def disc_profile(n=240):
    """Points of the cycloidal disc (disc centre = origin, a valley at angle 0)."""
    t = np.linspace(0, 2 * math.pi * LOBES, n, endpoint=False)
    a, r = t / LOBES, R_PIN + GAP
    X, Y = R_RING - ECC * np.cos(t), -ECC * np.sin(t)              # pin centre seen from the disc
    dX, dY = ECC * np.sin(t) - Y / LOBES, -ECC * np.cos(t) + X / LOBES
    s = np.hypot(dX, dY)
    X, Y = X - r * dY / s, Y + r * dX / s                          # inward normal
    return np.column_stack([X * np.cos(a) - Y * np.sin(a), X * np.sin(a) + Y * np.cos(a)])


class Part:
    """One part file; z0 is the assembly height that becomes z = 0 of the part."""

    def __init__(self, sc, name, z0=0.0, material=STEEL, color="#9aa3ad"):
        self.sc, self.name, self.z0, self.material, self.color = sc, name, z0, material, color
        self.n = 0
        sc.cmd("file.new", name=name)

    def __enter__(self):
        return self

    def rev(self, rz, op="new", body=None, feature=None):
        """Revolve a closed (r, z) polygon about Z."""
        self.n += 1
        sk = f"Profile{self.n}"
        self.sc.cmd("sketch.create", plane="XZ", name=sk)
        self.sc.cmd("sketch.line", points=[[r, -(z - self.z0)] for r, z in rz], closed=True)
        self.sc.cmd("sketch.finish")
        self.sc.cmd("solid.revolve", sketch=sk, axis="Z", operation=op,
                    **({"body_name": body or self.name} if op == "new" else {}),
                    **({"name": feature} if feature else {}))

    def cyl(self, x, y, z1, z2, r, op="cut", body=None, feature=None):
        self.sc.cmd("solid.cylinder", radius=r, height=z2 - z1, base=[x, y, z1 - self.z0], operation=op,
                    **({"body_name": body or self.name} if op == "new" else {}),
                    **({"name": feature} if feature else {}))
        return feature

    def ring_of(self, count, r_circle, z1, z2, r, feature, start=0.0):
        """count holes on a circle."""
        self.cyl(*polar(r_circle, start), z1, z2, r, feature=feature)
        self.sc.cmd("solid.pattern.circular", features=[feature], axis="Z", count=count, name=feature + "_pattern")

    def tapped(self, x, y, z, depth, thread, down, feature):
        self.sc.cmd("solid.hole", position=[x, y, z - self.z0], direction=[0, 0, -1 if down else 1],
                    thread=thread, depth=depth, thread_depth=depth - 1, name=feature)

    def tapped_ring(self, count, r_circle, z, depth, thread, down, feature, start=0.0):
        self.tapped(*polar(r_circle, start), z, depth, thread, down, feature)
        self.sc.cmd("solid.pattern.circular", features=[feature], axis="Z", count=count, name=feature + "_pattern")

    def box(self, x1, x2, y1, y2, z1, z2, op="cut", feature=None):
        self.sc.cmd("solid.box", corner=[x1, y1, z1 - self.z0], length=x2 - x1, width=y2 - y1, height=z2 - z1,
                    operation=op, **({"body_name": self.name} if op == "new" else {}),
                    **({"name": feature} if feature else {}))

    def __exit__(self, kind, *_):
        if kind:
            return
        m = self.sc.tool("measure", {})
        names = [b["name"] for b in m["bodies"]]
        self.sc.cmd("material.assign", bodies=names, material=self.material)
        self.sc.cmd("appearance.assign", bodies=names, color=self.color)
        self.sc.cmd("file.save", path=str(OUT / f"{self.name}.sc"), overwrite=True)
        d = self.sc.tool("inspect_design", {"measure": False, "sketches": False})
        bad = [(f["name"], f["error"] or f["warning"]) for f in d["timeline"] if f["error"] or f["warning"]]
        lo = [min(b["bbox"]["min"][i] for b in m["bodies"]) for i in range(3)]
        hi = [max(b["bbox"]["max"][i] for b in m["bodies"]) for i in range(3)]
        mass = sum(b["volume_mm3"] or 0 for b in m["bodies"]) * (2.7e-6 if self.material == ALU else 7.85e-6)
        print(f"{self.name:28} bodies {len(names):2}  size {hi[0]-lo[0]:6.1f} x {hi[1]-lo[1]:6.1f} x {hi[2]-lo[2]:5.1f}"
              f"  {mass:5.2f} kg  {'PROBLEMS ' + str(bad) if bad else 'ok'}")


# --- parts ---------------------------------------------------------------------------------------
def ball_bearing(sc, name, d, D, B, balls):
    t = (D - d) / 2
    with Part(sc, name, color="#c9ced6") as p:
        a, b, c = d / 2, D / 2, 0.3
        i, o = a + 0.28 * t, b - 0.28 * t
        p.rev([(a, c), (a + c, 0), (i, 0), (i, B), (a + c, B), (a, B - c)], body="inner_ring")
        p.rev([(o, 0), (b - c, 0), (b, c), (b, B - c), (b - c, B), (o, B)], body="outer_ring")
        r = (o - i) / 2 - 0.01
        sc.cmd("solid.sphere", radius=r, center=[(o + i) / 2, 0, B / 2], operation="new", body_name="ball")
        sc.cmd("solid.pattern.circular", bodies=["ball"], axis="Z", count=balls)


def dowel(sc, name, d, L):
    with Part(sc, name, color="#d8dce2") as p:
        r, c = d / 2, 0.5
        p.rev([(0, 0), (r - c, 0), (r, c), (r, L - c), (r - c, L), (0, L)])


def cap_screw(sc, d, L, dk):
    """ISO 4762 screw, z = 0 under the head, head up, shank down."""
    with Part(sc, f"screw_M{d}x{L}_ISO4762", color="#3a3f47") as p:
        r = d / 2 - 0.05 * d - 0.05         # shank drawn slightly under nominal: no thread overlap
        r = min(r, {4: 1.6, 5: 2.05}[d])    # core diameter, so the tapped hole stays clear
        p.rev([(0, -L), (r - 0.4, -L), (r, -L + 0.4), (r, 0), (dk / 2, 0), (dk / 2, d - 0.3),
               (dk / 2 - 0.3, d), (0, d)])
        s = {4: 3.0, 5: 4.0}[d] / math.sqrt(3)
        sc.cmd("sketch.create", plane="XY", offset=str(d), name="Hex")
        sc.cmd("sketch.line", points=[list(polar(s, 60 * k)) for k in range(6)], closed=True)
        sc.cmd("sketch.finish")
        sc.cmd("solid.extrude", sketch="Hex", distance=d * 0.5, direction="negative", operation="cut", name="Hex_socket")


def key(sc, name, b, h, L):
    with Part(sc, name, color="#b98a3a") as p:
        p.box(-b / 2, b / 2, 0, h, 0, L, op="new")


def eccentric(sc, name, z1, z2, bore, key_top, stage, blind=None):
    """Double eccentric sleeve: journals at +x (disc A) and -x (disc B), keyway at +y."""
    a, b = Z_DISC[stage]
    with Part(sc, name, z0=z1, color="#c46a2d") as p:
        p.cyl(0, 0, z1, z2, 12.0, op="new", feature="Hub")
        p.cyl(ECC, 0, a, a + T_DISC + 0.1, R_JOURNAL, op="join", feature="Journal_A")
        p.cyl(-ECC, 0, b - 0.1, b + T_DISC, R_JOURNAL, op="join", feature="Journal_B")
        p.cyl(0, 0, a + T_DISC + 0.1, b - 0.1, 16.5, op="join", feature="Shoulder")
        top = blind if blind else z2
        p.cyl(0, 0, z1, top, bore / 2, feature="Shaft_bore")
        p.box(-2.5, 2.5, 0, key_top, z1, top, feature="Keyway_5")
        if blind:
            p.cyl(0, 0, blind, z2, 2.25, feature="Screw_hole_M4")
            p.cyl(0, 0, blind + 5, z2, 4.0, feature="Screw_head_M4")


def build_parts(sc):
    OUT.mkdir(exist_ok=True)
    ring_bore = R_RING + 0.5
    with Part(sc, "motor_flange", 0, ALU, "#4d6f96") as p:
        p.rev([(25.0, 0), (67, 0), (68, 1), (68, 10), (56.5, 10), (56.5, 12), (15, 12), (15, 3.5), (25.0, 3.5)])
        p.ring_of(N_SCREW, R_SCREW, 0, 10, 2.75, "Housing_screw_hole", 22.5)
        p.ring_of(N_SCREW, R_SCREW, 0, 5.5, 4.75, "Housing_screw_head", 22.5)
        p.tapped_ring(4, 35.0, 0, 11, "M5", False, "Motor_thread_M5", 45)
    with Part(sc, "ring_housing", 10, ALU, "#7f97b2") as p:
        p.rev([(56.55, 10), (68, 10), (68, 94), (56.55, 94), (56.55, 92), (ring_bore, 92), (ring_bore, 64),
               (50, 64), (50, 52), (43.5, 52), (43.5, 40), (ring_bore, 40), (ring_bore, 12), (56.55, 12)])
        p.ring_of(RING_PINS, R_RING, 12, 40, R_PIN + 0.01, "Ring_pin_seat_stage1")
        p.ring_of(RING_PINS, R_RING, 64, 92, R_PIN + 0.01, "Ring_pin_seat_stage2")
        p.tapped_ring(N_SCREW, R_SCREW, 10, 14, "M5", False, "Thread_motor_side_M5", 22.5)
        p.tapped_ring(N_SCREW, R_SCREW, 94, 16, "M5", True, "Thread_output_side_M5", 22.5)
    with Part(sc, "output_cover", 92, ALU, "#4d6f96") as p:
        p.rev([(50, 92), (56.5, 92), (56.5, 94), (80, 94), (80, 105), (79, 106), (45, 106), (45, 104), (50, 104)])
        p.ring_of(N_SCREW, R_SCREW, 94, 106, 2.75, "Housing_screw_hole", 22.5)
        p.ring_of(N_SCREW, R_SCREW, 100.5, 106, 4.75, "Housing_screw_head", 22.5)
        p.ring_of(8, 74.0, 94, 106, 3.3, "Mounting_hole_M6")
    with Part(sc, "cycloid_disc", 0, STEEL, "#d9b23c") as p:
        pts = disc_profile()
        sc.cmd("sketch.create", plane="XY", name="Cycloid")
        sc.cmd("sketch.spline.fit_point", points=[[float(x), float(y)] for x, y in pts], periodic=True)
        sc.cmd("sketch.finish")
        sc.cmd("solid.extrude", sketch="Cycloid", distance=T_DISC, operation="new", body_name=p.name, name="Disc")
        p.cyl(0, 0, 0, T_DISC, R_BORE, feature="Bearing_bore")
        p.ring_of(N_OUT, R_OUT, 0, T_DISC, R_PIN + ECC + OUT_GAP, "Output_pin_hole")
    eccentric(sc, "eccentric_stage1", 5.0, 39.5, 14.0, 9.3, 1, blind=30.0)
    eccentric(sc, "eccentric_stage2", 62.5, 93.0, 16.0, 10.3, 2)
    with Part(sc, "intermediate_shaft", 40, STEEL, "#8d6bb0") as p:
        p.rev([(0, 40), (39, 40), (40, 41), (40, 49), (39, 50), (12, 50), (12, 52), (10, 52), (10, 62.5), (8, 62.5),
               (8, 92.9), (7.5, 92.9), (7.5, 101.2), (7, 101.7), (0, 101.7)])
        p.tapped(0, 0, 101.7, 15, "M5", True, "End_screw_thread_M5")
        p.ring_of(N_OUT, R_OUT, 40, 49, R_PIN, "Output_pin_seat")
        p.box(-2.5, 2.5, 5, 9, 66, 91, feature="Keyway_5")
    with Part(sc, "output_support_plate", 51, STEEL, "#5f9e6e") as p:
        p.rev([(18.5, 51), (39.5, 51), (40, 51.5), (40, 62), (42, 62), (42, 64), (15, 64), (15, 61), (18.5, 61)])
        p.ring_of(N_OUT, R_OUT, 53, 64, R_PIN, "Output_pin_seat")
    with Part(sc, "output_flange", 92, STEEL, "#5f9e6e") as p:
        p.rev([(16, 92), (42, 92), (42, 94), (40, 94), (40, 104), (39.5, 104), (39.5, 108.5), (39, 109), (15, 109),
               (15, 106), (12, 106), (12, 102), (16, 102)])
        p.ring_of(N_OUT, R_OUT, 92, 103, R_PIN, "Output_pin_seat")
        p.tapped_ring(8, R_OUT, 109, 12, "M6", True, "Load_thread_M6", 22.5)
    ball_bearing(sc, "bearing_61816_80x100x10", 80, 100, 10, 30)
    ball_bearing(sc, "bearing_61904_20x37x9", 20, 37, 9, 11)
    ball_bearing(sc, "bearing_6002_15x32x9", 15, 32, 9, 9)
    with Part(sc, "needle_cage_K30x35x13", 0, STEEL, "#c9ced6") as p:
        n = 20
        p.rev([(15.6, 0.1), (16.9, 0.1), (16.9, 12.9), (15.6, 12.9)], body="cage")
        p.ring_of(n, 16.25, 1.5, 11.5, 1.35, "Pocket")
        p.cyl(16.25, 0, 1.6, 11.4, 1.24, op="new", body="needle")
        sc.cmd("solid.pattern.circular", bodies=["needle"], axis="Z", count=n)
    dowel(sc, "ring_pin_10x28", 10, 28)
    dowel(sc, "output_pin_10x36", 10, 36)
    dowel(sc, "output_pin_10x50", 10, 50)
    key(sc, "key_5x5x20", 5, 5, 20)
    key(sc, "key_5x5x25", 5, 5, 25)
    # clamps the 6002 inner ring and eccentric 2 on the intermediate shaft
    with Part(sc, "shaft_end_washer", 0, STEEL, "#b98a3a") as p:
        p.rev([(2.75, 0), (9.5, 0), (9.5, 2.7), (9.2, 3), (5.2, 3), (2.75, 0.55)])
    with Part(sc, "screw_M5x16_ISO10642", 0, STEEL, "#3a3f47") as p:      # z = 0: top of the head
        p.rev([(0, -16), (1.65, -16), (2.05, -15.6), (2.05, -2.95), (4.9, -0.1), (4.9, 0), (0, 0)])
        s3 = 3.0 / math.sqrt(3)
        sc.cmd("sketch.create", plane="XY", name="Hex")
        sc.cmd("sketch.line", points=[list(polar(s3, 60 * k)) for k in range(6)], closed=True)
        sc.cmd("sketch.finish")
        sc.cmd("solid.extrude", sketch="Hex", distance=1.9, direction="negative", operation="cut", name="Hex_socket")
    cap_screw(sc, 4, 16, 7)
    cap_screw(sc, 5, 16, 8.5)
    cap_screw(sc, 5, 20, 8.5)


# --- assembly ------------------------------------------------------------------------------------
def build_assembly(sc):
    sc.cmd("file.new", name=ASSEMBLY)
    sc.cmd("file.save", path=str(OUT / f"{ASSEMBLY}.sc"), overwrite=True)     # links become relative
    groups: dict[str, list] = {k: [] for k in ("fixed", "input", "inter", "output", "d1A", "d1B", "d2A", "d2B")}
    occ_name = {}

    def put(group, part, x=0.0, y=0.0, z=0.0, turn=0.0, flip=False, structure=False, path=None):
        """turn [deg] about Z; flip: upside down (about X)."""
        c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        m = ([c, s, 0, x, s, -c, 0, y, 0, 0, -1, z] if flip else [c, -s, 0, x, s, c, 0, y, 0, 0, 1, z])
        r = sc.cmd("component.insert_design", path=str(path or OUT / f"{part}.sc"), matrix=m, reuse=True,
                   **({"structure": True} if structure else {}))
        groups[group].append(r["occurrence"])
        return r["occurrence"]

    put("fixed", "motor", structure=True, path=MOTOR)
    put("fixed", "motor_flange")
    housing = put("fixed", "ring_housing", z=10)
    put("fixed", "output_cover", z=92)
    for z in (12, 64):
        for k in range(RING_PINS):
            put("fixed", "ring_pin_10x28", *polar(R_RING, 360 * k / RING_PINS), z)
    put("fixed", "bearing_61816_80x100x10", z=52)
    put("fixed", "bearing_61816_80x100x10", z=94)
    for k in range(N_SCREW):
        a = 22.5 + 45 * k
        put("fixed", "screw_M5x16_ISO4762", *polar(R_SCREW, a), 5.5, flip=True)
        put("fixed", "screw_M5x20_ISO4762", *polar(R_SCREW, a), 100.5)
    for k in range(4):
        put("fixed", "screw_M5x16_ISO4762", *polar(35, 45 + 90 * k), -7, flip=True)

    ecc1 = put("input", "eccentric_stage1", z=5)
    put("input", "key_5x5x20", y=4, z=10)
    put("input", "screw_M4x16_ISO4762", z=35)
    inter = put("inter", "intermediate_shaft", z=40)
    put("inter", "eccentric_stage2", z=62.5)
    put("inter", "key_5x5x25", y=5, z=66)
    put("inter", "shaft_end_washer", z=102)
    put("inter", "screw_M5x16_ISO10642", z=105)
    out = put("output", "output_flange", z=92)
    put("output", "output_support_plate", z=51)
    put("output", "bearing_61904_20x37x9", z=52)
    put("output", "bearing_6002_15x32x9", z=93)
    for k in range(N_OUT):
        put("inter", "output_pin_10x36", *polar(R_OUT, 45 * k), 13)
        put("output", "output_pin_10x50", *polar(R_OUT, 45 * k), 53)
    discs = {}
    for stage in (1, 2):
        for side, x, turn, z in (("A", ECC, 0, Z_DISC[stage][0]), ("B", -ECC, 90, Z_DISC[stage][1])):
            g = f"d{stage}{side}"
            discs[g] = put(g, "cycloid_disc", x, 0, z, turn)
            put("input" if stage == 1 else "inter", "needle_cage_K30x35x13", x, 0, z)

    for o in groups["fixed"]:
        sc.cmd("occurrence.ground", occurrence=o, grounded=True)
    for g in ("input", "inter", "output"):
        sc.cmd("joint.rigid_group", occurrences=groups[g])

    def revolute(name, a, b, x, z):
        f = {"point": [x, 0, z], "z": [0, 0, 1], "x": [1, 0, 0]}
        sc.cmd("joint.create", type="revolute", name=name, flip=True, a={"occurrence": a, **f},
               b={"occurrence": b, **f}, quiet=True)

    revolute("Input", housing, ecc1, 0, 20)
    revolute("Intermediate", housing, inter, 0, 45)
    revolute("Output", housing, out, 0, 100)
    ecc2 = groups["inter"][1]
    for g, o in discs.items():
        stage, x = int(g[1]), ECC if g[2] == "A" else -ECC
        revolute(f"Disc_{g[1:]}", ecc1 if stage == 1 else ecc2, o, x, Z_DISC[stage][0 if g[2] == "A" else 1])
    # angles as multiples of the input angle (disc angles are relative to their eccentric)
    for name, ratio in (("Intermediate", -0.1), ("Output", 0.01), ("Disc_1A", -1.1), ("Disc_1B", -1.1),
                        ("Disc_2A", 0.11), ("Disc_2B", 0.11)):
        sc.cmd("joint.motion_link", a="Input", b=name, ratio=ratio, quiet=True)
    sc.cmd("file.save", path=str(OUT / f"{ASSEMBLY}.sc"), overwrite=True)
    j = sc.cmd("joint.list")
    print(ASSEMBLY, "joints", len(j["joints"]), "links", len(j["links"]), "errors", j["errors"], "conflicts",
          j["conflicts"], "| occurrences", sum(map(len, groups.values())))


# --- exploded view -------------------------------------------------------------------------------
# bottom to top: (part, z of its origin in the assembly, or None for every one, lowest z, highest z, side shift y)
LAYERS = [
    [("ServorMotor", None, -124.8, 30, 0)],
    [("screw_M5x16_ISO4762", -7, -12, 9, 0), ("screw_M5x16_ISO4762", 5.5, 0.5, 21.5, 0)],
    [("motor_flange", None, 0, 12, 0)],
    [("ring_pin_10x28", 12, 12, 40, 0)],
    [("needle_cage", 12.5, 12.5, 25.5, 0)], [("cycloid_disc", 12.5, 12.5, 25.5, 0)],
    [("eccentric_stage1", None, 5, 39.5, 0), ("key_5x5x20", None, 10, 30, 32)],
    [("cycloid_disc", 26.5, 26.5, 39.5, 0)], [("needle_cage", 26.5, 26.5, 39.5, 0)],
    [("screw_M4x16", None, 19, 39, 0)],
    [("output_pin_10x36", None, 13, 49, 0)],
    [("intermediate_shaft", None, 40, 101.7, 0), ("key_5x5x25", None, 66, 91, 32)],
    [("ring_housing", None, 10, 94, 0)],
    [("bearing_61816", 52, 52, 62, 0)], [("bearing_61904", None, 52, 61, 0)],
    [("output_support_plate", None, 51, 64, 0)],
    [("ring_pin_10x28", 64, 64, 92, 0)],
    [("needle_cage", 64.5, 64.5, 77.5, 0)], [("cycloid_disc", 64.5, 64.5, 77.5, 0)],
    [("eccentric_stage2", None, 62.5, 93, 0)],
    [("cycloid_disc", 78.5, 78.5, 91.5, 0)], [("needle_cage", 78.5, 78.5, 91.5, 0)],
    [("bearing_6002", None, 93, 102, 0)],
    [("output_pin_10x50", None, 53, 103, 0)],
    [("output_flange", None, 92, 109, 0)],
    [("shaft_end_washer", None, 102, 105, 0)], [("screw_M5x16_ISO10642", None, 89, 105, 0)],
    [("bearing_61816", 94, 94, 104, 0)],
    [("output_cover", None, 92, 106, 0)],
    [("screw_M5x20", None, 80.5, 105.5, 0)],
]


def build_exploded(sc, gap=20.0):
    """Cycloidal_100_exploded.sc: the assembly plus the saved exploded view 'Exploded', a .png and a .gif of it."""
    sc.tool("open", {"path": str(OUT / f"{ASSEMBLY}.sc")})
    sc.cmd("joint.drive", joint="Input", value=0, quiet=True)
    occ = sc.cmd("component.list")["components"][0]["children"]
    used, moves, z = set(), [], 0.0
    shift = {}
    for i, layer in enumerate(LAYERS):
        lo, hi = min(e[2] for e in layer), max(e[3] for e in layer)
        shift[i] = z - lo
        z += hi - lo + gap
    home = next(shift[i] for i, la in enumerate(LAYERS) if la[0][0] == "ring_housing")   # housing stays put
    for i, layer in enumerate(LAYERS):
        for name, z0, _, _, y in layer:
            hit = [o for o in occ if o["name"].startswith(name) and (z0 is None or abs(o["transform"][3][2] - z0) < 0.01)]
            if not hit:
                raise RuntimeError(f"exploded view: no part {name} at z {z0}")
            for o in hit:
                if o["id"] in used:
                    raise RuntimeError(f"exploded view: {o['name']} is in two layers")
                used.add(o["id"])
                if name != "ring_housing":
                    moves.append({"occurrence": o["id"], "translate": [0, y, round(shift[i] - home, 3)]})
    left = [o["name"] for o in occ if o["id"] not in used]
    if left:
        raise RuntimeError(f"exploded view: not placed: {left}")
    sc.cmd("explode.create", name="Exploded", moves=moves)
    sc.cmd("explode.show", view="Exploded")
    length = z - gap
    mid = length / 2 - home
    cam = {"target": [0, 0, mid], "yaw": math.radians(-40), "pitch": math.radians(22),
           "roll": math.radians(90), "distance": 4500.0, "fov": math.radians(7.2)}
    sc.cmd("view.save", name="Exploded_side", camera=cam)
    sc.cmd("file.save", path=str(OUT / "Cycloidal_100_exploded.sc"), overwrite=True)
    sc.tool("screenshot", {"source": "model", "camera": cam, "width": 2600, "height": 760, "grid": False,
                           "axes": False, "path": str(OUT / "Cycloidal_100_exploded.png")})
    sc.cmd("motion.export_animation", view="Exploded", back=True, path=str(OUT / "Cycloidal_100_exploded.gif"),
           samples=61, width=1300, height=380, fps=15, grid=False, axes=False, camera=cam)
    spots = [[la[0][0], shift[i] - home + (min(e[2] for e in la) + max(e[3] for e in la)) / 2 - mid]
             for i, la in enumerate(LAYERS)]
    print(f"exploded view: {len(used)} parts in {len(LAYERS)} layers, {length:.0f} mm long")
    return spots, cam


# key in LAYERS: (label, quantity, radius in mm where the leader ends)
PARTS_LIST = {
    "ServorMotor": ("Servo motor 400 W", 1, 30), "screw_M5x16_ISO4762": ("Screw M5x16 ISO 4762", 12, 62),
    "motor_flange": ("Motor flange", 1, 66), "ring_pin_10x28": ("Ring pin 10x28", 22, 50),
    "needle_cage": ("Needle cage K30x35x13", 4, 17), "cycloid_disc": ("Cycloidal disc", 4, 45),
    "eccentric_stage1": ("Eccentric, stage 1", 1, 15), "key_5x5x20": ("Key 5x5x20", 1, -27),
    "screw_M4x16": ("Screw M4x16 ISO 4762", 1, 3), "output_pin_10x36": ("Output pin 10x36", 8, 33),
    "intermediate_shaft": ("Intermediate shaft", 1, 9), "key_5x5x25": ("Key 5x5x25", 1, -27),
    "ring_housing": ("Ring housing", 1, 66), "bearing_61816": ("Bearing 61816 (80x100x10)", 2, 49),
    "bearing_61904": ("Bearing 61904 (20x37x9)", 1, 17), "output_support_plate": ("Output support plate", 1, 41),
    "eccentric_stage2": ("Eccentric, stage 2", 1, 15), "bearing_6002": ("Bearing 6002 (15x32x9)", 1, 15),
    "output_pin_10x50": ("Output pin 10x50", 8, 34), "output_flange": ("Output flange", 1, 41),
    "shaft_end_washer": ("Shaft end washer", 1, 9), "screw_M5x16_ISO10642": ("Screw M5x16 ISO 10642", 1, 3),
    "output_cover": ("Output cover", 1, 79), "screw_M5x20": ("Screw M5x20 ISO 4762", 8, 62)}


def number_picture(spots, cam):
    """Cycloidal_100_exploded_numbered.png: the picture with item numbers and a parts list."""
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        print("Pillow is not installed: numbered picture skipped")
        return
    src = Image.open(OUT / "Cycloidal_100_exploded.png").convert("RGB")
    W, H = src.size
    im = Image.new("RGB", (W, H + 330), "white")
    im.paste(src, (0, 0))
    d = ImageDraw.Draw(im)
    big, small = ImageFont.truetype("arialbd.ttf", 24), ImageFont.truetype("arial.ttf", 24)
    f = H / 2 / math.tan(cam["fov"] / 2)
    cp, sp, D = math.cos(cam["pitch"]), math.sin(cam["pitch"]), cam["distance"]
    number = {k: i for i, k in enumerate(PARTS_LIST, 1)}
    row = 0
    for name, along in spots + [["key_5x5x20", dict(spots)["eccentric_stage1"]],
                                ["key_5x5x25", dict(spots)["intermediate_shaft"] + 8]]:
        depth = D - along * sp
        x, k, r = W / 2 + f * along * cp / depth, f / depth, PARTS_LIST[name][2]
        y1 = H / 2 - r * k
        if r < 0:
            y0 = H - 110
        else:
            y0, row = (70, 125, 180)[row % 3], row + 1
        d.line([(x, y0), (x, y1)], fill="#333333", width=2)
        d.ellipse([x - 3, y1 - 3, x + 3, y1 + 3], fill="#333333")
        d.ellipse([x - 21, y0 - 21, x + 21, y0 + 21], fill="white", outline="#333333", width=2)
        d.text((x, y0), str(number[name]), font=big, fill="black", anchor="mm")
    for name, i in number.items():
        label, count, _ = PARTS_LIST[name]
        x, y = 50 + ((i - 1) // 6) * 640, H + 35 + ((i - 1) % 6) * 46
        d.text((x + 34, y), str(i), font=big, fill="black", anchor="ra")
        d.text((x + 54, y), f"{count} x  {label}", font=small, fill="black")
    im.save(OUT / "Cycloidal_100_exploded_numbered.png")


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    sc = Headless()
    try:
        if what in ("all", "parts"):
            build_parts(sc)
        if what in ("all", "assembly"):
            build_assembly(sc)
        if what in ("all", "exploded"):
            number_picture(*build_exploded(sc))
    finally:
        sc.close()


if __name__ == "__main__":
    main()
