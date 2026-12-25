"""Fast live display of a 3-leg motion platform in SolidCraft, without the app's joint solver.

SolidCraft re-solves the whole closed loop (3 legs + ball joints + plate) on every joint.drive, which
takes 0.1-0.8 s per call. This module does the kinematics in Python instead and only *places* the
moving parts, which takes ~30 ms per frame:

  1. start(): reads the mechanism from the CAD joints of the active design (no hand-measured
     geometry): for each motor joint the lever (rotates about the motor axis), the rod (hinged to
     the lever) and the plate (ball joint on the rod). The sign of each motor joint is calibrated
     once (one tiny drive + undo) and cached in .cad_fast_signs.json.
  2. show({motor: angle}): solves the plate pose for these motor angles (Newton, 6 unknowns) and
     moves levers, rods (+ parts rigid to them) and plate in one batch of *pending* moves
     (occurrence.move, capture false). Pending moves are a display override: the joints stay
     active and untouched, nothing is added to the design or the undo history.
  3. stop(): drops the pending moves: the design shows its real state again.

If a run is killed, the next start() first drops the pending moves it left (state file).
Do not save or edit the design while the display runs.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

from solidcraft_live import SolidCraftLive

MOTOR_SETS = [("Motor_1", "Motor_2", "Motor_3"),
              ("Revolute Joint_P", "Revolute Joint_R", "Revolute Joint_Y")]
# next to this script, or next to the .exe when frozen (PyInstaller)
_DATA_DIR = Path(sys.executable).parent if getattr(sys, "frozen", False) else Path(__file__).parent
STATE_FILE = _DATA_DIR / ".cad_fast_state.json"
CACHE_FILE = _DATA_DIR / ".cad_fast_signs.json"   # motor joint signs per design


def model_leg0_azimuth(motor_azimuth: dict[str, float], front: str = "+x") -> float:
    """Model leg-0 azimuth [deg] for the kinematic model (tripod_kinematics, x forward, y left,
    z up) from the CAD azimuths of the motor shafts (FastTripodView.motor_azimuth()).

    front is the CAD direction the seat faces: "+x" (SimMotion_cpl: model frame = CAD frame) or
    "-x" (SimMotion_v6). Model leg i sits at leg0 + 120 i and is driven by LEG_MOTORS[i], so the
    CAD must have Motor_3 120 deg and Motor_2 240 deg on from Motor_1; raises ValueError if not."""
    a1 = motor_azimuth["Motor_1"]
    for motor, step in (("Motor_3", 120.0), ("Motor_2", 240.0)):
        off = (motor_azimuth[motor] - a1 - step + 180.0) % 360.0 - 180.0
        if abs(off) > 5.0:
            raise ValueError(f"CAD layout not as expected: {motor} is not {step:g} deg on from "
                             f"Motor_1 (off by {off:.1f} deg)")
    return (a1 + (0.0 if front == "+x" else 180.0)) % 360.0


LEG_MOTORS = ("Motor_1", "Motor_3", "Motor_2")   # model leg i -> CAD motor joint


def _rot(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation matrix about a unit axis."""
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def _rotvec(v: np.ndarray) -> np.ndarray:
    a = float(np.linalg.norm(v))
    return np.eye(3) if a < 1e-15 else _rot(v / a, a)


def _about(point: np.ndarray, R: np.ndarray, t: np.ndarray | None = None) -> np.ndarray:
    """4x4 rigid map x -> R (x - point) + point (+ t)."""
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = point - R @ point + (0 if t is None else t)
    return M


class Leg:
    def __init__(self):
        self.motor = ""                 # motor joint name
        self.pivot = self.axis = None   # motor axis (world, reference)
        self.sign = 1.0                 # +1: joint value + = right-hand rotation about axis
        self.v0 = 0.0                   # motor value in the reference state
        self.hinge = self.hinge_axis = None
        self.ball = None                # ball centre (reference)
        self.length = 0.0               # |ball - hinge|
        self.offplane = 0.0             # (ball - hinge) . hinge_axis
        self.lever: set[int] = set()
        self.rod: set[int] = set()


class Strut:
    """A passive telescopic strut (e.g. the gas spring): slider joint between two parts, one with
    a ball joint to the ground, the other with a ball joint to the plate."""

    def __init__(self):
        self.name = ""                  # slider joint name
        self.ground = None              # ball centre on the ground side (fixed)
        self.top = None                 # ball centre on the plate side (reference)
        self.ground_side: set[int] = set()
        self.plate_side: set[int] = set()
        self.limits = None              # slider limits = ball-to-ball length [mm] (GasSpring_Stroke)
        self.length = 0.0               # last shown ball-to-ball length


def _align(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smallest rotation taking direction a to direction b."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    k = np.cross(a, b)
    s, c = float(np.linalg.norm(k)), float(a @ b)
    return np.eye(3) if s < 1e-12 else _rot(k / s, math.atan2(s, c))


class FastTripodView:
    def __init__(self, sc: SolidCraftLive, motors: tuple[str, str, str] | None = None):
        self.sc, self.motor_names = sc, motors
        self.legs: list[Leg] = []
        self.struts: list[Strut] = []
        self.plate: set[int] = set()
        self.T0: dict[int, np.ndarray] = {}
        self.names: dict[int, str] = {}
        self.suppressed: list[str] = []
        self.u = np.zeros(6)            # plate pose unknowns (translation, rotation vector)
        self.c0 = np.zeros(3)
        self.limits: dict[str, list | None] = {}
        self.started = False

    # ---------------------------------------------------------------- setup
    def _joints(self, quiet=False):
        return self.sc.tool("execute", {"command": "joint.list", "params": {"quiet": quiet}})

    def _set_suppressed(self, names, value: bool):
        if names:
            self.sc.tool("batch", {"verbose": False, "rollback": False, "commands": [
                {"command": "joint.edit", "params": {"joint": n, "suppressed": value, "quiet": True}}
                for n in names]})

    def _recover(self, design: str) -> str | None:
        """Un-suppress joints a killed run left suppressed in this design."""
        if not STATE_FILE.exists():
            return None
        try:
            state = json.loads(STATE_FILE.read_text(encoding="utf-8"))
        except ValueError:
            STATE_FILE.unlink(missing_ok=True)
            return None
        if state.get("design") != design:
            return None
        # only parts that still exist: one deleted or re-inserted since (new id) must not block
        # the start, as component.revert_position refuses an unknown occurrence
        comps = self.sc.tool("execute", {"command": "component.list", "params": {}})["components"]
        existing = {o["id"] for c in comps for o in c.get("occurrences", [])}
        existing |= {ch["id"] for ch in comps[0].get("children", [])}
        moved = [o for o in state.get("moved", []) if o in existing]
        if moved:
            try:
                self.sc.tool("execute", {"command": "component.revert_position",
                                         "params": {"occurrences": moved}})
            except RuntimeError:
                for o in moved:                       # one by one: skip any the app still refuses
                    try:
                        self.sc.tool("execute", {"command": "component.revert_position",
                                                 "params": {"occurrences": [o]}})
                    except RuntimeError:
                        pass
        self._set_suppressed(state.get("joints", [])[::-1], False)   # older runs suppressed joints
        STATE_FILE.unlink(missing_ok=True)
        return "dropped the display moves left by an earlier run"

    def start(self) -> str:
        docs = self.sc.tool("documents", {})
        design = docs["documents"][docs["active"]]["name"]
        note = self._recover(design)
        info = self._joints()
        joints = info["joints"]
        by_name = {j["name"]: j for j in joints}
        if self.motor_names is None:
            self.motor_names = next((s for s in MOTOR_SETS if all(n in by_name for n in s)), None)
            if self.motor_names is None:
                raise RuntimeError(f"no motor joints {MOTOR_SETS} in the active design '{design}'")
        static = {d["occurrence"] for d in info["dof"] if d["dof"] == 0} | set(info.get("fixed", []))
        active = [j for j in joints if not j["suppressed"]]

        def closure(seed: int, stop: set[int] | None = None) -> set[int]:   # parts rigidly joined to `seed`
            stop = static if stop is None else stop
            group, todo = {seed}, [seed]
            while todo:
                o = todo.pop()
                for j in active:
                    if j["type"] == "rigid" and o in (j["a"], j["b"]):
                        other = j["b"] if j["a"] == o else j["a"]
                        if other not in group and other not in stop:
                            group.add(other)
                            todo.append(other)
            return group

        # A motor sitting exactly on a joint limit makes the solver report its lever (and all
        # parts rigidly on it) as dof 0. Those parts move, so they must not count as static.
        grounded = set(info.get("fixed", []))
        for g in list(grounded):
            grounded |= closure(g, stop=set())
        for name in self.motor_names:
            j = by_name[name]
            seed = j["a"] if j["b"] in grounded else j["b"]
            if seed not in grounded:
                static -= closure(seed, stop=grounded)

        def frame(j, occ_side):                       # origin, z of the frame on that occurrence side
            f = j["frame_a"] if j["a"] in occ_side else j["frame_b"]
            return np.array(f["origin"], float), np.array(f["z"], float)

        plate: set[int] | None = None
        for name in self.motor_names:
            j = by_name[name]
            leg = Leg()
            leg.motor = name
            lever_occ = j["a"] if j["b"] in static else j["b"]
            leg.lever = closure(lever_occ)
            leg.pivot, leg.axis = frame(j, {j["a"], j["b"]} - leg.lever or leg.lever)
            leg.axis /= np.linalg.norm(leg.axis)
            leg.v0 = j["values"][0]["value"]
            self.limits[name] = j["values"][0]["limits"]
            hinge = next(h for h in active if h["type"] == "revolute" and h is not j
                         and (h["a"] in leg.lever) != (h["b"] in leg.lever)
                         and not ({h["a"], h["b"]} & static))
            rod_occ = hinge["b"] if hinge["a"] in leg.lever else hinge["a"]
            leg.rod = closure(rod_occ)
            leg.hinge, leg.hinge_axis = frame(hinge, leg.lever)
            leg.hinge_axis /= np.linalg.norm(leg.hinge_axis)
            ball = next(b for b in active if b["type"] == "ball"
                        and (b["a"] in leg.rod) != (b["b"] in leg.rod))
            leg.ball = np.array(ball["frame_a"]["origin"], float)   # frame a = ball centre
            plate_occ = ball["b"] if ball["a"] in leg.rod else ball["a"]
            plate = closure(plate_occ) if plate is None else plate
            d = leg.ball - leg.hinge
            leg.length = float(np.linalg.norm(d))
            leg.offplane = float(d @ leg.hinge_axis)
            self.legs.append(leg)
        self.plate = plate
        self.c0 = np.mean([leg.ball for leg in self.legs], axis=0)

        # passive struts (gas spring): slider whose sides are ball-jointed to ground and plate
        balls = [b for b in active if b["type"] == "ball"]
        for s in active:
            if s["type"] != "slider":
                continue
            ends = {}
            for occ in (s["a"], s["b"]):
                side = closure(occ)
                for b in balls:
                    if (b["a"] in side) == (b["b"] in side):
                        continue
                    other = b["b"] if b["a"] in side else b["a"]
                    where = "plate" if other in self.plate else "ground" if other in static else None
                    if where:
                        ends[where] = (side, np.array(b["frame_a"]["origin"], float))
            if set(ends) == {"ground", "plate"}:
                st = Strut()
                st.name = s["name"]
                st.ground_side, st.ground = ends["ground"]
                st.plate_side, st.top = ends["plate"]
                st.limits = s["values"][0]["limits"]
                st.length = float(np.linalg.norm(st.top - st.ground))
                self.struts.append(st)

        # reference placements of the moving parts
        moving = self.plate.union(*[leg.lever | leg.rod for leg in self.legs],
                                  *[st.ground_side | st.plate_side for st in self.struts])
        comps = self.sc.tool("execute", {"command": "component.list", "params": {}})
        children = {c["id"]: c for c in comps["components"][0]["children"]}
        missing = moving - set(children)
        if missing:
            raise RuntimeError(f"moving parts nested in sub-assemblies are not supported: {missing}")
        for o in moving:
            self.T0[o] = np.array(children[o]["transform"], float).T
            self.names[o] = children[o]["name"]

        self._calibrate(design)

        STATE_FILE.write_text(json.dumps({"design": design, "moved": sorted(moving)}),
                              encoding="utf-8")         # crash recovery: drop these pending moves
        self.started = True
        return f"{design}: {len(moving)} moving parts" + \
               (f", strut {', '.join(st.name for st in self.struts)}" if self.struts else "") + \
               (f" ({note})" if note else "")

    def _calibrate(self, design: str):
        """Sign of each motor joint: drive +1 deg, see where the hinge went, undo (cached)."""
        try:
            cache = json.loads(CACHE_FILE.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            cache = {}
        for leg in self.legs:
            key = f"{design}/{leg.motor}"
            if key in cache:
                leg.sign = float(cache[key])
                continue
            lim = self.limits.get(leg.motor)
            step = -1.0 if lim and leg.v0 + 1.0 > lim[1] else 1.0
            self.sc.tool("execute", {"command": "joint.drive",
                                     "params": {"joint": leg.motor, "value": leg.v0 + step, "quiet": True}})
            moved = None
            for j in self._joints(quiet=True)["joints"]:
                if j["type"] == "revolute" and (j["a"] in leg.lever) != (j["b"] in leg.lever) \
                        and j["name"] != leg.motor:
                    f = j["frame_a"] if j["a"] in leg.lever else j["frame_b"]
                    moved = np.array(f["origin"], float)
                    break
            self.sc.tool("undo", {})
            ang = math.radians(step)
            plus = _rot(leg.axis, ang) @ (leg.hinge - leg.pivot) + leg.pivot
            minus = _rot(leg.axis, -ang) @ (leg.hinge - leg.pivot) + leg.pivot
            leg.sign = 1.0 if np.linalg.norm(moved - plus) <= np.linalg.norm(moved - minus) else -1.0
            cache[key] = leg.sign
        CACHE_FILE.write_text(json.dumps(cache, indent=1), encoding="utf-8")

    # ---------------------------------------------------------------- kinematics
    def _plate_map(self, u: np.ndarray) -> np.ndarray:
        return _about(self.c0, _rotvec(u[3:]), u[:3])

    def _lever_map(self, leg: Leg, angle: float) -> np.ndarray:
        return _about(leg.pivot, _rot(leg.axis, leg.sign * math.radians(angle - leg.v0)))

    def _residual(self, u, levers):
        P = self._plate_map(u)
        r = []
        for leg, L in zip(self.legs, levers):
            h = L[:3, :3] @ leg.hinge + L[:3, 3]
            b = L[:3, :3] @ leg.hinge_axis
            c = P[:3, :3] @ leg.ball + P[:3, 3]
            d = c - h
            r += [np.linalg.norm(d) - leg.length, d @ b - leg.offplane]
        return np.array(r)

    def solve(self, angles: dict[str, float]):
        """Motor angles -> 4x4 world maps of plate, levers, rods. Raises ValueError if the loop
        cannot close (pose out of reach)."""
        levers = [self._lever_map(leg, angles[leg.motor]) for leg in self.legs]
        u = self.u.copy()
        for _ in range(30):
            r = self._residual(u, levers)
            if np.max(np.abs(r)) < 1e-7:
                break
            J = np.empty((6, 6))
            for k in range(6):
                du = np.zeros(6)
                du[k] = 1e-6
                J[:, k] = (self._residual(u + du, levers) - r) / 1e-6
            try:
                u = u - np.linalg.solve(J, r)
            except np.linalg.LinAlgError as exc:
                raise ValueError("mechanism singular at this pose") from exc
        else:
            raise ValueError("loop does not close (pose out of reach)")
        self.u = u
        P = self._plate_map(u)
        rods = []
        for leg, L in zip(self.legs, levers):
            h = L[:3, :3] @ leg.hinge + L[:3, 3]
            b = L[:3, :3] @ leg.hinge_axis
            v0 = L[:3, :3] @ (leg.ball - leg.hinge)
            v1 = P[:3, :3] @ leg.ball + P[:3, 3] - h
            p0, p1 = v0 - (v0 @ b) * b, v1 - (v1 @ b) * b
            phi = math.atan2(b @ np.cross(p0, p1), p0 @ p1)
            rods.append(_about(h, _rot(b, phi)) @ L)
        return P, levers, rods

    # ---------------------------------------------------------------- display
    def motor_azimuth(self) -> dict[str, float]:
        """CAD azimuth [deg] of each motor shaft (after start())."""
        return {leg.motor: math.degrees(math.atan2(leg.pivot[1], leg.pivot[0])) for leg in self.legs}

    def show(self, angles: dict[str, float]) -> None:
        P, levers, rods = self.solve(angles)
        maps = {o: P for o in self.plate}
        for leg, L, R in zip(self.legs, levers, rods):
            maps.update({o: L for o in leg.lever})
            maps.update({o: R for o in leg.rod})
        for st in self.struts:          # swing about the ground ball, slide to the plate ball
            top = P[:3, :3] @ st.top + P[:3, 3]
            d0, d = st.top - st.ground, top - st.ground
            Rs = _align(d0, d)
            st.length = float(np.linalg.norm(d))
            maps.update({o: _about(st.ground, Rs) for o in st.ground_side})
            maps.update({o: _about(st.ground, Rs, d / st.length * (st.length - np.linalg.norm(d0)))
                         for o in st.plate_side})
        commands = []
        for o, M in maps.items():
            T = M @ self.T0[o]
            commands.append({"command": "occurrence.move", "params": {
                "occurrence": o, "space": "world", "capture": False, "tolerance": 1e-6,
                "to_matrix": [round(float(x), 9) for x in T[:3, :].flatten()]}})
        self.sc.tool("batch", {"verbose": False, "rollback": False, "commands": commands})

    def strut_text(self) -> str:
        """Ball-to-ball length of each strut at the last shown pose, flagged outside its limits."""
        out = []
        for st in self.struts:
            lim = st.limits
            bad = lim and not lim[0] <= st.length <= lim[1]
            out.append(f"{st.name} {st.length:.1f} mm" +
                       (f" OUT OF STROKE {lim[0]:g}…{lim[1]:g}" if bad else ""))
        return ", ".join(out)

    def stop(self) -> None:
        if not self.started:
            return
        moving = sorted(self.T0)
        self.sc.tool("execute", {"command": "component.revert_position",
                                 "params": {"occurrences": moving}})
        STATE_FILE.unlink(missing_ok=True)
        self.started = False
