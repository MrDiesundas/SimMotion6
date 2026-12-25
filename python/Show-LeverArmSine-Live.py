#!/usr/bin/env python3
"""Show a +-5 deg / 2 s sine on the servo cranks Revolute Joint_P, _R and _Y live in SolidCraft.

    angle_i(t) = centre_i + amplitude * sin(2*pi*t / period)

The app must listen for control connections:  "C:\\Program Files\\SolidCraft\\solidcraft.exe" --control 7878

centre_i is the joint's value at step 0 of the study given by --centres-from (default: the neutral
pose of Servo_Cranks_PM10deg_10s); with --centres-from current, the joints' present angles are used.

Steps, all on the design open in the app's active tab:
  1. widen the joints' limits only where centre +-amplitude would not fit (existing limits are never narrowed),
  2. create/replace the motion study Platform_PRY_PM5deg_2s (one undo step),
  3. play it in real time with motion.play for --cycles periods, then return to the centre pose.
The design is not saved.
"""

from __future__ import annotations

import argparse
import math
import time

from solidcraft_live import SolidCraftLive

STUDY_NAME = "Platform_PRY_PM5deg_2s"
JOINT_NAMES = ("Revolute Joint_P", "Revolute Joint_R", "Revolute Joint_Y")
NEUTRAL_STUDY = "Servo_Cranks_PM10deg_10s"
STEPS_PER_PERIOD = 100


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--address", default="127.0.0.1:7878")
    parser.add_argument("--token")
    parser.add_argument("--cycles", type=int, default=5)
    parser.add_argument("--amplitude", type=float, default=5.0)
    parser.add_argument("--period", type=float, default=2.0)
    parser.add_argument("--fps", type=float, default=25.0, help="motion.play calls per second")
    parser.add_argument("--centres-from", default=NEUTRAL_STUDY,
                        help="study whose step-0 values are the centres, or 'current'")
    args = parser.parse_args()

    sc = SolidCraftLive(args.address, args.token)
    try:
        print("Connected:", sc.tool("version", {}))
        design = sc.tool("inspect_design", {"joints": True, "timeline": False, "bodies": False,
                                            "sketches": False})
        joints = {j["name"]: j for j in design["joints"] if j["name"] in JOINT_NAMES}
        missing = set(JOINT_NAMES) - set(joints)
        if missing:
            raise RuntimeError(f"Joints not found in the active design: {sorted(missing)}")

        studies = sc.tool("execute", {"command": "motion.list", "params": {}})["studies"]
        if args.centres_from == "current":
            centres = {n: joints[n]["values"][0]["value"] for n in JOINT_NAMES}
        else:
            study = next((s for s in studies if s["name"] == args.centres_from), None)
            if study is None:
                raise RuntimeError(f"Study '{args.centres_from}' not found (use --centres-from current)")
            first = {k["joint_name"]: min(k["points"])[1] for k in study["keys"]}
            centres = {n: first[n] for n in JOINT_NAMES}
        print("Centres (deg):", {k: round(v, 4) for k, v in centres.items()})

        amp = args.amplitude
        commands = []
        for n in JOINT_NAMES:
            lo, hi = centres[n] - amp, centres[n] + amp
            limits = joints[n]["values"][0].get("limits")
            if limits and limits[0] <= lo and hi <= limits[1]:
                continue
            new = [lo - 1e-4, hi + 1e-4] if not limits else [min(lo - 1e-4, limits[0]),
                                                             max(hi + 1e-4, limits[1])]
            print(f"Widening limits of {n} to [{new[0]:.4f}, {new[1]:.4f}] deg")
            commands.append({"command": "joint.limits",
                             "params": {"joint": n, "min": new[0], "max": new[1]}})

        keys = [{"joint": n, "index": 0,
                 "points": [[s, centres[n] + amp * math.sin(2 * math.pi * s / STEPS_PER_PERIOD)]
                            for s in range(STEPS_PER_PERIOD + 1)]} for n in JOINT_NAMES]
        params = {"name": STUDY_NAME, "steps": STEPS_PER_PERIOD, "keys": keys}
        if any(s["name"] == STUDY_NAME for s in studies):
            params["study"] = STUDY_NAME
        commands.append({"command": "motion.study", "params": params})
        sc.tool("batch", {"commands": commands})
        print(f"Study '{STUDY_NAME}' ready. Playing {args.cycles} x {args.period:g} s ...")

        start = time.perf_counter()
        total = args.cycles * args.period
        frames = 0
        while (t := time.perf_counter() - start) < total:
            step = (t % args.period) / args.period * STEPS_PER_PERIOD
            reply = sc.tool("execute", {"command": "motion.play",
                                        "params": {"study": STUDY_NAME, "step": step, "quiet": True}})
            if isinstance(reply, dict) and reply.get("stopped"):
                print(f"Warning at step {step:.1f}: {reply.get('stopped')}")
            frames += 1
            time.sleep(max(0.0, (frames / args.fps) - (time.perf_counter() - start)))
        elapsed = time.perf_counter() - start
        sc.tool("execute", {"command": "motion.play", "params": {"study": STUDY_NAME, "step": 0}})
        print(f"Done: {frames} frames in {elapsed:.1f} s ({frames / elapsed:.1f} fps achieved).")
    finally:
        sc.close()


if __name__ == "__main__":
    main()
