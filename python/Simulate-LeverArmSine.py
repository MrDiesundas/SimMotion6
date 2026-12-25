#!/usr/bin/env python3
"""Drive Revolute Joint_P, _R and _Y of base_plate_cpl_motion.sc simultaneously on a sine.

    angle_i(t) = centre_i + 5 deg * sin(2*pi*t / 2 s)

centre_i is each joint's step-0 value in the study Servo_Cranks_PM10deg_10s (the neutral pose),
or its current angle if that study is missing. The source design is
never modified: the study is saved into a copy (default base_plate_cpl_motion_sine.sc),
where the three joints' angular limits are widened to centre +-5 deg so the motion fits.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parent.parent / "cad"
SOURCE = ROOT / "base_plate_cpl_motion.sc"
OUTPUT = ROOT / "base_plate_cpl_motion_sine.sc"
STUDY_NAME = "Platform_PRY_PM5deg_2s"
JOINT_NAMES = ("Revolute Joint_P", "Revolute Joint_R", "Revolute Joint_Y")
NEUTRAL_STUDY = "Servo_Cranks_PM10deg_10s"   # its step 0 is the neutral pose used as centre
AMPLITUDE_DEG = 5.0
PERIOD_S = 2.0
STEPS_PER_PERIOD = 100      # 20 ms per step; linear interpolation error < 0.003 deg
LIMIT_MARGIN_DEG = 0.0001
ANIMATION_FPS = 25


def load_joint_centres(source: Path) -> dict[str, float]:
    with zipfile.ZipFile(source) as archive:
        document = json.loads(archive.read("document.json"))
    joints = {item["name"]: item for item in document["assembly"]["joints"]}
    by_id = {item["id"]: item["name"] for item in document["assembly"]["joints"]}
    neutral = {}
    for study in document["assembly"].get("studies", []):
        if study["name"] == NEUTRAL_STUDY:
            neutral = {by_id[k["joint"]]: math.degrees(min(k["points"])[1]) for k in study["keys"]}
    centres = {}
    for name in JOINT_NAMES:
        joint = joints.get(name)
        if not joint or joint.get("kind") != "revolute":
            raise RuntimeError(f"Revolute joint not found in {source.name}: {name}")
        centres[name] = neutral.get(name, math.degrees(joint["values"][0]))
    return centres


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source", type=Path, default=SOURCE)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--cycles", type=int, default=1, help="number of 2 s periods (default 1)")
    parser.add_argument("--amplitude", type=float, default=AMPLITUDE_DEG, help="degrees (default 5)")
    parser.add_argument("--period", type=float, default=PERIOD_S, help="seconds (default 2)")
    parser.add_argument("--animation", action="store_true", help="also export a GIF")
    args = parser.parse_args()

    source = args.source.resolve()
    output = args.output.resolve()
    if not source.is_file():
        parser.error(f"Source design not found: {source}")
    if source == output:
        parser.error("--output must differ from --source (the source is never overwritten)")
    if args.cycles < 1:
        parser.error("--cycles must be at least 1")

    stem = output.with_suffix("")
    script_path = stem.with_name(stem.name + "_commands.json")
    results_path = stem.with_name(stem.name + "_results.json")
    csv_path = stem.with_suffix(".csv")
    gif_path = stem.with_suffix(".gif")

    centres = load_joint_centres(source)
    steps = STEPS_PER_PERIOD * args.cycles
    duration = args.period * args.cycles
    amp = args.amplitude

    commands: list[dict] = []
    index: dict[str, int] = {}

    def add(key: str, command: str, params: dict) -> None:
        index[key] = len(commands)
        commands.append({"command": command, "params": params})

    with zipfile.ZipFile(source) as archive:
        doc_joints = {j["name"]: j for j in json.loads(archive.read("document.json"))["assembly"]["joints"]}
    for name in JOINT_NAMES:   # widen limits only where the motion would not fit; never narrow them
        lo = centres[name] - amp - LIMIT_MARGIN_DEG
        hi = centres[name] + amp + LIMIT_MARGIN_DEG
        current = (doc_joints[name].get("limits") or [None])[0]
        if current and current[0] <= current[1]:
            cur_lo, cur_hi = (math.degrees(v) for v in current)
            if cur_lo <= lo and hi <= cur_hi:
                continue
            lo, hi = min(lo, cur_lo), max(hi, cur_hi)
        add(f"limits:{name}", "joint.limits", {"joint": name, "min": lo, "max": hi})

    keys = []
    for name in JOINT_NAMES:
        points = [[s, centres[name] + amp * math.sin(2.0 * math.pi * s / STEPS_PER_PERIOD)]
                  for s in range(steps + 1)]
        keys.append({"joint": name, "index": 0, "points": points})
    add("study", "motion.study", {"name": STUDY_NAME, "steps": steps, "keys": keys})
    add("plot", "motion.plot", {"study": STUDY_NAME, "joints": list(JOINT_NAMES),
                                "samples": min(steps + 1, 1000), "duration": duration})
    add("export", "motion.export", {"study": STUDY_NAME, "samples": min(steps + 1, 1000),
                                    "path": str(csv_path)})
    if args.animation:
        frames = round(duration * ANIMATION_FPS)
        add("animation", "motion.export_animation", {
            "study": STUDY_NAME, "samples": frames, "fps": ANIMATION_FPS,
            "path": str(gif_path), "width": 640, "height": 480, "grid": False, "axes": False,
        })

    script_path.write_text(json.dumps({"commands": commands}, indent=2), encoding="utf-8")

    cli = ["solidcraft-cli", "run", str(script_path), "--in", str(source), "--save", str(output),
           "--results", "--validation", "off", "--json-out", str(results_path)]
    print(f"Running SolidCraft: {steps} steps = {args.cycles} x {args.period:g} s, +-{amp:g} deg ...",
          flush=True)
    if subprocess.run(cli).returncode != 0:
        raise RuntimeError(f"solidcraft-cli failed, see {results_path}")

    results = json.loads(results_path.read_text(encoding="utf-8-sig"))
    plot = results[index["plot"]]
    errors = []
    if plot.get("stopped_at") is not None:
        errors.append(f"motion stopped early at sample {plot['stopped_at']} "
                      f"(loop: {plot.get('stopped_by_loop')}, contact: {plot.get('stopped_by_contact')})")
    times = plot.get("time", [])
    for item in plot.get("joints", []):
        name = item["name"]
        expected = [centres[name] + amp * math.sin(2.0 * math.pi * t / args.period) for t in times]
        err = max(abs(a - b) for a, b in zip(item["value"], expected))
        print(f"  {name}: centre {centres[name]:.3f} deg, range "
              f"[{min(item['value']):.3f}, {max(item['value']):.3f}] deg, "
              f"max |vel| {max(abs(v) for v in item['velocity']):.2f} deg/s, profile error {err:.4f} deg")
        if err > 0.01:
            errors.append(f"{name} deviates from the sine by {err:.4f} deg")

    print(f"Design:  {output}   (study '{STUDY_NAME}')")
    print(f"Samples: {csv_path}")
    if args.animation:
        print(f"GIF:     {gif_path}")
    if errors:
        raise RuntimeError("; ".join(errors))
    print("Status: passed")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
