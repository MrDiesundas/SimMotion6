#!/usr/bin/env python3
"""Build and validate a 10-second servo-crank motion study for base_plate_cpl.sc.

The source design is never modified. The output design contains a native SolidCraft
motion study for the three visible servo cranks (Revolute Joint5, 7 and 9).
Only their angular limits are relaxed, around their current centre positions.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parent.parent / "cad"
SOURCE = ROOT / "base_plate_cpl.sc"
PREFIX = ROOT / "base_plate_cpl_motion"
STUDY_NAME = "Servo_Cranks_PM10deg_10s"
JOINT_NAMES = ("Revolute Joint5", "Revolute Joint7", "Revolute Joint9")
AMPLITUDE_DEG = 10.0
DURATION_S = 10.0
STEPS = 200
PLOT_SAMPLES = 201
ANIMATION_FRAMES = 200
ANIMATION_FPS = 20
LIMIT_MARGIN_DEG = 0.0001


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_joint_centres(source: Path) -> tuple[dict, dict[str, float]]:
    with zipfile.ZipFile(source) as archive:
        document = json.loads(archive.read("document.json"))
    occurrences = {item["id"]: item["name"] for item in document["occurrences"]}
    joints = {item["name"]: item for item in document["assembly"]["joints"]}
    centres: dict[str, float] = {}
    metadata: dict[str, dict] = {}
    for name in JOINT_NAMES:
        joint = joints.get(name)
        if not joint or joint.get("kind") != "revolute":
            raise RuntimeError(f"Required visible revolute joint not found: {name}")
        centres[name] = math.degrees(joint["values"][0])
        metadata[name] = {
            "id": joint["id"],
            "a_occurrence": occurrences[joint["a"]["occurrence"]],
            "b_occurrence": occurrences[joint["b"]["occurrence"]],
        }
    return {"joints": metadata}, centres


def gif_metrics(path: Path) -> dict[str, float | int]:
    """Read GIF frame count and Graphic Control Extension delays without dependencies."""
    data = path.read_bytes()
    if len(data) < 13 or data[:6] not in (b"GIF87a", b"GIF89a"):
        raise RuntimeError(f"Not a valid GIF: {path}")
    position = 6
    packed = data[position + 4]
    position += 7
    if packed & 0x80:
        position += 3 * (2 ** ((packed & 0x07) + 1))
    frames = 0
    delay_cs = 0
    pending_delay = 0

    def skip_subblocks(offset: int) -> int:
        while True:
            size = data[offset]
            offset += 1
            if size == 0:
                return offset
            offset += size

    while position < len(data):
        marker = data[position]
        position += 1
        if marker == 0x3B:
            break
        if marker == 0x21:
            if position >= len(data):
                break
            label = data[position]
            position += 1
            if label == 0xF9 and data[position] == 4:
                pending_delay = data[position + 2] | (data[position + 3] << 8)
            position = skip_subblocks(position)
        elif marker == 0x2C:
            if position + 9 > len(data):
                raise RuntimeError(f"Truncated GIF image descriptor: {path}")
            image_packed = data[position + 8]
            position += 9
            if image_packed & 0x80:
                position += 3 * (2 ** ((image_packed & 0x07) + 1))
            position += 1
            position = skip_subblocks(position)
            frames += 1
            delay_cs += pending_delay
            pending_delay = 0
        else:
            raise RuntimeError(f"Unexpected GIF block 0x{marker:02X} in {path}")
    return {"frames": frames, "duration_s": delay_cs / 100.0}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=SOURCE)
    parser.add_argument("--skip-animation", action="store_true")
    parser.add_argument("--interference-samples", type=int, default=41)
    args = parser.parse_args()
    if not 2 <= args.interference_samples <= 201:
        parser.error("--interference-samples must be between 2 and 201")

    source = args.source.resolve()
    if not source.is_file():
        parser.error(f"Source design not found: {source}")
    if source == PREFIX.with_suffix(".sc").resolve():
        parser.error("The output design must not overwrite the source design")

    source_hash = sha256(source)
    joint_data, centres = load_joint_centres(source)
    design_path = PREFIX.with_suffix(".sc")
    script_path = PREFIX.with_name(PREFIX.name + "_commands.json")
    raw_results_path = PREFIX.with_name(PREFIX.name + "_results.json")
    plot_path = PREFIX.with_name(PREFIX.name + "_plot.json")
    positions_path = PREFIX.with_suffix(".csv")
    animation_path = PREFIX.with_suffix(".gif")
    validation_path = PREFIX.with_name(PREFIX.name + "_validation.json")

    commands: list[dict] = []
    indices: dict[str, int] = {}

    def add(key: str, command: str, params: dict) -> None:
        indices[key] = len(commands)
        commands.append({"command": command, "params": params})

    for name in JOINT_NAMES:
        centre = centres[name]
        add(f"limits:{name}", "joint.limits", {
            "joint": name,
            "min": centre - AMPLITUDE_DEG - LIMIT_MARGIN_DEG,
            "max": centre + AMPLITUDE_DEG + LIMIT_MARGIN_DEG,
        })

    keys = []
    for name in JOINT_NAMES:
        centre = centres[name]
        points = []
        for step in range(STEPS + 1):
            angle = centre + AMPLITUDE_DEG * math.sin(2.0 * math.pi * step / STEPS)
            points.append([step, angle])
        keys.append({"joint": name, "index": 0, "points": points})
    add("study", "motion.study", {
        "name": STUDY_NAME,
        "steps": STEPS,
        "keys": keys,
    })
    add("plot", "motion.plot", {
        "study": STUDY_NAME,
        "joints": list(JOINT_NAMES),
        "samples": PLOT_SAMPLES,
        "duration": DURATION_S,
    })
    add("positions", "motion.export", {
        "study": STUDY_NAME,
        "samples": PLOT_SAMPLES,
        "path": str(positions_path),
    })
    add("interference", "motion.interference", {
        "study": STUDY_NAME,
        "samples": args.interference_samples,
        "budget_s": 120,
    })
    if not args.skip_animation:
        add("animation", "motion.export_animation", {
            "study": STUDY_NAME,
            "samples": ANIMATION_FRAMES,
            "path": str(animation_path),
            "width": 640,
            "height": 480,
            "fps": ANIMATION_FPS,
            "grid": False,
            "axes": False,
        })

    command_document = {
        "about": {
            "design": "base_plate_cpl_motion",
            "source": source.name,
            "study": STUDY_NAME,
            "duration_s": DURATION_S,
            "amplitude_deg": AMPLITUDE_DEG,
            "profile": "centre + amplitude * sin(2*pi*t/duration)",
            "joints": list(JOINT_NAMES),
            "generated_by": Path(__file__).name,
        },
        "commands": commands,
    }
    script_path.write_text(json.dumps(command_document, indent=2), encoding="utf-8")

    cli_arguments = [
        "solidcraft-cli", "run", str(script_path), "--in", str(source),
        "--save", str(design_path), "--results", "--validation", "off",
        "--json-out", str(raw_results_path),
    ]
    print("Running SolidCraft motion study and exports...", flush=True)
    process = subprocess.run(cli_arguments, text=True, encoding="utf-8", errors="replace")
    if process.returncode != 0:
        raise RuntimeError(f"SolidCraft failed with exit code {process.returncode}")

    results = json.loads(raw_results_path.read_text(encoding="utf-8-sig"))
    plot = results[indices["plot"]]
    plot_path.write_text(json.dumps(plot, indent=2), encoding="utf-8")
    interference = results[indices["interference"]]

    errors: list[str] = []
    if plot.get("stopped_at") is not None or plot.get("stopped_by_loop") is not None:
        errors.append("The motion did not complete its full closed-loop cycle")
    times = plot.get("time", [])
    if len(times) != PLOT_SAMPLES or abs(times[0]) > 1e-9 or abs(times[-1] - DURATION_S) > 1e-9:
        errors.append("The plot does not span exactly 0 to 10 seconds")

    joint_validation = {}
    plotted_joints = {item["name"]: item for item in plot.get("joints", [])}
    for name in JOINT_NAMES:
        item = plotted_joints.get(name)
        if item is None:
            errors.append(f"Missing plotted joint: {name}")
            continue
        values = item["value"]
        expected = [
            centres[name] + AMPLITUDE_DEG * math.sin(2.0 * math.pi * t / DURATION_S)
            for t in times
        ]
        max_error = max(abs(a - b) for a, b in zip(values, expected))
        actual_range = [min(values), max(values)]
        expected_range = [centres[name] - AMPLITUDE_DEG, centres[name] + AMPLITUDE_DEG]
        if max_error > 0.0001:
            errors.append(f"{name} deviates from the requested profile by {max_error:.6g} deg")
        joint_validation[name] = {
            **joint_data["joints"][name],
            "centre_deg": centres[name],
            "requested_min_deg": expected_range[0],
            "requested_max_deg": expected_range[1],
            "actual_min_deg": actual_range[0],
            "actual_max_deg": actual_range[1],
            "max_profile_error_deg": max_error,
            "max_velocity_deg_s": max(abs(v) for v in item["velocity"]),
            "max_acceleration_deg_s2": max(abs(a) for a in item["acceleration"]),
        }

    animation_validation = None
    if not args.skip_animation:
        animation_result = results[indices["animation"]]
        if animation_result.get("stopped_at") is not None:
            errors.append("Animation export stopped before the end of the study")
        animation_validation = {
            **animation_result,
            **gif_metrics(animation_path),
        }
        if animation_validation["frames"] != ANIMATION_FRAMES:
            errors.append("Unexpected GIF frame count")
        if abs(animation_validation["duration_s"] - DURATION_S) > 0.051:
            errors.append("GIF duration is not 10 seconds")

    if sha256(source) != source_hash:
        errors.append("The source design changed during simulation")

    validation = {
        "status": "passed" if not errors else "failed",
        "errors": errors,
        "source": str(source),
        "source_sha256": source_hash,
        "output_design": str(design_path),
        "study": STUDY_NAME,
        "duration_s": DURATION_S,
        "amplitude_deg": AMPLITUDE_DEG,
        "profile": "angle_i(t) = centre_i + 10 deg * sin(2*pi*t/10 s)",
        "key_poses": {
            "0_s": "all centres",
            "2.5_s": "all centres + 10 deg",
            "5_s": "all centres",
            "7.5_s": "all centres - 10 deg",
            "10_s": "all centres",
        },
        "joints": joint_validation,
        "plot": {
            "samples": plot.get("samples"),
            "stopped_at": plot.get("stopped_at"),
            "stopped_by_loop": plot.get("stopped_by_loop"),
            "stopped_by_contact": plot.get("stopped_by_contact"),
        },
        "interference": interference,
        "animation": animation_validation,
        "notes": [
            "The source assembly is unchanged; only the output copy has relaxed joint limits.",
            "Interference testing is sampled and is not a collision or safety certification.",
            "Existing assembly conflicts outside these three driven cranks were not redesigned.",
        ],
    }
    validation_path.write_text(json.dumps(validation, indent=2), encoding="utf-8")

    print(f"Design: {design_path}")
    print(f"Commands: {script_path}")
    print(f"Plot: {plot_path}")
    print(f"Positions: {positions_path}")
    if not args.skip_animation:
        print(f"Animation: {animation_path}")
    print(f"Validation: {validation_path}")
    print(f"Status: {validation['status']}")
    if errors:
        raise RuntimeError("; ".join(errors))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
