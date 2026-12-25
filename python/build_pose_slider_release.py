#!/usr/bin/env python3
"""Build a self-contained release folder of the pose sliders for someone else to study the kinematics.

    python\\.venv\\Scripts\\python.exe python\\build_pose_slider_release.py

Creates  release\\SimMotion_Pose_Sliders_<date>\\  (and a .zip of it) with:
  * SimMotion-Pose-Sliders.exe   Pose-Slider-GUI.py frozen with PyInstaller (one file, no console)
  * START_SolidCraft.bat         opens cad\\SimMotion_cpl.sc in SolidCraft with remote control on 7878
  * cad\\                        SimMotion_cpl.sc and every design it links to (found recursively)
  * python\\, docs\\               model source code and the kinematic model write-up
  * README.txt
The recipient needs Windows and SolidCraft installed; Python is not needed.
Absolute paths in the copied designs (import source notes) are reduced to the file name.
"""

from __future__ import annotations

import datetime as dt
import json
import re
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PY = ROOT / "python"
CAD = ROOT / "cad"
DOCS = ROOT / "docs"
TOP_DESIGN = "SimMotion_cpl.sc"
EXE_NAME = "SimMotion-Pose-Sliders"
SOURCES = ["Pose-Slider-GUI.py", "tripod_kinematics.py", "cad_tripod_fast.py", "solidcraft_live.py",
           "requirements-cad.txt"]
DOC_FILES = ["3DOF_Kinematic_Model.md", "3DOF_parameters_sketch.svg",
             "ball_joint_stud_orientation.svg", "coordinate_systems.html"]


def linked_designs(top: str) -> list[str]:
    """top and every .sc it links to, recursively (links are stored as paths relative to cad\\)."""
    seen, todo = [], [top]
    while todo:
        name = todo.pop()
        if name in seen:
            continue
        seen.append(name)
        doc = zipfile.ZipFile(CAD / name).read("document.json").decode("utf-8")
        for link in re.findall(r'"path":"([^"]+\.sc)"', doc):
            if not (CAD / link).is_file():
                raise FileNotFoundError(f"{name} links to {link}, which is not in {CAD}")
            todo.append(link)
    return sorted(seen)


def copy_design(src: Path, dst: Path) -> int:
    """Copy a .sc (zip) and reduce absolute Windows paths in document.json to the file name."""
    pattern = re.compile(r'"([A-Za-z]:(?:\\\\[^"\\]+)+)"')
    changed = 0
    with zipfile.ZipFile(src) as zin, zipfile.ZipFile(dst, "w") as zout:
        for info in zin.infolist():
            data = zin.read(info)
            if info.filename == "document.json":
                text = data.decode("utf-8")
                text, changed = pattern.subn(lambda m: '"' + m.group(1).split("\\\\")[-1] + '"', text)
                data = text.encode("utf-8")
            zout.writestr(info, data, compress_type=info.compress_type)
    return changed


def build_exe(work: Path, out: Path) -> None:
    subprocess.run([sys.executable, "-m", "PyInstaller", "--noconfirm", "--clean", "--onefile",
                    "--windowed", "--name", EXE_NAME, "--paths", str(PY),
                    "--distpath", str(out), "--workpath", str(work / "build"),
                    "--specpath", str(work), str(PY / "Pose-Slider-GUI.py")], check=True)


def main() -> None:
    date = dt.date.today().isoformat()
    rel = ROOT / "release" / f"SimMotion_Pose_Sliders_{date}"
    if rel.exists():
        shutil.rmtree(rel)
    (rel / "cad").mkdir(parents=True)

    build_exe(ROOT / "release" / "_build", rel)

    designs = linked_designs(TOP_DESIGN)
    for name in designs:
        n = copy_design(CAD / name, rel / "cad" / name)
        if n:
            print(f"  {name}: {n} absolute path(s) reduced to the file name")
    print(f"{len(designs)} designs copied")

    signs_src = PY / ".cad_fast_signs.json"     # motor joint signs, so the first connect needs no probe
    if signs_src.is_file():
        stem = TOP_DESIGN[:-3] + "/"
        signs = {k: v for k, v in json.loads(signs_src.read_text(encoding="utf-8")).items()
                 if k.startswith(stem)}
        (rel / ".cad_fast_signs.json").write_text(json.dumps(signs, indent=1), encoding="utf-8")

    (rel / "python").mkdir()
    for name in SOURCES:
        shutil.copy2(PY / name, rel / "python" / name)
    (rel / "docs").mkdir()
    for name in DOC_FILES:
        shutil.copy2(DOCS / name, rel / "docs" / name)

    shutil.copy2(PY / "release_files" / "START_SolidCraft.bat", rel / "START_SolidCraft.bat")
    readme = (PY / "release_files" / "README.txt").read_text(encoding="utf-8")
    (rel / "README.txt").write_text(readme.replace("{DATE}", date), encoding="utf-8")

    archive = shutil.make_archive(str(rel), "zip", rel.parent, rel.name)
    print(f"Release: {rel}\nZip:     {archive}")


if __name__ == "__main__":
    main()
