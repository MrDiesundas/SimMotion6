#!/usr/bin/env python3
"""Live sine motion of the servo cranks P, R and Y in SolidCraft, tuned with sliders.

Each motor i moves as  angle_i(t) = centre_i + A_i * sin(phase_i),  phase_i advancing by 2*pi*dt / T_i,
so changing a period never makes the motion jump; amplitude changes are slewed smoothly.

Needs the app listening for control:  "C:\\Program Files\\SolidCraft\\solidcraft.exe" --control 7878
Centres: step 0 of the study Servo_Cranks_PM10deg_10s (the neutral pose), else the current angles.
Fast display (cad_tripod_fast.py): every frame the plate pose is solved in Python and the parts are
placed as pending display moves (~30 ms instead of ~0.8 s for joint.drive; the joints are not touched).
On Stop the cranks return to their centres; on close the display moves are dropped and the design
shows its real state again. Do not save or edit the design while the window is open.
"""

from __future__ import annotations

import argparse
import math
import threading
import time
import tkinter as tk
from tkinter import ttk

from cad_tripod_fast import FastTripodView
from solidcraft_live import SolidCraftLive

MOTORS = {"P": "Revolute Joint_P", "R": "Revolute Joint_R", "Y": "Revolute Joint_Y"}
NEUTRAL_STUDY = "Servo_Cranks_PM10deg_10s"
PERIOD_RANGE = (1.0, 5.0)
AMPLITUDE_RANGE = (0.0, 10.0)
AMPLITUDE_SLEW_DEG_S = 10.0     # how fast a new amplitude is reached


class Driver(threading.Thread):
    """Background thread: talks to SolidCraft and drives the joints."""

    def __init__(self, address: str, token: str | None):
        super().__init__(daemon=True)
        self.address, self.token = address, token
        self.period = {m: 2.0 for m in MOTORS}
        self.amplitude = {m: 0.0 for m in MOTORS}
        self.running = False            # sine on/off
        self.quit = threading.Event()
        self.centres: dict[str, float] = {}
        self.angles: dict[str, float] = {}
        self.status = "Connecting ..."
        self.fps = 0.0
        self.error: str | None = None

    def _drive(self, view: FastTripodView, values: dict[str, float]) -> None:
        clamped = {}
        for m, v in values.items():                      # display moves ignore limits: clamp here
            lim = view.limits.get(MOTORS[m])
            clamped[m] = min(max(v, lim[0]), lim[1]) if lim else v
        try:
            view.show({MOTORS[m]: v for m, v in clamped.items()})
            self.angles.update(clamped)
        except ValueError as why:                         # loop cannot close: keep the last frame
            self.status = f"Not shown: {why}"

    def _load_centres(self, sc: SolidCraftLive) -> str:
        studies = sc.tool("execute", {"command": "motion.list", "params": {}})["studies"]
        study = next((s for s in studies if s["name"] == NEUTRAL_STUDY), None)
        if study:
            first = {k["joint_name"]: min(k["points"])[1] for k in study["keys"]}
            if all(n in first for n in MOTORS.values()):
                self.centres = {m: first[n] for m, n in MOTORS.items()}
                return f"neutral pose of '{NEUTRAL_STUDY}'"
        design = sc.tool("inspect_design", {"joints": True, "timeline": False, "bodies": False,
                                            "sketches": False})
        current = {j["name"]: j["values"][0]["value"] for j in design["joints"]}
        missing = [n for n in MOTORS.values() if n not in current]
        if missing:
            raise RuntimeError(f"Joints not found in the active design: {missing}")
        self.centres = {m: current[n] for m, n in MOTORS.items()}
        return "current angles"

    def run(self) -> None:
        try:
            sc = SolidCraftLive(self.address, self.token)
        except Exception as exc:  # noqa: BLE001
            self.error = f"Cannot start the SolidCraft connection: {exc}"
            return
        view = FastTripodView(sc, tuple(MOTORS.values()))
        try:
            source = self._load_centres(sc)
            self.status = "Preparing the fast display ..."
            view.start()
            self._drive(view, dict(self.centres))
            self.status = f"Connected. Centres from {source}."
            phase = {m: 0.0 for m in MOTORS}
            amp = {m: 0.0 for m in MOTORS}
            last = time.perf_counter()
            frames, fps_t0 = 0, last
            was_running = False
            while not self.quit.is_set():
                now = time.perf_counter()
                dt, last = now - last, now
                if not self.running:
                    if was_running:                       # stopped: back to centre, phases reset
                        self._drive(view, dict(self.centres))
                        phase = {m: 0.0 for m in MOTORS}
                        amp = {m: 0.0 for m in MOTORS}
                        self.fps = 0.0
                        was_running = False
                    time.sleep(0.05)
                    continue
                was_running = True
                values = {}
                for m in MOTORS:
                    phase[m] = (phase[m] + 2 * math.pi * dt / self.period[m]) % (2 * math.pi)
                    step = AMPLITUDE_SLEW_DEG_S * dt
                    amp[m] += max(-step, min(step, self.amplitude[m] - amp[m]))
                    values[m] = self.centres[m] + amp[m] * math.sin(phase[m])
                self._drive(view, values)
                frames += 1
                if now - fps_t0 >= 1.0:
                    self.fps, frames, fps_t0 = frames / (now - fps_t0), 0, now
        except Exception as exc:  # noqa: BLE001
            self.error = str(exc)
        finally:
            try:
                view.stop()                               # drop the display moves
            except Exception as exc:  # noqa: BLE001
                self.error = f"could not drop the display moves: {exc}"
            try:
                sc.close()
            except Exception:  # noqa: BLE001
                pass


class App:
    def __init__(self, root: tk.Tk, driver: Driver):
        self.root, self.driver = root, driver
        root.title("SimMotion – P/R/Y sine")
        root.resizable(False, False)
        frame = ttk.Frame(root, padding=12)
        frame.grid()

        ttk.Label(frame, text="Motor").grid(row=0, column=0, sticky="w")
        ttk.Label(frame, text="Period [s]").grid(row=0, column=1, columnspan=2)
        ttk.Label(frame, text="Amplitude [°]").grid(row=0, column=3, columnspan=2)
        ttk.Label(frame, text="Angle [°]").grid(row=0, column=5)

        self.angle_labels = {}
        for row, motor in enumerate(MOTORS, start=1):
            ttk.Label(frame, text=motor, font=("Segoe UI", 11, "bold")).grid(row=row, column=0, padx=(0, 8))
            self._slider(frame, row, 1, PERIOD_RANGE, driver.period[motor], 0.1,
                         lambda v, m=motor: driver.period.__setitem__(m, v), "{:.1f} s")
            self._slider(frame, row, 3, AMPLITUDE_RANGE, driver.amplitude[motor], 0.1,
                         lambda v, m=motor: driver.amplitude.__setitem__(m, v), "{:.1f}°")
            label = ttk.Label(frame, text="–", width=9, anchor="e", font=("Consolas", 10))
            label.grid(row=row, column=5, padx=(8, 0))
            self.angle_labels[motor] = label

        buttons = ttk.Frame(frame)
        buttons.grid(row=4, column=0, columnspan=6, pady=(12, 4), sticky="w")
        self.start_button = ttk.Button(buttons, text="Start", command=self.toggle, state="disabled")
        self.start_button.pack(side="left")
        self.status = ttk.Label(frame, text=driver.status, foreground="#555")
        self.status.grid(row=5, column=0, columnspan=6, sticky="w")

        root.protocol("WM_DELETE_WINDOW", self.close)
        self.poll()

    def _slider(self, parent, row, column, limits, initial, resolution, on_change, fmt):
        value_label = ttk.Label(parent, text=fmt.format(initial), width=6, anchor="e")

        def changed(raw: str) -> None:
            value = round(float(raw) / resolution) * resolution
            on_change(value)
            value_label.config(text=fmt.format(value))

        scale = ttk.Scale(parent, from_=limits[0], to=limits[1], length=220, command=changed)
        scale.set(initial)
        scale.grid(row=row, column=column, padx=4, pady=4)
        value_label.grid(row=row, column=column + 1)

    def toggle(self) -> None:
        self.driver.running = not self.driver.running
        self.start_button.config(text="Stop" if self.driver.running else "Start")

    def poll(self) -> None:
        d = self.driver
        if d.error:
            self.status.config(text=f"Error: {d.error}", foreground="#b00020")
            self.start_button.config(state="disabled")
            return
        if d.centres:
            self.start_button.config(state="normal")
        for m, label in self.angle_labels.items():
            if m in d.angles:
                label.config(text=f"{d.angles[m]:8.3f}")
        fps = f"   {d.fps:.1f} fps" if d.running and d.fps else ""
        self.status.config(text=d.status + fps)
        self.root.after(100, self.poll)

    def close(self) -> None:
        self.driver.running = False
        self.driver.quit.set()
        self.driver.join(timeout=5)
        self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--address", default="127.0.0.1:7878")
    parser.add_argument("--token")
    args = parser.parse_args()
    driver = Driver(args.address, args.token)
    driver.start()
    root = tk.Tk()
    App(root, driver)
    root.mainloop()


if __name__ == "__main__":
    main()
