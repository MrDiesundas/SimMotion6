#!/usr/bin/env python3
"""Move the SimMotion platform (SimMotion_cpl or SimMotion_v6) in SolidCraft with heave / roll /
pitch sliders.

The sliders give a platform pose. The kinematic model (tripod_kinematics.py, preset "cad_v6")
turns it into the three crank angles, checks it, and the CAD follows live:

  * unreachable poses, ball joints over 20 deg, or motor angles outside the CAD limits are not
    sent; the CAD stays at the last valid pose and the window says why (red);
  * the CAD shows each pose through the fast display (cad_tripod_fast.py): levers, rods and plate
    are placed as pending display moves (~30 ms per pose); the joints are not touched;
  * on close the display moves are dropped and the design shows its real state again.
    Do not save or edit the design while the window is open.

Conventions (aircraft): heave + = up, roll + = right wing down, pitch + = nose up.
Axes (SimMotion_cpl): flight direction = CAD +x, y = left, z = up, so the model frame is the CAD
frame. Motor_1 sits at CAD -x (rear), Motor_2 at +y (front left), Motor_3 at -y (front right).
  heave + = up (+z)
  roll  + = right wing down (rotation about +x; the -y side goes down)
  pitch + = nose up (the +x side goes up; a rotation about -y, since y points left)
Which motor is where is read from the CAD on connect, so the model legs always match the CAD
motors. For SimMotion_v6 (seat facing CAD -x) use --front -x.

Needs the app listening for control:  "C:\\Program Files\\SolidCraft\\solidcraft.exe" --control 7878
and the assembly (SimMotion_cpl or SimMotion_v6) as the active design. The design is not saved.
"""

from __future__ import annotations

import argparse
import threading
import time
import tkinter as tk
from tkinter import ttk

import tripod_kinematics as tk_model
from cad_tripod_fast import FastTripodView, model_leg0_azimuth
from solidcraft_live import SolidCraftLive

# model leg i -> CAD motor joint and ball joint. Legs i at model azimuth phi0 + 120 i; in the CAD,
# Motor_3 sits 120 deg and Motor_2 240 deg on from Motor_1 (checked on connect,
# cad_tripod_fast.model_leg0_azimuth).
LEGS = [("Motor_1", "Ball_1"), ("Motor_3", "Ball_3"), ("Motor_2", "Ball_2")]
MOTORS = ["Motor_1", "Motor_2", "Motor_3"]
HEAVE_RANGE = (-40.0, 40.0)
TILT_RANGE = (-20.0, 20.0)


def solve_pose(g: dict, heave: float, roll: float, pitch: float):
    """Pose -> ({motor: CAD angle}, {ball joint: angle}) or raises ValueError with the reason."""
    thetas = tk_model.inverse_kinematics(g, heave, roll, pitch)[0]
    if None in thetas:
        raise ValueError("pose out of reach of the legs")
    balls = tk_model.joint_angles(g, heave, roll, pitch)["ball_cone_deg"]
    motors = {LEGS[i][0]: -thetas[i] for i in range(3)}          # CAD + = lever tip down
    ball = {LEGS[i][1]: balls[i] for i in range(3)}
    return motors, ball


class Driver(threading.Thread):
    """Background thread: talks to SolidCraft, always shows the newest valid pose."""

    def __init__(self, address: str, token: str | None):
        super().__init__(daemon=True)
        self.address, self.token = address, token
        self.target: dict[str, float] | None = None   # set by the GUI
        self.lock = threading.Lock()
        self.quit = threading.Event()
        self.limits: dict[str, list | None] = {}       # CAD motor limits
        self.connected = False
        self.status = "Connecting ..."
        self.frame_ms = 0.0
        self.error: str | None = None
        self.motor_azimuth: dict[str, float] = {}      # CAD azimuth of each motor shaft [deg]

    def set_target(self, motors: dict[str, float]) -> None:
        with self.lock:
            self.target = dict(motors)

    def run(self) -> None:
        try:
            sc = SolidCraftLive(self.address, self.token)
        except Exception as exc:  # noqa: BLE001
            self.error = f"Cannot start the SolidCraft connection: {exc}"
            return
        view = FastTripodView(sc, tuple(MOTORS))
        try:
            try:
                connected = "Connected. " + view.start()
                self.status = connected
            except KeyError as exc:
                raise RuntimeError(f"joint {exc} not found (is SimMotion_cpl the active tab?)") from exc
            self.limits = dict(view.limits)
            self.motor_azimuth = view.motor_azimuth()
            self.connected = True
            sent = None
            while not self.quit.is_set():
                with self.lock:
                    target = self.target
                if target is None or target == sent:
                    time.sleep(0.01)
                    continue
                t0 = time.perf_counter()
                try:
                    view.show(target)
                    struts = view.strut_text()
                    self.status = connected + (f"\n{struts}" if struts else "")
                except ValueError as why:
                    self.status = f"CAD loop does not close: {why}"
                self.frame_ms = (time.perf_counter() - t0) * 1000.0
                sent = target
        except Exception as exc:  # noqa: BLE001
            self.error = str(exc) or type(exc).__name__
        finally:
            try:
                view.stop()                    # drop the display moves: real design state again
            except Exception as exc:  # noqa: BLE001
                self.error = f"could not drop the display moves: {exc}"
            try:
                sc.close()
            except Exception:  # noqa: BLE001
                pass


class App:
    def __init__(self, root: tk.Tk, driver: Driver, geometry: dict, front: str = "+x"):
        self.root, self.driver, self.g, self.front = root, driver, geometry, front
        self.checked_with_limits = False
        root.title("SimMotion – heave / roll / pitch")
        root.resizable(False, False)
        frame = ttk.Frame(root, padding=12)
        frame.grid()

        self.vars = {}
        specs = [("Heave", "mm", HEAVE_RANGE, 0.5), ("Roll", "°", TILT_RANGE, 0.1),
                 ("Pitch", "°", TILT_RANGE, 0.1)]
        for row, (name, unit, limits, res) in enumerate(specs):
            ttk.Label(frame, text=name, font=("Segoe UI", 11, "bold")).grid(row=row, column=0, sticky="w")
            self.vars[name] = self._slider(frame, row, limits, res, unit)

        self.respect_limits = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame, text="Respect CAD motor limits", variable=self.respect_limits,
                        command=self.update_pose).grid(row=3, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Button(frame, text="Neutral", command=self.neutral).grid(row=3, column=3, sticky="e", pady=(6, 0))

        table = ttk.Frame(frame)
        table.grid(row=4, column=0, columnspan=4, sticky="w", pady=(10, 4))
        ttk.Label(table, text="Leg").grid(row=0, column=0, sticky="w")
        ttk.Label(table, text="Motor [°]").grid(row=0, column=1, padx=10)
        ttk.Label(table, text="Ball joint [°]").grid(row=0, column=2, padx=10)
        self.cells = {}
        for r, (motor, ball) in enumerate(sorted(LEGS), start=1):
            ttk.Label(table, text=f"{motor} / {ball}").grid(row=r, column=0, sticky="w")
            m = ttk.Label(table, text="–", width=8, anchor="e", font=("Consolas", 10))
            b = ttk.Label(table, text="–", width=8, anchor="e", font=("Consolas", 10))
            m.grid(row=r, column=1)
            b.grid(row=r, column=2)
            self.cells[motor], self.cells[ball] = m, b

        self.check = ttk.Label(frame, text="", width=58)
        self.check.grid(row=5, column=0, columnspan=4, sticky="w")
        self.status = ttk.Label(frame, text=driver.status, foreground="#555")
        self.status.grid(row=6, column=0, columnspan=4, sticky="w")

        root.protocol("WM_DELETE_WINDOW", self.close)
        self.update_pose()
        self.poll()

    def _slider(self, parent, row, limits, resolution, unit):
        var = tk.DoubleVar(value=0.0)
        label = ttk.Label(parent, text=f"0.0 {unit}", width=8, anchor="e")

        def changed(_raw: str) -> None:
            var.set(round(var.get() / resolution) * resolution)
            label.config(text=f"{var.get():.1f} {unit}")
            self.update_pose()

        ttk.Scale(parent, from_=limits[0], to=limits[1], length=320, variable=var,
                  command=changed).grid(row=row, column=1, columnspan=2, padx=6, pady=4)
        label.grid(row=row, column=3)
        var.label, var.unit = label, unit
        return var

    def neutral(self) -> None:
        for var in self.vars.values():
            var.set(0.0)
            var.label.config(text=f"0.0 {var.unit}")
        self.update_pose()

    def update_pose(self) -> None:
        heave, roll, pitch = (self.vars[k].get() for k in ("Heave", "Roll", "Pitch"))
        try:
            motors, balls = solve_pose(self.g, heave, roll, pitch)
            for name, value in {**motors, **balls}.items():
                self.cells[name].config(text=f"{value:7.2f}")
            worst = max(balls, key=balls.get)
            if balls[worst] > self.g["max_ball_angle"]:
                raise ValueError(f"{worst} at {balls[worst]:.1f}° > {self.g['max_ball_angle']:.0f}°")
            if self.respect_limits.get() and self.driver.limits:
                for m, v in motors.items():
                    lim = self.driver.limits.get(m)
                    if lim and not lim[0] - 1e-6 <= v <= lim[1] + 1e-6:
                        raise ValueError(f"{m} at {v:.1f}° outside its limits {lim[0]:g}…{lim[1]:g}°")
        except ValueError as why:
            self.check.config(text=f"Not sent: {why}. CAD holds the last valid pose.",
                              foreground="#b00020")
            return
        self.check.config(text=f"OK – worst ball joint {balls[worst]:.1f}°", foreground="#1e8449")
        if getattr(self, "layout", ""):         # only once the CAD layout is known
            self.driver.set_target(motors)

    def poll(self) -> None:
        d = self.driver
        if d.error:
            self.status.config(text=f"Error: {d.error}", foreground="#b00020")
        else:
            if d.connected and not self.checked_with_limits:
                self.checked_with_limits = True
                self.apply_cad_layout()
                self.update_pose()          # CAD layout and limits known now: check the pose again
            ms = f"   last pose {d.frame_ms:.0f} ms" if d.frame_ms else ""
            layout = f"   {self.layout}" if getattr(self, "layout", "") else ""
            self.status.config(text=d.status + layout + ms)
        self.root.after(150, self.poll)

    def apply_cad_layout(self) -> None:
        """Turn the model so its leg 0 sits where the CAD has Motor_1 (seen from the seat)."""
        az = self.driver.motor_azimuth
        if not az:
            return
        try:
            leg0 = model_leg0_azimuth(az, self.front)
        except ValueError as why:
            self.driver.error = str(why)
            return
        self.g = tk_model.make_geometry({"leg0_azimuth": leg0}, preset="cad_v6")
        side = "front" if abs(((leg0 + 180.0) % 360.0) - 180.0) < 90.0 else "rear"
        self.layout = f"Motor_1 at CAD {az['Motor_1']:.0f}° ({side}), forward = CAD {self.front}"

    def close(self) -> None:
        self.status.config(text="Closing ...")
        self.root.update_idletasks()
        self.driver.quit.set()
        self.driver.join(timeout=10)
        self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--address", default="127.0.0.1:7878")
    parser.add_argument("--token")
    parser.add_argument("--front", choices=["-x", "+x"], default="+x",
                        help="CAD direction the seat faces (default +x; SimMotion_v6: -x)")
    args = parser.parse_args()
    geometry = tk_model.make_geometry({"leg0_azimuth": 180.0}, preset="cad_v6")   # set on connect
    driver = Driver(args.address, args.token)
    driver.start()
    root = tk.Tk()
    App(root, driver, geometry, args.front)
    root.mainloop()


if __name__ == "__main__":
    main()
