#!/usr/bin/env python3
"""Receive X-Plane telemetry over UDP: record it to a file, play a file back on the CAD model, or
move the CAD model live from the stream.

  record  python XPlane-Telemetry-CAD.py record flight.csv
  live    python XPlane-Telemetry-CAD.py live [--record flight.csv]
  play    python XPlane-Telemetry-CAD.py play flight.csv [--speed 1.0] [--loop]

X-Plane setup (Settings > Data Output): tick "Network via UDP" for rows
   3 Speeds, 4 Mach/VVI/G-load, 17 Pitch/roll/headings,
set "Send network data output" to this PC's IP and the port below (default 49001), and the data
rate to ~40 packets/s. The MSFS bridge (msfs2024_to_xplane_udp.py) and udp_telemetry_sender.py can
be pointed at this port too. Also accepted: the text format "X;time=..;pitch=..;roll=..;g_load=..".

Recorded files hold the raw telemetry (CSV: t, pitch, roll, heading, g_load, vvi, speed, mach), so
a recording can be played again with different motion-cue settings.

Motion cue (telemetry -> platform pose), same idea as the Teensy firmware plus heave:
  roll / pitch  = tilt scale x aircraft roll / pitch, clamped to +-tilt limit
  heave         = washout(heave gain x (g_load - 1)): a high-pass filter, so sustained g returns
                  the seat to centre; clamped to +-heave limit
A pose the platform cannot reach (ball joint > 20 deg, motor limit) is scaled down until it fits.

Axes: flight direction = CAD +x, y left, z up (SimMotion_cpl; Motor_1 at the rear, CAD -x). Heave +
= up, roll + = right wing down (-y side down), pitch + = nose up (+x side up); the motor layout is
read from the CAD on start. For SimMotion_v6 (seat facing CAD -x) give --front -x.

CAD: SolidCraft started with --control 7878 and the assembly (SimMotion_cpl) as the active tab. The model is
moved with the fast display (cad_tripod_fast.py, ~30 fps); on exit (Ctrl+C) it shows its real state
again. Do not save or edit the design while this runs. --forward HOST:PORT also passes every packet
on unchanged (e.g. to the Teensy at 10.0.0.2:49001), so rig and CAD move together.
"""

from __future__ import annotations

import argparse
import csv
import math
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import tripod_kinematics as tk_model

FIELDS = ["t", "pitch", "roll", "heading", "g_load", "vvi", "speed", "mach"]
LEGS = [("Motor_1", "Ball_1"), ("Motor_3", "Ball_3"), ("Motor_2", "Ball_2")]   # model leg -> CAD
MOTORS = ("Motor_1", "Motor_2", "Motor_3")


# ------------------------------------------------------------------ telemetry
def parse_packet(data: bytes) -> dict | None:
    """X-Plane DATA* packet or 'X;key=value;...' text -> telemetry dict (None if not usable)."""
    if data[:5] in (b"DATA*", b"DATA\0"):
        body = data[5:]
        if not body or len(body) % 36:
            return None
        s: dict = {}
        for off in range(0, len(body), 36):
            idx, *v = struct.unpack_from("<i8f", body, off)
            if idx == 3:
                s["speed"] = v[0]
            elif idx == 4:
                # X-Plane: [Mach, -, VVI, -, G normal, G axial, G side, -];
                # project senders (udp_telemetry_sender / MSFS bridge): [Mach, VVI, G]
                xplane_layout = any(abs(x) > 1e-6 for x in v[4:7])
                s["mach"] = v[0]
                s["vvi"] = v[2] if xplane_layout else v[1]
                s["g_load"] = v[4] if xplane_layout else v[2]
            elif idx == 17:
                s["pitch"], s["roll"], s["heading"] = v[0], v[1], v[2]
        return s if "pitch" in s and "roll" in s else None
    if data[:2] == b"X;":
        s = {}
        names = {"pitch": "pitch", "roll": "roll", "yaw": "heading", "g_load": "g_load",
                 "vvi": "vvi", "speed": "speed", "mach": "mach"}
        for item in data[2:].decode("ascii", "replace").strip().split(";"):
            key, _, value = item.partition("=")
            if key in names:
                try:
                    s[names[key]] = float(value)
                except ValueError:
                    return None
        return s if "pitch" in s and "roll" in s else None
    return None


class Cue:
    """Telemetry -> platform pose (heave mm, roll deg, pitch deg)."""

    def __init__(self, args):
        self.a = args
        self.reset()

    def reset(self):
        self.t_prev = self.x_prev = None
        self.hp = 0.0

    def step(self, s: dict) -> tuple[float, float, float]:
        a = self.a
        x = a.heave_gain * (s.get("g_load", 1.0) - 1.0)        # mm, 1 g = level flight
        if self.t_prev is not None:
            dt = max(1e-4, s["t"] - self.t_prev)
            k = a.heave_washout / (a.heave_washout + dt)       # 1st-order high-pass
            self.hp = k * (self.hp + x - self.x_prev)
        self.t_prev, self.x_prev = s["t"], x
        clamp = lambda v, lim: max(-lim, min(lim, v))          # noqa: E731
        return (clamp(self.hp, a.heave_limit),
                clamp(a.tilt_scale * s["roll"], a.tilt_limit),
                clamp(a.tilt_scale * s["pitch"], a.tilt_limit))


# ------------------------------------------------------------------ platform model
class Platform:
    """Pose -> CAD motor angles via the kinematic model, scaled down until reachable."""

    def __init__(self, front: str, motor_azimuth: dict[str, float]):
        from cad_tripod_fast import model_leg0_azimuth
        self.g = tk_model.make_geometry({"leg0_azimuth": model_leg0_azimuth(motor_azimuth, front)},
                                        preset="cad_v6")
        self.limits = {m: (-self.g["crank_max"], -self.g["crank_min"]) for m in MOTORS}

    def motors(self, heave, roll, pitch):
        th = tk_model.inverse_kinematics(self.g, heave, roll, pitch)[0]
        if None in th:
            return None
        if max(tk_model.joint_angles(self.g, heave, roll, pitch)["ball_cone_deg"]) > \
                self.g["max_ball_angle"]:
            return None
        m = {LEGS[i][0]: -th[i] for i in range(3)}            # CAD + = lever tip down
        if any(not lo <= m[k] <= hi for k, (lo, hi) in self.limits.items()):
            return None
        return m

    def fit(self, pose):
        """(motors, factor): the pose, or the largest fraction of it the platform can reach."""
        m = self.motors(*pose)
        if m is not None:
            return m, 1.0
        lo, hi, best = 0.0, 1.0, self.motors(0.0, 0.0, 0.0)
        for _ in range(12):
            f = (lo + hi) / 2
            m = self.motors(*(f * v for v in pose))
            lo, hi, best = (f, hi, m) if m is not None else (lo, f, best)
        return best, lo


class CadOutput:
    def __init__(self, address: str):
        from cad_tripod_fast import FastTripodView
        from solidcraft_live import SolidCraftLive
        self.sc = SolidCraftLive(address)
        self.view = FastTripodView(self.sc, MOTORS)
        print("CAD:", self.view.start())

    def show(self, motors):
        try:
            self.view.show(motors)
        except ValueError as why:
            print(f"\nCAD: not shown ({why})")

    def close(self):
        try:
            self.view.stop()
        finally:
            self.sc.close()


# ------------------------------------------------------------------ receiving
class Receiver(threading.Thread):
    def __init__(self, args, cue: Cue | None, writer):
        super().__init__(daemon=True)
        self.args, self.cue, self.writer = args, cue, writer
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((args.bind, args.port))
        self.sock.settimeout(0.5)
        self.forward = None
        if args.forward:
            host, _, port = args.forward.rpartition(":")
            self.forward = (host, int(port))
        self.lock = threading.Lock()
        self.latest: tuple | None = None      # (sample, pose)
        self.packets = self.ignored = 0
        self.quit = threading.Event()
        self.t0 = None

    def run(self):
        while not self.quit.is_set():
            try:
                data, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            if self.forward:
                self.sock.sendto(data, self.forward)
            s = parse_packet(data)
            if s is None:
                self.ignored += 1
                continue
            now = time.monotonic()
            self.t0 = now if self.t0 is None else self.t0
            s["t"] = now - self.t0
            if self.writer:
                self.writer.writerow({k: (round(s[k], 5) if k in s else "") for k in FIELDS})
            pose = self.cue.step(s) if self.cue else None
            with self.lock:
                self.latest = (s, pose)
                self.packets += 1


def open_writer(path: str):
    f = open(path, "w", newline="", encoding="utf-8")
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    return f, w


def status(s, pose, factor, rate, fps):
    p = f"heave {pose[0]:+6.1f} mm  roll {pose[1]:+5.1f}°  pitch {pose[2]:+5.1f}°" if pose else ""
    cut = f"  scaled to {factor * 100:.0f} %" if factor < 0.999 else ""
    head = f"t {s['t']:6.1f} s" if rate is None else f"{rate:5.1f} pkt/s"
    sys.stdout.write(f"\r{head} {fps:5.1f} fps | aircraft pitch {s['pitch']:+6.1f}° "
                     f"roll {s['roll']:+6.1f}° g {s.get('g_load', float('nan')):5.2f} | {p}{cut}   ")
    sys.stdout.flush()


def run_live(args, record_path: str | None, use_cad: bool):
    f, writer = open_writer(record_path) if record_path else (None, None)
    cad = CadOutput(args.address) if use_cad else None
    platform = Platform(args.front, cad.view.motor_azimuth()) if use_cad else None
    rx = Receiver(args, Cue(args) if use_cad else None, writer)
    rx.start()
    print(f"Listening on UDP {args.bind}:{args.port}" + (f", recording to {record_path}" if f else "")
          + (f", forwarding to {args.forward}" if args.forward else "") + ". Ctrl+C to stop.")
    shown, frames, last_count, t_stat = None, 0, 0, time.monotonic()
    factor, fps, rate = 1.0, 0.0, 0.0
    t_end = time.monotonic() + args.duration if args.duration else None
    try:
        while t_end is None or time.monotonic() < t_end:
            with rx.lock:
                latest, count = rx.latest, rx.packets
            if cad and latest and count != shown:
                motors, factor = platform.fit(latest[1])
                cad.show(motors)
                shown, frames = count, frames + 1
            else:
                time.sleep(0.005)
            now = time.monotonic()
            if now - t_stat >= 1.0:
                rate, fps = (count - last_count) / (now - t_stat), frames / (now - t_stat)
                last_count, frames, t_stat = count, 0, now
                if latest:
                    status(latest[0], latest[1], factor, rate, fps)
                else:
                    sys.stdout.write(f"\rwaiting for telemetry ... ({rx.ignored} packets not "
                                     f"understood)   ")
                    sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        print("\nStopping ...")
        rx.quit.set()
        rx.join(2)
        if cad:
            cad.close()
        if f:
            f.close()
            print(f"Saved {rx.packets} samples to {record_path}")


def run_play(args):
    with open(args.file, newline="", encoding="utf-8") as f:
        rows = [{k: float(v) for k, v in r.items() if v not in ("", None)} for r in csv.DictReader(f)]
    if not rows:
        sys.exit(f"{args.file}: no samples")
    print(f"{len(rows)} samples, {rows[-1]['t'] - rows[0]['t']:.1f} s")
    cad = CadOutput(args.address)
    platform, cue = Platform(args.front, cad.view.motor_azimuth()), Cue(args)
    t_end = time.monotonic() + args.duration if args.duration else None
    try:
        while True:
            cue.reset()
            start, i, pose, frames, t_stat = time.monotonic(), 0, None, 0, time.monotonic()
            t_first = rows[0]["t"]
            while i < len(rows) and (t_end is None or time.monotonic() < t_end):
                now = (time.monotonic() - start) * args.speed + t_first
                while i < len(rows) and rows[i]["t"] <= now:      # run the cue on every sample
                    pose = cue.step(rows[i])
                    i += 1
                if pose is None:
                    time.sleep(0.002)
                    continue
                motors, factor = platform.fit(pose)
                cad.show(motors)
                frames += 1
                if time.monotonic() - t_stat >= 1.0:
                    status(rows[i - 1], pose, factor, None, frames / (time.monotonic() - t_stat))
                    frames, t_stat = 0, time.monotonic()
            if not args.loop or (t_end is not None and time.monotonic() >= t_end):
                break
        print("\nDone.")
    except KeyboardInterrupt:
        print("\nStopping ...")
    finally:
        cad.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="mode", required=True)
    rec = sub.add_parser("record", help="save the telemetry stream to a CSV file")
    rec.add_argument("file")
    live = sub.add_parser("live", help="move the CAD model from the stream")
    live.add_argument("--record", metavar="FILE", help="also save the stream")
    play = sub.add_parser("play", help="play a recorded file on the CAD model")
    play.add_argument("file")
    play.add_argument("--speed", type=float, default=1.0, help="playback speed factor")
    play.add_argument("--loop", action="store_true")
    for sp in (rec, live, play):
        sp.add_argument("--duration", type=float, default=0.0,
                        help="stop after this many seconds (default 0: until Ctrl+C)")
    for sp in (rec, live):
        sp.add_argument("--port", type=int, default=49001, help="UDP port to listen on (49001, as X-Plane sends it)")
        sp.add_argument("--bind", default="0.0.0.0", help="local address to listen on")
        sp.add_argument("--forward", metavar="HOST:PORT",
                        help="pass every packet on unchanged, e.g. 10.0.0.2:49001 (Teensy)")
    for sp in (live, play):
        sp.add_argument("--address", default="127.0.0.1:7878", help="SolidCraft control address")
        sp.add_argument("--front", choices=["-x", "+x"], default="+x",
                        help="CAD direction the seat faces (default +x; SimMotion_v6: -x)")
        sp.add_argument("--tilt-scale", type=float, default=1.0, help="platform / aircraft tilt")
        sp.add_argument("--tilt-limit", type=float, default=15.0, help="max roll/pitch, deg")
        sp.add_argument("--heave-gain", type=float, default=80.0, help="mm per g (0.5 g = 40 mm)")
        sp.add_argument("--heave-washout", type=float, default=1.0,
                        help="high-pass time constant, s (heave returns to centre)")
        sp.add_argument("--heave-limit", type=float, default=40.0, help="max heave, mm")
    args = p.parse_args()
    if args.mode == "record":
        run_live(args, args.file, use_cad=False)
    elif args.mode == "live":
        run_live(args, args.record, use_cad=True)
    else:
        if not Path(args.file).exists():
            sys.exit(f"{args.file} not found")
        run_play(args)


if __name__ == "__main__":
    main()
