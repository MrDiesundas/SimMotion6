#!/usr/bin/env python3
"""Geometry and preliminary load estimates for the three-servo tripod.
Standard library only. All internal lengths are metres unless noted otherwise.
This is a conceptual calculation, not a safety or structural certification.
"""

import json
import math
from pathlib import Path

RS = 0.225
RT = 0.145
LC = 0.075
LR = 0.260
ZS = 0.230
LIMIT = math.radians(30.0)
SQRT3_2 = math.sqrt(3.0) / 2.0


def lower_radius(theta):
    return RS - LC * math.cos(theta)


def level_height(theta):
    radial = RT - lower_radius(theta)
    return ZS + LC * math.sin(theta) + math.sqrt(LR * LR - radial * radial)


def roll_height_a(alpha, theta_a):
    radial = RT * math.cos(alpha) - lower_radius(theta_a)
    remainder = LR * LR - radial * radial
    if remainder < 0.0:
        return None
    return (ZS + LC * math.sin(theta_a) + math.sqrt(remainder)
            - RT * math.sin(alpha))


def roll_height_b(alpha, theta_b):
    br = lower_radius(theta_b)
    dx = SQRT3_2 * (RT - br)
    dy = (br - RT * math.cos(alpha)) / 2.0
    remainder = LR * LR - dx * dx - dy * dy
    if remainder < 0.0:
        return None
    return (ZS + LC * math.sin(theta_b) + RT * math.sin(alpha) / 2.0
            + math.sqrt(remainder))


def roll_residual(alpha, theta_a, theta_b):
    ha = roll_height_a(alpha, theta_a)
    hb = roll_height_b(alpha, theta_b)
    return None if ha is None or hb is None else ha - hb


def roll_roots(theta_a, theta_b, low, high, step):
    roots = []
    a0 = low
    f0 = roll_residual(a0, theta_a, theta_b)
    count = int(math.ceil((high - low) / step))
    for index in range(1, count + 1):
        a1 = min(high, low + index * step)
        f1 = roll_residual(a1, theta_a, theta_b)
        if f0 is not None and f1 is not None:
            if abs(f0) < 1e-10:
                roots.append(a0)
            if f0 * f1 < 0.0:
                left, right = a0, a1
                f_left, f_right = f0, f1
                for _ in range(60):
                    middle = (left + right) / 2.0
                    fm = roll_residual(middle, theta_a, theta_b)
                    if f_left * fm <= 0.0:
                        right = middle
                        f_right = fm
                    else:
                        left = middle
                        f_left = fm
                roots.append((left + right) / 2.0)
        a0, f0 = a1, f1
    return roots


def best_roll(theta_a, theta_b, low, high, step, positive):
    roots = roll_roots(theta_a, theta_b, low, high, step)
    roots = [r for r in roots if (r > 1e-7 if positive else r < -1e-7)]
    if not roots:
        return None
    alpha = max(roots) if positive else min(roots)
    return {
        "angle_deg": math.degrees(alpha),
        "theta_a_deg": math.degrees(theta_a),
        "theta_b_c_deg": math.degrees(theta_b),
        "centre_height_mm": roll_height_a(alpha, theta_a) * 1000.0,
    }


def optimise_roll(positive):
    # Coarse bounded search followed by a local refinement. B=C by roll symmetry.
    best = None
    for ia in range(31):
        ta = math.radians(-30.0 + ia * 2.0)
        for ib in range(31):
            tb = math.radians(-30.0 + ib * 2.0)
            candidate = best_roll(ta, tb, math.radians(-60), math.radians(60),
                                  math.radians(0.5), positive)
            if candidate and (best is None or
                    (candidate["angle_deg"] > best["angle_deg"] if positive
                     else candidate["angle_deg"] < best["angle_deg"])):
                best = candidate
    centre_a = best["theta_a_deg"]
    centre_b = best["theta_b_c_deg"]
    centre_alpha = best["angle_deg"]
    for ia in range(31):
        ta = math.radians(max(-30.0, centre_a - 1.5) + ia * 0.1)
        if math.degrees(ta) > 30.0:
            break
        for ib in range(31):
            tb = math.radians(max(-30.0, centre_b - 1.5) + ib * 0.1)
            if math.degrees(tb) > 30.0:
                break
            candidate = best_roll(
                ta, tb, math.radians(centre_alpha - 1.5),
                math.radians(centre_alpha + 1.5), math.radians(0.05), positive)
            if candidate and (candidate["angle_deg"] > best["angle_deg"] if positive
                              else candidate["angle_deg"] < best["angle_deg"]):
                best = candidate
    return best


def pitch_limit():
    # Pure pitch has B and C at opposite angles. Symmetry requires
    # LC*sin(theta_b) = RT*sqrt(3)/2*sin(pitch).
    theta_b = LIMIT
    alpha = math.asin(LC * math.sin(theta_b) / (RT * SQRT3_2))
    br = lower_radius(theta_b)
    dx = SQRT3_2 * (br - RT * math.cos(alpha))
    dy = (br - RT) / 2.0
    height = ZS + math.sqrt(LR * LR - dx * dx - dy * dy)
    # A remains on the pitch axis; find its required angle from level_height.
    left, right = -LIMIT, LIMIT
    for _ in range(80):
        middle = (left + right) / 2.0
        if level_height(middle) < height:
            left = middle
        else:
            right = middle
    theta_a = (left + right) / 2.0
    return {
        "angle_deg": math.degrees(alpha), "theta_a_deg": math.degrees(theta_a),
        "theta_b_deg": math.degrees(theta_b), "theta_c_deg": -math.degrees(theta_b),
        "centre_height_mm": height * 1000.0,
    }


def closure_error_mm(angles_deg, height, roll, pitch):
    """Independently check all three rod lengths for a platform pose."""
    maximum = 0.0
    for index, angle_deg in enumerate(angles_deg):
        phi = math.radians(90.0 + 120.0 * index)
        theta = math.radians(angle_deg)
        br = lower_radius(theta)
        lower = (br * math.cos(phi), br * math.sin(phi), ZS + LC * math.sin(theta))
        local_x = RT * math.cos(phi)
        local_y = RT * math.sin(phi)
        upper = (
            math.cos(pitch) * local_x,
            -math.sin(roll) * math.sin(pitch) * local_x
                + math.cos(roll) * local_y,
            height - math.cos(roll) * math.sin(pitch) * local_x
                + math.sin(roll) * local_y,
        )
        distance = math.sqrt(sum((upper[i] - lower[i]) ** 2 for i in range(3)))
        maximum = max(maximum, abs(distance - LR) * 1000.0)
    return maximum


def main():
    mass = 100.0
    gravity = 9.81
    motor_torque = 1.27
    motor_power = 400.0
    ratio = 50.0
    efficiency = 0.85
    cg_height = 0.450
    inertia = 32.5

    heave_neutral = level_height(0.0)
    heave_low = level_height(-LIMIT)
    heave_high = level_height(LIMIT)
    roll_positive = optimise_roll(True)
    roll_negative = optimise_roll(False)
    pitch = pitch_limit()
    closure_errors = {
        "neutral": closure_error_mm([0.0, 0.0, 0.0], heave_neutral, 0.0, 0.0),
        "heave_low": closure_error_mm([-30.0, -30.0, -30.0], heave_low, 0.0, 0.0),
        "heave_high": closure_error_mm([30.0, 30.0, 30.0], heave_high, 0.0, 0.0),
        "roll_positive": closure_error_mm(
            [roll_positive["theta_a_deg"], roll_positive["theta_b_c_deg"],
             roll_positive["theta_b_c_deg"]], roll_positive["centre_height_mm"] / 1000.0,
            math.radians(roll_positive["angle_deg"]), 0.0),
        "roll_negative": closure_error_mm(
            [roll_negative["theta_a_deg"], roll_negative["theta_b_c_deg"],
             roll_negative["theta_b_c_deg"]], roll_negative["centre_height_mm"] / 1000.0,
            math.radians(roll_negative["angle_deg"]), 0.0),
        "pitch_positive": closure_error_mm(
            [pitch["theta_a_deg"], pitch["theta_b_deg"], pitch["theta_c_deg"]],
            pitch["centre_height_mm"] / 1000.0, 0.0, math.radians(pitch["angle_deg"])),
    }
    if max(closure_errors.values()) > 1e-5:
        raise RuntimeError(f"Rod closure validation failed: {closure_errors}")

    motor_speed = motor_power / motor_torque
    output_speed = motor_speed / ratio
    ideal_output_torque = motor_torque * ratio
    output_torque = ideal_output_torque * efficiency
    force_per_actuator = output_torque / LC
    total_force = 3.0 * force_per_actuator
    net_heave_acceleration = (total_force - mass * gravity) / mass
    max_heave_speed = LC * output_speed
    roll_moment = total_force * 2.0 * RT / 3.0
    pitch_moment = total_force * 2.0 * RT * SQRT3_2 / 3.0
    gravity_coefficient = mass * gravity * cg_height

    stroke = heave_high - heave_low
    acceleration_time = max_heave_speed / net_heave_acceleration
    acceleration_distance = max_heave_speed ** 2 / (2.0 * net_heave_acceleration)
    cruise_distance = max(0.0, stroke - 2.0 * acceleration_distance)
    if cruise_distance > 0.0:
        move_time = 2.0 * acceleration_time + cruise_distance / max_heave_speed
    else:
        move_time = 2.0 * math.sqrt(stroke / net_heave_acceleration)

    results = {
        "assumptions": {
            "servo_count": 3, "motor_power_w_each": motor_power,
            "motor_torque_nm_each": motor_torque, "gear_ratio": ratio,
            "gearbox_efficiency": efficiency, "servo_crank_limit_deg": 30.0,
            "moving_mass_kg": mass, "cg_above_joint_plane_m": cg_height,
            "roll_pitch_inertia_kg_m2": inertia,
        },
        "kinematics": {
            "neutral_joint_height_mm": heave_neutral * 1000.0,
            "heave_at_minus_30_mm": heave_low * 1000.0,
            "heave_at_plus_30_mm": heave_high * 1000.0,
            "heave_total_stroke_mm": stroke * 1000.0,
            "roll_positive": roll_positive, "roll_negative": roll_negative,
            "pitch_symmetric": pitch,
            "max_rod_closure_error_mm": max(closure_errors.values()),
            "rod_closure_errors_by_pose_mm": closure_errors,
        },
        "dynamics": {
            "inferred_motor_rpm": motor_speed * 60.0 / (2.0 * math.pi),
            "gearbox_output_rpm": output_speed * 60.0 / (2.0 * math.pi),
            "ideal_output_torque_nm_each": ideal_output_torque,
            "output_torque_nm_each_at_85_percent": output_torque,
            "vertical_force_n_each_at_neutral": force_per_actuator,
            "static_total_lift_n": total_force,
            "static_payload_kgf": total_force / gravity,
            "static_payload_safety_factor_on_100kg": total_force / (mass * gravity),
            "ideal_net_heave_acceleration_m_s2": net_heave_acceleration,
            "rated_neutral_heave_speed_m_s": max_heave_speed,
            "rated_neutral_roll_speed_deg_s": math.degrees(LC * output_speed / RT),
            "rated_neutral_pitch_speed_deg_s": math.degrees(
                LC * output_speed / (RT * SQRT3_2)),
            "neutral_roll_moment_nm": roll_moment,
            "neutral_pitch_moment_nm": pitch_moment,
            "neutral_roll_acceleration_deg_s2": math.degrees(roll_moment / inertia),
            "neutral_pitch_acceleration_deg_s2": math.degrees(pitch_moment / inertia),
            "cg_gravity_moment_nm_per_rad": gravity_coefficient,
            "gravity_moment_at_roll_limit_nm": gravity_coefficient * math.sin(
                math.radians(roll_positive["angle_deg"])),
            "gravity_moment_at_pitch_limit_nm": gravity_coefficient * math.sin(
                math.radians(pitch["angle_deg"])),
            "remaining_roll_moment_at_limit_nm": roll_moment - gravity_coefficient * math.sin(
                math.radians(roll_positive["angle_deg"])),
            "remaining_pitch_moment_at_limit_nm": pitch_moment - gravity_coefficient * math.sin(
                math.radians(pitch["angle_deg"])),
            "ideal_full_heave_stroke_time_s": move_time,
            "total_mechanical_power_w_at_85_percent": 3.0 * motor_power * efficiency,
        },
    }
    output = Path(__file__).resolve().parent.parent / "cad" / "FlightSim_Tripod_Calculations.json"
    output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(results, indent=2))
    print(f"\nWrote {output}")


if __name__ == "__main__":
    main()
