# SimMotion 6 – 3-DOF kinematic model (heave / roll / pitch)

Reference implementation: [python/tripod_kinematics.py](../python/tripod_kinematics.py)
(pure `math`, no numpy, so it ports 1:1 to Teensy C++).

```powershell
python python\tripod_kinematics.py                      # self-test + report, current CAD (cad_v2)
python python\tripod_kinematics.py --preset cad_estimate --ball-mode clevis   # earlier estimate
python python\tripod_kinematics.py --preset skeleton    # old skeleton geometry (cross-check)
python python\tripod_kinematics.py --geometry my.json   # your own dimensions
python python\tripod_kinematics.py --ik 20 10 -5        # heave mm, roll deg, pitch deg -> cranks
```

---

## 1. What kind of mechanism this is

The arrangement looks like a delta robot (three rotary motors 120° apart, cranks, rods),
but it does something different:

| | Delta robot (Clavel) | This rig: **3-RRS** |
|---|---|---|
| Rod | parallelogram (4 ball joints) | single rod |
| Platform DOF | x, y, z (orientation locked) | **z, roll, pitch** (x, y, yaw parasitic) |
| Use | pick & place | motion platform |

Each leg is **R – R – S**:

1. **R**: motor/gearbox output shaft. Its axis is *tangential* (it lies along the circle around the rig).
2. **R**: hinge at the crank tip, **parallel to the motor shaft**. The rod can only swing in the
   vertical radial plane of its leg.
3. **S**: spherical joint at the platform. This can be a rod end/Unibal, or a U-joint plus an axial swivel bearing.

Gruebler/Kutzbach count: 8 bodies, 9 joints, joint freedoms 3 × (1+1+3) = 15

```
M = 6 (n − j − 1) + Σf = 6 (8 − 9 − 1) + 15 = 3   ✔  (heave + 2 tilts)
```

### ⚠ The joint choice decides whether the rig works at all

| Leg joints | Σf per leg | Platform DOF | Result |
|---|---|---|---|
| R – R(∥ shaft) – S | 5 | 3 | **correct** (current CAD) |
| R – S – S (rod ends at both ends) | 7 (1 idle spin) | 6 | platform floats in x, y, yaw → **unusable** |
| R – U – S (U-joint at the crank) | 6 | 6 | same problem → **unusable** |
| R – R – U (U-joint at the seat, no swivel) | 4 | 0 | **locked**, cannot move |
| R – R – U + axial swivel on the rod | 5 | 3 | correct, **allows the largest tilt** (U-joints reach ±35–45°) |

So if you want universal joints for large angles, put them at the **seat end** and add a
**rod-axis swivel** (an axial bearing in the rod, or a rod end whose bolt is along the rod).
The crank-end joint must stay a **plain hinge parallel to the motor shaft**. This hinge is
also what stops the seat from sliding sideways or yawing.

**The current CAD (hinge + U-joint at the seat) needs this swivel.** Orient each U-joint
so that **axis 1 (rod side) is parallel to the crank hinge** and **axis 2 (platform side)
points radially**. The mismatch a plain U-joint would have to absorb is then only second
order (0.1° at 5° tilt). The swivel needs only **about ±7°** over ±40 mm / ±20° (the model
prints it as `psi`). A plain bushing, a short axial bearing in the rod, or a rubber-bushed
U-joint is enough. A rigid U-joint with no swivel would bind and load the gearboxes in
torsion.

---

## 2. Frames and parameters

![Parameter sketch](3DOF_parameters_sketch.svg)

```
 base frame B:  x forward, y left, z up, origin at base centre
 leg i (i = 0,1,2):  azimuth φ_i = φ0 + 120°·i
     u_i = ( cos φ_i,  sin φ_i, 0)   radial, outward
     t_i = (−sin φ_i,  cos φ_i, 0)   tangential = motor shaft axis = crank-hinge axis

                       P_i  ● ball, radius r_p from platform centre
                           /|
                     L    / |
                         /  |
            C_i ●-------    |            leg plane (u_i, z)
               θ \ a        |
                  ● S_i     |  S_i = R_b·u_i + Z_b·z   motor shaft centre
      ←── inward (−u_i)     z
```

| Symbol | Meaning | `tripod_kinematics.py` key |
|---|---|---|
| R_b | base centre → motor shaft axis | `base_radius` |
| Z_b | height of motor shaft axis | `shaft_height` |
| a | crank length (shaft axis → crank-tip hinge axis) | `crank` |
| L | rod length (crank-tip hinge axis → ball centre) | `rod` |
| r_p | platform centre → ball centre | `platform_radius` |
| φ0 | azimuth of leg 0 (0° = leg in front) | `leg0_azimuth` |
| θ_i | crank angle: 0 = horizontal pointing inward, + = tip up | output |
| θ0 | crank angle at neutral | `neutral_crank` |

Crank tip: **C_i(θ) = S_i + a(−cos θ · u_i + sin θ · z)**

Platform pose: rotation **R**, position **p** of the ball-plane centre.
Ball i: **P_i = p + R·b_i**, with b_i = r_p·u_i (balls on the same azimuths as the legs).

---

## 3. Orientation: only "zero-torsion" tilts are reachable

Each crank-tip hinge keeps its rod, and so the ball, in the leg plane:

```
t_i · P_i = 0        i = 0, 1, 2          (3 constraint equations)
```

Expand t_i·R·b_i using the 120° symmetry. Sum the three equations; the leg sums Σcos φ_i
and Σsin φ_i (and the 2φ terms) vanish, and what remains is

```
r12 = r21
```

The 2×2 upper block of R must be symmetric. This is the **zero-torsion** condition
(Bonev's tilt-and-torsion angles with σ = 0). The platform can only **tilt about a
horizontal axis**. Write the desired platform normal as n = R·z = (nx, ny, nz). The unique
reachable rotation is then (singularity-free at n = z):

```
        ⎡ nz + ny²/(1+nz)     −nx·ny/(1+nz)     nx ⎤
  R  =  ⎢ −nx·ny/(1+nz)       nz + nx²/(1+nz)   ny ⎥
        ⎣ −nx                 −ny               nz ⎦
```

### Roll / pitch → normal

Aircraft roll φ (right wing down +) and pitch θ (nose up +) give the gravity direction the
pilot should feel. With x forward / y left / z up, R_euler = Ry(−θ)·Rx(φ):

```
n = ( −sin θ · cos φ ,  −sin φ ,  cos θ · cos φ )
```

The rig reproduces **n exactly**, and so the **gravity vector in the seat is exact**. That is
the part that matters for tilt coordination. Compared with the Euler rotation, it differs
only by a small rotation about the seat normal: the "parasitic yaw", about −φθ/2,
e.g. −2.0° at 15°/15°. You can't feel it.

---

## 4. Parasitic x, y – closed form

The three plane equations then fix the horizontal position of the platform centre.
In the leg-0 frame (normal rotated by −φ0: n′ = Rz(−φ0)·n):

```
x′ = r_p · (ny′² − nx′²) / (2 (1 + nz))
y′ = r_p ·  nx′ · ny′    / (1 + nz)
```

Rotate back by +φ0. This is second order in the tilt: about 5 mm at 15°/15° with r_p = 150 mm.
Heave z is the free third coordinate:

```
p = ( x, y, z0 + heave + h_pivot·(1 − nz) )
```

`h_pivot` (optional) raises the platform when tilted so that a point h above the ball
plane (e.g. the pilot's head) keeps its height. x/y cannot be compensated because there is
no DOF for them.

z0 (neutral height, all cranks at θ0):

```
z0 = Z_b + a·sin θ0 + √( L² − (r_p − R_b + a·cos θ0)² )
```

---

## 5. Inverse kinematics of one leg (closed form)

Leg-plane coordinates of the ball: ρ = u_i·P_i, ζ = P_i,z. Let

```
A = R_b − ρ ,   B = ζ − Z_b
|P − C(θ)|² = L²   ⇒   A·cos θ + B·sin θ = K ,   K = (A² + B² + a² − L²) / (2a)
M = √(A² + B²)

θ_i = atan2(B, A) + s · acos(K / M)        s = −1 (crank inward, rod above) = `branch`
```

* |K| > M → pose unreachable.
* |K| = M → crank and rod collinear (dead centre, boundary singularity).

Full IK per control tick: normal → R → (x, y) → three P_i → three θ_i.
That is about 60 flops plus 3 `atan2`/`acos`/`sqrt`, a few µs on a Teensy 4.1 at 1 kHz.

## 6. Forward kinematics (encoders → pose)

There is no convenient closed form. Use Newton on the IK with q = (heave, roll, pitch):

```
q_{k+1} = q_k + J(q_k)⁻¹ · (θ_measured − θ(q_k)),   J_ij = ∂θ_i/∂q_j  (numeric, central diff.)
```

Warm-started from the previous tick, 2–3 iterations give 1e-6 accuracy. The firmware uses this
only for the status/"RIG" report and plausibility checks. It is not needed in the control loop,
because the control loop runs in crank coordinates.

## 7. Velocity

θ̇ = J · q̇. The maximum pure-axis rate is ω_gear / max_i |J_ij|.
With 3000 rpm / 50 = 60 rpm at the gearbox output (CAD estimate geometry, neutral):
**heave ≈ 880 mm/s, roll ≈ 380 °/s, pitch ≈ 330 °/s**. That is far more speed than a seat
mover needs, and it means **you can trade speed for torque** (see §9).

## 8. Statics – rod forces, side loads, motor torque

A R-R-S leg can push on the platform only

* **along the rod**, with axial force f_a,i along unit vector e_i. The motor carries this.
* **perpendicular to its plane**, with lateral force f_t,i along t_i. Rod bending, the crank-tip
  hinge and the **gearbox shaft (axially)** carry this.

Six unknowns, six equilibrium equations (forces in metres/newtons):

```
Σ ( f_a,i e_i + f_t,i t_i ) + F_ext = 0
Σ P_i × ( f_a,i e_i + f_t,i t_i ) + M_ext = 0

F_ext = m (g_vec − a_cg),   M_ext = r_cg × F_ext − I·α
τ_gear,i  = f_a,i · ( e_i · ∂C_i/∂θ )        ∂C_i/∂θ = a (sin θ · u_i + cos θ · z)
τ_motor,i = τ_gear,i / (gear ratio · η)
```

Transmission angle μ_i = ∠(C_i − S_i, P_i − C_i). Ideal is 90°; the default limit is ≥ 25°.

## 9. Results

### Top joint since 2026-12-13: TBS12, 20° travel

The top joint is now a **TBS12** ball joint: ball Ø22, stud M12×1.75, housing M30×1.5. Its angular
travel is **20°** (stud axis to housing axis, in every direction). All calculations use
`max_ball_angle` = 20°. There is no separate 18° software limit any more.
* CAD check `cad/test_ball_joint.sc`: free to 20.9° in every direction (bolt neck on the bush opening).
* Current geometry `cad_v6`, crank limits widened to **−36…+50°** (model θ; CAD −50…+36°). Within heave
  ±40 mm, the ball joint (20°) is now the limit:

  | Quantity | Value |
  |---|---|
  | Heave (pure) | −71.6 / +87.6 mm (crank limits) |
  | Tilt at heave 0 | roll ±17.4°, pitch +16.2 / −20.1°, diagonals 16.6–19.0° |
  | Guaranteed tilt at heave −40 / 0 / +40 mm | 12.5 / 16.2 / 17.8° |
  | What limits the tilt | ball joint 20° (torque: no, even at rated torque) |

  (Before, with cranks −15…+14°: heave −31 / +29 mm and 11.7° guaranteed tilt, all limited by the cranks.)
* **Current since 2026-12-13: lever 100 mm, motor shafts at r 240** (`cad_v6`), crank limits θ −43…+53°
  (CAD −53…+43°; support_v4 chamfered so the lever clears it):

  | Quantity | Value |
  |---|---|
  | Heave (pure) | −69.7 / +76.2 mm |
  | Tilt at heave 0 | roll ±17.2°, pitch +16.0 / −20.0° |
  | Guaranteed tilt at heave −40 / −30 / 0 / +30 / +40 mm | 11.6 / 12.9 / 16.0 / 17.4 / 13.8° |
  | Limits | ball joint 20°; transmission 25° near +40 mm |
  | Torque | neutral gearbox 16.0 Nm (was 19.2); worst motor static 0.76 Nm, +0.5 g 1.65 Nm |
  | Heave speed at 4000 rpm | 419 mm/s (was 503) |
* The TBS16 results below (`cad_v2`, 18°) are history.

### 9-previous. Ball joint TBS16×1.5 (preset `cad_v2`) – decided 2026-11-28, replaced by TBS12 2026-12-13

The top joint is a ball joint TBS16×1.5:
* ball Ø27, M16×1.5 stud, M39×2 housing, ±20° swing
* stud **perpendicular to the platform**, software limit 18°
* it supplies all 3 rotations, so no swivel is needed

Neutral crank angle **10°** (chosen for this joint), joint-plane height 185 mm.
Other inputs as in 9a.

| Quantity | Value |
|---|---|
| Heave (pure) | −98 / +69 mm |
| Tilt at heave 0, worst direction | **15.4°** (roll ±16.4°, nose-down pitch 20.5°, diagonals 15.4–18.6°) |
| Tilt over heave ±40 mm, worst case | 12.8° |
| Guaranteed tilt vs heave −40 / −30 / 0 / +30 / +40 mm | 12.8 / 13.1 / 15.3 / 17.1 / 13.0° |
| What limits the tilt | ball-joint angle (18°) in almost all directions |
| Motor torque neutral / 15° static / +0.5 g heave | 0.23 / 1.12 / 0.67 Nm |
| Speed at 4500 rpm | heave 568 mm/s, roll 313 °/s, pitch 271 °/s |
| Rod force (tilt ≤ 12.5°, heave ±40) static / +0.5 g / 3 m/s² surge | −0.4…+0.7 / −0.5…+1.1 / −0.8…+1.4 kN |

Neutral crank sweep with this joint (guaranteed tilt at heave −40/−30/0/+30/+40 mm):
5° → 12.9/12.8/14.3/16.9/17.3 · 8° → 12.8/12.9/14.9/17.4/14.7 ·
**10° → 12.8/13.1/15.3/17.1/13.0** · 14° → 13.0/13.5/16.0/13.7/9.5.

Stud orientation (see [ball_joint_stud_orientation.svg](ball_joint_stud_orientation.svg)): at θ0 = 10° a stud along the rod gives nearly the same envelope (worst case 12.5° vs 12.8°; max bend 18.0° vs 17.8°). At θ0 = 5° the difference was about 2° (10.8° vs 12.9°). Perpendicular is chosen mainly because it needs no wedge or angled bore.

![Stud orientation](ball_joint_stud_orientation.svg)

### 9a. U-joint variant (superseded) – 2026-11-28

Geometry:
* lower radius R_b 225, upper radius r_p 120, crank 120, rod 120
* hinge at the crank, U-joint + swivel at the seat (U bend limit ±35°)
* **2 legs in front, 1 behind** (leg 0 at 180°)
* neutral crank **θ0 = 5°** (chosen by sweep), crank limits −40…+70°
* shaft height 45 mm assumed; it only shifts z

Load: 100 kg, CG 450 mm above the U-joint plane, **1:100**, η 0.85, **500 N pneumatic
cylinder** acting vertically at the platform centre.

| Quantity | Value | Limited by |
|---|---|---|
| Heave (pure) | −87 / +80 mm | crank limit −40° / transmission angle |
| Tilt at heave 0, worst direction | **24.3°** (+pitch); roll ±27°, −pitch 32° | U-joint total bend 35°, transmission |
| Tilt at heave ±35 mm | 20.4° guaranteed in every direction | shared crank travel |
| Speed (30 rpm at gearbox) | heave 380 mm/s, roll 209 °/s, pitch 181 °/s | |
| Motor torque, neutral | **0.23 Nm** (0.46 Nm without the cylinder) | |
| Motor torque, static tilt 10 / 15 / 20 / 25° | 0.81 / 1.11 / 1.43 / 1.84 Nm | rated 1.27 Nm |
| Motor torque at +1 g heave accel. | 0.69 Nm | |
| Lateral leg load at 3 m/s² surge | ±253 N on the two front legs | |
| Rod swivel needed (±40 mm, ±20°) | ±6.7° | |

Neutral crank sweep (crank limits wide open, worst direction):

| θ0 | heave − / + | tilt @0 | tilt @±25 mm | tilt @±40 mm | transmission |
|---|---|---|---|---|---|
| 0° | −112 / +90 | 23.2° | 20.2° | 17.9° | 97° |
| **5°** | −122 / +80 | 24.3° | 21.7° | 17.3° | 92° |
| 10° | −133 / +69 | 25.5° | 19.0° | 13.0° | 86° |
| 15° | −143 / +59 | 24.6° | 14.9° | 8.6° | 80° |
| 20° | −154 / +49 | 20.7° | 10.6° | 4.0° | 74° |

Conclusions:
* The torque problem is solved by 1:100 plus the cylinder. Sustained tilt up to about 17° stays
  within rated torque. Up to 25° is fine for short peaks (peak torque is about 3× rated).
* Lowering the CG relative to the U-joint plane is still the best extra margin.
* The neutral crank angle should be 0–5°, with the crank close to horizontal and the rod
  perpendicular to it. At larger θ0 the upward heave and the tilt-at-heave collapse.
* Check that the crank has room down to −40° (tip 77 mm below the shaft) without hitting the
  base.

### 9a-2. Top joint: single cardan coupling D20 × L42 (as in the CAD)

Requirements the model puts on it (operating envelope tilt ≤ 20°, heave ±35 mm, 100 kg,
CG 450 mm, 500 N cylinder, rod force + = compression):

| Requirement | Value |
|---|---|
| Total bend angle (rod vs. stud) | up to **34°** |
| Bend limit → guaranteed tilt at heave 0 / ±35 mm | 25°: 18.9° / 15.3° · 30°: 21.7° / 17.9° · 35°: 24.3° / 19.2° |
| Swivel about the rod axis | ±7° (the coupling has none) |
| Rod force, static | −740 … +1114 N |
| Rod force, +0.5 g heave / 3 m/s² surge / 3 rad/s² tilt acceleration | −1025…+1758 / −1134…+1869 / −1347…+1583 N |
| Lateral force (out of the leg plane) | up to about 520 N |

Consequences:
1. **The rods change between compression and tension** when the seat tilts. The high CG over
   the small 120 mm joint radius tips the platform, so the uphill leg has to pull it down.
   The cylinder does not prevent this. Any play in the cross pins and bores gives a **knock at
   every load reversal**, and you will feel it in the seat.
2. Small couplings like this are rated for **torque only**. Their bores are held by set screws
   or cross pins, which are not made for ±1–2 kN axial load. Check the datasheet. If there is
   no axial/radial rating, use a needle-bearing joint (DIN 808, size about D25–32) or a
   joint with a stated load rating.
3. **Swivel:** mount one bore on a turned journal with a bronze/PTFE bushing or a needle
   bearing. It must be axially fixed in **both** directions (shoulder plus washer/bolt), because
   the rod pulls as well as pushes.
4. Orientation: the rod-side pin is parallel to the crank hinge, the platform-side pin is
   radial, and the stud follows the neutral rod direction (about 5° outward from vertical), so
   the bend is centred in its range.
5. Lowering the CG reduces the force reversal a lot. The static rod force range is
   −740…+1114 N at CG 450, −439…+799 N at CG 300, −239…+589 N at CG 200.

### 9b. Earlier rough CAD estimate (preset `cad_estimate`)

Inputs: 100 kg moving mass, CG 450 mm above the ball plane, 1.27 Nm rated motor torque,
1:50, η = 0.85, no cylinder. The geometry is the **CAD estimate**, read from body bounding boxes:
R_b 230, Z_b 44.5, a 130, L 117, r_p 152, θ0 = 20°. **Phase 1 replaces these with measured values.**

| Quantity | Value | Limited by |
|---|---|---|
| Heave (pure) | −70 / +75 mm | crank limit / transmission angle |
| Tilt at heave 0 (rod-end bolt ∥ shaft, ±25° ball) | ±24–26° | **ball misalignment**, crank limit |
| Tilt at heave ±25 mm | ≈ 17° | heave and tilt share crank travel |
| Static motor torque, neutral | 1.08 Nm / motor | 85 % of rated just to hold the weight |
| Static motor torque at 15° tilt, CG 450 | **2.37 Nm** | > rated, sustained tilt will overheat |
| Same with 1:100 | 1.18 Nm | OK |
| Same with 1:50, CG 200 mm | 1.56 Nm | still > rated |

Cross-check against the old skeleton calculation (`--preset skeleton`): heave −37.9/+37.1 mm
and the speeds 471 mm/s, 186/215 °/s match
[FlightSim_Tripod_Calculations.json](../cad/FlightSim_Tripod_Calculations.json) exactly.
Pitch is 17.0° vs 17.4°. Roll comes out at 14.6° here vs 20° there, because this model holds
heave at 0 while the old calculation let heave float.

### Design lessons for the CAD

1. **Holding torque ≈ gravity moment × (a / r_p)**. Range and torque come from the same ratio,
   so scaling the rig up does not help. To hold a large tilt you must
   * **lower the CG relative to the ball plane.** Put the balls high, near the pilot's hip.
     This has the biggest effect.
   * **use more reduction.** 1:100, or a 1:2 belt/lever stage after the 1:50, halves the
     torque. You still keep about 165–190 °/s and 440 mm/s.
   * **add a counterbalance** (gas spring(s) under the seat or on the cranks) for the static
     weight. The motors then only work for dynamics and tilt. This removes the 1.08 Nm baseline.
2. **The top joint limits the tilt.** With a clevis/rod end whose bolt is parallel to the
   motor shaft, the misalignment equals the tilt about the axis normal to that bolt. A
   ±25° rod end therefore caps the tilt at about 25°. For more, use a U-joint plus rod swivel
   (§1).
3. **Heave and tilt share crank travel.** Set a budget in the motion cueing. Prioritise tilt
   (sustained cues). Heave is short-lived: wash it out and keep it at about ±25–40 mm.
4. **Lateral leg loads** are real. 3 m/s² surge gives about ±380 N on two legs, and rod root
   bending is about f_t·L. Size the rod, the crank-tip hinge and the gearbox axial load for them.
5. Keep μ in the range 60–120° near neutral. That gives the best force transmission and
   encoder resolution, and the most margin to dead centre.

Run the parameter sweep yourself by editing the geometry JSON and re-running the report.
The report prints the **limiting factor** for every direction, which tells you which CAD
dimension to change.

## 10. Firmware mapping (preview)

```
UDP telemetry (pitch, roll, vertical g)
   → motion cueing (scale, tilt limits, heave high-pass/washout)
   → q_cmd = (heave, roll, pitch)  → workspace limiter (shrink tilt until check_pose OK)
   → IK → θ_A, θ_B, θ_C (crank degrees)
   → existing per-axis PD + jerk-limited profiler (now in crank degrees, linkage factors removed)
   → step/dir.          Encoders (AS5600 on crank shaft) → FK → RIG status
```

Golden test vectors from this Python model will be used to verify the C++ port bit-for-bit.
