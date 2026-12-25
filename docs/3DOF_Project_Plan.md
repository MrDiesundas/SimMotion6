# SimMotion 6 – project plan: from today to a finished 3-DOF rig

Target: a seat mover with heave, roll and pitch, driven by 3 × 400 W servos with 1:50 planetary
gearboxes in a 3-RRS arrangement, carrying about 100 kg (pilot + seat). Controller: Teensy 4.1.
The math is in [3DOF_Kinematic_Model.md](3DOF_Kinematic_Model.md).

## Where we stand (2026-11-28)

| Area | Status |
|---|---|
| Firmware | 2-DOF (pitch/roll) V5.21 runs well: UDP telemetry, PD + profiler, e-stop, watchdog, M5Stack, UDP logger |
| CAD | 3-RRS assembly `cad/base_plate_cpl_motion.sc` with 3 servos, cranks, rods, Unibal top joints, sine motion study |
| Kinematics | **new:** `python/tripod_kinematics.py` (IK, FK, statics, limits, envelope), self-test passes |
| Electronics | schematic SimMotion_6 (2026-11-21); 3rd driver channel exists (old yaw) |
| Open | measured CAD geometry, torque margin (see below), motion cueing for heave, 3-DOF firmware |

**Findings from the model that drive the plan**

1. With 1:50 and CG 450 mm, holding a sustained 15° tilt needs about 2.4 Nm per motor,
   against 1.27 Nm rated. Gear ratio, CG height and counterbalancing must be settled in the
   CAD **before** buying or making parts.
2. The top joint limits the tilt (a ±25° rod end gives about 25° of tilt). For more, use a
   U-joint plus rod swivel.
3. The crank-tip joint must be a hinge parallel to the motor shaft. A U-joint or a spherical
   joint there would let the seat float.

---

**Update 2026-11-28, after the CAD data was supplied** (geometry 225/120/120/120, hinge +
U-joint, 2 legs front / 1 rear, 1:100, 500 N pneumatic cylinder):

* Torque is solved. Neutral needs 0.23 Nm and 15° static tilt needs 1.11 Nm, against 1.27 Nm rated.
* **Top joint decided: ball joint TBS16×1.5** (ball Ø27, M16×1.5 stud, M39×2 housing,
  ±20° swing). It replaces the U-joint, so no swivel is needed.
  * Mount the **stud perpendicular to the platform** (straight tapped hole, no wedge). At θ0 = 10° this
    is about as good as a stud along the rod (12.8° vs 12.5° worst case). See
    [ball_joint_stud_orientation.svg](ball_joint_stud_orientation.svg).
  * Software limit 18° (2° margin to the housing edge).
  * The ball joint, not torque, now limits the tilt.
* Neutral crank angle **10°** (rod 86° to the crank; best tilt for this ball joint). Neutral
  joint-plane height 185 mm; heave range −98 / +69 mm. The crank needs clearance down to −40°.
* Envelope: tilt ≥ 15.4° at heave 0 (roll ±16.4°, nose-down pitch 20.5°), ≥ 12.8° over heave
  ±40 mm.
* Still open: shaft height (only shifts z), crank mechanical limits, real CG, gearbox max input
  speed, drive torque-speed curve, ball-joint load rating and play.
* **Gearbox (2026-11-29): the PLF060 at 100:1 is too weak.**
  * It is rated 16 Nm (max 24 Nm), with 240 N radial and 220 N axial load.
  * The crank needs 60–80 Nm static and 100–135 Nm dynamic, plus 0.7–1.4 kN radial.
  * Options: PLF090 70:1 + external crank bearings, or PLF120 70:1
    (2026-12-24: PLF120 ruled out, gearbox inertia too high for the 400 W motor).
  * Set the drive torque limit to protect the gearbox. **Decision pending.**
* Motor: DB60-01330A6-A (400 W, 1.27/3.81 Nm rated/peak, 3000/6000 rpm rated/max, rotor
  0.52·10⁻⁴ kg·m²). Heave is limited by speed, not torque.

**Update 2026-12-13 – top joint changed to TBS12 (replaces TBS16×1.5):**

* **Top joint: ball joint TBS12**: ball Ø22, stud M12×1.75, housing M30×1.5.
  See [../components/TBS12.png](../components/TBS12.png).
* **Angular travel: 20°** (stud axis to housing axis, every direction; the drawing gives a 40° cone).
  From now on, all calculations, limits and checks use 20° (`max_ball_angle` = 20 in the
  `cad_v6` preset). There is no separate 18° software limit any more.
* CAD check (`cad/test_ball_joint.sc`, 2026-12-13): the stud is free up to 20.9° in every direction. The first
  contact is the bolt neck on the bush opening, so 20° leaves 0.9° margin.
* The mounting is unchanged: stud perpendicular to the platform, housing coaxial in the rod end.
* **Crank (motor) travel widened so that the ball joint, not the cranks, limits the workspace**
  (geometry `cad_v6` / SimMotion_cpl):
  * model θ **−36…+50°** (+ = crank tip up); CAD motor joints **−50…+36°**. Was −15…+14° / −14…+15°.
  * Envelope: guaranteed tilt **12.5° at heave −40 mm, 16.2° at 0, 17.8° at +40 mm**.
    At heave 0: roll ±17.4°, pitch nose-up 16.2°, nose-down 20.1°. Pure heave −71.6 / +87.6 mm.
  * This meets the Phase 0 tilt requirement (≥ 15° at heave 0, ≥ 12.5° over ±40 mm).
  * CAD check at 29 extreme poses (heave ±40 mm, tilt to the ball limit, motors up to −49.4 / +35.3°):
    no new collisions. Static motor torque is no limit (rated 1.27 Nm).
  * **Superseded the same day: lever shortened to 100 mm** (motor shafts r 260 → 240, neutral pose unchanged).
    Gearbox torque about −17 %, heave speed 419 mm/s at 4000 rpm (was 503). support_v4 got a 12 mm chamfer
    (`Lever_relief`) where the lever edge hit it. Crank limits θ −43…+53° (CAD −53…+43°), collision-free
    (33 poses). Guaranteed tilt 11.6° at heave −40, 16.0° at 0, 13.8° at +40 mm; heave −69.7 / +76.2 mm.
  * The cranks no longer keep the ball joint within 20° on their own. The firmware must check the ball angle
    every tick (`check_pose`), and the end stops go just outside −53…+43° (CAD, lever 100 mm).
* The earlier TBS16 entries below are history.

## Phase 0 – Requirements and safety concept (½ week)

* Fix targets. Agreed 2026-11-28, based on the kinematic model, the DB60-01330A6-A motor
  datasheet and 1:100. **Revised 2026-12-13** for the TBS12 joint, the 100 mm lever and the widened
  crank travel (geometry `cad_v6` = cad/SimMotion_cpl, checked in CAD at 33 extreme poses):

  | Requirement | Target | Rationale |
  |---|---|---|
  | **Drive geometry** | lever (crank) **100 mm**, motor shafts at **r 240** mm, z 65; push rod 186 mm (hinge → ball centre); ball circle r 143 | 100 mm instead of 120: about −17 % gearbox torque; crank tip stays at r 140, so the neutral pose is unchanged |
  | **Crank (motor) travel** | model θ **−43…+53°** (+ = tip up); CAD Motor_1..3 **−53…+43°**; end stops just outside | wide enough that, within heave ±40 mm, the ball joint (20°) limits the tilt, not the cranks; support_v4 relieved (`Lever_relief`) so the lever clears it |
  | Tilt (roll/pitch), guaranteed in every direction | **≥ 16° at heave 0, ≥ 15° from heave −10 to +30 mm, ≥ 11.5° over heave ±40 mm** | achieved: 11.6 / 12.9 / 14.1 / 15.1 / 16.0 / 16.7 / 17.2 / 17.4 / 13.8° at heave −40…+40 mm (10 mm steps); limit: ball joint 20°, near +40 mm the transmission angle 25° |
  | Tilt in favourable directions | roll ±17.2°, pitch nose-up 16.0°, nose-down 20.0° (at heave 0) | asymmetry from the 2-front/1-rear layout |
  | Sustained tilt | the full envelope (worst static motor torque 0.76 Nm < 1.27 Nm rated) | torque is not the limit |
  | Heave travel reserved for cues | ±40 mm (mechanical range −69.7 / +76.2 mm, crank limits) | tilt budget shrinks from 16° to 11.6 / 13.8° at the ends |
  | Workspace priority | tilt first; heave is scaled into the remaining ball/crank margin | firmware limiter, `check_pose` |
  | Ball-joint angle | **≤ 20°** (TBS12 travel; CAD free to 20.9°), enforced in firmware every tick | a stud hitting the housing edge under load can break |
  | Heave acceleration (incremental to 1 g) | **±0.5 g peak**, about 0.3 g typical | load factor 0.5…1.5 g; −1 g would be free fall |
  | Heave cue duration | 120–165 ms at 0.3–0.5 g | the onset is what is felt; then washout |
  | Heave washout return | below about 0.1 m/s² (40 mm in about 1.3 s) | below the vestibular threshold |
  | Heave vibration effects | ±0–3 mm, 5–20 Hz, added on top | runway, turbulence, touchdown; costs almost no travel |
  | Usable motor speed | 4000 rpm (gearbox rated input) → heave **419 mm/s**, roll 194 °/s, pitch 168 °/s at neutral (lever 100 mm) | max 6000 rpm, but torque falls near max speed; heave speed scales with the lever length |
  | Motor torque in heave cues | worst +0.5 g: **1.65 Nm** (< 3.81 Nm peak); neutral gearbox output 16.0 Nm per leg | includes rotor inertia and the 500 N support cylinder |
  | Moving mass | ≤ 110 kg, CG height measured | statics/torque assumptions |
  | **Base plate size** | **≤ 650 × 650 mm** (incl. motors, gearboxes, cranks, cylinder) | user requirement 2026-11-29 |
  | **Top plate (seat part) size** | **≤ 400 × 400 mm** | user requirement 2026-11-29 |
  | **Height base plate → seat part** | **min 200 mm, max 400 mm** (base plate top → top plate underside) | user requirement 2026-11-29 |

  * **Check against the size requirements (2026-11-29):**
    * **Base plate:** the current CAD plate is 700 × 700 mm → must shrink to 650. With the
      shaft circle R_b = 225, the front motors (tangential, φ 60°/300°) reach the 325 mm half-width
      once motor + gearbox are about 200 mm long. A bigger gearbox (PLF090/120) makes this tighter.
      Check in CAD: shorter motor/gearbox overhang, or motors on the inner side of the crank.
    * **Top plate:** 400 × 400 fits the joint circle r_p = 120 (ball housing Ø39 + rod end).
    * **Height** (assuming about 35 mm from ball centre to top plate underside, to be measured):
      * neutral 220 mm ✓; heave +40 → 260 mm ✓
      * heave −40 → 180 mm ✗
      * tilting lowers the plate edges further: 15° → 168 mm at the edge, 147 mm at the corner
    * Open question: does "min 200 mm" apply at neutral or over the whole motion? If over the
      whole motion, raise the neutral height by about 20–80 mm (higher Z_b or a stud spacer).
      Raising it costs no tilt, because geometry relative to the joint plane is unchanged.
      Otherwise reduce downward heave.
  * Check the planetary's maximum input speed against 4500 rpm (short-time).
  * Get the drive's torque-speed curve to confirm the torque available at 4500 rpm.
  * The rotor inertia (0.52·10⁻⁴ kg·m²) is about 40 % of the motor torque in a heave cue;
    the model includes it.
* Safety concept:
  * hardwired e-stop that removes drive power (STO if the servo drives support it)
  * mechanical end stops on every crank
  * seat lock/support for entry and exit
  * pinch-point guarding
  * defined behaviour on loss of UDP, encoder fault or watchdog
* **Exit:** a one-page requirements table, signed off by you.

## Phase 1 – Lock the geometry to the CAD (1 week)

*(This is phase 1 of the paused X-Plane bridge plan.)*
* Measure in SolidCraft: R_b, Z_b, a, L, r_p, leg azimuths, neutral crank angle, crank limits,
  joint axes. Write them to `python/tripod_geometry.json`.
* Calibrate the model against the CAD: drive the 3 revolute joints in SolidCraft to random
  angles, read the top-plate pose, and compare with the model's FK. Target < 0.1° and < 0.2 mm.
* **Exit:** `tripod_kinematics.py --geometry tripod_geometry.json` reproduces the CAD poses.

## Phase 2 – Mechanical design iteration (2–4 weeks; you, in CAD)

**Starting point: geometry proposal v3** ([3DOF_proposal_sketch.svg](3DOF_proposal_sketch.svg),
preset `proposal_v3` in `tripod_kinematics.py`):
* Leg: R_b 260, Z_b 95, crank 120, rod 180, r_p 150, θ0 5°, legs at 180° / 300° / 60°.
* Drives: right-angle planetary about 1:70, motors pointing inward under the seat.
* Meets the tilt, top-plate, base-plate and height requirements on paper.
* Verify the drive dimensions (motor length, gearbox head) in CAD.

Use the report's "limited by" column to decide what to change:
* **Torque:** pick one or more of: 1:100 gearbox, an extra 1:2 belt/lever stage, gas-spring
  counterbalance, a lower CG (ball plane high, near the hip).
  Re-run the statics with the real mass, CG and inertia.
* **Range:** crank/rod/radius proportions; crank-tip hinge parallel to the motor shaft.
  Top joint: TBS12 ball joint (20° travel), housing (M30×1.5) in the rod end, **stud (M12×1.75)
  perpendicular to the platform**, neutral crank 10°. Longer rods gain only about 1.5° (at 200 mm).
* **Ball joint (TBS12):** check the load rating against rod forces of −0.8…+1.4 kN (tilt ≤ 12.5°,
  heave ±40 mm, 3 m/s² surge) and choose a low-play version (preloaded seat), because the rod
  force reverses. Add a grease fitting or rubber boot.
* **Loads:**
  * rod buckling (compression peaks at dynamic heave plus tilt)
  * lateral leg force → rod bending, hinge bearing, **gearbox axial/radial shaft load**
    (check against the gearbox datasheet)
  * crank clamping on the 14 mm shaft (keyway/clamp, not a set screw)
* **Collisions:** sweep the reachable envelope in SolidCraft, including the pilot, pedals and
  monitor envelope.
* **End stops** just outside the software crank limits, with elastomer bumpers.
* **Exit:** frozen CAD, BOM, envelope report (tilt/heave/torque/speed), load table per part.

## Phase 3 – Motion cueing and simulation in Python (1–2 weeks, parallel to phase 2)

* `python/motion_cueing.py`:
  * tilt from sim pitch/roll (scaled, rate-limited)
  * heave from vertical g-load through a high-pass/washout filter, so short sink/rise
    illusions return to neutral
  * optional tilt coordination of surge/sway
* Workspace arbitration: priority to tilt; scale heave into the remaining crank travel
  (`check_pose`).
* `xplane_solidcraft_bridge.py`: replay of recorded X-Plane flights (DATA groups 17 and 4) →
  IK → SolidCraft animation and a plot of crank angle, torque and limit hits.
* **Exit:** tuned cueing parameters; recorded flights stay inside all limits, with torque ≤ rated
  (RMS) and ≤ peak (max).

## Phase 4 – 3-DOF firmware (2 weeks)

1. **C++ kinematics module** `src/motion/TripodKinematics.{h,cpp}`: IK (closed form), FK
   (Newton, warm start), `checkPose`. Test it against **golden vectors** exported from Python
   (`--export-vectors`), with a tolerance of 1e-4°.
2. **Axes become motors.** The three `AxisState` instances (pitch/roll/yaw) become motors A/B/C:
   * `positionDegrees` / `targetDegrees` in **crank degrees**
   * remove the linkage factors (`kPitchLinkageFactor`, `linkageAngleMultiplier`, ...)
   * set the encoder ratio to the real crank-shaft ratio
   * enable the 3rd driver channel
3. **Pose layer** between telemetry and axes:
   `telemetryTargetAt()` → cueing → `q_cmd` → limiter → IK → 3 crank targets.
   The existing interpolation, wash-in/out, soft-start and jump detection keep working,
   because they now act on crank targets.
4. **Telemetry:** add the heave/g-load channel to `UdpTelemetryReceiver` and the MSFS bridge.
5. **Limits:** check software crank limits, transmission angle and ball angle per tick. If a
   pose is unreachable, shrink the tilt (bisection on the tilt, a few IK calls) instead of
   clipping individual motors, which would distort the attitude.
6. **Step-pulse rate vs. motor speed.** `StepDirDriver` (software timer per axis) was measured
   reliable to about 14 kHz. Top motor speed = 14,000 × 60 / pulses per motor revolution.
   * Set the drive's electronic gear to about **190 pulses/motor rev**. That gives about 4500 rpm
     at 14 kHz and a crank resolution of 0.019° (0.04 mm at the crank tip), far finer than needed.
     140 pulses/rev would allow 6000 rpm.
   * Alternative: move step generation to hardware timers or FlexPWM for higher pulse rates.
     Re-measure the reliable pulse rate with three axes active.
   * Heave cueing in the firmware: high-pass/washout on n_z; limit the cue to ±0.5 g, ±40 mm and
     the speed limit; add the vibration channel.
7. **Homing/zero:** an absolute encoder zero for each crank at θ0; a neutral pose check via FK
   at start.
8. **Status:** RIG line reports both the pose (FK) and the 3 crank angles; update the M5Stack
   screen and loggers.
* **Exit:** HIL test on the bench (motors without linkage): the logged crank angles match the
  Python replay.

## Phase 5 – Mechanical build and bench bring-up (2–3 weeks)

1. Build the frame. Mount the motors and cranks, still **without** rods. Check direction,
   zero and limits for each motor.
2. Fit the rods and platform, **no load**: run the slow sine study, and measure the tilt with an
   inclinometer/IMU against FK (target < 0.5°).
3. Step up the **sandbag load**: 50 → 100 → 120 kg. Log the drive current or torque against the
   model's statics, and run a 30-minute thermal test at a typical flight profile.
4. Test the e-stop, power loss, UDP loss and encoder unplugging, all under load.
* **Exit:** test log; measured torque within ±20 % of the model; no thermal derating.

## Phase 6 – Integration, tuning, first flights (1–2 weeks)

* Tune the PD and profiler per motor under load; tune cueing gains in the sim.
* First occupied runs at reduced range (50 %), with a second person on the e-stop; then
  release the full envelope.
* **Exit:** release V6.0 firmware plus a parameter file; a short operating manual
  (start-up, e-stop, limits).

## Phase 7 – Wrap-up

* Update the README, CAD drawings and BOM; tag the firmware; archive the tuning parameters and
  test logs.

---

## Dependencies and order

```
P0 ─► P1 ─► P2 (CAD) ───────────► P5 build ─► P6
          └► P3 cueing (Python) ─► P4 firmware ┘
```

Phases 3 and 4 can run while the mechanics are being designed and built, because they only
need the geometry JSON. That JSON should be updated whenever the CAD changes.

## Decisions needed from you

1. ~~Torque solution~~ → 1:100 + 500 N pneumatic cylinder (decided 2026-11-28).
2. ~~Top joint~~ → ball joint **TBS12, 20° travel** (2026-12-13; replaces TBS16×1.5 with its 18°
   limit). Stud perpendicular to the platform. Replaces the U-joint, so no swivel is needed.
3. ~~Leg orientation~~ → 2 legs in front, 1 behind.
4. ~~Target envelope~~ → Phase 0 requirement table, agreed 2026-11-28, revised 2026-12-13
   (TBS12 20°, lever 100 mm, cranks −43…+53°): tilt ≥ 16° at heave 0 / ≥ 15° from −10 to +30 mm /
   ≥ 11.5° over ±40 mm, heave ±0.5 g, ±40 mm, 4000 rpm.
5. ~~Neutral crank angle~~ → 0° (lever horizontal) in the current CAD geometry (was 10° in `cad_v2`).
   ~~Crank end stops~~ → just outside CAD −53…+43° (model θ −43…+53°), decided 2026-12-13.
