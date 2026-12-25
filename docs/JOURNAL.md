# SimMotion 6 – project journal

Running history of the 3-DOF motion platform (heave / roll / pitch). The newest entry is at the
top. Each entry has: what was done, decisions, key numbers, files touched, open items, next steps.

Related documents:
* [3DOF_Project_Plan.md](3DOF_Project_Plan.md) – phases 0–7, requirements, decisions list
* [3DOF_Kinematic_Model.md](3DOF_Kinematic_Model.md) – derivation and results
* [3DOF_parameters_sketch.svg](3DOF_parameters_sketch.svg) – parameter sketch (side + top view)
* [../python/tripod_kinematics.py](../python/tripod_kinematics.py) – kinematic/static model
  (`python python\tripod_kinematics.py` gives a self-test and the envelope report)

---

## 2026-12-24 – Rig load analysis: the gearbox is the weakest point

* New: [Rig_Load_Analysis.md](Rig_Load_Analysis.md), `rig_forces.png`, `python/rig_load_analysis.py`. CAD unchanged.
* 100 kg, CG 450, gas spring 500 N, 1:100: gearbox torque 16.0 Nm neutral, 83 Nm at full tilt (still), 133 Nm with
  +0.5 g, 198 Nm with +0.5 g and a 3 rad/s² tilt cue. PLF060 1:100 is rated 16 Nm, maximum 24 Nm.
* Next weakest: 5 mm key, Ø14 gearbox shaft, gearbox radial load (431–664 N against 240 N). Lever, pin and rod are OK.
* Found: `push_rod_v4` has an Ø8.5 hole (M10 core), but the TBS12 stud is M12×1.75.
* Reducer candidate for the 60 mm / 14 mm motor: **Apex Dynamics AB090, 2-stage, 1:80** (order type AB090-080). Catalogue:
  120 Nm nominal, 216 acceleration, 360 emergency, radial 3250 N, motor side 60 square / 70 bolt circle / 50 pilot / shaft
  up to 14; output shaft 22, flange 90 square. Not ordered; price and delivery unknown.
* Correction: PLF120 is out. Its datasheet inertia (11.48 kg·cm²) needs more than the motor's 3.81 Nm peak at +0.5 g.
  Best of the PLF list: PLF090 1:70 with a support bearing, a drive torque limit of about 2.2 Nm and reduced fast motion.
* Motor may change too; AB090 is not available to private buyers. New `python/drive_selection.py` sweeps motor + PLF gearbox.
  Best match: **110 mm 1.5 kW motor (5 / 15 Nm) + PLF120 1:25** (210 / 315 Nm). 100 kg: gearbox peak 197 Nm, motor hold
  3.53 Nm, motor peak 10.9 Nm; 120 kg also passes. Radial 1240 N covers the estimated 1063 N.
  Compact option: 80 mm 1 kW motor + PLF090 1:40 (peak 8 % over at CG 450; needs a support bearing). PLF120 is out only
  for the 400 W motor. The seller's standard pairing 80 mm + PLF080 is too weak.
* Worm gearboxes checked (Motovario NMRV-P data, 1750 rpm input, 1:30, max Nm / side load N): 050 84 / 2660, 063 152 / 3478,
  075 229 / 4106, 090 410 / 4541. Efficiency running / starting: 063 76 / 45 %, 075 78 / 46 %. Backlash 075 18-24 arcmin.
  Fits an 80 mm servo only up to size 063 (one supplier's table), 075 needs the 110 mm motor. Not preferred: friction, backlash.
* Mains power (simulated, 3x 1 kW motor + PLF090 1:50, 100 kg, 75 W drive idle assumed): normal flight about 80 W average,
  violent motion about 210 W average and 500 W peak at the DC link. Motor nameplate power is not the consumption.
* DOFreality P4: 1000 W peak, 28 Nm, 150 kg pilot, 20 deg range; ball-screw ("SFU") drives. Motor type not published.
* Idea: ball screw 5 mm lead driven directly by the present 400 W motor: 830 N holding = 0.73 Nm, 1975 N peak = 1.75 Nm
  (+ about 0.5 Nm inertia), 250 mm/s at 3000 rpm. Needs about +-80 mm stroke, side guidance, a brake and new geometry.
* **New favourite: iRV-6E cycloidal (RV) reducer 1:109 with the present 60 mm 400 W motors.** Seller table: 70 Nm at 10 rpm, start/stop
  210, momentary 280 Nm, bearing moment 196 Nm, 1.2 arcmin, 3 kg. Rig (100 kg, CG 450): hold 83, peak 197 Nm, bearing moment
  104-132 Nm without an outer bearing; motor hold 0.95, peak 2.62 Nm (efficiency 0.8 assumed). 288 mm/s heave at 3000 rpm.
  Original Nabtesco RV-6E: D122 x 53, output 6x M8 on PCD 58, back-drives from 10 Nm. Above 100 kg: iRV-20E (D145, shaft too low).
* Open: drive decision, new servo drives, holding brake, size check in CAD, torque limit, TBS12 load rating.

## 2026-12-23 – Servo drive wiring (P100S-40N ↔ DSUB_P)

* New development doc [SimMotion_development.md](SimMotion_development.md), chapter "Servo
  drive / Interconnection": DSUB_P ↔ CN1 pinout with wire colours, connector pin views
  ([dsub9_male_DSUB_P.svg](dsub9_male_DSUB_P.svg), [dsub44_male_CN1.svg](dsub44_male_CN1.svg)).
* CN1 pin numbers come from the ATO P200S manual; they match all pins in the DVS brochure.
  DO2 (pins 33/34) = ALM, read on Teensy pin 26 (LOW = OK).
* The delivered cable SVCC-A6 has no E0V/E24V. Modify the D-sub 44 hood: bridge 44↔16, move
  the green wire from pin 7 to pin 43. Alternative: external 24 V.
* Jog wheel: M5Stack Unit Encoder (U135) on Port A (I2C 21/22, 0x40) in `axis_display`.
  * Click cycles P → R → Y. The M5Stack reads the encoder's count register every 30 ms and
    sends `J,<P|R|Y>,<ticks>`, but only with the link up and the drive enabled.
  * The Teensy (`blink_pin4`) turns that into pulse/dir:
    * 500 pulses per detent at 20 kHz, max 10 detents queued;
    * queued pulses are dropped as soon as EN_ON_DETECT goes LOW;
    * USB: `J,P,1` jogs, `?` shows the jog position counters.
  * Servo pulse/dir pins from the PCB: P 2/3, R 5/6, Y 29/33. ALM (DOX+): P 26, R 27, Y 28.
* **First drive test passed (P channel):** pulses, direction and SON checked on the scope and
  multimeter. The drive runs from the jog wheel and the e-stop drops SON.
  * Drive parameters: PA4 = 0, PA14 = 0, PA11 = 10000. PA53 must stay 0 (SON from DI1),
    otherwise the e-stop is bypassed.
* Open:
  * read the ALM inputs (pins 26/27/28) into the AX line, block the jog on an alarm;
  * speed ramp for the jog;
  * R/Y channels (same scheme);
  * real gear ratio → pulses per platform degree.

---

## 2026-12-22 – M5Stack axis display for the encoder test

* New M5Stack sketch `m5stack/sketches/axis_display/main.cpp`, env `axis_display` (COM6). It
  shows EN state, AS5048A angle, sensor status and AGC for P/R/Y. Upload with
  `pio run -e axis_display -t upload` from `m5stack/`.
  * Pinned to `espressif32@6.13.0`: the M5Stack lib 0.4.x doesn't build on Arduino-ESP32
    core 3.x. The old env `m5stack_core` isn't pinned yet and will fail the same way.
* Teensy test sketch `sketches/blink_pin4`:
  * sends `AX,<ms>,{en,deg,agc,flags}×3` on Serial1 every 100 ms (flags: 1 SPI_ERR,
    2 MAG_LOW, 4 MAG_HIGH, 8 COF, 16 OCF);
  * the EN outputs 4/8/30 follow EN_ON_DETECT (pin 32, 20 ms debounce): HIGH -> outputs HIGH
    (LEDs on);
  * USB commands: `?` gives the build stamp, mode and last AX line; `p` starts a UART pin test
    (pull test, then pin 1 at 10 Hz and pin 0 at 5 Hz); `u` goes back to UART mode.
* UART link: Teensy pin 1 (TX1) -> 1k R14 -> M5_RX -> DB_M5 pin 3 -> **M5Stack GPIO16 (RXD2)**.
  Teensy pin 0 (RX1) <- 1k R13 <- M5_TX <- DB_M5 pin 2 <- **GPIO17 (TXD2)**.
  * No data at first. Cause: the M5 sketch used RX 15 / TX 16, so GPIO16 drove the line high
    against the Teensy's TX. Fixed to RX 16 / TX 17. PCB and Teensy pins are OK (pin test
    passed). Confirmed working.
  * Only one of Teensy / M5Stack on USB at a time (the Teensy's VIN–VUSB link is not cut).

---

## 2026-12-20 – AS5048A encoder bring-up (SPI test sketch)

* New PlatformIO env `blink_pin4`: the standalone test sketch `sketches/blink_pin4/blink_pin4.cpp`.
  Upload with `pio run -e blink_pin4 -t upload`. The main firmware in `src/` is not affected.
  The sketch:
  * toggles pins 4/8/30 (on the PCB these are P/R/Y_EN_LV; correction 2026-12-23: they drive
    **only the RJ45 LEDs**, not the servo enable. SON is switched by the e-stop relay K1);
  * reads 3 × AS5048A every 100 ms: SPI mode 1, 1 MHz, read command then NOP, with parity check.
    Prints angle, magnitude, AGC and flags per channel.
* PCB SPI map (from the EasyEDA backup): SCK 13, MOSI 11, MISO 12; CS_P 10, CS_R 37, CS_Y 36.
  * 33 Ω series resistors on SCK, MOSI and the CS lines; SMF05C TVS on each jack; 10 kΩ pull-ups
    on all CS lines.
  * RJ45 pinout: 1 SCK, 2/5/6 GND, 3 MOSI, 4 MISO, 7 3.3 V, 8 CS.
* Problem: CS only went down to 1.4 V. Cause: the old **AS5048-TS_EK_DB demo board** has its own
  microcontroller acting as SPI master, which fights the Teensy. It can't be used as a plain
  sensor. The **AS5048A-TS_EK_AB adapter board** works: join its 3.3V and 5V pins and feed both
  from 3.3 V. Confirmed running.

---

## 2026-12-24 – Cycloidal reducer 1:100 for the 60 mm / 400 W servo

* New: `cad/cycloidal_reducer_100/` with 23 part files and the linked assembly `Cycloidal_100_cpl.sc`
  (84 placed parts; motor linked from `../ServorMotor_60mm_400W.sc`). Built by
  `python/cad_cycloidal_reducer.py` (dimensions at the top; a rerun overwrites these files).
* Concept: two 10:1 stages in series, output turns the same way as the motor. A single stage would need
  101 ring pins; the differential type circulates about 99x the output power (roughly half lost).
* Gear data (both stages, 4 identical discs): 10 lobes, 11 ring pins D10 on D100, eccentricity 2.5,
  8 output pins D10 on D62, disc 13 thick, needle cages K30x35x13, flank clearance 0.03.
  Disc B is the same part turned 90 deg.
* Size: 109 long, housing D136, mounting flange D160 (8x D6.6 on D148), output 8x M6 on D62 and
  register D30. About 6.5 kg without motor.
* Calculated (hand formulas, not FEM; efficiency 85 % assumed): about 108 Nm at 30 rpm rated, about
  320 Nm peak. Ring pin contact about 800 MPa rated, 1270 MPa peak: discs and pins must be hardened.
* Joints: 36, with 6 motion links; drive the joint `Input`. Checked: 9000 deg in = 90.0000 deg out.
* Overlap checks at 0 deg (some also at 57 deg): none inside the reducer. Disc against pins was checked
  numerically over 10 input turns (gap 0.030 constant) plus the CAD flank against that profile
  (max +0.0005), because the exact CAD check is too slow on the spline.
* Exploded view: `Cycloidal_100_exploded.sc` (saved view `Exploded`, camera `Exploded_side`), plus .png,
  numbered .png with parts list and .gif. Rebuild: `python python/cad_cycloidal_reducer.py exploded`.
* Open: motor model has no keyway and no M4 shaft thread (key and screw overlap it); bearing ratings,
  fits, seals/grease and thermal behaviour not worked out; no drawings.

## 2026-12-22 – Kugelgelenk: joints built

* `cad/kugelgelenk/_Kugelgelenk_kpl.sc`, with the parts left where the user had placed them
  (all at the origin):
  * rigid `Pfanne_in_Flansch` (kugelpfanne ↔ flansch, which is grounded)
  * rigid `Gegenhalter_an_Flansch` (gegenhalter ↔ flansch)
  * rigid `Stange_in_Kugel` (M8_gewindestange ↔ kugel)
  * **ball joint `Kugelgelenk`** (kugelpfanne ↔ kugel) at the sphere centre (0,0,0). It has
    three angles: yaw, pitch, roll. Yaw and roll both spin about the rod axis at pitch 0, so
    yaw picks the tilt direction and pitch the tilt amount.
* Tilt limit from `joint.find_limits`: the M8 rod touches the counter-holder's opening at
  pitch ±36.8°, at r 12.5, z −10. The limit is the same at yaw 0° and 45°, so it is a
  cone. Limit set: pitch −36.7…+36.7°. Yaw and roll are free.
* Checks:
  * 4 joints, no errors. Ball and rod have 3 dof; everything else is fixed.
  * A drive to pitch 50° is clamped to 36.7°, with no new interference.
  * The ball centre stays at the origin. Saved at neutral (0/0/0).
  * Backup: `_Kugelgelenk_kpl.before_joints_2026-12-22.sc`.
* Found:
  * The socket (kugelpfanne) overlaps the flange by about 2986 mm³ at z 15…20: the socket's
    Ø40 outside goes up to z 20, but the flange's Ø40 bore ends at z 15.
  * Ball ↔ rod overlap of 175 mm³: the M8 thread in the Ø6.8 tapped bore (as expected).
* Two SolidCraft windows had the assembly open; the joints were built in the one on port
  7878. The other window had no unsaved changes and has to reload the file.

## 2026-12-20 – Release: pose sliders as an .exe with the CAD data

* Output: `release\SimMotion_Pose_Sliders_2026-12-20\` (50 MB) and a .zip of it (48 MB), for
  someone else to study the kinematics. The recipient needs Windows and SolidCraft; Python is
  not needed. Contents:
  * `SimMotion-Pose-Sliders.exe`: Pose-Slider-GUI.py built with PyInstaller 6.22 (one file, no
    console).
  * `START_SolidCraft.bat`: opens `cad\SimMotion_cpl.sc` with `--control 7878`.
  * `cad\`: SimMotion_cpl.sc and the 28 designs it links to, found recursively. The links are
    relative, so the copy opens on its own.
  * `.cad_fast_signs.json`: the SimMotion_cpl entries only.
  * `python\`: model and GUI source. `docs\`: kinematic model write-up, sketches,
    coordinate systems.
  * `README.txt`.
* Rebuild with `python\.venv\Scripts\python.exe python\build_pose_slider_release.py`. Templates
  for README and bat are in `python\release_files\`. PyInstaller is now installed in
  `python\.venv`. `release/` is in `.gitignore`.
* Code changes needed for the frozen exe:
  * `cad_tripod_fast.py` keeps its state and sign files next to the .exe when frozen.
  * `solidcraft_live.py` finds `solidcraft-cli` in `%ProgramFiles%\SolidCraft` when it is not on
    PATH.
  * `solidcraft_live.py` starts `solidcraft-cli` without a console window.
* Privacy: in the copy of SimMotion_cpl.sc, the one absolute path (the seat mesh import source,
  with the Windows user folder) is reduced to `seat.sc`. The release, and the code inside the
  exe, contain no user name.
* Checks:
  * Release copy opened headless with access to the release folder only: 0 errors, all links
    found inside the release, 14 joints, motors 0°.
  * Live test from a copy of the release: the .bat opened the model. The exe, started from
    another folder, connected and placed its display moves. Closing the window dropped them,
    removed the state file and left the design unmodified.
  * Not tested by hand: dragging the sliders in the exe (same code as the verified script).
* The release copy still contains the extra top-level `holm:1`.

## 2026-12-20 – Holm mounted on the top plate

* `top_plate_cpl_v4`: `holm:1` moved by (+14.083, 0, −29.815). The plate lug (y 50…68,
  x −74.833…100, 18 thick) now sits centred in the holm's underside recess, which is 175 long
  (0.083 mm play at each end). The recess ceiling rests on the plate top (z 18), and the holm
  underside is flush with the plate underside (z 0).
* Rigid joint `Holm_on_plate` (top_plate_v4:1 ↔ holm:1). No free dof, no errors, no interference
  inside the plate assembly. Saved. Backup: `cad/top_plate_cpl_v4.before_holm_2026-12-20.sc`.
* SimMotion_cpl: the holm comes in nested as `top_plate_cpl_v4:1 / holm:2`. There are still
  14 joints, no errors, and the motors are still at 0°.
* Open items:
  * The holm overlaps the seat (≈234 cm³) and the pilot's pelvis/left thigh. Seat and pilot
    need to move, or the holm needs a cut-out.
  * SimMotion_cpl also has a separate top-level `holm:1` at (−140, 50, 270), which nearly
    coincides with the nested holm. It is probably a leftover; it has not been deleted.
  * ~~The plate has a mirrored lug at y −68…−50 but no second holm on it.~~ Done, see below.
* **Second holm:** in `top_plate_cpl_v4`, `holm:2` is a copy of holm:1 shifted −118 in y and
  sits on the mirrored lug at y −68…−50. The lug faces are exact mirrors of the first lug
  (x −74.833…100, y ±50/±68), so the fit is the same. Rigid joint `Holm2_on_plate`. No free
  dof, no errors, no new overlaps inside the plate assembly. Saved. Backup:
  `cad/top_plate_cpl_v4.before_holm2_2026-12-20.sc`.
  * In SimMotion_cpl it appears as `top_plate_cpl_v4:1 / holm:3`. Still 14 joints, no errors,
    motors 0°.
  * It overlaps the seat (≈234 cm³) and the pilot's pelvis, right thigh and right foot, the
    mirror image of the first holm.

## 2026-12-20 – Pose-Slider-GUI working again

* Two causes:
  1. **Leftover state file:** `python/.cad_fast_state.json` from an earlier run listed the old
     top plate occurrence (id 55). `component.revert_position` refuses unknown occurrences, so
     the engine's crash recovery stopped the start. Fixed in `cad_tripod_fast.py`: recovery
     reverts only occurrences that still exist, one by one as a fallback, and never blocks the
     start.
  2. **Piston moved:** `gas_spring_piston:1` (occ 200) had been moved into the re-inserted
     `top_plate_cpl_v4` component in SimMotion_cpl (unsaved tab change, probably a browser drag).
     The engine needs moving parts at the top level. Moved back with `occurrence.reparent`
     (parent 0); world position unchanged, 14 joints, no errors.
* Verified live: engine start OK (11 moving parts + gas spring strut); plate normal equals the
  model (0.000°) at three poses; GUI driver shows a pose in 22 ms; design unchanged after
  closing (motors −21.4365 / −21.4528 / −14.7049).
* SimMotion_cpl tab left **unsaved** (it also holds the user's own unsaved changes).
* Then set to the model's neutral pose (heave 0, roll 0, pitch 0 → all motors 0°; pinned via
  limits, limits −53…+43° restored). Check: all ball centres at z 250.976 (= model neutral
  height) and r 143.000, top plate level (0.0000°), gas spring 247.48 mm. Not saved.

---

## 2026-12-20 – Top plate re-inserted, its five joints rebuilt

* Symptom: the rig "collapsed" in `SimMotion_cpl` (seat and pilot fell to z −180). The whole
  `top_plate_cpl_v4` occurrence had been removed from SimMotion_cpl (no link, no feature), and its
  five joints were deleted with it: Ball_1/2/3, Rigid Joint1 (seat) and GasSpring_Top. Happened
  around 12:31, while `top_plate_cpl_v4` was edited and the new part `holm` was made.
* `top_plate_cpl_v4.sc` itself is intact, but its parts sit slightly differently than in the
  morning version: bushes 2/3 3–8 mm, plate body 3.4 mm.
* Fix:
  * Re-inserted `top_plate_cpl_v4` (linked, `structure: true`) at its old placement.
  * Recreated the five joints from the 11:56 backup (type, flip, angle, offset).
  * Each top-plate-side frame is anchored to its own nested part, with its old relation to
    that part: Ball_k → its TBS12 bush (Ball_2 ↔ bush 3, Ball_3 ↔ bush 2), Rigid Joint1 → plate
    body, GasSpring_Top → gas spring flange.
  * Frames set one at a time from plate-local coordinates. A batch of world frames went wrong,
    because each edit moves the plate before the next is converted.
  * Motors pinned back to the user's pose; limits −53…+43° restored.
* Verified:
  * Bolt balls in their bushes, seat and pilot on the plate body, gas spring top in its flange
    socket: all identical to the morning (≤ 2e-6 mm).
  * Motors −21.4365 / −21.4528 / −14.7049; levers and push arms unchanged; 14 joints, no
    errors or conflicts.
* The user's new `Sketch1` in SimMotion_cpl is kept. Saved; backup
  `cad/SimMotion_cpl.before_topplate_fix_2026-12-20.sc`.
* Lesson (also seen with Motor_1/2/3 today): SolidCraft 0.68 **deletes** joints whose references
  disappear (a removed component, deleted faces). After editing a linked part, check the joint
  count in SimMotion_cpl (14) before saving.

---

## 2026-12-20 – Motor labels moved out from under the angles

* The engraved labels (sketch `Motor_labels`, text links j1–j3, height 12, 1 mm deep) were under
  the bearing angles' feet. They are moved with `sketch.edit_text`, so they stay editable text.
  * `Motor_2` / `Motor_3`: anchor at block axes (0, 140), world (241.2, ±137.8), angles ±60°
    unchanged. They sit just past the bearing angle foot (ends at 125.4), ≥ 11.7 mm from the
    Ø10 holes.
  * `Motor_1`: at (0, 140) the seat's wide back would hide it from above. Moved to the rear plate
    edge instead: anchor (−325, 0), turned 90° (x −331…−316, y ±31). It is clear of the foot
    holes (x −276) and the corner holes.
* Sketch fully defined; plate volume unchanged. Top view: all three readable.
* Saved `Base_plate_v4`, `base_plate_cpl_v4` and `SimMotion_cpl` (14 joints, no errors).
  Backups `*.before_labels_2026-12-20.sc` / `*.before_label1_2026-12-20.sc`.

---

## 2026-12-20 – Base plate: old support holes removed

* `Base_plate_v4` Sketch1: deleted 16 Ø8 circles.
  * c6–c9 (block 1), c14–c17 (block 2), c10–c13 (block 3): the old `support_v4` pattern ±30/±70.
  * c18–c21: the stray fourth block's pattern, centred around (35, 61).
* Kept: the four corner holes (±310, ±310), the 24 Ø10 angle holes, the 4 M6 gas spring taps,
  the Ø50 centre bore and the lever cut-outs.
* Volume +20,106 mm³, exactly as expected; no new feature errors (the `Motor_labels` notice
  was there before).
* Side effect: Sketch1 now has 4 DOF (was 2). Two constraints went with the circles; the
  geometry is unchanged.
* Saved `Base_plate_v4`, `base_plate_cpl_v4` and `SimMotion_cpl` (14 joints, no errors, motors
  unchanged). Backups `*.before_oldholes_2026-12-20.sc`.
* The stray fourth motor block itself is still in `base_plate_cpl_v4` (not asked to delete).

---

## 2026-12-20 – Base plate: through holes for the motor block angles

* `Base_plate_v4.sc`: new feature `MotorBlock_M8_through`. It holds 24 × **Ø10 through holes**
  (M8 clearance, ISO 273 "loose", the same Ø10 as the angles' feet), 8 per motor block (motor
  angle + bearing angle, four each), on sketch `MotorBlock_foot_holes` (24 fixed points, 0 DOF).
* Positions are the angles' foot holes transformed by the motor block placements in
  `base_plate_cpl_v4`. Block axes: x ±36; y −48, −113 (motor angle) and 53, 118 (bearing angle).
  * Motor block 1, world x/y: (−276/−204; −48, −113, 53, 118).
  * Blocks 2 and 3 are the same pattern turned ±120°.
* Checks: volume −47,124 mm³ exactly as expected; all 24 holes go through 25 mm and sit on the
  foot positions; at least a 9 mm wall to any existing hole and 49.5 mm to the plate edge.
* No holes for the stray fourth motor block. The old support_v4 holes (Ø8 at ±30/±70 per block)
  are left in place, now unused.
* Saved `Base_plate_v4`, `base_plate_cpl_v4` and `SimMotion_cpl`. SimMotion has 14 joints, no
  errors, motors unchanged. Backups `*.before_footholes_2026-12-20.sc`.

---

## 2026-12-20 – Motor_1/2/3 recreated in `SimMotion_cpl`

* After the support swap was saved (11:17), SolidCraft had **deleted** `Motor_1/2/3`: their
  base-side references were faces of `support_v4`. The levers floated (6 DOF), and
  `Pose-Slider-GUI.py` stopped with "joint not found".
* Rebuilt with `joint.create` from the old definitions (read from
  `SimMotion_cpl.before_rodfix_2026-12-20.sc`): the same base and lever frames
  (origin/z/x), flip and angle, limits −53…+43°.
  * Values identical to before (−21.4365 / −21.4528 / −14.7049); nothing moved (≤ 1e-8 mm).
  * +1° lowers each lever tip (≈ −1.6 mm): the convention 0 = horizontal, + = tip down holds.
  * An as-built attempt was discarded: it ignores the given value (reads 0) and reverses the
    direction.
* Base side is now a fixed frame in `base_plate_cpl_v4` on the motor axis (as `Motor_2` already
  was), not tied to the angle's bore. It needs re-picking only if a motor block moves.
* Pose GUI verified live: connects, shows a pose in 33 ms; plate normal equals the model
  (0.000°) at three poses, computed from the actual start pose; design unchanged after
  closing.
* Saved. Backup: `cad/SimMotion_cpl.before_motorjoints_2026-12-20.sc`.
* Still open: new base plate holes for the angles' feet; the stray fourth motor block.

---

## 2026-12-20 – `motor_block_cpl`: support_v4 replaced by two angles

* Replaced `support_v4` with `support_angle_motor` and `support_angle_bearing` (inserted by the
  user near their place). Placed by the parts that stay:
  * Motor angle moved (0, −0.4, −2). Plate y −35.4…−25.4 (servo flange face as before), Ø50 bore
    on the motor axis, 4 × M5 at (±25, ±25), foot z −65.
  * Bearing angle moved (0, −4.6, 0). Plate y 25.4…35.4, Ø40 bore on the axis, bearing seated
    as before (2 mm proud on the outside), foot z −65.
* Both angles grounded. New rigid joints `Servo_on_angle` (motor angle ↔ servo, made as built)
  and `Bearing_in_angle` (bearing angle ↔ bearing). Old `Rigid Joint1/2` and `support_v4`
  deleted. No joint errors.
* Interference inside the block: only the M5 thread (56 mm³, as before) and the vendor servo
  shaft in the gearbox. `bearing_rod` stays unjointed, as before.
* Saved. Backup: `cad/motor_block_cpl.before_angles_2026-12-20.sc`.
* **Open:**
  * `Base_plate_v4` has holes only for the old support (Ø8 at ±30/±70). The angles' Ø10 foot
    holes (x ±36; y −48, −113, 53, 118 in block axes) land 18–48 mm from any base hole, so new
    holes are needed (design choice).
  * `base_plate_cpl_v4` and `SimMotion_cpl` are not saved yet (they had unsaved user changes).
    After saving, `Motor_1/2/3` will most likely lose their references (faces of the old
    support) and need re-picking on the new angle bores.
  * The stray fourth motor block (`motor_block_cpl:4`) is still in `base_plate_cpl_v4`.

---

## 2026-12-20 – SolidCraft starts in remote mode by default

* Windows user environment variable **`SOLIDCRAFT_CONTROL_PORT=7878`** is set, so every normal
  start (Start menu, taskbar, double-click on a .sc) listens on 127.0.0.1:7878.
  `cad/_Solidcraft_remote.bat` is no longer needed but still works.
* Tested with SolidCraft 0.68.0 (installed today, replacing 0.62.0): a plain start listens on
  7878. `solidcraft-cli mcp` doesn't open the port, so it can't take it from the app.
* Only one program can own the port, so a second SolidCraft instance can't also listen on 7878
  (not tested what it does then).
* Undo: Windows "Edit environment variables for your account" → delete
  `SOLIDCRAFT_CONTROL_PORT`.

---

## 2026-12-20 – Full check of `SimMotion_cpl` (SolidCraft 0.62.0, remote mode)

* Static: 14 joints, no errors, no conflicts, nothing floating; all 8 linked files current. The
  only geometry warning is the vendor servo STEP (HG-KNS23BJ, one surface "needs repair";
  harmless).
* Motion: 10 poses set exactly by pinning the motors to the IK angles (neutral, heave −53 / +60,
  roll ±15, pitch ±15, heave ∓40 with ±8.8/±8.8). Each pose was checked for interference against
  the saved user pose.
  * No new contact in any pose: moving parts are clear of each other and of the base.
  * Gas spring 194.5 … 307.5 mm, inside its 191…311 stroke.
  * Max ball angle (model) 18.5° at pitch +15.
* Expected overlaps (modelled threads / vendor models, no action):
  * TBS12 bush in joint_flange 1068 mm³ ×3; TBS12 stud in push rod 783 ×3.
  * M5 screws in levers 59 ×12 and in supports 56 ×4.
  * Servo spigot/shaft in gearbox 10 cm³ ×4.
  * TBS12 ball touching its housing (0 mm³).
  * Pilot segments overlapping each other (by design).
* **Problems found:**
  1. **Stray fourth motor block** `motor_block_cpl:4` in `base_plate_cpl_v4` at (20, 34.6, 65),
     oriented like block 2 but 200 mm further in (probably moved 200 instead of 20 mm). It
     belongs to no leg and collides with the gas spring base flange (7.0 cm³) and piston
     (3.5 cm³).
  2. **Pilot sits too low:** the pelvis block reaches 28 mm below the top plate's underside. It
     overlaps the seat (2.2 L) and the top plate (0.5 L), and touches the TBS12 bolt and bush,
     joint flange and gas spring top. This is the placement from 12-13 (H-point z 362.9).
  3. The seat mesh bodies (NAPT-KS52) can't be interference-checked (mesh); only the `seat`
     solid was.
* Both problems are reported to the user, not changed yet.

---

## 2026-12-20 – Rod hinge joints repaired after the push arm change

* After the push arm was adapted, `Rod_1/2/3` (lever ↔ `push_arm_cpl_v4` hinges) failed. Their
  push-arm side referenced a fork side face (`F94:link:4cc5…`) that no longer exists: the push
  rod's inner fork faces are now at ±24 mm (were ±25).
* Fixed in `SimMotion_cpl.sc` with `joint.edit … keep_in_place`. The push-arm side is now the
  midplane between the push rod's two inner fork faces, snapped to the push rod's Ø15 bore. It is
  picked on the nested occurrence `push_rod_v4:1` (paths [93,99], [105,99], [107,99]), because a
  pick on the push-arm assembly hits the bushes inside the bore.
* Result: no joint errors or conflicts, every joint value unchanged (no part moved), full solve
  clean. Backup before the fix: `cad/SimMotion_cpl.before_rodfix_2026-12-20.sc`.
* Note: SolidCraft must run with `--control 7878` (`cad/_Solidcraft_remote.bat`) for live work.
  This time the app ran without it, so the fix was made in a separate headless session
  (`solidcraft-cli mcp --headless --allow-path cad`).

---

## 2026-12-13 – Gas spring 8-19, stroke 120 (285 mm), and base flange seated

* Spring per the supplier drawing:
  * 285 ±2 mm extended between the thread shoulders, stroke 120 ±2, M8×10 thread both ends,
    rod Ø8, tube Ø19.
  * With the ball fittings (ball centre 13 mm beyond each shoulder), eye to eye is
    **191 … 311 mm**.
* `GasSpring_Stroke` limits are set to **191…311 mm**, so the CAD platform now stops at the
  spring's end stops.
* Base flange fix:
  * `Base_plate_v4.sc`: centre bore Ø54 → **Ø50** (parameter d21). The spigot now centres the
    flange.
  * `Base_plate_v4.sc`: 4 × Ø5 through holes, M6 tapping size (`GasSpringFlange_M6_tap_1…4`),
    on a 60 mm circle on the axes.
    The first try, counterbored M6 holes from below, broke into the Ø54 bore and was removed.
  * `gas_spring_flange.sc`: the 4 holes went Ø5 → **Ø6.6** (d7). M6 screws now go in from above.
    This also applies to the top flange.
  * `base_plate_cpl_v4.sc`: the flange moved down 5 mm, so its collar rests on the plate top
    (z 0) and the spigot goes into the bore to z −15. It is held by rigid joint
    `GasSpringFlange_fix`. No interference.
* The lower flange moves the base ball centre from z 10 to **z 5**. The spring joints were rebuilt
  without moving the user pose (L 295.24).
  * The spring now covers **heave −56.5 … +63.5** (0 → L 247.5); ±15° tilt is fine.
  * At −69 and +75 the CAD stops at the stroke ends.
* Top plate fixed the same way:
  * `top_plate_v4.sc`: bore Ø54 → **Ø50** (d17).
  * `top_plate_v4.sc`: 4 × Ø5 through holes, M6 tapping size (`GasSpringFlange_M6_tap_1…4`),
    on a 60 mm circle on the axes.
  * In `top_plate_cpl_v4` the flange collar rests on the plate underside and the spigot goes
    15 mm into the 18 mm bore. Holes aligned, no interference. The ball stays 5 mm below the plate.
  * The old Ø6 holes at (±23, ±23) in Sketch1 are left in place and are now unused.
  * Screws go up from below through the flange. Through-tapped plate: the screws must not stick
    out above the 18 mm plate into the seat.
* **Gas spring flipped to rod-down** (manufacturer recommendation: it keeps the rod seal oiled).
  * Joints:
    * `GasSpring_Base`: base plate ↔ **piston** ball.
    * `GasSpring_Top`: top plate ↔ **cylinder** ball.
    * `GasSpring_Stroke`: cylinder ↔ piston. The value is still eye-to-eye, limits 191…311.
  * The ball centres are unchanged, so the kinematics and the spring window (heave −56.5…+63.5)
    are unchanged.
  * Checked: user pose unchanged; balls closed; slider = geometric length in every pose; CAD stops
    at the stroke ends; no collisions.
* Buckling check (Euler, pinned at both ends, Ø8 rod over the full length as a lower bound):
  * 4.3 kN at 311 mm, 11.4 kN at 191 mm, versus a spring force of about 0.4–0.6 kN. Not critical.
  * Risk: the motors can push about 3.6 kN per leg at peak torque. The firmware heave limit
    (about −53/+60) and a current limit must keep the spring off its end stops.
* `python/cad_tripod_fast.py` (used by Pose-/Sine-Slider-GUI) now moves passive **struts**:
  * A strut is any slider joint whose sides are ball-jointed to ground and to the plate; it is
    found automatically from the CAD joints.
  * Each frame, the ground side swings about its ball and the plate side swings and slides so
    its ball follows the plate.
  * `strut_text()` gives the ball-to-ball length and flags it outside the slider limits.
    Pose-Slider-GUI shows this in its status line.
  * Live test: both balls stay in their sockets (0.0000 mm) and the lengths equal the solver
    sweep; about 57 ms per frame.
* Open items:
  * An M6 cap-screw head (Ø10) on the 60 mm circle overhangs the collar's 2 mm edge chamfer.

## 2026-12-13 – Gas spring joints rebuilt for the adapted spring

* Adapted parts:
  * Balls r 16, centres 13 mm from each part origin.
  * Rod Ø8 × 100, bore 80 deep.
  * Top flange socket now 5 mm below the plate origin (was 10).
  * Eye-to-eye **171 (rod fully in) … 251 mm (rod at the bore top)**.
* The three joints were deleted and rebuilt the same way as before, with the same names, the
  slider value equal to the eye-to-eye length, and no limits.
  * Saved pose unchanged (plate z 242.4976, motors 10.514 / 7.606 / 7.753).
  * Balls closed (< 1e-8 mm). Current length 227.5.
  * No interference between the spring parts and the flanges.
* Required length: 173.5 (heave −69) … 242.5 (neutral) … 317.5 (heave +75).
  ±15° tilt barely changes it; the top ball tilts up to 15.5°.
  * The spring fits from heave −69 to about **+8.5 mm**.
  * Above that the rod would leave the bore: −31 mm at +40, −66 mm at +75.
* Open: limits on `GasSpring_Stroke` (171…251) would block the CAD rig above heave +8.5, so they
  are left off until the upper heave is decided.

## 2026-12-13 – Gas spring (500 N pilot weight compensation) jointed in `SimMotion_cpl`

* Joints:
  * `GasSpring_Base` – ball, base_plate_cpl_v4 (flange socket at (0, 0, 10)) ↔ gas_spring_cylinder.
  * `GasSpring_Top` – ball, top_plate_cpl_v4 (flange socket, 10 mm below the plate origin) ↔ gas_spring_piston.
  * `GasSpring_Stroke` – slider, cylinder ↔ piston. **The value is the eye-to-eye length**
    (ball centre to ball centre). It has **no limits** (see the size problem below).
* How it was built: the cylinder and piston were first placed on the socket-to-socket line,
  then the joints were made with the slider value equal to the real length. Otherwise the solver
  keeps the slider value and turns the motors to match it. Note that `joint.create` reads pick
  points in world coordinates at the moment it runs, so recompute them after each joint that
  moves parts.
* The spring is passive. Checked by driving the motors through IK poses: motors hold (≤ 0.001°),
  and the slider equals the geometric eye-to-eye length in every pose.
  * Required eye-to-eye length: **168.5 mm (heave −69) … 237.5 (neutral) … 312.5 (heave +75)**.
    Tilt barely changes it (±15° roll or pitch: 237.6).
  * Ball angles: top 0…15.8° (follows the plate tilt), base ≤ 0.8°.
* **Size problem:** the modelled parts give 250 mm (rod fully in) … 350 mm (rod 100 mm out).
  * At neutral the rod would need to sit 13 mm deeper than the bore bottom, and 81 mm deeper at heave −69.
  * The rig needs ≈ 165…315 mm eye-to-eye, i.e. ≈ 150 mm stroke at only ≈ 165 mm compressed length.
    A straight gas spring is about stroke + 60 mm long or more when compressed, so a vertical spring
    between the plates cannot cover full heave.
  * Options: lower the base mount (pocket below the base plate), mount it inclined or through a
    lever, or let it act only over part of the heave range.
* `python/cad_tripod_fast.py` (pending-move animation) does not move the gas spring parts yet.

## 2026-12-13 – Simplified jointed pilot model (`cad/pilot_simple.sc`)

* Source: ManikinLab M P05 seated workstation manikin (male 5th percentile, US civilian,
  stature 1631 mm, sitting height 864 mm, 61.8 kg; CC BY 4.0 "ManikinLab by D2Bridge"),
  imported as a mesh in `cad/pilot.sc` (Y up, Z forward, origin on the floor below the H-point).
* Rebuilt from primitives in rig axes (x forward, y left, z up), **origin = H-point**.
  15 components: Pelvis (grounded), Torso, Head (with eye markers), and per side Thigh,
  Shank, Foot, UpperArm, Forearm, Hand.
* Joints (all 0 = standing straight, so values are anatomical angles):
  Torso_recline (revolute, + = back), Neck_flex (+ = nod forward), Hip_L/R (ball),
  Knee_L/R (flexion 0…150), Ankle_L/R (+ = toes up, −50…+30), Shoulder_L/R (ball),
  Elbow_L/R (flexion 0…150), Wrist_L/R (ball).
* Segment lengths (joint to joint): thigh 392, shank 379, ankle above sole 95, trunk H-point to
  C7 507, upper arm 283, forearm 220, hand 180.
* Saved pose = the manikin's measured seated posture: recline 9.65°, knee 88.7°, elbow 80.8°.
  The joint centres match the sphere and axis fits on the mesh within 0.2 mm:
  knee (391, ±110, −12), ankle (390, ±80, −390), shoulder (−70, ±180, 445),
  elbow (51, ±243, 197), wrist (255, ±171, 238), head centre (−72, 0, 676),
  eye (6, ±32, 652) = 757 above the seat surface (z −105). Heel floor z −485, toe x 604.
* Workstation posture, not yet a pilot posture: next, pose with `joint.reach`
  (feet on the pedals, right hand on the cyclic grip) once the seat is placed on the rig.
  A 95th-percentile pilot should be added for the adjustment range.
* Generator: scratchpad `manikin/gen_pilot.py` (dimension table → SolidCraft batch;
  2nd argument = barefoot stature, scales every body dimension, shoe sole 18 mm fixed).
* **Rescaled to 1750 mm stature** (about a male 50th percentile), scale 1.0719 on the P05 set.
  The head sphere was raised 14 mm so its top meets the mesh head top, and the P05 set then
  stands 1632.6 mm barefoot. `cad/pilot_simple.sc` is now the 1750 version; the first P05
  version is kept as `cad/pilot_simple_p05.sc`.
  1750 pose (same joint angles): knee (419, ±118, −13), ankle (418, ±86, −418), heel floor
  z −518.5, shoulder (−75, ±193, 477), elbow (55, ±260, 211), wrist (273, ±183, 255),
  eye (6, ±34, 699), seat surface z −112.6. Joint centres are within 0.22 mm of the scaled targets.
  Segments: thigh 420, shank 406, upper arm 303, forearm 236, trunk 543.

* In `SimMotion_cpl`: `seat` (rigid on the top plate) and `pilot_simple_175` (linked from
  `cad/pilot_simple_175.sc`, posed by the user, H-point at (−29.3, 0, 362.9), tilted back 10°)
  are joined by the rigid as-built joint `Pilot_on_seat`; the pilot follows the platform.

## 2026-12-13 – Seat model: GSM converted to OBJ

* Source `components/seat/Furniture_Chairs-Stools-Benches_Fritz-Hansen_NAPT-KS52-SeatUph.gsm`
  (ArchiCAD GDL object, 3D script made of VERT/EDGE/VECT/PGON bodies).
* The GSM holds 3 variants via `par[1]`: 1 = chair 484 × 520 × 778 mm, 2 = chair 483 × 525 ×
  843 mm (taller back), 3 = only a bounding box (not converted).
* Output in `components/seat/`: `NAPT-KS52_seat_v1.obj/.mtl` (14 bodies, 21 102 faces) and
  `NAPT-KS52_seat_v2.obj/.mtl` (13 bodies, 7 643 faces). Units mm, Z up, origin on the floor
  at the chair centre, seat front towards −y (rig forward is CAD +x: rotate 90° about z).
  Materials dark_grey (upholstery), light_grey (legs).
* Mesh check: no out-of-range indices, every face agrees with its stored GDL normal. The
  upholstery body in v1 (120 open edges) and one frame body in v2 (78 open, 156 doubly-wound
  edges) are not closed (from the
  source model), fine for display, not watertight.
* Converter: scratchpad `gsm2obj.py in.gsm out.obj [variant]` (not yet in the repo).

## 2026-12-13 – test_ball_joint: TBS16 replaced by TBS12

- `cad/test_ball_joint.sc`: Joint_TBS16_bush (+ joint_sphere), joint_TBS16_bolt and CapturePosition1
  removed. joint_TBS12_bush:1 is now grounded, with its sphere centre (R11) at the origin and the opening
  at +z. joint_TBS12_bolt:1 ball centre is on the sphere centre and the stud points along +z.
- New ball joint `Ball` (joint.as_built, frame at the origin, z = stud axis). Values: yaw = lean
  direction, pitch = tilt, roll = spin. Bolt 3 DOF, no interference at 0°.
- Free tilt in the CAD: **13.0° in every direction** (12 directions, 30° steps, bisection to 0.1°).
  Contact: the bolt neck touches the bush's conical opening (23° half-angle, about Ø16.5 at
  z ≈ 7.2 above the ball centre).
- That is still short of the ±20° on the TBS12 drawing and the rig's need (up to 19.4°). Open: compare the
  bush opening and bolt neck with the TBS12 drawing (components/TBS12.png).
- **Redone after the part edits (08:06 bolt, 08:11 bush):** the bush opening is now a 47° cone
  (was 23°), the bush collar has three flats, and the bolt neck is a 26° cone. Free tilt is now **20.9° in
  every direction** (12 directions, 30° steps). Contact: the bolt's neck cone touches the bush's opening
  edge at r ≈ 9.4, z 6.6–8 (top face z 8); 0.55 mm³ at 21.5°. No interference at 0°.
  This meets the drawing's ±20° and the rig's 19.4° (margin 1.5°).
- **Decision (spec): top joint = TBS12, angular travel 20°.** From now on all calculations and limits use
  20° (`max_ball_angle` 20, already so in `cad_v6`). The 18° TBS16 software limit is gone. Updated:
  3DOF_Project_Plan.md (update block, requirement table, phase 2, decisions), 3DOF_Kinematic_Model.md §9,
  tripod_kinematics.py comment. The `cad_v6` envelope is unchanged (crank limits, not the ball, limit it:
  11.7° guaranteed at heave 0).
- Open: TBS12 load rating against the rod forces −0.8…+1.4 kN (smaller than TBS16). The SVG sketches still
  say TBS16 / 18°.
- **top_plate_cpl_v4: 3 × Joint_TBS16_bush replaced by joint_TBS12_bush** (linked, one component).
  - The joint_flange bore is already Ø28.5, the tap-drill size for M30×1.5.
  - Each bush: opening down (−z), the end of the M30 thread flush with the flange underside (z −10).
    That puts the whole 15.5 mm thread in the bore, with the 27 AF wrench section (4.5 mm) below.
  - Ball centres at (−143, 0, −6.5) and (71.5, ±123.84, −6.5), **2.5 mm lower than TBS16 (−4)**.
  - Rigid joints Bush_1..3 (flange ↔ bush); all parts 0 DOF. CapturePosition1 (old bush move) deleted.
  - Interference: only bush ↔ flange 1068 mm³ each (Ø30 thread in the Ø28.5 tapped bore, as modelled).
- **push_rod_v4:** Hole1 changed from M16×1.5 (Ø14.5 × 36) to **M12×1.75 (Ø10.2 × 28)** for the TBS12 stud.
- **push_arm_cpl_v4:** joint_TBS16_bolt replaced by joint_TBS12_bolt. Rigid joint to the rod, stud down,
  **ball centre kept at z 186**, so rod length L = 186 and the kinematics are unchanged.
  - Thread z 158…134: 16 of 24 mm engaged. The 8 mm exposed above the rod end leaves room for an M12 jam nut
    (7 mm), and the 28 mm hole lets the stud go further in.
  - Old CapturePosition1 deleted.
  - Interference: only the thread ring, 383.5 mm³ (π(5.8²−5.1²)·16 = 383.6).
- **SimMotion_cpl:** links reloaded. Ball_1..3 moved onto the TBS12 bush centres (plate frame z −6.5;
  edited with joint.edit `b: {occurrence, point (world), x, z}`).
  - Each edit moves the plate, so read the bush centre again right before the next edit.
  - Neutral (motors 0): all 6 ball centres at z 250.976 (as before). The plate is 2.5 mm higher:
    underside 257.476 (was 254.976).
  - Interference of the TBS12 parts at neutral, (+15/−14/−14) and (−14/+15/+15): only the threads
    (bolt↔rod 383.5, bush↔flange 1068 mm³). Bolt↔bush 0.02 mm³ is tessellation of the equal R11 spheres.
  - Stud-to-housing angle at (+15/−14/−14): 19.35° on leg 1 (model 19.4°), 16.25° on legs 2/3. That is under
    the 20° limit and the 20.9° CAD contact.
  - cad_tripod_fast.py reads the CAD at start, so the 2.5 mm plate shift needs no code change.
- All saved: push_rod_v4, push_arm_cpl_v4, top_plate_cpl_v4, SimMotion_cpl.
- **Crank travel widened until the ball joint limits** (decision 2026-12-13):
  - Model sweep with open cranks (only ball 20° and transmission 25°): within heave ±40 mm the cranks
    need θ −35.4…+49.6° (±30 mm: −31.4…+45.7; full stroke −63.6…+51.7 for −119/+89 mm heave).
  - Set `cad_v6` crank_min/max **−36 / +50** (was −15 / +14). SimMotion_cpl Motor_1..3 limits set to **−50…+36°**
    (CAD = −θ) and saved, so the Pose slider respects them.
  - New envelope: heave −71.6 / +87.6 mm; tilt at heave 0: roll ±17.4°, pitch +16.2 / −20.1°.
    Guaranteed tilt 12.5 / 16.2 / 17.8° at heave −40 / 0 / +40 mm, all ball-limited; torque (rated) not limiting.
    This meets the Phase 0 requirement (≥ 15° / ≥ 12.5°).
  - CAD collision check: 29 poses (pure heave ±40; max tilt in 8 directions at heave −40/0/+40; crank extremes),
    motors driven to the IK angles (up to CAD −49.4 / +35.3°). No new interference against neutral (50 baseline pairs).
  - Consequence: the ball-angle check in firmware is now essential. End stops just outside −50…+36° (CAD).
- **Study: shorter crank** (no change made yet). Motor shafts move inward by the same amount
  (base_radius = 140 + a), so rod, plate and neutral pose stay the same. Cranks unlimited, limits: ball 20°
  and transmission 25°. Workspace: heave ±40 mm × tilt min(15°, limit), 24 directions.

  | crank a | θ needed | guaranteed tilt at heave −40 / 0 / +40 | 15° reachable | motor Nm static / +0.5 g | gearbox Nm | heave mm/s |
  |---|---|---|---|---|---|---|
  | 120 | −35…+42 | 12.5 / 16.2 / 17.8 | 82 % | 0.91 / 1.83 | 139 | 503 |
  | 110 | −38…+48 | 12.1 / 16.1 / 16.0 | 80 % | 0.84 / 1.74 | 127 | 461 |
  | 100 | −42…+52 | 11.6 / 16.0 / 13.8 | 75 % | 0.76 / 1.65 | 116 | 419 |
  | 90 | −46…+53 | 11.1 / 15.8 / 11.5 | 71 % | 0.69 / 1.58 | 104 | 377 |
  | 80 | −52…+55 | 10.3 / 15.6 / 9.0 | 53 % | 0.61 / 1.51 | 93 | 335 |

  - Gearbox torque falls in proportion to a. Motor torque falls less, because rotor inertia counts more in heave cues.
  - Below about 105 mm the transmission angle (25°) limits the tilt at high heave.
  - Heave speed falls in proportion to a.
  - Practical lower bound ≈ 90–100 mm. Needs a CAD collision check at the larger crank angles first.
- **Lever shortened to 100 mm** (user decision):
  - lever_arm_thick_v4: d24 120 → 100. Tip bore at 100, boss to 115; the bolt and washers in
    lever_arm_thick_cpl_v4 followed.
  - Base_plate_v4: support holes d16 230 → 210 (holes at radial 210 / 270), lever slot outer end d17 220 → 200
    (slots r 70…200).
  - base_plate_cpl_v4: the 3 motor blocks moved 20 mm inward (captured); supports at r 240. Plate interference: 0.
  - SimMotion_cpl: links reloaded. Neutral pose unchanged (crank tip r 140, ball centres z 250.976, rods 0.924°).
  - `cad_v6`: crank 100, base_radius 240. Neutral gearbox torque 16.0 Nm (was 19.2).
  - Crank limits: needed θ −42.0…+52.3 for the ball-limited ±40 mm workspace. CAD collision check (33 poses):
    the **lever's lower edge hits the support inner wall (x −200, z ≈ 14) at +37.8° tip down (CAD)**. Up to
    +36.8° and over the whole tip-up range to −52.7° there is no new contact.
  - Set collision-free: model θ **−37…+53**, CAD Motor_1..3 **−53…+37°** (saved).
    Envelope: guaranteed tilt 8.5 / 12.7 / 14.1 / 15.1 / 16.0 / 16.7 / 17.2 / 17.4 / 13.8° at heave −40…+40
    (10 mm steps); heave −60.9 / +76.2 mm. Only heave −40 loses tilt (11.6 → 8.5°).
  - Open: give the support's inner wall a relief/chamfer at the bottom to allow +43° (then 11.6° at −40).
  - **Done: support_v4 chamfer `Lever_relief`**, 12 × 12 mm on both top edges of the 15 mm base where the lever
    swings (local x ±40, z −50, 50.8 mm between the bearing walls). It removes 7315 mm³ (volume 283674 → 276359).
    The change went through motor_block_cpl → base_plate_cpl_v4 → SimMotion_cpl (all saved).
    The lever is now clear of the support beyond +60° tip down.
  - Limits back to model θ **−43…+53**, CAD Motor_1..3 **−53…+43°**. Collision check (33 poses, incl. pure heave
    at the crank limits −69.5 / +76 mm, motors up to +42.9 / −52.7°): **no new contact**.
  - Final envelope (lever 100): guaranteed tilt 11.6 / 12.9 / 14.1 / 15.1 / 16.0 / 16.7 / 17.2 / 17.4 / 13.8°
    at heave −40…+40 (10 mm steps); heave −69.7 / +76.2 mm; roll ±17.2°, pitch +16.0 / −20.0° at heave 0.

## 2026-12-12 (night) – TBS16 ball-joint tilt range (test_ball_joint)

- Ball joint `Ball` (bush grounded, flipped; bolt driven). Joint values: yaw = lean direction,
  pitch = tilt, roll = spin of the stud about its own axis.
- Free tilt in the CAD: **9.0° in every direction** (12 directions, 30° steps). The drawing (TBS12) gives ±20°.
- Contact: the stud neck (about Ø16.5 between z 10.7 and 13.7 above the ball centre) hits the
  housing lip (opening Ø20.1 at z 10, small chamfer). Calculated: 9.6°, which matches.
- With a Ø12 neck (as on the TBS12 drawing), the same lip gives 20.2°. The collar cone then clears the top face by only about 0.1 mm.
- The rig needs up to 19.4° (extreme poses; `max_ball_angle` 20), so the current CAD would collide.
- Open: check the real TBS16 datasheet (neck Ø, opening, angle). Then fix the bolt model or limit `max_ball_angle`.

## 2026-12-12 (evening) – Collision check at the extreme poses (SimMotion_cpl)

* Real joints driven (all three motors iterated, ball gaps 0) to 14 extremes: heave +28 / −30 mm,
  roll ±13.2°, pitch +12.2 / −11.7° (model limits: motors −14…+15° CAD, ball ≤ 20°) and all 8
  motor corners {−14, +15}³; `inspect.interference` compared with the neutral pose.
* **No collision** of levers, forks, rods, supports, base plate (lever cut-outs) or top plate in
  any of the 14 poses.
* **Only new contact: ball stud hex/neck ↔ housing lip** (`joint_TBS16_bolt` ↔
  `Joint_TBS16_bush`), starting at ≈ 10–11° rod-to-plate angle: pitch −11.7° 0.02–0.2 mm³,
  roll +13.2° 0.4–2.8 mm³, corner +15/−14/−14 (19.4°) 19 mm³. The CAD ball joint allows only
  ≈ 10–11°, not the 20° the model assumes (max_ball_angle). Decide: check the real TBS16 tilt
  angle / stud neck, or set max_ball_angle ≈ 10° (smaller envelope).
* Baseline overlaps unchanged (stud through the sphere 10306 mm³ as modelled, bush ↔ flange
  1780 mm³, threads, servo internals).

## 2026-12-12 (later) – SimMotion_cpl (v4 parts) assembled with all joints

* `SimMotion_cpl`: base_plate_cpl_v4 (3 motor blocks on the plate holes, block 3 kept flipped),
  3 × lever_arm_thick_cpl_v4 on revolute **Motor_1..3** (shaft axis, centred between the
  support walls; 0° = lever horizontal towards the centre, + = lever tip down on all three),
  3 × push_arm_cpl_v4 on revolute **Rod_1..3** (fork mid-plane on the Ø10 bolt; 0° = rod
  vertical), top_plate_cpl_v4 on ball joints **Ball_1..3** (stud ball centre ↔ sphere centre).
* Neutral pose (motors 0°): plate level at z 254.976; rods lean 0.924° (ball circle r 143 vs
  lever tips r 140, hinge → ball 186). Loop test ±10° on all motors: ball gaps 0, no branch jump.
* top_plate_v4: Sketch1 plane turned −90° so one leg is on −x. Base_plate_v4: labels
  Motor_1..3 engraved 1 mm beside the supports (the plate has Ø100 lever cut-outs on the axes).
* Lessons: a ball joint made with `joint.create` and two point origins starts with the frames
  mated z against z and flips the plate; use `joint.as_built` with `at` on the bush, after the
  stud ball centre has been brought onto the sphere centre (rod leaned). `as_built` with `at` on
  the stud used the plate's own origin as b and wrecked the pose. Motor_2's midplane origin
  came out with a reversed axis; its support side is an explicit frame instead.
* `joint.drive` frees the other motors, so they drift; drive all three repeatedly to set a pose.
* Pose slider on SimMotion_cpl: python\.venv (numpy, `requirements-cad.txt`),
  `_START_POSE_SLIDERS.bat` creates and uses it. Geometry = cad_v6 preset. No CAD motor limits
  are set in SimMotion_cpl (model crank limits −15…+14° still apply).
* **Axes (decided by Joe): flight direction = CAD +x, y = left, z = up**, so the model frame is
  the CAD frame. Motor_1 at CAD −x = **rear**, Motor_2 at +y = front left, Motor_3 at −y = front
  right. Heave + = up, roll + = right wing down (−y side down), pitch + = nose up (+x side up).
* Pose-Slider-GUI.py and XPlane-Telemetry-CAD.py now default to `--front +x` and read the motor
  layout from the CAD on connect (`cad_tripod_fast.model_leg0_azimuth`, checks Motor_3/Motor_2
  are +120°/+240° from Motor_1); `--front -x` only for SimMotion_v6. The slider sends nothing to
  the CAD before the layout is known. Verified in CAD: pitch +8° → front balls 260.9, rear 231.1;
  roll +5° → right (−y) 240.2, left 261.8; heave +20 → all 271.0.

## 2026-12-12 – Pose slider would not connect (motor on its limit)
* Symptom: Pose-Slider-GUI.py stayed at "Connecting ..." with an empty error.
* Cause: all three motors were at −14° (their lower limit). SolidCraft then reports the levers
  as dof 0, so `FastTripodView.start()` treated them as static, found no lever–rod hinge and
  raised an empty `StopIteration`.
* Fix: `cad_tripod_fast.py` drops the motor-lever groups from the static set (static is now the
  rigid closure of the fixed parts plus dof-0 parts not on a lever); the GUI shows the
  exception type when the message is empty. Tested live: connects, 10 moving parts.

## 2026-11-29 – Day summary (read this first; details in the entries below)

**State of the design (cad/SimMotion_v6.sc)**
* Full assembly with three ball joints (Ball_1/2/3). Each is a point at the bolt ball centre
  (a) plus the bush bottom rim with an offset of ∓14 mm (b), so it follows flange changes.
* Measured geometry (preset `cad_v6` in `tripod_kinematics.py`): motor shafts r 260 mm at z 65,
  lever 120, rod hinge → ball 186, ball circle r 143, stud ⊥ plate. Forward = CAD −x
  (Motor_2/3 in front). CAD motor angle + = lever tip down.
* Motor joint limits **−14…+15°** keep every ball joint ≤ 20° in every motor combination
  (worst 19.3°): heave −31…+29 mm, tilt 11.7° in every direction.
* With only the 20° ball limit (pose-based checking) the platform could do 16.2° tilt at
  heave 0 and 12.5° at ±40 mm. That meets the requirement, so the firmware should limit
  poses, not individual motors.

**New tools (python/)**
| Tool | Purpose |
|---|---|
| `cad_tripod_fast.py` | Fast CAD display: kinematics in Python, parts placed as pending moves (~30 fps, joints untouched) |
| `Pose-Slider-GUI.py` | Heave / roll / pitch sliders → CAD, with ball-joint and motor-limit check |
| `Sine-Slider-GUI.py` | Motor sine on base_plate_cpl_motion, now smooth (~32 fps) |
| `XPlane-Telemetry-CAD.py` | X-Plane UDP 49001 → record to CSV / live on CAD / play a file; `--forward` to the Teensy |

**Lessons (SolidCraft 0.52.0, started with `--control 7878`)**
* Every `joint.drive` / `motion.play` re-solves the closed loop: 0.1–0.8 s in every version
  tested (0.41, 0.51.2, 0.52.0). For animation, use pending moves (`occurrence.move` with
  `capture: false`).
* Ball joints: a sphere face can't be a reference; the joint offset runs along the **b**
  origin's z axis; editing a joint's origin can make the solver jump to another branch.
* Never drive an unlimited motor far in a closed loop: the joints get pulled apart without an
  error.

**Open items**
1. X-Plane Data Output: switch on row 4 (g-load) for the network, otherwise no heave.
2. Check row 4's real layout. If X-Plane sends [Mach, –, VVI, –, G…], the Teensy firmware reads
   the VVI as g-load (value[2]).
3. A pure 15° pitch reaches only ~84 % within the motor limits: widen the limits or use
   pose-based limiting.
4. Still pending from the plan: gearbox (PLF120 70:1 vs PLF090 70:1 + bearings),
   right-angle vs in-line drives, whether the 200 mm height minimum applies at neutral or over
   the whole motion, the broken Sketch2 in joint_flange.sc.

**Next steps**
* Fly X-Plane with row 4 on, record a few manoeuvres, replay them on the CAD and tune the cue
  (`--tilt-scale`, `--heave-gain`, `--heave-washout`).
* Port the model (IK + ball-angle check) to the Teensy firmware for the 3-DOF rig.

---

## 2026-11-29 (after midnight) – X-Plane telemetry → CAD (record / live / play)

* New `python/XPlane-Telemetry-CAD.py` (+ `_START_XPLANE_TO_CAD.bat`: live + record to
  `python/recordings/`). Listens on UDP 49001 (X-Plane Data Output rows 3, 4, 17; also the
  project's own `DATA*` senders and the `X;key=value` text format).
  * Fix: first default was 49005 → no data. X-Plane 12 (`Output/preferences/X-Plane.prf`) sends
    to 127.0.0.1:49001 (`_snd_pt_str_42`), ~100 packets/s, rows 0, 3, 17 only (`_Binet*`):
    **row 4 (g-load) not enabled → no heave yet.** Default port now 49001; verified 101 pkt/s.
    Only one program can listen on 49001 at a time (close test_sim_listener.py first).
  * `record FILE`: raw telemetry to CSV (t, pitch, roll, heading, g_load, vvi, speed, mach).
  * `live [--record FILE]`: moves SimMotion_v6 via the fast display (~22 fps at 40 packets/s).
  * `play FILE [--speed] [--loop]`: replays a recording on the CAD.
  * `--forward HOST:PORT` passes packets on unchanged (e.g. Teensy 10.0.0.2:49001).
* Motion cue: roll/pitch = scale × aircraft attitude, clamped ±15°; heave = high-pass
  (τ 1 s) of 80 mm/g × (g − 1), clamped ±40 mm. Unreachable poses (ball > 20°, motor limits)
  are scaled down by bisection. Note: with CAD motor limits −14…+15° a pure 15° pitch only
  reaches ~84 %.
* Group 4 layout: real X-Plane sends [Mach, –, VVI, –, G normal, G axial, G side]; the
  project's senders and the Teensy parser use [Mach, VVI, G]. The script detects both. **Open
  point:** the firmware reads g-load at value[2], which is the VVI with real X-Plane data
  (only matters once the firmware uses g-load / heave). Layout from memory, verify in X-Plane.
* Tested with `udp_telemetry_sender.py` as the source: record (40 pkt/s), live with record +
  forward (121 forwarded packets in 3 s), play; design clean afterwards.

---

## 2026-11-29 (late night) – Smooth live CAD display (cad_tripod_fast.py)

* Problem: Sine-Slider-GUI lagged and SolidCraft looked busy all the time. Measured: every
  `joint.drive` re-solves the closed loop (3 legs + ball joints + plate): 320–800 ms in 0.51.2,
  ~260 ms in 0.41.0, `motion.play` ~115 ms. Not the update (0.41 is just as slow), not the
  redundant base joints, not contact sets. The 25 Nov file `base_plate_cpl_motion_sine.sc` has
  the same 31 joints and is just as slow. Now on SolidCraft 0.52.0.
* Fix: new `python/cad_tripod_fast.py`. It reads the mechanism from the CAD joints (motor axes,
  rod hinges, ball centres, rigid groups; motor joint signs calibrated once and cached in
  `.cad_fast_signs.json`), solves the plate pose in Python (Newton, 6 unknowns) and places
  levers, rods and plate as **pending moves** (`occurrence.move` with `capture: false`). Pending
  moves are a display override: the joints stay active, nothing goes into the design or undo
  history; `component.revert_position` drops them.
* Verified against SolidCraft's own solve (motors pinned): ball centres identical to 0.0000 mm.
* Speed: start 0.3 s, ~30 fps (frames 16–50 ms), close 0.1 s; design unchanged afterwards.
* `Sine-Slider-GUI.py` (base_plate_cpl_motion) and `Pose-Slider-GUI.py` (SimMotion_v6) now use it.
  Pose GUI: engine and analytic model agree (plate normal within 0.001, heave exact).
* Do not save or edit the design while a GUI window is open. A killed run leaves display moves;
  the next start drops them (`.cad_fast_state.json`).

---

## 2026-11-29 (night) – Pose slider GUI for the CAD

* New `python/Pose-Slider-GUI.py` (+ `_START_POSE_SLIDERS.bat`): sliders heave ±40 mm, roll and
  pitch ±20° → kinematic model (new preset `cad_v6` in `tripod_kinematics.py`) → SolidCraft live
  (app started with `--control 7878`, SimMotion_v6 active).
* Shows the motor and ball joint angles per leg. Poses that are unreachable, over 20° at a ball
  joint, or outside the CAD motor limits are not sent (red message); the CAD holds the last valid
  pose. The check box "Respect CAD motor limits" can switch the last check off.
* How the CAD is moved: `joint.drive` on one motor drags the free other motors along, and
  `joint.reach` on the plate did not converge. Setting each motor's limits to min = max = target
  moves it exactly with the loop closed (≈0.6–1.3 s per pose). On close: back to neutral, then the
  original limits are restored. Limits found pinned at start (a crashed run) are replaced by the
  model's −14…+15°.
* Verified: CAD motor angles equal the model's; plate normal in CAD (0.105, 0.086, 0.991) vs model
  (0.104, 0.087, 0.991) for heave 10 / roll 5 / pitch 6. Pitch + lifts the front (Motor_2/3).
* Convention: forward = CAD −x (Motor_2/3 in front); `--front +x` flips it.

---

## 2026-11-29 (evening) – Motor joint limits from the math model (ball ≤ 20°)

* Joe lengthened `push_rod_v3`: hinge → ball centre now **L = 186.0 mm** (was 113.2). Ball plane
  at neutral z ≈ 251 (ball circle r = 143, lever tips r = 140, rods lean ≈ 0.9°).
* CAD sign: Motor_x **+angle = lever tip down** (model θ = −CAD angle), same for all three.
* Model `tripod_kinematics.py` with Rb 260, Zb 65, a 120, L 186, rp 143, leg0 0°, θ0 0°,
  stud ⊥ plate. Envelope limited only by the ball (≤ 20°): tilt 16.2° at heave 0,
  12.5° at −40 mm, 17.8° at +40 mm (crank range used −35…+58° model).
* A per-joint range must keep the balls ≤ 20° for **every** combination of the three motors, so it
  is much tighter. Chosen: **Motor_1/2/3 limits −14° … +15° (CAD)**: worst ball 19.3°,
  heave −31…+29 mm, tilt 11.7° in every direction at heave 0. Alternatives evaluated:
  CAD [−13,16] 19.5° / [−15,14] 19.2° / [−16,14] 19.9°.
* Cross-check CAD vs model at Motor (−14, 7.6, 7.3): ball angles 10.37/11.70/11.72° in CAD,
  10.38/11.70/11.72° in the model.
* Lesson: never drive an unlimited motor far (±30°) in a closed loop. The solver leaves joints
  pulled apart without an error. Here it just looked broken because the rod had changed.
* Consequence for the firmware: the full envelope (15° tilt) needs pose-based limiting (IK +
  ball-angle check per command), not fixed per-motor limits.

---

## 2026-11-29 (later) – SimMotion_v6.sc: ball joints connected

New full assembly `cad/SimMotion_v6.sc` (base_plate_cpl_v3 with 3 servos, 3 levers on revolute
joints Motor_1..3, 3 push rods on revolute joints, 3 TBS16 bolts rigid on the rods, and
top_plate_cpl_v3 inserted as one rigid component with flanges, bushes and joint_sphere bodies).

Done:
* Motor_2 driven back to 0° (was 23.5°); the top plate was upside down at z≈231. It was turned
  upright (rotated 90° about Z so the single flange sits over Motor_1) before any joint, because a
  flipped plate is also a valid solution for three ball points.
* Ball_1 / Ball_2 / Ball_3 created: **a** = point at the bolt's ball centre (= bolt origin),
  **b** = round bottom rim of the bush's outer cylinder (r 19.5) with offset ∓14 mm, so the joint
  follows the bush if the flange changes. Pairing: Ball_1 bolt:1↔bush 1, Ball_2 bolt:2↔bush 3,
  Ball_3 bolt:3↔bush 2. Offset signs: −14 for Ball_1/Ball_2, +14 for Ball_3 (that rim's axis
  points up).
* Verified: sphere centres coincide with the bolt ball centres exactly; motors driven to 0 → plate
  level within 0.1°, ball centres at z≈178; Motor_1 test drive to 20° and back works.

Lessons (SolidCraft joints):
* A sphere face is not accepted as a joint reference; only planar/cylindrical faces or points.
* The joint `offset` is applied along the **b** origin's z axis. Putting the offset on the plate
  side as **a** made it run along the tilted rod (0.3–0.5 mm error); the bush must be **b**.
* Editing a ball joint's origin can make the solver jump to another branch (lever swung down);
  undo and recreate instead.

Observation: plate ball circle r = 143 mm, lever tips at r = 140 mm → rods lean outward ≈1.5° at
neutral (Revolute Joint2/4/5 ≈ 1.5°). Harmless, but the kinematic model should use rp = 143.

---

## 2026-11-29 – Stud orientation of the ball joint clarified

* New sketch [ball_joint_stud_orientation.svg](ball_joint_stud_orientation.svg):
  * "stud perpendicular" = the M16 stud's axis is at 90° to the platform plate (vertical when
    the seat is level)
  * the housing (M39×2) screws into the rod end, coaxial with the rod
  * at neutral the joint already sits at 6.3° bend, because the rod leans 6.3° outward
* Correction: at θ0 = 10° the stud orientation hardly matters.
  * Worst-case tilt: perpendicular 12.8° vs in line with the rod 12.5°.
  * Max bend over the requirement envelope: 17.8° vs 18.0°.
  * The earlier "gains about 3°" was measured at θ0 = 5°.
  * Perpendicular is kept because it is simpler: straight tapped hole, no wedge.
* The rod's angle relative to the platform normal over the envelope: radial −11.7…+17.5°,
  tangential ±12.5°.

* **Gearbox datasheet (PLF060, 2-stage) checked → PLF060 at 100:1 is NOT sufficient.**
  * Rated output torque only 16 Nm (max 24 Nm = 1.5×, emergency 32 Nm = 2×).
  * Radial load 240 N, axial 220 N.
  * Required at the crank:
    * neutral 19 Nm (already above rated)
    * static tilt ≤ 12.5°: 82 Nm (CG 450) / 61 Nm (CG 300)
    * +0.5 g heave: 133 / 102 Nm
    * tilt acceleration 3 rad/s²: 132 / 111 Nm
  * Shaft loads: radial 0.7–1.4 kN, axial up to about 0.4 kN.
  * Motor peak 3.81 Nm × 100 would give about 358 Nm → the drive torque limit must protect the gearbox.
  * 4000 rpm allowed (gearbox rated input speed); efficiency ≥ 94 %; gearbox input inertia
    0.34·10⁻⁴ kg·m². All three are now in the model defaults.
  * Candidates from the same series (70:1 is much stronger than 100:1):
    * PLF090 70:1: 95/142 Nm, radial 450 N → needs an external crank bearing
    * PLF120 70:1: 170/255 Nm, radial 1240 N
    * PLF120 100:1: 86/129 Nm
  * **Decision pending** (user).

* **New size requirements** (added to the Phase 0 table):
  * base plate ≤ 650 × 650 mm (current CAD 700 × 700)
  * top plate ≤ 400 × 400 mm
  * height base plate → seat part 200–400 mm
  * Check: neutral about 220 mm ✓, but heave −40 → 180 mm, and tilted plate edges go lower.
  * Open: does the minimum apply at neutral or over the whole motion?

* **Independent geometry proposal v3** ([3DOF_proposal_sketch.svg](3DOF_proposal_sketch.svg),
  preset `proposal_v3`).
  * Found by searching the parameter space against all requirements; the user will adapt the CAD to it.
  * Dimensions: R_b 260, Z_b 95, crank 120, rod 180, r_p 150, θ0 5°.
  * Crank software limits −38…+55° (used −32…+47°); transmission ≥ 30°.
  * Heights: joint plane 285, top plate underside 320 at neutral.
  * Tilt: 16.7° at heave 0, 13.4° at ±40 mm (requirement ≥ 15 / ≥ 12.5 ✓). The ball joint limits it
    in every good layout; the maximum found was about 13.7° at ±40.
  * Crank torque (CG 400): static ≤ 67 Nm, dynamic ≤ 110 Nm; rod force ≤ 0.95 kN.
  * Motor at 1:70: ≤ 1.0 Nm static, ≤ 1.9 Nm peak.
  * Inline motor + gearbox (about 300+ mm) do NOT fit the 650 base at the front legs (≤ 200 mm
    available) → proposal uses **right-angle planetary gearboxes** (i ≈ 70, ≥ 70/110 Nm,
    radial ≥ 1 kN or external crank bearings).
    * Motors point inward under the seat; heads are offset 70 mm along the shaft, all in the
      same rotational sense.
  * Assumptions to verify: motor length 150, gearbox head 90, ball centre → plate 35, CG 400.
  * Also drawn in the style of the original parameter sketch:
    [3DOF_parameters_sketch_v3.svg](3DOF_parameters_sketch_v3.svg). The original
    `3DOF_parameters_sketch.svg` (current CAD, cad_v2) is unchanged.

* CAD: in `cad/top_plate_cpl_v3.sc` added **Ball Joint TBS16** between `Joint_TBS16_bush:1` and
  `joint_TBS16_bolt:1`.
  * Ball centre at (0, −143, 73); the bolt is turned 180° so the stud points up out of the bush.
  * 3 rotational DOF, no limits yet (the ±20° cone limit is to be checked with a sweep).
  * Tested at 15° pitch, then returned to 0 and saved.
* CAD: in `top_plate_cpl_v3.sc` added **CircularPattern1**: flange + bush + bolt × 3 about Z,
  120° apart, at radius 143 on the three arms (−90°, 30°, 150°).
  * Pattern removed again: the copies could not be dragged in the UI. Arms 2/3 are now ordinary
    copies like arm 1.
    * Flanges: `Rigid Flange 2/3` to the plate at the rotated hole positions.
    * Bushes: `Rigid Bush 2/3` to their flanges.
    * Bolts: `Ball Joint TBS16 2/3`, made with joint.as_built.
    * Result: 0 DOF for flanges and bushes, 3 DOF per bolt, no conflicts; saved.
    * Fix after the user shortened the flange (top now at z 43, ball centre 58): `Rigid Bush 2/3`
      now reference the round top edge of the flange (circle_center, like Rigid Joint2), so they
      follow height changes. Previously they used fixed points.
* Note: `cad/joint_flange.sc` has a broken leftover Sketch2 (its construction plane was deleted); open.

---

## 2026-11-28 – Kinematic model, project plan, requirements, top joint

### Starting point
* 2-DOF firmware V5.21 (pitch/roll, Teensy 4.1, UDP telemetry, PD + profiler, e-stop,
  watchdog, M5Stack) runs well.
* 3-DOF CAD exists: `cad/base_plate_cpl_motion.sc` with 3 servos, cranks, rods and a top plate.
* Goal: a seat mover with heave/roll/pitch, 3 × 400 W servos, about 100 kg (pilot + seat),
  maximum tilt, and heave for the sinking/rising illusion.

### What was done
1. **Mechanism analysis.** The rig is a **3-RRS parallel mechanism**, not a delta robot.
   A delta uses parallelograms and only translates.
   * Each leg: motor revolute → hinge at the crank tip **parallel to the motor shaft** →
     spherical joint at the seat. Gruebler gives 3 DOF.
   * The crank-tip joint must be that hinge. A U-joint or ball joint there would let the seat
     float in x, y and yaw.
   * A plain U-joint at the seat (no swivel) locks the rig.
2. **Kinematic model** `python/tripod_kinematics.py` (pure `math`, ports 1:1 to C++):
   * Zero-torsion orientation: the seat only tilts about horizontal axes, and the gravity
     vector in the seat is exact. The parasitic yaw is about −2° at 15°/15° and can't be felt.
   * Closed-form parasitic x/y (a few mm).
   * Closed-form leg IK; Newton FK (encoders → pose).
   * 6×6 statics: axial rod force, lateral leg force, motor torque including rotor inertia;
     500 N support cylinder.
   * Limit checks (crank, transmission angle, joint angle; joint modes `clevis`/`cone`/`ujoint`;
     `stud_axis` rod/normal), envelope report with the limiting factor, `--ik`,
     `--export-vectors` (golden vectors for the C++ port).
   * Self-test: leg-plane, rod-closure and FK round-trip residuals all below 1e-13.
   * Cross-check against the old `cad/FlightSim_Tripod_Calculations.json`: heave and speeds
     match exactly.
3. **Project plan** `docs/3DOF_Project_Plan.md`:
   * P0 requirements/safety → P1 geometry lock to CAD → P2 mechanical iteration
     → P3 motion cueing (Python) → P4 3-DOF firmware → P5 build and bench test
     → P6 integration and tuning → P7 wrap-up.
4. **Design iterations** with the user's data:
   * **Geometry (from CAD):** lower radius 225, upper radius 120, crank 120, rod 120 (mm);
     1-D hinge at the crank; 2 legs front / 1 rear.
   * **Torque:** with 1:50 and CG 450 mm, a sustained 15° tilt needed about 2.4 Nm against
     1.27 Nm rated → user chose **1:100 + 500 N pneumatic cylinder** (air tank).
   * **Motor data:** DB60-01330A6-A: 1.27/3.81 Nm rated/peak, 3000/6000 rpm, rotor
     0.52·10⁻⁴ kg·m². Added to the model.
   * **Top joint, first U-joint:** a small D20 single cardan coupling. Rejected: no swivel,
     rated for torque only, and play at the reversing rod force.
   * **Top joint, final: ball joint TBS16×1.5** (ball Ø27, M16×1.5 stud, M39×2 housing,
     ±20° swing). All 3 rotations, strong, simple.
     * Stud perpendicular to the platform (straight tapped hole, no wedge). Corrected 2026-11-29:
       at θ0 = 10° it is about equal to a stud along the rod (12.8° vs 12.5° worst case); the
       3° gain only held at θ0 = 5°.
   * **Heave:** ±1.5 g discussed and rejected. −1 g incremental is free fall, and with the
     speed limit 1.5 g only gives a cue of about 25–50 ms.
     * Target: **±0.5 g incremental** (load factor 0.5…1.5 g); the onset is what is felt,
       then washout.
5. **Parameter sketch** `docs/3DOF_parameters_sketch.svg`, embedded in the model doc.

### Decisions (2026-11-28)
| Topic | Decision |
|---|---|
| Mechanism | 3-RRS: motor R → hinge ∥ motor shaft → ball joint |
| Leg layout | 2 legs front (φ 60°, 300°), 1 rear (φ 180°) |
| Geometry | R_b 225, r_p 120, crank 120, rod 120 mm; Z_b about 45 (assumed) |
| Neutral crank angle | **10°** (best for the ball joint; joint-plane height 185 mm) |
| Gearbox | **1:100** planetary |
| Weight support | **500 N pneumatic cylinder** under the platform centre, with air tank |
| Top joint | **TBS16×1.5 ball joint**, ±20°, **software limit 18°**, stud ⊥ platform |
| Motor speed | plan for 4500 rpm usable (max 6000) |
| Drive pulses | about **190 pulses / motor rev** (14 kHz step limit → about 4500 rpm) |

### Agreed requirements (Phase 0)
| Requirement | Target |
|---|---|
| Tilt, every direction | ≥ 15° at heave 0, ≥ 12.5° over heave ±40 mm |
| Tilt, favourable directions | roll ±16.4°, nose-down pitch ≈ 20.5° |
| Heave travel for cues | ±40 mm (mechanical range −98 / +69 mm) |
| Heave acceleration | ±0.5 g peak, about 0.3 g typical; cue 120–165 ms |
| Heave washout | return below about 0.1 m/s² |
| Vibration effects | ±0–3 mm, 5–20 Hz |
| Priority | tilt first, heave uses the remaining margin |
| Moving mass | ≤ 110 kg |

### Key numbers (current design, model `cad_v2`)
* Motor torque: neutral 0.23 Nm; static 15° tilt 1.12 Nm; +0.5 g heave 0.67 Nm
  (rotor inertia is about 40 % of the heave torque).
* Speed at 4500 rpm: heave 568 mm/s, roll 313 °/s, pitch 271 °/s.
* Rod force (tilt ≤ 12.5°, heave ±40): static −0.4…+0.7 kN; +0.5 g −0.5…+1.1 kN;
  3 m/s² surge −0.8…+1.4 kN.
  * **The rod force reverses** (push/pull) → joints need low play.
* Lateral (out-of-plane) leg force up to about 0.5 kN → rod bending, crank-tip hinge,
  gearbox axial load.

### Files created / changed
* new: `python/tripod_kinematics.py`, `docs/3DOF_Kinematic_Model.md`,
  `docs/3DOF_Project_Plan.md`, `docs/3DOF_parameters_sketch.svg`, `docs/JOURNAL.md`
* No firmware changes yet (`src/main.cpp` untouched).

### Open items
* [ ] Ball joint TBS16: load rating (needs −0.8…+1.4 kN), play / preload, lubrication or boot
* [ ] Crank end-stop positions (the model assumes −40…+70°); crank clearance down to −40°
* [ ] Motor shaft height Z_b (assumed 45 mm; only shifts z)
* [ ] Real moving mass, CG height (assumed 450 mm above the joint plane), inertia
* [ ] Gearbox maximum input speed (4500 rpm short-time?) and axial/radial shaft load ratings
* [ ] Drive torque-speed curve (torque available at 4500 rpm)
* [ ] Re-measure the reliable step-pulse rate with 3 axes active (currently about 14 kHz)
* [ ] Safety concept (e-stop/STO, mechanical end stops, entry support, guarding)

### Next steps
1. **Phase 1:** measure the geometry in SolidCraft (start the app with `--control 7878`) →
   `python/tripod_geometry.json`; calibrate the model against the CAD (< 0.1°, < 0.2 mm).
2. **Phase 2 (user, CAD):**
   * ball-joint mounting (housing in the rod end, stud ⊥ platform)
   * neutral crank angle 10°
   * end stops; collision sweep; rod, hinge and crank sizing
3. **Phase 3:** `motion_cueing.py`: tilt coordination, heave washout, workspace arbitration;
   replay of X-Plane recordings.
4. **Phase 4:** C++ port of the kinematics (golden vectors); turn the axes into motors A/B/C in
   crank degrees; pose layer and limiter; drive set to about 190 pulses/rev.
