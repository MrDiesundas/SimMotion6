SimMotion 6 - pose sliders for the 3-DOF motion platform        (build {DATE})
================================================================================

The rig is a 3-RRS motion platform: three motors (120 deg apart) turn cranks,
and a rod from each crank tip goes to a ball joint under the top plate. The
platform moves in heave (up/down), roll and pitch.

SimMotion-Pose-Sliders.exe has three sliders: heave, roll and pitch. It works
out the three crank angles for that pose (inverse kinematics), checks the
pose, and moves the CAD model in SolidCraft live so you can watch the
mechanism.


What you need
-------------
* Windows 10 or 11
* SolidCraft (the CAD app), installed in its default folder. Version 0.68 or
  newer.
* Python is NOT needed to run the exe.


How to start
------------
1. Unzip the whole folder somewhere you can write to (e.g. Documents). Keep
   the cad\ folder next to the exe.
2. Double-click START_SolidCraft.bat. SolidCraft opens cad\SimMotion_cpl.sc
   with remote control switched on (port 7878). Wait until the model shows.
3. Double-click SimMotion-Pose-Sliders.exe. After "Connected" the sliders
   move the model.
4. Close the slider window before you close SolidCraft. The model goes back
   to its saved state.

Windows SmartScreen may warn the first time, because the exe is not signed:
"More info" -> "Run anyway".


What the window shows
---------------------
* Heave  -40 ... +40 mm, Roll / Pitch  -20 ... +20 deg.
* The three motor (crank) angles. The CAD convention is + = lever tip down.
* The ball-joint angles. The joints allow at most 20 deg.
* "Neutral" sets all three sliders back to 0.
* "Respect CAD motor limits" (on by default) also rejects poses that would
  take a motor past its joint limits in the CAD.
* Red text: the pose is not sent, and the model stays at the last valid pose.
  This happens when a leg cannot reach the pose, a ball joint would go over
  20 deg, or a motor would leave its CAD limits.

Conventions (aircraft): heave + = up, roll + = right wing down,
pitch + = nose up. CAD axes: flight direction = +x, y = left, z = up.
Motor_1 is at the rear (-x), Motor_2 front left (+y), Motor_3 front right (-y).


Notes
-----
* The sliders only change the display. They don't edit or save the design.
  Don't save in SolidCraft while the slider window is open.
* If the window says it cannot connect: SolidCraft must be running, opened
  through START_SolidCraft.bat, and SimMotion_cpl must be the active tab.
* The exe saves two small files next to itself (.cad_fast_signs.json and,
  while it runs, .cad_fast_state.json). If it was closed by force, the next
  start cleans up.


Studying the kinematics
-----------------------
* docs\3DOF_Kinematic_Model.md: the derivation, the geometry parameters and
  the results (open in any Markdown viewer, or as plain text).
* python\tripod_kinematics.py: the reference model. It uses plain math with
  no extra packages. You need Python 3.10 or newer:
      python python\tripod_kinematics.py --preset cad_v6
          (self-test + report)
      python python\tripod_kinematics.py --preset cad_v6 --ik 20 10 -5
          (heave mm, roll deg, pitch deg -> crank angles)
  Add --preset cad_v6 to every command: without it the script uses an older
  geometry. The geometry that matches the CAD is the preset "cad_v6": base radius
  240 mm, motor shaft height 65 mm, crank 100 mm, rod 186 mm, platform ball
  radius 143 mm.
* python\Pose-Slider-GUI.py: the source of the exe. To run it from source:
  pip install numpy, then python python\Pose-Slider-GUI.py.
