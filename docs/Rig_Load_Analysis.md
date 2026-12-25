# Rig load analysis (SimMotion_cpl, 2026-12-24)

**Weakest point: the PLF060 1:100 gearbox, together with its Ø14 output shaft and 5 mm key.**
It is already at its rated torque in the neutral position and is overloaded in every tilted pose.

![Forces](rig_forces.png)

## Basis

* Moving mass 100 kg in total (seat and structure included), CG 450 mm above the ball joints, gas spring
  500 N constant, ratio 1:100, efficiency 0.94 (datasheet). Lever 100 mm, rod 186 mm.
* Envelope: heave −40…+40 mm, tilt in every direction up to the mechanical limit (16–20° at heave 0).
* Hand calculation with rigid parts: no friction, no FEM. Repeat it with
  `python python\rig_load_analysis.py [mass_kg] [cg_height_mm]`.
* The CAD has no real materials assigned, so stresses are compared with typical steel values.

## Forces per leg (largest over the envelope)

| Case | Rod force N | Side force N | Gearbox torque Nm | Motor Nm | Gearbox radial N | Outer bearing N |
|---|---|---|---|---|---|---|
| Neutral | 160 | 0 | 16.0 | 0.17 | 68 | 93 |
| Neutral, gas spring lost | 327 | 0 | 32.7 | 0.35 | 138 | 189 |
| Full tilt, holding still | −567…+830 | 51 | 83 | 0.88 | 431 | 480 |
| Full tilt, +0.5 g heave | −770…+1330 | 84 | 133 | 1.84 | 664 | 769 |
| Full tilt, +0.5 g and 3 rad/s² tilt cue | −1417…+1975 | 153 | 198 | 2.56 | 1063 | 1141 |
| Motor at peak torque (3.81 Nm), neutral | 3582 | – | 358 | 3.81 | about 1500 | about 2100 |

With the CG at 300 mm: 61 Nm holding still, 100 Nm at +0.5 g. The pilot manikin's CG sits about 290 mm above
the ball joints, so 300 is closer to the CAD and 450 is conservative. With 120 kg: 103 and 163 Nm.

## Ranking

| # | Part | Load (tilt, still / +0.5 g) | Limit | Result |
|---|---|---|---|---|
| 1 | Gearbox PLF060 1:100, torque | 83 / 133 Nm | 16 rated, 24 maximum, 32 emergency | **5× over rated / 5.5× over maximum** |
| 2 | Key 5×5×20 in the lever hub | 340 / 550 MPa side pressure | about 150 MPa | **2–4× over** |
| 3 | Gearbox shaft Ø14, torsion | 154 / 247 MPa, more at the keyway | about 100 MPa alternating | **1.5–2.5× over** |
| 4 | Gearbox output bearing, radial | 431 / 664 N | 240 N | **2–3× over** (depends on the assumed bearing position) |
| 5 | Ball joint TBS12 | 830 / 1330 N | no load rating available | **unknown** |
| 6 | Rod stud M12 | about 50 MPa | about 200 MPa | OK, but see the thread note |
| 7 | Pin Ø10 in the fork | 49 / 79 MPa | about 200 MPa | OK |
| 8 | Lever arm | 10 / 16 MPa | above 80 MPa | OK |
| 9 | Outer bearing 40×14×12 | 480 / 769 N | several kN for this size | OK |

The key figure ignores the clamp: its two M5 screws on the gearbox half hold only about 22 Nm by friction.
The gearbox shaft ends in the middle of the lever, so only half the hub width carries torque.

The motor is not the limit: 0.88 Nm against 1.27 Nm rated when holding, 2.56 Nm against 3.81 Nm peak.
At peak it can put 358 Nm on the gearbox, 11 times its emergency limit (for example against an end stop).

## What the PLF060 1:100 allows with 100 kg

| Gearbox limit | Static tilt in every direction |
|---|---|
| 16 Nm rated | 0° |
| 24 Nm maximum | 2.3° (3.4° with the CG at 300 mm) |

## Replacement options

| Option | Rated / max Nm | Motor, holding | Verdict |
|---|---|---|---|
| PLF060 1:50 (as named in the CAD) | 40 / 60 | 1.77 Nm (over rated) | too weak |
| PLF090 1:70 | 95 / 142 | 1.26 Nm (at rated) | best of the PLF list; holds +0.5 g, not +0.5 g with a tilt cue; only 450 N radial, needs a support bearing |
| PLF120 1:70 | 170 / 255 | 1.26 Nm (at rated) | **not usable with this motor:** datasheet inertia 11.48 kg·cm² (motor 0.52), +0.5 g needs more than the 3.81 Nm peak |
| Apex AB090 1:80 | 120 / 216 | 1.10 Nm | covers all operating cases, 3250 N radial |
| Own cycloidal reducer 1:100 | about 108 / 320 (calculated only) | 0.98 Nm (efficiency 0.85) | strong enough on paper, untested |

The cycloidal reducer's flange has radius 80 mm, but the motor shaft is only 65 mm above the base plate, so the shaft
must be raised or the flange cut. With a new motor, the best match is the 110 mm 1.5 kW motor (5 / 15 Nm) with a PLF120 1:25; see
`python python\drive_selection.py`.

A stronger gas spring (980 N) removes only about 16 Nm of torque.

## Open points

* Ball joint TBS12: ask the supplier for a load rating, or pull-test it. It sees both push and pull.
* `push_rod_v4` has a Ø8.5 × 20 hole at the top (M10 core); the TBS12 stud is M12×1.75 (needs Ø10.2).
* The CAD gearbox is named 1:50. Stray `motor_block_cpl:4` and top-level `holm:1` are still in the assembly.
* Only one swivel castor is placed. Tipping and the holm-to-plate attachment were not calculated.
