<h1 align="center">🚧 WORK IN PROGRESS 🚧</h1>

# SimMotion6 🚧 WORK IN PROGRESS 🚧

A DIY 3-axis motion platform (heave, roll, pitch) for flight simulators. Three servo-driven arms move the seat, and a Teensy 4.1 controls them in real time from the simulator's UDP telemetry.

<p align="center">
  <img src="docs/images/simmotion_cad.png" width="700" alt="CAD model of the motion platform: base plate, three servo motors with arms and rods, and the tilted top plate">
</p>

| Area | Status |
|---|---|
| Kinematics | Python model works; port to the Teensy is open |
| CAD | Full assembly with moving joints; the gearbox choice is open |
| Electronics | Board in bring-up; encoders and the first servo channel tested |
| Firmware | Runs a 2-axis rig (pitch, roll); the 3-axis version is open |

## Three-arm approach

Three identical legs stand 120° apart, one at the rear and two at the front. Each leg has:

1. a **servo and gearbox** that turns a 100 mm crank,
2. a **hinge** at the crank tip, parallel to the motor shaft,
3. a 186 mm **push rod** up to a **ball joint** under the seat plate.

This is a **3-RRS** parallel mechanism. It looks like a delta robot, but it tilts the platform instead of keeping it level. Moving all three arms together gives heave; moving them differently gives roll and pitch. A gas spring in the centre is planned to carry part of the weight.

## The math

<p align="center">
  <img src="docs/3DOF_parameters_sketch.svg" width="750" alt="Side view of one leg and top view of the three legs, with the geometry parameters">
</p>

*The sketch explains the symbols. Its dimensions are from an earlier design.*

The desired heave, roll and pitch give the position $P_i$ of each ball joint. With $\rho_i$ as its distance from the centre along the leg and $\zeta_i$ as its height, each crank angle has a closed-form solution:

```math
A = R_b - \rho_i, \qquad B = \zeta_i - Z_b, \qquad K = \frac{A^2 + B^2 + a^2 - L^2}{2a}
```

```math
\theta_i = \operatorname{atan2}(B, A) - \arccos\frac{K}{\sqrt{A^2 + B^2}}
```

No iteration is needed, so the calculation suits a 1 kHz control loop. The model gives this range for the current geometry:

| Motion | Calculated range |
|---|---|
| Heave | −70 / +76 mm |
| Roll (at heave 0) | ±17° |
| Pitch (at heave 0) | +16° / −20° |

The same model calculates the forces for a 100 kg moving mass. They show that the 1:100 planetary gearbox planned so far is too weak, so a stronger reducer is being selected:

<p align="center">
  <img src="docs/rig_forces.png" width="750" alt="Forces on the platform in the neutral position, and the largest loads on one lever shaft">
</p>

Details: [kinematic model](docs/3DOF_Kinematic_Model.md) · [load analysis](docs/Rig_Load_Analysis.md) · [Python code](python/tripod_kinematics.py)

## Real-time control with Teensy 4.1

```mermaid
flowchart LR
    SIM["X-Plane or MSFS 2024<br/>on the PC"] -->|"UDP telemetry<br/>port 49001"| T["Teensy 4.1<br/>1 kHz control loop"]
    T -->|"pulse + direction"| D["Servo drives"]
    D --> M["Motors and arms"]
    M -->|"encoder angles"| T
    T -->|"UDP log<br/>port 49002"| LOG["Logger on the PC"]
```

- **Input:** the PC streams X-Plane `DATA` packets over a direct Ethernet link. A [Python bridge](python/msfs2024_to_xplane_udp.py) converts MSFS 2024 data to the same format.
- **Smoothing:** a 40 ms buffer interpolates between packets, so uneven network timing does not reach the motors.
- **Control:** a 1 kHz loop runs the position controller. Hardware timers generate the step pulses.
- **Safety:** the firmware handles the emergency stop, a telemetry timeout (650 ms) and a watchdog. Motion fades in softly after a restart.

The current firmware drives pitch and roll. Heave, the three-arm kinematics and support for the new board come next.

## CAD model

The rig is designed in **SolidCraft**, a parametric 3D CAD app. The main assembly is [cad/SimMotion_cpl.sc](cad/SimMotion_cpl.sc), and the picture at the top shows it without the seat.

The joints in the model move. Python tools can drive them with [sliders](python/Pose-Slider-GUI.py) or with [live X-Plane data](python/XPlane-Telemetry-CAD.py), which lets the motion be checked before any metal is cut.

## Electronics

The controller board is designed in **EasyEDA Std**. It connects:

- the **Teensy 4.1**,
- three **servo drives**, with differential pulse/direction signals (AM26C31) and an alarm input each,
- three **AS5048A** magnetic encoders, over SPI on RJ45 sockets,
- an **M5Stack** handheld display,
- the **emergency stop**, whose relay switches off the servo enable signals in hardware, independent of the firmware.

Files: [schematic (PDF)](electronic/schematics_20261220.pdf) · [EasyEDA sources](electronic/claude/) · [wiring and drive setup](docs/SimMotion_development.md)

## More documentation

[Project plan](docs/3DOF_Project_Plan.md) · [Project journal](docs/JOURNAL.md)
