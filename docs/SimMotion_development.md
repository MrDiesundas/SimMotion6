# SimMotion Development

Development notes for the SimMotion6 motion rig: hardware interfaces, wiring and bring-up.

---

## 1 Servo drive

Drive: **DVS P100S-40N** (AC servo drive, P100S/P200S series).
Control interface: connector **CN1** (D-sub 44, high density) on the drive, connected to the
SimMotion6 controller board via the channel connector **DSUB_P** (D-sub 9). The R and Y
channels use the same scheme.

Operating mode: position control with pulse + direction (differential, RS-422 from AM26C31).

| Parameter | Value | Meaning |
|---|---|---|
| PA4 | 0 | Position mode |
| PA14 | 0 | Pulse + direction |
| PA11 | 10000 (default) | Pulses per motor revolution |
| P3-21 | 3 | DO2 = ALM (alarm output) |

### 1.1 Interconnection

Cable: drive-side cable **SVCC-A6/1.5M** (1.5 m, open wire ends, colours per the label on the
cable). Its wire ends are soldered to a D-sub 9 that plugs into DSUB_P.

#### Pinout and wire colours

| DSUB_P pin | Board net | Teensy / source | Wire colour | CN1 pin | Drive signal |
|:---:|---|---|---|:---:|---|
| 1 | P_PLUS+ | Pin 2 → AM26C31 (U4) | yellow | 5 | PULS+ (pulse +) |
| 6 | P_PLUS− | Pin 2 → AM26C31 (U4) | yellow-black | 21 | PULS− (pulse −) |
| 2 | P_SIGN+ | Pin 3 → AM26C31 (U4) | red | 6 | SIGN+ (direction +) |
| 7 | P_SIGN− | Pin 3 → AM26C31 (U4) | red-white | 22 | SIGN− (direction −) |
| 3 | P_SON | ILQ621 (U1) collector, switched by e-stop relay K1 | blue | 20 | DI1 SON (servo enable) |
| 8 | P_E0V | ILQ621 (U1) emitter | green ⚠ | **43** ⚠ | E0V (internal 24 V return) |
| 4 | P_DOX+ | Pin 26 (10 kΩ pull-up to 3.3 V) | black | 33 | DO2+ ALM |
| 9 | GND | GND | black-white | 34 | DO2− ALM |
| 5 | — | — | — | — | not connected |
| shell | PE (1 MΩ ∥ 100 nF) | — | shield | shell | FG |
| — | — | — | green-black | 16 ⚠ | COM, bridged to 44 in the CN1 hood |

⚠ = differs from the delivered cable, see below.

Signal notes:

- **SON** is switched only by the e-stop relay K1 through the opto-coupler, not by the Teensy.
  Pressing the e-stop disables the drive.
- **ALM** output transistor conducts when there is *no* alarm. Teensy pin 26 reads
  **LOW = OK**, **HIGH = alarm, drive off or cable broken** (fail-safe).
- **PULLHI (CN1 pin 7)** is only used with open-collector pulse sources. With the differential
  AM26C31 outputs it **must stay unconnected**.

#### Connector views

D-sub 9 male, view onto the pins:

![DSUB_P D-sub 9 male pin view](dsub9_male_DSUB_P.svg)

D-sub 44 high density male (cable plug for CN1), view onto the pins, after the modification:

![CN1 D-sub 44 male pin view](dsub44_male_CN1.svg)

#### Modification of the delivered cable at the D-sub 44

> [!WARNING]
> **The delivered SVCC-A6 cable must be modified in the D-sub 44 hood before use.**
>
> The cable is made for a PLC with an external 24 V supply. Pins **43 (E0V)** and **44 (E24V)**
> of the drive's internal 24 V supply are not wired. The SimMotion6 board switches SON
> with an opto-coupler against E0V, so the internal supply has to be brought out.
>
> Open the D-sub 44 hood on the drive side and change the solder cups:
>
> 1. **Add a bridge from pin 44 (E24V) to pin 16 (COM).** This feeds the input common from
>    the internal 24 V.
> 2. **Move the green wire from pin 7 (PULLHI) to pin 43 (E0V).** Pin 7 then stays
>    unconnected.
> 3. **The green-black wire (pin 16) is no longer used on the board side.** Insulate its end.
>
> Before soldering, **check every wire colour with a continuity tester** against the CN1 pin.
> Labels on these cables are not always correct.

Alternative without modifying the hood: use an external 24 V supply. Connect +24 V to the
green-black wire (COM, pin 16) and the supply's 0 V to DSUB_P pin 8 (P_E0V). Leave the green
wire (pin 7) unconnected and insulate it.

### 1.2 Drive panel: changing parameters

From the ATO P200S manual, chapter 6. The P100S has the same panel.

The panel has a 5-digit display and 4 keys:

| Key | Function |
|---|---|
| ▲ | next item / increase value (hold = repeat) |
| ▼ | previous item / decrease value (hold = repeat) |
| ◄ | back / cancel / exit |
| SET | enter / confirm |

Main menu (first layer; ▲▼ selects, SET enters):

| Display | Mode |
|---|---|
| `dP-` | monitoring (speed, position, position command, errors, …) |
| `PA-` | PA parameters (basic: mode, gains, pulse input) |
| `P3-` | P3 parameters (digital inputs / outputs) |
| `P4-` | P4 parameters |
| `Sr-` | test run (speed set with the keys) |
| `Jr-` | JOG run (speed PA21) |
| `A-A0-` | analog zero adjustment |
| `A-Fn-` | encoder functions |

#### Changing a parameter

1. Press ◄ until the main menu shows (`dP-`, `PA-`, …).
2. Select `PA-` with ▲▼ and press **SET**. The display shows a parameter number, e.g. `PA 0`.
3. Select the parameter number with ▲▼ and press **SET**. The value is shown.
4. Change the value with ▲▼.
5. Press **SET** to store it. **The display flashes twice** when the value is saved. Without
   SET the change is lost; ◄ cancels.
6. ◄ goes back to the parameter list.
7. **Switch the drive off and on again.** Most parameters take effect only after a power cycle.

Password: **PA0** must be **315** (user code, default) to change parameters. 385 is the motor
code, only for resetting to defaults.

#### Monitoring (`dP-`)

SET enters the list, ▲▼ selects the item, SET shows the value, ◄ goes back. Useful items:

| Display | Value |
|---|---|
| `P-SPd` | motor speed (r/min) |
| `P-PoS` / `P-PoS.` | actual position (low / high digits) |
| `P-CPo` / `P-CPo.` | position command = pulses received (check: 5 detents = 2500) |
| `P-EPo` | position error (pulses) |
| `P-trq` / `P- I` | torque (%) / current (A) |
| `P-In` / `P-oUt` | state of the digital inputs / outputs (SON, ALM, …) |
| `P-Err` | current alarm number |

#### Reset to default values

Set PA0 = **385** and press SET. Then go to PA1, select `dEF-` and **hold SET for 5 s** until
the LEDs flash. Power cycle afterwards.

#### Settings for SimMotion

| Parameter | Value | Note |
|---|---|---|
| PA4 | 0 | position mode |
| PA11 | 10000 | pulses per motor revolution |
| PA14 | 0 | pulse + direction |
| PA15 | 0/1 | reverse direction |
| PA20 | 1 | limit inputs ignored |
| **PA53** | **0** | **SON from DI1: must stay 0, otherwise the e-stop is bypassed** |
| P3-21 | 3 | DO2 = ALM |
| PA5 | 150 (default) | speed loop gain; lower = quieter but softer |
| PA7 / PA8 | 100 % (default) | torque / speed detection filter; lower = quieter |
| PA63 | 100 (default) | load inertia ratio; set after coupling the mechanism |

#### Source documents

- Board schematic and PCB (EasyEDA backup): `electronic/claude/`
- Drive brochure (CN1 wiring, position mode): `components/motor_gearbox/servo_driver.pdf`, p. 10
- CN1 pin numbers and parameters: ATO P200S servo drive user manual (same CN1 layout as P100S)
