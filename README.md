# LimeArm MKII

Open-source, 3D-printed 4-DOF pick-and-place robotic arm. This repository holds the firmware. The desktop controller is a separate project: [LimeArmDash](https://github.com/EmilPtr/LimeArmDash).

> 📷 **Photo placeholder:** hero shot of the assembled arm
<!-- ![LimeArm MKII](docs/media/arm-hero.jpg) -->

> 🎥 **Video placeholder:** pick-and-place demo
<!-- [![Demo video](docs/media/demo-thumbnail.jpg)](VIDEO_URL) -->

## Features

- Closed-loop PID position control (50 Hz) on base, shoulder and elbow
- Limit-switch homing on power-up
- Software backlash compensation, angle-dependent on the elbow
- Software joint limits
- Servo wrist and timed DC motor claw
- Checksummed 11-byte binary serial protocol with 10 Hz telemetry

## Hardware

Designed in Onshape. Mechanisms include a rotary turret, gear trains, a belt and pulley, and a lead screw.

The controller is an older, little-documented but highly capable ATmega2560-based expansion board. Its pinout was recovered by reverse engineering the manufacturer's code, and that mapping forms the compatibility layer that lets the board run standard Arduino libraries under PlatformIO. See the pin map below.

> 📷 **Photo placeholders:** CAD render · drivetrain close-up · wiring and electronics
<!-- ![CAD render](docs/media/cad.png) -->
<!-- ![Drivetrain](docs/media/drivetrain.jpg) -->
<!-- ![Electronics](docs/media/electronics.jpg) -->

### Pin map

| Actuator | DIR1 | DIR2 | PWM | Encoder A / B | Limit switch |
|---|---|---|---|---|---|
| Base | 35 | 34 | 12 | 18 / 31 | A15 |
| Shoulder | 37 | 36 | 8 | 19 / 38 | A13 |
| Elbow | 43 | 42 | 9 | 3 / 49 | A14 |
| Claw | 32 | 33 | 11 | none | none |
| Wrist servo | signal on A9 | | | | |

Limit switches are active-low and use the internal pull-ups. Pin assignments are set in `src/main.cpp`.

### Joints

| Joint | Range (°) | Homed at (°) | Startup target (°) | PID (Kp, Ki, Kd) |
|---|---|---|---|---|
| Base | 135 to 270 | 270 | 270 | 10, 0.1, 0 |
| Shoulder | 0 to 120 | 120 | 90 | 15, 0, 1 |
| Elbow | 75 to 180 | 180 | 90 | 15, 0, 1 |
| Wrist | 90 to 270 | n/a | 180 | servo |

Ranges for shoulder and elbow are applied **after** backlash compensation, so the usable commanded range differs slightly (shoulder tops out at 115°).

## Getting started

Requires [PlatformIO](https://platformio.org/). Dependencies (`Servo`, `PID`, `Encoder`) install automatically.

```bash
git clone https://github.com/EmilPtr/LimeArm-MKII.git
cd LimeArm-MKII
pio run                 # build
pio run -t upload       # flash
```

> ⚠️ **The arm moves as soon as it powers up or resets**, including when a serial port is opened. Clear the workspace first. Homing has no timeout, so be ready to cut power if a joint does not stop at its switch.

## How it works

**Startup:** configure pins → home base, shoulder, elbow in turn → attach wrist, initialize claw → set startup pose.

**Main loop** (single-threaded superloop):

| Task | Rate |
|---|---|
| Parse serial input and apply new setpoints | every pass |
| PID update | every 20 ms |
| Send telemetry | every 100 ms |

## Serial protocol

115200 baud. Both directions use the same frame:

| Byte | Field | Encoding |
|---|---|---|
| 0 | Start of frame | `0xFF` |
| 1–2 | Base | `int16` little-endian, degrees × 100 |
| 3–4 | Shoulder | same |
| 5–6 | Elbow | same |
| 7–8 | Wrist | same |
| 9 | Claw | 0 = no action, 1 = open, 2 = close |
| 10 | Checksum | XOR of bytes 0–9 |

- **Commands** carry absolute targets for all four joints.
- **Telemetry** reports measured base, shoulder and elbow. Wrist and claw echo the last command.
- There is no acknowledgement. Bad frames are discarded.

Python example:

```python
import struct

payload = struct.pack("<hhhhB", 18000, 9000, 9000, 18000, 0)
checksum = 0xFF
for b in payload:
    checksum ^= b
frame = bytes([0xFF]) + payload + bytes([checksum])
```

## Project layout

| File | Purpose |
|---|---|
| `src/main.cpp` | Joint configuration, setup and main loop |
| `src/control.{h,cpp}` | PID joints, homing, wrist servo, claw |
| `src/comm.{h,cpp}` | Frame parser and telemetry |
| `src/test.py` | Sends a single test frame |
| `platformio.ini` | Build configuration |

## Known limitations

- Claw actuation blocks the loop for 1 s, pausing PID and telemetry while motors hold their last output.
- No homing timeout, stall detection or communication watchdog.
- No trajectory planning: setpoints apply as steps.
- No position feedback from the wrist or claw.
