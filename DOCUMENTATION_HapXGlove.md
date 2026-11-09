# HaptX G1 → ARTUS Lite Teleoperation: Technical Documentation

This document records how the system works, every component and setting it depends on, the problems hit while bringing it up (October 19–21, 2026), and how each was diagnosed and fixed. For day-to-day commands, see [README.md](README.md).

**Status:** working end to end. A right HaptX G1 glove drives a right ARTUS Lite (firmware v9.x) in real time. All five fingers are tracked. Haptic feedback is **not** active because the Airpack has an unresolved pneumatic fault (see [Problem 8](#problem-8-airpack-hard-fault-drive_system_fault)).

---

## Contents

1. [System overview](#1-system-overview)
2. [Hardware, connections and ports](#2-hardware-connections-and-ports)
3. [Software environment](#3-software-environment)
4. [Components in detail](#4-components-in-detail)
5. [How calibration and the data transfer work](#5-how-calibration-and-the-data-transfer-work)
6. [Problems encountered and how they were fixed](#6-problems-encountered-and-how-they-were-fixed)
7. [Known limitations and open issues](#7-known-limitations-and-open-issues)
8. [Reference: where information came from](#8-reference-where-information-came-from)

---

## 1. System overview

```mermaid
flowchart LR
    G["HaptX G1 glove<br/>(magnetic finger sensors)"] -->|glove cable| A["HaptX Airpack"]
    A -->|USB| D["HaptX Dashboard<br/>(must be running)"]
    D --> S["haptx_sender.exe<br/>C++, HaptX SDK 3.0.3<br/>90 Hz"]
    S -->|"JSON lines over TCP<br/>127.0.0.1:65433"| P["haptx_artus_teleop.py<br/>Python, 30 Hz"]
    P -->|"USB-C serial, COM3<br/>921600 baud, legacy protocol"| H["ARTUS Lite<br/>(right, firmware v9.x)"]
```

The pipeline has three stages:

| Stage | Where | What happens |
|---|---|---|
| **Sense** | `haptx_sender.exe` | Reads the glove's motion capture through the HaptX SDK, runs HaptX's hand IK (inverse kinematics), and converts the result to joint angles in degrees |
| **Map** | `haptx_artus_teleop.py` | Scales each human joint's recorded range of motion onto the matching ARTUS joint's range, applies sign corrections, and smooths |
| **Act** | `haptx_artus_teleop.py` → ARTUS API | Streams 16 position targets to the hand at 30 Hz |

The glove side and the hand side are separate processes connected by a local TCP socket. That keeps the C++ SDK and the Python hand API independent, so either can be restarted or tested on its own (`--fake`, `test_sender.py`).

---

## 2. Hardware, connections and ports

### ARTUS Lite (Sarcomere Dynamics)

| Item | Value |
|---|---|
| Model / side | ARTUS Lite, **right** hand |
| Firmware | **v9.x** (legacy). This decides which API works; see [Problem 4](#problem-4-the-hand-ignored-every-command-firmware-v9-vs-api-v2) |
| Power | **24 VDC** external supply (max 200 W instantaneous, typical 100 W). USB-C does **not** power the hand |
| Data link | USB-C → on-board **FTDI** USB-serial chip, USB VID:PID **0403:6015**, serial number `DP07561HA` |
| Windows port | **COM3** (check in Device Manager → Ports; it can change on another PC) |
| Serial settings | **921600 baud**, 8 data bits, no parity, 1 stop bit (8N1) for v1 over USB-C. Other values: 115200 over RS485; 250000 for v2 over USB-C |
| Driver | FTDI VCP driver (Windows) |
| Connectors | 4-pin: power only (pins 2 and 4 are 24 V, pins 1 and 3 are GND). 8-pin: pin 1 white = CAN+/RS485+, pin 2 brown = CAN−/RS485−, pin 5 gray = 24 V, pin 8 red = GND, plus digital I/O. Source: `data/images/wiring_diagram.png` in the Sarcomere repo |
| LED | Blue = powered on, Green = idle/ready, Red = error, Orange/Yellow = sleep (power-cycle needed), Purple = flashing actuators |
| Joint limits | Spread joints ±17°, thumb spread ±40°, flex/D2/D1 0–90°. 0 = open |

**Joint order** (index = position in every command):

| # | Joint | # | Joint | # | Joint | # | Joint |
|---|---|---|---|---|---|---|---|
| 0 | thumb_spread | 4 | index_spread | 7 | middle_spread | 10 | ring_spread |
| 1 | thumb_flex | 5 | index_flex | 8 | middle_flex | 11 | ring_flex |
| 2 | thumb_d2 | 6 | index_d2 | 9 | middle_d2 | 12 | ring_d2 |
| 3 | thumb_d1 | | | | | 13–15 | pinky_spread, pinky_flex, pinky_d2 |

**Legacy (v1) wire protocol over USB-C**, as observed and read from `ArtusAPI==1.3.10`:
- **Command frame: 34 bytes.** 1 command byte, 32 data bytes (signed int8), and a trailing `\0`.
- Command bytes: `0x0B` start/wake, `0x0D` calibrate, `0x0F` sleep, `0x66` (102) target position, `0x68` (104) get feedback.
- A **target position** frame holds 16 angles in data bytes 1–16 and 16 velocities in bytes 17–32. The v1 default velocity is **80** for every joint.
- A **feedback reply is 65 bytes**: an ack byte, 16 angles (int8), 16 currents (int16, big-endian), and 16 temperatures.

### HaptX G1 system

| Item | Value |
|---|---|
| Glove | HaptX G1, **large, right**. With live data the SDK reports `G1 large right Glove for Mobile`, serial `0E90000B-B36F-6800-0002-00020500C642` |
| Airpack | Powers the glove and carries its data. Firmware **2.3.1+353e52bf**. Shows in Windows Device Manager as **"HaptX Airpack"** (class USBDevice), behind a "Hub Controller" device |
| Airpack → PC | The Airpack's **data USB** cable goes to the laptop |
| Glove → Airpack | The glove cable plugs into the **Airpack**. HaptX docs: "the gloves have non-standard power requirements, so direct USB connections to your computer workstation are not supported" |
| Airpack **7V USB port** | A power **output**. **Do not connect it to the laptop** |
| VR / headset USB | Only for SteamVR/VIVE world-position tracking. **Not used** here, because finger tracking doesn't need it |
| COM5 | Appeared once the Airpack was connected. Not used by this project |

### Local network port

| Port | Direction | Format |
|---|---|---|
| TCP **127.0.0.1:65433** (localhost only) | `haptx_artus_teleop.py` **listens**; `haptx_sender.exe` **connects** | One JSON object per line (UTF-8, `\n`-terminated), angles in degrees |

Change it with `--glove-port` (Python) and `--port` (sender).

---

## 3. Software environment

| Component | Version / location |
|---|---|
| OS | Windows 11 Pro |
| HaptX SDK | **3.0.3**, installed from `HaptX_SDK_Installer_3.0.3.exe` to `%LOCALAPPDATA%\Programs\HaptX\SDK` (env var `HAPTX_SDK_HOME`). Only the core SDK is needed |
| HaptX data and logs | `%APPDATA%\HaptX\SDK` (env var `HAPTX_SDK_DATA`). System logs: `Logs\System\LOG_<timestamp>.log`. User profiles and tracker pairings are also stored here |
| HaptX tools | **HaptX Dashboard** (must be running), **User Profile Utility** (sets the operator's hand dimensions) |
| C++ build | **Visual Studio 2019 Community** (generator `"Visual Studio 16 2019"`), **CMake** ≥ 3.15, C++17 |
| Python (hand side, v9 firmware) | **Python 3.12** venv at `Research Robotics\.venv_artus_v1` with `ArtusAPI==1.3.10` (PyPI, legacy), `numpy`, `pyyaml` |
| Python (hand side, v10 firmware) | The Sarcomere repo's `.venv` (Python 3.12) with `requirements_v2.txt`, using the repo's `ArtusAPI_V2` |
| Sarcomere repo | `Sarcomere_Dynamics_Resources` (clone of github.com/Sarcomere-Dynamics). This project lives in `examples/Teleoperation/HaptXGloveControl/` as its own git repo |

> The two ARTUS APIs are both named `ArtusAPI`, so they **must** live in separate environments. Running from the repo root puts the repo's v2 `ArtusAPI/` folder on `sys.path` and shadows the pip v1 package.

---

## 4. Components in detail

### 4.1 `haptx_sender/main.cpp` → `haptx_sender.exe` (glove side)

C++17, linked statically against `HaptxApi.lib` and `openvr_api.lib` from the SDK, plus `ws2_32`, `wsock32` and `Iphlpapi` for sockets. `openvr_api.dll` is copied next to the exe after each build because the static library still loads it.

What it does, in order:

1. **Device discovery.** `HaptxSystem::detectDevices(PluginType::NATIVE_SDK)` lists the mocap systems, and the sender picks the one whose `Glove::handedness` matches `--hand`. It then calls `MocapSystem::init()`. If `Glove::is_simulated` is true, it prints a **SIMULATED** warning: no real finger data will arrive.
2. **User profile.** `UserProfileDatabase::getActiveUsername()` / `getUserProfile()` load the operator's bone lengths from the User Profile Utility. If none is set, it falls back to `UserProfile()` (average hand).
3. **Loop at 90 Hz** (`--rate`):
   1. `MocapSystem::update()` reads sensors. `MOCAP_SOLVER_ERROR` and `MOCAP_BAD_SENSOR_DATA` are tolerated as transient, following HaptX's C++ Starter Project. Any other error drops the frame.
   2. `MocapSystem::addToMocapFrame()` gives fingertip transforms relative to the MCP3 tracking origin.
   3. `AlternateHandIk::addToAnimFrame()` is HaptX's **natural-angle solver**, the same one the Unreal plugin uses in "Natural" mode. Solver hints are carried from frame to frame.
   4. **Fingers (index to pinky):** sends `<finger>_spread`, `_mcp`, `_pip` and `_dip` from `AnimFrame::angles`, converted from radians to degrees, with **flexion negated** (see §5.3).
   5. **Thumb:** the solver returns **no** thumb entry in `AnimFrame::angles`. The sender instead reads each thumb joint's quaternion from `AnimFrame::l_orientations` and converts it to Euler angles. These are sent as `thumb_j<1|2|3>_<x|y|z>` (§5.4).
   6. Sends one JSON line over TCP with `TCP_NODELAY` set. If the Python side disconnects, the sender waits and reconnects.
4. **Diagnostics.** Once a second, if no frame was sent, it prints why frames were dropped, e.g. `Dropped: update() NOT_READY x90;`. Stdout is unbuffered so this shows live even when redirected to a file.
5. Ctrl+C is caught (`SetConsoleCtrlHandler`) for a clean exit.

Build (from `haptx_sender/`):
```bat
cmake -S . -B build -G "Visual Studio 16 2019" -A x64
cmake --build build --config Release
```

### 4.2 `haptx_artus_teleop.py` (bridge and hand control)

| Part | What it does |
|---|---|
| `HaptXSource` | TCP server on 127.0.0.1:65433. Accepts one sender and does non-blocking reads, keeping only the **newest complete line** so it never falls behind. Waits with a 0.5 s accept timeout, because a blocking `accept()` ignores Ctrl+C on Windows |
| `FakeSource` | Built-in fake glove for `--fake`. A clipped cosine with a 10.5 s period that holds about 3 s fully open and about 3 s fully closed |
| `calibrate()` | 12 s operator range-of-motion recording. Beeps at the start and end. Saves `haptx_calibration.json` next to the script (§5.5) |
| `to_artus()` | Maps human joints to 16 ARTUS targets (§5.6) |
| `Smoother` | Exponential moving average (`alpha = 0.35`) plus a **1° deadband**. A command is only sent when some joint changed by at least 1°. Values are rounded to whole degrees |
| `HandV1` | Firmware v9: legacy `ArtusAPI(communication_method="UART", baudrate=921600, communication_frequency=30)`. `connect()` also sends wake-up unless `--awake` is given. Sends `set_joint_angles({name: {"target_angle": a}}, name=True)`, and velocity is filled from the v1 default (80). The per-command console print is muted. Shutdown: `set_home_position()`, wait 1.5 s, `sleep()` |
| `HandV2` | Firmware v10: the repo's `ArtusAPI_V2` over Modbus RTU. Sets velocity and force **once**, then streams angles only (§6, Problem 2). Restores normal Ctrl+C handling (Problem 12) |
| `main()` | Streams at 30 Hz (`--rate`) until Ctrl+C or `--duration`. The `finally` block always opens the hand, then puts it to sleep |

Command-line options:

| Flag | Default | Meaning |
|---|---|---|
| `--api` | `v1` | `v1` for firmware v9.x, `v2` for v10.x |
| `--port` | `COM3` | Serial port of the hand |
| `--hand` | `right` | ARTUS hand side |
| `--baud` | per API | 921600 (v1, USB-C) / 250000 (v2, USB-C) / 115200 (RS485) |
| `--awake` | off | v1: skip wake-up because the hand is still awake |
| `--rate` | 30 | Command rate to the hand, in Hz |
| `--glove-port` | 65433 | TCP port |
| `--calibrate` | off | Re-record the operator's range of motion |
| `--duration` | none | Stop cleanly after N seconds |
| `--fake` | off | Built-in fake glove instead of the socket |

Audio cues, needed because the operator is wearing the glove: 1 beep = calibration started; high beep = calibration done; 2 short beeps = the hand is now following; long low beep = stopping.

### 4.3 Helper scripts

| File | Purpose |
|---|---|
| `test_sender.py` | Fake glove sender. Connects to the bridge and streams a slow open/close motion, which tests the socket path without a glove |
| `check_open_v1.py` | Commands all joints to 0, waits 5 s, and prints the angles the hand reports, marking any more than 5° from 0. Used to diagnose Problem 5 |
| `calibrate_v1.py` | Runs the ARTUS **hardware** calibration through the v1 API: `calibrate(joint=0, calibration_type=0)` (soft: drives each finger to its open endstop), or `--hard` (`calibration_type=1`, finds the open and closed endstops). Then sleeps the hand to save the result |

---

## 5. How calibration and the data transfer work

There are **three separate calibrations** in this system. Don't confuse them:

| Calibration | Owner | What it fixes | When to redo |
|---|---|---|---|
| **HaptX user profile** | HaptX User Profile Utility | The operator's bone lengths and joint positions, used by HaptX's IK to turn fingertip positions into joint angles | New operator |
| **ARTUS hardware zero** | Hand firmware (`calibrate_v1.py`) | Where the robot's own "0°" is. It should be the open endstops | If "all joints 0" isn't fully open |
| **Operator range of motion** | `haptx_artus_teleop.py --calibrate` | The per-joint min/max of the operator in the glove, mapped onto the robot's range | New operator, glove refitted, or motion feels off |

### 5.1 How HaptX measures the hand

- **Sensing.** Finger tracking in the G1 uses **magnetic sensors**. Each glove has a magnetic **emitter**, plus **receivers** near the fingertips. The SDK reports where each sensor is relative to the emitter. Source: HaptX docs, "Coordinate systems and transformations → Magnetic motion tracking".
- **Origin.** `MocapSystem::addToMocapFrame` converts the raw sensor data into **fingertip positions relative to MCP3**, the middle finger's knuckle (metacarpophalangeal joint), which HaptX uses as the hand's tracking origin. Placing the hand in the room additionally needs VIVE trackers through OpenVR (`OpenvrWrapper::getTrackerTransform`). This project doesn't need that, because only finger *angles* are used.
- **Joint angles.** HaptX doesn't measure joint angles directly. The IK solver (`AlternateHandIk`) **infers** them from the fingertip positions and the operator's bone lengths in the user profile, so a correct user profile matters.
- **Output conventions** (from `alternate_hand_ik.h` and `finger_angle_frame.h`):
  - Flexion is in radians, and **curling is negative** ("remember that most flex is negative"). The solver clamps flexion: MCP −95°…+30°, PIP −120°…+25°, DIP −90°…+20°.
  - Adduction (spread) is an angle around a per-finger axis, in radians.
  - Joint quaternions in `AnimFrame::l_orientations` are each **relative to the parent joint**. The thumb's base (joint 1) is additionally rotated by a fixed **resting-pose convention** quaternion, `JOINT1_ORIENT_CONVENTIONS` in `anim_frame.h`. For the right thumb that is (w, x, y, z) = (0.653281, −0.653281, −0.270598, 0.270598).

### 5.2 How the ARTUS Lite measures the hand

- Joint angles are in **degrees**. **0 = open**, as defined by the hand's own hardware calibration to the open endstops. Flex, D2 and D1 run **0 → 90 as the finger curls**.
- Spread is ±17° for the fingers and ±40° for the thumb. Per Sarcomere: "the positive spread value will be towards the right hand thumb, negative spread value is towards the pinky".
- The API also applies a per-joint **rotation direction** for each hand side. For the right hand in v1 (`artus_lite_right.py`), `joint_rotation_directions` is −1 on **all five spread joints** and +1 on every curl joint. So the number you command isn't always the number sent on the wire. That is why §6, Problem 11 was fixed with a measured sign flip rather than from the spec.
- There is **no common origin or coordinate system** between HaptX and ARTUS. HaptX angles are measured about anatomical axes relative to MCP3 and parent joints, with zero at its model's resting pose. ARTUS angles are motor positions with zero at the open endstop. Their zeros and scales differ, and so does their direction for spread. So the bridge does **not** copy angles 1:1. It maps each joint's *observed range* onto the robot's range (§5.6).

### 5.3 Glove-side conversion (in the sender)

| Quantity | HaptX value | Sent as |
|---|---|---|
| Finger MCP/PIP/DIP flexion | `theta_*_rad`, negative = curl | `-theta * 57.2958` degrees, so **positive = curl**, matching ARTUS |
| Finger spread | `adduction.angle_rad` | `angle * 57.2958` degrees (sign left as HaptX gives it; corrected in Python, §5.6) |
| Thumb (3 joints) | Quaternion in `l_orientations` | Joint 1: `inverse(JOINT1_ORIENT_CONVENTIONS) × q`, which removes HaptX's thumb resting offset. Then `Quaternion::toEuler()` (x = roll, y = pitch, z = yaw; radians → degrees) for all 3 joints, sent as `thumb_jN_x/y/z` |

The operator's "open flat" hand is **not** 0 in HaptX's output. For example, middle, ring and pinky PIP read about −15° to −20° when flat, and the spread values sit at offsets such as pinky ≈ −36°. This is expected, and it's handled by the range-of-motion mapping rather than by assuming zero matches.

### 5.4 Choosing the thumb axes (guided pose recording)

The thumb Euler axes don't line up neatly with the ARTUS thumb joints, so they were picked from measured data. The operator held four poses for 8 s each, cued by beeps, and each value was averaged over the last 5 s of the hold (about 450 samples):

| Glove key | Open flat | Fist | Thumb tucked across palm | Thumb out ("L") | Chosen for |
|---|---|---|---|---|---|
| `thumb_j1_z` | 14.6 | 32.4 | **45.2** | **5.0** | `thumb_spread` |
| `thumb_j1_x` | 115.7 | 129.2 | **130.3** | **111.0** | `thumb_flex` |
| `thumb_j2_y` | 0.0 | 0.0 | **62.9** | 0.0 | `thumb_d2` |
| `thumb_j3_y` | −29.1 | **78.9** | −22.5 | −34.5 | `thumb_d1` |

The same recording confirmed that the finger signs are correct. For example, index PIP went from 4.8° (open) to 95.5° (fist), and MCP from −7.0° to 28.2°.

### 5.5 Operator range-of-motion calibration (`--calibrate`)

1. When the sender connects, the bridge records **12 seconds** of data. During it, the operator opens flat, makes a fist, spreads wide, tucks the thumb, and makes an "L" with the thumb.
2. For every key it keeps the **minimum and maximum** seen. These are saved as `{key: [min, max]}` in `haptx_calibration.json`, next to the script.
3. Later runs reuse that file unless `--calibrate` is passed.

Ranges recorded in the successful session (degrees):

| Key | Min | Max | Key | Min | Max |
|---|---|---|---|---|---|
| index_mcp | −10.8 | 31.3 | index_pip | −4.4 | 101.9 |
| middle_mcp | −15.8 | 26.9 | middle_pip | −23.4 | 93.7 |
| ring_mcp | −18.6 | 29.8 | ring_pip | −23.8 | 100.9 |
| pinky_mcp | −16.3 | 22.1 | pinky_pip | −25.0 | 81.3 |
| index_spread | −5.2 | 29.1 | pinky_spread | −43.5 | −13.0 |
| thumb_j1_z | 5.0 | 41.9 | thumb_j1_x | 99.5 | 125.5 |
| thumb_j2_y | 0.0 | 60.7 | thumb_j3_y | −27.8 | 57.1 |

### 5.6 Mapping to the robot (`to_artus`)

For each of the 16 ARTUS joints:

1. **Pick the source** (`HUMAN_SOURCE`):
   - `<finger>_flex` ← `<finger>_mcp`, `<finger>_d2` ← `<finger>_pip`, `<finger>_spread` ← `<finger>_spread`.
   - Thumb: spread ← `thumb_j1_z`, flex ← `thumb_j1_x`, d2 ← `thumb_j2_y`, d1 ← `thumb_j3_y`.
   - Human DIP is **not used**, because ARTUS fingers have no separate DIP motor.
2. **Apply the sign** (`SIGN`): −1 on index, middle, ring and pinky spread, measured on hardware (§6, Problem 11). All others are +1.
3. **Normalize:** `t = (v − min) / (max − min)`, clamped to 0…1. With a −1 sign, the calibrated range is negated and swapped first.
4. **Scale** onto the ARTUS range: `target = ARTUS_MIN + t × (ARTUS_MAX − ARTUS_MIN)`. Flex and curl joints go 0…90; finger spread −17…17; thumb spread −40…40.
5. If a joint moved **less than 2°** during calibration, that joint uses the ARTUS range as-is (avoids dividing by about 0).
6. **Smooth** (EMA, α = 0.35), apply the **1° deadband**, round, and send at **30 Hz**.

If a finger is missing from a frame, the bridge keeps that finger's last value instead of treating it as 0.

So the operator's fully open hand → robot 0 (open), and the operator's tightest fist → robot 90. Each joint's full range is used, whatever the offsets between the two coordinate systems.

---

## 6. Problems encountered and how they were fixed

### Problem 1: `ModuleNotFoundError: No module named 'tqdm'`

```
File "...\ArtusAPI\communication\new_communication.py", line 16, in <module>
    from tqdm import tqdm
ModuleNotFoundError: No module named 'tqdm'
```
- **Cause:** the terminal was using `Research Robotics\.venv`, which is **Python 3.14.3** with no packages installed. The working environment was `Sarcomere_Dynamics_Resources\.venv` (Python 3.12.10, all dependencies present). The Sarcomere README supports Python **3.10–3.13** only.
- **Fix:** activate the correct venv (`...\.venv\Scripts\Activate.ps1`). Don't install into the 3.14 environment.

### Problem 2: original bridge script could never move the hand

An earlier version of `haptx_artus_teleop.py` sent joint dicts keyed `"0"`…`"15"`.
- **Cause:** `ArtusAPI_V2.set_joint_angles` dispatches **by joint name** (`robot.set_joint_angles(..., name=True)` → `set_joint_angles_by_name`). Unknown keys are skipped, and the skip branch logs `target_data['index']` inside an f-string. That raises `KeyError: 'index'` (in `ArtusAPI/robot/bldc_robot/bldcrobot.py`, `set_joint_angles_by_name`).
- **Second issue:** with velocity, force and angle in every dict, v2 sends **three separate Modbus commands per call**, each throttled by `communication_frequency`, so the real rate was far below 30 Hz.
- **Fix:** key by name. In v2, set velocity and force once at startup and stream `target_angle` only.

### Problem 3: CMake couldn't find Visual Studio

```
could not find any instance of Visual Studio.
```
- **Cause:** the `Microsoft Visual Studio\2022` folders exist but are empty. `vswhere.exe -all` showed only **Visual Studio Community 2019** installed.
- **Fix:** use the generator `-G "Visual Studio 16 2019"`.

### Problem 4: the hand ignored every command (firmware v9 vs API v2)

With the hand powered (green LED) and on COM3, a read-only Modbus probe got **no response at all**, across:
- baud rates **250000, 115200, 921600, 57600 and 9600**
- every known slave ID from `ArtusAPI/common/SlaveIDMap.py` (ARTUS Lite left = 1, right = 2, …)
- holding and input register reads (registers 200 and 1), with a 0.5 s timeout, counting even Modbus *exception* replies as a response

pymodbus logged only `No response received after 0 retries`.

- **Diagnosis:** the Sarcomere repo's [docs/COMPATIBILITY.md](https://github.com/Sarcomere-Dynamics/Sarcomere_Dynamics_Resources/blob/main/docs/COMPATIBILITY.md) has: **ARTUS Lite firmware v9.x → API v1.x ("legacy api"); v10.x → API v2.1 (Modbus)**. `changelog/2025-12.md` adds that the Lite stayed on the legacy `ArtusAPI` while new products moved to `ArtusAPIV2`, and that MODBUS RTU was added for the newer firmware. The owner confirmed the hand is **v9**. A v9 hand doesn't speak Modbus, so it ignored every request.
- **Fix:** install the legacy **`ArtusAPI==1.3.10`** from PyPI into a separate venv (`.venv_artus_v1`), because the repo's v1 code had been removed. Its docstring gives the baud rates: "serial over USBC (921600) and serial over RS485 (115200)".
- **Detail that mattered:** a hand-built 33-byte status request got **0 bytes** back. The v1 code (`communication.py`, `_list_to_byte_encode`) frames commands as **34 bytes** with a trailing `\0`. With correct framing, every request returned exactly **65 bytes**, which confirmed the protocol.
- The bridge gained `--api v1|v2`, defaulting to v1.

### Problem 5: hand closed fully but would not open fully

- **Test:** `check_open_v1.py` commanded every joint to 0. The hand **reported 0 on all 16 joints** but was visibly curled: index, middle and ring strongly bent at the middle joints, pinky partly bent, thumb mostly straight.
- **Cause:** the hand's **hardware zero was wrong**. The v1 `ArtusAPI` docstring warns: "Sending the `wake_up` function when the hand IS NOT in an open state will cause it to lose calibration". Powering off or sleeping with the fingers curled has the same effect.
- **Fix:** `calibrate_v1.py` → `ArtusAPI.calibrate(joint=0, calibration_type=0)`. That is the soft calibration: "fingers will go to open endstop". Afterwards the hand opens fully at 0.
- **Prevention:** only wake the hand with its fingers open; always stop with Ctrl+C so the hand opens before sleeping; never cut power with the fingers closed.
- **Related:** the original fake motion only stayed near "open" for about 1.5 s, which is less time than a finger needs to travel 90° at the default speed. It was changed to dwell about 3 s at each end.

### Problem 6: sender output didn't appear when run in the background

- **Cause:** C `printf` is fully buffered when stdout is a file or pipe.
- **Fix:** `setvbuf(stdout, nullptr, _IONBF, 0)`.

### Problem 7: glove "SIMULATED", zero frames sent

```
WARNING: the right glove is SIMULATED (no real hardware detected). No real finger data will be sent.
Glove: G1 large right Glove for Desktop (serial 820EACDA-7021-5A74-C44E-C9F8AF264A98)
Connected to haptx_artus_teleop.py on 127.0.0.1:65433.
No frames sent in the last second. Dropped: update() NOT_READY x90;   (every second)
```
- **Diagnosis:** the SDK's log showed `Mocap: got HDMT_OPEN_ACK` / `HDMT_CAP_START_ACK`, so it saw mocap devices, but every `update()` returned `NOT_READY`. `Get-Process` showed **HaptxDashboard had been running since Oct 19**, before the Airpack was attached.
- **Manual:** `%HAPTX_SDK_HOME%\Documentation\html\page_haptx_dashboard.html`, section **"Using physical and simulated hardware"**. The Dashboard must be in **Device → No Simulation** for physical hardware, and "if both the Airpack and Gloves status icons are green, you are ready to run your HaptX SDK client application". It also says hardware can take **15–20 s** to be detected after a hot-plug, and **not to plug or unplug USB while an SDK app runs**.
- **Fix:** restart the Dashboard and select the right device mode (see Problem 8).

### Problem 8: Airpack hard fault (`DRIVE_SYSTEM_FAULT`)

The Airpack status icon was **red**. The Dashboard log (`%APPDATA%\HaptX\SDK\Logs\System\LOG_20261021T125138-0700.log`):
```
INFO:  Dashboard::MessageDispatcher::buildDriveSystem: Connected to Airpack: USB
INFO:  Dashboard::MessageDispatcher::buildDriveSystem: Firmware version: 2.3.1+353e52bf
ERROR: DriveSystem::fast_shutdown: Failed air_controller shutdown: DRIVE_SYSTEM_FAULT
ERROR: Dashboard::MessageDispatcher::buildDriveSystem: Error shutting down Drive System: DRIVE_SYSTEM_FAULT
ERROR: Dashboard::MessageDispatcher::getDriveSystemStatus: Airpack experienced a hard fault and has shutdown.   (every ~10 s)
```
- **Meaning:** the Dashboard manual's status table says red = "Airpack connection failed; or Airpack reported a hard fault error-condition". `DRIVE_SYSTEM_FAULT` / `air_controller` point to the **pneumatic drive system** (compressor and valves), which produces haptic feedback, not finger tracking.
- **Workaround (in use):** **Device → Simulate Airpack**. Per the same manual page, this "will simulate an Airpack, while still allowing you to use physical HaptX Gloves for motion-capture". In this mode the Airpack icon stays **uncolored**, which is expected. The gloves must still be attached to a **powered-on Airpack connected to the workstation**. The **Battery** indicator then reads **N/A**, which is also expected because it reports the Airpack's battery.
- **Follow-up hiccup:** the Gloves icon went **red** because the Airpack had disappeared from USB: Windows no longer listed "HaptX Airpack". Reconnecting the Airpack's **data USB** fixed it, and the Gloves icon turned **yellow**, meaning one glove was detected (normal for a single glove). The glove then reported as `G1 large right Glove for Mobile`, not simulated, streaming at about 90 Hz.
- **Still open:** the fault itself. Report to HaptX support / the lab's HaptX maintainer with "DRIVE_SYSTEM_FAULT, Airpack firmware 2.3.1, SDK 3.0.3". Until it's fixed there is no haptic feedback.

### Problem 9: no thumb data

- **Symptom:** live data had 16 keys for index to pinky but **none for the thumb**.
- **Cause:** `AlternateHandIk::addToAnimFrame` doesn't populate `AnimFrame::angles[F_THUMB]`.
- **Fix:** read the thumb's joint quaternions from `AnimFrame::l_orientations` instead, remove the joint-1 resting convention, convert to Euler angles, and choose axes from a guided pose recording (§5.4).

### Problem 10: first pose recording was flat

- The first recording (6 s per pose) showed almost no change between "open" and "fist". For example, middle PIP was −20.5° vs −20.2°, though the same joint moved 61° in free motion.
- **Fix:** redo with a 10 s audible countdown and 8 s holds. The second recording moved as expected, e.g. middle PIP −15.5° → 85.1°.

### Problem 11: finger spread reversed

- **Symptom:** tilting the index toward the middle finger moved the robot index outward. Moving the pinky away from the hand moved the robot pinky inward. The same happened on all four fingers.
- **Cause:** HaptX's adduction sign is the mirror of ARTUS spread for this glove and hand. ARTUS also applies its own per-side rotation directions (§5.2).
- **Fix:** `SIGN[<finger>_spread] = -1` for index, middle, ring and pinky. The existing calibration file stays valid, because the mapping negates and swaps the saved range.

### Problem 12: stopping with Ctrl+C

- While waiting for the glove, a blocking `socket.accept()` on Windows ignores Ctrl+C. **Fix:** a 0.5 s accept timeout in a loop.
- In v2, `ArtusAPI_V2.__init__` installs its own SIGINT handler that **sleeps the hand immediately**, before the script can open it. **Fix:** restore `signal.default_int_handler` after creating the API, so the script's `finally` block opens the hand and then sleeps it.

---

## 7. Known limitations and open issues

- **No haptic feedback.** The Airpack pneumatic fault (Problem 8) is unresolved, so the system runs in Simulate Airpack mode.
- **The mapping is linear per joint.** Human and robot kinematics differ: the ARTUS has no finger DIP motor, and its thumb has a different joint layout. Precision pinches may need per-joint curves or fingertip-position retargeting.
- **The thumb uses raw Euler angles,** chosen empirically from one operator. Euler angles can misbehave near extreme poses, and `thumb_j2_y` only changed noticeably in the tucked pose. If the thumb feels off for another operator, re-record the poses (§5.4) and adjust `HUMAN_SOURCE` or `SIGN`.
- **Spread neutral may be off-center.** Calibration maps min…max linearly onto −17…17, so a relaxed hand doesn't necessarily give 0.
- **No force feedback from the robot.** The ARTUS Lite has no force sensors (unlike the Lite+), and haptics are off anyway.
- **Hand positioning in space** (VIVE trackers, OpenVR) isn't implemented. It isn't needed for a fixed-base hand.
- **Firmware path.** Updating the hand to v10 would allow the Modbus API (`--api v2`) with velocity and force control. Confirm with Sarcomere before flashing, because a failed flash can brick the hand.

---

## 8. Reference: where information came from

| Information | Source |
|---|---|
| ARTUS firmware ↔ API compatibility | `Sarcomere_Dynamics_Resources/docs/COMPATIBILITY.md`; `changelog/2025-12.md` |
| ARTUS Lite joint limits, power, LED states, spread direction | `Sarcomere_Dynamics_Resources/ArtusAPI/robot/artus_lite/ARTUS_LITE.md` |
| ARTUS connector pinouts | `Sarcomere_Dynamics_Resources/data/images/wiring_diagram.png` |
| v1 protocol, baud rates, wake-up and calibration warnings, `calibrate()` types | `ArtusAPI==1.3.10` (PyPI): `artus_api.py`, `communication/communication.py`, `communication/UART/uart.py`, `commands/commands.py`, `robot/artus_lite/*.py` |
| v2 name-keyed dispatch, SIGINT handler | `Sarcomere_Dynamics_Resources/ArtusAPI/artus_api_new.py`, `robot/robot.py`, `robot/bldc_robot/bldcrobot.py` |
| Dashboard modes, status icons, Simulate Airpack, USB warnings | `%HAPTX_SDK_HOME%\Documentation\html\page_haptx_dashboard.html` |
| Airpack troubleshooting ("confirm … status and power LEDs", "consult the System Logs") | `%HAPTX_SDK_HOME%\Documentation\html\page_api_troubleshooting.html` |
| Mocap stack, magnetic tracking, MCP3 origin | `page_api_overview.html`, `page_coordinate_systems_and_transformations.html` (same folder) |
| IK solver config, sign conventions, thumb resting quaternion, Euler definition | `%HAPTX_SDK_HOME%\Include\HaptxApi\alternate_hand_ik.h`, `anim_frame.h`, `finger_angle_frame.h`, `quaternion.h` |
| Device detection and mocap loop pattern | HaptX C++ Starter Project: `Documents\HaptX\C++\CppStarterProject\main.cpp`; Unreal plugin `Plugins\Unreal\Haptx\Source\Haptx\Private\hx_hand_actor.cpp` |
| HaptX error logs | `%APPDATA%\HaptX\SDK\Logs\System\LOG_*.log` |
