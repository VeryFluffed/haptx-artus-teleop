# HaptX G1 Glove → ARTUS Lite Teleoperation

Drive an ARTUS Lite from a HaptX G1 glove in real time.

For the full technical write-up, see **[DOCUMENTATION_HapXGlove.md](DOCUMENTATION_HapXGlove.md)**. It covers hardware and ports, how calibration and the coordinate conversion work, and every problem hit during setup with its fix.

```
HaptX G1 glove ──USB/Airpack──▶ haptx_sender.exe ──JSON lines, TCP 127.0.0.1:65433──▶ haptx_artus_teleop.py ──USB-C/RS485──▶ ARTUS Lite
                                (HaptX SDK, C++)                                       (calibrate, map, smooth)
```

| File | Role |
|---|---|
| [`haptx_sender/`](haptx_sender/) | C++ program built against the HaptX SDK. Reads the glove, runs HaptX's natural-angle hand IK, and sends finger angles (degrees, flexion positive when curling). |
| [`haptx_artus_teleop.py`](haptx_artus_teleop.py) | Receives the angles, records the operator's range of motion, maps it onto the 16 ARTUS Lite joints, smooths, and streams position targets. |
| [`test_sender.py`](test_sender.py) | Fake glove that sends a slow open/close motion, for testing without a glove. |

## Daily use

Before each session:
- The HaptX Dashboard is open. Use **Device → No Simulation** if the Airpack is healthy, or **Simulate Airpack** if it isn't (finger tracking still works). The **Gloves** icon must be yellow or green.
- The ARTUS hand has been power-cycled **with its fingers open**, and its LED is green.

Terminal A (robot hand):
```powershell
& "<path>\.venv_artus_v1\Scripts\Activate.ps1"
cd <path>\Sarcomere_Dynamics_Resources\examples\Teleoperation\HaptXGloveControl
python haptx_artus_teleop.py              # add --calibrate for a new operator
```
Terminal B (glove):
```powershell
cd <path>\Sarcomere_Dynamics_Resources\examples\Teleoperation\HaptXGloveControl
.\haptx_sender\build\Release\haptx_sender.exe --hand right
```

Audio cues (the operator is wearing the glove):

| Sound | Meaning |
|---|---|
| 1 beep … high beep | 12 s calibration: open flat, fist, spread wide, thumb tucked, thumb out in an "L" |
| 2 short beeps | The robot hand now follows the glove |
| Long low beep | Stopping: the hand opens and goes to sleep |

Press **Ctrl+C in Terminal A** to stop at any time. The hand opens, then sleeps. `--duration N` stops automatically after N seconds instead.

## Getting the code

This folder is its own repo, and it lives inside a clone of Sarcomere's [Sarcomere_Dynamics_Resources](https://github.com/Sarcomere-Dynamics/Sarcomere_Dynamics_Resources). The `--api v2` path loads the Artus API from that clone.

```powershell
git clone https://github.com/Sarcomere-Dynamics/Sarcomere_Dynamics_Resources.git
cd Sarcomere_Dynamics_Resources\examples\Teleoperation
git clone https://github.com/VeryFluffed/haptx-artus-teleop.git HaptXGloveControl
```

## Requirements

- **HaptX SDK 3.x** installed (sets `HAPTX_SDK_HOME`). Only the core SDK is needed; the Unity, Unreal, and ROS parts are not used.
- **Visual Studio 2019 or 2022** with the "Desktop development with C++" workload, and **CMake** ≥ 3.15.
- **Python 3.10–3.13**, the FTDI driver for the hand, and the ARTUS API that matches the hand's firmware ([docs/COMPATIBILITY.md](../../../docs/COMPATIBILITY.md)):

| Hand firmware | `--api` | Python environment | USB-C baud |
|---|---|---|---|
| **v9.x** | `v1` (default) | A separate venv with the legacy pip package: `python -m venv .venv_artus_v1` then `.venv_artus_v1\Scripts\pip install ArtusAPI==1.3.10 numpy pyyaml` | 921600 |
| **v10.x** | `v2` | This repo's `.venv` (`pip install -r requirements_v2.txt`) | 250000 |

  Keep the two APIs in separate environments; both packages are named `ArtusAPI`. A v9 hand ignores the v2 (Modbus) API completely, and the reverse is also true.
- A HaptX user profile for the operator, created in the **HaptX User Profile Utility** and set as active. Without it, the sender uses average hand dimensions, which still works but is less accurate.

## 1. Build the sender (once)

From `haptx_sender/`:

```bat
cmake -S . -B build -G "Visual Studio 16 2019" -A x64
cmake --build build --config Release
```

Use `"Visual Studio 17 2022"` if that is what you have installed. The output is `haptx_sender\build\Release\haptx_sender.exe`.

## 2. Test in stages

Run these from this folder. Every stage needs the ARTUS Lite powered and connected, with its port and baud rate set correctly (see [Command-line options](#command-line-options)).

1. **Hand only.** This runs a fake glove inside the script:
   ```bat
   python haptx_artus_teleop.py --port COM3 --fake
   ```
2. **Socket pipe, no glove.** In terminal A, run `python haptx_artus_teleop.py --port COM3`. In terminal B, run `python test_sender.py`.
   If no `haptx_calibration.json` exists, terminal A calibrates on the fake motion first. Delete that file before stage 3, or use `--calibrate` there (stage 3 already does).
3. **Real glove.** Power on the Airpack, put on the glove, and confirm in the HaptX Dashboard that it is detected. Then:
   ```bat
   :: terminal A
   python haptx_artus_teleop.py --port COM3 --hand right --calibrate
   :: terminal B
   haptx_sender\build\Release\haptx_sender.exe --hand right --print
   ```
   During the 12 s calibration, open the hand flat, make a fist, spread the fingers wide, and sweep the thumb through its full range. The result is saved to `haptx_calibration.json` next to the script and reused on later runs. Pass `--calibrate` again to redo it, for example when a different operator wears the glove.

Stop with **Ctrl+C** in terminal A. The hand opens and goes to sleep.

## Webcam instead of the glove

`--source camera` tracks a bare hand on a webcam with Google MediaPipe ([`../GoogleMediaPipeControl/mp_hand_source.py`](../GoogleMediaPipeControl/mp_hand_source.py)). Everything after sensing (calibration, mapping, smoothing, v1/v2 hand code, clean shutdown) is the same as with the glove, so it works with the v9 hand. Install once into the hand's venv:

```powershell
.venv_artus_v1\Scripts\pip install "mediapipe>=0.10.31" opencv-python
```

```powershell
python ..\GoogleMediaPipeControl\mp_hand_source.py                # camera only: print angles, no robot
python haptx_artus_teleop.py --source camera --calibrate          # drive the hand
```

A mirrored preview window shows the tracked hand; press **q** or **Esc** in it to stop (same shutdown as Ctrl+C). Calibration goes to `camera_calibration.json`, separate from the glove's. Keep the whole hand in view with the palm toward the camera. If finger spread goes the wrong way, flip it in `SIGN` in `mp_hand_source.py`.

## Contact feedback

The plain ARTUS Lite has no fingertip force sensors, so `--contact` infers contact instead: a finger whose flex joints stop well short of their target, and stay still for a few reads, is touching something. `--fingertip` reads the 3-axis fingertip sensors on an ARTUS Lite Plus (firmware v10, `--api v2 --robot artus_lite_plus`). Changes print as `Contact: index, middle`. `ContactMonitor` is also where glove haptics would hook in once the Airpack works.

The v1 path reads feedback through the legacy package's internals and has not been tested on the hand yet. Try it with `--fake --contact` first, holding an object in the hand's path.

## Command-line options

`haptx_sender.exe`
| Flag | Default | Meaning |
|---|---|---|
| `--hand` | `right` | Which glove to read |
| `--port` | `65433` | TCP port of `haptx_artus_teleop.py` |
| `--rate` | `90` | Glove sample rate in Hz |
| `--print` | off | Print the outgoing angles 4× per second |

`haptx_artus_teleop.py`
| Flag | Default | Meaning |
|---|---|---|
| `--api` | `v1` | `v1` for firmware v9.x, `v2` for firmware v10.x |
| `--port` | `COM3` | Serial port of the ARTUS hand |
| `--hand` | `right` | ARTUS hand side |
| `--baud` | per API | USB-C: `921600` (v1) or `250000` (v2). RS485: `115200` |
| `--awake` | off | v1 only: skip `wake_up` because the hand is still awake from an earlier run. Waking with the fingers **not open** makes the hand lose its calibration |
| `--rate` | `30` | Command rate to the hand in Hz |
| `--glove-port` | `65433` | TCP port the sender connects to |
| `--calibrate` | off | Re-record the operator's range of motion |
| `--duration` | none | Stop cleanly after this many seconds (default: run until Ctrl+C) |
| `--source` | `haptx` | `haptx` glove, `camera` (webcam + MediaPipe), or `fake` |
| `--fake` | off | Same as `--source fake`: built-in fake glove, no socket |
| `--camera` | first working | `--source camera`: webcam index |
| `--robot` | `artus_lite` | v2 only: `artus_lite_plus` for the hand with fingertip sensors |
| `--contact` | off | Report fingers that stall against an object |
| `--fingertip` | off | Read fingertip force sensors (v2, Lite Plus) |
| `--force-threshold` | `1.0` | `--fingertip`: force magnitude that counts as contact |
| `--feedback-rate` | `5` | Hz for `--contact` / `--fingertip` reads |

## Joint mapping

| ARTUS Lite joint | Human joint (sender key) |
|---|---|
| `thumb_spread` / `thumb_flex` / `thumb_d2` / `thumb_d1` | `thumb_j1_z` / `thumb_j1_x` / `thumb_j2_y` / `thumb_j3_y` (raw thumb joint Euler angles; HaptX gives no thumb angles) |
| `<finger>_spread` | `<finger>_spread` (MCP adduction) |
| `<finger>_flex` | `<finger>_mcp` |
| `<finger>_d2` | `<finger>_pip` |

The human DIP angles are sent but not used, because the ARTUS Lite has no separate DIP joint on the fingers.

## Tuning and troubleshooting

- **A joint moves the wrong way.** Spread direction in particular can be reversed. Set that joint to `-1` in the `SIGN` dict in `haptx_artus_teleop.py`, then recalibrate.
- **Jittery motion.** Lower `alpha` or raise `deadband` in `Smoother`.
- **Laggy motion.** Raise `alpha`, or raise `--rate` (the hand accepts up to about 50 Hz).
- **The sender says "SIMULATED".** The SDK found no real glove. Check the Airpack power and USB connection, and confirm in the HaptX Dashboard that the glove shows up.
- **The thumb looks off.** Run the sender with `--print`, move only the thumb, and check which `thumb_*` values change. HaptX's thumb CMC conventions differ from the fingers, so the thumb may need its own `SIGN` entries or a different `HUMAN_SOURCE` mapping.
