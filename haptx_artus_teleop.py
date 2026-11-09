"""
HaptX glove -> ARTUS Lite teleoperation bridge.

Drop this file in  Sarcomere_Dynamics_Resources/examples/Teleoperation/HaptXGloveControl/
and run it from there.

Pipeline (same idea as the Manus example, minus the Manus-specific parts):
    1. SENSE   HaptXSource.read()  -> human joint angles in degrees
    2. MAP     calibrate + rescale  -> 16 ARTUS Lite joint targets, clamped
    3. ACT     ArtusAPI_V2.set_joint_angles() at a fixed rate

Glove data arrives over a local TCP socket as JSON lines (see HaptXSource).
The glove side is haptx_sender/ (C++, built against the HaptX SDK), which
pushes finger angles to that socket. See README.md in this folder.

Test order:
    python haptx_artus_teleop.py --fake       # hand only, no glove
    python test_sender.py  +  this script without --fake   # socket pipe, no glove
    haptx_sender.exe       +  this script --calibrate      # the real thing

No glove? --source camera tracks a bare hand on a webcam with MediaPipe instead
(../GoogleMediaPipeControl/mp_hand_source.py). Same calibration, mapping and hand code.

Two hand APIs, picked with --api (see docs/COMPATIBILITY.md):
    v1  ARTUS Lite firmware v9.x  -> legacy pip package ArtusAPI==1.3.10, run with .venv_artus_v1
    v2  ARTUS Lite firmware v10.x -> this repo's ArtusAPI_V2 (Modbus), run with the repo's .venv

Contact feedback (optional, see ContactMonitor):
    --contact    finger stalls short of its target -> touching something. Any ARTUS Lite.
    --fingertip  fingertip force sensors. Needs --api v2 --robot artus_lite_plus.
"""

import argparse
import functools
import json
import math
import os
import signal
import sys
import time

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

# ---------------------------------------------------------------------------
# ARTUS Lite joint order (ArtusAPI/robot/artus_lite/artus_lite.py)
# ---------------------------------------------------------------------------
ARTUS_JOINTS = [
    "thumb_spread", "thumb_flex", "thumb_d2", "thumb_d1",
    "index_spread", "index_flex", "index_d2",
    "middle_spread", "middle_flex", "middle_d2",
    "ring_spread", "ring_flex", "ring_d2",
    "pinky_spread", "pinky_flex", "pinky_d2",
]
ARTUS_MIN = [-40, 0, 0, 0] + [-17, 0, 0] * 4
ARTUS_MAX = [40, 90, 90, 90] + [17, 90, 90] * 4

# Which human joint drives each ARTUS joint. Human keys are what read() returns.
#   fingers: <finger>_spread (MCP abduction), <finger>_mcp, <finger>_pip, <finger>_dip
#   thumb:   HaptX's solver gives no thumb angles, so the sender sends raw Euler angles of each
#            thumb joint (thumb_j<1-3>_<x|y|z>). Axes picked from a guided pose recording:
#            j1_z 45 tucked -> 5 out wide, j1_x 111 out -> 130 tucked, j2_y 0 -> 63 tucked,
#            j3_y -30 open -> 79 fist.
HUMAN_SOURCE = {
    "thumb_spread": "thumb_j1_z",
    "thumb_flex":   "thumb_j1_x",
    "thumb_d2":     "thumb_j2_y",
    "thumb_d1":     "thumb_j3_y",
    **{f"{f}_spread": f"{f}_spread" for f in ("index", "middle", "ring", "pinky")},
    **{f"{f}_flex":   f"{f}_mcp"    for f in ("index", "middle", "ring", "pinky")},
    **{f"{f}_d2":     f"{f}_pip"    for f in ("index", "middle", "ring", "pinky")},
}
# Flip a sign here if a joint moves the wrong way (spread direction differs by hand).
SIGN = {name: 1 for name in ARTUS_JOINTS}
# HaptX finger adduction is mirrored relative to ARTUS spread (verified on a right G1 glove
# driving a right ARTUS Lite: index toward middle moved the robot index outward).
SIGN.update({f"{f}_spread": -1 for f in ("index", "middle", "ring", "pinky")})

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "haptx_calibration.json")
# The camera measures different quantities from the glove, so it keeps its own calibration.
CAMERA_CALIB_FILE = os.path.join(HERE, "camera_calibration.json")
CAMERA_DIR = os.path.join(os.path.dirname(HERE), "GoogleMediaPipeControl")


# ---------------------------------------------------------------------------
# 1. SENSE  -- the part you fill in
# ---------------------------------------------------------------------------
class HaptXSource:
    """Receives glove data over a local TCP socket (same pattern as the Manus example).

    Whatever program talks to the HaptX SDK (their C++ sample, a ROS node,
    or test_sender.py) connects to 127.0.0.1:<port> and sends one JSON object
    per line, angles in degrees, e.g.
      {"index_spread": 3.1, "index_mcp": 42.0, "index_pip": 55.2, "index_dip": 30.0,
       ..., "thumb_j1_z": 10, "thumb_j1_x": 20, "thumb_j2_y": 15, "thumb_j3_y": 25}
    read() returns the newest complete message, or None if nothing new arrived.
    """

    def __init__(self, port=65433):
        import socket
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("127.0.0.1", port))
        self.server.listen(1)
        print(f"Waiting for the glove sender on 127.0.0.1:{port} ... (Ctrl+C to quit)")
        self.server.settimeout(0.5)  # a blocking accept() ignores Ctrl+C on Windows
        while True:
            try:
                self.conn, _ = self.server.accept()
                break
            except socket.timeout:
                continue
        self.conn.setblocking(False)
        self.buf = b""
        print("Glove sender connected.")

    def read(self):
        try:
            chunk = self.conn.recv(65536)
            if not chunk:
                raise ConnectionError("Glove sender disconnected")
            self.buf += chunk
        except BlockingIOError:
            pass
        lines = self.buf.split(b"\n")
        self.buf = lines[-1]          # keep any half-received message
        complete = [l for l in lines[:-1] if l.strip()]
        return json.loads(complete[-1]) if complete else None


class FakeSource:
    """Slow open/close motion so you can test the ARTUS side with no glove."""

    def read(self):
        # 0 -> 1 -> 0, clipped so it dwells ~2 s fully open and ~2 s fully closed each cycle;
        # a finger needs >1 s to travel 90 deg at the hand's default speed.
        s = min(max(0.5 - 0.8 * math.cos(time.time() * 0.6), 0.0), 1.0)
        pose = {}
        for f in ("index", "middle", "ring", "pinky"):
            pose.update({f"{f}_spread": 0.0, f"{f}_mcp": 80 * s, f"{f}_pip": 90 * s, f"{f}_dip": 60 * s})
        pose.update({"thumb_j1_z": 20 * s, "thumb_j1_x": 50 * s, "thumb_j2_y": 50 * s, "thumb_j3_y": 60 * s})
        return pose


# ---------------------------------------------------------------------------
# 2. MAP
# ---------------------------------------------------------------------------
def beep(freq, ms):
    """Audible cue for the operator, who is wearing the glove and may not see the screen."""
    try:
        import winsound
        winsound.Beep(freq, ms)
    except (ImportError, RuntimeError):
        print("\a", end="", flush=True)


def calibrate(source, calib_file, seconds=12):
    """Record the operator's range of motion: open hand, fist, spread, thumb circles."""
    print(f"Calibrating for {seconds}s: open flat, make a fist, spread wide, sweep the thumb.")
    beep(1000, 400)  # start
    lo, hi = {}, {}
    end = time.time() + seconds
    while time.time() < end:
        pose = source.read()
        if pose:
            for k, v in pose.items():
                lo[k] = min(lo.get(k, v), v)
                hi[k] = max(hi.get(k, v), v)
        time.sleep(0.01)
    beep(1500, 700)  # done
    calib = {k: [lo[k], hi[k]] for k in lo}
    with open(calib_file, "w") as fh:
        json.dump(calib, fh, indent=2)
    print(f"Saved {calib_file}")
    return calib


def to_artus(pose, calib, source_map=HUMAN_SOURCE, sign=SIGN):
    """Human pose dict -> 16 clamped ARTUS joint targets (degrees)."""
    out = []
    for i, name in enumerate(ARTUS_JOINTS):
        v = pose.get(source_map[name], 0.0) * sign[name]
        lo, hi = calib.get(source_map[name], [ARTUS_MIN[i], ARTUS_MAX[i]])
        if hi - lo < 2.0:  # joint barely moved during calibration -> use the hand's own range
            lo, hi = ARTUS_MIN[i], ARTUS_MAX[i]
        elif sign[name] < 0:
            lo, hi = -hi, -lo
        t = (v - lo) / (hi - lo)
        t = min(max(t, 0.0), 1.0)
        out.append(ARTUS_MIN[i] + t * (ARTUS_MAX[i] - ARTUS_MIN[i]))
    return out


class Smoother:
    """Exponential moving average + deadband, to stop jitter and command spam."""

    def __init__(self, alpha=0.35, deadband=1.0):
        self.alpha, self.deadband, self.state, self.sent = alpha, deadband, None, None

    def __call__(self, x):
        self.state = x if self.state is None else [self.alpha * a + (1 - self.alpha) * b for a, b in zip(x, self.state)]
        if self.sent and max(abs(a - b) for a, b in zip(self.state, self.sent)) < self.deadband:
            return None
        self.sent = list(self.state)
        return [round(v) for v in self.state]


# ---------------------------------------------------------------------------
# 3. ACT
# ---------------------------------------------------------------------------
class HandV1:
    """ARTUS Lite on firmware v9.x via the legacy ArtusAPI==1.3.10 pip package."""

    def __init__(self, args):
        try:
            from ArtusAPI import ArtusAPI  # the pip package; the repo's folder only has ArtusAPI_V2
        except ImportError as e:
            sys.exit(f"--api v1 needs the legacy package: run with .venv_artus_v1\\Scripts\\python.exe ({e})")
        self.hand = ArtusAPI(communication_method="UART", communication_channel_identifier=args.port,
                             robot_type="artus_lite", hand_type=args.hand,
                             communication_frequency=args.rate, baudrate=args.baud or 921600,
                             awake=args.awake)
        # v1 prints every command it sends; at 30 Hz that buries everything else
        comm = self.hand._communication_handler
        comm.send_data = functools.partial(comm.send_data, no_debug=1)
        # connect() also sends wake_up (unless --awake). Fingers must be OPEN when it does,
        # or the hand loses its calibration.
        self.hand.connect()

    def send(self, targets):
        # velocity is filled from the hand's defaults when omitted
        self.hand.set_joint_angles({n: {"target_angle": a} for n, a in zip(ARTUS_JOINTS, targets)}, name=True)

    def read_angles(self):
        """Measured joint angles {name: deg} from the reply to the PREVIOUS call, then asks again.

        v1's get_joint_angles() sends a request and reads 1 ms later, but its UART receive
        is non-blocking and the reply usually isn't there yet. So request on one feedback
        tick and collect on the next (one tick of latency). Uses v1 internals, which are
        fixed at ArtusAPI==1.3.10.
        """
        comm = self.hand._communication_handler
        frame = None
        while True:  # drain, keep the newest complete frame
            r = comm.receive_data()
            if not r or r[1] is None:
                break
            frame = r
        comm.send_data(self.hand._command_handler.get_states_command())
        # the decoder fixes flex-joint signs in place and returns None on a bad frame
        if frame is None or self.hand._robot_handler.get_joint_angles(frame) is None:
            return None
        return dict(zip(ARTUS_JOINTS, frame[1][:16]))

    def read_fingertip(self):
        return None  # the plain ARTUS Lite has no fingertip sensors

    def shutdown(self):
        self.hand.set_home_position()
        time.sleep(1.5)
        self.hand.sleep()


class HandV2:
    """ARTUS Lite on firmware v10.x via this repo's ArtusAPI_V2 (Modbus)."""

    def __init__(self, args):
        sys.path.insert(0, PROJECT_ROOT)  # use the repo's ArtusAPI, not an older pip-installed copy
        from ArtusAPI.artus_api_new import ArtusAPI_V2
        # artus_lite_plus has the same 16 joints plus a 3-axis force sensor per fingertip
        self.hand = ArtusAPI_V2(robot_type=args.robot, hand_type=args.hand,
                                communication_method=args.comm,
                                communication_channel_identifier=args.port,
                                communication_frequency=args.rate,
                                baudrate=args.baud or 250000)
        # ArtusAPI_V2 installs a Ctrl+C handler that sleeps the hand immediately, before
        # shutdown() can open it. Restore normal Ctrl+C so main()'s finally block runs first.
        signal.signal(signal.SIGINT, signal.default_int_handler)
        self.hand.wake_up(control_type=3)  # position control -- the Manus example skips this
        robot = self.hand._robot_handler.robot
        self.vel = robot.default_velocity
        # set_joint_angles is keyed by joint NAME and does NOT fill in velocity/force for you.
        # Each field present costs its own Modbus command, so set velocity/force once here
        # and stream only target_angle in the loop.
        self.hand.set_joint_angles({n: {"target_velocity": self.vel, "target_force": robot.default_force}
                                    for n in ARTUS_JOINTS})

    def send(self, targets):
        self.hand.set_joint_angles({n: {"target_angle": a} for n, a in zip(ARTUS_JOINTS, targets)})

    def read_angles(self):
        """Measured joint angles {name: deg}, or None. One Modbus read."""
        return self.hand.get_joint_angles() or None

    def read_fingertip(self):
        """{finger: {"x", "y", "z"}} from the fingertip sensors, or None if the hand has none."""
        if not self.hand._robot_handler.robot.force_sensors:
            return None
        return self.hand.get_fingertip_forces() or None

    def shutdown(self):
        self.hand.set_joint_angles({n: {"target_angle": 0, "target_velocity": self.vel} for n in ARTUS_JOINTS})
        time.sleep(1.5)
        self.hand.sleep()


# ---------------------------------------------------------------------------
# 4. FEEL  -- which fingers are touching something
# ---------------------------------------------------------------------------
FINGER_FLEX_JOINTS = {
    "thumb": ["thumb_flex", "thumb_d2", "thumb_d1"],
    **{f: [f"{f}_flex", f"{f}_d2"] for f in ("index", "middle", "ring", "pinky")},
}


class ContactMonitor:
    """Works out which fingers are in contact from the hand's own feedback.

    Two signals; either one marks a finger as touching:
      position   the finger's flex joints are well short of their target AND have stopped
                 moving for a few reads. A finger that is merely still travelling keeps
                 moving, so it isn't flagged. The only signal a plain ARTUS Lite has.
      fingertip  force magnitude over a threshold (ARTUS Lite Plus, firmware v10).
    The result is printed when it changes; it is also the hook for glove haptics later.
    """

    def __init__(self, lag_deg=12.0, still_deg=1.5, reads=3, force=1.0):
        self.lag_deg, self.still_deg, self.reads, self.force = lag_deg, still_deg, reads, force
        self.prev = None
        self.stalled = dict.fromkeys(FINGER_FLEX_JOINTS, 0)
        self.by_position = set()
        self.touching = set()

    def update(self, commanded, actual=None, fingertip=None):
        if commanded and actual:
            for f, joints in FINGER_FLEX_JOINTS.items():
                lag = max(commanded[j] - actual[j] for j in joints)  # > 0: short of a closing target
                moved = max(abs(actual[j] - self.prev[j]) for j in joints) if self.prev else math.inf
                self.stalled[f] = self.stalled[f] + 1 if lag > self.lag_deg and moved < self.still_deg else 0
            self.by_position = {f for f, n in self.stalled.items() if n >= self.reads}
            self.prev = actual
        # a missed position read keeps the last position result instead of clearing it
        forces = {f: math.sqrt(v["x"] ** 2 + v["y"] ** 2 + v["z"] ** 2) for f, v in (fingertip or {}).items()}
        touching = self.by_position | {f for f, n in forces.items() if n > self.force}
        if touching != self.touching:
            self.touching = touching
            names = [f + (f" ({forces[f]:.2f})" if f in forces else "") for f in FINGER_FLEX_JOINTS if f in touching]
            print("Contact:", ", ".join(names) if names else "none")
        return touching


def make_source(args):
    """Returns (source, calibration file, human->ARTUS key map, sign map)."""
    if args.source == "fake":
        return FakeSource(), CALIB_FILE, HUMAN_SOURCE, SIGN
    if args.source == "camera":
        sys.path.insert(0, CAMERA_DIR)
        try:
            import mp_hand_source
        except ImportError as e:
            sys.exit(f"--source camera needs: pip install \"mediapipe>=0.10.31\" opencv-python ({e})")
        source = mp_hand_source.CameraSource(hand=args.hand, camera=args.camera)
        # the camera source already returns one angle per ARTUS joint, keyed by ARTUS name
        return source, CAMERA_CALIB_FILE, {n: n for n in ARTUS_JOINTS}, mp_hand_source.SIGN
    return HaptXSource(args.glove_port), CALIB_FILE, HUMAN_SOURCE, SIGN


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--api", default="v1", choices=["v1", "v2"],
                    help="v1 for ARTUS Lite firmware v9.x, v2 for firmware v10.x")
    ap.add_argument("--port", default="COM3", help="serial port of the ARTUS hand")
    ap.add_argument("--hand", default="right", choices=["left", "right"])
    ap.add_argument("--comm", default="RS485_RTU", help="v2 only: communication_method (serial UART also uses RS485_RTU)")
    ap.add_argument("--baud", type=int, default=None,
                    help="default 921600 for v1 (USB-C), 250000 for v2 (USB-C); 115200 for RS485")
    ap.add_argument("--awake", action="store_true",
                    help="v1 only: skip wake_up because the hand is already awake from an earlier run")
    ap.add_argument("--rate", type=float, default=30.0, help="command rate in Hz")
    ap.add_argument("--robot", default="artus_lite", choices=["artus_lite", "artus_lite_plus"],
                    help="v2 only: artus_lite_plus has fingertip force sensors")
    ap.add_argument("--source", default="haptx", choices=["haptx", "camera", "fake"],
                    help="haptx glove, webcam (MediaPipe), or a fake open/close motion")
    ap.add_argument("--fake", action="store_true", help="same as --source fake")
    ap.add_argument("--camera", type=int, default=None, help="--source camera: webcam index (default: first working)")
    ap.add_argument("--glove-port", type=int, default=65433, help="local TCP port the glove sender connects to")
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--duration", type=float, default=None,
                    help="stop cleanly (open hand, sleep) after this many seconds of streaming")
    ap.add_argument("--contact", action="store_true",
                    help="read joint angles back and report fingers that stall against an object")
    ap.add_argument("--fingertip", action="store_true",
                    help="read fingertip force sensors (needs --api v2 --robot artus_lite_plus)")
    ap.add_argument("--force-threshold", type=float, default=1.0,
                    help="--fingertip: force magnitude that counts as contact, in the sensor's units")
    ap.add_argument("--feedback-rate", type=float, default=5.0,
                    help="Hz for --contact/--fingertip reads; each read costs bus time on the command link")
    args = ap.parse_args()
    if args.fake:
        args.source = "fake"
    if args.fingertip and (args.api != "v2" or args.robot != "artus_lite_plus"):
        ap.error("--fingertip needs --api v2 --robot artus_lite_plus (the plain ARTUS Lite has no fingertip sensors)")
    if args.api == "v1" and args.robot != "artus_lite":
        ap.error("--robot only applies to --api v2")

    source, calib_file, source_map, sign = make_source(args)
    if args.calibrate or not os.path.exists(calib_file):
        calib = {} if args.source == "fake" else calibrate(source, calib_file)
    else:
        with open(calib_file) as fh:
            calib = json.load(fh)

    hand = HandV1(args) if args.api == "v1" else HandV2(args)

    smooth = Smoother()
    period = 1.0 / args.rate
    pose = {}  # last known value of every human joint; the sender may skip a finger for a frame
    monitor = ContactMonitor(force=args.force_threshold) if args.contact or args.fingertip else None
    commanded = None
    next_feedback = 0.0
    print("Streaming. Ctrl+C to stop.")
    beep(1200, 150)  # two short beeps: the robot hand now follows the glove
    beep(1200, 150)
    end = time.time() + args.duration if args.duration else float("inf")
    try:
        while time.time() < end:
            t0 = time.time()
            new = source.read()
            if new:
                pose.update(new)
                targets = smooth(to_artus(pose, calib, source_map, sign))
                if targets:
                    hand.send(targets)
                    commanded = dict(zip(ARTUS_JOINTS, targets))
            if monitor and t0 >= next_feedback:
                next_feedback = t0 + 1.0 / args.feedback_rate
                monitor.update(commanded,
                               hand.read_angles() if args.contact else None,
                               hand.read_fingertip() if args.fingertip else None)
            time.sleep(max(0.0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        print("Opening hand and sleeping...")
        beep(500, 700)  # long low beep: session over, hand opening
        hand.shutdown()
        if hasattr(source, "close"):
            source.close()


if __name__ == "__main__":
    main()