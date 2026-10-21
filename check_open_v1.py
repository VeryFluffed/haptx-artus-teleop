"""
Checks whether "all joints at 0" really is fully open on an ARTUS Lite with v9 firmware.

Commands every joint to 0 (open), holds for a few seconds, and prints the angles the hand
reports. Run with the legacy API environment:

    .venv_artus_v1\\Scripts\\python.exe check_open_v1.py [--hand left] [--awake]

Reading the result:
  - Reported angles reach ~0 but the hand still LOOKS partly closed -> the hand's zero is off;
    it needs re-calibrating (ask Sarcomere for the v9 calibration procedure).
  - Reported angles stay well above 0 -> the joint can't reach its target (speed, friction,
    or a mechanical stop); note which joints and tell Sarcomere.
  - Hand opens fully and reports ~0 -> the hand is fine; it just needed more time to open.
"""

import argparse
import time

from ArtusAPI import ArtusAPI  # legacy pip package ArtusAPI==1.3.10

JOINTS = ["thumb_spread", "thumb_flex", "thumb_d2", "thumb_d1",
          "index_spread", "index_flex", "index_d2",
          "middle_spread", "middle_flex", "middle_d2",
          "ring_spread", "ring_flex", "ring_d2",
          "pinky_spread", "pinky_flex", "pinky_d2"]


def read_angles(hand, tries=20):
    """Requests feedback and waits up to ~100 ms for the 65-byte reply."""
    comm = hand._communication_handler
    for _ in range(tries):
        comm.send_data(hand._command_handler.get_states_command(), no_debug=1)
        deadline = time.perf_counter() + 0.05
        while time.perf_counter() < deadline:
            ack, data = comm.receive_data() or (None, None)
            if data is not None:
                return data[0:16]
            time.sleep(0.002)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--hand", default="right", choices=["left", "right"])
    ap.add_argument("--awake", action="store_true", help="hand is already awake; skip wake_up")
    args = ap.parse_args()

    hand = ArtusAPI(communication_method="UART", communication_channel_identifier=args.port,
                    robot_type="artus_lite", hand_type=args.hand, baudrate=921600, awake=args.awake)
    comm = hand._communication_handler
    send = comm.send_data
    comm.send_data = lambda m, no_debug=1: send(m, no_debug=1)
    hand.connect()

    print("Commanding all joints to 0 (open) and holding for 5 s...")
    hand._last_command_sent_time = 0
    hand.set_joint_angles({n: {"target_angle": 0} for n in JOINTS}, name=True)
    time.sleep(5)

    angles = read_angles(hand)
    if angles is None:
        print("No feedback received from the hand.")
    else:
        print("\nReported joint angles (target is 0 for all):")
        for name, a in zip(JOINTS, angles):
            flag = "   <-- not at 0" if abs(a) > 5 else ""
            print(f"  {name:<14} {a:>4}{flag}")
    input("\nLook at the hand: is it fully open? Press Enter to put it to sleep...")
    hand.sleep()


if __name__ == "__main__":
    main()
