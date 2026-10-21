"""
Re-zeroes an ARTUS Lite with v9 firmware so that "all joints at 0" is fully open again.

Use this when check_open_v1.py reports ~0 on every joint but the hand visibly isn't open.
Run with the legacy API environment:

    .venv_artus_v1\\Scripts\\python.exe calibrate_v1.py [--hand left] [--hard]

  default  soft calibration: every finger drives open until it hits its open endstop,
           and that becomes 0.
  --hard   hard calibration: finds both the open and the closed endstops. Fingers close
           fully during it. Only use it if the soft one doesn't fix the problem.

Keep everything clear of the hand while it runs; it can take up to a couple of minutes.
"""

import argparse
import time

from ArtusAPI import ArtusAPI  # legacy pip package ArtusAPI==1.3.10

JOINTS = ["thumb_spread", "thumb_flex", "thumb_d2", "thumb_d1",
          "index_spread", "index_flex", "index_d2",
          "middle_spread", "middle_flex", "middle_d2",
          "ring_spread", "ring_flex", "ring_d2",
          "pinky_spread", "pinky_flex", "pinky_d2"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--hand", default="right", choices=["left", "right"])
    ap.add_argument("--hard", action="store_true", help="find both endstops (fingers close fully)")
    ap.add_argument("--awake", action="store_true", help="hand is already awake; skip wake_up")
    args = ap.parse_args()

    kind = "HARD (open and closed endstops)" if args.hard else "SOFT (open endstops)"
    input(f"{kind} calibration of the {args.hand} ARTUS Lite on {args.port}.\n"
          "Keep hands and objects clear of the fingers. Press Enter to start (Ctrl+C to cancel)...")

    hand = ArtusAPI(communication_method="UART", communication_channel_identifier=args.port,
                    robot_type="artus_lite", hand_type=args.hand, baudrate=921600, awake=args.awake)
    hand.connect()
    hand.calibrate(joint=0, calibration_type=1 if args.hard else 0)  # blocks until the hand acks

    print("Calibration done. Commanding all joints to 0 (open) to check...")
    time.sleep(1)
    hand._last_command_sent_time = 0
    hand.set_joint_angles({n: {"target_angle": 0} for n in JOINTS}, name=True)
    time.sleep(3)
    input("Is the hand fully open now? Press Enter to put it to sleep (this saves the calibration)...")
    hand.sleep()
    print("Asleep (LED yellow). Power-cycle the hand before the next run.")


if __name__ == "__main__":
    main()
