"""
Pretends to be the HaptX glove: sends a slow open/close motion as JSON lines
to haptx_artus_teleop.py over 127.0.0.1:65433.

Start haptx_artus_teleop.py (without --fake) first, then run this in a second
VS Code terminal. Once this works, the real HaptX sender only has to send the
same JSON with real numbers in it.
"""

import json
import math
import socket
import time

PORT = 65433

sock = socket.create_connection(("127.0.0.1", PORT))
print("Connected. Sending fake glove data, Ctrl+C to stop.")
try:
    while True:
        s = 0.5 - 0.5 * math.cos(time.time() * 0.8)   # 0 = open, 1 = closed
        pose = {}
        for f in ("index", "middle", "ring", "pinky"):
            pose.update({f"{f}_spread": 0.0, f"{f}_mcp": 80 * s, f"{f}_pip": 90 * s, f"{f}_dip": 60 * s})
        pose.update({"thumb_cmc_spread": 20 * s, "thumb_cmc_flex": 50 * s,
                     "thumb_mcp": 50 * s, "thumb_ip": 60 * s})
        sock.sendall((json.dumps(pose) + "\n").encode())
        time.sleep(0.02)  # ~50 Hz
except KeyboardInterrupt:
    pass
finally:
    sock.close()