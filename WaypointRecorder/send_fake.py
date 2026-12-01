#!/usr/bin/env python3
"""Fake vision stream for testing the recorder (UDP broadcast, port 5000).

    python3 send_fake.py [dest_ip]       # default: 127.0.0.1
    python3 send_fake.py 255.255.255.255 # broadcast
"""
import json
import socket
import sys
import time

dest = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

t0 = time.time()
while True:
    t = time.time() - t0
    msg = {"timestamp": time.time(), "board_detected": True,
           "markers": [{"id": 13, "x": -0.208 + 0.0004 * (t % 1), "y": 1.007,
                        "angle": -90.0 + 0.3 * (t % 2)}]}
    s.sendto(json.dumps(msg).encode(), (dest, 5000))
    time.sleep(0.05)
