"""
Check the Pi <-> Pixhawk serial link: listens on the port at each common baud rate for MAVLink heartbeats.

    ~/yolo/bin/python check_pixhawk_link.py                 # /dev/ttyAMA0
    ~/yolo/bin/python check_pixhawk_link.py /dev/ttyAMA0

Prints, per baud rate, how many bytes arrived and whether they were valid MAVLink from the autopilot.
    no bytes at any rate        -> wiring (Pixhawk TX -> Pi RX, GND), wrong port, or SERIALx_PROTOCOL not MAVLink
    bytes but no heartbeat      -> wrong baud rate or TX/RX swapped / noisy line
    heartbeat at one rate       -> link OK; that is the rate to use (should be 921600 after pi_link_and_mode.parm)
"""

import sys
import time

from pymavlink import mavutil

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyAMA0"
found = None
for baud in (921600, 57600, 115200, 460800):
    m = mavutil.mavlink_connection(PORT, baud=baud, source_system=1, source_component=191)
    t_end, nbytes, hb = time.time() + 4, 0, None
    while time.time() < t_end:
        data = m.port.read(1024) if hasattr(m, "port") else b""
        if data:
            nbytes += len(data)
            try:
                msgs = m.mav.parse_buffer(data) or []
            except Exception:
                msgs = []
            for msg in msgs:
                if msg.get_type() == "HEARTBEAT" and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                    hb = msg
        else:
            time.sleep(0.02)
    m.close()
    if hb:
        mode = mavutil.mode_string_v10(hb)
        print(f"{baud:>7} baud: {nbytes} bytes, HEARTBEAT from system {hb.get_srcSystem()} "
              f"(type {hb.type}, mode {mode}, mavlink {hb.mavlink_version})  <-- LINK OK")
        found = found or baud
    else:
        print(f"{baud:>7} baud: {nbytes} bytes, no heartbeat")

if found:
    print(f"\nPixhawk link works at {found} baud." +
          ("" if found == 921600 else "  Apply pi_link_and_mode.parm (SERIAL2_BAUD 921) or start the mission with "
                                      f"--connect {PORT},{found}"))
else:
    print("\nNo MAVLink from the Pixhawk. Check: Pixhawk TELEM2 TX -> Pi GPIO15 (pin 10), TELEM2 RX -> Pi GPIO14 "
          "(pin 8), GND -> GND (pin 6); SERIAL2_PROTOCOL = 2 (MAVLink2); the Pixhawk is powered.")
