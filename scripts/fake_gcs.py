"""Minimal stand-in ground station: listens on the QGC port (14550) and sends
GCS heartbeats back to PX4 at 1 Hz, so PX4's 'GCS connected' arming check passes.
Runs for the given number of seconds (default 300)."""
import sys
import time

from pymavlink import mavutil

duration = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
conn = mavutil.mavlink_connection("udpin:127.0.0.1:14550", source_system=255)
conn.wait_heartbeat(timeout=60)  # learn PX4's address from its first heartbeat
print(f"fake_gcs: connected to system {conn.target_system}", flush=True)

end = time.time() + duration
while time.time() < end:
    conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    for _ in range(20):  # drain incoming messages for ~1 s
        conn.recv_match(blocking=True, timeout=0.05)
