"""SITL battery check for issue #244 (manual integration check, not run by pytest).

Reads the MAVLink stream the same way aeac_telemetry does, feeds it into
VehicleState, and prints once per second:
  - the raw battery_remaining from the latest SYS_STATUS
  - the batteryPercentage that would be sent to the AEAC server
Nothing is sent anywhere.

Run from the aeac_telemetry folder (MAVLINK_URL is optional):
    uv run python tests/integration/sitl_battery_check.py [MAVLINK_URL]
e.g. tcp:127.0.0.1:5762 for Mission Planner SITL directly.
"""

import sys
import time

# pymavlink: library to connect to the drone and read MAVLink messages
from pymavlink import mavutil

# VehicleState: the battery reporting code being tested
from aeac_telemetry.vehicle import VehicleState

URL = sys.argv[1] if len(sys.argv) > 1 else "udpin:0.0.0.0:14551"
# place to listen to the drone message
# if you have another place, listen to that, if not, use 14551 (in my computer)

mav = mavutil.mavlink_connection(URL, source_system=254)
# open radio to find 14551 source
vehicle = VehicleState()
#draft to write percentage on
raw = "none yet"
# raw is the original percentage from drone (beginning: note yet)
last_sys_status = None
# the last time drone show percentage
next_print = time.monotonic()
# whenever has, read the result

print(f"Listening for MAVLink on {URL} ... (Ctrl+C to stop)")
try:
    while True: # forever loop until I put Ctrl C
        msg = mav.recv_match(blocking=True, timeout=0.05)
        # wait for the next message but just max 0.05s, if not, its None 
        now = time.monotonic() # put the time in now
        if msg is not None:
            vehicle.handle(msg, now) # if has the msg, put for vehicalstate to handle
            if msg.get_type() == "SYS_STATUS": # if this is a sys_status (percentage of battery)
                raw = msg.battery_remaining # put into raw
                last_sys_status = now # write the time of that percentage recording
        if now >= next_print: # if its time to print, then print and the next print is the next 1 sec
            next_print = now + 1.0
            packet = vehicle.packet("SITL-TEST", now) # create a dataset to put in server
            age = "never" if last_sys_status is None else f"{now - last_sys_status:.1f}s ago"
            # if never has the percentage or the time between is far
            if packet is None:
                print(f"{time.strftime('%H:%M:%S')}  no heartbeat yet")
            # packet = none (Cannot know whether the drone still run or not)
            else:
                print(
                    f"{time.strftime('%H:%M:%S')}  "
                    f"raw battery_remaining={raw}  "
                    f"(last SYS_STATUS {age})  ->  "
                    f"batteryPercentage={packet['batteryPercentage']}  "
                    f"mode={packet['mode']}"
                )
except KeyboardInterrupt:
    print("stopped")
