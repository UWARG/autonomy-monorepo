"""Run the example mission against SITL Plus over MAVLink."""

import logging
import time
from pathlib import Path

from pymavlink import mavutil

logging.basicConfig(level=logging.INFO)
PORT = 5762


def main():
    """Upload a mission and drive the simulated vehicle through takeoff."""
    continue_flag = True

    conn = mavutil.mavlink_connection(f"tcp:127.0.0.1:{PORT}")
    conn.wait_heartbeat()
    print(f"Heartbeat from vehicle: {conn.target_system} {conn.target_component}")
    mission_file = Path(__file__).resolve().parents[1] / "src/mission_load.waypoints"
    lines = []
    with open(mission_file, "r", encoding="utf-8") as file:
        for line in file:
            if line.startswith("#") or line.startswith("QGC WPL"):
                continue
            file_line = line.split("\t")
            file_line[-1] = file_line[-1].strip("\n")
            lines.append(file_line)
    while continue_flag:
        time.sleep(20)
        continue_flag = False
        conn.mav.mission_clear_all_send(
            target_system=conn.target_system,
            target_component=conn.target_component,
        )
        conn.mav.mission_count_send(
            target_system=conn.target_system,
            target_component=conn.target_component,
            count=len(lines),
            mission_type=mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
        )
        for line in lines:
            print(line)
            if len(line) == 12:
                result = conn.recv_match(
                    type=["MISSION_REQUEST", "MISSION_REQUEST_INT"],
                    blocking=True,
                    timeout=5,
                )
                if result is None:
                    logging.error("Failed to receive mission request: %s", result)
                    continue_flag = True
                    continue
                conn.mav.mission_item_int_send(
                    target_system=conn.target_system,
                    target_component=conn.target_component,
                    seq=int(line[0]),
                    current=int(line[1]),
                    frame=int(line[2]),
                    command=int(line[3]),
                    param1=float(line[4]),
                    param2=float(line[5]),
                    param3=float(line[6]),
                    param4=float(line[7]),
                    x=int(float(line[8]) * 1e7),
                    y=int(float(line[9]) * 1e7),
                    z=float(line[10]),
                    autocontinue=int(line[11]),
                )
            else:
                logging.error("Invalid line: %s", line)
                continue_flag = True
                continue
        if continue_flag:
            continue
        message = conn.recv_match(type="MISSION_ACK", blocking=True, timeout=5)
        if message is not None:
            logging.info("Mission uploaded")
        else:
            logging.error("Failed to upload mission")
            continue_flag = True
            continue
        mode_id = conn.mode_mapping()["LOITER"]
        conn.mav.command_long_send(
            target_system=conn.target_system,
            target_component=conn.target_component,
            command=mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            confirmation=0,
            param1=1,
            param2=mode_id,
            param3=0,
            param4=0,
            param5=0,
            param6=0,
            param7=0,
        )
        ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
        if ack is not None and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            logging.info("Mode set")
        else:
            logging.error(
                "Failed to set mode: %s",
                ack.result if ack is not None else "No ack received",
            )
            continue_flag = True
            continue
        conn.mav.command_long_send(
            target_system=conn.target_system,
            target_component=conn.target_component,
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            confirmation=0,
            param1=1,
            param2=0,
            param3=0,
            param4=0,
            param5=0,
            param6=0,
            param7=0,
        )
        ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
        if ack is not None and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            logging.info("Armed")
        else:
            logging.error(
                "Failed to arm: %s",
                ack.result if ack is not None else "No ack received",
            )
            continue_flag = True
            continue
        conn.motors_armed_wait()

        conn.mav.command_long_send(
            target_system=conn.target_system,
            target_component=conn.target_component,
            command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            confirmation=0,
            param1=0,
            param2=0,
            param3=0,
            param4=0,
            param5=0,
            param6=0,
            param7=20,
        )
        ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
        if ack is not None and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            logging.info("Mission started")
        else:
            logging.error(
                "Failed to takeoff: %s",
                ack.result if ack is not None else "No ack received",
            )
            continue_flag = True
            continue
        time.sleep(10)

        mode_id = conn.mode_mapping()["AUTO"]
        conn.mav.command_long_send(
            target_system=conn.target_system,
            target_component=conn.target_component,
            command=mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            confirmation=0,
            param1=1,
            param2=mode_id,
            param3=0,
            param4=0,
            param5=0,
            param6=0,
            param7=0,
        )
        ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
        if ack is not None and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            logging.info("Auto mode set")
        else:
            logging.error(
                "Failed to start mission: %s",
                ack.result if ack is not None else "No ack received",
            )
            continue_flag = True
    logging.info("Starting!")

    while True:
        msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg is not None:
            print(f"Heartbeat from vehicle: {msg.get_type()}")


if __name__ == "__main__":
    main()
