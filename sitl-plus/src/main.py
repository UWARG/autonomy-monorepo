#!/usr/bin/env python3
"""PyBullet SITL physics simulation entry point."""

import json
import logging
import math
import os
import socket
import struct
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pybullet as p
import pybullet_data
from pymavlink.quaternion import Quaternion
from pymavlink.rotmat import Vector3
from scipy.spatial.transform import Rotation as R

import constants
import sensor_config as sensor_ports
import state
from camera import Camera
from iris import Iris
from object import Object
from range_finder import Range_Finder

logging.basicConfig(level=logging.INFO)

RATE_HZ = int(os.getenv("SIM_RATE_HZ", "800"))
TIME_STEP = 1.0 / RATE_HZ
GRAVITY_MSS = 9.80665
POSE_STEPS = 50
CAMERA_STEPS = max(1, round(RATE_HZ / constants.CAMERA_FPS))
RANGE_STEPS = max(1, round(RATE_HZ / constants.RANGE_FINDER_FPS))
MISSED_FRAMES_ALLOWED = 5
TELEM_PORT = 4000
PRINT_FRAME_COUNT = 1000
SERVO_PACKET = struct.Struct("<HHI16H")

time_now = 0.0  # pylint: disable=invalid-name
last_velocity = None  # pylint: disable=invalid-name


def vector_to_AP(vec):  # pylint: disable=invalid-name
    """Convert a PyBullet vector to ArduPilot coordinates."""
    return Vector3(vec[0], -vec[1], -vec[2])


def to_tuple(vector):
    """Convert a Vector3 to a tuple."""
    return (vector.x, vector.y, vector.z)


def quaternion_to_AP(quaternion):  # pylint: disable=invalid-name
    """Convert a PyBullet quaternion to ArduPilot coordinates."""
    return Quaternion([quaternion[3], quaternion[0], -quaternion[1], -quaternion[2]])


def physics_step(vehicle, pwm_in):
    """Advance the simulation one step and return telemetry."""
    global time_now, last_velocity
    vehicle.update(pwm_in)
    p.stepSimulation()
    time_now += TIME_STEP

    pos, orn = p.getBasePositionAndOrientation(state.robot_id)
    lin_vel, ang_vel = p.getBaseVelocity(state.robot_id)

    q_ap = quaternion_to_AP(orn)
    roll, pitch, yaw = q_ap.euler
    velocity = vector_to_AP(lin_vel)
    position = vector_to_AP(pos)

    dcm = q_ap.dcm
    gyro = dcm.transposed() * vector_to_AP(ang_vel)

    if last_velocity is None:
        last_velocity = velocity

    accel = (velocity - last_velocity) * (1.0 / TIME_STEP)
    last_velocity = velocity
    accel.z -= GRAVITY_MSS
    accel = dcm.transposed() * accel

    return (
        time_now,
        to_tuple(gyro),
        to_tuple(accel),
        to_tuple(position),
        (roll, pitch, yaw),
        to_tuple(velocity),
    )


def send_sensor_datagram(sock, data, address):
    """Keep transient sensor delivery failures out of the physics exchange."""
    try:
        sock.sendto(data, address)
    except OSError as error:
        logging.debug("Dropping sensor packet to %s: %s", address, error)


def main():
    """Run the PyBullet simulation loop."""
    host = socket.gethostbyname(os.getenv("SENSOR_HOST") or "127.0.0.1")
    rerun_url = os.getenv("RERUN_URL")
    rr = None
    if rerun_url:
        import rerun as rr

        rr.init("sitl-plus")
        rr.connect_grpc(rerun_url)
        rr.log(
            "drone",
            rr.Boxes3D(
                centers=[[0, 0, 0]],
                half_sizes=[[1, 0.5, 0.2]],
                colors=[[255, 0, 0]],
                fill_mode="solid",
            ),
        )

    p.connect(p.DIRECT)
    p.setTimeStep(TIME_STEP)
    p.setGravity(0, 0, -GRAVITY_MSS)
    p.setRealTimeSimulation(0)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")

    state.dir_path = (
        Path(__file__).resolve().parent
        / "ardupilot/libraries/SITL/examples/JSON/pybullet/models"
    )
    vehicle = Iris()
    cameras = [
        Camera(
            attached_to_object=state.robot_id,
            port=port,
            direction=config["direction"],
            fov=config["fov"],
            near=config["near"],
            far=config["far"],
            height=config["height"],
            width=config["width"],
        )
        for port, config in sensor_ports.CAMERA_PORTS.items()
    ]
    range_finders = [
        Range_Finder(port=port, direction=config["direction"], dist=config["dist"])
        for port, config in sensor_ports.RANGE_FINDER_PORTS.items()
    ]

    objects = [
        Object("r2d2.urdf", position=[4, 6, 0], orientation=[0, 0, math.pi / 2]),
        Object(
            "sphere_small.urdf",
            position=[2, 2, 0],
            orientation=[math.pi / 2, 0, 0],
            scale=5,
        ),
        Object(
            "barrel",
            position=[2, 2, 3],
            orientation=[0, 0, 0],
            scale=1,
            radius=0.5,
            height=1,
        ),
        Object(
            "sphere", position=[1, 1, 3], orientation=[0, 0, 0], scale=1, radius=0.5
        ),
        Object(
            "hoop",
            position=[-3, 1, 3],
            orientation=[math.pi / 2, 0, 0],
            scale=1,
            radius=1,
        ),
    ]
    for obj in objects:
        obj.initialize()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", 9002))
    sensor_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sensor_socket.setblocking(False)
    workers = ThreadPoolExecutor(max_workers=max(1, len(cameras)))
    camera_jobs = {}
    last_sitl_frame = -1
    connected = False
    rate_warned = False
    frame_count = 0
    frame_time = time.monotonic()
    if ready_file := os.getenv("SITL_READY_FILE"):
        Path(ready_file).touch()
    logging.info("PyBullet ready on UDP 9002")

    while True:
        data, address = sock.recvfrom(100)
        if len(data) != SERVO_PACKET.size:
            print(f"Bad packet size: {len(data)}")
            continue

        decoded = SERVO_PACKET.unpack(data)
        magic = 18458
        if decoded[0] != magic:
            print(f"Incorrect magic: {decoded[0]}")
            continue

        frame_rate_hz = decoded[1]
        frame_number = decoded[2]
        pwm = decoded[3:]
        if frame_number < last_sitl_frame - MISSED_FRAMES_ALLOWED:
            print(f"frame_number: {frame_number} last_sitl_frame: {last_sitl_frame}")
            vehicle.reset()
            print("Controller reset")
        elif frame_number != last_sitl_frame + 1 and connected:
            print(f"Missed {frame_number - last_sitl_frame - 1} frames")

        last_sitl_frame = frame_number

        if not connected:
            connected = True
            print(f"Connected to {address}")

        frame_count += 1

        phys_time, gyro, accel, pos, euler, velo = physics_step(vehicle, pwm)

        json_data = {
            "timestamp": phys_time,
            "imu": {"gyro": gyro, "accel_body": accel},
            "position": pos,
            "attitude": euler,
            "velocity": velo,
        }
        sock.sendto(
            ("\n" + json.dumps(json_data, separators=(",", ":")) + "\n").encode("ascii"),
            address,
        )
        send_sensor_datagram(
            sensor_socket, struct.pack("ffffff", *pos, *euler), (host, TELEM_PORT)
        )

        if frame_count % CAMERA_STEPS == 0:
            for camera in cameras:
                job = camera_jobs.get(camera)
                if job is not None:
                    if not job.done():
                        continue  # Keep the pending frame intact while it is encoded.
                    job.result()
                camera.update()
                camera.capture_image()
                camera_jobs[camera] = workers.submit(camera.publish, host, rr)

        if frame_count % RANGE_STEPS == 0:
            for range_finder in range_finders:
                range_finder.update()
                send_sensor_datagram(
                    sensor_socket,
                    struct.pack("f", range_finder.range),
                    (host, range_finder.port),
                )
                if rr is not None:
                    rr.log(f"{range_finder.port}_range", rr.Scalars(range_finder.range))

        if rr is not None and frame_count % POSE_STEPS == 0:
            x, y, z, w = R.from_euler("xyz", euler).as_quat()
            rr.log(
                "drone",
                rr.Transform3D(
                    translation=[pos[0], -pos[1], -pos[2]],
                    rotation=rr.Quaternion(xyzw=[x, -y, -z, w]),
                ),
            )

        if frame_count % PRINT_FRAME_COUNT == 0:
            if frame_rate_hz != RATE_HZ and not rate_warned:
                logging.warning(
                    "SITL settled at %d Hz but physics is pinned to %d Hz; "
                    "set SIM_RATE_HZ to match",
                    frame_rate_hz,
                    RATE_HZ,
                )
                rate_warned = True
            now = time.monotonic()
            total_time = now - frame_time
            logging.info(
                "%.2f fps T=%.3f dt=%.3f",
                PRINT_FRAME_COUNT / total_time,
                phys_time,
                total_time,
            )
            logging.info(
                "imu: gyro=%.2f, %.2f, %.2f, accel=%.2f, %.2f, %.2f, "
                "pos=%.2f, %.2f, %.2f, euler=%.2f, %.2f, %.2f, "
                "velocity=%.2f, %.2f, %.2f",
                gyro[0],
                gyro[1],
                gyro[2],
                accel[0],
                accel[1],
                accel[2],
                pos[0],
                pos[1],
                pos[2],
                euler[0],
                euler[1],
                euler[2],
                velo[0],
                velo[1],
                velo[2],
            )
            frame_time = now


if __name__ == "__main__":
    main()
