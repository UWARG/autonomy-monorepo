from time import monotonic

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from engine.preflight import PREARM_CHECK
from engine.preflight_node import PreflightNode
from mavros_msgs.msg import State, SysStatus
from rclpy.executors import SingleThreadedExecutor
from rosbridge_library.internal.message_conversion import extract_values
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import Empty, Float64

from airside_interfaces.srv import CapturePhoto


def test_ros_readiness_startup_failure_recovery_and_timeout():
    rclpy.init()
    monitor = PreflightNode()
    source = rclpy.create_node("preflight_test_source")
    executor = SingleThreadedExecutor()
    executor.add_node(monitor)
    executor.add_node(source)
    results = []

    def receive(msg):
        for check in extract_values(msg)["status"]:
            assert isinstance(check["level"], int)
        results.extend(
            status
            for status in msg.status
            if status.name == "preflight_node: readiness"
        )

    subscription = source.create_subscription(
        DiagnosticArray, "/diagnostics", receive, 10
    )
    service = source.create_service(
        CapturePhoto, "/camera/capture", lambda request, response: response
    )
    publishers = {
        "ground": source.create_publisher(Empty, "/groundstation/heartbeat", 10),
        "heartbeat": source.create_publisher(Empty, "/heartbeat", 10),
        "engine": source.create_publisher(Empty, "/engine/heartbeat", 10),
        "gps": source.create_publisher(NavSatFix, "/mavros/global_position/global", 10),
        "alt": source.create_publisher(Float64, "/mavros/global_position/rel_alt", 10),
        "state": source.create_publisher(State, "/mavros/state", 10),
        "sys": source.create_publisher(SysStatus, "/mavros/sys_status", 10),
        "image": source.create_publisher(Image, "/camera/preflight_image", 10),
    }
    connected = True
    armed = False
    healthy = True
    black = False
    frozen = False
    bright_pixel = 239
    send_ground = False
    send_engine = True
    last_image = -float("inf")

    def publish():
        nonlocal bright_pixel, last_image
        if send_ground:
            publishers["ground"].publish(Empty())
        publishers["heartbeat"].publish(Empty())
        if send_engine:
            publishers["engine"].publish(Empty())
        publishers["gps"].publish(NavSatFix())
        publishers["alt"].publish(Float64())
        publishers["state"].publish(State(connected=connected, armed=armed))
        publishers["sys"].publish(
            SysStatus(
                sensors_present=PREARM_CHECK,
                sensors_enabled=PREARM_CHECK,
                sensors_health=PREARM_CHECK if healthy else 0,
            )
        )
        now = monotonic()
        if now - last_image < 0.5:
            return
        last_image = now
        if not frozen:
            bright_pixel = 240 if bright_pixel == 239 else 239
        msg = Image(height=2, width=2, encoding="rgb8", step=6)
        msg.header.stamp = source.get_clock().now().to_msg()
        msg.data = bytes(12) if black else bytes([10] * 6 + [bright_pixel] * 6)
        publishers["image"].publish(msg)

    def wait_for(predicate, timeout=8.0):
        deadline = monotonic() + timeout
        previous_count = len(results)
        next_publish = 0.0
        while monotonic() < deadline:
            now = monotonic()
            if now >= next_publish:
                publish()
                next_publish = now + 0.1
            executor.spin_once(timeout_sec=max(0, next_publish - monotonic()))
            if len(results) > previous_count and predicate(results[-1]):
                return results[-1]
        pytest.fail(
            f"Readiness condition not met: {results[-1] if results else 'no diagnostics'}"
        )

    def values(status):
        return {value.key: value.value for value in status.values}

    def ready(status):
        return status.level == DiagnosticStatus.OK and values(status)["ready"] == "true"

    try:
        initial = wait_for(
            lambda status: not ready(status) and "groundstation" in status.message
        )
        assert not ready(initial)
        send_ground = True
        wait_for(ready)
        send_engine = False
        wait_for(
            lambda status: "topic /engine/heartbeat: Last message age" in status.message
        )
        send_engine = True
        wait_for(ready)
        frozen = True
        wait_for(lambda status: "Camera repeating identical frames" in status.message)
        frozen = False
        wait_for(ready)
        armed = True
        airborne = wait_for(lambda status: values(status).get("state") == "in_flight")
        assert airborne.level == DiagnosticStatus.WARN
        assert values(airborne)["ready"] == "false"
        armed = False
        wait_for(ready)
        healthy = False
        wait_for(
            lambda status: (
                not ready(status) and "pre-arm checks failing" in status.message
            )
        )
        healthy = True
        wait_for(ready)
        black = True
        wait_for(lambda status: not ready(status) and "too dark" in status.message)
        black = False
        wait_for(ready)
        connected = False
        wait_for(lambda status: not ready(status) and "disconnected" in status.message)
        connected = True
        wait_for(ready)
        send_ground = False
        wait_for(
            lambda status: (
                not ready(status)
                and "groundstation: Last message age" in status.message
            )
        )
    finally:
        source.destroy_subscription(subscription)
        source.destroy_service(service)
        executor.shutdown()
        monitor.destroy_node()
        source.destroy_node()
        rclpy.try_shutdown()
