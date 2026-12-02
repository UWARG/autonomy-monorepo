"""
Independent critical safety monitor for 3DS.

Runs outside the behavior tree so a fence breach is detected and handled at a
steady rate instead of waiting for the 2 Hz mission tick. It publishes one
latched stop verdict for the tree's guard behavior and drives the drone back
inside the fence while that verdict is active.
"""

from __future__ import annotations

import rclpy
import rclpy.node
from airside_interfaces.msg import Coordinate as CoordinateMsg
from std_msgs.msg import Bool

from engine.behaviors.safety_supervisor import FenceTelemetry
from engine.constants import (
    POSITION_TARGET_TOPIC,
    SAFETY_MONITOR_PERIOD_S,
    SAFETY_STOP_TOPIC,
)
from engine.fence import SAFE_HOLD_S, Fence
from engine.ground_log import send_to_ground
from utils.src.types import Coordinate
from utils.src.waypoint_utils import parse_geofence_file


class SafetyMonitor(rclpy.node.Node):
    """Watches the fence and owns critical stop authority."""

    def __init__(self) -> None:
        super().__init__("safety_monitor")

        self.declare_parameter("geofence_file", "")
        path = self.get_parameter("geofence_file").get_parameter_value().string_value
        try:
            self._fence: Fence | None = Fence(parse_geofence_file(path))
        except (OSError, ValueError) as error:
            self.get_logger().error(
                f"geofence unavailable at '{path}' ({error}) - stopping the mission"
            )
            self._fence = None

        self._telemetry = FenceTelemetry()
        self._telemetry.setup(self, self._fence)

        self._stop_pub = self.create_publisher(Bool, SAFETY_STOP_TOPIC, 10)
        self._target_pub = self.create_publisher(
            CoordinateMsg, POSITION_TARGET_TOPIC, 10
        )

        self._stopped = False
        self._clear_since_s: float | None = None
        self._recovery_target: Coordinate | None = None

        self._timer = self.create_timer(SAFETY_MONITOR_PERIOD_S, self._on_tick)
        self.get_logger().info(
            f"Safety monitor ready - publishing '{SAFETY_STOP_TOPIC}' at "
            f"{1.0 / SAFETY_MONITOR_PERIOD_S:.0f} Hz."
        )

    def _publish_stop(self, stopped: bool) -> None:
        self._stop_pub.publish(Bool(data=stopped))

    def _publish_recovery_target(self) -> None:
        if self._recovery_target is None:
            return
        self._target_pub.publish(
            CoordinateMsg(
                lat=self._recovery_target.lat,
                lon=self._recovery_target.lon,
                alt=self._recovery_target.alt,
            )
        )

    def _on_tick(self) -> None:
        if self._fence is None:
            self._stopped = True
            self._publish_stop(True)
            return

        now_s = self._telemetry._now_s()
        reading = self._telemetry._position_and_velocity(now_s)
        if not self._telemetry._commanding() or reading is None:
            # Hold the verdict through telemetry blind spots or pilot takeover.
            self._publish_stop(self._stopped)
            if self._stopped:
                self._publish_recovery_target()
            return

        position, velocity = reading
        if not self._stopped:
            if not self._fence.breached(position):
                self._publish_stop(False)
                return
            self._stopped = True
            self._clear_since_s = None
            self.get_logger().warning("fence breached, taking over the mission")
            send_to_ground(self, "ENG: fence breach - recovering")

        if not self._fence.near(position, velocity):
            if self._clear_since_s is None:
                self._clear_since_s = now_s
            elif now_s - self._clear_since_s >= SAFE_HOLD_S:
                self._stopped = False
                self._clear_since_s = None
                self._recovery_target = None
                self.get_logger().info("back inside the fence, resuming the mission")
                send_to_ground(self, "ENG: back inside fence - resuming")
                self._publish_stop(False)
                return
        else:
            self._clear_since_s = None

        self._recovery_target = self._fence.recovery_coordinate(position)
        self._publish_recovery_target()
        self._publish_stop(True)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
