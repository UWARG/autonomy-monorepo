"""
Single point of contact between the engine and MAVROS position setpoints.

Behaviors publish where they want the drone to go on ``position_controller/target``;
this node turns each target into a MAVROS guided-mode global setpoint. Keeping
this hop in its own node leaves room to adjust targets (e.g. greedy obstacle
avoidance) without touching the behaviors.
"""

from __future__ import annotations

import rclpy
import rclpy.node
from mavros_msgs.msg import GlobalPositionTarget

from airside_interfaces.msg import PositionTarget
from navigation.speed_limits import resolve_speed


class PositionController(rclpy.node.Node):
    """
    Forwards every ``PositionTarget`` (lat, lon, relative alt, horizontal speed)
    to ``mavros/setpoint_raw/global`` as a position-only setpoint. Requested
    speeds are clamped to the ``min_speed_m_s``/``max_speed_m_s`` parameters,
    with a warning when a request is clamped.
    """

    TARGET_TOPIC = "position_controller/target"
    SETPOINT_TOPIC = "mavros/setpoint_raw/global"

    # Default limits for the min_speed_m_s/max_speed_m_s parameters (m/s)
    DEFAULT_MIN_SPEED_M_S = 1.0
    DEFAULT_MAX_SPEED_M_S = 10.0
    CLAMP_WARNING_THROTTLE_S = 5.0

    # Position-only setpoint: ignores velocity, acceleration and yaw fields
    TYPE_MASK = (
        GlobalPositionTarget.IGNORE_VX
        | GlobalPositionTarget.IGNORE_VY
        | GlobalPositionTarget.IGNORE_VZ
        | GlobalPositionTarget.IGNORE_AFX
        | GlobalPositionTarget.IGNORE_AFY
        | GlobalPositionTarget.IGNORE_AFZ
        | GlobalPositionTarget.IGNORE_YAW
        | GlobalPositionTarget.IGNORE_YAW_RATE
    )

    def __init__(self) -> None:
        super().__init__("position_controller")

        self._min_speed_m_s = float(
            self.declare_parameter("min_speed_m_s", self.DEFAULT_MIN_SPEED_M_S).value
        )
        self._max_speed_m_s = float(
            self.declare_parameter("max_speed_m_s", self.DEFAULT_MAX_SPEED_M_S).value
        )

        if not 0.0 < self._min_speed_m_s <= self._max_speed_m_s:
            self.get_logger().error(
                f"Invalid speed limits min={self._min_speed_m_s} m/s "
                f"max={self._max_speed_m_s} m/s; using defaults "
                f"{self.DEFAULT_MIN_SPEED_M_S}-{self.DEFAULT_MAX_SPEED_M_S} m/s."
            )
            self._min_speed_m_s = self.DEFAULT_MIN_SPEED_M_S
            self._max_speed_m_s = self.DEFAULT_MAX_SPEED_M_S

        self._setpoint_pub = self.create_publisher(
            msg_type=GlobalPositionTarget,
            topic=self.SETPOINT_TOPIC,
            qos_profile=10,
        )
        self._target_sub = self.create_subscription(
            msg_type=PositionTarget,
            topic=self.TARGET_TOPIC,
            callback=self._target_callback,
            qos_profile=10,
        )

        self.get_logger().info(
            f"Position controller ready - forwarding '{self.TARGET_TOPIC}' "
            f"to '{self.SETPOINT_TOPIC}'."
        )

    def _target_callback(self, target: PositionTarget) -> None:
        speed_m_s, was_clamped = resolve_speed(
            target.speed, self._min_speed_m_s, self._max_speed_m_s
        )
        if was_clamped:
            self.get_logger().warning(
                f"Requested speed {target.speed:.2f} m/s outside "
                f"[{self._min_speed_m_s}, {self._max_speed_m_s}] m/s; "
                f"clamped to {speed_m_s:.2f} m/s.",
                throttle_duration_sec=self.CLAMP_WARNING_THROTTLE_S,
            )

        coordinate = target.coordinate
        setpoint = GlobalPositionTarget()
        setpoint.header.stamp = self.get_clock().now().to_msg()
        setpoint.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        setpoint.type_mask = self.TYPE_MASK
        setpoint.latitude = coordinate.lat
        setpoint.longitude = coordinate.lon
        setpoint.altitude = coordinate.alt
        self._setpoint_pub.publish(setpoint)

        speed_text = "default" if speed_m_s is None else f"{speed_m_s:.1f}m/s"
        self.get_logger().debug(
            f"Setpoint lat={coordinate.lat:.7f} lon={coordinate.lon:.7f} "
            f"alt={coordinate.alt:.1f}m speed={speed_text}"
        )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PositionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
