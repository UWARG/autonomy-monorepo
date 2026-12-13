"""
Single point of contact between the engine and MAVROS position setpoints.

Behaviors publish where they want the drone to go on ``position_controller/target``;
this node turns each target into a MAVROS guided-mode global setpoint. Keeping
this hop in its own node leaves room to adjust targets (e.g. greedy obstacle
avoidance) without touching the behaviors.
"""

from __future__ import annotations

import math
from time import monotonic

import rclpy
import rclpy.node
from rclpy.qos import qos_profile_sensor_data
from airside_interfaces.msg import Coordinate
from mavros_msgs.msg import GlobalPositionTarget, State
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64

from navigation.path_stepper import PathStepper
from utils.src.coordinates import coordinate_to_enu
from utils.src.types import Coordinate as UtilsCoordinate


class PositionController(rclpy.node.Node):
    """
    Steps along each ``Coordinate`` target leg using a moving lookahead point
    and publishes position-only setpoints to ``mavros/setpoint_raw/global``.

    Setting ``lookahead_distance_m`` to ``0`` disables stepping and forwards
    targets directly. Stepping holds whenever the vehicle is not in ``GUIDED``
    mode or lacks a valid GPS fix and relative altitude.
    """

    TARGET_TOPIC = "position_controller/target"
    SETPOINT_TOPIC = "mavros/setpoint_raw/global"
    GLOBAL_POSITION_TOPIC = "mavros/global_position/global"
    REL_ALT_TOPIC = "mavros/global_position/rel_alt"
    STATE_TOPIC = "mavros/state"
    GUIDED_MODE = "GUIDED"
    DEFAULT_LOOKAHEAD_DISTANCE_M = 5.0
    DEFAULT_STEP_RATE_HZ = 10.0
    # Allow several heartbeat intervals before discarding cached telemetry.
    TELEMETRY_TIMEOUT_S = 3.0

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

        self.declare_parameter(
            "lookahead_distance_m", self.DEFAULT_LOOKAHEAD_DISTANCE_M
        )

        self.declare_parameter(
            "step_rate_hz", self.DEFAULT_STEP_RATE_HZ
        )

        self._lookahead_m = float(self.get_parameter("lookahead_distance_m").value)

        self._step_rate_hz = float(self.get_parameter("step_rate_hz").value)
        if self._step_rate_hz <= 0.0:
            raise ValueError("step_rate_hz must be positive")

        self._fix_time = self._alt_time = self._state_time = -math.inf
        self._latest_fix: NavSatFix | None = None
        self._latest_rel_alt_m: float | None = None
        self._latest_state: State | None = None
        self._active_target: UtilsCoordinate | None = None
        self._stepper: PathStepper | None = None
        self._step_timer = self.create_timer(
            timer_period_sec=1.0 / self._step_rate_hz,
            callback=self._step_timer_callback,
        )

        self._fix_sub = self.create_subscription(
            msg_type=NavSatFix,
            topic=self.GLOBAL_POSITION_TOPIC,
            callback=self._fix_callback,
            qos_profile=qos_profile_sensor_data,
        )
        self._rel_alt_sub = self.create_subscription(
            msg_type=Float64,
            topic=self.REL_ALT_TOPIC,
            callback=self._rel_alt_callback,
            qos_profile=qos_profile_sensor_data,
        )
        self._state_sub = self.create_subscription(
            msg_type=State,
            topic=self.STATE_TOPIC,
            callback=self._state_callback,
            qos_profile=10,
        )
        self._setpoint_pub = self.create_publisher(
            msg_type=GlobalPositionTarget,
            topic=self.SETPOINT_TOPIC,
            qos_profile=10,
        )
        self._target_sub = self.create_subscription(
            msg_type=Coordinate,
            topic=self.TARGET_TOPIC,
            callback=self._target_callback,
            qos_profile=10,
        )

        self.get_logger().info(
            f"Position controller ready - target='{self.TARGET_TOPIC}', "
            f"setpoint='{self.SETPOINT_TOPIC}', "
            f"lookahead={self._lookahead_m:.1f}m, rate={self._step_rate_hz:.1f}Hz."
        )

    def _fix_callback(self, msg: NavSatFix) -> None:
        self._latest_fix = msg
        self._fix_time = monotonic()

    def _rel_alt_callback(self, msg: Float64) -> None:
        self._latest_rel_alt_m = msg.data
        self._alt_time = monotonic()

    def _state_callback(self, msg: State) -> None:
        self._latest_state = msg
        self._state_time = monotonic()

    def _current_position(self) -> UtilsCoordinate | None:
        if self._latest_fix is None or self._latest_rel_alt_m is None:
            return None
        if self._latest_fix.status.status < NavSatStatus.STATUS_FIX:
            return None
        if monotonic() - min(self._fix_time, self._alt_time) >= self.TELEMETRY_TIMEOUT_S:
            return None
        lat = self._latest_fix.latitude
        lon = self._latest_fix.longitude
        alt = self._latest_rel_alt_m
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
            return None
        return UtilsCoordinate(lat=lat, lon=lon, alt=alt)

    def _is_guided(self) -> bool:
        return (
            self._latest_state is not None
            and monotonic() - self._state_time < self.TELEMETRY_TIMEOUT_S
            and self._latest_state.mode == self.GUIDED_MODE
        )

    def _publish_setpoint(self, target: UtilsCoordinate) -> None:
        setpoint = GlobalPositionTarget()
        setpoint.header.stamp = self.get_clock().now().to_msg()
        setpoint.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        setpoint.type_mask = self.TYPE_MASK
        setpoint.latitude = target.lat
        setpoint.longitude = target.lon
        setpoint.altitude = target.alt
        self._setpoint_pub.publish(setpoint)

        self.get_logger().debug(
            f"Setpoint lat={target.lat:.7f} lon={target.lon:.7f} alt={target.alt:.1f}m"
        )

    def _build_stepper(
        self, start: UtilsCoordinate, target: UtilsCoordinate
    ) -> PathStepper | None:
        # GNC requires distinct viewpoints at least one micrometre apart.
        east, north = coordinate_to_enu(start, target)
        if math.hypot(east, north, target.alt - start.alt) < 1e-6:
            return None
        # The engine publishes one destination per leg, without future waypoints.
        return PathStepper([start, target])

    def _target_callback(self, target: Coordinate) -> None:
        target_coord = UtilsCoordinate(lat=target.lat, lon=target.lon, alt=target.alt)
        if self._lookahead_m <= 0.0:
            self._publish_setpoint(target_coord)
            return
        if target_coord == self._active_target:
            return
        self._active_target = target_coord
        self._stepper = None
        # Anchor on the first valid GUIDED tick, even if the target arrived while paused.

    def _step_timer_callback(self) -> None:
        if self._lookahead_m <= 0.0 or self._active_target is None:
            return
        if not self._is_guided():
            return

        current_pos = self._current_position()
        if current_pos is None:
            return

        if self._stepper is None:
            self._stepper = self._build_stepper(current_pos, self._active_target)
            if self._stepper is None:
                self._publish_setpoint(self._active_target)
                return

        next_setpoint = self._stepper.step(current_pos, self._lookahead_m)
        self._publish_setpoint(next_setpoint)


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
