"""
Fence safety behaviors.

Critical breach detection lives in the standalone safety monitor; the tree only
consumes its stop verdict. ``WarnNearFence`` logs proximity warnings without
touching the mission. Neither behavior changes flight mode.
"""

from __future__ import annotations

import math

import py_trees
import rclpy.node
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float64

from engine import blackboard_keys
from engine.constants import (
    GUIDED_MODE,
    MAVROS_GLOBAL_POSITION_TOPIC,
    MAVROS_REL_ALT_TOPIC,
    MAVROS_STATE_TOPIC,
    MAVROS_VELOCITY_TOPIC,
    SAFETY_STOP_TOPIC,
)
from engine.fence import Fence
from engine.ground_log import send_to_ground
from utils.src.types import Coordinate

# Position or altitude older than this is treated as unknown; velocity older
# than this is treated as zero.
_TELEMETRY_STALE_S = 2.0
# Repeat the fence warning to the GCS this often while the band is active.
_GROUND_WARNING_INTERVAL_S = 5.0


class FenceTelemetry:
    """Mixin that tracks the drone's position, velocity and flight state."""

    def setup(self, node: rclpy.node.Node, fence: Fence | None = None) -> None:
        self._node = node
        self._fence_override = fence

        if fence is None and hasattr(self, "attach_blackboard_client"):
            # Tree behaviors read the fence loaded by LoadGeofence; the
            # standalone monitor passes its own fence instead.
            self._fence_bb = self.attach_blackboard_client(
                name=f"{self.name}/fence"
            )
            self._fence_bb.register_key(
                key=blackboard_keys.GEOFENCE, access=py_trees.common.Access.READ
            )

        self._state: State | None = None
        self._fix: NavSatFix | None = None
        self._fix_at_s = 0.0
        self._altitude_m: float | None = None
        self._altitude_at_s = 0.0
        self._velocity: TwistStamped | None = None
        self._velocity_at_s = 0.0

        self._subscriptions = [
            self._node.create_subscription(
                State, MAVROS_STATE_TOPIC, self._on_state, 10
            ),
            self._node.create_subscription(
                NavSatFix,
                MAVROS_GLOBAL_POSITION_TOPIC,
                self._on_fix,
                qos_profile_sensor_data,
            ),
            self._node.create_subscription(
                Float64,
                MAVROS_REL_ALT_TOPIC,
                self._on_altitude,
                qos_profile_sensor_data,
            ),
            self._node.create_subscription(
                TwistStamped,
                MAVROS_VELOCITY_TOPIC,
                self._on_velocity,
                qos_profile_sensor_data,
            ),
        ]

    def _fence(self) -> Fence | None:
        if self._fence_override is not None:
            return self._fence_override
        try:
            return self._fence_bb.get(blackboard_keys.GEOFENCE)
        except (AttributeError, KeyError):
            return None

    def _now_s(self) -> float:
        return self._node.get_clock().now().nanoseconds / 1e9

    def _on_state(self, msg: State) -> None:
        self._state = msg

    def _on_fix(self, msg: NavSatFix) -> None:
        self._fix = msg
        self._fix_at_s = self._now_s()

    def _on_altitude(self, msg: Float64) -> None:
        self._altitude_m = msg.data
        self._altitude_at_s = self._now_s()

    def _on_velocity(self, msg: TwistStamped) -> None:
        self._velocity = msg
        self._velocity_at_s = self._now_s()

    def _commanding(self) -> bool:
        """True when the pilot has handed over control and the drone is flying."""
        state = self._state
        return (
            state is not None
            and state.connected
            and state.armed
            and state.mode == GUIDED_MODE
        )

    def _position_and_velocity(
        self, now_s: float
    ) -> tuple[Coordinate, tuple[float, float, float]] | None:
        """Latest position and velocity, or None until position is fresh."""
        if self._fix is None or self._altitude_m is None:
            return None
        if (
            now_s - self._fix_at_s > _TELEMETRY_STALE_S
            or now_s - self._altitude_at_s > _TELEMETRY_STALE_S
        ):
            return None

        velocity = (0.0, 0.0, 0.0)
        if (
            self._velocity is not None
            and now_s - self._velocity_at_s <= _TELEMETRY_STALE_S
        ):
            linear = self._velocity.twist.linear
            velocity = (linear.x, linear.y, linear.z)

        position = Coordinate(
            lat=self._fix.latitude,
            lon=self._fix.longitude,
            alt=self._altitude_m,
        )
        return position, velocity


class CheckSafetyStop(py_trees.behaviour.Behaviour):
    """
    Stops the mission while the independent safety monitor reports a breach.

    Returns RUNNING when the monitor is active, so a higher-priority selector
    branch prevents the rest of the tree from being ticked. Warnings never
    reach this verdict: only the monitor's latched breach flag does.
    """

    def __init__(self, name: str = "CheckSafetyStop") -> None:
        super().__init__(name=name)

    def setup(self, **kwargs: rclpy.node.Node) -> None:
        self._node = kwargs["node"]
        self._stop = False
        self._subscription = self._node.create_subscription(
            Bool, SAFETY_STOP_TOPIC, self._on_stop, 10
        )

    def _on_stop(self, msg: Bool) -> None:
        self._stop = msg.data

    def update(self) -> py_trees.common.Status:
        if self._stop:
            self.feedback_message = "critical safety stop"
            return py_trees.common.Status.RUNNING
        self.feedback_message = ""
        return py_trees.common.Status.FAILURE


class WarnNearFence(FenceTelemetry, py_trees.behaviour.Behaviour):
    """
    Warns the pilot and ground while the drone is near the fence.

    Always returns FAILURE so the safety selector carries on to the mission:
    warnings never stop the mission, only breaches do. Local logs follow each
    change, while the STATUSTEXT repeats on a bounded interval while near.
    """

    def __init__(self, name: str = "WarnNearFence") -> None:
        super().__init__(name=name)

    def setup(self, **kwargs: rclpy.node.Node) -> None:
        super().setup(node=kwargs["node"])
        self._last_detail: str | None = None
        self._last_ground_warning_s: float | None = None

    def update(self) -> py_trees.common.Status:
        fence = self._fence()
        now_s = self._now_s()
        reading = self._position_and_velocity(now_s)
        if fence is None or not self._commanding() or reading is None:
            self._last_detail = None
            self._last_ground_warning_s = None
            return py_trees.common.Status.FAILURE

        position, velocity = reading
        if fence.near(position, velocity):
            clearance_m = fence.clearance_m(position)
            time_to_breach_s = fence.time_to_breach_s(position, velocity)
            eta = (
                "not closing"
                if math.isinf(time_to_breach_s)
                else f"{time_to_breach_s:.0f}s to breach"
            )
            detail = f"{clearance_m:.0f}m from fence, {eta}"
            if detail != self._last_detail:
                self._node.get_logger().warning(f"{self.name}: {detail}")
                self._last_detail = detail
            if (
                self._last_ground_warning_s is None
                or now_s - self._last_ground_warning_s
                >= _GROUND_WARNING_INTERVAL_S
            ):
                send_to_ground(self._node, f"ENG: {detail}")
                self._last_ground_warning_s = now_s
        else:
            self._last_detail = None
            self._last_ground_warning_s = None
        return py_trees.common.Status.FAILURE
