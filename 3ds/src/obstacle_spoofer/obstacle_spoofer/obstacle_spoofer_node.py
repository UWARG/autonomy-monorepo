"""
Fake obstacles for testing obstacle avoidance in SITL before real perception
exists.

Loads the scenario file given by the ``scenario_file`` parameter (format in
:mod:`obstacle_spoofer.scenario`) and publishes every obstacle's current state
on ``obstacles`` at ``rate_hz``. Only ``compose.sitl.yaml`` starts this node;
``3ds.launch.py`` never does.
"""

from __future__ import annotations

import rclpy
import rclpy.node
from airside_interfaces.msg import Obstacle, ObstacleArray

from obstacle_spoofer.scenario import load_scenario


class ObstacleSpoofer(rclpy.node.Node):
    """
    Publishes an ``ObstacleArray`` with every scenario obstacle's current
    position and velocity on ``obstacles``.
    """

    OBSTACLES_TOPIC = "obstacles"

    def __init__(self) -> None:
        super().__init__("obstacle_spoofer")

        scenario_file = self.declare_parameter("scenario_file", "").value
        rate_hz = self.declare_parameter("rate_hz", 1.0).value
        if not scenario_file:
            raise ValueError("parameter 'scenario_file' is required")
        if rate_hz <= 0.0:
            raise ValueError(f"parameter 'rate_hz' must be positive, got {rate_hz}")

        self._obstacles = load_scenario(scenario_file)
        self._start = self.get_clock().now()

        self._obstacles_pub = self.create_publisher(
            msg_type=ObstacleArray,
            topic=self.OBSTACLES_TOPIC,
            qos_profile=10,
        )
        self.create_timer(1.0 / rate_hz, self._publish_obstacles)

        self.get_logger().info(
            f"Obstacle spoofer ready - publishing {len(self._obstacles)} obstacle(s) "
            f"from '{scenario_file}' on '{self.OBSTACLES_TOPIC}' at {rate_hz} Hz."
        )

    def _publish_obstacles(self) -> None:
        now = self.get_clock().now()
        elapsed_s = (now - self._start).nanoseconds / 1e9

        message = ObstacleArray()
        message.header.stamp = now.to_msg()
        message.healthy = True
        for obstacle in self._obstacles:
            state = obstacle.state_at(elapsed_s)
            message.obstacles.append(
                Obstacle(
                    lat=state.lat,
                    lon=state.lon,
                    radius_m=state.radius_m,
                    east_mps=state.east_mps,
                    north_mps=state.north_mps,
                )
            )
        self._obstacles_pub.publish(message)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ObstacleSpoofer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
