"""Drive the ROS callbacks directly with a controlled telemetry clock."""

from unittest.mock import Mock

import pytest
import rclpy
from airside_interfaces.msg import Coordinate
from mavros_msgs.msg import State
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64

from navigation import position_controller_node as controller

TARGET = Coordinate(lat=43.0, lon=-80.0, alt=30.0)


@pytest.fixture
def node(monkeypatch, request):
    monkeypatch.setattr(controller, "monotonic", Mock(return_value=0.0))
    args = ["--ros-args", "-p", f"lookahead_distance_m:={getattr(request, 'param', 5.0)}"]
    rclpy.init(args=args)
    try:
        instance = controller.PositionController()
        try:
            instance._setpoint_pub = Mock()
            yield instance
        finally:
            instance.destroy_node()
    finally:
        rclpy.shutdown()


def telemetry(node, mode="GUIDED", status=NavSatStatus.STATUS_FIX):
    node._state_callback(State(mode=mode))
    node._fix_callback(NavSatFix(
        latitude=43.0, longitude=-80.0, status=NavSatStatus(status=status)
    ))
    node._rel_alt_callback(Float64(data=10.0))


def test_pause_resume_and_replace_leg(node):
    node._target_callback(TARGET)
    publish = node._setpoint_pub.publish
    node._step_timer_callback()
    telemetry(node, mode="LOITER")
    node._step_timer_callback()
    telemetry(node, status=NavSatStatus.STATUS_NO_FIX)
    node._step_timer_callback()
    publish.assert_not_called()

    telemetry(node)
    node._step_timer_callback()
    assert publish.call_args.args[0].altitude == pytest.approx(15.0)
    leg = node._stepper
    node._target_callback(TARGET)
    assert node._stepper is leg
    node._state_callback(State(mode="LAND"))
    node._step_timer_callback()
    publish.assert_called_once()
    node._state_callback(State(mode="GUIDED"))
    node._rel_alt_callback(Float64(data=28.0))
    node._step_timer_callback()
    assert publish.call_args.args[0].altitude == TARGET.alt
    node._target_callback(Coordinate(lat=43.0, lon=-80.0, alt=12.0))
    node._step_timer_callback()
    assert publish.call_args.args[0].altitude == pytest.approx(23.0)


@pytest.mark.parametrize("missing", ["fix", "alt", "state"])
def test_stale_input_blocks_until_refreshed(node, missing):
    telemetry(node)
    node._target_callback(TARGET)
    node._step_timer_callback()
    controller.monotonic.return_value = node.TELEMETRY_TIMEOUT_S + 1.0
    if missing != "fix":
        node._fix_callback(node._latest_fix)
    if missing != "alt":
        node._rel_alt_callback(Float64(data=10.0))
    if missing != "state":
        node._state_callback(State(mode="GUIDED"))
    node._step_timer_callback()
    node._setpoint_pub.publish.assert_called_once()
    telemetry(node)
    node._step_timer_callback()
    assert node._setpoint_pub.publish.call_count == 2


@pytest.mark.parametrize("node", [0.0], indirect=True)
def test_disabled_forwards_immediately(node):
    node._target_callback(TARGET)
    node._step_timer_callback()
    node._setpoint_pub.publish.assert_called_once()
    msg = node._setpoint_pub.publish.call_args.args[0]
    assert (msg.latitude, msg.longitude, msg.altitude) == (TARGET.lat, TARGET.lon, TARGET.alt)


def test_already_at_destination(node):
    telemetry(node)
    node._rel_alt_callback(Float64(data=TARGET.alt))
    node._target_callback(TARGET)
    node._step_timer_callback()
    msg = node._setpoint_pub.publish.call_args.args[0]
    assert (msg.latitude, msg.longitude, msg.altitude) == (TARGET.lat, TARGET.lon, TARGET.alt)
