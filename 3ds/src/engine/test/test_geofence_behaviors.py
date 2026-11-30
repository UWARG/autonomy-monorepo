import types
from pathlib import Path

import py_trees
import pytest
from airside_interfaces.msg import Coordinate as CoordinateMsg
from builtin_interfaces.msg import Time
from engine import blackboard_keys
from engine.behaviors.commands.wait_for_setpoint import WaitForSetpoint
from engine.behaviors.geofence import Geofence
from engine.behaviors.guided_mode_gate import PauseUnlessGuided
from engine.behaviors.safety_supervisor import (
    CheckSafetyStop,
    FenceTelemetry,
    WarnNearFence,
)
from engine.constants import GUIDED_MODE, POSITION_TARGET_TOPIC, SAFETY_STOP_TOPIC
from engine.fence import RECOVERY_MARGIN_M, Fence
from engine.safety_monitor_node import SafetyMonitor
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float64

from utils.src.waypoint_utils import parse_geofence_file

FENCE_PATH = Path(__file__).parents[1] / "config" / "geofence.yaml"
HOME = (43.4339, -80.5776)
NEAR_EDGE = (43.4339, -80.57195)
OUTSIDE_NOTCH = (43.4350, -80.5730)
INSIDE_NOTCH = (43.4350, -80.5765)
STATUS_TOPIC = "mavros/statustext/send"


def _blackboard():
    return py_trees.blackboard.Blackboard()


@pytest.fixture(autouse=True)
def reset_blackboard():
    _blackboard().clear()
    yield
    _blackboard().clear()


@pytest.fixture
def fence(reset_blackboard):
    fence = Fence(parse_geofence_file(FENCE_PATH))
    writer = py_trees.blackboard.Client(name="test_fence_writer")
    writer.register_key(
        key=blackboard_keys.GEOFENCE, access=py_trees.common.Access.WRITE
    )
    writer.set(blackboard_keys.GEOFENCE, fence)
    yield fence


class _Logger:
    def __init__(self):
        self.warnings = []

    def warning(self, message, *args, **kwargs):
        self.warnings.append(message)

    def info(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


class _Clock:
    def __init__(self):
        self.time_s = 100.0

    def now(self):
        return types.SimpleNamespace(
            nanoseconds=int(self.time_s * 1e9),
            to_msg=lambda: Time(sec=int(self.time_s), nanosec=0),
        )


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _Node:
    def __init__(self):
        self._clock = _Clock()
        self._logger = _Logger()
        self._publishers = {}

    def get_clock(self):
        return self._clock

    def get_logger(self):
        return self._logger

    def create_subscription(self, *args, **kwargs):
        return object()

    def create_publisher(self, msg_type=None, topic=None, qos_profile=None):
        return self._publishers.setdefault(topic, _Publisher())


def _texts(node, topic=STATUS_TOPIC):
    publisher = node._publishers.get(topic)
    return [] if publisher is None else [message.text for message in publisher.messages]


def _feed(behavior, node, lat, lon, alt=10.0, velocity=(0.0, 0.0, 0.0)):
    state = State()
    state.mode = GUIDED_MODE
    state.connected = True
    state.armed = True
    behavior._on_state(state)

    fix = NavSatFix()
    fix.latitude = lat
    fix.longitude = lon
    behavior._on_fix(fix)
    behavior._on_altitude(Float64(data=alt))

    twist = TwistStamped()
    twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z = velocity
    behavior._on_velocity(twist)


def _monitor(fence):
    monitor = object.__new__(SafetyMonitor)
    monitor._fence = fence
    monitor._stopped = False
    monitor._clear_since_s = None
    monitor._recovery_target = None
    monitor._clock = _Clock()
    monitor._logger = _Logger()
    monitor._publishers = {}
    monitor.get_clock = lambda: monitor._clock
    monitor.get_logger = lambda: monitor._logger
    monitor.create_subscription = lambda *args, **kwargs: object()
    monitor.create_publisher = (
        lambda msg_type=None, topic=None, qos_profile=None: monitor._publishers.setdefault(
            topic, _Publisher()
        )
    )
    monitor._stop_pub = monitor.create_publisher(Bool, SAFETY_STOP_TOPIC, 10)
    monitor._target_pub = monitor.create_publisher(
        CoordinateMsg, POSITION_TARGET_TOPIC, 10
    )

    telemetry = FenceTelemetry()
    telemetry.setup(monitor, fence)
    monitor._telemetry = telemetry
    return monitor


def _stops(monitor):
    return [message.data for message in monitor._publishers[SAFETY_STOP_TOPIC].messages]


def test_warn_near_fence_sends_immediately_on_band_entry(fence):
    node = _Node()
    warn = WarnNearFence()
    warn.setup(node=node)

    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    assert warn.update() == py_trees.common.Status.FAILURE
    texts = _texts(node)
    assert len(texts) == 1
    assert "from fence" in texts[0]
    assert "to breach" in texts[0]

    warn.update()
    assert len(_texts(node)) == 1

    _feed(warn, node, *HOME)
    warn.update()
    assert len(_texts(node)) == 1

    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    warn.update()
    assert len(_texts(node)) == 2


def test_warning_repeats_to_ground_while_still_near(fence):
    node = _Node()
    warn = WarnNearFence()
    warn.setup(node=node)

    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    warn.update()
    assert len(_texts(node)) == 1

    node._clock.time_s = 104.0
    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    warn.update()
    assert len(_texts(node)) == 1

    node._clock.time_s = 105.0
    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    warn.update()
    assert len(_texts(node)) == 2
    assert _texts(node)[-1] == _texts(node)[0]

    node._clock.time_s = 106.0
    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    warn.update()
    assert len(_texts(node)) == 2


def test_warning_reports_not_closing_when_stationary(fence):
    node = _Node()
    warn = WarnNearFence()
    warn.setup(node=node)

    _feed(warn, node, *NEAR_EDGE)
    assert warn.update() == py_trees.common.Status.FAILURE
    assert "not closing" in _texts(node)[0]


def test_warning_log_follows_changes_without_repeats(fence):
    node = _Node()
    warn = WarnNearFence()
    warn.setup(node=node)

    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    warn.update()
    assert len(node._logger.warnings) == 1

    warn.update()
    assert len(node._logger.warnings) == 1

    _feed(warn, node, *NEAR_EDGE, velocity=(5.0, 0.0, 0.0))
    warn.update()
    assert len(node._logger.warnings) == 2

    _feed(warn, node, *HOME)
    warn.update()
    _feed(warn, node, *NEAR_EDGE, velocity=(10.0, 0.0, 0.0))
    warn.update()
    assert len(node._logger.warnings) == 3


def test_warning_never_succeeds_when_breached(fence):
    node = _Node()
    warn = WarnNearFence()
    warn.setup(node=node)

    _feed(warn, node, *OUTSIDE_NOTCH)
    assert warn.update() == py_trees.common.Status.FAILURE
    assert len(_texts(node)) == 1


def test_safety_monitor_latches_breach_recovers_and_releases(fence):
    monitor = _monitor(fence)

    _feed(monitor._telemetry, monitor, *HOME)
    monitor._on_tick()
    assert _stops(monitor)[-1] is False
    assert monitor._publishers[POSITION_TARGET_TOPIC].messages == []

    # A warning-band position must not trigger the critical stop.
    _feed(monitor._telemetry, monitor, *NEAR_EDGE)
    monitor._on_tick()
    assert _stops(monitor)[-1] is False

    monitor._clock.time_s = 101.0
    _feed(monitor._telemetry, monitor, *OUTSIDE_NOTCH)
    monitor._on_tick()
    assert _stops(monitor)[-1] is True
    assert "ENG: fence breach - recovering" in _texts(monitor)

    target = monitor._publishers[POSITION_TARGET_TOPIC].messages[-1]
    assert fence.contains(target)
    assert fence.clearance_m(target) >= RECOVERY_MARGIN_M - 0.5

    # A blind spot must not hand control back to the mission.
    target_count = len(monitor._publishers[POSITION_TARGET_TOPIC].messages)
    monitor._clock.time_s = 104.0
    monitor._on_tick()
    assert _stops(monitor)[-1] is True
    assert len(monitor._publishers[POSITION_TARGET_TOPIC].messages) == target_count + 1

    _feed(monitor._telemetry, monitor, target.lat, target.lon, target.alt)
    monitor._on_tick()
    assert _stops(monitor)[-1] is True
    monitor._clock.time_s = 105.0
    _feed(monitor._telemetry, monitor, target.lat, target.lon, target.alt)
    monitor._on_tick()
    assert _stops(monitor)[-1] is True

    monitor._clock.time_s = 108.0
    _feed(monitor._telemetry, monitor, target.lat, target.lon, target.alt)
    monitor._on_tick()
    assert _stops(monitor)[-1] is False
    assert "ENG: back inside fence - resuming" in _texts(monitor)


def test_safety_monitor_stops_when_the_fence_is_unavailable():
    monitor = _monitor(None)
    monitor._on_tick()
    assert _stops(monitor)[-1] is True


def test_safety_guard_consumes_the_monitor_verdict():
    guard = CheckSafetyStop()
    guard.setup(node=_Node())

    assert guard.update() == py_trees.common.Status.FAILURE
    guard._on_stop(Bool(data=True))
    assert guard.update() == py_trees.common.Status.RUNNING
    guard._on_stop(Bool(data=False))
    assert guard.update() == py_trees.common.Status.FAILURE


def test_setpoint_outside_fence_is_rejected(fence):
    node = _Node()
    wait = WaitForSetpoint()
    wait.setup(node=node)

    wait._setpoint_callback(
        CoordinateMsg(lat=OUTSIDE_NOTCH[0], lon=OUTSIDE_NOTCH[1], alt=10.0)
    )
    assert len(wait._pending) == 0
    assert "ENG: setpoint outside fence" in _texts(node)

    wait._setpoint_callback(
        CoordinateMsg(lat=INSIDE_NOTCH[0], lon=INSIDE_NOTCH[1], alt=10.0)
    )
    assert len(wait._pending) == 1

    wait._setpoint_callback(CoordinateMsg(lat=HOME[0], lon=HOME[1], alt=10.0))
    assert len(wait._pending) == 2


def test_safety_preemption_preserves_mission_progress():
    class _RunningMission(py_trees.behaviour.Behaviour):
        def __init__(self):
            super().__init__("mission")
            self.ticks = 0

        def update(self):
            self.ticks += 1
            return py_trees.common.Status.RUNNING

    def tick(tree):
        for _ in tree.tick():
            pass

    node = _Node()
    mission = _RunningMission()
    gate = PauseUnlessGuided(child=mission)
    gate.setup(node=node)
    state = State()
    state.mode = GUIDED_MODE
    state.connected = True
    state.armed = True
    gate._state_callback(state)

    guard = CheckSafetyStop()
    guard.setup(node=node)
    tree = py_trees.composites.Selector(
        name="SafetySupervisor", memory=False, children=[guard, gate]
    )

    tick(tree)
    assert mission.ticks == 1

    guard._on_stop(Bool(data=True))
    tick(tree)
    assert gate.status == py_trees.common.Status.INVALID
    assert mission.status == py_trees.common.Status.RUNNING
    assert mission.ticks == 1

    guard._on_stop(Bool(data=False))
    tick(tree)
    assert mission.ticks == 2
    assert gate.status == py_trees.common.Status.RUNNING


def test_geofence_upload_does_not_block_mission(fence):
    class _Client:
        def __init__(self):
            self.calls = 0

        def service_is_ready(self):
            return True

        def call_async(self, request):
            self.calls += 1
            return types.SimpleNamespace(
                done=lambda: True,
                result=lambda: types.SimpleNamespace(success=False),
            )

    client = _Client()
    node = _Node()
    node.create_client = lambda *args, **kwargs: client
    geofence = Geofence()
    geofence.setup(node=node)
    geofence.initialise()

    for _ in range(3):
        for _ in geofence.tick():
            pass
        assert geofence.status == py_trees.common.Status.RUNNING

    assert client.calls == 1
