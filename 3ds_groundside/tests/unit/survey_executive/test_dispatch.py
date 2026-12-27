"""
Unit tests for route-preserving dispatch of planned Missions.
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import math
import random
from collections import Counter
from dataclasses import replace

import pytest
from utils.src.coordinates import enu_to_coordinate
from utils.src.types import Coordinate

import groundside_manager
from src.drone_task_scheduler.mission import Mission
from src.groundside_manager.groundside_manager import DroneState, MissionState
from src.survey_executive.dispatch import (
    BenchReason,
    DroneManagerLike,
    RouteDispatcher,
)
from tests.fakes import FakeClock
from tests.unit.survey_executive.factories import LAT0, LON0
from tests.unit.survey_executive.fakes import FakeFleet

TIMEOUT_S = 3.0
DROPOUT_S = 10.0


def route(drone_id: str, count: int, round_index: int = 0) -> list[Mission]:
    return [
        Mission(
            task_id=f"s-r{round_index}-{drone_id}-{index:03d}",
            target=Coordinate(LAT0 + index * 1e-5, LON0, 30.0),
            yaw=0.5,
        )
        for index in range(count)
    ]


def make_dispatcher(fleet: FakeFleet) -> RouteDispatcher:
    return RouteDispatcher(
        fleet, fleet.clock, ack_timeout_s=TIMEOUT_S, dropout_after_s=DROPOUT_S
    )


def test_fake_fleet_matches_the_protocol() -> None:
    manager: DroneManagerLike = FakeFleet("a")
    assert manager.get_all_drones()["a"].drone_id == "a"


def test_each_drone_flies_its_route_in_planned_order() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    routes = {"a": route("a", 3), "b": route("b", 2)}
    dispatcher.load(routes)

    for _ in range(10):
        dispatcher.tick()
        for drone_id in ("a", "b"):
            mission = dispatcher.in_flight(drone_id)
            if mission is not None:
                fleet.fly(drone_id, mission.task_id)

    for drone_id, planned in routes.items():
        flown = [task for sent_to, task in fleet.sent if sent_to == drone_id]
        assert flown == [mission.task_id for mission in planned]
        finished = [task for done_by, task in dispatcher.completed() if done_by == drone_id]
        assert finished == flown
    assert dispatcher.is_done()


def test_sends_one_mission_at_a_time() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 3)})

    dispatcher.tick()
    fleet.report("a", MissionState.MOVING, "s-r0-a-000")
    dispatcher.tick()
    dispatcher.tick()

    assert fleet.sent == [("a", "s-r0-a-000")]
    assert [m.task_id for m in dispatcher.remaining("a")] == [
        "s-r0-a-000",
        "s-r0-a-001",
        "s-r0-a-002",
    ]


def test_next_mission_goes_out_on_the_tick_that_sees_arrival() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    dispatcher.tick()
    fleet.fly("a", "s-r0-a-000")

    finished = dispatcher.tick()

    assert finished == [("a", "s-r0-a-000")]
    assert fleet.sent[-1] == ("a", "s-r0-a-001")


def test_arrived_on_the_previous_task_does_not_finish_the_new_one() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    dispatcher.tick()
    fleet.fly("a", "s-r0-a-000")
    dispatcher.tick()  # finishes 000, sends 001

    # The drone has not reported since: still ARRIVED on 000.
    assert dispatcher.tick() == []
    assert dispatcher.in_flight("a").task_id == "s-r0-a-001"


def test_waits_for_a_drone_moving_on_someone_elses_task() -> None:
    fleet = FakeFleet("a")
    fleet.report("a", MissionState.MOVING, "other-task")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})

    dispatcher.tick()
    assert fleet.sent == []

    fleet.report("a", MissionState.ARRIVED, "other-task")
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")]


def test_resends_a_turned_down_command_only_after_the_timeout() -> None:
    fleet = FakeFleet("a")
    clock = fleet.clock
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    # The drone turned it down: it never reports our task.

    clock.advance(TIMEOUT_S - 0.1)
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")]

    clock.advance(0.1)
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")] * 2

    # The timeout restarts from the resend.
    clock.advance(TIMEOUT_S - 0.1)
    dispatcher.tick()
    assert len(fleet.sent) == 2


def test_no_resend_once_the_drone_reports_the_task() -> None:
    fleet = FakeFleet("a")
    clock = fleet.clock
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.report("a", MissionState.MOVING, "s-r0-a-000")
    dispatcher.tick()

    clock.advance(10 * TIMEOUT_S)
    dispatcher.tick()

    assert len(fleet.sent) == 1


def test_resends_when_a_drone_loses_a_task_it_had_taken() -> None:
    fleet = FakeFleet("a")
    clock = fleet.clock
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    clock.advance(1.0)
    fleet.report("a", MissionState.MOVING, "s-r0-a-000")
    dispatcher.tick()

    # Restarted: back to IDLE with no task.
    fleet.report("a", MissionState.IDLE, None)
    clock.advance(TIMEOUT_S - 0.1)
    dispatcher.tick()
    assert len(fleet.sent) == 1

    clock.advance(0.1)
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")] * 2


def test_failed_send_keeps_the_mission_at_the_head() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    fleet.states["a"].connected = False

    dispatcher.tick()
    assert fleet.sent == []
    assert dispatcher.in_flight("a") is None

    fleet.states["a"].connected = True
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")]


class FlakyFleet(FakeFleet):
    """
    Fails the next ``failures`` sends: returns False, or raises ``error``.
    With ``deliver``, a raising send still reaches the drone first, like a
    reply that timed out after the command went out.
    """

    def __init__(
        self,
        failures: int = 0,
        error: BaseException | None = None,
        deliver: bool = False,
    ) -> None:
        super().__init__("a")
        self.failures = failures
        self.error = error
        self.deliver = deliver
        self.attempts: list[float] = []

    def send_location_command_sync(self, drone_id, task_id, target, yaw):  # type: ignore[no-untyped-def]
        self.attempts.append(self.clock())
        if self.failures == 0:
            return super().send_location_command_sync(drone_id, task_id, target, yaw)
        self.failures -= 1
        if self.error is None:
            return False
        if self.deliver:
            super().send_location_command_sync(drone_id, task_id, target, yaw)
        raise self.error


def test_failed_resend_is_retried_after_the_timeout_not_every_tick() -> None:
    fleet = FlakyFleet()
    clock = fleet.clock
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()

    clock.advance(TIMEOUT_S)
    fleet.failures = 1
    dispatcher.tick()
    assert len(fleet.sent) == 1

    for _ in range(5):
        clock.advance(0.5)
        dispatcher.tick()
    assert len(fleet.sent) == 1  # 2.5 s after the failed try

    clock.advance(0.5)
    dispatcher.tick()
    assert len(fleet.sent) == 2


def test_a_failed_first_send_is_in_flight_and_resent_after_the_timeout() -> None:
    fleet = FlakyFleet(failures=1)
    clock = fleet.clock
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})

    dispatcher.tick()
    assert fleet.sent == []
    assert dispatcher.in_flight("a").task_id == "s-r0-a-000"

    clock.advance(TIMEOUT_S)
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")]


@pytest.mark.parametrize(
    "error",
    [
        TimeoutError("send timed out"),
        concurrent.futures.TimeoutError(),
        asyncio.TimeoutError(),
        ConnectionResetError("link reset"),
    ],
)
def test_a_send_that_times_out_or_loses_the_link_is_retried(
    error: BaseException,
) -> None:
    fleet = FlakyFleet(failures=2, error=error)
    clock = fleet.clock
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})

    started = clock()
    for _ in range(3):
        dispatcher.tick()
        clock.advance(TIMEOUT_S)

    assert [at - started for at in fleet.attempts] == [0.0, TIMEOUT_S, 2 * TIMEOUT_S]
    assert fleet.sent == [("a", "s-r0-a-000")]


def test_a_send_that_raised_after_reaching_the_drone_is_not_sent_twice() -> None:
    fleet = FlakyFleet(failures=1, error=TimeoutError("reply lost"), deliver=True)
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    dispatcher.tick()

    fleet.report("a", MissionState.MOVING, "s-r0-a-000")
    dispatcher.tick()
    fleet.fly("a", "s-r0-a-000")

    assert dispatcher.tick() == [("a", "s-r0-a-000")]
    assert fleet.sent == [("a", "s-r0-a-000"), ("a", "s-r0-a-001")]
    assert dispatcher.completed() == [("a", "s-r0-a-000")]


def test_an_unexpected_send_error_is_not_swallowed() -> None:
    fleet = FlakyFleet(failures=1, error=TypeError("bad argument"))
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})

    with pytest.raises(TypeError, match="bad argument"):
        dispatcher.tick()


def test_disconnected_drone_is_skipped_without_losing_missions() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": route("b", 1)})
    dispatcher.tick()
    fleet.states["a"].connected = False
    fleet.fly("b", "s-r0-b-000")

    assert dispatcher.tick() == [("b", "s-r0-b-000")]
    assert [m.task_id for m in dispatcher.remaining("a")] == [
        "s-r0-a-000",
        "s-r0-a-001",
    ]
    assert not dispatcher.is_done()


def test_unknown_drone_is_skipped() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"ghost": route("ghost", 1)})

    assert dispatcher.tick() == []
    assert fleet.sent == []


def test_repeated_arrived_reports_finish_a_mission_once() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.fly("a", "s-r0-a-000")

    for _ in range(5):
        dispatcher.tick()

    assert dispatcher.completed() == [("a", "s-r0-a-000")]
    assert dispatcher.is_done()


def test_load_during_a_run_queues_after_existing_missions() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    dispatcher.tick()

    dispatcher.load({"a": route("a", 1, round_index=1)})

    assert [m.task_id for m in dispatcher.remaining("a")] == [
        "s-r0-a-000",
        "s-r0-a-001",
        "s-r1-a-000",
    ]


def test_load_after_finishing_starts_again() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.fly("a", "s-r0-a-000")
    dispatcher.tick()
    assert dispatcher.is_done()

    dispatcher.load({"a": route("a", 1, round_index=1)})
    dispatcher.tick()

    assert not dispatcher.is_done()
    assert fleet.sent[-1] == ("a", "s-r1-a-000")


def test_duplicate_task_ids_are_refused_before_queueing() -> None:
    dispatcher = make_dispatcher(FakeFleet("a"))
    dispatcher.load({"a": route("a", 1)})

    with pytest.raises(ValueError, match="duplicate"):
        dispatcher.load({"a": route("a", 2)})
    with pytest.raises(ValueError, match="duplicate"):
        dispatcher.load({"b": route("a", 1, round_index=1) * 2})
    assert [m.task_id for m in dispatcher.remaining("a")] == ["s-r0-a-000"]
    assert dispatcher.remaining("b") == []


def test_empty_routes_are_done_straight_away() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": []})

    assert dispatcher.tick() == []
    assert dispatcher.is_done()
    assert fleet.sent == []


def test_remaining_is_a_copy() -> None:
    dispatcher = make_dispatcher(FakeFleet("a"))
    dispatcher.load({"a": route("a", 2)})

    dispatcher.remaining("a").clear()

    assert len(dispatcher.remaining("a")) == 2


@pytest.mark.parametrize("timeout_s", [0.0, -1.0, math.nan, math.inf])
def test_non_positive_or_non_finite_timeout_is_refused(timeout_s: float) -> None:
    # NaN fails every comparison, so it would silently never time out.
    with pytest.raises(ValueError, match="ack_timeout_s"):
        RouteDispatcher(FakeFleet(), FakeClock(), ack_timeout_s=timeout_s)
    with pytest.raises(ValueError, match="dropout_after_s"):
        RouteDispatcher(FakeFleet(), FakeClock(), dropout_after_s=timeout_s)


def ids(missions: list[Mission]) -> list[str]:
    return [mission.task_id for mission in missions]


def test_dropped_drone_hands_its_queue_on_and_holds_its_leg() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 3), "b": route("b", 1)})
    dispatcher.tick()
    fleet.fly("b", "s-r0-b-000")
    fleet.kill("a")  # mid-leg on a-000

    fleet.clock.advance(DROPOUT_S)
    assert dispatcher.tick() == [("b", "s-r0-b-000")]

    assert dispatcher.dropped() == {"a"}
    assert dispatcher.benched() == {"a": BenchReason.LOST_LINK}
    # a may still be flying to a-000, so nobody else is sent there.
    assert ids(dispatcher.remaining("a")) == ["s-r0-a-000"]
    assert ids(dispatcher.remaining("b")) == ["s-r0-a-001", "s-r0-a-002"]
    assert fleet.sent[-1] == ("b", "s-r0-a-001")
    assert ("b", "s-r0-a-000") not in fleet.sent


def test_held_leg_does_not_keep_the_round_open() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1), "b": []})
    dispatcher.tick()
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()

    assert dispatcher.is_done()
    assert ids(dispatcher.remaining("a")) == ["s-r0-a-000"]
    assert fleet.sent == [("a", "s-r0-a-000")]


def test_short_silence_does_not_drop_a_drone() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": route("b", 1)})
    dispatcher.tick()
    fleet.report("a", MissionState.MOVING, "s-r0-a-000")
    fleet.report("b", MissionState.MOVING, "s-r0-b-000")
    fleet.kill("a")

    fleet.clock.advance(DROPOUT_S - 0.1)
    dispatcher.tick()
    fleet.revive("a")
    dispatcher.tick()
    fleet.clock.advance(DROPOUT_S - 0.1)
    dispatcher.tick()

    assert dispatcher.dropped() == set()
    assert ids(dispatcher.remaining("a")) == ["s-r0-a-000", "s-r0-a-001"]


def test_missions_wait_when_no_drone_is_left() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    dispatcher.tick()
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()

    assert ids(dispatcher.unassigned()) == ["s-r0-a-001"]
    assert not dispatcher.is_done()

    fleet.revive("a")  # IDLE: it never took a-000
    dispatcher.tick()

    assert dispatcher.dropped() == set()
    assert dispatcher.unassigned() == []
    # The held leg is resent first, then the pooled one follows it.
    assert fleet.sent[-1] == ("a", "s-r0-a-000")
    assert ids(dispatcher.remaining("a")) == ["s-r0-a-000", "s-r0-a-001"]


def test_drone_that_never_reports_is_dropped_after_the_grace_period() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": [], "ghost": route("ghost", 1)})

    fleet.clock.advance(DROPOUT_S - 0.1)
    dispatcher.tick()
    assert dispatcher.dropped() == set()

    fleet.clock.advance(0.1)
    dispatcher.tick()
    assert dispatcher.dropped() == {"ghost"}
    assert fleet.sent == [("a", "s-r0-ghost-000")]


def test_rejoined_drone_gets_only_its_held_leg_back() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": []})
    dispatcher.tick()
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()

    fleet.revive("a")
    dispatcher.tick()

    assert dispatcher.dropped() == set()
    assert ids(dispatcher.remaining("a")) == ["s-r0-a-000"]
    assert ids(dispatcher.remaining("b")) == ["s-r0-a-001"]


def test_dropped_drone_still_moving_stays_benched() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1), "b": []})
    dispatcher.tick()
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()
    sent_before = list(fleet.sent)

    fleet.revive("a")
    fleet.report("a", MissionState.MOVING, "somewhere-else")
    for _ in range(5):
        fleet.clock.advance(TIMEOUT_S)
        dispatcher.tick()

    assert dispatcher.dropped() == {"a"}
    assert fleet.sent == sent_before

    fleet.report("a", MissionState.ARRIVED, "somewhere-else")
    fleet.clock.advance(1.0)
    dispatcher.tick()

    assert dispatcher.dropped() == set()
    assert fleet.sent[-1] == ("a", "s-r0-a-000")


def test_dropped_drone_that_arrives_on_its_held_leg_finishes_it() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1), "b": []})
    dispatcher.tick()
    fleet.report("a", MissionState.MOVING, "s-r0-a-000")
    dispatcher.tick()
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()

    fleet.revive("a")
    fleet.fly("a", "s-r0-a-000")

    assert dispatcher.tick() == [("a", "s-r0-a-000")]
    assert dispatcher.completed() == [("a", "s-r0-a-000")]
    assert dispatcher.remaining("a") == []
    assert fleet.sent == [("a", "s-r0-a-000")]


def drop_a_holding_its_only_leg_then_reshoot_it_with_b(
    fleet: FakeFleet, dispatcher: RouteDispatcher
) -> Mission:
    """
    a drops holding r0-a-000, the round ends, and r1 sends b to the same
    setpoint. Returns the held Mission.
    """

    dispatcher.load({"a": route("a", 1), "b": []})
    dispatcher.tick()
    held = dispatcher.in_flight("a")
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()
    assert dispatcher.is_done()

    reshoot = Mission(task_id="s-r1-b-000", target=held.target, yaw=held.yaw)
    dispatcher.load({"b": [reshoot]})
    dispatcher.tick()
    assert fleet.commands["b"][1] == held.target
    return held


def test_drone_rejoining_after_its_round_is_not_sent_to_the_old_setpoint() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    held = drop_a_holding_its_only_leg_then_reshoot_it_with_b(fleet, dispatcher)
    sent_before = list(fleet.sent)

    fleet.revive("a")  # back IDLE, as if its task was lost
    for _ in range(3):
        fleet.clock.advance(TIMEOUT_S)
        dispatcher.tick()

    assert dispatcher.benched() == {}
    # Coordinates, not task IDs: a resend would carry a's old ID.
    assert [sent for sent in fleet.sent[len(sent_before) :] if sent[0] == "a"] == []
    assert fleet.commands["a"][1] == held.target  # only the original r0 send
    assert fleet.sent.count(("a", held.task_id)) == 1
    assert dispatcher.remaining("a") == []


def test_late_arrival_on_a_leg_from_a_closed_round_still_counts() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    held = drop_a_holding_its_only_leg_then_reshoot_it_with_b(fleet, dispatcher)

    fleet.revive("a")
    fleet.fly("a", held.task_id)

    assert dispatcher.tick() == [("a", held.task_id)]
    assert dispatcher.remaining("a") == []


def test_load_for_a_dropped_drone_goes_to_the_survivors() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": [], "b": []})
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()

    dispatcher.load({"a": route("a", 1, round_index=1)})
    dispatcher.tick()

    assert fleet.sent == [("b", "s-r1-a-000")]


@pytest.mark.parametrize("seed", range(20))
def test_random_dropouts_finish_every_mission_exactly_once(seed: int) -> None:
    rng = random.Random(seed)
    drone_ids = ["a", "b", "c", "d"]
    fleet = FakeFleet(*drone_ids)
    dispatcher = make_dispatcher(fleet)
    routes = {drone_id: route(drone_id, 8) for drone_id in drone_ids}
    dispatcher.load(routes)
    # Down drones and the time they come back: some outages are shorter
    # than the dropout limit, some longer, some last past the survey.
    down_until: dict[str, float] = {}
    fleet_start = fleet.clock()
    ever_dropped: set[str] = set()

    for _ in range(2000):
        if dispatcher.is_done():
            break
        fleet.clock.advance(1.0)
        now = fleet.clock()
        for drone_id, back_at in list(down_until.items()):
            if now >= back_at:
                fleet.revive(drone_id)
                del down_until[drone_id]
        up = [drone_id for drone_id in drone_ids if drone_id not in down_until]
        if now == fleet_start + 3.0:
            # Every seed drops at least one drone mid-route.
            fleet.kill(up[0])
            down_until[up[0]] = now + 1e9
        elif up and rng.random() < 0.15:
            victim = rng.choice(up)
            fleet.kill(victim)
            down_until[victim] = now + rng.choice([2.0, 5.0, 15.0, 40.0, 1e9])
        if len(down_until) == len(drone_ids):
            # Someone must come back, or the pool is never flown.
            back = rng.choice(drone_ids)
            down_until[back] = min(down_until[back], now + 20.0)
        dispatcher.tick()
        ever_dropped |= dispatcher.dropped()
        for drone_id in drone_ids:
            mission = dispatcher.in_flight(drone_id)
            # Some legs take longer than one tick.
            if drone_id not in down_until and mission is not None and rng.random() < 0.3:
                fleet.fly(drone_id, mission.task_id)

    assert dispatcher.is_done()
    assert ever_dropped, "seed never dropped a drone; the test proves nothing"
    finished = Counter(task for _, task in dispatcher.completed())
    # Legs held by drones still down at the end are left for a reshoot.
    held = {
        dispatcher.in_flight(drone_id).task_id
        for drone_id in dispatcher.benched()
        if dispatcher.in_flight(drone_id) is not None
    }
    planned = {m.task_id for planned in routes.values() for m in planned}
    assert set(finished) | held == planned
    assert not set(finished) & held
    assert set(finished.values()) == {1}


class StampingFleet(FakeFleet):
    """
    Stamps every drone on every read, even when disconnected or silent,
    like a manager that keeps timestamping a closed link.
    """

    def __init__(self, *drone_ids: str, stamp_offset_s: float = 0.0) -> None:
        super().__init__(*drone_ids)
        self.stamp_offset_s = stamp_offset_s

    def get_all_drones(self) -> dict[str, DroneState]:
        for state in self.states.values():
            state.last_update_timestamp = self.clock() + self.stamp_offset_s
        return super().get_all_drones()


def test_disconnected_drone_is_dropped_even_if_still_stamped() -> None:
    fleet = StampingFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": []})
    dispatcher.tick()
    fleet.states["a"].connected = False

    for _ in range(int(DROPOUT_S)):
        fleet.clock.advance(1.0)
        dispatcher.tick()

    assert dispatcher.dropped() == {"a"}
    assert ids(dispatcher.remaining("b")) == ["s-r0-a-001"]


def test_timestamp_in_the_future_does_not_keep_a_dead_drone_alive() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1), "b": []})
    fleet.silent.add("a")
    fleet.states["a"].last_update_timestamp = fleet.clock() + 1000.0

    # The first read counts as a report, so the drop is one tick later.
    for _ in range(int(DROPOUT_S) + 1):
        fleet.clock.advance(1.0)
        dispatcher.tick()

    assert dispatcher.dropped() == {"a"}


def test_manager_clock_ahead_of_ours_is_still_reporting() -> None:
    fleet = StampingFleet("a", stamp_offset_s=1000.0)
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})

    for _ in range(3 * int(DROPOUT_S)):
        fleet.clock.advance(1.0)
        dispatcher.tick()

    assert dispatcher.dropped() == set()


def test_leg_reached_just_before_a_drop_counts_once_on_return() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": route("b", 1)})
    dispatcher.tick()
    fleet.report("b", MissionState.MOVING, "s-r0-b-000")
    # a reaches 000 but dies before the dispatcher sees the report.
    fleet.fly("a", "s-r0-a-000")
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()
    assert ids(dispatcher.remaining("b")) == ["s-r0-b-000", "s-r0-a-001"]

    # Back online, still reporting ARRIVED on the leg it held.
    fleet.revive("a")
    dispatcher.tick()

    assert dispatcher.completed() == [("a", "s-r0-a-000")]
    assert dispatcher.remaining("a") == []


STALL_S = 60.0


def short_of(target: Coordinate, metres: float) -> Coordinate:
    """
    A point ``metres`` south of the target at the same altitude.
    """

    return enu_to_coordinate(target, 0.0, -metres)


def start_leg(fleet: FakeFleet, dispatcher: RouteDispatcher, metres: float) -> Mission:
    """
    Sends a its first Mission and has it report MOVING ``metres`` short.
    """

    dispatcher.tick()
    mission = dispatcher.in_flight("a")
    fleet.report("a", MissionState.MOVING, mission.task_id)
    fleet.states["a"].position = short_of(mission.target, metres)
    dispatcher.tick()
    return mission


@pytest.mark.parametrize("name", ["stall_after_s", "stall_progress_m"])
@pytest.mark.parametrize("value", [0.0, -1.0, math.nan, math.inf])
def test_bad_stall_settings_are_refused(name: str, value: float) -> None:
    with pytest.raises(ValueError, match=name):
        RouteDispatcher(FakeFleet(), FakeClock(), **{name: value})


def test_drone_not_getting_closer_is_quarantined_with_its_leg() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 3), "b": []})
    mission = start_leg(fleet, dispatcher, 50.0)

    fleet.clock.advance(STALL_S - 0.1)
    dispatcher.tick()
    assert dispatcher.quarantined() == set()

    fleet.clock.advance(0.1)
    dispatcher.tick()
    dispatcher.tick()  # hands its queue on

    assert dispatcher.benched() == {"a": BenchReason.STALLED}
    assert dispatcher.quarantined() == {"a"}
    assert dispatcher.dropped() == set()
    assert ids(dispatcher.remaining("a")) == [mission.task_id]
    assert ids(dispatcher.remaining("b")) == ["s-r0-a-001", "s-r0-a-002"]
    assert ("b", mission.task_id) not in fleet.sent


def test_drone_closing_in_slowly_is_not_quarantined() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    mission = start_leg(fleet, dispatcher, 50.0)

    # 4 m closer every 50 s: slow, but always within the stall window.
    for step in range(1, 11):
        fleet.clock.advance(50.0)
        fleet.states["a"].position = short_of(mission.target, 50.0 - 4.0 * step)
        dispatcher.tick()

    assert dispatcher.benched() == {}


def test_jitter_near_the_best_distance_is_not_progress() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    mission = start_leg(fleet, dispatcher, 50.0)

    for step in range(int(STALL_S)):
        fleet.clock.advance(1.0)
        wobble_m = 2.5 if step % 2 else -2.5
        fleet.states["a"].position = short_of(mission.target, 50.0 + wobble_m)
        dispatcher.tick()

    assert dispatcher.benched() == {"a": BenchReason.STALLED}


def test_drone_with_no_position_is_quarantined_after_the_window() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.report("a", MissionState.MOVING, "s-r0-a-000")

    # The window opens on the first tick that sees the task.
    for _ in range(int(STALL_S) + 1):
        fleet.clock.advance(1.0)
        dispatcher.tick()

    assert dispatcher.benched() == {"a": BenchReason.STALLED}


def test_stall_window_starts_when_the_drone_takes_the_task() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.clock.advance(TIMEOUT_S - 0.5)  # slow to report, but no resend yet
    mission = dispatcher.in_flight("a")
    fleet.report("a", MissionState.MOVING, mission.task_id)
    fleet.states["a"].position = short_of(mission.target, 50.0)
    dispatcher.tick()

    fleet.clock.advance(STALL_S - 0.1)
    dispatcher.tick()

    assert dispatcher.benched() == {}


def test_quarantined_drone_still_moving_gets_nothing_new() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    mission = start_leg(fleet, dispatcher, 50.0)
    fleet.clock.advance(STALL_S)
    dispatcher.tick()
    sent_before = list(fleet.sent)

    # Fresh telemetry, even getting closer, doesn't let it back in.
    for step in range(1, 6):
        fleet.clock.advance(TIMEOUT_S)
        fleet.states["a"].position = short_of(mission.target, 50.0 - 5.0 * step)
        dispatcher.tick()

    assert dispatcher.quarantined() == {"a"}
    assert fleet.sent == sent_before
    assert ids(dispatcher.unassigned()) == ["s-r0-a-001"]
    assert dispatcher.is_done() is False  # the pool waits for a drone


def test_quarantined_drone_arriving_on_its_leg_finishes_it_and_rejoins() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    mission = start_leg(fleet, dispatcher, 50.0)
    fleet.clock.advance(STALL_S)
    dispatcher.tick()

    fleet.clock.advance(1.0)
    fleet.fly("a", mission.task_id)
    finished = dispatcher.tick()

    assert finished == [("a", mission.task_id)]
    assert dispatcher.benched() == {}
    # The pooled leg went back to it and was sent on the same tick.
    assert fleet.sent[-1] == ("a", "s-r0-a-001")


def test_stalled_drone_reporting_idle_rejoins_without_its_held_leg() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": []})
    mission = start_leg(fleet, dispatcher, 50.0)
    fleet.clock.advance(STALL_S)
    dispatcher.tick()

    fleet.clock.advance(1.0)
    fleet.report("a", MissionState.IDLE, None)  # e.g. the autopilot gave up
    dispatcher.tick()

    assert dispatcher.benched() == {}
    assert fleet.sent.count(("a", mission.task_id)) == 1
    assert mission.task_id not in ids(dispatcher.remaining("a"))
    assert mission.task_id not in ids(dispatcher.remaining("b"))


def test_unreachable_leg_does_not_hold_the_round_open_in_a_loop() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    mission = start_leg(fleet, dispatcher, 50.0)

    # The drone takes any command, never gets closer, and goes IDLE once
    # benched: before the fix it got the leg back every time.
    for _ in range(3):
        fleet.clock.advance(STALL_S)
        dispatcher.tick()
        fleet.clock.advance(1.0)
        fleet.report("a", MissionState.IDLE, None)
        dispatcher.tick()
        if dispatcher.in_flight("a") is not None:
            fleet.report("a", MissionState.MOVING, mission.task_id)
            dispatcher.tick()

    assert dispatcher.is_done()
    assert fleet.sent == [("a", mission.task_id)]


DEADLINE_S = 10.0


@pytest.mark.parametrize("value", [0.0, -1.0, math.nan, math.inf])
def test_bad_ack_deadline_is_refused(value: float) -> None:
    with pytest.raises(ValueError, match="ack_deadline_s"):
        RouteDispatcher(FakeFleet(), FakeClock(), ack_deadline_s=value)


def test_drone_that_never_takes_its_task_is_quarantined_at_the_deadline() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": []})
    dispatcher.tick()

    for _ in range(3):
        fleet.clock.advance(TIMEOUT_S)
        dispatcher.tick()
    assert dispatcher.benched() == {}
    assert fleet.sent.count(("a", "s-r0-a-000")) == 4

    fleet.clock.advance(DEADLINE_S - 3 * TIMEOUT_S)
    dispatcher.tick()
    dispatcher.tick()  # hands its queue on

    assert dispatcher.benched() == {"a": BenchReason.NO_ACK}
    assert ids(dispatcher.remaining("a")) == ["s-r0-a-000"]
    assert ids(dispatcher.remaining("b")) == ["s-r0-a-001"]
    assert ("b", "s-r0-a-000") not in fleet.sent


def test_failing_sends_count_toward_the_deadline() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})

    def time_out(*_: object) -> bool:
        raise TimeoutError

    fleet.send_location_command_sync = time_out
    for _ in range(int(DEADLINE_S)):
        dispatcher.tick()
        fleet.clock.advance(1.0)
    dispatcher.tick()

    assert dispatcher.benched() == {"a": BenchReason.NO_ACK}


def test_deadline_restarts_when_a_drone_loses_a_task_it_had() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.clock.advance(DEADLINE_S - 1.0)
    fleet.report("a", MissionState.MOVING, "s-r0-a-000")
    dispatcher.tick()

    fleet.clock.advance(5.0)
    fleet.report("a", MissionState.IDLE, None)  # e.g. the drone restarted
    dispatcher.tick()
    fleet.clock.advance(DEADLINE_S - 0.1)
    dispatcher.tick()
    assert dispatcher.benched() == {}

    fleet.clock.advance(0.1)
    dispatcher.tick()
    assert dispatcher.benched() == {"a": BenchReason.NO_ACK}


def test_drone_still_idle_on_nothing_stays_quarantined() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.clock.advance(DEADLINE_S)
    dispatcher.tick()
    assert dispatcher.benched() == {"a": BenchReason.NO_ACK}
    sent_before = list(fleet.sent)

    for _ in range(10):
        fleet.clock.advance(1.0)
        dispatcher.tick()

    assert dispatcher.benched() == {"a": BenchReason.NO_ACK}
    assert fleet.sent == sent_before
    assert dispatcher.is_done()  # the held leg is left for a reshoot


def test_quarantined_drone_rejoins_when_its_report_changes() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.clock.advance(DEADLINE_S)
    dispatcher.tick()

    fleet.clock.advance(1.0)
    fleet.report("a", MissionState.ARRIVED, "an-operator-setpoint")
    dispatcher.tick()
    # Our command may still reach it, so the manager doesn't call it free.
    assert dispatcher.benched() == {"a": BenchReason.NO_ACK}

    fleet.clock.advance(1.0)
    fleet.turn_down("a")
    dispatcher.tick()
    assert dispatcher.benched() == {}
    assert fleet.sent[-1] == ("a", "s-r0-a-000")


def test_drone_idle_on_our_task_is_quarantined_once_not_in_a_loop() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.report("a", MissionState.IDLE, "s-r0-a-000")

    for _ in range(3 * int(STALL_S)):
        fleet.clock.advance(1.0)
        dispatcher.tick()

    assert dispatcher.benched() == {"a": BenchReason.STALLED}
    assert fleet.sent == [("a", "s-r0-a-000")]
    assert dispatcher.is_done()


def test_drone_with_an_earlier_command_outstanding_is_not_sent_to() -> None:
    fleet = FakeFleet("a")
    fleet.pending["a"] = "someone-elses-task"  # sent, but it still reports IDLE
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    assert fleet.sent == []

    fleet.report("a", MissionState.MOVING, "someone-elses-task")
    dispatcher.tick()
    assert fleet.sent == []

    fleet.report("a", MissionState.ARRIVED, "someone-elses-task")
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")]


def test_drone_that_stays_unavailable_is_benched_until_it_is_free() -> None:
    fleet = FakeFleet("a", "b")
    fleet.pending["a"] = "someone-elses-task"
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2), "b": []})
    dispatcher.tick()
    fleet.clock.advance(DEADLINE_S - 0.5)
    dispatcher.tick()
    assert dispatcher.benched() == {}

    fleet.clock.advance(0.5)
    dispatcher.tick()
    assert dispatcher.benched() == {"a": BenchReason.BUSY}
    assert dispatcher.quarantined() == {"a"}
    assert dispatcher.in_flight("a") is None
    for _ in range(2):
        fleet.clock.advance(1.0)
        dispatcher.tick()
        fleet.fly("b", dispatcher.in_flight("b").task_id)
    fleet.clock.advance(1.0)
    dispatcher.tick()
    assert fleet.sent == [("b", "s-r0-a-000"), ("b", "s-r0-a-001")]
    assert dispatcher.is_done()

    fleet.turn_down("a")
    fleet.clock.advance(1.0)
    dispatcher.tick()
    assert dispatcher.benched() == {}


def test_dropped_drone_with_another_command_outstanding_does_not_rejoin() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()

    fleet.revive("a")
    fleet.pending["a"] = "someone-elses-task"
    fleet.clock.advance(1.0)
    dispatcher.tick()
    assert dispatcher.dropped() == {"a"}
    assert len(fleet.sent) == 1

    fleet.report("a", MissionState.ARRIVED, "someone-elses-task")
    fleet.clock.advance(1.0)
    dispatcher.tick()
    assert dispatcher.benched() == {}
    assert fleet.sent[1:] == [("a", "s-r0-a-000")]


class OtherImportFleet(FakeFleet):
    """
    Reports states the way a manager imported as ``groundside_manager``
    does, with that copy's ``MissionState`` instead of ``src``'s.
    """

    def get_all_drones(self) -> dict[str, DroneState]:
        return {
            drone_id: replace(
                state,
                mission_state=groundside_manager.MissionState(state.mission_state.value),
            )
            for drone_id, state in super().get_all_drones().items()
        }


def test_mission_states_from_the_other_import_path_are_recognised() -> None:
    assert groundside_manager.MissionState.IDLE != MissionState.IDLE
    fleet = OtherImportFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})

    dispatcher.tick()
    fleet.fly("a", "s-r0-a-000")
    dispatcher.tick()
    fleet.fly("a", "s-r0-a-001")
    dispatcher.tick()

    assert [task_id for _, task_id in dispatcher.completed()] == [
        "s-r0-a-000",
        "s-r0-a-001",
    ]


def test_cancelling_during_a_send_stops_the_sends_after_it() -> None:
    fleet = FakeFleet("a", "b")
    dispatcher = RouteDispatcher(
        fleet, fleet.clock, cancelled=lambda: len(fleet.sent) > 0
    )
    dispatcher.load({"a": route("a", 1), "b": route("b", 1)})

    dispatcher.tick()

    assert fleet.sent == [("a", "s-r0-a-000")]
    assert dispatcher.in_flight("b") is None


def test_arriving_on_a_held_leg_counts_even_while_unavailable() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    dispatcher.tick()
    fleet.kill("a")
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()

    fleet.revive("a")
    fleet.fly("a", "s-r0-a-000")
    fleet.pending["a"] = "someone-elses-task"
    fleet.clock.advance(1.0)

    assert dispatcher.tick() == [("a", "s-r0-a-000")]
    assert dispatcher.benched() == {}
    assert len(fleet.sent) == 1  # the next leg waits for the other command


def test_drone_stuck_moving_on_another_task_hands_its_queue_on() -> None:
    fleet = FakeFleet("a", "b")
    fleet.report("a", MissionState.MOVING, "someone-elses-task")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1), "b": []})
    dispatcher.tick()
    fleet.clock.advance(STALL_S - 0.5)
    dispatcher.tick()
    assert dispatcher.benched() == {}  # it may just be on a long leg

    fleet.clock.advance(0.5)
    dispatcher.tick()
    assert dispatcher.benched() == {"a": BenchReason.BUSY}
    fleet.clock.advance(1.0)
    dispatcher.tick()
    assert fleet.sent == [("b", "s-r0-a-000")]

    # Still MOVING, it gets nothing; once it has arrived it is back.
    dispatcher.load({"a": route("a", 1, round_index=1)})
    fleet.report("a", MissionState.ARRIVED, "someone-elses-task")
    fleet.clock.advance(1.0)
    dispatcher.tick()
    assert dispatcher.benched() == {}


def test_drone_that_takes_the_other_command_gets_the_longer_wait() -> None:
    fleet = FakeFleet("a")
    fleet.pending["a"] = "someone-elses-task"
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    dispatcher.tick()
    fleet.clock.advance(DEADLINE_S - 0.5)
    dispatcher.tick()
    fleet.report("a", MissionState.MOVING, "someone-elses-task")
    dispatcher.tick()

    fleet.clock.advance(STALL_S - DEADLINE_S)
    dispatcher.tick()
    assert dispatcher.benched() == {}
    fleet.report("a", MissionState.ARRIVED, "someone-elses-task")
    dispatcher.tick()
    assert fleet.sent == [("a", "s-r0-a-000")]


def test_drone_hopping_between_other_tasks_is_still_benched() -> None:
    fleet = FakeFleet("a")
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 1)})
    for leg in range(4):
        # The next command is already on its way whenever it arrives.
        fleet.report("a", MissionState.MOVING, f"other-{leg}")
        fleet.pending["a"] = f"other-{leg + 1}"
        dispatcher.tick()
        fleet.clock.advance(20.0)
        fleet.report("a", MissionState.ARRIVED, f"other-{leg}")
        dispatcher.tick()
        fleet.clock.advance(1.0)

    assert dispatcher.benched() == {"a": BenchReason.BUSY}
    assert fleet.sent == []


def test_busy_time_starts_again_after_the_drone_was_free() -> None:
    fleet = FakeFleet("a")
    fleet.pending["a"] = "other-0"
    dispatcher = make_dispatcher(fleet)
    dispatcher.load({"a": route("a", 2)})
    dispatcher.tick()
    fleet.clock.advance(DEADLINE_S - 1.0)
    fleet.turn_down("a")
    dispatcher.tick()  # free again: sends the first leg

    fleet.clock.advance(1.0)
    fleet.fly("a", "s-r0-a-000")
    fleet.pending["a"] = "other-1"
    dispatcher.tick()
    assert dispatcher.completed() == [("a", "s-r0-a-000")]
    assert dispatcher.benched() == {}


def test_cancelling_during_a_rejoin_stops_the_next_rejoin() -> None:
    fleet = FakeFleet("a", "b")
    stop_after = [math.inf]
    dispatcher = RouteDispatcher(
        fleet,
        fleet.clock,
        dropout_after_s=DROPOUT_S,
        cancelled=lambda: len(fleet.sent) >= stop_after[0],
    )
    dispatcher.load({"a": route("a", 1), "b": route("b", 1)})
    dispatcher.tick()
    for drone_id in ("a", "b"):
        fleet.kill(drone_id)
    fleet.clock.advance(DROPOUT_S)
    dispatcher.tick()
    assert dispatcher.dropped() == {"a", "b"}

    for drone_id in ("a", "b"):
        fleet.revive(drone_id)
    fleet.clock.advance(1.0)
    stop_after[0] = 3
    dispatcher.tick()
    assert fleet.sent[2:] == [("a", "s-r0-a-000")]
