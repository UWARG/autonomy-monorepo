"""
Sends each drone its planned Missions one at a time, in planned order.

The executive feeds per-drone queues directly instead of going through
``DroneTaskScheduler``, which gives each target to the nearest drone and would
scramble the planned routes.
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import logging
import math
from collections.abc import Callable
from dataclasses import dataclass, replace
from enum import Enum
from typing import Protocol

from utils.src.coordinates import coordinate_to_enu
from utils.src.types import Coordinate

from src.drone_task_scheduler.mission import Mission
from src.groundside_manager.groundside_manager import DroneState, MissionState

from .redistribute import split_among

logger = logging.getLogger(__name__)

# Just under the scheduler's 4 s stale limit, so a drone that never picked up
# a command is retried before the rest of the system calls it stale.
DEFAULT_ACK_TIMEOUT_S = 3.0
# Long enough that a short websocket reconnect doesn't reshuffle routes.
DEFAULT_DROPOUT_AFTER_S = 10.0
# A drone on our task must get this much closer to its setpoint within
# DEFAULT_STALL_AFTER_S. Both are assumptions until we have flight logs: 3 m
# sits above hover jitter for standard (non-RTK) GPS, and measuring against
# the best distance so far means jitter never counts as progress.
DEFAULT_STALL_PROGRESS_M = 3.0
DEFAULT_STALL_AFTER_S = 60.0
# A drone that hasn't reported a task this long after it was first sent
# gets no more resends: after three, the link or the drone is at fault.
DEFAULT_ACK_DEADLINE_S = 10.0

# Send errors worth retrying: the link timed out or dropped. Until Python 3.11
# the asyncio and concurrent.futures timeouts are not the built-in one, and a
# sync send that bridges to an event loop raises one of them. Anything else
# is a bug and still aborts the survey.
RETRYABLE_SEND_ERRORS: tuple[type[BaseException], ...] = (
    TimeoutError,
    asyncio.TimeoutError,
    concurrent.futures.TimeoutError,
    ConnectionError,
)


# States in which a drone takes a new command.
_FREE = (MissionState.IDLE, MissionState.ARRIVED)


class BenchReason(Enum):
    """
    Why a drone gets no new work.
    """

    LOST_LINK = "lost link"  # no state update for dropout_after_s
    STALLED = "stalled"  # on our task but not getting closer to it
    NO_ACK = "no ack"  # never reported the task within ack_deadline_s
    BUSY = "busy"  # on someone else's command for too long


class DroneManagerLike(Protocol):
    """
    The part of ``DroneStateManager`` (#153) the executive uses.
    """

    def get_all_drones(self) -> dict[str, DroneState]: ...

    def get_available_drones(self) -> list[DroneState]: ...

    def send_location_command_sync(
        self, drone_id: str, task_id: str, target: Coordinate, yaw: float
    ) -> bool: ...


@dataclass
class _Flight:
    """
    The Mission a drone was last sent, and when it was last (re)sent or seen
    reporting it. Recorded before the send, since a send that times out may
    still have reached the drone.
    """

    mission: Mission
    last_seen: float
    # When the drone was first sent the task, or lost it after taking it;
    # None while it reports the task.
    unacked_since: float | None
    # Stall tracking, restarted when the drone first reports the task.
    taken: bool = False
    best_distance_m: float = math.inf
    progressed_at: float = 0.0
    # Held by a benched drone when a later round was loaded: that round may
    # already send another drone to the same setpoint, so it is never resent.
    stale: bool = False


class RouteDispatcher:
    """
    Keeps an ordered queue per drone and sends the next Mission only after the
    drone reports ARRIVED on the previous one.

    ``send_location_command_sync`` only says whether the command was sent, not
    whether the drone took it: a MOVING drone turns it down over the link. So
    the command is resent unchanged whenever the drone has gone
    ``ack_timeout_s`` without reporting its ``task_id`` (the mock drone
    re-accepts an exact resend without restarting the leg). A send that
    returns False or raises one of ``RETRYABLE_SEND_ERRORS`` is retried on the
    same timeout.

    A drone that sends no state update for ``dropout_after_s`` is benched
    (see ``BenchReason``), and so is one that reports our task for
    ``stall_after_s`` without getting ``stall_progress_m`` closer to its
    setpoint than it has been (or without a position), and one that has not
    reported a task ``ack_deadline_s`` after it was first sent (or after
    it lost the task). Its queued Missions are split among the drones
    still flying (see ``split_among``), or wait in a pool until one is. Its
    in-flight Mission stays held by it and is never handed on: the drone
    may still be flying to that setpoint, and sending another drone there
    could put two in one place. A held Mission doesn't keep the round open
    (``is_done``); if it is never flown it leaves a gap for the reshoot.

    A drone gets a new Mission only while the manager lists it in
    ``get_available_drones``: it can still report IDLE while an earlier
    command, maybe not ours, is on its way. So that it can't hold the round
    open, a drone with Missions queued is benched too once it has been busy
    like that for ``ack_deadline_s``, or for ``stall_after_s`` while it is
    MOVING on a task that isn't ours.

    A benched drone rejoins on a fresh report of ARRIVED on its held
    Mission, which finishes it. Otherwise it must be available and freshly
    report ARRIVED or IDLE, since a drone that is still MOVING is on a leg
    we can't account for. A "stalled" or "no ack" drone must also report a
    state or task other than the one it was benched on, so a drone stuck
    IDLE stays out. The held Mission is then resent, unless the drone
    stalled on it (it would likely stall again and hold the round open in a
    loop) or a later round was loaded while it was held (that round's
    reshoot may already send another drone to the same setpoint). Then the
    held Mission is dropped and left as a gap. A rejoined drone gets only
    Missions still in the pool.

    A drone counts as reporting on a tick where it is connected and its
    ``last_update_timestamp`` has changed since the last tick. Only the
    change is used, never the value, so a skewed manager clock can't keep a
    dead drone alive; ``clock`` should be monotonic.

    ``cancelled`` is checked before each drone, so an abort requested while
    one send blocks stops the sends after it.
    Not thread-safe: call every method from the one thread that runs ``tick``.
    """

    def __init__(
        self,
        manager: DroneManagerLike,
        clock: Callable[[], float],
        ack_timeout_s: float = DEFAULT_ACK_TIMEOUT_S,
        dropout_after_s: float = DEFAULT_DROPOUT_AFTER_S,
        stall_after_s: float = DEFAULT_STALL_AFTER_S,
        stall_progress_m: float = DEFAULT_STALL_PROGRESS_M,
        ack_deadline_s: float = DEFAULT_ACK_DEADLINE_S,
        cancelled: Callable[[], bool] = lambda: False,
    ) -> None:
        # isfinite too: NaN fails every comparison, so it would never time out.
        for name, value in (
            ("ack_timeout_s", ack_timeout_s),
            ("dropout_after_s", dropout_after_s),
            ("stall_after_s", stall_after_s),
            ("stall_progress_m", stall_progress_m),
            ("ack_deadline_s", ack_deadline_s),
        ):
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f"{name} must be positive and finite")
        self._stall_after_s = stall_after_s
        self._stall_progress_m = stall_progress_m
        self._ack_deadline_s = ack_deadline_s
        self._manager = manager
        self._clock = clock
        self._cancelled = cancelled
        self._ack_timeout_s = ack_timeout_s
        self._dropout_after_s = dropout_after_s
        self._queues: dict[str, list[Mission]] = {}
        self._flights: dict[str, _Flight] = {}
        self._completed: list[tuple[str, str]] = []
        self._task_ids: set[str] = set()
        # When each drone last reported (or was first loaded, if it hasn't).
        self._seen_at: dict[str, float] = {}
        # The last timestamp read for each drone, to spot new reports.
        self._last_stamp: dict[str, float | None] = {}
        self._benched: dict[str, BenchReason] = {}
        # What each quarantined drone reported when benched.
        self._benched_report: dict[str, tuple[MissionState, str | None]] = {}
        # Since when each drone with work queued has been busy with someone
        # else's command.
        self._busy_since: dict[str, float] = {}
        # Unassigned runs of Missions, each still in planned order.
        self._pool: list[list[Mission]] = []

    def load(self, routes: dict[str, list[Mission]]) -> None:
        """
        Appends each drone's Missions after the ones it already has queued.

        Raises ``ValueError`` if a task ID repeats one already loaded, before
        anything is queued.
        """

        new_ids = [mission.task_id for route in routes.values() for mission in route]
        repeated = self._task_ids.intersection(new_ids)
        if repeated or len(set(new_ids)) != len(new_ids):
            # A repeated ID would make one ARRIVED report finish two Missions.
            raise ValueError(f"duplicate task IDs: {sorted(repeated) or new_ids}")
        self._task_ids.update(new_ids)
        now = self._clock()
        for drone_id in self._benched:
            held = self._flights.get(drone_id)
            if held is not None:
                held.stale = True
        for drone_id, route in routes.items():
            self._seen_at.setdefault(drone_id, now)
            queue = self._queues.setdefault(drone_id, [])
            if drone_id in self._benched:
                if route:
                    self._pool.append(list(route))
            else:
                queue.extend(route)

    def tick(self) -> list[tuple[str, str]]:
        """
        Checks every drone once and sends what is due.

        Returns the ``(drone_id, task_id)`` pairs finished during this tick.
        Disconnected or unknown drones are skipped until they are dropped.
        """

        now = self._clock()
        states = {
            drone_id: _with_our_mission_state(state)
            for drone_id, state in self._manager.get_all_drones().items()
        }
        # Read after the states, so a command sent in between still shows.
        available = {drone.drone_id for drone in self._manager.get_available_drones()}
        finished: list[tuple[str, str]] = []
        for drone_id in self._queues:
            if self._cancelled():
                break
            state = states.get(drone_id)
            reported = self._new_report(drone_id, state)
            if reported:
                self._seen_at[drone_id] = now
            if drone_id in self._benched:
                # A report implies a connected state.
                if reported and self._may_rejoin(
                    drone_id, state, drone_id in available
                ):
                    done = self._rejoin(drone_id, state)
                    if done is not None:
                        finished.append((drone_id, done))
            elif now - self._seen_at[drone_id] >= self._dropout_after_s:
                self._bench(drone_id, BenchReason.LOST_LINK)
        self._reassign(states)

        for drone_id in self._queues:
            if self._cancelled():
                break
            state = states.get(drone_id)
            if drone_id in self._benched or state is None or not state.connected:
                continue
            done = self._step(drone_id, state, drone_id in available)
            if done is not None:
                finished.append((drone_id, done))
        self._completed.extend(finished)
        return finished

    def completed(self) -> list[tuple[str, str]]:
        """
        Every ``(drone_id, task_id)`` finished so far, in the order finished.
        """

        return list(self._completed)

    def in_flight(self, drone_id: str) -> Mission | None:
        """
        The Mission the drone was sent and has not finished yet, if any.
        """

        flight = self._flights.get(drone_id)
        return None if flight is None else flight.mission

    def remaining(self, drone_id: str) -> list[Mission]:
        """
        The drone's unfinished Missions in order, the in-flight (or held)
        one first.
        """

        flight = self._flights.get(drone_id)
        head = [] if flight is None else [flight.mission]
        return head + list(self._queues.get(drone_id, []))

    def drone_ids(self) -> list[str]:
        """
        Every drone that has been loaded, in the order first loaded.
        """

        return list(self._queues)

    def benched(self) -> dict[str, BenchReason]:
        """
        Drones currently getting no new work, and why.
        """

        return dict(self._benched)

    def quarantined(self) -> set[str]:
        """
        Drones currently benched for anything but a lost link.
        """

        return set(self._benched) - self.dropped()

    def dropped(self) -> set[str]:
        """
        Drones currently benched for a lost link.
        """

        return {
            drone_id
            for drone_id, reason in self._benched.items()
            if reason is BenchReason.LOST_LINK
        }

    def unassigned(self) -> list[Mission]:
        """
        Missions waiting for a drone because none was left to take them.
        """

        return [mission for run in self._pool for mission in run]

    def is_done(self) -> bool:
        """
        True once every loaded Mission has finished, except those held by
        benched drones.
        """

        active = any(drone_id not in self._benched for drone_id in self._flights)
        return not active and not self._pool and not any(self._queues.values())

    def _new_report(self, drone_id: str, state: DroneState | None) -> bool:
        """
        True if the drone is connected and sent an update since the last tick.

        The first read of a connected drone counts: if it is in fact dead, it
        is dropped ``dropout_after_s`` later.
        """

        stamp = None if state is None else state.last_update_timestamp
        seen_before = drone_id in self._last_stamp
        previous = self._last_stamp.get(drone_id)
        self._last_stamp[drone_id] = stamp
        return (
            state is not None
            and state.connected
            and stamp is not None
            and (not seen_before or stamp != previous)
        )

    def _bench(
        self, drone_id: str, reason: BenchReason, state: DroneState | None = None
    ) -> None:
        """
        Hands the drone's queue on and keeps its in-flight Mission with it.
        ``state`` is what a quarantined drone was reporting at the time.
        """

        queued = self._queues[drone_id]
        held = self.in_flight(drone_id)
        logger.warning(
            "%s benched (%s): holding %s, handing on %d queued missions",
            drone_id,
            reason.value,
            "nothing" if held is None else held.task_id,
            len(queued),
        )
        self._benched[drone_id] = reason
        self._busy_since.pop(drone_id, None)
        if state is not None:
            self._benched_report[drone_id] = (state.mission_state, state.active_task_id)
        self._queues[drone_id] = []
        if queued:
            self._pool.append(queued)

    def _may_rejoin(self, drone_id: str, state: DroneState, available: bool) -> bool:
        """
        True if a benched drone arrived on its held Mission, or is available
        and, if quarantined, reporting something new: a drone sitting IDLE on
        a command it ignores would otherwise rejoin, fail again and hold the
        round open for ever.
        """

        held = self.in_flight(drone_id)
        if (
            held is not None
            and state.mission_state is MissionState.ARRIVED
            and state.active_task_id == held.task_id
        ):
            return True  # flown: nothing is sent for it, so it needn't be available
        if not available or state.mission_state not in _FREE:
            return False
        before = self._benched_report.get(drone_id)
        return before is None or before != (state.mission_state, state.active_task_id)

    def _rejoin(self, drone_id: str, state: DroneState) -> str | None:
        """
        Takes back a benched drone that reported ARRIVED or IDLE. Returns
        the held task ID if the drone arrived on it.
        """

        logger.info("%s is %s again, rejoining", drone_id, state.mission_state.name)
        reason = self._benched.pop(drone_id)
        self._benched_report.pop(drone_id, None)
        flight = self._flights.pop(drone_id, None)
        if flight is None:
            return None
        mission = flight.mission
        if (
            state.mission_state is MissionState.ARRIVED
            and state.active_task_id == mission.task_id
        ):
            return mission.task_id
        # A drone that stalled on this leg would likely stall again, and
        # every retry holds the round open another stall_after_s.
        if flight.stale or reason is BenchReason.STALLED:
            logger.info(
                "%s: not resending %s (%s), leaving it as a gap",
                drone_id,
                mission.task_id,
                "round over" if flight.stale else "stalled on it",
            )
            return None
        # Fly the held Mission after all, as if it were sent for the first time.
        now = self._clock()
        self._flights[drone_id] = _Flight(mission, last_seen=now, unacked_since=now)
        self._send(drone_id, mission)
        return None

    def _reassign(self, states: dict[str, DroneState]) -> None:
        """
        Hands pooled Missions to the drones that can fly now.
        """

        survivors = [
            drone_id
            for drone_id in self._queues
            if drone_id not in self._benched
            and (state := states.get(drone_id)) is not None
            and state.connected
        ]
        if not self._pool or not survivors:
            return
        for run in self._pool:
            # Recomputed per run, so later runs see the earlier chunks.
            places = {
                drone_id: self._end_place(drone_id, states[drone_id])
                for drone_id in survivors
            }
            for drone_id, chunk in split_among(run, places).items():
                logger.info(
                    "%s takes over %d missions starting at %s",
                    drone_id,
                    len(chunk),
                    chunk[0].task_id,
                )
                self._queues[drone_id].extend(chunk)
        self._pool = []

    def _end_place(self, drone_id: str, state: DroneState) -> Coordinate | None:
        """
        Where the drone will be once its current queue is flown.
        """

        queue = self._queues[drone_id]
        if queue:
            return queue[-1].target
        flight = self._flights.get(drone_id)
        if flight is not None:
            return flight.mission.target
        return state.position

    def _step(self, drone_id: str, state: DroneState, available: bool) -> str | None:
        """
        Advances one drone. Returns the task ID it finished, if any.
        ``available`` says whether the manager lists it as free for a command.
        """

        now = self._clock()
        finished = None
        flight = self._flights.get(drone_id)
        if flight is not None:
            ours = state.active_task_id == flight.mission.task_id
            if ours and state.mission_state is MissionState.ARRIVED:
                finished = flight.mission.task_id
                del self._flights[drone_id]
                flight = None
            elif ours:
                flight.last_seen = now
                flight.unacked_since = None
                if self._stalled(flight, state, now):
                    self._bench(drone_id, BenchReason.STALLED, state)
                return None
            else:
                # Never taken, or lost after (e.g. the drone restarted).
                if flight.unacked_since is None:
                    # Lost after taking it: same deadline, fresh stall window.
                    flight.unacked_since = now
                    flight.taken = False
                    flight.best_distance_m = math.inf
                if now - flight.unacked_since >= self._ack_deadline_s:
                    self._bench(drone_id, BenchReason.NO_ACK, state)
                    return None
                if now - flight.last_seen >= self._ack_timeout_s:
                    logger.info(
                        "%s is not on %s, resending",
                        drone_id,
                        flight.mission.task_id,
                    )
                    # Restart the timeout on every attempt, sent or not,
                    # so a failing link is retried every ack_timeout_s.
                    flight.last_seen = now
                    self._send(drone_id, flight.mission)
                return None

        queue = self._queues[drone_id]
        # Send right after a finish too: the drone is ARRIVED on that task.
        moving = state.mission_state not in _FREE
        if queue and (moving or not available):
            # Flying someone else's task, or about to: an earlier command is
            # still on its way to it.
            since = self._busy_since.setdefault(drone_id, now)
            limit_s = self._stall_after_s if moving else self._ack_deadline_s
            if now - since >= limit_s:
                # No report is passed on, so it may rejoin once available.
                self._bench(drone_id, BenchReason.BUSY)
            return finished
        self._busy_since.pop(drone_id, None)
        if queue:
            # In flight from now on, even if this send fails: the resend
            # above takes over.
            mission = queue.pop(0)
            self._flights[drone_id] = _Flight(mission, last_seen=now, unacked_since=now)
            self._send(drone_id, mission)
        return finished

    def _stalled(self, flight: _Flight, state: DroneState, now: float) -> bool:
        """
        Updates the stall tracking for a drone on its task; True once it has
        gone ``stall_after_s`` without getting closer.
        """

        if not flight.taken:
            flight.taken = True
            flight.progressed_at = now
        distance_m = _distance_3d_m(state.position, flight.mission.target)
        # The first known distance always counts; an unknown one never does.
        closer = distance_m <= flight.best_distance_m - self._stall_progress_m
        if math.isfinite(distance_m) and closer:
            flight.best_distance_m = distance_m
            flight.progressed_at = now
        return now - flight.progressed_at >= self._stall_after_s

    def _send(self, drone_id: str, mission: Mission) -> None:
        try:
            sent = self._manager.send_location_command_sync(
                drone_id, mission.task_id, mission.target, mission.yaw
            )
        except RETRYABLE_SEND_ERRORS as error:
            logger.warning(
                "sending %s to %s failed (%r), will retry",
                mission.task_id,
                drone_id,
                error,
            )
            return
        if not sent:
            logger.warning("could not send %s to %s", mission.task_id, drone_id)


def _with_our_mission_state(state: DroneState) -> DroneState:
    """
    The same state with this module's ``MissionState``. A manager imported as
    ``groundside_manager`` (as the task scheduler does) instead of
    ``src.groundside_manager`` has its own copy of the enum, whose members
    never equal ours.
    """

    return replace(state, mission_state=MissionState(state.mission_state.value))


def _distance_3d_m(position: Coordinate | None, target: Coordinate) -> float:
    """
    Straight-line metres to the target; infinite with no position, which is
    never progress.
    """

    if position is None:
        return math.inf
    east_m, north_m = coordinate_to_enu(target, position)
    return math.sqrt(east_m**2 + north_m**2 + (position.alt - target.alt) ** 2)
