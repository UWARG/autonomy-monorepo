"""
Runs one survey from a boundary polygon to a covered map.

PLANNING -> SURVEYING -> (RESHOOTING ->)* COMPLETE, or ABORTED from any
state that is not final.
"""

from __future__ import annotations

import logging
import math
import threading
import time
import uuid
from collections.abc import Callable, Iterable, Mapping
from collections.abc import Set as AbstractSet
from dataclasses import replace

import numpy as np
from shapely.geometry import Polygon
from utils.src.coordinates import (
    anchor_for_boundary,
    boundary_to_enu,
    coordinate_to_enu,
)
from utils.src.types import Coordinate

from src.drone_task_scheduler.mission import Mission
from src.groundside_manager.groundside_manager import DroneState
from src.image_stitcher.message import ImageMessage

from .coverage import CoverageMap
from .dispatch import (
    DEFAULT_ACK_DEADLINE_S,
    DEFAULT_ACK_TIMEOUT_S,
    DEFAULT_DROPOUT_AFTER_S,
    DEFAULT_STALL_AFTER_S,
    DEFAULT_STALL_PROGRESS_M,
    BenchReason,
    DroneManagerLike,
    RouteDispatcher,
)
from .footprint import photo_footprint
from .planning import PlanningError, plan_routes
from .progress import DroneActivity, DroneProgress, SurveyProgress, SurveyState
from .request import SurveyRequest, validate_request
from .reshoot import plan_reshoot

logger = logging.getLogger(__name__)

# Photos and stitcher rejections arrive after ARRIVED, and the stitcher holds
# its first photos back, so wait at least this long before calling a spot a gap.
DEFAULT_SETTLE_S = 5.0
# With stitcher_clusters, the wait also lasts until the stitcher has placed or
# rejected every photo, but never longer than this, so a stalled stitcher
# can't hold the survey. An assumption until timed against real flights.
DEFAULT_MAX_SETTLE_S = 60.0

# (drone_id, image_id, reason), the shape of ``ImageStitcher.rejections``.
Rejection = tuple[str, str, str]
# (drone_id, image_id) -> cluster, the shape of ``ImageStitcher.photo_clusters()``.
PhotoClusters = Mapping[tuple[str, str], int]
# Takes the (drone_id, image_id) photos still unprocessed, the shape of
# ``ImageStitcher.place_held_photos``.
PlaceHeld = Callable[[AbstractSet[tuple[str, str]]], None]

# Queued photos keep only their metadata: coverage never reads the pixels.
_NO_PIXELS = np.empty((0, 0, 3), dtype=np.uint8)


def _no_rejections() -> list[Rejection]:
    return []


class SurveyExecutive:
    """
    Plans the survey, flies each drone's route in order, tracks coverage from
    the photos, and reshoots gaps until none is left or the rounds run out.

    ``stitcher_rejections`` returns every photo the stitcher has rejected so
    far (e.g. ``lambda: stitcher.rejections``); those photos never count as
    coverage. ``stitcher_clusters`` (e.g. ``stitcher.photo_clusters``) says
    where the stitcher placed each photo; when given, only photos in the
    cluster covering the most area count, so photos the stitcher couldn't
    join to the main map are reshot. Without it every accepted photo counts.
    Feeding photos to the stitcher is the caller's job.

    ``stitcher_place_held`` (e.g. ``stitcher.place_held_photos``) tells the
    stitcher that no more photos are coming this round. It holds its first
    photos until a third arrives, so without this a survey of one or two
    photos waits out ``max_settle_s`` and counts none of them. It isn't asked
    while a photo off the survey area is waiting, unless no reshoot is left.

    A flown round settles for at least ``settle_s``. With
    ``stitcher_clusters`` it also waits until the stitcher has placed or
    rejected every named photo received, for up to ``max_settle_s``; photos
    still unprocessed then count as gaps.

    ``tick`` does all the work and is meant to run on one thread (see
    ``SurveyRunner``). ``on_photo`` may be called from any thread; the other
    methods are safe to call from any thread too, but wait for a running
    tick, which includes the manager's command sends and placing the
    stitcher's held photos. A manager whose sync send blocks for long would
    also delay ``progress`` and ``abort``. An abort still takes effect at
    once: the waiting tick sends nothing more.

    If gaps remain after ``max_reshoot_rounds``, the survey still ends
    COMPLETE, with ``fully_covered`` False and the gaps counted in progress.
    If no drone is left, it waits until one rejoins or the operator aborts.
    A drone that drops out, stalls or never takes its task keeps the leg it
    was flying, so no other drone is sent there in that round (see
    ``RouteDispatcher``).

    Photos are matched to stitcher rejections by (drone_id, image_id), the
    way the stitcher names them, so a photo with no ``image_id`` never
    counts as coverage. Photos sent before ``start`` or after the end are
    dropped; one that arrives while a round is being closed keeps it open.

    Task IDs carry ``run_id`` (random unless given), so a rerun of the same
    survey never matches a drone still reporting a task from an earlier run.
    """

    def __init__(
        self,
        request: SurveyRequest,
        manager: DroneManagerLike,
        stitcher_rejections: Callable[[], Iterable[Rejection]] = _no_rejections,
        stitcher_clusters: Callable[[], PhotoClusters] | None = None,
        stitcher_place_held: PlaceHeld | None = None,
        clock: Callable[[], float] = time.monotonic,
        settle_s: float = DEFAULT_SETTLE_S,
        max_settle_s: float = DEFAULT_MAX_SETTLE_S,
        ack_timeout_s: float = DEFAULT_ACK_TIMEOUT_S,
        dropout_after_s: float = DEFAULT_DROPOUT_AFTER_S,
        stall_after_s: float = DEFAULT_STALL_AFTER_S,
        stall_progress_m: float = DEFAULT_STALL_PROGRESS_M,
        ack_deadline_s: float = DEFAULT_ACK_DEADLINE_S,
        run_id: str | None = None,
    ) -> None:
        if not (math.isfinite(settle_s) and settle_s >= 0.0):
            raise ValueError("settle_s must be non-negative and finite")
        if not (math.isfinite(max_settle_s) and max_settle_s >= settle_s):
            raise ValueError("max_settle_s must be finite and at least settle_s")
        if run_id is not None and not run_id.strip():
            raise ValueError("run_id must not be blank")
        self._run_id = uuid.uuid4().hex[:8] if run_id is None else run_id
        self._request = request
        self._manager = manager
        self._stitcher_rejections = stitcher_rejections
        self._stitcher_clusters = stitcher_clusters
        self._stitcher_place_held = stitcher_place_held
        self._clock = clock
        self._settle_s = settle_s
        self._max_settle_s = max_settle_s
        self._dispatcher = RouteDispatcher(
            manager,
            clock,
            ack_timeout_s=ack_timeout_s,
            dropout_after_s=dropout_after_s,
            stall_after_s=stall_after_s,
            stall_progress_m=stall_progress_m,
            ack_deadline_s=ack_deadline_s,
            cancelled=lambda: self._abort_requested is not None,
        )
        # Guards everything but the photo inbox, so progress() never sees a
        # half-done tick.
        self._lock = threading.RLock()
        self._inbox_lock = threading.Lock()
        self._inbox: list[ImageMessage] = []
        # Open only while the survey runs: before start and after the end
        # nothing would ever read it.
        self._inbox_closed = True

        self._state = SurveyState.PLANNING
        self._abort_reason: str | None = None
        # Set without the lock, so a tick that holds it sees the abort.
        self._abort_requested: str | None = None
        self._round_index = 0
        self._missions_total = 0
        self._round_done_at: float | None = None
        self._anchor: Coordinate | None = None
        self._coverage: CoverageMap | None = None
        self._unnamed_photos = 0
        # Photo keys are (drone_id, image_id) tuples: image IDs are file
        # names, and two drones can use the same ones.
        self._received_keys: set[tuple[str, str]] = set()
        self._rejected_keys: set[tuple[str, str]] = set()
        # Latest read of stitcher_clusters; stays empty without one.
        self._placed: dict[tuple[str, str], int] = {}
        self._gaps_remaining: int | None = None
        self._gaps_unplanned = 0
        self._fully_covered = False

    @property
    def run_id(self) -> str:
        return self._run_id

    @property
    def state(self) -> SurveyState:
        with self._lock:
            return self._state

    def start(self) -> None:
        """
        Validates the request against the connected drones, plans round 0 and
        starts dispatching.

        Raises ``ValueError`` or ``PlanningError`` on bad input, after moving
        to ABORTED with the reason, before any command is sent.
        """

        with self._lock:
            if self._state is not SurveyState.PLANNING:
                raise RuntimeError(f"survey already {self._state.value}")
            drones = self._connected_drones()
            try:
                validate_request(self._request, drones)
                self._anchor = anchor_for_boundary(self._request.boundary)
                self._coverage = CoverageMap(
                    Polygon(boundary_to_enu(self._anchor, self._request.boundary))
                )
                routes = plan_routes(
                    self._request, drones, round_index=0, run_id=self._run_id
                )
            except (ValueError, PlanningError) as error:
                self._abort_locked(f"refused to start: {error}")
                raise
            self._load(routes)
            self._state = SurveyState.SURVEYING
            with self._inbox_lock:
                self._inbox_closed = False
            logger.info(
                "survey %s: %d missions for %d drones",
                self._request.survey_id,
                self._missions_total,
                len(drones),
            )

    def on_photo(self, message: ImageMessage) -> None:
        """
        Queues a photo's metadata for the next tick. Safe from any thread.
        Photos sent before ``start`` or once the survey is final are dropped.
        """

        # Only the inbox lock, so a long tick can't block the photo source.
        with self._inbox_lock:
            if not self._inbox_closed:
                self._inbox.append(replace(message, img=_NO_PIXELS))

    def tick(self) -> None:
        """
        Takes in photos and rejections, advances dispatch, and moves to the
        next round or state when the current round is done and settled.
        """

        with self._lock:
            if self._state not in (SurveyState.SURVEYING, SurveyState.RESHOOTING):
                return
            self._take_stitcher_results()
            self._dispatcher.tick()
            if self._abort_requested is not None:
                self._abort_locked(self._abort_requested)
                return
            if not self._dispatcher.is_done():
                self._round_done_at = None
                return
            now = self._clock()
            if self._round_done_at is None:
                self._round_done_at = now
            waited_s = now - self._round_done_at
            if waited_s >= self._settle_s:
                # Anything that arrived during this tick still counts.
                self._take_stitcher_results()
                self._place_held()
                pending = len(self._pending_keys())
                if pending and waited_s < self._max_settle_s:
                    return  # the stitcher is still catching up
                if pending:
                    logger.warning(
                        "round %d: stitcher still has %d photos after %.0f s;"
                        " counting them as gaps",
                        self._round_index,
                        pending,
                        waited_s,
                    )
                self._finish_round()

    def abort(self, reason: str = "operator abort") -> None:
        """
        Stops the survey: no more commands are sent, not even by a tick that
        is waiting on a send right now. No effect once final.
        """

        if self._abort_requested is None:
            self._abort_requested = reason
        with self._lock:
            self._abort_locked(self._abort_requested)

    def progress(self) -> SurveyProgress:
        with self._lock:
            completed = self._dispatcher.completed()
            done_by: dict[str, int] = {}
            for drone_id, _ in completed:
                done_by[drone_id] = done_by.get(drone_id, 0) + 1
            benched = self._dispatcher.benched()
            drones = []
            for drone_id in self._dispatcher.drone_ids():
                in_flight = self._dispatcher.in_flight(drone_id)
                reason = benched.get(drone_id)
                if reason is BenchReason.LOST_LINK:
                    activity = DroneActivity.DROPPED
                elif reason is not None:
                    activity = DroneActivity.QUARANTINED
                elif in_flight is not None:
                    activity = DroneActivity.FLYING
                else:
                    activity = DroneActivity.IDLE
                drones.append(
                    DroneProgress(
                        drone_id=drone_id,
                        activity=activity,
                        in_flight_task_id=None if in_flight is None else in_flight.task_id,
                        missions_done=done_by.get(drone_id, 0),
                        missions_remaining=len(self._dispatcher.remaining(drone_id)),
                        bench_reason=None if reason is None else reason.value,
                    )
                )
            covered = 0.0 if self._coverage is None else self._coverage.covered_fraction()
            return SurveyProgress(
                survey_id=self._request.survey_id,
                state=self._state,
                round_index=self._round_index,
                percent_covered=100.0 * covered,
                fully_covered=self._fully_covered,
                # A photo sent twice under the same key counts once.
                photos_received=len(self._received_keys) + self._unnamed_photos,
                # Only photos this survey received: the stitcher may hold others.
                photos_rejected=len(self._rejected_keys & self._received_keys),
                photos_pending=len(self._pending_keys()),
                missions_done=len(completed),
                missions_total=self._missions_total,
                missions_unassigned=len(self._dispatcher.unassigned()),
                gaps_remaining=self._gaps_remaining,
                gaps_unplanned=self._gaps_unplanned,
                abort_reason=self._abort_reason,
                drones=drones,
            )

    def _abort_locked(self, reason: str) -> None:
        if self._state.is_final:
            return
        logger.warning("survey %s aborted: %s", self._request.survey_id, reason)
        self._state = SurveyState.ABORTED
        self._abort_reason = reason
        self._close_inbox()

    def _connected_drones(self) -> list[DroneState]:
        return [d for d in self._manager.get_all_drones().values() if d.connected]

    def _load(self, routes: dict[str, list[Mission]]) -> None:
        self._dispatcher.load(routes)
        self._missions_total += sum(len(route) for route in routes.values())
        self._round_done_at = None

    def _close_inbox(self) -> None:
        with self._inbox_lock:
            self._inbox_closed = True
            self._inbox = []

    def _take_inbox(self) -> list[ImageMessage]:
        with self._inbox_lock:
            photos, self._inbox = self._inbox, []
        return photos

    def _take_photos(self) -> None:
        assert self._coverage is not None and self._anchor is not None
        for message in self._take_inbox():
            if not message.image_id:
                # A rejection can't be matched to it, so it counts as
                # received but never as coverage.
                self._unnamed_photos += 1
                logger.info("photo from %s has no image_id", message.drone_id)
                continue
            # A tuple, not a joined string: "a/b" + "c" must differ from "a" + "b/c".
            key = (message.drone_id, message.image_id)
            self._received_keys.add(key)
            if not message.has_valid_position():
                # One bad GPS tag must not take down the survey.
                logger.info("photo %s has no usable GPS", key)
                continue
            east_m, north_m = coordinate_to_enu(
                self._anchor, Coordinate(message.lat, message.lon, message.alt)
            )
            footprint = photo_footprint(
                east_m,
                north_m,
                message.alt,
                message.roll_deg,
                message.pitch_deg,
                message.yaw_deg,
                self._request.camera,
                max_gsd_m=self._request.max_gsd_m,
            )
            if footprint is None:
                # No GPS, no attitude, or looking at the horizon: no coverage.
                logger.info("photo %s covers no ground", key)
                continue
            self._coverage.add_photo(key, footprint)

    def _pending_keys(self) -> set[tuple[str, str]]:
        """
        Photos received but neither placed nor rejected by the stitcher yet.
        Always empty without ``stitcher_clusters``: nothing says it's done.
        """

        if self._stitcher_clusters is None:
            return set()
        return self._received_keys - self._placed.keys() - self._rejected_keys

    def _take_stitcher_results(self) -> None:
        self._take_photos()
        self._take_rejections()
        self._take_clusters()

    def _place_held(self) -> None:
        """
        Asks the stitcher to place the photos it is still holding back.

        Not if one is off the survey area and a reshoot can still follow: its
        GPS is probably wrong, and placed first it would make the stitcher
        reject the good photos after it. Held, it is outvoted once two good
        ones arrive, at the cost of waiting out ``max_settle_s`` each round.
        """

        assert self._coverage is not None
        pending = self._pending_keys()
        if self._stitcher_place_held is None or not pending:
            return
        last_round = self._round_index >= self._request.max_reshoot_rounds
        if last_round or not any(self._coverage.is_off_area(key) for key in pending):
            self._stitcher_place_held(pending)
            self._take_stitcher_results()

    def _take_clusters(self) -> None:
        assert self._coverage is not None
        if self._stitcher_clusters is None:
            return
        self._placed = dict(self._stitcher_clusters())
        self._coverage.set_clusters(self._placed)

    def _take_rejections(self) -> None:
        assert self._coverage is not None
        for drone_id, image_id, _ in self._stitcher_rejections():
            key = (drone_id, image_id)
            if key not in self._rejected_keys:
                self._rejected_keys.add(key)
                self._coverage.mark_rejected(key)

    def _finish_round(self) -> None:
        """
        The round is flown and settled: finish, or plan the next reshoot.
        Does neither if a photo came in meanwhile; the next tick takes it in
        and judges the round again.
        """

        assert self._coverage is not None and self._anchor is not None
        gaps = self._coverage.gaps(self._request.min_gap_area_m2)
        self._gaps_remaining = len(gaps)
        if not gaps:
            self._complete(fully_covered=True)
            return
        if self._round_index >= self._request.max_reshoot_rounds:
            self._complete()
            return

        benched = self._dispatcher.benched()
        drones = [d for d in self._connected_drones() if d.drone_id not in benched]
        if not drones:
            return  # wait for a drone to come back, or for an abort
        next_round = self._round_index + 1
        routes, unplanned = plan_reshoot(
            self._request, gaps, self._anchor, drones, next_round, run_id=self._run_id
        )
        self._gaps_unplanned = len(unplanned)
        if unplanned:
            logger.warning(
                "round %d: planner rejected %d of %d gaps",
                next_round,
                len(unplanned),
                len(gaps),
            )
        if not any(routes.values()):
            # Nothing the planner can fly: another round would plan the same.
            self._complete()
            return
        with self._inbox_lock:
            if self._inbox:
                return  # it may cover a gap this reshoot would fly
        self._round_index = next_round
        self._load(routes)
        self._state = SurveyState.RESHOOTING
        logger.info(
            "round %d: reshooting %d gaps with %d missions",
            next_round,
            len(gaps) - len(unplanned),
            sum(len(route) for route in routes.values()),
        )

    def _complete(self, fully_covered: bool = False) -> None:
        if self._abort_requested is not None:
            # Requested during this tick, e.g. while held photos were placed.
            self._abort_locked(self._abort_requested)
            return
        # Checked and closed under one lock, so no photo slips in between.
        with self._inbox_lock:
            if self._inbox:
                return
            self._inbox_closed = True
        self._fully_covered = fully_covered
        self._state = SurveyState.COMPLETE
        logger.info(
            "survey %s complete: %.1f%% covered, %d gaps left",
            self._request.survey_id,
            100.0 * self._coverage.covered_fraction() if self._coverage else 0.0,
            self._gaps_remaining,
        )


class SurveyRunner:
    """
    Calls ``executive.tick()`` at a fixed rate on its own thread until the
    survey is final or ``stop()`` is called. An error in a tick aborts the
    survey rather than leaving drones half-commanded, and so does ``stop()``:
    nothing would tick it afterwards. The thread is a daemon, so a runner
    that is never stopped can't keep the process alive.
    """

    def __init__(self, executive: SurveyExecutive, rate_hz: float = 2.0) -> None:
        if not (math.isfinite(rate_hz) and rate_hz > 0.0):
            raise ValueError("rate_hz must be positive and finite")
        self._executive = executive
        self._period_s = 1.0 / rate_hz
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("runner already started")
        if self._executive.state is SurveyState.PLANNING:
            # It would tick a survey that never starts, forever.
            raise RuntimeError("start the survey before the runner")
        self._thread = threading.Thread(
            target=self._run, name="survey-executive", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        """
        Stops ticking and aborts the survey if it is not already final.
        """

        self._executive.abort("runner stopped")
        self._stop.set()
        if self._thread is not None:
            self._thread.join()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._executive.tick()
            except Exception as error:
                logger.exception("survey tick failed")
                self._executive.abort(f"internal error: {error}")
            if self._executive.state.is_final:
                return
            self._stop.wait(self._period_s)
