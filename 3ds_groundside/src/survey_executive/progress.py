"""
Survey state and progress, as plain data for the dashboard (#213).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Any


class SurveyState(Enum):
    """
    Where a survey is. COMPLETE and ABORTED are final.
    """

    PLANNING = "PLANNING"
    SURVEYING = "SURVEYING"
    RESHOOTING = "RESHOOTING"
    COMPLETE = "COMPLETE"
    ABORTED = "ABORTED"

    @property
    def is_final(self) -> bool:
        return self in (SurveyState.COMPLETE, SurveyState.ABORTED)


class DroneActivity(Enum):
    """
    What one drone is doing in the survey.
    """

    FLYING = "FLYING"  # has a mission in flight
    IDLE = "IDLE"  # nothing in flight, waiting or finished
    DROPPED = "DROPPED"  # stopped reporting; its queued missions went to others
    QUARANTINED = "QUARANTINED"  # stuck, busy or not taking commands; queue went to others


@dataclass(frozen=True)
class DroneProgress:
    drone_id: str
    activity: DroneActivity
    in_flight_task_id: str | None
    missions_done: int
    missions_remaining: int
    # Why a DROPPED or QUARANTINED drone gets no new work. Its in-flight
    # task stays with it until it reports ARRIVED or IDLE.
    bench_reason: str | None = None


@dataclass(frozen=True)
class SurveyProgress:
    """
    A snapshot of one survey. ``percent_covered`` counts only accepted
    photos; ``fully_covered`` means no gap above the minimum area is left.
    """

    survey_id: str
    state: SurveyState
    round_index: int
    percent_covered: float
    fully_covered: bool
    photos_received: int
    photos_rejected: int
    missions_done: int
    missions_total: int
    missions_unassigned: int
    # None until the first round is flown and checked for gaps.
    gaps_remaining: int | None
    gaps_unplanned: int = 0  # gaps the planner refused in the last reshoot
    # Received photos the stitcher hasn't placed or rejected yet (always 0
    # without stitcher_clusters). A flown round waits on these.
    photos_pending: int = 0
    abort_reason: str | None = None
    drones: list[DroneProgress] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        """
        JSON-ready dict: enums become their string values.
        """

        data = asdict(self)
        data["state"] = self.state.value
        for drone in data["drones"]:
            drone["activity"] = drone["activity"].value
        return data
