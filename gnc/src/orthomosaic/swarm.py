"""Divide an orthomosaic sweep among drones surveying the same area."""

from __future__ import annotations

import math
from dataclasses import replace
from functools import cache
from itertools import pairwise

from shapely.errors import ShapelyError

from utils.src.coordinates import coordinate_to_enu, rotate_point
from utils.src.types import Coordinate

from .models import DroneSpec, ScanRequest
from .pathing import _feasible_end, _plan_sweep, _usable_distance, plan_orthomosaic_path
from .sweep import CapturePass


def plan_swarm_orthomosaic(
    request: ScanRequest, drones: list[DroneSpec]
) -> tuple[bool, dict[str, list[Coordinate]] | None]:
    """Assign contiguous groups of survey passes to drones.

    `request` supplies the survey boundary and camera settings. The `drones`
    list supplies unique non-blank IDs and optional round-trip distance budgets.
    A budget requires a start and is reduced by the reserve fraction.

    Return: `(True, setpoints_by_id)` with ordered GPS photo setpoints at the
    derived survey altitude in metres, or `(False, None)` on invalid input or
    infeasible coverage. A drone without an assigned pass gets an empty list.
    """

    drone_ids = {drone.drone_id for drone in drones}
    if (
        not drones
        or len(drone_ids) != len(drones)
        or any(not name.strip() for name in drone_ids)
    ):
        return False, None
    try:
        if len(drones) == 1:
            drone = drones[0]
            plan = plan_orthomosaic_path(request, drone)
            return True, {drone.drone_id: plan.capture_waypoints}

        budgets = {drone.drone_id: _usable_distance(drone) for drone in drones}
        survey = _plan_sweep(replace(request, start=None))
        passes = [
            sweep_pass for cell in survey.cells for sweep_pass in cell.capture_passes
        ]
        starts = {
            drone.drone_id: rotate_point(
                coordinate_to_enu(survey.anchor, drone.start),
                -math.radians(survey.angle_deg),
            )
            for drone in drones
            if drone.start is not None
        }
        assignments = _assign_segments(
            drone_ids, starts, _partition_passes(passes, len(drones)), passes
        )
        if any(budget is not None for budget in budgets.values()):
            penalty = survey.turn_penalty_m
            if not math.isfinite(penalty) or penalty < 0:
                return False, None
            assignments = _fit_budgets(
                passes, assignments, starts, budgets, penalty, drone_ids
            )
            if assignments is None:
                return False, None

        routes = {drone.drone_id: [] for drone in drones}
        for drone_id, (first, last, reverse) in assignments.items():
            points = [
                point
                for sweep_pass in passes[first:last]
                for point in sweep_pass.capture_waypoints
            ]
            routes[drone_id] = survey.to_coordinates(
                points[::-1] if reverse else points
            )
        return True, routes
    except (ShapelyError, ValueError, OverflowError):
        return False, None


def _partition_passes(
    passes: list[CapturePass], drone_count: int
) -> list[tuple[int, int]]:
    """Balance straight-line distance across nonempty groups of whole passes."""

    if len(passes) <= drone_count:
        return [(index, index + 1) for index in range(len(passes))]

    lengths = [sweep_pass.straight_length_m for sweep_pass in passes]
    lower = max(lengths)
    upper = sum(lengths)
    # A capacity is feasible if filling each group before opening the next fits.
    while upper - lower > 1e-9 * max(1.0, upper):
        capacity = (lower + upper) / 2.0
        if _groups_needed(lengths, capacity) <= drone_count:
            upper = capacity
        else:
            lower = capacity

    cuts = [0]
    distance = 0.0
    for index, length in enumerate(lengths):
        reserve_last_passes = len(passes) - index == drone_count - len(cuts)
        if index > cuts[-1] and (distance + length > upper or reserve_last_passes):
            cuts.append(index)
            distance = 0.0
        distance += length
    cuts.append(len(passes))
    return list(pairwise(cuts))


def _groups_needed(lengths: list[float], capacity: float) -> int:
    groups = 1
    distance = 0.0
    for length in lengths:
        if distance + length > capacity:
            groups += 1
            distance = 0.0
        distance += length
    return groups


def _assign_segments(
    drone_ids: set[str],
    starts: dict[str, tuple[float, float]],
    segments: list[tuple[int, int]],
    passes: list[CapturePass],
) -> dict[str, tuple[int, int, bool]]:
    assignments = {}
    candidates: list[tuple[float, str, int, bool]] = []
    for drone_id, start in starts.items():
        for index, (first, last) in enumerate(segments):
            entry_distance = math.dist(start, passes[first].capture_waypoints[0])
            exit_distance = math.dist(start, passes[last - 1].capture_waypoints[-1])
            candidates.append(
                (
                    min(entry_distance, exit_distance),
                    drone_id,
                    index,
                    exit_distance < entry_distance,
                )
            )

    used: set[int] = set()
    for _, drone_id, index, reverse in sorted(candidates):
        if drone_id not in assignments and index not in used:
            assignments[drone_id] = (*segments[index], reverse)
            used.add(index)

    remaining = (segment for index, segment in enumerate(segments) if index not in used)
    for drone_id, segment in zip(sorted(drone_ids - assignments.keys()), remaining):
        assignments[drone_id] = (*segment, False)
    return assignments


def _fit_budgets(
    passes: list[CapturePass],
    assignments: dict[str, tuple[int, int, bool]],
    starts: dict[str, tuple[float, float]],
    budgets: dict[str, float | None],
    penalty: float,
    drone_ids: set[str],
) -> dict[str, tuple[int, int, bool]] | None:
    """Keep a feasible balanced assignment, or find a feasible ordering of drones."""

    def feasible_end(drone_id: str, first: int, limit: int) -> int:
        return _feasible_end(
            passes, first, limit, starts.get(drone_id), budgets.get(drone_id), penalty
        )

    if all(
        feasible_end(name, first, last) == last
        for name, (first, last, _) in assignments.items()
    ):
        return assignments

    @cache
    def search(
        first: int, remaining: tuple[str, ...]
    ) -> tuple[tuple[str, int, int], ...] | None:
        if first == len(passes):
            return ()
        for name in remaining:
            # For a fixed drone order the longest feasible prefix suffices.
            # Removing leading passes from the next route can only shorten it.
            last = feasible_end(name, first, len(passes))
            if last > first:
                suffix = search(
                    last, tuple(other for other in remaining if other != name)
                )
                if suffix is not None:
                    return ((name, first, last), *suffix)
        return None

    order = search(0, tuple(sorted(drone_ids)))
    if order is None:
        return None
    result = {}
    for name, first, last in order:
        home = starts.get(name)
        reverse = home is not None and (
            math.dist(home, passes[last - 1].end) < math.dist(home, passes[first].start)
        )
        result[name] = (first, last, reverse)
    return result
