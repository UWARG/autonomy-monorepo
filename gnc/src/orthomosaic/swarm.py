"""Divide an orthomosaic sweep among drones surveying the same area."""

from __future__ import annotations

import math
from dataclasses import replace

from shapely.errors import ShapelyError

from utils.src.coordinates import coordinate_to_enu, rotate_point
from utils.src.types import Coordinate

from .models import DroneSpec, ScanRequest
from .pathing import _plan_sweep, plan_orthomosaic_path
from .sweep import CapturePass, default_turn_penalty_m


def plan_swarm_orthomosaic(
    request: ScanRequest, drones: list[DroneSpec]
) -> tuple[bool, dict[str, list[Coordinate]] | None]:
    """Assign contiguous groups of survey passes to drones.

    `request` supplies the survey boundary and camera settings. The `drones`
    list supplies the fleet size, unique non-blank IDs, and optional starts.
    With one drone, `request.start` is used when that drone has no start. With
    several drones, `request.start` is ignored and only per-drone starts are used.

    Return: `(True, setpoints_by_id)` with ordered GPS photo setpoints at the
    derived survey altitude in metres, or `(False, None)` on invalid input or
    failed sweep generation. A drone without an assigned pass gets an empty list.
    """

    drone_ids = {drone.drone_id for drone in drones}
    if (
        not drones
        or len(drone_ids) != len(drones)
        or any(not name.strip() for name in drone_ids)
    ):
        return False, None
    if any(
        drone.start is not None and not _is_valid_coordinate(drone.start)
        for drone in drones
    ):
        return False, None
    if any(not _is_valid_coordinate(point) for point in request.boundary):
        return False, None
    if request.start is not None and not _is_valid_coordinate(request.start):
        return False, None

    try:
        if len(drones) == 1:
            drone = drones[0]
            start = drone.start if drone.start is not None else request.start
            plan = plan_orthomosaic_path(replace(request, start=start))
            return True, {drone.drone_id: plan.capture_waypoints}

        survey = _plan_sweep(replace(request, start=None))
        passes = [
            sweep_pass for cell in survey.cells for sweep_pass in cell.capture_passes
        ]
        turn_penalty_m = (
            request.turn_penalty_m
            if request.turn_penalty_m is not None
            else default_turn_penalty_m(survey.params.line_spacing_m)
        )
        segments = _partition_passes(passes, len(drones), turn_penalty_m)
        starts = {
            drone.drone_id: rotate_point(
                coordinate_to_enu(survey.anchor, drone.start),
                -math.radians(survey.angle_deg),
            )
            for drone in drones
            if drone.start is not None
        }
        assignments = _assign_segments(
            [drone.drone_id for drone in drones], starts, segments
        )
        return True, {
            drone_id: survey.to_coordinates(points)
            for drone_id, points in assignments.items()
        }
    except (ShapelyError, ValueError, OverflowError):
        return False, None


def _is_valid_coordinate(coordinate: Coordinate) -> bool:
    """Return whether a coordinate has a finite in-range latitude and longitude."""

    return (
        math.isfinite(coordinate.lat)
        and math.isfinite(coordinate.lon)
        and -90.0 <= coordinate.lat <= 90.0
        and -180.0 <= coordinate.lon <= 180.0
    )


def _partition_passes(
    passes: list[CapturePass], drone_count: int, turn_penalty_m: float
) -> list[list[tuple[float, float]]]:
    """Balance route cost across nonempty groups of whole passes.

    A group's cost is its pass lengths plus, between consecutive passes, the
    connecting leg and one turn penalty.
    """

    if len(passes) <= drone_count:
        return [sweep_pass.capture_waypoints for sweep_pass in passes]

    lengths = [sweep_pass.straight_length_m for sweep_pass in passes]
    joins = [0.0] + [
        _join_cost(previous, current, turn_penalty_m)
        for previous, current in zip(passes, passes[1:])
    ]
    lower = max(lengths)
    upper = sum(lengths) + sum(joins)
    # A capacity is feasible if filling each group before opening the next fits.
    while upper - lower > 1e-9 * max(1.0, upper):
        capacity = (lower + upper) / 2.0
        if _groups_needed(lengths, joins, capacity) <= drone_count:
            upper = capacity
        else:
            lower = capacity

    cuts = [0]
    cost = lengths[0]
    for index in range(1, len(passes)):
        reserve_last_passes = len(passes) - index == drone_count - len(cuts)
        continued = cost + joins[index] + lengths[index]
        if continued > upper or reserve_last_passes:
            cuts.append(index)
            cost = lengths[index]
        else:
            cost = continued
    cuts.append(len(passes))
    return [
        [
            point
            for sweep_pass in passes[first:last]
            for point in sweep_pass.capture_waypoints
        ]
        for first, last in zip(cuts, cuts[1:])
    ]


def _join_cost(
    previous: CapturePass, current: CapturePass, turn_penalty_m: float
) -> float:
    """Return the connecting leg plus one turn penalty between two passes."""

    if not previous.capture_waypoints or not current.capture_waypoints:
        return turn_penalty_m
    return (
        math.dist(previous.capture_waypoints[-1], current.capture_waypoints[0])
        + turn_penalty_m
    )


def _groups_needed(lengths: list[float], joins: list[float], capacity: float) -> int:
    groups = 1
    cost = lengths[0]
    for index in range(1, len(lengths)):
        continued = cost + joins[index] + lengths[index]
        if continued > capacity:
            groups += 1
            cost = lengths[index]
        else:
            cost = continued
    return groups


def _assign_segments(
    drone_ids: list[str],
    starts: dict[str, tuple[float, float]],
    segments: list[list[tuple[float, float]]],
) -> dict[str, list[tuple[float, float]]]:
    """Give drones with known starts the segments that minimise total entry distance.

    Each segment may be entered from either end. Remaining segments go to the
    other drones in ID order.
    """

    assignments: dict[str, list[tuple[float, float]]] = {
        drone_id: [] for drone_id in drone_ids
    }
    known = [drone_id for drone_id in drone_ids if drone_id in starts]
    costs = [
        [
            min(
                math.dist(starts[drone_id], segment[0]),
                math.dist(starts[drone_id], segment[-1]),
            )
            for segment in segments
        ]
        for drone_id in known
    ]

    used: set[int] = set()
    for row, index in _min_cost_assignment(costs):
        start = starts[known[row]]
        segment = segments[index]
        reverse = math.dist(start, segment[-1]) < math.dist(start, segment[0])
        assignments[known[row]] = segment[::-1] if reverse else segment
        used.add(index)

    remaining = (segment for index, segment in enumerate(segments) if index not in used)
    idle_drones = sorted(
        drone_id for drone_id in assignments if not assignments[drone_id]
    )
    for drone_id, segment in zip(idle_drones, remaining):
        assignments[drone_id] = segment
    return assignments


def _min_cost_assignment(costs: list[list[float]]) -> list[tuple[int, int]]:
    """Match rows to columns, one-to-one, with the minimum total cost.

    Every row is matched when there are at least as many columns as rows,
    otherwise every column is. Uses the Hungarian algorithm, O(rows^2 * columns).
    """

    if not costs or not costs[0]:
        return []
    if len(costs) > len(costs[0]):
        transposed = [list(column) for column in zip(*costs)]
        return sorted((row, col) for col, row in _min_cost_assignment(transposed))

    rows, cols = len(costs), len(costs[0])
    row_potential = [0.0] * (rows + 1)
    col_potential = [0.0] * (cols + 1)
    matched_row = [0] * (cols + 1)
    previous_col = [0] * (cols + 1)
    for row in range(1, rows + 1):
        matched_row[0] = row
        col = 0
        slack = [math.inf] * (cols + 1)
        visited = [False] * (cols + 1)
        while matched_row[col] != 0:
            visited[col] = True
            current_row = matched_row[col]
            delta = math.inf
            next_col = 0
            for candidate in range(1, cols + 1):
                if visited[candidate]:
                    continue
                reduced = (
                    costs[current_row - 1][candidate - 1]
                    - row_potential[current_row]
                    - col_potential[candidate]
                )
                if reduced < slack[candidate]:
                    slack[candidate] = reduced
                    previous_col[candidate] = col
                if slack[candidate] < delta:
                    delta = slack[candidate]
                    next_col = candidate
            for candidate in range(cols + 1):
                if visited[candidate]:
                    row_potential[matched_row[candidate]] += delta
                    col_potential[candidate] -= delta
                else:
                    slack[candidate] -= delta
            col = next_col
        while col != 0:
            prior = previous_col[col]
            matched_row[col] = matched_row[prior]
            col = prior
    return sorted(
        (matched_row[col] - 1, col - 1)
        for col in range(1, cols + 1)
        if matched_row[col] != 0
    )
