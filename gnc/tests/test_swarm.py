import random
from collections import Counter
from dataclasses import replace
from itertools import permutations

import pytest

from orthomosaic import (
    CameraSpec,
    DroneSpec,
    ScanRequest,
    plan_orthomosaic_path,
    plan_swarm_orthomosaic,
)
from orthomosaic.swarm import (
    _assign_segments,
    _min_cost_assignment,
    _partition_passes,
)
from orthomosaic.sweep import CapturePass
from utils.src.coordinates import enu_to_coordinate
from utils.src.types import Coordinate

ANCHOR = Coordinate(43.5, -80.5, 0.0)
CAMERA = CameraSpec(1280, 720, 1.396, 0.960)
RECTANGLE = [(0.0, 0.0), (200.0, 0.0), (200.0, 70.0), (0.0, 70.0)]
CONCAVE = [
    (0.0, 0.0),
    (200.0, 0.0),
    (200.0, 200.0),
    (140.0, 200.0),
    (140.0, 100.0),
    (60.0, 100.0),
    (60.0, 200.0),
    (0.0, 200.0),
]


def scan_request(points: list[tuple[float, float]]) -> ScanRequest:
    boundary = [enu_to_coordinate(ANCHOR, east, north) for east, north in points]
    return ScanRequest(boundary, CAMERA, target_gsd_m=0.03)


@pytest.mark.parametrize("points", [RECTANGLE, CONCAVE])
def test_unknown_starts_split_the_shared_sweep_in_id_order(
    points: list[tuple[float, float]],
) -> None:
    request = scan_request(points)
    expected = plan_orthomosaic_path(request).capture_waypoints

    success, setpoints = plan_swarm_orthomosaic(
        request, [DroneSpec("bravo"), DroneSpec("alpha")]
    )

    assert success
    assert setpoints is not None
    assert setpoints["alpha"] and setpoints["bravo"]
    assert setpoints["alpha"] + setpoints["bravo"] == expected


def test_known_start_gets_nearby_segment_in_reverse() -> None:
    request = scan_request(RECTANGLE)
    success, unassigned = plan_swarm_orthomosaic(
        request, [DroneSpec("alpha"), DroneSpec("bravo")]
    )
    assert success
    assert unassigned is not None

    known_start = unassigned["bravo"][-1]
    success, setpoints = plan_swarm_orthomosaic(
        request, [DroneSpec("alpha", known_start), DroneSpec("bravo")]
    )

    assert success
    assert setpoints == {
        "alpha": unassigned["bravo"][::-1],
        "bravo": unassigned["alpha"],
    }


def test_one_drone_matches_the_existing_planner() -> None:
    request = scan_request(CONCAVE)
    start = request.boundary[-1]
    expected = plan_orthomosaic_path(replace(request, start=start)).capture_waypoints

    assert plan_swarm_orthomosaic(request, [DroneSpec("solo", start)]) == (
        True,
        {"solo": expected},
    )


def test_one_drone_falls_back_to_request_start() -> None:
    request = scan_request(CONCAVE)
    request = replace(request, start=request.boundary[-1])
    expected = plan_orthomosaic_path(request).capture_waypoints

    assert plan_swarm_orthomosaic(request, [DroneSpec("solo")]) == (
        True,
        {"solo": expected},
    )


def test_drone_start_overrides_request_start() -> None:
    request = scan_request(CONCAVE)
    drone_start = request.boundary[-1]
    request = replace(request, start=request.boundary[1])
    expected = plan_orthomosaic_path(
        replace(request, start=drone_start)
    ).capture_waypoints

    assert plan_swarm_orthomosaic(request, [DroneSpec("solo", drone_start)]) == (
        True,
        {"solo": expected},
    )


def test_multiple_drones_ignore_request_start() -> None:
    request = scan_request(RECTANGLE)
    drones = [DroneSpec("alpha"), DroneSpec("bravo")]

    assert plan_swarm_orthomosaic(
        replace(request, start=request.boundary[2]), drones
    ) == plan_swarm_orthomosaic(request, drones)


@pytest.mark.parametrize("drone_count", [1, 2])
def test_invalid_request_start_fails(drone_count: int) -> None:
    request = replace(
        scan_request(RECTANGLE), start=Coordinate(float("nan"), -80.5, 0.0)
    )
    drones = [DroneSpec(name) for name in ["alpha", "bravo"][:drone_count]]

    assert plan_swarm_orthomosaic(request, drones) == (False, None)


def test_extra_drones_get_empty_routes() -> None:
    request = scan_request([(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0)])
    expected = plan_orthomosaic_path(request).capture_waypoints
    drones = [
        DroneSpec("alpha"),
        DroneSpec("bravo", request.boundary[0]),
        DroneSpec("charlie"),
    ]

    assert plan_swarm_orthomosaic(request, drones) == (
        True,
        {"alpha": [], "bravo": expected, "charlie": []},
    )


def test_assignment_keeps_all_captures_with_multiple_known_starts() -> None:
    request = scan_request(CONCAVE)
    expected = plan_orthomosaic_path(request).capture_waypoints
    drones = [
        DroneSpec("alpha", request.boundary[0]),
        DroneSpec("bravo", request.boundary[2]),
        DroneSpec("charlie", request.boundary[-1]),
    ]

    success, setpoints = plan_swarm_orthomosaic(request, drones)

    assert success
    assert setpoints is not None
    assert all(setpoints[drone.drone_id] for drone in drones)
    assert Counter(point for route in setpoints.values() for point in route) == Counter(
        expected
    )


@pytest.mark.parametrize(
    "drones",
    [
        [],
        [DroneSpec(" ")],
        [DroneSpec("alpha"), DroneSpec("alpha")],
        [DroneSpec("alpha", Coordinate(float("nan"), -80.5, 0.0))],
    ],
)
def test_invalid_drone_specs_fail(drones: list[DroneSpec]) -> None:
    assert plan_swarm_orthomosaic(scan_request(RECTANGLE), drones) == (False, None)


def test_invalid_survey_fails() -> None:
    request = scan_request(RECTANGLE[:2])
    assert plan_swarm_orthomosaic(
        request, [DroneSpec("alpha"), DroneSpec("bravo")]
    ) == (
        False,
        None,
    )


@pytest.mark.parametrize(
    ("lat", "lon"),
    [
        (float("nan"), -80.5),
        (43.5, float("nan")),
        (float("inf"), -80.5),
        (43.5, float("-inf")),
        (91.0, -80.5),
        (43.5, -181.0),
    ],
)
@pytest.mark.parametrize("drone_count", [1, 2])
def test_invalid_boundary_coordinates_fail(
    lat: float, lon: float, drone_count: int
) -> None:
    request = scan_request(RECTANGLE)
    request = replace(
        request, boundary=[Coordinate(lat, lon, 0.0), *request.boundary[1:]]
    )
    drones = [DroneSpec(name) for name in ["alpha", "bravo"][:drone_count]]

    assert plan_swarm_orthomosaic(request, drones) == (False, None)


def test_partition_keeps_long_pass_intact() -> None:
    passes = [
        CapturePass([(float(index), 0.0)], length)
        for index, length in enumerate([1.0, 1.0, 1.0, 10.0])
    ]

    assert _partition_passes(passes, 2, 0.0) == [
        [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)],
        [(3.0, 0.0)],
    ]


def test_partition_counts_connecting_legs() -> None:
    points = [(0.0, 0.0), (100.0, 0.0), (100.0, 1.0), (100.0, 2.0)]
    passes = [CapturePass([point], 10.0) for point in points]

    assert _partition_passes(passes, 2, 0.0) == [points[:1], points[1:]]


@pytest.mark.parametrize(
    ("turn_penalty_m", "first_group_size"), [(0.0, 3), (10.0, 2)]
)
def test_partition_counts_turn_penalty(
    turn_penalty_m: float, first_group_size: int
) -> None:
    passes = [
        CapturePass([(0.0, 0.0)], length) for length in [10.0, 10.0, 10.0, 25.0]
    ]

    groups = _partition_passes(passes, 2, turn_penalty_m)

    assert [len(group) for group in groups] == [
        first_group_size,
        4 - first_group_size,
    ]


def test_assignment_beats_greedy_nearest_choice() -> None:
    starts = {"alpha": (0.0, 0.0), "bravo": (10.0, 0.0)}
    near, far = [(6.0, 0.0)], [(20.0, 0.0)]

    assert _assign_segments(["alpha", "bravo"], starts, [near, far]) == {
        "alpha": near,
        "bravo": far,
    }


def test_assignment_leaves_farthest_known_drone_idle() -> None:
    starts = {"alpha": (0.0, 0.0), "bravo": (50.0, 0.0), "charlie": (9.0, 0.0)}
    segments = [[(1.0, 0.0)], [(10.0, 0.0)]]

    assert _assign_segments(["alpha", "bravo", "charlie"], starts, segments) == {
        "alpha": segments[0],
        "bravo": [],
        "charlie": segments[1],
    }


def _brute_force_cost(costs: list[list[float]]) -> float:
    rows, cols = len(costs), len(costs[0])
    if rows <= cols:
        return min(
            sum(costs[row][col] for row, col in enumerate(order))
            for order in permutations(range(cols), rows)
        )
    return min(
        sum(costs[row][col] for col, row in enumerate(order))
        for order in permutations(range(rows), cols)
    )


@pytest.mark.parametrize("seed", range(20))
def test_min_cost_assignment_matches_brute_force(seed: int) -> None:
    rng = random.Random(seed)
    rows, cols = rng.randint(1, 5), rng.randint(1, 5)
    costs = [[rng.uniform(0.0, 100.0) for _ in range(cols)] for _ in range(rows)]

    matches = _min_cost_assignment(costs)

    assert len(matches) == min(rows, cols)
    assert len({row for row, _ in matches}) == len({col for _, col in matches}) == len(
        matches
    )
    assert sum(costs[row][col] for row, col in matches) == pytest.approx(
        _brute_force_cost(costs)
    )
