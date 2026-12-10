from __future__ import annotations

import pytest

from navigation.path_stepper import PathStepper
from utils.src.coordinates import coordinate_to_enu, enu_to_coordinate
from utils.src.types import Coordinate

_ORIGIN = Coordinate(lat=43.471520, lon=-80.541400, alt=10.0)


def _coord_at(east_m: float, north_m: float, alt_m: float) -> Coordinate:
    """Helper to build a GPS Coordinate at an exact ENU offset from _ORIGIN."""
    return enu_to_coordinate(_ORIGIN, east_m, north_m, alt_m)


def test_straight_leg_advances_lookahead_and_interpolates_altitude() -> None:
    start = _coord_at(0.0, 0.0, 10.0)
    target = _coord_at(50.0, 0.0, 20.0)
    stepper = PathStepper([start, target])

    # Drone is at the start; lookahead of 10m along a ~50.99m 3D leg
    next_pt = stepper.step(start, lookahead_m=10.0)
    east_m, north_m = coordinate_to_enu(_ORIGIN, next_pt)

    assert east_m == pytest.approx(9.8058, abs=0.1)
    assert north_m == pytest.approx(0.0, abs=0.05)
    assert next_pt.alt == pytest.approx(11.961, abs=0.1)


def test_off_track_drone_projects_onto_leg() -> None:
    start = _coord_at(0.0, 0.0, 10.0)
    target = _coord_at(50.0, 0.0, 10.0)
    stepper = PathStepper([start, target])

    # Drone is 20m East, blown 8m North off the intended line
    drone = _coord_at(20.0, 8.0, 10.0)
    next_pt = stepper.step(drone, lookahead_m=5.0)
    east_m, north_m = coordinate_to_enu(_ORIGIN, next_pt)

    # Setpoint should be back ON the line (north ≈ 0) at 25m East
    assert east_m == pytest.approx(25.0, abs=0.1)
    assert north_m == pytest.approx(0.0, abs=0.05)
    assert next_pt.alt == pytest.approx(10.0, abs=0.05)


def test_lookahead_past_end_returns_final_target_unchanged() -> None:
    start = _coord_at(0.0, 0.0, 10.0)
    target = _coord_at(50.0, 0.0, 20.0)
    stepper = PathStepper([start, target])

    drone = _coord_at(48.0, 0.0, 19.6)
    assert stepper.step(drone, lookahead_m=5.0) == target


def test_zero_lookahead_disables_stepping() -> None:
    start = _coord_at(0.0, 0.0, 10.0)
    target = _coord_at(50.0, 0.0, 20.0)
    stepper = PathStepper([start, target])

    assert stepper.step(start, lookahead_m=0.0) == target


def test_multi_waypoint_spline_curves_through_midpoint() -> None:
    start = _coord_at(0.0, 0.0, 10.0)
    mid = _coord_at(25.0, 15.0, 15.0)
    end = _coord_at(50.0, 0.0, 10.0)
    stepper = PathStepper([start, mid, end])

    # Drone near the middle of the arc should get a lookahead point north of y=0
    next_pt = stepper.step(mid, lookahead_m=5.0)
    east_m, north_m = coordinate_to_enu(_ORIGIN, next_pt)

    assert 25.0 < east_m < 35.0
    assert north_m > 10.0