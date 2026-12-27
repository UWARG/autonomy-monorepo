from pathlib import Path

import pytest
from utils.src.types import Coordinate
from utils.src.waypoint_utils import east_north_coordinate_offset_m

from obstacle_spoofer.scenario import load_scenario

ORIGIN = Coordinate(43.47, -80.54, 0.0)
# About 11 m of latitude/longitude at ORIGIN.
STEP_DEG = 0.0001


def write_scenario(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "scenario.yaml"
    path.write_text(text)
    return path


def offset_m(state) -> tuple[float, float]:
    return east_north_coordinate_offset_m(ORIGIN.lat, ORIGIN.lon, state.lat, state.lon)


def test_static_obstacle(tmp_path):
    (obstacle,) = load_scenario(
        write_scenario(tmp_path, "obstacles:\n  - {lat: 43.47, lon: -80.54, radius_m: 5}\n")
    )
    for elapsed_s in (0.0, 100.0):
        state = obstacle.state_at(elapsed_s)
        assert (state.lat, state.lon, state.radius_m) == (43.47, -80.54, 5.0)
        assert (state.east_mps, state.north_mps) == (0.0, 0.0)


def test_constant_velocity_obstacle(tmp_path):
    (obstacle,) = load_scenario(
        write_scenario(
            tmp_path,
            "obstacles:\n"
            "  - {lat: 43.47, lon: -80.54, radius_m: 5, east_mps: 3, north_mps: -4}\n",
        )
    )
    state = obstacle.state_at(10.0)
    assert offset_m(state) == pytest.approx((30.0, -40.0), abs=1e-6)
    assert (state.east_mps, state.north_mps) == (3.0, -4.0)


def test_waypoint_loop_obstacle(tmp_path):
    (obstacle,) = load_scenario(
        write_scenario(
            tmp_path,
            "obstacles:\n"
            "  - radius_m: 5\n"
            "    speed_mps: 2\n"
            "    waypoints:\n"
            "      - {lat: 43.47, lon: -80.54}\n"
            f"      - {{lat: {43.47 + STEP_DEG}, lon: -80.54}}\n",
        )
    )
    leg_m = east_north_coordinate_offset_m(43.47, -80.54, 43.47 + STEP_DEG, -80.54)[1]
    leg_s = leg_m / 2.0

    outbound = obstacle.state_at(leg_s / 2)
    assert offset_m(outbound) == pytest.approx((0.0, leg_m / 2), abs=1e-6)
    assert (outbound.east_mps, outbound.north_mps) == pytest.approx((0.0, 2.0), abs=1e-9)

    inbound = obstacle.state_at(leg_s * 1.5)  # closing leg back to the first waypoint
    assert offset_m(inbound) == pytest.approx((0.0, leg_m / 2), abs=1e-6)
    assert (inbound.east_mps, inbound.north_mps) == pytest.approx((0.0, -2.0), abs=1e-9)

    assert offset_m(obstacle.state_at(leg_s * 2)) == pytest.approx((0.0, 0.0), abs=1e-6)


@pytest.mark.parametrize(
    "text",
    [
        "",
        "obstacles: [",
        "obstacles: {}\n",
        "obstacles:\n  - {lat: 0, lon: 0}\n",
        "obstacles:\n  - {lat: 0, lon: x, radius_m: 5}\n",
        "obstacles:\n  - {lat: '0', lon: 0, radius_m: 5}\n",
        "obstacles:\n  - {lat: true, lon: 0, radius_m: 5}\n",
        "obstacles:\n  - {lat: .nan, lon: 0, radius_m: 5}\n",
        "obstacles:\n  - {lat: 0, lon: 0, radius_m: .nan}\n",
        "obstacles:\n  - {lat: 0, lon: 0, radius_m: 5, east_mps: .inf}\n",
        "obstacles:\n  - {lat: 999, lon: 0, radius_m: 5}\n",
        "obstacles:\n  - {lat: 0, lon: -181, radius_m: 5}\n",
        "obstacles:\n  - {lat: 0, lon: 0, radius_m: 0}\n",
        "obstacles:\n  - {radius_m: 5, speed_mps: 1, waypoints: [{lat: 0, lon: 0}]}\n",
        "obstacles:\n  - {radius_m: 5, speed_mps: 0,"
        " waypoints: [{lat: 0, lon: 0}, {lat: 1, lon: 0}]}\n",
        "obstacles:\n  - {radius_m: 5, speed_mps: 1,"
        " waypoints: [{lat: 0, lon: 0}, {lat: 0, lon: 0}]}\n",
    ],
)
def test_rejects_invalid_scenario(tmp_path, text):
    path = write_scenario(tmp_path, text)
    with pytest.raises(ValueError, match="scenario.yaml"):
        load_scenario(path)


def test_rejects_missing_file(tmp_path):
    with pytest.raises(ValueError, match="missing.yaml"):
        load_scenario(tmp_path / "missing.yaml")


def test_default_scenario_loads():
    path = Path(__file__).resolve().parents[1] / "config" / "default.yaml"
    assert len(load_scenario(path)) == 3
