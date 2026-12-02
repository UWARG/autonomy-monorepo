from engine.behaviors.navigation.fly_to_waypoint import position_target_from_waypoint
from utils.src.types import Coordinate

WAYPOINT = Coordinate(lat=43.43, lon=-80.57, alt=10.0)


def test_position_target_carries_coordinate() -> None:
    target = position_target_from_waypoint(WAYPOINT, 5.0)
    assert target.coordinate.lat == 43.43
    assert target.coordinate.lon == -80.57
    assert target.coordinate.alt == 10.0


def test_position_target_carries_speed() -> None:
    assert position_target_from_waypoint(WAYPOINT, 5.0).speed == 5.0


def test_position_target_default_speed() -> None:
    assert position_target_from_waypoint(WAYPOINT, 0.0).speed == 0.0
