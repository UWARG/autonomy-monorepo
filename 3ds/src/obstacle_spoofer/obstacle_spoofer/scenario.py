"""
Obstacle scenarios for the SITL obstacle spoofer.

A scenario YAML file lists circular obstacles of ``radius_m`` meters:

* **static**: fixed ``lat``/``lon``.
* **constant velocity**: starts at ``lat``/``lon`` and moves at
  ``east_mps``/``north_mps``.
* **waypoint loop**: starts at the first of ``waypoints`` and flies the loop
  (back to the first waypoint, repeating) at ``speed_mps``.

Example::

    obstacles:
      - {lat: -35.3629, lon: 149.1652, radius_m: 10.0}
      - {lat: -35.3627, lon: 149.1636, radius_m: 15.0, east_mps: 3.0}
      - radius_m: 15.0
        speed_mps: 5.0
        waypoints:
          - {lat: -35.3636, lon: 149.1663}
          - {lat: -35.3629, lon: 149.1663}

Time is seconds since the spoofer started.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml
from utils.src.coordinates import enu_to_coordinate
from utils.src.types import Coordinate
from utils.src.waypoint_utils import east_north_coordinate_offset_m


@dataclass(frozen=True)
class ObstacleState:
    """
    Where one obstacle is at a given time.
    """

    lat: float
    lon: float
    radius_m: float
    east_mps: float
    north_mps: float


class SpoofedObstacle:
    """
    One scenario obstacle; ``state_at(t)`` returns its state at time t.
    """

    def __init__(
        self,
        origin: Coordinate,
        radius_m: float,
        east_mps: float = 0.0,
        north_mps: float = 0.0,
        waypoints: list[Coordinate] | None = None,
        speed_mps: float = 0.0,
    ) -> None:
        self.radius_m = radius_m
        self._origin = origin
        self._east_mps = east_mps
        self._north_mps = north_mps
        self._speed_mps = speed_mps
        # Loop segments as (start_east, start_north, length, unit_east, unit_north).
        self._segments: list[tuple[float, float, float, float, float]] = []

        if waypoints:
            points = [
                east_north_coordinate_offset_m(origin.lat, origin.lon, w.lat, w.lon)
                for w in waypoints
            ]
            for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]):
                length = math.hypot(x1 - x0, y1 - y0)
                if length > 0.0:
                    self._segments.append(
                        (x0, y0, length, (x1 - x0) / length, (y1 - y0) / length)
                    )
        self._loop_length_m = sum(segment[2] for segment in self._segments)
        if waypoints and self._loop_length_m == 0.0:
            raise ValueError("waypoints are all the same point")

    def state_at(self, elapsed_s: float) -> ObstacleState:
        if self._segments:
            distance = (self._speed_mps * elapsed_s) % self._loop_length_m
            for x0, y0, length, ux, uy in self._segments:
                if distance < length:
                    break
                distance -= length
            distance = min(distance, length)
            east_m, north_m = x0 + ux * distance, y0 + uy * distance
            east_mps, north_mps = ux * self._speed_mps, uy * self._speed_mps
        else:
            east_mps, north_mps = self._east_mps, self._north_mps
            east_m, north_m = east_mps * elapsed_s, north_mps * elapsed_s

        position = enu_to_coordinate(self._origin, east_m, north_m)
        return ObstacleState(position.lat, position.lon, self.radius_m, east_mps, north_mps)


def _number(entry: dict, key: str, context: str) -> float:
    if key not in entry:
        raise ValueError(f"{context} is missing '{key}'")
    value = entry[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{context} '{key}' must be a number")
    if not math.isfinite(value):
        raise ValueError(f"{context} '{key}' must be finite")
    return float(value)


def _coordinate(entry: Any, context: str) -> Coordinate:
    if not isinstance(entry, dict):
        raise ValueError(f"{context} must be a mapping with 'lat' and 'lon'")
    lat = _number(entry, "lat", context)
    lon = _number(entry, "lon", context)
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError(f"{context} latitude/longitude out of range")
    return Coordinate(lat, lon, 0.0)


def _parse_obstacle(entry: Any, index: int) -> SpoofedObstacle:
    context = f"obstacle {index}"
    if not isinstance(entry, dict):
        raise ValueError(f"{context} must be a mapping")
    radius_m = _number(entry, "radius_m", context)
    if radius_m <= 0.0:
        raise ValueError(f"{context} 'radius_m' must be positive")

    if "waypoints" in entry:
        waypoints = entry["waypoints"]
        if not isinstance(waypoints, list) or len(waypoints) < 2:
            raise ValueError(f"{context} needs at least 2 waypoints")
        coordinates = [
            _coordinate(w, f"{context} waypoint {i}") for i, w in enumerate(waypoints)
        ]
        speed_mps = _number(entry, "speed_mps", context)
        if speed_mps <= 0.0:
            raise ValueError(f"{context} 'speed_mps' must be positive")
        try:
            return SpoofedObstacle(
                coordinates[0], radius_m, waypoints=coordinates, speed_mps=speed_mps
            )
        except ValueError as error:
            raise ValueError(f"{context} {error}") from error

    return SpoofedObstacle(
        _coordinate(entry, context),
        radius_m,
        east_mps=_number(entry, "east_mps", context) if "east_mps" in entry else 0.0,
        north_mps=_number(entry, "north_mps", context) if "north_mps" in entry else 0.0,
    )


def load_scenario(path: str | Path) -> list[SpoofedObstacle]:
    """
    Parses a YAML scenario file into its obstacles.

    Raises ``ValueError``, naming the file, if it is missing or malformed.
    """

    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if not isinstance(data, dict) or not isinstance(data.get("obstacles"), list):
            raise ValueError("scenario must be a mapping with an 'obstacles' list")
        return [_parse_obstacle(entry, i) for i, entry in enumerate(data["obstacles"])]
    except (OSError, yaml.YAMLError, ValueError) as error:
        raise ValueError(f"{path}: {error}") from error
