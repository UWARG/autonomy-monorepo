"""Deconfliction: check that planned drone paths keep a minimum separation."""

from .conflicts import find_conflicts
from .geometry import (
    Point,
    closest_point_on_segment,
    closest_points,
    orientation,
    to_segments,
)

__all__ = [
    "Point",
    "closest_point_on_segment",
    "closest_points",
    "find_conflicts",
    "orientation",
    "to_segments",
]
