"""2D segment geometry in local (east, north) meters."""

from __future__ import annotations

import math

Point = tuple[float, float]


def orientation(a: Point, b: Point, c: Point) -> float:
    """Positive if c is left of a-b, negative if its right, and 0 if on the line"""
    ax, ay = a
    bx, by = b
    cx, cy = c
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def closest_point_on_segment(p: Point, a: Point, b: Point) -> Point:
    """The point on segment a-b nearest to p"""
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return a  # a and b are the same point
    # How far along a-b the nearest point, clamped to the ends -> projection factor
    t = ((px - ax) * dx + (py - ay) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    return (ax + t * dx, ay + t * dy)


def closest_points(p1: Point, p2: Point, q1: Point, q2: Point) -> tuple[Point, Point]:
    """The closest pair of points, one on segment p1-p2 and one on q1-q2"""
    # If the segments don't cross, the closest pair always includes an end
    # of one of them.
    candidates = [
        (p1, closest_point_on_segment(p1, q1, q2)),
        (p2, closest_point_on_segment(p2, q1, q2)),
        (closest_point_on_segment(q1, p1, p2), q1),
        (closest_point_on_segment(q2, p1, p2), q2),
    ]

    # If they cross, the crossing point is closer still.
    d1 = orientation(q1, q2, p1)
    d2 = orientation(q1, q2, p2)
    d3 = orientation(p1, p2, q1)
    d4 = orientation(p1, p2, q2)
    if d1 * d2 < 0 and d3 * d4 < 0:
        t = d1 / (d1 - d2)
        crossing = (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))
        candidates.append((crossing, closest_point_on_segment(crossing, q1, q2)))

    return min(candidates, key=lambda pair: math.dist(*pair))


def to_segments(points: list[Point]) -> list[tuple[Point, Point]]:
    """Each consecutive pair of setpoints as a (start, end) segment.

    A drone with only its current position is hovering, so it becomes a
    single zero-length segment that other drones must still keep clear of.
    """
    if len(points) == 1:
        return [(points[0], points[0])]
    return list(zip(points, points[1:]))
