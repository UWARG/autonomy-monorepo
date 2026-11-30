"""Find pairs of drone path legs that come closer than a minimum separation."""

from __future__ import annotations

import math

from utils.src.coordinates import anchor_for_boundary, coordinate_to_enu, enu_to_coordinate
from utils.src.types import Coordinate, PathConflict

from .geometry import closest_points, to_segments


def find_conflicts(
    paths: dict[str, list[Coordinate]], min_separation_m: float
) -> list[PathConflict]:
    """Every pair of drone segments that come closer than ``min_separation_m``.

    ``paths`` maps each drone ID to its setpoints, starting with its current
    position. Altitude is ignored: separation is measured horizontally.

    Uses sweep and prune: segments are swept left to right by their east (x)
    range, and each one is only compared with segments whose x and y ranges
    come within ``min_separation_m`` of it. Only those candidates get the exact
    segment-to-segment distance check.

    With S segments in total, sorting is O(S log S). In the worst case, when
    every segment overlaps every other in x, it is still O(S^2) comparisons.

    Conflicts are returned in input order: ``drone_a`` comes before ``drone_b``
    in ``paths``, sorted by drone and then by segment index.
    """
    if min_separation_m <= 0:
        raise ValueError("min_separation_m must be positive")
    all_points = [point for setpoints in paths.values() for point in setpoints]
    if not all_points:
        return []
    # Local (east, north) meters around the centre of all setpoints.
    anchor = anchor_for_boundary(all_points)
    drone_order = {drone: i for i, drone in enumerate(paths)}

    # One entry per segment: its x and y ranges, which drone and leg it is,
    # and its two end points.
    entries = []
    for drone, setpoints in paths.items():
        points = [coordinate_to_enu(anchor, point) for point in setpoints]
        for index, (p1, p2) in enumerate(to_segments(points)):
            xs = (p1[0], p2[0])
            ys = (p1[1], p2[1])
            entries.append((min(xs), max(xs), min(ys), max(ys), drone, index, p1, p2))
    # Sweep left to right by where each segment starts.
    entries.sort(key=lambda entry: entry[0])

    found = []
    active = []
    for entry in entries:
        min_x, max_x, min_y, max_y, drone, index, p1, p2 = entry

        # Prune: segments ending this far left can't reach this or any later segment.
        active = [other for other in active if other[1] + min_separation_m > min_x]

        for _, _, o_min_y, o_max_y, o_drone, o_index, q1, q2 in active:
            if o_drone == drone:
                continue  # a drone's own legs don't count
            # Skip if their y ranges are too far apart to be in conflict.
            if o_min_y - max_y >= min_separation_m or min_y - o_max_y >= min_separation_m:
                continue
            point_o, point = closest_points(q1, q2, p1, p2)
            distance = math.dist(point_o, point)
            if distance < min_separation_m:
                a = (o_drone, o_index, point_o)
                b = (drone, index, point)
                # Report the drone that comes first in ``paths`` as drone_a.
                if drone_order[drone] < drone_order[o_drone]:
                    a, b = b, a
                found.append((a, b, distance))
        active.append(entry)

    found.sort(key=lambda c: (drone_order[c[0][0]], c[0][1], drone_order[c[1][0]], c[1][1]))
    return [
        PathConflict(
            drone_a,
            index_a,
            drone_b,
            index_b,
            enu_to_coordinate(anchor, *point_a),
            enu_to_coordinate(anchor, *point_b),
            distance,
        )
        for (drone_a, index_a, point_a), (drone_b, index_b, point_b), distance in found
    ]
