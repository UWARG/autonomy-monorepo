"""
Pure-Python path-following stepper for the 3DS position controller.

Converts GPS waypoints into a local ENU spline via ``cubic_spline_guidance``,
projects the drone's current position onto the path, and returns a moving
lookahead GPS coordinate.
"""
from __future__ import annotations

import bisect
import math

from cubic_spline_guidance import GuidanceLimits, Viewpoint, build_reference
from utils.src.coordinates import coordinate_to_enu, enu_to_coordinate
from utils.src.types import Coordinate

def _distance_3d(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2)

class PathStepper:
    """Tracks GPS waypoints with a moving 
    lookahead point clamped to the final target."""
    def __init__(self, waypoints: list[Coordinate]) -> None:
        self._anchor = waypoints[0]
        self._final_target = waypoints[-1]

        enu_points = [self._to_enu(wp) for wp in waypoints]

        viewpoints = [Viewpoint(position_m=pt) for pt in enu_points]
        reference = build_reference(viewpoints, GuidanceLimits())
        self._samples = reference.position_m

        self._arc_lengths = [0.0]
        for prev, curr in zip(self._samples, self._samples[1:]):
            self._arc_lengths.append(self._arc_lengths[-1] + _distance_3d(prev, curr))
        self._total_length_m = self._arc_lengths[-1]

    def _to_enu(self, coord: Coordinate) -> tuple[float, float, float]:
        east_m, north_m = coordinate_to_enu(self._anchor, coord)
        return (east_m, north_m, coord.alt)

    def _project_arc_length(self, point: tuple[float, float, float]) -> float:
        """
        Projects ``point`` onto the closest segment of the path and returns
        its distance along the path in metres.
        """
        best_dist_sq = math.inf
        best_s = 0.0
        for i in range(len(self._samples) - 1):
            a = self._samples[i]
            b = self._samples[i + 1]
            ab_e, ab_n, ab_u = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            seg_len_sq = ab_e * ab_e + ab_n * ab_n + ab_u * ab_u
            if seg_len_sq == 0.0:
                continue
            ap_e, ap_n, ap_u = point[0] - a[0], point[1] - a[1], point[2] - a[2]
            t = (ap_e * ab_e + ap_n * ab_n + ap_u * ab_u) / seg_len_sq
            t = max(0.0, min(1.0, t))
            proj_e = a[0] + t * ab_e
            proj_n = a[1] + t * ab_n
            proj_u = a[2] + t * ab_u
            dist_sq = (
                (point[0] - proj_e) ** 2 + (point[1] - proj_n) ** 2 + (point[2] - proj_u) ** 2
            )

            if dist_sq < best_dist_sq:
                best_dist_sq = dist_sq
                best_s = self._arc_lengths[i] + t * math.sqrt(seg_len_sq)

        return best_s

    def _point_at_arc_length(self, s: float) -> tuple[float, float, float]:
        """Returns the interpolated 3D ENU point at distance ``s`` along the path."""
        if s <= 0.0:
            return self._samples[0]
        if s >= self._total_length_m:
            return self._samples[-1]

        idx = bisect.bisect_right(self._arc_lengths, s) - 1
        idx = max(0, min(idx, len(self._samples) - 2))

        seg_start_s = self._arc_lengths[idx]
        seg_end_s = self._arc_lengths[idx + 1]
        seg_len = seg_end_s - seg_start_s
        if seg_len == 0.0:
            return self._samples[idx]

        t = (s - seg_start_s) / seg_len
        a = self._samples[idx]
        b = self._samples[idx + 1]
        return (
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1]),
            a[2] + t * (b[2] - a[2]),
        )

    def step(self, current_position: Coordinate, lookahead_m: float) -> Coordinate:
        """
        Projects ``current_position`` onto the path and returns a GPS coordinate
        ``lookahead_m`` metres ahead, clamped to the final target.

        Setting ``lookahead_m <= 0`` disables stepping and returns the final
        target directly.
        """
        if lookahead_m <= 0.0:
            return self._final_target

        drone_enu = self._to_enu(current_position)
        projected_s = self._project_arc_length(drone_enu)
        next_s = projected_s + lookahead_m

        if next_s >= self._total_length_m:
            return self._final_target

        east_m, north_m, alt_m = self._point_at_arc_length(next_s)
        return enu_to_coordinate(self._anchor, east_m, north_m, alt_m)