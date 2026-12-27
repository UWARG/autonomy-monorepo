"""
Live map of which part of the survey area good photos actually cover.
"""

from __future__ import annotations

from collections.abc import Hashable, Iterable, Mapping

from gnc.src.orthomosaic import validate_polygon
from shapely.geometry import JOIN_STYLE, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

# Where a photo edge runs along the boundary, float error leaves needle-thin
# slivers. Shapely calls them valid, but they turn self-intersecting once
# converted to GPS for the planner. Anything narrower than twice this is far
# below one pixel at survey GSDs, so it is removed from gaps.
_SLIVER_M = 1e-3


class CoverageMap:
    """
    Union of accepted photo footprints over the survey boundary.

    Once ``set_clusters`` is given the stitcher's clusters, only accepted
    photos in the main cluster count: the one covering the most area. Photos
    the stitcher hasn't placed yet, or placed on a separate piece of the map,
    leave gaps, because a footprint that overlaps on paper doesn't mean the
    stitcher could join the photo.

    All polygons are in the survey ENU frame (metres east/north of the
    boundary anchor). A rejected photo never counts, even if its footprint
    arrives after the rejection: the stitcher and the photo stream are not
    ordered with respect to each other.
    """

    def __init__(self, boundary_enu: Polygon) -> None:
        validate_polygon(boundary_enu)
        self._boundary = boundary_enu
        # Keyed by any photo ID, e.g. the executive's (drone_id, image_id).
        self._footprints: dict[Hashable, Polygon] = {}
        self._rejected: set[Hashable] = set()
        # Photo ID -> stitcher cluster, or None to count every accepted photo.
        self._clusters: dict[Hashable, int] | None = None
        self._covered: BaseGeometry | None = None  # cache, cleared on change

    def add_photo(self, image_id: Hashable, footprint: Polygon) -> None:
        """
        Records a photo. A repeated ``image_id`` replaces the earlier one.
        """

        if not footprint.is_valid or footprint.is_empty:
            raise ValueError(f"footprint of {image_id!r} is not a valid polygon")
        self._footprints[image_id] = footprint
        self._covered = None

    def mark_rejected(self, image_id: Hashable) -> None:
        """
        Excludes a photo from coverage, whether or not it has arrived yet.
        """

        if image_id not in self._rejected:
            self._rejected.add(image_id)
            self._covered = None

    def is_off_area(self, image_id: Hashable) -> bool:
        """
        True if the photo's footprint is known and misses the survey area.
        """

        footprint = self._footprints.get(image_id)
        return footprint is not None and not footprint.intersects(self._boundary)

    def set_clusters(self, clusters: Mapping[Hashable, int] | None) -> None:
        """
        Sets which stitcher cluster each placed photo is in (see
        ``ImageStitcher.photo_clusters``). None counts every accepted photo.
        """

        new = None if clusters is None else dict(clusters)
        if new != self._clusters:
            self._clusters = new
            self._covered = None

    def covered(self) -> BaseGeometry:
        """
        Part of the boundary covered by accepted photos, only the main
        cluster's once clusters are set.
        """

        if self._covered is None:
            accepted = {
                image_id: footprint
                for image_id, footprint in self._footprints.items()
                if image_id not in self._rejected
            }
            if self._clusters is None:
                self._covered = self._clip(accepted.values())
            else:
                self._covered = self._main_cluster(accepted)
        return self._covered

    def _main_cluster(self, accepted: dict[Hashable, Polygon]) -> BaseGeometry:
        by_cluster: dict[int, list[Polygon]] = {}
        for image_id, footprint in accepted.items():
            cluster = self._clusters.get(image_id)
            if cluster is not None:
                by_cluster.setdefault(cluster, []).append(footprint)
        if not by_cluster:
            return Polygon()
        # By area, not photo count: a reshoot cluster can hold more photos
        # than the piece it fills in. Ties go to the lowest number.
        pieces = [
            (self._clip(footprints), cluster)
            for cluster, footprints in by_cluster.items()
        ]
        return max(pieces, key=lambda piece: (piece[0].area, -piece[1]))[0]

    def _clip(self, footprints: Iterable[Polygon]) -> BaseGeometry:
        return unary_union(list(footprints)).intersection(self._boundary)

    def covered_fraction(self) -> float:
        """
        Covered area over boundary area, in [0, 1].
        """

        return min(1.0, self.covered().area / self._boundary.area)

    def gaps(self, min_area_m2: float) -> list[Polygon]:
        """
        Uncovered parts of the boundary larger than ``min_area_m2``.

        Largest first, so the order is stable for the same photos. A gap may
        have holes where a photo covered an island inside it. Slivers under
        2 mm wide are dropped.
        """

        if min_area_m2 < 0.0:
            raise ValueError("min_area_m2 must be non-negative")
        uncovered = self._boundary.difference(self.covered())
        # Shrink then grow back with square corners: removes slivers and
        # leaves everything wider unchanged.
        # JOIN_STYLE, not "mitre": Shapely 1.8 only takes the number.
        opened = uncovered.buffer(-_SLIVER_M, join_style=JOIN_STYLE.mitre).buffer(
            _SLIVER_M, join_style=JOIN_STYLE.mitre
        )
        parts = [
            part
            for part in getattr(opened, "geoms", [opened])
            if isinstance(part, Polygon) and part.area > min_area_m2
        ]
        return sorted(
            parts,
            key=lambda part: (-part.area, part.centroid.x, part.centroid.y),
        )
