# GNC Module

Guidance, Navigation, and Control.

## Development

```bash
warg run gnc setup     # uv sync
warg run gnc test      # uv run --extra dev pytest
warg run gnc lint      # uv run --extra dev ruff check .
```

## Orthomosaic planning

### Usage

```python
from orthomosaic import CameraSpec, ScanRequest, plan_orthomosaic_path

camera = CameraSpec(
    image_width_px=1280,
    image_height_px=720,
    horizontal_fov_rad=1.396,   # radians (~80 deg)
    vertical_fov_rad=0.960,     # radians (~55 deg)
)

request = ScanRequest(
    boundary=[Coordinate(lat, lon, 0.0), ...],  # ordered GPS vertices, >= 3
    camera=camera,
    target_gsd_m=0.02,          # 2 cm/pixel desired ground resolution
    forward_overlap=0.75,       # along-track photo overlap
    side_overlap=0.65,          # cross-track (between-lines) overlap
    start=Coordinate(lat, lon, 0.0),  # optional; where the drone begins
)

plan = plan_orthomosaic_path(request)

plan.altitude_agl_m        # derived flight altitude (an output, not an input)
plan.capture_waypoints     # GPS Coordinates where photos are taken
plan.path_waypoints        # full flyable path (captures + pass corners + start)
plan.sweep_angle_deg       # chosen sweep orientation
plan.estimated_path_length_m, plan.estimated_turn_count, plan.photo_count
```

### Multiple drones

```python
from orthomosaic import DroneSpec, plan_swarm_orthomosaic

success, setpoints = plan_swarm_orthomosaic(
    request,
    [DroneSpec("alpha", start=Coordinate(lat, lon, 0.0)), DroneSpec("bravo")],
)

if setpoints is not None:
    alpha_captures = setpoints["alpha"]
```

The planner divides one survey into contiguous groups of whole passes. Known
starts help assign groups by distance to the first or last capture. The planner
assigns the remaining groups by drone ID. Each ID gets ordered photo setpoints,
with an empty list for a drone without a pass. Invalid requests return
`(False, None)`.

### What it computes

1. **Altitude** — derived from the target GSD, camera FOV, and image size. The
   limiting axis exactly meets the target resolution; the other axis ends up
   finer.
2. **Footprint & spacing** — ground swath/frame from FOV and altitude; line
   spacing `= swath·(1 − side_overlap)`, capture spacing
   `= frame·(1 − forward_overlap)`.
3. **Orientation** — candidate sweep angles (polygon edge directions + a
   `angle_step_deg` grid) are each decomposed, swept, and scored with
   `cost = straight_length + turn_penalty·turns`; the cheapest wins.
4. **Boustrophedon decomposition** — concave regions are split into monotone
   cells by cutting at critical heights, so each cell is covered by clean
   back-and-forth passes.
5. **Coverage** — each pass covers the exact extent of the region inside its
   swath band; passes are placed so their bands tile the region with overlap,
   guaranteeing complete coverage.
6. **Assembly** — cells are ordered (nearest-neighbour from `start`), connected
   by straight transits, and every waypoint is converted back to GPS with the
   derived altitude attached.

### Package layout

| File | Responsibility |
|---|---|
| `models.py` | `CameraSpec`, `DroneSpec`, `ScanRequest`, `ScanPlan` value objects |
| `footprint.py` | altitude, footprint, GSD, and spacing math |
| `decompose.py` | boustrophedon cell decomposition + cell ordering |
| `sweep.py` | per-cell coverage generation and orientation cost |
| `pathing.py` | orchestration: `plan_orthomosaic_path` |
| `swarm.py` | per-drone capture setpoints for a shared survey |

### Assumptions and limitations

- **Nadir camera over flat ground.** Footprint/GSD math assumes the camera
  points straight down and terrain is flat.
- **Camera mounting.** The image-width axis is assumed to be perpendicular to
  the flight direction (i.e. `hfov` drives cross-track spacing). Swap swath and
  frame if the camera is mounted differently.
- **Supported boundaries.** Simple polygons without holes. Self-intersecting,
  degenerate, or holed boundaries are rejected with `ValueError`.
- **Row-to-row overlap at sloped edges.** Coverage is guaranteed complete, but
  adjacent passes can have different lengths, so photo overlap between rows at
  sloped cell edges is not guaranteed — a stitching-quality concern, not a
  coverage gap.
- **Orientation search** is exact for convex cells (edge angles include the
  pass-count-optimal direction) and a step-resolution heuristic for concave
  regions.
- **Turn penalty** defaults to `π·line_spacing` (twice the ideal 180-degree
  turn arc) and is configurable via `ScanRequest.turn_penalty_m`.
- **Spherical Earth model.** Local east/north projection uses the IUGG mean
  Earth radius; accurate to sub-meter over scan-scale regions.

## Deconfliction

Checks planned drone paths before flight and reports every place where two
drones would come closer than a minimum separation distance.

### Usage

```python
from deconfliction import find_conflicts

paths = {
    "drone_1": [Coordinate(lat, lon, alt), ...],  # current position, then setpoints
    "drone_2": [Coordinate(lat, lon, alt)],       # one point = hovering
}

conflicts = find_conflicts(paths, min_separation_m=5.0)

for c in conflicts:
    c.drone_a, c.segment_a     # first drone and which leg (0 = first leg)
    c.drone_b, c.segment_b     # second drone and which leg
    c.point_a, c.point_b       # closest points on each leg, as Coordinates
    c.distance_m               # how close they get
```

An empty list means every pair of paths stays at least `min_separation_m` apart.

### How it works

1. **Local coordinates** — all setpoints are converted to east/north meters
   around a shared anchor, so distances are plain Euclidean.
2. **Legs** — consecutive setpoints become straight segments. A drone with one
   setpoint becomes a zero-length segment so it is still checked.
3. **Sweep and prune** — segments are sorted by their west edge and swept from
   west to east. Each segment is only compared with "active" segments whose
   east/west and north/south ranges come within `min_separation_m` of it.
4. **Exact check** — surviving pairs get the exact segment-to-segment distance:
   0 if they cross, otherwise the closest endpoint-to-segment distance.

This finds the same conflicts as checking every pair of segments (tested
against a brute-force reference on 200 random scenarios), but skips pairs that
are obviously far apart.

### Package layout

| File | Responsibility |
|---|---|
| `geometry.py` | orientation test, closest points between segments, path to segments |
| `conflicts.py` | `find_conflicts` (sweep and prune + exact check) |

### Assumptions and limitations

- **Horizontal only.** Altitude is ignored, so drones stacked at different
  heights are still flagged. This is conservative.
- **No timing.** Paths are compared as shapes. Two drones that cross the same
  spot minutes apart are reported as a conflict.
- **A drone's own legs are never compared** with each other.
- **Complexity.** With S segments in total: O(S log S) to sort, plus the exact
  checks on nearby pairs. If every segment overlaps every other east/west, it
  degrades to O(S²), the same as brute force.
