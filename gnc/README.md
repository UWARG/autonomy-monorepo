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

Pass an optional `DroneSpec` to `plan_orthomosaic_path(request, drone)` to use its
start and endurance settings. A round trip exceeding its usable distance raises
`ValueError`.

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
with an empty list for a drone without a pass.

Set `max_distance` for drone and `reserve`; supply a `start` to limit a drone's round trip.

> ie. a 2,000 m budget with `reserve=0.2` allows 1,600 m of travel

Invalid requests return `(False, None)`.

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
## Cubic spline guidance

`cubic_spline_guidance` builds a smooth reference path through an ordered viewpoint
sequence and tracks it at control rate. The reference is a clamped cubic spline with
continuous acceleration. A forward/backward speed profile enforces velocity and
acceleration limits and lowers the speed around capture viewpoints. The tracker
combines reference velocity and acceleration with position feedback, and reports when
a measured gimbal has settled for a capture.

```python
from cubic_spline_guidance import (
    GimbalModel,
    GimbalState,
    GuidanceLimits,
    GuidanceTracker,
    Viewpoint,
    build_reference,
)

viewpoints = [
    Viewpoint((0.0, 0.0, 10.0), look_at_m=(0.0, 0.0, 0.0)),
    Viewpoint((30.0, 0.0, 10.0), capture=True, look_at_m=(30.0, 0.0, 0.0)),
    Viewpoint((60.0, 0.0, 10.0)),
]
limits = GuidanceLimits(max_velocity_mps=5.0, max_acceleration_mps2=1.5)

reference = build_reference(viewpoints, limits)
tracker = GuidanceTracker(reference, limits, GimbalModel())
tracker.reset((0.0, 0.0, 10.0))

command = tracker.step(
    position_m=(0.0, 0.0, 10.0),
    velocity_mps=(0.0, 0.0, 0.0),
    gimbal_state=GimbalState(),
    dt_s=0.05,
    aircraft_yaw_rate_radps=0.0,
    aircraft_yaw_rad=0.0,
)
```

### Conventions

- Positions, velocities, and look-at points are local ENU metres:
  `(east, north, up)`. ArduPilot guided mode uses NED, so the integration layer must
  map `north`, `east`, and `-up` into `vx`, `vy`, and `vz`.
- Gimbal commands are earth-frame: yaw is `0` at north and positive clockwise, pitch
  is relative to the horizon, and roll is commanded level. ArduPilot reports gimbal
  status in body-frame coordinates, so `GimbalState` is body-frame.
- Gimbal yaw limits are relative to the airframe. The tracker uses measured aircraft
  yaw to decide whether a target is reachable and to convert the desired earth-frame
  angles to body-frame for the settle check. The airframe is assumed level.
- `capture=True` requires `look_at_m`. `CAPTURE_READY` is reported only after the
  measured gimbal has remained inside the settle tolerances for `settle_time_s`.
- `GuidanceLimits.max_deviation_m` optionally rejects a reference that bulges too far
  from the straight-line waypoint path.
- `GuidanceLimits.max_jerk_mps3`, when set, limits changes in the commanded
  acceleration at each tracker step.
- A viewpoint's `capture_speed_mps` must not exceed `max_velocity_mps`.
- `TrackerConfig.max_aircraft_yaw_rate_radps` limits how quickly the commanded
  aircraft yaw can change.
- `aircraft_yaw_rad` is the measured airframe heading. `aircraft_yaw_rate_radps` is
  added to the measured body-frame gimbal yaw rate when checking whether the camera
  has settled.

### Capture lifecycle

`CAPTURE_READY` is reported while the capture conditions continue to hold. The caller
takes the photo and then calls `tracker.mark_captured(index)`. If the drone passes the
capture point before the conditions are met, the tracker reports `CAPTURE_MISSED` once
and advances to the next capture. `COMPLETE` is reported near the final viewpoint.

### Limitations

- The gimbal is modelled as a three-axis yaw/pitch/roll mount. Roll is commanded
  level. Converting earth-frame commands to the body-frame settle check assumes a
  level airframe; aircraft roll and pitch rates are not modelled.
- No obstacle avoidance, geofence, wind, or vehicle dynamics are modelled.
- Start and end speeds are zero, so a capture at the first or last viewpoint occurs
  at rest.

The clamped cubic spline was chosen over a centripetal Catmull-Rom baseline because it
provides continuous acceleration feedforward. Catmull-Rom produced smaller corner
deviation, but substantially higher command jerk during the comparison.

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

## Lloyd's algorithm (even drone spacing)

Spreads a swarm evenly over a region with Lloyd's algorithm (Voronoi
relaxation). Each step gives every drone the part of the region closer to it
than to any other drone (its Voronoi cell, clipped to the region) and moves the
drone to that cell's centroid. Repeating this converges to a centroidal Voronoi
tessellation: every drone ends up in the middle of a similar share of the area.

### Usage

```python
from lloyd import coverage_cost, lloyd_relax, lloyd_step

positions = {1: Coordinate(lat, lon, alt), 2: Coordinate(lat, lon, alt), ...}
boundary = [Coordinate(lat, lon, 0.0), ...]  # ordered GPS vertices, >= 3

next_positions = lloyd_step(positions, boundary)  # {drone_id: Coordinate}

result = lloyd_relax(positions, boundary, max_iterations=100, tolerance_m=0.1)
result.positions    # final {drone_id: Coordinate}
result.iterations   # steps taken
result.converged    # True once no drone moved more than tolerance_m
result.history      # input positions, then the positions after every step

coverage_cost(positions, boundary)  # mean squared distance (m^2) to the nearest drone
```

`lloyd_step` is one step, for re-planning while drones fly; `lloyd_relax`
repeats it until the drones stop moving. Drone ids are kept and every drone
keeps its own altitude.

### Assumptions and limitations

- **Uniform importance.** Every part of the region counts the same; there is
  no density weighting yet.
- **Even spacing, not equal areas.** Lloyd's algorithm minimises the mean
  squared distance to the nearest drone. Drones end up evenly spaced, but cell
  areas can still differ (e.g. 6 drones in a square can settle with the
  largest cell up to about 1.8x the smallest, depending on where they start).
  Splitting work into equal shares is a different problem.
- **Convergence is gradual.** Big moves happen in the first few steps, then
  steps shrink; use `tolerance_m` and `max_iterations` to trade precision for
  time.
- **Planar.** Positions are projected to local east/north metres around the
  boundary centroid (same helpers as orthomosaic planning); altitude is ignored
  when splitting the region.
- **Concave regions.** A cell cut by the boundary can have its centroid outside
  it; the drone then goes to the nearest point of its own cell, so it always
  stays inside the region. Spacing in concave regions is even locally, but the
  result depends on the start (Lloyd's algorithm finds a local optimum).
- **Drones outside the region** are pulled back to its nearest point, kept
  at least 2 m from the other drones (closer only if the region is too small
  for that).
- **Supported boundaries** are the same as orthomosaic planning: simple
  polygons without holes. Two drones closer than 1 mm are rejected with
  `ValueError`, since there is no boundary between them.
- **No collision avoidance.** The output is a target per drone; flying there
  safely is up to the path planner.
