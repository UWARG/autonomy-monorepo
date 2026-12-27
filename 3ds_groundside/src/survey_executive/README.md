# Survey Executive

Runs a whole 3DS survey, from a boundary polygon to a covered map
([#278](https://github.com/UWARG/autonomy-monorepo/issues/278)). It plans
the area with gnc's `plan_swarm_orthomosaic`, flies each drone's route in
order, tracks which ground the photos actually cover, reshoots the gaps, and
hands the queued setpoints of a drone that drops out or gets stuck to the
drones still flying.

## Usage

```python
from src.image_stitcher.stitcher import ImageStitcher
from src.survey_executive import SurveyExecutive, SurveyRequest, SurveyRunner

request = SurveyRequest(
    survey_id="field-a",
    boundary=boundary,          # list[Coordinate], at least 3 points
    camera=camera_spec,         # gnc CameraSpec
    target_gsd_m=0.01,
    max_reshoot_rounds=2,
)
stitcher = ImageStitcher()
executive = SurveyExecutive(
    request,
    manager,                    # the drone state manager (#153)
    stitcher_rejections=lambda: stitcher.rejections,
    stitcher_clusters=stitcher.photo_clusters,
    stitcher_place_held=stitcher.place_held_photos,
)
executive.start()               # validates, plans, starts sending setpoints
runner = SurveyRunner(executive)
runner.start()                  # calls executive.tick() twice a second

# Whatever receives photos gives each one to both:
stitcher.add(message)
executive.on_photo(message)     # safe from any thread

executive.progress().to_dict()  # for the dashboard (#213); gaps_remaining is None until a round is checked
executive.abort()               # operator abort; no more commands are sent
runner.stop()                   # also aborts the survey if it is still running
```

- `start()` uses the drones the manager reports as connected. Bad input
  (boundary, camera, GSD, overlaps, no drones) raises before any command is
  sent, and the survey goes to `ABORTED` with the reason.
- `manager` is anything with `get_all_drones()`, `get_available_drones()` and
  `send_location_command_sync(...)` (`DroneManagerLike`), so the unit tests
  run on a fake fleet.
- Feeding photos to the stitcher stays with the caller. The executive reads
  `stitcher.rejections` and `stitcher.photo_clusters()`, asks the stitcher to
  place its held first photos once a round has settled, and matches
  results to photos by `(drone_id, image_id)`, so a photo without an
  `image_id` never counts as coverage. Photos sent before `start()` or after the end are dropped, a
  photo sent twice counts once, and only each photo's metadata is queued.
- `tick()` sends the drone commands, and has the stitcher place any held
  photos (one or two), while holding the executive's lock, so
  `progress()` and `abort()` wait for it. Keep the manager's
  `send_location_command_sync` from blocking for long. An abort takes effect
  before `abort()` returns: the running tick sends nothing after the send it
  is waiting on.

## States

```text
PLANNING -> SURVEYING -> RESHOOTING -> ... -> COMPLETE
    \            \             \
     +------------+-------------+--> ABORTED (bad input or operator abort)
```

- When every setpoint of a round is flown, the executive waits at least
  `settle_s` for late photos, and until the stitcher has placed or rejected
  every photo received, for up to `max_settle_s`. Photos still unprocessed
  then are logged and count as gaps. The stitcher holds its first photos
  until a third arrives, so after `settle_s` it is asked to place them if
  they are all that's left; a one-photo survey would otherwise time out with
  no coverage. If one of them is off the survey area (probably bad GPS) and a
  reshoot can still follow, they stay held until two good photos outvote it,
  and each round until then waits out `max_settle_s`.
  It then finds the gaps larger than
  `min_gap_area_m2`. `photos_pending` in progress shows what it waits on.
  A photo that arrives while the gaps are being worked out keeps the round
  open, and the next tick judges it again.
  - No gaps: `COMPLETE` with `fully_covered` true.
  - Gaps and reshoot rounds left: it plans the gaps with the orthomosaic
    planner and goes to `RESHOOTING`.
  - Gaps and no rounds left (or the planner refuses them): `COMPLETE` with
    `fully_covered` false and the gaps counted in progress.
- If no drone is left, the survey waits until one comes back or the operator
  aborts.
- A setpoint held by a dropped or quarantined drone doesn't keep the round
  open. If it is never flown, its missing photo shows up as a gap.

## How it works

| Module | Does |
|---|---|
| `request.py` | `SurveyRequest` and `validate_request` |
| `planning.py` | Planner setpoints to ordered `Mission`s with stable `task_id`s (`<survey>-<run>-r<round>-<drone>-<index>`, where `<run>` is random per executive so a rerun never reuses an ID) and a yaw along the pass |
| `footprint.py` | Photo footprint on flat ground from position, roll, pitch, yaw and camera |
| `coverage.py` | `CoverageMap`: union of accepted footprints in the stitcher's main cluster, rejected photos excluded, gaps |
| `reshoot.py` | Plans every gap with the orthomosaic planner for the next round, each gap to the drones with the least reshoot work so far |
| `dispatch.py` | `RouteDispatcher`: per-drone queues, dropout and quarantine |
| `redistribute.py` | Splits a dropped drone's setpoints among the drones still flying |
| `executive.py` | `SurveyExecutive` (state machine) and `SurveyRunner` (thread) |
| `progress.py` | `SurveyState` and `SurveyProgress` |

**Dispatch.** The executive keeps its own queue per drone instead of going
through `DroneTaskScheduler`, which gives each target to the nearest free
drone and would scramble the planned routes. A drone gets its next setpoint
only after it reports `ARRIVED` with the previous `task_id`, and only while
the manager lists it in `get_available_drones()`: a drone can still report
`IDLE` while an earlier command is on its way to it.
`send_location_command_sync` only says whether a command was sent, so a
command the drone never reports (for example one it turned down while
`MOVING`) is resent unchanged every `ack_timeout_s`. A send that returns
false, times out or loses the connection is retried the same way; the
setpoint stays in flight, since a timed-out send may still have reached the
drone. Any other error from the send aborts the survey. The send itself has
no time limit here; that belongs in the drone manager (#153).

**Dropout and quarantine.** A drone stops getting work when:

- it sends no new state update for `dropout_after_s` (`DROPPED`, "lost link"),
- it reports its setpoint for `stall_after_s` without getting
  `stall_progress_m` closer than its best distance so far, or with no
  position (`QUARANTINED`, "stalled"),
- it hasn't reported its setpoint `ack_deadline_s` after the first send, or
  after losing it (`QUARANTINED`, "no ack"), or
- it has setpoints queued but has been busy with someone else's command for
  `ack_deadline_s`, or for `stall_after_s` while it is `MOVING` on it
  (`QUARANTINED`, "busy").

It keeps the setpoint it was flying, since it may still be heading there
and another drone sent to the same spot could collide with it. Its queued
setpoints are cut into one in-order chunk per remaining drone, and each
chunk goes to the drone nearest its start. Chunks are never reversed, since
each yaw faces the planned direction of flight.

A drone that reports `ARRIVED` on its held setpoint finishes it and rejoins.
Otherwise it rejoins only when it is available and reports `ARRIVED` or
`IDLE`; fresh telemetry while `MOVING` isn't enough. A stalled or "no ack"
drone must also report something other than what it was stuck on, so a drone
sitting `IDLE` and ignoring commands stays out. The held setpoint is then
resent, except when the drone stalled on it (it would likely stall again
and hold the round open) or its round is already over (the reshoot may have
sent another drone there). Then it is left as a gap. A reshoot round can
still send another drone near a held setpoint: the planner doesn't know
where held drones are.

**Coverage.** A photo counts only if the stitcher placed it in the main
cluster: the piece of the map covering the most area (ties go to the lowest
cluster number). Footprints that overlap on paper don't mean the stitcher
could match the photos, so photos stranded on a separate piece leave gaps
and the reshoot round flies over them, which joins the pieces once its
photos match both. If the map splits into two large pieces, the whole
smaller piece is reshot, not just the seam. Without `stitcher_clusters`
every accepted photo counts.

**Frames and units.** All coverage maths is in metres east/north of the
boundary's anchor (`utils/src/coordinates.py`). `ImageMessage` angles are
degrees; `Mission.yaw` is radians clockwise from north. The camera is
assumed to point straight down with the image top toward the nose.

## Settings

| Setting | Default | Where |
|---|---|---|
| `forward_overlap`, `side_overlap` | 0.75, 0.65 | `SurveyRequest` |
| `min_gap_area_m2` | 1.0 | `SurveyRequest` |
| `max_gsd_ratio` (photos coarser than this times the target GSD don't count) | 1.5 | `SurveyRequest` |
| `max_reshoot_rounds` | 2 | `SurveyRequest` |
| `settle_s` | 5.0 | `SurveyExecutive` |
| `max_settle_s` (assumption until timed with the real stitcher) | 60.0 | `SurveyExecutive` |
| `ack_timeout_s` | 3.0 | `SurveyExecutive` |
| `dropout_after_s` | 10.0 | `SurveyExecutive` |
| `ack_deadline_s` | 10.0 | `SurveyExecutive` |
| `stall_after_s`, `stall_progress_m` (assumptions until there are flight logs) | 60.0, 3.0 | `SurveyExecutive` |

## Tests

Unit tests are in `tests/unit/survey_executive/`. They run the executive
against a fake fleet with synthetic level photos: a nominal survey, lost and
rejected photos reshot, photos the stitcher couldn't join reshot, waiting
on a slow stitcher and the cap on that wait, a one-photo survey, a drone
dropped partway, a stuck drone, a drone that ignores commands, round limits,
abort from each state, and random dropouts over fixed seeds where every
setpoint finishes exactly once or is still held by a drone that is down.

`tests/integration/test_survey_executive.py` flies whole surveys with three
real mock drones over websockets: a nominal run, a drone killed partway, and
a run where the stitcher rejects a whole route's photos, and one where it
can't join a route to the rest of the map. Each must end
`COMPLETE` and fully covered, with every route flown in planned order. A
small test-only manager (`tests/integration/survey_harness.py`) stands in
for #153 and turns each arrival into a photo.

```bash
cd 3ds_groundside
uv run --extra dev pytest tests/unit/survey_executive
uv run --extra dev pytest tests/integration/test_survey_executive.py
```
