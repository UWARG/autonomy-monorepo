# 3DS - 3D-Scanning a Specified Region via a Coordinated Swarm

`3ds` is a ROS 2 Humble workspace for the 3DS project: mapping a target region/point
of interest using multiple drones in coordination. Currently, the drone takes off,
flies to each setpoint sent from the ground, photographs it, and returns to
where it took off when told to.

## Layout

```text
3ds/
├── compose.yaml
├── compose.sitl.yaml
├── compose.sitl-test.yaml
├── docker/
│   ├── Dockerfile
│   ├── entrypoint.sh
│   └── sitl/
│       ├── Dockerfile
│       └── entrypoint.sh
├── src/
│   ├── airside_bringup/      # Launch file that starts the whole system
│   ├── airside_interfaces/   # Custom ROS 2 messages and services
│   ├── camera/               # camera: image stream + photo capture service
│   ├── engine/               # manager (behavior-tree mission), heartbeat
│   ├── navigation/           # position_controller
│   └── obstacle_spoofer/     # obstacle_spoofer (SITL only)
└── warg.toml
```

Packages are grouped by domain; each lists its nodes (executables) above.
Everything is started by `src/airside_bringup/launch/3ds.launch.py`
(`ros2 launch airside_bringup 3ds.launch.py`). The `camera` package's Python
module is `camera_ros`, so it does not shadow the monorepo `camera` library it
wraps.

## Mission

```text
Root [Sequence]
├── ConfigureStreamRates
└── PauseUnlessGuided
    └── Mission [Sequence]
        ├── RecordLaunchPoint             (waits for the pilot to arm)
        ├── Takeoff
        ├── UntilGoHome [Parallel SuccessOnOne]
        │   ├── WaitForGoHome
        │   └── ServeSetpoints [Repeat forever]
        │       └── SkipFailedSetpoint [FailureIsSuccess]
        │           └── ServeSetpoint
        │               ├── WaitForSetpoint
        │               ├── FlyToSetpoint
        │               └── TakePhoto
        ├── LandPhase                     (fly to launch point, land)
        └── MissionComplete [Running]
```

The engine never changes flight mode. `PauseUnlessGuided` waits for the pilot
to select GUIDED, freezes the mission (keeping its progress) whenever the pilot
switches to any other mode, and resumes when GUIDED is selected again. The only
mode change it causes is the final land command, which puts the FCU in LAND.

Once the pilot arms, `RecordLaunchPoint` reads back the FCU home position
(which ArduPilot resets at arming) as the landing spot.

After takeoff the drone hovers and waits for setpoints. Each setpoint is
flown to, photographed, and then the drone waits for the next one. Setpoints
received while busy are queued in order. A setpoint that is not reached
within `WAYPOINT_NAV_TIMEOUT_S`, or whose photo fails, is skipped.

The go-home command preempts everything, including a flight in progress:
queued setpoints are dropped and the drone flies back over the launch point
at `RETURN_ALTITUDE_M` and lands.

| Topic / service | Type | Direction | Purpose |
|---|---|---|---|
| `/mission/setpoint` | `airside_interfaces/Coordinate` | subscribe | Next location to photograph (`lat`, `lon`, relative `alt` in meters, at least `SETPOINT_MIN_ALTITUDE_M`) |
| `/mission/go_home` | `std_msgs/Empty` | subscribe | Return home and land |
| `/camera/capture` | `airside_interfaces/CapturePhoto` | service (camera node) | Saves the latest camera frame, tagged with the setpoint and measured position |

From the ground (or inside the container):

```bash
ros2 topic pub --once /mission/setpoint airside_interfaces/msg/Coordinate "{lat: 43.4339, lon: -80.5776, alt: 10.0}"
ros2 topic pub --once /mission/go_home std_msgs/msg/Empty
```

Both topics are available through the [dedicated 3DS Wi-Fi link](#dedicated-3ds-wi-fi-link).

### Setpoint tester

For flight tests, `tests/integration/setpoint_tester.py` sends these commands
from a laptop over rosbridge (no ROS install needed). From the repo root:

```bash
uv run 3ds/tests/integration/setpoint_tester.py --host <drone-ip>
> goto 43.4339 -80.5776 10    # fly to the point and photograph it (alt: m above launch)
> home                        # return to launch and land (ends the mission)
```

`sent ...` means the command was published; rosbridge does not confirm
delivery. The engine's status text (e.g. `ENG: go-home received`,
`ENG: setpoint rejected`) is printed as `[drone] ...` lines, and the tester
warns if nothing subscribes to the topic (engine not running). Setpoints the
engine would reject (lat/lon out of range, altitude below
`SETPOINT_MIN_ALTITUDE_M`) are refused before sending.

### Position controller

Behaviors never command MAVROS setpoints directly. They publish where they
want to go to the always-running `position_controller` node (`navigation`
package), which forwards each target to MAVROS. This is the hook for obstacle
avoidance.

| Topic | Type | Direction | Purpose |
|---|---|---|---|
| `/position_controller/target` | `airside_interfaces/Coordinate` | subscribe | Target `lat`, `lon` and relative `alt` (m) |
| `/mavros/setpoint_raw/global` | `mavros_msgs/GlobalPositionTarget` | publish | Position-only GUIDED setpoint, relative-altitude frame |

### Obstacle spoofer

Until real perception exists, the `obstacle_spoofer` node (`obstacle_spoofer`
package) publishes fake obstacles so obstacle avoidance can be tested in SITL.
Only `compose.sitl.yaml` starts it. Obstacles come from a scenario file and
are static, constant-velocity or waypoint-loop; see
`src/obstacle_spoofer/config/default.yaml` for an example around the default
SITL home.

| Topic | Type | Direction | Purpose |
|---|---|---|---|
| `/obstacles` | `airside_interfaces/ObstacleArray` | publish | Each obstacle's `lat`, `lon`, `radius_m` (m) and `east_mps`/`north_mps` (m/s), at `OBSTACLE_RATE_HZ` |

### Photos

Each camera node start creates `$PHOTO_DATA_DIR/run_<YYYY-MM-DDTHH-MM-SS>/`
(mounted to `3ds/data/photos/` on the host) containing `photo_NNNN.png` files
and a `photos.jsonl` index with one record per photo: `stamp`, `file`,
`setpoint` and `position` (each `lat`, `lon`, `alt`; `position` is NaN if no
GPS fix was available).

## Prerequisites

- Docker

## Usage

All commands are available through the warg CLI from the repo root, or by
running `docker compose` directly inside `3ds/`.

### Via warg CLI

```bash
warg run 3ds build          # Build the 3DS Docker image
warg run 3ds compose-up     # Start the real-hardware engine service (detached)
warg run 3ds compose-down   # Stop the real-hardware engine service
warg run 3ds logs           # Follow real-hardware service logs
warg run 3ds sitl           # Connect 3DS to an external SITL (e.g. Mission Planner)
warg run 3ds test           # Run the unit tests, then the SITL mission test
warg run 3ds test-unit      # Run only the 3DS unit tests
warg run 3ds test-sitl      # Run only the self-contained ArduCopter SITL mission test
warg run 3ds shell          # Open an interactive shell in the container
```

### SITL integration test

`warg run 3ds test-sitl` starts three fresh Docker services on the Compose
network via `compose.sitl-test.yaml`. `warg run 3ds test` does the same after the
unit tests pass:

1. `sitl` runs a headless ArduCopter simulator at the fixed default home
   location `-35.363261, 149.165230` and exposes MAVLink TCP port `5762`.
2. `3ds` runs the existing ROS 2 stack and connects MAVROS to `sitl:5762`.
3. `sitl-test` acts as an automated pilot and referee. It selects GUIDED mode,
   arms the vehicle, sends a nearby mission setpoint and go-home command, then
   verifies connection, takeoff, waypoint arrival, landing and disarm.

The command exits with the test service's status: `0` means PASS; a non-zero
status means a failed assertion, service rejection or timeout. It does not
need Mission Planner, a real flight controller, or host networking.

The first run builds ArduCopter from the pinned `Copter-4.7.2` source release
and can take several minutes. To preserve the stopped containers for log
inspection, run the equivalent Compose command directly:

```bash
docker compose -f compose.sitl-test.yaml up --build --force-recreate \
  --abort-on-container-exit --exit-code-from sitl-test
docker compose -f compose.sitl-test.yaml logs
```

Set `SITL_TEST_TIMEOUT_S` to adjust the per-phase timeout (default `180`
seconds), or set `SITL_HOME_LAT` and `SITL_HOME_LON` to change the simulator's
known starting coordinate. Set both location values together so the simulator
and test agree.

### Via docker compose

```bash
docker compose build
docker compose up -d
docker compose down
docker compose logs -f
docker compose run --rm 3ds bash
```

## Adding a monorepo library

To expose a new monorepo library (e.g. `camera/`) inside the container, add the following lines to the dockerfile:

**`3ds/docker/Dockerfile`**
```dockerfile
COPY camera/ /monorepo/camera/
RUN pip install /monorepo/camera
```

## Configuration

| Environment variable | Default | Description |
|---|---|---|
| `ROS_DOMAIN_ID` | `0` | ROS 2 domain ID for DDS discovery isolation |
| `PHOTO_DATA_DIR` | `/ros_ws/data/photos` | Directory where the camera node saves captured photos |
| `FCU_URL` | `serial:///dev/serial0:115200` | MAVROS connection to the ArduPilot FCU. See `compose.sitl.yaml` (external SITL) and `compose.sitl-test.yaml` (automated SITL test). |
| `OBSTACLE_SCENARIO` | `/ros_ws/src/obstacle_spoofer/config/default.yaml` | Obstacle spoofer scenario file (`compose.sitl.yaml` only) |
| `OBSTACLE_RATE_HZ` | `1.0` | Obstacle spoofer publish rate (`compose.sitl.yaml` only) |

### Networking

The real-hardware container in `compose.yaml` and the external-SITL container in
`compose.sitl.yaml` run with `network_mode: host` to ensure direct access to the
host's network interfaces. On Docker Desktop (macOS/Windows), enable host
networking under Settings > Resources > Network, or switch to the 1:1 `ports:`
fallback commented in `compose.yaml` if needed.

`compose.sitl-test.yaml` uses Docker's internal Compose network instead. The
SITL, 3DS and test services discover each other by service name, so the
automated SITL test does not require host networking.

### Dedicated 3DS Wi-Fi link

These steps assume two Linux hosts managed by NetworkManager. Attach both
antennas to each AWUS036ACM and use `lsusb -d 0e8d:7612` and `iw dev` to
identify the USB adapter. On the ground host, confirm that its physical radio
lists `AP` under supported interface modes in `iw list`. Replace the example
interface variables with the ALFA interfaces shown by `iw dev`. Use a local
Wi-Fi channel supported for AP operation at the test site. The commands
create persistent profiles with static addresses and no default gateway.

On the ground host:

```bash
GROUND_WIFI=wlan1
sudo nmcli connection add type wifi ifname "$GROUND_WIFI" \
  con-name 3ds-ground ssid WARG-3DS wifi.mode ap \
  wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn \
  ipv4.method manual ipv4.addresses 10.42.3.1/24 \
  ipv4.never-default yes ipv6.method disabled
sudo nmcli --ask connection up 3ds-ground
```

On the airside host:

```bash
AIR_WIFI=wlan1
sudo nmcli connection add type wifi ifname "$AIR_WIFI" \
  con-name 3ds-air ssid WARG-3DS wifi.mode infrastructure \
  wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn \
  ipv4.method manual ipv4.addresses 10.42.3.2/24 \
  ipv4.never-default yes ipv6.method disabled
sudo nmcli --ask connection up 3ds-air
```

Use the same WPA2 passphrase on both hosts. If NetworkManager prompts again
after reboot, save the secret in the system profile with `sudo nmtui`.
Check association with `iw dev "$AIR_WIFI" link` and check from ground that
`ip route get 10.42.3.2` uses the ALFA interface and `ping -c 3 10.42.3.2`
gets replies.

Run from `3ds/` on airside:

```bash
ROSBRIDGE_ADDRESS=10.42.3.2 ROS_LOCALHOST_ONLY=1 docker compose up -d --build
```

This example uses local DDS discovery because the required ROS nodes share
the airside host. If the deployment requires remote DDS peers, configure
their network access explicitly. Use the airside firewall to allow TCP 9090
on the ALFA interface from `10.42.3.1` only. The bridge uses the private WPA2
network for access. Its ROS topic allowlist permits publishing only to the two
mission topics and subscribing only to the heartbeat. Check that your installed
Humble rosbridge supports the configured directional and service/action globs
before exposing the listener. The default bind address is `127.0.0.1`, which
also works for same-host SITL. To test over the adapters with a simulated
FCU, set the same `ROSBRIDGE_ADDRESS` on
`docker compose -f compose.sitl.yaml up -d --build` and configure
`SITL_HOST` to point at the simulator.

On ground, run `uv run python -m rosbridge_link status --watch` from
`3ds_groundside/`. Disconnect and reconnect the ALFA and confirm the CLI
reports offline and then online. In SITL, use `--url ws://127.0.0.1:9090` and
check each CLI command with an airside `ros2 topic echo` on its mission topic.
For hardware-only link checks, use the heartbeat with the aircraft disarmed.

### Logs

ROS logs (rclpy logger output and captured node stdout) are written to
`3ds/log/ros/` on the host via the `ROS_LOG_DIR` mount in `compose.yaml`.

## Developer Guide

### Behavior tree

The engine is built with [py_trees_ros](https://py-trees-ros.readthedocs.io/en/latest/).  The tree is composed in `src/engine/engine/manager.py` and ticked every `TICK_PERIOD_MS` milliseconds.

#### Adding a behavior

1. Copy `src/engine/engine/behaviors/template.py`, rename it, and implement the lifecycle methods.
2. Add the new behavior as a child of the root (or a composite) in `create_root()` inside `manager.py`.

#### Behavior lifecycle

| Method | When called | Purpose |
|---|---|---|
| `setup(**kwargs)` | Once, during `tree.setup()` | Create ROS resources (subscriptions, publishers, action clients) |
| `initialise()` | Each time the behavior transitions from IDLE to RUNNING | Reset internal state |
| `update()` | Every tick while RUNNING | Evaluate conditions; return `RUNNING`, `SUCCESS`, or `FAILURE` |
| `terminate(new_status)` | Whenever the behavior exits | Cancel in-behavior actions |

#### Composite types

| Type | Behaviour |
|---|---|
| `Sequence` | Ticks children left-to-right; returns FAILURE on the first FAILURE child, SUCCESS only when all children succeed |
| `Selector` | Ticks children left-to-right; returns SUCCESS on the first SUCCESS child, FAILURE only when all children fail |
| `Parallel` | Ticks all children every tick; uses a `SuccessOnAll` or `SuccessOnOne` policy |

### Blackboard

py_trees provides a global key-value store (the *Blackboard*) shared by all behaviors in the tree.

#### Declaring and using keys

```python
# In __init__
self.blackboard = self.attach_blackboard_client(name=self.name)
self.blackboard.register_key(key="altitude", access=py_trees.common.Access.READ)
self.blackboard.register_key(key="waypoint",  access=py_trees.common.Access.WRITE)

# In initialise / update / terminate
alt = self.blackboard.altitude
self.blackboard.waypoint = (lat, lon)
```

#### Access levels

| Level | Description |
|---|---|
| `READ` | This client may only read the key |
| `WRITE` | This client may read and write |
| `EXCLUSIVE_WRITE` | This client may read and write; all other clients are blocked from writing |

#### Namespacing

Prefix keys with `/`:

```python
self.blackboard.register_key(key="/perception/target", access=py_trees.common.Access.WRITE)
```

#### Setting initial values

To set initial values, create a client in `manager.py` before tree setup:

```python
blackboard = py_trees.blackboard.Client(name="init")
blackboard.register_key(key="altitude", access=py_trees.common.Access.WRITE)
blackboard.altitude = 0.0
```

### ROS integration inside a behavior

The `BehaviourTree` runner passes `rclpy.Node` as the `node` keyword argument to `setup()`:

```python
def setup(self, **kwargs):
    self._node = kwargs["node"]
    self._sub = self._node.create_subscription(Image, "/camera/image_raw", self._cb, 10)
    self._pub = self._node.create_publisher(Twist, "/cmd_vel", 10)
```

Use `self._node` for all ROS 2 calls (subscriptions, publishers, service clients, action clients, timers).
