# Airside

`airside` is a ROS 2 Humble workspace for running the overall auto airside architecture.

## Layout

```text
airside/
├── compose.yaml
├── docker/
│   ├── Dockerfile
│   └── airside_entrypoint.sh
├── src/
│   ├── airside_bringup/      # Launch file that starts the whole system
│   ├── airside_interfaces/   # Custom ROS 2 messages
│   ├── camera/               # camera, triggered_image_publisher
│   ├── comms/                # traffic_listener (AEAC traffic in)
│   ├── engine/               # manager (behavior-tree mission), rc_bridge, heartbeat + mission config
│   └── navigation/           # position_controller
└── warg.toml
```

Packages are grouped by domain; each lists its nodes (executables) above.
Everything is started by `src/airside_bringup/launch/airside.launch.py`
(`ros2 launch airside_bringup airside.launch.py`).

The `camera` package's Python module is `camera_ros`, so it does not shadow the
monorepo `camera` library it wraps.

## Prerequisites

- Docker

## Usage

All commands are available through the warg CLI from the repo root, or by
running `docker compose` directly inside `airside/`.

### Via warg CLI

```bash
warg run airside build          # Build the Docker image
warg run airside compose-up     # Start the engine service (detached)
warg run airside compose-down   # Stop the engine service
warg run airside logs           # Follow service logs
warg run airside test           # Run the test suite
warg run airside shell          # Open an interactive shell in the container
```

### Via docker compose

```bash
docker compose build
docker compose up -d
docker compose down
docker compose logs -f
docker compose run --rm airside bash
```

## Adding a monorepo library

To expose a new monorepo library (e.g. `camera/`) inside the container, add the following lines to the dockerfile:

**`airside/docker/Dockerfile`**
```dockerfile
COPY camera/ /monorepo/camera/
RUN pip install /monorepo/camera
```

## Configuration

| Environment variable | Default | Description |
|---|---|---|
| `ROS_DOMAIN_ID` | `0` | ROS 2 domain ID for DDS discovery isolation |
| `FCU_URL` | `serial:///dev/ttyAMA0:115200` | MAVROS connection to the ArduPilot FCU. SITL: see `compose.sitl.yaml` |
| `AEAC_CONNECTION_TOKEN` | unset | AEAC team token for `traffic_listener`. Required for traffic, so without it lapping holds in place |
| `AEAC_OWN_AIRCRAFT_INDEX` | unset | This aircraft's index in the AEAC traffic feed, if it appears there; it is removed from the obstacles |
| `LAP_COUNT` | `3` | Laps to fly before reconnaissance |

Put the AEAC values in `airside/.env` (gitignored); compose loads it if present.

### Networking

The container runs with `network_mode: host` to ensure direct access
to the host's network interfaces. On Docker Desktop (macOS/Windows), enable
host networking under Settings > Resources > Network, or switch to the 1:1
`ports:` fallback commented in `compose.yaml` if needed.

### Logs

ROS logs (rclpy logger output and captured node stdout) are written to
`airside/log/ros/` on the host via the `ROS_LOG_DIR` mount in `compose.yaml`.

### Flight recording (rosbag)

`engine.launch.py` records the topics in `_RECORDED_TOPICS` to an MCAP rosbag
(zstd compressed) for every run. Bags are written to
`airside/data/bags/airside_<UTC time>/` on the host and split every 5 minutes,
so losing power only costs the last split. Edit `_RECORDED_TOPICS` to change
what is recorded. Raw camera topics are left out because of their size.

```bash
ros2 bag info /ros_ws/data/bags/<bag>   # inside the container
```

Message timestamps are the airside computer's system clock, not GPS time.

#### Pulling bags over a cable

Plug a laptop into the Pi's Ethernet port and download bags with one command.
Works on Linux, macOS and Windows; the laptop only needs Python 3.7+ and the
`ssh`/`sftp` that ship with the OS (on Windows, use `py` or `python` instead
of `python3`). The single file `airside/scripts/pull_bags.py` is enough.

**One-time setup on the Pi** (host OS, not the container):

```bash
sudo bash airside/scripts/setup_bag_link.sh --dry-run   # show what would change
sudo bash airside/scripts/setup_bag_link.sh
```

This puts the Pi's Ethernet port in NetworkManager shared mode: a laptop
plugged into it gets an address automatically and reaches the Pi at
`10.42.0.1`. It stays on across reboots. `--undo` removes it (then reboot to
get normal Ethernet back).

> **Never plug the Pi's Ethernet into a shared network** (lab switch, wall
> jack) while this is set up: it would hand out addresses to everyone there.

**Pulling bags**, from the repo root on the laptop:

```bash
python3 airside/scripts/pull_bags.py --user PI_LOGIN
```

Replace `PI_LOGIN` with the Pi's login name. The first time, type `yes` to
trust the Pi. You'll be asked for the Pi's password twice: once to list the
bags, once to download. Pick bags from the list (`1,3-5`, `1 2` or `all`).
They are saved to `./bags/` (git-ignored). Running the same command again
resumes an interrupted download and skips finished files.

If the repo on the Pi isn't at `~/autonomy-monorepo`, pass the Pi's bags
folder: `--remote-dir /home/PI_LOGIN/<repo>/airside/data/bags`. Use the full
path: a `~` would be expanded on the laptop, not the Pi.

The status column shows `complete`, `recording`, or `incomplete` (the
recorder didn't stop cleanly, e.g. a power cut). Bags without a usable
`metadata.yaml` may need `ros2 bag reindex <bag folder> -s mcap` on a machine
with ROS 2 (e.g. the airside container) before `ros2 bag play`. Bag names are
UTC; the start column is your local time. The Pi has no clock battery, so
names and times can be off after a power cut.

> **Unplug from the drone before `ros2 bag play`.** Replaying while connected
> can send recorded commands (setpoints, abort) to the live drone.

**If it can't connect:**

- Wait ~20 s after plugging in, and check the laptop's Ethernet is set to get
  its address automatically (DHCP). `ping 10.42.0.1` should answer.
- `Permission denied`: wrong `--user` or password.
- `REMOTE HOST IDENTIFICATION HAS CHANGED`: a different or re-flashed Pi.
  Run `ssh-keygen -R 10.42.0.1`.

**Skipping the password:** create a key once with `ssh-keygen -t ed25519`,
then copy it to the Pi. Linux/macOS: `ssh-copy-id PI_LOGIN@10.42.0.1`.
Windows (PowerShell):
`type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh PI_LOGIN@10.42.0.1 "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"`

**Trying it without a drone** (Linux, macOS or WSL, with an SSH server running
locally, e.g. `sudo service ssh start`):

```bash
python3 airside/scripts/make_fake_bags.py "$HOME/fake_bags"
python3 airside/scripts/pull_bags.py --host localhost --remote-dir "$HOME/fake_bags"
```

## Developer Guide

### Behavior tree

The engine is built with [py_trees_ros](https://py-trees-ros.readthedocs.io/en/latest/).  The tree is composed in `src/engine/engine/manager.py` and ticked every `TICK_PERIOD_MS` milliseconds.

#### Mission

1. **Record launch point**: once the pilot arms, the FCU home position (which
   ArduPilot resets at arming) is read back and stored as the landing spot.
2. **Lapping**: fly the waypoints in `config/waypoints.yaml` as a clockwise
   sweep, starting from the side facing the launch point, for `LAP_COUNT` laps.
   A lap ends back at the first waypoint, which also starts the next lap.
3. **Reconnaissance**: the engine commands nothing and waits for the pilot to
   flip the recon-complete RC switch (`RECON_COMPLETE_RC_CHANNEL`). The pilot
   flies (switching out of GUIDED pauses the mission) and captures images on
   manual triggers through `triggered_image_publisher`. Switching back to
   GUIDED with the switch flipped continues to the land phase.
4. **Land**: fly back over the launch point at `RETURN_ALTITUDE_M` and land.

The engine never changes flight mode. The whole mission is wrapped in
`PauseUnlessGuided`: it waits for the pilot to select GUIDED, freezes (keeping
its progress) whenever the pilot switches to any other mode, and resumes when
GUIDED is selected again. The only mode change it causes is the final land
command, which puts the FCU in LAND.

#### Position controller

Behaviors never command MAVROS setpoints directly. `FlyToWaypoint` and
`DescendToLandingPad` publish where they want to go to the always-running
`position_controller` node (`navigation` package), the only publisher of
MAVROS setpoints. At 10 Hz it runs gnc's `obstacle_avoidance.ObstacleAvoider`
(see [gnc/README.md](../gnc/README.md#obstacle-avoidance)) on the target, the
GPS fix and the latest `/aeac/traffic`, and publishes the avoider's next safe
point as a position setpoint (the target itself once within 1 m).

`FlyToWaypoint` sends the stretch of lap route around the target as `path`,
and the controller aims ahead along a centripetal Catmull-Rom spline through it
(`navigation/spline_path.py`). It aims `PATH_LOOKAHEAD_M` ahead on straights, and
keeps aiming at the next waypoint while closing on it until within `CORNER_LOOKAHEAD_M`.

It fails closed. Missing, stale (over 2.5 s), unhealthy or disconnected
traffic, a stale GPS fix or altitude, or no safe path holds the drone at the
position where the hold began. Nothing is published unless the drone is armed
in GUIDED. If the engine stops sending targets for 1.5 s, it holds once where
the drone is and then stops publishing.

| Topic | Type | Direction | Purpose |
|---|---|---|---|
| `/position_controller/target` | `airside_interfaces/PositionTarget` | subscribe | Target `lat`, `lon` and relative `alt` (m), plus an optional `path` through it (with the target at `target_index`) to fly smoothly |
| `/aeac/traffic` | `airside_interfaces/TrafficSnapshot` | subscribe | AEAC traffic to avoid |
| `/mavros/setpoint_raw/global` | `mavros_msgs/GlobalPositionTarget` | publish | Position-only GUIDED setpoint, relative-altitude frame |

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

### Triggered image capture

`triggered_image_publisher` (`src/camera/camera_ros/triggered_image_publisher_node.py`)
caches the latest `/camera/image_raw`, `/mavros/global_position/global` and
`/mavros/imu/data`, and serves them as one bundle on the `/capture_image`
service (`airside_interfaces/srv/CaptureImage`), with the image as JPEG. The
IMS Survey view calls it over rosbridge.

```bash
ros2 service call /capture_image airside_interfaces/srv/CaptureImage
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

### AEAC traffic

`comms/traffic_listener` subscribes to the AEAC competition server and turns
each `traffic` event into one `airside_interfaces/TrafficSnapshot` on
`/aeac/traffic`. A disconnect, bad message or missing token is published as an
unhealthy snapshot with a `reason`.

Airside only receives from AEAC. Our telemetry is sent by the separate
[`aeac_telemetry`](../aeac_telemetry) project, and the IMS subscribes to
traffic on its own connection.
