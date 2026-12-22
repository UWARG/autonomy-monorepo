# SITL Plus

SITL Plus runs a PyBullet world and ArduCopter 4.7.2 in one Docker container.

![SITL Plus Rerun demo](gifs/Adobe%20Express%20-%202026-07-07%2000-23-54.gif)

## Start and stop

From the monorepo, run the simulator with WARG CLI. The first run builds the
image. MAVLink is available on TCP `5762` once ArduCopter starts.

```bash
warg run sitl-plus run
```

Press Ctrl+C to stop the foreground run, or bring it down from another terminal.

```bash
warg run sitl-plus compose-down
```

## Connect airside or 3DS

Select `camera_type=sitl_plus` to publish simulated RGB frames on
`camera/image_raw`. Either stack can connect to SITL Plus on the same host with
its existing MAVLink port.

```bash
CAMERA_TYPE=sitl_plus warg run airside sitl -- --build
# Or use the 3DS stack
CAMERA_TYPE=sitl_plus warg run 3ds sitl -- --build
```

In PowerShell, set `$env:CAMERA_TYPE = "sitl_plus"` before running the chosen
WARG command. The camera receiver listens on TCP `6000` by default. Set
`CAMERA_PORT=6002` to use the forward camera. When airside runs on another
machine, set `SENSOR_HOST` on the simulator to that machine's address and
`SITL_HOST` on airside to the simulator's address.

| Data | Endpoint |
| --- | --- |
| MAVLink for airside or 3DS | Inbound TCP `5762` on the simulator |
| Ground control station MAVLink | Outbound UDP `14550` to the Docker host |
| Downward and forward cameras | Outbound TCP `6000` and `6002` to `SENSOR_HOST` |
| Downward range finder | Outbound UDP `6004` to `SENSOR_HOST` |
| Pose telemetry | Outbound UDP `4000` to `SENSOR_HOST` |

`SENSOR_HOST` defaults to `host.docker.internal`. Camera frames carry two
big-endian 32-bit payload lengths, followed by JPEG RGB and optional 16-bit PNG
depth in centimetres. Camera and range finder settings come from
`src/sensor_ports.yaml`. Restart the container after editing that file.

## Optional visualization and example mission

To enable visualization, start the Rerun viewer on the host.

```bash
warg run sitl-plus rerun
```

Then set `RERUN_URL` for the simulator.

```bash
RERUN_URL=rerun+http://host.docker.internal:9876/proxy warg run sitl-plus run
```

In PowerShell, set `$env:RERUN_URL = "rerun+http://host.docker.internal:9876/proxy"`
before running the simulator. The viewer uses its own dependencies.

To fly the sample mission with a standalone MAVLink client, run the example
against the simulator with the airside and 3DS stacks stopped.

```bash
warg run sitl-plus rerun_airside
```

## Physics and logs

The entrypoint waits for PyBullet to load the scene and bind UDP `9002`
before starting ArduCopter. ArduCopter sends motor PWM over the
[JSON SITL interface](https://ardupilot.org/dev/docs/sitl-with-JSON.html).
The physics loop steps the Iris model, replies with IMU and pose, and samples
the cameras and range finder at their configured rates.

Follow both processes from another terminal.

```bash
warg run sitl-plus logs
```

The container also writes `pybullet.log` and `sim_vehicle.log` to its Compose
logs volume.
