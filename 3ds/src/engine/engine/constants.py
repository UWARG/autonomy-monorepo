"""Tuning constants for the 3DS engine behaviors."""

# ArduPilot flight mode in which the engine is allowed to command the drone.
# The engine never switches modes itself; the pilot selects GUIDED to hand over.
GUIDED_MODE = "GUIDED"
# ArduPilot flight mode the land command puts the drone in.
LAND_MODE = "LAND"

# Behavior tree tick period, milliseconds.
TICK_PERIOD_MS = 500.0
# Independent safety monitor cadence, decoupled from the mission tree.
SAFETY_MONITOR_PERIOD_S = 0.1
# Single verdict consumed by the tree's safety guard.
SAFETY_STOP_TOPIC = "safety/critical_stop"
# Whether or not to print the tree with Unicode characters on every tick.
UNICODE_TREE_DEBUG = False

# Telemetry shared by the safety monitor and the tree's warning behavior.
MAVROS_STATE_TOPIC = "mavros/state"
MAVROS_GLOBAL_POSITION_TOPIC = "mavros/global_position/global"
MAVROS_REL_ALT_TOPIC = "mavros/global_position/rel_alt"
MAVROS_VELOCITY_TOPIC = "mavros/local_position/velocity_local"
POSITION_TARGET_TOPIC = "position_controller/target"

# MAVLink message IDs the engine needs streamed from the FCU.
MAVLINK_MSG_ID_GLOBAL_POSITION_INT = 33
MAVLINK_MSG_ID_LOCAL_POSITION_NED = 32
MAVLINK_MSG_ID_HOME_POSITION = 242

# Per-message stream rates requested from ArduPilot (message ID -> Hz).
STREAM_RATE_REQUESTS_HZ = {
    MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 10.0,
    # Local velocity feeds the fence's time-to-breach estimate.
    MAVLINK_MSG_ID_LOCAL_POSITION_NED: 10.0,
    # Streamed so the launch point can be read after arming; MAVROS's
    # home_position/req_update service does not return.
    MAVLINK_MSG_ID_HOME_POSITION: 1.0,
}

# Baseline rate for all legacy streams (REQUEST_DATA_STREAM fallback), Hz.
BASELINE_STREAM_RATE_HZ = 4

# How close (meters) counts as having reached a waypoint.
WAYPOINT_ACCEPTANCE_RADIUS_M = 1.0

# Give up on a waypoint if not reached within this many seconds.
WAYPOINT_NAV_TIMEOUT_S = 120.0

# Setpoints below this relative altitude (meters) are rejected.
SETPOINT_MIN_ALTITUDE_M = 2.0

# Give up on a photo if the camera has not saved it within this many seconds.
PHOTO_CAPTURE_TIMEOUT_S = 10.0

# Relative altitude (meters) to climb to on takeoff.
TAKEOFF_ALTITUDE_M = 15.0

# Relative altitude (meters) above which the drone counts as already flying.
TAKEOFF_AIRBORNE_THRESHOLD_M = 2.0

# Takeoff tolerance from target altitude.
TAKEOFF_ALTITUDE_TOLERANCE_M = 1.0

# Relative altitude (meters) to fly back to the launch point at before landing.
RETURN_ALTITUDE_M = 10.0
