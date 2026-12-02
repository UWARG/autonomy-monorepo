"""
Central registry of blackboard key names shared between behaviors.
"""

# Where the drone was armed, at the return altitude; the mission lands here
LAUNCH_POINT = "launch_point"

# The waypoint currently being flown to (a received setpoint, or the launch point)
CURRENT_WAYPOINT = "current_waypoint"

# Horizontal speed (m/s) for current_waypoint; unset or 0 means the autopilot default
CURRENT_WAYPOINT_SPEED = "current_waypoint_speed"