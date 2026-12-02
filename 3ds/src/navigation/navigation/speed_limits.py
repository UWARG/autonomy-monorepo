"""
Validation and clamping of requested horizontal speeds.
"""

import math


def resolve_speed(
    requested_speed_m_s: float, min_speed_m_s: float, max_speed_m_s: float
) -> "tuple[float | None, bool]":
    """
    Converts a requested horizontal speed into the speed to command.

    requested_speed_m_s: Requested horizontal speed in metres per second.
        0 or NaN means use the autopilot default.
    min_speed_m_s: Lowest allowed speed in metres per second.
    max_speed_m_s: Highest allowed speed in metres per second.

    Return: (speed_m_s, was_clamped). speed_m_s is None when the default should
        be used (0 or NaN). was_clamped is True if the request was outside the limits.
    """
    if math.isnan(requested_speed_m_s) or requested_speed_m_s == 0.0:
        return None, False

    clamped_speed_m_s = min(max(requested_speed_m_s, min_speed_m_s), max_speed_m_s)
    return clamped_speed_m_s, clamped_speed_m_s != requested_speed_m_s
