import math

from navigation.speed_limits import resolve_speed

MIN_SPEED_M_S = 1.0
MAX_SPEED_M_S = 10.0


def test_zero_uses_default() -> None:
    assert resolve_speed(0.0, MIN_SPEED_M_S, MAX_SPEED_M_S) == (None, False)


def test_nan_uses_default() -> None:
    assert resolve_speed(math.nan, MIN_SPEED_M_S, MAX_SPEED_M_S) == (None, False)


def test_in_range_unchanged() -> None:
    assert resolve_speed(5.0, MIN_SPEED_M_S, MAX_SPEED_M_S) == (5.0, False)


def test_limits_are_inclusive() -> None:
    assert resolve_speed(1.0, MIN_SPEED_M_S, MAX_SPEED_M_S) == (1.0, False)
    assert resolve_speed(10.0, MIN_SPEED_M_S, MAX_SPEED_M_S) == (10.0, False)


def test_too_fast_clamped_to_max() -> None:
    assert resolve_speed(25.0, MIN_SPEED_M_S, MAX_SPEED_M_S) == (10.0, True)


def test_too_slow_clamped_to_min() -> None:
    assert resolve_speed(0.2, MIN_SPEED_M_S, MAX_SPEED_M_S) == (1.0, True)


def test_negative_clamped_to_min() -> None:
    assert resolve_speed(-3.0, MIN_SPEED_M_S, MAX_SPEED_M_S) == (1.0, True)


def test_infinity_clamped_to_max() -> None:
    assert resolve_speed(math.inf, MIN_SPEED_M_S, MAX_SPEED_M_S) == (10.0, True)
