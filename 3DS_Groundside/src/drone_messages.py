"""Messages that drones send to the Groundside Drone State Manager."""

from __future__ import annotations

from typing import Optional, Union

import msgspec
from utils.src.messages import PositionPayload


class OrientationPayload(msgspec.Struct):
    roll: float  # radians
    pitch: float
    yaw: float


class RegisterPayload(msgspec.Struct):
    vehicle_type: str  # e.g. "QUADCOPTER"


class DroneStatePayload(msgspec.Struct):
    mission_state: str
    position: PositionPayload
    orientation: OrientationPayload
    # Optional, not "str | None": msgspec can't read "|" annotations on Python 3.9
    task_id: Optional[str] = None  # noqa: UP045


class RegisterMessage(msgspec.Struct, tag_field="type", tag="REGISTER"):
    drone_id: str
    timestamp: float
    payload: RegisterPayload


class DroneStateMessage(msgspec.Struct, tag_field="type", tag="DRONE_STATE"):
    drone_id: str
    timestamp: float
    payload: DroneStatePayload


DroneMessage = Union[RegisterMessage, DroneStateMessage]
