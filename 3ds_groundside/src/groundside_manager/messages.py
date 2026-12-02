"""Reading the messages drones send, and building the ones groundside sends back."""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any

from utils.src.types import Attitude, Coordinate


class MessageType(str, Enum):
    REGISTER = "REGISTER"
    DRONE_STATE = "DRONE_STATE"
    COMMAND_ACK = "COMMAND_ACK"
    LOCATION_COMMAND = "LOCATION_COMMAND"


@dataclass(frozen=True)
class Register:
    drone_id: str
    vehicle_type: str


@dataclass(frozen=True)
class DroneStateReport:
    drone_id: str
    task_id: str | None
    mission_state: str
    position: Coordinate
    orientation: Attitude


@dataclass(frozen=True)
class CommandAck:
    drone_id: str
    task_id: str
    accepted: bool


def _text(value: Any) -> str:
    if not isinstance(value, str):
        raise TypeError(f"expected text, got {value!r}")
    return value


def _number(value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"expected a number, got {value!r}")
    if not math.isfinite(value):
        raise ValueError(f"expected a finite number, got {value!r}")
    return float(value)


def parse(raw: str | bytes) -> Register | DroneStateReport | CommandAck:
    """Read one message from a drone. Raises ValueError if it is malformed."""
    try:
        message = json.loads(raw)
        kind = message["type"]
        drone_id = _text(message["drone_id"])
        payload = message["payload"]

        if kind == MessageType.REGISTER:
            return Register(drone_id, _text(payload["vehicle_type"]))

        if kind == MessageType.DRONE_STATE:
            task_id = payload["task_id"]
            position = payload["position"]
            orientation = payload["orientation"]
            return DroneStateReport(
                drone_id=drone_id,
                task_id=None if task_id is None else _text(task_id),
                mission_state=_text(payload["mission_state"]),
                position=Coordinate(
                    lat=_number(position["latitude"]),
                    lon=_number(position["longitude"]),
                    alt=_number(position["altitude"]),
                ),
                orientation=Attitude(
                    roll=_number(orientation["roll"]),
                    pitch=_number(orientation["pitch"]),
                    yaw=_number(orientation["yaw"]),
                    rollspeed=0.0,  # drones don't send rotational speeds
                    pitchspeed=0.0,
                    yawspeed=0.0,
                ),
            )

        if kind == MessageType.COMMAND_ACK:
            accepted = payload["accepted"]
            if not isinstance(accepted, bool):
                raise TypeError(f"expected true or false, got {accepted!r}")
            return CommandAck(drone_id, _text(payload["task_id"]), accepted)
    except (KeyError, TypeError) as error:
        raise ValueError(f"missing or invalid field: {error!r}") from error

    raise ValueError(f"unknown message type {kind!r}")


def location_command(
    drone_id: str, task_id: str, target: Coordinate, yaw: float
) -> str:
    """Build a LOCATION_COMMAND as JSON text."""
    return json.dumps(
        {
            "type": MessageType.LOCATION_COMMAND.value,
            "drone_id": drone_id,
            "timestamp": time.time(),
            "payload": {
                "task_id": task_id,
                "target": {
                    "latitude": target.lat,
                    "longitude": target.lon,
                    "altitude": target.alt,
                },
                "orientation": {"yaw": yaw},
            },
        },
        allow_nan=False,
    )
