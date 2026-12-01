"""Groundside Drone State Manager: tracks all identified drones and their latest known state."""

from __future__ import annotations

import copy
import logging
import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any

import msgspec
from utils.src.types import Attitude, Coordinate
from websockets.asyncio.server import Server, serve
from websockets.exceptions import ConnectionClosed

from .drone_messages import DroneMessage, DroneStateMessage, RegisterMessage

logger = logging.getLogger(__name__)


class MissionState(Enum):
    """
    What a drone is currently doing. Values match the strings in DRONE_STATE.
    """

    IDLE = "IDLE"
    MOVING = "MOVING"
    # TODO: confirm the full list of states with PM


@dataclass
class DroneState:
    """
    Latest known state of one drone. Stored by the manager, sent out as copies.
    """

    drone_id: str
    vehicle_type: str  # Pulled from REGISTER, e.g. "QUADCOPTER"
    position: Coordinate | None  # None until the first DRONE_STATE packet arrives
    orientation: Attitude | None  # None until the first DRONE_STATE packet arrives
    mission_state: MissionState
    active_task_id: str | None
    last_update_timestamp: float | None  # when the last DRONE_STATE arrived, time.time()
    connected: bool


class DroneStateManager:
    """
    Websocket server that registers drones and tracks their states.
    """

    def __init__(self) -> None:
        self._states: dict[str, DroneState] = {}
        self._connections: dict[str, Any] = {}  # drone_id -> websocket
        self._lock = threading.Lock()  # the getters may be called from another thread
        self._decoder = msgspec.json.Decoder(DroneMessage)

    async def start(self, host: str = "127.0.0.1", port: int = 8765) -> Server:
        return await serve(self._handle_connection, host, port)

    # Getters: sync and thread-safe. They return copies.
    def get_drone(self, drone_id: str) -> DroneState | None:
        with self._lock:
            state = self._states.get(drone_id)
            return copy.deepcopy(state) if state is not None else None

    def get_all_drones(self) -> dict[str, DroneState]:
        with self._lock:
            return copy.deepcopy(self._states)

    def get_available_drones(self) -> list[DroneState]:
        """Connected drones with no active task"""
        with self._lock:
            return [
                copy.deepcopy(state)
                for state in self._states.values()
                if state.connected and state.active_task_id is None
            ]

    def is_connected(self, drone_id: str) -> bool:
        with self._lock:
            return drone_id in self._connections

    async def _handle_connection(self, websocket: Any) -> None:
        drone_id = None
        try:
            async for raw in websocket:
                try:
                    message = self._decoder.decode(raw)
                except msgspec.DecodeError as error:
                    logger.warning("Ignoring malformed message: %s", error)
                    continue

                if isinstance(message, RegisterMessage):
                    self._register(message, websocket)
                    drone_id = message.drone_id
                elif isinstance(message, DroneStateMessage):
                    self._update_state(message)
        except ConnectionClosed:
            pass
        finally:
            if drone_id is not None:
                self._disconnect(drone_id, websocket)

    def _register(self, message: RegisterMessage, websocket: Any) -> None:
        with self._lock:
            state = self._states.get(message.drone_id)
            if state is None:
                self._states[message.drone_id] = DroneState(
                    drone_id=message.drone_id,
                    vehicle_type=message.payload.vehicle_type,
                    position=None,
                    orientation=None,
                    mission_state=MissionState.IDLE,
                    active_task_id=None,
                    last_update_timestamp=None,
                    connected=True,
                )
            else:
                # Known drone reconnecting: keep its old data
                state.vehicle_type = message.payload.vehicle_type
                state.connected = True
            self._connections[message.drone_id] = websocket

    def _update_state(self, message: DroneStateMessage) -> None:
        payload = message.payload

        # Parse before taking the lock so a bad message can't leave a drone half-updated
        try:
            mission_state = MissionState(payload.mission_state)
        except ValueError:
            logger.warning("Ignoring DRONE_STATE: unknown mission state %r", payload.mission_state)
            return
        position = Coordinate(
            lat=payload.position.lat, lon=payload.position.lon, alt=payload.position.alt
        )
        orientation = Attitude(
            roll=payload.orientation.roll,
            pitch=payload.orientation.pitch,
            yaw=payload.orientation.yaw,
            rollspeed=0.0,  # not sent in DRONE_STATE
            pitchspeed=0.0,
            yawspeed=0.0,
        )

        with self._lock:
            state = self._states.get(message.drone_id)
            if state is None:
                logger.warning("Ignoring DRONE_STATE from unregistered drone %s", message.drone_id)
                return
            state.position = position
            state.orientation = orientation
            state.mission_state = mission_state
            state.active_task_id = payload.task_id
            state.last_update_timestamp = time.time()

    def _disconnect(self, drone_id: str, websocket: Any) -> None:
        with self._lock:
            # Skip if the drone already reconnected on a newer socket
            if self._connections.get(drone_id) is websocket:
                del self._connections[drone_id]
                self._states[drone_id].connected = False
