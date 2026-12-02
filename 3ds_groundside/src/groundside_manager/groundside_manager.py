"""
Groundside Drone State Manager: tracks all identified drones and their latest known state.
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import copy
import logging
import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any

from utils.src.types import Attitude, Coordinate
from websockets.asyncio.server import Server, serve
from websockets.exceptions import ConnectionClosed

from .messages import CommandAck, DroneStateReport, Register, location_command, parse

logger = logging.getLogger(__name__)

SEND_TIMEOUT_S = 5.0


class MissionState(Enum):
    """
    What a drone is currently doing. Values match the strings in DRONE_STATE.
    """

    IDLE = "IDLE"
    MOVING = "MOVING"
    ARRIVED = "ARRIVED"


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
    active_task_id: str | None  # the drone's last reported task, kept after ARRIVED
    last_update_timestamp: float | None  # when the last DRONE_STATE arrived, time.time()
    connected: bool


class DroneStateManager:
    """
    Websocket server that registers drones and tracks their states.
    """

    def __init__(self) -> None:
        self._states: dict[str, DroneState] = {}
        self._connections: dict[str, Any] = {}  # drone_id -> websocket (priv)
        # drone_id -> task we sent that the drone hasn't reported back yet
        self._pending_tasks: dict[str, str] = {}
        self._lock = threading.Lock()  # "guards" the dicts across threads to prevent conflicted writing/reading
        self._loop: asyncio.AbstractEventLoop | None = None  # server's event loop

    async def start(self, host: str = "127.0.0.1", port: int = 8765) -> Server:
        """Start listening for drones. Call from the event loop that will run the server."""
        self._loop = asyncio.get_running_loop()
        return await serve(self._handle_connection, host, port)

    # Getters: plain sync methods, safe to call from another thread. return copies.
    def get_drone(self, drone_id: str) -> DroneState | None:
        with self._lock:
            state = self._states.get(drone_id)
            return copy.deepcopy(state) if state is not None else None

    def get_all_drones(self) -> dict[str, DroneState]:
        with self._lock:
            return copy.deepcopy(self._states)

    def get_available_drones(self) -> list[DroneState]:
        """Connected drones that are IDLE or ARRIVED and aren't still receiving a new task"""
        with self._lock:
            return [
                copy.deepcopy(state)
                for state in self._states.values()
                if state.connected
                and state.mission_state in (MissionState.IDLE, MissionState.ARRIVED)
                and state.drone_id not in self._pending_tasks
            ]

    def is_connected(self, drone_id: str) -> bool:
        with self._lock:
            return drone_id in self._connections

    # Sending commands
    async def send_location_command(
        self, drone_id: str, task_id: str, target: Coordinate, yaw: float
    ) -> bool:
        """Runs on the server's event loop. True if sent, False if drone not connected"""
        message = location_command(drone_id, task_id, target, yaw)
        with self._lock:
            websocket = self._connections.get(drone_id)
            if websocket is None:
                return False
            # Until the drone reports this task its old state still looks available
            self._pending_tasks[drone_id] = task_id

        try:
            await websocket.send(message)
        except ConnectionClosed:
            self._clear_pending(drone_id, task_id)
            return False
        return True

    def send_location_command_sync(
        self, drone_id: str, task_id: str, target: Coordinate, yaw: float
    ) -> bool:
        """For callers on another thread (e.g. the scheduler). Bridges to the loop."""
        loop = self._loop
        if loop is None or not loop.is_running():
            return False  # server isn't running

        try:
            current_loop = asyncio.get_running_loop()
        except RuntimeError:
            current_loop = None  # normal: we're on a plain thread
        if current_loop is loop:
            # Waiting here would block the loop that has to do the sending
            raise RuntimeError("On the server's thread, use send_location_command()")

        future = asyncio.run_coroutine_threadsafe(
            self.send_location_command(drone_id, task_id, target, yaw), loop
        )
        try:
            return future.result(timeout=SEND_TIMEOUT_S)
        except concurrent.futures.TimeoutError:
            future.cancel()
            return False

    async def _handle_connection(self, websocket: Any) -> None:
        drone_id = None
        try:
            async for raw in websocket:
                try:
                    message = parse(raw)
                except ValueError as error:
                    logger.warning("Ignoring malformed message: %s", error)
                    continue

                if isinstance(message, Register):
                    if drone_id is not None and drone_id != message.drone_id:
                        logger.warning(
                            "%s tried to register as %s too, ignoring",
                            drone_id,
                            message.drone_id,
                        )
                        continue
                    self._register(message, websocket)
                    drone_id = message.drone_id
                elif message.drone_id != drone_id:
                    # Not registered yet, or claiming to be a different drone
                    logger.warning(
                        "Ignoring %s message from %s for drone %s",
                        type(message).__name__,
                        drone_id,
                        message.drone_id,
                    )
                elif isinstance(message, DroneStateReport):
                    self._update_state(message)
                elif isinstance(message, CommandAck):
                    self._handle_ack(message)
        except ConnectionClosed:
            pass
        finally:
            if drone_id is not None:
                self._disconnect(drone_id, websocket)

    def _register(self, message: Register, websocket: Any) -> None:
        with self._lock:
            state = self._states.get(message.drone_id)
            if state is None:
                self._states[message.drone_id] = DroneState(
                    drone_id=message.drone_id,
                    vehicle_type=message.vehicle_type,
                    position=None,
                    orientation=None,
                    mission_state=MissionState.IDLE,
                    active_task_id=None,
                    last_update_timestamp=None,
                    connected=True,
                )
            else:
                # Known drone reconnecting: keep its old data
                state.vehicle_type = message.vehicle_type
                state.connected = True
            self._connections[message.drone_id] = websocket
            # A task sent just before the drop may never have arrived
            self._pending_tasks.pop(message.drone_id, None)

    def _update_state(self, report: DroneStateReport) -> None:
        # Check this before taking the lock so a bad report changes nothing
        try:
            mission_state = MissionState(report.mission_state)
        except ValueError:
            logger.warning(
                "Ignoring DRONE_STATE from %s: unknown mission state %r",
                report.drone_id,
                report.mission_state,
            )
            return

        with self._lock:
            state = self._states.get(report.drone_id)
            if state is None:
                logger.warning(
                    "Ignoring DRONE_STATE from unregistered drone %s", report.drone_id
                )
                return
            state.position = report.position
            state.orientation = report.orientation
            state.mission_state = mission_state
            state.active_task_id = report.task_id
            state.last_update_timestamp = time.time()
            # The drone reporting our task means it got the command
            if (
                report.drone_id in self._pending_tasks
                and self._pending_tasks[report.drone_id] == report.task_id
            ):
                del self._pending_tasks[report.drone_id]

    def _handle_ack(self, ack: CommandAck) -> None:
        if ack.accepted:
            logger.info("%s accepted %s", ack.drone_id, ack.task_id)
        else:
            logger.warning("%s rejected %s", ack.drone_id, ack.task_id)
            self._clear_pending(ack.drone_id, ack.task_id)

    def _clear_pending(self, drone_id: str, task_id: str) -> None:
        with self._lock:
            if self._pending_tasks.get(drone_id) == task_id:
                del self._pending_tasks[drone_id]

    def _disconnect(self, drone_id: str, websocket: Any) -> None:
        with self._lock:
            # Skip if the drone already reconnected on a newer socket
            if self._connections.get(drone_id) is websocket:
                del self._connections[drone_id]
                self._states[drone_id].connected = False
                self._pending_tasks.pop(drone_id, None)
