"""Receive simulated RGB and depth frames from SITL Plus."""

import io
import logging
import socket
import struct
import time

import numpy as np
from PIL import Image

from .abstract_camera import AbstractCamera
from .constants import SIM_DEFAULT_HEIGHT, SIM_DEFAULT_WIDTH
from .frame import CameraFrame

SITL_CAMERA_PORT = 6000
_HEADER = struct.Struct("!II")
_MAX_FRAME_BYTES = 16 * 1024 * 1024
_MAX_PIXELS = 4096 * 4096
_FRAME_TIMEOUT = 2.0


class SitlCamera(AbstractCamera):
    """Listen for length-prefixed JPEG RGB and optional PNG depth frames."""

    def __init__(self, port: int = SITL_CAMERA_PORT) -> None:
        super().__init__(width=SIM_DEFAULT_WIDTH, height=SIM_DEFAULT_HEIGHT)
        if not 0 <= port <= 65535:
            raise ValueError("SITL camera port must be between 0 and 65535")
        self.port = port
        self._listener = None
        self._source = None
        self._buffer = bytearray()
        self._deadline = 0.0

    def initialize_camera(self) -> bool:
        if self._listener is not None:
            return True
        listener = socket.socket()
        try:
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            else:
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(("", self.port))
            listener.listen(1)
            listener.setblocking(False)
        except OSError as error:
            listener.close()
            logging.error("Cannot listen for SITL camera on port %d: %s", self.port, error)
            return False
        self.port = listener.getsockname()[1]
        self._listener = listener
        return True

    def _read_to(self, size: int) -> None:
        while len(self._buffer) < size:
            chunk = self._source.recv(min(65536, size - len(self._buffer)))
            if not chunk:
                raise ConnectionError("SITL camera disconnected")
            self._buffer.extend(chunk)

    def capture_frame(self) -> CameraFrame | None:
        if self._listener is None:
            return None
        try:
            if self._source is None:
                self._source, _ = self._listener.accept()
                self._source.setblocking(False)
                self._deadline = time.monotonic() + _FRAME_TIMEOUT
            self._read_to(_HEADER.size)
            rgb_size, depth_size = _HEADER.unpack_from(self._buffer)
            if rgb_size == 0 or rgb_size + depth_size > _MAX_FRAME_BYTES:
                raise ValueError("Invalid SITL camera frame length")
            self._read_to(_HEADER.size + rgb_size + depth_size)
        except BlockingIOError:
            if self._source is not None and time.monotonic() >= self._deadline:
                self._close_source()
            return None
        except (OSError, ValueError) as error:
            logging.debug("SITL camera stream closed: %s", error)
            self._close_source()
            return None

        frame = self._buffer
        self._buffer = bytearray()
        self._deadline = time.monotonic() + _FRAME_TIMEOUT
        split = _HEADER.size + rgb_size
        try:
            with Image.open(
                io.BytesIO(frame[_HEADER.size:split]), formats=("JPEG",)
            ) as image:
                width, height = image.size
                if width * height > _MAX_PIXELS:
                    return None
                rgb = np.array(image.convert("RGB"))
            if depth_size == 0:
                return CameraFrame(rgb=rgb)
            with Image.open(io.BytesIO(frame[split:]), formats=("PNG",)) as image:
                if image.size != (width, height) or image.mode not in ("I", "I;16"):
                    return None
                depth = np.asarray(image, dtype=np.float32) / 100.0
        except (OSError, ValueError, Image.DecompressionBombError) as error:
            logging.debug("Discarding invalid SITL camera frame: %s", error)
            return None
        return CameraFrame(
            rgb=rgb, depth=depth, centre_depth=float(depth[height // 2, width // 2])
        )

    def run(self) -> None:
        """Poll for frames when started through the background capture API."""
        if not self._running:
            raise RuntimeError("Camera must be started before run().")
        while not self._stop_event.wait(0.01):
            frame = self.capture_frame()
            if frame is not None:
                with self._frame_lock:
                    self._last_frame = frame

    def _close_source(self) -> None:
        if self._source is not None:
            self._source.close()
            self._source = None
        self._buffer.clear()

    def close_camera(self) -> None:
        self._close_source()
        if self._listener is not None:
            self._listener.close()
            self._listener = None
