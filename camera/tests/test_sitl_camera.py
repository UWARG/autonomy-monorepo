"""Loopback checks for SITL Plus camera framing."""

import io
import socket
import struct
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest
from PIL import Image

from src.sitl import SitlCamera


@pytest.fixture
def camera():
    receiver = SitlCamera(port=0)
    assert receiver.initialize_camera()
    try:
        yield receiver
    finally:
        receiver.close_camera()


def test_receive_fragmented_rgb_and_depth(camera):
    rgb = np.random.default_rng(7).integers(0, 256, (720, 1280, 3), dtype=np.uint8)
    rgb[:16, :16] = [200, 10, 40]
    encoded_rgb = io.BytesIO()
    Image.fromarray(rgb).save(encoded_rgb, format="JPEG", quality=90)
    encoded_depth = io.BytesIO()
    Image.fromarray(np.full((720, 1280), 234, dtype=np.uint16)).save(
        encoded_depth, format="PNG"
    )
    jpeg = encoded_rgb.getvalue()
    png = encoded_depth.getvalue()
    assert len(jpeg) + len(png) > 65507
    packet = struct.pack("!II", len(jpeg), len(png)) + jpeg + png

    with socket.create_connection(("127.0.0.1", camera.port), timeout=3) as sender:
        sender.sendall(packet[:3])
        assert camera.capture_frame() is None
        with ThreadPoolExecutor(max_workers=1) as worker:
            sending = worker.submit(sender.sendall, packet[3:])
            deadline = time.monotonic() + 3
            frame = camera.capture_frame()
            while frame is None and time.monotonic() < deadline:
                time.sleep(0.01)
                frame = camera.capture_frame()
            sending.result(timeout=3)

    assert frame is not None
    assert frame.rgb.shape == rgb.shape
    np.testing.assert_allclose(frame.rgb[4, 4], [200, 10, 40], atol=8)
    assert frame.depth.shape == (720, 1280)
    assert frame.centre_depth == pytest.approx(2.34)


def test_rejects_oversized_frame_header(camera):
    assert camera.start()
    try:
        with socket.create_connection(("127.0.0.1", camera.port), timeout=3) as sender:
            sender.sendall(struct.pack("!II", 100_000_000, 0))
            assert sender.recv(1) == b""
        assert camera.get_last_frame() is None
    finally:
        camera.stop()
