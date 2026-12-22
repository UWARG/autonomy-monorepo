"""Load sensor port configuration from sensor_ports.yaml."""

from pathlib import Path

import yaml

_CONFIG_PATH = Path(__file__).parent / "sensor_ports.yaml"
with open(_CONFIG_PATH, "r", encoding="utf-8") as f:
    _cfg = yaml.safe_load(f)

CAMERA_PORTS = _cfg["camera_ports"]
RANGE_FINDER_PORTS = _cfg["range_finder_ports"]
