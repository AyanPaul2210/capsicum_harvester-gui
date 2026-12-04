import os

TAILSCALE_IP = os.environ.get("PI_HOST", "100.92.55.30")
PI_USER      = os.environ.get("PI_USER", "roboarm")

# Path to this repo on the Pi. The Pi mounts ~/ros2_ws into the container,
# so the repo lives at ~/ros2_ws/src/capsicum_harvester (per detection_node_1.py:44).
PI_REPO_PATH = os.environ.get("PI_REPO_PATH", "$HOME/ros2_ws/src/capsicum_harvester")

CONTAINER_NAME = "caprobo"

# Health probe: how long to wait for `tailscale ssh ... -- true` to come back.
HEALTH_CHECK_TIMEOUT_MS = 2500

# Phase 2/3 will use these.
ROSBRIDGE_PORT = 9090
MJPEG_PORT     = 8080
