#!/usr/bin/env bash
# Run on the Pi. Brings up the caprobo container detached, with the
# harvester launch already running inside it. Idempotent.

set -euo pipefail

if [ -n "${DISPLAY:-}" ]; then
    xhost +local:root >/dev/null 2>&1 || true
fi

# Make /dev/ttyACM0 writable. Add the user to 'dialout' on the Pi so this
# is automatic; otherwise it's a best-effort no-op.
chmod 666 /dev/ttyACM0 2>/dev/null || true

docker rm -f caprobo >/dev/null 2>&1 || true

docker run -d --name caprobo --privileged --net=host \
    -e DISPLAY="${DISPLAY:-:0}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v /dev:/dev \
    -v "$HOME/ros2_ws:/root/ros2_ws" \
    caprobo \
    bash -c "source /opt/ros/humble/setup.bash && \
             source /root/ros2_ws/install/setup.bash && \
             ros2 launch robot_control harvester.launch.py car_mode:=manual"

echo "caprobo started; tail with: docker logs -f caprobo"
