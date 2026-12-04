#!/usr/bin/env bash
# Run on the Pi. Halts robot motion, then tears the caprobo container down.
#
# Why this is more aggressive than a plain `docker stop`:
#   - `docker stop` sends SIGTERM and waits a grace period. During that window
#     car_control_node's auto loop will happily complete its current
#     "FORWARD 2s" sleep, which means the Arduino sees a fresh C:FORWARD:255
#     right before serial_bridge dies and the DC drive output is left latched.
#   - `pkill -INT` proved unreliable in practice — even with SIGINT the auto
#     loop sometimes finishes its current iteration before exiting.
#
# The fix:
#   1. SIGKILL the command-source nodes (car_control, detection state
#      machine). KILL is unblockable; nothing finishes its current step.
#   2. Bypass ROS entirely and write C:STOP / ST:STOP straight to
#      /dev/ttyACM0 from inside the container, where pyserial is installed.
#      Multiple openers on a Linux tty are allowed, so this works even if
#      serial_bridge still has the port held; it just races us, and STOP
#      wins because we no longer have any FORWARD source alive.
#   3. docker stop -t 2 — short grace, the nodes are already dead.
#   4. With the container gone, host owns /dev/ttyACM0 — write STOP again
#      as a final safety net.

set -uo pipefail

CONTAINER=caprobo
SERIAL_DEV=/dev/ttyACM0

if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "[stop_pi] killing motion-source nodes inside $CONTAINER..."
    docker exec "$CONTAINER" bash -c '
        pkill -KILL -f car_control_node.py 2>/dev/null && echo "  killed car_control_node"   || echo "  car_control_node not running"
        pkill -KILL -f detection_node_1.py 2>/dev/null && echo "  killed detection_node_1"   || echo "  detection_node_1 not running"
    ' || true

    echo "[stop_pi] writing C:STOP / ST:STOP directly to Arduino..."
    docker exec "$CONTAINER" python3 - <<PY || true
import serial, time, sys
try:
    s = serial.Serial("$SERIAL_DEV", 115200, timeout=1)
    time.sleep(0.05)
    s.write(b"C:STOP\n")
    s.write(b"ST:STOP\n")
    s.flush()
    time.sleep(0.2)
    s.close()
    print("  stop bytes written")
except Exception as e:
    print(f"  direct serial write failed: {e}", file=sys.stderr)
PY
fi

echo "[stop_pi] stopping container..."
docker stop -t 2 "$CONTAINER" >/dev/null 2>&1 || true
docker rm        "$CONTAINER" >/dev/null 2>&1 || true

# With the container gone, nothing else owns the port — write STOP one more
# time from the host as insurance. Guarded so this script also works on
# dev machines without /dev/ttyACM0.
if [ -w "$SERIAL_DEV" ]; then
    echo "[stop_pi] host-side belt-and-suspenders STOP..."
    stty -F "$SERIAL_DEV" 115200 cs8 -cstopb -parenb -ixon -ixoff -crtscts raw -echo 2>/dev/null || true
    printf 'C:STOP\n'  > "$SERIAL_DEV" 2>/dev/null || true
    printf 'ST:STOP\n' > "$SERIAL_DEV" 2>/dev/null || true
fi

echo "caprobo stopped"
