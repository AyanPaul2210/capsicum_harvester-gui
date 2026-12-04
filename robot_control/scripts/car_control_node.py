#!/usr/bin/env python3
"""
car_control_node.py
===================
Controls the DC car motor (DIR=52, PWM=53 on Arduino) via the
/car_cmd topic, and manages /detection_enabled so the detection
node knows when to scan.

Also controls the steering motor (IN1=30, IN2=32) via /steer_cmd.

Auto Mode
---------
  Loop forever:
    1. Publish /car_cmd = "FORWARD", /detection_enabled = False
    2. Wait 2 seconds
    3. Publish /car_cmd = "STOP",    /detection_enabled = False
    4. Wait up to 10 seconds for /harvest_done = True
       (detection_node_1 publishes this once the full grab/cut/drop/home cycle finishes)
       If harvest_done arrives → restart cycle immediately
       If 10 s pass with nothing → restart cycle anyway
    (detection is gated by /detection_enabled, so YOLO only runs while car is stopped)

Manual Mode
-----------
  W → Drive FORWARD
  S → Drive BACK
  Z → Drive STOP
  A → Steer LEFT
  D → Steer RIGHT
  C → Steer STOP (centre)
  Q → quit node
  /detection_enabled is always True so the harvest system works normally.

NOTE: Arduino must parse "C:FORWARD", "C:BACK", "C:STOP" and
      "ST:LEFT", "ST:RIGHT", "ST:STOP" commands.
      See serial_bridge_node.py for forwarding logic.
"""

import sys
import tty
import termios
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool


# ── Helper: single-char raw keyboard read ────────────────────────────────────

_NO_TTY_WARNED = False


def _get_key_raw(timeout: float = 0.1) -> str:
    """Read one character from stdin without blocking longer than timeout.

    Returns '' when stdin is not a tty (e.g. launched headless from the GUI's
    deploy script). The first call in that scenario logs a single warning so
    the operator can confirm the node is in passive mode rather than crashing.
    """
    global _NO_TTY_WARNED
    fd = sys.stdin.fileno()
    try:
        old = termios.tcgetattr(fd)
    except (termios.error, OSError):
        if not _NO_TTY_WARNED:
            _NO_TTY_WARNED = True
            print('[Manual] no tty available — passive mode (GUI is driving)', flush=True)
        time.sleep(timeout)
        return ''
    try:
        tty.setraw(fd)
        import select
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            return sys.stdin.read(1)
        return ''
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


# ── Node ─────────────────────────────────────────────────────────────────────

class CarControlNode(Node):

    def __init__(self):
        super().__init__('car_control_node')

        # ── Mode parameter (set via launch arg or --ros-args -p car_mode:=manual) ──
        self.declare_parameter('car_mode', 'auto')

        # ── Speed parameter: PWM duty cycle 0-255 sent with every FORWARD/BACK ──
        # Change at launch: car_speed:=150  or  --ros-args -p car_speed:=150
        self.declare_parameter('car_speed', 255)

        # ── Publishers ──────────────────────────────────────────────────────
        self.car_cmd_pub   = self.create_publisher(String, '/car_cmd',   10)
        self.steer_cmd_pub = self.create_publisher(String, '/steer_cmd', 10)
        self.det_enabled_pub = self.create_publisher(Bool, '/detection_enabled', 10)

        # ── Subscriber: harvest_done signal from detection node ─────────────
        self.harvest_done = False
        self.harvest_sub = self.create_subscription(
            Bool,
            '/harvest_done',
            self._harvest_done_cb,
            10
        )

        self.get_logger().info('Car Control Node started.')

    # ── Callback ─────────────────────────────────────────────────────────────

    def _harvest_done_cb(self, msg: Bool):
        if msg.data:
            self.harvest_done = True
            self.get_logger().info('[Auto] Harvest cycle complete → restarting car.')

    # ── Publishers helpers ────────────────────────────────────────────────────

    def _pub_car(self, cmd: str):
        """Publish a drive command. Speed is embedded for FORWARD/BACK: 'FORWARD:200'."""
        speed = self.get_parameter('car_speed').value
        # Embed speed only for motion commands, not for STOP
        if cmd in ('FORWARD', 'BACK'):
            payload = f'{cmd}:{speed}'
        else:
            payload = cmd   # 'STOP' needs no speed
        msg = String()
        msg.data = payload
        self.car_cmd_pub.publish(msg)
        self.get_logger().info(f'[Car] → {payload}')

    def _pub_steer(self, cmd: str):
        """Publish a steering command: LEFT, RIGHT, or STOP."""
        msg = String()
        msg.data = cmd
        self.steer_cmd_pub.publish(msg)
        self.get_logger().info(f'[Steer] → {cmd}')

    def _pub_detection(self, enabled: bool):
        msg = Bool()
        msg.data = enabled
        self.det_enabled_pub.publish(msg)

    # ── Mode loops ────────────────────────────────────────────────────────────

    def run_auto(self):
        """Blocking loop for Auto mode. Call from the main thread."""
        self.get_logger().info(
            '[Auto] Starting Auto mode: FORWARD 2s → STOP → detect 10s → repeat.'
        )
        try:
            while rclpy.ok():
                # 1. Move forward
                self._pub_detection(False)
                self._pub_car('FORWARD')
                self.get_logger().info('[Auto] Moving for 2 seconds…')
                time.sleep(2)

                # 2. Stop car
                self._pub_car('STOP')
                self.get_logger().info('[Auto] Stopped. Detection window: 10 s.')

                # 3. Enable detection
                self.harvest_done = False
                self._pub_detection(True)

                # 4. Wait up to 10 s for harvest to complete
                deadline = time.time() + 10.0
                while time.time() < deadline and rclpy.ok():
                    if self.harvest_done:
                        break
                    time.sleep(0.1)

                if not self.harvest_done:
                    self.get_logger().info(
                        '[Auto] 10 s passed, nothing harvested. Moving again.'
                    )

                # 5. Disable detection before next move
                self._pub_detection(False)

        except KeyboardInterrupt:
            pass
        finally:
            self._pub_car('STOP')
            self._pub_detection(False)

    def run_manual(self):
        """Blocking loop for Manual mode.

        Steering is HOLD-TO-STEER:
          Hold A → continuous LEFT   | Release → auto STOP
          Hold D → continuous RIGHT  | Release → auto STOP

        Drive is TOGGLE-style (one press, stays active):
          W = Forward   S = Back   Z = Stop

        Terminal key-repeat (~30 ms) is used to detect 'held'.
        If no repeat arrives within STEER_RELEASE_TIMEOUT the key is 'released'.
        """
        STEER_RELEASE_TIMEOUT = 0.15   # seconds — tune down if sluggish, up if too twitchy

        self.get_logger().info(
            '[Manual] Drive: HOLD W=Forward HOLD S=Back | Steer: HOLD A=Left HOLD D=Right | Q=Quit'
        )
        self._pub_detection(True)

        last_steer_key  = None   # 'a' or 'd'
        last_steer_time = 0.0
        steer_active    = False

        last_drive_key  = None   # 'w' or 's'
        last_drive_time = 0.0
        drive_active    = False

        try:
            while rclpy.ok():
                # Read with short timeout so release detection stays snappy
                key = _get_key_raw(timeout=0.05)
                key_lower = key.lower()

                # ── Drive (hold-to-activate) ────────────────────────────────
                if key_lower in ('w', 's'):
                    last_drive_key = key_lower
                    last_drive_time = time.time()
                    if not drive_active:
                        drive_active = True
                        self._pub_car('FORWARD' if key_lower == 'w' else 'BACK')
                    # while held, repeats keep updating last_drive_time but
                    # we don't re-publish every repeat to avoid spamming serial

                # ── Steer (hold-to-activate) ────────────────────────────────
                elif key_lower in ('a', 'd'):
                    last_steer_key  = key_lower
                    last_steer_time = time.time()
                    if not steer_active:
                        steer_active = True
                        self._pub_steer('LEFT' if key_lower == 'a' else 'RIGHT')
                    # while held, repeats keep updating last_steer_time but
                    # we don't re-publish every repeat to avoid spamming serial

                # ── Quit ────────────────────────────────────────────────────
                elif key_lower == 'q' or key == '\x03':
                    self.get_logger().info('[Manual] Quit requested.')
                    break

                # ── Auto-release steer when key is no longer held ───────────
                if steer_active and (time.time() - last_steer_time) > STEER_RELEASE_TIMEOUT:
                    steer_active = False
                    last_steer_key = None
                    self._pub_steer('STOP')
                    self.get_logger().info('[Steer] Key released → STOP')

                # ── Auto-release drive when key is no longer held ───────────
                if drive_active and (time.time() - last_drive_time) > STEER_RELEASE_TIMEOUT:
                    drive_active = False
                    last_drive_key = None
                    self._pub_car('STOP')
                    self.get_logger().info('[Drive] Key released → STOP')

        except KeyboardInterrupt:
            pass
        finally:
            self._pub_car('STOP')
            self._pub_steer('STOP')
            self._pub_detection(True)


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = CarControlNode()

    # Spin ROS callbacks in a background thread so the main thread
    # can block on keyboard reads / sleep loops.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    # Give publishers a moment to connect
    time.sleep(0.5)

    # Read mode from ROS parameter (set via launch file arg or --ros-args -p)
    mode = node.get_parameter('car_mode').value.strip().lower()
    node.get_logger().info(f'Car Control starting in mode: {mode.upper()}')

    try:
        if mode == 'auto':
            node.run_auto()
        elif mode == 'manual':
            print('\n' + '='*55)
            print(' CAR CONTROL — MANUAL MODE')
            print('='*55)
            print('  DRIVE  :  HOLD W = Forward   HOLD S = Back')
            print('  STEER  :  HOLD A = Left      HOLD D = Right')
            print('  SYSTEM :  Q = Quit')
            print('='*55)
            node.run_manual()
        else:
            node.get_logger().error(
                f'Unknown car_mode "{mode}". Use "auto" or "manual".')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
