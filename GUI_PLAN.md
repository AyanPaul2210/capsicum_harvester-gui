# capsicum_harvester desktop GUI

A PySide6 app on your laptop that replaces the current SSH + xterm workflow.
Talks to the Pi 5 over Tailscale via rosbridge (control), MJPEG (camera), and
Tailscale SSH (docker lifecycle).

## Stack

| Concern              | Choice                              | Why                                                                 |
|----------------------|-------------------------------------|---------------------------------------------------------------------|
| GUI framework        | PySide6 (Qt for Python, LGPL)       | Single Python process, runs roslibpy inline, mature on Windows.      |
| ROS transport        | rosbridge_suite + roslibpy          | One TCP/9090 WebSocket; no DDS multicast (WireGuard has none).       |
| Camera transport     | web_video_server (MJPEG, TCP/8080)  | Bandwidth-friendly over Tailscale; renders in QWebEngineView.        |
| Pi shell access      | `tailscale ssh` (subprocess)        | No SSH keys to manage; auth is by Tailscale ACL.                     |
| Disconnect handling  | Auto-reconnect, greyed buttons      | Backoff 1 s → 5 s; controls disable, last-known state shown stale.   |
| Repo location        | `gui/` subfolder in this repo       | Topic contracts stay in sync with the nodes that define them.        |
| Run target           | `python -m gui` (no exe, no wheel)  | Single user, single laptop. Add packaging if and when needed.        |

## Architecture

```
LAPTOP (Windows)                            PI 5  (Tailscale 100.111.18.27)
══════════════════════                      ════════════════════════════════════
┌── PySide6 GUI ─────────┐                  ┌── Host OS ────────────────────────┐
│ Connection bar         │                  │  tailscaled  (TCP 22 SSH)         │
│  ● rosbridge :9090     │                  │  dockerd                          │
│  ● mjpeg     :8080     │                  │  ┌── caprobo container ─────────┐ │
│  ● tailscale ssh       │                  │  │ rosbridge_websocket :9090    │ │
│                        │                  │  │ web_video_server    :8080    │ │
│ ┌── Docker tab ──────┐ │  tailscale ssh   │  │                              │ │
│ │ [Start][Stop][Logs]│─┼──TCP 22 SSH─────▶│  │ ros2 launch harvester...     │ │
│ │ tail -f live ◀─────┼─┤                  │  │   detection_node_1           │ │
│ └────────────────────┘ │                  │  │   ik_solver_node             │ │
│                        │                  │  │   serial_bridge_node         │ │
│ ┌── Drive tab ───────┐ │  WebSocket JSON  │  │   car_control_node           │ │
│ │  ╔══════════╗      │ │  ws TCP 9090     │  │                              │ │
│ │  ║ E-STOP   ║      │─┼──/car_cmd───────▶│  │   /dev/ttyACM0               │ │
│ │  ╚══════════╝      │ │  /steer_cmd      │  │       │                      │ │
│ │       W            │ │                  │  │       ▼                      │ │
│ │     A S D          │ │  /robot_is_busy  │  │   Arduino Mega               │ │
│ │       Z   C        │◀┼──/joint_states───┤  │                              │ │
│ └────────────────────┘ │                  │  └──────────────────────────────┘ │
│                        │                  │                                    │
│ ┌── Camera tab ──────┐ │  HTTP MJPEG      │                                    │
│ │ QWebEngineView     │◀┼──TCP 8080────────┤                                    │
│ │ http://pi:8080/... │ │                  │                                    │
│ └────────────────────┘ │                  │                                    │
└────────────────────────┘                  └────────────────────────────────────┘
```

## File / module layout

```
gui/
├── README.md                  # how to launch from Windows
├── requirements.txt           # PySide6, roslibpy, twisted, autobahn
├── __main__.py                # entry: python -m gui
├── main.py                    # QApplication, MainWindow, tab switching
├── config.py                  # TAILSCALE_IP, ROSBRIDGE_PORT, MJPEG_PORT,
│                              # DOCKER_CONTAINER_NAME, IMAGE_TOPIC, ...
├── comms/
│   ├── __init__.py
│   ├── ros_client.py          # roslibpy wrapper. Owns the reconnect loop,
│   │                          # exposes Qt signals: connected, disconnected,
│   │                          # message(topic, data). One QThread.
│   ├── ssh_runner.py          # subprocess wrapper around `tailscale ssh`.
│   │                          # Streams stdout/stderr line-by-line into a
│   │                          # Qt signal for the docker log view.
│   └── health.py              # 1-Hz pings: TCP connect to 9090 and 8080,
│                              # plus `tailscale status --json` parse.
├── widgets/
│   ├── __init__.py
│   ├── connection_bar.py      # 3 LEDs across the top: rosbridge, mjpeg, ssh.
│   ├── docker_panel.py        # Start/Stop/Restart/Logs. QPlainTextEdit log.
│   ├── drive_panel.py         # E-STOP + 3x3 button grid + speed slider.
│   │                          # Captures W/S/Z/A/D/C keypresses when focused.
│   ├── camera_panel.py        # QWebEngineView pointed at the MJPEG URL.
│   └── status_panel.py        # /robot_is_busy lamp + /joint_states bars.
└── resources/
    └── styles.qss             # E-STOP red, disabled-grey, LED states.
```

State flow:
- `MainWindow` constructs a single `RosClient` (in its own thread) and a single `SshRunner`.
- All widgets subscribe to `RosClient` Qt signals; only the drive panel and the docker panel emit commands back.
- `health.py` drives the connection bar; when rosbridge goes red, drive_panel disables every button except E-STOP (which becomes a no-op locally and re-fires on reconnect).

## Phase 1 — SSH + docker control end-to-end

**Status: complete.** Start, Stop and live log streaming all work end-to-end from the GUI. Stop now also halts the running launch (kills `car_control_node` / `detection_node_1` and writes `C:STOP` / `ST:STOP` directly to `/dev/ttyACM0`) before tearing the container down, so the Arduino's drive output is no longer left latched after shutdown.

**Goal:** From the laptop, click Start → the `caprobo` container is running on the Pi with the harvester launch already up, and live logs scroll in the GUI. Click Stop → container is gone. No ROS topics yet.

**Pi-side prep (one-time):**
1. Install Tailscale SSH on the Pi if not already (`sudo tailscale up --ssh`); confirm with `tailscale ssh <user>@100.111.18.27` from the laptop.
2. Add `deploy/start_pi.sh` to this repo (committed, copied to Pi via `git pull`):
   ```bash
   #!/bin/bash
   xhost +local:root
   docker rm -f caprobo 2>/dev/null
   docker run -d --name caprobo --privileged --net=host \
       -e DISPLAY=$DISPLAY \
       -v /tmp/.X11-unix:/tmp/.X11-unix \
       -v /dev:/dev \
       -v ~/ros2_ws:/root/ros2_ws \
       caprobo \
       bash -c "source /opt/ros/humble/setup.bash && \
                source /root/ros2_ws/install/setup.bash && \
                ros2 launch robot_control harvester.launch.py"
   ```
3. `deploy/stop_pi.sh`: `docker stop caprobo && docker rm caprobo`.

**GUI work:**
1. `gui/comms/ssh_runner.py`: `QProcess` running `tailscale ssh user@100.111.18.27 'bash -lc "<cmd>"'`. Pipes stdout/stderr line-by-line; emits `line(str, level)` signals.
2. `gui/widgets/docker_panel.py`: three buttons (Start, Stop, Restart) → `ssh_runner.run("./capsicum_harvester/deploy/start_pi.sh")` etc. A "Logs" button runs `docker logs -f caprobo` and streams the output.
3. `gui/widgets/connection_bar.py`: SSH LED green if `tailscale ssh user@... 'true'` returns 0 within 2 s.


## Phase 2 — first ROS 2 topic round-tripping (E-STOP)

**Status: complete.** rosbridge LED goes green within ~5 s of Start; the Status tab's ROBOT BUSY lamp ticks at the bridge's 20 Hz publish rate; clicking E-STOP shows the three publish lines in the docker log pane and the matching `Sending Car Command: C:STOP`, `Sending Steering Command: ST:STOP`, `Sending Servo Command: S2:1500` in `docker logs caprobo` on the Pi.

Two issues fixed during phase 2 worth recording for future debugging:
- Twisted's reactor is a process-wide singleton — recreating `roslibpy.Ros` on each reconnect raised `ReactorNotRestartable`. `RosClient` now keeps one `Ros` instance and only calls `terminate()` at shutdown.
- On roslibpy 1.x, `Ros.connect()` alone does not establish the connection until something blocks on the manager's `_ready_event`. The worker uses `Ros.run(timeout=5)` (which is `connect() + wait_for_ready()`) per attempt, clearing the event first so a stale flag doesn't return instantly.

**Goal:** Press the GUI E-STOP and see `C:STOP` printed in the docker log on the Pi. One topic, one direction, all the moving parts of rosbridge/roslibpy proven.

**Pi-side change:**
1. Add `ros-humble-rosbridge-suite` to the `caprobo` image (one-time `apt install` + `docker commit caprobo`, per existing README maintenance flow).
2. Append a rosbridge node to `robot_control/launch/harvester.launch.py`:
   ```python
   Node(package='rosbridge_server', executable='rosbridge_websocket',
        parameters=[{'port': 9090}], output='screen'),
   ```
3. Pi firewall: `sudo ufw allow in on tailscale0 to any port 9090` (and 8080 for phase 3). If no ufw, skip — Tailscale ACLs are the only access path.

**GUI work:**
1. `gui/comms/ros_client.py`:
   - `roslibpy.Ros(host='100.111.18.27', port=9090)` in a `QThread`.
   - Reconnect loop with backoff (1 s → 2 s → 4 s → cap 5 s) — Tailscale tunnels typically reestablish in <5 s after roaming.
   - Emit Qt signals `connected()`, `disconnected()`, `message(topic, payload)`.
2. Subscribe to `/robot_is_busy` (Bool) on connect — proves messages flow Pi→laptop. Drive a small lamp in `status_panel.py`.
3. `gui/widgets/drive_panel.py`:
   - `QPushButton` styled big-red `E-STOP`. On click, publish `std_msgs/String` `STOP` to `/car_cmd` and `/steer_cmd`, plus `S2:1500` to `/servo_cmd`. Disabled while rosbridge is red.

**Verification (phase 2):**
- Connection bar rosbridge LED turns green within 2 s of phase-1 Start completing.
- E-STOP click → laptop log shows `publishing /car_cmd: STOP`; Pi `docker logs -f caprobo` shows `[INFO] [serial_bridge_node]: Sending Car Command: C:STOP`.
- `/robot_is_busy` lamp updates at the publish rate of `serial_bridge_node` (every 50 ms per `serial_bridge_node.py:88`).
- Pull Tailscale down → rosbridge LED red within 3 s, drive_panel buttons disable, E-STOP button stays focusable but logs "queued (offline)" and does not retry-fire on reconnect (matches "no offline queue" UX choice — fail-safe over fail-eager for a robot).

## Phase 3 — full controls + camera + GUI-side auto cycle

**Status: implementation in place; awaiting on-Pi verification.** All GUI work below is committed; Pi-side changes are in `harvester.launch.py`, `car_control_node.py`, `deploy/start_pi.sh` and `detection_node_1.py`. To finish phase 3 on the Pi, the `caprobo` image still needs `apt install ros-humble-web-video-server` + `docker commit caprobo` before the next launch (rosbridge was already baked in for phase 2). Verification checklist below remains the gate.

**Goal:** Default boot is **manual**: the GUI is the sole driver of the car. W/S/Z/A/D/C work, the speed slider tunes PWM, and a separate **AUTO CYCLE** toggle runs the FORWARD-2 s → STOP-and-detect-N s loop on the GUI side (early-break on `/harvest_done`). MJPEG of annotated YOLO frames, joint-state monitor, and status indicators all live.

**Pi-side changes:**
1. `robot_control/launch/harvester.launch.py`: drop `prefix='xterm -e'` from the manual-mode car_control_node entry (lines 89-103). The single non-conditional manual entry stays — it just runs inline now.
2. `robot_control/scripts/car_control_node.py`: wrap `_get_key_raw`'s `termios.tcgetattr(fd)` in `try/except (termios.error, OSError)` (lines 50-65). On failure, log once `[Manual] no tty available — passive mode (GUI is driving)` and return `''` from every read. The rest of `run_manual()` then loops harmlessly without ever publishing.
3. `deploy/start_pi.sh`: change the `ros2 launch` line to `ros2 launch robot_control harvester.launch.py car_mode:=manual` (line 25). This is the new default boot.
4. Add `ros-humble-web-video-server` to the image (one-time `apt install` + `docker commit`); add a `web_video_server` Node to `harvester.launch.py` on port 8080:
   ```python
   Node(package='web_video_server', executable='web_video_server',
        parameters=[{'port': 8080, 'address': '0.0.0.0'}], output='screen'),
   ```
5. Edit `detection_node_1.py` to also publish a `sensor_msgs/CompressedImage` named `/detection_image_annotated` — draw the YOLO segmentation mask + target marker on the BGR frame, JPEG-encode, publish at the existing 10 Hz timer rate. ~30 lines; reuses the existing `np.array` frame and the YOLO `result.plot()` helper.

**GUI work:**
1. `gui/widgets/drive_panel.py` — replace the phase-2 stub with:
   - **Drive grid** (3x3 button layout): W/S/Z map to `/car_cmd` (`FORWARD:<speed>` / `BACK:<speed>` / `STOP`); A/D/C map to `/steer_cmd` (`LEFT` / `RIGHT` / `STOP`). Toggle-style — single press latches FORWARD until Z, matching `car_control_node.run_manual()` semantics. Keyboard shortcuts on the same letters when the panel has focus.
   - **Speed slider** (0–255, default 200) — value embedded in `FORWARD:<n>` / `BACK:<n>` (the serial bridge already accepts this form, see `serial_bridge_node.py:178`). Same value drives the AUTO CYCLE FORWARD command.
   - **AUTO CYCLE toggle** + **wait-seconds spinbox** (default 10, range 1-60). When toggled on:
     1. Publish `/detection_enabled = False`, `/car_cmd = FORWARD:<speed>`. Log `[AutoCycle] FORWARD <speed> for 2 s`.
     2. After 2 s (`QTimer.singleShot(2000)`): publish `/car_cmd = STOP`, `/detection_enabled = True`. Log `[AutoCycle] STOP, detect window <wait> s`.
     3. Wait up to `<wait>` seconds (`QTimer.singleShot(wait*1000)`), short-circuited by a `/harvest_done = True` message.
     4. On wait expiry or harvest signal: publish `/detection_enabled = False` and loop back to step 1.
     5. When toggled off: cancel any pending `QTimer`s, publish `/car_cmd = STOP` and `/detection_enabled = False` once, log `[AutoCycle] stopped`.

     Implementation note: use `QTimer.singleShot` chains, not a worker thread or `time.sleep()` — keeps everything on the GUI thread, makes the Stop button instant. E-STOP click also cancels the cycle.
   - **Disable rule:** when rosbridge LED goes red, all drive buttons + AUTO CYCLE disable; E-STOP stays focusable (logs "queued (offline)" same as today).
2. `gui/widgets/camera_panel.py` (new): `QWebEngineView` pointing at `http://100.111.18.27:8080/stream?topic=/detection_image_annotated&type=mjpeg&quality=70`. Reload button on top.
3. `gui/widgets/status_panel.py` — add subscriptions:
   - `/joint_states` `sensor_msgs/JointState` → render five horizontal bars of joint angles (degrees). Stale state greys out when rosbridge is down (reuse the existing stale-rendering pattern).
   - `/detection_enabled` `std_msgs/Bool` → small lamp showing whether YOLO is currently scanning (useful for verifying the auto-cycle's detection window).
   - `/harvest_done` `std_msgs/Bool` → exposed as a public Qt signal `harvest_done` so DrivePanel's auto-cycle loop can early-break its wait without spinning up its own subscription. Wire it in `main.py`.

**Verification (phase 3):**
- Click Start → docker logs show `Car Control starting in mode: MANUAL` (not AUTO) and no `xterm` errors.
- Drive tab: W moves the car, S backs it, Z stops; A/D steer, C centres. Confirmed by physical motion + matching `serial_bridge` log lines.
- Speed slider at 100 → Pi log shows `Sending Car Command: C:FORWARD:100`.
- **AUTO CYCLE on** with wait=10 → Pi log shows the same `FORWARD:255 → STOP → 10s wait → FORWARD:255` cadence the old auto mode produced. Drop a capsicum in front of YOLO during the wait → `harvest_done` arrives, the cycle restarts within ~100 ms (vs. waiting the full 10 s).
- **AUTO CYCLE off** mid-cycle → car stops immediately at the next QTimer tick (worst case ~50 ms).
- **E-STOP during AUTO CYCLE** → cycle cancels, three publish lines as in phase 2, no further cycle ticks fire.
- Camera tab: live annotated feed at the slider value, ~10 fps. Open the same URL in the laptop browser to sanity-check it's not a Qt issue.
- Status panel: `/joint_states` bars move during a real harvest cycle; `/detection_enabled` lamp toggles in lock-step with AUTO CYCLE phase transitions; everything freezes and greys out when rosbridge LED goes red.
- `tailscale status --json` shows ~RX bytes climbing during MJPEG playback; CPU on the Pi stays under 80 % (RealSense + YOLO is the dominant cost).

## Tailscale-specific risks (and what to do about them)

| Risk                                              | Mitigation                                                                 |
|---------------------------------------------------|----------------------------------------------------------------------------|
| WireGuard has **no multicast / broadcast**, so FastDDS default discovery silently fails. | Avoid native ROS 2 on the laptop entirely. rosbridge sidesteps this completely. |
| WireGuard MTU is typically **1280** on Tailscale; full-resolution `sensor_msgs/Image` fragments badly. | Always publish `CompressedImage` (JPEG) for the camera. MJPEG over HTTP fragments cleanly. |
| Tailscale roaming (laptop changes WiFi) breaks live TCP sessions for 3–10 s. | Reconnect backoff capped at **5 s**, not minutes. WS subscriptions re-fire on reconnect; user sees a brief LED flicker. |
| `100.111.18.27` is reachable only when both endpoints are up on the tailnet. There is no fallback. | Connection bar makes liveness explicit (3 LEDs); E-STOP button visibly disables when red, so the user is never surprised. |
| **rosbridge has no auth by default.** Anyone on your tailnet could publish to `/car_cmd` and drive the robot. | Lock down at the Tailscale ACL: only `tag:laptop` may reach `tag:robot:9090,8080`. Add `acls.json` snippet to deploy/. |
| Container restart loses the rosbridge socket; Pi USB (`/dev/ttyACM0`) needs `chmod 666` after re-enumeration. | Bake `chmod 666 /dev/ttyACM0` into `deploy/start_pi.sh` before launching ROS. |
| Tailscale's MagicDNS is occasionally stale right after a reconnect. | Hardcode the raw `100.111.18.27` IP in `gui/config.py`, never use the hostname. |
| MJPEG over WireGuard inside a noisy WiFi adds 100–300 ms glass-to-glass; not safe for tele-driving at speed. | Slider defaults to a conservative speed (100/255). Document this; don't tele-drive at full speed. |
| `tailscale ssh` requires `--ssh` enabled on the Pi and `tag:robot` in the ACL — if not configured, every Start click silently fails. | Phase 1 health check runs `tailscale ssh user@... 'true'` once on launch; if non-zero, GUI shows a one-time banner with the exact `tailscale up --ssh` command to run on the Pi. |

## Out of scope (call out explicitly so we don't drift)

- No harvest-cycle / servo / target_pose / param-tuning buttons (deferred; trivial to add as separate panels later because rosbridge is generic).
- No PyInstaller / wheel packaging.
- No Dockerfile in this repo (the `caprobo` image stays externally-built and committed on the Pi, matching the current README workflow).
- No native ROS 2 on the laptop. If you ever want `rqt`, run it inside a separate WSL2 + DDS unicast peers setup; outside the GUI's responsibility.
