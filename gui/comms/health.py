"""SSH + rosbridge liveness probes. Phase 3 will add an MJPEG check."""
from __future__ import annotations

import pathlib
import socket

from PySide6.QtCore import QObject, QProcess, QThread, QTimer, Signal

from .. import config

_KEY = str(pathlib.Path(__file__).parent / "gui_id_ed25519")


class _PortPing(QThread):
    """Single TCP-connect probe on a worker thread (so the GUI never blocks)."""
    result = Signal(bool)

    def __init__(self, host: str, port: int, timeout_s: float, parent=None):
        super().__init__(parent)
        self._host = host
        self._port = port
        self._timeout = timeout_s

    def run(self) -> None:
        ok = False
        try:
            with socket.create_connection((self._host, self._port), timeout=self._timeout):
                ok = True
        except OSError:
            ok = False
        self.result.emit(ok)


class HealthMonitor(QObject):
    ssh_state       = Signal(bool)  # True = reachable, False = not
    rosbridge_state = Signal(bool)  # True = TCP/9090 accepts, False = not
    mjpeg_state     = Signal(bool)  # True = TCP/8080 accepts, False = not

    def __init__(self, interval_ms: int = 5000, parent=None):
        super().__init__(parent)
        self._timer = QTimer(self)
        self._timer.setInterval(interval_ms)
        self._timer.timeout.connect(self._tick)

        self._proc: QProcess | None = None
        self._timeout: QTimer | None = None
        self._handled = False
        self._last_state: bool | None = None

        # rosbridge port probe runs on its own faster cadence so the LED
        # tracks Tailscale roams quickly. Spawned anew each tick.
        self._ros_timer = QTimer(self)
        self._ros_timer.setInterval(1500)
        self._ros_timer.timeout.connect(self._ros_tick)
        self._ros_ping: _PortPing | None = None
        self._last_ros_state: bool | None = None

        # MJPEG (web_video_server) probe — slower cadence; the stream itself
        # also acts as a liveness signal once the user opens the camera tab.
        self._mjpeg_timer = QTimer(self)
        self._mjpeg_timer.setInterval(2500)
        self._mjpeg_timer.timeout.connect(self._mjpeg_tick)
        self._mjpeg_ping: _PortPing | None = None
        self._last_mjpeg_state: bool | None = None

    def start(self) -> None:
        self._tick()
        self._timer.start()
        self._ros_tick()
        self._ros_timer.start()
        self._mjpeg_tick()
        self._mjpeg_timer.start()

    def stop(self) -> None:
        self._timer.stop()
        self._ros_timer.stop()
        self._mjpeg_timer.stop()
        if self._proc and self._proc.state() != QProcess.NotRunning:
            self._proc.kill()
        if self._ros_ping is not None:
            self._ros_ping.quit()
            self._ros_ping.wait(500)
        if self._mjpeg_ping is not None:
            self._mjpeg_ping.quit()
            self._mjpeg_ping.wait(500)

    # --- single probe ---------------------------------------------------
    def _tick(self) -> None:
        if self._proc and self._proc.state() != QProcess.NotRunning:
            return  # previous probe still running; skip this tick
        target = f"{config.PI_USER}@{config.TAILSCALE_IP}"
        self._handled = False
        self._proc = QProcess(self)
        self._proc.finished.connect(self._on_finished)
        self._proc.errorOccurred.connect(self._on_error)
        self._timeout = QTimer(self)
        self._timeout.setSingleShot(True)
        self._timeout.timeout.connect(self._on_timeout)
        self._timeout.start(config.HEALTH_CHECK_TIMEOUT_MS)
        self._proc.start("ssh", [
            "-i", _KEY,
            "-o", "StrictHostKeyChecking=no",
            "-o", "PasswordAuthentication=no",
            target, "--", "true",
        ])

    def _on_finished(self, exit_code: int, _status) -> None:
        if self._handled:
            return
        self._handled = True
        if self._timeout:
            self._timeout.stop()
        self._emit(exit_code == 0)

    def _on_error(self, _err) -> None:
        if self._handled:
            return
        self._handled = True
        if self._timeout:
            self._timeout.stop()
        self._emit(False)

    def _on_timeout(self) -> None:
        if self._handled:
            return
        self._handled = True
        if self._proc and self._proc.state() != QProcess.NotRunning:
            self._proc.kill()
        self._emit(False)

    def _emit(self, ok: bool) -> None:
        if ok != self._last_state:
            self._last_state = ok
            self.ssh_state.emit(ok)

    # --- rosbridge TCP probe -------------------------------------------
    def _ros_tick(self) -> None:
        if self._ros_ping is not None and self._ros_ping.isRunning():
            return
        self._ros_ping = _PortPing(
            config.TAILSCALE_IP, config.ROSBRIDGE_PORT, timeout_s=1.5, parent=self,
        )
        self._ros_ping.result.connect(self._on_ros_result)
        self._ros_ping.start()

    def _on_ros_result(self, ok: bool) -> None:
        if ok != self._last_ros_state:
            self._last_ros_state = ok
            self.rosbridge_state.emit(ok)

    # --- MJPEG TCP probe -----------------------------------------------
    def _mjpeg_tick(self) -> None:
        if self._mjpeg_ping is not None and self._mjpeg_ping.isRunning():
            return
        self._mjpeg_ping = _PortPing(
            config.TAILSCALE_IP, config.MJPEG_PORT, timeout_s=1.5, parent=self,
        )
        self._mjpeg_ping.result.connect(self._on_mjpeg_result)
        self._mjpeg_ping.start()

    def _on_mjpeg_result(self, ok: bool) -> None:
        if ok != self._last_mjpeg_state:
            self._last_mjpeg_state = ok
            self.mjpeg_state.emit(ok)
