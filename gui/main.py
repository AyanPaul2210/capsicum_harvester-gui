import sys
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QPainter, QPixmap
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QTabWidget, QVBoxLayout, QWidget,
)

from . import config
from .comms.health import HealthMonitor
from .comms.ros_client import RosClient
from .widgets.arm_panel import ArmPanel
from .widgets.camera_panel import CameraPanel
from .widgets.connection_bar import ConnectionBar
from .widgets.docker_panel import DockerPanel
from .widgets.drive_panel import DrivePanel
from .widgets.status_panel import StatusPanel


class _BgWidget(QWidget):
    """Central widget that paints the faded screenshot background."""

    def __init__(self, parent=None):
        super().__init__(parent)
        _path = Path(__file__).parent / "resources" / "bg.png"
        self._bg = QPixmap(str(_path)) if _path.exists() else QPixmap()

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#000000"))
        if not self._bg.isNull():
            scaled = self._bg.scaled(
                self.size(), Qt.IgnoreAspectRatio, Qt.SmoothTransformation
            )
            p.setOpacity(0.50)
            p.drawPixmap(0, 0, scaled)
        p.end()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("capsicum_harvester GUI")
        self.resize(1100, 720)

        central = _BgWidget()
        layout = QVBoxLayout(central)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)

        # Connection indicators ride in the top-right corner of the tab
        # strip — tiny dots, full status revealed via tooltip on hover.
        self.bar = ConnectionBar()
        self.tabs.setCornerWidget(self.bar, Qt.TopRightCorner)

        self.ros = RosClient(config.TAILSCALE_IP, config.ROSBRIDGE_PORT)

        self.docker = DockerPanel()
        self.drive  = DrivePanel(self.ros)
        self.status = StatusPanel(self.ros)
        self.camera = CameraPanel(self.ros)
        self.arm    = ArmPanel(self.ros)
        self.tabs.addTab(self.docker, "Docker")
        self.tabs.addTab(self.drive,  "Drive")
        self.tabs.addTab(self.arm,    "Arm")
        self.tabs.addTab(self.camera, "Camera")
        self.tabs.addTab(self.status, "Status")

        self.setCentralWidget(central)

        self.health = HealthMonitor()
        self.health.ssh_state.connect(self.bar.set_ssh)
        self.health.rosbridge_state.connect(self._on_rosbridge_port)
        self.health.mjpeg_state.connect(self.bar.set_mjpeg)
        self.health.start()

        # The bar's rosbridge LED reflects the actual WebSocket handshake,
        # not just the TCP probe — a green LED means subscribe/publish work.
        self.ros.connected.connect(lambda: self.bar.set_rosbridge(True))
        self.ros.connected.connect(self._sync_detection)
        self.ros.disconnected.connect(lambda: self.bar.set_rosbridge(False))

        # E-STOP / drive / auto-cycle / manual-arm log lines surface in
        # the docker log so there's one audit trail.
        self.drive.log_line.connect(self.docker.append_external)
        self.arm.log_line.connect(self.docker.append_external)

        # Status panel re-emits /harvest_done as a Qt signal; the drive
        # panel's auto-cycle uses it to early-break the detect window.
        self.status.harvest_done.connect(self.drive.on_harvest_done)

        # Coordinated detection enablement gating
        self.drive.auto_state_changed.connect(self._sync_detection)
        self.arm.mode_changed.connect(self._sync_detection)

        self.ros.start()

        self.statusBar().showMessage(
            f"Pi: {config.PI_USER}@{config.TAILSCALE_IP}  "
            f"(override with $env:PI_USER / $env:PI_HOST / $env:PI_REPO_PATH)"
        )

    def _sync_detection(self) -> None:
        if not self.ros.is_connected():
            return

        # Check Arm control mode (default is manual)
        arm_auto = self.arm.btn_mode_auto.isChecked()

        # Check Car auto cycle state
        car_auto_running = self.drive._auto_running
        car_auto_phase = self.drive._auto_phase

        effective_enabled = False
        if arm_auto:
            if car_auto_running:
                # Only enable detection during the stopped/detect phase of the car's cycle
                effective_enabled = (car_auto_phase == "detect")
            else:
                # Enable detection statically if the car is NOT in auto cycle (passive/stopped)
                effective_enabled = True

        # Publish target state
        self.ros.publish("/detection_enabled", "std_msgs/Bool", {"data": bool(effective_enabled)})

        # Log state update in the audit trail
        state_str = "ENABLED" if effective_enabled else "DISABLED"
        reason = "Arm Auto & Car Stationary" if (arm_auto and not car_auto_running) else (
            "Arm Auto & Car Detecting" if (arm_auto and car_auto_running and car_auto_phase == "detect") else (
                "Car Moving" if (arm_auto and car_auto_running and car_auto_phase == "forward") else "Arm Manual"
            )
        )
        self.docker.append_external(f"[Detection Gate] Sync: {state_str} ({reason})", "info")

    def _on_rosbridge_port(self, ok: bool) -> None:
        # If the TCP port goes away, mark the LED red immediately even if
        # the WebSocket close event hasn't fired yet (Tailscale roams).
        if not ok:
            self.bar.set_rosbridge(False)

    def closeEvent(self, event):
        try:
            self.health.stop()
            self.ros.stop()
        finally:
            super().closeEvent(event)


def run() -> None:
    app = QApplication(sys.argv)
    qss = Path(__file__).parent / "resources" / "styles.qss"
    if qss.exists():
        app.setStyleSheet(qss.read_text(encoding="utf-8"))
    w = MainWindow()
    w.show()
    sys.exit(app.exec())
