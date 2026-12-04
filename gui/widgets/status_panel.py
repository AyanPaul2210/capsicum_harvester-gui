"""Phase 3 status panel - Redesigned with custom widgets and coordinated layout.

Subscribes to:
  /robot_is_busy        std_msgs/Bool         (~20 Hz from serial_bridge_node)
  /detection_enabled    std_msgs/Bool         (auto-cycle phase indicator)
  /joint_states         sensor_msgs/JointState (current arm angles)
  /harvest_done         std_msgs/Bool         (re-emitted as Qt signal so the
                                               drive panel's auto-cycle can early-break)

Greys out when rosbridge goes red — the values shown are the last known.
"""
from __future__ import annotations

import math
import time
from typing import Iterable

from PySide6.QtCore import Qt, QTimer, Signal, QPointF, QRectF
from PySide6.QtGui import (
    QBrush, QColor, QFont, QImage, QLinearGradient, QPainter, QPainterPath,
    QPen, QPixmap, QTextCursor,
)
from PySide6.QtWidgets import (
    QFrame, QGroupBox, QHBoxLayout, QLabel,
    QPlainTextEdit, QVBoxLayout, QWidget,
)


_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5")
_DEG_RANGE = 180


def _rad_to_deg(rad: float) -> float:
    return rad * 180.0 / math.pi


# ── Zero-Dependency Geometric FK Solver ───────────────────────────
class FKCalculator:
    """Pure-python geometric FK solver matching PoE space-frame math precisely.
    Requires ZERO external libraries (no numpy) for absolute portability.
    """
    def __init__(self):
        self.l1 = 0.182644
        self.l2 = 0.22112
        self.l3 = 0.128
        self.l4 = 0.095
        self.l5 = 0.041
        self.ee_offset = 0.1

    def fk(self, theta: list[float]) -> tuple[float, float, float]:
        theta1, theta2, theta3, theta4, theta5 = theta

        # Total rotation angles about space X-axis
        alpha2 = theta2
        alpha3 = theta2 - theta3
        alpha5 = theta2 - theta3 - theta5

        # Coordinates in the Y-Z plane (X-rotation)
        y3 = -self.l2 * math.sin(alpha2)
        z3 = self.l1 + self.l2 * math.cos(alpha2)

        y5 = y3 - (self.l3 + self.l4) * math.sin(alpha3)
        z5 = z3 + (self.l3 + self.l4) * math.cos(alpha3)

        y_ee = y5 - (self.l5 + self.ee_offset) * math.sin(alpha5)
        z_ee = z5 + (self.l5 + self.ee_offset) * math.cos(alpha5)

        # Rotate by Joint 1 about Z:
        x = -y_ee * math.sin(theta1)
        y = y_ee * math.cos(theta1)
        z = z_ee

        return x, y, z


# ── Status Badge ───────────────────────────────────────────────────
class _StatusBadge(QLabel):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAlignment(Qt.AlignCenter)
        self.setFixedWidth(100)
        self.setFixedHeight(24)
        self.setFont(QFont("JetBrains Mono", 8.5, QFont.Bold))
        self.set_state("unknown")

    def set_state(self, state: str) -> None:
        if state == "busy":
            self.setText("BUSY")
            self.setStyleSheet("""
                background: rgba(255, 159, 10, 0.18);
                color: #FF9F0A;
                border: 1px solid rgba(255, 159, 10, 0.4);
                border-radius: 12px;
            """)
        elif state == "scanning":
            self.setText("SCANNING")
            self.setStyleSheet("""
                background: rgba(52, 199, 89, 0.18);
                color: #34C759;
                border: 1px solid rgba(52, 199, 89, 0.4);
                border-radius: 12px;
            """)
        elif state == "paused":
            self.setText("PAUSED")
            self.setStyleSheet("""
                background: rgba(255, 255, 255, 0.05);
                color: #8e8e93;
                border: 1px solid rgba(255, 255, 255, 0.10);
                border-radius: 12px;
            """)
        elif state == "unknown":
            self.setText("OFFLINE")
            self.setStyleSheet("""
                background: rgba(255, 255, 255, 0.05);
                color: #5a5a60;
                border: 1px solid rgba(255, 255, 255, 0.08);
                border-radius: 12px;
            """)
        else:
            self.setText(state.upper())
            self.setStyleSheet("""
                background: rgba(255, 255, 255, 0.05);
                color: #8e8e93;
                border: 1px solid rgba(255, 255, 255, 0.10);
                border-radius: 12px;
            """)


# ── Custom Joint Bar with Centred Zero and Limits Warning ────────
class _JointBar(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumWidth(260)
        self.setFixedHeight(16)
        self._val = 0.0
        self._stale = False

    def set_value(self, val: float | None, stale: bool = False) -> None:
        self._val = val
        self._stale = stale
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)

        rect = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        h = 8.0  # track height
        y = (rect.height() - h) / 2
        track_rect = QRectF(rect.left(), y, rect.width(), h)

        # 1. Background track
        track_color = QColor(255, 255, 255, 12 if not self._stale else 6)
        p.setBrush(QBrush(track_color))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(track_rect, h / 2, h / 2)

        w = track_rect.width()
        cx = track_rect.left() + w / 2

        # 2. Paint soft warning zones at limits (-180 / +180 deg)
        warn_w = w * 0.12
        if warn_w > 0:
            # Left red warning
            left_grad = QLinearGradient(track_rect.left(), 0, track_rect.left() + warn_w, 0)
            left_grad.setColorAt(0, QColor("#FF453A"))
            left_grad.setColorAt(1, QColor(0, 0, 0, 0))
            p.save()
            p.setBrush(QBrush(left_grad))
            p.setClipRect(track_rect)
            p.drawRect(QRectF(track_rect.left(), y, warn_w, h))
            p.restore()

            # Right red warning
            right_grad = QLinearGradient(track_rect.right() - warn_w, 0, track_rect.right(), 0)
            right_grad.setColorAt(0, QColor(0, 0, 0, 0))
            right_grad.setColorAt(1, QColor("#FF453A"))
            p.save()
            p.setBrush(QBrush(right_grad))
            p.setClipRect(track_rect)
            p.drawRect(QRectF(track_rect.right() - warn_w, y, warn_w, h))
            p.restore()

        # 3. Paint center tick
        p.setPen(QPen(QColor(255, 255, 255, 75), 1.0, Qt.SolidLine))
        p.drawLine(QPointF(cx, rect.top() - 1), QPointF(cx, rect.bottom() + 1))

        # 4. Active filled portion
        if self._val is not None:
            percent = self._val / 180.0
            percent = max(-1.0, min(1.0, percent))

            fill_x1 = cx
            fill_x2 = cx + (w / 2) * percent

            fill_w = abs(fill_x2 - fill_x1)
            fill_left = min(fill_x1, fill_x2)

            if fill_w > 0:
                fill_rect = QRectF(fill_left, y, fill_w, h)
                accent = QColor("#6E8FE8" if not self._stale else "#5a5a60")
                p.setBrush(QBrush(accent))
                p.setPen(Qt.NoPen)

                p.save()
                p.setClipPath(self._get_clip_path(track_rect, h / 2))
                p.drawRect(fill_rect)
                p.restore()

                # Value marker tip
                p.setBrush(QBrush(QColor("#ffffff")))
                p.drawEllipse(QPointF(fill_x2, y + h / 2), 3.5, 3.5)

        p.end()

    def _get_clip_path(self, rect: QRectF, radius: float) -> QPainterPath:
        path = QPainterPath()
        path.addRoundedRect(rect, radius, radius)
        return path


# ── Joint Row Widget ───────────────────────────────────────────────
class _JointRow(QWidget):
    """Name | progress bar (-180..+180°) | numeric readout."""

    def __init__(self, name: str, parent=None):
        super().__init__(parent)
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        self._lbl = QLabel(name)
        self._lbl.setMinimumWidth(54)
        self._lbl.setObjectName("jointLabel")
        row.addWidget(self._lbl)
        self._bar = _JointBar()
        row.addWidget(self._bar, 1)
        self._val = QLabel("—")
        self._val.setObjectName("metric")
        self._val.setMinimumWidth(64)
        self._val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(self._val)

    def set_value(self, deg: float | None, *, stale: bool = False) -> None:
        self._bar.set_value(deg, stale)
        if deg is None:
            self._val.setText("—")
        else:
            self._val.setText(f"{deg:+6.1f}°")


# ── Cartesian Axis block widget ────────────────────────────────────
class _AxisBlock(QFrame):
    def __init__(self, axis_name: str, parent=None):
        super().__init__(parent)
        self.setObjectName("axisCard")
        self.setStyleSheet("""
            QFrame#axisCard {
                background: rgba(255, 255, 255, 0.04);
                border: 1px solid rgba(255, 255, 255, 0.08);
                border-radius: 8px;
            }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(4)
        layout.setAlignment(Qt.AlignCenter)

        self._title = QLabel(f"{axis_name} AXIS")
        self._title.setFont(QFont("Inter", 8, QFont.Bold))
        self._title.setStyleSheet("color: #8e8e93; letter-spacing: 1.5px;")
        self._title.setAlignment(Qt.AlignCenter)
        layout.addWidget(self._title)

        self._arrow = QLabel("—")
        self._arrow.setFont(QFont("Inter", 11))
        self._arrow.setStyleSheet("color: #5a5a60;")
        self._arrow.setAlignment(Qt.AlignCenter)
        layout.addWidget(self._arrow)

        self._val = QLabel("—.—— m")
        self._val.setFont(QFont("JetBrains Mono", 15, QFont.Bold))
        self._val.setStyleSheet("color: #6E8FE8;")
        self._val.setAlignment(Qt.AlignCenter)
        layout.addWidget(self._val)

    def set_value(self, val: float | None) -> None:
        if val is None:
            self._val.setText("—.—— m")
            self._arrow.setText("—")
            self._arrow.setStyleSheet("color: #5a5a60;")
        else:
            self._val.setText(f"{val:+.3f} m")
            if val > 0.005:
                self._arrow.setText("▲")
                self._arrow.setStyleSheet("color: #34C759;")
            elif val < -0.005:
                self._arrow.setText("▼")
                self._arrow.setStyleSheet("color: #FF453A;")
            else:
                self._arrow.setText("◀ ▶")
                self._arrow.setStyleSheet("color: #FF9F0A;")


# ── MAIN STATUS PANEL ──────────────────────────────────────────────
class StatusPanel(QWidget):
    BUSY_TOPIC = "/robot_is_busy"
    BUSY_TYPE  = "std_msgs/Bool"
    DET_TOPIC  = "/detection_enabled"
    DET_TYPE   = "std_msgs/Bool"
    JOINT_TOPIC = "/joint_states"
    JOINT_TYPE  = "sensor_msgs/JointState"
    HARVEST_TOPIC = "/harvest_done"
    HARVEST_TYPE  = "std_msgs/Bool"

    # Re-emitted Bool=True so DrivePanel's auto-cycle can early-break.
    harvest_done = Signal()

    def __init__(self, ros_client, parent=None):
        super().__init__(parent)
        self._ros = ros_client
        self._stale = False
        self._fk_calc = FKCalculator()

        self._busy_value: bool | None = None
        self._busy_rx: float | None = None
        self._det_value: bool | None = None
        self._det_rx: float | None = None
        self._joint_values: dict[str, float] = {}
        self._joint_rx: float | None = None

        # Root layout is a vertical container
        root = QVBoxLayout(self)
        root.setContentsMargins(20, 20, 20, 20)
        root.setSpacing(16)

        # Main 2-column grid area
        columns_layout = QHBoxLayout()
        columns_layout.setSpacing(20)

        # ─── LEFT COLUMN: System Status & Logs ───────────────────────
        self.left_box = QGroupBox("System Status & Logs")
        self.left_box.setObjectName("section")
        left_layout = QVBoxLayout(self.left_box)
        left_layout.setContentsMargins(16, 20, 16, 16)
        left_layout.setSpacing(14)

        # State badges row
        badges_layout = QHBoxLayout()
        badges_layout.setSpacing(16)

        # Robot Busy Badge
        busy_container = QHBoxLayout()
        busy_container.setSpacing(8)
        lbl_busy_title = QLabel("ROBOT:")
        lbl_busy_title.setFont(QFont("Inter", 8.5, QFont.Bold))
        lbl_busy_title.setStyleSheet("color: #a0a0b0; letter-spacing: 1px;")
        self.busy_badge = _StatusBadge()
        busy_container.addWidget(lbl_busy_title)
        busy_container.addWidget(self.busy_badge)
        badges_layout.addLayout(busy_container)

        # Detection Badge
        det_container = QHBoxLayout()
        det_container.setSpacing(8)
        lbl_det_title = QLabel("DETECTION:")
        lbl_det_title.setFont(QFont("Inter", 8.5, QFont.Bold))
        lbl_det_title.setStyleSheet("color: #a0a0b0; letter-spacing: 1px;")
        self.det_badge = _StatusBadge()
        det_container.addWidget(lbl_det_title)
        det_container.addWidget(self.det_badge)
        badges_layout.addLayout(det_container)
        badges_layout.addStretch(1)
        left_layout.addLayout(badges_layout)

        # Scrollable dark terminal box
        self.terminal_log = QPlainTextEdit()
        self.terminal_log.setObjectName("logView")
        self.terminal_log.setReadOnly(True)
        self.terminal_log.setMaximumBlockCount(100)
        self.terminal_log.setPlaceholderText("Listening for live ROS2 topics and events...")
        left_layout.addWidget(self.terminal_log, 1)

        columns_layout.addWidget(self.left_box, 1)

        # ─── RIGHT COLUMN: Stacked Telemetry & Cartesian ───────────────
        right_widget = QWidget()
        right_layout = QVBoxLayout(right_widget)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(20)

        # Top Card: Joint Telemetry
        self.joint_box = QGroupBox("Joint Telemetry")
        self.joint_box.setObjectName("section")
        joint_layout = QVBoxLayout(self.joint_box)
        joint_layout.setContentsMargins(16, 20, 16, 16)
        joint_layout.setSpacing(8)
        self._joint_rows = {name: _JointRow(name) for name in _JOINT_NAMES}
        for row in self._joint_rows.values():
            joint_layout.addWidget(row)
        right_layout.addWidget(self.joint_box, 1)

        # Bottom Card: Cartesian XYZ Display
        self.cartesian_box = QGroupBox("End-Effector Cartesian (XYZ)")
        self.cartesian_box.setObjectName("section")
        cartesian_layout = QHBoxLayout(self.cartesian_box)
        cartesian_layout.setContentsMargins(16, 20, 16, 16)
        cartesian_layout.setSpacing(14)

        self._axis_blocks: dict[str, _AxisBlock] = {}
        for axis in ("X", "Y", "Z"):
            block = _AxisBlock(axis)
            cartesian_layout.addWidget(block)
            self._axis_blocks[axis] = block
        right_layout.addWidget(self.cartesian_box, 0)

        columns_layout.addWidget(right_widget, 1)

        root.addLayout(columns_layout, 1)

        # ─── FOOTER ──────────────────────────────────────────────────
        footer_layout = QHBoxLayout()
        footer_layout.setContentsMargins(4, 0, 4, 0)

        self._meta_left = QLabel("topics: /robot_is_busy /detection_enabled /joint_states")
        self._meta_left.setObjectName("hint")
        footer_layout.addWidget(self._meta_left)

        footer_layout.addStretch(1)

        self._heartbeat = QLabel("● Live")
        self._heartbeat.setObjectName("hint")
        self._heartbeat.setStyleSheet("color: #34C759; font-weight: bold; margin-right: 6px;")
        footer_layout.addWidget(self._heartbeat)

        self._meta_right = QLabel("last update: —")
        self._meta_right.setObjectName("hint")
        footer_layout.addWidget(self._meta_right)

        root.addLayout(footer_layout)

        # Connect ROS events
        ros_client.connected.connect(self._on_connected)
        ros_client.disconnected.connect(self._on_disconnected)
        ros_client.message.connect(self._on_message)

        # Refresh Timer
        self._tick = QTimer(self)
        self._tick.setInterval(500)
        self._tick.timeout.connect(self._refresh_meta)
        self._tick.start()

        # Initialize View
        self._refresh_busy()
        self._refresh_detection()
        self._refresh_joints()
        self._update_cartesian()

    # --- ROS lifecycle --------------------------------------------------
    def _on_connected(self) -> None:
        self._stale = False
        self._ros.subscribe(self.BUSY_TOPIC,    self.BUSY_TYPE)
        self._ros.subscribe(self.DET_TOPIC,     self.DET_TYPE)
        self._ros.subscribe(self.JOINT_TOPIC,   self.JOINT_TYPE)
        self._ros.subscribe(self.HARVEST_TOPIC, self.HARVEST_TYPE)
        self._append_log("SYSTEM", "ROSBridge socket connected successfully.")
        self._refresh_busy()
        self._refresh_detection()
        self._refresh_joints()
        self._update_cartesian()

    def _on_disconnected(self) -> None:
        self._stale = True
        self._append_log("SYSTEM", "ROSBridge socket disconnected.")
        self._refresh_busy()
        self._refresh_detection()
        self._refresh_joints()
        self._update_cartesian()

    def _on_message(self, topic: str, payload: dict) -> None:
        now = time.monotonic()
        if topic == self.BUSY_TOPIC:
            new_val = bool(payload.get("data", False))
            changed = (self._busy_value is None or self._busy_value != new_val)
            self._busy_value = new_val
            self._busy_rx = now
            self._stale = False
            self._refresh_busy()
            if changed:
                state_str = "ACTIVE/BUSY" if self._busy_value else "IDLE/STANDBY"
                self._append_log("BUSY", f"state changed -> {state_str}")
        elif topic == self.DET_TOPIC:
            new_val = bool(payload.get("data", False))
            changed = (self._det_value is None or self._det_value != new_val)
            self._det_value = new_val
            self._det_rx = now
            self._stale = False
            self._refresh_detection()
            if changed:
                state_str = "SCANNING" if self._det_value else "PAUSED"
                self._append_log("DETECTION", f"state changed -> {state_str}")
        elif topic == self.JOINT_TOPIC:
            names: Iterable[str] = payload.get("name") or []
            positions: Iterable[float] = payload.get("position") or []
            positions_deg = []
            for n, p in zip(names, positions):
                try:
                    deg = _rad_to_deg(float(p))
                    self._joint_values[n] = deg
                    positions_deg.append(f"{deg:+.1f}")
                except (TypeError, ValueError):
                    continue
            self._joint_rx = now
            self._stale = False
            self._refresh_joints()
            self._update_cartesian()
            
            # Throttled logging to keep the terminal readable (~once per 15 ticks)
            self._joint_log_count = getattr(self, "_joint_log_count", 0) + 1
            if self._joint_log_count % 15 == 0:
                pretty = ", ".join(positions_deg)
                self._append_log("JOINTS", f"positions: [{pretty}]")
        elif topic == self.HARVEST_TOPIC:
            if bool(payload.get("data", False)):
                self.harvest_done.emit()
                self._append_log("HARVEST", "recovering or cycle complete")

    # --- Renderers & Helpers --------------------------------------------
    def _append_log(self, category: str, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        ms = int((time.time() % 1) * 1000)
        formatted = f"<span style='color: #6E8FE8;'>[{ts}.{ms:03d}]</span> <b style='color: #ffffff;'>{category}</b> — <span style='color: #e0e4e8;'>{msg}</span>"
        self.terminal_log.appendHtml(formatted)
        self.terminal_log.moveCursor(QTextCursor.End)

    def _update_cartesian(self) -> None:
        angles = [self._joint_values.get(name) for name in _JOINT_NAMES]
        if any(a is None for a in angles) or self._stale:
            for block in self._axis_blocks.values():
                block.set_value(None)
            return

        theta_rad = [math.radians(a) for a in angles]
        try:
            x_m, y_m, z_m = self._fk_calc.fk(theta_rad)
            self._axis_blocks["X"].set_value(x_m)
            self._axis_blocks["Y"].set_value(y_m)
            self._axis_blocks["Z"].set_value(z_m)
        except Exception:
            for block in self._axis_blocks.values():
                block.set_value(None)

    def _refresh_busy(self) -> None:
        if self._busy_value is None:
            self.busy_badge.set_state("unknown")
        elif self._stale:
            self.busy_badge.set_state("stale")
        else:
            self.busy_badge.set_state("busy" if self._busy_value else "idle")

    def _refresh_detection(self) -> None:
        if self._det_value is None:
            self.det_badge.set_state("unknown")
        elif self._stale:
            self.det_badge.set_state("stale")
        else:
            self.det_badge.set_state("scanning" if self._det_value else "paused")

    def _refresh_joints(self) -> None:
        for name, row in self._joint_rows.items():
            row.set_value(self._joint_values.get(name), stale=self._stale)

    def _refresh_meta(self) -> None:
        latest = max((t for t in (self._busy_rx, self._det_rx, self._joint_rx) if t), default=None)
        if latest is None:
            age = "—"
        else:
            dt = time.monotonic() - latest
            age = f"{dt*1000:.0f} ms ago" if dt < 2 else f"{dt:.1f} s ago"
        self._meta_right.setText(f"last update: {age}")

        # Pulsate the heartbeat label
        self._pulse_state = not getattr(self, "_pulse_state", False)
        if self._pulse_state:
            self._heartbeat.setStyleSheet("color: #34C759; font-weight: bold; margin-right: 6px;")
        else:
            self._heartbeat.setStyleSheet("color: rgba(52, 199, 89, 0.30); font-weight: bold; margin-right: 6px;")
