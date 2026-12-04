"""Manual arm control — publish raw joint angles to /joint_states.

Matches the message format that detection_node_1.publish_joint_angles
uses (sensor_msgs/JointState with joint1..joint5 in radians). Each
slider edits degrees so the user-facing numbers stay intuitive; the
publish path converts to radians.

Joint ranges encode what the IK solver / mechanics actually allow:
  joint1: ±180°    (base yaw)
  joint2: ±45°     (constrained — see ik_solver_node.py:106)
  joint3: ±180°
  joint4: ±180°    (the solver locks this at 0)
  joint5: ±180°    (the solver locks this at π/2 ≈ 90°)

Presets reuse the exact angles published by the harvest state machine:
  Home : [0, 0,  0, 0, 90]
  Drop : [0, 0, 20, 0, 90]
"""
from __future__ import annotations

import math
import time
from pathlib import Path

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPixmap, qAlpha, qBlue, qGreen, qRed, qRgba
from PySide6.QtWidgets import (
    QButtonGroup, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout,
    QLabel, QPushButton, QSlider, QVBoxLayout, QWidget,
)


# Servo command values — mirror what detection_node_1's state machine uses.
# S1 (gripper, positional):
#   0   = open / release
#   150 = closed / grip
# S2 (cutter, continuous-rotation pulse width):
#   1700 = forward  (closes scissor)
#   1500 = neutral / stop
#   1300 = reverse  (opens scissor)
_S1_OPEN  = 0
_S1_CLOSE = 150
_S2_FWD   = 1700
_S2_STOP  = 1500
_S2_REV   = 1300
# Cut-sequence phase durations (ms) — copied from harvest state machine.
_CUT_FWD_MS     = 11000
_CUT_NEUTRAL_MS = 2000
_CUT_REV_MS     = 5000


_JOINTS = [
    # (name,   min_deg, max_deg, default_deg, tick_interval)
    ("joint1", -180.0,  180.0,    0.0,  30),
    ("joint2",  -45.0,   45.0,    0.0,  15),
    ("joint3", -180.0,  180.0,    0.0,  30),
    ("joint4", -180.0,  180.0,    0.0,  30),
    ("joint5", -180.0,  180.0,   90.0,  30),
]

_PRESETS = {
    "Home  [0, 0, 0, 0, 90]":  [0.0, 0.0,  0.0, 0.0, 90.0],
    "Drop  [0, 0, 20, 0, 90]": [0.0, 0.0, 20.0, 0.0, 90.0],
    "Zero  [0, 0, 0, 0, 0]":   [0.0, 0.0,  0.0, 0.0,  0.0],
}

_RES = Path(__file__).parent.parent / "resources"


def _icon_px(filename: str, size: int, tint: QColor) -> QPixmap:
    """Load a white-background icon, strip the white, and tint dark pixels."""
    src = QImage(str(_RES / filename)).convertToFormat(QImage.Format_ARGB32)
    if src.isNull():
        return QPixmap()
    src = src.scaled(size, size, Qt.KeepAspectRatio, Qt.SmoothTransformation)
    out = QImage(src.size(), QImage.Format_ARGB32)
    out.fill(0)
    for y in range(src.height()):
        for x in range(src.width()):
            c = src.pixel(x, y)
            luma = (qRed(c) * 299 + qGreen(c) * 587 + qBlue(c) * 114) // 1000
            if luma > 210:
                continue
            alpha = min(255, (210 - luma) * 255 // 210)
            out.setPixel(x, y, qRgba(tint.red(), tint.green(), tint.blue(), alpha))
    return QPixmap.fromImage(out)


def _icon_px_color(filename: str, size: int, *, strip_black: bool = False) -> QPixmap:
    """Load a white or black background icon, strip the background, keep original colours.

    Uses squared distance from the background color so anti-aliased edges fade out
    smoothly rather than leaving a visible halo.
    """
    src = QImage(str(_RES / filename)).convertToFormat(QImage.Format_ARGB32)
    if src.isNull():
        return QPixmap()
    src = src.scaled(size, size, Qt.KeepAspectRatio, Qt.SmoothTransformation)
    out = QImage(src.size(), QImage.Format_ARGB32)
    out.fill(0)
    for y in range(src.height()):
        for x in range(src.width()):
            c = src.pixel(x, y)
            r, g, b = qRed(c), qGreen(c), qBlue(c)
            if strip_black:
                dist_sq = r ** 2 + g ** 2 + b ** 2
            else:
                dist_sq = (255 - r) ** 2 + (255 - g) ** 2 + (255 - b) ** 2
            if dist_sq < 1600:      # very close to background → fully transparent
                continue
            elif dist_sq < 6400:    # anti-aliased fringe → fade in
                alpha = int((dist_sq - 1600) / 4800 * 255)
                out.setPixel(x, y, qRgba(r, g, b, alpha))
            else:                   # clearly non-background → full opacity
                out.setPixel(x, y, qRgba(r, g, b, 255))
    return QPixmap.fromImage(out)


def _icon_label(px: QPixmap, text: str) -> QWidget:
    """Small widget: icon + text label side by side."""
    w = QWidget()
    row = QHBoxLayout(w)
    row.setContentsMargins(0, 0, 0, 0)
    row.setSpacing(7)
    ic = QLabel()
    ic.setPixmap(px)
    row.addWidget(ic)
    lbl = QLabel(text)
    row.addWidget(lbl)
    return w


class _JointRow(QWidget):
    """One row: name | slider | spinbox (deg). Slider and spinbox stay in sync."""
    value_changed = Signal()

    def __init__(self, name: str, lo: float, hi: float, default: float,
                 tick: int, parent=None):
        super().__init__(parent)
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)

        lbl = QLabel(name)
        lbl.setObjectName("jointLabel")
        lbl.setMinimumWidth(60)
        row.addWidget(lbl)

        # Slider works in tenths of a degree so we get 0.1° resolution.
        self._slider = QSlider(Qt.Horizontal)
        self._slider.setMinimum(int(lo * 10))
        self._slider.setMaximum(int(hi * 10))
        self._slider.setSingleStep(1)
        self._slider.setPageStep(50)
        self._slider.setTickInterval(tick * 10)
        self._slider.setTickPosition(QSlider.TicksBelow)
        row.addWidget(self._slider, 1)

        self._spin = QDoubleSpinBox()
        self._spin.setRange(lo, hi)
        self._spin.setDecimals(1)
        self._spin.setSingleStep(0.5)
        self._spin.setSuffix(" °")
        self._spin.setMinimumWidth(96)
        self._spin.setAlignment(Qt.AlignRight)
        row.addWidget(self._spin)

        # Two-way binding without re-entrant signal loops.
        self._spin.valueChanged.connect(self._on_spin)
        self._slider.valueChanged.connect(self._on_slider)

        self.set_value(default, silent=True)

    def _on_slider(self, v: int) -> None:
        deg = v / 10.0
        if abs(self._spin.value() - deg) > 1e-3:
            self._spin.blockSignals(True)
            self._spin.setValue(deg)
            self._spin.blockSignals(False)
        self.value_changed.emit()

    def _on_spin(self, deg: float) -> None:
        v = int(round(deg * 10))
        if self._slider.value() != v:
            self._slider.blockSignals(True)
            self._slider.setValue(v)
            self._slider.blockSignals(False)
        self.value_changed.emit()

    def value(self) -> float:
        return float(self._spin.value())

    def set_value(self, deg: float, *, silent: bool = False) -> None:
        v = int(round(deg * 10))
        self._slider.blockSignals(True)
        self._spin.blockSignals(True)
        self._slider.setValue(v)
        self._spin.setValue(deg)
        self._slider.blockSignals(False)
        self._spin.blockSignals(False)
        if not silent:
            self.value_changed.emit()


class ArmPanel(QWidget):
    """Publish manual joint targets to /joint_states.

    NOTE: this publishes to the *same* topic the IK solver writes to, so
    serial_bridge will translate and forward to the Arduino immediately.
    Use with care — the values you send are NOT range-checked beyond the
    slider limits.
    """
    log_line = Signal(str, str)  # routed into the docker log pane
    mode_changed = Signal()      # notified when control mode changes or syncs

    TOPIC = "/joint_states"
    TYPE  = "sensor_msgs/JointState"
    LIVE_TOPIC = "/joint_states"     # subscribe-side: same topic, last value wins
    SERVO_TOPIC = "/servo_cmd"
    SERVO_TYPE  = "std_msgs/String"

    def __init__(self, ros_client, parent=None):
        super().__init__(parent)
        self._ros = ros_client
        self._connected = False
        self._cut_timers: list[QTimer] = []
        self._cut_running = False

        root = QVBoxLayout(self)
        root.setContentsMargins(20, 20, 20, 20)
        root.setSpacing(14)

        # Icons — strip white bg, preserve colours or tint
        _ic_arm     = _icon_px_color("icon_arm2.png", 38, strip_black=True)
        _ic_gripper = _icon_px("icon_gripper.jpg", 24, QColor("#f0f0f8"))
        _ic_cutter  = _icon_px("icon_cutter.jpg",  24, QColor("#FF9F0A"))

        # ── Arm mode selector ──────────────────────────────────────────
        self.mode_box = QGroupBox("Arm control mode")
        self.mode_box.setObjectName("section")
        mode_layout = QHBoxLayout(self.mode_box)
        mode_layout.setSpacing(10)
        mode_layout.setContentsMargins(0, 8, 0, 8)

        self.btn_mode_manual = QPushButton("Manual")
        self.btn_mode_manual.setCheckable(True)
        self.btn_mode_manual.setChecked(True)  # Manual is default
        self.btn_mode_manual.setFixedWidth(120)

        self.btn_mode_auto = QPushButton("Auto")
        self.btn_mode_auto.setCheckable(True)
        self.btn_mode_auto.setFixedWidth(120)

        self.mode_group = QButtonGroup(self)
        self.mode_group.addButton(self.btn_mode_manual)
        self.mode_group.addButton(self.btn_mode_auto)
        self.mode_group.setExclusive(True)

        self.btn_mode_manual.toggled.connect(self._on_mode_changed)
        self.btn_mode_auto.toggled.connect(self._on_mode_changed)

        mode_layout.addWidget(self.btn_mode_manual)
        mode_layout.addWidget(self.btn_mode_auto)

        self.mode_desc = QLabel("Manual: direct slider & servo controls. Detection paused.")
        self.mode_desc.setObjectName("hint")
        self.mode_desc.setStyleSheet("margin-left: 10px;")
        mode_layout.addWidget(self.mode_desc)
        mode_layout.addStretch(1)
        root.addWidget(self.mode_box)

        # ── Joint sliders ──────────────────────────────────────────────
        self.sliders_box = QGroupBox("Joint targets (degrees)")
        self.sliders_box.setObjectName("section")
        sliders_layout = QVBoxLayout(self.sliders_box)
        sliders_layout.setSpacing(6)
        # Arm icon — decorative header inside the section
        _arm_row = QHBoxLayout()
        _arm_ic = QLabel(); _arm_ic.setPixmap(_ic_arm)
        _arm_row.addWidget(_arm_ic)
        _arm_row.addStretch()
        sliders_layout.addLayout(_arm_row)
        self._rows: dict[str, _JointRow] = {}
        for name, lo, hi, default, tick in _JOINTS:
            row = _JointRow(name, lo, hi, default, tick)
            sliders_layout.addWidget(row)
            self._rows[name] = row
        root.addWidget(self.sliders_box)

        # ── Presets ────────────────────────────────────────────────────
        self.presets_box = QGroupBox("Presets")
        self.presets_box.setObjectName("section")
        presets_row = QHBoxLayout(self.presets_box)
        presets_row.setSpacing(8)
        for label, angles in _PRESETS.items():
            btn = QPushButton(label)
            btn.clicked.connect(
                lambda _checked=False, a=angles: self._apply_preset(a)
            )
            presets_row.addWidget(btn)
        presets_row.addStretch(1)
        root.addWidget(self.presets_box)

        # ── Servos ─────────────────────────────────────────────────────
        # Servo 1: gripper (positional). Two states — Open / Close.
        # Servo 2: cutter (continuous-rotation). Cut runs the full
        # close → pause → open → stop sequence and then opens the gripper,
        # mirroring CUTTING_FWD → CUTTING_NEUTRAL → CUTTING_REV →
        # DROPPING_RELEASE in detection_node_1's state machine. Stop
        # immediately publishes S2:1500 and cancels any pending phases.
        self.servo_box = QGroupBox("Servos")
        self.servo_box.setObjectName("section")
        servo_grid = QGridLayout(self.servo_box)
        servo_grid.setHorizontalSpacing(10)
        servo_grid.setVerticalSpacing(6)

        servo_grid.addWidget(_icon_label(_ic_gripper, "Servo 1  gripper"), 0, 0)
        self.btn_s1_open  = QPushButton("Open")
        self.btn_s1_close = QPushButton("Close")
        self.btn_s1_open.clicked.connect(lambda: self._send_servo(f"S1:{_S1_OPEN}",  "open gripper"))
        self.btn_s1_close.clicked.connect(lambda: self._send_servo(f"S1:{_S1_CLOSE}", "close gripper"))
        servo_grid.addWidget(self.btn_s1_open,  0, 1)
        servo_grid.addWidget(self.btn_s1_close, 0, 2)

        servo_grid.addWidget(_icon_label(_ic_cutter, "Servo 2  cutter"), 1, 0)
        self.btn_s2_cut  = QPushButton("Cut")
        self.btn_s2_cut.setToolTip(
            "Close → pause → open scissor (≈12 s) then open the gripper."
        )
        self.btn_s2_stop = QPushButton("Stop")
        self.btn_s2_stop.setToolTip(
            "Cancel any in-progress Cut and hold the cutter servo at neutral (1500 µs)."
        )
        self.btn_s2_cut.clicked.connect(self._start_cut_sequence)
        self.btn_s2_stop.clicked.connect(self._stop_cut_sequence)
        servo_grid.addWidget(self.btn_s2_cut,  1, 1)
        servo_grid.addWidget(self.btn_s2_stop, 1, 2)

        self._cut_state_lbl = QLabel("idle")
        self._cut_state_lbl.setObjectName("metric")
        servo_grid.addWidget(self._cut_state_lbl, 0, 3, 2, 1, Qt.AlignVCenter | Qt.AlignRight)
        servo_grid.setColumnStretch(3, 1)
        root.addWidget(self.servo_box)

        # ── Action row ─────────────────────────────────────────────────
        self.action_box = QGroupBox("Publish")
        self.action_box.setObjectName("section")
        action_layout = QGridLayout(self.action_box)
        action_layout.setHorizontalSpacing(10)

        self.btn_send = QPushButton("Send to /joint_states")
        self.btn_send.setObjectName("pad")
        self.btn_send.setProperty("role", "drive")
        self.btn_send.setMinimumHeight(54)
        self.btn_send.clicked.connect(self._on_send)
        action_layout.addWidget(self.btn_send, 0, 0, 1, 2)

        self.btn_copy_current = QPushButton("Copy current → sliders")
        self.btn_copy_current.setToolTip(
            "Pull the most recent value seen on /joint_states into the "
            "sliders so you can nudge from where the arm actually is."
        )
        self.btn_copy_current.clicked.connect(self._copy_current)
        action_layout.addWidget(self.btn_copy_current, 1, 0)

        self._readout = QLabel("Pending target: —")
        self._readout.setObjectName("metric")
        action_layout.addWidget(self._readout, 1, 1)
        action_layout.setColumnStretch(1, 1)
        root.addWidget(self.action_box)

        # ── Hint footer ────────────────────────────────────────────────
        self.hint = QLabel(
            "Heads-up: this publishes raw joint angles straight to /joint_states. "
            "The serial bridge forwards them to the Arduino immediately — no IK, "
            "no collision check. Start small."
        )
        self.hint.setObjectName("hint")
        self.hint.setWordWrap(True)
        root.addWidget(self.hint)
        root.addStretch(1)

        # ── Bookkeeping for "Copy current" ─────────────────────────────
        self._latest_live: dict[str, float] = {}   # name -> radians
        ros_client.connected.connect(self._on_connected)
        ros_client.disconnected.connect(self._on_disconnected)
        ros_client.message.connect(self._on_message)

        for row in self._rows.values():
            row.value_changed.connect(self._update_readout)
        self._update_readout()
        self._apply_enabled()

    def _on_connected(self) -> None:
        self._connected = True
        # The status panel already subscribes, but subscribing again is a
        # no-op on roslibpy and lets us run this panel standalone if the
        # status tab is ever removed.
        self._ros.subscribe(self.LIVE_TOPIC, self.TYPE)
        # Notify coordinator to sync detection state on connection based on control mode
        self.mode_changed.emit()
        self._apply_enabled()

    def _on_disconnected(self) -> None:
        self._connected = False
        # Cancel any in-flight cut sequence so we don't keep publishing
        # into a closed socket. The user must re-trigger after reconnect.
        if self._cut_running:
            self._cut_running = False
            self._cancel_cut_timers()
            self._set_cut_state("idle")
            self.log_line.emit("[Arm] cut sequence cancelled — rosbridge disconnected", "warn")
        self._apply_enabled()

    def _on_message(self, topic: str, payload: dict) -> None:
        if topic != self.LIVE_TOPIC:
            return
        names = payload.get("name") or []
        positions = payload.get("position") or []
        for n, p in zip(names, positions):
            try:
                self._latest_live[n] = float(p)
            except (TypeError, ValueError):
                continue

    def _apply_enabled(self) -> None:
        on = self._connected
        is_manual = self.btn_mode_manual.isChecked()

        # Mode box is enabled if connected
        self.mode_box.setEnabled(on)

        # Other control boxes are only enabled when connected AND in Manual control mode
        self.sliders_box.setEnabled(on and is_manual)
        self.presets_box.setEnabled(on and is_manual)
        self.servo_box.setEnabled(on and is_manual)
        self.action_box.setEnabled(on and is_manual)

        self.btn_send.setEnabled(on and is_manual)
        self.btn_copy_current.setEnabled(on and is_manual)
        for b in (self.btn_s1_open, self.btn_s1_close):
            b.setEnabled(on and is_manual)
        # Cut starts a new sequence — only one at a time. Stop remains
        # clickable whenever connected in manual (its whole purpose is to abort).
        self.btn_s2_cut.setEnabled(on and is_manual and not self._cut_running)
        self.btn_s2_stop.setEnabled(on and is_manual)

    # --- presets / copy -------------------------------------------------
    def _apply_preset(self, angles_deg: list[float]) -> None:
        for (name, *_), deg in zip(_JOINTS, angles_deg):
            self._rows[name].set_value(deg)
        self._update_readout()

    def _copy_current(self) -> None:
        if not self._latest_live:
            self.log_line.emit(
                "[Arm] no /joint_states received yet — nothing to copy",
                "warn",
            )
            return
        loaded = 0
        for name, row in self._rows.items():
            rad = self._latest_live.get(name)
            if rad is None:
                continue
            row.set_value(math.degrees(rad), silent=True)
            loaded += 1
        self._update_readout()
        self.log_line.emit(f"[Arm] copied {loaded} joint(s) from live state", "info")

    # --- servos ---------------------------------------------------------
    def _send_servo(self, payload: str, what: str) -> bool:
        ok = self._ros.publish(self.SERVO_TOPIC, self.SERVO_TYPE, {"data": payload})
        ts = time.strftime("%H:%M:%S")
        self.log_line.emit(
            f"[Arm {ts}] /servo_cmd ← {payload}  ({what}, {'ok' if ok else 'OFFLINE'})",
            "info" if ok else "err",
        )
        return ok

    def _set_cut_state(self, text: str) -> None:
        self._cut_state_lbl.setText(text)

    def _cancel_cut_timers(self) -> None:
        for t in self._cut_timers:
            t.stop()
        self._cut_timers.clear()

    def _schedule(self, delay_ms: int, fn) -> None:
        t = QTimer(self)
        t.setSingleShot(True)
        t.timeout.connect(fn)
        self._cut_timers.append(t)
        t.start(delay_ms)

    def _start_cut_sequence(self) -> None:
        if not self._connected:
            self.log_line.emit("[Arm] Cut dropped — rosbridge offline", "warn")
            return
        if self._cut_running:
            return
        self._cut_running = True
        self._apply_enabled()
        # Phase 1: forward (close scissor)
        self._set_cut_state(f"cutting · close ({_CUT_FWD_MS // 1000} s)")
        self._send_servo(f"S2:{_S2_FWD}", "cut · close")
        self._schedule(_CUT_FWD_MS, self._cut_phase_neutral)

    def _cut_phase_neutral(self) -> None:
        if not self._cut_running:
            return
        self._set_cut_state(f"cutting · pause ({_CUT_NEUTRAL_MS // 1000} s)")
        self._send_servo(f"S2:{_S2_STOP}", "cut · pause")
        self._schedule(_CUT_NEUTRAL_MS, self._cut_phase_reverse)

    def _cut_phase_reverse(self) -> None:
        if not self._cut_running:
            return
        self._set_cut_state(f"cutting · open ({_CUT_REV_MS // 1000} s)")
        self._send_servo(f"S2:{_S2_REV}", "cut · open")
        self._schedule(_CUT_REV_MS, self._cut_phase_finish)

    def _cut_phase_finish(self) -> None:
        if not self._cut_running:
            return
        # Hold cutter at neutral, then open the gripper as the final step.
        self._send_servo(f"S2:{_S2_STOP}", "cut · stop")
        self._send_servo(f"S1:{_S1_OPEN}", "cut · release gripper")
        self._cut_running = False
        self._cancel_cut_timers()
        self._set_cut_state("idle")
        self._apply_enabled()

    def _stop_cut_sequence(self) -> None:
        was_running = self._cut_running
        self._cut_running = False
        self._cancel_cut_timers()
        self._send_servo(f"S2:{_S2_STOP}", "cut · abort" if was_running else "neutral")
        self._set_cut_state("idle")
        self._apply_enabled()

    # --- publish --------------------------------------------------------
    def _values_deg(self) -> list[float]:
        return [self._rows[name].value() for name, *_ in _JOINTS]

    def _update_readout(self) -> None:
        vals = self._values_deg()
        pretty = ", ".join(f"{v:+6.1f}" for v in vals)
        self._readout.setText(f"Pending target (°): [{pretty}]")

    def _on_send(self) -> None:
        if not self._connected:
            self.log_line.emit("[Arm] send dropped — rosbridge offline", "err")
            return
        vals_deg = self._values_deg()
        names    = [n for n, *_ in _JOINTS]
        positions_rad = [math.radians(v) for v in vals_deg]
        payload = {
            "header": {"frame_id": "", "stamp": {"sec": 0, "nanosec": 0}},
            "name":     names,
            "position": positions_rad,
            "velocity": [],
            "effort":   [],
        }
        ok = self._ros.publish(self.TOPIC, self.TYPE, payload)
        ts = time.strftime("%H:%M:%S")
        pretty = ", ".join(f"{v:+.1f}" for v in vals_deg)
        self.log_line.emit(
            f"[Arm {ts}] /joint_states ← [{pretty}] deg  "
            f"({'ok' if ok else 'FAILED'})",
            "info" if ok else "err",
        )

    def _on_mode_changed(self) -> None:
        is_auto = self.btn_mode_auto.isChecked()
        if is_auto:
            self.mode_desc.setText("Auto: automated harvesting active. Manual controls locked.")
            if self._cut_running:
                self._stop_cut_sequence()
        else:
            self.mode_desc.setText("Manual: direct slider & servo controls. Detection paused.")

        self.mode_changed.emit()
        self._apply_enabled()

        mode_str = "AUTO" if is_auto else "MANUAL"
        det_str = "started" if is_auto else "stopped"
        self.log_line.emit(f"[Arm] control mode changed to {mode_str} — detection {det_str}", "info")
