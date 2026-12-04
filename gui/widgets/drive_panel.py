"""Drive tab — Tesla / Polestar / Linear visual language.

Hero is a top-down rover schematic with four directional hit-zones (W/S/A/D)
and a center STOP target. E-STOP is a hold-to-confirm pill at the top. Speed
is an ambient bar (no handle). Auto-cycle controls sit in a compact chip row.

ROS contracts unchanged from prior implementation:
  /car_cmd    std_msgs/String   "FORWARD:<0-255>" / "BACK:<0-255>" / "STOP"
  /steer_cmd  std_msgs/String   "LEFT" / "RIGHT" / "STOP"
  /servo_cmd  std_msgs/String   "S2:1500"  (E-STOP)
  /detection_enabled std_msgs/Bool        (auto-cycle gates YOLO)
"""
from __future__ import annotations

import time
from typing import Optional

from PySide6.QtCore import (
    Property, QEvent, QPointF, QRectF, QSize, QTimer, Qt, Signal,
)
from PySide6.QtGui import (
    QBrush, QColor, QFont, QFontMetrics, QKeyEvent, QPainter, QPainterPath,
    QPen, QPolygonF,
)
from PySide6.QtWidgets import (
    QCheckBox, QHBoxLayout, QLabel, QSizePolicy, QSpinBox, QVBoxLayout,
    QWidget,
)


# ───────────────────────── palette (kept in sync with styles.qss) ─────
_BG          = QColor(0, 0, 0, 70)              # semi-transparent dark overlay
_SURFACE     = QColor("#0a0a0a")
_HAIRLINE    = QColor(255, 255, 255, 50)        # ~20%
_HAIRLINE_HI = QColor(255, 255, 255, 80)        # ~31%
_TEXT        = QColor("#ffffff")
_MUTED       = QColor("#c0c0c8")
_SUBTLE      = QColor("#9898a4")
_ACCENT      = QColor("#6E8FE8")
_ACCENT_HI   = QColor("#8AA4ED")
_ACCENT_GLOW = QColor(110, 143, 232, 60)
_ESTOP       = QColor("#FF453A")
_ESTOP_DIM   = QColor(255, 69, 58, 38)
_OK          = QColor("#34C759")


# ══════════════════════════════════════════════════════════════════════
#  Hold-to-confirm E-STOP pill
# ══════════════════════════════════════════════════════════════════════
class HoldToConfirmEStop(QWidget):
    """Hold ~800 ms to trigger. Mouse release before completion resets."""

    HOLD_MS = 800
    FRAME_MS = 16
    triggered = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(56)
        self.setMaximumHeight(56)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setCursor(Qt.PointingHandCursor)
        self.setAttribute(Qt.WA_Hover, True)

        self._progress = 0.0    # 0..1
        self._holding = False
        self._hover = False
        self._flash = 0.0
        self._timer = QTimer(self)
        self._timer.setInterval(self.FRAME_MS)
        self._timer.timeout.connect(self._tick)

    # --- input ---
    def enterEvent(self, ev):
        self._hover = True
        self.update()

    def leaveEvent(self, ev):
        self._hover = False
        self.update()

    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self._holding = True
            if not self._timer.isActive():
                self._timer.start()

    def mouseReleaseEvent(self, ev):
        self._holding = False

    def _tick(self):
        step = self.FRAME_MS / self.HOLD_MS
        if self._holding:
            self._progress = min(1.0, self._progress + step)
            if self._progress >= 1.0:
                self._holding = False
                self._flash = 1.0
                self.triggered.emit()
        else:
            # decay quickly when not holding
            self._progress = max(0.0, self._progress - step * 3.0)
            self._flash = max(0.0, self._flash - step * 1.5)
            if self._progress <= 0.0 and self._flash <= 0.0:
                self._timer.stop()
        self.update()

    # --- paint ---
    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        radius = rect.height() / 2

        # base pill — subtle red tint, hairline border that brightens on hover/hold
        base_alpha = 0.08 if not self._hover else 0.14
        if self._holding or self._progress > 0:
            base_alpha = 0.18
        base = QColor(_ESTOP)
        base.setAlphaF(base_alpha)
        border = QColor(_ESTOP)
        border.setAlphaF(0.35 if (self._hover or self._holding) else 0.22)
        if self._flash > 0:
            border.setAlphaF(min(1.0, 0.35 + self._flash * 0.6))

        p.setBrush(QBrush(base))
        p.setPen(QPen(border, 1.0))
        p.drawRoundedRect(rect, radius, radius)

        # fill progress — left to right, clipped to the pill
        if self._progress > 0:
            fill_rect = QRectF(rect)
            fill_rect.setWidth(rect.width() * self._progress)
            fill_color = QColor(_ESTOP)
            fill_color.setAlphaF(0.85)
            path = QPainterPath()
            path.addRoundedRect(rect, radius, radius)
            p.save()
            p.setClipPath(path)
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(fill_color))
            p.drawRect(fill_rect)
            p.restore()

        # label
        if self._progress >= 1.0 - 1e-3:
            label = "STOPPED"
        elif self._holding or self._progress > 0:
            pct = int(self._progress * 100)
            label = f"HOLDING  {pct}%"
        else:
            label = "HOLD  ·  E-STOP"

        font = QFont(self.font())
        font.setPointSizeF(11.0)
        font.setWeight(QFont.DemiBold)
        font.setLetterSpacing(QFont.AbsoluteSpacing, 3.0)
        p.setFont(font)
        text_color = QColor("#ffffff") if (self._progress > 0.35) else QColor(_ESTOP).lighter(115)
        p.setPen(text_color)
        p.drawText(rect, Qt.AlignCenter, label)
        p.end()


# ══════════════════════════════════════════════════════════════════════
#  Top-down rover with WSAD hit-zones
# ══════════════════════════════════════════════════════════════════════
class RoverControlWidget(QWidget):
    """Hero element. Emits directional signals when a zone is activated."""

    forward_pressed = Signal()
    back_pressed    = Signal()
    left_pressed    = Signal()
    right_pressed   = Signal()
    stop_pressed    = Signal()
    centre_pressed  = Signal()   # steer-centre, tied to spacebar/double-click stop

    PULSE_MS = 220

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(520, 380)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)
        self.setAttribute(Qt.WA_Hover, True)

        # zone-pulse intensity 0..1
        self._pulse = {k: 0.0 for k in ("W", "S", "A", "D", "C")}
        self._hover_zone: Optional[str] = None
        self._timer = QTimer(self)
        self._timer.setInterval(16)
        self._timer.timeout.connect(self._tick_pulse)

    # --- public API ---
    def pulse(self, zone: str) -> None:
        if zone in self._pulse:
            self._pulse[zone] = 1.0
            if not self._timer.isActive():
                self._timer.start()
            self.update()

    # --- geometry: divide widget into 5 zones (4 directional + center) ---
    def _zones(self):
        w = self.width()
        h = self.height()
        # central body box, ~38% of width, ~52% of height
        bw = min(int(w * 0.30), 200)
        bh = min(int(h * 0.55), 230)
        cx, cy = w / 2, h / 2
        body = QRectF(cx - bw / 2, cy - bh / 2, bw, bh)

        # outer hit zones — generous, fill remaining space
        top    = QRectF(0, 0, w, body.top())
        bot    = QRectF(0, body.bottom(), w, h - body.bottom())
        left   = QRectF(0, body.top(), body.left(), body.height())
        right  = QRectF(body.right(), body.top(), w - body.right(), body.height())
        return body, top, bot, left, right

    def _zone_at(self, pos: QPointF) -> Optional[str]:
        body, top, bot, left, right = self._zones()
        if body.contains(pos): return "C"      # center → STOP
        if top.contains(pos):  return "W"
        if bot.contains(pos):  return "S"
        if left.contains(pos): return "A"
        if right.contains(pos):return "D"
        return None

    # --- input ---
    def mouseMoveEvent(self, ev):
        zone = self._zone_at(ev.position())
        if zone != self._hover_zone:
            self._hover_zone = zone
            self.update()

    def leaveEvent(self, ev):
        self._hover_zone = None
        self.update()

    def mousePressEvent(self, ev):
        if ev.button() != Qt.LeftButton:
            return
        zone = self._zone_at(ev.position())
        if zone is None:
            return
        self.pulse(zone)
        if   zone == "W": self.forward_pressed.emit()
        elif zone == "S": self.back_pressed.emit()
        elif zone == "A": self.left_pressed.emit()
        elif zone == "D": self.right_pressed.emit()
        elif zone == "C": self.stop_pressed.emit()

    def _tick_pulse(self):
        any_active = False
        decay = 16 / self.PULSE_MS
        for k in self._pulse:
            if self._pulse[k] > 0.0:
                self._pulse[k] = max(0.0, self._pulse[k] - decay)
                if self._pulse[k] > 0.0:
                    any_active = True
        if not any_active:
            self._timer.stop()
        self.update()

    # --- paint ---
    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        body, top, bot, left, right = self._zones()

        # background — pure black; subtle vignette-ish hairlines (axes)
        p.fillRect(self.rect(), _BG)

        # ─── outer zones: faint chevrons + labels ─────────────────────
        self._paint_zone(p, top,   "W", "FORWARD", direction="up",    pulse=self._pulse["W"])
        self._paint_zone(p, bot,   "S", "BACK",    direction="down",  pulse=self._pulse["S"])
        self._paint_zone(p, left,  "A", "LEFT",    direction="left",  pulse=self._pulse["A"])
        self._paint_zone(p, right, "D", "RIGHT",   direction="right", pulse=self._pulse["D"])

        # ─── rover body schematic ─────────────────────────────────────
        self._paint_rover(p, body)

        # ─── center stop overlay ──────────────────────────────────────
        self._paint_center_stop(p, body, pulse=self._pulse["C"])
        p.end()

    # --- helpers ---
    def _paint_zone(self, p: QPainter, rect: QRectF, key: str, label: str,
                    *, direction: str, pulse: float):
        if rect.width() <= 4 or rect.height() <= 4:
            return
        hovering = (self._hover_zone == key)
        intensity = max(pulse, 0.55 if hovering else 0.0)

        # chevron
        chev_color = QColor(_MUTED)
        chev_color.setAlphaF(0.18 + 0.55 * intensity)
        accent = QColor(_ACCENT)
        accent.setAlphaF(min(1.0, 0.25 + 0.75 * intensity))

        # chevron path centered in rect
        cx, cy = rect.center().x(), rect.center().y()
        size = min(rect.width(), rect.height()) * 0.35
        size = min(size, 46.0)
        path = QPainterPath()
        if direction == "up":
            path.moveTo(cx - size, cy + size * 0.45)
            path.lineTo(cx,        cy - size * 0.55)
            path.lineTo(cx + size, cy + size * 0.45)
        elif direction == "down":
            path.moveTo(cx - size, cy - size * 0.45)
            path.lineTo(cx,        cy + size * 0.55)
            path.lineTo(cx + size, cy - size * 0.45)
        elif direction == "left":
            path.moveTo(cx + size * 0.45, cy - size)
            path.lineTo(cx - size * 0.55, cy)
            path.lineTo(cx + size * 0.45, cy + size)
        else:  # right
            path.moveTo(cx - size * 0.45, cy - size)
            path.lineTo(cx + size * 0.55, cy)
            path.lineTo(cx - size * 0.45, cy + size)

        pen = QPen(accent if intensity > 0.05 else chev_color, 2.0)
        pen.setCapStyle(Qt.RoundCap)
        pen.setJoinStyle(Qt.RoundJoin)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        p.drawPath(path)

        # subtle glow on activate
        if intensity > 0.2:
            glow = QColor(_ACCENT_GLOW)
            glow.setAlphaF(min(0.5, intensity * 0.5))
            pen_glow = QPen(glow, 8.0)
            pen_glow.setCapStyle(Qt.RoundCap)
            pen_glow.setJoinStyle(Qt.RoundJoin)
            p.setPen(pen_glow)
            p.drawPath(path)

        # Inline label · key, mirrored on horizontal axis so the key is
        # always the part closest to the chevron / rover body.
        label_font = QFont(self.font())
        label_font.setPointSizeF(8.5)
        label_font.setWeight(QFont.DemiBold)
        label_font.setLetterSpacing(QFont.AbsoluteSpacing, 2.0)

        key_font = QFont(self.font())
        key_font.setPointSizeF(8.5)
        key_font.setWeight(QFont.DemiBold)
        key_font.setLetterSpacing(QFont.AbsoluteSpacing, 2.0)

        text_color = QColor(_TEXT) if intensity > 0.2 else QColor(_MUTED)
        text_color.setAlphaF(0.95 if intensity > 0.2 else 0.90)
        cap_color = QColor(_SUBTLE)
        cap_color.setAlphaF(0.95 if intensity > 0.2 else 0.85)
        sep_color = QColor(_SUBTLE)
        sep_color.setAlphaF(0.70)

        fm_label = QFontMetrics(label_font)
        fm_key = QFontMetrics(key_font)
        sep = "  ·  "
        lab_w = fm_label.horizontalAdvance(label)
        key_w = fm_key.horizontalAdvance(key)
        sep_w = fm_label.horizontalAdvance(sep)
        total_w = lab_w + sep_w + key_w
        lab_h = fm_label.height()

        if direction == "up":
            # label · key, centered, near top of zone
            x = cx - total_w / 2
            y = rect.top() + 22
        elif direction == "down":
            x = cx - total_w / 2
            y = rect.bottom() - 14
        elif direction == "left":
            # right-aligned so the KEY sits closest to the chevron/body
            x = cx + size + 28  # past the chevron, toward the rover
            y = cy + lab_h / 2 - 4
            # but we want LEFT pushed to the far left, key closest to body
            x = rect.left() + 14
        else:
            x = rect.right() - 14 - total_w
            y = cy + lab_h / 2 - 4

        p.setFont(label_font); p.setPen(text_color)
        p.drawText(QPointF(x, y), label)
        p.setPen(sep_color)
        p.drawText(QPointF(x + lab_w, y), sep)
        p.setFont(key_font); p.setPen(cap_color)
        p.drawText(QPointF(x + lab_w + sep_w, y), key)

    def _paint_rover(self, p: QPainter, body: QRectF):
        # Body — rounded rect with hairline border, very faint inner fill
        body_inset = body.adjusted(2, 2, -2, -2)
        radius = 18

        # Inner surface
        inner = QColor(255, 255, 255, 8)
        p.setBrush(QBrush(inner))
        p.setPen(QPen(_HAIRLINE_HI, 1.0))
        p.drawRoundedRect(body_inset, radius, radius)

        # Front indicator triangle at top center (heading)
        cx = body_inset.center().x()
        ty = body_inset.top() + 12
        tri = QPolygonF([
            QPointF(cx,      ty),
            QPointF(cx - 6,  ty + 9),
            QPointF(cx + 6,  ty + 9),
        ])
        front = QColor(_ACCENT)
        front.setAlphaF(0.85)
        p.setBrush(QBrush(front))
        p.setPen(Qt.NoPen)
        p.drawPolygon(tri)

        # 4 wheels — small rounded rects at corners (top-down view)
        wheel_w = max(8.0, body_inset.width() * 0.06)
        wheel_h = max(20.0, body_inset.height() * 0.16)
        wheel_color = QColor(255, 255, 255, 28)
        p.setBrush(QBrush(wheel_color))
        p.setPen(Qt.NoPen)
        offs_y_top = body_inset.top() + body_inset.height() * 0.16
        offs_y_bot = body_inset.bottom() - body_inset.height() * 0.16 - wheel_h
        for (x, y) in (
            (body_inset.left()  - wheel_w / 2, offs_y_top),
            (body_inset.right() - wheel_w / 2, offs_y_top),
            (body_inset.left()  - wheel_w / 2, offs_y_bot),
            (body_inset.right() - wheel_w / 2, offs_y_bot),
        ):
            p.drawRoundedRect(QRectF(x, y, wheel_w, wheel_h), 3, 3)

        # Arm schematic — short line from front of body extending forward
        arm_color = QColor(_MUTED)
        arm_color.setAlphaF(0.75)
        pen = QPen(arm_color, 1.5)
        pen.setCapStyle(Qt.RoundCap)
        p.setPen(pen)
        ax = cx
        ay1 = body_inset.top() + body_inset.height() * 0.30
        ay2 = body_inset.top() + body_inset.height() * 0.55
        p.drawLine(QPointF(ax, ay1), QPointF(ax, ay2))
        # joint dot
        joint = QColor(_MUTED)
        joint.setAlphaF(0.5)
        p.setBrush(QBrush(joint))
        p.setPen(Qt.NoPen)
        p.drawEllipse(QPointF(ax, ay2), 3, 3)

        # tiny model label
        tag = QColor(_SUBTLE)
        tag.setAlphaF(0.90)
        p.setPen(tag)
        font = QFont(self.font())
        font.setPointSizeF(7.5)
        font.setLetterSpacing(QFont.AbsoluteSpacing, 1.6)
        p.setFont(font)
        p.drawText(QPointF(body_inset.left() + 8, body_inset.bottom() - 8), "CAPS-01")

    def _paint_center_stop(self, p: QPainter, body: QRectF, *, pulse: float):
        # circular STOP target overlaid on body center
        cx, cy = body.center().x(), body.center().y()
        r = min(body.width(), body.height()) * 0.22
        r = max(r, 36)

        hovering = (self._hover_zone == "C")
        intensity = max(pulse, 0.5 if hovering else 0.0)

        # glow
        if intensity > 0.05:
            glow = QColor(_ACCENT_GLOW)
            glow.setAlphaF(min(0.55, intensity * 0.55))
            p.setBrush(QBrush(glow))
            p.setPen(Qt.NoPen)
            p.drawEllipse(QPointF(cx, cy), r + 8, r + 8)

        # ring
        ring_color = QColor(_ACCENT if intensity > 0.05 else _MUTED)
        ring_color.setAlphaF(0.95 if intensity > 0.05 else 0.80)
        pen = QPen(ring_color, 1.5)
        p.setPen(pen)

        # interior — slightly elevated tint
        fill = QColor(255, 255, 255, 14 if intensity > 0.05 else 6)
        p.setBrush(QBrush(fill))
        p.drawEllipse(QPointF(cx, cy), r, r)

        # label
        font = QFont(self.font())
        font.setPointSizeF(10.0)
        font.setWeight(QFont.DemiBold)
        font.setLetterSpacing(QFont.AbsoluteSpacing, 3.5)
        p.setFont(font)
        text_color = QColor(_TEXT) if intensity > 0.05 else QColor(_MUTED)
        text_color.setAlphaF(0.95 if intensity > 0.05 else 0.6)
        p.setPen(text_color)
        rect_text = QRectF(cx - r, cy - 12, 2 * r, 18)
        p.drawText(rect_text, Qt.AlignCenter, "STOP")
        key_font = QFont(self.font())
        key_font.setPointSizeF(7.5)
        key_font.setLetterSpacing(QFont.AbsoluteSpacing, 2.0)
        p.setFont(key_font)
        sub_color = QColor(_SUBTLE)
        sub_color.setAlphaF(0.95)
        p.setPen(sub_color)
        rect_sub = QRectF(cx - r, cy + 4, 2 * r, 14)
        p.drawText(rect_sub, Qt.AlignCenter, "Z")


# ══════════════════════════════════════════════════════════════════════
#  Ambient speed bar
# ══════════════════════════════════════════════════════════════════════
class AmbientSpeedBar(QWidget):
    valueChanged = Signal(int)

    def __init__(self, minimum: int = 0, maximum: int = 255,
                 value: int = 200, parent=None):
        super().__init__(parent)
        self._min = minimum
        self._max = maximum
        self._value = value
        self._enabled = True
        self.setMinimumHeight(34)
        self.setMaximumHeight(34)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setCursor(Qt.PointingHandCursor)

    def setEnabled(self, on: bool) -> None:
        self._enabled = bool(on)
        super().setEnabled(on)
        self.update()

    def value(self) -> int:
        return self._value

    def setValue(self, v: int) -> None:
        v = max(self._min, min(self._max, int(v)))
        if v != self._value:
            self._value = v
            self.valueChanged.emit(v)
            self.update()

    def _value_from_pos(self, x: float) -> int:
        w = max(1, self.width() - 2)
        t = (x - 1) / w
        t = max(0.0, min(1.0, t))
        return int(round(self._min + t * (self._max - self._min)))

    def mousePressEvent(self, ev):
        if self._enabled and ev.button() == Qt.LeftButton:
            self.setValue(self._value_from_pos(ev.position().x()))

    def mouseMoveEvent(self, ev):
        if self._enabled and (ev.buttons() & Qt.LeftButton):
            self.setValue(self._value_from_pos(ev.position().x()))

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        h = 4.0
        y = (self.height() - h) / 2
        full = QRectF(0, y, self.width(), h)

        # track
        track = QColor(255, 255, 255, 14 if self._enabled else 8)
        p.setBrush(QBrush(track))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(full, h / 2, h / 2)

        # fill
        t = (self._value - self._min) / max(1, (self._max - self._min))
        fw = max(0.0, self.width() * t)
        if fw > 0:
            accent = QColor(_ACCENT if self._enabled else _SUBTLE)
            fill = QRectF(0, y, fw, h)
            p.setBrush(QBrush(accent))
            p.drawRoundedRect(fill, h / 2, h / 2)

            # subtle glow on the leading edge
            if self._enabled:
                glow = QColor(_ACCENT_GLOW)
                p.setBrush(QBrush(glow))
                p.drawEllipse(QPointF(fw, y + h / 2), 8, 8)
        p.end()


# ══════════════════════════════════════════════════════════════════════
#  DrivePanel
# ══════════════════════════════════════════════════════════════════════
_DRIVE_KEYS = {Qt.Key_W: "W", Qt.Key_S: "S", Qt.Key_Z: "Z", Qt.Key_Space: "Z"}
_STEER_KEYS = {Qt.Key_A: "A", Qt.Key_D: "D", Qt.Key_C: "C"}


class DrivePanel(QWidget):
    log_line = Signal(str, str)  # (text, "info" | "warn" | "err")
    auto_state_changed = Signal()

    def __init__(self, ros_client, parent=None):
        super().__init__(parent)
        self._ros = ros_client
        self._connected = False

        self._auto_running = False
        self._auto_phase = "idle"
        self._auto_timers: list[QTimer] = []

        self.setFocusPolicy(Qt.StrongFocus)

        root = QVBoxLayout(self)
        root.setContentsMargins(36, 26, 36, 24)
        root.setSpacing(20)

        # ── Header row: title + state chip + E-STOP ────────────────────
        header = QHBoxLayout()
        header.setSpacing(16)

        title = QLabel("Drive")
        title.setObjectName("driveTitle")
        header.addWidget(title)

        self.state_chip = QLabel("IDLE")
        self.state_chip.setObjectName("driveStateChip")
        self.state_chip.setProperty("state", "idle")
        header.addWidget(self.state_chip)
        header.addStretch(1)

        self.estop = HoldToConfirmEStop()
        self.estop.setMinimumWidth(280)
        self.estop.setMaximumWidth(360)
        self.estop.triggered.connect(self._on_estop)
        header.addWidget(self.estop)

        root.addLayout(header)

        # ── Rover hero ─────────────────────────────────────────────────
        self.rover = RoverControlWidget()
        self.rover.forward_pressed.connect(lambda: self._send_car("FORWARD"))
        self.rover.back_pressed.connect(lambda:    self._send_car("BACK"))
        self.rover.left_pressed.connect(lambda:    self._send_steer("LEFT"))
        self.rover.right_pressed.connect(lambda:   self._send_steer("RIGHT"))
        self.rover.stop_pressed.connect(lambda:    self._send_car("STOP"))
        root.addWidget(self.rover, 1)

        # ── Speed (ambient) ────────────────────────────────────────────
        speed_block = QVBoxLayout()
        speed_block.setSpacing(8)
        speed_head = QHBoxLayout()
        speed_caption = QLabel("SPEED")
        speed_caption.setObjectName("driveCaption")
        self.speed_value = QLabel("255")
        self.speed_value.setObjectName("driveValue")
        self.speed_unit = QLabel("/ 255  PWM")
        self.speed_unit.setObjectName("driveValueMuted")
        speed_head.addWidget(speed_caption)
        speed_head.addStretch(1)
        speed_head.addWidget(self.speed_value)
        speed_head.addWidget(self.speed_unit)
        speed_block.addLayout(speed_head)

        self.speed = AmbientSpeedBar(0, 255, 255)
        self.speed.valueChanged.connect(
            lambda v: self.speed_value.setText(f"{v}")
        )
        speed_block.addWidget(self.speed)
        root.addLayout(speed_block)

        # ── Auto cycle row ─────────────────────────────────────────────
        # Separator hairline
        sep = QWidget()
        sep.setFixedHeight(1)
        sep.setStyleSheet("background: rgba(255,255,255,0.06);")
        root.addWidget(sep)

        auto_row = QHBoxLayout()
        auto_row.setSpacing(18)

        auto_caption = QLabel("AUTO CYCLE")
        auto_caption.setObjectName("driveCaption")
        auto_row.addWidget(auto_caption)

        self.auto_toggle = QCheckBox()
        self.auto_toggle.setObjectName("autoCycle")
        self.auto_toggle.toggled.connect(self._on_auto_toggled)
        auto_row.addWidget(self.auto_toggle)

        detect_cap = QLabel("DETECT WINDOW")
        detect_cap.setObjectName("driveCaption")
        auto_row.addWidget(detect_cap)

        self.wait_spin = QSpinBox()
        self.wait_spin.setRange(1, 60)
        self.wait_spin.setValue(10)
        self.wait_spin.setSuffix(" s")
        self.wait_spin.setFixedWidth(72)
        self.wait_spin.setButtonSymbols(QSpinBox.NoButtons)
        self.wait_spin.setAlignment(Qt.AlignCenter)
        auto_row.addWidget(self.wait_spin)

        auto_row.addStretch(1)

        self.auto_state_lbl = QLabel("IDLE")
        self.auto_state_lbl.setObjectName("driveStateChip")
        self.auto_state_lbl.setProperty("state", "idle")
        auto_row.addWidget(self.auto_state_lbl)

        root.addLayout(auto_row)

        ros_client.connected.connect(self._on_connected)
        ros_client.disconnected.connect(self._on_disconnected)

        self._apply_enabled()

    # --- public wiring (set by main.py) --------------------------------
    def on_harvest_done(self) -> None:
        if self._auto_running and self._auto_phase == "detect":
            self.log_line.emit("[AutoCycle] harvest_done → restarting cycle", "info")
            self._cancel_auto_timers()
            self._auto_step_forward()

    # --- ROS state ------------------------------------------------------
    def _on_connected(self) -> None:
        self._connected = True
        self._set_state_chip("READY", "active")
        self._apply_enabled()

    def _on_disconnected(self) -> None:
        self._connected = False
        if self._auto_running:
            self._stop_auto_cycle(silent=True)
            self.auto_toggle.blockSignals(True)
            self.auto_toggle.setChecked(False)
            self.auto_toggle.blockSignals(False)
            self.log_line.emit("[AutoCycle] cancelled — rosbridge disconnected", "warn")
        self._set_state_chip("OFFLINE", "warn")
        self._apply_enabled()

    def _apply_enabled(self) -> None:
        on = self._connected
        self.rover.setEnabled(True)        # always accepts clicks; clicks publish or log offline
        self.auto_toggle.setEnabled(on)
        self.wait_spin.setEnabled(on)
        self.speed.setEnabled(on)

    def _set_state_chip(self, text: str, state: str) -> None:
        self.state_chip.setText(text)
        self.state_chip.setProperty("state", state)
        self.state_chip.style().unpolish(self.state_chip)
        self.state_chip.style().polish(self.state_chip)

    # --- key handling --------------------------------------------------
    def keyPressEvent(self, ev: QKeyEvent) -> None:
        if ev.isAutoRepeat():
            ev.ignore()
            return
        k = ev.key()
        if k in _DRIVE_KEYS:
            label = _DRIVE_KEYS[k]
            if label == "W":
                self.rover.pulse("W")
                self._send_car("FORWARD")
            elif label == "S":
                self.rover.pulse("S")
                self._send_car("BACK")
            else:
                self.rover.pulse("C")
                self._send_car("STOP")
            return
        if k in _STEER_KEYS:
            label = _STEER_KEYS[k]
            if label == "A":
                self.rover.pulse("A")
                self._send_steer("LEFT")
            elif label == "D":
                self.rover.pulse("D")
                self._send_steer("RIGHT")
            else:
                # C = centre steer (no rover-pulse zone; flash both A & D briefly)
                self._send_steer("STOP")
            return
        super().keyPressEvent(ev)

    # --- ROS publishers -------------------------------------------------
    def _send_car(self, cmd: str) -> bool:
        if cmd in ("FORWARD", "BACK"):
            payload = f"{cmd}:{self.speed.value()}"
        else:
            payload = cmd
        ok = self._ros.publish("/car_cmd", "std_msgs/String", {"data": payload})
        ts = time.strftime("%H:%M:%S")
        self.log_line.emit(
            f"[{ts}] /car_cmd ← {payload}  ({'ok' if ok else 'OFFLINE'})",
            "info" if ok else "err",
        )
        return ok

    def _send_steer(self, cmd: str) -> bool:
        ok = self._ros.publish("/steer_cmd", "std_msgs/String", {"data": cmd})
        ts = time.strftime("%H:%M:%S")
        self.log_line.emit(
            f"[{ts}] /steer_cmd ← {cmd}  ({'ok' if ok else 'OFFLINE'})",
            "info" if ok else "err",
        )
        return ok

    # --- E-STOP ---------------------------------------------------------
    def _on_estop(self) -> None:
        if self._auto_running:
            self._stop_auto_cycle(silent=True)
            self.auto_toggle.blockSignals(True)
            self.auto_toggle.setChecked(False)
            self.auto_toggle.blockSignals(False)
        if not self._connected:
            self.log_line.emit("[E-STOP] queued (offline) — not sent", "warn")
            return
        ts = time.strftime("%H:%M:%S")
        for topic, msg in (
            ("/car_cmd",   "STOP"),
            ("/steer_cmd", "STOP"),
            ("/servo_cmd", "S2:1500"),
        ):
            ok = self._ros.publish(topic, "std_msgs/String", {"data": msg})
            level = "info" if ok else "err"
            self.log_line.emit(
                f"[E-STOP {ts}] publish {topic}: {msg}  ({'ok' if ok else 'FAILED'})",
                level,
            )

    # --- AUTO CYCLE -----------------------------------------------------
    def _on_auto_toggled(self, on: bool) -> None:
        if on:
            if not self._connected:
                self.auto_toggle.blockSignals(True)
                self.auto_toggle.setChecked(False)
                self.auto_toggle.blockSignals(False)
                self.log_line.emit("[AutoCycle] cannot start — rosbridge offline", "warn")
                return
            self._start_auto_cycle()
        else:
            self._stop_auto_cycle()

    def _start_auto_cycle(self) -> None:
        self._auto_running = True
        self.log_line.emit(
            f"[AutoCycle] armed — speed {self.speed.value()}, detect window {self.wait_spin.value()} s",
            "info",
        )
        self._auto_step_forward()

    def _stop_auto_cycle(self, silent: bool = False) -> None:
        self._auto_running = False
        self._cancel_auto_timers()
        self._auto_phase = "idle"
        self._set_auto_state("IDLE", "idle")
        if not silent:
            self._send_car("STOP")
            self.auto_state_changed.emit()
            self.log_line.emit("[AutoCycle] stopped", "warn")

    def _cancel_auto_timers(self) -> None:
        for t in self._auto_timers:
            t.stop()
        self._auto_timers.clear()

    def _auto_step_forward(self) -> None:
        if not self._auto_running:
            return
        self._cancel_auto_timers()
        self._auto_phase = "forward"
        speed = self.speed.value()
        self._set_auto_state(f"FORWARD · {speed}", "active")
        self.auto_state_changed.emit()
        self._send_car("FORWARD")
        self.rover.pulse("W")
        self.log_line.emit(f"[AutoCycle] FORWARD {speed} for 2 s", "info")
        self._schedule(2000, self._auto_step_detect)

    def _auto_step_detect(self) -> None:
        if not self._auto_running:
            return
        self._cancel_auto_timers()
        self._auto_phase = "detect"
        wait_s = self.wait_spin.value()
        self._set_auto_state(f"DETECT · ≤{wait_s}s", "active")
        self._send_car("STOP")
        self.auto_state_changed.emit()
        self.log_line.emit(f"[AutoCycle] STOP, detect window {wait_s} s", "info")
        self._schedule(wait_s * 1000, self._auto_detect_timeout)

    def _auto_detect_timeout(self) -> None:
        if not self._auto_running or self._auto_phase != "detect":
            return
        self.log_line.emit("[AutoCycle] detect window expired → moving on", "info")
        self._auto_step_forward()

    def _schedule(self, delay_ms: int, fn) -> None:
        t = QTimer(self)
        t.setSingleShot(True)
        t.timeout.connect(fn)
        self._auto_timers.append(t)
        t.start(delay_ms)

    def _set_auto_state(self, text: str, state: str) -> None:
        self.auto_state_lbl.setText(text)
        self.auto_state_lbl.setProperty("state", state)
        self.auto_state_lbl.style().unpolish(self.auto_state_lbl)
        self.auto_state_lbl.style().polish(self.auto_state_lbl)
        self.auto_state_changed.emit(state)
