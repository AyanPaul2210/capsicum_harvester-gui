"""Camera panel — subscribes to /detection_image_annotated over rosbridge.

We tried web_video_server's /snapshot endpoint first; it consistently
timed out with our `CompressedImage` publisher (image_transport / QoS
mismatch). Since rosbridge is already up and we're already shipping
JPEGs, the simpler path is to subscribe directly: every message body is
a base64-encoded JPEG, decode and blit it into a QLabel.

Topic contract:
  /detection_image_annotated   sensor_msgs/CompressedImage
  payload["format"] == "jpeg"
  payload["data"]   base64 str (roslibpy default JSON encoding)
"""
from __future__ import annotations

import base64
import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget,
)


_TOPIC = "/detection_image_annotated"
_TYPE  = "sensor_msgs/CompressedImage"


class CameraPanel(QWidget):
    def __init__(self, ros_client, parent=None):
        super().__init__(parent)
        self._ros = ros_client
        self._connected = False
        self._paused = False
        self._last_pixmap: QPixmap | None = None
        self._frames_rendered = 0
        self._last_frame_t: float | None = None
        self._last_bytes: int = 0

        root = QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(8)

        # ── Header row ─────────────────────────────────────────────────
        head = QHBoxLayout()
        head.setSpacing(8)
        self._title = QLabel(f"Topic: {_TOPIC}")
        self._title.setObjectName("metric")
        head.addWidget(self._title, 1)

        self.btn_pause = QPushButton("Pause")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self._on_pause_toggled)
        head.addWidget(self.btn_pause)
        root.addLayout(head)

        # ── Image area ─────────────────────────────────────────────────
        self._image = QLabel()
        self._image.setObjectName("cameraView")
        self._image.setAlignment(Qt.AlignCenter)
        self._image.setMinimumHeight(360)
        self._image.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self._image.setText("Waiting for first frame…")
        root.addWidget(self._image, 1)

        # ── Footer ─────────────────────────────────────────────────────
        self._status = QLabel("idle — rosbridge not connected")
        self._status.setObjectName("hint")
        self._status.setAlignment(Qt.AlignCenter)
        root.addWidget(self._status)

        ros_client.connected.connect(self._on_connected)
        ros_client.disconnected.connect(self._on_disconnected)
        ros_client.message.connect(self._on_message)

        # Periodic status refresh — updates fps / kbps even if no new
        # frame arrives, so the user sees if the stream stalls.
        self._status_timer = QTimer(self)
        self._status_timer.setInterval(500)
        self._status_timer.timeout.connect(self._refresh_status)
        self._status_timer.start()

    # --- ros lifecycle --------------------------------------------------
    def _on_connected(self) -> None:
        self._connected = True
        if not self._paused:
            self._ros.subscribe(_TOPIC, _TYPE)
        self._refresh_status()

    def _on_disconnected(self) -> None:
        self._connected = False
        self._refresh_status()

    def _on_message(self, topic: str, payload: dict) -> None:
        if topic != _TOPIC or self._paused:
            return
        raw = payload.get("data")
        if not raw:
            return
        # roslibpy delivers binary blobs as base64-encoded strings by
        # default. Be defensive: handle both str and bytes-like.
        try:
            if isinstance(raw, str):
                jpeg = base64.b64decode(raw)
            elif isinstance(raw, (bytes, bytearray)):
                jpeg = bytes(raw)
            else:
                jpeg = base64.b64decode(str(raw))
        except Exception as exc:
            self._status.setText(f"decode error: {exc!r}")
            return

        img = QImage()
        if not img.loadFromData(jpeg, "JPEG") and not img.loadFromData(jpeg):
            self._status.setText(f"image decode failed ({len(jpeg)} B)")
            return

        pix = QPixmap.fromImage(img)
        self._last_pixmap = pix
        self._render(pix)
        self._frames_rendered += 1
        self._last_frame_t = time.monotonic()
        self._last_bytes = len(jpeg)

    # --- buttons --------------------------------------------------------
    def _on_pause_toggled(self, paused: bool) -> None:
        self._paused = paused
        self.btn_pause.setText("Resume" if paused else "Pause")
        if paused:
            self._status.setText("paused")
        elif self._connected:
            self._ros.subscribe(_TOPIC, _TYPE)
            self._refresh_status()

    # --- render ---------------------------------------------------------
    def _render(self, pix: QPixmap) -> None:
        scaled = pix.scaled(
            self._image.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        self._image.setPixmap(scaled)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if self._last_pixmap is not None:
            self._render(self._last_pixmap)

    # --- status footer --------------------------------------------------
    def _refresh_status(self) -> None:
        if self._paused:
            self._status.setText("paused")
            return
        if not self._connected:
            self._status.setText("idle — rosbridge not connected")
            return
        if self._last_frame_t is None:
            self._status.setText(f"subscribed to {_TOPIC} — waiting for first frame…")
            return
        age = time.monotonic() - self._last_frame_t
        if age > 3.0:
            self._status.setText(
                f"stalled — last frame {age:.1f} s ago "
                f"(total {self._frames_rendered})"
            )
        else:
            self._status.setText(
                f"streaming — {self._frames_rendered} frames, "
                f"last {self._last_bytes/1024:.1f} kB, {age*1000:.0f} ms ago"
            )
