"""Top-right connection indicators.

Three 8px dots, no labels by default — full status reveals via tooltip on
hover. Designed to mount as QTabWidget cornerWidget at TopRightCorner so
it occupies the otherwise-empty space to the right of the tab labels.
"""
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QFrame, QHBoxLayout, QWidget


_LABELS = {
    "ssh":       "tailscale ssh",
    "rosbridge": "rosbridge :9090",
    "mjpeg":     "mjpeg :8080",
}


class _Dot(QFrame):
    def __init__(self, kind: str, parent=None):
        super().__init__(parent)
        self.setObjectName("dot")
        self._kind = kind
        self.setFixedSize(8, 8)
        self.setProperty("state", "unknown")
        self._refresh_tip()

    def set_state(self, state: str) -> None:
        self.setProperty("state", state)
        self.style().unpolish(self)
        self.style().polish(self)
        self._refresh_tip()

    def _refresh_tip(self) -> None:
        state = self.property("state") or "unknown"
        word = {
            "ok": "connected",
            "down": "disconnected",
            "warn": "degraded",
            "unknown": "checking…",
        }.get(state, state)
        self.setToolTip(f"{_LABELS[self._kind]} — {word}")


class ConnectionBar(QWidget):
    """Compact 3-dot status indicator. Mount via setCornerWidget."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("connectionBar")
        self.setAttribute(Qt.WA_StyledBackground, True)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 18, 0)
        layout.setSpacing(10)

        self._ssh       = _Dot("ssh")
        self._rosbridge = _Dot("rosbridge")
        self._mjpeg     = _Dot("mjpeg")

        layout.addStretch(1)
        layout.addWidget(self._ssh,       0, Qt.AlignVCenter)
        layout.addWidget(self._rosbridge, 0, Qt.AlignVCenter)
        layout.addWidget(self._mjpeg,     0, Qt.AlignVCenter)

    def set_ssh(self, ok: bool) -> None:
        self._ssh.set_state("ok" if ok else "down")

    def set_rosbridge(self, ok: bool) -> None:
        self._rosbridge.set_state("ok" if ok else "down")

    def set_mjpeg(self, ok: bool) -> None:
        self._mjpeg.set_state("ok" if ok else "down")
