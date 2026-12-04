from __future__ import annotations

from PySide6.QtGui import QColor, QTextCharFormat, QTextCursor
from PySide6.QtWidgets import (
    QHBoxLayout, QPlainTextEdit, QPushButton, QVBoxLayout, QWidget,
)

from .. import config
from ..comms.ssh_runner import SshSession


class DockerPanel(QWidget):
    """
    Phase 1: Start, Stop, Restart, Logs buttons that drive the caprobo
    container on the Pi via tailscale ssh. Output streams to the log view.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self._cmd_session:  SshSession | None = None
        self._logs_session: SshSession | None = None

        root = QVBoxLayout(self)

        btns = QHBoxLayout()
        self.btn_start   = QPushButton("Start")
        self.btn_stop    = QPushButton("Stop")
        self.btn_restart = QPushButton("Restart")
        self.btn_logs    = QPushButton("Logs")
        self.btn_logs.setCheckable(True)
        for b in (self.btn_start, self.btn_stop, self.btn_restart, self.btn_logs):
            btns.addWidget(b)
        btns.addStretch(1)
        root.addLayout(btns)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(5000)
        self.log_view.setObjectName("logView")
        root.addWidget(self.log_view, 1)

        self.btn_start.clicked.connect(self._on_start)
        self.btn_stop.clicked.connect(self._on_stop)
        self.btn_restart.clicked.connect(self._on_restart)
        self.btn_logs.toggled.connect(self._on_logs_toggled)

    # --- button handlers -----------------------------------------------
    def _on_start(self) -> None:
        self._run_cmd(f"bash {config.PI_REPO_PATH}/deploy/start_pi.sh")

    def _on_stop(self) -> None:
        self._run_cmd(f"bash {config.PI_REPO_PATH}/deploy/stop_pi.sh")

    def _on_restart(self) -> None:
        self._run_cmd(
            f"bash {config.PI_REPO_PATH}/deploy/stop_pi.sh; "
            f"bash {config.PI_REPO_PATH}/deploy/start_pi.sh"
        )

    def _on_logs_toggled(self, checked: bool) -> None:
        if checked:
            self._start_logs()
            self.btn_logs.setText("Stop logs")
        else:
            self._stop_logs()
            self.btn_logs.setText("Logs")

    # --- session management --------------------------------------------
    def _run_cmd(self, cmd: str) -> None:
        if self._cmd_session and self._cmd_session.is_running():
            self._append("(another command is still running, ignoring click)", "warn")
            return
        self._set_cmd_buttons_enabled(False)
        self._append(f"$ {cmd}", "info")
        self._cmd_session = SshSession(cmd, self)
        self._cmd_session.line.connect(self._on_line)
        self._cmd_session.finished.connect(self._on_cmd_finished)
        self._cmd_session.start()

    def _on_cmd_finished(self, code: int) -> None:
        self._append(f"(exit {code})", "info" if code == 0 else "warn")
        self._set_cmd_buttons_enabled(True)

    def _set_cmd_buttons_enabled(self, on: bool) -> None:
        self.btn_start.setEnabled(on)
        self.btn_stop.setEnabled(on)
        self.btn_restart.setEnabled(on)

    def _start_logs(self) -> None:
        self._stop_logs()
        cmd = f"docker logs -f --tail 200 {config.CONTAINER_NAME}"
        self._append(f"$ {cmd}", "info")
        self._logs_session = SshSession(cmd, self)
        self._logs_session.line.connect(self._on_line)
        self._logs_session.finished.connect(self._on_logs_finished)
        self._logs_session.start()

    def _stop_logs(self) -> None:
        if self._logs_session and self._logs_session.is_running():
            self._logs_session.stop()
        self._logs_session = None

    def _on_logs_finished(self, exit_code: int) -> None:
        self._append(f"(logs stream ended, exit {exit_code})", "info")
        if self.btn_logs.isChecked():
            self.btn_logs.blockSignals(True)
            self.btn_logs.setChecked(False)
            self.btn_logs.setText("Logs")
            self.btn_logs.blockSignals(False)

    # --- log view ------------------------------------------------------
    def _on_line(self, text: str, level: str) -> None:
        self._append(text, "err" if level == "stderr" else "out")

    def append_external(self, text: str, kind: str) -> None:
        """Public: let other widgets (e.g. drive panel E-STOP) write here."""
        self._append(text, kind)

    def _append(self, text: str, kind: str) -> None:
        # kind in {"out", "err", "info", "warn"}
        cursor = self.log_view.textCursor()
        fmt = QTextCharFormat()
        if kind == "info":
            fmt.setForeground(QColor("#7ca0ff"))
        elif kind == "warn":
            fmt.setForeground(QColor("#e0a040"))
        elif kind == "err":
            fmt.setForeground(QColor("#ff6868"))
        else:
            fmt.setForeground(QColor("#dddddd"))
        cursor.movePosition(QTextCursor.End)
        cursor.insertText(text + "\n", fmt)
        self.log_view.setTextCursor(cursor)
