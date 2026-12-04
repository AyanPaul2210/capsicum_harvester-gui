"""
Wraps SSH calls in QProcess. Each SshSession is one running
remote command; stdout/stderr stream out as `line(text, level)` Qt signals
and `finished(int)` fires on exit.
"""
from __future__ import annotations

import pathlib

from PySide6.QtCore import QObject, QProcess, Signal

from .. import config

_KEY = str(pathlib.Path(__file__).parent / "gui_id_ed25519")


def _build_args(cmd: str) -> list[str]:
    target = f"{config.PI_USER}@{config.TAILSCALE_IP}"
    return [
        "-i", _KEY,
        "-o", "StrictHostKeyChecking=no",
        "-o", "PasswordAuthentication=no",
        target, "--", cmd,
    ]


class SshSession(QObject):
    line     = Signal(str, str)   # (text, "stdout" | "stderr")
    started  = Signal()
    finished = Signal(int)        # exit code (or -1 if it failed to start)

    def __init__(self, cmd: str, parent=None):
        super().__init__(parent)
        self._cmd = cmd
        self._proc = QProcess(self)
        self._proc.setProcessChannelMode(QProcess.SeparateChannels)
        self._proc.readyReadStandardOutput.connect(self._read_stdout)
        self._proc.readyReadStandardError.connect(self._read_stderr)
        self._proc.started.connect(self.started)
        self._proc.finished.connect(self._on_finished)
        self._proc.errorOccurred.connect(self._on_error)
        self._error_emitted = False

    def start(self) -> None:
        self._proc.start("ssh", _build_args(self._cmd))

    def stop(self) -> None:
        if self._proc.state() != QProcess.NotRunning:
            self._proc.kill()
            self._proc.waitForFinished(2000)

    def is_running(self) -> bool:
        return self._proc.state() != QProcess.NotRunning

    def _read_stdout(self) -> None:
        data = bytes(self._proc.readAllStandardOutput()).decode("utf-8", "replace")
        for ln in data.splitlines():
            if ln:
                self.line.emit(ln, "stdout")

    def _read_stderr(self) -> None:
        data = bytes(self._proc.readAllStandardError()).decode("utf-8", "replace")
        for ln in data.splitlines():
            if ln:
                self.line.emit(ln, "stderr")

    def _on_finished(self, exit_code: int, _status) -> None:
        if self._error_emitted:
            return
        self.finished.emit(exit_code)

    def _on_error(self, err) -> None:
        # FailedToStart fires when tailscale.exe is not on PATH.
        self._error_emitted = True
        self.line.emit(f"[ssh_runner] QProcess error: {err}", "stderr")
        self.finished.emit(-1)
