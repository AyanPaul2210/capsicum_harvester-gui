"""
roslibpy wrapper that runs in its own daemon thread and exposes Qt signals.

Owns:
  - the rosbridge WebSocket connection (host:9090)
  - reconnect loop with capped backoff (1 → 2 → 4 → 5 s)
  - subscribe/publish helpers that forward into the roslibpy thread

Emits (always queued onto the GUI thread by Qt):
  - connected()                -- WebSocket handshake completed
  - disconnected()             -- socket dropped, or connect attempt failed
  - message(topic, payload)    -- one message arrived; payload is a dict

Implementation notes:
- roslibpy is built on Twisted. Twisted's reactor is a process-wide singleton
  that cannot be restarted once stopped. So this class keeps **one**
  roslibpy.Ros instance for the lifetime of the app and calls .connect() to
  retry — never .terminate() — until stop() is invoked.
- The 'connection'/'close' event names that roslibpy.Ros.on() exposes have
  varied across versions; the only reliable status source is the
  Ros.is_connected property. We poll it from our worker thread.
"""
from __future__ import annotations

import threading
import time
from typing import Any

import roslibpy
from PySide6.QtCore import QObject, Signal


# Set ROS_CLIENT_DEBUG=1 to print connect/disconnect/publish events to stdout.
import os
_DEBUG = os.environ.get("ROS_CLIENT_DEBUG", "1") == "1"


def _dbg(*args: Any) -> None:
    if _DEBUG:
        print("[ros_client]", *args, flush=True)


class RosClient(QObject):
    connected    = Signal()
    disconnected = Signal()
    message      = Signal(str, dict)

    def __init__(self, host: str, port: int, parent=None):
        super().__init__(parent)
        self._host = host
        self._port = port
        self._ros: roslibpy.Ros | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._is_connected = False
        self._subs: dict[str, str] = {}                     # topic -> msg_type
        self._sub_objs: dict[str, roslibpy.Topic] = {}
        self._pub_objs: dict[str, roslibpy.Topic] = {}
        self._lock = threading.Lock()

    # --- lifecycle -----------------------------------------------------
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="RosClient", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        ros = self._ros
        if ros is not None:
            try:
                if ros.is_connected:
                    ros.close()
            except Exception:
                pass
            try:
                ros.terminate()  # stops the Twisted reactor — final shutdown only
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        self._thread = None

    def is_connected(self) -> bool:
        return self._is_connected

    # --- public API (call from GUI thread) -----------------------------
    def subscribe(self, topic: str, msg_type: str) -> None:
        """Register a subscription. Re-applied on every reconnect."""
        with self._lock:
            self._subs[topic] = msg_type
        if self._is_connected:
            self._attach_sub(topic, msg_type)

    def publish(self, topic: str, msg_type: str, payload: dict[str, Any]) -> bool:
        """Publish one message. Returns True if dispatched, False if offline."""
        ros = self._ros
        if not self._is_connected or ros is None:
            _dbg(f"publish {topic} dropped — not connected")
            return False
        try:
            pub = self._pub_objs.get(topic)
            if pub is None:
                pub = roslibpy.Topic(ros, topic, msg_type)
                pub.advertise()
                self._pub_objs[topic] = pub
            pub.publish(roslibpy.Message(payload))
            _dbg(f"publish {topic} {payload}")
            return True
        except Exception as exc:
            _dbg(f"publish {topic} FAILED: {exc!r}")
            return False

    # --- internals -----------------------------------------------------
    def _run(self) -> None:
        # Route Twisted's internal log to stdout so connection errors are
        # visible. Without this, autobahn handshake failures vanish silently
        # inside the reactor thread.
        if _DEBUG:
            try:
                import sys
                from twisted.python import log as _twisted_log
                _twisted_log.startLogging(sys.stdout, setStdout=False)
            except Exception as exc:
                _dbg(f"twisted log hookup failed: {exc!r}")

        # One Ros instance, one Twisted reactor, for the life of the app.
        self._ros = roslibpy.Ros(host=self._host, port=self._port)
        _dbg(f"connecting to ws://{self._host}:{self._port}")

        backoff = 1.0
        first_failure_emitted = False

        while not self._stop.is_set():
            # --- (re)connect attempt ---
            # Use Ros.run() rather than just .connect(): on roslibpy 1.x the
            # connection only materialises when something blocks on the
            # manager's _ready_event. .run() = connect() + wait_for_ready().
            # Clear the ready event first so a stale 'set' from a previous
            # session doesn't make wait_for_ready() return instantly without
            # a real connection.
            try:
                self._ros.factory.manager._ready_event.clear()
            except Exception:
                pass
            try:
                self._ros.run(timeout=5)  # raises on timeout
            except Exception as exc:
                _dbg(f"run(timeout=5) raised: {exc!r}")

            if self._stop.is_set():
                break

            if not self._ros.is_connected:
                # Connect failed. Emit one disconnect so the LED goes red even
                # on the first failed attempt (no prior connected state).
                if not first_failure_emitted:
                    first_failure_emitted = True
                    _dbg(f"initial connect failed — backoff {backoff:.1f}s")
                    self.disconnected.emit()
                else:
                    _dbg(f"connect retry failed — backoff {backoff:.1f}s")
                time.sleep(backoff)
                backoff = min(backoff * 2, 5.0)
                continue

            # --- connected: re-attach subs, emit, then watch for disconnect ---
            self._is_connected = True
            first_failure_emitted = False
            self._pub_objs.clear()  # old publisher Topics are dead handles
            with self._lock:
                subs = list(self._subs.items())
            for topic, msg_type in subs:
                self._attach_sub(topic, msg_type)
            _dbg(f"WebSocket connected (re-attached {len(subs)} sub(s))")
            self.connected.emit()
            backoff = 1.0

            while not self._stop.is_set() and self._ros.is_connected:
                time.sleep(0.3)

            if self._stop.is_set():
                break

            # Disconnect detected.
            self._is_connected = False
            self._sub_objs.clear()
            _dbg("WebSocket dropped — will retry")
            self.disconnected.emit()
            time.sleep(backoff)

    def _attach_sub(self, topic: str, msg_type: str) -> None:
        ros = self._ros
        if ros is None:
            return
        try:
            old = self._sub_objs.pop(topic, None)
            if old is not None:
                try:
                    old.unsubscribe()
                except Exception:
                    pass
            sub = roslibpy.Topic(ros, topic, msg_type)
            sub.subscribe(lambda payload, t=topic: self.message.emit(t, dict(payload)))
            self._sub_objs[topic] = sub
            _dbg(f"subscribed {topic} ({msg_type})")
        except Exception as exc:
            _dbg(f"subscribe {topic} FAILED: {exc!r}")
