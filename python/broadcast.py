"""Tiny WebSocket broadcaster: pushes lines of text to every connected browser.

Requires:  pip install websockets   (version 12 or newer)
Used by robot/server.py; the viewer connects to ws://localhost:8765.
"""
import json
import threading

from websockets.sync.server import serve


class Broadcaster:
    def __init__(self, host="127.0.0.1", port=8765, origins=None):
        self._clients = set()
        self._lock = threading.Lock()
        self._last = None          # the newest message, replayed to a browser that connects late
        kwargs = {"compression": None}   # frames are small: compressing only costs CPU
        if origins is not None:
            kwargs["origins"] = origins  # browsers must come from one of these pages (None = any non-browser client)
        self._server = serve(self._handler, host, port, **kwargs)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def _handler(self, conn):
        with self._lock:
            self._clients.add(conn)
            last = self._last
        try:
            if last is not None:
                conn.send(last)
            for _ in conn:  # ignore anything the browser sends; blocks until it disconnects
                pass
        except Exception:
            pass
        finally:
            with self._lock:
                self._clients.discard(conn)

    def client_count(self):
        with self._lock:
            return len(self._clients)

    def send_text(self, text):
        """Send one ready-made line of text (for example a JSON line) to every connected browser."""
        with self._lock:
            self._last = text
            clients = list(self._clients)
        for c in clients:
            try:
                c.send(text)
            except Exception:
                with self._lock:
                    self._clients.discard(c)

    def send(self, payload):
        """Send one JSON-serializable object."""
        self.send_text(json.dumps(payload, separators=(",", ":")))

    def close(self):
        self._server.shutdown()
