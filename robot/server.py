"""Local server for the robot hand viewer.
 
    python robot/server.py                                   # viewer only: sliders and the demo animation
    ... | stream_analyzer --joints | python robot/server.py  # live: the hand follows your hand
 
It does two things:
  * serves this robot/ folder over HTTP (default port 8000), so the browser can load the model;
  * reads one JSON line per frame from stdin and pushes it to the browser over a WebSocket (default port 8765).
 
Then open  http://localhost:8000/viewer/index.html
Needs:  pip install websockets
"""
import argparse
import functools
import http.server
import os
import sys
import threading
import time
 
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "python"))
from broadcast import Broadcaster  # noqa: E402
 
 
class QuietHandler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map,
                      ".js": "text/javascript", ".json": "application/json", ".glb": "model/gltf-binary"}
 
    def log_message(self, *args):  # keep the terminal for status messages
        pass
 
    def end_headers(self):
        self.send_header("Cache-Control", "no-store")  # always the latest files while you are editing them
        super().end_headers()
 
 
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1", help="127.0.0.1 = only this computer can connect (recommended)")
    ap.add_argument("--no-stdin", action="store_true", help="do not read pose lines from stdin")
    ap.add_argument("--exit-on-eof", action="store_true", help="stop when the input ends (default: keep serving)")
    args = ap.parse_args()
 
    def port_busy(port):
        print("\nCannot start: port %d is already in use." % port, file=sys.stderr)
        print("Another robot\\server.py (or another program) is still running. Close its window or press Ctrl+C in it,", file=sys.stderr)
        print("then start this again. (Or choose other ports: --http-port 8001 --ws-port 8766.)", file=sys.stderr)
        sys.exit(1)
 
    try:
        httpd = http.server.ThreadingHTTPServer((args.host, args.http_port),
                                                functools.partial(QuietHandler, directory=HERE))
    except OSError:
        port_busy(args.http_port)
    origins = [None] + ["http://%s:%d" % (h, args.http_port) for h in ("localhost", "127.0.0.1")]
    try:
        bc = Broadcaster(args.host, args.ws_port, origins=origins)
    except OSError:
        httpd.server_close()
        port_busy(args.ws_port)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
 
    print("Robot hand viewer:  http://localhost:%d/viewer/index.html" % args.http_port, file=sys.stderr)
    print("Pose stream (WebSocket) on port %d. Press Ctrl+C to stop." % args.ws_port, file=sys.stderr)
 
    try:
        if args.no_stdin or sys.stdin is None or sys.stdin.isatty():
            while True:
                time.sleep(1)
        count = 0
        for raw in sys.stdin.buffer:
            text = raw.decode("utf-8", "replace").strip()
            if not text:
                continue
            bc.send_text(text)
            count += 1
            if count == 1:
                print("Receiving pose data. Open the viewer page now if it is not open yet.", file=sys.stderr)
        print("Input ended after %d frames." % count, file=sys.stderr)
        if args.exit_on_eof:
            return
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        bc.close()
        httpd.shutdown()
 
 
if __name__ == "__main__":
    main()
 