#!/usr/bin/env python3
"""Live lidar web display. Stdlib only (plus pyserial for a real device).

    python3 server.py                         # read /dev/serial0, serve on :8000
    python3 server.py --replay samples/capture.bin   # replay a recording
"""
from __future__ import annotations

import argparse
import json
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from lidar import PACKET_LEN, Parser, ScanAssembler

STATIC = Path(__file__).parent / "static"


class Latest:
    """Holds the most recent complete scan, with a condition to wait on."""

    def __init__(self):
        self.cond = threading.Condition()
        self.seq = 0
        self.payload = b""

    def publish(self, scan, speed, stats):
        msg = {
            "seq": self.seq + 1,
            "rpm": round(speed / 6, 1),
            "good": stats.good,
            "bad": stats.bad,
            # [angle_deg, distance_mm, intensity]
            "points": [[round(p.angle, 2), p.distance, p.intensity] for p in scan],
        }
        with self.cond:
            self.seq += 1
            self.payload = json.dumps(msg, separators=(",", ":")).encode()
            self.cond.notify_all()

    def wait(self, after_seq, timeout=5.0):
        with self.cond:
            self.cond.wait_for(lambda: self.seq != after_seq, timeout)
            return self.seq, self.payload


def serial_source(port, baud):
    import serial

    with serial.Serial(port, baud, timeout=1) as s:
        s.reset_input_buffer()
        while True:
            # batch reads: waking on every UART FIFO flush costs ~40% of a core
            time.sleep(0.02)
            yield s.read(s.in_waiting or PACKET_LEN)


def replay_source(path):
    data = Path(path).read_bytes()
    chunk = PACKET_LEN * 10  # 10 packets ~= 20 ms of wire time at 230400 baud
    while True:
        for i in range(0, len(data), chunk):
            yield data[i : i + chunk]
            time.sleep(chunk * 10 / 230400)


def reader(source, latest: Latest):
    parser, asm = Parser(), ScanAssembler()
    for data in source:
        for pkt in parser.feed(data):
            scan = asm.add(pkt)
            if scan:
                latest.publish(scan, asm.speed, parser)


def make_handler(latest: Latest):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/stream":
                return self.stream()
            name = "index.html" if self.path in ("/", "/index.html") else None
            if not name:
                return self.send_error(HTTPStatus.NOT_FOUND)
            body = (STATIC / name).read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            seq = 0
            try:
                while True:
                    new_seq, payload = latest.wait(seq)
                    if new_seq == seq:
                        self.wfile.write(b": keepalive\n\n")
                    else:
                        seq = new_seq
                        self.wfile.write(b"data: " + payload + b"\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, default=230400)
    ap.add_argument("--replay", help="replay a raw capture file instead of reading serial")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--http-port", type=int, default=8000)
    args = ap.parse_args()

    latest = Latest()
    source = replay_source(args.replay) if args.replay else serial_source(args.port, args.baud)
    threading.Thread(target=reader, args=(source, latest), daemon=True).start()

    srv = ThreadingHTTPServer((args.host, args.http_port), make_handler(latest))
    srv.daemon_threads = True
    print(f"serving on http://{args.host}:{args.http_port}/")
    srv.serve_forever()


if __name__ == "__main__":
    main()
