"""Single-car relay. The board pulls only the listed local control operations."""
from collections import deque
from dataclasses import dataclass
from functools import partial
from hmac import compare_digest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address, IPv4Network
from pathlib import Path
from threading import Condition
from time import monotonic, time
import json
import os
import re
import sqlite3

from course_store import CourseStore, InvalidCourse


APP = Path(__file__).resolve().parent
DB = Path(os.environ.get("STATE_DIRECTORY", str(APP))) / "trail-events.sqlite3"
MAX_EVENTS = 2400
ONLINE_WINDOW = 4.0
PRIVATE_NETWORKS = tuple(IPv4Network(block) for block in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))


@dataclass
class Job:
    id: int
    kind: str
    body: bytes
    expires: float
    result: tuple[int, bytes] | None = None


class Relay:
    def __init__(self):
        self.condition = Condition()
        self.queue = deque()
        self.pending = {}
        self.latest_keep = None
        self.next_id = int(time()) % 2_000_000_000
        self.last_seen = float("-inf")
        self.boot = None
        self.snapshot = b""
        self.token = os.environ["TRAIL_DEVICE_TOKEN"]
        self.db = sqlite3.connect(DB, check_same_thread=False)
        self.courses = CourseStore(self.db)
        with self.db:
            self.db.execute("CREATE TABLE IF NOT EXISTS logs(boot INTEGER, seq INTEGER, "
                            "received INTEGER, payload BLOB, PRIMARY KEY(boot, seq))")

    def online(self):
        return monotonic() - self.last_seen < ONLINE_WINDOW

    def accept(self, boot, ack_id, code, answer, state, events):
        with self.condition:
            if self.boot is not None and self.boot != boot:
                for job in self.pending.values():
                    job.result = (409, "小车已复位，请重新操作".encode())
                self.queue.clear()
                self.latest_keep = None
            self.boot, self.last_seen, self.snapshot = boot, monotonic(), state
            if ack_id in self.pending and 200 <= code <= 599:
                self.pending[ack_id].result = (code, answer)
            if events:
                now = int(time())
                with self.db:
                    self.db.executemany("INSERT OR IGNORE INTO logs VALUES (?,?,?,?)",
                                        [(boot, seq, now, row) for seq, row in events])
                    self.db.execute(
                        "DELETE FROM logs WHERE rowid <= (SELECT rowid FROM logs ORDER BY rowid "
                        "DESC LIMIT 1 OFFSET ?)", (MAX_EVENTS,))
            self.condition.notify_all()
            while self.queue:
                job = self.queue.popleft()
                if job.id in self.pending and job.result is None and monotonic() < job.expires:
                    return f"{job.id}\n{job.kind}\n".encode() + job.body
            keep, self.latest_keep = self.latest_keep, None
            if keep and monotonic() < keep.expires:
                return f"{keep.id}\ncmd\n".encode() + keep.body
            return b""

    def request(self, kind, body):
        with self.condition:
            if not self.online():
                return 503, "小车未连接服务器".encode()
            safety_stop = kind == "cmd" and body == b"stop"
            if kind == "cmd" and body.startswith(b"keep,"):
                self.next_id += 1
                self.latest_keep = Job(self.next_id, kind, body, monotonic() + 0.75)
                return 202, b""
            if len(self.pending) >= 12 and not safety_stop:
                return 429, "上一项操作仍在等待车端回应".encode()
            if safety_stop:
                self.latest_keep = None
                for queued in self.queue:
                    queued.result = (409, "已取消，停车优先".encode())
                self.queue.clear()
                self.condition.notify_all()
            self.next_id += 1
            command = kind == "cmd"
            # Keep a short lifetime for nonzero motion. Stop and configuration may wait longer.
            age = 1.20 if command and not safety_stop else 2.4
            job = Job(self.next_id, kind, body, monotonic() + age)
            self.pending[job.id] = job
            if safety_stop:
                self.queue.appendleft(job)
            else:
                self.queue.append(job)
            try:
                if self.condition.wait_for(lambda: job.result is not None, 3.5):
                    return job.result
                return 504, "车端未及时确认，请查看小车状态。".encode()
            finally:
                self.pending.pop(job.id, None)
                if job in self.queue:
                    self.queue.remove(job)

    def logs(self):
        with self.condition:
            rows = self.db.execute(
                "SELECT boot, received, payload FROM logs ORDER BY rowid DESC LIMIT 400").fetchall()
        output = []
        for boot, received, payload in reversed(rows):
            item = json.loads(payload)
            item["boot"] = boot
            item["received_unix"] = received
            output.append(json.dumps(item, separators=(",", ":")).encode())
        return b"\n".join(output) + (b"\n" if output else b"")


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def __init__(self, *args, relay, **kwargs):
        self.relay = relay
        super().__init__(*args, **kwargs)

    def log_request(self, code="-", size="-"):
        if str(code).startswith("5"):
            super().log_request(code, size)

    def respond(self, code, body=b"", content_type="text/plain; charset=utf-8", lan_origin=""):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                         f"connect-src 'self'{lan_origin}; form-action 'self'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        if body:
            self.wfile.write(body)

    def read_body(self, limit):
        size = int(self.headers.get("Content-Length", "0"))
        if not 0 < size <= limit:
            raise ValueError
        self.connection.settimeout(4)
        body = self.rfile.read(size)
        if len(body) != size:
            raise ValueError
        return body

    def do_GET(self):
        if self.path == "/":
            with self.relay.condition:
                live = json.loads(self.relay.snapshot or b"{}")
            legacy = APP / "setup-legacy.html"
            if live.get("api_version") == 2 or not live:
                origin = ""
                address = b""
                try:
                    ip = IPv4Address(live.get("sta_ip", ""))
                    if any(ip in network for network in PRIVATE_NETWORKS):
                        origin = f" http://{ip}"
                        address = str(ip).encode("ascii")
                except (ValueError, TypeError):
                    pass
                page = (APP / "dashboard.html").read_bytes().replace(
                    b'name="trail-lan-address" content=""',
                    b'name="trail-lan-address" content="' + address + b'"', 1)
                return self.respond(200, page, "text/html; charset=utf-8", origin)
            page = legacy if "course" not in live and legacy.is_file() else APP / "setup.html"
            return self.respond(200, page.read_bytes(), "text/html; charset=utf-8")
        if self.path == "/api/courses":
            with self.relay.condition:
                data = self.relay.courses.list()
            return self.respond(200, json.dumps(data).encode(), "application/json")
        course = re.fullmatch(r"/api/course-map/([0-9]{1,10})", self.path)
        if course:
            with self.relay.condition:
                geometry = self.relay.courses.geometry(int(course[1]))
            return self.respond(200, json.dumps(geometry).encode(), "application/json") if geometry else self.respond(404)
        if self.path == "/api/status":
            with self.relay.condition:
                state = self.relay.snapshot if self.relay.online() else b""
            return self.respond(200, state, "application/json") if state else self.respond(503)
        if self.path == "/api/config":
            code, answer = self.relay.request("config-get", b"")
            return self.respond(code, answer, "application/json" if code == 200 else "text/plain; charset=utf-8")
        if self.path == "/api/log":
            return self.respond(200, self.relay.logs(), "application/x-ndjson; charset=utf-8")
        return self.respond(404)

    def do_POST(self):
        if self.path in ("/device", "/device?course=1"):
            return self.device()
        if self.path == "/api/courses":
            if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/json":
                self.close_connection = True
                return self.respond(403)
            try:
                draft = json.loads(self.read_body(1024))
                with self.relay.condition:
                    course_id = self.relay.courses.create(draft)
            except InvalidCourse as error:
                return self.respond(422, str(error).encode())
            except (ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(400)
            return self.respond(201, json.dumps({"id": course_id}).encode(), "application/json")
        marks = re.fullmatch(r"/api/course-marks/([0-9]{1,10})", self.path)
        if marks:
            if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/json":
                self.close_connection = True
                return self.respond(403)
            try:
                values = json.loads(self.read_body(1024))
                with self.relay.condition:
                    plan = self.relay.courses.save_marks(int(marks[1]), values)
                return self.respond(200, json.dumps(plan).encode(), "application/json")
            except InvalidCourse as error:
                return self.respond(409, str(error).encode())
            except (ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(400)
        if self.path == "/api/course-select":
            if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/x-www-form-urlencoded":
                self.close_connection = True
                return self.respond(403)
            try:
                raw = self.read_body(24)
                if not re.fullmatch(rb"[0-9]{1,10}(?::[0-9]{1,10})?", raw):
                    raise ValueError
                with self.relay.condition:
                    packet = self.relay.courses.packet(*map(int, raw.split(b":")))
            except InvalidCourse as error:
                return self.respond(409, str(error).encode())
            except (ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(400)
            if packet is None:
                return self.respond(404, "赛道不存在".encode())
            code, answer = self.relay.request("course-select", packet)
            return self.respond(code, answer)
        if self.path not in ("/api/command", "/api/config"):
            self.close_connection = True
            return self.respond(404)
        if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/x-www-form-urlencoded":
            self.close_connection = True
            return self.respond(403)
        try:
            body = self.read_body(2300 if self.path == "/api/config" else 70)
            if self.path == "/api/command" and not re.fullmatch(
                rb"stop|(?:move|track|race|target|speed|keep|steer|pan|ir|drift),[0-9]{1,10},-?[0-9]{1,3},-?[0-9]{1,3}", body
            ):
                raise ValueError
        except (ValueError, TimeoutError):
            self.close_connection = True
            return self.respond(400)
        kind = "cmd" if self.path == "/api/command" else "config-set"
        code, answer = self.relay.request(kind, body)
        return self.respond(code, answer)

    def device(self):
        received = self.headers.get("Authorization", "")
        if not received.isascii() or not compare_digest(received, "Bearer " + self.relay.token):
            self.close_connection = True
            return self.respond(401)
        if self.path == "/device?course=1":
            try:
                body = self.read_body(6400)
                with self.relay.condition:
                    course = self.relay.courses.accept(body)
                return self.respond(200, str(course).encode())
            except (InvalidCourse, ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(422)
        try:
            header, payload = self.read_body(19200).split(b"\n", 1)
            boot, ack_id, code, reply_len, state_len = map(int, header.split())
            if not (0 <= boot <= 0xFFFFFFFF and 0 <= ack_id <= 0xFFFFFFFF and
                    0 <= reply_len <= 15999 and 2 <= state_len <= 1151 and reply_len + state_len <= len(payload)):
                raise ValueError
            answer = payload[:reply_len]
            state = payload[reply_len:reply_len + state_len]
            live = json.loads(state)
            if not isinstance(live, dict) or not isinstance(live.get("epoch"), int):
                raise ValueError
            events = []
            for row in payload[reply_len + state_len:].splitlines():
                if len(row) > 370:
                    raise ValueError
                event = json.loads(row)
                seq = event.get("seq") if isinstance(event, dict) else None
                if not isinstance(seq, int) or not 0 < seq <= 0xFFFFFFFF:
                    raise ValueError
                events.append((seq, row))
        except (ValueError, TimeoutError):
            self.close_connection = True
            return self.respond(400)
        output = self.relay.accept(boot, ack_id, code, answer, state, events)
        return self.respond(200 if output else 204, output, "application/octet-stream")


if __name__ == "__main__":
    bind = int(os.environ.get("TRAIL_PORT", "18765"))
    with ThreadingHTTPServer(("127.0.0.1", bind), partial(Handler, relay=Relay())) as server:
        server.serve_forever()
