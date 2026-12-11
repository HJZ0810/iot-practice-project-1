"""Validate lap observations and compact them into a cyclic wheel/steering profile."""
from statistics import median
import re
import time

BIN_MM = 100
MIN_BINS = 30
MAX_BINS = 240


class InvalidCourse(ValueError):
    pass


class CourseStore:
    def __init__(self, db):
        self.db = db
        with db:
            db.execute("""CREATE TABLE IF NOT EXISTS courses (
                id INTEGER PRIMARY KEY, epoch INTEGER UNIQUE NOT NULL,
                created INTEGER NOT NULL, count INTEGER NOT NULL, quality INTEGER NOT NULL,
                observations BLOB NOT NULL, profile BLOB NOT NULL, verified INTEGER NOT NULL DEFAULT 0
            )""")
            db.execute("""CREATE TABLE IF NOT EXISTS course_validation (
                epoch INTEGER PRIMARY KEY, course_id INTEGER NOT NULL,
                count INTEGER NOT NULL, quality INTEGER NOT NULL, checked INTEGER NOT NULL
            )""")

    def list(self):
        rows = self.db.execute(
            "SELECT id, created, count, quality, verified FROM courses ORDER BY id DESC LIMIT 50"
        )
        return [{"id": i, "created": t, "length_mm": n * BIN_MM, "quality": q, "verified": bool(v)}
                for i, t, n, q, v in rows]

    def packet(self, course_id):
        if course_id == 0:
            return b"0"
        row = self.db.execute("SELECT profile,verified FROM courses WHERE id=?", (course_id,)).fetchone()
        if row is None:
            return None
        profile, verified = row
        return f"{course_id},{verified},{profile.hex()}".encode()

    def accept(self, body):
        lines = body.splitlines()
        if not lines or not re.fullmatch(rb"[0-9]{1,10},(?:8|16),[0-9]{1,10},[0-9]{2,3},[0-9]{2,3}", lines[0]):
            raise InvalidCourse("Invalid run header")
        epoch, mode, course, count, quality = map(int, lines[0].split(b","))
        if not (0 <= epoch <= 0xFFFFFFFF and course <= 0xFFFFFFFF and
                MIN_BINS <= count <= MAX_BINS and 83 <= quality <= 100):
            raise InvalidCourse("Run lacks reliable distance or optical coverage")
        now = int(time.time())
        with self.db:
            if mode == 16:
                result = self.db.execute("SELECT count FROM courses WHERE id=?", (course,)).fetchone()
                if len(lines) != 1 or not result or not 0.85 <= count / result[0] <= 1.17:
                    raise InvalidCourse("Verification lap length differs")
                self.db.execute("INSERT OR IGNORE INTO course_validation VALUES(?,?,?,?,?)",
                                (epoch, course, count, quality, now))
                self.db.execute("UPDATE courses SET verified=1 WHERE id=?", (course,))
                return course
            if len(lines) != count + 1:
                raise InvalidCourse("Recording is incomplete")
            bins = []
            for line in lines[1:]:
                if not re.fullmatch(rb"-?[0-9]{1,3},-?[0-9]{1,3},[0-9]{1,3},[0-9]{1,3}", line):
                    raise InvalidCourse("Malformed observation")
                turn, steer, mask, valid = map(int, line.split(b","))
                if not (-100 <= turn <= 100 and -100 <= steer <= 100 and
                        0 <= mask <= 255 and 0 <= valid <= 100):
                    raise InvalidCourse("Observation out of bounds")
                bins.append((turn, steer, mask, valid))
            profile = bytearray()
            for i, (turn, steer, _, valid) in enumerate(bins):
                neighbors = [bins[(i + j) % count] for j in (-1, 0, 1)]
                curvature = round(median(b[0] for b in neighbors))
                headings = [b[1] for b in neighbors if b[3] >= 65]
                estimate = round(median(headings)) if headings else 0
                if valid >= 80:
                    estimate = round(0.6 * estimate + 0.4 * steer)
                profile.extend((curvature & 255, estimate & 255))
            if sum(abs(turn) for turn, _, _, _ in bins) < 300:
                raise InvalidCourse("Too little turning evidence to locate on the course")
            self.db.execute(
                "INSERT OR IGNORE INTO courses(epoch,created,count,quality,observations,profile) VALUES(?,?,?,?,?,?)",
                (epoch, now, count, quality, body, bytes(profile)),
            )
            return self.db.execute("SELECT id FROM courses WHERE epoch=?", (epoch,)).fetchone()[0]
