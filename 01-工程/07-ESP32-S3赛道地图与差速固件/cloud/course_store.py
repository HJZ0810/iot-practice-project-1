"""Store course drafts, match measured laps, and serve firmware profiles."""

import json
import re
import time
from statistics import median

from course_geometry import BIN_MM, align, closed_path, draw_draft, fuse, describe_path, aligned_bins

MIN_BINS = 30
MAX_BINS = 240


class InvalidCourse(ValueError):
    pass


def parse_bin(line, timed=False):
    if timed:
        payload, _, duration = line.rpartition(b",")
        if not re.fullmatch(rb"[0-9]{1,5}", duration) or not 1 <= int(duration) <= 65535:
            raise InvalidCourse("Invalid interval")
        return (*parse_bin(payload), int(duration))
    if not re.fullmatch(rb"-?[0-9]{1,3},-?[0-9]{1,3},[0-9]{1,3},[0-9]{1,3}", line):
        raise InvalidCourse("Malformed observation")
    turn, steer, mask, valid = map(int, line.split(b","))
    if not (-100 <= turn <= 100 and -100 <= steer <= 100 and 0 <= mask <= 255 and 0 <= valid <= 100):
        raise InvalidCourse("Observation out of bounds")
    return turn, steer, mask, valid


def profile_values(profile):
    return [(turn if turn < 128 else turn - 256, steer if steer < 128 else steer - 256)
            for turn, steer in zip(profile[::2], profile[1::2])]


def pack_profile(profile):
    return bytes(value & 255 for bin_values in profile for value in bin_values)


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
            db.execute("""CREATE TABLE IF NOT EXISTS course_details (
                course_id INTEGER PRIMARY KEY, name TEXT NOT NULL,
                dimensions TEXT, path TEXT NOT NULL DEFAULT '[]'
            )""")
            db.execute("""CREATE TABLE IF NOT EXISTS course_laps (
                epoch INTEGER PRIMARY KEY, course_id INTEGER NOT NULL, mode INTEGER NOT NULL,
                quality INTEGER NOT NULL, bins TEXT NOT NULL
            )""")

            if "sequence" not in {row[1] for row in db.execute("PRAGMA table_info(course_laps)")}:
                db.execute("ALTER TABLE course_laps ADD COLUMN sequence INTEGER")
            db.execute("""CREATE TABLE IF NOT EXISTS course_marks (
                course_id INTEGER PRIMARY KEY, revision INTEGER NOT NULL, plan TEXT NOT NULL
            )""")

    def marks(self, course_id):
        row = self.db.execute("SELECT revision,plan FROM course_marks WHERE course_id=?", (course_id,)).fetchone()
        if row:
            return dict(revision=row[0], **json.loads(row[1]))
        return dict(revision=0, start=None, patches=[])

    def save_marks(self, course_id, values):
        with self.db:
            row = self.db.execute("SELECT count FROM courses WHERE id=? AND verified=1", (course_id,)).fetchone()
            if not row or not isinstance(values, dict):
                raise InvalidCourse("请选择已验证的赛道")
            revision = self.marks(course_id)["revision"]
            if values.get("revision") != revision:
                raise InvalidCourse("标记已变更，请重新载入赛道")
            length = row[0] * BIN_MM
            start = values.get("start")
            patches = values.get("patches")
            if start is not None and (type(start) is not int or not 0 <= start < length):
                raise InvalidCourse("起点超出赛道")
            if not isinstance(patches, list) or len(patches) > 3:
                raise InvalidCourse("最多三个补丁")
            seen = set()
            clean = []
            for patch in patches:
                if not isinstance(patch, dict):
                    raise InvalidCourse("无效补丁")
                mm, kind = patch.get("mm"), patch.get("kind")
                if type(mm) is not int or not 0 <= mm < length or kind not in ("?", "A", "B", "C"):
                    raise InvalidCourse("请检查补丁类型和位置")
                if kind != "?" and kind in seen:
                    raise InvalidCourse("每种补丁只能标一次")
                seen.add(kind)
                clean.append(dict(mm=mm, kind=kind))
            plan = json.dumps(dict(start=start, patches=clean))
            self.db.execute("INSERT OR REPLACE INTO course_marks VALUES(?,?,?)", (course_id, revision+1, plan))
            return self.marks(course_id)

    def list(self):
        rows = self.db.execute("""
            SELECT c.id,c.created,c.count,c.quality,c.verified,d.name,d.dimensions,
              (SELECT COUNT(*) FROM course_laps WHERE course_id=c.id AND mode=8),
              (SELECT COUNT(*) FROM course_laps WHERE course_id=c.id AND mode=16)
            FROM courses c LEFT JOIN course_details d ON d.course_id=c.id
            ORDER BY c.id DESC LIMIT 50
        """)
        result = []
        for i, date, count, quality, verified, name, dimensions, learned, validated in rows:
            dims = json.loads(dimensions) if dimensions else None
            draft_length = draw_draft(*dims)[1] if dims and not count else 0
            next_step = "verify" if dims or learned >= 2 or (count and not name) else "learn"
            result.append(dict(id=i, created=date, length_mm=count * BIN_MM or draft_length, quality=quality,
                               verified=bool(verified), name=name or f"赛道 {i}",
                               learned=learned, validated=validated, dimensions=dims,
                               next_step="ready" if verified else next_step))
        return result

    def create(self, values):
        if not isinstance(values, dict):
            raise InvalidCourse("表单无效")
        name = values.get("name")
        dims = values.get("dimensions")
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 40 or any(ord(c) < 32 for c in name):
            raise InvalidCourse("请输入 1–40 字的赛道名称")
        if dims is not None and (not isinstance(dims, list) or len(dims) != 3 or
                any(type(d) is not int or not 10 <= d <= 800 for d in dims) or not draw_draft(*dims)[0]):
            raise InvalidCourse("请填写有效的长、短直道和弯道半径，周长须在 3–24 米内")
        with self.db:
            # Server-created drafts have negative epochs, outside the car's unsigned range.
            cursor = self.db.execute("""
                INSERT INTO courses(epoch,created,count,quality,observations,profile)
                SELECT min(coalesce(min(epoch),0),0)-1,?,0,0,?,? FROM courses
            """, (int(time.time()), b"", b""))
            course_id = cursor.lastrowid
            details = (course_id, name.strip(), json.dumps(dims) if dims else None)
            self.db.execute("INSERT INTO course_details(course_id,name,dimensions) VALUES(?,?,?)", details)
        return course_id

    def geometry(self, course_id):
        row = self.db.execute("""
            SELECT c.profile,c.count,c.verified,d.dimensions,d.path FROM courses c
            LEFT JOIN course_details d ON c.id=d.course_id WHERE c.id=?
        """, (course_id,)).fetchone()
        if row is None:
            return None
        profile, count, verified, dimensions, path = row
        if count:
            points = (json.loads(path) if path else []) or closed_path(profile_values(profile))
            length = count * BIN_MM
            laps = [json.loads(row[0]) for row in self.db.execute(
                "SELECT bins FROM course_laps WHERE course_id=? ORDER BY sequence,epoch", (course_id,))]
            source = "verified" if verified else "observed"
        else:
            points, length = draw_draft(*json.loads(dimensions)) if dimensions else ([], 0)
            laps, source = [], "draft"
        result = dict(id=course_id, points=points, length_mm=length, source=source, marks=self.marks(course_id))
        result.update(describe_path(points, length, laps, profile_values(profile) if count else None,
                                    json.loads(dimensions) if dimensions else None))
        return result

    def packet(self, course_id, revision=None):
        if course_id == 0:
            return b"0"
        row = self.db.execute("SELECT profile,verified FROM courses WHERE id=?", (course_id,)).fetchone()
        if row is None:
            return None
        profile, verified = row
        packet = f"{course_id},{verified},{profile.hex()}"
        if revision is not None:
            marks = self.marks(course_id)
            if not verified or marks["revision"] != revision:
                raise InvalidCourse("赛道标记已更新，请重新载入")
            start = marks["start"]
            laps = [json.loads(row[0]) for row in self.db.execute(
                "SELECT bins FROM course_laps WHERE course_id=? ORDER BY sequence,epoch", (course_id,))]
            speeds = []
            for samples in aligned_bins(laps):
                elapsed = [x[4] for x in samples if len(x) > 4 and x[3] >= 65]
                speeds.append(min(255, round(100 * BIN_MM / median(elapsed))) if elapsed else 0)
            packet += f":{start if start is not None else -1}"
            if any(speeds):
                packet += ":v" + bytes(speeds).hex()
            for patch in marks["patches"]:
                packet += f":{patch['kind']}{patch['mm']}"
        return packet.encode()

    def accept(self, body):
        lines = body.splitlines()
        if not lines or not re.fullmatch(rb"[0-9]{1,10},(?:8|16),[0-9]{1,10},[0-9]{2,3},[0-9]{2,3}(?:,[23])?",
                                          lines[0]):
            raise InvalidCourse("Invalid run header")
        epoch, mode, course_id, count, quality, *version = map(int, lines[0].split(b","))
        if not (0 <= epoch <= 0xFFFFFFFF and course_id <= 0xFFFFFFFF and
                MIN_BINS <= count <= MAX_BINS and 83 <= quality <= 100):
            raise InvalidCourse("Run lacks reliable distance or optical coverage")
        if not version and mode == 16:
            return self.accept_legacy_verification(epoch, course_id, count, quality, len(lines))
        if len(lines) != count + 1:
            raise InvalidCourse("Recording is incomplete")
        bins = [parse_bin(line, version == [3]) for line in lines[1:]]
        if sum(abs(sample[0]) for sample in bins) < 300:
            raise InvalidCourse("Too little turning evidence")
        if version:
            return self.accept_lap(epoch, mode, course_id, quality, bins)
        with self.db:
            profile = pack_profile(fuse([bins]))
            self.db.execute(
                "INSERT OR IGNORE INTO courses(epoch,created,count,quality,observations,profile) VALUES(?,?,?,?,?,?)",
                (epoch, int(time.time()), count, quality, body, profile),
            )
            return self.db.execute("SELECT id FROM courses WHERE epoch=?", (epoch,)).fetchone()[0]

    def accept_legacy_verification(self, epoch, course_id, count, quality, line_count):
        with self.db:
            row = self.db.execute("""
                SELECT count FROM courses WHERE id=? AND id NOT IN (SELECT course_id FROM course_details)
            """, (course_id,)).fetchone()
            if line_count != 1 or not row or not row[0] or not 0.85 <= count / row[0] <= 1.17:
                raise InvalidCourse("Verification lap length differs")
            self.db.execute("INSERT OR IGNORE INTO course_validation VALUES(?,?,?,?,?)",
                            (epoch, course_id, count, quality, int(time.time())))
            self.db.execute("UPDATE courses SET verified=1 WHERE id=?", (course_id,))
        return course_id

    def accept_lap(self, epoch, mode, course_id, quality, bins):
        with self.db:
            retry = self.db.execute("SELECT course_id,mode FROM course_laps WHERE epoch=?", (epoch,)).fetchone()
            if retry:
                if retry != (course_id, mode):
                    raise InvalidCourse("Recording belongs to another course or stage")
                return course_id
            course = self.db.execute("""
                SELECT c.verified,c.count,d.dimensions FROM courses c
                LEFT JOIN course_details d ON c.id=d.course_id WHERE c.id=?
            """, (course_id,)).fetchone()
            if not course or course[0]:
                raise InvalidCourse("Unknown course or course is already verified")
            _, old_count, dimensions = course
            previous = self.db.execute(
                "SELECT mode,bins FROM course_laps WHERE course_id=? ORDER BY sequence,epoch", (course_id,)
            ).fetchall()
            learned = sum(row[0] == 8 for row in previous)
            legacy = bool(old_count and not previous)
            if (mode == 8 and (learned >= 2 or dimensions or legacy)) or (
                    mode == 16 and learned < 2 and not dimensions and not legacy):
                raise InvalidCourse("Wrong learning stage")
            laps = [json.loads(row[1]) for row in previous]
            if laps:
                reference = laps[0]
                same_direction = sum(b[0] for b in reference) * sum(b[0] for b in bins) > 0
                if not same_direction or not 0.88 <= len(bins) / len(reference) <= 1.14 or align(reference, bins)[0] > 26:
                    raise InvalidCourse("Lap length or turn sequence does not match")
            elif legacy and not 0.85 <= len(bins) / old_count <= 1.17:
                raise InvalidCourse("Verification lap length differs")
            laps.append(bins)
            profile = fuse(laps)
            points = closed_path(profile)
            if not points:
                raise InvalidCourse("Loop geometry could not be reconstructed")
            verified = mode == 16 and (bool(dimensions) or legacy or any(row[0] == 16 for row in previous))
            self.db.execute("INSERT INTO course_laps VALUES(?,?,?,?,?,?)",
                            (epoch, course_id, mode, quality, json.dumps(bins), len(laps)))
            self.db.execute("UPDATE courses SET count=?,quality=?,profile=?,verified=? WHERE id=?",
                            (len(profile), quality, pack_profile(profile), int(verified), course_id))
            self.db.execute("UPDATE course_details SET path=? WHERE course_id=?", (json.dumps(points), course_id))
        return course_id
