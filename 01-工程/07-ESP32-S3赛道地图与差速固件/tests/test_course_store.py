import sqlite3
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cloud"))
from course_store import CourseStore, InvalidCourse


def lap(epoch, stage, course, direction=1):
    turns = ([0] * 18 + [38] * 10 + [0] * 11 + [38] * 10) * 2
    rows = [f"{epoch},{stage},{course},{len(turns)},98,2"]
    rows.extend(f"{direction * turn},{direction * (turn // 2)},24,98" for turn in turns)
    return ("\n".join(rows) + "\n").encode()


class CourseTests(unittest.TestCase):
    def setUp(self):
        self.db = sqlite3.connect(":memory:")
        self.addCleanup(self.db.close)
        self.store = CourseStore(self.db)

    def test_learning_and_validation(self):
        course = self.store.create({"name": "训练赛道", "dimensions": None})
        self.assertEqual(self.store.packet(course), f"{course},0,".encode())
        with self.assertRaises(InvalidCourse):
            self.store.accept(lap(6, 16, course))
        first = lap(1, 8, course)
        self.assertEqual(self.store.accept(first), course)
        self.assertEqual(self.store.accept(first), course)
        self.assertEqual(self.store.list()[0]["learned"], 1)
        self.assertEqual(self.store.geometry(course)["source"], "observed")
        with self.assertRaises(InvalidCourse):
            self.store.accept(lap(2, 8, course, direction=-1))
        self.store.accept(lap(3, 8, course))
        self.assertEqual(self.store.list()[0]["next_step"], "verify")
        self.store.accept(lap(4, 16, course))
        self.assertFalse(self.store.list()[0]["verified"])
        self.store.accept(lap(5, 16, course))
        self.assertTrue(self.store.list()[0]["verified"])
        geometry = self.store.geometry(course)
        self.assertEqual(geometry["source"], "verified")
        self.assertEqual(geometry["points"][0], geometry["points"][-1])
        self.assertTrue(self.store.packet(course).startswith(f"{course},1,".encode()))

    def test_measured_lap_replaces_input_geometry(self):
        course = self.store.create({"name": "比赛赛道", "dimensions": [200, 100, 55]})
        before = self.store.geometry(course)
        self.assertEqual(before["source"], "draft")
        self.assertGreater(len(before["points"]), 30)
        self.assertEqual(self.store.list()[0]["next_step"], "verify")
        self.store.accept(lap(1, 16, course))
        after = self.store.geometry(course)
        self.assertEqual(after["source"], "verified")
        self.assertNotEqual(before["points"], after["points"])

    def test_marked_course_timing_and_dimensions(self):
        course = self.store.create({"name": "时序", "dimensions": [200, 100, 55]})
        draft = self.store.geometry(course)
        self.assertEqual(draft["sections"][0]["length_mm"], 2000)
        with self.assertRaises(InvalidCourse):
            self.store.save_marks(course, {"revision": 0, "start": 0, "patches": []})
        header, *rows = lap(100, 16, course).splitlines()
        rows[0] = b"0,0,60,98"
        timed = [header[:-1]+b"3"] + [row+b",250" for row in rows]
        self.store.accept(b"\n".join(timed))
        measured = self.store.geometry(course)
        self.assertEqual(measured["widths"][:2], [4, 2])
        self.assertEqual([s["length_mm"] for s in measured["sections"] if not s["radius_mm"]],
                         [1800, 1100, 1800, 1100])
        plan = {"revision": 0, "start": 950, "patches": [
            {"kind": "A", "mm": 0}, {"kind": "?", "mm": 500}, {"kind": "B", "mm": 5200}]}
        saved = self.store.save_marks(course, plan)
        self.assertEqual(self.store.geometry(course)["marks"], saved)
        self.assertTrue(self.store.packet(course, 1).endswith(b":950:v"+b"28"*98+b":A0:?500:B5200"))
        with self.assertRaises(InvalidCourse):
            self.store.save_marks(course, plan)
        with self.assertRaises(InvalidCourse):
            self.store.packet(course, 0)
        with self.assertRaises(InvalidCourse):
            self.store.save_marks(course, dict(plan, revision=1, start=9800))
        self.store.save_marks(course, {"revision": 1, "start": None, "patches": []})
        self.assertIn(b":-1:v", self.store.packet(course, 2))

    def test_asymmetric_bends_and_wrapped_straight(self):
        course = self.store.create({"name": "不同弯道", "dimensions": [200, 100, 55]})
        turns = ([0]*9 + [48]*8 + [0]*12 + [32]*12 + [0]*9)*2
        rows = [f"1,16,{course},{len(turns)},98,2"]
        rows.extend(f"{turn},{turn//2},24,98" for turn in turns)
        self.store.accept(("\n".join(rows)+"\n").encode())
        geometry = self.store.geometry(course)
        bends = [s for s in geometry["sections"] if s["radius_mm"]]
        self.assertEqual([s["length_mm"] for s in bends], [800,1200,800,1200])
        self.assertGreater(bends[1]["radius_mm"], bends[0]["radius_mm"])
        self.assertTrue(any(s["start_mm"] + s["length_mm"] > geometry["length_mm"]
                            for s in geometry["sections"]))

    def test_existing_single_lap_protocol(self):
        old = lap(1, 8, 0).replace(b",98,2\n", b",98\n", 1)
        course = self.store.accept(old)
        self.assertEqual(self.store.accept(f"2,16,{course},98,98\n".encode()), course)
        self.assertTrue(self.store.list()[0]["verified"])


if __name__ == "__main__":
    unittest.main()
