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

    def test_existing_single_lap_protocol(self):
        old = lap(1, 8, 0).replace(b",98,2\n", b",98\n", 1)
        course = self.store.accept(old)
        self.assertEqual(self.store.accept(f"2,16,{course},98,98\n".encode()), course)
        self.assertTrue(self.store.list()[0]["verified"])


if __name__ == "__main__":
    unittest.main()
