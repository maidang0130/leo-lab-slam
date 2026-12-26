import tempfile
import unittest
from pathlib import Path

from examples.check_poses import SAMPLE, load, steps


class PoseTest(unittest.TestCase):
    def test_recorded_jump(self):
        poses = load(SAMPLE)
        self.assertEqual(len(poses), 46)
        jumps = [(d, a, b) for d, a, b in steps(poses) if d > 0.10]
        self.assertEqual(len(jumps), 1)
        distance, start, end = jumps[0]
        self.assertEqual((start, end), (14000000000, 14200000000))
        self.assertAlmostEqual(distance, 0.287009164, places=8)

    def test_bad_csv(self):
        header = "stamp_ns,x,y,z,qx,qy,qz,qw\n"
        first = "1,0,0,0,0,0,0,1\n"
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "poses.csv"
            for row in ("", first, "2,nan,0,0,0,0,0,1", "2,0,0,0,0,0,0,0"):
                with self.subTest(row=row), self.assertRaises(ValueError):
                    path.write_text(header + first + row, encoding="utf-8")
                    load(path)
