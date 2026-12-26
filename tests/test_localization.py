"""Exercise the same source selector as the ROS 1 adapter, with synthetic transforms."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from leo_localization_gate import LocalizationGate


class GateTest(unittest.TestCase):
    def setUp(self):
        self.gate = LocalizationGate()
        self.odom = np.eye(4)
        self.now = 1_000_000_000
        self.gate.observe_health("a", True, "POSE_OK")
        for _ in range(6):
            self.tick()
        self.assertEqual(self.gate.mode, "AMCL")
        for _ in range(3):
            self.visual()
            self.tick()
        self.assertEqual(self.gate.mode, "SQA")

    def tick(self, speed=0.0, amcl=True):
        self.now += 100_000_000
        self.gate.observe_wheel(self.now, speed, 0)
        if amcl:
            self.gate.observe_amcl(self.now, self.odom, self.odom)
        return self.gate.decide(self.now, self.now, self.odom)

    def visual(self, x=0.0, age=0):
        packet = dict(stream="a", stamp_ns=self.now-age, xyzw=[0, 0, 0, 1], xyz=[x, 0, 0])
        return self.gate.observe_visual(packet, self.odom, self.now)

    def test_motion_with_valid_vision(self):
        self.assertEqual(self.tick(0.1).source, "SQA")

    def test_jump_during_motion_and_recovery(self):
        self.assertEqual(self.visual(0.5), "sqa_jump")
        self.assertEqual(self.tick(0.1).source, "HOLD")
        for _ in range(5):
            self.assertEqual(self.tick().source, "HOLD")
        self.assertEqual(self.tick().source, "AMCL")
        for expected in ("AMCL", "AMCL", "SQA"):
            self.visual()
            self.assertEqual(self.tick().source, expected)

    def test_lost_tracking(self):
        self.gate.observe_health("a", False, "LOST")
        self.assertEqual(self.tick(0.1).reason, "LOST")

    def test_stream_restart(self):
        self.gate.observe_health("b", True, "POSE_OK")
        self.assertEqual(self.tick().source, "HOLD")
        self.assertTrue(self.gate.reset_required)
        self.assertEqual(self.tick().source, "AMCL")

    def test_odom_missing(self):
        self.assertEqual(self.gate.decide(self.now, None, None).source, "HOLD")

    def test_both_sources_expire(self):
        for _ in range(18):
            decision = self.tick(0.1, amcl=False)
        self.assertEqual(decision.source, "HOLD")
        for _ in range(6):
            decision = self.tick(amcl=False)
        self.assertEqual(decision.reason, "amcl_missing_or_stale")

    def test_amcl_disagrees_after_visual_loss(self):
        self.gate.observe_health("a", False, "LOST")
        self.tick()
        offset = np.eye(4)
        offset[0, 3] = 1
        self.gate.observe_amcl(self.now + 1, offset, self.odom)
        self.assertEqual(self.tick(amcl=False).reason, "source_disagreement")

    def test_delayed_pose(self):
        self.now += 1_000_000_000
        self.assertEqual(self.visual(age=800_000_000), "stale_sqa_stamp")
        self.assertEqual(self.tick(0.1).source, "HOLD")

    def test_stream_stops_while_moving(self):
        for _ in range(8):
            decision = self.tick(0.1)
        self.assertEqual(decision.source, "HOLD")
        self.assertIsNone(decision.fix)
