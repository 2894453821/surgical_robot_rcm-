#!/usr/bin/env python3

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from pose_gate import PoseGate, wrapped_joint_error


class PoseGateTest(unittest.TestCase):
    def test_wraps_equivalent_joint_angles(self):
        error = wrapped_joint_error([-1.693185307], [4.59])
        self.assertLess(abs(error[0]), 1e-8)

    def test_requires_continuous_stability(self):
        gate = PoseGate([0.0, 0.0], [0.1, 0.1], 1.0)
        self.assertFalse(gate.update([0.05, 0.0], 4.0).ready)
        self.assertFalse(gate.update([0.2, 0.0], 4.8).ready)
        self.assertFalse(gate.update([0.05, 0.0], 5.0).ready)
        self.assertTrue(gate.update([0.05, 0.0], 6.0).ready)

    def test_extra_condition_resets_gate(self):
        gate = PoseGate([0.0], 0.1, 0.5)
        gate.update([0.0], 1.0)
        self.assertFalse(gate.update([0.0], 2.0, extra_condition=False).ready)
        self.assertFalse(gate.update([0.0], 2.1).ready)


if __name__ == "__main__":
    unittest.main()

