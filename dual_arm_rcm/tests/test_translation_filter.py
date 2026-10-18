"""Mapped translation filtering with synthetic input; no hardware I/O."""
import json
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from omega7_teleop import OmegaTargets
from input_devices.omega7_reader import Omega7Sample


class TranslationFilterTest(unittest.TestCase):
    def make(self, tau=.03):
        config = json.loads((ROOT / 'config/omega7_hardware_migration.json').read_text())
        config['master_translation_filter_tau_s'] = tau
        return OmegaTargets(config, np.zeros(3), np.eye(3))

    def send(self, target, stamp, x, gap=.02):
        sample = Omega7Sample(stamp, 0, np.array([x, 0., 0.]), np.eye(3),
                              gap, False, 1000., True)
        target.update(sample, target.position.copy(), np.eye(3))
        return target.requested_position[1]

    def engage(self, target):
        self.send(target, 0., 0., gap=.03)
        self.send(target, .01, 0.)

    def test_noise_attenuation_without_deadband(self):
        target = self.make()
        self.engage(target)
        values = [self.send(target, .01 + i * .01, (-1)**i * .0001)
                  for i in range(1, 201)]
        self.assertLess(np.std(values[100:]), .2 * .000025)
        # Tiny deliberate displacement still converges, with no dead zone.
        for i in range(201, 301):
            value = self.send(target, .01 + i * .01, .00001)
        self.assertAlmostEqual(value, .0000025, places=12)

    def test_source_time_and_duplicate_sample(self):
        a, b = self.make(), self.make()
        self.engage(a)
        self.engage(b)
        expected = .00025 * (1 - np.exp(-.02/.03))
        self.send(a, .02, .001)
        self.assertAlmostEqual(self.send(a, .03, .001), expected)
        self.assertAlmostEqual(self.send(b, .03, .001), expected)
        self.assertAlmostEqual(self.send(b, .03, .002), expected)

    def test_release_clears_filter_backlog(self):
        target = self.make()
        self.engage(target)
        self.send(target, .02, .001)
        self.send(target, .03, .01, gap=.03)
        anchor = target.position.copy()
        self.send(target, .04, .01)
        np.testing.assert_allclose(target.requested_position, anchor, atol=1e-12)

    def test_invalid_time_constants(self):
        for value in (-.01, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                self.make(value)
