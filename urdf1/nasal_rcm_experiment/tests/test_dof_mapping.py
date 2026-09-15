import sys
from pathlib import Path
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import expand_12_to_14, expansion_matrix, reduce_14_to_12


class DofMappingTests(unittest.TestCase):
    def test_round_trip(self):
        q12 = np.linspace(-0.3, 0.3, 12)
        q14 = expand_12_to_14(q12)
        np.testing.assert_allclose(reduce_14_to_12(q14), q12)

    def test_coupled_coordinates(self):
        q14 = expand_12_to_14(np.arange(12, dtype=float))
        self.assertEqual(q14[10], q14[8])
        self.assertEqual(q14[11], q14[9])

    def test_matrix_matches_function(self):
        q12 = np.linspace(-1.0, 1.0, 12)
        np.testing.assert_allclose(expansion_matrix() @ q12,
                                   expand_12_to_14(q12))

    def test_rejects_uncoupled_vector(self):
        q14 = expand_12_to_14(np.zeros(12))
        q14[10] = 0.1
        with self.assertRaises(ValueError):
            reduce_14_to_12(q14)


if __name__ == "__main__":
    unittest.main()
