"""Check startup logging without a ROS master, display, or hardware."""

from pathlib import Path
import subprocess
import sys
import unittest


class ViewerStartupTest(unittest.TestCase):
    def test_logging_compatibility_is_applied_before_ros_init(self):
        scripts = Path(__file__).resolve().parents[1] / "scripts"
        # A subprocess timeout catches the original infinite stack walk without
        # leaving a spinning thread inside the test runner.
        code = """
import logging
from unittest.mock import patch
import rcm_state_viewer
class Finished(Exception): pass
def init_probe(*args):
    logger = logging.getLogger('viewer_startup_probe')
    logger.setLevel(logging.INFO)
    logger.addHandler(logging.StreamHandler())
    logger.info('startup logging returned')
    raise Finished()
with patch.object(rcm_state_viewer.ros, 'init_node', side_effect=init_probe):
    try:
        rcm_state_viewer.main()
    except Finished:
        pass
"""
        result = subprocess.run([sys.executable, "-c", code], cwd=scripts,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("startup logging returned", result.stderr)


if __name__ == "__main__":
    unittest.main()
