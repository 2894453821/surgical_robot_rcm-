import sys
from pathlib import Path
import unittest

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "src")]

from interactive_paper_rcm_qp import (
    PaperRCMQPController,
    interactive_detection_points,
    restore_original_control_site,
)
from nasal_channel import reduce_14_to_12
from visualize_mujoco import (
    INITIAL_Q,
    MODEL_PATH,
    fixed_geometry_from_initial_pose,
    object_id,
    set_initial_pose,
)


class PaperRCMQPTests(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)
        set_initial_pose(self.model, self.data)
        (
            _, self.channel, self.workspace,
            self.bottom_id, self.top_id, self.origin_ratio,
        ) = fixed_geometry_from_initial_pose(self.model, self.data)
        self.tip_id = object_id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
        )
        restore_original_control_site(
            self.model, self.data, self.tip_id
        )

        def points():
            return interactive_detection_points(
                self.model, self.data,
                self.bottom_id, self.top_id, self.origin_ratio,
                self.channel.frame.origin_world_m,
                self.channel.frame.rotation_world_from_channel[:, 2],
            )[:-1]

        self.q0 = reduce_14_to_12(INITIAL_Q)
        self.controller = PaperRCMQPController(
            self.model, self.data, self.q0, self.tip_id, points,
            self.channel, self.workspace, enforce_safety=True,
        )

    def test_initial_interpolation_parameter(self):
        self.assertAlmostEqual(self.controller.mu, 0.71, places=6)
        self.assertLess(
            np.linalg.norm(self.controller.programmable_rcm_error()),
            1e-6,
        )

    def test_axial_insertion_changes_mu_and_preserves_rcm(self):
        target = self.data.site_xpos[self.tip_id].copy()
        target += (
            self.channel.frame.rotation_world_from_channel[:, 2]
            * 0.003
        )
        rotation = self.data.site_xmat[
            self.tip_id
        ].reshape(3, 3).copy()
        q = self.q0.copy()
        for _ in range(60):
            q, *_ = self.controller.step(
                target, rotation, "ur_active", q
            )
        self.assertGreater(q[6] - self.q0[6], 0.0025)
        self.assertLess(self.controller.mu, 0.66)
        self.assertLess(
            np.linalg.norm(self.controller.programmable_rcm_error()),
            5e-5,
        )


if __name__ == "__main__":
    unittest.main()
