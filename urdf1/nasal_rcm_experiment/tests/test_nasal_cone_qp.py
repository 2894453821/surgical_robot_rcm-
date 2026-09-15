import sys
from dataclasses import replace
from pathlib import Path
import unittest

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "src")]

from interactive_nasal_cone_qp import (
    NasalConeQPController,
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


class NasalConeQPTests(unittest.TestCase):
    def test_reachable_target_and_boundary_allowance(self):
        model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        data = mujoco.MjData(model)
        set_initial_pose(model, data)
        _, channel, workspace, bottom, top, ratio = (
            fixed_geometry_from_initial_pose(model, data)
        )
        channel = replace(channel, safety_distance_m=0.0)
        workspace = replace(
            workspace, semi_axes_m=np.full(3, 0.020)
        )
        tip = object_id(
            model, mujoco.mjtObj.mjOBJ_SITE, "ee_site"
        )
        restore_original_control_site(model, data, tip)

        def points():
            return interactive_detection_points(
                model, data, bottom, top, ratio,
                channel.frame.origin_world_m,
                channel.frame.rotation_world_from_channel[:, 2],
            )[:-1]

        q = reduce_14_to_12(INITIAL_Q)
        controller = NasalConeQPController(
            model, data, q, tip, points, channel, workspace,
            enforce_safety=True,
        )
        target = data.site_xpos[tip].copy()
        target += (
            channel.frame.rotation_world_from_channel[:, 0]
            * 0.005
        )
        rotation = data.site_xmat[tip].reshape(3, 3).copy()
        margins = []
        for _ in range(80):
            q, error, _, margin, _, _ = controller.step(
                target, rotation, "ur_active", q
            )
            margins.append(margin)
        self.assertLess(error, 1e-4)
        self.assertGreaterEqual(
            min(margins),
            -controller.contact_allowance_m - 1e-8,
        )


if __name__ == "__main__":
    unittest.main()
