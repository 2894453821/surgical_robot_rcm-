#!/usr/bin/env python3
"""Check mesh alignment, hinge motion and position control using MuJoCo."""

from pathlib import Path

import mujoco
import numpy as np

from build_mjmodel import BENDING_GROUPS


def validate_bending(model, prefix="", compensate=False):
    """Exercise each section independently and both together, in dynamics."""
    data = mujoco.MjData(model)
    cases = [np.eye(4)[i] * sign * 0.18 for i in range(4) for sign in (-1, 1)]
    cases.append(np.array([0.15, -0.12, -0.10, 0.13]))
    worst_tracking = worst_coupling = 0.0
    for case_index, targets in enumerate(cases):
        mujoco.mj_resetData(model, data)
        if case_index == len(cases) - 1:
            # A mismatched follower must recover through the equality solver.
            data.qpos[model.joint(prefix + "sg5").qposadr] = 0.04
        for (name, _), target in zip(BENDING_GROUPS, targets):
            data.ctrl[model.actuator(prefix + name).id] = target
        data.ctrl[model.actuator(prefix + "xz").id] = 0.3
        mujoco.mj_forward(model, data)
        for _ in range(round(3 / model.opt.timestep)):
            if compensate:
                data.qfrc_applied[:] = data.qfrc_bias
            mujoco.mj_step(model, data)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        assert not any(warning.number for warning in data.warning)
        if prefix:
            other = "right_ee_" if prefix == "left_ee_" else "left_ee_"
            for index in range(1, 17):
                assert abs(data.qpos[model.joint(f"{other}sg{index}").qposadr[0]]) < 1e-10
        for (name, indices), target in zip(BENDING_GROUPS, targets):
            angles = np.array([data.qpos[model.joint(f"{prefix}sg{i}").qposadr[0]] for i in indices])
            worst_tracking = max(worst_tracking, float(np.max(np.abs(angles - target))))
            worst_coupling = max(worst_coupling, float(np.ptp(angles)))
            tendon = model.tendon(f"{prefix}tendon_{name}").id
            np.testing.assert_allclose(data.ten_length[tendon], angles.mean(), atol=1e-7)
    assert worst_tracking < 1e-4, worst_tracking
    assert worst_coupling < 1e-5, worst_coupling
    return worst_tracking, worst_coupling


def main():
    path = Path(__file__).resolve().parent / "urdf" / "mjmodel.xml"
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert (model.nq, model.nv, model.nu, model.ntendon, model.neq) == (17, 17, 5, 4, 12)
    anchors, axes = data.xanchor.copy(), data.xaxis.copy()
    assert np.max(np.abs(anchors[:, :2])) < 1e-12
    assert np.all(np.diff(anchors[:, 2]) > 0)
    np.testing.assert_allclose(axes[0], [0, 0, 1], atol=1e-12)
    assert np.max(np.abs(axes[1:] @ axes[0])) < 1e-12
    assert all(abs(a @ b) < 1e-12 for a, b in zip(axes[1:-1], axes[2:]))

    # Check compiled geometry, not just body frames: every ring must actually
    # surround the shaft axis, with its incoming socket at its joint's height.
    for index in range(1, 17):
        geom = model.geom(f"sg{index}_Link_visual").id
        mesh = model.geom_dataid[geom]
        start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        vertices = (model.mesh_vert[start:start + count]
                    @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom])
        assert np.max(np.abs(vertices[:, :2])) < 0.00201
        assert abs(vertices[:, 2].min() - anchors[index, 2]) < 2e-8
        length = 0.0041 if index == 6 else (0.0035 if index == 16 else 0.0021)
        assert abs(vertices[:, 2].max() - anchors[index, 2] - length) < 2e-8

    tip = data.site("ee_site").xpos.copy()
    data.qpos[0] = 0.6
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.xanchor, anchors, atol=1e-12)
    np.testing.assert_allclose(data.site("ee_site").xpos, tip, atol=1e-12)
    for joint in range(1, 17):
        mujoco.mj_resetData(model, data)
        data.qpos[joint] = 0.3
        mujoco.mj_forward(model, data)
        np.testing.assert_allclose(data.xanchor[:joint + 1], anchors[:joint + 1], atol=1e-12)
        assert np.linalg.norm(data.site("ee_site").xpos - tip) > 1e-4

    error, coupling = validate_bending(model)
    print(f"PASS: mesh alignment, shaft roll, 16 hinges, two independent sections; "
          f"tracking error {error:.3g} rad, coupling error {coupling:.3g} rad")


if __name__ == "__main__":
    main()
