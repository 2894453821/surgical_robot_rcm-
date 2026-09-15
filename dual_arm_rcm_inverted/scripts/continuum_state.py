"""Shared command/hinge mapping for the two-section surgical endpoint."""

BENDING_GROUPS = (
    ("seg1_odd", (1, 3, 5)),
    ("seg1_even", (2, 4, 6)),
    ("seg2_odd", (7, 9, 11, 13, 15)),
    ("seg2_even", (8, 10, 12, 14, 16)),
)


def apply_endpoint_pose(model, data, targets, prefix="left_ee_"):
    targets = dict(targets)
    legacy = ("sg13_tendon", "sg24_tendon", "sg5", "sg6")
    # The saved straight reference is still usable for viewing. A bent pose
    # from the old six-hinge mechanism has no equivalent in the new geometry.
    old_keys = [prefix + name for name in legacy if prefix + name in targets]
    if any(abs(targets[key]) > 1e-12 for key in old_keys):
        raise ValueError("旧六关节弯曲参考姿态不能直接映射到双段16关节模型，请重新记录参考姿态。")
    for key in old_keys:
        targets.pop(key)
    for name in ("line", "xz"):
        value = float(targets.get(prefix + name, 0.0))
        data.ctrl[model.actuator(prefix + name).id] = value
        data.qpos[model.joint(prefix + name).qposadr] = value
    for name, indices in BENDING_GROUPS:
        value = float(targets.get(prefix + name, 0.0))
        data.ctrl[model.actuator(prefix + name).id] = value
        for index in indices:
            data.qpos[model.joint(f"{prefix}sg{index}").qposadr] = value


def endpoint_positions(model, data, prefix="left_ee_"):
    positions = {
        prefix + name: float(data.qpos[model.joint(prefix + name).qposadr[0]])
        for name in ("line", "xz")
    }
    positions.update({
        prefix + name: float(data.ten_length[model.tendon(prefix + "tendon_" + name).id])
        for name, _ in BENDING_GROUPS
    })
    return positions
