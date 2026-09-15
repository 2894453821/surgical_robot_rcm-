"""年龄等效圆台通道。"""

from .channel import (
    ChannelFrame,
    ConicalChannel,
    EllipsoidWorkspace,
    StrictRCM,
    load_experiment_geometry,
    load_channels,
)
from .dof_mapping import (
    INDEPENDENT_DOF_NAMES,
    MUJOCO_JOINT_NAMES,
    expand_12_to_14,
    expansion_matrix,
    reduce_14_to_12,
)
from .constrained_ik import (
    IKResult,
    independent_bounds,
    scene_margins,
    set_independent_q,
    solve_constrained_ik,
)
from .dof_selection import (
    SelectionResult,
    SelectionStep,
    backward_elimination,
)

__all__ = [
    "ChannelFrame",
    "ConicalChannel",
    "EllipsoidWorkspace",
    "StrictRCM",
    "load_experiment_geometry",
    "load_channels",
    "INDEPENDENT_DOF_NAMES",
    "MUJOCO_JOINT_NAMES",
    "expand_12_to_14",
    "expansion_matrix",
    "reduce_14_to_12",
    "IKResult",
    "independent_bounds",
    "scene_margins",
    "set_independent_q",
    "solve_constrained_ik",
    "SelectionResult",
    "SelectionStep",
    "backward_elimination",
]
