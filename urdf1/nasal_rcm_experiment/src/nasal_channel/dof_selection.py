"""通过向后消除选择完成任务所需的最小自由度子集。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np

from .constrained_ik import IKResult, solve_constrained_ik
from .dof_mapping import INDEPENDENT_DOF_NAMES


@dataclass
class SelectionStep:
    active_mask: np.ndarray
    removed_name: str | None
    result: IKResult


@dataclass
class SelectionResult:
    active_mask: np.ndarray
    q12: np.ndarray
    result: IKResult
    history: list[SelectionStep]


def _candidate_score(result: IKResult) -> float:
    """同一激活数量下优先误差小、约束余量大的方案。"""
    return (
        result.position_error_m / 0.001
        + result.orientation_error_rad / np.deg2rad(2.0)
        - 0.05 * result.minimum_margin_m / 0.001
    )


def backward_elimination(
    *,
    model,
    data,
    q12_reference,
    target_position_world,
    target_rotation_world,
    tip_site_id,
    detection_points_fn: Callable[[], np.ndarray],
    channel,
    workspace,
    minimum_active_dofs=1,
    max_iterations_per_solve=160,
    preferred_mask=None,
    switch_penalty=0.05,
) -> SelectionResult:
    """每轮锁定一个自由度并重新求解，保留最优可行候选。"""
    reference = np.asarray(q12_reference, dtype=float)
    if preferred_mask is None:
        preferred = np.ones(12, dtype=bool)
    else:
        preferred = np.asarray(preferred_mask, dtype=bool)
        if preferred.shape != (12,):
            raise ValueError("preferred_mask必须是12维")
    active = np.ones(12, dtype=bool)
    current = solve_constrained_ik(
        model=model,
        data=data,
        q12_initial=reference,
        target_position_world=target_position_world,
        target_rotation_world=target_rotation_world,
        tip_site_id=tip_site_id,
        detection_points_fn=detection_points_fn,
        channel=channel,
        workspace=workspace,
        max_iterations=max_iterations_per_solve,
        active_mask=active,
        locked_q12=reference,
    )
    if not current.success:
        raise RuntimeError("全部12自由度参与时任务无解")
    history = [SelectionStep(active.copy(), None, current)]

    while np.count_nonzero(active) > minimum_active_dofs:
        candidates = []
        for index in np.flatnonzero(active):
            trial_mask = active.copy()
            trial_mask[index] = False
            trial = solve_constrained_ik(
                model=model,
                data=data,
                q12_initial=current.q12,
                target_position_world=target_position_world,
                target_rotation_world=target_rotation_world,
                tip_site_id=tip_site_id,
                detection_points_fn=detection_points_fn,
                channel=channel,
                workspace=workspace,
                max_iterations=max_iterations_per_solve,
                active_mask=trial_mask,
                locked_q12=reference,
            )
            if trial.success:
                candidates.append((
                    _candidate_score(trial)
                    + switch_penalty
                    * np.count_nonzero(trial_mask != preferred),
                    index,
                    trial_mask,
                    trial,
                ))
        if not candidates:
            break
        _, removed_index, active, current = min(
            candidates, key=lambda item: item[0]
        )
        history.append(SelectionStep(
            active.copy(), INDEPENDENT_DOF_NAMES[removed_index], current
        ))
    return SelectionResult(active, current.q12, current, history)
