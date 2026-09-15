"""圆台通道的几何、坐标变换和安全余量计算。"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Dict

import numpy as np


@dataclass(frozen=True)
class ChannelFrame:
    """通道局部坐标系在 MuJoCo 世界坐标系中的位姿。"""

    origin_world_m: np.ndarray
    rotation_world_from_channel: np.ndarray

    def __post_init__(self) -> None:
        origin = np.asarray(self.origin_world_m, dtype=float)
        rotation = np.asarray(self.rotation_world_from_channel, dtype=float)
        if origin.shape != (3,):
            raise ValueError("origin_world_m 必须是长度为3的向量")
        if rotation.shape != (3, 3):
            raise ValueError("rotation_world_from_channel 必须是3x3矩阵")
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8):
            raise ValueError("通道旋转矩阵必须正交")
        if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-8):
            raise ValueError("通道旋转矩阵行列式必须为1")
        object.__setattr__(self, "origin_world_m", origin)
        object.__setattr__(self, "rotation_world_from_channel", rotation)

    def world_to_channel(self, points_world_m: np.ndarray) -> np.ndarray:
        points = np.asarray(points_world_m, dtype=float)
        if points.shape[-1] != 3:
            raise ValueError("点坐标最后一维必须为3")
        return (points - self.origin_world_m) @ self.rotation_world_from_channel

    def channel_to_world(self, points_channel_m: np.ndarray) -> np.ndarray:
        points = np.asarray(points_channel_m, dtype=float)
        if points.shape[-1] != 3:
            raise ValueError("点坐标最后一维必须为3")
        return points @ self.rotation_world_from_channel.T + self.origin_world_m


@dataclass(frozen=True)
class ConicalChannel:
    """沿局部 +z 方向线性变径的圆台通道。"""

    name: str
    description: str
    entrance_radius_m: float
    deep_radius_m: float
    length_m: float
    tool_radius_m: float
    safety_distance_m: float
    frame: ChannelFrame

    def __post_init__(self) -> None:
        positive = {
            "entrance_radius_m": self.entrance_radius_m,
            "deep_radius_m": self.deep_radius_m,
            "length_m": self.length_m,
            "tool_radius_m": self.tool_radius_m,
        }
        for field_name, value in positive.items():
            if value <= 0:
                raise ValueError(f"{field_name} 必须大于0")
        if self.safety_distance_m < 0:
            raise ValueError("safety_distance_m 不能小于0")
        if self.required_radius_m >= min(
            self.entrance_radius_m, self.deep_radius_m
        ):
            raise ValueError(f"{self.name} 最窄处无法容纳器械及安全距离")

    @property
    def required_radius_m(self) -> float:
        return self.tool_radius_m + self.safety_distance_m

    @property
    def constraint_strength(self) -> float:
        return self.required_radius_m / min(
            self.entrance_radius_m, self.deep_radius_m
        )

    def radius_at(self, z_m: np.ndarray | float) -> np.ndarray:
        """返回轴向位置的圆台半径；只接受通道长度范围内的位置。"""
        z = np.asarray(z_m, dtype=float)
        if np.any((z < 0.0) | (z > self.length_m)):
            raise ValueError(f"z必须位于[0, {self.length_m}]米")
        return self.entrance_radius_m + (z / self.length_m) * (
            self.deep_radius_m - self.entrance_radius_m
        )

    def evaluate_world_points(self, points_world_m: np.ndarray) -> dict:
        """计算一个或多个世界坐标检测点的径向余量和通道内判定。"""
        local = self.frame.world_to_channel(points_world_m)
        scalar_input = local.ndim == 1
        local_2d = np.atleast_2d(local)
        z = local_2d[:, 2]
        axial_inside = (z >= -1e-12) & (z <= self.length_m + 1e-12)

        # 对范围外点采用端面半径计算径向信息，但 inside 始终为 False。
        z_clipped = np.clip(z, 0.0, self.length_m)
        radius = self.entrance_radius_m + (z_clipped / self.length_m) * (
            self.deep_radius_m - self.entrance_radius_m
        )
        radial_distance = np.linalg.norm(local_2d[:, :2], axis=1)
        clearance = radius - radial_distance - self.required_radius_m
        inside = axial_inside & (clearance >= -1e-12)

        result = {
            "local_points_m": local_2d,
            "channel_radius_m": radius,
            "radial_distance_m": radial_distance,
            "clearance_m": clearance,
            "axial_inside": axial_inside,
            "inside": inside,
            "minimum_clearance_m": float(np.min(clearance)),
            "all_inside": bool(np.all(inside)),
        }
        if scalar_input:
            for key in (
                "local_points_m",
                "channel_radius_m",
                "radial_distance_m",
                "clearance_m",
                "axial_inside",
                "inside",
            ):
                result[key] = result[key][0]
        return result

    def centerline_points_world(self, count: int) -> np.ndarray:
        if count < 2:
            raise ValueError("count必须至少为2")
        z = np.linspace(0.0, self.length_m, count)
        local = np.column_stack((np.zeros(count), np.zeros(count), z))
        return self.frame.channel_to_world(local)


@dataclass(frozen=True)
class StrictRCM:
    """器械轴线必须通过的严格远心运动中心。"""

    name: str
    description: str
    pivot_local_m: np.ndarray
    frame: ChannelFrame

    def __post_init__(self) -> None:
        pivot = np.asarray(self.pivot_local_m, dtype=float)
        if pivot.shape != (3,):
            raise ValueError("pivot_local_m 必须是长度为3的向量")
        object.__setattr__(self, "pivot_local_m", pivot)

    @property
    def pivot_world_m(self) -> np.ndarray:
        return self.frame.channel_to_world(self.pivot_local_m)

    def axis_error_m(
        self, shaft_point_world_m: np.ndarray, shaft_direction_world: np.ndarray
    ) -> float:
        """返回RCM点到器械轴线的最短距离。"""
        point = np.asarray(shaft_point_world_m, dtype=float)
        direction = np.asarray(shaft_direction_world, dtype=float)
        norm = np.linalg.norm(direction)
        if point.shape != (3,) or direction.shape != (3,) or norm <= 0.0:
            raise ValueError("轴线点和非零方向必须是长度为3的向量")
        unit = direction / norm
        return float(np.linalg.norm(np.cross(self.pivot_world_m - point, unit)))


@dataclass(frozen=True)
class EllipsoidWorkspace:
    """圆台出口附近的蝶窦等效末端工作区。"""

    center_local_m: np.ndarray
    semi_axes_m: np.ndarray
    frame: ChannelFrame

    def __post_init__(self) -> None:
        center = np.asarray(self.center_local_m, dtype=float)
        axes = np.asarray(self.semi_axes_m, dtype=float)
        if center.shape != (3,) or axes.shape != (3,):
            raise ValueError("椭球中心和半轴必须是长度为3的向量")
        if np.any(axes <= 0.0):
            raise ValueError("椭球半轴必须大于0")
        object.__setattr__(self, "center_local_m", center)
        object.__setattr__(self, "semi_axes_m", axes)

    @property
    def center_world_m(self) -> np.ndarray:
        return self.frame.channel_to_world(self.center_local_m)

    @property
    def volume_m3(self) -> float:
        return float(4.0 * np.pi * np.prod(self.semi_axes_m) / 3.0)

    def evaluate_world_points(self, points_world_m: np.ndarray) -> dict:
        local = self.frame.world_to_channel(points_world_m)
        scalar_input = local.ndim == 1
        local_2d = np.atleast_2d(local)
        normalized_squared = np.sum(
            ((local_2d - self.center_local_m) / self.semi_axes_m) ** 2,
            axis=1,
        )
        inside = normalized_squared <= 1.0 + 1e-12
        result = {
            "local_points_m": local_2d,
            "normalized_squared": normalized_squared,
            "inside": inside,
            "all_inside": bool(np.all(inside)),
        }
        if scalar_input:
            result["local_points_m"] = result["local_points_m"][0]
            result["normalized_squared"] = result["normalized_squared"][0]
            result["inside"] = result["inside"][0]
        return result


def load_channels(config_path: str | Path) -> Dict[str, ConicalChannel]:
    """从JSON配置加载全部通道等级。"""
    path = Path(config_path)
    with path.open("r", encoding="utf-8") as stream:
        config = json.load(stream)

    frame_config = config["frame"]
    frame = ChannelFrame(
        origin_world_m=frame_config["origin_world_m"],
        rotation_world_from_channel=frame_config[
            "rotation_world_from_channel"
        ],
    )
    channels = {}
    for name, values in config["levels"].items():
        channels[name] = ConicalChannel(
            name=name,
            description=values["description"],
            entrance_radius_m=values["entrance_radius_m"],
            deep_radius_m=values["deep_radius_m"],
            length_m=values["length_m"],
            tool_radius_m=config["tool_radius_m"],
            safety_distance_m=config["safety_distance_m"],
            frame=frame,
        )
    return channels


def load_experiment_geometry(
    config_path: str | Path,
) -> tuple[StrictRCM, Dict[str, tuple[ConicalChannel, EllipsoidWorkspace]]]:
    """加载严格RCM和带椭球工作区的圆台场景。"""
    path = Path(config_path)
    with path.open("r", encoding="utf-8") as stream:
        config = json.load(stream)
    frame_values = config["frame"]
    frame = ChannelFrame(
        frame_values["origin_world_m"],
        frame_values["rotation_world_from_channel"],
    )
    rcm_values = config["strict_rcm"]
    rcm = StrictRCM(
        rcm_values["name"],
        rcm_values["description"],
        rcm_values["pivot_local_m"],
        frame,
    )
    channels = load_channels(path)
    scenes = {}
    for name, channel in channels.items():
        workspace_values = config["levels"][name]["workspace"]
        if workspace_values["shape"] != "ellipsoid":
            raise ValueError("当前仅支持ellipsoid工作区")
        workspace = EllipsoidWorkspace(
            workspace_values["center_local_m"],
            workspace_values["semi_axes_m"],
            frame,
        )
        scenes[name] = (channel, workspace)
    return rcm, scenes
