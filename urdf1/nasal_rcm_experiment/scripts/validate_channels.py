#!/usr/bin/env python3
"""无图形界面验证严格RCM和C4圆台-椭球场景。"""

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from nasal_channel import load_experiment_geometry


def main() -> None:
    rcm, scenes = load_experiment_geometry(ROOT / "configs" / "channels.json")
    channel, workspace = scenes["C4"]
    centerline = channel.centerline_points_world(11)
    assert channel.evaluate_world_points(centerline)["all_inside"]
    assert workspace.evaluate_world_points(workspace.center_world_m)["inside"]
    assert rcm.axis_error_m([0, 0, -1], [0, 0, 1]) == 0.0

    print(f"{rcm.name}: {rcm.description}")
    print(
        f"C4: 入口半径={channel.entrance_radius_m*1000:.1f} mm, "
        f"出口半径={channel.deep_radius_m*1000:.1f} mm, "
        f"高度={channel.length_m*1000:.1f} mm"
    )
    print(
        "椭球半轴="
        f"{workspace.semi_axes_m[0]*1000:.1f}×"
        f"{workspace.semi_axes_m[1]*1000:.1f}×"
        f"{workspace.semi_axes_m[2]*1000:.1f} mm, "
        f"体积={workspace.volume_m3*1e6:.3f} cm³"
    )
    print(
        f"器械半径={channel.tool_radius_m*1000:.1f} mm, "
        f"安全距离={channel.safety_distance_m*1000:.1f} mm, "
        f"C4约束强度={channel.constraint_strength:.3f}"
    )
    print("场景验证通过。")


if __name__ == "__main__":
    main()
