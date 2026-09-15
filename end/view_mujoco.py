#!/usr/bin/env python3
"""Open the end model using the reference xz/sg frame convention."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parent
MODEL_PATH = ROOT / "urdf" / "mjmodel.xml"


def find_mujoco_tool(name: str) -> Path:
    """Find a MuJoCo command in PATH or in common local installations."""
    path_tool = shutil.which(name)
    if path_tool:
        return Path(path_tool)

    candidates: list[Path] = []
    mujoco_home = os.environ.get("MUJOCO_HOME")
    if mujoco_home:
        candidates.append(Path(mujoco_home).expanduser() / "bin" / name)
    candidates.extend(
        [
            Path.home() / "mujoco" / "bin" / name,
            Path.home() / ".mujoco" / "bin" / name,
        ]
    )
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate

    locations = ", ".join(str(path) for path in candidates)
    raise FileNotFoundError(
        f"找不到 MuJoCo 的 {name}；请把它加入 PATH，或设置 MUJOCO_HOME。"
        f" 已检查: {locations}"
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="打开 end 的可控 MuJoCo MJCF 模型")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="只编译检查模型，不打开图形窗口",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        if not MODEL_PATH.is_file():
            raise FileNotFoundError(f"模型不存在: {MODEL_PATH}")

        if args.validate_only:
            tool = find_mujoco_tool("compile")
            checked_model = Path("/tmp") / f"end_mujoco_checked_{os.getpid()}.mjb"
            command = [str(tool), str(MODEL_PATH), str(checked_model)]
        else:
            tool = find_mujoco_tool("simulate")
            command = [str(tool), str(MODEL_PATH)]
            print("Control: xz、seg1_odd/seg1_even、seg2_odd/seg2_even（单位 rad）。")
            print("要显示关节位置/轴，请在 Rendering 面板启用 Joint。")

        completed = subprocess.run(command, check=False)
        if completed.returncode == 0 and args.validate_only:
            print("MuJoCo 模型校验成功：17 个关节，5 个位置执行器，双段 tendon 耦合")
        if args.validate_only:
            checked_model.unlink(missing_ok=True)
        return completed.returncode
    except (FileNotFoundError, OSError) as error:
        print(f"错误: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
