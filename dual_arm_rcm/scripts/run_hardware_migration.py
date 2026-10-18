#!/usr/bin/env python3
"""AUBO 右臂硬件入口的兼容包装；实际门控和 ServoJ 由 pose-gated runner 执行。"""
from pathlib import Path
from run_omega7_rcm import main


if __name__ == "__main__":
    try:
        main(default_control_mode="decoupled", default_config=
             Path(__file__).resolve().parents[1] / "config/omega7_hardware_migration.json")
    except KeyboardInterrupt:
        pass
