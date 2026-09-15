#!/usr/bin/env python3
"""真机迁移版本：保留已确认的无软件限幅行为；从端目前仍为 MuJoCo。"""
from pathlib import Path
from run_omega7_rcm import main


if __name__ == "__main__":
    try:
        main(default_control_mode="decoupled", default_config=
             Path(__file__).resolve().parents[1] / "config/omega7_hardware_migration.json")
    except KeyboardInterrupt:
        pass
