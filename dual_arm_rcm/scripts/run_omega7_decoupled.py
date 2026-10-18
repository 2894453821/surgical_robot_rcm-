#!/usr/bin/env python3
"""有限制仿真版本：OMEGA7 刚性杆 RCM + 带符号腕部映射。"""
from run_omega7_rcm import main
from pathlib import Path

if __name__ == "__main__":
    try:
        main(default_control_mode="decoupled", default_config=Path(__file__).resolve().parents[1] / "config/omega7_decoupled.json")
    except KeyboardInterrupt:
        pass
