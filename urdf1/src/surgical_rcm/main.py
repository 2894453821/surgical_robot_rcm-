import argparse
from pathlib import Path

from surgical_rcm.controller import TrueSurgicalRCMController


PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = PROJECT_ROOT / "urdf" / "mjmodel.xml"


def parse_args():
    parser = argparse.ArgumentParser(description="经鼻手术机器人 RCM 仿真")
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL, help="MJCF 模型路径")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="只加载并校验模型，不启动图形界面",
    )
    parser.add_argument("--seconds", type=float, default=30.0, help="演示时长")
    return parser.parse_args()


def main():
    args = parse_args()
    robot = None
    try:
        robot = TrueSurgicalRCMController(str(args.model.resolve()))
        print(f"模型加载成功: {args.model.resolve()}")
        print(f"关节数: {robot.ctx.model.njnt}, nq={robot.ctx.model.nq}, nv={robot.ctx.model.nv}")
        if args.validate_only:
            return

        print(" 真实手术RCM控制系统（模块化运行示例）")
        print("="*60)

        # 初始化
        robot.move_to_initial_position()
        robot.execute_line_extension()

        # 启动viewer
        robot.launch_viewer()

        print("\n  优化观察要点:")
        print("    红色RCM球应该保持完全静止")
        print("    UR1-UR6主臂协调运动幅度更大")
        print("    末端执行器做大幅度圆锥运动")
        print("    60FPS流畅仿真体验")

        # 执行真实手术RCM控制
        robot.run_surgical_rcm_motion(
            seconds=args.seconds,
            amp_deg=10.0,
            freq=0.5,
            dt=0.016
        )

        input("\n按回车键结束...")

    except Exception as e:
        print(f"❌ 错误: {str(e)}")
        import traceback
        traceback.print_exc()
    finally:
        if robot is not None:
            robot.close()


if __name__ == "__main__":
    main()
