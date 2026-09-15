"""
文件作用：
    在同一个 Python 进程中同时打开并只读采集两台 Force Dimension 主手。
    当前组合为一台 OMEGA7 和一台 OMEGA6；程序根据 SDK 报告的型号自动
    标记 ``omega7`` 与 ``omega6``，不假定枚举索引等于 SDK 设备 ID。

输入：
    - Force Dimension SDK 根目录；
    - 两台设备的操作系统枚举索引，默认是 0 和 1；
    - 每台设备的位置、姿态、按键，以及 OMEGA7 的夹持器开度。

输出：
    ``DualMasterSample``，其中 ``samples`` 字典分别保存 omega7 和 omega6
    的最新只读样本。位置与夹持器单位为米，姿态为 3×3 旋转矩阵。

运行方式：
    在项目根目录运行：
    ``python -m input_devices.dual_master_reader --duration 60``

安全边界：
    默认模式不输出力。只有显式指定 ``--gravity-compensation`` 时，才会
    使能两台真实主手电机并持续发送零用户力。本文件不调用 DRD、AUBO SDK
    或 ADS。任意一台读取失败时，后续主从控制必须停止更新目标。
"""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .omega7_reader import DEFAULT_SDK_ROOT, Omega7Error, Omega7Reader, Omega7Sample


@dataclass(frozen=True)
class MasterDeviceInfo:
    """一台已打开主手的固定身份信息。"""

    label: str
    enumeration_index: int
    sdk_device_id: int
    system_name: str
    serial_number: int | None
    is_left_handed: bool
    has_gripper: bool


@dataclass(frozen=True)
class DualMasterSample:
    """两台主手在一次控制循环中的只读采样结果。"""

    timestamp_s: float
    samples: dict[str, Omega7Sample]
    valid: bool
    error_message: str = ""


class DualMasterReader:
    """同时管理两台 OMEGA6/OMEGA7 的 DHD 只读连接。"""

    def __init__(
        self,
        sdk_root: str | Path = DEFAULT_SDK_ROOT,
        device_indices: tuple[int, int] = (0, 1),
    ) -> None:
        if len(set(device_indices)) != 2:
            raise ValueError("两台主手的枚举索引必须不同")
        self.sdk_root = Path(sdk_root)
        self.device_indices = tuple(int(value) for value in device_indices)
        self._readers = [Omega7Reader(self.sdk_root, index) for index in self.device_indices]
        self.readers: dict[str, Omega7Reader] = {}
        self.device_info: dict[str, MasterDeviceInfo] = {}

    @staticmethod
    def _model_label(system_name: str, enumeration_index: int) -> str:
        """根据 SDK 型号生成稳定的人类可读标签。"""
        normalized = system_name.lower().replace(" ", "")
        if "omega.7" in normalized or "omega7" in normalized:
            return "omega7"
        if "omega.6" in normalized or "omega6" in normalized:
            return "omega6"
        return f"device_{enumeration_index}"

    def open(self) -> None:
        """按枚举索引打开两台设备，并保存 SDK 返回的真实设备 ID。"""
        if self.readers:
            return
        opened: list[Omega7Reader] = []
        try:
            for reader in self._readers:
                reader.open()
                opened.append(reader)
                system_name = reader.system_name()
                label = self._model_label(system_name, reader.device_index)
                if label in self.readers:
                    raise Omega7Error(f"设备标签重复：{label}；请使用设备索引配置区分")
                self.readers[label] = reader
                self.device_info[label] = MasterDeviceInfo(
                    label=label,
                    enumeration_index=reader.device_index,
                    sdk_device_id=int(reader.device_id),
                    system_name=system_name,
                    serial_number=reader.serial_number(),
                    is_left_handed=reader.is_left_handed(),
                    has_gripper=reader.has_gripper(),
                )
            if set(self.readers) != {"omega7", "omega6"}:
                detected = ", ".join(info.system_name for info in self.device_info.values())
                raise Omega7Error(f"期望一台 OMEGA7 和一台 OMEGA6，实际检测到：{detected}")
        except Exception:
            for reader in reversed(opened):
                try:
                    reader.close()
                except Omega7Error:
                    pass
            self.readers.clear()
            self.device_info.clear()
            raise

    def read(self) -> DualMasterSample:
        """顺序读取两台设备；任意无效样本都会使整组数据无效。"""
        if not self.readers:
            raise Omega7Error("双主手尚未打开，请先调用 open()")
        samples = {label: reader.read() for label, reader in self.readers.items()}
        invalid_messages = [
            f"{label}: {sample.error_message}"
            for label, sample in samples.items()
            if not sample.valid
        ]
        return DualMasterSample(
            timestamp_s=time.perf_counter(),
            samples=samples,
            valid=not invalid_messages,
            error_message="；".join(invalid_messages),
        )

    def close(self) -> None:
        """按相反顺序关闭两台设备，并汇总关闭错误。"""
        errors: list[str] = []
        for label, reader in reversed(list(self.readers.items())):
            try:
                reader.close()
            except Omega7Error as error:
                errors.append(f"{label}: {error}")
        self.readers.clear()
        self.device_info.clear()
        if errors:
            raise Omega7Error("；".join(errors))

    def __enter__(self) -> "DualMasterReader":
        self.open()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


def _build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="同时只读检查 OMEGA7 与 OMEGA6")
    parser.add_argument("--sdk-root", type=Path, default=DEFAULT_SDK_ROOT, help="Force Dimension SDK 根目录")
    parser.add_argument("--indices", type=int, nargs=2, default=(0, 1), metavar=("INDEX_A", "INDEX_B"))
    parser.add_argument("--duration", type=float, default=10.0, help="采集时长，单位为秒；0 表示持续运行")
    parser.add_argument("--sample-rate", type=float, default=500.0, help="整组采样频率，单位为 Hz")
    parser.add_argument("--print-rate", type=float, default=10.0, help="终端打印频率，单位为 Hz")
    parser.add_argument(
        "--gravity-compensation",
        action="store_true",
        help="显式使能两台真实主手电机并持续执行重力补偿",
    )
    return parser


def main() -> int:
    """双主手命令行只读测试入口。"""
    args = _build_argument_parser().parse_args()
    if args.duration < 0 or args.sample_rate <= 0 or args.print_rate <= 0:
        raise SystemExit("duration 必须非负，sample-rate 和 print-rate 必须为正数")

    reader = DualMasterReader(args.sdk_root, tuple(args.indices))
    sample_period = 1.0 / args.sample_rate
    print_period = 1.0 / args.print_rate
    start = time.perf_counter()
    next_sample = start
    next_print = start

    try:
        with reader:
            for label, info in reader.device_info.items():
                handedness = "左手版" if info.is_left_handed else "右手版"
                serial = info.serial_number if info.serial_number is not None else "不可用"
                print(
                    f"{label}: 索引={info.enumeration_index}, SDK_ID={info.sdk_device_id}, "
                    f"型号={info.system_name}, 序列号={serial}, {handedness}, "
                    f"夹持器={'有' if info.has_gripper else '无'}"
                )
            if args.gravity_compensation:
                for device_reader in reader.readers.values():
                    device_reader.enable_gravity_compensation()
                print("双主手重力补偿已启用；真实电机正在输出补偿力。")
            else:
                print("双主手只读采集已开始；不会输出力。")
            print("按 Ctrl+C 结束。")

            while args.duration == 0 or time.perf_counter() - start < args.duration:
                now = time.perf_counter()
                if now < next_sample:
                    time.sleep(next_sample - now)
                group = reader.read()
                if args.gravity_compensation:
                    for device_reader in reader.readers.values():
                        device_reader.update_gravity_compensation()
                next_sample += sample_period
                if group.timestamp_s >= next_print:
                    if not group.valid:
                        print(f"INVALID: {group.error_message}")
                    else:
                        fields: list[str] = []
                        for label in ("omega7", "omega6"):
                            sample = group.samples[label]
                            position_mm = np.round(sample.position_m * 1000.0, 2)
                            gripper = (
                                "N/A"
                                if sample.gripper_gap_m is None
                                else f"{sample.gripper_gap_m * 1000.0:.2f}mm"
                            )
                            fields.append(
                                f"{label}:pos={position_mm},btn={int(sample.button_pressed)},grip={gripper}"
                            )
                        print(" | ".join(fields))
                    next_print = group.timestamp_s + print_period
    except KeyboardInterrupt:
        print("\n用户结束双主手采集。")
    except Omega7Error as error:
        print(f"双主手错误：{error}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
