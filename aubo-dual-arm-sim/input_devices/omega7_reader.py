"""
文件作用：
    使用 Python ctypes 加载 Force Dimension Haptic SDK 的 Windows DLL / Linux SO，
    只读采集一台 OMEGA6/OMEGA7 的位置、姿态、按键和通信频率；
    对具有夹持器的 OMEGA7 额外读取夹持器开度。

输入：
    - SDK 根目录，默认是项目同级的 ``sdk-3.17.7``；
    - OMEGA7 设备编号，第一台设备为 0；
    - 设备位置和夹持器开度由 DHD 返回，统一使用米；
    - 姿态使用设备基座坐标系下的 3×3 旋转矩阵。

输出：
    ``Omega7Sample`` 数据对象，包含单调时间戳、位置、旋转矩阵、夹持器、
    按键、通信频率、有效标志和错误信息。

运行方式：
    在项目根目录运行：
    ``python -m input_devices.omega7_reader --list``
    ``python -m input_devices.omega7_reader --device-id 0 --duration 60``

安全边界：
    默认模式不输出力。只有命令行显式指定 ``--gravity-compensation`` 时，
    才会使能真实主手电机并持续发送零用户力，由 DHD 叠加设备重力补偿。
    本文件不调用 DRD、AUBO SDK 或 ADS。读取失败或程序退出时必须关闭力。
"""

from __future__ import annotations

import argparse
import ctypes
import math
import os
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np


DEFAULT_SDK_ROOT = Path(__file__).resolve().parents[2] / "sdk-3.17.7"


class Omega7Error(RuntimeError):
    """OMEGA7 SDK 加载、设备打开或参数配置失败。"""


@dataclass(frozen=True)
class Omega7Sample:
    """一帧 OMEGA7 只读数据。

    position_m：设备基座坐标系中的末端位置，单位为米。
    rotation_matrix：设备基座系到手柄系的 3×3 旋转矩阵。
    gripper_gap_m：夹持器开度，单位为米；无夹持器时为 ``None``。
    timestamp_s：由 ``time.perf_counter`` 产生的本机单调时间戳。
    """

    timestamp_s: float
    device_id: int
    position_m: np.ndarray
    rotation_matrix: np.ndarray
    gripper_gap_m: float | None
    button_pressed: bool
    communication_frequency_hz: float
    valid: bool
    error_message: str = ""


class Omega7Reader:
    """Force Dimension DHD 的 Windows/Linux 64 位封装。"""

    def __init__(self, sdk_root: str | Path = DEFAULT_SDK_ROOT, device_id: int = 0) -> None:
        if not 0 <= device_id <= 127:
            raise ValueError("device_id 必须在 0 到 127 之间")
        if ctypes.sizeof(ctypes.c_void_p) != 8:
            raise Omega7Error("dhd64.dll 必须由 64 位 Python 加载")

        self.sdk_root = Path(sdk_root).expanduser().resolve()
        self.dll_path = self.sdk_root / "bin" / "dhd64.dll"
        library_override = os.environ.get("OMEGA7_DHD_LIBRARY", "").strip()
        if library_override:
            self.dll_path = Path(library_override).expanduser().resolve()
        elif os.name != "nt":
            candidates = sorted(self.sdk_root.glob("lib/release/lin-*/libdhd.so*"))
            if not candidates:
                raise Omega7Error(f"找不到 Linux libdhd.so：{self.sdk_root}")
            self.dll_path = candidates[0]
        # device_index 是操作系统的枚举顺序；dhdOpenID() 的返回值才是
        # 后续 SDK 调用必须使用的设备 ID。两者不能假定相等。
        self.device_index = int(device_id)
        self.device_id: int | None = None
        self._opened = False
        self._gravity_compensation_enabled = False
        self._dll_directory_handle = None

        if not self.dll_path.is_file():
            raise Omega7Error(
                f"找不到 DHD 动态库：{self.dll_path}；"
                "请检查 OMEGA7_DHD_LIBRARY 或 SDK 路径")

        # Windows SDK 使用 __stdcall，因此必须使用 WinDLL 而不是 CDLL。
        if os.name == "nt":
            self._dll_directory_handle = os.add_dll_directory(str(self.dll_path.parent))
            self._dhd = ctypes.WinDLL(str(self.dll_path))
        else:
            self._dhd = ctypes.CDLL(str(self.dll_path))
        self._declare_function_signatures()

    def _declare_function_signatures(self) -> None:
        """根据 SDK 3.17.7 的 dhdc.h 声明 ctypes 参数和返回类型。"""
        byte = ctypes.c_byte
        double_pointer = ctypes.POINTER(ctypes.c_double)

        self._dhd.dhdGetDeviceCount.argtypes = []
        self._dhd.dhdGetDeviceCount.restype = ctypes.c_int

        self._dhd.dhdOpenID.argtypes = [byte]
        self._dhd.dhdOpenID.restype = ctypes.c_int

        self._dhd.dhdClose.argtypes = [byte]
        self._dhd.dhdClose.restype = ctypes.c_int

        self._dhd.dhdGetSystemName.argtypes = [byte]
        self._dhd.dhdGetSystemName.restype = ctypes.c_char_p

        self._dhd.dhdGetSerialNumber.argtypes = [ctypes.POINTER(ctypes.c_ushort), byte]
        self._dhd.dhdGetSerialNumber.restype = ctypes.c_int

        self._dhd.dhdIsLeftHanded.argtypes = [byte]
        self._dhd.dhdIsLeftHanded.restype = ctypes.c_bool

        self._dhd.dhdHasGripper.argtypes = [byte]
        self._dhd.dhdHasGripper.restype = ctypes.c_bool

        self._dhd.dhdGetPositionAndOrientationFrame.argtypes = [
            double_pointer,
            double_pointer,
            double_pointer,
            double_pointer,
            byte,
        ]
        self._dhd.dhdGetPositionAndOrientationFrame.restype = ctypes.c_int

        self._dhd.dhdGetGripperGap.argtypes = [double_pointer, byte]
        self._dhd.dhdGetGripperGap.restype = ctypes.c_int

        self._dhd.dhdGetButton.argtypes = [ctypes.c_int, byte]
        self._dhd.dhdGetButton.restype = ctypes.c_int

        self._dhd.dhdGetComFreq.argtypes = [byte]
        self._dhd.dhdGetComFreq.restype = ctypes.c_double

        self._dhd.dhdSetGravityCompensation.argtypes = [ctypes.c_int, byte]
        self._dhd.dhdSetGravityCompensation.restype = ctypes.c_int

        self._dhd.dhdEnableForce.argtypes = [ctypes.c_ubyte, byte]
        self._dhd.dhdEnableForce.restype = ctypes.c_int

        self._dhd.dhdSetForce.argtypes = [
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            byte,
        ]
        self._dhd.dhdSetForce.restype = ctypes.c_int

        self._dhd.dhdErrorGetLastStr.argtypes = []
        self._dhd.dhdErrorGetLastStr.restype = ctypes.c_char_p
        self._dhd.dhdGetStatus.argtypes = [ctypes.POINTER(ctypes.c_int), byte]
        self._dhd.dhdGetStatus.restype = ctypes.c_int

    def status(self) -> list[int]:
        """DHD_MAX_STATUS=17, including force state and gravity compensation."""
        values = (ctypes.c_int * 17)()
        if self._dhd.dhdGetStatus(values, self._sdk_device_id()) < 0:
            raise Omega7Error(f"读取设备状态失败：{self.last_error()}")
        return list(values)

    @property
    def is_open(self) -> bool:
        """设备是否已由当前读取器成功打开。"""
        return self._opened

    def device_count(self) -> int:
        """返回当前 SDK 检测到的 Force Dimension 设备数量。"""
        count = int(self._dhd.dhdGetDeviceCount())
        if count < 0:
            raise Omega7Error(f"设备枚举失败：{self.last_error()}")
        return count

    def last_error(self) -> str:
        """返回 DHD 最近一次错误的 UTF-8 文本。"""
        message = self._dhd.dhdErrorGetLastStr()
        return message.decode("utf-8", errors="replace") if message else "未知 DHD 错误"

    def open(self) -> None:
        """打开指定设备；没有设备或设备被占用时抛出异常。"""
        if self._opened:
            return
        count = self.device_count()
        if self.device_index >= count:
            raise Omega7Error(f"请求设备索引 {self.device_index}，但 SDK 只检测到 {count} 台设备")
        result = int(self._dhd.dhdOpenID(ctypes.c_byte(self.device_index)))
        if result < 0:
            raise Omega7Error(f"打开 OMEGA7 设备索引 {self.device_index} 失败：{self.last_error()}")
        self.device_id = result
        self._opened = True

    def system_name(self) -> str:
        """返回当前设备型号名称。"""
        self._require_open()
        value = self._dhd.dhdGetSystemName(self._sdk_device_id())
        return value.decode("utf-8", errors="replace") if value else "Unknown"

    def serial_number(self) -> int | None:
        """返回设备序列号；不支持该功能的设备返回 ``None``。"""
        self._require_open()
        serial = ctypes.c_ushort()
        result = int(self._dhd.dhdGetSerialNumber(ctypes.byref(serial), self._sdk_device_id()))
        if result < 0:
            return None
        return int(serial.value)

    def is_left_handed(self) -> bool:
        """设备是否为左手版本。"""
        self._require_open()
        return bool(self._dhd.dhdIsLeftHanded(self._sdk_device_id()))

    def has_gripper(self) -> bool:
        """设备是否具有可读取的夹持器自由度。"""
        self._require_open()
        return bool(self._dhd.dhdHasGripper(self._sdk_device_id()))

    @property
    def gravity_compensation_enabled(self) -> bool:
        """当前进程是否已经使能该设备的重力补偿力循环。"""
        return self._gravity_compensation_enabled

    def enable_gravity_compensation(self) -> None:
        """使能真实主手电机，并立即发送一次零用户力。

        调用前必须确认设备已经完成初始化，运动空间内没有障碍物，并且
        操作者已经扶住设备。此方法不执行 DRD 自动初始化。
        """
        self._require_open()
        if self._gravity_compensation_enabled:
            return
        device_id = self._sdk_device_id()
        result = int(
            self._dhd.dhdSetGravityCompensation(ctypes.c_int(1), device_id)
        )
        if result < 0:
            raise Omega7Error(f"开启SDK重力补偿失败：{self.last_error()}")

        result = int(self._dhd.dhdEnableForce(ctypes.c_ubyte(1), device_id))
        if result < 0:
            raise Omega7Error(f"使能主手力输出失败：{self.last_error()}")

        self._gravity_compensation_enabled = True
        try:
            self.update_gravity_compensation()
        except Omega7Error:
            self._dhd.dhdEnableForce(ctypes.c_ubyte(0), device_id)
            self._gravity_compensation_enabled = False
            raise

    def update_gravity_compensation(self) -> None:
        """发送零用户力；启用后必须在高频循环中持续调用。"""
        self._require_open()
        if not self._gravity_compensation_enabled:
            return
        result = int(
            self._dhd.dhdSetForce(
                ctypes.c_double(0.0),
                ctypes.c_double(0.0),
                ctypes.c_double(0.0),
                self._sdk_device_id(),
            )
        )
        if result < 0:
            raise Omega7Error(f"更新重力补偿失败：{self.last_error()}")

    def disable_gravity_compensation(self) -> None:
        """关闭该主手的真实电机力输出。"""
        if not self._opened or self.device_id is None:
            self._gravity_compensation_enabled = False
            return
        if not self._gravity_compensation_enabled:
            return
        result = int(
            self._dhd.dhdEnableForce(ctypes.c_ubyte(0), self._sdk_device_id())
        )
        self._gravity_compensation_enabled = False
        if result < 0:
            raise Omega7Error(f"关闭主手力输出失败：{self.last_error()}")

    def read(self) -> Omega7Sample:
        """读取一帧数据；任何必要数据失败时返回 ``valid=False``。"""
        self._require_open()
        timestamp = time.perf_counter()
        x, y, z = ctypes.c_double(), ctypes.c_double(), ctypes.c_double()
        matrix_buffer = (ctypes.c_double * 9)()

        pose_result = int(
            self._dhd.dhdGetPositionAndOrientationFrame(
                ctypes.byref(x),
                ctypes.byref(y),
                ctypes.byref(z),
                matrix_buffer,
                self._sdk_device_id(),
            )
        )
        if pose_result < 0:
            return self._invalid_sample(timestamp, f"位姿读取失败：{self.last_error()}")

        gripper_gap_m: float | None = None
        if self.has_gripper():
            gripper_gap = ctypes.c_double()
            gripper_result = int(
                self._dhd.dhdGetGripperGap(ctypes.byref(gripper_gap), self._sdk_device_id())
            )
            if gripper_result < 0:
                return self._invalid_sample(timestamp, f"夹持器读取失败：{self.last_error()}")
            gripper_gap_m = float(gripper_gap.value)

        button = int(self._dhd.dhdGetButton(0, self._sdk_device_id()))
        if button < 0:
            return self._invalid_sample(timestamp, f"按键读取失败：{self.last_error()}")

        rotation = np.ctypeslib.as_array(matrix_buffer).reshape(3, 3).copy()
        position = np.array([x.value, y.value, z.value], dtype=float)
        if (not np.isfinite(position).all() or not np.isfinite(rotation).all()
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
                or abs(np.linalg.det(rotation) - 1.0) > 1e-5
                or (gripper_gap_m is not None and not np.isfinite(gripper_gap_m))):
            return self._invalid_sample(timestamp, "设备返回非有限位姿或无效旋转矩阵")
        frequency = float(self._dhd.dhdGetComFreq(self._sdk_device_id()))
        return Omega7Sample(
            timestamp_s=timestamp,
            device_id=int(self.device_id),
            position_m=position,
            rotation_matrix=rotation,
            gripper_gap_m=gripper_gap_m,
            button_pressed=bool(button),
            communication_frequency_hz=frequency,
            valid=True,
        )

    def _invalid_sample(self, timestamp: float, message: str) -> Omega7Sample:
        """创建不能用于控制的无效样本。"""
        return Omega7Sample(
            timestamp_s=timestamp,
            device_id=int(self.device_id),
            position_m=np.full(3, math.nan),
            rotation_matrix=np.full((3, 3), math.nan),
            gripper_gap_m=None,
            button_pressed=False,
            communication_frequency_hz=0.0,
            valid=False,
            error_message=message,
        )

    def _require_open(self) -> None:
        if not self._opened or self.device_id is None:
            raise Omega7Error("OMEGA7 尚未打开，请先调用 open()")

    def _sdk_device_id(self) -> ctypes.c_byte:
        """返回 dhdOpenID() 给出的真实设备 ID，供后续 SDK 调用使用。"""
        self._require_open()
        return ctypes.c_byte(int(self.device_id))

    def close(self) -> None:
        """先关闭真实力输出，再关闭设备；可重复调用。"""
        if not self._opened or self.device_id is None:
            return
        errors: list[str] = []
        device_id = self._sdk_device_id()
        if self._gravity_compensation_enabled:
            result = int(self._dhd.dhdEnableForce(ctypes.c_ubyte(0), device_id))
            if result < 0:
                errors.append(f"关闭力输出失败：{self.last_error()}")
        self._gravity_compensation_enabled = False

        result = int(self._dhd.dhdClose(device_id))
        if result < 0:
            errors.append(f"关闭设备失败：{self.last_error()}")
        self._opened = False
        self.device_id = None
        if errors:
            raise Omega7Error("；".join(errors))

    def __enter__(self) -> "Omega7Reader":
        self.open()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


def _build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="只读检查 Force Dimension OMEGA7 数据")
    parser.add_argument("--sdk-root", type=Path, default=DEFAULT_SDK_ROOT, help="Force Dimension SDK 根目录")
    parser.add_argument("--device-id", type=int, default=0, help="设备编号，第一台为 0")
    parser.add_argument("--duration", type=float, default=10.0, help="采集时长，单位为秒；0 表示持续运行")
    parser.add_argument("--sample-rate", type=float, default=500.0, help="读取频率，单位为 Hz")
    parser.add_argument("--print-rate", type=float, default=10.0, help="终端打印频率，单位为 Hz")
    parser.add_argument("--list", action="store_true", help="只显示设备数量，不打开设备")
    parser.add_argument(
        "--gravity-compensation",
        action="store_true",
        help="显式使能真实主手电机并持续执行重力补偿",
    )
    return parser


def main() -> int:
    """命令行只读测试入口，不发送任何力指令。"""
    args = _build_argument_parser().parse_args()
    if args.duration < 0 or args.sample_rate <= 0 or args.print_rate <= 0:
        raise SystemExit("duration 必须非负，sample-rate 和 print-rate 必须为正数")

    reader = Omega7Reader(args.sdk_root, args.device_id)
    if args.list:
        print(f"检测到 Force Dimension 设备数量：{reader.device_count()}")
        return 0

    sample_period = 1.0 / args.sample_rate
    print_period = 1.0 / args.print_rate
    start = time.perf_counter()
    next_sample = start
    next_print = start

    try:
        with reader:
            handedness = "左手版" if reader.is_left_handed() else "右手版"
            serial_number = reader.serial_number()
            serial_text = str(serial_number) if serial_number is not None else "不可用"
            print(
                f"已打开枚举索引 {reader.device_index}（SDK设备ID {reader.device_id}）："
                f"{reader.system_name()}，"
                f"序列号 {serial_text}，{handedness}"
            )
            if args.gravity_compensation:
                reader.enable_gravity_compensation()
                print("重力补偿已启用；主手电机正在输出补偿力。")
            else:
                print("当前为只读模式；不会输出力。")
            print(f"设备状态: {reader.status()}")
            print("按 Ctrl+C 结束。")
            start = next_sample = next_print = time.perf_counter()
            while args.duration == 0 or time.perf_counter() - start < args.duration:
                now = time.perf_counter()
                if now < next_sample:
                    time.sleep(next_sample - now)
                sample = reader.read()
                if args.gravity_compensation:
                    reader.update_gravity_compensation()
                next_sample += sample_period
                if sample.timestamp_s >= next_print:
                    if sample.valid:
                        position_mm = sample.position_m * 1000.0
                        gripper_text = (
                            "N/A"
                            if sample.gripper_gap_m is None
                            else f"{sample.gripper_gap_m * 1000.0:7.3f}"
                        )
                        print(
                            f"pos_mm={np.round(position_mm, 3)} "
                            f"grip_mm={gripper_text} "
                            f"button={int(sample.button_pressed)} "
                            f"com_hz={sample.communication_frequency_hz:7.1f}"
                        )
                    else:
                        print(f"INVALID: {sample.error_message}")
                    next_print = sample.timestamp_s + print_period
    except KeyboardInterrupt:
        print("\n用户结束采集。")
    except Omega7Error as error:
        print(f"OMEGA7 错误：{error}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
