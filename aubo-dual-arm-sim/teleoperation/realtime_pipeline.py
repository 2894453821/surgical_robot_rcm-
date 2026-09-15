"""
文件作用：
    在独立线程中以固定频率读取 OMEGA7/OMEGA6，并在同一线程持续刷新
    DHD 重力补偿。主线程只读取最新完整样本，不会因 MuJoCo 渲染或 Tk
    界面刷新而阻塞主手通信。

输入：
    Force Dimension SDK 路径、设备枚举索引、目标采样频率和是否启用
    重力补偿。默认读取器为 ``DualMasterReader``。

输出：
    ``HapticSnapshot`` 最新值，包含双主手样本、到达时间、序号和实测线程
    频率；同时暴露设备身份与后台线程异常。

运行方式：
    本文件不单独运行，由 ``run_omega_mujoco.py`` 使用。离线测试运行：
    ``python test_realtime_pipeline.py``

安全边界：
    启用重力补偿时会驱动真实主手电机，但不包含 AUBO SDK 或 ADS。停止、
    异常和上下文退出都会请求线程结束，并由拥有 DHD 连接的线程关闭力输出。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from input_devices.dual_master_reader import DualMasterReader, DualMasterSample, MasterDeviceInfo


class HapticWorkerError(RuntimeError):
    """双主手后台线程启动、运行或停止失败。"""


class LoopRateMeter:
    """用固定时间窗口估算循环实际运行频率。"""

    def __init__(self, window_s: float = 0.5) -> None:
        self.window_s = float(window_s)
        self._window_start = time.perf_counter()
        self._count = 0
        self.hz = 0.0

    def tick(self, now: float | None = None) -> float:
        timestamp = time.perf_counter() if now is None else float(now)
        self._count += 1
        elapsed = timestamp - self._window_start
        if elapsed >= self.window_s:
            self.hz = self._count / elapsed
            self._window_start = timestamp
            self._count = 0
        return self.hz


@dataclass(frozen=True)
class HapticSnapshot:
    """主线程可原子读取的一组最新双主手数据。"""

    sample: DualMasterSample
    arrival_time_s: float
    sequence: int
    loop_frequency_hz: float


class DualMasterHapticWorker:
    """独占 DHD 连接的双主手采集与重力补偿后台线程。"""

    def __init__(
        self,
        sdk_root: str | Path,
        device_indices: tuple[int, int],
        sample_rate_hz: float = 500.0,
        gravity_compensation: bool = True,
        reader_factory: Callable[..., DualMasterReader] = DualMasterReader,
    ) -> None:
        if sample_rate_hz <= 0.0:
            raise ValueError("主手采样频率必须为正数")
        self.sdk_root = Path(sdk_root)
        self.device_indices = tuple(int(value) for value in device_indices)
        self.sample_rate_hz = float(sample_rate_hz)
        self.gravity_compensation = bool(gravity_compensation)
        self._reader_factory = reader_factory
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._snapshot: HapticSnapshot | None = None
        self._device_info: dict[str, MasterDeviceInfo] = {}
        self._error: BaseException | None = None

    @property
    def device_info(self) -> dict[str, MasterDeviceInfo]:
        with self._lock:
            return dict(self._device_info)

    @property
    def error(self) -> BaseException | None:
        with self._lock:
            return self._error

    def latest(self) -> HapticSnapshot | None:
        with self._lock:
            return self._snapshot

    def start(self, timeout_s: float = 10.0) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run,
            name="dual-master-haptic-loop",
            daemon=False,
        )
        self._thread.start()
        if not self._ready.wait(timeout_s):
            self.stop()
            raise HapticWorkerError("等待双主手线程启动超时")
        if self.error is not None:
            self.stop()
            raise HapticWorkerError(f"双主手线程启动失败：{self.error}") from self.error

    def _set_error(self, error: BaseException) -> None:
        with self._lock:
            if self._error is None:
                self._error = error

    def _run(self) -> None:
        reader = self._reader_factory(self.sdk_root, self.device_indices)
        period = 1.0 / self.sample_rate_hz
        rate_meter = LoopRateMeter()
        sequence = 0
        opened = False
        try:
            reader.open()
            opened = True
            if self.gravity_compensation:
                for device_reader in reader.readers.values():
                    device_reader.enable_gravity_compensation()
            with self._lock:
                self._device_info = dict(reader.device_info)
            self._ready.set()

            next_sample = time.perf_counter()
            while not self._stop.is_set():
                now = time.perf_counter()
                if now < next_sample:
                    self._stop.wait(next_sample - now)
                    if self._stop.is_set():
                        break
                group = reader.read()
                if self.gravity_compensation:
                    for device_reader in reader.readers.values():
                        device_reader.update_gravity_compensation()
                arrival = time.perf_counter()
                sequence += 1
                measured_hz = rate_meter.tick(arrival)
                snapshot = HapticSnapshot(group, arrival, sequence, measured_hz)
                with self._lock:
                    self._snapshot = snapshot

                next_sample += period
                if arrival - next_sample > 5.0 * period:
                    next_sample = arrival + period
        except BaseException as error:
            self._set_error(error)
        finally:
            self._ready.set()
            if opened:
                try:
                    reader.close()
                except BaseException as close_error:
                    self._set_error(close_error)

    def stop(self, timeout_s: float = 5.0) -> None:
        self._stop.set()
        if self._thread is None:
            return
        self._thread.join(timeout_s)
        if self._thread.is_alive():
            raise HapticWorkerError("双主手线程未能在超时时间内停止，力输出状态需人工确认")

    def __enter__(self) -> "DualMasterHapticWorker":
        self.start()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.stop()
