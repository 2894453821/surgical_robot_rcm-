"""
文件作用：
    用完全虚拟的双主手读取器测试实时后台线程，验证采集循环、最新值共享、
    重力补偿刷新和退出关闭，不加载 dhd64.dll，也不连接真实设备。

输入：
    程序内部生成的 OMEGA7/OMEGA6 固定有效样本和200 Hz测试频率。

输出：
    线程产生足够样本、执行重力补偿并正确关闭时打印 ``PASS``；否则断言失败。

运行方式：
    ``python test_realtime_pipeline.py``

安全边界：
    假设备测试，不打开OMEGA电机、AUBO、ADS或任何网络连接。
"""

from __future__ import annotations

import time

import numpy as np

from input_devices.dual_master_reader import DualMasterSample, MasterDeviceInfo
from input_devices.omega7_reader import Omega7Sample
from teleoperation.realtime_pipeline import DualMasterHapticWorker


class FakeForceDevice:
    def __init__(self) -> None:
        self.enable_count = 0
        self.update_count = 0

    def enable_gravity_compensation(self) -> None:
        self.enable_count += 1

    def update_gravity_compensation(self) -> None:
        self.update_count += 1


class FakeDualMasterReader:
    def __init__(self, sdk_root, device_indices) -> None:
        del sdk_root, device_indices
        self.force_devices = {"omega7": FakeForceDevice(), "omega6": FakeForceDevice()}
        self.readers = self.force_devices
        self.device_info: dict[str, MasterDeviceInfo] = {}
        self.read_count = 0
        self.opened = False
        self.closed = False

    def open(self) -> None:
        self.opened = True
        self.device_info = {
            label: MasterDeviceInfo(
                label=label,
                enumeration_index=index,
                sdk_device_id=index,
                system_name="omega.7" if label == "omega7" else "omega.6",
                serial_number=100 + index,
                is_left_handed=False,
                has_gripper=label == "omega7",
            )
            for index, label in enumerate(("omega7", "omega6"))
        }

    @staticmethod
    def _sample(device_id: int, has_gripper: bool) -> Omega7Sample:
        return Omega7Sample(
            timestamp_s=time.perf_counter(),
            device_id=device_id,
            position_m=np.zeros(3),
            rotation_matrix=np.eye(3),
            gripper_gap_m=0.03 if has_gripper else None,
            button_pressed=False,
            communication_frequency_hz=1000.0,
            valid=True,
        )

    def read(self) -> DualMasterSample:
        self.read_count += 1
        return DualMasterSample(
            timestamp_s=time.perf_counter(),
            samples={
                "omega7": self._sample(0, True),
                "omega6": self._sample(1, False),
            },
            valid=True,
        )

    def close(self) -> None:
        self.closed = True


def main() -> None:
    fake_reader = FakeDualMasterReader("unused", (0, 1))

    def factory(sdk_root, device_indices):
        del sdk_root, device_indices
        return fake_reader

    worker = DualMasterHapticWorker(
        sdk_root=".",
        device_indices=(0, 1),
        sample_rate_hz=200.0,
        gravity_compensation=True,
        reader_factory=factory,
    )
    with worker:
        deadline = time.perf_counter() + 1.0
        while (worker.latest() is None or worker.latest().sequence < 10) and time.perf_counter() < deadline:
            time.sleep(0.005)
        snapshot = worker.latest()
        assert snapshot is not None and snapshot.sequence >= 10
        assert snapshot.sample.valid
        assert set(worker.device_info) == {"omega7", "omega6"}
        assert worker.error is None

    assert fake_reader.opened and fake_reader.closed
    for device in fake_reader.force_devices.values():
        assert device.enable_count == 1
        assert device.update_count >= 10
    print("PASS: 独立主手线程、最新值共享、重力补偿刷新和退出关闭均正确")


if __name__ == "__main__":
    main()
