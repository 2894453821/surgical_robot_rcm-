"""Refresh one confirmed pose-return goal independently of Tk/model work."""
import threading
import time


class PoseReturnStream:
    def __init__(self, publish, guard, period_s=.02, lease_s=.08,
                 clock=time.monotonic, on_error=None):
        self.publish, self.guard = publish, guard
        self.period_s, self.lease_s, self.clock = period_s, lease_s, clock
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.heartbeat = clock()
        self.error = None
        self.thread = None
        self.on_error = on_error

    def start(self):
        self.thread = threading.Thread(target=self._run, name="pose-return-target",
                                       daemon=True)
        self.thread.start()

    def _check(self):
        if self.error is not None:
            raise RuntimeError(f"自动回位目标刷新失败：{self.error}") from self.error
        age = self.clock() - self.heartbeat
        if age > self.lease_s:
            raise RuntimeError(f"自动回位界面心跳超时：{age*1000:.1f} ms")

    def touch(self):
        with self.lock:
            self._check()
            self.heartbeat = self.clock()

    def _run(self):
        try:
            while not self.stop_event.is_set():
                with self.lock:
                    self._check()
                if self.guard() is False:
                    return
                if self.stop_event.is_set():
                    return
                self.publish()
                if self.stop_event.wait(self.period_s):
                    return
        except Exception as error:
            with self.lock:
                self.error = error
            self.stop_event.set()
            if self.on_error is not None:
                try:
                    self.on_error()
                except Exception:
                    pass  # Driver target-age watchdog remains independent.

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(.2)
            if self.thread.is_alive():
                raise RuntimeError("自动回位发布线程退出未确认，禁止切换控制模式")
