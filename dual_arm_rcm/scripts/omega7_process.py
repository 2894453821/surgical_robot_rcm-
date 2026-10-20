"""Hardware-only SDK process. No ROS imports and no robot launch entry point."""

import fcntl
import mmap
import pickle
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

from omega7_teleop import SingleOmegaWorker, Omega7Error, Omega7Reader, DEFAULT_SDK_ROOT


class LatestSample:
    """One shared slot, protected by nonblocking per-process POSIX record locks."""

    SIZE = 65536

    def __init__(self, fd):
        self.fd = fd
        self.memory = mmap.mmap(fd, self.SIZE)

    def write(self, state):
        packet = pickle.dumps(state, protocol=5)
        if len(packet) > self.SIZE - 4:
            raise Omega7Error("主手样本超过共享槽容量")
        try:
            fcntl.lockf(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        try:
            self.memory[4:4 + len(packet)] = packet
            self.memory[:4] = len(packet).to_bytes(4, "little")
        finally:
            fcntl.lockf(self.fd, fcntl.LOCK_UN)

    def read(self):
        try:
            fcntl.lockf(self.fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return None
        try:
            size = int.from_bytes(self.memory[:4], "little")
            if size > self.SIZE - 4:
                raise Omega7Error("主手共享样本长度无效")
            packet = self.memory[4:4 + size]
        finally:
            fcntl.lockf(self.fd, fcntl.LOCK_UN)
        return pickle.loads(packet) if packet else None

    def close(self):
        self.memory.close()


def _send(channel, value):
    try:
        channel.send(pickle.dumps(value, protocol=5))
        return True
    except BlockingIOError:
        return False


class ProcessOmegaWorker:
    """Nonblocking bounded IPC; sample timestamps remain acquisition timestamps."""

    def __init__(self, config, sdk_root=DEFAULT_SDK_ROOT, *, _entry=None):
        self.config, self.sdk_root = config, sdk_root
        self.entry = _entry or str(Path(__file__).resolve())
        self.snapshot = None
        self.timing, self.info, self._diagnostics = {}, {}, {}
        self.error = None
        self.process = self.channel = None
        self.sample_file = self.samples = None

    def _receive(self):
        # Buffers are bounded; never spend an unlimited cycle draining IPC.
        for _ in range(64):
            try:
                packet = self.channel.recv(65536)
            except BlockingIOError:
                break
            except OSError as exc:
                if self.error is None:
                    self.error = Omega7Error(f"主手进程通信已关闭: {exc}")
                break
            if not packet:
                if self.error is None:
                    self.error = Omega7Error("主手采集进程已关闭通信")
                break
            state = pickle.loads(packet)  # Private inherited socket, never a network port.
            self.error = Omega7Error(state["error"] or "主手采集进程已退出")
        state = self.samples.read() if self.samples is not None else None
        if state is not None:
            self.snapshot = state["snapshot"]
            self.info, self.timing = state["info"], state["timing"]
            self._diagnostics = state["diagnostics"]
        if self.process.poll() is not None and self.error is None:
            self.error = Omega7Error(f"主手采集进程退出: code={self.process.returncode}")

    def latest(self):
        try:
            _send(self.channel, ("heartbeat", time.perf_counter()))
        except OSError as exc:
            self.error = Omega7Error(f"主手进程通信已关闭: {exc}")
        self._receive()
        return self.snapshot

    def diagnostics(self):
        now = time.perf_counter()
        return dict(self._diagnostics, pid=self.process.pid,
                    sample_age_ms=(1000 * (now-self.snapshot[0].timestamp_s)
                                   if self.snapshot else None),
                    publication_age_ms=(1000 * (now-self.snapshot[1])
                                        if self.snapshot else None),
                    error=str(self.error) if self.error else None)

    def __enter__(self):
        self.channel, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        for channel in (self.channel, child):
            channel.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
        try:
            self.sample_file = tempfile.TemporaryFile()
            self.sample_file.truncate(LatestSample.SIZE)
            self.samples = LatestSample(self.sample_file.fileno())
            self.process = subprocess.Popen(
                [sys.executable, self.entry, str(child.fileno()),
                 str(self.sample_file.fileno())],
                pass_fds=(child.fileno(), self.sample_file.fileno()))
            child.close()
            self.channel.send(pickle.dumps((self.config, str(self.sdk_root))))
            self.channel.setblocking(False)
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                self.latest()
                if self.error:
                    raise self.error
                if self.snapshot is not None:
                    return self
                time.sleep(.01)
            raise Omega7Error("等待OMEGA7采集进程启动超时")
        except BaseException:
            child.close()
            self.__exit__(*sys.exc_info())
            raise

    def __exit__(self, *args):
        if self.channel:
            # EOF is an unconditional stop signal, even if the heartbeat queue is full.
            self.channel.close()
        if self.process:
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
                self._close_samples()
                raise Omega7Error("主手采集进程无响应，已终止；无法确认设备力输出已关闭")
            if self.process.returncode and self.error is None:
                self.error = Omega7Error(
                    f"主手采集进程异常退出或设备关闭失败: code={self.process.returncode}")
        self._close_samples()
        if self.error and (not args or args[0] is None):
            raise self.error

    def _close_samples(self):
        if self.samples is not None:
            self.samples.close()
            self.samples = None
        if self.sample_file is not None:
            self.sample_file.close()
            self.sample_file = None


def serve(fd, sample_fd, reader_factory=Omega7Reader):
    channel = socket.socket(fileno=fd)
    samples = LatestSample(sample_fd)
    config, sdk_root = pickle.loads(channel.recv(65536))
    channel.setblocking(False)

    class Producer(SingleOmegaWorker):
        def _consumer_age(self, now):
            for _ in range(64):
                try:
                    packet = channel.recv(65536)
                except BlockingIOError:
                    break
                except ConnectionResetError:
                    self.stop_event.set()
                    break
                if not packet:
                    self.stop_event.set()
                    break
                kind, stamp = pickle.loads(packet)
                if kind == "heartbeat":
                    # SDK initialization may fill IPC with old heartbeats.
                    # Never rewind the lease established after device startup.
                    self.heartbeat = max(self.heartbeat, stamp)
            return now - self.heartbeat

        def _publish_snapshot(self, snapshot):
            self.snapshot = snapshot
            samples.write(dict(snapshot=snapshot, info=self.info,
                               timing=self.timing, diagnostics=self.diagnostics()))

    worker = Producer(config, Path(sdk_root), reader_factory)
    worker._run()  # SDK calls all belong to this process's single main thread.
    try:
        channel.settimeout(.2)
        _send(channel, dict(kind="exit", error=str(worker.error) if worker.error else None))
    except OSError:
        pass
    finally:
        channel.close()
        samples.close()
    return 1 if worker.error else 0


if __name__ == "__main__":
    sys.exit(serve(int(sys.argv[1]), int(sys.argv[2])))
