"""ROS 2 context for the existing blocking Tk/MuJoCo control loops.

DDS callbacks run on one executor thread; the control loop keeps its monotonic
watchdogs. No ROS 1 runtime or bridge is used.
"""
import atexit
import threading
import time
import signal
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.utilities import remove_ros_args
from rclpy.logging import get_logging_directory
from rclpy.impl import rcutils_logger

# Jazzy keys severity and throttle state by the first non-internal caller.
# Skip this adapter so each business call site retains its own log context.
# rclpy preserves third-party entries when populating this list lazily.
_logging_adapter_path = str(Path(__file__).resolve())
if _logging_adapter_path not in rcutils_logger._internal_callers:
    rcutils_logger._internal_callers.append(_logging_adapter_path)

_node = None
_executor = None
_thread = None
_hooks = []
_closing = False
ROSInterruptException = KeyboardInterrupt


def init_node(name):
    global _node, _executor, _thread
    if _node is not None:
        return
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Let main's finally/atexit publish disable while DDS is still available.
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    _node = rclpy.create_node(name, automatically_declare_parameters_from_overrides=True)
    _executor = SingleThreadedExecutor()
    _executor.add_node(_node)
    _thread = threading.Thread(target=_spin, daemon=True)
    _thread.start()
    # Downstream simulation entry points parse argparse themselves.
    import sys
    sys.argv[:] = remove_ros_args(sys.argv)


def _spin():
    from rclpy.executors import ExternalShutdownException
    try:
        _executor.spin()
    except ExternalShutdownException:
        pass


def shutdown():
    global _closing
    if _node is None or _closing:
        return
    _closing = True
    try:
        for hook in reversed(_hooks):
            try:
                hook()
            except Exception as error:
                _node.get_logger().error(str(error))
    finally:
        _executor.shutdown(timeout_sec=2.0)
        _thread.join(timeout=2.0)
        _node.destroy_node()
        rclpy.try_shutdown()


atexit.register(shutdown)


def on_shutdown(callback):
    _hooks.append(callback)


def is_shutdown():
    return _closing or not rclpy.ok()


def get_name():
    return _node.get_fully_qualified_name()


def get_param(name, default=None):
    if name.startswith('/'):
        remote, parameter = name.rsplit('/', 1)
        client = _node.create_client(GetParameters, remote + '/get_parameters')
        try:
            if not client.wait_for_service(timeout_sec=1.0):
                raise RuntimeError(f'Parameter service unavailable: {remote}')
            done = threading.Event()
            future = client.call_async(GetParameters.Request(names=[parameter]))
            future.add_done_callback(lambda _: done.set())
            if not done.wait(1.0):
                raise RuntimeError(f'Parameter request timed out: {name}')
            from rclpy.parameter import parameter_value_to_python
            return parameter_value_to_python(future.result().values[0])
        finally:
            _node.destroy_client(client)
    name = name.lstrip('~')
    if not _node.has_parameter(name):
        _node.declare_parameter(name, default)
    value = _node.get_parameter(name).value
    if value is None:
        raise ValueError(f'Required ROS parameter missing: {name}')
    return value


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def now():
    return _node.get_clock().now().to_msg()


def qos(topic, depth=1, latch=False):
    profile = QoSProfile(depth=depth)
    if (latch or topic in ('/aubo_i5/control_status', '/aubo_i5/connection_status')
            or topic.startswith('/surgical_robot/ads_status/')):
        profile.durability = DurabilityPolicy.TRANSIENT_LOCAL
    return profile


class Publisher:
    def __init__(self, topic, message_type, queue_size=1, latch=False):
        self.message_type = message_type
        self.publisher = _node.create_publisher(message_type, topic, qos(topic, queue_size, latch))

    def publish(self, message):
        if isinstance(message, str):
            message = self.message_type(data=message)
        self.publisher.publish(message)


class Subscriber:
    def __init__(self, topic, message_type, callback, queue_size=1, **kwargs):
        self.subscription = _node.create_subscription(message_type, topic, callback, qos(topic, queue_size))

    def unregister(self):
        _node.destroy_subscription(self.subscription)


class Timer:
    def __init__(self, period, callback):
        self.timer = _node.create_timer(period, lambda: callback(None))

    def shutdown(self):
        self.timer.cancel()
        _node.destroy_timer(self.timer)


Duration = float
sleep = time.sleep


class Rate:
    def __init__(self, hz):
        self.period = 1.0 / hz
        self.deadline = time.monotonic()

    def sleep(self):
        self.deadline += self.period
        time.sleep(max(0, self.deadline - time.monotonic()))
        self.deadline = max(self.deadline, time.monotonic() - self.period)


def _log(level, message, args, **kwargs):
    if _node is None:
        import logging
        getattr(logging.getLogger(__name__), level)(message, *args)
        return
    getattr(_node.get_logger(), level)(message % args if args else message, **kwargs)


def loginfo(message, *args):
    _log('info', message, args)


def logwarn(message, *args):
    _log('warning', message, args)


def logerr(message, *args):
    _log('error', message, args)


def logwarn_throttle(period, message, *args):
    _log('warning', message, args, throttle_duration_sec=period)


def loginfo_throttle(period, message, *args):
    _log('info', message, args, throttle_duration_sec=period)


def trace_path():
    if _node is None:
        return None
    return str(Path(get_logging_directory()) / f'hardware_control_trace_{_node.get_name()}.jsonl')


def _endpoint_name(endpoint):
    return endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name


def assert_command_sources(topics):
    """Count DDS endpoints too: duplicate processes may share a node name."""
    for topic in topics:
        publishers = _node.get_publishers_info_by_topic(topic)
        if len(publishers) != 1 or _endpoint_name(publishers[0]) != get_name():
            raise RuntimeError(f'{topic}: missing or competing command publisher')
        subscribers = _node.get_subscriptions_info_by_topic(topic)
        if not any(_endpoint_name(s) == '/aubo_i5_joint_reader' for s in subscribers):
            raise RuntimeError(f'{topic}: expected driver subscriber missing')
    feedback = _node.get_publishers_info_by_topic('/aubo_i5/joint_states')
    if len(feedback) != 1 or _endpoint_name(feedback[0]) != '/aubo_i5_joint_reader':
        raise RuntimeError('AUBO feedback publisher must be unique and named aubo_i5_joint_reader')
