"""Local DDS integration: no vendor SDK, robot, GUI, or command topics."""
import threading
import time
import unittest

import rclpy
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from unittest.mock import Mock, patch

import surgical_rcm_runtime as ros


class TransportTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        ros.init_node('rcm_transport_test')
        cls.peer = rclpy.create_node('rcm_parameter_peer')
        cls.peer.declare_parameter('capability', True)
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.peer)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.thread.join(timeout=2)
        cls.peer.destroy_node()
        ros.shutdown()

    def test_parameter_service_and_typed_local_defaults(self):
        self.assertIs(ros.get_param('~enabled', False), False)
        self.assertEqual(ros.get_param('~joints', ['one', 'two']), ['one', 'two'])
        self.assertIs(ros.get_param('/rcm_parameter_peer/capability', False), True)

    def test_durable_status_reaches_late_subscriber(self):
        topic = '/rcm_test/status'
        publisher = ros.Publisher(topic, String, latch=True)
        publisher.publish('READY')
        received = threading.Event()
        messages = []
        profile = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        def callback(message):
            messages.append(message.data)
            received.set()
        subscription = self.peer.create_subscription(String, topic, callback, profile)
        try:
            self.assertTrue(received.wait(3), 'transient-local sample not delivered')
            self.assertEqual(messages[-1], 'READY')
        finally:
            self.peer.destroy_subscription(subscription)

    def test_subscription_runs_while_main_loop_blocks(self):
        received = threading.Event()
        subscription = ros.Subscriber('/rcm_test/scene', String, lambda msg: received.set())
        publisher = self.peer.create_publisher(String, '/rcm_test/scene', 1)
        try:
            deadline = time.monotonic() + 3
            while not received.is_set() and time.monotonic() < deadline:
                publisher.publish(String(data='scene'))
                received.wait(.02)
            self.assertTrue(received.is_set())
        finally:
            subscription.unregister()
            self.peer.destroy_publisher(publisher)

    def test_same_name_duplicate_endpoints_fail_closed(self):
        endpoint = Mock(node_namespace='/', node_name='rcm_transport_test')
        node = Mock()
        node.get_fully_qualified_name.return_value = '/rcm_transport_test'
        node.get_publishers_info_by_topic.return_value = [endpoint, endpoint]
        with patch.object(ros, '_node', node), self.assertRaisesRegex(RuntimeError, 'competing'):
            ros.assert_command_sources(['/rcm_test/target'])

    def test_logging_preserves_call_sites_and_independent_throttles(self):
        from rclpy.impl import rcutils_logger

        # Exercise the real logger's filter contexts, replacing only its output.
        with patch.object(rcutils_logger._rclpy, 'rclpy_logging_rcutils_log') as emit:
            ros.loginfo('ordinary %s', 'info')
            ros.logwarn('ordinary warning')
            ros.logerr('ordinary error')
            for index in range(2):
                ros.loginfo_throttle(60.0, 'first %d', index)
                ros.loginfo_throttle(30.0, 'second %d', index)
                ros.logwarn_throttle(60.0, 'warning %d', index)

        self.assertEqual([call.args[2] for call in emit.call_args_list], [
            'ordinary info', 'ordinary warning', 'ordinary error',
            'first 0', 'second 0', 'warning 0',
        ])
        self.assertTrue(all(call.args[4] == __file__ for call in emit.call_args_list))
