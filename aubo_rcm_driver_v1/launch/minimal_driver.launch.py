from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, EmitEvent
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('aubo_ip', default_value='192.168.0.3'),
        DeclareLaunchArgument('aubo_port', default_value='30004'),
        DeclareLaunchArgument('motion_enabled', default_value='false'),
        DeclareLaunchArgument('feedback_rate', default_value='100.0'),
        DeclareLaunchArgument('servo_rate', default_value='100.0'),
        DeclareLaunchArgument('servo_command_time', default_value='0.01'),
        DeclareLaunchArgument('feedback_timeout', default_value='0.10'),
        DeclareLaunchArgument('command_timeout', default_value='0.08'),
        DeclareLaunchArgument('max_target_lead_rad', default_value='0.025'),
        DeclareLaunchArgument('rpc_timeout_ms', default_value='100'),
        Node(package='aubo_rcm_driver',
             executable='aubo_rcm_driver_node',
             name='aubo_i5_joint_reader',
             output='screen',
             parameters=[{'robot_ip': ParameterValue(LaunchConfiguration('aubo_ip'), value_type=str),
                  'robot_port': ParameterValue(LaunchConfiguration('aubo_port'), value_type=int),
                  'motion_enabled': ParameterValue(LaunchConfiguration('motion_enabled'), value_type=bool),
                  'feedback_rate': ParameterValue(LaunchConfiguration('feedback_rate'), value_type=float),
                  'servo_rate': ParameterValue(LaunchConfiguration('servo_rate'), value_type=float),
                  'servo_command_time': ParameterValue(LaunchConfiguration('servo_command_time'), value_type=float),
                  'feedback_timeout': ParameterValue(LaunchConfiguration('feedback_timeout'), value_type=float),
                  'command_timeout': ParameterValue(LaunchConfiguration('command_timeout'), value_type=float),
                  'max_target_lead_rad': ParameterValue(LaunchConfiguration('max_target_lead_rad'), value_type=float),
                  'rpc_timeout_ms': ParameterValue(LaunchConfiguration('rpc_timeout_ms'), value_type=int)}],
             on_exit=[EmitEvent(event=Shutdown(reason='Required RCM node exited'))]),
    ])
