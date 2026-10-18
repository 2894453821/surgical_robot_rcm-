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
        DeclareLaunchArgument('aubo_publish_rate', default_value='100.0'),
        DeclareLaunchArgument('servo_command_time', default_value='0.01'),
        DeclareLaunchArgument('rcm_reference_extension_m', default_value='0.02'),
        DeclareLaunchArgument('hardware_target_lead_scale', default_value='1.0'),
        DeclareLaunchArgument('hardware_target_ramp_enabled', default_value='true'),
        DeclareLaunchArgument('rcm_debug', default_value='true'),
        DeclareLaunchArgument('control_config', default_value=[FindPackageShare('dual_arm_rcm'), '/config/omega7_hardware_migration.json']),
        DeclareLaunchArgument('wait_timeout_s', default_value='600.0'),
        DeclareLaunchArgument('auto_return_max_speed_rad_s', default_value='0.03490658503988659'),
        DeclareLaunchArgument('auto_return_tolerance_rad', default_value='0.008726646259971648'),
        DeclareLaunchArgument('omega7_dhd_library', default_value='/home/internuc/test/src/surgical_robot_master/lib/libdhd.so.3.14.0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource([FindPackageShare('dual_arm_rcm'), '/launch/pose_gated_shadow.launch.py']), launch_arguments={'aubo_ip': LaunchConfiguration('aubo_ip'),
                  'aubo_port': LaunchConfiguration('aubo_port'),
                  'aubo_publish_rate': LaunchConfiguration('aubo_publish_rate'),
                  'servo_command_time': LaunchConfiguration('servo_command_time'),
                  'rcm_reference_extension_m': LaunchConfiguration('rcm_reference_extension_m'),
                  'hardware_target_lead_scale': LaunchConfiguration('hardware_target_lead_scale'),
                  'hardware_target_ramp_enabled': LaunchConfiguration('hardware_target_ramp_enabled'),
                  'preflight_only': 'false',
                  'rcm_debug': LaunchConfiguration('rcm_debug'),
                  'control_config': LaunchConfiguration('control_config'),
                  'wait_timeout_s': LaunchConfiguration('wait_timeout_s'),
                  'simulation_side': 'right',
                  'hardware_motion_enabled': 'true',
                  'auto_return_max_speed_rad_s': LaunchConfiguration('auto_return_max_speed_rad_s'),
                  'auto_return_tolerance_rad': LaunchConfiguration('auto_return_tolerance_rad'), 'omega7_dhd_library': LaunchConfiguration('omega7_dhd_library')}.items()),
    ])
