"""Calibration session: camera + PLC bridge in SHADOW mode (read joints only) + RSP + capture node."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = os.path.join(get_package_share_directory('scara_description'), 'urdf', 'scara_t6.urdf.xacro')
    orbbec = os.path.join(get_package_share_directory('orbbec_camera'), 'launch', 'gemini_ew.launch.py')
    plc = os.path.join(get_package_share_directory('scara_plc_bridge'), 'config', 'plc_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('plc_host', default_value='192.168.1.5'),
        DeclareLaunchArgument('output_file', default_value=os.path.expanduser('~/scara_calibration.yaml')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(orbbec),
                                 launch_arguments={'depth_registration': 'true', 'enable_point_cloud': 'false'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(Command(['xacro ', desc]), value_type=str)}]),
        Node(package='scara_plc_bridge', executable='plc_bridge',
             parameters=[plc, {'plc_host': LaunchConfiguration('plc_host'), 'write_enabled': False}]),
        Node(package='scara_calibration', executable='capture',
             parameters=[{'output_file': LaunchConfiguration('output_file')}]),
    ])
