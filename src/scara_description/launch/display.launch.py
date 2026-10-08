"""Stage-0 check: show the URDF in RViz2 with slider GUI (no hardware)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('scara_description')
    xacro_file = os.path.join(share, 'urdf', 'scara_t6.urdf.xacro')
    use_meshes = LaunchConfiguration('use_meshes')
    desc = ParameterValue(Command(['xacro ', xacro_file, ' use_meshes:=', use_meshes]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('use_meshes', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'safety.rviz')]),
    ])
