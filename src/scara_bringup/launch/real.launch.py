"""REAL cell: Orbbec Gemini EW + perception + zone monitor + PLC bridge + RViz2 (+ optional Gazebo twin).

  ros2 launch scara_bringup real.launch.py plc_host:=192.168.1.5 calibration_file:=$HOME/scara_calibration.yaml
  Arguments:  plc_write:=true   -> closed loop: write the safety request to the PLC (default false = shadow mode, read only)
              twin:=true        -> also start the Gazebo mirror of the real robot
"""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro = os.path.join(share('scara_description'), 'urdf', 'scara_t6.urdf.xacro')
    desc = ParameterValue(Command(['xacro ', xacro, ' use_meshes:=', LC('use_meshes'), ' sim:=', LC('twin')]), value_type=str)
    zones = os.path.join(share('scara_safety'), 'config', 'zones.yaml')
    perc = os.path.join(share('scara_perception'), 'config', 'perception.yaml')
    plc = os.path.join(share('scara_plc_bridge'), 'config', 'plc_bridge.yaml')
    rviz = os.path.join(share('scara_description'), 'rviz', 'safety.rviz')
    orbbec = os.path.join(share('orbbec_camera'), 'launch', 'gemini_ew.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('plc_host', default_value='192.168.1.5'),
        DeclareLaunchArgument('plc_write', default_value='false'),
        DeclareLaunchArgument('calibration_file',
                              default_value=os.path.join(share('scara_calibration'), 'config', 'calibration.yaml')),
        DeclareLaunchArgument('use_meshes', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('twin', default_value='false'),
        DeclareLaunchArgument('device', default_value='cpu'),

        # 1. camera driver (OrbbecSDK_ROS2, main/v1 branch). Depth registered to colour by hardware.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(orbbec), launch_arguments={
            'camera_name': 'camera', 'depth_registration': 'true', 'align_mode': 'HW',
            'enable_point_cloud': 'true', 'enable_ir': 'false',
            # Driver defaults for the Gemini EW (known-good). The driver prints the supported profile
            # list at start-up; raise fps to 15/30 only if that list (and USB 2.0 bandwidth) allows it.
            'depth_width': '640', 'depth_height': '400', 'depth_fps': '10',
            'color_width': '640', 'color_height': '480', 'color_fps': '10', 'color_format': 'MJPG',
        }.items()),
        # 2. robot model + calibrated camera pose
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc}]),
        Node(package='scara_calibration', executable='publish_extrinsics',
             parameters=[{'calibration_file': LC('calibration_file')}]),
        # 3. perception
        Node(package='scara_perception', executable='person_detector', name='person_detector',
             parameters=[perc, {'device': LC('device')}]),
        Node(package='scara_perception', executable='depth_intrusion', name='depth_intrusion',
             parameters=[perc, {'background_file': os.path.expanduser('~/scara_background.npy')}]),
        # 4. safety decision
        Node(package='scara_safety', executable='zone_monitor', parameters=[{'zones_file': zones}]),
        # 5. PLC link (the only node that talks to the PLC)
        Node(package='scara_plc_bridge', executable='plc_bridge', name='plc_bridge',
             parameters=[plc, {'plc_host': LC('plc_host'), 'write_enabled': LC('plc_write')}]),
        # 6. visualisation
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz], condition=IfCondition(LC('rviz'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('scara_bringup'), 'launch', 'viz_cloud.launch.py')),   # smooth cloud for RViz
                                 condition=IfCondition(LC('rviz'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('scara_bringup'), 'launch', 'gazebo_twin.launch.py')),
            launch_arguments={'with_actor': 'false', 'use_sim_time': 'false', 'sim_camera': 'false'}.items(),
            condition=IfCondition(LC('twin'))),
    ])
