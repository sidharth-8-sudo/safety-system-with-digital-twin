"""CELL PREVIEW: live Gemini EW + SCARA URDF + safety zones in RViz2 (and optionally Gazebo).

Use this before the PLC link is ready. The robot's joint positions come from a slider window
(joint_source:=gui). When the PLC is connected, switch to joint_source:=plc and the same view
becomes a live digital twin of the real robot (PLC bridge in READ-ONLY shadow mode).

  ros2 launch scara_bringup cell_preview.launch.py                      # RViz only, sliders
  ros2 launch scara_bringup cell_preview.launch.py gazebo:=true         # + Gazebo twin
  ros2 launch scara_bringup cell_preview.launch.py joint_source:=plc plc_host:=192.168.1.5 gazebo:=true

Nothing here ever writes to the PLC (write_enabled is forced to false).
"""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro = os.path.join(share('scara_description'), 'urdf', 'scara_t6.urdf.xacro')
    # sim:=true only adds the gz_ros2_control tags Gazebo needs; RViz ignores them.
    desc = ParameterValue(Command(['xacro ', xacro, ' use_meshes:=', LC('use_meshes'),
                                   ' sim:=', LC('gazebo')]), value_type=str)
    zones = os.path.join(share('scara_safety'), 'config', 'zones.yaml')
    perc = os.path.join(share('scara_perception'), 'config', 'perception.yaml')
    plc = os.path.join(share('scara_plc_bridge'), 'config', 'plc_bridge.yaml')
    rviz = os.path.join(share('scara_description'), 'rviz', 'safety.rviz')
    orbbec = os.path.join(share('orbbec_camera'), 'launch', 'gemini_ew.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('joint_source', default_value='gui',
                              description='gui = slider window, plc = live robot position via PLC (read-only)'),
        DeclareLaunchArgument('plc_host', default_value='192.168.1.5'),
        DeclareLaunchArgument('gazebo', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('detect_people', default_value='true',
                              description='YOLO person detector (needs ultralytics)'),
        DeclareLaunchArgument('device', default_value='cpu'),
        DeclareLaunchArgument('use_meshes', default_value='false'),
        DeclareLaunchArgument('calibration_file',
                              default_value=os.path.join(share('scara_calibration'), 'config', 'calibration.yaml')),

        # 1. real camera (same settings as real.launch.py)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(orbbec), launch_arguments={
            'camera_name': 'camera', 'depth_registration': 'true', 'align_mode': 'HW',
            'enable_point_cloud': 'true', 'enable_ir': 'false',
            'depth_width': '640', 'depth_height': '400', 'depth_fps': '10',
            'color_width': '640', 'color_height': '480', 'color_fps': '10', 'color_format': 'MJPG',
        }.items(), condition=IfCondition(LC('camera'))),

        # 2. robot model; camera placed relative to the robot by the calibration file
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc}]),
        Node(package='scara_calibration', executable='publish_extrinsics',
             parameters=[{'calibration_file': LC('calibration_file')}]),

        # 3. where the robot is: sliders now, real robot later
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=LaunchConfigurationEquals('joint_source', 'gui')),
        Node(package='scara_plc_bridge', executable='plc_bridge', name='plc_bridge',
             parameters=[plc, {'plc_host': LC('plc_host'), 'write_enabled': False}],
             condition=LaunchConfigurationEquals('joint_source', 'plc')),

        # 4. perception + zone evaluation (publishes the zone markers RViz draws)
        Node(package='scara_perception', executable='person_detector', name='person_detector',
             parameters=[perc, {'device': LC('device')}], condition=IfCondition(LC('detect_people'))),
        Node(package='scara_perception', executable='depth_intrusion', name='depth_intrusion',
             parameters=[perc, {'background_file': os.path.expanduser('~/scara_background.npy')}],
             condition=IfCondition(LC('camera'))),
        Node(package='scara_safety', executable='zone_monitor', parameters=[{'zones_file': zones}]),

        # 5. visualisation
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('scara_bringup'), 'launch', 'viz_cloud.launch.py')),   # smooth cloud for RViz
                                 condition=IfCondition(LC('camera'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('scara_bringup'), 'launch', 'gazebo_twin.launch.py')),
            launch_arguments={'with_actor': 'false', 'use_sim_time': 'false', 'sim_camera': 'false'}.items(),
            condition=IfCondition(LC('gazebo'))),
    ])
