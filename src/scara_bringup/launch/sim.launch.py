"""FULL SIMULATION - no hardware needed. Exercises the identical pipeline:

  Gazebo RGB-D camera + walking actor -> person_detector / depth_intrusion -> zone_monitor
  -> plc_bridge -> MOCK PLC (Modbus TCP 127.0.0.1:5020, same register map + watchdog logic)
  -> simulated robot slows/stops -> /joint_states -> RViz2 + Gazebo twin

  ros2 launch scara_bringup sim.launch.py
"""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration as LC
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro = os.path.join(share('scara_description'), 'urdf', 'scara_t6.urdf.xacro')
    desc = ParameterValue(Command(['xacro ', xacro, ' sim:=true']), value_type=str)
    zones = os.path.join(share('scara_safety'), 'config', 'zones.yaml')
    perc = os.path.join(share('scara_perception'), 'config', 'perception.yaml')
    calib = os.path.join(share('scara_calibration'), 'config', 'calibration.yaml')   # nominal = sim pose
    rviz = os.path.join(share('scara_description'), 'rviz', 'safety.rviz')
    ust = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='cpu'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('scara_bringup'), 'launch', 'gazebo_twin.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        # mock PLC (plain Python Modbus server, same logic as plc/FB_RosSafetyLink.st)
        # started directly (not via `ros2 run`, which does not pass Ctrl+C on and left it running)
        ExecuteProcess(cmd=[os.path.join(get_package_prefix('scara_plc_bridge'), 'lib', 'scara_plc_bridge', 'mock_plc'),
                            '--port', '5020'], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc}, ust]),
        Node(package='scara_calibration', executable='publish_extrinsics',
             parameters=[{'calibration_file': calib}, ust]),
        # In the real system the Orbbec driver publishes camera_link -> optical frames; here we do it.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'camera_link', '--child-frame-id', 'camera_color_optical_frame',
                        '--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963']),
        # depth image -> point cloud (Gazebo's own cloud uses a non-optical frame convention)
        ComposableNodeContainer(
            name='depth_proc', namespace='', package='rclcpp_components', executable='component_container',
            composable_node_descriptions=[ComposableNode(
                package='depth_image_proc', plugin='depth_image_proc::PointCloudXyzNode', name='cloud_xyz',
                remappings=[('image_rect', '/camera/depth/image_raw'), ('camera_info', '/camera/depth/camera_info'),
                            ('points', '/camera/depth/points')],
                parameters=[ust])]),
        Node(package='scara_perception', executable='person_detector', name='person_detector',
             parameters=[perc, ust, {'device': LC('device'), 'depth_scale': 1.0}]),   # Gazebo depth is exact
        Node(package='scara_perception', executable='depth_intrusion', name='depth_intrusion',
             parameters=[perc, ust, {'depth_scale': 1.0}]),
        Node(package='scara_safety', executable='zone_monitor', parameters=[{'zones_file': zones}, ust]),
        Node(package='scara_plc_bridge', executable='plc_bridge', name='plc_bridge',
             parameters=[{'plc_host': '127.0.0.1', 'plc_port': 5020}, ust]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz], parameters=[ust]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('scara_bringup'), 'launch', 'viz_cloud.launch.py')),   # smooth cloud for RViz
                                 launch_arguments={'use_sim_time': 'true'}.items()),
    ])
