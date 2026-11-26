"""Lighter point cloud for RViz only: /camera/depth/image_raw -> half-size depth (nearest neighbour) ->
/camera/depth/points_viz (~77k instead of ~211k points, ~9 Hz in RViz instead of 4-6 Hz with gaps).

Included by cell_preview, real and sim launches (safety.rviz displays /camera/depth/points_viz). Perception does not use
this cloud, so it changes nothing in detection or the zones. Standalone:
  ros2 launch scara_bringup viz_cloud.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ust = {'use_sim_time': ParameterValue(LC('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        ComposableNodeContainer(
            name='viz_cloud_container', namespace='', package='rclcpp_components', executable='component_container',
            output='screen', parameters=[ust],
            composable_node_descriptions=[
                ComposableNode(package='image_proc', plugin='image_proc::ResizeNode', name='viz_depth_resize',
                               parameters=[ust, {'use_scale': True, 'scale_width': 0.5, 'scale_height': 0.5,
                                                 'interpolation': 0}],
                               remappings=[('image/image_raw', '/camera/depth/image_raw'),
                                           ('image/camera_info', '/camera/depth/camera_info'),
                                           ('resize/image_raw', '/camera/depth_viz/image_raw'),
                                           ('resize/camera_info', '/camera/depth_viz/camera_info')],
                               extra_arguments=[{'use_intra_process_comms': True}]),
                ComposableNode(package='depth_image_proc', plugin='depth_image_proc::PointCloudXyzNode',
                               name='viz_points', parameters=[ust],
                               remappings=[('image_rect', '/camera/depth_viz/image_raw'),
                                           ('camera_info', '/camera/depth_viz/camera_info'),
                                           ('points', '/camera/depth/points_viz')],
                               extra_arguments=[{'use_intra_process_comms': True}]),
            ]),
    ])
