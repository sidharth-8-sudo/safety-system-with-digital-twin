"""Gazebo Harmonic cell + robot twin (driven by /joint_states) + zones from zones.yaml.

Used by sim.launch.py (with the walking actor and the simulated camera) and optionally by
real.launch.py (twin:=true) as a pure mirror of the real robot.
"""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node


def _spawn_zones(context, *args, **kwargs):
    from scara_gazebo.zones_to_sdf import zones_sdf
    sdf = zones_sdf(os.path.join(share('scara_safety'), 'config', 'zones.yaml'))
    return [Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'scara_cell', '-name', 'safety_zones', '-string', sdf])]


def _stop_gazebo(world):
    """gz_sim.launch.py runs `gz sim` through a shell; Ctrl+C only reaches the shell, so the ruby
    `gz sim` process and the server/gui it spawned survive the launch. Stop exactly that tree."""
    def run(context, *args, **kwargs):
        import os
        import signal
        import time
        procs = {}
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            try:
                with open(f'/proc/{d}/cmdline', 'rb') as f:
                    cmd = f.read().replace(b'\0', b' ').decode(errors='replace')
                with open(f'/proc/{d}/stat') as f:
                    ppid = int(f.read().rsplit(')', 1)[1].split()[1])
            except OSError:
                continue
            procs[int(d)] = (ppid, cmd)
        tree = [p for p, (_, cmd) in procs.items() if 'gz sim' in cmd and world in cmd]
        for p in tree:                                      # add all descendants (server, gui)
            tree += [c for c, (pp, _) in procs.items() if pp == p and c not in tree]
        for sig, wait in ((signal.SIGINT, 5.0), (signal.SIGKILL, 0.0)):
            alive = []
            for p in tree:
                try:
                    os.kill(p, sig)
                    alive.append(p)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + wait
            while alive and time.monotonic() < deadline:
                alive = [p for p in alive if os.path.exists(f'/proc/{p}')]
                time.sleep(0.2)
            tree = alive
            if not tree:
                break
        return []
    return run


def generate_launch_description():
    world = os.path.join(share('scara_gazebo'), 'worlds', 'scara_cell.sdf')
    cfg_dir = os.path.join(share('scara_gazebo'), 'config')
    # sim_camera:=false when the REAL camera is running: the simulated camera must not
    # publish onto the same /camera/* topics as the Orbbec driver.
    bridge_cfg = PythonExpression([f"'{cfg_dir}/gz_bridge.yaml' if '", LC('sim_camera'),
                                   f"' == 'true' else '{cfg_dir}/gz_bridge_twin.yaml'"])
    ust = {'use_sim_time': LC('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('with_actor', default_value='true'),
        DeclareLaunchArgument('sim_camera', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r {world}'}.items()),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_stop_gazebo(world))])),
        # The robot is spawned from /robot_description, published by the main robot_state_publisher
        # with sim:=true (adds the gz_ros2_control tags; harmless for RViz). gz_ros2_control reads the
        # same description from the node named robot_state_publisher.
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'scara_cell', '-name', 'scara_t6', '-topic', '/robot_description']),
        OpaqueFunction(function=_spawn_zones),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge_cfg}, ust],
             arguments=['/world/scara_cell/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
        Node(package='controller_manager', executable='spawner',
             arguments=['twin_position_controller', 'twin_joint_state_broadcaster'], parameters=[ust]),
        Node(package='scara_gazebo', executable='twin_node', parameters=[ust]),
    ])
