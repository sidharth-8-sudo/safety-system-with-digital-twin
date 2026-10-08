"""Digital-twin relay for Gazebo (visualisation only, never feeds back into the real system).

  /joint_states (REAL robot via PLC bridge, or mock PLC)  -> /twin_position_controller/commands
  /perception/persons (detected people)                   -> pose of the 'detected_person' marker model
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from scara_safety_msgs.msg import PersonArray

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


class Twin(Node):
    def __init__(self):
        super().__init__('gazebo_twin')
        self.world = self.declare_parameter('world_name', 'scara_cell').value
        self.pub = self.create_publisher(Float64MultiArray, '/twin_position_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(PersonArray, '/perception/persons', self.on_persons, 5)
        self.cli = None
        try:
            from ros_gz_interfaces.srv import SetEntityPose
            self.SetEntityPose = SetEntityPose
            self.cli = self.create_client(SetEntityPose, f'/world/{self.world}/set_pose')
        except ImportError:
            self.get_logger().warn('ros_gz_interfaces SetEntityPose not available - person marker disabled')
        self._busy = False

    def on_js(self, m):
        try:
            q = [m.position[m.name.index(n)] for n in JOINTS]
        except ValueError:
            return
        self.pub.publish(Float64MultiArray(data=q))

    def on_persons(self, msg):
        if self.cli is None or self._busy or not self.cli.service_is_ready():
            return
        req = self.SetEntityPose.Request()
        req.entity.name = 'detected_person'
        req.entity.type = type(req.entity).MODEL
        if msg.detections:
            d = msg.detections[0]
            req.pose.position.x, req.pose.position.y = d.centroid.x, d.centroid.y
        else:
            req.pose.position.x, req.pose.position.y = 50.0, 50.0   # park out of sight
        req.pose.position.z = 0.9
        req.pose.orientation.w = 1.0
        self._busy = True
        self.cli.call_async(req).add_done_callback(lambda _f: setattr(self, '_busy', False))


def main():
    rclpy.init()
    n = Twin()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
