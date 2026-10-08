"""Publish the calibrated base_link -> camera_link transform as a static TF (from calibration.yaml)."""
import rclpy
import yaml
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class PublishExtrinsics(Node):
    def __init__(self):
        super().__init__('camera_extrinsics')
        path = self.declare_parameter('calibration_file', '').value
        with open(path) as f:
            c = yaml.safe_load(f)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = c['parent_frame'], c['child_frame']
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = c['translation']
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = c['rotation_xyzw']
        self.br = StaticTransformBroadcaster(self)
        self.br.sendTransform(t)
        rms = c.get('rms_error_mm', -1)
        if rms is None or rms < 0:
            self.get_logger().warn('calibration.yaml holds NOMINAL values - run the calibration procedure')
        else:
            self.get_logger().info(f"camera extrinsics loaded: RMS {rms:.1f} mm over {c.get('num_points')} points")


def main():
    rclpy.init()
    n = PublishExtrinsics()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
