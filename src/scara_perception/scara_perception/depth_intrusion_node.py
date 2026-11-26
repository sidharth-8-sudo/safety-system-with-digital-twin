"""Depth intrusion detector: point cloud -> non-background, non-robot clusters as 'object' detections.

  /camera/depth/points  sensor_msgs/PointCloud2  -> /perception/objects  scara_safety_msgs/PersonArray
  /joint_states  (robot self-filter)
  ~/learn_background  std_srvs/Trigger   (call with the cell EMPTY of people; robot may be parked)
"""
import os
# One BLAS/OpenMP thread: each frame is ~25 ms of small array work, and the default thread pool spun all
# cores (757 % CPU) between frames, starving the camera driver and the person detector (colour at 3 Hz,
# perception-stale FAULTs). Must be set before numpy is imported.
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, JointState
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from scara_safety.kinematics import ScaraGeometry
from scara_safety_msgs.msg import PersonArray, PersonDetection
from .geometry import transform_to_matrix, apply_T, person_statistics
from .intrusion import crop, self_filter, BackgroundModel, foreground_clusters


class DepthIntrusion(Node):
    def __init__(self):
        super().__init__('depth_intrusion')
        p = self.declare_parameters('', [
            ('target_frame', 'base_link'), ('monitor_radius_m', 2.4), ('z_min_m', 0.10), ('z_max_m', 2.2),
            ('voxel_m', 0.08), ('min_cluster_points', 40), ('self_filter_margin_m', 0.12),
            ('background_frames', 30), ('background_file', ''), ('depth_scale', 1.0),
            ('self_filter_top_m', 0.0), ('self_filter_hose_margin_m', 0.0),
            ('L1', 0.325), ('L2', 0.275), ('h_j1', 0.2095), ('h_j2', 0.065), ('shaft_len', 0.189)])
        self.P = {x.name: x.value for x in p}
        self.g = ScaraGeometry(self.P['L1'], self.P['L2'], self.P['h_j1'], self.P['h_j2'], self.P['shaft_len'])
        self.bg = BackgroundModel(self.P['voxel_m'])
        self.learning = 0
        if self.P['background_file']:
            try:
                self.bg.load(self.P['background_file'])
                self.get_logger().info(f'loaded background ({len(self.bg.static)} voxels)')
            except OSError:
                self.get_logger().warn('no background file yet - call ~/learn_background with the cell empty')
        self.q = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        TransformListener(self.tf_buffer, self)
        self.create_subscription(PointCloud2, '/camera/depth/points', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_service(Trigger, '~/learn_background', self.on_learn)
        self.pub = self.create_publisher(PersonArray, '/perception/objects', 5)

    def on_joints(self, m):
        try:
            self.q = [m.position[m.name.index(n)] for n in ('joint1', 'joint2', 'joint3', 'joint4')]
        except ValueError:
            pass

    def on_learn(self, _req, res):
        self.bg = BackgroundModel(self.P['voxel_m'])
        self.learning = int(self.P['background_frames'])
        res.success, res.message = True, f'learning background over {self.learning} frames'
        return res

    def on_cloud(self, msg: PointCloud2):
        t0 = time.monotonic()
        out = PersonArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.P['target_frame']
        try:
            tf = self.tf_buffer.lookup_transform(self.P['target_frame'], msg.header.frame_id,
                                                 Time.from_msg(msg.header.stamp), timeout=Duration(seconds=0.05))
        except Exception as e:  # noqa: BLE001
            out.perception_valid = False
            self.pub.publish(out)
            self.get_logger().warn(f'TF missing: {e}', throttle_duration_sec=2.0)
            return
        raw = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        # cloud is in the camera optical frame: scaling the points scales the depth along each pixel ray
        pts = apply_T(transform_to_matrix(tf.transform), raw.astype(np.float64) * self.P['depth_scale'])
        pts = crop(pts, self.P['monitor_radius_m'], self.P['z_min_m'], self.P['z_max_m'])
        pts = self_filter(pts, self.q, self.g, self.P['self_filter_margin_m'],
                          self.P['self_filter_top_m'] or None, self.P['self_filter_hose_margin_m'])

        if self.learning > 0:
            self.bg.add(pts)
            self.learning -= 1
            if self.learning == 0:
                n = self.bg.finalize()
                if self.P['background_file']:
                    self.bg.save(self.P['background_file'])
                self.get_logger().info(f'background learned: {n} voxels')
            out.perception_valid = False          # not monitoring while learning
            self.pub.publish(out)
            return

        out.perception_valid = True
        out.valid_depth_ratio = float(len(raw)) / max(1, msg.width * msg.height)
        for c in foreground_clusters(pts, self.P['voxel_m'], self.bg.static, self.P['min_cluster_points']):
            cen, closest, radius = person_statistics(c, closest_percentile=2.0)
            d = PersonDetection()
            d.header = out.header
            d.label, d.source, d.confidence, d.track_id = 'object', 'depth_intrusion', 1.0, -1
            d.centroid.x, d.centroid.y, d.centroid.z = map(float, cen)
            d.closest_point.x, d.closest_point.y, d.closest_point.z = map(float, closest)
            d.horizontal_radius = 0.0      # closest point already is the object's edge
            d.num_points = int(len(c))
            out.detections.append(d)
        out.processing_latency_s = float(time.monotonic() - t0)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DepthIntrusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
