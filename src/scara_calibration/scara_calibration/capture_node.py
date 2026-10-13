"""Calibration capture: ArUco marker on the robot tool, seen by the camera, positioned by the robot.

Procedure (see doc section 9):
  1. Fix a flat ArUco marker (e.g. DICT_4X4_50 id 0, 80 mm) on the tool flange, centred on the J4 axis,
     facing the camera. Measure its offset from tool0 (marker_offset_tool, metres, tool frame).
  2. Run the camera + plc_bridge (shadow mode is enough: joint_states only) + this node.
  3. Jog the robot (Epson pendant / existing program, at low speed) to >= 8 poses spread over
     the WHOLE workspace and over J3 height. At each pose, robot stationary:
        ros2 service call /calibration_capture/capture std_srvs/srv/Trigger
  4. ros2 service call /calibration_capture/solve std_srvs/srv/Trigger
     -> writes calibration.yaml (base_link -> camera_link) and prints RMS + leave-one-out error.

Robot-side point: by default from forward kinematics of the PLC joint values. If you can read
the Epson Cartesian position (RealPos X,Y,Z) directly, set use_manual_tcp:=true and before each
capture:  ros2 param set /calibration_capture manual_tcp_xyz "[0.412, 0.105, 0.230]"   (metres)
"""
import time
import numpy as np
import rclpy
import yaml
import cv2
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_srvs.srv import Trigger
from message_filters import Subscriber, ApproximateTimeSynchronizer
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener

from scara_safety.kinematics import ScaraGeometry, tool_pose
from scara_perception.geometry import depth_to_meters, deproject, transform_to_matrix
from .kabsch import kabsch, leave_one_out, matrix_to_quat


def detect_aruco(gray, dict_name, marker_id):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    if hasattr(cv2.aruco, 'ArucoDetector'):                       # OpenCV >= 4.7
        corners, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
    else:                                                           # OpenCV 4.6 (Ubuntu 24.04 apt)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=cv2.aruco.DetectorParameters_create())
    if ids is None:
        return None
    for c, i in zip(corners, ids.flatten()):
        if int(i) == marker_id:
            return c.reshape(4, 2)
    return None


class Capture(Node):
    def __init__(self):
        super().__init__('calibration_capture')
        p = self.declare_parameters('', [
            ('aruco_dict', 'DICT_4X4_50'), ('marker_id', 0), ('marker_offset_tool', [0.0, 0.0, 0.0]),
            ('use_manual_tcp', False), ('manual_tcp_xyz', [0.0, 0.0, 0.0]),
            ('camera_link_frame', 'camera_link'), ('output_file', 'calibration.yaml'),
            ('L1', 0.325), ('L2', 0.275), ('h_j1', 0.2095), ('h_j2', 0.065), ('shaft_len', 0.189)])
        self.P = {x.name: x.value for x in p}
        self.g = ScaraGeometry(self.P['L1'], self.P['L2'], self.P['h_j1'], self.P['h_j2'], self.P['shaft_len'])
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        TransformListener(self.tf_buffer, self)
        subs = [Subscriber(self, Image, '/camera/color/image_raw', qos_profile=qos_profile_sensor_data),
                Subscriber(self, Image, '/camera/depth/image_raw', qos_profile=qos_profile_sensor_data),
                Subscriber(self, CameraInfo, '/camera/depth/camera_info', qos_profile=qos_profile_sensor_data)]
        self.sync = ApproximateTimeSynchronizer(subs, 5, 0.06)   # > half the depth period at 10 fps
        self.sync.registerCallback(self.on_frames)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_service(Trigger, '~/capture', self.on_capture)
        self.create_service(Trigger, '~/solve', self.on_solve)
        self.marker = None      # (p_cam, optical_frame, monotonic time)
        self.q_hist = []
        self.pairs_cam, self.pairs_base = [], []

    def on_joints(self, m):
        try:
            q = [m.position[m.name.index(n)] for n in ('joint1', 'joint2', 'joint3', 'joint4')]
        except ValueError:
            return
        self.q_hist = (self.q_hist + [(time.monotonic(), q)])[-20:]

    def on_frames(self, color, depth_msg, info):
        gray = cv2.cvtColor(self.bridge.imgmsg_to_cv2(color, 'bgr8'), cv2.COLOR_BGR2GRAY)
        c = detect_aruco(gray, self.P['aruco_dict'], self.P['marker_id'])
        if c is None:
            return
        depth = depth_to_meters(self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough'), depth_msg.encoding)
        sx, sy = depth.shape[1] / gray.shape[1], depth.shape[0] / gray.shape[0]
        u, v = c.mean(0)
        u, v = u * sx, v * sy
        half = max(2, int(0.25 * np.linalg.norm(c[0] - c[2]) * sx))   # inner part of the marker only
        win = depth[int(v) - half:int(v) + half + 1, int(u) - half:int(u) + half + 1]
        z = win[(win > 0.2) & (win < 5.0)]
        if z.size < 5:
            return
        p = deproject(np.array([u]), np.array([v]), np.array([np.median(z)], dtype=np.float32), info.k)[0]
        self.marker = (p, depth_msg.header.frame_id, time.monotonic())

    def _robot_still(self):
        recent = [q for t, q in self.q_hist if time.monotonic() - t < 0.5]
        if len(recent) < 3:
            return False
        a = np.array(recent)
        return np.all(a.max(0) - a.min(0) < [1e-3, 1e-3, 1e-4, 1e-2])

    def on_capture(self, _req, res):
        if self.marker is None or time.monotonic() - self.marker[2] > 0.3:
            res.success, res.message = False, 'marker not visible (or no depth on it)'
            return res
        if self.P['use_manual_tcp']:
            p_base = np.array(self.get_parameter('manual_tcp_xyz').value, float)
        else:
            if not self._robot_still():
                res.success, res.message = False, 'robot not stationary / no joint_states'
                return res
            p_base, _ = tool_pose(self.q_hist[-1][1], self.g, self.P['marker_offset_tool'])
        self.pairs_cam.append(self.marker[0].tolist())
        self.pairs_base.append(list(map(float, p_base)))
        self.optical_frame = self.marker[1]
        res.success = True
        res.message = f'pair {len(self.pairs_cam)}: cam={np.round(self.marker[0], 4)} base={np.round(p_base, 4)}'
        self.get_logger().info(res.message)
        return res

    def on_solve(self, _req, res):
        n = len(self.pairs_cam)
        if n < 6:
            res.success, res.message = False, f'only {n} pairs - capture at least 6 (8-15 recommended)'
            return res
        T_base_opt, resid = kabsch(np.array(self.pairs_cam), np.array(self.pairs_base))
        loo = leave_one_out(self.pairs_cam, self.pairs_base)
        try:   # driver publishes camera_link -> optical frame; we want base_link -> camera_link
            tf = self.tf_buffer.lookup_transform(self.P['camera_link_frame'], self.optical_frame, Time(),
                                                 timeout=Duration(seconds=1.0))
            T_link_opt = transform_to_matrix(tf.transform)
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, f'cannot look up camera_link->optical TF: {e}'
            return res
        T = T_base_opt @ np.linalg.inv(T_link_opt)
        out = {'parent_frame': 'base_link', 'child_frame': self.P['camera_link_frame'],
               'translation': [float(v) for v in T[:3, 3]],
               'rotation_xyzw': [float(v) for v in matrix_to_quat(T[:3, :3])],
               'rms_error_mm': float(np.sqrt(np.mean(resid ** 2)) * 1000),
               'loo_error_mm': float(np.sqrt(np.mean(loo ** 2)) * 1000),
               'max_residual_mm': float(resid.max() * 1000), 'num_points': n,
               'pairs_cam': self.pairs_cam, 'pairs_base': self.pairs_base}
        with open(self.P['output_file'], 'w') as f:
            yaml.safe_dump(out, f, sort_keys=False)
        res.success = True
        res.message = (f"saved {self.P['output_file']}: RMS {out['rms_error_mm']:.1f} mm, "
                       f"leave-one-out {out['loo_error_mm']:.1f} mm, worst {out['max_residual_mm']:.1f} mm")
        self.get_logger().info(res.message)
        return res


def main():
    rclpy.init()
    node = Capture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
