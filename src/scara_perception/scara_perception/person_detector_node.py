"""Person detector: RGB (YOLO) + depth aligned to RGB -> 3D person positions in base_link.

Inputs (OrbbecSDK_ROS2 with depth_registration:=true, or the Gazebo RGB-D bridge)
  /camera/color/image_raw    sensor_msgs/Image (rgb8 / bgr8)
  /camera/depth/image_raw    sensor_msgs/Image (16UC1 mm, registered to colour)  | 32FC1 m in Gazebo
  /camera/depth/camera_info  sensor_msgs/CameraInfo (intrinsics of the REGISTERED depth image)
Outputs
  /perception/persons        scara_safety_msgs/PersonArray (EVERY frame, empty if nobody)
  /perception/debug_image    sensor_msgs/Image

Pipeline per frame
  1. YOLO (class 0 = person) on the colour image -> boxes (+ masks for *-seg models)
  2. Scale masks/boxes to the depth resolution, sample depth pixels inside the mask
  3. Deproject with the depth intrinsics K -> points in the camera optical frame
  4. Transform with TF (base_link <- optical frame) looked up AT THE IMAGE STAMP
  5. Robust stats -> centroid, closest point to the robot, body radius
"""
import hashlib
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from message_filters import Subscriber, ApproximateTimeSynchronizer
from cv_bridge import CvBridge
import cv2
from tf2_ros import Buffer, TransformListener

from scara_safety_msgs.msg import PersonArray, PersonDetection
from .geometry import (depth_to_meters, deproject, transform_to_matrix, apply_T,
                       person_statistics, mask_pixels, bbox_core_mask)
from .intrusion import self_filter
from scara_safety.kinematics import ScaraGeometry
from sensor_msgs.msg import JointState


class PersonDetector(Node):
    def __init__(self):
        super().__init__('person_detector')
        p = self.declare_parameters('', [
            ('model', 'yolo11n-seg.pt'), ('device', 'cpu'), ('confidence', 0.40), ('imgsz', 640),
            ('target_frame', 'base_link'), ('min_depth_m', 0.25), ('max_depth_m', 4.5),
            ('min_valid_depth_ratio', 0.20), ('min_person_points', 30), ('pixel_stride', 3),
            ('floor_z_m', 0.05), ('frozen_frame_limit', 15), ('tf_timeout_s', 0.05),
            ('publish_debug_image', True), ('depth_scale', 1.0),
            ('self_filter_margin_m', 0.12), ('self_filter_top_m', 0.75), ('self_filter_hose_margin_m', 0.0),
            ('L1', 0.325), ('L2', 0.275), ('h_j1', 0.2095), ('h_j2', 0.065), ('shaft_len', 0.189),
            ('sync_slop_s', 0.06)])   # colour/depth pairing tolerance: > half the depth period (10 fps)
        self.P = {x.name: x.value for x in p}
        # Robot self-filter: a person standing behind the robot gets mask pixels on the arm, whose depth then
        # became the person's "closest point" (walk test 2026-10-15: RED at 0.00 m for a person 2.5 m away).
        self.g = ScaraGeometry(self.P['L1'], self.P['L2'], self.P['h_j1'], self.P['h_j2'], self.P['shaft_len'])
        self.q, self.q_rx = None, 0.0
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)

        from ultralytics import YOLO   # imported here so the module loads without it for tests
        self.model = YOLO(self.P['model'])
        self.bridge = CvBridge()
        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        color = Subscriber(self, Image, '/camera/color/image_raw', qos_profile=qos_profile_sensor_data)
        depth = Subscriber(self, Image, '/camera/depth/image_raw', qos_profile=qos_profile_sensor_data)
        info = Subscriber(self, CameraInfo, '/camera/depth/camera_info', qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([color, depth, info], queue_size=5, slop=self.P['sync_slop_s'])
        self.sync.registerCallback(self.on_frames)

        self.pub = self.create_publisher(PersonArray, '/perception/persons', 5)
        self.pub_dbg = self.create_publisher(Image, '/perception/debug_image', 1)
        self._last_hash, self._same_count = None, 0
        self.get_logger().info(f"person detector ready (model={self.P['model']}, device={self.P['device']})")

    def _invalid(self, header, reason, ratio=0.0, t0=None):
        out = PersonArray()
        out.header.stamp = header.stamp
        out.header.frame_id = self.P['target_frame']
        out.perception_valid = False
        out.valid_depth_ratio = float(ratio)
        out.processing_latency_s = float(time.monotonic() - t0) if t0 else 0.0
        self.pub.publish(out)
        self.get_logger().warn(reason, throttle_duration_sec=2.0)

    def _on_joints(self, m):
        try:
            self.q = [m.position[m.name.index(n)] for n in ('joint1', 'joint2', 'joint3', 'joint4')]
            self.q_rx = time.monotonic()
        except ValueError:
            pass

    def on_frames(self, color_msg: Image, depth_msg: Image, info: CameraInfo):
        t0 = time.monotonic()
        depth = depth_to_meters(self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough'), depth_msg.encoding,
                                self.P['depth_scale'])
        h, w = depth.shape

        # ---- sensor sanity: blinded / frozen camera ----
        valid = (depth > self.P['min_depth_m']) & (depth < self.P['max_depth_m'])
        ratio = float(valid.mean())
        digest = hashlib.md5(depth[::8, ::8].tobytes()).digest()
        self._same_count = self._same_count + 1 if digest == self._last_hash else 0
        self._last_hash = digest
        if ratio < self.P['min_valid_depth_ratio']:
            return self._invalid(depth_msg.header, f'depth valid ratio {ratio:.2f} too low (blinded?)', ratio, t0)
        if self._same_count >= self.P['frozen_frame_limit']:
            return self._invalid(depth_msg.header, 'depth stream frozen', ratio, t0)

        # ---- TF at the image timestamp (robot base is static, camera is fixed => static TF) ----
        try:
            tf = self.tf_buffer.lookup_transform(
                self.P['target_frame'], depth_msg.header.frame_id, Time.from_msg(depth_msg.header.stamp),
                timeout=Duration(seconds=self.P['tf_timeout_s']))
        except Exception as e:  # noqa: BLE001
            return self._invalid(depth_msg.header, f'TF {self.P["target_frame"]}<-{depth_msg.header.frame_id}: {e}',
                                 ratio, t0)
        T = transform_to_matrix(tf.transform)

        # ---- detection ----
        bgr = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
        ch, cw = bgr.shape[:2]
        sx, sy = w / cw, h / ch          # colour -> depth pixel scale (registered => same FOV)
        res = self.model.predict(bgr, imgsz=self.P['imgsz'], conf=self.P['confidence'],
                                 classes=[0], device=self.P['device'], verbose=False,
                                 retina_masks=True)[0]   # masks at original colour resolution

        out = PersonArray()
        out.header.stamp = depth_msg.header.stamp          # acquisition time, NOT processing time
        out.header.frame_id = self.P['target_frame']
        out.perception_valid = True
        out.valid_depth_ratio = ratio
        K = info.k
        masks = res.masks.data.cpu().numpy() if res.masks is not None else None
        for i, box in enumerate(res.boxes):
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().tolist()
            if masks is not None:
                m = cv2.resize(masks[i].astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
            else:
                m = bbox_core_mask((h, w), (x1 * sx, y1 * sy, x2 * sx, y2 * sy))
            us, vs = mask_pixels(m & valid, self.P['pixel_stride'])
            if len(us) < self.P['min_person_points']:
                continue   # person visible in RGB but no usable depth -> not localised (see doc: occlusion)
            pts_cam = deproject(us, vs, depth[vs, us], K)
            pts = apply_T(T, pts_cam)
            pts = pts[pts[:, 2] > self.P['floor_z_m']]
            q = self.q if time.monotonic() - self.q_rx < 0.5 else None    # stale joints: no filter (over-reports)
            pts = self_filter(pts, q, self.g, self.P['self_filter_margin_m'], self.P['self_filter_top_m'],
                              self.P['self_filter_hose_margin_m'])
            if len(pts) < self.P['min_person_points']:
                continue
            c, closest, radius = person_statistics(pts)
            d = PersonDetection()
            d.header = out.header
            d.label, d.source = 'person', 'yolo'
            d.confidence = float(box.conf[0])
            d.track_id = -1
            d.centroid.x, d.centroid.y, d.centroid.z = map(float, c)
            d.closest_point.x, d.closest_point.y, d.closest_point.z = map(float, closest)
            d.horizontal_radius = radius
            d.num_points = int(len(pts))
            out.detections.append(d)
            if self.P['publish_debug_image']:
                cv2.rectangle(bgr, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 255), 2)
                cv2.putText(bgr, f'({c[0]:.2f},{c[1]:.2f}) r={np.hypot(closest[0], closest[1]):.2f}m',
                            (int(x1), max(15, int(y1) - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        out.processing_latency_s = float(time.monotonic() - t0)
        self.pub.publish(out)
        if self.P['publish_debug_image']:
            dbg = self.bridge.cv2_to_imgmsg(bgr, 'bgr8')
            dbg.header = color_msg.header
            self.pub_dbg.publish(dbg)


def main():
    rclpy.init()
    node = PersonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
