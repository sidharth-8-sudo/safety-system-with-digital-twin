"""Zone monitor: detections (base_link) + robot joints -> SafetyState request.

Subscribes
  /perception/persons      scara_safety_msgs/PersonArray   (YOLO person detector)
  /perception/objects      scara_safety_msgs/PersonArray   (depth intrusion detector, optional)
  /camera/color/camera_info sensor_msgs/CameraInfo         (camera liveness only)
  /joint_states            sensor_msgs/JointState          (from plc_bridge = REAL robot position)
Publishes
  /safety/state            scara_safety_msgs/SafetyState   (20 Hz, reliable, depth 1)
  /safety/zone_markers     visualization_msgs/MarkerArray
  /safety/person_markers   visualization_msgs/MarkerArray

This node only produces a REQUEST. It never talks to the robot. The PLC bridge forwards
it, and the PLC program decides what the robot does.
"""
import math
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, JointState
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

from scara_safety_msgs.msg import PersonArray, SafetyState
from .zones import zone_config_from_dict, classify_point, FAULT, GREEN, YELLOW, RED, LEVEL_NAMES
from .safety_logic import SafetyStateFilter, FilterParams
from .kinematics import fk_points

COLORS = {GREEN: (0.1, 0.8, 0.2), YELLOW: (1.0, 0.85, 0.0), RED: (0.9, 0.1, 0.1), FAULT: (0.6, 0.0, 0.8)}
JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']


class ZoneMonitor(Node):
    def __init__(self):
        super().__init__('zone_monitor')
        self.declare_parameter('zones_file', '')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('use_object_detections', True)
        path = self.get_parameter('zones_file').value
        if not path:
            raise RuntimeError('parameter zones_file is required')
        with open(path) as f:
            raw = yaml.safe_load(f)
        self.cfg = zone_config_from_dict(raw)
        self.frame = raw.get('frame_id', 'base_link')
        flt = raw.get('filter', {})
        self.hyst = float(flt.get('distance_hysteresis_m', 0.10))
        self.body_r_default = float(flt.get('default_body_radius_m', 0.15))
        to = raw.get('timeouts', {})
        self.t_cam = float(to.get('camera_s', 0.4))
        self.t_perc = float(to.get('perception_s', 0.5))
        self.t_joint = float(to.get('joint_states_s', 0.3))
        self.filter = SafetyStateFilter(FilterParams(float(flt.get('release_time_s', 1.0))))

        # Liveness is measured with the LOCAL MONOTONIC clock at message arrival, so it is
        # immune to camera/PLC timestamp offsets. Data age (stamp -> now) is reported separately.
        self.last_cam = None
        self.persons = None; self.persons_rx = None
        self.objects = None; self.objects_rx = None
        self.q = None; self.q_rx = None

        self.create_subscription(PersonArray, '/perception/persons', self._on_persons, 5)
        self.create_subscription(PersonArray, '/perception/objects', self._on_objects, 5)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self._on_cam, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)

        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub_state = self.create_publisher(SafetyState, '/safety/state', state_qos)
        self.pub_zones = self.create_publisher(MarkerArray, '/safety/zone_markers', 1)
        self.pub_persons = self.create_publisher(MarkerArray, '/safety/person_markers', 1)
        self.seq = 0
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)
        self.create_timer(0.2, self._publish_zone_markers)
        self.get_logger().info(f'zone monitor up: {len(self.cfg.zones)} static zones, '
                               f'dynamic arm zone={self.cfg.dynamic.enabled}')

    # ---------------- callbacks ----------------
    def _on_cam(self, _):
        self.last_cam = time.monotonic()

    def _on_persons(self, msg):
        self.persons, self.persons_rx = msg, time.monotonic()

    def _on_objects(self, msg):
        self.objects, self.objects_rx = msg, time.monotonic()

    def _on_joints(self, msg):
        try:
            idx = [msg.name.index(n) for n in JOINT_NAMES]
        except ValueError:
            return
        self.q, self.q_rx = [msg.position[i] for i in idx], time.monotonic()

    # ---------------- main cycle ----------------
    def _tick(self):
        now_m = time.monotonic()
        health = 0
        if self.last_cam is None or now_m - self.last_cam > self.t_cam:
            health |= SafetyState.HEALTH_CAMERA_STALE
        if self.persons is None or now_m - self.persons_rx > self.t_perc:
            health |= SafetyState.HEALTH_PERCEPTION_STALE
        elif not self.persons.perception_valid:
            health |= SafetyState.HEALTH_PERCEPTION_INVALID
        if self.cfg.dynamic.enabled and (self.q is None or now_m - self.q_rx > self.t_joint):
            health |= SafetyState.HEALTH_JOINTS_STALE
        use_obj = self.get_parameter('use_object_detections').value
        if use_obj and self.objects is not None and now_m - self.objects_rx <= self.t_perc \
                and not self.objects.perception_valid:
            health |= SafetyState.HEALTH_PERCEPTION_INVALID

        dets = []
        if self.persons is not None:
            dets += list(self.persons.detections)
        if use_obj and self.objects is not None and now_m - self.objects_rx <= self.t_perc:
            dets += list(self.objects.detections)

        q = self.q if (self.q is not None and now_m - self.q_rx <= self.t_joint) else None
        lvl, lvl_inf, zname, min_d = GREEN, GREEN, '', -1.0
        n_pers = n_obj = 0
        person_markers = MarkerArray()
        person_markers.markers.append(Marker(action=Marker.DELETEALL))
        for i, d in enumerate(dets):
            if d.label == 'person':
                n_pers += 1
            else:
                n_obj += 1
            p = (d.closest_point.x, d.closest_point.y, d.closest_point.z)
            r = d.horizontal_radius if d.horizontal_radius > 0 else self.body_r_default
            l0, name, dist = classify_point(self.cfg, p, r, q, 0.0)
            l1, _, _ = classify_point(self.cfg, p, r, q, self.hyst)
            if l0 > lvl:
                lvl, zname = l0, name
            lvl_inf = max(lvl_inf, l1)
            if dist >= 0 and (min_d < 0 or dist < min_d):
                min_d = dist
            person_markers.markers.append(self._person_marker(i, d, l0))

        state = self.filter.update(now_m, health == 0, lvl, lvl_inf)

        msg = SafetyState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.state, msg.raw_state = state, (lvl if health == 0 else FAULT)
        msg.zone_name, msg.min_distance_m = zname, float(min_d)
        msg.num_persons, msg.num_objects = n_pers, n_obj
        if self.persons is not None:
            stamp = rclpy.time.Time.from_msg(self.persons.header.stamp)
            msg.detection_age_s = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        else:
            msg.detection_age_s = -1.0
        msg.health_flags = health
        msg.seq = self.seq
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.pub_state.publish(msg)
        person_markers.markers.append(self._state_text(state, health, min_d))
        self.pub_persons.publish(person_markers)

    # ---------------- visualisation ----------------
    def _person_marker(self, i, d, level):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.type = 'person', i, Marker.CYLINDER
        m.pose.position.x, m.pose.position.y = d.centroid.x, d.centroid.y
        m.pose.position.z = 0.9
        m.pose.orientation.w = 1.0
        r = max(d.horizontal_radius, 0.15)
        m.scale.x = m.scale.y = 2 * r
        m.scale.z = 1.8
        c = COLORS[level]
        m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], 0.8
        m.lifetime.nanosec = 300_000_000
        return m

    def _state_text(self, state, health, min_d):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.type = 'state', 0, Marker.TEXT_VIEW_FACING
        m.pose.position.z = 2.2
        m.pose.orientation.w = 1.0
        m.scale.z = 0.18
        c = COLORS[state]
        m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], 1.0
        m.text = f'{LEVEL_NAMES[state]}  d_min={min_d:.2f} m' + (f'  health=0x{health:02x}' if health else '')
        return m

    def _publish_zone_markers(self):
        arr = MarkerArray()
        for i, z in enumerate(sorted(self.cfg.zones, key=lambda z: -z.level)):
            m = Marker()
            m.header.frame_id = self.frame
            m.ns, m.id = 'zones', i
            c = COLORS[z.level]
            m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], 0.18
            m.pose.orientation.w = 1.0
            if z.kind == 'cylinder':
                m.type = Marker.CYLINDER
                m.pose.position.x, m.pose.position.y = z.center
                m.pose.position.z = 0.005 * (4 - z.level)   # flat discs, red drawn on top
                m.scale.x = m.scale.y = 2 * z.radius
                m.scale.z = 0.01
            else:
                m.type = Marker.LINE_STRIP
                m.scale.x = 0.03
                m.color.a = 0.9
                pts = z.polygon if z.kind == 'polygon' else [
                    z.box_min, (z.box_max[0], z.box_min[1]), z.box_max, (z.box_min[0], z.box_max[1])]
                for x, y in list(pts) + [pts[0]]:
                    m.points.append(Point(x=float(x), y=float(y), z=0.02))
            arr.markers.append(m)
        if self.cfg.dynamic.enabled and self.q is not None:
            _, elbow, wrist, _ = fk_points(self.q, self.cfg.geometry)
            for k, (margin, lvl) in enumerate([(self.cfg.dynamic.yellow_margin, YELLOW),
                                               (self.cfg.dynamic.red_margin, RED)]):
                m = Marker()
                m.header.frame_id = self.frame
                m.ns, m.id, m.type = 'dynamic', k, Marker.LINE_STRIP
                m.scale.x = 0.02
                c = COLORS[lvl]
                m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], 0.9
                m.pose.orientation.w = 1.0
                for a in range(0, 361, 10):    # outline of the capsule around the wrist only (cheap)
                    t = math.radians(a)
                    m.points.append(Point(x=wrist[0] + margin * math.cos(t),
                                          y=wrist[1] + margin * math.sin(t), z=0.03))
                arr.markers.append(m)
        self.pub_zones.publish(arr)


def main():
    rclpy.init()
    node = ZoneMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
