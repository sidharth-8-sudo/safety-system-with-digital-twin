"""Camera calibration that also solves the marker's horizontal offset on the tool.

Usage (calibration session running: camera + plc_bridge with /robot/tcp_pose):
  ros2 run scara_calibration marker_offset_calib capture   # one pose: robot stopped, marker visible
  ros2 run scara_calibration marker_offset_calib solve     # after >= 8 poses
  ros2 run scara_calibration marker_offset_calib list | undo

Model, per pose i (Epson X, Y, Z [m], U [rad] from the PLC):
  p_base_i = [X_i, Y_i, tool_z0 + Z_i] + [Rz(U_i) @ (ox, oy), -marker_drop]
  p_cam_i  = R @ p_base_i + t                      (base_link -> camera optical frame)
Unknowns: R, t, ox, oy. The vertical offset marker_drop cannot be separated from t (it shifts every
point equally), so it is measured with a ruler and passed with --drop. Varying U between poses makes
ox, oy observable; without U variation they are absorbed into t.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

STORE = os.path.expanduser('~/scara_calibration_pairs.json')
REF_IMAGE = os.path.expanduser('~/scara_calibration_ref.png')   # camera view at pose 1
MAX_SHIFT_PX, MAX_ROT_DEG = 3.0, 0.3     # ~0.35 deg of camera rotation; 1 px is ~1.7 mm at 0.8 m
TOOL_Z0 = 0.1805          # tool0 height at J3 = 0 (scara_description, CAD); Epson Z = J3 stroke (assumed)


def camera_shift(ref, cur):
    """Dominant image motion between two views (the static background): (shift px, rotation deg)."""
    import cv2
    orb = cv2.ORB_create(3000)
    k1, d1 = orb.detectAndCompute(ref, None)
    k2, d2 = orb.detectAndCompute(cur, None)
    if d1 is None or d2 is None:
        return None, None
    m = sorted(cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d1, d2), key=lambda x: x.distance)[:400]
    if len(m) < 30:
        return None, None
    p1 = np.float32([k1[x.queryIdx].pt for x in m])
    p2 = np.float32([k2[x.trainIdx].pt for x in m])
    H, inl = cv2.estimateAffinePartial2D(p1, p2, method=cv2.RANSAC, ransacReprojThreshold=2.0)
    if H is None or inl.sum() < 30:
        return None, None
    return float(np.hypot(H[0, 2], H[1, 2])), float(np.degrees(np.arctan2(H[1, 0], H[0, 0])))


# ---------------------------------------------------------------- capture
def capture(dict_name='DICT_4X4_50', marker_id=0, seconds=1.0, max_shift_px=MAX_SHIFT_PX):
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node('marker_offset_capture')
    bridge = CvBridge()
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name)),
                                  cv2.aruco.DetectorParameters())
    st = {'info': None, 'depth': None, 'pts': [], 'poses': [], 'frame': None}

    def on_color(msg):
        if st['info'] is None or st['depth'] is None:
            return
        gray = cv2.cvtColor(bridge.imgmsg_to_cv2(msg, 'bgr8'), cv2.COLOR_BGR2GRAY)
        st['gray'] = gray
        corners, ids, _ = det.detectMarkers(gray)
        if ids is None or marker_id not in ids.ravel():
            return
        c = corners[list(ids.ravel()).index(marker_id)].reshape(4, 2)
        u, v = c.mean(0)
        half = max(2, int(0.2 * np.linalg.norm(c[0] - c[2])))        # inner part of the marker
        d = bridge.imgmsg_to_cv2(st['depth'], 'passthrough').astype(np.float32) / 1000.0
        win = d[int(v) - half:int(v) + half + 1, int(u) - half:int(u) + half + 1]
        z = win[(win > 0.15) & (win < 6.0)]
        if z.size < 10:
            return
        k = st['info'].k
        zm = float(np.median(z))
        st['pts'].append([(u - k[2]) * zm / k[0], (v - k[5]) * zm / k[4], zm])
        st['frame'] = msg.header.frame_id

    node.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: st.__setitem__('info', m),
                             qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/depth/image_raw', lambda m: st.__setitem__('depth', m),
                             qos_profile_sensor_data)
    st['ncolor'] = 0

    def on_color_counted(msg):
        st['ncolor'] += 1
        on_color(msg)

    node.create_subscription(Image, '/camera/color/image_raw', on_color_counted, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, '/robot/tcp_pose', lambda m: st['poses'].append(m), 10)
    # 1. wait until every stream is flowing (ROS discovery takes a moment after start-up)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0 and not (st['info'] and st['depth'] and st['poses'] and st['ncolor']):
        rclpy.spin_once(node, timeout_sec=0.05)
    ready = bool(st['info'] and st['depth'] and st['poses'] and st['ncolor'])
    # 2. measure for a full window
    st['pts'], st['poses'], st['ncolor'] = [], [], 0
    t0 = time.monotonic()
    while ready and time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.try_shutdown()

    if not ready:
        sys.exit('REJECTED: no camera images or no robot pose within 5 s - is the session running and the '
                 'PLC bridge connected?')
    if len(st['poses']) < 5:
        sys.exit('REJECTED: no robot pose (/robot/tcp_pose) - is the PLC bridge connected?')
    P = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z,
                   2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)] for m in st['poses']])
    if np.ptp(P[:, :3], 0).max() > 0.0005 or np.ptp(P[:, 3]) > math.radians(0.2):
        sys.exit('REJECTED: robot is moving - wait until it has stopped')
    if len(st['pts']) < 5:
        sys.exit(f"REJECTED: marker seen in only {len(st['pts'])} of {st['ncolor']} frames (need >= 5) - "
                 'check it is in view')
    pts = np.array(st['pts'])
    if np.ptp(pts, 0).max() > 0.01:
        sys.exit('REJECTED: marker position unstable (> 10 mm) - is it swinging?')

    data = json.load(open(STORE)) if os.path.exists(STORE) else {'pairs': []}
    # camera must not move during a calibration: compare the background with the first pose's image
    if not data['pairs'] or not os.path.exists(REF_IMAGE):
        cv2.imwrite(REF_IMAGE, st['gray'])
    else:
        shift, rot = camera_shift(cv2.imread(REF_IMAGE, cv2.IMREAD_GRAYSCALE), st['gray'])
        if shift is None:
            sys.exit('REJECTED: cannot compare the view with pose 1 (too little texture?) - check the camera')
        if shift > max_shift_px or abs(rot) > MAX_ROT_DEG:
            sys.exit(f'REJECTED: the CAMERA HAS MOVED since pose 1 (view shifted {shift:.1f} px, turned {rot:.2f} deg). '
                     'Fix the camera and restart with "clear".')
    pair = {'cam': np.median(pts, 0).tolist(), 'xyzu': P.mean(0).tolist(), 'frame': st['frame'],
            'n_frames': len(pts), 'time': time.strftime('%F %T')}
    data['pairs'].append(pair)
    json.dump(data, open(STORE, 'w'), indent=1)
    x, y, z, u = pair['xyzu']
    print(f"pair {len(data['pairs'])}: robot X={x*1000:.1f} Y={y*1000:.1f} Z={z*1000:.1f} mm "
          f"U={math.degrees(u):.1f} deg | marker in camera {np.round(pair['cam'], 3).tolist()} m "
          f"({len(pts)} frames)")


# ---------------------------------------------------------------- solve
def kabsch(a, b):
    """R, t minimising |R a + t - b|."""
    ca, cb = a.mean(0), b.mean(0)
    U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


def base_points(xyzu, o, drop):
    x, y, z, u = xyzu.T
    return np.stack([x + np.cos(u) * o[0] - np.sin(u) * o[1],
                     y + np.sin(u) * o[0] + np.cos(u) * o[1],
                     TOOL_Z0 + z - drop], 1)


def fit(cam, xyzu, drop, solve_offset):
    """Alternate Kabsch (camera pose) and linear least squares (offset) until converged."""
    o = np.zeros(2)
    for _ in range(200):
        R, t = kabsch(base_points(xyzu, o, drop), cam)
        if not solve_offset:
            break
        # cam ≈ R(b0 + Rz(u) o) + t  ->  linear in o
        b0 = base_points(xyzu, np.zeros(2), drop)
        r = (cam - (b0 @ R.T + t)).reshape(-1)
        A = np.concatenate([np.stack([R @ [math.cos(u), math.sin(u), 0], R @ [-math.sin(u), math.cos(u), 0]], 1)
                            for u in xyzu[:, 3]])
        o_new = np.linalg.lstsq(A, r, rcond=None)[0]
        if np.abs(o_new - o).max() < 1e-7:
            o = o_new
            break
        o = o_new
    R, t = kabsch(base_points(xyzu, o, drop), cam)
    res = np.linalg.norm(base_points(xyzu, o, drop) @ R.T + t - cam, axis=1)
    return R, t, o, res


def solve(drop, out, camera_link_from_optical=None, optical_frame='camera_color_optical_frame'):
    data = json.load(open(STORE))
    cam = np.array([p['cam'] for p in data['pairs']])
    xyzu = np.array([p['xyzu'] for p in data['pairs']])
    n = len(cam)
    if n < 6:
        sys.exit(f'only {n} pairs - capture at least 6 (8-15 recommended)')
    u_span = math.degrees(np.ptp(xyzu[:, 3]))
    solve_offset = u_span >= 20
    R, t, o, res = fit(cam, xyzu, drop, solve_offset)
    loo = []
    for i in range(n):
        m = np.arange(n) != i
        Ri, ti, oi, _ = fit(cam[m], xyzu[m], drop, solve_offset)
        loo.append(np.linalg.norm(base_points(xyzu[i:i + 1], oi, drop) @ Ri.T + ti - cam[i]))
    # base -> optical; invert to optical expressed in base (camera pose in the robot frame)
    Rbo, tbo = R.T, -R.T @ t
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = Rbo, tbo
    if camera_link_from_optical is not None:                 # base_link -> camera_link
        T = T @ np.linalg.inv(camera_link_from_optical)
    q = rot_to_quat(T[:3, :3])
    child = 'camera_link' if camera_link_from_optical is not None else optical_frame
    result = {'parent_frame': 'base_link', 'child_frame': child,
              'translation': [float(v) for v in T[:3, 3]], 'rotation_xyzw': [float(v) for v in q],
              'rms_error_mm': float(np.sqrt(np.mean(res ** 2)) * 1000),
              'loo_error_mm': float(np.sqrt(np.mean(np.square(loo))) * 1000),
              'max_residual_mm': float(res.max() * 1000), 'num_points': n,
              'marker_offset_tool_m': [float(o[0]), float(o[1]), -drop],
              'offset_solved': bool(solve_offset), 'u_span_deg': u_span}
    import yaml
    with open(out, 'w') as f:
        yaml.safe_dump(result, f, sort_keys=False)
    print(f"{n} pairs, U span {u_span:.0f} deg -> horizontal marker offset "
          f"{'SOLVED' if solve_offset else 'NOT solvable (vary U by >= 20 deg), assumed 0'}: "
          f"ox={o[0]*1000:.1f} oy={o[1]*1000:.1f} mm, drop={drop*1000:.0f} mm")
    print(f"RMS {result['rms_error_mm']:.1f} mm, leave-one-out {result['loo_error_mm']:.1f} mm, "
          f"worst {result['max_residual_mm']:.1f} mm")
    for i, r in enumerate(res):
        print(f"  pair {i + 1}: {r*1000:5.1f} mm")
    print(f"{child} in base_link: xyz {np.round(T[:3, 3], 3).tolist()} m  -> saved {out}")


def rot_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [x, y, z, w]


def lookup_link_from_optical(frame):
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node('marker_offset_tf')
    buf = Buffer()
    TransformListener(buf, node)
    t0 = time.monotonic()
    T = None
    while time.monotonic() - t0 < 3.0 and T is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = buf.lookup_transform('camera_link', frame, Time(), timeout=Duration(seconds=0.1))
            q, p = tf.transform.rotation, tf.transform.translation
            x, y, z, w = q.x, q.y, q.z, q.w
            T = np.eye(4)
            T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
            T[:3, 3] = [p.x, p.y, p.z]
        except Exception:  # noqa: BLE001
            pass
    node.destroy_node()
    rclpy.try_shutdown()
    return T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['capture', 'solve', 'list', 'undo', 'clear'])
    ap.add_argument('--drop', type=float, default=0.0, help='marker centre below the tool flange [m]')
    ap.add_argument('--out', default=os.path.expanduser('~/scara_calibration.yaml'))
    ap.add_argument('--max-shift', type=float, default=MAX_SHIFT_PX, help='camera-movement limit [px] vs pose 1')
    a = ap.parse_args([x for x in sys.argv[1:] if not x.startswith('--ros-args')])
    if a.cmd == 'capture':
        capture(max_shift_px=a.max_shift)
    elif a.cmd == 'list':
        for i, p in enumerate(json.load(open(STORE))['pairs'] if os.path.exists(STORE) else []):
            x, y, z, u = p['xyzu']
            print(f"{i + 1}: X={x*1000:.1f} Y={y*1000:.1f} Z={z*1000:.1f} U={math.degrees(u):.1f}  cam={p['cam']}")
    elif a.cmd == 'undo':
        d = json.load(open(STORE))
        d['pairs'].pop()
        json.dump(d, open(STORE, 'w'), indent=1)
        print(f"removed last pair, {len(d['pairs'])} left")
    elif a.cmd == 'clear':
        stamp = time.strftime('.%Y%m%d-%H%M%S.bak')
        for f in (STORE, REF_IMAGE):
            if os.path.exists(f):
                os.rename(f, f + stamp)
        print('cleared (old pairs kept as .bak)')
    else:
        frame = json.load(open(STORE))['pairs'][0]['frame']
        T = lookup_link_from_optical(frame)
        if T is None:
            print('WARNING: camera_link -> optical TF not available; saving the optical frame pose')
        solve(a.drop, a.out, T, frame)


if __name__ == '__main__':
    main()
