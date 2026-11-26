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
MAX_SWING_PX = 2.0                        # marker centre may move this much in the image during a capture
MAX_DEPTH_SPREAD_M = 0.08                 # > 2 depth steps at 1.7 m: something is wrong with the depth
DEPTH_WEIGHT = 0.5                        # weight of depth (along-ray) residuals vs image-direction residuals
MIN_DEPTH_RANGE_SCALE_M = 0.15            # marker distances must span this much to estimate the depth scale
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
class CaptureRejected(Exception):
    """A pose that must not be stored; the message says why in words for the person at the robot."""


def make_detector(dict_name='DICT_4X4_50'):
    import cv2
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name)),
                                   cv2.aruco.DetectorParameters())


def marker_sample(det, bridge, color_msg, depth_msg, info, marker_id=0):
    """One colour frame -> (marker point in the optical frame [m] or None, image centre uv or None, gray)."""
    import cv2
    gray = cv2.cvtColor(bridge.imgmsg_to_cv2(color_msg, 'bgr8'), cv2.COLOR_BGR2GRAY)
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None or marker_id not in ids.ravel():
        return None, None, gray
    c = corners[list(ids.ravel()).index(marker_id)].reshape(4, 2)
    u, v = c.mean(0)
    d = bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32) / 1000.0
    # registered depth has the colour FOV but may be smaller (1280x720 colour -> 640x360 depth)
    sx, sy = d.shape[1] / gray.shape[1], d.shape[0] / gray.shape[0]
    ud, vd = u * sx, v * sy
    half = max(2, int(0.2 * np.linalg.norm(c[0] - c[2]) * sx))   # inner part of the marker
    win = d[int(vd) - half:int(vd) + half + 1, int(ud) - half:int(ud) + half + 1]
    z = win[(win > 0.15) & (win < 6.0)]
    if z.size < 10:
        return None, [u, v], gray
    k = info.k
    zm = float(np.median(z))
    return [(u - k[2]) * zm / k[0], (v - k[5]) * zm / k[4], zm], [u, v], gray


def evaluate_window(pts, uv, P, ncolor, gray, frame, data, max_shift_px=MAX_SHIFT_PX, ref_image=None):
    """Checks one 3 s measurement window and returns the pair to store, or raises CaptureRejected.
    P: robot poses [x, y, z, u] seen during the window. Writes the reference image on the first pair."""
    import cv2
    ref_image = ref_image or REF_IMAGE        # looked up at call time, so a redirected REF_IMAGE is honoured
    if len(P) < 5:
        raise CaptureRejected('no robot pose (/robot/tcp_pose) - is the PLC bridge connected?')
    P = np.asarray(P)
    if np.ptp(P[:, :3], 0).max() > 0.0005 or np.ptp(P[:, 3]) > math.radians(0.2):
        raise CaptureRejected('robot is moving - wait until it has stopped')
    if len(pts) < 5:
        raise CaptureRejected(f'marker seen in only {len(pts)} of {ncolor} frames (need >= 5) - '
                              'check it is in view, facing the camera, no cable across its edge')
    pts = np.asarray(pts)
    # Swinging shows in the image position (sub-pixel). Depth is quantised (~30 mm steps at 1.7 m) and
    # flips between neighbouring steps, so only gross depth jumps are rejected and the frames are AVERAGED:
    # the flipping then dithers the mean towards the true depth (a median would snap to one step).
    if np.ptp(np.asarray(uv), 0).max() > MAX_SWING_PX:
        raise CaptureRejected(f'marker moves in the image (> {MAX_SWING_PX} px) - is it swinging?')
    if np.ptp(pts[:, 2]) > MAX_DEPTH_SPREAD_M:
        raise CaptureRejected(f'marker depth unstable (> {MAX_DEPTH_SPREAD_M * 1000:.0f} mm) - '
                              'something in front of it, or too far for the depth camera?')
    # camera must not move during a calibration: compare the background with the first pose's image
    if not data['pairs'] or not os.path.exists(ref_image):
        cv2.imwrite(ref_image, gray)
    else:
        shift, rot = camera_shift(cv2.imread(ref_image, cv2.IMREAD_GRAYSCALE), gray)
        if shift is None:
            raise CaptureRejected('cannot compare the view with pose 1 (too little texture?) - check the camera')
        if shift > max_shift_px or abs(rot) > MAX_ROT_DEG:
            raise CaptureRejected(f'the CAMERA HAS MOVED since pose 1 (view shifted {shift:.1f} px, turned '
                                  f'{rot:.2f} deg). Fix the camera and start again.')
    return {'cam': pts.mean(0).tolist(), 'xyzu': P.mean(0).tolist(), 'frame': frame,
            'n_frames': len(pts), 'depth_spread_mm': float(np.ptp(pts[:, 2]) * 1000), 'time': time.strftime('%F %T')}


def pose_from_msg(m):
    return [m.pose.position.x, m.pose.position.y, m.pose.position.z,
            2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w)]


def load_pairs():
    return json.load(open(STORE)) if os.path.exists(STORE) else {'pairs': []}


def capture(dict_name='DICT_4X4_50', marker_id=0, seconds=3.0, max_shift_px=MAX_SHIFT_PX):
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node('marker_offset_capture')
    bridge = CvBridge()
    det = make_detector(dict_name)
    st = {'info': None, 'depth': None, 'pts': [], 'uv': [], 'poses': [], 'frame': None}

    def on_color(msg):
        if st['info'] is None or st['depth'] is None:
            return
        pt, uv, st['gray'] = marker_sample(det, bridge, msg, st['depth'], st['info'], marker_id)
        if pt is None:
            return
        st['pts'].append(pt)
        st['uv'].append(uv)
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
    st['pts'], st['uv'], st['poses'], st['ncolor'] = [], [], [], 0
    t0 = time.monotonic()
    while ready and time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.try_shutdown()

    if not ready:
        sys.exit('REJECTED: no camera images or no robot pose within 5 s - is the session running and the '
                 'PLC bridge connected?')
    data = load_pairs()
    try:
        pair = evaluate_window(st['pts'], st['uv'], [pose_from_msg(m) for m in st['poses']], st['ncolor'],
                               st.get('gray'), st['frame'], data, max_shift_px, REF_IMAGE)
    except CaptureRejected as e:
        sys.exit(f'REJECTED: {e}')
    data['pairs'].append(pair)
    json.dump(data, open(STORE, 'w'), indent=1)
    x, y, z, u = pair['xyzu']
    print(f"pair {len(data['pairs'])}: robot X={x*1000:.1f} Y={y*1000:.1f} Z={z*1000:.1f} mm "
          f"U={math.degrees(u):.1f} deg | marker in camera {np.round(pair['cam'], 3).tolist()} m "
          f"({pair['n_frames']} frames)")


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


def split_error(pred, cam):
    """Components of pred - cam across the viewing ray (from the image, ~1 px) and along it (depth)."""
    ray = cam / np.linalg.norm(cam, axis=-1, keepdims=True)
    e = pred - cam
    along = (e * ray).sum(-1)
    return e - along[..., None] * ray, along


def fit_weighted(cam, xyzu, drop, solve_offset, depth_weight=DEPTH_WEIGHT, solve_scale=True):
    """Refine fit() for a stereo camera: depth is far less precise than the image direction (30 mm steps at
    1.7 m vs ~1 px), and its scale can be off by a few percent. Residuals across the ray get full weight,
    along the ray depth_weight; the measured points are scaled by k (cam_true = k * cam)."""
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    R0, t0, o0, _ = fit(cam, xyzu, drop, solve_offset)
    x0 = np.r_[Rotation.from_matrix(R0).as_rotvec(), t0, o0, 1.0]

    def unpack(x):
        o = x[6:8] if solve_offset else np.zeros(2)
        return Rotation.from_rotvec(x[:3]).as_matrix(), x[3:6], o, (x[8] if solve_scale else 1.0)

    def residuals(x):
        R, t, o, k = unpack(x)
        across, along = split_error(base_points(xyzu, o, drop) @ R.T + t, k * cam)
        return np.r_[across.ravel(), depth_weight * along]

    R, t, o, k = unpack(least_squares(residuals, x0).x)
    across, along = split_error(base_points(xyzu, o, drop) @ R.T + t, k * cam)
    return R, t, o, k, np.linalg.norm(across, axis=1), along


def circular_span_deg(u_rad):
    """Smallest arc containing all tool angles: Epson U may be reported as -270 for 90, so a plain
    max - min overstates the spread (443 deg on 2026-10-15 for an actual ~83 deg)."""
    a = np.sort(np.mod(u_rad, 2 * math.pi))
    gaps = np.diff(np.r_[a, a[0] + 2 * math.pi])
    return math.degrees(2 * math.pi - gaps.max())


def compute(cam, xyzu, drop, camera_link_from_optical=None, optical_frame='camera_color_optical_frame',
            classic=False):
    """Solve and validate (leave-one-out). Returns (result dict for the yaml, info dict for reporting)."""
    n = len(cam)
    u_span = circular_span_deg(xyzu[:, 3])
    solve_offset = u_span >= 20
    depth_range = float(np.ptp(np.linalg.norm(cam, axis=1)))
    solve_scale = not classic and depth_range >= MIN_DEPTH_RANGE_SCALE_M

    def fitter(c, x):
        if classic:
            R, t, o, _ = fit(c, x, drop, solve_offset)
            across, along = split_error(base_points(x, o, drop) @ R.T + t, c)
            return R, t, o, 1.0, np.linalg.norm(across, axis=1), along
        return fit_weighted(c, x, drop, solve_offset, solve_scale=solve_scale)

    R, t, o, k, across, along = fitter(cam, xyzu)
    res = np.hypot(across, along)
    loo, loo_across, loo_along = [], [], []
    for i in range(n):
        m = np.arange(n) != i
        Ri, ti, oi, ki, _, _ = fitter(cam[m], xyzu[m])
        a, b = split_error(base_points(xyzu[i:i + 1], oi, drop) @ Ri.T + ti, ki * cam[i:i + 1])
        loo_across.append(np.linalg.norm(a))
        loo_along.append(b[0])
        loo.append(math.hypot(loo_across[-1], b[0]))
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
              'offset_solved': bool(solve_offset), 'u_span_deg': u_span,
              'depth_scale': float(k), 'depth_scale_solved': bool(solve_scale),
              'rms_across_mm': float(np.sqrt(np.mean(across ** 2)) * 1000),
              'rms_depth_mm': float(np.sqrt(np.mean(along ** 2)) * 1000),
              'loo_across_mm': float(np.sqrt(np.mean(np.square(loo_across))) * 1000),
              'loo_depth_mm': float(np.sqrt(np.mean(np.square(loo_along))) * 1000)}
    info = {'n': n, 'u_span': u_span, 'solve_offset': solve_offset, 'solve_scale': solve_scale,
            'depth_range': depth_range, 'o': o, 'k': k, 'res': res, 'across': across, 'along': along,
            'loo': np.array(loo), 'child': child, 'T': T}
    return result, info


def write_yaml(result, out):
    import yaml
    with open(out, 'w') as f:
        yaml.safe_dump(result, f, sort_keys=False)


def solve(drop, out, camera_link_from_optical=None, optical_frame='camera_color_optical_frame', classic=False):
    data = json.load(open(STORE))
    cam = np.array([p['cam'] for p in data['pairs']])
    xyzu = np.array([p['xyzu'] for p in data['pairs']])
    n = len(cam)
    if n < 6:
        sys.exit(f'only {n} pairs - capture at least 6 (8-15 recommended)')
    result, info = compute(cam, xyzu, drop, camera_link_from_optical, optical_frame, classic)
    write_yaml(result, out)
    u_span, solve_offset, solve_scale, depth_range = info['u_span'], info['solve_offset'], info['solve_scale'], \
        info['depth_range']
    o, k, res, across, along, child, T = info['o'], info['k'], info['res'], info['across'], info['along'], \
        info['child'], info['T']
    print(f"{n} pairs, U span {u_span:.0f} deg -> horizontal marker offset "
          f"{'SOLVED' if solve_offset else 'NOT solvable (vary U by >= 20 deg), assumed 0'}: "
          f"ox={o[0]*1000:.1f} oy={o[1]*1000:.1f} mm, drop={drop*1000:.0f} mm")
    if classic:
        print('classic fit (all directions equal weight, no depth scale)')
    elif solve_scale:
        print(f"depth scale SOLVED: k={k:.4f} (camera depth reads {(1 / k - 1) * 100:+.1f} %), "
              f"marker distances span {depth_range * 1000:.0f} mm")
    else:
        print(f"depth scale NOT solvable (marker distances span only {depth_range * 1000:.0f} mm, need "
              f">= {MIN_DEPTH_RANGE_SCALE_M * 1000:.0f}), assumed 1")
    print(f"RMS {result['rms_error_mm']:.1f} mm, leave-one-out {result['loo_error_mm']:.1f} mm, "
          f"worst {result['max_residual_mm']:.1f} mm")
    print(f"  across the view (image): RMS {result['rms_across_mm']:.1f} mm, leave-one-out "
          f"{result['loo_across_mm']:.1f} mm | depth: RMS {result['rms_depth_mm']:.1f} mm, leave-one-out "
          f"{result['loo_depth_mm']:.1f} mm")
    for i in range(n):
        print(f"  pair {i + 1}: {res[i]*1000:5.1f} mm  (across {across[i]*1000:4.1f}, depth {along[i]*1000:+5.1f})")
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
    ap.add_argument('--classic', action='store_true',
                    help='old solve: all directions weighted equally, no depth-scale estimate')
    a = ap.parse_args([x for x in sys.argv[1:] if not x.startswith('--ros-args')])
    if a.cmd == 'capture':
        capture(max_shift_px=a.max_shift)
    elif a.cmd == 'list':
        for i, p in enumerate(json.load(open(STORE))['pairs'] if os.path.exists(STORE) else []):
            x, y, z, u = p['xyzu']
            print(f"{i + 1}: X={x*1000:.1f} Y={y*1000:.1f} Z={z*1000:.1f} U={math.degrees(u):.1f}  cam={p['cam']}")
    elif a.cmd == 'undo':
        d = json.load(open(STORE)) if os.path.exists(STORE) else {'pairs': []}
        if not d['pairs']:
            sys.exit('nothing to undo: no pairs captured')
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
        solve(a.drop, a.out, T, frame, classic=a.classic)


if __name__ == '__main__':
    main()
