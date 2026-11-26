"""Guided, automatic camera calibration for students: no second terminal, no commands per pose.

  ros2 run scara_calibration auto_calib            # calibration session (calibrate.launch.py) must be running
  ros2 run scara_calibration auto_calib empty-check  # after re-learning the background: is the empty cell GREEN?

How it works: the tool watches the robot position (PLC) and the camera. Whenever the robot has stood still for
STILL_S at a NEW spot and the marker is visible, it measures for 3 s and stores the pose, using exactly the same
checks as `marker_offset_calib capture`. Jog the robot from pose to pose (12-18 poses, vary the tool angle U).
It finishes by itself after --target poses (or press Enter), drops clear outliers, solves, gives a verdict
(GOOD / OK / REDO) and - unless REDO - saves ~/scara_calibration.yaml (old one backed up) and writes the depth
scale into scara_perception/config/perception.yaml (source and installed copy).
Exit code 0 = calibration saved, 2 = REDO (nothing overwritten), 1 = aborted / error.
"""
import argparse
import collections
import json
import math
import os
import re
import select
import shutil
import sys
import time

import numpy as np

from . import marker_offset_calib as mc

STILL_S = 2.0                  # robot must be still this long before a pose is measured
STILL_TOL_M = 0.0005           # ... within 0.5 mm
STILL_TOL_RAD = math.radians(0.2)
NEW_POSE_M = 0.03              # a pose counts as new if >= 30 mm away from every stored pose ...
NEW_POSE_RAD = math.radians(15)  # ... or the tool is turned >= 15 deg
WINDOW_S = 3.0
MIN_POSES = 8
OUTLIER_MM = 40.0              # a pose is dropped if its error is > max(40 mm, 2.5 x median error)
OUTLIER_FACTOR = 2.5
OUT = os.path.expanduser('~/scara_calibration.yaml')

# ---------------------------------------------------------------- pure helpers (unit-tested)


def is_still(poses):
    """poses: [[x, y, z, u], ...] over the last STILL_S seconds."""
    if len(poses) < 5:
        return False
    P = np.asarray(poses)
    return np.ptp(P[:, :3], 0).max() <= STILL_TOL_M and np.ptp(P[:, 3]) <= STILL_TOL_RAD


def ang_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def is_new_pose(p, others):
    """True if p is far enough (position or tool angle) from every pose in `others`."""
    for q in others:
        if math.dist(p[:3], q[:3]) < NEW_POSE_M and ang_diff(p[3], q[3]) < NEW_POSE_RAD:
            return False
    return True


def drop_outliers(cam, xyzu, drop, solver=None, min_keep=10):
    """Repeatedly remove the worst pose while it is far worse than the rest. Returns (kept indices, dropped
    indices). solver(cam, xyzu) -> residuals [m]; default = the weighted fit used by `solve`."""
    if solver is None:
        def solver(c, x):
            solve_offset = mc.circular_span_deg(x[:, 3]) >= 20
            solve_scale = float(np.ptp(np.linalg.norm(c, axis=1))) >= mc.MIN_DEPTH_RANGE_SCALE_M
            _, _, _, _, across, along = mc.fit_weighted(c, x, drop, solve_offset, solve_scale=solve_scale)
            return np.hypot(across, along)
    keep = list(range(len(cam)))
    dropped = []
    while len(keep) > min_keep:
        res = solver(cam[keep], xyzu[keep]) * 1000
        worst = int(np.argmax(res))
        if res[worst] <= max(OUTLIER_MM, OUTLIER_FACTOR * float(np.median(res))):
            break
        trial = keep[:worst] + keep[worst + 1:]
        if mc.circular_span_deg(xyzu[trial, 3]) < 20:      # never drop the pose that keeps U varied
            break
        dropped.append(keep[worst])
        keep = trial
    return keep, dropped


def verdict(result):
    """('GOOD' | 'OK' | 'REDO', [reasons in plain words])."""
    a, d, n, k = result['loo_across_mm'], result['loo_depth_mm'], result['num_points'], result['depth_scale']
    reasons = []
    if n < MIN_POSES:
        reasons.append(f'only {n} poses (need at least {MIN_POSES})')
    if not result['offset_solved']:
        reasons.append('the tool angle U hardly changed between poses (needs >= 20 deg spread)')
    if not result['depth_scale_solved']:
        reasons.append('all poses at almost the same distance from the camera - add near and far poses')
    if not 0.95 <= k <= 1.05:
        reasons.append(f'depth scale {k:.3f} is implausible (expected 0.95 - 1.05)')
    if reasons or a > 10 or d > 30:
        if a > 10 or d > 30:
            reasons.append(f'error too large ({a:.1f} mm sideways, {d:.1f} mm in depth; limits 10 / 30 mm) - '
                           'did the camera or the marker move?')
        return 'REDO', reasons
    if a <= 6 and d <= 20 and n >= 12:
        return 'GOOD', []
    if n < 12:
        reasons.append(f'{n} poses - 12 or more give a more reliable result')
    if a > 6 or d > 20:
        reasons.append(f'error {a:.1f} mm sideways / {d:.1f} mm in depth (good: <= 6 / 20 mm)')
    return 'OK', reasons


def update_depth_scale_text(text, k, stamp):
    """Set every `depth_scale: <number>` in perception.yaml to k and refresh the explanatory comment."""
    new, n = re.subn(r'(depth_scale:\s*)[0-9.]+', lambda m: f'{m.group(1)}{k:.3f}', text)
    new = re.sub(r'camera depth reads [+-]?[0-9.]+ % long: from calibration [0-9-]+ [0-9:]+',
                 f'camera depth reads {(1 / k - 1) * 100:.1f} % long: from calibration {stamp}', new)
    return new, n


def perception_yaml_paths():
    """Source and installed copies of scara_perception/config/perception.yaml (the install is a copy)."""
    paths = []
    try:
        from ament_index_python.packages import get_package_share_directory
        inst = os.path.join(get_package_share_directory('scara_perception'), 'config', 'perception.yaml')
        paths.append(inst)
        ws = inst.split('/install/')[0]
        src = os.path.join(ws, 'src', 'scara_perception', 'config', 'perception.yaml')
        if os.path.exists(src):
            paths.append(src)
    except Exception:  # noqa: BLE001
        pass
    return [p for p in dict.fromkeys(os.path.realpath(p) for p in paths) if os.path.exists(p)]


# ---------------------------------------------------------------- interactive tool

def say(msg=''):
    sys.stdout.write('\r\033[K' + msg + '\n')
    sys.stdout.flush()


def status(msg):
    sys.stdout.write('\r\033[K' + msg)
    sys.stdout.flush()


def enter_pressed():
    """True once the person typed Enter in the terminal (never for a closed or non-terminal stdin)."""
    try:
        if not sys.stdin.isatty() or not select.select([sys.stdin], [], [], 0)[0]:
            return False
        return sys.stdin.readline() != ''
    except (OSError, ValueError):
        return False


def run(args):
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener

    say('=' * 66)
    say(' SCARA camera calibration - automatic mode')
    say('=' * 66)
    say(' 1. Marker (100 mm, ID 0) on the gripper, 80 mm below the flange, facing the camera,')
    say('    yellow cables tied back so nothing crosses its edge.')
    say(' 2. Nobody touches the CAMERA until the end.')
    say(' 3. Move the robot to a pose and LEAVE IT STILL - the tool captures by itself.')
    say('    Use 12-18 poses: both sides, near and far, high and low, tool angle U +-40 deg.')
    say(f' 4. It finishes after {args.target} poses, or press Enter when you are done.')
    say('')
    if not args.keep:
        if mc.load_pairs()['pairs'] and not args.yes:
            say('Old calibration poses exist - they will be backed up and a NEW calibration started.')
        stamp = time.strftime('.%Y%m%d-%H%M%S.bak')
        for f in (mc.STORE, mc.REF_IMAGE):
            if os.path.exists(f):
                os.rename(f, f + stamp)

    rclpy.init()
    node = rclpy.create_node('auto_calib')
    bridge = CvBridge()
    det = mc.make_detector()
    tfbuf = Buffer()
    TransformListener(tfbuf, node)
    st = {'info': None, 'depth': None, 'last_pose_t': 0.0, 'marker_t': 0.0, 'ncolor': 0, 'frame': None,
          'gray': None, 'win': None, 'npose': 0}
    poses = collections.deque()                     # (t, [x, y, z, u])

    def on_pose(m):
        now = time.monotonic()
        st['npose'] += 1
        poses.append((now, mc.pose_from_msg(m)))
        st['last_pose_t'] = now
        while poses and now - poses[0][0] > 6.0:
            poses.popleft()
        w = st['win']
        if w is not None:
            w['P'].append(mc.pose_from_msg(m))

    def on_color(msg):                    # keep only the newest frame; it is analysed in the main loop, so
        st['ncolor'] += 1                 # slow marker detection never starves the robot-position messages
        st['color'] = msg

    def process_color():
        msg, st['color'] = st.get('color'), None
        if msg is None or st['info'] is None or st['depth'] is None:
            return
        pt, uv, gray = mc.marker_sample(det, bridge, msg, st['depth'], st['info'], args.marker_id)
        st['gray'], st['frame'] = gray, msg.header.frame_id
        if pt is not None:
            st['marker_t'] = time.monotonic()
        w = st['win']
        if w is not None:
            w['ncolor'] += 1
            w['gray'] = gray
            if pt is not None:
                w['pts'].append(pt)
                w['uv'].append(uv)

    def spin():
        rclpy.spin_once(node, timeout_sec=0.02)
        for _ in range(100):              # drain everything that is waiting (cheap callbacks only)
            before = (st['npose'], st['ncolor'])
            rclpy.spin_once(node, timeout_sec=0)
            if (st['npose'], st['ncolor']) == before:
                break
        process_color()

    node.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: st.__setitem__('info', m),
                             qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/depth/image_raw', lambda m: st.__setitem__('depth', m),
                             qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/color/image_raw', on_color, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, '/robot/tcp_pose', on_pose, 10)

    # wait for every stream
    t0 = time.monotonic()
    while True:
        spin()
        missing = [n for n, ok in (('camera images', st['ncolor'] > 0), ('depth', st['depth'] is not None),
                                   ('camera info', st['info'] is not None),
                                   ('robot position from the PLC', time.monotonic() - st['last_pose_t'] < 1.0))
                   if not ok]
        if not missing:
            break
        if time.monotonic() - t0 > 60:
            say('ERROR: still no ' + ', '.join(missing) + ' after 60 s. Is the camera plugged in and the PLC '
                'reachable (Ethernet cable)? Close this window and start again.')
            return 1
        status(f'waiting for {", ".join(missing)} ... {time.monotonic() - t0:.0f} s')
    say('Camera and robot position OK - start moving the robot.')

    data = mc.load_pairs()
    tried = []                                       # poses already measured (stored or rejected)
    done_reason = None
    last_status = 0.0
    try:
        while True:
            spin()
            now = time.monotonic()
            n = len(data['pairs'])
            if n >= args.target:
                done_reason = f'{n} poses captured'
                break
            if enter_pressed():
                done_reason = 'Enter pressed'
                break
            if now - st['last_pose_t'] > 2.0:
                status('no robot position from the PLC - check the Ethernet cable ...')
                continue
            w = st['win']
            if w is not None:
                if now - w['t0'] >= WINDOW_S:
                    st['win'] = None
                    try:
                        pair = mc.evaluate_window(w['pts'], w['uv'], w['P'], w['ncolor'], w['gray'],
                                                  st['frame'], data, ref_image=mc.REF_IMAGE)
                    except mc.CaptureRejected as e:
                        if 'moving' in str(e):        # robot left before the end: try again when it stops
                            continue
                        tried.append(w['pose'])
                        say(f'  not saved: {e}')
                        if 'CAMERA HAS MOVED' in str(e):
                            say('STOP: the camera moved. Fix it firmly and start the calibration again.')
                            return 1
                    else:
                        tried.append(w['pose'])
                        data['pairs'].append(pair)
                        json.dump(data, open(mc.STORE, 'w'), indent=1)
                        x, y, z, u = pair['xyzu']
                        dist = float(np.linalg.norm(pair['cam']))
                        say(f'  pose {len(data["pairs"]):2d} saved: X {x*1000:6.0f}  Y {y*1000:6.0f}  '
                            f'Z {z*1000:5.0f} mm  U {math.degrees(u):6.1f} deg  (marker {dist:.2f} m from camera)')
                continue
            recent = [p for t, p in poses if now - t <= STILL_S]
            still = is_still(recent) and poses and now - poses[0][0] >= STILL_S
            cur = recent[-1] if recent else None
            visible = now - st['marker_t'] < 0.5
            if still and cur is not None and is_new_pose(cur, tried):
                if visible:
                    st['nv_t'] = None
                    st['win'] = {'t0': now, 'pose': cur, 'pts': [], 'uv': [], 'P': [], 'ncolor': 0, 'gray': None}
                    status(f'measuring pose {n + 1} - keep the robot still ...')
                    continue
                st['nv_t'] = st.get('nv_t') or now
                if now - st['nv_t'] > 3.0:            # still at a new spot, marker hidden for 3 s
                    st['nv_t'] = None
                    tried.append(cur)
                    say('  marker NOT visible here - turn it towards the camera or try another pose')
            else:
                st['nv_t'] = None
            if now - last_status >= 0.5:
                last_status = now
                status(f'poses saved: {n}/{args.target} | robot: {"still" if still else "moving"} | '
                       f'marker: {"visible" if visible else "not visible"} | Enter = finish')
    except KeyboardInterrupt:
        say('aborted - nothing saved (poses are kept in ~/scara_calibration_pairs.json)')
        return 1

    say(f'Finished ({done_reason}). Calculating ...')
    link_T = None
    frame = data['pairs'][0]['frame'] if data['pairs'] else None
    if frame:
        from rclpy.duration import Duration
        from rclpy.time import Time
        t0 = time.monotonic()
        while link_T is None and time.monotonic() - t0 < 3.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                tf = tfbuf.lookup_transform('camera_link', frame, Time(), timeout=Duration(seconds=0.1))
                q, p = tf.transform.rotation, tf.transform.translation
                x, y, z, w = q.x, q.y, q.z, q.w
                link_T = np.eye(4)
                link_T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
                link_T[:3, 3] = [p.x, p.y, p.z]
            except Exception:  # noqa: BLE001
                pass
    node.destroy_node()
    rclpy.try_shutdown()
    return finish(data, args.drop, link_T, frame)


def finish(data, drop, link_T, frame, out=None):
    out = out or OUT
    pairs = data['pairs']
    if len(pairs) < MIN_POSES:
        say(f'RESULT: REDO - only {len(pairs)} poses saved, need at least {MIN_POSES}. Nothing was changed.')
        return 2
    if link_T is None:
        say('ERROR: camera frame transform not available - is the calibration session still running?')
        return 1
    cam = np.array([p['cam'] for p in pairs])
    xyzu = np.array([p['xyzu'] for p in pairs])
    keep, dropped = drop_outliers(cam, xyzu, drop)
    for i in dropped:
        say(f'  pose {i + 1} left out (much worse than the others)')
    result, info = mc.compute(cam[keep], xyzu[keep], drop, link_T, frame)
    grade, reasons = verdict(result)
    say('')
    say('=' * 66)
    say(f' RESULT: {grade}')
    say(f'   poses used: {result["num_points"]}   error: {result["loo_across_mm"]:.1f} mm sideways, '
        f'{result["loo_depth_mm"]:.1f} mm in depth')
    say(f'   camera at {np.round(result["translation"], 3).tolist()} m from the robot base, '
        f'depth scale {result["depth_scale"]:.3f}')
    for r in reasons:
        say(f'   - {r}')
    say('=' * 66)
    if grade == 'REDO':
        redo = os.path.expanduser('~/scara_calibration_REDO.yaml')
        mc.write_yaml(result, redo)
        say(f'Nothing was changed. (For checking: result written to {redo})')
        return 2
    if os.path.exists(out):
        backup = out.replace('.yaml', time.strftime('_%Y-%m-%d_%H%M.yaml'))
        shutil.copy2(out, backup)
        say(f'old calibration kept as {backup}')
    mc.write_yaml(result, out)
    say(f'calibration saved: {out}')
    stamp = time.strftime('%Y-%m-%d %H:%M')
    for path in perception_yaml_paths():
        text = open(path).read()
        new, n = update_depth_scale_text(text, result['depth_scale'], stamp)
        if n and new != text:
            open(path, 'w').write(new)
            say(f'depth scale {result["depth_scale"]:.3f} written to {path}')
    return 0


def empty_check(seconds=15.0):
    """After re-learning the background: the empty cell must stay GREEN."""
    import rclpy
    from scara_safety_msgs.msg import SafetyState
    rclpy.init()
    node = rclpy.create_node('auto_calib_empty_check')
    st = collections.Counter()
    seen = {'p': 0, 'o': 0}

    def cb(m):
        st[m.state] += 1
        seen['p'] = max(seen['p'], m.num_persons)
        seen['o'] = max(seen['o'], m.num_objects)
    node.create_subscription(SafetyState, '/safety/state', cb, 10)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
        status(f'checking the empty cell ... {seconds - (time.monotonic() - t0):.0f} s')
    node.destroy_node()
    rclpy.try_shutdown()
    total = sum(st.values())
    green = 100.0 * st[1] / total if total else 0.0
    say(f'empty cell: {green:.0f} % GREEN, persons seen {seen["p"]}, objects seen {seen["o"]}')
    if total and green >= 95:
        say('OK - the system is ready.')
        return 0
    say('NOT OK - something is still detected. Make sure nobody is in view and learn the background again.')
    return 2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', default='run', choices=['run', 'empty-check'])
    ap.add_argument('--target', type=int, default=18, help='finish automatically after this many poses')
    ap.add_argument('--drop', type=float, default=0.08, help='marker centre below the tool flange [m]')
    ap.add_argument('--marker-id', type=int, default=0)
    ap.add_argument('--keep', action='store_true', help='continue with the stored poses instead of starting new')
    ap.add_argument('-y', '--yes', action='store_true')
    a = ap.parse_args([x for x in sys.argv[1:] if not x.startswith('--ros-args')])
    if a.cmd == 'empty-check':
        sys.exit(empty_check())
    sys.exit(run(a))


if __name__ == '__main__':
    main()
