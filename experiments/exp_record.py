#!/usr/bin/env python3
"""Experiment recorder: guides the person through the trials of one experiment and records evidence.

  python3 experiments/exp_record.py 6            # Experiment 6: approach directions (8 directions x 2 trials)
  python3 experiments/exp_record.py 2            # Experiment 2: safety-zone intrusion (3 lines x 3 trials)

Needs a running camera session (camera link or cell_preview with camera + detection). Per trial it saves, in
~/scara_experiments/exp<N>_<date>/<trial>/:
  camera.mp4      camera view with YOLO boxes + overlay (time, trial, zone state, distance)  -> evidence video
  rviz.mp4        screen recording of the RViz window (if RViz is open and not covered)
  snap_*.jpg      photo at every zone change (GREEN -> YELLOW -> RED ...)
  state.csv       zone state 20 Hz: state, raw state, min distance to the arm, persons, objects, health
  detections.csv  every detection: person/object, centroid, closest point, distance from the robot base
  trial.json      trial name, direction, start/end time
Keys during the run: Enter = start / stop a trial, s = skip, r = redo the last trial, q = quit.
"""
import csv
import json
import math
import os
import select
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from scara_safety_msgs.msg import PersonArray, SafetyState
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, JointState

STATE_NAME = {0: 'FAULT', 1: 'GREEN', 2: 'YELLOW', 3: 'RED'}
STATE_BGR = {0: (180, 60, 150), 1: (60, 170, 60), 2: (0, 200, 240), 3: (40, 40, 220)}
MAX_TRIAL_S = 30.0
FPS = 10
START_DELAY_S = 10  # countdown after Enter before recording starts (time to walk to the start mark)

# Experiment 6: robot base frame. Front = walkway side (+Y, away from the camera), Rear = camera/wall side (-Y),
# Right = +X, Left = -X. Angle = direction of the walking line seen from the robot (deg, from +X).
DIRECTIONS = [('front', 90), ('front-right', 45), ('right', 0), ('rear-right', -45),
              ('rear', -90), ('rear-left', -135), ('left', 180), ('front-left', 135)]
PLANS = {6: [{'name': f'{d}_t{k}', 'direction': d, 'angle_deg': a,
              'instruction': f'Walk in along the {d.upper()} line ({a:+d} deg) from the far mark to the bench, '
                             f'stand 3 s, walk back out.'}
             for d, a in DIRECTIONS for k in (1, 2)],
         # Experiment 2: safety-zone intrusion with the default zones, on the three well-covered (walkway) lines
         2: [{'name': f'{d}_t{k}', 'direction': d, 'angle_deg': a,
              'instruction': f'Start at the far mark (>= 2.5 m from the base, GREEN) on the {d.upper()} line. Walk in '
                             f'at normal pace until RED, stop at the bench, stand 3 s, walk back out to the far mark.'}
             for d, a in [('front', 90), ('front-left', 135), ('front-right', 45)] for k in (1, 2, 3)],
         # Experiment 4: robot slowdown. Robot RUNNING; the person stops at the RED line, never at the bench.
         4: [{'name': f'{d}_t{k}', 'direction': d, 'angle_deg': a,
              'instruction': f'ROBOT RUNNING. Start at the far mark on the {d.upper()} line, walk in at normal pace and '
                             f'STOP AT THE RED LINE (1.0 m from the base - NOT at the bench). Stand 5 s, walk back out.'}
             for d, a in [('front', 90), ('front-left', 135)] for k in (1, 2, 3)]}
# Experiment 3: approach speed. Front line, floor marks every 0.5 m from 2.5 m; the laptop plays the pace.
PLANS[3] = [{'name': f'{v:.1f}mps_t{k}', 'direction': 'front', 'angle_deg': 90, 'speed_mps': v,
             'instruction': f'Stand on the 2.5 m mark (FRONT line). After 3 high clicks walk in at {v:.1f} m/s: reach '
                            f'the next 0.5 m mark on every click ({0.5 / v:.2f} s apart) until the bench, stand 3 s, walk out.',
             'max_s': 45.0 if v < 0.2 else MAX_TRIAL_S}
            for v in (0.2, 0.4, 0.6, 0.8, 1.0) for k in (1, 2)]
# Experiment 7: lighting. Same walk-in as Exp 2 on the front line, under different light (set by the team).
LIGHT = [('normal', 'room lights ON as usual'), ('dark', 'room lights OFF'),
         ('bright', 'extra strong light (lamp / torches) on the walker'),
         ('backlight', 'bright light BEHIND the walker, shining towards the camera')]
PLANS[7] = [{'name': f'{c}_t{k}', 'direction': 'front', 'angle_deg': 90, 'lighting': c,
             'instruction': f'LIGHTING: {d.upper()}. Start at the far mark (>= 2.5 m) on the FRONT line, walk in at normal '
                            f'pace until RED, stop at the bench, stand 3 s, walk back out.'}
            for c, d in LIGHT for k in (1, 2)]
# Experiment 5: zone size. Arm-following zone only (fixed base rings off): RED = s, YELLOW = s + 0.5 m from the arm.
PLANS[5] = [{'name': f'red{sz:.1f}_t{k}', 'direction': 'front', 'angle_deg': 90, 'red_m': sz, 'yellow_m': sz + 0.5,
             'instruction': f'ZONES: RED {sz:.1f} m / YELLOW {sz + 0.5:.1f} m from the ARM. Start at the far mark (>= 2.5 m) '
                            f'on the FRONT line, walk in at normal pace until RED, stop at the bench, stand 3 s, walk out.'}
            for sz in (0.4, 0.6, 0.8, 1.0) for k in (1, 2)]
# Experiment 9: conventional operation vs camera link. Robot RUNNING; gCamEnable is set in RC+ by the team.
PLANS[9] = [{'name': f'{c}_t{k}', 'direction': 'front', 'angle_deg': 90, 'condition': c,
             'instruction': f'{d} ROBOT RUNNING. Start at the far mark on the FRONT line, walk in at normal pace and '
                            f'STOP AT THE RED LINE (1.0 m from the base - NOT at the bench). Stand 5 s, walk back out.'}
            for c, d in (('conventional', 'RC+: gCamEnable = 0 (robot IGNORES the camera).'),
                         ('camera_link', 'RC+: gCamEnable = 1 (camera slows the robot).')) for k in (1, 2, 3)]
# Experiment 11: static vs dynamic zone, same 0.6 m safety distance. Robot RUNNING, camera link ON (gCamEnable = 1).
ZONE_SPECS = {'static': {'static': (1.2, 1.7), 'dynamic': None},     # rings: reach 0.6 m + 0.6 m (+0.5 for YELLOW)
              'dynamic': {'static': None, 'dynamic': (0.6, 1.1)}}    # around the arm: 0.6 m (+0.5 for YELLOW)
PLANS[11] = [{'name': f'{c}_t{k}', 'direction': 'front', 'angle_deg': 90, 'zone_mode': c, 'max_s': 40.0,
              'instruction': f'ZONES: {c.upper()}. ROBOT RUNNING, gCamEnable = 1. Start at the far mark on the FRONT line, '
                             f'walk to the 1.5 m mark, STAND THERE 15 s while the robot works, then walk back out.'}
             for c in ('static', 'dynamic') for k in (1, 2, 3)]
PLC_HOST = '192.168.1.5'


class ZoneSwitcher:
    """Experiment 5: replaces the running zone_monitor by one with the trial's zone sizes; restores the normal one."""
    def __init__(self, out):
        self.out, self.proc, self.size = out, None, None
        from ament_index_python.packages import get_package_share_directory
        import yaml
        self.yaml = yaml
        self.default = os.path.join(get_package_share_directory('scara_safety'), 'config', 'zones.yaml')

    def _stop_running(self):
        """Stop EVERY running zone_monitor (also the one behind a `ros2 run` wrapper, which does not pass SIGINT on)
        and wait until none is left, so that exactly one zone monitor publishes /safety/state."""
        def pids():
            out = subprocess.run(['pgrep', '-f', '^/usr/bin/python3 [^ ]*lib/scara_safety/zone_monitor --ros-args'], capture_output=True,
                                 text=True).stdout
            return [int(x) for x in out.split() if int(x) != os.getpid()]
        for pid in pids():
            try:
                os.kill(pid, 2)
            except ProcessLookupError:
                pass
        if self.proc is not None:
            try:
                self.proc.send_signal(2)
            except ProcessLookupError:
                pass
        for _ in range(40):
            if not pids():
                break
            time.sleep(0.25)
        for pid in pids():                      # still there after 10 s: terminate
            try:
                os.kill(pid, 15)
            except ProcessLookupError:
                pass
        if self.proc is not None:
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
            self.proc = None
        time.sleep(1.0)

    def _start(self, path):
        cmd = ['ros2', 'run', 'scara_safety', 'zone_monitor', '--ros-args', '-p', f'zones_file:={path}']
        self.proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def use(self, red, yellow):
        return self.use_spec(f'red{red:.1f}', None, (red, yellow))

    def use_spec(self, tag, static, dynamic):
        """static / dynamic = (red, yellow) in m or None (off). Writes zones_<tag>.yaml and swaps the zone monitor."""
        if self.size == tag:
            return None
        cfg = self.yaml.safe_load(open(self.default))
        cfg['zones'] = [z for z in cfg['zones'] if z['level'] == 'GREEN']
        if static:
            for name, level, rad in (('red_core', 'RED', static[0]), ('yellow_ring', 'YELLOW', static[1])):
                cfg['zones'].append({'name': name, 'level': level, 'type': 'cylinder', 'radius': float(rad),
                                     'z_min': 0.0, 'z_max': 2.2})
        if dynamic:
            cfg['dynamic_arm_zone'].update(enabled=True, red_margin=float(dynamic[0]), yellow_margin=float(dynamic[1]))
        else:
            cfg['dynamic_arm_zone'].update(enabled=False)
        os.makedirs(self.out, exist_ok=True)
        path = os.path.join(self.out, f'zones_{tag}.yaml')
        self.yaml.safe_dump(cfg, open(path, 'w'), sort_keys=False)
        self._stop_running()
        self._start(path)
        self.size = tag
        return path

    def restore(self):
        if self.size is None:
            return
        self._stop_running()
        subprocess.Popen(['ros2', 'run', 'scara_safety', 'zone_monitor', '--ros-args', '-p',
                          f'zones_file:={self.default}'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
        print('Normal zones restored (RED 1.0 m / YELLOW 1.6 m from the base + arm margins 0.40 / 0.90 m).')


def click_track(speed, path):
    """WAV: 3 high count-in clicks, then one click per 0.5 m at the given speed (8 clicks)."""
    import wave
    import numpy as np
    rate, dt = 22050, 0.5 / speed
    ci = min(dt, 1.0)                      # count-in spacing (at most 1 s, so slow speeds don't wait long)
    times = [i * ci for i in range(3)] + [3 * ci + i * dt for i in range(8)]
    sig = np.zeros(int(rate * (times[-1] + 0.5)))
    for k, t in enumerate(times):
        f = 1400 if k < 3 else 800
        n = int(0.08 * rate)
        tone = 0.6 * np.sin(2 * np.pi * f * np.arange(n) / rate) * np.hanning(n)
        i = int(t * rate)
        sig[i:i + n] += tone
    with wave.open(path, 'wb') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate)
        w.writeframes((np.clip(sig, -1, 1) * 32000).astype('<i2').tobytes())


class Recorder:
    def __init__(self, node):
        self.node = node
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.state = None
        self.active = None
        node.create_subscription(SafetyState, '/safety/state', self.on_state, 20)
        node.create_subscription(PersonArray, '/perception/persons', self.on_det, 10)
        node.create_subscription(PersonArray, '/perception/objects', self.on_det, 10)
        node.create_subscription(Image, '/perception/debug_image', self.on_image, qos_profile_sensor_data)
        self.last_image_t = 0.0
        self.last_state_t = 0.0
        self.joints = None
        node.create_subscription(JointState, '/joint_states', self.on_js, 5)
        node.create_subscription(PoseStamped, '/robot/tcp_pose', self.on_tcp, 20)
        self.plc_reader = None

    def start_plc_reader(self):
        """Read D201 (robot input word 1: CAM_CLEAR = bit 15, CAM_ALIVE = bit 10) at 20 Hz. READ ONLY."""
        sys.path.insert(0, os.path.expanduser('~/scara_safety_ws/src/scara_plc_bridge'))
        from scara_plc_bridge.modbus_lite import ModbusTcpClient

        def loop():
            cli = ModbusTcpClient(PLC_HOST, 502, 1, 0.2)
            while True:
                try:
                    if not cli.connected:
                        cli.connect()
                    v = cli.read_holding_registers(201, 1)[0]
                    with self.lock:
                        a = self.active
                        if a is not None and a.get('w_plc') is not None:
                            a['w_plc'].writerow([round(time.time() - a['t0'], 3), v, (v >> 15) & 1, (v >> 10) & 1])
                except Exception:  # noqa: BLE001
                    cli.close()
                    time.sleep(0.5)
                time.sleep(0.05)
        self.plc_reader = threading.Thread(target=loop, daemon=True)
        self.plc_reader.start()

    def on_tcp(self, m):
        with self.lock:
            a = self.active
            if a is None or a.get('w_tcp') is None:
                return
            q = m.pose.orientation
            a['w_tcp'].writerow([round(time.time() - a['t0'], 3), round(m.pose.position.x * 1000, 2),
                                 round(m.pose.position.y * 1000, 2), round(m.pose.position.z * 1000, 2),
                                 round(math.degrees(2 * math.atan2(q.z, q.w)), 2)])

    def on_js(self, m):
        self.joints = m

    # ---- callbacks
    def on_state(self, m):
        self.last_state_t = time.time()
        with self.lock:
            self.state = m
            a = self.active
            if a is None:
                return
            t = time.time() - a['t0']
            a['w_state'].writerow([round(t, 3), m.state, m.raw_state, round(m.min_distance_m, 3), m.num_persons,
                                   m.num_objects, m.health_flags])
            if a['last_state'] != m.state:
                a['events'].append((round(t, 2), STATE_NAME.get(m.state, '?'), round(m.min_distance_m, 3)))
                a['snap_pending'] = STATE_NAME.get(m.state, '?')
                a['last_state'] = m.state

    def on_det(self, m):
        with self.lock:
            a = self.active
            if a is None:
                return
            t = time.time() - a['t0']
            age = time.time() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            for d in m.detections:
                a['w_det'].writerow([round(t, 3), d.label, round(d.centroid.x, 3), round(d.centroid.y, 3),
                                     round(d.centroid.z, 3), round(d.closest_point.x, 3), round(d.closest_point.y, 3),
                                     round(math.hypot(d.closest_point.x, d.closest_point.y), 3),
                                     round(math.hypot(d.centroid.x, d.centroid.y), 3), d.num_points,
                                     round(float(d.confidence), 3), round(age, 3), round(d.horizontal_radius, 3)])

    def on_image(self, m):
        self.last_image_t = time.time()
        with self.lock:
            a = self.active
            if a is None:
                return
            img = self.bridge.imgmsg_to_cv2(m, 'bgr8')
            st = self.state
            img = overlay(img, a['label'], st)
            if a['video'] is None:
                h, w = img.shape[:2]
                a['video'] = cv2.VideoWriter(os.path.join(a['dir'], 'camera.mp4'),
                                             cv2.VideoWriter_fourcc(*'mp4v'), FPS, (w, h))
            # keep video time = wall time: repeat the frame until the video has caught up
            due = int((time.time() - a['t0']) * FPS) + 1
            while a['frames'] < due:
                a['video'].write(img)
                a['frames'] += 1
            if a['snap_pending']:
                cv2.imwrite(os.path.join(a['dir'], f"snap_{time.time() - a['t0']:05.1f}s_{a['snap_pending']}.jpg"), img)
                a['snap_pending'] = None

    # ---- trial control
    def start(self, folder, label, meta):
        os.makedirs(folder, exist_ok=True)
        fs = open(os.path.join(folder, 'state.csv'), 'w', newline='')
        fd = open(os.path.join(folder, 'detections.csv'), 'w', newline='')
        ws, wd = csv.writer(fs), csv.writer(fd)
        ws.writerow(['t', 'state', 'raw_state', 'min_dist_arm', 'n_persons', 'n_objects', 'health'])
        wd.writerow(['t', 'label', 'cx', 'cy', 'cz', 'px', 'py', 'closest_dist_base', 'centroid_dist_base',
                     'points', 'confidence', 'data_age_s', 'body_radius'])
        if self.joints is not None:
            meta = dict(meta, joints=dict(zip(self.joints.name, [round(v, 5) for v in self.joints.position])))
        rviz = start_rviz_recording(os.path.join(folder, 'rviz.mp4'))
        extra = {'w_tcp': None, 'w_plc': None, 'ft': None, 'fp': None}
        if meta.get('experiment') in (4, 9, 11):
            extra['ft'] = open(os.path.join(folder, 'robot.csv'), 'w', newline='')
            extra['fp'] = open(os.path.join(folder, 'plc_bits.csv'), 'w', newline='')
            extra['w_tcp'], extra['w_plc'] = csv.writer(extra['ft']), csv.writer(extra['fp'])
            extra['w_tcp'].writerow(['t', 'x_mm', 'y_mm', 'z_mm', 'u_deg'])
            extra['w_plc'].writerow(['t', 'd201', 'cam_clear', 'cam_alive'])
        with self.lock:
            self.active = {**extra, 'dir': folder, 'label': label, 't0': time.time(), 'fs': fs, 'fd': fd, 'w_state': ws,
                           'w_det': wd, 'video': None, 'frames': 0, 'events': [], 'last_state': None,
                           'snap_pending': None, 'meta': meta, 'rviz': rviz}

    def stop(self):
        with self.lock:
            a, self.active = self.active, None
        if a is None:
            return None
        if a['video'] is not None:
            a['video'].release()
        a['fs'].close()
        a['fd'].close()
        for k in ('ft', 'fp'):
            if a.get(k):
                a[k].close()
        stop_rviz_recording(a['rviz'])
        meta = dict(a['meta'], start=time.strftime('%F %T', time.localtime(a['t0'])),
                    duration_s=round(time.time() - a['t0'], 1), state_changes=a['events'])
        json.dump(meta, open(os.path.join(a['dir'], 'trial.json'), 'w'), indent=1)
        return meta


def overlay(img, label, st):
    img = img.copy()
    h, w = img.shape[:2]
    s = st.state if st is not None else 0
    cv2.rectangle(img, (0, 0), (w, 34), STATE_BGR.get(s, (90, 90, 90)), -1)
    dist = f'{st.min_distance_m:.2f} m' if st is not None and st.min_distance_m >= 0 else '-'
    txt = (f"{time.strftime('%H:%M:%S')}.{int(time.time() * 10) % 10}  {label}  "
           f"{STATE_NAME.get(s, '?')}  arm dist {dist}  persons {st.num_persons if st else 0}")
    cv2.putText(img, txt, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return img


def rviz_window():
    try:
        out = subprocess.run(['xdotool', 'search', '--name', ' - RViz$'], capture_output=True, text=True, timeout=3)
        for wid in out.stdout.split():
            g = subprocess.run(['xdotool', 'getwindowgeometry', '--shell', wid], capture_output=True, text=True,
                               timeout=3).stdout
            v = dict(line.split('=') for line in g.split())
            if int(v['WIDTH']) > 300:
                return int(v['X']), int(v['Y']), int(v['WIDTH']) // 2 * 2, int(v['HEIGHT']) // 2 * 2
    except Exception:  # noqa: BLE001
        pass
    return None


def start_rviz_recording(path):
    g = rviz_window()
    if g is None:
        return None
    x, y, w, h = g
    sw, sh = 1920, 1080
    w, h = min(w, sw - x) // 2 * 2, min(h, sh - y) // 2 * 2
    disp = os.environ.get('DISPLAY', ':0')
    return subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'x11grab', '-framerate', '10',
                             '-video_size', f'{w}x{h}', '-i', f'{disp}+{x},{y}', '-c:v', 'libx264', '-preset',
                             'ultrafast', '-pix_fmt', 'yuv420p', path], stdin=subprocess.PIPE,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def stop_rviz_recording(p):
    if p is None:
        return
    try:
        p.communicate(b'q', timeout=5)
    except Exception:  # noqa: BLE001
        p.kill()


def key(timeout):
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.readline().strip().lower() if r else None


def summary(folder):
    det = list(csv.DictReader(open(os.path.join(folder, 'detections.csv'))))
    st = list(csv.DictReader(open(os.path.join(folder, 'state.csv'))))
    pers = [d for d in det if d['label'] == 'person']
    far = max((float(d['centroid_dist_base']) for d in pers), default=None)
    first = {}
    for r in st:
        s = STATE_NAME.get(int(r['state']))
        if s in ('YELLOW', 'RED') and s not in first:
            first[s] = float(r['min_dist_arm'])
    return (f"person detected in {len(pers)} frames; seen out to {far:.2f} m from the base; " if far else
            'NO person detected; ') + ', '.join(f'{k} at {v:.2f} m from the arm' for k, v in first.items())


def main():
    exp = int(sys.argv[1]) if len(sys.argv) > 1 else 6
    plan = [dict(t, idx=k + 1) for k, t in enumerate(PLANS[exp])]
    out = os.path.expanduser(f"~/scara_experiments/exp{exp}_{time.strftime('%Y-%m-%d_%H%M')}")
    if len(sys.argv) > 3:  # redo selected trials into an existing folder: exp_record.py 4 <folder> 1,2
        out = os.path.expanduser(sys.argv[2].rstrip('/'))
        keep = {int(k) for k in sys.argv[3].split(',')}
        plan = [t for t in plan if t['idx'] in keep]
    rclpy.init()
    node = rclpy.create_node('exp_recorder')
    rec = Recorder(node)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()
    zones = ZoneSwitcher(out) if exp in (5, 11) else None
    print(f'Experiment {exp} - {len(plan)} trials. Evidence goes to {out}')
    if exp in (4, 9, 11):
        rec.start_plc_reader()
        print('Reading D201 (CAM_CLEAR / CAM_ALIVE) from the PLC, read only.')
    time.sleep(2.0)
    if time.time() - rec.last_state_t > 2 or time.time() - rec.last_image_t > 3:
        print('WARNING: no zone state or camera image yet - is the camera session running?')
    if rec.state is not None and rec.state.health_flags:
        print(f'WARNING: system health flags {rec.state.health_flags} (8 = no robot position from the PLC)')
    print('RViz screen recording:', 'ON' if rviz_window() else 'OFF (RViz window not found)')
    i = 0
    while i < len(plan):
        tr = plan[i]
        print('\n' + '=' * 70)
        print(f" Trial {tr['idx']}/{len(PLANS[exp])}:  {tr['name'].upper()}")
        print(f" {tr['instruction']}")
        print(' Phone: start filming and SAY the trial name. Laptop: Enter = start recording | s = skip | '
              'r = redo previous | q = quit')
        k = key(None)
        if k == 'q':
            break
        if k == 's':
            i += 1
            continue
        if k == 'r' and i > 0:
            i -= 1
            continue
        if tr.get('zone_mode') is not None:
            spec = ZONE_SPECS[tr['zone_mode']]
            path = zones.use_spec(tr['zone_mode'], spec['static'], spec['dynamic'])
            if path:
                print(f" switching zones to {tr['zone_mode'].upper()} ...")
                t_sw = time.time()
                time.sleep(3.0)
                while time.time() - t_sw < 20 and (time.time() - rec.last_state_t > 0.5 or
                                                   rec.state is None or rec.state.health_flags):
                    time.sleep(0.5)
                ok = time.time() - rec.last_state_t < 0.5 and rec.state is not None and not rec.state.health_flags
                print(' zones ready.' if ok else ' WARNING: no healthy zone state yet - check before walking')
            tr = dict(tr, zones_file=os.path.join(out, f"zones_{tr['zone_mode']}.yaml"))
        if tr.get('red_m') is not None:
            path = zones.use(tr['red_m'], tr['yellow_m'])
            if path:
                print(f" switching zones to RED {tr['red_m']:.1f} m / YELLOW {tr['yellow_m']:.1f} m from the arm ...")
                t_sw = time.time()
                time.sleep(3.0)
                while time.time() - t_sw < 20 and (time.time() - rec.last_state_t > 0.5 or
                                                   rec.state is None or rec.state.health_flags):
                    time.sleep(0.5)
                ok = time.time() - rec.last_state_t < 0.5 and rec.state is not None and not rec.state.health_flags
                print(' zones ready.' if ok else ' WARNING: no healthy zone state yet - check before walking')
            tr = dict(tr, zones_file=os.path.join(out, f"zones_red{tr['red_m']:.1f}.yaml"))  # Exp 5
        for c in range(START_DELAY_S, 0, -1):
            sys.stdout.write(f'\r Go to the start mark ... recording starts in {c:2d} s   ')
            sys.stdout.flush()
            time.sleep(1.0)
        print()
        folder = os.path.join(out, f"{tr['idx']:02d}_{tr['name']}")
        rec.start(folder, f"EXP{exp} {tr['name']}", dict(tr, experiment=exp, trial_index=tr['idx']))
        if tr.get('speed_mps'):
            wav = os.path.join(folder, 'pace_clicks.wav')
            click_track(tr['speed_mps'], wav)
            subprocess.Popen(['paplay', wav], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        limit = tr.get('max_s', MAX_TRIAL_S)
        print(f" RECORDING ... walk now. Enter = stop (auto-stop after {limit:.0f} s)")
        t0 = time.time()
        while time.time() - t0 < limit:
            k = key(0.2)
            if k is not None:
                break
            st = rec.state
            if st is not None:
                d = f'{st.min_distance_m:.2f} m' if st.min_distance_m >= 0 else '-'
                sys.stdout.write(f"\r   {time.time() - t0:4.1f} s  {STATE_NAME.get(st.state, '?'):6s}  "
                                 f"arm dist {d:7s} persons {st.num_persons}   ")
                sys.stdout.flush()
        rec.stop()
        print('\n saved: ' + summary(folder))
        i += 1
    if zones is not None:
        zones.restore()
    print(f'\nDone. Evidence in {out}\nGraphs:  python3 experiments/exp{exp}_analyze.py {out}')
    input('Press Enter to close.')
    ex.shutdown()
    spin_thread.join(timeout=3)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
