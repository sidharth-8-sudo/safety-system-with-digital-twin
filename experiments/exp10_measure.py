#!/usr/bin/env python3
"""Experiment 10 (RViz vs real robot): interactive measurement terminal.

Per pose: jog the robot in RC+, wait until it stands still, type what RC+ shows (World: X Y Z U, Joint: J1 J2 J3 J4).
The script averages 2 s of
  * /robot/tcp_pose   - X/Y/Z/U as the PLC reports it (D102..D109)
  * /joint_states     - joints computed by the bridge (these drive the RViz model)
  * TF base_link->tool0 - where the RViz model's flange is; plus the Tool 1 offset = the tool point RViz shows
and compares them with RC+. Saves readings.csv, an RViz screenshot and a camera snapshot per pose.
Usage: python3 exp10_measure.py [output folder]
"""
import csv
import math
import os
import re
import statistics as st
import subprocess
import sys
import threading
import time

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from tf2_ros import Buffer, TransformListener

OUT = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else f'~/scara_experiments/exp10_{time.strftime("%Y-%m-%d")}')
AVG_S = 2.0
HEADER = ['pose', 'time', 'label',
          'rc_x', 'rc_y', 'rc_z', 'rc_u', 'rc_j1', 'rc_j2', 'rc_j3', 'rc_j4',
          'plc_x', 'plc_y', 'plc_z', 'plc_u',
          'ros_j1', 'ros_j2', 'ros_j3', 'ros_j4',
          'rviz_tool_x', 'rviz_tool_y', 'rviz_flange_z_m',
          'err_plc_xy_mm', 'err_rviz_xy_mm', 'err_j1', 'err_j2', 'err_j3_mm', 'err_j4', 'samples', 'moving_mm']
G, Y, R, B, D, N = '\033[92m', '\033[93m', '\033[91m', '\033[1m', '\033[2m', '\033[0m'


def tool_offset():
    p = os.path.join(get_package_share_directory('scara_plc_bridge'), 'config', 'plc_bridge.yaml')
    return yaml.safe_load(open(p))['plc_bridge']['ros__parameters'].get('tool_offset_mm', [0.0, 0.0])


class Probe:
    def __init__(self, node):
        self.lock = threading.Lock()
        self.tcp, self.js, self.img = [], [], None
        self.active = False
        node.create_subscription(PoseStamped, '/robot/tcp_pose', self.on_tcp, 10)
        node.create_subscription(JointState, '/joint_states', self.on_js, 10)
        node.create_subscription(Image, '/perception/debug_image', self.on_img, qos_profile_sensor_data)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, node)

    def on_tcp(self, m):
        if self.active:
            q = m.pose.orientation
            with self.lock:
                self.tcp.append((m.pose.position.x * 1000, m.pose.position.y * 1000, m.pose.position.z * 1000,
                                 math.degrees(2 * math.atan2(q.z, q.w))))

    def on_js(self, m):
        if self.active:
            try:
                idx = [m.name.index(f'joint{i}') for i in range(1, 5)]
            except ValueError:
                return
            with self.lock:
                self.js.append([m.position[i] for i in idx])

    def on_img(self, m):
        self.img = m

    def tool0(self):
        try:
            t = self.tf.lookup_transform('base_link', 'tool0', rclpy.time.Time())
            return t.transform.translation
        except Exception:  # noqa: BLE001
            return None


def nums(s, n):
    v = [float(x) for x in re.split(r'[,\s;]+', s.strip()) if x]
    if len(v) != n:
        raise ValueError
    return v


def rviz_shot(path):
    try:
        out = subprocess.run(['xdotool', 'search', '--name', ' - RViz$'], capture_output=True, text=True, timeout=3)
        for wid in out.stdout.split():
            g = subprocess.run(['xdotool', 'getwindowgeometry', '--shell', wid], capture_output=True, text=True,
                               timeout=3).stdout
            v = dict(line.split('=') for line in g.split())
            if int(v['WIDTH']) > 300:
                # bring RViz to the front (the terminal may cover it), grab, then give the focus back
                back = subprocess.run(['xdotool', 'getactivewindow'], capture_output=True, text=True,
                                      timeout=3).stdout.strip()
                subprocess.run(['xdotool', 'windowactivate', wid], timeout=5, stderr=subprocess.DEVNULL)
                time.sleep(0.8)
                g = subprocess.run(['xdotool', 'getwindowgeometry', '--shell', wid], capture_output=True, text=True,
                                   timeout=3).stdout
                v = dict(line.split('=') for line in g.split())
                w, h = min(int(v['WIDTH']), 1920 - int(v['X'])) // 2 * 2, min(int(v['HEIGHT']), 1080 - int(v['Y'])) // 2 * 2
                subprocess.run(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'x11grab', '-video_size', f'{w}x{h}', '-i',
                                f"{os.environ.get('DISPLAY', ':0')}+{v['X']},{v['Y']}", '-frames:v', '1', path],
                               timeout=10)
                if back:
                    subprocess.run(['xdotool', 'windowactivate', back], timeout=5, stderr=subprocess.DEVNULL)
                return os.path.exists(path)
    except Exception:  # noqa: BLE001
        pass
    return False


def drop_last(path, out):
    """Move the last readings row and its pictures to <out>/scratched. Returns True if a row was removed."""
    rows = list(csv.reader(open(path)))
    if len(rows) < 2:
        return False
    last = rows.pop()
    csv.writer(open(path, 'w', newline='')).writerows(rows)
    sd = os.path.join(out, 'scratched')
    os.makedirs(sd, exist_ok=True)
    new = not os.path.exists(os.path.join(sd, 'readings_scratched.csv'))
    with open(os.path.join(sd, 'readings_scratched.csv'), 'a', newline='') as fh:
        if new:
            csv.writer(fh).writerow(rows[0])
        csv.writer(fh).writerow(last)
    p = int(last[0])
    for name in (f'rviz_pose{p:02d}.png', f'camera_pose{p:02d}.jpg'):
        if os.path.exists(os.path.join(out, name)):
            os.replace(os.path.join(out, name), os.path.join(sd, f'{time.strftime("%H%M%S")}_{name}'))
    return True


def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def main():
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, 'readings.csv')
    if not os.path.exists(path):
        csv.writer(open(path, 'w', newline='')).writerow(HEADER)
    tool = tool_offset()
    rclpy.init()
    node = rclpy.create_node('exp10_measure')
    pr = Probe(node)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(1.5)

    print(f'{B}EXPERIMENT 10 - RVIZ vs REAL ROBOT{N}   {time.strftime("%Y-%m-%d %H:%M:%S")}')
    print(f'Reference = RC+ display. Tool offset used by the bridge (Tool 1): X {tool[0]:+.3f}  Y {tool[1]:+.3f} mm')
    print(f'Results: {path}\n')
    pose = sum(1 for _ in open(path)) - 1
    while True:
        pose += 1
        print(f'{B}POSE {pose}{N}: jog the robot in RC+ to a new position and let it stand still.')
        try:
            lab = input(f'  short name for this pose (e.g. "left, low"; r = redo the previous pose; q = quit): ').strip()
            if lab.lower() == 'q':
                break
            if lab.lower() == 'r':
                if drop_last(path, OUT):
                    pose -= 2
                    print(f'  {Y}previous pose removed - measure it again{N}\n')
                else:
                    pose -= 1
                continue
            while True:
                try:
                    s = input(f'  RC+ {B}World{N}  X Y Z U  (mm mm mm deg, r = start this pose again): ')
                    if s.strip().lower() == 'r':
                        raise KeyboardInterrupt
                    rc_w = nums(s, 4)
                    break
                except ValueError:
                    print('    type 4 numbers, e.g.  250.3 -120.5 -50.0 35.2')
            while True:
                s = input(f'  RC+ {B}Joint{N}  J1 J2 J3 J4 (deg deg mm deg, Enter = skip, r = start this pose again): ')
                if s.strip().lower() == 'r':
                    raise KeyboardInterrupt
                if not s.strip():
                    rc_j = None
                    break
                try:
                    rc_j = nums(s, 4)
                    break
                except ValueError:
                    print('    type 4 numbers or just Enter')
        except EOFError:
            break
        except KeyboardInterrupt:
            print(f'\n  {Y}pose {pose} discarded - type it again{N}\n')
            pose -= 1
            continue
        print(f'    {G}MEASURING {AVG_S:.0f} s - keep the robot still{N}')
        with pr.lock:
            pr.tcp, pr.js = [], []
        pr.active = True
        time.sleep(AVG_S)
        pr.active = False
        tf = pr.tool0()
        with pr.lock:
            tcp, js = list(pr.tcp), list(pr.js)
        if not tcp or not js:
            print(f'  {R}no data from the PLC bridge (tcp {len(tcp)}, joints {len(js)}) - is the camera session '
                  f'running with joint_source:=plc?{N}\n')
            pose -= 1
            continue
        plc = [st.mean(v[i] for v in tcp) for i in range(4)]
        moving = max(math.dist(tcp[0][:2], v[:2]) for v in tcp)
        q = [st.mean(v[i] for v in js) for i in range(4)]
        qd = [math.degrees(q[0]), math.degrees(q[1]), q[2] * 1000, math.degrees(q[3])]
        u = math.radians(plc[3])
        if tf is not None:
            tx = tf.x * 1000 + math.cos(u) * tool[0] - math.sin(u) * tool[1]
            ty = tf.y * 1000 + math.sin(u) * tool[0] + math.cos(u) * tool[1]
        else:
            tx = ty = None
        e_plc = math.hypot(plc[0] - rc_w[0], plc[1] - rc_w[1])
        e_rv = math.hypot(tx - rc_w[0], ty - rc_w[1]) if tx is not None else None
        ej = ([angdiff(qd[0], rc_j[0]), angdiff(qd[1], rc_j[1]), qd[2] - rc_j[2], angdiff(qd[3], rc_j[3])]
              if rc_j else [None] * 4)

        def c(v, lim):
            return G if abs(v) <= lim else Y if abs(v) <= 3 * lim else R
        print(f'  {B}RESULT{N}  pose {pose} "{lab}"' + (f'  {Y}(robot moved {moving:.1f} mm while measuring){N}'
                                                       if moving > 0.5 else ''))
        print(f'          {"":14s}{"X mm":>10s}{"Y mm":>10s}{"Z mm":>10s}{"U deg":>10s}')
        print(f'          {"RC+":14s}' + ''.join(f'{v:10.2f}' for v in rc_w))
        print(f'          {"PLC (D102..)":14s}' + ''.join(f'{v:10.2f}' for v in plc))
        if tx is not None:
            print(f'          {"RViz tool pt":14s}{tx:10.2f}{ty:10.2f}')
        print(f'          PLC vs RC+ position error  {c(e_plc, 1)}{e_plc:.2f} mm{N}')
        if e_rv is not None:
            print(f'          {B}RViz vs RC+ position error {c(e_rv, 1)}{e_rv:.2f} mm{N}')
        print(f'          {"":14s}{"J1 deg":>10s}{"J2 deg":>10s}{"J3 mm":>10s}{"J4 deg":>10s}')
        if rc_j:
            print(f'          {"RC+":14s}' + ''.join(f'{v:10.2f}' for v in rc_j))
        print(f'          {"RViz (ROS)":14s}' + ''.join(f'{v:10.2f}' for v in qd))
        if rc_j:
            print(f'          {"error":14s}' + ''.join(f'{c(v, 0.1)}{v:10.3f}{N}' for v in ej))
        stamp = time.strftime('%H:%M:%S')
        f3 = lambda v: '' if v is None else f'{v:.3f}'  # noqa: E731
        row = ([pose, stamp, lab] + [f3(v) for v in rc_w] + [f3(v) for v in (rc_j or [None] * 4)] +
               [f3(v) for v in plc] + [f3(v) for v in qd] + [f3(tx), f3(ty), f3(tf.z if tf else None)] +
               [f3(e_plc), f3(e_rv)] + [f3(v) for v in ej] + [len(js), f3(moving)])
        csv.writer(open(path, 'a', newline='')).writerow(row)
        shots = []
        if rviz_shot(os.path.join(OUT, f'rviz_pose{pose:02d}.png')):
            shots.append(f'rviz_pose{pose:02d}.png')
        if pr.img is not None:
            img = CvBridge().imgmsg_to_cv2(pr.img, 'bgr8')
            txt = (f'Exp10 pose {pose} {lab}  RC+ X {rc_w[0]:.1f} Y {rc_w[1]:.1f}  RViz err '
                   f'{e_rv if e_rv is not None else float("nan"):.2f} mm  {time.strftime("%d-%m-%Y")} {stamp}')
            cv2.rectangle(img, (0, img.shape[0] - 28), (img.shape[1], img.shape[0]), (0, 0, 0), -1)
            cv2.putText(img, txt, (8, img.shape[0] - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
            cv2.imwrite(os.path.join(OUT, f'camera_pose{pose:02d}.jpg'), img)
            shots.append(f'camera_pose{pose:02d}.jpg')
        print(f'  {D}saved: readings.csv row + {" + ".join(shots)} at {stamp}{N}')
        print(f'  {D}Phone: take a photo of the robot and the RC+ screen now.{N}\n')
    print('Finished. Results in', path)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
