#!/usr/bin/env python3
"""Experiment 1 (detection distance accuracy): interactive measurement terminal.

Type the tape-measured mark (e.g. 1.25) and press Enter: the person's distance from the robot base is measured
for 5 s with live values, then summarised, appended to readings.csv and a camera snapshot is saved.
Enter alone repeats the previous mark, q quits.
Usage: python3 exp1_measure.py [output folder] [arm condition label]
"""
import csv
import math
import os
import statistics as st
import sys
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image, JointState


OUT = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/scara_experiments/exp1_2026-11-26')
ARM = sys.argv[2] if len(sys.argv) > 2 else 'aside'
CAM = (0.043, -1.624, 1.325)
DUR = 5.0
WAIT = 5  # s between Enter and the start of the measurement (time to walk to the mark)
HEADER = ['mark_m', 'trial', 'frames', 'detected', 'centre_median_m', 'centre_min_m', 'centre_max_m', 'centre_sd_mm',
          'closest_median_m', 'x_m', 'y_m', 'z_m', 'dir_deg', 'cam_dist_m', 'time', 'arm']
G, Y, R, B, D, N = '\033[92m', '\033[93m', '\033[91m', '\033[1m', '\033[2m', '\033[0m'


class Probe:
    def __init__(self, node, msg_type):
        self.lock = threading.Lock()
        self.active = False
        self.frames, self.dets, self.extra = 0, [], 0
        self.img, self.joints = None, None
        node.create_subscription(msg_type, '/perception/persons', self.on_persons, 10)
        node.create_subscription(Image, '/perception/debug_image', self.on_img, 2)
        node.create_subscription(JointState, '/joint_states', self.on_js, 5)

    def on_persons(self, m):
        if not self.active:
            return
        with self.lock:
            self.frames += 1
            ds = list(getattr(m, 'detections', getattr(m, 'objects', [])))
            if len(ds) > 1:
                self.extra += 1
            if ds:  # one reading per frame: the largest detection (the person on the mark)
                d = max(ds, key=lambda e: getattr(e, 'num_points', 0))
                self.dets.append((math.hypot(d.centroid.x, d.centroid.y),
                                  math.hypot(d.closest_point.x, d.closest_point.y),
                                  d.centroid.x, d.centroid.y, d.centroid.z))

    def on_img(self, m):
        self.img = m

    def on_js(self, m):
        self.joints = m

    def start(self):
        with self.lock:
            self.frames, self.dets, self.active, self.extra = 0, [], True, 0

    def stop(self):
        with self.lock:
            self.active = False
            return self.frames, list(self.dets)


def persons_type(node):
    from rosidl_runtime_py.utilities import get_message
    end = time.time() + 20
    while time.time() < end:
        t = dict(node.get_topic_names_and_types()).get('/perception/persons')
        if t:
            return get_message(t[0])
        time.sleep(0.5)
    sys.exit('No /perception/persons topic - is the camera session running?')


def main():
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, 'readings.csv')
    if not os.path.exists(path):
        csv.writer(open(path, 'w', newline='')).writerow(HEADER)
    rclpy.init()
    node = rclpy.create_node('exp1_measure')
    probe = Probe(node, persons_type(node))
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(1.0)

    print(f'{B}EXPERIMENT 1 - DETECTION DISTANCE ACCURACY{N}   {time.strftime("%Y-%m-%d %H:%M:%S")}')
    print(f'Distance = horizontal distance from the floor point under the robot base axis (J1).')
    if probe.joints:
        j = probe.joints.position
        print(f'Robot arm (condition "{ARM}"): J1 {math.degrees(j[0]):.1f} deg, J2 {math.degrees(j[1]):.1f} deg, '
              f'Z {j[2]:.3f} m')
    print(f'Results: {path}\n')
    last = None
    while True:
        try:
            s = input(f'{B}Mark in m{N} (Enter = {last if last else "-"}, q = quit): ').strip().lower()
        except EOFError:
            break
        if s == 'q':
            break
        mark = s or last
        try:
            float(mark)
        except (TypeError, ValueError):
            print('  type a number, e.g. 1.25')
            continue
        last = mark
        rows = list(csv.reader(open(path)))
        trial = 1 + sum(1 for r in rows[1:] if r and r[0] == mark and (len(r) < 16 or r[15] == ARM))
        print(f'  {B}MARK {mark} m - trial {trial}{N}: go to the mark, hands at your sides, stand still.')
        for k in range(WAIT, 0, -1):
            print(f'    {Y}get into position ... {k}{N}')
            time.sleep(1.0)
        print(f'    {G}MEASURING {DUR:.0f} s - stand still{N}')
        probe.start()
        t0 = time.time()
        while time.time() - t0 < DUR:
            time.sleep(1.0)
            with probe.lock:
                f, ds = probe.frames, list(probe.dets)
            if ds:
                print(f'    t={time.time() - t0:3.0f} s  frames {f:3d}  detected {len(ds):3d}  '
                      f'centre {ds[-1][0]:.3f} m  closest {ds[-1][1]:.3f} m')
            else:
                print(f'    t={time.time() - t0:3.0f} s  frames {f:3d}  {R}no person detected{N}')
        frames, ds = probe.stop()
        stamp = time.strftime('%H:%M:%S')
        row = [mark, trial, frames, len(ds)]
        if ds:
            c = [d[0] for d in ds]
            p = [d[1] for d in ds]
            X, Yy, Z = (st.median(d[i] for d in ds) for i in (2, 3, 4))
            m = float(mark)
            rate = 100 * len(ds) / max(frames, 1)
            col = G if rate >= 90 else Y if rate >= 60 else R
            row += [f'{st.median(c):.3f}', f'{min(c):.3f}', f'{max(c):.3f}', f'{st.pstdev(c) * 1000:.0f}',
                    f'{st.median(p):.3f}', f'{X:.3f}', f'{Yy:.3f}', f'{Z:.3f}', f'{math.degrees(math.atan2(Yy, X)):.0f}',
                    f'{math.dist((X, Yy, Z), CAM):.2f}']
            print(f'  {B}RESULT{N}  tape {m:.2f} m | detected {col}{len(ds)}/{frames} frames ({rate:.0f} %){N}' +
                  (f'  {Y}(2+ people in {probe.extra} frames - largest one used){N}' if probe.extra else ''))
            print(f'          closest body point {B}{st.median(p):.3f} m{N}  (error {st.median(p) - m:+.3f} m)')
            print(f'          body centre        {st.median(c):.3f} m  (error {st.median(c) - m:+.3f} m, '
                  f'range {min(c):.3f}-{max(c):.3f}, sd {st.pstdev(c) * 1000:.0f} mm)')
            print(f'          position x {X:+.3f}  y {Yy:+.3f} m, direction {math.degrees(math.atan2(Yy, X)):.0f} deg, '
                  f'{math.dist((X, Yy, Z), CAM):.2f} m from the camera')
        else:
            row += [''] * 10
            print(f'  {B}RESULT{N}  tape {mark} m | {R}NO PERSON DETECTED in {frames} frames{N}')
        row += [stamp, ARM]
        csv.writer(open(path, 'a', newline='')).writerow(row)
        if probe.img is not None:
            img = CvBridge().imgmsg_to_cv2(probe.img, 'bgr8')
            txt = (f'Exp1 mark {mark} m  t{trial}  arm {ARM}  closest {row[8] or "-"}  centre {row[4] or "-"} m  '
                   f'{time.strftime("%d-%m-%Y")} {stamp}')
            cv2.rectangle(img, (0, img.shape[0] - 28), (img.shape[1], img.shape[0]), (0, 0, 0), -1)
            cv2.putText(img, txt, (8, img.shape[0] - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
            name = f'snap_{float(mark):.2f}m_{ARM}_t{trial}.jpg'
            cv2.imwrite(os.path.join(OUT, name), img)
            print(f'  {D}saved: readings.csv row + {name} at {stamp}{N}\n')
    print('Finished. Results in', path)
    sys.stdout.flush()
    os._exit(0)  # skip the rclpy/executor teardown, which aborted at exit ("terminate called ...")


if __name__ == '__main__':
    main()
