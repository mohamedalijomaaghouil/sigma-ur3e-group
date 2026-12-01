"""Operator window for the quick live check, STEP BY STEP (ROS 2 sourced; called by quick_check.sh).
Shows the pose overlay with the current step on top. For each step: do what it says, hold still, press SPACE:
the window records HOLD_S seconds, shows the result of that step at once, then the next instruction.
Keys: SPACE/ENTER = record this step, q/ESC = close. The camera is on the robot flange: the ROBOT STAYS STILL.
phases.csv: one row per recorded step (start) and a 'wait' row when its hold ends (analyse.py uses them).
"""
import csv
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

OUT = sys.argv[1]
HOLD_S = 3.0
# Directions are those of the marker in the overlay image, so the expected signs do not depend on the mount.
# name, instruction, expected change vs 'still' (axis, sign) / 'rot' / None
STEPS = [
    ('still', 'Cube on its mark (tape it), marker centred and VALID. Press SPACE', None),
    ('teach', 'Do not touch: SPACE teaches the desired pose here', None),
    ('closer', 'Lift the marker ~10 cm CLOSER to the camera (box/book), hold, SPACE', (2, -1)),
    ('right', 'Cube back on the table, slid so the marker is ~10 cm RIGHT in the image, SPACE', (0, +1)),
    ('down', 'Slide it so the marker is ~10 cm DOWN in the image (from the mark), SPACE', (1, +1)),
    ('turn', 'Cube back on the mark, ROTATED ~30 deg on the table, SPACE', 'rot'),
    ('lost', 'COVER the marker completely with your hand, keep it covered, SPACE', 'lost'),
    ('recover', 'Uncover: cube back on the mark, original orientation, SPACE', 'desired'),
]
WIN = 'quick check, step by step  (SPACE record step, q close)'


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def angle_deg(Ra, Rb):
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))


rclpy.init()
node = Node('quick_check_guide')
bridge = CvBridge()
S = {'img': None, 'poses': [], 'n_status': 0, 'rec': False, 'desired': None}
q = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)


def on_pose(m):
    if S['rec']:
        p, o = m.pose.position, m.pose.orientation
        S['poses'].append((np.array([p.x, p.y, p.z]), quat_to_R([o.x, o.y, o.z, o.w])))


def on_status(m):
    if S['rec']:
        S['n_status'] += 1


def on_desired(m):
    p, o = m.pose.position, m.pose.orientation
    S['desired'] = (np.array([p.x, p.y, p.z]), quat_to_R([o.x, o.y, o.z, o.w]))


node.create_subscription(Image, '/perception/aruco/pose_debug_image',
                         lambda m: S.__setitem__('img', bridge.imgmsg_to_cv2(m, 'bgr8')),
                         QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE))
node.create_subscription(PoseStamped, '/perception/aruco/marker_pose', on_pose, q)
node.create_subscription(DiagnosticArray, '/perception/aruco/pose_status', on_status, q)
node.create_subscription(PoseStamped, '/perception/aruco/marker_pose_desired', on_desired,
                         QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL))
teach = node.create_client(Trigger, '/aruco_pose_estimator/teach_desired_pose')


def evaluate(name, expect, ref):
    """Immediate verdict for one recorded step (the full analysis is analyse.py)."""
    n, ns = len(S['poses']), max(S['n_status'], 1)
    valid = 100.0 * n / ns
    if expect == 'lost':
        ok = n == 0 and S['n_status'] > 0
        return ok, f'{name}: poses published {n}, status messages {S["n_status"]} (expected 0 poses)', None
    if n < 5:
        return False, f'{name}: only {n} valid poses ({valid:.0f} %)', None
    t = np.mean([p[0] for p in S['poses']], axis=0)
    R = S['poses'][len(S['poses']) // 2][1]
    cur = (t, R)
    head = f'{name}: t = [{1e3 * t[0]:.0f} {1e3 * t[1]:.0f} {1e3 * t[2]:.0f}] mm, valid {valid:.0f} %'
    if expect is None:
        return valid > 95, head, cur
    if expect == 'desired':
        if S['desired'] is None:
            return False, head + ', no desired pose received', cur
        d = 1e3 * np.linalg.norm(t - S['desired'][0])
        a = angle_deg(R, S['desired'][1])
        return valid > 95, head + f', to desired: {d:.0f} mm, {a:.1f} deg', cur
    dt = 1e3 * (t - ref[0])
    a = angle_deg(R, ref[1])
    txt = head + f', change [{dt[0]:.0f} {dt[1]:.0f} {dt[2]:.0f}] mm, {a:.1f} deg'
    if expect == 'rot':
        return a > 15, txt + ' (expect > 15 deg)', cur
    ax, sg = expect
    ok = np.sign(dt[ax]) == sg and abs(dt[ax]) > 30 and abs(dt[ax]) == np.abs(dt).max()
    return bool(ok), txt + f" (expect {'xyz'[ax]}{'+' if sg > 0 else '-'})", cur


def banner(img, lines):
    img = cv2.resize(img, None, fx=1.5, fy=1.5) if img is not None else np.zeros((720, 960, 3), np.uint8)
    cv2.rectangle(img, (0, 0), (img.shape[1], 24 + 30 * len(lines)), (20, 20, 20), -1)
    for i, (t, c) in enumerate(lines):
        cv2.putText(img, t, (10, 28 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.62, c, 2, cv2.LINE_AA)
    return img


f = open(f'{OUT}/phases.csv', 'w', newline='')
w = csv.writer(f)
w.writerow(['phase', 't_start_s', 'duration_s'])
res_lines, k_step, t_rec, ref, quit_ = [], 0, None, None, False
while rclpy.ok() and k_step < len(STEPS):
    rclpy.spin_once(node, timeout_sec=0.01)
    now = time.time()
    name, text, expect = STEPS[k_step]
    if S['rec'] and now - t_rec >= HOLD_S:
        S['rec'] = False
        w.writerow(['wait', f'{now:.3f}', 0])
        f.flush()
        ok, txt, cur = evaluate(name, expect, ref)
        if name == 'still' and cur is not None:
            ref = cur
        res_lines = ([(('OK    ' if ok else 'CHECK ') + txt, (80, 255, 80) if ok else (60, 60, 255))] + res_lines)[:4]
        print(('OK    ' if ok else 'CHECK ') + txt, flush=True)
        k_step += 1
        continue
    if S['rec']:
        top = [(f'{k_step + 1}/{len(STEPS)} {name.upper()}: RECORDING, hold still  {HOLD_S - (now - t_rec):.1f} s', (0, 220, 255))]
    else:
        top = [(f'{k_step + 1}/{len(STEPS)} {name.upper()}: {text}', (255, 255, 255))]
    cv2.imshow(WIN, banner(S['img'], top + res_lines))
    key = cv2.waitKey(1) & 0xFF
    if key in (ord('q'), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
        quit_ = True
        break
    if key in (32, 13, 10) and not S['rec']:
        if name == 'still' or ref is not None or expect in ('lost', 'desired') or name == 'teach':
            S.update(rec=True, poses=[], n_status=0)
            t_rec = now
            w.writerow([name, f'{now:.3f}', HOLD_S])
            f.flush()
            if name == 'teach':
                teach.call_async(Trigger.Request())
w.writerow(['end', f'{time.time():.3f}', 0])
f.close()
if not quit_:   # keep the last results on screen until a key is pressed
    t_end = time.time()
    while rclpy.ok() and time.time() - t_end < 30:
        rclpy.spin_once(node, timeout_sec=0.01)
        cv2.imshow(WIN, banner(S['img'], [('DONE: press any key to close', (255, 255, 255))] + res_lines))
        if (cv2.waitKey(1) & 0xFF) != 255 or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
print('>>> closed early (q)' if quit_ else '>>> DONE', flush=True)
cv2.destroyAllWindows()
node.destroy_node()
rclpy.shutdown()
