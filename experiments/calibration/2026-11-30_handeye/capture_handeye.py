"""Hand-eye sample capture (eye-in-hand, D435 on the flange, ArUco marker still). NO ROBOT COMMAND.
The operator moves the arm by hand (freedrive), releases it, and presses SPACE: the tool records 1 s and
keeps the sample only if the robot was still (all joints within 0.02 deg) and >= 75 % of the images gave a
valid marker pose. Keys: SPACE capture, d delete last, q finish. Saved after every capture to OUT/samples.json.
  python3 capture_handeye.py OUT_DIR KINEMATICS_YAML       (ROS 2 sourced; UR driver + aruco_pose running)
"""
import json
import math
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState

REPO = Path(__file__).resolve().parents[3]
for p in ('ur3e_control', 'ur3e_geometry'):
    sys.path.insert(0, str(REPO / 'ros2_ws' / 'src' / p))
import ur3e_control.core.ur3e_kinematics as K  # noqa: E402
from ur3e_geometry.transforms import angle_between, average_transforms, quat_to_matrix  # noqa: E402

OUT, KIN = Path(sys.argv[1]), sys.argv[2]
OUT.mkdir(parents=True, exist_ok=True)
K.load_calibration(KIN, K.preliminary_calibration_paths()[1])   # hand-eye unused here (FK only)
REC_S, STILL_DEG, MIN_VALID = 1.0, 0.02, 0.75
WIN = 'hand-eye capture (SPACE capture, d delete last, q finish) - NO ROBOT COMMAND'

rclpy.init()
node = Node('handeye_capture')
bridge = CvBridge()
S = {'img': None, 'js': deque(maxlen=2000), 'poses': deque(maxlen=300), 'status': deque(maxlen=300)}
now = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731
stamp = lambda h: h.stamp.sec + 1e-9 * h.stamp.nanosec  # noqa: E731
rel = QoSProfile(depth=20, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)


def on_js(m):
    d = dict(zip(m.name, m.position))
    if all(n in d for n in K.UR3E_JOINT_NAMES):
        S['js'].append((stamp(m.header), [d[n] for n in K.UR3E_JOINT_NAMES]))


def on_pose(m):
    p, o = m.pose.position, m.pose.orientation
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = quat_to_matrix([o.x, o.y, o.z, o.w]), [p.x, p.y, p.z]
    S['poses'].append((stamp(m.header), T))


def on_status(m):
    if m.status:
        kv = {k.key: k.value for k in m.status[0].values}
        S['status'].append((stamp(m.header), kv.get('valid') == 'True'))


node.create_subscription(JointState, '/joint_states', on_js, 50)
node.create_subscription(PoseStamped, '/perception/aruco/marker_pose', on_pose, rel)
node.create_subscription(DiagnosticArray, '/perception/aruco/pose_status', on_status, rel)
node.create_subscription(Image, '/perception/aruco/pose_debug_image', lambda m: S.__setitem__('img', m),
                         QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT))

samples = json.loads((OUT / 'samples.json').read_text()) if (OUT / 'samples.json').exists() else []
msg, msg_col, rec_until = 'Freedrive the arm, release it, press SPACE.', (255, 255, 255), None


def tool_R(q):
    return K.compute_ur3e_fk_base_link(list(q))[1]


def finish_capture(a, b):
    js = [q for t, q in S['js'] if a <= t <= b]
    ps = [T for t, T in S['poses'] if a <= t <= b]
    st = [v for t, v in S['status'] if a <= t <= b]
    if len(js) < 100:
        return False, f'REJECTED: only {len(js)} joint states (is the UR driver running?)'
    Q = np.degrees(np.array(js))
    jr = float(np.ptp(Q, axis=0).max())
    if jr > STILL_DEG:
        return False, f'REJECTED: robot moving ({jr:.3f} deg in 1 s); release the arm and wait'
    frac = len(ps) / max(len(st), 1)
    if len(ps) < 20 or frac < MIN_VALID:
        return False, f'REJECTED: marker valid in {100 * frac:.0f} % of images'
    Tm, tstd, rrms = average_transforms(ps)
    q = np.median(np.array(js), axis=0)
    Rt = tool_R(q)
    near = min([math.degrees(angle_between(Rt, tool_R(s['q_rad']))) for s in samples] or [999])
    samples.append(dict(q_rad=q.tolist(), T_cam_marker=Tm.tolist(), n_images=len(ps), valid_frac=round(frac, 3),
                        t_std_mm=(1e3 * np.asarray(tstd)).round(3).tolist(), rot_rms_deg=round(math.degrees(rrms), 3),
                        joint_range_deg=round(jr, 4), wall_time=time.strftime('%H:%M:%S')))
    (OUT / 'samples.json').write_text(json.dumps(samples, indent=1))
    hint = '' if near > 10 else f'  (only {near:.0f} deg from another sample: rotate more)'
    return True, (f'sample {len(samples)} OK: marker at {1e3 * np.linalg.norm(Tm[:3, 3]):.0f} mm, '
                  f'tilt {math.degrees(math.acos(min(1, abs(Tm[2, 2])))):.0f} deg, nearest {near:.0f} deg{hint}')


while rclpy.ok():
    t_end = time.monotonic() + 0.025          # drain callbacks (500 Hz joint states) between ~30 Hz redraws
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.002)
    t = now()
    if rec_until is not None and t >= rec_until:
        ok, msg = finish_capture(rec_until - REC_S, rec_until)
        msg_col, rec_until = ((80, 255, 80) if ok else (60, 60, 255)), None
    img = bridge.imgmsg_to_cv2(S['img'], 'bgr8') if S['img'] is not None else np.zeros((480, 640, 3), np.uint8)
    img = cv2.resize(img, (960, 720))
    js_age = (t - S['js'][-1][0]) * 1e3 if S['js'] else float('nan')
    lines = [(f'samples: {len(samples)}  (target 12-15, large rotations 30-60 deg, tilts in several directions)', (255, 255, 255)),
             ('RECORDING: keep still...' if rec_until else msg, (0, 220, 255) if rec_until else msg_col),
             (f'joint states age {js_age:.0f} ms   NO ROBOT COMMAND (freedrive only)', (200, 200, 200))]
    cv2.rectangle(img, (0, 0), (960, 30 + 30 * len(lines)), (20, 20, 20), -1)
    for i, (txt, c) in enumerate(lines):
        cv2.putText(img, txt, (10, 28 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.62, c, 2, cv2.LINE_AA)
    cv2.imshow(WIN, img)
    k = cv2.waitKey(1) & 0xFF
    if k in (ord('q'), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
        break
    if k in (32, 13) and rec_until is None:
        rec_until, msg = t + REC_S, ''
    if k == ord('d') and samples and rec_until is None:
        samples.pop()
        (OUT / 'samples.json').write_text(json.dumps(samples, indent=1))
        msg, msg_col = f'deleted last sample ({len(samples)} left)', (0, 220, 255)
print(f'{len(samples)} samples in {OUT / "samples.json"}')
cv2.destroyAllWindows()
node.destroy_node()
rclpy.shutdown()
