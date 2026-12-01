"""Operator window for the PBVS servo (separate process: the control node has no GUI).
Shows the pose overlay and /pbvs/servo/status. Keys: SPACE arm, s disarm, q disarm + close.
The only interaction with the servo is its ~/arm service (std_srvs/SetBool).
Parameter window_geometry 'x,y,width' (screen px; height follows the image): place/size the window, e.g. next to RViz.
"""
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool

WIN = 'PBVS servo  (SPACE arm, s disarm, q disarm + close)'


def main():
    rclpy.init()
    node = Node('pbvs_monitor')
    geo = str(node.declare_parameter('window_geometry', '').value).strip()
    if geo:
        gx, gy, gw = (int(v) for v in geo.split(','))
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WIN, gw, int(round(gw * 600 / 1320)))
        cv2.moveWindow(WIN, gx, gy)
        place = (gx, gy, 5)                     # window managers ignore a move before the window is shown: repeat
    else:
        cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
        place = None
    bridge = CvBridge()
    S = {'img': None, 'kv': {}, 'msg': 'SPACE to arm (robot will move), s to disarm', 't_status': 0.0, 'place': place}
    node.create_subscription(Image, '/perception/aruco/pose_debug_image', lambda m: S.__setitem__('img', m),
                             QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_status(m):
        if m.status:
            S['kv'] = {k.key: k.value for k in m.status[0].values}
            S['t_status'] = time.monotonic()
    node.create_subscription(DiagnosticArray, '/pbvs/servo/status', on_status, 10)
    cli = node.create_client(SetBool, '/pbvs_servo/arm')

    def call(arm):
        if not cli.service_is_ready():
            S['msg'] = 'pbvs_servo not available'
            return
        fut = cli.call_async(SetBool.Request(data=arm))
        fut.add_done_callback(lambda f: S.__setitem__('msg', f.result().message if f.result() else 'no answer'))

    try:
        while rclpy.ok():
            t_end = time.monotonic() + 0.03
            while time.monotonic() < t_end:
                rclpy.spin_once(node, timeout_sec=0.005)
            img = bridge.imgmsg_to_cv2(S['img'], 'bgr8') if S['img'] is not None else np.zeros((480, 640, 3), np.uint8)
            img = cv2.resize(img, (800, 600))
            kv = S['kv']
            armed = kv.get('armed') == 'True'
            stale = time.monotonic() - S['t_status'] > 0.5
            panel = np.full((600, 520, 3), 25, np.uint8)
            head = ('NO STATUS FROM pbvs_servo' if stale else ('ARMED: ROBOT MOVING' if armed else 'DISARMED'),
                    (0, 0, 255) if (armed or stale) else (0, 200, 255))
            L = [head,
                 (f"status {kv.get('status', '')}  {kv.get('stop_reason', '')}", (255, 255, 255)),
                 (f"disarm reason: {kv.get('disarm_reason', '')}", (200, 200, 200)),
                 (f"error [mm] x {kv.get('ex_mm', '-')}  y {kv.get('ey_mm', '-')}  z {kv.get('ez_mm', '-')}", (255, 255, 255)),
                 (f"tilt {kv.get('tilt_deg', '-')}  yaw {kv.get('yaw_deg', '-')}  total {kv.get('rot_err_deg', '-')} deg", (255, 255, 255)),
                 (f"dq [deg/s] {kv.get('dq_deg_s', '')}", (255, 255, 255)),
                 (f"camera travel {kv.get('camera_travel_mm', '-')} mm   armed {kv.get('armed_s', '-')} s", (255, 255, 255)),
                 (f"target: {kv.get('target_source', '-')}  (last seen {kv.get('blind_s', '-')} s ago)",
                  (0, 165, 255) if kv.get('target_source') == 'memory' else (200, 200, 200)),
                 (f"active: {kv.get('active_controllers', '')}"[:62], (200, 200, 200)),
                 (f"collision: {kv.get('collision', '-')}"[:62], (0, 220, 0) if kv.get('collision') == 'ok' else (0, 0, 255)),
                 (f"target z* = {kv.get('z_des_mm', '')} mm, centred, perpendicular", (255, 120, 230)),
                 ('', (0, 0, 0)), (S['msg'][:62], (0, 255, 255)), (S['msg'][62:124], (0, 255, 255)),
                 ('', (0, 0, 0)), ('SPACE arm   s disarm   q disarm + close', (150, 150, 150)),
                 ('Hand on the e-stop. Slider ~30 %.', (0, 165, 255))]
            for i, (txt, c) in enumerate(L):
                cv2.putText(panel, txt, (10, 30 + 32 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55 if i else 0.8, c, 2 if i == 0 else 1, cv2.LINE_AA)
            cv2.imshow(WIN, np.hstack([img, panel]))
            if S.get('place') and S['place'][2] > 0:
                cv2.moveWindow(WIN, S['place'][0], S['place'][1])
                S['place'] = (S['place'][0], S['place'][1], S['place'][2] - 1)
            k = cv2.waitKey(1) & 0xFF
            if k == 32:
                call(True)
            elif k == ord('s'):
                call(False)
            elif k in (ord('q'), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
                call(False)
                t_end = time.monotonic() + 0.5
                while time.monotonic() < t_end:
                    rclpy.spin_once(node, timeout_sec=0.05)
                break
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C, or launch shutting down
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
