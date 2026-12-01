import time, cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
rclpy.init(); n = Node('cap_zones'); S = {}
n.create_subscription(Image, '/camera/color/image_raw', lambda m: S.__setitem__('m', m), QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
t = time.time()
while 'm' not in S and time.time() - t < 10: rclpy.spin_once(n, timeout_sec=0.1)
img = CvBridge().imgmsg_to_cv2(S['m'], 'bgr8'); cv2.imwrite('/tmp/claude-1000/-home-guerbej-SRA---Sensors-and-Robotic-Applications/b87fa432-4fb3-4a27-bd66-6bc3b6aef1a2/scratchpad/cap_raw.png', img)
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
# locate the dark cap: darkest strongly-blue blob
dark = cv2.inRange(hsv, (100, 80, 0), (130, 255, 110))
dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
cs, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
c = max(cs, key=cv2.contourArea); (cx, cy), r = cv2.minEnclosingCircle(c)
print(f'dark cap ~ centre ({cx:.0f},{cy:.0f}) radius {r:.0f} px')
yy, xx = np.mgrid[:hsv.shape[0], :hsv.shape[1]]; d = np.hypot(xx - cx, yy - cy)
for name, sel in (('cap core  r<0.7R', d < 0.7 * r), ('cap edge 0.7-0.95R', (d >= 0.7 * r) & (d < 0.95 * r)), ('ring 1.1-1.45R', (d > 1.1 * r) & (d < 1.45 * r))):
    px = hsv[sel]
    print(f'{name:20s} n={len(px):5d}  H p5/50/95 {np.percentile(px[:,0],5):5.0f}{np.percentile(px[:,0],50):5.0f}{np.percentile(px[:,0],95):5.0f}   '
          f'S {np.percentile(px[:,1],5):5.0f}{np.percentile(px[:,1],50):5.0f}{np.percentile(px[:,1],95):5.0f}   V {np.percentile(px[:,2],5):5.0f}{np.percentile(px[:,2],50):5.0f}{np.percentile(px[:,2],95):5.0f}')
