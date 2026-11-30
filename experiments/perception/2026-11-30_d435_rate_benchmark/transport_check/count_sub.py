import sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
rel = sys.argv[1]
rclpy.init(); n = Node('count_' + rel)
q = QoSProfile(depth=int(sys.argv[2]), history=HistoryPolicy.KEEP_LAST,
               reliability=ReliabilityPolicy.RELIABLE if rel == 'reliable' else ReliabilityPolicy.BEST_EFFORT)
c = {'img': 0, 'info': 0}; ages = []
def on_img(m):
    c['img'] += 1; ages.append(time.time() - (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec))
n.create_subscription(Image, '/camera/color/image_raw', on_img, q)
n.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: c.__setitem__('info', c['info'] + 1), 10)
t = time.time()
while time.time() - t < 2: rclpy.spin_once(n, timeout_sec=0.05)
c.update(img=0, info=0); ages.clear(); t = time.time()
while time.time() - t < 12: rclpy.spin_once(n, timeout_sec=0.05)
dt = time.time() - t; ages.sort()
print(f'{rel:12s} depth {sys.argv[2]}: images {c["img"]/dt:5.1f} Hz, camera_info {c["info"]/dt:5.1f} Hz, image age median {1e3*ages[len(ages)//2]:.1f} ms', flush=True)
