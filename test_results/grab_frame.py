import sys, rclpy, cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
T='/world/empty/model/overhead_camera/link/camera_link/sensor/table_camera/image'
rclpy.init(); n=Node('grab'); b=CvBridge(); done=[False]
def cb(m):
    cv2.imwrite(sys.argv[1], b.imgmsg_to_cv2(m,'bgr8')); done[0]=True
n.create_subscription(Image,T,cb,1)
while not done[0]: rclpy.spin_once(n,timeout_sec=1)
