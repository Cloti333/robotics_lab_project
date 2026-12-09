"""Offline debug: run the gripper detector pipeline on one RGB-D frame, save overlay."""
import sys, math, rclpy, cv2, numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from kuka_vision.camera_model import CameraModel, depth_to_meters
B='/world/empty/model/overhead_camera/link/camera_link/sensor/table_camera/'
rclpy.init(); n=Node('dbg'); br=CvBridge(); got={}
n.create_subscription(Image,B+'image',lambda m: got.__setitem__('rgb',m),1)
n.create_subscription(Image,B+'depth_image',lambda m: got.__setitem__('d',m),1)
while len(got)<2: rclpy.spin_once(n,timeout_sec=1)
rgb=br.imgmsg_to_cv2(got['rgb'],'rgb8'); d=depth_to_meters(br.imgmsg_to_cv2(got['d'],'passthrough'))
np.save(sys.argv[1]+'_rgb.npy',rgb); np.save(sys.argv[1]+'_depth.npy',d)
print('saved', rgb.shape, d.shape)
