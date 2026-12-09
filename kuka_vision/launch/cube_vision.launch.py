import math

from launch import LaunchDescription
from launch_ros.actions import Node


IMAGE_TOPIC = "/world/empty/model/overhead_camera/link/camera_link/sensor/table_camera/image"
DEPTH_TOPIC = "/world/empty/model/overhead_camera/link/camera_link/sensor/table_camera/depth_image"


def generate_launch_description():
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            f"{IMAGE_TOPIC}@sensor_msgs/msg/Image[ignition.msgs.Image",
            f"{DEPTH_TOPIC}@sensor_msgs/msg/Image[ignition.msgs.Image",
        ],
        output="screen",
    )

    detector = Node(
        package="kuka_vision",
        executable="detect_cube",
        name="cube_detector",
        output="screen",
        parameters=[
            {
                "image_topic": IMAGE_TOPIC,
                "depth_topic": DEPTH_TOPIC,
                "position_topic": "/cube/position",
                "world_frame": "world",
                "camera_x": 3.5,
                "camera_y": 0.0,
                "camera_z": 1.5,
                "camera_pitch": 0.4,
                "camera_yaw": math.pi,
                "horizontal_fov": 1.2,
                "cube_size": 0.04,
                "cube_center_z": 0.02,
                "minimum_blob_area": 30.0,  # 1280x960 camera
                # Ignore red blobs larger than the cube (the quadcopter's red arms).
                "max_blob_extent": 0.08,
            }
        ],
    )

    gripper_detector = Node(
        package="kuka_vision",
        executable="detect_gripper",
        name="gripper_detector",
        output="screen",
        parameters=[
            {
                "image_topic": IMAGE_TOPIC,
                "depth_topic": DEPTH_TOPIC,
                "position_topic": "/gripper/position",
                "world_frame": "world",
                "camera_x": 3.5,
                "camera_y": 0.0,
                "camera_z": 1.5,
                "camera_pitch": 0.4,
                "camera_yaw": math.pi,
                "horizontal_fov": 1.2,
                "minimum_blob_area": 8,  # 1280x960 camera
                "tip_to_center": -0.035,
                "max_value": 60,
                # Ignore the black quadcopter (no effect when it is not spawned).
                "exclude_odom_topic": "/quadcopter/odom",
                "exclude_radius": 0.45,
                "exclude_max_height": 0.2,
            }
        ],
    )

    return LaunchDescription([bridge, detector, gripper_detector])
