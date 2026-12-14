import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


IMAGE_TOPIC = "/overhead_camera/image"
DEPTH_TOPIC = "/overhead_camera/depth_image"


def generate_launch_description():
    # Empty: camera always on. A topic (std_msgs/Bool): on only while it says true
    enable_topic = ParameterValue(LaunchConfiguration("camera_enable_topic"), value_type=str)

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
                "enable_topic": enable_topic,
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
                "enable_topic": enable_topic,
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
                "exclude_pose_topic": "/quadcopter/tray_pose",
                "exclude_radius": 0.45,
                "exclude_max_height": 0.2,
            }
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("camera_enable_topic", default_value=""),
        bridge, detector, gripper_detector])
