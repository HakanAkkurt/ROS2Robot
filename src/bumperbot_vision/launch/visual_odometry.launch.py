from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    namespace = LaunchConfiguration("namespace")

    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="true")
    namespace_arg = DeclareLaunchArgument("namespace", default_value="leader")

    rtabmap_config = os.path.join(
        get_package_share_directory("bumperbot_vision"),
        "config",
        "rtabmap.yaml",
    )

    undistort_right = Node(
        package="bumperbot_vision",
        executable="undistort_image",
        name="undistort_image_right",
        output="screen",
        parameters=[{"camera_name": "right_camera", "use_sim_time": use_sim_time}],
    )

    undistort_left = Node(
        package="bumperbot_vision",
        executable="undistort_image",
        name="undistort_image_left",
        output="screen",
        parameters=[{"camera_name": "left_camera", "use_sim_time": use_sim_time}],
    )

    imu_filter = Node(
        package="imu_filter_madgwick",
        executable="imu_filter_madgwick_node",
        output="screen",
        parameters=[{
            "use_mag": False,
            "world_frame": "enu",
            "publish_tf": False,
            "use_sim_time": use_sim_time,
        }],
        remappings=[("imu/data_raw", "imu/out"),
                    ("imu/data", "imu/filtered")],
    )

    stereo_odometry = Node(
        package="rtabmap_odom",
        executable="stereo_odometry",
        name="stereo_odometry",
        output="screen",
        parameters=[
            rtabmap_config,
            {
                "use_sim_time": use_sim_time,
                "frame_id":       PythonExpression(["'", namespace, "/base_footprint'"]),
                "odom_frame_id":  PythonExpression(["'", namespace, "/odom'"]),
                "guess_frame_id": PythonExpression(["'", namespace, "/wheel_odom'"]),
            },
        ],
        remappings=[
            ("left/image_rect", "left_camera/image_rect"),
            ("right/image_rect", "right_camera/image_rect"),
            ("left/camera_info", "left_camera/camera_info"),
            ("right/camera_info", "right_camera/camera_info"),
            ("odom", "camera/odom"),
            ("imu", "imu/filtered"),
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        namespace_arg,
        undistort_right,
        undistort_left,
        imu_filter,
        stereo_odometry,
    ])