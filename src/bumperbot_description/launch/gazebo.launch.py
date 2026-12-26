import os
from os import pathsep
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bumperbot_description = get_package_share_directory("bumperbot_description")

    # Arguments
    robot_name_arg = DeclareLaunchArgument(
        "robot_name",
        default_value="rosmaster_a1",
        description="Name of the entity in Gazebo"
    )

    # Added namespace argument
    namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="ROS namespace for topics and nodes"
    )

    model_path_expr = PythonExpression([
        "'", os.path.join(bumperbot_description, "urdf", ""), "' + '",
        LaunchConfiguration("robot_name"), ".urdf.xacro'"
    ])

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=model_path_expr,
        description="Absolute path to robot urdf file"
    )

    world_name_arg = DeclareLaunchArgument(name="world_name", default_value="empty")

    world_path = PathJoinSubstitution([
            bumperbot_description,
            "worlds",
            PythonExpression(expression=["'", LaunchConfiguration("world_name"), "'", " + '.world'"])
        ]
    )

    # Resource path setup for Gazebo
    env_model_path = str(Path(bumperbot_description).parent.resolve())
    env_model_path += pathsep + os.path.join(get_package_share_directory("bumperbot_description"), 'models')

    gazebo_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        env_model_path
    )

    ros_distro = os.environ["ROS_DISTRO"]
    is_ignition = "True" if ros_distro == "humble" else "False"

    # Robot Description using Xacro
    # Added namespace as an argument to xacro in case your URDF needs it for frame_prefixes
    robot_description = ParameterValue(Command([
            "xacro ",
            LaunchConfiguration("model"),
            " is_ignition:=", is_ignition,
            " namespace:=", LaunchConfiguration("namespace")
        ]),
        value_type=str
    )

    # Robot State Publisher - Now with frame_prefix to separate TF trees
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
            "frame_prefix": [LaunchConfiguration("namespace"), "/"]
        }]
    )

    # Gazebo Simulation
    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"]),
                launch_arguments={
                    "gz_args": PythonExpression(["'", world_path, " -v 4 -r'"])
                }.items()
             )

    # Spawn Node
    # We tell 'create' to look for the topic within the namespace
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "robot_description", # Will look in /<namespace>/robot_description
            "-name", LaunchConfiguration("robot_name")
        ],
    )

    # Gazebo Bridge
    # The bridge topics are also remapped to stay inside the namespace
    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            # "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            # "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"
            "/left_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/left_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/right_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/right_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"
        ],
        remappings=[
            ('/imu', 'imu/out'), # Relative path stays inside namespace
            ('/scan', 'scan'), 
            # ('/camera/image_raw', 'camera/image_raw'),
            # ('/camera/camera_info', 'camera/camera_info')
            ('/left_camera/image_raw', 'left_camera/image_raw'),
            ('/left_camera/camera_info', 'left_camera/camera_info'),
            ('/right_camera/image_raw', 'right_camera/image_raw'),
            ('/right_camera/camera_info', 'right_camera/camera_info')
        ]
    )

    return LaunchDescription([
        robot_name_arg,
        namespace_arg,
        model_arg,
        world_name_arg,
        gazebo_resource_path,
        robot_state_publisher_node,
        gazebo,
        gz_spawn_entity,
        gz_ros2_bridge
    ])