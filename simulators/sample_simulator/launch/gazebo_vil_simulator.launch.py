import os.path as osp
from typing import Tuple

from ament_index_python.packages import get_package_share_directory
from common_python.launch_util import get_frame_ids_and_topic_names
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_bridge_node(context: LaunchContext) -> Tuple[Node, ...]:
    """Create the odom_to_gazebo_bridge node with typed parameters."""
    FRAME_IDS, TOPIC_NAMES = get_frame_ids_and_topic_names()
    enable_restamp = (
        LaunchConfiguration("enable_image_restamp").perform(context).lower() == "true"
    )
    return (
        Node(
            package="sample_simulator",
            executable="odom_to_gazebo_bridge",
            name="odom_to_gazebo_bridge",
            namespace="/aiformula_simulator",
            output="screen",
            emulate_tty=True,
            parameters=[{
                "use_sim_time": False,
                "entity_name": LaunchConfiguration("entity_name").perform(context),
                "reference_frame": LaunchConfiguration("reference_frame").perform(context),
                "initial_x": float(LaunchConfiguration("initial_x").perform(context)),
                "initial_y": float(LaunchConfiguration("initial_y").perform(context)),
                "initial_z": float(LaunchConfiguration("initial_z").perform(context)),
                "initial_yaw": float(LaunchConfiguration("initial_yaw").perform(context)),
                "update_rate_hz": float(LaunchConfiguration("update_rate_hz").perform(context)),
                "enable_image_restamp": enable_restamp,
                "camera_frame_id": FRAME_IDS["zedx"]["left"],
            }],
            remappings=[
                ("sub_odom", TOPIC_NAMES["sensing"]["odometry"]["gyro"]),
                ("sub_image", "/aiformula_sensing/zed_node/gazebo_left_image/raw"),
                ("pub_image", TOPIC_NAMES["sensing"]["zedx"]["left_image"]["undistorted"]),
            ],
        ),
    )


def generate_launch_description() -> LaunchDescription:
    """Launch Gazebo VIL world and the Odom-to-Gazebo bridge node."""
    launch_args = (
        DeclareLaunchArgument(
            "world_name",
            default_value="shihou_course",
            description="World directory name under sample_simulator/worlds",
        ),
        DeclareLaunchArgument(
            "world_file",
            default_value="ai_car1_vil.model",
            description="World file name inside the world_name directory",
        ),
        DeclareLaunchArgument(
            "world_path",
            default_value=[
                osp.join(get_package_share_directory("sample_simulator"), "worlds", ""),
                LaunchConfiguration("world_name"),
                "/",
                LaunchConfiguration("world_file"),
            ],
            description="Full path to the Gazebo VIL world file",
        ),
        DeclareLaunchArgument(
            "use_gui",
            default_value="true",
            description="If true, launch gzclient GUI (set false to reduce CPU/GPU load)",
        ),
        DeclareLaunchArgument(
            "entity_name",
            default_value="ai_car1_vil",
            description="Target Gazebo model name to move with real-vehicle odometry",
        ),
        DeclareLaunchArgument(
            "reference_frame",
            default_value="world",
            description="Gazebo reference frame for /set_entity_state",
        ),
        DeclareLaunchArgument(
            "initial_x",
            default_value="0.0",
            description="Initial X offset in Gazebo world [m]",
        ),
        DeclareLaunchArgument(
            "initial_y",
            default_value="0.0",
            description="Initial Y offset in Gazebo world [m]",
        ),
        DeclareLaunchArgument(
            "initial_z",
            default_value="0.0",
            description="Initial Z offset in Gazebo world [m]",
        ),
        DeclareLaunchArgument(
            "initial_yaw",
            default_value="0.0",
            description="Initial yaw offset in Gazebo world [rad]",
        ),
        DeclareLaunchArgument(
            "update_rate_hz",
            default_value="30.0",
            description="Max rate to update Gazebo entity pose [Hz]",
        ),
        DeclareLaunchArgument(
            "enable_image_restamp",
            default_value="true",
            description="If true, restamp Gazebo camera images to wall clock and relay",
        ),
    )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("gazebo_ros"), "launch/gzserver.launch.py"),
        ),
        launch_arguments={
            "world": LaunchConfiguration("world_path"),
            "world_name": LaunchConfiguration("world_name"),
        }.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("gazebo_ros"), "launch/gzclient.launch.py"),
        ),
        condition=IfCondition(LaunchConfiguration("use_gui")),
    )

    odom_to_gazebo_bridge = OpaqueFunction(function=create_bridge_node)

    return LaunchDescription([
        *launch_args,
        gzserver,
        gzclient,
        odom_to_gazebo_bridge,
    ])
