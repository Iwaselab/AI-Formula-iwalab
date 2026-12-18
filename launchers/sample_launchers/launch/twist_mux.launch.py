import os.path as osp
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from common_python.launch_util import get_frame_ids_and_topic_names


def generate_launch_description():
    PACKAGE_NAME = "twist_mux"
    LAUNCHERS_DIR = get_package_share_directory("sample_launchers")
    FRAME_IDS, TOPIC_NAMES = get_frame_ids_and_topic_names()

    launch_args = (
        DeclareLaunchArgument(
            "log_level",
            default_value="info",
            description="Logger level (debug, info, warn, error, fatal)",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="false",
            description="If true, run rviz2",
        ),
        DeclareLaunchArgument(
            "use_runtime_monitor",
            default_value="false",
            description="If true, run the GUI for diagnostics",
        ),
        DeclareLaunchArgument(
            "apply_rear_caster_correction",
            default_value="false",
            description=(
                "Apply rear-caster correction; intended for simulation tests"
            ),
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation (Gazebo) clock if true",
        ),
    )

    ROS_PARAM_CONFIG = (
        osp.join(LAUNCHERS_DIR, "config", "twist_mux.yaml"),
    )
    wheel_config = osp.join(
        get_package_share_directory("sample_vehicle"),
        "config",
        "wheel.yaml",
    )
    compensator_param_config = osp.join(
        get_package_share_directory("rear_caster_compensator"),
        "config",
        "rear_caster_compensator.yaml",
    )
    rear_caster_compensator = Node(
        package="rear_caster_compensator",
        executable="rear_caster_compensator",
        name="rear_caster_compensator",
        namespace="/aiformula_control",
        output="screen",
        parameters=[
            wheel_config,
            compensator_param_config,
            {
                "apply_correction": LaunchConfiguration(
                    "apply_rear_caster_correction"
                ),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            },
        ],
        remappings=[
            (
                "sub_mpc_cmd_vel",
                TOPIC_NAMES["control"]["speed_command"]["mpc"],
            ),
            (
                "pub_compensated_cmd_vel",
                TOPIC_NAMES["control"]["speed_command"]["mpc_compensated"],
            ),
            ("sub_rear_yaw", TOPIC_NAMES["sensing"]["rear_potentiometer"]),
            ("sub_can", TOPIC_NAMES["sensing"]["input_can_data"]),
            ("sub_odom", TOPIC_NAMES["sensing"]["odometry"]["gyro"]),
            (
                "sub_gamepad_cmd_vel",
                TOPIC_NAMES["control"]["speed_command"]["gamepad"],
            ),
            (
                "sub_handle_cmd_vel",
                TOPIC_NAMES["control"]["speed_command"]["handle_controller"]["normal"],
            ),
            (
                "sub_gamepad_lock",
                TOPIC_NAMES["control"]["twist_mux_lock"]["gamepad"],
            ),
            (
                "pub_status",
                TOPIC_NAMES["control"]["debug"]["rear_caster_compensator"],
            ),
        ],
    )
    speed_topics = TOPIC_NAMES["control"]["speed_command"]
    twist_mux_topics = {
        "topics.handle_controller.topic": (
            speed_topics["handle_controller"]["normal"]
        ),
        "topics.gamepad.topic": speed_topics["gamepad"],
        "topics.mpc.topic": speed_topics["mpc"],
        "topics.mpc_compensated.topic": speed_topics["mpc_compensated"],
        "topics.controller_test.topic": speed_topics["controller_test"],
        "topics.handle_controller_coasting.topic": (
            speed_topics["handle_controller"]["coasting"]
        ),
        "locks.gamepad.topic": (
            TOPIC_NAMES["control"]["twist_mux_lock"]["gamepad"]
        ),
    }
    twist_mux = Node(
        package=PACKAGE_NAME,
        executable="twist_mux",
        name="twist_mux",
        namespace="/aiformula_control",
        output="screen",
        emulate_tty=True,
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration('log_level'),
        ],
        parameters=[
            *ROS_PARAM_CONFIG,
            twist_mux_topics,
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        remappings=[
            (
                "cmd_vel_out",
                TOPIC_NAMES["control"]["speed_command"]["multiplexed"],
            ),
        ],
    )
    twist_marker = Node(
        package=PACKAGE_NAME,
        executable="twist_marker",
        name="twist_marker",
        namespace="/aiformula_visualization",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "frame_id": FRAME_IDS["base_footprint"],
            "scale": 1.0,
            "vertical_position": 2.0
        }],
        remappings=[
            ("twist", TOPIC_NAMES["control"]["speed_command"]["multiplexed"]),
        ],
    )
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_" + PACKAGE_NAME,
        arguments=["-d", osp.join(LAUNCHERS_DIR, "rviz", "twist_marker.rviz")],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )
    runtime_monitor = Node(
        package="rqt_runtime_monitor",
        executable="rqt_runtime_monitor",
        name="rqt_runtime_monitor_" + PACKAGE_NAME,
        condition=IfCondition(LaunchConfiguration("use_runtime_monitor")),
    )

    return LaunchDescription([
        *launch_args,
        rear_caster_compensator,
        twist_mux,
        twist_marker,
        rviz2,
        runtime_monitor,
    ])