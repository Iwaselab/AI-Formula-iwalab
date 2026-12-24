import os.path as osp
from launch import LaunchDescription, LaunchContext
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from ament_index_python.packages import get_package_share_directory
from common_python.launch_util import get_frame_ids_and_topic_names


def get_camera_and_odom_nodes(context: LaunchContext):
    _, TOPIC_NAMES = get_frame_ids_and_topic_names()
    use_gazebo_camera = (
        LaunchConfiguration("use_gazebo_camera").perform(context).lower() == "true"
    )
    use_zed_imu = LaunchConfiguration("use_zed_imu").perform(context).lower() == "true"

    nodes = []
    if use_zed_imu:
        zed_launch_args = {}
        if use_gazebo_camera:
            # Avoid colliding with Gazebo's camera image while keeping ZED IMU active.
            zed_launch_args = {
                "left_image_topic": "/aiformula_sensing/zed_node/real_left_image/undistorted",
                "right_image_topic": "/aiformula_sensing/zed_node/real_right_image/undistorted",
            }
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    osp.join(get_package_share_directory("sample_launchers"),
                             "launch/zedx_camera.launch.py"),
                ),
                launch_arguments=zed_launch_args.items(),
            )
        )

    imu_topic = (
        TOPIC_NAMES["sensing"]["zedx"]["imu"]
        if use_zed_imu
        else TOPIC_NAMES["sensing"]["vectornav"]["imu"]
    )
    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                osp.join(get_package_share_directory("odometry_publisher"),
                         "launch/gyro_odometry_publisher.launch.py"),
            ),
            launch_arguments={
                "use_rviz": "true",
                "imu_topic": imu_topic,
            }.items(),
        )
    )
    return nodes


def generate_launch_description():
    VEHICLE_NAME = "ai_car1"
    CAMERA_NAME = "zedx"
    CAMERA_SN = "SN40767081"
    CAMERA_RESOLUTION = "nHD"

    launch_args = (
        DeclareLaunchArgument(
            "autopilot",
            default_value="false",
            description="If true, robot runs autonomously",
        ),
        DeclareLaunchArgument(
            "use_gazebo_camera",
            default_value="false",
            description="If true, avoid publishing real ZED images so Gazebo image is used",
        ),
        DeclareLaunchArgument(
            "use_zed_imu",
            default_value="true",
            description="If false, skip zed_node completely and use VectorNav IMU for odometry",
        ),
        DeclareLaunchArgument(
            "use_motor_feedforward",
            default_value="false",
            description="Select the model-based motor controller",
        ),
        DeclareLaunchArgument(
            "apply_rear_caster_correction",
            default_value="false",
            description="Enable rear-caster correction for MPC commands",
        ),
    )

    vehicle_tf_broadcaster = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("sample_vehicle"),
                     "launch/vehicle_tf_broadcaster.launch.py"),
        ),
        launch_arguments={
            "vehicle_name": VEHICLE_NAME,
            "use_sim_time": "false",
        }.items(),
    )
    zed_and_odom_nodes = OpaqueFunction(function=get_camera_and_odom_nodes)
    # --- IMU, GNSS --- #
    vectornav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("sample_launchers"),
                     "launch/vectornav.launch.py"),
        ),
    )
    # --- Perception --- #
    object_road_detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("object_road_detector_old"),
                     "launch/object_road_detector_old.launch.py"),
        ),
    )
    lane_line_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("lane_line_publisher"),
                     "launch/lane_line_publisher.launch.py"),
        ),
        launch_arguments={
            "camera_name": CAMERA_NAME,
            "camera_sn": CAMERA_SN,
            "camera_resolution": CAMERA_RESOLUTION,
        }.items(),
    )
    crosswalk_lane_line_manager = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("crosswalk_lane_line_manager"),
                     "launch/crosswalk_lane_line_manager.launch.py"),
        ),
    )
    # --- Command input from gamepad --- #
    gamepad_joy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("sample_launchers"),
                     "launch/gamepad_joy.launch.py"),
        ),
    )
    # --- Output velocity and angular velocity from gamepad --- #
    gamepad_teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("sample_launchers"),
                     "launch/gamepad_teleop.launch.py"),
        ),
    )
    # --- Multiplex velocities --- #
    twist_mux = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("sample_launchers"),
                     "launch/twist_mux.launch.py"),
        ),
        launch_arguments={
            "use_rviz": "false",
            "use_runtime_monitor": "false",
            "apply_rear_caster_correction": LaunchConfiguration(
                "apply_rear_caster_correction"
            ),
        }.items(),
    )
    motor_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("motor_controller"),
                     "launch/motor_controller.launch.py"),
        ),
        condition=UnlessCondition(LaunchConfiguration("use_motor_feedforward")),
    )
    motor_controller_feedforward = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("motor_controller"),
                     "launch/motor_controller_feedforward.launch.py"),
        ),
        condition=IfCondition(LaunchConfiguration("use_motor_feedforward")),
    )
    can_receiver_and_sender = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("sample_launchers"),
                     "launch/socket_can_bridge.launch.py"),
        ),
    )
    rear_potentiometer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("rear_potentiometer"),
                     "launch/rear_potentiometer.launch.py"),
        ),
    )
    extremum_seeking_mpc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("extremum_seeking_mpc"),
                     "launch/extremum_seeking_mpc.launch.py"),
        ),
        condition=IfCondition([LaunchConfiguration("autopilot")]),
    )
    # --- Compress Zed Image for AI Formula Pilot --- #
    image_compressor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("image_compressor"),
                     "launch/image_compressor.launch.py"),
        ),
    )
    object_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("object_publisher"),
                     "launch/object_publisher.launch.py"),
        ),
        launch_arguments={
            "camera_name": CAMERA_NAME,
            "camera_sn": CAMERA_SN,
            "camera_resolution": CAMERA_RESOLUTION,
            "use_rviz": "false",
            "debug": "false",
        }.items(),
    )

    return LaunchDescription([
        *launch_args,
        vehicle_tf_broadcaster,
        zed_and_odom_nodes,
        vectornav,
        object_road_detector,
        lane_line_publisher,
        crosswalk_lane_line_manager,
        gamepad_joy,
        gamepad_teleop,
        twist_mux,
        motor_controller,
        motor_controller_feedforward,
        can_receiver_and_sender,
        rear_potentiometer,
        image_compressor,
        extremum_seeking_mpc,
        object_publisher,
    ])