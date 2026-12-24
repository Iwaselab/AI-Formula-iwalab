import os.path as osp

from ament_index_python.packages import get_package_share_directory
from common_python.launch_util import get_frame_ids_and_topic_names
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package = 'motor_controller'
    package_dir = get_package_share_directory(package)
    _, topics = get_frame_ids_and_topic_names()

    launch_args = (
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument(
            'rear_yaw_topic',
            default_value=topics['sensing']['rear_potentiometer'],
            description='Rear caster angle topic [rad]',
        ),
    )

    motor_controller = Node(
        package=package,
        executable='motor_controller_feedforward',
        name='motor_controller',
        namespace='/aiformula_control',
        output='screen',
        emulate_tty=True,
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        parameters=[
            osp.join(get_package_share_directory('sample_vehicle'), 'config', 'wheel.yaml'),
            osp.join(package_dir, 'config', 'motor_controller_feedforward.yaml'),
        ],
        remappings=[
            ('sub_imu', topics['sensing']['vectornav']['imu']),
            ('sub_speed_command', topics['control']['speed_command']['multiplexed']),
            ('pub_can', topics['control']['output_can_data']),
            ('sub_can', topics['sensing']['input_can_data']),
            ('sub_rear_yaw', LaunchConfiguration('rear_yaw_topic')),
        ],
    )
    return LaunchDescription([*launch_args, motor_controller])
