# Copyright 2026 AI-Formula-iwalab contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os.path as osp
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    VEHICLE_NAME = "ai_car1"
    wheel_config = osp.join(
        get_package_share_directory("sample_vehicle"), "config", "wheel.yaml")
    launch_args = (
        DeclareLaunchArgument(
            "world_name",
            default_value="shihou_course",
            description="World Name",
        ),
        DeclareLaunchArgument(
            "vehicle_name",
            default_value="ai_car1",
            description="Vehicle Name",
        ),
        DeclareLaunchArgument(
            "world_path",
            default_value=[
                osp.join(
                    get_package_share_directory("sample_simulator"),
                    "worlds",
                    "",
                ),
                LaunchConfiguration("world_name"), "/",
                LaunchConfiguration("vehicle_name"), ".model"
            ],
            description="Path to world file.",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="If true, use simulation (Gazebo) clock",
        ),
        DeclareLaunchArgument(
            "caster_time_constant",
            default_value="0.5",
            description=(
                "Temporary first-order time constant for the rear caster [s]"
            ),
        ),
        DeclareLaunchArgument(
            "caster_hold_speed_threshold",
            default_value="0.05",
            description=(
                "Hold rear caster angle below this contact speed [m/s]"
            ),
        ),
        DeclareLaunchArgument(
            "apply_rear_caster_correction",
            default_value="false",
            description=(
                "Enable MPC rear-caster correction for simulation tests"
            ),
        ),
    )

    tf_static_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(
                get_package_share_directory("sample_vehicle"),
                "launch/vehicle_tf_broadcaster.launch.py",
            ),
        ),
        launch_arguments={
            "vehicle_name": VEHICLE_NAME,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )
    # ExecuteProcess(
    # cmd=[
    #     "export",
    #     "GAZEBO_MODEL_PATH=$(ros2 pkg prefix vehicle)/share/vehicle/xacro",
    # ],
    # shell=True),
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(
                get_package_share_directory("gazebo_ros"),
                "launch/gzserver.launch.py",
            ),
        ),
        launch_arguments={
            "world": LaunchConfiguration("world_path"),
            "world_name": LaunchConfiguration("world_name"),
        }.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(get_package_share_directory("gazebo_ros"),
                     "launch/gzclient.launch.py"),
        ),
    )
    set_use_sim_time = ExecuteProcess(
        cmd=['ros2', 'param', 'set', '/gazebo',
             'use_sim_time', LaunchConfiguration("use_sim_time")],
        output='screen'
    )

    traffic_light_controller = Node(
        package='sample_simulator',
        executable='traffic_light_controller',
        name='traffic_light_controller',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'switch_delay_sec': 75.0,
        }],
    )

    rear_caster_lag = Node(
        package='sample_simulator',
        executable='rear_caster_lag',
        name='rear_caster_lag',
        output='screen',
        parameters=[
            wheel_config,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'time_constant': LaunchConfiguration('caster_time_constant'),
                'hold_speed_threshold': LaunchConfiguration(
                    'caster_hold_speed_threshold'
                ),
                'update_rate': 30.0,
            },
        ],
    )

    simulated_encoder = Node(
        package='sample_simulator',
        executable='simulated_encoder',
        name='simulated_encoder',
        output='screen',
        parameters=[
            wheel_config,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            },
        ],
    )

    twist_mux = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            osp.join(
                get_package_share_directory("sample_launchers"),
                "launch",
                "twist_mux.launch.py",
            ),
        ),
        launch_arguments={
            "apply_rear_caster_correction": LaunchConfiguration(
                "apply_rear_caster_correction"
            ),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "use_rviz": "false",
            "use_runtime_monitor": "false",
        }.items(),
    )

    return LaunchDescription([
        *launch_args,
        tf_static_publisher,
        gzserver,
        gzclient,
        set_use_sim_time,
        traffic_light_controller,
        rear_caster_lag,
        simulated_encoder,
        twist_mux,
    ])
