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

"""ROS2 node that applies a first-order lag to the simulated rear caster."""

import math
from typing import Optional

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sample_simulator.rear_caster_model import (
    caster_target_angle_or_hold,
    first_order_steps,
    simulated_joint_angle_to_hardware_yaw,
    should_publish_caster_trajectory,
    wheel_speeds_to_curvature,
)


class RearCasterLag(Node):
    """Filter the kinematic caster target and command its swivel joint."""

    def __init__(self) -> None:
        super().__init__('rear_caster_lag')

        self.declare_parameter('output_topic', '/ai_car1/caster/set_joint_trajectory')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter(
            'yaw_topic', '/aiformula_sensing/rear_potentiometer/yaw')
        self.declare_parameter('wheel.diameter', 0.254)
        self.declare_parameter('wheel.tread', 0.60)
        self.declare_parameter('wheel.gear_ratio', 1.0)
        self.declare_parameter('caster.diameter', 0.250)
        self.declare_parameter('caster.wheelbase', 0.761)
        self.declare_parameter('caster.trail', 0.019)
        self.declare_parameter('caster.range_of_motion', 15.0)
        self.declare_parameter('vehicle.max_width', 0.6822)
        self.declare_parameter('time_constant', 0.5)
        self.declare_parameter('hold_speed_threshold', 0.05)
        self.declare_parameter('publish_angle_threshold', 0.001)
        self.declare_parameter('update_rate', 30.0)

        self._wheel_radius = self.get_parameter('wheel.diameter').value / 2.0
        self._wheel_track = self.get_parameter('wheel.tread').value
        self._wheelbase = self.get_parameter('caster.wheelbase').value
        self._trail = self.get_parameter('caster.trail').value
        self._steering_limit = math.radians(
            self.get_parameter('caster.range_of_motion').value)
        self._time_constant = self.get_parameter('time_constant').value
        self._hold_speed_threshold = self.get_parameter('hold_speed_threshold').value
        self._publish_angle_threshold = self.get_parameter('publish_angle_threshold').value
        update_rate = self.get_parameter('update_rate').value
        if (
            self._wheel_radius <= 0.0
            or self._wheel_track <= 0.0
            or self._wheelbase <= 0.0
            or self._trail < 0.0
        ):
            raise ValueError(
                'wheel diameter and tread must be positive; wheelbase must be positive '
                'and trail cannot be negative')
        if not 0.0 < self._steering_limit <= math.pi / 2.0:
            raise ValueError('steering_limit must be in the range (0, pi/2]')
        if (
            self._time_constant <= 0.0
            or self._hold_speed_threshold < 0.0
            or not 0.0 <= self._publish_angle_threshold < math.radians(2.0)
            or update_rate <= 0.0
        ):
            raise ValueError(
                'time constant and update rate must be positive; hold speed threshold must be '
                'non-negative and publish threshold must be in [0, 2 deg)')

        max_step_angle = math.radians(1.7)
        max_step_fraction = max_step_angle / (2.0 * self._steering_limit)
        self._max_step_dt = (
            -self._time_constant * math.log1p(-max_step_fraction)
            if max_step_fraction < 1.0
            else math.inf
        )
        self._update_rate = update_rate
        self._measured_angle: Optional[float] = None
        self._lag_angle: Optional[float] = None
        self._last_published_angle: Optional[float] = None
        self._left_wheel_angular_velocity: Optional[float] = None
        self._right_wheel_angular_velocity: Optional[float] = None
        self._joint_state_sequence = 0
        self._last_processed_joint_state_sequence = 0
        self._joint_state_warned = False
        self._last_update_time = self.get_clock().now()
        self._publisher = self.create_publisher(
            JointTrajectory, self.get_parameter('output_topic').value, 10)
        self._yaw_publisher = self.create_publisher(
            Float32, self.get_parameter('yaw_topic').value, 10)
        self._joint_state_subscription = self.create_subscription(
            JointState, self.get_parameter('joint_state_topic').value,
            self._on_joint_state, 10)
        self._timer = self.create_timer(1.0 / self._update_rate, self._update)

        self.get_logger().info(
            f'Rear caster lag active (time_constant={self._time_constant:.3f}s)')

    def _on_joint_state(self, message: JointState) -> None:
        try:
            caster_index = message.name.index('caster_swivel_joint')
            left_wheel_index = message.name.index('wheel_left_joint')
            right_wheel_index = message.name.index('wheel_right_joint')
            self._measured_angle = message.position[caster_index]
            self._left_wheel_angular_velocity = message.velocity[left_wheel_index]
            self._right_wheel_angular_velocity = message.velocity[right_wheel_index]
            if self._lag_angle is None:
                self._lag_angle = self._measured_angle
                self._last_published_angle = self._measured_angle
            self._joint_state_sequence += 1
            self._joint_state_warned = False
        except (ValueError, IndexError):
            if not self._joint_state_warned:
                self.get_logger().warning(
                    'Joint state must contain caster_swivel_joint position and '
                    'wheel_left_joint/wheel_right_joint velocities')
                self._joint_state_warned = True
            return

        yaw_message = Float32()
        yaw_message.data = simulated_joint_angle_to_hardware_yaw(self._measured_angle)
        self._yaw_publisher.publish(yaw_message)

    def _update(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_update_time).nanoseconds / 1e9
        if (
            dt <= 0.0
            or self._measured_angle is None
            or self._lag_angle is None
            or self._last_published_angle is None
            or self._left_wheel_angular_velocity is None
            or self._right_wheel_angular_velocity is None
            or self._joint_state_sequence == self._last_processed_joint_state_sequence
        ):
            return

        self._last_update_time = now
        self._last_processed_joint_state_sequence = self._joint_state_sequence
        current_angle = self._measured_angle
        curvature = wheel_speeds_to_curvature(
            self._left_wheel_angular_velocity,
            self._right_wheel_angular_velocity,
            self._wheel_radius,
            self._wheel_track,
            self._hold_speed_threshold,
        )
        if curvature is None:
            self._lag_angle = current_angle
            self._last_published_angle = current_angle
            return

        target = caster_target_angle_or_hold(
            self._lag_angle,
            curvature,
            self._wheelbase,
            self._trail,
            self._steering_limit,
        )

        angle_samples = first_order_steps(
            self._lag_angle, target, dt, self._time_constant, self._max_step_dt)
        if not angle_samples:
            return

        self._lag_angle = angle_samples[-1]
        should_publish = (
            should_publish_caster_trajectory(
                self._last_published_angle,
                self._lag_angle,
                self._publish_angle_threshold,
            )
            or should_publish_caster_trajectory(
                current_angle,
                self._lag_angle,
                self._publish_angle_threshold,
            )
        )
        if not should_publish:
            return

        trajectory = JointTrajectory()
        trajectory.header.stamp = now.to_msg()
        trajectory.header.frame_id = 'world'
        trajectory.joint_names = ['caster_swivel_joint']
        step_dt = dt / len(angle_samples)
        for index, angle in enumerate(angle_samples, start=1):
            point = JointTrajectoryPoint()
            point.positions = [angle]
            total_nanoseconds = round(index * step_dt * 1e9)
            point.time_from_start = Duration(
                sec=int(total_nanoseconds // 1_000_000_000),
                nanosec=int(total_nanoseconds % 1_000_000_000),
            )
            trajectory.points.append(point)

        self._publisher.publish(trajectory)
        self._last_published_angle = self._lag_angle


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RearCasterLag()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
