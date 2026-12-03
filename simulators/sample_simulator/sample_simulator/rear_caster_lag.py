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

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sample_simulator.rear_caster_model import (
    caster_target_angle_or_hold,
    first_order_steps,
    simulated_joint_angle_to_hardware_yaw,
)


class RearCasterLag(Node):
    """Filter the kinematic caster target and command its swivel joint."""

    def __init__(self) -> None:
        super().__init__('rear_caster_lag')

        self.declare_parameter('input_topic', '/aiformula_control/extremum_seeking_mpc/cmd_vel')
        self.declare_parameter('output_topic', '/ai_car1/caster/set_joint_trajectory')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter(
            'yaw_topic', '/aiformula_sensing/rear_potentiometer/yaw')
        self.declare_parameter('wheelbase', 0.761)
        self.declare_parameter('trail', 0.019)
        self.declare_parameter('steering_limit', math.radians(15.0))
        self.declare_parameter('time_constant', 0.5)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('hold_speed_threshold', 0.05)
        self.declare_parameter('publish_angle_threshold', 0.001)
        self.declare_parameter('update_rate', 30.0)

        self._wheelbase = self.get_parameter('wheelbase').value
        self._trail = self.get_parameter('trail').value
        self._steering_limit = self.get_parameter('steering_limit').value
        self._time_constant = self.get_parameter('time_constant').value
        self._command_timeout = self.get_parameter('command_timeout').value
        self._hold_speed_threshold = self.get_parameter('hold_speed_threshold').value
        self._publish_angle_threshold = self.get_parameter('publish_angle_threshold').value
        update_rate = self.get_parameter('update_rate').value
        if self._wheelbase <= 0.0 or self._trail < 0.0:
            raise ValueError('wheelbase must be positive and trail cannot be negative')
        if not 0.0 < self._steering_limit <= math.pi / 2.0:
            raise ValueError('steering_limit must be in the range (0, pi/2]')
        if (
            self._time_constant <= 0.0
            or self._command_timeout <= 0.0
            or self._hold_speed_threshold < 0.0
            or not 0.0 <= self._publish_angle_threshold < math.radians(2.0)
            or update_rate <= 0.0
        ):
            raise ValueError(
                'time_constant and update rate must be positive; hold speed threshold must be '
                'non-negative and publish threshold must be in [0, 2 deg)')

        # Leave margin for joint-state delay and contact motion between updates.
        max_step_angle = math.radians(1.7) - self._publish_angle_threshold
        max_step_fraction = max_step_angle / (2.0 * self._steering_limit)
        self._max_step_dt = (
            -self._time_constant * math.log1p(-max_step_fraction)
            if max_step_fraction < 1.0
            else math.inf
        )
        self._update_rate = update_rate
        self._command = Twist()
        self._last_command_time = None
        self._measured_angle = None
        self._joint_state_sequence = 0
        self._last_processed_joint_state_sequence = 0
        self._joint_state_warned = False
        self._last_update_time = self.get_clock().now()
        self._publisher = self.create_publisher(
            JointTrajectory, self.get_parameter('output_topic').value, 10)
        self._yaw_publisher = self.create_publisher(
            Float32, self.get_parameter('yaw_topic').value, 10)
        self._subscription = self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self._on_command, 10)
        self._joint_state_subscription = self.create_subscription(
            JointState, self.get_parameter('joint_state_topic').value,
            self._on_joint_state, 10)
        self._timer = self.create_timer(1.0 / update_rate, self._update)

        self.get_logger().info(
            f'Rear caster lag active (time_constant={self._time_constant:.3f}s)')

    def _on_command(self, message: Twist) -> None:
        self._command = message
        self._last_command_time = self.get_clock().now()

    def _on_joint_state(self, message: JointState) -> None:
        try:
            index = message.name.index('caster_swivel_joint')
            self._measured_angle = message.position[index]
            self._joint_state_sequence += 1
            self._joint_state_warned = False
        except (ValueError, IndexError):
            if not self._joint_state_warned:
                self.get_logger().warning(
                    'Joint state does not contain caster_swivel_joint position')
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
            or self._joint_state_sequence == self._last_processed_joint_state_sequence
        ):
            return

        self._last_update_time = now
        self._last_processed_joint_state_sequence = self._joint_state_sequence
        current_angle = self._measured_angle
        command_is_fresh = (
            self._last_command_time is not None
            and (now - self._last_command_time).nanoseconds / 1e9 <= self._command_timeout
        )
        target = caster_target_angle_or_hold(
            current_angle,
            command_is_fresh,
            self._command.linear.x,
            self._command.linear.y,
            self._command.angular.z,
            self._wheelbase,
            self._trail,
            self._steering_limit,
            self._hold_speed_threshold,
        )

        available_steps = max(1, int(dt * self._update_rate))
        integrated_dt = min(dt, available_steps * self._max_step_dt)
        angle_samples = first_order_steps(
            current_angle, target, integrated_dt, self._time_constant, self._max_step_dt)
        trajectory = JointTrajectory()
        trajectory.header.stamp = now.to_msg()
        trajectory.header.frame_id = 'world'
        trajectory.joint_names = ['caster_swivel_joint']
        last_published_angle = current_angle
        step_dt = integrated_dt / len(angle_samples) if angle_samples else 0.0
        for angle in angle_samples:
            if (
                last_published_angle is None
                or abs(angle - last_published_angle) > self._publish_angle_threshold
            ):
                point = JointTrajectoryPoint()
                point.positions = [angle]
                point.time_from_start = Duration(
                    sec=int(step_dt),
                    nanosec=int((step_dt % 1.0) * 1e9),
                )
                trajectory.points.append(point)
                last_published_angle = angle

        if trajectory.points:
            self._publisher.publish(trajectory)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RearCasterLag()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
