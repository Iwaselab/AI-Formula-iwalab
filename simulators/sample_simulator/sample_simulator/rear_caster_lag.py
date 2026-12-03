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
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sample_simulator.rear_caster_model import caster_target_angle, first_order_step


class RearCasterLag(Node):
    """Filter the kinematic caster target and command its swivel joint."""

    def __init__(self) -> None:
        super().__init__('rear_caster_lag')

        self.declare_parameter('input_topic', '/aiformula_control/extremum_seeking_mpc/cmd_vel')
        self.declare_parameter('output_topic', '/ai_car1/caster/set_joint_trajectory')
        self.declare_parameter('wheelbase', 0.761)
        self.declare_parameter('trail', 0.019)
        self.declare_parameter('steering_limit', math.radians(15.0))
        self.declare_parameter('time_constant', 0.5)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('publish_angle_threshold', 0.001)
        self.declare_parameter('update_rate', 30.0)

        self._wheelbase = self.get_parameter('wheelbase').value
        self._trail = self.get_parameter('trail').value
        self._steering_limit = self.get_parameter('steering_limit').value
        self._time_constant = self.get_parameter('time_constant').value
        self._command_timeout = self.get_parameter('command_timeout').value
        self._publish_angle_threshold = self.get_parameter('publish_angle_threshold').value
        update_rate = self.get_parameter('update_rate').value
        if self._wheelbase <= 0.0 or self._trail < 0.0:
            raise ValueError('wheelbase must be positive and trail cannot be negative')
        if not 0.0 < self._steering_limit <= math.pi / 2.0:
            raise ValueError('steering_limit must be in the range (0, pi/2]')
        if (
            self._time_constant < 0.0
            or self._command_timeout <= 0.0
            or self._publish_angle_threshold < 0.0
            or update_rate <= 0.0
        ):
            raise ValueError(
                'time_constant and publish threshold must be non-negative; '
                'timeout and update rate must be positive')

        self._command = Twist()
        self._last_command_time = None
        self._angle = 0.0
        self._last_published_angle = None
        self._last_update_time = self.get_clock().now()
        self._publisher = self.create_publisher(
            JointTrajectory, self.get_parameter('output_topic').value, 10)
        self._subscription = self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self._on_command, 10)
        self._timer = self.create_timer(1.0 / update_rate, self._update)

        self.get_logger().info(
            f'Rear caster lag active (time_constant={self._time_constant:.3f}s)')

    def _on_command(self, message: Twist) -> None:
        self._command = message
        self._last_command_time = self.get_clock().now()

    def _update(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_update_time).nanoseconds / 1e9
        self._last_update_time = now
        if dt <= 0.0:
            return

        command_is_fresh = (
            self._last_command_time is not None
            and (now - self._last_command_time).nanoseconds / 1e9 <= self._command_timeout
        )
        if command_is_fresh:
            target = caster_target_angle(
                self._command.linear.x,
                self._command.linear.y,
                self._command.angular.z,
                self._wheelbase,
                self._trail,
                self._steering_limit,
            )
        else:
            target = 0.0

        self._angle = first_order_step(self._angle, target, dt, self._time_constant)

        if (
            self._last_published_angle is not None
            and abs(self._angle - self._last_published_angle) <= self._publish_angle_threshold
        ):
            return

        trajectory = JointTrajectory()
        trajectory.header.stamp = now.to_msg()
        trajectory.header.frame_id = 'world'
        trajectory.joint_names = ['caster_swivel_joint']
        point = JointTrajectoryPoint()
        point.positions = [self._angle]
        point.time_from_start = Duration()
        trajectory.points = [point]
        self._publisher.publish(trajectory)
        self._last_published_angle = self._angle


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RearCasterLag()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
