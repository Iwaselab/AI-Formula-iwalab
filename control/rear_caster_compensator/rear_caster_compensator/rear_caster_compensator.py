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

"""MPC Twist pass-through with shadowable rear-caster compensation."""

import copy
import math
from typing import Optional

import rclpy
from can_msgs.msg import Frame
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray
from vehicle_kinematics.rear_caster import caster_target_angle

from .control_math import (
    decode_wheel_rpm,
    limit_value,
    rate_limit,
    twist_to_wheel_rpm,
    wheels_follow_reference,
)


ENCODER_CAN_ID = 0x711


class RearCasterCompensator(Node):
    """Compensate only MPC commands; default is shadow mode."""

    def __init__(self) -> None:
        super().__init__('rear_caster_compensator')
        self._declare_parameters()
        self._read_parameters()

        self._rear_yaw: Optional[float] = None
        self._rear_yaw_time = None
        self._rear_yaw_filter_time = None
        self._left_rpm: Optional[int] = None
        self._right_rpm: Optional[int] = None
        self._wheel_rpm_time = None
        self._last_control_time = None
        self._last_applied_correction = 0.0
        self._last_status_log_time = self.get_clock().now()
        self._warned_bad_encoder = False

        queue_size = 100
        self._command_sub = self.create_subscription(
            Twist, 'sub_mpc_cmd_vel', self._on_command, queue_size
        )
        self._rear_yaw_sub = self.create_subscription(
            Float32, 'sub_rear_yaw', self._on_rear_yaw, queue_size
        )
        self._encoder_sub = self.create_subscription(
            Frame, 'sub_can', self._on_can_frame, queue_size
        )
        self._command_pub = self.create_publisher(
            Twist, 'pub_compensated_cmd_vel', queue_size
        )
        self._status_pub = self.create_publisher(
            Float32MultiArray, 'pub_status', queue_size
        )
        self.get_logger().info(
            'Rear-caster compensator started in '
            f'{"active" if self._apply_correction else "shadow"} mode'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('apply_correction', False)
        self.declare_parameter('wheel.diameter', 0.254)
        self.declare_parameter('wheel.tread', 0.60)
        self.declare_parameter('wheel.gear_ratio', 1.0)
        self.declare_parameter('caster.wheelbase', 0.761)
        self.declare_parameter('caster.trail', 0.019)
        self.declare_parameter('caster.range_of_motion', 15.0)
        self.declare_parameter('minimum_forward_speed', 0.1)
        self.declare_parameter('rear_yaw_filter_time_constant', 0.10)
        self.declare_parameter('sensor_timeout', 0.25)
        self.declare_parameter('wheel_rpm_absolute_tolerance', 30.0)
        self.declare_parameter('wheel_rpm_relative_tolerance', 0.25)
        self.declare_parameter('angle_error_gain', 0.2)
        self.declare_parameter('max_yaw_rate_correction', 0.05)
        self.declare_parameter('max_correction_slew_rate', 0.10)

    def _read_parameters(self) -> None:
        self._apply_correction = bool(
            self.get_parameter('apply_correction').value
        )
        self._wheel_diameter = float(
            self.get_parameter('wheel.diameter').value
        )
        self._wheel_track = float(self.get_parameter('wheel.tread').value)
        self._gear_ratio = float(self.get_parameter('wheel.gear_ratio').value)
        self._wheelbase = float(self.get_parameter('caster.wheelbase').value)
        self._trail = float(self.get_parameter('caster.trail').value)
        self._steering_limit = math.radians(
            float(self.get_parameter('caster.range_of_motion').value)
        )
        self._minimum_forward_speed = float(
            self.get_parameter('minimum_forward_speed').value
        )
        self._rear_yaw_filter_time_constant = float(
            self.get_parameter('rear_yaw_filter_time_constant').value
        )
        self._sensor_timeout = float(
            self.get_parameter('sensor_timeout').value
        )
        self._rpm_absolute_tolerance = float(
            self.get_parameter('wheel_rpm_absolute_tolerance').value
        )
        self._rpm_relative_tolerance = float(
            self.get_parameter('wheel_rpm_relative_tolerance').value
        )
        self._angle_error_gain = float(
            self.get_parameter('angle_error_gain').value
        )
        self._max_yaw_rate_correction = float(
            self.get_parameter('max_yaw_rate_correction').value
        )
        self._max_correction_slew_rate = float(
            self.get_parameter('max_correction_slew_rate').value
        )

        if (
            self._wheel_diameter <= 0.0
            or self._wheel_track <= 0.0
            or self._gear_ratio <= 0.0
            or self._wheelbase <= 0.0
            or self._trail < 0.0
            or not 0.0
            < self._steering_limit
            <= math.pi / 2.0
        ):
            raise ValueError('invalid wheel or caster geometry parameter')
        if (
            self._minimum_forward_speed < 0.0
            or self._rear_yaw_filter_time_constant < 0.0
            or self._sensor_timeout <= 0.0
            or self._rpm_absolute_tolerance < 0.0
            or self._rpm_relative_tolerance < 0.0
            or self._angle_error_gain < 0.0
            or self._max_yaw_rate_correction < 0.0
            or self._max_correction_slew_rate < 0.0
        ):
            raise ValueError('invalid compensator threshold or gain')

    def _on_rear_yaw(self, message: Float32) -> None:
        raw_yaw = float(message.data)
        now = self.get_clock().now()
        if self._rear_yaw is None or self._rear_yaw_filter_time is None:
            self._rear_yaw = raw_yaw
        else:
            dt = (
                (now - self._rear_yaw_filter_time).nanoseconds
                / 1e9
            )
            tau = self._rear_yaw_filter_time_constant
            if dt > 0.0 and tau > 0.0:
                alpha = -math.expm1(-dt / tau)
                self._rear_yaw += alpha * (raw_yaw - self._rear_yaw)
            else:
                self._rear_yaw = raw_yaw
        self._rear_yaw_time = now
        self._rear_yaw_filter_time = now

    def _on_can_frame(self, message: Frame) -> None:
        if message.id != ENCODER_CAN_ID:
            return
        try:
            self._left_rpm, self._right_rpm = decode_wheel_rpm(message.data)
        except ValueError as error:
            if not self._warned_bad_encoder:
                self.get_logger().warning(
                    f'Ignoring malformed wheel RPM frame: {error}'
                )
                self._warned_bad_encoder = True
            return
        self._warned_bad_encoder = False
        self._wheel_rpm_time = self.get_clock().now()

    def _is_fresh(self, timestamp) -> bool:
        if timestamp is None:
            return False
        age = (self.get_clock().now() - timestamp).nanoseconds / 1e9
        return 0.0 <= age <= self._sensor_timeout

    def _on_command(self, message: Twist) -> None:
        now = self.get_clock().now()
        dt = (
            (now - self._last_control_time).nanoseconds / 1e9
            if self._last_control_time is not None
            else 0.0
        )
        self._last_control_time = now

        linear_velocity = float(message.linear.x)
        yaw_rate = float(message.angular.z)
        target_angle = math.nan
        angle_error = math.nan
        left_reference_rpm, right_reference_rpm = twist_to_wheel_rpm(
            linear_velocity,
            yaw_rate,
            self._wheel_diameter,
            self._wheel_track,
            self._gear_ratio,
        )
        rear_yaw_ready = self._is_fresh(self._rear_yaw_time)
        wheel_rpm_ready = self._is_fresh(self._wheel_rpm_time)
        wheel_tracking_ok = False

        if (
            rear_yaw_ready
            and abs(linear_velocity) >= self._minimum_forward_speed
            and math.isfinite(yaw_rate)
        ):
            curvature = yaw_rate / linear_velocity
            # The physical potentiometer sign is opposite to image angle b.
            target_angle = caster_target_angle(
                curvature,
                self._wheelbase,
                self._trail,
                self._steering_limit,
            )
            angle_error = target_angle - self._rear_yaw

        if (
            wheel_rpm_ready
            and self._left_rpm is not None
            and self._right_rpm is not None
        ):
            wheel_tracking_ok = wheels_follow_reference(
                left_reference_rpm,
                right_reference_rpm,
                self._left_rpm,
                self._right_rpm,
                self._rpm_absolute_tolerance,
                self._rpm_relative_tolerance,
            )

        sensor_ready = rear_yaw_ready and wheel_rpm_ready
        proposed_correction = (
            limit_value(
                self._angle_error_gain * angle_error,
                self._max_yaw_rate_correction,
            )
            if (
                sensor_ready
                and wheel_tracking_ok
                and math.isfinite(angle_error)
            )
            else 0.0
        )
        correction_target = (
            proposed_correction
            if (
                self._apply_correction
                and sensor_ready
                and wheel_tracking_ok
            )
            else 0.0
        )
        applied_correction = rate_limit(
            self._last_applied_correction,
            correction_target,
            self._max_correction_slew_rate,
            max(0.0, dt),
        )
        self._last_applied_correction = applied_correction

        output = copy.deepcopy(message)
        output.angular.z = yaw_rate + applied_correction
        if not math.isfinite(linear_velocity) or not math.isfinite(yaw_rate):
            output = Twist()
            self._last_applied_correction = 0.0
            applied_correction = 0.0
            self.get_logger().error(
                'Received non-finite MPC Twist; publishing zero'
            )
        self._command_pub.publish(output)
        self._publish_status(
            target_angle,
            angle_error,
            proposed_correction,
            applied_correction,
            left_reference_rpm,
            right_reference_rpm,
            wheel_tracking_ok,
            sensor_ready,
        )
        self._log_status(
            target_angle,
            angle_error,
            proposed_correction,
            wheel_tracking_ok,
            sensor_ready,
        )

    def _publish_status(
        self,
        target_angle: float,
        angle_error: float,
        proposed_correction: float,
        applied_correction: float,
        left_reference_rpm: float,
        right_reference_rpm: float,
        wheel_tracking_ok: bool,
        sensor_ready: bool,
    ) -> None:
        message = Float32MultiArray()
        message.data = [
            float(target_angle),
            float(self._rear_yaw) if self._rear_yaw is not None else math.nan,
            float(angle_error),
            float(proposed_correction),
            float(applied_correction),
            float(left_reference_rpm),
            float(right_reference_rpm),
            float(self._left_rpm) if self._left_rpm is not None else math.nan,
            (
                float(self._right_rpm)
                if self._right_rpm is not None
                else math.nan
            ),
            1.0 if wheel_tracking_ok else 0.0,
            1.0 if sensor_ready else 0.0,
        ]
        self._status_pub.publish(message)

    def _log_status(
        self,
        target_angle: float,
        angle_error: float,
        proposed_correction: float,
        wheel_tracking_ok: bool,
        sensor_ready: bool,
    ) -> None:
        now = self.get_clock().now()
        if (now - self._last_status_log_time).nanoseconds < 1_000_000_000:
            return
        self._last_status_log_time = now
        rear_yaw = (
            self._rear_yaw if self._rear_yaw is not None else math.nan
        )
        self.get_logger().info(
            f'target={target_angle:+.3f} rad '
            f'rear={rear_yaw:+.3f} rad '
            f'error={angle_error:+.3f} rad '
            f'candidate_dw={proposed_correction:+.3f} rad/s '
            f'wheel_gate={wheel_tracking_ok} sensors_ready={sensor_ready} '
            f'active={self._apply_correction}'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RearCasterCompensator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
