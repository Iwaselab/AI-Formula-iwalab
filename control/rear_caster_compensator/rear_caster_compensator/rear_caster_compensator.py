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

"""Rear-caster compensation for MPC commands, disabled by default."""

import copy
import math
from typing import Optional

import rclpy
from can_msgs.msg import Frame
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Float32MultiArray
from vehicle_kinematics.rear_caster import caster_target_angle

from .control_math import (
    caster_yaw_rate_correction,
    command_to_curvature,
    command_speed_allows_correction,
    decode_wheel_rpm,
    low_pass_filter,
    speed_scaled_gain,
    update_applied_correction,
    wheel_rpm_to_motion,
    yaw_rate_pi_step,
)


ENCODER_CAN_ID = 0x711
FEEDBACK_MODES = ('yaw_rate', 'caster_angle')


class RearCasterCompensator(Node):
    """Compensate only MPC commands; default is shadow mode."""

    def __init__(self) -> None:
        super().__init__('rear_caster_compensator')
        self._declare_parameters()
        self._apply_parameter_values(self._current_parameter_dict())
        self.add_on_set_parameters_callback(self._on_parameters_set)

        self._rear_yaw: Optional[float] = None
        self._rear_yaw_time = None
        self._rear_yaw_filter_time = None
        self._left_rpm: Optional[int] = None
        self._right_rpm: Optional[int] = None
        self._filtered_speed: Optional[float] = None
        self._filtered_yaw_rate: Optional[float] = None
        self._motion_filter_time = None
        self._wheel_rpm_time = None
        self._last_control_time = None
        self._last_applied_correction = 0.0
        self._last_status_log_time = self.get_clock().now()
        self._warned_bad_encoder = False
        self._yaw_rate: Optional[float] = None
        self._yaw_rate_time = None
        self._yaw_rate_integral = 0.0
        self._yaw_rate_reference: Optional[float] = None
        self._override_time = None
        self._gamepad_locked = False

        command_queue_size = 10
        self._odom_sub = self.create_subscription(
            Odometry, 'sub_odom', self._on_odometry, qos_profile_sensor_data
        )
        # Commands with a higher twist_mux priority than the MPC.
        self._override_subs = [
            self.create_subscription(
                Twist, name, self._on_override, command_queue_size
            )
            for name in ('sub_gamepad_cmd_vel', 'sub_handle_cmd_vel')
        ]
        self._lock_sub = self.create_subscription(
            Bool, 'sub_gamepad_lock', self._on_gamepad_lock, command_queue_size
        )
        self._command_sub = self.create_subscription(
            Twist, 'sub_mpc_cmd_vel', self._on_command, command_queue_size
        )
        self._rear_yaw_sub = self.create_subscription(
            Float32,
            'sub_rear_yaw',
            self._on_rear_yaw,
            qos_profile_sensor_data,
        )
        self._encoder_sub = self.create_subscription(
            Frame,
            'sub_can',
            self._on_can_frame,
            qos_profile_sensor_data,
        )
        self._command_pub = self.create_publisher(
            Twist, 'pub_compensated_cmd_vel', command_queue_size
        )
        self._status_pub = self.create_publisher(
            Float32MultiArray, 'pub_status', command_queue_size
        )
        self.get_logger().info(
            'Rear-caster compensator started in '
            f'{"active" if self._apply_correction else "shadow"} mode'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('apply_correction', False)
        self.declare_parameter('feedback_mode', 'yaw_rate')
        self.declare_parameter('yaw_rate_kp', 0.3)
        self.declare_parameter('yaw_rate_ki', 0.5)
        self.declare_parameter('max_integral_correction', 0.2)
        self.declare_parameter('yaw_rate_reference_time_constant', 0.3)
        self.declare_parameter('wheel.diameter', 0.254)
        self.declare_parameter('wheel.tread', 0.60)
        self.declare_parameter('wheel.gear_ratio', 1.0)
        self.declare_parameter('caster.wheelbase', 0.761)
        self.declare_parameter('caster.trail', 0.019)
        self.declare_parameter('caster.range_of_motion', 15.0)
        self.declare_parameter('minimum_speed_for_curvature', 0.1)
        self.declare_parameter('minimum_command_speed_for_correction', 0.1)
        self.declare_parameter('rear_yaw_filter_time_constant', 0.10)
        self.declare_parameter('motion_filter_time_constant', 0.10)
        self.declare_parameter('sensor_timeout', 0.25)
        self.declare_parameter('command_gap_reset_timeout', 0.3)
        self.declare_parameter('angle_error_gain_at_reference_speed', 0.2)
        self.declare_parameter('gain_reference_speed', 1.5)
        self.declare_parameter('angle_error_deadband', 0.0)
        self.declare_parameter('max_yaw_rate_correction', 0.05)
        self.declare_parameter('max_correction_slew_rate', 0.10)

    def _current_parameter_dict(self) -> dict:
        names = (
            'apply_correction',
            'feedback_mode',
            'yaw_rate_kp',
            'yaw_rate_ki',
            'max_integral_correction',
            'yaw_rate_reference_time_constant',
            'wheel.diameter',
            'wheel.tread',
            'wheel.gear_ratio',
            'caster.wheelbase',
            'caster.trail',
            'caster.range_of_motion',
            'minimum_speed_for_curvature',
            'minimum_command_speed_for_correction',
            'rear_yaw_filter_time_constant',
            'motion_filter_time_constant',
            'sensor_timeout',
            'command_gap_reset_timeout',
            'angle_error_gain_at_reference_speed',
            'gain_reference_speed',
            'angle_error_deadband',
            'max_yaw_rate_correction',
            'max_correction_slew_rate',
        )
        return {name: self.get_parameter(name).value for name in names}

    def _apply_parameter_values(self, values: dict) -> None:
        wheel_diameter = float(values['wheel.diameter'])
        wheel_track = float(values['wheel.tread'])
        gear_ratio = float(values['wheel.gear_ratio'])
        wheelbase = float(values['caster.wheelbase'])
        trail = float(values['caster.trail'])
        steering_limit = math.radians(float(values['caster.range_of_motion']))
        minimum_speed_for_curvature = float(
            values['minimum_speed_for_curvature']
        )
        minimum_command_speed_for_correction = float(
            values['minimum_command_speed_for_correction']
        )
        rear_yaw_filter_time_constant = float(
            values['rear_yaw_filter_time_constant']
        )
        motion_filter_time_constant = float(
            values['motion_filter_time_constant']
        )
        sensor_timeout = float(values['sensor_timeout'])
        command_gap_reset_timeout = float(values['command_gap_reset_timeout'])
        angle_error_gain_at_reference_speed = float(
            values['angle_error_gain_at_reference_speed']
        )
        gain_reference_speed = float(values['gain_reference_speed'])
        angle_error_deadband = float(values['angle_error_deadband'])
        max_yaw_rate_correction = float(values['max_yaw_rate_correction'])
        max_correction_slew_rate = float(values['max_correction_slew_rate'])

        if (
            wheel_diameter <= 0.0
            or wheel_track <= 0.0
            or gear_ratio <= 0.0
            or wheelbase <= 0.0
            or trail < 0.0
            or not 0.0 < steering_limit <= math.pi / 2.0
        ):
            raise ValueError('invalid wheel or caster geometry parameter')
        if (
            minimum_speed_for_curvature < 0.0
            or minimum_command_speed_for_correction <= 0.0
            or rear_yaw_filter_time_constant < 0.0
            or motion_filter_time_constant < 0.0
            or sensor_timeout <= 0.0
            or command_gap_reset_timeout <= 0.0
            or angle_error_gain_at_reference_speed < 0.0
            or gain_reference_speed <= 0.0
            or angle_error_deadband < 0.0
            or max_yaw_rate_correction < 0.0
            or max_correction_slew_rate < 0.0
        ):
            raise ValueError('invalid compensator threshold or gain')

        feedback_mode = str(values['feedback_mode'])
        if feedback_mode not in FEEDBACK_MODES:
            raise ValueError(f'feedback_mode must be one of {FEEDBACK_MODES}')
        pi_names = (
            'yaw_rate_kp',
            'yaw_rate_ki',
            'max_integral_correction',
            'yaw_rate_reference_time_constant',
        )
        pi_values = [float(values[name]) for name in pi_names]
        if not all(math.isfinite(v) and v >= 0.0 for v in pi_values):
            raise ValueError('yaw-rate PI parameters must be non-negative')
        (
            self._yaw_rate_kp,
            self._yaw_rate_ki,
            self._max_integral_correction,
            self._yaw_rate_reference_time_constant,
        ) = pi_values
        self._feedback_mode = feedback_mode
        self._apply_correction = bool(values['apply_correction'])
        self._wheel_diameter = wheel_diameter
        self._wheel_track = wheel_track
        self._gear_ratio = gear_ratio
        self._wheelbase = wheelbase
        self._trail = trail
        self._steering_limit = steering_limit
        self._minimum_speed_for_curvature = minimum_speed_for_curvature
        self._minimum_command_speed_for_correction = (
            minimum_command_speed_for_correction
        )
        self._rear_yaw_filter_time_constant = rear_yaw_filter_time_constant
        self._motion_filter_time_constant = motion_filter_time_constant
        self._sensor_timeout = sensor_timeout
        self._command_gap_reset_timeout = command_gap_reset_timeout
        self._angle_error_gain_at_reference_speed = (
            angle_error_gain_at_reference_speed
        )
        self._gain_reference_speed = gain_reference_speed
        self._angle_error_deadband = angle_error_deadband
        self._max_yaw_rate_correction = max_yaw_rate_correction
        self._max_correction_slew_rate = max_correction_slew_rate

    def _on_parameters_set(self, params) -> SetParametersResult:
        candidate = self._current_parameter_dict()
        for param in params:
            if param.name in candidate:
                candidate[param.name] = param.value
        try:
            self._apply_parameter_values(candidate)
        except (TypeError, ValueError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        self._reset_yaw_rate_controller()
        return SetParametersResult(successful=True)

    def _on_odometry(self, message: Odometry) -> None:
        yaw_rate = float(message.twist.twist.angular.z)
        if math.isfinite(yaw_rate):
            self._yaw_rate = yaw_rate
            self._yaw_rate_time = self.get_clock().now()

    def _on_override(self, _: Twist) -> None:
        self._override_time = self.get_clock().now()
        self._reset_yaw_rate_controller()

    def _on_gamepad_lock(self, message: Bool) -> None:
        self._gamepad_locked = bool(message.data)
        if self._gamepad_locked:
            self._reset_yaw_rate_controller()

    def _is_overridden(self) -> bool:
        if self._gamepad_locked:
            return True
        if self._override_time is None:
            return False
        age = (self.get_clock().now() - self._override_time).nanoseconds / 1e9
        # Same as the gamepad / handle timeout in twist_mux.yaml.
        return age <= 0.3

    def _reset_yaw_rate_controller(self) -> None:
        self._yaw_rate_integral = 0.0
        self._yaw_rate_reference = None
        self._last_applied_correction = 0.0

    def _yaw_rate_feedback(self, command: float, dt: float):
        """Return (candidate, applied) correction from the gyro yaw rate."""
        # A first-order reference model absorbs the vehicle response delay.
        if self._yaw_rate_reference is None:
            self._yaw_rate_reference = command
        elif dt > 0.0:
            # low_pass_filter returns the raw value when dt is zero.
            self._yaw_rate_reference = low_pass_filter(
                self._yaw_rate_reference,
                command,
                dt,
                self._yaw_rate_reference_time_constant,
            )
        # In shadow mode the loop is open, so do not accumulate the integral.
        active = self._apply_correction
        target, applied, self._yaw_rate_integral = yaw_rate_pi_step(
            self._yaw_rate_reference,
            self._yaw_rate,
            self._yaw_rate_integral,
            self._last_applied_correction,
            self._yaw_rate_kp,
            self._yaw_rate_ki if active else 0.0,
            self._max_integral_correction,
            self._max_yaw_rate_correction,
            self._max_correction_slew_rate,
            dt,
        )
        return target, applied if active else 0.0

    def _on_rear_yaw(self, message: Float32) -> None:
        raw_yaw = float(message.data)
        now = self.get_clock().now()
        if self._rear_yaw is None or self._rear_yaw_filter_time is None:
            self._rear_yaw = raw_yaw
        else:
            dt = (now - self._rear_yaw_filter_time).nanoseconds / 1e9
            self._rear_yaw = low_pass_filter(
                self._rear_yaw,
                raw_yaw,
                dt,
                self._rear_yaw_filter_time_constant,
            )
        self._rear_yaw_time = now
        self._rear_yaw_filter_time = now

    def _on_can_frame(self, message: Frame) -> None:
        if message.id != ENCODER_CAN_ID:
            return
        try:
            left_rpm, right_rpm = decode_wheel_rpm(message.data)
            raw_speed, raw_yaw_rate = wheel_rpm_to_motion(
                left_rpm,
                right_rpm,
                self._wheel_diameter,
                self._wheel_track,
                self._gear_ratio,
            )
        except ValueError as error:
            if not self._warned_bad_encoder:
                self.get_logger().warning(
                    f'Ignoring malformed wheel RPM frame: {error}'
                )
                self._warned_bad_encoder = True
            return
        self._warned_bad_encoder = False
        now = self.get_clock().now()
        self._left_rpm = left_rpm
        self._right_rpm = right_rpm
        if (
            self._filtered_speed is None
            or self._filtered_yaw_rate is None
            or self._motion_filter_time is None
        ):
            self._filtered_speed = raw_speed
            self._filtered_yaw_rate = raw_yaw_rate
        else:
            dt = (now - self._motion_filter_time).nanoseconds / 1e9
            self._filtered_speed = low_pass_filter(
                self._filtered_speed,
                raw_speed,
                dt,
                self._motion_filter_time_constant,
            )
            self._filtered_yaw_rate = low_pass_filter(
                self._filtered_yaw_rate,
                raw_yaw_rate,
                dt,
                self._motion_filter_time_constant,
            )
        self._motion_filter_time = now
        self._wheel_rpm_time = now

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
        command_speed_valid = command_speed_allows_correction(
            linear_velocity,
            self._minimum_command_speed_for_correction,
        )
        command_curvature = command_to_curvature(
            linear_velocity,
            yaw_rate,
            self._minimum_speed_for_curvature,
        )
        target_angle = math.nan
        angle_error = math.nan
        measured_speed = math.nan
        measured_curvature = math.nan
        rear_yaw_ready = self._is_fresh(self._rear_yaw_time)
        wheel_rpm_ready = self._is_fresh(self._wheel_rpm_time)
        motion_valid = False

        if (
            wheel_rpm_ready
            and self._filtered_speed is not None
            and self._filtered_yaw_rate is not None
        ):
            measured_speed = self._filtered_speed
            measured_yaw_rate = self._filtered_yaw_rate
            if (
                measured_speed >= self._minimum_speed_for_curvature
                and math.isfinite(measured_yaw_rate)
            ):
                measured_curvature = measured_yaw_rate / measured_speed
                motion_valid = math.isfinite(measured_curvature)

        if rear_yaw_ready and command_curvature is not None:
            # The model's Gazebo-joint polarity matches the measured pot yaw.
            target_angle = caster_target_angle(
                command_curvature,
                self._wheelbase,
                self._trail,
                self._steering_limit,
            )
            angle_error = target_angle - self._rear_yaw

        correction_inputs_ready = (
            rear_yaw_ready and command_curvature is not None
        )
        sensor_ready = rear_yaw_ready and wheel_rpm_ready
        if self._feedback_mode == 'yaw_rate':
            # The rear caster angle is only monitored in this mode.
            correction_inputs_ready = (
                self._is_fresh(self._yaw_rate_time)
                and command_curvature is not None
                and math.isfinite(yaw_rate)
                and not self._is_overridden()
            )
            # dt == 0 is not a gap: sim time can repeat between commands.
            gap = dt < 0.0 or dt >= self._command_gap_reset_timeout
            if gap or not (correction_inputs_ready and command_speed_valid):
                self._reset_yaw_rate_controller()
            proposed_correction, applied_correction = 0.0, 0.0
            if correction_inputs_ready and command_speed_valid:
                proposed_correction, applied_correction = (
                    self._yaw_rate_feedback(yaw_rate, 0.0 if gap else dt)
                )
        else:
            current_gain = (
                speed_scaled_gain(
                    self._angle_error_gain_at_reference_speed,
                    linear_velocity,
                    self._gain_reference_speed,
                )
                if command_curvature is not None
                else 0.0
            )
            proposed_correction = (
                caster_yaw_rate_correction(
                    angle_error,
                    current_gain,
                    self._max_yaw_rate_correction,
                    deadband=self._angle_error_deadband,
                )
                if (
                    correction_inputs_ready
                    and command_speed_valid
                    and math.isfinite(angle_error)
                )
                else 0.0
            )
            correction_target = (
                proposed_correction
                if (
                    self._apply_correction
                    and correction_inputs_ready
                    and command_speed_valid
                )
                else 0.0
            )
            applied_correction = update_applied_correction(
                self._last_applied_correction,
                correction_target,
                self._max_correction_slew_rate,
                dt,
                self._command_gap_reset_timeout,
                command_speed_valid,
            )
        self._last_applied_correction = applied_correction

        output = copy.deepcopy(message)
        output.angular.z = yaw_rate + applied_correction
        if not math.isfinite(linear_velocity) or not math.isfinite(yaw_rate):
            output = Twist()
            self._reset_yaw_rate_controller()
            applied_correction = 0.0
            self.get_logger().error(
                'Received non-finite MPC Twist; publishing zero'
            )
        if self._apply_correction:
            self._command_pub.publish(output)
        self._publish_status(
            target_angle,
            angle_error,
            proposed_correction,
            applied_correction,
            measured_speed,
            measured_curvature,
            motion_valid,
            sensor_ready,
        )
        self._log_status(
            target_angle,
            angle_error,
            proposed_correction,
            measured_speed,
            measured_curvature,
            motion_valid,
            sensor_ready,
            correction_inputs_ready,
        )

    def _publish_status(
        self,
        target_angle: float,
        angle_error: float,
        proposed_correction: float,
        applied_correction: float,
        measured_speed: float,
        measured_curvature: float,
        motion_valid: bool,
        sensor_ready: bool,
    ) -> None:
        message = Float32MultiArray()
        message.data = [
            float(target_angle),
            float(self._rear_yaw) if self._rear_yaw is not None else math.nan,
            float(angle_error),
            float(proposed_correction),
            float(applied_correction),
            float(measured_speed),
            float(measured_curvature),
            float(self._left_rpm) if self._left_rpm is not None else math.nan,
            (
                float(self._right_rpm)
                if self._right_rpm is not None
                else math.nan
            ),
            1.0 if motion_valid else 0.0,
            1.0 if sensor_ready else 0.0,
            (
                self._yaw_rate_reference
                if self._yaw_rate_reference is not None
                else math.nan
            ),
            self._yaw_rate if self._yaw_rate is not None else math.nan,
            self._yaw_rate_integral,
            1.0 if self._is_overridden() else 0.0,
        ]
        self._status_pub.publish(message)

    def _log_status(
        self,
        target_angle: float,
        angle_error: float,
        proposed_correction: float,
        measured_speed: float,
        measured_curvature: float,
        motion_valid: bool,
        sensor_ready: bool,
        correction_inputs_ready: bool,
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
            f'speed={measured_speed:+.3f} m/s '
            f'curvature={measured_curvature:+.3f} 1/m '
            f'motion_valid={motion_valid} '
            f'sensors_ready={sensor_ready} '
            f'correction_inputs_ready={correction_inputs_ready} '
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
