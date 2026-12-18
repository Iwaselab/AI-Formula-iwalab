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

"""Pure calculations used by the rear-caster compensator."""

import math
from typing import Optional, Sequence, Tuple


def wheel_rpm_to_motion(
    left_rpm: float,
    right_rpm: float,
    wheel_diameter: float,
    wheel_track: float,
    gear_ratio: float,
) -> Tuple[float, float]:
    """Estimate linear and angular velocity from measured wheel RPM."""
    if wheel_diameter <= 0.0 or wheel_track <= 0.0 or gear_ratio <= 0.0:
        raise ValueError('wheel dimensions and gear ratio must be positive')
    if not math.isfinite(left_rpm) or not math.isfinite(right_rpm):
        raise ValueError('wheel RPM values must be finite')

    rpm_to_wheel_rad_s = 2.0 * math.pi / (60.0 * gear_ratio)
    left_velocity = (
        left_rpm * rpm_to_wheel_rad_s * wheel_diameter * 0.5
    )
    right_velocity = (
        right_rpm * rpm_to_wheel_rad_s * wheel_diameter * 0.5
    )
    linear_velocity = 0.5 * (left_velocity + right_velocity)
    yaw_rate = (right_velocity - left_velocity) / wheel_track
    return linear_velocity, yaw_rate


def command_to_curvature(
    linear_velocity: float,
    yaw_rate: float,
    minimum_speed: float,
) -> Optional[float]:
    """Estimate reference curvature from a forward MPC Twist command."""
    if not math.isfinite(minimum_speed) or minimum_speed < 0.0:
        raise ValueError('minimum_speed must be finite and non-negative')
    if (
        not math.isfinite(linear_velocity)
        or not math.isfinite(yaw_rate)
        or linear_velocity < minimum_speed
        or linear_velocity <= 0.0
    ):
        return None
    return yaw_rate / linear_velocity


def decode_wheel_rpm(data: Sequence[int]) -> Tuple[int, int]:
    """Decode the little-endian left/right RPM fields in CAN ID 0x711."""
    if len(data) < 8:
        raise ValueError('wheel RPM CAN frame must contain at least 8 bytes')

    right_rpm = int.from_bytes(
        bytes(value & 0xFF for value in data[0:4]),
        byteorder='little',
        signed=True,
    )
    left_rpm = int.from_bytes(
        bytes(value & 0xFF for value in data[4:8]),
        byteorder='little',
        signed=True,
    )
    return left_rpm, right_rpm


def limit_value(value: float, magnitude_limit: float) -> float:
    """Clamp a signed value symmetrically."""
    if magnitude_limit < 0.0:
        raise ValueError('magnitude_limit cannot be negative')
    return max(-magnitude_limit, min(magnitude_limit, value))


def apply_deadband(value: float, deadband: float) -> float:
    """Zero out values within +/- deadband and shift outside continuously."""
    if deadband < 0.0:
        raise ValueError('deadband cannot be negative')
    if not math.isfinite(value):
        return value
    if abs(value) <= deadband:
        return 0.0
    return value - math.copysign(deadband, value)


def low_pass_filter(
    previous: float,
    raw: float,
    dt: float,
    time_constant: float,
) -> float:
    """Apply a first-order exponential low-pass filter."""
    if time_constant < 0.0:
        raise ValueError('time_constant cannot be negative')
    if dt <= 0.0 or time_constant == 0.0:
        return raw
    alpha = -math.expm1(-dt / time_constant)
    return previous + alpha * (raw - previous)


def caster_yaw_rate_correction(
    target_minus_measured_angle: float,
    gain: float,
    maximum_correction: float,
    deadband: float = 0.0,
) -> float:
    """Increase turn rate when the measured caster angle trails its target."""
    if gain < 0.0:
        raise ValueError('gain cannot be negative')
    effective_error = apply_deadband(target_minus_measured_angle, deadband)
    return limit_value(
        -gain * effective_error,
        maximum_correction,
    )


def speed_scaled_gain(
    gain_at_reference_speed: float,
    speed: float,
    reference_speed: float,
) -> float:
    """Scale angle feedback gain linearly with absolute vehicle speed."""
    if gain_at_reference_speed < 0.0 or reference_speed <= 0.0:
        raise ValueError(
            'gain must be non-negative and reference speed positive'
        )
    if not math.isfinite(speed):
        raise ValueError('speed must be finite')
    return gain_at_reference_speed * abs(speed) / reference_speed


def command_speed_allows_correction(
    linear_velocity: float,
    minimum_speed: float,
) -> bool:
    """Reject correction for stop, reverse, and non-finite commands."""
    if minimum_speed <= 0.0:
        raise ValueError('minimum command speed must be positive')
    return (
        math.isfinite(linear_velocity)
        and linear_velocity >= minimum_speed
    )


def update_applied_correction(
    current: float,
    target: float,
    maximum_rate: float,
    dt: float,
    command_gap_reset_timeout: float,
    command_speed_valid: bool,
) -> float:
    """Apply correction limits, resetting at stops and after command gaps."""
    if command_gap_reset_timeout <= 0.0:
        raise ValueError('command gap reset timeout must be positive')
    if not command_speed_valid:
        return 0.0
    if not math.isfinite(dt) or dt >= command_gap_reset_timeout:
        current = 0.0
        dt = 0.0
    return rate_limit(current, target, maximum_rate, max(0.0, dt))


def rate_limit(
    current: float, target: float, maximum_rate: float, dt: float
) -> float:
    """Move a value toward its target by at most rate * dt."""
    if maximum_rate < 0.0 or dt < 0.0:
        raise ValueError('maximum_rate and dt cannot be negative')
    maximum_step = maximum_rate * dt
    return current + limit_value(target - current, maximum_step)


def yaw_rate_pi_step(
    reference: float,
    measured: float,
    integral: float,
    current: float,
    kp: float,
    ki: float,
    maximum_integral: float,
    maximum_correction: float,
    maximum_rate: float,
    dt: float,
) -> Tuple[float, float, float]:
    """
    Run one yaw-rate PI step with output limits and anti-windup.

    Return (limited correction before slew, applied correction, integral).
    The integral is stored in correction units [rad/s].
    """
    if min(kp, ki, maximum_integral, maximum_correction) < 0.0:
        raise ValueError('PI gains and limits cannot be negative')
    error = reference - measured
    proportional = kp * error
    candidate = limit_value(integral + ki * error * dt, maximum_integral)
    unsaturated = proportional + candidate
    target = limit_value(unsaturated, maximum_correction)
    applied = rate_limit(current, target, maximum_rate, dt)
    # Do not integrate further into the amplitude or slew limit.
    if (unsaturated - applied) * error > 0.0 and abs(candidate) > abs(integral):
        return target, applied, integral
    return target, applied, candidate
