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
from typing import Sequence, Tuple


def twist_to_wheel_rpm(
    linear_velocity: float,
    yaw_rate: float,
    wheel_diameter: float,
    wheel_track: float,
    gear_ratio: float,
) -> Tuple[float, float]:
    """Convert a differential-drive Twist into left/right motor RPM."""
    if wheel_diameter <= 0.0 or wheel_track <= 0.0 or gear_ratio <= 0.0:
        raise ValueError('wheel dimensions and gear ratio must be positive')

    left_angular_velocity = (
        linear_velocity / (wheel_diameter * 0.5)
        - (wheel_track / wheel_diameter) * yaw_rate
    )
    right_angular_velocity = (
        linear_velocity / (wheel_diameter * 0.5)
        + (wheel_track / wheel_diameter) * yaw_rate
    )
    rpm_per_rad_s = 60.0 / (2.0 * math.pi) * gear_ratio
    left_rpm = left_angular_velocity * rpm_per_rad_s
    right_rpm = right_angular_velocity * rpm_per_rad_s
    if left_rpm * right_rpm < 0.0:
        return 0.0, 0.0
    return left_rpm, right_rpm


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


def wheels_follow_reference(
    left_reference_rpm: float,
    right_reference_rpm: float,
    left_actual_rpm: float,
    right_actual_rpm: float,
    absolute_tolerance_rpm: float,
    relative_tolerance: float,
) -> bool:
    """Check that both drive wheels are tracking their requested RPM."""
    if absolute_tolerance_rpm < 0.0 or relative_tolerance < 0.0:
        raise ValueError('RPM tracking tolerances cannot be negative')

    left_tolerance = (
        absolute_tolerance_rpm
        + relative_tolerance * abs(left_reference_rpm)
    )
    right_tolerance = (
        absolute_tolerance_rpm
        + relative_tolerance * abs(right_reference_rpm)
    )
    return (
        abs(left_actual_rpm - left_reference_rpm) <= left_tolerance
        and abs(right_actual_rpm - right_reference_rpm) <= right_tolerance
    )


def limit_value(value: float, magnitude_limit: float) -> float:
    """Clamp a signed value symmetrically."""
    if magnitude_limit < 0.0:
        raise ValueError('magnitude_limit cannot be negative')
    return max(-magnitude_limit, min(magnitude_limit, value))


def rate_limit(
    current: float, target: float, maximum_rate: float, dt: float
) -> float:
    """Move a value toward its target by at most rate * dt."""
    if maximum_rate < 0.0 or dt < 0.0:
        raise ValueError('maximum_rate and dt cannot be negative')
    maximum_step = maximum_rate * dt
    return current + limit_value(target - current, maximum_step)
