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

"""Kinematic target and first-order response model for the rear caster."""

import math
from typing import List, Tuple


def _caster_contact_velocity(
    linear_x: float,
    linear_y: float,
    angular_z: float,
    wheelbase: float,
    trail: float,
) -> Tuple[float, float]:
    caster_x = -(wheelbase + trail)
    return linear_x, linear_y + angular_z * caster_x


def caster_target_angle(
    linear_x: float,
    linear_y: float,
    angular_z: float,
    wheelbase: float,
    trail: float,
    steering_limit: float,
) -> float:
    """Return the caster wheel's target yaw relative to the chassis."""
    contact_velocity_x, contact_velocity_y = _caster_contact_velocity(
        linear_x, linear_y, angular_z, wheelbase, trail)
    angle = math.atan2(contact_velocity_y, contact_velocity_x)

    # A wheel can roll in either direction, so orientations differing by pi
    # describe the same wheel plane.
    angle = 0.5 * math.atan2(math.sin(2.0 * angle), math.cos(2.0 * angle))
    return max(-steering_limit, min(steering_limit, angle))


def should_hold_caster_angle(
    linear_x: float,
    linear_y: float,
    angular_z: float,
    wheelbase: float,
    trail: float,
    hold_speed_threshold: float,
) -> bool:
    """Return whether the caster should retain its angle at low contact speed."""
    if hold_speed_threshold < 0.0:
        raise ValueError('hold_speed_threshold cannot be negative')

    contact_velocity_x, contact_velocity_y = _caster_contact_velocity(
        linear_x, linear_y, angular_z, wheelbase, trail)
    return math.hypot(contact_velocity_x, contact_velocity_y) < hold_speed_threshold


def caster_target_angle_or_hold(
    current_angle: float,
    command_is_fresh: bool,
    linear_x: float,
    linear_y: float,
    angular_z: float,
    wheelbase: float,
    trail: float,
    steering_limit: float,
    hold_speed_threshold: float,
) -> float:
    """Return the current angle for stale/slow commands, else the kinematic target."""
    if not command_is_fresh or should_hold_caster_angle(
        linear_x, linear_y, angular_z, wheelbase, trail, hold_speed_threshold
    ):
        return current_angle
    return caster_target_angle(
        linear_x, linear_y, angular_z, wheelbase, trail, steering_limit)


def simulated_joint_angle_to_hardware_yaw(joint_angle: float) -> float:
    """Convert Gazebo's counterclockwise-positive yaw to the hardware convention."""
    return -joint_angle


def first_order_step(current: float, target: float, dt: float, time_constant: float) -> float:
    """Advance a first-order lag by dt seconds."""
    if dt <= 0.0:
        return current
    if time_constant <= 0.0:
        return target

    alpha = -math.expm1(-dt / time_constant)
    return current + alpha * (target - current)


def first_order_steps(
    current: float,
    target: float,
    dt: float,
    time_constant: float,
    max_step_dt: float,
) -> List[float]:
    """Return lag samples split so no integration step exceeds max_step_dt."""
    if dt <= 0.0:
        return []
    if max_step_dt <= 0.0:
        raise ValueError('max_step_dt must be positive')

    step_count = max(1, math.ceil(dt / max_step_dt))
    step_dt = dt / step_count
    samples = []
    for _ in range(step_count):
        current = first_order_step(current, target, step_dt, time_constant)
        samples.append(current)
    return samples
