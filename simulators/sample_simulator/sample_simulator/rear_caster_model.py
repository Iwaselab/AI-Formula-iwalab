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
from typing import List, Optional


def wheel_speeds_to_curvature(
    left_angular_velocity: float,
    right_angular_velocity: float,
    wheel_radius: float,
    wheel_track: float,
    hold_speed_threshold: float,
) -> Optional[float]:
    """Estimate signed path curvature from differential-drive wheel speeds."""
    if wheel_radius <= 0.0 or wheel_track <= 0.0:
        raise ValueError('wheel radius and track must be positive')
    if hold_speed_threshold < 0.0:
        raise ValueError('hold_speed_threshold cannot be negative')

    left_velocity = left_angular_velocity * wheel_radius
    right_velocity = right_angular_velocity * wheel_radius
    linear_velocity = 0.5 * (right_velocity + left_velocity)
    if abs(linear_velocity) <= hold_speed_threshold:
        return None

    angular_velocity = (right_velocity - left_velocity) / wheel_track
    return angular_velocity / linear_velocity


def caster_target_angle(
    curvature: float,
    wheelbase: float,
    trail: float,
    steering_limit: float,
) -> float:
    """Return the image-geometry caster angle in Gazebo's joint convention."""
    if wheelbase <= 0.0 or trail < 0.0:
        raise ValueError('wheelbase must be positive and trail cannot be negative')
    if not 0.0 < steering_limit <= math.pi / 2.0:
        raise ValueError('steering_limit must be in the range (0, pi/2]')

    wheelbase_curvature = wheelbase * curvature
    trail_term = (trail * curvature) / math.hypot(1.0, wheelbase_curvature)
    angle = -(math.atan(wheelbase_curvature) + math.asin(trail_term))
    return max(-steering_limit, min(steering_limit, angle))


def caster_target_angle_or_hold(
    current_angle: float,
    curvature: Optional[float],
    wheelbase: float,
    trail: float,
    steering_limit: float,
) -> float:
    """Hold the caster angle when wheel speed is too low to estimate curvature."""
    if curvature is None:
        return current_angle
    return caster_target_angle(curvature, wheelbase, trail, steering_limit)


def should_publish_caster_trajectory(
    current_angle: float,
    target_angle: float,
    publish_angle_threshold: float,
) -> bool:
    """Compare the remaining angle error, not a single small lag increment."""
    if publish_angle_threshold < 0.0:
        raise ValueError('publish_angle_threshold cannot be negative')
    return abs(target_angle - current_angle) > publish_angle_threshold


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
