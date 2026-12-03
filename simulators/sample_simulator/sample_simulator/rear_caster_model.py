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


def caster_target_angle(
    linear_x: float,
    linear_y: float,
    angular_z: float,
    wheelbase: float,
    trail: float,
    steering_limit: float,
) -> float:
    """Return the caster wheel's target yaw relative to the chassis."""
    caster_x = -(wheelbase + trail)
    lateral_velocity = linear_y + angular_z * caster_x
    angle = math.atan2(lateral_velocity, linear_x)

    # A wheel can roll in either direction, so orientations differing by pi
    # describe the same wheel plane.
    angle = 0.5 * math.atan2(math.sin(2.0 * angle), math.cos(2.0 * angle))
    return max(-steering_limit, min(steering_limit, angle))


def first_order_step(current: float, target: float, dt: float, time_constant: float) -> float:
    """Advance a first-order lag by dt seconds."""
    if dt <= 0.0:
        return current
    if time_constant <= 0.0:
        return target

    alpha = -math.expm1(-dt / time_constant)
    return current + alpha * (target - current)
