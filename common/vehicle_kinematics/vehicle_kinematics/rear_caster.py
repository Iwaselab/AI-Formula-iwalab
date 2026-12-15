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

"""Kinematic target angle for a passive rear caster."""

import math


def caster_target_angle(
    curvature: float,
    wheelbase: float,
    trail: float,
    steering_limit: float,
) -> float:
    """Return the image-geometry caster angle in Gazebo's joint convention."""
    if wheelbase <= 0.0 or trail < 0.0:
        raise ValueError(
            'wheelbase must be positive and trail cannot be negative'
        )
    if not 0.0 < steering_limit <= math.pi / 2.0:
        raise ValueError('steering_limit must be in the range (0, pi/2]')

    wheelbase_curvature = wheelbase * curvature
    trail_term = (trail * curvature) / math.hypot(1.0, wheelbase_curvature)
    angle = -(math.atan(wheelbase_curvature) + math.asin(trail_term))
    return max(-steering_limit, min(steering_limit, angle))
