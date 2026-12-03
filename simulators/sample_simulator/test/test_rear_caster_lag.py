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

import math

import pytest

from sample_simulator.rear_caster_model import caster_target_angle, first_order_step


def test_caster_target_tracks_rear_wheel_lateral_velocity():
    angle = caster_target_angle(
        linear_x=1.0,
        linear_y=0.0,
        angular_z=0.1,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
    )

    assert angle == pytest.approx(math.atan2(-0.078, 1.0))


def test_caster_target_is_limited_and_handles_reverse_motion():
    limit = math.radians(15.0)
    angle = caster_target_angle(
        linear_x=-1.0,
        linear_y=0.0,
        angular_z=0.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=limit,
    )

    assert angle == pytest.approx(0.0)


def test_first_order_step_has_expected_time_constant_response():
    result = first_order_step(0.0, 1.0, 0.5, 0.5)

    assert result == pytest.approx(1.0 - math.exp(-1.0))


def test_first_order_step_handles_zero_time_and_zero_time_constant():
    assert first_order_step(0.2, 1.0, 0.0, 0.5) == pytest.approx(0.2)
    assert first_order_step(0.2, 1.0, 0.1, 0.0) == pytest.approx(1.0)
