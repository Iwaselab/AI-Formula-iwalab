# Copyright 2026 AI-Formula-iwalab contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0

import math

import pytest

from sample_simulator.simulated_encoder import (
    encode_wheel_rpm_payload,
    wheel_angular_velocity_to_rpm,
)


def test_joint_angular_velocity_converts_to_motor_rpm():
    wheel_rad_per_second = 1.5 / 0.127

    assert wheel_angular_velocity_to_rpm(
        wheel_rad_per_second, 1.0
    ) == round(wheel_rad_per_second * 60.0 / (2.0 * math.pi))


def test_payload_matches_compensator_right_then_left_decoder_layout():
    payload = encode_wheel_rpm_payload(left_rpm=-123, right_rpm=456)

    assert len(payload) == 8
    assert int.from_bytes(bytes(payload[:4]), 'little', signed=True) == 456
    assert int.from_bytes(bytes(payload[4:]), 'little', signed=True) == -123


def test_conversion_rejects_non_finite_joint_velocity():
    with pytest.raises(ValueError, match='must be finite'):
        wheel_angular_velocity_to_rpm(math.nan, 1.0)
