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

from rear_caster_compensator.control_math import (
    decode_wheel_rpm,
    limit_value,
    rate_limit,
    twist_to_wheel_rpm,
    wheels_follow_reference,
)


def test_twist_to_wheel_rpm_matches_motor_controller_kinematics():
    left_rpm, right_rpm = twist_to_wheel_rpm(1.5, 0.4, 0.254, 0.60, 1.0)

    assert left_rpm < right_rpm
    assert left_rpm == pytest.approx(
        (1.5 / 0.127 - (0.60 / 0.254) * 0.4)
        * 60.0 / (2.0 * math.pi)
    )


def test_decoder_reads_signed_little_endian_left_and_right_rpm():
    left = (-123).to_bytes(4, 'little', signed=True)
    right = (456).to_bytes(4, 'little', signed=True)
    data = list(right + left)

    assert decode_wheel_rpm(data) == (-123, 456)


def test_decoder_rejects_short_can_payload():
    with pytest.raises(ValueError, match='at least 8 bytes'):
        decode_wheel_rpm([0] * 7)


def test_wheel_tracking_gate_applies_combined_tolerances():
    assert wheels_follow_reference(
        100.0, 120.0, 145.0, 100.0, 20.0, 0.25)
    assert not wheels_follow_reference(
        100.0, 120.0, 151.0, 120.0, 20.0, 0.25)


def test_correction_clamp_and_slew_limit():
    assert limit_value(0.2, 0.05) == pytest.approx(0.05)
    assert rate_limit(0.0, 0.05, 0.1, 0.2) == pytest.approx(0.02)


def test_opposite_sign_wheel_references_follow_motor_controller_stop_rule():
    assert twist_to_wheel_rpm(
        0.0, 1.0, 0.254, 0.60, 1.0
    ) == (0.0, 0.0)
