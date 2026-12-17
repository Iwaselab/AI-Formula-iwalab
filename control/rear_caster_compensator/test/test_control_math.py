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

from vehicle_kinematics.rear_caster import caster_target_angle
from rear_caster_compensator.control_math import (
    apply_deadband,
    caster_yaw_rate_correction,
    command_to_curvature,
    command_speed_allows_correction,
    decode_wheel_rpm,
    limit_value,
    low_pass_filter,
    rate_limit,
    speed_scaled_gain,
    update_applied_correction,
    wheel_rpm_to_motion,
    yaw_rate_pi_step,
)


def test_measured_wheel_rpm_recovers_linear_and_angular_velocity():
    left_rpm = (1.38 / 0.127) * 60.0 / (2.0 * math.pi)
    right_rpm = (1.62 / 0.127) * 60.0 / (2.0 * math.pi)

    linear_velocity, yaw_rate = wheel_rpm_to_motion(
        left_rpm, right_rpm, 0.254, 0.60, 1.0
    )

    assert linear_velocity == pytest.approx(1.5)
    assert yaw_rate == pytest.approx(0.4)


def test_decoder_reads_signed_little_endian_left_and_right_rpm():
    left = (-123).to_bytes(4, 'little', signed=True)
    right = (456).to_bytes(4, 'little', signed=True)
    data = list(right + left)

    assert decode_wheel_rpm(data) == (-123, 456)


def test_decoder_rejects_short_can_payload():
    with pytest.raises(ValueError, match='at least 8 bytes'):
        decode_wheel_rpm([0] * 7)


def test_correction_clamp_and_slew_limit():
    assert limit_value(0.2, 0.05) == pytest.approx(0.05)
    assert rate_limit(0.0, 0.05, 0.1, 0.2) == pytest.approx(0.02)


def test_mpc_command_curvature_drives_target_angle_and_correction():
    command_speed = 1.5
    command_yaw_rate = 0.4
    curvature = command_to_curvature(command_speed, command_yaw_rate, 0.1)
    target_angle = caster_target_angle(
        curvature,
        0.761,
        0.019,
        math.radians(15.0),
    )
    gain = speed_scaled_gain(0.2, command_speed, 1.5)
    correction = caster_yaw_rate_correction(target_angle, gain, 0.05)

    assert curvature == pytest.approx(0.4 / 1.5)
    assert target_angle == pytest.approx(-0.205, abs=1e-3)
    assert gain == pytest.approx(0.2)
    assert correction == pytest.approx(0.041, abs=1e-3)
    assert 0.4 + correction > 0.4
    assert caster_yaw_rate_correction(0.205, 0.2, 0.05) == pytest.approx(
        -0.041, abs=1e-3
    )


def test_command_curvature_is_invalid_at_stop_or_for_nonfinite_commands():
    assert command_to_curvature(0.05, 0.4, 0.1) is None
    assert command_to_curvature(0.0, 0.0, 0.0) is None
    assert command_to_curvature(math.nan, 0.4, 0.1) is None
    assert command_to_curvature(1.0, math.inf, 0.1) is None


def test_angle_error_gain_scales_with_absolute_command_speed():
    assert speed_scaled_gain(0.2, 0.75, 1.5) == pytest.approx(0.1)
    assert speed_scaled_gain(0.2, -0.75, 1.5) == pytest.approx(0.1)


def test_stop_command_clears_applied_correction_immediately():
    command_speed_valid = command_speed_allows_correction(0.05, 0.1)

    assert not command_speed_valid
    assert update_applied_correction(
        0.04, 0.05, 0.1, 0.01, 0.3, command_speed_valid
    ) == 0.0


def test_command_gap_resets_correction_and_restarts_slew_limit_from_zero():
    assert update_applied_correction(
        0.04, 0.05, 0.1, 0.5, 0.3, True
    ) == 0.0
    assert update_applied_correction(
        0.04, 0.05, 0.1, 0.3, 0.3, True
    ) == 0.0
    assert update_applied_correction(
        0.04, 0.05, 0.1, 0.2, 0.3, True
    ) == pytest.approx(0.05)


def test_reverse_command_is_rejected():
    assert not command_speed_allows_correction(-0.5, 0.1)
    assert command_speed_allows_correction(0.1, 0.1)


def test_deadband_suppresses_small_errors_continuously():
    assert apply_deadband(0.01, 0.02) == 0.0
    assert apply_deadband(-0.02, 0.02) == 0.0
    assert apply_deadband(0.05, 0.02) == pytest.approx(0.03)
    assert apply_deadband(-0.05, 0.02) == pytest.approx(-0.03)
    assert caster_yaw_rate_correction(
        0.015, 0.2, 0.05, deadband=0.02
    ) == 0.0
    assert caster_yaw_rate_correction(
        0.07, 0.2, 0.05, deadband=0.02
    ) == pytest.approx(-0.01)


def test_low_pass_filter_smooths_when_enabled_and_passes_through_when_zero():
    assert low_pass_filter(1.0, 2.0, 0.1, 0.0) == pytest.approx(2.0)
    filtered = low_pass_filter(0.0, 1.0, 0.1, 0.1)
    assert filtered == pytest.approx(1.0 - math.exp(-1.0))


def test_yaw_rate_pi_removes_steady_state_error_with_delay_and_lag():
    dt, reference, measured, integral, applied = 0.05, 0.3, 0.0, 0.0, 0.0
    delayed = [reference] * 4  # 0.2 s transport delay
    for _ in range(600):
        _, applied, integral = yaw_rate_pi_step(
            reference, measured, integral, applied,
            0.3, 0.5, 0.2, 0.3, 1.0, dt,
        )
        delayed.append(reference + applied)
        # The vehicle turns at only 80 % of the command, with a 0.3 s lag.
        measured = low_pass_filter(measured, 0.8 * delayed.pop(0), dt, 0.3)
    assert measured == pytest.approx(reference, abs=0.002)


def test_yaw_rate_pi_does_not_wind_up_when_saturated():
    integral, applied = 0.0, 0.0
    for _ in range(200):
        _, applied, integral = yaw_rate_pi_step(
            1.0, 0.0, integral, applied, 0.3, 0.5, 0.2, 0.3, 1.0, 0.05,
        )
    assert applied == pytest.approx(0.3)
    assert integral <= 0.05
