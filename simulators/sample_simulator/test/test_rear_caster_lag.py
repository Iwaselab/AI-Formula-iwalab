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

from sample_simulator.rear_caster_model import (
    caster_target_angle,
    caster_target_angle_or_hold,
    first_order_step,
    first_order_steps,
    simulated_joint_angle_to_hardware_yaw,
    should_publish_caster_trajectory,
    wheel_speeds_to_curvature,
)


def test_curvature_comes_from_left_and_right_wheel_speeds():
    wheel_radius = 0.127
    curvature = wheel_speeds_to_curvature(
        left_angular_velocity=0.8 / wheel_radius,
        right_angular_velocity=1.0 / wheel_radius,
        wheel_radius=wheel_radius,
        wheel_track=0.60,
        hold_speed_threshold=0.05,
    )

    assert curvature == pytest.approx((1.0 - 0.8) / (0.60 * 0.9))


def test_curvature_holds_at_low_forward_speed_including_pivot_turn():
    radius = 0.127
    threshold = 0.05
    assert wheel_speeds_to_curvature(
        0.0, 0.0, radius, 0.60, threshold) is None
    assert wheel_speeds_to_curvature(
        -1.0 / radius, 1.0 / radius, radius, 0.60, threshold) is None


def test_image_geometry_angle_matches_gazebo_sign_and_steering_limit():
    wheelbase = 0.761
    trail = 0.019
    limit = math.radians(15.0)
    curvature = 0.2
    image_angle = (
        math.atan(wheelbase * curvature)
        + math.asin(
            trail * curvature / math.sqrt(1.0 + (wheelbase * curvature) ** 2))
    )

    angle = caster_target_angle(
        curvature=curvature,
        wheelbase=wheelbase,
        trail=trail,
        steering_limit=limit,
    )

    assert angle == pytest.approx(-image_angle)
    assert caster_target_angle(
        -curvature, wheelbase, trail, limit) == pytest.approx(-angle)


def test_caster_target_saturates_in_both_turn_directions():
    limit = math.radians(15.0)
    left_turn = caster_target_angle(
        curvature=10.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=limit,
    )
    right_turn = caster_target_angle(
        curvature=-10.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=limit,
    )

    assert left_turn == pytest.approx(-limit)
    assert right_turn == pytest.approx(limit)


def test_simulated_joint_yaw_matches_hardware_potentiometer_polarity():
    left_turn_joint_angle = caster_target_angle(
        curvature=0.2,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
    )

    assert left_turn_joint_angle < 0.0
    assert simulated_joint_angle_to_hardware_yaw(
        left_turn_joint_angle
    ) == pytest.approx(left_turn_joint_angle)


def test_caster_holds_below_speed_threshold_and_tracks_above_it():
    current_angle = 0.1
    held_target = caster_target_angle_or_hold(
        current_angle=current_angle,
        curvature=None,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
    )

    assert held_target == pytest.approx(current_angle)
    assert first_order_step(current_angle, held_target, 1.0 / 30.0, 0.5) == pytest.approx(
        current_angle)
    assert caster_target_angle_or_hold(
        current_angle, 0.0, 0.761, 0.019, math.radians(15.0)) == pytest.approx(0.0)


def test_publish_threshold_uses_remaining_error_not_per_step_increment():
    current_angle = 0.01
    target_angle = 0.0
    threshold = 0.001
    lag_increment = abs(first_order_step(current_angle, target_angle, 1.0 / 30.0, 0.5)
                        - current_angle)

    assert lag_increment < threshold
    assert should_publish_caster_trajectory(
        current_angle, target_angle, threshold)
    assert not should_publish_caster_trajectory(
        threshold, target_angle, threshold)


def test_first_order_step_has_expected_time_constant_response():
    result = first_order_step(0.0, 1.0, 0.5, 0.5)

    assert result == pytest.approx(1.0 - math.exp(-1.0))


def test_larger_time_constant_slows_caster_response():
    fast_response = first_order_step(0.0, 0.2, 0.1, 0.5)
    slow_response = first_order_step(0.0, 0.2, 0.1, 2.0)

    assert 0.0 < slow_response < fast_response


def test_first_order_steps_preserve_response_and_bound_each_step():
    time_constant = 0.5
    maximum_angle_step = math.radians(1.7)
    maximum_step_dt = -time_constant * math.log1p(
        -maximum_angle_step / (2.0 * math.radians(15.0)))
    samples = first_order_steps(
        -math.radians(15.0),
        math.radians(15.0),
        0.19,
        time_constant,
        maximum_step_dt,
    )

    angle_steps = [abs(after - before) for before, after in zip(
        [-math.radians(15.0)] + samples[:-1], samples)]
    assert max(angle_steps) <= maximum_angle_step
    assert samples[-1] == pytest.approx(
        first_order_step(-math.radians(15.0), math.radians(15.0), 0.19, time_constant))


def test_first_order_step_handles_zero_time_and_zero_time_constant():
    assert first_order_step(0.2, 1.0, 0.0, 0.5) == pytest.approx(0.2)
    assert first_order_step(0.2, 1.0, 0.1, 0.0) == pytest.approx(1.0)
