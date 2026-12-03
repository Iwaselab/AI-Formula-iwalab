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
    first_order_step,
    first_order_steps,
    simulated_joint_angle_to_hardware_yaw,
)
from sample_simulator.rear_caster_model import caster_target_angle_or_hold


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


def test_caster_target_saturates_in_both_turn_directions():
    limit = math.radians(15.0)
    left_turn = caster_target_angle(
        linear_x=1.0,
        linear_y=0.0,
        angular_z=1.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=limit,
    )
    right_turn = caster_target_angle(
        linear_x=1.0,
        linear_y=0.0,
        angular_z=-1.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=limit,
    )

    assert left_turn == pytest.approx(-limit)
    assert right_turn == pytest.approx(limit)


def test_simulated_joint_yaw_uses_hardware_clockwise_positive_convention():
    assert simulated_joint_angle_to_hardware_yaw(math.radians(12.0)) == pytest.approx(
        math.radians(-12.0))
    assert simulated_joint_angle_to_hardware_yaw(math.radians(-12.0)) == pytest.approx(
        math.radians(12.0))


def test_caster_holds_below_speed_threshold_and_tracks_above_it():
    current_angle = 0.1
    held_target = caster_target_angle_or_hold(
        current_angle=current_angle,
        command_is_fresh=True,
        linear_x=0.049,
        linear_y=0.0,
        angular_z=0.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
        hold_speed_threshold=0.05,
    )
    moving_target = caster_target_angle_or_hold(
        current_angle=current_angle,
        command_is_fresh=True,
        linear_x=0.051,
        linear_y=0.0,
        angular_z=0.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
        hold_speed_threshold=0.05,
    )

    assert held_target == pytest.approx(current_angle)
    assert first_order_step(current_angle, held_target, 1.0 / 30.0, 0.5) == pytest.approx(
        current_angle)
    assert moving_target == pytest.approx(0.0)


def test_caster_holds_when_command_times_out():
    current_angle = -0.08
    target = caster_target_angle_or_hold(
        current_angle=current_angle,
        command_is_fresh=False,
        linear_x=1.0,
        linear_y=0.0,
        angular_z=1.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
        hold_speed_threshold=0.05,
    )

    assert target == pytest.approx(current_angle)


def test_first_order_step_has_expected_time_constant_response():
    result = first_order_step(0.0, 1.0, 0.5, 0.5)

    assert result == pytest.approx(1.0 - math.exp(-1.0))


def test_first_order_steps_preserve_response_and_bound_each_step():
    time_constant = 0.5
    maximum_angle_step = math.radians(2.0) - 0.001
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
