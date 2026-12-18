import math

import pytest

from analyze_rear_caster_bag import (
    MPC_TOPIC,
    MUX_TOPIC,
    ODOM_TOPIC,
    REAR_YAW_TOPIC,
    build_rows,
)
from vehicle_kinematics.rear_caster import caster_target_angle


def test_target_uses_pre_correction_mpc_twist_and_deficit_uses_mux_output():
    samples = {
        MPC_TOPIC: [
            (1.0, (2.0, 0.2)),
            (2.0, (2.0, 0.2)),
        ],
        MUX_TOPIC: [
            (1.0, (1.0, 0.8)),
            (2.0, (1.0, 0.8)),
        ],
        ODOM_TOPIC: [
            (1.0, 0.6),
            (2.0, 0.6),
        ],
        REAR_YAW_TOPIC: [
            (1.0, 0.0),
            (2.0, 0.0),
        ],
    }

    rows = build_rows(
        samples,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
        max_gap=0.2,
        min_speed=0.1,
        min_yaw_rate=0.05,
    )

    expected_target = caster_target_angle(
        0.2 / 2.0,
        wheelbase=0.761,
        trail=0.019,
        steering_limit=math.radians(15.0),
    )
    assert rows[0]['mpc_reference_curvature_inv_m'] == pytest.approx(0.1)
    assert rows[0]['caster_target_yaw_rad'] == pytest.approx(expected_target)
    assert rows[0]['mux_yaw_rate_cmd_rad_s'] == pytest.approx(0.8)
    assert rows[0]['yaw_rate_deficit_rad_s'] == pytest.approx(0.2)
