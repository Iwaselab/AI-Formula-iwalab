from types import SimpleNamespace

import numpy as np

from extremum_seeking_mpc.extremum_seeking_mpc import ExtremumSeekingMpc
from extremum_seeking_mpc.lane_center_estimator import LaneCenterEstimator
from extremum_seeking_mpc.util import Side, calculate_lane_velocity_scale


def _straight_lane(left_y, right_y):
    estimator = LaneCenterEstimator()
    x = np.linspace(0.0, 10.0, 11)
    estimator.update_lane(Side.LEFT, np.column_stack([x, np.full_like(x, left_y)]))
    estimator.update_lane(Side.RIGHT, np.column_stack([x, np.full_like(x, right_y)]))
    return estimator


def test_scale_ramps_between_start_and_full_distance():
    def scale(distance):
        return calculate_lane_velocity_scale(distance, 0.9, 0.5, 0.4)

    assert scale(None) == 1.0
    assert scale(1.5) == 1.0
    assert np.isclose(scale(0.7), 0.7)
    assert np.isclose(scale(0.5), 0.4)
    assert np.isclose(scale(-0.3), 0.4)


def test_min_line_distance():
    estimator = _straight_lane(1.75, -1.75)
    assert np.isclose(estimator.min_line_distance([2.0, 3.0], [0.0, 1.0]), 0.75)
    assert np.isclose(estimator.min_line_distance([2.0], [-2.0]), -0.25)
    assert estimator.min_line_distance([20.0], [0.0]) is None
    assert LaneCenterEstimator().min_line_distance([1.0], [0.0]) is None


def test_slowdown_is_immediate_and_recovery_is_gradual():
    node = ExtremumSeekingMpc.__new__(ExtremumSeekingMpc)
    node.control_period = 0.02
    node.lane_slowdown_enable = True
    node.lane_slowdown_preview_distance = 3.0
    node.lane_slowdown_start_distance = 0.9
    node.lane_slowdown_full_distance = 0.5
    node.lane_slowdown_min_scale = 0.4
    node.lane_slowdown_recovery_rate = 0.5
    node._lane_velocity_scale = 1.0
    node.planner = SimpleNamespace(arc_lengths=np.array([1.0, 2.0, 5.0]))
    plan = SimpleNamespace(x=np.array([1.0, 2.0, 5.0]), y=np.zeros(3))

    node.lane_estimator = _straight_lane(0.4, -3.1)
    node._update_lane_velocity_scale(plan)
    assert np.isclose(node._lane_velocity_scale, 0.4)

    node.lane_estimator = _straight_lane(1.75, -1.75)
    node._update_lane_velocity_scale(plan)
    assert np.isclose(node._lane_velocity_scale, 0.41)
