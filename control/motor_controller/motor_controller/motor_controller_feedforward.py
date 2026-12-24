#!/usr/bin/env python3
"""車体モデルによるフィードフォワード付き電流指令制御。"""

import math
import time
from typing import Optional, Sequence, Tuple

import numpy as np
import rclpy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

from motor_controller.motor_controller_current_mode import MotorController


def validate_table(speeds: Sequence[float], *columns: Sequence[float]) -> None:
    """補間テーブルの長さ、有限性および速度の単調性を確認する。"""
    if len(speeds) < 2 or any(len(column) != len(speeds) for column in columns):
        raise ValueError('Feedforward table lengths must match and be at least two.')
    if not all(math.isfinite(x) for column in (speeds, *columns) for x in column):
        raise ValueError('Feedforward table values must be finite.')
    if speeds[0] < 0.0 or any(a >= b for a, b in zip(speeds, speeds[1:])):
        raise ValueError('Feedforward speeds must be nonnegative and strictly increasing.')


def interpolate_in_range(speed: float, speeds: Sequence[float],
                         values: Sequence[float]) -> Optional[float]:
    """同定範囲内で線形補間する。範囲外では外挿しない。"""
    if not math.isfinite(speed) or not speeds[0] <= speed <= speeds[-1]:
        return None
    return float(np.interp(speed, speeds, values))


class FeedforwardMotorController(MotorController):
    """既存のCAN通信と23項目のデバッグ出力を再利用する。"""

    def __init__(self):
        super().__init__()

        # 並進・ヨーを個別タイマーで更新せず、CAN送信周期で同時に計算する。
        self.destroy_timer(self.yaw_timer)
        self.destroy_timer(self.vel_timer)

        self.last_imu_time = None
        self.last_caster_time = None
        self.caster_yaw = 0.0
        self.have_previous_error = False
        self.last_control_time = None
        self.caster_sub = self.create_subscription(
            Float32, 'sub_rear_yaw', self.caster_callback, 10,
        )
        self.get_logger().info(
            'Model-based current controller: '
            f'velocity FF={self.velocity_ff_enabled}, yaw FF={self.yaw_ff_enabled}'
        )

    def get_ros_params(self) -> None:
        super().get_ros_params()
        if self.rpm_comp_enabled:
            raise ValueError('This controller requires rpm_compensation.enabled=false.')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.velocity_ff_enabled = param('feedforward.velocity.enabled', False)
        self.velocity_ff_speeds = param('feedforward.velocity.speed_points', [0.0, 1.0])
        self.velocity_ff_currents = param('feedforward.velocity.current_points', [0.0, 0.0])
        self.velocity_ff_limit = param('feedforward.velocity.max_current', 0.0)

        self.yaw_ff_enabled = param('feedforward.yaw.enabled', False)
        self.yaw_ff_speeds = param('feedforward.yaw.speed_points', [0.5, 1.0])
        self.yaw_ff_current_gains = param('feedforward.yaw.current_gain', [0.0, 0.0])
        self.yaw_ff_caster_gains = param('feedforward.yaw.caster_gain', [0.0, 0.0])
        self.yaw_ff_limit = param('feedforward.yaw.max_current', 0.0)
        self.yaw_ff_max_curvature = param('feedforward.yaw.max_curvature', 0.0)
        self.yaw_ff_max_caster = param('feedforward.yaw.max_caster_angle', 0.0)
        self.caster_zero_offset = param('feedforward.yaw.caster_zero_offset', 0.0)

        self.command_timeout = param('input_timeout.twist', 0.5)
        self.encoder_timeout = param('input_timeout.rpm', 0.2)
        self.imu_timeout = param('input_timeout.imu', 0.2)
        self.caster_timeout = param('input_timeout.caster', 0.2)
        self.current_limit = param('output.max_motor_current', 50.0)
        self.current_slew_rate = param('output.max_current_slew_rate', 0.0)

        validate_table(self.velocity_ff_speeds, self.velocity_ff_currents)
        validate_table(self.yaw_ff_speeds, self.yaw_ff_current_gains,
                       self.yaw_ff_caster_gains)

        positive_values = (
            self.diameter, self.tread, self.gear_ratio, self.pd_dt,
            self.publish_timer_loop_duration, self.command_timeout,
            self.encoder_timeout, self.imu_timeout, self.caster_timeout,
            self.current_limit,
        )
        nonnegative_values = (
            self.kp, self.ki, self.kd, self.kp_v, self.ki_v, self.kd_v,
            self.velocity_ff_limit, self.yaw_ff_limit,
            self.yaw_ff_max_curvature, self.yaw_ff_max_caster,
            self.current_slew_rate,
        )
        if not all(math.isfinite(x) and x > 0.0 for x in positive_values):
            raise ValueError('Invalid wheel, timer, timeout or motor current limit.')
        if not all(math.isfinite(x) and x >= 0.0 for x in nonnegative_values):
            raise ValueError('Invalid control gains or feedforward limits.')
        if not math.isfinite(self.caster_zero_offset):
            raise ValueError('Caster zero offset must be finite.')
        if not (0.0 < self.current_limit <= self.DRIVER_CURRENT_LIMIT_AMP):
            raise ValueError('Motor current limit exceeds the configured driver limit.')
        for low, high in ((self.min_output, self.max_output),
                          (self.min_output_v, self.max_output_v)):
            if not (math.isfinite(low) and math.isfinite(high) and low <= 0.0 <= high):
                raise ValueError('PI output limits must include zero.')
        if not math.isclose(self.pd_dt, self.publish_timer_loop_duration,
                            rel_tol=1e-6):
            raise ValueError('pd.dt and publish_timer_loop_duration must match.')
        if self.velocity_ff_enabled and not (
            0.0 < self.velocity_ff_limit <= self.current_limit
        ):
            raise ValueError('Set a calibrated velocity feedforward current limit.')
        if self.yaw_ff_enabled and not (
            self.yaw_ff_speeds[0] > 0.0
            and all(gain > 0.0 for gain in self.yaw_ff_current_gains)
            and 0.0 < self.yaw_ff_limit <= self.current_limit
            and self.yaw_ff_max_curvature > 0.0
            and self.yaw_ff_max_caster > 0.0
        ):
            raise ValueError('Set calibrated yaw gains and limits before enabling yaw FF.')

    def imu_callback(self, msg: Imu) -> None:
        super().imu_callback(msg)
        self.last_imu_time = time.monotonic() if math.isfinite(self.omega_now) else None

    def caster_callback(self, msg: Float32) -> None:
        angle = float(msg.data)
        self.last_caster_time = None
        if math.isfinite(angle):
            self.caster_yaw = angle - self.caster_zero_offset
            self.last_caster_time = time.monotonic()

    @staticmethod
    def fresh(timestamp: Optional[float], now: float, timeout: float) -> bool:
        return timestamp is not None and 0.0 <= now - timestamp <= timeout

    def velocity_feedforward(self) -> float:
        """定常走行に必要な共通電流 f_v(v_ref) [A]。"""
        if not self.velocity_ff_enabled or self.v_ref <= 0.0:
            return 0.0
        current = interpolate_in_range(
            self.v_ref, self.velocity_ff_speeds, self.velocity_ff_currents,
        )
        if current is None:
            return 0.0
        return float(np.clip(current, -self.velocity_ff_limit, self.velocity_ff_limit))

    def yaw_feedforward(self, velocity: float, now: float) -> float:
        """旋回モデルの定常逆モデル f_omega=(omega_ref-B(v)*delta)/A(v)。"""
        if (not self.yaw_ff_enabled or self.v_ref <= 0.0 or velocity <= 0.0
                or not self.fresh(self.last_caster_time, now, self.caster_timeout)
                or abs(self.caster_yaw) > self.yaw_ff_max_caster
                or abs(self.omega_ref) > self.yaw_ff_max_curvature * self.v_ref):
            return 0.0
        gain_current = interpolate_in_range(
            velocity, self.yaw_ff_speeds, self.yaw_ff_current_gains,
        )
        gain_caster = interpolate_in_range(
            velocity, self.yaw_ff_speeds, self.yaw_ff_caster_gains,
        )
        if gain_current is None or gain_caster is None:
            return 0.0
        current = (self.omega_ref - gain_caster * self.caster_yaw) / gain_current
        return float(np.clip(current, -self.yaw_ff_limit, self.yaw_ff_limit))

    def reset_control(self) -> None:
        self.u_V = self.u_pd = 0.0
        self.V_ie = self.ie = 0.0
        self.V_e_prev = self.e_prev = 0.0
        self.have_previous_error = False
        self.last_control_time = None

    def calculate_current_commands(self) -> Tuple[float, float]:
        """車体制御器の出力を一度だけ左右電流へ配分する（左、右）。"""
        now = time.monotonic()
        if not (
            self.fresh(self.last_twist_time, now, self.command_timeout)
            and self.fresh(self.last_rpm_time, now, self.encoder_timeout)
            and self.fresh(self.last_imu_time, now, self.imu_timeout)
        ):
            self.reset_control()
            return 0.0, 0.0

        velocity = self.calc_linear_velocity_from_can()
        velocity_error = self.v_ref - velocity
        yaw_error = self.omega_ref - self.omega_now
        self.V_e_debug = float(velocity_error)

        if not all(math.isfinite(x) for x in (velocity, velocity_error, yaw_error)):
            self.reset_control()
            return 0.0, 0.0

        dt = self.pd_dt
        if self.last_control_time is not None:
            elapsed = now - self.last_control_time
            if elapsed > self.command_timeout or elapsed < 0.0:
                self.reset_control()
                return 0.0, 0.0
            if elapsed > 0.0:
                dt = min(elapsed, 2.0 * self.pd_dt)
        self.last_control_time = now

        stop = self.is_stop_command()
        if stop:
            self.V_ie = self.ie = 0.0
        d_v = d_yaw = 0.0
        if self.have_previous_error:
            d_v = (velocity_error - self.V_e_prev) / dt
            d_yaw = (yaw_error - self.e_prev) / dt

        # それぞれの成分にFFと既存PIDを一度だけ加算する。
        common_raw = (self.velocity_feedforward() + self.kp_v * velocity_error
                      + self.ki_v * self.V_ie + self.kd_v * d_v)
        differential_raw = (self.yaw_feedforward(velocity, now) + self.kp * yaw_error
                            + self.ki * self.ie + self.kd * d_yaw)
        if not all(math.isfinite(x) for x in (common_raw, differential_raw)):
            self.reset_control()
            return 0.0, 0.0

        # u_V/u_pdの意味は旧版と同じ（共通・差動電流成分、全体制限前）。
        self.u_V = float(np.clip(common_raw, self.min_output_v, self.max_output_v))
        self.u_pd = float(np.clip(differential_raw, self.min_output, self.max_output))
        left = self.u_V - self.u_pd
        right = self.u_V + self.u_pd

        # 片輪だけ飽和させず、共通・差動成分の比を維持する。
        peak = max(abs(left), abs(right))
        if peak > self.current_limit:
            scale = self.current_limit / peak
            left *= scale
            right *= scale

        if self.current_slew_rate > 0.0:
            max_change = self.current_slew_rate * dt
            left = float(np.clip(left, self.current_left_cmd - max_change,
                                 self.current_left_cmd + max_change))
            right = float(np.clip(right, self.current_right_cmd - max_change,
                                  self.current_right_cmd + max_change))

        # 最終配分後の共通・差動電流から積分の飽和を判定する。
        applied_common = (right + left) / 2.0
        applied_differential = (right - left) / 2.0
        if not stop:
            if self.ki_v > 0.0 and (common_raw - applied_common) * velocity_error <= 1e-9:
                self.V_ie += velocity_error * dt
            if self.ki > 0.0 and (differential_raw - applied_differential) * yaw_error <= 1e-9:
                self.ie += yaw_error * dt

        self.V_e_prev = velocity_error
        self.e_prev = yaw_error
        self.have_previous_error = True
        return float(left), float(right)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FeedforwardMotorController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop_vehicle()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
