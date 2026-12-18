#!/usr/bin/env python3
"""Analyze rear-caster angle error against yaw-rate tracking in a ROS 2 bag.

Run in a sourced ROS 2 workspace:
    python3 analyze_rear_caster_bag.py /path/to/rosbag

The script writes a time-series CSV, a JSON summary, lag-correlation CSV, and
an optional PNG plot into the output directory. A positive yaw-rate deficit
means the measured yaw rate is short of the mux command in the commanded
direction. The target caster angle is calculated from the uncompensated MPC
Twist so the correction does not change its own reference.
"""

import argparse
import csv
import json
import math
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from sample_simulator.rear_caster_model import caster_target_angle


MPC_TOPIC = '/aiformula_control/extremum_seeking_mpc/cmd_vel'
MUX_TOPIC = '/aiformula_control/twist_mux/cmd_vel'
ODOM_TOPIC = '/aiformula_sensing/gyro_odometry_publisher/odom'
REAR_YAW_TOPIC = '/aiformula_sensing/rear_potentiometer/yaw'
RAW_REAR_YAW_TOPIC = '/aiformula_sensing/rear_potentiometer/yaw'
COMPENSATOR_STATUS_TOPIC = '/aiformula_control/rear_caster_compensator/status'
OPTIONAL_TOPICS = {
    '/aiformula_control/gamepad/cmd_vel': 'twist',
    RAW_REAR_YAW_TOPIC: 'yaw',
    COMPENSATOR_STATUS_TOPIC: 'float_array',
}
REQUIRED_TOPICS = {
    MPC_TOPIC: 'twist',
    MUX_TOPIC: 'twist',
    ODOM_TOPIC: 'odometry',
    REAR_YAW_TOPIC: 'yaw',
}

Sample = Tuple[float, object]


def interpolate(
    samples: Sequence[Sample], timestamp: float, max_gap: float
) -> Optional[object]:
    """Interpolate a sample without extrapolating across large time gaps."""
    low = 0
    high = len(samples)
    while low < high:
        middle = (low + high) // 2
        if samples[middle][0] < timestamp:
            low = middle + 1
        else:
            high = middle
    right = low
    if right < len(samples) and samples[right][0] == timestamp:
        return samples[right][1]
    if right == 0 or right == len(samples):
        return None

    left_time, left_value = samples[right - 1]
    right_time, right_value = samples[right]
    gap = right_time - left_time
    if gap <= 0.0 or gap > max_gap:
        return None
    ratio = (timestamp - left_time) / gap
    if isinstance(left_value, (int, float)) and isinstance(
        right_value, (int, float)
    ):
        return left_value + ratio * (right_value - left_value)
    if (
        isinstance(left_value, tuple)
        and isinstance(right_value, tuple)
        and len(left_value) == len(right_value)
        and all(isinstance(value, (int, float)) for value in left_value)
        and all(isinstance(value, (int, float)) for value in right_value)
    ):
        return tuple(
            left + ratio * (right - left)
            for left, right in zip(left_value, right_value)
        )
    return None


def pearson_correlation(
    first: Sequence[float], second: Sequence[float]
) -> Optional[float]:
    """Return Pearson correlation, or None if either signal has no variance."""
    if len(first) != len(second) or len(first) < 2:
        return None
    first_mean = sum(first) / len(first)
    second_mean = sum(second) / len(second)
    first_centered = [value - first_mean for value in first]
    second_centered = [value - second_mean for value in second]
    first_norm = math.sqrt(sum(value * value for value in first_centered))
    second_norm = math.sqrt(sum(value * value for value in second_centered))
    if first_norm == 0.0 or second_norm == 0.0:
        return None
    return sum(
        first_value * second_value
        for first_value, second_value in zip(first_centered, second_centered)
    ) / (first_norm * second_norm)


def _decode_topic_value(kind: str, message) -> object:
    """Extract a lightweight Python value from a ROS 2 message."""
    if kind == 'twist':
        return (
            float(message.linear.x),
            float(message.angular.z),
        )
    if kind == 'odometry':
        return float(message.twist.twist.angular.z)
    if kind == 'float_array':
        return tuple(float(value) for value in message.data)
    return float(message.data)


def read_bag(bag_path: Path, storage_id: str) -> Dict[str, List[Sample]]:
    """Read MPC/mux commands, rear angle, and odometry topics."""
    try:
        import rosbag2_py
    except ModuleNotFoundError:
        return read_bag_via_playback(bag_path, storage_id)

    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr',
        ),
    )
    try:
        topic_types = {
            topic.name: topic.type for topic in reader.get_all_topics_and_types()
        }
        missing = [topic for topic in REQUIRED_TOPICS if topic not in topic_types]
        if missing:
            available = '\n  '.join(sorted(topic_types))
            raise ValueError(
                'Required topic(s) are missing: '
                f'{", ".join(missing)}\nTopics in bag:\n  {available}'
            )

        selected_topics = {
            **REQUIRED_TOPICS,
            **{
                topic: kind
                for topic, kind in OPTIONAL_TOPICS.items()
                if topic in topic_types
            },
        }
        message_types = {
            topic: get_message(topic_types[topic]) for topic in selected_topics
        }
        samples: Dict[str, List[Sample]] = {
            topic: [] for topic in selected_topics
        }

        while reader.has_next():
            topic, serialized, timestamp_ns = reader.read_next()
            if topic not in selected_topics:
                continue
            message = deserialize_message(serialized, message_types[topic])
            value = _decode_topic_value(selected_topics[topic], message)
            samples[topic].append((timestamp_ns / 1e9, value))
    finally:
        reader.close()

    for topic in samples:
        samples[topic].sort(key=lambda sample: sample[0])
    return samples


def read_bag_via_playback(
    bag_path: Path, storage_id: str
) -> Dict[str, List[Sample]]:
    """Capture selected topics while ros2 bag play replays the bag.

    ROS 2 Foxy has the ros2 bag CLI but does not provide the rosbag2_py Python
    reader API. Arrival-time alignment is used for this compatibility path.
    """
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float32, Float32MultiArray

    topic_kinds = {
        **REQUIRED_TOPICS,
        **OPTIONAL_TOPICS,
    }
    samples: Dict[str, List[Sample]] = {
        topic: [] for topic in topic_kinds
    }
    message_types = {
        'twist': Twist,
        'odometry': Odometry,
        'yaw': Float32,
        'float_array': Float32MultiArray,
    }

    class BagCapture(Node):
        def __init__(self) -> None:
            super().__init__('rear_caster_bag_capture')
            qos = QoSProfile(
                depth=1000,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
            self._bag_subscriptions = [
                self.create_subscription(
                    message_types[kind],
                    topic,
                    self.make_callback(topic, kind),
                    qos,
                )
                for topic, kind in topic_kinds.items()
            ]

        @staticmethod
        def make_callback(topic: str, kind: str):
            def callback(message) -> None:
                value = _decode_topic_value(kind, message)
                samples[topic].append((time.monotonic(), value))

            return callback

    ros2 = shutil.which('ros2')
    if ros2 is None:
        raise RuntimeError(
            'The ros2 command is not available. Source the ROS 2 setup file '
            'before running this script.'
        )

    rclpy.init()
    node = BagCapture()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    discovery_deadline = time.monotonic() + 1.0
    while time.monotonic() < discovery_deadline:
        executor.spin_once(timeout_sec=0.1)
    command = [
        ros2,
        'bag',
        'play',
        str(bag_path),
        '--storage',
        storage_id,
        '--topics',
        *topic_kinds,
    ]
    try:
        with tempfile.TemporaryFile(mode='w+') as stderr_file:
            process = subprocess.Popen(
                command,
                stdout=subprocess.DEVNULL,
                stderr=stderr_file,
            )
            playback_finished_at = None
            try:
                while True:
                    executor.spin_once(timeout_sec=0.1)
                    if process.poll() is not None:
                        if playback_finished_at is None:
                            playback_finished_at = time.monotonic()
                        elif time.monotonic() - playback_finished_at >= 1.0:
                            break
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait()

            if process.returncode != 0:
                stderr_file.seek(0)
                error = stderr_file.read().strip()
                raise RuntimeError(
                    f'ros2 bag play failed (exit {process.returncode}):\n{error}'
                )
    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()

    for topic in samples:
        samples[topic].sort(key=lambda sample: sample[0])
    return samples


def build_rows(
    samples: Dict[str, List[Sample]],
    wheelbase: float,
    trail: float,
    steering_limit: float,
    max_gap: float,
    min_speed: float,
    min_yaw_rate: float,
) -> List[dict]:
    """Align MPC reference, mux output, caster angle, and measured yaw rate."""
    command_samples = samples[MUX_TOPIC]
    if len(command_samples) < 2:
        raise ValueError(f'Not enough messages on {MUX_TOPIC}')
    mpc_samples = samples[MPC_TOPIC]
    if len(mpc_samples) < 2:
        raise ValueError(f'Not enough messages on {MPC_TOPIC}')

    start_time = command_samples[0][0]
    rows = []
    for timestamp, mux_command in command_samples:
        mux_linear_velocity, mux_yaw_rate = mux_command
        mpc_command = interpolate(mpc_samples, timestamp, max_gap)
        mpc_linear_velocity, mpc_yaw_rate = (
            mpc_command if mpc_command is not None else (math.nan, math.nan)
        )
        curvature = math.nan
        if (
            math.isfinite(mpc_linear_velocity)
            and math.isfinite(mpc_yaw_rate)
            and mpc_linear_velocity > 0.0
            and mpc_linear_velocity >= min_speed
        ):
            candidate_curvature = mpc_yaw_rate / mpc_linear_velocity
            if math.isfinite(candidate_curvature):
                curvature = candidate_curvature
        target_angle = (
            # The MPC input is pre-correction; model polarity matches pot yaw.
            caster_target_angle(
                curvature,
                wheelbase=wheelbase,
                trail=trail,
                steering_limit=steering_limit,
            )
            if math.isfinite(curvature)
            else math.nan
        )

        measured_yaw = interpolate(samples[REAR_YAW_TOPIC], timestamp, max_gap)
        measured_yaw_rate = interpolate(samples[ODOM_TOPIC], timestamp, max_gap)
        raw_yaw = interpolate(
            samples.get(RAW_REAR_YAW_TOPIC, []), timestamp, max_gap
        )
        gamepad_command = interpolate(
            samples.get('/aiformula_control/gamepad/cmd_vel', []),
            timestamp,
            max_gap,
        )

        angle_error = (
            target_angle - measured_yaw
            if measured_yaw is not None and math.isfinite(target_angle)
            else math.nan
        )
        moving_turn = (
            abs(mux_linear_velocity) >= min_speed
            and abs(mux_yaw_rate) >= min_yaw_rate
            and measured_yaw_rate is not None
        )
        yaw_deficit = (
            math.copysign(1.0, mux_yaw_rate)
            * (mux_yaw_rate - measured_yaw_rate)
            if moving_turn
            else math.nan
        )

        rows.append({
            'time_s': timestamp - start_time,
            'mpc_linear_mps': mpc_linear_velocity,
            'mpc_yaw_rate_cmd_rad_s': mpc_yaw_rate,
            'mpc_reference_curvature_inv_m': curvature,
            'caster_target_yaw_rad': target_angle,
            'mux_linear_mps': mux_linear_velocity,
            'mux_yaw_rate_cmd_rad_s': mux_yaw_rate,
            'rear_yaw_lpf_rad': measured_yaw if measured_yaw is not None else math.nan,
            'rear_yaw_raw_rad': raw_yaw if raw_yaw is not None else math.nan,
            'caster_angle_error_rad': angle_error,
            'actual_yaw_rate_rad_s': (
                measured_yaw_rate if measured_yaw_rate is not None else math.nan
            ),
            # Against the uncompensated MPC command, unlike the mux deficit.
            'mpc_tracking_error_rad_s': (
                mpc_yaw_rate - measured_yaw_rate
                if measured_yaw_rate is not None
                and mpc_linear_velocity >= min_speed
                else math.nan
            ),
            'yaw_rate_deficit_rad_s': yaw_deficit,
            'gamepad_yaw_rate_cmd_rad_s': (
                gamepad_command[1] if gamepad_command is not None else math.nan
            ),
        })
    return rows


def calculate_lag_correlations(
    rows: Sequence[dict], max_gap: float, max_lag: float, lag_step: float
) -> List[dict]:
    """Correlate angle error at t with yaw deficit at t + lag."""
    times = [row['time_s'] for row in rows]
    angle_errors = [abs(row['caster_angle_error_rad']) for row in rows]
    deficits = [row['yaw_rate_deficit_rad_s'] for row in rows]
    deficit_samples = list(zip(times, deficits))
    lag_count = int(round(max_lag / lag_step))
    results = []

    for index in range(lag_count + 1):
        lag = index * lag_step
        error_values = []
        deficit_values = []
        for timestamp, angle_error in zip(times, angle_errors):
            if not math.isfinite(angle_error):
                continue
            deficit = interpolate(
                deficit_samples, timestamp + lag, max_gap
            )
            if deficit is None or not math.isfinite(deficit):
                continue
            error_values.append(angle_error)
            deficit_values.append(deficit)
        results.append({
            'lag_s': lag,
            'sample_count': len(error_values),
            'pearson_r': pearson_correlation(error_values, deficit_values),
        })
    return results


def write_csv(path: Path, rows: Sequence[dict]) -> None:
    if not rows:
        raise ValueError(f'No rows to write to {path}')
    with path.open('w', newline='') as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_plot(path: Path, rows: Sequence[dict], lag_rows: Sequence[dict]) -> bool:
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return False

    times = [row['time_s'] for row in rows]
    figure, axes = plt.subplots(4, 1, figsize=(12, 13), constrained_layout=True)
    axes[0].plot(
        times,
        [row['caster_target_yaw_rad'] for row in rows],
        label='pre-correction MPC target',
    )
    axes[0].plot(
        times,
        [row['rear_yaw_lpf_rad'] for row in rows],
        label='measured rear yaw',
    )
    axes[0].set_ylabel('rear yaw [rad]')
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(
        times,
        [row['mux_yaw_rate_cmd_rad_s'] for row in rows],
        label='twist_mux command',
    )
    axes[1].plot(
        times,
        [row['mpc_yaw_rate_cmd_rad_s'] for row in rows],
        label='MPC command (target)',
        linestyle='--',
    )
    axes[1].plot(
        times,
        [row['actual_yaw_rate_rad_s'] for row in rows],
        label='odometry actual',
    )
    axes[1].plot(
        times,
        [row['yaw_rate_deficit_rad_s'] for row in rows],
        label='signed yaw-rate deficit',
        alpha=0.8,
    )
    axes[1].plot(
        times,
        [row['mpc_tracking_error_rad_s'] for row in rows],
        label='MPC command - actual',
    )
    axes[1].set_ylabel('yaw rate [rad/s]')
    axes[1].legend()
    axes[1].grid(True)

    active_rows = [
        row for row in rows
        if math.isfinite(row['caster_angle_error_rad'])
        and math.isfinite(row['yaw_rate_deficit_rad_s'])
    ]
    angle_errors_deg = [
        math.degrees(abs(row['caster_angle_error_rad'])) for row in active_rows
    ]
    deficits = [row['yaw_rate_deficit_rad_s'] for row in active_rows]
    scatter_r = pearson_correlation(angle_errors_deg, deficits)
    axes[2].scatter(angle_errors_deg, deficits, s=8, alpha=0.5)
    axes[2].set_xlabel('absolute caster-angle error [deg]')
    axes[2].set_ylabel('yaw-rate deficit [rad/s]')
    axes[2].set_title(f'Pearson r = {scatter_r}')
    axes[2].grid(True)

    lag_values = [
        row['pearson_r'] if row['pearson_r'] is not None else math.nan
        for row in lag_rows
    ]
    axes[3].plot([row['lag_s'] for row in lag_rows], lag_values, marker='o')
    axes[3].set_xlabel('angle-error lead time [s]')
    axes[3].set_ylabel('Pearson r')
    axes[3].set_ylim(-1.0, 1.0)
    axes[3].grid(True)
    figure.savefig(path, dpi=150)
    plt.close(figure)
    return True


def build_status_rows(
    status_samples: Sequence[Sample], start_time: float
) -> List[dict]:
    """Build CSV/plot rows from rear_caster_compensator/status messages."""
    rows = []
    for timestamp, values in status_samples:
        if not isinstance(values, tuple) or len(values) < 11:
            continue
        rows.append(
            {
                'time_s': timestamp - start_time,
                'target_yaw_rad': values[0],
                'filtered_rear_yaw_rad': values[1],
                'angle_error_rad': values[2],
                'candidate_yaw_correction_rad_s': values[3],
                'applied_yaw_correction_rad_s': values[4],
                'measured_speed_mps': values[5],
                'measured_curvature_inv_m': values[6],
                'left_rpm': values[7],
                'right_rpm': values[8],
                'motion_valid': values[9],
                'sensors_ready': values[10],
            }
        )
        if len(values) >= 15:
            rows[-1].update({
                'yaw_rate_reference_rad_s': values[11],
                'gyro_yaw_rate_rad_s': values[12],
                'integral_rad_s': values[13],
                'override': values[14],
            })
    return rows


def write_status_plot(path: Path, status_rows: Sequence[dict]) -> bool:
    """Plot internal rear_caster_compensator/status diagnostics."""
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return False

    times = [row['time_s'] for row in status_rows]
    has_pi = 'integral_rad_s' in status_rows[0]
    count = 5 if has_pi else 4
    figure, axes = plt.subplots(
        count, 1, figsize=(12, 3 * count), constrained_layout=True
    )
    if has_pi:
        for key in (
            'yaw_rate_reference_rad_s', 'gyro_yaw_rate_rad_s',
            'integral_rad_s', 'override',
        ):
            axes[4].plot(times, [row[key] for row in status_rows], label=key)
        axes[4].set_xlabel('time [s]')
        axes[4].legend()
        axes[4].grid(True)

    axes[0].plot(
        times,
        [row['target_yaw_rad'] for row in status_rows],
        label='model target',
    )
    axes[0].plot(
        times,
        [row['filtered_rear_yaw_rad'] for row in status_rows],
        label='filtered rear yaw',
    )
    axes[0].plot(
        times,
        [row['angle_error_rad'] for row in status_rows],
        label='angle error (target - filtered)',
        alpha=0.8,
    )
    axes[0].set_ylabel('rear yaw [rad]')
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(
        times,
        [row['candidate_yaw_correction_rad_s'] for row in status_rows],
        label='candidate correction',
    )
    axes[1].plot(
        times,
        [row['applied_yaw_correction_rad_s'] for row in status_rows],
        label='applied correction',
    )
    axes[1].set_ylabel('yaw correction [rad/s]')
    axes[1].legend()
    axes[1].grid(True)

    axes[2].plot(
        times,
        [row['measured_speed_mps'] for row in status_rows],
        label='measured speed [m/s]',
    )
    axes[2].plot(
        times,
        [row['measured_curvature_inv_m'] for row in status_rows],
        label='measured curvature [1/m]',
    )
    axes[2].set_ylabel('speed / curvature')
    axes[2].legend()
    axes[2].grid(True)

    axes[3].step(
        times,
        [row['motion_valid'] for row in status_rows],
        where='post',
        label='motion_valid',
    )
    axes[3].step(
        times,
        [row['sensors_ready'] for row in status_rows],
        where='post',
        label='sensors_ready',
    )
    axes[3].set_xlabel('time [s]')
    axes[3].set_ylabel('gate (0/1)')
    axes[3].set_ylim(-0.1, 1.1)
    axes[3].legend()
    axes[3].grid(True)

    figure.savefig(path, dpi=150)
    plt.close(figure)
    return True


def analyze(args: argparse.Namespace) -> None:
    samples = read_bag(args.bag, args.storage_id)
    rows = build_rows(
        samples,
        wheelbase=args.wheelbase,
        trail=args.trail,
        steering_limit=math.radians(args.steering_limit_deg),
        max_gap=args.max_interpolation_gap,
        min_speed=args.min_speed,
        min_yaw_rate=args.min_yaw_rate,
    )
    active_rows = [
        row for row in rows
        if math.isfinite(row['caster_angle_error_rad'])
        and math.isfinite(row['yaw_rate_deficit_rad_s'])
    ]
    abs_angle_errors = [
        abs(row['caster_angle_error_rad']) for row in active_rows
    ]
    yaw_deficits = [
        row['yaw_rate_deficit_rad_s'] for row in active_rows
    ]
    lag_rows = calculate_lag_correlations(
        rows,
        max_gap=args.max_interpolation_gap,
        max_lag=args.max_lag,
        lag_step=args.lag_step,
    )

    best_lag = max(
        (
            row for row in lag_rows
            if row['pearson_r'] is not None and row['sample_count'] >= 10
        ),
        key=lambda row: row['pearson_r'],
        default=None,
    )
    tracking = [
        row['mpc_tracking_error_rad_s'] for row in rows
        if math.isfinite(row['mpc_tracking_error_rad_s'])
        and abs(row['mpc_yaw_rate_cmd_rad_s']) >= args.min_yaw_rate
    ]
    output_dir = args.output_dir
    output_dir.mkdir(parents=True, exist_ok=True)
    write_csv(output_dir / 'rear_caster_timeseries.csv', rows)
    write_csv(output_dir / 'lag_correlations.csv', lag_rows)

    summary = {
        'bag': str(args.bag),
        'topic_used_for_command': MUX_TOPIC,
        'topic_used_for_caster_target': MPC_TOPIC,
        'rear_angle_topic': REAR_YAW_TOPIC,
        'actual_yaw_rate_topic': ODOM_TOPIC,
        'wheelbase_m': args.wheelbase,
        'trail_m': args.trail,
        'steering_limit_deg': args.steering_limit_deg,
        'interpolation_max_gap_s': args.max_interpolation_gap,
        'minimum_speed_mps': args.min_speed,
        'minimum_command_yaw_rate_rad_s': args.min_yaw_rate,
        'total_command_samples': len(rows),
        'valid_turn_samples': len(active_rows),
        'mpc_tracking_rmse_rad_s': (
            math.sqrt(sum(e * e for e in tracking) / len(tracking))
            if tracking else None
        ),
        'mpc_tracking_mean_error_rad_s': (
            sum(tracking) / len(tracking) if tracking else None
        ),
        'mean_absolute_caster_angle_error_deg': (
            math.degrees(sum(abs_angle_errors) / len(abs_angle_errors))
            if abs_angle_errors else None
        ),
        'mean_signed_yaw_rate_deficit_rad_s': (
            sum(yaw_deficits) / len(yaw_deficits) if yaw_deficits else None
        ),
        'pearson_abs_angle_error_vs_yaw_deficit': pearson_correlation(
            abs_angle_errors, yaw_deficits
        ),
        'best_nonnegative_lag_s': best_lag['lag_s'] if best_lag else None,
        'best_lag_pearson_r': best_lag['pearson_r'] if best_lag else None,
        'best_lag_sample_count': best_lag['sample_count'] if best_lag else 0,
        'interpretation': (
            'The caster target is calculated from the uncompensated MPC Twist; '
            'yaw-rate deficit compares odometry with the twist_mux output. '
            'Positive yaw-rate deficit means the measured yaw rate is smaller '
            'than the mux command in the commanded turn direction. '
            'Positive correlation means larger absolute caster-angle error '
            'coincides with larger yaw-rate deficit; it does not establish causality.'
        ),
    }
    with (output_dir / 'summary.json').open('w') as json_file:
        json.dump(summary, json_file, indent=2, ensure_ascii=False)
        json_file.write('\n')

    if not write_plot(output_dir / 'rear_caster_analysis.png', rows, lag_rows):
        print(
            'matplotlib is unavailable; CSV and JSON outputs were created '
            'without a plot.',
            file=sys.stderr,
        )

    status_rows = build_status_rows(
        samples.get(COMPENSATOR_STATUS_TOPIC, []),
        start_time=samples[MUX_TOPIC][0][0],
    )
    if status_rows:
        write_csv(
            output_dir / 'rear_caster_compensator_status.csv', status_rows
        )
        write_status_plot(
            output_dir / 'rear_caster_compensator_status.png', status_rows
        )

    print(f"Valid turning samples: {summary['valid_turn_samples']}")
    print(
        'Pearson r (|angle error| vs yaw deficit): '
        f"{summary['pearson_abs_angle_error_vs_yaw_deficit']}"
    )
    print(
        'Best nonnegative lag: '
        f"{summary['best_nonnegative_lag_s']} s, "
        f"r={summary['best_lag_pearson_r']}, "
        f"n={summary['best_lag_sample_count']}"
    )
    print(
        'MPC yaw-rate tracking RMSE / mean error [rad/s]: '
        f"{summary['mpc_tracking_rmse_rad_s']} / "
        f"{summary['mpc_tracking_mean_error_rad_s']}"
    )
    print(f'Output directory: {output_dir}')


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            'Compare MPC-reference rear-caster yaw error with mux-output '
            'yaw-rate tracking in a ROS 2 bag.'
        )
    )
    parser.add_argument('bag', type=Path, help='rosbag2 directory')
    parser.add_argument('--storage-id', default='mcap')
    parser.add_argument(
        '--output-dir',
        type=Path,
        help='output directory (default: <bag>_rear_caster_analysis)',
    )
    parser.add_argument('--wheelbase', type=float, default=0.761, help='meters')
    parser.add_argument('--trail', type=float, default=0.019, help='meters')
    parser.add_argument(
        '--steering-limit-deg', type=float, default=15.0, help='degrees'
    )
    parser.add_argument(
        '--max-interpolation-gap',
        type=float,
        default=0.2,
        help='maximum gap between neighboring samples to interpolate, seconds',
    )
    parser.add_argument('--min-speed', type=float, default=0.1, help='m/s')
    parser.add_argument(
        '--min-yaw-rate',
        type=float,
        default=0.05,
        help='minimum absolute command yaw rate for turning samples, rad/s',
    )
    parser.add_argument('--max-lag', type=float, default=1.0, help='seconds')
    parser.add_argument('--lag-step', type=float, default=0.05, help='seconds')
    args = parser.parse_args()
    args.output_dir = args.output_dir or Path(
        f'{args.bag}_rear_caster_analysis'
    )
    if (
        args.wheelbase <= 0.0
        or args.trail < 0.0
        or not 0.0 < args.steering_limit_deg <= 90.0
        or args.max_interpolation_gap <= 0.0
        or args.min_speed < 0.0
        or args.min_yaw_rate < 0.0
        or args.max_lag < 0.0
        or args.lag_step <= 0.0
    ):
        parser.error('invalid model parameter, threshold, or lag option')
    return args


def main() -> None:
    args = parse_args()
    analyze(args)


if __name__ == '__main__':
    main()
