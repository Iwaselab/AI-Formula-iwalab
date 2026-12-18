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

"""Publish simulated drive-wheel speeds using the encoder CAN frame layout."""

import math
from typing import List

import rclpy
from can_msgs.msg import Frame
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


ENCODER_CAN_ID = 0x711
JOINT_STATE_TOPIC = '/joint_states'
VEHICLE_INFO_TOPIC = '/aiformula_sensing/vehicle_info'


def wheel_angular_velocity_to_rpm(
    angular_velocity: float,
    gear_ratio: float,
) -> int:
    """Convert wheel joint angular velocity to signed motor RPM."""
    if not math.isfinite(angular_velocity):
        raise ValueError('wheel angular velocity must be finite')
    if not math.isfinite(gear_ratio) or gear_ratio <= 0.0:
        raise ValueError('gear ratio must be finite and positive')
    motor_rpm = angular_velocity * 60.0 / (2.0 * math.pi) * gear_ratio
    rounded_rpm = round(motor_rpm)
    if not -(2 ** 31) <= rounded_rpm < 2 ** 31:
        raise ValueError('wheel RPM does not fit in a signed 32-bit value')
    return rounded_rpm


def encode_wheel_rpm_payload(
    left_rpm: int,
    right_rpm: int,
) -> List[int]:
    """Encode the 0x711 payload: right signed RPM, then left signed RPM."""
    for rpm in (left_rpm, right_rpm):
        if not -(2 ** 31) <= rpm < 2 ** 31:
            raise ValueError('wheel RPM does not fit in a signed 32-bit value')
    return list(
        int(right_rpm).to_bytes(4, 'little', signed=True)
        + int(left_rpm).to_bytes(4, 'little', signed=True)
    )


class SimulatedEncoder(Node):
    """Bridge Gazebo wheel joint speeds to the compensator's CAN input."""

    def __init__(self) -> None:
        super().__init__('simulated_encoder')
        self.declare_parameter('joint_state_topic', JOINT_STATE_TOPIC)
        self.declare_parameter('output_topic', VEHICLE_INFO_TOPIC)
        self.declare_parameter('wheel.gear_ratio', 1.0)

        self._joint_state_topic = str(
            self.get_parameter('joint_state_topic').value
        )
        self._output_topic = str(self.get_parameter('output_topic').value)
        self._gear_ratio = float(
            self.get_parameter('wheel.gear_ratio').value
        )
        if not math.isfinite(self._gear_ratio) or self._gear_ratio <= 0.0:
            raise ValueError('wheel.gear_ratio must be finite and positive')

        self._warned_bad_joint_state = False
        self._encoder_publisher = self.create_publisher(
            Frame, self._output_topic, qos_profile_sensor_data
        )
        self._joint_state_subscription = self.create_subscription(
            JointState,
            self._joint_state_topic,
            self._on_joint_state,
            qos_profile_sensor_data,
        )

    def _on_joint_state(self, message: JointState) -> None:
        try:
            left_index = message.name.index('wheel_left_joint')
            right_index = message.name.index('wheel_right_joint')
            left_rpm = wheel_angular_velocity_to_rpm(
                message.velocity[left_index], self._gear_ratio
            )
            right_rpm = wheel_angular_velocity_to_rpm(
                message.velocity[right_index], self._gear_ratio
            )
        except (ValueError, IndexError) as error:
            if not self._warned_bad_joint_state:
                self.get_logger().warning(
                    f'Ignoring invalid wheel joint state: {error}'
                )
                self._warned_bad_joint_state = True
            return

        frame = Frame()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.header.frame_id = 'simulated_encoder'
        frame.id = ENCODER_CAN_ID
        frame.dlc = 8
        frame.data = encode_wheel_rpm_payload(left_rpm, right_rpm)
        self._encoder_publisher.publish(frame)
        self._warned_bad_joint_state = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimulatedEncoder()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
