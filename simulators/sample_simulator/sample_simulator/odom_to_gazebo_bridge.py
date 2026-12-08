"""Bridge real-vehicle odometry into Gazebo and restamp Gazebo camera images."""

import math
from typing import Optional

from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import Image


def apply_pose_offset(
    pose: Pose,
    initial_x: float,
    initial_y: float,
    initial_z: float,
    initial_yaw: float,
) -> Pose:
    """Transform an odometry pose by an initial world-frame offset."""
    cos_yaw = math.cos(initial_yaw)
    sin_yaw = math.sin(initial_yaw)

    transformed = Pose()
    transformed.position.x = initial_x + cos_yaw * pose.position.x - sin_yaw * pose.position.y
    transformed.position.y = initial_y + sin_yaw * pose.position.x + cos_yaw * pose.position.y
    transformed.position.z = initial_z + pose.position.z

    # Multiply q_z(initial_yaw) * q_odom to compose yaw offset in world frame.
    az = math.sin(initial_yaw * 0.5)
    aw = math.cos(initial_yaw * 0.5)
    bx = pose.orientation.x
    by = pose.orientation.y
    bz = pose.orientation.z
    bw = pose.orientation.w

    transformed.orientation.x = aw * bx - az * by
    transformed.orientation.y = aw * by + az * bx
    transformed.orientation.z = aw * bz + az * bw
    transformed.orientation.w = aw * bw - az * bz
    return transformed


class OdomToGazeboBridge(Node):
    """Reflect vehicle odometry to a Gazebo entity and restamp camera images."""

    def __init__(self) -> None:
        """Initialize parameters, subscribers, publishers, and service client."""
        super().__init__('odom_to_gazebo_bridge')

        self._entity_name: str = str(self.declare_parameter('entity_name', 'ai_car1_vil').value)
        self._reference_frame: str = str(self.declare_parameter('reference_frame', 'world').value)
        self._initial_x: float = float(self.declare_parameter('initial_x', 0.0).value)
        self._initial_y: float = float(self.declare_parameter('initial_y', 0.0).value)
        self._initial_z: float = float(self.declare_parameter('initial_z', 0.0).value)
        self._initial_yaw: float = float(self.declare_parameter('initial_yaw', 0.0).value)
        update_rate_hz: float = float(self.declare_parameter('update_rate_hz', 30.0).value)
        enable_image_restamp: bool = bool(
            self.declare_parameter('enable_image_restamp', True).value
        )
        self._camera_frame_id: str = str(
            self.declare_parameter('camera_frame_id', 'zed_left_camera_optical_frame').value
        )

        if update_rate_hz <= 0.0:
            self.get_logger().warning(
                f'Invalid update_rate_hz={update_rate_hz}; falling back to 30.0 Hz.'
            )
            update_rate_hz = 30.0

        self._latest_odom: Optional[Odometry] = None
        self._pending_future: Optional[Future] = None
        self._logged_first_odom = False
        self._logged_first_state_ok = False
        self._logged_first_image = False

        # BEST_EFFORT subscriber connects to both RELIABLE and BEST_EFFORT publishers
        # without queueing stale frames.
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # Perception nodes (e.g. object_road_detector) subscribe with default RELIABLE QoS.
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )

        self._odom_sub = self.create_subscription(
            Odometry, 'sub_odom', self._odom_callback, sub_qos
        )
        self._state_client = self.create_client(SetEntityState, '/set_entity_state')

        if enable_image_restamp:
            self._image_pub = self.create_publisher(Image, 'pub_image', pub_qos)
            self._image_sub = self.create_subscription(
                Image, 'sub_image', self._image_callback, sub_qos
            )

        self._timer = self.create_timer(1.0 / update_rate_hz, self._timer_callback)

        self.get_logger().info(
            f'Initialized OdomToGazeboBridge for entity="{self._entity_name}" '
            f'at ({self._initial_x:.2f}, {self._initial_y:.2f}, {self._initial_z:.2f}, '
            f'yaw={self._initial_yaw:.3f} rad), rate={update_rate_hz:.1f} Hz, '
            f'image_restamp={enable_image_restamp}'
        )

    def _odom_callback(self, msg: Odometry) -> None:
        if not self._logged_first_odom:
            self._logged_first_odom = True
            self.get_logger().info('Received first odometry message.')
        self._latest_odom = msg

    def _image_callback(self, msg: Image) -> None:
        if not self._logged_first_image:
            self._logged_first_image = True
            self.get_logger().info('Received first Gazebo camera image; restamping to wall time.')
        msg.header.stamp = self.get_clock().now().to_msg()
        if self._camera_frame_id:
            msg.header.frame_id = self._camera_frame_id
        self._image_pub.publish(msg)

    def _timer_callback(self) -> None:
        if self._latest_odom is None:
            return
        if self._pending_future is not None and not self._pending_future.done():
            return
        if not self._state_client.service_is_ready():
            self.get_logger().warning(
                'Waiting for /set_entity_state service (ensure libgazebo_ros_state.so is loaded).',
                throttle_duration_sec=5.0,
            )
            return

        req = SetEntityState.Request()
        req.state.name = self._entity_name
        req.state.reference_frame = self._reference_frame
        req.state.pose = apply_pose_offset(
            self._latest_odom.pose.pose,
            self._initial_x,
            self._initial_y,
            self._initial_z,
            self._initial_yaw,
        )

        self._pending_future = self._state_client.call_async(req)
        self._pending_future.add_done_callback(self._on_set_state_done)

    def _on_set_state_done(self, future: Future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'/set_entity_state call failed: {exc}',
                throttle_duration_sec=5.0,
            )
            return

        if response is None or not response.success:
            self.get_logger().warning(
                f'Failed to update entity "{self._entity_name}" state in Gazebo.',
                throttle_duration_sec=5.0,
            )
        elif not self._logged_first_state_ok:
            self._logged_first_state_ok = True
            self.get_logger().info(
                f'Successfully updated entity "{self._entity_name}" in Gazebo.'
            )


def main(args=None) -> None:
    """Run the odom_to_gazebo_bridge node."""
    rclpy.init(args=args)
    node = OdomToGazeboBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
