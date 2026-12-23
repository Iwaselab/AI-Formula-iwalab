import math
import rclpy
from rclpy.node import Node
from can_msgs.msg import Frame
from std_msgs.msg import Float32


class RearPotentiometer(Node):

    def __init__(self):
        super().__init__('rear_potentiometer')

        buffer_size = 10

        # Subscriber：CANデータの受信
        self.can_sub = self.create_subscription(
            Frame,
            'sub_can',
            self.can_frame_callback,
            buffer_size
        )

        # Publisher：LPF前の角度
        self.angle_pub = self.create_publisher(
            Float32,
            'pub_rear_wheel_yaw',
            buffer_size
        )

        # ★追加：Publisher：LPF後の角度
        self.angle_lpf_pub = self.create_publisher(
            Float32,
            'pub_rear_wheel_yaw_lpf',
            buffer_size
        )

        # -------- LPF parameters -------- #

        Fs = 100.0       # サンプリング周波数 [Hz]
        Fc = 1.9        # カットオフ周波数 [Hz]

        dt = 1.0 / Fs    # サンプリング周期 [s]
        tau = 1.0 / (2.0 * math.pi * Fc)  # 時定数 [s]

        # フィルタ係数
        self.alpha = dt / (tau + dt)

        # 前回のフィルタ出力値
        self.y_prev = None

    def can_frame_callback(self, msg):

        potentio_val = 0.0
        # -------- Voltage to Angle -------- #

        # 2026-12-22 実機校正: 機構の端(分度器で約±15 deg)でのカウント値から算出
        # CCW: 15 / (10.78 / 0.087) = 0.121, CW: 15 / (11.77 / 0.097) = 0.124
        # (旧値 CCW 0.087, CW 0.097 では角度を約3割小さく読んでいた)
        val_to_deg_ccw = 0.121
        val_to_deg_cw = 0.124
        max_val = 255

        if msg.id == 0x11:

            if msg.data[1] == 0:
                potentio_val = -(msg.data[0] * val_to_deg_ccw)

            elif msg.data[1] == 1:
                potentio_val = -((msg.data[0] + max_val) * val_to_deg_ccw)

            elif msg.data[1] == 255:
                potentio_val = (max_val - msg.data[0]) * val_to_deg_cw

            elif msg.data[1] == 254:
                potentio_val = ((max_val - msg.data[0]) + max_val) * val_to_deg_cw

            else:
                self.get_logger().error(
                    f"{msg.data[1]} is an unexpected value !"
                )
                return

            # degからradに変換
            potentio_val = math.radians(potentio_val)

            # -------- Raw data Publish -------- #
            # ★追加：LPF前の角度をPublish

            angle_msg = Float32()
            angle_msg.data = float(potentio_val)
            self.angle_pub.publish(angle_msg)

            # -------- Low-pass filter -------- #

            # 初回受信時の初期値設定
            if self.y_prev is None:
                self.y_prev = potentio_val

            # 一次遅れローパスフィルタ
            filtered_yaw = (
                self.alpha * potentio_val
                + (1.0 - self.alpha) * self.y_prev
            )

            # 次回のLPF計算のために保存
            self.y_prev = filtered_yaw

            # -------- LPF data Publish -------- #
            # ★追加：LPF後の角度をPublish

            angle_lpf_msg = Float32()
            angle_lpf_msg.data = float(filtered_yaw)
            self.angle_lpf_pub.publish(angle_lpf_msg)


def main(args=None):

    rclpy.init(args=args)

    rear_potentiometer = RearPotentiometer()

    rclpy.spin(rear_potentiometer)

    rear_potentiometer.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    