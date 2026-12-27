#!/usr/bin/env python3
"""
Real USB serial bridge between Raspberry Pi 5 ROS 2 and ATLAS ESP32 firmware.
Configured for Amazon India defaults:
  JGB37-520 12V (1:30, 11 PPR @ 4x = 1320 ticks/rev), 65 mm wheel, 220 mm track, MPU6050 IMU.

Serial protocol (115200 baud, newline-terminated CSV):
  Pi -> ESP32:  V,<linear_x_mps>,<angular_z_radps>\n
  ESP32 -> Pi:  O,<left_ticks>,<right_ticks>,<gyro_z_radps>\n
"""
import math
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

WHEEL_RADIUS = 0.0325
WHEEL_SEPARATION = 0.22
TICKS_PER_WHEEL_REV = 1320  # 11 PPR * 30:1 gearbox * 4x quadrature
METERS_PER_TICK = (2.0 * math.pi * WHEEL_RADIUS) / TICKS_PER_WHEEL_REV


class Esp32SerialBridge(Node):
    def __init__(self):
        super().__init__('esp32_serial_bridge')
        self.declare_parameter('serial_port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('imu_yaw_alpha', 0.85)
        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baudrate').value
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.imu_alpha = max(0.0, min(1.0, float(self.get_parameter('imu_yaw_alpha').value)))

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.tf_br = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.prev_l = None
        self.prev_r = None
        self.last_time = self.get_clock().now()

        self.create_timer(0.02, self.read_serial)
        self.get_logger().info(
            f'Connected to ESP32 on {port} @ {baud} (use_imu_yaw={self.use_imu_yaw})'
        )

    def on_cmd_vel(self, msg: Twist):
        line = f'V,{msg.linear.x:.4f},{msg.angular.z:.4f}\n'
        try:
            self.ser.write(line.encode('ascii'))
        except serial.SerialException as exc:
            self.get_logger().warn(f'Serial write error: {exc}')

    def read_serial(self):
        while self.ser.in_waiting:
            raw = self.ser.readline().decode('ascii', errors='ignore').strip()
            if raw.startswith('# '):
                self.get_logger().info(f'ESP32: {raw[2:]}')
                continue
            if not raw.startswith('O,'):
                continue
            parts = raw.split(',')
            if len(parts) < 4:
                continue
            try:
                ticks_l, ticks_r = int(parts[1]), int(parts[2])
                gyro_z = float(parts[3])
            except ValueError:
                continue

            now = self.get_clock().now()
            dt = max(1e-4, (now - self.last_time).nanoseconds * 1e-9)
            self.last_time = now

            if self.prev_l is None:
                self.prev_l, self.prev_r = ticks_l, ticks_r
                continue

            dl = (ticks_l - self.prev_l) * METERS_PER_TICK
            dr = (ticks_r - self.prev_r) * METERS_PER_TICK
            self.prev_l, self.prev_r = ticks_l, ticks_r

            dist = 0.5 * (dr + dl)
            d_yaw_enc = (dr - dl) / WHEEL_SEPARATION
            if self.use_imu_yaw and abs(gyro_z) > 1e-4:
                d_yaw = self.imu_alpha * (gyro_z * dt) + (1.0 - self.imu_alpha) * d_yaw_enc
            else:
                d_yaw = d_yaw_enc

            self.x += dist * math.cos(self.yaw + 0.5 * d_yaw)
            self.y += dist * math.sin(self.yaw + 0.5 * d_yaw)
            self.yaw += d_yaw

            stamp = now.to_msg()
            qz = math.sin(self.yaw * 0.5)
            qw = math.cos(self.yaw * 0.5)

            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.pose.covariance[0] = 0.02
            odom.pose.covariance[7] = 0.02
            odom.pose.covariance[35] = 0.04
            odom.twist.twist.linear.x = dist / dt
            odom.twist.twist.angular.z = d_yaw / dt
            odom.twist.covariance[0] = 0.04
            odom.twist.covariance[35] = 0.06
            self.odom_pub.publish(odom)

            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = 'imu_link'
            imu.orientation.z = qz
            imu.orientation.w = qw
            imu.angular_velocity.z = gyro_z
            imu.angular_velocity_covariance[8] = 0.01
            self.imu_pub.publish(imu)

            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = Esp32SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.ser.write(b'V,0.0,0.0\n')
            node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
