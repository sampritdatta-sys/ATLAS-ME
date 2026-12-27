#!/usr/bin/env python3
"""Hardware-free fake ESP32 ROS 2 node with 500 ms watchdog & /odom publisher."""
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

WATCHDOG_SEC = 0.500


class FakeEsp32Node(Node):
    def __init__(self):
        super().__init__('fake_esp32_node')
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_br = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd = time.monotonic()
        self.last_tick = time.monotonic()

        self.create_timer(1.0 / 30.0, self.update)
        self.get_logger().info('Fake ESP32 ready: /cmd_vel -> /odom + /tf')

    def on_cmd_vel(self, msg: Twist):
        self.cmd_vx = msg.linear.x
        self.cmd_wz = msg.angular.z
        self.last_cmd = time.monotonic()

    def update(self):
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now

        if (now - self.last_cmd) > WATCHDOG_SEC:
            vx, wz = 0.0, 0.0
        else:
            vx, wz = self.cmd_vx, self.cmd_wz

        mid_yaw = self.yaw + wz * dt * 0.5
        self.x += vx * math.cos(mid_yaw) * dt
        self.y += vx * math.sin(mid_yaw) * dt
        self.yaw += wz * dt

        stamp = self.get_clock().now().to_msg()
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
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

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
    node = FakeEsp32Node()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
