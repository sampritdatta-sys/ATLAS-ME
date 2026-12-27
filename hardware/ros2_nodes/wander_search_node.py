#!/usr/bin/env python3
"""
ATLAS Collision-Free Search / Wander Node (ROS 2 Jazzy + RPLIDAR A1M8)

Ports ATLAS's safe exploratory wandering controller to real hardware.
Subscribes to /scan (360-degree RPLIDAR A1M8) and publishes safe /cmd_vel
commands so ATLAS explores an unknown room without collisions.

Run on Raspberry Pi 5:
  ros2 run atlas_firmware_test wander_search_node
  ros2 run atlas_firmware_test wander_search_node --ros-args -p max_speed:=0.22
"""
import math
import random
from typing import Dict

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


def normalize_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def scan_to_sectors(msg: LaserScan) -> Dict[str, float]:
    buckets = {
        'front': [],
        'front_left': [],
        'left': [],
        'rear': [],
        'right': [],
        'front_right': [],
    }
    angle = msg.angle_min
    rmin = max(0.15, msg.range_min)
    rmax = min(12.0, msg.range_max)
    for r in msg.ranges:
        if math.isfinite(r) and rmin <= r <= rmax:
            deg = math.degrees(normalize_angle(angle))
            if -30.0 <= deg <= 30.0:
                buckets['front'].append(r)
            elif 30.0 < deg <= 75.0:
                buckets['front_left'].append(r)
            elif 75.0 < deg <= 135.0:
                buckets['left'].append(r)
            elif -75.0 <= deg < -30.0:
                buckets['front_right'].append(r)
            elif -135.0 <= deg < -75.0:
                buckets['right'].append(r)
            else:
                buckets['rear'].append(r)
        angle += msg.angle_increment

    return {k: (min(v) if v else 12.0) for k, v in buckets.items()}


class WanderSearchNode(Node):
    def __init__(self) -> None:
        super().__init__('wander_search_node')
        self.declare_parameter('max_speed', 0.22)
        self.declare_parameter('max_angular', 0.90)
        self.declare_parameter('stop_dist', 0.42)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.stop_dist = float(self.get_parameter('stop_dist').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data
        )
        self.sectors: Dict[str, float] = {
            k: 12.0 for k in ('front', 'front_left', 'left', 'rear', 'right', 'front_right')
        }
        self.has_scan = False
        self.rng = random.Random()
        self.turn_bias = 0.0
        self.next_turn_time = 0.0
        self.blocked_since = None

        self.create_timer(0.10, self.control_loop)  # 10 Hz
        self.get_logger().info('ATLAS wander_search_node started (Ctrl+C to stop safely)')

    def on_scan(self, msg: LaserScan) -> None:
        self.sectors = scan_to_sectors(msg)
        self.has_scan = True

    def control_loop(self) -> None:
        if not self.has_scan:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        s = self.sectors
        front = s['front']
        fl = s['front_left']
        fr = s['front_right']
        left = s['left']
        right = s['right']
        rear = s['rear']

        cmd = Twist()

        # Periodically introduce a gentle random steering bias to explore all corners
        if now >= self.next_turn_time:
            open_dir = 0.35 if (fl + left) >= (fr + right) else -0.35
            self.turn_bias = open_dir + self.rng.uniform(-0.45, 0.45)
            self.next_turn_time = now + self.rng.uniform(2.2, 4.0)

        # Tight box-in escape: gently reverse if safe behind
        if front < 0.28 and fl < 0.36 and fr < 0.36:
            turn_dir = 1.0 if (fl + left) >= (fr + right) else -1.0
            cmd.linear.x = -0.10 if rear > 0.42 else 0.0
            cmd.angular.z = turn_dir * self.max_angular * 0.9
            self.cmd_pub.publish(cmd)
            return

        # Front obstacle: stop forward motion and turn toward the wider opening
        if front < self.stop_dist:
            if self.blocked_since is None:
                self.blocked_since = now
            turn_dir = 1.0 if (fl * 0.65 + left * 0.35) >= (fr * 0.65 + right * 0.35) else -1.0
            cmd.linear.x = 0.0
            cmd.angular.z = turn_dir * self.max_angular * 0.9
            if now - self.blocked_since > 1.2:
                self.next_turn_time = now + 2.0
            self.cmd_pub.publish(cmd)
            return

        self.blocked_since = None

        avoid_bias = 0.0
        if fr < 0.68:
            avoid_bias += 0.90 * (1.0 - fr / 0.68)
        if fl < 0.68:
            avoid_bias -= 0.90 * (1.0 - fl / 0.68)
        if right < 0.40:
            avoid_bias += 0.45 * (1.0 - right / 0.40)
        if left < 0.40:
            avoid_bias -= 0.45 * (1.0 - left / 0.40)

        wz = max(-self.max_angular, min(self.max_angular, self.turn_bias * 0.6 + avoid_bias))
        vx = self.max_speed * max(0.40, 1.0 - abs(wz) / (self.max_angular * 1.4))
        if front < self.stop_dist + 0.32:
            vx *= max(0.30, (front - self.stop_dist) / 0.32)

        cmd.linear.x = vx
        cmd.angular.z = wz
        self.cmd_pub.publish(cmd)

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())


def main() -> None:
    rclpy.init()
    node = WanderSearchNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
