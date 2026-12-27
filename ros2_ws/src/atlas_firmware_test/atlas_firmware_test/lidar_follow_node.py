#!/usr/bin/env python3
"""
ATLAS Real-Hardware Lidar Person Follower Node (ROS 2 Jazzy + RPLIDAR A1M8)

Tracks the closest compact person/leg cluster in front of the robot directly
from /scan (no extra camera required!) with predictive velocity smoothing,
velocity-matched cruising, and side obstacle avoidance.

Note: In cluttered rooms, a 2D lidar can briefly lock onto a narrow table leg
if a person steps away. Stand 0.8-1.6 m directly in front of ATLAS to lock on.

Run on Raspberry Pi 5:
  ros2 run atlas_firmware_test lidar_follow_node
  ros2 run atlas_firmware_test lidar_follow_node --ros-args -p follow_distance:=0.95
"""
import math
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


def normalize_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def find_target_cluster(
    msg: LaserScan,
    prev_xy: Optional[Tuple[float, float]],
    min_range: float = 0.32,
    max_range: float = 2.6,
) -> Optional[Tuple[float, float]]:
    """Return centroid (x, y) in laser frame of the best person-sized foreground cluster."""
    pts: List[Tuple[float, float]] = []
    angle = msg.angle_min
    rmin = max(min_range, msg.range_min)
    rmax = min(max_range, msg.range_max)

    for r in msg.ranges:
        if math.isfinite(r) and rmin <= r <= rmax:
            a = normalize_angle(angle)
            # Search wide forward cone (+/- 75 deg) when locking on, tighter when tracking
            limit = 1.65 if prev_xy is not None else 1.15
            if abs(a) <= limit:
                pts.append((r * math.cos(a), r * math.sin(a)))
        angle += msg.angle_increment

    if not pts:
        return None

    # Simple Euclidean jump clustering
    clusters: List[List[Tuple[float, float]]] = [[pts[0]]]
    for px, py in pts[1:]:
        lx, ly = clusters[-1][-1]
        if math.hypot(px - lx, py - ly) < 0.22:
            clusters[-1].append((px, py))
        else:
            clusters.append([(px, py)])

    best_score = float('inf')
    best_xy: Optional[Tuple[float, float]] = None

    for cl in clusters:
        if len(cl) < 3:
            continue
        xs = [p[0] for p in cl]
        ys = [p[1] for p in cl]
        cx = sum(xs) / len(xs)
        cy = sum(ys) / len(ys)
        width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        # Filter out flat wide walls (>0.65 m wide) and keep person/leg-width objects
        if width > 0.65:
            continue
        dist = math.hypot(cx, cy)
        if prev_xy is not None:
            jump = math.hypot(cx - prev_xy[0], cy - prev_xy[1])
            if jump > 0.85:
                continue
            score = jump * 2.5 + dist * 0.25
        else:
            score = dist + abs(math.atan2(cy, cx)) * 0.6
        if score < best_score:
            best_score = score
            best_xy = (cx, cy)

    return best_xy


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


class LidarFollowNode(Node):
    def __init__(self) -> None:
        super().__init__('lidar_follow_node')
        self.declare_parameter('follow_distance', 0.95)
        self.declare_parameter('max_speed', 0.30)
        self.declare_parameter('max_angular', 1.15)
        self.follow_distance = float(self.get_parameter('follow_distance').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.max_angular = float(self.get_parameter('max_angular').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data
        )
        self.prev_xy: Optional[Tuple[float, float]] = None
        self.prev_t: float = 0.0
        self.filt_vx: float = 0.0
        self.filt_vy: float = 0.0
        self.last_seen_t: float = 0.0
        self.sectors: Dict[str, float] = {
            k: 12.0 for k in ('front', 'front_left', 'left', 'rear', 'right', 'front_right')
        }
        self.get_logger().info(
            f'ATLAS lidar_follow_node started (target gap {self.follow_distance:.2f} m)'
        )

    def on_scan(self, msg: LaserScan) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        self.sectors = scan_to_sectors(msg)
        target = find_target_cluster(msg, self.prev_xy)

        cmd = Twist()
        if target is None:
            if now - self.last_seen_t > 0.6:
                self.prev_xy = None
                self.filt_vx = 0.0
                self.filt_vy = 0.0
            self.cmd_pub.publish(cmd)
            return

        tx, ty = target
        dt = max(0.05, now - self.prev_t) if self.prev_t > 0.0 else 0.1
        if self.prev_xy is not None:
            raw_vx = (tx - self.prev_xy[0]) / dt
            raw_vy = (ty - self.prev_xy[1]) / dt
            alpha = 0.35
            self.filt_vx = alpha * raw_vx + (1.0 - alpha) * self.filt_vx
            self.filt_vy = alpha * raw_vy + (1.0 - alpha) * self.filt_vy
        self.prev_xy = (tx, ty)
        self.prev_t = now
        self.last_seen_t = now

        distance = math.hypot(tx, ty)
        lead_t = 0.25 if distance > self.follow_distance else 0.0
        aim_x = tx + max(-0.25, min(0.25, self.filt_vx * lead_t))
        aim_y = ty + max(-0.25, min(0.25, self.filt_vy * lead_t))
        err = math.atan2(aim_y, aim_x)

        s = self.sectors
        hard_stop = max(0.60, self.follow_distance * 0.76)
        hold_band = 0.12

        # Exclude tracked person's body from front/side obstacle repulsion
        person_margin = 0.38
        obs_front = s['front'] if s['front'] < max(0.28, distance - person_margin) else 9.0
        obs_fl = s['front_left'] if s['front_left'] < distance - person_margin else 9.0
        obs_fr = s['front_right'] if s['front_right'] < distance - person_margin else 9.0

        avoid_bias = 0.0
        if obs_fr < 0.56:
            avoid_bias += 0.65 * (1.0 - obs_fr / 0.56)
        if obs_fl < 0.56:
            avoid_bias -= 0.65 * (1.0 - obs_fl / 0.56)

        wz = 0.0 if (abs(err) < 0.04 and abs(avoid_bias) < 0.05) else max(
            -self.max_angular, min(self.max_angular, err * 2.4 + avoid_bias)
        )

        if distance < hard_stop:
            cmd.linear.x = -min(self.max_speed * 0.6, max(0.10, (hard_stop - distance) * 1.1)) if s['rear'] > 0.32 else 0.0
            cmd.angular.z = wz
        elif distance <= self.follow_distance + hold_band:
            cmd.linear.x = 0.0
            cmd.angular.z = wz
        elif obs_front < 0.36:
            turn_dir = 1.0 if (s['front_left'] + s['left']) >= (s['front_right'] + s['right']) else -1.0
            cmd.linear.x = 0.0
            cmd.angular.z = turn_dir * 0.85
        elif abs(err) > 1.10:
            cmd.linear.x = 0.0
            cmd.angular.z = wz
        else:
            gap_err = distance - self.follow_distance
            vx = min(self.max_speed, max(0.10, gap_err * 0.72)) * max(0.45, 1.0 - abs(err) / 1.45)
            cmd.linear.x = vx
            cmd.angular.z = wz

        self.cmd_pub.publish(cmd)

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())


def main() -> None:
    rclpy.init()
    node = LidarFollowNode()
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
