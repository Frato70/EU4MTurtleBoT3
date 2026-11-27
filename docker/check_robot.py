#!/usr/bin/env python3
"""Read-only startup check. Does not authorize motion or provide a watchdog."""
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = Node('robot_startup_check')
    latest = {}
    def scan_cb(msg):
        latest['scan'] = msg
    def odom_cb(msg):
        latest['odom'] = msg
    node.create_subscription(LaserScan, '/scan', scan_cb, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', odom_cb, qos_profile_sensor_data)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = time.monotonic() + 25
    good = 0
    previous = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if 'scan' not in latest or 'odom' not in latest:
                continue
            scan, odom = latest['scan'], latest['odom']
            stamp = Time.from_msg(scan.header.stamp)
            now = node.get_clock().now().nanoseconds
            scan_age = (now - stamp.nanoseconds) / 1e9
            odom_age = (now - Time.from_msg(odom.header.stamp).nanoseconds) / 1e9
            valid = (0 <= scan_age <= 0.5 and 0 <= odom_age <= 0.5
                     and buffer.can_transform('odom', scan.header.frame_id, stamp))
            if not valid:
                good = 0
                continue
            if stamp.nanoseconds != previous:
                good += 1
                previous = stamp.nanoseconds
            if good >= 3:
                print(f'OK: /scan, /odom and timestamped TF; scan age={scan_age:.3f}s, odom age={odom_age:.3f}s', flush=True)
                return 0
        print('ERROR: missing or stale /scan, /odom or timestamped TF.', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    raise SystemExit(main())
