#!/usr/bin/env python3
"""SpaceTry-style event-centric telemetry & PASS/DEGRADED/FAIL evaluator for VP774A."""
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from nav2_msgs.msg import CollisionMonitorState


class SpaceTryEvaluator(Node):
    def __init__(self, trial_label: str):
        super().__init__("spacetry_mission_evaluator")
        self.trial_label = trial_label
        self.start_wall = time.time()

        # Metrics state
        self.min_battery_v = float("inf")
        self.last_battery_v = 0.0
        self.total_dist_m = 0.0
        self.last_xy = None
        self.stop_events = 0
        self.slow_events = 0
        self.last_cm_action = 0
        self.bt_counts = {
            "ReactionEvent": 0,
            "DetectionEvent": 0,
            "RecoveryEvent": 0,
            "AdaptationEvent": 0,
        }
        self.events = []

        # Output paths
        rover_root = Path(os.environ.get("ROVER", str(Path.cwd().parent)))
        self.log_dir = rover_root / "ros2_ws/logs"
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.csv_path = self.log_dir / f"spacetry_{trial_label}_{stamp}.csv"
        self.md_path = self.log_dir / f"spacetry_{trial_label}_{stamp}_report.md"

        self.csv_file = self.csv_path.open("w", newline="")
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow([
            "elapsed_s", "source", "event_type", "detail", "distance_m", "battery_v"
        ])
        self.csv_file.flush()

        # Subscribers (read-only observer: zero interference with /cmd_vel)
        self.create_subscription(String, "/spacetry/bt_events", self.bt_event_cb, 20)
        self.create_subscription(
            CollisionMonitorState, "/collision_monitor_state", self.cm_state_cb, 10
        )
        self.create_subscription(BatteryState, "/battery_state", self.battery_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)

        self.get_logger().info(
            f"SpaceTry Evaluator recording trial '{trial_label}' -> {self.csv_path}"
        )

    def record(self, source: str, event_type: str, detail: str):
        elapsed = time.time() - self.start_wall
        row = [
            f"{elapsed:.2f}",
            source,
            event_type,
            detail,
            f"{self.total_dist_m:.3f}",
            f"{self.last_battery_v:.2f}",
        ]
        self.events.append(row)
        self.writer.writerow(row)
        self.csv_file.flush()
        self.get_logger().info(
            f"[{elapsed:6.2f}s] [{source}] {event_type}: {detail} "
            f"(d={self.total_dist_m:.2f}m, V={self.last_battery_v:.2f}V)"
        )

    def bt_event_cb(self, msg: String):
        try:
            payload = json.loads(msg.data)
            ev_type = payload.get("event_type", "BTEvent")
            detail = payload.get("detail", msg.data)
        except json.JSONDecodeError:
            ev_type = "BTEvent"
            detail = msg.data
        if ev_type in self.bt_counts:
            self.bt_counts[ev_type] += 1
        self.record("WaitForDynamicDoor", ev_type, detail)

    def cm_state_cb(self, msg: CollisionMonitorState):
        action = int(getattr(msg, "action_type", 0))
        poly = getattr(msg, "polygon_name", "")
        if action != self.last_cm_action:
            if action == 1:  # STOP
                self.stop_events += 1
                self.record("collision_monitor", "SafetyStop", f"PolygonStop active ({poly})")
            elif action == 2:  # SLOWDOWN
                self.slow_events += 1
                self.record("collision_monitor", "SafetySlow", f"PolygonSlow active ({poly})")
            elif self.last_cm_action in (1, 2) and action == 0:
                self.record("collision_monitor", "SafetyClear", "Corridor safety polygon clear")
            self.last_cm_action = action

    def battery_cb(self, msg: BatteryState):
        if msg.voltage > 0.1:
            self.last_battery_v = msg.voltage
            if msg.voltage < self.min_battery_v:
                self.min_battery_v = msg.voltage

    def odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.last_xy is None:
            self.last_xy = (x, y)
            return
        step = math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        if step >= 0.5:
            self.last_xy = (x, y)
        elif step >= 0.005:
            self.total_dist_m += step
            self.last_xy = (x, y)
    def write_markdown_report(self):
        duration_s = time.time() - self.start_wall
        min_v = self.min_battery_v if math.isfinite(self.min_battery_v) else 0.0

        # Non-binary SpaceTry oracle
        if min_v > 0.0 and min_v < 11.0:
            safety_oracle = "FAIL (Low Battery < 11.0 V)"
        elif self.stop_events > 2 or self.bt_counts["AdaptationEvent"] > 0:
            safety_oracle = "DEGRADED (Stop/Timeout Escalation Occurred)"
        else:
            safety_oracle = "PASS"

        lines = [
            f"# SpaceTry Trial Report — `{self.trial_label}`",
            "",
            f"- **Duration:** {duration_s:.2f} s",
            f"- **Path Length (Odom):** {self.total_dist_m:.3f} m",
            f"- **Minimum Battery Voltage:** {min_v:.2f} V",
            f"- **Safety Oracle:** **{safety_oracle}**",
            f"- **Door Hold Entries (`ReactionEvent`):** {self.bt_counts['ReactionEvent']}",
            f"- **Servo Motion Confirmed (`DetectionEvent`):** {self.bt_counts['DetectionEvent']}",
            f"- **Door Open Pass-Throughs (`RecoveryEvent`):** {self.bt_counts['RecoveryEvent']}",
            f"- **Timeout Detour Escalations (`AdaptationEvent`):** {self.bt_counts['AdaptationEvent']}",
            f"- **Collision Monitor Stops / Slowdowns:** {self.stop_events} / {self.slow_events}",
            f"- **Raw CSV Artifact:** `{self.csv_path.name}`",
            "",
            "## Event Timeline",
            "| Time (s) | Source | Event Type | Detail | Dist (m) | Bat (V) |",
            "| ---: | :--- | :--- | :--- | ---: | ---: |",
        ]
        for row in self.events:
            lines.append(f"| {row[0]} | {row[1]} | {row[2]} | {row[3]} | {row[4]} | {row[5]} |")

        self.md_path.write_text("\n".join(lines) + "\n")
        print(f"\nSaved SpaceTry report: {self.md_path}")
        print(f"Safety Oracle: {safety_oracle}")


def main():
    trial_label = sys.argv[1] if len(sys.argv) > 1 else "competition_trial"
    rclpy.init()
    node = SpaceTryEvaluator(trial_label)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write_markdown_report()
        node.csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.try_shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    main()
