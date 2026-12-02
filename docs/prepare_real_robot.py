#!/usr/bin/env python3
"""Prepare provisional hardware profiles; never starts ROS or sends motor commands.

Run with Ubuntu's Python and python3-yaml. Measure the enclosing robot radius
from base_footprint, including attachments, before supplying --robot-radius.
The margins below are starting points for controlled tests, not certified
stopping distances. The output directory must not already exist.
"""
import argparse
import math
from pathlib import Path

import yaml


def real_time(value, stamped):
    if isinstance(value, dict):
        for key in value:
            if key == "use_sim_time":
                value[key] = False
            elif key == "enable_stamped_cmd_vel":
                value[key] = stamped
            else:
                real_time(value[key], stamped)
    elif isinstance(value, list):
        for item in value:
            real_time(item, stamped)


def make_profiles(package, radius, stamped):
    def read(relative):
        return yaml.safe_load((package / relative).read_text())

    nav = read("config/nav2/burger_maze_dynamic.yaml")
    slam = read("config/slam_toolbox/mapper_maze.yaml")
    explore = read("config/exploration/explore.yaml")
    for profile in (nav, slam, explore):
        real_time(profile, stamped)

    amcl = nav["amcl"]["ros__parameters"]
    amcl["set_initial_pose"] = False
    amcl.pop("initial_pose", None)
    nav["map_server"]["ros__parameters"]["yaml_filename"] = ""
    nav["lifecycle_manager_localization"]["ros__parameters"].update(
        bond_timeout=4.0, attempt_respawn_reconnection=False
    )

    controller = nav["controller_server"]["ros__parameters"]
    controller["progress_checker"]["required_movement_radius"] = 0.05
    controller["progress_checker"]["movement_time_allowance"] = 30.0
    controller["FollowPath"].update(
        min_vel_x=0.0, max_vel_x=0.05, max_speed_xy=0.05,
        max_vel_theta=0.3, min_speed_theta=0.0,
        acc_lim_x=0.2, decel_lim_x=-0.2,
        acc_lim_theta=0.6, decel_lim_theta=-0.6,
        debug_trajectory_details=False,
    )
    nav["behavior_server"]["ros__parameters"].update(
        max_rotational_vel=0.3, min_rotational_vel=0.1,
        rotational_acc_lim=0.6,
    )
    nav["velocity_smoother"]["ros__parameters"].update(
        max_velocity=[0.05, 0.0, 0.3],
        min_velocity=[-0.05, 0.0, -0.3],
        max_accel=[0.2, 0.0, 0.6],
        max_decel=[-0.2, 0.0, -0.6],
        velocity_timeout=0.5,
    )
    for name in ("local_costmap", "global_costmap"):
        costmap = nav[name][name]["ros__parameters"]
        costmap.pop("footprint", None)
        costmap["robot_radius"] = radius
        costmap["footprint_padding"] = 0.02
        costmap["inflation_layer"]["inflation_radius"] = max(0.30, radius + 0.15)

    cm = nav["collision_monitor"]["ros__parameters"]
    cm["polygons"] = ["PolygonStop", "PolygonSlow", "FootprintApproach"]
    cm["PolygonStop"].update(radius=radius + 0.12, min_points=1, enabled=True)
    cm["PolygonSlow"] = {
        "type": "circle", "radius": radius + 0.22,
        "action_type": "slowdown", "min_points": 1,
        "slowdown_ratio": 0.3, "visualize": True,
        "polygon_pub_topic": "polygon_slowdown", "enabled": True,
    }
    cm["FootprintApproach"].update(enabled=True, min_points=1)
    cm.pop("PolygonLimit", None)
    cm.pop("VelocityPolygonStop", None)

    # Remove simulation-specific named docking destinations.
    dock = nav.get("docking_server", {}).get("ros__parameters", {})
    for name in dock.pop("docks", []):
        dock.pop(name, None)

    return {"nav2.yaml": nav, "slam.yaml": slam, "explore.yaml": explore}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-radius", required=True, type=float,
                        help="Measured enclosing radius in metres from base_footprint.")
    parser.add_argument("--cmd-type", required=True, choices=["Twist", "TwistStamped"],
                        help="Actual type accepted by the TurtleBot motor subscriber.")
    parser.add_argument("--output", required=True, type=Path,
                        help="New directory for provisional profiles; never overwritten.")
    args = parser.parse_args()
    if not math.isfinite(args.robot_radius) or not 0.05 <= args.robot_radius <= 1.0:
        parser.error("--robot-radius must be finite and between 0.05 and 1.0 metres")
    if args.output.exists():
        parser.error("--output already exists; choose a fresh directory")
    package = Path(__file__).resolve().parents[1] / "ros2_ws/src/turtlebot_maze_sim"
    profiles = make_profiles(package, args.robot_radius, args.cmd_type == "TwistStamped")
    args.output.mkdir(parents=True)
    for name, profile in profiles.items():
        with (args.output / name).open("x") as stream:
            stream.write("# PROVISIONAL hardware test profile. Follow DEPLOYMENT_GUIDE.md.\n")
            yaml.safe_dump(profile, stream, sort_keys=False)
    print(f"Prepared {args.output.resolve()}")
    print("Not hardware-validated. Verify TF, command routing, footprint, scan range,")
    print("collision response and the Pi/OpenCR command-loss timeout before floor motion.")


if __name__ == "__main__":
    main()
