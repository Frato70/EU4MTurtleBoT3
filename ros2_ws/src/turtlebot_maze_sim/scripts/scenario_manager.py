#!/usr/bin/env python3

"""Manage optional Gazebo maze objects at runtime.

Usage:
  scenario_manager.py spawn box --scale 1.5
  scenario_manager.py remove box
  scenario_manager.py spawn gates --scale 1.5
  scenario_manager.py remove gates

Gazebo and ROS 2 must already be running.
"""

import argparse
import importlib.util
import os
import signal
import subprocess
import sys
import time

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_prefix


PACKAGE = "turtlebot_maze_sim"
WORLD = "maze_world"

STATE_DIR = Path("/tmp/turtlebot_maze_scenario_manager")
STATE_DIR.mkdir(parents=True, exist_ok=True)

CONTROLLER_PID = STATE_DIR / "random_gates.pid"
CONTROLLER_LOG = STATE_DIR / "random_gates.log"


def load_simulation_module():
    """Reuse geometry definitions from simulation.launch.py."""

    share = Path(get_package_share_directory(PACKAGE))
    launch_file = share / "launch" / "simulation.launch.py"

    if not launch_file.exists():
        raise RuntimeError(
            f"Simulation launch not found: {launch_file}"
        )

    spec = importlib.util.spec_from_file_location(
        "maze_simulation_geometry",
        str(launch_file),
    )

    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load simulation.launch.py")

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    return module, share


def run_command(command):
    print("+", " ".join(map(str, command)), flush=True)
    subprocess.run(command, check=True)


def spawn_model(name, sdf_file, x, y, z, yaw):
    run_command([
        "ros2", "run", "ros_gz_sim", "create",
        "-world", WORLD,
        "-name", name,
        "-file", str(sdf_file),
        "-x", str(x),
        "-y", str(y),
        "-z", str(z),
        "-Y", str(yaw),
    ])


def remove_model(name):
    command = [
        "gz", "service",
        "-s", f"/world/{WORLD}/remove",
        "--reqtype", "gz.msgs.Entity",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "5000",
        "--req", f'name: "{name}", type: MODEL',
    ]

    print(f"Removing {name}...", flush=True)

    result = subprocess.run(
        command,
        capture_output=True,
        text=True,
    )

    output = result.stdout + result.stderr

    if result.returncode != 0:
        raise RuntimeError(
            f"Could not remove {name}:\n{output}"
        )

    print(output.strip())

    if "data: false" in output.lower():
        raise RuntimeError(
            f"Gazebo did not remove model {name}"
        )


def spawn_box(args, sim, share):
    sdf_file = STATE_DIR / "maze_obstacle.sdf"

    sim.generate_obstacle(
        sdf_file,
        args.scale,
        args.length,
        args.width,
        args.height,
    )

    spawn_model(
        "maze_obstacle",
        sdf_file,
        args.x * args.scale,
        args.y * args.scale,
        args.height / 2.0,
        args.yaw,
    )

    print("Box inserted successfully.")


def pid_is_running(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def controller_is_running():
    if not CONTROLLER_PID.exists():
        return False

    try:
        pid = int(CONTROLLER_PID.read_text().strip())
    except ValueError:
        return False

    if not pid_is_running(pid):
        return False

    # Avoid confusing an unrelated process with our controller.
    cmdline_file = Path(f"/proc/{pid}/cmdline")

    try:
        cmdline = cmdline_file.read_bytes()
        return b"random_gates.py" in cmdline
    except OSError:
        return False


def start_gate_controller(gates, scale):
    if controller_is_running():
        raise RuntimeError(
            "The scenario manager gate controller "
            "is already running."
        )

    params = {
        "use_sim_time": "true",
        "world_name": WORLD,
        "speed_mps": 0.08,
        "update_rate_hz": 20.0,
        "service_timeout_ms": 1200,
        "max_extension_limit": 0.65 * scale,
        "open_min_s": 8.0,
        "open_max_s": 16.0,
        "closed_min_s": 5.0,
        "closed_max_s": 11.0,
        "startup_delay_s": 5.0,
        "seed": -1,
    }

    for name, x, y, yaw, extension in gates:
        params[f"{name}_x"] = float(x) * scale
        params[f"{name}_y"] = float(y) * scale
        params[f"{name}_z"] = 0.13
        params[f"{name}_yaw"] = float(yaw)
        params[f"{name}_extension"] = (
            float(extension) * scale
        )

    executable = (
        Path(get_package_prefix(PACKAGE))
        / "lib"
        / PACKAGE
        / "random_gates.py"
    )

    command = [
        str(executable),
        "--ros-args",
    ]

    for name, value in params.items():
        command.extend([
            "-p",
            f"{name}:={value}",
        ])

    with CONTROLLER_LOG.open("a") as log:
        process = subprocess.Popen(
            command,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    CONTROLLER_PID.write_text(str(process.pid))

    print(
        f"Gate controller started (PID {process.pid})."
    )
    print(f"Log: {CONTROLLER_LOG}")


def stop_gate_controller():
    if not controller_is_running():
        print("No manager-owned gate controller running.")
        CONTROLLER_PID.unlink(missing_ok=True)
        return

    pid = int(CONTROLLER_PID.read_text().strip())

    print(f"Stopping gate controller (PID {pid})...")

    os.killpg(pid, signal.SIGINT)

    # Give ROS a moment to shut down cleanly.
    time.sleep(1.5)

    if controller_is_running():
        print(
            "Controller has not stopped yet. "
            "Check its log before removing the gates."
        )
        raise RuntimeError("Gate controller still running")

    CONTROLLER_PID.unlink(missing_ok=True)


def spawn_gates(args, sim, share):
    if controller_is_running():
        raise RuntimeError(
            "Gates controller already running. "
            "Remove existing gates first."
        )

    scaled_file = STATE_DIR / "gate_scaled.sdf"

    sim.generate_gate(
        share / "models" / "gates" / "model.sdf",
        scaled_file,
        args.scale,
    )

    gates = sim.GATE_DEFAULTS
    created = []

    try:
        for name, x, y, yaw, extension in gates:
            spawn_model(
                name,
                scaled_file,
                float(x) * args.scale,
                float(y) * args.scale,
                0.13,
                float(yaw),
            )
            created.append(name)

        start_gate_controller(gates, args.scale)

    except Exception:
        print(
            "Gate activation failed. "
            "Removing newly inserted gates."
        )

        for name in reversed(created):
            try:
                remove_model(name)
            except Exception as exc:
                print(f"Cleanup warning: {exc}")

        raise

    print("Gates inserted and controller started.")


def positive_float(value):
    number = float(value)

    if not (0.0 < number < float("inf")):
        raise argparse.ArgumentTypeError(
            "Expected a positive finite number"
        )

    return number


def main():
    parser = argparse.ArgumentParser(
        description="Control Gazebo maze objects at runtime"
    )

    parser.add_argument(
        "action",
        choices=["spawn", "remove"],
    )

    parser.add_argument(
        "object",
        choices=["box", "gates"],
    )

    parser.add_argument(
        "--scale",
        type=positive_float,
        default=1.0,
        help="XY scale of the running maze",
    )

    # Reference coordinates at scale 1.0
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=-0.2)
    parser.add_argument("--yaw", type=float, default=0.0)

    parser.add_argument(
        "--length",
        type=positive_float,
        default=0.2,
    )

    parser.add_argument(
        "--width",
        type=positive_float,
        default=0.03,
    )

    parser.add_argument(
        "--height",
        type=positive_float,
        default=0.25,
    )

    args = parser.parse_args()

    try:
        if args.action == "remove":
            if args.object == "box":
                remove_model("maze_obstacle")
            else:
                stop_gate_controller()

                sim, _ = load_simulation_module()

                for name, *_ in sim.GATE_DEFAULTS:
                    remove_model(name)

            return 0

        sim, share = load_simulation_module()

        if args.object == "box":
            spawn_box(args, sim, share)
        else:
            spawn_gates(args, sim, share)

        return 0

    except (
        RuntimeError,
        ValueError,
        OSError,
        subprocess.CalledProcessError,
    ) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
