#!/usr/bin/env python3

import subprocess
import sys


def main():
    print("TurtleBot3 - Remote Shutdown")

    confirmation = input("Is the robot stopped? Power off? [y/N]: ")

    if confirmation.strip().lower() != "y":
        print("Shutdown cancelled.")
        return 0

    return subprocess.call([
        "ssh",
        "-t",
        "ubuntu@turtlebot3.local",
        "sudo shutdown -h now"
    ])


if __name__ == "__main__":
    sys.exit(main())