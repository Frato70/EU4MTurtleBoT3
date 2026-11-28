#!/usr/bin/env python3
"""Rewrite absolute BT XML & map YAML paths in competition configs to this local clone."""
from pathlib import Path
import sys
import yaml

ROVER = Path(__file__).resolve().parents[2]
COMP = ROVER / "ros2_ws" / "config" / "competition"
MAPS = ROVER / "ros2_ws" / "maps"

bt_xml = str((COMP / "competition_smart_nav_bt.xml").resolve())
default_real_map = str((MAPS / "real" / "maze_map_final2.yaml").resolve())
map_override = str(Path(sys.argv[1]).resolve()) if len(sys.argv) > 1 else default_real_map

for name, map_path in [
    ("nav2_competition.yaml", map_override),
    ("nav2_phase_a_slow.yaml", map_override),
    ("nav2_competition_sim.yaml", str((MAPS / "sim" / "maze_45cm_clean.yaml").resolve())),
]:
    cfg_path = COMP / name
    if not cfg_path.exists():
        continue
    data = yaml.safe_load(cfg_path.read_text())
    data["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = bt_xml
    if "map_server" in data and "ros__parameters" in data["map_server"]:
        data["map_server"]["ros__parameters"]["yaml_filename"] = map_path
    cfg_path.write_text(yaml.dump(data, sort_keys=False, width=1000))
    print(f"Bound {name}: BT -> {bt_xml} | map -> {map_path}")
