#!/usr/bin/env python3
"""Put the pallets of config/pallets.yaml into the warehouse world and the tag map (replaces the pallets placed before).

  python3 src/agv_fleet/scripts/place_pallets.py          (then: colcon build --symlink-install)
Uses the world and tag map named in config/fleet.yaml. The pallet design and the checks are in
agv_tag_nav/scripts/add_pallets.py (legs clear of passing lanes, leg tag ids not used by floor tags)."""
import os
import subprocess
import sys
import yaml

here = os.path.dirname(os.path.abspath(__file__))
src = os.path.normpath(os.path.join(here, '..', '..'))                     # ~/ros2_agv/src
fleet = yaml.safe_load(open(os.path.join(here, '..', 'config', 'fleet.yaml')))
cmd = [sys.executable, os.path.join(src, 'agv_tag_nav', 'scripts', 'add_pallets.py'),
       '--config', os.path.join(here, '..', 'config', 'pallets.yaml'),
       '--tag-map', os.path.join(src, 'agv_tag_nav', 'config', fleet['tag_map']),
       '--world', os.path.join(src, 'my_bot_description', 'worlds', fleet['world']),
       '--textures', os.path.join(src, 'my_bot_description', 'models', 'agv_tags', 'materials', 'textures')]
sys.exit(subprocess.call(cmd))
