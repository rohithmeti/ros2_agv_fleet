#!/usr/bin/env python3
"""Put the pallet zones (config/pallet_zones.yaml: marked cells with AprilTags) and the pallets (config/pallets.yaml)
into the warehouse world and the tag map. Both steps replace what they put there before.

  python3 src/agv_fleet/scripts/place_pallets.py          (then: colcon build --symlink-install)
Uses the world and tag map named in config/fleet.yaml. The zone builder is agv_tag_nav/scripts/make_pallet_zones.py,
the pallet design and its checks are in agv_tag_nav/scripts/add_pallets.py. After the zones are made, every zone tag and
lane is checked against the world's collision geometry (agv_tag_nav/scripts/check_clearance.py), and the whole tag graph
and every pallet place against each other (check_graph.py); any problem -> stop."""
import os
import subprocess
import sys
import yaml

here = os.path.dirname(os.path.abspath(__file__))
src = os.path.normpath(os.path.join(here, '..', '..'))                     # ~/ros2_agv/src
fleet = yaml.safe_load(open(os.path.join(here, '..', 'config', 'fleet.yaml')))
scripts = os.path.join(src, 'agv_tag_nav', 'scripts')
common = ['--tag-map', os.path.join(src, 'agv_tag_nav', 'config', fleet['tag_map']),
          '--textures', os.path.join(src, 'my_bot_description', 'models', 'agv_tags', 'materials', 'textures')]
world = os.path.join(src, 'my_bot_description', 'worlds', fleet['world'])
zones = [sys.executable, os.path.join(scripts, 'make_pallet_zones.py'),
         '--config', os.path.join(here, '..', 'config', 'pallet_zones.yaml'), '--world', world] + common
pallets = [sys.executable, os.path.join(scripts, 'add_pallets.py'),
           '--config', os.path.join(here, '..', 'config', 'pallets.yaml'), '--world', world] + common
tag_map = common[1]
print('--- zones'); r = subprocess.call(zones)
if r == 0:
    tm = yaml.safe_load(open(tag_map))
    zone_ids = sorted({i for z in (tm.get('zones') or {}).values() for i in z['cells'] + z['approach']} |
                      {i for c in (tm.get('tag_columns') or {}).values() for i in c})
    print('--- clearance of the zones')
    r = subprocess.call([sys.executable, os.path.join(scripts, 'check_clearance.py'), '--world', world, '--tag-map', tag_map,
                         '--strict-ids', ','.join(map(str, zone_ids))])
    if r:
        print('a zone is too close to an obstacle: change config/pallet_zones.yaml (the zones are written, the pallets not)')
    if r == 0:
        print('--- tag graph and pallet places')
        r = subprocess.call([sys.executable, os.path.join(scripts, 'check_graph.py'), '--tag-map', tag_map])
        if r:
            print('the tag graph or a pallet place has a problem (see ERROR lines): change config/pallet_zones.yaml')
if r == 0:
    print('--- pallets'); r = subprocess.call(pallets)
if r == 0 and fleet.get('sim_world'):                  # the world Gazebo loads: the same with merged meshes (render speed)
    print('--- render-optimised world')
    r = subprocess.call([sys.executable, os.path.join(scripts, 'optimize_world.py'), '--world', world,
                         '--out', os.path.join(src, 'my_bot_description', 'worlds', fleet['sim_world']),
                         '--models', os.path.join(src, 'my_bot_description', 'models')])
sys.exit(r)
