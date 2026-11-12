#!/usr/bin/env python3
"""Pallet zones: blocks of marked floor cells - AprilTag in the centre, yellow tape square around each pallet place,
yellow-black hazard tape around the whole block (like the floor marking of a real warehouse).

  make_pallet_zones.py --config agv_fleet/config/pallet_zones.yaml --tag-map <tag map> --world <world.sdf> --textures <dir>
(The usual way: python3 src/agv_fleet/scripts/place_pallets.py, which runs this and then add_pallets.py.)

What it does, per zone of the config:
  * a tag at every cell centre and at every cell's approach point on the lane line in front of it; an existing tag
    closer than 0.3 m to such a point is moved there and reused (e.g. tag 7), otherwise a new id (from id_start)
  * removes the old tags inside the block (and lanes crossing it), the world objects listed in `clear`
  * lanes: cell <-> its approach tag only (cells are dead ends); the approach tags are put into their lane line
    (an old lane across them is split) and chained to each other
  * world: the new tag models, a yellow tape square per cell, a hazard tape border per block, removed tags/objects
    taken out, moved tags moved
Before applying, it undoes its previous run (everything it changed is recorded in the tag map under `zones_undo`), so it
can be run again after editing the config. At the end it checks that every tag can still be reached from every other.
"""
import argparse
import math
import os
import re
import sys
from collections import deque

import numpy as np
import yaml

BEGIN, END = '<!-- ===== pallet zones (make_pallet_zones.py) ===== -->', '<!-- ===== end pallet zones ===== -->'
REUSE = 0.35          # an existing tag this close to a zone point is moved there and reused
CLEAR = 1.01          # old tags closer than this to the block (pallet half 0.41 + 0.6) are removed
LINE_GAP = 0.9        # an old tag on an approach line closer than this to a new approach tag is removed
LANE_CELL = 0.45      # an old lane passing closer than this to a cell centre is removed
# The tape is the warehouse's own floor tape: Tape001_1K_Color.png of the model OpenRobotics/Warehouse (Gazebo Fuel, copied
# unchanged to my_bot_description/models/warehouse; licence CC BY-NC-ND 4.0, so the image itself is never edited). Like the
# warehouse's taped areas, every tape piece is a small mesh (agv_tags/meshes/tape_<length mm>x<width mm>.dae) whose texture
# coordinates repeat that image along the piece: one 128 x 1024 px tile = tape width x 8 widths, stripes keep their size.
STRIP = 0.135         # width of the tape around a block [m] (= the warehouse's taped areas)
TAPE = 0.12           # width of the tape around each pallet place [m]; inner edge 0.43 m from the centre of a 1.1 m place,
                      # outside the pallet stand (0.41). Narrower tape blurs to olive at a few metres (stripes too fine)
BORDER_GAP = 0.12     # block tape this far outside the outermost place tapes [m]
TAPE_IMAGE = '../../warehouse/meshes/Tape001_1K_Color.png'   # from agv_tags/meshes/
MESHES = set()        # (length mm, width mm) of every tape piece written
TAPE_Z = 0.012        # tape height: the warehouse floor surface is at z 0.010 (mesh 0.10, included at -0.09); the tape
                      # mesh is a flat sheet 2 mm above it (it was below the floor before and could not be seen)


def tag_model(i, x, y, z=0.011, yaw=0.0):
    """the floor tag model, the same as make_tag_ortho.py / add_dock_tags.py write"""
    return (f'    <model name="tag_{i}"><static>true</static><pose>{x:.3f} {y:.3f} {z} 0 0 {yaw:.5f}</pose><link name="link">'
            f'<visual name="v"><pose>0 0 0.0015 0 0 3.14159265</pose><cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal><size>0.25 0.25</size></plane></geometry>'
            f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal>'
            f'<albedo_map>model://agv_tags/materials/textures/tag36_11_{i:05d}.png</albedo_map><roughness>1.0</roughness><metalness>0.0</metalness></metal></pbr></material></visual></link></model>\n')


def _strip(k, dx, dy, yaw, length, width):
    """one tape piece along x (rotated by yaw): a textured sheet mesh, no collision - robots drive over it like over tape"""
    key = (round(length * 1000), round(width * 1000))
    MESHES.add(key)
    return (f'<visual name="s{k}"><pose>{dx:.4f} {dy:.4f} 0 0 0 {yaw:.5f}</pose><cast_shadows>false</cast_shadows>'
            f'<geometry><mesh><uri>model://agv_tags/meshes/tape_{key[0]}x{key[1]}.dae</uri></mesh></geometry></visual>')


def tape_square(name, x, y, side):
    """a pallet place: a square of yellow-black floor tape around the cell (TAPE wide); the two sides along x cover the
    corners, the two along y fit between them (no overlap: overlapping tape flickers)"""
    h = side / 2 - TAPE / 2
    vis = ''.join(_strip(k, dx, dy, yaw, ln, TAPE)
                  for k, (dx, dy, yaw, ln) in enumerate([(0, h, 0, side), (0, -h, 0, side),
                                                         (h, 0, math.pi / 2, side - 2 * TAPE), (-h, 0, math.pi / 2, side - 2 * TAPE)]))
    return f'    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {TAPE_Z} 0 0 0</pose><link name="link">{vis}</link></model>\n'


def hazard_border(name, x0, x1, y0, y1):
    """yellow-black tape around a whole block; sides are cut into pieces of about one texture tile (8 tape widths) so the
    stripes keep their size; the sides along x cover the corners, the sides along y fit between them"""
    vis, k = '', 0
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    for (ax, ay), (bx, by) in [((x0, y1), (x1, y1)), ((x0, y0), (x1, y0)), ((x0, y0), (x0, y1)), ((x1, y0), (x1, y1))]:
        horiz = abs(by - ay) < 1e-9
        if not horiz:                                    # between the corner pieces
            ay, by = ay + STRIP / 2, by - STRIP / 2
        n = max(1, round(math.hypot(bx - ax, by - ay) / (8 * STRIP)))
        for i in range(n):
            mx = ax + (bx - ax) * (i + 0.5) / n
            my = ay + (by - ay) * (i + 0.5) / n
            length = math.hypot(bx - ax, by - ay) / n + (STRIP if horiz else 0)    # the horizontal pieces cover the corners
            vis += _strip(k, mx - cx, my - cy, 0 if horiz else math.pi / 2, length, STRIP)
            k += 1
    return f'    <model name="{name}"><static>true</static><pose>{cx:.3f} {cy:.3f} {TAPE_Z} 0 0 0</pose><link name="link">{vis}</link></model>\n'


TAPE_DAE = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_images><image id="tape_png"><init_from>{image}</init_from></image></library_images>
  <library_effects><effect id="tape_fx"><profile_COMMON>
    <newparam sid="tape_surface"><surface type="2D"><init_from>tape_png</init_from></surface></newparam>
    <newparam sid="tape_sampler"><sampler2D><source>tape_surface</source></sampler2D></newparam>
    <technique sid="common"><lambert><diffuse><texture texture="tape_sampler" texcoord="UVMap"/></diffuse></lambert></technique>
  </profile_COMMON></effect></library_effects>
  <library_materials><material id="tape_mat"><instance_effect url="#tape_fx"/></material></library_materials>
  <library_geometries><geometry id="tape_mesh"><mesh>
    <source id="pos"><float_array id="pos_a" count="12">{pos}</float_array>
      <technique_common><accessor source="#pos_a" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="nrm"><float_array id="nrm_a" count="3">0 0 1</float_array>
      <technique_common><accessor source="#nrm_a" count="1" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="uv"><float_array id="uv_a" count="8">{uv}</float_array>
      <technique_common><accessor source="#uv_a" count="4" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
    <vertices id="vtx"><input semantic="POSITION" source="#pos"/></vertices>
    <triangles material="tape_mat" count="2">
      <input semantic="VERTEX" source="#vtx" offset="0"/><input semantic="NORMAL" source="#nrm" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>
      <p>0 0 0 1 0 1 2 0 2 0 0 0 2 0 2 3 0 3</p>
    </triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="scene"><node id="tape" name="tape">
    <instance_geometry url="#tape_mesh"><bind_material><technique_common>
      <instance_material symbol="tape_mat" target="#tape_mat"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material>
    </technique_common></bind_material></instance_geometry>
  </node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""


def write_tape_meshes(folder):
    """one sheet mesh per tape piece size (length along x, width along y, centred); the warehouse's tape image runs along
    the piece: u across the tape (0..1 = the image width), v along it (one image height = 8 tape widths). Meshes of earlier
    runs that are no longer used are deleted"""
    import glob
    os.makedirs(folder, exist_ok=True)
    names = {f'tape_{l}x{w}.dae' for l, w in MESHES}
    for f in glob.glob(os.path.join(folder, 'tape_*x*.dae')):
        if os.path.basename(f) not in names:
            os.remove(f)
    for l, w in MESHES:
        L, W = l / 1000, w / 1000
        v = L / (8 * W)
        pos = f'{-L / 2} {-W / 2} 0 {L / 2} {-W / 2} 0 {L / 2} {W / 2} 0 {-L / 2} {W / 2} 0'
        uv = f'0 0 0 {v:.5f} 1 {v:.5f} 1 0'
        with open(os.path.join(folder, f'tape_{l}x{w}.dae'), 'w') as f:
            f.write(TAPE_DAE.format(image=TAPE_IMAGE, pos=pos, uv=uv))


def edge_key(a, b):
    return (min(a, b), max(a, b))


def seg_point_dist(p, a, b):
    p, a, b = np.array(p), np.array(a), np.array(b)
    t = np.clip(np.dot(p - a, b - a) / max(np.dot(b - a, b - a), 1e-9), 0, 1)
    return float(np.linalg.norm(p - (a + t * (b - a))))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    ap.add_argument('--tag-map', required=True)
    ap.add_argument('--world', required=True)
    ap.add_argument('--textures', required=True)
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    with open(a.tag_map) as f:
        head = ''.join(l for l in f if l.startswith('#'))
    m = yaml.safe_load(open(a.tag_map))
    world = open(a.world).read()
    nodes = {int(k): dict(v) for k, v in m['nodes'].items()}
    edges = {edge_key(int(e['from']), int(e['to'])) for e in m['edges']}

    # ---------------------------------------------------------------- undo the previous run
    undo = m.pop('zones_undo', None)
    m.pop('zones', None)
    m.pop('tag_columns', None)
    world = re.sub(r'\n?\s*' + re.escape(BEGIN) + r'.*?' + re.escape(END), '', world, flags=re.S)
    if undo:
        added = set(undo['added_nodes'])
        edges = {e for e in edges if e[0] not in added and e[1] not in added}
        edges -= {edge_key(*e) for e in undo['added_edges']}
        for i in added:
            nodes.pop(i, None)
        for i, v in undo['removed_nodes'].items():
            nodes[int(i)] = v
            world = world.replace('  </world>', tag_model(int(i), v['x'], v['y']) + '  </world>', 1)
        edges |= {edge_key(*e) for e in undo['removed_edges']}
        for i, (x, y) in undo['moved_nodes'].items():
            nodes[int(i)]['x'], nodes[int(i)]['y'] = x, y
            world = re.sub(rf'(<model name="tag_{int(i)}"><static>true</static><pose>)[-\d.]+ [-\d.]+', rf'\g<1>{x:.3f} {y:.3f}', world)
        for xml in undo['removed_includes']:
            world = world.replace('  </world>', '    ' + xml + '\n  </world>', 1)
        print(f'undid the previous zones: {len(added)} tags removed again, {len(undo["removed_nodes"])} restored')

    rec = {'added_nodes': [], 'added_edges': [], 'removed_nodes': {}, 'removed_edges': [], 'moved_nodes': {}, 'removed_includes': []}
    next_id = int(cfg.get('id_start', 501))
    while next_id in nodes:
        next_id += 1

    def move(i, x, y):
        if (nodes[i]['x'], nodes[i]['y']) != (x, y):
            rec['moved_nodes'].setdefault(i, (nodes[i]['x'], nodes[i]['y']))
            nodes[i]['x'], nodes[i]['y'] = round(x, 4), round(y, 4)

    def remove_node(i):
        if i in nodes:
            rec['removed_nodes'][i] = nodes.pop(i)
            for e in [e for e in edges if i in e]:
                remove_edge(e)

    def remove_edge(e):
        if e in edges:
            edges.discard(e)
            if e in {edge_key(*x) for x in rec['added_edges']}:
                rec['added_edges'] = [x for x in rec['added_edges'] if edge_key(*x) != e]
            else:
                rec['removed_edges'].append(list(e))

    def add_edge(p, q):
        e = edge_key(p, q)
        if e not in edges:
            edges.add(e)
            rec['added_edges'].append(list(e))

    # ---------------------------------------------------------------- moved lane lines
    for ml in cfg.get('move_lines', []):
        for i, v in nodes.items():
            if abs(v['y'] - ml['y']) < 0.01:
                move(i, v['x'], ml['to'])

    used = set()

    def point(x, y):
        """the tag at (x, y): an existing one within REUSE (moved there) or a new one"""
        nonlocal next_id
        best = min(((math.hypot(v['x'] - x, v['y'] - y), i) for i, v in nodes.items() if i not in used), default=(9, None))
        if best[0] < REUSE:
            i = best[1]
            move(i, x, y)
        else:
            while next_id in nodes or next_id in m.get('docks', {}).get('added_ids', []):
                next_id += 1
            i = next_id
            nodes[i] = {'x': round(x, 4), 'y': round(y, 4), 'yaw': 0.0}
            rec['added_nodes'].append(i)
        used.add(i)
        return i

    zones_out = {}
    for z in cfg['zones']:
        if 'id_start' in z:                              # a zone can have its own id range (ids stay put when zones are added)
            next_id = int(z['id_start'])
        for i in z.get('remove', []):                    # old tags the zone makes useless (e.g. a stub on a cell's entry lane)
            remove_node(int(i))
        cols = [float(c) for c in z['columns']]
        cells, approach = [], []
        for row in z['rows']:
            row_cells = [point(x, float(row['y'])) for x in cols]
            row_app = [point(x, float(row['approach_y'])) for x in cols]
            cells += row_cells
            approach.append((float(row['approach_y']), row_app))
        zone_nodes = set(cells) | {i for _, ids in approach for i in ids}
        # old tags inside the block, and too close to the new approach tags on their line
        ys = [float(r['y']) for r in z['rows']]
        x0, x1, y0, y1 = min(cols) - CLEAR, max(cols) + CLEAR, min(ys) - CLEAR, max(ys) + CLEAR
        for i in [i for i, v in nodes.items() if i not in zone_nodes and x0 < v['x'] < x1 and y0 < v['y'] < y1]:
            remove_node(i)
        for ay, ids in approach:
            for i in [i for i, v in nodes.items() if i not in zone_nodes and abs(v['y'] - ay) < 0.01
                      and any(abs(v['x'] - nodes[j]['x']) < LINE_GAP for j in ids)]:
                # keep the lane line whole: its neighbours left and right of i are joined
                on_line = [j for e in edges if i in e for j in e if j != i and abs(nodes[j]['y'] - ay) < 0.01]
                left = [j for j in on_line if nodes[j]['x'] < nodes[i]['x']]
                right = [j for j in on_line if nodes[j]['x'] > nodes[i]['x']]
                remove_node(i)
                if left and right:
                    add_edge(left[0], right[0])
        # cells are dead ends: no old lane at a (reused) cell tag, no old lane passing a cell
        for c in cells:
            for e in [e for e in edges if c in e]:
                remove_edge(e)
        for e in list(edges):
            pa, pb = (nodes[e[0]]['x'], nodes[e[0]]['y']), (nodes[e[1]]['x'], nodes[e[1]]['y'])
            if any(seg_point_dist((nodes[c]['x'], nodes[c]['y']), pa, pb) < LANE_CELL for c in cells if c not in e):
                remove_edge(e)
        # approach tags into their lane line: split an old lane that spans one, then chain them
        for ay, ids in approach:
            for p in sorted(ids, key=lambda i: nodes[i]['x']):
                xp = nodes[p]['x']
                for e in list(edges):
                    if p in e:
                        continue
                    va, vb = nodes[e[0]], nodes[e[1]]
                    if abs(va['y'] - ay) < 0.01 and abs(vb['y'] - ay) < 0.01 and min(va['x'], vb['x']) < xp < max(va['x'], vb['x']):
                        remove_edge(e)
                        add_edge(e[0], p)
                        add_edge(p, e[1])
                        break
            s = sorted(ids, key=lambda i: nodes[i]['x'])
            for p, q in zip(s, s[1:]):
                add_edge(p, q)
        for row_i, (ay, ids) in enumerate(approach):
            for k, c in enumerate(cells[row_i * len(cols):(row_i + 1) * len(cols)]):
                add_edge(c, ids[k])
        zones_out[z['name']] = {'cells': cells, 'approach': [i for _, ids in approach for i in ids], 'square': float(z['square'])}
        if z.get('border_rect'):                         # the floor already has a taped border here: no extra one
            zones_out[z['name']]['border_rect'] = [float(v) for v in z['border_rect']]
        # world objects to clear
        for name in z.get('clear', []):
            mt = re.search(r'\n(\s*)(<include>\s*<uri>[^<]*</uri>\s*<name>' + re.escape(name) + r'</name>.*?</include>)', world, flags=re.S)
            if mt:
                rec['removed_includes'].append(mt.group(2))
                world = world.replace(mt.group(0), '', 1)
                print(f'{z["name"]}: removed world object {name}')
            else:
                print(f'{z["name"]}: world object {name} not found (already removed?)')

    # extra tag columns (config `tag_columns`): a straight north-south line of tags at x, from y_from to y_to, with a tag
    # wherever an existing east-west lane line crosses it (that lane is split there) and at every y where a neighbouring
    # column (within 1.3 m) has a tag (joined to it by a short lane) - the grid stays aligned with the rows around it
    columns_out = {}
    for col in cfg.get('tag_columns', []):
        X, y0, y1 = float(col['x']), float(col['y_from']), float(col['y_to'])
        next_id = int(col.get('id_start', next_id))
        ys = set()
        for e in edges:
            va, vb = nodes[e[0]], nodes[e[1]]
            if abs(va['y'] - vb['y']) < 0.01 and min(va['x'], vb['x']) < X < max(va['x'], vb['x']) and y0 - 0.01 <= va['y'] <= y1 + 0.01:
                ys.add(round(va['y'], 3))
        for i, v in nodes.items():
            if 0.05 < abs(v['x'] - X) < 1.3 and y0 - 0.01 <= v['y'] <= y1 + 0.01:
                ys.add(round(v['y'], 3))
        chain = []
        for y in sorted(ys):
            here = [i for i, v in nodes.items() if abs(v['x'] - X) < 0.05 and abs(v['y'] - y) < 0.05]
            if here:
                t = here[0]
            else:
                while next_id in nodes:
                    next_id += 1
                t = next_id
                nodes[t] = {'x': round(X, 4), 'y': round(y, 4), 'yaw': 0.0}
                rec['added_nodes'].append(t)
                split = [e for e in edges if abs(nodes[e[0]]['y'] - y) < 0.01 and abs(nodes[e[1]]['y'] - y) < 0.01
                         and min(nodes[e[0]]['x'], nodes[e[1]]['x']) < X < max(nodes[e[0]]['x'], nodes[e[1]]['x'])]
                for e in split:
                    remove_edge(e)
                    add_edge(e[0], t)
                    add_edge(t, e[1])
                if not split:                            # no lane line here: join the nearest neighbour(s) at this height
                    for side in (-1, 1):
                        nb = [(abs(v['x'] - X), i) for i, v in nodes.items() if i != t and abs(v['y'] - y) < 0.01
                              and 0.05 < (v['x'] - X) * side < 1.3]
                        if nb:
                            add_edge(t, min(nb)[1])
            chain.append(t)
        for p_, q_ in zip(chain, chain[1:]):
            add_edge(p_, q_)
        columns_out[f'x {X}'] = chain
        print(f'tag column x {X}: tags {chain}')

    # extra lanes a zone asks for (to reconnect tags whose way went through the block); split where they cross a tag
    for z in cfg['zones']:
        for p, q in z.get('add_lanes', []):
            if int(p) in nodes and int(q) in nodes:
                add_edge(int(p), int(q))

    # a lane that runs over another tag (e.g. two approach tags chained across an old tag on their line) is split there
    for e in list(edges):
        pa, pb = (nodes[e[0]]['x'], nodes[e[0]]['y']), (nodes[e[1]]['x'], nodes[e[1]]['y'])
        on = [i for i, v in nodes.items() if i not in e and seg_point_dist((v['x'], v['y']), pa, pb) < 0.05]
        if on:
            chain = [e[0]] + sorted(on, key=lambda i: math.hypot(nodes[i]['x'] - pa[0], nodes[i]['y'] - pa[1])) + [e[1]]
            remove_edge(e)
            for p, q in zip(chain, chain[1:]):
                add_edge(p, q)

    # tags left without any lane
    linked = {i for e in edges for i in e}
    for i in [i for i in nodes if i not in linked]:
        remove_node(i)
        print(f'tag {i} has no lane left: removed')

    # every tag reachable?
    adj = {i: [] for i in nodes}
    for p, q in edges:
        adj[p].append(q)
        adj[q].append(p)
    start = 1 if 1 in nodes else next(iter(nodes))
    seen, dq = {start}, deque([start])
    while dq:
        for v in adj[dq.popleft()]:
            if v not in seen:
                seen.add(v)
                dq.append(v)
    if len(seen) != len(nodes):
        sys.exit(f'not all tags connected: {sorted(set(nodes) - seen)} unreachable - nothing written')
    for p, q in edges:                                   # lanes stay axis-parallel
        if abs(nodes[p]['x'] - nodes[q]['x']) > 0.01 and abs(nodes[p]['y'] - nodes[q]['y']) > 0.01:
            sys.exit(f'lane {p}-{q} would be diagonal - nothing written')

    # ---------------------------------------------------------------- write the world
    for i in rec['removed_nodes']:
        world = re.sub(rf'\n[ \t]*<model name="tag_{i}">.*?</model>', '', world, count=1)
    for i in rec['moved_nodes']:
        v = nodes.get(i)
        if v:
            world = re.sub(rf'(<model name="tag_{i}"><static>true</static><pose>)[-\d.]+ [-\d.]+', rf'\g<1>{v["x"]:.3f} {v["y"]:.3f}', world)
    block = f'\n    {BEGIN}\n'
    for i in rec['added_nodes']:
        block += tag_model(i, nodes[i]['x'], nodes[i]['y'])
    for zn, z in zones_out.items():
        for k, c in enumerate(z['cells']):
            block += tape_square(f'zone_{zn}_{k}', nodes[c]['x'], nodes[c]['y'], z['square'])
        xs, ys = [nodes[c]['x'] for c in z['cells']], [nodes[c]['y'] for c in z['cells']]
        if 'border_rect' in z:
            continue
        g = z['square'] / 2 + BORDER_GAP + STRIP / 2
        block += hazard_border(f'zone_{zn}_border', min(xs) - g, max(xs) + g, min(ys) - g, max(ys) + g)
    world = world.replace('  </world>', block + f'    {END}\n  </world>', 1)
    open(a.world, 'w').write(world)

    # ---------------------------------------------------------------- write the tag map
    from add_pallets import write_textures
    write_textures(a.textures, rec['added_nodes'])
    write_tape_meshes(os.path.join(os.path.dirname(os.path.normpath(a.textures.rstrip('/'))), '..', 'meshes'))
    for f in __import__('glob').glob(os.path.join(a.textures, 'tape_*x*.png')):     # textures of the old tape: gone
        os.remove(f)
    m['nodes'] = {i: nodes[i] for i in sorted(nodes)}
    m['edges'] = [{'from': p, 'to': q, 'is_bidirectional': True} for p, q in sorted(edges)]
    m['zones'] = zones_out
    m['tag_columns'] = columns_out
    rec['moved_nodes'] = {i: list(v) for i, v in rec['moved_nodes'].items()}
    m['zones_undo'] = rec
    with open(a.tag_map, 'w') as f:
        f.write(head)
        yaml.safe_dump(m, f, sort_keys=False, default_flow_style=None)
    for zn, z in zones_out.items():
        print(f'{zn}: cells {z["cells"]}  approach {z["approach"]}')
    print(f'tags: {len(nodes)} ({len(rec["added_nodes"])} new, {len(rec["removed_nodes"])} removed, {len(rec["moved_nodes"])} moved), '
          f'lanes: {len(edges)}, all connected')


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    main()
