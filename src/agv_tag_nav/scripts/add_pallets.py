#!/usr/bin/env python3
"""Pallets for the jacking AGVs: an EPAL 6 half pallet on a steel carrier with four legs, standing over a floor tag.

  add_pallets.py --tag-map config/tag_map_warehouse_ortho.yaml --world ../my_bot_description/worlds/warehouse_ortho.sdf
                 --textures ../my_bot_description/models/agv_tags/materials/textures
                 --model ../my_bot_description/models/agv_pallet   --at 119 125 15

--config  a pallets.yaml (agv_fleet/config/pallets.yaml): list of {name, tag, approach_yaw (optional), drop (optional)};
          used instead of --at. The usual way: python3 src/agv_fleet/scripts/place_pallets.py (reads that file).
--at    floor tags the pallets stand over (centred on the tag). A dead-end tag needs nothing more: the pallet faces its
        only lane. Otherwise give the driving direction of the approaching robot: TAG:YAW_DEG (0 = robot drives +x).
--model also writes the pallet as a model of its own (model://agv_pallet, leg tags 401 + 402) for tests.

The pallet (all in metres, model frame: origin on the floor under the centre, +x = driving direction of the approaching robot):
  pallet   EPAL 6 half pallet 0.800 x 0.600 x 0.144, 9.5 kg: 7 deck boards, 3 stringer boards, 9 blocks, 3 bottom boards
           (the standard gives the outer size, the 13 boards / 9 blocks and the board thicknesses; board widths are ours)
  carrier  0.82 x 0.82 steel frame on four 40 mm legs. Free width between the legs 0.74 m in BOTH directions, so the AGV
           (0.515 m wide, safety corridor 0.615 m) can enter from any side and turn on the spot underneath.
           Lift pad (where the jack pushes) 0.290 above the floor: 25 mm above the lowered jack plate (0.265), and the
           raised plate (0.325) lifts the legs 35 mm off the floor.
  leg tags two AprilTags 36h11 (black square 0.10 m) on the two legs the robot drives towards, centre 0.095 above the
           floor = below the lidar plane (0.21), so the plates never count as an obstacle. Ids from 401, two per pallet:
           the first on the leg to the robot's left.
Each pallet is written into the world between two marker comments and recorded under 'pallets' in the tag map, so running
the script again replaces what it added before. Checks: legs clear of every lane that does not end under the pallet.
"""
import argparse, math, os, re, sys
import numpy as np, yaml

BEGIN, END = '<!-- ===== pallets (add_pallets.py) ===== -->', '<!-- ===== end pallets ===== -->'
# ---- the design ----
PAD_Z = 0.290                       # underside of the lift pad
TUBE = 0.040                        # square steel tube of legs and frame
HALF = 0.410                        # carrier: half outer size (0.82 x 0.82)
LEG = HALF - TUBE / 2               # leg centre (x and y)
FRAME_Z = PAD_Z + 0.002             # underside of the frame = top of the pad plate (2 mm sheet)
DECK_Z = FRAME_Z + TUBE             # the pallet stands on this
TAG_SIZE, TAG_Z = 0.10, 0.095       # leg tag: black square, centre height
FIRST_TAG_ID = 401
LAST_TAG_ID = 499      # tag_detector sizes ids 401-499 as leg tags (0.10 m); the pallet zones' floor tags start at 501
LANE_CLEAR = 0.45                   # a leg must be this far from the centre-line of any lane that passes by [m]
COL = {'wood': (0.78, 0.62, 0.40), 'block': (0.66, 0.52, 0.33), 'frame': (0.06, 0.25, 0.58), 'steel': (0.56, 0.58, 0.61),
       'foot': (0.05, 0.05, 0.055), 'guide': (0.95, 0.72, 0.05), 'white': (0.93, 0.93, 0.93)}
DENSITY = {'wood': None, 'block': None, 'frame': 1150.0, 'steel': 7850.0, 'foot': 1200.0, 'guide': 7850.0, 'white': 2700.0}   # kg/m3 (frame: 40 x 40 x 1.5 tube as a solid box)
PALLET_MASS = 9.5


def parts():
    """-> list of boxes (colour, sx, sy, sz, x, y, z centre)"""
    b = []
    # carrier: legs, feet, frame, two bearers under the pallet's block rows, lift pad, pallet guides
    for sx in (-1, 1):
        for sy in (-1, 1):
            b.append(('frame', TUBE, TUBE, DECK_Z - 0.012, sx * LEG, sy * LEG, (DECK_Z + 0.012) / 2))
            b.append(('foot', 0.056, 0.056, 0.012, sx * LEG, sy * LEG, 0.006))
            b.append(('guide', 0.006, 0.10, 0.07, sx * 0.403, sy * 0.22, DECK_Z + 0.035))       # end stops
            b.append(('guide', TUBE, 0.006, 0.07, sx * LEG, sy * 0.303, DECK_Z + 0.035))        # side guides
    span = 2 * (LEG - TUBE / 2)
    for s in (-1, 1):
        b.append(('frame', span, TUBE, TUBE, 0, s * LEG, FRAME_Z + TUBE / 2))                   # side rails
        b.append(('frame', TUBE, span, TUBE, s * LEG, 0, FRAME_Z + TUBE / 2))                   # front / rear beam
        b.append(('frame', span, TUBE, TUBE, 0, s * 0.25, FRAME_Z + TUBE / 2))                  # bearers
    b.append(('steel', 0.52, 0.54, 0.002, 0, 0, PAD_Z + 0.001))                                 # lift pad
    # EPAL 6 half pallet, length (0.8) along x: bottom boards 22, blocks 78, stringer boards 22, deck boards 22 = 144
    z = DECK_Z
    for x in (-0.35, 0, 0.35):
        b.append(('wood', 0.100, 0.600, 0.022, x, 0, z + 0.011))                                # bottom boards
        for y in (-0.25, 0, 0.25): b.append(('block', 0.100, 0.100, 0.078, x, y, z + 0.061))
    for y in (-0.25, 0, 0.25): b.append(('wood', 0.800, 0.100, 0.022, 0, y, z + 0.111))         # stringer boards
    for k in range(7): b.append(('wood', 0.100, 0.600, 0.022, -0.35 + k * 0.70 / 6, 0, z + 0.133))   # deck boards
    return b


def tag_material(i):
    """the tag picture, also as its own light (emissive): a vertical tag gets little of the warehouse's top light"""
    png = f'model://agv_tags/materials/textures/tag36_11_{i:05d}.png'
    return ('<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><emissive>0.5 0.5 0.5 1</emissive><pbr><metal>'
            f'<albedo_map>{png}</albedo_map><emissive_map>{png}</emissive_map><roughness>1.0</roughness><metalness>0.0</metalness></metal></pbr></material>')


def pallet_model(name, tag_left, tag_right, pose='0 0 0 0 0 0', ind='    '):
    B = parts()
    wood_vol = sum(sx * sy * sz for c, sx, sy, sz, *_ in B if c in ('wood', 'block'))
    m_tot, com, I = 0.0, np.zeros(3), np.zeros((3, 3))
    boxes = []
    for c, sx, sy, sz, x, y, z in B:
        m = sx * sy * sz * (DENSITY[c] or PALLET_MASS / wood_vol)
        boxes.append((m, np.array([x, y, z]), (sx, sy, sz))); m_tot += m; com += m * np.array([x, y, z])
    com /= m_tot
    for m, p, (sx, sy, sz) in boxes:                                   # box inertia + parallel axis, about the centre of mass
        d = p - com
        I += np.diag([m * (sy * sy + sz * sz) / 12, m * (sx * sx + sz * sz) / 12, m * (sx * sx + sy * sy) / 12]) + m * (d @ d * np.eye(3) - np.outer(d, d))
    rng = np.random.default_rng(6)                                     # the same slightly different wood tone per board, every run
    vis = ''
    for k, (c, sx, sy, sz, x, y, z) in enumerate(B):
        r, g, b = np.array(COL[c]) * (rng.uniform(0.88, 1.06) if c in ('wood', 'block') else 1.0)
        spec = '0.25 0.25 0.25 1' if c in ('frame', 'steel', 'guide') else '0.02 0.02 0.02 1'
        vis += (f'{ind}    <visual name="v{k}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
                f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse><specular>{spec}</specular></material></visual>\n')
    plate = TAG_SIZE * 1.25                                            # tag + white border, like the floor tags (0.25 for 0.20)
    for k, (tid, y) in enumerate(((tag_left, LEG), (tag_right, -LEG))):
        x = -HALF
        vis += (f'{ind}    <visual name="tagplate{k}"><pose>{x - 0.0015:.4f} {y:.4f} {TAG_Z} 0 0 0</pose><geometry><box><size>0.003 {plate + 0.012:.3f} {plate + 0.012:.3f}</size></box></geometry>'
                f'<material><ambient>0.93 0.93 0.93 1</ambient><diffuse>0.93 0.93 0.93 1</diffuse><specular>0 0 0 1</specular></material></visual>\n'
                f'{ind}    <visual name="tag_{tid}"><pose>{x - 0.0035:.4f} {y:.4f} {TAG_Z} {-math.pi / 2:.6f} 0 {math.pi / 2:.6f}</pose><cast_shadows>false</cast_shadows>'
                f'<geometry><plane><normal>0 0 1</normal><size>{plate} {plate}</size></plane></geometry>{tag_material(tid)}</visual>\n')
    surf = '<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>'
    col = ''
    for k, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):   # feet = one contact point each: the pallet stands without rocking
        col += (f'{ind}    <collision name="foot{k}"><pose>{sx * LEG} {sy * LEG} 0.02 0 0 0</pose><geometry><sphere><radius>0.02</radius></sphere></geometry>{surf}</collision>\n'
                f'{ind}    <collision name="leg{k}"><pose>{sx * LEG} {sy * LEG} {(DECK_Z + 0.02) / 2:.4f} 0 0 0</pose><geometry><box><size>{TUBE} {TUBE} {DECK_Z - 0.02:.4f}</size></box></geometry></collision>\n')
    col += (f'{ind}    <collision name="lift_pad"><pose>0 0 {PAD_Z + TUBE / 2 + 0.001:.4f} 0 0 0</pose><geometry><box><size>0.52 0.54 {TUBE + 0.002:.3f}</size></box></geometry>{surf}</collision>\n'
            f'{ind}    <collision name="frame"><pose>0 0 {FRAME_Z + TUBE / 2:.4f} 0 0 0</pose><geometry><box><size>{2 * HALF} {2 * HALF} {TUBE}</size></box></geometry></collision>\n'
            f'{ind}    <collision name="pallet"><pose>0 0 {DECK_Z + 0.072:.4f} 0 0 0</pose><geometry><box><size>0.8 0.6 0.144</size></box></geometry></collision>\n')
    return (f'{ind}<model name="{name}">\n{ind}  <pose>{pose}</pose>\n{ind}  <link name="link">\n'
            f'{ind}    <inertial><pose>{com[0]:.4f} {com[1]:.4f} {com[2]:.4f} 0 0 0</pose><mass>{m_tot:.3f}</mass>'
            f'<inertia><ixx>{I[0, 0]:.4f}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{I[1, 1]:.4f}</iyy><iyz>0</iyz><izz>{I[2, 2]:.4f}</izz></inertia></inertial>\n'
            f'{col}{vis}{ind}  </link>\n{ind}</model>\n'), m_tot


def leg_points(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a in (-LEG, LEG) for b in (-LEG, LEG)]


def seg_dist(p, a, b):
    ax, ay, bx, by = *a, *b; t = ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / (((bx - ax) ** 2 + (by - ay) ** 2) or 1)
    t = max(0.0, min(1.0, t)); return math.hypot(p[0] - ax - t * (bx - ax), p[1] - ay - t * (by - ay))


def write_textures(folder, ids):
    import cv2
    d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
    for i in ids:                                                      # same picture format as the floor tags
        mk = cv2.copyMakeBorder(cv2.aruco.drawMarker(d, i, 320, borderBits=1), 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(f'{folder}/tag36_11_{i:05d}.png', np.rot90(mk, 2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tag-map'); ap.add_argument('--world', action='append', default=[]); ap.add_argument('--textures'); ap.add_argument('--model')
    ap.add_argument('--at', nargs='*', default=[], metavar='TAG[:YAW_DEG]')
    ap.add_argument('--config', help='pallets.yaml: [{name, tag, approach_yaw, drop}, ...]')
    a = ap.parse_args()
    # (name, tag, yaw_deg or '', default drop tag or None) for every pallet
    if a.config:
        specs = [(str(p['name']), int(p['tag']), '' if p.get('approach_yaw') is None else str(p['approach_yaw']), p.get('drop'))
                 for p in yaml.safe_load(open(a.config))['pallets']]
    else:
        specs = [(f'pallet_{k}', int(t.partition(':')[0]), t.partition(':')[2], None) for k, t in enumerate(a.at, start=1)]
    if a.model:
        os.makedirs(a.model, exist_ok=True)
        sdf, mass = pallet_model('agv_pallet', FIRST_TAG_ID, FIRST_TAG_ID + 1, ind='  ')
        open(f'{a.model}/model.sdf', 'w').write('<?xml version="1.0"?>\n<!-- written by agv_tag_nav/scripts/add_pallets.py: change the design there -->\n'
                                                f'<sdf version="1.8">\n{sdf}</sdf>\n')
        open(f'{a.model}/model.config', 'w').write('<?xml version="1.0"?>\n<model><name>agv_pallet</name><version>1.0</version><sdf version="1.8">model.sdf</sdf>'
                                                   '<description>EPAL 6 half pallet (800 x 600 x 144 mm) on a carrier with legs for the jacking AGV; AprilTags 401 + 402 on two legs</description></model>\n')
        if a.textures: write_textures(a.textures, [FIRST_TAG_ID, FIRST_TAG_ID + 1])
        print(f'{a.model}/model.sdf: {mass:.1f} kg')
    if not a.tag_map: return
    m = yaml.safe_load(open(a.tag_map)); m.pop('pallets', None)
    N = m['nodes']; E = [(e['from'], e['to']) for e in m['edges']]
    items, block, ids = {}, f'\n    {BEGIN}\n', []
    for k, (name, tag, yaw_deg, drop) in enumerate(specs, start=1):
        if tag not in N: sys.exit(f'tag {tag} is not in the tag map')
        if drop is not None and int(drop) not in N: sys.exit(f'{name}: drop tag {drop} is not in the tag map')
        x, y = N[tag]['x'], N[tag]['y']
        nb = [v if u == tag else u for u, v in E if tag in (u, v)]
        if yaw_deg: yaw = math.radians(float(yaw_deg))
        elif len(nb) == 1: yaw = math.atan2(y - N[nb[0]]['y'], x - N[nb[0]]['x'])       # the robot comes from the only neighbour
        else: sys.exit(f'tag {tag} has {len(nb)} lanes: give the approach direction, {tag}:YAW_DEG')
        passing = [(u, v) for u, v in E if tag not in (u, v)]
        gap, lane = min((seg_dist(p, (N[u]['x'], N[u]['y']), (N[v]['x'], N[v]['y'])), (u, v)) for p in leg_points(x, y, yaw) for u, v in passing)
        if gap < LANE_CLEAR: sys.exit(f'pallet over tag {tag}: a leg is {gap:.2f} m from lane {lane} (< {LANE_CLEAR}) - nothing written')
        left, right = FIRST_TAG_ID + 2 * (k - 1), FIRST_TAG_ID + 2 * (k - 1) + 1
        if right > LAST_TAG_ID: sys.exit(f'too many pallets: leg tags must stay in {FIRST_TAG_ID}-{LAST_TAG_ID} (501+ are floor tags)')
        ids += [left, right]
        items[name] = {'tag': tag, 'x': x, 'y': y, 'yaw': round(yaw, 4), 'leg_tags': [left, right]}
        if drop is not None: items[name]['drop'] = int(drop)
        block += pallet_model(name, left, right, pose=f'{x} {y} 0 0 0 {yaw:.5f}')[0]
        print(f'{name}: over tag {tag} at ({x}, {y}), robot drives in with yaw {math.degrees(yaw):.0f} deg, leg tags {left} (left) {right} (right); nearest passing lane {lane}: {gap:.2f} m from a leg')
    clash = set(ids) & set(N)
    if clash: sys.exit(f'leg tag ids {sorted(clash)} are floor tags')
    m['pallets'] = {'leg_tag_size': TAG_SIZE, 'leg_tag_height': TAG_Z, 'lift_pad_height': PAD_Z, 'free_width': round(2 * (LEG - TUBE / 2), 3),
                    'outer_size': 2 * HALF, 'items': items}
    with open(a.tag_map) as f: head = ''.join(l for l in f if l.startswith('#'))
    with open(a.tag_map, 'w') as f: f.write(head); yaml.safe_dump(m, f, sort_keys=False, default_flow_style=None)
    for w in a.world:
        src = re.sub(r'\n?\s*' + re.escape(BEGIN) + r'.*?' + re.escape(END), '', open(w).read(), flags=re.S)
        open(w, 'w').write(src.replace('  </world>', block + f'    {END}\n  </world>', 1)); print(f'{w}: {len(items)} pallets')
    if a.textures: write_textures(a.textures, ids); print(f'textures for tags {ids} in {a.textures}')


if __name__ == '__main__':
    main()
