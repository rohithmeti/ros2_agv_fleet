#!/usr/bin/env python3
"""Dock tags: one AprilTag in front of every charging station, joined to the lane graph.

  add_dock_tags.py --tag-map config/tag_map_warehouse_ortho.yaml --stations ../agv_fleet/config/charging_stations.yaml
                   --world ../my_bot_description/worlds/warehouse_ortho.sdf --textures ../my_bot_description/models/agv_tags/materials/textures

Layout (all lanes horizontal or vertical, like the rest of the graph):
  dock tag  : id 300+k for robot k (agv1 -> 301 ...), at the station's dock point (in front of it, facing it)
  dock lane : from the dock tag straight back to a "dock spine" (a vertical lane at --spine-x)
  spine     : tags at every dock row and at every row of the east-most vertical lane line it runs beside; links join the
              spine to that line on its rows, so the docks are reachable from the whole graph.
Existing tags keep their ids; new spine/link tags get the next free ids. Running it again first removes what it added
(recorded under 'docks' in the tag map), so it is safe to repeat. Checks: no diagonal lane, no crossing, no two tags
closer than --min-tag-gap.
"""
import argparse, itertools, math, re, sys
import numpy as np, yaml

BEGIN, END = '<!-- ===== dock tags (add_dock_tags.py) ===== -->', '<!-- ===== end dock tags ===== -->'


def tag_model(i, x, y, z=0.011, yaw=0.0):
    return (f'    <model name="tag_{i}"><static>true</static><pose>{x:.3f} {y:.3f} {z} 0 0 {yaw:.5f}</pose><link name="link">'
            f'<visual name="v"><pose>0 0 0.0015 0 0 3.14159265</pose><cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal><size>0.25 0.25</size></plane></geometry>'
            f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal>'
            f'<albedo_map>model://agv_tags/materials/textures/tag36_11_{i:05d}.png</albedo_map><roughness>1.0</roughness><metalness>0.0</metalness></metal></pbr></material></visual></link></model>\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tag-map', required=True); ap.add_argument('--stations', required=True)
    ap.add_argument('--world', action='append', default=[]); ap.add_argument('--textures')
    ap.add_argument('--spine-x', type=float, default=13.0); ap.add_argument('--dock-id-base', type=int, default=300)
    ap.add_argument('--min-tag-gap', type=float, default=0.5)
    a = ap.parse_args()
    m = yaml.safe_load(open(a.tag_map)); st = yaml.safe_load(open(a.stations))
    old = m.pop('docks', None)
    if old:                                                    # undo an earlier run
        gone = set(old['added_ids'])
        m['nodes'] = {i: n for i, n in m['nodes'].items() if i not in gone}
        m['edges'] = [e for e in m['edges'] if e['from'] not in gone and e['to'] not in gone]
        for e in old.get('split_edges', []): m['edges'].append({'from': e[0], 'to': e[1], 'is_bidirectional': True})
    N, E = m['nodes'], m['edges']
    key = lambda x, y: (round(x, 3), round(y, 3))
    at = {key(n['x'], n['y']): i for i, n in N.items()}
    next_id = max(N) + 1
    docks = sorted(st['stations'], key=lambda s: s['dock']['y'])
    ys = [s['dock']['y'] for s in docks]
    # east-most vertical lane line beside the spine
    vert = [(a_, b_) for a_, b_ in ((e['from'], e['to']) for e in E) if abs(N[a_]['x'] - N[b_]['x']) < 1e-6 and N[a_]['x'] < a.spine_x - 0.5]
    xe = max(N[a_]['x'] for a_, _ in vert if min(N[a_]['y'], N[_]['y']) <= max(ys) and max(N[a_]['y'], N[_]['y']) >= min(ys))
    rows = sorted({N[i]['y'] for i in N if abs(N[i]['x'] - xe) < 1e-6 and min(ys) - 0.7 <= N[i]['y'] <= max(ys) + 0.7})
    added, new_edges, out_docks = [], [], {}
    def node(x, y, want=None):
        nonlocal next_id
        k = key(x, y)
        if k in at: return at[k]
        i = want if want is not None else next_id
        if want is None: next_id += 1
        if i in N: sys.exit(f'id {i} already used')
        N[i] = {'x': round(x, 3), 'y': round(y, 3), 'yaw': 0.0}; at[k] = i; added.append(i); return i
    spine_ys = sorted(set([round(y, 3) for y in ys + rows]))
    spine = [node(a.spine_x, y) for y in spine_ys]
    new_edges += list(zip(spine, spine[1:]))
    for y in rows: new_edges.append((at[key(xe, y)], at[key(a.spine_x, y)]))
    for s in docks:
        k = int(re.sub(r'\D', '', s['robot'] or '0') or 0)
        d = node(s['dock']['x'], s['dock']['y'], want=a.dock_id_base + k)
        new_edges.append((at[key(a.spine_x, s['dock']['y'])], d))
        s['dock_tag'] = d; out_docks[s['robot']] = {'tag': d, 'station': s['name']}
    for u, v in new_edges: E.append({'from': u, 'to': v, 'is_bidirectional': True})
    # ---- checks
    P = lambda i: (N[i]['x'], N[i]['y'])
    ed = [(e['from'], e['to']) for e in E]
    diag = sum(1 for u, v in ed if abs(P(u)[0] - P(v)[0]) > 1e-6 and abs(P(u)[1] - P(v)[1]) > 1e-6)
    def cross(p, q, r, s_):
        dd = lambda a1, b1, c1: (b1[0] - a1[0]) * (c1[1] - a1[1]) - (b1[1] - a1[1]) * (c1[0] - a1[0])
        return dd(r, s_, p) * dd(r, s_, q) < -1e-9 and dd(p, q, r) * dd(p, q, s_) < -1e-9
    newset = set(map(tuple, new_edges))
    crossings = sum(1 for (u, v), (w, z) in itertools.product([e for e in ed if (e[0], e[1]) in newset], ed)
                    if len({u, v, w, z}) == 4 and cross(P(u), P(v), P(w), P(z)))
    gap = min(math.dist(P(i), P(j)) for i in added for j in N if j != i)
    print(f'east-most line x={xe}, its rows {rows}; spine x={a.spine_x} with {len(spine)} tags; {len(added)} new tags, {len(new_edges)} new lanes')
    print(f'checks: diagonal {diag}, crossings with new lanes {crossings}, smallest gap new tag -> any tag {gap:.2f} m')
    if diag or crossings or gap < a.min_tag_gap: sys.exit('check failed - nothing written')
    m['docks'] = {'added_ids': sorted(added), 'split_edges': [], 'robots': out_docks}
    with open(a.tag_map) as f: head = ''.join(l for l in f if l.startswith('#'))
    with open(a.tag_map, 'w') as f: f.write(head); yaml.safe_dump(m, f, sort_keys=False, default_flow_style=None)
    with open(a.stations) as f: head = ''.join(l for l in f if l.startswith('#'))
    with open(a.stations, 'w') as f: f.write(head); yaml.safe_dump(st, f, sort_keys=False, default_flow_style=None)
    for w in a.world:
        src = re.sub(r'\n?\s*' + re.escape(BEGIN) + r'.*?' + re.escape(END), '', open(w).read(), flags=re.S)
        block = f'\n    {BEGIN}\n' + ''.join(tag_model(i, N[i]['x'], N[i]['y']) for i in sorted(added)) + f'    {END}\n'
        open(w, 'w').write(src.replace('  </world>', block + '  </world>', 1)); print(f'{w}: +{len(added)} tag models')
    if a.textures:
        import cv2
        d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
        for i in added:
            mk = cv2.copyMakeBorder(cv2.aruco.drawMarker(d, i, 320, borderBits=1), 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
            cv2.imwrite(f'{a.textures}/tag36_11_{i:05d}.png', np.rot90(mk, 2))
        print(f'textures for {len(added)} new ids in {a.textures}')
    for r, d in sorted(out_docks.items()): print(f'  {r}: dock tag {d["tag"]} in front of {d["station"]} at ({N[d["tag"]]["x"]}, {N[d["tag"]]["y"]})')


if __name__ == '__main__':
    main()
