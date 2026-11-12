#!/usr/bin/env python3
"""Check the tag graph (topology + pallet places) before robots drive it.

  check_graph.py --tag-map <tag map> [--plot x0 x1 y0 y1 out.png]
Exit code 1 if any ERROR. Checks:
  graph     every tag reachable; lanes axis-parallel; no lane running over a tag that is not its end; no two lanes crossing
            without a tag; no two tags closer than 0.5 m; dead ends only at pallet places and docks
  pallets   every pallet place (zone cell) may hold a pallet (0.82 m stand, half 0.41). With one standing on every place:
            * a robot carrying a pallet (half 0.41) on any lane that is not the place's own entry lane keeps >= MARGIN
              from the stand: lane-to-stand >= 0.41 + MARGIN
            * a robot turning on a tag with a pallet sweeps 0.58 m: tag-to-stand >= 0.58 + MARGIN (not the place itself)
            * tags next to a place stay out of the fleet manager's keep-out while carrying (pallet_keep_out, fms.yaml):
              only the place itself and its entry lane may be closer
"""
import argparse
import math
import sys

import numpy as np
import yaml

HALF = 0.41          # half a pallet stand (0.82 m)
SWEEP = 0.58         # radius swept by a carried pallet turning on the spot
MARGIN = 0.15
MIN_TAG_GAP = 0.5


def seg_point(p, a, b):
    p, a, b = map(np.asarray, (p, a, b))
    t = np.clip(np.dot(p - a, b - a) / max(np.dot(b - a, b - a), 1e-12), 0, 1)
    return float(np.linalg.norm(p - (a + t * (b - a)))), float(t)


def seg_box(a, b, c, h):
    """distance from segment a-b to the axis-parallel square centre c, half side h (0 if they touch)"""
    a, b, c = map(np.asarray, (a, b, c))
    best = 9e9
    for t in np.linspace(0, 1, 201):
        p = a + t * (b - a)
        d = np.maximum(np.abs(p - c) - h, 0)
        best = min(best, float(np.hypot(*d)))
    return best


def point_box(p, c, h):
    d = np.maximum(np.abs(np.asarray(p) - np.asarray(c)) - h, 0)
    return float(np.hypot(*d))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tag-map', required=True)
    ap.add_argument('--plot', nargs=5, metavar=('X0', 'X1', 'Y0', 'Y1', 'PNG'))
    a = ap.parse_args()
    m = yaml.safe_load(open(a.tag_map))
    N = {int(k): (float(v['x']), float(v['y'])) for k, v in m['nodes'].items()}
    E = [(int(e['from']), int(e['to'])) for e in m['edges']]
    zones = m.get('zones') or {}
    cells = {int(c): zn for zn, z in zones.items() for c in z['cells']}
    docks = {int(d['tag']) for d in (m.get('docks') or {}).get('robots', {}).values()}
    adj = {i: set() for i in N}
    for p, q in E:
        adj[p].add(q)
        adj[q].add(p)
    errors, warns = [], []

    # ---- graph
    seen, todo = {1 if 1 in N else next(iter(N))}, [1 if 1 in N else next(iter(N))]
    while todo:
        for v in adj[todo.pop()]:
            if v not in seen:
                seen.add(v)
                todo.append(v)
    if len(seen) != len(N):
        errors.append(f'unreachable tags {sorted(set(N) - seen)}')
    for p, q in E:
        (x1, y1), (x2, y2) = N[p], N[q]
        if abs(x1 - x2) > 0.01 and abs(y1 - y2) > 0.01:
            errors.append(f'lane {p}-{q} is diagonal')
        for i, xy in N.items():
            if i not in (p, q):
                d, t = seg_point(xy, N[p], N[q])
                if d < 0.05 and 0 < t < 1:
                    errors.append(f'lane {p}-{q} runs over tag {i} (split it there)')
    for k, (p, q) in enumerate(E):                               # crossings without a tag (axis-parallel lanes)
        for r, s in E[k + 1:]:
            if {p, q} & {r, s}:
                continue
            A, B, C, D = N[p], N[q], N[r], N[s]
            h1, h2 = abs(A[1] - B[1]) < 0.01, abs(C[1] - D[1]) < 0.01
            if h1 == h2:
                continue
            (H1, H2), (V1, V2) = ((A, B), (C, D)) if h1 else ((C, D), (A, B))
            if min(H1[0], H2[0]) < V1[0] < max(H1[0], H2[0]) and min(V1[1], V2[1]) < H1[1] < max(V1[1], V2[1]):
                errors.append(f'lanes {p}-{q} and {r}-{s} cross without a tag')
    ids = sorted(N)
    for k, i in enumerate(ids):
        for j in ids[k + 1:]:
            if math.dist(N[i], N[j]) < MIN_TAG_GAP:
                errors.append(f'tags {i} and {j} only {math.dist(N[i], N[j]):.2f} m apart')
    for i in N:
        if len(adj[i]) == 1 and i not in cells and i not in docks:
            warns.append(f'tag {i} is a dead end (not a pallet place or dock)')

    # ---- pallet places
    lane_min = HALF + MARGIN
    turn_min = SWEEP + MARGIN
    for c, zn in cells.items():
        for p, q in E:
            if c in (p, q):
                continue
            d = seg_box(N[p], N[q], N[c], HALF)
            if d < lane_min:
                errors.append(f'{zn} place {c}: lane {p}-{q} passes {d:.2f} m from its pallet (a carried pallet needs {lane_min:.2f})')
        for t in N:
            if t == c:
                continue
            d = point_box(N[t], N[c], HALF)
            if d < turn_min:
                errors.append(f'{zn} place {c}: tag {t} is {d:.2f} m from its pallet (a pallet turning there needs {turn_min:.2f})')
    keep_out = None
    try:
        import os
        here = os.path.dirname(os.path.abspath(__file__))
        f = os.path.join(here, '..', '..', 'agv_fms', 'fms_bringup', 'config', 'fms.yaml')
        txt = open(f).read()
        import re
        mt = re.search(r'pallet_keep_out:\s*([\d.]+)', txt)
        keep_out = float(mt.group(1)) if mt else None
    except OSError:
        pass
    if keep_out:
        for c, zn in cells.items():
            for t in N:
                if t != c and t in cells and math.dist(N[t], N[c]) < keep_out:
                    errors.append(f'{zn}: places {c} and {t} are {math.dist(N[t], N[c]):.2f} m apart, inside pallet_keep_out '
                                  f'{keep_out} - a robot carrying a pallet could not enter one while the other holds a pallet')

    for w in warns:
        print('warning ', w)
    for e in errors:
        print('ERROR   ', e)
    print(f'graph: {len(N)} tags, {len(E)} lanes, {len(cells)} pallet places in {len(zones)} zones: '
          f'{len(errors)} errors, {len(warns)} warnings')

    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        x0, x1, y0, y1 = map(float, a.plot[:4])
        fig, ax = plt.subplots(figsize=(max(6, (x1 - x0) / 1.6), max(6, (y1 - y0) / 1.6)))
        for p, q in E:
            ax.plot([N[p][0], N[q][0]], [N[p][1], N[q][1]], '-', color='#3b82f6' if (p in cells or q in cells) else '#888', lw=1.2)
        for c in cells:
            ax.add_patch(plt.Rectangle((N[c][0] - HALF, N[c][1] - HALF), 2 * HALF, 2 * HALF, fc='#f5c51833', ec='#c49000'))
        for zn, z in zones.items():
            if z.get('border_rect'):
                r = z['border_rect']
                ax.add_patch(plt.Rectangle((r[0], r[2]), r[1] - r[0], r[3] - r[2], fill=False, ec='k', ls='--'))
        for i, (x, y) in N.items():
            if x0 <= x <= x1 and y0 <= y <= y1:
                ax.plot(x, y, 's', ms=4, color='#c2410c' if i in cells else '#222')
                ax.annotate(str(i), (x, y), xytext=(3, 3), textcoords='offset points', fontsize=7)
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_aspect('equal')
        ax.grid(alpha=.3)
        fig.tight_layout()
        fig.savefig(a.plot[4], dpi=110)
    sys.exit(1 if errors else 0)


if __name__ == '__main__':
    main()
