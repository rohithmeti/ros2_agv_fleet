#!/usr/bin/env python3
"""Clearance of the tag map's tags and lanes to the world's obstacles: the COLLISION geometry Gazebo uses (what a robot
physically hits) - box collisions of every model / included model (my_bot_description/models), plus the Warehouse collision mesh (walls).

  check_clearance.py --world W.sdf --tag-map M.yaml [--strict-ids 501-599,7] [--lidar survey.npy] [--slam map.yaml]
                     [--plot x0 x1 y0 y1 out.png]

Limits (robot 0.60 x 0.515 m, footprint circle 0.40 m; a carried pallet 0.82 m square -> 0.41 half / 0.58 corner):
  lane (driving straight, carrying)  >= 0.41 + 0.15 = 0.56 m
  turn tag (lanes in two directions) >= 0.58 + 0.15 = 0.73 m
Every problem is printed. Exit code 1 only when one of the --strict-ids tags (or a lane touching one) is too close, so
place_pallets.py fails for a bad zone but not for older grid spots. --slam adds a second, informative layer (what the
lidar saw when the map was made; this warehouse map is ~0.4 m off at the south wall, so it never fails the check).
--lidar adds a point cloud of what a lidar saw (N x 2 world points, .npy): the same limits, strict for the zone ids too. Points of the pallets standing on their places and of robots parked on their docks are left out."""
import argparse, glob, math, os, re, struct, sys
import xml.etree.ElementTree as ET
import numpy as np
import yaml

MODELS = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'my_bot_description', 'models'))
FUEL = [os.path.expanduser(p) for p in ('~/.ignition/fuel/fuel.ignitionrobotics.org', '~/.gz/fuel/fuel.gazebosim.org')]
Z0, Z1 = 0.05, 0.45                         # height band of the robot and a carried pallet [m]
LANE, TURN = 0.41 + 0.15, 0.58 + 0.15


def pose(txt):
    v = [float(a) for a in (txt or '0 0 0 0 0 0').split()] + [0.0] * 6
    return v[0], v[1], v[2], v[5]


def compose(a, b):
    x, y, z, t = a
    return x + b[0] * math.cos(t) - b[1] * math.sin(t), y + b[0] * math.sin(t) + b[1] * math.cos(t), z + b[2], t + b[3]


def model_dir(uri):
    """model://name -> the workspace's models folder (my_bot_description/models); a Fuel URL -> the Fuel cache"""
    if uri.startswith('model://'):
        d = os.path.join(MODELS, uri[len('model://'):].strip('/'))
        if os.path.isfile(os.path.join(d, 'model.sdf')):
            return d + '/'
        sys.exit(f'model {uri} not in {MODELS}')
    m = re.search(r'/([^/]+)/models/([^/\s]+)', uri)
    for root in FUEL:
        d = glob.glob(f'{root}/{m.group(1).lower()}/models/{m.group(2).lower()}/*/')
        if d:
            return sorted(d, key=lambda p: int(p.rstrip('/').split('/')[-1]))[-1]
    sys.exit(f'model {uri} not in the Fuel cache')


def model_polygons(root, mpose, mdir):
    """2-D outlines (world xy) of the collisions that reach into the robot's height band"""
    out = []
    for link in root.iter('link'):
        lp = compose(mpose, pose(link.findtext('pose')))
        for col in link.findall('collision'):
            cp = compose(lp, pose(col.findtext('pose')))
            c, s = math.cos(cp[3]), math.sin(cp[3])
            g = col.find('geometry')
            if g.find('box') is not None:
                sx, sy, sz = [float(a) for a in g.find('box').findtext('size').split()]
                if cp[2] - sz / 2 <= Z1 and cp[2] + sz / 2 >= Z0:
                    out.append(np.array([[cp[0] + c * dx - s * dy, cp[1] + s * dx + c * dy] for dx, dy in
                                         ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]))
            elif g.find('mesh') is not None:
                uri = g.find('mesh').findtext('uri').strip()
                f = os.path.join(mdir, uri.split('/', 3)[-1] if uri.startswith('model://') else uri)
                if not f.lower().endswith('.stl'):
                    print(f'  note: mesh collision {os.path.basename(f)} not read (only STL)')
                    continue
                d = open(f, 'rb').read()
                n = struct.unpack('<I', d[80:84])[0]
                V = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v']
                V = V.reshape(-1, 3, 3).astype(float)
                V = V[((V[:, :, 2] + cp[2]).min(1) <= Z1) & ((V[:, :, 2] + cp[2]).max(1) >= Z0)]
                for t in V:
                    p = np.array([[cp[0] + c * a - s * b, cp[1] + s * a + c * b] for a, b, _ in t])
                    if np.ptp(p, 0).sum() > 1e-3:
                        out.append(p)
    return out


def world_obstacles(world_file):
    polys, names = [], []
    w = ET.parse(world_file).getroot().find('world')
    for el in w:
        if el.tag == 'include':
            name, uri = el.findtext('name').strip(), el.findtext('uri').strip()
            if name.startswith(('tag_', 'zone_')):
                continue
            d = model_dir(uri)
            p = model_polygons(ET.parse(d + 'model.sdf').getroot(), pose(el.findtext('pose')), d)
        elif el.tag == 'model' and not el.get('name').startswith(('tag_', 'zone_', 'pallet_', 'ground')):
            name, p = el.get('name'), model_polygons(el, pose(el.findtext('pose')), '')
        else:
            continue
        polys += p
        names += [name] * len(p)
    return polys, names


class Dist:
    def __init__(self, polys, names):
        A, B, N = [], [], []
        for poly, nm in zip(polys, names):
            for i in range(len(poly)):
                A.append(poly[i]); B.append(poly[(i + 1) % len(poly)]); N.append(nm)
        self.A, self.B, self.N = np.array(A), np.array(B), N
        self.AB = self.B - self.A
        self.L = np.maximum((self.AB ** 2).sum(1), 1e-12)

    def point(self, p):
        t = np.clip(((p - self.A) * self.AB).sum(1) / self.L, 0, 1)
        d = np.linalg.norm(p - (self.A + t[:, None] * self.AB), axis=1)
        i = int(d.argmin())
        return d[i], self.N[i]

    def segment(self, p, q):
        n = max(2, int(np.linalg.norm(q - p) / 0.05) + 1)
        return min((self.point(p + s * (q - p)) for s in np.linspace(0, 1, n)), key=lambda r: r[0])


def parse_ids(txt):
    out = set()
    for part in (txt or '').split(','):
        if '-' in part.strip('-'):
            a, b = part.split('-')
            out |= set(range(int(a), int(b) + 1))
        elif part.strip():
            out.add(int(part))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', required=True)
    ap.add_argument('--tag-map', required=True)
    ap.add_argument('--strict-ids', default='')
    ap.add_argument('--slam', default='')
    ap.add_argument('--lidar', default='')
    ap.add_argument('--plot', nargs=5, default=None)
    a = ap.parse_args()

    polys, names = world_obstacles(a.world)
    dist = Dist(polys, names)
    m = yaml.safe_load(open(a.tag_map))
    N = {int(k): np.array([v['x'], v['y']], float) for k, v in m['nodes'].items()}
    adj = {k: set() for k in N}
    for e in m['edges']:
        adj[int(e['from'])].add(int(e['to'])); adj[int(e['to'])].add(int(e['from']))
    strict = parse_ids(a.strict_ids)

    occ = None
    if a.slam:
        from PIL import Image
        mp = yaml.safe_load(open(a.slam))
        img = np.array(Image.open(os.path.join(os.path.dirname(a.slam), mp['image'])))
        iy, ix = np.nonzero(img < 100)
        occ = np.stack([mp['origin'][0] + (ix + 0.5) * mp['resolution'],
                        mp['origin'][1] + (img.shape[0] - iy - 0.5) * mp['resolution']], 1)

    fail = warn = 0

    def report(what, ids, d, nm, lim):
        nonlocal fail, warn
        hard = bool(set(ids) & strict)
        fail += hard; warn += not hard
        print(f'{"TOO CLOSE" if hard else "warning  "}  {what}: {d:.2f} m to {nm} (needs {lim:.2f})')

    for k, p in sorted(N.items()):
        dirs = {(round(float(np.sign(N[j][0] - p[0]))), round(float(np.sign(N[j][1] - p[1])))) for j in adj[k]}
        straight = len(dirs) == 2 and tuple(map(sum, zip(*dirs))) == (0, 0)
        lim = LANE if (len(dirs) <= 1 or straight) else TURN
        d, nm = dist.point(p)
        if d < lim:
            report(f'tag {k} ({p[0]:.2f}, {p[1]:.2f}) {"turn" if lim == TURN else "pass"}', [k], d, nm, lim)
    for e in m['edges']:
        i, j = int(e['from']), int(e['to'])
        d, nm = dist.segment(N[i], N[j])
        if d < LANE:
            report(f'lane {i}-{j}', [i, j], d, nm, LANE)
    if occ is not None:
        for k, p in sorted(N.items()):
            ds = np.sqrt(((occ - p) ** 2).sum(1)).min()
            if ds < LANE:
                print(f'slam info  tag {k} ({p[0]:.2f}, {p[1]:.2f}): {ds:.2f} m to an occupied cell of the SLAM map')

    lid = None
    if a.lidar:
        lid = np.load(a.lidar)
        keep = np.ones(len(lid), bool)
        for it in (m.get('pallets') or {}).get('items', {}).values():           # the pallets themselves (their legs)
            c, s_ = math.cos(-it['yaw']), math.sin(-it['yaw'])
            dx, dy = lid[:, 0] - it['x'], lid[:, 1] - it['y']
            keep &= ~((np.abs(c * dx - s_ * dy) < 0.47) & (np.abs(s_ * dx + c * dy) < 0.47))
        for r in ((m.get('docks') or {}).get('robots') or {}).values():         # robots parked on their docks
            p0 = N.get(int(r['tag']))
            if p0 is not None:
                keep &= np.hypot(lid[:, 0] - p0[0], lid[:, 1] - p0[1]) > 0.55
        lid = lid[keep]
        lid = np.unique(np.round(lid / 0.02) * 0.02, axis=0)                     # 2 cm grid: fewer points

        def near(Q):
            """distance from each query point to the nearest lidar point (only points within 1 m of the queries count)"""
            lo, hi = Q.min(0) - 1.0, Q.max(0) + 1.0
            P = lid[((lid >= lo) & (lid <= hi)).all(1)]
            if not len(P):
                return np.full(len(Q), np.inf)
            return np.sqrt(((Q[:, None, :] - P[None, :, :]) ** 2).sum(2)).min(1)
        for k, p in sorted(N.items()):
            dirs = {(round(float(np.sign(N[j][0] - p[0]))), round(float(np.sign(N[j][1] - p[1])))) for j in adj[k]}
            straight = len(dirs) == 2 and tuple(map(sum, zip(*dirs))) == (0, 0)
            lim = LANE if (len(dirs) <= 1 or straight) else TURN
            d = near(p[None, :])[0]
            if d < lim:
                report(f'lidar: tag {k} ({p[0]:.2f}, {p[1]:.2f}) {"turn" if lim == TURN else "pass"}', [k], d, 'what the lidar sees', lim)
        for e in m['edges']:
            i, j = int(e['from']), int(e['to'])
            n = max(2, int(np.linalg.norm(N[j] - N[i]) / 0.05) + 1)
            d = near(N[i] + np.linspace(0, 1, n)[:, None] * (N[j] - N[i])).min()
            if d < LANE:
                report(f'lidar: lane {i}-{j}', [i, j], d, 'what the lidar sees', LANE)

    if a.plot:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        x0, x1, y0, y1 = map(float, a.plot[:4])
        fig, ax = plt.subplots(figsize=(12, max(3, 12 * (y1 - y0) / (x1 - x0))))
        if lid is not None:
            s = (lid[:, 0] > x0) & (lid[:, 0] < x1) & (lid[:, 1] > y0) & (lid[:, 1] < y1)
            ax.plot(lid[s, 0], lid[s, 1], '.', color='tab:green', ms=1)
        if occ is not None:
            s = (occ[:, 0] > x0) & (occ[:, 0] < x1) & (occ[:, 1] > y0) & (occ[:, 1] < y1)
            ax.plot(occ[s, 0], occ[s, 1], 's', color='0.6', ms=1.5)
        for poly in polys:
            ax.fill(poly[:, 0], poly[:, 1], color='tab:red', alpha=0.35, lw=0)
        for e in m['edges']:
            p, q = N[int(e['from'])], N[int(e['to'])]
            ax.plot([p[0], q[0]], [p[1], q[1]], '-', color='tab:blue', lw=1)
        for k, p in N.items():
            if x0 < p[0] < x1 and y0 < p[1] < y1:
                ax.plot(*p, 's', color='k', ms=3); ax.text(p[0] + 0.05, p[1] + 0.08, str(k), fontsize=7)
        for nm, p in m.get('pallets', {}).get('items', {}).items():
            ax.add_patch(plt.Rectangle((p['x'] - 0.41, p['y'] - 0.41), 0.82, 0.82, color='orange', alpha=0.6))
        ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect('equal'); ax.grid(True, lw=0.3)
        ax.set_title('red = collision geometry, green = lidar survey, grey = SLAM map, blue = lanes, orange = pallets')
        plt.savefig(a.plot[4], dpi=80, bbox_inches='tight')
        print('plot:', a.plot[4])

    print(f'clearance: {len(N)} tags, {len(m["edges"])} lanes checked against {len(set(names))} objects: '
          f'{fail} too close in the checked zones, {warn} warnings elsewhere')
    sys.exit(1 if fail else 0)


if __name__ == '__main__':
    main()
