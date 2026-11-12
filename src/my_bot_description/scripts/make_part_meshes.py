#!/usr/bin/env python3
"""Meshes of the AGV's wheels: writes models/agv_parts/meshes/*.dae (COLLADA, colours inside the file).

  python3 scripts/make_part_meshes.py          (run from src/my_bot_description; the .dae files are kept in the repository)

  drive_wheel.dae   tyre (round shoulders, two tread grooves) + rim, five spokes, hub and wheel nuts.
                    r = 0.100 m, width 0.045 m, spin axis = y, origin = wheel centre.
  caster_mount.dae  top plate with four bolts + swivel bearing. Origin = swivel axis on the mounting face, parts hang down (-z).
  caster_fork.dae   swivel fork: two cheeks down to the axle, axle bolt. Origin = swivel axis on the mounting face.
  caster_wheel.dae  wheel 63 mm x 22 mm, spin axis = y, origin = wheel centre.
A caster is 87.5 mm high (floor -> mounting face) with 25 mm trail: the wheel centre is at (-0.025, 0, -0.056) from the mount
origin. The numbers below are shared with urdf/parts/wheels.xacro - change them in both.
The meshes are only looks: the physics uses simple shapes (see wheels.xacro).
"""
import math, os
import numpy as np, cv2

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'agv_parts', 'meshes')
WHEEL_R, WHEEL_W = 0.100, 0.045
CASTER_H, CASTER_TRAIL, CASTER_R, CASTER_W = 0.0875, 0.025, 0.0315, 0.022
COLOURS = {'rubber': (0.035, 0.035, 0.04), 'rim': (0.72, 0.74, 0.77), 'dark': (0.10, 0.11, 0.12), 'zinc': (0.62, 0.64, 0.67),
           'tread': (0.16, 0.17, 0.19), 'hub': (0.80, 0.81, 0.83)}


# ---- shapes: each returns (points Nx3, normals Nx3, triangles Mx3) ----
def lathe(profile, axis='y', n=48, centre=(0, 0, 0)):
    """Turn the profile [(a, r), ...] (a = along the axis) around the axis. Every profile segment is one smooth band."""
    P, N, T = [], [], []
    ang = np.linspace(0, 2 * math.pi, n + 1)
    for (a0, r0), (a1, r1) in zip(profile, profile[1:]):
        if abs(a0 - a1) < 1e-9 and abs(r0 - r1) < 1e-9: continue
        na, nr = -(r1 - r0), (a1 - a0)                      # outward normal in the (a, r) plane: the outside is on the left of the profile
        k = math.hypot(na, nr); na, nr = na / k, nr / k
        b = len(P)
        for a, r in ((a0, r0), (a1, r1)):
            for t in ang:
                P.append((a, r * math.cos(t), r * math.sin(t))); N.append((na, nr * math.cos(t), nr * math.sin(t)))
        for i in range(n):
            T += [(b + i, b + i + 1, b + n + 1 + i + 1), (b + i, b + n + 1 + i + 1, b + n + 1 + i)]
    P, N = np.array(P), np.array(N)
    order = {'x': [0, 1, 2], 'y': [2, 0, 1], 'z': [1, 2, 0]}[axis]      # (a, u, v) -> the axis and the two others, right-handed
    return P[:, order] + np.array(centre), N[:, order], np.array(T)


def prism(poly, lo, hi, axis='y'):
    """Extrude a convex polygon [(u, v), ...] from lo to hi along the axis."""
    poly = np.array(poly, float); n = len(poly); P, N, T = [], [], []
    if sum(u0 * v1 - u1 * v0 for (u0, v0), (u1, v1) in zip(poly, np.roll(poly, -1, 0))) < 0: poly = poly[::-1]     # make it counter-clockwise
    for a, s in ((lo, -1), (hi, 1)):                        # the two caps
        b = len(P); P += [(a, u, v) for u, v in poly]; N += [(s, 0, 0)] * n
        T += [(b, b + i, b + i + 1)[::s] for i in range(1, n - 1)]
    for i in range(n):                                      # the sides
        (u0, v0), (u1, v1) = poly[i], poly[(i + 1) % n]
        nu, nv = v1 - v0, -(u1 - u0); k = math.hypot(nu, nv) or 1
        b = len(P); P += [(lo, u0, v0), (lo, u1, v1), (hi, u1, v1), (hi, u0, v0)]; N += [(0, nu / k, nv / k)] * 4
        T += [(b, b + 2, b + 1), (b, b + 3, b + 2)]
    order = {'x': [0, 1, 2], 'y': [2, 0, 1], 'z': [1, 2, 0]}[axis]
    return np.array(P)[:, order], np.array(N)[:, order], np.array(T)


def box(cx, cy, cz, sx, sy, sz):
    P, N, T = prism([(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)], -sz / 2, sz / 2, 'z')
    return P + (cx, cy, cz), N, T


def cyl(axis, centre, r, lo, hi, n=24, bevel=0.0):
    """Closed cylinder along the axis from lo to hi (bevel = chamfer on both rims)."""
    return lathe([(lo, 0), (lo, r - bevel), (lo + bevel, r), (hi - bevel, r), (hi, r - bevel), (hi, 0)], axis, n, centre)


def turn(shape, angle, axis='y'):
    P, N, T = shape; c, s = math.cos(angle), math.sin(angle)
    R = {'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]), 'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]
    return P @ R.T, N @ R.T, T


def mirror_y(shape):
    P, N, T = shape
    return P * (1, -1, 1), N * (1, -1, 1), T[:, ::-1]


def arc(c_a, c_r, rad, a0, a1, n=6):
    return [(c_a + rad * math.cos(t), c_r + rad * math.sin(t)) for t in np.linspace(a0, a1, n + 1)]


def write_dae(name, parts):
    """parts = [(colour name, shape), ...]; shapes of one colour are joined into one geometry."""
    groups = {}
    for col, (P, N, T) in parts:
        g = groups.setdefault(col, [np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3), int)])
        g[2] = np.vstack([g[2], T + len(g[0])]); g[0] = np.vstack([g[0], P]); g[1] = np.vstack([g[1], N])
    fx, mat, geo, nodes = '', '', '', ''
    arr = lambda a: ' '.join(f'{v:.5f}'.rstrip('0').rstrip('.') for v in a.ravel())
    for col, (P, N, T) in groups.items():
        flip = np.einsum('ij,ij->i', np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]]), N[T[:, 0]]) < 0    # triangles must turn the way
        T[flip] = T[flip][:, ::-1]                                                                                # their normals point
        r, g, b = COLOURS[col]
        fx += (f'<effect id="fx_{col}"><profile_COMMON><technique sid="common"><phong><ambient><color>{r} {g} {b} 1</color></ambient>'
               f'<diffuse><color>{r} {g} {b} 1</color></diffuse><specular><color>0.15 0.15 0.15 1</color></specular>'
               f'<shininess><float>20</float></shininess></phong></technique></profile_COMMON></effect>\n')
        mat += f'<material id="mat_{col}" name="{col}"><instance_effect url="#fx_{col}"/></material>\n'
        src = lambda tag, a: (f'<source id="{col}_{tag}"><float_array id="{col}_{tag}_a" count="{a.size}">{arr(a)}</float_array><technique_common>'
                              f'<accessor source="#{col}_{tag}_a" count="{len(a)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/>'
                              f'<param name="Z" type="float"/></accessor></technique_common></source>\n')
        geo += (f'<geometry id="geo_{col}" name="{col}"><mesh>\n{src("pos", P)}{src("nor", N)}<vertices id="{col}_vtx"><input semantic="POSITION" source="#{col}_pos"/></vertices>\n'
                f'<triangles count="{len(T)}" material="m"><input semantic="VERTEX" source="#{col}_vtx" offset="0"/><input semantic="NORMAL" source="#{col}_nor" offset="1"/>'
                f'<p>{" ".join(map(str, np.repeat(T.ravel(), 2)))}</p></triangles></mesh></geometry>\n')
        nodes += (f'<node id="node_{col}" name="{col}"><instance_geometry url="#geo_{col}"><bind_material><technique_common>'
                  f'<instance_material symbol="m" target="#mat_{col}"/></technique_common></bind_material></instance_geometry></node>\n')
    open(os.path.join(OUT, name), 'w').write(
        '<?xml version="1.0" encoding="utf-8"?>\n<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">\n'
        '<asset><contributor><authoring_tool>make_part_meshes.py</authoring_tool></contributor><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>\n'
        f'<library_effects>\n{fx}</library_effects>\n<library_materials>\n{mat}</library_materials>\n<library_geometries>\n{geo}</library_geometries>\n'
        f'<library_visual_scenes><visual_scene id="scene" name="scene">\n{nodes}</visual_scene></library_visual_scenes>\n'
        '<scene><instance_visual_scene url="#scene"/></scene>\n</COLLADA>\n')
    print(f'{name}: {sum(len(g[2]) for g in groups.values())} triangles, colours {", ".join(groups)}')


def drive_wheel():
    R, h = WHEEL_R, WHEEL_W / 2
    tyre = [(-h + 0.002, 0.066), (-h, 0.074), (-h, R - 0.008)] + arc(-h + 0.007, R - 0.008, 0.008 - 1e-4, math.pi, math.pi / 2)[1:]
    for g in (-0.0065, 0.0065):                                          # two tread grooves, 3 mm wide, 3 mm deep
        tyre += [(g - 0.0015, R), (g - 0.0015, R - 0.003), (g + 0.0015, R - 0.003), (g + 0.0015, R)]
    tyre += arc(h - 0.007, R - 0.008, 0.008 - 1e-4, math.pi / 2, 0) + [(h, 0.074), (h - 0.002, 0.066)]
    parts = [('rubber', lathe(tyre, 'y', 64))]
    face, lip = 0.011, h - 0.001                                         # recessed wheel disc, rim lip
    for side in (lambda s: s, mirror_y):                                 # both faces look the same
        parts += [('rim', side(lathe([(lip - 0.004, 0.068), (lip, 0.068), (lip, 0.062), (face, 0.058)], 'y', 64))),      # lip + dish wall
                  ('dark', side(lathe([(face, 0.058), (face, 0)], 'y', 48))),                                           # disc
                  ('rim', side(cyl('y', (0, 0, 0), 0.025, face, face + 0.008, 32, 0.0015))),                             # hub
                  ('dark', side(cyl('y', (0, 0, 0), 0.010, face + 0.008, face + 0.010, 24, 0.001)))]                     # cap
        for k in range(5):
            a = 2 * math.pi * k / 5
            spoke = prism([(0.020, -0.0075), (0.060, -0.0050), (0.060, 0.0050), (0.020, 0.0075)], face, face + 0.005, 'y')   # (z, x) polygon
            parts.append(('rim', side(turn(spoke, a))))
            nut = cyl('y', (0.017 * math.sin(a + 0.63), 0, 0.017 * math.cos(a + 0.63)), 0.003, face + 0.008, face + 0.0105, 6)
            parts.append(('dark', side(nut)))
    write_dae('drive_wheel.dae', parts)


def caster():
    # mount: plate on the chassis + bearing race
    parts = [('zinc', box(0, 0, -0.0015, 0.064, 0.052, 0.003)), ('zinc', cyl('z', (0, 0, 0), 0.023, -0.012, -0.003, 32, 0.002))]
    parts += [('dark', cyl('z', (sx * 0.025, sy * 0.019, 0), 0.0038, -0.006, -0.003, 6)) for sx in (-1, 1) for sy in (-1, 1)]
    write_dae('caster_mount.dae', parts)
    # fork: turntable + bridge + two cheeks reaching back/down to the axle + axle bolt
    ax, az = -CASTER_TRAIL, -(CASTER_H - CASTER_R); half = CASTER_W / 2 + 0.003
    top = -0.012
    parts = [('zinc', cyl('z', (0, 0, 0), 0.021, top - 0.004, top, 32, 0.001)), ('zinc', box(-0.006, 0, top - 0.0055, 0.040, 2 * half + 0.003, 0.003))]
    ring = [(ax + 0.010 * math.cos(t), az + 0.010 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    hull = cv2.convexHull(np.array(ring + [(-0.026, top - 0.004), (0.014, top - 0.004), (0.014, top - 0.012)], np.float32)).reshape(-1, 2)
    cheek = prism([(z, x) for x, z in hull], half, half + 0.003, 'y')
    parts += [('zinc', cheek), ('zinc', mirror_y(cheek)), ('dark', cyl('y', (ax, 0, az), 0.004, -half - 0.006, half + 0.006, 6))]
    write_dae('caster_fork.dae', parts)
    # wheel: tread with round edges + hub
    R, h = CASTER_R, CASTER_W / 2
    tread = [(-h, 0.019), (-h, R - 0.004)] + arc(-h + 0.004, R - 0.004, 0.004 - 1e-4, math.pi, math.pi / 2)[1:] + arc(h - 0.004, R - 0.004, 0.004 - 1e-4, math.pi / 2, 0) + [(h, 0.019)]
    write_dae('caster_wheel.dae', [('tread', lathe(tread, 'y', 40)), ('hub', cyl('y', (0, 0, 0), 0.019, -h - 0.001, h + 0.001, 32, 0.002))])


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    drive_wheel(); caster()
