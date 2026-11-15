#!/usr/bin/env python3
"""Writes a render-optimised copy of a world: the same scene with far fewer separate parts.

  optimize_world.py --world warehouse_ortho.sdf --out warehouse_ortho_merged.sdf --models <my_bot_description/models>

Why: Gazebo (Fortress) renders every camera image and lidar scan inside the simulation loop, and the time per render
grows with the number of separate visuals in view (each one costs the CPU a draw call). The fleet has 5 lidars and 10
cameras, so ~1250 visuals made the physics stop ~0.2 s every 0.2 s of simulation time (measured). What is merged:
  * floor tags (tag_N models, one textured plane each) -> one mesh per 8 x 8 m area with a texture atlas of its tags
    (the tag PNGs unchanged, 400 px, in 512 px cells). The UVs are written exactly: Gazebo stores texture coordinates
    as half floats and cuts off, so a UV rounded to 5 decimals moved tag edges by up to 1 px in the down cameras
    (= up to 15 mm in the tag pose). Measured: same tag poses as the separate tag planes (< 1 mm).
  * pallet carriers + pallets (pallet_* models, ~50 coloured boxes each) -> one mesh per pallet coloured from a small
    palette texture; the two leg-tag pictures stay their own visuals; collisions and inertia are not touched
  * zone floor tape (zone_* models, one mesh per tape piece) -> one mesh per zone, same tape image and tiling
The source world stays the one the tools edit (make_tag_ortho, make_pallet_zones, add_pallets, check_clearance);
place_pallets.py runs this script after them. Meshes and textures go to <models>/agv_merged/.
"""
import argparse
import math
import os
import re

import numpy as np

TAG_TILE, TAG_CELL = 400, 512      # px per tag in the atlas (= the tag PNGs, not resampled), px per atlas cell (powers
                                   # of two: every tag corner is k/2^n, exact as a GPU half-float texture coordinate)
CHUNK = 8.0                        # m: floor tags are merged per CHUNK x CHUNK area
SWATCH = 8                         # px per palette colour


def pose_of(txt):
    v = [float(a) for a in (txt or '0 0 0 0 0 0').split()] + [0.0] * 6
    return v[:6]


def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(p):
    T = np.eye(4)
    T[:3, :3] = rot(*p[3:6])
    T[:3, 3] = p[:3]
    return T


# ---------------------------------------------------------------------------------------------------- COLLADA writer
DAE = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_images><image id="img"><init_from>{image}</init_from></image></library_images>
  <library_effects><effect id="fx"><profile_COMMON>
    <newparam sid="surf"><surface type="2D"><init_from>img</init_from></surface></newparam>
    <newparam sid="samp"><sampler2D><source>surf</source></sampler2D></newparam>
    <technique sid="common"><lambert>{emission}<diffuse><texture texture="samp" texcoord="UVMap"/></diffuse></lambert></technique>
  </profile_COMMON></effect></library_effects>
  <library_materials><material id="mat"><instance_effect url="#fx"/></material></library_materials>
  <library_geometries><geometry id="g"><mesh>
    <source id="pos"><float_array id="pos_a" count="{np3}">{pos}</float_array>
      <technique_common><accessor source="#pos_a" count="{nv}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="nrm"><float_array id="nrm_a" count="{np3}">{nrm}</float_array>
      <technique_common><accessor source="#nrm_a" count="{nv}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="uv"><float_array id="uv_a" count="{np2}">{uv}</float_array>
      <technique_common><accessor source="#uv_a" count="{nv}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
    <vertices id="vtx"><input semantic="POSITION" source="#pos"/></vertices>
    <triangles material="mat" count="{nt}">
      <input semantic="VERTEX" source="#vtx" offset="0"/><input semantic="NORMAL" source="#nrm" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>
      <p>{idx}</p>
    </triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="scene"><node id="n" name="n">
    <instance_geometry url="#g"><bind_material><technique_common>
      <instance_material symbol="mat" target="#mat"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material>
    </technique_common></bind_material></instance_geometry>
  </node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""


class Mesh:
    def __init__(self):
        self.p, self.n, self.uv, self.i = [], [], [], []

    def quad(self, corners, normal, uvs):
        """corners: 4 points counter-clockwise seen from the normal side; uvs: 4 (u, v), v = 0 at the image top"""
        b = len(self.p)
        for c, t in zip(corners, uvs):
            self.p.append(c)
            self.n.append(normal)
            self.uv.append((t[0], 1.0 - t[1]))        # COLLADA texture coordinates start at the image bottom
        self.i += [b, b + 1, b + 2, b, b + 2, b + 3]

    def box(self, T, size, uv):
        sx, sy, sz = (s / 2 for s in size)
        R = T[:3, :3]
        for ax in range(3):
            for sgn in (-1, 1):
                n = np.zeros(3)
                n[ax] = sgn
                u_ax, v_ax = [a for a in range(3) if a != ax]
                h = np.array([sx, sy, sz])
                cs = []
                for du, dv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    c = np.zeros(3)
                    c[ax] = sgn * h[ax]
                    c[u_ax] = du * h[u_ax]
                    c[v_ax] = dv * h[v_ax]
                    cs.append(c)
                if np.dot(np.cross(cs[1] - cs[0], cs[2] - cs[0]), n) < 0:
                    cs = cs[::-1]
                self.quad([tuple((T @ np.append(c, 1))[:3]) for c in cs], tuple(R @ n), [uv] * 4)

    def write(self, path, image, emissive=False):
        f = lambda a: ' '.join(f'{x:.5f}' for v in a for x in v)
        g = lambda a: ' '.join(repr(float(x)) for v in a for x in v)    # UVs exact (see the tag notes at the top)
        em = '<emission><texture texture="samp" texcoord="UVMap"/></emission>' if emissive else ''
        open(path, 'w').write(DAE.format(image=image, emission=em, np3=3 * len(self.p), nv=len(self.p), np2=2 * len(self.p),
                                         pos=f(self.p), nrm=f(self.n), uv=g(self.uv), nt=len(self.i) // 3,
                                         idx=' '.join(f'{k} {k} {k}' for k in self.i)))   # position/normal/uv as separate inputs: Gazebo's COLLADA
                                                                                   # loader drops a mesh with NORMAL inside <vertices>


# ---------------------------------------------------------------------------------------------------- parts
def merge_tags(world, out_dir, textures):
    """tag_N models -> tagchunk models (one mesh + texture atlas per area)"""
    from PIL import Image
    pat = re.compile(r'\n[ \t]*<model name="tag_(\d+)"><static>true</static><pose>([^<]*)</pose><link name="link">'
                     r'<visual name="v"><pose>([^<]*)</pose>.*?<size>([\d.]+) ([\d.]+)</size>.*?<albedo_map>([^<]*)</albedo_map>'
                     r'.*?</visual></link></model>', re.S)
    tags = [(int(m.group(1)), pose_of(m.group(2)), pose_of(m.group(3)), float(m.group(4)), m.group(6)) for m in pat.finditer(world)]
    world = pat.sub('', world)
    chunks = {}
    for t in tags:
        key = (math.floor(t[1][0] / CHUNK), math.floor(t[1][1] / CHUNK))
        chunks.setdefault(key, []).append(t)
    block = ''
    cell, pad = TAG_CELL, (TAG_CELL - TAG_TILE) // 2
    pow2 = lambda x: 1 << max(0, math.ceil(math.log2(x)))
    for k, (key, ts) in enumerate(sorted(chunks.items())):
        n = len(ts)
        cols = pow2(math.ceil(math.sqrt(n)))
        rows = pow2(math.ceil(n / cols))
        W, H = cols * cell, rows * cell
        atlas = Image.new('L', (W, H), 255)
        mesh = Mesh()
        ox = sum(t[1][0] for t in ts) / n                # mesh in local coordinates around the area centre
        oy = sum(t[1][1] for t in ts) / n
        Oinv = np.linalg.inv(tf([ox, oy, 0.0, 0.0, 0.0, 0.0]))
        for j, (tid, mp, vp, size, uri) in enumerate(sorted(ts)):
            img = Image.open(os.path.join(textures, os.path.basename(uri))).convert('L')
            if img.size != (TAG_TILE, TAG_TILE):
                img = img.resize((TAG_TILE, TAG_TILE), Image.NEAREST)
            cx, cy = (j % cols) * cell + pad, (j // cols) * cell + pad
            atlas.paste(img, (cx, cy))
            u0, u1 = cx / W, (cx + TAG_TILE) / W
            v0, v1 = cy / H, (cy + TAG_TILE) / H            # image top = v0
            T = Oinv @ tf(mp) @ tf(vp)
            h = size / 2
            # Gazebo's plane: u from -x to +x, image top at +y (as ign-common's PlaneMesh)
            local = [(-h, -h, 0.0, u0, v1), (h, -h, 0.0, u1, v1), (h, h, 0.0, u1, v0), (-h, h, 0.0, u0, v0)]
            corners = [tuple((T @ np.array([x, y, z, 1.0]))[:3]) for x, y, z, _, _ in local]
            mesh.quad(corners, tuple(T[:3, 2]), [(u, v) for *_, u, v in local])
        name = f'tagchunk_{k:02d}'
        # textures next to their mesh, RGB (a grayscale PNG made Gazebo drop the mesh)
        atlas.convert('RGB').save(os.path.join(out_dir, 'meshes', name + '.png'))
        mesh.write(os.path.join(out_dir, 'meshes', name + '.dae'), f'{name}.png')
        block += (f'    <model name="{name}"><static>true</static><pose>{ox:.4f} {oy:.4f} 0 0 0 0</pose><link name="link"><visual name="v"><cast_shadows>false</cast_shadows>'
                  f'<geometry><mesh><uri>model://agv_merged/meshes/{name}.dae</uri></mesh></geometry></visual></link></model>\n')
    return world, block, len(tags), len(chunks)


def merge_pallets(world, out_dir):
    """pallet_* models: the coloured boxes of each link -> one palette-textured mesh"""
    from PIL import Image
    box = re.compile(r'\n[ \t]*<visual name="([^"]+)"><pose>([^<]*)</pose><geometry><box><size>([^<]*)</size></box></geometry>'
                     r'<material><ambient>([^<]*)</ambient>.*?</material></visual>')
    colours, count = {}, [0, 0]

    def colour_uv(rgb):
        if rgb not in colours:
            colours[rgb] = len(colours)
        return colours[rgb]

    meshes = []

    def one(m):
        body = m.group(0)
        name = m.group(1)
        parts = [(pose_of(b.group(2)), [float(v) for v in b.group(3).split()], tuple(float(v) for v in b.group(4).split()[:3]))
                 for b in box.finditer(body)]
        if len(parts) < 4:
            return body
        meshes.append((name, parts))
        count[0] += len(parts)
        count[1] += 1
        body = box.sub('', body)
        # no <material> here: an SDF material replaces the mesh's own (the palette texture) and the pallet turned white
        vis = f'\n        <visual name="merged"><geometry><mesh><uri>model://agv_merged/meshes/{name}.dae</uri></mesh></geometry></visual>'
        return body.replace('</link>', vis + '\n      </link>', 1)

    world = re.sub(r'<model name="(pallet_[^"]*)">.*?</model>', one, world, flags=re.S)
    for name, parts in meshes:
        for _, _, rgb in parts:
            colour_uv(rgb)
    side = math.ceil(math.sqrt(max(1, len(colours))))
    pal = Image.new('RGB', (side * SWATCH, side * SWATCH), (255, 255, 255))
    for rgb, k in colours.items():
        x, y = (k % side) * SWATCH, (k // side) * SWATCH
        pal.paste(tuple(int(round(255 * c)) for c in rgb), (x, y, x + SWATCH, y + SWATCH))
    pal.save(os.path.join(out_dir, 'meshes', 'pallet_palette.png'))
    for name, parts in meshes:
        mesh = Mesh()
        for p, size, rgb in parts:
            k = colours[rgb]
            uv = (((k % side) + 0.5) / side, ((k // side) + 0.5) / side)
            mesh.box(tf(p), size, uv)
        mesh.write(os.path.join(out_dir, 'meshes', name + '.dae'), 'pallet_palette.png')
    return world, count[0], count[1]


def merge_tape(world, out_dir):
    """zone_* models: one tape mesh per piece -> one mesh per zone (same tape image, same tiling)"""
    piece = re.compile(r'<visual name="s\d+"><pose>([^<]*)</pose><cast_shadows>false</cast_shadows><geometry><mesh>'
                       r'<uri>model://agv_tags/meshes/tape_(\d+)x(\d+)\.dae</uri></mesh></geometry></visual>')
    n = [0, 0]

    def one(m):
        name, body = m.group(1), m.group(0)
        ps = [(pose_of(p.group(1)), int(p.group(2)) / 1000, int(p.group(3)) / 1000) for p in piece.finditer(body)]
        if not ps:
            return body
        mesh = Mesh()
        for p, L, Wd in ps:
            T = tf(p)
            v = L / (8 * Wd)                                  # one image height = 8 tape widths (as make_pallet_zones)
            local = [(-L / 2, -Wd / 2, 0.0, 0.0, 0.0), (L / 2, -Wd / 2, 0.0, 0.0, v), (L / 2, Wd / 2, 0.0, 1.0, v), (-L / 2, Wd / 2, 0.0, 1.0, 0.0)]
            corners = [tuple((T @ np.array([x, y, z, 1.0]))[:3]) for x, y, z, _, _ in local]
            mesh.quad(corners, tuple(T[:3, 2]), [(u, 1.0 - vv) for *_, u, vv in local])   # same coordinates as the piece meshes
        mesh.write(os.path.join(out_dir, 'meshes', name + '.dae'), '../../warehouse/meshes/Tape001_1K_Color.png')
        n[0] += len(ps)
        n[1] += 1
        body = piece.sub('', body)
        return body.replace('</link>', f'<visual name="tape"><cast_shadows>false</cast_shadows><geometry><mesh>'
                                       f'<uri>model://agv_merged/meshes/{name}.dae</uri></mesh></geometry></visual></link>', 1)

    world = re.sub(r'<model name="(zone_[^"]*)">.*?</model>', one, world, flags=re.S)
    return world, n[0], n[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--models', required=True)
    a = ap.parse_args()
    out_dir = os.path.join(a.models, 'agv_merged')
    for d in ('meshes',):
        os.makedirs(os.path.join(out_dir, d), exist_ok=True)
    for d in ('meshes',):
        for f in os.listdir(os.path.join(out_dir, d)):
            os.remove(os.path.join(out_dir, d, f))
    if not os.path.exists(os.path.join(out_dir, 'model.config')):
        open(os.path.join(out_dir, 'model.config'), 'w').write(
            '<?xml version="1.0"?>\n<model><name>agv_merged</name><version>1.0</version><sdf version="1.7">model.sdf</sdf>'
            '<description>Generated by agv_tag_nav/scripts/optimize_world.py: merged meshes of the warehouse world.</description></model>\n')
        open(os.path.join(out_dir, 'model.sdf'), 'w').write('<?xml version="1.0"?>\n<sdf version="1.7"><model name="agv_merged"><static>true</static><link name="l"/></model></sdf>\n')
    world = open(a.world).read()
    before = world.count('<visual')
    world, tag_block, nt, nc = merge_tags(world, out_dir, os.path.join(a.models, 'agv_tags', 'materials', 'textures'))
    world, nb, npal = merge_pallets(world, out_dir)
    world, np_, nz = merge_tape(world, out_dir)
    marker = '<!-- ===== merged floor tags (optimize_world.py) ===== -->'
    world = world.replace('  </world>', f'    {marker}\n{tag_block}  </world>', 1)
    note = ('<!-- GENERATED by agv_tag_nav/scripts/optimize_world.py from ' + os.path.basename(a.world) +
            ': do not edit, edit the source world and run place_pallets.py -->\n')
    head, sep, rest = world.partition('?>\n')                 # after the XML declaration
    world = head + sep + note + rest if sep else note + world
    open(a.out, 'w').write(world)
    print(f'{os.path.basename(a.out)}: visuals {before} -> {world.count("<visual")}  (tags {nt} -> {nc} meshes, '
          f'pallet boxes {nb} -> {npal} meshes, tape pieces {np_} -> {nz} meshes)')


if __name__ == '__main__':
    main()
