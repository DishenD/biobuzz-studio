"""Builds public/field/field.json from the official FIRST field CAD.

Everything here is measured from CAD vertices. Nothing is typed in by hand except
names, categories and the CAD -> field transform, which is written to the file.
  field x = 72 + cadX      field y = 72 - cadZ      height = cadY   (inches)
"""
import json, hashlib, re, sys
import numpy as np, trimesh
SRC, STEP, OUT = sys.argv[1:4]
K = 39.37007874015748
s = trimesh.load(SRC); g = s.graph; ch = g.transforms.children
def leaves(n):
    out = [n] if n in g.nodes_geometry else []
    for c in ch.get(n, []): out += leaves(c)
    return out
def world(l):
    T, gn = g[l]; m = s.geometry[gn]
    v = trimesh.transform_points(m.vertices, T) * K
    return np.c_[72 + v[:, 0], 72 - v[:, 2], v[:, 1]], m.faces
def hull(p):
    p = sorted(set(map(tuple, np.round(p, 3))))
    if len(p) < 3: return None
    def half(q):
        o = []
        for a in q:
            while len(o) > 1 and (o[-1][0]-o[-2][0])*(a[1]-o[-2][1])-(o[-1][1]-o[-2][1])*(a[0]-o[-2][0]) <= 1e-9: o.pop()
            o.append(a)
        return o[:-1]
    h = half(p) + half(p[::-1])
    return h if len(h) >= 3 else None
def band_points(v, f, z0, z1):
    """points of the mesh inside z0..z1, including edges cut by the two planes"""
    pts = [v[(v[:, 2] >= z0) & (v[:, 2] <= z1)][:, :2]]
    e = np.unique(np.sort(np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1), axis=0)
    a, b = v[e[:, 0]], v[e[:, 1]]
    for z in (z0, z1):
        m = (a[:, 2] - z) * (b[:, 2] - z) < 0
        t = (z - a[m, 2]) / (b[m, 2] - a[m, 2])
        pts.append(a[m, :2] + t[:, None] * (b[m, :2] - a[m, :2]))
    return np.vstack(pts)
BAND, TOP, MIN_TOP = 2.0, 48.0, 0.5   # collision is built up to 48 in; parts lower than 0.5 in can be driven over
def colliders(n):
    out = []
    for l in leaves(n):
        v, f = world(l); lo, hi = v.min(0), v.max(0)
        if hi[2] < MIN_TOP or lo[2] > TOP: continue
        if max(hi - lo) < 1.0: continue            # screws, nuts, rivets: always buried in a bigger part
        z = max(lo[2], 0.0)
        slanted = (hi[2] - lo[2]) > 6 and min(hi[0]-lo[0], hi[1]-lo[1]) > 6
        step = BAND if slanted else 1e9
        while z < min(hi[2], TOP) - 1e-6:
            z1 = min(z + step, hi[2], TOP); h = hull(band_points(v, f, z, z1))
            if h: out.append(dict(part=re.sub(r'_\d+$', '', str(l)), zMin=round(float(z), 3), zMax=round(float(z1), 3), polygon=[[round(float(a), 3), round(float(b), 3)] for a, b in h]))
            z = z1
    return out
root = [n for n in g.nodes if str(n).startswith('am-5850')][0]
comps, count = [], {}
def bounds(n):
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for l in leaves(n):
        v, _ = world(l); lo, hi = np.minimum(lo, v.min(0)), np.maximum(hi, v.max(0))
    return lo, hi
def category(n):
    for k, c in [('Red Hive', 'hive'), ('Blue Hive', 'hive'), ('Frame', 'hive-frame'), ('Flower Assembly', 'flower'), ('Perimeter', 'perimeter'), ('Soft Tiles', 'tiles'), ('Pollen', 'pollen'), ('Nectar', 'nectar'), ('Gaffer', 'tape'), ('Fastener', 'fastener'), ('Tray', 'tray')]:
        if k in n: return c
    return 'other'
def label(n, c, lo, hi):
    cx, cy = (lo[0]+hi[0])/2, (lo[1]+hi[1])/2
    if c == 'hive': return 'RED HIVE' if 'Red' in n else 'BLUE HIVE'
    if c == 'hive-frame': return 'HIVE frame (legs, foot bars, axle, panels)'
    if c == 'flower':
        side = 'red alliance wall' if cx < 20 else 'blue alliance wall' if cx > 124 else 'audience wall' if cy < 20 else 'scoring wall'
        return f'FLOWER ({side})'
    if c == 'perimeter': return 'Perimeter walls and supports'
    if c == 'tiles': return 'Foam floor tiles'
    return re.sub(r'(<\d+>|_\d+)$', '', n).strip()
for n in ch[root]:
    n = str(n); c = category(n); lo, hi = bounds(n)
    count[c] = count.get(c, 0) + 1
    comps.append(dict(id=f'{c}-{count[c]}', cadNode=n, name=label(n, c, lo, hi), category=c,
        size=[round(float(x), 3) for x in hi - lo], center=[round(float(x), 3) for x in (lo + hi) / 2],
        min=[round(float(x), 3) for x in lo], max=[round(float(x), 3) for x in hi], rotationDeg=0,
        orientation='placed by the CAD assembly', parts=len(leaves(n)),
        source='Extracted from official CAD', status='verified-cad',
        colliders=colliders(n) if c in ('hive', 'hive-frame', 'flower', 'perimeter') else []))
# zones are the areas enclosed by the official tape
def tape(color, inches): return [c for c in comps if c['category'] == 'tape' and color in c['cadNode'] and inches in c['cadNode']]
for color in ('Red', 'Blue'):
    for nm, ids in (('GARDEN', tape(color, ' 22.69in')), ('LOADING ZONE', [c for c in tape(color, ' 11in') + tape(color, ' 20.69in')]), ('ALLIANCE AREA', tape(color, ' 54in') + tape(color, ' 94.82in'))):
        lo = np.min([c['min'] for c in ids], 0); hi = np.max([c['max'] for c in ids], 0)
        comps.append(dict(id=f'zone-{color.lower()}-{nm.lower().replace(" ", "-")}', cadNode=None, name=f'{color.upper()} {nm}', category='zone', size=[round(float(x), 3) for x in hi-lo], center=[round(float(x), 3) for x in (lo+hi)/2],
            min=[round(float(x), 3) for x in lo], max=[round(float(x), 3) for x in hi], rotationDeg=0, orientation='axis aligned', parts=len(ids), source='Outer edges of official CAD tape', status='verified-cad', colliders=[]))
tile = next(c for c in comps if c['category'] == 'tiles'); peri = next(c for c in comps if c['category'] == 'perimeter')
tn = [str(l) for l in leaves(next(n for n in ch[root] if 'Soft Tiles' in str(n))) if 'Soft Tiles' in str(l)]
tiles = []
for l in tn:
    v, _ = world(l); tiles.append([round(float(x), 3) for x in np.r_[v.min(0)[:2], v.max(0)[:2]]])
rails = [world(l)[0] for l in leaves(next(n for n in ch[root] if 'Perimeter' in str(n))) if 'Rail' in str(l)]
inner = dict(xMin=max(float(v[:, 0].max()) for v in rails if v[:, 0].max() < 20 ), xMax=min(float(v[:, 0].min()) for v in rails if v[:, 0].min() > 124),
             yMin=max(float(v[:, 1].max()) for v in rails if v[:, 1].max() < 20), yMax=min(float(v[:, 1].min()) for v in rails if v[:, 1].min() > 124))
inner = {k: round(v, 3) for k, v in inner.items()}
json.dump(dict(version=1, units='inches', cad=dict(name='FIRST FTC BIOBUZZ Field CAD (STEP)', url='https://ftc-resources.firstinspires.org/ftc/field/field-cad-step', sha256=hashlib.sha256(open(STEP, 'rb').read()).hexdigest()),
    transform='x = 72 + cadX, y = 72 - cadZ, height = cadY. (72, 72) is the centre of the field, the scale is 1:1.', innerWalls=inner, tiles=tiles, components=comps), open(OUT, 'w'), separators=(',', ':'))
print('components', len(comps), count, 'inner', inner, 'tiles', len(tiles)); print('colliders', sum(len(c['colliders']) for c in comps))
for c in comps:
    if c['colliders'] or c['category'] in ('zone', 'tiles', 'other'): print(c['id'], c['name'], c['size'], c['center'], len(c['colliders']))
for x in next(c for c in comps if c['category']=='flower')['colliders']: print('  ', x['part'][:40], x['zMin'], x['zMax'], len(x['polygon']))
