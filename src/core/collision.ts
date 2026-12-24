import type { RobotProfile } from './robot';
import type { Pose, V2 } from './math';
import { dot, sub } from './math';
export type Status = 'verified-cad' | 'official-doc' | 'user' | 'estimated';
export type Collider = { part: string; zMin: number; zMax: number; polygon: [number, number][] };
export type Component = { id: string; cadNode: string | null; name: string; category: string; size: number[]; center: number[]; min: number[]; max: number[]; rotationDeg: number; orientation: string; parts: number; source: string; status: Status; colliders: Collider[] };
export type FieldData = { version: number; units: string; cad: { name: string; url: string; sha256: string }; transform: string; innerWalls: { xMin: number; xMax: number; yMin: number; yMax: number }; tiles: number[][]; components: Component[] };
export type Obstacle = { compId: string; name: string; part: string; zMin: number; zMax: number; pts: V2[]; box: [number, number, number, number] };
export type RobotBox = { x0: number; x1: number; y0: number; y1: number; height: number };

export function robotBoxes(r: RobotProfile): RobotBox[] {
  const [ox, oy] = r.bodyOffset, x0 = ox - r.length / 2, x1 = ox + r.length / 2, y0 = oy - r.width / 2, y1 = oy + r.width / 2, d = Math.min(Math.max(0, r.lowFrontDepth), r.length - 1);
  return d > 0 ? [{ x0, x1: x1 - d, y0, y1, height: r.height }, { x0: x1 - d, x1, y0, y1, height: Math.min(r.height, r.lowFrontHeight) }] : [{ x0, x1, y0, y1, height: r.height }];
}
export function boxCorners(b: RobotBox, p: Pose): V2[] { const c = Math.cos(p.h), s = Math.sin(p.h); return [[b.x1, b.y1], [b.x0, b.y1], [b.x0, b.y0], [b.x1, b.y0]].map(([x, y]) => ({ x: p.x + x * c - y * s, y: p.y + x * s + y * c })); }
export const footprint = (r: RobotProfile, p: Pose) => boxCorners({ x0: r.bodyOffset[0] - r.length / 2, x1: r.bodyOffset[0] + r.length / 2, y0: r.bodyOffset[1] - r.width / 2, y1: r.bodyOffset[1] + r.width / 2, height: r.height }, p);

export function buildObstacles(f: FieldData, custom: { id: string; name: string; x: number; y: number; w: number; d: number; h: number }[] = []): Obstacle[] {
  const out: Obstacle[] = []; const push = (compId: string, name: string, part: string, zMin: number, zMax: number, pts: V2[]) => { const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y); out.push({ compId, name, part, zMin, zMax, pts, box: [Math.min(...xs), Math.min(...ys), Math.max(...xs), Math.max(...ys)] }); };
  for (const c of f.components) for (const k of c.colliders) push(c.id, c.name, k.part, k.zMin, k.zMax, k.polygon.map(([x, y]) => ({ x, y })));
  // solid ground behind the wall face, so a fast robot can never tunnel through 0.1 in of plastic
  const w = f.innerWalls, W = 12;
  for (const [n, x0, y0, x1, y1] of [['left', w.xMin - W, w.yMin - W, w.xMin, w.yMax + W], ['right', w.xMax, w.yMin - W, w.xMax + W, w.yMax + W], ['bottom', w.xMin, w.yMin - W, w.xMax, w.yMin], ['top', w.xMin, w.yMax, w.xMax, w.yMax + W]] as const) push('perimeter-1', 'Perimeter wall', `${n} wall face`, 0, 12.2, [{ x: x0, y: y0 }, { x: x1, y: y0 }, { x: x1, y: y1 }, { x: x0, y: y1 }]);
  for (const o of custom) push(o.id, o.name, 'custom obstacle', 0, o.h, [{ x: o.x - o.w / 2, y: o.y - o.d / 2 }, { x: o.x + o.w / 2, y: o.y - o.d / 2 }, { x: o.x + o.w / 2, y: o.y + o.d / 2 }, { x: o.x - o.w / 2, y: o.y + o.d / 2 }]);
  return out;
}
/** Signed distance between convex polygons: positive = gap, negative = overlap depth. */
export function polyDistance(a: V2[], b: V2[]): { d: number; at: V2 } {
  let sep = -Infinity, overlap = true;
  for (const [p, q] of [[a, b], [b, a]]) for (let i = 0; i < p.length; i++) {
    const u = p[i], v = p[(i + 1) % p.length], l = Math.hypot(v.x - u.x, v.y - u.y); if (l < 1e-9) continue;
    const n = { x: (v.y - u.y) / l, y: -(v.x - u.x) / l }; let m = Infinity; for (const w of q) m = Math.min(m, dot(n, sub(w, u)));
    if (m > 0) overlap = false; sep = Math.max(sep, m);
  }
  const mid = (p: V2[]) => ({ x: p.reduce((s, q) => s + q.x, 0) / p.length, y: p.reduce((s, q) => s + q.y, 0) / p.length });
  if (overlap) { const c = mid(b); let bp = a[0], bd = Infinity; for (const v of a) { const d = Math.hypot(v.x - c.x, v.y - c.y); if (d < bd) { bd = d; bp = v; } } return { d: sep, at: bp }; }
  let best = Infinity, at = a[0];
  for (const [p, q] of [[a, b], [b, a]]) for (const w of p) for (let i = 0; i < q.length; i++) { const u = q[i], v = q[(i + 1) % q.length], dx = v.x - u.x, dy = v.y - u.y, t = Math.max(0, Math.min(1, ((w.x - u.x) * dx + (w.y - u.y) * dy) / (dx * dx + dy * dy || 1e-12))), e = Math.hypot(w.x - u.x - t * dx, w.y - u.y - t * dy); if (e < best) { best = e; at = { x: u.x + t * dx, y: u.y + t * dy }; } }
  return { d: best, at };
}
export type Hit = { compId: string; name: string; part: string; d: number; at: V2 };
/** closest obstacle to the whole robot, looking at height as well as footprint */
export function nearest(r: RobotProfile, p: Pose, obs: Obstacle[], range = 6): Hit | null {
  let best: Hit | null = null;
  for (const b of robotBoxes(r)) { const c = boxCorners(b, p), xs = c.map((v) => v.x), ys = c.map((v) => v.y), x0 = Math.min(...xs) - range, x1 = Math.max(...xs) + range, y0 = Math.min(...ys) - range, y1 = Math.max(...ys) + range;
    for (const o of obs) { if (o.zMin >= b.height || o.box[0] > x1 || o.box[2] < x0 || o.box[1] > y1 || o.box[3] < y0) continue; const q = polyDistance(c, o.pts); if (q.d <= range && (!best || q.d < best.d)) best = { compId: o.compId, name: o.name, part: o.part, d: q.d, at: q.at }; } }
  return best;
}
