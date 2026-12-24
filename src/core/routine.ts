import type { V2 } from './math';
import { rad, deg } from './math';
import { Curve, makeCurve, through } from './pedro/curves';
import { Heading, headingAt } from './pedro/heading';
import type { Seg } from './pedro/foresight';

/** One curve, in the coordinates of the file it came from. */
export type PathSeg = { id: string; name: string; points: V2[]; viaThrough?: boolean; heading: Heading; maxPathSpeed: number | null; color?: string };
export type Step =
  | { id: string; kind: 'path'; name: string; segs: PathSeg[]; groupHeading?: Heading; timeout: number | null; minTime: number }
  | { id: string; kind: 'wait'; name: string; seconds: number }
  | { id: string; kind: 'turn'; name: string; headingDeg: number; toleranceDeg: number; timeout: number };
export type StartPose = { x: number; y: number; headingDeg: number };
export type Routine = { id: string; name: string; format: string; start: StartPose; steps: Step[]; warnings: string[]; notes: string[]; raw?: string; balls?: { x: number; y: number }[]; fileRobot?: { length: number; width: number; forward: number; strafe: number } };
/** Explicit, user-visible change from file coordinates to field coordinates. Identity by default. */
export type Transform = { dx: number; dy: number; rotateDeg: 0 | 90 | 180 | 270; mirror: 'none' | 'x' | 'y'; scale: number };
export const IDENTITY: Transform = { dx: 0, dy: 0, rotateDeg: 0, mirror: 'none', scale: 1 };
export const isIdentity = (t: Transform) => !t.dx && !t.dy && !t.rotateDeg && t.mirror === 'none' && t.scale === 1;
export const newId = () => Math.random().toString(36).slice(2, 10);

export function tPoint(t: Transform, p: V2): V2 {
  let x = (p.x - 72) * t.scale, y = (p.y - 72) * t.scale;
  if (t.mirror === 'x') x = -x; if (t.mirror === 'y') y = -y;
  const [c, s] = { 0: [1, 0], 90: [0, 1], 180: [-1, 0], 270: [0, -1] }[t.rotateDeg];
  return { x: x * c - y * s + 72 + t.dx, y: x * s + y * c + 72 + t.dy };
}
export const tHeading = (t: Transform, d: number) => { let h = d; if (t.mirror === 'x') h = 180 - h; if (t.mirror === 'y') h = -h; return h + t.rotateDeg; };
export function tRule(t: Transform, h: Heading): Heading {
  switch (h.type) {
    case 'constant': return { ...h, deg: tHeading(t, h.deg) };
    case 'linear': return { ...h, from: tHeading(t, h.from), to: tHeading(t, h.to) };
    case 'tangent': return h;
    case 'facing': return { ...h, point: tPoint(t, h.point) };
    case 'piecewise': return { ...h, parts: h.parts.map((p) => ({ ...p, heading: tRule(t, p.heading) })) };
  }
}
export function transformRoutine(r: Routine, t: Transform): Routine {
  const s = tPoint(t, r.start);
  return { ...r, start: { ...s, headingDeg: tHeading(t, r.start.headingDeg) }, steps: r.steps.map((st) => st.kind === 'path' ? { ...st, groupHeading: st.groupHeading && tRule(t, st.groupHeading), segs: st.segs.map((g) => ({ ...g, points: g.points.map((p) => tPoint(t, p)), heading: tRule(t, g.heading) })) } : st.kind === 'turn' ? { ...st, headingDeg: tHeading(t, st.headingDeg) } : st) };
}
const cache = new WeakMap<PathSeg, Curve>();
export function curveOf(s: PathSeg): Curve { let c = cache.get(s); if (!c) { c = s.viaThrough ? through(s.points) : makeCurve(s.points); cache.set(s, c); } return c; }
export function followerSegs(st: Extract<Step, { kind: 'path' }>): Seg[] {
  const cs = st.segs.map(curveOf), total = cs.reduce((a, c) => a + c.length(), 0); let at = 0;
  // a group heading runs over the whole group by distance, like Pedro's CompoundPath
  const group: Curve | null = st.groupHeading ? compound(cs, total) : null;
  return st.segs.map((s, i) => { const c = cs[i], a = at / total, r = c.length() / total; at += c.length();
    return { curve: c, maxPathSpeed: s.maxPathSpeed, heading: group ? (t: number) => headingAt(st.groupHeading!, group, Math.min(1, a + t * r)) : (t: number) => headingAt(s.heading, c, t) }; });
}
function compound(cs: Curve[], total: number): Curve {
  const loc = (t: number): [Curve, number] => { let d = t * total; for (const c of cs) { if (d <= c.length() || c === cs[cs.length - 1]) return [c, Math.min(1, d / c.length())]; d -= c.length(); } return [cs[0], 0]; };
  const via = <T,>(f: (c: Curve, t: number) => T) => (t: number) => { const [c, u] = loc(t); return f(c, u); };
  return { points: cs.flatMap((c) => c.points), length: () => total, get: via((c, t) => c.get(t)), derivative: via((c, t) => c.derivative(t)), tangent: via((c, t) => c.tangent(t)), curvature: via((c, t) => c.curvature(t)), closest: () => 0, completion: (t) => t, parameter: (c) => c };
}
export const startPose = (r: Routine) => ({ x: r.start.x, y: r.start.y, h: rad(r.start.headingDeg) });
/** evenly spaced poses on the planned path, used for drawing and for the check before a run */
export function samplePlan(r: Routine, spacing = 1) {
  const out: { x: number; y: number; h: number; step: number; seg: number; s: number }[] = [];
  r.steps.forEach((st, i) => { if (st.kind !== 'path') return;
    followerSegs(st).forEach((g, j) => { const n = Math.max(2, Math.ceil(g.curve.length() / spacing)); for (let k = 0; k <= n; k++) { const t = g.curve.parameter(k / n), p = g.curve.get(t); out.push({ ...p, h: g.heading(t), step: i, seg: j, s: k / n }); } }); });
  return out;
}
export const planLength = (r: Routine) => r.steps.reduce((a, s) => a + (s.kind === 'path' ? s.segs.reduce((b, g) => b + curveOf(g).length(), 0) : 0), 0);
export { deg };
