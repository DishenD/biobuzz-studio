// Port of com.pedropathing.paths.curves (Pedro Pathing 3.0.1, BSD-3-Clause, (c) 2026 Pedro Pathing).
import { V2, add, clamp, dist, dot, len, mul, sub } from '../math';

export interface Curve {
  readonly points: V2[];
  length(): number;
  get(t: number): V2;
  derivative(t: number): V2;
  tangent(t: number): V2;
  curvature(t: number): number;
  closest(p: V2, guess: number): number;
  completion(t: number): number; // arc-length fraction at parameter t
  parameter(c: number): number;  // parameter at arc-length fraction c
}
export const remaining = (c: Curve, t: number) => (1 - c.completion(t)) * c.length();

export class Line implements Curve {
  readonly points: V2[]; private d: V2; private l: number;
  constructor(a: V2, b: V2) { this.points = [a, b]; this.d = sub(b, a); this.l = len(this.d); if (this.l === 0) throw new Error('Line cannot have zero length'); }
  length() { return this.l; }
  get(t: number) { return add(this.points[0], mul(this.d, t)); }
  derivative() { return this.d; }
  tangent() { return mul(this.d, 1 / this.l); }
  curvature() { return 0; }
  closest(p: V2) { return clamp(dot(this.d, sub(p, this.points[0])) / (this.l * this.l), 0, 1); }
  completion(t: number) { return t; }
  parameter(c: number) { return c; }
}

export class Bezier implements Curve {
  readonly points: V2[]; private ts = [0]; private ss = [0]; private l: number; private d1: V2[]; private d2: V2[];
  constructor(points: V2[]) {
    if (points.length < 3) throw new Error('Too few control points');
    this.points = points;
    const diff = (p: V2[]) => p.slice(1).map((q, i) => mul(sub(q, p[i]), p.length - 1));
    this.d1 = diff(points); this.d2 = diff(this.d1);
    this.subdivide(0, 1, this.get(0), this.get(1), 0);
    this.l = this.ss[this.ss.length - 1];
  }
  private static cast(p: V2[], t: number): V2 { let q = p; while (q.length > 1) q = q.slice(1).map((b, i) => ({ x: q[i].x + (b.x - q[i].x) * t, y: q[i].y + (b.y - q[i].y) * t })); return q[0]; }
  private subdivide(a: number, b: number, pa: V2, pb: V2, depth: number) {
    const m = (a + b) / 2, pm = this.get(m), l1 = dist(pa, pm), l2 = dist(pm, pb);
    if (Math.abs(l1 + l2 - dist(pa, pb)) < 1e-5 || depth >= 15) { const s = this.ss[this.ss.length - 1]; this.ts.push(m, b); this.ss.push(s + l1, s + l1 + l2); return; }
    this.subdivide(a, m, pa, pm, depth + 1); this.subdivide(m, b, pm, pb, depth + 1);
  }
  private static interp(xs: number[], ys: number[], x: number) {
    if (x <= xs[0]) return ys[0]; const n = xs.length - 1; if (x >= xs[n]) return ys[n];
    let lo = 0, hi = n; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (xs[m] <= x) lo = m; else hi = m; }
    const w = xs[hi] - xs[lo]; return w === 0 ? ys[lo] : ys[lo] + ((ys[hi] - ys[lo]) * (x - xs[lo])) / w;
  }
  length() { return this.l; }
  get(t: number) { return Bezier.cast(this.points, t); }
  derivative(t: number) { return Bezier.cast(this.d1, t); }
  tangent(t: number) { const d = this.derivative(t), l = len(d); return l < 1e-12 ? { x: 0, y: 0 } : mul(d, 1 / l); }
  curvature(t: number) { const a = this.derivative(t), b = Bezier.cast(this.d2, t), m = len(a); return m < 1e-9 ? 0 : (a.x * b.y - a.y * b.x) / m ** 3; }
  closest(p: V2, guess: number) {
    let best = 0, bd = 1e9;
    for (const t of [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1, guess]) { const q = this.get(t), d = (q.x - p.x) ** 2 + (q.y - p.y) ** 2; if (d < bd) { bd = d; best = t; } }
    let t = best;
    for (let i = 0; i < 10; i++) {
      const last = this.get(t), a = this.derivative(t), b = Bezier.cast(this.d2, t), dx = last.x - p.x, dy = last.y - p.y;
      t = clamp(t - (2 * (dx * a.x + dy * a.y)) / (2 * (dx * b.x + dy * b.y + a.x * a.x + a.y * a.y) + 1e-9), 0, 1);
      if (dist(this.get(t), last) < 0.1) break;
    }
    return t;
  }
  completion(t: number) { return this.l === 0 ? 0 : clamp(Bezier.interp(this.ts, this.ss, t) / this.l, 0, 1); }
  parameter(c: number) { return Bezier.interp(this.ss, this.ts, c * this.l); }
}

/** Pedro's Paths.through(): the Bezier that passes through every point at evenly spaced t. */
export function through(points: V2[]): Curve {
  const n = points.length; if (n === 2) return new Line(points[0], points[1]);
  const A: number[][] = points.map((p, i) => { const t = i / (n - 1), row: number[] = []; for (let k = 0; k < n; k++) { let c = 1; for (let j = 1; j <= k; j++) c = (c * (n - 1 - k + j)) / j; row.push(c * t ** k * (1 - t) ** (n - 1 - k)); } return [...row, p.x, p.y]; });
  for (let c = 0; c < n; c++) { let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r; [A[c], A[p]] = [A[p], A[c]];
    for (let r = 0; r < n; r++) if (r !== c) { const f = A[r][c] / A[c][c]; for (let k = c; k < n + 2; k++) A[r][k] -= f * A[c][k]; } }
  return new Bezier(A.map((r, i) => ({ x: r[n] / r[i], y: r[n + 1] / r[i] })));
}
export const makeCurve = (pts: V2[]): Curve => (pts.length === 2 ? new Line(pts[0], pts[1]) : new Bezier(pts));
