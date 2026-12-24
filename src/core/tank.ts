// Pedro Pathing 3.0.1 has no tank follower, so tank robots use this simple curve tracker. It is NOT Pedro.
import { Pose, clamp, dot, normS, rot, sub, theta } from './math';
import type { Motion, Powers, Seg } from './pedro/foresight';
import { remaining } from './pedro/curves';
export class TankFollower {
  busy = false; index = 0; target: Pose | null = null; targetVelocity = 0; closestT = 0; mode = 'IDLE'; private segs: Seg[] = []; private rev = false; private holdH: number | null = null; private holdAt: Pose | null = null;
  constructor(private vmax: number, private decel: number, private lever: number) {}
  follow(s: Seg[]) { this.segs = s; this.index = 0; this.busy = true; this.mode = 'FOLLOW'; this.closestT = 0; this.dir(); }
  private dir() { const g = this.segs[this.index]; if (g) this.rev = Math.abs(normS(g.heading(0) - theta(g.curve.tangent(0)))) > Math.PI / 2; }
  holdPose(p: Pose) { this.mode = 'HOLD'; this.holdH = p.h; this.holdAt = p; }
  update(m: Motion): Powers {
    if (this.mode === 'HOLD') { this.target = this.holdAt; return { f: 0, s: 0, t: clamp(3 * normS(this.holdH! - m.pose.h) - 0.2 * m.omega, -1, 1) }; }
    if (this.mode !== 'FOLLOW') return { f: 0, s: 0, t: 0 };
    const g = this.segs[this.index], c = g.curve; this.closestT = c.closest(m.pose, this.closestT); const rem = remaining(c, this.closestT), last = this.index === this.segs.length - 1;
    if (rem < (last ? 0.4 : 1.5)) { if (last) { this.busy = false; this.holdPose({ ...c.get(1), h: m.pose.h }); return { f: 0, s: 0, t: 0 }; } this.index++; this.closestT = 0; this.dir(); return this.update(m); }
    const p = c.get(this.closestT), tan = c.tangent(this.closestT), face = theta(tan) + (this.rev ? Math.PI : 0); this.target = { ...p, h: face };
    const e = rot(sub(p, m.pose), -theta(tan)), v = Math.min((g.maxPathSpeed ?? 1) * this.vmax, this.vmax, Math.sqrt(2 * 0.7 * this.decel * (last ? rem : rem + 20))); this.targetVelocity = v;
    const he = normS(face + clamp((this.rev ? -1 : 1) * e.y * 0.08, -0.8, 0.8) - m.pose.h), w = v * c.curvature(this.closestT) + 4 * he, now = dot(m.vel, tan);
    return { f: (this.rev ? -1 : 1) * clamp((v + 0.5 * (v - now)) / this.vmax, -1, 1) * Math.max(0.1, Math.cos(he)), s: 0, t: clamp(((w + 1.5 * (w - m.omega)) * this.lever) / this.vmax, -1, 1) };
  }
}
