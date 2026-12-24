// Port of Foresight, ForesightPowerAllocator, Follower and Mecanum power mixing from Pedro Pathing 3.0.1
// (BSD-3-Clause, (c) 2026 Pedro Pathing). Time comes from the simulator clock instead of System.nanoTime().
import { Pose, V2, add, clamp, dot, len, mul, normS, rot, sub, theta } from '../math';
import { Curve, remaining } from './curves';

export type ForesightConstants = {
  forwardKp: number; forwardKpSecondary: number; strafeKp: number; strafeKpSecondary: number; piecewiseThreshold: number;
  headingKp: number; headingKs: number; coastKv: number; brakeKv: number;
  headingBrake: [number, number]; linearBrake: [number, number]; quadraticBrake: [number, number];
  maxForwardVelocity: number; maxStrafeVelocity: number; naturalForwardDecel: number; naturalStrafeDecel: number;
  maxPathSpeed: number | null; maxVelocityConstraint: number | null; maxAccelerationConstraint: number | null; maxDecelerationConstraint: number | null; maxDecelerationScale: number | null;
  coastDownToVelocity: number; brakeAggression: number; maxBrakingPower: number; headingDriveRatio: number;
  headingTolerance: number; translationalTolerance: number; cosineScale: boolean; brakeAtEnd: boolean; pathSkip: boolean; holdEnd: boolean;
  holdTranslationalScale: number; holdHeadingScale: number; minCorrection: number;
  tConstraint: number; headingConstraint: number; translationalConstraint: number; velocityConstraint: number; timeoutMs: number; powerThreshold: number;
};
/** The library's own default values. Tuned values have no defaults in Pedro and must come from the team. */
export const PEDRO_DEFAULTS = {
  headingKs: 0, maxPathSpeed: null, maxVelocityConstraint: null, maxAccelerationConstraint: null, maxDecelerationConstraint: null, maxDecelerationScale: null,
  coastDownToVelocity: 0, brakeAggression: 1, maxBrakingPower: 0.2, headingDriveRatio: 0.5, headingTolerance: (11.25 * Math.PI) / 180, translationalTolerance: 2.5,
  cosineScale: false, brakeAtEnd: true, pathSkip: true, holdEnd: true, holdTranslationalScale: 0.45, holdHeadingScale: 0.35, minCorrection: 1e-3,
  tConstraint: 0.025, headingConstraint: 0.007, translationalConstraint: 0.1, velocityConstraint: 0.1, timeoutMs: 100, powerThreshold: 0.01, piecewiseThreshold: 2.5,
};
export type Motion = { pose: Pose; vel: V2; omega: number }; // field-frame velocity, in/s and rad/s
export type Powers = { f: number; s: number; t: number };
export type Seg = { curve: Curve; heading: (t: number) => number; maxPathSpeed: number | null };
const ZERO: Powers = { f: 0, s: 0, t: 0 };

export const mixWheels = (p: Powers) => [p.f - p.s - p.t, p.f + p.s + p.t, p.f + p.s - p.t, p.f - p.s + p.t]; // FL FR BL BR
function maxScaling(cur: Powers, d: Powers) {
  let l = 1; const a = mixWheels(cur), b = mixWheels(d);
  for (let i = 0; i < 4; i++) { if (Math.abs(b[i]) < 1e-9) continue; const t1 = (1 - a[i]) / b[i], t2 = (-1 - a[i]) / b[i]; if (t1 >= 0 && t1 < l) l = t1; if (t2 >= 0 && t2 < l) l = t2; }
  return clamp(l, 0, 1);
}
const interpVel = (x: number, y: number, th: number) => 1 / (Math.abs(Math.cos(th)) / x + Math.abs(Math.sin(th)) / y);
const interpAcc = (x: number, y: number, th: number) => 1 / (Math.abs(Math.cos(th)) ** 3 / x + Math.abs(Math.sin(th)) ** 3 / y);
const brakeClamp = (p: number, v: number, m: number) => (v * p >= 0 ? p : Math.sign(p) * Math.min(Math.abs(p), m));
const cosScale = (e: number, r: number) => Math.cos(Math.min((Math.abs(e) * (Math.PI / 2)) / r, Math.PI / 2));
const turnDir = (e: number) => (e >= 0 && e <= Math.PI ? 1 : -1);
const proj = (a: V2, b: V2) => mul(b, dot(a, b) / dot(b, b));

export class PedroFollower {
  mode: 'IDLE' | 'FOLLOW' | 'HOLD' | 'MANUAL' = 'IDLE';
  busy = false; segs: Seg[] = []; index = 0; targetVelocity = 0; closestT = 0; target: Pose | null = null; braking = false;
  private pT = 0; private cT = 0; private resetTimer = true; private timer = 0; private now = 0;
  private hold: Pose | null = null; private endPose: Pose | null = null; private useScaling = true; private manualP: Powers = ZERO;
  constructor(public c: ForesightConstants) {}
  private reset() { this.timer = this.now; this.resetTimer = true; this.busy = true; this.closestT = this.pT = this.cT = 0; this.braking = false; }
  follow(segs: Seg[], now: number) { this.now = now; this.mode = 'FOLLOW'; this.segs = segs; this.index = 0; const l = segs[segs.length - 1], e = l.curve.get(1); this.endPose = { ...e, h: l.heading(1) }; this.reset(); }
  holdPose(p: Pose, scaling = false) { this.mode = 'HOLD'; this.hold = p; this.useScaling = scaling; this.segs = []; }
  manual(p: Powers) { this.mode = 'MANUAL'; this.manualP = p; this.segs = []; }
  stop() { this.mode = 'IDLE'; this.segs = []; }
  /** one Follower.update() */
  update(m: Motion, now: number, dt: number): Powers {
    this.now = now;
    switch (this.mode) {
      case 'FOLLOW':
        if (this.index >= this.segs.length) { if (this.c.holdEnd) this.holdPose(this.endPose!); else this.stop(); return this.last; }
        return (this.last = this.path(m, dt));
      case 'HOLD': return (this.last = this.holdCalc(m));
      case 'MANUAL': return (this.last = this.manualP);
      default: return (this.last = ZERO);
    }
  }
  private last: Powers = ZERO;
  private displacement(m: Motion, coast: boolean): Pose {
    const c = this.c, tw = rot(m.vel, -m.pose.h), w = m.omega;
    const f = (v: number, l: number, q: number, n: number) => (coast ? (v * Math.abs(v)) / 2 / n : v * Math.abs(v) * q + v * l);
    const bx = f(tw.x, c.linearBrake[0], c.quadraticBrake[0], c.naturalForwardDecel), by = f(tw.y, c.linearBrake[1], c.quadraticBrake[1], c.naturalStrafeDecel);
    const th = w * Math.abs(w) * c.headingBrake[1] + w * c.headingBrake[0];
    const s = Math.sin(th), k = Math.cos(th);
    const local = Math.abs(th) < 1e-9 ? { x: bx, y: by } : { x: (s * bx - (1 - k) * by) / th, y: ((1 - k) * bx + s * by) / th };
    return { ...rot(local, m.pose.h), h: th };
  }
  private brakeVelocity(d: number, tan: V2, h: number) {
    const c = this.c, b = rot(tan, -h), x = Math.abs(b.x), y = Math.abs(b.y);
    const k1 = c.quadraticBrake[0] * x ** 3 + c.quadraticBrake[1] * y ** 3, k2 = c.linearBrake[0] * x * x + c.linearBrake[1] * y * y, k3 = -Math.abs(d) / c.brakeAggression;
    const q = -0.5 * (k2 + Math.sqrt(k2 * k2 - 4 * k1 * k3)); // k2 >= 0 so copySign is +
    return Math.max(q / k1, k3 / q) * Math.sign(d) || 0;
  }
  private kp(e: number, near: number, far: number) { return (Math.abs(e) >= this.c.piecewiseThreshold ? far : near) * e; }
  private translational(pos: V2, h: number, target: V2, normal: V2): [number, V2] {
    const nn = dot(normal, normal); if (nn === 0) return [0, { x: 0, y: 0 }];
    const d = proj(sub(target, pos), normal), e = len(d); if (e < this.c.minCorrection) return [0, { x: 0, y: 0 }];
    const b = rot(d, -h), c = this.c;
    return [e, rot(proj({ x: this.kp(b.x, c.forwardKpSecondary, c.forwardKp), y: this.kp(b.y, c.strafeKpSecondary, c.strafeKp) }, b), h)];
  }
  private path(m: Motion, dt: number): Powers {
    const c = this.c, seg = this.segs[this.index], curve = seg.curve;
    this.closestT = curve.closest(m.pose, this.closestT);
    if (this.closestT >= 1 - c.tConstraint) { const more = this.segs.length - this.index > 1; this.index++; this.reset(); return more ? this.path(m, dt) : ZERO; }
    const targetH = seg.heading(this.closestT), cp = curve.get(this.closestT); this.target = { ...cp, h: targetH };
    const tangent = curve.tangent(this.closestT), tangential = dot(m.vel, tangent);
    const bd = this.displacement(m, false), pp: Pose = { x: m.pose.x + bd.x, y: m.pose.y + bd.y, h: m.pose.h + bd.h };
    this.pT = curve.closest(pp, this.pT);
    const pTan = curve.tangent(this.pT), pPos = curve.get(this.pT), pN = { x: -pTan.y, y: pTan.x };
    let rem = remaining(curve, this.pT); if (rem <= 0.01) rem = dot(pTan, sub(pPos, pp));
    const angle = theta(pTan) - pp.h, vb = this.brakeVelocity(rem, pTan, pp.h);
    this.braking = vb <= 0 || rem <= 0;
    if (this.braking && this.segs.length - this.index > 1 && c.pathSkip) { this.index++; this.reset(); return this.path(m, dt); }
    const he = normS(seg.heading(this.pT) - pp.h), che = normS(targetH - m.pose.h);
    const total = c.headingKp * he; let fb = c.headingKp * che, ff: number;
    if (Math.abs(total) <= 1e-3) { fb = 0; ff = 0; } else if (total * fb < 0) { ff = total; fb = 0; } else if (Math.abs(fb) >= Math.abs(total)) { ff = 0; fb = total; } else ff = total - fb;
    ff += c.headingKs * turnDir(he);
    let drive = mul(pTan, this.drive(this.braking && c.brakeAtEnd, vb, dt, angle, tangential, m, seg));
    const [te, trans] = this.translational(pp, pp.h, pPos, pN);
    if (this.pT <= c.tConstraint) {
      const ds = dot(sub(curve.get(0), pp), tangent);
      if (ds > 1 && te > c.translationalTolerance && c.cosineScale) drive = mul(drive, ds / te);
      if (Math.abs(he) > c.headingTolerance && c.cosineScale) drive = mul(drive, cosScale(he, c.headingTolerance));
    } else if ((Math.abs(he) > 2 * c.headingTolerance || te > 2 * c.translationalTolerance) && c.cosineScale) drive = mul(drive, cosScale(te, c.translationalTolerance) * cosScale(he, c.headingTolerance));
    return this.allocate(m, ff, trans, drive, fb, te, he);
  }
  private drive(brake: boolean, profiled: number, dt: number, th: number, tv: number, m: Motion, seg: Seg) {
    const c = this.c, maxV = interpVel(c.maxForwardVelocity, c.maxStrafeVelocity, th);
    this.targetVelocity = Math.min(profiled, maxV);
    if (brake) return c.brakeKv * this.targetVelocity;
    const acc = c.maxAccelerationConstraint ?? Infinity; let decel = c.maxDecelerationConstraint ?? Infinity;
    if (c.maxDecelerationScale != null) decel = Math.min(c.maxDecelerationScale * interpAcc(c.naturalForwardDecel, c.naturalStrafeDecel, th), acc);
    let tvel = maxV; const mps = seg.maxPathSpeed ?? c.maxPathSpeed;
    if (mps != null) tvel = Math.min(tvel, mps * maxV); // a FRACTION of top speed in Pedro 3.0.1, not in/s
    if (c.maxVelocityConstraint != null) tvel = Math.min(tvel, c.maxVelocityConstraint);
    if (acc !== Infinity) tvel = Math.min(tvel, tv + acc * dt);
    let ffv = tvel;
    if (decel !== Infinity) {
      const d = this.displacement(m, true), p = add(m.pose, d), t = seg.curve.closest(p, this.cT); let r = remaining(seg.curve, t);
      if (r <= 0.01) r = dot(seg.curve.tangent(t), sub(seg.curve.get(t), p));
      const disc = c.coastDownToVelocity ** 2 + 2 * decel * r, ex2 = -2 * interpAcc(c.naturalForwardDecel, c.naturalStrafeDecel, th) * r;
      const need = Math.max(0, c.coastDownToVelocity - Math.sign(ex2) * Math.sqrt(Math.abs(ex2)));
      tvel = Math.min(tvel, Math.sqrt(Math.abs(disc)) * Math.sign(disc)); ffv = Math.min(ffv, need);
    }
    if (tvel >= maxV) { this.targetVelocity = maxV; return 1; }
    this.targetVelocity = tvel; return Math.max(c.coastKv * ffv, 0);
  }
  private toPowers(v: V2, m: Motion, t: number): Powers {
    const b = rot(v, -m.pose.h), tw = rot(m.vel, -m.pose.h), k = this.c.maxBrakingPower;
    return { f: brakeClamp(b.x, tw.x, k), s: brakeClamp(b.y, tw.y, k), t };
  }
  private allocate(m: Motion, ff: number, trans: V2, drive: V2, fb: number, te: number, he: number): Powers {
    const c = this.c, tp = Math.abs(te) > c.translationalTolerance, hp = Math.abs(he) > c.headingTolerance;
    ff += fb * c.headingDriveRatio; fb *= 1 - c.headingDriveRatio;
    const order: (V2 | number)[] = tp && hp ? [ff, trans, fb, drive] : hp ? [ff, fb, trans, drive] : [ff, trans, drive, fb];
    let path = { x: 0, y: 0 }, h = 0;
    for (const v of order) {
      const cur = this.toPowers(path, m, h);
      if (typeof v === 'number') h += v * maxScaling(cur, this.toPowers({ x: 0, y: 0 }, m, v));
      else path = add(path, mul(v, maxScaling(cur, this.toPowers(v, m, 0))));
    }
    return this.toPowers(path, m, h);
  }
  private holdCalc(m: Motion): Powers {
    const c = this.c, g = this.hold!; this.closestT = 1; this.braking = false; this.target = g;
    if (this.resetTimer) { this.timer = this.now; this.resetTimer = false; }
    const bd = this.displacement(m, false), pp: Pose = { x: m.pose.x + bd.x, y: m.pose.y + bd.y, h: m.pose.h + bd.h };
    const e = normS(g.h - pp.h); let hc = c.headingKp * e + c.headingKs * turnDir(e);
    const he = normS(g.h - m.pose.h), d = sub(g, pp), l = len(d); let trans = { x: 0, y: 0 }, tv = 0;
    if (l >= 1e-3) { const t = mul(d, 1 / l); tv = dot(t, m.vel); trans = this.translational(pp, pp.h, g, t)[1]; }
    const te = len(sub(g, m.pose));
    if ((this.busy && !this.resetTimer && (this.now - this.timer) * 1000 > c.timeoutMs) || (Math.abs(he) < c.headingConstraint && te < c.translationalConstraint && Math.abs(tv) < c.velocityConstraint)) this.busy = false;
    if (this.useScaling) { trans = mul(trans, c.holdTranslationalScale); hc *= c.holdHeadingScale; }
    return this.toPowers(trans, m, hc);
  }
}
