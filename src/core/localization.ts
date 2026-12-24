// What the robot THINKS its pose is. Built from simulated sensor ticks, never from the true pose directly.
import { Pose, V2, normS, rad, rng, rot } from './math';
import type { RobotProfile } from './robot';
import type { Motion } from './pedro/foresight';

export class Localizer {
  est: Pose; vel: V2 = { x: 0, y: 0 }; omega = 0;
  private prev: Pose; private rem = [0, 0, 0, 0]; private g; private t = 0; private lastJ = 0; private trueH: number; private estH0: number; private pvel: V2 = { x: 0, y: 0 };
  constructor(private r: RobotProfile, truth: Pose, start: Pose, seed: number) { this.prev = { ...truth }; this.est = { ...start, h: start.h + (r.loc.type === 'perfect' ? 0 : rad(r.loc.imuOffsetDeg)) }; this.g = rng(seed); this.trueH = 0; this.estH0 = this.est.h; }
  private ticks(i: number, inches: number, perInch: number) { if (!perInch) return inches; const v = inches * perInch + this.rem[i], n = Math.trunc(v); this.rem[i] = v - n; return n / perInch; }
  /** wheelTravel: surface travel of each drive wheel since the last call, inches (includes slip) */
  update(truth: Pose, wheelTravel: number[], dt: number) {
    const l = this.r.loc, dh = normS(truth.h - this.prev.h), d = rot({ x: truth.x - this.prev.x, y: truth.y - this.prev.y }, -(this.prev.h + dh / 2)); this.prev = { ...truth }; this.t += dt; this.trueH += dh;
    let dx = d.x, dy = d.y, eh = dh;
    if (l.type !== 'perfect') {
      const k = 1 + l.scaleErrorPct / 100, per = l.podTicks / (Math.PI * l.podDiameter), e = l.offsetErrorIn, sg = l.podReversed ? -1 : 1;
      if (l.type === 'motorEncoders') {
        const w = this.r.wheels, q = w.map((x, i) => { const m = this.r.motors.find((y) => y.id === x.motorId)!; return this.ticks(i, wheelTravel[i] * k, (m.ticksPerRev * x.externalRatio) / (Math.PI * x.diameter)); });
        const lev = w.reduce((s, x) => s + Math.abs(x.x) * (this.r.drive === 'tank' ? 0 : 1) + Math.abs(x.y), 0) / 4, c = this.r.drive === 'xdrive' ? Math.SQRT1_2 : 1;
        dx = ((q[0] + q[1] + q[2] + q[3]) / 4) / c; dy = this.r.drive === 'tank' ? 0 : ((-q[0] + q[1] + q[2] - q[3]) / 4) / c; eh = ((-q[0] + q[1] - q[2] + q[3]) / 4) / (lev * c);
      } else if (l.type === 'threeWheel') {
        const h = l.podTrack / 2, L = sg * this.ticks(0, sg * (d.x - (h + e) * dh) * k, per), R = sg * this.ticks(1, sg * (d.x + (h + e) * dh) * k, per), P = this.ticks(2, (d.y + (l.perpOffset + e) * dh) * k, per);
        eh = (R - L) / l.podTrack; dx = (L + R) / 2; dy = P - l.perpOffset * eh;
      } else {
        const F = sg * this.ticks(0, sg * (d.x - (l.parallelOffset + e) * dh) * k, per), P = this.ticks(1, (d.y + (l.perpOffset + e) * dh) * k, per);
        const j = rad(l.headingNoiseDeg) * this.g.gauss(); const h = this.estH0 + this.trueH + rad(l.headingDriftDegPerMin) * (this.t / 60) + j; eh = h - this.est.h; this.lastJ = j;
        dx = F + l.parallelOffset * eh; dy = P - l.perpOffset * eh;
      }
      if (l.positionNoise) { const s = l.positionNoise * Math.sqrt(Math.hypot(dx, dy) / 100); dx += s * this.g.gauss(); dy += s * this.g.gauss(); }
    }
    const f = rot({ x: dx, y: dy }, this.est.h + eh / 2); this.est = { x: this.est.x + f.x, y: this.est.y + f.y, h: this.est.h + eh };
    const a = l.type === 'perfect' ? 1 : Math.min(1, dt / 0.01); this.pvel = { x: this.pvel.x + a * (f.x / dt - this.pvel.x), y: this.pvel.y + a * (f.y / dt - this.pvel.y) }; this.vel = this.pvel; this.omega += a * (eh / dt - this.omega);
  }
  motion(): Motion { return { pose: { ...this.est }, vel: { ...this.vel }, omega: this.omega }; }
}
