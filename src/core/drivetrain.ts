// Wheel-by-wheel drive model. SI units inside (m, N, kg), robot frame: +x front, +y left.
import type { RobotProfile } from './robot';
import { M_PER_IN } from './math';
const G = 9.80665;
export type WheelModel = { x: number; y: number; dx: number; dy: number; stallF: number; freeV: number; mu: number; stallA: number; r: number; ticks: number };
export type DriveModel = { wheels: WheelModel[]; mass: number; inertia: number; com: [number, number, number]; strafeEff: number; notes: string[]; predictedForward: number; predictedStrafe: number; tank: boolean; lever: number };
export type DriveState = { slip: boolean[]; wheelV: number[]; force: number[]; current: number; volts: number; power: number[]; ax: number; ay: number };
export const newDriveState = (r: RobotProfile): DriveState => ({ slip: [false, false, false, false], wheelV: [0, 0, 0, 0], force: [0, 0, 0, 0], current: 0, volts: r.batteryV, power: [0, 0, 0, 0], ax: 0, ay: 0 });

export function buildDrive(r: RobotProfile): DriveModel {
  const notes: string[] = [], mass = r.weightLb * 0.45359237, L = r.length * M_PER_IN, W = r.width * M_PER_IN;
  const inertia = ((mass * (L * L + W * W)) / 12) * r.inertiaScale;
  const wheels = r.wheels.map((w): WheelModel => {
    const m = r.motors.find((q) => q.id === w.motorId); if (!m) throw new Error(`${w.name}: motor "${w.motorId}" is not in this profile.`);
    const rad = (w.diameter / 2) * M_PER_IN, t = Math.tan((w.rollerDeg * Math.PI) / 180), x = r.drive === 'xdrive', k = Math.SQRT1_2 * Math.sign(w.rollerDeg || 1);
    const lim = r.maxCurrentA ? Math.min(1, r.maxCurrentA / m.stallA) : 1;
    return { x: w.x * M_PER_IN, y: w.y * M_PER_IN, dx: x ? Math.SQRT1_2 : 1, dy: x ? k : r.drive === 'tank' ? 0 : t, stallF: (m.stallNm * w.externalRatio * r.efficiency * lim) / rad, freeV: ((m.rpm / w.externalRatio / 60) * 2 * Math.PI * rad), mu: r.wheelFriction, stallA: m.stallA, r: rad, ticks: m.ticksPerRev * w.externalRatio };
  });
  const Fc = mass * r.coastDecelForward * M_PER_IN, Fs = mass * r.coastDecelStrafe * M_PER_IN;
  const terminal = (key: 'dx' | 'dy', drag: number, eff: number) => { let a = 0, b = 0; for (const w of wheels) { const j = Math.abs(w[key]); a += j * w.stallF * eff; b += (j * j * w.stallF * eff) / w.freeV; } return b === 0 ? 0 : Math.max(0, (a - drag) / b); };
  if (r.measuredForward) { // scale free speed so the model's top speed equals the measured one
    let a = 0; for (const w of wheels) a += w.dx * w.stallF; const v = r.measuredForward * M_PER_IN, frac = 1 - Fc / a;
    if (frac <= 0.05) notes.push('The motors are too weak for the measured top speed. Check motor, gear ratio, wheel size and weight.');
    else { const vf = (wheels[0].dx * v) / frac, was = wheels.reduce((s, w) => s + w.freeV, 0) / wheels.length, q = vf / was; if (q > 1.15 || q < 0.6) notes.push(`Measured forward speed needs wheels spinning at ${(q * 100).toFixed(0)}% of the motor's rated free speed. The motor or wheel choice is probably wrong.`); for (const w of wheels) w.freeV *= q; }
  }
  let strafeEff = 1;
  if (r.drive !== 'tank' && r.measuredStrafe) { let a = 0; const v = r.measuredStrafe * M_PER_IN; for (const w of wheels) { const j = Math.abs(w.dy); a += j * w.stallF * (1 - (j * v) / w.freeV); } strafeEff = a > 0 ? Fs / a : 1; if (strafeEff > 1 || a <= 0) { notes.push('The measured strafe speed is faster than this motor setup allows, so it was limited.'); strafeEff = 1; } strafeEff = Math.max(0.05, strafeEff); }
  const lever = wheels.reduce((s, w) => s + Math.abs(w.x * w.dy - w.y * w.dx), 0) / wheels.length;
  return { wheels, mass, inertia, com: r.com.map((c) => c * M_PER_IN) as [number, number, number], strafeEff, notes, predictedForward: terminal('dx', Fc, 1) / M_PER_IN, predictedStrafe: r.drive === 'tank' ? 0 : terminal('dy', Fs, strafeEff) / M_PER_IN, tank: r.drive === 'tank', lever };
}
/** Net wheel + friction force on the robot for one physics step. v is the velocity of the centre of mass in the robot frame. */
export function driveForces(m: DriveModel, r: RobotProfile, st: DriveState, vx: number, vy: number, w: number, dt: number, brakeAtZero: boolean): { fx: number; fy: number; tz: number } {
  let fx = 0, fy = 0, tz = 0, amps = 0; const [cx, cy, ch] = m.com, n = m.wheels.length;
  const xs = m.wheels.map((q) => q.x), ys = m.wheels.map((q) => q.y), wb = Math.max(...xs) - Math.min(...xs) || 1, tr = Math.max(...ys) - Math.min(...ys) || 1, mx = (Math.max(...xs) + Math.min(...xs)) / 2, my = (Math.max(...ys) + Math.min(...ys)) / 2;
  st.volts = Math.max(0, r.batteryV - r.batteryR * st.current);
  m.wheels.forEach((q, i) => {
    // weight on this wheel: where the centre of mass sits, plus tipping from the last acceleration
    const share = (4 / n) * (0.5 + (Math.sign(q.x - mx) * (cx - mx - (ch * st.ax) / G)) / wb) * (0.5 + (Math.sign(q.y - my) * (cy - my - (ch * st.ay) / G)) / tr);
    const N = m.mass * G * Math.max(0, share), wx = vx - w * (q.y - cy), wy = vy + w * (q.x - cx), u = q.dx * wx + q.dy * wy, p = st.power[i];
    let f = Math.abs(p) < 1e-6 && !brakeAtZero ? 0 : q.stallF * ((p * st.volts) / 12 - u / q.freeV);
    const cap = (q.mu * N) / (m.tank ? 1 : Math.hypot(q.dx, q.dy)), want = f; f = Math.max(-cap, Math.min(cap, f));
    st.slip[i] = Math.abs(want) > cap; st.wheelV[i] = u + ((want - f) / q.stallF) * q.freeV; st.force[i] = f;
    amps += Math.max(0, Math.sign(p) * (f / q.stallF)) * Math.abs(p) * q.stallA;
    const gx = q.dx * f, gy = q.dy * f * m.strafeEff + (m.tank ? -q.mu * r.tankScrub * N * Math.tanh(wy / 0.05) : 0);
    fx += gx; fy += gy; tz += (q.x - cx) * q.dy * f - (q.y - cy) * gx + (m.tank ? (q.x - cx) * gy : 0);
  });
  st.current = amps;
  // optional limits entered by the user
  const sp = Math.hypot(vx, vy), F = Math.hypot(fx, fy), lim = (fx * vx + fy * vy >= 0 ? r.maxAccel : r.maxDecel); if (lim && F / m.mass > lim * M_PER_IN) { const k = (lim * M_PER_IN * m.mass) / F; fx *= k; fy *= k; }
  if (r.maxAngularAccel) { const t = r.maxAngularAccel * (Math.PI / 180) * m.inertia; tz = Math.max(-t, Math.min(t, tz)); }
  if (r.maxAngularVel && Math.abs(w) > r.maxAngularVel * (Math.PI / 180) && tz * w > 0) tz = 0;
  // rolling and gearbox drag: constant force against the motion that can stop the robot but never push it backwards
  const px = vx + (fx / m.mass) * dt, py = vy + (fy / m.mass) * dt, pv = Math.hypot(px, py);
  if (pv > 1e-9) { const c = Math.abs(px / pv), s = Math.abs(py / pv), a = M_PER_IN * (m.tank ? r.coastDecelForward : 1 / (c ** 2 / r.coastDecelForward + s ** 2 / r.coastDecelStrafe)), d = Math.min(a, pv / dt); fx -= (m.mass * d * px) / pv; fy -= (m.mass * d * py) / pv; }
  const pw = w + (tz / m.inertia) * dt, aw = Math.min((r.angularFrictionScale * m.mass * r.coastDecelForward * M_PER_IN * Math.hypot(wb, tr) / 2) / m.inertia, Math.abs(pw) / dt); tz -= Math.sign(pw) * aw * m.inertia;
  st.ax = fx / m.mass; st.ay = fy / m.mass; void sp;
  return { fx, fy, tz };
}
