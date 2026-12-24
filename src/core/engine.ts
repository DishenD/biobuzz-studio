import RAPIER from '@dimforge/rapier2d-deterministic-compat';
import { M_PER_IN, Pose, deg, normS, rad, rot } from './math';
import type { RobotProfile } from './robot';
import { Hit, Obstacle, nearest, robotBoxes, footprint } from './collision';
import { PedroFollower, mixWheels } from './pedro/foresight';
import { TankFollower } from './tank';
import { buildDrive, driveForces, newDriveState } from './drivetrain';
import { Localizer } from './localization';
import { Routine, followerSegs, planLength, samplePlan, startPose } from './routine';

export const AUTO_SECONDS = 30, DT = 0.002, FRAME = 0.02, TOUCH = 0.06;
export type Placement = { dx: number; dy: number; dh: number }; // where the robot really is minus where the code thinks it is (in, in, deg)
export type Frame = { t: number; x: number; y: number; h: number; ex: number; ey: number; eh: number; tx: number; ty: number; th: number; v: number; w: number; a: number; al: number; dist: number; step: number; progress: number; contact: string | null; clearance: number; power: number[]; slip: boolean; volts: number; amps: number };
export type Severity = 'touch' | 'hit' | 'hard hit';
export type CollisionEvent = { t: number; end: number; x: number; y: number; h: number; obstacle: string; part: string; compId: string; speed: number; severity: Severity; step: number };
export type StepResult = { name: string; kind: string; start: number; end: number; reason: 'finished' | 'timeout' | 'still running' };
export type SimResult = { mode: 'physics' | 'replay'; frames: Frame[]; steps: StepResult[]; collisions: CollisionEvent[]; completed: boolean; runtime: number; distance: number; maxV: number; maxW: number; maxDeviation: number; meanDeviation: number; notes: string[]; hash: string; computeMs: number };
/** A real robot cannot start inside a wall. This is how far it has to be moved so the whole footprint fits. */
export function wallPlacement(robot: RobotProfile, routine: Routine, w: { xMin: number; xMax: number; yMin: number; yMax: number }): Placement {
  const c = footprint(robot, startPose(routine)), x = c.map((p) => p.x), y = c.map((p) => p.y), fit = (lo: number, hi: number, a: number, b: number) => (lo < a ? a - lo : hi > b ? b - hi : 0);
  return { dx: +fit(Math.min(...x), Math.max(...x), w.xMin, w.xMax).toFixed(3), dy: +fit(Math.min(...y), Math.max(...y), w.yMin, w.yMax).toFixed(3), dh: 0 };
}
let ready: Promise<void> | null = null;
export const initPhysics = () => (ready ??= (RAPIER as any).init({}) as Promise<void>);

function hashFrames(f: Frame[]) { let h = 0x811c9dc5; const b = new DataView(new ArrayBuffer(8)); for (const q of f) for (const v of [q.x, q.y, q.h, q.v]) { b.setFloat64(0, v); for (let i = 0; i < 8; i++) h = Math.imul(h ^ b.getUint8(i), 0x01000193); } return (h >>> 0).toString(16).padStart(8, '0'); }
const severity = (v: number): Severity => (v < 8 ? 'touch' : v < 30 ? 'hit' : 'hard hit');
function finish(mode: 'physics' | 'replay', frames: Frame[], steps: StepResult[], completed: boolean, runtime: number, notes: string[], t0: number, plan: { x: number; y: number }[]): SimResult {
  const collisions: CollisionEvent[] = []; let cur: CollisionEvent | null = null;
  frames.forEach((f, i) => {
    if (i) { const p = frames[i - 1], n = frames[Math.min(i + 1, frames.length - 1)], d = n.t - p.t || 1; f.a = (n.v - p.v) / d; f.al = (n.w - p.w) / d; }
    if (f.contact) { const [compId, obstacle, part] = f.contact.split('|'); if (cur && cur.compId === compId && f.t - cur.end < 0.15) cur.end = f.t; else { const sp = Math.max(...frames.slice(Math.max(0, i - 4), i + 1).map((q) => q.v)); cur = { t: f.t, end: f.t, x: f.x, y: f.y, h: f.h, obstacle, part, compId, speed: sp, severity: severity(sp), step: f.step }; collisions.push(cur); } }
  });
  let md = 0, sum = 0; const run = frames.filter((f) => f.t <= runtime); for (const f of run) { let b = Infinity; for (const p of plan) { const d = (p.x - f.x) ** 2 + (p.y - f.y) ** 2; if (d < b) b = d; } b = plan.length ? Math.sqrt(b) : 0; md = Math.max(md, b); sum += b; }
  return { mode, frames, steps, collisions, completed, runtime, distance: frames.at(-1)?.dist ?? 0, maxV: Math.max(0, ...frames.map((f) => f.v)), maxW: Math.max(0, ...frames.map((f) => Math.abs(f.w))), maxDeviation: md, meanDeviation: sum / (run.length || 1), notes, hash: hashFrames(frames), computeMs: performance.now() - t0 };
}
const contactOf = (n: Hit | null) => (n && n.d <= TOUCH ? `${n.compId}|${n.name}|${n.part}` : null);

export function simulate(robot: RobotProfile, routine: Routine, obstacles: Obstacle[], placement: Placement, seed = 1, limit = 45): SimResult {
  const t0 = performance.now(), notes: string[] = [], drive = buildDrive(robot); notes.push(...drive.notes);
  const s0 = startPose(routine), truth0: Pose = { x: s0.x + placement.dx, y: s0.y + placement.dy, h: s0.h + rad(placement.dh) };
  const world = new RAPIER.World({ x: 0, y: 0 }); world.timestep = DT;
  const boxes = robotBoxes(robot), K = M_PER_IN;
  const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(truth0.x * K, truth0.y * K).setRotation(truth0.h).setCanSleep(false).setCcdEnabled(true).setAdditionalMassProperties(drive.mass, { x: drive.com[0], y: drive.com[1] }, drive.inertia));
  // each robot box gets its own collision group; an obstacle only joins the groups of boxes tall enough to reach it
  boxes.forEach((b, i) => world.createCollider(RAPIER.ColliderDesc.cuboid(((b.x1 - b.x0) / 2) * K, ((b.y1 - b.y0) / 2) * K).setTranslation(((b.x0 + b.x1) / 2) * K, ((b.y0 + b.y1) / 2) * K).setDensity(0).setFriction(robot.wallFriction).setRestitution(0.05).setCollisionGroups(((1 << i) << 16) | (1 << (8 + i))), body));
  for (const o of obstacles) { let m = 0, f = 0; boxes.forEach((b, i) => { if (o.zMin < b.height) { m |= 1 << (8 + i); f |= 1 << i; } }); if (!m) continue; const d = RAPIER.ColliderDesc.convexHull(new Float32Array(o.pts.flatMap((p) => [p.x * K, p.y * K]))); if (d) world.createCollider(d.setFriction(robot.wallFriction).setRestitution(0.05).setCollisionGroups(((m << 16) | f) >>> 0)); }
  const pose = (): Pose => { const p = body.translation(); return { x: p.x / K, y: p.y / K, h: truth0.h + turned }; };
  let turned = 0, lastRot = body.rotation();
  const loc = new Localizer(robot, truth0, s0, seed), st = newDriveState(robot);
  const pedro = drive.tank ? new TankFollower(drive.predictedForward, robot.coastDecelForward, drive.lever / K) : new PedroFollower(robot.pedro);
  if (drive.tank) notes.push('Tank robots use a simple built-in tracker, because Pedro 3.0.1 has no tank follower.');
  const steps: StepResult[] = [], frames: Frame[] = [], cmd = [0, 0, 0, 0], travel = [0, 0, 0, 0];
  let i = -1, stepStart = 0, done = false, endAt = limit, distance = 0, prev = pose();
  const begin = (t: number) => { i++; stepStart = t; const q = routine.steps[i]; if (!q) { done = true; endAt = t; return; } steps.push({ name: q.name, kind: q.kind, start: t, end: t, reason: 'still running' }); if (q.kind === 'path') pedro.follow(followerSegs(q), t); else if (q.kind === 'turn') pedro.holdPose({ x: loc.est.x, y: loc.est.y, h: rad(q.headingDeg) }); };
  const ctl = Math.max(1, Math.round(1 / robot.loopHz / DT)), lc = Math.max(1, Math.round(1 / robot.loc.hz / DT)), rec = Math.round(FRAME / DT), N = Math.round(limit / DT);
  let manualBrake = false;
  for (let n = 0; n <= N; n++) {
    const t = n * DT;
    if (n % ctl === 0) {
      const m = loc.motion(), p = pedro.update(m, t, ctl * DT), w = drive.tank ? [p.f - p.t, p.f + p.t, p.f - p.t, p.f + p.t] : mixWheels(p), mx = Math.max(1, ...w.map(Math.abs));
      w.forEach((v, k) => { const d = v / mx; if (Math.abs(d - cmd[k]) >= robot.pedro.powerThreshold || Math.sign(d) !== Math.sign(cmd[k])) cmd[k] = d; st.power[k] = cmd[k]; });
      manualBrake = pedro.mode === 'IDLE';
      // the OpMode's state machine runs right after follower.update()
      for (let guard = 0; guard < 50 && !done; guard++) {
        if (i < 0) { begin(t); continue; }
        const q = routine.steps[i], el = t - stepStart; let end: StepResult['reason'] | null = null;
        if (q.kind === 'path') { if (!pedro.busy && el >= q.minTime) end = 'finished'; else if (q.timeout !== null && el > q.timeout) end = 'timeout'; }
        else if (q.kind === 'wait') { if (el >= q.seconds) end = 'finished'; }
        else { if (Math.abs(deg(normS(rad(q.headingDeg) - loc.est.h))) < q.toleranceDeg) end = 'finished'; else if (el > q.timeout) end = 'timeout'; }
        if (!end) break; Object.assign(steps[steps.length - 1], { end: t, reason: end }); begin(t);
      }
    }
    if (n % rec === 0) {
      const p = pose(), v = body.linvel(), w = body.angvel(), c = rot({ x: drive.com[0], y: drive.com[1] }, p.h), vx = (v.x + w * c.y) / K, vy = (v.y - w * c.x) / K, near = nearest(robot, p, obstacles), q = routine.steps[Math.min(i, routine.steps.length - 1)], tg = pedro.target ?? loc.est;
      const segN = q?.kind === 'path' ? q.segs.length : 1, prog = done ? 1 : q?.kind === 'path' ? Math.min(1, (Math.min(pedro.index, segN) + (pedro.index < segN ? pedro.closestT : 0)) / segN) : q?.kind === 'wait' ? Math.min(1, (t - stepStart) / (q.seconds || 1)) : 0;
      frames.push({ t: +t.toFixed(4), x: p.x, y: p.y, h: p.h, ex: loc.est.x, ey: loc.est.y, eh: loc.est.h, tx: tg.x, ty: tg.y, th: tg.h, v: Math.hypot(vx, vy), w: deg(w), a: 0, al: 0, dist: distance, step: Math.max(0, Math.min(i, routine.steps.length - 1)), progress: prog, contact: contactOf(near), clearance: near ? near.d : 6, power: [...st.power], slip: st.slip.some(Boolean), volts: st.volts, amps: st.current });
      if (done && t >= endAt + 0.6) break;
    }
    const p = body.rotation(), v = rot(body.linvel(), -p), f = driveForces(drive, robot, st, v.x, v.y, body.angvel(), DT, manualBrake), F = rot({ x: f.fx, y: f.fy }, p);
    body.resetForces(true); body.resetTorques(true); body.addForce(F, true); body.addTorque(f.tz, true); world.step();
    const r2 = body.rotation(); turned += normS(r2 - lastRot); lastRot = r2;
    for (let k = 0; k < 4; k++) travel[k] += (st.wheelV[k] * DT) / K;
    const now = pose(); distance += Math.hypot(now.x - prev.x, now.y - prev.y); prev = now;
    if ((n + 1) % lc === 0) { loc.update(now, travel, lc * DT); travel.fill(0); }
  }
  world.free();
  if (!done) notes.push(`The routine did not finish in ${limit} seconds. It stopped at "${steps.at(-1)?.name}". A path without a timeout waits forever when something blocks the robot.`);
  return finish('physics', frames, steps, done, done ? endAt : limit, notes, t0, samplePlan(routine));
}

/** Mode A: the planned geometry, moved along at a simple speed profile. No physics and no controller. */
export function replay(robot: RobotProfile, routine: Routine, obstacles: Obstacle[]): SimResult {
  const t0 = performance.now(), vF = robot.measuredForward ?? robot.pedro.maxForwardVelocity, acc = robot.maxAccel ?? 60, frames: Frame[] = [], steps: StepResult[] = []; let t = 0, at = startPose(routine), dist = 0;
  const put = (time: number, p: Pose, v: number, w: number, step: number, prog: number) => { const n = nearest(robot, p, obstacles); frames.push({ t: +time.toFixed(4), x: p.x, y: p.y, h: p.h, ex: p.x, ey: p.y, eh: p.h, tx: p.x, ty: p.y, th: p.h, v, w, a: 0, al: 0, dist, step, progress: prog, contact: contactOf(n), clearance: n ? n.d : 6, power: [0, 0, 0, 0], slip: false, volts: robot.batteryV, amps: 0 }); };
  let clock = 0; const until = (e: number, f: (time: number) => void) => { while (clock <= e + 1e-9) { f(clock); clock += FRAME; } };
  routine.steps.forEach((q, i) => { const start = t;
    if (q.kind === 'path') { const segs = followerSegs(q), L = segs.reduce((a, s) => a + s.curve.length(), 0), frac = Math.min(1, ...segs.map((s) => s.maxPathSpeed ?? robot.pedro.maxPathSpeed ?? 1)), vm = vF * frac, vp = Math.min(vm, Math.sqrt(acc * L)), ta = vp / acc, da = (vp * ta) / 2, T = 2 * ta + (L - 2 * da) / vp; let lastH = at.h, lastT = t;
      until(t + T, (time) => { const u = time - start, s = u < ta ? (acc * u * u) / 2 : u > T - ta ? L - (acc * (T - u) ** 2) / 2 : da + vp * (u - ta), v = u < ta ? acc * u : u > T - ta ? acc * (T - u) : vp; let k = 0, d = s; while (k < segs.length - 1 && d > segs[k].curve.length()) { d -= segs[k].curve.length(); k++; } const c = segs[k].curve, tt = c.parameter(Math.min(1, d / c.length())), p = c.get(tt), h = segs[k].heading(tt), w = time > lastT ? deg(normS(h - lastH)) / (time - lastT) : 0; dist += Math.hypot(p.x - at.x, p.y - at.y); at = { ...p, h }; lastH = h; lastT = time; put(time, at, v, w, i, s / L); }); t += T; const e = segs.at(-1)!; at = { ...e.curve.get(1), h: e.heading(1) }; }
    else if (q.kind === 'wait') { t += q.seconds; until(t, (time) => put(time, at, 0, 0, i, (time - start) / (q.seconds || 1))); }
    else { const h0 = at.h, dh = normS(rad(q.headingDeg) - h0), T = Math.abs(dh) / Math.PI; t += T; until(t, (time) => put(time, { ...at, h: h0 + (dh * (time - start)) / (T || 1) }, 0, T ? deg(dh) / T : 0, i, (time - start) / (T || 1))); at = { ...at, h: h0 + dh }; }
    steps.push({ name: q.name, kind: q.kind, start, end: t, reason: 'finished' }); });
  if (!frames.length) put(0, at, 0, 0, 0, 0);
  return finish('replay', frames, steps, true, t, ['Path replay shows the planned shape only. Its timing is a simple estimate, not a prediction.'], t0, samplePlan(routine));
}

export type PlanIssue = { kind: 'collision' | 'clearance' | 'outside' | 'heading jump' | 'speed' | 'gap'; step: number; name: string; x: number; y: number; h: number; obstacle: string; value: number; text: string };
/** Checks the planned path with the full robot, before any simulation. */
export function analyzePlan(robot: RobotProfile, routine: Routine, obs: Obstacle[], walls: { xMin: number; xMax: number; yMin: number; yMax: number }, placement: Placement, minClear = 1): PlanIssue[] {
  const out: PlanIssue[] = [], pts = samplePlan(routine, 0.5), open = new Map<string, PlanIssue>(); let last: (typeof pts)[number] | null = null, lastStep = -1; const s0 = startPose(routine); let at: Pose = s0;
  const name = (i: number) => routine.steps[i].name, add = (k: string, i: PlanIssue) => { const e = open.get(k); if (!e) { open.set(k, i); out.push(i); } else if (i.value < e.value) Object.assign(e, i); };
  routine.steps.forEach((q) => { if (q.kind === 'path') for (const s of q.segs) if (s.maxPathSpeed !== null && s.maxPathSpeed > 1) add(`v${s.maxPathSpeed}`, { kind: 'speed', step: 0, name: 'Speed setting', x: s0.x, y: s0.y, h: s0.h, obstacle: '', value: s.maxPathSpeed, text: `maxPathSpeed ${s.maxPathSpeed} is above 1, so Pedro 3.0.1 applies no speed limit.` }); });
  for (const p of pts) {
    if (p.step !== lastStep) { for (let i = lastStep + 1; i < p.step; i++) { const q = routine.steps[i]; if (q.kind === 'turn') at = { ...at, h: rad(q.headingDeg) }; } const g = Math.hypot(p.x - at.x, p.y - at.y), j = Math.abs(deg(normS(p.h - at.h))); if (g > 1) out.push({ kind: 'gap', step: p.step, name: name(p.step), x: p.x, y: p.y, h: p.h, obstacle: '', value: g, text: `${name(p.step)} starts ${g.toFixed(1)} in from where the robot is.` }); if (j > 20) out.push({ kind: 'heading jump', step: p.step, name: name(p.step), x: p.x, y: p.y, h: p.h, obstacle: '', value: j, text: `${name(p.step)} wants an instant ${j.toFixed(0)}° turn at its start. The robot will turn while it drives.` }); lastStep = p.step; }
    else if (last) { const j = Math.abs(deg(normS(p.h - last.h))), d = Math.hypot(p.x - last.x, p.y - last.y); if (j > 20 && d < 1) out.push({ kind: 'heading jump', step: p.step, name: name(p.step), x: p.x, y: p.y, h: p.h, obstacle: '', value: j, text: `${name(p.step)} has a sudden ${j.toFixed(0)}° heading change partway.` }); }
    const real: Pose = { x: p.x + placement.dx, y: p.y + placement.dy, h: p.h + rad(placement.dh) }, n = nearest(robot, real, obs, minClear + 1);
    if (n && n.d < 0) add(`c${p.step}${n.compId}`, { kind: 'collision', step: p.step, name: name(p.step), x: real.x, y: real.y, h: real.h, obstacle: n.name, value: n.d, text: `${name(p.step)} runs ${(-n.d).toFixed(1)} in into the ${n.name}.` });
    else if (n && n.d < minClear && !open.has(`c${p.step}${n.compId}`)) add(`n${p.step}${n.compId}`, { kind: 'clearance', step: p.step, name: name(p.step), x: real.x, y: real.y, h: real.h, obstacle: n.name, value: n.d, text: `${name(p.step)} passes ${n.d.toFixed(1)} in from the ${n.name}.` });
    if (footprint(robot, real).some((c) => c.x < walls.xMin - 0.01 || c.x > walls.xMax + 0.01 || c.y < walls.yMin - 0.01 || c.y > walls.yMax + 0.01)) { const over = Math.max(...footprint(robot, real).map((c) => Math.max(walls.xMin - c.x, c.x - walls.xMax, walls.yMin - c.y, c.y - walls.yMax))); add(`o${p.step}`, { kind: 'outside', step: p.step, name: name(p.step), x: real.x, y: real.y, h: real.h, obstacle: 'Playing area', value: -over, text: `${name(p.step)} puts the robot ${over.toFixed(1)} in outside the walls.` }); }
    last = p; at = p;
  }
  return out.filter((i) => !(i.kind === 'clearance' && open.has(`c${i.step}${obs.find((o) => o.name === i.obstacle)?.compId}`)));
}
export const totalPlanLength = planLength;
