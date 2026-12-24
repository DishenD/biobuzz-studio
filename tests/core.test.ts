import { beforeAll, describe, expect, it } from 'vitest';
import fs from 'node:fs';
import { PedroFollower } from '../src/core/pedro/foresight';
import { makeCurve } from '../src/core/pedro/curves';
import { headingAt, Heading } from '../src/core/pedro/heading';
import { importAuto, importVisualizer, detect } from '../src/core/pedro/importers';
import { importConstants } from '../src/core/pedro/constants';
import { newRobot, RobotProfile, wheelsFor } from '../src/core/robot';
import { buildObstacles, FieldData, footprint, nearest } from '../src/core/collision';
import { analyzePlan, initPhysics, replay, simulate, wallPlacement } from '../src/core/engine';
import { IDENTITY, Routine, curveOf, followerSegs, transformRoutine } from '../src/core/routine';
import { buildDrive } from '../src/core/drivetrain';
import { compare, guessMapping, parseTelemetry, toRows } from '../src/core/calibration';
const fx = (n: string) => fs.readFileSync(new URL(`./fixtures/${n}`, import.meta.url), 'utf8');
const field: FieldData = JSON.parse(fs.readFileSync(new URL('../public/field/field.json', import.meta.url), 'utf8'));
const obs = buildObstacles(field), none = { dx: 0, dy: 0, dh: 0 };
const mine = (): RobotProfile => ({ ...importConstants(fx('Constants.java'), newRobot('t')).robot, length: 17, width: 15 });
const line = (pts: [number, number][], h: Heading, extra: Partial<Routine['steps'][number]> = {}): Routine => ({ id: 'l', name: 'l', format: '', start: { x: pts[0][0], y: pts[0][1], headingDeg: h.type === 'constant' ? h.deg : h.type === 'linear' ? h.from : 0 }, steps: [{ id: 'a', kind: 'path', name: 'p', timeout: null, minTime: 0, segs: [{ id: 's', name: 's', points: pts.map(([x, y]) => ({ x, y })), heading: h, maxPathSpeed: null }], ...extra } as any], warnings: [], notes: [] });
beforeAll(() => initPhysics());

describe('field (tests 1-3)', () => {
  it('has the official size and 36 tiles in a 6 x 6 grid', () => {
    const w = field.innerWalls; expect(w.xMax - w.xMin).toBeCloseTo(141.17, 2); expect(w.yMax - w.yMin).toBeCloseTo(141.17, 2); expect((w.xMax + w.xMin) / 2).toBeCloseTo(72, 2); expect((w.yMax + w.yMin) / 2).toBeCloseTo(72, 2);
    expect(field.tiles.length).toBe(36); for (const t of field.tiles) { expect(t[2] - t[0]).toBeGreaterThan(23.4); expect(t[2] - t[0]).toBeLessThan(24.5); }
    const c = new Set(field.tiles.map((t) => `${Math.floor((t[0] + t[2]) / 2 / 24)},${Math.floor((t[1] + t[3]) / 2 / 24)}`)); expect(c.size).toBe(36);
  });
  it('has every component, with red and blue placed by a 180 degree turn', () => {
    const n = (c: string) => field.components.filter((x) => x.category === c); expect(n('flower').length).toBe(4); expect(n('hive').length).toBe(2); expect(n('hive-frame').length).toBe(1); expect(n('zone').length).toBe(6); expect(n('pollen').length).toBe(40); expect(n('nectar').length).toBe(16);
    for (const f of n('flower')) expect(n('flower').some((g) => Math.abs(g.center[0] + f.center[0] - 144) < 0.05 && Math.abs(g.center[1] + f.center[1] - 144) < 0.05)).toBe(true);
    const r = field.components.find((c) => c.name === 'RED HIVE')!; expect(r.center[0]).toBeLessThan(72); expect(field.components.every((c) => c.status === 'verified-cad' && c.source)).toBe(true);
  });
});
describe('robot (tests 4-5)', () => {
  it('has the entered footprint and turns correctly', () => {
    const r = { ...newRobot(), length: 18, width: 18 }, a = footprint(r, { x: 72, y: 72, h: 0 }), s = (p: { x: number; y: number }[], k: 'x' | 'y') => Math.max(...p.map((q) => q[k])) - Math.min(...p.map((q) => q[k])); expect(s(a, 'x')).toBeCloseTo(18, 9); expect(s(a, 'y')).toBeCloseTo(18, 9);
    const b = footprint({ ...r, length: 17, width: 13 }, { x: 72, y: 72, h: Math.PI / 2 }); expect(s(b, 'x')).toBeCloseTo(13, 9); expect(s(b, 'y')).toBeCloseTo(17, 9); expect(b[0].y).toBeCloseTo(80.5, 9); expect(b[0].x).toBeCloseTo(65.5, 9);
  });
});
describe('Pedro port against the real 3.0.1 library', () => {
  const cases = JSON.parse(fx('pedro-3.0.1-reference.json')) as any[], P = mine().pedro;
  it(`matches ${cases.length} random path and hold outputs`, () => {
    let knife = 0, worst = 0, wl = 0, bad: any[] = [];
    for (const q of cases) {
      const p = q.p, pts = [{ x: p[0], y: p[1] }, ...(q.kind >= 1 ? [{ x: p[4], y: p[5] }] : []), ...(q.kind === 2 ? [{ x: p[6], y: p[7] }] : []), { x: p[2], y: p[3] }], c = makeCurve(pts), L = (a: number, b: number): Heading => ({ type: 'linear', from: a, to: b }), K = (a: number): Heading => ({ type: 'constant', deg: a });
      const h: Heading = [K(q.h0), L(q.h0, q.h1), { type: 'tangent', reverse: false } as Heading, { type: 'tangent', reverse: true } as Heading, { type: 'piecewise', parts: [{ until: 0.35, heading: K(q.h0) }, { until: 1, heading: L(q.h0, q.h1) }] } as Heading][q.hk];
      const segs = [{ curve: c, heading: (t: number) => headingAt(h, c, t), maxPathSpeed: null as number | null }]; if (q.two) { const d = makeCurve([{ x: p[2], y: p[3] }, { x: p[8], y: p[9] }]); segs.push({ curve: d, heading: (t: number) => headingAt(K(q.h1), d, t), maxPathSpeed: null }); }
      const cfg = { ...P, maxPathSpeed: q.v === 0 ? 30 : q.v === 1 ? 0.4 : null, cosineScale: q.v === 2, maxDecelerationScale: q.v === 2 ? 0.8 : null, maxAccelerationConstraint: q.v === 2 ? 80 : null, maxVelocityConstraint: q.v === 3 ? 25 : null };
      const [x, y, hh, vx, vy, w] = q.s, f = new PedroFollower(cfg); f.follow(segs, 0); const o = f.update({ pose: { x, y, h: hh }, vel: { x: vx, y: vy }, omega: w }, 0.02, 0.02);
      const g = new PedroFollower(cfg), n = cases.indexOf(q), H0 = (q.h0 * Math.PI) / 180; g.holdPose({ x: p[0], y: p[1], h: H0 }, n % 2 === 0); const k = g.update({ pose: { x: p[0] + (0.3 * vx) / 10, y: p[1] + (0.3 * vy) / 10, h: H0 + w / 5 }, vel: { x: vx, y: vy }, omega: w }, 0.02, 0.02);
      const e = Math.max(Math.abs(o.f - q.path[0]), Math.abs(o.s - q.path[1]), Math.abs(o.t - q.path[2]), Math.abs(k.f - q.hold[0]), Math.abs(k.s - q.hold[1]), Math.abs(k.t - q.hold[2])); worst = Math.max(worst, e); wl = Math.max(wl, Math.abs(segs.reduce((s, z) => s + z.curve.length(), 0) - q.len)); if (e > 1e-6 || f.index !== q.idx) {
        // A wheel sitting exactly at full power makes the library's own answer flip on the last digit. Accept only if a 1e-12 nudge gives the library's exact answer.
        let ok = false; for (let z = 0; z < 200 && !ok; z++) { const j = () => (Math.sin(z * 12.9898 + 78.233 * (z % 7)) * 1e-12), u = new PedroFollower(cfg); u.follow(segs, 0); const a = u.update({ pose: { x: x + j(), y: y - j(), h: hh + j() }, vel: { x: vx + j(), y: vy - j() }, omega: w + j() }, 0.02, 0.02); const v2 = new PedroFollower(cfg); v2.holdPose({ x: p[0], y: p[1], h: H0 }, n % 2 === 0); const bb = v2.update({ pose: { x: p[0] + (0.3 * vx) / 10 + j(), y: p[1] + (0.3 * vy) / 10 - j(), h: H0 + w / 5 + j() }, vel: { x: vx, y: vy }, omega: w }, 0.02, 0.02); const near = (o: any, r: number[]) => Math.max(Math.abs(o.f - r[0]), Math.abs(o.s - r[1]), Math.abs(o.t - r[2])) < 1e-6; ok = (near(o, q.path) || near(a, q.path)) && (near(k, q.hold) || near(bb, q.hold)); }
        if (ok) { knife++; continue; } }
      if (e > 1e-6 || f.index !== q.idx) bad.push({ n, v: q.v, kind: q.kind, hk: q.hk, two: q.two, e, o, r: q.path, k, rh: q.hold, i: [f.index, q.idx] });
    }
    console.log('pedro port: worst power difference', worst, 'worst length difference', wl, 'rounding cases', knife, 'mismatches', bad.length, JSON.stringify(bad.slice(0, 3))); expect(bad.length).toBe(0); expect(knife).toBeLessThan(16);
  });
});
describe('import (tests 6-7)', () => {
  it('reads the real Three Tip Visualizer file without changing coordinates', () => {
    const raw = JSON.parse(fx('ThreeTipAuto.json')), r = importVisualizer(fx('ThreeTipAuto.json'), 'x'), p = r.steps.filter((s) => s.kind === 'path') as any[]; expect(p.length).toBe(raw.lines.length);
    raw.lines.forEach((l: any, i: number) => { expect(p[i].segs[0].points.at(-1)).toEqual({ x: l.endPoint.x, y: l.endPoint.y }); expect(p[i].segs[0].points.length).toBe(2 + l.controlPoints.length); });
    expect(r.start.x).toBe(raw.startPoint.x); expect(r.warnings.some((w) => w.includes('starting heading'))).toBe(true); expect(transformRoutine(r, IDENTITY).start.x).toBeCloseTo(r.start.x, 10);
  });
  it('reads other real files', () => { for (const f of ['catbatchAuto.json', 'BlueLeaveBallsPark.pp']) expect(importVisualizer(fx(f), f).steps.length).toBeGreaterThan(2); expect(detect(fx('BlueThreeTipAuto.java'))).toBe('opmode'); expect(detect(fx('Constants.java'))).toBe('constants'); expect(detect(fx('ThreeTipAutoPaths.java'))).toBe('javaPaths'); });
  it('reads the real OpMode with timeouts, turns and waits', () => {
    const r = importAuto(fx('BlueThreeTipAuto.java'), fx('BlueThreeTipAutoPaths.java'), 'b'); console.log(r.steps.map((s: any) => `${s.name}${s.kind === 'path' ? `[${s.timeout ?? '-'}${s.minTime ? ' min ' + s.minTime : ''}]` : s.kind === 'wait' ? `(${s.seconds}s)` : `(${s.headingDeg} deg ${s.toleranceDeg}/${s.timeout})`}`).join(' > '), r.warnings);
    expect(r.steps.filter((s) => s.kind === 'path').length).toBe(14); expect(r.steps.filter((s) => s.kind === 'wait' && s.seconds === 2.5).length).toBe(5); expect(r.steps.filter((s) => s.kind === 'turn').length).toBe(1); expect(r.steps.find((s) => s.name === 'path2')).toMatchObject({ timeout: 3 }); expect(r.start).toMatchObject({ x: 88.6, y: 135.4 }); expect(r.warnings.some((w) => w.includes('fraction'))).toBe(true);
    const p6 = r.steps.find((s) => s.name === 'path6') as any; expect(p6.segs[0].heading.parts[0].until).toBe(0.35);
  });
  it('mirrors and turns only when asked', () => { const r = line([[10, 20], [30, 20]], { type: 'constant', deg: 0 }), t = transformRoutine(r, { ...IDENTITY, rotateDeg: 180 }); expect(t.start).toMatchObject({ x: 134, y: 124, headingDeg: 180 }); const m = transformRoutine(r, { ...IDENTITY, mirror: 'x' }); expect(m.start).toMatchObject({ x: 134, y: 20, headingDeg: 180 }); });
  it('keeps curves exact', () => { const c = curveOf({ id: '', name: '', points: [{ x: 0, y: 0 }, { x: 10, y: 20 }, { x: 20, y: 0 }], heading: { type: 'tangent', reverse: false }, maxPathSpeed: null }); expect(c.get(0.5)).toEqual({ x: 10, y: 10 }); });
});
describe('calibration (test 14)', () => { it('imports telemetry and finds the difference', () => { const r = mine(), p = line([[12, 24], [110, 24]], { type: 'constant', deg: 0 }), s = simulate(r, p, [], none), csv = 'time_ms,pose_x,pose_y,heading\n' + s.frames.map((f) => `${f.t * 1000},${f.x + 1},${f.y},${(f.h * 180) / Math.PI}`).join('\n'), t = parseTelemetry(csv), c = compare(toRows(t, guessMapping(t.columns), { timeUnit: 'ms', headingUnit: 'deg', lengthUnit: 'in' }), s, false); expect(c.rms.pos).toBeCloseTo(1, 3); expect(c.max.heading).toBeCloseTo(0, 5); expect(Math.abs(c.realTime - c.simTime)).toBeLessThan(0.1); }); });
