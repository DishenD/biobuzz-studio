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

describe('physics (tests 8-12)', () => {
  it('drives straight, reaches the measured top speed and stops at the end', () => {
    const r = mine(), d = buildDrive(r); expect(d.predictedForward).toBeCloseTo(r.measuredForward!, 1); expect(d.predictedStrafe).toBeCloseTo(r.measuredStrafe!, 1);
    const s = simulate(r, line([[12, 24], [130, 24]], { type: 'constant', deg: 0 }), [], none), e = s.frames.at(-1)!; console.log('straight 118 in: time', s.runtime.toFixed(2), 'top', s.maxV.toFixed(1), 'end', e.x.toFixed(2), e.y.toFixed(2), 'ms', s.computeMs.toFixed(0)); expect(s.completed).toBe(true); expect(Math.abs(e.x - 130)).toBeLessThan(3); expect(Math.abs(e.y - 24)).toBeLessThan(0.5); expect(s.maxV).toBeLessThanOrEqual(r.measuredForward! + 0.5); expect(s.frames[1].v).toBeLessThan(10);
  });
  it('strafes and coasts like the measured numbers', () => {
    const r = mine(), s = simulate(r, line([[72, 12], [72, 130]], { type: 'constant', deg: 0 }), [], none); console.log('strafe top', s.maxV.toFixed(1), 'time', s.runtime.toFixed(2)); expect(s.maxV).toBeLessThanOrEqual(r.measuredStrafe! + 0.6); expect(s.maxV).toBeGreaterThan(r.measuredStrafe! * 0.85);
  });
  it('follows a curve while turning', () => { const s = simulate(mine(), line([[24, 24], [110, 24], [110, 110]], { type: 'linear', from: 0, to: 90 }), [], none), e = s.frames.at(-1)!; console.log('curve: max dev', s.maxDeviation.toFixed(2), 'end heading', ((e.h * 180) / Math.PI).toFixed(1)); expect(s.completed).toBe(true); expect(s.maxDeviation).toBeLessThan(6); expect(Math.abs((e.h * 180) / Math.PI - 90)).toBeLessThan(6); });
  it('a speed fraction slows the robot, a value above 1 does not', () => { const mk = (v: number) => { const l = line([[12, 24], [130, 24]], { type: 'constant', deg: 0 }); (l.steps[0] as any).segs[0].maxPathSpeed = v; return simulate(mine(), l, [], none).maxV; }; const a = mk(0.3), b = mk(65), c = mk(30); expect(a).toBeLessThan(35); expect(b).toBe(c); expect(b).toBeGreaterThan(65); });
  it('runs mecanum, X-drive and tank', () => {
    const path = line([[24, 24], [80, 24], [100, 60]], { type: 'tangent', reverse: false });
    for (const drive of ['mecanum', 'xdrive', 'tank'] as const) { const r = { ...mine(), drive, measuredForward: null, measuredStrafe: null, wheels: wheelsFor(13, 14, 4.09, 'gobilda-435', drive) }, s = simulate(r, path, [], none), e = s.frames.at(-1)!; console.log(drive, 'time', s.runtime.toFixed(2), 'end', e.x.toFixed(1), e.y.toFixed(1), 'dev', s.maxDeviation.toFixed(1)); expect(s.completed).toBe(true); expect(Math.hypot(e.x - 100, e.y - 60)).toBeLessThan(4); }
  });
  it('stops at the wall using the whole footprint, turned or not', () => {
    for (const deg of [0, 45, 90]) { const r = { ...mine(), length: 18, width: 14 }, s = simulate(r, line([[100, 24], [140, 24]], { type: 'constant', deg }, { timeout: 2 }), obs, none), worst = Math.max(...s.frames.flatMap((f) => footprint(r, f).map((c) => c.x))); expect(worst).toBeLessThan(field.innerWalls.xMax + 0.15); expect(worst).toBeGreaterThan(field.innerWalls.xMax - 0.3); expect(s.collisions[0]?.obstacle).toMatch(/wall/i); }
  });
  it('sees the HIVE legs and height', () => { const r = newRobot(); expect(nearest(r, { x: 48, y: 60, h: 0 }, obs)!.d).toBeLessThan(0); expect(nearest(r, { x: 72, y: 72, h: 0 }, obs, 3)).toBeNull(); expect(nearest({ ...r, height: 40 }, { x: 72, y: 72, h: 0 }, obs, 3)!.name).toMatch(/HIVE/); });
  it('sensor errors make the estimate drift, a clean sensor does not', () => { const r = mine(), p = line([[24, 24], [110, 24], [110, 110]], { type: 'linear', from: 0, to: 90 }), e = (q: any) => { const s = simulate({ ...r, loc: { ...r.loc, ...q } }, p, [], none), f = s.frames.at(-1)!; return Math.hypot(f.x - f.ex, f.y - f.ey); }; const clean = e({}), three = e({ type: 'threeWheel' }), off = e({ offsetErrorIn: 1 }), sc = e({ scaleErrorPct: 2 }); console.log('estimate error in: pinpoint', clean.toFixed(3), '3 wheel', three.toFixed(3), 'offset 1in', off.toFixed(2), 'scale 2%', sc.toFixed(2), 'motor enc', e({ type: 'motorEncoders' }).toFixed(2)); expect(clean).toBeLessThan(0.1); expect(three).toBeLessThan(0.3); expect(off).toBeGreaterThan(0.8); expect(sc).toBeGreaterThan(1); });
});
