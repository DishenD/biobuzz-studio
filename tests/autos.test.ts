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

describe('real autos', () => {
  it.each(['BlueThreeTip', 'ThreeTip'])('runs the real %s auto', (c) => {
    const r = { ...mine(), height: 12 }, p = importAuto(fx(`${c}Auto.java`), fx(`${c}AutoPaths.java`), c), pl = wallPlacement(r, p, field.innerWalls), s = simulate(r, p, obs, pl), rp = replay(r, p, obs);
    console.log(c, 'placement', pl, 'runtime', s.runtime.toFixed(2), 'dist', s.distance.toFixed(0), 'done', s.completed, 'replay', rp.runtime.toFixed(2), 'ms', s.computeMs.toFixed(0), '\n ', s.collisions.map((k) => `${k.t.toFixed(1)}-${k.end.toFixed(1)}s ${p.steps[k.step].name} ${k.obstacle} (${k.part}) ${k.severity} ${k.speed.toFixed(0)}`).join('\n  '), '\n', s.steps.map((q) => `${q.name}:${(q.end - q.start).toFixed(2)}${q.reason === 'timeout' ? 'T' : ''}`).join(' '), '\n plan:', analyzePlan(r, p, obs, field.innerWalls, pl).map((i) => i.text).join(' | '), s.notes);
    for (const h of [6, 8, 10, 12, 14, 18]) { const q = { ...r, height: h }, o = analyzePlan(q, p, obs, field.innerWalls, pl).filter((i) => i.kind === 'collision' && i.obstacle.includes('HIVE')); console.log(' height', h, 'hive overlaps:', o.map((i) => `${i.name} ${(-i.value).toFixed(1)}`).join(', ') || 'none'); }
    expect(s.frames.every((f) => Number.isFinite(f.x))).toBe(true); expect(s.steps.length).toBeGreaterThan(5);
  });
});
