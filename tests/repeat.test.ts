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

describe('repeatability (test 13)', () => {
  it('repeats exactly, also with sensor noise', () => { const r = mine(); r.loc = { ...r.loc, headingNoiseDeg: 0.1, positionNoise: 0.3 }; const p = importVisualizer(fx('catbatchAuto.json'), 'c'), a = simulate(r, p, obs, none, 5), b = simulate(r, p, obs, none, 5), c = simulate(r, p, obs, none, 6); expect(a.hash).toBe(b.hash); expect(a.hash).not.toBe(c.hash); });
});
