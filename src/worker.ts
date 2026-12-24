import { analyzePlan, initPhysics, replay, simulate, Placement } from './core/engine';
import type { Obstacle } from './core/collision';
import type { RobotProfile } from './core/robot';
import type { Routine } from './core/routine';
export type Job = { id: number; robot: RobotProfile; routine: Routine; obstacles: Obstacle[]; placement: Placement; seed: number; mode: 'physics' | 'replay'; walls: { xMin: number; xMax: number; yMin: number; yMax: number } };
self.onmessage = async (e: MessageEvent<Job>) => {
  const j = e.data;
  try { await initPhysics(); const issues = analyzePlan(j.robot, j.routine, j.obstacles, j.walls, j.placement); (self as any).postMessage({ id: j.id, issues }); const result = j.mode === 'physics' ? simulate(j.robot, j.routine, j.obstacles, j.placement, j.seed) : replay(j.robot, j.routine, j.obstacles); (self as any).postMessage({ id: j.id, result }); }
  catch (err) { (self as any).postMessage({ id: j.id, error: err instanceof Error ? err.message : String(err) }); }
};
