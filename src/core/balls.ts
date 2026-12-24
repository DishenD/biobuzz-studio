import type { Frame } from './engine';
import type { RobotProfile } from './robot';
export type Ball = { x: number; y: number };
/** When each floor ball first meets the robot, and whether it met the front (intake) or another side. Geometry only: balls do not roll. */
export function ballTimes(balls: Ball[], frames: Frame[], r: RobotProfile): { t: number; front: boolean }[] {
  const R = 1.4, x1 = r.bodyOffset[0] + r.length / 2, x0 = x1 - r.length, hw = r.width / 2;
  return balls.map((b) => { for (const f of frames) { const dx = b.x - f.x, dy = b.y - f.y, lx = dx * Math.cos(f.h) + dy * Math.sin(f.h), ly = -dx * Math.sin(f.h) + dy * Math.cos(f.h) - r.bodyOffset[1];
    if (lx > x0 - R + 0.3 && lx < x1 + R - 0.3 && Math.abs(ly) < hw + R - 0.3) return { t: f.t, front: lx > x1 - 1 && Math.abs(ly) < hw - 0.5 }; } return { t: Infinity, front: false }; });
}
