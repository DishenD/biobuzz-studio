// Port of com.pedropathing.paths.interpolator (Pedro Pathing 3.0.1). Angles in degrees in the data, radians out.
import { V2, norm, normS, rad, theta, sub } from '../math';
import type { Curve } from './curves';

export type Heading =
  | { type: 'constant'; deg: number }
  | { type: 'linear'; from: number; to: number }
  | { type: 'tangent'; reverse: boolean }
  | { type: 'facing'; point: V2; reverse: boolean }
  | { type: 'piecewise'; parts: { until: number; heading: Heading }[] };

export function headingAt(h: Heading, c: Curve, t: number): number {
  switch (h.type) {
    case 'constant': return norm(rad(h.deg));
    case 'linear': { const a = norm(rad(h.from)); return norm(a + normS(norm(rad(h.to)) - a) * c.completion(t)); }
    case 'tangent': return norm(theta(c.tangent(t)) + (h.reverse ? Math.PI : 0));
    case 'facing': return norm(theta(sub(h.point, c.get(t))) + (h.reverse ? Math.PI : 0));
    case 'piecewise': {
      const s = c.completion(t); let i = h.parts.findIndex((p) => s <= p.until); if (i < 0) i = h.parts.length - 1;
      const t0 = i === 0 ? 0 : c.parameter(h.parts[i - 1].until), t1 = c.parameter(h.parts[i].until);
      return headingAt(h.parts[i].heading, c, Math.max(0, Math.min(1, (t - t0) / (t1 - t0 || 1e-9))));
    }
  }
}
export function describeHeading(h: Heading): string {
  const r = (n: number) => +n.toFixed(1);
  switch (h.type) {
    case 'constant': return `constant ${r(h.deg)}°`;
    case 'linear': return `linear ${r(h.from)}° → ${r(h.to)}°`;
    case 'tangent': return h.reverse ? 'reverse tangent' : 'tangent';
    case 'facing': return `facing (${r(h.point.x)}, ${r(h.point.y)})${h.reverse ? ' reversed' : ''}`;
    case 'piecewise': return h.parts.map((p) => `${describeHeading(p.heading)} until ${r(p.until * 100)}%`).join(', ');
  }
}
