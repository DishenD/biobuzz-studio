import type { Unit } from './store';
const K = { in: 1, cm: 2.54, m: 0.0254 };
export const toUnit = (v: number, u: Unit) => v * K[u];
export const L = (v: number, u: Unit, d = u === 'm' ? 3 : 1) => `${(v * K[u]).toFixed(d)} ${u}`;
export const num = (v: number, d = 1) => (Math.abs(v) < 0.5 * 10 ** -d ? (0).toFixed(d) : v.toFixed(d));
export const degN = (r: number) => ((((r * 180) / Math.PI) % 360) + 360) % 360;
export const STATUS: Record<string, string> = { 'verified-cad': 'Extracted from official CAD', 'official-doc': 'Officially documented', user: 'User measured', estimated: 'Estimated' };
