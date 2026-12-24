export type V2 = { x: number; y: number };
export type Pose = { x: number; y: number; h: number }; // inches, radians, counter-clockwise from +x
export const TAU = Math.PI * 2;
export const rad = (d: number) => (d * Math.PI) / 180;
export const deg = (r: number) => (r * 180) / Math.PI;
export const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));
export const norm = (a: number) => { const r = a % TAU; return r < 0 ? r + TAU : r; };
export const normS = (a: number) => { const r = norm(a); return r >= Math.PI ? r - TAU : r; };
export const add = (a: V2, b: V2): V2 => ({ x: a.x + b.x, y: a.y + b.y });
export const sub = (a: V2, b: V2): V2 => ({ x: a.x - b.x, y: a.y - b.y });
export const mul = (a: V2, k: number): V2 => ({ x: a.x * k, y: a.y * k });
export const dot = (a: V2, b: V2) => a.x * b.x + a.y * b.y;
export const len = (a: V2) => Math.hypot(a.x, a.y);
export const dist = (a: V2, b: V2) => Math.hypot(a.x - b.x, a.y - b.y);
export const rot = (a: V2, h: number): V2 => { const c = Math.cos(h), s = Math.sin(h); return { x: a.x * c - a.y * s, y: a.x * s + a.y * c }; };
export const theta = (a: V2) => (a.x === 0 && a.y === 0 ? 0 : Math.atan2(a.y, a.x));
export const M_PER_IN = 0.0254;

/** mulberry32: small seeded generator, so runs with noise still repeat exactly */
export function rng(seed: number) {
  let s = seed >>> 0;
  const u = () => { s = (s + 0x6d2b79f5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  return { u, gauss: () => Math.sqrt(-2 * Math.log(1 - u())) * Math.cos(TAU * u()) };
}
