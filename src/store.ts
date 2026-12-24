import { create } from 'zustand';
import { Component, FieldData, Obstacle, buildObstacles } from './core/collision';
import type { PlanIssue, Placement, SimResult } from './core/engine';
import { wallPlacement } from './core/engine';
import { RobotProfile, newRobot } from './core/robot';
import { IDENTITY, Routine, Transform, newId, transformRoutine } from './core/routine';
import { detect, importAuto, importJavaPaths, importVisualizer } from './core/pedro/importers';
import { importConstants } from './core/pedro/constants';
import type { Table, FieldKey, Comparison } from './core/calibration';
import type { Job } from './worker';

export type Custom = { id: string; name: string; x: number; y: number; w: number; d: number; h: number };
export type Entry = { id: string; source: Routine; transform: Transform; placementMode: 'wall' | 'exact' | 'manual'; placement: Placement; confirmed: boolean };
export type Unit = 'in' | 'cm' | 'm';
export type View = 'iso' | 'top' | 'red' | 'blue' | 'free';
export type Summary = { runtime: number; distance: number; maxV: number; maxW: number; collisions: number; deviation: number; completed: boolean };
export type Project = { kind: 'biobuzz-studio-project'; version: 1; id: string; name: string; saved: string; fieldCad: string; robot: RobotProfile; entries: Entry[]; active: string | null; alliance: 'red' | 'blue'; custom: Custom[]; seed: number; mode: 'physics' | 'replay'; calibration?: { table: Table; map: Partial<Record<FieldKey, string>>; opt: any; useEstimate: boolean } | null; result?: SimResult | null };
const SHOW = { flower: true, hive: true, 'hive-frame': true, perimeter: true, tiles: true, zone: true, tape: true, pollen: true, nectar: true, tray: true, fastener: true, grid: true, colliders: false, plan: true, actual: true, estimate: true, control: true, ghosts: false, headings: true, body: true, com: false, issues: true };
export type ShowKey = keyof typeof SHOW;
type S = {
  field: FieldData | null; obstacles: Obstacle[]; projectId: string; projectName: string; robot: RobotProfile; entries: Entry[]; active: string | null; alliance: 'red' | 'blue'; custom: Custom[]; seed: number; mode: 'physics' | 'replay';
  result: SimResult | null; issues: PlanIssue[]; busy: boolean; stale: boolean; error: string | null; notice: string[]; time: number; playing: boolean; speed: number;
  unit: Unit; view: View; ortho: boolean; viewN: number; show: Record<ShowKey, boolean>; selected: string | null; segSel: { step: number; seg: number } | null; measuring: boolean; measure: [number, number, number][]; hover: [number, number, number] | null; left: string | null; right: string | null; unlocked: boolean; summaries: Record<string, Summary>;
  cal: Project['calibration']; comparison: Comparison | null; modelUrl: string | null; pendingOpmode: { name: string; text: string } | null; pendingPaths: { name: string; text: string } | null;
};
export const useS = create<S>(() => ({
  field: null, obstacles: [], projectId: newId(), projectName: 'Untitled project', robot: newRobot('My robot'), entries: [], active: null, alliance: 'red', custom: [], seed: 1, mode: 'physics', result: null, issues: [], busy: false, stale: false, error: null, notice: [], time: 0, playing: false, speed: 1,
  unit: 'in', view: 'iso', ortho: false, viewN: 0, show: SHOW, selected: null, segSel: null, measuring: false, measure: [], hover: null, left: 'path', right: 'live', unlocked: false, summaries: {}, cal: null, comparison: null, modelUrl: null, pendingOpmode: null, pendingPaths: null,
}));
export const set = useS.setState, get = useS.getState;
export const entry = (s = get()) => s.entries.find((e) => e.id === s.active) ?? null;
const rc = new WeakMap<Entry, Routine>();
export function routineOf(e: Entry | null): Routine | null { if (!e) return null; let r = rc.get(e); if (!r) { r = transformRoutine(e.source, e.transform); rc.set(e, r); } return r; }
export function placementOf(e: Entry, robot = get().robot, f = get().field): Placement { return e.placementMode === 'wall' && f ? wallPlacement(robot, routineOf(e)!, f.innerWalls) : e.placementMode === 'manual' ? e.placement : { dx: 0, dy: 0, dh: 0 }; }

/* ---- background simulation: only the newest request matters ---- */
let worker: Worker | null = null, jobN = 0, timer = 0;
const spawn = () => new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
export function runJob(w: Worker, job: Omit<Job, 'id'>, onIssues?: (i: PlanIssue[]) => void): Promise<SimResult> { const id = ++jobN; return new Promise((ok, no) => { w.onmessage = (m) => { if (m.data.id !== id) return; if (m.data.issues) onIssues?.(m.data.issues); if (m.data.result) ok(m.data.result); if (m.data.error) no(new Error(m.data.error)); }; w.onerror = (e) => no(new Error(e.message || 'The simulation worker failed to start.')); w.postMessage({ ...job, id }); }); }
export const jobFor = (e: Entry, mode = get().mode): Omit<Job, 'id'> => { const s = get(); return { robot: s.robot, routine: { ...routineOf(e)!, raw: undefined }, obstacles: s.obstacles, placement: placementOf(e), seed: s.seed, mode, walls: s.field!.innerWalls }; };
export const summarize = (r: SimResult): Summary => ({ runtime: r.runtime, distance: r.distance, maxV: r.maxV, maxW: r.maxW, collisions: r.collisions.length, deviation: r.maxDeviation, completed: r.completed && r.runtime <= 30 });
export async function simulateNow() {
  const s = get(), e = entry(); clearTimeout(timer); if (!e || !s.field) return; if (!routineOf(e)!.steps.length) { set({ result: null, issues: [], stale: false }); return; }
  if (get().busy || !worker) { worker?.terminate(); worker = spawn(); } set({ busy: true, stale: true, error: null }); const w = worker!;
  try { const r = await runJob(w, jobFor(e), (issues) => { if (worker === w) set({ issues }); }); if (worker !== w || get().active !== e.id) return; set((q) => ({ result: r, busy: false, stale: false, time: Math.min(q.time, r.frames.at(-1)!.t), summaries: { ...q.summaries, [e.id]: summarize(r) } })); }
  catch (x) { if (worker === w) set({ busy: false, stale: false, result: null, error: (x as Error).message }); }
}
export function touch() { set({ stale: true }); clearTimeout(timer); timer = window.setTimeout(simulateNow, 350); saveSoon(); }

/* ---- edits ---- */
export function setRobot(p: Partial<RobotProfile>, source?: string) { set((s) => ({ robot: { ...s.robot, ...p, sources: source ? { ...s.robot.sources, ...(p.sources ?? {}), [source]: 'user' } : p.sources ?? s.robot.sources } })); touch(); }
export function setEntry(id: string, p: Partial<Entry>) { set((s) => ({ entries: s.entries.map((e) => (e.id === id ? { ...e, ...p } : e)) })); touch(); }
export function editSource(id: string, f: (r: Routine) => Routine) { const e = get().entries.find((x) => x.id === id); if (e) setEntry(id, { source: f(e.source) }); }
export function select(id: string | null) { set({ active: id, time: 0, playing: false, result: null, issues: [], segSel: null, comparison: null }); touch(); }
export function setCustom(c: Custom[]) { set((s) => ({ custom: c, obstacles: s.field ? buildObstacles(s.field, c) : [] })); touch(); }
export const toggle = (k: ShowKey) => set((s) => ({ show: { ...s.show, [k]: !s.show[k] } }));
export const goView = (view: View) => set((s) => ({ view, viewN: s.viewN + 1 }));
export const jump = (t: number) => set({ time: Math.max(0, t), playing: false });
export const togglePlay = () => { const s = get(); if (!s.result) return; const end = s.result.frames.at(-1)!.t; set({ playing: !s.playing, time: !s.playing && s.time >= end - 0.01 ? 0 : s.time }); };

export async function loadField() { const r = await fetch('./field/field.json'); if (!r.ok) throw new Error('field.json could not be loaded.'); const f: FieldData = await r.json(); set((s) => ({ field: f, obstacles: buildObstacles(f, s.custom) })); touch(); }
export const componentOf = (id: string | null): Component | null => get().field?.components.find((c) => c.id === id) ?? null;

/* ---- files ---- */
export const download = (name: string, data: Blob | string, type = 'application/json') => { const a = document.createElement('a'), u = URL.createObjectURL(typeof data === 'string' ? new Blob([data], { type }) : data); a.href = u; a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(u), 5000); };
function addRoutine(r: Routine) { const e: Entry = { id: newId(), source: r, transform: IDENTITY, placementMode: 'wall', placement: { dx: 0, dy: 0, dh: 0 }, confirmed: false }; set((s) => ({ entries: [...s.entries, e], alliance: r.start.x < 72 ? 'red' : 'blue', left: 'path' })); select(e.id); goView('iso'); }
export async function openFiles(files: File[]) {
  const notice: string[] = [], texts = await Promise.all(files.filter((f) => !/\.(glb|gltf)$/i.test(f.name)).map(async (f) => ({ name: f.name, text: await f.text(), kind: '' })));
  for (const f of files) if (/\.(glb|gltf)$/i.test(f.name)) { await saveModel(f); notice.push(`${f.name}: used as the look of your robot. Its size still comes from the robot settings.`); }
  for (const t of texts) t.kind = detect(t.text);
  const st = get(), rename = (n: string) => n.replace(/\.(json|pp|txt|java)$/i, '').replace(/Paths$/, '');
  for (const t of texts) try {
    if (t.kind === 'constants') { const q = importConstants(t.text, get().robot); setRobot(q.robot); notice.push(`${t.name}: read ${q.found.length} Pedro settings.${q.missing.length ? ` Missing: ${q.missing.join(', ')}.` : ''}`); }
    else if (t.kind === 'project') { openProject(JSON.parse(t.text)); notice.push(`${t.name}: project opened.`); }
    else if (t.kind === 'robot') { setRobot({ ...newRobot(), ...JSON.parse(t.text).robot }); notice.push(`${t.name}: robot profile loaded.`); }
    else if (t.kind === 'visualizer') { addRoutine(importVisualizer(t.text, rename(t.name))); }
    else if (t.kind === 'unknown') notice.push(`${t.name}: this file type was not recognised. Use a Visualizer .pp or .json file, a Pedro paths .java file with its OpMode, Constants.java, or a saved project.`);
  } catch (x) { notice.push(`${t.name}: ${(x as Error).message}`); }
  const ops = [...texts.filter((t) => t.kind === 'opmode'), ...(st.pendingOpmode ? [st.pendingOpmode] : [])], paths = [...texts.filter((t) => t.kind === 'javaPaths'), ...(st.pendingPaths ? [st.pendingPaths] : [])]; const usedP = new Set<string>(), usedO = new Set<string>();
  for (const o of ops) { const cls = /new\s+(\w*Paths)\s*\(/.exec(o.text)?.[1], p = paths.find((q) => new RegExp(`class\\s+${cls}\\b`).test(q.text)); if (p) { try { addRoutine(importAuto(o.text, p.text, rename(o.name))); usedP.add(p.name); usedO.add(o.name); } catch (x) { notice.push(`${o.name}: ${(x as Error).message}`); usedO.add(o.name); } } }
  const lo = ops.find((o) => !usedO.has(o.name)) ?? null, lp = paths.filter((p) => !usedP.has(p.name));
  if (lo) notice.push(`${lo.name}: now add the paths file it uses (${/new\s+(\w*Paths)\s*\(/.exec(lo.text)?.[1] ?? 'the class with the paths'}.java).`);
  for (const p of lp) if (p !== st.pendingPaths) try { addRoutine(importJavaPaths(p.text, rename(p.name))); notice.push(`${p.name}: paths loaded without waits or timeouts. Add the OpMode file to get those too.`); } catch (x) { notice.push(`${p.name}: ${(x as Error).message}`); }
  set({ notice, pendingOpmode: lo, pendingPaths: lp[0] ?? null });
}

/** Opens the team's own files from public/mine on the first start and again whenever they change. Older projects stay saved. */
export async function openMine(force = false) { try { const r = await fetch('./mine/index.json'); if (!r.ok) return; const { files: names, balls, version }: { files: string[]; balls: Record<string, { x: number; y: number }[]>; version: string } = await r.json(); if (!force && localStorage.getItem('biobuzz-studio:mine') === version) return; if (get().entries.length) newProject(); await openFiles(await Promise.all(names.map(async (n) => new File([await (await fetch(`./mine/${n}?${version}`)).blob()], n)))); set((s) => ({ projectName: `Three Tip ${version}`, entries: s.entries.map((e) => ({ ...e, source: { ...e.source, balls: balls[e.source.name] } })) })); localStorage.setItem('biobuzz-studio:mine', version); touch(); } catch { /* no team files */ } }

/* ---- projects ---- */
const KEY = 'biobuzz-studio:projects', RK = 'biobuzz-studio:robots';
const read = <T,>(k: string): Record<string, T> => { try { return JSON.parse(localStorage.getItem(k) ?? '{}'); } catch { return {}; } };
const write = (k: string, v: unknown) => { try { localStorage.setItem(k, JSON.stringify(v)); return true; } catch { set({ notice: ['This browser is out of storage space. Export your project to a file to keep it.'] }); return false; } };
export const projects = () => read<Project>(KEY); export const robots = () => read<RobotProfile>(RK);
export function toProject(withResult = false): Project { const s = get(); return { kind: 'biobuzz-studio-project', version: 1, id: s.projectId, name: s.projectName, saved: new Date().toISOString(), fieldCad: s.field?.cad.sha256 ?? '', robot: s.robot, entries: s.entries, active: s.active, alliance: s.alliance, custom: s.custom, seed: s.seed, mode: s.mode, calibration: s.cal, result: withResult ? s.result : null }; }
let st = 0; export function saveSoon() { clearTimeout(st); st = window.setTimeout(saveProject, 1200); }
export function saveProject() { const s = get(); if (!s.entries.length && s.projectName === 'Untitled project' && !Object.keys(s.robot.sources).length) return; const p = projects(); p[s.projectId] = toProject(); if (write(KEY, p)) try { localStorage.setItem('biobuzz-studio:last', s.projectId); } catch { /* storage is off */ } }
export function openProject(p: Project) { if (p.kind !== 'biobuzz-studio-project') throw new Error('This is not a BIOBUZZ Auto Studio project.'); const f = get().field; set({ projectId: p.id, projectName: p.name, robot: { ...newRobot(), ...p.robot }, entries: p.entries, active: p.active, alliance: p.alliance, custom: p.custom ?? [], seed: p.seed ?? 1, mode: p.mode, cal: p.calibration ?? null, result: null, issues: [], time: 0, playing: false, comparison: null, summaries: {}, selected: null, segSel: null, obstacles: f ? buildObstacles(f, p.custom ?? []) : [], notice: f && p.fieldCad && p.fieldCad !== f.cad.sha256 ? ['This project was saved with a different version of the field CAD.'] : [] }); loadModel(); touch(); }
export const newProject = () => { saveProject(); openProject({ ...toProject(), id: newId(), name: 'Untitled project', entries: [], active: null, custom: [], calibration: null }); };
export const duplicateProject = () => { saveProject(); set((s) => ({ projectId: newId(), projectName: `${s.projectName} copy` })); saveProject(); };
export const deleteProject = (id: string) => { const p = projects(); delete p[id]; write(KEY, p); };
export const saveRobot = () => { const r = robots(), q = get().robot; r[q.id] = q; if (write(RK, r)) set({ notice: [`Robot "${q.name}" saved in this browser.`] }); };
export const removeRobot = (id: string) => { const r = robots(); delete r[id]; write(RK, r); };

/* ---- robot 3D model lives in IndexedDB because it is too big for localStorage ---- */
const db = () => new Promise<IDBDatabase>((ok, no) => { const q = indexedDB.open('biobuzz-studio', 1); q.onupgradeneeded = () => q.result.createObjectStore('models'); q.onsuccess = () => ok(q.result); q.onerror = () => no(q.error); });
const tx = async <T,>(m: IDBTransactionMode, f: (s: IDBObjectStore) => IDBRequest) => { const d = await db(); return new Promise<T>((ok, no) => { const r = f(d.transaction('models', m).objectStore('models')); r.onsuccess = () => ok(r.result as T); r.onerror = () => no(r.error); }); };
export async function saveModel(f: File) { await tx('readwrite', (s) => s.put(f, get().robot.id)); await loadModel(); }
export async function loadModel() { try { const b = await tx<Blob | undefined>('readonly', (s) => s.get(get().robot.id)), old = get().modelUrl; set({ modelUrl: b ? URL.createObjectURL(b) : null }); if (old) URL.revokeObjectURL(old); } catch { set({ modelUrl: null }); } }
export async function clearModel() { await tx('readwrite', (s) => s.delete(get().robot.id)); await loadModel(); }
