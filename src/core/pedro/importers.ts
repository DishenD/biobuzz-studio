// File formats: Pedro Pathing Visualizer .pp / .json (version 2 "lines" documents, plus the older layout),
// exported Java path classes, and the OpMode that runs them. Unknown content always produces a warning.
import type { Heading } from './heading';
import { PathSeg, Routine, StartPose, Step, newId } from '../routine';
import type { V2 } from '../math';
import { dist, deg } from '../math';

const KNOWN_TOP = new Set(['version', 'timestamp', 'startPoint', 'lines', 'shapes', 'sequence', 'fieldPoints', 'robot', 'activePaths', 'settings', 'name', 'fileName']);
const KNOWN_LINE = new Set(['id', 'color', 'name', 'locked', 'waitBeforeMs', 'waitAfterMs', 'waitBeforeName', 'waitAfterName', 'waitBefore', 'waitAfter', 'kind', 'endPoint', 'controlPoints', 'throughPoints', 'heading', 'segments', 'eventMarkers']);

function visHeading(h: any, warn: (m: string) => void, label: string): Heading {
  if (!h) { warn(`${label}: no heading in the file, using tangent.`); return { type: 'tangent', reverse: false }; }
  switch (h.type) {
    case 'constant': if (h.degrees === undefined) warn(`${label}: constant heading has no angle, 0° used.`); return { type: 'constant', deg: h.degrees ?? 0 };
    case 'linear': return { type: 'linear', from: h.startDeg ?? 0, to: h.endDeg ?? 0 };
    case 'tangential': case 'tangent': return { type: 'tangent', reverse: !!h.reverse };
    case 'piecewise': {
      const src = [...(h.piecewiseHeading?.segments ?? [])].sort((a: any, b: any) => a.startProgress - b.startProgress);
      if (!src.length) { warn(`${label}: piecewise heading has no segments, using tangent.`); return { type: 'tangent', reverse: false }; }
      const parts: { until: number; heading: Heading }[] = []; let prevEnd: number | null = null, at = 0;
      src.forEach((s: any, i: number) => {
        const p = s.parameters ?? {}, link = i > 0 && s.continueFromPrevious; let hd: Heading;
        if (link && prevEnd === null) warn(`${label}: heading part ${i + 1} continues from a part that follows the path shape, its own start angle was used.`);
        const from: number | null = link ? prevEnd : null;
        if (s.interpolationType === 'constant') hd = { type: 'constant', deg: from ?? p.degrees ?? 0 };
        else if (s.interpolationType === 'linear') hd = { type: 'linear', from: (from ?? p.startDeg ?? 0) + (s.reversed ? 180 : 0), to: (p.endDeg ?? 0) + (s.reversed ? 180 : 0) };
        else if (s.interpolationType === 'tangential') hd = { type: 'tangent', reverse: !!s.reversed };
        else if (s.interpolationType === 'facing-point') hd = { type: 'facing', point: { x: +(p.point?.x ?? 0), y: +(p.point?.y ?? 0) }, reverse: !!s.reversed };
        else { warn(`${label}: heading type "${s.interpolationType}" is not known, tangent used.`); hd = { type: 'tangent', reverse: false }; }
        prevEnd = hd.type === 'constant' ? hd.deg : hd.type === 'linear' ? hd.to : null;
        const until = i === src.length - 1 ? 1 : Math.min(1, s.endProgress);
        if (Math.abs(s.startProgress - at) > 1e-6) warn(`${label}: heading parts have a gap or overlap, it was closed up like the Visualizer does.`);
        at = s.endProgress; if (until > (parts.at(-1)?.until ?? 0)) parts.push({ until, heading: hd });
      });
      parts[parts.length - 1].until = 1; return { type: 'piecewise', parts };
    }
    default: warn(`${label}: heading type "${h.type}" is not known, tangent used.`); return { type: 'tangent', reverse: false };
  }
}

export function importVisualizer(text: string, name: string): Routine {
  const d = JSON.parse(text), warnings: string[] = [], notes: string[] = [], warn = (m: string) => { if (!warnings.includes(m)) warnings.push(m); };
  if (!d.startPoint || !Array.isArray(d.lines)) throw new Error('This JSON has no "startPoint" and "lines", so it is not a Pedro Visualizer path file.');
  for (const k of Object.keys(d)) if (!KNOWN_TOP.has(k)) warn(`The file has a "${k}" section this importer does not read.`);
  let cur: V2 = { x: +d.startPoint.x, y: +d.startPoint.y }; const byId = new Map<string, Step[]>(); let n = 0;
  const wait = (l: any, k: 'Before' | 'After'): Step[] => { const ms = l[`wait${k}`]?.durationMs ?? l[`wait${k}Ms`] ?? 0; return ms > 0 ? [{ id: newId(), kind: 'wait', name: l[`wait${k}`]?.name || l[`wait${k}Name`] || 'Wait', seconds: ms / 1000 }] : []; };
  const atomic = (l: any, label: string): PathSeg | null => {
    for (const k of Object.keys(l)) if (!KNOWN_LINE.has(k)) warn(`${label}: "${k}" is not read by this importer.`);
    if (l.eventMarkers?.length) warn(`${label}: ${l.eventMarkers.length} event marker(s) are not simulated.`);
    const end = { x: +l.endPoint.x, y: +l.endPoint.y }, thr = l.throughPoints?.length ? l.throughPoints : null;
    if (thr && l.controlPoints?.length) warn(`${label}: has both control points and through points, through points were used.`);
    const mid: V2[] = (thr ?? l.controlPoints ?? []).map((p: any) => ({ x: +p.x, y: +p.y })), points = [cur, ...mid, end];
    if (points.some((p) => !Number.isFinite(p.x) || !Number.isFinite(p.y))) throw new Error(`${label} has a coordinate that is not a number.`);
    const same = dist(cur, end) < 1e-6 && !mid.length; cur = end;
    if (same) { warn(`${label}: start and end are the same point. Pedro cannot follow a zero-length path, so it was left out.`); return null; }
    return { id: l.id ?? newId(), name: l.name || label, points, viaThrough: !!thr, heading: visHeading(l.heading, warn, label), maxPathSpeed: null, color: l.color };
  };
  const walk = (l: any, acc: PathSeg[], top: boolean) => { if (l.kind === 'compound') { if (!top && l.heading) warn(`"${l.name || 'Group'}": heading on a group inside a group is not applied.`); for (const c of l.segments ?? []) walk(c, acc, false); } else { const s = atomic(l, l.name || `Path ${++n}`); if (s) acc.push(s); } };
  for (const l of d.lines) {
    if (l.kind !== 'compound' && !l.name) n = n; const segs: PathSeg[] = []; walk(l, segs, true);
    const st: Step[] = [...wait(l, 'Before')];
    if (segs.length) st.push({ id: newId(), kind: 'path', name: l.name || segs[0].name, segs, groupHeading: l.kind === 'compound' && l.heading ? visHeading(l.heading, warn, l.name || 'Group') : undefined, timeout: null, minTime: 0 });
    byId.set(l.id, [...st, ...wait(l, 'After')]);
  }
  let steps: Step[] = [];
  if (Array.isArray(d.sequence) && d.sequence.length) {
    const used = new Set<string>();
    for (const it of d.sequence) { if (it.kind === 'path') { const s = byId.get(it.lineId); if (!s) warn('The sequence points to a path that is not in the file.'); else if (used.has(it.lineId)) warn('The sequence uses a path twice, the second use was kept.'); if (s) { steps.push(...s); used.add(it.lineId); } } else if (it.kind === 'wait') steps.push({ id: newId(), kind: 'wait', name: it.name || 'Wait', seconds: (it.durationMs ?? 0) / 1000 }); else warn(`Sequence item "${it.kind}" is not simulated.`); }
    for (const l of d.lines) if (!used.has(l.id)) warn(`"${l.name || 'A path'}" is in the file but not in its sequence, so it will not run.`);
  } else steps = [...byId.values()].flat();
  let h0 = d.startPoint.headingDeg; const first = steps.find((s) => s.kind === 'path');
  if (h0 === undefined) { const sp = d.startPoint; h0 = sp.degrees ?? sp.startDeg; if (h0 === undefined) { h0 = 0; warn('The file has no starting heading, 0° used.'); } }
  if (first?.kind === 'path') { const h = first.groupHeading ?? first.segs[0].heading, a = h.type === 'constant' ? h.deg : h.type === 'linear' ? h.from : null; if (a !== null && Math.abs(((a - h0 + 540) % 360) - 180) > 1) warn(`The starting heading is ${(+h0).toFixed(1)}° but the first path begins at ${a.toFixed(1)}°. Check which one your robot really starts at.`); }
  notes.push('A Visualizer file holds path shapes, headings and waits. It has no speed limits, timeouts or tuning constants.');
  if (d.robot) notes.push(`Robot saved in the file: ${d.robot.rLength} x ${d.robot.rWidth} in, forward ${d.robot.forwardVelocity} in/s, strafe ${d.robot.strafeVelocity} in/s. This was not applied to your profile.`);
  if (d.shapes?.length) notes.push(`${d.shapes.length} obstacle shapes in the file were not used. Collisions use the official CAD.`);
  return { id: newId(), name, format: `Pedro Visualizer ${d.version ? 'v' + d.version : '(no version)'}`, start: { ...{ x: +d.startPoint.x, y: +d.startPoint.y }, headingDeg: +h0 }, steps, warnings, notes, raw: text, fileRobot: d.robot && [d.robot.rLength, d.robot.rWidth, d.robot.forwardVelocity, d.robot.strafeVelocity].every((v: unknown) => Number(v) > 0) ? { length: +d.robot.rLength, width: +d.robot.rWidth, forward: +d.robot.forwardVelocity, strafe: +d.robot.strafeVelocity } : undefined };
}

/* ---------- Java ---------- */
const strip = (s: string) => s.replace(/\/\*[\s\S]*?\*\//g, '').replace(/\/\/[^\n]*/g, '');
function balanced(s: string, open: number, o = '(', c = ')') { let d = 0; for (let i = open; i < s.length; i++) { if (s[i] === o) d++; else if (s[i] === c && --d === 0) return i; } return -1; }
function args(s: string) { const out: string[] = []; let d = 0, a = 0; for (let i = 0; i < s.length; i++) { if ('(['.includes(s[i])) d++; else if (')]'.includes(s[i])) d--; else if (s[i] === ',' && d === 0) { out.push(s.slice(a, i).trim()); a = i + 1; } } const l = s.slice(a).trim(); if (l) out.push(l); return out; }
function calls(expr: string) { const out: { name: string; args: string[] }[] = []; let i = 0; const re = /\.?\s*([A-Za-z_][\w.]*)\s*\(/y; while (i < expr.length) { re.lastIndex = i; const m = re.exec(expr); if (!m) break; const o = re.lastIndex - 1, e = balanced(expr, o); if (e < 0) break; out.push({ name: m[1], args: args(expr.slice(o + 1, e)) }); i = e + 1; while (/\s/.test(expr[i] ?? '')) i++; } return out; }
type JP = V2 & { deg: number };
const numbers = (src: string) => { const v = new Map<string, number>(); for (const m of src.matchAll(/\b(?:double|int|float|long)\s+(\w+)\s*=\s*(-?[\d.]+)[fdL]?\s*;/g)) v.set(m[1], +m[2]); return v; };
const num = (e: string, v: Map<string, number>): number => { const t = e.trim().replace(/^this\./, ''); if (/^-?[\d.]+(e-?\d+)?[fd]?$/i.test(t)) return parseFloat(t); if (v.has(t)) return v.get(t)!; const r = /^Math\.toRadians\((.*)\)$/.exec(t); if (r) return (num(r[1], v) * Math.PI) / 180; if (t === 'Math.PI') return Math.PI; const n = /^-(\w+)$/.exec(t); if (n) return -num(n[1], v); return NaN; };
function poses(src: string, v: Map<string, number>) {
  const p = new Map<string, JP>(), degrees = /PoseFactory\.degrees/.test(src);
  for (const m of src.matchAll(/\bPose\s+(\w+)\s*=\s*(?:(\w+)\.of|new\s+Pose)\s*\(/g)) { const o = m.index! + m[0].length - 1, a = args(src.slice(o + 1, balanced(src, o))).map((x) => num(x, v)); p.set(m[1], { x: a[0], y: a[1], deg: m[2] && degrees ? a[2] ?? 0 : deg(a[2] ?? 0) }); }
  return p;
}
export const looksLikePathsJava = (s: string) => /\bPath\s+\w+\s*\(\s*\)\s*\{/.test(s) && /Paths\s*\.\s*(line|curve|through)|\b(line|curve|through)\s*\(/.test(s);
export const looksLikeAutoJava = (s: string) => /extends\s+(OpMode|LinearOpMode)/.test(s) && /\.follow\s*\(/.test(s);
export const looksLikeConstants = (s: string) => /ForesightConfig/.test(s) && /\.set\s*\(/.test(s);

function javaPaths(text: string, warn: (m: string) => void) {
  const src = strip(text), v = numbers(src), ps = poses(src, v), out = new Map<string, PathSeg>();
  const pose = (e: string, l: string): JP => { const p = ps.get(e.trim()); if (!p) throw new Error(`${l}: "${e}" is not a pose defined in this file.`); return p; };
  const heading = (c: { name: string; args: string[] }, l: string): Heading | null => {
    const ang = (e: string) => ps.get(e.trim())?.deg ?? deg(num(e, v));
    switch (c.name.replace(/^Interpolator\./, '')) {
      case 'constant': return { type: 'constant', deg: ang(c.args[0]) };
      case 'linear': { const h: Heading = { type: 'linear', from: ang(c.args[0]), to: ang(c.args[1]) }, e = c.args[2] ? num(c.args[2], v) : 1; return e === 1 ? h : { type: 'piecewise', parts: [{ until: e, heading: h }, { until: 1, heading: { type: 'constant', deg: h.to } }] }; }
      case 'tangent': return { type: 'tangent', reverse: false };
      case 'reverseTangent': return { type: 'tangent', reverse: true };
      case 'facingPoint': return { type: 'facing', point: pose(c.args[0], l), reverse: false };
      case 'heading': { const e = c.args[0]; if (/^Interpolator\.tangent$/.test(e)) return { type: 'tangent', reverse: false }; if (/^Interpolator\.tangent\.reverse/.test(e)) return { type: 'tangent', reverse: true };
        const k = calls(e); if (k[0]?.name.endsWith('piecewise')) return { type: 'piecewise', parts: k.slice(1).filter((q) => q.name === 'until').map((q) => { const inner = q.args[1]; const h2 = /^Interpolator\.tangent$/.test(inner) ? { type: 'tangent', reverse: false } as Heading : heading(calls(inner)[0], l); if (!h2) warn(`${l}: part of the heading could not be read.`); return { until: num(q.args[0], v), heading: h2 ?? { type: 'tangent', reverse: false } as Heading }; }) };
        return k[0] ? heading(k[0], l) : null; }
    } return null; };
  for (const m of src.matchAll(/\bPath\s+(\w+)\s*\(\s*\)\s*\{/g)) {
    const o = m.index! + m[0].length - 1, body = src.slice(o + 1, balanced(src, o, '{', '}')), r = /return\s+([\s\S]*?);\s*$/.exec(body.trim()), l = m[1];
    if (!r) { warn(`${l}: could not find a single return statement, path skipped.`); continue; }
    const c = calls(r[1].trim()), kind = c[0]?.name.replace(/^Paths\./, '');
    if (!['line', 'curve', 'through'].includes(kind)) { warn(`${l}: built with "${c[0]?.name}", which this importer cannot read. Path skipped.`); continue; }
    const pts = c[0].args.map((a) => pose(a, l)); let h: Heading | null = null, sp: number | null = null;
    for (const q of c.slice(1)) {
      if (q.name === 'with') for (const a of q.args) { const x = /maxPathSpeed\.at\((.*)\)$/.exec(a); if (x) { sp = num(x[1], v); if (Number.isNaN(sp)) { warn(`${l}: could not read the speed "${x[1]}".`); sp = null; } } else warn(`${l}: setting "${a}" is not simulated.`); }
      else { const nh = heading(q, l); if (nh) h = nh; else warn(`${l}: ".${q.name}()" is not simulated.`); }
    }
    if (!h) { warn(`${l}: no heading found, tangent used.`); h = { type: 'tangent', reverse: false }; }
    out.set(l, { id: newId(), name: l, points: pts.map(({ x, y }) => ({ x, y })), viaThrough: kind === 'through' && pts.length > 2, heading: h, maxPathSpeed: sp });
  }
  return { paths: out, poses: ps };
}
const speedWarning = (segs: Iterable<PathSeg>, warn: (m: string) => void) => { const s = new Set([...segs].map((p) => p.maxPathSpeed).filter((x): x is number => x !== null && x > 1)); if (s.size) warn(`maxPathSpeed is set to ${[...s].join(' and ')}. In Pedro 3.0.1 it is a fraction of top speed (0.3 = 30%), so any value above 1 means no limit. These paths run at full speed here, like on the robot.`); };

export function importJavaPaths(text: string, name: string): Routine {
  const warnings: string[] = [], warn = (m: string) => { if (!warnings.includes(m)) warnings.push(m); }, { paths, poses: ps } = javaPaths(text, warn), segs = [...paths.values()];
  if (!segs.length) throw new Error('No paths were found in this Java file.');
  speedWarning(segs, warn);
  segs.slice(1).forEach((s, i) => { const g = dist(segs[i].points.at(-1)!, s.points[0]); if (g > 0.5) warn(`${s.name} starts ${g.toFixed(1)} in away from where ${segs[i].name} ends.`); });
  const st = ps.get('start') ?? ps.get('startPose'), p0 = segs[0].points[0], h = segs[0].heading;
  const start: StartPose = { ...p0, headingDeg: st?.deg ?? (h.type === 'constant' ? h.deg : h.type === 'linear' ? h.from : 0) };
  if (!st) warn('No pose called "start" was found, so the start of the first path was used.');
  return { id: newId(), name, format: 'Pedro 3 Java paths', start, steps: segs.map((s) => ({ id: newId(), kind: 'path', name: s.name, segs: [s], timeout: null, minTime: 0 })), warnings, notes: ['Paths run in the order they appear in the file. Import the OpMode together with it to also get waits, turns and timeouts.'], raw: text };
}

/** Reads a "switch (pathState)" OpMode and turns it into steps. Only timing and driving are kept; mechanisms are not simulated. */
export function importAuto(opmode: string, pathsText: string, name: string): Routine {
  const base = importJavaPaths(pathsText, name), warn = (m: string) => { if (!warnings.includes(m)) warnings.push(m); }, warnings = base.warnings.filter((w) => !/ starts .* away /.test(w));
  const src = strip(opmode), v = numbers(src), ps = poses(src, v), byName = new Map(base.steps.map((s) => [s.name, (s as any).segs[0] as PathSeg]));
  const sw = /switch\s*\(\s*(\w+)\s*\)\s*\{/.exec(src); if (!sw) throw new Error('No "switch (pathState)" block was found in the OpMode.');
  const o = sw.index + sw[0].length - 1, body = src.slice(o + 1, balanced(src, o, '{', '}')), marks = [...body.matchAll(/\bcase\s+(\d+)\s*:/g)];
  const cases = new Map(marks.map((m, i) => [+m[1], body.slice(m.index! + m[0].length, marks[i + 1]?.index ?? body.length)]));
  const steps: Step[] = []; let state = v.get(sw[1]) ?? 0; const seen = new Set<number>(), t = (re: RegExp, s: string) => { const m = re.exec(s); return m ? num(m[1], v) : null; };
  while (cases.has(state) && !seen.has(state)) {
    seen.add(state); const code = cases.get(state)!; let cond = ''; let act = code;
    // the condition that guards leaving this state
    const nx = new RegExp(`\\b${sw[1]}\\s*=\\s*(\\d+)`).exec(code); if (!nx) { act = code; }
    for (const m of code.matchAll(/\bif\s*\(/g)) { const a = m.index! + m[0].length - 1, e = balanced(code, a), b = code.indexOf('{', e), be = b < 0 ? -1 : balanced(code, b, '{', '}'); if (be < 0) continue; const c = code.slice(a + 1, e), inside = code.slice(b, be); if (nx && nx.index > b && nx.index < be) { cond = c; act = inside; break; } const el = /^\s*else\s*\{/.exec(code.slice(be + 1)); if (el && nx && nx.index > be) { cond = `!(${c})`; const eb = be + 1 + el[0].length - 1; act = code.slice(eb, balanced(code, eb, '{', '}')); break; } }
    const prev = steps.at(-1), gt = t(/timer\.seconds\(\)\s*>=?\s*([\w.]+)/, cond), le = /^!\(/.test(cond) ? t(/timer\.seconds\(\)\s*<=?\s*([\w.]+)/, cond) : null;
    if (/isBusy\(\)/.test(cond)) { if (prev?.kind === 'path') { if (/\|\|/.test(cond) && gt !== null) prev.timeout = gt; if (/&&/.test(cond) && gt !== null) prev.minTime = gt; } }
    else if (/heading\(\)/.test(cond) && prev?.kind === 'turn') { const tol = t(/<\s*([\w.]+)/, cond); if (tol !== null) prev.toleranceDeg = tol; if (gt !== null) prev.timeout = gt; }
    else if (gt !== null || le !== null) steps.push({ id: newId(), kind: 'wait', name: /gate\.closed|shoot/i.test(act + cond) ? 'Shoot' : 'Wait', seconds: (gt ?? le)! });
    else if (cond) warn(`State ${state}: the condition "${cond.trim().slice(0, 60)}" is not understood and was treated as true.`);
    const f = [...act.matchAll(/\.follow\s*\(\s*\w+\.(\w+)\s*\(\s*\)/g)], hold = /\.hold\s*\([\s\S]*?withHeading\s*\(\s*Math\.toRadians\s*\(\s*([\w.-]+)/.exec(act);
    for (const m of f) { const s = byName.get(m[1]); if (s) steps.push({ id: newId(), kind: 'path', name: m[1], segs: [s], timeout: null, minTime: 0 }); else warn(`State ${state}: path "${m[1]}" was not found in the paths file.`); }
    if (/\.follow\s*\(/.test(act) && !f.length) warn(`State ${state}: a path is followed in a way this importer cannot read.`);
    if (hold) steps.push({ id: newId(), kind: 'turn', name: 'Turn in place', headingDeg: num(hold[1], v), toleranceDeg: 5, timeout: 2 });
    if (/\.manual\s*\(/.test(code)) warn(`State ${state}: the small manual wiggle is simulated as holding still.`);
    if (!nx) break; state = +nx[1];
  }
  const sp = ps.get('startPose') ?? ps.get('start'), start = sp ? { x: sp.x, y: sp.y, headingDeg: sp.deg } : base.start; if (!sp) warn('No startPose was found in the OpMode, so the one from the paths file was used.');
  if (sp && dist(sp, base.start) > 0.1) warn(`The OpMode starts at (${sp.x}, ${sp.y}) but the paths file starts at (${base.start.x}, ${base.start.y}).`);
  for (const k of byName.keys()) if (!steps.some((s) => s.name === k)) warn(`${k} is in the paths file but the OpMode never follows it.`);
  return { id: newId(), name, format: 'Java OpMode + paths', start, steps, warnings, notes: ['Read from your OpMode: path order, timeouts, turns and waits. Shooting and intake are only waits here.'], raw: opmode + '\n' + pathsText };
}
export function detect(text: string): 'visualizer' | 'javaPaths' | 'opmode' | 'constants' | 'project' | 'robot' | 'unknown' {
  const t = text.trimStart(); if (t.startsWith('{')) { try { const d = JSON.parse(t); if (d.startPoint && d.lines) return 'visualizer'; if (d.kind === 'biobuzz-studio-project') return 'project'; if (d.kind === 'biobuzz-studio-robot') return 'robot'; } catch { /* not JSON */ } return 'unknown'; }
  if (looksLikeConstants(text)) return 'constants'; if (looksLikeAutoJava(text)) return 'opmode'; if (looksLikePathsJava(text)) return 'javaPaths'; return 'unknown';
}
