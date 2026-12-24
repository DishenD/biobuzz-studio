import { Component as RC, ReactNode, Suspense, useEffect, useMemo, useRef } from 'react';
import { Canvas, ThreeEvent, useFrame, useThree } from '@react-three/fiber';
import { Html, Line, OrbitControls, OrthographicCamera, PerspectiveCamera, useGLTF } from '@react-three/drei';
import * as THREE from 'three';
import { ShowKey, entry, get, placementOf, routineOf, set, useS } from '../store';
import { frameAt } from '../core/calibration';
import { robotBoxes, footprint, boxCorners } from '../core/collision';
import { curveOf, samplePlan, startPose } from '../core/routine';
import { rad } from '../core/math';
import { L } from '../format';
import { toRows } from '../core/calibration';
import { ballTimes } from '../core/balls';

/** field inches -> scene: x right, height up, field y away from the audience */
export const P = (x: number, y: number, z = 0): [number, number, number] => [x - 72, z, 72 - y];
const IN = 39.37007874015748;
export let sceneCanvas: HTMLCanvasElement | null = null;

function Field() {
  const { scene } = useGLTF('./field/field.glb', false, true), show = useS((s) => s.show), sel = useS((s) => s.selected), field = useS((s) => s.field), measuring = useS((s) => s.measuring);
  const cat = useMemo(() => new Map(field?.components.map((c) => [c.id, c.category])), [field]);
  const idOf = (o: THREE.Object3D | null) => { while (o && !cat.has(o.name)) o = o.parent; return o?.name ?? null; };
  useMemo(() => scene.traverse((o) => { const m = o as THREE.Mesh; if (!m.isMesh) return; m.material = (m.material as THREE.MeshStandardMaterial).clone(); m.userData.base = (m.material as THREE.MeshStandardMaterial).color.clone(); m.receiveShadow = true; }), [scene]);
  useEffect(() => { for (const n of scene.children) { const c = cat.get(n.name); n.visible = c ? show[c as ShowKey] !== false : true; const on = n.name === sel;
    n.traverse((o) => { const m = o as THREE.Mesh; if (!m.isMesh) return; const q = m.material as THREE.MeshStandardMaterial, b = m.userData.base as THREE.Color; q.color.copy(b); if (c === 'tiles') q.color.setRGB(0.075, 0.085, 0.1); q.emissive.set(on ? '#2f7fd1' : '#000'); q.emissiveIntensity = on ? 0.55 : 0; if (c === 'perimeter' && b.r + b.g + b.b > 1.6) { q.transparent = true; q.opacity = 0.32; q.depthWrite = false; } }); } }, [scene, show, sel, cat]);
  const pos = (e: ThreeEvent<PointerEvent | MouseEvent>): [number, number, number] => [e.point.x + 72, 72 - e.point.z, e.point.y];
  return <primitive object={scene} scale={IN} onPointerMove={(e: ThreeEvent<PointerEvent>) => { e.stopPropagation(); set({ hover: pos(e) }); }} onPointerOut={() => set({ hover: null })}
    onClick={(e: ThreeEvent<MouseEvent>) => { if (e.delta > 4) return; e.stopPropagation(); if (measuring) { const p = pos(e), m = get().measure; set({ measure: m.length >= 2 ? [p] : [...m, p] }); } else { const id = idOf(e.object); set({ selected: id && id !== 'tiles-1' ? id : null }); } }} />;
}
function Zones() { const f = useS((s) => s.field), on = useS((s) => s.show.zone), sel = useS((s) => s.selected); if (!f || !on) return null;
  return <>{f.components.filter((c) => c.category === 'zone').map((c) => <mesh key={c.id} position={P(c.center[0], c.center[1], c.name.includes('AREA') ? -0.55 : 0.04)} rotation={[-Math.PI / 2, 0, 0]}><planeGeometry args={[c.size[0], c.size[1]]} /><meshBasicMaterial color={c.name.startsWith('RED') ? '#e5484d' : '#3b82f6'} transparent opacity={sel === c.id ? 0.5 : 0.13} depthWrite={false} /></mesh>)}</>; }
function Grid() { const on = useS((s) => s.show.grid); const g = useMemo(() => { const a: number[] = [], b: number[] = []; for (let i = 0; i <= 144; i += 6) { const t = i % 24 === 0 ? a : b; t.push(...P(i, 0, 0.12), ...P(i, 144, 0.12), ...P(0, i, 0.12), ...P(144, i, 0.12)); } return [a, b].map((v) => new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(v, 3))); }, []); if (!on) return null;
  return <><lineSegments geometry={g[0]}><lineBasicMaterial color="#8fa3bd" transparent opacity={0.6} /></lineSegments><lineSegments geometry={g[1]}><lineBasicMaterial color="#8fa3bd" transparent opacity={0.18} /></lineSegments>{[0, 24, 48, 72, 96, 120, 144].map((n) => <group key={n}><Html position={P(n, -8, 0)} center className="gridlabel">{n}</Html><Html position={P(-8, n, 0)} center className="gridlabel">{n}</Html></group>)}</>; }
function Colliders() { const on = useS((s) => s.show.colliders), obs = useS((s) => s.obstacles), custom = useS((s) => s.custom); const g = useMemo(() => { if (!on) return null; const v: number[] = []; for (const o of obs) if (o.zMin < 24) o.pts.forEach((p, i) => { const q = o.pts[(i + 1) % o.pts.length]; if (Math.max(Math.abs(p.x - 72), Math.abs(p.y - 72)) > 76) return; for (const z of [o.zMin, Math.min(o.zMax, 24)]) v.push(...P(p.x, p.y, z), ...P(q.x, q.y, z)); }); return new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); }, [on, obs]);
  return <>{g && <lineSegments geometry={g}><lineBasicMaterial color="#f5a524" transparent opacity={0.7} /></lineSegments>}{custom.map((c) => <mesh key={c.id} position={P(c.x, c.y, c.h / 2)}><boxGeometry args={[c.w, c.h, c.d]} /><meshStandardMaterial color="#c9822b" transparent opacity={0.75} /></mesh>)}</>; }

function Paths() {
  const e = useS((s) => entry(s)), show = useS((s) => s.show), res = useS((s) => s.result), robot = useS((s) => s.robot), seg = useS((s) => s.segSel), stale = useS((s) => s.stale), cal = useS((s) => s.cal);
  const r = routineOf(e), plan = useMemo(() => (r ? samplePlan(r, 1) : []), [r]);
  const real = useMemo(() => { if (!cal) return []; try { return toRows(cal.table, cal.map, cal.opt).filter((q) => q.x !== undefined && q.y !== undefined).map((q) => P(q.x!, q.y!, 0.7)); } catch { return []; } }, [cal]);
  const act = useMemo(() => res?.mode === 'physics' ? res.frames.filter((_, i) => i % 3 === 0).map((f) => P(f.x, f.y, 0.5)) : [], [res]), est = useMemo(() => res?.mode === 'physics' ? res.frames.filter((_, i) => i % 3 === 0).map((f) => P(f.ex, f.ey, 0.42)) : [], [res]);
  const ghosts = useMemo(() => { if (!show.ghosts || !r || !e) return null; const v: number[] = [], pl = placementOf(e, robot); plan.forEach((p, i) => { if (i % 5) return; const c = footprint(robot, { x: p.x + pl.dx, y: p.y + pl.dy, h: p.h + rad(pl.dh) }); c.forEach((a, k) => { const b = c[(k + 1) % 4]; v.push(...P(a.x, a.y, 0.3), ...P(b.x, b.y, 0.3)); }); }); return new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); }, [show.ghosts, plan, robot, r, e]);
  const arrows = useMemo(() => { const v: number[] = []; plan.forEach((p, i) => { if (i % 10) return; const x = p.x + 4 * Math.cos(p.h), y = p.y + 4 * Math.sin(p.h); v.push(...P(p.x, p.y, 0.9), ...P(x, y, 0.9)); for (const d of [2.6, -2.6]) v.push(...P(x, y, 0.9), ...P(x + 1.4 * Math.cos(p.h + d), y + 1.4 * Math.sin(p.h + d), 0.9)); }); return new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); }, [plan]);
  if (!r) return null; const s0 = startPose(r);
  return <group>
    {show.plan && r.steps.map((st, i) => st.kind === 'path' && st.segs.map((g, j) => { const on = seg?.step === i && seg.seg === j, c = curveOf(g), pts = Array.from({ length: g.points.length === 2 ? 2 : 41 }, (_, k, n = g.points.length === 2 ? 1 : 40) => { const p = c.get(k / n); return P(p.x, p.y, 0.6); });
      return <group key={g.id + i}><Line points={pts} color={on ? '#ffffff' : '#4a9eff'} lineWidth={on ? 5 : 3} onClick={(x) => { x.stopPropagation(); set({ segSel: { step: i, seg: j }, left: 'path' }); }} />
        {show.control && g.points.length > 2 && <Line points={g.points.map((p) => P(p.x, p.y, 0.55))} color="#9aa7b8" lineWidth={1} dashed dashSize={1.5} gapSize={1.2} />}
        {show.control && g.points.slice(1, -1).map((p, k) => <mesh key={k} position={P(p.x, p.y, 0.6)}><boxGeometry args={[1.3, 0.5, 1.3]} /><meshBasicMaterial color="#9aa7b8" /></mesh>)}
        <mesh position={P(g.points.at(-1)!.x, g.points.at(-1)!.y, 0.6)}><cylinderGeometry args={[0.9, 0.9, 0.5, 20]} /><meshBasicMaterial color={on ? '#ffffff' : '#4a9eff'} /></mesh></group>; }))}
    {show.headings && show.plan && <lineSegments geometry={arrows}><lineBasicMaterial color="#b9d7ff" transparent opacity={0.75} /></lineSegments>}
    {ghosts && <lineSegments geometry={ghosts}><lineBasicMaterial color="#4a9eff" transparent opacity={0.4} /></lineSegments>}
    <mesh position={P(s0.x, s0.y, 0.7)}><cylinderGeometry args={[1.5, 1.5, 0.5, 24]} /><meshBasicMaterial color="#ffffff" /></mesh>
    {show.actual && act.length > 1 && <Line points={act} color="#4cc38a" lineWidth={3} transparent opacity={stale ? 0.35 : 1} />}
    {show.estimate && est.length > 1 && <Line points={est} color="#f5a524" lineWidth={1.5} dashed dashSize={2} gapSize={1.5} />}
    {real.length > 1 && <Line points={real} color="#e879f9" lineWidth={3} />}
  </group>;
}
function Issues() { const on = useS((s) => s.show.issues), issues = useS((s) => s.issues), res = useS((s) => s.result); if (!on) return null; return <>
  {issues.filter((i) => i.kind === 'collision' || i.kind === 'outside').map((i, k) => <mesh key={k} position={P(i.x, i.y, 1)} rotation={[-Math.PI / 2, 0, 0]}><ringGeometry args={[2.2, 3, 28]} /><meshBasicMaterial color="#ff5c5c" transparent opacity={0.85} side={2} /></mesh>)}
  {res?.collisions.filter((c) => c.severity !== 'touch').map((c, k) => <mesh key={'c' + k} position={P(c.x, c.y, 1.1)}><sphereGeometry args={[1.3, 16, 12]} /><meshBasicMaterial color="#ff3b3b" /></mesh>)}</>; }

class Guard extends RC<{ children: ReactNode; fallback: ReactNode; k: string }, { bad: boolean }> { state = { bad: false }; static getDerivedStateFromError() { return { bad: true }; } componentDidCatch() { set({ notice: ['The robot 3D model could not be opened. The generated robot is shown instead.'] }); } componentDidUpdate(p: { k: string }) { if (p.k !== this.props.k && this.state.bad) this.setState({ bad: false }); } render() { return this.state.bad ? this.props.fallback : this.props.children; } }
function Custom({ url }: { url: string }) { const { scene } = useGLTF(url), r = useS((s) => s.robot); return <group rotation={r.modelRotation.map(rad) as [number, number, number]} scale={r.modelScale} position={[r.modelOffset[0], r.modelOffset[2], -r.modelOffset[1]]}><primitive object={scene} /></group>; }
/** drawn with the front along +x and left along -z */
function Generated({ color }: { color: string }) { const r = useS((s) => s.robot); return <group>
  {robotBoxes(r).map((b, i) => { const l = b.x1 - b.x0, w = b.y1 - b.y0, c: [number, number] = [(b.x0 + b.x1) / 2, -(b.y0 + b.y1) / 2]; return <group key={i} position={[c[0], 0, c[1]]}><mesh position={[0, Math.min(2.6, b.height / 2), 0]} castShadow><boxGeometry args={[l, Math.min(2.2, b.height * 0.7), Math.max(1, w - 3.4)]} /><meshStandardMaterial color={color} roughness={0.55} metalness={0.35} /></mesh>{[1, -1].map((s) => <mesh key={s} position={[0, Math.min(3, b.height / 2), (s * (w - 0.25)) / 2]} castShadow><boxGeometry args={[l, Math.min(3, b.height * 0.8), 0.25]} /><meshStandardMaterial color={color} roughness={0.5} metalness={0.4} /></mesh>)}<mesh position={[0, b.height / 2, 0]}><boxGeometry args={[l, b.height, w]} /><meshStandardMaterial color={color} transparent opacity={0.13} depthWrite={false} /></mesh></group>; })}
  {r.wheels.map((w, i) => <group key={i} position={[w.x, w.diameter / 2, -w.y]} rotation={[0, r.drive === 'xdrive' ? rad(w.rollerDeg) : 0, 0]}><mesh rotation={[Math.PI / 2, 0, 0]} castShadow><cylinderGeometry args={[w.diameter / 2 - (r.drive === 'tank' ? 0 : 0.35), w.diameter / 2 - (r.drive === 'tank' ? 0 : 0.35), w.width, 28]} /><meshStandardMaterial color="#20262e" roughness={0.8} /></mesh>{r.drive === 'mecanum' && Array.from({ length: 9 }, (_, k) => { const a = (k / 9) * Math.PI * 2; return <group key={k} rotation={[0, 0, a]}><mesh position={[0, w.diameter / 2 - 0.42, 0]} rotation={[Math.PI / 2, 0, rad(-w.rollerDeg)]}><capsuleGeometry args={[0.38, w.width * 0.95, 3, 8]} /><meshStandardMaterial color="#59636f" roughness={0.9} /></mesh></group>; })}</group>)}</group>; }
function Robot() {
  const g = useRef<THREE.Group>(null), gh = useRef<THREE.Group>(null), r = useS((s) => s.robot), show = useS((s) => s.show), url = useS((s) => s.modelUrl), e = useS((s) => entry(s)), res = useS((s) => s.result), field = useS((s) => s.field), al = useS((s) => s.alliance), outline = useRef<THREE.LineBasicMaterial>(null);
  const start = useMemo(() => { const q = routineOf(e); if (!q || !e) return { x: al === 'red' ? 36 : 108, y: 36, h: 0 }; const p = placementOf(e, r, field), s = startPose(q); return { x: s.x + p.dx, y: s.y + p.dy, h: s.h + rad(p.dh) }; }, [e, r, field, al]);
  useFrame(() => { const s = get(), f = s.result ? frameAt(s.result.frames, s.time) : null, p = f ?? start; g.current?.position.set(...P(p.x, p.y)); if (g.current) g.current.rotation.y = p.h; if (gh.current) { const on = !!f && s.result!.mode === 'physics' && s.show.estimate && Math.hypot(f.x - f.ex, f.y - f.ey) > 0.15; gh.current.visible = on; if (on) { gh.current.position.set(...P(f!.ex, f!.ey)); gh.current.rotation.y = f!.eh; } } outline.current?.color.set(f?.contact ? '#ff4d4d' : '#ffffff'); });
  const lines = useMemo(() => { const v: number[] = []; for (const b of robotBoxes(r)) { const c = boxCorners(b, { x: 0, y: 0, h: 0 }); c.forEach((a, k) => { const n = c[(k + 1) % 4]; v.push(a.x, 0.25, -a.y, n.x, 0.25, -n.y); }); } return new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); }, [r]), fx = r.bodyOffset[0] + r.length / 2, top = r.lowFrontDepth > 0 ? r.lowFrontHeight : Math.min(5, r.height);
  void res;
  return <><group ref={g}>{show.body && (url ? <Guard k={url} fallback={<Generated color={r.color} />}><Suspense fallback={<Generated color={r.color} />}><Custom url={url} /></Suspense></Guard> : <Generated color={r.color} />)}
    <lineSegments geometry={lines}><lineBasicMaterial ref={outline} color="#fff" /></lineSegments>
    <mesh position={[fx + 1.6, 0.4, -r.bodyOffset[1]]} rotation={[0, 0, -Math.PI / 2]}><coneGeometry args={[1.5, 3, 4]} /><meshBasicMaterial color="#4cc38a" /></mesh><mesh position={[fx - 0.4, top + 0.1, -r.bodyOffset[1]]}><boxGeometry args={[0.8, 0.3, r.width * 0.8]} /><meshBasicMaterial color="#4cc38a" /></mesh>
    {show.com && <mesh position={[r.com[0], r.com[2], -r.com[1]]} renderOrder={5}><sphereGeometry args={[0.9, 16, 12]} /><meshBasicMaterial color="#f5a524" depthTest={false} /></mesh>}</group>
    <group ref={gh} visible={false}><lineSegments geometry={lines}><lineBasicMaterial color="#f5a524" /></lineSegments></group></>;
}
function Balls() { const e = useS((s) => entry(s)), res = useS((s) => s.result), robot = useS((s) => s.robot), balls = e?.source.balls, g = useRef<THREE.Group>(null); const hit = useMemo(() => (balls && res ? ballTimes(balls, res.frames, robot) : []), [balls, res, robot]);
  useFrame(() => g.current?.children.forEach((c, i) => { c.visible = !(hit[i]?.front && get().time >= hit[i].t + 0.1); })); if (!balls) return null;
  return <group ref={g}>{balls.map((b, i) => <mesh key={i} position={P(b.x, b.y, 1.4)} castShadow><sphereGeometry args={[1.4, 24, 16]} /><meshStandardMaterial color={hit[i] && !hit[i].front && hit[i].t < Infinity ? '#ff5c5c' : '#ffd21f'} /></mesh>)}</group>; }
function Measure() { const m = useS((s) => s.measure), on = useS((s) => s.measuring), u = useS((s) => s.unit); if (!on || !m.length) return null; const q = m.map((p) => P(p[0], p[1], p[2] + 0.3)); return <>{q.map((p, i) => <mesh key={i} position={p}><sphereGeometry args={[0.6, 12, 10]} /><meshBasicMaterial color="#fff" depthTest={false} /></mesh>)}{q.length === 2 && <><Line points={q} color="#fff" lineWidth={2} depthTest={false} /><Html position={q[0].map((v, i) => (v + q[1][i]) / 2) as any} center className="mlabel">{L(Math.hypot(m[0][0] - m[1][0], m[0][1] - m[1][1], m[0][2] - m[1][2]), u, 2)}</Html></>}</>; }
function Rig() {
  const v = useS((s) => s.view), n = useS((s) => s.viewN), ortho = useS((s) => s.ortho), ctl = useRef<any>(null), { size, gl, camera } = useThree(); sceneCanvas = gl.domElement;
  useEffect(() => { const c = ctl.current; if (!c) return; const fit = 1.1 * Math.max(1, 1.45 / (size.width / size.height)), pos: Record<string, [number, number, number]> = { iso: [-70, 125, 150], top: [0, 205, 0.01], red: [-185, 95, 0.01], blue: [185, 95, 0.01] }; const p = pos[v]; if (p) { camera.position.set(p[0] * fit, p[1] * fit, p[2] * fit); c.target.set(0, 0, v === 'top' ? 0 : 6); if ((camera as any).isOrthographicCamera) { (camera as any).zoom = Math.min(size.width / 182, size.height / (v === 'top' ? 172 : 165)); camera.updateProjectionMatrix(); } c.update(); } }, [v, n, ortho, camera, size.width > 0]);
  return <><PerspectiveCamera makeDefault={!ortho} fov={40} near={2} far={2500} position={[-70, 125, 150]} /><OrthographicCamera makeDefault={ortho} near={-500} far={2500} position={[-70, 125, 150]} zoom={5} /><OrbitControls ref={ctl} makeDefault enableDamping={false} maxPolarAngle={Math.PI / 2 - 0.02} minDistance={12} maxDistance={600} mouseButtons={{ LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.PAN, RIGHT: THREE.MOUSE.PAN }} /></>;
}
function Clock() { useFrame((_, dt) => { const s = get(); if (!s.playing || !s.result) return; const end = s.result.frames.at(-1)!.t, t = s.time + Math.min(dt, 0.1) * s.speed; set(t >= end ? { time: end, playing: false } : { time: t }); }); return null; }
export default function Scene() {
  return <Canvas shadows={{ type: THREE.PCFShadowMap }} dpr={[1, 1.75]} gl={{ antialias: true, preserveDrawingBuffer: true }} onPointerMissed={() => set({ selected: null })}>
    <color attach="background" args={['#232527']} /><hemisphereLight args={['#dfe9f5', '#2a313b', 1.5]} /><directionalLight position={[60, 150, 70]} intensity={2} castShadow shadow-mapSize={[2048, 2048]} shadow-camera-left={-85} shadow-camera-right={85} shadow-camera-top={85} shadow-camera-bottom={-85} shadow-camera-far={320} shadow-bias={-0.0006} />
    <Rig /><Clock /><Suspense fallback={null}><Field /></Suspense><Zones /><Grid /><Colliders /><Paths /><Issues /><Robot /><Balls /><Measure />
  </Canvas>;
}
