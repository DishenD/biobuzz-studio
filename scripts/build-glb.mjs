// Official field CAD (already converted STEP -> GLB) -> web GLB.
// One node per CAD component so each stays selectable. Shape error is capped at MAX_ERR metres.
//   node scripts/build-glb.mjs <field.glb> public/field/field.json public/field/field.glb
import fs from 'node:fs';
import { Document, NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS, EXTMeshoptCompression } from '@gltf-transform/extensions';
import { quantize, reorder, dedup, prune } from '@gltf-transform/functions';
import { MeshoptEncoder, MeshoptSimplifier } from 'meshoptimizer';
const [src, jsonPath, out] = process.argv.slice(2);
const MAX_ERR = 0.0006;
await MeshoptEncoder.ready; await MeshoptSimplifier.ready;
const io = new NodeIO().registerExtensions(ALL_EXTENSIONS).registerDependencies({ 'meshopt.encoder': MeshoptEncoder });
const inDoc = await io.read(src);
const field = JSON.parse(fs.readFileSync(jsonPath, 'utf8'));
const byName = new Map(field.components.filter((c) => c.cadNode).map((c) => [c.cadNode, c]));
const doc = new Document(); const buf = doc.createBuffer(); const scene = doc.createScene('field');
const mats = new Map();
const mat = (m) => { const c = m.getBaseColorFactor(); const k = c.map((v) => v.toFixed(2)).join();
  if (!mats.has(k)) mats.set(k, doc.createMaterial('c' + mats.size).setBaseColorFactor(c).setMetallicFactor(0.05).setRoughnessFactor(0.75).setDoubleSided(true)); return [k, mats.get(k)]; };
let before = 0, after = 0, made = 0;
function apply(m, v) { return [m[0]*v[0]+m[4]*v[1]+m[8]*v[2]+m[12], m[1]*v[0]+m[5]*v[1]+m[9]*v[2]+m[13], m[2]*v[0]+m[6]*v[1]+m[10]*v[2]+m[14]]; }
// names repeat inside the CAD tree, so match only direct children of the assembly root
let root = inDoc.getRoot().listScenes()[0].listChildren()[0];
while (root.listChildren().length === 1) root = root.listChildren()[0];
for (const top of root.listChildren()) {
  const comp = byName.get(top.getName()); if (!comp) { console.warn('no component for', top.getName()); continue; }
  const groups = new Map();
  top.traverse((n) => { const mesh = n.getMesh(); if (!mesh) return; const M = n.getWorldMatrix();
    for (const p of mesh.listPrimitives()) {
      const pos = p.getAttribute('POSITION').getArray(), idx = p.getIndices().getArray(); before += idx.length / 3;
      const used = new Map(), P = [], I = new Uint32Array(idx.length);
      for (let i = 0; i < idx.length; i++) { let u = used.get(idx[i]); if (u === undefined) { u = P.length / 3; used.set(idx[i], u); P.push(...apply(M, [pos[idx[i]*3], pos[idx[i]*3+1], pos[idx[i]*3+2]])); } I[i] = u; }
      const pf = new Float32Array(P);
      // weld by position so the simplifier can work across faces
      const key = new Map(), W = [], R = new Uint32Array(pf.length / 3);
      for (let i = 0; i < pf.length; i += 3) { const k = `${Math.round(pf[i]*1e5)},${Math.round(pf[i+1]*1e5)},${Math.round(pf[i+2]*1e5)}`; let u = key.get(k); if (u === undefined) { u = W.length / 3; key.set(k, u); W.push(pf[i], pf[i+1], pf[i+2]); } R[i/3] = u; }
      const wf = new Float32Array(W); const wi = I.map((i) => R[i]);
      const [s] = MeshoptSimplifier.simplify(wi, wf, 3, 3, MAX_ERR, ['ErrorAbsolute']);
      if (!s.length) continue;
      const [k, m] = mat(p.getMaterial()); if (!groups.has(k)) groups.set(k, { m, pos: [] });
      const g = groups.get(k); for (const i of s) g.pos.push(wf[i*3], wf[i*3+1], wf[i*3+2]); after += s.length / 3;
    } });
  const mesh = doc.createMesh(comp.id);
  for (const { m, pos } of groups.values()) {
    // crease-aware normals: average only faces within 35 degrees
    const n = pos.length / 9, fn = new Float32Array(n * 3), at = new Map();
    const key = (i) => `${Math.round(pos[i]*1e5)},${Math.round(pos[i+1]*1e5)},${Math.round(pos[i+2]*1e5)}`;
    for (let t = 0; t < n; t++) { const o = t*9, a=[pos[o+3]-pos[o],pos[o+4]-pos[o+1],pos[o+5]-pos[o+2]], b=[pos[o+6]-pos[o],pos[o+7]-pos[o+1],pos[o+8]-pos[o+2]];
      const c=[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]], l=Math.hypot(...c)||1; fn.set(c.map((v)=>v/l), t*3);
      for (let v=0;v<3;v++){const k=key(o+v*3); if(!at.has(k))at.set(k,[]); at.get(k).push(t);} }
    const uniq = new Map(), P=[], N=[], I=new Uint32Array(n*3);
    for (let t=0;t<n;t++) for (let v=0;v<3;v++) { const i=t*9+v*3, k=key(i); let x=0,y=0,z=0;
      for (const u of at.get(k)) { const d=fn[t*3]*fn[u*3]+fn[t*3+1]*fn[u*3+1]+fn[t*3+2]*fn[u*3+2]; if (d>0.82){x+=fn[u*3];y+=fn[u*3+1];z+=fn[u*3+2];} }
      const l=Math.hypot(x,y,z)||1; x/=l;y/=l;z/=l; const q=k+`|${x.toFixed(2)},${y.toFixed(2)},${z.toFixed(2)}`; let id=uniq.get(q);
      if (id===undefined){id=P.length/3;uniq.set(q,id);P.push(pos[i],pos[i+1],pos[i+2]);N.push(x,y,z);} I[t*3+v]=id; }
    mesh.addPrimitive(doc.createPrimitive().setMaterial(m).setAttribute('POSITION', doc.createAccessor().setType('VEC3').setArray(new Float32Array(P)).setBuffer(buf)).setAttribute('NORMAL', doc.createAccessor().setType('VEC3').setArray(new Float32Array(N)).setBuffer(buf)).setIndices(doc.createAccessor().setType('SCALAR').setArray(I).setBuffer(buf)));
  }
  scene.addChild(doc.createNode(comp.id).setMesh(mesh)); made++;
}
await doc.transform(dedup(), prune(), reorder({ encoder: MeshoptEncoder }), quantize({ quantizePosition: 16, quantizeNormal: 8 }));
doc.createExtension(EXTMeshoptCompression).setRequired(true).setEncoderOptions({ method: EXTMeshoptCompression.EncoderMethod.FILTER });
await io.write(out, doc);
console.log({ components: made, trianglesBefore: before, trianglesAfter: after, MB: (fs.statSync(out).size / 1048576).toFixed(2) });
