# independent of the app's colliders: raw CAD triangles vs the robot box, by triangle clipping
import sys, json, numpy as np, trimesh
s=trimesh.load(sys.argv[1],force='scene'); f=json.load(open('public/field/field.json')); 
V=[]
for n in s.graph.nodes_geometry:
    M,g=s.graph[n]; m=s.geometry[g].copy(); m.apply_transform(M); v=m.vertices/0.0254; w=np.c_[72+v[:,0],72-v[:,2],v[:,1]]; V.append((n,g,w[m.faces]))
def clip(P,ax,lim,sg):
    out=[]
    for i in range(len(P)):
        a,b=P[i],P[(i+1)%len(P)]; da,db=sg*(lim-a[ax]),sg*(lim-b[ax])
        if da>=0: out.append(a)
        if da*db<0: out.append(a+(b-a)*da/(da-db))
    return out
def depth(x0,x1,y0,y1,z1):
    best={}
    for n,g,T in V:
        k=(T[:,:,0].min(1)<x1)&(T[:,:,0].max(1)>x0)&(T[:,:,1].min(1)<y1)&(T[:,:,1].max(1)>y0)&(T[:,:,2].min(1)<z1)&(T[:,:,2].max(1)>0.3)
        for t in T[k]:
            P=list(t)
            for ax,l,sg in((0,x1,1),(0,x0,-1),(1,y1,1),(1,y0,-1),(2,z1,1),(2,0.3,-1)):
                P=clip(P,ax,l,sg)
                if len(P)<3: break
            if len(P)>=3: best[n]=max(best.get(n,-9),x1-min(p[0] for p in P))
    return best
# BlueThreeTip path5 drives down x=84.8 at heading 180; 17 long x 15 wide
for L in (17,18):
  for h in (4,8,12,18):
    r=max((max(depth(84.8-L/2,84.8+L/2,y-7.5,y+7.5,h).items(),key=lambda q:q[1],default=('none',0)) for y in range(45,101,6)),key=lambda q:q[1]); print('length',L,'height',h,'deepest overlap %.2f in'%r[1],r[0][:50])
print('pollen centers',[ (c['name'],[round(v,1) for v in c['center']]) for c in f['components'] if c['category']=='pollen'][:6])
