import sys, numpy as np, trimesh
s=trimesh.load(sys.argv[1],force='scene'); print('nodes',len(s.graph.nodes_geometry),[ (g,len(m.faces)) for g,m in s.geometry.items()][:5])
V=np.vstack([trimesh.transform_points(s.geometry[g].vertices,s.graph[n][0]) for n in s.graph.nodes_geometry for g in [s.graph[n][1]]])
lo,hi=V.min(0),V.max(0); print('raw size',hi-lo)
for u,k in(('m',39.3701),('mm',.0393701),('cm',.393701),('in',1)): print(u,np.round((hi-lo)*k,2))
