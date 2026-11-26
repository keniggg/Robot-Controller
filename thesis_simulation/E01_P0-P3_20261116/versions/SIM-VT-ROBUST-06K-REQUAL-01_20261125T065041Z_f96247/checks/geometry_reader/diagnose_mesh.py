"""Check original STL corner order against transformed native indexed triangles."""
from pathlib import Path
import struct,json,sys
import numpy as np
from scipy.spatial import cKDTree
from collections import Counter
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'checks/base'))
from mesh_frames import rotation
info=json.loads((root/'qualification/primary/structure.json').read_bytes())['fields']
dtype=np.dtype([('normal','<f4',3),('vertex','<f4',(3,3)),('attr','<u2')])
outputs=[]
with np.load(root/'qualification/primary/mesh_arrays.npz',allow_pickle=False) as ar:
 for i,m in enumerate(info['meshes']):
    name=m['name']
    import csv
    mrow=next(r for r in csv.DictReader((root/'validators/basis/meshes.csv').open(encoding='utf-8-sig')) if r['mesh']==name)
    buf=(root/'sources/bench/assets'/mrow['file']).read_bytes()
    src=np.frombuffer(buf,dtype=dtype,offset=84)['vertex'].astype('f8')
    verts=ar['v_'+name];faces=ar['f_'+name]
    g=next(x for x in info['geometries'] if x['resource']==i and x['type']==7 and (x['contype'] or x['conaffinity']))
    t=np.array(g['pos_m'])
    v=verts.astype('f8')@rotation(g['quat']).T+t
    actual=v[faces];tol=8*np.finfo('f4').eps*max(np.max(abs(src)),np.max(abs(verts)),np.max(abs(t)),np.finfo('f4').tiny)
    err=np.minimum.reduce([np.linalg.norm(actual-np.roll(src,k,axis=1),axis=2).max(axis=1) for k in range(3)])
    flat,inv=np.unique(src.reshape(-1,3),axis=0,return_inverse=True)
    dist,index=cKDTree(flat).query(v)
    def bag(rows):return Counter(map(tuple,np.sort(rows,axis=1).tolist()))
    a,b=bag(index[faces]),bag(inv.reshape(-1,3))
    outputs.append(dict(name=name,faces=len(faces),source_unique=len(flat),compiled_vertices=len(v),surface_max_nearest=float(dist.max()),old_reader_unmatched=sum((a-b).values()),row_order_cyclic_fail=int((err>tol).sum()),row_order_cyclic_max=float(err.max()),original_rounding_tolerance=float(tol)))
print(json.dumps(outputs,indent=2))
