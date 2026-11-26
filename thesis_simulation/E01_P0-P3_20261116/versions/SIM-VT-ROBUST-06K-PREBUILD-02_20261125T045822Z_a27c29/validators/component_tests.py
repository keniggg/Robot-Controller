"""Small non-native fixtures for frame, topology and failure-boundary checks."""
import json,struct,sys
from pathlib import Path
import numpy as np
from evidence import ROOT,object_bytes,strict_json
from mesh_frames import triangles,validate_frames
def main(out):
    v=np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]])
    f=np.array([[0,1,2],[0,1,3]],dtype='int32')
    raw=bytes(80)+struct.pack('<I',2)+b''.join(struct.pack('<12fH',0,0,0,*v[t].ravel(),0) for t in f)
    src=strict_json((ROOT/'basis/structural_frames.json').read_bytes())
    frames=[]
    for row in src['body_and_inertial_records']:
        if row['tag']!='body':continue
        a=row['at'];q=np.array(list(map(float,a.get('quat','1 0 0 0').split())))
        frames.append(dict(name=a['name'],parent=next((n for k,n in reversed(row['parents']) if k=='body'),'world'),
                            pos=list(map(float,a.get('pos','0 0 0').split())),quat=(q/np.linalg.norm(q)).tolist()))
    cases=[]
    def test(key,fn,expected):
        try:fn();res='ACCEPTED'
        except ValueError as ex:res=str(ex)
        cases.append(dict(id=key,expected=expected,observed=res,**{'pass':expected==res}))
    test('mesh_roundtrip',lambda:triangles(raw,v[:,::-1][:,::-1],f[::-1],[1,0,0,0],[0,0,0]),'ACCEPTED')
    test('mesh_transform_shift',lambda:triangles(raw,v,f,[1,0,0,0],[.01,0,0]),'MESH_BODY_FRAME_ERROR')
    test('mesh_connectivity_replaced',lambda:triangles(raw,v,f[[0,0]],[1,0,0,0],[0,0,0]),'MESH_TRIANGLE_TOPOLOGY')
    test('frozen_body_frame_arithmetic',lambda:validate_frames(frames),'ACCEPTED')
    mod=[dict(a) for a in frames];mod[-1]['pos']=[.01,0.,0.]
    test('moving_boundary_frame',lambda:validate_frames(mod),'BODY_FRAME')
    out.open('xb').write(object_bytes(cases));return not all(r['pass'] for r in cases)
if __name__=='__main__':sys.exit(main(Path(sys.argv[1])))
