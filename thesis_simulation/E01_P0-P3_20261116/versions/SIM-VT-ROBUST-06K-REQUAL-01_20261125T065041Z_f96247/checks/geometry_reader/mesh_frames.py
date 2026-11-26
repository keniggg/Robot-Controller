"""Check compiled triangles in their owning body frame against original binary STL."""
import io,struct
import numpy as np
from evidence import ROOT,strict_json,sha,table,basis,require

def rotation(q):
    q=np.asarray(q,dtype='f8');require(q.shape==(4,) and np.isfinite(q).all() and abs(q@q-1)<1e-10,'UNIT_QUATERNION')
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def triangles(source,vertices,faces,q,t):
    n=struct.unpack_from('<I',source,80)[0];require(len(source)==84+50*n and n==len(faces),'TRIANGLE_COUNT')
    record=np.dtype([('normal','<f4',(3,)),('vertex','<f4',(3,3)),('attribute','<u2')])
    pts=np.frombuffer(source,dtype=record,count=n,offset=84)['vertex'].astype('f8')
    vertices=np.asarray(vertices);faces=np.asarray(faces)
    require(vertices.ndim==2 and vertices.shape[1]==3 and np.isfinite(vertices).all() and np.isfinite(pts).all() and
            faces.shape==(n,3) and faces.dtype.kind in 'iu' and np.min(faces)>=0 and np.max(faces)<len(vertices),'COMPILED_MESH_ARRAY')
    t=np.asarray(t,dtype='f8');transformed=vertices.astype('f8')@rotation(q).T+t
    atol=8*np.finfo('f4').eps*max(np.max(abs(pts)),np.max(abs(vertices)),np.max(abs(t)),np.finfo('f4').tiny)
    # STL stores oriented triangle soup. These frozen MJB meshes preserve face order.
    # Resolving every rounded vertex to just its nearest original coordinate can
    # combine distinct source vertices. Pair each indexed facet with its source
    # facet and check the three oriented corners, preserving multiplicity.
    actual=transformed[faces]
    errors=np.minimum.reduce([
        np.linalg.norm(actual-np.roll(pts,shift,axis=1),axis=2).max(axis=1)
        for shift in range(3)
    ])
    require(np.isfinite(errors).all() and np.all(errors<=atol),'ORIENTED_STL_FACETS')
    return float(errors.max()),float(atol)

def validate_frames(actual):
    b=(ROOT/'basis/structural_frames.json').read_bytes()
    require(sha(b)=='6f44024e6bfcd3a01fd144c3b0ff35907e11bc91e71b28776a87e4e6e007d898','FRAME_BASIS')
    ref=[f for f in strict_json(b)['body_and_inertial_records'] if f['tag']=='body']
    require(len(actual)==len(ref),'BODY_FRAME_COUNT')
    for c,f in zip(actual,ref):
        a=f['at'];body=next((n for k,n in reversed(f['parents']) if k=='body'),'world')
        require(c['name']==a['name'] and c['parent']==body,'BODY_HIERARCHY')
        pos=np.array(list(map(float,a.get('pos','0 0 0').split())));quat=np.array(list(map(float,a.get('quat','1 0 0 0').split())))
        require(np.array_equal(c['pos'],pos) and np.allclose(rotation(c['quat']),rotation(quat/np.linalg.norm(quat)),atol=1e-12,rtol=0),'BODY_FRAME')
def native_meshes(e,fields):
    g=fields['geometries']; info=[]
    with np.load(io.BytesIO(e.bytes('mesh_arrays')),allow_pickle=False) as arrays:
        for idx,r in enumerate(table(basis('meshes.csv'))):
            name=r['mesh'];raw=e.bytes('stl_'+name);require(sha(raw)==r['sha256'],'SOURCE_STL:'+name)
            attached=[x for x in g if x['type']==7 and x['resource']==idx and (x['contype'] or x['conaffinity'])]
            require(len(attached)==1,'MESH_ATTACHMENT:'+name)
            geom=attached[0];err,tol=triangles(raw,arrays['v_'+name],arrays['f_'+name],geom['quat'],geom['pos_m'])
            info.append([name,err,tol])
    return info
