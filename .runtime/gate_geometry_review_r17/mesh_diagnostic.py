"""Offline diagnostic only: immutable receipts, no ROS import or I/O."""
import argparse
import gzip
import hashlib
import importlib.util
import itertools
import json
import os
from pathlib import Path
import struct
import sys
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def module(path):
    spec = importlib.util.spec_from_file_location('independent_cad', path)
    m = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = m
    spec.loader.exec_module(m)
    return m


def fk(xml, names, q):
    root = ET.fromstring(xml)
    by_child = {j.find('child').get('link'):j for j in root.findall('joint')}
    chain=[]
    child='tool0'
    while child != 'base_link':
        j=by_child[child]
        chain.append(j)
        child=j.find('parent').get('link')
    T=np.eye(4)
    for j in chain[::-1]:
        org=j.find('origin')
        O=np.eye(4)
        if org is not None:
            O[:3,3]=np.fromstring(org.get('xyz','0 0 0'),sep=' ')
            O[:3,:3]=Rotation.from_euler('xyz',np.fromstring(org.get('rpy','0 0 0'),sep=' ')).as_dcm()
        T=T@O
        if j.get('type')=='revolute':
            axis=np.fromstring(j.find('axis').get('xyz','1 0 0'),sep=' ')
            axis=axis/np.linalg.norm(axis)
            T[:3,:3]=T[:3,:3]@Rotation.from_rotvec(axis*q[names.index(j.get('name'))]).as_dcm()
        else:
            assert j.get('type')=='fixed'
    return T


def triangles(cad, assets, xml, urdf_path, joint_name, q_zero, slope, opening):
    root=ET.fromstring(xml)
    j=root.find("./joint[@name='%s']"%joint_name)
    collision=root.find("./link[@name='%s']/collision"%j.find('child').get('link'))
    filename=collision.find('geometry/mesh').get('filename')
    if filename.startswith('package://alicia_d_descriptions/'):
        relative='src/real-arm/alicia_d_descriptions/'+filename.split('package://alicia_d_descriptions/')[1]
    else:
        relative=str(((cad._ROOT/urdf_path).parent/filename).resolve().relative_to(cad._ROOT))
    raw=assets[relative]
    count=struct.unpack_from('<I',raw,80)[0]
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
    tri=np.frombuffer(raw,dtype=dtype,count=count,offset=84)['vertices'].astype(float)
    jr,cr=cad._rpy(j.find('origin')),cad._rpy(collision.find('origin'))
    jo,co=cad._xyz(j.find('origin'),'xyz'),cad._xyz(collision.find('origin'),'xyz')
    axis=cad._xyz(j.find('axis'),'xyz')
    tool=root.find("./joint[@name='Grasp2tool']/origin")
    tr,to=cad._rpy(tool),cad._xyz(tool,'xyz')
    result=((tri@cr.T+co+(q_zero+slope*opening)*axis)@jr.T+jo-to)@tr
    return result,relative


def tri_box(tri, half):
    # Exact finite SAT for each triangle against an axis-aligned box.
    edges=np.roll(tri,-1,axis=1)-tri
    normal=np.cross(edges[:,0],edges[:,1])
    cross=np.cross(edges[:,:,None,:],np.eye(3)[None,None,:,:]).reshape(-1,9,3)
    axes=np.concatenate((np.broadcast_to(np.eye(3),(len(tri),3,3)),normal[:,None,:],cross),axis=1)
    norms=np.linalg.norm(axes,axis=2)
    valid=norms>1e-14
    axes=axes/np.where(valid,norms,1.)[:,:,None]
    proj=np.einsum('nvc,nac->nav',tri,axes)
    rad=np.abs(axes)@half
    gap=np.maximum(proj.min(axis=2)-rad,-rad-proj.max(axis=2))
    gap[~valid]=-np.inf
    maxgap=gap.max(axis=1)
    return np.flatnonzero(maxgap<=1e-12),maxgap


def clipped_triangle(tri,half):
    p=[a.copy() for a in tri]
    for dim in range(3):
        for sign in (-1.,1.):
            output=[]
            for a,b in zip(p,p[1:]+p[:1]):
                va=sign*a[dim]-half[dim]
                vb=sign*b[dim]-half[dim]
                if va<=1e-12:output.append(a)
                if (va<0.)!=(vb<0.):output.append(a+(b-a)*va/(va-vb))
            p=output
            if not p:return []
    return np.array(p)


def hull_sat(vertices, T, center, target_r, half, padding=0.):
    # Complete SAT axes of the padded convex hull versus target OBB.
    if padding:
        vertices=(vertices[:,None,:]+padding*np.array(list(itertools.product((-1.,1.),repeat=3)))[None,:,:]).reshape(-1,3)
    h=ConvexHull(vertices)
    faces=h.equations[:,:3]
    hs=h.simplices
    edgeids=np.unique(np.sort(np.concatenate([hs[:,[0,1]],hs[:,[1,2]],hs[:,[2,0]]]),axis=1),axis=0)
    edges=vertices[edgeids[:,1]]-vertices[edgeids[:,0]]
    edge_norm=np.linalg.norm(edges,axis=1)
    edges=edges[edge_norm>1e-13]/edge_norm[edge_norm>1e-13,None]
    axes=np.concatenate([faces@T[:3,:3].T,target_r.T,np.cross((edges@T[:3,:3].T)[:,None,:],target_r.T[None,:,:]).reshape(-1,3)])
    norm=np.linalg.norm(axes,axis=1)
    axes=axes[norm>1e-12]/norm[norm>1e-12,None]
    axes=np.unique(np.round(axes,12),axis=0)
    localaxes=axes@T[:3,:3]
    lo=[];hi=[]
    for start in range(0,len(axes),128):
        value=vertices[h.vertices]@localaxes[start:start+128].T
        lo.extend(value.min(axis=0));hi.extend(value.max(axis=0))
    lo=np.array(lo);hi=np.array(hi)
    mid=axes@(center-T[:3,3]);rad=np.abs(axes@target_r)@half
    gaps=np.maximum(mid-rad-hi,lo-mid-rad)
    k=int(np.argmax(gaps))
    return dict(separated=bool(gaps[k]>1e-9),max_signed_gap_m=float(gaps[k]),axis_base=axes[k].tolist(),axis_count=len(axes))


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--receipts',required=True);p.add_argument('--output',required=True)
    args=p.parse_args(); W=Path(args.workspace);out=Path(args.output)
    assert not out.exists(), 'never overwrite evidence'
    started=time.time();cpu=time.process_time()
    cadpath=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/finger_cad_separation.py'
    cad=module(cadpath);assets=cad._validated_assets()
    rows=[];sources={};surfaces={}
    for f in sorted(Path(args.receipts).glob('sha256/*/*.json.gz')):
        compressed=f.read_bytes();raw=gzip.decompress(compressed)
        sha=hashlib.sha256(raw).hexdigest();assert sha==f.name.split('.')[0]
        sources[str(f)]=dict(compressed_sha256=hashlib.sha256(compressed).hexdigest(),raw_sha256=sha)
        d=json.loads(raw)
        if d['kind']=='frozen_contact_surface':surfaces[d['coordinate_frame']]=d
        else:rows.append((sha,d))
    results=[]
    for sha,d in rows:
        for filename,expected in d['config']['replay_source_sha256'].items():
            candidates=list((W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp').rglob(filename))
            assert len(candidates)==1
            assert hashlib.sha256(candidates[0].read_bytes()).hexdigest()==expected
        model=cad.load_finger_cad_model(d['model']['xml']);assert model
        assert hashlib.sha256(d['model']['xml'].encode()).hexdigest()==d['model']['sha256']
        body=d['first_failed_sample']['body']; opening=d['opening_m']
        spec=(('active',cad._ACTIVE_URDF,'left_finger' if body=='left_finger' else 'right_finger',0.,-1. if body=='left_finger' else 1.),
              ('reference',cad._REFERENCE_URDF,'right_finger' if body=='left_finger' else 'left_finger',.025 if body=='left_finger' else -.025,-.5 if body=='left_finger' else .5))
        mesh=[]
        for index,(name,path,j,qzero,slope) in enumerate(spec):
            xml=assets[path].decode();t,asset=triangles(cad,assets,xml,path,j,qzero,slope,opening)
            expected=model._body_components(body)[index]
            unique=np.unique(t.reshape(-1,3),axis=0)
            np.testing.assert_allclose(np.sort(unique,axis=0),np.sort(expected.vertices_at_zero+opening*expected.velocity_per_opening,axis=0),rtol=0,atol=1e-14)
            mesh.append((name,t,asset))
        q=np.array(d['first_failed_sample']['joint_positions_rad']);f=d['following_sample']
        bias=np.array(f['sdk_positions_rad'])-f['accepted_positions_rad']
        scene=d['scene'];center=np.array(scene['center']);R=np.array(scene['rotation']);half=np.array(scene['size'])/2
        cmdT=fk(d['model']['xml'],d['checked_curve']['joint_names'],q)
        delta=float(np.max(np.abs(cmdT-d['first_failed_sample']['T_base_tool0'])));assert delta<1e-12
        row=dict(sha256=sha,plan_id=d['binding']['plan_id'],body=body,source_stamp_ns=scene['source_ns'],
            sdk_minus_encoder_rad=bias.tolist(),opening_m=opening,independent_fk_max_difference=delta,
            support_clearance_m=d['first_failed_sample']['support_clearance_m'],curves={})
        for cname,qvalue in [('recorded_command',q),('nominal_constant_bias_reconstruction',q-bias)]:
            T=fk(d['model']['xml'],d['checked_curve']['joint_names'],qvalue)
            proof=model.separation(body,opening,T,center,R,half*2.)
            r=dict(T_base_tool=T.tolist(),original_union_proof=proof,mesh_tests=[])
            for name,t,asset in mesh:
                base=t@T[:3,:3].T+T[:3,3]
                target=(base-center)@R
                hit,gaps=tri_box(target,half)
                witnesses=[]
                for i in hit[:3]:
                    poly=clipped_triangle(target[i],half)
                    if len(poly):
                        b=poly@R.T+center
                        witnesses.append(dict(triangle_index=int(i),polygon_target_m=poly.tolist(),polygon_base_m=b.tolist(),vertices_base_m=base[i].tolist()))
                verts=np.unique(t.reshape(-1,3),axis=0)
                item=dict(component=name,asset=asset,triangle_count=len(t),raw_triangle_box_hit_count=len(hit),
                    raw_triangle_hit_indices=hit.tolist(),clipped_intersection_witnesses=witnesses,
                    bounds_tool_m=[verts.min(axis=0).tolist(),verts.max(axis=0).tolist()],
                    raw_convex_hull=hull_sat(verts,T,center,R,half),
                    padded_convex_hull=hull_sat(verts,T,center,R,half,.0006))
                r['mesh_tests'].append(item)
            row['curves'][cname]=r
        nt=np.array(row['curves']['nominal_constant_bias_reconstruction']['T_base_tool']);ct=cmdT
        row['command_minus_nominal_translation_m']=(ct[:3,3]-nt[:3,3]).tolist()
        row['command_minus_nominal_translation_norm_m']=float(np.linalg.norm(ct[:3,3]-nt[:3,3]))
        row['command_minus_nominal_rotation_rad']=float(np.linalg.norm(Rotation.from_dcm(nt[:3,:3].T@ct[:3,:3]).as_rotvec()))
        results.append(row)
        print(json.dumps(dict(sha=sha[:12],body=body,shift_mm=[round(1000*v,3) for v in row['command_minus_nominal_translation_m']],
            variants={name:dict(union_separated=r['original_union_proof']['separated'],union_gap_mm=1000*r['original_union_proof']['gap_m'],
              components=[dict(name=m['component'],raw_tri_hits=m['raw_triangle_box_hit_count'],raw_hull_gap_mm=1000*m['raw_convex_hull']['max_signed_gap_m'],padded_hull_gap_mm=1000*m['padded_convex_hull']['max_signed_gap_m']) for m in r['mesh_tests']]) for name,r in row['curves'].items()})),flush=True)
    data=dict(schema=1,diagnostic_only=True,execution_authorized=False,physical_success=False,
        limitations=['Triangles are intersected with conservative target OBB, not measured object volume.',
        'Nominal endpoint is explicitly reconstructed by subtracting recorded constant SDK-minus-encoder bias.',
        'A convex hull overlap is not proof of mesh overlap; a mesh/OBB intersection is not physical contact proof.'],
        sources=sources,script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        resource=dict(cpu_affinity=sorted(os.sched_getaffinity(0)),elapsed_s=time.time()-started,cpu_s=time.process_time()-cpu),results=results)
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(data,ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print('OUTPUT_SHA256',hashlib.sha256(out.read_bytes()).hexdigest(),flush=True)


if __name__=='__main__':main()
