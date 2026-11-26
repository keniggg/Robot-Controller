#!/usr/bin/python3
"""Separate padded-box, actual CAD-envelope, and measured-point residuals."""
from check_registered_ik_curve import *
from quantify_command_geometry import minimum_sat
from itertools import product
import struct,xml.etree.ElementTree as ET
from alicia_flexible_grasp.grasp import gripper_geometry as gg

def triangle_box_hits(triangles,half):
    good=np.all(np.max(triangles,axis=1)>=-half-1e-12,axis=1)&np.all(np.min(triangles,axis=1)<=half+1e-12,axis=1)
    tr=triangles[good]
    if not len(tr):return 0
    edges=np.stack((tr[:,1]-tr[:,0],tr[:,2]-tr[:,1],tr[:,0]-tr[:,2]),axis=1)
    normal=np.cross(edges[:,0],edges[:,1])[:,None,:]
    cross=np.cross(edges[:,:,None,:],np.eye(3)[None,None,:,:]).reshape(len(tr),9,3)
    axes=np.concatenate((normal,cross),axis=1)
    proj=np.einsum('nvi,nai->nva',tr,axes);radius=np.abs(axes)@half
    separated=np.any((proj.min(axis=1)>radius+1e-12)|(proj.max(axis=1)<-radius-1e-12),axis=1)
    return int(np.count_nonzero(~separated))

def main():
    source=OUT/'height_joint_window_actual_api.json';data=json.loads(source.read_bytes())
    ref=data['original_receipt_reference'];case=json.loads(gzip.decompress((Path(ref['store_root'])/ref['relative_path']).read_bytes()))
    fk=guard.SerialUrdfFk(case['model']['xml'],case['checked_curve']['joint_names'])
    s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in case['scene'].items()})
    g=GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in case['config']['evaluated_gripper'].items()})
    audit=json.loads(Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053/keyframes_audits/a3a4b24421979d13d6476f94154d120580ae6efa04e22a313953a8774baad38e.json').read_bytes())
    sr=audit['multiview_surface']['fused_scene_geometry']['surface_replay']['references']['reference'];zb=(Path(sr['store_root'])/sr['relative_path']).read_bytes();raw=gzip.decompress(zb)
    assert sha(zb)==sr['gzip_sha256']and sha(raw)==sr['object_sha256'];points=np.array(json.loads(raw)['points_base'])
    test=C/'src/alicia_flexible_grasp_supervisor/tests/test_gripper_geometry.py'
    funcs={'rotation_from_rpy','xml_vector','binary_stl_vertices','finger_cad_vertices_tool'}
    nodes=[n for n in ast.parse(test.read_text()).body if isinstance(n,ast.FunctionDef)and n.name in funcs]
    env=dict(np=np,struct=struct);exec(compile(ast.Module(body=nodes,type_ignores=[]),str(test),'exec'),env)
    up=W/'src/arm-mujoco/synriard/urdf/Alicia_D_v5_6/Alicia_D_v5_6_gripper_50mm.urdf';robot=ET.parse(str(up)).getroot()
    cadrecord=json.loads((OUT/'cad_contract.json').read_bytes());assert sha(up.read_bytes())==cadrecord['urdf_sha256']
    for path,h in cadrecord['meshes'].items():assert sha(Path(path).read_bytes())==h
    opening=data['opening_m'];cad={}
    for joint,body,sign in [('left_finger','right_finger',-1),('right_finger','left_finger',1)]:
        cad[body]=env['finger_cad_vertices_tool'](robot,up,joint,sign*(.05-opening)/2)
    rows=[];Q=2*math.pi/4096
    for row in data['rows']:
        if not row.get('both_nominal_and_command_continuous_pass'):continue
        q=np.array(row['nominal_curve_positions_rad'][-1]);results=[]
        for counts in [.5,1.]:
            failures=[]
            for signs in product((-1.,1.),repeat=6):
                actual=q+counts*Q*np.array(signs);T=fk(actual);R=T[:3,:3]
                for name,c,sz in gg._stage_boxes(T,g,opening,'y','z'):
                    if name not in cad or not gg._obb_overlap(c,R,sz,s.center,s.rotation,s.size):continue
                    v=cad[name];lo=v.min(0);hi=v.max(0);mc=T[:3,3]+R@((hi+lo)/2);ms=hi-lo
                    rawsz=sz-gg.ANALYTICAL_FINGER_BOX_PADDING_XYZ_M
                    pp=(points-c)@R;mp=(points-T[:3,3])@R
                    mesh_aabb_overlap=gg._obb_overlap(mc,R,ms,s.center,s.rotation,s.size)
                    vv=(v@R.T+T[:3,3]-s.center)@s.rotation
                    hits=triangle_box_hits(vv.reshape(-1,3,3),s.size/2)if mesh_aabb_overlap else 0
                    failures.append(dict(body=name,signs=signs,residual_rad=(actual-q),
                        padded_sat=minimum_sat(c,R,sz,s.center,s.rotation,s.size),
                        raw_analytic_box_sat=minimum_sat(c,R,rawsz,s.center,s.rotation,s.size),
                        exact_CAD_AABB_sat=minimum_sat(mc,R,ms,s.center,s.rotation,s.size),
                        exact_CAD_AABB_overlaps_target=mesh_aabb_overlap,exact_mesh_surface_triangles_intersecting_target_obb=hits,
                        observed_points_inside_padded_box=int(np.all(np.abs(pp)<=sz/2,axis=1).sum()),
                        observed_points_inside_raw_analytic_box=int(np.all(np.abs(pp)<=rawsz/2,axis=1).sum()),
                        observed_points_inside_exact_CAD_AABB=int(np.all((mp>=lo)&(mp<=hi),axis=1).sum())))
            results.append(dict(counts_each_axis=counts,failed_corners=len({tuple(f['signs'])for f in failures}),failures=failures,
                any_CAD_AABB_overlap=any(f['exact_CAD_AABB_overlaps_target']for f in failures),
                any_exact_mesh_surface_target_intersection=any(f['exact_mesh_surface_triangles_intersecting_target_obb']for f in failures),
                any_observed_point_inside_exact_CAD_AABB=any(f['observed_points_inside_exact_CAD_AABB']for f in failures)))
        rows.append(dict(source_index=row['source_index'],variant_index=row['variant_index'],angle_deg=row['angle_deg'],probes=results))
    result=dict(kind='GEN54_actual_height_api_residual_CAD_depth',source_path=str(source),source_sha256=sha(source.read_bytes()),
        diagnostic_only=True,execution_authorized=False,real_grasp_success=False,CAD_urdf_sha256=sha(up.read_bytes()),CAD_meshes=cadrecord['meshes'],
        source_reference=sr,rows=rows,notes=['A CAD AABB overlap alone is not a proof of solid mesh intersection.',
        'A CAD envelope separating axis proves the contained mesh is disjoint from the target OBB.',
        'Measured point absence does not establish unobserved target occupancy.',
        'These are finite endpoint residual counterexamples, not physical feedback or a continuous uncertainty certificate.'],guard_denied_attempts=attempts)
    p=OUT/'actual_api_residual_CAD_depth.json';p.write_text(json.dumps(result,indent=2,default=serial)+'\n')
    print('OUTPUT',p,'SHA256',sha(p.read_bytes()))
    for row in rows:
        print(row['source_index'],row['variant_index'],[(p['counts_each_axis'],p['failed_corners'],p['any_CAD_AABB_overlap'],p['any_exact_mesh_surface_target_intersection'],max([f['padded_sat']['overlap_m']for f in p['failures']]+[0.]),min([f['exact_CAD_AABB_sat']['overlap_m']for f in p['failures']]+[0.]))for p in row['probes']])
if __name__=='__main__':main()
