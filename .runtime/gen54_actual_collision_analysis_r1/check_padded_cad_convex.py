#!/usr/bin/python3
"""Padded exact-finger convex hull versus unchanged frozen uncertain OBB."""
from analyze_receipts import *
from scipy.spatial import ConvexHull
from itertools import product
from tf.transformations import quaternion_from_matrix
ikenv=dict(globals())
extract(W/'.runtime/gen54_collision_geometry_r1/check_registered_ik_curve.py',{'rotlog','error','jacobian','solve'},ikenv)
solve=ikenv['solve']

def canonical_axes(axes):
    result=[];keys=set()
    for a in axes:
        n=np.linalg.norm(a)
        if n<1e-10:continue
        a=a/n;idx=np.argmax(np.abs(a))
        if a[idx]<0:a=-a
        key=tuple(np.round(a,11))
        if key not in keys:keys.add(key);result.append(a)
    return np.array(result)

def make_finger_hull(vertices,padding):
    raw=ConvexHull(vertices);rv=vertices[raw.vertices]
    offsets=np.array(list(product((-1.,1.),repeat=3)))*padding
    padded=(rv[:,None,:]+offsets[None,:,:]).reshape(-1,3)
    hull=ConvexHull(padded);v=padded[hull.vertices]
    faces=hull.equations[:,:3]
    edges=[]
    for tri in hull.simplices:
        for i,j in ((0,1),(1,2),(2,0)):edges.append(padded[tri[j]]-padded[tri[i]])
    normals=canonical_axes(faces);edge_directions=canonical_axes(edges)
    # Each entire source triangle lies in the original hull; every source
    # vertex translated by every L-infinity-padding corner lies in this hull.
    enlarged=(vertices[:,None,:]+offsets[None,:,:]).reshape(-1,3)
    containment=float(max(np.max(enlarged[i:i+1000]@hull.equations[:,:3].T+hull.equations[:,3])for i in range(0,len(enlarged),1000)))
    assert containment<1e-10
    return dict(vertices=v,face_normals=normals,edges=edge_directions,
        source_vertex_count=len(vertices),source_convex_vertex_count=len(rv),padded_vertex_count=len(v),
        padded_face_direction_count=len(normals),padded_edge_direction_count=len(edge_directions),
        every_original_vertex_plus_every_padding_corner_max_face_excess_m=containment,
        source_vertices_sha256=sha(np.asarray(vertices,dtype='<f8').tobytes()),padded_vertices_sha256=sha(np.asarray(v,dtype='<f8').tobytes()))

def hull_sat(hull,T,s):
    R=T[:3,:3];p=T[:3,3];vertices=hull['vertices']@R.T+p
    normals=hull['face_normals']@R.T;edges=hull['edges']@R.T
    cross=np.cross(edges[:,None,:],s.rotation.T[None,:,:]).reshape(-1,3)
    axes=canonical_axes(np.concatenate((normals,s.rotation.T,cross),axis=0))
    vp=vertices@axes.T;lo=vp.min(0);hi=vp.max(0)
    center=s.center@axes.T;radius=np.abs(axes@s.rotation)@(s.size/2)
    targetlo=center-radius;targethi=center+radius
    overlaps=np.minimum(hi-targetlo,targethi-lo)
    i=int(np.argmin(overlaps));axis=axes[i]
    return dict(overlap=bool(np.all(overlaps>=-1e-9)),minimum_sat_overlap_m=float(overlaps[i]),
        separating_axis_base=axis,convex_finger_projection_m=[float(lo[i]),float(hi[i])],
        uncertain_target_projection_m=[float(targetlo[i]),float(targethi[i])],axis_count=len(axes),
        Euclidean_separation_lower_bound_m=max(0.,float(-overlaps[i])))

def main():
    started=time.perf_counter();cpu=time.process_time()
    ip=OUT/'immutable_receipts_geometry_r1.json';ir=json.loads(ip.read_bytes())
    fp=OUT/'existing_family_height_endpoints_r1.json';families=json.loads(fp.read_bytes())
    base=load_ref(ir['rows'][0]['receipt_reference']);opening=base['opening_m']
    fk=guard.SerialUrdfFk(base['model']['xml'],base['checked_curve']['joint_names'])
    s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in base['scene'].items()})
    g=gg.GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in base['config']['evaluated_gripper'].items()})
    test=C/'src/alicia_flexible_grasp_supervisor/tests/test_gripper_geometry.py'
    cenv=extract(test,{'rotation_from_rpy','xml_vector','binary_stl_vertices','finger_cad_vertices_tool','_active_urdf_finger_vertices_at_public_position'},dict(np=np,struct=struct))
    up=W/'src/arm-mujoco/synriard/urdf/Alicia_D_v5_6/Alicia_D_v5_6_gripper_50mm.urdf';robot=ET.parse(str(up)).getroot()
    oldcad=json.loads((V/'gen54_collision_geometry_r1/cad_contract.json').read_bytes());assert sha(up.read_bytes())==oldcad['urdf_sha256']
    for p,h in oldcad['meshes'].items():assert sha(Path(p).read_bytes())==h
    padding=np.asarray(gg.ANALYTICAL_FINGER_BOX_PADDING_XYZ_M)/2
    assert np.array_equal(padding,np.array([.0006,.0006,.0006]))
    hulls={};active_evidence=None
    union_active=len(sys.argv)>1 and sys.argv[1]=='union_active'
    if union_active:
        active_path=W/'src/real-arm/alicia_d_descriptions/urdf/alicia_duo_with_gripper.urdf'
        active=ET.fromstring(base['model']['xml']);localactive=ET.parse(str(active_path)).getroot()
        contracts=[]
        for tag,name in [('joint','Joint6_to_gripper_base'),('joint','Grasp2tool'),('joint','left_finger'),('joint','right_finger'),('link','Link7'),('link','Link8')]:
            ae=active.find("./%s[@name='%s']"%(tag,name));le=localactive.find("./%s[@name='%s']"%(tag,name))
            def canonical(el):return dict(tag=el.tag,attributes=dict(el.attrib),children=[canonical(child)for child in el])
            ac,lc=canonical(ae),canonical(le);assert ac==lc,(tag,name)
            contracts.append(ac)
        meshes={}
        for link in ('Link7','Link8'):
            cs=active.findall("./link[@name='%s']/collision"%link);assert len(cs)==1
            mesh=cs[0].find('geometry/mesh');assert mesh is not None
            assert np.array_equal(np.fromstring(mesh.attrib.get('scale','1 1 1'),sep=' '),np.ones(3))
            name=mesh.attrib['filename'];prefix='package://alicia_d_descriptions/';assert name.startswith(prefix)
            mp=active_path.parents[1]/name[len(prefix):];meshes[str(mp)]=sha(mp.read_bytes())
        tool_origin=cenv['xml_vector'](active.find("./joint[@name='Grasp2tool']/origin"),'xyz')
        assert np.array_equal(cenv['xml_vector'](active.find("./joint[@name='Grasp2tool']/origin"),'rpy'),np.zeros(3))
        active_evidence=dict(receipt_robot_description_sha256=base['model']['sha256'],local_active_URDF_path=str(active_path),local_active_URDF_sha256=sha(active_path.read_bytes()),
            canonical_collision_subtree_and_fixed_tool_chain_equal=True,contracts=contracts,mesh_sha256=meshes,
            public_opening_value_used_without_rescaling_m=opening,reference_physical_total_gap_input_m=opening)
    for joint,body,sign in [('left_finger','right_finger',-1),('right_finger','left_finger',1)]:
        vertices=cenv['finger_cad_vertices_tool'](robot,up,joint,sign*(.05-opening)/2)
        if union_active:
            active_joint='left_finger'if body=='left_finger'else'right_finger'
            av=cenv['_active_urdf_finger_vertices_at_public_position'](active,active_path,active_joint,opening)-tool_origin
            active_evidence[body]=dict(active_joint=active_joint,reference_joint=joint,active_vertex_min_tool_m=av.min(0),active_vertex_max_tool_m=av.max(0),
                reference_vertex_min_tool_m=vertices.min(0),reference_vertex_max_tool_m=vertices.max(0),active_vertices_sha256=sha(np.asarray(av,dtype='<f8').tobytes()))
            vertices=np.concatenate((vertices,av),axis=0)
        hulls[body]=make_finger_hull(vertices,padding)
    def check(T):
        results={name:hull_sat(h,T,s)for name,h in hulls.items()}
        return dict(fingers=results,all_fingers_separated=all(not r['overlap']for r in results.values()))
    rows=[]
    for row in ir['rows']:
        d=load_ref(row['receipt_reference']);bias=np.array(d['following_sample']['sdk_positions_rad'])-np.array(d['following_sample']['accepted_positions_rad'])
        q=np.array(d['checked_curve']['points'][-1]['positions']);nom=fk(q-bias);cmd=fk(q)
        result=dict(kind='recorded_receipt_terminal',plan_id=row['plan_id'],receipt_reference=row['receipt_reference'],nominal=check(nom),command=check(cmd))
        result['both_references_fingers_separated']=result['nominal']['all_fingers_separated']and result['command']['all_fingers_separated'];rows.append(result)
        print(json.dumps(dict(plan_id=row['plan_id'],both=result['both_references_fingers_separated'],command=[(name,r['minimum_sat_overlap_m']*1000)for name,r in result['command']['fingers'].items()])),flush=True)
    for family in families['rows']:
        for probe in family.get('endpoint_probes',[]):
            if probe['label'] not in ('production_height_3','legal_upper_interior'):continue
            if not probe['ik_ok']:continue
            result=dict(kind='existing_family_legal_height_terminal',audit_row_index=family['audit_row_index'],track_id=family['track_id'],recheck_variant_index=family['recheck_variant_index'],
                label=probe['label'],height_delta_m=probe['delta_m'],existing_physical_gate_ok=probe['physical_gate']['ok'],existing_height_margin_ok=probe['height_margin']['ok'],
                nominal=check(np.array(probe['nominal']['T_base_tool'])),command=check(np.array(probe['command']['T_base_tool'])))
            result['both_references_fingers_separated']=result['nominal']['all_fingers_separated']and result['command']['all_fingers_separated'];rows.append(result)
            print(json.dumps(dict(track=family['track_id'],variant=family['recheck_variant_index'],height=probe['label'],both=result['both_references_fingers_separated'],command=[(name,r['minimum_sat_overlap_m']*1000)for name,r in result['command']['fingers'].items()])),flush=True)
    report=dict(kind='GEN54_actual_exact_CAD_Linf_padded_convex_hull_counterexamples',diagnostic_only=True,execution_authorized=False,production_source_modified=False,
        source_path=str(ip),source_sha256=sha(ip.read_bytes()),family_path=str(fp),family_sha256=sha(fp.read_bytes()),CAD_urdf_sha256=sha(up.read_bytes()),CAD_mesh_sha256=oldcad['meshes'],
        original_fixed_padding_each_tool_axis_each_side_m=padding,opening_m=opening,target_scene=base['scene'],active_reference_union=union_active,active_evidence=active_evidence,
        hulls={k:{n:v for n,v in h.items()if n not in ('vertices','face_normals','edges')}for k,h in hulls.items()},
        full_hull_replay={k:{n:v for n,v in h.items()if n in ('vertices','face_normals','edges')}for k,h in hulls.items()},
        rows=rows,terminal_dual_separation_count=sum(r['both_references_fingers_separated']for r in rows),
        no_continuous_path_certificate_claimed=True,raw_command_is_not_actual_feedback=True,guard_denied_attempts=attempts,
        elapsed_wall_sec=time.perf_counter()-started,elapsed_cpu_sec=time.process_time()-cpu)
    p=OUT/('padded_active_reference_union_convex_terminal_r1.json'if union_active else'padded_CAD_convex_terminal_r1.json');p.write_text(json.dumps(report,ensure_ascii=False,indent=2,default=serial)+'\n');print('OUTPUT',p,'SHA256',sha(p.read_bytes()),flush=True)
if __name__=='__main__':main()
