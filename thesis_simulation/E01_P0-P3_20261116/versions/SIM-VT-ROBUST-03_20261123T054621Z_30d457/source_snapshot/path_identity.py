"""Read-only ROBUST-02 B path and archived native distance queries; no simulator import."""
import csv, gzip, hashlib, importlib.util, io, itertools, json
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
D = Path(__file__).resolve().parents[1]
V = D.parent
P = V / 'SIM-VT-ROBUST-02_20261123T031125Z_069836'
R = V / 'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
O = V / 'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
RE = V / 'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
FIELDS = ['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
def sha(f):
    h = hashlib.sha256()
    with f.open('rb') as stream:
        for blk in iter(lambda:stream.read(1024*1024),b''): h.update(blk)
    return h.hexdigest()
def jsonfile(f): return json.loads(f.read_text())
def rows(f):
    with (gzip.open(f, 'rt', encoding='utf-8-sig') if f.suffix=='.gz' else f.open(encoding='utf-8-sig')) as h:
        return list(csv.DictReader(h))
def save(path, value):
    if not isinstance(value,str): value=json.dumps(value,ensure_ascii=False,allow_nan=False,indent=2)+'\n'
    target=D/path
    target.write_text(value)
def csvout(path, record):
    stream=io.StringIO(); w=csv.DictWriter(stream,list(record[0]));w.writeheader();w.writerows(record);save(path,stream.getvalue())
def index(base):
    return dict((line.split('  ',1)[1],line.split('  ',1)[0]) for line in (base/'SHA256SUMS').read_text().splitlines() if line.strip())
def pose(rot=np.eye(3),translation=(0,0,0)):
    T=np.eye(4);T[:3,:3]=rot;T[:3,3]=translation;return T
def num(s): return np.fromstring(s,sep=' ')
def quat(q):return Rotation.from_quat(np.roll(np.asarray(q),-1)).as_dcm()
def body(node):
    return pose(quat(num(node.get('quat','1 0 0 0'))),num(node.get('pos','0 0 0')))
def vlist(a):return json.dumps(np.asarray(a).tolist(),separators=(',',':'))
def arrays_sha(q):
    return hashlib.sha256(np.ascontiguousarray(q).tobytes()).hexdigest()
def main():
    manifest=index(P)
    parent=[]
    for name,expected in manifest.items():
        f=P/name; actual=sha(f)
        parent.append(dict(path=name,expected_sha256=expected,readback_sha256=actual,bytes=f.stat().st_size,match=actual==expected))
    csvout('path_binding/parent_sha_readback.csv',parent)
    assert all(x['match'] for x in parent)
    indexes={P:manifest,R:index(R),O:index(O),RE:index(RE)}
    ext={}
    def source(base,path):
        f=base/path;expected=indexes[base][path];actual=sha(f);assert expected==actual,str(f)
        ext[str(f)]=actual;return f
    obs=jsonfile(source(O,'audit/init/independent_camera_settled/observed_start.json'))
    old=np.load(source(R,'plans/path_SMALL_CORRECTION/offline_reference.npz'))
    leg=jsonfile(source(P,'candidate_paths/legs.json'))['candidates']['B']
    bind=jsonfile(source(P,'continuous_certificates/final_path_binding.json'))['methods']['B']
    trajectory=source(P,leg['trajectory_path']); arr=np.load(trajectory)
    assert sha(trajectory)==leg['trajectory_sha256']==bind['trajectory']['sha256']
    q=arr['ref'];tt=arr['t_s'];phase=arr['phase']
    assert np.array_equal(q[:31681],old['q8'][:31681]) and np.array_equal(q[36950:],old['q8'][36091:])
    assert np.array_equal(phase[:31681],old['phase'][:31681]) and np.array_equal(phase[36950:],old['phase'][36091:])
    assert np.array_equal(tt,np.arange(len(q))*.002) and np.all(q[:,6:]==[-.025,.025])
    assert np.array_equal(q[0],obs['ctrl']) and np.array_equal(q[350,:6],obs['qpos'][:6])
    assert len(q)==37617 and len(q)-36950==667
    way=np.array(leg['waypoints_q8']); diffs=[]
    for k,(span,T) in enumerate(zip(leg['leg_global_index'],leg['durations_s'])):
        i,j=span['begin_index'],span['end_index_inclusive'];u=np.arange(j-i+1)[:,None]/(j-i); dl=way[k+1]-way[k]
        pred=way[k]+(10*u**3-15*u**4+6*u**5)*dl;vel=(30*u**2-60*u**3+30*u**4)*dl/T;acc=(60*u-180*u**2+120*u**3)*dl/T**2
        err=[float(np.max(abs(pred-q[i:j+1]))),float(np.max(abs(vel-arr['v_ref'][i:j+1]))),float(np.max(abs(acc-arr['a_ref'][i:j+1])))]
        assert max(err)<1e-12 and np.array_equal(q[i],way[k]) and np.array_equal(q[j],way[k+1])
        diffs.append(dict(leg=k,start=i,end=j,start_s=tt[i],end_s=tt[j],duration_s=T,max_abs_rebuilt_position_velocity_acceleration=err))
    registry=jsonfile(source(R,'geometry/pose_geometry_inputs.json'))
    model=next(Path(s) for s in registry['sources'] if s.endswith('model.xml'))
    assert sha(model)==registry['sources'][str(model)]==obs['model_sha256']
    ext[str(model)]=sha(model);xml=ET.parse(model);proj=source(RE,'source_snapshot/native/reappear_geometry.py')
    spec=importlib.util.spec_from_file_location('archived_polygon',str(proj))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    target=np.asarray(obs['carton_free_qpos']);side=xml.find('.//geom[@name="carton_side_proxy"]');skin=xml.find('.//skin[@name="carton_top_skin"]')
    assert len(skin.findall('bone'))==1 and skin.find('bone').get('body')=='diagnostic_target'
    local=np.array(list(itertools.product((-1.,1.),repeat=3)))*num(side.get('size'))
    geom_frame=body(side);local=local@geom_frame[:3,:3].T+geom_frame[:3,3]
    local=np.concatenate((local,num(skin.get('vertex')).reshape(-1,3)))
    world=local@quat(target[3:]).T+target[:3]
    K=registry['intrinsics_fxfycxcywh'];opt=np.asarray(registry['T_cameraGL_opticalCV'])
    cam_to_link=np.asarray(registry['T_Link6_cameraGL_verified'])
    camera=xml.find('.//body[@name="Link6"]/camera[@name="unknown_rgbd"]')
    assert np.max(abs(body(camera)-cam_to_link))<1e-12
    def project(q8):
        transform=np.eye(4);prior=xml.find('.//worldbody')
        for n,qi in enumerate(q8[:6],1):
            node=prior.find('body[@name="Link%d"]'%n); joint=node.find('joint[@name="Joint%d"]'%n)
            assert joint.get('ref','0')=='0' and np.all(num(joint.get('pos','0 0 0'))==0)
            transform=transform@body(node)@pose(Rotation.from_rotvec(num(joint.get('axis'))*qi).as_dcm());prior=node
        camera=transform@cam_to_link;ropt=camera[:3,:3]@opt;pos=camera[:3,3]
        xyz=(world-pos)@ropt;z=xyz[:,2];u=np.asarray(K[:2])*xyz[:,:2]/z[:,None]+np.asarray(K[2:4])
        near,far=registry['near_far_m']
        if z.min()<=near or z.max()>=far: return camera,ropt,None,None,None,None
        hull=module.outline(u.tolist());full=module.area(hull);visible=module.area(module.crop(hull,*K[4:]))
        return camera,ropt,visible/full,full,visible,float(np.linalg.norm(target[:3]-pos))
    cm,rotation,*_=project(obs['qpos'][:8]);dc=float(np.max(abs(cm[:3,3]-obs['camera_world_pos_m'])));dr=float(np.max(abs(rotation-np.array(obs['camera_optical_rotation_to_base']).reshape(3,3))))
    assert max(dc,dr)<1e-12,(dc,dr)
    direct={k['role']:float(k['min_frustum_fraction']) for k in rows(source(P,'results/baseline_optical_summary.csv')) if k['group']=='nominal'}
    direct['W']=leg['choice']['nominal_fov']
    folder='collision_analysis/path_grid2_SMALL_CORRECTION/'
    grid=np.load(source(R,folder+'nominal_each_2ms.npz'));uniq=np.load(source(R,folder+'nominal_unique.npz'))
    station_csv=source(P,'continuous_certificates/station_fcl/B/station_queries.csv.gz');station=rows(station_csv);qs=np.load(source(P,'continuous_certificates/station_fcl/B/verification_inputs.npz'))
    actual_fcl=source(O,'plans/fcl_frozen_AB/endpoint_start_result.json'); fcl=jsonfile(actual_fcl)
    samples=[('physical_settled_start',None,None),('source_hold',0,0),('handoff_transition',100,100),('move_via',350,350),('move_A',27892,27892),('hold_A',31014,31014),('leg0_A',31681,31681),('leg1_W',33764,None),('hold_B',36950,36091),('last_B',37616,36757)]
    pointrows=[]
    for label,i,oi in samples:
        qa=np.array(obs['qpos'][:8]) if i is None else q[i]; ident={'hold_A':'A','leg0_A':'A','leg1_W':'W','hold_B':'B','last_B':'B'}.get(label)
        _,_,ratio,full,inarea,range_m=project(qa); archived_ratio=direct.get(ident)
        if archived_ratio is not None: assert abs(archived_ratio-ratio)<1e-9,(label,ratio,archived_ratio)
        if oi is not None:
            uq=int(grid['unique_query_index'][oi]);assert np.array_equal(qa,uniq['q8'][uq]),label
            assert np.array_equal(grid['distance_m'][oi],uniq['distance_m'][uq])
            distances=grid['distance_m'][oi];pair=[str(uniq['nearest_pairs'][j]) for j in uniq['nearest_lookup'][uq]]
            provenance=str(R/(folder+'nominal_each_2ms.npz'))+'#row='+str(oi)+';unique='+str(uq)
        if i is None:
            assert np.array_equal(qa,[float(fcl['endpoint_measured_finger_full_readback'][k]) for k in ['Joint%d'%n for n in range(1,7)]+['left_finger','right_finger']])
            pairs={(r['a'],r['b']):float(r['distance_m']) for r in fcl['world_pair_distances']}
            distances=[float(fcl['world_min_m']),float(fcl['self_min_m'])]+[pairs[f,env] for f in ['Link7','Link8'] for env in ['carton_work_support','diagnostic_target']]
            pair=[fcl['world_min_a']+'/'+fcl['world_min_b'],fcl['self_min_a']+'/'+fcl['self_min_b']];provenance=str(actual_fcl)
        # Verify the B-specific stations on both sides of the shared join.
        station_indices=[]
        if ident:
            for si,r in enumerate(station):
                if r['category']!='nominal':continue
                pos=(r['leg'],float(r['joint_line_fraction']))
                if pos in {'A':[('0',0.)],'W':[('0',1.),('1',0.)],'B':[('1',1.)]}[ident]:
                    assert np.allclose(qs['q6'][si],qa[:6],atol=1e-14,rtol=0)
                    ds=np.array([float(r[f]) for f in FIELDS])
                    if oi is not None or station_indices:assert np.max(abs(ds-distances))<1e-12
                    distances=ds;pair=[r['world_pair'],r['self_pair']];station_indices.append(si)
            assert station_indices
            if ident=='W':provenance=str(station_csv)
        row=dict(point=label,trajectory_row=i,path_time_s=None if i is None else tt[i],q8_native_units=vlist(qa),fcl_evidence='ARCHIVED_DIRECT_READBACK_ONLY',fcl_source=provenance,b_station_rows=vlist(station_indices),fcl_finger_basis='measured' if i is None else 'fixed_reference',world_pair=pair[0],self_pair=pair[1])
        row.update(dict((f+'_mm',1000*d) for f,d in zip(FIELDS,distances)))
        row.update(dict(archived_direct_frustum_fraction=archived_ratio,offline_matrix_frustum_fraction=ratio,offline_projection_area_px2=full,offline_in_frame_area_px2=inarea,offline_range_m=range_m,projection_evidence='FROZEN_KINEMATIC_MATRIX_ARITHMETIC; NO RGB/occlusion/YOLO'))
        pointrows.append(row)
    csvout('path_binding/historical_stations.csv',pointrows)
    csvout('path_binding/verified_external_sources.csv',[dict(path=k,sha256=v) for k,v in ext.items()])
    summary=dict(status='PASS_ARCHIVED_PATH_BINDING',parent_sha256sums=sha(P/'SHA256SUMS'),parent_files_verified=len(parent),parent_total_listed_bytes=sum(i['bytes'] for i in parent),path_sha256=sha(trajectory),array_identities={k:dict(shape=list(arr[k].shape),dtype=arr[k].dtype.str,raw_c_order_sha256=arrays_sha(arr[k])) for k in arr.files},dt_s=.002,rows=len(q),path_duration_s=tt[-1],leg_checks=diffs,prefix_rows=31681,hold_B_rows=667,all_rows_fixed_fingers_m=q[0,6:].tolist(),source_measured_q8=obs['qpos'][:8],source_ctrl=obs['ctrl'],initial_control_and_state_distinct=True,source_q6_is_reference_at_index_350=True,source_physical_time_s=obs['simulation_time_s'],projection_check_camera_pos_max_abs_m=dc,projection_check_camera_rotation_max_abs=dr,current_native_queries=0,current_physics_steps=0,states_audited=len(pointrows),new_exposures=0,source_model_sha256=obs['model_sha256'],station_table='path_binding/historical_stations.csv')
    save('path_binding/path_identity.json',summary)
if __name__=='__main__':main()
