"""Point/triangle geometry only; no simulation, collision-library import or device I/O."""
from pathlib import Path
import sys, csv, json, struct, itertools
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

D=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(D/'source_snapshot'))
from identity_check import A,R,T,O,V,hashf,read,rows,save,table

def rotation(kind,values):
    r=Rotation.from_euler('xyz',values) if kind=='fixed' else Rotation.from_rotvec(values)
    return r.as_matrix() if hasattr(r,'as_matrix') else r.as_dcm()

def tf(rot=None, pos=None):
    x=np.eye(4); x[:3,:3]=rot if rot is not None else np.eye(3)
    if pos is not None:x[:3,3]=pos
    return x

def vec(txt):return np.fromstring(txt,sep=' ')

def origin(node):return tf(rotation('fixed',vec(node.get('rpy','0 0 0'))),vec(node.get('xyz','0 0 0')))

def mesh_triangles(p):
    b=p.read_bytes(); count=struct.unpack_from('<I',b,80)[0]
    assert len(b)==84+50*count
    # STL encodes normal and nine ordered vertex coordinates as little-endian float32.
    record=np.dtype([('normal','<f4',3),('vert','<f4',(3,3)),('att','<u2')])
    faces=np.frombuffer(b,dtype=record,offset=84)['vert'].astype(float)
    assert np.isfinite(faces).all()
    return faces

def closest_mesh_box(tri,half):
    """Positive separated boundary distance, triangle soup vs a finite axis-aligned box.
    Evaluate vertex-face and interior edge-edge possibilities in both directions. The caller
    documents whether disjointness follows from a positive frozen native bound plus motion.
    """
    # Every STL vertex is a realizable member of the mesh. Prune provably farther triangles.
    sq_v=np.sum(np.maximum(0.,abs(tri)-half)**2,axis=2)
    best2=float(sq_v.min())
    gap=np.maximum(np.maximum(tri.min(1)-half,-half-tri.max(1)),0)
    tri=tri[np.sum(gap**2,axis=1)<=best2+1e-16]
    corners=np.array(list(itertools.product((-1.,1.),repeat=3)))*half
    a,b,c=tri[:,0],tri[:,1],tri[:,2]
    n=np.cross(b-a,c-a);n2=np.einsum('ij,ij->i',n,n)
    e0=tri.reshape(-1,3);e1=np.roll(tri,-1,axis=1).reshape(-1,3)
    edges=e1-e0;L=np.einsum('ij,ij->i',edges,edges)
    for w in corners:
        # Box vertex against each bounded mesh segment and each projected triangle interior.
        v=w-e0
        s=np.clip(np.sum(edges*v,axis=1)/np.where(L>0,L,1),0,1)
        best2=min(best2,float(np.sum((v-s[:,None]*edges)**2,axis=1).min()))
        h=np.einsum('ij,ij->i',w-a,n)
        valid=n2>0
        for p0,p1 in ((a,b),(b,c),(c,a)):
            valid &= np.einsum('ij,ij->i',np.cross(p1-p0,w-p0),n)>=0
        if np.any(valid):best2=min(best2,float(np.min(h[valid]**2/n2[valid])))
    for axis in range(3):
        # The infinite-line stationary point only adds a candidate if on both segments.
        dim=[i for i in range(3) if i!=axis]
        for signs in itertools.product((-1.,1.),repeat=2):
            static=np.asarray(signs)*half[dim]
            d=edges[:,dim]
            den=np.sum(d*d,axis=1)
            v=e0[:,dim]-static
            u=-np.sum(d*v,axis=1)/np.where(den>0,den,1)
            z=e0[:,axis]+u*edges[:,axis]
            valid=(den>0)&(u>=0)&(u<=1)&(abs(z)<=half[axis])
            if valid.any():
                best2=min(best2,float(np.sum((v[valid]+u[valid,None]*d[valid])**2,axis=1).min()))
    return float(np.sqrt(best2))

def main():
    out=Path(sys.argv[1]) if len(sys.argv)>1 else D/'finger_comparison'
    out.mkdir(exist_ok=True,parents=True)
    gate=read(D/'certificate_binding/identity.json')
    assert gate['passed']
    files=read(R/'finger_audit/input_hashes.json');checked={}
    def verified(p,sha=None):
        p=Path(p)
        if not sha:
            root=next(b for b in (A,R,T,O) if b in p.parents)
            name=str(p.relative_to(root));sha=next(s[:64] for s in (root/'SHA256SUMS').read_text().splitlines() if s.endswith('  '+name))
        if p not in checked:checked[p]=hashf(p)
        assert sha==checked[p],p
        return p
    def archive(key):return verified(files[key]['path'],files[key]['sha256'])
    verified(R/'finger_audit/input_hashes.json')
    urdf=ET.parse(archive('research_urdf')).getroot()
    joints=list(urdf.findall('joint'));names=['Joint'+str(j+1) for j in range(6)]+['left_finger','right_finger']
    geometry={};arm={}
    for side,link in enumerate(('Link7','Link8')):
        link_xml=urdf.find("link[@name='%s']"%link)
        collision=link_xml.find('collision');asset=archive('asset_'+link+'.STL')
        assert collision.find('geometry/mesh').get('filename').endswith('/'+asset.name)
        assert collision.find('geometry/mesh').get('scale','1 1 1')=='1 1 1'
        tris=mesh_triangles(asset);p=origin(collision.find('origin'));geometry[link]=tris@p[:3,:3].T+p[:3,3]
        assert len(geometry[link])==2650
    def frames(q):
        state=dict(zip(names,q));links={'base_link':np.eye(4)};axes={}
        for j in joints:
            p=links[j.find('parent').get('link')]@origin(j.find('origin'))
            child=j.find('child').get('link');kind=j.get('type')
            if kind=='prismatic':
                ax=vec(j.find('axis').get('xyz')); axes[child]=p[:3,:3]@ax
                links[child]=p@tf(pos=ax*state[j.get('name')])
            elif kind=='revolute':links[child]=p@tf(rotation('revolute',vec(j.find('axis').get('xyz'))*state[j.get('name')]))
            else:links[child]=p
        return links,axes
    obs=read(archive('input_128'))
    boxes={b['id']:(np.array(b['transform']).reshape(4,4),np.array(b['size'])/2) for b in obs['world_objects']}
    fixed=np.array([-.025,.025]); offsets=np.array(obs['qpos'][6:8])-fixed
    data=np.load(verified(T/'candidate_paths/B/trajectory.npz'),allow_pickle=False)
    ref=data['ref']
    history=rows(verified(A/'finger_certificate/native_static_run/fcl_rows.csv'))
    assert len(history)==780
    paired={(int(row['station']),row['error'],row['finger_state']):row for row in history}
    stations={name:(ref[idx].copy(),idx) for name,idx in zip(('A','W','B'),(31681,33764,36950))}
    stations['source']=(np.r_[obs['qpos'][:6],fixed],None)
    for station in sorted(set(int(r['station']) for r in history)):
        stations['interior_'+str(station)]=(ref[station].copy(),station)
        assert np.array_equal(ref[station],[float(paired[station,'nominal','reference']['q'+str(j)]) for j in range(1,9)])
    base03=rows(verified(R/'path_binding/historical_stations.csv'))
    source03a=rows(verified(A/'finger_certificate/source_check.csv'))
    grid=[('N',0,0),('L+',1,0),('L-',-1,0),('R+',0,1),('R-',0,-1),('++',1,1),('--',-1,-1),('+-',1,-1),('-+',-1,1)]
    outrows=[];signed=[];samples=[];axesrows=[];station_env=[];fclcal=[];boundrows=[]
    short={'carton_work_support':'table','diagnostic_target':'carton','observed_support':'mount'}
    for station,(q,idx) in stations.items():
        frames0,axes=frames(q)
        ap=np.dot(axes['Link7'],axes['Link8'])
        axesrows.append(dict(station=station,path_row=idx,link7_axis_world=axes['Link7'].tolist(),link8_axis_world=axes['Link8'].tolist(),world_dot=ap))
        cache={}
        for which,mul in [('Link7',0),('Link8',1)]:
            p=frames0[which]
            w=geometry[which]@p[:3,:3].T+p[:3,3]
            for bname,(box,half) in boxes.items():
                w_box=(w-box[:3,3])@box[:3,:3]
                ax_box=axes[which]@box[:3,:3]
                for sign in (-1,0,1):
                    cache[which,bname,sign]=closest_mesh_box(w_box+sign*offsets[mul]*ax_box,half)
        for scenario,ls,rs in grid:
            shifts=offsets*np.array([ls,rs]);vals=[]
            for side,which in enumerate(('Link7','Link8')):
                direction=(ls,rs)[side]
                for bname in boxes:
                    d0=cache[which,bname,0];d1=cache[which,bname,direction]; change=(d1-d0)*1e6
                    assert abs(change)<=abs(shifts[side])*1e6+1e-7
                    outrows.append(dict(station=station,path_row=idx,scenario=scenario,left_um=shifts[0]*1e6,right_um=shifts[1]*1e6,
                            pair=which+'_'+short[bname],nominal_mesh_box_mm=d0*1000,changed_mesh_box_mm=d1*1000,signed_change_um=change,
                            analytic_change_bound_um=abs(shifts[side])*1e6,method='URDF_FK_binary_STL_to_finite_box_feature_distance_offline'))
                    vals.append((d1,which+'_'+short[bname]))
                    if bname!='observed_support' and scenario in ('N','++'):
                        field=which+'_'+short[bname];nm='reference' if scenario=='N' else 'source_offset'
                        native=None
                        if station=='source':
                            hist=next(r for r in source03a if r['field']==field)
                            native=float(hist['nominal_fcl_mm' if scenario=='N' else 'measured_fcl_mm'])
                        elif (idx,'nominal',nm) in paired:native=float(paired[idx,'nominal',nm][field])*1000
                        if native is not None:fclcal.append(dict(station=station,scenario=scenario,pair=field,archive_native_mm=native,mesh_geometry_mm=d1*1000,
                                                        mesh_minus_archived_native_um=(d1*1000-native)*1000))
            worst=min(vals)
            station_env.append(dict(station=station,path_row=idx,scenario=scenario,nearest_finger_environment_mm=worst[0]*1000,
                       closest_of_6_finger_world_pairs=worst[1],whole_robot_environment_abs_change_bound_um=max(abs(shifts))*1e6,
                       self_active_abs_change_bound_um=max(abs(shifts))*1e6,finger_pair_relative_motion_bound_um=float(np.linalg.norm(axes['Link7']*shifts[0]-axes['Link8']*shifts[1]))*1e6,
                       link7_link8_excluded_by_frozen_srdf=True,scope='finger-only minimum; whole-robot field bounded, not newly queried'))
    for field in ('world','self','Link7_table','Link7_carton','Link8_table','Link8_carton'):
        changes=[]
        for key,r in paired.items():
            idx,err,config=key
            if config!='reference':continue
            s=paired[idx,err,'source_offset'];assert [r['q'+str(j)] for j in range(1,7)]==[s['q'+str(j)] for j in range(1,7)]
            assert s['bounds']=='true' and r['bounds']=='true' and r['collision']=='false' and s['collision']=='false'
            delta=(float(s[field])-float(r[field]))*1e6;changes.append(delta)
            samples.append(dict(row=idx,arm_error=err,scenario='++',field=field,native_reference_mm=float(r[field])*1000,native_source_offset_mm=float(s[field])*1000,
                           signed_change_um=delta,source='ROBUST-03A actual native FCL archived paired states'))
        signed.append(dict(field=field,paired_states=len(changes),min_change_um=min(changes),max_change_um=max(changes),median_change_um=float(np.median(changes))))
    cert=read(D/'certificate_binding/coverage.json')
    fields=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
    for name,ls,rs in grid:
        delta=abs(offsets*np.array([ls,rs]))
        for j,field in enumerate(fields):
            h=max(delta) if j<2 else delta[int(j>=4)]
            nominal=cert['fixed_finger_box_mm'][field]
            boundrows.append(dict(scenario=name,field=field,nominal_lower_mm=nominal,worst_additional_loss_um=h*1e6,conditioned_lower_mm=nominal-h*1000))
    for name,items in [('mesh_geometry',outrows),('axes',axesrows),('finger_environment',station_env),('03a_archived_FCL',samples),
                       ('03a_archived_FCL_summary',signed),('geometry_vs_archived',fclcal),('conditional_bounds',boundrows)]:
        table(out/('sensitivity_'+name+'.csv'),items)
    errmax=max(abs(r['mesh_minus_archived_native_um']) for r in fclcal)
    save(out/'sensitivity_summary.json',{'stations':list(stations),'number_of_unique_six_arm_stations':len(stations),'finger_scenarios':grid,'mesh_triangles_each':2650,
       'signed_local_joint_coordinates':True,'mesh_box_pair_rows':len(outrows),'archived_native_comparisons':len(samples),'geometry_fcl_crosschecks':len(fclcal),
       'max_abs_geometry_minus_archived_native_um':errmax,'03a_native_change_ranges_um':signed,
       'frozen_source128_signed_delta_um':(offsets*1e6).tolist(),'axis_dot_range':[min(x['world_dot'] for x in axesrows),max(x['world_dot'] for x in axesrows)],
       'ten_station_geometry_rows_for_figure':len(station_env),'fcl_queries_new':0,'mujoco_instances_new':0,'physics_steps_new':0,
       'nonfinger_warning':'finger group minimum among six pairs complements whole-robot world minimum and active self obtained only in historical samples or bounded analytically',
       'signed_free_space_condition':'All 6 pairs are disjoint at nominal given historical fixed-finger full-scene positive bounds or archived source query; submicrometre translation below that bound preserves disjointness.',
       'models':{str(k):h for k,h in checked.items()}})
    print(len(outrows),len(samples),len(fclcal),errmax,signed)
if __name__=='__main__':main()
