"""Read back differential FCL signals and cross-check extrema via the archived STL triangle/box routine."""
import sys,xml.etree.ElementTree as ET
import numpy as np
from native_readback import D,P,V,A,R,T,O,SEG,FIELDS,checked,read,sha,save,table
geom=checked(A,'finger_comparison/sensitivity_geometry.py')
sys.path.insert(0,str(geom.parent))
from sensitivity_geometry import mesh_triangles,closest_mesh_box,tf,origin,vec,rotation
src=read(P/'static_registered_roster.json')['canonical_source_sha256']
paths={suffix:next(__import__('pathlib').Path(s) for s in src if s.endswith('/'+suffix)) for suffix in
 ('observed_state_measured_camera_collision.urdf','assets/Link7.STL','assets/Link8.STL','observed_start.json')}
assert all(sha(p)==src[str(p)] for p in paths.values())
urdf=ET.parse(paths['observed_state_measured_camera_collision.urdf']).getroot()
names=['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger']
meshes={};boxes={o['id']:(np.array(o['transform']).reshape(4,4),np.array(o['size'])/2) for o in read(paths['observed_start.json'])['world_objects']}
for link in ('Link7','Link8'):
    node=urdf.find("link[@name='%s']/collision"%link);m=mesh_triangles(paths['assets/'+link+'.STL']);o=origin(node.find('origin'))
    assert node.find('geometry/mesh').get('scale','1 1 1')=='1 1 1'
    meshes[link]=m@o[:3,:3].T+o[:3,3]
def dist(q,link,obj):
    frames={'base_link':np.eye(4)};state=dict(zip(names,q))
    for joint in urdf.findall('joint'):
        parent=frames[joint.find('parent').get('link')]@origin(joint.find('origin'));child=joint.find('child').get('link');kind=joint.get('type')
        if kind=='revolute':parent=parent@tf(rotation('joint',vec(joint.find('axis').get('xyz'))*state[joint.get('name')]))
        if kind=='prismatic':parent=parent@tf(pos=vec(joint.find('axis').get('xyz'))*state[joint.get('name')])
        frames[child]=parent
    p=frames[link];box,half=boxes[obj];tri_w=meshes[link]@p[:3,:3].T+p[:3,3]
    return closest_mesh_box((tri_w-box[:3,3])@box[:3,:3],half)
combined=[]
for dirname in ('native_registered','native_primary_resume01'):
    data=np.load(P/dirname/'actual_fcl.npz')
    combined.append({k:data[k] for k in ('q8','row','stage','variant','distances_m','old_formal_local_step','contacts_json')})
ans=[];summary=[]
for seg in SEG:
    states=[]
    for variant in ('arm_only','arm_and_fingers'):
        temp=[{k:v[a['variant']==variant] for k,v in a.items()} for a in combined]
        mem={}
        for k in temp[0]:
            mem[k]=np.concatenate([a[k][a['stage']==seg] for a in temp])
        sort=np.argsort(mem['row']);states.append({k:v[sort] for k,v in mem.items()})
    a,b=states
    assert np.array_equal(a['row'],b['row']) and np.array_equal(a['q8'][:,:6],b['q8'][:,:6])
    assert np.all(a['contacts_json']=='[]') and np.all(b['contacts_json']=='[]')
    for col in range(2,6):
        diff=b['distances_m'][:,col]-a['distances_m'][:,col]
        finger=6+int(col>=4)
        shift=b['q8'][:,finger]-a['q8'][:,finger]
        excess=np.abs(diff)-np.abs(shift)
        bad=excess>1e-8
        summary.append({'segment':seg,'field':FIELDS[col],'tested_pairs':len(diff),'exceeding_translation_plus_10nm':int(bad.sum()),'max_excess_um':float(excess.max()*1e6)})
        selected=set([int(np.argmin(diff)),int(np.argmax(diff)),int(np.argmax(excess))])
        for x in sorted(selected):
            field=FIELDS[col];link=field.split('_')[0];o='diagnostic_target' if field.endswith('_carton') else 'carton_work_support'
            g0=dist(a['q8'][x],link,o);g1=dist(b['q8'][x],link,o)
            assert abs(g1-g0)<=abs(shift[x])+1e-10 and min(g0,g1)>0
            ans.append({'segment':seg,'field':field,'path_row':int(a['row'][x]),'source_local_step':int(a['old_formal_local_step'][x]),
              'q8_six_only':a['q8'][x].tolist(),'q8_six_and_fingers':b['q8'][x].tolist(),'finger_translation_um':float(shift[x]*1e6),
              'FCL_pair_delta_um':float(diff[x]*1e6),'triangle_pair_delta_um':float((g1-g0)*1e6),
              'FCL_arm_mm':float(a['distances_m'][x,col]*1000),'triangle_arm_mm':g0*1000,'FCL_eight_mm':float(b['distances_m'][x,col]*1000),
              'triangle_eight_mm':g1*1000,'FCL_minus_triangle_arm_um':float((a['distances_m'][x,col]-g0)*1e6),'FCL_minus_triangle_eight_um':float((b['distances_m'][x,col]-g1)*1e6)})
table(P/'finger_pair_distance_checks.csv',summary);table(P/'finger_pair_triangle_audit.csv',ans)
save(P/'finger_native_identity.json',{'verified':{str(p):src[str(p)] for p in paths.values()},'triangle_kernel':{str(geom):sha(geom)},'max_abs_native_vs_triangle_um':max(max(abs(x[k]) for k in ('FCL_minus_triangle_arm_um','FCL_minus_triangle_eight_um')) for x in ans),'rows':len(ans),
 'counterexample_count_fields_across_all_pairs':sum(x['exceeding_translation_plus_10nm'] for x in summary),'fixed_comparison_reserve_m':1e-8})
print(read(P/'finger_native_identity.json'))
