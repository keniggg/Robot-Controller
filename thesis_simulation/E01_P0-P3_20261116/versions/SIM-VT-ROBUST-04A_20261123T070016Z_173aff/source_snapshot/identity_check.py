"""ROBUST-04 independent file/hash and array identity gate. Does not load the engine."""
import csv
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np

D=Path(__file__).resolve().parents[1]
V=D.parent
A=V/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
R=V/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
T=V/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
O=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
Q=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
U=V/'SIM-REUSE-01_20261119T012026Z_3b8ebc'
def read(p):return json.loads(Path(p).read_text())
def rows(p):
    with Path(p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def hashf(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for buf in iter(lambda:f.read(1<<20),b''):h.update(buf)
    return h.hexdigest()
def save(p,data):Path(p).write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def table(p,data):
    with Path(p).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=data[0]);w.writeheader();w.writerows(data)
def main():
    out=Path(sys.argv[1]) if len(sys.argv)>1 else D/'certificate_binding'
    out.mkdir(exist_ok=True,parents=True)
    registry=[];checked={};manifests={}
    def check(p,exp,role,source):
        p=Path(p)
        if p not in checked:checked[p]=hashf(p)
        assert checked[p]==exp,(p,exp,checked[p])
        registry.append(dict(role=role,path=str(p),bytes=p.stat().st_size,sha256=exp,source=str(source)))
    def sealed(root,name):
        if root not in manifests:
            lines=(root/'SHA256SUMS').read_text().splitlines()
            manifests[root]={l.split('  ',1)[1]:l[:64] for l in lines if '  ' in l}
        check(root/name,manifests[root][name],name,root/'SHA256SUMS')
    for base,names in ((R,['scene_identity/receipt.json','scene_identity/file_sha256.csv','scene_identity/identity_fields.json','path_binding/path_identity.json','certificate_binding/certificate_readback.json','certificate_binding/source_roster_readback.csv','certificate_binding/six_field_bounds.csv']),
             (A,['api_audit/api_receipt.json','api_audit/upstream_origin.json','api_audit/source_evidence.csv','state_semantics/summary.json','finger_certificate/summary.json','finger_certificate/previous_source_check.csv','finger_certificate/paired_sample_receipt.json']),
             (T,['configs/cert_roster_precision_B.json','continuous_certificates/final_path_binding.json','candidate_paths/B/trajectory.npz','candidate_paths/legs.json','candidate_paths/spatial_legs.json','error_sets/sets.npz']),
             (O,['audit/init/independent_camera_settled/observed_start.json','raw/independent_settled/physically_settled_initial_state.json','raw/physics/formal_001/physics_trace.jsonl'])):
        for n in names:sealed(base,n)
    scene_ledger=rows(R/'scene_identity/file_sha256.csv')
    for r in scene_ledger:
        p=Path(r['path'])
        assert p.resolve()==Path(r['resolved_path']) and p.stat().st_size==int(r['bytes'])
        check(p,r['expected_sha256'],r['role'],r['hash_source'])
    cert_ledger=rows(R/'certificate_binding/source_roster_readback.csv')
    expected=read(T/'configs/cert_roster_precision_B.json')['canonical_source_sha256']
    assert len(expected)==len(cert_ledger)
    for entry in cert_ledger:
        p=entry['path'];assert entry['expected']==expected[p]
        check(p,expected[p],'raw certificate roster',T/'configs/cert_roster_precision_B.json')
    api=read(A/'api_audit/api_receipt.json'); origin=read(A/'api_audit/upstream_origin.json')
    assert origin['tag']=='refs/tags/3.2.3' and api['version']=='3.2.3' and api['upstream_commit']==origin['commit']=='476599f8b6175ef5a3040c47ebb3cd99a83c5365'
    for row in api['local_evidence']:
        check(row['path'],row['hash'],row['type'],A/'api_audit/api_receipt.json')
    heads={}
    for row in origin['files']:
        rel=row['relative_path'];p=A/'api_audit/upstream_3.2.3'/rel
        check(p,row['sha256'],'commit-pinned file',A/'api_audit/upstream_origin.json')
        data=p.read_bytes();assert hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()==row['git_blob_sha1']
        if rel.startswith('include/'):
            h=next(x['path'] for x in api['local_evidence'] if x['path'].endswith('/'+rel))
            assert Path(h).read_bytes()==data
            heads[rel]=hashf(h)
    lib=next(x for x in api['local_evidence'] if x['path'].endswith('/libmujoco.so.3.2.3'))
    assert '#define mjVERSION_HEADER 323' in (A/'api_audit/upstream_3.2.3/include/mujoco/mujoco.h').read_text()
    scene=read(R/'scene_identity/receipt.json'); details=read(R/'scene_identity/identity_fields.json');assert scene['passed'] and all(scene['checks'].values())
    model=Q/'models/frozen_scene/model.xml'
    assert hashf(model)==scene['active_mjcf_sha256']
    xml=ET.parse(model).getroot(); w=xml.find('worldbody')
    names={e.get('name') for e in w.iter('geom')}
    assert {'target_obb','carton_work_support_geom','fixed_base_mount_geom','carton_side_proxy'}<=names
    assert np.array_equal(2*np.fromstring(next(e for e in w.iter('geom') if e.get('name')=='target_obb').get('size'),sep=' '),[.0784,.02571,.0125])
    assert next(w.iter('camera')).get('name')=='unknown_rgbd'
    armacm=details['URDF_SRDF_original_ACM'];assert armacm['added_pairs']==[['base_link','observed_support']] and not armacm['removed_pairs'] and armacm['effective_pairs']==30
    assert scene['actual_OBSPOSE03_contract_expired'] and not scene['actual_OBSPOSE03_current_motion_authority']
    binding=read(T/'continuous_certificates/final_path_binding.json')['methods']['B']
    for key in ('trajectory','geometry','final_manifest'):check(binding[key]['path'],binding[key]['sha256'],key,T/'continuous_certificates/final_path_binding.json')
    pathinfo=read(R/'path_binding/path_identity.json')
    legs=read(binding['final_manifest']['path'])['candidates']['B']
    err=np.load(T/'error_sets/sets.npz',allow_pickle=False);coords=np.asarray(legs['waypoints_q8'])
    with np.load(binding['trajectory']['path'],allow_pickle=False) as data:
        for k,r in pathinfo['array_identities'].items():
            arr=data[k];assert list(arr.shape)==r['shape'] and arr.dtype.str==r['dtype'] and hashlib.sha256(arr.tobytes()).hexdigest()==r['raw_c_order_sha256']
        q=data['ref']; t=data['t_s'];assert q.shape==(37617,8) and np.all(q[:,6:]==[-.025,.025]) and np.array_equal(t,np.arange(len(t))*.002)
        ids=[binding['leg_bounds'][0]['begin_index'],binding['leg_bounds'][1]['begin_index'],binding['leg_bounds'][1]['end_index_inclusive']]
        assert np.array_equal(q[ids],coords) and np.array_equal(q[-1],coords[-1])
        endpoint=[dict(name=n,row=i,t_s=float(t[i]),q8=q[i].tolist()) for n,i in zip(('source_reference','A','W','B','last_B'),[0]+ids+[len(q)-1])]
    source=read(O/'audit/init/independent_camera_settled/observed_start.json');sett=read(O/'raw/independent_settled/physically_settled_initial_state.json')
    assert source['state']==sett['state'] and len(source['state'])==146 and source['source_step']==128
    dsh=hashlib.sha256(np.asarray(source['state'],dtype='<f8').tobytes()).hexdigest()
    assert dsh==source['integration_f64le_sha256']==read(A/'state_semantics/summary.json')['four_vector_f64le_sha256']['source']
    cr=read(R/'certificate_binding/certificate_readback.json')
    assert np.array_equal(err['e6'].min(0),cr['signed_box_lower_rad']) and np.array_equal(err['e6'].max(0),cr['signed_box_upper_rad'])
    assert cr['empirical_rows']==22835 and cr['positive_unresolved_cells']==0 and cr['audit_mass_by_leg']==[1.,1.]
    table(out/'identity_files.csv',registry)
    save(out/'identity.json',{'status':'PASS','passed':True,'P0':'PASS','P0_pass':True,'scope':'read-only input identity and archived binding, no execution authorization',
         'hash_comparisons':len(registry),'unique_paths':len(checked),'geometry_comparisons':len(scene_ledger),'certificate_source_count':len(cert_ledger),
         'manifest_sha256':{str(p/'SHA256SUMS'):hashf(p/'SHA256SUMS') for p in manifests},'library':lib,'version':api['version'],'official_commit':origin['commit'],
         'archived_official_git_blobs_checked':len(origin['files']),'official_headers_equal_to_installed':heads,
         'model_sha256':scene['active_mjcf_sha256'],'geometry_contracts':{k:v for k,v in scene.items() if 'sha256' in k or 'expired' in k or 'authority' in k},
         'model_semantics':{k:v for k,v in details.items() if k!='scene_file_hashes'},'source_group':source['source_group_id'],'source_step':128,
         'source_integration_f64le_sha256':dsh,'method':'B','trajectory_sha256':binding['trajectory']['sha256'],'array_sha256_readback':pathinfo['array_identities'],
         'trajectory_rows':len(t),'duration_s':float(t[-1]),'dt_s':.002,'endpoint_records':endpoint,'signed_error_box_rad':{'lo':cr['signed_box_lower_rad'],'hi':cr['signed_box_upper_rad']},
         'fcl_queries':0,'physics_steps':0,'mujoco_calls':0,'control_writes':0})
    print(len(registry),len(checked),ids, dsh)
if __name__=='__main__':main()
