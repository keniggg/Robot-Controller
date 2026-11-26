"""Frozen external geometry replay. No fitting, ROS or device access."""
import argparse, ast, hashlib, json, os, sys, time
from pathlib import Path

def offline(event,args):
    if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):
        raise RuntimeError('offline geometry replay prohibited I/O: '+event)
sys.addaudithook(offline)
assert os.environ.get('ROS_MASTER_URI')=='http://127.0.0.1:1'
import numpy as np

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--candidate',type=Path)
p.add_argument('--candidate-sha256')
p.add_argument('--key',default='X_tool_camera_link')
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
assert not a.output.exists()
digest=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
read=lambda f:json.loads(f.read_bytes())
base=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
cand=base/'gen36_offline_resume_20261121_a02'
original=cand/'refit_canonical_board.py'
validator=base/'gen5_camera_arm_parameters_review_20261122_a01/handeye/validate.py'
old_results=base/'gen5_camera_arm_parameters_review_20261122_a01/handeye/results.json'
assert digest(original)=='207d665f641af73dd4844552ffae1fb9fbc0e74613ec9d83a0d7a4bccd75b8b3'
old=read(cand/'canonical_refit_results.json')
assert digest(cand/'canonical_refit_results.json')=='6a00693ebeead899093a2acec0e3a7dcc1b79f14f4f34b8ddc007300683adab5'
assert all(digest(Path(path))==sha for path,sha in old['sources'].items())
src=original.read_text().splitlines(True)
# Identical loader and score slice already used by the archived validator.
# Lines 42-49 containing fitting are explicitly omitted.
selected=''.join(src[:41]+src[49:84])
assert not any(isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='least_squares'
               for n in ast.walk(ast.parse(selected)))
archive={}
exec(compile(selected,str(original),'exec'),archive)
X0,fk,OPT,metric=[archive[k] for k in ('X0','fk','OPT','metric')]
# Extract the unchanged Gen5 evaluator and its camera-space input loading only.
src2=validator.read_text()
start=src2.index('with tarfile.open(b01.parent')
end=src2.index('\nj5=st.read(',start)
b01=base/'gen5_covered_poses_20261122_b01/analysis/board'
f=base/'gen5_fixed_board_followthrough_chBsdaby/registration/plane_validation.json'
import tarfile
ns=dict(np=np,json=json,tarfile=tarfile,b01=b01,f=f,X0=X0,OPT=OPT)
exec(compile(src2[start:end],str(validator),'exec'),ns)
prior=read(old_results)
variants={'deployed':X0,'archived18_bounded':np.asarray(prior['results']['archived18_bounded']['X_tool_camera_link'])}
candidate_binding=None
if a.candidate:
    assert a.candidate_sha256 and digest(a.candidate)==a.candidate_sha256
    candidate_data=read(a.candidate)
    value=candidate_data
    for key in a.key.split('.'):value=value[key]
    x=np.asarray(value,dtype=float)
    assert x.shape==(4,4) and np.isfinite(x).all()
    np.testing.assert_allclose(x[3],[0,0,0,1],atol=1e-12,rtol=0)
    np.testing.assert_allclose(x[:3,:3].T@x[:3,:3],np.eye(3),atol=1e-8,rtol=0)
    assert abs(np.linalg.det(x[:3,:3])-1)<1e-8
    variants['new_current_assembly']=x
    candidate_binding=dict(path=str(a.candidate),sha256=a.candidate_sha256,key=a.key)
started=time.monotonic();results={};parity={}
for label,x in variants.items():
    z=np.r_[1000*(x[:3,3]-X0[:3,3]),np.degrees(metric.from_matrix(x[:3,:3]@X0[:3,:3].T).as_rotvec()),np.zeros(4)]
    actual,offset=archive['matrices'](z)
    np.testing.assert_allclose(actual,x,atol=1e-12,rtol=0)
    assert np.array_equal(offset,np.zeros(6))
    six=archive['score'](z)
    g=ns['gen5'](x)
    assert six['bare_table']['count']==23 and six['black_mat_a04']['count']==9 and len(g['mm'])==9
    assert len(six)==6
    if label in prior['results']:
        oldv=prior['results'][label]
        diffs=[]
        for name,values in six.items():
            np.testing.assert_allclose(values['per_frame_mm'],oldv['six'][name]['per_frame_mm'],atol=1e-6,rtol=0)
            diffs.extend(np.abs(np.array(values['per_frame_mm'])-oldv['six'][name]['per_frame_mm']).tolist())
        np.testing.assert_allclose(g['mm'],oldv['gen5']['mm'],atol=1e-6,rtol=0)
        diffs.extend(np.abs(np.array(g['mm'])-oldv['gen5']['mm']).tolist())
        parity[label]=dict(all_frame_values_match=True,maximum_absolute_difference_mm=max(diffs))
    results[label]=dict(X_tool_camera_link=x.tolist(),z_translation_mm_rotation_deg=z[:6].tolist(),six=six,gen5=g,
        all_external_cases_within_7mm=all(v['max_mm']<=7 for v in six.values()) and max(g['mm'])<=7)
sources=dict(old['sources'])
for path in (original,validator,old_results,cand/'canonical_refit_results.json',f,b01.parent/'rgb/gen5_rgb_only_pose_crosscheck.tar.gz',Path(metric.__file__),Path(__file__)):
    sources[str(path)]=digest(path)
identities=dict(bare_table=[{k:v for k,v in row.items() if k in ('stamp_ns','source_stamp_ns','source_ns','frame_ns','stamp')} for row in archive['curr']['rows']],
    black_mat_a04=[r['source_ns'] for r in archive['a04']['rows'] if r['observed']],gen5=results['deployed']['gen5']['frame_ns'],
    history=[name for name in results['deployed']['six'] if name.startswith('history_')])
out=dict(scope='Original camera-space fitted planes and anchor footprints retained; only a single rigid hand-eye X changes. No segmentation rerun, no fitting or zero changes, no robot or ROS access.',
    candidate_binding=candidate_binding,threshold_mm=7.0,baseline_parity=parity,results=results,frame_identities=identities,
    source_sha256=sources,elapsed_evaluation_sec=time.monotonic()-started,physical_commands=0,formal_parameters_changed=False,
    caveat='Historical pre-repair assembly stability is not newly measured. Passing geometry replay would not certify online perception, motion, grasp or lifting.')
with a.output.open('x') as stream:json.dump(out,stream,ensure_ascii=False,indent=2,allow_nan=False)
print(json.dumps({'output':str(a.output),'parity':parity,'summary':{name:{'six':{k:[v['passes_7mm'],v['count'],v['max_mm']] for k,v in r['six'].items()},'gen5':[r['gen5']['threshold_7mm_pass'],len(r['gen5']['mm']),max(r['gen5']['mm'])]} for name,r in results.items()}},ensure_ascii=False))
