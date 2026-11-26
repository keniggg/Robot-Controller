"""Attribute the orientation difference of the two archived URDFs, without fitting."""
import hashlib
import itertools
import json
import math
import sys
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

MAINT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
ROOT = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
PRIOR = MAINT / 'gen36_handeye_refit_crosscheck_20261121_a01/inputs'
sys.path.insert(0, str(PRIOR))
from compare_frozen_pairs import MODELS, metric, sha

def xml_rotations(p):
    joints = {j.get('name'):j for j in ElementTree.parse(p).findall('joint')}
    names = [f'Joint{i}' for i in range(1,7)]
    vals = []
    for name in names:
        j = joints[name]
        rpy = np.fromstring(j.find('origin').get('rpy'), sep=' ')
        axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
        vals.append((metric.matrix(Rotation.from_euler('xyz',rpy)),axis,rpy))
    return vals

def magnitude(m):
    return float(np.degrees(np.linalg.norm(metric.from_matrix(m).as_rotvec())))

def rot_product(chain,q):
    basis = np.eye(3)
    for (fixed,axis,_),v in zip(chain,q):
        basis = basis @ fixed @ metric.rotation(axis,v)
    return basis

def rel(chain,a,b,offset):
    ra = rot_product(chain,a+offset)
    rb = rot_product(chain,b+offset)
    return magnitude(ra.T@rb)

def main(out):
    files={}
    def read(p):
        files[str(p)]=sha(p)
        return json.loads(p.read_text())
    path=MAINT/'gen36_offline_resume_20261121_a02/manual_pixel_center_recompute.json'
    manual=read(path)
    old, new = (MODELS[name] for name in ['archived_predecessor','deployed'])
    for filename, digest in [old[:2],old[2:],new[:2],new[2:]]:
        assert sha(filename)==digest
        files[str(filename)]=digest
    oldchain, newchain = (xml_rotations(model[0]) for model in (old,new))
    originals=[metric.MetricFk(m[0].read_text()) for m in (old,new)]
    changed = []
    joint_info=[]
    delta_deg=np.zeros(6)
    for k,(o,n) in enumerate(zip(oldchain,newchain)):
        assert np.array_equal(o[1],n[1])
        difference = metric.from_matrix(o[0].T @ n[0]).as_rotvec()
        zero = float(o[1] @ difference)
        assert np.linalg.norm(difference-o[1]*zero)<1e-12
        assert np.max(abs(o[0]@metric.rotation(o[1],zero)-n[0]))<1e-12
        delta_deg[k]=np.degrees(zero)
        if abs(zero)>1e-10:
            changed.append(k)
        joint_info.append(dict(joint=k+1,axis=o[1].tolist(),rpy_old_rad=o[2].tolist(),rpy_deployed_rad=n[2].tolist(),equivalent_zero_shift_deg=delta_deg[k]))
    assert changed==[1,2,3,4]
    stations=[];bag_info=[]
    for s in manual['stations']:
        origin=read(Path(s['source']))
        bag_path=Path(origin['capture'])/'arrival.bag'
        with rosbag.Bag(str(bag_path)) as bag:
            topics=list(bag.get_type_and_topic_info().topics)
            bag_info.append(dict(path=str(bag_path),topics=topics,archive_sha256=origin['bag_sha256']))
        good=[x for x in origin['rows'] if x['qualified_rgb']]
        q=np.array(good[0]['accepted_before_q_rad'])[:6]
        assert all(np.array_equal(np.array(v)[:6],q) for x in good for v in (x['accepted_before_q_rad'],x['accepted_after_q_rad']))
        stations.append(q)
    pairs=[]
    for pair in manual['station_pairs']:
        i,j=pair['stations'];a,b=stations[i-1],stations[j-1]
        obs=pair['visual_angle_after_deg']['median']
        pred=[rel(c,a,b,np.zeros(6)) for c in [oldchain,newchain]]
        for fk,v,model in zip(originals,pred,[old,new]):
            X = metric.handeye(model[2])[0][:3,:3]
            rf=(fk(a)[:3,:3]@X).T@(fk(b)[:3,:3]@X)
            assert abs(magnitude(rf)-v)<1e-8
        assert abs(pred[1]-pair['fixed_robot_angle_deg']['median'])<1e-7
        def substitute(indices):
            zero=np.zeros(6)
            ix=list(indices);zero[ix]=np.radians(delta_deg[ix])
            return rel(oldchain,a,b,zero)
        assert abs(substitute(changed)-pred[1])<1e-8
        # Symmetric attribution of the actual baseline->deployed change only.
        impact=np.zeros(6)
        for order in itertools.permutations(changed):
            previous=pred[0]
            for l,k in enumerate(order):
                value=substitute(order[:l+1]);impact[k]+=value-previous;previous=value
        impact/=math.factorial(len(changed))
        assert abs(sum(impact)-(pred[1]-pred[0]))<1e-9
        slopes=[]
        for k in range(6):
            z=np.zeros(6);z[k]=math.radians(.001)
            slopes.append((rel(newchain,a,b,z)-rel(newchain,a,b,-z))/.002)
        assert max(abs(slopes[0]),abs(slopes[-1]),abs(slopes[1]-slopes[2]))<1e-7
        pairs.append(dict(pair=[i,j],n_correlated_frame_pairs=pair['correlated_frame_pairs'],vision_deg=obs,old_deg=pred[0],current_deg=pred[1],old_error_deg=pred[0]-obs,current_error_deg=pred[1]-obs,
                          current_jacobian_deg_per_deg=slopes,baseline_to_current_delta_attributed_deg=impact.tolist()))
    for jacrange in [pairs]:
        mat=np.array([r['current_jacobian_deg_per_deg'] for r in jacrange])
        singular=np.linalg.svd(mat,compute_uv=False)
    summ={}
    for key in ['old_error_deg','current_error_deg']:
        v=np.array([r[key] for r in pairs])
        summ[key]=dict(rms=float(np.sqrt(np.mean(v**2))),max_absolute=float(np.max(abs(v))),median_absolute=float(np.median(abs(v))))
    result=dict(models=joint_info,accepted_q_deg=np.degrees(stations).tolist(),pairs=pairs,ten_pair_summary=summ,singular_values=singular.tolist(),jacobian_rank_tol_1e_7=int(np.sum(singular>1e-7)),source_hashes=files,station_bag_info=bag_info,
            scope='Archived stationary accepted feedback, fixed board and visual observations. No refit, runtime changes, or hardware access. Contribution is only the difference between shipped XMLs, not a calibrated physical joint error. Station bags lack same-session raw SDK 06/00. All ten pairs share five station poses.')
    out.mkdir()
    with (out/'result.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    with (out/Path(__file__).name).open('xb') as f:f.write(Path(__file__).read_bytes())
    print(json.dumps(dict(summary=summ,focus=next(x for x in pairs if x['pair']==[2,4]),joint_changes=delta_deg.tolist(),rank=result['jacobian_rank_tol_1e_7']),indent=2))

if __name__=='__main__':
    main(Path(sys.argv[1]))
