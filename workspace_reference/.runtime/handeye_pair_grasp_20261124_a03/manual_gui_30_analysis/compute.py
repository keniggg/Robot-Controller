"""Frozen offline cross-validation of the GUI's paired hand-eye observations."""
from pathlib import Path
import hashlib,json,sys
import cv2
import numpy as np
from transforms3d.quaternions import quat2mat, mat2quat

SOURCE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye_gui_manual_collection_20261124_a01')

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def matrix(value):
    result = np.eye(4)
    x, y, z, w = value['xyzw']
    result[:3, :3] = quat2mat([w, x, y, z])
    result[:3, 3] = value['xyz_m']
    return result

def rotation_angle_deg(rotation):
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(rotation)[0])))

P=Path(__file__).resolve().parent
plan=json.loads((P/'FROZEN_PLAN.json').read_bytes())
assert sha(SOURCE/'samples_0030.json')==plan['source_final_sha256']
for f,h in plan['inputs'].items():
    assert sha(Path(f))==h
audit=json.loads((P/'input_audit_verified.json').read_bytes())
data=json.loads((SOURCE/'samples_0030.json').read_bytes())['samples']
B=np.array([matrix(s['T_base_tool']) for s in data])
C=np.array([matrix(s['T_camera_board']) for s in data])
base=audit['baseline']
old=matrix(dict(xyz_m=base['tool_from_camera_xyz_m'],xyzw=base['tool_from_camera_xyzw']))
board_center=np.array([.09,.0675,0,1])
nine=np.array([[x,y,0,1] for y in [0,.0675,.135] for x in [0,.09,.18]])
methods={'Tsai-Lenz':cv2.CALIB_HAND_EYE_TSAI,'Park':cv2.CALIB_HAND_EYE_PARK,
         'Horaud':cv2.CALIB_HAND_EYE_HORAUD,'Andreff':cv2.CALIB_HAND_EYE_ANDREFF,
         'Daniilidis':cv2.CALIB_HAND_EYE_DANIILIDIS}


def rotation_mean(rotations):
    m=rotations.sum(axis=0)
    u,_,v=np.linalg.svd(m)
    d=np.eye(3);d[2,2]=np.linalg.det(u@v)
    return u@d@v


def solve(indices,method):
    r,t=cv2.calibrateHandEye([B[i,:3,:3] for i in indices],[B[i,:3,3] for i in indices],
                            [C[i,:3,:3] for i in indices],[C[i,:3,3] for i in indices],method=methods[method])
    X=np.eye(4);X[:3,:3]=r;X[:3,3]=np.ravel(t)
    assert np.isfinite(X).all() and np.max(abs(r.T@r-np.eye(3)))<1e-6 and abs(np.linalg.det(r)-1)<1e-6
    return X


def summarize(values):
    a=np.array(values)
    return dict(n=len(a),p50=float(np.median(a)),p95=float(np.percentile(a,95)),
                maximum=float(a.max()),rms=float(np.sqrt(np.mean(a*a))))


def evaluate(X,train,test):
    G=B@X@C
    centers=(G@board_center)[:,:3]
    center=centers[train].mean(0)
    rot=rotation_mean(G[train,:3,:3])
    origin=center-rot@board_center[:3]
    reference=(rot@nine[:,:3].T).T+origin
    rows=[]
    for i in test:
        points=(G[i]@nine.T).T[:,:3]
        rows.append(dict(index=i+1,center_mm=float(np.linalg.norm(centers[i]-center)*1000),
            rotation_deg=rotation_angle_deg(rot.T@G[i,:3,:3]),
            nine_point_max_normal_mm=float(np.max(abs((points-reference)@rot[:,2]))*1000)))
    summary={key:summarize([row[key] for row in rows]) for key in ('center_mm','rotation_deg','nine_point_max_normal_mm')}
    distances=np.linalg.norm(centers[test,None]-centers[None,test],axis=-1)*1000
    return dict(rows=rows,summary=summary,pairwise_max_center_mm=float(distances.max()))


def variation(A,B):
    return dict(translation_vector_mm=float(np.linalg.norm(A[:3,3]-B[:3,3])*1000),
        rotation_deg=rotation_angle_deg(A[:3,:3].T@B[:3,:3]))


def run(indices,method):
    full=solve(indices,method)
    folds=[]
    old_rows=[]; new_rows=[]
    for fold in plan['folds']:
        train=[i-1 for i in fold['train'] if i-1 in indices]
        test=[i-1 for i in fold['test'] if i-1 in indices]
        x=solve(train,method)
        oe=evaluate(old,train,test);ne=evaluate(x,train,test)
        old_rows.extend(oe['rows']);new_rows.extend(ne['rows'])
        folds.append(dict(train=[i+1 for i in train],test=[i+1 for i in test],matrix=x.tolist(),
            relative_to_full=variation(x,full),old=oe,new=ne))
    cv={}
    for key,rows in [('old',old_rows),('new',new_rows)]:
        assert sorted(row['index'] for row in rows)==sorted(i+1 for i in indices)
        cv[key]={metric:summarize([row[metric] for row in rows])
                 for metric in ('center_mm','rotation_deg','nine_point_max_normal_mm')}
    return dict(method=method,indices=[i+1 for i in indices],full_matrix=full.tolist(),
                full_translation_mm=(full[:3,3]*1000).tolist(),
                full_quaternion_xyzw=mat2quat(full[:3,:3])[[1,2,3,0]].tolist(),
                full_vs_existing=variation(full,old),cross_validation=cv,folds=folds,
                full_fit_new=evaluate(full,indices,indices),full_fit_old=evaluate(old,indices,indices))


def main():
    indices=list(range(30))
    results={}
    for method in methods:
        try:
            results[method]=run(indices,method)
        except (cv2.error,AssertionError) as e:
            results[method]=dict(error=str(e))
    excluded=plan['sensitivity']['excluded_indices']
    limited=[i for i in indices if i+1 not in excluded]
    sensitivity=run(limited,'Tsai-Lenz')
    result=dict(plan_sha256=sha(P/'FROZEN_PLAN.json'),cv2_version=cv2.__version__,cv2_file=cv2.__file__,
                numpy_version=np.__version__,primary_method='Tsai-Lenz',
                methods=results,within_urdf_sensitivity=sensitivity,baseline=base,
                limits_mismatch='GUI sliders +/-3.14rad; J1 URDF +/-2.16rad and J5 [-1.57,1.5]rad. These limits are inherited from the original URDF.',
                measurement_scope='Board center and orientation consistency. Raw image messages were not preserved by this GUI audit.',
                deployment=False,physical_commands=0)
    encoded=json.dumps(result,indent=2,allow_nan=False)
    output = Path(sys.argv[1]) if len(sys.argv)>1 else P/'RESULTS.json'
    with output.open('x') as f:f.write(encoded+'\n')
    for name,r in results.items():
        if 'error' in r:
            print(name,r);continue
        print(name,json.dumps(dict(delta=r['full_vs_existing'],old_cv=r['cross_validation']['old'],new_cv=r['cross_validation']['new'],
             full_pair_max=r['full_fit_new']['pairwise_max_center_mm']),indent=2))
    print('sensitivity',json.dumps(sensitivity['cross_validation'],indent=2))


if __name__=='__main__':
    main()
