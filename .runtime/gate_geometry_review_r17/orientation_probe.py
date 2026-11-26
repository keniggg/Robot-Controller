"""Small offline endpoint-only search. Never authorizes motion or a path."""
import argparse
from dataclasses import asdict
import gzip
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--receipts',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();W=Path(a.workspace);out=Path(a.output);assert not out.exists()
    sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
    from alicia_flexible_grasp.grasp import gripper_geometry as g
    from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk, FrozenObservationScene
    from alicia_flexible_grasp.vision.multiview_surface import FusedTargetSurface
    from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
    from tf.transformations import quaternion_matrix
    C=Path(a.receipts);start=time.time();cpu=time.process_time()
    def receipt(prefix):
        f=next(C.glob('sha256/'+prefix+'/*.json.gz'));raw=gzip.decompress(f.read_bytes())
        assert hashlib.sha256(raw).hexdigest()==f.name.split('.')[0]
        return json.loads(raw),hashlib.sha256(raw).hexdigest()
    d,dsha=receipt('f1');s,ssha=receipt('97')
    surface=FusedTargetSurface(TargetTrackIdentity(**s['identity']),np.array(s['points_base']),np.array(s['view_indices']),tuple(s['view_stamps_ns']),s['view_sources'])
    gr=g.GripperGeometry(**d['config']['evaluated_gripper']);fk=SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names'])
    scene=FrozenObservationScene(**{k:np.array(v) if k in ['center','normal','rotation','size'] else v for k,v in d['scene'].items()})
    qcmd=np.array(d['first_failed_sample']['joint_positions_rad']);sample=d['following_sample']
    bias=np.array(sample['sdk_positions_rad'])-sample['accepted_positions_rad'];q0=qcmd-bias
    values=d['plan_data']['poses_xyz_xyzw'][2];T0=quaternion_matrix(values[3:]);T0[:3,3]=values[:3]
    original_contact=json.loads(d['plan_data']['contact_geometry_evidence'])
    baseline_evidence,baseline_bounds=g.evaluate_bilateral_surface_evidence_and_bounds(surface,scene.center,T0[:3,1],T0[:3,2],gr,support_normal_base=s['reference']['support_normal_base'])
    assert abs(baseline_evidence.measured_width_m-original_contact['measured_contact_width_m'])<1e-12
    np.testing.assert_allclose(baseline_bounds,original_contact['contact_height_bounds_m'],rtol=0,atol=1e-12)
    n=scene.normal;shift=fk(qcmd)[:3,3]-fk(q0)[:3,3];tangent=shift-n*float(n@shift)
    long=T0[:3,0]-n*float(n@T0[:3,0]);long/=np.linalg.norm(long)
    remaining=.01825003812170441
    rows=[];passes=[]
    for yaw in [0.,-1.,1.,-2.,2.,-3.,3.,-4.,4.]:
        Q=Rotation.from_rotvec(n*np.deg2rad(yaw)).as_dcm();R=Q@T0[:3,:3]
        evidence,bounds=g.evaluate_bilateral_surface_evidence_and_bounds(surface,scene.center,R[:,1],R[:,2],gr,support_normal_base=s['reference']['support_normal_base'])
        # Always remeasure contact on its own bound phase-reference surface.
        if not evidence.ok or bounds is None or bounds[1]-bounds[0]+1e-9<.002:
            rows.append(dict(yaw_delta_deg=yaw,rejected='measured_bilateral_contact_height',bilateral=asdict(evidence),bounds=bounds));continue
        for frac in [.45,.50,.55,.60,.65]:
            for delta_long in [-.002,0.,.002]:
                T=T0.copy();T[:3,:3]=R
                T[:3,3]=scene.center+Q@(T0[:3,3]-scene.center)-frac*tangent+delta_long*long
                displacement=T[:3,3]-T0[:3,3]
                row=dict(yaw_delta_deg=yaw,half_residual_fraction=frac,long_offset_m=delta_long,translation_m=displacement.tolist(),translation_norm_m=float(np.linalg.norm(displacement)),
                    bilateral=asdict(evidence),height_bounds_m=bounds,required_opening_m=evidence.measured_width_m+.001)
                if row['translation_norm_m']>remaining or row['required_opening_m']>d['opening_m']:
                    row['rejected']='original_translation_or_opening';rows.append(row);continue
                contact=dict(gripper=gr,actual_T_base_tool0=T,planned_T_base_tool0=T,
                    contact_center_base=scene.center,contact_height_axis_base=R[:,2],contact_height_bounds_m=bounds,
                    minimum_contact_overlap_m=.002,support_normal_base=n,support_offset_m=scene.offset,opening_width_m=d['opening_m'])
                margin=evaluate_contact_height_margin(translation_evidence_limit_m=d['config']['grasp']['handeye_translation_max_error_m'],**contact)
                row['contact_height_margin']=margin
                if not margin['ok']:
                    row['rejected']='original_contact_height_margin';rows.append(row);continue
                def error(q):
                    F=fk(q)
                    rotation_error=Rotation.from_dcm(R.T@F[:3,:3]).as_rotvec()
                    return np.r_[10.*(F[:3,3]-T[:3,3]),rotation_error]
                solution=least_squares(error,q0,bounds=(fk.limits[:,0]+1e-9,fk.limits[:,1]-1e-9),xtol=1e-10,ftol=1e-10,gtol=1e-10,max_nfev=45)
                row['ik_residual']=error(solution.x).tolist()
                if np.linalg.norm(error(solution.x))>1e-6:
                    row['rejected']='offline_ik';rows.append(row);continue
                endpoints=[];ok=True
                for variant,q in [('nominal',solution.x),('predicted_command',solution.x+bias)]:
                    if np.any(q<fk.limits[:,0]) or np.any(q>fk.limits[:,1]):ok=False;break
                    F=fk(q);checks=[]
                    for body,center,size in g._stage_boxes(F,gr,d['opening_m'],'y','z'):
                        overlap,proof=g.gripper_target_overlap(fk,gr,d['opening_m'],body,F,center,size,scene)
                        clearance=float(np.min(g._box_corners(center,F[:3,:3],size)@n+scene.offset))
                        good=not overlap and clearance>=gr.support_clearance_m
                        ok=ok and good
                        checks.append(dict(body=body,target_overlap=bool(overlap),support_clearance_m=clearance,cad_proof=proof,passed=bool(good)))
                    endpoints.append(dict(variant=variant,q=q.tolist(),T_base_tool=F.tolist(),checks=checks))
                row['endpoints']=endpoints;row['endpoint_pair_passed']=bool(ok)
                row['rejected']=None if ok else 'original_endpoint_target_or_support'
                rows.append(row)
                if ok:passes.append(len(rows)-1);print('PASS',yaw,frac,delta_long,row['translation_norm_m'],flush=True)
    result=dict(schema=1,diagnostic_only=True,execution_authorized=False,path_verified=False,physical_success=False,
      limitation='New endpoint families require original complete registered geometry, exact paths, whole-arm collision, fresh source/epoch/owner and execution checks; none are authorized here.',
      receipt_sha256=dsha,surface_sha256=ssha,surface_frame='phase_reference_base_estimate',
      original_measured_contact_reproduced=True,maximum_added_translation_m=remaining,maximum_yaw_delta_deg=4.,
      source_support_normal_for_bilateral=s['reference']['support_normal_base'],scene_support_normal_for_collision=scene.normal.tolist(),
      pass_indices=passes,rows=rows,script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
      resource=dict(cpu_affinity=sorted(os.sched_getaffinity(0)),elapsed_s=time.time()-start,cpu_s=time.process_time()-cpu))
    out.write_text(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print('RESULT',len(rows),len(passes),'SHA256',hashlib.sha256(out.read_bytes()).hexdigest(),flush=True)


if __name__=='__main__':main()
