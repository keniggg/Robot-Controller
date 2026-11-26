"""Independent frozen witness checks; exact driver codec, no hardware or ROS I/O."""
import argparse
from dataclasses import asdict
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--witness',required=True);p.add_argument('--codec',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();W=Path(a.workspace);out=Path(a.output);assert not out.exists()
    sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
    sys.path.insert(0,str(W/'.runtime/gate_geometry_review_r17'))
    from mesh_diagnostic import fk as independent_fk
    from alicia_flexible_grasp.grasp import gripper_geometry as g
    from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk,FrozenObservationScene
    from alicia_flexible_grasp.vision.multiview_surface import FusedTargetSurface
    from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
    from tf.transformations import quaternion_matrix
    start=time.time();cpu=time.process_time();wraw=Path(a.witness).read_bytes();wsha=hashlib.sha256(wraw).hexdigest()
    assert wsha=='73d35d37c028e648237b77b20bf1e2bf616948b8fe39a22c69610126ea7e050b'
    witnesses=json.loads(wraw);rows=[]
    def frozen(path,expected):
        raw=gzip.decompress(Path(path).read_bytes());assert hashlib.sha256(raw).hexdigest()==expected
        return json.loads(raw)
    def quantize(q):
        run=subprocess.run([a.codec],input='\n'.join(format(float(x),'.17g') for x in q)+'\n',text=True,capture_output=True,check=True)
        values=[line.split() for line in run.stdout.splitlines()];assert len(values)==6
        return np.array([float(r[1]) for r in values]),[int(r[0]) for r in values]
    for witness in witnesses:
        d=frozen(witness['input_receipt'],witness['input_sha256']);s=frozen(witness['surface_source'],witness['surface_raw_sha256'])
        assert s['coordinate_frame']=='phase_reference_base_estimate'
        assert hashlib.sha256(d['model']['xml'].encode()).hexdigest()==witness['model_sha256']==d['model']['sha256']
        fk=SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names']);gr=g.GripperGeometry(**d['config']['evaluated_gripper'])
        scene=FrozenObservationScene(**{k:np.array(v) if k in ['center','normal','rotation','size'] else v for k,v in d['scene'].items()})
        surface=FusedTargetSurface(TargetTrackIdentity(**s['identity']),np.array(s['points_base']),np.array(s['view_indices']),tuple(s['view_stamps_ns']),s['view_sources'])
        evidence=json.loads(d['plan_data']['contact_geometry_evidence']);pose=d['plan_data']['poses_xyz_xyzw'][2]
        T0=quaternion_matrix(pose[3:]);T0[:3,3]=pose[:3]
        bilateral,bounds=g.evaluate_bilateral_surface_evidence_and_bounds(surface,evidence['contact_center_base'],T0[:3,1],T0[:3,2],gr,support_normal_base=s['reference']['support_normal_base'])
        assert asdict(bilateral)==witness['bilateral_recomputed']
        np.testing.assert_array_equal(bounds,evidence['contact_height_bounds_m'])
        sample=d['following_sample'];bias=np.array(sample['sdk_positions_rad'])-sample['accepted_positions_rad'];np.testing.assert_array_equal(bias,witness['sdk_bias_rad'])
        limit=d['config']['grasp']['handeye_translation_max_error_m'];assert limit==witness['translation_evidence_limit_m']
        def height(planned,actual):
            return evaluate_contact_height_margin(translation_evidence_limit_m=limit,gripper=gr,planned_T_base_tool0=planned,actual_T_base_tool0=actual,
                contact_center_base=evidence['contact_center_base'],contact_height_axis_base=evidence['contact_height_axis_base'],
                contact_height_bounds_m=bounds,minimum_contact_overlap_m=evidence['minimum_contact_overlap_m'],
                support_normal_base=scene.normal,support_offset_m=scene.offset,opening_width_m=d['opening_m'])
        def endpoint(q):
            assert np.all(q>=fk.limits[:,0]) and np.all(q<=fk.limits[:,1])
            T=fk(q);other=independent_fk(d['model']['xml'],d['checked_curve']['joint_names'],q)
            delta=float(np.max(np.abs(T-other)));assert delta<1e-12
            checks=[]
            for body,center,size in g._stage_boxes(T,gr,d['opening_m'],'y','z'):
                collision,proof=g.gripper_target_overlap(fk,gr,d['opening_m'],body,T,center,size,scene)
                support=float(np.min(g._box_corners(center,T[:3,:3],size)@scene.normal+scene.offset))
                checks.append(dict(body=body,collision=bool(collision),support_clearance_m=support,passed=bool(not collision and support>=.003),proof=proof))
            return dict(q=q.tolist(),T=T.tolist(),independent_fk_max_difference=delta,checks=checks,passed=all(x['passed'] for x in checks))
        trial=next(t for t in witness['trials'] if t['mode']=='joint_lateral_normal');q=np.array(trial['nominal_joints']);translation=np.array(trial['translation_base_m'])
        assert np.linalg.norm(translation)<witness['remaining_bound_m']
        planned=T0.copy();planned[:3,3]+=translation
        quantized,counts=quantize(q+bias)
        actual=quantized-bias
        variants=[('nominal',q),('command',q+bias),('quantized_command',quantized),('quantized_predicted_actual',actual)]
        row=dict(family_index=witness['index'],input_sha256=witness['input_sha256'],surface_sha256=witness['surface_raw_sha256'],model_sha256=fk.model_sha256,
            frozen_target_unchanged=True,full_1795_point_bilateral_recomputed_exact=True,bilateral=asdict(bilateral),bounds_m=bounds,
            translation_m=translation.tolist(),translation_norm_m=float(np.linalg.norm(translation)),normal_translation_m=float(translation@scene.normal),
            codec_counts=counts,variants={},height_comparisons={})
        for name,value in variants:
            author=next(c for c in trial['production_endpoint_checks'] if c['curve']==name)
            difference=float(np.max(np.abs(value-author['joints_rad'])));assert difference<1e-14
            er=endpoint(value);er['max_author_joint_difference_rad']=difference
            row['variants'][name]=er
            if name in ('nominal','quantized_predicted_actual'):row['height_comparisons'][name]=height(planned,np.array(er['T']))
        row['goal_translation_error_m']=float(np.linalg.norm(np.array(row['variants']['nominal']['T'])[:3,3]-planned[:3,3]))
        row['goal_rotation_error_rad']=float(np.linalg.norm(Rotation.from_dcm(planned[:3,:3].T@np.array(row['variants']['nominal']['T'])[:3,:3]).as_rotvec()))
        for label,displacement in [('original',np.zeros(3)),('lateral_component',translation-scene.normal*(translation@scene.normal)),('normal_component',scene.normal*(translation@scene.normal)),('combined_exact_pose',translation)]:
            T=T0.copy();T[:3,3]+=displacement;row['height_comparisons'][label]=height(T,T)
        # Three bounded interior normal offsets test numerical fragility, not a global search.
        row['interior_probes']=[]
        for retreat in [.0001,.00025,.0005]:
            target=planned.copy();target[:3,3]-=retreat*scene.normal
            def err(value):
                F=fk(value)
                return np.r_[10*(F[:3,3]-target[:3,3]),Rotation.from_dcm(target[:3,:3].T@F[:3,:3]).as_rotvec()]
            solve=least_squares(err,q,bounds=(fk.limits[:,0]+1e-9,fk.limits[:,1]-1e-9),gtol=1e-11,xtol=1e-11,ftol=1e-11,max_nfev=45)
            assert np.linalg.norm(err(solve.x))<1e-7
            qs,codes=quantize(solve.x+bias);qa=qs-bias
            check={name:endpoint(value) for name,value in [('nominal',solve.x),('command',solve.x+bias),('quantized_command',qs),('quantized_predicted_actual',qa)]}
            hnom=height(target,fk(solve.x));hactual=height(target,fk(qa))
            row['interior_probes'].append(dict(normal_retreat_m=retreat,translation_m=(target[:3,3]-T0[:3,3]).tolist(),codec_counts=codes,variants=check,
                height_nominal=hnom,height_quantized_actual=hactual,all_endpoint_and_height_passed=bool(all(x['passed'] for x in check.values()) and hnom['ok'] and hactual['ok'])))
        rows.append(row)
        print(json.dumps(dict(family=row['family_index'],all_four_endpoint_passed=all(x['passed'] for x in row['variants'].values()),height={k:dict(ok=v['ok'],symmetric_mm=1000*v['maximum_symmetric_normal_translation_m']) for k,v in row['height_comparisons'].items()},interior=[dict(retreat_mm=1000*x['normal_retreat_m'],all_passed=x['all_endpoint_and_height_passed']) for x in row['interior_probes']])),flush=True)
    result=dict(schema=1,diagnostic_only=True,execution_authorized=False,physical_grasp_success=False,complete_curves_checked=False,whole_arm_moveit_checked=False,
        future_constant_bias_verified=False,witness_path=a.witness,witness_sha256=wsha,rows=rows,
        remaining_required_checks=['exact new contact evidence freeze through production registered gate','complete nominal/predicted curves','whole-arm collision and original request/epoch/owner checks'],
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),codec_binary_sha256=hashlib.sha256(Path(a.codec).read_bytes()).hexdigest(),
        codec_source_sha256=hashlib.sha256((W/'src/real-arm/alicia_d_driver/include/alicia_d_driver/sdk_position_codec.hpp').read_bytes()).hexdigest(),
        resource=dict(cpu_affinity=sorted(os.sched_getaffinity(0)),elapsed_s=time.time()-start,cpu_s=time.process_time()-cpu))
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print('OUTPUT_SHA256',hashlib.sha256(out.read_bytes()).hexdigest(),flush=True)


if __name__=='__main__':main()
