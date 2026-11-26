"""Read-only original collision-gate replay of captured sensor-derived inputs."""
import argparse
import json
import os
from pathlib import Path
import numpy as np
from .evidence import checked_path, reference, write_new, plain
from .candidate_height import raised_transform


def load_inputs(path):
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, InferredBoxContactEvidence
    row=json.loads(Path(path).read_text());kw=row['kwargs']
    kw['robot_description']=checked_path(kw['robot_description']['text']).read_text()
    kw['target_points_base']=np.load(checked_path(kw['target_points_base']['array']),allow_pickle=False)
    kw['gripper']=GripperGeometry(**kw['gripper'])
    kw['bilateral_surface_evidence']=InferredBoxContactEvidence(**kw['bilateral_surface_evidence'])
    return kw


def main():
    from alicia_flexible_grasp.grasp.gripper_geometry import (
        evaluate_explicit_candidate, ANALYTICAL_PALM_CENTER_TOOL_XYZ_M,
        GRIPPER_CONTRACT_TOLERANCE_M)
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receipts',type=Path,required=True);args=parser.parse_args()
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);results=[]
    for path in sorted(args.receipts.glob('candidate_gate_*.json')):
        kw=load_inputs(path);before=evaluate_explicit_candidate(**kw)
        t,proposal=raised_transform(kw['grasp_T_base_tool'],kw['obb_center_base'],kw['R_base_obb'],
            kw['obb_size_xyz_m'],kw['support_normal_base'],ANALYTICAL_PALM_CENTER_TOOL_XYZ_M,
            kw['gripper'].palm_size_xyz_m,GRIPPER_CONTRACT_TOLERANCE_M)
        delta=t[:3,3]-np.asarray(kw['grasp_T_base_tool'])[:3,3]
        after_kw=dict(kw,candidate_tool0_base=np.asarray(kw['candidate_tool0_base'])+delta)
        for name in ('pregrasp_T_base_tool','approach_T_base_tool','grasp_T_base_tool','lift_T_base_tool'):
            after_kw[name]=np.array(kw[name],dtype=float);after_kw[name][:3,3]+=delta
        after=evaluate_explicit_candidate(**after_kw)
        # A half-shift sensitivity contrast. Projection separation is
        # sufficient, not necessary: a tilted box may already separate on
        # another SAT axis. Preserve that real verdict rather than asserting
        # that every half-shift is unsafe.
        partial=dict(after_kw,candidate_tool0_base=np.asarray(kw['candidate_tool0_base'])+delta*.5)
        for name in ('pregrasp_T_base_tool','approach_T_base_tool','grasp_T_base_tool','lift_T_base_tool'):
            partial[name]=np.array(kw[name],dtype=float);partial[name][:3,3]+=delta*.5
        negative=evaluate_explicit_candidate(**partial)
        results.append(dict(source=reference(path),before=plain(before),proposal=proposal,
            after=plain(after),half_translation_negative=plain(negative)))
    write_new(output/'replay_results.json',dict(schema=1,rows=results,real_mj_step_calls=0,
        scope='original full analytical gate replay only; no MoveIt, motion, grasp or lift acceptance',
        original_safety_gates_changed=False))
    print(json.dumps(dict(cases=len(results),before_pass=sum(r['before']['ok'] for r in results),
        after_pass=sum(r['after']['ok'] for r in results),negative_pass=sum(r['half_translation_negative']['ok'] for r in results))))


if __name__=='__main__':main()
