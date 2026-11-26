"""Reapply every original endpoint body gate and independently clip all SAT hits."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from mesh_diagnostic import module,triangles,tri_box,clipped_triangle


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--receipts',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();W=Path(a.workspace);out=Path(a.output);assert not out.exists()
    sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
    from alicia_flexible_grasp.grasp import gripper_geometry as g
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk,FrozenObservationScene
    cad=module(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/finger_cad_separation.py');assets=cad._validated_assets();rows=[]
    for path in sorted(Path(a.receipts).glob('sha256/*/*.json.gz')):
        raw=gzip.decompress(path.read_bytes());sha=hashlib.sha256(raw).hexdigest();assert sha==path.name.split('.')[0]
        d=json.loads(raw)
        if d['kind']!='contact_curve_failure':continue
        gr=g.GripperGeometry(**d['config']['evaluated_gripper']);fk=SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names'])
        scene=FrozenObservationScene(**{k:np.array(v) if k in ['center','normal','rotation','size'] else v for k,v in d['scene'].items()})
        sample=d['following_sample'];bias=np.array(sample['sdk_positions_rad'])-sample['accepted_positions_rad'];qc=np.array(d['first_failed_sample']['joint_positions_rad'])
        row=dict(receipt_sha256=sha,variants={})
        for name,q in [('nominal_reconstructed',qc-bias),('recorded_predicted_command',qc)]:
            T=fk(q);checks=[]
            for body,center,size in g._stage_boxes(T,gr,d['opening_m'],'y','z'):
                overlap,proof=g.gripper_target_overlap(fk,gr,d['opening_m'],body,T,center,size,scene)
                support=float(np.min(g._box_corners(center,T[:3,:3],size)@scene.normal+scene.offset))
                checks.append(dict(body=body,target_overlap=bool(overlap),support_clearance_m=support,passed=bool(not overlap and support>=gr.support_clearance_m),proof=proof))
            row['variants'][name]=dict(passed=all(x['passed'] for x in checks),checks=checks)
        body=d['first_failed_sample']['body']
        t,_=triangles(cad,assets,assets[cad._REFERENCE_URDF].decode(),cad._REFERENCE_URDF,
            'right_finger' if body=='left_finger' else 'left_finger',.025 if body=='left_finger' else -.025,-.5 if body=='left_finger' else .5,d['opening_m'])
        T=fk(qc);target=(t@T[:3,:3].T+T[:3,3]-scene.center)@scene.rotation
        hits,_=tri_box(target,scene.size/2);empty=[];maxoutside=0.;maxplaneresidual=0.
        for i in hits:
            poly=clipped_triangle(target[i],scene.size/2)
            if not len(poly):empty.append(int(i));continue
            maxoutside=max(maxoutside,float(np.max(np.abs(poly)-scene.size/2)))
            normal=np.cross(target[i,1]-target[i,0],target[i,2]-target[i,0]);norm=np.linalg.norm(normal)
            if norm>1e-14:maxplaneresidual=max(maxplaneresidual,float(np.max(np.abs((poly-target[i,0])@(normal/norm)))))
        assert not empty and maxoutside<1e-12 and maxplaneresidual<1e-12
        row['independent_clipping_validation']=dict(raw_triangle_sat_hits=len(hits),empty_clipped_intersections=len(empty),max_box_boundary_residual_m=maxoutside,max_triangle_plane_residual_m=maxplaneresidual)
        rows.append(row)
    data=dict(schema=1,diagnostic_only=True,execution_authorized=False,path_verified=False,physical_success=False,
        rows=rows,nominal_all_bodies_pass_count=sum(r['variants']['nominal_reconstructed']['passed'] for r in rows),
        command_all_bodies_pass_count=sum(r['variants']['recorded_predicted_command']['passed'] for r in rows),
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    out.write_text(json.dumps(data,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print('COUNTS',data['nominal_all_bodies_pass_count'],data['command_all_bodies_pass_count'],'SHA256',hashlib.sha256(out.read_bytes()).hexdigest())


if __name__=='__main__':main()
