"""Conditional static bound near the reference. No simulator or controller imports."""
import csv
import json
from pathlib import Path

root=Path(__file__).resolve().parent
receipts=json.loads((root/'range_receipt.json').read_text())
reference=receipts['states']['reference']
# Independently chosen small inspection neighbourhood. No dynamic stop measurement.
angle_half=0.002
slider_half=0.0001
radius=receipts['furthest_robot_reach_upper_m']
reserve=0.0001  # Engineering bookkeeping allowance; not a rigorously bounded FCL solver error.
max_point_shift=radius*6*angle_half+slider_half
min_pair_bound=reference['min_unsigned_fcl_distance_m']-2*max_point_shift-reserve
assert min_pair_bound>0
joints=list(csv.DictReader((root/'joint_limits.csv').open()))
extents=[]
for i,(q,j) in enumerate(zip(reference['q8'],joints)):
    half=angle_half if i<6 else slider_half
    assert float(j['mj_lo']) <= q-half <= q+half <= float(j['mj_hi'])
    extents.append({'name':j['joint'],'unit':j['unit'],'lo':q-half,'hi':q+half})
summary={
 'interpretation':'Conditional local triangle-FCL clearance bound only if measured q stays in the full specified rectangle. No stop or velocity evidence.',
 'source_receipt':'range_receipt.json','source_fcl':'static_fcl_pairs.csv','pairs':85,
 'reference_q8':reference['q8'],'observed_q_rectangle':extents,'reference_control_limits':'unchanged, separate from q rectangle',
 'lever_arm_upper_m':radius,'joint_angle_halfwidth_rad':angle_half,
 'independent_observed_finger_halfwidth_m':slider_half,
 'point_displacement_upper_m':max_point_shift,'reference_fcl_min_distance_m':reference['min_unsigned_fcl_distance_m'],
 'pair_displacement_upper_m':2*max_point_shift,'engineering_roundoff_allowance_m':reserve,
 'local_all_pairs_lower_m':min_pair_bound,
 'assumptions':['original compiled collision meshes and transforms, double precision native FCL at the anchor, zero joint-origin offsets, fixed walls and mount',
 'A surface point on a finger is affected by at most one slider; a rotation moves it at most radius times the absolute angular change; the descendant lever is bounded by the same sum of chain offsets as the world envelope.',
 'Triangle-pair separation is 1-Lipschitz with respect to each surface displacement. Frozen mask of pair relations is required.',
 'qerr during stopping is not bounded by this choice of geometry box. Source historical state and soft-limit overshoot are not automatically covered.',
 'The bookkeeping reserve is not an independent bound on numeric/model error. Compliance with additional native execution guards is a separate obligation.'],
 'integration_permission':'BLOCKED'}
(root/'local_geometry_domain.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
print(min_pair_bound)
