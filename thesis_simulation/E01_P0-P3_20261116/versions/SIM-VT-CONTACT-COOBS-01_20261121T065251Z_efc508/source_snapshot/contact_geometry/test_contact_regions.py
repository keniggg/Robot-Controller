"""Compile the exact scene and exercise region/phase guards without integration."""
from copy import deepcopy
from pathlib import Path
import hashlib
import json
import sys
from math import isfinite

import mujoco as mj
import numpy as np
from simulation_validation.research_carton_contact_regions import CartonContactGuard,preview_live_closure
from simulation_validation.trajectory_component import motion_contact_failure

root=Path(sys.argv[1])
cfg_path=root/'configs/contact_regions.json'
cfg=json.loads(cfg_path.read_bytes())
source=json.loads((root/'evidence/observed_start.json').read_bytes())
probe=json.loads((root/'audit/contact_geometry_zero_step_probe.json').read_bytes())
m=mj.MjModel.from_xml_path(str(root/'models/frozen_scene/model.xml'))
d=mj.MjData(m)
spec=mj.mjtState.mjSTATE_INTEGRATION
mj.mj_setState(m,d,np.asarray(source['state'],float),spec)
guard=CartonContactGuard(mj,np,m,cfg,source)
closure={'initial_commanded_opening_m':.05,'minimum_commanded_opening_m':.01956,'closing_steps':803,
        'closure_opening_speed_m_s':.019,'arrival':{'min_contact_onset_coordinate_clearance_m':.001}}
rechecks={}
for name in ('archived_grasp','archived_grasp_corrected_for_settled_carton_z','archived_measured_arm_4645'):
    d.qpos[:6]=probe['cases'][name]['arm']
    mj.mj_forward(m,d)
    row=preview_live_closure(guard,d,closure)
    assert row['status']=='PASS' and row['live_qpos_unchanged']
    assert all(i['active_force_contact'] and isfinite(i['normal_force_n']) for i in row['active_finite_pad_contacts'])
    rechecks[name]=row

# A real solver contact in the compiled scene tests local ROI and absolute row ownership.
d.qpos[6:8]=[-.0193,.0193]
mj.mj_forward(m,d)
during,reason=guard.classify(d,'finite_closure')
assert reason is None
actual=next(row for row in during if row['active_force_contact'])
assert actual['finger_side']=='right'
assert actual['geom2']==20 and actual['geom1']==21
assert actual['contact_index'] >= 0
assert motion_contact_failure([row for row in during if not row['pad_region_qualified']]) is None
_,still=guard.classify(d,'post_stop_observe')
assert still is None
before,rejection=guard.classify(d,'terminal_hold')
assert rejection=='CONTACT_BEFORE_FINITE_CLOSING' and not any(row['pad_region_qualified'] for row in before)
assert motion_contact_failure(before)=='PREGRASP_UNEXPECTED_PHYSICAL_CONTACT'

# Place an analytical witness inside the overall pad AABB but inside its tip notch.
# This tests the polygon rather than forging robot collision data.
wrong=deepcopy(actual)
wrong['pad_region_qualified']=False
wrong['active_force_contact']=False
rotation=d.xmat[8].reshape(3,3)
origin=d.xpos[8]
wrong['distance_m']=-1e-5
wrong['position_m']=(origin+rotation@np.asarray([0.,-.058,-.0005])+
                     .5*wrong['distance_m']*(-rotation[:,2])).tolist()
wrong['normal_contact_frame']=rotation[:,2].tolist() # geom1 is target
assert guard._pad(wrong,d,'finite_closure',20)=='CONTACT_OUTSIDE_FROZEN_FINITE_PAD'

right_patch=guard.regions[20]
assert guard._inside(np.asarray([0.,-.02]),right_patch['polygon'])
left_patch=guard.regions[18]
assert guard._inside(np.asarray([0.,.02]),left_patch['polygon'])
for bodies in (('Link6','diagnostic_target'),('Link7','detected_support'),('Link5','Link8')):
    other={'body1':bodies[0],'body2':bodies[1],'target_support':False}
    assert motion_contact_failure([other])=='PREGRASP_UNEXPECTED_PHYSICAL_CONTACT'
checks=dict(status='PASS',new_mj_steps=0,control_writes=0,official_vision_exposures=0,
            config_sha256=hashlib.sha256(cfg_path.read_bytes()).hexdigest(),
            static_preview_cases=rechecks,real_compiled_right_reference=actual,
            exact_compiled_mesh_polygon_and_triangles_per_side=24,
            real_contact_rejected_before_close=True,wrong_notch_rejected=True,
            inherited_other_robot_contacts_rejected=True,
            mechanical_net_gap_claim=False)
print(json.dumps(checks,ensure_ascii=False,indent=2))
