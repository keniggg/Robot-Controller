"""Create a frozen fixed-reference policy from SHA-locked historical sources."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for z in iter(lambda:f.read(1024*1024),b''):h.update(z)
    return h.hexdigest()

def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--root',type=Path,required=True)
    a.add_argument('--preflight-result',default='raw/preflight/hold_preflight.json')
    a=a.parse_args()
    r=a.root.resolve()
    sys.path.insert(0,str(r/'source/worktree'))
    from simulation_validation.research_control_handoff import (
        COLLISION_MODEL, SOURCE_SNAPSHOT, HISTORICAL_FIXTURE, BUDGET, STILL, SUPPORT, RUN, GROUP, STEP, T,
    )
    l=json.loads((r/'audit/locked_inputs.json').read_bytes())
    def ref(k):
        val=dict(path=k,sha256=sha(r/k))
        if k in l:assert val['sha256']==l[k]['sha256'],k
        return val
    model_rel='models/frozen_scene/model.xml'
    source_rel='evidence/settled_snapshot.json'
    fixture_rel='evidence/historical_fixture_contract.json'
    assert ref(model_rel)['sha256']==COLLISION_MODEL
    assert ref(source_rel)['sha256']==SOURCE_SNAPSHOT
    assert ref(fixture_rel)['sha256']==HISTORICAL_FIXTURE
    raw=json.loads((r/source_rel).read_bytes())['original_initial']
    p=Path(raw['path'])
    assert sha(p)==raw['sha256']
    initial='evidence/historical_nominal_carton_pose.json'
    if not (r/initial).exists():
        with (r/initial).open('xb') as to,p.open('rb') as src:shutil.copyfileobj(src,to)
    assert sha(r/initial)==raw['sha256']
    assets=[]
    for n in ET.parse(r/model_rel).findall('.//*[@file]'):
        name=n.attrib['file']
        assert len(Path(name).parts)==1
        child='models/frozen_scene/'+name
        if not (r/child).is_file():child='models/frozen_scene/assets/'+name
        assert child in l,child
        x=ref(child)
        if x not in assets:assets.append(x)
    out=dict(schema=1,kind='source1562_post_settle_fixed_reference_hold',
        model=ref(model_rel),model_assets=assets,source_snapshot=ref(source_rel),
        source_reconstruction=ref('evidence/settle03_restore_independent_link.json'),
        historical_fixture=ref(fixture_rel),source_initial_configuration=ref(initial),
        carton_geometry_profile=ref('evidence/geometry_envelope.json'),
        settling_policy=ref('evidence/settling_policy.json'),
        source_native_fcl=ref('evidence/align_fcl_prior_verdict.json'),
        fcl_config=ref('configs/fcl_handoff.json'),
        source_trace=ref('evidence/settle03_trajectory.jsonl'),source_group_id=GROUP,continuation_of=RUN,
        source_step=STEP,initial_simulation_time_s=T,budget=BUDGET,stationarity=STILL,target_continuation=SUPPORT,
        preflight=dict(required=True,result=a.preflight_result),motion_authority=False,hardware_connected=False,
        threshold_basis=dict(
         limits='Frozen SETTLE-03 original worker _check_platform + strict compiled ranges; same <=0.05 m CAD aperture legacy 1e-9 numerical comparison unchanged',
         arm_speed='Original a_physics_worker.py engineering_stability_criteria final_arm_speed_rad_s 0.01',
         arm_window_drift='0.01 rad/s * 0.200 s, verify measured span in all 6 dimensions, not just inferred from rates',
         finger_speed='Independent simulation-only low-motion criterion, 0.05 mm/.200 s; distinct from hard tracking guard',
         finger_window_drift='0.05 mm is 5% of original 1 mm tracking guard; deliberately stricter engineering diagnosis, not real hardware calibration',
         target='Frozen SETTLE-03 geometry stopping envelope retained, original absolute vertical/orientation and penetration checked. Source-end additional travel 0.25 mm = inherited 2% 12.5-mm thickness; diagnostics only. Source-end orientation 0.006060058 rad is historical static displacement bound.',
         timing='Original 2 ms; max 1000 new real steps or 2 s, 45 s wall, 2 s individual, 5 s no-progress. Stop early if independent whole-robot and carton criteria span full 0.2 s.',
         collisions='Original collision/constraint checks every actual step; native static FCL at start and end, and at exact new step 500 only if reached. No continuous FCL claim.'))
    with (r/'configs/control_handoff_policy.json').open('x',encoding='utf-8') as f:
        f.write(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(r/'configs/control_handoff_policy.json')

if __name__=='__main__':main()
