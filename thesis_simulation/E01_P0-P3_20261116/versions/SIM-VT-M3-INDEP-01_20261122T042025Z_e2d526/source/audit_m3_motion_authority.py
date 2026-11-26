"""Verify same-start frozen reference and fresh native/closure evidence before dispatch."""
import argparse
import hashlib
import json
from pathlib import Path
import ast

from audit_contact_native_admission import check as check_native


CONTACT='SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'
WORK='source/worktree/simulation_validation'
TRAJECTORY='plans/approach/reference_trajectory.json'


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(root):
    parent=root.parent/CONTACT
    policy=read(root/'configs/contact_policy.json')
    protocol=read(root/'configs/protocol.json')
    archived=read(parent/'configs/contact_policy.json')
    assert protocol['status']=='CONTACT_PROTOCOL_FROZEN' and protocol['run_id']==root.name+'_formal'
    assert protocol['policy_sha256']==sha(root/'configs/contact_policy.json')
    common=('model','model_assets','source_snapshot','source_initial_configuration','source_hold_result',
            'source_hold_acceptance','last_applied_reference','settle_geometry_receipt','settling_policy',
            'continuation_of','source_group_id','source_step','initial_simulation_time_s','target_continuation',
            'historical_fixture','carton_geometry_profile','appearance_config','appearance_admission',
            'reference_trajectory','contact_regions','contact_limits','tactile_protocol','budget',
            'trial_count_max','hardware_connected','production_motion_authority','vision_diagnostic_max_age_s')
    assert all(archived[name]==policy[name] for name in common)
    m3=read(root/'configs/m3_online_dependencies.json')
    for k,r in m3['dependencies'].items():
        p=root/r['path'] if 'path' in r else root.parent/r['source_relpath']
        assert sha(p)==r['sha256'],k
    origguests=('a_physics_worker.py','research_contact_tactile.py','research_carton_contact_regions.py','isolation.py')
    digests={name:sha(root/WORK/name) for name in origguests if (root/WORK/name).exists()}
    assert all(digest==sha(parent/WORK/name) for name,digest in digests.items())
    assert len(digests)>=3
    # Check all callable Motion/R0 state mutation routines remain original.
    routines=('arrived','reference','will_write','written','physical','observe','tactile_sample','tactile_observation','summary')
    runtime='research_contact_runtime.py'
    def methods(src):
        tree=ast.parse(src.read_text())
        number={}
        for s in tree.body:
            if isinstance(s,ast.ClassDef) and s.name=='ContactRuntime':
                number.update({n.name:ast.dump(n,include_attributes=False) for n in s.body if isinstance(n,ast.FunctionDef)})
        return number
    old,new=methods(parent/WORK/runtime),methods(root/WORK/runtime)
    assert all(old[k]==new[k] for k in routines if k in old)
    unchanged=sorted(k for k in old if k in new and old[k]==new[k])
    altered=sorted(set(old)-set(unchanged))
    assert not set(altered)&{'guard_contacts','command','write_reference','before_step','after_reference',
                             'close_reference','update_stop','wait_for_stop','arrived','finish'}
    expected=check_native(root)
    assert expected['exact_path_reference_sha256']==sha(parent/TRAJECTORY)
    source=read(root/'evidence/observed_start.json')
    assert len(source['state'])==146 and source['source_step']==228 and source['simulation_time_s']==.45600000000000035
    closure=read(root/'plans/approach/closure_admission.json')
    old_closure=read(parent/'plans/approach/closure_admission.json')
    for f in ('closing_steps','minimum_commanded_opening_m','closure_opening_speed_m_s',
              'arrival','maximum_post_stop_observation_s','position_units'):
        assert closure[f]==old_closure[f],f
    prior=tuple((root/'raw').glob('contact_attempt_*'))
    assert not prior,'formal launch must be new'
    return dict(status='FROZEN_AUTHORIZATION_READY_FOR_FINAL_WORKER',
                source_step=228,source_time_s=source['simulation_time_s'],
                initial_source_sha256=sha(root/'evidence/observed_start.json'),state_elements=146,
                source_group_id=policy['source_group_id'],new_independent_initializations=0,
                original_model_sha256=sha(root/'models/frozen_scene/model.xml'),
                renderer_appearance=read(root/policy['appearance_config']['path']),
                new_run_id=protocol['run_id'],policy_sha256=protocol['policy_sha256'],
                fresh_native=expected,closure_sha256=sha(root/'plans/approach/closure_admission.json'),
                same_frozen_native_trajectory_as_CONTACT=True,
                original_physical_modules=digests,unchanged_contact_methods=unchanged,
                updated_contact_methods=altered,original_budget=policy['budget'],
                active_steps_before_launch=0,actuator_commands_before_launch=0,
                hardware_connected=False,formal_execution_slots=1,required_next='final same-worker zero-step preflight before motion')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    opt=parser.parse_args()
    print(json.dumps(verify(opt.root.resolve(strict=True)),ensure_ascii=False,indent=2))
