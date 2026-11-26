from pathlib import Path
from hashlib import sha256
import json,sys
root,dest,arch=map(Path,sys.argv[1:])
base=(dest/'plan_quality_trajectory.py').read_text()
# Keep the other two cases' in-use, hash-bound source untouched.
s=base
target="""    proposal=selected['cases'][args.scenario]
    native=Native(args,model,source_file,out)"""
assert s.count(target)==1
update="""    proposal=selected['cases'][args.scenario]
    applied=json.loads(args.budget_amendment.read_bytes())
    need(args.scenario=='N2' and applied['status']=='N2_STORAGE_ONLY_REFERENCE_CAP_AMENDMENT' and
         applied['model_sha256']==sha(model) and applied['source_sha256']==sha(source_file) and
         applied['stimulus_sha256']==sha(args.stimulus) and applied['original_protocol_sha256']==sha(args.geometry_protocol) and
         applied['initial_receipt_sha256']==sha(args.sealed_native/'native_admission.json') and
         applied['old_steps_ceiling']==protocol['steps_ceiling']==9000 and applied['new_steps_ceiling']==9500 and
         applied['native_planning_requests_allowed']==0 and
         applied['original_control_speed_and_commands_preserved'] is True and
         applied['physics_started_before_amendment'] is False,
         'Frozen original N2 planning scope changed')
    protocol['steps_ceiling']=applied['new_steps_ceiling']
    native=Native(args,model,source_file,out)"""
s=s.replace(target,update)
start=s.index("        actual=native.request('actual_source','check')")
end=s.index("        schedule=format_sections",start)
s=s[:start]+"""        requested={}
        for name,kind in (('actual_source','check'),('outbound','plan'),('return','plan_post_anchor')):
            old_request=args.sealed_native/(name+'_request.json')
            old_result=args.sealed_native/(name+'_result.json')
            query=json.loads(old_request.read_bytes())
            original_result=json.loads(old_result.read_bytes())
            expected=applied['sealed_query_sha256'][name]
            need(query['source_sha256']==sha(source_file) and query['operation']==kind and
                 sha(old_request)==expected['request_sha256'] and sha(old_result)==expected['result_sha256'] and
                 original_result['source_sha256']==sha(source_file) and original_result['mujoco_model_sha256']==sha(model),
                 'Unavailable unchanged sealed native source/query')
            if name!='actual_source':
                need(query['planning_time_sec']==protocol['solver_wall_s'] and
                     query['velocity_scaling']==protocol['native_velocity_scaling'] and
                     query['acceleration_scaling']==protocol['native_acceleration_scaling'] and
                     query['goal']==(proposal['goal_rad'] if name=='outbound' else source['qpos'][:6]),
                     'Sealed solver inputs differ from preregistration')
            if name=='return':
                need(query['anchor_start']==proposal['goal_rad'],'Sealed return source differs from outbound terminal')
            for old in (old_request,old_result):
                with (out/old.name).open('xb') as handle:
                    handle.write(old.read_bytes())
            requested[name]=original_result
        source_check=requested.pop('actual_source')
        need(ispass(source_check['start_valid']) and ispass(source_check['valid']),'Sealed real observed 8-DOF source failed')
        planned={name:normalize_trajectory(requested[name]) for name in ('outbound','return')}
        options=dict(velocity_scaling=protocol['native_velocity_scaling'],acceleration_scaling=protocol['native_acceleration_scaling'])
""" + s[end:]
old = "        trace,gap=build_fk(camera,schedule,protocol,args.scenario)\n"
s=s.replace(old,
"""        need(schedule['steps']==applied['expected_steps']==9220,'Preapproved same native reference length differs')
        trace,gap=build_fk(camera,schedule,protocol,args.scenario)
""",1)
s=s.replace("selection_did_not_use_inference=True,native_binary_sha256=sha(args.native))",
"""selection_did_not_use_inference=True,native_binary_sha256=sha(args.native),
               sealed_original_native_routes=True,new_native_solver_calls=0,
               original_native_receipt_sha256=applied['initial_receipt_sha256'],
               reference_storage_cap_amendment_sha256=sha(args.budget_amendment))""",1)
s=s.replace("('root','native','stimulus','geometry-protocol')","('root','native','stimulus','geometry-protocol','sealed-native','budget-amendment')",1)
compile(s,'verify_n2_sealed_routes.py','exec')
(dest/'verify_n2_sealed_routes.py').write_text(s)
def digest(p):
    return sha256(p.read_bytes()).hexdigest()
cfg=root/'configs/stimulus/right_extension'
origin=arch/'N2'
amend=dict(status='N2_STORAGE_ONLY_REFERENCE_CAP_AMENDMENT',original_output_path=str(root/'plans/N2'),
    sealed_original_output_path=str(origin),old_steps_ceiling=9000,new_steps_ceiling=9500,expected_steps=9220,
    original_protocol_sha256=digest(cfg/'stimulus_protocol_right_edge.json'),stimulus_sha256=digest(cfg/'selected_stimuli.json'),
    model_sha256=digest(root/'models/frozen_scene/model.xml'),source_sha256=digest(root/'evidence/observed_start.json'),
    initial_receipt_sha256=digest(origin/'native_admission.json'),initial_isolation_sha256=digest(origin/'isolation_result.json'),
    native_planning_requests_allowed=0,original_control_speed_and_commands_preserved=True,
    physics_started_before_amendment=False,total_reference_duration_s=18.44,
    operational_basis='The real frozen MoveIt IPTP results each require 8.32 s. With unchanged C2 bridge (.5 s), initial hold (.2 s), boundary hold (.3 s), terminal hold (.8 s) the derived reference needs 9220 steps; the obsolete 9000 allocation cap prevents exact-reference certification.',
    protection_boundary='Former allocation ceiling only. No original velocity, acceleration, collision, feedback, geometry, integration time step, physical watchdog or stops relaxed.',
    preserved_solver_inputs='No goal, planning input, hold interval or solver attempt may be modified. Reuse exact outbound and return waypoint byte receipts after hashes; native FCL is freshly queried only for the final exact 2 ms reference.',
    sealed_query_sha256={name:{'request_sha256':digest(origin/(name+'_request.json')),
                               'result_sha256':digest(origin/(name+'_result.json'))} for name in ('actual_source','outbound','return')})
p=cfg/'n2_reference_budget_amendment.json'
with p.open('x') as f:json.dump(amend,f,indent=2);f.write('\n')
previous=json.loads((root/'audit/native_N2_source_manifest.json').read_bytes())
for file in (p,dest/'verify_n2_sealed_routes.py',origin/'native_admission.json',origin/'isolation_result.json',
           *origin.glob('*_request.json'),*origin.glob('*_result.json')):
    previous['canonical_source_sha256'][str(file)]=digest(file)
with (root/'audit/native_N2_verified_reference_source_manifest.json').open('x') as f:
    json.dump(previous,f,indent=2);f.write('\n')
