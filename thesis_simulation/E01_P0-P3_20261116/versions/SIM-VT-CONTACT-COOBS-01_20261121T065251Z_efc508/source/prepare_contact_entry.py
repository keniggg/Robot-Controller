"""Construct a separate contact entry from the sealed observation worker."""
import difflib
import hashlib
from pathlib import Path

PROTOCOL = 'CONTACT_COOBS_01_SAME_PROCESS'


def once(data, origin, replacement):
    if data.count(origin) != 1:
        raise ValueError('Overlay source mismatch: '+origin[:100])
    return data.replace(origin,replacement,1)


def read(p):
    return p.read_text(encoding='utf-8')


def write(p,s):
    compile(s,str(p),'exec')
    with p.open('x',encoding='utf-8') as f:
        f.write(s)


def generate(root):
    historic=root/'source_snapshot/research_appearance_parent.py'
    old=read(historic)
    source=old
    source=source.replace('--research-observation-pilot','--research-contact-coobs')
    source=source.replace('opts.research_observation_pilot','opts.research_contact_coobs')
    source=once(source,"5 <= len(samples) <= 5001","5 <= len(samples) and len(samples) == trajectory['steps']+1")
    source=once(source,"    from .trajectory_component import motion_contact_failure\n",
                         "    from .trajectory_component import motion_contact_failure\n"
                         "    from .research_contact_runtime import ContactRuntime, evaluate_arrival\n")
    source=once(source,'''    phase_name = 'preflight' if opts.research_contact_coobs_check_only else 'physical'
    output_matches=(out.name=='preflight' if phase_name=='preflight' else
                    re.fullmatch(r'physical(?:_attempt_[0-9]{3})?',out.name) is not None)
    need(os.environ.get('INTEGRATED_SANDBOX')=='1' and cfg.parent==root/'configs' and
         out.parent==root/'raw' and output_matches, 'OBS_REQUIRES_ORIGINAL_ISOLATION_IN_NEW_VERSION')''','''    phase_name = 'physical'
    need(not opts.research_contact_coobs_check_only and os.environ.get('INTEGRATED_SANDBOX')=='1'
         and cfg==root/'configs/contact_policy.json' and out.parent==root/'raw'
         and re.fullmatch(r'contact_attempt_[0-9]{3}',out.name) is not None,
         'CONTACT_REQUIRES_ORIGINAL_ISOLATION_IN_NEW_VERSION')''')
    source=once(source,'''    need(p['kind'] == 'source1562_noncontact_observation_pilot' and p['source_step'] == STEP''',
        '''    receipt = json.loads((root/'configs/protocol.json').read_bytes())
    need(receipt['status']=='CONTACT_PROTOCOL_FROZEN' and
         receipt['policy_sha256']==sha256_file(cfg) and p['run_id']==run_id,
         'CONTACT_PROTOCOL_IDENTITY')
    need(p['kind'] == 'source1562_carton_contact_coobservation_pilot' and p['source_step'] == STEP''')
    source=once(source,"p['protocol']=='APPEARANCE_01_SAME_PROCESS' and p['reference_trajectory']['sha256']==REFERENCE_SHA",f"p['protocol']=='{PROTOCOL}' and p['reference_trajectory']['sha256']!=REFERENCE_SHA")
    source=once(source,"budget['dt_s']==DT and budget['max_steps']==859 and",'''budget['dt_s']==DT and
         0<budget['approach_steps']<budget['max_steps'] and
         budget['max_steps']==budget['approach_steps']+budget['closing_steps']+budget['post_stop_steps'] and''')
    source=once(source,"    admission = read(p['native_admission'])","""    admission = read(p['native_admission'])
    closure = read(p['closure_admission'])
    need(closure['status']=='PASS' and closure['model_sha256']==p['model']['sha256'] and
         closure['reference_sha256']==p['reference_trajectory']['sha256'] and
         closure['source_sha256']==p['source_snapshot']['sha256'],
         'CONTACT_CLOSURE_RECEIPT_IDENTITY')
    for proof in p['plan_artifacts']:
        locked(proof)""")
    source=once(source,"need(p['native_admission']['sha256'] == NATIVE_ADMISSION_SHA and",'''need(p['native_admission']['sha256'] != NATIVE_ADMISSION_SHA and''')
    source=once(source,"need(len(samples)-1 == budget['max_steps'], 'OBS_FROZEN_BUDGET_TRAJECTORY_MISMATCH')",
        "need(len(samples)-1 == budget['approach_steps'], 'CONTACT_FROZEN_APPROACH_BUDGET_MISMATCH')")
    source=once(source,"    cur_step = writes = changes = 0\n",'''    cur_step = writes = changes = 0
    live_phase = 'initial_observe'
    runtime = ContactRuntime(out, root, run_id, mj, np, model, data, p,
        closure, source, cap, qa, va, qbounds, bounds, source_ctrl)
''')
    source=once(source,"camera_world_rotation_3x3=data.cam_xmat[camera].reshape(3,3).tolist(),phase=samples[cur_step]['phase'])",
        "camera_world_rotation_3x3=data.cam_xmat[camera].reshape(3,3).tolist(),\n            phase=samples[cur_step]['phase'] if cur_step<=budget['approach_steps'] and live_phase!='finite_closure' else live_phase)")
    source=once(source,"""    def row(reference_index, previous=None, duration=None):
        expected = packet[reference_index]""","""    def row(reference_index, previous=None, duration=None, command=None):
        expected = packet[reference_index] if command is None else command""")
    start=source.index('        error = _check_platform(c,data,x,duration,previous,current,original,motion_contact_failure)')
    end=source.index('        delta = data.qpos[qa]-expected',start)
    source=source[:start]+'''        contact_phase = live_phase in ('finite_closure','post_stop_observe')
        measured, precise_failure = runtime.classify(data,live_phase) if contact_phase else ([],None)
        exemptions = {int(item['contact_index']) for item in measured if item['pad_region_qualified']} if not precise_failure else set()
        # Apply the inherited collision evaluator to every pair except an exact
        # phase-verified target/pad contact. The unfiltered solver data are saved.
        def phase_contact_check(pairs):
            if precise_failure:
                return precise_failure
            return motion_contact_failure([pair for i,pair in enumerate(pairs) if i not in exemptions])
        error = _check_platform(c,data,x,duration,previous,current,original,phase_contact_check)
        error = error or runtime.support_failure(x,data,nom,nomq,angle,contact_phase)
        if not error and (not b64_equal(np,data.ctrl,expected) or
                          (not contact_phase and not b64_equal(np,data.ctrl[-2:],source_ctrl[-2:]))):
            error = 'OBS_SCHEDULE_OR_FINGER_REFERENCE_MISMATCH'
        if not error and not feedback_legal(np,data.qpos[qa],qbounds):
            error = 'OBS_OBSERVED_MECHANICAL_RANGE'
        target_touch = any('diagnostic_target' in (k['body1'],k['body2']) and
                           k['body1']!=k['body2'] and not k['target_support'] for k in x['all_pairs'])
        if not error and target_touch and not contact_phase:
            error = 'OBS_NONCONTACT_TARGET_TOUCHED'
        x['strict_pad_contacts'] = measured
        x['forbidden_non_support_pairs'] = [pair for i,pair in enumerate(x['all_pairs'])
            if i not in exemptions and not pair['target_support'] and pair['body1']!=pair['body2']]
''' +source[end:]
    source=once(source,"""        first_formal_anchor_gates_execution_only=True,
        restore_verification=""","""        first_formal_anchor_gates_execution_only=True,closure_admission=p['closure_admission'],
        parent_snapshot_id=PARENT_SNAPSHOT_SHA,initialization_group_id='D0_carton_settled_state_228',
        trajectory_family_id='KNOWN_CARTON_CONTACT_COOBS_01',object_instance_id='CARTON_REAL_001_FROZEN_PROXY',
        physical_source_group_id=GROUP,observation_branch_id='nominal_online',
        restore_verification=""")
    source=once(source,"""            stop_check()
            acquisition_stage='RUN'
            ready_receipt=""","""            stop_check()
            tactile_preflight = runtime.preflight()
            need(b64_equal(np,initial_live,integration_state()) and
                 not any(counters.values()), 'CONTACT_TACTILE_PREFLIGHT_CHANGED_STATE')
            acquisition_stage='RUN'
            ready_receipt=""")
    source=once(source,"warmup=warm,first_delivered_frame=first_delivery,sequence_reset=reset_receipt))",
       "warmup=warm,first_delivered_frame=first_delivery,sequence_reset=reset_receipt,\n                tactile_preflight=tactile_preflight))")
    source=once(source,"""            runtime_anchor = formal_before_motion
            while cur_step < budget['max_steps']:""","""            runtime_anchor = formal_before_motion
            runtime.consume_visual(formal_before_motion, vision.rows_track)
            runtime.after_step(first, formal_before_motion)
            held_arm = packet[-1][:6]
            while cur_step < budget['max_steps']:""")
    a=source.index("                expected_time = samples[cur_step]['elapsed_simulation_s']")
    b=source.index('                began=time.monotonic()\n                writes += 1',a)
    source=source[:a]+'''                expected_time = cur_step * DT
                need(abs(elapsed()-expected_time) < 1e-9,'OBS_EXECUTION_LOCAL_CLOCK_MISMATCH')
                q0,v0,previous = data.qpos.copy(),data.qvel.copy(),float(data.time)
                ctrl0 = data.ctrl.copy()
                decision_source = STEP + cur_step
                reference_index = min(cur_step,budget['approach_steps'])
                if cur_step < budget['approach_steps']:
                    live_phase=samples[cur_step]['phase']
                    expected_previous=packet[max(cur_step-1,0)]
                    expected=packet[cur_step]
                else:
                    if cur_step == budget['approach_steps']:
                        runtime.arrived(evaluate_arrival(np,data,qa,va,mj,model,closure,last_row,held_arm), ctrl0,
                                        decision_source, previous)
                    live_phase='post_stop_observe' if runtime.latched else 'finite_closure'
                    expected_previous=runtime.last_applied
                    expected=runtime.select(held_arm,ctrl0,decision_source,previous)
                    if runtime.finished_before_write:
                        break
                    if runtime.latched:
                        live_phase='post_stop_observe'
                need(b64_equal(np,ctrl0,expected_previous) and command_legal(np,expected,bounds) and
                     (b64_equal(np,expected[-2:],source_ctrl[-2:]) if cur_step<budget['approach_steps']
                      else b64_equal(np,expected[:6],held_arm)), 'CONTACT_PREWRITE_INVARIANT')
''' +source[b:]
    source=once(source,"""                need(exact_written and position_unchanged and velocity_unchanged and time_unchanged,'OBS_POSTWRITE_INVARIANT')
                stop_check()
                applied_index = cur_step""","""                need(exact_written and position_unchanged and velocity_unchanged and time_unchanged,'OBS_POSTWRITE_INVARIANT')
                if cur_step >= budget['approach_steps']:
                    runtime.written(data.ctrl,decision_source,previous)
                stop_check()
                applied_index = reference_index""")
    source=once(source,"                current=row(applied_index,previous,step_wall)",
        "                current=row(applied_index,previous,step_wall,command=expected)")
    source=once(source,"""                acquire()
                stop_check()
            need(cur_step==checkpoints['end'] and
                 b64_equal(np,data.ctrl,packet[-1]),'OBS_TERMINAL_REFERENCE_MISMATCH')""","""                observation=acquire()
                if observation is not None:
                    runtime.consume_visual(observation,vision.rows_track)
                runtime.after_step(current,observation)
                if runtime.done:
                    break
                stop_check()
            result=runtime.termination_status()
            need(cur_step>=budget['approach_steps'] and cur_step<=budget['max_steps'],
                 'CONTACT_TERMINAL_BOUND_FAILED')
            if runtime.latched:
                need(b64_equal(np,data.ctrl,runtime.last_applied), 'CONTACT_TERMINAL_REFERENCE_MISMATCH')""")
    source=once(source,"""            running_completed=time.monotonic() if running_started is not None else None
            if vision is not None:""","""            running_completed=time.monotonic() if running_started is not None else None
            runtime.close()
            if _finite(data,np) and 'end' not in saved:
                write_new(out/'end_snapshot.json',snapshot())
                saved['end']=reference(out/'end_snapshot.json')
            if vision is not None:""")
    source=once(source,"""                if cur_step in refs:
                    label=refs[cur_step]""","""                if cur_step in refs:
                    label=refs[cur_step] if refs[cur_step]!='end' else 'approach_arrival'""")
    source=once(source,"complete_admitted_sequence=not failure,trial_count=1,",
        "complete_admitted_sequence=not failure,trial_count=1, contact_runtime=runtime.summary(),\n        closure_budget=budget,")
    source=once(source,"        target_active_support_end=last_row['active_support'],last_feedback=last_row,",
        "        target_active_support_end=last_row['active_support'],last_feedback=last_row,\n        arm_approach_completed=cur_step>=budget['approach_steps'],")
    work=root/'source/worktree/simulation_validation'
    worker=work/'a_physics_worker.py'
    old_worker=read(worker)
    dispatch=once(old_worker,'''    if handoff or observation:
        if handoff and observation:
            raise SystemExit('RESEARCH_WORKER_MIXED_MODES')
        if observation:''','''    contact_coobs = '--research-contact-coobs' in sys.argv[1:]
    if handoff or observation or contact_coobs:
        if sum((handoff, observation, contact_coobs)) != 1:
            raise SystemExit('RESEARCH_WORKER_MIXED_MODES')
        if contact_coobs:
            from .research_contact_coobs import run
        elif observation:''')
    boot_src=read(root/'source_snapshot/bootstrap_quality_trajectory.py')
    boot=once(boot_src,"output.parent == root / 'runs' and output.name == policy_path.stem",
                  "output.parent == root / 'raw' and output.name.startswith('contact_attempt_')")
    boot=once(boot,"'QUALITY_TRAJ_01_SAME_PROCESS'",repr(PROTOCOL))
    boot=once(boot,"'--research-observation-pilot'","'--research-contact-coobs'")
    choose=(
       (work/'research_contact_coobs.py',old,source),
       (root/'source/bootstrap_contact_coobs.py',boot_src,boot),
       (worker,old_worker,dispatch),
    )
    patch=[]
    for p,a,b in choose:
        if p==worker:
            (root/'source_snapshot/a_physics_worker_before_contact.py').write_text(a,encoding='utf-8')
            compile(b,str(p),'exec')
            p.write_text(b,encoding='utf-8')
        else:
            write(p,b)
        patch.extend(difflib.unified_diff(a.splitlines(keepends=True),b.splitlines(keepends=True),
            f'parent/{p.name}',f'contact/{p.name}'))
    (root/'source_snapshot/contact_entry.patch').write_text(''.join(patch),encoding='utf-8')


if __name__=='__main__':
    import sys
    generate(Path(sys.argv[1]).resolve(strict=True))
