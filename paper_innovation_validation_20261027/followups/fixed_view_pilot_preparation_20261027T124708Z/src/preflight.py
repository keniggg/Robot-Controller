"""Preparation readiness, never a device authorization or activation ticket."""
import hashlib,json,math
from context_checks import check_context,canonical,finite
from research_paths import checked_output

def validate(plan,contract,evidence):
    issues=[]
    def add(code,status='unknown',detail=None):issues.append(dict(code=code,status=status,detail=detail))
    if plan.get('schema')!='fixed_view_pilot_plan_v1':add('plan_schema','fail')
    if plan.get('purpose')!='record_integrity_latency_loss_only':add('purpose_out_of_scope','fail')
    if plan.get('confirmation')!='pending':add('this_preparation_is_not_capture_authorization','fail')
    if plan.get('thirty_plus_150_status')!='pending':add('30_plus_150_must_remain_pending','fail')
    if plan.get('real_enabled') is not False:add('real_switch_must_stay_off','fail')
    if plan.get('external_access_allowed') is not False:add('external_access_forbidden','fail')
    if plan.get('motion_commands') is not False or plan.get('brake_commands') is not False:add('control_capability_forbidden','fail')
    p=plan.get('proposal',{});n=p.get('source_read_attempts');t=p.get('max_duration_sec')
    if type(n)!=int or not 1<=n<=2000 or not finite(t) or not 0<t<=600:add('proposal_outside_inherited_bounds','fail')
    if type(p.get('warmup_attempts'))!=int or type(p.get('analysis_attempts'))!=int or p['warmup_attempts']<0 or p['analysis_attempts']<0 or p['warmup_attempts']+p['analysis_attempts']!=n:
        add('proposal_partition_invalid','fail')
    if p.get('filter_reset') is not False:add('recording_cannot_reset_history','fail')
    try:checked_output(plan['future_output'])
    except (KeyError,ValueError) as exc:add('output_boundary','fail',str(exc))
    identity=evidence.get('identity',{});kind=evidence.get('source_kind')
    if kind not in ('live_observer','synthetic_fixture'):add('evidence_kind_missing')
    required=('camera_owner_id','process_instance_id','device_serial','history_epoch','history_owner_token','loaded_sources','actual_profile','configuration','advanced_readback','preset_baseline','hook_capabilities')
    for name in required:
        if identity.get(name) is None or identity.get(name)==[]:add('actual_identity_missing:'+name)
    for field in ('configuration','advanced_readback','preset_baseline'):
        v=identity.get(field)
        if not v:continue
        try:
            raw=v['raw_text'].encode();obj=json.loads(raw)
            if hashlib.sha256(raw).hexdigest()!=v['sha256']:add('identity_sha_mismatch:'+field,'fail')
            if not isinstance(obj,dict):add('identity_json_not_object:'+field,'fail')
            if v.get('owner_id')!=identity.get('camera_owner_id') or v.get('epoch')!=identity.get('history_epoch'):add('identity_binding_mismatch:'+field,'fail')
            if not finite(v.get('observed_monotonic')):add('readback_time_unknown:'+field)
            if field=='advanced_readback' and (v.get('scope')!='boundary_readback_only' or not isinstance(obj.get('parameters'),dict)):add('advanced_scope_or_parameters','fail')
        except (KeyError,AttributeError,ValueError,TypeError):add('identity_document_invalid:'+field,'fail')
    profile=identity.get('actual_profile') or {}
    if not profile:add('actual_profile_unknown')
    else:
        mode=profile.get('mode_depth_preset',{})
        if (mode.get('mode'),mode.get('preset'))!=('unknown','high_accuracy'):add('target_profile_mismatch_no_switch','fail')
        for key in ('device','sdk_version','color_intrinsics','native_depth_intrinsics','geometry_intrinsics','depth_scale_m_per_unit','depth_scale_source','alignment','depth_to_color_extrinsics','filters'):
            if profile.get(key) is None:add('actual_profile_field_unknown:'+key)
        if profile.get('depth_scale_source')!='sdk_depth_sensor':add('native_depth_unit_readback_unknown')
        if not finite(profile.get('depth_scale_m_per_unit')) or profile['depth_scale_m_per_unit']<=0:add('native_depth_unit_invalid','fail')
    for row in identity.get('loaded_sources') or []:
        if not all(row.get(k) for k in ('path','disk_sha256','loaded_code_identity','binding_source')):add('loaded_version_binding_unknown')
        if row.get('disk_sha256')!=row.get('expected_sha256'):add('loaded_disk_sha_mismatch','fail')
        if row.get('scope')!='independent_research_owner':add('production_owner_forbidden','fail')
    capabilities=identity.get('hook_capabilities') or []
    for name in ('owner_read_begin_end','sdk_native_before_filter','all_stage_enter_complete_error','original_gate_result_once','owner_epoch_reset','six_same_read_planes','publication_terminal_events','continuous_raw_context','layered_writer_ack'):
        if name not in capabilities:add('required_hook_unproven:'+name)
    context=evidence.get('context',{})
    if context.get('owner_id')!=identity.get('camera_owner_id'):add('context_owner_not_same_camera','fail')
    if context.get('source_kind')!=kind:add('context_provenance_mismatch','fail')
    ctx=check_context(contract,context)
    issues.extend(dict(x,code='context/'+x['code']) for x in ctx['issues'])
    add('user_capture_confirmation_pending')
    add('real_host_adapter_not_bound_or_validated')
    add('real_writer_and_deadline_watchdog_not_validated')
    add('real_online_latency_loss_and_storage_budget_unmeasured')
    return dict(schema='fixed_view_pilot_check_v1',mode='check-only',source_kind=kind,preparation_contract_status='fail' if any(i['status']=='fail' for i in issues) else 'blocked',issues=issues,context=ctx,ready_to_capture=False,real_entry_enabled=False,proposal=p,thirty_plus_150_status='pending',device_calls=0,model_calls=0,stage2_calls=0,grasp_evaluation_calls=0,physical_accuracy_verified=False)

def prepare_attachment(plan,contract,evidence):
    """Return a non-executable attachment specification, never an owner handle."""
    result=validate(plan,contract,evidence)
    return dict(kind='unbound_passive_ingress_spec',ready=False,checks=result,
        prohibited_capabilities=['start_device','subscribe','set_param','read_device','set_preset','reset_filter','send_motion','send_brake'],
        next_step='separately authorized independent host integration; production owner forbidden')
