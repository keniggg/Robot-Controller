"""Disabled-by-default draft: one original pure extract call, no node/owner replay."""
import argparse
import hashlib
import importlib
import io
import json
import os
from pathlib import Path
import re
import sys
import time

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
BASE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/source_manifest_r1471.json')
BASE_SHA='5d9cb0422da508855c5fa795bb2808feba02a822981ad056c008c71643eacfbb'
MODULE_PATH=W/'src/alicia_grasp_modes/src/alicia_grasp_modes/observation_measured_face.py'
MAX_BYTES=34*1024**2


def digest(raw):return hashlib.sha256(raw).hexdigest()


def need(ok,message):
    if not ok:raise ValueError(message)


def read_ref(ref):
    need(isinstance(ref,dict) and set(ref)=={'path','sha256'},'exact frozen reference required')
    path=Path(ref['path']);need(path.is_absolute() and path.resolve(strict=True)==path and path.is_file(),'canonical file required')
    before=path.stat();need(before.st_size<=MAX_BYTES,'bounded input required')
    raw=path.read_bytes();after=path.stat()
    identity=lambda s:(s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns)
    need(identity(before)==identity(after) and digest(raw)==ref['sha256'],'frozen file changed or SHA differs')
    return raw


def json_ref(ref):return json.loads(read_ref(ref))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path);parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if not args.execute:
        print(json.dumps(dict(executed=False,reason='draft disabled; requires a separately frozen plan and isolated --execute')))
        return
    need(args.plan is not None,'explicit frozen plan required')
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','real kernel isolation required')
    host=os.environ.get('INTEGRATED_HOST_NET_NS')
    need(host and host!=os.readlink('/proc/self/ns/net'),'private network namespace required')
    plan_path=args.plan.resolve(strict=True);plan_raw=plan_path.read_bytes();plan=json.loads(plan_raw)
    need(plan.get('kind')=='pure_extract_measured_face_once_v1' and plan.get('frozen') is True
        and type(plan.get('schema')) is int and plan['schema']==1
        and type(plan.get('maximum_original_extract_calls')) is int and plan['maximum_original_extract_calls']==1,
        'one-call frozen component plan required')
    need(plan.get('depth_variant')=='captured_as_is','this draft does not run undeclared public-depth contrasts')
    need(plan.get('owner_or_source_clock_replayed') is False and plan.get('motion_authorized') is False,
        'component-only/no-owner/no-motion declaration required')
    base_ref=dict(path=str(BASE),sha256=BASE_SHA);base=json_ref(base_ref)['canonical_source_sha256']
    execution_ref=plan['execution_manifest'];active=Path(os.environ['INTEGRATED_SOURCE_MANIFEST'])
    need(str(active)==execution_ref['path'],'active execution manifest differs from frozen plan')
    execution=json_ref(execution_ref)['canonical_source_sha256']
    own=Path(__file__).resolve();need(execution.get(str(own))==digest(own.read_bytes()),'driver must be bound by new execution manifest')
    # A future isolated manifest can add this driver/data. Original production
    # bytes remain exactly the1471 baseline; no production source is patched.
    production_prefix=str(W/'src')+'/'
    need(all(execution.get(path)==value for path,value in base.items() if path.startswith(production_prefix)),
        'original production source identities changed')
    summary=json_ref(plan['verified_summary'])
    need(summary.get('fixed_source_manifest')==base_ref and summary.get('reference_integrity_passed') is True,
        'verified1471 record summary required')
    wanted=plan['freeze_call_index'];need(type(wanted) is int and 1<=wanted<=16,'one explicit freeze call required')
    entries=[row for row in summary['freezes'] if row['freeze_call_index']==wanted]
    need(len(entries)==1,'selected freeze call missing/duplicated')
    entry=entries[0];need(not entry['input_missing'] and not entry['return_missing'],'actual input and return both required')
    record=json_ref(entry['input_record']);structure=record['structure'];source=structure['source']['fields']
    capture=Path(summary['capture']);need(Path(entry['input_record']['path']).parent==capture,'input record escapes capture')
    need(record['kind']=='freeze_measured_face_input' and structure['freeze_call_index']==wanted,'original record identity differs')
    need(structure['source']['type']=='FrozenMeasuredFaceSource','applicable original metric source required')
    import numpy as np
    array_refs={}
    def array(value,role):
        # None is an actual optional argument, not missing/damaged evidence.
        if value is None:return None
        need(isinstance(value,dict) and 'array' in value,'array descriptor required: '+role)
        ref=record['arrays'][value['array']];path=Path(ref['path'])
        need(path.parent==capture and re.fullmatch('array_'+ref['sha256']+r'\.npy',path.name),'array escapes actual capture')
        data=np.load(io.BytesIO(read_ref(ref)),allow_pickle=False)
        need(isinstance(data,np.ndarray) and not data.dtype.hasobject and data.nbytes<=32*1024**2,
            'bounded primitive array required')
        need(data.dtype.str==value['dtype'] and list(data.shape)==value['shape'],'array descriptor differs: '+role)
        array_refs[role]=dict(file=ref,dtype=data.dtype.str,shape=list(data.shape),c_order_sha256=digest(data.tobytes(order='C')))
        return data
    bgr=array(structure['bgr'],'bgr');mask=array(structure['whole_mask'],'whole_mask')
    valid=array(structure['rgb_valid'],'captured_rgb_valid')
    raw_depth=array(source['raw_depth'],'raw_depth');intrinsics=array(source['intrinsics'],'intrinsics')
    transform=array(source['transform'],'transform');plane=array(source['plane'],'plane')
    need(raw_depth.ndim==2 and raw_depth.size<=2_000_000,'original raw source size contract differs')
    for name,role in [('rgb_sha256','bgr'),('whole_mask_sha256','whole_mask'),('depth_sha256','raw_depth')]:
        need(source[name]==array_refs[role]['c_order_sha256'],'original source/array SHA differs: '+name)
    source_binding=dict(source_ns=source['source_ns'],source_id=source['source_id'],rgb_sha256=source['rgb_sha256'],
        whole_mask_sha256=source['whole_mask_sha256'],depth_sha256=source['depth_sha256'],encoding=source['encoding'],
        depth_scale=source['depth_scale'],intrinsics=intrinsics.tolist(),transform=transform.tolist(),plane=plane.tolist(),config=source['config_json'])
    need(digest(json.dumps(source_binding,sort_keys=True).encode())==source['binding_sha256'],'original source binding cannot be reconstructed')
    encoding=source['encoding'];scale=source['depth_scale']
    need(type(scale) in (int,float) and np.isfinite(scale) and scale>0,'valid captured depth scale required')
    need((encoding in ('16UC1','mono16') and raw_depth.dtype==np.uint16)
        or (encoding=='32FC1' and raw_depth.dtype==np.float32 and scale==1.),'captured raw encoding contract differs')
    # Exact original FrozenMeasuredFaceSource.metric_depth formula. No new
    # interpolation, hole fill, mask refinement or camera lookup is applied.
    depth=np.asarray(raw_depth,dtype=np.float32)
    if encoding!='32FC1':depth=depth*np.float32(scale)
    policy=plan.get('rgb_valid_policy','captured_as_is')
    need(policy in ('captured_as_is','none_to_full_valid_only_if_none'),'unsupported declared validity policy')
    validity_evidence=None
    if policy=='none_to_full_valid_only_if_none':
        validity_evidence=json_ref(plan['none_validity_semantics_evidence'])
        need(validity_evidence.get('kind')=='captured_none_means_full_rgb_valid_v1'
            and validity_evidence.get('input_record')==entry['input_record']
            and validity_evidence.get('none_full_valid_semantics_confirmed') is True
            and validity_evidence.get('producer_function')=='rectification_rgb_valid_mask',
            'candidate needs separately frozen proof of actual None semantics')
        producer=validity_evidence['producer_source']
        need(base.get(producer['path'])==producer['sha256'],'None producer source is outside1471')
        read_ref(producer)
        if valid is None:valid=np.ones(bgr.shape[:2],dtype=bool)
    sys.path.insert(0,str(W/'src/alicia_grasp_modes/src'))
    module=importlib.import_module('alicia_grasp_modes.observation_measured_face')
    need(Path(module.__file__).resolve()==MODULE_PATH and digest(MODULE_PATH.read_bytes())==base[str(MODULE_PATH)],
        'actual original extract module differs from1471')
    need(module.extract_measured_face.__module__=='alicia_grasp_modes.observation_measured_face'
        and module.extract_measured_face.__name__=='extract_measured_face'
        and Path(module.extract_measured_face.__code__.co_filename).resolve()==MODULE_PATH,
        'actual extract callable differs from original module contract')
    config=module.Config(**json.loads(source['config_json']))
    calls=0
    def component_check_only():
        # Deliberately NOT the original owner/source/clock validator. This
        # counter cannot authorize a lease, camera motion or deadline pass.
        nonlocal calls
        calls+=1
    began=time.perf_counter_ns();cpu=time.thread_time_ns();outcome=None
    try:
        returned=module.extract_measured_face(bgr,mask,valid,depth,intrinsics,transform,plane,config,component_check_only)
    except BaseException as exc:
        outcome=dict(returned=False,original_audit=None,original_exception=dict(type=type(exc).__name__,message=str(exc)))
    else:
        face,points,normal,centre,audit=returned
        describe=lambda value:dict(dtype=value.dtype.str,shape=list(value.shape),c_order_sha256=digest(value.tobytes(order='C')))
        outcome=dict(returned=True,original_audit=audit,mask=describe(face),points=describe(points),
            normal=normal.tolist(),centre=centre.tolist(),original_exception=None)
    result=dict(schema=1,kind='pure_extract_measured_face_replay_only',plan=dict(path=str(plan_path),sha256=digest(plan_raw)),
        base_source_manifest=base_ref,execution_manifest=execution_ref,input_record=entry['input_record'],
        actual_recorded_freeze_exception=entry.get('actual_exception'),freeze_call_index=wanted,
        original_source_ns=source['source_ns'],original_source_binding_sha256=source['binding_sha256'],input_arrays=array_refs,
        captured_rgb_valid_was_none=structure['rgb_valid'] is None,delivered_rgb_valid_is_none=valid is None,
        rgb_valid_policy=policy,existing_validity_array_policy_changed=False,
        captured_validity_array_bitwise_unchanged=(digest(valid.tobytes(order='C'))==array_refs['captured_rgb_valid']['c_order_sha256']
            if structure['rgb_valid'] is not None else None),depth_variant='captured_as_is',
        declared_none_semantics_evidence=plan.get('none_validity_semantics_evidence') if validity_evidence is not None else None,
        original_extract_calls=1,substitute_check_calls=calls,owner_check_replayed=False,source_clock_replayed=False,
        original_extract_source=dict(path=str(MODULE_PATH),sha256=base[str(MODULE_PATH)]),
        original_freeze_function_executed=False,original_node_imported=False,
        diagnostic_wall_sec=(time.perf_counter_ns()-began)/1e9,diagnostic_thread_cpu_sec=(time.thread_time_ns()-cpu)/1e9,
        numerical_runtime=dict(numpy_version=np.__version__,opencv_version=module.cv2.__version__,opencv_threads=module.cv2.getNumThreads()),
        outcome=outcome,whole_observer_complete=summary.get('complete_observation'),
        identity_or_task_or_real_time_or_hardware_acceptance=False,motion_authorized=False,hardware_connected=False)
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'results.json'
    with output.open('x') as stream:stream.write(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(output=str(output),outcome=outcome.get('original_exception'),returned=outcome['returned'],component_only=True)))


if __name__=='__main__':main()
