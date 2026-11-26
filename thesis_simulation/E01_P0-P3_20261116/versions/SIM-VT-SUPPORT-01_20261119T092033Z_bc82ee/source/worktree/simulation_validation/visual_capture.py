"""Observe original MuJoCo contact physics and export display-only states.

No ROS transport, HTTP server, driver, or new grasp algorithm runs here. The
historical request is validated at its retained clock, never made current.
"""
import argparse
import copy
import gzip
import hashlib
import itertools
import json
import os
from pathlib import Path
import re
import sys
import time
import xml.etree.ElementTree as ET
import uuid

from .evidence import digest, reference, write_new


def prepare_context(output, case, capture_id=None):
    """Shared original backend/model preparation; only callable in isolation."""
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('isolated physics process required')
    os.environ['MUJOCO_GL']='disable'
    workspace=Path(__file__).resolve().parents[1]
    sys.path.insert(0,str(workspace/'.runtime/mujoco-3.2.3'))
    import mujoco
    import numpy as np
    import mujoco_digital_twin_server as engine
    if Path(output)!=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']):
        raise ValueError('capture output must be the isolated output directory')
    bundle=output/'scene';bundle.mkdir();(bundle/'assets').mkdir()
    fixture_path=workspace/'src/alicia_flexible_grasp_supervisor/tests/fixtures/mujoco_precontact_settling_payloads_20261024.json.gz'
    fixture=json.loads(gzip.decompress(fixture_path.read_bytes()))
    if mujoco.__version__!=fixture['mujoco_version']:
        raise ValueError('MuJoCo version differs from bound original fixture')
    row=fixture['cases'][case]
    for field in ('request','recorded_response'):
        if hashlib.sha256(row[field+'_utf8'].encode()).hexdigest()!=row[field+'_sha256']:
            raise ValueError('historical payload digest differs')
    if hashlib.sha256(fixture['model_xml_utf8'].encode()).hexdigest()!=fixture['model_xml_sha256']:
        raise ValueError('historical model differs')
    payload=json.loads(row['request_utf8']);before=copy.deepcopy(payload)
    validated=engine._validate_v3_payload(payload,now_sec=row['received_ns']/1e9,max_snapshot_age_sec=120.)
    original_xml=fixture['model_xml_utf8']
    mesh_root=workspace/fixture['meshdir_relative_to_project']
    files={}
    for mesh in ET.fromstring(original_xml).findall('.//asset/mesh'):
        name=mesh.attrib['file']
        if Path(name).name!=name:
            raise ValueError('unexpected asset path')
        source=mesh_root/name;target=bundle/'assets'/name
        target.write_bytes(source.read_bytes());files['assets/'+name]=reference(source)['sha256']
    working_xml,count=re.subn(r'(<compiler\b[^>]*\bmeshdir=")[^"]+(")',
        lambda m:m[1]+str(mesh_root)+m[2],original_xml)
    if count!=1:raise ValueError('one original mesh directory required')
    working=output/'original_relocated.xml';working.write_text(working_xml)
    compiled_xml=engine._inject_dynamic_scene(engine._inject_actuators(engine._inject_options(working_xml)),validated['object_model'])
    root=ET.fromstring(compiled_xml);root.find('compiler').set('meshdir','assets')
    portable=ET.tostring(root,encoding='unicode');(bundle/'model.xml').write_text(portable)
    files['model.xml']=reference(bundle/'model.xml')['sha256']
    backend=engine.MujocoDigitalTwinBackend(model_xml=working,max_snapshot_age_sec=120.,ros_sync_joint_states=False)
    backend._import_mujoco()
    model,_,meta=backend._model_for_payload(validated)
    portable_model=mujoco.MjModel.from_xml_path(str(bundle/'model.xml'))
    for field in ('body_pos','body_quat','geom_pos','geom_quat','geom_size','jnt_range','actuator_gainprm','actuator_biasprm'):
        if not np.array_equal(getattr(model,field),getattr(portable_model,field)):
            raise ValueError('portable model changes '+field)
    spec=mujoco.mjtState.mjSTATE_INTEGRATION
    state_size=mujoco.mj_stateSize(model,spec)
    capture_id=capture_id or 'mujoco-'+uuid.uuid4().hex
    manifest=dict(schema=1,run_id=capture_id,mujoco_version=mujoco.__version__,
        model_sha256=files['model.xml'],files=files,nq=model.nq,nv=model.nv,nu=model.nu,
        state_spec=int(spec),state_size=state_size,timestep_sec=float(model.opt.timestep),
        joint_names=[mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_JOINT,i) for i in range(model.njnt)],
        original_model_sha256=fixture['model_xml_sha256'],fixture=reference(fixture_path),
        historical_request_sha256=row['request_sha256'],historical_received_ns=row['received_ns'],
        source_snapshot_stamp_sec=payload['snapshot_stamp_sec'],gripper_max_gap_m=.05,
        model_scope='original full CAD; prescribed arm motion with dynamic object/finger contact',
        complete_task_end_to_end=False,calibrated_to_current_robot=False,hardware_connected=False,
        view_label='MuJoCo contact/lift reference - historical failure',
        viewer_controls='camera only; no control endpoint')
    return dict(output=output,bundle=bundle,backend=backend,model=model,meta=meta,
        mujoco=mujoco,np=np,engine=engine,payload=payload,before=before,
        validated=validated,manifest=manifest,capture_id=capture_id,
        spec=spec,state_size=state_size)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',type=int,default=0,choices=(0,1,2))
    parser.add_argument('--cycles',type=int,default=1)
    parser.add_argument('--pace',action='store_true')
    parser.add_argument('--until-stopped',action='store_true',
        help='Continue display physics until the local owning session requests stop')
    args=parser.parse_args()
    if not 1<=args.cycles<=200:raise ValueError('bounded visualization cycles required')
    if args.until_stopped and not args.pace:raise ValueError('continuous display requires wall-clock pacing')
    c=prepare_context(Path(os.environ['SIMULATION_VALIDATION_OUTPUT']),args.case)
    output,bundle,backend,model=(c[k] for k in ('output','bundle','backend','model'))
    mujoco,np,engine=(c[k] for k in ('mujoco','np','engine'))
    payload,before,validated=(c[k] for k in ('payload','before','validated'))
    manifest,capture_id,spec,state_size=(c[k] for k in ('manifest','capture_id','spec','state_size'))
    write_new(bundle/'manifest.json',manifest)
    frames=[];stats=[];sequence=0;cycle=0;next_frame=0.;wall_origin=None;steps=0;phase='starting'
    def publish(data,*,force=False):
        nonlocal sequence,next_frame,wall_origin
        if not force and data.time+1e-12<next_frame:return
        next_frame=float(data.time)+1./30.
        values=np.empty(state_size);mujoco.mj_getState(model,data,values,spec)
        if not np.isfinite(values).all():raise ValueError('nonfinite physics state')
        if args.pace:
            if wall_origin is None:wall_origin=time.monotonic()-float(data.time)
            wait=wall_origin+float(data.time)-time.monotonic()
            if wait>0:time.sleep(wait)
        state=dict(schema=1,run_id=capture_id,model_sha256=manifest['model_sha256'],sequence=sequence,
            cycle=cycle,step=steps,phase=phase,simulation_time_sec=float(data.time),
            producer_monotonic_ns=time.monotonic_ns(),source_snapshot_stamp_sec=payload['snapshot_stamp_sec'],
            mode='live_mj_step' if args.pace else 'recorded_mj_step',state=values.tolist(),
            contact_count=int(data.ncon),end_to_end_grasp_success=False)
        sequence+=1
        if cycle==0:frames.append(state)
        temporary=output/'latest.next.json';temporary.write_text(json.dumps(state,separators=(',',':'),allow_nan=False))
        temporary.replace(output/'latest.json')
    class ObservedMuJoCo:
        def __getattr__(self,name):return getattr(mujoco,name)
        def mj_step(self,m,d,*a,**kw):
            nonlocal steps
            mujoco.mj_step(m,d,*a,**kw);steps+=1;publish(d)
    backend._mujoco=ObservedMuJoCo()
    original_close=backend._simulate_close_contact;original_lift=backend._simulate_lift
    def close(*a,**kw):
        nonlocal phase
        phase='support_prepare_and_close'
        result=original_close(*a,**kw)
        return result
    def lift(*a,**kw):
        nonlocal phase
        phase='lift_contact_check'
        return original_lift(*a,**kw)
    backend._simulate_close_contact=close;backend._simulate_lift=lift
    cycle_total=0
    for cycle in itertools.count() if args.until_stopped else range(args.cycles):
        if (output/'display_stop.json').exists():break
        steps=0;next_frame=0.;wall_origin=None;began=time.monotonic();cpu=time.process_time()
        response=backend._simulate_validated_grasp(validated,payload['plan_id'])
        response=engine._normalize_http_simulation_result(validated,response,backend)
        if payload!=before:raise ValueError('historical request changed')
        if not frames or steps==0:raise ValueError('no real mj_step states produced')
        stats.append(dict(cycle=cycle,real_mj_step_calls=steps,wall_sec=time.monotonic()-began,
            cpu_sec=time.process_time()-cpu,simulation_ok=response['simulation_ok'],
            lift_success=response['lift_success'],failure_code=response.get('failure_code'),
            failure_reason=response.get('failure_reason')))
        cycle_total+=1
        if args.until_stopped and len(stats)>200:del stats[:-200]
        if cycle==0:
            write_new(bundle/'frames.json',frames)
            write_new(output/'physics_result.json',response)
            manifest['files']['frames.json']=reference(bundle/'frames.json')['sha256']
            # Manifest finalized once after the first physical run; subsequent
            # live cycles only replace the independent latest-state file.
            (bundle/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+'\n')
        current=json.loads((output/'latest.json').read_text())
        more=(args.until_stopped or cycle+1<args.cycles) and not (output/'display_stop.json').exists()
        current.update(phase='finished',result=stats[-1],
            mode='between_live_cycles' if more else 'finished_mj_step')
        (output/'latest.next.json').write_text(json.dumps(current));(output/'latest.next.json').replace(output/'latest.json')
        print(json.dumps(stats[-1]),flush=True)
        if args.pace and more:time.sleep(2.)
    if (output/'latest.json').exists():
        current=json.loads((output/'latest.json').read_text())
        current.update(phase='finished',mode='finished_mj_step')
        (output/'latest.next.json').write_text(json.dumps(current));(output/'latest.next.json').replace(output/'latest.json')
    write_new(output/'capture_result.json',dict(schema=1,passed=True,manifest=reference(bundle/'manifest.json'),
        frames=reference(bundle/'frames.json'),source=reference(Path(__file__)),
        original_backend=reference(Path(engine.__file__)),cycles=stats,cycles_total=cycle_total,
        continuous_display=args.until_stopped,operator_stopped=(output/'display_stop.json').exists(),
        real_mj_step=True,hardware_connected=False,full_task_end_to_end=False,
        safety_gates_changed=False,viewer_frame_count=len(frames)))
    return 0


if __name__=='__main__':raise SystemExit(main())
