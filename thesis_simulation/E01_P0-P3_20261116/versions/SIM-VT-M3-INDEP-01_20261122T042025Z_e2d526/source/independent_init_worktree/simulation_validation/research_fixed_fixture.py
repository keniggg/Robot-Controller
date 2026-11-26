"""Rebind only the two verified fixed environment objects for the research worker."""
from datetime import datetime, timezone
import json
from pathlib import Path

from .evidence import checked_path, read_json, reference, write_new


def add_arguments(parser):
    parser.add_argument('--research-fixed-fixture-contract', type=Path)


def plan_ref(args):
    if args.research_fixed_fixture_contract is None:
        return {}
    if args.research_carton_scene is None:
        raise ValueError('FIXTURE_REQUIRES_SOURCE_BOUND_CARTON')
    return {'research_fixed_fixture_contract': reference(args.research_fixed_fixture_contract)}


def require_current(path):
    c=json.loads(path.read_bytes())
    if (c.get('kind')!='fixed_fixture_contact_contract' or c.get('scope')!='synthetic_simulation_only'
            or c.get('allowed_pair')!=['base_link','observed_support']):
        raise ValueError('FIXTURE_CONTRACT_IDENTITY_MISMATCH')
    expiry=datetime.fromisoformat(c['expires_utc'].replace('Z','+00:00'))
    if datetime.now(timezone.utc)>=expiry:
        raise ValueError('FIXTURE_CONTRACT_EXPIRED')
    return c


def install(c,args):
    path=args.research_fixed_fixture_contract
    spec=require_current(path)
    parent=checked_path(spec['parent_model'])
    new_path=checked_path(spec['model'])
    world=read_json(spec['scene'])
    if c['manifest']['model_sha256']!=reference(parent)['sha256']:
        raise ValueError('FIXTURE_PARENT_BINDING_MISMATCH')
    cfg=json.loads(args.initial_scene.read_bytes())
    if world['reference_initial_q']!=cfg['initial_arm_joint_positions_rad']:
        raise ValueError('FIXTURE_INITIAL_STATE_MISMATCH')
    old=c['model']
    mj,np=c['mj'],c['np']
    scene=c['scene']
    local=scene/'model.xml'
    checkpoint=scene.parent/'before_fixed_fixture.xml'
    with checkpoint.open('xb') as stream:
        stream.write(local.read_bytes())
    local.write_bytes(new_path.read_bytes())
    model=mj.MjModel.from_xml_path(str(local))
    if (reference(local)['sha256']!=spec['model']['sha256']
            or (model.nq,model.nv,model.nu,model.nmocap)!=(15,14,8,1)
            or model.opt.timestep!=.002):
        raise ValueError('FIXTURE_MODEL_BINDING_MISMATCH')
    for field in ('actuator_ctrlrange','actuator_forcerange','eq_data','eq_solref','exclude_signature',
                  'cam_pos','cam_quat','cam_intrinsic'):
        if not np.array_equal(getattr(old,field),getattr(model,field)):
            raise ValueError('FIXTURE_CHANGED_PARENT_FIELD: '+field)
    receipt=write_new(scene.parent/'fixed_fixture_binding.json',dict(schema=1,contract=reference(path),
        scene=spec['scene'],native_model=spec['model'],worker_model=reference(local),
        before=reference(checkpoint),copies_exact_bound_artifact=True,physical_steps=0,
        scope='synthetic fixed mount and independently collidable finite work support'))
    c.update(model=model, target_id=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'diagnostic_target'),
             research_fixed_fixture=spec)
    c['manifest']['files']['model.xml']=reference(local)['sha256']
    c['manifest'].update(model_sha256=spec['model']['sha256'],
        fixed_fixture_binding=receipt,source_group_id=spec['source_group_id'])


def validate_static_geometry(c,data):
    spec=c['research_fixed_fixture']
    mj,np,model=c['mj'],c['np'],c['model']
    rows=[]
    for key,name in [('observed_support','fixed_base_mount_geom'),('carton_work_support','carton_work_support_geom')]:
        row=spec[key]; expected=row['geometry']
        i=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,name)
        body=int(model.geom_bodyid[i])
        if (model.geom_type[i]!=mj.mjtGeom.mjGEOM_BOX or
            not np.array_equal(model.geom_size[i]*2,expected['size']) or
            not np.array_equal(data.geom_xpos[i],np.array(expected['transform']).reshape(4,4)[:3,3]) or
            not np.array_equal(data.geom_xmat[i].reshape(3,3),np.eye(3)) or
            model.body_weldid[body]!=0 or model.geom_contype[i]!=1 or model.geom_conaffinity[i]!=1 or
            mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,body)!=row['mj_body']):
            raise ValueError('FIXTURE_ACTUAL_GEOMETRY_DIFFERS: '+key)
        rows.append(dict(id=key,pos_m=data.geom_xpos[i].tolist(),size_m=(model.geom_size[i]*2).tolist(),
                         geom_id=i, body_id=body,weld_id=int(model.body_weldid[body]),
                         contype=int(model.geom_contype[i]),conaffinity=int(model.geom_conaffinity[i])))
    return rows


def require_stationary_native_rows(rows, model_sha, scene, cfg, token):
    """Require raw true-core plan + retime with no command displacement."""
    q=cfg['initial_arm_joint_positions_rad']
    if len(rows)!=3 or [r['request']['operation'] for r in rows]!=['check','plan','retime']:
        raise ValueError('FIXTURE_NATIVE_SEQUENCE_MISSING')
    for row in rows:
        request=row['request']; result=row['result']
        if (request['objects']!=scene['objects'] or request['start']!=q or
                request['right_finger_position_m']!=.025 or
                request['fixed_fixture_contact_contract']!=token or token['model_sha256']!=model_sha or
                result.get('start_valid') is not True or result.get('fixed_fixture_pair_applied') is not True):
            raise ValueError('FIXTURE_NATIVE_SOURCE_MISMATCH')
    if rows[0]['result'].get('valid') is not True or rows[1]['request'].get('goal')!=q:
        raise ValueError('FIXTURE_STATIONARY_START_OR_GOAL_INVALID')
    planned=rows[1]['result'].get('points')
    if not planned or rows[2]['request'].get('path')!=[r['positions'] for r in planned]:
        raise ValueError('FIXTURE_RETIME_PATH_MISMATCH')
    for row in rows[1:]:
        result=row['result']; points=result.get('points',[])
        if result.get('solved') is not True or len(points)<2 or result.get('dense_postcheck_count',0)<len(points):
            raise ValueError('FIXTURE_NATIVE_STATIONARY_PLAN_UNSOLVED')
        if any(len(p['positions'])!=6 or
               any(abs(a-b)>1e-12 for a,b in zip(p['positions'],q)) or
               p.get('velocities')!=[0.]*6 or p.get('accelerations')!=[0.]*6 or
               p['time_from_start_sec']!=0. for p in points):
            raise ValueError('FIXTURE_NATIVE_SOLVED_PATH_IS_NOT_STATIONARY')


def verify_admission(args,c,evidence):
    path=args.research_carton_admission
    permit=json.loads(path.read_bytes())
    spec=require_current(args.research_fixed_fixture_contract)
    config=json.loads(args.initial_scene.read_bytes())
    scope=permit.get('scope')
    if (permit.get('kind')!='FIXTURE_STATIONARY_OBSERVATION_ADMISSION' or
        scope!='one_original_stationary_gravity_hold_only' or permit.get('passed') is not True or
        permit.get('fixture')!=reference(args.research_fixed_fixture_contract) or
        permit.get('initial_scene')!=reference(args.initial_scene) or
        permit.get('model_sha256')!=c['manifest']['model_sha256'] or
        permit.get('initial_qpos')!=evidence['initial_qpos'] or
        permit.get('wall_limit_s')!=args.max_wall_sec or permit.get('sim_limit_s')!=args.round_sim_sec):
        raise ValueError('FIXTURE_PILOT_PERMISSION_MISMATCH')
    preflight=read_json(permit['worker_preflight'])
    tested=read_json(permit['native_regression'])
    planned=read_json(permit['native_plan'])
    isolation=read_json(permit['native_plan_isolation'])
    if (preflight.get('passed') is not True or preflight['initial_qpos']!=evidence['initial_qpos'] or
            preflight['model_sha256']!=permit['model_sha256'] or tested.get('passed') is not True or
            planned.get('passed') is not True or isolation.get('passed') is not True or
            planned['fixture']!=permit['fixture'] or planned['model_sha256']!=permit['model_sha256']):
        raise ValueError('FIXTURE_PILOT_EVIDENCE_MISSING')
    lines=checked_path(planned['native_queries']).read_text().splitlines()
    require_stationary_native_rows([json.loads(l) for l in lines],permit['model_sha256'],
                                  read_json(spec['scene']),config,planned['token'])
    return reference(path)
