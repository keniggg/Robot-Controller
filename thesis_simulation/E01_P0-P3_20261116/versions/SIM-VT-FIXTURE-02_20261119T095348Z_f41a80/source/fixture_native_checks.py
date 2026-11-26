"""Run the real FCL fixtures and then the pinned original stationary planner."""
import argparse
import copy
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from simulation_validation.evidence import checked_path, read_json, reference, write_new
from simulation_validation.native_moveit import NativeMoveIt, decoded
from simulation_validation.research_fixed_fixture import require_current, require_stationary_native_rows


def as_pair(a,b):
    return tuple(sorted((a,b)))


def check_fail(native, label, request, expected=None, pairs=(), bounds=None):
    try:
        got=native.query(request)
    except RuntimeError as exc:
        error=str(exc)
        return dict(test=label,passed=expected is not None and expected in error,
                    expected_error=expected,received=error,request=request)
    got_pairs={as_pair(x['first'],x['second']) for x in (got.get('diagnostic_contacts') or [])}
    return dict(test=label,passed=(expected is None and got.get('valid') is False
                and (not pairs or got.get('fixed_fixture_pair_applied') is True)
                and all(p in got_pairs for p in pairs)
                and (bounds is None or got.get('diagnostic_bounds_ok') is bounds)),
                expected_pairs=list(pairs),actual_pairs=sorted(got_pairs),expected_error=expected,
                request=request,result=got)


def read_acm(native,query,out,label):
    from moveit_msgs.msg import PlanningScene, PlanningSceneComponents
    result=native.query(dict(query,operation='scene',scene_components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX))
    wire=bytes.fromhex(result['scene_wire_hex'])
    (out/f'{label}_acm.ros').write_bytes(wire)
    acm=PlanningScene().deserialize(wire).allowed_collision_matrix
    names=list(acm.entry_names)
    rules={as_pair(names[i],names[j]) for i,entry in enumerate(acm.entry_values)
           for j,value in enumerate(entry.enabled) if value}
    all_rules=dict(names=names, matrix=[list(x.enabled) for x in acm.entry_values],
                   defaults=list(zip(acm.default_entry_names,acm.default_entry_values)))
    write_new(out/f'{label}_acm.json',all_rules)
    return rules,all_rules


def check_changed_base(native, request, build, out):
    resources=read_json(reference(out/'native/provenance.json'))
    robot=ET.parse(out/'native/robot_only.urdf')
    robot.find(".//link[@name='base_link']/collision/origin").set('xyz','0.001 0 0')
    changed=out/'diagnostic_only_changed_base.urdf'
    robot.write(changed,encoding='unicode')
    config=out/'native/native_configuration.json'
    binary=checked_path(read_json(reference(build))['binary'])
    work=subprocess.run([str(binary),str(changed),str(checked_path(resources['srdf'])),str(config)],
                       input=json.dumps(request)+'\n',capture_output=True,text=True,timeout=30)
    (out/'changed_base_process.log').write_text(work.stdout+work.stderr)
    results=[decoded(json.loads(line[len('SIM_RESULT '):])) for line in work.stdout.splitlines()
             if line.startswith('SIM_RESULT ')]
    passed=bool(work.returncode==0 and len(results)==1 and
                results[0].get('error')=='FIXTURE_BASE_TRANSFORM_CHANGED')
    return dict(test='changed_base_collision_pose',passed=passed,results=results,hardware_connected=False,
                request=request,modified_urdf=reference(changed),scope='negative test fixture only')


def regress(native,base,build,out,presets):
    rows=[]
    plain={k:v for k,v in base.items() if k!='fixed_fixture_contact_contract'}
    positive=native.query(dict(base,operation='check'))
    rows.append(dict(test='exact_contract_positive',passed=positive.get('start_valid') is True and
        positive.get('fixed_fixture_pair_applied') is True and positive.get('valid') is True,result=positive))
    rows.append(check_fail(native,'contract_absent_same_geometry',plain))
    original,old=read_acm(native,plain,out,'unscoped')
    scoped,new=read_acm(native,base,out,'fixed_fixture')
    allowed=as_pair('base_link','observed_support')
    acm=dict(added=sorted(scoped-original),removed=sorted(original-scoped),defaults_equal=old['defaults']==new['defaults'],
             semantic_pair_limit='base_link versus observed_support only')
    write_new(out/'acm_difference.json',acm)
    rows.append(dict(test='exact_acm_delta',passed=scoped-original=={allowed} and not original-scoped
                     and acm['defaults_equal'],result=acm))
    challenge=copy.deepcopy(base)
    challenge['fixed_fixture_contact_contract']['diagnostic_only']=True
    for label,item in presets['cases'].items():
        if label=='frozen_state_baseline':
            continue
        request=copy.deepcopy(challenge)
        request['start']=item['arm_q_rad']
        request['right_finger_position_m']=item['right_half_opening_m']
        aliases={'diagnostic_worktop':'carton_work_support','diagnostic_mount':'observed_support'}
        if item.get('additional_object'):
            obj=copy.deepcopy(item['additional_object'])
            old_id=obj['id']; obj['id']='diagnostic_obstacle_'+label
            aliases[old_id]=obj['id']
            request['objects'].append(obj)
        pairs=[as_pair(aliases.get(a,a),aliases.get(b,b)) for a,b in item['required_pairs_in_addition_to_mount']]
        rows.append(check_fail(native,label,request,pairs=pairs,bounds=item['original_bounds_pass']))
    rows.append(check_fail(native,'aperture_52mm',dict(challenge,right_finger_position_m=.026),
                           expected='50mm aperture exceeded'))
    for field in ('contract_sha256','model_sha256','scene_sha256'):
        altered=copy.deepcopy(challenge)
        altered['fixed_fixture_contact_contract'][field]='0'*64
        rows.append(check_fail(native,field+'_mismatch',altered,expected='FIXTURE_CONTRACT_IDENTITY_MISMATCH'))
    expired=copy.deepcopy(challenge);expired['fixed_fixture_contact_contract']['expires_unix']=1
    rows.append(check_fail(native,'expired_contract',expired,expected='FIXTURE_CONTRACT_EXPIRED'))
    for object_id in ('observed_support','carton_work_support'):
        req=copy.deepcopy(challenge)
        obj=next(x for x in req['objects'] if x['id']==object_id)
        obj['transform'][3]+=.001
        rows.append(check_fail(native,'moved_'+object_id,req,expected='FIXTURE_POSE_CHANGED'))
    req=copy.deepcopy(challenge); next(x for x in req['objects'] if x['id']=='observed_support')['size'][0]+=.001
    rows.append(check_fail(native,'substituted_mount_dimensions',req,expected='FIXTURE_SIZE_CHANGED'))
    req=copy.deepcopy(challenge);req['objects']=[x for x in req['objects'] if x['id']!='observed_support']
    rows.append(check_fail(native,'mount_removed',req,expected='FIXTURE_REQUIRED_OBJECT_MISSING'))
    req=copy.deepcopy(challenge)
    # An unrelated environment is ineligible, including any attempt to put the old infinite plane
    # under the reserved fixture identity.
    idx=next(i for i,x in enumerate(req['objects']) if x['id']=='observed_support')
    req['objects'][idx]=dict(id='observed_support',type='plane',plane=[0,0,1,0],
        transform=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1])
    rows.append(check_fail(native,'legacy_plane_cannot_request_fixture_scope',req,expected='FIXTURE_SHAPE_CHANGED'))
    req=copy.deepcopy(challenge);req['objects'].append(req['objects'][1])
    rows.append(check_fail(native,'duplicate_mount_id',req,expected='FIXTURE_SCENE_OBJECT_CHANGED'))
    rows.append(check_fail(native,'arbitrary_acm_override',dict(challenge,allowed_collision_overrides=[]),
                           expected='no ACM override authority'))
    rows.append(check_fail(native,'diagnostic_cannot_plan',dict(challenge,operation='plan'),
                           expected='FIXTURE_DIAGNOSTIC_CANNOT_PLAN'))
    rows.append(check_changed_base(native,challenge,build,out))
    return rows


def plan(native,base,parameters):
    q=base['start']
    values=read_json(reference(parameters))['parameters']
    settings=dict(velocity_scaling=values['/robot/unknown_observation_timing/velocity_scaling'],
         acceleration_scaling=values['/robot/unknown_observation_timing/acceleration_scaling'])
    initial=native.query(dict(base,operation='check'))
    if initial.get('valid') is not True:
        raise ValueError('FIXTURE_ORIGINAL_START_BLOCKED')
    result=native.query(dict(base,operation='plan',goal=q,
         planning_time_sec=values['/robot/observation_pose_planning_time'],**settings))
    if result.get('solved') is not True:
        raise ValueError('FIXTURE_NATIVE_PLAN_UNSOLVED')
    if len(result.get('points',[]))<2:
        raise ValueError('FIXTURE_NATIVE_PLAN_HAS_NO_RETIMABLE_PATH')
    return native.query(dict(base,operation='retime',
                             path=[a['positions'] for a in result['points']],**settings))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=('regression','plan'),required=True)
    for name in ('contract','build','parameters','initial','presets','regression-result'):
        p.add_argument('--'+name,type=Path,required=name not in ('presets','regression-result'))
    args=p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('original kernel isolation required')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    c=require_current(args.contract)
    sc=read_json(c['scene'])
    for ref in (c['model'],c['parent_model'],c['native_robot_urdf']):
        checked_path(ref)
    cfg=read_json(reference(args.initial))
    if cfg['initial_arm_joint_positions_rad']!=sc['reference_initial_q']:
        raise ValueError('fixture initial scene mismatch')
    token=dict(kind='fixed_fixture_contact_contract',contract_sha256=reference(args.contract)['sha256'],
        model_sha256=c['model']['sha256'],scene_sha256=c['scene']['sha256'],diagnostic_only=False,
        expires_unix=int(datetime.fromisoformat(c['expires_utc'].replace('Z','+00:00')).timestamp()))
    base=dict(operation='check',objects=sc['objects'],start=sc['reference_initial_q'],
              right_finger_position_m=sc['right_finger_position_m'],fixed_fixture_contact_contract=token)
    if args.mode=='plan' and (args.regression_result is None or
           read_json(reference(args.regression_result)).get('passed') is not True):
        raise ValueError('FIXTURE_FCL_REGRESSION_NOT_PASSED')
    native=NativeMoveIt(args.build,args.parameters,out/'native',20261119)
    results=dict(schema=1,mode=args.mode,passed=False,fixture=reference(args.contract),scene=c['scene'],
        model_sha256=c['model']['sha256'],initial_scene=reference(args.initial),token=token,
        build=reference(args.build),execution_authority=False,mj_steps=0)
    try:
        if args.mode=='regression':
            results['tests']=regress(native,base,args.build,out,read_json(reference(args.presets)))
            results['passed']=all(row['passed'] for row in results['tests'])
        else:
            plan(native,base,args.parameters)
    except Exception as exc:
        results['error']=str(exc)
    finally:
        native.close()
    queries=out/'native/queries.jsonl'
    if args.mode=='plan' and 'error' not in results:
        try:
            require_stationary_native_rows([json.loads(l) for l in queries.read_text().splitlines()],
                                            c['model']['sha256'],sc,cfg,token)
            results['passed']=True
        except ValueError as exc:
            results['error']=str(exc)
    results['native_queries']=reference(queries)
    write_new(out/'results.json',results)
    return 0 if results['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
