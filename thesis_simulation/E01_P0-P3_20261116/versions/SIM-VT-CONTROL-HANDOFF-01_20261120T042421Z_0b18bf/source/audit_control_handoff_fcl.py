"""Portable only: audit archived discrete checkpoint results without rerunning FCL."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for c in iter(lambda:f.read(1048576),b''):h.update(c)
    return h.hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def same_number(x,y):
    return struct.pack('<d',float(x))==struct.pack('<d',float(y))


def allowed(acm):
    assert not acm['default_names'] and not acm['default_values']
    names=acm['names']
    assert len(acm['entries'])==len(names) and all(len(row)==len(names) for row in acm['entries'])
    return {(n,m) for n,row in zip(names,acm['entries']) for m,value in zip(names,row) if value=='true'}


def audit(root):
    holding=root/'raw/hold'
    hold=read(holding/'hold_result.json')
    frozen=read(root/'evidence/settled_snapshot.json')
    checks=[]
    new_links=[]
    state_count=0
    for f in sorted((holding/'fcl').glob('step_*')):
        step=int(f.name.removeprefix('step_')) if hasattr(str,'removeprefix') else int(f.name[5:])
        r=read(f/'result.json')
        common=dict(step=int(r['source_step']),new_step=step-128,label=r['label'],status=r['status'],
                    t_sim_s=r['simulation_time_s'],count=r['query_count'],
                    collision=r.get('collision'),distance_m=r.get('distance_robot_world_m'),self_m=r.get('distance_robot_self_m'))
        checks.append(common)
        if not r['query_count']:
            continue
        assert step==common['step']
        token=read(f/'single_use_contract.json')
        assert token['allowed_pair']==['base_link','observed_support'] and token['max_queries']==1 and token['authorized']
        assert token['expires_unix']>token['issued_unix'] and token['motion_authority'] is False
        assert token['request_sha256']==digest(f/'request.json')
        assert token['scene_sha256']==digest(f/'scene.json')
        cp=holding/Path(token['checkpoint_path']).name
        assert token['checkpoint_sha256']==digest(cp)
        saved=read(cp)
        assert saved['source_step']==step and saved['step']==step-128 and saved['simulated_seconds']==common['t_sim_s']
        assert all(same_number(x,y) for x,y in zip(saved['ctrl'],frozen['ctrl']))
        n=read(f/'native_result.json')
        assert n['actual_fcl_executed']=='true' and n['fcl_invocation_count']=='1'
        assert r['native_result']['sha256']==digest(f/'native_result.json')
        assert n['checkpoint_sha256']==token['checkpoint_sha256'] and n['observation_run_id']==saved['run_id']
        assert n['used_contract_sha256']==(f/'fcl_single_use.lock').read_text().strip()==digest(f/'single_use_contract.json')
        if n['numerical_collision']=='true':assert r['status']=='BLOCKED'
        assert n['simulation_time'] and same_number(n['simulation_time'],common['t_sim_s'])
        assert n['world_world_queried']=='false' and n['cross_engine_pass_authority']=='false'
        assert len(n['joint_readback'])==8 and all(same_number(q,saved['robot_named_qpos'][j]) for j,q in n['joint_readback'].items())
        before=allowed(n['collision_acm_before']); after=allowed(n['collision_acm_after'])
        delta=after-before
        assert not before-after and delta=={('base_link','observed_support'),('observed_support','base_link')}
        world={x['id']:x for x in saved['world_objects']}
        assert len(world)==len(n['world_objects'])==3
        for o in n['world_objects']:
            expected=world[o['id']]
            assert o['type']==expected['type'] and all(same_number(v,w) for v,w in zip(o['transform'],expected['transform']))
            assert all(same_number(v,w) for v,w in zip(o['size'],expected['size']))
        new_links.append((step,str(f.relative_to(root)),digest(f/'native_result.json')))
        state_count+=1
    assert hold['fcl_query_count']==state_count
    if state_count:
        assert checks[0]['label']=='start' and checks[0]['new_step']==0
    if hold['new_mj_steps']>=500 and hold['collision_and_runtime_guards']=='PASS':
        assert any(x['label']=='mid' and x['new_step']==500 for x in checks)
    assert state_count<=3 and len(set(step for step,_,_ in new_links))==state_count
    return dict(audit_status='PASS',native_static_triangle_fcl_query_count=state_count,discrete_checks=checks,
                native_source_paths=new_links,source_group_id=hold['source_group_id'],
                world_world_queried=False,continuous_collision_authority=False,execution_authority=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,default=Path('.'))
    args=p.parse_args(); print(json.dumps(audit(args.root),indent=2,ensure_ascii=False,allow_nan=False))
