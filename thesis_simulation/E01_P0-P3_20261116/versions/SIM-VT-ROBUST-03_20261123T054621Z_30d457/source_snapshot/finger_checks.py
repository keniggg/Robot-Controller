"""Archived-only bilateral state, servo-reference and native guard readback. No simulator import."""
import csv,hashlib,json,struct,sys
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
D=Path(__file__).resolve().parents[1];V=D.parent
BR=V/'SIM-VT-STATE-BRIDGE-02_20261120T021941Z_afe7f6'
P=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
SC=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
R1=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
R2=V/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
FX=V/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'
SOURCE=P/'audit/init/independent_camera_settled/observed_start.json'
FINAL_RESEARCH=SC/'models/research/observed_state_measured_camera_collision.urdf'
SRDF=SC/'models/research/alicia_original.srdf';MJCF=SC/'models/frozen_scene/model.xml'
EVIDENCE={
 'original_modeled_joint_and_mimic':BR/'evidence/mapping_inputs/native_model.urdf','observed_only_urdf':BR/'models/research/observed_state_only.urdf',
 'original_command':BR/'evidence/source_excerpt/original_native__moveit_native_core.cpp',
 'original_probe':BR/'runs/original_state_v3/native_stdout.json','observed_probe':BR/'runs/observed_state/native_stdout.json',
 'native_read_only_source':R1/'collision_analysis/endpoint_native/native_measured.cpp','native_read_only_binary':R1/'collision_analysis/endpoint_native/native_measured',
 'native_adapter':R1/'scripts/endpoint_native.py','native_config':FX/'plans/native_stationary/native/native_configuration.json',
 'input_128':SOURCE,'actual_source_native_result':P/'plans/fcl_frozen_AB/endpoint_start_result.json','actual_source_native_request':P/'plans/fcl_frozen_AB/endpoint_start_request.json',
 'research_urdf':FINAL_RESEARCH,'original_srdf':SRDF,'settled_mjcf':MJCF,'A_trajectory':R2/'candidate_paths/A/trajectory.npz','legs':R2/'candidate_paths/legs.json'}
NAMES=['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger']
FIELDS=NAMES[-2:]
def read(p):return json.loads(p.read_bytes())
def dump(p,v):
    with p.open('x') as f:json.dump(v,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as g:
        for block in iter(lambda:g.read(1<<20),b''):h.update(block)
    return h.hexdigest()
def slots(x):return [float(x[k]) for k in NAMES]
def bits(x):return struct.pack('<%dd'%len(x),*x)
def audit():
    d=dict(EVIDENCE)
    for p in (SC/'models/frozen_scene/assets').glob('*'):
        if p.is_file():d['asset_'+p.name]=p
    checked={};catalog={}
    for role,p in d.items():
        par=V/p.relative_to(V).parts[0];manifest=par/'SHA256SUMS'
        if par not in catalog:catalog[par]={ln.split('  ',1)[1].lstrip('./'):ln[:64] for ln in manifest.read_text().splitlines() if '  ' in ln}
        expected=catalog[par][p.relative_to(par).as_posix()];actual=sha(p);assert actual==expected,p
        checked[role]=dict(path=str(p),sha256=actual,expected_parent_sha256=expected,manifest=str(manifest))
    dump(D/'finger_audit/input_hashes.json',checked)
    x=read(SOURCE);q=x['qpos'][:8];c=x['ctrl'];assert bits(slots(x['robot_named_qpos']))==bits(q) and x['model_sha256']==sha(MJCF)
    assert len(x['state'])==146 and abs(x['simulation_time_s']-.256)<1e-12 and x['source_step']==128
    native=read(EVIDENCE['actual_source_native_result']);assert native['source_sha256']==sha(SOURCE) and native['mujoco_model_sha256']==x['model_sha256']
    assert bits(slots(native['actual_start_readback']))==bits(q)==bits(slots(native['endpoint_measured_finger_full_readback']))
    assert native['within_mechanical_bounds']=='true' and native['endpoint_valid']=='true' and not native['endpoint_contacts']
    old=read(EVIDENCE['original_probe']);obs=read(EVIDENCE['observed_probe'])
    assert old['model_left_is_mimic']=='true' and old['exact_native_state']=='false' and old['right_then_left_exact']=='true' and old['right_then_left_satisfies_mimic']=='false' and old['after_reapplying_right_exact']=='false'
    assert obs['model_left_is_mimic']=='false' and obs['exact_native_state']=='true' and bits(slots(obs['joint_readback']))==bits(slots(obs['joint_positions']))
    assert bits(slots(old['joint_positions'])[-2:])==bits(q[-2:])==bits(slots(obs['joint_positions'])[-2:])
    assert bits(slots(old['joint_positions']))!=bits(q), 'old bridge validation should not masquerade as current complete state'
    graph={};axes={};mimic={}
    for role in ('original_modeled_joint_and_mimic','observed_only_urdf','research_urdf'):
        root=ET.parse(d[role]).getroot();mimic[role]={};graph[role]={};axes[role]={}
        for side in FIELDS:
            j=root.find("joint[@name='%s']"%side);lim=j.find('limit');dep=j.find('mimic')
            graph[role][side]=[float(lim.get(k)) for k in ('lower','upper')]
            axes[role][side]=j.find('axis').get('xyz');mimic[role][side]=dict(dep.attrib) if dep is not None else None
    origin=mimic['original_modeled_joint_and_mimic'][FIELDS[0]];assert origin['joint']==FIELDS[1] and float(origin['multiplier'])==-1 and float(origin['offset'])==0
    assert not any(mimic['research_urdf'].values()) and len({str(v) for v in graph.values()})==1
    root=ET.parse(MJCF).getroot();eq=root.find("equality/joint[@joint1='left_finger']");assert eq.get('joint2')=='right_finger' and list(map(float,eq.get('polycoef').split()))==[0,-1,0,0,0]
    with np.load(d['A_trajectory']) as z:
        assert bits(z['ref'][0])==bits(c) and np.all(z['ref'][:,6:]==[-.025,.025]);path_rows=len(z['ref'])
    assert sha(d['A_trajectory'])==read(d['legs'])['candidates']['A']['trajectory_sha256']
    cmd_cpp=d['original_command'].read_text();assert 'opening>.025' in cmd_cpp and '"50mm aperture exceeded"' in cmd_cpp
    cpp=d['native_read_only_source'].read_text();assert 'readonly' in cpp.lower().replace('-','') and 'require(op=="inspect_archived_or_counterfactual_states"' in cpp and 'probe.satisfiesBounds(0.)' in cpp
    rows=[]
    for ind,side in enumerate(FIELDS):
        idx=6+ind;mr=list(map(float,root.find(".//worldbody//joint[@name='%s']"%side).get('range').split()))
        act=root.find("actuator/position[@joint='%s']"%side);cr=list(map(float,act.get('ctrlrange').split()))
        assert mr==graph['research_urdf'][side] and act.get('ctrllimited')=='true'
        rows.append(dict(joint=side,slot=idx,q_actual_m=q[idx],native_readback_m=float(native['actual_start_readback'][side]),
          binary64_exact=struct.pack('<d',q[idx])==struct.pack('<d',float(native['actual_start_readback'][side])),legal_reference_m=c[idx],
          signed_actual_minus_reference_um=(q[idx]-c[idx])*1e6,mechanical_lo_m=mr[0],mechanical_hi_m=mr[1],command_lo_m=cr[0],command_hi_m=cr[1],
          actual_in_mechanical_range=mr[0]<=q[idx]<=mr[1],actual_would_be_valid_as_command=cr[0]<=q[idx]<=cr[1],reference_in_command_range=cr[0]<=c[idx]<=cr[1]))
    with (D/'finger_audit/finger_state_and_domains.csv').open('x') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    dump(D/'finger_audit/finger_audit.json',dict(source_file_sha256=sha(SOURCE),source_group_id=x['physical_source_group_id'],source_step=128,sim_time_s=x['simulation_time_s'],
        q8=q,ctrl8_archived=c,independent_joint_order=NAMES,actual_native_q8_archived=slots(native['actual_start_readback']),all_eight_binary64_exact=True,
        state_fields_count=len(x['state']),same_as_146_item_MuJoCo_restore=False,
        original_urdf_mimic=mimic,effective_mjcf_equality=dict(eq.attrib),original_pos_domain=graph,urdf_joint_axes=axes,
        per_finger=rows,sum_actual_um=(q[7]+q[6])*1e6,opening_coordinate_difference_mm=(q[7]-q[6])*1e3,
        nominal_trajectory_rows=path_rows,nominal_finger_m=[-.025,.025],actual_fingers_equal_nominal=False,
        original_bridge_probe_same_finger_values=True,original_bridge_probe_same_full_q8=False,
        historical_diagnostic=dict(world_min_m=float(native['world_min_m']),world_pair=[native['world_min_a'],native['world_min_b']],self_min_m=float(native['self_min_m']),
                                self_pair=[native['self_min_a'],native['self_min_b']],exact_source_state=True,moveit_version=native['moveit_version'],fcl_version=native['fcl_version']),
        new_fcl_queries_in_this_audit=0,new_ctrl_writes=0,physical_steps=0,hardware_connections=0))
if __name__=='__main__':audit()

