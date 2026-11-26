"""SYNTHETIC fixtures. Numeric policies are test inputs, never real budgets."""
import copy,hashlib,json,struct
def sha(x):return hashlib.sha256(x).hexdigest()
def string(x):
    b=x.encode();return struct.pack('<I',len(b))+b
def header(t,frame=''):
    ns=round(t*10**9);return struct.pack('<III',1,ns//10**9,ns%10**9)+string(frame)
def joint_wire(t,names,positions,frame=''):
    return header(t,frame)+struct.pack('<I',len(names))+b''.join(string(x) for x in names)+struct.pack('<I',len(positions))+struct.pack('<'+'d'*len(positions),*positions)+struct.pack('<II',0,0)
def tf_wire(t,parent,child,tr,q):return struct.pack('<I',1)+header(t,parent)+string(child)+struct.pack('<7d',*(tr+q))
def sync_wire(row,kind):
    t=row['stamp'];row['header_stamp_ns']=round(t*10**9);row['stamp']=row['header_stamp_ns']/1e9
    raw=tf_wire(t,row['parent'],row['child'],row['translation_m'],row['quaternion_xyzw']) if kind in ('tf','tf_static') else joint_wire(t,row['names'],row['positions'],row.get('header_frame_id',''))
    row['raw_hex']=raw.hex();row['raw_sha256']=sha(raw)
    return row
def context_fixture():
    roles=dict(reference='SIM_base',tcp='SIM_tcp',mount='SIM_mount',color_optical='SIM_color',depth_optical='SIM_depth')
    edges=[dict(id='robot',parent=roles['reference'],child=roles['tcp'],kind='dynamic',publisher='SIM_tf',version='SIM_v1',source='SYNTHETIC_fixture'),
           dict(id='mount',parent=roles['tcp'],child=roles['mount'],kind='static',publisher='SIM_tf_static',version='SIM_v1',source='SYNTHETIC_fixture'),
           dict(id='color',parent=roles['mount'],child=roles['color_optical'],kind='static',publisher='SIM_tf_static',version='SIM_v1',source='SYNTHETIC_fixture'),
           dict(id='depth',parent=roles['color_optical'],child=roles['depth_optical'],kind='static',publisher='SIM_tf_static',version='SIM_v1',source='SYNTHETIC_fixture')]
    definitions={'tf':'SIMULATED TF message definition placeholder; not a real schema approval','tf_static':'SIMULATED TF message definition placeholder; not a real schema approval','sdk_command':'SIMULATED joint definition placeholder; not a real schema approval','accepted_feedback':'SIMULATED joint definition placeholder; not a real schema approval'}
    mc={k:dict(message_type='tf2_msgs/TFMessage' if k.startswith('tf') else 'sensor_msgs/JointState',md5='SIMULATED_NOT_REAL_MD5',definition_sha256=sha(v.encode()),source='SYNTHETIC fixture schema') for k,v in definitions.items()}
    values={'max_clock_uncertainty_sec':0,'quaternion_norm_tolerance':1e-9,'tf_max_gap_sec':.21,'tf_max_age_sec':.21,'accepted_feedback_max_gap_sec':.21,'accepted_feedback_max_age_sec':.21,'sdk_command_max_gap_sec':.21,'sdk_command_max_age_sec':.21}
    c=dict(monotonic_clock='SIM_host_monotonic',roles=roles,tf_edges=edges,joint_names=['SIM_j1','SIM_j2'],joint_units=['rad','rad'],publishers=dict(accepted_feedback='SIM_feedback',sdk_command='SIM_command'),message_contracts=mc,policies={k:dict(value=v,source='synthetic unit-test design only',scope='synthetic_fixture') for k,v in values.items()})
    c['joint_contracts']={kind:dict(names=['SIM_j1','SIM_j2']+(['SIM_finger'] if kind=='accepted_feedback' else []),units=['rad','rad']+(['m'] if kind=='accepted_feedback' else []),header_frame_id='SIM_measured' if kind=='accepted_feedback' else 'SIM_transmitted',source='synthetic separate stream contracts, not guessed physical mapping') for kind in ('accepted_feedback','sdk_command')}
    e=dict(source_kind='synthetic_fixture',simulation_only=True,owner_id='SIMULATED_owner',control_owner_id='SIM_control',clock_epoch='SIM_clock_epoch',window=dict(start=1.,end=1.2),required_times=[1.,1.1,1.2],transforms=[],accepted_feedback=[],sdk_command=[],stationary_gate=[],clock_maps=[dict(domain='SIM_ROS',target='SIM_host_monotonic',epoch='SIM_clock_epoch',scale=1.,offset=0.,uncertainty_sec=0.,valid_source_interval=[0.,2.],source='synthetic identity map, not exposure calibration',synthetic=True)])
    def meta(kind,t,seq):return dict(owner_id=e['owner_id'],publisher='SIM_tf_static' if kind=='tf_static' else 'SIM_tf' if kind=='tf' else c['publishers'][kind],clock_domain='SIM_ROS',clock_epoch=e['clock_epoch'],stamp=t,arrival_monotonic=t,observer_seq=seq,message_type=mc[kind]['message_type'],md5=mc[kind]['md5'],message_definition=definitions[kind],message_definition_sha256=mc[kind]['definition_sha256'])
    for edge in edges:
        for seq,t in enumerate([.9,1.,1.1,1.2,1.3] if edge['kind']=='dynamic' else [.5]):
            k='tf' if edge['kind']=='dynamic' else 'tf_static';row=meta(k,t,seq)
            row.update(edge_id=edge['id'],parent=edge['parent'],child=edge['child'],unit='m',version='SIM_v1',translation_m=[0.,0.,0.],quaternion_xyzw=[0.,0.,0.,1.],transform_index=0)
            if k=='tf_static':row.update(valid_interval=[0.,2.],validity_source='SYNTHETIC fixed fixture',latched=True,observed_before_window=True)
            e['transforms'].append(sync_wire(row,k))
    for kind in ('accepted_feedback','sdk_command'):
        for i,t in enumerate([.9,1.,1.1,1.2,1.3]):
            jc=c['joint_contracts'][kind]
            row=meta(kind,t,i);row.update(names=list(jc['names']),units=list(jc['units']),positions=[0.]*len(jc['names']),header_frame_id=jc['header_frame_id'],control_owner_id='SIM_control',command_id='SIM_hold',accepted=True,acceptance_source='SYNTHETIC accepted callback')
            e[kind].append(sync_wire(row,kind))
    e['stationary_gate']=[dict(value=True,owner_id=e['owner_id'],observed_monotonic=t,source='existing_gate_single_evaluation') for t in [1.,1.1,1.2]]
    return c,e
def identity_fixture():
    from fixtures import fixture
    env=fixture();profile=env['upstream_metadata']['profile'];profile['filters']={'scope':'SYNTHETIC no filter executed','order':['SIM_filter']}
    owner='SIMULATED_owner'
    def doc(obj,scope):
        text=json.dumps(obj);return dict(raw_text=text,sha256=sha(text.encode()),owner_id=owner,epoch=3,observed_monotonic=.9,scope=scope)
    return dict(camera_owner_id=owner,process_instance_id='SIM_process',device_serial='SIM_device',history_epoch=3,history_owner_token='SIM_history',actual_profile=profile,
        loaded_sources=[dict(path='/SIMULATED/owner.py',disk_sha256='a'*64,expected_sha256='a'*64,loaded_code_identity='SIM_loaded_method',binding_source='SYNTHETIC fixture',scope='independent_research_owner')],
        configuration=doc({'async_publication_enabled':True},'configuration_only'),advanced_readback=doc({'parameters':{'a':'SIMULATED'}},'boundary_readback_only'),preset_baseline=doc({'parameters':{}},'in_memory_baseline_exact_string'),
        hook_capabilities=['owner_read_begin_end','sdk_native_before_filter','all_stage_enter_complete_error','original_gate_result_once','owner_epoch_reset','six_same_read_planes','publication_terminal_events','continuous_raw_context','layered_writer_ack'])
