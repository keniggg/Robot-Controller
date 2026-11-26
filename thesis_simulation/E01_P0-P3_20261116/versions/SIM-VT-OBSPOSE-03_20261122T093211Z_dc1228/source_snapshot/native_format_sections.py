# Adapted from original format_sections; source SHA in configs/native_reference_policy.json
import math
from types import SimpleNamespace
DT = .002
NAMES = [f'Joint{i}' for i in range(1,7)]
def need(test,message):
    if not test: raise ValueError(message)

def format_sections(np, original, stages, source, config, protocol):
    from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients, _polynomial, _polynomial_bounds
    old=source['ctrl'][:6]
    observed=source['qpos'][:6]
    goal=stages['goal_rad']
    zero=[0.]*6
    parameters=config['parameters']
    velocity=np.array([min(config['joint_limits'][name]['max_velocity'],parameters.get(
        '/robot/strict_execution_joint_velocity_limits_rad_s/'+name,
        parameters['/robot/strict_execution_max_joint_velocity_rad_s'])) for name in NAMES])
    acceleration=np.array([config['joint_limits'][name]['max_acceleration'] for name in NAMES])
    need(velocity.tolist()==protocol['discrete_limits'],'Frozen strict velocity caps differ')
    samples=[]
    intervals=[]
    components={}
    def motion_samples(label, phase, pieces):
        detail=[]
        for duration, a,b in pieces:
            c=segment_coefficients(a,b,duration,6)
            dv=c[:,1:]*np.arange(1,6)/duration
            da=dv[:,1:]*np.arange(1,5)/duration
            v=np.zeros(6)
            accel=np.zeros(6)
            for k in range(32):
                lo,hi=k/32,(k+1)/32
                vl,vu=_polynomial_bounds(dv,lo,hi)
                al,au=_polynomial_bounds(da,lo,hi)
                v=np.maximum(v,np.maximum(abs(vl),abs(vu)))
                accel=np.maximum(accel,np.maximum(abs(al),abs(au)))
            detail.append((duration,c,dv,da,v,accel))
        scale=max([1.]+[float(max(row[4]/velocity)) for row in detail]+
                  [math.sqrt(float(max(row[5]/acceleration))) for row in detail])
        if scale>1.:
            scale*=1.002
        base=sum(row[0] for row in detail)
        steps=math.ceil(base*scale/DT-1e-11)
        scale=max(scale,steps*DT/base)
        need(label!='bridge' or steps==250,'Frozen .500 s continuous bridge failed strict bounds')
        start=len(samples)
        components[label]=dict(start_step=start,end_exclusive_step=start+steps,
                               unscaled_duration_s=base,scaled_duration_s=steps*DT,time_scale=scale)
        detail_start=0.
        piece_index=0
        for i in range(steps):
            t=i*DT/scale
            duration,c,dv,da,v,accel=detail[piece_index]
            while t>=detail_start+duration and piece_index<len(detail)-1:
                detail_start+=duration
                piece_index+=1
                duration,c,dv,da,v,accel=detail[piece_index]
            x=np.clip((t-detail_start)/duration,0.,1.)
            write_sample(phase,_polynomial(c,x).tolist(),(_polynomial(dv,x)/scale).tolist(),
                         (_polynomial(da,x)/scale**2).tolist())
        offset=start*DT
        for duration,c,dv,da,v,accel in detail:
            next_offset=offset+duration*scale
            intervals.append(dict(kind=label,phase=phase,lo_s=offset,hi_s=next_offset,
                                  coefficients=c.tolist(),velocity_bound_rad_s=(v/scale).tolist(),
                                  acceleration_bound_rad_s2=(accel/scale**2).tolist()))
            offset=next_offset

    def write_sample(phase,q,v,a):
        k=len(samples)
        samples.append(dict(step=k,phase=phase,elapsed_simulation_s=k*DT,arm_position_rad=q,
                            arm_velocity_rad_s=v,arm_acceleration_rad_s2=a))

    def stationary(q, seconds, label, phase):
        count=int(round(seconds/DT))
        start=len(samples)
        for _ in range(count):
            write_sample(phase,q,zero,zero)
        components[label]=dict(start_step=start,end_exclusive_step=len(samples),scaled_duration_s=count*DT)

    def node(q, v=None, a=None):
        return SimpleNamespace(positions=q,velocities=zero if v is None else v,accelerations=zero if a is None else a)

    def native_pieces(states):
        pieces=[]
        for i,(a,b) in enumerate(zip(states,states[1:])):
            a_node=node(a['positions'],a['velocities'],a['accelerations']) if i else node(a['positions'])
            b_node=node(b['positions'],b['velocities'],b['accelerations']) if i<len(states)-2 else node(b['positions'])
            pieces.append((b['time_from_start_sec']-a['time_from_start_sec'],a_node,b_node))
        return pieces

    stationary(old,protocol['initial_observe_s'],'initial_observe','source_hold')
    motion_samples('bridge','transition',[(protocol['temporal_bridge_s'],node(old),node(observed))])
    transition=len(samples)
    if 'excursion' in original:
        experiment=original['excursion']
        out,back=experiment['leave'],experiment['return']
        need(out[0]['positions']==observed and out[-1]['positions']==back[0]['positions']
             and back[-1]['positions']==observed,'Excursion native endpoints differ')
        motion_samples('exit_fov','motion',native_pieces(out))
        stationary(out[-1]['positions'],experiment['outside_hold_s'],'out_of_frame_hold','motion')
        motion_samples('return_fov','motion',native_pieces(back))
        stationary(observed,experiment['reentry_hold_s'],'reentry_observe','motion')
    move=original['outbound']
    need(move[0]['positions']==observed and move[-1]['positions']==goal,'Original outbound solver endpoints differ')
    motion_samples('outbound','move_A',native_pieces(move))
    hold_begin=len(samples)
    terminal_q=goal
    if 'return' in original:
        back=original['return']
        need(back[0]['positions']==goal and back[-1]['positions']==stages['second_goal_rad'],'Frozen A to B solver endpoints differ')
        stationary(goal,protocol['boundary_observe_s'],'boundary_hold','hold_A')
        motion_samples('return','move_B',native_pieces(back))
        terminal_q=stages['second_goal_rad']
    terminal=len(samples)
    stationary(terminal_q,protocol['terminal_hold_s'],'terminal_hold','hold_B')
    write_sample('hold_B',terminal_q,zero,zero)
    end=len(samples)-1
    need(0<transition<hold_begin<=terminal<end<=protocol['steps_ceiling'],'New schedule size out of bounded scope')
    matrix=np.asarray([r['arm_position_rad'] for r in samples])
    # Direct comparison also protects decimal conversion at the bridge endpoint.
    need(matrix[0].tobytes()==np.asarray(old).tobytes() and
         matrix[transition].tobytes()==np.asarray(observed).tobytes(),'Reference continuity lost at handoff')
    need(np.all(abs(np.diff(matrix,axis=0))/DT<=velocity+1e-8) and
         np.all(abs(np.diff(matrix,n=2,axis=0))/DT**2<=acceleration+1e-6),'2 ms reference finite difference bound exceeded')
    return dict(schema=1,source_group_id=source['source_group_id'],continuation_of=source["run_id"],
        dt_s=DT,steps=end,source_step=source["source_step"],source_time_s=source['simulation_time_s'],samples=samples,joint_names=NAMES,
        fixed_finger_ctrl_m=source['ctrl'][6:],duration_s=end*DT,
        limits=dict(arm_velocity_rad_s=velocity.tolist(),arm_acceleration_rad_s2=acceleration.tolist()),
        checkpoints=dict(transition_end=transition,motion_mid=(transition+terminal)//2,end=end),
        phase_boundaries=dict(initial_observe_end=components['initial_observe']['end_exclusive_step'],
                              transition_end=transition,motion_end=terminal,terminal_hold_begin=terminal,end=end),
        trajectory_segments=intervals,stage_intervals=components,
        endpoint_derivatives='zero dq and ddq at bridge and each waypoint-sequence endpoint',
        native_retiming_untouched_archive='native_trajectory.json')


