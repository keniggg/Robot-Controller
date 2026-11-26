"""Verify the parent hash ledger and reproduce all geometric quantities from the actual trace."""
import csv
import hashlib
import json
import sys
from pathlib import Path

D = Path(__file__).resolve().parents[1]
P = D.parent / 'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240'
R = D.parent / 'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
I = D.parent / 'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526'
Y = D.parent / 'SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910'

def read(path):
    return json.loads(path.read_bytes())

def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''): h.update(b)
    return h.hexdigest()

def save(name, data):
    with (D/name).open('x',encoding='utf-8') as f:
        json.dump(data,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write('\n')

def table(name, rows):
    with (D/name).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,rows[0].keys()); w.writeheader(); w.writerows(rows)

def recover():
    parents={
        P:['results/geometric_settled_readback.json','raw/independent_settled/trajectory.jsonl',
           'raw/independent_settled/physically_settled_initial_state.json','configs/geometric_match_protocol.json',
           'plans/geometric_selected_pair.json','reports/观察构型冻结协议.md','reports/近接触构型的投影上界.md',
           'audit/init/independent_camera_settled/observed_start.json','results/geometric_source_evidence.json',
           'source_snapshot/geometric_pair.py','source_snapshot/projection_bound.py','results/f1391_conditional_bound.json'],
        Y:['experiment_manifest.json','detector_stage_audit.csv'],
        I:['experiment_manifest.json'],
        R:['experiment_manifest.json','models/frozen_scene/model.xml','source_snapshot/native/reappear_geometry.py',
           'models/research/observed_state_measured_camera_collision.urdf','models/research/alicia_original.srdf','configs/observation_vision.json']}
    rows=[]
    for parent, names in parents.items():
        index=parent/'SHA256SUMS'
        lookup={line.split('  ',1)[1].lstrip('./'):line.split('  ',1)[0] for line in index.read_text().splitlines() if '  ' in line}
        for n in names:
            f=parent/n
            observed=sha(f)
            assert observed==lookup[n],str(f)
            rows.append(dict(version=parent.name,path=n,sha256=observed,bytes=f.stat().st_size,index_sha256=sha(index)))
    table('audit/input_recovery.csv',rows)
    return rows

def geom_module():
    sys.path.insert(0,str(P/'source_snapshot'))
    import geometric_pair as g
    return g

def set_scene(g,row):
    g.d.qpos[6:8]=row['robot_qpos'][6:8]
    g.d.qpos[8:11]=row['target_pos_m']
    g.d.qpos[11:15]=row['target_quaternion_wxyz']
    g.mj.mj_forward(g.m,g.d)
    g.tar=g.d.xpos[g.pr.body].copy()
    g.vertices=g.np.vstack((g.pr.box@g.d.geom_xmat[g.pr.geom].reshape(3,3).T+g.d.geom_xpos[g.pr.geom],
                             g.pr.skin@g.d.xmat[g.pr.body].reshape(3,3).T+g.tar))

def poses(g,joints):
    return {name:g.physical(g.np.array(q,float)) for name,q in joints.items()}

def main():
    rows=recover()
    g=geom_module()
    import numpy as np
    from scipy.optimize import brentq
    trace=[json.loads(x) for x in (P/'raw/independent_settled/trajectory.jsonl').read_bytes().splitlines()]
    assert [r['step'] for r in trace]==list(range(129))
    assert [r['step'] for r in trace if r['stable_sample']]==list(range(28,129))
    old=read(P/'plans/geometric_selected_pair.json')
    end=read(P/'results/geometric_settled_readback.json')
    qs={k:old[k]['q_rad'] for k in ('A','B')}
    def check(row,frozen):
        set_scene(g,row); ab=poses(g,qs)
        for n in ab:
            for key in ('q_rad','fov_ratio','in_frame_area_px2','full_area_px2','full_projection_polygon_px','target_center_uv_px','camera_world_m',
                        'rotation_world_from_optical_cv','range_m','axial_m','target_to_camera_unit_world','width_px','height_px'):
                assert np.allclose(ab[n][key],frozen[n][key],rtol=2e-9,atol=2e-8),(n,key)
        measures=g.match(ab['A'],ab['B'])
        for key in ('orientation_deg','target_view_deg','equivalent_linear_scale_ratio','delta_center_u_px','delta_center_v_px'):
            assert abs(measures[key]-frozen['match'][key])<1e-8
        return dict(A=ab['A'],B=ab['B'],match=measures)
    nominal=check(trace[0],old)
    final=check(trace[-1],end)
    save('geometry/recovered_AB.json',dict(nominal=nominal,terminal=final,
         nominal_target=trace[0]['target_pos_m'],terminal_target=trace[-1]['target_pos_m'],
         source_trace=sha(P/'raw/independent_settled/trajectory.jsonl'),new_steps=0))
    f0=trace[-1]['target_pos_m'][2]
    def query(z):
        row={**trace[-1],'target_pos_m':[*trace[-1]['target_pos_m'][:2],z]}
        set_scene(g,row); return poses(g,qs)
    samples=[]
    zz=np.unique(np.r_[np.linspace(min(r['target_pos_m'][2] for r in trace)-.00005,
                                     max(r['target_pos_m'][2] for r in trace)+.00008,151),f0,trace[0]['target_pos_m'][2]])
    for z in zz:
        ab=query(z)
        samples.append(dict(target_z_mm=z*1000,**{role+'_'+k:ab[role][k] for role in ab for k in ('fov_ratio','in_frame_area_px2','full_area_px2')},
                            A_center_v_px=ab['A']['target_center_uv_px'][1],B_center_v_px=ab['B']['target_center_uv_px'][1]))
    table('geometry/height_sweep.csv',samples)
    def deriv(e):
        l,r=query(f0-e),query(f0+e)
        return {n:dict(pp_per_mm=(r[n]['fov_ratio']-l[n]['fov_ratio'])*100/(2000*e),
                       center_v_px_per_mm=(r[n]['target_center_uv_px'][1]-l[n]['target_center_uv_px'][1])/(2000*e)) for n in qs}
    z22=brentq(lambda z:query(z)['A']['fov_ratio']-.22,f0,trace[0]['target_pos_m'][2]+.00012,xtol=1e-14)
    hit=query(z22)['A']
    # Counterfactual world translation; no object command or state integration.
    set_scene(g,trace[-1]); e=g.np.array(qs['A'])
    def camera_shift(y):
        q=e.copy();q[4]+=y
        return g.physical(q)
    delta=brentq(lambda x:camera_shift(x)['fov_ratio']-.22,-.025,.025,xtol=1e-14)
    corr=camera_shift(delta)
    base=final['A']
    save('geometry/aux_far.json',dict(scope='secondary sensitivity check on prior far pair, fixed actual settled carton; no motion',
        original=base,corrected=corr,against_original_B=g.match(corr,final['B']),delta_joint_5_rad=delta,
        camera_delta_world_mm=((np.array(corr['camera_world_m'])-base['camera_world_m'])*1000).tolist(),
        delta_center_uv_px=(np.array(corr['target_center_uv_px'])-base['target_center_uv_px']).tolist(),
        before_after=g.match(base,corr)))
    save('geometry/old_sensitivity.json',dict(terminal_height_m=f0,initial_height_m=trace[0]['target_pos_m'][2],
        observed_center_v_change_px=base['target_center_uv_px'][1]-nominal['A']['target_center_uv_px'][1],
        derivative_at_terminal=deriv(1e-6),symmetric_step_halved=deriv(5e-7),counterfactual_height_for_A22_m=z22,
        delta_world_z_for_A22_mm=(z22-f0)*1000,center_v_shift_px=hit['target_center_uv_px'][1]-base['target_center_uv_px'][1],
        actual_camera_motion_in_sensitivity_m=0,numeric_definition='continuous box+skin hull; image boundary at half pixels; no per-vertex rounding',
        camera_alternative_file='geometry/aux_far.json',fully_verified_input_files=len(rows)))
    print('P0 matched; sensitivity',deriv(1e-6),'z22',z22,'J5',delta)

if __name__=='__main__':
    main()
