"""Recalculate descriptive dynamic error statistics from the protected source exports.

Run within this research directory. No simulator, ROS, controller or predictor imports.
"""
from pathlib import Path
import csv
import hashlib
import json
from collections import Counter, defaultdict

import numpy as np

VERSION = Path(__file__).resolve().parents[1]
RAW = VERSION / 'raw_index'
ARM = VERSION / 'tracking_error'
FINGER = VERSION / 'finger_error'
EXTRA = []
SOURCE_HASHES = {}
MANIFESTS = {}
SOURCE_SEALS = {}
TRIALS = ('OBSPOSE03', 'CONTACT_COOBS', 'M3_ONLINE', 'M3_INDEP', 'M3_REAPPEAR', 'CONTROL_HANDOFF', 'G0', 'G1', 'G2', 'G3', 'G4', 'OBSPOSE03_SETTLE', 'M3_INDEP_SETTLE', 'M3_REAPPEAR_SETTLE')
OUTCOMES = dict(OBSPOSE03='guard at unexpected Link8–carton contact', CONTROL_HANDOFF='completed short static hold', G0='completed shadow closure', G1='preventive contact-free stop', G2='R0 contact stop', G3='R0 contact stop under delayed delivery', G4='preventive expired-tactile stop', M3_REAPPEAR='full loss, re-entry, unilateral contact stop', CONTACT_COOBS='unilateral contact stop', M3_INDEP='unilateral contact stop', M3_ONLINE='unilateral contact stop')


def sha(path):
    if path not in SOURCE_HASHES:
        h = hashlib.sha256()
        with path.open('rb') as f:
            for block in iter(lambda: f.read(2**20), b''):
                h.update(block)
        SOURCE_HASHES[path] = h.hexdigest()
    return SOURCE_HASHES[path]


def parent_seal(root):
    if root not in MANIFESTS:
        MANIFESTS[root] = dict((line.split('  ', 1)[1], line.split('  ', 1)[0]) for line in (root / 'SHA256SUMS').read_text().splitlines() if '  ' in line)
    return MANIFESTS[root]


def verify(root, path):
    digest = sha(path)
    assert parent_seal(root)[str(path.relative_to(root))] == digest, path
    SOURCE_SEALS[str(path)] = dict(actual_sha256=digest, parent=str(root / 'SHA256SUMS'), parent_manifest_sha256=sha(root / 'SHA256SUMS'), size=path.stat().st_size)
    return digest


def extra(prefix, rel, role):
    roots = list(VERSION.parent.glob(prefix + '_*'))
    assert len(roots) == 1, roots
    p = roots[0] / rel
    digest = verify(roots[0], p)
    EXTRA.append(dict(version=roots[0].name, relative_path=rel, sha256=digest, purpose=role, new_physical_groups=0))
    return p


def table(path, rows):
    if not rows:
        return
    with path.open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def jfile(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf8')


def readrows(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def summary(x):
    x = x[np.isfinite(x)]
    if not len(x):
        return dict(n=0, signed_min=None, signed_max=None, max_abs=None, rms=None, abs_p95=None, abs_p99=None)
    absx = np.abs(x)
    p95,p99 = np.percentile(absx, [95,99])
    return dict(n=len(x), signed_min=float(np.min(x)), signed_max=float(np.max(x)), max_abs=float(absx.max()), rms=float(np.sqrt(np.mean(x*x))), abs_p95=float(p95), abs_p99=float(p99))


def corr(x, y):
    valid = np.isfinite(x) & np.isfinite(y)
    x, y = x[valid], y[valid]
    if len(x) < 2 or np.ptp(x) == 0 or np.ptp(y) == 0:
        return None
    x = x - x.mean()
    y = y - y.mean()
    return float(np.dot(x,y) / np.sqrt(np.dot(x,x) * np.dot(y,y)))


def verify_aliases():
    with np.load(RAW / 'M3_ONLINE.npz') as on, np.load(RAW / 'CONTACT_COOBS.npz') as co:
        keys = ('q_actual','v_actual','ctrl','e8','actuator_force','sim_time_s','source_step','phase','left_contact_force_n','right_contact_force_n')
        equivalent = {k: bool(np.array_equal(on[k],co[k])) for k in keys}
        assert all(equivalent.values())
        assert not np.array_equal(on['monotonic_ns'], co['monotonic_ns'])
        return dict(shared='CONTACT_COOBS/M3_ONLINE', n=len(on['e8']), source_group=str(on['source_group_id']), exact_field_equal=equivalent, same_wall_clock_vector=False)


def derived_inputs():
    track = extra('SIM-VT-OBSPOSE-03-TRACK-DIAG-01','tracking/joint_feedback.npz','derived view of OBSPOSE03 including reset row')
    gravity = extra('SIM-VT-OBSPOSE-03-TRACK-DIAG-01','tracking/model_force_balance.csv','model-derived gravity separated from velocity bias in the predecessor')
    box = extra('SIM-VT-ROBUST-02','error_sets/sets.npz','frozen six-axis certificate box and synchronous samples')
    for key, desc in [('SIM-VT-ROBUST-03','static source audit at P1'),('SIM-VT-ROBUST-04','static restoration attempt'),('SIM-VT-ROBUST-03A','static read-only semantics'),('SIM-VT-ROBUST-04A','full static restoration and static geometry')]:
        base=next(VERSION.parent.glob(key+'_*'))
        # Older audits use different names for their signed decision.
        candidates = ['results/decision.json','results/acceptance.json','results/decision_record.json','results/summary.json']
        rel = next((s for s in candidates if (base/s).is_file()), None)
        if rel is None:
            rel=str(next(p for p in sorted((base/'reports').glob('*.md')) if ('总报告' in p.name or '综合' in p.name)).relative_to(base))
        extra(key,rel,desc)
    reo=extra('SIM-VT-M3-REAPPEAR-01','results/s0_s7_stage_matrix.csv','exposure-stage evidence; does not add motion samples')
    grip=extra('SIM-E04-B-GRIP-01','reports/SIM-E04-B-GRIP-01_夹指停止与保持结果.md','trial modes and original qualification')
    with np.load(RAW/'OBSPOSE03.npz') as a, np.load(track) as b, np.load(box) as c:
        for i,j in [('e8','error'),('q_actual','q_native'),('ctrl','ctrl'),('v_actual','qvel'),('source_step','source_step')]:
            assert np.array_equal(a[i], b[j][1:])
        assert np.array_equal(a['e8'][:,:6], c['e6'])
        bounds = np.stack([c['lo'],c['hi']])
        assert np.array_equal(bounds, np.stack([c['e6'].min(0),c['e6'].max(0)]))
        box_info=dict(lo_rad=bounds[0].tolist(),hi_rad=bounds[1].tolist(), rows=len(c['e6']), corners=len(c['corners']), single=len(c['single']), simultaneous_sample_count=len(c['sampled']), full_error_source='OBSPOSE03', provenance=EXTRA[2])
    jfile(ARM / 'predecessor_box_binding.json', box_info)
    return gravity, bounds, reo


def analyse():
    alias = verify_aliases()
    gravity, bounds, visual_ref = derived_inputs()
    index=[]; coverage=[]; arm_stats=[]; rate_stats=[]; strips=[]; finger_stats=[]; coupling=[]; finger_seg=[]; force_assoc=[]; extrema=[]; outside=[]; traces=[]; stop_snips=[]; sensor=[]
    for tag in TRIALS:
        m=json.loads((RAW/(tag+'.json')).read_text())
        p=RAW/(tag+'.npz')
        assert sha(p)==m['raw_sha256'], p
        for src, info in m['source_files'].items():
            actual = verify(VERSION.parent/m['version'], Path(src))
            assert info['actual_sha256']==actual==info['expected_sha256']
        with np.load(p) as data:
            a={k:data[k] for k in data.files}
        e=a['e8']; n=len(e); group=m['group']; phases=a['phase']
        assert np.array_equal(e,a['q_actual']-a['ctrl'])
        assert np.all(np.diff(a['source_step'])==1) and np.all(a['validity'])
        identity=dict(series=tag, source_group_id=group, physical_groups=1)
        row=dict(**identity, initialization_id=m['init'], rollout_id=m['trial'], kind=m['kind'], model_sha256=m['source_model'], n=n, original_rows=m['raw_records'], reset_rows_excluded=m['reset_rows'], first_step=int(a['source_step'][0]), last_step=int(a['source_step'][-1]), start_sim_s=float(a['sim_time_s'][0]), end_sim_s=float(a['sim_time_s'][-1]), first_monotonic_ns=int(a['monotonic_ns'][0]), last_monotonic_ns=int(a['monotonic_ns'][-1]), wall_nonmonotonic=m['wall_nonmonotonic_count'], recorded_ref_index_rows=m['recorded_ref_index_rows'], recorded_full_clearance_rows=m['recorded_full_clearance_rows'], condition=OUTCOMES.get(tag,'preparatory settling'), state_alias='CONTACT_COOBS' if tag=='M3_ONLINE' else '', raw_file=str(p.relative_to(VERSION)), sha256=sha(p), metadata_sha256=sha(RAW/(tag+'.json')), source_version=m['version'])
        index.append(row)
        for k in a:
            if a[k].ndim==0: continue
            if k in ('stop_request','stop_received','reference_frozen','motion_stopped','reference_index'):
                valid=a[k]>=0
            elif a[k].dtype.kind in 'fiub':
                valid=np.isfinite(a[k])
                if valid.ndim==2: valid=valid.all(1)
            else:
                valid=np.ones(len(a[k]), bool)
            coverage.append(dict(**identity,field=k,known_rows=int(np.sum(valid)),total=n,shape=str(a[k].shape),dtype=str(a[k].dtype)))
        closure=e[:,7]-e[:,6]
        common=(e[:,6]+e[:,7])/2
        leftf=a['left_contact_force_n']; rightf=a['right_contact_force_n']
        np.savez_compressed(FINGER/(tag+'.npz'),source_group_id=group, trial_id=m['trial'], source_step=a['source_step'], simulation_time_s=a['sim_time_s'],monotonic_ns=a['monotonic_ns'],reference_m=a['ctrl'][:,6:],actual_m=a['q_actual'][:,6:],error_m=e[:,6:],velocity_m_s=a['v_actual'][:,6:],common_m=common,half_gap_error_m=closure/2,opening_coordinate_error_m=closure,normal_force_N=np.column_stack([leftf,rightf]),phase=a['phase'])
        sets={'ALL':np.ones(n,bool)}
        sets.update({str(phase):phases==phase for phase in dict.fromkeys(phases)})
        for name,mask in sets.items():
            head=dict(**identity, phase=name)
            for j in range(6):
                jr=dict(**head,joint='J'+str(j+1))
                for key, unit in [('e8','rad'),('v_error','rad/s'),('a_error','rad/s2')]:
                    x=a[key][mask,j]
                    arm_stats.append(dict(**jr, metric=key, unit=unit, **summary(x)))
                err=e[mask,j]
                for key,unit in [('v_ref','rad/s'),('a_ref','rad/s2')]:
                    x=a[key][mask,j]
                    valid=np.isfinite(x)
                    rate_stats.append(dict(**jr,predictor=key,unit=unit,n=int(valid.sum()),corr_signed=float_or_empty(corr(x,err)),corr_magnitudes=float_or_empty(corr(abs(x),abs(err)))))
                    if name=='ALL' and valid.any():
                        z=np.abs(x[valid]); ab=np.abs(err[valid]); br=np.unique(np.quantile(z,[0,.25,.5,.75,1]))
                        ids=np.searchsorted(br[1:-1],z,side='right')
                        for k in np.unique(ids):
                            sl=ids==k
                            strips.append(dict(**jr,predictor=key, bin=int(k), sample_abs_rate_min=float(z[sl].min()),sample_abs_rate_max=float(z[sl].max()),mean_abs_error_rad=float(ab[sl].mean()),abs_error_p95_rad=float(np.percentile(ab[sl],95)),n=int(sl.sum())))
            for key,v,unit in [('left_error',e[:,6],'m'),('right_error',e[:,7],'m'),('common',common,'m'),('half_difference',closure/2,'m'),('opening_coord_error',closure,'m'),('left_velocity',a['v_actual'][:,6],'m/s'),('right_velocity',a['v_actual'][:,7],'m/s')]:
                finger_stats.append(dict(**head,metric=key,unit=unit,**summary(v[mask])))
            coupling.append(dict(**head,n=int(mask.sum()),corr_errors=float_or_empty(corr(e[mask,6],e[mask,7])),corr_velocity=float_or_empty(corr(a['v_actual'][mask,6],a['v_actual'][mask,7]))))
            for side,j,force in [('left',6,leftf),('right',7,rightf)]:
                use=mask & (force>0)
                force_assoc.append(dict(**head,side=side,positive_normal_force_rows=int(use.sum()),zero_force_rows=int(np.count_nonzero(mask & (force==0))), min_positive_N=float(force[use].min()) if use.any() else None, max_positive_N=float(force[use].max()) if use.any() else None, mean_abs_e_force_positive_m=float(np.mean(abs(e[use,j]))) if use.any() else None, mean_abs_e_force_zero_m=float(np.mean(abs(e[mask & (force==0),j]))) if (mask & (force==0)).any() else None,corr_positive_only_force_vs_signed_e=corr(force[use],e[use,j]),corr_positive_only_force_vs_abs_e=corr(force[use],abs(e[use,j]))))
        for i in range(8):
            for mode,fn in [('min',np.argmin),('max',np.argmax)]:
                k=int(fn(e[:,i]))
                extrema.append(dict(**identity,axis=i+1, extremum=mode, value=float(e[k,i]), unit='rad' if i<6 else 'm', source_step=int(a['source_step'][k]),sim_s=float(a['sim_time_s'][k]),phase=str(phases[k]),sync_e8=json.dumps(e[k].tolist(),separators=(',',':'))))
        armoutside=((e[:,:6]<bounds[0]) | (e[:,:6]>bounds[1]))
        outside.append(dict(**identity,rows=n,any_axis_outside_registered_box=int(armoutside.any(1).sum()),**{'J'+str(i+1):int(armoutside[:,i].sum()) for i in range(6)}))
        change=np.flatnonzero(np.r_[True,phases[1:]!=phases[:-1]])
        for start,end in zip(change,np.r_[change[1:],n]):
            fp=a['q_actual'][start:end,6:];ref=a['ctrl'][start:end,6:]; take=fp-fp[0]
            finger_seg.append(dict(**identity,phase=str(phases[start]),first_step=int(a['source_step'][start]),last_step=int(a['source_step'][end-1]),rows=int(end-start),ref_constant=bool(np.all(ref==ref[0])), left_end_minus_start_m=float(take[-1,0]),right_end_minus_start_m=float(take[-1,1]), left_max_abs_from_start_m=float(abs(take[:,0]).max()),right_max_abs_from_start_m=float(abs(take[:,1]).max()), opening_coordinate_max_abs_from_start_m=float(abs(take[:,1]-take[:,0]).max())))
        event_steps={int(a['source_step'][0]),int(a['source_step'][-1])}
        for ev in m['events']:
            if ev['event'] in ('request_origin','stop_request_origin','hold_reference_written','physical_stop_confirmed','hold_window_ended','stopped_observation_terminal'):
                event_steps.add(ev['source_step'])
        for k in sorted(set(np.arange(0,n, max(1,n//300)).tolist()) | {int(np.searchsorted(a['source_step'],s)) for s in event_steps}):
            traces.append(dict(**identity,source_step=int(a['source_step'][k]),sim_s=float(a['sim_time_s'][k]),phase=str(phases[k]),**{'e'+str(i+1):float(e[k,i]) for i in range(8)}))
        target_stops=[ev['source_step'] for ev in m['events'] if ev['event'] in ('request_origin','stop_request_origin')]
        if tag=='OBSPOSE03':
            target_stops=[int(a['source_step'][-1])]
        if target_stops:
            anchor=target_stops[0];sel=a['source_step']>=anchor-50
            np.savez_compressed(ARM/(tag+'_stop.npz'),source_group_id=group,trial_id=m['trial'],relative_step=a['source_step'][sel]-anchor,source_step=a['source_step'][sel],e8=e[sel],ctrl=a['ctrl'][sel],actual=a['q_actual'][sel],velocity=a['v_actual'][sel],phase=phases[sel],reference_event='guard_terminal' if tag=='OBSPOSE03' else 'archived_gripper_request')
            stop_snips.append(dict(**identity,anchor_step=anchor,observed_pre_rows=int(np.count_nonzero(sel & (a['source_step']<anchor))),observed_post_rows=int(np.count_nonzero(a['source_step']>anchor)),reason='guard_terminal' if tag=='OBSPOSE03' else 'archived_gripper_request'))
    table(RAW/'trajectory_index.csv', index)
    table(RAW/'field_coverage.csv',coverage)
    table(RAW/'extra_derived_sources.csv',EXTRA)
    table(RAW/'reappearance_exposure_phases.csv',[r for r in readrows(visual_ref) if r['method']=='V1'])
    table(ARM/'joint_phase_stats.csv',arm_stats)
    table(ARM/'rate_associations.csv',rate_stats)
    table(ARM/'rate_bins.csv',strips)
    table(ARM/'witnesses.csv',extrema)
    table(ARM/'original_box_exceedance.csv',outside)
    table(ARM/'time_series_for_figures.csv',traces)
    table(ARM/'stop_window_index.csv',stop_snips)
    table(FINGER/'finger_phase_stats.csv',finger_stats)
    table(FINGER/'coordination.csv',coupling)
    table(FINGER/'phase_drift.csv',finger_seg)
    table(FINGER/'contact_force_associations.csv',force_assoc)
    with np.load(RAW/'OBSPOSE03.npz') as fb:
        lookup=dict(zip(fb['local_step'],fb['e8']))
        rows=[r for r in readrows(gravity) if int(r['step']) in lookup]
        for r in rows:
            assert float(r['error_rad'])==lookup[int(r['step'])][int(r['joint'])-1]
    load=[]
    for k in range(1,7):
        rr=[r for r in rows if int(r['joint'])==k]
        g=np.array([float(r['gravity_Nm']) for r in rr]);err=np.array([float(r['error_rad']) for r in rr]);ratio=np.array([float(r['error_from_gravity_rad']) for r in rr])
        load.append(dict(series='OBSPOSE03', physical_groups=1, joint='J'+str(k), n=len(rr),signed_gravity_min_Nm=float(g.min()),signed_gravity_max_Nm=float(g.max()), corr_load_vs_signed_e=corr(g,err),corr_abs_load_vs_abs_e=corr(abs(g),abs(err)),gravity_over_kp_signed_mean_rad=float(ratio.mean()),terminal_load_Nm=float(g[-1]),terminal_gravity_error_rad=float(ratio[-1]),terminal_actual_error_rad=float(err[-1])))
    table(ARM/'gravity_association.csv',load)
    table(RAW/'source_verification.csv',[dict(path=k,**v) for k,v in SOURCE_SEALS.items()])
    grps={r['source_group_id'] for r in index}
    summary_out=dict(records=len(index),formal_or_component=sum(not r['series'].endswith('SETTLE') for r in index),preparatory=3,archived_integrated_rows=sum(r['n'] for r in index),formal_rows=sum(r['n'] for r in index if not r['series'].endswith('SETTLE')), source_lineages=len(grps),carton_source_lineages=sum(not g.startswith('r27') for g in grps), named_fresh_carton_initializations=3, same_feedback_series=alias,verified_parent_files=len(SOURCE_SEALS), new_physics_steps=0, gravity_archive_unique_integrated_steps=len(rows)//6)
    jfile(RAW/'history_summary.json',summary_out)
    empirical={}
    for label,subset in [('carton_formal',[r for r in index if not r['series'].startswith('G') and not r['series'].endswith('SETTLE')]),('r27_shared',[r for r in index if r['series'].startswith('G')]),('preparatory',[r for r in index if r['series'].endswith('SETTLE')])]:
        selection={s['series'] for s in subset}
        lo=[];hi=[]
        for i in range(6):
            points=[r['value'] for r in extrema if r['series'] in selection and r['axis']==i+1]
            lo.append(min(points)); hi.append(max(points))
        empirical[label]=dict(source_groups=sorted({r['source_group_id'] for r in subset}),series=sorted(selection),unit='rad',signed_min=lo,signed_max=hi,description='componentwise empirical bounding box; joint vertices not observed synchronously; not a revised certificate domain')
    jfile(ARM/'empirical_boxes.json',empirical)
    return summary_out


def float_or_empty(value):
    return value


if __name__=='__main__':
    print(json.dumps(analyse(), ensure_ascii=False))
