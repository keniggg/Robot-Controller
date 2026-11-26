"""Reconcile every emitted state, verify fixed fingers, link contacts, subset identities and box coverage."""
from pathlib import Path
import csv,gzip,json,sys,hashlib
import numpy as np
D=Path(__file__).resolve().parents[1];run=D/'collision_analysis/endpoint_runs';T=D.parent/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
read=lambda p:json.loads(p.read_bytes())
def table(n,rows):
    with (D/'collision_analysis'/n).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,rows[0].keys());w.writeheader();w.writerows(rows)
def dump(p,obj):
    with p.open('x') as f:json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
def bounds(c,name):return c['minima'][name]['distance_m']*1000
def angle_grid(v):return '{:.4f}'.format(v) if v is not None else '—'
def core():
    assert read(run/'isolation_result.json')['passed']
    report=read(run/'all_summary.json');short=read(D/'candidate_poses/shortlist.json')
    with np.load(D/'error_sets/sets.npz',allow_pickle=False) as z:edata={k:z[k].copy() for k in z.files}
    common={};category=[];decomp=[];cases=[];dgrid=[];curve=[];coverage=[];directions=[]
    for n,a in report.items():
        history={};rep={};tot=0;F=run/n/'all_states.csv.gz'
        q0=np.asarray(a['nominal_q8']);assert (q0[6:]==[-.025,.025]).all()
        for x in csv.DictReader(gzip.open(F,'rt')):
            lab=x['category'];step=int(x['error_index']);e=np.array([float(x['e'+str(i)]) for i in range(1,7)])
            joints=np.array([float(x['q'+str(i)]) for i in range(1,9)])
            assert np.array_equal(joints,np.r_[q0[:6]+e,[-.025,.025]])
            vals=[float(x[k]) for k in ['world','self','Link7_table','Link8_table','Link7_carton','Link8_carton']]
            contacts=json.loads(x['contacts']);assert bool(contacts)==bool(int(x['collision']))
            if lab=='historical':
                assert np.array_equal(e,edata['e6'][step-1]) and int(x['source_step'])==int(edata['source_step'][step-1])
                history[step]=(vals,x['contacts'],x['within_joint_limits']);assert int(x['within_six_marginal_box'])
            elif lab=='registered25':
                assert step in history and history[step]==(vals,x['contacts'],x['within_joint_limits']);rep[step]=True
            if lab in ('J2_signed','J3_signed','J2J3_grid'):
                row=dict(candidate=n,category=lab,j2_error_rad=e[1],j3_error_rad=e[2],world_min_mm=vals[0]*1000,link7_table_mm=vals[2]*1000,
                    link8_table_mm=vals[3]*1000,link7_carton_mm=vals[4]*1000,link8_carton_mm=vals[5]*1000,collision=int(x['collision']),
                    is_actual_historical_vector=False,both_j2_j3_within_measured_ranges=int(x['J2J3_within_signed_intervals']))
                dgrid.append(row)
                if lab!='J2J3_grid':curve.append(row)
            tot+=1
        assert tot==a['total_query_rows'] and sorted(rep)==sorted(edata['sampled_steps'].tolist())
        for lab,c in a['category'].items():
            category.append(dict(candidate=n,error_set=lab,rows=c['rows'],valid=c['valid'],collisions=c['collision'],out_of_bounds=c['out_of_bounds'],
                worst_world_mm=bounds(c,'world'),worst_self_mm=bounds(c,'self'),**{k+'_mm':bounds(c,k) for k in ('Link7_table','Link8_table','Link7_carton','Link8_carton')},
                other_link_collision_pairs=json.dumps({k:v for k,v in c['contact_pair_counts'].items() if 'Link7/' not in k and 'Link8/' not in k}),
                all_contact_pair_counts=json.dumps(c['contact_pair_counts'])))
        C=a['category'];c=C['historical'];worst=c['minima']['world'];box=a['box']
        states=run/n/'continuous_cells.json'
        if states.exists():
            leaves=[v for v in read(states) if v['passed']];vol=np.prod(edata['hi']-edata['lo']);vsum=sum(np.prod(np.subtract(i['box_hi'],i['box_lo'])) for i in leaves)
            if box['positive_cover']:assert np.isclose(vsum/vol,1,rtol=1e-9)
            coverage.append(dict(candidate=n,native_nodes=box['visited_nodes'],leaves=len(leaves),covered_volume_fraction=float(vsum/vol),
                proven_positive=box['positive_cover'],min_world_mm=(box.get('minimum_proven_world_lower_m') or 0)*1000,
                min_self_mm=(box.get('minimum_proven_self_lower_m') or 0)*1000))
        poses=[short['original_A']]+short['candidates'];o=next(p for p in poses if p['name']==n)
        valid_j2=[row for row in curve if row['candidate']==n and row['category']=='J2_signed']
        valid_j3=[row for row in curve if row['candidate']==n and row['category']=='J3_signed']
        grid=[row for row in dgrid if row['candidate']==n and row['category']=='J2J3_grid']
        for field,ls in [('J2',valid_j2),('J3',valid_j3)]:
            ls.sort(key=lambda row:row[field.lower()+'_error_rad']);vals=np.array([row['world_min_mm'] for row in ls]);neg=[u for u in ls if u[field.lower()+'_error_rad']<0 and u['collision']]
            directions.append(dict(candidate=n,axis=field,negative_endpoint_mrad=1000*ls[0][field.lower()+'_error_rad'],positive_endpoint_mrad=1000*ls[-1][field.lower()+'_error_rad'],
               negative_world_mm=vals[0],zero_world_mm=vals[8],positive_world_mm=vals[-1],
               negative_collisions=sum(z['collision'] for z in ls[:8]),positive_collisions=sum(z['collision'] for z in ls[9:]),
               closest_to_zero_colliding_negative_mrad=1000*max(u[field.lower()+'_error_rad'] for u in neg) if neg else None,
               local_fd_world_mm_per_rad=float((vals[9]-vals[7])/(ls[9][field.lower()+'_error_rad']-ls[7][field.lower()+'_error_rad'])),
               real_positive_samples_in_archive=0))
        cases.append(dict(candidate=n,task_fov_percent=100*o['optics']['fov_ratio'],nominal_world_mm=bounds(C['nominal'],'world'),
            historical_collision_rows=c['collision'],historical_valid_rows=c['valid'],historical_world_mm=1000*worst['distance_m'],
            historical_worst_error_step=worst['error_index'],historical_worst_pair=worst['world_pair'],
            sampled25_collisions=C['registered25']['collision'],single12_collisions=C['single']['collision'],corners64_collisions=C['corners']['collision'],
            j2j3_diagnostic_grid_collisions=sum(k['collision'] for k in grid),box_status=box['status'],box_proven_world_mm=1000*box['minimum_proven_world_lower_m'] if box.get('minimum_proven_world_lower_m') is not None else None,
            box_proven_self_mm=1000*box['minimum_proven_self_lower_m'] if box.get('minimum_proven_self_lower_m') is not None else None,
            first_counterexample=box.get('witness',{}).get('error_index')))
        common[n]=dict(rows_checked=tot,independent_physical_sources=1,duplicate25=25,all_q8_bit_exact=True,file_sha256=hashlib.sha256(F.read_bytes()).hexdigest())
    table('endpoint_status.csv',cases);table('endpoint_categories.csv',category);table('endpoint_J2J3_grid.csv',dgrid)
    table('endpoint_directionality.csv',directions)
    if coverage:table('endpoint_proven_boxes.csv',coverage)
    dump(D/'collision_analysis/endpoint_readback.json',dict(by_endpoint=common,zero_new_motion=True,source_digest=hashlib.sha256((D/'error_sets/sets.npz').read_bytes()).hexdigest()))
if __name__=='__main__':core()

