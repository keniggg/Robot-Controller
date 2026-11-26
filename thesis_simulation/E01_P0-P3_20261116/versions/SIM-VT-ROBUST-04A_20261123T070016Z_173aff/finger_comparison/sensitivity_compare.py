"""Reconcile independently calculated mesh distances with 04A's emitted static receipts."""
from pathlib import Path
import sys,csv,gzip,json
import numpy as np
D=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(D/'source_snapshot'))
from identity_check import A,O,hashf,read,rows,save,table
def main():
    out=Path(sys.argv[1]) if len(sys.argv)>1 else D/'finger_comparison'
    geometry={(e['station'],e['scenario'],e['pair']):e for e in rows(out/'sensitivity_mesh_geometry.csv')}
    ident=read(D/'certificate_binding/identity.json')
    root=D/'source_fcl/isolated'
    endpoints={x['name']:np.asarray(x['q8']) for x in ident['endpoint_records']}
    obs=read(O/'audit/init/independent_camera_settled/observed_start.json');qsource=np.array(obs['qpos'][:8])
    filemap={};comparison=[]
    for key in ('source_actual','A_N','A_S','W_N','W_S','B_N','B_S'):
        f=root/(key+'_receipt.json')
        r=read(f);filemap[str(f)]=hashf(f);assert r['status']=='PASS' and r['exact_q8_readback'] and not r['collision'] and r['bounds']
        fp=root/r['pair_evidence_filename'];assert hashf(fp)==r['pair_evidence_sha256'];filemap[str(fp)]=hashf(fp)
        p=r['request']['pose']; sc='N' if r['request']['condition']=='N' else '++'
        expected=qsource.copy() if p=='source' else endpoints[p].copy()
        if sc=='++':expected[6:]=qsource[6:]
        assert np.array_equal(r['readback'],expected) and np.array_equal(r['request']['q8'],expected)
        names={'table':'carton_work_support','mount':'observed_support','carton':'diagnostic_target'}
        for field in ('Link7_table','Link7_carton','Link7_mount','Link8_table','Link8_carton','Link8_mount'):
            link,body=field.split('_');pair=next(j for j in rows(fp) if {j['body_a'],j['body_b']}=={link,names[body]})
            nat=float(pair['named_pair_distance_m']);assert nat==r['named_distance_m'][field]
            original=r['request']['q8'];g=geometry[(p,sc,field)]
            mesh=float(g['changed_mesh_box_mm']);comparison.append(dict(query=key,station=p,scenario=sc,field=field,
                       q8=json.dumps(original,separators=(',',':')),native_pair_mm=nat*1000,
                       mesh_geometry_mm=mesh,mesh_minus_native_um=(mesh-nat*1000)*1000,native_receipt_sha256=filemap[str(f)],
                       native_pair_sha256=filemap[str(fp)]))
    assert len(comparison)==42
    table(out/'sensitivity_04a_native_crosscheck.csv',comparison)
    # Purely observational signed joint-coordinate modes; these samples belong to the
    # aborted older trajectory, not to method B. Recompute directly from physical log.
    raw=O/'raw/physics/formal_001/physics_trace.jsonl'
    source=next(x for x in rows(D/'certificate_binding/identity_files.csv') if x['path']==str(raw))
    assert source['sha256']==hashf(raw);filemap[str(raw)]=source['sha256']
    e=[];stamps=[]
    with raw.open() as f:
        for row in f:
            r=json.loads(row)
            if r['step']==0:continue
            assert r['source_step']==r['step']+128
            e.append(np.asarray(r['qpos'][6:8])-r['ctrl'][-2:]);stamps.append((r['step'],r['source_step'],r['simulated_seconds']))
    e=np.asarray(e)*1e6
    fields={'left':e[:,0],'right':e[:,1],'common_coordinate':.5*(e[:,0]+e[:,1]),'differential_coordinate':.5*(e[:,1]-e[:,0])}
    stats=[]
    for k,x in fields.items():
        ix=int(np.argmax(abs(x)));stats.append(dict(coordinate=k,n=len(x),minimum_um=float(x.min()),maximum_um=float(x.max()),median_um=float(np.median(x)),
            p95_abs_um=float(np.percentile(abs(x),95)),largest_abs_um=abs(x[ix]),worst_local_step=stamps[ix][0],
            worst_source_step=stamps[ix][1],worst_simulation_s=stamps[ix][2]))
    table(out/'sensitivity_historical_modes.csv',stats)
    corr=float(np.corrcoef(e.T)[0,1]);sgn=np.sign(e);sg={}
    for i,l in ((-1,'-'),(0,'0'),(1,'+')):
        for j,r in ((-1,'-'),(0,'0'),(1,'+')):sg[l+r]=int(np.sum((sgn[:,0]==i)&(sgn[:,1]==j)))
    save(out/'sensitivity_04a_crosscheck.json',{'matched_actual_current_static_states':7,'matched_physical_source_groups':1,
        'tested_pairs_per_state':6,'pair_comparisons':len(comparison),'max_abs_mesh_minus_native_um':max(abs(x['mesh_minus_native_um']) for x in comparison),
        'old_physics_sign_patterns':sg,'old_physics_left_right_pearson':corr,'old_physics_mode_stats_um':stats,
        'boundaries':'signed coordinates in prismatic joints; common and differential describe those archived offsets only; N/S static queries known to this reader: 7; no added queries',
        'sha256':filemap,'this_script_native_queries':0,'this_script_physics_calls':0})
    print(len(comparison),max(abs(x['mesh_minus_native_um']) for x in comparison),corr,sg)
if __name__=='__main__':main()
