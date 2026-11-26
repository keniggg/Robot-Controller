"""Independent numerical readback of the microinterval finish, the fixed source identities, and empirical-only decision."""
import json,gzip,numpy as np
from recover import D,jsonread,dump,sha
def main():
    C=D/'collision_analysis';K='SMALL_CORRECTION';home=C/('path_substep_'+K)
    info=jsonread(home/'final_empirical.json');assert jsonread(home/'isolation_result.json')['passed'] and info['empirical_complete_continuous_pass'] and not info['raw_proven_collision_witness']
    actual=np.load(D/'error_sets/sets.npz')['e6']
    seg=next(x for x in jsonread(D/'plans'/('path_'+K)/'segments.json') if x['phase']=='move_B')
    a=np.array(seg['from_q']);b=np.array(seg['to_q'])
    def nominal(i):
        u=(i-seg['begin_index'])/seg['count'];return a+(b-a)*(u**3*(10+u*(-15+6*u)))[:,None]
    rad=np.array(jsonread(C/('path_robust_'+K)/'summary.json')['joint_radius_m'])
    with np.load(home/'subdivision_02.npz',allow_pickle=False) as z:
        fr=z['ref_fraction'];half=z['half_interval_surface_motion_m'];src=z['historical_local_step'];vals=z['field_values_m']
        assert len(fr)==3386 and np.allclose(nominal(fr)+actual[src-1],z['q8'][:,:6],atol=2.e-14,rtol=0)
        assert np.all(z['q8'][:,6:]==[-.025,.025]) and np.all(half>=0)
        calc=np.maximum(abs(nominal(fr-.25)-nominal(fr))@rad,abs(nominal(fr+.25)-nominal(fr))@rad)
        assert np.allclose(calc,half,atol=2.e-15,rtol=0)
        low=vals-half[:,None]*np.array([1,2,1,1,1,1])-1e-8;low[:,2:]=np.maximum(low[:,2:],low[:,:1]);assert np.allclose(low,z['continuous_lower_m'],atol=1e-16,rtol=0)
        assert (low[:,:2]>0).all()
    records=[json.loads(s) for s in gzip.open(home/'solved_residual_cells.jsonl.gz','rt')]
    assert len(records)==1693==len(set((r['ref'],r['actual_source_step']) for r in records))
    with np.load(home/'substep_complete_empirical.npz',allow_pickle=False) as z:
        min_m=float(z['lower_m'][:,0].min());assert len(z['lower_m'])==36758 and z['unresolved'].sum()==0 and np.isclose(min_m,info['min_lower_m'][0],rtol=1e-12,atol=0)
    out=dict(status='PASS_FINITE_ARCHIVED_VECTORS_MODEL_CONDITIONAL',empirical_world_lower_m=min_m,world_lower_nm=min_m*1e9,uncertain_rows=0,interpolation_subqueries=3386,explicit_history_evaluated_at_bottleneck=22835,cartesian_combinations=36758*22835,direct_model_permission=False,safety_clearance_verified=False,native_fcl_numerical_reserve_m=1e-8,source=str((home/'final_empirical.json').relative_to(D)),source_sha256=sha(home/'final_empirical.json'),report_zh='全路径及半步间隔在本模型数值口径下得正下界 +%.3f nm，剩余未判定时刻为 0。该下界只适用于这批同步误差，不能作为可执行的安全余量。'%(min_m*1e9))
    dump(D/'results/empirical_path_decision.json',out);print(out['report_zh'])
if __name__=='__main__':main()
