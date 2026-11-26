"""One static FCL query on the archived measured starting state after P0 scene identity verification."""
import os,sys
from pathlib import Path
sys.dont_write_bytecode=True
D=Path(__file__).resolve().parents[1];sys.path.insert(0,str(D/'source_snapshot'))
from finger_checks import EVIDENCE,SOURCE,R1,FINAL_RESEARCH,SRDF,MJCF,bits,sha,read,dump,NAMES,slots
def main():
    assert os.environ.get('INTEGRATED_SANDBOX')=='1'
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve()
    assert out.parent==D/'native_fcl'
    path=D/'scene_identity/receipt.json';p0=read(path)
    assert p0['p0'] is True and p0['passed'] is True and p0['status']=='PASS'
    for k,p in [('active_mjcf_sha256',MJCF),('active_urdf_sha256',FINAL_RESEARCH),('active_srdf_sha256',SRDF),('settled_scene_source_sha256',SOURCE)]:assert p0[k]==sha(p),k
    for rec in read(D/'finger_audit/input_hashes.json').values():assert sha(Path(rec['path']))==rec['sha256']
    src=read(SOURCE);q8=src['qpos'][:8];assert bits(q8)==bits(slots(src['robot_named_qpos']))
    sys.path.insert(0,str(R1/'scripts'))
    from endpoint_native import query
    rows,meta=query([q8],detailed=True,receipt=True)
    assert len(rows)==1 and bits([float(v) for v in rows[0]['q8_readback']])==bits(q8)
    row=rows[0];old=read(EVIDENCE['actual_source_native_result'])
    assert row['bounds']==old['within_mechanical_bounds'] and (row['collision']=='true')==bool(old['endpoint_contacts'])
    compare={}
    for key in ['world','self']:
        gap=float(row[key])-float(old[key+'_min_m'])
        assert abs(gap)<1e-10 and {row[key+'_a'],row[key+'_b']}=={old[key+'_min_a'],old[key+'_min_b']}
        compare[key]=dict(current_native_m=float(row[key]),archived_native_m=float(old[key+'_min_m']),difference_m=gap,names=[row[key+'_a'],row[key+'_b']])
    dump(out/'source_only_actual_native.json',dict(scope='P1 archived source-state geometry only',p0_sha256=sha(path),source_sha256=sha(SOURCE),source_step=src['source_step'],
        source_sim_time_s=src['simulation_time_s'],order=NAMES,requested_q8=q8,all_eight_binary64_exact=True,native_result=row,native_metadata=meta,
        archived_comparison=compare,mujoco_state_restore_performed=False,new_native_source_state_rows=1,non_source_position_queries=0,ctrl_writes=0,integrations=0))
if __name__=='__main__':main()

