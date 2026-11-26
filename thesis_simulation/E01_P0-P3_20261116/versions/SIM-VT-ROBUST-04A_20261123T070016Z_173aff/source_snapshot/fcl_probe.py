"""Bounded static RobotState inspection. No MuJoCo, worker, planner or control path."""
import copy,os,sys,traceback
from pathlib import Path
sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from fcl_inputs import *
from fcl_gate_and_rows import prepare_inputs
from fcl_pairs import enumeration
def same_scene(meta):
    old=read(ROLES['old_geometry_receipt'])['native_metadata']
    for key in ('mujoco_model_sha256','source_sha256','collision_acm_before','collision_acm_after','world_objects','moveit_version','fcl_version'):
        assert meta[key]==old[key],key
    assert meta['hardware_connected']=='false' and meta['ros_connections']=='0' and meta['diagnostic_only']=='true' and meta['planning_permission']=='false'
    assert meta['start_valid']=='true'
def receipt_for(req,row,meta,metadatafile):
    assert bits(req['q8'])==bits([float(x) for x in row['q8_readback']])
    contacts=row['contacts'] or []
    numeric={k:float(x) for k,x in row['pairs'].items()}
    return dict(status='PASS' if row['bounds']=='true' and row['collision']=='false' else 'BLOCKED',
        request=req,exact_q8_readback=True,readback=[float(x) for x in row['q8_readback']],bounds=row['bounds']=='true',
        collision=row['collision']=='true',contacts=contacts,named_distance_m=numeric,
        minimum_world=dict(m=float(row['world']),a=row['world_a'],b=row['world_b']),
        minimum_self=dict(m=float(row['self']),a=row['self_a'],b=row['self_b']),
        zero_new_fixture_contracts=True,native_metadata_sha256=sha(metadatafile),native_source=ref(D/'source_snapshot/fcl_native/native_measured'),
        restored_source=ref(D/'restored_state/restore_receipt.json'))
def save_rows(reqs,rows,meta,prefix,out):
    metafile=out/(prefix+'_metadata.json');dump(metafile,meta)
    dump(out/(prefix+'_raw_rows.json'),rows)
    same_scene(meta)
    receipts=[]
    for item,native in zip(reqs,rows):
        rec=receipt_for(item,native,meta,metafile)
        pairs=enumeration(meta,native)
        rname=item['id']+'_pairs.csv'
        with (out/rname).open('x') as fp:
            w=csv.DictWriter(fp,fieldnames=pairs[0]);w.writeheader();w.writerows(pairs)
        rec['pair_evidence_filename']=rname;rec['pair_evidence_sha256']=sha(out/rname)
        rec['possible_pairs']=len(pairs);rec['eligible_pairs']=sum(p['query_eligible'] for p in pairs);rec['individual_distances_returned']=sum(p['named_pair_distance_m'] is not None for p in pairs)
        rec['explicit_fcl_pair_distance_calls']=int(native['explicit_fcl_distance_calls'])
        rec['primary_contact_depth_pairs']=int(native['inherited_exact_penetration_pairs'])
        rec['unreported_nonpositive_pairs']=[p for p in native['direct_all_pairs'] if p.get('unreported_nonpositive_distance')=='true']
        rec['global_consistency_error_m']={s:abs(min(p['named_pair_distance_m'] for p in pairs if p['domain']==s and p['query_eligible'])-float(native[s])) for s in ('self','world')}
        if rec['unreported_nonpositive_pairs'] or max(rec['global_consistency_error_m'].values())>1e-8:
            rec['status']='BLOCKED_PAIR_CONSISTENCY'
        if item['id']=='source_actual':
            old=read(ROLES['old_geometry_receipt']);orig=old['native_result']
            assert native['q8_readback']==orig['q8_readback']
            assert all(native[k]==orig[k] for k in ['bounds','collision','world','self','world_a','world_b','self_a','self_b','contacts']) and all(native['pairs'][k]==v for k,v in orig['pairs'].items())
            rec['same_as_archived_source_fcl']=True;rec['direct_earlier_source']=ref(ROLES['old_geometry_receipt'])
        dump(out/(item['id']+'_receipt.json'),rec);receipts.append(rec)
    return receipts
def main():
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve();assert out.parent==D/'source_fcl' and os.environ['INTEGRATED_SANDBOX']=='1'
    dependencies=read(D/'source_fcl/frozen_inputs.json')
    for spec in dependencies.values():assert sha(Path(spec['path']))==spec['sha256']
    reqs=prepare_inputs(D/'restored_state/restore_receipt.json')
    dump(out/'actual_input_rows.json',reqs)
    sys.path.insert(0,str(R1/'scripts'))
    from fcl_survey import query
    # Stage P4 is inspected before any P5 request can reach FCL.
    n,meta=query([reqs[0]['q8']],detailed=True,receipt=True)
    p4=save_rows(reqs[:1],n,meta,'source',out)
    if p4[0]['status']!='PASS':
        dump(out/'query_summary.json',dict(P4='BLOCKED',P5='NOT_RUN',requested_rows=1,p4_rows=1,p5_rows=0));return
    n,m2=query([r['q8'] for r in reqs[1:]],detailed=True,receipt=True)
    p5=save_rows(reqs[1:],n,m2,'six_poses',out)
    dump(out/'query_summary.json',dict(P4='PASS',P5='PASS' if all(p['status']=='PASS' for p in p5) else 'BLOCKED',
        requested_rows=7,p4_rows=1,p5_rows=6,native_process_calls=2,extra_internal_known_start_validity_checks=int(meta['validity_checks'])+int(m2['validity_checks']),
        unique_submitted_rows=len({p['q8_sha256_le'] for p in reqs}),scene=meta['source_sha256'],checked_acm='exact frozen before/after matrices plus enumeration for all robot pairs',
        other_query_states=0,integrations=0,controller_writes=0,contract_issuance=0,hardware_connections=0))
if __name__=='__main__':main()

