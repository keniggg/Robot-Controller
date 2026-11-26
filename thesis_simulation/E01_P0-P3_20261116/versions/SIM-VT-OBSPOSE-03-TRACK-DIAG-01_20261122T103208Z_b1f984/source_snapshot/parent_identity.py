"""Read the sealed trace and original code/configuration, preserving absolute upstream identities."""
import hashlib, json,csv
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parents[1]
P=D.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
def h(p):
    g=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):g.update(b)
    return g.hexdigest()
def read(p):return json.loads(p.read_bytes())
def main():
    sums=dict(line.split('  ',1)[::-1] for line in (P/'SHA256SUMS').read_text().splitlines())
    selected='''raw/physics/formal_001/physics_trace.jsonl results/formal_stage_feedback.csv results/final_two_feedback_rows.jsonl results/formal_stop_geometry.json plans/native_formal_reference.npz plans/native_formal_reference.json plans/fcl_actual_references/reference_coverage.json plans/native_reference_admission.json raw/independent_settled/trajectory.jsonl configs/formal_dynamics_scope.json source_snapshot/obspose_worker.py source_snapshot/obspose_physical_evidence.py source_snapshot/native_reference_packet.py source_snapshot/native_format_sections.py source_snapshot/native_pair_routes.py audit/worker_binding.json configs/native_reference_policy.json plans/manifest_formal_001.json configs/native_source_provenance.json results/formal_geometric_admission.json raw/physics/formal_001/trial_receipt.json audit/init/independent_camera_settled/observed_start.json raw/physics/formal_001/original_start_guard.json plans/fcl_frozen_AB/route_summary.json'''.split()
    rows=[]
    def record(p,sha,role):
        assert h(p)==sha,str(p)
        rows.append([role,str(p),p.stat().st_size,sha])
    for n in selected:record(P/n,sums[n],'OBSPOSE03 archive')
    provenance=read(P/'configs/native_source_provenance.json')
    for k in ('model','urdf','srdf','worker','original_mj_contact_guard'):
        e=provenance[k];record(Path(e['path']),e['sha256'],k)
    for e in provenance['mesh']:record(Path(e['path']),e['sha256'],'mesh')
    reg=read(P/'plans/manifest_formal_001.json')['canonical_source_sha256']
    for k,v in reg.items():
        if k.endswith(('/tools/mujoco_digital_twin_server.py','/simulation_validation/native_moveit.py','/research_control_handoff.py','/plan_quality_trajectory.py')):
            record(Path(k),v,'execution/planning source')
    ancestors=['SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7','SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526','SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9']
    for ancestor in ancestors:
        a=D.parent/ancestor; items=dict(line.split('  ',1)[::-1] for line in (a/'SHA256SUMS').read_text().splitlines() if '  ' in line)
        n=next(x for x in items if x.startswith('reports/') and '总报告' in x)
        record(a/n,items[n],'upstream context only')
    k=0;wall=-1;contact=[];source_group=set();hdr=[]
    with np.load(P/'plans/native_formal_reference.npz',allow_pickle=False) as z:
        refs=z['refs'];phases=z['phase']
    receipt=read(P/'raw/physics/formal_001/trial_receipt.json')
    with (P/'raw/physics/formal_001/physics_trace.jsonl').open() as f:
        for k,line in enumerate(f):
            r=json.loads(line); hdr=list(r) if not k else hdr
            assert r['step']==k and r['applied_reference_index']==k and r['source_step']==128+k and r['phase']==phases[k]
            assert abs(r['simulation_time_s']-(k+128)*.002)<1e-8 and wall<r['monotonic_ns']
            assert np.array_equal(refs[k],r['ctrl']) and np.array_equal(refs[k],r['actuator_position_reference'])
            assert len(r['actuator_force'])==8 and r['active_support']
            wall=r['monotonic_ns'];source_group.add(r['source_group_id'])
            if r['actual_robot_target_contact']:contact.append(k)
    assert k==receipt['mj_step']==22835 and contact==[k] and len(source_group)==1 and len(refs)==35665
    with (D/'raw/input_sha256.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['role','absolute_path','bytes','sha256']);w.writerows(rows)
    (D/'audit/source_verification.json').write_text(json.dumps(dict(parent=str(P),parent_manifest_sha256=h(P/'SHA256SUMS'),checked_inputs=len(rows),source_groups=list(source_group),
        trace_records=k+1,formal_integrations_historical=k,contact_step=contact[0],reference_rows=len(refs),source_step_offset=128,all_eight_refs_match=True,all_rows_active_support=True,
        raw_fields=hdr,original_refusal=receipt['error'],scientific_unit='one aborted source; transfers are conditional'),indent=2,ensure_ascii=False)+'\n')
    print(len(rows),k,contact)
if __name__=='__main__':main()
