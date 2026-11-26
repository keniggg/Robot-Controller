"""Bind sealed data and figures; this script never executes a test or planner."""
import csv
import datetime
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for x in iter(lambda:f.read(1024*1024),b''):h.update(x)
    return h.hexdigest()


def read(p):return json.loads((ROOT/p).read_bytes())


def ref(p):
    q=ROOT/p
    return dict(path=str(p),bytes=q.stat().st_size,sha256=sha(q))


def verify(x):
    assert sha(ROOT/x['path'])==x['sha256'],x['path']


def put(p,v):
    with (ROOT/p).open('x',encoding='utf-8') as f:
        f.write(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def main():
    geom='runs/compiled_mujoco/compiled_collision_receipt.json'; p0=read(geom)
    provoke='collision_geometry/measured_camera_source_provenance.json'
    audit='results/native_fcl_independent_audit.json'
    result='results/native_static_fcl_verdict.json'; f=read(result)
    assert f['status']=='SAME_STATE_NATIVE_FCL_PASS' and f['collision_query_count']==1
    assert not f['motion_authority'] and not f['planning_authority'] and not f['collision']
    assert read(audit)['status']=='PASS' and read(audit)['fcl_invocations']==1
    assert p0['status']=='COMPILED_COLLISION_GEOMETRY_PASS' and p0['data_ctrl_writes']==p0['physics_steps']==p0['actuator_target_writes']==0
    assert p0['isolated_kernel'] and read(provoke)['status']=='SOURCE_GEOMETRY_IDENTITY_PASS'
    for d in ('mujoco_fk','compiled_mujoco','native_probe','native_fcl'):
        rr=read(f'runs/{d}/isolation_result.json')
        assert rr['passed'] and rr['sandbox']['private_namespace_verified']
        assert not (rr['source_changed'] or rr['import_violations'] or rr['boundary_attempts'])
        assert not rr['seccomp']['network_syscalls_permitted']
    for name,e in read('audit/locked_inputs.json').items():
        assert sha(ROOT/name)==e['sha256'],name
    for x in f['evidence'].values():verify(x)
    for n in ('compiled_mesh_arrays.npz','mujoco_compiled_collision_hull.obj','compiled_collision_receipt.json'):
        assert sha(ROOT/f'collision_geometry/{n}')==sha(ROOT/f'runs/compiled_mujoco/{n}')
    groups=[*read('audit/compiled_mesh_figures.json'),read('audit/fk_triangle_figure.json'),read('audit/native_fcl_figure.json')]
    writes=[]
    for g in groups:
        g['inputs']=g.get('inputs',g.get('source'))
        for rr in g['outputs']+g['inputs']+[g['generator']]+g.get('numerical_sources',[]):verify(rr)
        for o in g['outputs']:
            writes.append((o['path'],[a['path'] for a in g['inputs']],g['generator']['path'],g['scope']))
    assert len(groups)==4
    put('figure_manifest.json',dict(version=ROOT.name,figures=groups))
    qualified=[
      ('SOURCE_GEOMETRY_IDENTITY','PASS',provoke,'measured mesh byte-identically regenerated from frozen camera and CAD registration'),
      ('COMPILED_COLLISION_GEOMETRY','PASS',geom,'actual compiled mesh+graph and Link6 transform recovered; hull is diagnostic'),
      ('RESEARCH_URDF_BUILD','PASS','audit/research_triangle_urdf_build.json','only research Grasp_base collision resource changed; actually loaded'),
      ('FK_GEOMETRY_CROSSCHECK','PASS','fk/fk_mesh_crosscheck.json','matched authored triangles, per-link displacement bounds; hull equivalence not claimed'),
      ('CURRENT_SCENE_CONTRACT','PASS','audit/one_shot_qualification.json','fresh exact scene/state/ABI; one-use token consumed, not a reusable permit'),
      ('SAME_STATE_NATIVE_FCL','PASS',result,'one actual native triangle call; no collisions, min distances above matched-triangle FK envelope'),
      ('NONZERO_MOTION_AUTHORITY','NOT_RUN',result,'no planning or movement authorization')]
    report={k:dict(status=v, evidence=ref(p),scope=s) for k,v,p,s in qualified}
    put('results/acceptance.json',report)
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as file:
        w=csv.writer(file)
        w.writerow(['artifact','sha256','input','input_sha256','generator','scope'])
        writes+= [
            (geom,['models/frozen_scene/model.xml','evidence/parent/settled_snapshot.json'],'source/export_mujoco_collision_mesh.py','real compiled structures'),
            ('collision_geometry/mujoco_compiled_collision_hull.obj',['runs/compiled_mujoco/compiled_mesh_arrays.npz',geom],
                 'source/export_mujoco_collision_mesh.py','runtime compiled hull topology, distinct from authored triangle net'),
            ('models/research/observed_state_measured_camera_collision.urdf',['models/research/observed_state_only.urdf',
                 'models/frozen_scene/assets/Grasp_base_measured_camera.STL'],'source/build_measured_camera_urdf.py','static-only research URDF'),
            ('fk/fk_mesh_crosscheck.json',['runs/native_probe/native_result.json','runs/mujoco_fk/mujoco_kinematics.json',geom],
                 'source/compare_aligned_fk.py','actual FK with frozen measured triangles'),
            ('runs/native_fcl/native_result.json',['configs/one_shot_static_fcl_contract.json','configs/check_candidate.json',
                 'runtime/bin/native_collision_align'],'source/native_collision_align.cpp','one native static query and two distances'),
            (result,['runs/native_fcl/native_result.json','fk/fk_mesh_crosscheck.json'],'source/evaluate_native_clearance.py','scoped interpretation')]
        for p,src,gen,scope in writes:
            for q in src:w.writerow([p,sha(ROOT/p),q,sha(ROOT/q),gen,scope])
    reports=[ref(p.relative_to(ROOT)) for p in sorted((ROOT/'reports').glob('*.md'))]
    assert len(reports)==6
    put('manifest.json',dict(
        version=ROOT.name,sealed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        status=f['status'],scope=f['valid_scope'],source_run_id=f['source_run_id'],
        step=128,simulation_time_s=f['sim_time_s'],source_target_world_center_m=f['source_target_world_center_m'],
        actual_collision_queries=1,distance_telemetry_queries=2,measured_camera_triangle_fcl='PASS',
        mujoco_hull_native_fcl='NOT_RUN',world_world_fcl='NOT_RUN',
        new_mujoco_integrations=0,actuator_target_writes=0,data_ctrl_writes=0,planning_invocations=0,
        new_hardware_connections=0,new_yolo_runs=0,nonzero_motion_authority=False,
        T1_T6='NOT_RUN',M0_M6='HOLD',C0_C4='NOT_RUN',reports=reports,acceptance=ref('results/acceptance.json'),
        verdict=ref(result),figures=ref('figure_manifest.json'),lineage=ref('data_lineage.csv'),
        windows_manual_handoff=dict(required_for_future_thesis_versions=True,folder='handoff',
            zip='Windows_手动交接_'+ROOT.name+'.zip',file_list='文件清单.csv',verification='ZIP校验.json')))

if __name__=='__main__':main()
