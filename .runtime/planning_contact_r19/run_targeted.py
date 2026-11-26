"""Two isolated targeted files, original import/boundary audit and case reconciliation."""
from concurrent.futures import ThreadPoolExecutor, as_completed
import importlib.util
import json
import os
from pathlib import Path
import sys
import time

W=Path(__file__).resolve().parents[2]
OUT=Path(sys.argv[1])
spec=importlib.util.spec_from_file_location('integrated_runner',W/'.runtime/verify_integrated_failure_repair.py')
runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)
tests=['src/alicia_flexible_grasp_supervisor/tests/test_contact_joint_placement.py',
       'src/alicia_flexible_grasp_supervisor/tests/test_contact_joint_placement_branches.py']
assert not OUT.exists() and Path('/media/zhuyupei/SanStand').is_mount()
OUT.mkdir()
paths=set()
for folder in ('src','tools','devel/lib/python3/dist-packages'):
    paths.update(p for p in (W/folder).rglob('*.py') if '__pycache__' not in p.parts)
for folder in ('src/alicia_flexible_grasp_supervisor/tests/fixtures',):
    paths.update(p for p in (W/folder).iterdir() if p.is_file())
paths.update((W/p) for p in (
    '.runtime/integrated_offline_guard.py','.runtime/integrated_import_audit.py',
    '.runtime/verify_integrated_failure_repair.py',
    'src/real-arm/alicia_d_descriptions/urdf/alicia_duo_with_gripper.urdf',
    'src/real-arm/alicia_d_descriptions/meshes/Link7.STL',
    'src/real-arm/alicia_d_descriptions/meshes/Link8.STL',
    'src/arm-mujoco/synriard/urdf/Alicia_D_v5_6/Alicia_D_v5_6_gripper_50mm.urdf',
    'src/arm-mujoco/synriard/meshes/Alicia_D_v5_6/gripper_50mm/Link7.STL',
    'src/arm-mujoco/synriard/meshes/Alicia_D_v5_6/gripper_50mm/Link8.STL'))
paths.update(p for p in W.iterdir() if p.name in ('pytest.ini','pyproject.toml','setup.cfg'))
source={str(p.relative_to(W)):runner.sha(p) for p in paths}
def cpu():return list(map(int,Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
before=cpu();time.sleep(.5);after=cpu();delta=[b-a for a,b in zip(before,after)]
runner.write(OUT/'prelaunch_resources.json',dict(affinity=sorted(os.sched_getaffinity(0)),
    load=os.getloadavg(),meminfo=Path('/proc/meminfo').read_text(),
    host_busy_fraction=(sum(delta)-delta[3]-delta[4])/sum(delta),iowait_fraction=delta[4]/sum(delta),
    jobs=2,user_maximum_jobs=8,
    reason='Two independent test files; parent reserved two slots, online ROS/camera/GUI and independent view work keep remaining resources.'))
runner.write(OUT/'manifest.json',dict(source_sha256=source,
    canonical_source_sha256={str((W/p).resolve()):digest for p,digest in source.items()},
    test_files=tests,jobs=2,full_regression=False,wrapper_sha256=runner.sha(__file__)))
start=time.monotonic();rows=[]
with ThreadPoolExecutor(max_workers=2) as pool:
    for future in as_completed([pool.submit(runner.run_file,i,test,OUT) for i,test in enumerate(tests)]):
        row=future.result();rows.append(row)
        print(json.dumps(dict(file=row['path'],exitcode=row['exitcode'],wall_sec=row['wall_sec'])),flush=True)
expected,results,boundaries,bad,duplicates,skips,external=runner.reconcile(rows,source)
used={event['path'] for row in rows for event in row['source_events'] if event.get('path')}
changed=[p for p,digest in source.items() if str((W/p).resolve()) in used and runner.sha(W/p)!=digest]
passed=bool(results) and not (bad or boundaries or duplicates or changed or skips) and all(runner.valid_case(r) for r in results)
result=dict(passed=passed,full_regression=False,wall_sec=time.monotonic()-start,
    expected_case_ids=expected,case_results=results,bad_files=bad,external_boundary_attempts=boundaries,
    duplicate_cases=duplicates,changed_used_sources=changed,collection_skips=skips,
    summary=dict(tests=len(expected),passed=sum(r['call']=='passed' for r in results)),
    files=[{k:r[k] for k in ('path','output','exitcode','wall_sec')} for r in rows])
runner.write(OUT/'result.json',result)
print(json.dumps({k:result[k] for k in ('passed','summary','wall_sec','bad_files','changed_used_sources')}),flush=True)
raise SystemExit(0 if passed else 1)
