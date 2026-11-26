"""Build only the exact-state native helper, and launch the original isolated planning stage."""
import argparse
import difflib
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT.parent / 'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9'
WORK = ROOT / 'source/native_worktree'
FIXTURE = ROOT.parent / 'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'
ORIGINAL_NATIVE_CONFIG = FIXTURE / 'plans/native_stationary/native/native_configuration.json'
BUILD = ROOT / 'source_snapshot/native_independent'
OUTPUT = ROOT / 'plans/approach'
CHECKPOINT = ROOT / 'evidence/observed_start.json'
DESIGN = ROOT / 'configs/approach/independent_candidate_protocol.json'
START_HASH = 'ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
TEMPLATE = ROOT / 'source_snapshot/native/native_anchor.cpp'
OLDER_BUILD_ROOT = '/tmp/anchor01/native/'
SOURCE_ROSTER = ROOT / 'audit/independent_native_manifest.json'
LAUNCH = ROOT / 'audit/independent_native_launch.json'


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as handle:
        for part in iter(lambda: handle.read(1048576), b''):
            h.update(part)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def write(path, record):
    with path.open('x', encoding='utf-8') as file:
        json.dump(record, file, ensure_ascii=False, allow_nan=False, indent=2)
        file.write('\n')


def local_ref(p):
    return {'path':p.relative_to(ROOT).as_posix(),'sha256':sha(p)}


def need(condition, message):
    if not condition:
        raise ValueError(message)


def build_provenance(parent, source):
    commands = parent['commands']
    text = TEMPLATE.read_text()
    old = (
        f'const std::string start_state_sha = "{START_HASH}";',
        'archived.get<unsigned>("source_step")==228 && archived.get<double>("simulation_time_s")==.45600000000000035',
    )
    new = (
        f'const std::string start_state_sha = "{sha(CHECKPOINT)}";',
        f'archived.get<unsigned>("source_step")=={int(source["source_step"])} && archived.get<double>("simulation_time_s")=={format(source["simulation_time_s"],".17g")}',
    )
    need(sha(TEMPLATE) == parent['source_sha256'], 'Archived C++ native helper source drift')
    for previous, changed in zip(old, new):
        need(text.count(previous)==1,'Bind only the original exact state SHA, source step and time literals')
        text = text.replace(previous, changed)
    for name, digest in parent['parent_and_frozen_sources'].items():
        # An older comparison source may still be inventoried; all actual compile inputs are always required.
        if Path(name).is_file() or any(name in row for row in commands):
            need(sha(Path(name))==digest, f'Frozen native source differs: {name}')
    helpers = BUILD / 'obj'
    for folder in (BUILD, helpers):
        folder.mkdir(exist_ok=True)
    native = BUILD / 'native_anchor_independent'
    cc = BUILD / 'native_anchor_independent.cpp'
    with cc.open('x',encoding='utf-8') as handle:
        handle.write(text)
    with (BUILD/'exact_source_binding.patch').open('x',encoding='utf-8') as handle:
        handle.writelines(difflib.unified_diff(TEMPLATE.read_text().splitlines(keepends=True),
            text.splitlines(keepends=True),fromfile='native_anchor.cpp',tofile=cc.name))
    mapped = {'native_anchor.cpp':cc,'native_anchor':native}
    argv = [[str(mapped.get(Path(x).name, helpers/Path(x).name)) if x.startswith(OLDER_BUILD_ROOT) else x
             for x in command] for command in commands]
    env = {**os.environ, 'TMPDIR':str(ROOT/'logs/tmp'), 'XDG_CACHE_HOME':str(ROOT/'logs/cache')}
    started = time.monotonic()
    returncodes = []
    for i, command in enumerate(argv,1):
        with (BUILD/f'compile_{i:02}.log').open('xb') as output:
            result = subprocess.run(command,cwd=BUILD,env=env,stdout=output,stderr=subprocess.STDOUT,timeout=240)
        returncodes.append(result.returncode)
        if result.returncode:
            write(BUILD/'build_failure.json',dict(command=command,returncode=result.returncode,stderr=f'compile_{i:02}.log'))
            result.check_returncode()
    write(BUILD/'build_receipt.json',dict(status='PASS',commands=argv,returncodes=returncodes,
        wall_sec=time.monotonic()-started, source=local_ref(cc),binary=local_ref(native),
        archived_build_source=local_ref(TEMPLATE), original_compiler_flags_and_libraries=True,
        source_step=source['source_step'], source_time_s=source['simulation_time_s'],
        exact_snapshot=local_ref(CHECKPOINT), production_write=False,
        modification_scope='Research native helper binds exact newly acquired integration hash, step and time. All source outside the three historical scalar literals remains frozen.'))
    return native


def prepare(args):
    checkpoint = read(CHECKPOINT)
    if (sha(CHECKPOINT) == START_HASH or checkpoint['is_independent_source_group'] is not True or
            not checkpoint['run_id'].startswith(ROOT.name) or not checkpoint['source_group_id'].startswith(ROOT.name)):
        raise ValueError('New witnessed source is required; refuse the old source or changed identity')
    camera = args.camera.resolve(strict=True)
    if ROOT not in camera.parents:
        raise ValueError('New frozen camera condition is required inside current SSD version')
    camera_record = read(camera)
    need(camera_record['status']=='PASS' and camera_record['fresh_complete_state_bit_exact'] and
         camera_record['original_reconstructed_stationary_guard_passed'] and
         camera_record['candidate_selection_independent_of_detector'] and
         camera_record['new_yolo_calls']==camera_record['new_mj_step_calls']==0 and
         camera_record['parent_snapshot_id']==camera_record['prepared_snapshot']['sha256']==sha(CHECKPOINT) and
         camera_record['camera_condition_id']==checkpoint['camera_condition_id'],
         'New frozen camera condition is not bound to the exact settled source')
    fixture_dir = ROOT/'audit/init/independent_fixture_rebind'
    fixture = fixture_dir/'configs/fixed_fixture_contract.json'
    fixture_issued = fixture_dir/'fresh_fixture_authoring_receipt.json'
    fixture_isolation = fixture_dir/'isolation_result.json'
    need(read(fixture_issued)['status']=='PASS' and read(fixture_issued)['parent_fixed_geometry_unchanged'] and
         read(fixture_isolation)['passed'] and read(fixture)['allowed_pair']==['base_link','observed_support'],
         'New preparation fixture or original mounting pair is unproven')
    original_build = read(ROOT/'source_snapshot/native/native_anchor_build_receipt.json')
    closure = ARCHIVE/'plans/approach/closure_admission.json'
    original = ARCHIVE/'configs/approach/candidate_protocol.json'
    history = ROOT/'evidence/approach/historical_grasp_arrival_summary.json'
    regions_path = ROOT/'configs/contact_regions.json'
    archived_regions = ARCHIVE/'configs/contact_regions.json'
    bound = read(archived_regions)
    bound.update(source_snapshot_sha256=sha(CHECKPOINT),source_step=checkpoint['source_step'],
                 source_time_s=checkpoint['simulation_time_s'])
    if regions_path.exists():
        if sha(regions_path) != sha(ROOT/'../SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526/configs/contact_regions.json'):
            raise ValueError('Unexpected existing region binding must not be overwritten')
        regions_path.rename(ROOT/'evidence/historical_indep_contact_regions.json')
    write(regions_path,bound)
    native = build_provenance(original_build, checkpoint)
    design = read(original)
    candidate = next(row for row in design['candidates'] if row['id']=='C01')
    design.pop('geometry_evidence')
    design.update(status='NEW_SOURCE_AND_ONE_C01_ROUTE_FROZEN_BEFORE_YOLO',
       selection_order=['C01'],candidates=[candidate],candidate_count=1,
       selection_rule='Fixed original C01 high and grasp goal, geometry-screened new start, no alternate camera or goal on failure',
       source_sha256=sha(CHECKPOINT),camera_condition=local_ref(camera),
       fresh_fixed_geometry_provenance=local_ref(fixture),fixture_authoring=local_ref(fixture_issued),
       fixture_assembly_isolation=local_ref(fixture_isolation),fixture_provenance_is_motion_permission=False,
       contact_regions=local_ref(regions_path),closure_parameters_source=dict(path=str(closure),sha256=sha(closure)),
       historical_measured_pose=local_ref(history),native_helper=local_ref(native),
       previous_protocol=dict(path=str(original),sha256=sha(original)),
       reappearance_design=local_ref(ROOT/'configs/reappearance_design.json'))
    design['steps_ceiling']=read(ROOT/'configs/reappearance_design.json')['max_native_reference_steps']
    write(DESIGN,design)

    original_storage = read(ARCHIVE/'source/native_worktree/.runtime/experiment_storage.json')
    for field in ('experiment_root','archive_root','ros_log_root','maintenance_root'):
        origin = Path(original_storage['backends']['ssd'][field])
        original_storage['backends']['ssd'][field] = str(ROOT/origin.relative_to(ARCHIVE))
    for field in ('archive_root','ros_log_root','maintenance_root'):
        Path(original_storage['backends']['ssd'][field]).mkdir(exist_ok=True)
    (WORK/'.runtime/experiment_storage.json').write_text(json.dumps(original_storage,ensure_ascii=False,indent=2)+'\n')

    archived_plan_manifest = ARCHIVE/'audit/m3_native_source_manifest.json'
    parent_manifest = read(archived_plan_manifest)
    pins = dict(parent_manifest['canonical_source_sha256'])
    inputs = [Path(__file__),ROOT/'source/indep_native_child.py',native,ORIGINAL_NATIVE_CONFIG,
              CHECKPOINT, camera, closure, regions_path, history, fixture, fixture_issued, fixture_isolation, DESIGN,ROOT/'configs/reappearance_design.json']
    for directory in (WORK, ROOT/'models', ROOT/'source_snapshot/native', BUILD):
        inputs.extend(p for p in directory.rglob('*') if p.is_file() and p.suffix not in ('.pyo','.pyc','.o'))
    for source in sorted({p.resolve(strict=True) for p in inputs}):
        digest = sha(source)
        if (str(source) in pins and pins[str(source)] != digest):
            raise ValueError(f'Frozen dependency changed: {source}')
        pins[str(source)] = digest
    write(SOURCE_ROSTER,{**parent_manifest,'canonical_source_sha256':pins,
      'current_independent_source':local_ref(CHECKPOINT),'archived_plan_manifest_sha256':sha(archived_plan_manifest)})
    cpus = [int(x) for x in args.cpus.split(',')]
    if len(cpus)!=len(set(cpus)) or not set(cpus)<=os.sched_getaffinity(0) or not 1<=len(cpus)<=8:
        raise ValueError('Explicit native FCL affinity invalid')
    write(LAUNCH,dict(status='FROZEN_ZERO_INTEGRATION_NATIVE_PLANNING', output=str(OUTPUT),
       cpus=cpus,max_parallel_fcl_jobs=len(cpus), wall_limit_s=430, plan_entry='source/indep_native_child.py',
       native_helper=local_ref(native), native_configuration=dict(path=str(ORIGINAL_NATIVE_CONFIG),sha256=sha(ORIGINAL_NATIVE_CONFIG)),
       motion_authority=False, source=local_ref(CHECKPOINT), perception_calls=0, no_automatic_alternate=True))


def launch(mode):
    frozen = read(LAUNCH)
    if Path(frozen['output']) != OUTPUT or OUTPUT.exists():
        raise ValueError('Planned SSD native output already exists; preserve original receipt')
    native = ROOT/frozen['native_helper']['path']
    if sha(native) != frozen['native_helper']['sha256']:
        raise ValueError('Exact-state native helper changed')
    command=[sys.executable,'-B','-m','simulation_validation.isolation',mode,
        '--output',str(OUTPUT),'--source-manifest',str(SOURCE_ROSTER),'--storage-backend','ssd',
        '--cpus',','.join(str(c) for c in frozen['cpus']),'--timeout-sec',str(frozen['wall_limit_s']),
        '--',str(ROOT/frozen['plan_entry']),'--root',str(ROOT),'--native',str(native),
        '--config',str(ORIGINAL_NATIVE_CONFIG),'--design',str(DESIGN),'--jobs',str(frozen['max_parallel_fcl_jobs'])]
    env = {**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}
    env.pop('PYTHONPATH',None)
    return subprocess.run(command,cwd=WORK,env=env).returncode


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',required=True,choices=('prepare','plan','run'))
    p.add_argument('--camera',type=Path)
    p.add_argument('--cpus',default='4,5,6,7,8')
    args=p.parse_args()
    if args.mode=='prepare':
        if args.camera is None:
            p.error('--camera requires the frozen new geometry-only camera condition')
        prepare(args)
        return 0
    return launch(args.mode)


if __name__=='__main__':
    raise SystemExit(main())
