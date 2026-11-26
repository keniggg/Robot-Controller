"""Stage only the files reused by the second observation pilot."""
import hashlib
import json
from pathlib import Path
import shutil
import sys

BASE = Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
PREVIOUS = BASE / 'SIM-VT-OBS-PILOT-01_20261120T050147Z_7a7d2f'
REFERENCE = 'a9ea47ddf345f25a30705c15283221d96a8434e398e85a6a27dc2e0324f3e99f'


def digest(path):
    with path.open('rb') as stream:
        h = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def write(path, data):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def main(stage, dest):
    if dest.parent != BASE or not dest.name.startswith('SIM-VT-OBS-PILOT-02_'):
        raise ValueError('Expected a new PILOT-02 SSD location')
    for part in ('audit', 'configs', 'models', 'plans', 'raw', 'source', 'results', 'figures', 'reports', 'evidence', 'runs'):
        (stage / part).mkdir()
    indexed = {loc: sha for sha, loc in
               (entry.split(maxsplit=1) for entry in (PREVIOUS / 'SHA256SUMS').read_text().splitlines())}
    ledger = {}

    def keep(relative, output=None):
        src = PREVIOUS / relative
        out = stage / (output or relative)
        expected = indexed[str(relative)]
        if src.is_symlink() or digest(src) != expected:
            raise ValueError('Archived input differs from hash: ' + str(relative))
        out.parent.mkdir(parents=True, exist_ok=True)
        with src.open('rb') as source, out.open('xb') as target:
            shutil.copyfileobj(source, target)
        if digest(out) != expected:
            raise ValueError('Copy bytes did not match: ' + str(out))
        ledger[out.relative_to(stage).as_posix()] = {'origin': str(src), 'sha256': expected}

    for file in (PREVIOUS / 'models').rglob('*'):
        if file.is_file():
            keep(file.relative_to(PREVIOUS))
    for name in ('observed_start.json', 'control_handoff_result.json', 'control_handoff_acceptance.json',
                 'historical_fixture_contract.json', 'settle03_restore_independent_link.json',
                 'settling_policy.json', 'geometry_envelope.json', 'historical_nominal_carton_pose.json',
                 'frozen_observed_scene.json'):
        keep('evidence/' + name)
    for name in ('reference_trajectory.json', 'native_admission.json', 'native_trajectory.json', 'reference_camera_fk.json'):
        keep('plans/' + name)
    for name in ('command.json', 'isolation_result.json', 'candidate_policy.json', 'candidate_attempts.json',
                 'candidate_previews.json', 'candidate_01_plan_result.json'):
        keep('plans/native_observation_v4/' + name, 'evidence/pilot01_native/' + name)
    keep('results/native_independent_readback.json', 'evidence/pilot01_native_independent_readback.json')
    keep('configs/last_applied_reference.json')
    keep('configs/observation_vision.json')
    keep('configs/observation_pilot_policy.json', 'evidence/pilot01_policy.json')
    keep('raw/preview/vision/vision_summary.json', 'evidence/pilot01_preview_summary.json')
    keep('raw/physical/observation_result.json', 'evidence/pilot01_failed_observation_result.json')
    keep('raw/visual_import_diagnostic/worker_visual_import_diagnostic.json', 'evidence/pilot01_visual_import_diagnostic.json')
    keep('raw/visual_import_order_check/worker_visual_import_order_check.json', 'evidence/pilot01_visual_import_order_check.json')
    keep('reports/SIM-VT-OBS-PILOT-01_总报告.md', 'evidence/pilot01_report.md')
    for name in ('check_observation_vision_import_order.py', 'diagnose_worker_visual_import.py',
                 'launch_observation_stage.py'):
        keep('source/' + name, 'evidence/pilot01_source/' + name)
    for name in ('audit_observation_archive.py', 'audit_observation_vision.py', 'audit_observation_physics.py',
                 'make_windows_handoff.py', 'verify_observation_windows_zip.py', 'plot_observation_pilot.py'):
        keep('source/' + name)
    work = stage / 'source/worktree'
    shutil.copytree(PREVIOUS / 'source/worktree', work, symlinks=True,
                    ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    for name in ('a_physics_worker.py', 'research_control_handoff.py',
                 'research_observation_pilot.py', 'observation_pilot_vision.py'):
        rel = 'source/worktree/simulation_validation/' + name
        if digest(stage / rel) != indexed[rel]:
            raise ValueError('Worker copy mismatched before intended edit: ' + name)
        keep(rel, 'evidence/pilot01_source/' + name)
    raw = json.loads((stage / 'evidence/observed_start.json').read_bytes())
    native = json.loads((stage / 'plans/native_admission.json').read_bytes())
    policy = json.loads((stage / 'evidence/pilot01_policy.json').read_bytes())
    vision = json.loads((stage / 'configs/observation_vision.json').read_bytes())
    if not (native['status'] == 'PASS' and native['checked_reference_count'] == 860
            and native['reference_sha256'] == digest(stage / 'plans/reference_trajectory.json') == REFERENCE
            and raw['source_step'] == 228 and raw['simulation_time_s'] == 0.45600000000000035
            and raw['ctrl'][-2:] == [-.025, .025] and len(raw['state']) == 146):
        raise ValueError('Frozen observation admission does not match source and reference')
    for key, ref in vision['dependencies'].items():
        if digest(Path(ref['path'])) != ref['sha256']:
            raise ValueError('Frozen visual dependency differs on disk: ' + key)
    preview = stage / 'evidence/pilot01_preview_summary.json'
    policy.update(protocol='OBS_PILOT_02_SAME_PROCESS',
                  vision_preview_receipt={'path': preview.relative_to(stage).as_posix(), 'sha256': digest(preview)})
    write(stage / 'configs/observation_pilot_policy.json', policy)
    write(stage / 'audit/locked_pilot01_inputs.json', ledger)
    write(stage / 'audit/frozen_source_identity.json', dict(
        status='FROZEN_SOURCE_MATCH', source_snapshot_sha256=native['source_sha256'],
        model_sha256=native['model_sha256'], reference_sha256=REFERENCE,
        reference_boundaries=860, new_queries=0, prior_motion_tokens_used=0,
        native_discrete_admission_sha256=digest(stage / 'plans/native_admission.json'),
        original_camera_FK_sha256=digest(stage / 'plans/reference_camera_fk.json'),
        frozen_vision_dependency_count=len(vision['dependencies'])))
    conf = work / '.runtime/experiment_storage.json'
    if conf.is_symlink():
        raise ValueError('Read-only ancestor storage configuration cannot be edited')
    data = json.loads(conf.read_bytes())
    data['backends']['ssd'].update(experiment_root=str(dest), archive_root=str(dest/'archive_placeholder'),
        ros_log_root=str(dest/'ros'), maintenance_root=str(dest/'raw'))
    conf.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main(*(Path(x) for x in sys.argv[1:]))
