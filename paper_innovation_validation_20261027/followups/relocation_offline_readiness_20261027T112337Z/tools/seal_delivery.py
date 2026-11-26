"""Seal only this new followup and enumerate every persistent new file."""
import datetime
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import sys

F=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(F/'tools'))
sys.excepthook=sys.__excepthook__
from offline_guard import install,audit_state


def sha(raw):return hashlib.sha256(raw).hexdigest()


def main():
    if (F/'SEALED.json').exists():raise RuntimeError('already sealed; no mutation')
    install(F)
    final=json.loads((F/'FINAL_RECEIPT.json').read_text())
    if final['current_offline']['total_variant_case_pairs']!=200:raise RuntimeError('acceptance incomplete')
    binding=json.loads((F/'checks/final_test_source_binding.json').read_text())
    if not binding['all_tested_python_files_unchanged']:raise RuntimeError('source not bound')
    tests=json.loads((F/'runs/acceptance/post_relocation_full_r2/result.json').read_text())
    for rel,value in tests['source_sha256_at_test'].items():
        if sha((F/rel).read_bytes())!=value:raise RuntimeError('tested source changed after report: '+rel)
    distributions={}
    for package in ('numpy','opencv-python','opencv-contrib-python'):
        try:distributions[package]=importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:distributions[package]='distribution_metadata_not_available; no install attempted'
    environment=dict(python=sys.version,executable=sys.executable,prefix=sys.prefix,
        kernel=dict(zip(('sysname','nodename','release','version','machine'),os.uname())),
        uid=os.getuid(),distributions=distributions,source_and_run_root=str(F),
        imports_in_workers='isolated -I -B with per-worker temp/cache mapping',
        no_dependency_install_or_download=True)
    (F/'checks/environment.json').write_text(json.dumps(environment,ensure_ascii=False,indent=2)+'\n')
    source_paths=[]
    for folder in ('src','tools','tests'):
        source_paths.extend(p for p in (F/folder).rglob('*') if p.is_file())
    source_paths=sorted(set(source_paths))
    source_manifest=F/'sources/NEW_SOURCE_SHA256SUMS'
    source_manifest.write_text(''.join(sha(p.read_bytes())+'  '+str(p.relative_to(F))+'\n' for p in source_paths),encoding='utf-8')
    source_hash=sha(source_manifest.read_bytes())
    (F/'sources/NEW_SOURCE_SHA256SUMS.sha256').write_text(source_hash+'  NEW_SOURCE_SHA256SUMS\n')
    (F/'checks/source_catalog.json').write_text(json.dumps(dict(source_file_count=len(source_paths),
        scope=['src','tools','tests'],manifest_sha256=source_hash,
        source_metadata_and_active_helpers_included=True,historical_failure_sources_and_all_outputs_in_outer_manifest=True,
        sha_catalog_is_not_claim_of_execution_of_every_file=True),indent=2)+'\n')
    with (F/'logs/commands.jsonl').open('a',encoding='utf-8') as log:
        log.write(json.dumps(dict(argv=[sys.executable,'-I','-B',str(Path(__file__).resolve())],cwd=os.getcwd(),operation='seal new followup only; no archive/production entrypoint'),ensure_ascii=False)+'\n')
    predicted={'ALL_NEW_FILES.absolute.txt','ALL_ACTUAL_WRITE_PATHS.absolute.txt','checks/sealing_python_io.json','SHA256SUMS','SHA256SUMS.sha256','SEALED.json'}
    paths={str(p.relative_to(F)) for p in F.rglob('*') if p.is_file()}|predicted
    if any(p.is_symlink() for p in F.rglob('*')):raise RuntimeError('unexpected retained symlink; no alias seal')
    (F/'ALL_NEW_FILES.absolute.txt').write_text(''.join(str(F/rel)+'\n' for rel in sorted(paths)),encoding='utf-8')
    dynamic=json.loads((F/'checks/actual_path_summary.json').read_text())
    ever={p for p in dynamic['actual_successful_write_or_mutation_paths'] if p.startswith(str(F)+'/')}
    for audit_path in [F/'checks/report_generation_python_io.json']:
        audit=json.loads(audit_path.read_text());ever.update(p for key in ('writes','mutations') for p in audit[key] if p.startswith(str(F)+'/'))
    ever.update(str(F/rel) for rel in paths)
    (F/'ALL_ACTUAL_WRITE_PATHS.absolute.txt').write_text(''.join(p+'\n' for p in sorted(ever)),encoding='utf-8')
    (F/'checks/sealing_python_io.json').write_text(json.dumps(audit_state(),ensure_ascii=False,indent=2)+'\n')
    excluded={'SHA256SUMS','SHA256SUMS.sha256','SEALED.json'}
    manifest_paths=sorted(p for p in F.rglob('*') if p.is_file() and str(p.relative_to(F)) not in excluded)
    (F/'SHA256SUMS').write_text(''.join(sha(p.read_bytes())+'  '+str(p.relative_to(F))+'\n' for p in manifest_paths),encoding='utf-8')
    manifest_hash=sha((F/'SHA256SUMS').read_bytes())
    (F/'SHA256SUMS.sha256').write_text(manifest_hash+'  SHA256SUMS\n')
    for line in (F/'SHA256SUMS').read_text().splitlines():
        value,rel=line.split('  ',1)
        if sha((F/rel).read_bytes())!=value:raise RuntimeError('readback mismatch '+rel)
    seal=dict(status='sealed_isolated_post_relocation_offline_delivery',manifest_sha256=manifest_hash,
        files_readback_verified=len(manifest_paths),source_manifest_sha256=source_hash,
        current_variant_case_pairs=200,entry_probes=3,historical_files_unchanged=1725,limited_production_files_sha_unchanged=35,
        real_device_validated=False,real_configuration_enabled=False,budget_30_150='pending',
        final_acceptance_network_kernel_attempts=0,failed_earlier_loopback_probe_retained=True,
        new_model_or_complete_network_inference_calls=0,Stage2_calls=0,grasp_evaluation_calls=0,
        manifest_excludes_only=sorted(excluded),all_persistent_new_file_addresses='ALL_NEW_FILES.absolute.txt',
        ephemeral_test_paths_also_listed='ALL_ACTUAL_WRITE_PATHS.absolute.txt',
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),stop_after_delivery=True)
    (F/'SEALED.json').write_text(json.dumps(seal,ensure_ascii=False,indent=2)+'\n')
    actual={str(p.relative_to(F)) for p in F.rglob('*') if p.is_file()}
    if actual!=paths:raise RuntimeError('complete address index differs')
    print(json.dumps(dict(status='sealed',root=str(F),all_new_files=len(actual),files_sha_verified=len(manifest_paths),source_files=len(source_paths),
        manifest_sha256=manifest_hash,source_manifest_sha256=source_hash,offline_variant_case_pairs=200,entry_probes=3,real_devices='not_verified'),ensure_ascii=False))


if __name__=='__main__':main()
